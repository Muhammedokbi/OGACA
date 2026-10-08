"""GPS icin yerel ENU cercevesi + sabit hizli (constant-velocity) Kalman filtresi.

Amac: RTK/GPS'ten gelen ani sicramalari ("bir anda 3 metre otede olmak") reddetmek
ve kalan gurultuyu yumusatmak. Iki asamali koruma var:

  1. Sert limit  : tahmin edilen konumdan `max_jump_m` metreden fazla uzaktaki
                   olcum dogrudan reddedilir.
  2. Istatistiksel kapi (Mahalanobis / chi-kare): olcumun filtrenin kendi
     belirsizligine gore ne kadar sacma oldugu olculur. Filtre emin oldugunda
     kucuk sicramalari da yakalar, belirsiz oldugunda (ornegin ilk saniyeler)
     gereksiz yere veri atmaz.

Filtre uzun sure ust uste veri reddederse (ornek: arac gercekten tasindi ya da
tahmin sapti) kendini son olcumle bastan baslatir; boylece kalici kilitlenme olmaz.
"""

import math

import numpy as np

EARTH_R = 6371000.0


class LocalFrame:
    """lat/lon <-> metre (dogu, kuzey) donusumu. Birkac yuz metrelik alanda yeterli."""

    def __init__(self, lat0, lon0):
        self.lat0 = lat0
        self.lon0 = lon0
        self.m_per_deg_lat = EARTH_R * math.pi / 180.0
        self.m_per_deg_lon = self.m_per_deg_lat * max(1e-6, math.cos(math.radians(lat0)))

    def to_en(self, lat, lon):
        return ((lon - self.lon0) * self.m_per_deg_lon,
                (lat - self.lat0) * self.m_per_deg_lat)

    def to_latlon(self, e, n):
        return (self.lat0 + n / self.m_per_deg_lat,
                self.lon0 + e / self.m_per_deg_lon)


class FilterResult:
    """update() cikti paketi."""

    __slots__ = ("accepted", "lat", "lon", "speed", "course", "jump_m",
                 "reason", "reinitialized")

    def __init__(self, accepted, lat, lon, speed, course, jump_m, reason, reinitialized):
        self.accepted = accepted
        self.lat = lat
        self.lon = lon
        self.speed = speed              # m/s
        self.course = course            # derece, kuzeyden saat yonunde (hiz cok dusukse None)
        self.jump_m = jump_m            # olcumun tahminden sapmasi (metre)
        self.reason = reason            # reddedilme sebebi ya da None
        self.reinitialized = reinitialized


class GpsKalman:
    """[dogu, kuzey, hiz_dogu, hiz_kuzey] durumlu sabit hizli Kalman filtresi."""

    def __init__(self,
                 accel_noise=1.5,        # m/s^2, aracin ivme belirsizligi (buyudukce filtre daha cabuk uyar)
                 pos_noise=0.35,         # m, varsayilan GPS olcum gurultusu (fix kalitesi ile ezilir)
                 max_jump_m=2.5,         # m, bu kadar uzaga atlayan olcum kesin reddedilir
                 gate_chi2=13.8,         # 2 serbestlik dereceli chi-kare %99.9 esigi
                 max_speed=8.0,          # m/s, durum hizi bu degerde kirpilir (sapmayi onler)
                 reinit_after_s=3.0,     # bu sure boyunca hep reddedilirse filtre sifirlanir
                 reinit_after_rejects=15):
        self.accel_noise = float(accel_noise)
        self.pos_noise = float(pos_noise)
        self.max_jump_m = float(max_jump_m)
        self.gate_chi2 = float(gate_chi2)
        self.max_speed = float(max_speed)
        self.reinit_after_s = float(reinit_after_s)
        self.reinit_after_rejects = int(reinit_after_rejects)

        self.frame = None
        self.x = None                   # (4,) durum
        self.P = None                   # (4,4) kovaryans
        self.last_t = None
        self.reject_streak = 0
        self.first_reject_t = None
        self.accepted_count = 0

        self._H = np.array([[1.0, 0.0, 0.0, 0.0],
                            [0.0, 1.0, 0.0, 0.0]])

    # ------------------------------------------------------------------ durum
    @property
    def is_ready(self):
        return self.x is not None

    @property
    def speed(self):
        """Yer hizi (m/s)."""
        if self.x is None:
            return 0.0
        return float(math.hypot(self.x[2], self.x[3]))

    @property
    def course(self):
        """Gidis yonu (derece). Hiz cok dusukse yon anlamsizdir, None doner."""
        if self.x is None or self.speed < 0.3:
            return None
        return (math.degrees(math.atan2(self.x[2], self.x[3])) + 360.0) % 360.0

    @property
    def position(self):
        """Filtrelenmis (lat, lon)."""
        if self.x is None:
            return None
        return self.frame.to_latlon(self.x[0], self.x[1])

    @property
    def pos_sigma(self):
        """Konum belirsizligi (metre, 1-sigma)."""
        if self.P is None:
            return float('inf')
        return float(math.sqrt(max(0.0, 0.5 * (self.P[0, 0] + self.P[1, 1]))))

    # ------------------------------------------------------------------- ic is
    def _reset(self, lat, lon, t, sigma):
        if self.frame is None:
            self.frame = LocalFrame(lat, lon)
        e, n = self.frame.to_en(lat, lon)
        self.x = np.array([e, n, 0.0, 0.0])
        # Hiz bilinmiyor: baslangicta genis birak ki ilk hareketi cabuk yakalasin.
        self.P = np.diag([sigma ** 2, sigma ** 2, 4.0, 4.0])
        self.last_t = t
        self.reject_streak = 0
        self.first_reject_t = None

    def _predict(self, dt):
        dt = min(max(dt, 0.01), 2.0)    # bozuk zaman damgalarina karsi kirp
        F = np.array([[1.0, 0.0, dt, 0.0],
                      [0.0, 1.0, 0.0, dt],
                      [0.0, 0.0, 1.0, 0.0],
                      [0.0, 0.0, 0.0, 1.0]])
        q = self.accel_noise ** 2
        dt2, dt3, dt4 = dt * dt, dt ** 3, dt ** 4
        Q = q * np.array([[dt4 / 4, 0.0,     dt3 / 2, 0.0],
                          [0.0,     dt4 / 4, 0.0,     dt3 / 2],
                          [dt3 / 2, 0.0,     dt2,     0.0],
                          [0.0,     dt3 / 2, 0.0,     dt2]])
        x_pred = F @ self.x
        P_pred = F @ self.P @ F.T + Q
        return x_pred, P_pred

    def predict_to(self, t):
        """Olcum gelmediginde durumu ileri tasi (ornegin GPS sustugunda)."""
        if self.x is None:
            return
        self.x, self.P = self._predict(t - self.last_t)
        self.last_t = t

    # -------------------------------------------------------------------- API
    def update(self, lat, lon, t, sigma=None):
        """Yeni bir ham GPS olcumu isle.

        sigma: bu olcumun gurultusu (metre). Fix tipi/eph'ten geliyorsa verin.
        Doner: FilterResult
        """
        sigma = float(sigma if sigma else self.pos_noise)
        sigma = max(0.05, sigma)

        if self.x is None:
            self._reset(lat, lon, t, sigma)
            self.accepted_count = 1
            flat, flon = self.position
            return FilterResult(True, flat, flon, 0.0, None, 0.0, None, True)

        e, n = self.frame.to_en(lat, lon)
        z = np.array([e, n])

        x_pred, P_pred = self._predict(t - self.last_t)
        y = z - self._H @ x_pred                       # yenilik (innovation)
        jump = float(math.hypot(y[0], y[1]))

        R = np.diag([sigma ** 2, sigma ** 2])
        S = self._H @ P_pred @ self._H.T + R
        try:
            d2 = float(y @ np.linalg.solve(S, y))      # Mahalanobis^2
        except np.linalg.LinAlgError:
            d2 = 0.0

        reason = None
        if jump > self.max_jump_m:
            reason = f"sicrama {jump:.2f}m > {self.max_jump_m:.2f}m"
        elif d2 > self.gate_chi2:
            reason = f"istatistiksel kapi d2={d2:.1f} (sapma {jump:.2f}m)"

        if reason is not None:
            # Olcumu atiyoruz ama zaman ilerledi: tahmini durum olarak tutuyoruz.
            self.x, self.P = x_pred, P_pred
            self.last_t = t
            self.reject_streak += 1
            if self.first_reject_t is None:
                self.first_reject_t = t

            stuck = (self.reject_streak >= self.reinit_after_rejects or
                     (t - self.first_reject_t) >= self.reinit_after_s)
            if stuck:
                # Israrla reddediyorsak sorun filtrededir: son olcumle bastan basla.
                self._reset(lat, lon, t, sigma)
                flat, flon = self.position
                return FilterResult(True, flat, flon, 0.0, None, jump,
                                    "filtre sifirlandi", True)

            flat, flon = self.position
            return FilterResult(False, flat, flon, self.speed, self.course,
                                jump, reason, False)

        # --- Kabul: standart Kalman guncellemesi ---
        K = P_pred @ self._H.T @ np.linalg.inv(S)
        x_new = x_pred + K @ y
        I_KH = np.eye(4) - K @ self._H
        # Joseph formu: kovaryansi simetrik ve pozitif tanimli tutar
        P_new = I_KH @ P_pred @ I_KH.T + K @ R @ K.T

        # Hizi kirp: tek bir kotu olcum filtreyi ucurmasin
        sp = math.hypot(x_new[2], x_new[3])
        if sp > self.max_speed:
            x_new[2] *= self.max_speed / sp
            x_new[3] *= self.max_speed / sp

        self.x, self.P = x_new, P_new
        self.last_t = t
        self.reject_streak = 0
        self.first_reject_t = None
        self.accepted_count += 1

        flat, flon = self.position
        return FilterResult(True, flat, flon, self.speed, self.course, jump, None, False)


def smooth_heading(prev, new, alpha):
    """Aci icin dusuk gecirgen filtre (360/0 gecisini dogru yapar)."""
    if new is None:
        return prev
    if prev is None:
        return new % 360.0
    diff = (new - prev + 540.0) % 360.0 - 180.0
    return (prev + alpha * diff) % 360.0
