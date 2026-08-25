"""ROS2 veri kaynagi: YON (LIO-SAM) + GPS (mavros).

Neden ROS'tan?
    mavros /dev/ttyACM0'i tutuyor; ayni anda pymavlink ile o portu acamayiz.
    LIO-SAM da IMU icin mavros'a muhtac oldugundan mavros hep calisiyor.
    Bu yuzden hem yon hem konum ROS topic'lerinden aliniyor.

Tek bir rclpy node'u arka plan thread'inde donuyor; tum abonelikler onun uzerinde.

--------------------------------------------------------------------------
SAHADA OLCULEN 3 KRITIK DAVRANIS (kod bunlara gore yazildi)
--------------------------------------------------------------------------
1) QoS: yayincilar BEST_EFFORT. Varsayilan (RELIABLE) abonelikle
   "incompatible QoS" uyarisi alinir ve TEK BIR MESAJ BILE GELMEZ.

2) LIO cercevesi kuzeye gore DEGIL: sifir yonu, LIO-SAM'in baslatildigi
   andaki arac yonudur. Gercek yone cevirmek icin ofset gerekir ve bu ofset
   her LIO-SAM baslatmasinda degisir -> sabit yazilamaz, kosarken olculur.

3) LIO-SAM yeniden baslayabilir/sicrayabilir: konum (0,0)'a, yaw sifira doner.
   Bu durumda eski ofset gecersizdir; `anormal_t` guncellenir, kullanan taraf
   ofset birikimini sifirlamalidir.
--------------------------------------------------------------------------

Kullanim:
    rk = RosKaynak().baslat()
    rk.bekle_yon(5.0); rk.bekle_gps(5.0)
    yon, yas = rk.yon
    fix = rk.gps                  # None ya da GpsFix
    rk.kapat()
"""

import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import TwistStamped, PoseStamped
from std_msgs.msg import Bool, Float64, String

try:
    from mavros_msgs.msg import GPSRAW
except Exception:
    GPSRAW = None

try:
    from mavros_msgs.srv import MessageInterval
except Exception:
    MessageInterval = None

try:
    from nav2_dry_run_msgs.msg import StableGpsPath
except Exception:
    StableGpsPath = None

ODOM_TOPIC = "/lio_sam/mapping/odometry"
# ArduPilot EKF (IMU+kompas+GPS fuzyonu), kuzeye gore, arac dururken/yavasken
# de gecerli - COG (GPS Doppler) hiz esiginin altina dusunce donus sirasinda
# yon "son bilinen"de donup kaliyordu, bu kaynak onun yerine kullanilir.
EKF_POSE_TOPIC = "/mavros/local_position/pose"
FIX_TOPIC = "/mavros/global_position/raw/fix"
VEL_TOPIC = "/mavros/global_position/raw/gps_vel"
GPSRAW_TOPIC = "/mavros/gpsstatus/gps1/raw"
PUSULA_TOPIC = "/mavros/global_position/compass_hdg"   # manyetik pusula (sadece karsilastirma icin)
INTERVAL_SRV = "/mavros/set_message_interval"

# auto_avoidance_supervisor'un PLANNING durumunda kendi hesapladigi kacis
# rotasi (compute_path_to_pose ile TEK SEFERLIK, uzak bir Nav2 hedefine
# ihtiyaci YOK - /scan'de engel gorunce KENDILIGINDEN hesaplanir). Latched;
# sadece route_id degisince yeniden gelir.
ESCAPE_GPS_TOPIC = "/nav2_avoidance/escape_gps_path"

# auto_avoidance_supervisor'un /scan tabanli ANLIK engel durumu. SADECE
# "su an gercekten bir engel var mi" diye BAKMAK icin kullanilir - DUR
# KOMUTU URETMEK ICIN DEGIL (o eski tasarim sahada nav2'yi resetleyen bir
# dur-spam dongusune sebep olmustu). Engel yokken (NORMAL/COOLDOWN/bos)
# escape_gps_path HICBIR ZAMAN alinmaz, GPS hep orijinal rotada kalir.
AVOIDANCE_STATE_TOPIC = "/nav2_avoidance/state"
AVOIDANCE_STALE_S = 2.0

# GPS kacis rotasini kendi bitirince auto_avoidance_supervisor'a "bitti"
# demek icin: onun kendi tamamlanma tespiti gecikebiliyor/kacirabiliyor,
# bu topic durumu HEMEN COOLDOWN'a zorlar - bir sonraki engel icin nav2
# temiz baslasin diye.
RESET_REQUEST_TOPIC = "/nav2_avoidance/reset_request"
AVOIDANCE_SEYIR_DURUMLARI = ("", "NORMAL", "COOLDOWN")

# Ucus kontrolcusu GPS'i varsayilan olarak ~1-2 Hz yayinliyor; 0.8 m/s'de bu
# her 40-80 cm'de bir guncelleme demek ve direksiyon icin yavas. Baslangicta
# asagidaki MAVLink mesajlari icin daha yuksek hiz isteniyor.
#   24 = GPS_RAW_INT        -> global_position/raw/fix + raw/gps_vel
#   33 = GLOBAL_POSITION_INT-> global_position/global + local
ISTENEN_HZ = 5.0
HIZLANDIRILACAK = ((24, "GPS_RAW_INT"), (33, "GLOBAL_POSITION_INT"))

# Fiziksel olarak imkansiz sayilan yaw degisim hizi. Arac ~0.9 m/s gidiyor;
# en dar donuste bile ~30 derece/s. 60 derece/s ustu = LIO-SAM sicramasi.
MAX_YAW_HIZI = 60.0        # derece/saniye
RESTART_UZAKLIK = 1.0      # metre
RESTART_ONCESI = 5.0       # metre


def quat_to_pusula(x, y, z, w):
    """Quaternion -> pusula acisi (derece, kuzeyden saat yonunde).

    ROS ENU kullanir: yaw, +X (DOGU) ekseninden saat yonunun TERSINE artar.
    Seyrusefer acisi ise +Y (KUZEY) ekseninden saat yonunde artar.
        pusula = 90 - yaw_enu
    """
    yaw_enu = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return (90.0 - math.degrees(yaw_enu)) % 360.0


class GpsFix:
    """Tek bir GPS olcumu."""
    __slots__ = ("lat", "lon", "t", "sigma", "fix_var", "hiz", "cog")

    def __init__(self, lat, lon, t, sigma, fix_var, hiz, cog):
        self.lat = lat
        self.lon = lon
        self.t = t              # yerel alinma zamani (time.monotonic)
        self.sigma = sigma      # yatay konum belirsizligi (metre)
        self.fix_var = fix_var  # fix gecerli mi
        self.hiz = hiz          # m/s (GPS Doppler hizi)
        self.cog = cog          # derece ya da None (hiz dusukse)


class RosKaynak:
    def __init__(self, node_adi="rtk_ros_kaynak", cog_min_hiz=0.4, istenen_hz=ISTENEN_HZ):
        self.node_adi = node_adi
        self.cog_min_hiz = cog_min_hiz
        self.istenen_hz = istenen_hz
        self._lock = threading.Lock()

        # --- yon ---
        self._yon = None
        self._yon_t = 0.0
        self._pos = (0.0, 0.0)
        self._ekf_yon = None
        self._ekf_yon_t = 0.0
        self.anormal_t = 0.0
        self.restart_sayisi = 0
        self.sicrama_sayisi = 0
        self.yon_mesaj_sayisi = 0

        # --- gps ---
        self._lat = None
        self._lon = None
        self._gps_t = 0.0
        self._sigma = 0.5
        self._fix_var = False
        self._hiz = 0.0
        self._cog = None
        self._fix_type = None          # GPSRAW: 6 = RTK fixed, 5 = RTK float
        self._pusula = None            # manyetik pusula (kullanilmiyor, kiyas icin)
        self.gps_mesaj_sayisi = 0
        self.vel_mesaj_sayisi = 0
        self._son_gps_t = 0.0          # tuketilen son fix'in zamani (yeni mi kontrolu)

        # --- auto_avoidance_supervisor'un kacis rotasi (PLANNING durumunda) ---
        self._escape_route_id = None
        self._escape_points = []

        # --- auto_avoidance_supervisor'un anlik /scan durumu (sadece bilgi) ---
        self._avoidance_state = ""
        self._avoidance_state_t = 0.0
        self._reset_pub = None

        self._node = None
        self._thread = None
        self._calisiyor = False
        self._rclpy_bizim = False

    # ------------------------------------------------------------------ yasam
    def baslat(self):
        if not rclpy.ok():
            rclpy.init()
            self._rclpy_bizim = True

        self._node = Node(self.node_adi)
        # (1) numarali not: BEST_EFFORT sart, yoksa hic mesaj gelmez
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST,
                         depth=10,
                         durability=DurabilityPolicy.VOLATILE)

        self._node.create_subscription(Odometry, ODOM_TOPIC, self._odom_geldi, qos)
        self._node.create_subscription(PoseStamped, EKF_POSE_TOPIC, self._ekf_pose_geldi, qos)
        self._node.create_subscription(NavSatFix, FIX_TOPIC, self._fix_geldi, qos)
        self._node.create_subscription(TwistStamped, VEL_TOPIC, self._vel_geldi, qos)
        self._node.create_subscription(Float64, PUSULA_TOPIC, self._pusula_geldi, qos)
        if GPSRAW is not None:
            self._node.create_subscription(GPSRAW, GPSRAW_TOPIC, self._gpsraw_geldi, qos)

        if StableGpsPath is not None:
            # auto_avoidance_supervisor bunu latched (TRANSIENT_LOCAL) yayinliyor.
            escape_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                    history=HistoryPolicy.KEEP_LAST, depth=1)
            self._node.create_subscription(
                StableGpsPath, ESCAPE_GPS_TOPIC, self._escape_gps_geldi, escape_qos)

        # auto_avoidance_supervisor varsayilan (RELIABLE) QoS ile yayinliyor.
        avoidance_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                   history=HistoryPolicy.KEEP_LAST,
                                   depth=10,
                                   durability=DurabilityPolicy.VOLATILE)
        self._node.create_subscription(
            String, AVOIDANCE_STATE_TOPIC, self._avoidance_state_geldi, avoidance_qos)
        self._reset_pub = self._node.create_publisher(
            Bool, RESET_REQUEST_TOPIC, avoidance_qos)

        # DIKKAT - SIRA ONEMLI:
        # Yayin hizi istegi, spin thread'i BASLAMADAN once ve ana thread'de
        # yapilmali. Arka planda baska bir thread ayni node'u spin ederken
        # `wait_for_service` graf olaylarini goremiyor ve servisi HIC bulamiyor
        # (olculdu: arka plan spin varken wait_for_service hep False donuyor).
        if self.istenen_hz:
            self.yayin_hizi_iste(self.istenen_hz)

        self._calisiyor = True
        self._thread = threading.Thread(target=self._dongu, daemon=True)
        self._thread.start()
        return self

    def yayin_hizi_iste(self, hz):
        """mavros uzerinden ucus kontrolcusunden daha yuksek yayin hizi ister.

        MAV_CMD_SET_MESSAGE_INTERVAL kullanir. Basarisiz olursa program yine
        calisir, sadece GPS daha seyrek gelir.
        """
        if MessageInterval is None:
            return False
        try:
            cli = self._node.create_client(MessageInterval, INTERVAL_SRV)
            # NOT: wait_for_service() burada guvenilir calismiyor (servis ayakta
            # olsa bile False donuyor). service_is_ready() ile yoklama calisiyor
            # ve servisi ~1.5 saniyede buluyor.
            son = time.time() + 8.0
            while not cli.service_is_ready() and time.time() < son:
                time.sleep(0.1)
            if not cli.service_is_ready():
                print(f"[WARN] {INTERVAL_SRV} bulunamadi; GPS yayin hizi yukseltilemedi.")
                print("       mavros calisiyor mu? (ros2 node list | grep mavros)")
                return False
            for mid, ad in HIZLANDIRILACAK:
                istek = MessageInterval.Request()
                istek.message_id = mid
                istek.message_rate = float(hz)
                fut = cli.call_async(istek)
                # spin thread'i henuz baslamadi -> ana thread'de bekliyoruz
                rclpy.spin_until_future_complete(self._node, fut, timeout_sec=3.0)
                r = fut.result() if fut.done() else None
                ok = getattr(r, "success", False) if r is not None else False
                print(f"[INFO] {ad} (id {mid}) -> {hz:.0f} Hz istendi: "
                      f"{'tamam' if ok else 'BASARISIZ'}")
            return True
        except Exception as e:
            print(f"[WARN] Yayin hizi ayarlanamadi: {e}")
            return False

    def _dongu(self):
        while self._calisiyor:
            try:
                rclpy.spin_once(self._node, timeout_sec=0.1)
            except Exception:
                time.sleep(0.05)

    def kapat(self):
        self._calisiyor = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        try:
            if self._node is not None:
                self._node.destroy_node()
        except Exception:
            pass
        try:
            if self._rclpy_bizim and rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass

    # ------------------------------------------------------------- geri cagri
    def _odom_geldi(self, m):
        o = m.pose.pose.orientation
        p = m.pose.pose.position
        yeni = quat_to_pusula(o.x, o.y, o.z, o.w)
        simdi = time.monotonic()

        with self._lock:
            eski, eski_t = self._yon, self._yon_t
            eski_uzaklik = math.hypot(*self._pos)
            yeni_uzaklik = math.hypot(p.x, p.y)

            # (3) numarali not: LIO-SAM yeniden basladi mi?
            if eski_uzaklik > RESTART_ONCESI and yeni_uzaklik < RESTART_UZAKLIK:
                self.restart_sayisi += 1
                self.anormal_t = simdi
            elif eski is not None:
                dt = simdi - eski_t
                if dt > 1e-3:
                    dyaw = abs((yeni - eski + 540.0) % 360.0 - 180.0)
                    if dyaw / dt > MAX_YAW_HIZI:
                        self.sicrama_sayisi += 1
                        self.anormal_t = simdi

            self._yon = yeni
            self._yon_t = simdi
            self._pos = (p.x, p.y)
            self.yon_mesaj_sayisi += 1

    def _ekf_pose_geldi(self, m):
        o = m.pose.orientation
        yeni = quat_to_pusula(o.x, o.y, o.z, o.w)
        with self._lock:
            self._ekf_yon = yeni
            self._ekf_yon_t = time.monotonic()

    def _fix_geldi(self, m):
        with self._lock:
            # status: -1 fix yok, 0 fix var, 1 SBAS, 2 GBAS
            self._fix_var = (m.status.status >= 0 and
                             not (abs(m.latitude) < 1.0 and abs(m.longitude) < 1.0))
            self._lat = m.latitude
            self._lon = m.longitude
            self._gps_t = time.monotonic()
            # position_covariance[0] = dogu-bati varyansi (m^2)
            var = m.position_covariance[0]
            if var and var > 0:
                self._sigma = max(0.05, math.sqrt(var))
            self.gps_mesaj_sayisi += 1

    def _vel_geldi(self, m):
        # ENU: linear.x = dogu, linear.y = kuzey
        ve, vn = m.twist.linear.x, m.twist.linear.y
        hiz = math.hypot(ve, vn)
        with self._lock:
            self._hiz = hiz
            # GPS Doppler hizindan gercek gidis yonu; konum turevinden cok daha temiz
            self._cog = ((math.degrees(math.atan2(ve, vn)) + 360.0) % 360.0
                         if hiz >= self.cog_min_hiz else None)
            self.vel_mesaj_sayisi += 1

    def _pusula_geldi(self, m):
        with self._lock:
            self._pusula = m.data

    def _gpsraw_geldi(self, m):
        with self._lock:
            self._fix_type = m.fix_type
            # RTK fixed/float ise sigma'yi buna gore sikilastir
            if m.fix_type >= 6:
                self._sigma = min(self._sigma, 0.10)
            elif m.fix_type == 5:
                self._sigma = min(self._sigma, 0.40)

    def _escape_gps_geldi(self, m):
        with self._lock:
            self._escape_route_id = m.route_id
            self._escape_points = [(p.latitude, p.longitude) for p in m.points]

    def _avoidance_state_geldi(self, m):
        with self._lock:
            self._avoidance_state = m.data
            self._avoidance_state_t = time.monotonic()

    # ------------------------------------------------------------------- API
    @property
    def yon(self):
        """(derece, yas_saniye). Mesaj yoksa (None, inf)."""
        with self._lock:
            if self._yon is None:
                return (None, float('inf'))
            return (self._yon, time.monotonic() - self._yon_t)

    @property
    def ekf_yon(self):
        """(derece, yas_saniye) - ArduPilot EKF yonu (/mavros/local_position/pose).
        Kuzeye gore, dururken/yavasken de gecerli. Mesaj yoksa (None, inf)."""
        with self._lock:
            if self._ekf_yon is None:
                return (None, float('inf'))
            return (self._ekf_yon, time.monotonic() - self._ekf_yon_t)

    @property
    def lio_konum(self):
        with self._lock:
            return self._pos

    @property
    def gps(self):
        """Son GPS olcumu (GpsFix) ya da None."""
        with self._lock:
            if self._lat is None:
                return None
            return GpsFix(self._lat, self._lon, self._gps_t, self._sigma,
                          self._fix_var, self._hiz, self._cog)

    def yeni_gps(self):
        """Bir onceki cagridan BU YANA yeni fix geldiyse onu doner, yoksa None.

        Kontrol dongusu her turda cagirir; ayni olcumu iki kez islemez.
        """
        with self._lock:
            if self._lat is None or self._gps_t <= self._son_gps_t:
                return None
            self._son_gps_t = self._gps_t
            return GpsFix(self._lat, self._lon, self._gps_t, self._sigma,
                          self._fix_var, self._hiz, self._cog)

    @property
    def fix_type(self):
        with self._lock:
            return self._fix_type

    @property
    def escape_gps_path(self):
        """auto_avoidance_supervisor'un son hesapladigi kacis rotasi:
        (route_id, [(lat, lon), ...]). Hic gelmediyse (None, [])."""
        with self._lock:
            return self._escape_route_id, list(self._escape_points)

    @property
    def engel_var_mi(self):
        """auto_avoidance_supervisor su an bir engel icin devrede mi (/scan
        tabanli, ANLIK)? Mesaj hic gelmediyse/bayatsa (supervizor calismiyor)
        False doner - GPS bu katman olmadan hep orijinal rotada kalir."""
        with self._lock:
            if time.monotonic() - self._avoidance_state_t > AVOIDANCE_STALE_S:
                return False
            return self._avoidance_state not in AVOIDANCE_SEYIR_DURUMLARI

    def nav2_reset_gonder(self):
        """auto_avoidance_supervisor'a "kacis rotasini bitirdim" der.

        Onun kendi tamamlanma tespiti (ilerleme + yon + on taraf temiz
        kontrolu) gercek hareketle senkron olmayabilir/gecikebilir; bu,
        durumu HEMEN COOLDOWN'a zorlar ki bir sonraki engel icin nav2 temiz
        baslasin."""
        if self._reset_pub is None:
            return
        msg = Bool()
        msg.data = True
        self._reset_pub.publish(msg)

    @property
    def manyetik_pusula(self):
        """Manyetik pusula acisi. Surus icin KULLANILMIYOR, sadece kiyas icin."""
        with self._lock:
            return self._pusula

    def bekle_yon(self, timeout=5.0):
        return self._bekle(lambda: self.yon[0] is not None, timeout)

    def bekle_gps(self, timeout=5.0):
        return self._bekle(lambda: self.gps is not None, timeout)

    @staticmethod
    def _bekle(kosul, timeout):
        son = time.time() + timeout
        while time.time() < son:
            if kosul():
                return True
            time.sleep(0.05)
        return False



if __name__ == "__main__":
    # CANLI MONITOR:  python3 ros_kaynak.py
    # Aracin hangi yone baktigini terminalden izlemek icin.
    rk = RosKaynak(node_adi="rtk_ros_kaynak_test").baslat()
    print("[TEST] Dinleniyor...")
    print(f"  yon  ({ODOM_TOPIC}): {'VAR' if rk.bekle_yon(5.0) else 'YOK - LIO-SAM calismiyor'}")
    print(f"  gps  ({FIX_TOPIC}): {'VAR' if rk.bekle_gps(5.0) else 'YOK - mavros calismiyor'}")
    print()
    print("  LIO   : LIO-SAM ham acisi (kuzeye gore DEGIL, cerceve keyfi)")
    print("  COG   : GPS gidis yonu (gercek, ama sadece hareket ederken)")
    print("  OFSET : COG - LIO  (kosarken olculur, LIO'yu gercek yone cevirir)")
    print("  YON   : LIO + OFSET  -> ARACIN GERCEK YONU (dururken de gecerli)")
    print("  pusula: manyetik pusula, sadece kiyas icin (kullanilmiyor)")
    print("-" * 78)

    # ofset olcumu (main.py ile ayni mantik: unutmali dairesel ortalama)
    UNUT = 0.98
    o_sin = o_cos = o_n = 0.0
    try:
        while True:
            lio, yas = rk.yon
            g = rk.gps
            cog = g.cog if g is not None else None

            if cog is not None and lio is not None:
                fark = (cog - lio + 540.0) % 360.0 - 180.0
                o_sin = o_sin * UNUT + math.sin(math.radians(fark))
                o_cos = o_cos * UNUT + math.cos(math.radians(fark))
                o_n = o_n * UNUT + 1.0

            ofset = None
            if o_n >= 8 and math.hypot(o_sin, o_cos) / o_n > 0.85:
                ofset = (math.degrees(math.atan2(o_sin, o_cos)) + 360.0) % 360.0

            if lio is not None and ofset is not None:
                yon_txt = f"{(lio + ofset) % 360.0:6.1f}"
            elif cog is not None:
                yon_txt = f"{cog:6.1f}*"      # * = COG'dan, sadece hareket ederken
            else:
                yon_txt = "   ?  "

            lio_txt = f"{lio:6.1f}" if lio is not None else "   -  "
            cog_txt = f"{cog:6.1f}" if cog is not None else "   -  "
            ofs_txt = f"{ofset:6.1f}" if ofset is not None else " olcul"
            pus = rk.manyetik_pusula
            pus_txt = f"{pus:5.1f}" if pus is not None else "  -  "
            hiz_txt = f"{g.hiz:4.2f}" if g is not None else " -  "

            print(f"YON {yon_txt} | LIO {lio_txt}  COG {cog_txt}  OFSET {ofs_txt} | "
                  f"hiz {hiz_txt} m/s  pusula {pus_txt}  fix {rk.fix_type}")
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        rk.kapat()
