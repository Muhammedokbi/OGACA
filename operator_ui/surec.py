"""Adimlari ARKA PLANDA (gizli) calistiran surec yoneticisi.

Terminal penceresi ACILMAZ. Her adim kendi oturumunda (setsid) baslatilir,
ciktisi hem bellekte tutulur hem de operator_ui/loglar/<anahtar>.log dosyasina
yazilir; arayuzden adima tiklayinca canli olarak izlenir.

Durdurma: once tum surec grubuna SIGINT (ROS dugumleri boylece duzgun kapanir),
kisa bir sure sonra hala yasiyorsa SIGTERM, en son SIGKILL.
"""

import os
import signal
import subprocess
import threading
import time
from collections import deque

from adimlar import OGACA_DIZIN, ORTAM

BURASI = os.path.dirname(os.path.abspath(__file__))
LOG_DIZIN = os.path.join(BURASI, "loglar")
SATIR_SINIRI = 4000        # bellekte tutulan en fazla satir sayisi

# ---------------------------------------------------------------------------
# SNAP ORTAM TEMIZLIGI
# Arayuz VS Code'un (snap) terminalinden calistirilirsa ortamda snap'e ait
# kutuphane/modul yollari bulunur ve ROS'un GUI araclari COKER:
#     /snap/core20/.../libpthread.so.0: undefined symbol: __libc_pthread_init
# (olculdu: rviz2 bu yuzden hic acilmadi, cikis kodu 127). Alt surecleri
# baslatmadan once bu degiskenler temizleniyor.
# ---------------------------------------------------------------------------
SILINECEK = ("LOCPATH", "GTK_PATH", "GTK_EXE_PREFIX", "GTK_IM_MODULE_FILE",
             "GDK_PIXBUF_MODULEDIR", "GDK_PIXBUF_MODULE_FILE", "GIO_MODULE_DIR",
             "GSETTINGS_SCHEMA_DIR", "LD_PRELOAD", "VSCODE_NLS_CONFIG",
             "PYTHONHOME")
YOL_DEGISKENLERI = ("PATH", "LD_LIBRARY_PATH", "PYTHONPATH", "XDG_DATA_DIRS",
                    "XDG_CONFIG_DIRS", "PKG_CONFIG_PATH", "CMAKE_PREFIX_PATH")
KOTU_PARCA = ("/snap/code", "/snap/core", "/snap/gnome")
EV_VARSAYILAN = {"XDG_DATA_HOME": "~/.local/share",
                 "XDG_CONFIG_HOME": "~/.config",
                 "XDG_CACHE_HOME": "~/.cache",
                 "XDG_STATE_HOME": "~/.local/state"}


def temiz_ortam():
    """Snap kirliligi ayiklanmis ortam degiskenleri."""
    ortam = dict(os.environ)

    for ad in list(ortam):
        if ad.startswith("SNAP") or ad in SILINECEK:
            ortam.pop(ad, None)

    for ad in YOL_DEGISKENLERI:
        deger = ortam.get(ad)
        if not deger:
            continue
        parcalar = [p for p in deger.split(":")
                    if p and not any(k in p for k in KOTU_PARCA)]
        if parcalar:
            ortam[ad] = ":".join(parcalar)
        else:
            ortam.pop(ad, None)

    # VS Code snap'i orijinal degeri saklamis olabilir
    for ad in ("XDG_CONFIG_DIRS", "XDG_DATA_DIRS"):
        orijinal = os.environ.get(f"{ad}_VSCODE_SNAP_ORIG")
        if orijinal:
            ortam[ad] = orijinal

    for ad, varsayilan in EV_VARSAYILAN.items():
        if "/snap/" in ortam.get(ad, ""):
            ortam[ad] = os.path.expanduser(varsayilan)

    return ortam


def _betik(adim):
    """Adimin bash betigi: ortam hazirligi + komut.

    Tek bir komutsa `exec` kullanilir: sinyal (SIGINT) dogrudan ROS dugumune
    gider ve cikis kodu gercek koddur. Bilesik komutlarda (`;`, `&&`, `|`)
    exec kalan kismi yutacagi icin kullanilmaz.
    """
    dizin = adim.get("dizin") or OGACA_DIZIN
    komut = adim["komut"]
    on_ek = "" if any(k in komut for k in (";", "&&", "||", "|", "\n")) else "exec "
    return (
        f"cd {dizin}\n"
        f"{ORTAM}\n"
        f"{on_ek}{komut}\n"
    )


class Surec:
    """Tek bir adimin arka plan sureci.

    boru=True  : cikti bir boru (pipe) uzerinden okunur. Arayuz kapaninca
                 borunun okuma ucu kapanir; bu yuzden arayuzle birlikte
                 durdurulacak adimlar icin uygundur.
    boru=False : cikti dogrudan log dosyasina yazilir, arayuz dosyayi takip
                 eder. Arayuz kapansa bile surec yasamaya devam edebilir
                 (ornegin QGIS) - kirik boru yuzunden olmez.
    """

    def __init__(self, adim, boru=True):
        self.adim = adim
        self.boru = boru
        self.anahtar = adim["anahtar"]
        self.p = None
        self.satirlar = deque(maxlen=SATIR_SINIRI)
        self.uretim = 0            # satir sayaci; arayuz degisimi bundan anlar
        self.baslangic = None
        self.bitis_kodu = None
        self._lock = threading.Lock()
        self._dosya = None

    # ------------------------------------------------------------- yasam
    def baslat(self):
        if self.calisiyor():
            return False
        os.makedirs(LOG_DIZIN, exist_ok=True)
        yol = os.path.join(LOG_DIZIN, f"{self.anahtar}.log")
        self._dosya = open(yol, "a", buffering=1, errors="replace")
        damga = time.strftime("%Y-%m-%d %H:%M:%S")
        self._dosya.write(f"\n===== {damga} | {self.adim['komut']} =====\n")

        with self._lock:
            self.satirlar.clear()
            self.uretim += 1
        self._ekle(f"$ {self.adim['komut']}")

        if self.boru:
            cikti_hedefi = subprocess.PIPE
        else:
            # Dosyaya yazmayi surece birakiyoruz; kendi tutamacimizi kapatiyoruz
            # ki ayni satirlar iki kez (hem _ekle hem takip) gorunmesin.
            self._dosya.close()
            self._dosya = None
            baslangic_konumu = os.path.getsize(yol)
            cikti_hedefi = open(yol, "a", buffering=1, errors="replace")

        self.p = subprocess.Popen(
            ["bash", "-c", _betik(self.adim)],
            stdout=cikti_hedefi,
            stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL,
            text=True,
            errors="replace",
            bufsize=1,
            start_new_session=True,      # kendi surec grubu -> topluca durdurulur
            env=temiz_ortam(),
        )
        self.baslangic = time.time()
        self.bitis_kodu = None
        if self.boru:
            threading.Thread(target=self._oku, daemon=True).start()
        else:
            cikti_hedefi.close()         # yazma ucu surecte acik kaldi
            threading.Thread(target=self._takip, args=(yol, baslangic_konumu),
                             daemon=True).start()
        return True

    def _takip(self, yol, konum):
        """Log dosyasini takip eder (boru kullanilmayan surecler icin)."""
        try:
            with open(yol, "r", errors="replace") as f:
                f.seek(konum)
                artik = ""
                while True:
                    parca = f.read()
                    if parca:
                        artik += parca
                        *satirlar, artik = artik.split("\n")
                        for s in satirlar:
                            self._ekle(s)
                    elif not self.calisiyor():
                        break
                    else:
                        time.sleep(0.4)
        except Exception as e:
            self._ekle(f"[arayuz] log takip edilemedi: {e}")
        self.bitis_kodu = self.p.poll()
        self._ekle(f"[arayuz] surec sonlandi (cikis kodu {self.bitis_kodu})")

    def _oku(self):
        p = self.p
        try:
            for satir in p.stdout:
                self._ekle(satir.rstrip("\n"))
        except Exception as e:
            self._ekle(f"[arayuz] cikti okunamadi: {e}")
        kod = p.wait()
        self.bitis_kodu = kod
        self._ekle(f"[arayuz] surec sonlandi (cikis kodu {kod})")
        try:
            if self._dosya:
                self._dosya.close()
        except Exception:
            pass

    def _ekle(self, satir):
        with self._lock:
            self.satirlar.append(satir)
            self.uretim += 1
        try:
            if self._dosya:
                self._dosya.write(satir + "\n")
        except Exception:
            pass

    def calisiyor(self):
        return self.p is not None and self.p.poll() is None

    def zorla_oldur(self):
        """Beklemeden hemen SIGKILL: uygulama kapanirken kullanilir."""
        if self.p is None:
            return
        try:
            os.killpg(os.getpgid(self.p.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass
        except Exception:
            try:
                self.p.kill()
            except Exception:
                pass

    def durdur(self, bekleme=4.0):
        if not self.calisiyor():
            return False
        pid = self.p.pid
        for sinyal, sure in ((signal.SIGINT, bekleme),
                             (signal.SIGTERM, 2.0),
                             (signal.SIGKILL, 1.0)):
            try:
                os.killpg(os.getpgid(pid), sinyal)
            except ProcessLookupError:
                return True
            except Exception:
                try:
                    self.p.send_signal(sinyal)
                except Exception:
                    pass
            son = time.time() + sure
            while time.time() < son:
                if not self.calisiyor():
                    return True
                time.sleep(0.1)
        return not self.calisiyor()

    # -------------------------------------------------------------- cikti
    def cikti(self, son=400):
        with self._lock:
            return list(self.satirlar)[-son:], self.uretim

    def sure(self):
        if self.baslangic is None:
            return 0.0
        return time.time() - self.baslangic


class Yonetici:
    """Tum adimlarin sureclerini tutar."""

    def __init__(self):
        self.surecler = {}

    def al(self, adim):
        s = self.surecler.get(adim["anahtar"])
        if s is None:
            # "ayri" adimlar (QGIS gibi) arayuz kapansa da yasar -> boru yok
            s = Surec(adim, boru=not adim.get("ayri", False))
            self.surecler[adim["anahtar"]] = s
        else:
            # Ayni anahtarla FARKLI bir komut gelmis olabilir (orn. "Teknik
            # Kontrol" ayni "gps" anahtarini farkli bir rota dosyasiyla
            # baslatiyor) - guncellenmezse Surec hep ILK olusturuldugu
            # komutu calistirmaya devam ederdi.
            s.adim = adim
        return s

    def baslat(self, adim):
        return self.al(adim).baslat()

    def durdur(self, adim):
        s = self.surecler.get(adim["anahtar"])
        return s.durdur() if s else False

    def calisiyor_mu(self, anahtar):
        s = self.surecler.get(anahtar)
        return bool(s and s.calisiyor())

    def hepsini_durdur(self, adimlar):
        for adim in adimlar:
            self.durdur(adim)

    def hepsini_oldur(self):
        """Simdiye kadar baslatilmis TUM surecleri BEKLEMEDEN oldurur (SIGKILL).

        hepsini_durdur()'un aksine disaridan adim listesi istemez ve nazik
        SIGINT/SIGTERM kademesini beklemez; boylece arayuz hangi sekilde
        kapanirsa kapansin (X, ESC, SIGTERM, cokme) cagrilan tek bir "her seyi
        hemen kapat" noktasi olur - uzun bekleme yuzunden disaridan zorla
        kapatilip alt sureclerin yetim kalmasi riski kalmaz.
        """
        for s in list(self.surecler.values()):
            try:
                s.zorla_oldur()
            except Exception:
                pass


def terminal_ac(adim):
    """Istege bagli: adimi GORUNUR bir gnome-terminal'de acar.

    Normal akista kullanilmaz; sadece 'Bos ROS terminali' gibi kullanicinin
    kendi elle komut yazmak istedigi durumlar icin.
    """
    dizin = adim.get("dizin") or OGACA_DIZIN
    betik = (
        f"cd {dizin}\n"
        f"{ORTAM}\n"
        f"{adim['komut']}\n"
        f"exec bash\n"
    )
    subprocess.Popen(["gnome-terminal", f"--title={adim['ad']}", "--",
                      "bash", "-c", betik], env=temiz_ortam())


def _ros_calistir(komut, sure):
    """ROS ortaminda kisa bir komut calistirir; (kod, cikti) doner."""
    try:
        p = subprocess.Popen(["bash", "-c", f"{ORTAM}\n{komut}\n"],
                             start_new_session=True, text=True, errors="replace",
                             stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                             env=temiz_ortam())
    except Exception:
        return 1, ""
    try:
        cikti, _ = p.communicate(timeout=sure)
        return p.returncode, cikti or ""
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGKILL)
        except Exception:
            p.kill()
        return 1, ""


def topic_var_mi(topic, sure=3.0):
    """Topic'ten VERI akiyor mu? (tek mesaj bekler)"""
    kod, _ = _ros_calistir(f"ros2 topic echo --once {topic} > /dev/null 2>&1", sure)
    return kod == 0


def topic_yayincisi_var_mi(topic, sure=5.0):
    """Topic'in yayincisi var mi?

    Bazi topic'lerde veri beklemek ise yaramaz: octomap_server /octomap_full'u
    LATCHED (transient local) yayinliyor ve octree bos oldugu surece hicbir sey
    basmiyor; `ros2 topic echo --once` sonsuza kadar bekler. Boyle durumlarda
    'yayinci ayakta mi' sorusu dogru olcudur.
    """
    kod, cikti = _ros_calistir(f"ros2 topic info {topic}", sure)
    if kod != 0:
        return False
    for satir in cikti.splitlines():
        if "Publisher count:" in satir:
            try:
                return int(satir.split(":")[1].strip()) > 0
            except ValueError:
                return False
    return False
