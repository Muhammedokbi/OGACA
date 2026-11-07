import pyzed.sl as sl
from ultralytics import YOLO
import cv2
import numpy as np
import socket
import sys
import threading
import json
import time
import base64
import os
from pathlib import Path

import anthropic

# gps/'deki main.py'nin DUR/SERBEST kanali (engel_durum_kanali.py) ve
# yaya gecidinde "onden gecen var mi" kontrolu icin engel_zed.py'nin
# derinlik-ROI mantigini burada TEKRAR YAZMAK yerine DOGRUDAN import
# ediyoruz - iki yerde ayni mantigin birbirinden sapmasini onlemek icin.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "gps"))
from engel_durum_kanali import EngelDurumIstemcisi          # noqa: E402
from engel_zed import EngelZedDenetleyici                    # noqa: E402
from engel_zed_gozlemci import DurumBirlestirici              # noqa: E402

MODEL_PATH = Path(__file__).parent / "tabela_model.pt"
IMGSZ = 960
CONF = 0.5

# Robotta 2 AYRI fiziksel ZED-M var - engel_zed.py'nin kendi VARSAYILAN_SERI_NO'su
# (14913510) ile AYNI degil. Seri no VERMEDEN sl.Camera().open() cagirmak SDK'nin
# eline gecen HERHANGI BIR kamerayi acmasina (bazen digerinin - engel_zed'in -
# kullandigi kamerayi almaya calisip CAKISMASINA) sebep oluyordu ("tabela zedi
# calismiyor" sikayeti buydu). engel_zed.py'nin serial_number ile ac desenini
# burada da uyguluyoruz.
TABELA_ZED_SERI_NO = 10026347

# --- Goruntu paylasimi (arayuz.py'ye gomulu panel icin) ---
# ESKIDEN cv2.imshow ile AYRI BIR PENCERE aciyordu - artik engel_zed_
# gozlemci.py'nin GORUNTU_DOSYASI yontemiyle AYNI sekilde calisiyor: her
# karede son goruntu bu dosyaya yazilir, arayuz.py "TABELA ZED GORUNTUSU"
# panelinde bu dosyayi okuyup gosterir. Ayri pencere YOK.
GORUNTU_DOSYASI = Path(__file__).resolve().parent.parent / "gps" / "logs" / "tabela_zed_goruntu.jpg"
GORUNTU_GENISLIK = 480
GORUNTU_YUKSEKLIK = 270

# arayuz.py "TABELA DURUMU" paneli bu dosyayi okur - NORMALDE bunu uzak
# tabela-tespit PC'sinden TCP ile gelen veriyi alan engel_zed_gozlemci.py
# yazar. Bu makinede zed_tabela.py DOGRUDAN calistirildiginda (TCP karsi
# tarafi yoksa/farkli makinedeyse) panel hep "Tabela yok" kalmasin diye
# ayni dosyaya BURADAN da yaziliyor. DIKKAT: bu SADECE goruntu icin -
# aracin gercekten DURMASINI saglayan DUR/SERBEST kanali (port 5008) hala
# SADECE engel_zed_gozlemci.py'de, o calismiyorsa arac bu tabelaya gore
# durmaz.
TABELA_DURUM_DOSYASI = Path(__file__).resolve().parent.parent / "gps" / "logs" / "tabela_durum.txt"


def tabela_durumu_yaz(metin):
    try:
        os.makedirs(TABELA_DURUM_DOSYASI.parent, exist_ok=True)
        gecici = str(TABELA_DURUM_DOSYASI) + ".tmp"
        with open(gecici, "w", encoding="utf-8") as f:
            f.write(metin)
        os.replace(gecici, TABELA_DURUM_DOSYASI)
    except OSError:
        pass

# --- Mesafe ayari ---
MESAFE_ESIGI = 13.0        # metre - bu degerin altinda tabela kabul edilir

# --- Aracin GERCEKTEN durup gitmesini saglayan DUR/SERBEST kanali ---
# main.py'nin ENGEL_DURUM_PORT'u (bkz. gps/main.py, gps/engel_zed_gozlemci.py) -
# engel_zed_gozlemci.py ile AYNI kanal. Bu makinede ikisi ayni anda ZED
# kamerayi acamayacagi icin (bkz. arayuz.py main()), o calismazken bu
# dogrudan main.py'ye DUR/SERBEST bildirir.
ENGEL_DURUM_IP = "127.0.0.1"
ENGEL_DURUM_PORT = 5008

TRAFIK_ISIGI_SEBEP = "kirmizi_isik"

# yaya_gecidi tabelasi bu mesafeden yakinsa DUR gonderilir, YAYA_BEKLEME_S
# sonra - ONDEN GECEN BIR SEY KALMADIGI DOGRULANINCA - SERBEST gonderilir
# (crossing kontrolu icin engel_zed.EngelZedDenetleyici._depth_engel_mi
# kullanilir, ENGEL_MESAFE_ESIGI_M esigiyle).
YAYA_MESAFE_ESIGI_M = 6.0
YAYA_BEKLEME_S = 10.0
YAYA_KONTROL_ARALIGI_S = 0.5

# --- Gonderim ayarlari ---
# Bolum bazli tek gonderim: tabela ilk goruldugunde BIR KEZ gonderilir,
# karsi taraf ACK donene kadar tekrar denenir. Tabela KAYBOLMA_SURESI kadar
# suredir gorulmuyorsa "bolum" biter; tekrar goruldugunde yeni bolum baslar
# ve yeniden gonderilebilir.
KAYBOLMA_SURESI = 1.5          # saniye - bu sure gorulmezse bolum kapanir
GONDERIM_DENEME = 6            # ACK gelene kadar en fazla kac deneme
GONDERIM_DENEME_ARALIGI = 0.3  # denemeler arasi bekleme (sn)
ACK_BEKLE_SURESI = 1.0         # her denemede ACK icin bekleme suresi (sn)

# --- TCP ayarlari (client modu) ---
# KAPALI: ayri bir uzak "tabela tespit PC"si mimarisi kullanilmiyor - her sey
# bu makinede, dosya bazli (tabela_durum.txt -> gps_log.csv) calisiyor.
# Acik kalirsa hicbir sey dinlemedigi icin surekli "[TCP] baglanamadi"
# gurultusu uretiyordu.
TCP_AKTIF = False
TCP_HEDEF_IP = "192.168.3.100"     # arkadasinin makinesi
TCP_HEDEF_PORT = 5003              # DIKKAT: onun dinledigi portu netlestir
TCP_YENIDEN_BAGLAN = 3.0           # kopunca kac saniyede bir denesin

# Sadece bu tabelalar TCP'den gonderilir VE tabela_durumu_yaz() ile TABELA
# DURUMU paneline yazilir. Bos liste = hepsi. Anlik rota/surus karari icin
# onemli olanlar (yon/dur/isik/yasak vb) - saf hiz limiti sayilari ve
# park_yeri/engelli_park_yeri/iki_yonlu_trafik gibi salt bilgi amacli
# tabelalar route karari degistirmedigi icin DISINDA birakildi.
GONDERILECEK_TABELALAR = [
    "dur", "durak", "girilmez", "dikkat_calisma", "kavsak",
    "yaya_gecidi", "tunel",
    "trafik_isigi_kirmizi", "trafik_isigi_yesil",
    "park_yasak", "park_yasak_2",
    "ileri_mecburi_yon", "ileri_v_sag_mecburi_yon", "ileri_v_sol_mecburi_yon",
    "ileriden_saga_mecburi_don", "ileriden_sola_mecburi_don",
    "sag_mecburi_don", "sol_mecburi_don",
    "saga_donulmez", "sola_donulmez",
]

# Durum dosyasina/panele yazilan okunakli Turkce etiketler - ham sinif adi
# (alt cizgili) yerine. Listede olmayan bir sinif (olmamasi lazim, GONDERI-
# LECEK_TABELALAR ile ayni kumeyi kapsiyor) ham adiyla gosterilir.
TABELA_GORUNUR_AD = {
    "dur": "DUR",
    "durak": "Durak",
    "girilmez": "Girilmez",
    "dikkat_calisma": "Dikkat - yol calismasi",
    "kavsak": "Kavsak",
    "yaya_gecidi": "Yaya gecidi",
    "tunel": "Tunel",
    "trafik_isigi_kirmizi": "Kirmizi isik",
    "trafik_isigi_yesil": "Yesil isik",
    "park_yasak": "Park yasak",
    "park_yasak_2": "Park yasak",
    "ileri_mecburi_yon": "Ileri mecburi yon",
    "ileri_v_sag_mecburi_yon": "Ileri veya sag mecburi yon",
    "ileri_v_sol_mecburi_yon": "Ileri veya sol mecburi yon",
    "ileriden_saga_mecburi_don": "Ileriden saga mecburi donus",
    "ileriden_sola_mecburi_don": "Ileriden sola mecburi donus",
    "sag_mecburi_don": "Saga mecburi donus",
    "sol_mecburi_don": "Sola mecburi donus",
    "saga_donulmez": "Saga donulmez",
    "sola_donulmez": "Sola donulmez",
}

# --- Gunes / backlight filtresi ---
# KALDIRILDI: parlak/arka isikli (backlight) nesneleri eleyen filtre test
# sirasinda (parlak telefon/tablet ekranindaki tabela gorselleri) gecerli
# tespitleri de eliyordu. CLAHE kontrast duzeltmesi hala aktif.
CLAHE_KULLAN = True
CLAHE_CLIP = 2.5
# MODUL SEVIYESINDE (calistir() icinde DEGIL) - kontrast_duzelt() ayri bir
# fonksiyon oldugu icin buna GLOBAL olarak erisiyor. calistir()'in icine
# tasinirsa (daha once oldugu gibi) "NameError: name 'clahe' is not defined"
# hatasi verir - sahada bu hatayla karsilasildi, boyle duzeltildi.
clahe = cv2.createCLAHE(clipLimit=CLAHE_CLIP, tileGridSize=(8, 8))

# --- LLM dogrulama ayarlari ---
# YOLO bir tabela algiladiginda, gondermeden once kirpilmis goruntuyu
# Claude'a gostererek siniflandirmayi dogrular. Sadece bolumun ilk
# karesinde (arka planda) calisir, kamera dongusunu kilitlemez.
LLM_DOGRULAMA = True
LLM_MODEL = "claude-opus-5"
LLM_ISIM_ACIKLAMA = {
    "yaya_gecidi": "yaya gecidi (zebra gecidi) tabelasi",
    "trafik_isigi_kirmizi": "kirmizi yanan bir trafik isigi",
    "trafik_isigi_yesil": "yesil yanan bir trafik isigi",
}


class TabelaIstemci:
    """Hedef sunucuya baglanir, satir satir JSON gonderir ve ACK bekler.
    Baglanti kopunca arka planda otomatik yeniden baglanir."""

    def __init__(self, ip, port, yeniden_aralik):
        self.ip = ip
        self.port = port
        self.yeniden_aralik = yeniden_aralik
        self.conn = None
        self.kilit = threading.Lock()
        self.calisiyor = True

    def basla(self):
        threading.Thread(target=self._baglan_dongusu, daemon=True).start()

    def _baglan_dongusu(self):
        while self.calisiyor:
            with self.kilit:
                bagli = self.conn is not None

            if not bagli:
                try:
                    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    s.settimeout(2.0)
                    s.connect((self.ip, self.port))
                    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    with self.kilit:
                        self.conn = s
                    print(f"[TCP] baglandi -> {self.ip}:{self.port}")
                except OSError as e:
                    print(f"[TCP] baglanamadi ({e}), tekrar denenecek")

            time.sleep(self.yeniden_aralik)

    def bagli_mi(self):
        with self.kilit:
            return self.conn is not None

    def _kopar(self):
        with self.kilit:
            if self.conn:
                try:
                    self.conn.close()
                except OSError:
                    pass
                self.conn = None

    def gonder_ack_bekle(self, veri, ack_zaman_asimi):
        """Tek paket gonderir, karsi taraftan 'ACK\\n' gelirse True doner.
        ACK gelmezse (zaman asimi/baglanti hatasi) False doner."""
        with self.kilit:
            conn = self.conn
        if conn is None:
            return False

        paket = (json.dumps(veri, ensure_ascii=False) + "\n").encode("utf-8")
        try:
            conn.sendall(paket)
            conn.settimeout(ack_zaman_asimi)
            cevap = conn.recv(64)
            if not cevap:
                raise OSError("baglanti karsi taraftan kapatildi")
            return cevap.strip().startswith(b"ACK")
        except socket.timeout:
            print("[TCP] ACK zaman asimina ugradi")
            return False
        except OSError as e:
            print(f"[TCP] baglanti koptu ({e})")
            self._kopar()
            return False

    def bolum_gonder(self, veri, deneme, deneme_araligi, ack_zaman_asimi):
        """Bolum basina TEK BASARILI gonderim: ACK gelene kadar dener,
        basarili olunca durur. Basarili denemeyi True/False olarak dondurur."""
        for i in range(deneme):
            if self.gonder_ack_bekle(veri, ack_zaman_asimi):
                return True
            if i < deneme - 1:
                time.sleep(deneme_araligi)
        return False

    def kapat(self):
        self.calisiyor = False
        self._kopar()


def kontrast_duzelt(bgr):
    """Parlaklik kanalina CLAHE uygular, renkleri bozmaz."""
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
    l, a, b = cv2.split(lab)
    l = clahe.apply(l)
    return cv2.cvtColor(cv2.merge((l, a, b)), cv2.COLOR_LAB2BGR)


def goruntu_yaz(frame):
    """Son islenmis kareyi GORUNTU_DOSYASI'na yazar (arayuz.py bunu okuyup
    kendi panelinde gosterir). cv2.imwrite uzantidan codec secer, o yuzden
    gecici dosya da ayni ".jpg" uzantisini korur."""
    try:
        kucuk = cv2.resize(frame, (GORUNTU_GENISLIK, GORUNTU_YUKSEKLIK))
        kok, uzanti = os.path.splitext(GORUNTU_DOSYASI)
        gecici = f"{kok}.tmp{uzanti}"
        cv2.imwrite(gecici, kucuk)
        os.replace(gecici, GORUNTU_DOSYASI)
    except Exception as e:
        print(f"[GORUNTU] yazilamadi: {e}")


def mesafe_olc(depth_np, x1, y1, x2, y2):
    """Kutu merkezindeki kucuk alandan medyan mesafe (metre)."""
    cx = int((x1 + x2) / 2)
    cy = int((y1 + y2) / 2)
    r = max(3, int(min(x2 - x1, y2 - y1) / 6))

    h, w = depth_np.shape
    yy1, yy2 = max(0, cy - r), min(h, cy + r)
    xx1, xx2 = max(0, cx - r), min(w, cx + r)

    patch = depth_np[yy1:yy2, xx1:xx2]
    gecerli = patch[np.isfinite(patch)]
    gecerli = gecerli[gecerli > 0]

    if gecerli.size == 0:
        return None
    return float(np.median(gecerli))


def llm_dogrula(kirpilmis_bgr, isim, model, client):
    """Kirpilmis tabela goruntusunu Claude'a gosterip siniflandirmayi
    dogrular. Belirsizlik/hata durumunda False doner (guvenli taraf:
    gonderme)."""
    aciklama = LLM_ISIM_ACIKLAMA.get(isim, isim)
    ok, buf = cv2.imencode(".jpg", kirpilmis_bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if not ok:
        return False
    b64 = base64.standard_b64encode(buf.tobytes()).decode("utf-8")

    try:
        response = client.messages.create(
            model=model,
            max_tokens=16,
            system=(
                "Sana trafik tabelasi/isigi tespit sistemi tarafindan kirpilmis "
                "bir goruntu verilecek. Sadece EVET ya da HAYIR yaz, baska hicbir "
                "sey yazma."
            ),
            messages=[{
                "role": "user",
                "content": [
                    {
                        "type": "image",
                        "source": {
                            "type": "base64",
                            "media_type": "image/jpeg",
                            "data": b64,
                        },
                    },
                    {
                        "type": "text",
                        "text": f"Bu goruntude gercekten {aciklama} var mi?",
                    },
                ],
            }],
        )
        metin = "".join(b.text for b in response.content if b.type == "text").strip().upper()
        return metin.startswith("EVET")
    except anthropic.APIError as e:
        print(f"[LLM] dogrulama hatasi, guvenli taraf -> gonderilmeyecek: {e}")
        return False


def yaya_bekle_ve_serbest_birak(birlestirici, son_depth, kayit):
    """yaya_gecidi DUR'undan sonra ayri thread'de calisir: once
    YAYA_BEKLEME_S kadar bekler, sonra ZED'in onunden gecen bir sey
    kalmayana kadar (son_depth["veri"] - ana donguden PAYLASILAN en son
    derinlik karesi, kamerayi burada TEKRAR grab ETMIYORUZ, sl.Camera
    thread-safe degil) periyodik kontrol edip SERBEST birakir."""
    time.sleep(YAYA_BEKLEME_S)

    while True:
        depth_np = son_depth.get("veri")
        if depth_np is None or not EngelZedDenetleyici._depth_engel_mi(depth_np):
            break
        print("[YAYA] ZED onunden hala bir sey geciyor, bekleniyor...")
        time.sleep(YAYA_KONTROL_ARALIGI_S)

    birlestirici.serbest("yaya_gecidi")
    tabela_durumu_yaz("Yaya gecidi - yol acik, hareket serbest")
    print("[YAYA] yol acik -> SERBEST.")
    kayit["durum"] = "gonderildi"


def bolum_isle_arkaplanda(istemci, llm_client, isim, skor, m, kirpilmis_bgr, kayit):
    """Bir bolumun ilk karesinde tetiklenir: once LLM ile dogrular, sonra
    ACK gelene kadar tek seferlik gonderimi dener. Kamera/YOLO dongusunu
    bloklamamak icin ayri thread'de calisir."""
    simdi = time.time()

    if LLM_DOGRULAMA:
        if not llm_dogrula(kirpilmis_bgr, isim, LLM_MODEL, llm_client):
            print(f"[LLM REDDETTI] {isim} - gonderilmeyecek")
            kayit["durum"] = "yok"   # bir sonraki karede tekrar denensin
            return
        print(f"[LLM DOGRULADI] {isim}")

    veri = {
        "zaman": simdi,
        "tabela": isim,
        "guven": round(skor, 3),
        "mesafe_m": round(m, 2),
    }

    basarili = istemci.bolum_gonder(
        veri, GONDERIM_DENEME, GONDERIM_DENEME_ARALIGI, ACK_BEKLE_SURESI)

    if basarili:
        kayit["durum"] = "gonderildi"
        print(f"[GONDERILDI+ACK] {isim}  {skor:.2f}  {m:.2f} m")
    else:
        kayit["durum"] = "yok"   # basarisiz oldu, hala goruluyorsa tekrar denensin
        print(f"[GONDERILEMEDI] {isim} - {GONDERIM_DENEME} deneme sonunda ACK alinamadi")


def calistir():

    # --- Kurulum ---
    model = YOLO(str(MODEL_PATH))

    anthropic_anahtari_var = bool(
        os.environ.get("ANTHROPIC_API_KEY") or os.environ.get("ANTHROPIC_AUTH_TOKEN"))
    llm_client = (anthropic.Anthropic()
                  if LLM_DOGRULAMA and anthropic_anahtari_var else None)
    if LLM_DOGRULAMA and not anthropic_anahtari_var:
        print("[LLM] UYARI: ANTHROPIC_API_KEY / ANTHROPIC_AUTH_TOKEN tanimli degil, "
              "dogrulama istekleri basarisiz olacak (guvenli taraf: gonderilmeyecek).")

    zed = sl.Camera()
    init = sl.InitParameters()
    init.camera_resolution = sl.RESOLUTION.HD720
    init.camera_fps = 30
    # NEURAL ilk acilista TensorRT motorunu kurana kadar DAKIKALARCA takilir
    # (sahada "cok gec aciliyor" sikayeti buydu). gps/engel_zed.py de AYNI
    # sebeple ULTRA kullaniyor (aninda acilir, motor gerektirmez) - burada
    # derinlik sadece esik-tabanli mesafe/gecis kontrolu icin kullanildigindan
    # (mesafe_olc, yaya crossing kontrolu) NEURAL'in ekstra hassasiyeti
    # gerekmiyor.
    init.depth_mode = sl.DEPTH_MODE.ULTRA
    init.coordinate_units = sl.UNIT.METER
    if TABELA_ZED_SERI_NO:
        init.input.set_from_serial_number(TABELA_ZED_SERI_NO)

    if zed.open(init) != sl.ERROR_CODE.SUCCESS:
        print(f"ZED (S/N {TABELA_ZED_SERI_NO}) acilamadi. Kablo/izinleri ve "
              "dogru kameranin baglanip baglanmadigini kontrol et.")
        exit(1)

    os.makedirs(os.path.dirname(GORUNTU_DOSYASI), exist_ok=True)

    image = sl.Mat()
    depth = sl.Mat()
    runtime = sl.RuntimeParameters()

    # tabela adi -> {"son_gorulme": t, "durum": "yok" | "isleniyor" | "gonderildi"}
    bolumler = {}

    istemci = None
    if TCP_AKTIF:
        istemci = TabelaIstemci(TCP_HEDEF_IP, TCP_HEDEF_PORT, TCP_YENIDEN_BAGLAN)
        istemci.basla()

    # main.py'ye DUR/SERBEST bildiren kanal (kirmizi isik / yaya gecidi).
    istemci_engel = EngelDurumIstemcisi(ENGEL_DURUM_IP, ENGEL_DURUM_PORT).basla()
    birlestirici = DurumBirlestirici(istemci_engel)

    # Ana dongunun her karede yazdigi, yaya_bekle_ve_serbest_birak thread'inin
    # OKUDUGU en son derinlik karesi - sl.Camera thread-safe olmadigi icin bu
    # thread KENDI grab()'ini yapmiyor, PAYLASILAN son kareyi kullaniyor.
    son_depth = {"veri": None}

    print(f"Basladi. Goruntu {GORUNTU_DOSYASI} adresine yaziliyor (arayuz.py'de gosterilir).")

    try:
        while True:
            if zed.grab(runtime) != sl.ERROR_CODE.SUCCESS:
                continue

            zed.retrieve_image(image, sl.VIEW.LEFT)
            zed.retrieve_measure(depth, sl.MEASURE.DEPTH)

            frame = cv2.cvtColor(image.get_data(), cv2.COLOR_BGRA2BGR)
            depth_np = depth.get_data()
            son_depth["veri"] = depth_np

            girdi = kontrast_duzelt(frame) if CLAHE_KULLAN else frame

            results = model(girdi, imgsz=IMGSZ, conf=CONF, verbose=False)
            annotated = results[0].plot()

            simdi = time.time()
            gorulenler = set()

            for box in results[0].boxes:
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                isim = model.names[int(box.cls)]
                skor = float(box.conf)

                m = mesafe_olc(depth_np, x1, y1, x2, y2)

                # mesafe okunamadi
                if m is None:
                    cv2.putText(annotated, "mesafe yok", (int(x2) + 5, int(y1) + 25),
                                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (150, 150, 150), 2)
                    continue

                # esikten uzak
                if m > MESAFE_ESIGI:
                    cv2.putText(annotated, f"{m:.2f} m", (int(x2) + 5, int(y1) + 25),
                                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (150, 150, 150), 2)
                    continue

                # --- esik icinde: bolum bazli tek gonderim ---
                gonder = (not GONDERILECEK_TABELALAR
                          or isim in GONDERILECEK_TABELALAR)
                gorulenler.add(isim)

                kayit = bolumler.setdefault(
                    isim, {"son_gorulme": simdi, "durum": "yok"})
                kayit["son_gorulme"] = simdi

                # --- Kirmizi/yesil isik: main.py'ye DOGRUDAN DUR/SERBEST.
                # Statesiz - engel_zed_gozlemci.py'deki ORIJINAL davranisla ayni:
                # kirmizi goruldukce DUR tekrarlanir, sadece yesil GORULDUGUNDE
                # (kirmizinin kaybolmasiyla DEGIL) SERBEST birakilir. ---
                if isim == "trafik_isigi_kirmizi":
                    birlestirici.dur(TRAFIK_ISIGI_SEBEP)
                elif isim == "trafik_isigi_yesil":
                    birlestirici.serbest(TRAFIK_ISIGI_SEBEP)

                renk = (0, 255, 0) if kayit["durum"] == "gonderildi" else (0, 165, 255)

                cv2.putText(annotated, f"{m:.2f} m", (int(x2) + 5, int(y1) + 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 255), 3)
                cv2.putText(annotated, "TABELA ALGILANDI", (int(x1), int(y2) + 35),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, renk, 2)

                if gonder:
                    gorunur_ad = TABELA_GORUNUR_AD.get(isim, isim)
                    tabela_durumu_yaz(f"{gorunur_ad} - algilandi ({m:.2f} m)")

                # --- yaya_gecidi: YAYA_MESAFE_ESIGI_M yakinsa DUR, YAYA_BEKLEME_S
                # sonra - ZED onunden gecen kalmadigi dogrulanana kadar - SERBEST
                # gonderilmez (bkz. yaya_bekle_ve_serbest_birak). Bolum takibi
                # icin ayri bir sentetik anahtar kullanilir ("yaya_gecidi__dur")
                # ki yukaridaki TCP-gonderim bolumuyle ("yaya_gecidi") CAKISMASIN.
                # Genel "algilandi" yazisindan SONRA calisir ki DUR/bekleme
                # mesaji uzerine yazsin, aninda "algilandi" ile ezilmesin. ---
                if isim == "yaya_gecidi" and m <= YAYA_MESAFE_ESIGI_M:
                    yaya_kayit = bolumler.setdefault(
                        "yaya_gecidi__dur", {"son_gorulme": simdi, "durum": "yok"})
                    yaya_kayit["son_gorulme"] = simdi
                    if yaya_kayit["durum"] == "yok":
                        yaya_kayit["durum"] = "isleniyor"
                        birlestirici.dur("yaya_gecidi")
                        print(f"[YAYA] {m:.2f} m yakinda -> DUR, {YAYA_BEKLEME_S:g} "
                              "sn sonra yol kontrol edilecek.")
                        threading.Thread(
                            target=yaya_bekle_ve_serbest_birak,
                            args=(birlestirici, son_depth, yaya_kayit),
                            daemon=True,
                        ).start()
                    if yaya_kayit["durum"] == "isleniyor":
                        tabela_durumu_yaz(
                            f"Yaya gecidi {m:.2f} m - DUR (yol kontrol ediliyor)")

                if gonder and kayit["durum"] == "yok":
                    if istemci and istemci.bagli_mi():
                        kayit["durum"] = "isleniyor"
                        xi1, yi1 = max(0, int(x1)), max(0, int(y1))
                        xi2, yi2 = min(frame.shape[1], int(x2)), min(frame.shape[0], int(y2))
                        kirpilmis = frame[yi1:yi2, xi1:xi2].copy()
                        threading.Thread(
                            target=bolum_isle_arkaplanda,
                            args=(istemci, llm_client, isim, skor, m, kirpilmis, kayit),
                            daemon=True,
                        ).start()
                    elif not istemci:
                        print(f"[TCP KAPALI] {isim}  {skor:.2f}  {m:.2f} m")
                    else:
                        print(f"[TCP BAGLI DEGIL] {isim}")

            # bolumu kapat: bir sure gorulmeyen tabelalar sifirlanir, tekrar
            # goruldugunde yeni bolum olarak yeniden gonderilebilir
            for isim, kayit in bolumler.items():
                if isim in gorulenler:
                    continue
                if kayit["durum"] != "isleniyor" and (simdi - kayit["son_gorulme"]) > KAYBOLMA_SURESI:
                    kayit["durum"] = "yok"

            goruntu_yaz(annotated)
    finally:
        if istemci:
            istemci.kapat()
        istemci_engel.kapat()
        zed.close()


if __name__ == "__main__":
    calistir()
