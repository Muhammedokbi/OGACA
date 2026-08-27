#!/usr/bin/env python3
"""Bu klasordeki CSV'leri izler, degisen/eklenen olursa rota_uret.py'yi
OTOMATIK yeniden calistirir; track_editor.html'i de yerel bir http
sunucusundan sunar.

Neden gerekli: track_editor.html file:// ile acilirsa fetch() CORS
yuzunden calismaz, sayfa degisikligi KENDI BASINA fark edemez. Bu script
sayfayi http://localhost uzerinden sundugu icin sayfa (track_editor.html
icindeki kucuk script) birkac saniyede bir track_data.js/routes_data.js
degisti mi diye sorabiliyor ve SADECE gercekten degisince kendini
yeniliyor (gereksiz yere kamerayi/gorunumu sifirlamaz).

Calistir:
    python3 sunucu.py
Sonra tarayicida ac:
    http://localhost:8010/track_editor.html
Durdurmak icin: Ctrl+C
"""
import glob
import http.server
import json
import os
import re
import socketserver
import threading
import time

import rota_uret

DIZIN = os.path.dirname(os.path.abspath(__file__))
PORT = 8010
POLL_S = 1.0

# track_editor.src.js'deki "Kaydet" butonu buraya POST atar - SADECE
# "--rota--....csv" adiyla eslesen (mevcut) dosyalara, dizin disina TASMADAN
# (path traversal) yazilmasina izin verilir.
GECERLI_DOSYA_ADI = re.compile(r"^--rota--[^/\\]+\.csv$")


def _csv_imzasi():
    imza = {}
    for yol in glob.glob(os.path.join(DIZIN, "*.csv")):
        try:
            imza[yol] = os.path.getmtime(yol)
        except OSError:
            pass
    return imza


def _izleyici():
    onceki = _csv_imzasi()
    rota_uret.uret()
    while True:
        time.sleep(POLL_S)
        simdi = _csv_imzasi()
        if simdi != onceki:
            onceki = simdi
            print("[INFO] CSV degisikligi algilandi, yeniden uretiliyor...")
            try:
                rota_uret.uret()
            except Exception as exc:
                print(f"[HATA] uretim basarisiz: {exc}")


class _Handler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=DIZIN, **kwargs)

    def log_message(self, format, *args):
        pass  # konsolu her istekte kirletmesin

    def end_headers(self):
        # track_data.js/routes_data.js tarayicida ONBELLEKLENMESIN - yoksa
        # degisiklik algilama fetch'i bayat veriyi karsilastirir.
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def _json_yanit(self, kod, veri):
        gövde = json.dumps(veri, ensure_ascii=False).encode("utf-8")
        self.send_response(kod)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(gövde)))
        self.end_headers()
        self.wfile.write(gövde)

    def do_POST(self):
        if self.path != "/kaydet":
            self._json_yanit(404, {"hata": "bilinmeyen uc nokta"})
            return
        try:
            uzunluk = int(self.headers.get("Content-Length", "0"))
            veri = json.loads(self.rfile.read(uzunluk).decode("utf-8"))
            dosya_adi = veri["dosya"]
            noktalar = veri["noktalar"]
        except (ValueError, KeyError, json.JSONDecodeError):
            self._json_yanit(400, {"hata": "gecersiz istek govdesi"})
            return

        if not GECERLI_DOSYA_ADI.match(dosya_adi):
            self._json_yanit(400, {"hata": "gecersiz dosya adi"})
            return
        yol = os.path.join(DIZIN, dosya_adi)
        if not os.path.isfile(yol):
            self._json_yanit(404, {"hata": "dosya mevcut degil (yeni dosya olusturulmaz)"})
            return

        try:
            gecici = yol + ".tmp"
            with open(gecici, "w", newline="", encoding="utf-8") as f:
                f.write("latitude,longitude\n")
                for lat, lon in noktalar:
                    f.write(f"{float(lat):.8f},{float(lon):.8f}\n")
            os.replace(gecici, yol)
        except (OSError, TypeError, ValueError) as exc:
            self._json_yanit(500, {"hata": f"yazilamadi: {exc}"})
            return

        print(f"[KAYDET] {dosya_adi} -> {len(noktalar)} nokta")
        self._json_yanit(200, {"tamam": True, "nokta_sayisi": len(noktalar)})


def main():
    threading.Thread(target=_izleyici, daemon=True).start()
    with socketserver.TCPServer(("0.0.0.0", PORT), _Handler) as httpd:
        print(f"[INFO] http://localhost:{PORT}/track_editor.html")
        print("[INFO] CSV eklerken/degistirirken sayfa birkac saniye icinde otomatik yenilenecek.")
        print("[INFO] Durdurmak icin Ctrl+C.")
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
