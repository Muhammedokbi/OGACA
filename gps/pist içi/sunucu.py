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
import os
import socketserver
import threading
import time

import rota_uret

DIZIN = os.path.dirname(os.path.abspath(__file__))
PORT = 8010
POLL_S = 1.0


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
