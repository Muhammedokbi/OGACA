"""Tabela verisi alici (receiver).

zed_tabela.py'nin gonderdigi tek satirlik JSON paketlerini dinler,
her paket icin hemen "ACK\\n" doner (gonderici tarafin bolum bazli tek
gonderim + yeniden deneme mantigi bu ACK'a dayanir), ve gelen tabelayi
isler (burada sadece yazdiriyor - kendi mantiginizi 'isle()' icine
ekleyin).

Birden fazla gonderici/yeniden baglanma senaryosunu tolere eder: her
baglanti kendi thread'inde islenir, koparsa sunucu yeni baglanti
bekler.
"""

import socket
import threading
import json

DINLE_IP = "0.0.0.0"     # tum arayuzlerden baglanti kabul et
DINLE_PORT = 5003        # zed_tabela.py'deki TCP_HEDEF_PORT ile ayni olmali


def isle(veri: dict):
    """Gelen bir tabela paketini isleyin. Su an sadece ekrana yazdiriyor."""
    print(f"[ALINDI] tabela={veri.get('tabela')}  "
          f"guven={veri.get('guven')}  mesafe_m={veri.get('mesafe_m')}  "
          f"zaman={veri.get('zaman')}")


def istemciyi_isle(conn: socket.socket, adres):
    print(f"[BAGLANTI] {adres}")
    tampon = b""
    try:
        with conn:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            while True:
                parca = conn.recv(4096)
                if not parca:
                    break
                tampon += parca

                while b"\n" in tampon:
                    satir, tampon = tampon.split(b"\n", 1)
                    if not satir.strip():
                        continue
                    try:
                        veri = json.loads(satir.decode("utf-8"))
                    except json.JSONDecodeError as e:
                        print(f"[HATA] gecersiz JSON, ACK gonderilmeyecek: {e}")
                        continue

                    isle(veri)
                    # gonderici tarafi ACK bekliyor - satir okur okumaz hemen dondur
                    conn.sendall(b"ACK\n")
    except OSError as e:
        print(f"[BAGLANTI HATASI] {adres}: {e}")
    finally:
        print(f"[BAGLANTI KAPANDI] {adres}")


def basla():
    sunucu = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sunucu.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sunucu.bind((DINLE_IP, DINLE_PORT))
    sunucu.listen()
    print(f"[DINLENIYOR] {DINLE_IP}:{DINLE_PORT}")

    try:
        while True:
            conn, adres = sunucu.accept()
            threading.Thread(target=istemciyi_isle, args=(conn, adres), daemon=True).start()
    except KeyboardInterrupt:
        print("\n[KAPATILIYOR]")
    finally:
        sunucu.close()


if __name__ == "__main__":
    basla()
