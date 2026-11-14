"""LLM-Ogaca canli yorum paneli.

Sohbet terminali DEGIL: gemma4:12b/izleyici.py bilgisayarda olup biteni
(arac konumu/hizi, ZED engel bildirimi, tabela) izleyip gemma4:12b/karar_loglari.jsonl
dosyasina kisa yorumlar yazar. Bu panel o dosyanin son satirlarini gosterir.
Araca hicbir sey gondermez; sadece okur.
"""
import json
import os
import time
import tkinter as tk

from adimlar import OGACA_DIZIN

KARAR_DOSYASI = os.path.join(OGACA_DIZIN, "gemma4:12b", "karar_loglari.jsonl")
CALISIYOR_BAYAT_S = 60.0     # izleyici en az 20 sn'de bir yorum yazar
YENILEME_MS = 1000
GOSTERILEN_YORUM = 12

ARKA = "#1e1e1e"
KART = "#2b2b2b"
YAZI = "#e6e6e6"
SOLUK = "#9a9a9a"
MAVI = "#388bfd"
YESIL = "#3fb950"
KIRMIZI = "#f85149"


class LlmTerminal:
    """Gemma yorumlarini canli gosteren panel (sinif adi arayuz.py ile uyumlu)."""

    def __init__(self, ust, baslik_font, kucuk_font, mono_font):
        self._boyut = -1

        self.kart = tk.LabelFrame(
            ust, text="LLM-Ogaca", bg=ARKA, fg=MAVI,
            font=baslik_font, padx=8, pady=6)
        self.kart.pack(fill="both", expand=True, pady=(10, 0))

        self.durum = tk.Label(self.kart, text="Yorumcu kapalı", bg=ARKA,
                              fg=SOLUK, font=kucuk_font, anchor="w")
        self.durum.pack(fill="x")

        govde = tk.Frame(self.kart, bg=KART)
        govde.pack(fill="both", expand=True, pady=(6, 0))
        kaydirma = tk.Scrollbar(govde)
        kaydirma.pack(side="right", fill="y")
        self.cikti = tk.Text(
            govde, height=8, bg="#0d0d0d", fg=YAZI, font=mono_font,
            relief="flat", wrap="word", state="disabled",
            yscrollcommand=kaydirma.set)
        self.cikti.pack(side="left", fill="both", expand=True)
        kaydirma.config(command=self.cikti.yview)

        self._yaz("Yorumları görmek için sağ paneldeki "
                  "\"LLM-Ogaca yorumcu\" adımını başlat.")
        self._yenile()

    def _yaz(self, metin):
        self.cikti.configure(state="normal")
        self.cikti.delete("1.0", "end")
        self.cikti.insert("end", metin)
        self.cikti.see("end")
        self.cikti.configure(state="disabled")

    def _son_yorumlar(self, boyut):
        with open(KARAR_DOSYASI, "rb") as f:
            f.seek(max(0, boyut - 16384))
            kuyruk = f.read().decode("utf-8", errors="ignore")
        yorumlar = []
        for satir in kuyruk.splitlines():
            try:
                veri = json.loads(satir)
            except json.JSONDecodeError:
                continue
            # Eski Qwen kayitlarinda ("karar": "YANINA_DON") "yorum" alani yok;
            # onlar egitim verisi olarak dosyada kalir ama panelde gosterilmez.
            metin = veri.get("yorum")
            if metin and (not yorumlar or yorumlar[-1][1] != metin):
                yorumlar.append((veri.get("zaman", 0), metin))
        return yorumlar[-GOSTERILEN_YORUM:]

    def _yenile(self):
        try:
            boyut = os.path.getsize(KARAR_DOSYASI)
            yas = time.time() - os.path.getmtime(KARAR_DOSYASI)
        except OSError:
            boyut, yas = None, None

        if boyut is None or yas > CALISIYOR_BAYAT_S:
            self.durum.config(text="Yorumcu kapalı", fg=SOLUK)
        else:
            self.durum.config(text=f"Çalışıyor · son güncelleme {int(yas)} sn önce",
                              fg=YESIL)
            if boyut != self._boyut:
                self._boyut = boyut
                try:
                    yorumlar = self._son_yorumlar(boyut)
                except OSError:
                    yorumlar = []
                if yorumlar:
                    self._yaz("\n\n".join(
                        f"[{time.strftime('%H:%M:%S', time.localtime(z))}] {m}"
                        for z, m in yorumlar))
        self.kart.after(YENILEME_MS, self._yenile)
