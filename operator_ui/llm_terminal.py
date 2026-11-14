"""Arayuz icinde yerel Ollama modelleriyle sohbet terminali."""
import json
import threading
import urllib.error
import urllib.request
import tkinter as tk
from tkinter import ttk


OLLAMA_URL = "http://127.0.0.1:11434"
ARKA = "#1e1e1e"
KART = "#2b2b2b"
YAZI = "#e6e6e6"
SOLUK = "#9a9a9a"
MAVI = "#388bfd"


class LlmTerminal:
    """Yerel Ollama API'sine baglanan, robot surusunden bagimsiz terminal."""

    def __init__(self, ust, baslik_font, kucuk_font, mono_font):
        self.gecmis = []
        self.modeller = []
        self.istek_suruyor = False

        self.kart = tk.LabelFrame(
            ust, text="LLM-Ogaca", bg=ARKA, fg=MAVI,
            font=baslik_font, padx=8, pady=6)
        self.kart.pack(fill="both", expand=True, pady=(10, 0))

        ust_satir = tk.Frame(self.kart, bg=ARKA)
        ust_satir.pack(fill="x")
        self.durum = tk.Label(ust_satir, text="Yerel modeller aranıyor…",
                              bg=ARKA, fg=SOLUK, font=kucuk_font, anchor="w")
        self.durum.pack(side="left", fill="x", expand=True)
        self.model_secimi = ttk.Combobox(
            ust_satir, state="disabled", width=24, font=kucuk_font)
        self.model_secimi.pack(side="right")

        govde = tk.Frame(self.kart, bg=KART)
        govde.pack(fill="both", expand=True, pady=(6, 4))
        kaydirma = tk.Scrollbar(govde)
        kaydirma.pack(side="right", fill="y")
        self.cikti = tk.Text(
            govde, height=7, bg="#0d0d0d", fg=YAZI, font=mono_font,
            relief="flat", wrap="word", state="disabled",
            yscrollcommand=kaydirma.set)
        self.cikti.pack(side="left", fill="both", expand=True)
        kaydirma.config(command=self.cikti.yview)

        alt = tk.Frame(self.kart, bg=ARKA)
        alt.pack(fill="x")
        self.girdi = tk.Entry(
            alt, bg="#333", fg=YAZI, insertbackground=YAZI,
            relief="flat", font=kucuk_font)
        self.girdi.pack(side="left", fill="x", expand=True, ipady=5)
        self.girdi.bind("<Return>", self._gonder)
        self.gonder_btn = tk.Button(
            alt, text="Gönder", command=self._gonder, bg=MAVI, fg="white",
            relief="flat", padx=10, font=kucuk_font, state="disabled")
        self.gonder_btn.pack(side="left", padx=(6, 0))
        tk.Button(alt, text="Temizle", command=self._temizle,
                  bg="#333", fg=YAZI, relief="flat", padx=8,
                  font=kucuk_font).pack(side="left", padx=(6, 0))

        self._ekle("Sistem", "Yerel Ollama sohbeti. Robot kontrol komutu göndermez.")
        threading.Thread(target=self._modelleri_bul, daemon=True).start()

    @staticmethod
    def _istek(yol, veri=None):
        govde = None if veri is None else json.dumps(veri).encode("utf-8")
        headers = {"Content-Type": "application/json"} if govde else {}
        req = urllib.request.Request(OLLAMA_URL + yol, data=govde,
                                     headers=headers)
        with urllib.request.urlopen(req, timeout=4 if govde is None else 180) as yanit:
            return json.loads(yanit.read().decode("utf-8"))

    def _modelleri_bul(self):
        try:
            tags = self._istek("/api/tags").get("models", [])
            ps = self._istek("/api/ps").get("models", [])
            modeller = sorted({m.get("name") or m.get("model")
                               for m in tags if m.get("name") or m.get("model")})
            calisan = {m.get("name") or m.get("model")
                       for m in ps if m.get("name") or m.get("model")}
            self.kart.after(0, lambda: self._modeller_yuklendi(modeller, calisan))
        except Exception as exc:
            self.kart.after(0, lambda hata=str(exc): self._baglanti_yok(hata))

    def _modeller_yuklendi(self, modeller, calisan):
        self.modeller = modeller
        if not modeller:
            self.durum.config(text="Ollama bağlı · indirilmiş model yok", fg=SOLUK)
            return
        self.model_secimi.configure(values=modeller, state="readonly")
        varsayilan = next((m for m in modeller if m.startswith("qwen2.5-coder:7b")),
                          modeller[0])
        self.model_secimi.set(varsayilan)
        hazir = f"{len(modeller)} model kurulu"
        if calisan:
            hazir += " · bellekte: " + ", ".join(sorted(calisan))
        else:
            hazir += " · model ilk mesajda yüklenir"
        self.durum.config(text=hazir, fg="#3fb950")
        self.gonder_btn.config(state="normal")
        self.girdi.focus_set()

    def _baglanti_yok(self, hata):
        self.durum.config(text="Ollama'ya bağlanılamadı", fg="#f85149")
        self._ekle("Sistem", f"Yerel Ollama servisi erişilemiyor: {hata}")

    def _ekle(self, kim, metin):
        self.cikti.configure(state="normal")
        self.cikti.insert("end", f"{kim}: {metin}\n\n")
        self.cikti.see("end")
        self.cikti.configure(state="disabled")

    def _temizle(self):
        self.gecmis.clear()
        self.cikti.configure(state="normal")
        self.cikti.delete("1.0", "end")
        self.cikti.configure(state="disabled")

    def _gonder(self, _olay=None):
        mesaj = self.girdi.get().strip()
        model = self.model_secimi.get()
        if not mesaj or not model or self.istek_suruyor:
            return "break"
        self.girdi.delete(0, "end")
        self._ekle("Sen", mesaj)
        self.gecmis.append({"role": "user", "content": mesaj})
        self.istek_suruyor = True
        self.gonder_btn.config(state="disabled", text="Yanıtlıyor…")
        self.durum.config(text=f"{model} yanıt üretiyor…", fg="#d29922")
        threading.Thread(target=self._sohbet, args=(model,), daemon=True).start()
        return "break"

    def _sohbet(self, model):
        try:
            sonuc = self._istek("/api/chat", {
                "model": model,
                "messages": self.gecmis.copy(),
                "stream": False,
            })
            yanit = sonuc.get("message", {}).get("content", "").strip()
            hata = None
        except Exception as exc:
            yanit, hata = "", str(exc)
        self.kart.after(0, lambda: self._yanit_geldi(model, yanit, hata))

    def _yanit_geldi(self, model, yanit, hata):
        self.istek_suruyor = False
        self.gonder_btn.config(state="normal", text="Gönder")
        if hata:
            if self.gecmis and self.gecmis[-1]["role"] == "user":
                self.gecmis.pop()
            self.durum.config(text="Model yanıtı alınamadı", fg="#f85149")
            self._ekle("Sistem", hata)
            return
        self.gecmis.append({"role": "assistant", "content": yanit})
        self._ekle(model, yanit or "(boş yanıt)")
        self.durum.config(text=f"Hazır · {model}", fg="#3fb950")
