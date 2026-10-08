"""Qwen "golge karar" izleyicisi.

Aracin GERCEK surusune HICBIR SEKILDE karismaz - hicbir kanala (main.py'nin
DUR/SERBEST portu 5008 dahil) veri GONDERMEZ. Sadece: her KARAR_ARALIGI_S
saniyede bir, o anki durumu (gps/logs/gps_*.csv'nin son satiri + tabela
durumu) okuyup Qwen'e "sen olsan ne yapardin?" diye sorar ve cevabini
karar_loglari.jsonl'e ekler. Bu log dosyasi daha sonra egit.py tarafindan
egitim verisi olarak kullanilir (bkz. egit.py).

Calistirma:
    python3 izleyici.py

Not: Bu makinede GPU (8GB) zaten ZED SDK (NEURAL derinlik) ve YOLO ile
paylasiliyor. 1.5B model 4-bit'te ~1-1.5GB VRAM kullanir ama CPU/GPU
zamanlamasinda zed_tabela.py'nin kare hizini yavaslatabilir - onemli
gorursen KARAR_ARALIGI_S'yi artir ya da bu scripti zed_tabela.py CALISMAZKEN
calistir.
"""
import csv
import glob
import json
import os
import time
from pathlib import Path

import torch
from transformers import AutoModelForCausalLM, AutoTokenizer, BitsAndBytesConfig

BURASI = Path(__file__).resolve().parent
OGACA_DIZIN = BURASI.parent
GPS_LOGS = OGACA_DIZIN / "gps" / "logs"
TABELA_DURUM_DOSYASI = GPS_LOGS / "tabela_durum.txt"

TEMEL_MODEL = BURASI / "model"          # indirilen Qwen2.5-1.5B-Instruct
ADAPTER_DIZIN = BURASI / "adapter"      # egit.py'nin yazdigi en son LoRA (varsa)

KARAR_LOG_DOSYASI = BURASI / "karar_loglari.jsonl"
KARAR_ARALIGI_S = 1.0

SISTEM_PROMPT = (
    "Sen OGACA adli otonom bir aracin surus karari danismanisin. Sana aracin "
    "o anki GPS/hiz/rota durumu ve gordugu tabela verilecek. TEK SATIRDA, "
    "kisa bir KARAR (DUR / ILERI / YAVASLA / SOLA_DON / SAGA_DON) ve ':' "
    "sonrasi bir cumlelik kisa gerekce yaz. Baska hicbir sey yazma. Bu senin "
    "cevabin ARACA GONDERILMEZ - sadece kayit altina alinip daha sonra seni "
    "egitmek icin kullanilir."
)


def _en_son_gps_satiri():
    """gps/logs/gps_*.csv (karar_gunlugu.py ciktisi) dosyalarinin en yenisinin
    SON satirini dict olarak doner, yoksa None."""
    adaylar = sorted(glob.glob(str(GPS_LOGS / "gps_*.csv")))
    if not adaylar:
        return None
    en_yeni = adaylar[-1]
    try:
        with open(en_yeni, newline="", encoding="utf-8") as f:
            satirlar = list(csv.DictReader(f))
    except OSError:
        return None
    return satirlar[-1] if satirlar else None


def _tabela_durumu():
    try:
        mtime = os.path.getmtime(TABELA_DURUM_DOSYASI)
        if time.time() - mtime > 60.0:
            return "yok"
        with open(TABELA_DURUM_DOSYASI, encoding="utf-8") as f:
            return f.read().strip() or "yok"
    except OSError:
        return "yok"


def durum_ozeti():
    """Qwen'e verilecek kisa, okunakli durum metnini uretir."""
    satir = _en_son_gps_satiri()
    tabela = _tabela_durumu()

    if satir is None:
        return f"GPS verisi yok (surus calismiyor olabilir). Tabela: {tabela}"

    return (
        f"Konum: {satir.get('lat')}, {satir.get('lon')} | "
        f"Yon: {satir.get('heading')} derece | Hiz: {satir.get('hiz')} m/s | "
        f"Rota sapmasi (xte): {satir.get('xte')} m | Mod: {satir.get('mod')} | "
        f"Gercek komut: {satir.get('nihai_SN')} | Tabela: {tabela}"
    )


def model_yukle():
    adapter_var = (ADAPTER_DIZIN / "adapter_config.json").is_file()

    bnb = BitsAndBytesConfig(
        load_in_4bit=True,
        bnb_4bit_quant_type="nf4",
        bnb_4bit_compute_dtype=torch.bfloat16,
    )
    tokenizer = AutoTokenizer.from_pretrained(str(TEMEL_MODEL))
    model = AutoModelForCausalLM.from_pretrained(
        str(TEMEL_MODEL), quantization_config=bnb, device_map="auto")

    if adapter_var:
        from peft import PeftModel
        print(f"[QWEN] onceki egitimden adapter yukleniyor: {ADAPTER_DIZIN}")
        model = PeftModel.from_pretrained(model, str(ADAPTER_DIZIN))
    else:
        print("[QWEN] henuz egitilmis adapter yok, temel model kullaniliyor.")

    return tokenizer, model


def karar_uret(tokenizer, model, durum_metni):
    mesajlar = [
        {"role": "system", "content": SISTEM_PROMPT},
        {"role": "user", "content": durum_metni},
    ]
    girdi = tokenizer.apply_chat_template(
        mesajlar, tokenize=True, add_generation_prompt=True,
        return_tensors="pt", return_dict=True).to(model.device)

    with torch.no_grad():
        cikti = model.generate(
            **girdi, max_new_tokens=48, do_sample=False,
            pad_token_id=tokenizer.eos_token_id)

    yeni = cikti[0][girdi["input_ids"].shape[1]:]
    return tokenizer.decode(yeni, skip_special_tokens=True).strip()


def kaydet(durum_metni, karar_metni):
    satir = {
        "zaman": time.time(),
        "durum": durum_metni,
        "karar": karar_metni,
    }
    with open(KARAR_LOG_DOSYASI, "a", encoding="utf-8") as f:
        f.write(json.dumps(satir, ensure_ascii=False) + "\n")


def main():
    print("[QWEN] model yukleniyor (ilk seferde biraz surebilir)...")
    tokenizer, model = model_yukle()
    print(f"[QWEN] hazir. Her {KARAR_ARALIGI_S:g} sn'de bir golge karar "
          f"uretilip {KARAR_LOG_DOSYASI}'e yazilacak. ARACA HICBIR SEY "
          "GONDERILMIYOR.")

    while True:
        basla = time.time()
        durum_metni = durum_ozeti()
        try:
            karar_metni = karar_uret(tokenizer, model, durum_metni)
        except Exception as e:
            print(f"[QWEN] karar uretilemedi: {e}")
            time.sleep(KARAR_ARALIGI_S)
            continue

        kaydet(durum_metni, karar_metni)
        print(f"[QWEN] {durum_metni}\n       -> {karar_metni}")

        gecen = time.time() - basla
        time.sleep(max(0.0, KARAR_ARALIGI_S - gecen))


if __name__ == "__main__":
    main()
