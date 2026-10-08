"""izleyici.py'nin biriktirdigi karar_loglari.jsonl uzerinde QLoRA ile
Qwen'i GUNLUK olarak yeniden egitir (self-training).

DIKKAT - durustce: bunun "ogrenmesi", kararlarin GERCEKTE iyi mi kotu mu
oldugunu bilmeden, kendi GECMIS ciktilarini pekistirmek anlamina gelir (dis
bir dogruluk sinyali yok - ne bir insan onayi, ne gercek bir carpisma/basari
etiketi). Yani bu "arac gitgide daha akilli suruyor" degil, "Qwen kendi
karar tarzinda/formatinda daha tutarli hale geliyor" demek. Gercek bir
iyilesme sinyali istenirse (ornegin: karar sonrasi gercekten DUR gerekti mi/
carpisma oldu mu gibi), karar_loglari.jsonl'e boyle bir "sonuc" alani
eklenip asagidaki egitim ornekleri ona gore FILTRELENMELI/AGIRLIKLANDIRILMALI.

Calistirma (gunde bir, ornegin gece cron ile):
    python3 egit.py

Cikti: adapter/ klasorune YENI bir LoRA adaptoru yazar (bir onceki adapter
VARSA ondan devam eder - "unutmasin" istegi boyle karsilaniyor: her gun
SIFIRDAN degil, kaldigi yerden devam eder). izleyici.py bir sonraki
calismasinda bu adapteri otomatik yukler.
"""
import json
import sys
import time
from pathlib import Path

import torch
from datasets import Dataset
from peft import LoraConfig, PeftModel, get_peft_model
from transformers import (AutoModelForCausalLM, AutoTokenizer,
                           BitsAndBytesConfig, TrainingArguments, Trainer,
                           DataCollatorForLanguageModeling)

BURASI = Path(__file__).resolve().parent
TEMEL_MODEL = BURASI / "model"
ADAPTER_DIZIN = BURASI / "adapter"
KARAR_LOG_DOSYASI = BURASI / "karar_loglari.jsonl"

MIN_ORNEK = 20          # bundan az satir varsa egitime deger, cik
EPOCH = 1
ORNEK_BASINA_MAX_TOKEN = 256

from izleyici import SISTEM_PROMPT  # noqa: E402  (prompt formatiyla AYNI kalsin diye)


def ornekleri_yukle():
    if not KARAR_LOG_DOSYASI.is_file():
        return []
    ornekler = []
    with open(KARAR_LOG_DOSYASI, encoding="utf-8") as f:
        for satir in f:
            satir = satir.strip()
            if not satir:
                continue
            try:
                veri = json.loads(satir)
            except json.JSONDecodeError:
                continue
            if veri.get("durum") and veri.get("karar"):
                ornekler.append(veri)
    return ornekler


def main():
    ornekler = ornekleri_yukle()
    print(f"[EGIT] {len(ornekler)} karar kaydi bulundu.")
    if len(ornekler) < MIN_ORNEK:
        print(f"[EGIT] en az {MIN_ORNEK} kayit gerekiyor, cikiliyor "
              "(izleyici.py'yi daha uzun sure calistir).")
        sys.exit(0)

    bnb = BitsAndBytesConfig(
        load_in_4bit=True,
        bnb_4bit_quant_type="nf4",
        bnb_4bit_compute_dtype=torch.bfloat16,
    )
    tokenizer = AutoTokenizer.from_pretrained(str(TEMEL_MODEL))
    if tokenizer.pad_token is None:
        tokenizer.pad_token = tokenizer.eos_token

    model = AutoModelForCausalLM.from_pretrained(
        str(TEMEL_MODEL), quantization_config=bnb, device_map="auto")

    if (ADAPTER_DIZIN / "adapter_config.json").is_file():
        print(f"[EGIT] onceki adapterden DEVAM ediliyor: {ADAPTER_DIZIN}")
        model = PeftModel.from_pretrained(model, str(ADAPTER_DIZIN), is_trainable=True)
    else:
        print("[EGIT] ilk egitim - yeni LoRA adapteri olusturuluyor.")
        lora_ayari = LoraConfig(
            r=8, lora_alpha=16, lora_dropout=0.05, bias="none",
            task_type="CAUSAL_LM",
            target_modules=["q_proj", "k_proj", "v_proj", "o_proj"],
        )
        model = get_peft_model(model, lora_ayari)

    model.print_trainable_parameters()

    def _metne_cevir(ornek):
        mesajlar = [
            {"role": "system", "content": SISTEM_PROMPT},
            {"role": "user", "content": ornek["durum"]},
            {"role": "assistant", "content": ornek["karar"]},
        ]
        metin = tokenizer.apply_chat_template(mesajlar, tokenize=False)
        return {"text": metin}

    veri_seti = Dataset.from_list(ornekler).map(_metne_cevir)

    def _tokenize(batch):
        return tokenizer(batch["text"], truncation=True,
                         max_length=ORNEK_BASINA_MAX_TOKEN, padding=False)

    veri_seti = veri_seti.map(_tokenize, batched=True,
                              remove_columns=veri_seti.column_names)

    collator = DataCollatorForLanguageModeling(tokenizer=tokenizer, mlm=False)

    zaman_etiketi = time.strftime("%Y%m%d_%H%M%S")
    args = TrainingArguments(
        output_dir=str(BURASI / "egitim_ciktisi" / zaman_etiketi),
        num_train_epochs=EPOCH,
        per_device_train_batch_size=1,
        gradient_accumulation_steps=4,
        learning_rate=2e-4,
        logging_steps=5,
        save_strategy="no",
        report_to=[],
        bf16=torch.cuda.is_available(),
    )

    trainer = Trainer(model=model, args=args, train_dataset=veri_seti,
                      data_collator=collator)
    trainer.train()

    ADAPTER_DIZIN.mkdir(exist_ok=True)
    model.save_pretrained(str(ADAPTER_DIZIN))
    tokenizer.save_pretrained(str(ADAPTER_DIZIN))
    print(f"[EGIT] adapter guncellendi: {ADAPTER_DIZIN}")


if __name__ == "__main__":
    main()
