# OGACA nasıl çalıştırılır

Bu dosya, projeyi en kısa ve net şekilde çalıştırmak için yazılmıştır.

## 1) Proje klasörüne gir

```bash
cd ~/Desktop/OGACA
```

## 2) Model dosyalarını hazırla

```bash
mkdir -p ~/ogaca-models/qwen ~/ogaca-models/yolop
```

- Qwen model dosyalarını `~/ogaca-models/qwen` içine koyun.
- YOLOPv2 ağırlığını indirip `~/ogaca-models/yolop/yolopv2.pt` olarak yerleştirin:

```bash
curl -fL https://github.com/CAIC-AD/YOLOPv2/releases/download/V0.0.1/yolopv2.pt \
  -o ~/ogaca-models/yolop/yolopv2.pt
```

## 3) X11 ekran izni ver

```bash
xhost +si:localuser:"$(id -u)"
```

## 4) Docker image oluştur

```bash
docker build -t ogaca:current .
```

## 5) Projeyi başlat

```bash
./run_ogaca_docker.sh
```

## 6) Arayüzde ne yapmalı

Açılışta **Normal** seçilince araçta hep takılı sensörler kendiliğinden başlar:
MAVROS (Pixhawk + GPS), LiDAR (RS-Helios-16P) ve ön ZED engel gözlemcisi.
Biri kendiliğinden kapanırsa ekran onu yeniden açar (10 s'den 2 dk'ya artan bekleme).
Elle durdurulan, "Tümünü durdur" ile kapatılan ya da viraj/park davranışıyla kapanan
servis yeniden açılmaz. Bu davranışı kapatmak için `OGACA_SENSOR_OTOBASLAT=0` verin;
`--baslat` listesi verilirse de yalnız o liste başlatılır.

Sürüş (GPS rota takibi) hiçbir zaman kendiliğinden başlamaz. Kalanları kullanıcı başlatır:

- Navigasyon (Nav2)
- RViz
- İstersen GPS rota takibi
- İstersen kamera servisleri

## 7) Dikkat edilmesi gereken şey

`~/OGACA` yerine gerçek klasör yolu kullanılır:

```bash
cd ~/Desktop/OGACA
```

`cd ~/OGACA` yazarsan hata alırsın çünkü bu klasör `/home/lia/OGACA` altında yoktur.

## 8) En kısa kullanım

```bash
cd ~/Desktop/OGACA
mkdir -p ~/ogaca-models/qwen ~/ogaca-models/yolop
curl -fL https://github.com/CAIC-AD/YOLOPv2/releases/download/V0.0.1/yolopv2.pt \
  -o ~/ogaca-models/yolop/yolopv2.pt
xhost +si:localuser:"$(id -u)"
docker build -t ogaca:current .
./run_ogaca_docker.sh
```

Bu adımları yaptıktan sonra arayüz açılır ve gerekli servisleri oradan başlatırsın.
