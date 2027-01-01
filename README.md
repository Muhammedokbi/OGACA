# OGACA

## Nasıl çalıştırılır 

**1. Model (yalnız ilk kez):**

```bash
cd ~/Desktop/OGACA
xhost +si:localuser:"$(id -u)" && ./run_ogaca_docker.sh
```
![Diyagram](docs/img/muhammedokbi-ogaca-diagram.png)

## Araç ekranı

![Araç ekranı](docs/img/arac-ekrani.jpg)

Tek arayüz: Rust sunucu (`rust/crates/ogaca_ekran`) + `operator_ui/web`, kendi
penceresinde (WebKitGTK) açılır. Solda hız, sürüş modu, GPS/RTK, direksiyon, tabela
ve aracı (OGACA v2 modeli) arkadan izleyen 3D görünüm; sağda Gebze yarışma
parkurunun 3D haritası, hedef rota, Nav2 yolları ve LiDAR noktaları.

```bash
./operator_ui/baslat.sh            # ekran (gerekirse Rust ikilisini derler)
./operator_ui/surus_baslat.sh      # EKRANSIZ sürüş: servisleri sırayla başlatır
```

| Kolay rota (A*) | Asistan |
|---|---|
| ![Rota](docs/img/arac-ekrani-rota.jpg) | ![Asistan](docs/img/arac-ekrani-asistan.jpg) |
| Başlangıç aracın konumu; bitişe dokunmak yeter, ara noktalar isteğe bağlı. | “dur”, “otonom sür”, “park 3”, “LiDAR'ı başlat”, “durum”. Aracı hareket ettirenler onay ister. |

| Araç modeli | Tabelalar | Açık tema |
|---|---|---|
| ![Model](docs/img/arac-ekrani-model.jpg) | ![Tabelalar](docs/img/arac-ekrani-tabelalar.png) | ![Açık](docs/img/arac-ekrani-acik-tema.jpg) |

Ayrıntılar: [operator_ui/README.md](operator_ui/README.md).

## Sürüş: GPS + şerit

GPS ve şerit kamerası tek başına zorunlu değil (`rust/crates/ogaca_ui_core/src/surus_birlestirme.rs`):

| Durum | Ne yapılır |
|---|---|
| GPS + şerit, düz yol | Şerit güvenine göre ağırlıklı karışım |
| Viraj / dönüş yeri | Yalnız GPS |
| GPS yok, şerit güvenilir | En çok 8 sn, %60 hızla yalnız şerit |
| İkisi de yok | DUR |

Yön, son 1,5 m yolun doğrultusundan hesaplanır (`yon_kestirimi.rs`; eski üstel
kestirici `src/nav2_dry_run_cpp/src/gps_surus.cpp` içinde pencere kestiricisi kullanılır).

## Simülasyon

```bash
cd rust && cargo run --release -p ogaca_sim
```

ROS gerektirmez; aracın gerçekte çalıştırdığı Rust karar kodunu (rota izleme,
direksiyon, GPS+şerit, LiDAR güvenlik kapısı, A*) kinematik araç modeliyle Gebze
rotalarında çalıştırır: yalnız GPS, GPS+şerit, gürültülü GPS, GPS kesintisi (şeritli
ve şeritsiz), yolda engel. Sonuç (2026-11-25):

- A* ile üretilen parkur rotası: 6 senaryonun 6'sı geçti (ort. sapma 0,14–0,35 m,
  engelden 1,36 m önce durdu, engel kalkınca devam etti).
- Kayıtlı `gps_log.csv`: rota aracın dönüş yarıçapından dar köşeler içerdiği için
  sapma sınırını aşıyor (ort. 0,49 m, %95 2,75 m). Bu rota yeniden çizilmeli ya da
  A* ile oluşturulmalı.
- Sonuçlar teker açısına çok duyarlı: aracın ±100 PWM'deki gerçek teker açısı
  ölçülüp `rust/crates/ogaca_sim/src/main.rs` içindeki `TEKER_ACISI_MAKS_DEG` güncellenmeli.

## Haritalama (GLIM / LIO-SAM)

`navigation/haritalama/` — GLIM (GPU, `glim_baslat.sh`) ve LIO-SAM (`harita_baslat.sh`) ayarları ve kurulum notları.
Ekranda *Servisler › Haritalama* satırından da başlatılır.

## Sürümler (Releases)

Araç ekranı iki paket olarak çıkar:

- **Windows** `ogaca-ekran-<sürüm>-windows-x64.zip`: `ogaca_ekran.exe` (planlama ve izleme: harita, A* rota, park hedefi, viraj davranışları; ROS/sürüş yok).
- **Linux** `ogaca-ekran-<sürüm>-linux-x64.tar.gz`: Ubuntu 24.04 + `libwebkit2gtk-4.1-0`. Araçta tam yığın için Docker imajı (`Dockerfile`) kullanılır; ~44 GB olduğundan Release dosyası değildir.

Yerelde: `scripts/release_paketle.sh 0.1.0` → `dist/`. GitHub'da: `v*` etiketi gönderilince `.github/workflows/release.yml` paketleri derleyip Releases sayfasına yükler.

## ESP-NOW (araç kartları)

Kartlar artık imzalı paketle haberleşir; yabancı ESP'lerin yayını aracı süremez. Ayrıntı ve kurulum: `firmware/README.md`.

## LLM-Ogaca (canlı yorumcu)

`gemma4:12b/` klasöründeki Gemma modeli, bilgisayarda olup biteni izleyip arayüzün sol alt panelinde kısa yorum yazar ("Araç yerinde duruyor", "Önde engel var, ZED durma bildirdi"...). Ollama veya internet gerekmez. Araca komut göndermez.

Başlatmak için ekranda *Servisler › LLM-Ogaca yorumcu* satırını çalıştır; yorum *Asistan* kartında görünür. Elle: `cd gemma4:12b && python3 izleyici.py`. Model 4-bit çalışır, ~8 GB GPU belleği kullanır. Yorum yanlış bilgi vermesin diye her cümle gerçek verilerle kontrol edilir, çelişirse kurallı cümle gösterilir.

# Donanım

## GPS
- MAVROS uyumlu uçuş kontrolcüsü + GPS/IMU
- Kod örneği: CubeBlack / Hex ProfiCNC CubeBlack
- Kullanılan sistem: MAVROS üzerinden ROS 2'ye bağlanır

## LiDAR
- RoboSense LiDAR
- Sürücü: `rslidar_sdk`
- Nokta bulutu verisi `/rslidar_points` üzerinden okunur

## Kamera
- ZED stereo kamera
- ZED SDK + CUDA tabanlı işleme kullanılır
- Engel, şerit ve trafik levhası algılama için kullanılır

## PC / İşletim Sistemi
- Ubuntu 24.04 tabanlı x86_64 sistem
- NVIDIA GPU gerekli
- Docker, X11 ve NVIDIA Container Toolkit gerekir
- ROS 2 Jazzy, CUDA 12.8 ve Python ortamı Docker içinde çalışır

# ROS 2 ve LiDAR kurulumu

Projede ROS 2 Jazzy ve RoboSense `rslidar_sdk` sürücüsü kullanılır. İkisi de Docker imajı oluşturulurken kurulur ve derlenir; bilgisayara ayrıca ROS 2 veya LiDAR sürücüsü kurmak gerekmez. İmajı oluşturup konteyneri çalıştırdıktan sonra arayüzden **LiDAR sensörü** servisini başlatın. Elle başlatmak için konteyner içinde `./rust/target/release/ogaca_lidar_launcher` komutunu kullanın.

# Yazılım dilleri

Hedef, Python'ı projeden çıkarmak: mevcut arayüz tasarımı ve işlevleri aynı kalacak şekilde arayüzü C++ ile yeniden yazmak; GPS ve matematik işlemlerini Rust/C/C++'a, ZED görüntü servislerini ve LiDAR başlatmayı Rust'a taşımak.

# Engel algoritması

LiDAR nokta bulutundan aracın önündeki olası çarpışma değerlendirilir. Engel algılandığında sistem sürüş komutunu sıfırlar ve aracı durdurur. Ardından Nav2, farklı hedef noktalar için kaçış rotaları hesaplar; uygun ve güvenli bulunan rotayı seçerek aracı engelin yanından geçirir. LiDAR ve konum verileriyle engelin geçildiği doğrulanınca kaçış modu kapanır, araç normal rota takibine döner. Sensör verisi kesilirse veya güvenli rota bulunamazsa araç durur ve engel durumunda kalır.
![alt text](docs/img/AnlikGorusVeHesap.jpeg) ![alt text](docs/img/RotaCizim.jpeg)
# GPS sistemi

GPS, aracın haritadaki konumunu belirleyip kayıtlı rotayı takip etmesi için kullanılır. MAVROS konum ve hız verilerini ROS 2'ye aktarır; sürüş yazılımı bu verileri rota noktalarıyla karşılaştırarak yön ve sürüş komutu üretir. GPS genel rota takibini sağlarken LiDAR yakındaki engelleri algılar. GPS verisi güncel değilse sistem güvenlik için aracı durdurur.
![ ](docs/img/rota-editoru.png) ![alt text](docs/img/rota-haritasi.png)

# Proje dil dağılımı ve satır sayısı

Ölçüm tarihi: 2026-11-14 (gereksiz dosyalar silindikten ve klasörler yeniden adlandırıldıktan sonra). Git'te takip edilen dosyalar sayıldı, boş satırlar ve yorumlar dahil.

## Bizim yazdığımız kod

| Dil | Dosya | Satır | Yüzde |
|---|---:|---:|---:|
| Python | 47 | 13.279 | %46.3 |
| Rust | 27 | 5.378 | %18.8 |
| JavaScript | 4 | 5.148 | %18.0 |
| C++ (cpp + h) | 15 | 3.306 | %11.5 |
| CSS | 2 | 1.046 | %3.7 |
| HTML | 2 | 216 | %0.8 |
| CMake | 3 | 206 | %0.7 |
| Shell | 3 | 75 | %0.3 |
| **Toplam** | **103** | **28.654** | **%100** |

Dokümantasyon ve yapılandırma yüzdeye dahil değil: Markdown 1.656, YAML 785, Text 720, XML 157, TOML 71, ROS msg 64 satır.

Önceki ölçüme göre Python 13.938'den 13.279 satıra indi (kullanılmayan 9 dosya silindi).

## Dışarıdan gelen kod (bizim yazmadığımız)

| Kaynak | Satır | Not |
|---|---:|---|
| `src/rslidar_sdk/` | 35.429 | RoboSense lidar sürücüsü (C++ 20.436, Markdown 13.016) |
| `navigation/rotalar/` içindeki Three.js ve veri dosyaları | 148.652 | `three.module.js`, `*_data.js`, `*.bundle.js` |
| `yolop/clrnet/` | 7.983 | CLRNet şerit algılama (Python 7.471) |

Dışarıdan gelenler dahil edilirse JavaScript ağırlıkta görünür, ama bu yanıltıcıdır. Gerçek proje boyutu yaklaşık 28.654 satırdır.

## Klasör yapısı

| Klasör | İçerik |
|---|---|
| `operator_ui/` | Araç ekranı (web arayüzü, başlatma betikleri) |
| `navigation/` | GPS, rota takibi, şerit ve engel algılama |
| `traffic_sign_detection/` | Trafik levhası algılama |
| `firmware/` | Gömülü yazılım (`main_board`, `gateway_queue`) |
| `rust/` | Rust çekirdek, ekran sunucusu (`ogaca_ekran`), simülatör (`ogaca_sim`) |
| `src/` | ROS 2 paketleri ve lidar sürücüsü |
| `yolop/` | YOLOPv2 ve CLRNet |

## Python'dan çıkış durumu (2026-11-14)

| Parça | Durum |
|---|---|
| GPS filtresi, jeodezi, rota planlama, direksiyon hesabı, kaçınma kontrolcüsü, TCP sunucusu | Rust'ta (`rust/crates/ogaca_ui_core`). |
| Araç sürüş döngüsü (GPS takibi, MQTT, UDP/TCP DUR, görev noktaları) | **C++** `src/nav2_dry_run_cpp/src/gps_surus.cpp` (eski `navigation/main.py`); kararlar Rust çekirdeğinde. Benzetimde eski sürümle aynı sonucu verdi (`dist/test/`). |
| `src/nav2_dry_run/.../auto_avoidance.py` (1.542) | **Python.** Taşınmadı. Aynı sebep. |
| `traffic_sign_detection/zed_tabela.py`, `navigation/serit_zed_gozlemci.py` | **Python.** PyTorch/YOLO çalıştırıyor. Taşıma için model ONNX/TensorRT'ye çevrilmeli. |
| `operator_ui/` | Rust'a taşındı (2026-11-25): sunucu `ogaca_ekran`, ekran HTML/JS. |

Ölçüm: Rust'ta derleyici uyarısı 0, test 13 adet (hepsi geçti), `unsafe` kullanımı 82 yerde (çoğu FFI sınırında). Rust kodu 5.400 satır, test sayısı bunun için az.
Karar günlüğü kayıtları (223.139 satır) LLM eğitimi için `gemma4:12b/egitim/gps_kararlari/` altında saklanıyor.

## Lisans ve izin

Telif hakkı (c) 2027 Muhammed Okbi. Bu proje [Muhammed Okbi Lisansı 1.0](LICENSE) ile paylaşılır.

- **Kişisel kullanım:** ticari olmayan, kendi başına kullanım serbesttir.
- **Okul, üniversite, araştırma ve kurumlar:** ya Muhammed Okbi adı görünür biçimde yazılır ya da önceden yazılı izin alınır.
- **Paylaşma:** değiştirilmiş olsa bile her kopyada lisans ve şu satır kalır:
  `Copyright (c) 2027 Muhammed Okbi (https://github.com/Muhammedokbi)`
- **Ticari kullanım:** para kazanmak için veya şirkette kullanmadan önce yazılı izin şarttır.
- **İzin için iletişim:** [https://muhammedokbi.github.io/profile/](https://muhammedokbi.github.io/profile/)
- Başkalarına ait kütüphane, model, görsel ve yazı tipleri bu lisansa girmez, kendi lisanslarında kalır. Başkasına ait olanlar: `src/rslidar_sdk` ve `src/rslidar_msg` (RoboSense), `yolop` (YOLOPv2 ve CLRNet), `operator_ui/web/vendor`.

**English:** Personal noncommercial use is free. Schools, universities, researchers and institutions must either visibly credit Muhammed Okbi or get prior written permission. Shared copies must keep the license and the copyright line above. Commercial use needs prior written permission: [contact](https://muhammedokbi.github.io/profile/). Third-party parts keep their own licenses.
