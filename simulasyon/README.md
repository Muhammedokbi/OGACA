# OGACA simülasyon ortamı

Gazebo Harmonic (bu bilgisayarda, Docker image'ından bağımsız). Gerçek aracın
sürüş çekirdeğini (Rust, `libogaca_ui_core.so`) simüle edilmiş sensörlerle çalıştırır.

```bash
./simulasyon/baslat.sh                    # pencereli: düz yolda GPS + şerit ile sürüş
./simulasyon/baslat.sh --pencere-yok      # pencere açmadan
./simulasyon/baslat.sh --gps-sapma 1      # GPS'e 1 m hata ekle: şerit düzeltir
./simulasyon/baslat.sh --serit-kapali     # yalnız GPS (karşılaştırma)
```

## v1 durumu (ilk adım: düz yol, şerit + GPS)

- `worlds/duz_yol.sdf`: 140 m düz yol, tek şerit (3.5 m), beyaz kenar çizgileri,
  orijin Gebze parkurunun başlangıcı (GPS koordinatları gerçek).
- `models/ogaca_arac/`: araç. Sensörler: GPS (`/ogaca/gps`), IMU (`/ogaca/imu`),
  şerit ve engel kameraları (aşağıdaki tabloya bakın). Hareket: `/ogaca/cmd_vel` (kinematik bisiklet modeli).
- `kontrolcu/surus.cpp`: gz-transport düğümü. Rust çekirdeğinin `route_follow_step`,
  `calculate_steering`, `fuse_drive` fonksiyonlarını çağırır; sabitler `main.py` ile aynı.

Ölçülen (60 m, araç şeridin 0.6 m solunda başlıyor): ortalama sapma 0.23 m.
GPS'e 1 m hata eklenince: şeritle ortalama 0.27 m, şeritsiz 1.14 m.

## Bilinen sınırlar (v1)

- **Şerit sapması yer gerçeğinden** hesaplanıyor (kusursuz algılayıcı yerine). Kamera
  görüntüsünden şerit algılama sonraki adım; kamera sensörü modelde hazır.
- Araç gövdesi hız kontrollü; tekerlek/Ackermann fiziği yok (tekerlekler görsel).
- GPS gürültüsüz, yön yer gerçeğinden (gerçek araçta GPS pencere kestiricisi).
- Sürüşte ~±0.4 m yılan gibi salınım var; gerçek kontrolcünün davranışı
  (`main.py`/`ogaca_sim` ile aynı), sim bunu ortaya çıkardı. Ayar sonraki adım.
- Poz konusu yalnız araç hareket edince yayınlanır; kontrolcü bunu tetikler.

## Sırada

1. Kameradan şerit algılama (CLRNet/YOLOP çıktısını `serit_durum_kanali` yerine bağla).
2. Gebze parkuru (`navigation/gebze.csv`) dünyası, virajlar.
3. LiDAR + engel, Ackermann tekerlek fiziği, GPS/IMU gürültüsü.
4. Mevcut ROS yığınına köprü (ros_gz): Nav2/güvenlik kapısı aynı konu adlarıyla.


## Kameralar ve sensörler (araç modeline göre)

Konumlar araç merkezine göre (m): x ileri, y sol, z yukarı. Yerleri `operator_ui/web/model/arac.obj` içindeki
renkli bloklarla aynıdır. `models/ogaca_arac/model.sdf` içinde:

| Sensör | Konum | Bakış | Konu | Kullanan |
|---|---|---|---|---|
| Şerit kamerası (renk) | 0.92, 0.02, 1.33 (çatı ön çubuğu) | 40° aşağı | `/ogaca/kamera_serit` | `serit_zed_gozlemci.py` (YOLOPv2) |
| Engel kamerası (renk + derinlik) | 1.21, 0.02, 0.85 (ön, çatı kamerasının altında) | düz ileri | `/ogaca/kamera_engel` | `zed_obstacle_observer` |
| GPS / IMU | araç merkezi | – | `/ogaca/gps`, `/ogaca/imu` | kontrolcü |
| **LiDAR** | **eklenmedi**; yeri hazır: 1.21, 0.02, 1.05 (engel kamerasının üstü) | – | `/ogaca/lidar` | – |

- Engel kamerası modeldeki kırmızı bloğun (z=0.18) yerine 0.85 m'ye konuldu: o yükseklikte düz bakan kamera
  zemini 1.5 m'den yakın okuyup sürekli "ENGEL VAR" diyordu; 0.65 m'de de ada (refüj) yüzeyi aynı hatayı veriyordu.
- LiDAR için `model.sdf` içinde yorum satırı olarak hazır bir `gpu_lidar` bloğu var; yorumu kaldırınca eklenir.

## Parkurdaki ek öğeler

- **Yaya geçidi ve yaya:** park girişinin ~2.2 m öncesinde. Yaya sağ kaldırımda (X 23.334, Y -21.793, yaw 2.332) bekler;
  araç yaklaşınca geçitten düz ve tek yönde karşıya geçer, araca doğru gelmez. Araç (engel kamerası + derinlik ile)
  görüp durursa yaya geçmeye devam eder, geçince araç yola koyulur.
- **Tünel:** güneyde, iki ada arasındaki çapraz koridorda, 16 m.
- **Pist sınırı (duba):** pistin dış kenarını çevreleyen su bariyeri dizisi, kırmızı ve beyaz dönüşümlü, aralarında 20 cm
  boşlukla (`dunya_uret.rs` içinde `BARIYER_*` sabitleri). Model `Robotaksi_sim/.../WaterBarriers_RED-WHITE.fbx`'ten
  çevrildi (`operator_ui/web/model/bariyer/`, dokular 512 px'e küçültüldü). Gebze parkurunun en kuzeyindeki giriş
  (14.2, 13.9) çevresinde ~14 m açık bırakıldı. Konumlar `navigation/gebze_bariyerler.csv`'ye de yazılır, arayüz bunu çizer.
- Park yeri adadan oyuk (yol seviyesinde), tüm adalar dolgulu.
- Elle eklenenler: `simulasyon/parkur_ekleri.txt` (çizgi, tabela, trafik ışığı, park tabelası/dubası, tohum). `dunya_uret` okur; park tabelaları (park / park yasak / engelli park / girilmez) ve 2-3 park dubası tohuma göre rastgele dağılır.
- Tabela görselleri: `simulasyon/tabela/<tür>.png|jpg` varsa o kullanılır (beyaz kenarı kırpılıp `worlds/tabela/<tür>_foto.png` olarak çevrilir; ImageMagick), yoksa `worlds/tabela/<tür>.png` (çizilmiş). Daire/kare 0.6 m, üçgen 0.9 m, tünel 0.6×0.9 m; levha merkezi 1.5 m yükseklikte. `*Boyut*` dosyaları ölçü çizimidir, kullanılmaz.
- Her simülasyon açılışında ekran uygulaması `dunya_uret --oturum <rastgele>` ile `worlds/gebze_parkuru_oturum.sdf` üretir: park tabelaları ve dubaları her seferinde farklı dağılır (kayıtlı `gebze_parkuru.sdf` değişmez).
- Trafik ışıkları: 40 s döngü (kırmızı 17, kırmızı+sarı 2, yeşil 18, sarı 3), her ışığın faz kayması farklı. Kontrolcü (`surus --sunucu`) `/world/<dünya>/material_color` ile lambaları yakar, durumu `/ogaca/isiklar` konusuna JSON yayınlar.
- Parkur işaretçi: `simulasyon/isaretci.html` tarayıcıda açılır (menüde "OGACA Parkur İşaretçi"). Kuşbakışı haritada çizgi, tabela (yönüyle) ve nokta işaretlenir; "Listeyi kopyala" metni Claude'a/ekibe verilir. Verisi `worlds/isaretci_veri.js`, `dunya_uret` ile birlikte üretilir.
- Dünya `cd rust && cargo run --release -p ogaca_sim --bin dunya_uret -- ../navigation/gebze.csv ../navigation/gps_log.csv ../simulasyon/worlds ../navigation/gebze_bariyerler.csv`
  ile `navigation/gebze.csv`'den üretilir; elle düzenlenmez.

## Viraj ve park davranışları (otomatik)

- Hedef rotanın GPS noktalarından viraj bölgeleri bulunur (8 m'lik pencerede yön değişimi > 10°, toplam > 25°; 6 m'den yakın
  dönüşler birleşir). Arayüz haritada **V1, V2…** diye işaretler; araç virajdayken/2 m kala **VİRAJ** rozeti çıkar.
- **Hiçbir elle işlem gerekmez:** hedef rota her değiştiğinde sunucu `navigation/viraj_davranislari.csv`'yi üretir:
  - Virajdan **2 m önce**: `lidar_kapat` + `engel_kapat` (ZED engel algısı). Viraj bitiminden 1 m sonra: `lidar_ac` + `engel_ac`.
    8 m'den kısa aralıklar birleşir (ZED/LiDAR birkaç metre için açılıp kapanmasın).
  - **Park alanına girişte** (Gebze parkurunda giriş çizgisini içeri kesen nokta): `lidar_kapat` + `engel_ac`: LiDAR kesin kapanır,
    ZED açılır. Park alanındaki virajlar için davranış üretilmez; park girişine uzanan viraj için "açma" üretilmez (LiDAR kapalı kalır).
- Davranışlar Rota → Davranışlar listesinde "viraj/park girişi (otomatik)" diye görünür ve haritada (aynı noktadakiler tek pin) çizilir;
  **Sil** ile kaldırılabilirler (aynı rota için yeniden eklenmez, rota değişince baştan üretilir; silinenler
  `navigation/viraj_davranislari_silinen.csv`'de). Elle eklediğin davranışlar `aksiyon_noktalari.csv`'de ayrıdır.
- Araçtaki `src/nav2_dry_run_cpp/src/gps_surus.cpp` (LiDAR için `lidar_kapat`/`lidar_ac`, engel için `engel_kapat`/`engel_ac` zaten vardı) ve
  simülasyon kontrolcüsü iki dosyayı da okur. Simülasyonda LiDAR yoktur; yalnız durumu rozetle gösterilir.
- **ZED kamerası:** otonom sürüşte engel durumu "kapalı"ya geçince engel gözlemcisi süreci durdurulur, "açık" noktasından ~6 m
  önce yeniden başlatılır (açılması birkaç sn sürer). Üstteki **ZED AÇIK/KAPALI** ve **LiDAR AÇIK/KAPALI** rozetleri davranışlara
  göre anlık durumu gösterir. Araçta `OGACA_ENGEL_KAPALI` varsayılanı 1 (ZED zaten kapalı) olduğundan ZED rozeti KAPALI kalır ve
  süreç durdurulmaz; ZED'in viraj dışında açık olması için `OGACA_ENGEL_KAPALI=0` verin.
- İki simülasyon oturumu aynı anda açılamaz (portlar, konteyner adları ve "otonom sür" bayrağı ortaktır); ikinci oturum uyarı verip
  ilkine dokunmaz.

## Sensörler (gerçek araçla aynı hızlar)

- **GPS** 5 Hz, **IMU** 125 Hz (UI eşiği ≥80 Hz); ölçülen değerler telemetride `gps_hz` / `imu_hz`.
- **RS-LiDAR 16**: `gpu_lidar` (16 kanal, tavan 1.25 m). Nokta bulutu Nav2 olmadan arayüzde görünür; Servisler'den RSLidar durdurulursa (veya `lidar_kapat` davranışı) sürücü kapanır, nokta gelmez; açılışta ~3 s gecikme.
- Servisler listesi simülasyonda gerçek duruma göre doludur (mavros/gps/rslidar/şerit/engel çalışıyor; nav2/rviz/llm kapalı).
- Davranış noktaları 1 m içine girince ya da 6 m içinden en yakın geçiş yapılıp uzaklaşılınca tetiklenir (yanal sapma >1 m olsa da kaçmaz).

## Engel dubası ve Nav2 (gerçek araçtaki yığın aynen)

- Dünyada araç başlangıcından rota boyunca **8 m ileride tek kırmızı duba** (`engel_duba`, `ENGEL_DUBA_MESAFE_M`) durur.
- **Servisler → Nav2 başlat**: Docker'da `nav2_dry_run.launch.py` (auto_avoidance_supervisor, safety_gate dahil) DEĞİŞTİRİLMEDEN çalışır.
  `simulasyon/ros_koprusu/sim_ros_koprusu.py` Gazebo verisini gerçek topic'lere çevirir (`/mavros/global_position/raw/fix`, `gps_vel`,
  `compass_hdg`, `/mavros/local_position/pose`, `/rslidar_points`) ve Nav2'nin `/nav2_avoidance/escape_gps_path` + `state` çıktısını kontrolcüye (TCP 5603) geri verir.
- Kontrolcü, `src/nav2_dry_run_cpp/src/gps_surus.cpp` ile aynı kuralı uygular: engel varken yeni kaçış rotası → `ogaca_smooth_route` + `ogaca_blend_route_end`,
  kaçış sırasında şerit güveni 0 ve yalnız `mesafe<` ZED DUR'ları yok sayılır (`ogaca_mission_stop_required`), rota bitince (son 9 nokta) orijinal rotaya dönülür ve Nav2'ye reset gider.
- LiDAR sürücüsü kapalıyken (`lidar_kapat`) köprü bulut yayınlamaz, Nav2 engeli göremez; gerçek araçla aynı.
- Arayüz Servisler listesinde Nav2 (gerçek ve simülasyon) başlatılınca "Hazırlanıyor…" göstergesi çıkar; günlükte `NAV2 READY` / "Managed nodes are active" görününce yeşil olur.
  Hazır olmadan "Otonom sür"e basılırsa onay penceresi uyarır (hazır olmayan Nav2 kaçış rotası çizemez; araç yalnız ZED ile durur).
- Simülasyon aracı Nav2'nin varsaydığı geometriyle çalışır (dingil 1.74 m, ±100 PWM'de 44° → dönüş yarıçapı ≈1.8 m); `src/nav2_dry_run_cpp/src/gps_surus.cpp` içindeki `TEKER_ACISI_MAKS_DEG = 28` gerçek araçta ölçülüp güncellenmeli.
- Kaçış sırasında bakış mesafesi 1 m, kaçıştan sonra 4 sn 6 m; kaçış bitince 5 sn mesafe-DUR'ları yok sayılır (`src/nav2_dry_run_cpp/src/gps_surus.cpp` ve kontrolcüde aynı).
