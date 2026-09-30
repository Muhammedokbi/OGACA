# OGACA Arayuz

OGACA.txt'teki adimlari dogru sirayla **arka planda** baslatan, canli GPS
haritasi + telemetri gosteren ve engelden kacinma / surus koprusunu yoneten
arayuz.

```bash
~/OGACA/arayuz/baslat.sh
# veya
python3 ~/OGACA/arayuz/arayuz.py
```

Arayuzu acmadan once ROS'u source etmene gerek yok; ortam hazirligi her
alt surecin icinde otomatik calisir:

```
source /opt/ros/jazzy/setup.bash
source ~/OGACA/install/setup.bash
export ROS_DOMAIN_ID=0
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

## Terminal acilmaz

Her adim gizli bir arka plan sureci olarak (kendi surec grubunda) calisir.
Ciktisini gormek icin **adimin uzerine tikla** — sag paneldeki terminal
konsolunda canli akar. Konsol, ROTA HUD panelinin yerine yerlestirildi.
Ayni cikti `arayuz/loglar/<anahtar>.log` dosyasina da yazilir.

- **Durdur**: once SIGINT (ROS dugumleri duzgun kapansin), sonra SIGTERM,
  en son SIGKILL — tum surec grubuna.
- Arayuzu kapatinca calisan tum adimlar durdurulur (onay sorulur).
- Elle komut yazmak istersen sol alttaki **Bos ROS terminali** dugmesi
  gercek bir gnome-terminal acar.

## Snap (VS Code) ortam temizligi

Arayuz VS Code'un snap terminalinden calistirilirsa ortamda snap yollari
bulunur ve ROS'un GUI araclari coker:

```
/snap/core20/.../libpthread.so.0: undefined symbol: __libc_pthread_init
[ros2run]: Process exited with failure 127
```

`rviz2` tam olarak bu yuzden hic acilmiyordu. `surec.temiz_ortam()` alt
surecleri baslatmadan once `SNAP*`, `LOCPATH`, `GTK_PATH`, `GIO_MODULE_DIR`,
`GDK_PIXBUF_MODULE_FILE` gibi degiskenleri siliyor ve `PATH`/`LD_LIBRARY_PATH`
icinden `/snap/code`, `/snap/core` girdilerini ayikliyor.

## EK GUVENLIK — bagimsiz LiDAR hard-stop

`auto_avoidance_supervisor`dan ayri, kasitli olarak cok basit tutulmus ikinci
bir emniyet katmani: `guvenlik_kapisi` (`src/nav2_dry_run/nav2_dry_run/guvenlik_kapisi.py`).
Nav2/TF/odometriye/LIO-SAM'e bagimli DEGIL: rslidar_sdk'nin HAM ciktisini
(`/rslidar_points`, `sensor_msgs/PointCloud2`) dogrudan okur - LIO-SAM'in
deskew ettigi bulut ya da `pointcloud_to_laserscan`'in urettigi `/scan`
DEGIL. Yani sadece RSLidar surucusu calisiyor olsa bile (LIO-SAM/Nav2 kapali
ya da cokmus olsa bile) devrede kalir.

- Arac genisligi kadar (1.22 m, `half_width_m: 0.61`) bir koridor icinde
  **2 m** (`horizon_m`) icinde nokta gorursen `/guvenlik/dur = true` yayinlar.
- `/scan` bayatlarsa (0.5 sn) da GUVENLI TARAF secilir: dur.
- `ogaca_surus_koprusu` bunu `--kapi-modu` ayarindan **BAGIMSIZ** ve
  **kosulsuz** olarak uygular (`yok` modunda bile). Topic hic gelmemisse
  de arac hareket etmez. Devre disi birakmak icin (ONERILMEZ):
  `--guvenlik-kapali`.
- `nav2_dry_run.launch.py` ile Nav2 dry run adimiyla birlikte otomatik acilir
  (`guvenlik_kapisi:=false` ile kapatilabilir, ama sebep yok).

Sol paneldeki **Ek guvenlik (LiDAR)** satiri durumu gosterir: `yol acik` /
`ENGEL - DURULUYOR` / `LIDAR VERI YOK - dur`, mesafesiyle birlikte.

### Harita uzerinde LiDAR gorsellestirme

- **Yerel gorunum**: arac ikonunun tam ustunde, heading'e gore donen sabit
  piksel/metre olcekli bir görünümde tum `/scan` noktalari ve 2 m'lik guvenlik
  koridoru cizilir (kesikli cerceve; TEMIZ=yesilimsi, ENGEL=kirmizi,
  VERI_YOK=sari). Ana haritanin olcegi (rota km mertebesinde olabilir) 2 m'lik
  detay icin uygun olmadigindan bu gorunum GPS olcegine degil sabit bir yerel
  olcege gore cizilir.
- **Gercek GPS konumu**: guvenlik katmani ENGEL durumundayken, algilanan en
  yakin noktanin arac GPS konumu + yon + LiDAR gorece konumundan hesaplanan
  GERCEK (lat, lon) noktasi kirmizi bir isaretle haritaya islenir; onun
  etrafinda engelin 2 m gerisinden 2 m onune, 0.5 m solundan 0.5 m sagina
  kadar (heading eksenine hizali) taranmis kirmizi bir "kapali bolge"
  dikdortgeni cizilir. Bu bolge de GPS olceginde oldugu icin harita cok
  genis bir rota gosteriyorsa gorsel olarak kucuk/gorunmez kalabilir.

## Sol panel — canli konum ve IMU

- **Harita**: `gps/gps_log.csv` rotasi (sari), `gps/duzenlenmis_gps_verisi.csv`
  pist kenarlari (gri, sadece gorsel), aracin gectigi iz (mavi), anlik konum
  (kirmizi) ve yon oku. En-boy orani korunur, 10 m'lik olcek cubugu vardir.
- **IMU Hz**: `/mavros/imu/data` frekansi surekli olculur (beklenen ~125 Hz).
  Yesil >= 80, sari >= 20, kirmizi 0.
- Konum, GPS fix tipi (RTK fixed/float, uydu sayisi, +-sigma), GPS Hz, hiz,
  yon (LIO-SAM), gidis yonu (COG), LIO-SAM Hz.
- **Nav2 komutu** (`/ogaca`), **Direksiyon** ve **Kacinma durumu**
  (`/nav2_avoidance/state`) — surus koprusunun okudugu verilerin aynisi.
- **Harita secimi**: haritanin altindaki **GEBZE / ZONGULDAK / KAYIT**
  dugmeleri duran haritayi degistirir (QGIS acilmaz):

  | Dugme | Dosya |
  |---|---|
  | GEBZE | `gps/gebze.csv` |
  | ZONGULDAK | `gps/rotalar/--rota--zongudak.csv` |
  | KAYIT | `gps/gps_log.csv` — `gps/main.py`'nin takip ettigi rota, arka planda Zonguldak pisti |

  Harita degisince iz sifirlanir. Anlik konum secili haritanin 2 km'den
  fazla disindaysa harita esnetilmez, "konum bu haritanin disinda" yazar.
  Dosya adlari degisirse `adimlar.py` icindeki `HARITALAR` listesini duzenle.

Bu veriler `ros_kopru.py` ile toplanir: source edilmis ayri bir surecte donen
kucuk bir rclpy dugumu, satir satir JSON basar; arayuz onu okur. Kopru olurse
5 sn'de bir kendini yeniden baslatir. Sadece dinler, hicbir sey yayinlamaz.

> QoS notu: mavros ve LIO-SAM BEST_EFFORT yayinliyor; abonelikler de
> BEST_EFFORT, yoksa tek mesaj bile gelmez.

## Baslatma sirasi

| # | Adim | Hazir isareti |
|---|------|----------------|
| 1 | MAVROS | `/mavros/imu/data` |
| 2 | RSLidar | `/rslidar_points` — RViz Fixed Frame = `lidar_link` |
| 3 | LIO-SAM | `/lio_sam/mapping/odometry` |
| 4 | pointcloud_to_laserscan | `/scan` |
| 5 | octomap_server | ciktida **"Publishing latched"** yazisi |
| 6 | Nav2 dry run | ciktida **"Managed nodes are active"** yazisi |
| 7 | RViz2 | — (`-d ~/OGACA/nav2.rviz` ile acilir) |

**SIRAYLA BASLAT** her adimi baslatip hazir isaretini bekler; imu/gps/lio
icin kopru Hz'ini, nav2/octomap icin cikti metnini, digerleri icin once
`ros2 topic echo --once` (veri akiyor mu), o gelmezse `ros2 topic info`
(yayinci ayakta mi) kullanir. Isaret gelmezse ya da adim beklenmedik sekilde
olurse sorar; devam/iptal sende.

> `/octomap_full` LATCHED yayinlaniyor ve octree bos oldugu surece hicbir
> mesaj gelmiyor ("Nothing to publish, octree is empty"); `echo --once` orada
> sonsuza kadar bekledigi icin sira 5. adimda takiliyordu.

## Ek araclar

| Adim | Ne yapar |
|---|---|
| **GPS otonom surus** (`gps/main.py`) | Rota takibi. Once 1-3 calismali; arac hedefe **bakacak** sekilde park edilmeli. Pencerede tusa basinca kalkar, ESC durdurur |
| **Surus koprusu - KURU** | `haraket/cpp` koprusu, `--kuru`: `/ogaca` komutlarini okur, MQTT'ye **basmaz**. Once bununla dogrula |
| **Surus koprusu - GERCEK** | Ayni kopru, MQTT `/oGaca/surus` -> servo kart -> ESP-NOW -> ana kart. Baslatmadan once onay sorar |
| **auto_avoidance_supervisor** | **Normalde gerekmez** — `nav2_dry_run.launch.py` supervizoru zaten baslatiyor. Ikinci kopya durumlari karistirir |

Surus koprusu su zinciri kurar (ayrinti: `haraket/KULLANIM.md`):

```
Nav2 -> /nav2_dry_run/cmd_vel -> command_reporter -> /ogaca ─┐
auto_avoidance -> /nav2_avoidance/state ─────────────────────┼-> ogaca_surus_koprusu
                                                             │      ↓
                                           MQTT /oGaca/surus -> servo kart -> ana kart
```

Gercek surus on kosullari: ana kart **OTONOM** modda, `mosquitto` calisiyor,
ethernet ayakta (`192.168.3.100`). Kacinma `BLOCKED` durumuna dusrse kalicidir;
supervizor yeniden baslatilmadan bir daha denemez.

## Komutlari degistirmek

Tum komutlar, sira ve notlar [adimlar.py](adimlar.py) icinde. Sadece orayi
duzenle.

## Dosyalar

- `arayuz.py` — Tkinter arayuz (sol panel + adim listesi + cikti konsolu)
- `adimlar.py` — komutlar, sira, hazir isaretleri, uyarilar
- `surec.py` — arka plan surec yonetimi (baslat/durdur/cikti)
- `ros_kopru.py` — ROS'tan telemetri toplayip JSON basan dugum
- `telemetri.py` — kopru surecini ayakta tutar, son durumu tutar
- `harita.py` — GPS haritasi (Tk Canvas)
- `loglar/` — her adimin cikti dosyasi
