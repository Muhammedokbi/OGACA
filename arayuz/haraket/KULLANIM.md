# /ogaca → araç sürüş köprüsü (C++)
# ~/haraket/cpp/derle_ve_calistir.sh

`cpp/ogaca_surus_koprusu.cpp`, `ros2 topic echo /ogaca` çıktısının aynısını
dinler, gömülü koddaki komut formatına çevirir ve MQTT ile araca gönderir.

```
Nav2 → /nav2_dry_run/cmd_vel → command_reporter → /ogaca ─┐
auto_avoidance → /nav2_avoidance/state ───────────────────┼→ ogaca_surus_koprusu
guvenlik_kapisi → /guvenlik/dur (KOŞULSUZ, EK GÜVENLİK) ──┤      ↓
                                                          │      ↓
                                        MQTT /oGaca/surus → servo kart → ESP-NOW → ana kart
```

## EK GÜVENLİK (bağımsız LiDAR hard-stop)

`guvenlik_kapisi` (`src/nav2_dry_run/nav2_dry_run/guvenlik_kapisi.py`),
`auto_avoidance_supervisor`dan tamamen bağımsız, Nav2/TF/odometriye/
LIO-SAM'e ihtiyaç duymayan ikinci bir emniyet katmanı. rslidar_sdk'nin HAM
nokta bulutunu (`/rslidar_points`) doğrudan okur — LIO-SAM'in deskew ettiği
bulut ya da `pointcloud_to_laserscan`'in `/scan`'i DEĞİL; bu yüzden sadece
RSLidar sürücüsü çalışıyor olsa bile (LIO-SAM/Nav2 kapalı olsa bile)
devrededir. Araç genişliği kadar (1.22 m) bir koridorda, zemin/tavan
yansımalarını elemek için bir yükseklik bandında (-0.4..0.3 m), 2 m içinde
nokta görürse `/guvenlik/dur = true` yayınlar; bulut bayatlarsa da güvenli
tarafta kalıp dur der.

`ogaca_surus_koprusu` bunu **her `--kapi-modu` için koşulsuz** uygular
(`kapi()` sonucunun üstüne yazar). `/guvenlik/dur` hiç gelmemişse de araç
hareket etmez — bu, `nav2_dry_run.launch.py`'nin `guvenlik_kapisi` düğümünü
Nav2 ile birlikte otomatik başlattığı anlamına gelir; elle başlatmaya
gerek yoktur. Kapatmak için (ÖNERİLMEZ): `--guvenlik-kapali`.

MQTT için paho C++ kütüphanesi sistemde yok; bağımlılıksız, ham soket üzerinden
MQTT 3.1.1 (QoS 0) yayını yapan küçük bir istemci gömülü.

## Çalıştırma

```bash
~/haraket/cpp/derle_ve_calistir.sh --kuru     # önce boşta dene, MQTT'ye basmaz
~/haraket/cpp/derle_ve_calistir.sh            # gerçek sürüş
```

Elle derlemek istersen:

```bash
source /opt/ros/jazzy/setup.bash
source ~/OGACA/install/setup.bash
export ROS_DOMAIN_ID=0
unset ROS_LOCALHOST_ONLY

cd ~/haraket/cpp && cmake -B build -S . && cmake --build build -j4
./build/ogaca_surus_koprusu --help
```

Terminal açık kalır, hiç kapanmaz. `Ctrl+C` çıkışında `SN0500` dur komutu gider.

## Çalışma düzeni

| Sıra | Durum | Davranış |
|---|---|---|
| 1 | Açılış | Önce direksiyonu ortalar (`SN1301`), **araç durur** |
| 2 | Direksiyon oturunca | Düz **İLERİ** seyre başlar (`SN0600`, pwm 100) |
| 3 | `/ogaca` geçerli komut üretince | Komutu uygular (manevra) |
| 4 | `/ogaca` sessiz / `WAITING` | Düz ileri devam |
| 5 | Kalkıştan önce | **Önce direksiyon** gönderilir, araç durur; oturunca hız verilir |
| 6 | Giderken | Direksiyon **durmadan** takip edilir; ancak ≥18° değişim gelirse *ve* en az `--min-surus-sure` (3 sn) yol alınmışsa durup çevirir |

Nav2'nin direksiyon açısı sürekli oynadığı için her değişimde durulsaydı araç
sadece direksiyon çevirir, hiç ilerlemezdi. 30 sn'lik ±33° salınımlı testte
eski ayar 10 kez durup çeviriyordu, bu ayarla 1 kez (sadece kalkışta).

Direksiyonun oturması `/ackerman_now` varsa geri beslemeden anlaşılır; şu an bu
topic'i **yayınlayan yok**, o yüzden süre tahmini kullanılıyor
(`|Δkomut| / --direksiyon-hizi`, 0.4–2.5 sn arası).

## Engel kapısı modları

| Mod | Davranış |
|---|---|
| `--kapi-modu ogaca` | **Varsayılan.** Süpervizörü yok sayar; `/ogaca` komut üretince onu uygular, üretmiyorsa düz ileri. Engel kaçınması Nav2'nin kendi costmap'ine kalır |
| `--kapi-modu supervizor` | `/nav2_avoidance/state` kapısı. En güvenlisi ama süpervizör `BLOCKED`'a takılırsa araç hiç hareket etmez |
| `--kapi-modu yok` | Her zaman düz ileri, hiçbir kapı yok (dikkat) |

`supervizor` modunda `NORMAL`/`COOLDOWN` → düz ileri, `NAVIGATING` → `/ogaca`,
`STOPPING`/`PLANNING`/`BLOCKED` veya `stop_request` → dur. Son
`--kapi-stabil` (1.5 sn) içindeki durumların hepsi temiz değilse ileri gidilmez;
bu, birden fazla süpervizör çalıştığında aracın fırlamasını engeller.

**EK GÜVENLİK yukarıdaki tabloyu geçersiz kılar.** `--kapi-modu` ne olursa
olsun (hatta `yok` olsa bile), `guvenlik_kapisi` 2 m içinde engel görürse
araç durur — yukarıdaki mod seçimi buraya dokunmaz.

## Süpervizör "BLOCKED" derse

`BLOCKED` = süpervizör engelin etrafından geçecek geçerli bir Nav2 hedefi
bulamadı ve `max_retries: 2` denemeden sonra pes etti. Sebep süpervizörün
terminalinde yazar: `AVOIDANCE BLOCKED: <sebep>`.

**BLOCKED kalıcıdır.** `auto_avoidance.py` içindeki `control_tick`, `BLOCKED`
durumunda hemen `return` ediyor; bu durumdan çıkan başka yol yok. Süpervizör
yeniden başlatılmadan bir daha kaçmayı denemez.

**Süpervizör tek olmalı.** `nav2_dry_run.launch.py` zaten süpervizörü
başlatıyor; `OGACA.txt`'deki `ros2 run ... auto_avoidance_supervisor` satırı
ikinci bir kopya açar ve durumlar birbirine karışır:

```bash
ros2 node list | grep avoidance          # tek satır olmalı
ros2 topic info /nav2_avoidance/state    # Publisher count: 1 olmalı
pkill -f auto_avoidance_supervisor       # hepsini kapat, sonra tek kopya başlat
```

## Ön koşullar

- Ana kartta **OTONOM** mod seçili olmalı (manuel modda WiFi kapanıyor, ESP-NOW çalışmıyor).
- `mosquitto` çalışıyor olmalı.
- **Ethernet arayüzü ayakta olmalı**: `ip -4 addr` çıktısında `192.168.3.100`
  görünmeli. Görünmüyorsa servo kartla bağlantı kopuktur, köprü ne gönderirse
  göndersin karta ulaşmaz. Kontrol:
  `mosquitto_sub -h 192.168.3.100 -t "/oGaca/geri-bildirim/#" -v`

## Komut dönüşümü

| `/ogaca` alanı | Gömülü komut | Örnek |
|---|---|---|
| `direction: İLERİ`, `speed_mps` | `500 + pwm` (500 = dur, tavan 755) | 0.50 m/s → `SN0610` |
| `direction: GERİ`, `speed_mps` | `800 + pwm` (800 = dur, tavan 950) | 0.50 m/s → `SN0890` |
| `steering_angle_deg` (+ = SOLA) | double ackerman: `1201 + birim`, birim `0..200`, 100 = orta, 0 = sol (ön ve arka birlikte, ayna simetrik döner) | SAĞA 35.0° → `SN1389` |
| `state != ACTIVE`, `ackermann_valid: false` | dur | `SN0500` |

Ön direksiyon artık tek başına gönderilmiyor; `.ino`'daki `1201-1401` aralığı
tek komutla hem ön hem arkayı (aynalı) sürüyor — bu, sabit `301` (tek
Ackermann) arka komutunun yerini aldı ve daha dar dönüş yarıçapı veriyor.
Tek bir `SN` komutu tek alan taşıdığı için komutlar sırayla yollanır
(hız → direksiyon, 10 Hz, her biri 5 Hz'de tazelenir). Ana karttaki 500 ms
zaman aşımı (`ESP_NOW_KOMUT_ZAMAN_ASIMI_MS`) her komutla sıfırlanır; zaman aşımı
olsa `car_off()` direksiyon hedefini de ortaya çekerdi, o yüzden direksiyon
beklerken bile komut akışı kesilmiyor.

## Ayarlanması gerekenler

- **`--ileri-pwm 100`**: normal seyir hızı → `SN0600`. m/s karşılığı kalibre edilmedi.
- **`--max-hiz` / pwm tavanları**: manevrada m/s → DAC pwm eşlemesi.
  Varsayılan: `0.5 m/s → ileri pwm 110`, `geri pwm 90`.
- **`--direksiyon-ters`**: direksiyon yön işareti `.ino` içindeki
  `0 sol / 200 sağ` yorumuna göre alındı. Araç ters tarafa dönüyorsa ekle.
- **`--direksiyon-hizi 80`** (komut birimi/sn): direksiyonun kaç saniyede
  oturduğunu bu belirliyor. Araç direksiyon bitmeden kalkıyorsa düşür.
- **`--direksiyon-esik 45`**: durup çevirme eşiği (45 birim ≈ 18°). Hiç
  durmasın istersen `200` yap.
- **`--max-direksiyon 40`**: `.ino` içindeki `map(direksiyon, 0, 200, -40, 40)`
  sınırı. Nav2 bazen 46°–55° istiyor, bunlar 40°'ye kırpılıyor.
- **`--geri-kapali`**: manevrada geri gitmesin.
