# OGACA araç ekranı

Aracın tek arayüzü. Rust sunucu (`rust/crates/ogaca_ekran`) servisleri yönetir,
telemetriyi toplar ve `web/` altındaki ekranı kendi penceresinde (WebKitGTK) açar.
Araç ekran açık olmadan da sürebilir; ekran yalnızca izleme ve ayar içindir.

```bash
./operator_ui/baslat.sh                 # ekran penceresi
./operator_ui/baslat.sh --tam-ekran     # araç ekranında tam ekran
./operator_ui/surus_baslat.sh           # EKRANSIZ: servisleri sırayla başlatır
```

`baslat.sh` Rust ikilisini gerekirse derler (`cargo`, ilk sefer ~2 dk). Pencere için
`sudo apt install libwebkit2gtk-4.1-dev libgtk-3-dev libsoup-3.0-dev libxdo-dev`;
bu kütüphaneler yoksa pencere açılmaz (yalnız `--ekransiz` çalışır). Ekran
tarayıcıdan açılmaz: sunucu her açılışta rastgele bir anahtar üretir, yalnız pencere bilir.

## Ekran

| Bölüm | Ne yapar |
|---|---|
| Sol sütun | Hız, sürüş modu, GPS/RTK, direksiyon, tabela simgesi ve mesafesi, aracı arkadan izleyen 3D görünüm (OGACA v2 modeli, LiDAR noktaları) |
| Harita | Seçili haritanın 3D görünümü (Gebze yarışma parkuru), hedef rota, Nav2 yolları, anlık yeni rota, GPS noktaları; üstte sıradaki dönüş kartı |
| Servisler | Başlat/durdur, sırayla başlat (LiDAR → Nav2 → RViz), park hedefi, günlük |
| Rota | **Rota oluştur:** başlangıç aracın konumu; haritada bitişe dokunun (araya dokunulanlar ara nokta), A* hemen çizer. **Davranışlar:** bekleme, engel/LiDAR aç-kapa, vites noktaları |
| Kameralar | ZED engel, şerit ve tabela görüntüleri |
| Asistan | Yazılı komut (“dur”, “otonom sür”, “park 3”, “LiDAR'ı başlat”, “durum”), LLM yorumcusunun son yorumu, son tabelalar |
| Ayarlar | Nav2 sürüş değerleri, 6 servo (MQTT `192.168.3.100`) |
| Dok | GPS takibi açıkken **Otonom sür / Sürüşü bitir**, her zaman **Tümünü durdur** |

Konum yokken araç hedef rotanın başında “park hâlinde” gösterilir. Benzetim yoktur:
ROS çalışmıyorsa ekran “veri yok / ROS 2 yok” der.

## Ekransız sürüş

`surus_baslat.sh` (varsayılan: mavros, rslidar, nav2, gps) servisleri sırayla başlatır,
her birinin hazır olmasını bekler. GPS takibi (`src/nav2_dry_run_cpp/src/gps_surus.cpp`) pencere açmaz ve
**“Otonom sür” komutu gelmeden aracı hareket ettirmez**. Komut: ekrandaki düğme,
asistan, ya da `--otonom-basla` (yalnız güvenli alanda). Açılışta çalışması için
`ogaca-surus.service` dosyasındaki adımlar.

Sunucu yalnız `127.0.0.1`'i dinler ve anahtarsız hiçbir isteğe (tarayıcı dahil) yanıt vermez.

## Güvenlik katmanları

- **LiDAR güvenlik kapısı** (`src/nav2_dry_run_cpp/src/safety_gate.cpp`): aracın
  genişliğinde 2 m içinde nokta görürse ya da veri bayatlarsa `/guvenlik/dur`.
- **GPS + şerit** (`rust/.../surus_birlestirme.rs`): düzde ikisi birlikte, virajda
  yalnız GPS, GPS kaybında en çok 8 sn yavaş şeritle, hiçbiri yoksa DUR.
- **Engel/tabela DUR**, UDP DUR, MQTT mod kontrolü: `src/nav2_dry_run_cpp/src/gps_surus.cpp`.

## Dosyalar

- `baslat.sh`, `surus_baslat.sh`, `ogaca-surus.service` — başlatma
- `web/` — ekran (`index.html`, `app.js`, `sahne.js` 3D, `tabelalar.js`, `model/arac.obj`)
- Sunucu: `rust/crates/ogaca_ekran` · telemetri: `src/nav2_dry_run_cpp/src/operator_telemetry_bridge.cpp`
- Simülasyon: `cd rust && cargo run --release -p ogaca_sim`
