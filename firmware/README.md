# Firmware (ESP32)

| Klasör | Kart | Görev |
|---|---|---|
| `gateway_queue/` | Servo/enkoder kartı (W5500 Ethernet) | PC'den MQTT alır, ESP-NOW ile ana karta iletir |
| `main_board/` | Ana kart (motor, direksiyon) | ESP-NOW komutuyla aracı sürer, geri bildirim yollar |

## ESP-NOW güvenliği

**Eski durum:** İki kart da `FF:FF:FF:FF:FF:FF` yayın adresine düz metin
(`SN0500`, `DF1`…) gönderiyordu, ana kart gönderenin MAC'ine hiç bakmıyordu.
Aynı Wi-Fi kanalındaki başka bir ESP'nin `SN....` yayını aracı sürebiliyordu
(sahada başka iki ESP'nin verisi karıştı ve araç kendi kendine hareket etti).

**Şimdi** (`ogaca_espnow.h`):

- Her paket `OGC1` başlığı, yön (komut/geri bildirim), açılış kimliği ve artan
  sayaç taşır; takım anahtarıyla HMAC-SHA256 imzalanır.
- İmzası tutmayan, tekrar oynatılan, yanlış yönden gelen paket elenir; komut
  zaman aşımı (1 sn) tazelenmez, araç durur.
- İlk doğrulanmış paketten sonra karşı kartın MAC'i öğrenilir ve gönderim o MAC'e
  (unicast) yapılır. Unicast'te MAC katmanı ACK ve yeniden deneme yapar.
- Ana kart artık yalnızca tam `SN` + 4 rakam kabul eder (eskiden `SNxx` gibi bozuk
  bir metin `0` = tam sol direksiyon oluyordu).
- Elenen paket sayısı MQTT'de: `/oGaca/geri-bildirim/espnow-reddedilen`. Bu sayı
  artıyorsa çevrede aynı kanalda yayın yapan başka ESP'ler var demektir.

### Kurulum

1. `ogaca_anahtar.h` iki klasörde de olmalı ve **aynı** olmalı (git'e girmez).
   Yoksa: `ogaca_anahtar.h.ornek` dosyasına bakın. Dosya yoksa derleme uyarı verir
   ve herkese açık varsayılan anahtar kullanılır.
2. `ogaca_espnow.h` iki klasörde birebir aynı olmalı (Arduino IDE eskiz klasörü
   dışından `#include` yapamadığı için iki kopya var). Kontrol:
   `cmp gateway_queue/ogaca_espnow.h main_board/ogaca_espnow.h`
3. **İki kartı birlikte** yükleyin. Eski yazılımlı kart yenisiyle konuşamaz.
4. İsteğe bağlı MAC sabitleme: kartlar açılışta seri ekrana kendi MAC'ini yazar.
   `main_board.ino` içindeki `GATEWAY_MAC` ve `gateway_queue.ino` içindeki
   `ANA_KART_MAC` alanlarına yazılırsa yalnızca o adresten paket kabul edilir.

### Test (donanımsız, PC'de)

```bash
cd firmware/test
g++ -std=c++17 -Wall -Wextra -I../gateway_queue espnow_cerceve_test.cpp -lcrypto -o /tmp/espnow_test && /tmp/espnow_test
```

### Sınırlar

- MQTT tarafı (`192.168.3.x` kablolu ağ, broker kimlik doğrulamasız) bu korumanın
  dışında: o ağa bağlanan biri `/oGaca/surus`'a yayın yapabilir.
- Karşı kart yeniden başlayınca yeni açılış kimliği kabul edilir; eski bir açılışa
  ait kaydedilmiş paket bir kez tekrar oynatılabilir. Rastlantısal karışmaya karşı
  sorun değil, kasıtlı saldırıya karşı tam koruma değildir.
