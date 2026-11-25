//! Servo ayarları için küçük MQTT 3.1.1 istemcisi (bağımlılıksız).
//!
//! Servo kartı `/oGaca/komut` konusundan "S<no>,<µs>" komutunu alır ve
//! `/oGaca/yanit` konusuna cevap verir (eski servo_ayar_penceresi.py ile aynı).
//! İstemci yalnızca servo kartı açıldığında bağlanır; QoS 0 kullanılır.

use std::io::{self, Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

pub const BROKER: &str = "192.168.3.100:1883";
pub const KOMUT_KONUSU: &str = "/oGaca/komut";
pub const YANIT_KONUSU: &str = "/oGaca/yanit";
pub const SERVO_BASLANGIC: [u32; 6] = [1507, 1967, 1527, 1977, 1500, 1546];
pub const SERVO_PINLERI: [u32; 6] = [13, 14, 27, 26, 25, 33];
pub const SERVO_MIN: u32 = 500;
pub const SERVO_MAX: u32 = 2500;
const CANLI_TUT_S: u16 = 5;

#[derive(Default)]
pub struct MqttDurum {
    pub bagli: bool,
    pub durum: String,
    pub son_yanit: Option<String>,
}

pub struct Mqtt {
    pub durum: Arc<Mutex<MqttDurum>>,
    gonder: Mutex<Option<Sender<String>>>,
}

impl Mqtt {
    pub fn new() -> Self {
        Self { durum: Arc::new(Mutex::new(MqttDurum { durum: "Bağlı değil".into(), ..Default::default() })), gonder: Mutex::new(None) }
    }

    /// Bağlantı iş parçacığını (bir kez) başlatır.
    pub fn baslat(&self) {
        let mut g = self.gonder.lock().unwrap_or_else(|e| e.into_inner());
        if g.is_some() {
            return;
        }
        let (tx, rx) = mpsc::channel();
        *g = Some(tx);
        let durum = Arc::clone(&self.durum);
        thread::spawn(move || dongu(rx, durum));
    }

    pub fn servo_gonder(&self, no: u32, deger: u32) -> Result<String, String> {
        if !(1..=6).contains(&no) {
            return Err("Servo numarası 1–6 olmalı.".into());
        }
        if !(SERVO_MIN..=SERVO_MAX).contains(&deger) {
            return Err(format!("S{no}: değer {SERVO_MIN}–{SERVO_MAX} µs arasında olmalı."));
        }
        self.baslat();
        if !self.durum.lock().map(|d| d.bagli).unwrap_or(false) {
            return Err(format!("MQTT bağlı değil ({BROKER}). Servo kartının ağını kontrol edin."));
        }
        let komut = format!("S{no},{deger}");
        self.gonder
            .lock()
            .ok()
            .and_then(|g| g.as_ref().map(|t| t.send(komut.clone())))
            .transpose()
            .map_err(|_| "MQTT iş parçacığı kapandı".to_string())?;
        Ok(komut)
    }
}

fn durum_yaz(d: &Arc<Mutex<MqttDurum>>, bagli: bool, metin: impl Into<String>) {
    if let Ok(mut d) = d.lock() {
        d.bagli = bagli;
        d.durum = metin.into();
    }
}

fn dongu(rx: Receiver<String>, durum: Arc<Mutex<MqttDurum>>) {
    loop {
        match oturum(&rx, &durum) {
            Ok(()) => return, // kanal kapandı
            Err(e) => durum_yaz(&durum, false, format!("MQTT bağlantısı yok ({BROKER}): {e}; 3 sn sonra tekrar")),
        }
        thread::sleep(Duration::from_secs(3));
    }
}

fn oturum(rx: &Receiver<String>, durum: &Arc<Mutex<MqttDurum>>) -> io::Result<()> {
    let adres: SocketAddr = BROKER.parse().map_err(|_| io::Error::other("geçersiz adres"))?;
    let mut akis = TcpStream::connect_timeout(&adres, Duration::from_secs(2))?;
    akis.set_nodelay(true)?;
    akis.set_read_timeout(Some(Duration::from_millis(200)))?;

    // CONNECT
    let mut degisken = Vec::new();
    metin_ekle(&mut degisken, "MQTT");
    degisken.extend_from_slice(&[4, 0x02]); // protokol 3.1.1, temiz oturum
    degisken.extend_from_slice(&CANLI_TUT_S.to_be_bytes());
    metin_ekle(&mut degisken, &format!("ogaca-ekran-{}", std::process::id()));
    paket_yaz(&mut akis, 0x10, &degisken)?;
    let (tur, govde) = paket_oku_bekle(&mut akis, Duration::from_secs(3))?;
    if tur != 0x20 || govde.get(1) != Some(&0) {
        return Err(io::Error::other(format!("bağlantı reddedildi (rc={:?})", govde.get(1))));
    }

    // SUBSCRIBE yanıt konusu (paket kimliği 1, QoS 0)
    let mut abone = vec![0, 1];
    metin_ekle(&mut abone, YANIT_KONUSU);
    abone.push(0);
    paket_yaz(&mut akis, 0x82, &abone)?;
    durum_yaz(durum, true, format!("MQTT bağlı ({BROKER})"));

    let mut son_gonderim = Instant::now();
    let mut tampon = Vec::new();
    loop {
        // Gönderilecek servo komutları
        loop {
            match rx.try_recv() {
                Ok(komut) => {
                    let mut p = Vec::new();
                    metin_ekle(&mut p, KOMUT_KONUSU);
                    p.extend_from_slice(komut.as_bytes());
                    paket_yaz(&mut akis, 0x30, &p)?;
                    son_gonderim = Instant::now();
                    durum_yaz(durum, true, format!("Gönderildi: {komut} µs · kart yanıtı bekleniyor"));
                }
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => return Ok(()),
            }
        }
        if son_gonderim.elapsed() >= Duration::from_secs(u64::from(CANLI_TUT_S) / 2) {
            paket_yaz(&mut akis, 0xC0, &[])?; // PINGREQ
            son_gonderim = Instant::now();
        }
        // Gelen paketler
        let mut parca = [0u8; 1024];
        match akis.read(&mut parca) {
            Ok(0) => return Err(io::Error::other("sunucu bağlantıyı kapattı")),
            Ok(n) => tampon.extend_from_slice(&parca[..n]),
            Err(e) if matches!(e.kind(), io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut) => {}
            Err(e) => return Err(e),
        }
        while let Some((tur, govde, uzunluk)) = paket_ayikla(&tampon) {
            tampon.drain(..uzunluk);
            if tur & 0xF0 == 0x30 && govde.len() >= 2 {
                let konu_uzunluk = usize::from(u16::from_be_bytes([govde[0], govde[1]]));
                let mut bas = 2 + konu_uzunluk;
                if tur & 0x06 != 0 {
                    bas += 2; // QoS>0 paket kimliği
                }
                if let Some(yuk) = govde.get(bas..) {
                    let metin = String::from_utf8_lossy(yuk).trim().to_owned();
                    if let Ok(mut d) = durum.lock() {
                        d.durum = format!("Kart yanıtı: {metin}");
                        d.son_yanit = Some(metin);
                    }
                }
            }
        }
    }
}

fn metin_ekle(v: &mut Vec<u8>, s: &str) {
    v.extend_from_slice(&(s.len() as u16).to_be_bytes());
    v.extend_from_slice(s.as_bytes());
}

fn paket_yaz(akis: &mut TcpStream, baslik: u8, govde: &[u8]) -> io::Result<()> {
    let mut p = vec![baslik];
    let mut kalan = govde.len();
    loop {
        let mut b = (kalan % 128) as u8;
        kalan /= 128;
        if kalan > 0 {
            b |= 0x80;
        }
        p.push(b);
        if kalan == 0 {
            break;
        }
    }
    p.extend_from_slice(govde);
    akis.write_all(&p)
}

/// Tampondan tam bir paket çıkarır: (başlık, gövde, toplam uzunluk).
fn paket_ayikla(t: &[u8]) -> Option<(u8, Vec<u8>, usize)> {
    let mut uzunluk = 0usize;
    let mut carpan = 1usize;
    let mut i = 1;
    loop {
        let b = *t.get(i)?;
        uzunluk += usize::from(b & 0x7F) * carpan;
        carpan *= 128;
        i += 1;
        if b & 0x80 == 0 {
            break;
        }
        if i > 4 {
            return None;
        }
    }
    let son = i + uzunluk;
    (t.len() >= son).then(|| (t[0], t[i..son].to_vec(), son))
}

fn paket_oku_bekle(akis: &mut TcpStream, sure: Duration) -> io::Result<(u8, Vec<u8>)> {
    let bitis = Instant::now() + sure;
    let mut tampon = Vec::new();
    let mut parca = [0u8; 256];
    while Instant::now() < bitis {
        match akis.read(&mut parca) {
            Ok(0) => break,
            Ok(n) => {
                tampon.extend_from_slice(&parca[..n]);
                if let Some((tur, govde, _)) = paket_ayikla(&tampon) {
                    return Ok((tur, govde));
                }
            }
            Err(e) if matches!(e.kind(), io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut) => {}
            Err(e) => return Err(e),
        }
    }
    Err(io::Error::other("CONNACK gelmedi"))
}

#[cfg(test)]
mod testler {
    use super::*;

    #[test]
    fn paket_ayiklanir() {
        let p = [0x30, 0x05, 0, 1, b'a', b'h', b'i'];
        let (tur, govde, n) = paket_ayikla(&p).unwrap();
        assert_eq!((tur, govde.len(), n), (0x30, 5, 7));
        assert!(paket_ayikla(&p[..4]).is_none());
    }
}
