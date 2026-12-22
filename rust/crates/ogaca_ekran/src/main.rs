//! OGACA araç ekranı sunucusu.
//!
//! `operator_ui/web/` altındaki araç ekranını sunar ve ona veri/komut sağlar:
//! - servisler: `ogaca_ui_core::ServiceManager` (ayrı süreç grupları, SIGINT→TERM→KILL)
//! - telemetri: C++ `operator_telemetry_bridge` düğümünün JSON satırları
//! - park hedefi: `navigation/gps_log.csv` güncellemesi (main.py yeniden yükler)
//!
//! Harici crate kullanılmaz; yalnızca standart kütüphane ve ogaca_ui_core.
//! Sunucu varsayılan olarak yalnızca 127.0.0.1'i dinler.
//!
//! Windows sürümü (planlama/izleme): ROS ve servisler yoktur; harita, rota (A*),
//! park hedefi ve viraj davranışları çalışır. Pencere WebView2 ile açılır.

// Windows'ta pencereli sürüm fazladan siyah konsol penceresi açmasın.
#![cfg_attr(all(windows, feature = "pencere", not(debug_assertions)), windows_subsystem = "windows")]

use std::collections::{HashMap, HashSet, VecDeque};
use std::env;
use std::fs;
use std::io::{self, BufRead, BufReader, Read, Seek, SeekFrom, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Component, Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

mod asistan;
mod ayarlar;
mod json;
mod mqtt;
mod rota;
mod sahne_veri;

use ogaca_ui_core::platform::{self, grup_sinyali as grup_sinyali_sonuc, saat_metni, SIGINT, SIGKILL};
use ogaca_ui_core::{distance_m, service_definitions, GpsPoint, ServiceManager, ServiceState};

// ---------------------------------------------------------------- sabitler

const VARSAYILAN_PORT: u16 = 8765;
const PARK_SAYISI: u32 = 6;
const TELEMETRI_BAYAT: Duration = Duration::from_secs(3);
const KOPRU_YENIDEN: Duration = Duration::from_secs(5);
const KAMERA_BAYAT_S: f64 = 3.0;
const TABELA_BAYAT_S: f64 = 60.0;
const LLM_BAYAT_S: f64 = 60.0;
const OLAY_ANAHTARI: &str = "arayuz";

/// Ekranda gösterilen gruplar; `operator_telemetry` ekranın kendi köprüsüdür, listede yok.
const GRUPLAR: &[(&str, &str, &[&str])] = &[
    ("sirali", "Sırayla başlatılanlar", &["rslidar", "nav2", "glim"]),
    ("ek", "İsteğe bağlı servisler", &["mavros", "gps", "rviz"]),
    ("goruntu", "Görüntü işleme", &["engel_zed", "serit_zed", "llm_ogaca", "tabela_zed"]),
    ("haritalama", "Haritalama", &["lio_sam"]),
];
// GLIM kendi 3B harita ekranını açar; RViz artık sıralı başlatmada değil (isteğe bağlı)
const SIRALI: &[&str] = &["rslidar", "nav2", "glim"];

const GPS_UYARI: &str = "Bu işlem GPS rotasını takip ederek aracı hareket ettirebilir. Devam etmeden önce doğru harita, hedef ve GPS konumunu kontrol edin.";

fn servis_notu(id: &str) -> &'static str {
    match id {
        "rviz" => "RViz açılınca sabit çerçeve olarak lidar_link seçili olmalı.",
        "gps" => "Aracı sürer. Yalnızca güvenli test alanında başlatın.",
        "serit_zed" => "Aynı ZED kamerasını kullanan servisleri birlikte başlatmayın.",
        "llm_ogaca" => "Yaklaşık 8 GB GPU belleği kullanır; kamera adımlarıyla aynı GPU'yu paylaşır.",
        "lio_sam" => "Önce uçuş kontrolcüsü ve LiDAR çalışmalı. Ayrıntı: navigation/haritalama/README.md",
        "glim" => "Önce uçuş kontrolcüsü ve LiDAR çalışmalı. LIO-SAM ile aynı anda açmayın. Ayrıntı: navigation/haritalama/README.md",
        _ => "",
    }
}

const HARITALAR: &[(&str, &str)] = &[
    ("gebze", "GEBZE"),
    ("zonguldak", "ZONGULDAK"),
    ("balkon", "BALKON"),
    ("kayit", "KAYIT"),
];

// ---------------------------------------------------------------- sinyaller

/// Normal mod seçilince araçta hep takılı olan sensörler kendiliğinden başlatılır ve kapanırsa
/// yeniden açılır. --baslat verilirse ya da OGACA_SENSOR_OTOBASLAT=0 ise kapalıdır.
static SENSOR_OTOBASLAT: AtomicBool = AtomicBool::new(true);
/// Araçta her zaman bağlı sensör servisleri (başlatma sırası).
const SENSORLER: &[&str] = &["mavros", "rslidar", "engel_zed"];
/// ZED engel durum dosyası bu kadar saniyeden eskiyse "bilinmiyor" sayılır.
const ZED_DURUM_BAYAT_S: f64 = 1.0;
/// ZED gözlemcisinin durma eşiği (zed_obstacle_observer: mesafe<1.5m).
const ZED_DURMA_ESIGI_M: f64 = 1.5;
/// Çıkış kodu: 0 normal; 42 = "Simülasyon seçildi, bu bilgisayarda aç"; 43 = "Normal seçildi, Docker'da aç"
/// (kısayol betiği ogaca_baslat.sh bunlara göre doğru pencereyi açar)
static CIKIS: AtomicI32 = AtomicI32::new(0);
const CIKIS_SIM_DEVRET: i32 = 42;
const CIKIS_NORMAL_DEVRET: i32 = 43;

/// Kısayol betiği OGACA_SIM_DEVRET=1 verirse, bu ortamda olmayan mod seçilince pencere kapanıp
/// betik uygun ortamı açar (Docker'da Gazebo, bilgisayarda ROS yoktur).
fn devret_acik() -> bool {
    env::var("OGACA_SIM_DEVRET").is_ok_and(|v| v == "1")
}

fn grup_sinyali(pid: u32, sinyal: i32) {
    // Başarısızlık (süreç zaten bitmiş) yok sayılır.
    let _ = grup_sinyali_sonuc(pid, sinyal);
}

// ---------------------------------------------------------------- JSON yardımcıları

fn js(metin: &str) -> String {
    let mut out = String::with_capacity(metin.len() + 2);
    out.push('"');
    for c in metin.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

fn js_secenek(metin: Option<&str>) -> String {
    metin.map(js).unwrap_or_else(|| "null".into())
}

fn js_noktalar(noktalar: &[(f64, f64)]) -> String {
    let mut out = String::with_capacity(noktalar.len() * 28 + 2);
    out.push('[');
    for (i, (lat, lon)) in noktalar.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str(&format!("[{lat:.8},{lon:.8}]"));
    }
    out.push(']');
    out
}

/// Düz JSON nesnesinden bir sayı alanı okur (`"lat":40.79`). null ise None.
fn json_sayi(json: &str, alan: &str) -> Option<f64> {
    let anahtar = format!("\"{alan}\":");
    let bas = json.find(&anahtar)? + anahtar.len();
    let kalan = json[bas..].trim_start();
    let son = kalan.find(|c: char| !(c.is_ascii_digit() || matches!(c, '-' | '+' | '.' | 'e' | 'E'))).unwrap_or(kalan.len());
    kalan[..son].parse().ok()
}

/// Düz JSON nesnesinden bir metin alanı okur (kaçış dizileriyle).
fn json_metin(json: &str, alan: &str) -> Option<String> {
    let anahtar = format!("\"{alan}\"");
    let mut konum = json.find(&anahtar)? + anahtar.len();
    let bytes = json.as_bytes();
    while konum < bytes.len() && (bytes[konum] == b' ' || bytes[konum] == b':') {
        konum += 1;
    }
    if bytes.get(konum) != Some(&b'"') {
        return None;
    }
    let mut out = String::new();
    let mut karakterler = json[konum + 1..].chars();
    while let Some(c) = karakterler.next() {
        match c {
            '"' => return Some(out),
            '\\' => match karakterler.next()? {
                'n' => out.push('\n'),
                't' => out.push('\t'),
                'r' => out.push('\r'),
                'u' => {
                    let kod: String = karakterler.by_ref().take(4).collect();
                    out.push(u32::from_str_radix(&kod, 16).ok().and_then(char::from_u32).unwrap_or('?'));
                }
                diger => out.push(diger),
            },
            c => out.push(c),
        }
    }
    None
}

// ---------------------------------------------------------------- dosya yardımcıları

fn dosya_yasi_s(yol: &Path) -> Option<f64> {
    let zaman = fs::metadata(yol).ok()?.modified().ok()?;
    Some(SystemTime::now().duration_since(zaman).map(|d| d.as_secs_f64()).unwrap_or(0.0))
}

fn taze(yol: &Path, bayat_s: f64) -> bool {
    dosya_yasi_s(yol).is_some_and(|yas| yas <= bayat_s)
}

fn mtime_s(yol: &Path) -> Option<f64> {
    let zaman = fs::metadata(yol).ok()?.modified().ok()?;
    zaman.duration_since(UNIX_EPOCH).ok().map(|d| d.as_secs_f64())
}

/// lat/lon sütunlu CSV (başlık adları esnek; başlıksızsa ilk iki sütun).
fn latlon_oku(yol: &Path) -> Vec<(f64, f64)> {
    let Ok(metin) = fs::read_to_string(yol) else { return Vec::new() };
    let mut satirlar = metin.lines();
    let Some(baslik) = satirlar.next() else { return Vec::new() };
    let adlar: Vec<String> = baslik.split(',').map(|a| a.trim().to_lowercase()).collect();
    let i_lat = adlar.iter().position(|a| a == "lat" || a == "latitude");
    let i_lon = adlar.iter().position(|a| a == "lon" || a == "lng" || a == "longitude");
    let (i_lat, i_lon, ilk) = match (i_lat, i_lon) {
        (Some(a), Some(b)) => (a, b, None),
        _ => (0, 1, Some(baslik)),
    };
    ilk.into_iter()
        .chain(satirlar)
        .filter_map(|satir| {
            let alanlar: Vec<&str> = satir.split(',').collect();
            let lat: f64 = alanlar.get(i_lat)?.trim().parse().ok()?;
            let lon: f64 = alanlar.get(i_lon)?.trim().parse().ok()?;
            (lat.is_finite() && lon.is_finite() && !(lat == 0.0 && lon == 0.0)).then_some((lat, lon))
        })
        .collect()
}

fn mesafe(a: (f64, f64), b: (f64, f64)) -> f64 {
    distance_m(
        GpsPoint { latitude_deg: a.0, longitude_deg: a.1 },
        GpsPoint { latitude_deg: b.0, longitude_deg: b.1 },
    )
}

fn en_yakin(rota: &[(f64, f64)], konum: (f64, f64)) -> usize {
    rota.iter()
        .enumerate()
        .map(|(i, p)| (i, mesafe(*p, konum)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(i, _)| i)
        .unwrap_or(0)
}

// ---------------------------------------------------------------- olay günlüğü

#[derive(Default)]
struct Gunluk {
    satirlar: Mutex<(VecDeque<String>, u64)>,
}

impl Gunluk {
    fn yaz(&self, mesaj: impl AsRef<str>) {
        let satir = format!("{}  {}", saat_metni(), mesaj.as_ref());
        println!("{satir}");
        if let Ok(mut g) = self.satirlar.lock() {
            if g.0.len() >= 1000 {
                g.0.pop_front();
            }
            g.0.push_back(satir);
            g.1 += 1;
        }
    }

    fn cikti(&self, son: usize) -> (Vec<String>, u64) {
        let g = self.satirlar.lock().unwrap_or_else(|e| e.into_inner());
        let bas = g.0.len().saturating_sub(son);
        (g.0.iter().skip(bas).cloned().collect(), g.1)
    }
}

// ---------------------------------------------------------------- uygulama durumu

#[derive(Default)]
struct Telemetri {
    /// Köprü satırı, sondaki "lidar"/"engel" dizileri çıkarılmış hâli (her yoklamada gönderilir).
    satir: Option<String>,
    zaman: Option<Instant>,
    hata: Option<String>,
    /// LiDAR/engel noktalarının ekran çerçevesindeki ikili tamponu (sahne_veri::lidar_ikili).
    lidar: Option<Arc<Vec<u8>>>,
    /// Son ayrıştırılan "lidar"/"engel" kuyruğu: değişmediyse yeniden ayrıştırılmaz.
    lidar_kuyruk: Option<String>,
    lidar_surum: u64,
}

static LIDAR_SURUMU: AtomicU64 = AtomicU64::new(0);

/// Köprüden (ya da simülasyondan) gelen telemetri satırını kaydeder. LiDAR/engel dizileri
/// yalnız değiştiklerinde, kilit dışında bir kez ayrıştırılıp ikili tampona çevrilir.
fn telemetri_kaydet(app: &Uygulama, satir: &str) {
    let (cekirdek, kuyruk) = sahne_veri::telemetri_ayir(satir);
    let yeni = kuyruk.filter(|k| {
        let t = app.tele.lock().unwrap_or_else(|e| e.into_inner());
        t.lidar_kuyruk.as_deref() != Some(*k)
    });
    let ikili = yeni.and_then(|k| {
        let surum = LIDAR_SURUMU.fetch_add(1, Ordering::SeqCst) + 1;
        sahne_veri::lidar_ikili(k, surum).ok().map(|b| (k.to_owned(), surum, Arc::new(b)))
    });
    let mut t = app.tele.lock().unwrap_or_else(|e| e.into_inner());
    if let Some((k, surum, b)) = ikili {
        t.lidar = Some(b);
        t.lidar_kuyruk = Some(k);
        t.lidar_surum = surum;
    }
    t.satir = Some(cekirdek);
    t.zaman = Some(Instant::now());
    t.hata = None;
}

/// Aracın hedef rotadaki anlık viraj durumu ("VİRAJ" rozeti) ve ZED engel algısının açık/kapalı durumu.
struct VirajDurumu {
    durum: &'static str, // "yok" | "yaklasiyor" | "virajda"
    mesafe: Option<f64>, // yaklaşırken virajın başlangıcına, içindeyken bitişine kalan m
    zed_kapali: bool,    // davranışlara (viraj dahil) göre engel algısı kapalı mı
    lidar_kapali: bool,  // davranışlara göre LiDAR kapalı mı
    zed_bizim_kapattik: bool, // gözlemci sürecini biz durdurduk (viraj bitince yeniden açılacak)
    zed_acma_bekleme: Option<Instant>,
}

impl Default for VirajDurumu {
    fn default() -> Self {
        Self { durum: "yok", mesafe: None, zed_kapali: false, lidar_kapali: false, zed_bizim_kapattik: false, zed_acma_bekleme: None }
    }
}

/// Virajlara otomatik eklenen ZED ve LiDAR kapatma davranışları viraj bölgesinin başından bu kadar ÖNCE konur
/// (bölgenin kendisi zaten virajın başlamasından ~2 m önce başlar), açma davranışları bitiminden bu kadar SONRA.
/// Çok erken kapatmak, virajdan önceki düz yolda engele karşı korumasız bırakır.
const VIRAJ_ERKEN_KAPATMA_M: f64 = 2.0;
const VIRAJ_GEC_ACMA_M: f64 = 1.0;
/// Engel durumu "açık"a dönünce gözlemci süreci bu bekleme sonrası yeniden açılır (kısa dalgalanmaları atlar).
const ZED_ACMA_BEKLEME: Duration = Duration::from_millis(800);
/// Gözlemcinin açılması birkaç saniye sürer: "engel açık" noktasına bu kadar kala süreç yeniden başlatılır ki
/// araç noktayı geçtiğinde hazır olsun (davranış ve rozet noktada değişir, yalnız süreç erken ısınır).
const ZED_ONCEDEN_ACMA_M: f64 = 6.0;

struct Uygulama {
    /// Her açılışta üretilen rastgele anahtar; yalnız uygulama penceresi bilir
    anahtar: String,
    kok: PathBuf,
    web: PathBuf,
    ros_var: bool,
    /// Açılışta seçilir: None = henüz seçilmedi, "normal" = araç (ROS), "sim" = Gazebo simülasyonu
    mod_: Mutex<Option<&'static str>>,
    /// Simülasyon durum yazısı (arayüzde gösterilir) ve kontrolcü süreci canlı mı
    sim_durum: Mutex<String>,
    sim_surus_canli: AtomicBool,
    /// Bu oturum simülasyon süreçlerini gerçekten başlattı (kapanışta yalnız o zaman konteynerler/süreçler temizlenir;
    /// başka bir oturumun konteynerlerine dokunulmaz)
    sim_yurutuldu: AtomicBool,
    /// Simülasyonda çalışan engel / şerit gözlemcisi konteyneri sayıları
    engel_gozlemci_sayac: std::sync::atomic::AtomicI32,
    nav2_sim_sayac: std::sync::atomic::AtomicI32,
    nav2_sim_hazir: std::sync::atomic::AtomicBool,
    serit_gozlemci_sayac: std::sync::atomic::AtomicI32,
    viraj: Mutex<VirajDurumu>,
    servisler: Mutex<ServiceManager>,
    baslangic: Mutex<HashMap<&'static str, Instant>>,
    gunluk: Gunluk,
    tele: Mutex<Telemetri>,
    sirali: Mutex<Option<String>>,
    sirali_calisiyor: AtomicBool,
    yan_surecler: Mutex<Vec<u32>>,
    kapaniyor: AtomicBool,
    /// Kullanıcının (ya da viraj/park kuralının) durdurduğu servisler: sensör bekçisi bunları yeniden açmaz.
    elle_durdurulan: Mutex<HashSet<&'static str>>,
    yol_agi: Arc<rota::YolAgiOnbellek>,
    canli_rota: Mutex<Option<String>>,
    /// Elle sürüş rota kaydı: Some = kayıt açık, içinde (lat, lon) noktaları.
    kayit: Mutex<Option<Vec<(f64, f64)>>>,
    tabela_gecmisi: Mutex<VecDeque<(f64, String)>>,
    mqtt: mqtt::Mqtt,
}

impl Uygulama {
    fn yol(&self, goreli: &str) -> PathBuf {
        self.kok.join(goreli)
    }

    fn hedef_rota(&self) -> PathBuf {
        // Simülasyonda deneme için OGACA_SIM_ROTA ile başka bir rota dosyası verilebilir (kontrolcü de bunu sürer)
        if self.sim_mi() {
            if let Some(p) = env::var_os("OGACA_SIM_ROTA") {
                return PathBuf::from(p);
            }
        }
        self.yol("navigation/gps_log.csv")
    }

    fn gebze_parkuru(&self) -> Option<PathBuf> {
        [
            "navigation/rotalar/yarisma_Parkuru_2026_OVAT.csv",
            "navigation/rotalar/-harita---yarisma_Parkuru_2026_OVAT.csv",
            "navigation/gebze.csv",
        ]
        .iter()
        .map(|g| self.yol(g))
        .find(|p| p.is_file())
    }

    fn mod_adi(&self) -> Option<&'static str> {
        *self.mod_.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn sim_mi(&self) -> bool {
        self.mod_adi() == Some("sim")
    }

    fn telemetri_satiri(&self) -> Option<String> {
        let t = self.tele.lock().ok()?;
        match (&t.satir, t.zaman) {
            (Some(satir), Some(zaman)) if zaman.elapsed() < TELEMETRI_BAYAT => Some(satir.clone()),
            _ => None,
        }
    }

    fn canli_konum(&self) -> Option<(f64, f64)> {
        let satir = self.telemetri_satiri()?;
        Some((json_sayi(&satir, "lat")?, json_sayi(&satir, "lon")?))
    }

    // ------------------------------------------------------------ servisler
    fn servis_baslat(&self, id: &str) -> Result<(), String> {
        if !self.ros_var {
            return Err("Bu bilgisayarda ROS 2 Jazzy yok (/opt/ros/jazzy).".into());
        }
        let tanim = service_definitions().iter().find(|d| d.id == id).ok_or("bilinmeyen servis")?;
        let mut yonetici = self.servisler.lock().map_err(|_| "kilit hatası")?;
        yonetici.start(id)?;
        drop(yonetici);
        self.elle_durdurulan.lock().unwrap_or_else(|e| e.into_inner()).remove(tanim.id);
        if let Ok(mut b) = self.baslangic.lock() {
            b.insert(tanim.id, Instant::now());
        }
        self.gunluk.yaz(format!("{} başlatıldı.", tanim.name));
        Ok(())
    }

    fn servis_durdur(&self, id: &str) -> Result<(), String> {
        let tanim = service_definitions().iter().find(|d| d.id == id).ok_or("bilinmeyen servis")?;
        self.servisler.lock().map_err(|_| "kilit hatası")?.stop(id)?;
        self.elle_durdurulan.lock().unwrap_or_else(|e| e.into_inner()).insert(tanim.id);
        self.gunluk.yaz(format!("{} için durdurma sinyali gönderildi.", tanim.name));
        Ok(())
    }

    fn calisiyor_mu(&self, id: &str) -> bool {
        self.servisler
            .lock()
            .ok()
            .and_then(|y| y.status(id))
            .is_some_and(|s| matches!(s.state, ServiceState::Starting | ServiceState::Running))
    }

    /// Servisin bu başlatmadan sonraki çıktısı (log dosyası birikimli tutulur).
    fn son_calisma_ciktisi(&self, id: &str) -> String {
        let metin = self.servisler.lock().ok().and_then(|y| y.logs(id, 600)).unwrap_or_default();
        match metin.rfind("===== Rust UI launch") {
            Some(i) => metin[i..].to_owned(),
            None => metin,
        }
    }

    fn hepsini_durdur(&self) {
        *self.sirali.lock().unwrap_or_else(|e| e.into_inner()) = None;
        self.elle_durdurulan.lock().unwrap_or_else(|e| e.into_inner()).extend(SENSORLER.iter().copied());
        if let Ok(mut y) = self.servisler.lock() {
            y.stop_all();
        }
        self.gunluk.yaz("Tümünü durdur: tüm servislere durdurma sinyali gönderildi.");
    }
}

// ---------------------------------------------------------------- ROS ortamı

fn ortam_betigi(kok: &Path, dizin: &Path, komut: &str) -> String {
    let q = |p: &Path| format!("'{}'", p.to_string_lossy().replace('\'', "'\\''"));
    format!(
        "cd {d}\nexport OGACA_ROOT={k}\nexport PATH={v}:$PATH\nsource /opt/ros/jazzy/setup.bash\n[ -f {i} ] && source {i}\nexport ROS_DOMAIN_ID=0\nunset ROS_LOCALHOST_ONLY\nexport ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST\nexec {komut}\n",
        d = q(dizin),
        k = q(kok),
        v = q(&kok.join(".venv/bin")),
        i = q(&kok.join("install/setup.bash")),
    )
}

/// Snap (VS Code terminali vb.) kirliliğini alt süreçlerden temizler.
fn temiz_ortam(komut: &mut Command) {
    for (anahtar, _) in env::vars_os() {
        let a = anahtar.to_string_lossy();
        if a.starts_with("SNAP")
            || matches!(a.as_ref(), "LOCPATH" | "GTK_PATH" | "GTK_EXE_PREFIX" | "GTK_IM_MODULE_FILE"
                | "GDK_PIXBUF_MODULEDIR" | "GDK_PIXBUF_MODULE_FILE" | "GIO_MODULE_DIR"
                | "GSETTINGS_SCHEMA_DIR" | "LD_PRELOAD" | "VSCODE_NLS_CONFIG" | "PYTHONHOME")
        {
            komut.env_remove(&anahtar);
        }
    }
    if let Some(path) = env::var_os("PATH") {
        let temiz: Vec<PathBuf> = env::split_paths(&path)
            .filter(|p| {
                let p = p.to_string_lossy();
                !p.contains("/snap/code") && !p.contains("/snap/core") && !p.contains("/snap/gnome")
            })
            .collect();
        if let Ok(path) = env::join_paths(temiz) {
            komut.env("PATH", path);
        }
    }
}

fn ros_komutu(kok: &Path, komut: &str) -> Command {
    let mut c = Command::new("bash");
    c.args(["--noprofile", "--norc", "-c", &ortam_betigi(kok, kok, komut)])
        .current_dir(kok)
        .stdin(Stdio::null());
    platform::ayri_surec_grubu(&mut c);
    temiz_ortam(&mut c);
    c
}

/// Topic'ten veri akıyor mu? (tek mesaj, en çok `sure` saniye)
fn topic_var_mi(kok: &Path, topic: &str, sure: u32) -> bool {
    ros_komutu(kok, &format!("timeout {sure} ros2 topic echo --once {topic} > /dev/null 2>&1"))
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .is_ok_and(|s| s.success())
}

// ---------------------------------------------------------------- telemetri köprüsü

/// Kayıt açıkken GPS izini örnekler: her 0,5 m'de bir nokta eklenir.
fn kayit_dongusu(app: Arc<Uygulama>) {
    const ARALIK_M: f64 = 0.5;
    while !app.kapaniyor.load(Ordering::SeqCst) {
        thread::sleep(Duration::from_millis(200));
        let aktif = app.kayit.lock().map(|k| k.is_some()).unwrap_or(false);
        if !aktif {
            continue;
        }
        let Some(satir) = app.telemetri_satiri() else { continue };
        if !satir.contains("\"fix_var\":true") {
            continue;
        }
        let (Some(lat), Some(lon)) = (json_sayi(&satir, "lat"), json_sayi(&satir, "lon")) else { continue };
        let Ok(yeni) = GpsPoint::new(lat, lon) else { continue };
        if let Ok(mut k) = app.kayit.lock() {
            if let Some(noktalar) = k.as_mut() {
                let uzak = noktalar.last().is_none_or(|&(la, lo)| {
                    GpsPoint::new(la, lo).is_ok_and(|son| distance_m(son, yeni) >= ARALIK_M)
                });
                if uzak {
                    noktalar.push((lat, lon));
                }
            }
        }
    }
}

fn kayit_ozeti(app: &Uygulama) -> (bool, usize, f64) {
    let k = app.kayit.lock().unwrap_or_else(|e| e.into_inner());
    match k.as_ref() {
        None => (false, 0, 0.0),
        Some(n) => {
            let mesafe = n.windows(2).filter_map(|w| {
                Some(distance_m(GpsPoint::new(w[0].0, w[0].1).ok()?, GpsPoint::new(w[1].0, w[1].1).ok()?))
            }).sum();
            (true, n.len(), mesafe)
        }
    }
}

fn telemetri_dongusu(app: Arc<Uygulama>) {
    while !app.kapaniyor.load(Ordering::SeqCst) {
        let mut komut = ros_komutu(
            &app.kok,
            "ros2 run nav2_dry_run_cpp operator_telemetry_bridge --ros-args -p json_stdout:=true -p 'output_file:=\"\"'",
        );
        komut.stdout(Stdio::piped()).stderr(Stdio::piped());
        let mut cocuk = match komut.spawn() {
            Ok(c) => c,
            Err(e) => {
                app.tele.lock().unwrap_or_else(|e| e.into_inner()).hata = Some(format!("köprü başlatılamadı: {e}"));
                thread::sleep(KOPRU_YENIDEN);
                continue;
            }
        };
        let pid = cocuk.id();
        app.yan_surecler.lock().unwrap_or_else(|e| e.into_inner()).push(pid);

        if let Some(hata_akisi) = cocuk.stderr.take() {
            let app2 = Arc::clone(&app);
            thread::spawn(move || {
                for satir in BufReader::new(hata_akisi).lines().map_while(Result::ok) {
                    let kucuk = satir.to_lowercase();
                    if kucuk.contains("error") || kucuk.contains("not found") || kucuk.contains("no such") {
                        let kisa: String = satir.chars().take(160).collect();
                        app2.tele.lock().unwrap_or_else(|e| e.into_inner()).hata = Some(kisa);
                    }
                }
            });
        }
        if let Some(cikti) = cocuk.stdout.take() {
            for satir in BufReader::new(cikti).lines().map_while(Result::ok) {
                let satir = satir.trim();
                if satir.starts_with('{') && satir.ends_with('}') {
                    telemetri_kaydet(&app, satir);
                }
            }
        }
        let _ = cocuk.wait();
        app.yan_surecler.lock().unwrap_or_else(|e| e.into_inner()).retain(|p| *p != pid);
        if app.kapaniyor.load(Ordering::SeqCst) {
            break;
        }
        thread::sleep(KOPRU_YENIDEN);
    }
}

// ---------------------------------------------------------------- mod ve simülasyon

fn sim_mumkun(kok: &Path) -> bool {
    let gz_var = env::var_os("PATH")
        .is_some_and(|p| env::split_paths(&p).any(|d| d.join("gz").is_file()));
    gz_var && kok.join("simulasyon/worlds/gebze_parkuru.sdf").is_file()
}

/// Açılışta bir kez: "normal" (araç, ROS) ya da "sim" (Gazebo). Seçim sonradan değişmez.
fn mod_sec(app: &Arc<Uygulama>, secim: &'static str) -> Result<(), String> {
    {
        let mut m = app.mod_.lock().unwrap_or_else(|e| e.into_inner());
        if m.is_some() {
            return Err("Mod zaten seçildi; değiştirmek için uygulamayı yeniden açın.".into());
        }
        if secim == "sim" && !sim_mumkun(&app.kok) {
            if devret_acik() {
                // Bu ortamda Gazebo yok: pencereyi kapat, kısayol betiği simülasyonu bilgisayarda açsın
                CIKIS.store(CIKIS_SIM_DEVRET, Ordering::SeqCst);
                platform::kapatma_iste();
                return Ok(());
            }
            return Err("Gazebo kurulu değil ya da simulasyon/ klasörü eksik (sudo apt install gz-harmonic).".into());
        }
        if secim == "normal" && !app.ros_var && devret_acik() {
            CIKIS.store(CIKIS_NORMAL_DEVRET, Ordering::SeqCst);
            platform::kapatma_iste();
            return Ok(());
        }
        *m = Some(secim);
    }
    if secim == "sim" {
        app.gunluk.yaz("Mod: SİMÜLASYON (Gazebo). Başlamak için \"Otonom sür\"e basın.");
        let a = Arc::clone(app);
        thread::spawn(move || sim_baslat(a));
        return Ok(());
    }
    app.gunluk.yaz("Mod: NORMAL (araç).");
    if !app.ros_var {
        app.gunluk.yaz("UYARI: /opt/ros/jazzy bulunamadı; servisler başlatılamaz, telemetri yok.");
    } else {
        let a = Arc::clone(app);
        thread::spawn(move || telemetri_dongusu(a));
        let a = Arc::clone(app);
        thread::spawn(move || kayit_dongusu(a));
        if SENSOR_OTOBASLAT.load(Ordering::SeqCst) {
            let a = Arc::clone(app);
            thread::spawn(move || sensor_bekcisi(a));
        }
    }
    Ok(())
}

/// Snap kütüphane yollarını (VS Code terminali) Gazebo gibi harici programlardan uzak tutar.
fn sim_ortami(komut: &mut Command) {
    temiz_ortam(komut);
    komut.env("OGACA_SIM_OTURUM", std::process::id().to_string());
    if let Some(ld) = env::var_os("LD_LIBRARY_PATH") {
        let temiz: Vec<PathBuf> = env::split_paths(&ld).filter(|p| !p.to_string_lossy().contains("/snap/")).collect();
        match env::join_paths(temiz) {
            Ok(v) if !v.is_empty() => {
                komut.env("LD_LIBRARY_PATH", v);
            }
            _ => {
                komut.env_remove("LD_LIBRARY_PATH");
            }
        }
    }
    for a in ["XDG_DATA_HOME", "XDG_DATA_DIRS", "XDG_CONFIG_DIRS"] {
        if env::var(a).is_ok_and(|v| v.contains("/snap/")) {
            komut.env_remove(a);
        }
    }
}

/// Bu projenin Gazebo/kontrolcü süreçlerini bulur ve kapatır. Gazebo'nun "sunucu" ve "arayüz" alt süreçleri
/// üst süreç kapanınca yetim kalıp arkada çalışmayı sürdürür: yeni açılan pencere o eski sunucuya
/// (eski araç konumu, eski durum) bağlanır ve hiç sıfırlanmamış görünürdü. Süreçler, bu projenin
/// simulasyon/models yolunu taşıyan ortamlarından tanınır; başka Gazebo oturumlarına dokunulmaz.
///
/// Her oturum, açtığı süreçlere OGACA_SIM_OTURUM=<kendi pid'si> etiketi koyar:
/// - kapanışta (`sadece_benim`) yalnızca kendi etiketli süreçler kapatılır (hemen yeniden açılan yeni oturuma dokunulmaz);
/// - açılışta etiketi olmayan (eski sürüm) ya da sahibi artık yaşamayan süreçler kapatılır.
fn eski_sim_surecleri_kapat(app: &Uygulama, sadece_benim: bool) {
    let isaret = format!("GZ_SIM_RESOURCE_PATH={}", app.yol("simulasyon/models").display());
    let benim = std::process::id();
    let mut bulunan: Vec<u32> = vec![];
    if let Ok(dizin) = fs::read_dir("/proc") {
        for girdi in dizin.flatten() {
            let Some(pid) = girdi.file_name().to_str().and_then(|a| a.parse::<u32>().ok()) else { continue };
            if pid == benim {
                continue;
            }
            let komut = fs::read(format!("/proc/{pid}/cmdline")).map(|c| String::from_utf8_lossy(&c).replace('\0', " ")).unwrap_or_default();
            let surus = komut.contains("simulasyon/kontrolcu/build/surus");
            let gz = komut.starts_with("gz ") || komut.contains("/gz sim") || komut.contains("ruby") && komut.contains("gz");
            if !(surus || gz) {
                continue;
            }
            let ortam = fs::read(format!("/proc/{pid}/environ")).map(|e| String::from_utf8_lossy(&e).replace('\0', "\n")).unwrap_or_default();
            let etiket = ortam.lines().find_map(|s| s.strip_prefix("OGACA_SIM_OTURUM=")).and_then(|v| v.parse::<u32>().ok());
            if !(surus || etiket.is_some() || ortam.lines().any(|s| s == isaret)) {
                continue;
            }
            let kapat = if sadece_benim {
                etiket == Some(benim)
            } else {
                // başka bir canlı oturumun süreçlerine dokunma
                match etiket {
                    Some(sahip) => sahip != benim && !Path::new(&format!("/proc/{sahip}")).exists(),
                    None => true,
                }
            };
            if kapat {
                bulunan.push(pid);
            }
        }
    }
    if bulunan.is_empty() {
        return;
    }
    app.gunluk.yaz(format!("Önceki oturumdan kalan {} simülasyon süreci kapatılıyor.", bulunan.len()));
    for pid in &bulunan {
        grup_sinyali(*pid, SIGINT);
        // Tek süreç (grup lideri değilse) için de gönder
        platform::surec_sinyali(*pid, SIGINT);
    }
    thread::sleep(Duration::from_millis(1500));
    for pid in &bulunan {
        grup_sinyali(*pid, SIGKILL);
        platform::surec_sinyali(*pid, SIGKILL);
    }
    thread::sleep(Duration::from_millis(500));
}

const SIM_SERIT_KONTEYNER: &str = "ogaca-sim-serit";

/// Mevcut şerit gözlemcisini (navigation/serit_zed_gozlemci.py, YOLOPv2) DEĞİŞTİRMEDEN
/// Docker image'ında çalıştırır. ZED kamera kütüphanesi yerine Gazebo görüntüsünü veren
/// simulasyon/zed_kamera_sim kütüphanesi yüklenir (OGACA_ZED_CAMERA_LIBRARY). Gözlemci
/// çizimli görüntüyü navigation/logs/serit_zed_goruntu.jpg'ye yazar ve şerit sapmasını
/// 5009 portundan kontrolcüye yollar. Docker/image yoksa şerit kullanılmaz (yalnız GPS).
fn sim_serit_gozlemcisi(app: Arc<Uygulama>) {
    let docker_var = env::var_os("PATH").is_some_and(|p| env::split_paths(&p).any(|d| d.join("docker").is_file()));
    let imaj = env::var("OGACA_IMAGE").unwrap_or_else(|_| "ogaca:current".into());
    let hesap = |k: &mut Command| k.stdout(Stdio::null()).stderr(Stdio::null()).stdin(Stdio::null()).status();
    if !docker_var || !hesap(Command::new("docker").args(["image", "inspect", &imaj])).is_ok_and(|s| s.success()) {
        app.gunluk.yaz(format!("Şerit gözlemcisi başlatılamadı: Docker ya da '{imaj}' image'ı yok; yalnız GPS ile sürülür."));
        return;
    }
    let kutuphane_dizini = app.yol("simulasyon/zed_kamera_sim");
    if !kutuphane_dizini.join("libogaca_zed_camera.so").is_file() {
        let mut k = Command::new("gcc");
        k.args(["-O2", "-shared", "-fPIC", "-o", "libogaca_zed_camera.so", "zed_kamera_sim.c"]).current_dir(&kutuphane_dizini);
        if !hesap(&mut k).is_ok_and(|s| s.success()) {
            app.gunluk.yaz("Şerit gözlemcisi başlatılamadı: simulasyon/zed_kamera_sim derlenemedi (gcc).");
            return;
        }
    }
    let agirlik = env::var("OGACA_YOLOP_WEIGHTS_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|_| PathBuf::from(env::var_os("HOME").unwrap_or_default()).join("ogaca-models/yolop"));
    if !agirlik.join("yolopv2.pt").is_file() {
        app.gunluk.yaz(format!("Şerit gözlemcisi başlatılamadı: {}/yolopv2.pt yok.", agirlik.display()));
        return;
    }
    let mut args: Vec<String> = ["-e", "NVIDIA_DRIVER_CAPABILITIES=all", "-e", "OGACA_ZED_CAMERA_LIBRARY=/sim/libogaca_zed_camera.so"]
        .map(String::from)
        .into();
    args.extend(["--runtime=nvidia".into(), "-v".into(), format!("{}:/sim:ro", kutuphane_dizini.display())]);
    args.extend(["-v".into(), format!("{}:/opt/ogaca/yolop/data/weights:ro", agirlik.display())]);
    args.extend(["-v".into(), format!("{}:/opt/ogaca/navigation/logs", app.yol("navigation/logs").display())]);
    args.extend(["-w", "/opt/ogaca/navigation", "--entrypoint", "/opt/ogaca/.venv/bin/python3"].map(String::from));
    args.extend([imaj, "-u".into(), "serit_zed_gozlemci.py".into()]);
    app.serit_gozlemci_sayac.fetch_add(1, Ordering::SeqCst);
    sim_konteyner(&app, SIM_SERIT_KONTEYNER, "Şerit", args);
    app.serit_gozlemci_sayac.fetch_sub(1, Ordering::SeqCst);
}

const SIM_ENGEL_KONTEYNER: &str = "ogaca-sim-engel";
const SIM_NAV2_KONTEYNER: &str = "ogaca-sim-nav2";

/// Simülasyonda Servisler listesindeki bir servis çalışıyor mu? None: simülasyonda bu servis tanımsız (gerçek durumu kullanılır).
/// Simülasyonda çalışanlar: sensörler (mavros = GPS/IMU), GPS rota takibi (kontrolcü), RSLidar sürücüsü, şerit ve engel
/// gözlemcileri. Simüle edilmeyenler (Nav2, RViz, LLM, tabela, LIO-SAM) kapalı görünür.
fn sim_servis_calisiyor(app: &Uygulama, id: &str) -> Option<bool> {
    let kontrolcu = app.sim_surus_canli.load(Ordering::SeqCst);
    Some(match id {
        "mavros" | "gps" => kontrolcu,
        "rslidar" => kontrolcu && app.telemetri_satiri().is_some_and(|t| t.contains("\"lidar_surucu\":true")),
        "engel_zed" => app.engel_gozlemci_sayac.load(Ordering::SeqCst) > 0,
        "serit_zed" => app.serit_gozlemci_sayac.load(Ordering::SeqCst) > 0,
        "nav2" => app.nav2_sim_sayac.load(Ordering::SeqCst) > 0,
        "rviz" | "llm_ogaca" | "tabela_zed" | "lio_sam" | "glim" => false,
        _ => return None,
    })
}

/// Simülasyonda bir servisi başlatır/durdurur (arayüzdeki Servisler düğmeleri).
fn sim_servis_islem(app: &Arc<Uygulama>, id: &str, baslat: bool) -> Result<(), String> {
    let komut = |ad: &str| -> Result<(), String> {
        if !app.sim_surus_canli.load(Ordering::SeqCst) {
            return Err("Simülasyon kontrolcüsü çalışmıyor.".into());
        }
        let dizin = app.yol("navigation/logs");
        fs::create_dir_all(&dizin).map_err(|e| e.to_string())?;
        fs::write(dizin.join(ad), b"1").map_err(|e| e.to_string())
    };
    match (id, baslat) {
        ("rslidar", true) => komut("sim_lidar_ac"),
        ("rslidar", false) => komut("sim_lidar_kapat"),
        ("engel_zed", true) => {
            if !zed_engel_calisiyor(app) {
                zed_engel_ac(app);
            }
            Ok(())
        }
        ("engel_zed", false) => {
            zed_engel_kapat(app);
            Ok(())
        }
        ("serit_zed", true) => {
            if app.serit_gozlemci_sayac.load(Ordering::SeqCst) == 0 {
                let a = Arc::clone(app);
                thread::spawn(move || sim_serit_gozlemcisi(a));
            }
            Ok(())
        }
        ("serit_zed", false) => {
            let _ = Command::new("docker")
                .args(["rm", "-f", SIM_SERIT_KONTEYNER])
                .stdin(Stdio::null())
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .status();
            Ok(())
        }
        ("nav2", true) => {
            if !app.sim_surus_canli.load(Ordering::SeqCst) {
                return Err("Simülasyon kontrolcüsü çalışmıyor.".into());
            }
            if app.nav2_sim_sayac.load(Ordering::SeqCst) == 0 {
                let a = Arc::clone(app);
                thread::spawn(move || sim_nav2(a));
            }
            Ok(())
        }
        ("nav2", false) => {
            let _ = Command::new("docker")
                .args(["rm", "-f", SIM_NAV2_KONTEYNER])
                .stdin(Stdio::null())
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .status();
            Ok(())
        }
        ("mavros" | "gps", _) => Err("Simülasyonda sensörler ve sürüş kontrolcüyle birlikte çalışır; ayrı başlatılmaz.".into()),
        _ => Err("Bu servis simülasyonda yok (RViz, LLM, tabela, LIO-SAM ve GLIM simüle edilmiyor).".into()),
    }
}

/// Gazebo penceresinin kamerası aracın arkasından takip etsin (elle ayarlamak gerekmesin).
/// Varsayılan Gazebo arayüzündeki CameraTracking eklentisinin hizmetleri: önce uzaklık
/// (araç çerçevesinde: 7 m arkada, 3.5 m yukarıda), sonra takip. Arayüz geç açıldığından
/// 90 sn boyunca yeniden denenir.
/// Her simülasyon açılışında yeni park düzeni: dunya_uret rastgele tohumla yalnız
/// simulasyon/worlds/gebze_parkuru_oturum.sdf yazar (park tabelaları ve dubaları değişir).
/// Kayıtlı parkur dosyalarına dokunulmaz. dunya_uret derlenmemişse bir kez derlenir.
fn oturum_dunyasi(app: &Uygulama, rota: &Path) -> Result<PathBuf, String> {
    let uretici = app.yol(if cfg!(windows) { "rust/target/release/dunya_uret.exe" } else { "rust/target/release/dunya_uret" });
    if !uretici.is_file() {
        let derlendi = Command::new("cargo")
            .args(["build", "--quiet", "--release", "-p", "ogaca_sim", "--bin", "dunya_uret"])
            .current_dir(app.yol("rust"))
            .stdin(Stdio::null())
            .status()
            .is_ok_and(|s| s.success());
        if !derlendi || !uretici.is_file() {
            return Err("dunya_uret derlenemedi".into());
        }
    }
    let tohum = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(1, |d| d.as_nanos() as u64 % 1_000_000_007);
    let cikti = Command::new(&uretici)
        .arg(app.yol("navigation/gebze.csv"))
        .arg(rota)
        .arg(app.yol("simulasyon/worlds"))
        .args(["--oturum", &tohum.to_string()])
        .stdin(Stdio::null())
        .output()
        .map_err(|e| e.to_string())?;
    let dunya = app.yol("simulasyon/worlds/gebze_parkuru_oturum.sdf");
    if !cikti.status.success() || !dunya.is_file() {
        return Err(String::from_utf8_lossy(&cikti.stderr).trim().to_owned());
    }
    app.gunluk.yaz(format!("Park düzeni bu oturum için yeniden dağıtıldı (tohum {tohum})."));
    Ok(dunya)
}

fn gazebo_kamerasi_takip(app: &Uygulama) {
    let hizmet = |ad: &str, istek_turu: &str, istek: &str| -> bool {
        let mut k = Command::new("gz");
        k.args(["service", "-s", ad, "--reqtype", istek_turu, "--reptype", "gz.msgs.Boolean", "--timeout", "2000", "--req", istek]);
        sim_ortami(&mut k);
        k.output().is_ok_and(|o| o.status.success() && String::from_utf8_lossy(&o.stdout).contains("data: true"))
    };
    let son = Instant::now() + Duration::from_secs(90);
    while Instant::now() < son && !app.kapaniyor.load(Ordering::SeqCst) {
        if hizmet("/gui/follow/offset", "gz.msgs.Vector3d", "x: -7.0, y: 0.0, z: 3.5")
            && hizmet("/gui/follow", "gz.msgs.StringMsg", "data: \"ogaca\"")
        {
            app.gunluk.yaz("Gazebo kamerası aracı arkadan takip ediyor.");
            return;
        }
        thread::sleep(Duration::from_secs(2));
    }
    app.gunluk.yaz("Gazebo kamera takibi açılamadı (arayüz hazır olmadı); Gazebo'da araca sağ tıklayıp Follow seçebilirsiniz.");
}

/// Gerçek Nav2 yığını (nav2_dry_run.launch.py, auto_avoidance_supervisor dahil) simülasyonda aynen çalışır:
/// Docker'da ROS köprüsü (simulasyon/ros_koprusu) Gazebo verisini gerçek MAVROS/RSLidar topic'lerine çevirir.
fn sim_nav2(app: Arc<Uygulama>) {
    let docker_var = env::var_os("PATH").is_some_and(|p| env::split_paths(&p).any(|d| d.join("docker").is_file()));
    let imaj = env::var("OGACA_IMAGE").unwrap_or_else(|_| "ogaca:current".into());
    let sessiz = |k: &mut Command| k.stdout(Stdio::null()).stderr(Stdio::null()).stdin(Stdio::null()).status();
    if !docker_var || !sessiz(Command::new("docker").args(["image", "inspect", &imaj])).is_ok_and(|s| s.success()) {
        app.gunluk.yaz(format!("Nav2 başlatılamadı: Docker ya da '{imaj}' image'ı yok."));
        return;
    }
    let betik = "set -e\nsource /opt/ros/jazzy/setup.bash\nsource /opt/ogaca/install/setup.bash\n\
        export OGACA_ROOT=/opt/ogaca ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST\n\
        unset ROS_LOCALHOST_ONLY\n/usr/bin/python3 /sim/sim_ros_koprusu.py &\nexec ros2 launch nav2_dry_run nav2_dry_run.launch.py\n";
    let args: Vec<String> = vec![
        "-v".into(),
        format!("{}:/sim:ro", app.yol("simulasyon/ros_koprusu").display()),
        "-w".into(),
        "/opt/ogaca".into(),
        "--entrypoint".into(),
        "bash".into(),
        imaj,
        "-c".into(),
        betik.into(),
    ];
    app.nav2_sim_hazir.store(false, Ordering::SeqCst);
    app.nav2_sim_sayac.fetch_add(1, Ordering::SeqCst);
    sim_konteyner(&app, SIM_NAV2_KONTEYNER, "Nav2", args);
    app.nav2_sim_sayac.fetch_sub(1, Ordering::SeqCst);
}

/// ZED engel gözlemcisi şu an çalışıyor mu (simülasyonda konteyner, normal modda `engel_zed` servisi).
fn zed_engel_calisiyor(app: &Uygulama) -> bool {
    if app.sim_mi() {
        app.engel_gozlemci_sayac.load(Ordering::SeqCst) > 0
    } else {
        app.calisiyor_mu("engel_zed")
    }
}

/// Virajda ZED engel gözlemcisini kapatır. Kapattıysa true.
fn zed_engel_kapat(app: &Arc<Uygulama>) -> bool {
    if !zed_engel_calisiyor(app) {
        return false;
    }
    if app.sim_mi() {
        let _ = Command::new("docker")
            .args(["rm", "-f", SIM_ENGEL_KONTEYNER])
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status();
        true
    } else {
        app.servis_durdur("engel_zed").is_ok()
    }
}

/// Viraj bitince ZED engel gözlemcisini yeniden açar.
fn zed_engel_ac(app: &Arc<Uygulama>) {
    if app.sim_mi() {
        let a = Arc::clone(app);
        thread::spawn(move || sim_engel_gozlemcisi(a));
    } else if let Err(e) = app.servis_baslat("engel_zed") {
        app.gunluk.yaz(format!("ZED engel gözlemcisi açılamadı: {e}"));
    }
}

/// Mevcut engel gözlemcisini (C++ zed_obstacle_observer, derinlik + Rust filtresi) DEĞİŞTİRMEDEN
/// Docker image'ında çalıştırır. ZED adaptör kütüphanesinin yerine Gazebo renk+derinlik görüntüsünü
/// veren simulasyon/zed_kamera_sim kütüphanesi bağlanır. Gözlemci 1.5 m'den yakın engel görürse
/// 5008 portundan kontrolcüye DUR, kalkınca SERBEST yollar; çizimli görüntüyü engel_zed_goruntu.jpg'ye yazar.
fn sim_engel_gozlemcisi(app: Arc<Uygulama>) {
    let docker_var = env::var_os("PATH").is_some_and(|p| env::split_paths(&p).any(|d| d.join("docker").is_file()));
    let imaj = env::var("OGACA_IMAGE").unwrap_or_else(|_| "ogaca:current".into());
    let sessiz = |k: &mut Command| k.stdout(Stdio::null()).stderr(Stdio::null()).stdin(Stdio::null()).status();
    if !docker_var || !sessiz(Command::new("docker").args(["image", "inspect", &imaj])).is_ok_and(|s| s.success()) {
        app.gunluk.yaz(format!("Engel gözlemcisi başlatılamadı: Docker ya da '{imaj}' image'ı yok; engelde durulmaz."));
        return;
    }
    let kutuphane = app.yol("simulasyon/zed_kamera_sim/libogaca_zed_camera.so");
    if !kutuphane.is_file() {
        app.gunluk.yaz("Engel gözlemcisi başlatılamadı: sim kamera kütüphanesi yok (serit gözlemcisi derlemeyi dener).");
        return;
    }
    let mut args: Vec<String> = vec!["-e".into(), "OGACA_ROOT=/opt/ogaca".into()];
    if let Some(esik) = ayarlar::ortam_degeri(&app.kok, "OGACA_ZED_DURMA_M") {
        args.extend(["-e".into(), format!("OGACA_ZED_DURMA_M={esik}")]);
    }
    // Gözlemci ZED adaptörünü RUNPATH'ten (/opt/ogaca/build/nav2_dry_run_cpp) yükler: yerine sim kütüphanesi bağlanır
    args.extend(["-v".into(), format!("{}:/opt/ogaca/build/nav2_dry_run_cpp/libogaca_zed_camera.so:ro", kutuphane.display())]);
    args.extend(["-v".into(), format!("{}:/opt/ogaca/navigation/logs", app.yol("navigation/logs").display())]);
    args.extend([
        "-w".into(),
        "/opt/ogaca/navigation".into(),
        "--entrypoint".into(),
        "/opt/ogaca/install/nav2_dry_run_cpp/lib/nav2_dry_run_cpp/zed_obstacle_observer".into(),
        imaj,
    ]);
    app.engel_gozlemci_sayac.fetch_add(1, Ordering::SeqCst);
    sim_konteyner(&app, SIM_ENGEL_KONTEYNER, "Engel", args);
    app.engel_gozlemci_sayac.fetch_sub(1, Ordering::SeqCst);
}

/// Ortak: docker konteyneri başlatır, çıktısını günlüğe etiketle aktarır, bitene kadar bekler.
fn sim_konteyner(app: &Arc<Uygulama>, ad: &str, etiket: &str, args: Vec<String>) {
    let sessiz = |k: &mut Command| k.stdout(Stdio::null()).stderr(Stdio::null()).stdin(Stdio::null()).status();
    let _ = sessiz(Command::new("docker").args(["rm", "-f", ad]));
    let mut k = Command::new("docker");
    k.args(["run", "--rm", "--init", "--name", ad, "--net=host"])
        .args(&args)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    platform::ayri_surec_grubu(&mut k);
    sim_ortami(&mut k);
    let mut cocuk = match k.spawn() {
        Ok(c) => c,
        Err(e) => return app.gunluk.yaz(format!("{etiket} gözlemcisi çalıştırılamadı: {e}")),
    };
    let pid = cocuk.id();
    app.yan_surecler.lock().unwrap_or_else(|e| e.into_inner()).push(pid);
    app.gunluk.yaz(format!("{etiket} gözlemcisi başlatılıyor."));
    for akis in [
        cocuk.stdout.take().map(|o| Box::new(o) as Box<dyn Read + Send>),
        cocuk.stderr.take().map(|o| Box::new(o) as Box<dyn Read + Send>),
    ]
    .into_iter()
    .flatten()
    {
        let a = Arc::clone(app);
        let etiket = etiket.to_owned();
        thread::spawn(move || {
            let mut son = String::new();
            let mut sayac = 0u32;
            for satir in BufReader::new(akis).lines().map_while(Result::ok) {
                // Aynı satır saniyede onlarca kez gelebilir: tekrarları sustur
                if satir == son {
                    sayac += 1;
                    continue;
                }
                if sayac > 0 {
                    a.gunluk.yaz(format!("{etiket}: (önceki satır {sayac} kez daha)"));
                    sayac = 0;
                }
                if etiket == "Nav2" && (satir.contains("Managed nodes are active") || satir.contains("NAV2 READY")) {
                    a.nav2_sim_hazir.store(true, Ordering::SeqCst);
                }
                a.gunluk.yaz(format!("{etiket}: {satir}"));
                son = satir;
            }
        });
    }
    let _ = cocuk.wait();
    app.yan_surecler.lock().unwrap_or_else(|e| e.into_inner()).retain(|p| *p != pid);
}

fn sim_baslat(app: Arc<Uygulama>) {
    let durum = |m: &str| *app.sim_durum.lock().unwrap_or_else(|e| e.into_inner()) = m.to_owned();
    let hata = |m: String| {
        app.gunluk.yaz(format!("Simülasyon başlatılamadı: {m}"));
        *app.sim_durum.lock().unwrap_or_else(|e| e.into_inner()) = format!("Hata: {m}");
    };
    let rust = app.yol("rust");
    let cekirdek = app.yol("rust/target/release/libogaca_ui_core.so");
    if !cekirdek.is_file() {
        durum("Sürüş çekirdeği derleniyor…");
        let mut k = Command::new("cargo");
        k.args(["build", "--release", "-p", "ogaca_ui_core"]).current_dir(&rust);
        sim_ortami(&mut k);
        if !k.status().is_ok_and(|s| s.success()) || !cekirdek.is_file() {
            return hata("sürüş çekirdeği (libogaca_ui_core.so) derlenemedi".into());
        }
    }
    let surus = app.yol("simulasyon/kontrolcu/build/surus");
    if !surus.is_file() {
        durum("Simülasyon kontrolcüsü derleniyor…");
        let dizin = app.yol("simulasyon/kontrolcu/build");
        let _ = fs::create_dir_all(&dizin);
        let ok = |k: &mut Command| {
            sim_ortami(k);
            k.current_dir(&dizin).stdout(Stdio::null()).stderr(Stdio::null());
            k.status().is_ok_and(|s| s.success())
        };
        let cm = ok(Command::new("cmake").args(["..", "-DCMAKE_BUILD_TYPE=Release"]));
        let mk = cm && ok(&mut Command::new("make"));
        if !mk || !surus.is_file() {
            return hata("kontrolcü derlenemedi (cmake, libgz-transport13-dev, libjpeg-dev gerekir)".into());
        }
    }
    if app.kapaniyor.load(Ordering::SeqCst) {
        return;
    }

    // Her açılışta temiz başlangıç: önceki oturumdan kalan Gazebo ve kontrolcü varsa kapat
    let _ = fs::create_dir_all(app.yol("navigation/logs"));
    eski_sim_surecleri_kapat(&app, false);
    // Başka bir canlı OGACA simülasyon oturumu kontrolcü portlarını tutuyorsa ona dokunma: konteyner adları ve
    // "otonom sür" bayrağı oturumlar arasında ortaktır, iki oturum birbirini bozar.
    if std::net::TcpListener::bind(("127.0.0.1", 5601)).is_err() {
        return hata("Başka bir OGACA simülasyonu açık (5601 portu dolu). Önce onu kapatın; o oturuma dokunmadım.".into());
    }
    durum("Parkur hazırlanıyor…");
    let rota_dosyasi = env::var_os("OGACA_SIM_ROTA").map(PathBuf::from).unwrap_or_else(|| app.yol("navigation/gps_log.csv"));
    let dunya_dosyasi = match oturum_dunyasi(&app, &rota_dosyasi) {
        Ok(d) => d,
        Err(e) => {
            app.gunluk.yaz(format!("Oturum parkuru üretilemedi ({e}); kayıtlı parkur açılıyor (park düzeni sabit)."));
            app.yol("simulasyon/worlds/gebze_parkuru.sdf")
        }
    };
    durum("Gazebo açılıyor…");
    let kayit = app.yol("navigation/logs/sim_gazebo.log");
    let log = fs::File::create(&kayit).ok();
    let mut gz = Command::new("gz");
    // OGACA_SIM_PENCERESIZ=1: Gazebo arayüzü açılmaz (deneme/otomasyon için); varsayılan pencereli
    if env::var("OGACA_SIM_PENCERESIZ").is_ok_and(|v| v == "1") {
        gz.args(["sim", "-s", "-r", "--headless-rendering"]);
    } else {
        gz.args(["sim", "-r"]);
    }
    gz.arg(&dunya_dosyasi)
        .env("GZ_SIM_RESOURCE_PATH", app.yol("simulasyon/models"))
        .stdin(Stdio::null());
    platform::ayri_surec_grubu(&mut gz);
    match log.as_ref().and_then(|f| Some((f.try_clone().ok()?, f.try_clone().ok()?))) {
        Some((o, e)) => gz.stdout(o).stderr(e),
        None => gz.stdout(Stdio::null()).stderr(Stdio::null()),
    };
    sim_ortami(&mut gz);
    let gz_pid = match gz.spawn() {
        Ok(c) => c.id(),
        Err(e) => return hata(format!("gz çalıştırılamadı: {e}")),
    };
    app.yan_surecler.lock().unwrap_or_else(|e| e.into_inner()).push(gz_pid);
    if !env::var("OGACA_SIM_PENCERESIZ").is_ok_and(|v| v == "1") {
        let a = Arc::clone(&app);
        thread::spawn(move || gazebo_kamerasi_takip(&a));
    }

    durum("Kontrolcü bağlanıyor…");
    let mut k = Command::new(&surus);
    k.args(["--sunucu", "--dunya", "gebze_parkuru", "--kok"])
        .arg(&app.kok)
        .arg("--rota")
        // Varsayılan: arayüzden kaydedilen hedef rota; OGACA_SIM_ROTA ile (deneme için) başka dosya verilebilir
        .arg(&rota_dosyasi)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    platform::ayri_surec_grubu(&mut k);
    sim_ortami(&mut k);
    let mut cocuk = match k.spawn() {
        Ok(c) => c,
        Err(e) => return hata(format!("kontrolcü çalıştırılamadı: {e}")),
    };
    let pid = cocuk.id();
    app.yan_surecler.lock().unwrap_or_else(|e| e.into_inner()).push(pid);
    app.sim_surus_canli.store(true, Ordering::SeqCst);
    app.sim_yurutuldu.store(true, Ordering::SeqCst);
    {
        let a = Arc::clone(&app);
        thread::spawn(move || sim_serit_gozlemcisi(a));
        let a = Arc::clone(&app);
        thread::spawn(move || sim_engel_gozlemcisi(a));
    }
    if let Some(hata_akisi) = cocuk.stderr.take() {
        let a = Arc::clone(&app);
        thread::spawn(move || {
            for satir in BufReader::new(hata_akisi).lines().map_while(Result::ok) {
                a.gunluk.yaz(format!("Simülasyon: {satir}"));
            }
        });
    }
    let Some(cikti) = cocuk.stdout.take() else { return };
    for satir in BufReader::new(cikti).lines().map_while(Result::ok) {
        let satir = satir.trim();
        if satir.starts_with('{') && satir.ends_with('}') {
            telemetri_kaydet(&app, satir);
            durum("Hazır");
        } else if !satir.is_empty() {
            app.gunluk.yaz(format!("Simülasyon: {satir}"));
        }
    }
    let _ = cocuk.wait();
    app.sim_surus_canli.store(false, Ordering::SeqCst);
    app.yan_surecler.lock().unwrap_or_else(|e| e.into_inner()).retain(|p| *p != pid);
    if !app.kapaniyor.load(Ordering::SeqCst) {
        durum("Kontrolcü kapandı");
        app.gunluk.yaz("Simülasyon kontrolcüsü kapandı (Gazebo kapatılmış olabilir).");
    }
}

// ---------------------------------------------------------------- sıralı başlatma

fn sirali_baslat(app: Arc<Uygulama>) -> bool {
    if app.sirali_calisiyor.swap(true, Ordering::SeqCst) {
        return false;
    }
    thread::spawn(move || {
        for id in SIRALI {
            let ad = service_definitions().iter().find(|d| d.id == *id).map(|d| d.name).unwrap_or(id);
            *app.sirali.lock().unwrap_or_else(|e| e.into_inner()) = Some(format!("{ad} başlatılıyor"));
            // Simülasyonda servisler ROS ile değil simülasyon süreçleriyle açılır
            if app.sim_mi() {
                let simde_yok = matches!(*id, "rviz" | "glim" | "lio_sam" | "llm_ogaca" | "tabela_zed");
                match if simde_yok { None } else { sim_servis_calisiyor(&app, id) } {
                    None => {
                        app.gunluk.yaz(format!("{ad} simülasyonda yok, atlandı."));
                        continue;
                    }
                    Some(false) => {
                        if let Err(e) = sim_servis_islem(&app, id, true) {
                            app.gunluk.yaz(format!("{ad} başlatılamadı: {e}"));
                            *app.sirali.lock().unwrap_or_else(|e| e.into_inner()) = Some(format!("{ad} başlatılamadı"));
                            app.sirali_calisiyor.store(false, Ordering::SeqCst);
                            return;
                        }
                    }
                    Some(true) => {}
                }
                if *id == "nav2" {
                    let son = Instant::now() + Duration::from_secs(90);
                    while !app.nav2_sim_hazir.load(Ordering::SeqCst) && Instant::now() < son {
                        thread::sleep(Duration::from_millis(500));
                    }
                    if !app.nav2_sim_hazir.load(Ordering::SeqCst) {
                        let mesaj = format!("{ad} hazır olmadı, sıra durdu");
                        app.gunluk.yaz(&mesaj);
                        *app.sirali.lock().unwrap_or_else(|e| e.into_inner()) = Some(mesaj);
                        app.sirali_calisiyor.store(false, Ordering::SeqCst);
                        return;
                    }
                }
                app.gunluk.yaz(format!("{ad} hazır."));
                continue;
            }
            if !app.calisiyor_mu(id) {
                if let Err(e) = app.servis_baslat(id) {
                    app.gunluk.yaz(format!("{ad} başlatılamadı: {e}"));
                    *app.sirali.lock().unwrap_or_else(|e| e.into_inner()) = Some(format!("{ad} başlatılamadı"));
                    app.sirali_calisiyor.store(false, Ordering::SeqCst);
                    return;
                }
            }
            if !hazir_bekle(&app, id) {
                let mesaj = format!("{ad} hazır olmadı, sıra durdu");
                app.gunluk.yaz(&mesaj);
                *app.sirali.lock().unwrap_or_else(|e| e.into_inner()) = Some(mesaj);
                app.sirali_calisiyor.store(false, Ordering::SeqCst);
                return;
            }
            app.gunluk.yaz(format!("{ad} hazır."));
        }
        *app.sirali.lock().unwrap_or_else(|e| e.into_inner()) = None;
        app.sirali_calisiyor.store(false, Ordering::SeqCst);
    });
    true
}

/// Ekransız sürüş: verilen servisleri sırayla başlatır, her birinin hazır
/// olmasını bekler; biri hazır olmazsa durur ve başlatılanları kapatmaz
/// (güvenlik kapısı ve sürüş köprüsü kendi güvenli durumlarına geçer).
/// navigation/main.py ekransızken bu dosyaları komut olarak okur.
fn otonom_komut(app: &Uygulama, ad: &str) -> Result<(), String> {
    if app.sim_mi() {
        if !app.sim_surus_canli.load(Ordering::SeqCst) {
            return Err("Simülasyon kontrolcüsü çalışmıyor; Gazebo açılışını bekleyin.".into());
        }
    } else if !app.calisiyor_mu("gps") {
        return Err("GPS rota takibi çalışmıyor; önce Servisler'den başlatın.".into());
    }
    let dizin = app.yol("navigation/logs");
    fs::create_dir_all(&dizin).map_err(|e| e.to_string())?;
    fs::write(dizin.join(ad), b"1").map_err(|e| e.to_string())
}

fn otomatik_baslat(app: &Uygulama, liste: &[String]) -> bool {
    for id in liste {
        let ad = service_definitions().iter().find(|d| d.id == id).map(|d| d.name).unwrap_or(id);
        app.gunluk.yaz(format!("Otomatik başlatma: {ad}"));
        if let Err(e) = app.servis_baslat(id) {
            app.gunluk.yaz(format!("Otomatik başlatma durdu: {ad} başlatılamadı ({e})"));
            return false;
        }
        if !servis_hazir_bekle(app, id) {
            app.gunluk.yaz(format!("Otomatik başlatma durdu: {ad} hazır olmadı."));
            return false;
        }
        app.gunluk.yaz(format!("{ad} hazır."));
    }
    app.gunluk.yaz("Otomatik başlatma tamamlandı.");
    true
}

/// MAVROS'un hazır olması IMU verisinin telemetriye gelmesiyle anlaşılır; diğerleri hazir_bekle ile.
fn servis_hazir_bekle(app: &Uygulama, id: &str) -> bool {
    if id != "mavros" {
        return hazir_bekle(app, id);
    }
    let son = Instant::now() + Duration::from_secs(30);
    while Instant::now() < son && app.calisiyor_mu(id) {
        if app.telemetri_satiri().is_some_and(|t| json_sayi(&t, "imu_hz").unwrap_or(0.0) > 1.0) {
            return true;
        }
        thread::sleep(Duration::from_secs(1));
    }
    false
}

/// Normal modda araçta hep takılı sensörleri (MAVROS, LiDAR, ZED engel) sırayla başlatır, sonra
/// izler: elle durdurulmadığı hâlde kapanan sensörü artan beklemeyle (10 s → 2 dk) yeniden açar.
/// Sürüş başlatmaz; araç hareket etmez.
fn sensor_bekcisi(app: Arc<Uygulama>) {
    let ad = |id: &str| service_definitions().iter().find(|d| d.id == id).map(|d| d.name).unwrap_or("?");
    app.gunluk.yaz("Takılı sensörler başlatılıyor (MAVROS, LiDAR, ZED engel).");
    for id in SENSORLER {
        if app.kapaniyor.load(Ordering::SeqCst) || platform::kapatma_istendi() {
            return;
        }
        if app.calisiyor_mu(id) {
            continue;
        }
        if let Err(e) = app.servis_baslat(id) {
            app.gunluk.yaz(format!("{} başlatılamadı: {e}", ad(id)));
            continue;
        }
        if servis_hazir_bekle(&app, id) {
            app.gunluk.yaz(format!("{} hazır.", ad(id)));
        } else {
            app.gunluk.yaz(format!("{} hazır olmadı; bağlantısını kontrol edin.", ad(id)));
        }
    }
    // id -> (sıradaki deneme zamanı, art arda deneme sayısı, son başlatma)
    let mut durum: HashMap<&str, (Instant, u32, Instant)> = HashMap::new();
    loop {
        thread::sleep(Duration::from_secs(2));
        if app.kapaniyor.load(Ordering::SeqCst) || platform::kapatma_istendi() {
            return;
        }
        let simdi = Instant::now();
        for id in SENSORLER {
            let kayit = durum.entry(id).or_insert((simdi, 0, simdi));
            if app.calisiyor_mu(id) {
                // Bir dakika ayakta kaldıysa bekleme sıfırlanır
                if kayit.1 > 0 && simdi.duration_since(kayit.2) > Duration::from_secs(60) {
                    kayit.1 = 0;
                }
                continue;
            }
            if app.elle_durdurulan.lock().unwrap_or_else(|e| e.into_inner()).contains(id) {
                kayit.1 = 0;
                continue;
            }
            if simdi < kayit.0 {
                continue;
            }
            let bekleme = Duration::from_secs((10u64 << kayit.1.min(4)).min(120));
            app.gunluk.yaz(format!("{} kapandı; yeniden başlatılıyor.", ad(id)));
            if let Err(e) = app.servis_baslat(id) {
                app.gunluk.yaz(format!("{} yeniden başlatılamadı: {e}", ad(id)));
            }
            *kayit = (simdi + bekleme, kayit.1 + 1, simdi);
        }
    }
}

fn hazir_bekle(app: &Uygulama, id: &str) -> bool {
    let son = Instant::now() + Duration::from_secs(30);
    match id {
        "rslidar" => {
            while Instant::now() < son {
                if !app.calisiyor_mu(id) {
                    return false;
                }
                if topic_var_mi(&app.kok, "/rslidar_points", 3) {
                    return true;
                }
            }
            false
        }
        "nav2" => {
            const HATALAR: &[&str] = &[
                "GPS fix invalid; ignoring fix.",
                "Failed to bring up all requested nodes.",
                "Failed to activate local_costmap",
            ];
            while Instant::now() < son {
                if !app.calisiyor_mu(id) {
                    return false;
                }
                let cikti = app.son_calisma_ciktisi(id);
                if HATALAR.iter().any(|h| cikti.contains(h)) {
                    app.gunluk.yaz("MAVROS'u başlatın; GPS fix status -1 ise geçerli fix gelmeden Nav2 etkinleşemez.");
                    return false;
                }
                if cikti.contains("Managed nodes are active") {
                    return true;
                }
                thread::sleep(Duration::from_secs(1));
            }
            false
        }
        _ => {
            thread::sleep(Duration::from_secs(1));
            app.calisiyor_mu(id)
        }
    }
}

// ---------------------------------------------------------------- park hedefi

fn park_hedefi_sec(app: &Arc<Uygulama>, komut: &str) {
    match komut.parse::<u32>() {
        Ok(r) if (1..=PARK_SAYISI).contains(&r) => {
            app.gunluk.yaz(format!("Park hedefi → {r}"));
            let app = Arc::clone(app);
            thread::spawn(move || hedef_degistir(&app, r));
        }
        _ => app.gunluk.yaz(format!("Park hedefi: geçersiz değer yok sayıldı ({komut:?})")),
    }
}

/// Son durağı değiştirir: gps_log.csv, aracın canlı konumundan itibaren seçilen
/// park rotasıyla birleştirilir; navigation/main.py dosya değişimini fark eder.
fn hedef_degistir(app: &Uygulama, rakam: u32) {
    let dosya_adi = if rakam == 1 { "park1.csv".to_owned() } else { format!("park{rakam}1.csv") };
    let park = app.yol(&format!("navigation/rotalar/--rota--{dosya_adi}"));
    if !park.is_file() {
        app.gunluk.yaz(format!("UYARI: hedef {rakam} için rota dosyası yok ({})", park.display()));
        return;
    }
    let Some(konum) = app.canli_konum() else {
        app.gunluk.yaz(format!("UYARI: hedef {rakam}: aracın canlı konumu bilinmiyor, atlandı."));
        return;
    };
    let hedef = app.hedef_rota();
    let eski = latlon_oku(&hedef);
    let alt = latlon_oku(&park);
    if alt.is_empty() {
        app.gunluk.yaz(format!("UYARI: hedef {rakam} rotası okunamadı."));
        return;
    }
    let i_eski = if eski.is_empty() { 0 } else { en_yakin(&eski, konum) };
    let i_alt = en_yakin(&alt, konum);
    let yeni: Vec<(f64, f64)> = eski[..i_eski].iter().chain(alt[i_alt..].iter()).copied().collect();
    if yeni.len() < 2 {
        app.gunluk.yaz(format!("UYARI: hedef {rakam}: birleşik rota çok kısa, atlandı."));
        return;
    }
    let mut metin = String::from("lat,lon\n");
    for (lat, lon) in &yeni {
        metin.push_str(&format!("{lat:.8},{lon:.8}\n"));
    }
    let gecici = hedef.with_extension("csv.tmp");
    match fs::write(&gecici, metin).and_then(|_| fs::rename(&gecici, &hedef)) {
        Ok(()) => app.gunluk.yaz(format!("Hedef {rakam}: gps_log.csv güncellendi → {dosya_adi} ({} nokta).", yeni.len())),
        Err(e) => app.gunluk.yaz(format!("UYARI: gps_log.csv yazılamadı: {e}")),
    }
}

// ---------------------------------------------------------------- HTTP

struct Istek {
    yontem: String,
    yol: String,
    sorgu: HashMap<String, String>,
    basliklar: HashMap<String, String>,
    govde: String,
}

fn yuzde_coz(metin: &str) -> String {
    let b = metin.as_bytes();
    let mut out = Vec::with_capacity(b.len());
    let mut i = 0;
    while i < b.len() {
        match b[i] {
            b'%' if i + 2 < b.len() => {
                if let Ok(v) = u8::from_str_radix(&metin[i + 1..i + 3], 16) {
                    out.push(v);
                    i += 3;
                    continue;
                }
                out.push(b'%');
            }
            b'+' => out.push(b' '),
            c => out.push(c),
        }
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn istek_oku(akis: &mut TcpStream) -> io::Result<Istek> {
    akis.set_read_timeout(Some(Duration::from_secs(5)))?;
    let mut tampon = Vec::with_capacity(2048);
    let mut parca = [0u8; 2048];
    let baslik_sonu = loop {
        let n = akis.read(&mut parca)?;
        if n == 0 {
            return Err(io::ErrorKind::UnexpectedEof.into());
        }
        tampon.extend_from_slice(&parca[..n]);
        if let Some(i) = tampon.windows(4).position(|w| w == b"\r\n\r\n") {
            break i;
        }
        if tampon.len() > 64 * 1024 {
            return Err(io::ErrorKind::InvalidData.into());
        }
    };
    let baslik = String::from_utf8_lossy(&tampon[..baslik_sonu]).into_owned();
    let mut satirlar = baslik.split("\r\n");
    let ilk = satirlar.next().unwrap_or_default();
    let mut parcalar = ilk.split_whitespace();
    let yontem = parcalar.next().unwrap_or_default().to_owned();
    let hedef = parcalar.next().unwrap_or("/");
    let (yol, sorgu_metni) = hedef.split_once('?').unwrap_or((hedef, ""));
    let sorgu = sorgu_metni
        .split('&')
        .filter_map(|kv| kv.split_once('='))
        .map(|(k, v)| (yuzde_coz(k), yuzde_coz(v)))
        .collect();
    let basliklar: HashMap<String, String> = satirlar
        .filter_map(|s| s.split_once(':'))
        .map(|(k, v)| (k.trim().to_ascii_lowercase(), v.trim().to_owned()))
        .collect();
    let uzunluk: usize = basliklar.get("content-length").and_then(|v| v.parse().ok()).unwrap_or(0).min(65536);
    let mut govde = tampon[baslik_sonu + 4..].to_vec();
    while govde.len() < uzunluk {
        let n = akis.read(&mut parca)?;
        if n == 0 {
            break;
        }
        govde.extend_from_slice(&parca[..n]);
    }
    govde.truncate(uzunluk);
    Ok(Istek {
        yontem,
        yol: yuzde_coz(yol),
        sorgu,
        basliklar,
        govde: String::from_utf8_lossy(&govde).into_owned(),
    })
}

fn yanit(akis: &mut TcpStream, kod: u16, tur: &str, govde: &[u8], onbellek: &str) {
    let durum = match kod {
        200 => "OK",
        400 => "Bad Request",
        403 => "Forbidden",
        404 => "Not Found",
        409 => "Conflict",
        _ => "Internal Server Error",
    };
    let baslik = format!(
        "HTTP/1.1 {kod} {durum}\r\nContent-Type: {tur}\r\nContent-Length: {}\r\nCache-Control: {onbellek}\r\nX-Content-Type-Options: nosniff\r\nConnection: close\r\n\r\n",
        govde.len()
    );
    let _ = akis.write_all(baslik.as_bytes());
    let _ = akis.write_all(govde);
}

fn json_yanit(akis: &mut TcpStream, kod: u16, govde: &str) {
    yanit(akis, kod, "application/json; charset=utf-8", govde.as_bytes(), "no-store");
}

fn hata_yanit(akis: &mut TcpStream, kod: u16, mesaj: &str) {
    json_yanit(akis, kod, &format!("{{\"hata\":{}}}", js(mesaj)));
}

fn icerik_turu(yol: &Path) -> Option<&'static str> {
    Some(match yol.extension()?.to_str()? {
        "html" => "text/html; charset=utf-8",
        "js" => "text/javascript; charset=utf-8",
        "css" => "text/css; charset=utf-8",
        "svg" => "image/svg+xml",
        "png" => "image/png",
        "jpg" | "jpeg" => "image/jpeg",
        "woff2" => "font/woff2",
        "obj" => "text/plain; charset=utf-8",
        _ => return None,
    })
}

fn baglanti_isle(app: Arc<Uygulama>, mut akis: TcpStream) {
    let Ok(istek) = istek_oku(&mut akis) else { return };
    // Tarayıcıdan erişim yok: anahtar yalnız uygulama penceresine verilir.
    let cerez_var = istek
        .basliklar
        .get("cookie")
        .is_some_and(|c| c.split(';').any(|p| p.trim().strip_prefix("ogaca=") == Some(app.anahtar.as_str())));
    if !cerez_var {
        if istek.sorgu.get("k").is_some_and(|k| k == &app.anahtar) {
            let b = format!(
                "HTTP/1.1 302 Found\r\nLocation: /\r\nSet-Cookie: ogaca={}; Path=/; HttpOnly; SameSite=Strict\r\nContent-Length: 0\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
                app.anahtar
            );
            let _ = akis.write_all(b.as_bytes());
        } else {
            yanit(&mut akis, 403, "text/plain; charset=utf-8", "OGACA: yalnızca uygulama penceresinden açılır.".as_bytes(), "no-store");
        }
        return;
    }
    match istek.yontem.as_str() {
        "GET" => get_isle(&app, &istek, &mut akis),
        "POST" => {
            // Başka bir siteden gelen istekleri reddet (CSRF)
            if let Some(koken) = istek.basliklar.get("origin") {
                let host = istek.basliklar.get("host").map(String::as_str).unwrap_or("");
                let koken_host = koken.split("://").nth(1).unwrap_or("");
                if koken_host != host {
                    return hata_yanit(&mut akis, 403, "farklı köken");
                }
            }
            post_isle(&app, &istek, &mut akis);
        }
        _ => hata_yanit(&mut akis, 400, "desteklenmeyen yöntem"),
    }
}

fn get_isle(app: &Arc<Uygulama>, istek: &Istek, akis: &mut TcpStream) {
    match istek.yol.as_str() {
        "/api/durum" => json_yanit(akis, 200, &durum_json(app)),
        "/api/mod" => json_yanit(akis, 200, &format!(
            "{{\"mod\":{},\"sim_mumkun\":{},\"ros_var\":{},\"devret\":{}}}",
            js_secenek(app.mod_adi()),
            sim_mumkun(&app.kok),
            app.ros_var,
            devret_acik()
        )),
        "/api/haritalar" => {
            let ogeler: Vec<String> = HARITALAR
                .iter()
                .map(|(a, ad)| format!("{{\"anahtar\":{},\"ad\":{}}}", js(a), js(ad)))
                .collect();
            json_yanit(akis, 200, &format!("{{\"haritalar\":[{}]}}", ogeler.join(",")));
        }
        "/api/parkur" => {
            let anahtar = istek.sorgu.get("harita").map(String::as_str).unwrap_or("gebze");
            json_yanit(akis, 200, &harita_json(app, anahtar));
        }
        "/api/parkur-geo" => {
            let anahtar = istek.sorgu.get("harita").map(String::as_str).unwrap_or("gebze");
            let sayi = |k: &str| istek.sorgu.get(k).and_then(|v| v.parse::<f64>().ok()).filter(|v| v.is_finite());
            let merkez = sayi("lat").zip(sayi("lon"));
            yanit(akis, 200, "application/octet-stream", &parkur_geo(app, anahtar, merkez), "no-store");
        }
        "/api/model/arac" => ikili_yanit(akis, model_ikili(&app.web.join("model/arac.obj"), sahne_veri::arac_modeli_ikili)),
        "/api/model/bariyer" => match istek.sorgu.get("renk").map(String::as_str) {
            Some(renk @ ("kirmizi" | "beyaz")) => ikili_yanit(
                akis,
                model_ikili(&app.web.join(format!("model/bariyer/bariyer_{renk}.obj")), sahne_veri::bariyer_modeli_ikili),
            ),
            _ => hata_yanit(akis, 400, "renk kirmizi ya da beyaz olmali"),
        },
        "/api/lidar" => {
            let t = app.tele.lock().unwrap_or_else(|e| e.into_inner());
            match &t.lidar {
                Some(veri) => {
                    let veri = Arc::clone(veri);
                    drop(t);
                    yanit(akis, 200, "application/octet-stream", &veri, "no-store");
                }
                None => {
                    drop(t);
                    yanit(akis, 200, "application/octet-stream", &sahne_veri::lidar_ikili("", 0).unwrap_or_default(), "no-store");
                }
            }
        }
        "/api/servisler" => json_yanit(akis, 200, &servisler_json()),
        "/api/rota/kayit" => {
            let (aktif, nokta, mesafe) = kayit_ozeti(app);
            json_yanit(akis, 200, &format!("{{\"aktif\":{aktif},\"nokta\":{nokta},\"mesafe\":{mesafe:.1}}}"));
        }
        "/api/yol-agi" => match app.yol_agi.bekle(&app.kok, 20) {
            Ok(ag) => json_yanit(akis, 200, &ag.cizgiler_json()),
            Err(e) => hata_yanit(akis, 500, &e),
        },
        "/api/davranislar" => json_yanit(
            akis,
            200,
            &rota::davranislar_json(&rota::davranislari_oku(&app.kok), &rota::viraj_davranislarini_oku(&app.kok)),
        ),
        "/api/ayarlar" => json_yanit(akis, 200, &ayarlar::oku_json(&app.kok)),
        "/api/servo" => {
            app.mqtt.baslat();
            let d = app.mqtt.durum.lock().unwrap_or_else(|e| e.into_inner());
            let servolar: Vec<String> = (0..6)
                .map(|i| {
                    format!(
                        "{{\"no\":{},\"pin\":{},\"baslangic\":{}}}",
                        i + 1,
                        mqtt::SERVO_PINLERI[i],
                        mqtt::SERVO_BASLANGIC[i]
                    )
                })
                .collect();
            json_yanit(akis, 200, &format!(
                "{{\"bagli\":{},\"durum\":{},\"son_yanit\":{},\"broker\":{},\"min\":{},\"max\":{},\"servolar\":[{}]}}",
                d.bagli,
                js(&d.durum),
                js_secenek(d.son_yanit.as_deref()),
                js(mqtt::BROKER),
                mqtt::SERVO_MIN,
                mqtt::SERVO_MAX,
                servolar.join(",")
            ));
        }
        "/api/log" => {
            let anahtar = istek.sorgu.get("anahtar").cloned().unwrap_or_default();
            let son: usize = istek.sorgu.get("son").and_then(|s| s.parse().ok()).unwrap_or(300).clamp(1, 2000);
            let (satirlar, uretim) = if anahtar == OLAY_ANAHTARI {
                app.gunluk.cikti(son)
            } else {
                let metin = app.servisler.lock().ok().and_then(|y| y.logs(&anahtar, son)).unwrap_or_default();
                let satirlar: Vec<String> = metin.lines().map(str::to_owned).collect();
                let uretim = (metin.len() as u64).wrapping_mul(31).wrapping_add(satirlar.len() as u64);
                (satirlar, uretim)
            };
            let liste: Vec<String> = satirlar.iter().map(|s| js(s)).collect();
            json_yanit(akis, 200, &format!(
                "{{\"anahtar\":{},\"satirlar\":[{}],\"uretim\":{uretim}}}", js(&anahtar), liste.join(",")
            ));
        }
        yol if yol.starts_with("/api/kamera/") => {
            let ad = &yol["/api/kamera/".len()..];
            let dosya = match ad {
                "engel" => "navigation/logs/engel_zed_goruntu.jpg",
                "serit" => "navigation/logs/serit_zed_goruntu.jpg",
                "tabela" => "navigation/logs/tabela_zed_goruntu.jpg",
                _ => return hata_yanit(akis, 404, "bilinmeyen kamera"),
            };
            let yol = app.yol(dosya);
            match (taze(&yol, KAMERA_BAYAT_S), fs::read(&yol)) {
                (true, Ok(veri)) => yanit(akis, 200, "image/jpeg", &veri, "no-store"),
                _ => hata_yanit(akis, 404, "görüntü yok"),
            }
        }
        yol => statik_dosya(app, yol, akis),
    }
}

fn statik_dosya(app: &Uygulama, yol: &str, akis: &mut TcpStream) {
    let goreli = if yol == "/" { "index.html" } else { yol.trim_start_matches('/') };
    let goreli = Path::new(goreli);
    // Yalnızca web/ altı; "..", kök ve sürücü bileşenleri reddedilir
    if goreli.components().any(|c| !matches!(c, Component::Normal(_))) {
        return hata_yanit(akis, 403, "geçersiz yol");
    }
    let tam = app.web.join(goreli);
    let Some(tur) = icerik_turu(&tam) else { return hata_yanit(akis, 404, "bulunamadı") };
    match fs::read(&tam) {
        Ok(veri) => {
            let onbellek = if goreli.starts_with("vendor") { "max-age=86400" } else { "no-cache" };
            yanit(akis, 200, tur, &veri, onbellek);
        }
        Err(_) => hata_yanit(akis, 404, "bulunamadı"),
    }
}

fn post_isle(app: &Arc<Uygulama>, istek: &Istek, akis: &mut TcpStream) {
    let parcalar: Vec<&str> = istek.yol.trim_matches('/').split('/').collect();
    match parcalar.as_slice() {
        ["api", "mod"] => {
            let govde = match json::coz(&istek.govde) {
                Ok(j) => j,
                Err(e) => return hata_yanit(akis, 400, &e),
            };
            let secim = match govde.al("mod").and_then(json::Json::metin) {
                Some("normal") => "normal",
                Some("sim") => "sim",
                _ => return hata_yanit(akis, 400, "mod 'normal' ya da 'sim' olmalı"),
            };
            match mod_sec(app, secim) {
                Ok(()) => json_yanit(akis, 200, &format!("{{\"mod\":{}}}", js(secim))),
                Err(e) => hata_yanit(akis, 409, &e),
            }
        }
        ["api", "hepsini-durdur"] => {
            app.hepsini_durdur();
            json_yanit(akis, 200, "{\"tamam\":true}");
        }
        ["api", "sirayla-baslat"] => {
            if !app.ros_var && !app.sim_mi() {
                return hata_yanit(akis, 500, "Bu bilgisayarda ROS 2 Jazzy yok (/opt/ros/jazzy).");
            }
            let tamam = sirali_baslat(Arc::clone(app));
            json_yanit(akis, 200, &format!("{{\"tamam\":{tamam}}}"));
        }
        ["api", "rota", "planla"] => {
            let govde = match json::coz(&istek.govde) {
                Ok(j) => j,
                Err(e) => return hata_yanit(akis, 400, &e),
            };
            let Some(noktalar) = govde.al("noktalar").and_then(json::Json::noktalar) else {
                return hata_yanit(akis, 400, "noktalar eksik");
            };
            let ag = match app.yol_agi.bekle(&app.kok, 20) {
                Ok(a) => a,
                Err(e) => return hata_yanit(akis, 500, &e),
            };
            match ag.planla(&noktalar) {
                Ok((yol, yapisik)) => {
                    let uzunluk: f64 = yol.windows(2).map(|w| rota::mesafe(w[0], w[1])).sum();
                    json_yanit(akis, 200, &format!(
                        "{{\"rota\":{},\"noktalar\":{},\"uzunluk\":{uzunluk:.1}}}",
                        js_noktalar(&yol),
                        js_noktalar(&yapisik)
                    ));
                }
                Err((e, hatali)) => {
                    let hatali = hatali.map_or("null".to_string(), |i| i.to_string());
                    json_yanit(akis, 409, &format!("{{\"hata\":{},\"hatali\":{hatali}}}", js(&e)));
                }
            }
        }
        ["api", "rota", "kayit", "baslat"] => {
            if app.telemetri_satiri().is_none() {
                return hata_yanit(akis, 409, "Telemetri yok: önce MAVROS'u başlatın.");
            }
            *app.kayit.lock().unwrap_or_else(|e| e.into_inner()) = Some(Vec::new());
            app.gunluk.yaz("Rota kaydı başladı: aracı elle sürün.");
            json_yanit(akis, 200, "{\"tamam\":true}");
        }
        ["api", "rota", "kayit", "iptal"] => {
            *app.kayit.lock().unwrap_or_else(|e| e.into_inner()) = None;
            app.gunluk.yaz("Rota kaydı iptal edildi.");
            json_yanit(akis, 200, "{\"tamam\":true}");
        }
        ["api", "rota", "kayit", "durdur"] => {
            let (_, _, mesafe) = kayit_ozeti(app);
            let noktalar = app.kayit.lock().unwrap_or_else(|e| e.into_inner()).take().unwrap_or_default();
            if noktalar.len() < 2 {
                return hata_yanit(akis, 409, "Kayıt çok kısa: araç yeterince hareket etmedi (en az 2 nokta, 0,5 m aralıkla).");
            }
            let hedef = app.hedef_rota();
            if hedef.metadata().is_ok_and(|m| m.len() > 40) {
                let zaman = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
                let _ = fs::copy(&hedef, app.yol(&format!("navigation/rotalar/gps_log_onceki_{zaman}.csv")));
            }
            let zaman = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
            let _ = rota::hedef_rota_kaydet(&app.yol(&format!("navigation/rotalar/kayit_{zaman}.csv")), &noktalar);
            match rota::hedef_rota_kaydet(&hedef, &noktalar) {
                Ok(()) => {
                    app.gunluk.yaz(format!("Rota kaydı bitti: {} nokta, {mesafe:.0} m → navigation/gps_log.csv", noktalar.len()));
                    json_yanit(akis, 200, &format!("{{\"tamam\":true,\"nokta\":{},\"mesafe\":{mesafe:.1}}}", noktalar.len()));
                }
                Err(e) => hata_yanit(akis, 500, &e),
            }
        }
        ["api", "rota", "kaydet"] => {
            let govde = match json::coz(&istek.govde) {
                Ok(j) => j,
                Err(e) => return hata_yanit(akis, 400, &e),
            };
            let Some(yol) = govde.al("rota").and_then(json::Json::noktalar) else {
                return hata_yanit(akis, 400, "rota eksik");
            };
            match rota::hedef_rota_kaydet(&app.hedef_rota(), &yol) {
                Ok(()) => {
                    app.gunluk.yaz(format!("Rota kaydedildi: {} nokta → navigation/gps_log.csv", yol.len()));
                    json_yanit(akis, 200, "{\"tamam\":true}");
                }
                Err(e) => hata_yanit(akis, 500, &e),
            }
        }
        ["api", "davranislar"] => {
            let govde = match json::coz(&istek.govde) {
                Ok(j) => j,
                Err(e) => return hata_yanit(akis, 400, &e),
            };
            match rota::davranislari_kaydet(&app.kok, &govde) {
                Ok(n) => {
                    app.gunluk.yaz(format!("Rota davranışları kaydedildi ({n} nokta)."));
                    json_yanit(akis, 200, "{\"tamam\":true}");
                }
                Err(e) => hata_yanit(akis, 400, &e),
            }
        }
        ["api", "davranislar", "viraj-sil"] => {
            let govde = match json::coz(&istek.govde) {
                Ok(j) => j,
                Err(e) => return hata_yanit(akis, 400, &e),
            };
            let (Some(lat), Some(lon), Some(tur)) = (
                govde.al("lat").and_then(json::Json::sayi),
                govde.al("lon").and_then(json::Json::sayi),
                govde.al("tur").and_then(json::Json::metin),
            ) else {
                return hata_yanit(akis, 400, "lat, lon ve tur gerekli");
            };
            match rota::viraj_davranisi_sil(&app.kok, lat, lon, tur, mtime_s(&app.hedef_rota()).unwrap_or(0.0)) {
                Ok(true) => {
                    app.gunluk.yaz("Otomatik viraj davranışı silindi (bu rota için yeniden üretilmez).");
                    json_yanit(akis, 200, "{\"tamam\":true}");
                }
                Ok(false) => hata_yanit(akis, 404, "böyle bir viraj davranışı yok"),
                Err(e) => hata_yanit(akis, 500, &e),
            }
        }
        ["api", "davranislar", "temizle"] => {
            if app.calisiyor_mu("gps") {
                return hata_yanit(akis, 409, "GPS rota takibi çalışırken hedef rota silinemez. Önce GPS servisini durdurun.");
            }
            match rota::hepsini_temizle(&app.kok) {
                Ok(()) => {
                    app.gunluk.yaz("Tüm davranış noktaları ve hedef rota temizlendi.");
                    json_yanit(akis, 200, "{\"tamam\":true}");
                }
                Err(e) => hata_yanit(akis, 500, &e),
            }
        }
        ["api", "ayarlar"] | ["api", "ayarlar", "hesap"] => {
            let govde = match json::coz(&istek.govde) {
                Ok(j) => j,
                Err(e) => return hata_yanit(akis, 400, &e),
            };
            if parcalar.len() == 3 {
                // Kaydetmeden önizleme: girilen değerlerle gereken mesafeler
                return match ayarlar::hesap_onizle(&app.kok, &govde) {
                    Ok(h) => json_yanit(akis, 200, &format!("{{\"hesap\":{h}}}")),
                    Err(e) => hata_yanit(akis, 400, &e),
                };
            }
            match ayarlar::kaydet(&app.kok, &govde) {
                Ok(j) => {
                    app.gunluk.yaz("Ayarlar kaydedildi; Nav2, ZED ve güvenlik servisleri yeniden başlatılınca uygulanır.");
                    json_yanit(akis, 200, &j);
                }
                Err(e) => hata_yanit(akis, 400, &e),
            }
        }
        ["api", "servo"] => {
            let govde = match json::coz(&istek.govde) {
                Ok(j) => j,
                Err(e) => return hata_yanit(akis, 400, &e),
            };
            let no = govde.al("no").and_then(json::Json::sayi).unwrap_or(0.0) as u32;
            let deger = govde.al("deger").and_then(json::Json::sayi).unwrap_or(0.0) as u32;
            match app.mqtt.servo_gonder(no, deger) {
                Ok(komut) => {
                    app.gunluk.yaz(format!("Servo komutu gönderildi: {komut} µs"));
                    json_yanit(akis, 200, "{\"tamam\":true}");
                }
                Err(e) => hata_yanit(akis, 409, &e),
            }
        }
        ["api", "otonom", islem @ ("basla" | "dur")] => {
            let (dosya, mesaj) = if *islem == "basla" {
                ("otonom_basla", "Otonom sürüş başlatma komutu verildi.")
            } else {
                ("otonom_dur", "Otonom sürüş durdurma komutu verildi.")
            };
            match otonom_komut(app, dosya) {
                Ok(()) => {
                    app.gunluk.yaz(mesaj);
                    json_yanit(akis, 200, "{\"tamam\":true}");
                }
                Err(e) => hata_yanit(akis, 409, &e),
            }
        }
        ["api", "asistan"] => {
            let govde = match json::coz(&istek.govde) {
                Ok(j) => j,
                Err(e) => return hata_yanit(akis, 400, &e),
            };
            let metin = govde.al("metin").and_then(json::Json::metin).unwrap_or("").trim().to_owned();
            let onay = govde.al("onay").is_some_and(json::Json::dogru);
            json_yanit(akis, 200, &asistan_isle(app, &metin, onay));
        }
        ["api", "hedef"] => {
            let rakam = json_sayi(&istek.govde, "rakam").unwrap_or(0.0) as u32;
            if !(1..=PARK_SAYISI).contains(&rakam) {
                return hata_yanit(akis, 400, "geçersiz hedef");
            }
            park_hedefi_sec(app, &rakam.to_string());
            json_yanit(akis, 200, "{\"tamam\":true}");
        }
        ["api", "servis", id, islem] => {
            let Some(tanim) = service_definitions().iter().find(|d| d.id == *id) else {
                return hata_yanit(akis, 404, "bilinmeyen servis");
            };
            let sonuc = match *islem {
                "baslat" => {
                    if tanim.requires_confirmation && !json::coz(&istek.govde).is_ok_and(|j| j.al("onay").is_some_and(json::Json::dogru)) {
                        return json_yanit(akis, 409, &format!(
                            "{{\"hata\":\"onay gerekli\",\"uyari\":{}}}", js(GPS_UYARI)
                        ));
                    }
                    if app.sim_mi() { sim_servis_islem(app, id, true) } else { app.servis_baslat(id) }
                }
                "durdur" => if app.sim_mi() { sim_servis_islem(app, id, false) } else { app.servis_durdur(id) },
                _ => return hata_yanit(akis, 404, "bilinmeyen işlem"),
            };
            match sonuc {
                Ok(()) => json_yanit(akis, 200, "{\"tamam\":true}"),
                Err(e) => hata_yanit(akis, 500, &e),
            }
        }
        _ => hata_yanit(akis, 404, "bulunamadı"),
    }
}

// ---------------------------------------------------------------- JSON gövdeleri

fn durum_json(app: &Uygulama) -> String {
    let tele = app.telemetri_satiri();
    let (bagli, hata, lidar_surum) = {
        let t = app.tele.lock().unwrap_or_else(|e| e.into_inner());
        (tele.is_some(), t.hata.clone(), t.lidar_surum)
    };

    let sim = app.sim_mi();
    let viraj_json = {
        let v = app.viraj.lock().unwrap_or_else(|e| e.into_inner());
        let mesafe = v.mesafe.map_or("null".to_string(), |m| format!("{m:.1}"));
        format!(
            "{{\"durum\":\"{}\",\"mesafe\":{mesafe},\"zed_kapali\":{},\"lidar_kapali\":{},\"zed_varsayilan_kapali\":{}}}",
            v.durum,
            v.zed_kapali,
            v.lidar_kapali,
            !app.sim_mi() && env::var("OGACA_ENGEL_KAPALI").map_or(true, |x| x == "1")
        )
    };
    let mod_json = js_secenek(app.mod_adi());
    let sim_durum = app.sim_durum.lock().unwrap_or_else(|e| e.into_inner()).clone();
    let servisler = {
        let mut yonetici = app.servisler.lock().unwrap_or_else(|e| e.into_inner());
        yonetici.refresh();
        let baslangic = app.baslangic.lock().unwrap_or_else(|e| e.into_inner());
        yonetici
            .statuses()
            .into_iter()
            .map(|s| {
                // Simülasyonda servis durumu simülasyon süreçlerinden gelir (sensörler, kontrolcü, RSLidar, şerit/engel gözlemcileri)
                if sim {
                    if let Some(c) = sim_servis_calisiyor(app, s.definition.id) {
                        let durum = if c { "calisiyor" } else { "kapali" };
                        let hazir = s.definition.id != "nav2" || !c || app.nav2_sim_hazir.load(Ordering::SeqCst);
                        return format!("{}:{{\"durum\":\"{durum}\",\"sure\":0,\"kod\":null,\"hazir\":{hazir}}}", js(s.definition.id));
                    }
                }
                let (durum, sure) = match s.state {
                    ServiceState::Starting | ServiceState::Running | ServiceState::Stopping => (
                        "calisiyor",
                        baslangic.get(s.definition.id).map(|b| b.elapsed().as_secs()).unwrap_or(0),
                    ),
                    ServiceState::Failed => ("hata", 0),
                    // bash exec ile SIGINT/SIGTERM'de çıkış kodu yoktur; 130/143 normal kapanış
                    ServiceState::Stopped => match s.exit_code {
                        Some(k) if !matches!(k, 0 | 130 | 143) => ("hata", 0),
                        _ => ("kapali", 0),
                    },
                };
                let kod = s.exit_code.map(|k| k.to_string()).unwrap_or_else(|| "null".into());
                // Nav2 "çalışıyor" ama henüz hazır değilse arayüz bekleme göstergesi çıkarır
                let hazir = if s.definition.id == "nav2" && durum == "calisiyor" {
                    let metin = yonetici.logs("nav2", 600).unwrap_or_default();
                    let metin = metin.rfind("===== Rust UI launch").map_or(metin.as_str(), |i| &metin[i..]);
                    metin.contains("Managed nodes are active") || metin.contains("NAV2 READY")
                } else {
                    true
                };
                format!("{}:{{\"durum\":\"{durum}\",\"sure\":{sure},\"kod\":{kod},\"hazir\":{hazir}}}", js(s.definition.id))
            })
            .collect::<Vec<_>>()
            .join(",")
    };

    let tabela = {
        let yol = app.yol("navigation/logs/tabela_durum.txt");
        if taze(&yol, TABELA_BAYAT_S) {
            fs::read_to_string(&yol).ok().map(|s| s.trim().to_owned()).filter(|s| !s.is_empty())
        } else {
            None
        }
    };
    let tabela_json = match &tabela {
        Some(metin) => {
            let (tur, asama, mesafe) = tabela_coz(metin);
            let yas = dosya_yasi_s(&app.yol("navigation/logs/tabela_durum.txt")).unwrap_or(0.0);
            format!(
                "{{\"metin\":{},\"tur\":{},\"asama\":{},\"mesafe\":{},\"yas\":{yas:.1}}}",
                js(metin),
                js_secenek(tur),
                js_secenek(asama.as_deref()),
                mesafe.map(|m| format!("{m:.2}")).unwrap_or_else(|| "null".into())
            )
        }
        None => "null".into(),
    };
    let tabela_gecmisi = {
        let g = app.tabela_gecmisi.lock().unwrap_or_else(|e| e.into_inner());
        let ogeler: Vec<String> = g
            .iter()
            .rev()
            .take(6)
            .map(|(t, m)| {
                let (tur, _, _) = tabela_coz(m);
                format!("{{\"zaman\":{t:.0},\"metin\":{},\"tur\":{}}}", js(m), js_secenek(tur))
            })
            .collect();
        format!("[{}]", ogeler.join(","))
    };
    let canli_rota = app.canli_rota.lock().unwrap_or_else(|e| e.into_inner()).clone().unwrap_or_else(|| "null".into());

    let kameralar = ["engel", "serit", "tabela"]
        .iter()
        .map(|ad| format!("\"{ad}\":{}", taze(&app.yol(&format!("navigation/logs/{ad}_zed_goruntu.jpg")), KAMERA_BAYAT_S)))
        .collect::<Vec<_>>()
        .join(",");

    // ZED durma çizgisi: gözlemci çalışıyor mu, son karede 1.5 m içinde engel var mı (bayatsa null)
    let zed_engel = {
        let yol = app.yol("navigation/logs/engel_zed_durum.txt");
        let engel = if taze(&yol, ZED_DURUM_BAYAT_S) {
            fs::read_to_string(&yol).ok().and_then(|m| match m.trim() {
                "1" => Some("true"),
                "0" => Some("false"),
                _ => None,
            })
        } else {
            None
        };
        let calisiyor = if sim { app.engel_gozlemci_sayac.load(Ordering::SeqCst) > 0 } else { app.calisiyor_mu("engel_zed") };
        let esik = ayarlar::ortam_degeri(&app.kok, "OGACA_ZED_DURMA_M").unwrap_or(ZED_DURMA_ESIGI_M);
        format!("{{\"calisiyor\":{calisiyor},\"engel\":{},\"esik_m\":{esik}}}", engel.unwrap_or("null"))
    };
    let rota_mtime = mtime_s(&app.hedef_rota()).map(|m| format!("{m:.3}")).unwrap_or_else(|| "null".into());
    let sirali = app.sirali.lock().unwrap_or_else(|e| e.into_inner()).clone();
    let zaman = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0);

    format!(
        "{{\"demo\":false,\"lidar_surum\":{lidar_surum},\"viraj\":{viraj_json},\"mod\":{mod_json},\"sim_durum\":{},\"ros_yok\":{},\"zaman\":{zaman:.3},\"telemetri\":{},\"kopru\":{{\"bagli\":{bagli},\"hata\":{}}},\"servisler\":{{{servisler}}},\"sirali\":{},\"tabela\":{tabela_json},\"tabela_gecmisi\":{tabela_gecmisi},\"canli_rota\":{canli_rota},\"llm\":{},\"rota_mtime\":{rota_mtime},\"kameralar\":{{{kameralar}}},\"zed_engel\":{zed_engel}}}",
        js(&sim_durum),
        !app.ros_var && !sim,
        tele.as_deref().unwrap_or("{}"),
        js_secenek(hata.as_deref()),
        js_secenek(sirali.as_deref()),
        js_secenek(son_llm_karari(app).as_deref()),
    )
}

fn son_llm_karari(app: &Uygulama) -> Option<String> {
    let yol = app.yol("gemma4:12b/karar_loglari.jsonl");
    if !taze(&yol, LLM_BAYAT_S) {
        return None;
    }
    let mut dosya = fs::File::open(&yol).ok()?;
    let boyut = dosya.metadata().ok()?.len();
    dosya.seek(SeekFrom::Start(boyut.saturating_sub(4096))).ok()?;
    let mut kuyruk = Vec::new();
    dosya.read_to_end(&mut kuyruk).ok()?;
    let kuyruk = String::from_utf8_lossy(&kuyruk);
    kuyruk.lines().rev().filter(|s| !s.trim().is_empty()).find_map(|s| json_metin(s, "karar"))
}

fn servisler_json() -> String {
    let gruplar: Vec<String> = GRUPLAR
        .iter()
        .map(|(anahtar, ad, idler)| {
            let adimlar: Vec<String> = idler
                .iter()
                .filter_map(|id| service_definitions().iter().find(|d| d.id == *id))
                .map(|d| {
                    format!(
                        "{{\"anahtar\":{},\"ad\":{},\"aciklama\":{},\"not\":{},\"uyari\":{},\"komut\":{},\"dil\":{}}}",
                        js(d.id),
                        js(d.name),
                        js(d.description),
                        js(servis_notu(d.id)),
                        if d.requires_confirmation { js(GPS_UYARI) } else { "null".into() },
                        js(d.command),
                        js(d.language),
                    )
                })
                .collect();
            format!("{{\"anahtar\":{},\"ad\":{},\"adimlar\":[{}]}}", js(anahtar), js(ad), adimlar.join(","))
        })
        .collect();
    format!("{{\"park_sayisi\":{PARK_SAYISI},\"gruplar\":[{}]}}", gruplar.join(","))
}

/// Pist sınırındaki dubaların konumları (dunya_uret üretir): [[lat, lon, yön°, renk 0=kırmızı 1=beyaz], ...]
/// Gebze parkurundaki dubalar: (lat, lon, yön°, renk 0=kırmızı 1=beyaz).
fn bariyerler(app: &Uygulama) -> Vec<(f64, f64, f64, u8)> {
    let metin = fs::read_to_string(app.yol("navigation/gebze_bariyerler.csv")).unwrap_or_default();
    metin
        .lines()
        .skip(1)
        .filter_map(|satir| {
            let a: Vec<&str> = satir.split(',').collect();
            let la: f64 = a.first()?.trim().parse().ok()?;
            let lo: f64 = a.get(1)?.trim().parse().ok()?;
            let yon: f64 = a.get(2)?.trim().parse().ok()?;
            let renk: u8 = a.get(3)?.trim().parse().ok()?;
            (la.is_finite() && lo.is_finite() && yon.is_finite() && renk <= 1).then_some((la, lo, yon, renk))
        })
        .collect()
}

/// Harita anahtarı → (anahtar, ad, kenar dosyası).
fn harita_dosyasi(app: &Uygulama, anahtar: &str) -> (&'static str, &'static str, Option<PathBuf>) {
    let (anahtar, ad) = HARITALAR.iter().copied().find(|(a, _)| *a == anahtar).unwrap_or(HARITALAR[0]);
    let dosya = match anahtar {
        // KAYIT: hedef rota, arka planda Gebze parkuru
        "gebze" | "kayit" => app.gebze_parkuru(),
        "zonguldak" => Some(app.yol("navigation/rotalar/--rota--zongudak.csv")).filter(|p| p.is_file()),
        _ => Some(app.yol("navigation/rotalar/--rota--balkon.csv")).filter(|p| p.is_file()),
    };
    (anahtar, ad, dosya)
}

/// Harita bilgisi (JSON). Çizim geometrisi ayrıca ikili olarak `/api/parkur-geo`'dan gelir.
fn harita_json(app: &Uygulama, anahtar: &str) -> String {
    let (anahtar, ad, dosya) = harita_dosyasi(app, anahtar);
    let kenar_sayisi = dosya.as_deref().map(|p| latlon_oku(p).len()).unwrap_or(0);
    let goreli = dosya.as_ref().map(|p| p.strip_prefix(&app.kok).unwrap_or(p).to_string_lossy().into_owned());
    let hedef = latlon_oku(&app.hedef_rota());
    format!(
        "{{\"anahtar\":{},\"ad\":{},\"dosya\":{},\"kenar_sayisi\":{kenar_sayisi},\"hedef_rota\":{},\"virajlar\":{}}}",
        js(anahtar),
        js(ad),
        js_secenek(goreli.as_deref()),
        js_noktalar(&hedef),
        // Hedef rotadaki viraj bölgeleri (GPS noktalarından): [[lat, lon, açı°, başlangıç_m, bitiş_m], ...]
        rota::virajlar_json(&rota::virajlar(&hedef)),
    )
}

/// Parkurun hazır 3B geometrisi (ikili). `merkez`: hedef rota yeniden kurulurken mevcut izdüşüm merkezi.
fn parkur_geo(app: &Uygulama, anahtar: &str, merkez: Option<(f64, f64)>) -> Vec<u8> {
    let (anahtar, _, dosya) = harita_dosyasi(app, anahtar);
    let kenarlar = dosya.as_deref().map(latlon_oku).unwrap_or_default();
    let hedef = latlon_oku(&app.hedef_rota());
    // Duba sınırı yalnız Gebze parkurunda (Zonguldak/Balkon haritalarında yok)
    let dubalar = if matches!(anahtar, "gebze" | "kayit") { bariyerler(app) } else { Vec::new() };
    sahne_veri::parkur_ikili(&sahne_veri::ParkurGirdi { kenarlar: &kenarlar, hedef: &hedef, bariyerler: &dubalar, merkez })
}

/// Araç / duba modellerinin ikili hâli: OBJ bir kez ayrıştırılır, dosya değişmedikçe bellekten verilir.
type ModelOnbellek = Mutex<HashMap<PathBuf, (Option<SystemTime>, Arc<Vec<u8>>)>>;
fn model_ikili(yol: &Path, uret: fn(&str) -> Vec<u8>) -> Result<Arc<Vec<u8>>, String> {
    static ONBELLEK: OnceLock<ModelOnbellek> = OnceLock::new();
    let onbellek = ONBELLEK.get_or_init(Mutex::default);
    let mtime = fs::metadata(yol).and_then(|m| m.modified()).ok();
    if let Some((m, veri)) = onbellek.lock().unwrap_or_else(|e| e.into_inner()).get(yol) {
        if *m == mtime {
            return Ok(Arc::clone(veri));
        }
    }
    let metin = fs::read_to_string(yol).map_err(|e| format!("{}: {e}", yol.display()))?;
    let veri = Arc::new(uret(&metin));
    onbellek.lock().unwrap_or_else(|e| e.into_inner()).insert(yol.to_path_buf(), (mtime, Arc::clone(&veri)));
    Ok(veri)
}

fn ikili_yanit(akis: &mut TcpStream, sonuc: Result<Arc<Vec<u8>>, String>) {
    match sonuc {
        Ok(veri) => yanit(akis, 200, "application/octet-stream", &veri, "no-cache"),
        Err(e) => hata_yanit(akis, 404, &e),
    }
}

// ---------------------------------------------------------------- başlatma

struct Ayarlar {
    port: u16,
    pencere: bool,
    tam_ekran: bool,
    /// Açılışta sırayla başlatılacak servisler (ekransız sürüş için)
    baslat: Vec<String>,
    /// Servisler hazır olunca otonom sürüşü de başlat (yalnız bilerek verilir)
    otonom_basla: bool,
    /// Başlangıç modu (normal | sim); verilmezse pencerede sorulur
    mod_: Option<&'static str>,
}

fn ayarlari_oku() -> Result<Ayarlar, String> {
    let mut a = Ayarlar {
        port: VARSAYILAN_PORT,
        pencere: true,
        tam_ekran: false,
        baslat: Vec::new(),
        otonom_basla: false,
        mod_: None,
    };
    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--port" => a.port = args.next().and_then(|p| p.parse().ok()).ok_or("--port geçersiz")?,
            "--tam-ekran" => a.tam_ekran = true,
            // Ekransız (araçta, arayüz açmadan): pencere/tarayıcı açılmaz; sunucu
            // yine çalışır (yalnız bu makineden, anahtarsız ekran açılmaz).
            "--ekransiz" => a.pencere = false,
            "--baslat" => {
                let liste = args.next().ok_or("--baslat değeri eksik (ör. mavros,rslidar,nav2,gps)")?;
                for id in liste.split(',').map(str::trim).filter(|s| !s.is_empty()) {
                    if !service_definitions().iter().any(|d| d.id == id) {
                        return Err(format!("--baslat: bilinmeyen servis '{id}'"));
                    }
                    a.baslat.push(id.to_owned());
                }
            }
            "--otonom-basla" => a.otonom_basla = true,
            "--mod" => {
                a.mod_ = match args.next().as_deref() {
                    Some("normal") => Some("normal"),
                    Some("sim") => Some("sim"),
                    _ => return Err("--mod değeri normal ya da sim olmalı".into()),
                }
            }
            "-h" | "--help" => {
                println!(
                    "ogaca_ekran [--port 8765] [--tam-ekran] [--mod normal|sim]
                                 [--ekransiz] [--baslat mavros,rslidar,nav2,gps]

                     --ekransiz      pencere açmadan çalış (araçta arayüzsüz sürüş)
                     --baslat LISTE  açılışta bu servisleri sırayla başlat ve hazır olmalarını bekle
                                     (gps listedeyse onay verilmiş sayılır)
                     --otonom-basla  servisler hazır olunca GPS sürüşüne başla komutu ver
                                     (ARAÇ HAREKET EDER; yalnız güvenli alanda)"
                );
                std::process::exit(0);
            }
            diger => return Err(format!("bilinmeyen seçenek: {diger}")),
        }
    }
    Ok(a)
}

/// Proje kökü: OGACA_ROOT, yoksa ikilinin konumu (rust/target/release/..), yoksa çalışma dizini.
fn proje_koku() -> PathBuf {
    if let Some(k) = env::var_os("OGACA_ROOT") {
        return PathBuf::from(k);
    }
    if let Ok(exe) = env::current_exe() {
        if let Some(kok) = exe.ancestors().find(|p| p.join("operator_ui/web/index.html").is_file()) {
            return kok.to_path_buf();
        }
    }
    env::current_dir().unwrap_or_else(|_| PathBuf::from("."))
}

fn main() {
    let ayarlar = match ayarlari_oku() {
        Ok(a) => a,
        Err(e) => {
            eprintln!("{e}");
            std::process::exit(2);
        }
    };
    let kok = proje_koku();
    let web = kok.join("operator_ui/web");
    if !web.join("index.html").is_file() {
        eprintln!("Ekran dosyaları bulunamadı: {}", web.display());
        std::process::exit(1);
    }
    let ros_var = Path::new("/opt/ros/jazzy/setup.bash").is_file();

    let app = Arc::new(Uygulama {
        anahtar: rastgele_anahtar(),
        servisler: Mutex::new(ServiceManager::new(&kok)),
        kok,
        web,
        ros_var,
        mod_: Mutex::new(None),
        sim_durum: Mutex::default(),
        sim_surus_canli: AtomicBool::new(false),
        sim_yurutuldu: AtomicBool::new(false),
        engel_gozlemci_sayac: std::sync::atomic::AtomicI32::new(0),
        nav2_sim_sayac: std::sync::atomic::AtomicI32::new(0),
        nav2_sim_hazir: std::sync::atomic::AtomicBool::new(false),
        serit_gozlemci_sayac: std::sync::atomic::AtomicI32::new(0),
        viraj: Mutex::default(),
        baslangic: Mutex::default(),
        gunluk: Gunluk::default(),
        tele: Mutex::default(),
        sirali: Mutex::default(),
        sirali_calisiyor: AtomicBool::new(false),
        yan_surecler: Mutex::default(),
        kapaniyor: AtomicBool::new(false),
        elle_durdurulan: Mutex::default(),
        yol_agi: Arc::default(),
        canli_rota: Mutex::default(),
        kayit: Mutex::default(),
        tabela_gecmisi: Mutex::default(),
        mqtt: mqtt::Mqtt::new(),
    });
    // A* yol ağı arka planda hazırlanır (rota çizimi ve anlık rotalama için)
    let _ = app.yol_agi.al(&app.kok);
    // Araç modeli (6,7 MB OBJ) ekran açılmadan önce arka planda ikiliye çevrilir
    {
        let web = app.web.clone();
        thread::spawn(move || {
            let _ = model_ikili(&web.join("model/arac.obj"), sahne_veri::arac_modeli_ikili);
        });
    }
    {
        let app = Arc::clone(&app);
        thread::spawn(move || canli_rota_dongusu(app));
    }

    let dinleyici = match TcpListener::bind(("127.0.0.1", ayarlar.port)) {
        Ok(d) => d,
        Err(e) => {
            eprintln!("Port {} açılamadı ({e}). Ekran zaten açık olabilir.", ayarlar.port);
            std::process::exit(1);
        }
    };

    platform::kapatma_sinyallerini_yakala();

    // Mod: ekransız/otomatik başlatmada araç (normal); pencerede açılışta kullanıcıya sorulur
    if !ayarlar.baslat.is_empty() || env::var("OGACA_SENSOR_OTOBASLAT").is_ok_and(|v| v == "0") {
        SENSOR_OTOBASLAT.store(false, Ordering::SeqCst);
    }
    let on_mod = ayarlar.mod_.or(if !ayarlar.baslat.is_empty() || !ayarlar.pencere { Some("normal") } else { None });
    if let Some(m) = on_mod {
        if let Err(e) = mod_sec(&app, m) {
            eprintln!("Mod seçilemedi: {e}");
            std::process::exit(1);
        }
    }
    if !ayarlar.baslat.is_empty() {
        let app = Arc::clone(&app);
        let liste = ayarlar.baslat.clone();
        let otonom = ayarlar.otonom_basla;
        thread::spawn(move || {
            if otomatik_baslat(&app, &liste) && otonom && liste.iter().any(|s| s == "gps") {
                thread::sleep(Duration::from_secs(3));
                match otonom_komut(&app, "otonom_basla") {
                    Ok(()) => app.gunluk.yaz("Otonom sürüş başlatıldı (--otonom-basla)."),
                    Err(e) => app.gunluk.yaz(format!("Otonom sürüş başlatılamadı: {e}")),
                }
            }
        });
    }

    #[cfg(feature = "pencere")]
    let adres = format!("http://127.0.0.1:{}/", ayarlar.port);
    app.gunluk.yaz("OGACA araç ekranı açıldı (yalnız uygulama penceresi; tarayıcıdan açılmaz).");
    app.gunluk.yaz("Uygulama açıldı; sürüş otomatik başlatılmaz (Normal modda yalnız takılı sensörler açılır).");

    {
        let app = Arc::clone(&app);
        thread::spawn(move || {
            for akis in dinleyici.incoming().flatten() {
                let app = Arc::clone(&app);
                thread::spawn(move || baglanti_isle(app, akis));
            }
        });
    }

    // Servis süreçlerini düzenli yokla (durdurma kademesi SIGINT→TERM→KILL burada ilerler)
    {
        let app = Arc::clone(&app);
        thread::spawn(move || loop {
            if let Ok(mut y) = app.servisler.lock() {
                y.refresh();
            }
            thread::sleep(Duration::from_millis(250));
        });
    }

    // Masaüstü penceresi (WebKitGTK). Bu çağrı pencere kapanana kadar döner
    // ve kapanışta servisleri durdurup süreci bitirir.
    if ayarlar.pencere {
        #[cfg(feature = "pencere")]
        {
            let giris = format!("{adres}?k={}", app.anahtar);
            match pencere::calistir(&adres, &giris, ayarlar.tam_ekran, Arc::clone(&app)) {
                Ok(()) => unreachable!("pencere olay döngüsü dönmez"),
                Err(e) => {
                    eprintln!("Masaüstü penceresi açılamadı: {e}");
                    kapat(&app);
                    std::process::exit(1);
                }
            }
        }
        #[cfg(not(feature = "pencere"))]
        {
            eprintln!("Bu ikili pencere desteği olmadan derlendi (--features pencere, libwebkit2gtk-4.1-dev gerekir). Pencere olmadan --ekransiz kullanın.");
            kapat(&app);
            std::process::exit(1);
        }
    }

    // Ekransız mod: sinyal gelene kadar çalış
    let cikis_kodu = AtomicI32::new(0);
    while !platform::kapatma_istendi() {
        thread::sleep(Duration::from_millis(300));
    }

    kapat(&app);
    let kod = cikis_kodu.load(Ordering::SeqCst);
    std::process::exit(if kod != 0 { kod } else { CIKIS.load(Ordering::SeqCst) });
}

// ---------------------------------------------------------------- asistan

/// Komutu anlar; aracı hareket ettirecekse önce onay ister, sonra uygular.
fn asistan_isle(app: &Arc<Uygulama>, metin: &str, onay: bool) -> String {
    use asistan::Eylem;
    let Some(eylem) = asistan::anla(metin) else {
        return format!(
            "{{\"anlasildi\":false,\"yanit\":{}}}",
            js("Anlayamadım. Örnek: “dur”, “otonom sür”, “park 3”, “LiDAR'ı başlat”, “durum”.")
        );
    };
    if eylem.onay_gerekli() && !onay {
        return format!(
            "{{\"anlasildi\":true,\"onay_gerekli\":true,\"kod\":{},\"yanit\":{}}}",
            js(&eylem.kod()),
            js(&eylem.aciklama())
        );
    }
    app.gunluk.yaz(format!("Asistan: “{metin}” → {}", eylem.kod()));
    let sonuc: Result<String, String> = match &eylem {
        Eylem::HepsiniDurdur => {
            app.hepsini_durdur();
            Ok("Tüm servislere durdurma sinyali gönderildi.".into())
        }
        Eylem::OtonomDur => otonom_komut(app, "otonom_dur").map(|_| "Sürüş bitiriliyor; araç duruyor.".into()),
        Eylem::OtonomBasla => otonom_komut(app, "otonom_basla").map(|_| "Otonom sürüş başladı.".into()),
        Eylem::ParkHedefi(n) => {
            if (1..=PARK_SAYISI).contains(n) {
                park_hedefi_sec(app, &n.to_string());
                Ok(format!("Park {n} istendi; sonuç Günlük › Araç olayları’nda."))
            } else {
                Err(format!("Park numarası 1–{PARK_SAYISI} olmalı."))
            }
        }
        Eylem::ServisBaslat(id) => app.servis_baslat(id).map(|_| format!("“{}” başlatıldı.", asistan::servis_adi(id))),
        Eylem::ServisDurdur(id) => app.servis_durdur(id).map(|_| format!("“{}” durduruluyor.", asistan::servis_adi(id))),
        Eylem::Durum => Ok(durum_ozeti(app)),
    };
    match sonuc {
        Ok(y) => format!("{{\"anlasildi\":true,\"tamam\":true,\"kod\":{},\"yanit\":{}}}", js(&eylem.kod()), js(&y)),
        Err(e) => format!("{{\"anlasildi\":true,\"tamam\":false,\"kod\":{},\"yanit\":{}}}", js(&eylem.kod()), js(&e)),
    }
}

fn durum_ozeti(app: &Uygulama) -> String {
    let mut parcalar = Vec::new();
    match app.telemetri_satiri() {
        Some(t) => {
            let hiz = json_sayi(&t, "hiz").unwrap_or(0.0) * 3.6;
            parcalar.push(format!("Hız {hiz:.0} km/h"));
            parcalar.push(if json_metin(&t, "lat").is_some() || json_sayi(&t, "lat").is_some() {
                "GPS konumu var".into()
            } else {
                "GPS konumu yok".to_string()
            });
        }
        None => parcalar.push(if app.ros_var { "Telemetri gelmiyor".into() } else { "ROS 2 yok".into() }),
    }
    let calisan: Vec<&str> = service_definitions()
        .iter()
        .filter(|d| app.calisiyor_mu(d.id))
        .map(|d| d.name)
        .collect();
    parcalar.push(if calisan.is_empty() { "çalışan servis yok".into() } else { format!("çalışan: {}", calisan.join(", ")) });
    format!("{}.", parcalar.join(" · "))
}

// ---------------------------------------------------------------- tabela ve anlık rota

/// Türkçe karakterleri sadeleştirip küçük harfe çevirir ("Kırmızı_ışık" → "kirmizi isik").
fn sadelestir(metin: &str) -> String {
    metin
        .chars()
        .map(|c| match c {
            'ı' | 'İ' | 'I' => 'i',
            'ş' | 'Ş' => 's',
            'ğ' | 'Ğ' => 'g',
            'ü' | 'Ü' => 'u',
            'ö' | 'Ö' => 'o',
            'ç' | 'Ç' => 'c',
            '_' => ' ',
            c => c.to_ascii_lowercase(),
        })
        .collect()
}

/// Tabela durum metninden (zed_tabela.py ya da zed_obstacle_observer yazar)
/// tür, aşama ve mesafe çıkarır. Örn. "Kirmizi isik - algilandi (3.20 m)".
fn tabela_coz(metin: &str) -> (Option<&'static str>, Option<String>, Option<f64>) {
    const TURLER: &[(&str, &str)] = &[
        ("ileri veya sag", "ileri_sag"),
        ("ileri v sag", "ileri_sag"),
        ("ileri veya sol", "ileri_sol"),
        ("ileri v sol", "ileri_sol"),
        ("ileriden saga", "ileriden_saga"),
        ("ileriden sola", "ileriden_sola"),
        ("saga donulmez", "saga_donulmez"),
        ("sola donulmez", "sola_donulmez"),
        ("saga mecburi", "sag_mecburi"),
        ("sag mecburi", "sag_mecburi"),
        ("sola mecburi", "sol_mecburi"),
        ("sol mecburi", "sol_mecburi"),
        ("ileri mecburi", "ileri_mecburi"),
        ("kirmizi", "isik_kirmizi"),
        ("yesil", "isik_yesil"),
        ("yaya", "yaya"),
        ("girilmez", "girilmez"),
        ("park yasak", "park_yasak"),
        ("durak", "durak"),
        ("calisma", "calisma"),
        ("kavsak", "kavsak"),
        ("tunel", "tunel"),
        ("engel", "engel"),
        ("dur", "dur"),
    ];
    let sade = sadelestir(metin);
    let (ad, asama) = match sade.split_once(" - ") {
        Some((a, b)) => (a.trim().to_owned(), Some(b.trim().to_owned())),
        None => (sade.trim().to_owned(), None),
    };
    let tur = TURLER.iter().find(|(k, _)| ad.contains(k)).map(|(_, t)| *t);
    // "(3.20 m)" ya da "3.20 m"
    let mesafe = sade
        .split(|c: char| c == '(' || c == ' ')
        .collect::<Vec<_>>()
        .windows(2)
        .find_map(|w| (w[1].trim_end_matches(')') == "m").then(|| w[0].parse::<f64>().ok()).flatten());
    let asama = asama.map(|a| a.split('(').next().unwrap_or("").trim().to_owned()).filter(|a| !a.is_empty());
    (tur, asama, mesafe)
}

/// Aracın hedef rotadaki konumundan (1) anlık viraj durumunu, (2) ZED engel algısının açık/kapalı durumunu bulur.
/// Engel durumu `navigation/main.py` ile aynı kuralla davranış noktalarından (elle eklenenler + virajlar) çıkarılır.
/// Otonom sürüşte durum "kapalı"ya geçince ZED gözlemci süreci (virajdan önce) kapatılır, "açık"a dönünce yeniden açılır.
fn viraj_kontrolu(app: &Arc<Uygulama>, hedef: &[(f64, f64)], virajlar: &[rota::Viraj]) {
    let otonom = app.telemetri_satiri().as_deref().is_some_and(|t| t.contains("\"durum\":\"ACTIVE\""));
    // Rotada mı? Rotadan 8 m'den fazla sapmışsa (yeniden rotalama) karar verilmez.
    let konum = app.canli_konum().and_then(|k| rota::rota_boyu(hedef, k)).filter(|(_, sapma)| *sapma < 8.0);
    let (durum, mesafe) = match (otonom, konum) {
        (true, Some((s, _))) => rota::viraj_durumu(virajlar, s, VIRAJ_ERKEN_KAPATMA_M, 0.0),
        _ => ("yok", None),
    };
    // Engel algısı: varsayılan, simülasyonda açık; araçta main.py gibi OGACA_ENGEL_KAPALI (varsayılan 1 = kapalı)
    let varsayilan_kapali = !app.sim_mi() && env::var("OGACA_ENGEL_KAPALI").map_or(true, |v| v == "1");
    // (şu an kapalı mı, ZED_ONCEDEN_ACMA_M ileride de kapalı mı olacak)
    let (kapali, kapali_ileride, lidar_kapali) = match (otonom, konum) {
        (true, Some((s, _))) => {
            let mut noktalar = rota::davranislari_oku(&app.kok).aksiyon;
            noktalar.extend(rota::viraj_davranislarini_oku(&app.kok).into_iter().map(|(a, b, t, _)| (a, b, t)));
            (
                rota::engel_kapali_mi(hedef, &noktalar, s, varsayilan_kapali),
                rota::engel_kapali_mi(hedef, &noktalar, s + ZED_ONCEDEN_ACMA_M, varsayilan_kapali),
                rota::lidar_kapali_mi(hedef, &noktalar, s),
            )
        }
        _ => (varsayilan_kapali, varsayilan_kapali, false),
    };
    let mut v = app.viraj.lock().unwrap_or_else(|e| e.into_inner());
    v.durum = durum;
    v.mesafe = mesafe;
    v.zed_kapali = kapali;
    v.lidar_kapali = lidar_kapali;
    let engelde = app.telemetri_satiri().as_deref().is_some_and(|t| t.contains("\"guvenlik_dur\":true"));
    if kapali && kapali_ileride && otonom && !v.zed_bizim_kapattik && !varsayilan_kapali && !engelde {
        // Açık olması beklenirken kapanıyor: gözlemci sürecini (virajdan önce) durdur
        drop(v);
        if zed_engel_kapat(app) {
            app.viraj.lock().unwrap_or_else(|e| e.into_inner()).zed_bizim_kapattik = true;
            app.gunluk.yaz(format!("ZED engel kamerası KAPATILDI (viraj{}).", mesafe.map_or(String::new(), |m| format!(", {m:.0} m")) ));
        }
        return;
    }
    // Açığa dönmesi gerekiyor (ya da sürüş bitti) ve biz kapattıysak: kısa bekleyip yeniden aç
    if (!kapali_ileride || !otonom) && v.zed_bizim_kapattik {
        let t0 = *v.zed_acma_bekleme.get_or_insert_with(Instant::now);
        if t0.elapsed() >= ZED_ACMA_BEKLEME {
            v.zed_bizim_kapattik = false;
            v.zed_acma_bekleme = None;
            drop(v);
            zed_engel_ac(app);
            app.gunluk.yaz("ZED engel kamerası AÇILIYOR (viraj bitti).");
        }
    } else {
        v.zed_acma_bekleme = None;
    }
}

/// Hedef rotaya göre anlık durum: sapma varsa A* ile yeniden bağlanma yolu
/// ve sıradaki manevra. Tabela değişimlerini de geçmişe yazar.
fn canli_rota_dongusu(app: Arc<Uygulama>) {
    let mut hedef: Vec<(f64, f64)> = Vec::new();
    let mut hedef_mtime: Option<f64> = None;
    let mut virajlar: Vec<rota::Viraj> = Vec::new();
    let mut son_tabela = String::new();
    while !app.kapaniyor.load(Ordering::SeqCst) {
        // Tabela geçmişi
        let tabela_yolu = app.yol("navigation/logs/tabela_durum.txt");
        if taze(&tabela_yolu, TABELA_BAYAT_S) {
            if let Ok(m) = fs::read_to_string(&tabela_yolu) {
                let m = m.trim().to_owned();
                if !m.is_empty() && m != son_tabela {
                    let t = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0);
                    let mut g = app.tabela_gecmisi.lock().unwrap_or_else(|e| e.into_inner());
                    if g.len() >= 20 {
                        g.pop_front();
                    }
                    g.push_back((t, m.clone()));
                    son_tabela = m;
                }
            }
        }

        // Hedef rota değiştiyse yeniden oku
        let mt = mtime_s(&app.hedef_rota());
        if mt != hedef_mtime {
            hedef = latlon_oku(&app.hedef_rota());
            hedef_mtime = mt;
            virajlar = rota::virajlar(&hedef);
            // Virajlar için engel kapat/aç davranışlarını otomatik üret (elle eklenenlerden ayrı dosyaya)
            let park_s = rota::park_girisi(&hedef);
            let aksiyon = rota::viraj_aksiyonlari(&hedef, &virajlar, VIRAJ_ERKEN_KAPATMA_M, VIRAJ_GEC_ACMA_M, park_s);
            if let Err(e) = rota::viraj_davranislarini_yaz(&app.kok, &aksiyon, mt.unwrap_or(0.0)) {
                app.gunluk.yaz(format!("Viraj davranışları yazılamadı: {e}"));
            }
            app.gunluk.yaz(format!(
                "Hedef rotada {} viraj bulundu{}; {} otomatik davranış üretildi.",
                virajlar.len(),
                park_s.map_or(String::new(), |p| format!(", park alanı girişi {p:.0}. metrede")),
                aksiyon.len()
            ));
        }
        let sonuc = app.canli_konum().map(|konum| {
            let ag = app.yol_agi.al(&app.kok).ok().flatten();
            rota::canli_rota(konum, &hedef, ag.as_deref()).json()
        });
        *app.canli_rota.lock().unwrap_or_else(|e| e.into_inner()) = sonuc;
        viraj_kontrolu(&app, &hedef, &virajlar);
        thread::sleep(Duration::from_millis(700));
    }
}

// ---------------------------------------------------------------- masaüstü penceresi

#[cfg(feature = "pencere")]
mod pencere {
    use super::{kapat, platform, Uygulama, CIKIS};
    use std::sync::atomic::Ordering;
    use std::sync::Arc;
    use std::time::{Duration, Instant};
    use tao::dpi::LogicalSize;
    use tao::event::{Event, WindowEvent};
    use tao::event_loop::{ControlFlow, EventLoopBuilder};
    #[cfg(target_os = "linux")]
    use tao::platform::unix::WindowExtUnix;
    use tao::window::{Fullscreen, WindowBuilder};
    use wry::WebViewBuilder;
    #[cfg(target_os = "linux")]
    use wry::WebViewBuilderExtUnix;

    /// Ekranı kendi penceresinde açar (adres çubuğu yok). Pencere kapanınca
    /// ya da SIGINT/SIGTERM gelince servisler durdurulur ve süreç biter.
    pub fn calistir(adres: &str, giris: &str, tam_ekran: bool, app: Arc<Uygulama>) -> Result<(), String> {
        // WSLg ve bazı sürücülerde DMA-BUF çizici boş pencere verir
        #[cfg(target_os = "linux")]
        if std::env::var_os("WEBKIT_DISABLE_DMABUF_RENDERER").is_none() {
            std::env::set_var("WEBKIT_DISABLE_DMABUF_RENDERER", "1");
        }
        let olay_dongusu = EventLoopBuilder::new().build();
        let mut pencere = WindowBuilder::new()
            .with_title("OGACA")
            .with_inner_size(LogicalSize::new(1440.0, 900.0))
            .with_min_inner_size(LogicalSize::new(800.0, 520.0));
        if tam_ekran {
            pencere = pencere.with_fullscreen(Some(Fullscreen::Borderless(None)));
        }
        let pencere = pencere.build(&olay_dongusu).map_err(|e| e.to_string())?;
        let kok = adres.to_owned();
        let kurucu = WebViewBuilder::new()
            .with_url(giris)
            .with_devtools(false)
            // Ekrandan başka siteye gidilmesin
            .with_navigation_handler(move |url| url.starts_with(&kok));
        // Linux: WebKitGTK (GTK kutusuna); Windows: WebView2 (Windows 10/11'de hazır gelir)
        #[cfg(target_os = "linux")]
        let _gorunum = kurucu
            .build_gtk(pencere.default_vbox().ok_or("GTK kutusu yok")?)
            .map_err(|e| e.to_string())?;
        #[cfg(not(target_os = "linux"))]
        let _gorunum = kurucu.build(&pencere).map_err(|e| e.to_string())?;

        olay_dongusu.run(move |olay, _, akis| {
            *akis = ControlFlow::WaitUntil(Instant::now() + Duration::from_millis(300));
            let kapat_istendi = platform::kapatma_istendi()
                || matches!(olay, Event::WindowEvent { event: WindowEvent::CloseRequested, .. });
            if kapat_istendi {
                kapat(&app);
                std::process::exit(CIKIS.load(Ordering::SeqCst));
            }
        });
    }
}

/// İşletim sisteminin güvenli kaynağından 128 bitlik anahtar (onaltılık). Test için OGACA_EKRAN_ANAHTAR
/// (en az 16 karakter) verilirse o kullanılır; normal çalışmada ayarlanmaz.
fn rastgele_anahtar() -> String {
    if let Ok(a) = env::var("OGACA_EKRAN_ANAHTAR") {
        if a.len() >= 16 && a.bytes().all(|c| c.is_ascii_alphanumeric()) {
            return a;
        }
    }
    let mut b = [0u8; 16];
    let ok = platform::rastgele_doldur(&mut b);
    if !ok {
        // Okunamazsa tahmin edilmesi zor bir yedek: zaman + süreç no
        let t = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_nanos()).unwrap_or(0);
        b.copy_from_slice(&(t ^ ((std::process::id() as u128) << 64)).to_le_bytes());
    }
    b.iter().map(|x| format!("{x:02x}")).collect()
}

fn kapat(app: &Uygulama) {
    app.kapaniyor.store(true, Ordering::SeqCst);
    app.gunluk.yaz("Ekran kapanıyor; çalışan tüm servisler durduruluyor.");
    if let Ok(mut y) = app.servisler.lock() {
        y.stop_all();
    }
    for pid in app.yan_surecler.lock().unwrap_or_else(|e| e.into_inner()).iter() {
        grup_sinyali(*pid, SIGINT);
    }
    // SIGINT → (2 sn) SIGTERM → (2 sn) SIGKILL kademesi refresh() içinde ilerler
    let son = Instant::now() + Duration::from_secs(7);
    while Instant::now() < son {
        let bitti = app.servisler.lock().map(|mut y| {
            y.refresh();
            y.all_stopped()
        });
        if bitti.unwrap_or(true) {
            break;
        }
        thread::sleep(Duration::from_millis(200));
    }
    for pid in app.yan_surecler.lock().unwrap_or_else(|e| e.into_inner()).iter() {
        grup_sinyali(*pid, SIGKILL);
    }
    if app.sim_mi() && app.sim_yurutuldu.load(Ordering::SeqCst) {
        // docker CLI öldürülse bile şerit gözlemcisi konteyneri arkada kalmasın
        eski_sim_surecleri_kapat(app, true);
        for ad in [SIM_SERIT_KONTEYNER, SIM_ENGEL_KONTEYNER, SIM_NAV2_KONTEYNER] {
            let _ = Command::new("docker")
                .args(["rm", "-f", ad])
                .stdin(Stdio::null())
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .status();
        }
    }
}

#[cfg(test)]
mod testler {
    use super::tabela_coz;

    #[test]
    fn python_tabela_metni_cozulur() {
        let (tur, asama, m) = tabela_coz("Kirmizi isik - algilandi (3.20 m)");
        assert_eq!(tur, Some("isik_kirmizi"));
        assert_eq!(asama.as_deref(), Some("algilandi"));
        assert_eq!(m, Some(3.2));
    }

    #[test]
    fn cpp_tabela_anahtari_cozulur() {
        let (tur, asama, m) = tabela_coz("yaya_gecidi - duruluyor");
        assert_eq!((tur, asama.as_deref(), m), (Some("yaya"), Some("duruluyor"), None));
        assert_eq!(tabela_coz("Saga donulmez - algilandi (5.00 m)").0, Some("saga_donulmez"));
        assert_eq!(tabela_coz("DUR - algilandi (2.10 m)").0, Some("dur"));
        assert_eq!(tabela_coz("Ileri veya sag mecburi yon - algilandi (4.0 m)").0, Some("ileri_sag"));
    }
}
