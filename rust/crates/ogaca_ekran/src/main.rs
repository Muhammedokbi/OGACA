//! OGACA araç ekranı sunucusu.
//!
//! `operator_ui/web/` altındaki araç ekranını sunar ve ona veri/komut sağlar:
//! - servisler: `ogaca_ui_core::ServiceManager` (ayrı süreç grupları, SIGINT→TERM→KILL)
//! - telemetri: C++ `operator_telemetry_bridge` düğümünün JSON satırları
//! - telefon: Rust TCP sunucusu (5050) + isteğe bağlı Bluetooth köprüsü
//! - park hedefi: `navigation/gps_log.csv` güncellemesi (main.py yeniden yükler)
//!
//! Harici crate kullanılmaz; yalnızca standart kütüphane ve ogaca_ui_core.
//! Sunucu varsayılan olarak yalnızca 127.0.0.1'i dinler.

use std::collections::{HashMap, VecDeque};
use std::env;
use std::fs;
use std::io::{self, BufRead, BufReader, Read, Seek, SeekFrom, Write};
use std::net::{TcpListener, TcpStream};
use std::os::unix::process::CommandExt;
use std::path::{Component, Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicI32, Ordering};
use std::sync::mpsc::{self, Sender};
use std::sync::{Arc, Mutex, OnceLock};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

mod asistan;
mod json;
mod mqtt;
mod rota;

use ogaca_ui_core::tcp_server::{local_ip_addresses, TcpServer};
use ogaca_ui_core::{distance_m, service_definitions, GpsPoint, ServiceManager, ServiceState};

// ---------------------------------------------------------------- sabitler

const VARSAYILAN_PORT: u16 = 8765;
const TELEFON_PORT: u16 = 5050;
const PARK_SAYISI: u32 = 6;
const TELEMETRI_BAYAT: Duration = Duration::from_secs(3);
const KOPRU_YENIDEN: Duration = Duration::from_secs(5);
const KAMERA_BAYAT_S: f64 = 3.0;
const TABELA_BAYAT_S: f64 = 60.0;
const LLM_BAYAT_S: f64 = 60.0;
const OLAY_ANAHTARI: &str = "arayuz";

/// Ekranda gösterilen gruplar; `operator_telemetry` ekranın kendi köprüsüdür, listede yok.
const GRUPLAR: &[(&str, &str, &[&str])] = &[
    ("sirali", "Sırayla başlatılanlar", &["rslidar", "nav2", "rviz"]),
    ("ek", "İsteğe bağlı servisler", &["mavros", "gps"]),
    ("goruntu", "Görüntü işleme", &["engel_zed", "serit_zed", "llm_ogaca", "tabela_zed"]),
    ("haritalama", "Haritalama", &["lio_sam"]),
];
const SIRALI: &[&str] = &["rslidar", "nav2", "rviz"];

const GPS_UYARI: &str = "Bu işlem GPS rotasını takip ederek aracı hareket ettirebilir. Devam etmeden önce doğru harita, hedef ve GPS konumunu kontrol edin.";

fn servis_notu(id: &str) -> &'static str {
    match id {
        "rviz" => "RViz açılınca sabit çerçeve olarak lidar_link seçili olmalı.",
        "gps" => "Aracı sürer. Yalnızca güvenli test alanında başlatın.",
        "serit_zed" => "Aynı ZED kamerasını kullanan servisleri birlikte başlatmayın.",
        "llm_ogaca" => "Yaklaşık 8 GB GPU belleği kullanır; kamera adımlarıyla aynı GPU'yu paylaşır.",
        "lio_sam" => "Önce uçuş kontrolcüsü ve LiDAR çalışmalı. Ayrıntı: navigation/haritalama/README.md",
        _ => "",
    }
}

const HARITALAR: &[(&str, &str)] = &[
    ("gebze", "GEBZE"),
    ("zonguldak", "ZONGULDAK"),
    ("balkon", "BALKON"),
    ("kayit", "KAYIT"),
];

// ---------------------------------------------------------------- sinyaller (libc)

const SIGHUP: i32 = 1;
const SIGINT: i32 = 2;
const SIGKILL: i32 = 9;
const SIGTERM: i32 = 15;

#[repr(C)]
struct Tm {
    tm_sec: i32,
    tm_min: i32,
    tm_hour: i32,
    tm_mday: i32,
    tm_mon: i32,
    tm_year: i32,
    tm_wday: i32,
    tm_yday: i32,
    tm_isdst: i32,
    tm_gmtoff: i64,
    tm_zone: *const u8,
}

extern "C" {
    fn signal(signum: i32, handler: usize) -> usize;
    fn kill(pid: i32, sig: i32) -> i32;
    fn localtime_r(time: *const i64, result: *mut Tm) -> *mut Tm;
}

static SINYAL: AtomicBool = AtomicBool::new(false);

extern "C" fn sinyal_yakala(_: i32) {
    SINYAL.store(true, Ordering::SeqCst);
}

fn saat_metni() -> String {
    let simdi = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs() as i64).unwrap_or(0);
    let mut tm = Tm {
        tm_sec: 0, tm_min: 0, tm_hour: 0, tm_mday: 0, tm_mon: 0, tm_year: 0,
        tm_wday: 0, tm_yday: 0, tm_isdst: 0, tm_gmtoff: 0, tm_zone: std::ptr::null(),
    };
    // SAFETY: localtime_r yalnızca verilen tm yapısına yazar.
    let sonuc = unsafe { localtime_r(&simdi, &mut tm) };
    if sonuc.is_null() {
        return "--:--:--".into();
    }
    format!("{:02}:{:02}:{:02}", tm.tm_hour, tm.tm_min, tm.tm_sec)
}

fn grup_sinyali(pid: u32, sinyal: i32) {
    if let Ok(pid) = i32::try_from(pid) {
        // SAFETY: negatif pid = süreç grubu; başarısızlık yok sayılır.
        unsafe { kill(-pid, sinyal) };
    }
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
    satir: Option<String>,
    zaman: Option<Instant>,
    hata: Option<String>,
}

#[derive(Default)]
struct TelefonDurum {
    bt_bagli: bool,
    bt_var: bool,
    tcp_bagli: bool,
    tcp_adres: Option<String>,
}

struct Uygulama {
    kok: PathBuf,
    web: PathBuf,
    ros_var: bool,
    servisler: Mutex<ServiceManager>,
    baslangic: Mutex<HashMap<&'static str, Instant>>,
    gunluk: Gunluk,
    tele: Mutex<Telemetri>,
    sirali: Mutex<Option<String>>,
    sirali_calisiyor: AtomicBool,
    telefon: Mutex<TelefonDurum>,
    yan_surecler: Mutex<Vec<u32>>,
    kapaniyor: AtomicBool,
    yol_agi: Arc<rota::YolAgiOnbellek>,
    canli_rota: Mutex<Option<String>>,
    tabela_gecmisi: Mutex<VecDeque<(f64, String)>>,
    mqtt: mqtt::Mqtt,
}

impl Uygulama {
    fn yol(&self, goreli: &str) -> PathBuf {
        self.kok.join(goreli)
    }

    fn hedef_rota(&self) -> PathBuf {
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
        if let Ok(mut b) = self.baslangic.lock() {
            b.insert(tanim.id, Instant::now());
        }
        self.gunluk.yaz(format!("{} başlatıldı.", tanim.name));
        Ok(())
    }

    fn servis_durdur(&self, id: &str) -> Result<(), String> {
        let tanim = service_definitions().iter().find(|d| d.id == id).ok_or("bilinmeyen servis")?;
        self.servisler.lock().map_err(|_| "kilit hatası")?.stop(id)?;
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
        .stdin(Stdio::null())
        .process_group(0);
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

fn telemetri_dongusu(app: Arc<Uygulama>) {
    while !app.kapaniyor.load(Ordering::SeqCst) {
        let mut komut = ros_komutu(
            &app.kok,
            "ros2 run nav2_dry_run_cpp operator_telemetry_bridge --ros-args -p json_stdout:=true -p output_file:=''",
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
                    let mut t = app.tele.lock().unwrap_or_else(|e| e.into_inner());
                    t.satir = Some(satir.to_owned());
                    t.zaman = Some(Instant::now());
                    t.hata = None;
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

// ---------------------------------------------------------------- sıralı başlatma

fn sirali_baslat(app: Arc<Uygulama>) -> bool {
    if app.sirali_calisiyor.swap(true, Ordering::SeqCst) {
        return false;
    }
    thread::spawn(move || {
        for id in SIRALI {
            let ad = service_definitions().iter().find(|d| d.id == *id).map(|d| d.name).unwrap_or(id);
            *app.sirali.lock().unwrap_or_else(|e| e.into_inner()) = Some(format!("{ad} başlatılıyor"));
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
    if !app.calisiyor_mu("gps") {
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
        let hazir = match id.as_str() {
            "mavros" => {
                let son = Instant::now() + Duration::from_secs(30);
                let mut tamam = false;
                while Instant::now() < son && app.calisiyor_mu(id) {
                    if app.telemetri_satiri().is_some_and(|t| json_sayi(&t, "imu_hz").unwrap_or(0.0) > 1.0) {
                        tamam = true;
                        break;
                    }
                    thread::sleep(Duration::from_secs(1));
                }
                tamam
            }
            _ => hazir_bekle(app, id),
        };
        if !hazir {
            app.gunluk.yaz(format!("Otomatik başlatma durdu: {ad} hazır olmadı."));
            return false;
        }
        app.gunluk.yaz(format!("{ad} hazır."));
    }
    app.gunluk.yaz("Otomatik başlatma tamamlandı.");
    true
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

// ---------------------------------------------------------------- telefon ve park hedefi

enum TelefonOlay {
    Komut(String),
    Tcp(bool),
    Bt(bool),
    BtHata(String),
}

static TELEFON_KANALI: OnceLock<Mutex<Sender<TelefonOlay>>> = OnceLock::new();

fn telefon_gonder(olay: TelefonOlay) {
    if let Some(k) = TELEFON_KANALI.get() {
        if let Ok(k) = k.lock() {
            let _ = k.send(olay);
        }
    }
}

unsafe extern "C" fn tcp_mesaj(_: *mut std::ffi::c_void, veri: *const u8, uzunluk: usize) {
    // SAFETY: tcp_server, geçerli bir (veri, uzunluk) diliminin işaretçisini verir.
    let dilim = unsafe { std::slice::from_raw_parts(veri, uzunluk) };
    telefon_gonder(TelefonOlay::Komut(String::from_utf8_lossy(dilim).trim().to_owned()));
}

unsafe extern "C" fn tcp_baglanti(_: *mut std::ffi::c_void, bagli: bool) {
    telefon_gonder(TelefonOlay::Tcp(bagli));
}

fn telefon_baslat(app: Arc<Uygulama>) -> Option<TcpServer> {
    let (gonder, al) = mpsc::channel();
    let _ = TELEFON_KANALI.set(Mutex::new(gonder));

    let tcp = match TcpServer::bind(TELEFON_PORT, Some(tcp_mesaj), Some(tcp_baglanti), 0) {
        Ok(s) => {
            let ipler = local_ip_addresses();
            let adres = format!("{} : {TELEFON_PORT}", if ipler.is_empty() { "?".into() } else { ipler.join(", ") });
            app.gunluk.yaz(format!(
                "TCP sunucusu hazır: telefondan {adres} adresine bağlanıp hedef numarası (1–{PARK_SAYISI}) yazın."
            ));
            app.telefon.lock().unwrap_or_else(|e| e.into_inner()).tcp_adres = Some(adres);
            Some(s)
        }
        Err(e) => {
            app.gunluk.yaz(format!("TCP sunucusu başlatılamadı: {e}"));
            None
        }
    };

    bluetooth_baslat(&app);

    thread::spawn(move || {
        for olay in al {
            match olay {
                TelefonOlay::Komut(k) => telefon_komutu(&app, &k),
                TelefonOlay::Tcp(b) => {
                    app.telefon.lock().unwrap_or_else(|e| e.into_inner()).tcp_bagli = b;
                    app.gunluk.yaz(if b { "TCP: telefon bağlandı." } else { "TCP: telefon bağlantısı kesildi." });
                }
                TelefonOlay::Bt(b) => {
                    app.telefon.lock().unwrap_or_else(|e| e.into_inner()).bt_bagli = b;
                    app.gunluk.yaz(if b { "Bluetooth: telefon bağlandı." } else { "Bluetooth: telefon bağlantısı kesildi." });
                }
                TelefonOlay::BtHata(h) => {
                    app.telefon.lock().unwrap_or_else(|e| e.into_inner()).bt_var = false;
                    app.gunluk.yaz(format!("Bluetooth sunucusu yok: {h}"));
                }
            }
        }
    });
    tcp
}

/// Bluetooth SPP, BlueZ D-Bus API'si gerektirdiği için küçük bir Python
/// köprüsünde çalışır (operator_ui/bluetooth_sunucu.py); satırları buradan okunur.
fn bluetooth_baslat(app: &Arc<Uygulama>) {
    let betik = app.yol("operator_ui/bluetooth_sunucu.py");
    if !betik.is_file() {
        return;
    }
    let mut komut = Command::new("python3");
    komut.arg("-u").arg(&betik).stdout(Stdio::piped()).stderr(Stdio::null()).stdin(Stdio::null()).process_group(0);
    temiz_ortam(&mut komut);
    let Ok(mut cocuk) = komut.spawn() else {
        app.gunluk.yaz("Bluetooth köprüsü başlatılamadı (python3 yok).");
        return;
    };
    app.telefon.lock().unwrap_or_else(|e| e.into_inner()).bt_var = true;
    app.yan_surecler.lock().unwrap_or_else(|e| e.into_inner()).push(cocuk.id());
    let Some(cikti) = cocuk.stdout.take() else { return };
    thread::spawn(move || {
        let mut hata_bildirildi = false;
        for satir in BufReader::new(cikti).lines().map_while(Result::ok) {
            if let Some(k) = satir.strip_prefix("K ") {
                telefon_gonder(TelefonOlay::Komut(k.trim().to_owned()));
            } else if let Some(b) = satir.strip_prefix("B ") {
                telefon_gonder(TelefonOlay::Bt(b.trim() == "1"));
            } else if let Some(h) = satir.strip_prefix("H ") {
                hata_bildirildi = true;
                telefon_gonder(TelefonOlay::BtHata(h.trim().to_owned()));
            }
        }
        let _ = cocuk.wait();
        if !hata_bildirildi {
            // dbus/gi modülü yoksa köprü hemen kapanır
            telefon_gonder(TelefonOlay::BtHata("Bluetooth köprüsü kapandı (python3-dbus / BlueZ yok mu?)".into()));
        }
    });
}

fn telefon_komutu(app: &Arc<Uygulama>, komut: &str) {
    match komut.parse::<u32>() {
        Ok(r) if (1..=PARK_SAYISI).contains(&r) => {
            app.gunluk.yaz(format!("Telefon → hedef {r}"));
            let app = Arc::clone(app);
            thread::spawn(move || hedef_degistir(&app, r));
        }
        _ => app.gunluk.yaz(format!("Telefon: bilinmeyen komut yok sayıldı ({komut:?})")),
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
        "/api/servisler" => json_yanit(akis, 200, &servisler_json()),
        "/api/yol-agi" => match app.yol_agi.bekle(&app.kok, 20) {
            Ok(ag) => json_yanit(akis, 200, &ag.cizgiler_json()),
            Err(e) => hata_yanit(akis, 500, &e),
        },
        "/api/davranislar" => json_yanit(akis, 200, &rota::davranislar_json(&rota::davranislari_oku(&app.kok))),
        "/api/nav2-ayarlar" => json_yanit(akis, 200, &rota::nav2_oku(&app.kok)),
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
        ["api", "hepsini-durdur"] => {
            app.hepsini_durdur();
            json_yanit(akis, 200, "{\"tamam\":true}");
        }
        ["api", "sirayla-baslat"] => {
            if !app.ros_var {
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
                Err(e) => hata_yanit(akis, 409, &e),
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
        ["api", "nav2-ayarlar"] => {
            let govde = match json::coz(&istek.govde) {
                Ok(j) => j,
                Err(e) => return hata_yanit(akis, 400, &e),
            };
            match rota::nav2_kaydet(&app.kok, &govde) {
                Ok(()) => {
                    app.gunluk.yaz("Nav2 sürüş ayarları kaydedildi; Nav2 yeniden başlatılınca uygulanır.");
                    json_yanit(akis, 200, "{\"tamam\":true}");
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
            telefon_komutu(app, &rakam.to_string());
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
                    app.servis_baslat(id)
                }
                "durdur" => app.servis_durdur(id),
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
    let (bagli, hata) = {
        let t = app.tele.lock().unwrap_or_else(|e| e.into_inner());
        (tele.is_some(), t.hata.clone())
    };

    let servisler = {
        let mut yonetici = app.servisler.lock().unwrap_or_else(|e| e.into_inner());
        yonetici.refresh();
        let baslangic = app.baslangic.lock().unwrap_or_else(|e| e.into_inner());
        yonetici
            .statuses()
            .into_iter()
            .map(|s| {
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
                format!("{}:{{\"durum\":\"{durum}\",\"sure\":{sure},\"kod\":{kod}}}", js(s.definition.id))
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

    let telefon = {
        let t = app.telefon.lock().unwrap_or_else(|e| e.into_inner());
        format!(
            "{{\"bluetooth\":{},\"bt_bagli\":{},\"tcp_bagli\":{},\"tcp_adres\":{}}}",
            t.bt_var, t.bt_bagli, t.tcp_bagli, js_secenek(t.tcp_adres.as_deref())
        )
    };

    let kameralar = ["engel", "serit", "tabela"]
        .iter()
        .map(|ad| format!("\"{ad}\":{}", taze(&app.yol(&format!("navigation/logs/{ad}_zed_goruntu.jpg")), KAMERA_BAYAT_S)))
        .collect::<Vec<_>>()
        .join(",");

    let rota_mtime = mtime_s(&app.hedef_rota()).map(|m| format!("{m:.3}")).unwrap_or_else(|| "null".into());
    let sirali = app.sirali.lock().unwrap_or_else(|e| e.into_inner()).clone();
    let zaman = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0);

    format!(
        "{{\"demo\":false,\"ros_yok\":{},\"zaman\":{zaman:.3},\"telemetri\":{},\"kopru\":{{\"bagli\":{bagli},\"hata\":{}}},\"servisler\":{{{servisler}}},\"sirali\":{},\"tabela\":{tabela_json},\"tabela_gecmisi\":{tabela_gecmisi},\"canli_rota\":{canli_rota},\"llm\":{},\"telefon\":{telefon},\"rota_mtime\":{rota_mtime},\"kameralar\":{{{kameralar}}}}}",
        !app.ros_var,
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

fn harita_json(app: &Uygulama, anahtar: &str) -> String {
    let (anahtar, ad) = HARITALAR.iter().copied().find(|(a, _)| *a == anahtar).unwrap_or(HARITALAR[0]);
    let dosya = match anahtar {
        // KAYIT: hedef rota, arka planda Gebze parkuru
        "gebze" | "kayit" => app.gebze_parkuru(),
        "zonguldak" => Some(app.yol("navigation/rotalar/--rota--zongudak.csv")).filter(|p| p.is_file()),
        _ => Some(app.yol("navigation/rotalar/--rota--balkon.csv")).filter(|p| p.is_file()),
    };
    let kenarlar = dosya.as_deref().map(latlon_oku).unwrap_or_default();
    let goreli = dosya.as_ref().map(|p| p.strip_prefix(&app.kok).unwrap_or(p).to_string_lossy().into_owned());
    format!(
        "{{\"anahtar\":{},\"ad\":{},\"dosya\":{},\"kenarlar\":{},\"hedef_rota\":{}}}",
        js(anahtar),
        js(ad),
        js_secenek(goreli.as_deref()),
        js_noktalar(&kenarlar),
        js_noktalar(&latlon_oku(&app.hedef_rota())),
    )
}

// ---------------------------------------------------------------- uygulama penceresi

fn uygulama_penceresi_ac(adres: &str, tam_ekran: bool) -> Option<Child> {
    let profil = PathBuf::from(env::var_os("HOME").unwrap_or_default()).join(".cache/ogaca-ekran");
    let _ = fs::create_dir_all(&profil);
    let bul = |ad: &str| -> Option<PathBuf> {
        env::split_paths(&env::var_os("PATH")?).map(|d| d.join(ad)).find(|p| p.is_file())
    };
    for ad in ["chromium-browser", "chromium", "google-chrome", "google-chrome-stable", "microsoft-edge", "brave-browser"] {
        let Some(yol) = bul(ad) else { continue };
        let mut k = Command::new(yol);
        k.arg(format!("--app={adres}"))
            .arg(format!("--user-data-dir={}", profil.display()))
            .args(["--no-first-run", "--no-default-browser-check", "--window-size=1440,900", "--class=OGACA"]);
        if tam_ekran {
            k.arg("--start-fullscreen");
        }
        k.stdout(Stdio::null()).stderr(Stdio::null()).stdin(Stdio::null()).process_group(0);
        temiz_ortam(&mut k);
        if let Ok(c) = k.spawn() {
            return Some(c);
        }
    }
    if let Some(yol) = bul("firefox") {
        let mut k = Command::new(yol);
        if tam_ekran {
            k.arg("--kiosk");
        }
        k.args(["--new-instance", "--profile"]).arg(&profil).arg(adres);
        k.stdout(Stdio::null()).stderr(Stdio::null()).stdin(Stdio::null()).process_group(0);
        temiz_ortam(&mut k);
        if let Ok(c) = k.spawn() {
            return Some(c);
        }
    }
    None
}

// ---------------------------------------------------------------- başlatma

struct Ayarlar {
    host: String,
    port: u16,
    pencere: bool,
    tam_ekran: bool,
    telefon: bool,
    /// Açılışta sırayla başlatılacak servisler (ekransız sürüş için)
    baslat: Vec<String>,
    /// Servisler hazır olunca otonom sürüşü de başlat (yalnız bilerek verilir)
    otonom_basla: bool,
}

fn ayarlari_oku() -> Result<Ayarlar, String> {
    let mut a = Ayarlar {
        host: "127.0.0.1".into(),
        port: VARSAYILAN_PORT,
        pencere: true,
        tam_ekran: false,
        telefon: true,
        baslat: Vec::new(),
        otonom_basla: false,
    };
    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--host" => a.host = args.next().ok_or("--host değeri eksik")?,
            "--port" => a.port = args.next().and_then(|p| p.parse().ok()).ok_or("--port geçersiz")?,
            "--tarayici-acma" => a.pencere = false,
            "--tam-ekran" => a.tam_ekran = true,
            "--telefon-kapali" => a.telefon = false,
            // Ekransız (araçta, arayüz açmadan): pencere/tarayıcı açılmaz; sunucu
            // yine çalışır, istenirse başka bir cihazdan ekran bağlanabilir.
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
            "-h" | "--help" => {
                println!(
                    "ogaca_ekran [--host ADRES] [--port 8765] [--tam-ekran] [--tarayici-acma]
                                 [--telefon-kapali] [--ekransiz] [--baslat mavros,rslidar,nav2,gps]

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
        servisler: Mutex::new(ServiceManager::new(&kok)),
        kok,
        web,
        ros_var,
        baslangic: Mutex::default(),
        gunluk: Gunluk::default(),
        tele: Mutex::default(),
        sirali: Mutex::default(),
        sirali_calisiyor: AtomicBool::new(false),
        telefon: Mutex::default(),
        yan_surecler: Mutex::default(),
        kapaniyor: AtomicBool::new(false),
        yol_agi: Arc::default(),
        canli_rota: Mutex::default(),
        tabela_gecmisi: Mutex::default(),
        mqtt: mqtt::Mqtt::new(),
    });
    // A* yol ağı arka planda hazırlanır (rota çizimi ve anlık rotalama için)
    let _ = app.yol_agi.al(&app.kok);
    {
        let app = Arc::clone(&app);
        thread::spawn(move || canli_rota_dongusu(app));
    }

    let dinleyici = match TcpListener::bind((ayarlar.host.as_str(), ayarlar.port)) {
        Ok(d) => d,
        Err(e) => {
            eprintln!("Port {} açılamadı ({e}). Ekran zaten açık olabilir: http://127.0.0.1:{}/", ayarlar.port, ayarlar.port);
            std::process::exit(1);
        }
    };

    // SAFETY: işleyici yalnızca atomik bir bayrak yazar.
    unsafe {
        for s in [SIGINT, SIGTERM, SIGHUP] {
            signal(s, sinyal_yakala as *const () as usize);
        }
    }

    if !app.ros_var {
        app.gunluk.yaz("UYARI: /opt/ros/jazzy bulunamadı; servisler başlatılamaz, telemetri yok.");
    } else {
        let a = Arc::clone(&app);
        thread::spawn(move || telemetri_dongusu(a));
    }
    let _tcp = if ayarlar.telefon && app.ros_var { telefon_baslat(Arc::clone(&app)) } else { None };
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

    let gorunen_host = if ayarlar.host == "0.0.0.0" { "127.0.0.1" } else { ayarlar.host.as_str() };
    let adres = format!("http://{gorunen_host}:{}/", ayarlar.port);
    app.gunluk.yaz(format!("OGACA araç ekranı: {adres}"));
    app.gunluk.yaz("Uygulama açıldı; hiçbir robot adımı otomatik başlatılmadı.");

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
    #[cfg(feature = "pencere")]
    if ayarlar.pencere {
        match pencere::calistir(&adres, ayarlar.tam_ekran, Arc::clone(&app)) {
            Ok(()) => unreachable!("pencere olay döngüsü dönmez"),
            Err(e) => app.gunluk.yaz(format!("Masaüstü penceresi açılamadı ({e}); tarayıcı deneniyor.")),
        }
    }

    let mut tarayici = if ayarlar.pencere { uygulama_penceresi_ac(&adres, ayarlar.tam_ekran) } else { None };
    if ayarlar.pencere && tarayici.is_none() {
        app.gunluk.yaz(format!("Tarayıcı bulunamadı. Ekranı açmak için tarayıcıda {adres} adresine gidin."));
    }

    // Uygulama penceresi kapanınca ya da sinyal gelince her şey kapanır
    let cikis_kodu = AtomicI32::new(0);
    loop {
        if SINYAL.load(Ordering::SeqCst) {
            break;
        }
        if let Some(t) = tarayici.as_mut() {
            if !matches!(t.try_wait(), Ok(None)) {
                break;
            }
        }
        thread::sleep(Duration::from_millis(300));
    }

    kapat(&app);
    std::process::exit(cikis_kodu.load(Ordering::SeqCst));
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
                telefon_komutu(app, &n.to_string());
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

/// Hedef rotaya göre anlık durum: sapma varsa A* ile yeniden bağlanma yolu
/// ve sıradaki manevra. Tabela değişimlerini de geçmişe yazar.
fn canli_rota_dongusu(app: Arc<Uygulama>) {
    let mut hedef: Vec<(f64, f64)> = Vec::new();
    let mut hedef_mtime: Option<f64> = None;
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
        }
        let sonuc = app.canli_konum().map(|konum| {
            let ag = app.yol_agi.al(&app.kok).ok().flatten();
            rota::canli_rota(konum, &hedef, ag.as_deref()).json()
        });
        *app.canli_rota.lock().unwrap_or_else(|e| e.into_inner()) = sonuc;
        thread::sleep(Duration::from_millis(700));
    }
}

// ---------------------------------------------------------------- masaüstü penceresi

#[cfg(feature = "pencere")]
mod pencere {
    use super::{kapat, Uygulama, SINYAL};
    use std::sync::atomic::Ordering;
    use std::sync::Arc;
    use std::time::{Duration, Instant};
    use tao::dpi::LogicalSize;
    use tao::event::{Event, WindowEvent};
    use tao::event_loop::{ControlFlow, EventLoopBuilder};
    use tao::platform::unix::WindowExtUnix;
    use tao::window::{Fullscreen, WindowBuilder};
    use wry::{WebViewBuilder, WebViewBuilderExtUnix};

    /// Ekranı kendi penceresinde açar (adres çubuğu yok). Pencere kapanınca
    /// ya da SIGINT/SIGTERM gelince servisler durdurulur ve süreç biter.
    pub fn calistir(adres: &str, tam_ekran: bool, app: Arc<Uygulama>) -> Result<(), String> {
        // WSLg ve bazı sürücülerde DMA-BUF çizici boş pencere verir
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
        let kutu = pencere.default_vbox().ok_or("GTK kutusu yok")?;
        let kok = adres.to_owned();
        let _gorunum = WebViewBuilder::new()
            .with_url(adres)
            .with_devtools(false)
            // Ekrandan başka siteye gidilmesin
            .with_navigation_handler(move |url| url.starts_with(&kok))
            .build_gtk(kutu)
            .map_err(|e| e.to_string())?;

        olay_dongusu.run(move |olay, _, akis| {
            *akis = ControlFlow::WaitUntil(Instant::now() + Duration::from_millis(300));
            let kapat_istendi = SINYAL.load(Ordering::SeqCst)
                || matches!(olay, Event::WindowEvent { event: WindowEvent::CloseRequested, .. });
            if kapat_istendi {
                kapat(&app);
                std::process::exit(0);
            }
        });
    }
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
