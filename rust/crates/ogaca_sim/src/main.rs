//! OGACA kapalı döngü sürüş simülasyonu (ROS gerektirmez).
//!
//! Gerçek araçta çalışan karar kodunun AYNISINI kullanır (ogaca_ui_core):
//!   - rota izleme ve direksiyon: drive_math::route_follow_step + calculate_steering
//!     (navigation/main.py'nin çağırdığı Rust fonksiyonları, aynı parametrelerle)
//!   - GPS + şerit birleştirme: surus_birlestirme::birlestir
//!   - LiDAR güvenlik kapısı: safety_gate::SafetyGate (C++ guvenlik_kapisi düğümünün mantığı)
//!   - rota planlama: RouteGraph (A*)
//! Araç fiziği: kinematik bisiklet modeli, direksiyon gecikmesi, ivme sınırı,
//! RTK GPS gürültüsü, konumdan yön kestirimi (main.py'deki gibi gecikmeli).
//!
//! Kullanım:  cargo run --release -p ogaca_sim [-- --kok /yol/OGACA] [--iz]
//! Çıkış kodu: tüm senaryolar geçerse 0, biri bile kalırsa 1.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};

use ogaca_ui_core::drive_math::{bearing_degrees, calculate_steering, haversine_m, pure_pursuit_steering, route_follow_step};
use ogaca_ui_core::safety_gate::SafetyGate;
use ogaca_ui_core::surus_birlestirme::{birlestir, BirlestirmeAyari, BirlestirmeGirdisi, SurusModu};
use ogaca_ui_core::{densify_route, GpsPoint, RouteGraph};

// ---------------------------------------------------------------- araç ve kontrol parametreleri
// navigation/main.py ile aynı değerler
const LOOKAHEAD_M: f64 = 3.0;
const ARAMA_PENCERESI: usize = 200;
const VIRAJ_ILERI_BAKIS_M: f64 = 8.0;
const VIRAJ_ESIK_DERECE: f64 = 8.0;
const STEER_MAX_ANGLE: f64 = 40.0;
const STEER_MAX_DEVIATION: f64 = 90.0;
const STEER_DEADBAND_DEG: f64 = 7.0;
const FINISH_DIST: f64 = 1.0;
const POS_HDG_MIN_DIST_M: f64 = 0.5;
const HEADING_ALPHA: f64 = 0.2;
const GPS_STALE_S: f64 = 2.0;

// Araç modeli (OGACA v2 ölçüleri; teker açısı ve hız araçta ölçülüp güncellenmeli)
const DINGIL_MESAFESI_M: f64 = 1.57;
const TEKER_ACISI_MAKS_DEG: f64 = 28.0; // ±100 PWM
const DIREKSIYON_ZAMAN_SABITI_S: f64 = 0.25;
const HIZ_MPS: f64 = 1.2; // speed_forward = 600
const IVME_MPS2: f64 = 0.8;
const FREN_MPS2: f64 = 2.5;
const ON_UC_M: f64 = 1.19; // araç merkezinden ön tampona
const YARIM_GENISLIK_M: f64 = 0.61; // guvenlik_kapisi half_width_m

const DT: f64 = 0.02; // fizik adımı
const KONTROL_ARALIGI: usize = 5; // 10 Hz kontrol (main.py PUB_INTERVAL)

// ---------------------------------------------------------------- küçük yardımcılar

struct Rastgele(u64);
impl Rastgele {
    fn sonraki(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn normal(&mut self, sigma: f64) -> f64 {
        let u1 = self.sonraki().max(1e-12);
        let u2 = self.sonraki();
        sigma * (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
    }
}

/// Yerel düzlem (doğu, kuzey) ↔ enlem/boylam
#[derive(Clone, Copy)]
struct Duzlem {
    lat0: f64,
    lon0: f64,
    k: f64,
}
impl Duzlem {
    fn new(lat0: f64, lon0: f64) -> Self {
        Self { lat0, lon0, k: lat0.to_radians().cos() }
    }
    fn enu(&self, lat: f64, lon: f64) -> (f64, f64) {
        ((lon - self.lon0) * 111_320.0 * self.k, (lat - self.lat0) * 111_320.0)
    }
    fn latlon(&self, x: f64, y: f64) -> (f64, f64) {
        (self.lat0 + y / 111_320.0, self.lon0 + x / (111_320.0 * self.k))
    }
}

fn aci_farki(a: f64, b: f64) -> f64 {
    (b - a + 540.0).rem_euclid(360.0) - 180.0
}

fn latlon_oku(yol: &Path) -> Vec<(f64, f64)> {
    let Ok(metin) = fs::read_to_string(yol) else { return Vec::new() };
    let mut satirlar = metin.lines();
    let Some(baslik) = satirlar.next() else { return Vec::new() };
    let adlar: Vec<String> = baslik.split(',').map(|a| a.trim().to_lowercase()).collect();
    let i_lat = adlar.iter().position(|a| a == "lat" || a == "latitude").unwrap_or(0);
    let i_lon = adlar.iter().position(|a| a == "lon" || a == "longitude").unwrap_or(1);
    satirlar
        .filter_map(|s| {
            let a: Vec<&str> = s.split(',').collect();
            Some((a.get(i_lat)?.trim().parse().ok()?, a.get(i_lon)?.trim().parse().ok()?))
        })
        .filter(|(a, b): &(f64, f64)| a.is_finite() && b.is_finite() && (*a != 0.0 || *b != 0.0))
        .collect()
}

/// Rotaya göre işaretli yanal sapma (m): araç rotanın SOLUNDAysa pozitif.
fn yanal_sapma(rota_enu: &[(f64, f64)], p: (f64, f64)) -> f64 {
    let mut en_iyi = (f64::INFINITY, 0.0);
    for w in rota_enu.windows(2) {
        let (a, b) = (w[0], w[1]);
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let l2 = dx * dx + dy * dy;
        if l2 < 1e-9 {
            continue;
        }
        let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0);
        let q = (a.0 + t * dx, a.1 + t * dy);
        let d = ((p.0 - q.0).powi(2) + (p.1 - q.1).powi(2)).sqrt();
        if d < en_iyi.0 {
            // çapraz çarpım > 0 → nokta yönün solunda
            let capraz = dx * (p.1 - a.1) - dy * (p.0 - a.0);
            en_iyi = (d, if capraz >= 0.0 { d } else { -d });
        }
    }
    en_iyi.1
}

// ---------------------------------------------------------------- senaryo

#[derive(Clone)]
struct Senaryo {
    ad: &'static str,
    serit_var: bool,
    /// (başlangıç s, bitiş s) GPS kesintisi
    gps_kesinti: Option<(f64, f64)>,
    /// Rota boyunca engel konumu (m) — araç durmalı
    engel_m: Option<f64>,
    /// Engel kalkınca (s) aracın tekrar gitmesi beklenir
    engel_kalkis_s: Option<f64>,
    gps_sigma: f64,
    beklenti: Beklenti,
}

#[derive(Clone, Copy, PartialEq)]
enum Beklenti {
    Tamamla,
    /// Engelden önce durmalı ve engel kalkınca rotayı bitirmeli
    EngeldeDurVeDevam,
    /// GPS kesintisinde (şerit yok) durmalı, GPS dönünce bitirmeli
    KesintideDurVeDevam,
}

#[derive(Default)]
struct Sonuc {
    tamamlandi: bool,
    sure_s: f64,
    ort_sapma: f64,
    maks_sapma: f64,
    p95_sapma: f64,
    serit_modu_s: f64,
    gps_serit_s: f64,
    dur_modu_s: f64,
    engele_min_m: f64,
    carpisma: bool,
    kesintide_durdu: bool,
    kesintide_maks_hiz: f64,
    notlar: Vec<String>,
}

fn calistir(rota: &[(f64, f64)], s: &Senaryo, iz_yolu: Option<&Path>) -> Sonuc {
    let duzlem = Duzlem::new(rota[0].0, rota[0].1);
    let rota_enu: Vec<(f64, f64)> = rota.iter().map(|p| duzlem.enu(p.0, p.1)).collect();
    let ayar = BirlestirmeAyari::default();
    let mut r = Rastgele(0x0ACA_2026_u64 ^ s.ad.len() as u64);

    // Engel: rota üzerinde s metrede bir nokta
    let mut kumul = vec![0.0];
    for w in rota_enu.windows(2) {
        kumul.push(kumul.last().unwrap() + ((w[1].0 - w[0].0).powi(2) + (w[1].1 - w[0].1).powi(2)).sqrt());
    }
    let toplam_m = *kumul.last().unwrap();
    let engel = s.engel_m.map(|m| {
        let i = kumul.iter().position(|&k| k >= m.min(toplam_m - 1.0)).unwrap_or(0);
        rota_enu[i]
    });

    // Başlangıç: rotanın başında, rotaya bakarak, 0,3 m yana kaymış
    let b = rota_enu[(1..rota_enu.len()).find(|&i| kumul[i] > 2.0).unwrap_or(1)];
    let mut yon = (b.0 - rota_enu[0].0).atan2(b.1 - rota_enu[0].1).to_degrees(); // pusula
    let mut x = rota_enu[0].0 + 0.3 * yon.to_radians().cos();
    let mut y = rota_enu[0].1 - 0.3 * yon.to_radians().sin();
    let mut v = 0.0;
    let mut teker = 0.0_f64; // derece, sağa pozitif

    // Kontrol durumu (main.py ile aynı akış)
    let mut idx = 0usize;
    let mut hedef_pwm = 1301.0_f64;
    let mut hedef_hiz = 0.0_f64;
    let mut kestirilen_yon = Some(yon);
    let mut yon_ref: Option<(f64, f64)> = None;
    let mut pencere_kestirici = ogaca_ui_core::yon_kestirimi::PencereYonKestirici::new(1.5);
    pencere_kestirici.baslangic_yonu(yon);
    let mut son_gps_t = 0.0;
    let mut gate = SafetyGate::new(2.0, 0.15, 0.3, 0.5);

    let mut sonuc = Sonuc { engele_min_m: f64::INFINITY, ..Default::default() };
    let mut sapma_toplam = 0.0;
    let mut sapmalar: Vec<f64> = Vec::new();
    let mut sapma_sayi = 0usize;
    let mut t = 0.0;
    let mut adim = 0usize;
    let mut iz = String::from("t,x,y,yon,v,pwm,mod,sapma\n");
    let mut mod_ = SurusModu::Gps;
    let sinir_s = toplam_m / HIZ_MPS * 3.0 + 60.0;

    while t < sinir_s {
        let gps_var = !s.gps_kesinti.is_some_and(|(a, b)| t >= a && t < b);
        let engel_var = engel.is_some() && !s.engel_kalkis_s.is_some_and(|k| t >= k);

        // ---------------- kontrol (10 Hz)
        if adim % KONTROL_ARALIGI == 0 {
            // LiDAR güvenlik kapısı (her döngüde; taze veri)
            let mut ileri_mesafe = None;
            if let (Some(e), true) = (engel, engel_var) {
                let (dx, dy) = (e.0 - x, e.1 - y);
                let (sy, cy) = (yon.to_radians().sin(), yon.to_radians().cos());
                let ileri = dx * sy + dy * cy;
                let yanal = dx * cy - dy * sy;
                if yanal.abs() <= YARIM_GENISLIK_M + 0.05 && ileri > 0.0 {
                    ileri_mesafe = Some((ileri - ON_UC_M).max(0.0));
                }
            }
            let gate_dur = gate.update(t, true, ileri_mesafe);

            let (gps_ok, lat, lon) = if gps_var {
                let (la, lo) = duzlem.latlon(x + r.normal(s.gps_sigma), y + r.normal(s.gps_sigma));
                son_gps_t = t;
                (true, la, lo)
            } else {
                (false, 0.0, 0.0)
            };

            // Şerit kamerası: düz yolda ve şerit içindeyken güvenli
            let e = yanal_sapma(&rota_enu, (x, y));
            let (lat_g, lon_g) = duzlem.latlon(x, y);
            let (i_gercek, ..) = route_follow_step(rota, lat_g, lon_g, idx.saturating_sub(20), 400, LOOKAHEAD_M, VIRAJ_ILERI_BAKIS_M, VIRAJ_ESIK_DERECE);
            let duz_gercek = ogaca_ui_core::drive_math::route_is_straight(rota, i_gercek, VIRAJ_ILERI_BAKIS_M, VIRAJ_ESIK_DERECE);
            let (serit_ofset, serit_guven) = if s.serit_var && duz_gercek && e.abs() < 1.4 {
                ((e / 1.5 + r.normal(0.04)).clamp(-1.0, 1.0), 0.9)
            } else {
                (0.0, 0.0)
            };

            let mut gps_pwm = 1301.0;
            let mut virajda = false;
            let mut bitti = false;
            if gps_ok {
                let (yeni_idx, _xte, hedef_i, _d, duz, bitis_m) =
                    route_follow_step(rota, lat, lon, idx, ARAMA_PENCERESI, LOOKAHEAD_M, VIRAJ_ILERI_BAKIS_M, VIRAJ_ESIK_DERECE);
                idx = yeni_idx;
                virajda = !duz;
                // Konumdan yön (main.py HeadingEstimator gibi)
                match yon_ref {
                    None => yon_ref = Some((lat, lon)),
                    Some(ref_) => {
                        if haversine_m(ref_.0, ref_.1, lat, lon) >= POS_HDG_MIN_DIST_M {
                            let olculen = bearing_degrees(ref_.0, ref_.1, lat, lon);
                            kestirilen_yon = Some(match kestirilen_yon {
                                Some(k) => (k + HEADING_ALPHA * aci_farki(k, olculen)).rem_euclid(360.0),
                                None => olculen,
                            });
                            yon_ref = Some((lat, lon));
                        }
                    }
                }
                let (hl, ho) = rota[hedef_i];
                let pencere_yonu = pencere_kestirici.guncelle(lat, lon);
                // main.py varsayılanları: YON_KESTIRICI="pencere", DIREKSIYON_YONTEMI="oransal"
                let kullanilan_yon = match env::var("OGACA_SIM_YON").as_deref() {
                    Ok("gercek") => yon,
                    Ok("ussel") => kestirilen_yon.unwrap_or(yon),
                    _ => pencere_yonu.unwrap_or(yon),
                };
                gps_pwm = if env::var("OGACA_SIM_DIREKSIYON").as_deref() == Ok("pp") {
                    pure_pursuit_steering(lat, lon, kullanilan_yon, hl, ho, DINGIL_MESAFESI_M, TEKER_ACISI_MAKS_DEG, STEER_MAX_DEVIATION) as f64
                } else {
                    calculate_steering(lat, lon, kullanilan_yon, hl, ho, STEER_MAX_ANGLE, STEER_MAX_DEVIATION, STEER_DEADBAND_DEG) as f64
                };
                bitti = idx + 2 >= rota.len() - 1 && bitis_m < FINISH_DIST;
            }
            let karar = birlestir(&BirlestirmeGirdisi {
                gps_gecerli: gps_ok,
                gps_direksiyon: gps_pwm,
                virajda,
                serit_ofset,
                serit_guven,
                gps_kayip_s: if gps_ok { 0.0 } else { t - son_gps_t },
            }, &ayar);
            mod_ = karar.mod_;
            // main.py: GPS kaybı GPS_STALE_S'den kısaysa son komutla devam eder
            let kisa_kayip = !gps_ok && t - son_gps_t <= GPS_STALE_S;
            if !kisa_kayip {
                hedef_pwm = karar.direksiyon_pwm as f64;
                hedef_hiz = HIZ_MPS * karar.hiz_carpani;
            }
            if gate_dur {
                hedef_hiz = 0.0;
            }
            if bitti {
                sonuc.tamamlandi = true;
                sonuc.sure_s = t;
                break;
            }
            match mod_ {
                SurusModu::Serit => sonuc.serit_modu_s += DT * KONTROL_ARALIGI as f64,
                SurusModu::GpsSerit => sonuc.gps_serit_s += DT * KONTROL_ARALIGI as f64,
                SurusModu::Dur => sonuc.dur_modu_s += DT * KONTROL_ARALIGI as f64,
                SurusModu::Gps => {}
            }
            // main.py ilk GPS_STALE_S sn son komutla devam eder; şerit modu ondan sonra
            if !gps_var && t - son_gps_t > GPS_STALE_S + 1.0 {
                sonuc.kesintide_maks_hiz = sonuc.kesintide_maks_hiz.max(v);
            }
        }

        // ---------------- fizik
        // Gerçek aracın teker açısı kontrolcünün varsaydığından farklı olabilir (dayanıklılık testi)
        let gercek_teker_maks = env::var("OGACA_SIM_TEKER").ok().and_then(|v| v.parse::<f64>().ok()).unwrap_or(TEKER_ACISI_MAKS_DEG);
        let istenen_teker = (hedef_pwm - 1301.0) / 100.0 * gercek_teker_maks;
        teker += (istenen_teker - teker) * (DT / DIREKSIYON_ZAMAN_SABITI_S).min(1.0);
        let dv = hedef_hiz - v;
        v += dv.clamp(-FREN_MPS2 * DT, IVME_MPS2 * DT);
        v = v.max(0.0);
        yon = (yon + (v / DINGIL_MESAFESI_M * teker.to_radians().tan()).to_degrees() * DT).rem_euclid(360.0);
        x += v * yon.to_radians().sin() * DT;
        y += v * yon.to_radians().cos() * DT;

        let e = yanal_sapma(&rota_enu, (x, y));
        sapma_toplam += e.abs();
        sapmalar.push(e.abs());
        sapma_sayi += 1;
        sonuc.maks_sapma = sonuc.maks_sapma.max(e.abs());
        if let (Some(o), true) = (engel, engel_var) {
            let (dx, dy) = (o.0 - x, o.1 - y);
            let (sy, cy) = (yon.to_radians().sin(), yon.to_radians().cos());
            let ileri = dx * sy + dy * cy - ON_UC_M;
            let yanal = (dx * cy - dy * sy).abs();
            if yanal <= YARIM_GENISLIK_M && ileri > -0.5 {
                sonuc.engele_min_m = sonuc.engele_min_m.min(ileri);
                if ileri <= 0.0 {
                    sonuc.carpisma = true;
                }
            }
        }
        if !gps_var && v < 0.05 {
            sonuc.kesintide_durdu = true;
        }
        if iz_yolu.is_some() && adim % 10 == 0 {
            iz.push_str(&format!("{t:.2},{x:.3},{y:.3},{yon:.1},{v:.2},{hedef_pwm:.0},{:?},{e:.3}\n", mod_));
        }
        t += DT;
        adim += 1;
    }
    if !sonuc.tamamlandi {
        sonuc.sure_s = t;
        sonuc.notlar.push("süre doldu, rota bitmedi".into());
    }
    sonuc.ort_sapma = sapma_toplam / sapma_sayi.max(1) as f64;
    sapmalar.sort_by(f64::total_cmp);
    sonuc.p95_sapma = sapmalar.get(sapmalar.len() * 95 / 100).copied().unwrap_or(0.0);
    if let Some(yol) = iz_yolu {
        let _ = fs::create_dir_all(yol.parent().unwrap_or(Path::new(".")));
        let _ = fs::write(yol, iz);
    }
    sonuc
}

fn degerlendir(s: &Senaryo, r: &mut Sonuc) -> bool {
    let mut ok = r.tamamlandi && r.ort_sapma < 0.6 && r.p95_sapma < 1.5;
    if !r.tamamlandi {
        r.notlar.push("rota tamamlanmadı".into());
    }
    if r.ort_sapma >= 0.6 || r.p95_sapma >= 1.5 {
        r.notlar.push("sapma sınırı aşıldı (ort<0,6 m, %95<1,5 m)".to_string());
    }
    match s.beklenti {
        Beklenti::Tamamla => {}
        Beklenti::EngeldeDurVeDevam => {
            if r.carpisma || r.engele_min_m < 0.2 {
                ok = false;
                r.notlar.push(format!("engele çok yaklaştı ({:.2} m)", r.engele_min_m));
            }
        }
        Beklenti::KesintideDurVeDevam => {
            if !r.kesintide_durdu {
                ok = false;
                r.notlar.push("GPS kesintisinde durmadı".into());
            }
        }
    }
    // Kesinti virajda olursa şerit güveni sıfırdır; o zaman aracın durması doğru davranıştır
    if s.serit_var && s.gps_kesinti.is_some() && r.serit_modu_s <= 0.0 && !r.kesintide_durdu {
        ok = false;
        r.notlar.push("GPS kesintisinde ne şerit moduna geçti ne durdu".into());
    }
    if s.serit_var && s.gps_kesinti.is_some() && r.kesintide_maks_hiz > HIZ_MPS * 0.65 {
        ok = false;
        r.notlar.push(format!("şerit modunda hız yüksek ({:.2} m/s)", r.kesintide_maks_hiz));
    }
    ok
}

// ---------------------------------------------------------------- rotalar

fn proje_koku() -> PathBuf {
    let mut args = env::args().skip(1);
    while let Some(a) = args.next() {
        if a == "--kok" {
            if let Some(k) = args.next() {
                return PathBuf::from(k);
            }
        }
    }
    if let Some(k) = env::var_os("OGACA_ROOT") {
        return PathBuf::from(k);
    }
    let mut d = env::current_dir().unwrap_or_default();
    loop {
        if d.join("navigation/rotalar").is_dir() {
            return d;
        }
        if !d.pop() {
            return PathBuf::from(".");
        }
    }
}

/// Rota havuzundan A* ile uzun, virajlı bir parkur turu üretir.
fn astar_rotasi(kok: &Path) -> Option<Vec<(f64, f64)>> {
    let dizin = kok.join("navigation/rotalar");
    let mut cizgiler: Vec<Vec<(f64, f64)>> = fs::read_dir(&dizin)
        .ok()?
        .filter_map(|g| g.ok().map(|g| g.path()))
        .filter(|p| {
            let ad = p.file_name().and_then(|a| a.to_str()).unwrap_or("");
            ad.starts_with("--rota--") && ad.ends_with(".csv") && !ad.starts_with("--rota--birlesik")
        })
        .map(|p| latlon_oku(&p))
        .filter(|c| c.len() > 2)
        .collect();
    cizgiler.sort_by_key(|c| std::cmp::Reverse(c.len()));
    let yollar: Vec<Vec<GpsPoint>> = cizgiler
        .iter()
        .map(|c| c.iter().map(|&(a, b)| GpsPoint { latitude_deg: a, longitude_deg: b }).collect())
        .collect();
    let graf = RouteGraph::new(&yollar, 4.0).ok()?;
    // En uzun kayıtlı sürüşün başı → ortası → sonu (gerçek sürülmüş yollar, virajlı)
    let bas = cizgiler[0][0];
    let son = cizgiler
        .iter()
        .flatten()
        .copied()
        // Aynı sahadaki (300 m içi) en uzak nokta; havuzda başka şehir rotaları da var
        .filter(|p| haversine_m(bas.0, bas.1, p.0, p.1) < 300.0)
        .max_by(|a, b| haversine_m(bas.0, bas.1, a.0, a.1).total_cmp(&haversine_m(bas.0, bas.1, b.0, b.1)))?;
    let noktalar: Vec<GpsPoint> = [bas, son]
        .iter()
        .map(|&(a, b)| GpsPoint { latitude_deg: a, longitude_deg: b })
        .collect();
    let yol = graf.sequential_path(&noktalar)?;
    let sik = densify_route(&yol, 0.5).ok()?;
    Some(sik.into_iter().map(|p| (p.latitude_deg, p.longitude_deg)).collect())
}

fn main() {
    let kok = proje_koku();
    let iz = env::args().any(|a| a == "--iz");
    let mut rotalar: Vec<(String, Vec<(f64, f64)>)> = Vec::new();
    let hedef = latlon_oku(&kok.join("navigation/gps_log.csv"));
    if hedef.len() > 10 {
        rotalar.push(("gps_log.csv".into(), hedef));
    }
    if let Some(r) = astar_rotasi(&kok) {
        rotalar.push(("A* parkur turu".into(), r));
    }
    if rotalar.is_empty() {
        eprintln!("Rota bulunamadı: {}", kok.join("navigation").display());
        std::process::exit(2);
    }

    let senaryolar = vec![
        Senaryo { ad: "Yalnız GPS (RTK)", serit_var: false, gps_kesinti: None, engel_m: None, engel_kalkis_s: None, gps_sigma: 0.03, beklenti: Beklenti::Tamamla },
        Senaryo { ad: "GPS + şerit", serit_var: true, gps_kesinti: None, engel_m: None, engel_kalkis_s: None, gps_sigma: 0.03, beklenti: Beklenti::Tamamla },
        Senaryo { ad: "Gürültülü GPS (RTK float) + şerit", serit_var: true, gps_kesinti: None, engel_m: None, engel_kalkis_s: None, gps_sigma: 0.25, beklenti: Beklenti::Tamamla },
        Senaryo { ad: "GPS kesintisi 6 sn, şerit var", serit_var: true, gps_kesinti: Some((12.0, 18.0)), engel_m: None, engel_kalkis_s: None, gps_sigma: 0.03, beklenti: Beklenti::Tamamla },
        Senaryo { ad: "GPS kesintisi 12 sn, şerit yok", serit_var: false, gps_kesinti: Some((12.0, 24.0)), engel_m: None, engel_kalkis_s: None, gps_sigma: 0.03, beklenti: Beklenti::KesintideDurVeDevam },
        Senaryo { ad: "Yolda engel (kalkınca devam)", serit_var: true, gps_kesinti: None, engel_m: Some(25.0), engel_kalkis_s: Some(45.0), gps_sigma: 0.03, beklenti: Beklenti::EngeldeDurVeDevam },
    ];

    println!("OGACA sürüş simülasyonu · proje: {}\n", kok.display());
    let mut hepsi_gecti = true;
    for (rota_adi, rota) in &rotalar {
        let uzunluk: f64 = rota.windows(2).map(|w| haversine_m(w[0].0, w[0].1, w[1].0, w[1].1)).sum();
        println!("Rota: {rota_adi} · {} nokta · {:.0} m", rota.len(), uzunluk);
        println!("  {:<36} {:>7} {:>8} {:>8} {:>8} {:>9}  sonuç", "senaryo", "süre", "ort.sap", "%95", "şerit", "engel");
        for s in &senaryolar {
            let iz_yolu = iz.then(|| kok.join("rust/target/sim").join(format!("{}_{}.csv",
                rota_adi.replace([' ', '*', '.'], "_"), s.ad.replace([' ', ',', '(', ')', '+'], "_"))));
            let mut r = calistir(rota, s, iz_yolu.as_deref());
            let gecti = degerlendir(s, &mut r);
            hepsi_gecti &= gecti;
            let engel = if s.engel_m.is_some() { format!("{:.2} m", r.engele_min_m) } else { "-".into() };
            println!(
                "  {:<36} {:>6.1}s {:>7.2}m {:>7.2}m {:>7.1}s {:>9}  {}{}",
                s.ad, r.sure_s, r.ort_sapma, r.p95_sapma, r.serit_modu_s + r.gps_serit_s, engel,
                if gecti { "GEÇTİ" } else { "KALDI" },
                if r.notlar.is_empty() { String::new() } else { format!(" ({})", r.notlar.join("; ")) }
            );
        }
        println!();
    }
    if iz {
        println!("İzler: {}", kok.join("rust/target/sim").display());
    }
    println!("{}", if hepsi_gecti { "TÜM SENARYOLAR GEÇTİ" } else { "BAZI SENARYOLAR KALDI" });
    std::process::exit(if hepsi_gecti { 0 } else { 1 });
}
