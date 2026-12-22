//! Araç ekranındaki "Ayarlar" kartı: araç ölçüleri, dönüş, Nav2 engelden kaçış ve durdurma
//! mesafeleri tek yerden okunur/yazılır.
//!
//! Her ayar birden çok dosyaya yazılabilir; böylece aynı ölçü (ör. araç genişliği) Nav2
//! footprint'i, kaçınma denetçisi ve güvenlik kapısında birbirinden kopmaz:
//! - `src/nav2_dry_run/config/nav2_params.yaml`
//! - `src/nav2_dry_run/config/auto_avoidance.yaml`
//! - `src/nav2_dry_run/config/guvenlik.yaml`
//! - `navigation/ogaca_ayarlar.env` (ZED durma mesafesi ve yalnız hesapta kullanılan değerler;
//!   servisler başlarken bu dosyayı ortam değişkeni olarak yükler)

use std::collections::HashMap;
use std::fs;
use std::path::Path;

use crate::js;
use crate::json::Json;
use crate::rota::atomik_yaz;

const NAV2: &str = "src/nav2_dry_run/config/nav2_params.yaml";
const KACINMA: &str = "src/nav2_dry_run/config/auto_avoidance.yaml";
const GUVENLIK: &str = "src/nav2_dry_run/config/guvenlik.yaml";
pub const ORTAM: &str = "navigation/ogaca_ayarlar.env";

#[derive(Clone, Copy)]
enum Hedef {
    /// YAML anahtarı; dosyadaki tüm geçtiği yerlere `değer × çarpan` yazılır.
    Yaml { dosya: &'static str, anahtar: &'static str, carpan: f64 },
    /// Nav2 footprint dörtgeninin bir kenarı (nav2_params.yaml'daki tüm footprint satırları).
    Footprint(Kenar),
    /// navigation/ogaca_ayarlar.env içindeki `export AD=değer`.
    Ortam(&'static str),
}

#[derive(Clone, Copy)]
enum Kenar {
    On,
    Arka,
    YarimGenislik,
}

struct Ayar {
    anahtar: &'static str,
    grup: &'static str,
    etiket: &'static str,
    birim: &'static str,
    min: f64,
    max: f64,
    adim: f64,
    varsayilan: f64,
    aciklama: &'static str,
    hedefler: &'static [Hedef],
}

const AYARLAR: &[Ayar] = &[
    // ---------------------------------------------------------------- araç ölçüleri
    Ayar { anahtar: "arac_on_m", grup: "Araç ölçüleri", etiket: "LiDAR'dan ön tampona", birim: "m", min: 0.0, max: 3.0, adim: 0.01, varsayilan: 0.44,
        aciklama: "Nav2 tabanı LiDAR'ın tam altında; ön tampon bu kadar önde.",
        hedefler: &[Hedef::Footprint(Kenar::On), Hedef::Yaml { dosya: KACINMA, anahtar: "front_x_m", carpan: 1.0 }] },
    Ayar { anahtar: "arac_arka_m", grup: "Araç ölçüleri", etiket: "LiDAR'dan arka tampona", birim: "m", min: 0.2, max: 5.0, adim: 0.01, varsayilan: 2.06,
        aciklama: "Arka tamponun LiDAR'a uzaklığı.",
        hedefler: &[Hedef::Footprint(Kenar::Arka), Hedef::Yaml { dosya: KACINMA, anahtar: "rear_x_m", carpan: -1.0 }] },
    Ayar { anahtar: "arac_genislik_m", grup: "Araç ölçüleri", etiket: "Araç genişliği", birim: "m", min: 0.4, max: 3.0, adim: 0.01, varsayilan: 1.24,
        aciklama: "Nav2 footprint, kaçınma denetçisi ve LiDAR güvenlik kapısı birlikte güncellenir.",
        hedefler: &[Hedef::Footprint(Kenar::YarimGenislik),
            Hedef::Yaml { dosya: KACINMA, anahtar: "half_width_m", carpan: 0.5 },
            Hedef::Yaml { dosya: GUVENLIK, anahtar: "half_width_m", carpan: 0.5 }] },
    Ayar { anahtar: "dingil_m", grup: "Araç ölçüleri", etiket: "Dingil mesafesi", birim: "m", min: 0.5, max: 4.0, adim: 0.01, varsayilan: 1.57,
        aciklama: "Ön ve arka teker merkezleri arası. Kaçınma denetçisi dönüş yayını bununla öngörür.",
        hedefler: &[Hedef::Yaml { dosya: KACINMA, anahtar: "wheelbase_m", carpan: 1.0 }] },
    Ayar { anahtar: "teker_acisi_deg", grup: "Araç ölçüleri", etiket: "En büyük teker açısı (±100 PWM)", birim: "°", min: 5.0, max: 60.0, adim: 0.5, varsayilan: 28.0,
        aciklama: "Araçta ölçülmeli. Gerçek dönüş yarıçapı hesabında kullanılır (4 teker direksiyon).",
        hedefler: &[Hedef::Ortam("OGACA_TEKER_ACISI_DEG")] },
    // ---------------------------------------------------------------- dönüş ve hız
    Ayar { anahtar: "minimum_turning_radius", grup: "Dönüş ve hız", etiket: "Nav2 en küçük dönüş yarıçapı", birim: "m", min: 0.3, max: 15.0, adim: 0.05, varsayilan: 1.8,
        aciklama: "Planlayıcı bundan dar dönüş çizmez. Aracın gerçek yarıçapından küçükse çizilen rota sürülemez.",
        hedefler: &[Hedef::Yaml { dosya: NAV2, anahtar: "minimum_turning_radius", carpan: 1.0 }] },
    Ayar { anahtar: "surus_hizi_mps", grup: "Dönüş ve hız", etiket: "GPS sürüş hızı (SN0600)", birim: "m/s", min: 0.1, max: 6.0, adim: 0.05, varsayilan: 1.2,
        aciklama: "Aracın rota takibindeki gerçek hızı. Yalnız mesafe hesabı için; komutu değiştirmez.",
        hedefler: &[Hedef::Ortam("OGACA_SURUS_HIZI_MPS")] },
    Ayar { anahtar: "desired_linear_vel", grup: "Dönüş ve hız", etiket: "Nav2 kaçış hızı", birim: "m/s", min: 0.05, max: 3.0, adim: 0.05, varsayilan: 0.5,
        aciklama: "Nav2 denetleyicisinin hedef hızı.",
        hedefler: &[Hedef::Yaml { dosya: NAV2, anahtar: "desired_linear_vel", carpan: 1.0 }] },
    Ayar { anahtar: "lookahead_dist", grup: "Dönüş ve hız", etiket: "Nav2 ileri bakış", birim: "m", min: 0.2, max: 10.0, adim: 0.1, varsayilan: 2.5,
        aciklama: "Nav2 yol takibinin ileri bakış mesafesi.",
        hedefler: &[Hedef::Yaml { dosya: NAV2, anahtar: "lookahead_dist", carpan: 1.0 }] },
    // ---------------------------------------------------------------- engelden kaçış
    Ayar { anahtar: "collision_horizon_m", grup: "Nav2 engelden kaçış", etiket: "Kaçış tetik mesafesi", birim: "m", min: 1.0, max: 30.0, adim: 0.1, varsayilan: 6.0,
        aciklama: "Öngörülen yol üstünde bu mesafede engel görülünce kaçış rotası aranır (ekrandaki Nav2 çizgisi).",
        hedefler: &[Hedef::Yaml { dosya: KACINMA, anahtar: "collision_horizon_m", carpan: 1.0 }] },
    Ayar { anahtar: "collision_padding_m", grup: "Nav2 engelden kaçış", etiket: "Çarpışma payı", birim: "m", min: 0.0, max: 3.0, adim: 0.05, varsayilan: 0.6,
        aciklama: "Araç gövdesinin çevresine eklenen pay; engel bu payın içindeyse tetiklenir.",
        hedefler: &[Hedef::Yaml { dosya: KACINMA, anahtar: "collision_padding_m", carpan: 1.0 }] },
    Ayar { anahtar: "footprint_padding", grup: "Nav2 engelden kaçış", etiket: "Nav2 gövde payı", birim: "m", min: 0.0, max: 1.5, adim: 0.01, varsayilan: 0.2,
        aciklama: "Planlayıcının araç gövdesine eklediği pay (genel ve yerel harita).",
        hedefler: &[Hedef::Yaml { dosya: NAV2, anahtar: "footprint_padding", carpan: 1.0 }] },
    Ayar { anahtar: "inflation_radius", grup: "Nav2 engelden kaçış", etiket: "Engel şişirme yarıçapı", birim: "m", min: 0.05, max: 6.0, adim: 0.05, varsayilan: 2.4,
        aciklama: "Engelin çevresinde planlayıcının kaçındığı (maliyeti artan) bölge.",
        hedefler: &[Hedef::Yaml { dosya: NAV2, anahtar: "inflation_radius", carpan: 1.0 }] },
    Ayar { anahtar: "goal_min_forward_m", grup: "Nav2 engelden kaçış", etiket: "Kaçış hedefi en az", birim: "m", min: 0.5, max: 40.0, adim: 0.5, varsayilan: 5.0,
        aciklama: "Kaçış rotasının hedefi araçtan en az bu kadar ileride seçilir.",
        hedefler: &[Hedef::Yaml { dosya: KACINMA, anahtar: "goal_min_forward_m", carpan: 1.0 }] },
    Ayar { anahtar: "max_goal_forward_m", grup: "Nav2 engelden kaçış", etiket: "Kaçış hedefi en çok", birim: "m", min: 1.0, max: 60.0, adim: 0.5, varsayilan: 16.0,
        aciklama: "Kaçış rotasının hedefi araçtan en çok bu kadar ileride seçilir.",
        hedefler: &[Hedef::Yaml { dosya: KACINMA, anahtar: "max_goal_forward_m", carpan: 1.0 }] },
    // ---------------------------------------------------------------- durdurma
    Ayar { anahtar: "zed_durma_m", grup: "Engelde durma", etiket: "ZED durma mesafesi", birim: "m", min: 0.3, max: 6.0, adim: 0.1, varsayilan: 1.5,
        aciklama: "ZED kamerası bu mesafeden yakın engel görürse araç durur (ekrandaki ZED çizgisi).",
        hedefler: &[Hedef::Ortam("OGACA_ZED_DURMA_M")] },
    Ayar { anahtar: "guvenlik_ufuk_m", grup: "Engelde durma", etiket: "LiDAR güvenlik kapısı ufku", birim: "m", min: 0.5, max: 20.0, adim: 0.1, varsayilan: 5.0,
        aciklama: "LiDAR güvenlik kapısının baktığı koridor uzunluğu (kapı varsayılan olarak kapalı).",
        hedefler: &[Hedef::Yaml { dosya: GUVENLIK, anahtar: "horizon_m", carpan: 1.0 }] },
];

// ---------------------------------------------------------------- dosya okuma/yazma

/// `anahtar: değer` satırında değerin konumu (girinti ve yorum korunur).
fn yaml_deger(satir: &str, anahtar: &str) -> Option<(usize, usize)> {
    let girinti = satir.len() - satir.trim_start().len();
    let kalan = satir[girinti..].strip_prefix(anahtar)?.strip_prefix(':')?;
    let bosluk = kalan.len() - kalan.trim_start().len();
    let bas = girinti + anahtar.len() + 1 + bosluk;
    let uzunluk = satir[bas..].find(|c: char| c.is_whitespace() || c == '#').unwrap_or(satir.len() - bas);
    (uzunluk > 0).then_some((bas, bas + uzunluk))
}

fn yaml_oku(metin: &str, anahtar: &str) -> Option<f64> {
    metin.lines().find_map(|s| yaml_deger(s, anahtar).and_then(|(a, b)| s[a..b].parse().ok()))
}

/// footprint: '[[x, y], ...]' → (ön, arka, yarım genişlik)
fn footprint_oku(metin: &str) -> Option<(f64, f64, f64)> {
    let satir = metin.lines().find(|s| s.trim_start().starts_with("footprint:"))?;
    let sayilar: Vec<f64> = satir
        .split(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-'))
        .filter_map(|p| p.parse().ok())
        .collect();
    if sayilar.len() < 6 || sayilar.len() % 2 != 0 {
        return None;
    }
    let xs = sayilar.iter().step_by(2);
    let ys = sayilar.iter().skip(1).step_by(2);
    let on = xs.clone().cloned().fold(f64::NEG_INFINITY, f64::max);
    let arka = -xs.cloned().fold(f64::INFINITY, f64::min);
    let yari = ys.map(|y| y.abs()).fold(0.0, f64::max);
    Some((on, arka, yari))
}

fn footprint_metni(on: f64, arka: f64, yari: f64) -> String {
    let s = |x: f64| {
        let t = format!("{x:.3}");
        let t = t.trim_end_matches('0').trim_end_matches('.').to_owned();
        if t == "-0" { "0".to_owned() } else { t }
    };
    format!("'[[{}, {}], [{}, {}], [{}, {}], [{}, {}]]'", s(on), s(yari), s(on), s(-yari), s(-arka), s(-yari), s(-arka), s(yari))
}

fn ortam_oku(kok: &Path) -> HashMap<String, f64> {
    fs::read_to_string(kok.join(ORTAM))
        .unwrap_or_default()
        .lines()
        .filter_map(|s| {
            let s = s.trim().strip_prefix("export ").unwrap_or(s.trim());
            let (a, d) = s.split_once('=')?;
            Some((a.trim().to_owned(), d.trim().trim_matches('"').parse().ok()?))
        })
        .collect()
}

/// Ayar dosyası değerleri (ortam değişkeni adıyla). Ekran, ZED eşiği gibi değerleri buradan okur.
pub fn ortam_degeri(kok: &Path, ad: &str) -> Option<f64> {
    ortam_oku(kok).get(ad).copied()
}

/// Tüm ayarların şu anki değerleri (dosyada yoksa varsayılan).
fn degerler(kok: &Path) -> HashMap<&'static str, f64> {
    let oku = |d: &str| fs::read_to_string(kok.join(d)).unwrap_or_default();
    let (nav2, kacinma, guvenlik) = (oku(NAV2), oku(KACINMA), oku(GUVENLIK));
    let ortam = ortam_oku(kok);
    let fp = footprint_oku(&nav2);
    AYARLAR
        .iter()
        .map(|a| {
            let deger = a.hedefler.first().and_then(|h| match *h {
                Hedef::Yaml { dosya, anahtar, carpan } => {
                    let metin = match dosya { NAV2 => &nav2, KACINMA => &kacinma, _ => &guvenlik };
                    yaml_oku(metin, anahtar).map(|d| d / carpan)
                }
                Hedef::Footprint(k) => fp.map(|(on, arka, yari)| match k {
                    Kenar::On => on,
                    Kenar::Arka => arka,
                    Kenar::YarimGenislik => yari * 2.0,
                }),
                Hedef::Ortam(ad) => ortam.get(ad).copied(),
            });
            (a.anahtar, deger.filter(|d| d.is_finite()).unwrap_or(a.varsayilan))
        })
        .collect()
}

// ---------------------------------------------------------------- hesap

/// Ayarlardan türetilen değerler: gerçek dönüş yarıçapı, Nav2 ile kaçmak için gereken mesafe,
/// ZED ile durmak için gereken mesafe. Her satır (etiket, değer metni, durum: iyi/uyari/tehlike).
pub fn hesap(d: &HashMap<&str, f64>) -> Vec<(String, String, &'static str)> {
    let g = |k: &str| d.get(k).copied().unwrap_or(0.0);
    let (on, arka, genislik) = (g("arac_on_m"), g("arac_arka_m"), g("arac_genislik_m"));
    let (dingil, teker) = (g("dingil_m"), g("teker_acisi_deg"));
    let (r_nav2, hiz) = (g("minimum_turning_radius"), g("surus_hizi_mps"));
    let mut satirlar = Vec::new();

    satirlar.push(("Araç boyu × genişliği".into(), format!("{:.2} × {:.2} m", on + arka, genislik), "iyi"));

    // 4 teker direksiyon (arka ön'ün aynası): R = L / (2·tan δ)
    let tan = teker.to_radians().tan();
    let r_gercek = if tan > 1e-6 { dingil / (2.0 * tan) } else { f64::INFINITY };
    satirlar.push((
        "Aracın gerçek en küçük dönüş yarıçapı".into(),
        format!("{r_gercek:.2} m"),
        "iyi",
    ));
    satirlar.push(if r_nav2 + 1e-9 >= r_gercek {
        ("Nav2 dönüş yarıçapı".into(), format!("{r_nav2:.2} m ≥ {r_gercek:.2} m: çizilen rotalar sürülebilir"), "iyi")
    } else {
        ("Nav2 dönüş yarıçapı".into(), format!("{r_nav2:.2} m < {r_gercek:.2} m: araç bu dar dönüşleri yapamaz!"), "tehlike")
    });

    // Kaçış: engeli yana geçmek için gereken yanal kayma; varsayılan engel yarı genişliği 0,25 m
    const ENGEL_YARI_M: f64 = 0.25;
    let kayma = genislik / 2.0 + g("footprint_padding") + ENGEL_YARI_M;
    let r = r_nav2.max(r_gercek);
    // İki ters yay (S manevrası) ile `kayma` kadar yana geçmek için gereken ileri mesafe
    let manevra = if kayma < 2.0 * r { 2.0 * (r * kayma - kayma * kayma / 4.0).max(0.0).sqrt() } else { 2.0 * r + (kayma - 2.0 * r) };
    // Tepki: tetik onayı 0,2 sn + duruş/planlama ~1,5 sn (auto_avoidance trigger_confirm_s, stop_before_nav_delay_s, planlayıcı)
    let tepki = hiz * 1.7;
    let gereken = on + tepki + manevra;
    let tetik = g("collision_horizon_m");
    satirlar.push((
        "Nav2 ile kaçmak için gereken".into(),
        format!("≈ {gereken:.1} m (tepki {tepki:.1} + manevra {manevra:.1} + ön {on:.2}; yana {kayma:.2} m geçiş)"),
        "iyi",
    ));
    satirlar.push(if tetik >= gereken * 1.2 {
        ("Kaçış tetik mesafesi".into(), format!("{tetik:.1} m: yeterli"), "iyi")
    } else if tetik >= gereken {
        ("Kaçış tetik mesafesi".into(), format!("{tetik:.1} m: sınırda (en az {:.1} m önerilir)", gereken * 1.2), "uyari")
    } else {
        ("Kaçış tetik mesafesi".into(), format!("{tetik:.1} m: YETERSİZ, en az {:.1} m olmalı", gereken * 1.2), "tehlike")
    });

    // ZED ile durma: 0,3 sn algılama/komut gecikmesi + 1,5 m/s² frenleme
    let zed = g("zed_durma_m");
    let durma = hiz * 0.3 + hiz * hiz / (2.0 * 1.5);
    satirlar.push(if zed >= durma + 0.3 {
        ("ZED durma mesafesi".into(), format!("{zed:.1} m: yeterli (durma yolu ≈ {durma:.1} m)"), "iyi")
    } else {
        ("ZED durma mesafesi".into(), format!("{zed:.1} m: KISA, durma yolu ≈ {durma:.1} m; en az {:.1} m", durma + 0.3), "tehlike")
    });
    satirlar
}

fn hesap_json(d: &HashMap<&str, f64>) -> String {
    let s: Vec<String> = hesap(d)
        .iter()
        .map(|(e, m, durum)| format!("{{\"etiket\":{},\"metin\":{},\"durum\":\"{durum}\"}}", js(e), js(m)))
        .collect();
    format!("[{}]", s.join(","))
}

pub fn oku_json(kok: &Path) -> String {
    let d = degerler(kok);
    let mut gruplar: Vec<(&str, Vec<String>)> = Vec::new();
    for a in AYARLAR {
        let oge = format!(
            "{{\"anahtar\":{},\"etiket\":{},\"birim\":{},\"min\":{},\"max\":{},\"adim\":{},\"deger\":{},\"aciklama\":{}}}",
            js(a.anahtar), js(a.etiket), js(a.birim), a.min, a.max, a.adim, d[a.anahtar], js(a.aciklama)
        );
        match gruplar.iter_mut().find(|(g, _)| *g == a.grup) {
            Some((_, l)) => l.push(oge),
            None => gruplar.push((a.grup, vec![oge])),
        }
    }
    let g: Vec<String> = gruplar
        .iter()
        .map(|(ad, l)| format!("{{\"ad\":{},\"ayarlar\":[{}]}}", js(ad), l.join(",")))
        .collect();
    format!("{{\"gruplar\":[{}],\"hesap\":{}}}", g.join(","), hesap_json(&d))
}

/// Gövdedeki değerleri doğrular ve mevcut değerlerle birleştirir.
fn birlestir(kok: &Path, govde: &Json) -> Result<HashMap<&'static str, f64>, String> {
    let mut d = degerler(kok);
    for a in AYARLAR {
        let Some(v) = govde.al(a.anahtar).and_then(Json::sayi) else { continue };
        if !(a.min..=a.max).contains(&v) {
            return Err(format!("{}: {}–{} {} arasında olmalı.", a.etiket, a.min, a.max, a.birim));
        }
        d.insert(a.anahtar, v);
    }
    if d["goal_min_forward_m"] > d["max_goal_forward_m"] {
        return Err("Kaçış hedefi en az, en çoktan büyük olamaz.".into());
    }
    Ok(d)
}

/// Kaydetmeden önizleme: gönderilen değerlerle hesap.
pub fn hesap_onizle(kok: &Path, govde: &Json) -> Result<String, String> {
    Ok(hesap_json(&birlestir(kok, govde)?))
}

pub fn kaydet(kok: &Path, govde: &Json) -> Result<String, String> {
    let d = birlestir(kok, govde)?;
    let mut dosyalar: HashMap<&str, String> = HashMap::new();
    for dosya in [NAV2, KACINMA, GUVENLIK] {
        let yol = kok.join(dosya);
        dosyalar.insert(dosya, fs::read_to_string(&yol).map_err(|e| format!("{dosya} okunamadı: {e}"))?);
    }
    let mut ortam: Vec<(String, f64)> = Vec::new();
    let degistir = |metin: &mut String, anahtar: &str, deger: String| {
        let son_satir = metin.ends_with('\n');
        let mut satirlar: Vec<String> = metin.lines().map(str::to_owned).collect();
        for s in satirlar.iter_mut() {
            if let Some((a, b)) = yaml_deger(s, anahtar) {
                *s = format!("{}{deger}{}", &s[..a], &s[b..]);
            }
        }
        *metin = satirlar.join("\n");
        if son_satir {
            metin.push('\n');
        }
    };
    let sayi = |v: f64| {
        let t = format!("{v:.3}");
        t.trim_end_matches('0').trim_end_matches('.').to_owned()
    };
    for a in AYARLAR {
        let v = d[a.anahtar];
        for h in a.hedefler {
            match *h {
                Hedef::Yaml { dosya, anahtar, carpan } => {
                    let metin = dosyalar.get_mut(dosya).ok_or("dosya")?;
                    degistir(metin, anahtar, sayi(v * carpan));
                }
                Hedef::Footprint(_) => {}
                Hedef::Ortam(ad) => ortam.push((ad.to_owned(), v)),
            }
        }
    }
    // footprint değeri boşluk içerir ('[[x, y], ...]'): satırın tamamı yeniden yazılır
    let fp = footprint_metni(d["arac_on_m"], d["arac_arka_m"], d["arac_genislik_m"] / 2.0);
    let nav2 = dosyalar.get_mut(NAV2).ok_or("dosya")?;
    let son_satir = nav2.ends_with('\n');
    let mut satirlar: Vec<String> = nav2.lines().map(str::to_owned).collect();
    for s in satirlar.iter_mut() {
        let govde = s.trim_start();
        if govde.starts_with("footprint:") {
            let girinti = s.len() - govde.len();
            *s = format!("{}footprint: {fp}", &s[..girinti]);
        }
    }
    *nav2 = satirlar.join("\n");
    if son_satir {
        nav2.push('\n');
    }
    for (dosya, metin) in &dosyalar {
        atomik_yaz(&kok.join(dosya), metin)?;
    }
    let mut env = String::from("# OGACA araç ekranı Ayarlar kartı yazar; servisler başlarken yüklenir.\n");
    for (ad, v) in ortam {
        env.push_str(&format!("export {ad}={}\n", sayi(v)));
    }
    atomik_yaz(&kok.join(ORTAM), &env)?;
    Ok(oku_json(kok))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gecici_kok(ad: &str) -> std::path::PathBuf {
        let kok = std::env::temp_dir().join(format!("ogaca_ayar_{ad}_{}", std::process::id()));
        let _ = fs::remove_dir_all(&kok);
        fs::create_dir_all(kok.join("src/nav2_dry_run/config")).unwrap();
        fs::create_dir_all(kok.join("navigation")).unwrap();
        fs::write(kok.join(NAV2), "a:\n  ros__parameters:\n    minimum_turning_radius: 1.8\n    footprint: '[[0.44, 0.62], [0.44, -0.62], [-2.06, -0.62], [-2.06, 0.62]]'\n    footprint_padding: 0.15\nb:\n    footprint: '[[0.44, 0.62], [0.44, -0.62], [-2.06, -0.62], [-2.06, 0.62]]'\n    footprint_padding: 0.20  # yerel\n    inflation_radius: 2.4\n").unwrap();
        fs::write(kok.join(KACINMA), "x:\n    front_x_m: 0.44\n    rear_x_m: -2.06\n    half_width_m: 0.62\n    wheelbase_m: 1.74\n    collision_horizon_m: 6.0\n").unwrap();
        fs::write(kok.join(GUVENLIK), "g:\n    half_width_m: 0.62\n    horizon_m: 5.0\n").unwrap();
        kok
    }

    #[test]
    fn yaml_degeri_yorum_korunarak_bulunur() {
        let s = "    desired_linear_vel: 0.5   # m/s";
        let (a, b) = yaml_deger(s, "desired_linear_vel").unwrap();
        assert_eq!(&s[a..b], "0.5");
        assert!(yaml_deger("    desired_linear_vel_max: 1.0", "desired_linear_vel").is_none());
    }

    #[test]
    fn okunan_degerler_dosyalardan_gelir() {
        let kok = gecici_kok("oku");
        let d = degerler(&kok);
        assert_eq!(d["arac_on_m"], 0.44);
        assert_eq!(d["arac_arka_m"], 2.06);
        assert_eq!(d["arac_genislik_m"], 1.24);
        assert_eq!(d["dingil_m"], 1.74);
        assert_eq!(d["footprint_padding"], 0.15);
        assert_eq!(d["zed_durma_m"], 1.5, "ortam dosyası yok: varsayılan");
        let _ = fs::remove_dir_all(&kok);
    }

    #[test]
    fn kaydet_tum_dosyalara_tutarli_yazar() {
        let kok = gecici_kok("yaz");
        let govde = crate::json::coz(r#"{"arac_genislik_m":1.4,"arac_arka_m":2.2,"footprint_padding":0.25,"zed_durma_m":2.0}"#).unwrap();
        kaydet(&kok, &govde).unwrap();
        let nav2 = fs::read_to_string(kok.join(NAV2)).unwrap();
        assert_eq!(nav2.matches("    footprint: '[[0.44, 0.7], [0.44, -0.7], [-2.2, -0.7], [-2.2, 0.7]]'\n").count(), 2, "{nav2}");
        assert_eq!(nav2.matches("footprint_padding: 0.25").count(), 2);
        assert!(nav2.contains("0.25  # yerel"), "yorum korunmalı");
        let kac = fs::read_to_string(kok.join(KACINMA)).unwrap();
        assert!(kac.contains("half_width_m: 0.7") && kac.contains("rear_x_m: -2.2"), "{kac}");
        assert!(fs::read_to_string(kok.join(GUVENLIK)).unwrap().contains("half_width_m: 0.7"));
        assert_eq!(ortam_degeri(&kok, "OGACA_ZED_DURMA_M"), Some(2.0));
        let d = degerler(&kok);
        assert_eq!(d["arac_genislik_m"], 1.4);
        assert_eq!(d["zed_durma_m"], 2.0);
        let _ = fs::remove_dir_all(&kok);
    }

    #[test]
    fn sinir_disi_deger_reddedilir() {
        let kok = gecici_kok("red");
        let govde = crate::json::coz(r#"{"arac_genislik_m":9}"#).unwrap();
        assert!(kaydet(&kok, &govde).is_err());
        let govde = crate::json::coz(r#"{"goal_min_forward_m":20,"max_goal_forward_m":10}"#).unwrap();
        assert!(kaydet(&kok, &govde).is_err());
        let _ = fs::remove_dir_all(&kok);
    }

    #[test]
    fn kacis_hesabi_mantikli() {
        let d: HashMap<&str, f64> = [
            ("arac_on_m", 0.44), ("arac_arka_m", 2.06), ("arac_genislik_m", 1.24), ("dingil_m", 1.57),
            ("teker_acisi_deg", 28.0), ("minimum_turning_radius", 1.8), ("surus_hizi_mps", 1.2),
            ("footprint_padding", 0.2), ("collision_horizon_m", 6.0), ("zed_durma_m", 1.5),
        ].into_iter().collect();
        let h = hesap(&d);
        // 4WS yarıçap: 1.57 / (2·tan 28°) ≈ 1.48 m; Nav2 1.8 m → sürülebilir
        assert!(h[1].1.starts_with("1.48"), "{:?}", h[1]);
        assert_eq!(h[2].2, "iyi");
        // gereken ≈ 0.44 + 2.04 + 2·sqrt(1.8·1.07 − 1.07²/4) ≈ 5.2 m → 6 m sınırda
        assert!(h[3].1.contains("≈ 5."), "{:?}", h[3]);
        assert_eq!(h[4].2, "uyari", "{:?}", h[4]);
        // Dar Nav2 yarıçapı → tehlike
        let mut d2 = d.clone();
        d2.insert("minimum_turning_radius", 1.0);
        assert_eq!(hesap(&d2)[2].2, "tehlike");
    }
}
