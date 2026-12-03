//! Rota işleri: A* planlama, anlık yeniden rotalama, sıradaki manevra,
//! rota davranışları (bekleme/aksiyon noktaları) ve Nav2 sürüş ayarları.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{SystemTime, UNIX_EPOCH};

use ogaca_ui_core::{densify_route, distance_m, GpsPoint, RouteGraph};

use crate::json::Json;
use crate::{js, latlon_oku};

/// Rota havuzundaki çizgiler birbirine bu mesafeden yakınsa bağlanır (eski arayüzle aynı).
const BAGLANTI_M: f64 = 4.0;
/// Haritada seçilen nokta yol ağına en çok bu kadar uzak olabilir.
const YAKALAMA_M: f64 = 40.0;
/// Araç hedef rotadan bu kadar uzaklaşınca yeniden rota hesaplanır.
const SAPMA_ESIGI_M: f64 = 4.0;
/// Yeniden rota, hedef rotaya bu kadar ileride bağlanır.
const KATILMA_ILERI_M: f64 = 15.0;

pub const AKSIYON_TURLERI: &[&str] = &["engel_ac", "engel_kapat", "lidar_ac", "lidar_kapat", "geri_vites", "ileri_vites"];

fn nokta(p: (f64, f64)) -> GpsPoint {
    GpsPoint { latitude_deg: p.0, longitude_deg: p.1 }
}

fn cift(p: GpsPoint) -> (f64, f64) {
    (p.latitude_deg, p.longitude_deg)
}

pub fn mesafe(a: (f64, f64), b: (f64, f64)) -> f64 {
    distance_m(nokta(a), nokta(b))
}

/// Kuzeyden saat yönünde pusula açısı (derece).
fn yon(a: (f64, f64), b: (f64, f64)) -> f64 {
    let k = a.0.to_radians().cos();
    ((b.1 - a.1) * k).atan2(b.0 - a.0).to_degrees().rem_euclid(360.0)
}

fn aci_farki(a: f64, b: f64) -> f64 {
    (b - a + 540.0).rem_euclid(360.0) - 180.0
}

// ---------------------------------------------------------------- yol ağı

/// navigation/rotalar/--rota--*.csv havuzu (birlesik hariç) ve ondan kurulan A* grafiği.
pub struct YolAgi {
    pub cizgiler: Vec<Vec<(f64, f64)>>,
    graf: RouteGraph,
}

impl YolAgi {
    pub fn kur(kok: &Path) -> Result<Self, String> {
        let dizin = kok.join("navigation/rotalar");
        let mut adlar: Vec<PathBuf> = fs::read_dir(&dizin)
            .map_err(|e| format!("{} okunamadı: {e}", dizin.display()))?
            .filter_map(|g| g.ok().map(|g| g.path()))
            .filter(|p| {
                let ad = p.file_name().and_then(|a| a.to_str()).unwrap_or("");
                ad.starts_with("--rota--") && ad.ends_with(".csv") && !ad.starts_with("--rota--birlesik")
            })
            .collect();
        adlar.sort();
        let cizgiler: Vec<Vec<(f64, f64)>> = adlar.iter().map(|p| latlon_oku(p)).filter(|c| c.len() >= 2).collect();
        if cizgiler.is_empty() {
            return Err("navigation/rotalar içinde kullanılabilir --rota-- dosyası yok".into());
        }
        let yollar: Vec<Vec<GpsPoint>> = cizgiler.iter().map(|c| c.iter().copied().map(nokta).collect()).collect();
        let graf = RouteGraph::new(&yollar, BAGLANTI_M).map_err(|e| e.to_string())?;
        Ok(Self { cizgiler, graf })
    }

    pub fn cizgiler_json(&self) -> String {
        let parcalar: Vec<String> = self.cizgiler.iter().map(|c| crate::js_noktalar(c)).collect();
        format!("{{\"cizgiler\":[{}]}}", parcalar.join(","))
    }

    /// Seçilen noktaları yola yapıştırır ve sırayla A* ile birleştirir (0,5 m sıklıkta).
    /// Hata olursa (mesaj, sorunlu_nokta_indeksi): indeks `secilen` içindedir (0 = ilk nokta).
    /// Sorunlu nokta, bir öncekine yol üzerinden bağlanamayan ya da yola çok uzak olan noktadır.
    pub fn planla(&self, secilen: &[(f64, f64)]) -> Result<(Vec<(f64, f64)>, Vec<(f64, f64)>), (String, Option<usize>)> {
        if secilen.len() < 2 {
            return Err(("En az başlangıç ve bitiş noktası gerekir.".into(), None));
        }
        let mut yapisik = Vec::with_capacity(secilen.len());
        for (i, p) in secilen.iter().enumerate() {
            let y = self.graf.nearest(nokta(*p), YAKALAMA_M).ok_or_else(|| {
                (format!("Bu nokta yol çizgilerinden {YAKALAMA_M:.0} m'den uzak; nokta eklenmedi. Yolun üzerine dokunun."), Some(i))
            })?;
            yapisik.push(y);
        }
        // Her ardışık çiftin yol üzerinden bağlanabildiğini tek tek doğrula
        for i in 1..yapisik.len() {
            if self.graf.shortest_path(yapisik[i - 1], yapisik[i]).is_none() {
                return Err((
                    "Bu nokta bir önceki noktaya yolla bağlanamıyor (ayrı bir yol parçasında); nokta eklenmedi.".into(),
                    Some(i),
                ));
            }
        }
        let yol = self
            .graf
            .sequential_path(&yapisik)
            .ok_or(("Noktalar yolla birleştirilemedi.".to_string(), None))?;
        let sik = densify_route(&yol, 0.5).map_err(|e| (e.to_string(), None))?;
        Ok((sik.into_iter().map(cift).collect(), yapisik.into_iter().map(cift).collect()))
    }

    fn yol(&self, a: (f64, f64), b: (f64, f64)) -> Option<Vec<(f64, f64)>> {
        let y = self.graf.shortest_path(nokta(a), nokta(b))?;
        let sik = densify_route(&y, 0.5).ok()?;
        Some(sik.into_iter().map(cift).collect())
    }
}

/// Grafik büyük olabilir; bir kez arka planda kurulur, sonra paylaşılır.
#[derive(Default)]
pub struct YolAgiOnbellek {
    durum: Mutex<YolAgiDurum>,
}

#[derive(Default)]
enum YolAgiDurum {
    #[default]
    Yok,
    Kuruluyor,
    Hazir(Arc<YolAgi>),
    Hata(String),
}

impl YolAgiOnbellek {
    /// Hazırsa ağı verir; değilse kurulumu başlatır ve None döner.
    pub fn al(self: &Arc<Self>, kok: &Path) -> Result<Option<Arc<YolAgi>>, String> {
        let mut d = self.durum.lock().unwrap_or_else(|e| e.into_inner());
        match &*d {
            YolAgiDurum::Hazir(a) => Ok(Some(Arc::clone(a))),
            YolAgiDurum::Hata(h) => Err(h.clone()),
            YolAgiDurum::Kuruluyor => Ok(None),
            YolAgiDurum::Yok => {
                *d = YolAgiDurum::Kuruluyor;
                let ben = Arc::clone(self);
                let kok = kok.to_path_buf();
                std::thread::spawn(move || {
                    let sonuc = YolAgi::kur(&kok);
                    *ben.durum.lock().unwrap_or_else(|e| e.into_inner()) = match sonuc {
                        Ok(a) => YolAgiDurum::Hazir(Arc::new(a)),
                        Err(h) => YolAgiDurum::Hata(h),
                    };
                });
                Ok(None)
            }
        }
    }

    /// Hazır olana kadar (en çok `sure_s`) bekler.
    pub fn bekle(self: &Arc<Self>, kok: &Path, sure_s: u64) -> Result<Arc<YolAgi>, String> {
        let son = std::time::Instant::now() + std::time::Duration::from_secs(sure_s);
        loop {
            if let Some(a) = self.al(kok)? {
                return Ok(a);
            }
            if std::time::Instant::now() > son {
                return Err("Yol ağı hâlâ hazırlanıyor; birkaç saniye sonra tekrar deneyin.".into());
            }
            std::thread::sleep(std::time::Duration::from_millis(100));
        }
    }
}

// ---------------------------------------------------------------- hedef rota

pub fn hedef_rota_kaydet(yol: &Path, rota: &[(f64, f64)]) -> Result<(), String> {
    if rota.len() < 2 {
        return Err("Rota en az iki nokta olmalı.".into());
    }
    let zaman = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0);
    let mut metin = String::from("timestamp,lat,lon,alt_m,heading\n");
    for (lat, lon) in rota {
        metin.push_str(&format!("{zaman:.2},{lat:.7},{lon:.7},0.00,0.00\n"));
    }
    atomik_yaz(yol, &metin)
}

pub fn atomik_yaz(yol: &Path, metin: &str) -> Result<(), String> {
    if let Some(dizin) = yol.parent() {
        fs::create_dir_all(dizin).map_err(|e| e.to_string())?;
    }
    let gecici = yol.with_extension("tmp");
    fs::write(&gecici, metin).map_err(|e| e.to_string())?;
    if fs::rename(&gecici, yol).is_err() {
        // Dosya konteynere tek dosya olarak bağlıysa rename yapılamaz (EBUSY): doğrudan yaz.
        let sonuc = fs::write(yol, metin).map_err(|e| e.to_string());
        let _ = fs::remove_file(&gecici);
        return sonuc;
    }
    Ok(())
}

// ---------------------------------------------------------------- anlık rota ve manevra

/// Aracın hedef rotaya göre durumu. Sapma varsa A* ile yeniden bağlanma yolu.
pub struct CanliRota {
    pub mod_: &'static str, // "rotada" | "yeniden" | "yok"
    pub sapma_m: f64,
    pub kalan_m: f64,
    pub yol: Vec<(f64, f64)>,
    pub manevra: Option<(String, f64)>,
}

impl CanliRota {
    pub fn json(&self) -> String {
        let manevra = match &self.manevra {
            Some((tur, m)) => format!("{{\"tur\":{},\"mesafe\":{m:.1}}}", js(tur)),
            None => "null".into(),
        };
        format!(
            "{{\"mod\":\"{}\",\"sapma\":{:.1},\"kalan\":{:.1},\"yol\":{},\"manevra\":{manevra}}}",
            self.mod_,
            self.sapma_m,
            self.kalan_m,
            crate::js_noktalar(&self.yol)
        )
    }
}

pub fn canli_rota(konum: (f64, f64), hedef: &[(f64, f64)], ag: Option<&YolAgi>) -> CanliRota {
    if hedef.len() < 2 {
        return CanliRota { mod_: "yok", sapma_m: 0.0, kalan_m: 0.0, yol: Vec::new(), manevra: None };
    }
    let (i, sapma) = hedef
        .iter()
        .enumerate()
        .map(|(i, p)| (i, mesafe(*p, konum)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap_or((0, 0.0));
    let kalan_hedef: f64 = hedef[i..].windows(2).map(|w| mesafe(w[0], w[1])).sum();

    if sapma > SAPMA_ESIGI_M {
        if let Some(ag) = ag {
            // Rotaya biraz ilerideki bir noktada yeniden katıl (geri dönüp aynı noktaya gitmesin)
            let mut j = i;
            let mut ileri = 0.0;
            while j + 1 < hedef.len() && ileri < KATILMA_ILERI_M {
                ileri += mesafe(hedef[j], hedef[j + 1]);
                j += 1;
            }
            if let Some(mut yol) = ag.yol(konum, hedef[j]) {
                let baglanti: f64 = yol.windows(2).map(|w| mesafe(w[0], w[1])).sum();
                let kalan = baglanti + hedef[j..].windows(2).map(|w| mesafe(w[0], w[1])).sum::<f64>();
                yol.extend_from_slice(&hedef[j + 1..]);
                let manevra = manevra(&yol, 0);
                return CanliRota { mod_: "yeniden", sapma_m: sapma, kalan_m: kalan, yol, manevra };
            }
        }
    }
    let manevra = manevra(hedef, i);
    CanliRota { mod_: "rotada", sapma_m: sapma, kalan_m: kalan_hedef, yol: Vec::new(), manevra }
}

/// Rotada `bas` noktasından ilerideki ilk belirgin dönüş (ya da varış).
/// Yön, 4 m'lik pencerelerle ölçülür; 35°'den büyük değişim dönüş sayılır.
fn manevra(rota: &[(f64, f64)], bas: usize) -> Option<(String, f64)> {
    const PENCERE_M: f64 = 4.0;
    const ESIK: f64 = 35.0;
    const UFUK_M: f64 = 250.0;
    let mut kumul = vec![0.0];
    for w in rota[bas..].windows(2) {
        let son = *kumul.last().unwrap_or(&0.0);
        kumul.push(son + mesafe(w[0], w[1]));
    }
    let n = kumul.len();
    if n < 2 {
        return None;
    }
    let ileri = |k: usize, m: f64| -> usize {
        let hedef = kumul[k] + m;
        (k..n).find(|&j| kumul[j] >= hedef).unwrap_or(n - 1)
    };
    let mut k = 0;
    while k < n && kumul[k] < UFUK_M {
        let a = ileri(k, PENCERE_M);
        let b = ileri(a, PENCERE_M);
        if b == a || a == k {
            break;
        }
        let y1 = yon(rota[bas + k], rota[bas + a]);
        let y2 = yon(rota[bas + a], rota[bas + b]);
        let fark = aci_farki(y1, y2);
        if fark.abs() >= ESIK {
            let tur = match (fark > 0.0, fark.abs() > 120.0) {
                (_, true) => "geri_don",
                (true, false) => "saga",
                (false, false) => "sola",
            };
            return Some((tur.into(), kumul[a]));
        }
        k = ileri(k, 1.0).max(k + 1);
    }
    let toplam = kumul[n - 1];
    Some((if toplam <= UFUK_M { "varis".into() } else { "duz".into() }, toplam.min(UFUK_M)))
}

// ---------------------------------------------------------------- davranışlar

pub struct Davranislar {
    pub bekleme: Vec<(f64, f64, f64)>,
    pub aksiyon: Vec<(f64, f64, String)>,
}

pub fn davranislari_oku(kok: &Path) -> Davranislar {
    let satirlar = |dosya: &str| -> Vec<Vec<String>> {
        fs::read_to_string(kok.join("navigation").join(dosya))
            .unwrap_or_default()
            .lines()
            .skip(1)
            .map(|s| s.split(',').map(|a| a.trim().to_owned()).collect())
            .collect()
    };
    let bekleme = satirlar("bekleme_noktalari.csv")
        .into_iter()
        .filter_map(|a| Some((a.first()?.parse().ok()?, a.get(1)?.parse().ok()?, a.get(2)?.parse().ok()?)))
        .collect();
    let aksiyon = satirlar("aksiyon_noktalari.csv")
        .into_iter()
        .filter_map(|a| Some((a.first()?.parse().ok()?, a.get(1)?.parse().ok()?, a.get(2)?.clone())))
        .collect();
    Davranislar { bekleme, aksiyon }
}

pub fn davranislar_json(d: &Davranislar) -> String {
    let bekleme: Vec<String> = d.bekleme.iter().map(|(a, b, s)| format!("[{a:.7},{b:.7},{s}]")).collect();
    let aksiyon: Vec<String> = d.aksiyon.iter().map(|(a, b, t)| format!("[{a:.7},{b:.7},{}]", js(t))).collect();
    format!("{{\"bekleme\":[{}],\"aksiyon\":[{}]}}", bekleme.join(","), aksiyon.join(","))
}

/// Gövde: {"bekleme":[[lat,lon,sn],...],"aksiyon":[[lat,lon,"tur"],...]}
pub fn davranislari_kaydet(kok: &Path, govde: &Json) -> Result<usize, String> {
    let mut bekleme = String::from("lat,lon,saniye\n");
    let mut aksiyon = String::from("lat,lon,tur\n");
    let mut sayi = 0;
    for o in govde.al("bekleme").and_then(Json::dizi).unwrap_or(&[]) {
        let a = o.dizi().ok_or("bekleme satırı geçersiz")?;
        let (lat, lon) = (a.first().and_then(Json::sayi), a.get(1).and_then(Json::sayi));
        let sn = a.get(2).and_then(Json::sayi).ok_or("bekleme süresi geçersiz")?;
        let (Some(lat), Some(lon)) = (lat, lon) else { return Err("bekleme konumu geçersiz".into()) };
        if !(0.0..=3600.0).contains(&sn) {
            return Err("Bekleme süresi 0–3600 sn olmalı.".into());
        }
        bekleme.push_str(&format!("{lat:.7},{lon:.7},{sn}\n"));
        sayi += 1;
    }
    for o in govde.al("aksiyon").and_then(Json::dizi).unwrap_or(&[]) {
        let a = o.dizi().ok_or("aksiyon satırı geçersiz")?;
        let (lat, lon) = (a.first().and_then(Json::sayi), a.get(1).and_then(Json::sayi));
        let tur = a.get(2).and_then(Json::metin).ok_or("aksiyon türü geçersiz")?;
        let (Some(lat), Some(lon)) = (lat, lon) else { return Err("aksiyon konumu geçersiz".into()) };
        if !AKSIYON_TURLERI.contains(&tur) {
            return Err(format!("bilinmeyen aksiyon: {tur}"));
        }
        aksiyon.push_str(&format!("{lat:.7},{lon:.7},{tur}\n"));
        sayi += 1;
    }
    atomik_yaz(&kok.join("navigation/bekleme_noktalari.csv"), &bekleme)?;
    atomik_yaz(&kok.join("navigation/aksiyon_noktalari.csv"), &aksiyon)?;
    Ok(sayi)
}

/// Davranış CSV'lerini ve hedef rotayı siler (eski arayüzdeki "Hepsini temizle").
pub fn hepsini_temizle(kok: &Path) -> Result<(), String> {
    for dosya in ["navigation/bekleme_noktalari.csv", "navigation/aksiyon_noktalari.csv", "navigation/gps_log.csv"] {
        match fs::remove_file(kok.join(dosya)) {
            Ok(()) => {}
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
            Err(e) => return Err(format!("{dosya} silinemedi: {e}")),
        }
    }
    Ok(())
}

// ---------------------------------------------------------------- Nav2 ayarları

pub const NAV2_AYARLARI: &[(&str, &str, f64)] = &[
    ("minimum_turning_radius", "En küçük dönüş yarıçapı (m)", 1.8),
    ("desired_linear_vel", "İstenen hız (m/s)", 0.5),
    ("lookahead_dist", "İleri bakış mesafesi (m)", 2.5),
    ("inflation_radius", "Engel güvenlik payı (m)", 0.55),
];

pub fn nav2_dosyasi(kok: &Path) -> PathBuf {
    kok.join("src/nav2_dry_run/config/nav2_params.yaml")
}

/// `anahtar: deger` satırındaki değeri bulur (yorumlar ve girinti korunur).
fn yaml_deger(satir: &str, anahtar: &str) -> Option<(usize, usize)> {
    let girinti = satir.len() - satir.trim_start().len();
    let govde = &satir[girinti..];
    let kalan = govde.strip_prefix(anahtar)?.strip_prefix(':')?;
    let bosluk = kalan.len() - kalan.trim_start().len();
    let bas = girinti + anahtar.len() + 1 + bosluk;
    let uzunluk = satir[bas..].find(|c: char| c.is_whitespace() || c == '#').unwrap_or(satir.len() - bas);
    (uzunluk > 0).then_some((bas, bas + uzunluk))
}

pub fn nav2_oku(kok: &Path) -> String {
    let metin = fs::read_to_string(nav2_dosyasi(kok)).unwrap_or_default();
    let alanlar: Vec<String> = NAV2_AYARLARI
        .iter()
        .map(|(anahtar, etiket, varsayilan)| {
            let deger = metin
                .lines()
                .find_map(|s| yaml_deger(s, anahtar).and_then(|(a, b)| s[a..b].parse::<f64>().ok()))
                .unwrap_or(*varsayilan);
            format!("{{\"anahtar\":{},\"etiket\":{},\"deger\":{deger}}}", js(anahtar), js(etiket))
        })
        .collect();
    format!("{{\"dosya\":\"src/nav2_dry_run/config/nav2_params.yaml\",\"ayarlar\":[{}]}}", alanlar.join(","))
}

pub fn nav2_kaydet(kok: &Path, govde: &Json) -> Result<(), String> {
    let yol = nav2_dosyasi(kok);
    let metin = fs::read_to_string(&yol).map_err(|e| format!("{} okunamadı: {e}", yol.display()))?;
    let mut satirlar: Vec<String> = metin.lines().map(str::to_owned).collect();
    for (anahtar, etiket, _) in NAV2_AYARLARI {
        let Some(deger) = govde.al(anahtar).and_then(Json::sayi) else { continue };
        if deger <= 0.0 || deger > 100.0 {
            return Err(format!("{etiket}: 0'dan büyük ve makul bir değer girin."));
        }
        for s in satirlar.iter_mut() {
            if let Some((a, b)) = yaml_deger(s, anahtar) {
                *s = format!("{}{deger}{}", &s[..a], &s[b..]);
            }
        }
    }
    let mut yeni = satirlar.join("\n");
    if metin.ends_with('\n') {
        yeni.push('\n');
    }
    atomik_yaz(&yol, &yeni)
}

#[cfg(test)]
mod testler {
    use super::*;

    #[test]
    fn yaml_degeri_yorum_korunarak_bulunur() {
        let s = "    desired_linear_vel: 0.5   # m/s";
        let (a, b) = yaml_deger(s, "desired_linear_vel").unwrap();
        assert_eq!(&s[a..b], "0.5");
        assert!(yaml_deger("    desired_linear_vel_max: 1.0", "desired_linear_vel").is_none());
    }

    #[test]
    fn duz_rotada_varis_manevrasi() {
        let rota: Vec<(f64, f64)> = (0..100).map(|i| (40.79 + i as f64 * 1e-5, 29.5)).collect();
        let (tur, _) = manevra(&rota, 0).unwrap();
        assert_eq!(tur, "varis");
    }

    #[test]
    fn saga_donus_bulunur() {
        // Kuzeye 30 m, sonra doğuya 30 m
        let mut rota: Vec<(f64, f64)> = (0..60).map(|i| (40.79 + i as f64 * 0.5 / 111_320.0, 29.5)).collect();
        let son = *rota.last().unwrap();
        let k = 111_320.0 * son.0.to_radians().cos();
        rota.extend((1..60).map(|i| (son.0, son.1 + i as f64 * 0.5 / k)));
        let (tur, m) = manevra(&rota, 0).unwrap();
        assert_eq!(tur, "saga");
        assert!((20.0..35.0).contains(&m), "{m}");
    }
}
