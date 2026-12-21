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
    /// Hedef rotanın toplam uzunluğu (m); ekrandaki ilerleme çubuğu için.
    pub toplam_m: f64,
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
            "{{\"mod\":\"{}\",\"sapma\":{:.1},\"kalan\":{:.1},\"toplam\":{:.1},\"yol\":{},\"manevra\":{manevra}}}",
            self.mod_,
            self.sapma_m,
            self.kalan_m,
            self.toplam_m,
            crate::js_noktalar(&self.yol)
        )
    }
}

pub fn canli_rota(konum: (f64, f64), hedef: &[(f64, f64)], ag: Option<&YolAgi>) -> CanliRota {
    if hedef.len() < 2 {
        return CanliRota { mod_: "yok", sapma_m: 0.0, kalan_m: 0.0, toplam_m: 0.0, yol: Vec::new(), manevra: None };
    }
    let (i, sapma) = hedef
        .iter()
        .enumerate()
        .map(|(i, p)| (i, mesafe(*p, konum)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap_or((0, 0.0));
    let kalan_hedef: f64 = hedef[i..].windows(2).map(|w| mesafe(w[0], w[1])).sum();
    let toplam: f64 = kalan_hedef + hedef[..=i].windows(2).map(|w| mesafe(w[0], w[1])).sum::<f64>();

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
                return CanliRota { mod_: "yeniden", sapma_m: sapma, kalan_m: kalan, toplam_m: toplam, yol, manevra };
            }
        }
    }
    let manevra = manevra(hedef, i);
    CanliRota { mod_: "rotada", sapma_m: sapma, kalan_m: kalan_hedef, toplam_m: toplam, yol: Vec::new(), manevra }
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

// ---------------------------------------------------------------- viraj bölgeleri

/// Hedef rotadaki bir viraj bölgesi: rota boyunca [bas_m, bit_m] aralığı.
pub struct Viraj {
    pub bas_m: f64,
    pub bit_m: f64,
    pub merkez: (f64, f64),
    /// Bölge boyunca toplam yön değişimi (derece): + sağ, − sol
    pub aci: f64,
}

/// Viraj bölgeleri GPS noktalarından bulunur: 8 m'lik pencerede (noktanın 4 m öncesi ile 4 m sonrası) yön
/// değişimi 10°'yi aşan yerler dönüş sayılır; 6 m'den yakın dönüşler birleştirilir; toplam yön değişimi
/// 25°'den küçük olan (GPS titremesi, hafif kıvrım) bölgeler atılır.
pub fn virajlar(rota: &[(f64, f64)]) -> Vec<Viraj> {
    const PENCERE_M: f64 = 8.0;
    const ESIK: f64 = 10.0;
    const BIRLESTIR_M: f64 = 6.0;
    const MIN_TOPLAM: f64 = 25.0;
    let n = rota.len();
    if n < 3 {
        return vec![];
    }
    let mut kumul = vec![0.0f64];
    for w in rota.windows(2) {
        let son = *kumul.last().unwrap_or(&0.0);
        kumul.push(son + mesafe(w[0], w[1]));
    }
    let toplam = kumul[n - 1];
    let idx = |s: f64| kumul.partition_point(|&k| k < s).min(n - 1);
    let donuyor: Vec<bool> = (0..n)
        .map(|k| {
            let s = kumul[k];
            if s < PENCERE_M / 2.0 || s > toplam - PENCERE_M / 2.0 {
                return false;
            }
            let (a, b) = (idx(s - PENCERE_M / 2.0), idx(s + PENCERE_M / 2.0));
            a != k && b != k && aci_farki(yon(rota[a], rota[k]), yon(rota[k], rota[b])).abs() >= ESIK
        })
        .collect();
    let mut bolgeler: Vec<(f64, f64)> = vec![];
    for k in 0..n {
        if !donuyor[k] {
            continue;
        }
        let s = kumul[k];
        match bolgeler.last_mut() {
            Some(son) if s - son.1 <= BIRLESTIR_M => son.1 = s,
            _ => bolgeler.push((s, s)),
        }
    }
    bolgeler
        .into_iter()
        .filter_map(|(bas, bit)| {
            // İlk/son "dönüyor" noktaları zaten pencere yüzünden virajın başlamasından ~2 m önce/bitişinden sonra işaretlenir;
            // ek kenar payı eklenmez ki kapatma noktası virajdan gereksiz uzakta kalmasın.
            let (bas, bit) = (bas.max(0.0), bit.min(toplam));
            let once = yon(rota[idx((bas - 4.0).max(0.0))], rota[idx(bas)]);
            let sonra = yon(rota[idx(bit)], rota[idx((bit + 4.0).min(toplam))]);
            let aci = aci_farki(once, sonra);
            (aci.abs() >= MIN_TOPLAM).then(|| Viraj { bas_m: bas, bit_m: bit, merkez: rota[idx((bas + bit) / 2.0)], aci })
        })
        .collect()
}

/// Rotadaki araç konumu `s_arac` (rota boyunca metre) için viraj durumu: erken kapatma payı `erken_m`,
/// viraj çıkışından sonraki pay `gec_m`. ("yok" | "yaklasiyor" | "virajda", virajın bitişine/başlangıcına kalan m)
pub fn viraj_durumu(virajlar: &[Viraj], s_arac: f64, erken_m: f64, gec_m: f64) -> (&'static str, Option<f64>) {
    for v in virajlar {
        if s_arac >= v.bas_m - erken_m && s_arac <= v.bit_m + gec_m {
            return if s_arac >= v.bas_m { ("virajda", Some((v.bit_m - s_arac).max(0.0))) } else { ("yaklasiyor", Some(v.bas_m - s_arac)) };
        }
    }
    ("yok", None)
}

pub fn virajlar_json(v: &[Viraj]) -> String {
    let ogeler: Vec<String> =
        v.iter().map(|x| format!("[{:.7},{:.7},{:.0},{:.1},{:.1}]", x.merkez.0, x.merkez.1, x.aci, x.bas_m, x.bit_m)).collect();
    format!("[{}]", ogeler.join(","))
}

/// Rotada başlangıçtan `s_m` metre ilerideki nokta (uçlara kırpılır).
pub fn rota_noktasi(rota: &[(f64, f64)], s_m: f64) -> (f64, f64) {
    let mut kalan = s_m.max(0.0);
    for w in rota.windows(2) {
        let u = mesafe(w[0], w[1]);
        if kalan <= u && u > 0.0 {
            let t = kalan / u;
            return (w[0].0 + (w[1].0 - w[0].0) * t, w[0].1 + (w[1].1 - w[0].1) * t);
        }
        kalan -= u;
    }
    *rota.last().unwrap_or(&(0.0, 0.0))
}

/// Gebze parkurundaki park alanı giriş çizgisi (gebze.csv zincir 5; ENU metre, orijin 40.7903189 29.5089511)
/// ve içeri (park alanına) doğru yön. Yalnız bu parkur için anlamlıdır.
const PARK_GIRIS_CIZGISI_ENU: [(f64, f64); 2] = [(24.28, -19.59), (20.34, -15.44)];
const PARK_ICERI_YON_ENU: (f64, f64) = (0.7242, 0.6896);

/// Rotanın park alanına İÇERİ girdiği ilk yer: başlangıçtan uzaklık (m). Rota giriş çizgisini içeri doğru kesmiyorsa None.
pub fn park_girisi(rota: &[(f64, f64)]) -> Option<f64> {
    let (la0, lo0) = (40.7903189_f64, 29.5089511_f64);
    let kos = la0.to_radians().cos();
    let enu = |p: (f64, f64)| ((p.1 - lo0) * 111_412.84 * kos, (p.0 - la0) * 111_132.92);
    // Çizgiyi iki uçtan 0.5 m uzat (rota kenara yakın geçebilir)
    let (a0, b0) = (PARK_GIRIS_CIZGISI_ENU[0], PARK_GIRIS_CIZGISI_ENU[1]);
    let (dx, dy) = (b0.0 - a0.0, b0.1 - a0.1);
    let u = (dx * dx + dy * dy).sqrt();
    let (a, b) = ((a0.0 - dx / u * 0.5, a0.1 - dy / u * 0.5), (b0.0 + dx / u * 0.5, b0.1 + dy / u * 0.5));
    let (d, mut s) = ((b.0 - a.0, b.1 - a.1), 0.0);
    for w in rota.windows(2) {
        let (p, q) = (enu(w[0]), enu(w[1]));
        let e = (q.0 - p.0, q.1 - p.1);
        let den = d.0 * e.1 - d.1 * e.0;
        let uzun = mesafe(w[0], w[1]);
        if den.abs() > 1e-9 {
            let t = ((p.0 - a.0) * e.1 - (p.1 - a.1) * e.0) / den; // çizgi üzerinde
            let k = ((p.0 - a.0) * d.1 - (p.1 - a.1) * d.0) / den; // rota parçası üzerinde
            if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&k) && e.0 * PARK_ICERI_YON_ENU.0 + e.1 * PARK_ICERI_YON_ENU.1 > 0.0 {
                return Some(s + k * uzun);
            }
        }
        s += uzun;
    }
    None
}

/// Kapalı aralıklar arasındaki açık boşluk bundan kısaysa aralıklar birleştirilir.
const BIRLESTIR_ARALIK_M: f64 = 8.0;

/// Otomatik davranış noktaları: (lat, lon, tür, kaynak). Kaynak "viraj" ya da "park".
/// Her kapalı aralık (viraj bölgesi başından `erken_m` ÖNCE → bitişinden `gec_m` SONRA) için iki çift:
/// başta `lidar_kapat` + `engel_kapat`, sonda `lidar_ac` + `engel_ac`. Kapalı aralıklar birleştirilir.
/// Park alanına girişte (`park_s`) LiDAR kesin kapatılır, ZED açılır (`lidar_kapat` + `engel_ac`); park alanındaki
/// virajlar için davranış üretilmez (orada ZED açık, LiDAR kapalı kalır).
pub fn viraj_aksiyonlari(
    rota: &[(f64, f64)],
    virajlar: &[Viraj],
    erken_m: f64,
    gec_m: f64,
    park_s: Option<f64>,
) -> Vec<(f64, f64, &'static str, &'static str)> {
    let toplam: f64 = rota.windows(2).map(|w| mesafe(w[0], w[1])).sum();
    // (başlangıç, bitiş, park girişine kadar uzanıyor mu)
    let mut aralik: Vec<(f64, f64, bool)> = vec![];
    for v in virajlar {
        let (mut bas, mut bit) = ((v.bas_m - erken_m).max(0.0), (v.bit_m + gec_m).min(toplam));
        let mut parka_uzaniyor = false;
        if let Some(ps) = park_s {
            if bas >= ps - 0.5 {
                continue; // park alanının içinde
            }
            parka_uzaniyor = bit >= ps - 1.0;
            bit = bit.min(ps - 1.0);
            bas = bas.min(bit);
        }
        // Aralarındaki açık boşluk BIRLESTIR_ARALIK_M'den kısaysa tek kapalı aralık (ZED/LiDAR birkaç metre için açılıp kapanmasın)
        match aralik.last_mut() {
            Some(son) if bas <= son.1 + BIRLESTIR_ARALIK_M => {
                son.1 = son.1.max(bit);
                son.2 |= parka_uzaniyor;
            }
            _ => aralik.push((bas, bit, parka_uzaniyor)),
        }
    }
    let mut sonuc = vec![];
    for (bas, bit, parka_uzaniyor) in aralik {
        let (k, a) = (rota_noktasi(rota, bas), rota_noktasi(rota, bit));
        sonuc.push((k.0, k.1, "lidar_kapat", "viraj"));
        sonuc.push((k.0, k.1, "engel_kapat", "viraj"));
        // Aralık park girişine kadar uzanıyorsa açma üretilmez: LiDAR kapalı kalır, ZED park noktasında açılır
        if !parka_uzaniyor {
            sonuc.push((a.0, a.1, "lidar_ac", "viraj"));
            sonuc.push((a.0, a.1, "engel_ac", "viraj"));
        }
    }
    if let Some(ps) = park_s {
        let p = rota_noktasi(rota, ps);
        sonuc.push((p.0, p.1, "lidar_kapat", "park"));
        sonuc.push((p.0, p.1, "engel_ac", "park"));
    }
    sonuc
}

/// Davranış noktalarından, aracın `s_arac` konumunda bir sistemin kapalı olup olmadığı: noktalar rota boyunca sıralanır,
/// araç geçtiği son `kapat_tur`/`ac_tur` belirler (`navigation/main.py` ile aynı); hiçbiri geçilmediyse `varsayilan_kapali`.
/// `ac_tur` varsayılana döner (main.py'de `engel_ac` de böyledir).
fn sistem_kapali_mi(
    rota: &[(f64, f64)],
    noktalar: &[(f64, f64, String)],
    s_arac: f64,
    kapat_tur: &str,
    ac_tur: &str,
    varsayilan_kapali: bool,
) -> bool {
    let mut sirali: Vec<(f64, bool)> = noktalar
        .iter()
        .filter(|(_, _, t)| t == kapat_tur || t == ac_tur)
        .filter_map(|(la, lo, t)| rota_boyu(rota, (*la, *lo)).filter(|(_, sapma)| *sapma < 3.0).map(|(s, _)| (s, t == kapat_tur)))
        .collect();
    sirali.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut durum = varsayilan_kapali;
    for (s, kapat) in sirali {
        if s <= s_arac + 0.5 {
            durum = if kapat { true } else { varsayilan_kapali };
        }
    }
    durum
}

/// ZED engel algısı `s_arac` konumunda kapalı mı?
pub fn engel_kapali_mi(rota: &[(f64, f64)], noktalar: &[(f64, f64, String)], s_arac: f64, varsayilan_kapali: bool) -> bool {
    sistem_kapali_mi(rota, noktalar, s_arac, "engel_kapat", "engel_ac", varsayilan_kapali)
}

/// LiDAR `s_arac` konumunda kapalı mı? (Varsayılan açık: `main.py` düz yolda LiDAR'ı açar.)
pub fn lidar_kapali_mi(rota: &[(f64, f64)], noktalar: &[(f64, f64, String)], s_arac: f64) -> bool {
    sistem_kapali_mi(rota, noktalar, s_arac, "lidar_kapat", "lidar_ac", false)
}

/// Rota boyunca aracın konumu: en yakın rota noktasının rota başından uzaklığı (m) ve sapma (m).
pub fn rota_boyu(rota: &[(f64, f64)], konum: (f64, f64)) -> Option<(f64, f64)> {
    if rota.len() < 2 {
        return None;
    }
    let (i, sapma) = rota.iter().enumerate().map(|(i, p)| (i, mesafe(*p, konum))).min_by(|a, b| a.1.total_cmp(&b.1))?;
    let s: f64 = rota[..=i].windows(2).map(|w| mesafe(w[0], w[1])).sum();
    Some((s, sapma))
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

pub fn davranislar_json(d: &Davranislar, viraj: &[(f64, f64, String, String)]) -> String {
    let bekleme: Vec<String> = d.bekleme.iter().map(|(a, b, s)| format!("[{a:.7},{b:.7},{s}]")).collect();
    let aksiyon: Vec<String> = d.aksiyon.iter().map(|(a, b, t)| format!("[{a:.7},{b:.7},{}]", js(t))).collect();
    let viraj: Vec<String> = viraj.iter().map(|(a, b, t, k)| format!("[{a:.7},{b:.7},{},{}]", js(t), js(k))).collect();
    format!("{{\"bekleme\":[{}],\"aksiyon\":[{}],\"viraj\":[{}]}}", bekleme.join(","), aksiyon.join(","), viraj.join(","))
}

/// Sunucunun rotadan ürettiği viraj davranışlarının dosyası (elle eklenenlerden ayrı; rota değişince yeniden yazılır).
pub const VIRAJ_DAVRANIS_DOSYASI: &str = "navigation/viraj_davranislari.csv";

/// Kullanıcının sildiği otomatik viraj davranışlarının dosyası. İlk satır `# rota_mtime=<sn>`: yalnız o rota için geçerli;
/// rota değişince silinenler unutulur ve davranışlar baştan üretilir.
pub const VIRAJ_SILINEN_DOSYASI: &str = "navigation/viraj_davranislari_silinen.csv";

fn viraj_silinenleri_oku(kok: &Path, rota_mtime: f64) -> Vec<(f64, f64, String)> {
    let metin = fs::read_to_string(kok.join(VIRAJ_SILINEN_DOSYASI)).unwrap_or_default();
    let mut satirlar = metin.lines();
    let gecerli = satirlar
        .next()
        .and_then(|b| b.strip_prefix("# rota_mtime="))
        .and_then(|m| m.trim().parse::<f64>().ok())
        .is_some_and(|m| (m - rota_mtime).abs() < 0.001);
    if !gecerli {
        return vec![];
    }
    satirlar
        .filter_map(|s| {
            let a: Vec<&str> = s.split(',').collect();
            Some((a.first()?.trim().parse().ok()?, a.get(1)?.trim().parse().ok()?, a.get(2)?.trim().to_owned()))
        })
        .collect()
}

pub fn viraj_davranislarini_yaz(kok: &Path, aksiyon: &[(f64, f64, &str, &str)], rota_mtime: f64) -> Result<(), String> {
    let silinen = viraj_silinenleri_oku(kok, rota_mtime);
    if silinen.is_empty() {
        let _ = fs::remove_file(kok.join(VIRAJ_SILINEN_DOSYASI));   // başka rotaya ait eski kayıt
    }
    let mut m = String::from("lat,lon,tur,kaynak\n");
    for (a, b, t, k) in aksiyon {
        // Kullanıcının sildiği noktayı (aynı tür, 1 m içinde) yeniden üretme
        if silinen.iter().any(|(sa, sb, st)| st == t && mesafe((*sa, *sb), (*a, *b)) < 1.0) {
            continue;
        }
        m.push_str(&format!("{a:.7},{b:.7},{t},{k}\n"));
    }
    atomik_yaz(&kok.join(VIRAJ_DAVRANIS_DOSYASI), &m)
}

/// Otomatik bir viraj davranışını siler (konuma 1 m içindeki, aynı türdeki); aynı rotada yeniden üretilmez.
pub fn viraj_davranisi_sil(kok: &Path, lat: f64, lon: f64, tur: &str, rota_mtime: f64) -> Result<bool, String> {
    let mevcut = viraj_davranislarini_oku(kok);
    let yeni: Vec<&(f64, f64, String, String)> =
        mevcut.iter().filter(|(a, b, t, _)| !(t == tur && mesafe((*a, *b), (lat, lon)) < 1.0)).collect();
    if yeni.len() == mevcut.len() {
        return Ok(false);
    }
    let mut m = String::from("lat,lon,tur,kaynak\n");
    for (a, b, t, k) in &yeni {
        m.push_str(&format!("{a:.7},{b:.7},{t},{k}\n"));
    }
    atomik_yaz(&kok.join(VIRAJ_DAVRANIS_DOSYASI), &m)?;
    let mut silinen = viraj_silinenleri_oku(kok, rota_mtime);
    silinen.push((lat, lon, tur.to_owned()));
    let mut s = format!("# rota_mtime={rota_mtime}\n");
    for (a, b, t) in &silinen {
        s.push_str(&format!("{a:.7},{b:.7},{t}\n"));
    }
    atomik_yaz(&kok.join(VIRAJ_SILINEN_DOSYASI), &s)?;
    Ok(true)
}

pub fn viraj_davranislarini_oku(kok: &Path) -> Vec<(f64, f64, String, String)> {
    fs::read_to_string(kok.join(VIRAJ_DAVRANIS_DOSYASI))
        .unwrap_or_default()
        .lines()
        .skip(1)
        .filter_map(|s| {
            let a: Vec<&str> = s.split(',').collect();
            Some((
                a.first()?.trim().parse().ok()?,
                a.get(1)?.trim().parse().ok()?,
                a.get(2)?.trim().to_owned(),
                a.get(3).map_or("viraj", |k| k.trim()).to_owned(),
            ))
        })
        .collect()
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
    fn dik_donus_viraj_bolgesi_olur_duz_yol_olmaz() {
        // 20 m kuzeye, sonra 20 m doğuya (90° sağa dönüş): enlem/boylam 0.5 m aralıkla
        let mut rota = vec![];
        for i in 0..40 {
            rota.push((40.0 + i as f64 * 0.5 / 111_132.92, 29.0));
        }
        let (la0, lo0) = *rota.last().unwrap();
        for i in 1..=40 {
            rota.push((la0, lo0 + i as f64 * 0.5 / (111_412.84 * 40f64.to_radians().cos())));
        }
        let v = virajlar(&rota);
        assert_eq!(v.len(), 1, "tek viraj beklenir");
        assert!(v[0].aci > 60.0, "sağa dönüş: {}", v[0].aci);
        assert!(v[0].bas_m > 10.0 && v[0].bit_m < 30.0 && v[0].bas_m < 20.0 && v[0].bit_m > 20.0, "viraj 20 m civarında: {}..{}", v[0].bas_m, v[0].bit_m);
        assert_eq!(viraj_durumu(&v, 1.0, 10.0, 3.0).0, "yok");
        assert_eq!(viraj_durumu(&v, v[0].bas_m - 6.0, 10.0, 3.0).0, "yaklasiyor");
        assert_eq!(viraj_durumu(&v, 20.0, 10.0, 3.0).0, "virajda");
        assert_eq!(viraj_durumu(&v, v[0].bit_m + 2.0, 10.0, 3.0).0, "virajda");
        assert_eq!(viraj_durumu(&v, v[0].bit_m + 5.0, 10.0, 3.0).0, "yok");
        let duz: Vec<(f64, f64)> = (0..80).map(|i| (40.0 + i as f64 * 0.5 / 111_132.92, 29.0)).collect();
        assert!(virajlar(&duz).is_empty());
    }

    #[test]
    fn yakin_virajlar_tek_kapali_aralik_olur() {
        // İki viraj arası 5 m (kapalı aralıklar arası 2 m < 8 m): tek aralık, ZED + LiDAR için 1'er kapat ve aç
        let v = vec![
            Viraj { bas_m: 20.0, bit_m: 30.0, merkez: (0.0, 0.0), aci: 90.0 },
            Viraj { bas_m: 35.0, bit_m: 45.0, merkez: (0.0, 0.0), aci: -90.0 },
        ];
        let rota: Vec<(f64, f64)> = (0..200).map(|i| (40.0 + i as f64 * 0.5 / 111_132.92, 29.0)).collect();
        let j = viraj_aksiyonlari(&rota, &v, 2.0, 1.0, None);
        let say = |t: &str| j.iter().filter(|a| a.2 == t).count();
        assert_eq!((say("engel_kapat"), say("lidar_kapat"), say("engel_ac"), say("lidar_ac")), (1, 1, 1, 1));
        // Uzak iki viraj: iki çift
        let v2 = vec![Viraj { bas_m: 20.0, bit_m: 30.0, merkez: (0.0, 0.0), aci: 90.0 }, Viraj { bas_m: 80.0, bit_m: 90.0, merkez: (0.0, 0.0), aci: 90.0 }];
        let j2 = viraj_aksiyonlari(&rota, &v2, 2.0, 1.0, None);
        assert_eq!(j2.iter().filter(|a| a.2 == "engel_kapat").count(), 2);
        // Kapatma virajdan 2 m önce olmalı: ilk nokta rotanın 18. metresinde
        let (s, _) = rota_boyu(&rota, (j[0].0, j[0].1)).unwrap();
        assert!((s - 18.0).abs() < 0.6, "kapatma 18. metrede olmalı: {s}");
    }

    #[test]
    fn park_alaninda_lidar_kapanir_zed_acilir_ve_icerdeki_virajlar_atlanir() {
        let v = vec![
            Viraj { bas_m: 20.0, bit_m: 30.0, merkez: (0.0, 0.0), aci: 90.0 },
            Viraj { bas_m: 80.0, bit_m: 90.0, merkez: (0.0, 0.0), aci: 90.0 },
        ];
        let rota: Vec<(f64, f64)> = (0..200).map(|i| (40.0 + i as f64 * 0.5 / 111_132.92, 29.0)).collect();
        let j = viraj_aksiyonlari(&rota, &v, 2.0, 1.0, Some(60.0));   // park girişi 60. metre
        // ilk viraj için 4 + park için 2; 80. metredeki viraj park içinde olduğundan atlanır
        assert_eq!(j.len(), 6, "{j:?}");
        let park: Vec<_> = j.iter().filter(|a| a.3 == "park").map(|a| a.2).collect();
        assert_eq!(park, vec!["lidar_kapat", "engel_ac"]);
        let noktalar: Vec<(f64, f64, String)> = j.iter().map(|a| (a.0, a.1, a.2.to_owned())).collect();
        // park girişinden sonra: LiDAR kapalı, ZED açık (varsayılan açıkken de, kapalıyken de açık kalır: engel_ac varsayılana döner)
        assert!(lidar_kapali_mi(&rota, &noktalar, 70.0));
        assert!(!engel_kapali_mi(&rota, &noktalar, 70.0, false));
        // viraj içinde: ikisi de kapalı; virajdan sonra ikisi de açık
        assert!(lidar_kapali_mi(&rota, &noktalar, 25.0) && engel_kapali_mi(&rota, &noktalar, 25.0, false));
        assert!(!lidar_kapali_mi(&rota, &noktalar, 40.0) && !engel_kapali_mi(&rota, &noktalar, 40.0, false));
    }

    #[test]
    fn park_girisine_uzanan_virajin_acma_davranisi_uretilmez() {
        // Viraj 50–70. metre, park girişi 71. metre: son viraj park girişine uzanır → LiDAR açılıp 1 m sonra kapanmasın
        let v = vec![Viraj { bas_m: 50.0, bit_m: 70.0, merkez: (0.0, 0.0), aci: 90.0 }];
        let rota: Vec<(f64, f64)> = (0..200).map(|i| (40.0 + i as f64 * 0.5 / 111_132.92, 29.0)).collect();
        let j = viraj_aksiyonlari(&rota, &v, 2.0, 1.0, Some(71.0));
        let turler: Vec<_> = j.iter().map(|a| a.2).collect();
        assert_eq!(turler, vec!["lidar_kapat", "engel_kapat", "lidar_kapat", "engel_ac"], "{turler:?}");
    }

    #[test]
    fn park_girisi_cizgiyi_iceri_kesen_rotada_bulunur() {
        // Giriş çizgisinin ortası ENU (22.31, -17.515); içeri yön (0.7242, 0.6896): 10 m geriden içeri yürü
        let (la0, lo0) = (40.7903189_f64, 29.5089511_f64);
        let kos = la0.to_radians().cos();
        let ll = |x: f64, y: f64| (la0 + y / 111_132.92, lo0 + x / (111_412.84 * kos));
        let (mx, my) = (22.31, -17.515);
        let iceri: Vec<(f64, f64)> = (0..40).map(|i| {
            let m = -10.0 + i as f64 * 0.5;
            ll(mx + 0.7242 * m, my + 0.6896 * m)
        }).collect();
        let s = park_girisi(&iceri).expect("içeri giriş bulunmalı");
        assert!((s - 10.0).abs() < 0.8, "giriş ~10. metrede: {s}");
        // ters yönde (dışarı) kesen rota giriş sayılmaz
        let mut disari = iceri.clone();
        disari.reverse();
        assert!(park_girisi(&disari).is_none());
    }

    #[test]
    fn engel_durumu_davranislardan_cikar_ve_varsayilana_doner() {
        let rota: Vec<(f64, f64)> = (0..200).map(|i| (40.0 + i as f64 * 0.5 / 111_132.92, 29.0)).collect();
        let nokta = |m: f64, t: &str| {
            let p = rota_noktasi(&rota, m);
            (p.0, p.1, t.to_owned())
        };
        let noktalar = vec![nokta(20.0, "engel_kapat"), nokta(40.0, "engel_ac")];
        // simülasyon gibi varsayılan açık
        assert!(!engel_kapali_mi(&rota, &noktalar, 10.0, false));
        assert!(engel_kapali_mi(&rota, &noktalar, 25.0, false));
        assert!(!engel_kapali_mi(&rota, &noktalar, 45.0, false));
        // araç varsayılanı (OGACA_ENGEL_KAPALI=1): engel_ac varsayılana, yani kapalıya döner
        assert!(engel_kapali_mi(&rota, &noktalar, 45.0, true));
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
