//! 3B ekranın ağır hesapları (eskiden tarayıcıda JavaScript ile yapılıyordu).
//!
//! - Araç ve duba modelleri (Wavefront OBJ, 6,7 MB metin) burada bir kez ayrıştırılır,
//!   indekslenir ve son koordinat çerçevesine çevrilir.
//! - Parkur: GPS → metre izdüşümü, zincirlere ayırma, kapalı adaların üçgenlenmesi
//!   (ear clipping), kenar şeritleri, hedef rota şeridi, duba dönüşüm matrisleri.
//! - LiDAR / Nav2 engel noktaları: köprü satırından bir kez ayrılıp ekran çerçevesine
//!   çevrilir; tarayıcı her yoklamada binlerce sayılık JSON ayrıştırmaz.
//!
//! Hepsi tek bir ikili biçimle gönderilir (küçük uçlu / little-endian):
//!
//! ```text
//! "OGB1" | u32 meta_uzunluğu | meta (UTF-8 JSON, 4'ün katına boşlukla tamamlanır) | veri
//! meta = {"bloklar": {"ad": [veri_içi_ofset_bayt, eleman_sayısı, "f32"|"u32"], ...}, ...}
//! ```
//!
//! JavaScript bloğu kopyasız `new Float32Array(tampon, ofset, sayı)` ile kullanır.

use std::collections::HashMap;

use crate::json;
use crate::js;

pub const M_DERECE_LAT: f64 = 111_320.0;

// ---------------------------------------------------------------- ikili paket

/// "OGB1" ikili paketi kurucusu.
#[derive(Default)]
pub struct IkiliPaket {
    bloklar: Vec<(String, usize, usize, &'static str)>,
    veri: Vec<u8>,
}

impl IkiliPaket {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn f32(&mut self, ad: &str, dizi: &[f32]) {
        let ofset = self.veri.len();
        self.veri.reserve(dizi.len() * 4);
        for d in dizi {
            self.veri.extend_from_slice(&d.to_le_bytes());
        }
        self.bloklar.push((ad.to_owned(), ofset, dizi.len(), "f32"));
    }

    pub fn u32(&mut self, ad: &str, dizi: &[u32]) {
        let ofset = self.veri.len();
        self.veri.reserve(dizi.len() * 4);
        for d in dizi {
            self.veri.extend_from_slice(&d.to_le_bytes());
        }
        self.bloklar.push((ad.to_owned(), ofset, dizi.len(), "u32"));
    }

    /// `ek_meta`: süslü parantezsiz ek JSON alanları (ör. `"surum":3,"boyut":{...}`) ya da boş.
    pub fn bitir(self, ek_meta: &str) -> Vec<u8> {
        let bloklar: Vec<String> = self
            .bloklar
            .iter()
            .map(|(ad, ofset, sayi, tur)| format!("{}:[{ofset},{sayi},\"{tur}\"]", js(ad)))
            .collect();
        let mut meta = format!("{{\"bloklar\":{{{}}}", bloklar.join(","));
        if !ek_meta.is_empty() {
            meta.push(',');
            meta.push_str(ek_meta);
        }
        meta.push('}');
        while meta.len() % 4 != 0 {
            meta.push(' ');
        }
        let mut cikti = Vec::with_capacity(8 + meta.len() + self.veri.len());
        cikti.extend_from_slice(b"OGB1");
        cikti.extend_from_slice(&(meta.len() as u32).to_le_bytes());
        cikti.extend_from_slice(meta.as_bytes());
        cikti.extend_from_slice(&self.veri);
        cikti
    }
}

fn sayi(x: f64) -> String {
    if x.is_finite() {
        format!("{x:.4}")
    } else {
        "0".into()
    }
}

// ---------------------------------------------------------------- OBJ

pub struct ObjParca {
    pub ad: String,
    pub konum: Vec<f32>,
    pub normal: Vec<f32>,
    pub indeks: Vec<u32>,
    anahtar: HashMap<(u32, u32), u32>,
}

impl ObjParca {
    fn yeni(ad: &str) -> Self {
        Self { ad: ad.to_owned(), konum: Vec::new(), normal: Vec::new(), indeks: Vec::new(), anahtar: HashMap::new() }
    }

    fn kose_ekle(&mut self, p: [f64; 3], n: [f64; 3]) -> u32 {
        let i = (self.konum.len() / 3) as u32;
        self.konum.extend([p[0] as f32, p[1] as f32, p[2] as f32]);
        self.normal.extend([n[0] as f32, n[1] as f32, n[2] as f32]);
        i
    }
}

pub struct Obj {
    pub parcalar: Vec<ObjParca>,
    /// Tüm `v` satırlarının sınırları (Y-yukarı çerçevede).
    pub min: [f64; 3],
    pub max: [f64; 3],
}

fn obj_indeks(belirtec: &str, sayi: usize) -> Option<usize> {
    let i: i64 = belirtec.parse().ok()?;
    let mutlak = if i < 0 { sayi as i64 + i } else { i - 1 };
    (0..sayi as i64).contains(&mutlak).then_some(mutlak as usize)
}

fn birim(v: [f64; 3]) -> [f64; 3] {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if l > 1e-12 {
        [v[0] / l, v[1] / l, v[2] / l]
    } else {
        [0.0, 1.0, 0.0]
    }
}

fn capraz(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn fark(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// Wavefront OBJ okur. CAD dosyaları Z-yukarı dışa aktarılır: (x, y, z) → (x, z, -y).
/// Çokgen yüzler yelpaze ile üçgenlenir. `tek_parca`: malzemeler tek geometride birleşir.
/// Köşe (konum, normal) çifti aynıysa paylaşılır (indeksli geometri). Normali eksik
/// yüzlere düz yüz normali verilir (three.js computeVertexNormals ile aynı görünüm).
pub fn obj_oku(metin: &str, tek_parca: bool) -> Obj {
    let mut v: Vec<[f64; 3]> = Vec::new();
    let mut vn: Vec<[f64; 3]> = Vec::new();
    let mut parcalar: Vec<ObjParca> = vec![ObjParca::yeni("varsayilan")];
    let mut sira: HashMap<String, usize> = HashMap::new();
    sira.insert("varsayilan".into(), 0);
    let mut aktif = 0usize;
    let mut kose: Vec<(usize, Option<usize>)> = Vec::with_capacity(8);

    let uc = |a: &mut std::str::SplitAsciiWhitespace| -> Option<[f64; 3]> {
        let x: f64 = a.next()?.parse().ok()?;
        let y: f64 = a.next()?.parse().ok()?;
        let z: f64 = a.next()?.parse().ok()?;
        Some([x, z, -y])
    };

    for satir in metin.lines() {
        let mut a = satir.split_ascii_whitespace();
        match a.next() {
            Some("v") => {
                if let Some(p) = uc(&mut a) {
                    v.push(p);
                }
            }
            Some("vn") => {
                if let Some(n) = uc(&mut a) {
                    vn.push(n);
                }
            }
            Some("usemtl") if !tek_parca => {
                let ad = satir.trim_start()["usemtl".len()..].trim();
                aktif = *sira.entry(ad.to_owned()).or_insert_with(|| {
                    parcalar.push(ObjParca::yeni(ad));
                    parcalar.len() - 1
                });
            }
            Some("f") => {
                kose.clear();
                let mut gecerli = true;
                for b in a {
                    let mut p = b.split('/');
                    let pi = p.next().and_then(|s| obj_indeks(s, v.len()));
                    let _ = p.next();
                    let ni = p.next().filter(|s| !s.is_empty()).and_then(|s| obj_indeks(s, vn.len()));
                    match pi {
                        Some(pi) => kose.push((pi, ni)),
                        None => gecerli = false,
                    }
                }
                if !gecerli || kose.len() < 3 {
                    continue;
                }
                let parca = &mut parcalar[aktif];
                for k in 1..kose.len() - 1 {
                    let uclu = [kose[0], kose[k], kose[k + 1]];
                    if uclu.iter().all(|(_, n)| n.is_some()) {
                        for (pi, ni) in uclu {
                            let ni = ni.unwrap_or_default();
                            let anahtar = (pi as u32, ni as u32);
                            let i = match parca.anahtar.get(&anahtar) {
                                Some(i) => *i,
                                None => {
                                    let i = parca.kose_ekle(v[pi], vn[ni]);
                                    parca.anahtar.insert(anahtar, i);
                                    i
                                }
                            };
                            parca.indeks.push(i);
                        }
                    } else {
                        let (a, b, c) = (v[uclu[0].0], v[uclu[1].0], v[uclu[2].0]);
                        let n = birim(capraz(fark(b, a), fark(c, a)));
                        for p in [a, b, c] {
                            let i = parca.kose_ekle(p, n);
                            parca.indeks.push(i);
                        }
                    }
                }
            }
            _ => {}
        }
    }

    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for p in &v {
        for k in 0..3 {
            min[k] = min[k].min(p[k]);
            max[k] = max[k].max(p[k]);
        }
    }
    parcalar.retain(|p| !p.indeks.is_empty());
    Obj { parcalar, min, max }
}

/// Malzeme görünüşü (OBJ ile .mtl gelmediği için CAD malzeme adından).
#[derive(Debug, PartialEq)]
pub struct Malzeme {
    pub renk: u32,
    pub puruz: f64,
    pub metal: f64,
    /// `Some(opaklık)`: yarı saydam (derinlik yazmaz).
    pub saydam: Option<f64>,
}

fn tr_kucuk(metin: &str) -> String {
    metin.replace('I', "ı").replace('İ', "i").to_lowercase()
}

pub fn malzeme(ad: &str) -> Malzeme {
    let a = tr_kucuk(ad);
    let m = |renk: u32| Malzeme { renk, puruz: 0.5, metal: 0.1, saydam: None };
    if a.contains("mavi") {
        return Malzeme { puruz: 0.35, ..m(0x2459c8) };
    }
    if a.contains("yeşil") {
        return m(0x2f9e55);
    }
    if a.contains("siyah") {
        return Malzeme { puruz: 0.6, ..m(0x1b1d20) };
    }
    if a.contains("sarı") {
        return m(0xf2c230);
    }
    if a.contains("kırmızı") {
        return m(0xd8322d);
    }
    if a.contains("saydam") {
        return Malzeme { puruz: 0.2, saydam: Some(0.45), ..m(0x9aa3ad) };
    }
    if a.contains("kumaş") {
        return Malzeme { puruz: 0.9, ..m(0xc9b08a) };
    }
    if a.contains("çelik") || a.contains("demir") {
        return Malzeme { puruz: 0.35, metal: 0.75, ..m(0xb8bec6) };
    }
    if let Some(i) = a.find("opaque(") {
        let ic = &a[i + "opaque(".len()..];
        if let Some(son) = ic.find(')') {
            let r: Vec<u32> = ic[..son].split(',').filter_map(|s| s.trim().parse().ok()).collect();
            if r.len() == 3 && r.iter().all(|c| *c <= 255) {
                return m((r[0] << 16) | (r[1] << 8) | r[2]);
            }
        }
    }
    m(0xd9dde2)
}

/// Araç modeli: cm → m, taban zemine, merkez ortada, uzun eksen (X) araç ileri eksenine (-Z).
/// (sahne.js'teki `ic.scale(0.01)` + `rotation.y = +90°` dönüşümünün aynısı.)
pub fn arac_modeli_ikili(metin: &str) -> Vec<u8> {
    let obj = obj_oku(metin, false);
    let (min, max) = (obj.min, obj.max);
    if !min[0].is_finite() {
        return IkiliPaket::new().bitir("\"parcalar\":[],\"boyut\":null");
    }
    let (cx, cz) = ((min[0] + max[0]) / 2.0, (min[2] + max[2]) / 2.0);
    let mut paket = IkiliPaket::new();
    let mut parcalar = Vec::new();
    for (i, p) in obj.parcalar.iter().enumerate() {
        let mut konum = Vec::with_capacity(p.konum.len());
        for k in p.konum.chunks_exact(3) {
            let (x, y, z) = (f64::from(k[0]), f64::from(k[1]), f64::from(k[2]));
            konum.extend([(0.01 * (z - cz)) as f32, (0.01 * (y - min[1])) as f32, (-0.01 * (x - cx)) as f32]);
        }
        let mut normal = Vec::with_capacity(p.normal.len());
        for n in p.normal.chunks_exact(3) {
            normal.extend([n[2], n[1], -n[0]]);
        }
        paket.f32(&format!("p{i}_konum"), &konum);
        paket.f32(&format!("p{i}_normal"), &normal);
        paket.u32(&format!("p{i}_indeks"), &p.indeks);
        let m = malzeme(&p.ad);
        parcalar.push(format!(
            "{{\"ad\":{},\"renk\":{},\"puruz\":{},\"metal\":{},\"saydam\":{}}}",
            js(&p.ad),
            m.renk,
            m.puruz,
            m.metal,
            m.saydam.map_or("null".into(), |o| o.to_string())
        ));
    }
    paket.bitir(&format!(
        "\"parcalar\":[{}],\"boyut\":{{\"boy\":{},\"genislik\":{},\"yukseklik\":{}}}",
        parcalar.join(","),
        sayi((max[0] - min[0]) / 100.0),
        sayi((max[2] - min[2]) / 100.0),
        sayi((max[1] - min[1]) / 100.0)
    ))
}

/// Duba modeli (metre, Z-yukarı): tek indeksli geometri.
pub fn bariyer_modeli_ikili(metin: &str) -> Vec<u8> {
    let obj = obj_oku(metin, true);
    let mut paket = IkiliPaket::new();
    if let Some(p) = obj.parcalar.first() {
        paket.f32("konum", &p.konum);
        paket.f32("normal", &p.normal);
        paket.u32("indeks", &p.indeks);
    }
    paket.bitir("")
}

// ---------------------------------------------------------------- parkur

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Xz {
    pub x: f64,
    pub z: f64,
}

fn uzak(a: Xz, b: Xz) -> f64 {
    (b.x - a.x).hypot(b.z - a.z)
}

/// Sahnenin yerel düzlem izdüşümü (sahne.js `izdus`).
#[derive(Clone, Copy, Debug)]
pub struct Izdusum {
    pub lat0: f64,
    pub lon0: f64,
    kos: f64,
}

impl Izdusum {
    pub fn yeni(lat0: f64, lon0: f64) -> Self {
        Self { lat0, lon0, kos: lat0.to_radians().cos() }
    }

    pub fn xz(&self, (lat, lon): (f64, f64)) -> Xz {
        Xz { x: (lon - self.lon0) * M_DERECE_LAT * self.kos, z: -(lat - self.lat0) * M_DERECE_LAT }
    }
}

/// Sınırlayıcı kutunun ortası (sahne.js `parkurYukle` ile aynı).
fn kutu_ortasi(noktalar: &[(f64, f64)]) -> Option<(f64, f64)> {
    let mut s = [f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY];
    for &(la, lo) in noktalar {
        s[0] = s[0].min(la);
        s[1] = s[1].max(la);
        s[2] = s[2].min(lo);
        s[3] = s[3].max(lo);
    }
    s[0].is_finite().then(|| ((s[0] + s[1]) / 2.0, (s[2] + s[3]) / 2.0))
}

const ZINCIR_ARALIGI_M: f64 = 2.0;
const ADA_KAPANMA_M: f64 = 2.0;
const ADA_YUKSEKLIK_M: f64 = 0.16;
const SERIT_ATLAMA_M: f64 = 6.0;

/// Ardışık noktalar arası `ZINCIR_ARALIGI_M`'den büyükse yeni zincir.
pub fn zincirlere_ayir(noktalar: &[Xz]) -> Vec<Vec<Xz>> {
    let mut zincirler = Vec::new();
    let mut suanki: Vec<Xz> = Vec::new();
    for &p in noktalar {
        if let Some(&o) = suanki.last() {
            if uzak(o, p) > ZINCIR_ARALIGI_M {
                zincirler.push(std::mem::take(&mut suanki));
            }
        }
        suanki.push(p);
    }
    if !suanki.is_empty() {
        zincirler.push(suanki);
    }
    zincirler
}

fn kapali_mi(z: &[Xz]) -> bool {
    z.len() >= 20 && uzak(z[0], z[z.len() - 1]) < ADA_KAPANMA_M
}

/// Çoklu çizgiden düz şerit (ribbon) üçgenleri, y yüksekliğinde. 6 m'den uzun
/// (rota içi atlama) parçalar çizilmez. sahne.js `seritGeo` ile aynı.
pub fn serit(cizgiler: &[Vec<Xz>], genislik: f64, y: f64) -> Vec<f32> {
    let mut cikti = Vec::new();
    let yari = genislik / 2.0;
    for c in cizgiler {
        if c.len() < 2 {
            continue;
        }
        let kenar: Vec<([f64; 2], [f64; 2])> = (0..c.len())
            .map(|i| {
                let a = c[i.saturating_sub(1)];
                let b = c[(i + 1).min(c.len() - 1)];
                let (mut dx, mut dz) = (b.x - a.x, b.z - a.z);
                let l = dx.hypot(dz);
                let l = if l > 0.0 { l } else { 1.0 };
                dx /= l;
                dz /= l;
                ([c[i].x - dz * yari, c[i].z + dx * yari], [c[i].x + dz * yari, c[i].z - dx * yari])
            })
            .collect();
        for i in 0..c.len() - 1 {
            if uzak(c[i], c[i + 1]) > SERIT_ATLAMA_M {
                continue;
            }
            let (l1, r1) = kenar[i];
            let (l2, r2) = kenar[i + 1];
            for p in [l1, r1, l2, l2, r1, r2] {
                cikti.extend([p[0] as f32, y as f32, p[1] as f32]);
            }
        }
    }
    cikti
}

fn alan2(p: &[Xz]) -> f64 {
    let mut a = 0.0;
    for i in 0..p.len() {
        let (q, r) = (p[i], p[(i + 1) % p.len()]);
        a += q.x * r.z - r.x * q.z;
    }
    a
}

fn yon2(a: Xz, b: Xz, c: Xz) -> f64 {
    (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x)
}

fn ucgen_icinde(p: Xz, a: Xz, b: Xz, c: Xz) -> bool {
    let (d1, d2, d3) = (yon2(a, b, p), yon2(b, c, p), yon2(c, a, p));
    d1 >= -1e-12 && d2 >= -1e-12 && d3 >= -1e-12
}

/// Basit çokgeni kulak kırpma (ear clipping) ile üçgenler. Dönen indeksler girişe göredir.
/// Kendini kesen çokgende kulak bulunamazsa kalan kısım yelpaze ile kapatılır.
pub fn ucgenle(p: &[Xz]) -> Vec<[usize; 3]> {
    let mut sira: Vec<usize> = Vec::with_capacity(p.len());
    for i in 0..p.len() {
        if sira.last().is_none_or(|&s| uzak(p[s], p[i]) > 1e-6) {
            sira.push(i);
        }
    }
    while sira.len() > 1 && uzak(p[sira[0]], p[*sira.last().unwrap()]) <= 1e-6 {
        sira.pop();
    }
    if sira.len() < 3 {
        return Vec::new();
    }
    let alt: Vec<Xz> = sira.iter().map(|&i| p[i]).collect();
    if alan2(&alt) < 0.0 {
        sira.reverse();
    }
    let mut ucgenler = Vec::with_capacity(sira.len() - 2);
    let mut deneme = 0usize;
    let mut i = 0usize;
    while sira.len() > 3 {
        let n = sira.len();
        let (ia, ib, ic) = (sira[(i + n - 1) % n], sira[i % n], sira[(i + 1) % n]);
        let (a, b, c) = (p[ia], p[ib], p[ic]);
        let dis_bukey = yon2(a, b, c) > 1e-12;
        let kulak = dis_bukey
            && !sira.iter().any(|&j| {
                j != ia && j != ib && j != ic && {
                    let q = p[j];
                    uzak(q, a) > 1e-9 && uzak(q, b) > 1e-9 && uzak(q, c) > 1e-9 && ucgen_icinde(q, a, b, c)
                }
            });
        if kulak {
            ucgenler.push([ia, ib, ic]);
            sira.remove(i % n);
            deneme = 0;
            i = i.saturating_sub(1);
        } else if yon2(a, b, c).abs() <= 1e-12 {
            // Doğrusal köşe: üçgen üretmeden çıkar
            sira.remove(i % n);
            deneme = 0;
        } else {
            i += 1;
            deneme += 1;
            if deneme > n {
                // Kendini kesen çokgen: yelpaze ile kapat
                for k in 1..sira.len() - 1 {
                    ucgenler.push([sira[0], sira[k], sira[k + 1]]);
                }
                return ucgenler;
            }
        }
        if i >= sira.len() {
            i = 0;
        }
    }
    if sira.len() == 3 && yon2(p[sira[0]], p[sira[1]], p[sira[2]]).abs() > 1e-12 {
        ucgenler.push([sira[0], sira[1], sira[2]]);
    }
    ucgenler
}

/// Kapalı ada: üst kapak (y = yükseklik, normal +Y) ve yan duvarlar (dışa bakan normal).
/// Üçgenler three.js'in ön yüz kuralına (saat yönünün tersi) göre dizilir.
fn ada_geometrisi(ada: &[Xz], ust: &mut (Vec<f32>, Vec<f32>), yan: &mut (Vec<f32>, Vec<f32>)) {
    let h = ADA_YUKSEKLIK_M;
    let ekle = |hedef: &mut (Vec<f32>, Vec<f32>), uclu: [[f64; 3]; 3], istenen: [f64; 3]| {
        let n = capraz(fark(uclu[1], uclu[0]), fark(uclu[2], uclu[0]));
        let uclu = if n[0] * istenen[0] + n[1] * istenen[1] + n[2] * istenen[2] < 0.0 {
            [uclu[0], uclu[2], uclu[1]]
        } else {
            uclu
        };
        for p in uclu {
            hedef.0.extend([p[0] as f32, p[1] as f32, p[2] as f32]);
            hedef.1.extend([istenen[0] as f32, istenen[1] as f32, istenen[2] as f32]);
        }
    };
    for [a, b, c] in ucgenle(ada) {
        let k = |p: Xz| [p.x, h, p.z];
        ekle(ust, [k(ada[a]), k(ada[b]), k(ada[c])], [0.0, 1.0, 0.0]);
    }
    let yonlu: Vec<Xz> = if alan2(ada) < 0.0 { ada.iter().rev().copied().collect() } else { ada.to_vec() };
    for i in 0..yonlu.len() {
        let (a, b) = (yonlu[i], yonlu[(i + 1) % yonlu.len()]);
        let l = uzak(a, b);
        if l <= 1e-6 {
            continue;
        }
        let n = [(b.z - a.z) / l, 0.0, -(b.x - a.x) / l];
        let (a0, b0, b1, a1) = ([a.x, 0.0, a.z], [b.x, 0.0, b.z], [b.x, h, b.z], [a.x, h, a.z]);
        ekle(yan, [a0, b0, b1], n);
        ekle(yan, [a0, b1, a1], n);
    }
}

/// Duba örnek matrisleri: Y ekseni etrafında yön (ENU, x'ten saat yönünün tersi) + konum.
/// three.js Matrix4 sütun öncelikli sırası.
fn duba_matrisi(p: Xz, yon_deg: f64) -> [f32; 16] {
    let (s, c) = yon_deg.to_radians().sin_cos();
    [
        c as f32, 0.0, -s as f32, 0.0, //
        0.0, 1.0, 0.0, 0.0, //
        s as f32, 0.0, c as f32, 0.0, //
        p.x as f32, 0.0, p.z as f32, 1.0,
    ]
}

pub struct ParkurGirdi<'a> {
    pub kenarlar: &'a [(f64, f64)],
    pub hedef: &'a [(f64, f64)],
    /// (lat, lon, yön°, renk 0=kırmızı 1=beyaz)
    pub bariyerler: &'a [(f64, f64, f64, u8)],
    /// Verilirse izdüşüm merkezi bu olur (yalnız hedef rota yeniden kurulurken).
    pub merkez: Option<(f64, f64)>,
}

/// Parkurun hazır geometrisi (sahne.js `parkurYukle` + `_hedefRotaKur` + `bariyerlerGoster`).
pub fn parkur_ikili(g: &ParkurGirdi) -> Vec<u8> {
    let (lat0, lon0) = g
        .merkez
        .or_else(|| kutu_ortasi(g.kenarlar))
        .or_else(|| kutu_ortasi(g.hedef))
        .unwrap_or((40.79, 29.509));
    let iz = Izdusum::yeni(lat0, lon0);
    let kenar: Vec<Xz> = g.kenarlar.iter().map(|&p| iz.xz(p)).collect();
    let hedef: Vec<Xz> = g.hedef.iter().map(|&p| iz.xz(p)).collect();

    let kaynak = if kenar.is_empty() { &hedef } else { &kenar };
    let mut s = [f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY];
    for p in kaynak {
        s[0] = s[0].min(p.x);
        s[1] = s[1].max(p.x);
        s[2] = s[2].min(p.z);
        s[3] = s[3].max(p.z);
    }
    if !s[0].is_finite() {
        s = [-50.0, 50.0, -50.0, 50.0];
    }
    let kosegen = (s[1] - s[0]).hypot(s[3] - s[2]);
    let kosegen = if kosegen > 0.0 { kosegen } else { 100.0 };

    let mut adalar = Vec::new();
    let mut cizgiler = Vec::new();
    for z in zincirlere_ayir(&kenar) {
        if z.len() < 2 {
            continue;
        }
        if kapali_mi(&z) {
            let mut c = z.clone();
            c.push(z[0]);
            adalar.push(z);
            cizgiler.push(c);
        } else {
            cizgiler.push(z);
        }
    }
    let mut ust = (Vec::new(), Vec::new());
    let mut yan = (Vec::new(), Vec::new());
    for ada in &adalar {
        ada_geometrisi(ada, &mut ust, &mut yan);
    }

    let (park, toplam) = park_ve_toplam(&hedef, s);

    let mut paket = IkiliPaket::new();
    paket.f32("ada_ust", &ust.0);
    paket.f32("ada_ust_normal", &ust.1);
    paket.f32("ada_yan", &yan.0);
    paket.f32("ada_yan_normal", &yan.1);
    paket.f32("cizgi", &serit(&cizgiler, 0.2, 0.03));
    paket.f32("hedef", &serit(std::slice::from_ref(&hedef), 0.55, 0.05));
    for renk in [0u8, 1] {
        let m: Vec<f32> = g
            .bariyerler
            .iter()
            .filter(|b| b.3 == renk)
            .flat_map(|&(la, lo, yon, _)| duba_matrisi(iz.xz((la, lo)), yon))
            .collect();
        paket.f32(&format!("duba_{renk}"), &m);
    }
    paket.bitir(&format!(
        "\"merkez\":[{lat0:.9},{lon0:.9}],\"sinir\":{{\"minX\":{},\"maxX\":{},\"minZ\":{},\"maxZ\":{},\"kosegen\":{}}},\"park\":{{\"x\":{},\"z\":{},\"yon\":{}}},\"toplam\":{},\"hedef_sayisi\":{},\"kenar_sayisi\":{}",
        sayi(s[0]),
        sayi(s[1]),
        sayi(s[2]),
        sayi(s[3]),
        sayi(kosegen),
        sayi(park.0.x),
        sayi(park.0.z),
        sayi(park.1),
        sayi(toplam),
        hedef.len(),
        kenar.len()
    ))
}

/// Konum yokken aracın durduğu yer (rota başı, 8. noktaya bakar) ve rota uzunluğu.
fn park_ve_toplam(hedef: &[Xz], s: [f64; 4]) -> ((Xz, f64), f64) {
    let toplam: f64 = hedef.windows(2).map(|w| uzak(w[0], w[1])).sum();
    if hedef.len() >= 2 {
        let (a, b) = (hedef[0], hedef[(hedef.len() - 1).min(8)]);
        ((a, (b.x - a.x).atan2(-(b.z - a.z))), toplam)
    } else {
        ((Xz { x: (s[0] + s[1]) / 2.0, z: (s[2] + s[3]) / 2.0 }, 0.0), toplam)
    }
}

// ---------------------------------------------------------------- LiDAR ve engel noktaları

const LIDAR_EN_COK: usize = 4000;
const ENGEL_EN_COK: usize = 1500;
/// LiDAR'ın zeminden yüksekliği (m); sahne.js'teki ile aynı.
const LIDAR_YUKSEKLIK_M: f64 = 1.25;

/// Köprü satırını çekirdek JSON ile sondaki `"lidar"` / `"engel"` dizilerine ayırır.
/// Köprü (operator_telemetry_bridge) bu iki alanı her zaman satırın sonuna yazar.
/// Dönen ikinci değer `"lidar":[...],"engel":[...]` kuyruğudur (değişiklik karşılaştırması için).
pub fn telemetri_ayir(satir: &str) -> (String, Option<&str>) {
    match satir.rfind(",\"lidar\":") {
        Some(i) if satir.ends_with('}') => (format!("{}}}", &satir[..i]), Some(&satir[i + 1..satir.len() - 1])),
        _ => (satir.to_owned(), None),
    }
}

/// `"lidar":[[x,y,z],..],"engel":[[x,y],..]` kuyruğundan ekran çerçevesinde nokta tamponları.
/// Araç çerçevesi (x ileri, y sol) → three.js araç grubu (x sağ, y yukarı, -z ileri).
pub fn lidar_ikili(kuyruk: &str, surum: u64) -> Result<Vec<u8>, String> {
    let deger = json::coz(&format!("{{{kuyruk}}}"))?;
    let mut konum = Vec::new();
    let mut renk = Vec::new();
    if let Some(dizi) = deger.al("lidar").and_then(json::Json::dizi) {
        for p in dizi.iter().take(LIDAR_EN_COK) {
            let Some(p) = p.dizi() else { continue };
            let (Some(x), Some(y), Some(z)) = (
                p.first().and_then(json::Json::sayi),
                p.get(1).and_then(json::Json::sayi),
                p.get(2).and_then(json::Json::sayi),
            ) else {
                continue;
            };
            // 2D: yere yassıtılır; zeminden yükseklik yalnız tonla gösterilir
            konum.extend([-y as f32, 0.05, -x as f32]);
            let yer = z + LIDAR_YUKSEKLIK_M;
            renk.extend(if yer < 0.15 { [0.45f32, 0.5, 0.56] } else { [0.35, 0.78, 0.92] });
        }
    }
    let mut engel = Vec::new();
    if let Some(dizi) = deger.al("engel").and_then(json::Json::dizi) {
        for p in dizi.iter().take(ENGEL_EN_COK) {
            let Some(p) = p.dizi() else { continue };
            if let (Some(x), Some(y)) = (p.first().and_then(json::Json::sayi), p.get(1).and_then(json::Json::sayi)) {
                engel.extend([-y as f32, 0.09, -x as f32]);
            }
        }
    }
    let mut paket = IkiliPaket::new();
    paket.f32("lidar", &konum);
    paket.f32("lidar_renk", &renk);
    paket.f32("engel", &engel);
    Ok(paket.bitir(&format!("\"surum\":{surum}")))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Paketi çözer: (meta, blok adı → f32 dizisi).
    fn coz(paket: &[u8]) -> (json::Json, HashMap<String, Vec<f32>>) {
        assert_eq!(&paket[..4], b"OGB1");
        let n = u32::from_le_bytes(paket[4..8].try_into().unwrap()) as usize;
        assert_eq!((8 + n) % 4, 0, "veri 4 bayta hizalı başlamalı");
        let meta = json::coz(std::str::from_utf8(&paket[8..8 + n]).unwrap()).unwrap();
        let veri = &paket[8 + n..];
        let mut bloklar = HashMap::new();
        if let Some(json::Json::Nesne(alanlar)) = meta.al("bloklar") {
            for (ad, b) in alanlar {
                let b = b.dizi().unwrap();
                let (ofset, sayi) = (b[0].sayi().unwrap() as usize, b[1].sayi().unwrap() as usize);
                assert_eq!(ofset % 4, 0);
                let d: Vec<f32> = veri[ofset..ofset + sayi * 4]
                    .chunks_exact(4)
                    .map(|c| f32::from_le_bytes(c.try_into().unwrap()))
                    .collect();
                bloklar.insert(ad.clone(), d);
            }
        }
        (meta, bloklar)
    }

    #[test]
    fn paket_bicimi_hizali_ve_cozulebilir() {
        let mut p = IkiliPaket::new();
        p.f32("a", &[1.0, 2.5]);
        p.u32("b", &[7]);
        let (meta, b) = coz(&p.bitir("\"x\":1"));
        assert_eq!(meta.al("x").and_then(json::Json::sayi), Some(1.0));
        assert_eq!(b["a"], vec![1.0, 2.5]);
        assert_eq!(b["b"][0].to_bits(), 7);
    }

    const KUP: &str = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvn 0 0 1\nusemtl Toz_Boya_(Mavi)\nf 1//1 2//1 3//1 4//1\nusemtl X\nf -4 -3 -2\n";

    #[test]
    fn obj_yelpaze_indeks_ve_eksik_normal() {
        let o = obj_oku(KUP, false);
        assert_eq!(o.parcalar.len(), 2);
        let mavi = &o.parcalar[0];
        assert_eq!(mavi.ad, "Toz_Boya_(Mavi)");
        // Dörtgen → 2 üçgen, 4 paylaşılan köşe
        assert_eq!(mavi.indeks, vec![0, 1, 2, 0, 2, 3]);
        assert_eq!(mavi.konum.len(), 12);
        // Z-yukarı → Y-yukarı: (x, y, z) → (x, z, -y); v3 = (1,1,0) → (1,0,-1)
        assert_eq!(&mavi.konum[6..9], &[1.0, 0.0, -1.0]);
        // vn (0,0,1) → (0,1,0)
        assert_eq!(&mavi.normal[0..3], &[0.0, 1.0, 0.0]);
        // Negatif indeksli, normalsiz yüz: düz yüz normali (yukarı)
        let x = &o.parcalar[1];
        assert_eq!(x.indeks.len(), 3);
        let n = &x.normal[0..3];
        assert!((n[1] - 1.0).abs() < 1e-6, "{n:?}");
        assert_eq!(o.min, [0.0, 0.0, -1.0]);
    }

    #[test]
    fn obj_bozuk_satirlar_atlanir() {
        let o = obj_oku("v 0 0 0\nv 1 0 0\nf 1 2 9\nf 1 2\nf x y z\n", false);
        assert!(o.parcalar.is_empty());
    }

    #[test]
    fn malzeme_adlari() {
        assert_eq!(malzeme("Toz_Boya_(Mavi)").renk, 0x2459c8);
        assert_eq!(malzeme("Plastik_-_Yarı_Saydam_Mat_(Gri)").saydam, Some(0.45));
        assert_eq!(malzeme("Çelik_-_Saten").metal, 0.75);
        assert_eq!(malzeme("Demir_-_Cilalanmış").metal, 0.75);
        assert_eq!(malzeme("Toz_Boya_(Kırmızı)").renk, 0xd8322d);
        assert_eq!(malzeme("Toz_Boya_(Sarı)").renk, 0xf2c230);
        assert_eq!(malzeme("Opaque(202,209,238)").renk, (202 << 16) | (209 << 8) | 238);
        assert_eq!(malzeme("bilinmeyen").renk, 0xd9dde2);
        // Türkçe büyük I: "KIRMIZI" → "kırmızı"
        assert_eq!(malzeme("KIRMIZI").renk, 0xd8322d);
    }

    #[test]
    fn arac_modeli_cerceve_donusumu() {
        // 200 cm boy (X), 100 cm en (Y → -Z), 50 cm yükseklik (Z → Y)
        let obj = "v 0 0 0\nv 200 0 0\nv 200 100 0\nv 0 100 50\nvn 1 0 0\nf 1//1 2//1 3//1\nf 1//1 3//1 4//1\n";
        let (meta, b) = coz(&arac_modeli_ikili(obj));
        let boyut = meta.al("boyut").unwrap();
        assert_eq!(boyut.al("boy").and_then(json::Json::sayi), Some(2.0));
        assert_eq!(boyut.al("genislik").and_then(json::Json::sayi), Some(1.0));
        assert_eq!(boyut.al("yukseklik").and_then(json::Json::sayi), Some(0.5));
        let k = &b["p0_konum"];
        // v1 (0,0,0) → Y-yukarı (0,0,-0); merkez (100, -50) → (0.01*(-0+50), 0, -0.01*(0-100)) = (0.5, 0, 1.0)
        assert!((k[0] - 0.5).abs() < 1e-6 && k[1].abs() < 1e-6 && (k[2] - 1.0).abs() < 1e-6, "{k:?}");
        // Normal (1,0,0) → Y-yukarı (1,0,-0) → dönüş (nz, ny, -nx) = (0, 0, -1): araç önü -Z
        let n = &b["p0_normal"];
        assert!((n[2] + 1.0).abs() < 1e-6, "{n:?}");
    }

    #[test]
    fn kare_ucgenleme_ve_alan() {
        let kare = [Xz { x: 0.0, z: 0.0 }, Xz { x: 1.0, z: 0.0 }, Xz { x: 1.0, z: 1.0 }, Xz { x: 0.0, z: 1.0 }];
        let u = ucgenle(&kare);
        assert_eq!(u.len(), 2);
        let alan: f64 = u.iter().map(|[a, b, c]| yon2(kare[*a], kare[*b], kare[*c]).abs() / 2.0).sum();
        assert!((alan - 1.0).abs() < 1e-9);
    }

    #[test]
    fn icbukey_cokgen_ucgenleme_alani_korur() {
        // "U" biçimli (içbükey) çokgen, saat yönünde verilir
        let u_bicim: Vec<Xz> = [(0., 0.), (0., 3.), (1., 3.), (1., 1.), (2., 1.), (2., 3.), (3., 3.), (3., 0.)]
            .iter()
            .map(|&(x, z)| Xz { x, z })
            .collect();
        let ucgenler = ucgenle(&u_bicim);
        assert_eq!(ucgenler.len(), u_bicim.len() - 2);
        let alan: f64 = ucgenler.iter().map(|[a, b, c]| yon2(u_bicim[*a], u_bicim[*b], u_bicim[*c]).abs() / 2.0).sum();
        assert!((alan - 7.0).abs() < 1e-9, "alan {alan}");
        // Hiçbir üçgen çokgen dışına (oyuğa) taşmamalı: (1.5, 2) noktası oyukta
        let oyuk = Xz { x: 1.5, z: 2.0 };
        assert!(!ucgenler.iter().any(|[a, b, c]| {
            let (a, b, c) = (u_bicim[*a], u_bicim[*b], u_bicim[*c]);
            let (a, b, c) = if yon2(a, b, c) < 0.0 { (a, c, b) } else { (a, b, c) };
            ucgen_icinde(oyuk, a, b, c)
        }));
    }

    #[test]
    fn tekrarli_ve_dogrusal_noktalar() {
        let p: Vec<Xz> = [(0., 0.), (0., 0.), (1., 0.), (2., 0.), (2., 2.), (0., 2.), (0., 0.)]
            .iter()
            .map(|&(x, z)| Xz { x, z })
            .collect();
        let u = ucgenle(&p);
        let alan: f64 = u.iter().map(|[a, b, c]| yon2(p[*a], p[*b], p[*c]).abs() / 2.0).sum();
        assert!((alan - 4.0).abs() < 1e-9, "alan {alan}");
        assert!(ucgenle(&p[..2]).is_empty());
    }

    #[test]
    fn ada_ust_yukari_yan_disa_bakar() {
        let ada: Vec<Xz> = [(0., 0.), (4., 0.), (4., 4.), (0., 4.)].iter().map(|&(x, z)| Xz { x, z }).collect();
        let mut ust = (Vec::new(), Vec::new());
        let mut yan = (Vec::new(), Vec::new());
        ada_geometrisi(&ada, &mut ust, &mut yan);
        // Her üçgenin sarım normali istenen normalle aynı yönde
        for (konum, normal) in [(&ust.0, &ust.1), (&yan.0, &yan.1)] {
            for (t, n) in konum.chunks_exact(9).zip(normal.chunks_exact(9)) {
                let p = |i: usize| [f64::from(t[i]), f64::from(t[i + 1]), f64::from(t[i + 2])];
                let c = capraz(fark(p(3), p(0)), fark(p(6), p(0)));
                let d = c[0] * f64::from(n[0]) + c[1] * f64::from(n[1]) + c[2] * f64::from(n[2]);
                assert!(d > 0.0, "ters sarım {t:?}");
            }
        }
        // Yan normaller merkezden dışa
        for (t, n) in yan.0.chunks_exact(3).zip(yan.1.chunks_exact(3)) {
            let disa = (f64::from(t[0]) - 2.0) * f64::from(n[0]) + (f64::from(t[2]) - 2.0) * f64::from(n[2]);
            assert!(disa > 0.0);
        }
        assert_eq!(ust.0.len(), 2 * 9);
        assert_eq!(yan.0.len(), 4 * 2 * 9);
    }

    #[test]
    fn serit_atlamalari_cizmez() {
        let c = vec![Xz { x: 0.0, z: 0.0 }, Xz { x: 1.0, z: 0.0 }, Xz { x: 20.0, z: 0.0 }];
        let s = serit(&[c], 0.2, 0.03);
        assert_eq!(s.len(), 6 * 3, "yalnız ilk parça (ikincisi 19 m atlama)");
        assert!(s.chunks_exact(3).all(|p| (p[1] - 0.03).abs() < 1e-6));
        // Sol kenar +z tarafında değil: yön (1,0) için sol = (x, z + 0.1)
        assert!((s[2] - 0.1).abs() < 1e-6, "{:?}", &s[..3]);
    }

    #[test]
    fn parkur_zincir_ada_ve_dubalar() {
        let lat0: f64 = 40.79;
        let k = M_DERECE_LAT * lat0.to_radians().cos();
        // 20 noktalık kapalı kare (ada) + 2 noktalık açık çizgi (uzakta)
        let mut kenar: Vec<(f64, f64)> = Vec::new();
        for i in 0..20 {
            let t = i as f64 / 20.0 * 4.0;
            let (x, z) = match t as usize {
                0 => (t * 8.0, 0.0),
                1 => (8.0, (t - 1.0) * 8.0),
                2 => (8.0 - (t - 2.0) * 8.0, 8.0),
                _ => (0.0, 8.0 - (t - 3.0) * 8.0),
            };
            kenar.push((lat0 - z / M_DERECE_LAT, 29.5 + x / k));
        }
        kenar.push((lat0 - 50.0 / M_DERECE_LAT, 29.5 + 50.0 / k));
        kenar.push((lat0 - 51.0 / M_DERECE_LAT, 29.5 + 50.0 / k));
        let hedef = [(lat0, 29.5), (lat0 - 1.0 / M_DERECE_LAT, 29.5)];
        let dubalar = [(lat0, 29.5, 90.0, 0u8), (lat0, 29.5, 0.0, 1u8), (lat0, 29.5, 0.0, 1u8)];
        let paket = parkur_ikili(&ParkurGirdi { kenarlar: &kenar, hedef: &hedef, bariyerler: &dubalar, merkez: None });
        let (meta, b) = coz(&paket);
        assert!(!b["ada_ust"].is_empty(), "kapalı zincir ada olmalı");
        assert!(!b["ada_yan"].is_empty());
        assert!(!b["cizgi"].is_empty());
        assert_eq!(b["hedef"].len(), 18);
        assert_eq!(b["duba_0"].len(), 16);
        assert_eq!(b["duba_1"].len(), 32);
        // 90° dönüş: cos=0, sin=1 → m[0]≈0, m[2]=-1, m[8]=1
        let m = &b["duba_0"];
        assert!(m[0].abs() < 1e-6 && (m[2] + 1.0).abs() < 1e-6 && (m[8] - 1.0).abs() < 1e-6);
        let toplam = meta.al("toplam").and_then(json::Json::sayi).unwrap();
        assert!((toplam - 1.0).abs() < 0.01, "{toplam}");
        // Park yönü: rota güneye (+z) gidiyor → atan2(0, -(1)) = π
        let yon = meta.al("park").and_then(|p| p.al("yon")).and_then(json::Json::sayi).unwrap();
        assert!((yon.abs() - std::f64::consts::PI).abs() < 1e-3, "{yon}");
        // Merkez verilirse o kullanılır
        let (meta2, _) = coz(&parkur_ikili(&ParkurGirdi { kenarlar: &[], hedef: &hedef, bariyerler: &[], merkez: Some((1.0, 2.0)) }));
        let m2 = meta2.al("merkez").and_then(json::Json::dizi).unwrap();
        assert_eq!((m2[0].sayi(), m2[1].sayi()), (Some(1.0), Some(2.0)));
    }

    #[test]
    fn bos_parkur_varsayilan_merkez() {
        let (meta, b) = coz(&parkur_ikili(&ParkurGirdi { kenarlar: &[], hedef: &[], bariyerler: &[], merkez: None }));
        assert!(b["cizgi"].is_empty() && b["hedef"].is_empty());
        assert_eq!(meta.al("sinir").and_then(|s| s.al("kosegen")).and_then(json::Json::sayi).map(|k| k.round()), Some(141.0));
    }

    #[test]
    fn telemetri_kuyrugu_ayrilir() {
        let satir = r#"{"t":1.0,"lat":40.1,"lidar":[[1.0,2.0,-1.2],[3,4,0.5]],"engel":[[1.5,-0.5]]}"#;
        let (cekirdek, kuyruk) = telemetri_ayir(satir);
        assert_eq!(cekirdek, r#"{"t":1.0,"lat":40.1}"#);
        assert!(json::coz(&cekirdek).is_ok());
        let kuyruk = kuyruk.unwrap();
        let (meta, b) = coz(&lidar_ikili(kuyruk, 9).unwrap());
        assert_eq!(meta.al("surum").and_then(json::Json::sayi), Some(9.0));
        // (x ileri 1, y sol 2) → (-2, 0.05, -1)
        assert_eq!(&b["lidar"][..3], &[-2.0, 0.05, -1.0]);
        // yer = -1.2 + 1.25 = 0.05 < 0.15 → gri
        assert_eq!(&b["lidar_renk"][..3], &[0.45, 0.5, 0.56]);
        assert_eq!(&b["lidar_renk"][3..6], &[0.35, 0.78, 0.92]);
        assert_eq!(b["engel"], vec![0.5, 0.09, -1.5]);
        // Alan yoksa satır olduğu gibi kalır
        assert_eq!(telemetri_ayir(r#"{"t":1}"#), (r#"{"t":1}"#.to_owned(), None));
    }

    #[test]
    fn lidar_siniri_ve_bozuk_noktalar() {
        let mut kuyruk = String::from("\"lidar\":[");
        for i in 0..(LIDAR_EN_COK + 10) {
            kuyruk.push_str(if i == 0 { "[1,2,3]" } else { ",[1,2,3]" });
        }
        kuyruk.push_str(",[1,\"x\",3],[1]],\"engel\":[]");
        let (_, b) = coz(&lidar_ikili(&kuyruk, 1).unwrap());
        assert_eq!(b["lidar"].len(), LIDAR_EN_COK * 3);
        assert!(lidar_ikili("\"lidar\":[1,", 1).is_err());
    }
}
