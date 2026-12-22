//! Gazebo dünyası üretici: `navigation/gebze.csv` parkur çizgilerinden 3B yüzey ve SDF.
//!
//! Arayüzdeki (operator_ui/web/sahne.js) mantığın aynısı: noktalar 2 m'den fazla
//! kopuyorsa yeni zincir; ilk-son noktası 2 m içindeyse (en az 20 nokta) kapalı = ada
//! (yükseltilmiş refüj), diğerleri beyaz kenar çizgisi. Orijin: gebze.csv ilk noktası.
//!
//! Kullanım (rust/ içinden):
//!   cargo run --release -p ogaca_sim --bin dunya_uret -- \
//!       ../navigation/gebze.csv ../navigation/gps_log.csv ../simulasyon/worlds
use std::collections::HashMap;
use std::env;
use std::fmt::Write as _;
use std::fs;

const R_ENLEM: f64 = 111_132.92;
const R_BOYLAM: f64 = 111_412.84;
const ZINCIR_ARALIGI_M: f64 = 2.0;
const ADA_KAPANMA_M: f64 = 2.0;
const CIZGI_GENISLIK_M: f64 = 0.2;
const ADA_YUKSEKLIK_M: f64 = 0.16;
const ASFALT_PAYI_M: f64 = 12.0;

// Yaya geçidi: park girişindeki giriş çizgisinin (22.3, -17.5) yaklaşık 2.2 m gerisi (kullanıcı yayayı buraya koydu). Yol ~6.2 m genişliğinde.
// simulasyon/kontrolcu/surus.cpp ile AYNI değerler.
const CW_MERKEZ: Nokta = (20.700, -19.027);
const CW_YOL_YONU_DERECE: f64 = 43.6;       // yolun gidiş yönü (x ekseninden, saat yönünün tersi)
const CW_SERIT_BASLANGIC_T: f64 = -2.1;     // ilk çizgi (yola dik eksende, sol +); yol kenarlarına ve orta çizgiye değmez
const CW_SERIT_ADIM_M: f64 = 0.9;
const CW_SERIT_SAYISI: usize = 6;
const CW_SERIT_GENISLIK_M: f64 = 0.45;
const CW_DERINLIK_M: f64 = 3.0;             // çizgi boyu (yol yönünde)
const YAYA_BASLANGIC_T: f64 = -3.82;        // yaya sağ kaldırımda: X 23.3339, Y -21.7933, yaw 2.33176 (kullanıcının verdiği konum)

// Tünel: parkurun güneyinde, iki adanın (uzun dikdörtgen ve büyük ada) arasındaki çapraz koridor.
// Koridor 5.8 m genişliğinde; iki adanın örtüştüğü ~19.6 m'nin 16 m'si kapatılır.
const TUNEL_MERKEZ: Nokta = (-13.714, -56.033);
const TUNEL_YON_DERECE: f64 = -47.0;        // koridorun gidiş yönü
const TUNEL_BOY_M: f64 = 16.0;
const TUNEL_IC_GENISLIK_M: f64 = 5.8;
const TUNEL_YUKSEKLIK_M: f64 = 4.5;
const TUNEL_DUVAR_KALINLIK_M: f64 = 0.5;

// Pist sınırı: dışarıdan çevreleyen duba (su bariyeri) dizisi. Model: operator_ui/web/model/bariyer (FBX'ten çevrildi).
// Her duba 1.98 m uzunlukta, 0.60 m genişlikte, 1.17 m yüksekliktedir; kırmızı ve beyaz dönüşümlü dizilir.
const ENGEL_DUBA_POZ: (f64, f64, f64) = (-6.2183, -7.0919, -1.0568); // x, y, yaw (rad)
const BARIYER_UZUNLUK_M: f64 = 1.98;
const BARIYER_ARALIK_M: f64 = 0.0;          // dubalar uç uca, aralarında boşluk yok
const BARIYER_SERIT_BOSLUK_M: f64 = 0.20;   // pistin dış kenar çizgisi ile dubanın iç yüzü arası
const BARIYER_ENI_M: f64 = 0.60;
const BARIYER_OFSET_M: f64 = BARIYER_SERIT_BOSLUK_M + BARIYER_ENI_M / 2.0; // dış kenardan duba ekseninin uzaklığı (0.5 m)
const BARIYER_YUKSEKLIK_M: f64 = 1.17;
// Giriş: pistin en kuzeyindeki kanca biçimli uç (x=14.2, y=13.9; yol sınırı zinciri burada başlar).
// Bu noktanın çevresindeki dubalar kaldırılır, giriş açık kalır.
const BARIYER_GIRIS: Nokta = (14.2, 13.9);
const BARIYER_GIRIS_YARICAP_M: f64 = 7.0;
const IZGARA_M: f64 = 0.25;
const KAPAMA_YARICAP_M: f64 = 3.0;          // dış çizgideki küçük boşlukları (≤ 6 m) kapatır

type Nokta = (f64, f64);

fn csv_oku(yol: &str) -> Vec<(f64, f64)> {
    let metin = fs::read_to_string(yol).unwrap_or_else(|e| {
        eprintln!("{yol} okunamadı: {e}");
        std::process::exit(1)
    });
    let mut satirlar = metin.lines();
    let baslik: Vec<String> = satirlar.next().unwrap_or("").split(',').map(|s| s.trim().to_lowercase()).collect();
    let bul = |adlar: &[&str]| baslik.iter().position(|b| adlar.contains(&b.as_str()));
    let (Some(la), Some(lo)) = (bul(&["latitude", "lat"]), bul(&["longitude", "lon"])) else {
        eprintln!("{yol}: enlem/boylam sütunu yok");
        std::process::exit(1)
    };
    satirlar
        .filter_map(|s| {
            let a: Vec<&str> = s.split(',').collect();
            Some((a.get(la)?.trim().parse().ok()?, a.get(lo)?.trim().parse().ok()?))
        })
        .collect()
}

/// Nokta çokgenin içinde mi (ışın atma)
fn icinde(poli: &[Nokta], p: Nokta) -> bool {
    let mut ic = false;
    let n = poli.len();
    let mut j = n - 1;
    for i in 0..n {
        let (a, b) = (poli[i], poli[j]);
        if (a.1 > p.1) != (b.1 > p.1) && p.0 < (b.0 - a.0) * (p.1 - a.1) / (b.1 - a.1) + a.0 {
            ic = !ic;
        }
        j = i;
    }
    ic
}

/// Zincir ada mı? Uçları 2 m içinde kapanan zincir ada sayılır. Ayrıca verideki küçük bir boşluk (uç
/// aralığı çevrenin %25'inden az, çevre ≤ 80 m, ≥ 60 nokta) ada sayılır: uçlar düz çizgiyle kapatılır
/// (ör. bir kenarı eksik çizilmiş yuvarlak kare ada). Yol sınırı gibi uzun zincirler kapatılmaz.
fn kapali_mi(z: &[Nokta]) -> bool {
    if z.len() < 20 {
        return false;
    }
    let (ilk, son) = (z[0], z[z.len() - 1]);
    let aralik = ((ilk.0 - son.0).powi(2) + (ilk.1 - son.1).powi(2)).sqrt();
    if aralik < ADA_KAPANMA_M {
        return true;
    }
    let cevre: f64 = z.windows(2).map(|w| ((w[1].0 - w[0].0).powi(2) + (w[1].1 - w[0].1).powi(2)).sqrt()).sum();
    z.len() >= 60 && cevre <= 80.0 && aralik / cevre < 0.25
}

/// Adanın içine giren açık çizgiyi (ör. park yeri) adadan oyar: çizginin iki ucu ada sınırında,
/// ortası adanın içindeyse ada çokgeni çizgi boyunca içeri girer. İçi böylece yol seviyesinde kalır.
fn oy(poli: &[Nokta], z: &[Nokta]) -> Option<Vec<Nokta>> {
    if z.len() < 3 {
        return None;
    }
    let en_yakin = |p: Nokta| {
        poli.iter()
            .enumerate()
            .map(|(i, q)| (i, ((p.0 - q.0).powi(2) + (p.1 - q.1).powi(2)).sqrt()))
            .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap())
    };
    let (i, di) = en_yakin(z[0])?;
    let (j, dj) = en_yakin(z[z.len() - 1])?;
    if di > 1.0 || dj > 1.0 || i == j {
        return None;
    }
    let n = poli.len();
    let yol = |a: usize, b: usize| {
        let mut v = vec![];
        let mut k = a;
        loop {
            v.push(poli[k]);
            if k == b {
                break;
            }
            k = (k + 1) % n;
        }
        v
    };
    let z_ij = z.to_vec();
    let mut z_ji = z_ij.clone();
    z_ji.reverse();
    // Aday A: j→i yolu + zincirin iç noktaları (i→j). Aday B: i→j yolu + zincir (j→i).
    let mut a = yol(j, i);
    a.extend_from_slice(&z_ij[1..z_ij.len() - 1]);
    let mut b = yol(i, j);
    b.extend_from_slice(&z_ji[1..z_ji.len() - 1]);
    // Oyulmuş ada, oyuğun kendisinden büyüktür
    Some(if alan(&a).abs() >= alan(&b).abs() { a } else { b })
}

/// Pistin dış sınırını bulup duba konumlarını (x, y, yön rad) verir. Çizgiler ızgaraya işlenir, küçük boşluklar
/// kapatılır (genişletip daraltma), dışarıdan doldurma ile dış siluet bulunur ve konturu izlenir; kontur
/// yumuşatılıp dışarı `BARIYER_OFSET_M` kaydırılır ve duba uzunluğu + aralık adımıyla örneklenir.
fn bariyer_konumlari(zincirler: &[Vec<Nokta>]) -> Vec<(f64, f64, f64)> {
    let (mut mnx, mut mxx, mut mny, mut mxy) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for z in zincirler {
        for p in z {
            mnx = mnx.min(p.0);
            mxx = mxx.max(p.0);
            mny = mny.min(p.1);
            mxy = mxy.max(p.1);
        }
    }
    let pay = 15.0;
    let w = ((mxx - mnx + 2.0 * pay) / IZGARA_M).ceil() as isize;
    let h = ((mxy - mny + 2.0 * pay) / IZGARA_M).ceil() as isize;
    let dizin = |x: isize, y: isize| (y * w + x) as usize;
    let ic = |x: isize, y: isize| x >= 0 && y >= 0 && x < w && y < h;
    let hucre = |p: Nokta| (((p.0 - mnx + pay) / IZGARA_M) as isize, ((p.1 - mny + pay) / IZGARA_M) as isize);

    let mut cizgi = vec![false; (w * h) as usize];
    for z in zincirler {
        for k in z.windows(2) {
            let u = ((k[1].0 - k[0].0).powi(2) + (k[1].1 - k[0].1).powi(2)).sqrt();
            if u > ZINCIR_ARALIGI_M {
                continue;
            }
            let n = (u / 0.1).ceil() as usize + 1;
            for i in 0..=n {
                let t = i as f64 / n as f64;
                let (x, y) = hucre((k[0].0 + (k[1].0 - k[0].0) * t, k[0].1 + (k[1].1 - k[0].1) * t));
                if ic(x, y) {
                    cizgi[dizin(x, y)] = true;
                }
            }
        }
    }
    // Disk şeklinde komşuluk
    let r = (KAPAMA_YARICAP_M / IZGARA_M).round() as isize;
    let mut disk: Vec<(isize, isize)> = vec![];
    for dy in -r..=r {
        for dx in -r..=r {
            if dx * dx + dy * dy <= r * r {
                disk.push((dx, dy));
            }
        }
    }
    let mut genis = vec![false; (w * h) as usize];
    for y in 0..h {
        for x in 0..w {
            if cizgi[dizin(x, y)] {
                for (dx, dy) in &disk {
                    if ic(x + dx, y + dy) {
                        genis[dizin(x + dx, y + dy)] = true;
                    }
                }
            }
        }
    }
    let mut dar = vec![false; (w * h) as usize];
    for y in 0..h {
        for x in 0..w {
            if genis[dizin(x, y)] && disk.iter().all(|(dx, dy)| ic(x + dx, y + dy) && genis[dizin(x + dx, y + dy)]) {
                dar[dizin(x, y)] = true;
            }
        }
    }
    // Dışarıdan doldurma: köşeden ulaşılan boş hücreler dış bölgedir
    let mut dis = vec![false; (w * h) as usize];
    let mut kuyruk = std::collections::VecDeque::new();
    dis[0] = true;
    kuyruk.push_back((0isize, 0isize));
    while let Some((x, y)) = kuyruk.pop_front() {
        for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
            let (nx, ny) = (x + dx, y + dy);
            if ic(nx, ny) && !dis[dizin(nx, ny)] && !dar[dizin(nx, ny)] {
                dis[dizin(nx, ny)] = true;
                kuyruk.push_back((nx, ny));
            }
        }
    }
    let dolu = |x: isize, y: isize| ic(x, y) && !dis[dizin(x, y)];
    // Dolu bölgenin sınır kenarları (dolu sol tarafta kalacak yönde)
    let mut kenar: HashMap<(isize, isize), Vec<(isize, isize)>> = HashMap::new();
    for y in 0..h {
        for x in 0..w {
            if !dolu(x, y) {
                continue;
            }
            if !dolu(x + 1, y) {
                kenar.entry((x + 1, y)).or_default().push((x + 1, y + 1));
            }
            if !dolu(x, y + 1) {
                kenar.entry((x + 1, y + 1)).or_default().push((x, y + 1));
            }
            if !dolu(x - 1, y) {
                kenar.entry((x, y + 1)).or_default().push((x, y));
            }
            if !dolu(x, y - 1) {
                kenar.entry((x, y)).or_default().push((x + 1, y));
            }
        }
    }
    // Döngüleri izle; en uzun döngü dış sınırdır
    let mut en_uzun: Vec<(isize, isize)> = vec![];
    while let Some(&bas) = kenar.keys().next() {
        let mut dongu = vec![bas];
        let mut cur = bas;
        loop {
            let Some(liste) = kenar.get_mut(&cur) else { break };
            let Some(sonraki) = liste.pop() else { break };
            if liste.is_empty() {
                kenar.remove(&cur);
            }
            if sonraki == bas {
                break;
            }
            dongu.push(sonraki);
            cur = sonraki;
        }
        if dongu.len() > en_uzun.len() {
            en_uzun = dongu;
        }
        kenar.remove(&bas);
    }
    if en_uzun.len() < 20 {
        return vec![];
    }
    let koor = |c: (isize, isize)| (mnx - pay + c.0 as f64 * IZGARA_M, mny - pay + c.1 as f64 * IZGARA_M);
    let ham: Vec<Nokta> = en_uzun.iter().map(|&c| koor(c)).collect();
    // Basamak etkisini gidermek için hareketli ortalama (±2 m)
    let n = ham.len();
    let pen = (2.0 / IZGARA_M) as isize;
    let yumusak: Vec<Nokta> = (0..n as isize)
        .map(|i| {
            let (mut sx, mut sy) = (0.0, 0.0);
            for j in -pen..=pen {
                let p = ham[(i + j).rem_euclid(n as isize) as usize];
                sx += p.0;
                sy += p.1;
            }
            let t = (2 * pen + 1) as f64;
            (sx / t, sy / t)
        })
        .collect();
    // Kapalı yol boyunca düzenli aralıkla örnekle
    let mut kum = vec![0.0f64];
    for i in 0..n {
        let (a, b) = (yumusak[i], yumusak[(i + 1) % n]);
        kum.push(kum[i] + ((b.0 - a.0).powi(2) + (b.1 - a.1).powi(2)).sqrt());
    }
    let toplam = kum[n];
    let adim = BARIYER_UZUNLUK_M + BARIYER_ARALIK_M;
    let adet = (toplam / adim).floor() as usize;
    let nokta_at = |s: f64| -> Nokta {
        let s = s.rem_euclid(toplam);
        let i = kum.partition_point(|&k| k <= s).saturating_sub(1).min(n - 1);
        let (a, b) = (yumusak[i], yumusak[(i + 1) % n]);
        let u = (kum[i + 1] - kum[i]).max(1e-9);
        let t = (s - kum[i]) / u;
        (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)
    };
    let mut sonuc = vec![];
    for k in 0..adet {
        let s0 = k as f64 * adim + BARIYER_UZUNLUK_M / 2.0;
        let (a, b) = (nokta_at(s0 - 0.8), nokta_at(s0 + 0.8));
        let (tx, ty) = (b.0 - a.0, b.1 - a.1);
        let u = (tx * tx + ty * ty).sqrt().max(1e-9);
        let (tx, ty) = (tx / u, ty / u);
        let m = nokta_at(s0);
        // Dolu bölge solda kaldığı için sağ yan dışarıdır
        let (nx, ny) = (ty, -tx);
        sonuc.push((m.0 + nx * BARIYER_OFSET_M, m.1 + ny * BARIYER_OFSET_M, ty.atan2(tx)));
    }
    sonuc
}

fn alan(p: &[Nokta]) -> f64 {
    let n = p.len();
    (0..n).map(|i| p[i].0 * p[(i + 1) % n].1 - p[(i + 1) % n].0 * p[i].1).sum::<f64>() / 2.0
}

fn ucgen_icinde(a: Nokta, b: Nokta, c: Nokta, p: Nokta) -> bool {
    let d = |p1: Nokta, p2: Nokta, p3: Nokta| (p1.0 - p3.0) * (p2.1 - p3.1) - (p2.0 - p3.0) * (p1.1 - p3.1);
    let (d1, d2, d3) = (d(p, a, b), d(p, b, c), d(p, c, a));
    !((d1 < 0.0 || d2 < 0.0 || d3 < 0.0) && (d1 > 0.0 || d2 > 0.0 || d3 > 0.0))
}

/// Kulak kırpma ile üçgenleme (saat yönünün tersi çokgen). Dönen: köşe indeks üçlüleri.
fn ucgenle(p: &[Nokta]) -> Vec<[usize; 3]> {
    let mut idx: Vec<usize> = (0..p.len()).collect();
    let mut sonuc = Vec::new();
    let mut hak = idx.len() * idx.len() + 10;
    while idx.len() > 3 && hak > 0 {
        hak -= 1;
        let n = idx.len();
        let mut kesildi = false;
        for i in 0..n {
            let (a, b, c) = (idx[(i + n - 1) % n], idx[i], idx[(i + 1) % n]);
            let (pa, pb, pc) = (p[a], p[b], p[c]);
            let carpim = (pb.0 - pa.0) * (pc.1 - pa.1) - (pb.1 - pa.1) * (pc.0 - pa.0);
            if carpim <= 1e-12 {
                continue; // dış bükey değil
            }
            if idx.iter().any(|&k| k != a && k != b && k != c && ucgen_icinde(pa, pb, pc, p[k])) {
                continue;
            }
            sonuc.push([a, b, c]);
            idx.remove(i);
            kesildi = true;
            break;
        }
        if !kesildi {
            // bozuk çokgen: ilk köşeyi atla (sonsuz döngüyü önle)
            let (a, b, c) = (idx[idx.len() - 1], idx[0], idx[1]);
            sonuc.push([a, b, c]);
            idx.remove(0);
        }
    }
    if idx.len() == 3 {
        sonuc.push([idx[0], idx[1], idx[2]]);
    }
    sonuc
}

struct Obj {
    v: String,
    f: String,
    n: usize,
    vn: String,
    nn: usize,
}

impl Obj {
    fn nokta(&mut self, x: f64, y: f64, z: f64) -> usize {
        let _ = writeln!(self.v, "v {x:.3} {y:.3} {z:.3}");
        self.n += 1;
        self.n
    }
    fn normal(&mut self, x: f64, y: f64, z: f64) -> usize {
        let _ = writeln!(self.vn, "vn {x:.4} {y:.4} {z:.4}");
        self.nn += 1;
        self.nn
    }
    /// Yüz: köşe indeksleri + tek normal indeksi (yüz düz).
    fn yuz(&mut self, k: &[usize], n: usize) {
        let _ = write!(self.f, "f");
        for i in k {
            let _ = write!(self.f, " {i}//{n}");
        }
        self.f.push('\n');
    }
}

fn main() {
    let a: Vec<String> = env::args().skip(1).collect();
    if a.len() != 3 && a.len() != 4 {
        eprintln!("kullanım: dunya_uret <gebze.csv> <rota.csv> <cikti_klasoru> [bariyer_konumlari.csv]");
        std::process::exit(2);
    }
    let kenar = csv_oku(&a[0]);
    let rota = csv_oku(&a[1]);
    if kenar.len() < 2 || rota.len() < 2 {
        eprintln!("yeterli nokta yok");
        std::process::exit(1);
    }
    let (lat0, lon0) = kenar[0];
    let r_lon = R_BOYLAM * lat0.to_radians().cos();
    let enu = |(la, lo): (f64, f64)| ((lo - lon0) * r_lon, (la - lat0) * R_ENLEM);
    let k: Vec<Nokta> = kenar.iter().copied().map(enu).collect();

    // Zincirler
    let mut zincirler: Vec<Vec<Nokta>> = vec![];
    let mut s: Vec<Nokta> = vec![];
    for &p in &k {
        if let Some(&o) = s.last() {
            if ((p.0 - o.0).powi(2) + (p.1 - o.1).powi(2)).sqrt() > ZINCIR_ARALIGI_M {
                zincirler.push(std::mem::take(&mut s));
            }
        }
        s.push(p);
    }
    zincirler.push(s);

    let (mut min_x, mut max_x, mut min_y, mut max_y) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for &(x, y) in &k {
        min_x = min_x.min(x);
        max_x = max_x.max(x);
        min_y = min_y.min(y);
        max_y = max_y.max(y);
    }

    let mut asfalt = Obj { v: String::new(), f: String::new(), n: 0, vn: String::new(), nn: 0 };
    let mut cizgi = Obj { v: String::new(), f: String::new(), n: 0, vn: String::new(), nn: 0 };
    let mut ada_ust = Obj { v: String::new(), f: String::new(), n: 0, vn: String::new(), nn: 0 };
    let mut ada_yan = Obj { v: String::new(), f: String::new(), n: 0, vn: String::new(), nn: 0 };

    let (x0, x1, y0, y1) = (min_x - ASFALT_PAYI_M, max_x + ASFALT_PAYI_M, min_y - ASFALT_PAYI_M, max_y + ASFALT_PAYI_M);
    let q = [asfalt.nokta(x0, y0, 0.0), asfalt.nokta(x1, y0, 0.0), asfalt.nokta(x1, y1, 0.0), asfalt.nokta(x0, y1, 0.0)];
    let (yukari, asagi) = (asfalt.normal(0.0, 0.0, 1.0), asfalt.normal(0.0, 0.0, -1.0));
    asfalt.yuz(&q, yukari);
    asfalt.yuz(&[q[3], q[2], q[1], q[0]], asagi);

    let (cy, ca) = (cizgi.normal(0.0, 0.0, 1.0), cizgi.normal(0.0, 0.0, -1.0));
    let (uy, _) = (ada_ust.normal(0.0, 0.0, 1.0), 0);
    // Adaların çokgenleri: ada içinde kalan açık çizgiler (ör. adanın içindeki park yeri) ada yüzeyinin
    // altında kalmasın diye üstüne çizilir.
    let mut ada_poliler: Vec<Vec<Nokta>> = vec![];
    let mut ada_indeks: HashMap<usize, usize> = HashMap::new();
    for (zi, z) in zincirler.iter().enumerate() {
        if kapali_mi(z) {
            ada_indeks.insert(zi, ada_poliler.len());
            ada_poliler.push(z.clone());
        }
    }
    // Adaların içine giren açık çizgiler (park yeri) adadan oyulur; çizgi artık ada sınırının parçasıdır
    let mut tuketilen = vec![false; zincirler.len()];
    for (zi, z) in zincirler.iter().enumerate() {
        if kapali_mi(z) || z.len() < 8 || z.len() > 60 {
            continue;
        }
        let orta = z[z.len() / 2];
        for poli in ada_poliler.iter_mut() {
            if icinde(poli, orta) {
                if let Some(yeni) = oy(poli, z) {
                    *poli = yeni;
                    tuketilen[zi] = true;
                    break;
                }
            }
        }
    }
    let (mut cizgi_sayisi, mut ada_sayisi) = (0, 0);
    for (zi, z0) in zincirler.iter().enumerate() {
        if z0.len() < 2 || tuketilen[zi] {
            continue;
        }
        let kapali = kapali_mi(z0);
        let z = if kapali { &ada_poliler[ada_indeks[&zi]] } else { z0 };
        let ilk = z[0];
        let mut cz = z.clone();
        if kapali {
            cz.push(ilk);
        }
        for w in cz.windows(2) {
            let (p, r) = (w[0], w[1]);
            let (dx, dy) = (r.0 - p.0, r.1 - p.1);
            let u = (dx * dx + dy * dy).sqrt();
            if u < 1e-6 {
                continue;
            }
            let (nx, ny) = (-dy / u * CIZGI_GENISLIK_M / 2.0, dx / u * CIZGI_GENISLIK_M / 2.0);
            let orta = ((p.0 + r.0) / 2.0, (p.1 + r.1) / 2.0);
            let zz = if kapali {
                ADA_YUKSEKLIK_M + 0.01
            } else if ada_poliler.iter().any(|poli| icinde(poli, orta)) {
                ADA_YUKSEKLIK_M + 0.012
            } else {
                0.015
            };
            let t = [
                cizgi.nokta(p.0 + nx, p.1 + ny, zz),
                cizgi.nokta(r.0 + nx, r.1 + ny, zz),
                cizgi.nokta(r.0 - nx, r.1 - ny, zz),
                cizgi.nokta(p.0 - nx, p.1 - ny, zz),
            ];
            cizgi.yuz(&t, ca); // sağa dönen sıra: alta bakar
            cizgi.yuz(&[t[3], t[2], t[1], t[0]], cy); // saat yönünün tersi: yukarı bakar
        }
        cizgi_sayisi += 1;
        if kapali {
            ada_sayisi += 1;
            let mut poli = z.clone();
            if alan(&poli) < 0.0 {
                poli.reverse();
            }
            let ust: Vec<usize> = poli.iter().map(|p| ada_ust.nokta(p.0, p.1, ADA_YUKSEKLIK_M)).collect();
            for t in ucgenle(&poli) {
                ada_ust.yuz(&[ust[t[0]], ust[t[1]], ust[t[2]]], uy);
            }
            let n = poli.len();
            for i in 0..n {
                let (p, r) = (poli[i], poli[(i + 1) % n]);
                let t = [
                    ada_yan.nokta(p.0, p.1, 0.0),
                    ada_yan.nokta(r.0, r.1, 0.0),
                    ada_yan.nokta(r.0, r.1, ADA_YUKSEKLIK_M),
                    ada_yan.nokta(p.0, p.1, ADA_YUKSEKLIK_M),
                ];
                let (dx, dy) = (r.0 - p.0, r.1 - p.1);
                let u = (dx * dx + dy * dy).sqrt().max(1e-9);
                let (n1, n2) = (ada_yan.normal(dy / u, -dx / u, 0.0), ada_yan.normal(-dy / u, dx / u, 0.0));
                ada_yan.yuz(&[t[0], t[1], t[2], t[3]], n1);
                ada_yan.yuz(&[t[3], t[2], t[1], t[0]], n2);
            }
        }
    }

    // Yaya geçidi: yola dik dizilmiş zebra çizgileri
    let yaw = CW_YOL_YONU_DERECE.to_radians();
    let (ux, uy) = (yaw.cos(), yaw.sin());
    let (vx, vy) = (-uy, ux);
    for k in 0..CW_SERIT_SAYISI {
        let t = CW_SERIT_BASLANGIC_T + k as f64 * CW_SERIT_ADIM_M;
        let kose = |du: f64, dv: f64| (CW_MERKEZ.0 + ux * du + vx * (t + dv), CW_MERKEZ.1 + uy * du + vy * (t + dv));
        let yar = CW_SERIT_GENISLIK_M / 2.0;
        let c = [kose(-CW_DERINLIK_M / 2.0, -yar), kose(CW_DERINLIK_M / 2.0, -yar), kose(CW_DERINLIK_M / 2.0, yar), kose(-CW_DERINLIK_M / 2.0, yar)];
        let i: Vec<usize> = c.iter().map(|p| cizgi.nokta(p.0, p.1, 0.017)).collect();
        cizgi.yuz(&i, cy);
        cizgi.yuz(&[i[3], i[2], i[1], i[0]], ca);
    }

    // OBJ: her parça ayrı malzeme (köşe ve normal indeksleri global olduğundan kaydırılır)
    let mut v = String::new();
    let mut vn = String::new();
    let mut f = String::new();
    let (mut kayma, mut nkayma) = (0usize, 0usize);
    for (ad, parca) in [("asfalt", &asfalt), ("cizgi", &cizgi), ("ada", &ada_ust), ("ada_yan", &ada_yan)] {
        v.push_str(&parca.v);
        vn.push_str(&parca.vn);
        let _ = writeln!(f, "usemtl {ad}");
        for satir in parca.f.lines() {
            let _ = write!(f, "f");
            for t in satir.split_whitespace().skip(1) {
                let (vi, ni) = t.split_once("//").unwrap();
                let _ = write!(f, " {}//{}", vi.parse::<usize>().unwrap() + kayma, ni.parse::<usize>().unwrap() + nkayma);
            }
            f.push('\n');
        }
        kayma += parca.n;
        nkayma += parca.nn;
    }
    let klasor = &a[2];
    let _ = fs::create_dir_all(klasor);
    fs::write(format!("{klasor}/gebze_parkuru.obj"), format!("# gebze.csv'den üretildi (dunya_uret)\nmtllib gebze_parkuru.mtl\n{v}{vn}{f}")).unwrap();
    fs::write(
        format!("{klasor}/gebze_parkuru.mtl"),
        "newmtl asfalt\nKa 0.13 0.13 0.14\nKd 0.13 0.13 0.14\nKs 0 0 0\nd 1\n\n\
         newmtl cizgi\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nd 1\n\n\
         newmtl ada\nKa 0.71 0.72 0.74\nKd 0.71 0.72 0.74\nKs 0 0 0\nd 1\n\n\
         newmtl ada_yan\nKa 0.45 0.46 0.48\nKd 0.45 0.46 0.48\nKs 0 0 0\nd 1\n",
    )
    .unwrap();

    // Araç başlangıcı: rotanın ilk noktası, yön ilk ≥3 m uzaktaki noktaya
    let r: Vec<Nokta> = rota.iter().copied().map(enu).collect();
    let bas = r[0];
    let hedef = r.iter().find(|p| ((p.0 - bas.0).powi(2) + (p.1 - bas.1).powi(2)).sqrt() >= 3.0).copied().unwrap_or(r[1]);
    let yaw = (hedef.1 - bas.1).atan2(hedef.0 - bas.0);
    // Engel dubası: kullanıcının Gazebo'da verdiği sabit konum ve yön
    let (engel_x, engel_y, engel_yaw) = ENGEL_DUBA_POZ;

    // Pist sınırı: duba dizisi (kırmızı/beyaz dönüşümlü) + arayüz için konum listesi
    let mut bariyerler = bariyer_konumlari(&zincirler);
    bariyerler.retain(|(x, y, _)| ((x - BARIYER_GIRIS.0).powi(2) + (y - BARIYER_GIRIS.1).powi(2)).sqrt() > BARIYER_GIRIS_YARICAP_M);
    // Yayanın başlangıç yeri bir dubanın içine düşüyorsa (yaya kaldırımda, duba hemen dışında) o dubayı kaldır: 0.6 m pay
    let (ypx, ypy) = (CW_MERKEZ.0 + (-uy) * YAYA_BASLANGIC_T, CW_MERKEZ.1 + ux * YAYA_BASLANGIC_T);
    bariyerler.retain(|(x, y, yon)| {
        let (dx, dy) = (ypx - x, ypy - y);
        let (c, sn) = (yon.cos(), yon.sin());
        let (boy, en) = (dx * c + dy * sn, -dx * sn + dy * c);
        !(boy.abs() < BARIYER_UZUNLUK_M / 2.0 + 0.6 && en.abs() < BARIYER_ENI_M / 2.0 + 0.6)
    });
    let mut bariyer_sdf = String::new();
    let mut bariyer_csv = String::from("lat,lon,yaw_derece,renk\n");
    if !bariyerler.is_empty() {
        bariyer_sdf.push_str("    <!-- Pist sınırı: duba (su bariyeri) dizisi; dunya_uret üretir -->\n    <model name=\"bariyerler\"><static>true</static><link name=\"link\">\n");
        for (i, (x, y, yon)) in bariyerler.iter().enumerate() {
            let renk = i % 2; // 0 kırmızı, 1 beyaz
            let dosya = if renk == 0 { "bariyer_kirmizi.obj" } else { "bariyer_beyaz.obj" };
            let _ = writeln!(
                bariyer_sdf,
                "      <visual name=\"b{i}\"><pose>{x:.3} {y:.3} 0 0 0 {yon:.4}</pose><geometry><mesh><uri>../../operator_ui/web/model/bariyer/{dosya}</uri></mesh></geometry></visual>\n      <collision name=\"c{i}\"><pose>{x:.3} {y:.3} {zc:.3} 0 0 {yon:.4}</pose><geometry><box><size>{bu} {be} {by}</size></box></geometry></collision>",
                zc = BARIYER_YUKSEKLIK_M / 2.0,
                bu = BARIYER_UZUNLUK_M,
                be = BARIYER_ENI_M,
                by = BARIYER_YUKSEKLIK_M
            );
            let _ = writeln!(bariyer_csv, "{:.7},{:.7},{:.2},{renk}", lat0 + y / R_ENLEM, lon0 + x / r_lon, yon.to_degrees());
        }
        bariyer_sdf.push_str("    </link></model>\n");
        if let Some(yol) = a.get(3) {
            if let Some(d) = std::path::Path::new(yol).parent() {
                let _ = fs::create_dir_all(d);
            }
            fs::write(yol, &bariyer_csv).unwrap();
        }
    }

    let sdf = format!(
        r#"<?xml version="1.0"?>
<!-- dunya_uret ile üretildi: Gebze yarışma parkuru (navigation/gebze.csv). Elle düzenlemeyin. -->
<sdf version="1.9">
  <world name="gebze_parkuru">
    <physics name="fizik" type="dart"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{lat0}</latitude_deg><longitude_deg>{lon0}</longitude_deg>
      <elevation>0</elevation><heading_deg>0</heading_deg>
    </spherical_coordinates>
    <light type="directional" name="gunes">
      <cast_shadows>true</cast_shadows><pose>0 0 30 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.2 -0.9</direction>
    </light>
    <model name="zemin"><static>true</static><link name="link">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>2000 2000</size></plane></geometry></collision>
      <visual name="cim"><pose>0 0 -0.02 0 0 0</pose><geometry><box><size>2000 2000 0.02</size></box></geometry>
        <material><ambient>0.25 0.45 0.25 1</ambient><diffuse>0.25 0.45 0.25 1</diffuse></material></visual>
    </link></model>
    <model name="parkur"><static>true</static><link name="link">
      <visual name="yuzey"><geometry><mesh><uri>gebze_parkuru.obj</uri></mesh></geometry></visual>
    </link></model>
    <include><uri>model://ogaca_arac</uri><name>ogaca</name><pose>{x:.3} {y:.3} 0.02 0 0 {yaw:.5}</pose></include>
    <!-- Engel testi: aracın 8 m ilerisinde, rota ekseninde tek kırmızı duba (Nav2 kaçınma senaryosu) -->
    <model name="engel_duba"><static>true</static><pose>{ex:.3} {ey:.3} 0 0 0 {eyaw:.5}</pose><link name="link">
      <collision name="c"><pose>0 0 0.585 0 0 0</pose><geometry><box><size>{bl} {bw} 1.17</size></box></geometry></collision>
      <visual name="v"><geometry><mesh><uri>../../operator_ui/web/model/bariyer/bariyer_kirmizi.obj</uri></mesh></geometry></visual>
    </link></model>
    <!-- Yaya: yaya geçidinin sağ kaldırımında bekler; davranışı simulasyon/kontrolcu/surus.cpp yönetir -->
    <model name="yaya">
      <pose>{yx:.3} {yy:.3} 0.02 0 0 {yyaw:.5}</pose>
      <link name="govde">
        <gravity>false</gravity>
        <inertial><mass>70</mass><inertia><ixx>12</ixx><iyy>12</iyy><izz>2</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <collision name="c"><pose>0 0 0.85 0 0 0</pose><geometry><cylinder><radius>0.25</radius><length>1.7</length></cylinder></geometry></collision>
        <visual name="bacak_sol"><pose>0 0.09 0.42 0 0 0</pose><geometry><cylinder><radius>0.08</radius><length>0.84</length></cylinder></geometry>
          <material><ambient>0.1 0.15 0.35 1</ambient><diffuse>0.1 0.15 0.35 1</diffuse></material></visual>
        <visual name="bacak_sag"><pose>0 -0.09 0.42 0 0 0</pose><geometry><cylinder><radius>0.08</radius><length>0.84</length></cylinder></geometry>
          <material><ambient>0.1 0.15 0.35 1</ambient><diffuse>0.1 0.15 0.35 1</diffuse></material></visual>
        <visual name="govde"><pose>0 0 1.17 0 0 0</pose><geometry><cylinder><radius>0.2</radius><length>0.66</length></cylinder></geometry>
          <material><ambient>1 0.45 0 1</ambient><diffuse>1 0.45 0 1</diffuse></material></visual>
        <visual name="kol_sol"><pose>0 0.26 1.15 0 0 0</pose><geometry><cylinder><radius>0.05</radius><length>0.6</length></cylinder></geometry>
          <material><ambient>1 0.45 0 1</ambient><diffuse>1 0.45 0 1</diffuse></material></visual>
        <visual name="kol_sag"><pose>0 -0.26 1.15 0 0 0</pose><geometry><cylinder><radius>0.05</radius><length>0.6</length></cylinder></geometry>
          <material><ambient>1 0.45 0 1</ambient><diffuse>1 0.45 0 1</diffuse></material></visual>
        <visual name="kafa"><pose>0 0 1.62 0 0 0</pose><geometry><sphere><radius>0.13</radius></sphere></geometry>
          <material><ambient>0.9 0.72 0.58 1</ambient><diffuse>0.9 0.72 0.58 1</diffuse></material></visual>
      </link>
      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
        <topic>/yaya/cmd_vel</topic>
      </plugin>
    </model>
    <!-- Tünel: iki ada arasındaki koridor, duvarlar ve tavan; içinde lambalar (gün ışığı girmez) -->
    <model name="tunel">
      <static>true</static>
      <pose>{tx:.3} {ty:.3} 0 0 0 {tyaw:.5}</pose>
      <link name="yapi">
        <collision name="tavan"><pose>0 0 {tavan_z:.3} 0 0 0</pose><geometry><box><size>{tboy} {tdis} {tkal}</size></box></geometry></collision>
        <visual name="tavan"><pose>0 0 {tavan_z:.3} 0 0 0</pose><geometry><box><size>{tboy} {tdis} {tkal}</size></box></geometry>
          <material><ambient>0.62 0.63 0.65 1</ambient><diffuse>0.62 0.63 0.65 1</diffuse></material></visual>
        <collision name="duvar_sol"><pose>0 {dy:.3} {duvar_z:.3} 0 0 0</pose><geometry><box><size>{tboy} {tkal} {tyuk}</size></box></geometry></collision>
        <visual name="duvar_sol"><pose>0 {dy:.3} {duvar_z:.3} 0 0 0</pose><geometry><box><size>{tboy} {tkal} {tyuk}</size></box></geometry>
          <material><ambient>0.5 0.51 0.53 1</ambient><diffuse>0.5 0.51 0.53 1</diffuse></material></visual>
        <collision name="duvar_sag"><pose>0 -{dy:.3} {duvar_z:.3} 0 0 0</pose><geometry><box><size>{tboy} {tkal} {tyuk}</size></box></geometry></collision>
        <visual name="duvar_sag"><pose>0 -{dy:.3} {duvar_z:.3} 0 0 0</pose><geometry><box><size>{tboy} {tkal} {tyuk}</size></box></geometry>
          <material><ambient>0.5 0.51 0.53 1</ambient><diffuse>0.5 0.51 0.53 1</diffuse></material></visual>
      <light type="point" name="lamba1"><pose>-5 0 3.9 0 0 0</pose><diffuse>1 0.92 0.7 1</diffuse><specular>0.1 0.1 0.1 1</specular><attenuation><range>14</range><constant>0.4</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation><cast_shadows>false</cast_shadows></light>
      <light type="point" name="lamba2"><pose>0 0 3.9 0 0 0</pose><diffuse>1 0.92 0.7 1</diffuse><specular>0.1 0.1 0.1 1</specular><attenuation><range>14</range><constant>0.4</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation><cast_shadows>false</cast_shadows></light>
      <light type="point" name="lamba3"><pose>5 0 3.9 0 0 0</pose><diffuse>1 0.92 0.7 1</diffuse><specular>0.1 0.1 0.1 1</specular><attenuation><range>14</range><constant>0.4</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation><cast_shadows>false</cast_shadows></light>
      </link>
    </model>
{bariyer}  </world>
</sdf>
"#,
        x = bas.0,
        y = bas.1,
        eyaw = engel_yaw,
        ex = engel_x,
        ey = engel_y,
        bl = BARIYER_UZUNLUK_M,
        bw = BARIYER_ENI_M,
        yx = CW_MERKEZ.0 + (-uy) * YAYA_BASLANGIC_T,
        yy = CW_MERKEZ.1 + ux * YAYA_BASLANGIC_T,
        yyaw = (CW_YOL_YONU_DERECE + 90.0).to_radians(),
        tx = TUNEL_MERKEZ.0,
        ty = TUNEL_MERKEZ.1,
        tyaw = TUNEL_YON_DERECE.to_radians(),
        tboy = TUNEL_BOY_M,
        tdis = TUNEL_IC_GENISLIK_M + 2.0 * TUNEL_DUVAR_KALINLIK_M,
        tkal = TUNEL_DUVAR_KALINLIK_M,
        tyuk = TUNEL_YUKSEKLIK_M - TUNEL_DUVAR_KALINLIK_M,
        tavan_z = TUNEL_YUKSEKLIK_M - TUNEL_DUVAR_KALINLIK_M / 2.0,
        duvar_z = (TUNEL_YUKSEKLIK_M - TUNEL_DUVAR_KALINLIK_M) / 2.0,
        dy = TUNEL_IC_GENISLIK_M / 2.0 + TUNEL_DUVAR_KALINLIK_M / 2.0,
        bariyer = bariyer_sdf,
    );
    fs::write(format!("{klasor}/gebze_parkuru.sdf"), sdf).unwrap();

    // Parkur işaretçisi (simulasyon/isaretci.html) için kuşbakışı veri: aynı koordinatlarla
    // adalar, çizgiler, rota ve dubalar. file:// ile açılabilsin diye düz <script> dosyası.
    let nk = |p: &Nokta| format!("[{:.2},{:.2}]", p.0, p.1);
    let liste = |n: &[Nokta]| n.iter().map(nk).collect::<Vec<_>>().join(",");
    let mut zj = Vec::new();
    for (zi, z0) in zincirler.iter().enumerate() {
        if z0.len() < 2 || tuketilen[zi] {
            continue;
        }
        let ada = kapali_mi(z0);
        let z = if ada { &ada_poliler[ada_indeks[&zi]] } else { z0 };
        zj.push(format!("{{\"ada\":{ada},\"n\":[{}]}}", liste(z)));
    }
    let mut seyrek: Vec<Nokta> = Vec::new();
    for p in &r {
        if seyrek.last().is_none_or(|q| ((p.0 - q.0).powi(2) + (p.1 - q.1).powi(2)).sqrt() >= 0.5) {
            seyrek.push(*p);
        }
    }
    let veri = format!(
        "// dunya_uret üretir; elle düzenlemeyin.\nconst VERI = {{\"lat0\":{lat0:.7},\"lon0\":{lon0:.7},\"sinir\":[{min_x:.1},{max_x:.1},{min_y:.1},{max_y:.1}],\"zincirler\":[{}],\"rota\":[{}],\"bariyer\":[{}]}};\n",
        zj.join(","),
        liste(&seyrek),
        bariyerler.iter().map(|(x, y, _)| nk(&(*x, *y))).collect::<Vec<_>>().join(","),
    );
    fs::write(format!("{klasor}/isaretci_veri.js"), veri).unwrap();
    println!(
        "Parkur: {} zincir ({} çizgi, {} ada), alan {:.0}x{:.0} m; araç başlangıcı x={:.1} y={:.1} yön={:.0}°; {} duba",
        zincirler.len(), cizgi_sayisi - ada_sayisi, ada_sayisi, max_x - min_x, max_y - min_y, bas.0, bas.1, yaw.to_degrees(), bariyerler.len()
    );
}
