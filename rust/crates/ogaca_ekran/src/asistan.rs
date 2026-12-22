//! Asistan: Türkçe komutu güvenli, beyaz listedeki bir eyleme çevirir.
//!
//! Karar her zaman kurallıdır ve deterministiktir; bir dil modeli (LLM)
//! yalnızca serbest metni bu eylemlerden birine eşlemek için öneri verebilir,
//! araca doğrudan komut veremez. Aracı hareket ettirebilecek eylemler ekranda
//! ayrıca onay ister; durdurma eylemleri onaysız ve önceliklidir.

#[derive(Clone, Debug, PartialEq)]
pub enum Eylem {
    HepsiniDurdur,
    OtonomDur,
    OtonomBasla,
    ParkHedefi(u32),
    ServisBaslat(&'static str),
    ServisDurdur(&'static str),
    Durum,
}

impl Eylem {
    /// Aracı hareket ettirebilir mi (ekranda onay gerekir)
    pub fn onay_gerekli(&self) -> bool {
        matches!(self, Eylem::OtonomBasla | Eylem::ServisBaslat("gps") | Eylem::ParkHedefi(_))
    }

    pub fn aciklama(&self) -> String {
        match self {
            Eylem::HepsiniDurdur => "Tüm servisler durdurulacak.".into(),
            Eylem::OtonomDur => "Otonom sürüş bitirilecek; araç durur.".into(),
            Eylem::OtonomBasla => "Otonom sürüş başlatılacak; araç hareket eder.".into(),
            Eylem::ParkHedefi(n) => format!("Son durak park {n} olarak değiştirilecek."),
            Eylem::ServisBaslat(id) => format!("“{}” başlatılacak.", servis_adi(id)),
            Eylem::ServisDurdur(id) => format!("“{}” durdurulacak.", servis_adi(id)),
            Eylem::Durum => "Durum özeti.".into(),
        }
    }

    pub fn kod(&self) -> String {
        match self {
            Eylem::HepsiniDurdur => "hepsini_durdur".into(),
            Eylem::OtonomDur => "otonom_dur".into(),
            Eylem::OtonomBasla => "otonom_basla".into(),
            Eylem::ParkHedefi(n) => format!("park:{n}"),
            Eylem::ServisBaslat(id) => format!("baslat:{id}"),
            Eylem::ServisDurdur(id) => format!("durdur:{id}"),
            Eylem::Durum => "durum".into(),
        }
    }
}

pub fn servis_adi(id: &str) -> &'static str {
    match id {
        "mavros" => "Uçuş kontrolcüsü ve GPS",
        "rslidar" => "LiDAR sensörü",
        "nav2" => "Navigasyon (Nav2)",
        "rviz" => "Harita ekranı (RViz)",
        "gps" => "GPS rota takibi",
        "engel_zed" => "Ön kamera · engel algılama",
        "serit_zed" => "Şerit kamerası",
        "tabela_zed" => "Trafik levhası algılama",
        "llm_ogaca" => "LLM yorumcu",
        "lio_sam" => "LIO-SAM haritalama",
        "glim" => "GLIM haritalama",
        _ => "servis",
    }
}

fn sade(metin: &str) -> String {
    metin
        .chars()
        .map(|c| match c {
            'ı' | 'İ' | 'I' => 'i',
            'ş' | 'Ş' => 's',
            'ğ' | 'Ğ' => 'g',
            'ü' | 'Ü' => 'u',
            'ö' | 'Ö' => 'o',
            'ç' | 'Ç' => 'c',
            c if c.is_alphanumeric() => c.to_ascii_lowercase(),
            _ => ' ',
        })
        .collect()
}

/// Servis anahtar kelimeleri (sadeleştirilmiş, kelime başı eşleşir)
const SERVISLER: &[(&str, &[&str])] = &[
    // Varsayılan haritalama GLIM (GPU); LIO-SAM yalnız adıyla istenince
    ("glim", &["glim", "harita cikar", "haritalama", "haritala"]),
    ("lio_sam", &["lio"]),
    ("rslidar", &["lidar"]),
    ("nav2", &["nav2", "navigasyon"]),
    ("rviz", &["rviz"]),
    ("mavros", &["mavros", "ucus", "kontrolcu", "imu"]),
    ("serit_zed", &["serit"]),
    ("tabela_zed", &["tabela", "levha"]),
    ("engel_zed", &["engel", "kamera"]),
    ("llm_ogaca", &["llm", "yorumcu", "gemma"]),
    ("gps", &["gps", "rota takip", "rota takibi"]),
];

pub fn anla(metin: &str) -> Option<Eylem> {
    let s = sade(metin);
    let kelimeler: Vec<&str> = s.split_whitespace().collect();
    let var = |k: &str| kelimeler.iter().any(|w| w.starts_with(k)) || (k.contains(' ') && s.contains(k));
    if kelimeler.is_empty() {
        return None;
    }
    // "dur" kelimesi "durum", "durak" ile karışmasın: yalnız durdurma biçimleri
    let dur_kelimesi = kelimeler.iter().any(|w| {
        *w == "dur" || *w == "durun" || w.starts_with("durdur") || w.starts_with("dursun")
    });
    // 1) Durdurma her şeyden önce
    if var("acil") || (var("hepsi") || var("tum")) && (dur_kelimesi || var("kapat")) {
        return Some(Eylem::HepsiniDurdur);
    }
    let durdur = dur_kelimesi || var("kapat") || var("bitir") || var("stop") || var("kes");
    let baslat = var("baslat") || var("ac") || var("calistir") || var("sur") || var("git") || var("basla") || var("kalk");
    // 2) Park hedefi: "park 3", "3 numarali parka git", "hedef 2"
    if var("park") || var("hedef") || var("durak") {
        if let Some(n) = kelimeler.iter().find_map(|w| w.parse::<u32>().ok()) {
            return Some(Eylem::ParkHedefi(n));
        }
        const SAYILAR: &[(&str, u32)] = &[("bir", 1), ("iki", 2), ("uc", 3), ("dort", 4), ("bes", 5), ("alti", 6)];
        if let Some(&(_, n)) = SAYILAR.iter().find(|(k, _)| kelimeler.contains(k)) {
            return Some(Eylem::ParkHedefi(n));
        }
    }
    // 3) Belirli bir servis
    for (id, anahtarlar) in SERVISLER {
        if anahtarlar.iter().any(|k| var(k)) {
            if durdur {
                return Some(Eylem::ServisDurdur(id));
            }
            if baslat {
                return Some(Eylem::ServisBaslat(id));
            }
        }
    }
    // 4) Otonom sürüş
    if var("otonom") || var("surus") || var("arac") || kelimeler.len() == 1 {
        if durdur {
            return Some(Eylem::OtonomDur);
        }
        if baslat {
            return Some(Eylem::OtonomBasla);
        }
    }
    if var("durum") || var("nasil") || var("ne yap") || var("rapor") {
        return Some(Eylem::Durum);
    }
    None
}

#[cfg(test)]
mod testler {
    use super::*;

    #[test]
    fn durdurma_onceliklidir() {
        assert_eq!(anla("ACİL DUR!"), Some(Eylem::HepsiniDurdur));
        assert_eq!(anla("hepsini kapat"), Some(Eylem::HepsiniDurdur));
        assert_eq!(anla("dur"), Some(Eylem::OtonomDur));
        assert_eq!(anla("otonom sürüşü bitir"), Some(Eylem::OtonomDur));
    }

    #[test]
    fn park_ve_servis_anlasilir() {
        assert_eq!(anla("3 numaralı parka git"), Some(Eylem::ParkHedefi(3)));
        assert_eq!(anla("park iki"), Some(Eylem::ParkHedefi(2)));
        assert_eq!(anla("LiDAR'ı başlat"), Some(Eylem::ServisBaslat("rslidar")));
        assert_eq!(anla("şerit kamerasını kapat"), Some(Eylem::ServisDurdur("serit_zed")));
        assert_eq!(anla("haritalamayı başlat"), Some(Eylem::ServisBaslat("glim")));
        assert_eq!(anla("lio sam başlat"), Some(Eylem::ServisBaslat("lio_sam")));
        assert_eq!(anla("glim başlat"), Some(Eylem::ServisBaslat("glim")));
        assert_eq!(anla("otonom sür"), Some(Eylem::OtonomBasla));
        assert_eq!(anla("durum nedir"), Some(Eylem::Durum));
        assert_eq!(anla("durum"), Some(Eylem::Durum));
        assert_eq!(anla("aracı durdur"), Some(Eylem::OtonomDur));
        assert_eq!(anla("bugün hava güzel"), None);
    }

    #[test]
    fn hareket_ettirenler_onay_ister() {
        assert!(Eylem::OtonomBasla.onay_gerekli());
        assert!(Eylem::ServisBaslat("gps").onay_gerekli());
        assert!(!Eylem::OtonomDur.onay_gerekli());
        assert!(!Eylem::HepsiniDurdur.onay_gerekli());
    }
}
