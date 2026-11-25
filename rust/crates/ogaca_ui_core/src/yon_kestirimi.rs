//! Konumdan düşük gecikmeli yön kestirimi.
//!
//! Mevcut kestirici (her 0,5 m'de bir ölçüp 0,2 katsayıyla üstel yumuşatma)
//! yönü birkaç metre geriden takip eder; simülasyonda bu gecikme aracın
//! düzlükte yılan gibi salınmasına yol açıyor. Bu kestirici yönü, son
//! `pencere_m` kadar yolun başından sonuna olan doğrultudan hesaplar:
//! gürültü pencere uzunluğuna bölünür, gecikme ise yalnızca pencerenin
//! yarısı kadardır. Araç durunca son yön korunur.

use std::collections::VecDeque;

use crate::drive_math::{bearing_degrees, haversine_m};

#[derive(Clone, Debug)]
pub struct PencereYonKestirici {
    pencere_m: f64,
    noktalar: VecDeque<(f64, f64)>,
    son_yon: Option<f64>,
    olculdu: bool,
}

/// Yönün kaynağı: 0 başlangıç yönü, 1 bu adımda konumdan ölçüldü, 2 son bilinen yön.
pub const KAYNAK_BASLANGIC: u32 = 0;
pub const KAYNAK_KONUM: u32 = 1;
pub const KAYNAK_SON_BILINEN: u32 = 2;

impl PencereYonKestirici {
    pub fn new(pencere_m: f64) -> Self {
        Self { pencere_m: pencere_m.max(0.3), noktalar: VecDeque::new(), son_yon: None, olculdu: false }
    }

    /// `guncelle` ile aynı; ayrıca yönün kaynağını döner.
    pub fn guncelle_kaynakli(&mut self, lat: f64, lon: f64) -> (Option<f64>, u32) {
        let onceki = self.son_yon;
        let olculmus_miydi = self.olculdu;
        let yon = self.guncelle(lat, lon);
        let kaynak = if self.olculdu && (yon != onceki || !olculmus_miydi) {
            KAYNAK_KONUM
        } else if self.olculdu {
            KAYNAK_SON_BILINEN
        } else {
            KAYNAK_BASLANGIC
        };
        (yon, kaynak)
    }

    /// Yeni (filtrelenmiş) GPS konumu ekler, güncel yönü (derece, pusula) döner.
    pub fn guncelle(&mut self, lat: f64, lon: f64) -> Option<f64> {
        if let Some(&son) = self.noktalar.back() {
            // Durağan gürültü yön üretmesin: 5 cm'den az hareket yok sayılır
            if haversine_m(son.0, son.1, lat, lon) < 0.05 {
                return self.son_yon;
            }
        }
        self.noktalar.push_back((lat, lon));
        // Pencerenin başını, uzunluğu pencereyi aşmayacak şekilde ilerlet
        while self.noktalar.len() > 2 {
            let ikinci = self.noktalar[1];
            if haversine_m(ikinci.0, ikinci.1, lat, lon) >= self.pencere_m {
                self.noktalar.pop_front();
            } else {
                break;
            }
        }
        let bas = *self.noktalar.front()?;
        if haversine_m(bas.0, bas.1, lat, lon) >= self.pencere_m * 0.6 {
            self.son_yon = Some(bearing_degrees(bas.0, bas.1, lat, lon));
            self.olculdu = true;
        }
        if self.noktalar.len() > 400 {
            self.noktalar.pop_front();
        }
        self.son_yon
    }

    pub fn yon(&self) -> Option<f64> {
        self.son_yon
    }

    /// Başlangıç yönü (ör. rotanın ilk doğrultusu) — ilk metrelerde kullanılır.
    pub fn baslangic_yonu(&mut self, yon: f64) {
        if self.son_yon.is_none() {
            self.son_yon = Some(yon.rem_euclid(360.0));
        }
    }
}

#[cfg(test)]
mod testler {
    use super::*;

    #[test]
    fn duz_gidiste_yon_dogru_ve_gecikmesiz() {
        let mut k = PencereYonKestirici::new(1.5);
        let mut son = None;
        // doğuya (90°) 0,1 m adımlarla
        for i in 0..40 {
            son = k.guncelle(40.79, 29.5 + i as f64 * 0.1 / (111_320.0 * 40.79f64.to_radians().cos()));
        }
        assert!((son.unwrap() - 90.0).abs() < 0.5, "{son:?}");
        // kuzeye dönüş: 2 m sonra yön kuzeye yakın olmalı (eski yöntem hâlâ ~60° geride kalırdı)
        let (lat0, lon0) = (40.79, 29.5 + 39.0 * 0.1 / (111_320.0 * 40.79f64.to_radians().cos()));
        for i in 1..=20 {
            son = k.guncelle(lat0 + i as f64 * 0.1 / 111_320.0, lon0);
        }
        assert!(son.unwrap() < 10.0 || son.unwrap() > 350.0, "{son:?}");
    }

    #[test]
    fn duran_aracta_yon_korunur() {
        let mut k = PencereYonKestirici::new(1.5);
        k.baslangic_yonu(45.0);
        for _ in 0..10 {
            assert_eq!(k.guncelle(40.79, 29.5), Some(45.0));
        }
    }
}
