//! GPS ve şerit (kamera) sürüşünün birleştirilmesi.
//!
//! İki kaynak da tek başına zorunlu değildir:
//! - GPS + şerit, düz yolda: şerit güvenine göre ağırlıklı karışım (en iyi durum).
//! - Virajda / dönüş yerinde: yalnızca GPS (şerit kamerası virajda yanıltıcı).
//! - GPS yok ama şerit güvenilir: yalnızca şerit, düşük hızla ve süre sınırıyla.
//! - Hiçbiri yok: dur.
//!
//! Direksiyon PWM ölçeği mevcut sürüşle aynıdır: 1301 merkez, ±`sapma_maks`.

/// Sürüş kaynağı. Değerler C/Python tarafında da aynıdır.
#[repr(i32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SurusModu {
    GpsSerit = 0,
    Gps = 1,
    Serit = 2,
    Dur = 3,
}

#[derive(Clone, Copy, Debug)]
pub struct BirlestirmeGirdisi {
    /// Geçerli ve taze GPS konumu var mı (Kalman kabul etti, fix geçerli).
    pub gps_gecerli: bool,
    /// GPS'e göre hesaplanmış direksiyon (PWM, 1301 merkez).
    pub gps_direksiyon: f64,
    /// Rota ilerisinde viraj / dönüş var mı.
    pub virajda: bool,
    /// Şerit merkezine göre normalize sapma (-1 sol … +1 sağ düzeltme).
    pub serit_ofset: f64,
    /// Şerit algılama güveni (0…1). Bayat veri 0 gelir.
    pub serit_guven: f64,
    /// GPS en son ne zaman geçerliydi (sn). GPS geçerliyse 0.
    pub gps_kayip_s: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct BirlestirmeAyari {
    pub serit_guven_esik: f64,
    pub serit_agirlik_maks: f64,
    pub serit_duzeltme_maks_px: f64,
    pub direksiyon_sapma_maks: f64,
    /// GPS kaybında yalnız şeritle en çok bu kadar sürülür.
    pub serit_tek_maks_s: f64,
    /// Yalnız şerit modunda hız çarpanı (0…1).
    pub serit_tek_hiz: f64,
}

impl Default for BirlestirmeAyari {
    fn default() -> Self {
        Self {
            serit_guven_esik: 0.5,
            serit_agirlik_maks: 0.30,
            serit_duzeltme_maks_px: 90.0,
            direksiyon_sapma_maks: 100.0,
            serit_tek_maks_s: 8.0,
            serit_tek_hiz: 0.6,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurusKarari {
    pub mod_: SurusModu,
    pub direksiyon: f64,
    pub direksiyon_pwm: i32,
    /// İleri hıza uygulanacak çarpan (0 = dur).
    pub hiz_carpani: f64,
    /// Şeride verilen ağırlık (bilgi/log).
    pub serit_agirlik: f64,
}

pub fn birlestir(g: &BirlestirmeGirdisi, a: &BirlestirmeAyari) -> SurusKarari {
    let merkez = 1301.0;
    let alt = merkez - a.direksiyon_sapma_maks;
    let ust = merkez + a.direksiyon_sapma_maks;
    let serit_var = g.serit_guven.is_finite() && g.serit_ofset.is_finite() && g.serit_guven >= a.serit_guven_esik;
    let ofset = g.serit_ofset.clamp(-1.0, 1.0);
    let serit_direksiyon = merkez + ofset * a.serit_duzeltme_maks_px;

    let (mod_, direksiyon, hiz, agirlik) = if g.gps_gecerli && g.gps_direksiyon.is_finite() {
        if serit_var && !g.virajda {
            let w = g.serit_guven.min(a.serit_agirlik_maks).max(0.0);
            (SurusModu::GpsSerit, g.gps_direksiyon * (1.0 - w) + serit_direksiyon * w, 1.0, w)
        } else {
            (SurusModu::Gps, g.gps_direksiyon, 1.0, 0.0)
        }
    } else if serit_var && g.gps_kayip_s <= a.serit_tek_maks_s {
        (SurusModu::Serit, serit_direksiyon, a.serit_tek_hiz.clamp(0.0, 1.0), 1.0)
    } else {
        (SurusModu::Dur, merkez, 0.0, 0.0)
    };
    let direksiyon = direksiyon.clamp(alt, ust);
    SurusKarari { mod_, direksiyon, direksiyon_pwm: direksiyon.round() as i32, hiz_carpani: hiz, serit_agirlik: agirlik }
}

#[cfg(test)]
mod testler {
    use super::*;

    fn g() -> BirlestirmeGirdisi {
        BirlestirmeGirdisi { gps_gecerli: true, gps_direksiyon: 1301.0, virajda: false, serit_ofset: 0.0, serit_guven: 0.0, gps_kayip_s: 0.0 }
    }

    #[test]
    fn duz_yolda_iki_kaynak_karisir() {
        let k = birlestir(&BirlestirmeGirdisi { gps_direksiyon: 1341.0, serit_ofset: -0.5, serit_guven: 1.0, ..g() }, &Default::default());
        assert_eq!(k.mod_, SurusModu::GpsSerit);
        assert!((k.serit_agirlik - 0.30).abs() < 1e-9);
        // GPS ağırlıklı: 1341*0.70 + (1301-45)*0.30
        assert!((k.direksiyon - (1341.0 * 0.70 + 1256.0 * 0.30)).abs() < 1e-6);
    }

    #[test]
    fn virajda_yalniz_gps() {
        let k = birlestir(&BirlestirmeGirdisi { gps_direksiyon: 1380.0, serit_ofset: -1.0, serit_guven: 1.0, virajda: true, ..g() }, &Default::default());
        assert_eq!((k.mod_, k.direksiyon_pwm), (SurusModu::Gps, 1380));
    }

    #[test]
    fn dusuk_guvenli_serit_yok_sayilir() {
        let k = birlestir(&BirlestirmeGirdisi { serit_guven: 0.15, serit_ofset: 1.0, ..g() }, &Default::default());
        assert_eq!(k.mod_, SurusModu::Gps);
    }

    #[test]
    fn gps_yokken_serit_yavas_ve_sureli() {
        let a = BirlestirmeAyari::default();
        let k = birlestir(&BirlestirmeGirdisi { gps_gecerli: false, serit_guven: 0.8, serit_ofset: 0.3, gps_kayip_s: 2.0, ..g() }, &a);
        assert_eq!(k.mod_, SurusModu::Serit);
        assert_eq!(k.direksiyon_pwm, 1328);
        assert!((k.hiz_carpani - 0.6).abs() < 1e-9);
        let k = birlestir(&BirlestirmeGirdisi { gps_gecerli: false, serit_guven: 0.8, gps_kayip_s: 9.0, ..g() }, &a);
        assert_eq!(k.mod_, SurusModu::Dur);
    }

    #[test]
    fn hicbiri_yoksa_dur() {
        let k = birlestir(&BirlestirmeGirdisi { gps_gecerli: false, ..g() }, &Default::default());
        assert_eq!((k.mod_, k.direksiyon_pwm, k.hiz_carpani), (SurusModu::Dur, 1301, 0.0));
    }

    #[test]
    fn direksiyon_sinirlanir_ve_bozuk_veri_guvenli() {
        let k = birlestir(&BirlestirmeGirdisi { gps_direksiyon: 2000.0, ..g() }, &Default::default());
        assert_eq!(k.direksiyon_pwm, 1401);
        let k = birlestir(&BirlestirmeGirdisi { gps_gecerli: false, serit_guven: f64::NAN, ..g() }, &Default::default());
        assert_eq!(k.mod_, SurusModu::Dur);
    }
}
