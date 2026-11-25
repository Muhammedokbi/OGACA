//! Küçük, bağımlılıksız JSON okuyucu (yalnızca istek gövdeleri için).

#[derive(Clone, Debug, PartialEq)]
pub enum Json {
    Null,
    Bool(bool),
    Sayi(f64),
    Metin(String),
    Dizi(Vec<Json>),
    Nesne(Vec<(String, Json)>),
}

impl Json {
    pub fn al(&self, anahtar: &str) -> Option<&Json> {
        match self {
            Json::Nesne(alanlar) => alanlar.iter().find(|(k, _)| k == anahtar).map(|(_, v)| v),
            _ => None,
        }
    }

    pub fn sayi(&self) -> Option<f64> {
        match self {
            Json::Sayi(s) if s.is_finite() => Some(*s),
            _ => None,
        }
    }

    pub fn metin(&self) -> Option<&str> {
        match self {
            Json::Metin(s) => Some(s),
            _ => None,
        }
    }

    pub fn dizi(&self) -> Option<&[Json]> {
        match self {
            Json::Dizi(d) => Some(d),
            _ => None,
        }
    }

    pub fn dogru(&self) -> bool {
        matches!(self, Json::Bool(true))
    }

    /// `[[lat, lon], ...]` biçimindeki nokta listesi.
    pub fn noktalar(&self) -> Option<Vec<(f64, f64)>> {
        self.dizi()?
            .iter()
            .map(|p| {
                let p = p.dizi()?;
                Some((p.first()?.sayi()?, p.get(1)?.sayi()?))
            })
            .collect()
    }
}

pub fn coz(metin: &str) -> Result<Json, String> {
    let mut c = Cozucu { b: metin.as_bytes(), i: 0, derinlik: 0 };
    let deger = c.deger()?;
    c.bosluk();
    if c.i != c.b.len() {
        return Err(format!("fazla veri ({}. bayt)", c.i));
    }
    Ok(deger)
}

struct Cozucu<'a> {
    b: &'a [u8],
    i: usize,
    derinlik: usize,
}

impl Cozucu<'_> {
    fn bosluk(&mut self) {
        while self.i < self.b.len() && matches!(self.b[self.i], b' ' | b'\n' | b'\r' | b'\t') {
            self.i += 1;
        }
    }

    fn bekle(&mut self, c: u8) -> Result<(), String> {
        self.bosluk();
        if self.b.get(self.i) == Some(&c) {
            self.i += 1;
            Ok(())
        } else {
            Err(format!("'{}' bekleniyordu ({}. bayt)", c as char, self.i))
        }
    }

    fn deger(&mut self) -> Result<Json, String> {
        self.bosluk();
        let Some(&c) = self.b.get(self.i) else { return Err("beklenmeyen son".into()) };
        match c {
            b'{' | b'[' => {
                self.derinlik += 1;
                if self.derinlik > 64 {
                    return Err("çok derin".into());
                }
                let sonuc = if c == b'{' { self.nesne() } else { self.dizi() };
                self.derinlik -= 1;
                sonuc
            }
            b'"' => Ok(Json::Metin(self.metin()?)),
            b't' => self.kelime("true", Json::Bool(true)),
            b'f' => self.kelime("false", Json::Bool(false)),
            b'n' => self.kelime("null", Json::Null),
            _ => self.sayi(),
        }
    }

    fn kelime(&mut self, k: &str, deger: Json) -> Result<Json, String> {
        if self.b[self.i..].starts_with(k.as_bytes()) {
            self.i += k.len();
            Ok(deger)
        } else {
            Err(format!("geçersiz değer ({}. bayt)", self.i))
        }
    }

    fn sayi(&mut self) -> Result<Json, String> {
        let bas = self.i;
        while self.i < self.b.len() && matches!(self.b[self.i], b'0'..=b'9' | b'-' | b'+' | b'.' | b'e' | b'E') {
            self.i += 1;
        }
        std::str::from_utf8(&self.b[bas..self.i])
            .ok()
            .and_then(|s| s.parse().ok())
            .map(Json::Sayi)
            .ok_or_else(|| format!("geçersiz sayı ({bas}. bayt)"))
    }

    fn metin(&mut self) -> Result<String, String> {
        self.i += 1; // açılış tırnağı
        let mut out = String::new();
        loop {
            let Some(&c) = self.b.get(self.i) else { return Err("kapanmamış metin".into()) };
            self.i += 1;
            match c {
                b'"' => return Ok(out),
                b'\\' => {
                    let Some(&k) = self.b.get(self.i) else { return Err("kapanmamış metin".into()) };
                    self.i += 1;
                    match k {
                        b'n' => out.push('\n'),
                        b't' => out.push('\t'),
                        b'r' => out.push('\r'),
                        b'b' => out.push('\u{8}'),
                        b'f' => out.push('\u{c}'),
                        b'u' => {
                            let hex = self.b.get(self.i..self.i + 4).ok_or("eksik \\u")?;
                            self.i += 4;
                            let kod = u32::from_str_radix(std::str::from_utf8(hex).map_err(|_| "geçersiz \\u")?, 16)
                                .map_err(|_| "geçersiz \\u")?;
                            out.push(char::from_u32(kod).unwrap_or('\u{fffd}'));
                        }
                        diger => out.push(diger as char),
                    }
                }
                _ => {
                    // UTF-8 çok baytlı karakterleri olduğu gibi kopyala
                    let bas = self.i - 1;
                    let mut son = self.i;
                    while son < self.b.len() && (self.b[son] & 0xC0) == 0x80 {
                        son += 1;
                    }
                    out.push_str(std::str::from_utf8(&self.b[bas..son]).map_err(|_| "geçersiz UTF-8")?);
                    self.i = son;
                }
            }
        }
    }

    fn dizi(&mut self) -> Result<Json, String> {
        self.i += 1;
        let mut ogeler = Vec::new();
        self.bosluk();
        if self.b.get(self.i) == Some(&b']') {
            self.i += 1;
            return Ok(Json::Dizi(ogeler));
        }
        loop {
            ogeler.push(self.deger()?);
            self.bosluk();
            match self.b.get(self.i) {
                Some(b',') => self.i += 1,
                Some(b']') => {
                    self.i += 1;
                    return Ok(Json::Dizi(ogeler));
                }
                _ => return Err(format!("',' ya da ']' bekleniyordu ({}. bayt)", self.i)),
            }
        }
    }

    fn nesne(&mut self) -> Result<Json, String> {
        self.i += 1;
        let mut alanlar = Vec::new();
        self.bosluk();
        if self.b.get(self.i) == Some(&b'}') {
            self.i += 1;
            return Ok(Json::Nesne(alanlar));
        }
        loop {
            self.bosluk();
            if self.b.get(self.i) != Some(&b'"') {
                return Err(format!("alan adı bekleniyordu ({}. bayt)", self.i));
            }
            let anahtar = self.metin()?;
            self.bekle(b':')?;
            alanlar.push((anahtar, self.deger()?));
            self.bosluk();
            match self.b.get(self.i) {
                Some(b',') => self.i += 1,
                Some(b'}') => {
                    self.i += 1;
                    return Ok(Json::Nesne(alanlar));
                }
                _ => return Err(format!("',' ya da '}}' bekleniyordu ({}. bayt)", self.i)),
            }
        }
    }
}

#[cfg(test)]
mod testler {
    use super::*;

    #[test]
    fn ic_ice_veri_okunur() {
        let j = coz(r#"{"rota":[[40.79,29.5],[40.8,29.51]],"ad":"Şerit \"1\"","onay":true}"#).unwrap();
        assert_eq!(j.al("rota").unwrap().noktalar().unwrap().len(), 2);
        assert_eq!(j.al("ad").unwrap().metin(), Some("Şerit \"1\""));
        assert!(j.al("onay").unwrap().dogru());
    }

    #[test]
    fn bozuk_veri_reddedilir() {
        assert!(coz("{\"a\":").is_err());
        assert!(coz("[1,2").is_err());
        assert!(coz("{} x").is_err());
    }
}
