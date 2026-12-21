//! İşletim sistemine özel küçük işler (harici crate olmadan).
//!
//! Linux (araç bilgisayarı): süreç grupları + POSIX sinyalleri, localtime_r, /dev/urandom.
//! Windows (yalnız planlama/izleme sürümü): ROS ve servisler yok; süreç ağacı
//! `taskkill /T` ile kapatılır, saat GetLocalTime, rastgele bayt RtlGenRandom,
//! Ctrl+C SetConsoleCtrlHandler ile yakalanır.

use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};

pub const SIGHUP: i32 = 1;
pub const SIGINT: i32 = 2;
pub const SIGKILL: i32 = 9;
pub const SIGTERM: i32 = 15;

/// Servisler (ROS, Docker, Gazebo, bash betikleri) bu platformda çalışabilir mi?
pub const SERVISLER_DESTEKLENIR: bool = cfg!(unix);

/// Kapatma isteğini (SIGINT/SIGTERM/SIGHUP ya da Windows'ta Ctrl+C / konsol kapanışı) işaretleyen bayrak.
static KAPATMA_BAYRAGI: AtomicBool = AtomicBool::new(false);

pub fn kapatma_istendi() -> bool {
    KAPATMA_BAYRAGI.load(Ordering::SeqCst)
}

pub fn kapatma_iste() {
    KAPATMA_BAYRAGI.store(true, Ordering::SeqCst);
}

// ------------------------------------------------------------------ Unix

#[cfg(unix)]
mod imp {
    use super::*;
    use std::os::unix::process::CommandExt;

    #[repr(C)]
    struct Tm {
        tm_sec: i32,
        tm_min: i32,
        tm_hour: i32,
        tm_mday: i32,
        tm_mon: i32,
        tm_year: i32,
        tm_wday: i32,
        tm_yday: i32,
        tm_isdst: i32,
        tm_gmtoff: i64,
        tm_zone: *const u8,
    }

    extern "C" {
        fn signal(signum: i32, handler: usize) -> usize;
        fn kill(pid: i32, sig: i32) -> i32;
        fn localtime_r(time: *const i64, result: *mut Tm) -> *mut Tm;
    }

    extern "C" fn sinyal_yakala(_: i32) {
        kapatma_iste();
    }

    pub fn ayri_surec_grubu(komut: &mut Command) {
        komut.process_group(0);
    }

    pub fn grup_sinyali(pid: u32, sinyal: i32) -> Result<(), String> {
        let grup = i32::try_from(pid).map_err(|_| format!("süreç numarası aralık dışı: {pid}"))?;
        // SAFETY: negatif pid = süreç grubu (ayri_surec_grubu ile grup lideri yapıldı).
        if unsafe { kill(-grup, sinyal) } == 0 {
            Ok(())
        } else {
            Err(std::io::Error::last_os_error().to_string())
        }
    }

    pub fn surec_sinyali(pid: u32, sinyal: i32) {
        if let Ok(pid) = i32::try_from(pid) {
            // SAFETY: yalnızca sinyal gönderir; başarısızlık yok sayılır.
            unsafe { kill(pid, sinyal) };
        }
    }

    pub fn kapatma_sinyallerini_yakala() {
        // SAFETY: işleyici yalnızca atomik bir bayrak yazar.
        unsafe {
            for s in [SIGINT, SIGTERM, SIGHUP] {
                signal(s, sinyal_yakala as *const () as usize);
            }
        }
    }

    pub fn yerel_saat() -> Option<(u32, u32, u32)> {
        let simdi = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs() as i64)
            .unwrap_or(0);
        let mut tm = Tm {
            tm_sec: 0, tm_min: 0, tm_hour: 0, tm_mday: 0, tm_mon: 0, tm_year: 0,
            tm_wday: 0, tm_yday: 0, tm_isdst: 0, tm_gmtoff: 0, tm_zone: std::ptr::null(),
        };
        // SAFETY: localtime_r yalnızca verilen tm yapısına yazar.
        if unsafe { localtime_r(&simdi, &mut tm) }.is_null() {
            return None;
        }
        Some((tm.tm_hour as u32, tm.tm_min as u32, tm.tm_sec as u32))
    }

    pub fn rastgele_doldur(tampon: &mut [u8]) -> bool {
        use std::io::Read;
        std::fs::File::open("/dev/urandom").and_then(|mut f| f.read_exact(tampon)).is_ok()
    }
}

// ------------------------------------------------------------------ Windows

#[cfg(windows)]
mod imp {
    use super::*;
    use std::os::windows::process::CommandExt;

    const CREATE_NEW_PROCESS_GROUP: u32 = 0x0000_0200;
    const CREATE_NO_WINDOW: u32 = 0x0800_0000;

    #[repr(C)]
    struct SystemTime {
        w_year: u16,
        w_month: u16,
        w_day_of_week: u16,
        w_day: u16,
        w_hour: u16,
        w_minute: u16,
        w_second: u16,
        w_milliseconds: u16,
    }

    #[link(name = "kernel32")]
    extern "system" {
        fn GetLocalTime(t: *mut SystemTime);
        fn SetConsoleCtrlHandler(handler: Option<unsafe extern "system" fn(u32) -> i32>, add: i32) -> i32;
    }

    #[link(name = "advapi32")]
    extern "system" {
        #[link_name = "SystemFunction036"]
        fn RtlGenRandom(tampon: *mut u8, uzunluk: u32) -> u8;
    }

    unsafe extern "system" fn konsol_olayi(_tur: u32) -> i32 {
        kapatma_iste();
        1
    }

    pub fn ayri_surec_grubu(komut: &mut Command) {
        komut.creation_flags(CREATE_NEW_PROCESS_GROUP | CREATE_NO_WINDOW);
    }

    /// Windows'ta POSIX sinyali yok. SIGINT'te bir şey yapılmaz (konsolsuz
    /// süreçlere iletilemez); SIGTERM/SIGKILL süreç ağacını zorla kapatır.
    pub fn grup_sinyali(pid: u32, sinyal: i32) -> Result<(), String> {
        if sinyal == SIGINT {
            return Ok(());
        }
        let durum = Command::new("taskkill")
            .args(["/PID", &pid.to_string(), "/T", "/F"])
            .creation_flags(CREATE_NO_WINDOW)
            .status()
            .map_err(|e| e.to_string())?;
        if durum.success() { Ok(()) } else { Err(format!("taskkill başarısız: {durum}")) }
    }

    pub fn surec_sinyali(pid: u32, sinyal: i32) {
        if sinyal != SIGINT {
            let _ = Command::new("taskkill")
                .args(["/PID", &pid.to_string(), "/F"])
                .creation_flags(CREATE_NO_WINDOW)
                .status();
        }
    }

    pub fn kapatma_sinyallerini_yakala() {
        // SAFETY: işleyici yalnızca atomik bir bayrak yazar.
        unsafe {
            SetConsoleCtrlHandler(Some(konsol_olayi), 1);
        }
    }

    pub fn yerel_saat() -> Option<(u32, u32, u32)> {
        let mut t = SystemTime {
            w_year: 0, w_month: 0, w_day_of_week: 0, w_day: 0,
            w_hour: 0, w_minute: 0, w_second: 0, w_milliseconds: 0,
        };
        // SAFETY: GetLocalTime yalnızca verilen yapıya yazar.
        unsafe { GetLocalTime(&mut t) };
        Some((u32::from(t.w_hour), u32::from(t.w_minute), u32::from(t.w_second)))
    }

    pub fn rastgele_doldur(tampon: &mut [u8]) -> bool {
        let Ok(n) = u32::try_from(tampon.len()) else { return false };
        // SAFETY: tampon n bayt yazılabilir.
        unsafe { RtlGenRandom(tampon.as_mut_ptr(), n) != 0 }
    }
}

/// Komutu kendi süreç grubunda başlat (kapatırken bütün alt süreçleriyle birlikte durdurulabilsin).
pub fn ayri_surec_grubu(komut: &mut Command) {
    imp::ayri_surec_grubu(komut)
}

/// Süreç grubuna sinyal gönder (Windows'ta: bkz. `imp::grup_sinyali`).
pub fn grup_sinyali(pid: u32, sinyal: i32) -> Result<(), String> {
    imp::grup_sinyali(pid, sinyal)
}

/// Tek bir sürece sinyal (grup değil). Başarısızlık yok sayılır.
pub fn surec_sinyali(pid: u32, sinyal: i32) {
    imp::surec_sinyali(pid, sinyal)
}

/// SIGINT/SIGTERM/SIGHUP (Windows: Ctrl+C, konsol kapanışı) gelince `kapatma_istendi()` true olur.
pub fn kapatma_sinyallerini_yakala() {
    imp::kapatma_sinyallerini_yakala()
}

/// Yerel saat "SS:DD:ss".
pub fn saat_metni() -> String {
    match imp::yerel_saat() {
        Some((s, d, sn)) => format!("{s:02}:{d:02}:{sn:02}"),
        None => "--:--:--".into(),
    }
}

/// İşletim sisteminin güvenli rastgele kaynağından doldurur; başarısızsa false.
pub fn rastgele_doldur(tampon: &mut [u8]) -> bool {
    imp::rastgele_doldur(tampon)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn saat_bicimi() {
        let s = saat_metni();
        assert_eq!(s.len(), 8, "{s}");
        assert_eq!(&s[2..3], ":");
    }

    #[test]
    fn rastgele_dolar() {
        let mut a = [0u8; 16];
        let mut b = [0u8; 16];
        assert!(rastgele_doldur(&mut a));
        assert!(rastgele_doldur(&mut b));
        assert_ne!(a, b);
    }
}
