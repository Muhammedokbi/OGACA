use std::collections::BTreeMap;
use std::fs::{self, OpenOptions};
use std::io::{self, BufRead};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};

use crate::platform::{self, SIGINT, SIGKILL, SIGTERM};
const SIGNAL_GRACE_PERIOD: Duration = Duration::from_secs(2);
/// Haritalama servisleri SIGINT'te haritayı diske yazar; büyük haritada bu
/// saniyeler sürer. 2 sn sonra SIGTERM/SIGKILL gelirse kayıt yarım kalırdı.
const MAP_SAVE_GRACE_PERIOD: Duration = Duration::from_secs(30);

/// SIGINT'ten sonra SIGTERM'e geçmeden önce beklenecek süre.
fn interrupt_grace_period(service_id: &str) -> Duration {
    match service_id {
        "glim" | "lio_sam" => MAP_SAVE_GRACE_PERIOD,
        _ => SIGNAL_GRACE_PERIOD,
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ServiceState {
    Stopped,
    Starting,
    Running,
    Stopping,
    Failed,
}

impl ServiceState {
    pub fn label(self) -> &'static str {
        match self {
            Self::Stopped => "DURDU",
            Self::Starting => "BAŞLATILIYOR",
            Self::Running => "ÇALIŞIYOR",
            Self::Stopping => "DURDURULUYOR",
            Self::Failed => "HATA",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ServiceDefinition {
    pub id: &'static str,
    pub name: &'static str,
    pub description: &'static str,
    pub language: &'static str,
    pub language_group: ServiceLanguage,
    pub command: &'static str,
    pub working_directory: &'static str,
    pub requires_confirmation: bool,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ServiceLanguage {
    Rust,
    Cpp,
    Python,
    Mixed,
}

impl ServiceLanguage {
    pub fn label(self) -> &'static str {
        match self {
            Self::Rust => "Rust",
            Self::Cpp => "C++",
            Self::Python => "Python",
            Self::Mixed => "Karma",
        }
    }
}

const DEFINITIONS: &[ServiceDefinition] = &[
    ServiceDefinition {
        id: "rslidar",
        name: "LiDAR sensörü",
        description: "RoboSense sürücüsü; /rslidar_points yayımlar.",
        language: "Rust başlatıcı + C++ sürücü",
        language_group: ServiceLanguage::Mixed,
        command: "./rust/target/release/ogaca_lidar_launcher",
        working_directory: ".",
        requires_confirmation: false,
    },
    ServiceDefinition {
        id: "nav2",
        name: "Navigasyon ve engel haritası (Nav2)",
        description: "Mevcut Nav2 ve güvenlik kapısı zincirini çalıştırır.",
        language: "C++ ROS düğümleri + Python launch",
        language_group: ServiceLanguage::Mixed,
        command: "ros2 launch nav2_dry_run nav2_dry_run.launch.py",
        working_directory: ".",
        requires_confirmation: false,
    },
    ServiceDefinition {
        id: "rviz",
        name: "Harita ekranı (RViz)",
        description: "Nav2 GPS TF çerçevelerini görüntüler.",
        language: "C++ ROS uygulaması",
        language_group: ServiceLanguage::Cpp,
        command: "ros2 run rviz2 rviz2 -d nav2.rviz --ros-args -r /tf:=/nav2_gps/tf -r /tf_static:=/nav2_gps/tf_static",
        working_directory: ".",
        requires_confirmation: false,
    },
    ServiceDefinition {
        id: "mavros",
        name: "Uçuş kontrolcüsü ve GPS",
        description: "MAVROS üzerinden GPS ve IMU verisini ROS 2'ye aktarır.",
        language: "C++ ROS düğümleri + Python launch",
        language_group: ServiceLanguage::Cpp,
        command: "ros2 launch mavros apm.launch fcu_url:=/dev/serial/by-id/usb-Hex_ProfiCNC_CubeBlack_22004D001551393435393230-if00",
        working_directory: ".",
        requires_confirmation: false,
    },
    ServiceDefinition {
        id: "gps",
        name: "GPS rota takibi",
        description: "Araca sürüş komutu verebilir; güvenli test alanı gerekir.",
        language: "C++ sürüş düğümü + Rust karar çekirdeği",
        language_group: ServiceLanguage::Cpp,
        // Pencere açmadan çalışır; başlatma tetiği araç ekranındaki "Otonom sür"
        // düğmesinden (navigation/logs/otonom_basla) gelir. Kaynak: src/nav2_dry_run_cpp/src/gps_surus.cpp
        command: "../install/nav2_dry_run_cpp/lib/nav2_dry_run_cpp/gps_surus",
        working_directory: "navigation",
        requires_confirmation: true,
    },
    ServiceDefinition {
        id: "engel_zed",
        name: "Ön kamera · engel algılama",
        description: "C++ ZED kamerası ve Rust derinlik filtresiyle engel gözlemi yapar.",
        language: "C++ gözlemci + Rust derinlik filtresi",
        language_group: ServiceLanguage::Mixed,
        command: "../install/nav2_dry_run_cpp/lib/nav2_dry_run_cpp/zed_obstacle_observer",
        working_directory: "navigation",
        requires_confirmation: false,
    },
    ServiceDefinition {
        id: "serit_zed",
        name: "Şerit kamerası ve algılama",
        description: "Mevcut şerit ZED gözlemcisini başlatır.",
        language: "Python model/gözlemci + Rust şerit hesabı",
        language_group: ServiceLanguage::Mixed,
        command: "python3 serit_zed_gozlemci.py",
        working_directory: "navigation",
        requires_confirmation: false,
    },
    ServiceDefinition {
        id: "tabela_zed",
        name: "Trafik levhası algılama",
        description: "Mevcut trafik levhası algılayıcısını başlatır.",
        language: "Python çıkarım + Rust durma kanalı",
        language_group: ServiceLanguage::Mixed,
        command: "python3 zed_tabela.py",
        working_directory: "traffic_sign_detection",
        requires_confirmation: false,
    },
    ServiceDefinition {
        id: "lio_sam",
        name: "LIO-SAM haritalama",
        description: "LiDAR + IMU ile parkurun 3B haritasını çıkarır; durunca ~/ogaca-haritalar/ altına kaydeder.",
        language: "C++ ROS düğümleri",
        language_group: ServiceLanguage::Cpp,
        command: "./harita_baslat.sh",
        working_directory: "navigation/haritalama",
        requires_confirmation: false,
    },
    ServiceDefinition {
        id: "glim",
        name: "GLIM haritalama (GPU)",
        description: "LiDAR + IMU ile GPU'da harita ve odometri; döngüde haritayı geriye dönük düzeltir. Kendi 3B ekranı açılır; durunca ~/ogaca-haritalar/glim_<tarih>/ altına kaydeder.",
        language: "C++/CUDA ROS düğümü",
        language_group: ServiceLanguage::Cpp,
        command: "./glim_baslat.sh",
        working_directory: "navigation/haritalama",
        requires_confirmation: false,
    },
    ServiceDefinition {
        id: "llm_ogaca",
        name: "LLM-Ogaca yorumcu",
        description: "Gemma modeliyle araç, engel ve tabela durumunu izleyip yorum yazar; araca komut göndermez.",
        language: "Python LLM çıkarımı",
        language_group: ServiceLanguage::Python,
        command: "python3 izleyici.py",
        working_directory: "gemma4:12b",
        requires_confirmation: false,
    },
    ServiceDefinition {
        id: "operator_telemetry",
        name: "Rust arayüz telemetrisi",
        description: "ROS GPS, Nav2 ve güvenlik durumunu salt okunur aktarır.",
        language: "C++ ROS telemetri köprüsü",
        language_group: ServiceLanguage::Cpp,
        command: "ros2 run nav2_dry_run_cpp operator_telemetry_bridge",
        working_directory: ".",
        requires_confirmation: false,
    },
];

pub fn service_definitions() -> &'static [ServiceDefinition] {
    DEFINITIONS
}

#[derive(Clone, Debug)]
pub struct ServiceStatus {
    pub definition: ServiceDefinition,
    pub state: ServiceState,
    pub exit_code: Option<i32>,
    pub error: Option<String>,
}

struct ManagedService {
    definition: ServiceDefinition,
    child: Option<Child>,
    state: ServiceState,
    exit_code: Option<i32>,
    error: Option<String>,
    stop_stage: u8,
    stop_deadline: Option<Instant>,
}

/// Starts the current ROS 2 and perception commands as isolated process groups.
/// The ROS 2/Nav2 program binaries and their behavior are left untouched.
pub struct ServiceManager {
    project_root: PathBuf,
    log_directory: PathBuf,
    services: BTreeMap<&'static str, ManagedService>,
}

impl ServiceManager {
    pub fn new(project_root: impl Into<PathBuf>) -> Self {
        let project_root = project_root.into();
        let log_directory = project_root.join("operator_ui").join("loglar");
        let services = DEFINITIONS
            .iter()
            .copied()
            .map(|definition| {
                (
                    definition.id,
                    ManagedService {
                        definition,
                        child: None,
                        state: ServiceState::Stopped,
                        exit_code: None,
                        error: None,
                        stop_stage: 0,
                        stop_deadline: None,
                    },
                )
            })
            .collect();
        Self {
            project_root,
            log_directory,
            services,
        }
    }

    pub fn statuses(&self) -> Vec<ServiceStatus> {
        self.services
            .values()
            .map(|service| ServiceStatus {
                definition: service.definition,
                state: service.state,
                exit_code: service.exit_code,
                error: service.error.clone(),
            })
            .collect()
    }

    pub fn status(&self, service_id: &str) -> Option<ServiceStatus> {
        self.services.get(service_id).map(|service| ServiceStatus {
            definition: service.definition,
            state: service.state,
            exit_code: service.exit_code,
            error: service.error.clone(),
        })
    }

    /// Read the latest lines written by one managed service for the operator console.
    pub fn logs(&self, service_id: &str, max_lines: usize) -> Option<String> {
        let service = self.services.get(service_id)?;
        let path = self.log_directory.join(format!("{}.log", service.definition.id));
        let file = std::fs::File::open(path).ok()?;
        let mut lines = std::collections::VecDeque::with_capacity(max_lines.min(4096));
        for line in io::BufReader::new(file).lines() {
            match line {
                Ok(line) => {
                    if max_lines == 0 { continue; }
                    if lines.len() == max_lines { lines.pop_front(); }
                    lines.push_back(line);
                }
                Err(error) => return Some(format!("log okunamadi: {error}")),
            }
        }
        Some(lines.into_iter().collect::<Vec<_>>().join("\n"))
    }

    pub fn has_active_services(&self) -> bool {
        self.services
            .values()
            .any(|service| service.child.is_some())
    }

    pub fn all_stopped(&self) -> bool {
        !self.has_active_services()
    }

    pub fn start(&mut self, service_id: &str) -> Result<(), String> {
        let service = self
            .services
            .get_mut(service_id)
            .ok_or_else(|| format!("bilinmeyen servis: {service_id}"))?;
        if matches!(service.state, ServiceState::Starting | ServiceState::Running) {
            return Ok(());
        }
        if !platform::SERVISLER_DESTEKLENIR {
            return Err("Servisler (ROS, LiDAR, sürüş) yalnız Linux araç bilgisayarında çalışır; \
                        bu sürüm planlama ve izleme içindir."
                .to_owned());
        }

        fs::create_dir_all(&self.log_directory).map_err(io_message)?;
        let log_path = self.log_directory.join(format!("{}.log", service.definition.id));
        let mut log_file = OpenOptions::new()
            .create(true)
            .append(true)
            .open(&log_path)
            .map_err(io_message)?;
        use std::io::Write;
        writeln!(
            log_file,
            "\n===== Rust UI launch | {} =====\n$ {}",
            timestamp_seconds(),
            service.definition.command
        )
        .map_err(io_message)?;
        let stderr_file = log_file.try_clone().map_err(io_message)?;

        let working_directory = self.project_root.join(service.definition.working_directory);
        let script = launch_script(&self.project_root, &working_directory, service.definition.command);
        let mut command = Command::new("bash");
        command
            .args(["--noprofile", "--norc", "-c", &script])
            .current_dir(&self.project_root)
            .stdout(Stdio::from(log_file))
            .stderr(Stdio::from(stderr_file))
            .stdin(Stdio::null());
        clean_parent_environment(&mut command);
        platform::ayri_surec_grubu(&mut command);

        match command.spawn() {
            Ok(child) => {
                service.child = Some(child);
                service.state = ServiceState::Starting;
                service.exit_code = None;
                service.error = None;
                service.stop_stage = 0;
                service.stop_deadline = None;
                Ok(())
            }
            Err(error) => {
                service.state = ServiceState::Failed;
                service.error = Some(error.to_string());
                Err(error.to_string())
            }
        }
    }

    pub fn stop(&mut self, service_id: &str) -> Result<(), String> {
        let service = self
            .services
            .get_mut(service_id)
            .ok_or_else(|| format!("bilinmeyen servis: {service_id}"))?;
        let Some(child) = service.child.as_ref() else {
            service.state = ServiceState::Stopped;
            return Ok(());
        };

        send_group_signal(child.id(), SIGINT)?;
        service.state = ServiceState::Stopping;
        service.stop_stage = 1;
        service.stop_deadline = Some(Instant::now() + interrupt_grace_period(service_id));
        Ok(())
    }

    /// Polls child processes and escalates a requested stop from INT to TERM to KILL.
    pub fn refresh(&mut self) {
        let now = Instant::now();
        for service in self.services.values_mut() {
            let Some(child) = service.child.as_mut() else {
                continue;
            };
            match child.try_wait() {
                Ok(Some(status)) => {
                    service.exit_code = status.code();
                    service.child = None;
                    service.state = ServiceState::Stopped;
                    service.stop_stage = 0;
                    service.stop_deadline = None;
                    continue;
                }
                Ok(None) => {
                    if service.state == ServiceState::Starting {
                        service.state = ServiceState::Running;
                    }
                }
                Err(error) => {
                    service.state = ServiceState::Failed;
                    service.error = Some(error.to_string());
                    service.child = None;
                    continue;
                }
            }

            if service.state != ServiceState::Stopping
                || service.stop_deadline.map_or(true, |deadline| now < deadline)
            {
                continue;
            }

            let signal = match service.stop_stage {
                1 => SIGTERM,
                2 => SIGKILL,
                _ => {
                    service.state = ServiceState::Failed;
                    service.error = Some("process group did not exit after SIGKILL".to_owned());
                    service.stop_deadline = None;
                    continue;
                }
            };
            if let Some(child) = service.child.as_ref() {
                if let Err(error) = send_group_signal(child.id(), signal) {
                    service.error = Some(error.clone());
                    if signal != SIGKILL {
                        service.state = ServiceState::Failed;
                    }
                }
            }
            service.stop_stage += 1;
            service.stop_deadline = Some(now + SIGNAL_GRACE_PERIOD);
        }
    }

    pub fn stop_all(&mut self) {
        for service in self.services.values_mut() {
            if let Some(child) = service.child.as_ref() {
                let _ = send_group_signal(child.id(), SIGINT);
                service.state = ServiceState::Stopping;
                service.stop_stage = 1;
                service.stop_deadline =
                    Some(Instant::now() + interrupt_grace_period(service.definition.id));
            }
        }
    }
}

fn launch_script(project_root: &Path, working_directory: &Path, service_command: &str) -> String {
    let directory = shell_quote(&working_directory.to_string_lossy());
    let root = shell_quote(&project_root.to_string_lossy());
    let venv = shell_quote(&project_root.join(".venv/bin").to_string_lossy());
    let install_setup = shell_quote(&project_root.join("install/setup.bash").to_string_lossy());
    // Araç ekranı Ayarlar kartının yazdığı değerler (ör. OGACA_ZED_DURMA_M)
    let ayarlar = shell_quote(&project_root.join("navigation/ogaca_ayarlar.env").to_string_lossy());
    format!(
        "set -e\ncd {directory}\nexport OGACA_ROOT={root}\nexport PATH={venv}:$PATH\nif [ -f {ayarlar} ]; then source {ayarlar}; fi\nsource /opt/ros/jazzy/setup.bash\nsource {install_setup}\nexport ROS_DOMAIN_ID=0\nunset ROS_LOCALHOST_ONLY\nexport ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST\nexec {service_command}\n"
    )
}

fn shell_quote(value: &str) -> String {
    format!("'{}'", value.replace('\'', "'\\''"))
}

fn clean_parent_environment(command: &mut Command) {
    for (key, _) in std::env::vars_os() {
        let key_text = key.to_string_lossy();
        if key_text.starts_with("SNAP")
            || matches!(
                key_text.as_ref(),
                "LOCPATH"
                    | "GTK_PATH"
                    | "GTK_EXE_PREFIX"
                    | "GTK_IM_MODULE_FILE"
                    | "GDK_PIXBUF_MODULEDIR"
                    | "GDK_PIXBUF_MODULE_FILE"
                    | "GIO_MODULE_DIR"
                    | "GSETTINGS_SCHEMA_DIR"
                    | "LD_PRELOAD"
                    | "VSCODE_NLS_CONFIG"
                    | "PYTHONHOME"
            )
        {
            command.env_remove(key);
        }
    }

    if let Some(path) = std::env::var_os("PATH") {
        let clean_paths = std::env::split_paths(&path)
            .filter(|entry| {
                let entry = entry.to_string_lossy();
                !entry.contains("/snap/code")
                    && !entry.contains("/snap/core")
                    && !entry.contains("/snap/gnome")
            })
            .collect::<Vec<_>>();
        if let Ok(path) = std::env::join_paths(clean_paths) {
            command.env("PATH", path);
        }
    }
}

fn send_group_signal(process_id: u32, signal: i32) -> Result<(), String> {
    // Her servis ayri_surec_grubu ile kendi grubunun lideri yapıldı.
    platform::grup_sinyali(process_id, signal)
}

fn timestamp_seconds() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|duration| duration.as_secs())
        .unwrap_or_default()
}

fn io_message(error: io::Error) -> String {
    error.to_string()
}
