use std::path::PathBuf;
use std::process::{Child, Command, ExitCode};
use std::thread;
use std::time::Duration;

fn ros_prefixes() -> Vec<PathBuf> {
    let mut prefixes = Vec::new();
    if let Some(root) = std::env::var_os("OGACA_ROOT") {
        prefixes.push(PathBuf::from(&root).join("install").join("rslidar_sdk"));
        prefixes.push(PathBuf::from(root).join("install"));
    }
    if let Some(paths) = std::env::var_os("AMENT_PREFIX_PATH") {
        prefixes.extend(std::env::split_paths(&paths));
    }
    prefixes
}

fn ros_executable(package: &str, executable: &str) -> Result<PathBuf, String> {
    for prefix in ros_prefixes() {
        let candidate = prefix.join("lib").join(package).join(executable);
        if candidate.is_file() {
            return Ok(candidate);
        }
    }
    Err(format!("{package}/{executable} ROS uygulaması bulunamadı"))
}

fn start_lidar(executable: PathBuf) -> Result<Child, String> {
    Command::new(executable)
        .args([
            "--ros-args",
            "-r",
            "__ns:=/rslidar_sdk",
        ])
        .spawn()
        .map_err(|error| format!("RoboSense LiDAR düğümü başlatılamadı: {error}"))
}

fn run() -> Result<(), String> {
    let lidar_executable = ros_executable("rslidar_sdk", "rslidar_sdk_node")?;
    let mut lidar = start_lidar(lidar_executable)?;
    println!("LiDAR düğümü başlatıldı.");
    println!("LiDAR servisi çalışıyor; kapatmak için bu servisi durdurun.");

    loop {
        if let Some(status) = lidar.try_wait().map_err(|error| error.to_string())? {
            return Err(format!("LiDAR düğümü beklenmedik biçimde kapandı: {status}"));
        }
        thread::sleep(Duration::from_millis(200));
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("[ogaca_lidar_launcher] {error}");
            ExitCode::FAILURE
        }
    }
}
