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

fn package_share(package: &str) -> Result<PathBuf, String> {
    for prefix in ros_prefixes() {
        let candidate = prefix.join("share").join(package);
        if candidate.is_dir() {
            return Ok(candidate);
        }
    }
    Err(format!("{package} ROS paketinin share dizini bulunamadı"))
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

fn start_rviz(executable: PathBuf, config: PathBuf) -> Result<Child, String> {
    Command::new(executable)
        .arg("-d")
        .arg(config)
        .args(["--ros-args", "-r", "__ns:=/rviz2"])
        .spawn()
        .map_err(|error| format!("RViz başlatılamadı: {error}"))
}

fn stop(child: &mut Child) {
    if child.try_wait().ok().flatten().is_none() {
        let _ = child.kill();
    }
    let _ = child.wait();
}

fn run() -> Result<(), String> {
    let package_share = package_share("rslidar_sdk")?;
    let config = package_share.join("rviz").join("rviz2.rviz");
    if !config.is_file() {
        return Err(format!("RViz ayar dosyası bulunamadı: {}", config.display()));
    }

    let lidar_executable = ros_executable("rslidar_sdk", "rslidar_sdk_node")?;
    let rviz_executable = ros_executable("rviz2", "rviz2")?;
    let mut lidar = start_lidar(lidar_executable)?;
    println!("LiDAR düğümü başlatıldı.");
    let mut rviz = match start_rviz(rviz_executable, config) {
        Ok(child) => child,
        Err(error) => {
            stop(&mut lidar);
            return Err(error);
        }
    };
    println!("RViz başlatıldı; kapatmak için bu servisi durdurun.");

    loop {
        if let Some(status) = lidar.try_wait().map_err(|error| error.to_string())? {
            stop(&mut rviz);
            return Err(format!("LiDAR düğümü beklenmedik biçimde kapandı: {status}"));
        }
        if let Some(status) = rviz.try_wait().map_err(|error| error.to_string())? {
            stop(&mut lidar);
            return Err(format!("RViz beklenmedik biçimde kapandı: {status}"));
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
