use clap::Parser;
use dora_nav::load_waypoint;
use serde::Deserialize;
use serde_json::json;
use std::env;
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::os::unix::fs::{FileTypeExt, OpenOptionsExt};
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

#[derive(Debug, Parser)]
#[command(name = "dora-localize", about = "Initialize Dora saved-map localization from a named waypoint")]
struct Cli {
    /// Saved waypoint representing the robot's approximate current pose.
    waypoint: String,
    /// Send the initial pose without waiting for localization convergence.
    #[arg(long)]
    no_wait: bool,
    /// Maximum convergence wait in seconds.
    #[arg(long, default_value_t = 30)]
    timeout_secs: u64,
}

#[derive(Debug, Deserialize)]
struct StatusEnvelope {
    received_unix_ms: i64,
    navigation: Navigation,
}

#[derive(Debug, Deserialize)]
struct Navigation {
    have_pose: bool,
    state: String,
    reason: String,
    pose: Pose,
    localization_lost_count: i64,
}

#[derive(Debug, Deserialize)]
struct Pose { x: f64, y: f64, theta: f64 }

fn is_repo_root(path: &Path) -> bool {
    path.join("apps/adora_nano_navigation/waypoints.yaml").is_file()
}

fn discover_root() -> Result<PathBuf, String> {
    if let Some(root) = env::var_os("DORA_NAV_ROOT") {
        let root = PathBuf::from(root);
        return is_repo_root(&root).then_some(root)
            .ok_or_else(|| "DORA_NAV_ROOT does not contain the waypoint file".to_owned());
    }
    let mut starts = vec![env::current_dir().map_err(|e| e.to_string())?];
    if let Ok(exe) = env::current_exe() {
        if let Some(parent) = exe.parent() { starts.push(parent.to_owned()); }
    }
    for start in starts {
        for candidate in start.ancestors() {
            if is_repo_root(candidate) { return Ok(candidate.to_owned()); }
        }
    }
    for fixed in [
        "/home/HwHiAiUser/adora_nano_dora_navigation",
        "/home/HwHiAiUser/ADORA-NANO-Navigation",
    ] {
        let path = PathBuf::from(fixed);
        if is_repo_root(&path) { return Ok(path); }
    }
    Err("cannot locate the navigation repository".to_owned())
}

fn now_ms() -> Result<i64, String> {
    SystemTime::now().duration_since(UNIX_EPOCH)
        .map_err(|e| e.to_string())?.as_millis().try_into()
        .map_err(|_| "system time does not fit in milliseconds".to_owned())
}

fn write_initial_pose(path: &Path, payload: &str) -> Result<(), String> {
    let metadata = fs::metadata(path).map_err(|e| format!(
        "initial pose endpoint is unavailable at {}: {e}", path.display()))?;
    if !metadata.file_type().is_fifo() {
        return Err(format!("initial pose endpoint is not a FIFO: {}", path.display()));
    }
    let mut fifo = OpenOptions::new().write(true).custom_flags(libc::O_NONBLOCK)
        .open(path).map_err(|e| format!("cannot open initial pose endpoint: {e}"))?;
    fifo.write_all(payload.as_bytes()).and_then(|_| fifo.write_all(b"\n"))
        .and_then(|_| fifo.flush())
        .map_err(|e| format!("cannot send initial pose: {e}"))
}

fn run() -> Result<(), String> {
    let cli = Cli::parse();
    if !(1..=300).contains(&cli.timeout_secs) {
        return Err("--timeout-secs must be between 1 and 300".to_owned());
    }
    let root = discover_root()?;
    let waypoint = load_waypoint(
        &root.join("apps/adora_nano_navigation/waypoints.yaml"), &cli.waypoint)
        .map_err(|e| e.to_string())?;
    let payload = json!({"x": waypoint.x, "y": waypoint.y, "yaw": waypoint.yaw}).to_string();
    let fifo = env::var_os("DORA_INITIAL_POSE_FIFO").map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/tmp/dora_initial_pose_fifo"));
    let sent_ms = now_ms()?;
    write_initial_pose(&fifo, &payload)?;
    if cli.no_wait {
        println!("initial pose sent: {} x={:.6} y={:.6} yaw={:.6}",
            cli.waypoint, waypoint.x, waypoint.y, waypoint.yaw);
        return Ok(());
    }
    let status_path = env::var_os("DORA_NAV_STATUS_FILE").map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/tmp/adora_navigation_status.json"));
    let deadline = Instant::now() + Duration::from_secs(cli.timeout_secs);
    while Instant::now() < deadline {
        if let Ok(text) = fs::read_to_string(&status_path) {
            if let Ok(status) = serde_json::from_str::<StatusEnvelope>(&text) {
                if status.received_unix_ms >= sent_ms && status.navigation.have_pose {
                    let p = status.navigation.pose;
                    println!("localized from {} pose=({:.6},{:.6},{:.6}) state={} lost_count={}",
                        cli.waypoint, p.x, p.y, p.theta, status.navigation.state,
                        status.navigation.localization_lost_count);
                    return Ok(());
                }
                if status.received_unix_ms >= sent_ms && status.navigation.reason == "localization_lost" {
                    return Err("localization reported localization_lost".to_owned());
                }
            }
        }
        thread::sleep(Duration::from_millis(100));
    }
    Err(format!("localization did not converge within {} seconds", cli.timeout_secs))
}

fn main() {
    if let Err(error) = run() {
        eprintln!("dora-localize: {error}");
        std::process::exit(1);
    }
}
