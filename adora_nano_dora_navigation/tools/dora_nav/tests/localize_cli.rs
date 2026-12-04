use serde_json::Value;
use std::fs;
use std::io::{BufRead, BufReader};
use std::process::{Command, Output};
use std::thread;
use tempfile::TempDir;

fn fixture() -> TempDir {
    let dir = tempfile::tempdir().unwrap();
    let app = dir.path().join("apps/adora_nano_navigation");
    fs::create_dir_all(&app).unwrap();
    fs::write(
        app.join("waypoints.yaml"),
        "waypoints:\n  start:\n    name: start\n    x: -0.08\n    y: -0.01\n    yaw: -0.005\n",
    ).unwrap();
    dir
}

fn run(dir: &TempDir, fifo: &std::path::Path, args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_dora-localize"))
        .args(args)
        .env("DORA_NAV_ROOT", dir.path())
        .env("DORA_INITIAL_POSE_FIFO", fifo)
        .output().unwrap()
}

#[test]
fn sends_saved_waypoint_as_initial_pose() {
    let dir = fixture();
    let fifo = dir.path().join("initial.fifo");
    assert!(Command::new("mkfifo").arg(&fifo).status().unwrap().success());
    let read_path = fifo.clone();
    let reader = thread::spawn(move || {
        let stream = fs::File::open(read_path).unwrap();
        let mut line = String::new();
        BufReader::new(stream).read_line(&mut line).unwrap();
        line
    });
    let output = run(&dir, &fifo, &["start", "--no-wait"]);
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    let received: Value = serde_json::from_str(reader.join().unwrap().trim()).unwrap();
    assert_eq!(received["x"], -0.08);
    assert_eq!(received["y"], -0.01);
    assert_eq!(received["yaw"], -0.005);
    assert!(String::from_utf8_lossy(&output.stdout).contains("initial pose sent: start"));
}

#[test]
fn rejects_unknown_waypoint_and_missing_flow_endpoint() {
    let dir = fixture();
    let missing = dir.path().join("missing");
    let unknown = run(&dir, &missing, &["unknown", "--no-wait"]);
    assert!(!unknown.status.success());
    assert!(String::from_utf8_lossy(&unknown.stderr).contains("unknown waypoint"));
    let no_flow = run(&dir, &missing, &["start", "--no-wait"]);
    assert!(!no_flow.status.success());
    assert!(String::from_utf8_lossy(&no_flow.stderr).contains("initial pose endpoint is unavailable"));
}
