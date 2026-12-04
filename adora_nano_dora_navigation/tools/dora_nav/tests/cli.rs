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
        "waypoints:\n  point1:\n    name: Point 1\n    x: 2.078202\n    y: 0.141825\n    yaw: -1.580373\n",
    )
    .unwrap();
    dir
}

fn run(dir: &TempDir, fifo: &std::path::Path, args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_dora-nav"))
        .args(args)
        .env("DORA_NAV_ROOT", dir.path())
        .env("DORA_NAV_GOAL_FIFO", fifo)
        .output()
        .unwrap()
}

#[test]
fn sends_a_named_waypoint_to_the_running_flow() {
    let dir = fixture();
    let fifo = dir.path().join("goal.fifo");
    assert!(Command::new("mkfifo")
        .arg(&fifo)
        .status()
        .unwrap()
        .success());
    let read_path = fifo.clone();
    let reader = thread::spawn(move || {
        let stream = fs::File::open(read_path).unwrap();
        let mut line = String::new();
        BufReader::new(stream).read_line(&mut line).unwrap();
        line
    });

    let output = run(&dir, &fifo, &["point1"]);
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let received: Value = serde_json::from_str(reader.join().unwrap().trim()).unwrap();
    assert_eq!(received["waypoint"], "point1");
    assert_eq!(received["x"], 2.078202);
    assert!(String::from_utf8_lossy(&output.stdout).contains("queued point1"));
}

#[test]
fn dry_run_prints_json_without_writing_an_endpoint() {
    let dir = fixture();
    let missing = dir.path().join("must-not-be-created");
    let output = run(&dir, &missing, &["point1", "--dry-run"]);
    assert!(output.status.success());
    assert!(!missing.exists());
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(stdout.contains("\"waypoint\":\"point1\""));
}

#[test]
fn rejects_unknown_waypoint_and_missing_flow_endpoint() {
    let dir = fixture();
    let missing = dir.path().join("missing");
    let unknown = run(&dir, &missing, &["unknown"]);
    assert!(!unknown.status.success());
    assert!(String::from_utf8_lossy(&unknown.stderr).contains("unknown waypoint"));

    let no_flow = run(&dir, &missing, &["point1"]);
    assert!(!no_flow.status.success());
    assert!(String::from_utf8_lossy(&no_flow.stderr).contains("endpoint is unavailable"));
}

#[test]
fn help_documents_waypoint_and_dry_run() {
    let output = Command::new(env!("CARGO_BIN_EXE_dora-nav"))
        .arg("--help")
        .output()
        .unwrap();
    assert!(output.status.success());
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(stdout.contains("<WAYPOINT>"));
    assert!(stdout.contains("Waypoint name, or `status`"));
    assert!(stdout.contains("`cancel`"));
    assert!(stdout.contains("--dry-run"));
}
