use dora_nav::{build_goal, load_waypoint, write_goal};
use serde_json::Value;
use std::fs::{self, OpenOptions};
use std::io::{BufRead, BufReader};
use std::os::unix::fs::FileTypeExt;
use std::process::Command;
use std::sync::mpsc;
use std::thread;
use std::time::Duration;
use tempfile::tempdir;

fn waypoint_yaml() -> &'static str {
    "waypoints:\n  point1:\n    name: Point 1\n    x: 2.078202\n    y: 0.141825\n    yaw: -1.580373\n"
}

#[test]
fn loads_valid_waypoint_and_rejects_invalid_data() {
    let dir = tempdir().unwrap();
    let yaml = dir.path().join("waypoints.yaml");
    fs::write(&yaml, waypoint_yaml()).unwrap();

    let waypoint = load_waypoint(&yaml, "point1").unwrap();
    assert_eq!(waypoint.x, 2.078202);
    assert!(load_waypoint(&yaml, "missing").is_err());
    assert!(load_waypoint(&yaml, "bad name!").is_err());

    fs::write(
        &yaml,
        "waypoints:\n  point1:\n    x: .nan\n    y: 0.0\n    yaw: 0.0\n",
    )
    .unwrap();
    assert!(load_waypoint(&yaml, "point1").is_err());
}

#[test]
fn builds_unique_requests_for_the_same_waypoint() {
    let dir = tempdir().unwrap();
    let yaml = dir.path().join("waypoints.yaml");
    fs::write(&yaml, waypoint_yaml()).unwrap();
    let waypoint = load_waypoint(&yaml, "point1").unwrap();

    let first = build_goal("point1", waypoint.clone(), 100);
    let second = build_goal("point1", waypoint, 101);
    assert_ne!(first.id, second.id);
    assert_eq!(first.waypoint, "point1");
}

#[test]
fn writes_one_json_line_to_an_existing_fifo() {
    let dir = tempdir().unwrap();
    let fifo = dir.path().join("goal.fifo");
    assert!(Command::new("mkfifo")
        .arg(&fifo)
        .status()
        .unwrap()
        .success());
    assert!(fs::metadata(&fifo).unwrap().file_type().is_fifo());

    let read_path = fifo.clone();
    let (ready_tx, ready_rx) = mpsc::sync_channel(0);
    let reader = thread::spawn(move || {
        let stream = OpenOptions::new()
            .read(true)
            .write(true)
            .open(read_path)
            .unwrap();
        ready_tx.send(()).unwrap();
        let mut line = String::new();
        BufReader::new(stream).read_line(&mut line).unwrap();
        line
    });
    ready_rx.recv().unwrap();

    let dir2 = tempdir().unwrap();
    let yaml = dir2.path().join("waypoints.yaml");
    fs::write(&yaml, waypoint_yaml()).unwrap();
    let goal = build_goal("point1", load_waypoint(&yaml, "point1").unwrap(), 100);
    write_goal(&fifo, &goal).unwrap();

    let received: Value = serde_json::from_str(reader.join().unwrap().trim()).unwrap();
    assert_eq!(received["id"], "point1-100");
    assert_eq!(received["waypoint"], "point1");
    assert_eq!(received["x"], 2.078202);
    assert_eq!(received["y"], 0.141825);
    assert_eq!(received["yaw"], -1.580373);
}

#[test]
fn refuses_a_missing_or_regular_file_endpoint() {
    let dir = tempdir().unwrap();
    let yaml = dir.path().join("waypoints.yaml");
    fs::write(&yaml, waypoint_yaml()).unwrap();
    let goal = build_goal("point1", load_waypoint(&yaml, "point1").unwrap(), 100);

    assert!(write_goal(&dir.path().join("missing"), &goal).is_err());
    let regular = dir.path().join("regular");
    fs::write(&regular, "").unwrap();
    assert!(write_goal(&regular, &goal).is_err());
}

#[test]
fn refuses_a_fifo_without_a_reader_without_blocking() {
    let dir = tempdir().unwrap();
    let fifo = dir.path().join("orphaned.fifo");
    assert!(Command::new("mkfifo")
        .arg(&fifo)
        .status()
        .unwrap()
        .success());
    let app = dir.path().join("apps/adora_nano_navigation");
    fs::create_dir_all(&app).unwrap();
    fs::write(app.join("waypoints.yaml"), waypoint_yaml()).unwrap();

    let mut child = Command::new(env!("CARGO_BIN_EXE_dora-nav"))
        .arg("point1")
        .env("DORA_NAV_ROOT", dir.path())
        .env("DORA_NAV_GOAL_FIFO", &fifo)
        .spawn()
        .unwrap();
    let deadline = std::time::Instant::now() + Duration::from_millis(500);
    let status = loop {
        if let Some(status) = child.try_wait().unwrap() {
            break Some(status);
        }
        if std::time::Instant::now() >= deadline {
            child.kill().unwrap();
            child.wait().unwrap();
            break None;
        }
        thread::sleep(Duration::from_millis(10));
    };

    assert!(status.is_some(), "dora-nav blocked on an orphaned FIFO");
    assert!(!status.unwrap().success());
}
