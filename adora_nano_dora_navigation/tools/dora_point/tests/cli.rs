use std::fs;
use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

use tempfile::tempdir;

fn fixture() -> tempfile::TempDir {
    let dir = tempdir().unwrap();
    let app = dir.path().join("apps/adora_nano_navigation");
    fs::create_dir_all(app.join("out")).unwrap();
    fs::write(app.join("waypoints.yaml"), "waypoints: {}\n").unwrap();
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_secs_f64();
    fs::write(
        app.join("out/localization_quality.jsonl"),
        format!(
            "{{\"type\":\"pose\",\"stamp\":{now},\"pose\":{{\"x\":4.5,\"y\":-1.25,\"yaw\":0.75}},\"match_response\":0.99,\"lost_count\":0}}\n"
        ),
    )
    .unwrap();
    dir
}

fn command(dir: &tempfile::TempDir) -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_dora-point"));
    command.current_dir(dir.path());
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_secs_f64();
    command.env(
        "DORA_POINT_LIVE_POSE_JSON",
        format!(
            "{{\"header\":{{\"stamp\":{now}}},\"pose\":{{\"x\":4.5,\"y\":-1.25,\"yaw\":0.75}},\"match_response\":0.99,\"predicted\":true}}"
        ),
    );
    command
}

#[test]
fn save_show_and_list_work_from_repository_root() {
    let dir = fixture();
    let save = command(&dir).args(["save", "point1"]).output().unwrap();
    assert!(
        save.status.success(),
        "{}",
        String::from_utf8_lossy(&save.stderr)
    );
    assert!(String::from_utf8_lossy(&save.stdout).contains("saved point1"));

    let show = command(&dir).args(["show", "point1"]).output().unwrap();
    assert!(show.status.success());
    let show_output = String::from_utf8_lossy(&show.stdout);
    assert!(show_output.contains("x=4.500000"));
    assert!(show_output.contains("yaw=0.750000"));

    let list = command(&dir).arg("list").output().unwrap();
    assert!(list.status.success());
    assert!(String::from_utf8_lossy(&list.stdout).contains("point1"));
}

#[test]
fn duplicate_requires_force() {
    let dir = fixture();
    assert!(command(&dir)
        .args(["save", "point1"])
        .status()
        .unwrap()
        .success());

    let duplicate = command(&dir).args(["save", "point1"]).output().unwrap();
    assert!(!duplicate.status.success());
    assert!(String::from_utf8_lossy(&duplicate.stderr).contains("--force"));

    assert!(command(&dir)
        .args(["save", "point1", "--force"])
        .status()
        .unwrap()
        .success());
}

#[test]
fn help_documents_all_commands() {
    let dir = fixture();
    let output = command(&dir).arg("--help").output().unwrap();
    assert!(output.status.success());
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(stdout.contains("save"));
    assert!(stdout.contains("show"));
    assert!(stdout.contains("list"));
}
