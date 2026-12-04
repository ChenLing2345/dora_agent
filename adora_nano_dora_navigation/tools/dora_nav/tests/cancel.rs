use dora_nav::{build_cancel, cancel_json, write_cancel};
use serde_json::Value;
use std::fs;
use std::io::{BufRead, BufReader};
use std::os::unix::fs::FileTypeExt;
use std::process::Command;
use std::sync::mpsc;
use std::thread;
use std::time::Duration;
use tempfile::tempdir;

#[test]
fn builds_unique_cancel_requests_with_exact_contract() {
    let first = build_cancel(100, 10);
    let second = build_cancel(101, 10);
    assert_ne!(first.id, second.id);
    let value: Value = serde_json::from_str(&cancel_json(&first).unwrap()).unwrap();
    assert_eq!(value["type"], "cancel");
    assert_eq!(value["id"], "cancel-100");
    assert_eq!(value["requested_unix_ms"], 10);
    assert_eq!(value.as_object().unwrap().len(), 3);
}

#[test]
fn writes_one_cancel_line_only_to_cancel_fifo() {
    let directory = tempdir().unwrap();
    let fifo = directory.path().join("cancel.fifo");
    assert!(Command::new("mkfifo").arg(&fifo).status().unwrap().success());
    assert!(fs::metadata(&fifo).unwrap().file_type().is_fifo());
    let read_path = fifo.clone();
    let (ready_tx, ready_rx) = mpsc::channel();
    let reader = thread::spawn(move || {
        let stream = fs::OpenOptions::new().read(true).write(true).open(read_path).unwrap();
        ready_tx.send(()).unwrap();
        let mut line = String::new();
        BufReader::new(stream).read_line(&mut line).unwrap();
        line
    });
    ready_rx.recv().unwrap();
    write_cancel(&fifo, &build_cancel(100, 10)).unwrap();
    let value: Value = serde_json::from_str(reader.join().unwrap().trim()).unwrap();
    assert_eq!(value["id"], "cancel-100");
}

#[test]
fn cancel_fifo_failures_are_nonblocking_and_fail_closed() {
    let directory = tempdir().unwrap();
    let command = build_cancel(100, 10);
    assert!(write_cancel(&directory.path().join("missing"), &command).is_err());
    let regular = directory.path().join("regular");
    fs::write(&regular, "").unwrap();
    assert!(write_cancel(&regular, &command).is_err());

    let orphan = directory.path().join("orphan.fifo");
    assert!(Command::new("mkfifo").arg(&orphan).status().unwrap().success());
    let path = orphan.clone();
    let child = thread::spawn(move || write_cancel(&path, &build_cancel(101, 11)));
    thread::sleep(Duration::from_millis(100));
    assert!(child.join().unwrap().is_err());
}

#[test]
fn cancel_cli_never_touches_goal_fifo() {
    let directory = tempdir().unwrap();
    let cancel_fifo = directory.path().join("cancel.fifo");
    let goal_fifo = directory.path().join("goal-must-not-exist");
    assert!(Command::new("mkfifo").arg(&cancel_fifo).status().unwrap().success());
    let read_path = cancel_fifo.clone();
    let (ready_tx, ready_rx) = mpsc::channel();
    let reader = thread::spawn(move || {
        let stream = fs::OpenOptions::new().read(true).write(true).open(read_path).unwrap();
        ready_tx.send(()).unwrap();
        let mut line = String::new();
        BufReader::new(stream).read_line(&mut line).unwrap();
        line
    });
    ready_rx.recv().unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_dora-nav"))
        .arg("cancel")
        .env("DORA_NAV_CANCEL_FIFO", &cancel_fifo)
        .env("DORA_NAV_GOAL_FIFO", &goal_fifo)
        .output()
        .unwrap();
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    assert!(String::from_utf8_lossy(&output.stdout).contains("cancel requested id=cancel-"));
    assert!(!goal_fifo.exists());
    let value: Value = serde_json::from_str(reader.join().unwrap().trim()).unwrap();
    assert_eq!(value["type"], "cancel");
}

#[test]
fn cancel_rejects_status_and_waypoint_only_flags() {
    for flag in ["--json", "--dry-run"] {
        let output = Command::new(env!("CARGO_BIN_EXE_dora-nav"))
            .args(["cancel", flag])
            .output()
            .unwrap();
        assert!(!output.status.success());
    }
}
