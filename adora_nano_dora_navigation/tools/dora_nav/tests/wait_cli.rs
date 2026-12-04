use serde_json::{json, Value};
use std::fs;
use std::io::{BufRead, BufReader};
use std::process::Command;
use std::thread;
use std::time::{SystemTime, UNIX_EPOCH};

fn now_ms() -> i64 { SystemTime::now().duration_since(UNIX_EPOCH).unwrap().as_millis() as i64 }

#[test]
fn wait_json_returns_only_for_matching_reached() {
    let dir = tempfile::tempdir().unwrap();
    let app = dir.path().join("apps/adora_nano_navigation");
    fs::create_dir_all(&app).unwrap();
    fs::write(app.join("waypoints.yaml"), "waypoints:\n  point1: {x: 1.0, y: 2.0, yaw: 0.0}\n").unwrap();
    let goal_fifo = dir.path().join("goal.fifo");
    assert!(Command::new("mkfifo").arg(&goal_fifo).status().unwrap().success());
    let status = dir.path().join("status.json");
    let reader_fifo = goal_fifo.clone();
    let writer_status = status.clone();
    let writer = thread::spawn(move || {
        let mut line = String::new();
        BufReader::new(fs::File::open(reader_fifo).unwrap()).read_line(&mut line).unwrap();
        let goal: Value = serde_json::from_str(line.trim()).unwrap();
        let id = goal["id"].as_str().unwrap();
        let value = json!({"schema_version":1,"received_unix_ms":now_ms(),"navigation":{
          "state":"REACHED","reason":"position_and_yaw_reached","goal_id":id,
          "goal":{"x":1.0,"y":2.0,"theta":0.0},"pose":{"x":1.0,"y":2.0,"theta":0.0},
          "goal_distance":0.0,"goal_yaw_error":0.0,"localization_lost_count":0,
          "localization_score":1.0,"local_mode":"GOAL_REACHED","local_reason":"position_and_yaw_reached"}});
        fs::write(writer_status, value.to_string()).unwrap();
    });
    let output = Command::new(env!("CARGO_BIN_EXE_dora-nav"))
        .args(["point1", "--wait", "--json", "--timeout-secs", "2"])
        .env("DORA_NAV_ROOT", dir.path()).env("DORA_NAV_GOAL_FIFO", &goal_fifo)
        .env("DORA_NAV_STATUS_FILE", &status).output().unwrap();
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    writer.join().unwrap();
    let result: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(result["ok"], true);
    assert_eq!(result["state"], "REACHED");
    assert!(result["goal_id"].as_str().unwrap().starts_with("point1-"));
}

#[test]
fn invalid_wait_flag_combinations_are_rejected() {
    for args in [
        vec!["status", "--wait"], vec!["cancel", "--wait"],
        vec!["point1", "--timeout-secs", "2"], vec!["point1", "--wait", "--timeout-secs", "0"],
    ] {
        assert!(!Command::new(env!("CARGO_BIN_EXE_dora-nav")).args(args).output().unwrap().status.success());
    }
}
