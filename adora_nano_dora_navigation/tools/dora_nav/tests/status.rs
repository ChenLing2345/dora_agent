use dora_nav::{format_status, read_status};
use serde_json::json;
use std::fs;
use std::process::Command;
use tempfile::tempdir;

fn valid_snapshot(received_unix_ms: i64) -> serde_json::Value {
    json!({
        "schema_version": 1,
        "received_unix_ms": received_unix_ms,
        "navigation": {
            "state": "REACHED",
            "reason": "position_and_yaw_reached",
            "goal": {"x": 2.078202, "y": 0.141825, "theta": -1.580373},
            "pose": {"x": 2.0789, "y": 0.1434, "theta": -1.5486},
            "goal_distance": 0.0017,
            "goal_yaw_error": 0.0318,
            "localization_lost_count": 0,
            "localization_score": 0.996,
            "local_mode": "GOAL_REACHED",
            "local_reason": "position_and_yaw_reached"
        }
    })
}

#[test]
fn fresh_snapshot_preserves_navigation_status() {
    let directory = tempdir().unwrap();
    let path = directory.path().join("status.json");
    fs::write(&path, valid_snapshot(1000).to_string()).unwrap();

    let snapshot = read_status(&path, 1500, 2000).unwrap();

    assert_eq!(snapshot.schema_version, 1);
    assert_eq!(snapshot.received_unix_ms, 1000);
    assert_eq!(snapshot.navigation.state, "REACHED");
    assert_eq!(snapshot.navigation.reason, "position_and_yaw_reached");
    assert_eq!(snapshot.navigation.goal.x, 2.078202);
    assert_eq!(snapshot.navigation.pose.y, 0.1434);
    assert_eq!(snapshot.navigation.goal_distance, 0.0017);
    assert_eq!(snapshot.navigation.goal_yaw_error, 0.0318);
    assert_eq!(snapshot.navigation.localization_lost_count, 0);
    assert_eq!(snapshot.navigation.localization_score, 0.996);
    assert_eq!(snapshot.navigation.local_mode, "GOAL_REACHED");
    assert_eq!(snapshot.navigation.local_reason, "position_and_yaw_reached");
    assert_eq!(snapshot.navigation.goal_id, None);
    assert_eq!(snapshot.navigation.cancel_id, None);
}

#[test]
fn cancelled_snapshot_preserves_goal_and_cancel_ids() {
    let directory = tempdir().unwrap();
    let path = directory.path().join("status.json");
    let mut value = valid_snapshot(1000);
    value["navigation"]["state"] = json!("CANCELLED");
    value["navigation"]["reason"] = json!("user_cancelled");
    value["navigation"]["goal_id"] = json!("point1-100");
    value["navigation"]["cancel_id"] = json!("cancel-200");
    fs::write(&path, value.to_string()).unwrap();

    let snapshot = read_status(&path, 1500, 2000).unwrap();

    assert_eq!(snapshot.navigation.goal_id.as_deref(), Some("point1-100"));
    assert_eq!(snapshot.navigation.cancel_id.as_deref(), Some("cancel-200"));
    let line = format_status(&snapshot, 500);
    assert!(line.contains("goal_id=point1-100"), "{line}");
    assert!(line.contains("cancel_id=cancel-200"), "{line}");
}

#[test]
fn unavailable_invalid_and_unsupported_snapshots_fail_closed() {
    let directory = tempdir().unwrap();
    let path = directory.path().join("status.json");

    let unavailable = read_status(&path, 1000, 2000).unwrap_err().to_string();
    assert!(unavailable.starts_with("UNAVAILABLE:"), "{unavailable}");

    fs::write(&path, "{not-json").unwrap();
    let malformed = read_status(&path, 1000, 2000).unwrap_err().to_string();
    assert!(malformed.starts_with("INVALID:"), "{malformed}");

    let mut unsupported = valid_snapshot(1000);
    unsupported["schema_version"] = json!(2);
    fs::write(&path, unsupported.to_string()).unwrap();
    let schema = read_status(&path, 1000, 2000).unwrap_err().to_string();
    assert!(schema.starts_with("INVALID:"), "{schema}");

    let mut missing = valid_snapshot(1000);
    missing["navigation"].as_object_mut().unwrap().remove("reason");
    fs::write(&path, missing.to_string()).unwrap();
    let missing_field = read_status(&path, 1000, 2000).unwrap_err().to_string();
    assert!(missing_field.starts_with("INVALID:"), "{missing_field}");
}

#[test]
fn future_stale_and_invalid_age_limits_fail_closed() {
    let directory = tempdir().unwrap();
    let path = directory.path().join("status.json");

    fs::write(&path, valid_snapshot(1001).to_string()).unwrap();
    let future = read_status(&path, 1000, 2000).unwrap_err().to_string();
    assert!(future.starts_with("STALE:"), "{future}");

    fs::write(&path, valid_snapshot(1000).to_string()).unwrap();
    let stale = read_status(&path, 3001, 2000).unwrap_err().to_string();
    assert!(stale.starts_with("STALE:"), "{stale}");
    assert!(read_status(&path, 3000, 2000).is_ok());

    let invalid_limit = read_status(&path, 1000, -1).unwrap_err().to_string();
    assert!(invalid_limit.starts_with("INVALID:"), "{invalid_limit}");
}

#[test]
fn human_format_contains_operational_fields() {
    let directory = tempdir().unwrap();
    let path = directory.path().join("status.json");
    fs::write(&path, valid_snapshot(1000).to_string()).unwrap();
    let snapshot = read_status(&path, 1500, 2000).unwrap();

    let line = format_status(&snapshot, 500);
    for expected in [
        "state=REACHED",
        "reason=position_and_yaw_reached",
        "goal=(2.078202,0.141825,-1.580373)",
        "pose=(2.078900,0.143400,-1.548600)",
        "distance_m=0.001700",
        "yaw_error_rad=0.031800",
        "localization_score=0.996000",
        "lost_count=0",
        "local_mode=GOAL_REACHED",
        "age_ms=500",
    ] {
        assert!(line.contains(expected), "missing {expected} in {line}");
    }
}

fn run_status(path: &std::path::Path, args: &[&str], max_age_ms: &str) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_dora-nav"))
        .args(args)
        .env("DORA_NAV_STATUS_FILE", path)
        .env("DORA_NAV_STATUS_MAX_AGE_MS", max_age_ms)
        .env("DORA_NAV_GOAL_FIFO", path.with_extension("must-not-open"))
        .output()
        .unwrap()
}

#[test]
fn status_cli_is_read_only_and_supports_human_and_json_output() {
    let directory = tempdir().unwrap();
    let path = directory.path().join("status.json");
    let goal_endpoint = path.with_extension("must-not-open");
    fs::write(&path, valid_snapshot(1).to_string()).unwrap();

    let human = run_status(&path, &["status"], "9223372036854775807");
    assert!(human.status.success(), "{}", String::from_utf8_lossy(&human.stderr));
    assert!(String::from_utf8_lossy(&human.stdout).contains("state=REACHED"));
    assert!(!goal_endpoint.exists());

    let machine = run_status(&path, &["status", "--json"], "9223372036854775807");
    assert!(machine.status.success(), "{}", String::from_utf8_lossy(&machine.stderr));
    let output: serde_json::Value = serde_json::from_slice(&machine.stdout).unwrap();
    assert_eq!(output, valid_snapshot(1));
    assert!(!goal_endpoint.exists());
}

#[test]
fn status_cli_reports_unavailable_stale_and_invalid_snapshots() {
    let directory = tempdir().unwrap();
    let path = directory.path().join("status.json");

    let unavailable = run_status(&path, &["status"], "2000");
    assert!(!unavailable.status.success());
    assert!(String::from_utf8_lossy(&unavailable.stderr).contains("UNAVAILABLE:"));

    fs::write(&path, valid_snapshot(1).to_string()).unwrap();
    let stale = run_status(&path, &["status"], "0");
    assert!(!stale.status.success());
    assert!(String::from_utf8_lossy(&stale.stderr).contains("STALE:"));

    fs::write(&path, "not-json").unwrap();
    let invalid = run_status(&path, &["status", "--json"], "2000");
    assert!(!invalid.status.success());
    assert!(String::from_utf8_lossy(&invalid.stderr).contains("INVALID:"));
}

#[test]
fn incompatible_status_and_waypoint_flags_are_rejected() {
    let directory = tempdir().unwrap();
    let path = directory.path().join("status.json");
    fs::write(&path, valid_snapshot(1).to_string()).unwrap();

    assert!(!run_status(&path, &["status", "--dry-run"], "2000").status.success());
    assert!(!run_status(&path, &["point1", "--json"], "2000").status.success());
}
