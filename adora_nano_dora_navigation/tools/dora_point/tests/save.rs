use std::fs;

use dora_point::{list_waypoints, save_waypoint, save_waypoint_with_live_pose, show_waypoint};
use tempfile::tempdir;

#[test]
fn saves_latest_valid_pose_to_empty_waypoint_file() {
    let dir = tempdir().unwrap();
    let log = dir.path().join("localization_quality.jsonl");
    let waypoints = dir.path().join("waypoints.yaml");
    fs::write(
        &log,
        concat!(
            "{\"type\":\"pose\",\"stamp\":90.0,\"pose\":{\"x\":1.0,\"y\":2.0,\"yaw\":0.5},\"match_response\":0.99,\"lost_count\":0}\n",
            "{\"type\":\"pose\",\"stamp\":99.0,\"pose\":{\"x\":3.25,\"y\":-0.75,\"yaw\":-1.5},\"match_response\":0.98,\"lost_count\":0}\n"
        ),
    )
    .unwrap();
    fs::write(&waypoints, "waypoints: {}\n").unwrap();

    let saved = save_waypoint(&log, &waypoints, "point1", false, 100.0).unwrap();

    assert_eq!(saved.name, "point1");
    assert_eq!(saved.x, 3.25);
    assert_eq!(saved.y, -0.75);
    assert_eq!(saved.yaw, -1.5);
    let yaml = fs::read_to_string(&waypoints).unwrap();
    assert!(yaml.contains("point1:"));
    assert!(yaml.contains("x: 3.25"));
    assert!(yaml.contains("y: -0.75"));
    assert!(yaml.contains("yaw: -1.5"));
}

fn write_pose(log: &std::path::Path, stamp: f64, match_response: f64, lost_count: u64) {
    fs::write(
        log,
        format!(
            "{{\"type\":\"pose\",\"stamp\":{stamp},\"pose\":{{\"x\":1.25,\"y\":2.5,\"yaw\":-0.25}},\"match_response\":{match_response},\"lost_count\":{lost_count}}}\n"
        ),
    )
    .unwrap();
}

#[test]
fn accepts_native_karto_match_response() {
    let dir = tempdir().unwrap();
    let log = dir.path().join("log.jsonl");
    let waypoints = dir.path().join("waypoints.yaml");
    write_pose(&log, 99.0, 0.33, 0);
    fs::write(&waypoints, "waypoints: {}\n").unwrap();

    let saved = save_waypoint(&log, &waypoints, "point1", false, 100.0).unwrap();

    assert_eq!(saved.match_response, 0.33);
}

#[test]
fn rejects_low_confidence_without_modifying_waypoints() {
    let dir = tempdir().unwrap();
    let log = dir.path().join("log.jsonl");
    let waypoints = dir.path().join("waypoints.yaml");
    write_pose(&log, 99.0, 0.019, 0);
    fs::write(&waypoints, "waypoints: {}\n").unwrap();
    let before = fs::read(&waypoints).unwrap();

    let error = save_waypoint(&log, &waypoints, "point1", false, 100.0).unwrap_err();

    assert!(error.to_string().contains("match_response"));
    assert_eq!(fs::read(&waypoints).unwrap(), before);
}

#[test]
fn rejects_lost_or_stale_pose() {
    let dir = tempdir().unwrap();
    let log = dir.path().join("log.jsonl");
    let waypoints = dir.path().join("waypoints.yaml");
    fs::write(&waypoints, "waypoints: {}\n").unwrap();
    write_pose(&log, 99.0, 0.99, 1);
    assert!(save_waypoint(&log, &waypoints, "point1", false, 100.0)
        .unwrap_err()
        .to_string()
        .contains("lost_count"));
    write_pose(&log, 69.0, 0.99, 0);
    assert!(save_waypoint(&log, &waypoints, "point1", false, 100.0)
        .unwrap_err()
        .to_string()
        .contains("stale"));
}

#[test]
fn rejects_invalid_name_and_missing_pose() {
    let dir = tempdir().unwrap();
    let log = dir.path().join("log.jsonl");
    let waypoints = dir.path().join("waypoints.yaml");
    write_pose(&log, 99.0, 0.99, 0);
    fs::write(&waypoints, "waypoints: {}\n").unwrap();
    assert!(save_waypoint(&log, &waypoints, "bad name", false, 100.0).is_err());
    fs::write(&log, "{\"type\":\"summary\"}\n").unwrap();
    assert!(save_waypoint(&log, &waypoints, "point1", false, 100.0).is_err());
}

#[test]
fn preserves_existing_waypoints_and_requires_force_for_duplicate() {
    let dir = tempdir().unwrap();
    let log = dir.path().join("log.jsonl");
    let waypoints = dir.path().join("waypoints.yaml");
    write_pose(&log, 99.0, 0.99, 0);
    fs::write(
        &waypoints,
        "waypoints:\n  point1:\n    name: point1\n    x: 9.0\n    y: 8.0\n    yaw: 7.0\n",
    )
    .unwrap();
    let before = fs::read(&waypoints).unwrap();

    assert!(save_waypoint(&log, &waypoints, "point1", false, 100.0).is_err());
    assert_eq!(fs::read(&waypoints).unwrap(), before);
    save_waypoint(&log, &waypoints, "point2", false, 100.0).unwrap();
    assert_eq!(show_waypoint(&waypoints, "point1").unwrap().x, 9.0);
    assert_eq!(list_waypoints(&waypoints).unwrap().len(), 2);
    save_waypoint(&log, &waypoints, "point1", true, 100.0).unwrap();
    assert_eq!(show_waypoint(&waypoints, "point1").unwrap().x, 1.25);
}

#[test]
fn saves_fresh_live_fused_pose_when_last_laser_pose_is_older() {
    let dir = tempdir().unwrap();
    let log = dir.path().join("log.jsonl");
    let waypoints = dir.path().join("waypoints.yaml");
    fs::write(
        &log,
        "{\"type\":\"pose\",\"stamp\":750.0,\"pose\":{\"x\":2.0214,\"y\":0.3716,\"yaw\":-1.2537},\"match_response\":0.9965,\"lost_count\":0}\n",
    )
    .unwrap();
    fs::write(&waypoints, "waypoints: {}\n").unwrap();
    let live = r#"{
      "header":{"frame_id":"map","stamp":999.5},
      "pose":{"x":2.0223,"y":0.3720,"yaw":-1.4509},
      "match_response":0.9965,"predicted":true
    }"#;

    let saved = save_waypoint_with_live_pose(
        &log, &waypoints, "point1", false, 1000.0, live,
    )
    .unwrap();

    assert_eq!(saved.x, 2.0223);
    assert_eq!(saved.y, 0.3720);
    assert_eq!(saved.yaw, -1.4509);
}

#[test]
fn rejects_stale_or_unbounded_live_fused_pose() {
    let dir = tempdir().unwrap();
    let log = dir.path().join("log.jsonl");
    let waypoints = dir.path().join("waypoints.yaml");
    write_pose(&log, 990.0, 0.99, 0);
    fs::write(&waypoints, "waypoints: {}\n").unwrap();

    let stale = r#"{"header":{"stamp":995.0},"pose":{"x":1.25,"y":2.5,"yaw":-0.25},"match_response":0.99,"predicted":true}"#;
    assert!(save_waypoint_with_live_pose(
        &log, &waypoints, "point1", false, 1000.0, stale,
    )
    .unwrap_err()
    .to_string()
    .contains("live pose"));

    let jumped = r#"{"header":{"stamp":999.5},"pose":{"x":2.0,"y":2.5,"yaw":-0.25},"match_response":0.99,"predicted":true}"#;
    assert!(save_waypoint_with_live_pose(
        &log, &waypoints, "point1", false, 1000.0, jumped,
    )
    .unwrap_err()
    .to_string()
    .contains("drift"));
}

#[test]
fn accepts_subsecond_clock_skew_in_live_pose() {
    let dir = tempdir().unwrap();
    let log = dir.path().join("log.jsonl");
    let waypoints = dir.path().join("waypoints.yaml");
    write_pose(&log, 990.0, 0.99, 0);
    fs::write(&waypoints, "waypoints: {}\n").unwrap();
    let live = r#"{"header":{"stamp":1000.1},"pose":{"x":1.25,"y":2.5,"yaw":-0.25},"match_response":0.99,"predicted":true}"#;

    assert!(save_waypoint_with_live_pose(
        &log, &waypoints, "point1", false, 1000.0, live,
    )
    .is_ok());
}
