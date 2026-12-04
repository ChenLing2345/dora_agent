use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fmt::{Display, Formatter};
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};

pub const MIN_MATCH_RESPONSE: f64 = 0.02;
pub const MAX_POSE_AGE_SECS: f64 = 30.0;
pub const MAX_HEALTH_AGE_SECS: f64 = 1200.0;
pub const MAX_LIVE_POSE_AGE_SECS: f64 = 2.0;
pub const MAX_LIVE_POSE_FUTURE_SKEW_SECS: f64 = 0.5;
pub const MAX_ODOM_DRIFT_DISTANCE: f64 = 0.5;
pub const MAX_ODOM_DRIFT_ANGLE: f64 = std::f64::consts::PI / 6.0;

#[derive(Debug)]
pub struct DoraPointError(String);

impl DoraPointError {
    fn new(message: impl Into<String>) -> Self {
        Self(message.into())
    }
}

impl Display for DoraPointError {
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(&self.0)
    }
}

impl std::error::Error for DoraPointError {}

#[derive(Clone, Debug, Deserialize)]
struct PoseCoordinates {
    x: f64,
    y: f64,
    yaw: f64,
}

#[derive(Clone, Debug, Deserialize)]
struct PoseRecord {
    #[serde(rename = "type")]
    record_type: String,
    stamp: f64,
    pose: PoseCoordinates,
    match_response: f64,
    #[serde(default)]
    lost_count: u64,
}

#[derive(Clone, Debug, Deserialize)]
struct RecordType {
    #[serde(rename = "type")]
    record_type: Option<String>,
}

#[derive(Clone, Debug, Deserialize)]
struct LivePoseHeader {
    stamp: f64,
}

#[derive(Clone, Debug, Deserialize)]
struct LivePoseRecord {
    header: LivePoseHeader,
    pose: PoseCoordinates,
    match_response: f64,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
pub struct Waypoint {
    pub name: String,
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

#[derive(Clone, Debug, Deserialize, Serialize, Default)]
struct WaypointDocument {
    #[serde(default)]
    waypoints: BTreeMap<String, Waypoint>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SavedWaypoint {
    pub name: String,
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub match_response: f64,
    pub stamp: f64,
}

fn validate_name(name: &str) -> Result<(), DoraPointError> {
    if name.is_empty()
        || name.len() > 64
        || !name
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || byte == b'_' || byte == b'-')
    {
        return Err(DoraPointError::new(
            "invalid waypoint name: use 1-64 ASCII letters, digits, '_' or '-'",
        ));
    }
    Ok(())
}

fn latest_pose(path: &Path) -> Result<PoseRecord, DoraPointError> {
    let content = fs::read_to_string(path)
        .map_err(|error| DoraPointError::new(format!("cannot read localization log: {error}")))?;
    for line in content.lines().rev().filter(|line| !line.trim().is_empty()) {
        let record_type: RecordType = serde_json::from_str(line)
            .map_err(|error| DoraPointError::new(format!("invalid JSONL record: {error}")))?;
        if record_type.record_type.as_deref() == Some("pose") {
            let record: PoseRecord = serde_json::from_str(line)
                .map_err(|error| DoraPointError::new(format!("invalid pose record: {error}")))?;
            if record.record_type == "pose" {
                return Ok(record);
            }
        }
    }
    Err(DoraPointError::new(
        "localization log contains no pose record",
    ))
}

fn validate_pose(pose: &PoseRecord, now_secs: f64) -> Result<(), DoraPointError> {
    if !pose.stamp.is_finite()
        || !pose.pose.x.is_finite()
        || !pose.pose.y.is_finite()
        || !pose.pose.yaw.is_finite()
        || !pose.match_response.is_finite()
    {
        return Err(DoraPointError::new("pose contains a non-finite value"));
    }
    if pose.match_response < MIN_MATCH_RESPONSE {
        return Err(DoraPointError::new(format!(
            "match_response {:.6} is below {:.2}",
            pose.match_response, MIN_MATCH_RESPONSE
        )));
    }
    if pose.lost_count != 0 {
        return Err(DoraPointError::new(format!(
            "lost_count is {}, expected 0",
            pose.lost_count
        )));
    }
    let age = now_secs - pose.stamp;
    if age > MAX_POSE_AGE_SECS {
        return Err(DoraPointError::new(format!(
            "stale pose: age {:.1}s exceeds {:.0}s",
            age, MAX_POSE_AGE_SECS
        )));
    }
    Ok(())
}

fn validate_health(pose: &PoseRecord, now_secs: f64) -> Result<(), DoraPointError> {
    if !pose.stamp.is_finite() || !pose.match_response.is_finite() {
        return Err(DoraPointError::new("health pose contains a non-finite value"));
    }
    if pose.match_response < MIN_MATCH_RESPONSE {
        return Err(DoraPointError::new(format!(
            "match_response {:.6} is below {:.2}",
            pose.match_response, MIN_MATCH_RESPONSE
        )));
    }
    if pose.lost_count != 0 {
        return Err(DoraPointError::new(format!(
            "lost_count is {}, expected 0", pose.lost_count
        )));
    }
    let age = now_secs - pose.stamp;
    if !(0.0..=MAX_HEALTH_AGE_SECS).contains(&age) {
        return Err(DoraPointError::new(format!(
            "laser health is stale: age {:.1}s exceeds {:.0}s",
            age, MAX_HEALTH_AGE_SECS
        )));
    }
    Ok(())
}

fn validate_live_pose(
    live: &LivePoseRecord,
    health: &PoseRecord,
    now_secs: f64,
) -> Result<(), DoraPointError> {
    if !live.header.stamp.is_finite()
        || !live.pose.x.is_finite()
        || !live.pose.y.is_finite()
        || !live.pose.yaw.is_finite()
        || !live.match_response.is_finite()
    {
        return Err(DoraPointError::new("live pose contains a non-finite value"));
    }
    let age = now_secs - live.header.stamp;
    if age < -MAX_LIVE_POSE_FUTURE_SKEW_SECS || age > MAX_LIVE_POSE_AGE_SECS {
        return Err(DoraPointError::new(format!(
            "live pose is stale: age {:.1}s exceeds {:.0}s",
            age, MAX_LIVE_POSE_AGE_SECS
        )));
    }
    let distance = ((live.pose.x - health.pose.x).powi(2)
        + (live.pose.y - health.pose.y).powi(2))
    .sqrt();
    let angle = (live.pose.yaw - health.pose.yaw).sin().atan2(
        (live.pose.yaw - health.pose.yaw).cos(),
    ).abs();
    if distance > MAX_ODOM_DRIFT_DISTANCE || angle > MAX_ODOM_DRIFT_ANGLE {
        return Err(DoraPointError::new(format!(
            "live pose drift exceeds limit: distance={distance:.3}m angle={:.1}deg",
            angle.to_degrees()
        )));
    }
    Ok(())
}

fn load_document(path: &Path) -> Result<WaypointDocument, DoraPointError> {
    let content = fs::read_to_string(path)
        .map_err(|error| DoraPointError::new(format!("cannot read waypoint file: {error}")))?;
    serde_yaml::from_str(&content)
        .map_err(|error| DoraPointError::new(format!("invalid waypoint YAML: {error}")))
}

fn write_atomic(path: &Path, document: &WaypointDocument) -> Result<(), DoraPointError> {
    let parent = path
        .parent()
        .ok_or_else(|| DoraPointError::new("waypoint path has no parent directory"))?;
    let filename = path
        .file_name()
        .and_then(|value| value.to_str())
        .ok_or_else(|| DoraPointError::new("waypoint filename is invalid"))?;
    let temporary = parent.join(format!(".{filename}.tmp-{}", std::process::id()));
    let result = (|| {
        let yaml = serde_yaml::to_string(document)
            .map_err(|error| DoraPointError::new(format!("cannot serialize waypoints: {error}")))?;
        let mut output = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&temporary)
            .map_err(|error| {
                DoraPointError::new(format!("cannot create temporary file: {error}"))
            })?;
        output
            .write_all(yaml.as_bytes())
            .and_then(|_| output.sync_all())
            .map_err(|error| {
                DoraPointError::new(format!("cannot flush temporary file: {error}"))
            })?;
        fs::rename(&temporary, path)
            .map_err(|error| DoraPointError::new(format!("cannot replace waypoint file: {error}")))
    })();
    if result.is_err() {
        let _ = fs::remove_file(&temporary);
    }
    result
}

pub fn save_waypoint(
    log_path: &Path,
    waypoint_path: &Path,
    name: &str,
    force: bool,
    now_secs: f64,
) -> Result<SavedWaypoint, DoraPointError> {
    validate_name(name)?;
    let pose = latest_pose(log_path)?;
    validate_pose(&pose, now_secs)?;
    let mut document = load_document(waypoint_path)?;
    if document.waypoints.contains_key(name) && !force {
        return Err(DoraPointError::new(format!(
            "waypoint '{name}' already exists; use --force to replace it"
        )));
    }
    let waypoint = Waypoint {
        name: name.to_owned(),
        x: pose.pose.x,
        y: pose.pose.y,
        yaw: pose.pose.yaw,
    };
    document.waypoints.insert(name.to_owned(), waypoint.clone());
    write_atomic(waypoint_path, &document)?;
    Ok(SavedWaypoint {
        name: name.to_owned(),
        x: waypoint.x,
        y: waypoint.y,
        yaw: waypoint.yaw,
        match_response: pose.match_response,
        stamp: pose.stamp,
    })
}

pub fn save_waypoint_with_live_pose(
    log_path: &Path,
    waypoint_path: &Path,
    name: &str,
    force: bool,
    now_secs: f64,
    live_pose_json: &str,
) -> Result<SavedWaypoint, DoraPointError> {
    validate_name(name)?;
    let health = latest_pose(log_path)?;
    validate_health(&health, now_secs)?;
    let live: LivePoseRecord = serde_json::from_str(live_pose_json)
        .map_err(|error| DoraPointError::new(format!("invalid live pose JSON: {error}")))?;
    validate_live_pose(&live, &health, now_secs)?;

    let mut document = load_document(waypoint_path)?;
    if document.waypoints.contains_key(name) && !force {
        return Err(DoraPointError::new(format!(
            "waypoint '{name}' already exists; use --force to replace it"
        )));
    }
    let waypoint = Waypoint {
        name: name.to_owned(),
        x: live.pose.x,
        y: live.pose.y,
        yaw: live.pose.yaw,
    };
    document.waypoints.insert(name.to_owned(), waypoint.clone());
    write_atomic(waypoint_path, &document)?;
    Ok(SavedWaypoint {
        name: name.to_owned(),
        x: waypoint.x,
        y: waypoint.y,
        yaw: waypoint.yaw,
        match_response: live.match_response,
        stamp: live.header.stamp,
    })
}

pub fn list_waypoints(path: &Path) -> Result<Vec<(String, Waypoint)>, DoraPointError> {
    Ok(load_document(path)?.waypoints.into_iter().collect())
}

pub fn show_waypoint(path: &Path, name: &str) -> Result<Waypoint, DoraPointError> {
    validate_name(name)?;
    load_document(path)?
        .waypoints
        .remove(name)
        .ok_or_else(|| DoraPointError::new(format!("waypoint '{name}' does not exist")))
}

pub fn discover_repository_root(start: &Path) -> Result<PathBuf, DoraPointError> {
    for directory in start.ancestors() {
        if directory
            .join("apps/adora_nano_navigation/waypoints.yaml")
            .is_file()
        {
            return Ok(directory.to_path_buf());
        }
    }
    let fallback = PathBuf::from("/home/HwHiAiUser/ADORA-NANO-Navigation");
    if fallback
        .join("apps/adora_nano_navigation/waypoints.yaml")
        .is_file()
    {
        return Ok(fallback);
    }
    Err(DoraPointError::new(
        "cannot find ADORA-NANO-Navigation repository",
    ))
}
