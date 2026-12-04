use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fmt;
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::os::unix::fs::{FileTypeExt, OpenOptionsExt};
use std::path::Path;

mod wait;
pub use wait::{GoalWaiter, WaitDecision, WaitResult};

#[derive(Debug)]
pub struct DoraNavError(String);

impl DoraNavError {
    fn new(message: impl Into<String>) -> Self {
        Self(message.into())
    }
}

impl fmt::Display for DoraNavError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(&self.0)
    }
}

impl std::error::Error for DoraNavError {}

#[derive(Clone, Debug, Deserialize)]
pub struct Waypoint {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

#[derive(Debug, Deserialize)]
struct WaypointFile {
    waypoints: BTreeMap<String, Waypoint>,
}

#[derive(Debug, Serialize)]
pub struct GoalCommand {
    pub id: String,
    pub waypoint: String,
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

#[derive(Debug, Serialize)]
pub struct CancelCommand {
    #[serde(rename = "type")]
    pub kind: String,
    pub id: String,
    pub requested_unix_ms: i64,
}

pub fn build_cancel(now_ns: u128, requested_unix_ms: i64) -> CancelCommand {
    CancelCommand {
        kind: "cancel".to_owned(),
        id: format!("cancel-{now_ns}"),
        requested_unix_ms,
    }
}

pub fn cancel_json(command: &CancelCommand) -> Result<String, DoraNavError> {
    serde_json::to_string(command)
        .map_err(|error| DoraNavError::new(format!("cannot encode cancel command: {error}")))
}

pub fn write_cancel(path: &Path, command: &CancelCommand) -> Result<(), DoraNavError> {
    let metadata = fs::metadata(path).map_err(|error| {
        DoraNavError::new(format!(
            "navigation cancel endpoint is unavailable at {}: {error}",
            path.display()
        ))
    })?;
    if !metadata.file_type().is_fifo() {
        return Err(DoraNavError::new(format!(
            "cancel endpoint is not a FIFO: {}",
            path.display()
        )));
    }
    let mut stream = OpenOptions::new()
        .write(true)
        .custom_flags(libc::O_NONBLOCK)
        .open(path)
        .map_err(|error| DoraNavError::new(format!("cannot open cancel endpoint: {error}")))?;
    let payload = cancel_json(command)?;
    stream
        .write_all(payload.as_bytes())
        .and_then(|_| stream.write_all(b"\n"))
        .and_then(|_| stream.flush())
        .map_err(|error| DoraNavError::new(format!("cannot send cancel command: {error}")))
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct StatusPose {
    pub x: f64,
    pub y: f64,
    pub theta: f64,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct NavigationStatus {
    pub state: String,
    pub reason: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub goal_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cancel_id: Option<String>,
    pub goal: StatusPose,
    pub pose: StatusPose,
    pub goal_distance: f64,
    pub goal_yaw_error: f64,
    pub localization_lost_count: i64,
    pub localization_score: f64,
    pub local_mode: String,
    pub local_reason: String,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct NavigationSnapshot {
    pub schema_version: u32,
    pub received_unix_ms: i64,
    pub navigation: NavigationStatus,
}

pub fn read_status(
    path: &Path,
    now_ms: i64,
    max_age_ms: i64,
) -> Result<NavigationSnapshot, DoraNavError> {
    if max_age_ms < 0 {
        return Err(DoraNavError::new(
            "INVALID: status maximum age must not be negative",
        ));
    }
    let text = fs::read_to_string(path).map_err(|error| {
        DoraNavError::new(format!("UNAVAILABLE: cannot read {}: {error}", path.display()))
    })?;
    let snapshot: NavigationSnapshot = serde_json::from_str(&text)
        .map_err(|error| DoraNavError::new(format!("INVALID: malformed status snapshot: {error}")))?;
    if snapshot.schema_version != 1 {
        return Err(DoraNavError::new(format!(
            "INVALID: unsupported status schema version: {}",
            snapshot.schema_version
        )));
    }
    let navigation = &snapshot.navigation;
    let finite = [
        navigation.goal.x,
        navigation.goal.y,
        navigation.goal.theta,
        navigation.pose.x,
        navigation.pose.y,
        navigation.pose.theta,
        navigation.goal_distance,
        navigation.goal_yaw_error,
        navigation.localization_score,
    ]
    .into_iter()
    .all(f64::is_finite);
    if !finite || navigation.localization_lost_count < 0 {
        return Err(DoraNavError::new(
            "INVALID: status snapshot contains an invalid numeric value",
        ));
    }
    let age_ms = now_ms - snapshot.received_unix_ms;
    if age_ms < 0 || age_ms > max_age_ms {
        return Err(DoraNavError::new(format!(
            "STALE: status snapshot age is {age_ms} ms"
        )));
    }
    Ok(snapshot)
}

pub fn format_status(snapshot: &NavigationSnapshot, age_ms: i64) -> String {
    let status = &snapshot.navigation;
    let mut line = format!(
        "state={} reason={} goal=({:.6},{:.6},{:.6}) pose=({:.6},{:.6},{:.6}) \
distance_m={:.6} yaw_error_rad={:.6} localization_score={:.6} lost_count={} \
local_mode={} local_reason={} age_ms={}",
        status.state,
        status.reason,
        status.goal.x,
        status.goal.y,
        status.goal.theta,
        status.pose.x,
        status.pose.y,
        status.pose.theta,
        status.goal_distance,
        status.goal_yaw_error,
        status.localization_score,
        status.localization_lost_count,
        status.local_mode,
        status.local_reason,
        age_ms,
    );
    if let Some(goal_id) = &status.goal_id {
        line.push_str(&format!(" goal_id={goal_id}"));
    }
    if let Some(cancel_id) = &status.cancel_id {
        line.push_str(&format!(" cancel_id={cancel_id}"));
    }
    line
}

fn valid_name(name: &str) -> bool {
    !name.is_empty()
        && name.len() <= 64
        && name
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || byte == b'_' || byte == b'-')
}

pub fn load_waypoint(path: &Path, name: &str) -> Result<Waypoint, DoraNavError> {
    if !valid_name(name) {
        return Err(DoraNavError::new(
            "waypoint name must contain 1-64 ASCII letters, digits, '_' or '-'",
        ));
    }
    let text = fs::read_to_string(path)
        .map_err(|error| DoraNavError::new(format!("cannot read {}: {error}", path.display())))?;
    let data: WaypointFile = serde_yaml::from_str(&text)
        .map_err(|error| DoraNavError::new(format!("invalid waypoint YAML: {error}")))?;
    let waypoint = data
        .waypoints
        .get(name)
        .cloned()
        .ok_or_else(|| DoraNavError::new(format!("unknown waypoint: {name}")))?;
    if !waypoint.x.is_finite() || !waypoint.y.is_finite() || !waypoint.yaw.is_finite() {
        return Err(DoraNavError::new(format!(
            "waypoint {name} contains a non-finite coordinate"
        )));
    }
    Ok(waypoint)
}

pub fn build_goal(name: &str, waypoint: Waypoint, now_ns: u128) -> GoalCommand {
    GoalCommand {
        id: format!("{name}-{now_ns}"),
        waypoint: name.to_owned(),
        x: waypoint.x,
        y: waypoint.y,
        yaw: waypoint.yaw,
    }
}

pub fn goal_json(command: &GoalCommand) -> Result<String, DoraNavError> {
    serde_json::to_string(command)
        .map_err(|error| DoraNavError::new(format!("cannot encode goal command: {error}")))
}

pub fn write_goal(path: &Path, command: &GoalCommand) -> Result<(), DoraNavError> {
    let metadata = fs::metadata(path).map_err(|error| {
        DoraNavError::new(format!(
            "persistent navigation goal endpoint is unavailable at {}: {error}",
            path.display()
        ))
    })?;
    if !metadata.file_type().is_fifo() {
        return Err(DoraNavError::new(format!(
            "goal endpoint is not a FIFO: {}",
            path.display()
        )));
    }
    let mut stream = OpenOptions::new()
        .write(true)
        .custom_flags(libc::O_NONBLOCK)
        .open(path)
        .map_err(|error| DoraNavError::new(format!("cannot open goal endpoint: {error}")))?;
    let payload = goal_json(command)?;
    stream
        .write_all(payload.as_bytes())
        .and_then(|_| stream.write_all(b"\n"))
        .and_then(|_| stream.flush())
        .map_err(|error| DoraNavError::new(format!("cannot send goal command: {error}")))
}
