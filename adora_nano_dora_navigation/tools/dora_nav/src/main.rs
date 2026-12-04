use clap::Parser;
use dora_nav::{
    build_cancel, build_goal, format_status, goal_json, load_waypoint, read_status,
    write_cancel, write_goal, GoalWaiter, WaitDecision,
};
use std::env;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

#[derive(Debug, Parser)]
#[command(
    name = "dora-nav",
    about = "Control the persistent Dora navigation flow with a waypoint, status, or cancel request"
)]
struct Cli {
    /// Waypoint name, or `status` to query the flow, or `cancel` to stop navigation
    waypoint: String,

    /// Validate and print the goal without sending it
    #[arg(long)]
    dry_run: bool,

    /// Print the status snapshot as JSON (valid only with `status`)
    #[arg(long)]
    json: bool,

    /// Wait until this exact waypoint request reaches a terminal state
    #[arg(long)]
    wait: bool,

    /// Client-side wait timeout in seconds (valid only with --wait)
    #[arg(long)]
    timeout_secs: Option<u64>,
}

fn unix_time() -> Result<(u128, i64), String> {
    let elapsed = SystemTime::now().duration_since(UNIX_EPOCH)
        .map_err(|error| format!("system clock is before Unix epoch: {error}"))?;
    let ms = elapsed.as_millis().try_into()
        .map_err(|_| "system time does not fit in milliseconds".to_owned())?;
    Ok((elapsed.as_nanos(), ms))
}

fn is_repo_root(path: &Path) -> bool {
    path.join("apps/adora_nano_navigation/waypoints.yaml")
        .is_file()
}

fn discover_root() -> Result<PathBuf, String> {
    if let Some(root) = env::var_os("DORA_NAV_ROOT") {
        let path = PathBuf::from(root);
        return is_repo_root(&path)
            .then_some(path)
            .ok_or_else(|| "DORA_NAV_ROOT does not contain the waypoint file".to_owned());
    }

    let mut starts = Vec::new();
    if let Ok(current) = env::current_dir() {
        starts.push(current);
    }
    if let Ok(executable) = env::current_exe() {
        if let Some(parent) = executable.parent() {
            starts.push(parent.to_owned());
        }
    }
    for start in starts {
        for candidate in start.ancestors() {
            if is_repo_root(candidate) {
                return Ok(candidate.to_owned());
            }
        }
    }

    let device = PathBuf::from("/home/HwHiAiUser/ADORA-NANO-Navigation");
    is_repo_root(&device)
        .then_some(device)
        .ok_or_else(|| "cannot locate ADORA-NANO-Navigation repository".to_owned())
}

fn run() -> Result<(), String> {
    let cli = Cli::parse();
    if cli.waypoint == "cancel" {
        if cli.dry_run || cli.json || cli.wait || cli.timeout_secs.is_some() {
            return Err("waypoint options are not valid with `cancel`".to_owned());
        }
        let (now_ns, requested_unix_ms) = unix_time()?;
        let command = build_cancel(now_ns, requested_unix_ms);
        let fifo = env::var_os("DORA_NAV_CANCEL_FIFO")
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from("/tmp/adora_cancel_command_fifo"));
        write_cancel(&fifo, &command).map_err(|error| error.to_string())?;
        println!("cancel requested id={}", command.id);
        return Ok(());
    }
    if cli.waypoint == "status" {
        if cli.dry_run || cli.wait || cli.timeout_secs.is_some() {
            return Err("waypoint options are not valid with `status`".to_owned());
        }
        let path = env::var_os("DORA_NAV_STATUS_FILE")
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from("/tmp/adora_navigation_status.json"));
        let max_age_ms = env::var("DORA_NAV_STATUS_MAX_AGE_MS")
            .unwrap_or_else(|_| "2000".to_owned())
            .parse::<i64>()
            .map_err(|error| format!("INVALID: invalid status maximum age: {error}"))?;
        let now_ms = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_err(|error| format!("system clock is before Unix epoch: {error}"))?
            .as_millis()
            .try_into()
            .map_err(|_| "system time does not fit in milliseconds".to_owned())?;
        let snapshot = read_status(&path, now_ms, max_age_ms).map_err(|error| error.to_string())?;
        if cli.json {
            println!(
                "{}",
                serde_json::to_string(&snapshot)
                    .map_err(|error| format!("INVALID: cannot encode status snapshot: {error}"))?
            );
        } else {
            println!("{}", format_status(&snapshot, now_ms - snapshot.received_unix_ms));
        }
        return Ok(());
    }
    if cli.timeout_secs.is_some() && !cli.wait {
        return Err("--timeout-secs requires --wait".to_owned());
    }
    if cli.wait && cli.dry_run {
        return Err("--wait cannot be combined with --dry-run".to_owned());
    }
    if cli.wait && !(1..=1800).contains(&cli.timeout_secs.unwrap_or(180)) {
        return Err("--timeout-secs must be between 1 and 1800".to_owned());
    }
    if cli.json && !cli.wait {
        return Err("--json is valid only with `status`".to_owned());
    }
    let root = discover_root()?;
    let waypoint_path = root.join("apps/adora_nano_navigation/waypoints.yaml");
    let waypoint =
        load_waypoint(&waypoint_path, &cli.waypoint).map_err(|error| error.to_string())?;
    let (now_ns, start_ms) = unix_time()?;
    let goal = build_goal(&cli.waypoint, waypoint, now_ns);
    let payload = goal_json(&goal).map_err(|error| error.to_string())?;

    if cli.dry_run {
        println!("{payload}");
        return Ok(());
    }

    let fifo = env::var_os("DORA_NAV_GOAL_FIFO")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/tmp/adora_goal_command_fifo"));
    write_goal(&fifo, &goal).map_err(|error| error.to_string())?;
    if cli.wait {
        let timeout_secs = cli.timeout_secs.unwrap_or(180);
        let deadline = start_ms.saturating_add((timeout_secs as i64).saturating_mul(1000));
        let mut waiter = GoalWaiter::new(&goal.waypoint, &goal.id, deadline);
        let status_path = env::var_os("DORA_NAV_STATUS_FILE")
            .map(PathBuf::from).unwrap_or_else(|| PathBuf::from("/tmp/adora_navigation_status.json"));
        let max_age_ms = env::var("DORA_NAV_STATUS_MAX_AGE_MS").unwrap_or_else(|_| "2000".to_owned())
            .parse::<i64>().map_err(|error| format!("invalid status maximum age: {error}"))?;
        loop {
            let (cancel_ns, current_ms) = unix_time()?;
            let snapshot = read_status(&status_path, current_ms, max_age_ms).ok();
            match waiter.observe(current_ms, snapshot.as_ref()) {
                WaitDecision::Continue => thread::sleep(Duration::from_millis(100)),
                WaitDecision::Finished(result) => {
                    let output = if cli.json { serde_json::to_string(&result).unwrap() } else {
                        format!("state={} reason={} waypoint={}", result.state, result.reason, result.waypoint)
                    };
                    println!("{output}");
                    if result.ok { return Ok(()); }
                    return Err(format!("navigation ended with {}", result.state));
                }
                WaitDecision::CancelAndFinish(result) => {
                    let cancel_fifo = env::var_os("DORA_NAV_CANCEL_FIFO").map(PathBuf::from)
                        .unwrap_or_else(|| PathBuf::from("/tmp/adora_cancel_command_fifo"));
                    write_cancel(&cancel_fifo, &build_cancel(cancel_ns, current_ms))
                        .map_err(|error| format!("{}; cancellation failed: {error}", result.reason))?;
                    println!("{}", if cli.json { serde_json::to_string(&result).unwrap() } else { result.state.clone() });
                    return Err(result.reason);
                }
            }
        }
    }
    println!(
        "queued {} x={:.6} y={:.6} yaw={:.6}",
        goal.waypoint, goal.x, goal.y, goal.yaw
    );
    Ok(())
}

fn main() {
    if let Err(error) = run() {
        eprintln!("dora-nav: {error}");
        std::process::exit(1);
    }
}
