use clap::{Parser, Subcommand};
use dora_point::{discover_repository_root, list_waypoints, save_waypoint_with_live_pose, show_waypoint};
use serde::Deserialize;
use std::env;
use std::path::PathBuf;
use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

#[derive(Debug, Parser)]
#[command(
    name = "dora-point",
    about = "Save and inspect absolute Dora navigation waypoints"
)]
struct Cli {
    #[command(subcommand)]
    command: Commands,
}

#[derive(Debug, Subcommand)]
enum Commands {
    /// Save the latest valid localized pose under a waypoint name.
    Save {
        name: String,
        /// Replace an existing waypoint with the same name.
        #[arg(long)]
        force: bool,
    },
    /// Show one saved waypoint.
    Show { name: String },
    /// List all saved waypoints.
    List,
}

fn paths() -> Result<(PathBuf, PathBuf), Box<dyn std::error::Error>> {
    let current = env::current_dir()?;
    let root = discover_repository_root(&current)?;
    let app = root.join("apps/adora_nano_navigation");
    Ok((
        app.join("out/localization_quality.jsonl"),
        app.join("waypoints.yaml"),
    ))
}

#[derive(Deserialize)]
struct TopicEnvelope {
    data: Vec<u8>,
}

fn read_live_pose() -> Result<String, Box<dyn std::error::Error>> {
    if let Ok(value) = env::var("DORA_POINT_LIVE_POSE_JSON") {
        return Ok(value);
    }
    let dataflow = env::var("DORA_POINT_DATAFLOW")
        .unwrap_or_else(|_| "adora-localization".to_owned());
    let output = Command::new("dora")
        .args([
            "topic", "echo", "-d", &dataflow,
            "karto_slam/CorrectedPose", "--format", "json", "--count", "1",
        ])
        .output()?;
    if !output.status.success() {
        return Err(format!(
            "cannot read live CorrectedPose: {}",
            String::from_utf8_lossy(&output.stderr).trim()
        ).into());
    }
    let line = String::from_utf8(output.stdout)?;
    let envelope: TopicEnvelope = serde_json::from_str(line.trim())?;
    Ok(String::from_utf8(envelope.data)?)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let cli = Cli::parse();
    let (log_path, waypoint_path) = paths()?;
    match cli.command {
        Commands::Save { name, force } => {
            let now = SystemTime::now().duration_since(UNIX_EPOCH)?.as_secs_f64();
            let live_pose = read_live_pose()?;
            let saved = save_waypoint_with_live_pose(
                &log_path, &waypoint_path, &name, force, now, &live_pose,
            )?;
            println!("saved {}", saved.name);
            println!("x={:.6}", saved.x);
            println!("y={:.6}", saved.y);
            println!("yaw={:.6}", saved.yaw);
            println!("match_response={:.6}", saved.match_response);
            println!("stamp={:.6}", saved.stamp);
        }
        Commands::Show { name } => {
            let waypoint = show_waypoint(&waypoint_path, &name)?;
            println!("{}", name);
            println!("x={:.6}", waypoint.x);
            println!("y={:.6}", waypoint.y);
            println!("yaw={:.6}", waypoint.yaw);
        }
        Commands::List => {
            for (name, waypoint) in list_waypoints(&waypoint_path)? {
                println!(
                    "{} x={:.6} y={:.6} yaw={:.6}",
                    name, waypoint.x, waypoint.y, waypoint.yaw
                );
            }
        }
    }
    Ok(())
}

fn main() {
    if let Err(error) = run() {
        eprintln!("dora-point: {error}");
        std::process::exit(1);
    }
}
