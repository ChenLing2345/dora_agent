use serde::Serialize;
use serde_json::{json, Value};
use std::env;
use std::io::{self, Read};
use std::process::{Command, ExitCode};

const DEFAULT_BRIDGE_URL: &str = "http://127.0.0.1:8769";
const VERB_PREFIX: &str = "vendor.adora.nano.navigation";

#[derive(Serialize)]
struct SkillResult {
    output: String,
    success: bool,
}

fn emit(result: SkillResult) -> ExitCode {
    println!("{}", serde_json::to_string(&result).unwrap());
    if result.success { ExitCode::SUCCESS } else { ExitCode::FAILURE }
}

fn waypoint_is_valid(name: &str) -> bool {
    !name.is_empty()
        && name.len() <= 64
        && name.bytes().all(|byte| byte.is_ascii_alphanumeric() || byte == b'_' || byte == b'-')
}

fn request_for(tool: &str, input: Value) -> Result<(&'static str, Value), String> {
    match tool {
        "go_to_named" => {
            let waypoint = input.get("waypoint").and_then(Value::as_str)
                .ok_or_else(|| "go_to_named requires string waypoint".to_owned())?;
            if !waypoint_is_valid(waypoint) {
                return Err("invalid waypoint name".to_owned());
            }
            Ok(("go_to_named", json!({"args": {"waypoint": waypoint}})))
        }
        "get_status" => Ok(("get_status", json!({"args": {}}))),
        "cancel_navigation" => Ok(("cancel", json!({"args": {}}))),
        _ => Err(format!("unknown tool '{tool}'")),
    }
}

fn main() -> ExitCode {
    let tool = env::args().nth(1).unwrap_or_default();
    let mut raw = String::new();
    if let Err(error) = io::stdin().read_to_string(&mut raw) {
        return emit(SkillResult { output: format!("cannot read input: {error}"), success: false });
    }
    let input = match serde_json::from_str(if raw.trim().is_empty() { "{}" } else { &raw }) {
        Ok(value) => value,
        Err(error) => return emit(SkillResult { output: format!("invalid JSON input: {error}"), success: false }),
    };
    let (verb, body) = match request_for(&tool, input) {
        Ok(request) => request,
        Err(error) => return emit(SkillResult { output: error, success: false }),
    };
    let base = env::var("ADORA_BRIDGE_URL").unwrap_or_else(|_| DEFAULT_BRIDGE_URL.to_owned());
    let url = format!("{}/tools/{VERB_PREFIX}.{verb}", base.trim_end_matches('/'));
    let curl = env::var("CURL_BIN").unwrap_or_else(|_| "curl".to_owned());
    let response = match Command::new(&curl)
        .args(["-fsS", "-X", "POST", &url, "-H", "Content-Type: application/json", "-d"])
        .arg(body.to_string())
        .output()
    {
        Ok(response) => response,
        Err(error) => return emit(SkillResult { output: format!("cannot call existing Dora Bridge: {error}"), success: false }),
    };
    if !response.status.success() {
        return emit(SkillResult {
            output: String::from_utf8_lossy(&response.stderr).trim().to_owned(),
            success: false,
        });
    }
    let text = String::from_utf8_lossy(&response.stdout).trim().to_owned();
    let success = serde_json::from_str::<Value>(&text).ok()
        .and_then(|value| value.get("ok").and_then(Value::as_bool)).unwrap_or(false);
    emit(SkillResult { output: text, success })
}
