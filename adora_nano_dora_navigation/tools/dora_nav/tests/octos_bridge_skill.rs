use serde_json::Value;
use std::fs;
use std::io::Write;
use std::os::unix::fs::PermissionsExt;
use std::process::{Command, Stdio};
use tempfile::TempDir;

fn fake_curl(temp: &TempDir) -> std::path::PathBuf {
    let path = temp.path().join("curl");
    fs::write(
        &path,
        "#!/usr/bin/env bash\nprintf '%s' \"$*\" > \"$CURL_ARGS_FILE\"\nprintf '{\"ok\":true,\"code\":\"OK\",\"data\":{}}'\n",
    )
    .unwrap();
    let mut permissions = fs::metadata(&path).unwrap().permissions();
    permissions.set_mode(0o755);
    fs::set_permissions(&path, permissions).unwrap();
    path
}

fn invoke(tool: &str, input: &str, temp: &TempDir) -> (bool, Value, String) {
    let args_file = temp.path().join("args");
    let mut child = Command::new(env!("CARGO_BIN_EXE_octos-adora-navigation-skill"))
        .arg(tool)
        .env("CURL_BIN", fake_curl(temp))
        .env("CURL_ARGS_FILE", &args_file)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    child.stdin.take().unwrap().write_all(input.as_bytes()).unwrap();
    let output = child.wait_with_output().unwrap();
    let value = serde_json::from_slice(&output.stdout).unwrap();
    let args = fs::read_to_string(args_file).unwrap_or_default();
    (output.status.success(), value, args)
}

#[test]
fn named_waypoint_calls_existing_http_bridge() {
    let temp = TempDir::new().unwrap();
    let (ok, output, args) = invoke("go_to_named", r#"{"waypoint":"point1"}"#, &temp);
    assert!(ok);
    assert_eq!(output["success"], true);
    assert!(args.contains("http://127.0.0.1:8769/tools/vendor.adora.nano.navigation.go_to_named"));
    assert!(args.contains(r#"{"args":{"waypoint":"point1"}}"#));
}

#[test]
fn status_calls_existing_http_bridge_without_motion_arguments() {
    let temp = TempDir::new().unwrap();
    let (ok, output, args) = invoke("get_status", "{}", &temp);
    assert!(ok);
    assert_eq!(output["success"], true);
    assert!(args.contains("vendor.adora.nano.navigation.get_status"));
    assert!(args.contains(r#"{"args":{}}"#));
}

#[test]
fn raw_velocity_is_not_a_skill_tool() {
    let temp = TempDir::new().unwrap();
    let (ok, output, args) = invoke("cmd_vel", "{}", &temp);
    assert!(!ok);
    assert_eq!(output["success"], false);
    assert!(args.is_empty());
}
