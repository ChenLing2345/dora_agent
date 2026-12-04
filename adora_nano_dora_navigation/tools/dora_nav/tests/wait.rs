use dora_nav::{GoalWaiter, NavigationSnapshot, WaitDecision};
use serde_json::json;

fn snapshot(goal_id: Option<&str>, state: &str, reason: &str) -> NavigationSnapshot {
    let mut value = json!({
        "schema_version": 1,
        "received_unix_ms": 1000,
        "navigation": {
            "state": state, "reason": reason,
            "goal": {"x": 1.0, "y": 2.0, "theta": 0.0},
            "pose": {"x": 0.0, "y": 0.0, "theta": 0.0},
            "goal_distance": 1.0, "goal_yaw_error": 0.0,
            "localization_lost_count": 0, "localization_score": 1.0,
            "local_mode": "TRACKING", "local_reason": "ok"
        }
    });
    if let Some(id) = goal_id {
        value["navigation"]["goal_id"] = json!(id);
    }
    serde_json::from_value(value).unwrap()
}

#[test]
fn ignores_missing_old_and_nonterminal_status() {
    let mut waiter = GoalWaiter::new("point1", "point1-new", 2000);
    assert!(matches!(waiter.observe(1100, None), WaitDecision::Continue));
    assert!(matches!(waiter.observe(1100, Some(&snapshot(None, "REACHED", "old"))), WaitDecision::Continue));
    assert!(matches!(waiter.observe(1100, Some(&snapshot(Some("point1-old"), "REACHED", "old"))), WaitDecision::Continue));
    assert!(matches!(waiter.observe(1100, Some(&snapshot(Some("point1-new"), "RUNNING", "moving"))), WaitDecision::Continue));
}

#[test]
fn accepts_only_matching_reached_as_success() {
    let mut waiter = GoalWaiter::new("point1", "point1-new", 2000);
    match waiter.observe(1200, Some(&snapshot(Some("point1-new"), "REACHED", "position_and_yaw_reached"))) {
        WaitDecision::Finished(result) => {
            assert!(result.ok);
            assert_eq!(result.waypoint, "point1");
            assert_eq!(result.goal_id, "point1-new");
            assert_eq!(result.state, "REACHED");
        }
        other => panic!("unexpected decision: {other:?}"),
    }
}

#[test]
fn matching_terminal_failures_are_failures() {
    for state in ["BLOCKED", "TIMEOUT", "LOCALIZATION_LOST", "CANCELLED"] {
        let mut waiter = GoalWaiter::new("point1", "point1-new", 2500);
        assert!(matches!(
            waiter.observe(1200, Some(&snapshot(Some("point1-new"), state, "failure"))),
            WaitDecision::Continue
        ));
        match waiter.observe(1700, Some(&snapshot(Some("point1-new"), state, "failure"))) {
            WaitDecision::Finished(result) => {
                assert!(!result.ok);
                assert_eq!(result.state, state);
                assert_eq!(result.reason, "failure");
            }
            other => panic!("unexpected decision for {state}: {other:?}"),
        }
    }
}

#[test]
fn deadline_requires_cancel_even_with_stale_success() {
    let mut waiter = GoalWaiter::new("point1", "point1-new", 2000);
    match waiter.observe(2000, Some(&snapshot(Some("point1-old"), "REACHED", "old"))) {
        WaitDecision::CancelAndFinish(result) => {
            assert!(!result.ok);
            assert_eq!(result.state, "WAIT_TIMEOUT");
            assert_eq!(result.reason, "client_wait_timeout");
        }
        other => panic!("unexpected decision: {other:?}"),
    }
}

#[test]
fn transient_matching_failure_is_not_accepted_before_confirmation_window() {
    let mut waiter = GoalWaiter::new("point1", "point1-new", 3000);
    assert!(matches!(
        waiter.observe(1100, Some(&snapshot(Some("point1-new"), "BLOCKED", "no_global_path"))),
        WaitDecision::Continue
    ));
    assert!(matches!(
        waiter.observe(1200, Some(&snapshot(Some("point1-new"), "RUNNING", "running"))),
        WaitDecision::Continue
    ));
}

#[test]
fn stable_matching_failure_is_accepted_after_confirmation_window() {
    let mut waiter = GoalWaiter::new("point1", "point1-new", 3000);
    assert!(matches!(
        waiter.observe(1100, Some(&snapshot(Some("point1-new"), "BLOCKED", "blocked_replan_exhausted"))),
        WaitDecision::Continue
    ));
    match waiter.observe(1600, Some(&snapshot(Some("point1-new"), "BLOCKED", "blocked_replan_exhausted"))) {
        WaitDecision::Finished(result) => {
            assert!(!result.ok);
            assert_eq!(result.state, "BLOCKED");
                assert_eq!(result.reason, "blocked_replan_exhausted");
        }
        other => panic!("unexpected decision: {other:?}"),
    }
}

#[test]
fn recoverable_obstacle_does_not_end_the_wait_after_confirmation_window() {
    let mut waiter = GoalWaiter::new("point1", "point1-new", 3000);
    assert!(matches!(
        waiter.observe(1100, Some(&snapshot(Some("point1-new"), "BLOCKED", "collision_ahead"))),
        WaitDecision::Continue
    ));
    assert!(matches!(
        waiter.observe(1800, Some(&snapshot(Some("point1-new"), "BLOCKED", "collision_ahead"))),
        WaitDecision::Continue
    ));
}

#[test]
fn final_blockage_ends_the_wait_after_confirmation_window() {
    let mut waiter = GoalWaiter::new("point1", "point1-new", 3000);
    assert!(matches!(
        waiter.observe(1100, Some(&snapshot(Some("point1-new"), "BLOCKED", "blocked_replan_exhausted"))),
        WaitDecision::Continue
    ));
    assert!(matches!(
        waiter.observe(1800, Some(&snapshot(Some("point1-new"), "BLOCKED", "blocked_replan_exhausted"))),
        WaitDecision::Finished(_)
    ));
}
