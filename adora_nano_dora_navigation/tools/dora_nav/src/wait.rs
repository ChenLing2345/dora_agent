use crate::NavigationSnapshot;
use serde::Serialize;

#[derive(Clone, Debug, Serialize)]
pub struct WaitResult {
    pub ok: bool,
    pub waypoint: String,
    pub goal_id: String,
    pub state: String,
    pub reason: String,
}

#[derive(Debug)]
pub enum WaitDecision {
    Continue,
    Finished(WaitResult),
    CancelAndFinish(WaitResult),
}

pub struct GoalWaiter {
    waypoint: String,
    goal_id: String,
    deadline_unix_ms: i64,
    pending_failure: Option<PendingFailure>,
}

struct PendingFailure {
    state: String,
    reason: String,
    first_seen_unix_ms: i64,
}

const FAILURE_CONFIRMATION_MS: i64 = 500;

impl GoalWaiter {
    pub fn new(waypoint: impl Into<String>, goal_id: impl Into<String>, deadline_unix_ms: i64) -> Self {
        Self {
            waypoint: waypoint.into(),
            goal_id: goal_id.into(),
            deadline_unix_ms,
            pending_failure: None,
        }
    }

    pub fn observe(&mut self, now_unix_ms: i64, snapshot: Option<&NavigationSnapshot>) -> WaitDecision {
        if now_unix_ms >= self.deadline_unix_ms {
            return WaitDecision::CancelAndFinish(self.result(false, "WAIT_TIMEOUT", "client_wait_timeout"));
        }
        let Some(status) = snapshot.map(|value| &value.navigation) else {
            return WaitDecision::Continue;
        };
        if status.goal_id.as_deref() != Some(self.goal_id.as_str()) {
            self.pending_failure = None;
            return WaitDecision::Continue;
        }
        match status.state.as_str() {
            "REACHED" => {
                self.pending_failure = None;
                WaitDecision::Finished(self.result(true, &status.state, &status.reason))
            }
            "BLOCKED" | "TIMEOUT" | "LOCALIZATION_LOST" | "CANCELLED" => {
                if status.state == "BLOCKED"
                    && matches!(
                        status.reason.as_str(),
                        "collision_ahead" | "rotation_blocked" | "no_global_path"
                    )
                {
                    self.pending_failure = None;
                    return WaitDecision::Continue;
                }
                let confirmed = self.pending_failure.as_ref().is_some_and(|pending| {
                    pending.state == status.state
                        && pending.reason == status.reason
                        && now_unix_ms - pending.first_seen_unix_ms >= FAILURE_CONFIRMATION_MS
                });
                if confirmed {
                    return WaitDecision::Finished(
                        self.result(false, &status.state, &status.reason),
                    );
                }
                let same_failure = self.pending_failure.as_ref().is_some_and(|pending| {
                    pending.state == status.state && pending.reason == status.reason
                });
                if !same_failure {
                    self.pending_failure = Some(PendingFailure {
                        state: status.state.clone(),
                        reason: status.reason.clone(),
                        first_seen_unix_ms: now_unix_ms,
                    });
                }
                WaitDecision::Continue
            }
            _ => {
                self.pending_failure = None;
                WaitDecision::Continue
            }
        }
    }

    fn result(&self, ok: bool, state: &str, reason: &str) -> WaitResult {
        WaitResult {
            ok,
            waypoint: self.waypoint.clone(),
            goal_id: self.goal_id.clone(),
            state: state.to_owned(),
            reason: reason.to_owned(),
        }
    }
}
