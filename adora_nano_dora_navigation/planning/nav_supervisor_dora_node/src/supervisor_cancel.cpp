#include "supervisor_cancel.hpp"

void SupervisorCancelLatch::cancel(const std::string &cancel_id) {
  cancelled_ = true;
  cancel_id_ = cancel_id;
}

bool SupervisorCancelLatch::observeGoal(const std::string &goal_id) {
  if (goal_id.empty() || goal_id == goal_id_) {
    return false;
  }
  goal_id_ = goal_id;
  cancelled_ = false;
  cancel_id_.clear();
  return true;
}

bool SupervisorCancelLatch::cancelled() const { return cancelled_; }

const std::string &SupervisorCancelLatch::cancelId() const { return cancel_id_; }

const std::string &SupervisorCancelLatch::goalId() const { return goal_id_; }
