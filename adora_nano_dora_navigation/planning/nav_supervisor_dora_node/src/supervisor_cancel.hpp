#pragma once

#include <string>

class SupervisorCancelLatch {
 public:
  void cancel(const std::string &cancel_id);
  bool observeGoal(const std::string &goal_id);
  bool cancelled() const;
  const std::string &cancelId() const;
  const std::string &goalId() const;

 private:
  bool cancelled_{false};
  std::string cancel_id_;
  std::string goal_id_;
};
