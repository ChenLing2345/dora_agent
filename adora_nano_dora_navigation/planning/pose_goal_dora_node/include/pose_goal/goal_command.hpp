#pragma once

#include <optional>
#include <string>
#include <string_view>

namespace pose_goal {

struct GoalCommand {
  std::string id;
  double x{0.0};
  double y{0.0};
  double yaw{0.0};

  bool SameTarget(const GoalCommand &other) const;
};

class DynamicGoalState {
 public:
  bool accept(const GoalCommand &command);
  void cancel();
  bool has_goal() const;
  const GoalCommand *goal() const;

 private:
  std::optional<GoalCommand> active_goal_;
};

std::optional<GoalCommand> ParseGoalCommand(std::string_view payload);
bool ShouldEmitGoal(bool dynamic_only, bool has_dynamic_goal);

}  // namespace pose_goal
