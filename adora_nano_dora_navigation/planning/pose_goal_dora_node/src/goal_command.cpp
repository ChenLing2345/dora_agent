#include "pose_goal/goal_command.hpp"

#include <cmath>
#include <nlohmann/json.hpp>

namespace pose_goal {
namespace {

constexpr double kSameTargetTolerance = 1e-9;

bool Near(double a, double b) {
  return std::abs(a - b) <= kSameTargetTolerance;
}

}  // namespace

bool GoalCommand::SameTarget(const GoalCommand &other) const {
  return id == other.id && Near(x, other.x) && Near(y, other.y) &&
         Near(yaw, other.yaw);
}

bool DynamicGoalState::accept(const GoalCommand &command) {
  if (active_goal_ && active_goal_->SameTarget(command)) {
    return false;
  }
  active_goal_ = command;
  return true;
}

void DynamicGoalState::cancel() { active_goal_.reset(); }

bool DynamicGoalState::has_goal() const { return active_goal_.has_value(); }

const GoalCommand *DynamicGoalState::goal() const {
  return active_goal_ ? &*active_goal_ : nullptr;
}

std::optional<GoalCommand> ParseGoalCommand(std::string_view payload) {
  try {
    const auto value = nlohmann::json::parse(payload);
    if (!value.is_object() || !value.contains("id") || !value.contains("x") ||
        !value.contains("y") || !value.contains("yaw") ||
        !value.at("id").is_string() || !value.at("x").is_number() ||
        !value.at("y").is_number() || !value.at("yaw").is_number()) {
      return std::nullopt;
    }

    GoalCommand command;
    command.id = value.at("id").get<std::string>();
    command.x = value.at("x").get<double>();
    command.y = value.at("y").get<double>();
    command.yaw = value.at("yaw").get<double>();
    if (command.id.empty() || !std::isfinite(command.x) ||
        !std::isfinite(command.y) || !std::isfinite(command.yaw)) {
      return std::nullopt;
    }
    return command;
  } catch (...) {
    return std::nullopt;
  }
}

bool ShouldEmitGoal(bool dynamic_only, bool has_dynamic_goal) {
  return !dynamic_only || has_dynamic_goal;
}

}  // namespace pose_goal
