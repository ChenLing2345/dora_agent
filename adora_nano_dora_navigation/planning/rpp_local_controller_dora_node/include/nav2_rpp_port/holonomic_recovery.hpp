#pragma once

#include "nav2_rpp_port/costmap.hpp"
#include <cstdint>
#include <string>

namespace nav2_rpp_port {

struct RecoveryConfig {
  double step_m{0.12};
  double speed_mps{0.025};
  double minimum_clearance_gain_m{0.025};
  int max_attempts{3};
  int max_step_ms{8000};
};

struct RecoveryResult {
  bool active{false};
  Twist2D command{};
  std::string reason{""};
  int attempts{0};
};

bool RotationSweepClear(const RollingCostmap &rectangular_costmap,
                        double heading_error);

class RotationRecoveryGate {
 public:
  explicit RotationRecoveryGate(int64_t delay_ms) : delay_ms_(delay_ms) {}
  bool update(const std::string &reason, int64_t now_ms);
  void reset() { blocked_since_ms_ = 0; }

 private:
  int64_t delay_ms_{1500};
  int64_t blocked_since_ms_{0};
};

// A short, bounded body translation when normal path following cannot move.
// Every candidate and every subsequent command is checked against the real
// rectangular footprint and the latest retained laser obstacles.
class HolonomicRecovery {
 public:
  explicit HolonomicRecovery(RecoveryConfig config);
  void reset();
  RecoveryResult compute(const Pose2D &pose, int64_t now_ms,
                         const RollingCostmap &circular_costmap,
                         const RollingCostmap &rectangular_costmap);
  bool active() const { return active_; }
  int attempts() const { return attempts_; }

 private:
  RecoveryConfig config_;
  bool active_{false};
  int attempts_{0};
  int64_t started_ms_{0};
  Pose2D target_{};
};

}  // namespace nav2_rpp_port
