#pragma once

#include "nav2_rpp_port/types.hpp"
#include <string>
#include <vector>

namespace nav2_rpp_port {

struct TerminalPoseConfig {
  double goal_tolerance{0.05};
  double alignment_release_tolerance{0.04};
  double yaw_tolerance{0.035};
  double approach_radius{0.15};
  // For a tight workstation, face the final yaw while there is still room to
  // rotate; normal path following resumes until the terminal approach radius.
  double prealign_radius{0.0};
  double prealign_yaw_tolerance{0.10};
  double prealign_release_yaw{0.22};
  double bearing_tolerance{0.35};
  double linear_speed{0.012};
  double max_angular_speed{0.15};
  double angular_gain{1.2};
  double collision_horizon{2.0};
  double collision_dt{0.05};
  double collision_radius{0.18};
  double footprint_half_length{0.0};
  double footprint_half_width{0.0};
  double safety_margin{0.0};
  bool use_circular_footprint{false};
  // A tight station may retain the circular envelope for translation while
  // checking only its final yaw sweep against the measured body rectangle.
  bool rotation_use_rectangular_footprint{false};
};

struct TerminalPoseResult {
  bool active{false};
  bool valid{false};
  bool reached{false};
  bool blocked_rotation{false};
  Twist2D command{};
  std::string mode{"INACTIVE"};
  std::string reason{"outside_terminal_radius"};
};

class TerminalPoseController {
 public:
  explicit TerminalPoseController(TerminalPoseConfig config);
  void reset() noexcept;
  TerminalPoseResult compute(const Pose2D &current, const Pose2D &goal,
                             const std::vector<ObstaclePoint> &obstacles);

 private:
  bool hasMinimumClearance(const Trajectory &trajectory,
                           const std::vector<ObstaclePoint> &obstacles,
                           bool rotating) const;
  TerminalPoseConfig config_;
  bool final_yaw_alignment_latched_{false};
  bool prealigned_{false};
};

}  // namespace nav2_rpp_port
