#include "karto_dora/localization_pose_fusion.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

void RequireNear(double actual, double expected, double tolerance,
                 const char *message) {
  if (std::abs(actual - expected) > tolerance) {
    std::cerr << "FAIL: " << message << " actual=" << actual
              << " expected=" << expected << '\n';
    std::exit(1);
  }
}

}  // namespace

int main() {
  using karto_dora::Pose2d;
  const double degree = M_PI / 180.0;

  const Pose2d odom_prediction{2.0368, 0.3585, -88.37 * degree};
  const Pose2d laser_match{2.0363, 0.4061, -77.80 * degree};

  const auto rotating = karto_dora::FuseLocalizationPose(
      odom_prediction, laser_match, true, 1.0, 0.70, 5.0 * degree);
  RequireNear(rotating.yaw, odom_prediction.yaw + 5.0 * degree, 1e-12,
              "rotation did not accept the bounded laser yaw correction");
  RequireNear(rotating.x, laser_match.x, 1e-12,
              "accepted laser x correction was discarded");
  RequireNear(rotating.y, laser_match.y, 1e-12,
              "accepted laser y correction was discarded");

  const auto translating = karto_dora::FuseLocalizationPose(
      odom_prediction, laser_match, false, 1.0, 0.70, 5.0 * degree);
  RequireNear(translating.yaw, odom_prediction.yaw + 3.5 * degree,
              1e-12, "translation yaw correction was not laser weighted");

  const Pose2d wrapped_prediction{0.0, 0.0, 179.5 * degree};
  const Pose2d wrapped_laser{0.0, 0.0, -179.5 * degree};
  const auto wrapped = karto_dora::FuseLocalizationPose(
      wrapped_prediction, wrapped_laser, false, 1.0, 0.70, 5.0 * degree);
  RequireNear(std::atan2(std::sin(wrapped.yaw), std::cos(wrapped.yaw)),
              -179.8 * degree, 1e-12,
              "wrapped yaw innovation used the long direction");

  std::cout << "localization_pose_fusion_test PASS\n";
}
