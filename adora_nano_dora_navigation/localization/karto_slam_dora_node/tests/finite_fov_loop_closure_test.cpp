#include "karto_dora/karto_mapper.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <vector>

namespace {

constexpr std::size_t kBeamCount = 255;
constexpr double kAngleMin = -95.0 * M_PI / 180.0;
constexpr double kAngleIncrement = 0.8 * M_PI / 180.0;
constexpr double kRoomHalfWidth = 2.75;
constexpr double kRoomHalfHeight = 1.50;

karto_dora::PreparedScan MakeScan(const karto_dora::Pose2d &truth,
                                  const karto_dora::Pose2d &odometry,
                                  double stamp)
{
  constexpr double lidar_x = 0.14;
  karto_dora::PreparedScan scan;
  scan.stamp = stamp;
  scan.base_pose = odometry;
  scan.scan.start_stamp = stamp;
  scan.scan.range_min = 0.10;
  scan.scan.range_max = 12.0;
  scan.scan.angle_min = kAngleMin;
  scan.scan.angle_increment = kAngleIncrement;
  scan.scan.angle_max = kAngleMin + (kBeamCount - 1) * kAngleIncrement;

  const double c = std::cos(truth.yaw);
  const double s = std::sin(truth.yaw);
  const double laser_x = truth.x + c * lidar_x;
  const double laser_y = truth.y + s * lidar_x;
  for (std::size_t beam = 0; beam < kBeamCount; ++beam) {
    const double local_angle = kAngleMin + beam * kAngleIncrement;
    const double world_angle = truth.yaw + local_angle;
    const double dx = std::cos(world_angle);
    const double dy = std::sin(world_angle);
    double range = std::numeric_limits<double>::infinity();
    if (dx > 1e-10) range = std::min(range, (kRoomHalfWidth - laser_x) / dx);
    if (dx < -1e-10) range = std::min(range, (-kRoomHalfWidth - laser_x) / dx);
    if (dy > 1e-10) range = std::min(range, (kRoomHalfHeight - laser_y) / dy);
    if (dy < -1e-10) range = std::min(range, (-kRoomHalfHeight - laser_y) / dy);
    assert(std::isfinite(range) && range > scan.scan.range_min);
    scan.scan.ranges.push_back(range);
    scan.base_points.push_back(
        {lidar_x + range * std::cos(local_angle),
         range * std::sin(local_angle)});
  }
  return scan;
}

void AppendLine(std::vector<karto_dora::Pose2d> &route,
                double x0, double y0, double x1, double y1,
                double yaw, int count)
{
  for (int step = route.empty() ? 0 : 1; step <= count; ++step) {
    const double t = static_cast<double>(step) / count;
    route.push_back({x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, yaw});
  }
}

}  // namespace

int main()
{
  auto config = karto_dora::SlamConfig::ReferenceDefaults();
  config.expected_laser_beams = kBeamCount;
  config.lidar_extrinsic = {0.14, 0.0, 0.0};
  config.scan_buffer_size = 10;
  config.loop_match_minimum_chain_size = 10;
  config.loop_match_minimum_response_coarse = 0.35;
  config.loop_match_minimum_response_fine = 0.45;
  config.distance_variance_penalty = 0.20;
  config.angle_variance_penalty = 0.174533;
  config.minimum_distance_penalty = 0.10;
  config.minimum_angle_penalty = 0.10;

  std::vector<karto_dora::Pose2d> truth;
  AppendLine(truth, -2.0, -0.9, 2.0, -0.9, 0.0, 40);
  AppendLine(truth, 2.0, -0.9, 2.0, 0.9, M_PI_2, 18);
  AppendLine(truth, 2.0, 0.9, -2.0, 0.9, M_PI, 40);
  AppendLine(truth, -2.0, 0.9, -2.0, -0.9, -M_PI_2, 18);
  // Re-observe the starting wall with the same heading as at launch.
  AppendLine(truth, -2.0, -0.9, -1.5, -0.9, 0.0, 8);

  karto_dora::KartoMapper mapper(config);
  for (std::size_t index = 0; index < truth.size(); ++index) {
    const double progress = static_cast<double>(index) / (truth.size() - 1);
    auto odometry = truth[index];
    odometry.x += 0.12 * progress;
    odometry.y -= 0.08 * progress;
    odometry.yaw += 5.0 * M_PI / 180.0 * progress;
    const auto result = mapper.Process(
        MakeScan(truth[index], odometry, 10.0 + 0.1 * index));
    assert(result.accepted);
  }

  const auto snapshot = mapper.Snapshot();
  std::cerr << "finite-FOV diagnostics: candidates="
            << snapshot.loop_candidate_checks << " fine="
            << snapshot.loop_fine_checks << " rejected="
            << snapshot.loop_rejections << " loops="
            << snapshot.loop_closures << " solver_iterations="
            << snapshot.solver.iterations << " residuals="
            << snapshot.solver.residual_blocks << " usable="
            << snapshot.solver.usable << " cost="
            << snapshot.solver.initial_cost << "->"
            << snapshot.solver.final_cost << " summary="
            << snapshot.solver.summary << '\n';
  const bool native_loop_validated = snapshot.loop_candidate_checks > 0 &&
                                     snapshot.loop_fine_checks > 0;
  const bool bounded_loop_count = snapshot.loop_closures >= 1 &&
      snapshot.loop_closures <= std::max<std::size_t>(4, snapshot.nodes.size() / 10);
  if (!native_loop_validated || !bounded_loop_count ||
      snapshot.solver.iterations < 1) {
    std::cerr << "FAIL: finite-FOV route did not produce a bounded, natively "
                 "validated loop closure\n";
    return 1;
  }
  if (snapshot.solver.rejected_loop_constraints != 0) {
    std::cerr << "FAIL: valid finite-FOV loop was rejected after optimization\n";
    return 1;
  }
  std::cout << "finite_fov_loop_closure_test PASS\n";
}
