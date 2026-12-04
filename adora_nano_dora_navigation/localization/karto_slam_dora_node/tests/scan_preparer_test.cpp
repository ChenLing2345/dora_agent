#include "karto_dora/scan_preparer.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

int main()
{
  karto_dora::OdometryBuffer odometry(3.0);
  odometry.Push({9.9, {0.0, 0.0, 0.0}});
  odometry.Push({10.1, {0.0, 0.0, 0.0}});

  karto_dora::LaserScan scan;
  scan.start_stamp = 10.0;
  scan.end_stamp = 10.1;
  scan.angle_min = 0.0;
  scan.angle_max = 2.0 * M_PI - 2.0 * M_PI / 450.0;
  scan.angle_increment = 2.0 * M_PI / 450.0;
  scan.scan_time = 0.1;
  scan.time_increment = 0.1 / 450.0;
  scan.range_min = 0.1;
  scan.range_max = 12.0;
  scan.ranges.assign(450, 0.0);
  scan.ranges.at(0) = 1.0;

  const auto prepared = karto_dora::PrepareFixedBeamScan(
      scan, odometry, {0.09, 0.06, 0.0}, 450);
  assert(prepared.ok());
  assert(prepared.scan.ranges.size() == 450);
  assert(std::isfinite(prepared.scan.ranges.at(0)));
  assert(!std::isfinite(prepared.scan.ranges.at(1)));
  assert(!std::isfinite(prepared.scan.ranges.at(449)));
  assert(prepared.stamp == 10.0);
  assert(prepared.base_pose.x == 0.0 && prepared.base_pose.y == 0.0);
  assert(prepared.base_points.size() == 1);
  assert(std::abs(prepared.base_points.at(0).x - 1.09) < 1e-9);
  assert(std::abs(prepared.base_points.at(0).y - 0.06) < 1e-9);

  scan.ranges.pop_back();
  const auto wrong_count = karto_dora::PrepareFixedBeamScan(
      scan, odometry, {0.09, 0.06, 0.0}, 450);
  assert(!wrong_count.ok());
  assert(wrong_count.drop_reason == "unexpected_beam_count");

  scan.ranges.assign(255, 1.0);
  scan.angle_min = -95.0 * M_PI / 180.0;
  scan.angle_increment = 204.0 * M_PI / 180.0 / 255.0;
  scan.angle_max = scan.angle_min + 254.0 * scan.angle_increment;
  const auto limited_fov = karto_dora::PrepareFixedBeamScan(
      scan, odometry, {0.14, 0.0, 0.0}, 255);
  assert(limited_fov.ok());
  assert(!karto_dora::IsFullCircleScan(limited_fov.scan));
  assert(std::abs(karto_dora::KartoMaximumAngle(limited_fov.scan) -
                  limited_fov.scan.angle_max) < 1e-12);

  scan.ranges.assign(450, 1.0);
  scan.angle_min = 0.0;
  scan.angle_increment = 2.0 * M_PI / 450.0;
  scan.angle_max = scan.angle_min + 449.0 * scan.angle_increment;
  assert(karto_dora::IsFullCircleScan(scan));
  assert(std::abs(karto_dora::KartoMaximumAngle(scan) -
                  (scan.angle_min + 450.0 * scan.angle_increment)) < 1e-12);

  karto_dora::LaserScan isolated;
  isolated.start_stamp = 10.0;
  isolated.end_stamp = 10.1;
  isolated.angle_min = -0.02;
  isolated.angle_increment = 0.01;
  isolated.angle_max = 0.02;
  isolated.range_min = 0.1;
  isolated.range_max = 12.0;
  isolated.ranges = {2.0, 2.0, 5.0, 2.0, 2.0};
  const auto isolated_result = karto_dora::PrepareFixedBeamScan(
      isolated, odometry, {0.0, 0.0, 0.0}, 5);
  assert(isolated_result.ok());
  assert(!std::isfinite(isolated_result.scan.ranges.at(2)));
  assert(isolated_result.base_points.size() == 4);

  isolated.ranges = {2.0, 2.0, 5.0, 5.0, 5.0};
  const auto real_edge = karto_dora::PrepareFixedBeamScan(
      isolated, odometry, {0.0, 0.0, 0.0}, 5);
  assert(real_edge.ok());
  assert(std::isfinite(real_edge.scan.ranges.at(2)));
  assert(real_edge.base_points.size() == 5);
  std::cout << "scan_preparer_test PASS\n";
}
