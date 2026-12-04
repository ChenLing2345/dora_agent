#include "scan_contract.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <set>
#include <string>
#include <vector>

namespace
{

constexpr double kPi = 3.14159265358979323846;

void Require(bool condition, const std::string &message)
{
  if (!condition)
  {
    std::cerr << message << '\n';
    std::exit(1);
  }
}

bool Near(double left, double right, double tolerance = 1e-9)
{
  return std::abs(left - right) <= tolerance;
}

} // namespace

int main()
{
  tmini::ScanOptions options;
  options.frame_id = "lidar";
  options.seq = 7;
  options.angle_min_deg = 0.0;
  options.angle_max_deg = 360.0;
  options.range_min = 0.05;
  options.range_max = 12.0;
  options.clockwise = true;
  options.target_count = 4;
  options.scan_time_s = 0.1;
  options.rotation_speed_hz = 10.0;

  const std::vector<tmini::ScanPoint> points = {
    {0.0, 1.25, 11.0},
    {kPi / 2.0, 0.01, 22.0},
    {kPi, 13.0, 33.0},
    {-kPi / 2.0, 2.5, 44.0},
  };
  const auto stamp = std::chrono::system_clock::time_point(std::chrono::seconds(123));
  const auto msg = tmini::BuildLaserScanJson(points, options, stamp);

  const std::set<std::string> required_keys = {
    "header", "angle_min", "angle_max", "angle_increment", "scan_time",
    "time_increment", "range_min", "range_max", "ranges", "intensities",
    "point_count", "raw_point_count", "rotation_speed_hz"
  };
  std::set<std::string> actual_keys;
  for (auto it = msg.begin(); it != msg.end(); ++it)
  {
    actual_keys.insert(it.key());
  }
  Require(actual_keys == required_keys, "LaserScan JSON key set changed");
  Require(msg["header"]["frame_id"] == "lidar", "frame_id mismatch");
  Require(msg["header"]["seq"] == 7, "sequence mismatch");
  Require(msg["header"]["stamp"]["sec"] == 123, "timestamp seconds mismatch");
  Require(msg["ranges"].size() == 4 && msg["intensities"].size() == 4,
          "fixed bin count mismatch");
  Require(Near(msg["ranges"][0], 1.25), "valid metre range missing");
  Require(Near(msg["ranges"][1], 0.0), "below-min range must be zero");
  Require(Near(msg["ranges"][2], 0.0), "above-max range must be zero");
  Require(Near(msg["ranges"][3], 2.5), "negative SDK angle was not normalized");
  Require(Near(msg["intensities"][3], 44.0), "intensity mismatch");
  Require(Near(msg["angle_min"], 0.0), "angle_min must be radians");
  Require(Near(msg["angle_increment"], kPi / 2.0), "angle increment mismatch");
  Require(Near(msg["time_increment"], 0.025), "time increment mismatch");
  Require(msg["point_count"] == 4 && msg["raw_point_count"] == 4,
          "point metadata mismatch");

  options.mask_windows = tmini::ParseAngleWindows("80-100");
  const auto masked = tmini::BuildLaserScanJson(points, options, stamp);
  Require(Near(masked["ranges"][1], 0.0), "masked angle must remain empty");

  options.mask_windows.clear();
  options.clockwise = false;
  const auto clockwise = tmini::BuildLaserScanJson(
    {{kPi / 2.0, 3.0, 55.0}}, options, stamp);
  Require(Near(clockwise["ranges"][3], 3.0), "legacy CLOCKWISE=false reversal mismatch");

  options.clockwise = true;
  options.angle_min_deg = 265.0;
  options.angle_max_deg = 109.0;
  options.target_count = 4;
  const auto wrapped = tmini::BuildLaserScanJson(
    {{-kPi / 2.0, 4.0, 66.0}, {0.0, 5.0, 77.0}}, options, stamp);
  Require(Near(wrapped["angle_min"], -95.0 * kPi / 180.0),
          "wrapped published start angle mismatch");
  Require(wrapped["ranges"].size() == 4, "wrapped window bin count mismatch");

  std::cout << "scan_contract_test PASS\n";
  return 0;
}
