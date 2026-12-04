#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cctype>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace tmini
{

constexpr double kPi = 3.14159265358979323846;

struct ScanPoint
{
  double angle_rad{0.0};
  double range_m{0.0};
  double intensity{0.0};
};

struct AngleWindow
{
  double min_deg{0.0};
  double max_deg{0.0};
};

struct ScanOptions
{
  std::string frame_id{"lidar"};
  int seq{0};
  double angle_min_deg{0.0};
  double angle_max_deg{360.0};
  double range_min{0.05};
  double range_max{12.0};
  bool clockwise{false};
  std::vector<AngleWindow> mask_windows;
  double scan_time_s{0.0};
  int target_count{450};
  double rotation_speed_hz{0.0};
};

inline double NormalizeDegrees(double angle_deg)
{
  angle_deg = std::fmod(angle_deg, 360.0);
  if (angle_deg < 0.0)
  {
    angle_deg += 360.0;
  }
  return angle_deg;
}

inline double DegToRad(double degrees)
{
  return degrees * kPi / 180.0;
}

inline std::string Trim(std::string value)
{
  value.erase(value.begin(), std::find_if(value.begin(), value.end(),
    [](unsigned char ch) { return !std::isspace(ch); }));
  value.erase(std::find_if(value.rbegin(), value.rend(),
    [](unsigned char ch) { return !std::isspace(ch); }).base(), value.end());
  return value;
}

inline std::vector<AngleWindow> ParseAngleWindows(const std::string &configuration)
{
  std::vector<AngleWindow> windows;
  size_t begin = 0;
  while (begin <= configuration.size())
  {
    const size_t end = configuration.find(',', begin);
    const std::string token = Trim(configuration.substr(
      begin, end == std::string::npos ? std::string::npos : end - begin));
    if (!token.empty())
    {
      const size_t separator = token.find('-');
      if (separator == std::string::npos || token.find('-', separator + 1) != std::string::npos)
      {
        throw std::invalid_argument("invalid lidar mask angle window: " + token);
      }
      const double min_deg = std::stod(Trim(token.substr(0, separator)));
      const double max_deg = std::stod(Trim(token.substr(separator + 1)));
      if (!std::isfinite(min_deg) || !std::isfinite(max_deg) ||
          min_deg < 0.0 || min_deg > 360.0 || max_deg < 0.0 || max_deg > 360.0)
      {
        throw std::invalid_argument("lidar mask angles must be within [0, 360]: " + token);
      }
      windows.push_back({NormalizeDegrees(min_deg), NormalizeDegrees(max_deg)});
    }
    if (end == std::string::npos)
    {
      break;
    }
    begin = end + 1;
  }
  return windows;
}

inline bool InAngleWindow(double angle_deg, double min_deg, double max_deg)
{
  if (min_deg <= max_deg)
  {
    return angle_deg >= min_deg && angle_deg <= max_deg;
  }
  return angle_deg >= min_deg || angle_deg <= max_deg;
}

inline bool IsAngleMasked(double angle_deg, const std::vector<AngleWindow> &windows)
{
  const double normalized = NormalizeDegrees(angle_deg);
  for (const auto &window : windows)
  {
    if (InAngleWindow(normalized, window.min_deg, window.max_deg))
    {
      return true;
    }
  }
  return false;
}

inline double PublishedStartAngleDegrees(double angle_min_deg, double angle_max_deg)
{
  if (angle_max_deg < angle_min_deg && angle_min_deg > 180.0)
  {
    return angle_min_deg - 360.0;
  }
  return angle_min_deg;
}

inline nlohmann::json HeaderJson(
  const std::string &frame_id,
  int seq,
  const std::chrono::system_clock::time_point &stamp)
{
  const auto secs = std::chrono::duration_cast<std::chrono::seconds>(stamp.time_since_epoch());
  const auto nanos = std::chrono::duration_cast<std::chrono::nanoseconds>(stamp.time_since_epoch() - secs);
  return {
    {"frame_id", frame_id},
    {"seq", seq},
    {"stamp", {{"sec", secs.count()}, {"nanosec", nanos.count()}}}
  };
}

inline nlohmann::json BuildLaserScanJson(
  const std::vector<ScanPoint> &points,
  const ScanOptions &options,
  const std::chrono::system_clock::time_point &stamp)
{
  const int target_count = std::max(2, options.target_count);
  std::vector<double> ranges(static_cast<size_t>(target_count), 0.0);
  std::vector<double> intensities(static_cast<size_t>(target_count), 0.0);
  std::vector<double> best_error(static_cast<size_t>(target_count),
                                 std::numeric_limits<double>::infinity());
  const double span_deg = options.angle_max_deg >= options.angle_min_deg
    ? options.angle_max_deg - options.angle_min_deg
    : (360.0 - options.angle_min_deg) + options.angle_max_deg;
  if (!(span_deg > 0.0 && span_deg <= 360.0))
  {
    throw std::invalid_argument("configured scan angle span must be within (0, 360]");
  }
  const double increment_deg = span_deg / static_cast<double>(target_count);

  for (const auto &point : points)
  {
    double angle_deg = NormalizeDegrees(point.angle_rad * 180.0 / kPi);
    // Preserve the existing MS200 environment-variable semantics.
    if (!options.clockwise)
    {
      angle_deg = NormalizeDegrees(360.0 - angle_deg);
    }
    if (!InAngleWindow(angle_deg, options.angle_min_deg, options.angle_max_deg) ||
        IsAngleMasked(angle_deg, options.mask_windows))
    {
      continue;
    }

    double relative_deg = angle_deg - options.angle_min_deg;
    if (relative_deg < 0.0)
    {
      relative_deg += 360.0;
    }
    int index = static_cast<int>(std::llround(relative_deg / increment_deg));
    index %= target_count;
    const double error = std::abs(relative_deg - static_cast<double>(index) * increment_deg);
    if (error >= best_error[static_cast<size_t>(index)])
    {
      continue;
    }
    best_error[static_cast<size_t>(index)] = error;
    if (point.range_m >= options.range_min && point.range_m <= options.range_max)
    {
      ranges[static_cast<size_t>(index)] = point.range_m;
      intensities[static_cast<size_t>(index)] = point.intensity;
    }
  }

  const double angle_increment = DegToRad(span_deg) / static_cast<double>(target_count);
  const double published_start = PublishedStartAngleDegrees(
    options.angle_min_deg, options.angle_max_deg);
  nlohmann::json msg;
  msg["header"] = HeaderJson(options.frame_id, options.seq, stamp);
  msg["angle_min"] = DegToRad(published_start);
  msg["angle_max"] = DegToRad(published_start) +
                     angle_increment * static_cast<double>(target_count - 1);
  msg["angle_increment"] = angle_increment;
  msg["scan_time"] = options.scan_time_s;
  msg["time_increment"] = options.scan_time_s / static_cast<double>(target_count);
  msg["range_min"] = options.range_min;
  msg["range_max"] = options.range_max;
  msg["ranges"] = ranges;
  msg["intensities"] = intensities;
  msg["point_count"] = target_count;
  msg["raw_point_count"] = points.size();
  msg["rotation_speed_hz"] = options.rotation_speed_hz;
  return msg;
}

} // namespace tmini
