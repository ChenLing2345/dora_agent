#pragma once

#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace obstacle_memory {

struct Point2D {
  double x{0.0};
  double y{0.0};
};

struct Pose2D {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

inline Point2D toWorld(const Point2D &point, const Pose2D &pose) {
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  return {pose.x + c * point.x - s * point.y,
          pose.y + s * point.x + c * point.y};
}

inline Point2D toLocal(const Point2D &point, const Pose2D &pose) {
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  const double dx = point.x - pose.x;
  const double dy = point.y - pose.y;
  return {c * dx + s * dy, -s * dx + c * dy};
}

class TimedObstacleMemory {
 public:
  TimedObstacleMemory(double resolution, std::int64_t retention_ms)
      : resolution_(resolution > 0.0 ? resolution : 0.05),
        retention_ms_(retention_ms > 0 ? retention_ms : 10000) {}

  void observe(const std::vector<Point2D> &points, std::int64_t now_ms) {
    for (const auto &point : points) {
      const int x = static_cast<int>(std::floor(point.x / resolution_));
      const int y = static_cast<int>(std::floor(point.y / resolution_));
      cells_[key(x, y)] = Entry{(x + 0.5) * resolution_,
                                (y + 0.5) * resolution_, now_ms};
    }
    prune(now_ms);
  }

  void prune(std::int64_t now_ms) {
    for (auto it = cells_.begin(); it != cells_.end();) {
      if (now_ms - it->second.last_seen_ms > retention_ms_) {
        it = cells_.erase(it);
      } else {
        ++it;
      }
    }
  }

  std::vector<Point2D> active(std::int64_t now_ms) const {
    std::vector<Point2D> points;
    points.reserve(cells_.size());
    for (const auto &item : cells_) {
      if (now_ms - item.second.last_seen_ms <= retention_ms_) {
        points.push_back({item.second.x, item.second.y});
      }
    }
    return points;
  }

 private:
  struct Entry {
    double x;
    double y;
    std::int64_t last_seen_ms;
  };

  static std::int64_t key(int x, int y) {
    const auto packed =
        (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 32) |
        static_cast<std::uint32_t>(y);
    return static_cast<std::int64_t>(packed);
  }

  double resolution_;
  std::int64_t retention_ms_;
  std::unordered_map<std::int64_t, Entry> cells_;
};

}  // namespace obstacle_memory
