#include "karto_dora/karto_mapper.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

void Require(bool condition, const char *message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    std::exit(1);
  }
}

karto_dora::PoseGraphArchive LargeMaskedArchive() {
  constexpr std::size_t kBeamCount = 450;
  constexpr std::size_t kScanCount = 516;
  const double increment = 2.0 * M_PI / static_cast<double>(kBeamCount);

  karto_dora::PoseGraphArchive archive;
  archive.source_tag = "localization-restore-performance";
  archive.laser.range_min = 0.1;
  archive.laser.range_max = 12.0;
  archive.laser.angle_min = 0.0;
  archive.laser.angle_increment = increment;
  archive.laser.angle_max = increment * static_cast<double>(kBeamCount - 1);
  archive.laser.extrinsic_x = 0.14;

  for (std::size_t scan_index = 0; scan_index < kScanCount; ++scan_index) {
    karto_dora::ScanArchive scan;
    scan.id = static_cast<std::int64_t>(scan_index);
    scan.stamp = static_cast<double>(scan_index) * 0.1;
    const std::size_t phase = scan_index % 100;
    const double edge_t = static_cast<double>(phase % 25) / 25.0;
    if (phase < 25) {
      scan.odometric_pose = {4.0 * edge_t, 0.0, 0.0};
    } else if (phase < 50) {
      scan.odometric_pose = {4.0, 2.0 * edge_t, M_PI_2};
    } else if (phase < 75) {
      scan.odometric_pose = {4.0 * (1.0 - edge_t), 2.0, M_PI};
    } else {
      scan.odometric_pose = {0.0, 2.0 * (1.0 - edge_t), -M_PI_2};
    }
    scan.optimized_pose = scan.odometric_pose;
    for (std::size_t beam = 0; beam < kBeamCount; ++beam) {
      const double degrees = static_cast<double>(beam) * 360.0 /
                             static_cast<double>(kBeamCount);
      if (degrees >= 106.0 && degrees <= 275.0) continue;
      const double angle = static_cast<double>(beam) * increment;
      const double range = 2.0 + 0.1 * std::sin(angle * 3.0);
      scan.points.push_back(
          {0.14 + range * std::cos(angle), range * std::sin(angle)});
    }
    archive.scans.push_back(std::move(scan));
  }
  return archive;
}

karto_dora::PreparedScan CurrentMaskedScan() {
  constexpr std::size_t kBeamCount = 450;
  const double increment = 2.0 * M_PI / static_cast<double>(kBeamCount);
  karto_dora::PreparedScan scan;
  scan.stamp = 100.0;
  scan.base_pose = {0.0, 0.0, 0.0};
  scan.scan.start_stamp = scan.stamp;
  scan.scan.range_min = 0.1;
  scan.scan.range_max = 12.0;
  scan.scan.angle_min = 0.0;
  scan.scan.angle_increment = increment;
  scan.scan.angle_max = increment * static_cast<double>(kBeamCount - 1);
  scan.scan.ranges.assign(kBeamCount, 0.0);
  for (std::size_t beam = 0; beam < kBeamCount; ++beam) {
    const double degrees = static_cast<double>(beam) * 360.0 /
                           static_cast<double>(kBeamCount);
    if (degrees >= 106.0 && degrees <= 275.0) continue;
    const double angle = static_cast<double>(beam) * increment;
    const double range = 2.0 + 0.1 * std::sin(angle * 3.0);
    scan.scan.ranges[beam] = range;
    scan.base_points.push_back(
        {0.14 + range * std::cos(angle), range * std::sin(angle)});
  }
  return scan;
}

}  // namespace

int main() {
  auto config = karto_dora::SlamConfig::ReferenceDefaults();
  config.mode = "localization";
  karto_dora::KartoMapper mapper(config);
  const auto archive = LargeMaskedArchive();

  const auto start = std::chrono::steady_clock::now();
  mapper.Restore(archive);
  const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start).count();

  Require(mapper.scan_count() == archive.scans.size(),
          "localization restore lost archived scans");
  Require(mapper.graph_node_count() == archive.scans.size(),
          "localization restore lost spatial graph vertices");
  if (elapsed >= 2.0) {
    std::cerr << "FAIL: localization restore took " << elapsed
              << " seconds for " << archive.scans.size() << " scans\n";
    return 1;
  }
  mapper.SetInitialPose({0.0, 0.0, 0.0});
  const auto localize_start = std::chrono::steady_clock::now();
  const auto result = mapper.Localize(CurrentMaskedScan());
  const double localize_elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - localize_start).count();
  Require(result.accepted, "initial finite-FOV localization was rejected");
  if (localize_elapsed >= 2.0) {
    std::cerr << "FAIL: initial localization took " << localize_elapsed
              << " seconds for " << archive.scans.size() << " scans\n";
    return 1;
  }
  std::cout << "localization restore performance PASS elapsed="
            << elapsed << "s localize=" << localize_elapsed << "s\n";
  return 0;
}
