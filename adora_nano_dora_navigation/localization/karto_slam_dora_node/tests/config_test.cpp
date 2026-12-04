#include "karto_dora/config.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

int main()
{
  setenv("EXPECTED_LASER_BEAMS", "255", 1);
  const auto config = karto_dora::SlamConfig::ReferenceDefaults();
  assert(std::abs(config.minimum_travel_distance - 0.05) < 1e-12);
  assert(std::abs(config.minimum_travel_heading - 0.05) < 1e-12);
  assert(std::abs(config.correlation_search_space_dimension - 0.5) < 1e-12);
  assert(std::abs(config.correlation_search_space_resolution - 0.01) < 1e-12);
  assert(std::abs(config.loop_search_maximum_distance - 1.2) < 1e-12);
  assert(std::abs(config.loop_search_space_dimension - 2.4) < 1e-12);
  assert(config.scan_buffer_size == 10);
  assert(std::abs(config.scan_buffer_maximum_scan_distance - 10.0) < 1e-12);
  assert(std::abs(config.max_laser_range - 8.0) < 1e-12);
  assert(std::abs(config.localization_maximum_translation_correction - 0.05) < 1e-12);
  assert(std::abs(config.localization_maximum_rotation_correction -
                  8.0 * M_PI / 180.0) < 1e-12);
  assert(std::abs(config.localization_rotation_yaw_gain - 1.0) < 1e-12);
  assert(std::abs(config.localization_translation_yaw_gain - 0.70) < 1e-12);
  assert(std::abs(config.localization_maximum_yaw_fusion_correction -
                  5.0 * M_PI / 180.0) < 1e-12);
  assert(std::abs(config.localization_minimum_response - 0.02) < 1e-12);
  assert(std::abs(config.lidar_extrinsic.x - 0.09) < 1e-12);
  assert(std::abs(config.lidar_extrinsic.y - 0.06) < 1e-12);
  config.Validate();
  setenv("LOCALIZATION_MINIMUM_RESPONSE", "0.03", 1);
  const auto env_config = karto_dora::SlamConfig::FromEnvironment();
  assert(env_config.expected_laser_beams == 255);
  assert(std::abs(env_config.localization_minimum_response - 0.03) < 1e-12);
  std::cout << "config_test PASS\n";
}
