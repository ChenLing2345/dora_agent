#include "tmini_config.hpp"

#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

namespace
{

void Require(bool condition, const std::string &message)
{
  if (!condition)
  {
    std::cerr << message << '\n';
    std::exit(1);
  }
}

void ClearConfigEnvironment()
{
  for (const char *name : {
         "SERIAL_PORT", "SERIAL_BAUD", "FRAME_ID", "OUTPUT_ID",
         "ANGLE_MIN_DEG", "ANGLE_MAX_DEG", "RANGE_MIN", "RANGE_MAX",
         "CLOCKWISE", "MASK_ANGLE_RANGES_DEG", "CONNECT_RETRY_MS",
         "TARGET_POINT_COUNT", "SCAN_FREQUENCY_HZ"})
  {
    unsetenv(name);
  }
}

} // namespace

int main()
{
  ClearConfigEnvironment();
  const auto defaults = tmini::LoadConfigFromEnvironment();
  Require(defaults.serial_port == "/dev/ttyUSB0", "default serial mismatch");
  Require(defaults.serial_baud == 230400, "default baud mismatch");
  Require(defaults.frame_id == "lidar", "default frame mismatch");
  Require(defaults.output_id == "LaserScan", "default output mismatch");
  Require(defaults.angle_min_deg == 0.0 && defaults.angle_max_deg == 360.0,
          "default angle window mismatch");
  Require(defaults.range_min == 0.05 && defaults.range_max == 12.0,
          "default range mismatch");
  Require(!defaults.clockwise, "legacy CLOCKWISE default mismatch");
  Require(defaults.target_point_count == 450, "default point count mismatch");
  Require(defaults.scan_frequency_hz == 10.0, "default frequency mismatch");

  setenv("SERIAL_PORT", "/dev/serial/by-id/tmini", 1);
  setenv("RANGE_MAX", "25.0", 1);
  setenv("CLOCKWISE", "true", 1);
  const auto configured = tmini::LoadConfigFromEnvironment();
  Require(configured.serial_port == "/dev/serial/by-id/tmini", "configured serial mismatch");
  Require(configured.range_max == 25.0, "configured range mismatch");
  Require(configured.clockwise, "configured boolean mismatch");

  setenv("SERIAL_BAUD", "230400oops", 1);
  bool numeric_rejected = false;
  try
  {
    (void)tmini::LoadConfigFromEnvironment();
  }
  catch (const std::invalid_argument &)
  {
    numeric_rejected = true;
  }
  Require(numeric_rejected, "invalid numeric value must be rejected");

  unsetenv("SERIAL_BAUD");
  setenv("CLOCKWISE", "sometimes", 1);
  bool boolean_rejected = false;
  try
  {
    (void)tmini::LoadConfigFromEnvironment();
  }
  catch (const std::invalid_argument &)
  {
    boolean_rejected = true;
  }
  Require(boolean_rejected, "invalid boolean value must be rejected");

  ClearConfigEnvironment();
  std::cout << "tmini_config_test PASS\n";
  return 0;
}
