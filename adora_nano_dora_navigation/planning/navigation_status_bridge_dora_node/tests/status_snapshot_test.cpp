#include "status_snapshot.hpp"

#include <cassert>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#include <unistd.h>

#include <nlohmann/json.hpp>

using nlohmann::json;

namespace {

json ValidNavigation() {
  return {
      {"state", "REACHED"},
      {"reason", "position_and_yaw_reached"},
      {"goal", {{"x", 2.078202}, {"y", 0.141825}, {"theta", -1.580373}}},
      {"pose", {{"x", 2.0789}, {"y", 0.1434}, {"theta", -1.5486}}},
      {"goal_distance", 0.0017},
      {"goal_yaw_error", 0.0318},
      {"localization_lost_count", 0},
      {"localization_score", 0.996},
      {"local_mode", "GOAL_REACHED"},
      {"local_reason", "position_and_yaw_reached"},
      {"goal_id", "point1-100"},
      {"cancel_id", "cancel-200"},
  };
}

void TestWrapsValidStatusWithoutReinterpretation() {
  const json navigation = ValidNavigation();
  const json snapshot = BuildStatusSnapshot(navigation, 1788400000123LL);

  assert(snapshot.at("schema_version") == 1);
  assert(snapshot.at("received_unix_ms") == 1788400000123LL);
  assert(snapshot.at("navigation") == navigation);
  assert(snapshot.at("navigation").at("goal_id") == "point1-100");
  assert(snapshot.at("navigation").at("cancel_id") == "cancel-200");
}

void TestRejectsMissingRequiredField() {
  json navigation = ValidNavigation();
  navigation.erase("reason");

  bool rejected = false;
  try {
    (void)BuildStatusSnapshot(navigation, 1);
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  assert(rejected);
}

void TestRejectsNonFiniteCoordinates() {
  json navigation = ValidNavigation();
  navigation["pose"]["x"] = std::numeric_limits<double>::infinity();

  bool rejected = false;
  try {
    (void)BuildStatusSnapshot(navigation, 1);
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  assert(rejected);
}

void TestAtomicallyReplacesCompleteSnapshot() {
  const auto directory = std::filesystem::temp_directory_path() /
      ("adora-status-test-" + std::to_string(::getpid()));
  std::filesystem::remove_all(directory);
  std::filesystem::create_directories(directory);
  const auto destination = directory / "navigation.json";
  {
    std::ofstream old_snapshot(destination);
    old_snapshot << "{\"schema_version\":0}\n";
  }

  const json expected = BuildStatusSnapshot(ValidNavigation(), 1788400000123LL);
  AtomicWriteSnapshot(destination, expected);

  std::ifstream stream(destination);
  const json actual = json::parse(stream);
  assert(actual == expected);
  for (const auto &entry : std::filesystem::directory_iterator(directory)) {
    assert(entry.path() == destination);
  }
  std::filesystem::remove_all(directory);
}

}  // namespace

int main() {
  TestWrapsValidStatusWithoutReinterpretation();
  TestRejectsMissingRequiredField();
  TestRejectsNonFiniteCoordinates();
  TestAtomicallyReplacesCompleteSnapshot();
  std::cout << "status snapshot wrapping tests: PASS\n";
  return 0;
}
