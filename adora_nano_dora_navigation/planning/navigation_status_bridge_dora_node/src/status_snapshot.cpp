#include "status_snapshot.hpp"

#include <array>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <string>

#include <unistd.h>

namespace {

using nlohmann::json;

void RequireField(const json &value, const char *name) {
  if (!value.contains(name)) {
    throw std::invalid_argument(std::string("missing navigation field: ") + name);
  }
}

double RequireFiniteNumber(const json &value, const char *name) {
  RequireField(value, name);
  if (!value.at(name).is_number()) {
    throw std::invalid_argument(std::string("navigation field is not numeric: ") + name);
  }
  const double number = value.at(name).get<double>();
  if (!std::isfinite(number)) {
    throw std::invalid_argument(std::string("navigation field is not finite: ") + name);
  }
  return number;
}

void ValidatePose(const json &navigation, const char *name) {
  RequireField(navigation, name);
  const json &pose = navigation.at(name);
  if (!pose.is_object()) {
    throw std::invalid_argument(std::string("navigation field is not an object: ") + name);
  }
  (void)RequireFiniteNumber(pose, "x");
  (void)RequireFiniteNumber(pose, "y");
  (void)RequireFiniteNumber(pose, "theta");
}

void ValidateNavigation(const json &navigation) {
  if (!navigation.is_object()) {
    throw std::invalid_argument("navigation status is not an object");
  }
  constexpr std::array<const char *, 6> required = {
      "state", "reason", "localization_lost_count",
      "localization_score", "local_mode", "local_reason"};
  for (const char *name : required) {
    RequireField(navigation, name);
  }
  ValidatePose(navigation, "goal");
  ValidatePose(navigation, "pose");
  (void)RequireFiniteNumber(navigation, "goal_distance");
  (void)RequireFiniteNumber(navigation, "goal_yaw_error");
  (void)RequireFiniteNumber(navigation, "localization_score");
  if (!navigation.at("state").is_string() || !navigation.at("reason").is_string() ||
      !navigation.at("local_mode").is_string() || !navigation.at("local_reason").is_string() ||
      !navigation.at("localization_lost_count").is_number_integer()) {
    throw std::invalid_argument("navigation status contains an invalid required field type");
  }
}

}  // namespace

nlohmann::json BuildStatusSnapshot(
    const nlohmann::json &navigation,
    std::int64_t received_unix_ms) {
  ValidateNavigation(navigation);
  return {
      {"schema_version", 1},
      {"received_unix_ms", received_unix_ms},
      {"navigation", navigation},
  };
}

void AtomicWriteSnapshot(
    const std::filesystem::path &destination,
    const nlohmann::json &snapshot) {
  const std::string payload = snapshot.dump() + "\n";
  std::filesystem::path temporary;
  int descriptor = -1;
  for (int attempt = 0; attempt < 100; ++attempt) {
    temporary = destination;
    temporary += ".tmp." + std::to_string(::getpid()) + "." + std::to_string(attempt);
    descriptor = ::open(temporary.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0600);
    if (descriptor >= 0) {
      break;
    }
    if (errno != EEXIST) {
      throw std::runtime_error("cannot create status snapshot temporary file: " +
                               std::string(std::strerror(errno)));
    }
  }
  if (descriptor < 0) {
    throw std::runtime_error("cannot allocate a unique status snapshot temporary file");
  }

  bool renamed = false;
  try {
    std::size_t written = 0;
    while (written < payload.size()) {
      const ssize_t count = ::write(
          descriptor, payload.data() + written, payload.size() - written);
      if (count < 0) {
        if (errno == EINTR) {
          continue;
        }
        throw std::runtime_error("cannot write status snapshot: " +
                                 std::string(std::strerror(errno)));
      }
      written += static_cast<std::size_t>(count);
    }
    if (::fsync(descriptor) != 0) {
      throw std::runtime_error("cannot flush status snapshot: " +
                               std::string(std::strerror(errno)));
    }
    if (::close(descriptor) != 0) {
      descriptor = -1;
      throw std::runtime_error("cannot close status snapshot: " +
                               std::string(std::strerror(errno)));
    }
    descriptor = -1;
    if (::rename(temporary.c_str(), destination.c_str()) != 0) {
      throw std::runtime_error("cannot replace status snapshot: " +
                               std::string(std::strerror(errno)));
    }
    renamed = true;
  } catch (...) {
    if (descriptor >= 0) {
      ::close(descriptor);
    }
    if (!renamed) {
      ::unlink(temporary.c_str());
    }
    throw;
  }
}
