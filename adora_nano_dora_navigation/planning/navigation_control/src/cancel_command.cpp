#include "navigation_control/cancel_command.hpp"

#include <algorithm>
#include <cctype>

#include <nlohmann/json.hpp>

namespace navigation_control {
namespace {

bool ValidId(const std::string &id) {
  return !id.empty() && id.size() <= 96 &&
         std::all_of(id.begin(), id.end(), [](unsigned char character) {
           return std::isalnum(character) != 0 || character == '_' || character == '-';
         });
}

}  // namespace

std::optional<CancelCommand> ParseCancelCommand(std::string_view payload) {
  try {
    const auto value = nlohmann::json::parse(payload);
    if (!value.is_object() || value.value("type", "") != "cancel" ||
        !value.contains("id") || !value.at("id").is_string() ||
        !value.contains("requested_unix_ms") ||
        !value.at("requested_unix_ms").is_number_integer()) {
      return std::nullopt;
    }
    CancelCommand command{
        value.at("id").get<std::string>(),
        value.at("requested_unix_ms").get<std::int64_t>()};
    if (!ValidId(command.id) || command.requested_unix_ms < 0) {
      return std::nullopt;
    }
    return command;
  } catch (...) {
    return std::nullopt;
  }
}

}  // namespace navigation_control
