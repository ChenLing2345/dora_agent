#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace navigation_control {

struct CancelCommand {
  std::string id;
  std::int64_t requested_unix_ms{0};
};

std::optional<CancelCommand> ParseCancelCommand(std::string_view payload);

}  // namespace navigation_control
