#include "navigation_control/cancel_command.hpp"

#include <cassert>
#include <iostream>
#include <string>

using navigation_control::ParseCancelCommand;

int main() {
  const auto valid = ParseCancelCommand(
      R"({"type":"cancel","id":"cancel-123_ABC","requested_unix_ms":123})");
  assert(valid);
  assert(valid->id == "cancel-123_ABC");
  assert(valid->requested_unix_ms == 123);

  assert(!ParseCancelCommand("not-json"));
  assert(!ParseCancelCommand(R"({"type":"stop","id":"cancel-1","requested_unix_ms":1})"));
  assert(!ParseCancelCommand(R"({"type":"cancel","id":"","requested_unix_ms":1})"));
  assert(!ParseCancelCommand(R"({"type":"cancel","id":"bad id","requested_unix_ms":1})"));
  assert(!ParseCancelCommand(R"({"type":"cancel","id":"取消","requested_unix_ms":1})"));
  assert(!ParseCancelCommand(R"({"type":"cancel","id":"cancel-1","requested_unix_ms":-1})"));
  assert(!ParseCancelCommand(R"({"type":"cancel","id":"cancel-1","requested_unix_ms":1.5})"));
  assert(!ParseCancelCommand(R"({"type":"cancel","id":"cancel-1"})"));
  assert(!ParseCancelCommand(
      std::string(R"({"type":"cancel","id":")") + std::string(97, 'a') +
      R"(","requested_unix_ms":1})"));

  std::cout << "cancel command contract: PASS\n";
  return 0;
}
