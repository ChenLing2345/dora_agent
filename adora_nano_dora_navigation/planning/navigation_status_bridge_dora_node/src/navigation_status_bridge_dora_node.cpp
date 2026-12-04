extern "C" {
#include "node_api.h"
}

#include "status_snapshot.hpp"

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

namespace {

std::string SnapshotPath() {
  const char *configured = std::getenv("NAVIGATION_STATUS_FILE");
  return configured != nullptr && *configured != '\0'
             ? configured
             : "/tmp/adora_navigation_status.json";
}

std::int64_t UnixTimeMs() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

}  // namespace

int main() {
  void *context = nullptr;
  try {
    context = init_dora_context_from_env();
    if (context == nullptr) {
      throw std::runtime_error("failed to initialize Dora context");
    }
    const std::string destination = SnapshotPath();
    std::cout << "navigation status snapshot: " << destination << std::endl;

    while (true) {
      void *event = dora_next_event(context);
      if (event == nullptr) {
        break;
      }
      const DoraEventType type = read_dora_event_type(event);
      if (type == DoraEventType_Stop) {
        free_dora_event(event);
        break;
      }
      if (type != DoraEventType_Input) {
        free_dora_event(event);
        continue;
      }

      char *input_id = nullptr;
      size_t input_id_length = 0;
      char *data = nullptr;
      size_t data_length = 0;
      read_dora_input_id(event, &input_id, &input_id_length);
      read_dora_input_data(event, &data, &data_length);
      const std::string id(input_id, input_id_length);
      if (id != "NavigationStatus") {
        free_dora_event(event);
        continue;
      }

      try {
        const auto navigation = nlohmann::json::parse(std::string(data, data_length));
        AtomicWriteSnapshot(destination, BuildStatusSnapshot(navigation, UnixTimeMs()));
      } catch (const std::exception &error) {
        std::cerr << "ignored invalid NavigationStatus: " << error.what() << std::endl;
      }
      free_dora_event(event);
    }

    free_dora_context(context);
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "navigation status bridge error: " << error.what() << std::endl;
    if (context != nullptr) {
      free_dora_context(context);
    }
    return 1;
  }
}
