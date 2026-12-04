extern "C" {
#include "node_api.h"
}

#include "navigation_control/cancel_command.hpp"

#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

namespace {

std::string FifoPath() {
  const char *value = std::getenv("CANCEL_COMMAND_FIFO");
  return value != nullptr && *value != '\0' ? value : "/tmp/adora_cancel_command_fifo";
}

void Send(void *context, const std::string &id, const std::string &payload) {
  const int result = dora_send_output(context, const_cast<char *>(id.data()), id.size(),
                                      payload.data(), payload.size());
  if (result != 0) {
    throw std::runtime_error("cancel command output failed");
  }
}

}  // namespace

int main() {
  void *context = nullptr;
  int fifo = -1;
  try {
    const std::string path = FifoPath();
    if (::mkfifo(path.c_str(), 0600) != 0 && errno != EEXIST) {
      throw std::runtime_error("mkfifo failed: " + std::string(std::strerror(errno)));
    }
    fifo = ::open(path.c_str(), O_RDWR | O_NONBLOCK);
    if (fifo < 0) {
      throw std::runtime_error("open cancel FIFO failed");
    }
    context = init_dora_context_from_env();
    if (context == nullptr) {
      throw std::runtime_error("failed to initialize Dora context");
    }

    std::string buffered;
    std::cout << "cancel command FIFO: " << path << std::endl;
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
      if (type == DoraEventType_Input) {
        char chunk[4096];
        ssize_t count = 0;
        while ((count = ::read(fifo, chunk, sizeof(chunk))) > 0) {
          buffered.append(chunk, static_cast<std::size_t>(count));
        }
        std::size_t newline = 0;
        while ((newline = buffered.find('\n')) != std::string::npos) {
          const std::string line = buffered.substr(0, newline);
          buffered.erase(0, newline + 1);
          const auto command = navigation_control::ParseCancelCommand(line);
          if (command) {
            Send(context, "CancelCommand", line);
            std::cout << "CancelCommand sent id=" << command->id << std::endl;
          } else if (!line.empty()) {
            std::cerr << "ignored invalid cancel command" << std::endl;
          }
        }
      }
      free_dora_event(event);
    }
    free_dora_context(context);
    ::close(fifo);
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "cancel command node error: " << error.what() << std::endl;
    if (context != nullptr) free_dora_context(context);
    if (fifo >= 0) ::close(fifo);
    return 1;
  }
}
