extern "C" {
#include "node_api.h"
}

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

std::string EnvString(const char *name, const char *fallback) {
  const char *value = std::getenv(name);
  return value && *value ? value : fallback;
}

void Send(void *ctx, const std::string &id, const std::string &payload) {
  const int result = dora_send_output(ctx, const_cast<char *>(id.data()), id.size(),
                                      payload.data(), payload.size());
  if (result != 0) throw std::runtime_error("GoalCommand output failed");
}

}  // namespace

int main() {
  void *ctx = nullptr;
  int fifo = -1;
  try {
    const std::string path = EnvString("GOAL_COMMAND_FIFO", "/tmp/adora_goal_command_fifo");
    if (mkfifo(path.c_str(), 0600) != 0 && errno != EEXIST) {
      throw std::runtime_error("mkfifo failed: " + std::string(std::strerror(errno)));
    }
    fifo = open(path.c_str(), O_RDWR | O_NONBLOCK);
    if (fifo < 0) throw std::runtime_error("open FIFO failed");
    ctx = init_dora_context_from_env();
    if (!ctx) throw std::runtime_error("failed to init Dora context");

    std::string buffered;
    std::cout << "goal command FIFO: " << path << std::endl;
    while (true) {
      void *event = dora_next_event(ctx);
      if (!event) break;
      const DoraEventType type = read_dora_event_type(event);
      if (type == DoraEventType_Stop) {
        free_dora_event(event);
        break;
      }
      if (type == DoraEventType_Input) {
        char chunk[4096];
        ssize_t count = 0;
        while ((count = read(fifo, chunk, sizeof(chunk))) > 0) buffered.append(chunk, count);
        std::size_t newline = 0;
        while ((newline = buffered.find('\n')) != std::string::npos) {
          std::string line = buffered.substr(0, newline);
          buffered.erase(0, newline + 1);
          if (!line.empty()) {
            Send(ctx, "GoalCommand", line);
            std::cout << "GoalCommand sent: " << line << std::endl;
          }
        }
      }
      free_dora_event(event);
    }
    free_dora_context(ctx);
    close(fifo);
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "goal command node error: " << error.what() << std::endl;
    if (ctx) free_dora_context(ctx);
    if (fifo >= 0) close(fifo);
    return 1;
  }
}
