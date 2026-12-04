#pragma once

#include <cstdint>
#include <filesystem>

#include <nlohmann/json.hpp>

nlohmann::json BuildStatusSnapshot(
    const nlohmann::json &navigation,
    std::int64_t received_unix_ms);

void AtomicWriteSnapshot(
    const std::filesystem::path &destination,
    const nlohmann::json &snapshot);
