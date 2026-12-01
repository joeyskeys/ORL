#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace ORL::viewer_live
{

constexpr std::size_t kLiveMaxMessageSize = 1024 * 1024;

// The wire format is a four-byte big-endian payload length followed by one
// UTF-8 JSON request or response. Keeping framing independent of sockets
// makes the protocol testable and leaves transport ownership in the bridge.
bool encode_message(
    std::string_view payload,
    std::string& framed,
    std::string* error = nullptr);

bool decode_message(
    std::string_view framed,
    std::string& payload,
    std::string* error = nullptr);

struct LiveRequestMetadata {
    std::uint64_t id = 0;
    std::uint64_t expected_epoch = 0;
    std::uint64_t expected_revision = 0;
};

struct LiveResponseMetadata {
    std::uint64_t id = 0;
    std::uint64_t epoch = 0;
    std::uint64_t revision = 0;
    bool ok = false;
};

} // namespace ORL::viewer_live
