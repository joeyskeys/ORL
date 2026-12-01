#include "live_protocol.hpp"

#include <algorithm>
#include <limits>

namespace ORL::viewer_live
{
namespace
{

bool set_error(std::string* error, const char* message) {
    if (error != nullptr) {
        *error = message;
    }
    return false;
}

std::uint32_t read_u32_be(const char* bytes) {
    return (static_cast<std::uint32_t>(
                static_cast<unsigned char>(bytes[0])) << 24)
        | (static_cast<std::uint32_t>(
                static_cast<unsigned char>(bytes[1])) << 16)
        | (static_cast<std::uint32_t>(
                static_cast<unsigned char>(bytes[2])) << 8)
        | static_cast<std::uint32_t>(
            static_cast<unsigned char>(bytes[3]));
}

void write_u32_be(char* bytes, std::uint32_t value) {
    bytes[0] = static_cast<char>((value >> 24) & 0xff);
    bytes[1] = static_cast<char>((value >> 16) & 0xff);
    bytes[2] = static_cast<char>((value >> 8) & 0xff);
    bytes[3] = static_cast<char>(value & 0xff);
}

} // namespace

bool encode_message(
    std::string_view payload,
    std::string& framed,
    std::string* error)
{
    if (payload.empty()) {
        return set_error(error, "Live-control messages cannot be empty");
    }
    if (payload.size() > kLiveMaxMessageSize
        || payload.size() > std::numeric_limits<std::uint32_t>::max())
    {
        return set_error(error, "Live-control message is too large");
    }
    framed.resize(4 + payload.size());
    write_u32_be(
        framed.data(), static_cast<std::uint32_t>(payload.size()));
    std::copy(payload.begin(), payload.end(), framed.begin() + 4);
    return true;
}

bool decode_message(
    std::string_view framed,
    std::string& payload,
    std::string* error)
{
    if (framed.size() < 4) {
        return set_error(error, "Live-control frame has no length prefix");
    }
    const auto size = static_cast<std::size_t>(read_u32_be(framed.data()));
    if (size == 0 || size > kLiveMaxMessageSize) {
        return set_error(error, "Live-control frame length is invalid");
    }
    if (framed.size() != size + 4) {
        return set_error(error, "Live-control frame is incomplete or oversized");
    }
    payload.assign(framed.data() + 4, size);
    return true;
}

} // namespace ORL::viewer_live
