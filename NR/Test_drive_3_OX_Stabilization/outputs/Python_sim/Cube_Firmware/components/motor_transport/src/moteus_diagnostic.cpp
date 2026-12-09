#include "motor_transport/moteus_diagnostic.hpp"

#include <algorithm>
#include <cstring>

namespace motor_transport {
namespace {

bool valid_ids(std::uint8_t node, std::uint8_t host) noexcept {
    return node > 0 && node < 128 && host < 128 && node != host;
}

Frame routed_frame(std::uint8_t node, std::uint8_t host, bool request_reply) noexcept {
    Frame frame;
    frame.id = static_cast<std::uint32_t>(node) |
        (static_cast<std::uint32_t>(host) << 8) |
        (request_reply ? 0x8000U : 0U);
    frame.fd = true;
    frame.brs = true;
    frame.extended = true;
    frame.data.fill(0x50);
    return frame;
}

void pad(Frame& frame) noexcept {
    constexpr std::uint8_t lengths[]{8, 12, 16, 20, 24, 32, 48, 64};
    for (const auto size : lengths) {
        if (frame.size <= size) {
            frame.size = size;
            return;
        }
    }
}

}  // namespace

bool diagnostic_write(std::uint8_t node, std::uint8_t host, std::uint8_t channel,
                      const std::uint8_t* bytes, std::size_t length,
                      Frame& out) noexcept {
    // The subframe header is action, channel, and one-byte payload length.
    // Keep a single diagnostic write within one CAN-FD frame.
    constexpr std::size_t kMaxPayload = 61;
    if (!valid_ids(node, host) || (!bytes && length != 0) ||
        length == 0 || length > kMaxPayload) return false;
    auto frame = routed_frame(node, host, false);
    frame.data[0] = kDiagnosticClientToServer;
    frame.data[1] = channel;
    frame.data[2] = static_cast<std::uint8_t>(length);
    std::copy(bytes, bytes + length, frame.data.begin() + 3);
    frame.size = static_cast<std::uint8_t>(3 + length);
    pad(frame);
    out = frame;
    return true;
}

bool diagnostic_config_get(std::uint8_t node, std::uint8_t host,
                           std::uint8_t channel, const char* parameter,
                           Frame& out) noexcept {
    constexpr const char* allowed[]{
        "servo.max_velocity", "servo.max_velocity_derate",
        "servo.default_velocity_limit", "servo.default_accel_limit",
        "servo.max_current_A", "servo.default_timeout_s", "servo.timeout_mode",
        "servo.timeout_max_torque_Nm", "servo.fault_temperature",
        "servo.temperature_margin", "servo.fet_junction_fault_temperature",
        "servo.fet_junction_temperature_margin", "servo.enable_motor_temperature",
        "servo.motor_fault_temperature", "servo.motor_temperature_margin",
        "servo.motor_thermistor_ohm"};
    if (!parameter) return false;
    bool match = false;
    std::size_t parameter_size = 0;
    for (const auto* key : allowed) {
        const auto size = std::strlen(key);
        if (std::strcmp(parameter, key) == 0) {
            parameter_size = size;
            match = true;
            break;
        }
    }
    if (!match) return false;
    constexpr char prefix[] = "conf get ";
    std::uint8_t command[61]{};
    const auto command_size = sizeof(prefix) - 1 + parameter_size + 1;
    if (command_size > sizeof(command)) return false;
    std::memcpy(command, prefix, sizeof(prefix) - 1);
    std::memcpy(command + sizeof(prefix) - 1, parameter, parameter_size);
    command[command_size - 1] = '\n';
    return diagnostic_write(node, host, channel, command, command_size, out);
}

bool diagnostic_poll(std::uint8_t node, std::uint8_t host, std::uint8_t channel,
                     std::uint8_t maximum_length, Frame& out) noexcept {
    if (!valid_ids(node, host) || maximum_length == 0 || maximum_length > 61)
        return false;
    auto frame = routed_frame(node, host, true);
    frame.data[0] = kDiagnosticClientPollServer;
    frame.data[1] = channel;
    frame.data[2] = maximum_length;
    frame.size = 3;
    pad(frame);
    out = frame;
    return true;
}

bool diagnostic_decode(const Frame& frame, std::uint8_t node, std::uint8_t host,
                       std::uint8_t channel, std::uint8_t* bytes,
                       std::size_t capacity, std::size_t& length) noexcept {
    if (!valid_ids(node, host) || !frame.fd || frame.size < 3 || frame.size > 64 ||
        frame.id != ((static_cast<std::uint32_t>(node) << 8) | host) ||
        frame.data[0] != kDiagnosticServerToClient || frame.data[1] != channel)
        return false;
    const auto count = static_cast<std::size_t>(frame.data[2]);
    if (count > static_cast<std::size_t>(frame.size - 3) || count > capacity ||
        (!bytes && count != 0))
        return false;
    if (count != 0)
        std::copy(frame.data.begin() + 3, frame.data.begin() + 3 + count, bytes);
    length = count;
    return true;
}

}  // namespace motor_transport
