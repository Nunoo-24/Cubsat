#pragma once

#include "motor_transport/moteus.hpp"

#include <cstddef>
#include <cstdint>

namespace motor_transport {

// moteus diagnostic byte-stream multiplex subframes. This narrow codec only
// supports client writes and non-flow-controlled server polls; it does not
// authorize motor motion or configuration writes by itself.
inline constexpr std::uint8_t kDiagnosticClientToServer = 0x40;
inline constexpr std::uint8_t kDiagnosticServerToClient = 0x41;
inline constexpr std::uint8_t kDiagnosticClientPollServer = 0x42;
inline constexpr std::uint8_t kDefaultDiagnosticChannel = 1;

bool diagnostic_write(std::uint8_t node, std::uint8_t host, std::uint8_t channel,
                      const std::uint8_t* bytes, std::size_t length,
                      Frame& out) noexcept;
// Only permits `conf get` for a fixed read-only allowlist; no caller-supplied
// diagnostic command string or configuration write can be encoded here.
bool diagnostic_config_get(std::uint8_t node, std::uint8_t host,
                           std::uint8_t channel, const char* parameter,
                           Frame& out) noexcept;
bool diagnostic_poll(std::uint8_t node, std::uint8_t host, std::uint8_t channel,
                     std::uint8_t maximum_length, Frame& out) noexcept;
bool diagnostic_decode(const Frame& frame, std::uint8_t node, std::uint8_t host,
                       std::uint8_t channel, std::uint8_t* bytes,
                       std::size_t capacity, std::size_t& length) noexcept;

}  // namespace motor_transport
