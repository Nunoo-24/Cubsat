#pragma once
#include "motor_transport/moteus.hpp"
#include "MCP251XFD.h"
#include <cstdint>
namespace motor_transport {
enum class BusResult { Ok, Empty, Busy, NotReady, Invalid, IoError, Overflow };
struct BusDiagnosticStatus {
    std::uint8_t tx_error_count=0;
    std::uint8_t rx_error_count=0;
    std::uint8_t error_status=0;
    std::uint8_t tx_fifo_status=0;
    bool valid=false;
};
class McpBus {
public:
    // Callbacks own SPI/time. Configuration must name actual oscillator/bus.
    bool begin(const MCP251XFD& interface,const MCP251XFD_Config& config) noexcept;
    BusResult send(const Frame&) noexcept;
    BusResult receive(Frame&) noexcept;
    // Read-only snapshot of CAN error counters and TX FIFO status.
    bool diagnostic_status(BusDiagnosticStatus&) noexcept;
private:
    MCP251XFD device_{};
    bool ready_=false;
};
} // namespace motor_transport
