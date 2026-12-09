#pragma once

#include <cstdint>

namespace motor_transport {

enum class McpRamProbeStatus : std::uint8_t {
    NotRun = 0,
    Pass = 1,
    InitialReadFailed = 2,
    TestWriteFailed = 3,
    TestReadFailed = 4,
    TestReadbackMismatch = 5,
    RestoreWriteFailed = 6,
    RestoreReadFailed = 7,
    RestoreReadbackMismatch = 8,
};

struct McpRamProbeResult {
    McpRamProbeStatus status = McpRamProbeStatus::NotRun;
    std::uint32_t test_readback = 0;
    std::uint32_t restore_readback = 0;
};

using McpRamReadWord = bool (*)(void*, std::uint16_t address, std::uint32_t& value);
using McpRamWriteWord = bool (*)(void*, std::uint16_t address, std::uint32_t value);

// Test one RAM word and restore its original value on every path after the
// initial read. This function performs no CAN initialization or transmission.
McpRamProbeResult probe_mcp_ram_word(void* context, McpRamReadWord read_word,
                                     McpRamWriteWord write_word, std::uint16_t address,
                                     std::uint32_t pattern) noexcept;

}  // namespace motor_transport
