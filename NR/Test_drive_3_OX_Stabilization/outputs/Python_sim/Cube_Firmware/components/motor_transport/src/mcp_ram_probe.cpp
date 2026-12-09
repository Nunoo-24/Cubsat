#include "motor_transport/mcp_ram_probe.hpp"

namespace motor_transport {

McpRamProbeResult probe_mcp_ram_word(void* context, McpRamReadWord read_word,
                                     McpRamWriteWord write_word, std::uint16_t address,
                                     std::uint32_t pattern) noexcept {
    McpRamProbeResult result;
    if (!read_word || !write_word) {
        result.status = McpRamProbeStatus::InitialReadFailed;
        return result;
    }

    std::uint32_t original = 0;
    if (!read_word(context, address, original)) {
        result.status = McpRamProbeStatus::InitialReadFailed;
        return result;
    }

    if (!write_word(context, address, pattern)) {
        result.status = McpRamProbeStatus::TestWriteFailed;
    } else if (!read_word(context, address, result.test_readback)) {
        result.status = McpRamProbeStatus::TestReadFailed;
    } else if (result.test_readback != pattern) {
        result.status = McpRamProbeStatus::TestReadbackMismatch;
    } else {
        result.status = McpRamProbeStatus::Pass;
    }

    if (!write_word(context, address, original)) {
        result.status = McpRamProbeStatus::RestoreWriteFailed;
        return result;
    }
    if (!read_word(context, address, result.restore_readback)) {
        result.status = McpRamProbeStatus::RestoreReadFailed;
        return result;
    }
    if (result.restore_readback != original) {
        result.status = McpRamProbeStatus::RestoreReadbackMismatch;
    }
    return result;
}

}  // namespace motor_transport
