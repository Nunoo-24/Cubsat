#pragma once

#include "MCP251XFD.h"
#include <array>
#include <cstddef>

namespace adcs_runtime {

// Selects an explicitly enabled per-controller configuration, otherwise the
// existing shared configuration. A null result means the requested controller
// index is outside the three supported MCP2518FD slots.
inline const MCP251XFD_Config* select_can_bus_configuration(
    const MCP251XFD_Config& shared,
    const std::array<MCP251XFD_Config, 3>& per_bus,
    const std::array<bool, 3>& per_bus_enabled,
    std::size_t bus_index) noexcept {
    if (bus_index >= per_bus.size()) return nullptr;
    return per_bus_enabled[bus_index] ? &per_bus[bus_index] : &shared;
}

} // namespace adcs_runtime
