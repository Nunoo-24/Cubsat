#pragma once
#include "adcs_runtime/board_profile.hpp"
namespace adcs_runtime {
inline BoardProfile make_board_profile() {
    BoardProfile profile;
    // Deliberately no physical values invented. Copy to ignored chat_outputs,
    // fill from accepted kit identification/calibration, and keep both read
    // flags false until the corresponding configuration has been reviewed.
    // profile.estimation must be the measured Hardware / Monotonic / epoch 0
    // configuration, with the actual S3 calibration and mounting applied once.
    // profile.motor supplies real unique (bus, node) addresses, signed shaft-to-wheel scale,
    // reply deadline and polling period. Bus 0 uses profile.spi.cs; optional
    // buses 1 and 2 use profile.additional_can_cs[0..1] and require
    // profile.can_bus_count to be set to 2 or 3. profile.can is the shared CAN
    // and clock fallback. If verified hardware uses different MCP2518FD
    // settings, copy a fully reviewed config into the corresponding
    // profile.can_bus_overrides[index] and set only that
    // profile.can_bus_override_enabled[index] true. Each override is a complete
    // MCP251XFD_Config, not only a clock value. Keep pointer fields such as
    // SYSCLK_Result and BitTimeStats null or backed by distinct storage whose
    // lifetime covers initialization; do not copy pointers to local variables.
    // No physical clock or timing values are inferred here.
    // For the supplied one-MCP drawing, all three moteus devices share bus 0:
    // after read-only discovery, set motor_check_output.buses={0,0,0} and
    // motor_check_output.nodes to their three unique, physically verified IDs.
    // Its input-voltage window and output-speed ceiling are firmware checks;
    // they are not independent controller-side clamps. Keep motor output
    // verification flags false until the physical map, controller settings,
    // feedback, watchdog and stop behavior have been verified on this board.
    // No motor current or torque rating is established by this example.
    // The generic Cube-local torque writer uses the same verified node/bus
    // order as profile.motor.feedback. Set stabilization_moteus_output's four
    // verification flags only after its actual torque configuration, command
    // watchdog and Mode=0/Fault=0 stop readback have been measured on hardware.
    // Its command watchdog must be no longer than 100 ms, and
    // estimator/feedback epochs must match.
    // Keep every verification flag false until map, output ceiling and stop
    // behavior are accepted; the example intentionally configures none of them.
    // Independent one-shot test is separately opt-in: populate
    // profile.single_motor_pulse with a reviewed fixed slot/current, fresh
    // battery range, 1 s-compatible controller limits, and all verification
    // flags. Leave enable_three_axis_motor_check false for isolated testing.
    return profile;
}
} // namespace adcs_runtime
