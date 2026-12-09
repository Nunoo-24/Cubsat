#include "adcs_runtime/features/motor_check/motor_check_runtime.hpp"

#include <atomic>
#include <cstdio>
#include <cstring>

namespace {
int failures = 0;
#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr); ++failures; } } while (false)

struct FakeLock { bool held = false; };

struct FakeCan {
    std::uint64_t time_us = 1'000;
    bool feedback_ready = true;
    bool startup_mode_mismatch = false;
    bool feedback_not_newer_than_command = false;
    bool feedback_waits_once_then_is_healthy = false;
    std::uint64_t last_feedback_after_us = 0;
    unsigned commands = 0;
    unsigned stops = 0;
    motor_transport::BusResult send_result = motor_transport::BusResult::Ok;
    std::uint64_t freshness_timeout_us = 0;
    std::uint8_t last_bus = 0xff;
    motor_transport::Frame last_frame{};
    const char* send_failure_detail = "CAN_TX_FIFO_FULL";

    static motor_transport::BusResult send(void* context, std::uint8_t bus,
                                           const motor_transport::Frame& frame) {
        auto& self = *static_cast<FakeCan*>(context);
        ++self.commands;
        self.last_bus = bus;
        self.last_frame = frame;
        if (frame.size > 2 && frame.data[2] == 0) ++self.stops;
        return self.send_result;
    }
    static adcs_runtime::MotorCheckIo::Feedback feedback(
        void* context, const adcs_runtime::MoteusMotorCheckProfile&, bool,
        std::uint8_t, std::uint8_t expected_mode, std::uint64_t after_us, std::uint64_t) {
        auto& self = *static_cast<FakeCan*>(context);
        self.last_feedback_after_us = after_us;
        if (self.feedback_waits_once_then_is_healthy) {
            self.feedback_waits_once_then_is_healthy = false;
            return adcs_runtime::MotorCheckIo::Feedback::Waiting;
        }
        if (self.feedback_not_newer_than_command && expected_mode == 10)
            return adcs_runtime::MotorCheckIo::Feedback::Waiting;
        return self.feedback_ready && !(self.startup_mode_mismatch && expected_mode == 10) ?
            adcs_runtime::MotorCheckIo::Feedback::Healthy :
            adcs_runtime::MotorCheckIo::Feedback::Waiting;
    }
    static const char* feedback_detail(
        void* context, const adcs_runtime::MoteusMotorCheckProfile&, bool,
        std::uint8_t, std::uint8_t expected_mode, std::uint64_t, std::uint64_t) {
        const auto& self = *static_cast<FakeCan*>(context);
        if (self.feedback_not_newer_than_command && expected_mode == 10)
            return "X_FEEDBACK_NOT_NEWER_THAN_COMMAND";
        return self.startup_mode_mismatch && expected_mode == 10 ?
            "X_CONTROLLER_MODE_MISMATCH" : "FEEDBACK_HEALTHY";
    }
    static std::uint64_t now(void* context) {
        return static_cast<FakeCan*>(context)->time_us;
    }
    static std::uint64_t feedback_timestamp(void* context, std::uint8_t) {
        return static_cast<FakeCan*>(context)->time_us;
    }
    static bool set_feedback_freshness(void* context, std::uint64_t timeout_us) {
        static_cast<FakeCan*>(context)->freshness_timeout_us = timeout_us;
        return timeout_us > 0;
    }
    static const char* send_detail(void* context) {
        return static_cast<FakeCan*>(context)->send_failure_detail;
    }
    adcs_runtime::MotorCheckCanOutput io() {
        return {this, send, feedback, now, feedback_timestamp, set_feedback_freshness,
                feedback_detail, send_detail};
    }
};

adcs_runtime::MoteusMotorCheckProfile test_profile() {
    adcs_runtime::MoteusMotorCheckProfile profile{};
    profile.profile_verified = true;
    profile.mapping_verified = true;
    profile.output_limit_verified = true;
    profile.stop_behavior_verified = true;
    profile.nodes = {1, 1, 1};
    profile.buses = {0, 1, 2};
    profile.commandable_wheel_mask = 0x07;
    profile.verified_motor_continuous_current_limit_a = {5.0, 5.0, 5.0};
    profile.safe_max_current_a = {0.5, 0.5, 0.5};
    profile.safe_max_percent = 10;
    profile.feedback_max_age_us = 100'000;
    profile.stop_confirmation_timeout_us = 300'000;
    profile.stop_confirmation_dwell_us = 100'000;
    profile.preflight_idle_current_limit_a = 0.1;
    profile.stop_speed_tolerance_rad_s = 0.1;
    profile.minimum_input_voltage_v = 18.0;
    profile.maximum_input_voltage_v = 25.2;
    profile.maximum_output_speed_rad_s = 100.0;
    profile.velocity_profile_verified = true;
    profile.wheel_radians_per_output_turn = {6.283185307179586, 6.283185307179586,
                                              6.283185307179586};
    profile.velocity_acceleration_limit_turns_s2 = {2.0, 2.0, 2.0};
    profile.velocity_torque_limit_nm = {0.05, 0.05, 0.05};
    profile.maximum_wheel_rpm = 3000.0;
    return profile; // host fixture only; no board profile is changed
}
}  // namespace

extern "C" int xSemaphoreTake(SemaphoreHandle_t handle, unsigned) {
    auto& lock = *static_cast<FakeLock*>(handle);
    if (lock.held) return 0;
    lock.held = true;
    return pdTRUE;
}

extern "C" int xSemaphoreGive(SemaphoreHandle_t handle) {
    auto& lock = *static_cast<FakeLock*>(handle);
    if (!lock.held) return 0;
    lock.held = false;
    return pdTRUE;
}

int main() {
    FakeCan can;
    FakeLock output_lock, state_lock, stabilization_lock;
    std::atomic<bool> link_lost{false};
    adcs_runtime::MotorCheckRuntime runtime(test_profile(), can.io(), link_lost,
                                            &output_lock, &state_lock, &stabilization_lock);
    auto handler = runtime.handler();
    CHECK(handler.start && handler.abort && handler.status && handler.link_lost);
    adcs_tmtc::MotorCheckStatus status{};
    adcs_tmtc::CommandReject reject{};
    CHECK(!handler.start(handler.context, 10, status, reject));
    CHECK(reject==adcs_tmtc::CommandReject::NotAllowedNow); // no accepted safe battery sample yet
    runtime.set_battery_safe(true);
    CHECK(handler.start(handler.context, 10, status, reject));
    CHECK(runtime.actuator_busy());
    CHECK(runtime.sequencer.state() == adcs_runtime::MotorCheckState::Running);
    handler.link_lost(handler.context);
    CHECK(link_lost.load());
    CHECK(runtime.sequencer.state() == adcs_runtime::MotorCheckState::Stopping);
    CHECK(can.stops == 3);
    can.time_us = 50'000;
    runtime.poll(can.time_us);
    CHECK(runtime.sequencer.state() == adcs_runtime::MotorCheckState::Stopping);
    can.time_us = 150'000;
    runtime.poll(can.time_us);
    CHECK(runtime.sequencer.state() == adcs_runtime::MotorCheckState::Aborted);
    CHECK(runtime.sequencer.stop_confirmed());
    CHECK(!runtime.actuator_busy());
    CHECK(handler.status(handler.context, status));
    CHECK(status.state == adcs_tmtc::MotorCheckWireState::Aborted);
    CHECK(!output_lock.held && !state_lock.held && !stabilization_lock.held);

    FakeCan waiting_can;
    FakeLock output2, state2, stabilization2;
    std::atomic<bool> lost2{false};
    adcs_runtime::MotorCheckRuntime waiting(test_profile(), waiting_can.io(), lost2,
                                            &output2, &state2, &stabilization2);
    waiting.set_battery_safe(true);
    auto waiting_handler = waiting.handler();
    CHECK(waiting_handler.start(waiting_handler.context, 10, status, reject));
    waiting_handler.link_lost(waiting_handler.context);
    waiting_can.feedback_ready = false;
    waiting.poll(200'000);
    CHECK(waiting.sequencer.state() == adcs_runtime::MotorCheckState::Stopping);
    waiting.poll(301'000);
    CHECK(waiting.sequencer.state() == adcs_runtime::MotorCheckState::Fault);
    CHECK(waiting.sequencer.stop_unconfirmed());
    CHECK(waiting_handler.status(waiting_handler.context, status));
    CHECK(status.state == adcs_tmtc::MotorCheckWireState::Fault);
    CHECK(std::strcmp(status.detail, "Stop fault; stop not confirmed") == 0);
    CHECK(!output2.held && !state2.held && !stabilization2.held);

    FakeCan critical_can;
    FakeLock critical_output, critical_state, critical_stabilization;
    std::atomic<bool> critical_link_lost{false};
    adcs_runtime::MotorCheckRuntime critical(test_profile(), critical_can.io(), critical_link_lost,
        &critical_output, &critical_state, &critical_stabilization, false, true);
    auto critical_rpm_handler=critical.wheel_rpm_handler();
    critical_output.held=true;
    CHECK(!critical.critical_shutdown()); // failed output lock leaves the shutdown request pending
    critical_output.held=false;
    CHECK(critical.critical_shutdown());  // next attempt sends all three STOP frames
    CHECK(critical_can.stops==3);
    CHECK(!critical_rpm_handler.set_target(critical_rpm_handler.context,1,600.0,reject));
    CHECK(reject==adcs_tmtc::CommandReject::NotAllowedNow);
    critical.set_battery_safe(true); // caller supplies only the qualified >21 V state
    critical.poll(critical_can.time_us); // first post-STOP sample starts the idle dwell
    CHECK(!critical_rpm_handler.set_target(critical_rpm_handler.context,1,600.0,reject));
    critical_can.time_us += 100'000;
    critical.poll(critical_can.time_us); // fresh mode-0 feedback confirms the critical STOP
    critical_rpm_handler = critical.wheel_rpm_handler();
    CHECK(critical_rpm_handler.set_target(critical_rpm_handler.context, 1, 600.0, reject));
    CHECK(reject==adcs_tmtc::CommandReject::None); // safe recovery unlocks a new explicit command
    CHECK(!critical_output.held && !critical_state.held && !critical_stabilization.held);
    CHECK(!critical_output.held&&!critical_state.held);

    FakeCan critical_timeout_can;
    critical_timeout_can.feedback_ready = false;
    FakeLock critical_timeout_output, critical_timeout_state, critical_timeout_stabilization;
    std::atomic<bool> critical_timeout_link_lost{false};
    adcs_runtime::MotorCheckRuntime critical_timeout(test_profile(), critical_timeout_can.io(),
        critical_timeout_link_lost, &critical_timeout_output, &critical_timeout_state,
        &critical_timeout_stabilization, false, true);
    auto critical_timeout_rpm = critical_timeout.wheel_rpm_handler();
    CHECK(critical_timeout.critical_shutdown());
    critical_timeout.set_battery_safe(true);
    critical_timeout.poll(critical_timeout_can.time_us);
    critical_timeout_can.time_us += 300'000;
    critical_timeout.poll(critical_timeout_can.time_us); // missing STOP feedback times out
    CHECK(!critical_timeout_rpm.set_target(critical_timeout_rpm.context, 1, 600.0, reject));
    CHECK(reject == adcs_tmtc::CommandReject::NotAllowedNow);
    CHECK(std::strcmp(critical_timeout_rpm.last_rejection_detail(
                          critical_timeout_rpm.context),
                      "BATTERY_CRITICAL_LATCHED") == 0);
    CHECK(critical_timeout_rpm.stop_all(critical_timeout_rpm.context, reject));
    critical_timeout_can.feedback_ready = true;
    critical_timeout_can.time_us += 1'000;
    critical_timeout.poll(critical_timeout_can.time_us);
    CHECK(!critical_timeout_rpm.set_target(critical_timeout_rpm.context, 1, 600.0, reject));
    CHECK(std::strcmp(critical_timeout_rpm.last_rejection_detail(
                          critical_timeout_rpm.context),
                      "BATTERY_CRITICAL_LATCHED") == 0); // STOP cannot clear critical battery lock

    FakeCan rpm_can;
    FakeLock rpm_output, rpm_state, rpm_stabilization;
    std::atomic<bool> rpm_link_lost{false};
    adcs_runtime::MotorCheckRuntime rpm_runtime(test_profile(), rpm_can.io(), rpm_link_lost,
        &rpm_output, &rpm_state, &rpm_stabilization, false, true);
    CHECK(!rpm_runtime.handler().start); // separate profile gate for the current-based check
    auto rpm_handler = rpm_runtime.wheel_rpm_handler();
    CHECK(rpm_handler.set_target && rpm_handler.stop_all && rpm_handler.link_lost);
    CHECK(rpm_handler.get_feedback_timeout && rpm_handler.set_feedback_timeout);
    CHECK(rpm_handler.maximum_rpm == 3000.0);
    CHECK(!rpm_handler.set_target(rpm_handler.context, 0, 500.0, reject));
    CHECK(reject == adcs_tmtc::CommandReject::OutOfRange); // TMTC wheel indices are 1-based
    CHECK(!rpm_handler.set_target(rpm_handler.context, 1, 500.0, reject));
    CHECK(reject == adcs_tmtc::CommandReject::NotAllowedNow); // no accepted battery sample
    CHECK(std::strcmp(rpm_handler.last_rejection_detail(rpm_handler.context),
                      "BATTERY_NOT_CONFIRMED_SAFE") == 0);
    rpm_runtime.set_battery_safe(true);
    std::uint16_t active_timeout_ms = 0;
    CHECK(rpm_handler.get_feedback_timeout(rpm_handler.context, active_timeout_ms, reject));
    CHECK(active_timeout_ms == 100);
    CHECK(rpm_handler.set_feedback_timeout(rpm_handler.context, 1250, active_timeout_ms, reject));
    CHECK(active_timeout_ms == 1250 && rpm_can.freshness_timeout_us == 1'250'000);
    CHECK(rpm_handler.set_target(rpm_handler.context, 1, 1200.0, reject)); // Wheel X -> slot 0
    CHECK(reject == adcs_tmtc::CommandReject::None);
    CHECK(rpm_can.last_bus == 0 && (rpm_can.last_frame.id & 0x7fU) == 1);
    const auto rpm_target_started_us = rpm_can.time_us;
    rpm_can.feedback_not_newer_than_command = true;
    rpm_can.time_us += 50'000;
    rpm_runtime.poll(rpm_can.time_us); // no post-command sample yet; host/local refresh remains active
    rpm_can.time_us += 10'000;
    CHECK(rpm_handler.set_target(rpm_handler.context, 1, 1200.0, reject));
    CHECK(reject == adcs_tmtc::CommandReject::None); // same-target keepalive waits for first new sample
    CHECK(rpm_can.last_feedback_after_us == rpm_target_started_us);
    CHECK(!rpm_handler.set_target(rpm_handler.context, 1, 600.0, reject));
    CHECK(reject == adcs_tmtc::CommandReject::NotAllowedNow); // no target change before feedback
    CHECK(std::strcmp(rpm_handler.last_rejection_detail(rpm_handler.context),
                      "X_FEEDBACK_NOT_NEWER_THAN_COMMAND") == 0);
    rpm_can.feedback_not_newer_than_command = false;
    rpm_can.time_us += 40'000;
    rpm_runtime.poll(rpm_can.time_us); // fresh post-command feedback becomes available
    rpm_can.time_us += 10'000;
    CHECK(rpm_handler.set_target(rpm_handler.context, 1, 1200.0, reject));
    CHECK(reject == adcs_tmtc::CommandReject::None);
    rpm_can.send_result = motor_transport::BusResult::Busy;
    CHECK(!rpm_handler.set_target(rpm_handler.context, 1, 600.0, reject));
    CHECK(reject == adcs_tmtc::CommandReject::NotAllowedNow);
    CHECK(std::strcmp(rpm_handler.last_rejection_detail(rpm_handler.context),
                      "CAN_TX_FIFO_FULL") == 0);
    rpm_can.send_result = motor_transport::BusResult::Ok;
    CHECK(rpm_runtime.actuator_busy());
    const auto commands_after_set = rpm_can.commands;
    rpm_can.time_us += 50'000;
    rpm_runtime.poll(rpm_can.time_us);
    CHECK(rpm_can.commands == commands_after_set + 1); // Cube-local watchdog refresh
    CHECK(rpm_handler.stop_all(rpm_handler.context, reject));
    CHECK(rpm_can.stops >= 3);
    rpm_can.time_us += 1'000;
    rpm_runtime.poll(rpm_can.time_us);
    CHECK(rpm_runtime.actuator_busy()); // one near-zero reply starts the stop dwell
    rpm_can.time_us += 100'000;
    rpm_runtime.poll(rpm_can.time_us);
    CHECK(!rpm_runtime.actuator_busy()); // shared feedback confirms mode 0
    CHECK(!rpm_output.held && !rpm_state.held && !rpm_stabilization.held);

    // The controller can report mode 0 briefly after the initial velocity
    // frame. A target refresh is allowed during the bounded fresh-feedback
    // startup window, then must be rejected if mode 10 never arrives.
    FakeCan transition_can;
    FakeLock transition_output, transition_state, transition_stabilization;
    std::atomic<bool> transition_lost{false};
    adcs_runtime::MotorCheckRuntime transition(test_profile(), transition_can.io(),
        transition_lost, &transition_output, &transition_state,
        &transition_stabilization, false, true);
    transition.set_battery_safe(true);
    auto transition_handler = transition.wheel_rpm_handler();
    CHECK(transition_handler.set_target(transition_handler.context, 1, 1200.0, reject));
    transition_can.startup_mode_mismatch = true;
    transition_can.time_us += 50'000;
    CHECK(transition_handler.set_target(transition_handler.context, 1, 1200.0, reject));
    CHECK(transition_can.commands == 2);

    // The telemetry validator and its detail callback copy snapshots in
    // separate critical sections. A short lock race can return Waiting first
    // and Healthy for the detail read. The runtime must fully revalidate once
    // before rejecting a repeated setpoint, rather than issuing a false stop.
    FakeCan snapshot_race_can;
    FakeLock snapshot_race_output, snapshot_race_state, snapshot_race_stabilization;
    std::atomic<bool> snapshot_race_lost{false};
    adcs_runtime::MotorCheckRuntime snapshot_race(test_profile(), snapshot_race_can.io(),
        snapshot_race_lost, &snapshot_race_output, &snapshot_race_state,
        &snapshot_race_stabilization, false, true);
    snapshot_race.set_battery_safe(true);
    auto snapshot_race_handler = snapshot_race.wheel_rpm_handler();
    CHECK(snapshot_race_handler.set_target(snapshot_race_handler.context, 1, 1200.0, reject));
    snapshot_race_can.feedback_waits_once_then_is_healthy = true;
    snapshot_race_can.time_us += 50'000;
    CHECK(snapshot_race_handler.set_target(snapshot_race_handler.context, 1, 1200.0, reject));
    CHECK(reject == adcs_tmtc::CommandReject::None);
    CHECK(snapshot_race_can.commands == 2);
    CHECK(!snapshot_race_output.held && !snapshot_race_state.held &&
          !snapshot_race_stabilization.held);
    transition_can.time_us += 100'001;
    CHECK(!transition_handler.set_target(transition_handler.context, 1, 1200.0, reject));
    CHECK(reject == adcs_tmtc::CommandReject::NotAllowedNow);
    CHECK(transition_can.commands == 2);

    // The observation task can capture `now`, spend time polling sensors,
    // then call motor_check.poll after a concurrent command handler has
    // started a velocity command. A stale caller timestamp must not be
    // mistaken for a clock rollback and trip the feedback stop immediately.
    FakeCan delayed_poll_can;
    FakeLock delayed_poll_output, delayed_poll_state, delayed_poll_stabilization;
    std::atomic<bool> delayed_poll_link_lost{false};
    adcs_runtime::MotorCheckRuntime delayed_poll(test_profile(), delayed_poll_can.io(),
        delayed_poll_link_lost, &delayed_poll_output, &delayed_poll_state,
        &delayed_poll_stabilization, false, true);
    delayed_poll.set_battery_safe(true);
    auto delayed_poll_handler = delayed_poll.wheel_rpm_handler();
    delayed_poll_can.time_us = 10'000;
    CHECK(delayed_poll_handler.set_target(delayed_poll_handler.context, 1, 1200.0, reject));
    delayed_poll_can.startup_mode_mismatch = true;
    delayed_poll_can.time_us = 20'000;
    delayed_poll.poll(9'000); // captured before command acceptance
    CHECK(delayed_poll.actuator_busy());
    CHECK(delayed_poll_can.stops == 0);
    delayed_poll_can.startup_mode_mismatch = false;
    delayed_poll_can.time_us = 30'000;
    delayed_poll.poll(25'000);
    CHECK(delayed_poll.actuator_busy()); // active until explicit stop/lease expiry
    CHECK(delayed_poll_can.stops == 0);

    rpm_can.send_result = motor_transport::BusResult::Busy;
    CHECK(!rpm_handler.stop_all(rpm_handler.context, reject));
    CHECK(reject == adcs_tmtc::CommandReject::NotAllowedNow);
    CHECK(std::strcmp(rpm_handler.last_rejection_detail(rpm_handler.context),
                      "CAN_TX_FIFO_FULL") == 0);
    rpm_can.send_result = motor_transport::BusResult::Ok;

    FakeCan stale_can;
    FakeLock stale_output, stale_state, stale_stabilization;
    std::atomic<bool> stale_link_lost{false};
    adcs_runtime::MotorCheckRuntime stale(test_profile(), stale_can.io(), stale_link_lost,
        &stale_output, &stale_state, &stale_stabilization, false, true);
    stale.set_battery_safe(true);
    const auto stale_handler = stale.wheel_rpm_handler();
    const bool stale_started = stale_handler.set_target(stale_handler.context, 1, 900.0, reject);
    CHECK(stale_started);
    stale_can.feedback_ready = false;
    stale_can.time_us += 101'000;
    stale.poll(stale_can.time_us);
    CHECK(stale_can.stops >= 3); // missing measured feedback forces stop
    CHECK(stale.actuator_busy()); // stop remains pending until feedback or timeout
    stale_can.time_us += 301'000;
    stale.poll(stale_can.time_us);
    CHECK(!stale_handler.set_target(stale_handler.context, 1, 600.0, reject));
    CHECK(reject == adcs_tmtc::CommandReject::NotAllowedNow);
    CHECK(std::strcmp(stale_handler.last_rejection_detail(stale_handler.context),
                      "STOP_CONFIRMATION_TIMEOUT") == 0);
    CHECK(stale_handler.stop_all(stale_handler.context, reject));
    CHECK(reject == adcs_tmtc::CommandReject::None);
    stale_can.feedback_ready = true;
    stale_can.time_us += 1'000;
    stale.poll(stale_can.time_us); // first distinct post-STOP sample starts measured dwell
    stale_can.time_us += 100'000;
    stale.poll(stale_can.time_us); // second sample completes the configured stop dwell
    CHECK(stale_handler.set_target(stale_handler.context, 1, 600.0, reject));
    CHECK(reject == adcs_tmtc::CommandReject::None); // non-critical stop fault re-armed
    CHECK(!stale_output.held && !stale_state.held && !stale_stabilization.held);
    return failures ? 1 : 0;
}
