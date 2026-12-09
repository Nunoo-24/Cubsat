#include "adcs_runtime/features/motor_check/motor_check.hpp"
#include "adcs_runtime/features/motor_check/moteus_motor_check_output.hpp"
#include "adcs_runtime/connection.hpp"

#include <array>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace {
int failures = 0;
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #x); ++failures; } } while (false)

struct FakeOutput {
    std::vector<std::pair<unsigned, unsigned>> powered;
    std::vector<unsigned> stopped;
    int fail_power_at = -1;
    int fail_stop_wheel = -1;
    bool preflight_ok = true;
    adcs_runtime::MotorCheckIo::Feedback feedback_result =
        adcs_runtime::MotorCheckIo::Feedback::Healthy;
    std::vector<std::uint32_t> durations;
    static bool power(void* p, std::uint8_t wheel, std::uint8_t percent, std::uint32_t duration) {
        auto& self = *static_cast<FakeOutput*>(p);
        self.powered.emplace_back(wheel, percent);
        self.durations.push_back(duration);
        return static_cast<int>(self.powered.size()) != self.fail_power_at;
    }
    static bool stop(void* p, std::uint8_t wheel) {
        auto& self = *static_cast<FakeOutput*>(p);
        self.stopped.push_back(wheel);
        return static_cast<int>(wheel) != self.fail_stop_wheel;
    }
    static adcs_runtime::MotorCheckIo::Feedback preflight(void* p, std::uint64_t) {
        return static_cast<FakeOutput*>(p)->preflight_ok
            ? adcs_runtime::MotorCheckIo::Feedback::Healthy
            : adcs_runtime::MotorCheckIo::Feedback::Fault;
    }
    static adcs_runtime::MotorCheckIo::Feedback feedback(void* p, std::uint8_t,
            std::uint8_t, std::uint64_t, std::uint64_t) {
        return static_cast<FakeOutput*>(p)->feedback_result;
    }
    adcs_runtime::MotorCheckIo io() { return {this, power, stop, preflight, feedback,
                                              100'000, 300'000}; }
};

void feedback_timeout_can_change_only_while_motor_check_is_idle() {
    FakeOutput fake;
    adcs_runtime::MotorCheckConfig config{true, true, true, true, 50};
    adcs_runtime::MotorCheck check(config, fake.io());
    CHECK(check.state() == adcs_runtime::MotorCheckState::Idle);
    CHECK(check.set_feedback_timeout_us(1'250'000));
    CHECK(!check.set_feedback_timeout_us(0));
    CHECK(check.start(10, 0));
    CHECK(!check.set_feedback_timeout_us(500'000));
}

struct FakeCanOutput {
    std::vector<motor_transport::Frame> frames;
    std::vector<std::uint8_t> buses;
    motor_transport::BusResult result = motor_transport::BusResult::Ok;
    std::vector<motor_transport::Frame> replies;
    std::size_t next_reply = 0;
    std::uint64_t time_us = 0;
    std::uint64_t feedback_sample_us = 0;
    bool advance_feedback_sample = true;
    std::uint8_t reply_mode = 0, reply_fault = 0;
    bool auto_reply = true;
    std::uint64_t last_feedback_after_us = 0;
    std::uint8_t last_feedback_expected_mode = 0;
    adcs_runtime::MotorCheckIo::Feedback feedback_result =
        adcs_runtime::MotorCheckIo::Feedback::Healthy;
    static motor_transport::BusResult send(void* p, std::uint8_t bus, const motor_transport::Frame& frame) {
        auto& self = *static_cast<FakeCanOutput*>(p);
        self.buses.push_back(bus);
        self.frames.push_back(frame);
        if (self.auto_reply && frame.size >= 6 && frame.data[0] == 0x11 &&
            frame.data[2] == 0x1d) {
            motor_transport::Frame reply;
            const auto node = static_cast<std::uint8_t>(frame.id & 0x7fU);
            const auto host = static_cast<std::uint8_t>((frame.id >> 8U) & 0x7fU);
            reply.id = (static_cast<std::uint32_t>(node) << 8U) | host;
            reply.size = 12;
            const std::uint8_t data[] = {0x21, 0, self.reply_mode, 0x2d, 2, 0, 0, 0,
                                         0, 0x21, 0x0f, self.reply_fault};
            std::memcpy(reply.data.data(), data, sizeof(data));
            self.replies.push_back(reply);
        }
        return self.result;
    }
    static motor_transport::BusResult receive(void* p, std::uint8_t,
                                              motor_transport::Frame& frame) {
        auto& self = *static_cast<FakeCanOutput*>(p);
        if (self.next_reply >= self.replies.size()) return motor_transport::BusResult::Empty;
        frame = self.replies[self.next_reply++];
        return motor_transport::BusResult::Ok;
    }
    static std::uint64_t now(void* p) { return static_cast<FakeCanOutput*>(p)->time_us; }
    static std::uint64_t feedback_timestamp(void* p, std::uint8_t) {
        return static_cast<FakeCanOutput*>(p)->feedback_sample_us;
    }
    static void wait_1ms(void* p) { static_cast<FakeCanOutput*>(p)->time_us += 1'000; }
    static adcs_runtime::MotorCheckIo::Feedback feedback(void* p,
            const adcs_runtime::MoteusMotorCheckProfile&, bool, std::uint8_t,
            std::uint8_t expected_mode, std::uint64_t after_us, std::uint64_t now_us) {
        auto& self = *static_cast<FakeCanOutput*>(p);
        self.last_feedback_after_us = after_us;
        self.last_feedback_expected_mode = expected_mode;
        if (self.advance_feedback_sample &&
            self.feedback_result == adcs_runtime::MotorCheckIo::Feedback::Healthy)
            self.feedback_sample_us = now_us;
        return self.feedback_result;
    }
    adcs_runtime::MotorCheckCanOutput io() {
        return {this, send, feedback, now, feedback_timestamp};
    }
};

struct UsbMotorHarness {
    explicit UsbMotorHarness(const adcs_runtime::MoteusMotorCheckProfile& profile)
        : output(profile, can.io()), sequencer(output.sequencer_config(), output.io()) {}

    adcs_tmtc::MotorCheckHandler handler() {
        return {this, output.safe_max_percent(), start, abort, status, link_lost};
    }
    static bool start(void* p, std::uint8_t power, adcs_tmtc::MotorCheckStatus& status,
                      adcs_tmtc::CommandReject& reject) {
        auto& self = *static_cast<UsbMotorHarness*>(p);
        const bool ok = self.sequencer.start(power, self.now_us);
        self.fill(status);
        reject = ok ? adcs_tmtc::CommandReject::None : adcs_tmtc::CommandReject::NotAllowedNow;
        return ok;
    }
    static bool abort(void* p, adcs_tmtc::MotorCheckStatus& status,
                      adcs_tmtc::CommandReject& reject) {
        auto& self = *static_cast<UsbMotorHarness*>(p);
        if (self.sequencer.state() != adcs_runtime::MotorCheckState::Running) {
            reject = adcs_tmtc::CommandReject::NotAllowedNow;
            self.fill(status);
            return false;
        }
        self.sequencer.abort();
        self.fill(status);
        reject = adcs_tmtc::CommandReject::None;
        return true;
    }
    static bool status(void* p, adcs_tmtc::MotorCheckStatus& status) {
        static_cast<UsbMotorHarness*>(p)->fill(status);
        return true;
    }
    static void link_lost(void* p) {
        static_cast<UsbMotorHarness*>(p)->sequencer.link_lost();
    }
    void fill(adcs_tmtc::MotorCheckStatus& status) const {
        const auto state = sequencer.state();
        status.state = (state == adcs_runtime::MotorCheckState::Running ||
                        state == adcs_runtime::MotorCheckState::Stopping)
            ? adcs_tmtc::MotorCheckWireState::Running
            : state == adcs_runtime::MotorCheckState::Complete
                ? adcs_tmtc::MotorCheckWireState::Complete
                : state == adcs_runtime::MotorCheckState::Aborted
                    ? adcs_tmtc::MotorCheckWireState::Aborted
                    : state == adcs_runtime::MotorCheckState::Fault
                        ? adcs_tmtc::MotorCheckWireState::Fault : adcs_tmtc::MotorCheckWireState::Idle;
        status.motor_number = (state == adcs_runtime::MotorCheckState::Running ||
                               state == adcs_runtime::MotorCheckState::Stopping)
            ? static_cast<std::uint8_t>(sequencer.active_wheel() + 1) : 0;
        status.power_percent = sequencer.power_percent();
        status.detail = state == adcs_runtime::MotorCheckState::Running ? "running" : "not running";
    }

    FakeCanOutput can;
    adcs_runtime::MoteusMotorCheckOutput output;
    adcs_runtime::MotorCheck sequencer;
    std::uint64_t now_us = 0;
};

void poll_until(adcs_runtime::MotorCheck& check, std::uint64_t from, std::uint64_t to) {
    while (from + 50'000 < to) {
        from += 50'000;
        check.poll(from);
    }
    check.poll(to);
}

std::uint64_t poll_until_complete(adcs_runtime::MotorCheck& check,std::uint64_t from) {
    const auto limit=from+4'000'000;
    for(auto now=from+50'000;now<=limit;now+=50'000){
        check.poll(now);
        if(check.state()==adcs_runtime::MotorCheckState::Complete)return now;
        if(check.state()==adcs_runtime::MotorCheckState::Fault)return now;
    }
    return limit;
}

adcs_runtime::MotorCheckConfig verified_config(std::uint8_t ceiling = 30) {
    return {true, true, true, true, ceiling};
}

void mark_hardware_sample(adcs::SampleMeta& meta, std::uint64_t timestamp_us) {
    meta = {timestamp_us, adcs::ClockDomain::Monotonic, adcs::DataSource::Hardware,
            adcs::SampleValidity::Valid, 1};
}

adcs::WheelSpeedSample valid_wheel_speeds(std::uint64_t timestamp_us) {
    adcs::WheelSpeedSample sample{};
    mark_hardware_sample(sample.meta, timestamp_us);
    sample.sample_valid.fill(true);
    sample.sample_timestamp_us.fill(timestamp_us);
    return sample;
}

adcs::MotorDiagnosticSample valid_motor_diagnostics(std::uint64_t timestamp_us) {
    adcs::MotorDiagnosticSample sample{};
    mark_hardware_sample(sample.meta, timestamp_us);
    sample.sample_valid.fill(true);
    sample.sample_timestamp_us.fill(timestamp_us);
    sample.valid_fields.fill(static_cast<std::uint8_t>(
        adcs::kMotorDiagQCurrentValid | adcs::kMotorDiagVoltageValid));
    sample.input_voltage_v.fill(22.2);
    return sample;
}
}

int main() {
    using namespace adcs_runtime;

    FakeOutput no_output;
    MotorCheck disabled({}, no_output.io());
    CHECK(disabled.state() == MotorCheckState::Disabled);
    CHECK(!disabled.start(10, 0) && no_output.powered.empty());
    auto partial = verified_config(); partial.mapping_verified = false;
    MotorCheck unverified(partial, no_output.io());
    CHECK(unverified.state() == MotorCheckState::Disabled);
    CHECK(!unverified.start(10, 0) && no_output.powered.empty());
    MotorCheck invalid_ceiling(verified_config(51), no_output.io());
    CHECK(invalid_ceiling.state() == MotorCheckState::Disabled);
    CHECK(!invalid_ceiling.start(10, 0) && no_output.powered.empty());
    FakeOutput missing_feedback;
    auto missing_feedback_io = missing_feedback.io();
    missing_feedback_io.feedback = nullptr;
    MotorCheck no_feedback_config(verified_config(), missing_feedback_io);
    CHECK(no_feedback_config.state() == MotorCheckState::Disabled);
    CHECK(!no_feedback_config.start(10, 0) && missing_feedback.powered.empty());
    auto missing_coast_io = missing_feedback.io();
    missing_coast_io.stop_confirmation_timeout_us = 0;
    MotorCheck no_coast_config(verified_config(), missing_coast_io);
    CHECK(no_coast_config.state() == MotorCheckState::Disabled);

    FakeOutput failed_preflight;
    failed_preflight.preflight_ok = false;
    MotorCheck preflight_check(verified_config(), failed_preflight.io());
    CHECK(!preflight_check.start(10, 0) && failed_preflight.powered.empty());
    CHECK(preflight_check.fault() == MotorCheckFault::Feedback);

    FakeOutput lost_feedback;
    MotorCheck feedback_fault(verified_config(), lost_feedback.io());
    CHECK(feedback_fault.start(10, 0));
    lost_feedback.feedback_result = MotorCheckIo::Feedback::Fault;
    feedback_fault.poll(50'000);
    CHECK(feedback_fault.state() == MotorCheckState::Stopping);
    feedback_fault.poll(100'000);
    CHECK(feedback_fault.state() == MotorCheckState::Fault &&
          feedback_fault.fault() == MotorCheckFault::Feedback &&
          feedback_fault.stop_unconfirmed() &&
          lost_feedback.stopped.size() == 3);

    FakeOutput stale_feedback;
    MotorCheck stale_check(verified_config(), stale_feedback.io());
    CHECK(stale_check.start(10, 0));
    stale_feedback.feedback_result = MotorCheckIo::Feedback::Waiting;
    stale_check.poll(50'000);
    stale_check.poll(100'000);
    CHECK(stale_check.state() == MotorCheckState::Stopping);
    stale_check.poll(400'000);
    CHECK(stale_check.state() == MotorCheckState::Fault &&
          stale_check.fault() == MotorCheckFault::Feedback &&
          stale_check.stop_unconfirmed() &&
          stale_feedback.stopped.size() == 3);

    FakeOutput output;
    MotorCheck check(verified_config(), output.io());
    CHECK(check.state() == MotorCheckState::Idle);
    CHECK(!check.start(11, 100)); // first run is capped at 10%
    CHECK(output.powered.empty());
    CHECK(check.start(10, 100));
    CHECK(output.powered.size() == 1 && output.powered[0] == std::make_pair(0U, 10U));
    CHECK(output.durations[0] == 100'000);
    CHECK(!check.start(10, 101)); // no overlapping runs
    poll_until(check, 100, 1'000'099);
    CHECK(output.stopped.empty() && output.powered.size() == 20);
    check.poll(1'000'100);
    CHECK(output.stopped.back() == 0 && check.state() == MotorCheckState::Stopping &&
          output.powered.size() == 20);
    const auto completed_at=poll_until_complete(check,1'000'100);
    CHECK(check.state() == MotorCheckState::Complete);
    CHECK(check.completed_runs() == 1 && output.powered.size() == 60 && output.stopped.size() == 3);
    CHECK(output.durations == std::vector<std::uint32_t>(60, 100'000));
    CHECK(!check.start(21, completed_at+1)); // only +10 points after a completed run
    CHECK(check.start(20, completed_at+1));
    check.abort();
    CHECK(check.state() == MotorCheckState::Stopping && check.completed_runs() == 1);
    CHECK(output.stopped.size() == 6 && output.stopped[3] == 0 && output.stopped[4] == 1 && output.stopped[5] == 2);
    check.poll(completed_at+50'001);
    CHECK(check.state() == MotorCheckState::Aborted);
    CHECK(!check.start(21, completed_at+100'000));
    CHECK(check.start(20, completed_at+100'001));
    check.link_lost();
    CHECK(check.state() == MotorCheckState::Stopping && output.stopped.size() == 9);
    check.link_lost(); // repeated disconnect notifications do not restart the stop timer
    CHECK(output.stopped.size() == 9);
    check.poll(completed_at+150'001);
    CHECK(check.state() == MotorCheckState::Aborted);

    // The next ceiling advances from the last successful power, not from the
    // run count. Aborted sequences never earn a higher power ceiling.
    FakeOutput conservative_output;
    MotorCheck conservative(verified_config(), conservative_output.io());
    CHECK(conservative.start(5, 0));
    const auto conservative_complete=poll_until_complete(conservative,0);
    CHECK(conservative.state() == MotorCheckState::Complete);
    CHECK(!conservative.start(16, conservative_complete+1)); // last success 5%, so ceiling is 15%
    CHECK(conservative.start(15, conservative_complete+1));
    conservative.abort();
    conservative.poll(conservative_complete+50'001);
    CHECK(!conservative.start(16, conservative_complete+100'000)); // aborted run cannot raise the ceiling
    CHECK(conservative.start(15, conservative_complete+100'001));
    poll_until(conservative, conservative_complete+100'001,
               conservative_complete+1'100'001);
    poll_until(conservative, conservative_complete+1'100'001,
               conservative_complete+1'200'000);
    conservative.controller_fault();
    CHECK(conservative.state() == MotorCheckState::Stopping);
    conservative.poll(conservative_complete+1'250'000);
    CHECK(conservative.state() == MotorCheckState::Fault);
    CHECK(conservative.stop_confirmed());
    CHECK(!conservative.start(26, 5'200'000)); // fault remains latched

    FakeOutput ceiling_output;
    MotorCheck ceiling(verified_config(50), ceiling_output.io());
    std::uint64_t ceiling_time = 0;
    for (const std::uint8_t power : {10, 20, 30, 40}) {
        CHECK(ceiling.start(power, ceiling_time));
        ceiling_time=poll_until_complete(ceiling,ceiling_time);
        CHECK(ceiling.state() == MotorCheckState::Complete);
        ++ceiling_time;
    }
    CHECK(!ceiling.start(51, ceiling_time));
    CHECK(ceiling.start(50, ceiling_time));

    FakeOutput power_failure; power_failure.fail_power_at = 2;
    MotorCheck output_fault(verified_config(), power_failure.io());
    CHECK(output_fault.start(10, 0));
    output_fault.poll(50'000); // watchdog refresh command fails
    CHECK(output_fault.state() == MotorCheckState::Stopping);
    output_fault.poll(75'000);
    CHECK(output_fault.state() == MotorCheckState::Fault && output_fault.fault() == MotorCheckFault::Output);
    CHECK(output_fault.stop_confirmed() && !output_fault.stop_unconfirmed());
    CHECK(power_failure.stopped.size() == 3); // best-effort stop all

    FakeOutput stop_failure; stop_failure.fail_stop_wheel = 0;
    MotorCheck stop_fault(verified_config(), stop_failure.io());
    CHECK(stop_fault.start(10, 0));
    stop_fault.abort();
    CHECK(stop_fault.state() == MotorCheckState::Fault && stop_fault.fault() == MotorCheckFault::Stop);
    CHECK(stop_failure.stopped.size() >= 3); // all-stop attempt continues after first failure

    FakeOutput unconfirmed_stop;
    MotorCheck pending_abort(verified_config(), unconfirmed_stop.io());
    CHECK(pending_abort.start(10, 0));
    pending_abort.abort();
    CHECK(pending_abort.state() == MotorCheckState::Stopping);
    unconfirmed_stop.feedback_result = MotorCheckIo::Feedback::Waiting;
    pending_abort.poll(50'000);
    CHECK(pending_abort.state() == MotorCheckState::Stopping);
    pending_abort.poll(100'000);
    CHECK(pending_abort.state() == MotorCheckState::Stopping);
    pending_abort.poll(300'000);
    CHECK(pending_abort.state() == MotorCheckState::Fault &&
          pending_abort.fault() == MotorCheckFault::Stop);
    CHECK(pending_abort.stop_unconfirmed());

    FakeOutput coasting_output;
    MotorCheck coasting(verified_config(), coasting_output.io());
    CHECK(coasting.start(10, 0));
    coasting.abort();
    coasting_output.feedback_result = MotorCheckIo::Feedback::Waiting;
    coasting.poll(150'000); // longer than active feedback timeout, still in coast window
    CHECK(coasting.state() == MotorCheckState::Stopping);
    coasting_output.feedback_result = MotorCheckIo::Feedback::Healthy;
    coasting.poll(200'000);
    CHECK(coasting.state() == MotorCheckState::Aborted && coasting.stop_confirmed());

    FakeOutput clock_output;
    MotorCheck clock_fault(verified_config(), clock_output.io());
    CHECK(clock_fault.start(10, 500));
    clock_fault.poll(499);
    CHECK(clock_fault.state() == MotorCheckState::Fault && clock_fault.fault() == MotorCheckFault::Clock);
    CHECK(clock_output.stopped.size() == 3);

    FakeOutput controller_output;
    MotorCheck controller_fault(verified_config(), controller_output.io());
    CHECK(controller_fault.start(10, 0));
    controller_fault.controller_fault();
    CHECK(controller_fault.state() == MotorCheckState::Stopping);
    controller_fault.poll(50'000);
    CHECK(controller_fault.state() == MotorCheckState::Fault &&
          controller_fault.fault() == MotorCheckFault::Controller);
    CHECK(controller_fault.stop_confirmed());
    CHECK(controller_output.stopped.size() == 3);

    FakeOutput late_refresh_output;
    MotorCheck late_refresh(verified_config(), late_refresh_output.io());
    CHECK(late_refresh.start(10, 0));
    late_refresh.poll(100'000); // the command watchdog could have expired
    CHECK(late_refresh.state() == MotorCheckState::Fault &&
          late_refresh.fault() == MotorCheckFault::Clock);
    CHECK(late_refresh_output.powered.size() == 1 && late_refresh_output.stopped.size() == 3);

    MoteusMotorCheckProfile no_profile{};
    FakeCanOutput can;
    MoteusMotorCheckOutput disabled_output(no_profile, can.io());
    MotorCheck no_hardware(disabled_output.sequencer_config(), disabled_output.io());
    CHECK(!disabled_output.configured() && no_hardware.state() == MotorCheckState::Disabled);
    CHECK(!no_hardware.start(10, 0) && can.frames.empty());

    MoteusMotorCheckProfile profile{};
    profile.profile_verified = profile.mapping_verified = profile.output_limit_verified =
        profile.stop_behavior_verified = true;
    profile.nodes = {1, 1, 1};
    profile.buses = {0, 1, 2};
    profile.commandable_wheel_mask = 0x07;
    profile.host = 0;
    profile.verified_motor_continuous_current_limit_a = {5.0, 5.0, 5.0};
    profile.safe_max_current_a = {0.5, 0.5, 0.5};
    profile.safe_max_percent = 10;
    profile.feedback_max_age_us = 100'000;
    profile.stop_confirmation_timeout_us = 300'000; // test fixture, not a board approval
    profile.stop_confirmation_dwell_us = 50'000; // synthetic samples are 50 ms apart
    profile.preflight_idle_current_limit_a = 0.1;
    profile.stop_speed_tolerance_rad_s = 0.1;
    // Test-only accepted supply window; this is not the Cube's commissioning profile.
    profile.minimum_input_voltage_v = 18.0;
    profile.maximum_input_voltage_v = 25.2;
    profile.maximum_output_speed_rad_s = 100.0;
    profile.velocity_profile_verified = true;
    profile.wheel_radians_per_output_turn = {2.0 * 3.14159265358979323846,
        2.0 * 3.14159265358979323846, 2.0 * 3.14159265358979323846};
    profile.velocity_acceleration_limit_turns_s2 = {10.0, 10.0, 10.0};
    profile.velocity_torque_limit_nm = {0.1, 0.1, 0.1};
    CHECK(!moteus_wheel_speed_in_range(profile, 1.0)); // speed ceiling is deliberately unset
    auto missing_stop_dwell = profile;
    missing_stop_dwell.stop_confirmation_dwell_us = 0;
    MoteusMotorCheckOutput no_dwell_output(missing_stop_dwell, can.io());
    CHECK(!no_dwell_output.configured() && !no_dwell_output.velocity_configured());
    profile.maximum_wheel_rpm = 3000.0;
    CHECK(profile.commandable_wheel_mask == 0x07);
    CHECK(moteus_wheel_speed_in_range(profile, 3000.0 * 2.0 * 3.14159265358979323846 / 60.0));
    CHECK(!moteus_wheel_speed_in_range(profile, 3000.1 * 2.0 * 3.14159265358979323846 / 60.0));
    CHECK(moteus_input_voltage_in_range(profile, 22.2));
    CHECK(!moteus_input_voltage_in_range(profile, 7.11));
    CHECK(!moteus_input_voltage_in_range(profile, 25.3));
    CHECK(!moteus_input_voltage_in_range(profile,
          std::numeric_limits<double>::quiet_NaN()));
    CHECK(moteus_output_speed_in_range(profile, -99.0));
    CHECK(moteus_output_speed_in_range(profile, 100.0));
    CHECK(!moteus_output_speed_in_range(profile, 100.1));
    CHECK(!moteus_output_speed_in_range(profile,
          std::numeric_limits<double>::infinity()));
    auto velocity_profile = profile;
    velocity_profile.velocity_profile_verified = true;
    velocity_profile.wheel_radians_per_output_turn = {
        2.0 * 3.14159265358979323846, 2.0 * 3.14159265358979323846,
        2.0 * 3.14159265358979323846};
    velocity_profile.velocity_acceleration_limit_turns_s2 = {10.0, 10.0, 10.0};
    velocity_profile.velocity_torque_limit_nm = {0.1, 0.1, 0.1};
    FakeCanOutput velocity_can;
    MoteusMotorCheckOutput velocity_output(velocity_profile, velocity_can.io());
    CHECK(velocity_output.velocity_configured());
    CHECK(velocity_output.send_velocity_target(0, 1500.0, 100'000));
    CHECK(velocity_can.frames.size() == 1 && velocity_can.frames[0].data[2] == 10);
    // A sub-ceiling target receives no extra trajectory headroom up to 3000 RPM.
    float target_limit_turns_s = 0.0F;
    std::memcpy(&target_limit_turns_s, &velocity_can.frames[0].data[29], sizeof(float));
    CHECK(std::fabs(target_limit_turns_s - 25.0F) < 1e-6F);
    CHECK(velocity_output.send_velocity_target(0, 0.0, 100'000));
    CHECK(velocity_can.frames.size() == 2 && velocity_can.frames.back().data[2] == 10);
    CHECK(!velocity_output.send_velocity_target(0, 3000.1, 100'000));
    CHECK(!velocity_output.send_velocity_target(0, 1500.0, 100'001));
    auto absent_velocity_profile = velocity_profile;
    absent_velocity_profile.velocity_profile_verified = false;
    FakeCanOutput absent_velocity_can;
    MoteusMotorCheckOutput absent_velocity_output(absent_velocity_profile,
                                                   absent_velocity_can.io());
    CHECK(!absent_velocity_output.velocity_configured());
    CHECK(!absent_velocity_output.send_velocity_target(0, 100.0, 50'000));
    CHECK(absent_velocity_can.frames.empty());

    auto x_only_profile = velocity_profile;
    x_only_profile.commandable_wheel_mask = 0x01;
    FakeCanOutput x_only_can;
    MoteusMotorCheckOutput x_only_output(x_only_profile, x_only_can.io());
    CHECK(x_only_output.velocity_configured());
    CHECK(x_only_output.wheel_allowed(0));
    CHECK(!x_only_output.wheel_allowed(1) && !x_only_output.wheel_allowed(2));
    CHECK(x_only_output.send_velocity_target(0, 600.0, 100'000));
    CHECK(!x_only_output.send_velocity_target(1, 600.0, 100'000));
    CHECK(x_only_can.frames.size() == 1); // X-only image cannot command Y or Z
    CHECK(x_only_output.send_stop_all());
    CHECK(x_only_can.frames.size() == 2 && x_only_can.frames.back().data[2] == 0);
    CHECK(x_only_can.buses == std::vector<std::uint8_t>({0, 0}));

    adcs::WheelSpeedSample wheel_speeds{};
    adcs::MotorDiagnosticSample wheel_diag{};
    wheel_speeds.meta.source = wheel_diag.meta.source = adcs::DataSource::Hardware;
    wheel_speeds.meta.clock_domain = wheel_diag.meta.clock_domain =
        adcs::ClockDomain::Monotonic;
    wheel_speeds.meta.validity = wheel_diag.meta.validity = adcs::SampleValidity::Invalid;
    wheel_speeds.meta.epoch = wheel_diag.meta.epoch = 4;
    wheel_speeds.relative_rad_s[0] = 0.0;
    wheel_speeds.sample_valid[0] = wheel_diag.sample_valid[0] = true;
    wheel_speeds.sample_timestamp_us[0] = wheel_diag.sample_timestamp_us[0] = 1'000;
    wheel_diag.mode[0] = 0;
    wheel_diag.fault[0] = 0;
    wheel_diag.measured_q_current_a[0] = 0.0;
    wheel_diag.input_voltage_v[0] = 24.0;
    wheel_diag.valid_fields[0] = adcs::kMotorDiagQCurrentValid |
        adcs::kMotorDiagVoltageValid;
    const char* feedback_detail = nullptr;
    // X-only preflight accepts fresh per-X samples despite stale/missing Z and
    // an invalid aggregate meta (which represents the incomplete wheel set).
    CHECK(validate_moteus_motor_check_feedback(x_only_profile, true, 0, 0,
          0, 1'000, wheel_speeds, wheel_diag, &feedback_detail) == MotorCheckIo::Feedback::Healthy);
    CHECK(std::strcmp(feedback_detail, "FEEDBACK_HEALTHY") == 0);
    wheel_speeds.relative_rad_s[2] = 50.0;
    wheel_diag.sample_valid[2] = true;
    wheel_diag.fault[2] = 9;
    CHECK(validate_moteus_motor_check_feedback(x_only_profile, true, 0, 0,
          0, 1'000, wheel_speeds, wheel_diag) == MotorCheckIo::Feedback::Healthy);
    wheel_diag.mode[0] = 10;
    CHECK(validate_moteus_motor_check_feedback(x_only_profile, false, 0, 10,
          999, 1'000, wheel_speeds, wheel_diag) == MotorCheckIo::Feedback::Healthy);
    wheel_speeds.sample_valid[0] = false;
    CHECK(validate_moteus_motor_check_feedback(x_only_profile, false, 0, 10,
          999, 1'000, wheel_speeds, wheel_diag, &feedback_detail) == MotorCheckIo::Feedback::Waiting);
    CHECK(std::strcmp(feedback_detail, "X_SPEED_SAMPLE_MISSING") == 0);
    wheel_speeds.sample_valid[0] = true;
    wheel_diag.fault[0] = 3;
    CHECK(validate_moteus_motor_check_feedback(x_only_profile, false, 0, 10,
          999, 1'000, wheel_speeds, wheel_diag) == MotorCheckIo::Feedback::Fault);
    CHECK(!moteus_feedback_is_after(1'000, 1'000));
    CHECK(!moteus_feedback_is_after(999, 1'000));
    CHECK(moteus_feedback_is_after(1'001, 1'000));
    auto missing_voltage_window = profile;
    missing_voltage_window.minimum_input_voltage_v = 0.0;
    FakeCanOutput missing_voltage_can;
    MoteusMotorCheckOutput no_voltage_window_output(missing_voltage_window,
                                                     missing_voltage_can.io());
    CHECK(!no_voltage_window_output.configured());
    auto invalid_voltage_window = profile;
    invalid_voltage_window.minimum_input_voltage_v = 26.0;
    FakeCanOutput invalid_voltage_can;
    MoteusMotorCheckOutput invalid_voltage_output(invalid_voltage_window,
                                                   invalid_voltage_can.io());
    CHECK(!invalid_voltage_output.configured());
    auto missing_speed_window = profile;
    missing_speed_window.maximum_output_speed_rad_s = 0.0;
    FakeCanOutput missing_speed_can;
    MoteusMotorCheckOutput no_speed_window_output(missing_speed_window,
                                                   missing_speed_can.io());
    CHECK(!no_speed_window_output.configured());

    auto wheel_sample = valid_wheel_speeds(2'000);
    auto diagnostic_sample = valid_motor_diagnostics(2'000);
    using Feedback = MotorCheckIo::Feedback;
    CHECK(validate_moteus_motor_check_feedback(profile,true,0,0,0,2'050,
          wheel_sample,diagnostic_sample)==Feedback::Healthy);
    auto old_wheel_sample = valid_wheel_speeds(1'899);
    auto fresh_diagnostic_sample = valid_motor_diagnostics(102'050);
    CHECK(validate_moteus_motor_check_feedback(profile,true,0,0,0,102'051,
          old_wheel_sample,fresh_diagnostic_sample)==Feedback::Waiting);
    auto missing_voltage = diagnostic_sample;
    missing_voltage.valid_fields[0] &= static_cast<std::uint8_t>(~adcs::kMotorDiagVoltageValid);
    CHECK(validate_moteus_motor_check_feedback(profile,true,0,0,0,2'050,
          wheel_sample,missing_voltage)==Feedback::Waiting);
    auto low_bus_voltage = diagnostic_sample;
    low_bus_voltage.input_voltage_v[0] = 7.11;
    CHECK(validate_moteus_motor_check_feedback(profile,true,0,0,0,2'050,
          wheel_sample,low_bus_voltage)==Feedback::Fault);

    auto active_wheels = valid_wheel_speeds(2'001);
    auto active_diagnostics = valid_motor_diagnostics(2'001);
    active_diagnostics.mode[0] = 10;
    active_diagnostics.measured_q_current_a[0] = 0.5;
    active_wheels.relative_rad_s[0] = 1.0;
    CHECK(validate_moteus_motor_check_feedback(profile,false,0,10,2'000,2'050,
          active_wheels,active_diagnostics)==Feedback::Healthy);
    CHECK(validate_moteus_motor_check_feedback(profile,false,0,10,2'001,2'050,
          active_wheels,active_diagnostics)==Feedback::Waiting);
    auto overcurrent = active_diagnostics;
    overcurrent.measured_q_current_a[0] = 2.51;
    CHECK(validate_moteus_motor_check_feedback(profile,false,0,10,2'000,2'050,
          active_wheels,overcurrent)==Feedback::Healthy); // no guessed velocity-mode Q-current tripwire
    auto overspeed = active_wheels;
    overspeed.relative_rad_s[0] = 315.0;
    CHECK(validate_moteus_motor_check_feedback(profile,false,0,10,2'000,2'050,
          overspeed,active_diagnostics)==Feedback::Fault);
    auto diag_controller_fault = active_diagnostics;
    diag_controller_fault.fault[0] = 1;
    CHECK(validate_moteus_motor_check_feedback(profile,false,0,10,2'000,2'050,
          active_wheels,diag_controller_fault)==Feedback::Fault);

    auto stopping_wheels = valid_wheel_speeds(2'001);
    auto stopping_diagnostics = valid_motor_diagnostics(2'001);
    CHECK(validate_moteus_motor_check_feedback(profile,false,0,0,2'000,2'050,
          stopping_wheels,stopping_diagnostics)==Feedback::Healthy);
    stopping_wheels.relative_rad_s[0] = 0.5;
    CHECK(validate_moteus_motor_check_feedback(profile,false,0,0,2'000,2'050,
          stopping_wheels,stopping_diagnostics)==Feedback::Waiting);
    CHECK(validate_moteus_motor_check_feedback(profile,false,0,7,2'000,2'050,
          stopping_wheels,stopping_diagnostics)==Feedback::Fault);
    {
        FakeCanOutput confirmation_can;
        MoteusMotorCheckOutput confirmation_output(profile, confirmation_can.io());
        const auto confirmation_io = confirmation_output.io();
        CHECK(confirmation_output.configured());
        confirmation_can.time_us = 12'345;
        CHECK(confirmation_io.set_power_percent(confirmation_io.context, 0, 10, 100'000));
        confirmation_can.time_us = 20'000;
        CHECK(confirmation_io.feedback(confirmation_io.context, 0, 10, 1'000, 20'000) ==
              Feedback::Healthy);
        CHECK(confirmation_can.last_feedback_expected_mode == 10 &&
              confirmation_can.last_feedback_after_us == 12'345);
        confirmation_can.time_us = 23'456;
        CHECK(confirmation_io.stop_wheel(confirmation_io.context, 0));
        CHECK(confirmation_can.frames.size() == 2 &&
              confirmation_can.frames[1].data[2] == 0);
        confirmation_can.time_us = 25'000;
        CHECK(confirmation_io.feedback(confirmation_io.context, 0, 0, 20'000, 25'000) ==
              Feedback::Waiting); // first distinct near-zero sample starts dwell
        confirmation_can.advance_feedback_sample = false;
        CHECK(confirmation_io.feedback(confirmation_io.context, 0, 0, 20'000, 75'000) ==
              Feedback::Waiting); // the same cached sample cannot satisfy the dwell
        confirmation_can.advance_feedback_sample = true;
        confirmation_can.time_us = 125'000;
        CHECK(confirmation_io.feedback(confirmation_io.context, 0, 0, 20'000, 125'000) ==
              Feedback::Healthy);
        CHECK(confirmation_can.last_feedback_expected_mode == 0 &&
              confirmation_can.last_feedback_after_us == 23'456);
        confirmation_can.result = motor_transport::BusResult::Busy;
        CHECK(!confirmation_io.stop_wheel(confirmation_io.context, 0));
    }
    {
        FakeCanOutput missing_status_can;
        missing_status_can.feedback_result = MotorCheckIo::Feedback::Waiting;
        MoteusMotorCheckOutput missing_status_output(profile, missing_status_can.io());
        MotorCheck missing_status_check(missing_status_output.sequencer_config(),
                                        missing_status_output.io());
        CHECK(!missing_status_check.start(10, 0));
        CHECK(missing_status_check.state() == MotorCheckState::Idle &&
              missing_status_check.fault() == MotorCheckFault::Feedback &&
              missing_status_can.frames.empty());
    }
    MoteusMotorCheckOutput can_output(profile, can.io());
    MotorCheck physical_check(can_output.sequencer_config(), can_output.io());
    CHECK(can_output.configured() && physical_check.state() == MotorCheckState::Idle);
    const auto output_io = can_output.io();
    CHECK(!output_io.set_power_percent(output_io.context, 0, 0, 1'000'000));
    CHECK(!output_io.set_power_percent(output_io.context, 0, 10, 1'000'001));
    CHECK(can.frames.empty());
    CHECK(physical_check.start(10, 0));
    CHECK(can.frames.size() == 1 && can.frames[0].id == 1 && can.frames[0].size == 48);
    CHECK(can.frames[0].data[2] == 10 && can.frames[0].data[3] == 0x0d &&
          can.frames[0].data[4] == 0x20 && can.buses[0] == 0);
    float target_turns_s = 0.0F;
    std::memcpy(&target_turns_s, &can.frames[0].data[11], sizeof(target_turns_s));
    CHECK(target_turns_s == 5.0F); // 10% of 3000 RPM = 300 RPM = 5 turns/s
    CHECK(can.frames[0].data[21] == 0x0d && can.frames[0].data[22] == 0x27);
    float watchdog_s = 0.0F;
    std::memcpy(&watchdog_s, &can.frames[0].data[23], sizeof(watchdog_s));
    CHECK(watchdog_s == 0.1F);

    // The test percentage is now a fraction of the reviewed RPM ceiling.
    // These are fake-CAN checks, not a physical test.
    auto half_rating_profile = profile;
    half_rating_profile.verified_motor_continuous_current_limit_a = {5.0, 5.0, 5.0};
    half_rating_profile.safe_max_current_a = {2.5, 2.5, 2.5};
    half_rating_profile.safe_max_percent = 50;
    FakeCanOutput half_rating_can;
    MoteusMotorCheckOutput half_rating_output(half_rating_profile,
                                               half_rating_can.io());
    const auto half_rating_io = half_rating_output.io();
    CHECK(half_rating_output.configured());
    CHECK(half_rating_io.set_power_percent(half_rating_io.context, 0, 10, 100'000));
    float mapped_rpm_turns_s = 0.0F;
    std::memcpy(&mapped_rpm_turns_s, &half_rating_can.frames.back().data[11],
                sizeof(mapped_rpm_turns_s));
    CHECK(mapped_rpm_turns_s == 5.0F);
    CHECK(half_rating_io.set_power_percent(half_rating_io.context, 0, 50, 100'000));
    std::memcpy(&mapped_rpm_turns_s, &half_rating_can.frames.back().data[11],
                sizeof(mapped_rpm_turns_s));
    CHECK(mapped_rpm_turns_s == 25.0F);
    CHECK(!half_rating_io.set_power_percent(half_rating_io.context, 0, 51, 100'000));
    auto changed_legacy_current_profile = half_rating_profile;
    changed_legacy_current_profile.safe_max_current_a[0] = 2.51;
    MoteusMotorCheckOutput changed_legacy_current_output(changed_legacy_current_profile,
                                                         half_rating_can.io());
    CHECK(changed_legacy_current_output.configured() &&
          changed_legacy_current_output.velocity_configured());
    auto missing_rating_profile = half_rating_profile;
    missing_rating_profile.verified_motor_continuous_current_limit_a[2] = 0.0;
    MoteusMotorCheckOutput missing_rating_output(missing_rating_profile,
                                                  half_rating_can.io());
    CHECK(missing_rating_output.configured() && missing_rating_output.velocity_configured());
    auto excessive_rated_current_profile = half_rating_profile;
    excessive_rated_current_profile.verified_motor_continuous_current_limit_a[0] = 5.01;
    MoteusMotorCheckOutput excessive_rated_current_output(excessive_rated_current_profile,
                                                           half_rating_can.io());
    CHECK(excessive_rated_current_output.configured() &&
          excessive_rated_current_output.velocity_configured());
    excessive_rated_current_profile.verified_motor_continuous_current_limit_a[0] = 12.0;
    MoteusMotorCheckOutput controller_rating_as_motor_basis(excessive_rated_current_profile,
                                                             half_rating_can.io());
    CHECK(controller_rating_as_motor_basis.configured() &&
          controller_rating_as_motor_basis.velocity_configured());

    poll_until(physical_check, 0, 3'500'000);
    CHECK(physical_check.state() == MotorCheckState::Complete &&
          physical_check.completed_runs() == 1);
    CHECK(can.frames.size() == 63 && can.frames[20].data[2] == 0 &&
          can.frames[21].id == 1 && can.frames[21].data[2] == 10 && can.buses[21] == 1 &&
          can.frames[41].data[2] == 0 && can.frames[42].id == 1 &&
          can.frames[42].data[2] == 10 && can.buses[42] == 2 &&
          can.frames[62].data[2] == 0);
    profile.buses = {0, 0, 2};
    MoteusMotorCheckOutput duplicate_node(profile, can.io());
    CHECK(!duplicate_node.configured());
    profile.buses = {0, 1, 2};

    // One-MCP board variant: all three distinct wheel nodes share CAN bus 0.
    // These IDs are synthetic test fixtures, not a claim about Cube node IDs.
    auto shared_bus_profile = profile;
    shared_bus_profile.nodes = {1, 2, 3};
    shared_bus_profile.buses = {0, 0, 0};
    FakeCanOutput shared_bus_can;
    MoteusMotorCheckOutput shared_bus_output(shared_bus_profile,
                                               shared_bus_can.io());
    MotorCheck shared_bus_check(shared_bus_output.sequencer_config(), shared_bus_output.io());
    CHECK(shared_bus_output.configured() && shared_bus_check.state() == MotorCheckState::Idle);
    for (std::uint64_t run = 0; run < 3; ++run) {
        const auto start_us = run * 3'500'000;
        const auto frame_base = static_cast<std::size_t>(run) * 63;
        CHECK(shared_bus_check.start(10, start_us));
        poll_until(shared_bus_check, start_us, start_us + 3'500'000);
        CHECK(shared_bus_check.state() == MotorCheckState::Complete &&
              shared_bus_check.completed_runs() == run + 1);
        CHECK(shared_bus_can.frames.size() == frame_base + 63);
        if (shared_bus_can.frames.size() >= frame_base + 63 &&
            shared_bus_can.buses.size() >= frame_base + 63) {
            CHECK(shared_bus_can.buses[frame_base] == 0 &&
                  shared_bus_can.frames[frame_base].id == 1 &&
                  shared_bus_can.frames[frame_base].data[2] == 10);
            CHECK(shared_bus_can.buses[frame_base + 21] == 0 &&
                  shared_bus_can.frames[frame_base + 21].id == 2 &&
                  shared_bus_can.frames[frame_base + 21].data[2] == 10);
            CHECK(shared_bus_can.buses[frame_base + 42] == 0 &&
                  shared_bus_can.frames[frame_base + 42].id == 3 &&
                  shared_bus_can.frames[frame_base + 42].data[2] == 10);
            for (const auto stop_index : {frame_base + 20, frame_base + 41, frame_base + 62})
                CHECK(shared_bus_can.buses[stop_index] == 0 &&
                      shared_bus_can.frames[stop_index].data[2] == 0);
        }
    }
    for (const auto bus : shared_bus_can.buses) CHECK(bus == 0);

    motor_transport::Frame current_frame;
    CHECK(motor_transport::current(1, 0, 1.2, 0.0, 0.1, current_frame));
    CHECK(current_frame.size == 24 && current_frame.data[2] == 9);
    CHECK(!motor_transport::current(1, 0, 1.2, 0.0, 0.101, current_frame));

    // End-to-end host proof for the same Connection/session used by USB TMTC:
    // capabilities, start command, velocity-mode frames, explicit abort and
    // link-loss all-stop, with each wheel routed to its own configured bus.
    UsbMotorHarness usb_harness(profile);
    Connection usb_connection({2'000'000, 2'000'000, 100'000}, usb_harness.handler());
    adcs::TelemetrySnapshot snapshot;
    usb_connection.connect(0);
    const char capabilities[] =
        "{\"version\":1,\"seq\":0,\"msg_id\":\"GET_CAPABILITIES\",\"t_ms\":0,\"data\":{}}\n";
    usb_connection.receive(capabilities, sizeof(capabilities) - 1, snapshot, 0);
    std::string wire(usb_connection.output(), usb_connection.pending());
    CHECK(wire.find("MOTOR_CHECK_START") != std::string::npos && wire.find("[1,10]") != std::string::npos);
    usb_connection.consume(usb_connection.pending());

    const char over_limit[] =
        "{\"version\":1,\"seq\":1,\"msg_id\":\"MOTOR_CHECK_START\",\"t_ms\":0,\"data\":{\"power_percent\":11}}\n";
    usb_connection.receive(over_limit, sizeof(over_limit) - 1, snapshot, 1);
    wire.assign(usb_connection.output(), usb_connection.pending());
    CHECK(wire.find("OUT_OF_RANGE") != std::string::npos && usb_harness.can.frames.empty());
    usb_connection.consume(usb_connection.pending());

    const char start_command[] =
        "{\"version\":1,\"seq\":2,\"msg_id\":\"MOTOR_CHECK_START\",\"t_ms\":0,\"data\":{\"power_percent\":10}}\n";
    usb_connection.receive(start_command, sizeof(start_command) - 1, snapshot, 2);
    wire.assign(usb_connection.output(), usb_connection.pending());
    CHECK(wire.find("\"accepted\":true") != std::string::npos &&
          wire.find("\"state\":\"RUNNING\"") != std::string::npos);
    CHECK(usb_harness.can.frames.size() == 1 && usb_harness.can.buses[0] == 0 &&
          usb_harness.can.frames[0].data[2] == 10);
    usb_connection.consume(usb_connection.pending());

    poll_until(usb_harness.sequencer, 2, 1'000'002);
    usb_harness.sequencer.poll(1'000'003);
    CHECK(usb_harness.sequencer.state() == MotorCheckState::Stopping);
    usb_harness.sequencer.poll(1'050'003); // distinct sample completes X stop dwell
    CHECK(usb_harness.can.buses[21] == 1 && usb_harness.can.frames[21].data[2] == 10);
    const char abort_command[] =
        "{\"version\":1,\"seq\":3,\"msg_id\":\"MOTOR_CHECK_ABORT\",\"t_ms\":0,\"data\":{}}\n";
    usb_connection.receive(abort_command, sizeof(abort_command) - 1, snapshot, 1'000'004);
    wire.assign(usb_connection.output(), usb_connection.pending());
    CHECK(wire.find("\"state\":\"RUNNING\"") != std::string::npos); // pending stop feedback
    CHECK(usb_harness.can.frames.size() == 25);
    for (const auto i : {22U, 23U, 24U})
        CHECK(usb_harness.can.frames[i].data[2] == 0 && usb_harness.can.buses[i] == i - 22U);
    usb_connection.consume(usb_connection.pending());

    usb_harness.sequencer.poll(1'100'004); // first post-abort sample starts dwell
    CHECK(usb_harness.sequencer.state() == MotorCheckState::Stopping);
    usb_harness.sequencer.poll(1'150'004);
    CHECK(usb_harness.sequencer.state() == MotorCheckState::Aborted);

    usb_harness.now_us = 2'000'000;
    const char restart_command[] =
        "{\"version\":1,\"seq\":4,\"msg_id\":\"MOTOR_CHECK_START\",\"t_ms\":0,\"data\":{\"power_percent\":10}}\n";
    usb_connection.receive(restart_command, sizeof(restart_command) - 1, snapshot, 2'000'000);
    CHECK(usb_harness.sequencer.state() == MotorCheckState::Running);
    usb_connection.disconnect(DisconnectReason::Peer);
    CHECK(usb_harness.sequencer.state() == MotorCheckState::Stopping);
    CHECK(usb_harness.can.frames.size() == 29 && usb_harness.can.frames[26].data[2] == 0 &&
          usb_harness.can.frames[27].data[2] == 0 && usb_harness.can.frames[28].data[2] == 0);

    feedback_timeout_can_change_only_while_motor_check_is_idle();

    if (failures) std::fprintf(stderr, "%d motor-check assertions failed\n", failures);
    return failures ? 1 : 0;
}
