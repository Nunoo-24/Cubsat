#include "adcs_runtime/features/stabilization/stabilization_runtime.hpp"
#include "adcs_runtime/features/estimator/estimator_config_gate.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {
struct Fake {
    std::uint64_t now = 2'000'000;
    bool locked = false;
    bool calibration = true;
    bool configuration_pending = false;
    bool have_preset = true;
    bool output_ok = true;
    bool stop_ok = true;
    bool stale = false;
    unsigned rpm_writes = 0;
    unsigned stop_writes = 0;
    adcs::PidConfiguration preset{};
    std::array<double, adcs::kWheelCount> last_request{};
};

std::uint64_t fake_now(void* p) { return static_cast<Fake*>(p)->now; }
bool fake_lock(void* p) {
    auto& f = *static_cast<Fake*>(p);
    if (f.locked) return false;
    f.locked = true;
    return true;
}
void fake_unlock(void* p) { static_cast<Fake*>(p)->locked = false; }
bool read_inputs(void* p, std::uint64_t& now, adcs::Attitude3DEstimate& attitude,
                 adcs::MotorFeedback& motors, bool& calibration) {
    auto& f = *static_cast<Fake*>(p);
    now = f.now;
    const auto sample_time = f.stale && now > 1'000'000 ? now - 1'000'000 : now;
    attitude.meta = {sample_time, adcs::ClockDomain::Monotonic,
        adcs::DataSource::Hardware, adcs::SampleValidity::Valid, 3};
    attitude.body_to_world = adcs::Quaternion::identity();
    attitude.body_rate_rad_s = {};
    motors.speeds.meta = {sample_time, adcs::ClockDomain::Monotonic,
        adcs::DataSource::Hardware, adcs::SampleValidity::Valid, 3};
    motors.speeds.sample_timestamp_us.fill(sample_time);
    motors.speeds.sample_valid.fill(true);
    motors.diagnostics.meta = {sample_time, adcs::ClockDomain::Monotonic,
        adcs::DataSource::Hardware, adcs::SampleValidity::Valid, 3};
    motors.diagnostics.sample_timestamp_us.fill(sample_time);
    motors.diagnostics.sample_valid.fill(true);
    motors.diagnostics.valid_fields.fill(adcs::kMotorDiagKnownMask);
    motors.diagnostics.fault.fill(0);
    motors.faults_known = true;
    calibration = adcs_runtime::estimator_configuration_ready_for_stabilization(
        f.calibration, f.configuration_pending);
    return true;
}
bool read_preset(void* p, adcs::PidConfiguration& out) {
    auto& f = *static_cast<Fake*>(p);
    out = f.preset;
    return f.have_preset;
}
bool apply_rpm(void* p, const std::array<double, adcs::kWheelCount>& request) {
    auto& f = *static_cast<Fake*>(p);
    ++f.rpm_writes;
    f.last_request = request;
    return f.output_ok;
}
bool stop_all(void* p) {
    auto& f = *static_cast<Fake*>(p);
    ++f.stop_writes;
    return f.stop_ok;
}

adcs_runtime::StabilizationRuntimeConfig config(bool verified = true) {
    using namespace adcs;
    adcs_runtime::StabilizationRuntimeConfig out;
    auto& c = out.controller;
    c.clock_domain = ClockDomain::Monotonic;
    c.epoch = 3;
    c.source = DataSource::Hardware;
    c.attitude_max_age_us = 100'000;
    c.wheel_feedback_max_age_us = 200'000;
    c.diagnostics_max_age_us = 200'000;
    c.max_step_us = 10'000;
    c.maximum_wheel_rpm = 6000;
    c.stable_dwell_us = 10'000;
    c.stable_error_rad = 0.02;
    c.stable_rate_rad_s = 0.01;
    c.output_profile_verified = verified;
    c.output_profile_verified = verified;
    out.rpm_writer_verified = verified;
    out.feedback_path_verified = verified;
    out.stop_behavior_verified = verified;
    return out;
}

adcs_runtime::StabilizationRuntimeIo io(Fake& f) {
    return {&f, fake_now, fake_lock, fake_unlock, read_inputs, read_preset,
            apply_rpm, stop_all};
}

adcs::StabilizationRequest start_request(const char* preset = "Low power") {
    adcs::StabilizationRequest r;
    r.intent = adcs::StabilizationIntent::Start;
    r.face = adcs::StabilizationFace::PosZ;
    r.origin_axis = adcs::StabilizationOriginAxis::PosOx;
    std::strncpy(r.pid_preset, preset, sizeof(r.pid_preset) - 1);
    return r;
}

adcs::PidConfiguration make_preset() {
    adcs::PidConfiguration p;
    std::strcpy(p.name, "Low power");
    p.kp_rpm_per_rad = 100.0;
    p.kd_rpm_s_per_rad = 0.0;
    return p;
}

adcs::StabilizationStatus reported_status(adcs_runtime::StabilizationRuntime& runtime) {
    adcs::StabilizationStatus status{};
    const auto handler = runtime.handler();
    (void)handler.status(handler.context, status);
    return status;
}
}  // namespace

int main() {
    using namespace adcs;
    using namespace adcs_runtime;
    int failures = 0;
    auto check = [&](bool condition, const char* name) {
        if (!condition) { std::fprintf(stderr, "failed: %s\n", name); ++failures; }
    };
    check(!estimator_configuration_ready_for_stabilization(false, false),
          "stabilization requires a completed estimator calibration");
    check(!estimator_configuration_ready_for_stabilization(true, true),
          "queued/in-flight estimator replacement invalidates stabilization readiness");
    check(estimator_configuration_ready_for_stabilization(true, false),
          "applied calibration with no pending replacement permits readiness");

    Fake f;
    f.preset = make_preset();
    StabilizationRuntime unavailable(config(false), io(f));
    check(!unavailable.configured() && unavailable.handler().submit == nullptr,
          "unverified profile does not advertise runtime handler");

    StabilizationRuntime runtime(config(), io(f));
    check(runtime.configured() && runtime.handler().submit != nullptr,
          "complete injected fake profile enables handler");
    StabilizationStatus status{};
    adcs_tmtc::CommandReject reject = adcs_tmtc::CommandReject::Unsupported;
    check(!runtime.handler().submit(runtime.handler().context, start_request(), status, reject) &&
              reject == adcs_tmtc::CommandReject::NotAllowedNow,
          "missing accepted safe battery sample inhibits output start");
    runtime.set_battery_safe(true);
    check(runtime.handler().submit(runtime.handler().context, start_request(), status, reject) &&
              reject == adcs_tmtc::CommandReject::None && status.accepted &&
              status.state == StabilizationExecutionState::Running,
          "start uses nonzero device monotonic time and active named preset");
    check(f.rpm_writes == 0, "start acceptance does not bypass scheduler");
    f.now += 1'000;
    runtime.poll(f.now);
    check(f.rpm_writes == 1 &&
              std::all_of(f.last_request.begin(), f.last_request.end(),
                          [](double rpm) { return std::abs(rpm) <= 6000.0; }),
          "periodic owner sends bounded preset-limited RPM targets");
    check(runtime.handler().status(runtime.handler().context, status) &&
              status.state == StabilizationExecutionState::Running,
          "status callback returns live controller state");

    StabilizationRequest stop;
    stop.intent = StabilizationIntent::Stop;
    check(runtime.handler().submit(runtime.handler().context, stop, status, reject) &&
              f.stop_writes == 1 && status.state == StabilizationExecutionState::Stopped,
          "STOP writes all-wheel stop and reports stopped");

    Fake critical_battery;
    critical_battery.preset = make_preset();
    StabilizationRuntime critical_runtime(config(), io(critical_battery));
    critical_runtime.set_battery_safe(true);
    check(critical_runtime.handler().submit(critical_runtime.handler().context,
              start_request(), status, reject), "critical test starts before inhibit");
    check(critical_runtime.critical_shutdown() && critical_battery.stop_writes == 1,
          "critical inhibit accepts all-wheel stop and latches output protection");
    check(!critical_runtime.handler().submit(critical_runtime.handler().context,
              start_request(), status, reject) &&
              reject == adcs_tmtc::CommandReject::NotAllowedNow,
          "critical inhibit refuses a new stabilization start");
    check(critical_runtime.handler().submit(critical_runtime.handler().context,
              stop, status, reject) && critical_battery.stop_writes == 2,
          "explicit stabilization STOP remains accepted while battery-locked");

    f.have_preset = false;
    check(!runtime.handler().submit(runtime.handler().context, start_request(), status, reject) &&
              reject == adcs_tmtc::CommandReject::NotAllowedNow,
          "missing active preset refuses start");
    f.have_preset = true;
    f.calibration = false;
    check(!runtime.handler().submit(runtime.handler().context, start_request(), status, reject),
          "missing device-applied calibration refuses start");
    f.calibration = true;
    f.configuration_pending = true;
    check(!runtime.handler().submit(runtime.handler().context, start_request(), status, reject),
          "queued estimator replacement refuses start despite prior calibration");
    f.configuration_pending = false;
    check(!runtime.handler().submit(runtime.handler().context, start_request("Other"), status, reject),
          "non-active preset refuses start");

    check(runtime.handler().submit(runtime.handler().context, start_request(), status, reject),
          "fresh start accepted before stale-input test");
    f.now += 1'000;
    f.stale = true;
    runtime.poll(f.now);
    check(reported_status(runtime).state == StabilizationExecutionState::Fault &&
              f.stop_writes >= 2,
          "stale sensor or wheel feedback faults and stops all wheels");
    f.stale = false;

    Fake bad_writer;
    bad_writer.preset = make_preset();
    StabilizationRuntime writer_fault(config(), io(bad_writer));
    writer_fault.set_battery_safe(true);
    check(writer_fault.handler().submit(writer_fault.handler().context, start_request(), status, reject),
          "start accepted before actuator-write fault test");
    bad_writer.output_ok = false;
    bad_writer.now += 1'000;
    writer_fault.poll(bad_writer.now);
    check(reported_status(writer_fault).state == StabilizationExecutionState::Fault &&
              bad_writer.stop_writes == 1,
          "RPM writer failure latches fault and requests all-wheel stop");

    Fake disconnected;
    disconnected.preset = make_preset();
    StabilizationRuntime link_runtime(config(), io(disconnected));
    link_runtime.set_battery_safe(true);
    check(link_runtime.handler().submit(link_runtime.handler().context, start_request(), status, reject),
          "start accepted before disconnect test");
    link_runtime.link_lost();
    check(reported_status(link_runtime).state == StabilizationExecutionState::Stopped &&
              disconnected.stop_writes == 1,
          "link loss stops wheels and terminates local control");

    // A profile must provide every serialization/clock callback; this guards
    // against accidentally enabling concurrent USB/TCP mutation.
    auto incomplete = io(f);
    incomplete.lock = nullptr;
    check(!stabilization_runtime_config_ok(config(), incomplete),
          "runtime is unavailable without serialized owner lock");

    return failures ? 1 : 0;
}
