#include "adcs/control_application.hpp"
#include <limits>

// Applies ordered, fresh references and latches faults/stops before emitting wheel commands.
namespace adcs {
bool control_application_config_ok(const ControlApplicationConfig& c) noexcept {
    return is_declared(c.clock_domain) && actuator_policy_ok(c.actuator) && mounting_ok(c.mounting) &&
        wheel_speed_gains_ok(c.wheel_gains) && body_control_gains_ok(c.body_gains) &&
        c.max_step_us > 0 && c.max_step_us <= c.wheel_gains.max_dt_us && c.reference_timeout_us > 0;
}
ControlApplication::ControlApplication(const ControlApplicationConfig& c) noexcept
    : config_(c), wheel_(c.wheel_gains), configured_(control_application_config_ok(c)) {}
bool ControlApplication::reset(std::uint32_t epoch) noexcept {
    if (epoch <= config_.epoch) return false;
    config_.epoch = epoch;
    wheel_.reset(); reference_ = {}; next_us_ = 0; last_sequence_ = 0;
    has_time_ = clock_poisoned_ = has_reference_ = has_sequence_ = armed_ = fault_latched_ = false;
    stop_ = ControlStop::None; fault_mode_ = OperatingMode::WheelSpeed;
    return true;
}
void ControlApplication::stop(ControlStop reason, bool latch) noexcept {
    if (has_reference_ && reference_.mode != OperatingMode::Standby) fault_mode_ = reference_.mode;
    if (!fault_latched_ || latch) stop_ = reason;
    fault_latched_ = fault_latched_ || latch;
    armed_ = false; has_reference_ = false; reference_ = {}; wheel_.reset();
}
bool ControlApplication::valid_reference(const ControlReference& r, std::uint64_t now) const noexcept {
    bool shape = is_declared(r.mode);
    switch (r.mode) {
        case OperatingMode::Standby: break;
        case OperatingMode::WheelSpeed:
            for (std::size_t i = 0; i < kWheelCount; ++i)
                shape = shape && std::isfinite(r.wheel_rad_s[i]) &&
                    std::abs(r.wheel_rad_s[i]) <= config_.actuator.max_relative_speed_rad_s[i];
            break;
        case OperatingMode::BodyRate:
            shape = shape && is_finite(r.body_rate_rad_s);
            for (int i = 0; i < 3; ++i)
                shape = shape && std::abs(component(r.body_rate_rad_s, i)) <= component(config_.body_gains.max_rate_rad_s, i);
            break;
        case OperatingMode::Attitude: shape = shape && is_unit_quaternion(r.body_to_world); break;
    }
    const TimeContext ctx{now, config_.clock_domain, config_.epoch, config_.reference_timeout_us};
    return classify_sample(r.meta, shape, ctx) == DataCheck::Usable && r.meta.source == config_.actuator.source;
}
bool ControlApplication::same_goal(const ControlReference& r) const noexcept {
    if (!has_reference_ || reference_.mode != r.mode) return false;
    switch (r.mode) {
        case OperatingMode::Standby: return true;
        case OperatingMode::WheelSpeed: return reference_.wheel_rad_s == r.wheel_rad_s;
        case OperatingMode::BodyRate:
            return reference_.body_rate_rad_s.x == r.body_rate_rad_s.x && reference_.body_rate_rad_s.y == r.body_rate_rad_s.y &&
                reference_.body_rate_rad_s.z == r.body_rate_rad_s.z;
        case OperatingMode::Attitude: {
            const auto& a = reference_.body_to_world; const auto& b = r.body_to_world;
            return (a.w == b.w && a.x == b.x && a.y == b.y && a.z == b.z) ||
                (a.w == -b.w && a.x == -b.x && a.y == -b.y && a.z == -b.z);
        }
    }
    return false;
}
ControlStop ControlApplication::preflight(const ControlInputs& in, OperatingMode mode, std::uint64_t now) const noexcept {
    WheelTorqueRequest zero;
    zero.enabled = true;
    zero.meta = {now, config_.clock_domain, config_.actuator.source, SampleValidity::Valid, config_.epoch};
    TimeContext ctx{now, config_.clock_domain, config_.epoch, 0};
    const auto guard = limit_motor_command(zero, in.motor, ctx, config_.actuator);
    if (guard.state == ActuatorState::DeviceFault) return ControlStop::DriverFault;
    if (guard.state != ActuatorState::Enabled) return ControlStop::WheelFeedback;
    if (mode == OperatingMode::BodyRate || mode == OperatingMode::Attitude) {
        ctx.max_age_us = config_.body_gains.attitude_max_age_us;
        if (check_attitude_3d(in.attitude, ctx) != DataCheck::Usable || in.attitude.meta.source != config_.actuator.source)
            return ControlStop::AttitudeFeedback;
    }
    return ControlStop::None;
}
ControlOutput ControlApplication::step(const ControlInputs& in, std::uint64_t now, std::uint64_t dt,
                                      std::uint64_t uptime, ControlAction action, const ControlReference& incoming) noexcept {
    ControlOutput out;
    const auto finish = [&]() {
        out.armed = armed_; out.fault_latched = fault_latched_; out.stop = stop_;
        out.selected_mode = has_reference_ ? reference_.mode : OperatingMode::Standby;
        out.snapshot = make_telemetry_snapshot(uptime, armed_ ? reference_.mode : OperatingMode::Standby,
                                               in.attitude, in.motor.speeds);
        return out;
    };
    if (!configured_) {
        stop(ControlStop::InvalidConfig, true); out.reply = ControlReply::Denied; return finish();
    }
    if (clock_poisoned_ || !dt || dt > config_.max_step_us || dt > std::numeric_limits<std::uint64_t>::max() - now ||
        (has_time_ && now != next_us_)) {
        clock_poisoned_ = true; stop(ControlStop::Timing, true);
        out.reply = action == ControlAction::Disarm ? ControlReply::Accepted : ControlReply::Denied;
        return finish();
    }
    has_time_ = true; next_us_ = now + dt;
    // Evaluate the previous active mode before accepting events. A renewal or
    // mode change cannot hide a missed deadline or a failure of the old mode.
    if (has_reference_ && !valid_reference(reference_, now)) stop(ControlStop::ReferenceExpired, armed_);
    if (armed_) {
        const auto reason = preflight(in, reference_.mode, now);
        if (reason != ControlStop::None) stop(reason, true);
    }
    switch (action) {
        case ControlAction::None: break;
        case ControlAction::Disarm:
            stop(ControlStop::OperatorDisarm, false); out.reply = ControlReply::Accepted; break;
        case ControlAction::ClearFault:
            if (armed_ || (fault_latched_ && preflight(in, fault_mode_, now) != ControlStop::None)) out.reply = ControlReply::Denied;
            else { fault_latched_ = false; stop_ = ControlStop::None; out.reply = ControlReply::Accepted; }
            break;
        case ControlAction::SelectReference:
            if (fault_latched_) out.reply = ControlReply::FaultLatched;
            else if (!valid_reference(incoming, now)) out.reply = ControlReply::InvalidReference;
            else if (has_sequence_ && incoming.sequence <= last_sequence_) out.reply = ControlReply::OldSequence;
            else {
                const bool changed = !same_goal(incoming);
                if (armed_ && reference_.mode != incoming.mode) armed_ = false;
                if (changed) wheel_.reset();
                reference_ = incoming; has_reference_ = true; has_sequence_ = true; last_sequence_ = incoming.sequence;
                out.reply = ControlReply::Accepted;
                if (incoming.mode == OperatingMode::Standby) stop(ControlStop::OperatorDisarm, false);
            }
            break;
        case ControlAction::Arm:
            if (fault_latched_) out.reply = ControlReply::FaultLatched;
            else if (config_.actuator.source != DataSource::Simulated) {
                stop_ = ControlStop::HardwareDisabled; out.reply = ControlReply::Denied;
            } else if (!has_reference_ || reference_.mode == OperatingMode::Standby) out.reply = ControlReply::Denied;
            else {
                const auto reason = preflight(in, reference_.mode, now);
                if (reason != ControlStop::None) { stop_ = reason; out.reply = ControlReply::Denied; }
                else { armed_ = true; stop_ = ControlStop::None; out.reply = ControlReply::Accepted; }
            }
            break;
        default:
            stop(ControlStop::ControllerRejected, true); out.reply = ControlReply::Denied; break;
    }
    if (!armed_) return finish();
    // Reference lease is checked above; controllers get a newly issued local
    // demand at this opportunity, without modifying the stored capture time.
    const SampleMeta current{now, config_.clock_domain, config_.actuator.source, SampleValidity::Valid, config_.epoch};
    const TimeContext ctx{now, config_.clock_domain, config_.epoch, 0};
    switch (reference_.mode) {
        case OperatingMode::WheelSpeed: {
            const auto r = wheel_.step({current, true, reference_.wheel_rad_s}, in.motor, ctx, dt, config_.actuator);
            out.applied = r.applied; out.integral_nm = r.integral_nm; break;
        }
        case OperatingMode::BodyRate:
            out.applied = control_body_rate({current, true, reference_.body_rate_rad_s}, in.attitude, in.motor,
                ctx, config_.body_gains, config_.mounting, config_.actuator).applied; break;
        case OperatingMode::Attitude:
            out.applied = control_attitude({current, true, reference_.body_to_world}, in.attitude, in.motor,
                ctx, config_.body_gains, config_.mounting, config_.actuator).applied; break;
        case OperatingMode::Standby: stop(ControlStop::ControllerRejected, true); break;
    }
    if (out.applied.state != ActuatorState::Enabled) {
        stop(ControlStop::ControllerRejected, true); out.applied = {}; out.integral_nm = {}; return finish();
    }
    out.request.meta = current; out.request.enabled = true; out.request.motor_torque_nm = out.applied.motor_torque_nm;
    return finish();
}
} // namespace adcs
