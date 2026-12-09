#include "adcs_runtime/features/stabilization/moteus_stabilization_output.hpp"

#include "motor_transport/moteus.hpp"

#include <cmath>
#include <limits>

// Sends stabilization torque only when the hardware profile and stop/feedback paths pass review.
namespace adcs_runtime {
namespace {
bool ids_ok(std::uint8_t node, std::uint8_t host) noexcept {
    return node > 0 && node < 128 && host < 128 && node != host;
}
struct StopTransactionGuard {
    MoteusStabilizationCanIo& io;
    bool acquired;
    ~StopTransactionGuard() {
        if (acquired) io.end_stop_transaction(io.context);
    }
};
}

MoteusStabilizationOutput::MoteusStabilizationOutput(
    const MoteusStabilizationProfile& profile, MoteusStabilizationCanIo io) noexcept
    : profile_(profile), io_(io) {
    configured_ = profile_.profile_verified && profile_.mapping_verified &&
        profile_.torque_limit_verified && profile_.stop_behavior_verified &&
        io_.send && io_.receive && io_.now_us && io_.wait_1ms &&
        io_.begin_stop_transaction && io_.end_stop_transaction &&
        profile_.command_watchdog_s > 0.0 &&
        std::isfinite(profile_.command_watchdog_s) &&
        profile_.command_watchdog_s <= 0.1 && profile_.command_max_age_us > 0 &&
        profile_.command_max_age_us <= 100'000 &&
        profile_.stop_confirm_timeout_us > 0 &&
        profile_.stop_confirm_timeout_us <= 1'000'000 &&
        profile_.stop_confirmation_dwell_us > 0 &&
        profile_.stop_confirmation_dwell_us <= profile_.stop_confirm_timeout_us &&
        std::isfinite(profile_.stop_speed_tolerance_rad_s) &&
        profile_.stop_speed_tolerance_rad_s > 0.0;
    for (std::size_t i = 0; i < profile_.nodes.size(); ++i) {
        configured_ = configured_ && ids_ok(profile_.nodes[i], profile_.host) &&
            profile_.buses[i] < 3 && std::isfinite(profile_.rated_max_torque_nm[i]) &&
            profile_.rated_max_torque_nm[i] > 0.0 &&
            std::isfinite(profile_.hard_torque_limit_nm[i]) &&
            profile_.hard_torque_limit_nm[i] > 0.0 &&
            profile_.hard_torque_limit_nm[i] <= 0.5 * profile_.rated_max_torque_nm[i] &&
            std::isfinite(profile_.wheel_radians_per_output_turn[i]) &&
            std::abs(profile_.wheel_radians_per_output_turn[i]) > 0.0;
        for (std::size_t j = 0; j < i; ++j)
            configured_ = configured_ &&
                (profile_.nodes[i] != profile_.nodes[j] ||
                 profile_.buses[i] != profile_.buses[j]);
    }
}

bool MoteusStabilizationOutput::apply_torque(
    const adcs::WheelTorqueRequest& request) noexcept {
    if (!configured_ || !request.enabled ||
        request.meta.validity != adcs::SampleValidity::Valid ||
        request.meta.source != adcs::DataSource::Hardware ||
        request.meta.clock_domain != adcs::ClockDomain::Monotonic ||
        request.meta.epoch != profile_.epoch) return false;

    const auto now = io_.now_us(io_.context);
    if (now < request.meta.timestamp_us ||
        now - request.meta.timestamp_us > profile_.command_max_age_us) return false;
    for (std::size_t i = 0; i < request.motor_torque_nm.size(); ++i) {
        if (!std::isfinite(request.motor_torque_nm[i]) ||
            std::abs(request.motor_torque_nm[i]) > profile_.hard_torque_limit_nm[i])
            return false;
    }

    for (std::size_t i = 0; i < request.motor_torque_nm.size(); ++i) {
        motor_transport::Frame frame;
        if (!motor_transport::torque(profile_.nodes[i], profile_.host,
                request.motor_torque_nm[i], profile_.hard_torque_limit_nm[i],
                profile_.command_watchdog_s, frame) ||
            io_.send(io_.context, profile_.buses[i], frame) != motor_transport::BusResult::Ok) {
            // A failure after earlier wheels accepted torque must not leave a
            // partial command active. The sequencer also latches this failure.
            (void)stop_all_impl();
            return false;
        }
    }
    return true;
}

bool MoteusStabilizationOutput::stop_all() noexcept {
    if (!configured_) return false;
    return stop_all_impl();
}

bool MoteusStabilizationOutput::stop_all_impl() noexcept {
    StopTransactionGuard transaction{io_,
        io_.begin_stop_transaction && io_.begin_stop_transaction(io_.context)};
    if (!transaction.acquired) return false;

    bool all_stop_frames_sent = true;
    for (std::size_t i = 0; i < profile_.nodes.size(); ++i) {
        motor_transport::Frame frame;
        const bool encoded = motor_transport::stop(profile_.nodes[i], profile_.host, frame);
        const auto result = encoded ? io_.send(io_.context, profile_.buses[i], frame) :
                                     motor_transport::BusResult::Invalid;
        all_stop_frames_sent = all_stop_frames_sent &&
            result == motor_transport::BusResult::Ok;
    }

    // Discard replies that were already queued before our post-stop query.
    // Otherwise an old mode-0 reply could be mistaken for confirmation of a
    // stop that was just requested. Bound the drain so a busy bus cannot hang
    // the control owner; failure to drain means confirmation must fail closed.
    bool buses_drained = true;
    std::array<bool, 3> seen_bus{};
    for (const auto bus : profile_.buses) {
        if (seen_bus[bus]) continue;
        seen_bus[bus] = true;
        bool drained = false;
        for (std::size_t count = 0; count < 64; ++count) {
            motor_transport::Frame stale;
            const auto result = io_.receive(io_.context, bus, stale);
            if (result == motor_transport::BusResult::Empty) {
                drained = true;
                break;
            }
            if (result != motor_transport::BusResult::Ok) break;
        }
        buses_drained = buses_drained && drained;
    }
    if (!buses_drained) return false;

    bool all_confirmed = all_stop_frames_sent;
    for (std::size_t i = 0; i < profile_.nodes.size(); ++i) {
        const auto started = io_.now_us(io_.context);
        if (started > std::numeric_limits<std::uint64_t>::max() -
                          profile_.stop_confirm_timeout_us) {
            all_confirmed = false;
            continue;
        }
        const auto deadline = started + profile_.stop_confirm_timeout_us;
        const auto max_waits = static_cast<std::size_t>(
            (profile_.stop_confirm_timeout_us + 999U) / 1000U);
        std::size_t waits = 0;
        std::size_t receive_frames = 0;
        std::uint64_t dwell_started = 0;
        std::uint64_t last_sample = 0;
        bool have_dwell_sample = false;
        bool wheel_confirmed = false;
        bool receive_fault = false;
        while (!wheel_confirmed && waits <= max_waits && receive_frames < 4096) {
            motor_transport::Frame query;
            if (!motor_transport::query(profile_.nodes[i], profile_.host, query) ||
                io_.send(io_.context, profile_.buses[i], query) !=
                    motor_transport::BusResult::Ok) {
                receive_fault = true;
                break;
            }

            bool got_wheel_sample = false;
            while (!got_wheel_sample && waits <= max_waits && receive_frames < 4096) {
                motor_transport::Frame response;
                const auto result = io_.receive(io_.context, profile_.buses[i], response);
                ++receive_frames;
                if (result == motor_transport::BusResult::Ok) {
                    motor_transport::Reply decoded;
                    if (motor_transport::decode(response, profile_.nodes[i],
                                                 profile_.host, decoded)) {
                        got_wheel_sample = true;
                        const auto sample_us = io_.now_us(io_.context);
                        const double wheel_speed_rad_s = decoded.output_turns_s *
                            profile_.wheel_radians_per_output_turn[i];
                        const bool stopped = decoded.mode == 0 && decoded.fault == 0 &&
                            std::isfinite(wheel_speed_rad_s) &&
                            std::abs(wheel_speed_rad_s) <=
                                profile_.stop_speed_tolerance_rad_s;
                        if (!stopped || sample_us < started || sample_us >= deadline) {
                            have_dwell_sample = false;
                            dwell_started = 0;
                            last_sample = sample_us;
                        } else {
                            if (!have_dwell_sample || sample_us <= last_sample) {
                                dwell_started = sample_us;
                                have_dwell_sample = true;
                            }
                            last_sample = sample_us;
                            wheel_confirmed = sample_us >= dwell_started &&
                                sample_us - dwell_started >=
                                    profile_.stop_confirmation_dwell_us;
                        }
                    }
                    // Replies for another node on a shared bus are ignored.
                } else if (result == motor_transport::BusResult::Empty ||
                           result == motor_transport::BusResult::Busy) {
                    const auto now = io_.now_us(io_.context);
                    if (now < started || now >= deadline) break;
                    io_.wait_1ms(io_.context);
                    ++waits;
                } else {
                    receive_fault = true;
                    break;
                }
            }
            if (receive_fault) break;
            const auto now = io_.now_us(io_.context);
            if (!wheel_confirmed && (now < started || now >= deadline)) break;
            if (!wheel_confirmed && got_wheel_sample) {
                // Require a new query/reply for every dwell sample.
                io_.wait_1ms(io_.context);
                ++waits;
            }
        }
        all_confirmed = all_confirmed && wheel_confirmed && !receive_fault;
    }
    return all_stop_frames_sent && all_confirmed;
}

}  // namespace adcs_runtime
