#include "adcs_runtime/motor_poll.hpp"
#include "motor_transport/moteus_diagnostic.hpp"

#include <cmath>
#include <limits>

namespace adcs_runtime {
namespace {

void increment(std::uint32_t& value) noexcept {
    if (value < std::numeric_limits<std::uint32_t>::max()) ++value;
}

void add_saturating(std::uint64_t& value, std::uint64_t add) noexcept {
    if (value > std::numeric_limits<std::uint64_t>::max() - add)
        value = std::numeric_limits<std::uint64_t>::max();
    else
        value += add;
}

}  // namespace

void MotorPoller::fail(MotorPollFault reason) noexcept {
    state_ = MotorPollState::Fault;
    fault_ = reason;
}

bool MotorPoller::set_freshness_timeout_us(std::uint64_t timeout_us) noexcept {
    if (timeout_us == 0 || !bank_.set_freshness_timeout_us(timeout_us)) return false;
    config_.feedback.freshness_timeout_us = timeout_us;
    return true;
}

void MotorPoller::retry_bus(std::uint8_t bus, std::uint64_t now,
                            MotorPollFault reason,
                            unsigned additional_retry_mask) noexcept {
    if (bus >= buses_.size()) {
        fail(MotorPollFault::Bus);
        return;
    }
    if (reason == MotorPollFault::Clock || config_.timeout_retry_delay_us == 0 ||
        now > std::numeric_limits<std::uint64_t>::max() - config_.timeout_retry_delay_us) {
        fail(reason);
        return;
    }

    auto retry = bus_pending_masks_[bus] | additional_retry_mask;
    if (!retry) retry = bus_wheel_masks_[bus];
    for (unsigned i = 0; i < 3; ++i) {
        if (bus_pending_masks_[bus] & (1U << i)) bank_.cancel_pending(i);
    }
    bus_pending_masks_[bus] = 0;
    bus_retry_masks_[bus] |= retry;
    bus_quiet_since_us_[bus] = now;
    bus_next_due_us_[bus] = now + config_.timeout_retry_delay_us;
    bus_draining_[bus] = true;
    fault_ = reason;
    refresh_state();
}

MotorPoller::MotorPoller(const MotorPollConfig& config, MotorBus bus) noexcept
    : MotorPoller(config, std::array<MotorBus, 3>{bus, {}, {}}) {}

MotorPoller::MotorPoller(const MotorPollConfig& config,
                         const std::array<MotorBus, 3>& buses) noexcept
    : config_(config), buses_(buses), bank_(config.feedback) {
    bool valid = config.feedback.reply_timeout_us > 0 &&
                 config.period_us >= config.feedback.reply_timeout_us &&
                 config.feedback.host < 128;
    for (unsigned i = 0; i < 3; ++i) {
        const auto node = config.feedback.nodes[i];
        const auto bus = config.feedback.buses[i];
        if (bus >= buses_.size()) {
            valid = false;
            continue;
        }
        used_buses_[bus] = true;
        bus_wheel_masks_[bus] |= 1U << i;
        valid = valid && buses_[bus].send && buses_[bus].receive && node > 0 &&
                node < 128 && node != config.feedback.host &&
                std::isfinite(config.feedback.radians_per_turn[i]) &&
                config.feedback.radians_per_turn[i] != 0;
        for (unsigned j = 0; j < i; ++j) {
            valid = valid &&
                    (node != config.feedback.nodes[j] || bus != config.feedback.buses[j]);
        }
    }
    // One callback context per independent bus; do not relabel the same
    // physical owner as multiple buses.
    for (unsigned i = 0; i < 3; ++i) {
        if (used_buses_[i]) {
            for (unsigned j = 0; j < i; ++j) {
                if (used_buses_[j]) valid = valid && buses_[i].context != buses_[j].context;
            }
        }
    }
    if (valid) {
        state_ = MotorPollState::Draining;
        for (unsigned bus = 0; bus < 3; ++bus) bus_draining_[bus] = used_buses_[bus];
    }
}

bool MotorPoller::reset(std::uint32_t epoch) noexcept {
    if (state_ == MotorPollState::Unconfigured || epoch <= config_.feedback.epoch) return false;
    config_.feedback.epoch = epoch;
    restart_polling_same_epoch();
    return true;
}

void MotorPoller::restart_polling_same_epoch() noexcept {
    bank_.reset(config_.feedback.epoch);
    seen_time_ = false;
    bus_pending_masks_ = {};
    bus_retry_masks_ = {};
    bus_sent_us_ = {};
    bus_next_due_us_ = {};
    bus_quiet_since_us_ = {};
    for (unsigned bus = 0; bus < 3; ++bus) bus_draining_[bus] = used_buses_[bus];
    state_ = MotorPollState::Draining;
    fault_ = MotorPollFault::None;
}

bool MotorPoller::read_controller_config(bool actuator_outputs_disabled,
                                         std::uint8_t wheel, const char* parameter,
                                         char* output, std::size_t capacity,
                                         std::uint64_t timeout_us, void* clock_context,
                                         std::uint64_t (*now_us)(void*),
                                         void (*wait_1ms)(void*)) noexcept {
    if (!actuator_outputs_disabled || state_ == MotorPollState::Unconfigured ||
        wheel >= config_.feedback.nodes.size() ||
        !parameter || !output || capacity < 2 || timeout_us == 0 || !now_us || !wait_1ms)
        return false;
    const auto bus = config_.feedback.buses[wheel];
    const auto node = config_.feedback.nodes[wheel];
    if (bus >= buses_.size() || !used_buses_[bus] || !buses_[bus].send ||
        !buses_[bus].receive)
        return false;

    output[0] = '\0';
    restart_polling_same_epoch();
    bool success = false;
    const auto start = now_us(clock_context);
    const auto deadline = start > std::numeric_limits<std::uint64_t>::max() - timeout_us ?
        std::numeric_limits<std::uint64_t>::max() : start + timeout_us;
    motor_transport::Frame request;
    if (motor_transport::diagnostic_config_get(node, config_.feedback.host,
            motor_transport::kDefaultDiagnosticChannel, parameter, request) &&
        buses_[bus].send(buses_[bus].context, request) == motor_transport::BusResult::Ok) {
        constexpr std::uint64_t kPollPeriodUs = 5000;
        std::uint64_t next_poll = start;
        std::size_t used = 0;
        while (now_us(clock_context) < deadline && used + 1 < capacity) {
            const auto now = now_us(clock_context);
            if (now >= next_poll) {
                motor_transport::Frame poll_frame;
                if (!motor_transport::diagnostic_poll(node, config_.feedback.host,
                        motor_transport::kDefaultDiagnosticChannel, 48, poll_frame) ||
                    buses_[bus].send(buses_[bus].context, poll_frame) !=
                        motor_transport::BusResult::Ok)
                    break;
                next_poll = now > std::numeric_limits<std::uint64_t>::max() - kPollPeriodUs ?
                    std::numeric_limits<std::uint64_t>::max() : now + kPollPeriodUs;
            }
            bool receive_error = false;
            for (unsigned count = 0; count < 8; ++count) {
                motor_transport::Frame response;
                const auto received = buses_[bus].receive(buses_[bus].context, response);
                if (received == motor_transport::BusResult::Empty) break;
                if (received != motor_transport::BusResult::Ok) {
                    receive_error = true;
                    break;
                }
                std::uint8_t chunk[61]{};
                std::size_t chunk_size = 0;
                if (!motor_transport::diagnostic_decode(response, node, config_.feedback.host,
                        motor_transport::kDefaultDiagnosticChannel, chunk, sizeof(chunk), chunk_size))
                    continue;
                for (std::size_t i = 0; i < chunk_size && used + 1 < capacity; ++i) {
                    output[used++] = static_cast<char>(chunk[i]);
                    output[used] = '\0';
                    if (chunk[i] == '\n') { success = true; break; }
                }
                if (success) break;
            }
            if (success) break;
            if (receive_error) break;
            wait_1ms(clock_context);
        }
    }
    // Drop any overlapping standard motor replies and force a quiet drain
    // before normal RPM polling resumes. This query cannot produce actuator
    // commands; profile gating is enforced by its only runtime caller.
    restart_polling_same_epoch();
    bool has_value = false;
    for (std::size_t i = 0; success && i < capacity && output[i] != '\0'; ++i) {
        const char ch = output[i];
        if (ch != ' ' && ch != '\t' && ch != '\r' && ch != '\n') {
            has_value = true;
            break;
        }
    }
    return success && has_value;
}

void MotorPoller::poll(std::uint64_t now) noexcept {
    increment(counters_.poller_calls);
    if (state_ == MotorPollState::Unconfigured || state_ == MotorPollState::Fault) return;
    if (seen_time_ && now < last_) {
        fail(MotorPollFault::Clock);
        return;
    }
    if (!seen_time_) {
        for (unsigned bus = 0; bus < 3; ++bus) {
            if (used_buses_[bus]) bus_quiet_since_us_[bus] = now;
        }
        seen_time_ = true;
    }
    last_ = now;

    // Each bus has its own reply deadline and retry schedule. A silent bus can
    // no longer hold healthy buses behind a shared global Waiting/Draining state.
    for (std::uint8_t bus = 0; bus < buses_.size(); ++bus) {
        if (used_buses_[bus] && !poll_bus(bus, now)) return;
    }
    refresh_state();
}

bool MotorPoller::poll_bus(std::uint8_t bus, std::uint64_t now) noexcept {
    const auto& ops = buses_[bus];
    bool empty = true;
    for (unsigned n = 0; n < 8; ++n) {
        motor_transport::Frame frame;
        const auto result = ops.receive(ops.context, frame);
        if (result == motor_transport::BusResult::Empty) {
            empty = true;
            break;
        }
        empty = false;
        if (result != motor_transport::BusResult::Ok) {
            if (result == motor_transport::BusResult::Overflow)
                increment(counters_.bus_rx_overflows[bus]);
            else
                increment(counters_.bus_receive_errors[bus]);
            retry_bus(bus, now, MotorPollFault::Bus);
            return true;
        }
        if (bus_draining_[bus]) {
            bus_quiet_since_us_[bus] = now;
            increment(counters_.bus_drained_frames[bus]);
            continue;
        }

        bool matched = false;
        for (unsigned wheel = 0; wheel < 3; ++wheel) {
            if (!(bus_pending_masks_[bus] & (1U << wheel)) ||
                frame.id != (std::uint32_t(config_.feedback.nodes[wheel]) << 8 |
                             config_.feedback.host)) continue;
            if (!bank_.accept_on_bus(bus, frame, now)) {
                increment(counters_.wheel_reply_errors[wheel]);
                retry_bus(bus, now, MotorPollFault::Reply, 1U << wheel);
                return true;
            }
            increment(counters_.wheel_replies_accepted[wheel]);
            if (now >= wheel_sent_us_[wheel]) {
                // This is the poll owner's observation time, not a hardware
                // CAN timestamp: it includes driver/task scheduling delay.
                const auto latency_us = now - wheel_sent_us_[wheel];
                auto& count = counters_.wheel_reply_latency_count[wheel];
                if (count == 0 || latency_us < counters_.wheel_reply_latency_min_us[wheel])
                    counters_.wheel_reply_latency_min_us[wheel] = latency_us;
                if (latency_us > counters_.wheel_reply_latency_max_us[wheel])
                    counters_.wheel_reply_latency_max_us[wheel] = latency_us;
                counters_.wheel_reply_latency_last_us[wheel] = latency_us;
                add_saturating(counters_.wheel_reply_latency_sum_us[wheel], latency_us);
                increment(count);
            }
            bus_pending_masks_[bus] &= ~(1U << wheel);
            bus_retry_masks_[bus] &= ~(1U << wheel);
            matched = true;
            break;
        }
        if (!matched) increment(counters_.bus_unmatched_frames[bus]);
    }

    if (bus_draining_[bus]) {
        if (!empty || now < bus_quiet_since_us_[bus] ||
            now - bus_quiet_since_us_[bus] < config_.feedback.reply_timeout_us) return true;
        bus_draining_[bus] = false;
    }

    if (bus_pending_masks_[bus]) {
        unsigned expired = 0;
        for (unsigned wheel = 0; wheel < 3; ++wheel) {
            if (!(bus_pending_masks_[bus] & (1U << wheel))) continue;
            if (now >= bus_sent_us_[bus] &&
                now - bus_sent_us_[bus] > config_.feedback.reply_timeout_us) {
                increment(counters_.wheel_reply_timeouts[wheel]);
                expired |= 1U << wheel;
            }
        }
        if (expired) retry_bus(bus, now, MotorPollFault::Timeout, expired);
        return true;
    }

    if (now > std::numeric_limits<std::uint64_t>::max() - config_.period_us) {
        fail(MotorPollFault::Clock);
        return false;
    }
    if (now < bus_next_due_us_[bus]) return true;

    const unsigned query_mask = bus_retry_masks_[bus] ? bus_retry_masks_[bus] :
                                                        bus_wheel_masks_[bus];
    if (!query_mask) return true;
    bus_sent_us_[bus] = now;
    bus_next_due_us_[bus] = now + config_.period_us;
    for (unsigned wheel = 0; wheel < 3; ++wheel) {
        if (!(query_mask & (1U << wheel))) continue;
        motor_transport::Frame query;
        if (!motor_transport::query_diagnostics(config_.feedback.nodes[wheel],
                                                config_.feedback.host, query)) {
            increment(counters_.wheel_query_encode_errors[wheel]);
            retry_bus(bus, now, MotorPollFault::Reply, query_mask);
            return true;
        }
        increment(counters_.wheel_query_attempts[wheel]);
        const auto result = ops.send(ops.context, query);
        if (result != motor_transport::BusResult::Ok) {
            if (result == motor_transport::BusResult::Busy)
                increment(counters_.wheel_query_send_busy[wheel]);
            else
                increment(counters_.wheel_query_send_errors[wheel]);
            retry_bus(bus, now, result == motor_transport::BusResult::Busy ?
                      MotorPollFault::Busy : MotorPollFault::Bus, query_mask);
            return true;
        }
        wheel_sent_us_[wheel] = now;
        if (!bank_.expect(wheel, now)) {
            fail(MotorPollFault::Reply);
            return false;
        }
        increment(counters_.wheel_queries_sent[wheel]);
        bus_pending_masks_[bus] |= 1U << wheel;
    }
    refresh_state();
    return true;
}

void MotorPoller::refresh_state() noexcept {
    if (state_ == MotorPollState::Fault) return;
    bool waiting = false;
    bool draining = false;
    bool retrying = false;
    for (unsigned bus = 0; bus < 3; ++bus) {
        waiting = waiting || bus_pending_masks_[bus] != 0;
        draining = draining || bus_draining_[bus];
        retrying = retrying || bus_retry_masks_[bus] != 0;
    }
    state_ = draining ? MotorPollState::Draining :
             waiting ? MotorPollState::Waiting : MotorPollState::Idle;
    if (!waiting && !draining && !retrying) fault_ = MotorPollFault::None;
}

adcs::MotorFeedback MotorPoller::feedback(std::uint64_t now) const noexcept {
    auto result = bank_.feedback(now);
    result.diagnostics.poller_calls = counters_.poller_calls;
    result.diagnostics.poller_state = static_cast<std::uint8_t>(state_);
    result.diagnostics.poller_fault = static_cast<std::uint8_t>(fault_);
    result.diagnostics.poll_queries_sent = counters_.wheel_queries_sent;
    result.diagnostics.poll_query_attempts = counters_.wheel_query_attempts;
    result.diagnostics.poll_query_send_busy = counters_.wheel_query_send_busy;
    result.diagnostics.poll_query_send_errors = counters_.wheel_query_send_errors;
    result.diagnostics.poll_query_encode_errors = counters_.wheel_query_encode_errors;
    result.diagnostics.poll_replies_accepted = counters_.wheel_replies_accepted;
    result.diagnostics.poll_reply_timeouts = counters_.wheel_reply_timeouts;
    result.diagnostics.poll_reply_errors = counters_.wheel_reply_errors;
    result.diagnostics.poll_reply_latency_count = counters_.wheel_reply_latency_count;
    result.diagnostics.poll_reply_latency_sum_us = counters_.wheel_reply_latency_sum_us;
    result.diagnostics.poll_reply_latency_min_us = counters_.wheel_reply_latency_min_us;
    result.diagnostics.poll_reply_latency_max_us = counters_.wheel_reply_latency_max_us;
    result.diagnostics.poll_reply_latency_last_us = counters_.wheel_reply_latency_last_us;
    result.diagnostics.poll_bus_receive_errors = counters_.bus_receive_errors;
    result.diagnostics.poll_bus_rx_overflows = counters_.bus_rx_overflows;
    result.diagnostics.poll_bus_drained_frames = counters_.bus_drained_frames;
    result.diagnostics.poll_bus_unmatched_frames = counters_.bus_unmatched_frames;
    if (state_ == MotorPollState::Fault) {
        result.speeds.meta.validity = adcs::SampleValidity::Invalid;
        result.faults_known = false;
        result.diagnostics.meta.validity = adcs::SampleValidity::Invalid;
        result.diagnostics.valid_fields = {};
    }
    return result;
}

}  // namespace adcs_runtime
