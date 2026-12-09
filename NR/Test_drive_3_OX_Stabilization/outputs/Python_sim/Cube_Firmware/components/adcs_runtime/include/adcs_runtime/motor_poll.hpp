#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include "motor_transport/mcp_bus.hpp"
namespace adcs_runtime {
struct MotorBus {
    void* context=nullptr;
    motor_transport::BusResult (*send)(void*,const motor_transport::Frame&)=nullptr;
    motor_transport::BusResult (*receive)(void*,motor_transport::Frame&)=nullptr;
};
struct MotorPollConfig {
    motor_transport::FeedbackConfig feedback;
    std::uint64_t period_us=0;
    // Optional retry delay for missing replies and transient CAN bus/reply
    // errors. Zero keeps these faults latched until reset(). Clock faults are
    // always terminal. Actuator runtimes must remain faulted/stopped after an
    // invalid feedback sample even if read-only polling later recovers.
    std::uint64_t timeout_retry_delay_us=0;
};
enum class MotorPollState { Unconfigured, Draining, Idle, Waiting, Fault };
enum class MotorPollFault { None, Clock, Bus, Busy, Timeout, Reply };
struct MotorPollCounters {
    std::uint32_t poller_calls=0;
    std::array<std::uint32_t,3> wheel_queries_sent{};
    std::array<std::uint32_t,3> wheel_query_attempts{};
    std::array<std::uint32_t,3> wheel_query_send_busy{};
    std::array<std::uint32_t,3> wheel_query_send_errors{};
    std::array<std::uint32_t,3> wheel_query_encode_errors{};
    std::array<std::uint32_t,3> wheel_replies_accepted{};
    std::array<std::uint32_t,3> wheel_reply_timeouts{};
    std::array<std::uint32_t,3> wheel_reply_errors{};
    std::array<std::uint32_t,3> wheel_reply_latency_count{};
    std::array<std::uint64_t,3> wheel_reply_latency_sum_us{};
    std::array<std::uint64_t,3> wheel_reply_latency_min_us{};
    std::array<std::uint64_t,3> wheel_reply_latency_max_us{};
    std::array<std::uint64_t,3> wheel_reply_latency_last_us{};
    std::array<std::uint32_t,3> bus_receive_errors{};
    std::array<std::uint32_t,3> bus_rx_overflows{};
    std::array<std::uint32_t,3> bus_drained_frames{};
    std::array<std::uint32_t,3> bus_unmatched_frames{};
};
// Read-only C7 integration. This owner NEVER encodes torque, mode or stop writes.
class MotorPoller {
public:
    MotorPoller(const MotorPollConfig&,MotorBus) noexcept;
    MotorPoller(const MotorPollConfig&,const std::array<MotorBus,3>&) noexcept;
    void poll(std::uint64_t now) noexcept;
    bool set_freshness_timeout_us(std::uint64_t timeout_us) noexcept;
    bool reset(std::uint32_t greater_epoch) noexcept;
    // Runs one fixed-key moteus `conf get` transaction as the existing sole
    // CAN-FD receive owner. The caller must serialize this with can_lock and
    // keep actuator output disabled while it runs.
    bool read_controller_config(bool actuator_outputs_disabled, std::uint8_t wheel,
                                const char* parameter,
                                char* output, std::size_t capacity,
                                std::uint64_t timeout_us, void* clock_context,
                                std::uint64_t (*now_us)(void*),
                                void (*wait_1ms)(void*)) noexcept;
    adcs::MotorFeedback feedback(std::uint64_t now) const noexcept;
    MotorPollState state() const noexcept {return state_;}
    MotorPollFault fault() const noexcept {return fault_;}
private:
    void fail(MotorPollFault reason) noexcept;
    void retry_bus(std::uint8_t bus, std::uint64_t now, MotorPollFault reason,
                   unsigned additional_retry_mask = 0) noexcept;
    bool poll_bus(std::uint8_t bus, std::uint64_t now) noexcept;
    void refresh_state() noexcept;
    void restart_polling_same_epoch() noexcept;
    MotorPollConfig config_;
    std::array<MotorBus,3> buses_{};
    std::array<bool,3> used_buses_{};
    std::array<unsigned,3> bus_wheel_masks_{};
    std::array<unsigned,3> bus_pending_masks_{};
    std::array<unsigned,3> bus_retry_masks_{};
    std::array<std::uint64_t,3> bus_sent_us_{};
    std::array<std::uint64_t,3> wheel_sent_us_{};
    std::array<std::uint64_t,3> bus_next_due_us_{};
    std::array<std::uint64_t,3> bus_quiet_since_us_{};
    std::array<bool,3> bus_draining_{};
    motor_transport::FeedbackBank bank_;
    MotorPollState state_=MotorPollState::Unconfigured;
    MotorPollFault fault_=MotorPollFault::None;
    std::uint64_t last_=0;
    MotorPollCounters counters_{};
    bool seen_time_=false;
};
} // namespace adcs_runtime
