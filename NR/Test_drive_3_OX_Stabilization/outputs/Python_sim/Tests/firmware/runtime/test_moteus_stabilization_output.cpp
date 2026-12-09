#include "adcs_runtime/features/stabilization/moteus_stabilization_output.hpp"
#include "motor_transport/moteus.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

namespace {
int failures = 0;
#define CHECK(condition) do { if (!(condition)) { \
    std::fprintf(stderr, "line %d: %s\n", __LINE__, #condition); ++failures; \
} } while (false)

struct FakeCan {
    struct Sent { std::uint8_t bus; motor_transport::Frame frame; };
    std::vector<Sent> sent;
    std::vector<motor_transport::Frame> replies;
    std::size_t next_reply = 0;
    std::uint64_t now = 1'000;
    std::uint32_t stop_transactions_begun = 0;
    std::uint32_t stop_transactions_ended = 0;
    int fail_send_at = -1;
    std::uint8_t reply_mode = 0;
    std::uint8_t reply_fault = 0;
    double reply_output_turns_s = 0.0;
    std::uint8_t reply_speed_node = 0;
    double reply_node_output_turns_s = 0.0;
    bool reply_to_query = true;
    bool fail_stop_transaction = false;

    static motor_transport::Frame make_reply(std::uint8_t node, std::uint8_t host,
                                             std::uint8_t mode, std::uint8_t fault,
                                             double output_turns_s) {
        motor_transport::Frame response;
        response.id = (static_cast<std::uint32_t>(node) << 8U) | host;
        response.size = 12;
        const float speed = static_cast<float>(output_turns_s);
        std::uint32_t speed_bits = 0;
        std::memcpy(&speed_bits, &speed, sizeof(speed_bits));
        const std::uint8_t payload[] = {
            0x21, 0, mode, 0x2d, 2,
            static_cast<std::uint8_t>(speed_bits),
            static_cast<std::uint8_t>(speed_bits >> 8U),
            static_cast<std::uint8_t>(speed_bits >> 16U),
            static_cast<std::uint8_t>(speed_bits >> 24U),
            0x21, 0x0f, fault};
        std::memcpy(response.data.data(), payload, sizeof(payload));
        return response;
    }

    static motor_transport::BusResult send(void* context, std::uint8_t bus,
                                           const motor_transport::Frame& frame) {
        auto& self = *static_cast<FakeCan*>(context);
        self.sent.push_back({bus, frame});
        if (static_cast<int>(self.sent.size()) == self.fail_send_at)
            return motor_transport::BusResult::IoError;
        if (self.reply_to_query && frame.size == 6 && frame.data[0] == 0x11 &&
            frame.data[2] == 0x1d) {
            const auto node = static_cast<std::uint8_t>(frame.id & 0x7fU);
            const auto host = static_cast<std::uint8_t>((frame.id >> 8U) & 0x7fU);
            const double speed = node == self.reply_speed_node
                ? self.reply_node_output_turns_s : self.reply_output_turns_s;
            self.replies.push_back(make_reply(node, host, self.reply_mode, self.reply_fault,
                                              speed));
        }
        return motor_transport::BusResult::Ok;
    }
    static motor_transport::BusResult receive(void* context, std::uint8_t,
                                              motor_transport::Frame& frame) {
        auto& self = *static_cast<FakeCan*>(context);
        if (self.next_reply >= self.replies.size()) return motor_transport::BusResult::Empty;
        frame = self.replies[self.next_reply++];
        self.now += 1'000;
        return motor_transport::BusResult::Ok;
    }
    static std::uint64_t clock(void* context) { return static_cast<FakeCan*>(context)->now; }
    static void wait(void* context) { static_cast<FakeCan*>(context)->now += 1'000; }
    static bool begin_stop_transaction(void* context) {
        auto& self = *static_cast<FakeCan*>(context);
        if (self.fail_stop_transaction) return false;
        ++self.stop_transactions_begun;
        return true;
    }
    static void end_stop_transaction(void* context) {
        ++static_cast<FakeCan*>(context)->stop_transactions_ended;
    }
    adcs_runtime::MoteusStabilizationCanIo io() {
        return {this, send, receive, clock, wait,
                begin_stop_transaction, end_stop_transaction};
    }
};

adcs_runtime::MoteusStabilizationProfile verified_profile() {
    adcs_runtime::MoteusStabilizationProfile profile;
    profile.profile_verified = true;
    profile.mapping_verified = true;
    profile.torque_limit_verified = true;
    profile.stop_behavior_verified = true;
    // Synthetic fixtures only: no mapping is asserted for the physical Cube.
    profile.nodes = {11, 12, 13};
    profile.buses = {0, 0, 1};
    profile.host = 42;
    profile.rated_max_torque_nm = {0.20, 0.40, 0.60};
    profile.hard_torque_limit_nm = {0.10, 0.20, 0.30};
    profile.wheel_radians_per_output_turn = {
        6.283185307179586, 6.283185307179586, 6.283185307179586};
    profile.stop_speed_tolerance_rad_s = 0.1;
    profile.stop_confirmation_dwell_us = 3'000;
    profile.command_watchdog_s = 0.05;
    profile.command_max_age_us = 20'000;
    profile.epoch = 7;
    profile.stop_confirm_timeout_us = 20'000;
    return profile;
}

adcs::WheelTorqueRequest valid_request(std::uint64_t timestamp = 1'000) {
    adcs::WheelTorqueRequest request;
    request.enabled = true;
    request.meta = {timestamp, adcs::ClockDomain::Monotonic,
                    adcs::DataSource::Hardware, adcs::SampleValidity::Valid, 7};
    request.motor_torque_nm = {0.05, -0.10, 0.25};
    return request;
}

float torque_register(const motor_transport::Frame& frame, std::uint8_t wanted) {
    for (std::size_t i = 3; i + 5 <= frame.size;) {
        const auto opcode = frame.data[i++];
        if (opcode != 0x0d || i + 5 > frame.size) return std::numeric_limits<float>::quiet_NaN();
        const auto reg = frame.data[i++];
        std::uint32_t bits = 0;
        for (unsigned j = 0; j < 4; ++j) bits |= std::uint32_t(frame.data[i++]) << (j * 8U);
        float value = 0.0F;
        std::memcpy(&value, &bits, sizeof(value));
        if (reg == wanted) return value;
    }
    return std::numeric_limits<float>::quiet_NaN();
}
}  // namespace

int main() {
    using namespace adcs_runtime;

    FakeCan disabled_bus;
    MoteusStabilizationOutput disabled({}, disabled_bus.io());
    CHECK(!disabled.configured());
    CHECK(!disabled.apply_torque(valid_request()));
    CHECK(!disabled.stop_all());
    CHECK(disabled_bus.sent.empty());

    auto profile = verified_profile();
    FakeCan can;
    MoteusStabilizationOutput output(profile, can.io());
    CHECK(output.configured());

    auto over_half_limit = profile;
    over_half_limit.hard_torque_limit_nm[0] = 0.1001;
    CHECK(!MoteusStabilizationOutput(over_half_limit, can.io()).configured());
    auto stale_window = profile;
    stale_window.command_max_age_us = 100'001;
    CHECK(!MoteusStabilizationOutput(stale_window, can.io()).configured());
    CHECK(output.apply_torque(valid_request()));
    CHECK(can.sent.size() == 3);
    CHECK(can.sent[0].bus == 0 && can.sent[1].bus == 0 && can.sent[2].bus == 1);
    for (std::size_t i = 0; i < 3; ++i) {
        const auto& frame = can.sent[i].frame;
        CHECK(frame.data[2] == 10);  // moteus torque mode
        CHECK((frame.id & 0x7fU) == profile.nodes[i]);
        CHECK(std::abs(torque_register(frame, 0x22) -
                       static_cast<float>(valid_request().motor_torque_nm[i])) < 1e-6F);
        CHECK(torque_register(frame, 0x25) <=
              static_cast<float>(profile.hard_torque_limit_nm[i]));
    }

    auto oversized = valid_request();
    oversized.motor_torque_nm[1] = profile.hard_torque_limit_nm[1] + 0.001;
    const auto before_reject = can.sent.size();
    CHECK(!output.apply_torque(oversized));
    CHECK(can.sent.size() == before_reject);  // validate all wheels before writing any
    auto stale = valid_request(0);
    can.now = 50'000;
    CHECK(!output.apply_torque(stale));
    CHECK(can.sent.size() == before_reject);
    can.now = 1'000;
    auto simulated = valid_request();
    simulated.meta.source = adcs::DataSource::Simulated;
    CHECK(!output.apply_torque(simulated));
    CHECK(can.sent.size() == before_reject);

    const auto before_stop = can.sent.size();
    const auto stop_started = can.now;
    CHECK(output.stop_all());
    CHECK(can.sent.size() >= before_stop + 6);  // stops, then repeated queries for dwell
    for (std::size_t i = before_stop; i < before_stop + 3; ++i)
        CHECK(can.sent[i].frame.data[2] == 0);
    for (std::size_t i = before_stop + 3; i < can.sent.size(); ++i)
        CHECK(can.sent[i].frame.data[0] == 0x11);
    CHECK(can.now - stop_started >= profile.stop_confirmation_dwell_us);
    CHECK(can.stop_transactions_begun == 1 && can.stop_transactions_ended == 1);
    for (const auto node : profile.nodes) {
        std::size_t node_queries = 0;
        for (std::size_t i = before_stop + 3; i < can.sent.size(); ++i) {
            const auto& frame = can.sent[i].frame;
            if (frame.data[2] == 0x1d && (frame.id & 0x7fU) == node)
                ++node_queries;
        }
        CHECK(node_queries >= 3);  // distinct per-node replies span the 3 ms dwell
    }

    FakeCan wrong_mode;
    wrong_mode.reply_mode = 10;
    MoteusStabilizationOutput mode_not_stopped(profile, wrong_mode.io());
    CHECK(!mode_not_stopped.stop_all());

    FakeCan faulted;
    faulted.reply_fault = 1;
    MoteusStabilizationOutput fault_reply(profile, faulted.io());
    CHECK(!fault_reply.stop_all());

    for (const auto node : profile.nodes) {
        FakeCan moving;
        moving.reply_speed_node = node;
        moving.reply_node_output_turns_s = 0.1; // 0.628 rad/s exceeds the stop band
        MoteusStabilizationOutput speed_not_stopped(profile, moving.io());
        CHECK(!speed_not_stopped.stop_all());
    }

    FakeCan poller_busy;
    poller_busy.fail_stop_transaction = true;
    MoteusStabilizationOutput no_transaction(profile, poller_busy.io());
    CHECK(!no_transaction.stop_all());
    CHECK(poller_busy.sent.empty());
    CHECK(poller_busy.stop_transactions_ended == 0);

    FakeCan queued_stale;
    queued_stale.replies.push_back(FakeCan::make_reply(profile.nodes[0], profile.host,
                                                        0, 0, 0.0));
    queued_stale.reply_mode = 10; // the actual post-stop reply must reject the stop
    MoteusStabilizationOutput stale_reply(profile, queued_stale.io());
    CHECK(!stale_reply.stop_all());  // queued old mode-0 reply is drained, never accepted

    FakeCan no_reply;
    no_reply.reply_to_query = false;
    MoteusStabilizationOutput timeout(profile, no_reply.io());
    CHECK(!timeout.stop_all());
    CHECK(no_reply.now <= can.now + 1'000'000);

    FakeCan partial;
    partial.fail_send_at = 2;
    MoteusStabilizationOutput partial_write(profile, partial.io());
    CHECK(!partial_write.apply_torque(valid_request()));
    // Even after a later-wheel torque write fails, stop frames for all three
    // configured nodes are attempted; no device output is involved in this test.
    CHECK(partial.sent.size() >= 5);
    CHECK(partial.sent[2].frame.data[2] == 0 && partial.sent[3].frame.data[2] == 0 &&
          partial.sent[4].frame.data[2] == 0);

    auto unverified = verified_profile();
    unverified.stop_behavior_verified = false;
    FakeCan no_output_bus;
    MoteusStabilizationOutput unverified_output(unverified, no_output_bus.io());
    CHECK(!unverified_output.configured());
    CHECK(!unverified_output.apply_torque(valid_request()));
    CHECK(no_output_bus.sent.empty());

    auto invalid_dwell = verified_profile();
    invalid_dwell.stop_confirmation_dwell_us =
        invalid_dwell.stop_confirm_timeout_us + 1;
    CHECK(!MoteusStabilizationOutput(invalid_dwell, no_output_bus.io()).configured());

    return failures ? 1 : 0;
}
