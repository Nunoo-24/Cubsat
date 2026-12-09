#pragma once
#include "adcs_tmtc/session.hpp"

namespace adcs_runtime {
struct TransportConfig {
    std::uint64_t partial_timeout_us = 2000000;
    std::uint64_t output_timeout_us = 2000000;
    std::uint64_t publication_period_us = 100000;
};
enum class DisconnectReason { None, Peer, Protocol, OutputOverflow, PartialTimeout, OutputTimeout, Clock, Network };
// Serialized owner only. Bounded queue; no socket or clock access here.
class Connection {
public:
    static constexpr std::size_t kReceiveBudget = 256;
    static constexpr std::size_t kOutputCapacity = 8192;
    explicit Connection(TransportConfig config = {}, adcs_tmtc::MotorCheckHandler motor_check = {},
                        adcs_tmtc::PidPresetHandler pid_presets = {},
                        adcs_tmtc::ApplyCalibrationHandler calibration = {},
                        adcs_tmtc::StabilizationHandler stabilization = {},
                        adcs_tmtc::EstimatorSourcesHandler estimator_sources = {},
                        adcs_tmtc::MotorPulseHandler motor_pulse = {},
                        adcs_tmtc::WheelRpmHandler wheel_rpm = {},
                        adcs_tmtc::MoteusConfigHandler moteus_config = {}) noexcept
        : config_(config), session_(0, motor_check, pid_presets, calibration, stabilization,
                                    estimator_sources, motor_pulse, wheel_rpm, moteus_config) {}
    void connect(std::uint64_t now) noexcept;
    void disconnect(DisconnectReason reason) noexcept;
    void finish_input() noexcept;
    void receive(const char*, std::size_t, const adcs::TelemetrySnapshot&, std::uint64_t now);
    void poll(const adcs::TelemetrySnapshot&, const adcs::TimeContext&, std::uint64_t now,
              const adcs_tmtc::CameraFrameView* camera = nullptr);
    const char* output() const noexcept { return bytes_.data(); }
    std::size_t pending() const noexcept { return used_; }
    void consume(std::size_t count) noexcept;
    bool active() const noexcept { return active_; }
    bool closing() const noexcept { return closing_; }
    bool may_receive() const noexcept { return active_ && !closing_ && used_ < kOutputCapacity/2; }
    DisconnectReason reason() const noexcept { return reason_; }
    std::uint64_t next_sequence() const noexcept { return session_.next_sequence(); }
private:
    static bool enqueue(void*, const char*, std::size_t);
    bool clock_ok(std::uint64_t) noexcept;
    TransportConfig config_;
    adcs_tmtc::Session session_;
    std::array<char,kOutputCapacity> bytes_{};
    std::size_t used_ = 0;
    std::uint64_t last_now_ = 0, partial_since_ = 0, output_since_ = 0, published_ = 0;
    bool active_ = false, closing_ = false;
    DisconnectReason reason_ = DisconnectReason::None;
};
} // namespace adcs_runtime
