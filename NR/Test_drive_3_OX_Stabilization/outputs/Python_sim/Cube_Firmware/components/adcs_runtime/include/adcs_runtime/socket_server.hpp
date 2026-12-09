#pragma once
#include "adcs_runtime/connection.hpp"
#include <cstdint>
namespace adcs_runtime {
// IPv4 BSD socket adapter shared by host and lwIP. All methods have one owner.
// Each poll accepts/rejects at most one peer, reads <=256 and sends <=1025 bytes.
class SocketServer {
public:
    explicit SocketServer(TransportConfig config = {}, adcs_tmtc::MotorCheckHandler motor_check = {},
                          adcs_tmtc::PidPresetHandler pid_presets = {},
                          adcs_tmtc::ApplyCalibrationHandler calibration = {},
                          adcs_tmtc::StabilizationHandler stabilization = {},
                          adcs_tmtc::EstimatorSourcesHandler estimator_sources = {},
                          adcs_tmtc::MotorPulseHandler motor_pulse = {},
                          adcs_tmtc::WheelRpmHandler wheel_rpm = {},
                          adcs_tmtc::MoteusConfigHandler moteus_config = {}) noexcept
        :connection_(config, motor_check, pid_presets, calibration, stabilization,
                     estimator_sources, motor_pulse, wheel_rpm, moteus_config){}
    ~SocketServer();
    SocketServer(const SocketServer&)=delete;
    SocketServer& operator=(const SocketServer&)=delete;
    bool open(const char* ipv4,std::uint16_t port) noexcept;
    void close() noexcept;
    void poll(const adcs::TelemetrySnapshot&,const adcs::TimeContext&,std::uint64_t now,
              const adcs_tmtc::CameraFrameView* camera = nullptr);
    std::uint16_t port() const noexcept {return port_;}
    bool listening() const noexcept {return listener_!=invalid_;}
    const Connection& connection() const noexcept {return connection_;}
private:
    static constexpr std::uintptr_t invalid_=~std::uintptr_t{0};
    void drop(DisconnectReason) noexcept;
    std::uintptr_t listener_=invalid_,peer_=invalid_;
    std::uint16_t port_=0;
    bool platform_ready_=false;
    Connection connection_;
};
} // namespace adcs_runtime
