#include "adcs_runtime/esp_runtime.hpp"
// Wires board-selected drivers, local observation, TMTC and optional runtime tasks.
#include "adcs_runtime/board_profile.hpp"
#include "adcs_runtime/features/estimator/estimator_config_gate.hpp"
#include "adcs_runtime/features/camera/camera_capture.hpp"
#include "adcs_runtime/features/battery/low_battery_buzzer.hpp"
#include "adcs_runtime/features/motor_check/motor_check_runtime.hpp"
#include "adcs_runtime/features/motor_pulse/single_motor_pulse_runtime.hpp"
#include "motor_transport/mcp_ram_probe.hpp"
#include "adcs_runtime/observation.hpp"
#include "adcs_runtime/features/pid/pid_preset_nvs_store.hpp"
#include "adcs_runtime/socket_server.hpp"
#include "adcs/ground_station_calibration_transfer.hpp"
#include "sensing_drivers/bus/esp_i2c_bus.hpp"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "driver/usb_serial_jtag.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <optional>

#ifdef ADCS_RUNTIME_PROFILE_HEADER
#include ADCS_RUNTIME_PROFILE_HEADER
#else
namespace adcs_runtime {inline BoardProfile make_board_profile(){return {};}}
#endif

#if CONFIG_FREERTOS_HZ < 1000
#error "C8 requires a fresh runtime sdkconfig with CONFIG_FREERTOS_HZ=1000"
#endif
namespace adcs_runtime {
namespace {
constexpr const char* tag="adcs_runtime";
constexpr std::size_t kCameraFrameCapacity=48U*1024U;
constexpr std::uint64_t kSensorObservationPeriodUs=1000;
std::uint64_t now_us(){return static_cast<std::uint64_t>(esp_timer_get_time());}
std::uint64_t observation_clock(void*){return now_us();}
std::atomic<bool> has_ip{false};
std::atomic<bool> wifi_started{false};
std::atomic<bool> wifi_ap_mode{false};
std::atomic<std::uint8_t> wifi_start_error{0};
std::atomic<std::uint16_t> wifi_disconnect_reason{0};
std::atomic<bool> wifi_disconnect_reason_valid{false};
std::atomic<esp_netif_t*> wifi_netif{nullptr};
std::atomic<bool> tasks_ready{false};
std::atomic<std::uint32_t> network_generation{0};
SemaphoreHandle_t snapshot_lock=nullptr;
SemaphoreHandle_t can_lock=nullptr;
SemaphoreHandle_t motor_poller_lock=nullptr;
SemaphoreHandle_t motor_output_lock=nullptr;
SemaphoreHandle_t motor_check_lock=nullptr;
SemaphoreHandle_t stabilization_lock=nullptr;
SemaphoreHandle_t camera_lock=nullptr;
adcs::TelemetrySnapshot shared_snapshot;
adcs::MotorFeedback shared_motor_feedback;
CameraCapture camera_capture;
LowBatteryBuzzer low_battery_buzzer;
TimingStats shared_timing;
std::atomic<std::uint32_t> snapshot_skips{0};
TaskHandle_t observation_handle=nullptr;

struct Devices {
    struct CanPort { Devices* owner=nullptr; std::uint8_t index=0; };
    explicit Devices(const BoardProfile& profile):imu(i2c,profile.imu),mag(i2c,profile.mag){
        for(std::uint8_t i=0;i<can_ports.size();++i)can_ports[i]={this,i};
    }
    sensing_drivers::EspI2cBus i2c;
    adcs::Mpu6050 imu;
    adcs::Lis3mdl mag;
    sensing_drivers::BatteryAdc battery;
    motor_transport::EspSpi spi;
    std::array<motor_transport::McpBus,3> can;
    std::array<CanPort,3> can_ports;
    std::uint8_t can_bus_count=0;
    MotorPoller* motor=nullptr;
    std::atomic<bool> motor_check_link_lost{false};
    std::atomic<const char*> motor_check_send_detail{"CAN_TX_NOT_ATTEMPTED"};
    std::atomic<bool> motor_check_send_pending{false};
};
adcs::RawImuReading read_imu(void* p,std::uint64_t now){return static_cast<Devices*>(p)->imu.read(now);}
adcs::RawMagReading read_mag(void* p,std::uint64_t now){return static_cast<Devices*>(p)->mag.read(now);}
adcs::BatteryReading read_battery(void* p,std::uint64_t){return static_cast<Devices*>(p)->battery.read();}
adcs::MotorFeedback read_motor(void* p,std::uint64_t now){
    static std::array<motor_transport::BusDiagnosticStatus,3> last_bus_status{};
    static std::array<std::uint64_t,3> last_bus_status_us{};
    static std::uint64_t next_bus_status_read_us=0;
    auto& devices=*static_cast<Devices*>(p);
    if(devices.motor_check_send_pending.load())return {};
    // Serialize MotorPoller state separately from SPI access. Taking can_lock
    // for the whole three-bus drain can starve actuator CAN frames.
    if(!devices.motor || !motor_poller_lock ||
       xSemaphoreTake(motor_poller_lock,0)!=pdTRUE)return {};
    if(devices.motor_check_send_pending.load()){
        xSemaphoreGive(motor_poller_lock);
        return {};
    }
    devices.motor->poll(now);
    auto feedback=devices.motor->feedback(now);
    if(now>=next_bus_status_read_us){
        next_bus_status_read_us=now+250'000;
        if(can_lock && xSemaphoreTake(can_lock,pdMS_TO_TICKS(5))==pdTRUE){
            for(std::uint8_t bus=0;bus<devices.can_bus_count && bus<3;++bus){
                motor_transport::BusDiagnosticStatus status{};
                if(devices.can[bus].diagnostic_status(status)){
                    last_bus_status[bus]=status;
                    last_bus_status_us[bus]=now;
                }
            }
            xSemaphoreGive(can_lock);
        }
    }
    for(std::uint8_t bus=0;bus<3;++bus){
        const auto& status=last_bus_status[bus];
        feedback.diagnostics.poll_bus_tx_error_count[bus]=status.tx_error_count;
        feedback.diagnostics.poll_bus_rx_error_count[bus]=status.rx_error_count;
        feedback.diagnostics.poll_bus_error_status[bus]=status.error_status;
        feedback.diagnostics.poll_bus_tx_fifo_status[bus]=status.tx_fifo_status;
        feedback.diagnostics.poll_bus_diagnostic_valid[bus]=status.valid;
        feedback.diagnostics.poll_bus_diagnostic_timestamp_us[bus]=last_bus_status_us[bus];
    }
    xSemaphoreGive(motor_poller_lock);
    return feedback;
}
MotorCheckIo::Feedback check_motor_feedback(void*,const MoteusMotorCheckProfile& profile,
                                             bool preflight,std::uint8_t wheel,
                                             std::uint8_t expected_mode,
                                             std::uint64_t after_us,std::uint64_t now){
    // Controller command handling needs a consistent telemetry snapshot. A
    // zero-wait read can collide with observation_task's short snapshot copy;
    // returning Waiting in that case makes a healthy target refresh look
    // rejected. Bound the wait so freshness and fault checks remain fail-closed.
    if(!snapshot_lock||xSemaphoreTake(snapshot_lock,pdMS_TO_TICKS(5))!=pdTRUE)
        return MotorCheckIo::Feedback::Waiting;
    const auto snapshot=shared_snapshot;
    xSemaphoreGive(snapshot_lock);
    return validate_moteus_motor_check_feedback(profile,preflight,wheel,expected_mode,
        after_us,now,snapshot.wheels,snapshot.motor_diagnostics);
}
const char* check_motor_feedback_detail(void*,const MoteusMotorCheckProfile& profile,
                                         bool preflight,std::uint8_t wheel,
                                         std::uint8_t expected_mode,
                                         std::uint64_t after_us,std::uint64_t now){
    if(!snapshot_lock||xSemaphoreTake(snapshot_lock,pdMS_TO_TICKS(5))!=pdTRUE)
        return "MOTOR_SNAPSHOT_LOCK_BUSY";
    const auto snapshot=shared_snapshot;
    xSemaphoreGive(snapshot_lock);
    const char* detail="X_FEEDBACK_DETAIL_UNAVAILABLE";
    (void)validate_moteus_motor_check_feedback(profile,preflight,wheel,expected_mode,
        after_us,now,snapshot.wheels,snapshot.motor_diagnostics,&detail);
    return detail;
}
std::uint64_t motor_feedback_timestamp_us(void*, std::uint8_t wheel) {
    if(wheel>=adcs::kWheelCount)return 0;
    if(!snapshot_lock||xSemaphoreTake(snapshot_lock,pdMS_TO_TICKS(5))!=pdTRUE)return 0;
    const auto snapshot=shared_snapshot;
    xSemaphoreGive(snapshot_lock);
    const auto& speeds=snapshot.wheels;
    const auto& diagnostics=snapshot.motor_diagnostics;
    if(!speeds.sample_valid[wheel]||!diagnostics.sample_valid[wheel]||
       speeds.sample_timestamp_us[wheel]==0||diagnostics.sample_timestamp_us[wheel]==0||
       speeds.meta.source!=adcs::DataSource::Hardware||
       diagnostics.meta.source!=adcs::DataSource::Hardware||
       speeds.meta.clock_domain!=adcs::ClockDomain::Monotonic||
       diagnostics.meta.clock_domain!=adcs::ClockDomain::Monotonic||
       speeds.meta.epoch!=diagnostics.meta.epoch)return 0;
    return speeds.sample_timestamp_us[wheel]<diagnostics.sample_timestamp_us[wheel] ?
        speeds.sample_timestamp_us[wheel] : diagnostics.sample_timestamp_us[wheel];
}
bool set_motor_feedback_freshness_us(void* context, std::uint64_t timeout_us) {
    auto& devices = *static_cast<Devices*>(context);
    if (!devices.motor || !motor_poller_lock ||
        xSemaphoreTake(motor_poller_lock, pdMS_TO_TICKS(10)) != pdTRUE) return false;
    const bool updated = devices.motor->set_freshness_timeout_us(timeout_us);
    xSemaphoreGive(motor_poller_lock);
    return updated;
}
bool single_motor_pulse_battery_ok(void*, const SingleMotorPulseConfig& config,
                                  std::uint64_t now) {
    if(!snapshot_lock||xSemaphoreTake(snapshot_lock,pdMS_TO_TICKS(2))!=pdTRUE)return false;
    const auto battery=shared_snapshot.battery;
    xSemaphoreGive(snapshot_lock);
    return battery.available&&
        battery.meta.validity==adcs::SampleValidity::Valid&&
        battery.meta.source==adcs::DataSource::Hardware&&
        battery.meta.clock_domain==adcs::ClockDomain::Monotonic&&
        now>=battery.meta.timestamp_us&&now-battery.meta.timestamp_us<=config.battery_max_age_us&&
        std::isfinite(battery.voltage_V)&&
        battery.voltage_V>=config.minimum_battery_voltage_v&&
        battery.voltage_V<=config.maximum_battery_voltage_v;
}
motor_transport::BusResult can_send(void* p,const motor_transport::Frame& f){
    const auto& port=*static_cast<Devices::CanPort*>(p);
    auto& devices=*port.owner;
    if(devices.motor_check_send_pending.load())return motor_transport::BusResult::Busy;
    if(!can_lock||xSemaphoreTake(can_lock,pdMS_TO_TICKS(5))!=pdTRUE)
        return motor_transport::BusResult::Busy;
    if(devices.motor_check_send_pending.load()){
        xSemaphoreGive(can_lock);
        return motor_transport::BusResult::Busy;
    }
    const auto result=devices.can[port.index].send(f);
    xSemaphoreGive(can_lock);
    return result;
}
motor_transport::BusResult can_receive(void* p,motor_transport::Frame& f){
    const auto& port=*static_cast<Devices::CanPort*>(p);
    auto& devices=*port.owner;
    if(devices.motor_check_send_pending.load())return motor_transport::BusResult::Empty;
    if(!can_lock||xSemaphoreTake(can_lock,pdMS_TO_TICKS(5))!=pdTRUE)
        return motor_transport::BusResult::Busy;
    if(devices.motor_check_send_pending.load()){
        xSemaphoreGive(can_lock);
        return motor_transport::BusResult::Empty;
    }
    const auto result=devices.can[port.index].receive(f);
    xSemaphoreGive(can_lock);
    return result;
}
std::uint64_t moteus_config_now_us(void*) { return now_us(); }
void moteus_config_wait_1ms(void*) { vTaskDelay(pdMS_TO_TICKS(1)); }
struct MoteusConfigRuntimeContext {
    const BoardProfile* profile = nullptr;
    Devices* devices = nullptr;
};
bool moteus_config_read(void* context, std::uint8_t wheel,
                        adcs::MoteusConfigParameter parameter,
                        adcs_tmtc::MoteusConfigResult& result,
                        adcs_tmtc::CommandReject& rejection) {
    auto& runtime = *static_cast<MoteusConfigRuntimeContext*>(context);
    if (!runtime.profile || !runtime.devices || !runtime.devices->motor ||
        wheel < 1 || wheel > 3 || runtime.profile->enable_wheel_rpm_control ||
        runtime.profile->enable_three_axis_motor_check) {
        rejection = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (!motor_poller_lock ||
        xSemaphoreTake(motor_poller_lock, pdMS_TO_TICKS(5)) != pdTRUE) {
        rejection = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    char value[sizeof(result.value)]{};
    const bool read = runtime.devices->motor->read_controller_config(
        !runtime.profile->enable_wheel_rpm_control &&
            !runtime.profile->enable_three_axis_motor_check,
        static_cast<std::uint8_t>(wheel - 1),
        adcs::moteus_config_parameter_name(parameter), value, sizeof(value),
        500'000, nullptr, moteus_config_now_us, moteus_config_wait_1ms);
    xSemaphoreGive(motor_poller_lock);
    if (!read) {
        rejection = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    result.wheel_index = wheel;
    result.node_id = runtime.profile->motor.feedback.nodes[wheel - 1];
    result.bus_index = runtime.profile->motor.feedback.buses[wheel - 1];
    std::memcpy(result.value, value, sizeof(result.value));
    result.value[sizeof(result.value) - 1] = '\0';
    rejection = adcs_tmtc::CommandReject::None;
    return true;
}
motor_transport::BusResult can_send_motor_check(void* p,std::uint8_t bus,
                                                const motor_transport::Frame& f){
    auto& devices=*static_cast<Devices*>(p);
    const auto finish = [&devices](motor_transport::BusResult result, const char* detail) {
        devices.motor_check_send_detail.store(detail);
        return result;
    };
    if(bus>=devices.can_bus_count)
        return finish(motor_transport::BusResult::NotReady,"CAN_BUS_INDEX_INVALID");
    // A disconnect is latched before its best-effort sequencer callback. Block
    // any racing current-mode refresh immediately, but always permit mode-0
    // stop frames while the motor owner services that latch.
    const bool stop_frame=f.size>2&&f.data[2]==0;
    const bool read_only_query=f.size>=6&&f.data[0]==0x11&&f.data[2]==0x1d;
    if(devices.motor_check_link_lost.load()&&!stop_frame&&!read_only_query)
        return finish(motor_transport::BusResult::Busy,"CAN_LINK_LOST_INHIBIT");
    // Give a pending actuator frame priority over the next observation poll.
    // The current poll call, if already in progress, retains the lock until
    // its bounded FIFO drain finishes; allow that operation time to complete.
    devices.motor_check_send_pending.store(true);
    if(!can_lock||xSemaphoreTake(can_lock,pdMS_TO_TICKS(50))!=pdTRUE){
        devices.motor_check_send_pending.store(false);
        return finish(motor_transport::BusResult::Busy,"CAN_LOCK_TIMEOUT");
    }
    const auto result=devices.can[bus].send(f);
    xSemaphoreGive(can_lock);
    devices.motor_check_send_pending.store(false);
    const char* detail="CAN_RESULT_UNKNOWN";
    switch(result){
        case motor_transport::BusResult::Ok: detail="CAN_TX_OK"; break;
        case motor_transport::BusResult::Busy: detail="CAN_TX_FIFO_FULL"; break;
        case motor_transport::BusResult::NotReady: detail="CAN_BUS_NOT_READY"; break;
        case motor_transport::BusResult::Invalid: detail="CAN_FRAME_INVALID"; break;
        case motor_transport::BusResult::IoError: detail="CAN_SPI_OR_MCP_IO_ERROR"; break;
        case motor_transport::BusResult::Overflow: detail="CAN_DRIVER_OVERFLOW"; break;
        case motor_transport::BusResult::Empty: detail="CAN_UNEXPECTED_EMPTY"; break;
    }
    return finish(result,detail);
}
const char* motor_check_send_detail(void* p){
    return static_cast<Devices*>(p)->motor_check_send_detail.load();
}
motor_transport::BusResult can_send_stabilization(void* p,std::uint8_t bus,
                                                  const motor_transport::Frame& f){
    auto& devices=*static_cast<Devices*>(p);
    if(bus>=devices.can_bus_count)return motor_transport::BusResult::NotReady;
    if(!can_lock||xSemaphoreTake(can_lock,pdMS_TO_TICKS(5))!=pdTRUE)
        return motor_transport::BusResult::Busy;
    const auto result=devices.can[bus].send(f);
    xSemaphoreGive(can_lock);
    return result;
}
motor_transport::BusResult can_receive_stabilization(void* p,std::uint8_t bus,
                                                      motor_transport::Frame& f){
    auto& devices=*static_cast<Devices*>(p);
    if(bus>=devices.can_bus_count)return motor_transport::BusResult::NotReady;
    if(!can_lock||xSemaphoreTake(can_lock,pdMS_TO_TICKS(5))!=pdTRUE)
        return motor_transport::BusResult::Busy;
    const auto result=devices.can[bus].receive(f);
    xSemaphoreGive(can_lock);
    return result;
}
bool stabilization_stop_transaction_begin(void*) {
    // Keep the shared MotorPoller from consuming or interleaving replies while
    // the stop adapter sends stop/query frames and verifies each wheel.
    return motor_poller_lock &&
        xSemaphoreTake(motor_poller_lock, pdMS_TO_TICKS(50)) == pdTRUE;
}
void stabilization_stop_transaction_end(void*) {
    if (motor_poller_lock) xSemaphoreGive(motor_poller_lock);
}
std::uint64_t motor_check_now_us(void*){return now_us();}
void motor_check_wait_1ms(void*){vTaskDelay(pdMS_TO_TICKS(1));}

struct PidPresetRuntime {
    PidPresetRuntime() : catalog(store) {}

    bool initialize() {
        // Preserve existing NVS data. In particular, do not erase the partition
        // automatically when initialization reports a version or page error.
        if (nvs_flash_init() != ESP_OK) return false;
        if (!store.open()) return false;
        lock = xSemaphoreCreateMutex();
        if (!lock) return false;
        adcs::PidPresetList presets{};
        if (catalog.list(presets) != adcs::PidPresetStatus::Ok) return false;
        adcs::PidPresetActive active{};
        const auto active_status = catalog.load_active(active);
        if (active_status == adcs::PidPresetStatus::NotFound) {
            adcs::PidConfiguration selected{};
            if (presets.count) selected = presets.presets[0];
            else {
                std::strncpy(selected.name, "BALANCED", sizeof(selected.name) - 1);
                selected.kp_rpm_per_rad = 0.08;
                selected.ki_rpm_per_rad_s = 0.0;
                selected.kd_rpm_s_per_rad = 0.06;
                if (catalog.save(selected, &selected) != adcs::PidPresetStatus::Ok)
                    return false;
            }
            if (catalog.activate(selected.name) != adcs::PidPresetStatus::Ok) return false;
        } else if (active_status != adcs::PidPresetStatus::Ok || !active.available) {
            // Keep a corrupt active record intact for diagnosis. Do not silently
            // select another controller configuration over it.
            return false;
        }
        ready = true;
        return ready;
    }

    adcs::PidPresetStatus begin_mutation() {
        if (!ready) return adcs::PidPresetStatus::StorageFailure;
        if (stabilization && !stabilization->lock_for_configuration())
            return adcs::PidPresetStatus::StorageFailure;
        if (stabilization && !stabilization->configuration_change_allowed_while_locked()) {
            stabilization->unlock_configuration();
            return adcs::PidPresetStatus::StabilizationRunning;
        }
        if (xSemaphoreTake(lock, pdMS_TO_TICKS(20)) != pdTRUE) {
            if (stabilization) stabilization->unlock_configuration();
            return adcs::PidPresetStatus::StorageFailure;
        }
        return adcs::PidPresetStatus::Ok;
    }
    void end_mutation() {
        xSemaphoreGive(lock);
        if (stabilization) stabilization->unlock_configuration();
    }

    adcs_tmtc::PidPresetHandler handler() {
        return ready ? adcs_tmtc::PidPresetHandler{this, list_cb, save_cb, activate_cb, erase_cb} :
                       adcs_tmtc::PidPresetHandler{};
    }

    static adcs::PidPresetStatus list_cb(void* context, adcs::PidPresetList& out) {
        auto& self = *static_cast<PidPresetRuntime*>(context);
        if (!self.ready || xSemaphoreTake(self.lock, pdMS_TO_TICKS(20)) != pdTRUE)
            return adcs::PidPresetStatus::StorageFailure;
        const auto status = self.catalog.list(out);
        xSemaphoreGive(self.lock);
        return status;
    }
    static adcs::PidPresetStatus save_cb(void* context, const adcs::PidConfiguration& requested,
                                         adcs::PidConfiguration* saved) {
        auto& self = *static_cast<PidPresetRuntime*>(context);
        const auto gate = self.begin_mutation();
        if (gate != adcs::PidPresetStatus::Ok) return gate;
        const auto status = self.catalog.save(requested, saved);
        self.end_mutation();
        return status;
    }
    static adcs::PidPresetStatus activate_cb(void* context, const char* name,
                                             adcs::PidConfiguration* activated) {
        auto& self = *static_cast<PidPresetRuntime*>(context);
        const auto gate = self.begin_mutation();
        if (gate != adcs::PidPresetStatus::Ok) return gate;
        const auto status = self.catalog.activate(name, activated);
        self.end_mutation();
        return status;
    }
    static adcs::PidPresetStatus erase_cb(void* context, const char* name) {
        auto& self = *static_cast<PidPresetRuntime*>(context);
        const auto gate = self.begin_mutation();
        if (gate != adcs::PidPresetStatus::Ok) return gate;
        const auto status = self.catalog.erase(name);
        self.end_mutation();
        return status;
    }

    PidPresetNvsStore store;
    adcs::PidPresetCatalog catalog;
    SemaphoreHandle_t lock = nullptr;
    StabilizationRuntime* stabilization = nullptr;
    bool ready = false;
};

// TMTC callbacks run in USB and network tasks; only the observation task may
// mutate the EstimationPipeline. Keep a single validated pending replacement
// behind a short mutex and consume it at the observation-task boundary.
struct CalibrationRuntime {
    explicit CalibrationRuntime(const adcs::EstimationPipelineConfig& base)
        : applied_config_(base) {}

    bool initialize() {
        lock_ = xSemaphoreCreateMutex();
        if (!lock_) return false;
        adcs::GroundStationCalibrationTransferV1 probe;
        probe.sensor_to_body = adcs::Matrix3::identity();
        probe.magnetic_reference_world_T = {25.0e-6, 0.0, 40.0e-6};
        adcs::AppliedGroundStationCalibration applied;
        ready_ = adcs::apply_ground_station_calibration(probe, applied_config_, applied);
        return ready_;
    }

    adcs_tmtc::ApplyCalibrationHandler handler() {
        return ready_ ? adcs_tmtc::ApplyCalibrationHandler{this, submit_cb} :
                        adcs_tmtc::ApplyCalibrationHandler{};
    }

    adcs_tmtc::EstimatorSourcesHandler source_handler() {
        return sources_ready_ ?
            adcs_tmtc::EstimatorSourcesHandler{this, get_sources_cb, set_sources_cb} :
            adcs_tmtc::EstimatorSourcesHandler{};
    }

    void set_stabilization_runtime(StabilizationRuntime* runtime) noexcept { stabilization_ = runtime; }
    void set_sources_ready(bool ready) noexcept { sources_ready_ = ready_ && ready; }

    bool take_pending(adcs::EstimationPipelineConfig& out, std::uint32_t& generation,
                      bool& calibration_transfer) {
        if (!ready_ || xSemaphoreTake(lock_, 0) != pdTRUE) return false;
        const bool have = pending_.has_value() && !in_flight_;
        if (have) {
            out = *pending_;
            generation = pending_generation_;
            calibration_transfer = pending_is_calibration_;
            in_flight_ = true;
        }
        xSemaphoreGive(lock_);
        return have;
    }

    void finish_pending(std::uint32_t generation, const adcs::EstimationPipelineConfig& config,
                        bool success) noexcept {
        if (!ready_ || xSemaphoreTake(lock_, portMAX_DELAY) != pdTRUE) return;
        if (pending_ && in_flight_ && generation == pending_generation_) {
            if (success) {
                applied_config_ = config;
                if (pending_is_calibration_) calibration_applied_ = true;
                last_source_detail_ = "Estimator configuration applied";
            } else {
                last_source_detail_ = "Estimator configuration rejected by owner task";
            }
            pending_.reset();
            pending_is_calibration_ = false;
            in_flight_ = false;
        }
        xSemaphoreGive(lock_);
    }

    bool calibration_applied() {
        if (!ready_ || !lock_ || xSemaphoreTake(lock_, pdMS_TO_TICKS(2)) != pdTRUE)
            return false;
        const bool pending = pending_.has_value() || in_flight_;
        const bool ready = estimator_configuration_ready_for_stabilization(
            calibration_applied_.load(), pending);
        xSemaphoreGive(lock_);
        return ready;
    }

private:
    static bool submit_cb(void* context,
                          const adcs::GroundStationCalibrationTransferV1& transfer,
                          adcs_tmtc::CommandReject& reject) {
        auto& self = *static_cast<CalibrationRuntime*>(context);
        if (!stabilization_lock ||
            xSemaphoreTake(stabilization_lock, pdMS_TO_TICKS(5)) != pdTRUE) {
            reject = adcs_tmtc::CommandReject::NotAllowedNow;
            return false;
        }
        if (self.stabilization_ && self.stabilization_->active_while_locked()) {
            xSemaphoreGive(stabilization_lock);
            reject = adcs_tmtc::CommandReject::NotAllowedNow;
            return false;
        }
        if (!self.ready_ || xSemaphoreTake(self.lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
            xSemaphoreGive(stabilization_lock);
            reject = adcs_tmtc::CommandReject::NotAllowedNow;
            return false;
        }
        if (self.pending_ || self.in_flight_) {
            xSemaphoreGive(self.lock_);
            xSemaphoreGive(stabilization_lock);
            reject = adcs_tmtc::CommandReject::NotAllowedNow;
            return false;
        }
        adcs::AppliedGroundStationCalibration applied;
        if (!adcs::apply_ground_station_calibration(transfer, self.applied_config_, applied)) {
            xSemaphoreGive(self.lock_);
            xSemaphoreGive(stabilization_lock);
            reject = adcs_tmtc::CommandReject::BadPayload;
            return false;
        }
        self.pending_ = applied.pipeline;
        self.pending_is_calibration_ = true;
        ++self.pending_generation_;
        if (self.pending_generation_ == 0) ++self.pending_generation_;
        xSemaphoreGive(self.lock_);
        xSemaphoreGive(stabilization_lock);
        reject = adcs_tmtc::CommandReject::None;
        return true;
    }

    static bool get_sources_cb(void* context, adcs_tmtc::EstimatorSourcesStatus& status) {
        auto& self = *static_cast<CalibrationRuntime*>(context);
        if (!self.sources_ready_ || xSemaphoreTake(self.lock_, pdMS_TO_TICKS(10)) != pdTRUE) return false;
        self.fill_sources_status(status);
        xSemaphoreGive(self.lock_);
        return true;
    }

    static bool set_sources_cb(void* context, const adcs_tmtc::EstimatorSourcesSelection& selection,
                               adcs_tmtc::EstimatorSourcesStatus& status,
                               adcs_tmtc::CommandReject& reject) {
        auto& self = *static_cast<CalibrationRuntime*>(context);
        // Current estimator always propagates gyro and has no camera-observation
        // input. Never accept a request that claims either source can be ablated.
        if (!self.sources_ready_ || !selection.gyro_enabled || selection.camera_enabled) {
            reject = adcs_tmtc::CommandReject::Unsupported;
            return false;
        }
        // Serialize this configuration change against Cube-local stabilization
        // START using the same lock as its command and periodic owner.
        if (!stabilization_lock || xSemaphoreTake(stabilization_lock, pdMS_TO_TICKS(5)) != pdTRUE) {
            reject = adcs_tmtc::CommandReject::NotAllowedNow;
            return false;
        }
        if (self.stabilization_ && self.stabilization_->active_while_locked()) {
            xSemaphoreGive(stabilization_lock);
            reject = adcs_tmtc::CommandReject::NotAllowedNow;
            return false;
        }
        if (!self.sources_ready_ || xSemaphoreTake(self.lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
            xSemaphoreGive(stabilization_lock);
            reject = adcs_tmtc::CommandReject::NotAllowedNow;
            return false;
        }
        if (self.pending_ || self.in_flight_) {
            self.fill_sources_status(status);
            xSemaphoreGive(self.lock_);
            xSemaphoreGive(stabilization_lock);
            reject = adcs_tmtc::CommandReject::NotAllowedNow;
            return false;
        }
        auto candidate = self.applied_config_;
        candidate.estimator.use_magnetometer = selection.magnetometer_enabled;
        const adcs::EstimationPipeline candidate_pipeline(candidate);
        if (!candidate_pipeline.configured()) {
            self.fill_sources_status(status);
            xSemaphoreGive(self.lock_);
            xSemaphoreGive(stabilization_lock);
            reject = adcs_tmtc::CommandReject::Unsupported;
            return false;
        }
        self.pending_ = candidate;
        self.pending_is_calibration_ = false;
        ++self.pending_generation_;
        if (self.pending_generation_ == 0) ++self.pending_generation_;
        self.last_source_detail_ = "Magnetometer ablation queued for estimator owner task";
        self.fill_sources_status(status);
        xSemaphoreGive(self.lock_);
        xSemaphoreGive(stabilization_lock);
        reject = adcs_tmtc::CommandReject::None;
        return true;
    }

    void fill_sources_status(adcs_tmtc::EstimatorSourcesStatus& status) const {
        status.gyro_enabled = true;
        status.gyro_configurable = false;
        status.magnetometer_enabled = applied_config_.estimator.use_magnetometer;
        auto with_mag = applied_config_;
        with_mag.estimator.use_magnetometer = true;
        auto without_mag = applied_config_;
        without_mag.estimator.use_magnetometer = false;
        status.magnetometer_configurable =
            adcs::EstimationPipeline(with_mag).configured() &&
            adcs::EstimationPipeline(without_mag).configured();
        status.camera_enabled = false;
        status.camera_configurable = false;
        status.applied = !pending_.has_value() && !in_flight_;
        status.detail = status.applied ? last_source_detail_ :
            "Estimator configuration pending owner-task application";
    }

    adcs::EstimationPipelineConfig applied_config_;
    SemaphoreHandle_t lock_ = nullptr;
    std::optional<adcs::EstimationPipelineConfig> pending_;
    StabilizationRuntime* stabilization_ = nullptr;
    std::uint32_t pending_generation_ = 0;
    bool pending_is_calibration_ = false;
    bool in_flight_ = false;
    bool ready_ = false;
    bool sources_ready_ = false;
    const char* last_source_detail_ = "Estimator source selection loaded from Cube profile";
    std::atomic<bool> calibration_applied_{false};
};

struct StabilizationRuntimeContext {
    const BoardProfile* profile = nullptr;
    PidPresetRuntime* pid_presets = nullptr;
    CalibrationRuntime* calibration = nullptr;
    MotorCheckRuntime* motor_check = nullptr;
    MoteusStabilizationOutput* moteus_output = nullptr;
};

std::uint64_t stabilization_now(void*) { return now_us(); }
bool stabilization_lock_take(void*) {
    return stabilization_lock && xSemaphoreTake(stabilization_lock, pdMS_TO_TICKS(5)) == pdTRUE;
}
void stabilization_lock_give(void*) {
    if (stabilization_lock) xSemaphoreGive(stabilization_lock);
}
bool stabilization_read_inputs(void* context, std::uint64_t& now,
                               adcs::Attitude3DEstimate& attitude,
                               adcs::MotorFeedback& motors,
                               bool& calibration_applied) {
    const auto& runtime = *static_cast<StabilizationRuntimeContext*>(context);
    if (runtime.motor_check && runtime.motor_check->actuator_busy()) return false;
    if (!snapshot_lock || xSemaphoreTake(snapshot_lock, pdMS_TO_TICKS(2)) != pdTRUE)
        return false;
    attitude = shared_snapshot.attitude;
    motors = shared_motor_feedback;
    xSemaphoreGive(snapshot_lock);
    calibration_applied = runtime.calibration && runtime.calibration->calibration_applied();
    now = now_us();
    return true;
}
bool stabilization_read_active_preset(void* context, adcs::PidConfiguration& out) {
    auto& runtime = *static_cast<StabilizationRuntimeContext*>(context);
    if (!runtime.pid_presets || !runtime.pid_presets->ready ||
        xSemaphoreTake(runtime.pid_presets->lock, pdMS_TO_TICKS(5)) != pdTRUE)
        return false;
    adcs::PidPresetActive active{};
    const auto status = runtime.pid_presets->catalog.load_active(active);
    xSemaphoreGive(runtime.pid_presets->lock);
    if (status != adcs::PidPresetStatus::Ok || !active.available) return false;
    out = active.configuration;
    return true;
}
bool stabilization_apply_rpm_targets(
        void* context, const std::array<double, adcs::kWheelCount>& targets) {
    const auto& runtime = *static_cast<StabilizationRuntimeContext*>(context);
    const auto& output = runtime.profile->stabilization_output;
    if(output.apply_rpm_targets&&output.stop_all)
        return output.apply_rpm_targets(output.context, targets);
    return runtime.motor_check && runtime.motor_check->apply_stabilization_rpm_targets(targets);
}
bool stabilization_stop_all(void* context) {
    const auto& runtime = *static_cast<StabilizationRuntimeContext*>(context);
    const auto& output = runtime.profile->stabilization_output;
    if(output.stop_all)return output.stop_all(output.context);
    return runtime.motor_check && runtime.motor_check->stop_stabilization_rpm_targets();
}
const char* stabilization_rpm_output_detail(void* context) {
    const auto& runtime = *static_cast<StabilizationRuntimeContext*>(context);
    return runtime.motor_check ? runtime.motor_check->stabilization_output_detail() :
                                 "MOTOR_CHECK_RUNTIME_UNAVAILABLE";
}

struct ObservationTaskContext {
    Observation* observation = nullptr;
    CalibrationRuntime* calibration = nullptr;
    LowBatteryBuzzer* low_battery_buzzer = nullptr;
    MotorCheckRuntime* motor_check = nullptr;
    SingleMotorPulseRuntime* motor_pulse = nullptr;
    StabilizationRuntime* stabilization = nullptr;
};

struct StabilizationTaskContext {
    StabilizationRuntime* stabilization = nullptr;
};

struct RuntimeServices {
    MotorCheckRuntime* motor_check = nullptr;
    SingleMotorPulseRuntime* motor_pulse = nullptr;
    StabilizationRuntime* stabilization = nullptr;
    adcs_tmtc::PidPresetHandler pid_presets{};
    adcs_tmtc::ApplyCalibrationHandler calibration{};
    adcs_tmtc::EstimatorSourcesHandler estimator_sources{};
    bool wifi_ready = false;
    adcs_tmtc::MoteusConfigHandler moteus_config{};
};

void observation_task(void* context){
    while(!tasks_ready.load())vTaskDelay(1);
    auto& task=*static_cast<ObservationTaskContext*>(context);
    auto& observation=*task.observation;
    bool critical_stop_retry_logged=false;
    for(;;){
        adcs::EstimationPipelineConfig pending;
        std::uint32_t pending_generation=0;
        bool calibration_transfer=false;
        if(task.calibration&&task.calibration->take_pending(
               pending,pending_generation,calibration_transfer)){
            const bool applied=observation.reconfigure(pending);
            task.calibration->finish_pending(pending_generation,pending,applied);
            if(applied && calibration_transfer)
                ESP_LOGI(tag,"validated Ground Station estimator calibration applied; accelerometer and magnetometer static corrections remain uncalibrated");
            else if(applied)
                ESP_LOGI(tag,"estimator source selection applied at owner-task boundary");
            else ESP_LOGE(tag,"validated estimator configuration could not be applied; previous estimator remains active");
        }
        const auto now=now_us();
        const bool observation_updated=observation.poll(now);
        const bool battery_safe=observation.battery_motion_safe();
        if(task.motor_check)task.motor_check->set_battery_safe(battery_safe);
        if(task.motor_pulse)task.motor_pulse->set_battery_safe(battery_safe);
        if(task.stabilization)task.stabilization->set_battery_safe(battery_safe);
        if(observation.take_low_battery_beep_request()&&task.low_battery_buzzer)
            task.low_battery_buzzer->request_sos();
        if(observation.take_critical_shutdown_request()){
            // Retry until every configured output path accepts STOP. Each
            // runtime latches motion first and prevents normal poll refreshes.
            bool outputs_stopped=true;
            if(task.stabilization)
                outputs_stopped=task.stabilization->critical_shutdown()&&outputs_stopped;
            if(task.motor_pulse)
                outputs_stopped=task.motor_pulse->critical_shutdown()&&outputs_stopped;
            if(task.motor_check)
                outputs_stopped=task.motor_check->critical_shutdown()&&outputs_stopped;
            if(outputs_stopped){
                observation.acknowledge_critical_shutdown();
                ESP_LOGE(tag,"CRITICAL battery inhibit active; configured outputs accepted STOP; Cube remains awake and continues telemetry");
            }else if(!critical_stop_retry_logged){
                ESP_LOGE(tag,"CRITICAL battery inhibit active; output STOP pending lock/transport availability; retrying while Cube remains awake");
                critical_stop_retry_logged=true;
            }
        }
        if(task.motor_check)task.motor_check->poll(now);
        if(task.low_battery_buzzer)
            observation.update_buzzer_diagnostics(task.low_battery_buzzer->diagnostics());
        if(observation_updated){
            observation.finish(now_us());
            if(xSemaphoreTake(snapshot_lock,0)==pdTRUE){
                shared_snapshot=observation.snapshot(now_us());
                shared_motor_feedback=observation.motor_feedback();
                shared_timing=observation.timing();
                xSemaphoreGive(snapshot_lock);
            }else ++snapshot_skips;
        }
        vTaskDelay(1); // no catch-up loop or network call in this task
    }
}

void stabilization_task(void* context){
    while(!tasks_ready.load())vTaskDelay(1);
    auto& task=*static_cast<StabilizationTaskContext*>(context);
    Periodic timing(10000); // Cube-owned 100 Hz feedback/output cadence.
    std::uint64_t report_after=0;
    for(;;){
        const auto now=now_us();
        if(timing.begin(now)){
            if(task.stabilization)task.stabilization->poll(now);
            timing.finish(now_us());
            if(now>=report_after){
                report_after=now+5000000;
                ESP_LOGI(tag,"stabilization control timing starts=%llu max=%llu us late=%llu us skipped=%llu overruns=%llu clock-fault=%u stack-free=%u",
                    static_cast<unsigned long long>(timing.stats().starts),
                    static_cast<unsigned long long>(timing.stats().max_duration_us),
                    static_cast<unsigned long long>(timing.stats().max_lateness_us),
                    static_cast<unsigned long long>(timing.stats().skipped),
                    static_cast<unsigned long long>(timing.stats().overruns),
                    timing.stats().clock_fault ? 1U : 0U,
                    static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)));
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void wifi_event(void*,esp_event_base_t base,std::int32_t id,void* event_data){
    if(base==WIFI_EVENT && id==WIFI_EVENT_AP_START){has_ip=true;++network_generation;}
    if(base==WIFI_EVENT && id==WIFI_EVENT_AP_STOP){has_ip=false;++network_generation;}
    if(base==WIFI_EVENT && id==WIFI_EVENT_STA_CONNECTED){
        wifi_disconnect_reason_valid=false;
    }
    if(base==IP_EVENT && id==IP_EVENT_STA_GOT_IP){has_ip=true;++network_generation;}
    if(base==IP_EVENT && id==IP_EVENT_STA_LOST_IP){has_ip=false;++network_generation;}
    if(base==WIFI_EVENT && id==WIFI_EVENT_STA_DISCONNECTED){
        has_ip=false;
        if(event_data){
            const auto* disconnected=static_cast<const wifi_event_sta_disconnected_t*>(event_data);
            wifi_disconnect_reason=disconnected->reason;
            wifi_disconnect_reason_valid=true;
        }
        ++network_generation;
    }
}
bool wifi_start(const BoardProfile& profile){
    const auto fail=[](std::uint8_t stage){wifi_start_error=stage;return false;};
    const bool ap_mode=profile.wifi_access_point;
    const auto ssid_len=std::strlen(CONFIG_ADCS_WIFI_SSID);
    const auto pass_len=std::strlen(CONFIG_ADCS_WIFI_PASSWORD);
    if(nvs_flash_init()!=ESP_OK)return fail(1);
    if(esp_netif_init()!=ESP_OK)return fail(2);
    if(esp_event_loop_create_default()!=ESP_OK)return fail(3);
    auto* netif=ap_mode?esp_netif_create_default_wifi_ap():esp_netif_create_default_wifi_sta();
    if(!netif)return fail(4);
    wifi_netif.store(netif);
    if(!ap_mode&&esp_netif_set_hostname(netif,CONFIG_ADCS_HOSTNAME)!=ESP_OK)return fail(5);
    wifi_init_config_t init=WIFI_INIT_CONFIG_DEFAULT();
    if(esp_wifi_init(&init)!=ESP_OK)return fail(6);
    wifi_config_t config{};
    if(ap_mode){
        const auto ap_ssid_len=profile.wifi_ap_ssid?std::strlen(profile.wifi_ap_ssid):0;
        const auto ap_password_len=profile.wifi_ap_password?std::strlen(profile.wifi_ap_password):0;
        if(ap_ssid_len!=0){
            if(ap_ssid_len>sizeof(config.ap.ssid)||ap_password_len<8||
               ap_password_len>=sizeof(config.ap.password)){
                ESP_LOGW(tag,"Wi-Fi AP unavailable: local access-point credentials are invalid");return fail(16);
            }
            std::memcpy(config.ap.ssid,profile.wifi_ap_ssid,ap_ssid_len);
            config.ap.ssid_len=static_cast<std::uint8_t>(ap_ssid_len);
            std::memcpy(config.ap.password,profile.wifi_ap_password,ap_password_len);
            config.ap.authmode=WIFI_AUTH_WPA2_PSK;
            config.ap.pmf_cfg.capable=true;
            config.ap.pmf_cfg.required=false;
            config.ap.channel=1;
            config.ap.max_connection=3;
        }else{
            // Read a previously saved access-point profile without printing
            // credentials. NVS is switched to RAM storage below, so this
            // commissioning session does not persist Wi-Fi changes.
            if(esp_wifi_get_config(WIFI_IF_AP,&config)!=ESP_OK||config.ap.ssid[0]=='\0'){
                ESP_LOGW(tag,"Wi-Fi AP unavailable: no local or saved access-point profile");return fail(17);
            }
            const auto saved_password_len=strnlen(reinterpret_cast<const char*>(config.ap.password),
                                                  sizeof(config.ap.password));
            if(config.ap.authmode!=WIFI_AUTH_OPEN&&
               (saved_password_len<8||saved_password_len>64)){
                ESP_LOGW(tag,"Wi-Fi AP unavailable: saved access-point credentials are invalid");return fail(18);
            }
        }
    }else if(ssid_len!=0){
        // Explicit local build settings take priority. Keep these out of the
        // repository; sdkconfig and board profiles are ignored local files.
        if(ssid_len>sizeof(config.sta.ssid)||pass_len<8||pass_len>sizeof(config.sta.password)-1){
            ESP_LOGW(tag,"Wi-Fi build credentials are invalid; station remains disabled");return fail(7);
        }
        std::memcpy(config.sta.ssid,CONFIG_ADCS_WIFI_SSID,ssid_len);
        std::memcpy(config.sta.password,CONFIG_ADCS_WIFI_PASSWORD,pass_len);
        config.sta.threshold.authmode=WIFI_AUTH_WPA2_PSK;
        config.sta.pmf_cfg.capable=true;
    }else{
        // A fielded cube may already have its network credentials saved in
        // ESP-IDF's Wi-Fi NVS namespace. Reuse them so an integrated image can
        // retain the deployed link without embedding a password in source or
        // requiring a new build-time secret. Read before switching storage to
        // RAM, and never log the SSID or password.
        if(esp_wifi_get_config(WIFI_IF_STA,&config)!=ESP_OK||config.sta.ssid[0]=='\0'){
            ESP_LOGW(tag,"Wi-Fi unavailable: no local build credentials or saved station profile");return fail(8);
        }
        const auto saved_ssid_len=strnlen(reinterpret_cast<const char*>(config.sta.ssid),sizeof(config.sta.ssid));
        const auto saved_pass_len=strnlen(reinterpret_cast<const char*>(config.sta.password),sizeof(config.sta.password));
        if(saved_ssid_len==0||saved_ssid_len>sizeof(config.sta.ssid)||saved_pass_len<8||
           saved_pass_len>sizeof(config.sta.password)-1){
            ESP_LOGW(tag,"Wi-Fi unavailable: saved station profile is incomplete");return fail(9);
        }
    }
    if(esp_wifi_set_storage(WIFI_STORAGE_RAM)!=ESP_OK)return fail(10);
    if(esp_event_handler_register(WIFI_EVENT,ESP_EVENT_ANY_ID,wifi_event,nullptr)!=ESP_OK)return fail(11);
    if(esp_event_handler_register(IP_EVENT,ESP_EVENT_ANY_ID,wifi_event,nullptr)!=ESP_OK)return fail(12);
    wifi_ap_mode.store(ap_mode);
    if(esp_wifi_set_mode(ap_mode?WIFI_MODE_AP:WIFI_MODE_STA)!=ESP_OK)return fail(13);
    if(esp_wifi_set_config(ap_mode?WIFI_IF_AP:WIFI_IF_STA,&config)!=ESP_OK)return fail(14);
    const bool started=esp_wifi_start()==ESP_OK;
    if(!started)return fail(15);
    wifi_start_error=0;
    wifi_started.store(started);
    return started;
}
void update_wifi_link(adcs::TelemetrySnapshot& snapshot){
    auto& link=snapshot.wifi_link;
    link={};
    link.status_valid=true;
    link.disconnect_reason=wifi_disconnect_reason.load();
    link.disconnect_reason_valid=wifi_disconnect_reason_valid.load();
    link.startup_error=wifi_start_error.load();
    link.startup_error_valid=!wifi_started.load()&&link.startup_error!=0;
    // Both telemetry tasks are created only after wifi_start() has returned.
    // A published LINK_STATUS therefore proves startup was attempted. Derive
    // the flag from this invariant rather than a separate atomic which can
    // be lost when a telemetry snapshot is copied between tasks.
    link.startup_attempted=true;
    if(!wifi_started.load())return;
    link.state=1; // station enabled but not yet associated
    if(!wifi_ap_mode.load()){
        wifi_ap_record_t ap{};
        if(esp_wifi_sta_get_ap_info(&ap)==ESP_OK){
            link.rssi_dbm=ap.rssi;link.rssi_valid=true;link.state=2;
        }
    }else{
        link.state=2; // local access point running
    }
    if(has_ip.load()){
        auto* netif=wifi_netif.load();
        esp_netif_ip_info_t ip{};
        if(netif&&esp_netif_get_ip_info(netif,&ip)==ESP_OK&&ip.ip.addr!=0&&
           esp_ip4addr_ntoa(&ip.ip,link.ipv4,sizeof(link.ipv4))!=nullptr){
            link.ipv4_valid=true;link.state=3;
        }
    }
}
void network_task(void* context){
    while(!tasks_ready.load())vTaskDelay(1);
    auto& services=*static_cast<RuntimeServices*>(context);
    auto& motor_check=*services.motor_check;
    static SocketServer server({2000000,2000000,100000},motor_check.handler(),
                               services.pid_presets,services.calibration,
                               services.stabilization ? services.stabilization->handler() :
                                                        adcs_tmtc::StabilizationHandler{},
                               services.estimator_sources,
                               services.motor_pulse ? services.motor_pulse->handler() :
                                                      adcs_tmtc::MotorPulseHandler{},
                               motor_check.wheel_rpm_handler(), services.moteus_config);
    Periodic timing(10000);
    const bool wifi_ready=services.wifi_ready;
    unsigned attempts=0;std::uint64_t connect_after=0,report_after=0,listen_after=0;
    std::uint64_t wifi_status_after=0;
    auto generation=network_generation.load();
    adcs::TelemetrySnapshot snapshot;TimingStats acquisition;
    for(;;){
        const auto now=now_us();
        if(timing.begin(now)){
            motor_check.poll(now);
            if (services.motor_pulse) services.motor_pulse->poll(now);
            const auto retained_wifi_link=snapshot.wifi_link;
            if(xSemaphoreTake(snapshot_lock,0)==pdTRUE){snapshot=shared_snapshot;acquisition=shared_timing;xSemaphoreGive(snapshot_lock);}
            // Observation snapshots do not own Wi-Fi diagnostics. Keep the
            // last link sample across these higher-rate snapshot refreshes;
            // otherwise the once-per-second update is overwritten before the
            // TMTC publisher's own one-second deadline.
            if(retained_wifi_link.status_valid)snapshot.wifi_link=retained_wifi_link;
            if(now>=wifi_status_after){update_wifi_link(snapshot);wifi_status_after=now+1000000;}
            const auto current=network_generation.load();
            if(current!=generation){
                server.close();generation=current;listen_after=now;
                if(!has_ip.load())connect_after=0;
            }
            if(!has_ip.load()){
                if(server.listening())server.close();
                // Keep retrying if the user's hotspot starts after Cube boot.
                // Exponential backoff limits radio/log churn while avoiding a
                // reboot requirement once the configured LAN becomes available.
                if(wifi_ready && !wifi_ap_mode.load() && now>=connect_after){
                    const unsigned shift=std::min(attempts,6U);
                    const std::uint64_t delay_s=attempts==0?1ULL:
                        std::min<std::uint64_t>(60ULL,1ULL<<shift);
                    ++attempts;
                    connect_after=now+delay_s*1000000ULL;
                    if(esp_wifi_connect()!=ESP_OK)ESP_LOGW(tag,"Wi-Fi connect request failed; retry in %llu s",
                        static_cast<unsigned long long>(delay_s));
                }
            }else{
                attempts=0;connect_after=0;
                if(!server.listening()&&now>=listen_after){
                    listen_after=now+1000000;
                    if(!server.open("0.0.0.0",CONFIG_ADCS_TCP_PORT))ESP_LOGW(tag,"TCP listen failed");
                    else ESP_LOGI(tag,"TMTC IPv4 listening on port %d; motor-check handler %s",CONFIG_ADCS_TCP_PORT,
                                  motor_check.output.configured()?"profile-enabled":"disabled");
                }
            }
            timing.finish(now_us());
            if(now>=report_after){
                report_after=now+5000000;
                // Diagnostics stay local, not an unapproved ICD extension.
                ESP_LOGI(tag,"timing actual-us: observation max=%llu late=%llu skipped=%llu; network max=%llu late=%llu; stack-free observe/network=%u/%u snapshot-skips=%u",
                    static_cast<unsigned long long>(acquisition.max_duration_us),
                    static_cast<unsigned long long>(acquisition.max_lateness_us),
                    static_cast<unsigned long long>(acquisition.skipped),
                    static_cast<unsigned long long>(timing.stats().max_duration_us),
                    static_cast<unsigned long long>(timing.stats().max_lateness_us),
                    static_cast<unsigned>(uxTaskGetStackHighWaterMark(observation_handle)),
                    static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)),snapshot_skips.load());
            }
        }
        // Socket work runs at 1 ms so a bounded JPEG's chunks leave before
        // the 500 ms capture cadence replaces the latest-frame slot. Control
        // polling and diagnostics above remain at 100 Hz.
        if(has_ip.load()&&server.listening()){
            const auto poll_now=now_us();
            snapshot.uptime_ms=poll_now/1000;
            snapshot.camera_available=camera_capture.available();
            const adcs_tmtc::CameraFrameView* camera=nullptr;
            if(snapshot.camera_available)camera=camera_capture.lock_latest();
            server.poll(snapshot,{poll_now,adcs::ClockDomain::Monotonic,0,100000},poll_now,camera);
            if(camera)camera_capture.unlock_latest();
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
void usb_tmtc_task(void* context) {
    auto& services=*static_cast<RuntimeServices*>(context);
    auto& motor_check=*services.motor_check;
    // Connection owns an 8 KiB output queue and Session owns another bounded
    // parser buffer. Keep these, plus the telemetry snapshot, out of the USB
    // task's stack: nested JSON serialization temporarily needs additional
    // stack and previously overflowed adcs_usb_tmtc during publication.
    static Connection connection({2000000, 2000000, 100000},motor_check.handler(),
                                 services.pid_presets,services.calibration,
                                 services.stabilization ? services.stabilization->handler() :
                                                          adcs_tmtc::StabilizationHandler{},
                                 services.estimator_sources,
                                 services.motor_pulse ? services.motor_pulse->handler() :
                                                        adcs_tmtc::MotorPulseHandler{},
                                 motor_check.wheel_rpm_handler(), services.moteus_config);
    static adcs::TelemetrySnapshot snapshot;
    char input[Connection::kReceiveBudget];
    std::uint64_t wifi_status_after=0;
    std::uint64_t stack_report_after=0;
    for (;;) {
        const auto now = now_us();
        const bool session_was_active=connection.active();
        if (!usb_serial_jtag_is_connected()) {
            if (connection.active()) connection.disconnect(DisconnectReason::Peer);
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        if (!connection.active()) connection.connect(now);
        const auto retained_wifi_link=snapshot.wifi_link;
        if (xSemaphoreTake(snapshot_lock, 0) == pdTRUE) {
            snapshot = shared_snapshot;
            xSemaphoreGive(snapshot_lock);
        }
        // Preserve the slower Wi-Fi diagnostic sample when the IMU task
        // refreshes the shared observation snapshot on every USB loop.
        if(retained_wifi_link.status_valid)snapshot.wifi_link=retained_wifi_link;
        snapshot.uptime_ms = now / 1000;
        if(now>=wifi_status_after){
            update_wifi_link(snapshot);
            wifi_status_after=now+1000000;
        }
        snapshot.camera_available=camera_capture.available();
        const adcs_tmtc::CameraFrameView* camera=nullptr;
        if(snapshot.camera_available)camera=camera_capture.lock_latest();
        connection.poll(snapshot, {now, adcs::ClockDomain::Monotonic, 0, 100000}, now,camera);
        if(camera)camera_capture.unlock_latest();
        if (connection.may_receive()) {
            const int count = usb_serial_jtag_read_bytes(input, sizeof(input), 0);
            if (count > 0) connection.receive(input, static_cast<std::size_t>(count), snapshot, now);
        }
        if (!connection.active()) {
            if(session_was_active){
                ESP_LOGW(tag,"USB TMTC session ended: reason=%u pending_bytes=%u",
                         static_cast<unsigned>(connection.reason()),
                         static_cast<unsigned>(connection.pending()));
            }
            connection.disconnect(connection.reason());
        } else if (connection.pending()) {
            const auto count = std::min(connection.pending(), adcs_tmtc::kMaxMessageBytes + 1);
            const int sent = usb_serial_jtag_write_bytes(connection.output(), count, 0);
            if (sent > 0) connection.consume(static_cast<std::size_t>(sent));
        }
        if(now>=stack_report_after){
            ESP_LOGI(tag,"USB TMTC stack high-water=%u bytes; active=%u pending=%u",
                     static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)),
                     connection.active()?1U:0U,static_cast<unsigned>(connection.pending()));
            stack_report_after=now+1000000;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
} // namespace
bool start_esp_runtime(){
    static bool started=false;if(started)return false;started=true;
    static const auto profile=make_board_profile();
    static Devices devices(profile);
    static std::optional<PidPresetRuntime> pid_presets_runtime;
    pid_presets_runtime.emplace();
    if (!pid_presets_runtime->initialize())
        ESP_LOGW(tag,"PID preset storage unavailable; device preset commands disabled without erasing NVS");
    static std::optional<CalibrationRuntime> calibration_runtime;
    calibration_runtime.emplace(profile.estimation);
    if(!calibration_runtime->initialize())
        ESP_LOGW(tag,"Ground Station calibration upload unavailable: base hardware estimator profile is not ready");
    Producers producers;producers.context=&devices;
    producers.monotonic_now_us=observation_clock;
    adcs::EstimationPipeline check(profile.estimation);
    const auto& config=profile.estimation;
    const bool hardware_config=config.imu.timing.source==adcs::DataSource::Hardware &&
        config.imu.timing.clock_domain==adcs::ClockDomain::Monotonic && config.imu.timing.epoch==0 &&
        config.estimator.clock_domain==adcs::ClockDomain::Monotonic && config.estimator.epoch==0;
    const adcs::ImuAcquisition imu_acquisition_check(config.imu);
    const adcs::MagAcquisition mag_acquisition_check(config.mag);
    const bool acquisition_config=imu_acquisition_check.configured() && mag_acquisition_check.configured();
    if(profile.read_sensors){
        if(!acquisition_config || !hardware_config || profile.i2c_hz==0){
            producers.sensor_diagnostics.imu.init=adcs::SensorInitCode::InvalidConfig;
            producers.sensor_diagnostics.magnetometer.init=adcs::SensorInitCode::InvalidConfig;
            ESP_LOGE(tag,"Sensing profile rejected: acquisition=%d hardware_clock=%d i2c_hz=%u",
                     acquisition_config,hardware_config,static_cast<unsigned>(profile.i2c_hz));
        }else{
            // Match the proven recorder's 10 ms I2C transaction timeout. The
            // previous 1 ms timeout rejected sensor initialization on this
            // board; initialize and publish each sensor independently so one
            // failed peripheral cannot suppress valid raw data from the other.
            const auto bus_result=devices.i2c.init(profile.sda,profile.scl,profile.i2c_hz,true,10);
            if(bus_result!=ESP_OK){
                producers.sensor_diagnostics.imu.init=adcs::SensorInitCode::BusError;
                producers.sensor_diagnostics.magnetometer.init=adcs::SensorInitCode::BusError;
                ESP_LOGE(tag,"I2C bus init failed: 0x%x",static_cast<unsigned>(bus_result));
            }else{
                std::uint8_t who_68=255,who_69=255;
                const auto probe_68=adcs::read_registers(devices.i2c,
                    adcs::mpu6050::kAddressAd0Low,adcs::mpu6050::kRegWhoAmI,&who_68,1);
                const auto probe_69=adcs::read_registers(devices.i2c,
                    adcs::mpu6050::kAddressAd0High,adcs::mpu6050::kRegWhoAmI,&who_69,1);
                producers.sensor_diagnostics.mpu_probe_68_status=static_cast<std::uint8_t>(probe_68);
                producers.sensor_diagnostics.mpu_probe_68_who_am_i=probe_68==adcs::I2cStatus::Ok?who_68:255;
                producers.sensor_diagnostics.mpu_probe_69_status=static_cast<std::uint8_t>(probe_69);
                producers.sensor_diagnostics.mpu_probe_69_who_am_i=probe_69==adcs::I2cStatus::Ok?who_69:255;
                const auto imu_result=devices.imu.initialize();
                producers.sensor_diagnostics.imu_init_stage=
                    static_cast<std::uint8_t>(devices.imu.init_stage());
                const auto mag_result=devices.mag.initialize();
                const auto init_code=[](adcs::DeviceInitResult result){
                    switch(result){
                        case adcs::DeviceInitResult::Ok:return adcs::SensorInitCode::Ready;
                        case adcs::DeviceInitResult::InvalidConfig:return adcs::SensorInitCode::InvalidConfig;
                        case adcs::DeviceInitResult::BusError:return adcs::SensorInitCode::BusError;
                        case adcs::DeviceInitResult::WrongIdentity:return adcs::SensorInitCode::WrongIdentity;
                        case adcs::DeviceInitResult::ConfigReadbackMismatch:return adcs::SensorInitCode::ConfigReadbackMismatch;
                    }
                    return adcs::SensorInitCode::InvalidConfig;
                };
                producers.sensor_diagnostics.imu.init=init_code(imu_result);
                producers.sensor_diagnostics.magnetometer.init=init_code(mag_result);
                ESP_LOGI(tag,"sensor init results: IMU=%u MAG=%u (0=ready)",
                         static_cast<unsigned>(imu_result),static_cast<unsigned>(mag_result));
                if(imu_result==adcs::DeviceInitResult::Ok)producers.imu=read_imu;
                else ESP_LOGW(tag,"IMU unavailable; raw magnetometer telemetry remains independent");
                if(mag_result==adcs::DeviceInitResult::Ok)producers.mag=read_mag;
                else ESP_LOGW(tag,"magnetometer unavailable; raw IMU telemetry remains independent");
                if((producers.imu||producers.mag)&&!check.configured())
                    ESP_LOGW(tag,"raw telemetry active; attitude estimator disabled until sensor calibration is supplied");
            }
        }
    }
    if(profile.read_battery){
        const auto result=devices.battery.init(profile.battery_gpio,profile.battery_samples);
        if(result==ESP_OK){
            producers.battery=read_battery;
            producers.battery_config=profile.battery;
            producers.sensor_diagnostics.battery.init=adcs::SensorInitCode::Ready;
            ESP_LOGI(tag,"battery ADC ready on GPIO%d (%d-sample average)",profile.battery_gpio,
                     profile.battery_samples);
        }else{
            producers.sensor_diagnostics.battery.init=adcs::SensorInitCode::BusError;
            ESP_LOGW(tag,"battery ADC unavailable on GPIO%d: 0x%x",profile.battery_gpio,
                     static_cast<unsigned>(result));
        }
    }
    calibration_runtime->set_sources_ready(
        profile.read_sensors && producers.imu && producers.mag && check.configured());
    std::array<MotorBus,3> motor_buses{};
    for(std::uint8_t i=0;i<profile.can_bus_count&&i<motor_buses.size();++i)
        motor_buses[i]={&devices.can_ports[i],can_send,can_receive};
    static MotorPoller motor(profile.motor,motor_buses);
    const auto& motor_profile=profile.motor_check_output;
    const bool can_count_valid=profile.can_bus_count>0&&profile.can_bus_count<=devices.can.size();
    bool motor_bus_map_valid=can_count_valid;
    for(const auto bus:motor_profile.buses)motor_bus_map_valid=motor_bus_map_valid&&bus<profile.can_bus_count;
    const bool output_reviewed=motor_profile.profile_verified&&motor_profile.mapping_verified&&
        motor_profile.output_limit_verified&&motor_profile.stop_behavior_verified&&motor_bus_map_valid;
    const auto& stabilization_profile=profile.stabilization_moteus_output;
    bool stabilization_bus_map_valid=can_count_valid;
    for(const auto bus:stabilization_profile.buses)
        stabilization_bus_map_valid=stabilization_bus_map_valid&&bus<profile.can_bus_count;
    const bool stabilization_feedback_map_matches=profile.read_motors&&
        profile.motor.feedback.nodes==stabilization_profile.nodes&&
        profile.motor.feedback.buses==stabilization_profile.buses&&
        profile.motor.feedback.host==stabilization_profile.host&&
        profile.motor.feedback.epoch==stabilization_profile.epoch;
    const bool stabilization_control_profile_matches=
        profile.stabilization.controller.source==adcs::DataSource::Hardware&&
        profile.stabilization.controller.clock_domain==adcs::ClockDomain::Monotonic&&
        profile.stabilization.controller.epoch==stabilization_profile.epoch&&
        std::isfinite(profile.stabilization.controller.maximum_wheel_rpm)&&
        profile.stabilization.controller.maximum_wheel_rpm>0.0&&
        profile.stabilization.controller.maximum_wheel_rpm<=motor_profile.maximum_wheel_rpm;
    const bool stabilization_output_reviewed=stabilization_profile.profile_verified&&
        stabilization_profile.mapping_verified&&stabilization_profile.torque_limit_verified&&
        stabilization_profile.stop_behavior_verified&&stabilization_bus_map_valid;
    const bool need_can=profile.read_motors||output_reviewed||stabilization_output_reviewed||
        profile.enable_wheel_rpm_control;
    bool can_ready=false;
    const bool need_spi=need_can||profile.probe_mcp_spi;
    bool spi_ready=false;
    if(need_spi)spi_ready=devices.spi.begin(profile.spi);
    auto& can_diagnostics=producers.sensor_diagnostics;
    can_diagnostics.can_init_attempted=need_can;
    can_diagnostics.can_bus_count=profile.can_bus_count;
    can_diagnostics.can_bus_count_valid=can_count_valid;
    can_diagnostics.can_spi_host_ready=spi_ready;
    if(profile.probe_mcp_spi){
        auto& diagnostics=producers.sensor_diagnostics;
        diagnostics.mcp_spi_mode=profile.spi.mode;
        if(!spi_ready){diagnostics.mcp_spi_status=2;}
        else{
            auto probe=devices.spi.interface();
            if(!probe.fnSPI_Init||probe.fnSPI_Init(probe.InterfaceDevice,probe.SPI_ChipSelect,
                                                   profile.spi.spi_hz)!=ERR_NONE){
                diagnostics.mcp_spi_status=2;
            }else{
                // Repeat the bounded SPI-only check five times so a single
                // lucky register read is not mistaken for stable wiring.
                // This profile does not initialize CAN or poll/command motors.
                for(unsigned attempt=1;attempt<=5;++attempt){
                const auto reset_result=MCP251XFD_ResetDevice(&probe);
                if(reset_result==ERR_NONE)vTaskDelay(pdMS_TO_TICKS(5));
                std::uint8_t devid=255;std::uint32_t oscillator=0,controller=0;
                const auto id_result=reset_result==ERR_NONE?
                    MCP251XFD_ReadSFR8(&probe,RegMCP251XFD_DEVID,&devid):reset_result;
                const auto osc_result=reset_result==ERR_NONE?
                    MCP251XFD_ReadSFR32(&probe,RegMCP251XFD_OSC,&oscillator):reset_result;
                const auto control_result=reset_result==ERR_NONE?
                    MCP251XFD_ReadSFR32(&probe,RegMCP251XFD_CiCON,&controller):reset_result;
                if(id_result==ERR_NONE&&osc_result==ERR_NONE&&control_result==ERR_NONE){
                    diagnostics.mcp_spi_status=1;diagnostics.mcp_devid=devid;
                    diagnostics.mcp_oscillator=oscillator;diagnostics.mcp_controller=controller;
                    constexpr std::uint16_t scratch_address=MCP251XFD_RAM_ADDR+MCP251XFD_RAM_SIZE-4;
                    constexpr std::uint32_t scratch_pattern=0xA55A3CC3;
                    const auto scratch_probe=motor_transport::probe_mcp_ram_word(
                        &probe,
                        +[](void* context,std::uint16_t address,std::uint32_t& value){
                            return MCP251XFD_ReadRAM32(static_cast<MCP251XFD*>(context),address,&value)==ERR_NONE;
                        },
                        +[](void* context,std::uint16_t address,std::uint32_t value){
                            return MCP251XFD_WriteRAM32(static_cast<MCP251XFD*>(context),address,value)==ERR_NONE;
                        },scratch_address,scratch_pattern);
                    diagnostics.mcp_ram_test_status=static_cast<std::uint8_t>(scratch_probe.status);
                    diagnostics.mcp_ram_test_readback=scratch_probe.test_readback;
                    diagnostics.mcp_ram_restore_readback=scratch_probe.restore_readback;
                    ESP_LOGI(tag,"MCP2518FD read-only SPI registers: DEVID=0x%02x OSC=0x%08lx CiCON=0x%08lx; no CAN frames sent",
                        static_cast<unsigned>(devid),static_cast<unsigned long>(oscillator),
                        static_cast<unsigned long>(controller));
                    ESP_LOGI(tag,"MCP2518FD SPI RAM scratch test+restore status=%u test=0x%08lx restore=0x%08lx",
                        static_cast<unsigned>(diagnostics.mcp_ram_test_status),
                        static_cast<unsigned long>(diagnostics.mcp_ram_test_readback),
                        static_cast<unsigned long>(diagnostics.mcp_ram_restore_readback));
                    ESP_LOGI(tag,"MCP_SPI_ITERATION attempt=%u cs_gpio=%d spi_hz=%lu mode=%u",
                        attempt,profile.spi.cs,static_cast<unsigned long>(profile.spi.spi_hz),
                        static_cast<unsigned>(profile.spi.mode));
                }else{diagnostics.mcp_spi_status=3;}
                }
            }
        }
    }
    if(need_can){
        can_ready=can_count_valid&&spi_ready;
        if(!can_count_valid){
            can_diagnostics.can_bus_init_stage.fill(adcs::CanBusInitStage::InvalidBusCount);
        }else if(!spi_ready){
            for(std::uint8_t i=0;i<profile.can_bus_count;++i)
                can_diagnostics.can_bus_init_stage[i]=adcs::CanBusInitStage::SpiHostInitFailed;
        }
        for(std::uint8_t i=0;can_ready&&i<profile.can_bus_count;++i){
            if(i>0&&devices.spi.register_device(profile.additional_can_cs[i-1],
                                                profile.spi.spi_hz)!=i){
                can_diagnostics.can_bus_init_stage[i]=
                    adcs::CanBusInitStage::ChipSelectRegistrationFailed;
                can_ready=false;
                break;
            }
            const auto* bus_config=select_can_bus_configuration(
                profile.can,profile.can_bus_overrides,profile.can_bus_override_enabled,i);
            if(!bus_config||!devices.can[i].begin(devices.spi.interface(i),*bus_config)){
                can_diagnostics.can_bus_init_stage[i]=adcs::CanBusInitStage::ControllerInitFailed;
                can_ready=false;
                break;
            }
            can_diagnostics.can_bus_init_stage[i]=adcs::CanBusInitStage::Ready;
            can_diagnostics.can_bus_ready_mask|=static_cast<std::uint8_t>(1U<<i);
        }
        if(can_ready)devices.can_bus_count=profile.can_bus_count;
        if(!can_ready)ESP_LOGE(tag,"CAN hardware initialization failed; motor output remains disabled");
    }
    if(profile.read_motors){
        if(profile.motor.feedback.epoch==0&&motor.state()!=MotorPollState::Unconfigured&&can_ready){
            devices.motor=&motor;producers.motor=read_motor;
        }else ESP_LOGE(tag,"CAN profile/initialization rejected; measurements unavailable");
    }
    can_diagnostics.motor_poller_ready=devices.motor!=nullptr;
    // Keep the 1 ms data-ready check after rejecting the measured 4 ms trial.
    // Sensor publication and motor polls retain their existing 100 ms cadence.
    static Observation observation(profile.estimation,producers,kSensorObservationPeriodUs);
    snapshot_lock=xSemaphoreCreateMutex();
    can_lock=xSemaphoreCreateMutex();
    motor_poller_lock=xSemaphoreCreateMutex();
    motor_output_lock=xSemaphoreCreateMutex();
    motor_check_lock=xSemaphoreCreateMutex();
    stabilization_lock=xSemaphoreCreateMutex();
    camera_lock=xSemaphoreCreateMutex();
    if(!snapshot_lock||!can_lock||!motor_poller_lock||!motor_output_lock||!motor_check_lock||!stabilization_lock||!camera_lock){
        if(snapshot_lock){vSemaphoreDelete(snapshot_lock);snapshot_lock=nullptr;}
        if(can_lock){vSemaphoreDelete(can_lock);can_lock=nullptr;}
        if(motor_poller_lock){vSemaphoreDelete(motor_poller_lock);motor_poller_lock=nullptr;}
        if(motor_output_lock){vSemaphoreDelete(motor_output_lock);motor_output_lock=nullptr;}
        if(motor_check_lock){vSemaphoreDelete(motor_check_lock);motor_check_lock=nullptr;}
        if(stabilization_lock){vSemaphoreDelete(stabilization_lock);stabilization_lock=nullptr;}
        if(camera_lock){vSemaphoreDelete(camera_lock);camera_lock=nullptr;}
        return false;
    }
    const bool camera_initialized=camera_capture.initialize(camera_lock,&tasks_ready);
    if((profile.read_battery||profile.test_buzzer_sos_on_boot)&&profile.buzzer_gpio>=0){
        const auto buzzer_result=low_battery_buzzer.initialize(profile.buzzer_gpio);
        if(buzzer_result!=ESP_OK) {
            ESP_LOGE(tag,"low-battery buzzer unavailable on GPIO%d: 0x%x",profile.buzzer_gpio,
                     static_cast<unsigned>(buzzer_result));
        } else if(profile.test_buzzer_sos_on_boot) {
            ESP_LOGW(tag,"test profile: requesting one local SOS buzzer pattern");
            low_battery_buzzer.request_sos();
        }
    }
    auto effective_motor_profile=motor_profile;
    if((!profile.enable_three_axis_motor_check&&!profile.enable_wheel_rpm_control)||
       !output_reviewed||!can_ready){
        effective_motor_profile.profile_verified=false;
        effective_motor_profile.mapping_verified=false;
        effective_motor_profile.output_limit_verified=false;
        effective_motor_profile.stop_behavior_verified=false;
        effective_motor_profile.safe_max_percent=0;
    }
    if((!profile.enable_wheel_rpm_control&&!profile.enable_three_axis_motor_check)||
       !profile.read_motors||!can_ready)
        effective_motor_profile.velocity_profile_verified=false;
    static std::optional<MotorCheckRuntime> motor_check_runtime;
    motor_check_runtime.emplace(effective_motor_profile,
                                MotorCheckCanOutput{&devices,can_send_motor_check,
                                    check_motor_feedback,motor_check_now_us,
                                    motor_feedback_timestamp_us,
                                    set_motor_feedback_freshness_us,
                                    check_motor_feedback_detail,
                                    motor_check_send_detail},
                                devices.motor_check_link_lost,motor_output_lock,motor_check_lock,
                                stabilization_lock,profile.enable_three_axis_motor_check,
                                profile.enable_wheel_rpm_control && profile.read_motors && can_ready);
    auto pulse_motor_profile=motor_profile;
    pulse_motor_profile.profile_verified=profile.single_motor_pulse.profile_verified;
    pulse_motor_profile.mapping_verified=profile.single_motor_pulse.mapping_verified;
    pulse_motor_profile.output_limit_verified=profile.single_motor_pulse.output_limit_verified;
    pulse_motor_profile.stop_behavior_verified=profile.single_motor_pulse.stop_behavior_verified;
    if(!profile.read_motors||!can_ready){
        pulse_motor_profile.profile_verified=false;
        pulse_motor_profile.mapping_verified=false;
        pulse_motor_profile.output_limit_verified=false;
        pulse_motor_profile.stop_behavior_verified=false;
    }
    static std::optional<MoteusMotorCheckOutput> pulse_motor_output;
    pulse_motor_output.emplace(pulse_motor_profile,
        MotorCheckCanOutput{&devices,can_send_motor_check,check_motor_feedback,
                            motor_check_now_us,motor_feedback_timestamp_us,
                            nullptr,nullptr,motor_check_send_detail});
    auto pulse_config=profile.single_motor_pulse;
    if(!profile.read_battery||!profile.read_motors||!can_ready){
        pulse_config.profile_verified=false;
        pulse_config.mapping_verified=false;
        pulse_config.battery_verified=false;
        pulse_config.output_limit_verified=false;
        pulse_config.stop_behavior_verified=false;
    }
    static std::optional<SingleMotorPulseRuntime> motor_pulse_runtime;
    motor_pulse_runtime.emplace(pulse_config,*pulse_motor_output,
        devices.motor_check_link_lost,motor_output_lock,motor_check_lock,stabilization_lock,
        motor_check_now_us,nullptr,single_motor_pulse_battery_ok,nullptr);
    motor_check_runtime->set_single_motor_pulse_runtime(&*motor_pulse_runtime);
    auto effective_stabilization_profile=stabilization_profile;
    if(!stabilization_output_reviewed||!can_ready){
        effective_stabilization_profile.profile_verified=false;
        effective_stabilization_profile.mapping_verified=false;
        effective_stabilization_profile.torque_limit_verified=false;
        effective_stabilization_profile.stop_behavior_verified=false;
    }
    static std::optional<MoteusStabilizationOutput> moteus_stabilization_output;
    moteus_stabilization_output.emplace(effective_stabilization_profile,
        MoteusStabilizationCanIo{&devices,can_send_stabilization,
            can_receive_stabilization,motor_check_now_us,motor_check_wait_1ms,
            stabilization_stop_transaction_begin,
            stabilization_stop_transaction_end});
    static StabilizationRuntimeContext stabilization_context{
        &profile, &*pid_presets_runtime, &*calibration_runtime, &*motor_check_runtime,
        &*moteus_stabilization_output};
    auto stabilization_config=profile.stabilization;
    const auto& stabilization_output=profile.stabilization_output;
    const bool custom_output_configured=stabilization_output.apply_rpm_targets&&
        stabilization_output.stop_all;
    const bool any_output_configured=custom_output_configured||moteus_stabilization_output->configured();
    stabilization_config.rpm_writer_verified =
        stabilization_config.rpm_writer_verified && any_output_configured;
    stabilization_config.stop_behavior_verified =
        stabilization_config.stop_behavior_verified && any_output_configured;
    stabilization_config.feedback_path_verified = stabilization_config.feedback_path_verified &&
        profile.read_motors && can_ready && devices.motor &&
        motor.state()!=MotorPollState::Unconfigured && stabilization_feedback_map_matches;
    if(!stabilization_lock){
        stabilization_config.rpm_writer_verified=false;
        stabilization_config.feedback_path_verified=false;
        stabilization_config.stop_behavior_verified=false;
    }
    stabilization_config.controller.output_profile_verified =
        stabilization_config.controller.output_profile_verified &&
        stabilization_config.rpm_writer_verified && stabilization_config.stop_behavior_verified &&
        stabilization_control_profile_matches;
    static std::optional<StabilizationRuntime> stabilization_runtime;
    const StabilizationRuntimeIo stabilization_io{
        &stabilization_context, stabilization_now, stabilization_lock_take,
        stabilization_lock_give, stabilization_read_inputs,
        stabilization_read_active_preset, stabilization_apply_rpm_targets,
        stabilization_stop_all, stabilization_rpm_output_detail};
    stabilization_runtime.emplace(stabilization_config,stabilization_io);
    pid_presets_runtime->stabilization = &*stabilization_runtime;
    calibration_runtime->set_stabilization_runtime(&*stabilization_runtime);
    motor_check_runtime->set_stabilization_runtime(&*stabilization_runtime);
    motor_pulse_runtime->set_motor_check_runtime(&*motor_check_runtime);
    motor_pulse_runtime->set_stabilization_runtime(&*stabilization_runtime);
    if(!stabilization_runtime->configured())
        ESP_LOGI(tag,"Cube-local RPM stabilization unavailable; RPM, feedback and stop profiles required");
    static ObservationTaskContext observation_context{&observation,&*calibration_runtime,
        &low_battery_buzzer,&*motor_check_runtime,&*motor_pulse_runtime,&*stabilization_runtime};
    static StabilizationTaskContext stabilization_task_context{&*stabilization_runtime};
    const bool wifi_ready=wifi_start(profile);
    static MoteusConfigRuntimeContext moteus_config_context{&profile, &devices};
    adcs_tmtc::MoteusConfigHandler moteus_config_handler{};
    if (profile.read_motors && can_ready && !profile.enable_wheel_rpm_control &&
        !profile.enable_three_axis_motor_check)
        moteus_config_handler = {&moteus_config_context, moteus_config_read};
    static RuntimeServices runtime_services{&*motor_check_runtime, &*motor_pulse_runtime,
        &*stabilization_runtime,
        pid_presets_runtime->handler(), calibration_runtime->handler(),
        calibration_runtime->source_handler(),wifi_ready,moteus_config_handler};
    shared_snapshot=observation.snapshot(now_us());
    if(xTaskCreate(observation_task,"adcs_observe",8192,&observation_context,5,&observation_handle)!=pdPASS){
        vSemaphoreDelete(snapshot_lock);snapshot_lock=nullptr;
        vSemaphoreDelete(can_lock);can_lock=nullptr;
        vSemaphoreDelete(motor_poller_lock);motor_poller_lock=nullptr;
        vSemaphoreDelete(motor_output_lock);motor_output_lock=nullptr;
        vSemaphoreDelete(motor_check_lock);motor_check_lock=nullptr;
        vSemaphoreDelete(stabilization_lock);stabilization_lock=nullptr;
        vSemaphoreDelete(camera_lock);camera_lock=nullptr;
        if(camera_initialized)camera_capture.deinitialize();
        return false;
    }
    TaskHandle_t stabilization_handle=nullptr;
    if(xTaskCreate(stabilization_task,"adcs_stabilize",8192,
                   &stabilization_task_context,4,&stabilization_handle)!=pdPASS){
        vTaskDelete(observation_handle);vSemaphoreDelete(snapshot_lock);snapshot_lock=nullptr;
        vSemaphoreDelete(can_lock);can_lock=nullptr;
        vSemaphoreDelete(motor_poller_lock);motor_poller_lock=nullptr;
        vSemaphoreDelete(motor_output_lock);motor_output_lock=nullptr;
        vSemaphoreDelete(motor_check_lock);motor_check_lock=nullptr;
        vSemaphoreDelete(stabilization_lock);stabilization_lock=nullptr;
        vSemaphoreDelete(camera_lock);camera_lock=nullptr;
        if(camera_initialized)camera_capture.deinitialize();
        return false;
    }
    if(xTaskCreate(network_task,"adcs_network",16384,&runtime_services,3,nullptr)!=pdPASS){
        vTaskDelete(stabilization_handle);vTaskDelete(observation_handle);
        vSemaphoreDelete(snapshot_lock);snapshot_lock=nullptr;
        vSemaphoreDelete(can_lock);can_lock=nullptr;
        vSemaphoreDelete(motor_poller_lock);motor_poller_lock=nullptr;
        vSemaphoreDelete(motor_output_lock);motor_output_lock=nullptr;
        vSemaphoreDelete(motor_check_lock);motor_check_lock=nullptr;
        vSemaphoreDelete(stabilization_lock);stabilization_lock=nullptr;
        vSemaphoreDelete(camera_lock);camera_lock=nullptr;
        if(camera_initialized)camera_capture.deinitialize();
        return false;
    }
    if(camera_initialized&&xTaskCreatePinnedToCore(CameraCapture::capture_task,"adcs_camera",8192,&camera_capture,2,nullptr,1)!=pdPASS){
        ESP_LOGW(tag,"camera disabled: capture task startup failed");
        camera_capture.deinitialize();
    }
    usb_serial_jtag_driver_config_t usb_config = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    usb_config.tx_buffer_size = 4096;
    usb_config.rx_buffer_size = 4096;
    const bool usb_driver_ready = usb_serial_jtag_driver_install(&usb_config) == ESP_OK;
    bool usb_task_ready = false;
    if (!usb_driver_ready) ESP_LOGE(tag,"USB Serial/JTAG driver install failed; USB TMTC unavailable");
    if(usb_driver_ready) {
        // Connection polling serializes nested telemetry and image records.
        // 8 KiB overflowed at runtime on the ESP32-S3 even though creation
        // succeeded; give the USB transport the same headroom as TCP.
        usb_task_ready = xTaskCreate(usb_tmtc_task,"adcs_usb_tmtc",16384,&runtime_services,3,nullptr)==pdPASS;
        if (!usb_task_ready) {
            ESP_LOGE(tag,"USB TMTC task startup failed; Wi-Fi TMTC remains available");
            usb_serial_jtag_driver_uninstall();
        }
    }
    tasks_ready=true;
    ESP_LOGI(tag,"C8 observational runtime started; USB Serial/JTAG TMTC %s; motor-check handler %s; no physical acceptance claimed",
             usb_task_ready?"available":"unavailable",
             motor_check_runtime->output.configured()?"profile-enabled":"disabled");
    return true;
}
} // namespace adcs_runtime
