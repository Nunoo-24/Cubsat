// USB sensor and camera telemetry for the XIAO ESP32-S3 Sense.
//
// Initializes the MPU-6050 and LIS3MDL on the shared I2C bus (D4 SDA, D5 SCL)
// and prints every new raw reading as an adcs-sensor-log v1 line on the USB
// serial console. It streams raw IMU/MAG CSV samples and a base64 JPEG camera
// frame every 500 ms. No actuator, CAN or network is touched.
//
// Timing: both chips are polled every 1 ms through their data-ready flags; the
// timestamp is esp_timer at the poll (Monotonic, this boot). It can lag the
// real sample instant by up to about 1 ms plus the transfer time.

#include <cstdint>
#include <cstdio>
#include <cstring>

#include "sdkconfig.h"
#include "adcs/lis3mdl.hpp"
#include "adcs/mpu6050.hpp"
#include "driver/ledc.h"
#include "esp_camera.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "MCP251XFD.h"
#include "motor_transport/esp_spi.hpp"
#include "sensing_drivers/battery/battery_adc.hpp"
#include "sensing_drivers/bus/esp_i2c_bus.hpp"
#include "sensing_drivers/diagnostics/raw_log_printer.hpp"

namespace {

constexpr char kBase64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
SemaphoreHandle_t g_console_mutex = nullptr;

#if CONFIG_ADCS_RECORDER_IMU_MPU6500
constexpr adcs::MpuModel kImuModel = adcs::MpuModel::Mpu6500;
constexpr const char* kImuModelName = "MPU-6500";
#else
constexpr adcs::MpuModel kImuModel = adcs::MpuModel::Mpu6050;
constexpr const char* kImuModelName = "MPU-6050";
#endif

#if CONFIG_ADCS_RECORDER_IMU_ADDRESS_69
constexpr std::uint8_t kImuAddress = adcs::mpu6050::kAddressAd0High;
constexpr const char* kImuAddressName = "0x69";
#else
constexpr std::uint8_t kImuAddress = adcs::mpu6050::kAddressAd0Low;
constexpr const char* kImuAddressName = "0x68";
#endif

adcs::Mpu6050Config imu_config() {
    adcs::Mpu6050Config config{};
    config.model = kImuModel;
    config.address = kImuAddress;
    return config;
}

const char* init_text(adcs::DeviceInitResult r) {
    switch (r) {
        case adcs::DeviceInitResult::Ok:
            return "ok";
        case adcs::DeviceInitResult::InvalidConfig:
            return "invalid configuration";
        case adcs::DeviceInitResult::BusError:
            return "no answer on the bus (wiring, address, pull-ups?)";
        case adcs::DeviceInitResult::WrongIdentity:
            return "WHO_AM_I mismatch (wrong chip or address)";
        case adcs::DeviceInitResult::ConfigReadbackMismatch:
            return "configuration did not stick";
    }
    return "?";
}

void write_base64(const std::uint8_t* bytes, std::size_t size) {
    char output[768];
    std::size_t used = 0;
    auto flush = [&]() {
        if (used) {
            std::fwrite(output, 1, used, stdout);
            used = 0;
        }
    };
    for (std::size_t i = 0; i < size; i += 3) {
        const std::uint32_t a = bytes[i];
        const bool have_b = i + 1 < size;
        const bool have_c = i + 2 < size;
        const std::uint32_t b = have_b ? bytes[i + 1] : 0;
        const std::uint32_t c = have_c ? bytes[i + 2] : 0;
        const char quartet[4] = {
            kBase64[(a >> 2) & 0x3f],
            kBase64[((a & 0x03) << 4) | ((b >> 4) & 0x0f)],
            have_b ? kBase64[((b & 0x0f) << 2) | ((c >> 6) & 0x03)] : '=',
            have_c ? kBase64[c & 0x3f] : '=',
        };
        if (used + sizeof(quartet) > sizeof(output)) {
            flush();
        }
        std::memcpy(output + used, quartet, sizeof(quartet));
        used += sizeof(quartet);
    }
    flush();
}

bool initialize_camera() {
    camera_config_t config{};
    config.pin_pwdn = -1;
    config.pin_reset = -1;
    config.pin_xclk = 10;
    config.pin_sccb_sda = 40;
    config.pin_sccb_scl = 39;
    config.pin_d7 = 48;
    config.pin_d6 = 11;
    config.pin_d5 = 12;
    config.pin_d4 = 14;
    config.pin_d3 = 16;
    config.pin_d2 = 18;
    config.pin_d1 = 17;
    config.pin_d0 = 15;
    config.pin_vsync = 38;
    config.pin_href = 47;
    config.pin_pclk = 13;
    config.xclk_freq_hz = 20'000'000;
    config.ledc_timer = LEDC_TIMER_0;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.pixel_format = PIXFORMAT_JPEG;
    config.frame_size = FRAMESIZE_QQVGA;
    config.jpeg_quality = 14;
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_LATEST;
    const esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        std::printf("# camera: initialization failed: 0x%x\n", static_cast<unsigned>(err));
        return false;
    }
    std::printf("# camera: initialized, QQVGA JPEG\n");
    return true;
}

void probe_mcp2518fd_spi() {
    // User-supplied XIAO cube wiring: SPI2 GPIO7/8/9, CS GPIO3. This is a
    // read-only identity/status probe; it never configures CAN or transmits.
    motor_transport::EspSpi spi;
    // Start at a conservative 100 kHz to rule out a marginal SPI signal path.
    const motor_transport::SpiPins pins{7, 8, 9, 3, 100'000};
    if (!spi.begin(pins)) {
        std::printf("# mcp2518fd-spi-probe: SPI2 initialization failed\n");
        return;
    }
    MCP251XFD device = spi.interface();
    if (!device.fnSPI_Init || device.fnSPI_Init(device.InterfaceDevice, 0, 100'000) != ERR_NONE) {
        std::printf("# mcp2518fd-spi-probe: SPI device initialization failed\n");
        return;
    }

    std::uint8_t devid = 0;
    std::uint32_t oscillator = 0;
    std::uint32_t can_control = 0;
    const auto id_result = MCP251XFD_ReadSFR8(&device, RegMCP251XFD_DEVID, &devid);
    const auto osc_result = MCP251XFD_ReadSFR32(&device, RegMCP251XFD_OSC, &oscillator);
    const auto control_result = MCP251XFD_ReadSFR32(&device, RegMCP251XFD_CiCON, &can_control);
    if (id_result != ERR_NONE || osc_result != ERR_NONE || control_result != ERR_NONE) {
        std::printf("# mcp2518fd-spi-probe: register read error DEVID=%d OSC=%d CiCON=%d; "
                    "read-only, no CAN frame sent\n",
                    static_cast<int>(id_result), static_cast<int>(osc_result),
                    static_cast<int>(control_result));
        return;
    }
    // Microchip documents that MCP2518FD's DEVID register reads zero; it is
    // not an SPI-presence test. The oscillator register reports clock state,
    // and CiCON reports controller state. All-zero state is ambiguous (no
    // response, controller reset, or clock not running), so report raw values
    // rather than claiming the wiring is broken.
    if ((oscillator == 0 && can_control == 0) ||
        (oscillator == 0xfffffffful && can_control == 0xfffffffful)) {
        std::printf("# mcp2518fd-spi-probe: ambiguous register state; CS=GPIO3, "
                    "SPI=GPIO7/8/9, DEVID=0x%02x OSC=0x%08lx CiCON=0x%08lx; "
                    "read-only, no CAN frame sent\n",
                    static_cast<unsigned>(devid), static_cast<unsigned long>(oscillator),
                    static_cast<unsigned long>(can_control));
        return;
    }
    std::printf("# mcp2518fd-spi-probe: CS=GPIO3 SPI=GPIO7/8/9 DEVID=0x%02x "
                "id=%u rev=%u",
                static_cast<unsigned>(devid),
                static_cast<unsigned>(MCP251XFD_SFR_DEVID8_ID_GET(devid)),
                static_cast<unsigned>(MCP251XFD_SFR_DEVID8_REV_GET(devid)));
    if (osc_result == ERR_NONE) {
        std::printf(" OSC=0x%08lx", static_cast<unsigned long>(oscillator));
    } else {
        std::printf(" OSC-read-error=%d", static_cast<int>(osc_result));
    }
    std::printf(" CiCON=0x%08lx; read-only, CAN transmit disabled\n",
                static_cast<unsigned long>(can_control));
}

void camera_usb_task(void*) {
    std::uint32_t frame_id = 0;
    for (;;) {
        camera_fb_t* frame = esp_camera_fb_get();
        if (frame) {
            const std::uint64_t capture_us = static_cast<std::uint64_t>(frame->timestamp.tv_sec) * 1'000'000ull +
                                             static_cast<std::uint64_t>(frame->timestamp.tv_usec);
            if (frame->format == PIXFORMAT_JPEG && frame->len <= 180'000 &&
                xSemaphoreTake(g_console_mutex, portMAX_DELAY) == pdTRUE) {
                std::printf("IMAGE,%llu,%u,%u,%u,%u,",
                            static_cast<unsigned long long>(capture_us), static_cast<unsigned>(++frame_id),
                            static_cast<unsigned>(frame->width), static_cast<unsigned>(frame->height),
                            static_cast<unsigned>(frame->len));
                write_base64(frame->buf, frame->len);
                std::fputc('\n', stdout);
                std::fflush(stdout);
                xSemaphoreGive(g_console_mutex);
            }
            esp_camera_fb_return(frame);
        } else {
            ESP_LOGW("usb_camera", "frame capture failed");
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

}  // namespace

extern "C" void app_main() {
    g_console_mutex = xSemaphoreCreateMutex();
    if (!g_console_mutex) {
        std::printf("# recorder: USB output mutex allocation failed\n");
        return;
    }
    static sensing_drivers::EspI2cBus bus;
    static sensing_drivers::BatteryAdc battery_adc;
    const esp_err_t battery_init = battery_adc.init(1, 16);
    std::printf("# battery: GPIO1 divider ADC %s\n",
                battery_init == ESP_OK ? "initialized" : "unavailable");
    if (bus.init(5, 6, 400000) != ESP_OK) {
        std::printf("# recorder: I2C bus init failed\n");
        return;
    }
    static adcs::Mpu6050 imu(bus, imu_config());
    static adcs::Lis3mdl mag(bus, adcs::Lis3mdlConfig{});
    const adcs::DeviceInitResult imu_ok = imu.initialize();
    const adcs::DeviceInitResult mag_ok = mag.initialize();
    std::printf("# recorder: %s @%s %s, LIS3MDL %s\n", kImuModelName, kImuAddressName,
                init_text(imu_ok), init_text(mag_ok));
    probe_mcp2518fd_spi();
    if (imu_ok != adcs::DeviceInitResult::Ok && mag_ok != adcs::DeviceInitResult::Ok) {
        return;
    }
    char log_comment[160] = {};
    std::snprintf(log_comment, sizeof(log_comment),
                  "recorder %s @%s +-250dps +-2g DLPF3 200Hz, "
                  "LIS3MDL +-4gauss UHP 80Hz; USB telemetry includes camera JPEG",
                  kImuModelName, kImuAddressName);
    sensing_drivers::print_sensor_log_header(0, log_comment);
    if (initialize_camera()) {
        const BaseType_t created = xTaskCreatePinnedToCore(camera_usb_task, "camera_usb", 8192,
                                                           nullptr, 2, nullptr, 1);
        if (created != pdPASS) {
            std::printf("# camera: USB streaming task creation failed\n");
        }
    }
    std::uint64_t next_battery_read_us = 0;
    for (;;) {
        const auto t = static_cast<std::uint64_t>(esp_timer_get_time());
        if (battery_init == ESP_OK && t >= next_battery_read_us) {
            next_battery_read_us = t + 1'000'000;
            const auto reading = battery_adc.read();
            if (xSemaphoreTake(g_console_mutex, 0) == pdTRUE) {
                if (reading.ok) {
                    adcs::BatteryConfig cfg{};
                    const double voltage = adcs::divider_pack_voltage(cfg, reading.pin_mV);
                    std::printf("BATT,%llu,OK,%.3f\n",
                                static_cast<unsigned long long>(reading.timestamp_us), voltage);
                } else {
                    std::printf("BATT,%llu,ERROR\n",
                                static_cast<unsigned long long>(reading.timestamp_us));
                }
                xSemaphoreGive(g_console_mutex);
            }
        }
        if (imu_ok == adcs::DeviceInitResult::Ok) {
            const adcs::RawImuReading r = imu.read(t);
            if (r.status != adcs::RawReadStatus::NotReady) {
                if (xSemaphoreTake(g_console_mutex, 0) == pdTRUE) {
                    sensing_drivers::print_imu_line(r);
                    xSemaphoreGive(g_console_mutex);
                }
            }
        }
        if (mag_ok == adcs::DeviceInitResult::Ok) {
            const adcs::RawMagReading m = mag.read(t);
            if (m.status != adcs::RawReadStatus::NotReady) {
                if (xSemaphoreTake(g_console_mutex, 0) == pdTRUE) {
                    sensing_drivers::print_mag_line(m);
                    xSemaphoreGive(g_console_mutex);
                }
            }
        }
        vTaskDelay(1);  // 1 ms with CONFIG_FREERTOS_HZ=1000
    }
}
