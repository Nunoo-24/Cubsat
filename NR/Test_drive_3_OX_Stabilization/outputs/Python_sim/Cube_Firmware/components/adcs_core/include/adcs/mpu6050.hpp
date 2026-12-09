#pragma once

// MPU-6050 gyroscope/accelerometer driver (S4, Sensing-owned). Portable: talks
// to adcs::I2cBus, produces adcs::RawImuReading in the SENSOR's own axes and SI
// units for the S2 acquisition stage (which applies the mounting and S1
// metadata). NOT VERIFIED ON HARDWARE.
//
// Sources: InvenSense MPU-6000/MPU-6050 Product Specification Rev 3.4 and
// Register Map and Descriptions Rev 4.2.
//   I2C address 0x68 (AD0 low) / 0x69 (AD0 high); WHO_AM_I (0x75) = 0x68
//   PWR_MGMT_1 0x6B: DEVICE_RESET bit 7, SLEEP bit 6, CLKSEL bits 2:0 (1 = PLL X gyro)
//   SMPLRT_DIV 0x19; CONFIG 0x1A (DLPF_CFG bits 2:0); GYRO_CONFIG 0x1B (FS_SEL
//   bits 4:3); ACCEL_CONFIG 0x1C (AFS_SEL bits 4:3); INT_ENABLE 0x38 (DATA_RDY_EN
//   bit 0); INT_STATUS 0x3A (DATA_RDY_INT bit 0, cleared on read)
//   ACCEL_XOUT_H 0x3B .. GYRO_ZOUT_L 0x48: 14 bytes, big-endian, order
//   ax ay az temperature gx gy gz
//   gyro 131 / 65.5 / 32.8 / 16.4 LSB per deg/s; accel 16384 / 8192 / 4096 / 2048 LSB per g
//   temperature = raw / 340 + 36.53 deg C
//   sample rate = gyro output rate / (1 + SMPLRT_DIV), gyro output rate 1 kHz
//   with DLPF_CFG 1..6 (8 kHz with 0)
// Defaults: +-250 deg/s, +-2 g, DLPF_CFG 3 (about 44 Hz), divider 4 -> 200 Hz.
// MPU-6500 is an explicit alternative (RM-MPU-6500A-00 rev 2.1,
// PS-MPU-6500A-01 rev 1.1); no automatic model detection or substitution.

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "adcs/data_types.hpp"
#include "adcs/i2c_bus.hpp"
#include "adcs/sensor_acquisition.hpp"

namespace adcs {

namespace mpu6050 {
inline constexpr std::uint8_t kAddressAd0Low = 0x68;
inline constexpr std::uint8_t kAddressAd0High = 0x69;
inline constexpr std::uint8_t kWhoAmIValue = 0x68;
inline constexpr std::uint8_t kWhoAmI6500 = 0x70;
inline constexpr std::uint8_t kRegSmplrtDiv = 0x19;
inline constexpr std::uint8_t kRegConfig = 0x1A;
inline constexpr std::uint8_t kRegGyroConfig = 0x1B;
inline constexpr std::uint8_t kRegAccelConfig = 0x1C;
inline constexpr std::uint8_t kRegAccelConfig2 = 0x1D;
inline constexpr std::uint8_t kRegIntEnable = 0x38;
inline constexpr std::uint8_t kRegIntStatus = 0x3A;
inline constexpr std::uint8_t kRegAccelXoutH = 0x3B;
inline constexpr std::uint8_t kRegPwrMgmt1 = 0x6B;
inline constexpr std::uint8_t kRegPwrMgmt2 = 0x6C;
inline constexpr std::uint8_t kRegWhoAmI = 0x75;
inline constexpr std::uint8_t kDeviceReset = 0x80;
inline constexpr std::uint8_t kClockPllXGyro = 0x01;
inline constexpr std::uint8_t kDataReadyBit = 0x01;
inline constexpr double kStandardGravity = 9.80665;
inline constexpr double kDegreesToRadians = 3.14159265358979323846 / 180.0;
}  // namespace mpu6050

enum class Mpu6050GyroRange : std::uint8_t { Dps250 = 0, Dps500 = 1, Dps1000 = 2, Dps2000 = 3 };
enum class Mpu6050AccelRange : std::uint8_t { G2 = 0, G4 = 1, G8 = 2, G16 = 3 };
enum class MpuModel : std::uint8_t { Mpu6050, Mpu6500 };

struct Mpu6050Config {
    std::uint8_t address = mpu6050::kAddressAd0Low;
    Mpu6050GyroRange gyro_range = Mpu6050GyroRange::Dps250;
    Mpu6050AccelRange accel_range = Mpu6050AccelRange::G2;
    std::uint8_t dlpf_cfg = 3;             // 0..6
    std::uint8_t sample_rate_divider = 4;  // 200 Hz with DLPF enabled
    bool check_data_ready = true;          // read INT_STATUS first; no new data -> NotReady
    MpuModel model = MpuModel::Mpu6050;
};

[[nodiscard]] inline double mpu6050_gyro_lsb_per_dps(Mpu6050GyroRange r) noexcept {
    switch (r) {
        case Mpu6050GyroRange::Dps250:
            return 131.0;
        case Mpu6050GyroRange::Dps500:
            return 65.5;
        case Mpu6050GyroRange::Dps1000:
            return 32.8;
        case Mpu6050GyroRange::Dps2000:
            return 16.4;
    }
    return 0.0;
}

[[nodiscard]] inline double mpu6050_accel_lsb_per_g(Mpu6050AccelRange r) noexcept {
    switch (r) {
        case Mpu6050AccelRange::G2:
            return 16384.0;
        case Mpu6050AccelRange::G4:
            return 8192.0;
        case Mpu6050AccelRange::G8:
            return 4096.0;
        case Mpu6050AccelRange::G16:
            return 2048.0;
    }
    return 0.0;
}

[[nodiscard]] inline bool mpu6050_config_ok(const Mpu6050Config& c) noexcept {
    return (c.model == MpuModel::Mpu6050 || c.model == MpuModel::Mpu6500) &&
           (c.address == mpu6050::kAddressAd0Low || c.address == mpu6050::kAddressAd0High) && c.dlpf_cfg <= 6 &&
           mpu6050_gyro_lsb_per_dps(c.gyro_range) > 0.0 && mpu6050_accel_lsb_per_g(c.accel_range) > 0.0;
}

struct Mpu6050Measurement {
    Vector3 gyro_rad_s;           // sensor axes
    Vector3 specific_force_m_s2;  // sensor axes
    double temperature_c = 0.0;
};

enum class MpuInitStage : std::uint8_t {
    NotStarted = 0, ResetWrite = 1, IdentityRead = 2, IdentityMismatch = 3,
    ConfigWrite = 4, ConfigReadback = 5, ExtraConfigWrite = 6,
    ExtraConfigReadback = 7, Ready = 8
};

// Pure decoding of the 14-byte burst starting at ACCEL_XOUT_H.
[[nodiscard]] inline Mpu6050Measurement decode_mpu6050_burst(const std::uint8_t* b, const Mpu6050Config& c) noexcept {
    const double g_scale = mpu6050::kDegreesToRadians / mpu6050_gyro_lsb_per_dps(c.gyro_range);
    const double a_scale = mpu6050::kStandardGravity / mpu6050_accel_lsb_per_g(c.accel_range);
    Mpu6050Measurement m;
    m.specific_force_m_s2 = {a_scale * int16_big_endian(b[0], b[1]), a_scale * int16_big_endian(b[2], b[3]),
                             a_scale * int16_big_endian(b[4], b[5])};
    const double raw_temp = static_cast<double>(int16_big_endian(b[6], b[7]));
    m.temperature_c = c.model == MpuModel::Mpu6500 ? raw_temp / 333.87 + 21.0
                                                 : raw_temp / 340.0 + 36.53;
    m.gyro_rad_s = {g_scale * int16_big_endian(b[8], b[9]), g_scale * int16_big_endian(b[10], b[11]),
                    g_scale * int16_big_endian(b[12], b[13])};
    return m;
}

class Mpu6050 {
public:
    Mpu6050(I2cBus& bus, const Mpu6050Config& config) noexcept : bus_(bus), cfg_(config) {}

    // Reset, identity check, wake on the X-gyro PLL, configure and read back.
    DeviceInitResult initialize() noexcept {
        initialized_ = false;
        init_stage_ = MpuInitStage::NotStarted;
        if (!mpu6050_config_ok(cfg_)) {
            return DeviceInitResult::InvalidConfig;
        }
        const std::uint8_t a = cfg_.address;
        init_stage_ = MpuInitStage::ResetWrite;
        if (write_register(bus_, a, mpu6050::kRegPwrMgmt1, mpu6050::kDeviceReset) != I2cStatus::Ok) {
            return DeviceInitResult::BusError;
        }
        bus_.delay_ms(100);
        std::uint8_t who = 0;
        init_stage_ = MpuInitStage::IdentityRead;
        if (read_registers(bus_, a, mpu6050::kRegWhoAmI, &who, 1) != I2cStatus::Ok) {
            return DeviceInitResult::BusError;
        }
        const auto expected_identity = cfg_.model == MpuModel::Mpu6500 ?
                                       mpu6050::kWhoAmI6500 : mpu6050::kWhoAmIValue;
        if (who != expected_identity) {
            init_stage_ = MpuInitStage::IdentityMismatch;
            return DeviceInitResult::WrongIdentity;
        }
        const std::uint8_t writes[6][2] = {
            {mpu6050::kRegPwrMgmt1, mpu6050::kClockPllXGyro},
            {mpu6050::kRegSmplrtDiv, cfg_.sample_rate_divider},
            {mpu6050::kRegConfig, cfg_.dlpf_cfg},
            {mpu6050::kRegGyroConfig, static_cast<std::uint8_t>(static_cast<unsigned>(cfg_.gyro_range) << 3u)},
            {mpu6050::kRegAccelConfig, static_cast<std::uint8_t>(static_cast<unsigned>(cfg_.accel_range) << 3u)},
            {mpu6050::kRegIntEnable, mpu6050::kDataReadyBit},
        };
        for (const auto& w : writes) {
            init_stage_ = MpuInitStage::ConfigWrite;
            if (write_register(bus_, a, w[0], w[1]) != I2cStatus::Ok) {
                return DeviceInitResult::BusError;
            }
            if (w[0] == mpu6050::kRegPwrMgmt1) {
                bus_.delay_ms(50);  // gyro start-up (datasheet: ZRO settles within 30 ms)
            }
        }
        for (const auto& w : writes) {
            std::uint8_t v = 0;
            init_stage_ = MpuInitStage::ConfigReadback;
            if (read_registers(bus_, a, w[0], &v, 1) != I2cStatus::Ok) {
                return DeviceInitResult::BusError;
            }
            if (v != w[1]) {
                return DeviceInitResult::ConfigReadbackMismatch;
            }
        }
        if (cfg_.model == MpuModel::Mpu6500) {
            // This device has a separate accelerometer filter and axis power
            // configuration. Check both writes before reporting initialized.
            const std::uint8_t extra[][2] = {
                {mpu6050::kRegAccelConfig2, cfg_.dlpf_cfg},
                {mpu6050::kRegPwrMgmt2, 0x00},
            };
            for (const auto& w : extra) {
                init_stage_ = MpuInitStage::ExtraConfigWrite;
                if (write_register(bus_, a, w[0], w[1]) != I2cStatus::Ok) {
                    return DeviceInitResult::BusError;
                }
                std::uint8_t value = 0;
                init_stage_ = MpuInitStage::ExtraConfigReadback;
                if (read_registers(bus_, a, w[0], &value, 1) != I2cStatus::Ok) {
                    return DeviceInitResult::BusError;
                }
                if (value != w[1]) {
                    return DeviceInitResult::ConfigReadbackMismatch;
                }
            }
        }
        initialized_ = true;
        init_stage_ = MpuInitStage::Ready;
        return DeviceInitResult::Ok;
    }

    // One reading stamped with the caller's acquisition time (sensor axes, SI).
    // NotReady when data-ready is clear; BusError on any transfer failure or
    // before a successful initialize(). Never a valid-looking zero.
    RawImuReading read(std::uint64_t timestamp_us, double* temperature_c = nullptr) noexcept {
        RawImuReading r;
        r.timestamp_us = timestamp_us;
        r.status = RawReadStatus::BusError;
        if (!initialized_) {
            return r;
        }
        if (cfg_.check_data_ready) {
            std::uint8_t status = 0;
            if (read_registers(bus_, cfg_.address, mpu6050::kRegIntStatus, &status, 1) != I2cStatus::Ok) {
                return r;
            }
            if ((status & mpu6050::kDataReadyBit) == 0) {
                r.status = RawReadStatus::NotReady;
                return r;
            }
        }
        std::uint8_t burst[14] = {};
        if (read_registers(bus_, cfg_.address, mpu6050::kRegAccelXoutH, burst, sizeof(burst)) != I2cStatus::Ok) {
            return r;
        }
        const Mpu6050Measurement m = decode_mpu6050_burst(burst, cfg_);
        r.gyro_rad_s = m.gyro_rad_s;
        r.specific_force_m_s2 = m.specific_force_m_s2;
        r.status = RawReadStatus::Ok;
        if (temperature_c != nullptr) {
            *temperature_c = m.temperature_c;
        }
        return r;
    }

    [[nodiscard]] bool initialized() const noexcept { return initialized_; }
    [[nodiscard]] const Mpu6050Config& config() const noexcept { return cfg_; }
    [[nodiscard]] MpuInitStage init_stage() const noexcept { return init_stage_; }

    // Saturation levels for ImuAcquisitionConfig (sensor axes): the largest
    // positive code 32767. A reading at or beyond it is reported Saturated.
    [[nodiscard]] Vector3 gyro_saturation_rad_s() const noexcept {
        const double v = 32767.0 * mpu6050::kDegreesToRadians / mpu6050_gyro_lsb_per_dps(cfg_.gyro_range);
        return {v, v, v};
    }
    [[nodiscard]] Vector3 accel_saturation_m_s2() const noexcept {
        const double v = 32767.0 * mpu6050::kStandardGravity / mpu6050_accel_lsb_per_g(cfg_.accel_range);
        return {v, v, v};
    }

private:
    I2cBus& bus_;
    Mpu6050Config cfg_;
    bool initialized_ = false;
    MpuInitStage init_stage_ = MpuInitStage::NotStarted;
};

}  // namespace adcs
