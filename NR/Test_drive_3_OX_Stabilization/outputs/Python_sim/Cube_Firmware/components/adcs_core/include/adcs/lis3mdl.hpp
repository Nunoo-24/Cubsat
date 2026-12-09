#pragma once

// LIS3MDL magnetometer driver (S4, Sensing-owned). Portable: talks to
// adcs::I2cBus, produces adcs::RawMagReading in the SENSOR's own axes (tesla)
// for the S2 acquisition stage. NOT VERIFIED ON HARDWARE.
//
// Source: ST LIS3MDL datasheet (DocID024204).
//   I2C address 0x1C (SDO/SA1 to GND) / 0x1E (SDO/SA1 to VDD); WHO_AM_I (0x0F) = 0x3D
//   CTRL_REG1 0x20: TEMP_EN b7, OM[1:0] b6:5 (X/Y mode), DO[2:0] b4:2 (rate), FAST_ODR b1, ST b0
//   CTRL_REG2 0x21: FS[1:0] b6:5 (+-4/8/12/16 gauss), REBOOT b3, SOFT_RST b2
//   CTRL_REG3 0x22: MD[1:0] b1:0 (00 continuous)
//   CTRL_REG4 0x23: OMZ[1:0] b3:2 (Z mode), BLE b1 (0: LSB at the lower address)
//   CTRL_REG5 0x24: FAST_READ b7, BDU b6 (block data update)
//   STATUS_REG 0x27: ZYXOR b7 (overrun), ZYXDA b3 (new X/Y/Z data)
//   OUT_X_L 0x28 .. OUT_Z_H 0x2D, two's complement, little-endian (BLE = 0)
//   Multi-byte transfers: the MSB of the register address enables auto-increment.
//   Sensitivity 6842 / 3421 / 2281 / 1711 LSB per gauss; 1 gauss = 1e-4 T.
//   Data rates (DO): 0.625, 1.25, 2.5, 5, 10, 20, 40, 80 Hz; FAST_ODR in
//   ultra-high-performance mode gives 155 Hz.
// Defaults: +-4 gauss, ultra-high-performance X/Y and Z, 80 Hz, continuous, BDU.
// The temperature sensor is left disabled (its offset is not used here).

#include <cstddef>
#include <cstdint>

#include "adcs/data_types.hpp"
#include "adcs/i2c_bus.hpp"
#include "adcs/sensor_acquisition.hpp"

namespace adcs {

namespace lis3mdl {
inline constexpr std::uint8_t kAddressSa1Low = 0x1C;
inline constexpr std::uint8_t kAddressSa1High = 0x1E;
inline constexpr std::uint8_t kWhoAmIValue = 0x3D;
inline constexpr std::uint8_t kRegWhoAmI = 0x0F;
inline constexpr std::uint8_t kRegCtrl1 = 0x20;
inline constexpr std::uint8_t kRegCtrl2 = 0x21;
inline constexpr std::uint8_t kRegCtrl3 = 0x22;
inline constexpr std::uint8_t kRegCtrl4 = 0x23;
inline constexpr std::uint8_t kRegCtrl5 = 0x24;
inline constexpr std::uint8_t kRegStatus = 0x27;
inline constexpr std::uint8_t kRegOutXL = 0x28;
inline constexpr std::uint8_t kAutoIncrement = 0x80;
inline constexpr std::uint8_t kSoftReset = 0x04;
inline constexpr std::uint8_t kBlockDataUpdate = 0x40;
inline constexpr std::uint8_t kStatusZyxda = 0x08;
inline constexpr std::uint8_t kStatusZyxor = 0x80;
inline constexpr double kGaussToTesla = 1e-4;
}  // namespace lis3mdl

enum class Lis3mdlRange : std::uint8_t { Gauss4 = 0, Gauss8 = 1, Gauss12 = 2, Gauss16 = 3 };
enum class Lis3mdlMode : std::uint8_t { LowPower = 0, MediumPerformance = 1, HighPerformance = 2, UltraHighPerformance = 3 };
// DO[2:0] codes.
enum class Lis3mdlRate : std::uint8_t {
    Hz0_625 = 0,
    Hz1_25 = 1,
    Hz2_5 = 2,
    Hz5 = 3,
    Hz10 = 4,
    Hz20 = 5,
    Hz40 = 6,
    Hz80 = 7
};

struct Lis3mdlConfig {
    std::uint8_t address = lis3mdl::kAddressSa1Low;
    Lis3mdlRange range = Lis3mdlRange::Gauss4;
    Lis3mdlMode mode = Lis3mdlMode::UltraHighPerformance;  // X/Y and Z
    Lis3mdlRate rate = Lis3mdlRate::Hz80;
    bool fast_odr = false;
    bool check_data_ready = true;
};

[[nodiscard]] inline double lis3mdl_lsb_per_gauss(Lis3mdlRange r) noexcept {
    switch (r) {
        case Lis3mdlRange::Gauss4:
            return 6842.0;
        case Lis3mdlRange::Gauss8:
            return 3421.0;
        case Lis3mdlRange::Gauss12:
            return 2281.0;
        case Lis3mdlRange::Gauss16:
            return 1711.0;
    }
    return 0.0;
}

[[nodiscard]] inline double lis3mdl_full_scale_gauss(Lis3mdlRange r) noexcept {
    switch (r) {
        case Lis3mdlRange::Gauss4:
            return 4.0;
        case Lis3mdlRange::Gauss8:
            return 8.0;
        case Lis3mdlRange::Gauss12:
            return 12.0;
        case Lis3mdlRange::Gauss16:
            return 16.0;
    }
    return 0.0;
}

[[nodiscard]] inline bool lis3mdl_config_ok(const Lis3mdlConfig& c) noexcept {
    return (c.address == lis3mdl::kAddressSa1Low || c.address == lis3mdl::kAddressSa1High) &&
           lis3mdl_lsb_per_gauss(c.range) > 0.0 && static_cast<unsigned>(c.mode) <= 3u &&
           static_cast<unsigned>(c.rate) <= 7u;
}

// Register values for a configuration (also used to verify the read-back).
struct Lis3mdlRegisters {
    std::uint8_t ctrl1 = 0;
    std::uint8_t ctrl2 = 0;
    std::uint8_t ctrl3 = 0;
    std::uint8_t ctrl4 = 0;
    std::uint8_t ctrl5 = 0;
};

[[nodiscard]] inline Lis3mdlRegisters lis3mdl_registers(const Lis3mdlConfig& c) noexcept {
    Lis3mdlRegisters r;
    r.ctrl1 = static_cast<std::uint8_t>((static_cast<unsigned>(c.mode) << 5u) | (static_cast<unsigned>(c.rate) << 2u) |
                                        (c.fast_odr ? 0x02u : 0x00u));
    r.ctrl2 = static_cast<std::uint8_t>(static_cast<unsigned>(c.range) << 5u);
    r.ctrl3 = 0x00;  // continuous conversion
    r.ctrl4 = static_cast<std::uint8_t>(static_cast<unsigned>(c.mode) << 2u);  // OMZ, BLE = 0
    r.ctrl5 = lis3mdl::kBlockDataUpdate;
    return r;
}

// Pure decoding of the 6-byte burst from OUT_X_L (little-endian), tesla.
[[nodiscard]] inline Vector3 decode_lis3mdl_burst(const std::uint8_t* b, const Lis3mdlConfig& c) noexcept {
    const double s = lis3mdl::kGaussToTesla / lis3mdl_lsb_per_gauss(c.range);
    return {s * int16_little_endian(b[0], b[1]), s * int16_little_endian(b[2], b[3]),
            s * int16_little_endian(b[4], b[5])};
}

class Lis3mdl {
public:
    Lis3mdl(I2cBus& bus, const Lis3mdlConfig& config) noexcept : bus_(bus), cfg_(config) {}

    DeviceInitResult initialize() noexcept {
        initialized_ = false;
        overruns_ = 0;
        if (!lis3mdl_config_ok(cfg_)) {
            return DeviceInitResult::InvalidConfig;
        }
        const std::uint8_t a = cfg_.address;
        std::uint8_t who = 0;
        if (read_registers(bus_, a, lis3mdl::kRegWhoAmI, &who, 1) != I2cStatus::Ok) {
            return DeviceInitResult::BusError;
        }
        if (who != lis3mdl::kWhoAmIValue) {
            return DeviceInitResult::WrongIdentity;
        }
        if (write_register(bus_, a, lis3mdl::kRegCtrl2, lis3mdl::kSoftReset) != I2cStatus::Ok) {
            return DeviceInitResult::BusError;
        }
        bus_.delay_ms(10);
        const Lis3mdlRegisters regs = lis3mdl_registers(cfg_);
        const std::uint8_t writes[5][2] = {{lis3mdl::kRegCtrl1, regs.ctrl1},
                                           {lis3mdl::kRegCtrl2, regs.ctrl2},
                                           {lis3mdl::kRegCtrl4, regs.ctrl4},
                                           {lis3mdl::kRegCtrl5, regs.ctrl5},
                                           {lis3mdl::kRegCtrl3, regs.ctrl3}};  // start conversions last
        for (const auto& w : writes) {
            if (write_register(bus_, a, w[0], w[1]) != I2cStatus::Ok) {
                return DeviceInitResult::BusError;
            }
        }
        for (const auto& w : writes) {
            std::uint8_t v = 0;
            if (read_registers(bus_, a, w[0], &v, 1) != I2cStatus::Ok) {
                return DeviceInitResult::BusError;
            }
            if (v != w[1]) {
                return DeviceInitResult::ConfigReadbackMismatch;
            }
        }
        initialized_ = true;
        return DeviceInitResult::Ok;
    }

    RawMagReading read(std::uint64_t timestamp_us) noexcept {
        RawMagReading r;
        r.timestamp_us = timestamp_us;
        r.status = RawReadStatus::BusError;
        if (!initialized_) {
            return r;
        }
        if (cfg_.check_data_ready) {
            std::uint8_t status = 0;
            if (read_registers(bus_, cfg_.address, lis3mdl::kRegStatus, &status, 1) != I2cStatus::Ok) {
                return r;
            }
            if ((status & lis3mdl::kStatusZyxda) == 0) {
                r.status = RawReadStatus::NotReady;
                return r;
            }
            if ((status & lis3mdl::kStatusZyxor) != 0) {
                ++overruns_;  // a sample was overwritten before it was read
            }
        }
        std::uint8_t burst[6] = {};
        if (read_registers(bus_, cfg_.address, static_cast<std::uint8_t>(lis3mdl::kRegOutXL | lis3mdl::kAutoIncrement),
                           burst, sizeof(burst)) != I2cStatus::Ok) {
            return r;
        }
        r.field_T = decode_lis3mdl_burst(burst, cfg_);
        r.status = RawReadStatus::Ok;
        return r;
    }

    [[nodiscard]] bool initialized() const noexcept { return initialized_; }
    [[nodiscard]] std::uint32_t overruns() const noexcept { return overruns_; }
    [[nodiscard]] const Lis3mdlConfig& config() const noexcept { return cfg_; }

    // Saturation level for MagAcquisitionConfig: the nominal full scale.
    [[nodiscard]] Vector3 field_saturation_T() const noexcept {
        const double v = lis3mdl_full_scale_gauss(cfg_.range) * lis3mdl::kGaussToTesla;
        return {v, v, v};
    }

private:
    I2cBus& bus_;
    Lis3mdlConfig cfg_;
    bool initialized_ = false;
    std::uint32_t overruns_ = 0;
};

}  // namespace adcs
