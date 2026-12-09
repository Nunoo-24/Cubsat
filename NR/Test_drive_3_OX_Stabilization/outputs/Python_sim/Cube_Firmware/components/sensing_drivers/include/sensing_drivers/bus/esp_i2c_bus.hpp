#pragma once

// ESP-IDF implementation of adcs::I2cBus (S4 hardware step, Sensing-owned).
// Uses the i2c_master driver. Default pins from the lecturer pinout: D4 = GPIO5
// SDA, D5 = GPIO6 SCL (MPU-6050 and LIS3MDL share the bus). NOT EXECUTED ON
// HARDWARE YET.
//
// The internal pull-ups are weak; the breakout boards normally carry their own
// pull-up resistors. Check the bus with a scope or a logic analyser if
// transfers fail at 400 kHz, and fall back to 100 kHz.

#include <cstddef>
#include <cstdint>

#include "adcs/i2c_bus.hpp"
#include "driver/i2c_master.h"
#include "esp_err.h"

namespace sensing_drivers {

class EspI2cBus final : public adcs::I2cBus {
public:
    static constexpr std::size_t kMaxDevices = 4;

    EspI2cBus() = default;
    ~EspI2cBus();

    esp_err_t init(int sda_gpio = 5, int scl_gpio = 6, std::uint32_t frequency_hz = 400000,
                   bool enable_internal_pullups = true, int timeout_ms = 10);

    adcs::I2cStatus write(std::uint8_t address, const std::uint8_t* data, std::size_t length) noexcept override;
    adcs::I2cStatus write_read(std::uint8_t address, const std::uint8_t* tx, std::size_t tx_length, std::uint8_t* rx,
                               std::size_t rx_length) noexcept override;
    void delay_ms(std::uint32_t ms) noexcept override;

private:
    struct Entry {
        std::uint8_t address = 0;
        i2c_master_dev_handle_t handle = nullptr;
    };

    i2c_master_dev_handle_t device(std::uint8_t address) noexcept;
    static adcs::I2cStatus map(esp_err_t err) noexcept;

    i2c_master_bus_handle_t bus_ = nullptr;
    Entry entries_[kMaxDevices];
    std::size_t count_ = 0;
    std::uint32_t frequency_hz_ = 400000;
    int timeout_ms_ = 10;
};

}  // namespace sensing_drivers
