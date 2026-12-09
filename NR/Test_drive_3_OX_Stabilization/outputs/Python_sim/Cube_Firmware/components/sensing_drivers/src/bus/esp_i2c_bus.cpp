// ESP-IDF implementation of adcs::I2cBus. See esp_i2c_bus.hpp.
#include "sensing_drivers/bus/esp_i2c_bus.hpp"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace sensing_drivers {

EspI2cBus::~EspI2cBus() {
    for (std::size_t i = 0; i < count_; ++i) {
        (void)i2c_master_bus_rm_device(entries_[i].handle);
    }
    if (bus_ != nullptr) {
        (void)i2c_del_master_bus(bus_);
    }
}

esp_err_t EspI2cBus::init(int sda_gpio, int scl_gpio, std::uint32_t frequency_hz, bool enable_internal_pullups,
                          int timeout_ms) {
    if (bus_ != nullptr || frequency_hz == 0 || frequency_hz > 400000 || timeout_ms <= 0) {
        return ESP_ERR_INVALID_STATE;
    }
    i2c_master_bus_config_t cfg = {};
    cfg.i2c_port = -1;  // automatic
    cfg.sda_io_num = static_cast<gpio_num_t>(sda_gpio);
    cfg.scl_io_num = static_cast<gpio_num_t>(scl_gpio);
    cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    cfg.glitch_ignore_cnt = 7;
    cfg.flags.enable_internal_pullup = enable_internal_pullups ? 1 : 0;
    frequency_hz_ = frequency_hz;
    timeout_ms_ = timeout_ms;
    return i2c_new_master_bus(&cfg, &bus_);
}

i2c_master_dev_handle_t EspI2cBus::device(std::uint8_t address) noexcept {
    for (std::size_t i = 0; i < count_; ++i) {
        if (entries_[i].address == address) {
            return entries_[i].handle;
        }
    }
    if (bus_ == nullptr || count_ == kMaxDevices) {
        return nullptr;
    }
    i2c_device_config_t dev = {};
    dev.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev.device_address = address;
    dev.scl_speed_hz = frequency_hz_;
    i2c_master_dev_handle_t handle = nullptr;
    if (i2c_master_bus_add_device(bus_, &dev, &handle) != ESP_OK) {
        return nullptr;
    }
    entries_[count_].address = address;
    entries_[count_].handle = handle;
    ++count_;
    return handle;
}

adcs::I2cStatus EspI2cBus::map(esp_err_t err) noexcept {
    switch (err) {
        case ESP_OK:
            return adcs::I2cStatus::Ok;
        case ESP_ERR_INVALID_RESPONSE:  // i2c_master: NACK received
            return adcs::I2cStatus::Nack;
        case ESP_ERR_TIMEOUT:
            return adcs::I2cStatus::Timeout;
        default:
            return adcs::I2cStatus::Error;
    }
}

adcs::I2cStatus EspI2cBus::write(std::uint8_t address, const std::uint8_t* data, std::size_t length) noexcept {
    i2c_master_dev_handle_t h = device(address);
    if (h == nullptr) {
        return adcs::I2cStatus::Error;
    }
    return map(i2c_master_transmit(h, data, length, timeout_ms_));
}

adcs::I2cStatus EspI2cBus::write_read(std::uint8_t address, const std::uint8_t* tx, std::size_t tx_length,
                                      std::uint8_t* rx, std::size_t rx_length) noexcept {
    i2c_master_dev_handle_t h = device(address);
    if (h == nullptr) {
        return adcs::I2cStatus::Error;
    }
    return map(i2c_master_transmit_receive(h, tx, tx_length, rx, rx_length, timeout_ms_));
}

void EspI2cBus::delay_ms(std::uint32_t ms) noexcept {
    // Round UP to whole ticks so the wait is never shorter than requested.
    const TickType_t ticks = static_cast<TickType_t>((ms + portTICK_PERIOD_MS - 1u) / portTICK_PERIOD_MS);
    vTaskDelay(ticks > 0 ? ticks : 1);
}

}  // namespace sensing_drivers
