#pragma once

// HOST-ONLY register-level fake I2C bus for the S4 driver tests. Each fake
// device has a 256-byte register file and a rule for multi-byte transfers:
//   AutoIncrement::Always      the register pointer always advances (MPU-6050)
//   AutoIncrement::WhenMsbSet  it advances only when bit 7 of the register
//                              address is set; bit 7 is not part of the address
//                              (LIS3MDL)
// Side effects modelled where the drivers depend on them: a register that is
// cleared when read (MPU-6050 INT_STATUS), bits that clear themselves after a
// write (reset bits) with a value the register takes afterwards, and failure
// injection (missing device, failing transaction n).

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <vector>

#include "adcs/i2c_bus.hpp"

namespace sensing_support {

enum class AutoIncrement : std::uint8_t { Always, WhenMsbSet };

struct FakeDevice {
    std::array<std::uint8_t, 256> regs{};
    AutoIncrement increment = AutoIncrement::Always;
    std::vector<std::uint8_t> clear_on_read;  // registers zeroed after a read
    // reg -> {mask of self-clearing bits, value the register holds after them}
    std::map<std::uint8_t, std::pair<std::uint8_t, std::uint8_t>> reset_bits;
    std::vector<std::uint8_t> read_only;      // writes ignored
};

class FakeI2cBus final : public adcs::I2cBus {
public:
    FakeDevice& add(std::uint8_t address, AutoIncrement inc) {
        FakeDevice& d = devices_[address];
        d.increment = inc;
        return d;
    }

    FakeDevice& device(std::uint8_t address) { return devices_[address]; }

    adcs::I2cStatus write(std::uint8_t address, const std::uint8_t* data, std::size_t length) noexcept override {
        ++transactions_;
        if (should_fail()) {
            return adcs::I2cStatus::Timeout;
        }
        auto it = devices_.find(address);
        if (it == devices_.end() || length == 0) {
            return adcs::I2cStatus::Nack;
        }
        FakeDevice& d = it->second;
        const bool inc = d.increment == AutoIncrement::Always || (data[0] & 0x80u) != 0;
        std::uint8_t reg = d.increment == AutoIncrement::WhenMsbSet ? static_cast<std::uint8_t>(data[0] & 0x7Fu) : data[0];
        for (std::size_t i = 1; i < length; ++i) {
            if (!contains(d.read_only, reg)) {
                std::uint8_t v = data[i];
                const auto rb = d.reset_bits.find(reg);
                if (rb != d.reset_bits.end() && (v & rb->second.first) != 0) {
                    v = rb->second.second;  // reset performed: register takes its post-reset value
                    ++resets_;
                }
                d.regs[reg] = v;
                writes_.push_back({address, reg, v});
            }
            if (inc) {
                reg = static_cast<std::uint8_t>(reg + 1u);
            }
        }
        return adcs::I2cStatus::Ok;
    }

    adcs::I2cStatus write_read(std::uint8_t address, const std::uint8_t* tx, std::size_t tx_length, std::uint8_t* rx,
                               std::size_t rx_length) noexcept override {
        ++transactions_;
        if (should_fail()) {
            return adcs::I2cStatus::Timeout;
        }
        auto it = devices_.find(address);
        if (it == devices_.end() || tx_length != 1) {
            return adcs::I2cStatus::Nack;
        }
        FakeDevice& d = it->second;
        const bool inc = d.increment == AutoIncrement::Always || (tx[0] & 0x80u) != 0;
        std::uint8_t reg = d.increment == AutoIncrement::WhenMsbSet ? static_cast<std::uint8_t>(tx[0] & 0x7Fu) : tx[0];
        for (std::size_t i = 0; i < rx_length; ++i) {
            rx[i] = d.regs[reg];
            if (contains(d.clear_on_read, reg)) {
                d.regs[reg] = 0;
            }
            if (inc) {
                reg = static_cast<std::uint8_t>(reg + 1u);
            }
        }
        return adcs::I2cStatus::Ok;
    }

    void delay_ms(std::uint32_t ms) noexcept override { delayed_ms_ += ms; }

    void fail_transaction(std::uint32_t n) { fail_at_ = n; }  // 1-based index of the next failure

    struct Write {
        std::uint8_t address;
        std::uint8_t reg;
        std::uint8_t value;
    };
    [[nodiscard]] const std::vector<Write>& writes() const { return writes_; }
    [[nodiscard]] std::uint32_t transactions() const { return transactions_; }
    [[nodiscard]] std::uint32_t delayed_ms() const { return delayed_ms_; }
    [[nodiscard]] std::uint32_t resets() const { return resets_; }

private:
    static bool contains(const std::vector<std::uint8_t>& v, std::uint8_t x) {
        for (const std::uint8_t e : v) {
            if (e == x) {
                return true;
            }
        }
        return false;
    }

    bool should_fail() { return fail_at_ != 0 && transactions_ == fail_at_; }

    std::map<std::uint8_t, FakeDevice> devices_;
    std::vector<Write> writes_;
    std::uint32_t transactions_ = 0;
    std::uint32_t fail_at_ = 0;
    std::uint32_t delayed_ms_ = 0;
    std::uint32_t resets_ = 0;
};

// Register images of the two chips after power-on, as the drivers expect them.
inline void install_mpu6050(FakeI2cBus& bus, std::uint8_t address = 0x68) {
    FakeDevice& d = bus.add(address, AutoIncrement::Always);
    d.regs[0x75] = 0x68;  // WHO_AM_I
    d.regs[0x6B] = 0x40;  // PWR_MGMT_1 after reset: SLEEP
    d.read_only = {0x75};
    d.clear_on_read = {0x3A};  // INT_STATUS
    d.reset_bits[0x6B] = {0x80, 0x40};  // DEVICE_RESET self-clears, back to SLEEP
}

inline void install_lis3mdl(FakeI2cBus& bus, std::uint8_t address = 0x1C) {
    FakeDevice& d = bus.add(address, AutoIncrement::WhenMsbSet);
    d.regs[0x0F] = 0x3D;  // WHO_AM_I
    d.regs[0x20] = 0x10;  // CTRL_REG1 default
    d.regs[0x22] = 0x03;  // CTRL_REG3 default: power-down
    d.read_only = {0x0F};
    d.reset_bits[0x21] = {0x04, 0x00};  // SOFT_RST self-clears
}

}  // namespace sensing_support
