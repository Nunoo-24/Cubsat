#pragma once

// Portable I2C access for the Sensing device drivers (S4, Sensing-owned).
//
// The drivers (mpu6050.hpp, lis3mdl.hpp) talk to this small interface. The
// ESP-IDF implementation lives in Cube_Firmware/components/sensing_drivers
// (EspI2cBus); host tests use a register-level fake. Addresses are 7-bit.
// delay_ms() is only used for device start-up waits during initialization;
// the read path never waits.

#include <cstddef>
#include <cstdint>

namespace adcs {

enum class I2cStatus : std::uint8_t { Ok, Nack, Timeout, Error };

class I2cBus {
public:
    I2cBus() = default;
    I2cBus(const I2cBus&) = delete;
    I2cBus& operator=(const I2cBus&) = delete;

    // Writes `length` bytes (register address first, then data).
    virtual I2cStatus write(std::uint8_t address, const std::uint8_t* data, std::size_t length) noexcept = 0;
    // Writes tx (normally the register address) and reads rx_length bytes with a
    // repeated start.
    virtual I2cStatus write_read(std::uint8_t address, const std::uint8_t* tx, std::size_t tx_length, std::uint8_t* rx,
                                 std::size_t rx_length) noexcept = 0;
    // Blocks for at least `ms` milliseconds (initialization only).
    virtual void delay_ms(std::uint32_t ms) noexcept = 0;

protected:
    ~I2cBus() = default;  // not deleted through the interface
};

[[nodiscard]] inline I2cStatus write_register(I2cBus& bus, std::uint8_t address, std::uint8_t reg,
                                              std::uint8_t value) noexcept {
    const std::uint8_t data[2] = {reg, value};
    return bus.write(address, data, 2);
}

[[nodiscard]] inline I2cStatus read_registers(I2cBus& bus, std::uint8_t address, std::uint8_t reg, std::uint8_t* out,
                                              std::size_t length) noexcept {
    return bus.write_read(address, &reg, 1, out, length);
}

// Result of a device initialization.
enum class DeviceInitResult : std::uint8_t {
    Ok,
    InvalidConfig,
    BusError,              // no answer / transfer failed
    WrongIdentity,         // WHO_AM_I does not match: wrong chip or wrong address
    ConfigReadbackMismatch // registers did not keep the written configuration
};

// Two's-complement 16-bit values from register bytes.
[[nodiscard]] constexpr std::int16_t int16_big_endian(std::uint8_t high, std::uint8_t low) noexcept {
    return static_cast<std::int16_t>(static_cast<std::uint16_t>((static_cast<unsigned>(high) << 8u) | low));
}

[[nodiscard]] constexpr std::int16_t int16_little_endian(std::uint8_t low, std::uint8_t high) noexcept {
    return int16_big_endian(high, low);
}

}  // namespace adcs
