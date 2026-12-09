#pragma once
#include "motor_transport/mcp_bus.hpp"
#include "motor_transport/spi_device_map.hpp"
#include "driver/spi_master.h"
#include <array>
#include <cstddef>
namespace motor_transport {
struct SpiPins { int sck=7,miso=8,mosi=9,cs=3; std::uint32_t spi_hz=0; std::uint8_t mode=0; };
// Exclusive SPI2 ownership shared by up to three MCP2518FD chip-select lines.
// No initialization occurs until begin is explicitly called.
class EspSpi {
public:
    static constexpr std::size_t kMaxDevices=SpiDeviceMap::kMaxDevices;
    EspSpi()=default;
    ~EspSpi();
    EspSpi(const EspSpi&)=delete;EspSpi& operator=(const EspSpi&)=delete;
    // Backward-compatible one-device setup; pins.cs is registered as index 0.
    bool begin(const SpiPins&) noexcept;
    // Register another CS on the already-owned SPI2 bus. Returns its index,
    // or -1 when invalid/full. hz defaults to the bus ceiling.
    int register_device(int cs,std::uint32_t hz=0) noexcept;
    MCP251XFD interface(std::uint8_t device_index=0) noexcept;
    std::size_t device_count() const noexcept { return device_map_.size(); }
private:
    static eERRORRESULT init(void*,std::uint8_t,std::uint32_t);
    static eERRORRESULT transfer(void*,std::uint8_t,std::uint8_t*,std::uint8_t*,std::size_t);
    static std::uint32_t milliseconds();
    std::array<spi_device_handle_t,kMaxDevices> devices_{};
    SpiDeviceMap device_map_;
    SpiPins pins_;
    bool owns_bus_=false;
};
} // namespace motor_transport
