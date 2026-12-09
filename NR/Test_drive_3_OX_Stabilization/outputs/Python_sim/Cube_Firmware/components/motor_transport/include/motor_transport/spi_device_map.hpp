#pragma once

#include <array>
#include <cstddef>

namespace motor_transport {

// Portable, allocation-free MCP CS-index map shared by the ESP adapter and
// host tests. Device index is the value carried in MCP251XFD.SPI_ChipSelect.
class SpiDeviceMap {
public:
    static constexpr std::size_t kMaxDevices=3;

    bool can_register(int cs) const noexcept {
        if(cs<0||cs>48||count_>=kMaxDevices)return false;
        for(std::size_t i=0;i<count_;++i)if(chip_selects_[i]==cs)return false;
        return true;
    }

    int register_chip_select(int cs) noexcept {
        if(!can_register(cs))return -1;
        const auto index=static_cast<int>(count_++);
        chip_selects_[static_cast<std::size_t>(index)]=cs;
        return index;
    }

    bool chip_select(std::size_t index,int& cs) const noexcept {
        if(index>=count_)return false;
        cs=chip_selects_[index];
        return true;
    }

    bool contains(std::size_t index) const noexcept { return index<count_; }
    std::size_t size() const noexcept { return count_; }

private:
    std::array<int,kMaxDevices> chip_selects_{{-1,-1,-1}};
    std::size_t count_=0;
};

} // namespace motor_transport
