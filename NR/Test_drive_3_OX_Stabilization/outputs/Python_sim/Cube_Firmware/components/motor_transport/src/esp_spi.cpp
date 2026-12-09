#include "motor_transport/esp_spi.hpp"
#include "esp_timer.h"
#include <array>
#include <cstring>

// Owns the ESP-IDF SPI bus/devices and transfers controller bytes through aligned buffers.
namespace motor_transport {
EspSpi::~EspSpi(){
    for(auto device:devices_)if(device)spi_bus_remove_device(device);
    if(owns_bus_)spi_bus_free(SPI2_HOST);
}
bool EspSpi::begin(const SpiPins& pins) noexcept {
    if(owns_bus_||!pins.spi_hz||pins.spi_hz>8000000||(pins.mode!=0&&pins.mode!=3))return false;
    const int p[]={pins.sck,pins.miso,pins.mosi};
    for(unsigned i=0;i<3;++i){
        if(p[i]<0||p[i]>48)return false;
        for(unsigned j=0;j<i;++j)if(p[i]==p[j])return false;
    }
    pins_=pins;spi_bus_config_t bus{};bus.sclk_io_num=pins.sck;bus.miso_io_num=pins.miso;bus.mosi_io_num=pins.mosi;
    bus.quadwp_io_num=-1;bus.quadhd_io_num=-1;bus.max_transfer_sz=84;
    owns_bus_=spi_bus_initialize(SPI2_HOST,&bus,SPI_DMA_CH_AUTO)==ESP_OK;
    if(!owns_bus_)return false;
    if(register_device(pins.cs,pins.spi_hz)<0){spi_bus_free(SPI2_HOST);owns_bus_=false;return false;}
    return true;
}
int EspSpi::register_device(int cs,std::uint32_t hz) noexcept {
    if(!owns_bus_||!device_map_.can_register(cs))return -1;
    if(!hz)hz=pins_.spi_hz;
    if(!hz||hz>pins_.spi_hz)return -1;
    if(cs==pins_.sck||cs==pins_.miso||cs==pins_.mosi)return -1;
    spi_device_interface_config_t cfg{};cfg.clock_speed_hz=static_cast<int>(hz);cfg.mode=pins_.mode;
    cfg.spics_io_num=cs;cfg.queue_size=1;
    spi_device_handle_t device=nullptr;
    if(spi_bus_add_device(SPI2_HOST,&cfg,&device)!=ESP_OK)return -1;
    const auto index=device_map_.register_chip_select(cs);
    if(index<0){spi_bus_remove_device(device);return -1;}
    devices_[static_cast<std::size_t>(index)]=device;
    return index;
}
eERRORRESULT EspSpi::init(void* p,std::uint8_t index,std::uint32_t hz){
    auto& self=*static_cast<EspSpi*>(p);
    int cs=-1;
    if(!self.owns_bus_||!self.device_map_.chip_select(index,cs)||!self.devices_[index]||
       !hz||hz>self.pins_.spi_hz)
        return ERR__SPI_CONFIG_ERROR;
    if(spi_bus_remove_device(self.devices_[index])!=ESP_OK)return ERR__SPI_CONFIG_ERROR;
    self.devices_[index]=nullptr;
    spi_device_interface_config_t cfg{};cfg.clock_speed_hz=static_cast<int>(hz);cfg.mode=self.pins_.mode;
    cfg.spics_io_num=cs;cfg.queue_size=1;
    return spi_bus_add_device(SPI2_HOST,&cfg,&self.devices_[index])==ESP_OK?ERR_NONE:ERR__SPI_CONFIG_ERROR;
}
eERRORRESULT EspSpi::transfer(void* p,std::uint8_t index,std::uint8_t* tx,std::uint8_t* rx,std::size_t n){
    auto& self=*static_cast<EspSpi*>(p);
    if(!self.device_map_.contains(index)||!self.devices_[index]||!tx||!n||n>84)
        return ERR__SPI_PARAMETER_ERROR;
    // The MCP251XFD driver deliberately passes one buffer for both TX and RX
    // on register reads. Keep those DMA source and destination regions
    // distinct: RX is copied back only after the full-duplex transaction, so
    // incoming bytes cannot overwrite command/address bytes still being sent.
    alignas(4) std::array<std::uint8_t,84> incoming{};
    spi_transaction_t transaction{};
    transaction.length=n*8;
    transaction.tx_buffer=tx;
    transaction.rx_buffer=rx?incoming.data():nullptr;
    const auto result=spi_device_polling_transmit(self.devices_[index],&transaction);
    if(result!=ESP_OK)return ERR__SPI_COMM_ERROR;
    if(rx)std::memcpy(rx,incoming.data(),n);
    return ERR_NONE;
}
std::uint32_t EspSpi::milliseconds(){return static_cast<std::uint32_t>(esp_timer_get_time()/1000);}
MCP251XFD EspSpi::interface(std::uint8_t index) noexcept {
    MCP251XFD d{};d.InterfaceDevice=this;d.SPI_ChipSelect=index;d.SPIClockSpeed=pins_.spi_hz;
    d.fnSPI_Init=init;d.fnSPI_Transfer=transfer;d.fnGetCurrentms=milliseconds;return d;
}
} // namespace motor_transport
