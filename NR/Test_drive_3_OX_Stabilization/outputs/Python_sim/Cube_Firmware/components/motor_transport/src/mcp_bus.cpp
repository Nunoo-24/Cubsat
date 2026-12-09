#include "motor_transport/mcp_bus.hpp"

// Configures the MCP2518FD CAN-FD FIFOs and filters after SPI initialization.
namespace motor_transport {
bool McpBus::begin(const MCP251XFD& d,const MCP251XFD_Config& cfg) noexcept {
    ready_=false;
    if(!d.fnSPI_Init||!d.fnSPI_Transfer||!d.fnGetCurrentms||cfg.NominalBitrate!=1000000||cfg.DataBitrate!=5000000)return false;
    if((d.DriverConfig&(MCP251XFD_DRIVER_USE_READ_WRITE_CRC|MCP251XFD_DRIVER_USE_SAFE_WRITE)) && !d.fnComputeCRC16)return false;
    device_=d;
    if(Init_MCP251XFD(&device_,&cfg)!=ERR_NONE)return false;
    MCP251XFD_FIFO fifos[2]{};
    for(auto& f:fifos){f.Size=MCP251XFD_FIFO_4_MESSAGE_DEEP;f.Payload=MCP251XFD_PAYLOAD_64BYTE;}
    fifos[0].Name=MCP251XFD_FIFO1;fifos[0].Direction=MCP251XFD_TRANSMIT_FIFO;
    fifos[1].Name=MCP251XFD_FIFO2;fifos[1].Direction=MCP251XFD_RECEIVE_FIFO;
    if(MCP251XFD_ConfigureFIFOList(&device_,fifos,2)!=ERR_NONE)return false;
    MCP251XFD_Filter filter{};filter.EnableFilter=true;filter.Match=MCP251XFD_MATCH_SID_EID;filter.PointTo=MCP251XFD_FIFO2;
    if(MCP251XFD_ConfigureFilter(&device_,&filter)!=ERR_NONE)return false;
    ready_=MCP251XFD_RequestOperationMode(&device_,MCP251XFD_NORMAL_CANFD_MODE,true)==ERR_NONE;return ready_;
}
BusResult McpBus::send(const Frame& f) noexcept {
    if(!ready_)return BusResult::NotReady;
    if(!f.fd||f.size>64||f.id>0x1fffffff||(!f.extended&&f.id>0x7ff))return BusResult::Invalid;
    setMCP251XFD_FIFOstatus status{};
    if(MCP251XFD_GetFIFOStatus(&device_,MCP251XFD_FIFO1,&status)!=ERR_NONE)return BusResult::IoError;
    if(!(status&MCP251XFD_TX_FIFO_NOT_FULL))return BusResult::Busy;
    Frame padded=f;const int lengths[]={0,1,2,3,4,5,6,7,8,12,16,20,24,32,48,64};unsigned dlc=0;
    while(lengths[dlc]<f.size)++dlc;
    for(unsigned i=f.size;i<static_cast<unsigned>(lengths[dlc]);++i)padded.data[i]=0x50;
    MCP251XFD_CANMessage message{};message.MessageID=f.id;message.PayloadData=padded.data.data();
    message.DLC=static_cast<eMCP251XFD_DataLength>(dlc);
    message.ControlFlags=static_cast<setMCP251XFD_MessageCtrlFlags>(MCP251XFD_CANFD_FRAME|
        (f.brs?MCP251XFD_SWITCH_BITRATE:0)|(f.extended?MCP251XFD_EXTENDED_MESSAGE_ID:0));
    return MCP251XFD_TransmitMessageToFIFO(&device_,&message,MCP251XFD_FIFO1,true)==ERR_NONE?BusResult::Ok:BusResult::IoError;
}
BusResult McpBus::receive(Frame& out) noexcept {
    if(!ready_)return BusResult::NotReady;
    setMCP251XFD_FIFOstatus status{};
    if(MCP251XFD_GetFIFOStatus(&device_,MCP251XFD_FIFO2,&status)!=ERR_NONE)return BusResult::IoError;
    if(status&MCP251XFD_RX_FIFO_OVERFLOW){
        // Overflow is a clearable event bit. Leaving it asserted makes every
        // later receive call return IoError forever, so let the poller drain
        // queued replies and retry after clearing the event.
        if(MCP251XFD_ClearFIFOOverflowEvent(&device_,MCP251XFD_FIFO2)!=ERR_NONE)
            return BusResult::IoError;
        return BusResult::Overflow;
    }
    if(!(status&MCP251XFD_RX_FIFO_NOT_EMPTY))return BusResult::Empty;
    Frame f;MCP251XFD_CANMessage message{};message.PayloadData=f.data.data();
    if(MCP251XFD_ReceiveMessageFromFIFO(&device_,&message,MCP251XFD_PAYLOAD_64BYTE,nullptr,MCP251XFD_FIFO2)!=ERR_NONE)return BusResult::IoError;
    const int lengths[]={0,1,2,3,4,5,6,7,8,12,16,20,24,32,48,64};
    if(static_cast<unsigned>(message.DLC)>15 || (message.ControlFlags&MCP251XFD_REMOTE_TRANSMISSION_REQUEST))return BusResult::Invalid;
    f.id=message.MessageID;f.size=static_cast<std::uint8_t>(lengths[message.DLC]);
    f.fd=(message.ControlFlags&MCP251XFD_CANFD_FRAME)!=0;f.brs=(message.ControlFlags&MCP251XFD_SWITCH_BITRATE)!=0;
    f.extended=(message.ControlFlags&MCP251XFD_EXTENDED_MESSAGE_ID)!=0;out=f;return BusResult::Ok;
}
bool McpBus::diagnostic_status(BusDiagnosticStatus& out) noexcept {
    out={};
    if(!ready_)return false;
    eMCP251XFD_TXRXErrorStatus error_status{};
    setMCP251XFD_FIFOstatus fifo_status{};
    if(MCP251XFD_GetTransmitReceiveErrorCountAndStatus(
           &device_,&out.tx_error_count,&out.rx_error_count,&error_status)!=ERR_NONE ||
       MCP251XFD_GetFIFOStatus(&device_,MCP251XFD_FIFO1,&fifo_status)!=ERR_NONE)
        return false;
    out.error_status=static_cast<std::uint8_t>(error_status);
    out.tx_fifo_status=static_cast<std::uint8_t>(fifo_status);
    out.valid=true;
    return true;
}
} // namespace motor_transport
