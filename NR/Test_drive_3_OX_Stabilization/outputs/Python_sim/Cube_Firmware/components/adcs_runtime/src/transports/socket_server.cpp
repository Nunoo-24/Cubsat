#include "adcs_runtime/socket_server.hpp"
// Adapts nonblocking platform sockets to bounded TMTC connection sessions.
#include <algorithm>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <cerrno>
#include <fcntl.h>
#ifdef ESP_PLATFORM
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "esp_log.h"
#else
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#endif
#endif
namespace adcs_runtime {
namespace {
#ifdef ESP_PLATFORM
constexpr const char* tag = "adcs_tcp";
const char* disconnect_name(DisconnectReason reason) {
    switch (reason) {
        case DisconnectReason::None: return "none";
        case DisconnectReason::Peer: return "peer closed";
        case DisconnectReason::Protocol: return "protocol error";
        case DisconnectReason::OutputOverflow: return "output overflow";
        case DisconnectReason::PartialTimeout: return "partial input timeout";
        case DisconnectReason::OutputTimeout: return "output timeout";
        case DisconnectReason::Clock: return "clock regression";
        case DisconnectReason::Network: return "network error";
    }
    return "unknown";
}
#endif
#ifdef _WIN32
using Native=SOCKET;
constexpr Native bad=INVALID_SOCKET;
void release(Native s){closesocket(s);}
bool nonblocking(Native s){u_long value=1;return ioctlsocket(s,FIONBIO,&value)==0;}
bool again(){const auto e=WSAGetLastError();return e==WSAEWOULDBLOCK||e==WSAEINTR;}
#else
using Native=int;
constexpr Native bad=-1;
void release(Native s){::close(s);}
bool nonblocking(Native s){const int flags=fcntl(s,F_GETFL,0);return flags>=0&&fcntl(s,F_SETFL,flags|O_NONBLOCK)==0;}
bool again(){return errno==EWOULDBLOCK||errno==EAGAIN||errno==EINTR;}
#endif
Native native(std::uintptr_t s){return static_cast<Native>(s);}
}
SocketServer::~SocketServer(){close();
#ifdef _WIN32
    if(platform_ready_)WSACleanup();
#endif
}
bool SocketServer::open(const char* ipv4,std::uint16_t port) noexcept {
    if(listening()||!ipv4)return false;
#ifdef _WIN32
    if(!platform_ready_){WSADATA data{};if(WSAStartup(MAKEWORD(2,2),&data)!=0)return false;platform_ready_=true;}
#endif
    sockaddr_in address{};address.sin_family=AF_INET;address.sin_port=htons(port);
    if(inet_pton(AF_INET,ipv4,&address.sin_addr)!=1)return false;
    const auto s=::socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);if(s==bad)return false;
    const int yes=1;
    if(setsockopt(s,SOL_SOCKET,SO_REUSEADDR,reinterpret_cast<const char*>(&yes),sizeof(yes))!=0 ||
       !nonblocking(s)||::bind(s,reinterpret_cast<sockaddr*>(&address),sizeof(address))!=0||::listen(s,1)!=0){release(s);return false;}
#ifdef _WIN32
    int size=sizeof(address);
#else
    socklen_t size=sizeof(address);
#endif
    if(getsockname(s,reinterpret_cast<sockaddr*>(&address),&size)!=0){release(s);return false;}
    port_=ntohs(address.sin_port);listener_=static_cast<std::uintptr_t>(s);return true;
}
void SocketServer::drop(DisconnectReason reason) noexcept {
    if(peer_!=invalid_){
#ifdef ESP_PLATFORM
        ESP_LOGW(tag,"TMTC TCP client disconnected: %s",disconnect_name(reason));
#endif
        release(native(peer_));
    }
    peer_=invalid_;connection_.disconnect(reason);
}
void SocketServer::close() noexcept {
    drop(DisconnectReason::Network);
    if(listening())release(native(listener_));
    listener_=invalid_;port_=0;
}
void SocketServer::poll(const adcs::TelemetrySnapshot& snapshot,const adcs::TimeContext& ctx,
                        std::uint64_t now,const adcs_tmtc::CameraFrameView* camera){
    if(!listening())return;
    const auto incoming=::accept(native(listener_),nullptr,nullptr);
    if(incoming!=bad){
        if(peer_!=invalid_ || !nonblocking(incoming))release(incoming);
        else{peer_=static_cast<std::uintptr_t>(incoming);connection_.connect(now);}
    }
    if(peer_==invalid_)return;
    connection_.poll(snapshot,ctx,now,camera);
    if(connection_.may_receive()){
        char input[Connection::kReceiveBudget];
        const auto count=::recv(native(peer_),input,sizeof(input),0);
        if(count>0)connection_.receive(input,static_cast<std::size_t>(count),snapshot,now);
        else if(count==0)connection_.finish_input();
        else if(!again()){drop(DisconnectReason::Network);return;}
    }
    if(!connection_.active()){drop(connection_.reason());return;}
    if(connection_.pending()){
        const auto count=static_cast<int>(std::min(connection_.pending(),adcs_tmtc::kMaxMessageBytes+1));
#if defined(MSG_NOSIGNAL)
        constexpr int flags=MSG_NOSIGNAL;
#else
        constexpr int flags=0;
#endif
        const auto sent=::send(native(peer_),connection_.output(),count,flags);
        if(sent>0)connection_.consume(static_cast<std::size_t>(sent));
        else if(sent==0||!again()){drop(DisconnectReason::Network);return;}
    }
    if(!connection_.active())drop(connection_.reason());
}
} // namespace adcs_runtime
