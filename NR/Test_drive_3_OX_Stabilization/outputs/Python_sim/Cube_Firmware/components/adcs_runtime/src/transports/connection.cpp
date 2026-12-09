#include "adcs_runtime/connection.hpp"
#include <cstring>

// Bounds partial input/output time and reports link loss to active feature handlers.
namespace adcs_runtime {
void Connection::connect(std::uint64_t now) noexcept {
    session_.reconnect(); used_=0; last_now_=published_=now; closing_=false;
    active_=config_.partial_timeout_us>0 && config_.output_timeout_us>0;
    reason_=active_?DisconnectReason::None:DisconnectReason::Clock;
}
void Connection::disconnect(DisconnectReason reason) noexcept {
    if(active_){session_.motor_check_link_lost();session_.motor_pulse_link_lost();
        session_.stabilization_link_lost();session_.wheel_rpm_link_lost();}
    active_=closing_=false; used_=0; reason_=reason; session_.reconnect();
}
bool Connection::clock_ok(std::uint64_t now) noexcept {
    if(!active_)return false;
    if(now<last_now_){disconnect(DisconnectReason::Clock);return false;}
    last_now_=now;
    if(used_ && now-output_since_>=config_.output_timeout_us){disconnect(DisconnectReason::OutputTimeout);return false;}
    if(!closing_ && session_.pending_bytes() && now-partial_since_>=config_.partial_timeout_us){
        disconnect(DisconnectReason::PartialTimeout);return false;
    }
    return true;
}
void Connection::finish_input() noexcept {
    closing_=true;reason_=session_.pending_bytes()?DisconnectReason::Protocol:DisconnectReason::Peer;
    if(!used_)disconnect(reason_);
}
bool Connection::enqueue(void* context,const char* p,std::size_t n) {
    auto& self=*static_cast<Connection*>(context);
    if(n>self.bytes_.size()-self.used_){self.reason_=DisconnectReason::OutputOverflow;return false;}
    if(!self.used_)self.output_since_=self.last_now_;
    std::memcpy(self.bytes_.data()+self.used_,p,n);self.used_+=n;return true;
}
void Connection::consume(std::size_t n) noexcept {
    if(n>used_){disconnect(DisconnectReason::Network);return;}
    used_-=n;std::memmove(bytes_.data(),bytes_.data()+n,used_);
    if(closing_ && !used_)disconnect(reason_);
}
void Connection::receive(const char* p,std::size_t n,const adcs::TelemetrySnapshot& snapshot,std::uint64_t now) {
    if(!clock_ok(now)||closing_)return;
    if(n>kReceiveBudget){disconnect(DisconnectReason::Protocol);return;}
    const auto before=session_.pending_bytes();
    const auto result=session_.receive(p,n,snapshot,now/1000,{enqueue,this});
    if(session_.pending_bytes() && (!before || result.completed))partial_since_=now;
    if(result.error!=adcs_tmtc::SessionError::None){
        closing_=true;
        if(reason_==DisconnectReason::None)reason_=DisconnectReason::Protocol;
        if(!used_)disconnect(reason_);
    }
}
void Connection::poll(const adcs::TelemetrySnapshot& snapshot,const adcs::TimeContext& ctx,
                      std::uint64_t now,const adcs_tmtc::CameraFrameView* camera) {
    if(!clock_ok(now))return;
    if(!closing_ && !used_ && config_.publication_period_us && now-published_>=config_.publication_period_us){
        published_=now;
        // LINK_STATUS is part of the Cube telemetry contract on every
        // transport. If a board profile has no Wi-Fi provider, publish the
        // explicit unavailable state instead of silently omitting the row.
        auto current=snapshot;
        if(!current.wifi_link.status_valid)current.wifi_link={};
        current.wifi_link.status_valid=true;
        if(!session_.publish_attitude(current,ctx,now/1000,{enqueue,this})){
            closing_=true;if(reason_==DisconnectReason::None)reason_=DisconnectReason::Protocol;
            if(!used_)disconnect(reason_);
        }
        if(!closing_ && session_.motor_check_enabled() &&
           !session_.publish_current_motor_check_status(now/1000,{enqueue,this})){
            closing_=true;if(reason_==DisconnectReason::None)reason_=DisconnectReason::Protocol;
            if(!used_)disconnect(reason_);
        }
        if(!closing_ && session_.motor_pulse_enabled() &&
           !session_.publish_current_motor_pulse_status(now/1000,{enqueue,this})){
            closing_=true;if(reason_==DisconnectReason::None)reason_=DisconnectReason::Protocol;
            if(!used_)disconnect(reason_);
        }
        if(!closing_ && session_.stabilization_enabled() &&
           !session_.publish_current_stabilization_status(now/1000,{enqueue,this})){
            closing_=true;if(reason_==DisconnectReason::None)reason_=DisconnectReason::Protocol;
            if(!used_)disconnect(reason_);
        }
    }
    if(!closing_ && !used_ && camera && camera->jpeg &&
       !session_.publish_camera_frame_chunk(*camera,now/1000,{enqueue,this})){
        closing_=true;if(reason_==DisconnectReason::None)reason_=DisconnectReason::Protocol;
        if(!used_)disconnect(reason_);
    }
}
} // namespace adcs_runtime
