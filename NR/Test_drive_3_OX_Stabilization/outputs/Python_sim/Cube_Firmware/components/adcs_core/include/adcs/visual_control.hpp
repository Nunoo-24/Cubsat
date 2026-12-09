#pragma once
#include "adcs/control_application.hpp"
#include "adcs/visual_target_tracker.hpp"
#include <algorithm>
#include <limits>
namespace adcs {
struct VisualControlConfig {
    VisualTrackerConfig tracker;
    DataSource source=DataSource::Fixture;
    Vector3 reference_body,up_body,up_world;
    double max_reference_rate_rad_s=0;
    std::uint64_t attitude_max_age_us=0,max_step_us=0;
};
enum class VisualControlState { Unavailable, Tracking, Holding, DegradedHold, Rejected };
struct VisualControlOutput {
    ControlReference reference;
    VisualControlState state=VisualControlState::Unavailable;
    VisualObservationEvent observation=VisualObservationEvent::NotVisible;
    bool available=false;
};
// C9 local reference generator. Never arms C6 or reads a clock/device.
// A point supplies two axes; world-up explicitly supplies the third.
class VisualControl {
public:
    explicit VisualControl(const VisualControlConfig& c) noexcept:cfg_(c),tracker_(c.tracker){
        Vector3 ray,up,world;
        configured_=visual_tracker_config_ok(c.tracker)&&
            (c.source==DataSource::Simulated||c.source==DataSource::Hardware)&&
            try_normalize(c.reference_body,ray)&&try_normalize(c.up_body,up)&&try_normalize(c.up_world,world)&&
            norm(cross(ray,up))>1e-3&&std::isfinite(c.max_reference_rate_rad_s)&&
            c.max_reference_rate_rad_s>0&&c.attitude_max_age_us>0&&c.max_step_us>0;
    }
    // Operator reset drops target/time history, preserving reference sequence.
    void reset() noexcept {tracker_.reset();has_goal_=false;has_time_=false;}
    VisualControlOutput step(const Attitude3DEstimate& attitude,const VisualObservation* frame,
                             std::uint64_t now,std::uint64_t dt) noexcept {
        VisualControlOutput out;
        const TimeContext context{now,cfg_.tracker.clock_domain,cfg_.tracker.epoch,cfg_.attitude_max_age_us};
        if(!configured_||!dt||dt>cfg_.max_step_us||dt>UINT64_MAX-now||
           (has_time_&&now!=next_)||sequence_==UINT64_MAX||
           attitude.meta.source!=cfg_.source||check_attitude_3d(attitude,context)!=DataCheck::Usable){
            reset();out.state=VisualControlState::Rejected;return out;
        }
        has_time_=true;next_=now+dt;
        const auto event=tracker_.on_attitude(attitude);
        if(event!=AttitudeInputEvent::Stored&&event!=AttitudeInputEvent::Ignored){
            reset();out.state=VisualControlState::Rejected;return out;
        }
        if(frame)out.observation=tracker_.on_observation(*frame,now);
        const auto pointing=tracker_.output(now,cfg_.reference_body);
        if(pointing.meta.validity==SampleValidity::Valid){
            Quaternion target;
            if(!pointing_attitude_level(pointing.target_world,cfg_.reference_body,cfg_.up_world,cfg_.up_body,target)){
                reset();out.state=VisualControlState::Rejected;return out;
            }
            goal_=target;
            if(!has_goal_)limited_=attitude.body_to_world;
            has_goal_=true;
            out.state=pointing.state==VisualTrackState::Tracking?VisualControlState::Tracking:VisualControlState::Holding;
        }else if(has_goal_&&pointing.status==VisualPointingStatus::TargetLost){
            out.state=VisualControlState::DegradedHold; // retain inertial goal, never search or zero the error
        }else{return out;}
        const double distance=rotation_angle_between(limited_,goal_);
        const double bound=cfg_.max_reference_rate_rad_s*(static_cast<double>(dt)*1e-6);
        limited_=slerp(limited_,goal_,distance>0?std::min(1.0,bound/distance):1.0);
        out.reference.meta={now,cfg_.tracker.clock_domain,cfg_.source,SampleValidity::Valid,cfg_.tracker.epoch};
        out.reference.sequence=sequence_++;out.reference.mode=OperatingMode::Attitude;
        out.reference.body_to_world=limited_;out.available=true;return out;
    }
private:
    VisualControlConfig cfg_;
    VisualTargetTracker<128> tracker_;
    Quaternion goal_,limited_;
    std::uint64_t sequence_=0,next_=0;
    bool configured_=false,has_goal_=false,has_time_=false;
};
struct VisualApplicationOutput { VisualControlOutput visual; ControlOutput control; };
class VisualApplication {
public:
    VisualApplication(const VisualControlConfig& visual,const ControlApplicationConfig& control) noexcept
        :visual_(visual),control_(control){}
    // Automatic reference selection/renewal is local; Arm is always explicit.
    VisualApplicationOutput step(const ControlInputs& inputs,const VisualObservation* observation,
        std::uint64_t now,std::uint64_t dt,std::uint64_t uptime,ControlAction action=ControlAction::None) noexcept {
        VisualApplicationOutput out;out.visual=visual_.step(inputs.attitude,observation,now,dt);
        if(action==ControlAction::Disarm)visual_.reset();
        if(!out.visual.available)action=ControlAction::Disarm;
        else if(action==ControlAction::None)action=ControlAction::SelectReference;
        out.control=control_.step(inputs,now,dt,uptime,action,out.visual.reference);
        return out;
    }
private:
    VisualControl visual_;
    ControlApplication control_;
};
} // namespace adcs
