// Executes the real C8 socket adapter on loopback, without physical producers.
#include "adcs_runtime/socket_server.hpp"
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>
namespace {
struct FakeMotor { adcs_tmtc::MotorCheckStatus status; };
struct FakeStabilization { adcs::StabilizationStatus status; };
struct FakeEstimatorSources { adcs_tmtc::EstimatorSourcesSelection selected{}; };
bool start_motor(void* context,std::uint8_t power,adcs_tmtc::MotorCheckStatus& status,
                 adcs_tmtc::CommandReject& reject){
    auto& fake=*static_cast<FakeMotor*>(context);
    fake.status={adcs_tmtc::MotorCheckWireState::Running,1,power,"host fake output"};
    status=fake.status;reject=adcs_tmtc::CommandReject::None;return true;
}
bool abort_motor(void* context,adcs_tmtc::MotorCheckStatus& status,
                 adcs_tmtc::CommandReject& reject){
    auto& fake=*static_cast<FakeMotor*>(context);
    fake.status={adcs_tmtc::MotorCheckWireState::Aborted,0,0,"host fake stopped"};
    status=fake.status;reject=adcs_tmtc::CommandReject::None;return true;
}
bool motor_status(void* context,adcs_tmtc::MotorCheckStatus& status){
    status=static_cast<FakeMotor*>(context)->status;return true;
}
bool stabilization_submit(void* context,const adcs::StabilizationRequest& request,
                          adcs::StabilizationStatus& status,adcs_tmtc::CommandReject& reject){
    auto& fake=*static_cast<FakeStabilization*>(context);status={};status.accepted=true;
    status.intent=request.intent;
    if(request.intent==adcs::StabilizationIntent::Start){
        status.state=adcs::StabilizationExecutionState::Running;
        status.face=request.face;status.origin_axis=request.origin_axis;
        std::memcpy(status.pid_preset,request.pid_preset,sizeof(status.pid_preset));
        status.detail="loopback fake running";
    } else {
        status.state=adcs::StabilizationExecutionState::Stopped;
        status.detail="loopback fake stopped";
    }
    fake.status=status;reject=adcs_tmtc::CommandReject::None;return true;
}
bool stabilization_status(void* context,adcs::StabilizationStatus& status){
    status=static_cast<FakeStabilization*>(context)->status;return true;
}
void stabilization_link_lost(void*){}
bool estimator_sources_get(void* context, adcs_tmtc::EstimatorSourcesStatus& status){
    const auto& selected=static_cast<FakeEstimatorSources*>(context)->selected;
    status={selected.gyro_enabled,false,selected.magnetometer_enabled,true,
            selected.camera_enabled,false,true,"loopback fake applied"};
    return true;
}
bool estimator_sources_set(void* context,const adcs_tmtc::EstimatorSourcesSelection& selected,
                           adcs_tmtc::EstimatorSourcesStatus& status,
                           adcs_tmtc::CommandReject& reject){
    static_cast<FakeEstimatorSources*>(context)->selected=selected;
    const bool result=estimator_sources_get(context,status);
    reject=adcs_tmtc::CommandReject::None;
    return result;
}
}
int main(){
    FakeMotor fake;
    adcs_tmtc::MotorCheckHandler handler{&fake,10,start_motor,abort_motor,motor_status,nullptr};
    FakeStabilization fake_stabilization;
    adcs_tmtc::StabilizationHandler stabilization_handler{&fake_stabilization,
        stabilization_submit,stabilization_status,stabilization_link_lost};
    FakeEstimatorSources fake_sources;
    const adcs_tmtc::EstimatorSourcesHandler source_handler{&fake_sources,
        estimator_sources_get,estimator_sources_set};
    adcs_runtime::SocketServer server({250000,250000,0},handler,{},{},stabilization_handler,
                                      source_handler);
    if(!server.open("127.0.0.1",0))return 2;
    std::printf("%u\n",static_cast<unsigned>(server.port()));std::fflush(stdout);
    const auto start=std::chrono::steady_clock::now();
    for(;;){
        const auto now=static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now()-start).count());
        if(now>20000000)return 0;
        adcs::TelemetrySnapshot snapshot;snapshot.uptime_ms=now/1000;
        server.poll(snapshot,{now,adcs::ClockDomain::Monotonic,0,100000},now);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}
