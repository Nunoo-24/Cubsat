#pragma once
#include "adcs/actuator.hpp"
namespace adcs {
struct BodyControlGains {
    Vector3 angle_gain_s_inv;
    Vector3 rate_gain_nm_s;
    Vector3 max_rate_rad_s;
    std::uint64_t attitude_max_age_us=0;
};
struct AttitudeReference { SampleMeta meta; bool enabled=false; Quaternion body_to_world; };
struct BodyRateReference { SampleMeta meta; bool enabled=false; Vector3 rate_rad_s; };
struct BodyControlOutput {
    WheelTorqueRequest request;
    AppliedActuation applied;
    Vector3 error_rotation_body;
    Vector3 rate_reference_rad_s;
    Vector3 body_reaction_torque_nm;
};
[[nodiscard]] bool body_control_gains_ok(const BodyControlGains&) noexcept;
// Quaternion error -> bounded body-rate demand -> proportional rate feedback.
// Stateless: measured rates supply damping; no Euler differentiation or hidden
// plant state/gyro compensation. The physical adapter must authorize actuation.
[[nodiscard]] BodyControlOutput control_attitude(const AttitudeReference&,const Attitude3DEstimate&,
                                                const MotorFeedback&,const TimeContext&,const BodyControlGains&,
                                                const WheelMounting&,const ActuatorPolicy&) noexcept;
[[nodiscard]] BodyControlOutput control_body_rate(const BodyRateReference&,const Attitude3DEstimate&,
                                                 const MotorFeedback&,const TimeContext&,const BodyControlGains&,
                                                 const WheelMounting&,const ActuatorPolicy&) noexcept;
} // namespace adcs
