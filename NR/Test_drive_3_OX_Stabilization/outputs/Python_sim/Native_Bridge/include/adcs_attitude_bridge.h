#ifndef ADCS_ATTITUDE_BRIDGE_H
#define ADCS_ATTITUDE_BRIDGE_H
#include "adcs_bridge.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct AdcsAttitudeHandle AdcsAttitudeHandle;
typedef struct {
    uint32_t version,size;
    AdcsActuatorConfig actuator;
    double angle_gain_s_inv[3],rate_gain_nm_s[3],max_body_rate_rad_s[3];
    uint64_t attitude_max_age_us,max_dt_us;
    double magnetic_reference_world_T[3];
} AdcsAttitudeConfig;
typedef struct {
    uint32_t version,size;
    uint64_t now_us,dt_us;
    uint32_t epoch,operation; /* 0 disabled,1 body rate,2 attitude: local ABI only */
    double reference_wxyz[4],reference_body_rate_rad_s[3];
    double gyro_sensor_rad_s[3],specific_force_sensor_m_s2[3],magnetic_sensor_T[3],relative_wheel_rad_s[3];
    uint64_t imu_timestamp_us,mag_timestamp_us,wheel_timestamp_us;
    uint32_t imu_status,mag_status; /* 0 not-ready,1 Ok,2 bus error */
    uint32_t wheel_validity,faults_known,fault_mask,reserved;
} AdcsAttitudeInput;
typedef struct {
    uint32_t version,size;
    AdcsActuatorOutput actuation;
    double estimated_wxyz[4],estimated_body_rate_rad_s[3];
    uint64_t estimate_timestamp_us;
    uint32_t estimate_validity,estimator_state; /* validity 0/1/2; state waiting/initializing/running */
} AdcsAttitudeOutput;
ADCS_EXPORT int32_t ADCS_CALL adcs_attitude_sizes(uint32_t sizes[3]) ADCS_NOEXCEPT;
ADCS_EXPORT int32_t ADCS_CALL adcs_attitude_create(const AdcsAttitudeConfig*,AdcsAttitudeHandle**) ADCS_NOEXCEPT;
ADCS_EXPORT void ADCS_CALL adcs_attitude_destroy(AdcsAttitudeHandle*) ADCS_NOEXCEPT;
ADCS_EXPORT int32_t ADCS_CALL adcs_attitude_reset(AdcsAttitudeHandle*,uint32_t new_epoch) ADCS_NOEXCEPT;
ADCS_EXPORT int32_t ADCS_CALL adcs_attitude_step(AdcsAttitudeHandle*,const AdcsAttitudeInput*,AdcsAttitudeOutput*) ADCS_NOEXCEPT;
#ifdef __cplusplus
}
#endif
#endif
