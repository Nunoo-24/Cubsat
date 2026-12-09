#ifndef ADCS_WHEEL_BRIDGE_H
#define ADCS_WHEEL_BRIDGE_H
#include "adcs_bridge.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct AdcsWheelHandle AdcsWheelHandle;
typedef struct {
    uint32_t version,size;
    double max_torque_nm[3],max_relative_speed_rad_s[3];
    uint64_t command_max_age_us,feedback_max_age_us;
    double kp[3],ki[3],integral_limit_nm[3];
    uint64_t max_dt_us;
} AdcsWheelConfig;
typedef struct {
    uint32_t version,size;
    uint64_t now_us,dt_us;
    uint32_t epoch,enabled;
    double reference_relative_rad_s[3],measured_relative_rad_s[3];
    uint64_t wheel_timestamp_us;
    uint32_t wheel_validity,faults_known,fault_mask,reserved;
} AdcsWheelInput;
ADCS_EXPORT int32_t ADCS_CALL adcs_wheel_sizes(uint32_t sizes[3]) ADCS_NOEXCEPT;
ADCS_EXPORT int32_t ADCS_CALL adcs_wheel_create(const AdcsWheelConfig*,AdcsWheelHandle**) ADCS_NOEXCEPT;
ADCS_EXPORT void ADCS_CALL adcs_wheel_destroy(AdcsWheelHandle*) ADCS_NOEXCEPT;
ADCS_EXPORT int32_t ADCS_CALL adcs_wheel_reset(AdcsWheelHandle*,uint32_t new_epoch) ADCS_NOEXCEPT;
ADCS_EXPORT int32_t ADCS_CALL adcs_wheel_step(AdcsWheelHandle*,const AdcsWheelInput*,AdcsActuatorOutput*) ADCS_NOEXCEPT;
#ifdef __cplusplus
}
#endif
#endif
