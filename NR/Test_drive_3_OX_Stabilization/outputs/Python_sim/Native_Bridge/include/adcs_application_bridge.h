#ifndef ADCS_APPLICATION_BRIDGE_H
#define ADCS_APPLICATION_BRIDGE_H
#include "adcs_bridge.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct AdcsApplicationHandle AdcsApplicationHandle;
/* ABI mapping only; the C++ application uses the canonical S1 SampleMeta.
 * source:0 fixture,1 simulated,2 hardware; domain:0 simulation,1 monotonic;
 * validity:0 unavailable,1 valid,2 invalid. Other codes remain invalid. */
typedef struct {
    uint64_t timestamp_us;
    uint32_t epoch,source,domain,validity;
} AdcsSampleStamp;
typedef struct {
    uint32_t version,size;
    AdcsActuatorConfig actuator;
    double wheel_kp[3],wheel_ki[3],integral_limit_nm[3];
    double angle_gain_s_inv[3],rate_gain_nm_s[3],max_body_rate_rad_s[3];
    uint64_t max_step_us,reference_timeout_us,attitude_max_age_us;
} AdcsApplicationConfig;
typedef struct {
    uint32_t version,size;
    uint64_t now_us,dt_us,uptime_ms;
    uint32_t action,reserved; /* 0 none,1 select,2 arm,3 disarm,4 clear fault */
    AdcsSampleStamp reference_stamp;
    uint64_t reference_sequence;
    uint32_t reference_mode,reserved2; /* 0 standby,1 wheel,2 body rate,3 attitude */
    double reference_wheel_rad_s[3],reference_body_rate_rad_s[3],reference_wxyz[4];
    AdcsSampleStamp attitude_stamp;
    double estimated_wxyz[4],estimated_body_rate_rad_s[3];
    AdcsSampleStamp wheel_stamp;
    double relative_wheel_rad_s[3];
    uint32_t faults_known,fault_mask;
} AdcsApplicationInput;
typedef struct {
    uint32_t version,size;
    AdcsActuatorOutput actuation;
    uint32_t effective_mode,selected_mode,armed,fault_latched;
    /* stop: none,disarm,config,hardware,lease,wheels,attitude,driver,time,controller */
    uint32_t stop,reply; /* reply: none,accepted,invalid-ref,old-seq,denied,latched */
    double integral_nm[3];
    uint64_t uptime_ms;
} AdcsApplicationOutput;
ADCS_EXPORT int32_t ADCS_CALL adcs_application_sizes(uint32_t sizes[3]) ADCS_NOEXCEPT;
ADCS_EXPORT int32_t ADCS_CALL adcs_application_create(const AdcsApplicationConfig*,AdcsApplicationHandle**) ADCS_NOEXCEPT;
ADCS_EXPORT void ADCS_CALL adcs_application_destroy(AdcsApplicationHandle*) ADCS_NOEXCEPT;
ADCS_EXPORT int32_t ADCS_CALL adcs_application_reset(AdcsApplicationHandle*,uint32_t new_epoch) ADCS_NOEXCEPT;
ADCS_EXPORT int32_t ADCS_CALL adcs_application_step(AdcsApplicationHandle*,const AdcsApplicationInput*,AdcsApplicationOutput*) ADCS_NOEXCEPT;
#ifdef __cplusplus
}
#endif
#endif
