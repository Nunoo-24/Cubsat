#ifndef ADCS_BRIDGE_H
#define ADCS_BRIDGE_H
/* Host C ABI v1. Native layout, fixed-width fields, cdecl. Caller owns buffers;
 * library owns the opaque handle until destroy. No C++ objects cross the ABI. */
#include <stdint.h>
#ifdef _WIN32
#define ADCS_CALL __cdecl
#ifdef ADCS_BRIDGE_BUILD
#define ADCS_EXPORT __declspec(dllexport)
#else
#define ADCS_EXPORT __declspec(dllimport)
#endif
#else
#define ADCS_CALL
#define ADCS_EXPORT __attribute__((visibility("default")))
#endif
#ifdef __cplusplus
#define ADCS_NOEXCEPT noexcept
extern "C" {
#else
#define ADCS_NOEXCEPT
#endif
#define ADCS_ABI_VERSION 1U
#define ADCS_OK 0
#define ADCS_BAD_ARGUMENT 1
#define ADCS_BAD_ABI 2
#define ADCS_BAD_TIME 3
#define ADCS_NO_MEMORY 4
typedef struct AdcsActuatorHandle AdcsActuatorHandle;
typedef struct {
    uint32_t version, size;
    double axes_body[9]; /* W1 vector, W2 vector, W3 vector, each XYZ */
    double max_torque_nm[3], max_relative_speed_rad_s[3];
    uint64_t command_max_age_us, feedback_max_age_us;
} AdcsActuatorConfig;
typedef struct {
    uint32_t version, size;
    uint64_t now_us, dt_us; /* start/length of interval; bridge never steps plant */
    uint32_t epoch, enabled; /* enabled: exactly 0 or 1 */
    double body_reaction_torque_nm[3], relative_wheel_speed_rad_s[3];
    uint64_t wheel_timestamp_us;
    uint32_t wheel_validity; /* 0 unavailable, 1 valid, 2 invalid: explicit mapping */
    uint32_t faults_known, fault_mask, reserved; /* reserved must be zero */
} AdcsActuatorInput;
typedef struct {
    uint32_t version, size;
    uint64_t next_us;
    uint32_t epoch;
    uint32_t state; /* 0 disabled,1 enabled,2 bad config,3 bad command,4 feedback,5 fault */
    double motor_torque_nm[3];
    uint32_t limited_mask, reserved;
} AdcsActuatorOutput;
ADCS_EXPORT uint32_t ADCS_CALL adcs_bridge_abi_version(void) ADCS_NOEXCEPT;
/* Return actual layouts, in config/input/output order; no packed structures. */
ADCS_EXPORT int32_t ADCS_CALL adcs_actuator_sizes(uint32_t sizes[3]) ADCS_NOEXCEPT;
ADCS_EXPORT int32_t ADCS_CALL adcs_actuator_create(const AdcsActuatorConfig*,AdcsActuatorHandle**) ADCS_NOEXCEPT;
ADCS_EXPORT void ADCS_CALL adcs_actuator_destroy(AdcsActuatorHandle*) ADCS_NOEXCEPT;
ADCS_EXPORT int32_t ADCS_CALL adcs_actuator_reset(AdcsActuatorHandle*,uint32_t new_epoch) ADCS_NOEXCEPT;
/* Nonzero return leaves instance and output unchanged. Output header must be
 * initialized by caller. A successful step can still report disabled/fault. */
ADCS_EXPORT int32_t ADCS_CALL adcs_actuator_step(AdcsActuatorHandle*,const AdcsActuatorInput*,AdcsActuatorOutput*) ADCS_NOEXCEPT;
#ifdef __cplusplus
}
#endif
#endif
