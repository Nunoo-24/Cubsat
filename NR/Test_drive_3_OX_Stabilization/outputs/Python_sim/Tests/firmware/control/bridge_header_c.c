#include "adcs_bridge.h"
#include "adcs_wheel_bridge.h"
#include "adcs_attitude_bridge.h"
#include "adcs_application_bridge.h"
_Static_assert(sizeof(AdcsActuatorConfig)==144, "C config ABI");
_Static_assert(sizeof(AdcsActuatorInput)==104, "C input ABI");
_Static_assert(sizeof(AdcsActuatorOutput)==56, "C output ABI");
_Static_assert(sizeof(AdcsWheelConfig)==152, "C wheel configuration ABI");
_Static_assert(sizeof(AdcsWheelInput)==104, "C wheel input ABI");
_Static_assert(sizeof(AdcsAttitudeConfig)==264, "C attitude configuration ABI");
_Static_assert(sizeof(AdcsAttitudeInput)==232, "C attitude input ABI");
_Static_assert(sizeof(AdcsAttitudeOutput)==136, "C attitude output ABI");
_Static_assert(sizeof(AdcsApplicationConfig)==320, "C application configuration ABI");
_Static_assert(sizeof(AdcsApplicationInput)==296, "C application input ABI");
_Static_assert(sizeof(AdcsApplicationOutput)==120, "C application output ABI");
/* Compile-only check: the public declaration must remain usable by C callers. */
int32_t check_c_declarations(AdcsActuatorHandle* h,const AdcsActuatorInput* in,AdcsActuatorOutput* out) {
    return adcs_actuator_step(h,in,out);
}
