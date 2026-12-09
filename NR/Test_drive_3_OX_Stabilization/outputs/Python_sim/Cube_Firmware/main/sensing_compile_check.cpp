// Target compilation coverage: the default Standby app must not silently skip
// the header-only Sensing algorithms simply because there is no device yet.
// This translation unit executes nothing at startup.
#include "adcs/attitude_estimator.hpp"
#include "adcs/attitude_history.hpp"
#include "adcs/attitude_projection.hpp"
#include "adcs/battery_monitor.hpp"
#include "adcs/camera_model.hpp"
#include "adcs/deterministic_random.hpp"
#include "adcs/image_frame.hpp"
#include "adcs/lis3mdl.hpp"
#include "adcs/mpu6050.hpp"
#include "adcs/sensor_acquisition.hpp"
#include "adcs/sensor_calibration.hpp"
#include "adcs/simulated_sensors.hpp"
#include "adcs/synthetic_image.hpp"
#include "adcs/target_detection.hpp"
#include "adcs/telemetry_snapshot.hpp"
#include "adcs/visual_target_tracker.hpp"
#include "adcs/visual_control.hpp"

static_assert(__cplusplus == 201703L);
template class adcs::AttitudeHistory<128>;
template class adcs::VisualTargetTracker<128>;
