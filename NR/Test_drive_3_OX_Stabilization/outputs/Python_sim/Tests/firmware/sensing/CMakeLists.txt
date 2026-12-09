# Sensing tests (S1-S9). Registered from the root host build with
#     add_subdirectory(Tests/firmware/sensing)
# Everything in adcs_core is header-only for Sensing: the targets link adcs_core
# only for its include path and for the shared warning/standard policy, so NO
# change to sources.cmake is needed.

# Helper: one warning policy for every Sensing target (the C1 policy).
function(sensing_warnings target)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic -Werror)
    elseif(MSVC)
        target_compile_options(${target} PRIVATE /W4 /WX /Zc:__cplusplus)
    endif()
endfunction()

set(SENSING_TESTS
    # S1
    test_sample_validation
    test_metadata_validation
    test_telemetry_snapshot
    test_attitude_projection
    # S2
    test_rotation_math
    test_deterministic_random
    test_sensor_acquisition
    test_simulated_sensors
    test_sensor_log
    # S3
    test_linear_algebra
    test_sensor_calibration
    test_attitude_estimator
    test_level2_scenarios
    test_offline_pipeline
    # S6
    test_image_contract
    # S7
    test_target_detection
    # S5
    test_battery_monitor
    # S4
    test_imu_mag_drivers
    # S8
    test_visual_inertial
    # S9
    test_robustness)

foreach(test_name IN LISTS SENSING_TESTS)
    add_executable(adcs_sensing_${test_name} ${test_name}.cpp)
    target_link_libraries(adcs_sensing_${test_name} PRIVATE adcs_core)
    target_include_directories(adcs_sensing_${test_name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    sensing_warnings(adcs_sensing_${test_name})
endforeach()

add_test(NAME sensing.validation COMMAND adcs_sensing_test_sample_validation)
add_test(NAME sensing.metadata COMMAND adcs_sensing_test_metadata_validation)
add_test(NAME sensing.snapshot COMMAND adcs_sensing_test_telemetry_snapshot)
add_test(NAME sensing.projection COMMAND adcs_sensing_test_attitude_projection)
add_test(NAME sensing.rotation_math COMMAND adcs_sensing_test_rotation_math)
add_test(NAME sensing.deterministic_random COMMAND adcs_sensing_test_deterministic_random)
add_test(NAME sensing.sensor_acquisition COMMAND adcs_sensing_test_sensor_acquisition)
add_test(NAME sensing.simulated_sensors COMMAND adcs_sensing_test_simulated_sensors)
add_test(NAME sensing.sensor_log COMMAND adcs_sensing_test_sensor_log)
add_test(NAME sensing.linear_algebra COMMAND adcs_sensing_test_linear_algebra)
add_test(NAME sensing.sensor_calibration COMMAND adcs_sensing_test_sensor_calibration)
add_test(NAME sensing.attitude_estimator COMMAND adcs_sensing_test_attitude_estimator)
add_test(NAME sensing.level2_scenarios COMMAND adcs_sensing_test_level2_scenarios)
add_test(NAME sensing.offline_pipeline COMMAND adcs_sensing_test_offline_pipeline)
add_test(NAME sensing.image_contract COMMAND adcs_sensing_test_image_contract)
add_test(NAME sensing.target_detection COMMAND adcs_sensing_test_target_detection)
add_test(NAME sensing.battery_monitor COMMAND adcs_sensing_test_battery_monitor)
add_test(NAME sensing.imu_mag_drivers COMMAND adcs_sensing_test_imu_mag_drivers)
add_test(NAME sensing.visual_inertial COMMAND adcs_sensing_test_visual_inertial)
add_test(NAME sensing.robustness COMMAND adcs_sensing_test_robustness)
# The recorder's line formatter is plain C++: compile it into the host test so
# its output is checked against the host log reader.
target_sources(adcs_sensing_test_imu_mag_drivers PRIVATE
    ${CMAKE_SOURCE_DIR}/Cube_Firmware/components/sensing_drivers/src/diagnostics/raw_log_printer.cpp)
target_include_directories(adcs_sensing_test_imu_mag_drivers PRIVATE
    ${CMAKE_SOURCE_DIR}/Cube_Firmware/components/sensing_drivers/include)

# Each public header must compile on its own (no hidden include-order dependency).
set(SENSING_PUBLIC_HEADERS
    data_types sample_validation attitude_projection telemetry_snapshot
    rotation_math deterministic_random sensor_acquisition simulated_sensors
    small_linear_algebra sensor_calibration attitude_initialization attitude_estimator
    image_frame camera_model synthetic_image
    target_detection visual_observation
    battery_monitor
    i2c_bus mpu6050 lis3mdl
    attitude_history visual_target_tracker)
foreach(header IN LISTS SENSING_PUBLIC_HEADERS)
    add_executable(adcs_sensing_header_${header} header_${header}.cpp)
    target_link_libraries(adcs_sensing_header_${header} PRIVATE adcs_core)
    sensing_warnings(adcs_sensing_header_${header})
    add_test(NAME sensing.header_${header} COMMAND adcs_sensing_header_${header})
endforeach()

# The Sensing headers must stay free of platform/clock/network/JSON/device facilities.
string(REPLACE ";" "," SENSING_HEADER_ARG "${SENSING_PUBLIC_HEADERS}")
add_test(NAME sensing.portable_core_boundary
    COMMAND ${CMAKE_COMMAND}
        -DCORE_INCLUDE_DIR=${CMAKE_SOURCE_DIR}/Cube_Firmware/components/adcs_core/include
        -DSENSING_HEADERS=${SENSING_HEADER_ARG}
        -P ${CMAKE_CURRENT_SOURCE_DIR}/check_portable_core.cmake)

# Host-only command-line tool (simulation, recorded-data replay). Not firmware.
add_executable(sensing_tool tools/sensing_tool.cpp)
target_link_libraries(sensing_tool PRIVATE adcs_core)
target_include_directories(sensing_tool PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
sensing_warnings(sensing_tool)

# Optional cross-language check against the team's Python plant (needs Python 3).
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
    set(SENSING_PLANT_TRUTH ${CMAKE_CURRENT_BINARY_DIR}/plant_short_slews_truth.csv)
    add_test(NAME sensing.plant_truth_generate
        COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_CURRENT_SOURCE_DIR}/tools/plant_truth_log.py
            --repo ${CMAKE_SOURCE_DIR} --scenario short_slews --out ${SENSING_PLANT_TRUTH})
    set_tests_properties(sensing.plant_truth_generate PROPERTIES FIXTURES_SETUP sensing_plant_truth)
    add_test(NAME sensing.plant_frames_check
        COMMAND sensing_tool frames-check truth=${SENSING_PLANT_TRUTH})
    set_tests_properties(sensing.plant_frames_check PROPERTIES FIXTURES_REQUIRED sensing_plant_truth)

    # S3: the documented Level 2 simulation on the team's coupled plant.
    set(SENSING_PLANT_L2 ${CMAKE_CURRENT_BINARY_DIR}/plant_level2_slews_truth.csv)
    set(SENSING_PLANT_STATIC ${CMAKE_CURRENT_BINARY_DIR}/plant_static_truth.csv)
    add_test(NAME sensing.plant_level2_generate
        COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_CURRENT_SOURCE_DIR}/tools/plant_truth_log.py
            --repo ${CMAKE_SOURCE_DIR} --scenario level2_slews --out ${SENSING_PLANT_L2})
    add_test(NAME sensing.plant_static_generate
        COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_CURRENT_SOURCE_DIR}/tools/plant_truth_log.py
            --repo ${CMAKE_SOURCE_DIR} --scenario static --out ${SENSING_PLANT_STATIC})
    set_tests_properties(sensing.plant_level2_generate sensing.plant_static_generate
        PROPERTIES FIXTURES_SETUP sensing_plant_level2)
    add_test(NAME sensing.plant_level2_accuracy COMMAND sensing_tool estimate truth=${SENSING_PLANT_L2} seed=1)
    add_test(NAME sensing.plant_level2_drift_no_mag
        COMMAND sensing_tool estimate truth=${SENSING_PLANT_STATIC} seed=2 mag_off_from_s=5)
    set_tests_properties(sensing.plant_level2_accuracy sensing.plant_level2_drift_no_mag
        PROPERTIES FIXTURES_REQUIRED sensing_plant_level2)
else()
    message(STATUS "Python 3 not found: sensing.plant_* cross-language checks are not registered")
endif()
