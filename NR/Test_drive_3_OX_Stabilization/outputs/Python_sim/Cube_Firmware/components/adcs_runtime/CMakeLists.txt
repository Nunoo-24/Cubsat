set(runtime_sources
    src/transports/connection.cpp src/transports/socket_server.cpp
    src/features/sensing/observation.cpp src/tasks/motor_poll.cpp
    src/features/motor_check/motor_check.cpp
    src/features/motor_check/moteus_motor_check_output.cpp
    src/features/motor_pulse/single_motor_pulse.cpp
    src/features/stabilization/moteus_stabilization_output.cpp
    src/features/stabilization/stabilization_runtime.cpp)
if(COMMAND idf_component_register)
    idf_component_register(SRCS ${runtime_sources} src/esp_runtime.cpp
        src/features/motor_check/motor_check_runtime.cpp
        src/features/motor_pulse/single_motor_pulse_runtime.cpp
        src/features/camera/camera_capture.cpp src/features/battery/low_battery_buzzer.cpp
        src/features/pid/pid_preset_nvs_store.cpp INCLUDE_DIRS include
        REQUIRES adcs_core adcs_tmtc motor_transport sensing_drivers
        PRIV_REQUIRES esp_wifi esp_netif esp_event nvs_flash esp_timer freertos log
            esp_driver_usb_serial_jtag esp_driver_ledc esp_driver_gpio esp32-camera)
    set(runtime_target ${COMPONENT_LIB})
    if(ADCS_RUNTIME_PROFILE_HEADER)
        target_compile_definitions(${runtime_target} PRIVATE ADCS_RUNTIME_PROFILE_HEADER="${ADCS_RUNTIME_PROFILE_HEADER}")
    endif()
else()
    add_library(adcs_runtime STATIC ${runtime_sources})
    target_include_directories(adcs_runtime PUBLIC include)
    target_link_libraries(adcs_runtime PUBLIC adcs_core adcs_tmtc motor_transport)
    if(WIN32)
        target_link_libraries(adcs_runtime PRIVATE ws2_32)
    endif()
    set(runtime_target adcs_runtime)
endif()
set_target_properties(${runtime_target} PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(${runtime_target} PRIVATE -Wall -Wextra -Werror "$<$<COMPILE_LANGUAGE:CXX>:-std=c++17>")
endif()
