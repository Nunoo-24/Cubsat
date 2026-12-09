# Sensing-owned ESP-IDF adapters (hardware boundary). They turn device data into
# the portable adcs_core types and contain no algorithm.
#
# NOT built by the host CMake (the root CMakeLists only adds adcs_core), and with
# the firmware's MINIMAL_BUILD it is compiled only once a component requires it.
# To use it, the Control owner adds `sensing_drivers` to the REQUIRES/PRIV_REQUIRES
# of Cube_Firmware/main (a Control-owned file).
idf_component_register(
    SRCS "src/battery/battery_adc.cpp" "src/bus/esp_i2c_bus.cpp" "src/diagnostics/raw_log_printer.cpp"
    INCLUDE_DIRS "include"
    REQUIRES adcs_core esp_adc esp_driver_i2c
    PRIV_REQUIRES esp_timer freertos)

set_target_properties(${COMPONENT_LIB} PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
# ESP-IDF headers use GCC extensions; strict ISO checks apply to adcs_core.
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror "$<$<COMPILE_LANGUAGE:CXX>:-std=c++17>")
