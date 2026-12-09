idf_component_register(SRCS "recorder_main.cpp" INCLUDE_DIRS "."
    PRIV_REQUIRES adcs_core sensing_drivers motor_transport esp_timer freertos esp_driver_ledc esp32-camera)
set_target_properties(${COMPONENT_LIB} PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror "$<$<COMPILE_LANGUAGE:CXX>:-std=c++17>")
