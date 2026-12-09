idf_component_register(SRCS "app_main.cpp" "sensing_compile_check.cpp" INCLUDE_DIRS "."
    PRIV_REQUIRES adcs_core adcs_tmtc esp_app_format esp_system freertos log)
if(ADCS_ENABLE_RUNTIME)
    # Custom CMake options are unavailable in IDF's early requirement scan.
    # The project selects adcs_runtime explicitly; attach its usage requirements
    # after registration without forcing it into the default minimal build.
    idf_component_optional_requires(PRIVATE adcs_runtime)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE ADCS_RUNTIME_ENABLED=1)
endif()
set_target_properties(${COMPONENT_LIB} PROPERTIES
    CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
# Platform headers use GCC extensions (e.g. include_next); strict ISO checks
# apply to the portable core, not ESP-IDF's adapter headers.
target_compile_options(${COMPONENT_LIB} PRIVATE
    -Wall -Wextra -Werror "$<$<COMPILE_LANGUAGE:CXX>:-std=c++17>")
