# Host adapter only. Actual algorithms link the same adcs_core as ESP-IDF.
add_library(adcs_bridge SHARED actuator_bridge.cpp wheel_bridge.cpp attitude_bridge.cpp application_bridge.cpp)
target_include_directories(adcs_bridge PUBLIC include)
target_link_libraries(adcs_bridge PRIVATE adcs_core)
target_compile_definitions(adcs_bridge PRIVATE ADCS_BRIDGE_BUILD)
set_target_properties(adcs_bridge PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES
    CXX_EXTENSIONS NO CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(adcs_bridge PRIVATE -Wall -Wextra -Wpedantic -Werror -fno-exceptions)
elseif(MSVC)
    target_compile_options(adcs_bridge PRIVATE /W4 /WX /Zc:__cplusplus)
endif()
