include(${CMAKE_CURRENT_LIST_DIR}/sources.cmake)

if(COMMAND idf_component_register)
    idf_component_register(SRCS ${ADCS_CORE_SOURCES} INCLUDE_DIRS "include")
    set(adcs_core_target ${COMPONENT_LIB})
else()
    add_library(adcs_core STATIC ${ADCS_CORE_SOURCES})
    set_target_properties(adcs_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
    target_include_directories(adcs_core PUBLIC include)
    set(adcs_core_target adcs_core)
endif()

# Exact baseline, even when ESP-IDF's own components use a newer standard.
set_target_properties(${adcs_core_target} PROPERTIES
    CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    # IDF appends its own GNU dialect after CMake's standard property. Put the
    # portable baseline at the end of this component's options as well.
    target_compile_options(${adcs_core_target} PRIVATE
        -Wall -Wextra -Wpedantic -Werror "$<$<COMPILE_LANGUAGE:CXX>:-std=c++17>")
elseif(MSVC)
    target_compile_options(${adcs_core_target} PRIVATE /W4 /WX /Zc:__cplusplus)
endif()
