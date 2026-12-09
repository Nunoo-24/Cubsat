# Verifies the Sensing portable-core boundary: the Sensing public headers must not
# include platform, clock, network, JSON, threading or I/O facilities.
# Usage: cmake -DCORE_INCLUDE_DIR=<dir containing adcs/> [-DSENSING_HEADERS=a,b,c]
#              -P check_portable_core.cmake
if(NOT CORE_INCLUDE_DIR)
    message(FATAL_ERROR "CORE_INCLUDE_DIR is required")
endif()

if(SENSING_HEADERS)
    string(REPLACE "," ";" S1_HEADERS "${SENSING_HEADERS}")
else()
    set(S1_HEADERS data_types sample_validation attitude_projection telemetry_snapshot)
endif()
set(FORBIDDEN_INCLUDES
    "esp_" "freertos" "driver/" "soc/" "hal/" "nvs" "lwip" "sys/" "netinet/" "arpa/" "unistd"
    "winsock" "windows" "chrono" "ctime" "time\\.h" "thread" "mutex" "atomic" "iostream" "fstream"
    "cstdio" "stdio\\.h" "cstdlib" "stdlib\\.h" "new" "memory" "vector" "string" "map" "nlohmann"
    "cJSON" "json")
set(FORBIDDEN_CALLS "malloc *\\(" "printf *\\(" "clock_gettime" "gettimeofday" "esp_timer" "vTask")

set(failed FALSE)
foreach(h IN LISTS S1_HEADERS)
    set(path "${CORE_INCLUDE_DIR}/adcs/${h}.hpp")
    if(NOT EXISTS "${path}")
        message(SEND_ERROR "missing Sensing header: ${path}")
        set(failed TRUE)
        continue()
    endif()
    file(STRINGS "${path}" lines)
    foreach(line IN LISTS lines)
        if(line MATCHES "^[ \t]*#[ \t]*include[ \t]*[<\"]([^>\"]+)[>\"]")
            set(inc "${CMAKE_MATCH_1}")
            if(inc MATCHES "^adcs/")
                continue()
            endif()
            foreach(bad IN LISTS FORBIDDEN_INCLUDES)
                if(inc MATCHES "^${bad}")
                    message(SEND_ERROR "${h}.hpp includes forbidden header <${inc}>")
                    set(failed TRUE)
                endif()
            endforeach()
        else()
            foreach(call IN LISTS FORBIDDEN_CALLS)
                if(line MATCHES "${call}")
                    message(SEND_ERROR "${h}.hpp uses forbidden call matching '${call}': ${line}")
                    set(failed TRUE)
                endif()
            endforeach()
        endif()
    endforeach()
endforeach()

if(failed)
    message(FATAL_ERROR "Sensing portable-core boundary check failed")
endif()
list(LENGTH S1_HEADERS header_count)
message(STATUS "PASS: ${header_count} Sensing headers use only portable includes")
