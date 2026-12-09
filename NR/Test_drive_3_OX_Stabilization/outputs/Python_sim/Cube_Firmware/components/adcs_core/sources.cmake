# Control owns this explicit list, shared by native and ESP-IDF builds.
# Register S1 .cpp files here only after receiving the author's actual source list.
set(ADCS_CORE_SOURCES
    src/startup_status.cpp
    src/sensing_consumer.cpp
    src/actuator.cpp
    src/wheel_speed_control.cpp
    src/body_control.cpp
    src/estimation_pipeline.cpp
    src/control_application.cpp
)
