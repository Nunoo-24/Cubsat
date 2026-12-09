# Sensing raw-data recorder (S4, Sensing-owned). A SEPARATE ESP-IDF project, not
# the cube firmware: it reuses Cube_Firmware/components (adcs_core, sensing_drivers)
# and does not touch the Control-owned Cube_Firmware/main or Cube_Firmware/sdkconfig.defaults.
# Build with the same ESP-IDF 6.1 environment as Docs/firmware/BUILDING.md, e.g.
#   idf.py -C Cube_Firmware/tools/sensing_recorder -B chat_outputs/recorder/build build
cmake_minimum_required(VERSION 3.22)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components")
set(COMPONENTS main)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(sensing_recorder)
