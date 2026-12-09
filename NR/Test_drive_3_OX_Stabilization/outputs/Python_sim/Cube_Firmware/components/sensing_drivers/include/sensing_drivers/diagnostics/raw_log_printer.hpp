#pragma once

// adcs-sensor-log v1 lines for raw readings, so a recording made on the cube
// can be processed offline with sensing_tool (acquire / calibrate-accel /
// calibrate-mag / replay). Format: Docs/firmware/S2_SIMULATED_SENSORS.md.
// Values use 10 significant digits, enough to recover the 16-bit sensor codes
// exactly. The format_* functions are plain C++ (host-testable); the print_*
// functions write to stdout (USB serial on the cube).

#include <cstddef>
#include <cstdint>

#include "adcs/sensor_acquisition.hpp"

namespace sensing_drivers {

// Each returns the number of characters written (as snprintf), excluding the
// terminating zero; the line ends with '\n'.
int format_sensor_log_header(char* buffer, std::size_t size, std::uint32_t epoch, const char* comment);
int format_imu_line(char* buffer, std::size_t size, const adcs::RawImuReading& r);
int format_mag_line(char* buffer, std::size_t size, const adcs::RawMagReading& r);

// Magic line, metadata (Monotonic clock of this boot, source Hardware) and the
// column header. `comment` is one free-text line (no newline), may be empty.
void print_sensor_log_header(std::uint32_t epoch, const char* comment);
void print_imu_line(const adcs::RawImuReading& r);
void print_mag_line(const adcs::RawMagReading& r);

}  // namespace sensing_drivers
