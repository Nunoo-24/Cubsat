// adcs-sensor-log v1 lines. See raw_log_printer.hpp.
#include "sensing_drivers/diagnostics/raw_log_printer.hpp"

#include <cinttypes>
#include <cstdio>

namespace sensing_drivers {

namespace {
const char* status_text(adcs::RawReadStatus s) {
    switch (s) {
        case adcs::RawReadStatus::Ok:
            return "OK";
        case adcs::RawReadStatus::NotReady:
            return "NOT_READY";
        case adcs::RawReadStatus::BusError:
            return "BUS_ERROR";
    }
    return "BUS_ERROR";
}
}  // namespace

int format_sensor_log_header(char* buffer, std::size_t size, std::uint32_t epoch, const char* comment) {
    const bool has_comment = comment != nullptr && comment[0] != '\0';
    return std::snprintf(buffer, size,
                         "# adcs-sensor-log v1\n"
                         "# clock_domain=Monotonic epoch=%" PRIu32 " source=Hardware frame=sensor units=SI\n"
                         "%s%s%s"
                         "type,timestamp_us,status,v0,v1,v2,v3,v4,v5\n",
                         epoch, has_comment ? "# " : "", has_comment ? comment : "", has_comment ? "\n" : "");
}

int format_imu_line(char* buffer, std::size_t size, const adcs::RawImuReading& r) {
    if (r.status == adcs::RawReadStatus::Ok) {
        return std::snprintf(buffer, size, "IMU,%" PRIu64 ",OK,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g\n", r.timestamp_us,
                             r.gyro_rad_s.x, r.gyro_rad_s.y, r.gyro_rad_s.z, r.specific_force_m_s2.x,
                             r.specific_force_m_s2.y, r.specific_force_m_s2.z);
    }
    return std::snprintf(buffer, size, "IMU,%" PRIu64 ",%s\n", r.timestamp_us, status_text(r.status));
}

int format_mag_line(char* buffer, std::size_t size, const adcs::RawMagReading& r) {
    if (r.status == adcs::RawReadStatus::Ok) {
        return std::snprintf(buffer, size, "MAG,%" PRIu64 ",OK,%.10g,%.10g,%.10g\n", r.timestamp_us, r.field_T.x,
                             r.field_T.y, r.field_T.z);
    }
    return std::snprintf(buffer, size, "MAG,%" PRIu64 ",%s\n", r.timestamp_us, status_text(r.status));
}

void print_sensor_log_header(std::uint32_t epoch, const char* comment) {
    char line[384];
    const int n = format_sensor_log_header(line, sizeof(line), epoch, comment);
    if (n > 0 && static_cast<std::size_t>(n) < sizeof(line)) {  // never a truncated line
        std::fputs(line, stdout);
    }
}

void print_imu_line(const adcs::RawImuReading& r) {
    char line[256];
    const int n = format_imu_line(line, sizeof(line), r);
    if (n > 0 && static_cast<std::size_t>(n) < sizeof(line)) {  // never a truncated line
        std::fputs(line, stdout);
    }
}

void print_mag_line(const adcs::RawMagReading& r) {
    char line[160];
    const int n = format_mag_line(line, sizeof(line), r);
    if (n > 0 && static_cast<std::size_t>(n) < sizeof(line)) {  // never a truncated line
        std::fputs(line, stdout);
    }
}

}  // namespace sensing_drivers
