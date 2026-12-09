// S2 recorded-data formats (host-only support): exact round trip, strict
// rejection of malformed files and truth interpolation.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <string>

#include "adcs/rotation_math.hpp"
#include "check.hpp"
#include "support/sensor_log.hpp"

using namespace adcs;
using namespace sensing_support;

namespace {
std::string temp_path(const char* name) { return std::string("sensing_test_") + name + ".csv"; }

void write_text(const std::string& path, const std::string& text) {
    std::ofstream out(path);
    out << text;
}

void test_sensor_log_round_trip() {
    SensorLog log;
    log.meta = {ClockDomain::Monotonic, 7, DataSource::Hardware};
    SensorRecord a;
    a.kind = RecordKind::Imu;
    a.imu = {1000, RawReadStatus::Ok, {0.1, -1e-17, 3.0000000000000004}, {1.0 / 3.0, -9.80665, 1e300}};
    SensorRecord b;
    b.kind = RecordKind::Mag;
    b.mag = {1250, RawReadStatus::Ok, {2.5e-5, -1.0e-6, 4.0e-5}};
    SensorRecord c;
    c.kind = RecordKind::Imu;
    c.imu = {6000, RawReadStatus::BusError, {}, {}};
    SensorRecord d;
    d.kind = RecordKind::Mag;
    d.mag = {13750, RawReadStatus::NotReady, {}};
    log.records = {a, b, c, d};
    const std::string path = temp_path("roundtrip");
    CHECK(write_sensor_log(path, log, "unit test"));
    SensorLog back;
    std::string error;
    CHECK(read_sensor_log(path, back, error));
    CHECK(back.meta.clock_domain == ClockDomain::Monotonic && back.meta.epoch == 7 &&
          back.meta.source == DataSource::Hardware);
    CHECK(back.records.size() == 4);
    if (back.records.size() == 4) {
        CHECK(back.records[0].kind == RecordKind::Imu && back.records[0].imu.timestamp_us == 1000);
        CHECK(back.records[0].imu.gyro_rad_s.y == -1e-17);  // exact
        CHECK(back.records[0].imu.gyro_rad_s.z == 3.0000000000000004);
        CHECK(back.records[0].imu.specific_force_m_s2.x == 1.0 / 3.0);
        CHECK(back.records[0].imu.specific_force_m_s2.z == 1e300);
        CHECK(back.records[1].kind == RecordKind::Mag && back.records[1].mag.field_T.z == 4.0e-5);
        CHECK(back.records[2].imu.status == RawReadStatus::BusError);
        CHECK(back.records[3].mag.status == RawReadStatus::NotReady && back.records[3].mag.timestamp_us == 13750);
    }
    std::remove(path.c_str());
}

void test_sensor_log_rejects_malformed() {
    const std::string head =
        "# adcs-sensor-log v1\n# clock_domain=Simulation epoch=0 source=Simulated\ntype,timestamp_us,status,v0,v1,v2,v3,v4,v5\n";
    const char* bad[] = {
        "# adcs-sensor-log v2\n",
        "# adcs-sensor-log v1\n# clock_domain=Simulation epoch=0\ntype,timestamp_us,status,v0,v1,v2,v3,v4,v5\n",
        "# adcs-sensor-log v1\n# clock_domain=Wall epoch=0 source=Simulated\n",
        "# adcs-sensor-log v1\n# clock_domain=Simulation epoch=0 source=Fixture\n",
        "# adcs-sensor-log v1\n# clock_domain=Simulation epoch=-1 source=Simulated\n",
        "# adcs-sensor-log v1\n# clock_domain=Simulation epoch=0 source=Simulated\ntype,t\n",
    };
    for (const char* text : bad) {
        const std::string path = temp_path("bad");
        write_text(path, text);
        SensorLog log;
        std::string error;
        CHECK(!read_sensor_log(path, log, error));
        CHECK(!error.empty());
        std::remove(path.c_str());
    }
    const char* bad_rows[] = {
        "IMU,1000,OK,1,2,3,4,5\n",          // missing value
        "IMU,1000,OK,1,2,3,4,5,nan\n",      // non-finite
        "IMU,1000,OK,1,2,3,4,5,x\n",        // not a number
        "IMU,-5,OK,1,2,3,4,5,6\n",          // negative time
        "IMU,1000,FINE,1,2,3,4,5,6\n",      // unknown status
        "GPS,1000,OK,1,2,3\n",              // unknown type
        "MAG,1000,OK,1,2\n",                // missing value
    };
    for (const char* row : bad_rows) {
        const std::string path = temp_path("badrow");
        write_text(path, head + row);
        SensorLog log;
        std::string error;
        CHECK(!read_sensor_log(path, log, error));
        std::remove(path.c_str());
    }
    // Windows line endings are accepted.
    const std::string path = temp_path("crlf");
    write_text(path,
               "# adcs-sensor-log v1\r\n# clock_domain=Simulation epoch=0 source=Simulated\r\n"
               "type,timestamp_us,status,v0,v1,v2,v3,v4,v5\r\nMAG,5,OK,1,2,3\r\n");
    SensorLog log;
    std::string error;
    CHECK(read_sensor_log(path, log, error) && log.records.size() == 1);
    std::remove(path.c_str());
}

void test_truth_log_and_interpolation() {
    const Quaternion q0 = Quaternion::identity();
    const Quaternion q1 = quaternion_from_rotation_vector({0.0, 0.0, 0.2});
    std::string text =
        "# adcs-truth-log v1\n# clock_domain=Simulation epoch=0 source=Simulated\n# unit test truth\n"
        "timestamp_us,qw,qx,qy,qz,wx,wy,wz,up_body_x,up_body_y,up_body_z\n";
    text += "0," + format_double(q0.w) + ",0,0,0,0,0,0.1,0,0,1\n";
    text += "1000000," + format_double(q1.w) + ",0,0," + format_double(q1.z) + ",0,0,0.3,0,0,1\n";
    const std::string path = temp_path("truth");
    write_text(path, text);
    TruthLog log;
    std::string error;
    CHECK(read_truth_log(path, log, error));
    CHECK(log.description == "unit test truth");
    SensorTruth t;
    CHECK(truth_at(log, 500000, t));
    CHECK(rotation_angle_between(t.body_to_world, quaternion_from_rotation_vector({0, 0, 0.1})) <= 1e-12);
    CHECK(std::fabs(t.body_rate_rad_s.z - 0.2) <= 1e-12);
    CHECK(std::fabs(t.body_angular_accel_rad_s2.z - 0.2) <= 1e-12);
    CHECK(truth_at(log, 0, t) && truth_at(log, 1000000, t));
    CHECK(rotation_angle_between(t.body_to_world, q1) <= 1e-12);
    CHECK(!truth_at(log, 1000001, t));
    std::remove(path.c_str());

    // Non-increasing timestamps and non-unit quaternions are rejected.
    const std::string header =
        "# adcs-truth-log v1\n# clock_domain=Simulation epoch=0 source=Simulated\n"
        "timestamp_us,qw,qx,qy,qz,wx,wy,wz,up_body_x,up_body_y,up_body_z\n";
    const char* bad[] = {"5,1,0,0,0,0,0,0,0,0,1\n5,1,0,0,0,0,0,0,0,0,1\n",
                         "5,1,0,0,0,0,0,0,0,0,1\n6,0.5,0,0,0,0,0,0,0,0,1\n",
                         "5,1,0,0,0,0,0,0,0,0,1\n"};
    for (const char* rows : bad) {
        write_text(path, header + rows);
        TruthLog b;
        CHECK(!read_truth_log(path, b, error));
        std::remove(path.c_str());
    }
}
}  // namespace

int main() {
    test_sensor_log_round_trip();
    test_sensor_log_rejects_malformed();
    test_truth_log_and_interpolation();
    return finish("sensing.sensor_log");
}
