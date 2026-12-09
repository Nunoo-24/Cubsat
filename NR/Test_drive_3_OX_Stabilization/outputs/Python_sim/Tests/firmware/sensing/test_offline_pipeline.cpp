// S3 offline pipeline (host support used by sensing_tool): calibration file
// round trip and strictness, then the complete recorded-data path:
// six face logs -> accelerometer calibration, tumble log -> magnetometer
// calibration, file write/read, replay of a manoeuvre log -> attitude.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "adcs/attitude_estimator.hpp"
#include "adcs/deterministic_random.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sensor_calibration.hpp"
#include "adcs/simulated_sensors.hpp"
#include "check.hpp"
#include "support/kinematic_trajectory.hpp"
#include "support/offline_pipeline.hpp"
#include "support/sensor_simulation.hpp"

using namespace adcs;
using namespace sensing_support;

namespace {

void test_calibration_file_round_trip() {
    CalibrationFile c;
    c.imu.gyro_bias_rad_s = {1e-3, -2e-3, 3.0000000000000004e-3};
    c.imu.accel_bias_m_s2 = {0.1, -0.2, 0.3};
    c.imu.accel_correction = Matrix3::diagonal({1.01, 0.99, 1.0 / 3.0});
    c.imu.accel_correction.m[0][2] = 0.012;
    c.mag.hard_iron_T = {1e-5, -2e-5, 3e-5};
    c.mag.soft_iron_correction.m[1][0] = -0.03;
    c.imu_mount_rotation_vector = {0.0, 0.0, kPi / 2.0};
    c.mag_mount_rotation_vector = {kPi, 0.0, 0.0};
    const std::string path = "sensing_test_cal.txt";
    CHECK(write_calibration_file(path, c, "unit test"));
    CalibrationFile back;
    std::string error;
    CHECK(read_calibration_file(path, back, error));
    CHECK(back.imu.valid && back.mag.valid);
    CHECK(back.imu.gyro_bias_rad_s.z == 3.0000000000000004e-3);
    CHECK(back.imu.accel_correction.m[2][2] == 1.0 / 3.0 && back.imu.accel_correction.m[0][2] == 0.012);
    CHECK(back.mag.soft_iron_correction.m[1][0] == -0.03 && back.mag.hard_iron_T.y == -2e-5);
    CHECK(back.imu_mount_rotation_vector.z == kPi / 2.0 && back.mag_mount_rotation_vector.x == kPi);
    std::remove(path.c_str());

    // Strictness: every key exactly once, no unknown keys, numbers only.
    const std::string all =
        "# adcs-calibration v1\n"
        "imu_mount_rotation_vector_rad=0,0,0\nmag_mount_rotation_vector_rad=0,0,0\ngyro_bias_rad_s=0,0,0\n"
        "gyro_correction=1,0,0,0,1,0,0,0,1\naccel_bias_m_s2=0,0,0\naccel_correction=1,0,0,0,1,0,0,0,1\n"
        "mag_hard_iron_T=0,0,0\nmag_soft_iron_correction=1,0,0,0,1,0,0,0,1\n";
    const std::string variants[] = {
        all,                                        // valid
        all + "gyro_bias_rad_s=0,0,0\n",            // repeated
        all + "extra=1\n",                          // unknown key
        "# adcs-calibration v2\n",                  // wrong version
        all.substr(0, all.find("mag_hard")),        // missing keys
    };
    for (std::size_t i = 0; i < 5; ++i) {
        std::ofstream(path) << variants[i];
        CalibrationFile r;
        CHECK(read_calibration_file(path, r, error) == (i == 0));
        std::remove(path.c_str());
    }
    std::string bad = all;
    bad.replace(bad.find("accel_bias_m_s2=0,0,0"), 21, "accel_bias_m_s2=0,x,0");
    std::ofstream(path) << bad;
    CalibrationFile r;
    CHECK(!read_calibration_file(path, r, error));
    std::remove(path.c_str());
}

// Six static faces, a tumble for the magnetometer and a manoeuvre, all with
// the SAME simulated sensors (datasheet errors) and declared mountings.
void test_recorded_data_path() {
    DeterministicRandom draw(77);
    SensorSimulationConfig base;
    base.imu = mpu6050_datasheet_imu_config(draw, 44.0, 44.0);
    base.mag = lis3mdl_datasheet_mag_config(draw, example_field_world_T());
    const Vector3 imu_mount_rv{0.0, 0.0, kPi / 2.0};
    const Vector3 mag_mount_rv{kPi, 0.0, 0.0};
    base.imu.sensor_to_body = quaternion_from_rotation_vector(imu_mount_rv);
    base.mag.sensor_to_body = quaternion_from_rotation_vector(mag_mount_rv);
    base.meta = {ClockDomain::Monotonic, 0, DataSource::Hardware};  // as a recorder on the cube would write
    auto schedules = [&](SensorSimulationConfig& c, std::uint64_t end_us) {
        c.imu_schedule.start_us = 5000;
        c.imu_schedule.period_us = 5000;
        c.imu_schedule.end_us = end_us;
        c.mag_schedule.start_us = 12500;
        c.mag_schedule.period_us = 12500;
        c.mag_schedule.end_us = end_us;
    };
    const Quaternion faces[6] = {quaternion_from_euler(0, -kPi / 2, 0), quaternion_from_euler(0, kPi / 2, 0),
                                 quaternion_from_euler(kPi / 2, 0, 0),  quaternion_from_euler(-kPi / 2, 0, 0),
                                 Quaternion::identity(),                quaternion_from_euler(kPi, 0, 0)};
    CalibrationFile cal;
    cal.imu_mount_rotation_vector = imu_mount_rv;
    cal.mag_mount_rotation_vector = mag_mount_rv;
    SixPositionInput six;
    for (std::size_t f = 0; f < 6; ++f) {
        SensorSimulationConfig c = base;
        c.seed = 100 + f;
        c.include_mag = false;
        schedules(c, 3000000);
        const SensorLog log = simulate_sensors(c, [&](std::uint64_t t, SensorTruth& out) {
            out = SensorTruth{};
            out.timestamp_us = t;
            out.body_to_world = faces[f];
            return true;
        });
        // Through the file format, as with real recordings.
        const std::string path = "sensing_test_face.csv";
        CHECK(write_sensor_log(path, log));
        SensorLog back;
        std::string error;
        CHECK(read_sensor_log(path, back, error));
        std::remove(path.c_str());
        const FaceAverage avg = average_face(back, cal.imu_mount_rotation_vector);
        CHECK(avg.accel.count() > 500);
        six.mean_m_s2[f] = avg.accel.mean();
        six.present[f] = true;
    }
    SixPositionReport rep;
    CHECK(calibrate_accel_six_position(six, kStandardGravity, cal.imu, rep));
    CHECK(rep.max_gravity_error_m_s2 < 0.01);

    // Magnetometer tumble: slow rotations about changing axes for 60 s.
    PiecewiseRotation tumble;
    const Vector3 axes[] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0.577, 0.577, 0.577}, {-0.707, 0, 0.707}, {0, 0.6, -0.8}};
    for (int k = 0; k < 6; ++k) {
        tumble.add({10.0, axes[k], 0.7, 0.0});
    }
    SensorSimulationConfig tc = base;
    tc.seed = 200;
    schedules(tc, static_cast<std::uint64_t>(tumble.duration_s() * 1e6));
    const SensorLog tumble_log = simulate_sensors(tc, [&](std::uint64_t t, SensorTruth& out) {
        out = tumble.at_us(t);
        return true;
    });
    const std::vector<Vector3> field = collect_field(tumble_log, cal.mag_mount_rotation_vector);
    CHECK(field.size() > 4000);
    EllipsoidFitConfig fc;
    fc.target_radius = norm(example_field_world_T());
    EllipsoidFitResult fit;
    CHECK(fit_ellipsoid(field.data(), field.size(), fc, fit));
    std::printf("tumble fit: rms %.4f coverage %.3f\n", fit.residual_rms_relative, fit.coverage);
    cal.mag = mag_calibration_from_fit(fit);
    CHECK(cal.mag.valid);

    const std::string cal_path = "sensing_test_cal2.txt";
    CHECK(write_calibration_file(cal_path, cal, "test"));
    CalibrationFile loaded;
    std::string error;
    CHECK(read_calibration_file(cal_path, loaded, error));
    std::remove(cal_path.c_str());

    // Manoeuvre replay.
    PiecewiseRotation man(quaternion_from_euler(0.03, 0.02, -0.5));
    man.rest(4.0).slew({0, 0, 1}, 1.0, 0.25, 0.5).rest(3.0).slew({0, 1, 0}, -0.4, 0.25, 0.5).rest(3.0);
    SensorSimulationConfig mc = base;
    mc.seed = 300;
    schedules(mc, static_cast<std::uint64_t>(man.duration_s() * 1e6));
    const SensorLog man_log = simulate_sensors(mc, [&](std::uint64_t t, SensorTruth& out) {
        out = man.at_us(t);
        return true;
    });
    const AttitudeEstimatorConfig ec = mpu6050_lis3mdl_starting_config(ClockDomain::Monotonic, 0);
    EstimatorDiagnostics d;
    const std::vector<ReplayRow> rows = replay(man_log, loaded, ec, 5000, 12500, &d);
    CHECK(!rows.empty());
    double worst = 0.0;
    std::uint32_t valid = 0;
    bool aligned = false;
    Quaternion alignment = Quaternion::identity();
    for (const ReplayRow& r : rows) {
        if (r.validity != SampleValidity::Valid) {
            continue;
        }
        ++valid;
        const Quaternion q_t = man.at_us(r.t_us).body_to_world;
        if (!aligned) {
            alignment = quaternion_from_rotation_vector({0, 0, -euler_from_quaternion(q_t).yaw_rad});
            aligned = true;
        }
        worst = std::fmax(worst, rotation_angle_between(r.q, multiply(alignment, q_t)));
    }
    std::printf("replay: %u valid estimates, worst error %.3f deg\n", valid, worst / kDegToRad);
    CHECK(valid > 2000);
    CHECK(worst < 2.0 * kDegToRad);
    const std::string out_path = "sensing_test_replay.csv";
    CHECK(write_replay_csv(out_path, rows));
    std::ifstream in(out_path);
    std::string header;
    CHECK(std::getline(in, header) && header.rfind("timestamp_us,validity,qw", 0) == 0);
    in.close();
    std::remove(out_path.c_str());
}
}  // namespace

int main() {
    test_calibration_file_round_trip();
    test_recorded_data_path();
    return finish("sensing.offline_pipeline");
}
