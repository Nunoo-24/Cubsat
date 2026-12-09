// HOST-ONLY Sensing command-line tool (S2, S3). Not firmware.
//
// S2 (simulation and raw logs):
//   sensing_tool frames-check truth=<truth.csv>
//       Cross-language frame/sign check: the Python plant wrote world +Z in body
//       axes; this recomputes it with adcs::rotate_inverse and compares.
//   sensing_tool simulate truth=<truth.csv> out=<sensors.csv> [profile=ideal|datasheet]
//       [seed=N] [imu_period_us=5000] [mag_period_us=12500] [jitter_us=0]
//       [drop=0] [bus_error=0] [duplicate=0] [gyro_bw_hz=44] [accel_bw_hz=44]
//       Generates a raw adcs-sensor-log v1 from simulation truth.
//   sensing_tool acquire sensors=<sensors.csv> [imu_period_us=5000] [mag_period_us=12500]
//       Runs the acquisition stage over a raw log (simulated or recorded) and
//       prints its counters.
//
// S3 (calibration and estimation):
//   sensing_tool estimate truth=<truth.csv> [seed=1] [mag_off_from_s=<s>] [out=<errors.csv>]
//       [max_error_deg=2] [max_drift_deg_per_min=2]
//       Documented Level 2 SIMULATION: datasheet sensor errors, simulated
//       calibration, acquisition -> calibration -> estimator, compared with the
//       truth file. Exit 1 when a criterion fails.
//   sensing_tool calibrate-accel xup=<log> xdown=<log> yup=<log> ydown=<log> zup=<log> zdown=<log>
//       out=<cal.txt> [cal=<existing cal.txt>]
//   sensing_tool calibrate-mag sensors=<log> out=<cal.txt> [cal=<existing cal.txt>] [field_uT=<magnitude>]
//   sensing_tool replay sensors=<log> cal=<cal.txt> out=<attitude.csv> [imu_period_us=5000]
//       [mag_period_us=12500] [no_mag=1]
//       Offline processing of recorded raw logs with the portable core.
//
// S7 (images, binary PGM P5 8-bit):
//   sensing_tool render out=<file.pgm> [width=320] [height=240] [hfov_deg=60] [az_deg=0] [el_deg=0]
//       [radius_deg=1] [background=200] [target=20] [noise=0] [seed=1]
//       Synthetic camera frame of the dot at azimuth/elevation (body frame, identity attitude).
//   sensing_tool detect image=<file.pgm> [hfov_deg=60] [set_u=<px> set_v=<px>]
//       Runs the portable detector on a stored frame (synthetic or recorded) and
//       prints the centroid and the angular errors (boresight or pixel set-point).
//       The pinhole from hfov_deg is an ASSUMPTION until the camera is calibrated.
//
// Exit code 0 = success / check passed, 1 = check failed, 2 = usage or I/O error.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "adcs/rotation_math.hpp"
#include "adcs/sensor_acquisition.hpp"
#include "adcs/simulated_sensors.hpp"
#include "adcs/attitude_estimator.hpp"
#include "adcs/sensor_calibration.hpp"
#include "support/estimation_scenario.hpp"
#include "adcs/camera_model.hpp"
#include "adcs/synthetic_image.hpp"
#include "adcs/target_detection.hpp"
#include "adcs/visual_observation.hpp"
#include "support/offline_pipeline.hpp"
#include "support/pgm_image.hpp"
#include "support/sensor_log.hpp"
#include "support/sensor_simulation.hpp"
#include "tool_args.hpp"

using namespace sensing_support;

namespace {

int frames_check(const ToolArgs& args) {
    TruthLog truth;
    std::string error;
    if (!read_truth_log(args.get("truth"), truth, error)) {
        std::fprintf(stderr, "error: %s\n", error.c_str());
        return 2;
    }
    double max_error = 0.0;
    for (const TruthRow& r : truth.rows) {
        const adcs::Vector3 up = adcs::rotate_inverse(r.body_to_world, {0.0, 0.0, 1.0});
        max_error = std::fmax(max_error, adcs::norm(adcs::sub(up, r.check_up_body)));
    }
    const bool pass = max_error <= 1e-12;
    std::printf("frames-check: %zu rows, max |up_body(C++) - up_body(Python)| = %.3e -> %s\n", truth.rows.size(),
                max_error, pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}

int simulate(const ToolArgs& args) {
    TruthLog truth;
    std::string error;
    if (!read_truth_log(args.get("truth"), truth, error)) {
        std::fprintf(stderr, "error: %s\n", error.c_str());
        return 2;
    }
    const std::string profile = args.get("profile", "ideal");
    const std::uint64_t seed = args.get_u64("seed", 1);
    SensorSimulationConfig cfg;
    cfg.seed = seed;
    cfg.meta = truth.meta;
    const adcs::Vector3 field = adcs::example_field_world_T();
    if (profile == "ideal") {
        cfg.imu = adcs::ideal_imu_config();
        cfg.mag = adcs::ideal_mag_config(field);
    } else if (profile == "datasheet") {
        adcs::DeterministicRandom draw(derived_seed(seed, 10));
        cfg.imu = adcs::mpu6050_datasheet_imu_config(draw, args.get_double("gyro_bw_hz", 44.0),
                                                     args.get_double("accel_bw_hz", 44.0));
        cfg.mag = adcs::lis3mdl_datasheet_mag_config(draw, field);
    } else {
        std::fprintf(stderr, "error: unknown profile %s\n", profile.c_str());
        return 2;
    }
    const std::uint64_t first = truth.rows.front().timestamp_us;
    const std::uint64_t last = truth.rows.back().timestamp_us;
    const std::uint64_t jitter = args.get_u64("jitter_us", 0);
    auto schedule = [&](std::uint64_t period) {
        adcs::SampleScheduleConfig s;
        s.period_us = period;
        s.start_us = first + period;  // leaves room for jitter
        s.end_us = last;
        s.jitter_us = jitter;
        s.drop_probability = args.get_double("drop", 0.0);
        s.bus_error_probability = args.get_double("bus_error", 0.0);
        s.duplicate_probability = args.get_double("duplicate", 0.0);
        return s;
    };
    cfg.imu_schedule = schedule(args.get_u64("imu_period_us", 5000));
    cfg.mag_schedule = schedule(args.get_u64("mag_period_us", 12500));
    if (!adcs::schedule_config_ok(cfg.imu_schedule) || !adcs::schedule_config_ok(cfg.mag_schedule)) {
        std::fprintf(stderr, "error: invalid schedule (period > 0, 2*jitter < period, probabilities in [0,1])\n");
        return 2;
    }
    const SensorLog log = simulate_sensors(cfg, [&](std::uint64_t t, adcs::SensorTruth& out) {
        return truth_at(truth, t, out);
    });
    const std::string comment = "simulated profile=" + profile + " seed=" + std::to_string(seed) +
                                " truth=" + (truth.description.empty() ? std::string("?") : truth.description);
    if (!write_sensor_log(args.get("out"), log, comment)) {
        std::fprintf(stderr, "error: cannot write %s\n", args.get("out").c_str());
        return 2;
    }
    std::printf("simulate: %zu raw records written to %s\n", log.records.size(), args.get("out").c_str());
    return 0;
}

void print_counters(const char* name, const adcs::AcquisitionCounters& c) {
    std::printf(
        "%s: accepted=%u not_ready=%u bus_errors=%u non_finite=%u saturated=%u duplicates=%u out_of_order=%u "
        "gaps=%u missing_estimate=%u\n",
        name, c.accepted, c.not_ready, c.bus_errors, c.non_finite, c.saturated, c.duplicates, c.out_of_order, c.gaps,
        c.missing_estimate);
}

int acquire(const ToolArgs& args) {
    SensorLog log;
    std::string error;
    if (!read_sensor_log(args.get("sensors"), log, error)) {
        std::fprintf(stderr, "error: %s\n", error.c_str());
        return 2;
    }
    adcs::ImuAcquisitionConfig imu_cfg;
    imu_cfg.timing = {log.meta.source, log.meta.clock_domain, log.meta.epoch, args.get_u64("imu_period_us", 5000), 0};
    adcs::MagAcquisitionConfig mag_cfg;
    mag_cfg.timing = {log.meta.source, log.meta.clock_domain, log.meta.epoch, args.get_u64("mag_period_us", 12500), 0};
    adcs::ImuAcquisition imu(imu_cfg);
    adcs::MagAcquisition mag(mag_cfg);
    if (!imu.configured() || !mag.configured()) {
        std::fprintf(stderr, "error: acquisition configuration rejected\n");
        return 2;
    }
    for (const SensorRecord& r : log.records) {
        if (r.kind == RecordKind::Imu) {
            (void)imu.process(r.imu);
        } else {
            (void)mag.process(r.mag);
        }
    }
    print_counters("imu", imu.counters());
    print_counters("mag", mag.counters());
    return 0;
}

int estimate(const ToolArgs& args) {
    TruthLog truth;
    std::string error;
    if (!read_truth_log(args.get("truth"), truth, error)) {
        std::fprintf(stderr, "error: %s\n", error.c_str());
        return 2;
    }
    const std::uint64_t seed = args.get_u64("seed", 1);
    const std::uint64_t first = truth.rows.front().timestamp_us;
    const std::uint64_t last = truth.rows.back().timestamp_us;
    Level2Setup s = make_level2_setup(seed, first, last);
    if (!s.calibration.ok) {
        std::fprintf(stderr, "error: simulated calibration failed\n");
        return 1;
    }
    s.run.evaluation_start_us = first + 4000000;
    const bool mag_off = args.has("mag_off_from_s");
    if (mag_off) {
        s.run.mag_off_from_us = first + static_cast<std::uint64_t>(args.get_double("mag_off_from_s", 0.0) * 1e6);
    }
    auto source = [&](std::uint64_t t, adcs::SensorTruth& out) { return truth_at(truth, t, out); };
    const SensorLog log = simulate_sensors(s.sim, source);
    const EstimationRunResult r = run_estimation(s.run, log, source, args.has("out"));
    if (args.has("out")) {
        std::ofstream out(args.get("out"));
        out << "timestamp_us,valid,total_deg,tilt_deg,heading_deg,sigma_deg\n";
        for (const ErrorRow& row : r.rows) {
            out << row.t_us << ',' << (row.valid ? 1 : 0) << ',' << format_double(row.total_deg) << ','
                << format_double(row.tilt_deg) << ',' << format_double(row.heading_deg) << ','
                << format_double(row.sigma_deg) << '\n';
        }
    }
    std::printf("estimate: seed=%llu truth=%s\n", static_cast<unsigned long long>(seed), truth.description.c_str());
    std::printf("  calibration: six-position consistency %.4f m/s^2, max gravity error %.4f m/s^2; ellipsoid rms %.4f, "
                "coverage %.3f\n",
                s.calibration.six.bias_consistency_m_s2, s.calibration.six.max_gravity_error_m_s2,
                s.calibration.fit.residual_rms_relative, s.calibration.fit.coverage);
    std::printf("  evaluated %u samples (from t=%.1f s): max %.3f deg, rms %.3f deg, max tilt %.3f deg, max heading "
                "%.3f deg, Invalid outputs %u\n",
                r.evaluated, static_cast<double>(s.run.evaluation_start_us - first) * 1e-6, r.max_total_deg,
                r.rms_total_deg, r.max_tilt_deg, r.max_heading_deg, r.invalid_after_start);
    std::printf("  updates: accel %u (rejected rate %u, magnitude %u, gate %u), mag %u (rejected gate %u), "
                "reinitializations %u\n",
                r.diagnostics.accel_updates, r.diagnostics.accel_rejected_rate,
                r.diagnostics.accel_rejected_magnitude, r.diagnostics.accel_rejected_gate, r.diagnostics.mag_updates,
                r.diagnostics.mag_rejected_gate, r.diagnostics.reinitializations);
    bool pass = r.initialized && r.evaluated > 0;
    if (mag_off) {
        std::printf("  magnetometer withheld from t=%.1f s: heading drift %.3f deg/min\n",
                    args.get_double("mag_off_from_s", 0.0), r.heading_drift_deg_per_min);
        pass = pass && std::fabs(r.heading_drift_deg_per_min) < args.get_double("max_drift_deg_per_min", 2.0);
    } else {
        pass = pass && r.max_total_deg < args.get_double("max_error_deg", 2.0) && r.invalid_after_start == 0;
    }
    std::printf("  -> %s (simulation only, hypothetical parameters)\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}

bool load_cal_or_identity(const ToolArgs& args, CalibrationFile& cal) {
    if (!args.has("cal")) {
        return true;
    }
    std::string error;
    if (!read_calibration_file(args.get("cal"), cal, error)) {
        std::fprintf(stderr, "error: %s\n", error.c_str());
        return false;
    }
    return true;
}

int calibrate_accel(const ToolArgs& args) {
    CalibrationFile cal;
    if (!load_cal_or_identity(args, cal)) {
        return 2;
    }
    const char* keys[6] = {"xup", "xdown", "yup", "ydown", "zup", "zdown"};
    adcs::SixPositionInput in;
    for (std::size_t i = 0; i < 6; ++i) {
        SensorLog log;
        std::string error;
        if (!read_sensor_log(args.get(keys[i]), log, error)) {
            std::fprintf(stderr, "error: %s: %s\n", keys[i], error.c_str());
            return 2;
        }
        const FaceAverage f = average_face(log, cal.imu_mount_rotation_vector);
        const adcs::Vector3 sd = f.accel.standard_deviation();
        std::printf("  %-5s: %u samples, mean (%.4f, %.4f, %.4f) m/s^2, std max %.4f m/s^2\n", keys[i],
                    f.accel.count(), f.accel.mean().x, f.accel.mean().y, f.accel.mean().z, adcs::max_component(sd));
        in.mean_m_s2[i] = f.accel.mean();
        in.present[i] = f.accel.count() >= 50;
    }
    adcs::SixPositionReport rep;
    if (!adcs::calibrate_accel_six_position(in, adcs::kStandardGravity, cal.imu, rep)) {
        std::fprintf(stderr, "error: six-position calibration refused (missing face, wrong labels or singular)\n");
        return 1;
    }
    std::printf("calibrate-accel: bias consistency %.4f m/s^2, max gravity error after correction %.4f m/s^2\n",
                rep.bias_consistency_m_s2, rep.max_gravity_error_m_s2);
    if (!write_calibration_file(args.get("out"), cal, "accelerometer from six faces")) {
        std::fprintf(stderr, "error: cannot write %s\n", args.get("out").c_str());
        return 2;
    }
    return 0;
}

int calibrate_mag(const ToolArgs& args) {
    CalibrationFile cal;
    if (!load_cal_or_identity(args, cal)) {
        return 2;
    }
    SensorLog log;
    std::string error;
    if (!read_sensor_log(args.get("sensors"), log, error)) {
        std::fprintf(stderr, "error: %s\n", error.c_str());
        return 2;
    }
    const std::vector<adcs::Vector3> field = collect_field(log, cal.mag_mount_rotation_vector);
    adcs::EllipsoidFitConfig fc;
    fc.target_radius = args.get_double("field_uT", 0.0) * 1e-6;
    adcs::EllipsoidFitResult fit;
    const bool ok = adcs::fit_ellipsoid(field.data(), field.size(), fc, fit);
    std::printf("calibrate-mag: %zu readings, status %d, hard iron (%.3f, %.3f, %.3f) uT, radius %.3f uT, rms %.4f, "
                "coverage %.3f, outliers %u\n",
                field.size(), static_cast<int>(fit.status), fit.center.x * 1e6, fit.center.y * 1e6,
                fit.center.z * 1e6, fit.radius * 1e6, fit.residual_rms_relative, fit.coverage, fit.outliers_excluded);
    if (!ok) {
        std::fprintf(stderr, "error: ellipsoid fit refused (see status; rotate through more orientations)\n");
        return 1;
    }
    cal.mag = adcs::mag_calibration_from_fit(fit);
    if (!write_calibration_file(args.get("out"), cal, "magnetometer from ellipsoid fit")) {
        std::fprintf(stderr, "error: cannot write %s\n", args.get("out").c_str());
        return 2;
    }
    return 0;
}

int replay_command(const ToolArgs& args) {
    CalibrationFile cal;
    std::string error;
    if (!read_calibration_file(args.get("cal"), cal, error)) {
        std::fprintf(stderr, "error: %s\n", error.c_str());
        return 2;
    }
    SensorLog log;
    if (!read_sensor_log(args.get("sensors"), log, error)) {
        std::fprintf(stderr, "error: %s\n", error.c_str());
        return 2;
    }
    adcs::AttitudeEstimatorConfig ec = adcs::mpu6050_lis3mdl_starting_config(log.meta.clock_domain, log.meta.epoch);
    if (args.get("no_mag", "0") == "1") {
        ec.use_magnetometer = false;
    }
    adcs::EstimatorDiagnostics d;
    const std::vector<ReplayRow> rows =
        replay(log, cal, ec, args.get_u64("imu_period_us", 5000), args.get_u64("mag_period_us", 12500), &d);
    if (!write_replay_csv(args.get("out"), rows)) {
        std::fprintf(stderr, "error: cannot write %s\n", args.get("out").c_str());
        return 2;
    }
    std::uint32_t valid = 0;
    for (const ReplayRow& r : rows) {
        valid += r.validity == adcs::SampleValidity::Valid ? 1u : 0u;
    }
    std::printf("replay: %zu IMU samples, %u Valid estimates; accel updates %u, mag updates %u, init restarts %u, "
                "reinitializations %u\n",
                rows.size(), valid, d.accel_updates, d.mag_updates, d.init_restarts, d.reinitializations);
    return 0;
}

int render_command(const ToolArgs& args) {
    const std::uint64_t w = args.get_u64("width", 320);
    const std::uint64_t h = args.get_u64("height", 240);
    if (w < 2 || h < 2 || w > adcs::kMaxImageWidth || h > adcs::kMaxImageHeight) {
        std::fprintf(stderr, "error: size must be 2..1600 x 2..1200\n");
        return 2;
    }
    const double deg = adcs::kPi / 180.0;
    const adcs::CameraModel cam = adcs::camera_from_fov(static_cast<std::uint16_t>(w), static_cast<std::uint16_t>(h),
                                                        args.get_double("hfov_deg", 60.0) * deg);
    adcs::SyntheticScene scene;
    const double az = args.get_double("az_deg", 0.0) * deg;
    const double el = args.get_double("el_deg", 0.0) * deg;
    scene.target_direction_world = {std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el)};
    scene.target_angular_radius_rad = args.get_double("radius_deg", 1.0) * deg;
    scene.background_level = args.get_double("background", 200.0);
    scene.target_level = args.get_double("target", 20.0);
    scene.noise_std = args.get_double("noise", 0.0);
    adcs::DeterministicRandom rng(args.get_u64("seed", 1));
    GrayImage img;
    img.width = static_cast<std::uint16_t>(w);
    img.height = static_cast<std::uint16_t>(h);
    img.pixels.assign(static_cast<std::size_t>(w * h), 0);
    adcs::ImageFrame frame;
    const adcs::RenderInfo info = adcs::render_synthetic_frame(cam, adcs::Quaternion::identity(), scene, rng,
                                                               img.pixels.data(), img.pixels.size(), frame);
    if (info.result != adcs::RenderResult::Ok || !write_pgm(args.get("out"), img)) {
        std::fprintf(stderr, "error: render or write failed (check the scene parameters and out=)\n");
        return 2;
    }
    std::printf("render: %s, true dot centre (%.3f, %.3f) px%s\n", args.get("out").c_str(), info.target_u,
                info.target_v, info.target_in_front ? "" : " (behind the camera)");
    return 0;
}

const char* status_name(adcs::TargetStatus s) {
    switch (s) {
        case adcs::TargetStatus::Detected:
            return "Detected";
        case adcs::TargetStatus::NotFound:
            return "NotFound";
        case adcs::TargetStatus::Ambiguous:
            return "Ambiguous";
        case adcs::TargetStatus::LowContrast:
            return "LowContrast";
        case adcs::TargetStatus::TooManyCandidates:
            return "TooManyCandidates";
        case adcs::TargetStatus::InvalidFrame:
            return "InvalidFrame";
    }
    return "?";
}

int detect_command(const ToolArgs& args) {
    GrayImage img;
    std::string error;
    if (!read_pgm(args.get("image"), img, error)) {
        std::fprintf(stderr, "error: %s\n", error.c_str());
        return 2;
    }
    const double deg = adcs::kPi / 180.0;
    const adcs::CameraModel cam =
        adcs::camera_from_fov(img.width, img.height, args.get_double("hfov_deg", 60.0) * deg);
    adcs::Vector3 reference;
    if (args.has("set_u") || args.has("set_v")) {
        if (!adcs::reference_from_pixel(cam, args.get_double("set_u", cam.intrinsics.cx),
                                        args.get_double("set_v", cam.intrinsics.cy), reference)) {
            std::fprintf(stderr, "error: invalid set-point\n");
            return 2;
        }
    } else {
        (void)adcs::boresight_body(cam, reference);
    }
    adcs::ImageFrame frame;
    frame.meta = {0, adcs::ClockDomain::Monotonic, adcs::DataSource::Hardware, adcs::SampleValidity::Valid, 0};
    frame.width = img.width;
    frame.height = img.height;
    frame.stride_bytes = img.width;
    frame.pixels = img.pixels.data();
    static adcs::DetectionWorkspace workspace;
    const adcs::TargetDetection d = adcs::detect_target(frame, adcs::DetectionConfig{}, workspace);
    const adcs::VisualObservation o = adcs::observe_target(frame, {0, adcs::ClockDomain::Monotonic, 0, 0}, cam,
                                                           reference, adcs::DetectionConfig{}, workspace);
    std::printf("detect: %s; background %.0f, dark %.0f, threshold %.1f, components %u, candidates %u\n",
                status_name(d.status), d.background_level, d.dark_level, d.threshold, d.components, d.candidates);
    if (o.status == adcs::TargetStatus::Detected) {
        std::printf("  centroid (%.3f, %.3f) px, area %u px, local contrast %.0f, confidence %.2f\n", o.u_px, o.v_px,
                    o.area_px, d.local_contrast, o.confidence);
        std::printf("  azimuth error %+.3f deg (+ = left), elevation error %+.3f deg (+ = up), total %.3f deg\n",
                    o.azimuth_error_rad / deg, o.elevation_error_rad / deg, o.angle_to_reference_rad / deg);
    }
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr,
                     "usage: sensing_tool <frames-check|simulate|acquire|estimate|calibrate-accel|calibrate-mag|replay|render|detect> "
                     "key=value...\n");
        return 2;
    }
    const std::string command = argv[1];
    ToolArgs args;
    if (!args.parse(argc - 2, argv + 2)) {
        return 2;
    }
    if (command == "frames-check") {
        return frames_check(args);
    }
    if (command == "simulate") {
        return simulate(args);
    }
    if (command == "acquire") {
        return acquire(args);
    }
    if (command == "estimate") {
        return estimate(args);
    }
    if (command == "calibrate-accel") {
        return calibrate_accel(args);
    }
    if (command == "calibrate-mag") {
        return calibrate_mag(args);
    }
    if (command == "replay") {
        return replay_command(args);
    }
    if (command == "render") {
        return render_command(args);
    }
    if (command == "detect") {
        return detect_command(args);
    }
    std::fprintf(stderr, "error: unknown command %s\n", command.c_str());
    return 2;
}
