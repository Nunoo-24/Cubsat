#pragma once

// HOST-ONLY offline pipeline for recorded raw logs (simulated now, from the cube
// later): calibration file format, six-face accelerometer calibration,
// magnetometer ellipsoid calibration and estimator replay. The same portable
// adcs_core code runs here as on the cube; only file handling is host-specific.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "adcs/attitude_estimator.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sensor_acquisition.hpp"
#include "adcs/sensor_calibration.hpp"
#include "sensor_log.hpp"

namespace sensing_support {

// ---------------------------------------------------------------------------
// adcs-calibration v1 (key=value text)
// ---------------------------------------------------------------------------

inline constexpr const char* kCalibrationMagic = "# adcs-calibration v1";

struct CalibrationFile {
    adcs::ImuCalibration imu = adcs::ImuCalibration::identity();
    adcs::MagCalibration mag = adcs::MagCalibration::identity();
    adcs::Vector3 imu_mount_rotation_vector;  // q_BS as a rotation vector (rad)
    adcs::Vector3 mag_mount_rotation_vector;
};

inline std::string join3(const adcs::Vector3& v) {
    return format_double(v.x) + "," + format_double(v.y) + "," + format_double(v.z);
}

inline std::string join9(const adcs::Matrix3& m) {
    std::string s;
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            s += (s.empty() ? "" : ",") + format_double(m.m[i][j]);
        }
    }
    return s;
}

inline bool write_calibration_file(const std::string& path, const CalibrationFile& c, const std::string& note) {
    std::ofstream out(path);
    if (!out) {
        return false;
    }
    out << kCalibrationMagic << '\n';
    out << "# body axes; correction x = C (y - b); " << note << '\n';
    out << "imu_mount_rotation_vector_rad=" << join3(c.imu_mount_rotation_vector) << '\n';
    out << "mag_mount_rotation_vector_rad=" << join3(c.mag_mount_rotation_vector) << '\n';
    out << "gyro_bias_rad_s=" << join3(c.imu.gyro_bias_rad_s) << '\n';
    out << "gyro_correction=" << join9(c.imu.gyro_correction) << '\n';
    out << "accel_bias_m_s2=" << join3(c.imu.accel_bias_m_s2) << '\n';
    out << "accel_correction=" << join9(c.imu.accel_correction) << '\n';
    out << "mag_hard_iron_T=" << join3(c.mag.hard_iron_T) << '\n';
    out << "mag_soft_iron_correction=" << join9(c.mag.soft_iron_correction) << '\n';
    return static_cast<bool>(out);
}

inline bool parse_numbers(const std::string& s, double* out, std::size_t n) {
    const std::vector<std::string> f = split_csv(s);
    if (f.size() != n) {
        return false;
    }
    for (std::size_t i = 0; i < n; ++i) {
        if (!parse_double(f[i], out[i])) {
            return false;
        }
    }
    return true;
}

// Every key is required exactly once; unknown keys are an error.
inline bool read_calibration_file(const std::string& path, CalibrationFile& c, std::string& error) {
    std::ifstream in(path);
    if (!in) {
        error = "cannot open " + path;
        return false;
    }
    std::string line;
    if (!std::getline(in, line) || trim_cr(line) != kCalibrationMagic) {
        error = "not an adcs-calibration v1 file";
        return false;
    }
    const char* keys[] = {"imu_mount_rotation_vector_rad", "mag_mount_rotation_vector_rad", "gyro_bias_rad_s",
                          "gyro_correction",               "accel_bias_m_s2",               "accel_correction",
                          "mag_hard_iron_T",               "mag_soft_iron_correction"};
    int seen[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    CalibrationFile r;
    while (std::getline(in, line)) {
        line = trim_cr(line);
        if (line.empty() || line[0] == '#') {
            continue;
        }
        const std::size_t eq = line.find('=');
        const std::string key = eq == std::string::npos ? line : line.substr(0, eq);
        const std::string value = eq == std::string::npos ? "" : line.substr(eq + 1);
        int index = -1;
        for (int k = 0; k < 8; ++k) {
            if (key == keys[k]) {
                index = k;
            }
        }
        if (index < 0) {
            error = "unknown key " + key;
            return false;
        }
        ++seen[index];
        double v[9];
        const bool matrix = index == 3 || index == 5 || index == 7;
        if (!parse_numbers(value, v, matrix ? 9 : 3)) {
            error = "bad value for " + key;
            return false;
        }
        adcs::Matrix3 m;
        for (std::size_t i = 0; matrix && i < 3; ++i) {
            for (std::size_t j = 0; j < 3; ++j) {
                m.m[i][j] = v[3 * i + j];
            }
        }
        const adcs::Vector3 vec{v[0], v[1], v[2]};
        switch (index) {
            case 0:
                r.imu_mount_rotation_vector = vec;
                break;
            case 1:
                r.mag_mount_rotation_vector = vec;
                break;
            case 2:
                r.imu.gyro_bias_rad_s = vec;
                break;
            case 3:
                r.imu.gyro_correction = m;
                break;
            case 4:
                r.imu.accel_bias_m_s2 = vec;
                break;
            case 5:
                r.imu.accel_correction = m;
                break;
            case 6:
                r.mag.hard_iron_T = vec;
                break;
            default:
                r.mag.soft_iron_correction = m;
                break;
        }
    }
    for (int k = 0; k < 8; ++k) {
        if (seen[k] != 1) {
            error = std::string("key missing or repeated: ") + keys[k];
            return false;
        }
    }
    c = r;
    return true;
}

// ---------------------------------------------------------------------------
// Acquisition configured from a log and a calibration file
// ---------------------------------------------------------------------------

inline adcs::ImuAcquisitionConfig imu_acquisition_for(const LogMetadata& meta, const adcs::Vector3& mount_rv,
                                                      std::uint64_t period_us) {
    adcs::ImuAcquisitionConfig c;
    c.timing = {meta.source, meta.clock_domain, meta.epoch, period_us, 0};
    c.sensor_to_body = adcs::quaternion_from_rotation_vector(mount_rv);
    return c;
}

inline adcs::MagAcquisitionConfig mag_acquisition_for(const LogMetadata& meta, const adcs::Vector3& mount_rv,
                                                      std::uint64_t period_us) {
    adcs::MagAcquisitionConfig c;
    c.timing = {meta.source, meta.clock_domain, meta.epoch, period_us, 0};
    c.sensor_to_body = adcs::quaternion_from_rotation_vector(mount_rv);
    return c;
}

// Mean specific force (body axes) of all accepted IMU readings of a log, with
// the stationarity statistics for a quality check.
struct FaceAverage {
    adcs::VectorStatistics accel;
    adcs::VectorStatistics gyro;
};

inline FaceAverage average_face(const SensorLog& log, const adcs::Vector3& imu_mount_rv) {
    FaceAverage f;
    adcs::ImuAcquisition acq(imu_acquisition_for(log.meta, imu_mount_rv, 0));
    for (const SensorRecord& r : log.records) {
        if (r.kind != RecordKind::Imu) {
            continue;
        }
        const adcs::ImuAcquisitionResult a = acq.process(r.imu);
        if (a.event == adcs::AcquisitionEvent::Accepted) {
            (void)f.accel.add(a.sample.specific_force_m_s2);
            (void)f.gyro.add(a.sample.gyro_rad_s);
        }
    }
    return f;
}

// Accepted magnetometer readings (body axes) of a log.
inline std::vector<adcs::Vector3> collect_field(const SensorLog& log, const adcs::Vector3& mag_mount_rv) {
    std::vector<adcs::Vector3> out;
    adcs::MagAcquisition acq(mag_acquisition_for(log.meta, mag_mount_rv, 0));
    for (const SensorRecord& r : log.records) {
        if (r.kind != RecordKind::Mag) {
            continue;
        }
        const adcs::MagAcquisitionResult a = acq.process(r.mag);
        if (a.event == adcs::AcquisitionEvent::Accepted) {
            out.push_back(a.sample.field_T);
        }
    }
    return out;
}

// ---------------------------------------------------------------------------
// Replay through acquisition -> calibration -> estimator
// ---------------------------------------------------------------------------

struct ReplayRow {
    std::uint64_t t_us = 0;
    adcs::SampleValidity validity = adcs::SampleValidity::Unavailable;
    adcs::Quaternion q;
    adcs::Vector3 rate;
    double sigma_deg = 0.0;
};

inline std::vector<ReplayRow> replay(const SensorLog& log, const CalibrationFile& cal,
                                     const adcs::AttitudeEstimatorConfig& estimator_config,
                                     std::uint64_t imu_period_us, std::uint64_t mag_period_us,
                                     adcs::EstimatorDiagnostics* diagnostics = nullptr) {
    std::vector<ReplayRow> rows;
    adcs::ImuAcquisition imu(imu_acquisition_for(log.meta, cal.imu_mount_rotation_vector, imu_period_us));
    adcs::MagAcquisition mag(mag_acquisition_for(log.meta, cal.mag_mount_rotation_vector, mag_period_us));
    adcs::AttitudeEstimator est(estimator_config);
    for (const SensorRecord& r : log.records) {
        if (r.kind == RecordKind::Mag) {
            const adcs::MagAcquisitionResult a = mag.process(r.mag);
            if (a.event == adcs::AcquisitionEvent::Accepted) {
                est.process_mag(adcs::apply_mag_calibration(cal.mag, a.sample));
            }
            continue;
        }
        const adcs::ImuAcquisitionResult a = imu.process(r.imu);
        if (a.event != adcs::AcquisitionEvent::Accepted) {
            continue;
        }
        est.process_imu(adcs::apply_imu_calibration(cal.imu, a.sample));
        const adcs::Attitude3DEstimate e = est.estimate();
        ReplayRow row;
        row.t_us = r.imu.timestamp_us;
        row.validity = e.meta.validity;
        row.q = e.body_to_world;
        row.rate = e.body_rate_rad_s;
        row.sigma_deg = est.state() == adcs::EstimatorState::Running ? est.attitude_sigma_rad() / adcs::kDegToRad : 0.0;
        rows.push_back(row);
    }
    if (diagnostics != nullptr) {
        *diagnostics = est.diagnostics();
    }
    return rows;
}

inline const char* validity_name(adcs::SampleValidity v) {
    switch (v) {
        case adcs::SampleValidity::Valid:
            return "VALID";
        case adcs::SampleValidity::Invalid:
            return "INVALID";
        case adcs::SampleValidity::Unavailable:
            return "UNAVAILABLE";
    }
    return "?";
}

// One row per accepted IMU sample. Values are empty unless VALID.
inline bool write_replay_csv(const std::string& path, const std::vector<ReplayRow>& rows) {
    std::ofstream out(path);
    if (!out) {
        return false;
    }
    out << "timestamp_us,validity,qw,qx,qy,qz,wx,wy,wz,sigma_deg,roll_deg,pitch_deg,yaw_deg\n";
    for (const ReplayRow& r : rows) {
        out << r.t_us << ',' << validity_name(r.validity);
        if (r.validity == adcs::SampleValidity::Valid) {
            const adcs::EulerAngles e = adcs::euler_from_quaternion(r.q);
            out << ',' << format_double(r.q.w) << ',' << format_double(r.q.x) << ',' << format_double(r.q.y) << ','
                << format_double(r.q.z) << ',' << format_double(r.rate.x) << ',' << format_double(r.rate.y) << ','
                << format_double(r.rate.z) << ',' << format_double(r.sigma_deg) << ','
                << format_double(e.roll_rad / adcs::kDegToRad) << ',' << format_double(e.pitch_rad / adcs::kDegToRad)
                << ',' << format_double(e.yaw_rad / adcs::kDegToRad);
        }
        out << '\n';
    }
    return static_cast<bool>(out);
}

}  // namespace sensing_support
