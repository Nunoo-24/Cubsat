#pragma once

// HOST-ONLY recorded-data formats (S2). Not part of adcs_core: it uses files and
// strings. Two plain-text CSV formats, documented in
// Docs/firmware/S2_SIMULATED_SENSORS.md:
//
//   adcs-sensor-log v1  RAW readings (sensor axes, SI units) exactly as handed to
//                       the acquisition stage. Produced by the simulated sensors
//                       or, later, by firmware that prints raw readings (S4).
//   adcs-truth-log v1   independent simulation truth (q_WB, body rate). For
//                       EVALUATION only; never read by an estimator.
//
// Numbers are written with 17 significant digits so a file round-trips exactly.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "adcs/data_types.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sensor_acquisition.hpp"
#include "adcs/simulated_sensors.hpp"

namespace sensing_support {

inline constexpr const char* kSensorLogMagic = "# adcs-sensor-log v1";
inline constexpr const char* kTruthLogMagic = "# adcs-truth-log v1";

struct LogMetadata {
    adcs::ClockDomain clock_domain = adcs::ClockDomain::Simulation;
    std::uint32_t epoch = 0;
    adcs::DataSource source = adcs::DataSource::Simulated;
};

enum class RecordKind : std::uint8_t { Imu, Mag };

struct SensorRecord {
    RecordKind kind = RecordKind::Imu;
    adcs::RawImuReading imu;  // used when kind == Imu
    adcs::RawMagReading mag;  // used when kind == Mag
};

struct SensorLog {
    LogMetadata meta;
    std::vector<SensorRecord> records;  // file order (the order of delivery)
};

struct TruthRow {
    std::uint64_t timestamp_us = 0;
    adcs::Quaternion body_to_world;
    adcs::Vector3 body_rate_rad_s;
    adcs::Vector3 check_up_body;  // world +Z expressed in body axes, computed by the PRODUCER
};

struct TruthLog {
    LogMetadata meta;
    std::string description;
    std::vector<TruthRow> rows;  // strictly increasing timestamps
};

// ---------------------------------------------------------------------------
// Text helpers
// ---------------------------------------------------------------------------

inline std::string format_double(double v) {
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.17g", v);
    return buffer;
}

inline std::vector<std::string> split_csv(const std::string& line) {
    std::vector<std::string> out;
    std::string field;
    std::istringstream in(line);
    while (std::getline(in, field, ',')) {
        out.push_back(field);
    }
    if (!line.empty() && line.back() == ',') {
        out.emplace_back();
    }
    return out;
}

inline bool parse_double(const std::string& s, double& out) {
    if (s.empty()) {
        return false;
    }
    char* end = nullptr;
    out = std::strtod(s.c_str(), &end);
    return end != nullptr && *end == '\0' && std::isfinite(out);
}

inline bool parse_u64(const std::string& s, std::uint64_t& out) {
    if (s.empty() || s[0] == '-' || s[0] == '+') {
        return false;
    }
    char* end = nullptr;
    out = std::strtoull(s.c_str(), &end, 10);
    return end != nullptr && *end == '\0';
}

inline std::string trim_cr(std::string s) {
    if (!s.empty() && s.back() == '\r') {
        s.pop_back();
    }
    return s;
}

inline const char* to_string(adcs::ClockDomain d) {
    return d == adcs::ClockDomain::Simulation ? "Simulation" : "Monotonic";
}

inline const char* to_string(adcs::DataSource s) {
    switch (s) {
        case adcs::DataSource::Fixture:
            return "Fixture";
        case adcs::DataSource::Simulated:
            return "Simulated";
        case adcs::DataSource::Hardware:
            return "Hardware";
    }
    return "?";
}

inline const char* to_string(adcs::RawReadStatus s) {
    switch (s) {
        case adcs::RawReadStatus::Ok:
            return "OK";
        case adcs::RawReadStatus::NotReady:
            return "NOT_READY";
        case adcs::RawReadStatus::BusError:
            return "BUS_ERROR";
    }
    return "?";
}

inline bool parse_status(const std::string& s, adcs::RawReadStatus& out) {
    if (s == "OK") {
        out = adcs::RawReadStatus::Ok;
    } else if (s == "NOT_READY") {
        out = adcs::RawReadStatus::NotReady;
    } else if (s == "BUS_ERROR") {
        out = adcs::RawReadStatus::BusError;
    } else {
        return false;
    }
    return true;
}

// "# clock_domain=Simulation epoch=0 source=Simulated ..." (unknown keys ignored)
inline bool parse_metadata_line(const std::string& line, LogMetadata& meta, std::string& error) {
    if (line.rfind("# ", 0) != 0) {
        error = "missing metadata line";
        return false;
    }
    std::istringstream in(line.substr(2));
    std::string token;
    bool have_domain = false;
    bool have_epoch = false;
    bool have_source = false;
    while (in >> token) {
        const std::size_t eq = token.find('=');
        if (eq == std::string::npos) {
            continue;
        }
        const std::string key = token.substr(0, eq);
        const std::string value = token.substr(eq + 1);
        if (key == "clock_domain") {
            if (value == "Simulation") {
                meta.clock_domain = adcs::ClockDomain::Simulation;
            } else if (value == "Monotonic") {
                meta.clock_domain = adcs::ClockDomain::Monotonic;
            } else {
                error = "unknown clock_domain " + value;
                return false;
            }
            have_domain = true;
        } else if (key == "epoch") {
            std::uint64_t e = 0;
            if (!parse_u64(value, e) || e > 0xFFFFFFFFull) {
                error = "bad epoch " + value;
                return false;
            }
            meta.epoch = static_cast<std::uint32_t>(e);
            have_epoch = true;
        } else if (key == "source") {
            if (value == "Simulated") {
                meta.source = adcs::DataSource::Simulated;
            } else if (value == "Hardware") {
                meta.source = adcs::DataSource::Hardware;
            } else {
                error = "source must be Simulated or Hardware, got " + value;
                return false;
            }
            have_source = true;
        }
    }
    if (!have_domain || !have_epoch || !have_source) {
        error = "metadata needs clock_domain, epoch and source";
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Sensor log
// ---------------------------------------------------------------------------

inline bool write_sensor_log(const std::string& path, const SensorLog& log, const std::string& comment = "") {
    std::ofstream out(path);
    if (!out) {
        return false;
    }
    out << kSensorLogMagic << '\n';
    out << "# clock_domain=" << to_string(log.meta.clock_domain) << " epoch=" << log.meta.epoch
        << " source=" << to_string(log.meta.source) << " frame=sensor units=SI\n";
    if (!comment.empty()) {
        out << "# " << comment << '\n';
    }
    out << "type,timestamp_us,status,v0,v1,v2,v3,v4,v5\n";
    for (const SensorRecord& r : log.records) {
        if (r.kind == RecordKind::Imu) {
            out << "IMU," << r.imu.timestamp_us << ',' << to_string(r.imu.status);
            if (r.imu.status == adcs::RawReadStatus::Ok) {
                const adcs::Vector3& g = r.imu.gyro_rad_s;
                const adcs::Vector3& f = r.imu.specific_force_m_s2;
                out << ',' << format_double(g.x) << ',' << format_double(g.y) << ',' << format_double(g.z) << ','
                    << format_double(f.x) << ',' << format_double(f.y) << ',' << format_double(f.z);
            }
        } else {
            out << "MAG," << r.mag.timestamp_us << ',' << to_string(r.mag.status);
            if (r.mag.status == adcs::RawReadStatus::Ok) {
                const adcs::Vector3& b = r.mag.field_T;
                out << ',' << format_double(b.x) << ',' << format_double(b.y) << ',' << format_double(b.z);
            }
        }
        out << '\n';
    }
    return static_cast<bool>(out);
}

inline bool read_sensor_log(const std::string& path, SensorLog& log, std::string& error) {
    std::ifstream in(path);
    if (!in) {
        error = "cannot open " + path;
        return false;
    }
    std::string line;
    if (!std::getline(in, line) || trim_cr(line) != kSensorLogMagic) {
        error = "not an adcs-sensor-log v1 file";
        return false;
    }
    if (!std::getline(in, line) || !parse_metadata_line(trim_cr(line), log.meta, error)) {
        return false;
    }
    std::size_t line_no = 2;
    bool header_seen = false;
    while (std::getline(in, line)) {
        ++line_no;
        line = trim_cr(line);
        if (line.empty() || line[0] == '#') {
            continue;
        }
        if (!header_seen) {
            if (line != "type,timestamp_us,status,v0,v1,v2,v3,v4,v5") {
                error = "unexpected column header at line " + std::to_string(line_no);
                return false;
            }
            header_seen = true;
            continue;
        }
        const std::vector<std::string> f = split_csv(line);
        SensorRecord r;
        std::uint64_t t = 0;
        adcs::RawReadStatus status = adcs::RawReadStatus::NotReady;
        if (f.size() < 3 || !parse_u64(f[1], t) || !parse_status(f[2], status)) {
            error = "bad record at line " + std::to_string(line_no);
            return false;
        }
        std::size_t needed = 0;
        if (f[0] == "IMU") {
            r.kind = RecordKind::Imu;
            needed = 6;
        } else if (f[0] == "MAG") {
            r.kind = RecordKind::Mag;
            needed = 3;
        } else {
            error = "unknown record type at line " + std::to_string(line_no);
            return false;
        }
        double v[6] = {0, 0, 0, 0, 0, 0};
        if (status == adcs::RawReadStatus::Ok) {
            if (f.size() < 3 + needed) {
                error = "missing values at line " + std::to_string(line_no);
                return false;
            }
            for (std::size_t i = 0; i < needed; ++i) {
                if (!parse_double(f[3 + i], v[i])) {
                    error = "bad number at line " + std::to_string(line_no);
                    return false;
                }
            }
        }
        if (r.kind == RecordKind::Imu) {
            r.imu = {t, status, {v[0], v[1], v[2]}, {v[3], v[4], v[5]}};
        } else {
            r.mag = {t, status, {v[0], v[1], v[2]}};
        }
        log.records.push_back(r);
    }
    if (!header_seen) {
        error = "missing column header";
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Truth log
// ---------------------------------------------------------------------------

inline constexpr const char* kTruthColumns = "timestamp_us,qw,qx,qy,qz,wx,wy,wz,up_body_x,up_body_y,up_body_z";

inline bool read_truth_log(const std::string& path, TruthLog& log, std::string& error) {
    std::ifstream in(path);
    if (!in) {
        error = "cannot open " + path;
        return false;
    }
    std::string line;
    if (!std::getline(in, line) || trim_cr(line) != kTruthLogMagic) {
        error = "not an adcs-truth-log v1 file";
        return false;
    }
    if (!std::getline(in, line) || !parse_metadata_line(trim_cr(line), log.meta, error)) {
        return false;
    }
    std::size_t line_no = 2;
    bool header_seen = false;
    while (std::getline(in, line)) {
        ++line_no;
        line = trim_cr(line);
        if (line.empty()) {
            continue;
        }
        if (line[0] == '#') {
            if (log.description.empty() && line.size() > 2) {
                log.description = line.substr(2);
            }
            continue;
        }
        if (!header_seen) {
            if (line != kTruthColumns) {
                error = "unexpected truth column header at line " + std::to_string(line_no);
                return false;
            }
            header_seen = true;
            continue;
        }
        const std::vector<std::string> f = split_csv(line);
        TruthRow r;
        double v[10];
        bool ok = f.size() == 11 && parse_u64(f[0], r.timestamp_us);
        for (std::size_t i = 0; ok && i < 10; ++i) {
            ok = parse_double(f[1 + i], v[i]);
        }
        if (!ok) {
            error = "bad truth row at line " + std::to_string(line_no);
            return false;
        }
        r.body_to_world = {v[0], v[1], v[2], v[3]};
        r.body_rate_rad_s = {v[4], v[5], v[6]};
        r.check_up_body = {v[7], v[8], v[9]};
        if (!adcs::is_unit_quaternion(r.body_to_world)) {
            error = "non-unit quaternion at line " + std::to_string(line_no);
            return false;
        }
        if (!log.rows.empty() && r.timestamp_us <= log.rows.back().timestamp_us) {
            error = "timestamps not strictly increasing at line " + std::to_string(line_no);
            return false;
        }
        log.rows.push_back(r);
    }
    if (!header_seen || log.rows.size() < 2) {
        error = "truth log needs a header and at least two rows";
        return false;
    }
    return true;
}

// Truth at an arbitrary instant inside the log: slerp for the attitude, linear
// interpolation for the body rate, and the bracket's finite-difference angular
// acceleration. Returns false outside [first, last].
inline bool truth_at(const TruthLog& log, std::uint64_t t_us, adcs::SensorTruth& out) {
    const std::vector<TruthRow>& rows = log.rows;
    if (rows.size() < 2 || t_us < rows.front().timestamp_us || t_us > rows.back().timestamp_us) {
        return false;
    }
    auto it = std::upper_bound(rows.begin(), rows.end(), t_us,
                               [](std::uint64_t t, const TruthRow& r) { return t < r.timestamp_us; });
    std::size_t hi = static_cast<std::size_t>(it - rows.begin());
    if (hi >= rows.size()) {
        hi = rows.size() - 1;
    }
    if (hi == 0) {
        hi = 1;
    }
    const TruthRow& a = rows[hi - 1];
    const TruthRow& b = rows[hi];
    const double span = static_cast<double>(b.timestamp_us - a.timestamp_us);
    const double u = static_cast<double>(t_us - a.timestamp_us) / span;
    out = adcs::SensorTruth{};
    out.timestamp_us = t_us;
    out.body_to_world = adcs::slerp(a.body_to_world, b.body_to_world, u);
    out.body_rate_rad_s =
        adcs::add(adcs::scale(a.body_rate_rad_s, 1.0 - u), adcs::scale(b.body_rate_rad_s, u));
    out.body_angular_accel_rad_s2 = adcs::scale(adcs::sub(b.body_rate_rad_s, a.body_rate_rad_s), 1e6 / span);
    return true;
}

}  // namespace sensing_support
