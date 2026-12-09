#pragma once

// Portable named PID-profile schema and two-slot persistence protocol.
//
// This is only a software contract: it does not connect to ESP-IDF NVS, add a
// TMTC command, load a live controller, or enable hardware actuation. A device
// adapter must implement PidConfigKeyValueStore and make each individual put
// atomic/durable before this can be called cube-persistent.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

namespace adcs {

constexpr std::uint32_t kPidConfigurationSchema = 2;
constexpr std::size_t kPidConfigurationNameCapacity = 25;  // 24 bytes + NUL
constexpr std::size_t kPidConfigurationRecordCapacity = 256;

struct PidConfiguration {
    std::uint32_t schema_version = kPidConfigurationSchema;
    std::uint32_t generation = 0;  // assigned by save_pid_configuration
    char name[kPidConfigurationNameCapacity]{};
    // Cube stabilization preset. Values are interpreted by the local attitude
    // PID as wheel-speed targets, never as torque. Defaults retain the
    // previously selected BALANCED numeric gains as the starting point.
    double kp_rpm_per_rad = 0.08;
    double ki_rpm_per_rad_s = 0.0;
    double kd_rpm_s_per_rad = 0.06;

    // Read-only compatibility values for the old simulator/torque mapping.
    // Schema 2 does not persist or expose these fields; schema-1 records are
    // decoded below without erasing their original NVS bytes.
    double kp_nm_rad = 0.08;
    double ki_nm_per_rad_s = 0.0;
    double kd_nm_s_rad = 0.06;
    double max_torque_nm = 0.01;
    double max_reference_rate_deg_s = 30.0;
    double max_wheel_rad_s = 40.0;
};

// A real adapter must provide per-key atomic replacement and durable success.
// Keep reads bounded; value_size reports the exact stored byte count.
class PidConfigKeyValueStore {
public:
    virtual ~PidConfigKeyValueStore() = default;
    [[nodiscard]] virtual bool get(const char* key, char* value, std::size_t capacity,
                                   std::size_t& value_size) const noexcept = 0;
    [[nodiscard]] virtual bool put(const char* key, const char* value,
                                   std::size_t value_size) noexcept = 0;
};

enum class PidConfigSaveStatus : std::uint8_t {
    Saved,
    InvalidConfiguration,
    GenerationExhausted,
    StorageFailure,
    VerifyFailure,
};

struct PidConfigLoadResult {
    bool available = false;
    bool used_fallback = false;
    std::uint8_t slot = 0;
    PidConfiguration configuration{};
};

[[nodiscard]] inline bool pid_configuration_name_ok(const char* name) noexcept {
    if (!name) return false;
    std::size_t length = 0;
    for (; length < kPidConfigurationNameCapacity && name[length] != '\0'; ++length) {
        const unsigned char ch = static_cast<unsigned char>(name[length]);
        const bool accepted = (ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z') ||
                              (ch >= '0' && ch <= '9') || ch == ' ' || ch == '_' || ch == '-';
        if (!accepted) return false;
    }
    if (length == 0 || length >= kPidConfigurationNameCapacity ||
        name[0] == ' ' || name[length - 1] == ' ') return false;
    return true;
}

[[nodiscard]] inline bool pid_configuration_ok(const PidConfiguration& c) noexcept {
    return c.schema_version == kPidConfigurationSchema && pid_configuration_name_ok(c.name) &&
        std::isfinite(c.kp_rpm_per_rad) && c.kp_rpm_per_rad >= 0.0 && c.kp_rpm_per_rad <= 6000.0 &&
        std::isfinite(c.ki_rpm_per_rad_s) && c.ki_rpm_per_rad_s >= 0.0 && c.ki_rpm_per_rad_s <= 6000.0 &&
        std::isfinite(c.kd_rpm_s_per_rad) && c.kd_rpm_s_per_rad >= 0.0 && c.kd_rpm_s_per_rad <= 6000.0;
}

namespace pid_configuration_detail {

constexpr const char* kSlot0 = "pid_cfg_0";
constexpr const char* kSlot1 = "pid_cfg_1";
constexpr const char* kActive = "pid_cfg_active";

struct SlotValue {
    bool valid = false;
    PidConfiguration configuration{};
};

[[nodiscard]] inline bool encode(const PidConfiguration& c, char* out, std::size_t capacity,
                                 std::size_t& size) noexcept {
    if (!pid_configuration_ok(c) || c.generation == 0 || !out || capacity == 0) return false;
    const int count = std::snprintf(out, capacity,
        "PIDRPM|%lu|%lu|%s|%.17g|%.17g|%.17g",
        static_cast<unsigned long>(c.schema_version), static_cast<unsigned long>(c.generation), c.name,
        c.kp_rpm_per_rad, c.ki_rpm_per_rad_s, c.kd_rpm_s_per_rad);
    if (count < 0 || static_cast<std::size_t>(count) >= capacity) return false;
    size = static_cast<std::size_t>(count);
    return true;
}

[[nodiscard]] inline bool decode(const char* bytes, std::size_t size, PidConfiguration& out) noexcept {
    if (!bytes || size == 0 || size >= kPidConfigurationRecordCapacity) return false;
    char buffer[kPidConfigurationRecordCapacity]{};
    std::memcpy(buffer, bytes, size);
    unsigned long schema = 0, generation = 0;
    int consumed = -1;
    PidConfiguration candidate{};
    const int fields = std::sscanf(buffer,
        "PIDRPM|%lu|%lu|%24[^|]|%lf|%lf|%lf%n",
        &schema, &generation, candidate.name, &candidate.kp_rpm_per_rad,
        &candidate.ki_rpm_per_rad_s, &candidate.kd_rpm_s_per_rad, &consumed);
    if (fields == 6 && schema == kPidConfigurationSchema) {
        if (consumed < 0 || static_cast<std::size_t>(consumed) != size ||
            generation == 0 || generation > std::numeric_limits<std::uint32_t>::max()) return false;
        candidate.schema_version = kPidConfigurationSchema;
        candidate.generation = static_cast<std::uint32_t>(generation);
    } else {
        // Preserve and read schema-1 torque-named records in place. The
        // operator explicitly selected these same numeric Kp/Ki/Kd values as
        // the RPM PID's starting gains; the three historical limits are not
        // mapped into RPM limits.
        consumed = -1;
        schema = generation = 0;
        PidConfiguration legacy{};
        const int legacy_fields = std::sscanf(buffer,
            "PIDCFG|%lu|%lu|%24[^|]|%lf|%lf|%lf|%lf|%lf|%lf%n",
            &schema, &generation, legacy.name, &legacy.kp_nm_rad,
            &legacy.ki_nm_per_rad_s, &legacy.kd_nm_s_rad, &legacy.max_torque_nm,
            &legacy.max_reference_rate_deg_s, &legacy.max_wheel_rad_s, &consumed);
        if (legacy_fields != 9 || schema != 1 || consumed < 0 ||
            static_cast<std::size_t>(consumed) != size || generation == 0 ||
            generation > std::numeric_limits<std::uint32_t>::max() ||
            !pid_configuration_name_ok(legacy.name) ||
            !std::isfinite(legacy.kp_nm_rad) || legacy.kp_nm_rad < 0.005 || legacy.kp_nm_rad > 1.0 ||
            !std::isfinite(legacy.ki_nm_per_rad_s) || legacy.ki_nm_per_rad_s < 0.0 || legacy.ki_nm_per_rad_s > 0.5 ||
            !std::isfinite(legacy.kd_nm_s_rad) || legacy.kd_nm_s_rad < 0.005 || legacy.kd_nm_s_rad > 1.0 ||
            !std::isfinite(legacy.max_torque_nm) || legacy.max_torque_nm < 0.001 || legacy.max_torque_nm > 0.1 ||
            !std::isfinite(legacy.max_reference_rate_deg_s) || legacy.max_reference_rate_deg_s < 1.0 || legacy.max_reference_rate_deg_s > 360.0 ||
            !std::isfinite(legacy.max_wheel_rad_s) || legacy.max_wheel_rad_s < 5.0 || legacy.max_wheel_rad_s > 500.0)
            return false;
        candidate.schema_version = kPidConfigurationSchema;
        candidate.generation = static_cast<std::uint32_t>(generation);
        std::memcpy(candidate.name, legacy.name, sizeof(candidate.name));
        candidate.kp_rpm_per_rad = legacy.kp_nm_rad;
        candidate.ki_rpm_per_rad_s = legacy.ki_nm_per_rad_s;
        candidate.kd_rpm_s_per_rad = legacy.kd_nm_s_rad;
        candidate.kp_nm_rad = legacy.kp_nm_rad;
        candidate.ki_nm_per_rad_s = legacy.ki_nm_per_rad_s;
        candidate.kd_nm_s_rad = legacy.kd_nm_s_rad;
        candidate.max_torque_nm = legacy.max_torque_nm;
        candidate.max_reference_rate_deg_s = legacy.max_reference_rate_deg_s;
        candidate.max_wheel_rad_s = legacy.max_wheel_rad_s;
    }
    if (!pid_configuration_ok(candidate)) return false;
    out = candidate;
    return true;
}

[[nodiscard]] inline SlotValue read_slot(const PidConfigKeyValueStore& store, std::uint8_t slot) noexcept {
    char bytes[kPidConfigurationRecordCapacity]{};
    std::size_t size = 0;
    SlotValue out;
    const char* key = slot == 0 ? kSlot0 : kSlot1;
    if (store.get(key, bytes, sizeof(bytes), size))
        out.valid = decode(bytes, size, out.configuration);
    return out;
}

[[nodiscard]] inline bool read_active(const PidConfigKeyValueStore& store, std::uint8_t& slot,
                                     std::uint32_t& generation) noexcept {
    char bytes[32]{};
    std::size_t size = 0;
    if (!store.get(kActive, bytes, sizeof(bytes), size) || size == 0 || size >= sizeof(bytes)) return false;
    unsigned long parsed_generation = 0;
    unsigned parsed_slot = 2;
    int consumed = -1;
    if (std::sscanf(bytes, "%u|%lu%n", &parsed_slot, &parsed_generation, &consumed) != 2 ||
        consumed < 0 || static_cast<std::size_t>(consumed) != size || parsed_slot > 1 ||
        parsed_generation == 0 || parsed_generation > std::numeric_limits<std::uint32_t>::max()) return false;
    slot = static_cast<std::uint8_t>(parsed_slot);
    generation = static_cast<std::uint32_t>(parsed_generation);
    return true;
}

}  // namespace pid_configuration_detail

// Write the inactive slot, read and validate it, then atomically replace the
// single-key active marker. A backend failure before the marker replacement
// leaves the previously active profile loadable.
[[nodiscard]] inline PidConfigSaveStatus save_pid_configuration(
    PidConfigKeyValueStore& store, const PidConfiguration& requested,
    PidConfiguration* saved = nullptr) noexcept {
    using namespace pid_configuration_detail;
    if (!pid_configuration_ok(requested)) return PidConfigSaveStatus::InvalidConfiguration;
    const SlotValue slots[2] = {read_slot(store, 0), read_slot(store, 1)};
    std::uint8_t active_slot = 0;
    std::uint32_t active_generation = 0;
    const bool marker_ok = read_active(store, active_slot, active_generation) &&
        slots[active_slot].valid && slots[active_slot].configuration.generation == active_generation;

    std::uint8_t target = 0;
    if (marker_ok) target = static_cast<std::uint8_t>(1 - active_slot);
    else if (slots[0].valid && !slots[1].valid) target = 1;
    else if (!slots[0].valid && slots[1].valid) target = 0;
    else if (slots[0].valid && slots[1].valid)
        target = slots[0].configuration.generation <= slots[1].configuration.generation ? 0 : 1;

    std::uint32_t latest = 0;
    if (slots[0].valid) latest = slots[0].configuration.generation;
    if (slots[1].valid && slots[1].configuration.generation > latest)
        latest = slots[1].configuration.generation;
    if (latest == std::numeric_limits<std::uint32_t>::max()) return PidConfigSaveStatus::GenerationExhausted;

    PidConfiguration candidate = requested;
    candidate.generation = latest + 1;
    char bytes[kPidConfigurationRecordCapacity]{};
    std::size_t size = 0;
    if (!encode(candidate, bytes, sizeof(bytes), size)) return PidConfigSaveStatus::InvalidConfiguration;
    const char* slot_key = target == 0 ? kSlot0 : kSlot1;
    if (!store.put(slot_key, bytes, size)) return PidConfigSaveStatus::StorageFailure;

    const SlotValue check = read_slot(store, target);
    if (!check.valid || check.configuration.generation != candidate.generation ||
        std::strcmp(check.configuration.name, candidate.name) != 0 ||
        check.configuration.kp_rpm_per_rad != candidate.kp_rpm_per_rad ||
        check.configuration.ki_rpm_per_rad_s != candidate.ki_rpm_per_rad_s ||
        check.configuration.kd_rpm_s_per_rad != candidate.kd_rpm_s_per_rad)
        return PidConfigSaveStatus::VerifyFailure;

    char marker[32]{};
    const int marker_size = std::snprintf(marker, sizeof(marker), "%u|%lu", static_cast<unsigned>(target),
                                          static_cast<unsigned long>(candidate.generation));
    if (marker_size < 0 || static_cast<std::size_t>(marker_size) >= sizeof(marker))
        return PidConfigSaveStatus::VerifyFailure;
    if (!store.put(kActive, marker, static_cast<std::size_t>(marker_size)))
        return PidConfigSaveStatus::StorageFailure;

    std::uint8_t verified_slot = 0;
    std::uint32_t verified_generation = 0;
    if (!read_active(store, verified_slot, verified_generation) || verified_slot != target ||
        verified_generation != candidate.generation) return PidConfigSaveStatus::VerifyFailure;
    if (saved) *saved = candidate;
    return PidConfigSaveStatus::Saved;
}

// An absent/corrupt active marker falls back to the highest valid generation;
// callers can surface used_fallback and avoid silently hiding recovery.
[[nodiscard]] inline PidConfigLoadResult load_pid_configuration(
    const PidConfigKeyValueStore& store) noexcept {
    using namespace pid_configuration_detail;
    const SlotValue slots[2] = {read_slot(store, 0), read_slot(store, 1)};
    PidConfigLoadResult out;
    std::uint8_t active_slot = 0;
    std::uint32_t active_generation = 0;
    if (read_active(store, active_slot, active_generation) && slots[active_slot].valid &&
        slots[active_slot].configuration.generation == active_generation) {
        out.available = true;
        out.slot = active_slot;
        out.configuration = slots[active_slot].configuration;
        return out;
    }
    if (!slots[0].valid && !slots[1].valid) return out;
    out.available = true;
    out.used_fallback = true;
    out.slot = (!slots[0].valid || (slots[1].valid &&
                 slots[1].configuration.generation > slots[0].configuration.generation)) ? 1 : 0;
    out.configuration = slots[out.slot].configuration;
    return out;
}

}  // namespace adcs
