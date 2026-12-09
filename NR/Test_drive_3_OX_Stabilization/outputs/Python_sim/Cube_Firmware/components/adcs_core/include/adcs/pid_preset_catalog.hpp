#pragma once

// Portable, bounded catalog for named PID configurations. The store adapter
// must make each write/erase atomic and durable. The active configuration is
// stored as a separate complete record so boot recovery does not depend on the
// catalog slot remaining present.

#include "adcs/pid_configuration.hpp"
#include <array>

namespace adcs {

constexpr std::size_t kPidPresetCapacity = 5;
constexpr const char* kPidPresetActiveKey = "pid_active";

enum class PidPresetReadResult : std::uint8_t { Ok, NotFound, Error };

class PidPresetKeyValueStore {
public:
    virtual ~PidPresetKeyValueStore() = default;
    [[nodiscard]] virtual PidPresetReadResult read(const char* key, char* value,
        std::size_t capacity, std::size_t& value_size) const noexcept = 0;
    // A successful write/erase means the operation is atomic and durable.
    [[nodiscard]] virtual bool write(const char* key, const char* value,
        std::size_t value_size) noexcept = 0;
    [[nodiscard]] virtual bool erase(const char* key) noexcept = 0;
};

enum class PidPresetStatus : std::uint8_t {
    Ok, InvalidName, InvalidConfiguration, Full, NotFound, ActivePreset,
    StorageFailure, CorruptActive, GenerationExhausted, VerifyFailure,
    StabilizationRunning
};

struct PidPresetList {
    std::array<PidConfiguration, kPidPresetCapacity> presets{};
    std::size_t count = 0;
    std::size_t corrupt_records = 0;
    char active_name[kPidConfigurationNameCapacity]{};
};

struct PidPresetActive {
    bool available = false;
    PidConfiguration configuration{};
};

namespace pid_preset_detail {
inline const char* key(std::size_t slot) noexcept {
    static constexpr const char* keys[kPidPresetCapacity] = {
        "pid_preset_0", "pid_preset_1", "pid_preset_2", "pid_preset_3", "pid_preset_4"};
    return slot < kPidPresetCapacity ? keys[slot] : nullptr;
}

inline bool same(const PidConfiguration& a, const PidConfiguration& b) noexcept {
    return a.schema_version == b.schema_version && a.generation == b.generation &&
        std::strcmp(a.name, b.name) == 0 &&
        a.kp_rpm_per_rad == b.kp_rpm_per_rad &&
        a.ki_rpm_per_rad_s == b.ki_rpm_per_rad_s &&
        a.kd_rpm_s_per_rad == b.kd_rpm_s_per_rad;
}

inline PidPresetReadResult read_config(const PidPresetKeyValueStore& store, const char* key,
                                      PidConfiguration& out) noexcept {
    char bytes[kPidConfigurationRecordCapacity]{};
    std::size_t size = 0;
    const auto result = store.read(key, bytes, sizeof(bytes), size);
    if (result != PidPresetReadResult::Ok) return result;
    if (!pid_configuration_detail::decode(bytes, size, out)) return PidPresetReadResult::Error;
    return PidPresetReadResult::Ok;
}

inline bool encode_config(const PidConfiguration& config, char* bytes, std::size_t capacity,
                          std::size_t& size) noexcept {
    return pid_configuration_detail::encode(config, bytes, capacity, size);
}
} // namespace pid_preset_detail

class PidPresetCatalog {
public:
    explicit PidPresetCatalog(PidPresetKeyValueStore& store) noexcept : store_(store) {}

    [[nodiscard]] PidPresetStatus list(PidPresetList& out) const noexcept {
        out = {};
        for (std::size_t slot = 0; slot < kPidPresetCapacity; ++slot) {
            char bytes[kPidConfigurationRecordCapacity]{};
            std::size_t size = 0;
            const auto result = store_.read(pid_preset_detail::key(slot), bytes, sizeof(bytes), size);
            if (result == PidPresetReadResult::Error) return PidPresetStatus::StorageFailure;
            if (result == PidPresetReadResult::NotFound) continue;
            PidConfiguration config{};
            if (!pid_configuration_detail::decode(bytes, size, config)) {
                // A corrupt stored row is reported, while other readable rows
                // remain available to the caller for recovery.
                ++out.corrupt_records;
                continue;
            }
            if (out.count == out.presets.size()) return PidPresetStatus::StorageFailure;
            out.presets[out.count++] = config;
        }
        PidPresetActive active{};
        const auto active_status = load_active(active);
        if (active_status == PidPresetStatus::Ok && active.available)
            std::memcpy(out.active_name, active.configuration.name, sizeof(out.active_name));
        else if (active_status != PidPresetStatus::NotFound &&
                 active_status != PidPresetStatus::CorruptActive)
            return active_status;
        return PidPresetStatus::Ok;
    }

    [[nodiscard]] PidPresetStatus save(const PidConfiguration& requested,
                                       PidConfiguration* saved = nullptr) noexcept {
        if (!pid_configuration_ok(requested)) return PidPresetStatus::InvalidConfiguration;
        std::size_t found = kPidPresetCapacity;
        std::size_t free_slot = kPidPresetCapacity;
        PidConfiguration existing{};
        for (std::size_t slot = 0; slot < kPidPresetCapacity; ++slot) {
            PidConfiguration candidate{};
            const auto result = pid_preset_detail::read_config(store_, pid_preset_detail::key(slot), candidate);
            if (result == PidPresetReadResult::NotFound) {
                if (free_slot == kPidPresetCapacity) free_slot = slot;
                continue;
            }
            if (result == PidPresetReadResult::Error) {
                // Do not overwrite a corrupt record silently; preserve it for
                // diagnosis and do not mistake an I/O error for an empty slot.
                std::size_t ignored = 0;
                char probe[kPidConfigurationRecordCapacity]{};
                const auto raw = store_.read(pid_preset_detail::key(slot), probe, sizeof(probe), ignored);
                if (raw != PidPresetReadResult::Ok) return PidPresetStatus::StorageFailure;
                continue;
            }
            if (std::strcmp(candidate.name, requested.name) == 0) {
                found = slot;
                existing = candidate;
            }
        }
        const std::size_t slot = found != kPidPresetCapacity ? found : free_slot;
        if (slot == kPidPresetCapacity) return PidPresetStatus::Full;

        PidConfiguration candidate = requested;
        if (found != kPidPresetCapacity) {
            if (existing.generation == UINT32_MAX) return PidPresetStatus::GenerationExhausted;
            candidate.generation = existing.generation + 1;
        } else {
            candidate.generation = 1;
        }
        char bytes[kPidConfigurationRecordCapacity]{};
        std::size_t size = 0;
        if (!pid_preset_detail::encode_config(candidate, bytes, sizeof(bytes), size))
            return PidPresetStatus::InvalidConfiguration;
        if (!store_.write(pid_preset_detail::key(slot), bytes, size)) return PidPresetStatus::StorageFailure;
        PidConfiguration verified{};
        if (pid_preset_detail::read_config(store_, pid_preset_detail::key(slot), verified) !=
                PidPresetReadResult::Ok || !pid_preset_detail::same(candidate, verified))
            return PidPresetStatus::VerifyFailure;
        if (saved) *saved = verified;
        return PidPresetStatus::Ok;
    }

    [[nodiscard]] PidPresetStatus activate(const char* name,
                                          PidConfiguration* activated = nullptr) noexcept {
        if (!pid_configuration_name_ok(name)) return PidPresetStatus::InvalidName;
        PidConfiguration candidate{};
        const auto status = find(name, candidate);
        if (status != PidPresetStatus::Ok) return status;
        char bytes[kPidConfigurationRecordCapacity]{};
        std::size_t size = 0;
        if (!pid_preset_detail::encode_config(candidate, bytes, sizeof(bytes), size))
            return PidPresetStatus::InvalidConfiguration;
        if (!store_.write(kPidPresetActiveKey, bytes, size)) return PidPresetStatus::StorageFailure;
        PidConfiguration verified{};
        if (pid_preset_detail::read_config(store_, kPidPresetActiveKey, verified) !=
                PidPresetReadResult::Ok || !pid_preset_detail::same(candidate, verified))
            return PidPresetStatus::VerifyFailure;
        if (activated) *activated = verified;
        return PidPresetStatus::Ok;
    }

    [[nodiscard]] PidPresetStatus load_active(PidPresetActive& out) const noexcept {
        out = {};
        PidConfiguration config{};
        const auto result = pid_preset_detail::read_config(store_, kPidPresetActiveKey, config);
        if (result == PidPresetReadResult::NotFound) return PidPresetStatus::NotFound;
        if (result == PidPresetReadResult::Error) {
            char probe[kPidConfigurationRecordCapacity]{};
            std::size_t size = 0;
            const auto raw = store_.read(kPidPresetActiveKey, probe, sizeof(probe), size);
            return raw == PidPresetReadResult::Error ? PidPresetStatus::StorageFailure :
                                                       PidPresetStatus::CorruptActive;
        }
        out.available = true;
        out.configuration = config;
        return PidPresetStatus::Ok;
    }

    [[nodiscard]] PidPresetStatus erase(const char* name) noexcept {
        if (!pid_configuration_name_ok(name)) return PidPresetStatus::InvalidName;
        PidPresetActive active{};
        const auto active_status = load_active(active);
        if (active_status == PidPresetStatus::StorageFailure ||
            active_status == PidPresetStatus::CorruptActive) return active_status;
        if (active.available && std::strcmp(active.configuration.name, name) == 0)
            return PidPresetStatus::ActivePreset;
        std::size_t slot = kPidPresetCapacity;
        for (std::size_t i = 0; i < kPidPresetCapacity; ++i) {
            PidConfiguration candidate{};
            const auto result = pid_preset_detail::read_config(store_, pid_preset_detail::key(i), candidate);
            if (result == PidPresetReadResult::Error) {
                char probe[kPidConfigurationRecordCapacity]{};
                std::size_t size = 0;
                if (store_.read(pid_preset_detail::key(i), probe, sizeof(probe), size) !=
                    PidPresetReadResult::Ok) return PidPresetStatus::StorageFailure;
                continue;
            }
            if (result == PidPresetReadResult::Ok && std::strcmp(candidate.name, name) == 0) {
                slot = i;
                break;
            }
        }
        if (slot == kPidPresetCapacity) return PidPresetStatus::NotFound;
        if (!store_.erase(pid_preset_detail::key(slot))) return PidPresetStatus::StorageFailure;
        char probe[kPidConfigurationRecordCapacity]{};
        std::size_t size = 0;
        const auto result = store_.read(pid_preset_detail::key(slot), probe, sizeof(probe), size);
        return result == PidPresetReadResult::NotFound ? PidPresetStatus::Ok :
               result == PidPresetReadResult::Error ? PidPresetStatus::StorageFailure :
               PidPresetStatus::VerifyFailure;
    }

private:
    [[nodiscard]] PidPresetStatus find(const char* name, PidConfiguration& out) const noexcept {
        for (std::size_t slot = 0; slot < kPidPresetCapacity; ++slot) {
            PidConfiguration candidate{};
            const auto result = pid_preset_detail::read_config(store_, pid_preset_detail::key(slot), candidate);
            if (result == PidPresetReadResult::Error) {
                char probe[kPidConfigurationRecordCapacity]{};
                std::size_t size = 0;
                if (store_.read(pid_preset_detail::key(slot), probe, sizeof(probe), size) !=
                    PidPresetReadResult::Ok) return PidPresetStatus::StorageFailure;
                continue;
            }
            if (result == PidPresetReadResult::Ok && std::strcmp(candidate.name, name) == 0) {
                out = candidate;
                return PidPresetStatus::Ok;
            }
        }
        return PidPresetStatus::NotFound;
    }

    PidPresetKeyValueStore& store_;
};

} // namespace adcs
