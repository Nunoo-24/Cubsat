#include "adcs/pid_configuration.hpp"
#include <cstdio>
#include <cstring>
#include <map>
#include <string>

namespace {
int failures = 0;
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #x); ++failures; } } while (false)

class MemoryStore final : public adcs::PidConfigKeyValueStore {
public:
    bool get(const char* key, char* value, std::size_t capacity,
             std::size_t& value_size) const noexcept override {
        const auto found = values.find(key);
        if (found == values.end() || found->second.size() > capacity) return false;
        value_size = found->second.size();
        std::memcpy(value, found->second.data(), value_size);
        return true;
    }
    bool put(const char* key, const char* value, std::size_t value_size) noexcept override {
        if (fail_key == key) return false;
        values[key] = std::string(value, value_size);
        return true;
    }
    std::map<std::string, std::string> values;
    std::string fail_key;
};
}

int main() {
    using namespace adcs;
    PidConfiguration balanced;
    std::strcpy(balanced.name, "Balanced - lab");
    balanced.kp_rpm_per_rad = 0.08;
    balanced.ki_rpm_per_rad_s = 0.0;
    balanced.kd_rpm_s_per_rad = 0.06;
    CHECK(pid_configuration_ok(balanced));

    PidConfiguration invalid = balanced;
    invalid.kp_rpm_per_rad = 6000.1;
    CHECK(!pid_configuration_ok(invalid));
    invalid = balanced;
    invalid.ki_rpm_per_rad_s = -0.001;
    CHECK(!pid_configuration_ok(invalid));
    invalid = balanced;
    invalid.kd_rpm_s_per_rad = std::numeric_limits<double>::quiet_NaN();
    CHECK(!pid_configuration_ok(invalid));
    invalid = balanced;
    invalid.schema_version = 1;
    CHECK(!pid_configuration_ok(invalid));
    invalid = balanced;
    std::strcpy(invalid.name, "Bad|name");
    CHECK(!pid_configuration_ok(invalid));

    MemoryStore store;
    CHECK(!load_pid_configuration(store).available);
    PidConfiguration saved;
    CHECK(save_pid_configuration(store, balanced, &saved) == PidConfigSaveStatus::Saved);
    CHECK(saved.generation == 1 && saved.name == std::string("Balanced - lab"));
    auto loaded = load_pid_configuration(store);
    CHECK(loaded.available && !loaded.used_fallback && loaded.slot == 0);
    CHECK(loaded.configuration.generation == 1 && loaded.configuration.kp_rpm_per_rad == balanced.kp_rpm_per_rad);

    PidConfiguration precision = balanced;
    std::strcpy(precision.name, "Precision");
    precision.kp_rpm_per_rad = 0.12;
    CHECK(save_pid_configuration(store, precision, &saved) == PidConfigSaveStatus::Saved);
    CHECK(saved.generation == 2 && saved.name == std::string("Precision"));
    loaded = load_pid_configuration(store);
    CHECK(loaded.available && !loaded.used_fallback && loaded.slot == 1);
    CHECK(loaded.configuration.generation == 2 && loaded.configuration.kp_rpm_per_rad == precision.kp_rpm_per_rad);

    // Failure to replace the active marker leaves generation 2 active.
    PidConfiguration responsive = precision;
    std::strcpy(responsive.name, "Responsive");
    responsive.kp_rpm_per_rad = 0.2;
    store.fail_key = "pid_cfg_active";
    CHECK(save_pid_configuration(store, responsive) == PidConfigSaveStatus::StorageFailure);
    loaded = load_pid_configuration(store);
    CHECK(loaded.available && !loaded.used_fallback && loaded.configuration.name == std::string("Precision"));

    // The newest unreferenced slot recovers if the old active record is corrupt.
    store.fail_key.clear();
    store.values["pid_cfg_1"] = "corrupt";
    loaded = load_pid_configuration(store);
    CHECK(loaded.available && loaded.used_fallback && loaded.slot == 0);
    CHECK(loaded.configuration.name == std::string("Responsive") && loaded.configuration.generation == 3);

    // A failed record write never changes the active selection.
    store.fail_key = "pid_cfg_1";
    PidConfiguration aggressive = balanced;
    std::strcpy(aggressive.name, "Aggressive");
    CHECK(save_pid_configuration(store, aggressive) == PidConfigSaveStatus::StorageFailure);
    loaded = load_pid_configuration(store);
    CHECK(loaded.available && loaded.used_fallback && loaded.configuration.name == std::string("Responsive"));
    return failures ? 1 : 0;
}
