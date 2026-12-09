#include "adcs/pid_preset_catalog.hpp"
#include <array>
#include <cstdio>
#include <cstring>
#include <string>

namespace {
int failures = 0;
#define REQUIRE(x) do { if (!(x)) { std::fprintf(stderr,"line %d: %s\n",__LINE__,#x); ++failures; } } while(false)

class MemoryStore final : public adcs::PidPresetKeyValueStore {
public:
    struct Entry { std::string key; std::string value; bool used = false; };
    mutable const char* fail_read_key = nullptr;
    const char* fail_write_key = nullptr;
    const char* fail_erase_key = nullptr;
    std::array<Entry, 6> entries{};

    adcs::PidPresetReadResult read(const char* key, char* value, std::size_t capacity,
                                   std::size_t& value_size) const noexcept override {
        value_size = 0;
        if (fail_read_key && std::strcmp(key, fail_read_key) == 0)
            return adcs::PidPresetReadResult::Error;
        for (const auto& entry : entries) {
            if (!entry.used || entry.key != key) continue;
            if (entry.value.size() > capacity) return adcs::PidPresetReadResult::Error;
            std::memcpy(value, entry.value.data(), entry.value.size());
            value_size = entry.value.size();
            return adcs::PidPresetReadResult::Ok;
        }
        return adcs::PidPresetReadResult::NotFound;
    }

    bool write(const char* key, const char* value, std::size_t value_size) noexcept override {
        if (fail_write_key && std::strcmp(key, fail_write_key) == 0) return false;
        for (auto& entry : entries) {
            if (entry.used && entry.key == key) {
                entry.value.assign(value, value_size);
                return true;
            }
        }
        for (auto& entry : entries) {
            if (!entry.used) {
                entry.key = key;
                entry.value.assign(value, value_size);
                entry.used = true;
                return true;
            }
        }
        return false;
    }

    bool erase(const char* key) noexcept override {
        if (fail_erase_key && std::strcmp(key, fail_erase_key) == 0) return false;
        for (auto& entry : entries) {
            if (entry.used && entry.key == key) {
                entry = {};
                return true;
            }
        }
        return true;
    }
};

adcs::PidConfiguration preset(const char* name, double kp = 0.08) {
    adcs::PidConfiguration config{};
    std::snprintf(config.name, sizeof(config.name), "%s", name);
    config.kp_rpm_per_rad = kp;
    return config;
}

void capacity_update_and_recovery() {
    MemoryStore store;
    adcs::PidPresetCatalog catalog(store);
    adcs::PidPresetList list;
    REQUIRE(catalog.list(list) == adcs::PidPresetStatus::Ok && list.count == 0);

    const char* names[] = {"Default", "Gentle", "Test 3", "Test 4", "Test 5"};
    for (const auto* name : names) {
        adcs::PidConfiguration saved;
        REQUIRE(catalog.save(preset(name), &saved) == adcs::PidPresetStatus::Ok);
        REQUIRE(saved.generation == 1 && std::strcmp(saved.name, name) == 0);
    }
    REQUIRE(catalog.list(list) == adcs::PidPresetStatus::Ok && list.count == adcs::kPidPresetCapacity);
    REQUIRE(catalog.save(preset("Sixth")) == adcs::PidPresetStatus::Full);

    adcs::PidConfiguration updated;
    REQUIRE(catalog.save(preset("Test 3", 0.12), &updated) == adcs::PidPresetStatus::Ok);
    REQUIRE(updated.generation == 2 && updated.kp_rpm_per_rad == 0.12);
    REQUIRE(catalog.list(list) == adcs::PidPresetStatus::Ok && list.count == 5);

    adcs::PidConfiguration activated;
    REQUIRE(catalog.activate("Test 3", &activated) == adcs::PidPresetStatus::Ok);
    REQUIRE(activated.generation == 2 && activated.kp_rpm_per_rad == 0.12);

    // A fresh catalog instance models reboot. Active is stored independently
    // from the catalog row and is recoverable even if that row is later lost.
    adcs::PidPresetCatalog after_reboot(store);
    adcs::PidPresetActive active;
    REQUIRE(after_reboot.load_active(active) == adcs::PidPresetStatus::Ok);
    REQUIRE(active.available && std::strcmp(active.configuration.name, "Test 3") == 0);
    REQUIRE(store.erase("pid_preset_2"));
    REQUIRE(after_reboot.load_active(active) == adcs::PidPresetStatus::Ok);
    REQUIRE(active.configuration.kp_rpm_per_rad == 0.12);
    REQUIRE(after_reboot.erase("Test 3") == adcs::PidPresetStatus::ActivePreset);

    REQUIRE(after_reboot.erase("Gentle") == adcs::PidPresetStatus::Ok);
    REQUIRE(after_reboot.erase("Gentle") == adcs::PidPresetStatus::NotFound);
    REQUIRE(after_reboot.save(preset("Sixth")) == adcs::PidPresetStatus::Ok);
    REQUIRE(after_reboot.save(preset("Spare")) == adcs::PidPresetStatus::Ok);
    REQUIRE(after_reboot.list(list) == adcs::PidPresetStatus::Ok && list.count == 5);
    REQUIRE(after_reboot.save(preset("Overflow")) == adcs::PidPresetStatus::Full);
}

void validation_and_storage_failures() {
    MemoryStore store;
    adcs::PidPresetCatalog catalog(store);
    REQUIRE(catalog.save(preset(" bad")) == adcs::PidPresetStatus::InvalidConfiguration);
    REQUIRE(catalog.activate("missing") == adcs::PidPresetStatus::NotFound);
    REQUIRE(catalog.erase("missing") == adcs::PidPresetStatus::NotFound);

    store.fail_write_key = "pid_preset_0";
    REQUIRE(catalog.save(preset("NoWrite")) == adcs::PidPresetStatus::StorageFailure);
    store.fail_write_key = nullptr;
    REQUIRE(catalog.save(preset("Good")) == adcs::PidPresetStatus::Ok);

    store.fail_write_key = adcs::kPidPresetActiveKey;
    REQUIRE(catalog.activate("Good") == adcs::PidPresetStatus::StorageFailure);
    store.fail_write_key = nullptr;
    REQUIRE(catalog.activate("Good") == adcs::PidPresetStatus::Ok);

    store.fail_read_key = adcs::kPidPresetActiveKey;
    adcs::PidPresetActive active;
    REQUIRE(catalog.load_active(active) == adcs::PidPresetStatus::StorageFailure);
    REQUIRE(catalog.erase("Good") == adcs::PidPresetStatus::StorageFailure);
}
} // namespace

int main() {
    capacity_update_and_recovery();
    validation_and_storage_failures();
    return failures ? 1 : 0;
}
