#include "adcs_runtime/features/pid/pid_preset_nvs_store.hpp"

#include <cstring>

// Stores validated named PID presets in the Cube's nonvolatile key/value store.
namespace adcs_runtime {
namespace {
constexpr const char* kNamespace = "adcs_pid";
}

PidPresetNvsStore::~PidPresetNvsStore() {
    if (opened_) nvs_close(handle_);
}

bool PidPresetNvsStore::open() noexcept {
    if (opened_) return true;
    opened_ = nvs_open(kNamespace, NVS_READWRITE, &handle_) == ESP_OK;
    return opened_;
}

adcs::PidPresetReadResult PidPresetNvsStore::read(const char* key, char* value,
        std::size_t capacity, std::size_t& value_size) const noexcept {
    value_size = 0;
    if (!opened_ || !key || !value || capacity == 0) return adcs::PidPresetReadResult::Error;
    std::size_t required = 0;
    const auto status = nvs_get_blob(handle_, key, nullptr, &required);
    if (status == ESP_ERR_NVS_NOT_FOUND) return adcs::PidPresetReadResult::NotFound;
    if (status != ESP_OK || required == 0 || required > capacity)
        return adcs::PidPresetReadResult::Error;
    if (nvs_get_blob(handle_, key, value, &required) != ESP_OK)
        return adcs::PidPresetReadResult::Error;
    value_size = required;
    return adcs::PidPresetReadResult::Ok;
}

bool PidPresetNvsStore::write(const char* key, const char* value,
        std::size_t value_size) noexcept {
    if (!opened_ || !key || !value || value_size == 0) return false;
    return nvs_set_blob(handle_, key, value, value_size) == ESP_OK && nvs_commit(handle_) == ESP_OK;
}

bool PidPresetNvsStore::erase(const char* key) noexcept {
    if (!opened_ || !key) return false;
    const auto status = nvs_erase_key(handle_, key);
    if (status != ESP_OK && status != ESP_ERR_NVS_NOT_FOUND) return false;
    return nvs_commit(handle_) == ESP_OK;
}

} // namespace adcs_runtime
