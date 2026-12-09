#pragma once

#include "adcs/pid_preset_catalog.hpp"
#include "nvs.h"

namespace adcs_runtime {

// NVS-backed atomic key/value adapter for the portable five-profile catalog.
// Call open() after NVS flash initialization; this class never erases the NVS
// partition or recovers by deleting user data.
class PidPresetNvsStore final : public adcs::PidPresetKeyValueStore {
public:
    PidPresetNvsStore() = default;
    ~PidPresetNvsStore() override;
    PidPresetNvsStore(const PidPresetNvsStore&) = delete;
    PidPresetNvsStore& operator=(const PidPresetNvsStore&) = delete;

    [[nodiscard]] bool open() noexcept;
    [[nodiscard]] bool available() const noexcept { return opened_; }

    [[nodiscard]] adcs::PidPresetReadResult read(const char* key, char* value,
        std::size_t capacity, std::size_t& value_size) const noexcept override;
    [[nodiscard]] bool write(const char* key, const char* value,
        std::size_t value_size) noexcept override;
    [[nodiscard]] bool erase(const char* key) noexcept override;

private:
    nvs_handle_t handle_ = 0;
    bool opened_ = false;
};

} // namespace adcs_runtime
