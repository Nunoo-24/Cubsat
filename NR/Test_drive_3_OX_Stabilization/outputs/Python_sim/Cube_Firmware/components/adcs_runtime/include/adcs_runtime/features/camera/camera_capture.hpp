#pragma once

// Owns camera capture and a bounded latest-frame buffer for telemetry readers.
#include "adcs_tmtc/session.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace adcs_runtime {

class CameraCapture {
public:
    bool initialize(SemaphoreHandle_t frame_lock, const std::atomic<bool>* runtime_ready);
    void deinitialize() noexcept;
    bool available() const noexcept;
    const adcs_tmtc::CameraFrameView* lock_latest() noexcept;
    void unlock_latest() noexcept;
    static void capture_task(void* context);

private:
    bool capture_one();

    SemaphoreHandle_t frame_lock_ = nullptr;
    const std::atomic<bool>* runtime_ready_ = nullptr;
    std::uint8_t* jpeg_ = nullptr;
    adcs_tmtc::CameraFrameView frame_{};
    std::uint32_t frame_id_ = 0;
    std::atomic<bool> ready_{false};
    std::atomic<bool> has_frame_{false};
};

}  // namespace adcs_runtime
