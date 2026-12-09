#include "adcs_runtime/features/camera/camera_capture.hpp"

#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "driver/ledc.h"
#include "freertos/task.h"

#include <cstring>

namespace adcs_runtime {
namespace {
constexpr const char* tag = "adcs_camera";
constexpr std::size_t kCameraFrameCapacity = 48U * 1024U;
constexpr std::uint32_t kCameraCaptureIntervalMs = 250;

std::uint32_t camera_crc32(const std::uint8_t* bytes, std::size_t size) {
    std::uint32_t crc = 0xffffffffU;
    for (std::size_t i = 0; i < size; ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1U) ^
                (0xedb88320U & static_cast<std::uint32_t>(-static_cast<std::int32_t>(crc & 1U)));
        }
    }
    return ~crc;
}
}  // namespace

bool CameraCapture::initialize(SemaphoreHandle_t frame_lock, const std::atomic<bool>* runtime_ready) {
    frame_lock_ = frame_lock;
    runtime_ready_ = runtime_ready;
    jpeg_ = static_cast<std::uint8_t*>(heap_caps_malloc(
        kCameraFrameCapacity, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!jpeg_) {
        ESP_LOGW(tag, "camera disabled: no PSRAM frame staging buffer");
        return false;
    }
    camera_config_t config{};
    config.pin_pwdn = -1; config.pin_reset = -1; config.pin_xclk = 10;
    config.pin_sccb_sda = 40; config.pin_sccb_scl = 39;
    config.pin_d7 = 48; config.pin_d6 = 11; config.pin_d5 = 12; config.pin_d4 = 14;
    config.pin_d3 = 16; config.pin_d2 = 18; config.pin_d1 = 17; config.pin_d0 = 15;
    config.pin_vsync = 38; config.pin_href = 47; config.pin_pclk = 13;
    config.xclk_freq_hz = 20'000'000;
    config.ledc_timer = LEDC_TIMER_0; config.ledc_channel = LEDC_CHANNEL_0;
    config.pixel_format = PIXFORMAT_JPEG; config.frame_size = FRAMESIZE_QQVGA;
    config.jpeg_quality = 14; config.fb_count = 1;
    // The camera driver's width*height/5 default is only 3,840 bytes at
    // QQVGA and can emit FB-OVF for ordinary scenes. Match the staging limit.
    config.jpeg_buffer_size = kCameraFrameCapacity;
    config.fb_location = CAMERA_FB_IN_PSRAM; config.grab_mode = CAMERA_GRAB_LATEST;
    const auto result = esp_camera_init(&config);
    if (result != ESP_OK) {
        ESP_LOGW(tag, "camera disabled: initialization failed: 0x%x", static_cast<unsigned>(result));
        heap_caps_free(jpeg_); jpeg_ = nullptr;
        return false;
    }
    ready_ = true;
    ESP_LOGI(tag, "OV5640 camera ready at QQVGA JPEG; stream cap=%u bytes",
             static_cast<unsigned>(kCameraFrameCapacity));
    return true;
}

void CameraCapture::deinitialize() noexcept {
    if (ready_.exchange(false)) esp_camera_deinit();
    has_frame_ = false;
    if (jpeg_) heap_caps_free(jpeg_);
    jpeg_ = nullptr;
    frame_ = {};
    frame_lock_ = nullptr;
    runtime_ready_ = nullptr;
    frame_id_ = 0;
}

bool CameraCapture::available() const noexcept {
    return ready_.load() && has_frame_.load();
}

const adcs_tmtc::CameraFrameView* CameraCapture::lock_latest() noexcept {
    if (!available() || !frame_lock_ || xSemaphoreTake(frame_lock_, 0) != pdTRUE) return nullptr;
    return &frame_;
}

void CameraCapture::unlock_latest() noexcept {
    if (frame_lock_) xSemaphoreGive(frame_lock_);
}

void CameraCapture::capture_task(void* context) {
    auto& self = *static_cast<CameraCapture*>(context);
    while (self.runtime_ready_ && !self.runtime_ready_->load()) vTaskDelay(1);
    for (;;) {
        if (!self.capture_one()) ESP_LOGW(tag, "camera frame capture failed or was rejected");
        vTaskDelay(pdMS_TO_TICKS(kCameraCaptureIntervalMs));
    }
}

bool CameraCapture::capture_one() {
    camera_fb_t* frame = esp_camera_fb_get();
    if (!frame) return false;
    bool accepted = false;
    if (frame->format == PIXFORMAT_JPEG && frame->len >= 4 && frame->len <= kCameraFrameCapacity &&
        frame->width >= 2 && frame->width <= 640 && frame->height >= 2 && frame->height <= 640 &&
        frame->buf[0] == 0xffU && frame->buf[1] == 0xd8U &&
        frame->buf[frame->len - 2] == 0xffU && frame->buf[frame->len - 1] == 0xd9U &&
        frame_lock_ && xSemaphoreTake(frame_lock_, pdMS_TO_TICKS(20)) == pdTRUE) {
        std::memcpy(jpeg_, frame->buf, frame->len);
        if (++frame_id_ == 0) ++frame_id_;
        const auto capture_us = static_cast<std::uint64_t>(frame->timestamp.tv_sec) * 1'000'000ULL +
                                static_cast<std::uint64_t>(frame->timestamp.tv_usec);
        frame_ = {frame_id_, capture_us, static_cast<std::uint16_t>(frame->width),
                  static_cast<std::uint16_t>(frame->height), jpeg_, frame->len,
                  camera_crc32(jpeg_, frame->len)};
        has_frame_ = true;
        accepted = true;
        xSemaphoreGive(frame_lock_);
    }
    esp_camera_fb_return(frame);
    return accepted;
}

}  // namespace adcs_runtime
