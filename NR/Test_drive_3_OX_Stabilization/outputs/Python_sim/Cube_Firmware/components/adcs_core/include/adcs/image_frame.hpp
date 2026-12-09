#pragma once

// Image contract (S6, Sensing-owned): frame view, ownership rules, validation
// and frame-sequence monitoring. Pure C++17, no allocation, no camera driver.
//
// OWNERSHIP AND LIFETIME (the contract every producer and consumer follows)
//   * ImageFrame is a NON-OWNING view. The producer (camera adapter, synthetic
//     source, file replay) owns the pixel buffer.
//   * The producer guarantees that the buffer stays valid and UNCHANGED from the
//     moment it hands the frame to a consumer until that consumer returns.
//   * Consumers process synchronously and NEVER keep the pixel pointer after
//     returning. Everything they return is a plain value type (no pointers into
//     the image). On the ESP32 the adapter therefore does:
//         fb = esp_camera_fb_get(); wrap -> ImageFrame; run vision; esp_camera_fb_return(fb);
//   * A frame that is not handed over (dropped) is simply returned to the driver.
//
// TIME
//   meta.timestamp_us is the CAPTURE instant (exposure) in the declared clock
//   domain, not the processing or transmission time. The physical adapter must
//   document how it derives it from the driver (verified on hardware in S6's
//   hardware step); latency compensation (S8) depends on it.
//
// PIXELS
//   Coordinates (u, v): u to the RIGHT, v DOWN, pixel centres at integers,
//   (0, 0) is the centre of the top-left pixel. Gray8 = one byte per pixel,
//   0 black, 255 white. Only Gray8 is part of contract v1; other formats need a
//   versioned addition (the OV5640/OV3660 grayscale output of esp32-camera is to
//   be confirmed on the delivered camera).

#include <cstddef>
#include <cstdint>
#include <limits>

#include "adcs/data_types.hpp"
#include "adcs/sample_validation.hpp"

namespace adcs {

enum class PixelFormat : std::uint8_t { Gray8 };

// Upper bounds of contract v1 (QVGA/VGA-class images; keeps index arithmetic
// far from overflow on 32-bit targets).
inline constexpr std::uint16_t kMaxImageWidth = 1600;
inline constexpr std::uint16_t kMaxImageHeight = 1200;

struct ImageFrame {
    SampleMeta meta;                       // capture instant, domain, source, validity, epoch
    std::uint32_t frame_id = 0;            // per-epoch sequence number from the producer
    std::uint16_t width = 0;               // pixels
    std::uint16_t height = 0;              // pixels
    std::uint32_t stride_bytes = 0;        // bytes from one row to the next (>= width for Gray8)
    PixelFormat format = PixelFormat::Gray8;
    const std::uint8_t* pixels = nullptr;  // BORROWED (see ownership rules above)
};

[[nodiscard]] inline bool is_declared(PixelFormat f) noexcept {
    switch (f) {
        case PixelFormat::Gray8:
            return true;
    }
    return false;
}

[[nodiscard]] constexpr std::uint32_t bytes_per_pixel(PixelFormat) noexcept { return 1; }

enum class FrameShape : std::uint8_t { Ok, NullPixels, UnknownFormat, BadDimensions, BadStride };

// Shape checks only (no metadata, no time): non-null pixels, declared format,
// 2 <= width <= kMaxImageWidth, 2 <= height <= kMaxImageHeight,
// stride >= width * bytes_per_pixel.
[[nodiscard]] inline FrameShape check_frame_shape(const ImageFrame& f) noexcept {
    if (f.pixels == nullptr) {
        return FrameShape::NullPixels;
    }
    if (!is_declared(f.format)) {
        return FrameShape::UnknownFormat;
    }
    if (f.width < 2 || f.height < 2 || f.width > kMaxImageWidth || f.height > kMaxImageHeight) {
        return FrameShape::BadDimensions;
    }
    if (f.stride_bytes < static_cast<std::uint32_t>(f.width) * bytes_per_pixel(f.format)) {
        return FrameShape::BadStride;
    }
    // Contract images must be addressable on the 32-bit ESP32 too. The last
    // row's byte span must not wrap size_t there, even if a 64-bit host accepts
    // the dimensions. Buffer capacity/lifetime remain the producer's duty.
    constexpr auto max_span = std::numeric_limits<std::uint32_t>::max();
    if (static_cast<std::uint32_t>(f.height - 1u) >
        (max_span - static_cast<std::uint32_t>(f.width)) / f.stride_bytes) {
        return FrameShape::BadStride;
    }
    return FrameShape::Ok;
}

// The S1 ordered checks applied to a frame (Unavailable, InvalidData incl. shape,
// ClockMismatch, FutureTimestamp, Stale, Usable).
[[nodiscard]] inline DataCheck check_image_frame(const ImageFrame& f, const TimeContext& ctx) noexcept {
    return classify_sample(f.meta, check_frame_shape(f) == FrameShape::Ok, ctx);
}

// Pixel access for a frame whose shape is Ok; no bounds checks.
[[nodiscard]] inline std::uint8_t pixel(const ImageFrame& f, std::uint32_t u, std::uint32_t v) noexcept {
    return f.pixels[static_cast<std::size_t>(v) * f.stride_bytes + u];
}

// ---------------------------------------------------------------------------
// Frame sequence monitoring (rate, drops, ordering)
// ---------------------------------------------------------------------------

enum class FrameEvent : std::uint8_t {
    Accepted,      // next frame in order
    AcceptedGap,   // accepted, but frame ids were skipped (frames lost)
    Duplicate,     // same frame id as the last accepted one
    OutOfOrder,    // older frame id, or a timestamp not after the last one
    Rejected       // not Usable as a frame (shape/metadata), see check_image_frame
};

struct FrameSequenceStats {
    std::uint32_t accepted = 0;
    std::uint32_t frames_missed = 0;  // sum of skipped frame ids
    std::uint32_t duplicates = 0;
    std::uint32_t out_of_order = 0;
    std::uint32_t rejected = 0;
    std::uint64_t first_us = 0;
    std::uint64_t last_us = 0;
    std::uint64_t max_interval_us = 0;
};

// Observes the frames actually delivered to the vision pipeline. The measured
// rate is (accepted - 1) / (last - first): the number used for the Level 4
// ">= 15 frames per second" evidence on hardware.
class FrameSequenceMonitor {
public:
    void reset() noexcept { *this = FrameSequenceMonitor{}; }

    FrameEvent observe(const ImageFrame& f, const TimeContext& ctx) noexcept {
        if (check_image_frame(f, ctx) != DataCheck::Usable) {
            ++stats_.rejected;
            return FrameEvent::Rejected;
        }
        if (has_last_) {
            if (f.frame_id == last_id_) {
                ++stats_.duplicates;
                return FrameEvent::Duplicate;
            }
            if (f.frame_id < last_id_ || f.meta.timestamp_us <= stats_.last_us) {
                ++stats_.out_of_order;
                return FrameEvent::OutOfOrder;
            }
        }
        FrameEvent event = FrameEvent::Accepted;
        if (!has_last_) {
            stats_.first_us = f.meta.timestamp_us;
        } else {
            const std::uint32_t skipped = f.frame_id - last_id_ - 1u;
            if (skipped > 0) {
                event = FrameEvent::AcceptedGap;
                const std::uint64_t total = static_cast<std::uint64_t>(stats_.frames_missed) + skipped;
                stats_.frames_missed = total > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<std::uint32_t>(total);
            }
            const std::uint64_t interval = f.meta.timestamp_us - stats_.last_us;
            if (interval > stats_.max_interval_us) {
                stats_.max_interval_us = interval;
            }
        }
        has_last_ = true;
        last_id_ = f.frame_id;
        stats_.last_us = f.meta.timestamp_us;
        ++stats_.accepted;
        return event;
    }

    [[nodiscard]] const FrameSequenceStats& stats() const noexcept { return stats_; }

    // Frames per second over the observed span; 0 with fewer than two frames.
    [[nodiscard]] double measured_rate_hz() const noexcept {
        if (stats_.accepted < 2 || stats_.last_us <= stats_.first_us) {
            return 0.0;
        }
        return static_cast<double>(stats_.accepted - 1) * 1e6 / static_cast<double>(stats_.last_us - stats_.first_us);
    }

private:
    FrameSequenceStats stats_{};
    bool has_last_ = false;
    std::uint32_t last_id_ = 0;
};

}  // namespace adcs
