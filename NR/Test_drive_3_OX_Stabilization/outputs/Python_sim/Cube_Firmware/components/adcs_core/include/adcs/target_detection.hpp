#pragma once

// Target detection (S7, Sensing-owned): finds the black dot in a Gray8 frame.
//
//   1. histogram -> background level B (median) and dark level D (the darkest
//      `min_area_px / 2` pixels); contrast B - D below the limit -> LowContrast
//   2. threshold T = D + threshold_fraction * (B - D)
//   3. one pass of run-length connected-component labelling (8-connected) with
//      union-find, accumulating per component: area, bounding box, border
//      contact and the intensity-weighted centroid (weight T - I, sub-pixel)
//   4. candidates: area range, no border contact, bounding-box aspect, fill
//   5. LOCAL contrast of the largest candidates (up to kMaxVerified): mean of
//      the surrounding light pixels minus the mean of the blob must reach
//      min_local_contrast. This rejects dark speckle produced by illumination
//      gradients, vignetting and noise when no real dot is present.
//   6. the largest verified candidate wins; a second verified one with
//      >= ambiguity_ratio of its area makes the result Ambiguous (never a
//      guess between two dots)
// The criteria follow the simulator's detector (Simulator/vision.py
// detect_point) so both paths agree on what a target is.
//
// Memory: a caller-owned DetectionWorkspace with FIXED capacities (no heap).
// Capacity exhaustion is reported (TooManyCandidates), never undefined.
// The frame is only read during the call (image_frame.hpp ownership rules); the
// result holds no pointer into it.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "adcs/image_frame.hpp"

namespace adcs {

enum class TargetStatus : std::uint8_t {
    Detected,
    NotFound,           // no component passed the candidate criteria
    Ambiguous,          // two similar candidates: refusing to choose
    LowContrast,        // nothing dark enough relative to the background
    TooManyCandidates,  // workspace capacity exceeded (textured / noisy image)
    InvalidFrame        // frame not Usable (shape, metadata or time)
};

struct DetectionConfig {
    double min_contrast = 40.0;       // grey levels between background and dot
    double threshold_fraction = 0.5;  // position of T between D and B
    std::uint32_t min_area_px = 5;
    double max_area_fraction = 0.04;    // of the image area
    bool reject_border_contact = true;  // a partially visible dot is not centred reliably
    double min_aspect = 0.4;            // bounding-box width / height
    double max_aspect = 2.5;
    double min_fill = 0.35;            // area / bounding-box area (disk: pi/4)
    double min_local_contrast = 40.0;  // surrounding light mean - blob mean, grey levels
    double ambiguity_ratio = 0.7;      // second / best area
};

[[nodiscard]] inline bool detection_config_ok(const DetectionConfig& c) noexcept {
    return c.min_contrast > 0.0 && c.min_contrast < 255.0 && c.threshold_fraction > 0.0 && c.threshold_fraction < 1.0 &&
           c.min_area_px >= 1 && c.max_area_fraction > 0.0 && c.max_area_fraction <= 1.0 && c.min_aspect > 0.0 &&
           c.max_aspect >= c.min_aspect && std::isfinite(c.max_aspect) && c.min_fill >= 0.0 && c.min_fill <= 1.0 &&
           c.min_local_contrast > 0.0 && c.min_local_contrast < 255.0 && c.ambiguity_ratio > 0.0 &&
           c.ambiguity_ratio <= 1.0;
}

struct TargetDetection {
    TargetStatus status = TargetStatus::InvalidFrame;
    double u_px = 0.0;  // intensity-weighted centroid (valid when Detected)
    double v_px = 0.0;
    std::uint32_t area_px = 0;
    double fill = 0.0;
    double background_level = 0.0;  // B
    double dark_level = 0.0;        // D
    double threshold = 0.0;         // T
    double local_contrast = 0.0;    // of the detected blob, grey levels
    double confidence = 0.0;        // heuristic in [0, 1], NOT a probability
    std::uint32_t components = 0;   // connected components found
    std::uint32_t candidates = 0;   // components passing the criteria
};

// Fixed-capacity scratch memory (about 20 kB). Allocate it statically on the
// ESP32 and reuse it for every frame. Its contents are internal and carry no
// meaning between calls.
struct DetectionWorkspace {
    static constexpr std::size_t kMaxRunsPerRow = 256;
    static constexpr std::size_t kMaxComponents = 256;
    static constexpr std::size_t kMaxVerified = 8;  // largest candidates checked for local contrast

    struct Run {
        std::uint16_t start = 0;
        std::uint16_t end = 0;  // inclusive
        std::uint16_t label = 0;
    };
    struct Component {
        std::uint32_t area = 0;
        double weight = 0.0;
        double weighted_u = 0.0;
        double weighted_v = 0.0;
        double level_sum = 0.0;
        std::uint16_t min_u = 0;
        std::uint16_t max_u = 0;
        std::uint16_t min_v = 0;
        std::uint16_t max_v = 0;
        bool touches_border = false;
    };

    std::array<std::uint32_t, 256> histogram{};
    std::array<Run, kMaxRunsPerRow> previous{};
    std::array<Run, kMaxRunsPerRow> current{};
    std::array<std::uint16_t, kMaxComponents> parent{};
    std::array<Component, kMaxComponents> components{};
};

namespace detection_detail {

using Run = DetectionWorkspace::Run;
using Component = DetectionWorkspace::Component;

[[nodiscard]] inline std::uint16_t find(DetectionWorkspace& ws, std::uint16_t a) noexcept {
    while (ws.parent[a] != a) {
        ws.parent[a] = ws.parent[ws.parent[a]];  // path halving
        a = ws.parent[a];
    }
    return a;
}

inline void merge(Component& into, const Component& from) noexcept {
    into.area += from.area;
    into.weight += from.weight;
    into.weighted_u += from.weighted_u;
    into.weighted_v += from.weighted_v;
    into.level_sum += from.level_sum;
    into.min_u = into.min_u < from.min_u ? into.min_u : from.min_u;
    into.max_u = into.max_u > from.max_u ? into.max_u : from.max_u;
    into.min_v = into.min_v < from.min_v ? into.min_v : from.min_v;
    into.max_v = into.max_v > from.max_v ? into.max_v : from.max_v;
    into.touches_border = into.touches_border || from.touches_border;
}

// Joins two labels; the smaller index stays root (deterministic).
inline void unite(DetectionWorkspace& ws, std::uint16_t a, std::uint16_t b) noexcept {
    const std::uint16_t ra = find(ws, a);
    const std::uint16_t rb = find(ws, b);
    if (ra == rb) {
        return;
    }
    const std::uint16_t root = ra < rb ? ra : rb;
    const std::uint16_t other = ra < rb ? rb : ra;
    ws.parent[other] = root;
    merge(ws.components[root], ws.components[other]);
    ws.components[other] = Component{};
}

[[nodiscard]] inline TargetDetection detect(const ImageFrame& f, const DetectionConfig& cfg,
                                            DetectionWorkspace& ws) noexcept {
    TargetDetection out;
    if (!detection_config_ok(cfg) || check_frame_shape(f) != FrameShape::Ok) {
        out.status = TargetStatus::InvalidFrame;
        return out;
    }
    const std::uint32_t w = f.width;
    const std::uint32_t h = f.height;
    const std::uint32_t total = w * h;

    // 1. Histogram, background (median) and dark level.
    ws.histogram.fill(0);
    for (std::uint32_t v = 0; v < h; ++v) {
        const std::uint8_t* row = f.pixels + static_cast<std::size_t>(v) * f.stride_bytes;
        for (std::uint32_t u = 0; u < w; ++u) {
            ++ws.histogram[row[u]];
        }
    }
    const std::uint32_t dark_count = cfg.min_area_px / 2u > 0u ? cfg.min_area_px / 2u : 1u;
    std::uint32_t cumulative = 0;
    int dark = -1;
    int median = -1;
    for (int level = 0; level < 256; ++level) {
        cumulative += ws.histogram[static_cast<std::size_t>(level)];
        if (dark < 0 && cumulative >= dark_count) {
            dark = level;
        }
        if (median < 0 && 2u * cumulative >= total) {
            median = level;
        }
    }
    out.background_level = static_cast<double>(median);
    out.dark_level = static_cast<double>(dark);
    if (out.background_level - out.dark_level < cfg.min_contrast) {
        out.status = TargetStatus::LowContrast;
        return out;
    }
    out.threshold = out.dark_level + cfg.threshold_fraction * (out.background_level - out.dark_level);

    // 2./3. Run-length labelling, 8-connected.
    std::uint32_t labels = 0;
    std::size_t previous_count = 0;
    for (std::uint32_t v = 0; v < h; ++v) {
        const std::uint8_t* row = f.pixels + static_cast<std::size_t>(v) * f.stride_bytes;
        std::size_t current_count = 0;
        std::uint32_t u = 0;
        while (u < w) {
            if (static_cast<double>(row[u]) >= out.threshold) {
                ++u;
                continue;
            }
            if (current_count == DetectionWorkspace::kMaxRunsPerRow) {
                out.status = TargetStatus::TooManyCandidates;
                out.components = labels;
                return out;
            }
            Run run;
            run.start = static_cast<std::uint16_t>(u);
            Component c;
            c.min_u = static_cast<std::uint16_t>(u);
            c.min_v = static_cast<std::uint16_t>(v);
            c.max_v = static_cast<std::uint16_t>(v);
            while (u < w && static_cast<double>(row[u]) < out.threshold) {
                const double weight = out.threshold - static_cast<double>(row[u]);
                ++c.area;
                c.weight += weight;
                c.weighted_u += weight * static_cast<double>(u);
                c.weighted_v += weight * static_cast<double>(v);
                c.level_sum += static_cast<double>(row[u]);
                ++u;
            }
            run.end = static_cast<std::uint16_t>(u - 1u);
            c.max_u = run.end;
            c.touches_border = run.start == 0 || run.end == w - 1u || v == 0 || v == h - 1u;
            // Connect to overlapping runs of the previous row (8-connectivity).
            bool labelled = false;
            for (std::size_t i = 0; i < previous_count; ++i) {
                const Run& p = ws.previous[i];
                if (static_cast<std::uint32_t>(p.start) <= static_cast<std::uint32_t>(run.end) + 1u &&
                    static_cast<std::uint32_t>(p.end) + 1u >= static_cast<std::uint32_t>(run.start)) {
                    if (!labelled) {
                        run.label = find(ws, p.label);
                        labelled = true;
                    } else {
                        unite(ws, run.label, p.label);
                        run.label = find(ws, run.label);
                    }
                }
            }
            if (!labelled) {
                if (labels == DetectionWorkspace::kMaxComponents) {
                    out.status = TargetStatus::TooManyCandidates;
                    out.components = labels;
                    return out;
                }
                run.label = static_cast<std::uint16_t>(labels);
                ws.parent[labels] = static_cast<std::uint16_t>(labels);
                ws.components[labels] = Component{};
                ++labels;
            }
            Component& root = ws.components[find(ws, run.label)];
            if (root.area == 0) {
                root = c;
            } else {
                merge(root, c);
            }
            ws.current[current_count++] = run;
        }
        for (std::size_t i = 0; i < current_count; ++i) {
            ws.previous[i] = ws.current[i];
        }
        previous_count = current_count;
    }

    // 4. Shape candidates; keep the kMaxVerified largest (descending area,
    // lower index first on equal area).
    const double max_area = cfg.max_area_fraction * static_cast<double>(total);
    std::array<std::uint16_t, DetectionWorkspace::kMaxVerified> top{};
    std::size_t top_count = 0;
    for (std::uint32_t i = 0; i < labels; ++i) {
        if (ws.parent[i] != i) {
            continue;
        }
        ++out.components;
        const Component& c = ws.components[i];
        const double bw = static_cast<double>(c.max_u - c.min_u) + 1.0;
        const double bh = static_cast<double>(c.max_v - c.min_v) + 1.0;
        const double fill = static_cast<double>(c.area) / (bw * bh);
        const double aspect = bw / bh;
        const bool ok = c.area >= cfg.min_area_px && static_cast<double>(c.area) <= max_area &&
                        !(cfg.reject_border_contact && c.touches_border) && aspect >= cfg.min_aspect &&
                        aspect <= cfg.max_aspect && fill >= cfg.min_fill;
        if (!ok) {
            continue;
        }
        ++out.candidates;
        std::size_t pos = top_count;
        while (pos > 0 && ws.components[top[pos - 1]].area < c.area) {
            --pos;
        }
        if (pos >= DetectionWorkspace::kMaxVerified) {
            continue;
        }
        const std::size_t last = top_count < DetectionWorkspace::kMaxVerified ? top_count : top_count - 1;
        for (std::size_t k = last; k > pos; --k) {
            top[k] = top[k - 1];
        }
        top[pos] = static_cast<std::uint16_t>(i);
        if (top_count < DetectionWorkspace::kMaxVerified) {
            ++top_count;
        }
    }

    // 5. Local contrast: light pixels (>= T) in the bounding box grown by its
    // own size (at least 2 px) on every side, versus the blob's mean level.
    std::uint32_t best = 0;
    std::uint32_t second = 0;
    int best_index = -1;
    double best_contrast = 0.0;
    for (std::size_t k = 0; k < top_count; ++k) {
        const Component& c = ws.components[top[k]];
        const std::uint32_t margin_u = std::max<std::uint32_t>(2u, static_cast<std::uint32_t>(c.max_u - c.min_u) + 1u);
        const std::uint32_t margin_v = std::max<std::uint32_t>(2u, static_cast<std::uint32_t>(c.max_v - c.min_v) + 1u);
        const std::uint32_t u0 = c.min_u > margin_u ? c.min_u - margin_u : 0u;
        const std::uint32_t v0 = c.min_v > margin_v ? c.min_v - margin_v : 0u;
        const std::uint32_t u1 = std::min<std::uint32_t>(w - 1u, static_cast<std::uint32_t>(c.max_u) + margin_u);
        const std::uint32_t v1 = std::min<std::uint32_t>(h - 1u, static_cast<std::uint32_t>(c.max_v) + margin_v);
        double light_sum = 0.0;
        std::uint32_t light_count = 0;
        for (std::uint32_t v = v0; v <= v1; ++v) {
            const std::uint8_t* row = f.pixels + static_cast<std::size_t>(v) * f.stride_bytes;
            for (std::uint32_t u = u0; u <= u1; ++u) {
                if (static_cast<double>(row[u]) >= out.threshold) {
                    light_sum += static_cast<double>(row[u]);
                    ++light_count;
                }
            }
        }
        if (light_count == 0) {
            continue;
        }
        const double local = light_sum / static_cast<double>(light_count) - c.level_sum / static_cast<double>(c.area);
        if (local < cfg.min_local_contrast) {
            continue;
        }
        if (c.area > best) {
            second = best;
            best = c.area;
            best_index = static_cast<int>(top[k]);
            best_contrast = local;
        } else if (c.area > second) {
            second = c.area;
        }
    }

    // 6. Decision.
    if (best_index < 0) {
        out.status = TargetStatus::NotFound;
        return out;
    }
    if (second > 0 && static_cast<double>(second) >= cfg.ambiguity_ratio * static_cast<double>(best)) {
        out.status = TargetStatus::Ambiguous;
        return out;
    }
    const Component& c = ws.components[static_cast<std::size_t>(best_index)];
    const double bw = static_cast<double>(c.max_u - c.min_u) + 1.0;
    const double bh = static_cast<double>(c.max_v - c.min_v) + 1.0;
    out.status = TargetStatus::Detected;
    out.u_px = c.weighted_u / c.weight;
    out.v_px = c.weighted_v / c.weight;
    out.area_px = c.area;
    out.fill = static_cast<double>(c.area) / (bw * bh);
    out.local_contrast = best_contrast;
    // Heuristic confidence: disk-like fill, contrast margin and uniqueness.
    const double fill_score = std::min(1.0, out.fill / 0.785398);
    const double contrast_score = std::min(1.0, best_contrast / (2.0 * cfg.min_local_contrast));
    const double uniqueness = 1.0 - static_cast<double>(second) / static_cast<double>(best);
    out.confidence = fill_score * contrast_score * uniqueness;
    return out;
}

}  // namespace detection_detail

[[nodiscard]] inline TargetDetection detect_target(const ImageFrame& frame, const DetectionConfig& config,
                                                   DetectionWorkspace& workspace) noexcept {
    return detection_detail::detect(frame, config, workspace);
}

}  // namespace adcs
