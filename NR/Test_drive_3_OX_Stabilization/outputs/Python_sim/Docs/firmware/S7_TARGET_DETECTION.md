# S7 — Target detection and pixel-to-angle error

Owner: Sensing developer. Consumers: S8 (visual/inertial coordination), Control
C9 (visual pointing, through `VisualObservation`), Ground Station (later, through
telemetry).

Roadmap evidence for S7: *"> 98 % detection and ≥ 15/s in the required
demonstration; signed error and lost-target behaviour explicit. Detection can be
validated before closing autonomous control."* The three-wheel update adds:
*"output a target bearing/direction from both horizontal and vertical pixels,
with confidence, calibration and unavailable/lost states."*

**Validated on synthetic images only.** The Level 4 numbers (> 98 % of frames,
≥ 15 frames/s) have to be measured with the real camera on the ESP32-S3.

## Files

| Path | Purpose |
|---|---|
| `adcs/target_detection.hpp` | `detect_target`, `DetectionConfig`, `TargetDetection`, `TargetStatus`, `DetectionWorkspace`. |
| `adcs/visual_observation.hpp` | `VisualObservation`, `observe_target`, `check_visual_observation`, boresight and pixel set-point references. |
| `Tests/firmware/sensing/support/pgm_image.hpp` | Host only: binary PGM (P5) read/write for stored frames. |
| `Tests/firmware/sensing/tools/sensing_tool.cpp` | New commands `render` and `detect`. |
| `Tests/firmware/sensing/test_target_detection.cpp`, `gen_golden_s7.py`, `golden_detection.inc`, `header_*.cpp` | Tests and golden vectors. |

## Algorithm (`detect_target`)

1. **Levels.** A histogram gives the background `B` (median) and the dark level
   `D` (the darkest `min_area_px/2` pixels). If `B − D < min_contrast` the result
   is **LowContrast**.
2. **Threshold** `T = D + threshold_fraction·(B − D)`, which adapts to exposure.
3. **One pass of 8-connected run-length labelling** with union-find. For each
   component it keeps the area, bounding box, border contact and an
   intensity-weighted centroid (weight `T − I`, sub-pixel).
4. **Shape candidates.** Area between `min_area_px` and 4 % of the image, no
   border contact (a cut dot gives a biased centroid), bounding-box aspect
   0.4–2.5, fill ≥ 0.35. These are the same criteria as the simulator's
   `detect_point`.
5. **Local contrast.** For the 8 largest candidates, the mean of the light pixels
   around the blob minus the blob mean must be ≥ `min_local_contrast` (40). This
   step was added after testing. On 300 frames **without** a dot, with strong
   gradients, vignetting and noise, the global threshold alone gave **11 false
   detections**. With the check there are **0**, and the detection rate on
   frames with a dot is unchanged.
6. **Decision.** The largest verified candidate wins. A second verified one with
   ≥ 70 % of its area gives **Ambiguous**: the detector never guesses between
   two dots.

`TargetStatus` values: Detected, NotFound, Ambiguous, LowContrast,
TooManyCandidates (image too cluttered for the fixed workspace), InvalidFrame.

- **Confidence** is a heuristic in [0, 1] (disk-like fill × contrast margin ×
  uniqueness), not a probability.
- **Memory.** `DetectionWorkspace` is about 20 kB with fixed capacities (256
  runs per row, 256 components). Allocate it statically on the ESP32. Running out
  of capacity is reported, never undefined.
- **Cost.** Two passes over the image plus small neighbourhoods. On the PC a
  320×240 frame takes 0.08 ms. **The ESP32-S3 time is not measured.**

## VisualObservation (`observe_target`)

| Field | Meaning |
|---|---|
| `meta` | The frame's metadata: `timestamp_us` = **capture instant**, so S8 can compensate the camera latency (about 0.1 s in the guide). |
| `meta.validity` | Valid = dot detected and ray computed; **Unavailable** = no dot measurement this frame (NotFound, Ambiguous, LowContrast, TooManyCandidates); Invalid = the frame was unusable or the ray failed. |
| `status` | The detector's reason. |
| `u_px, v_px` | Centroid. |
| `direction_body` | Unit ray to the dot, body axes (camera model from S6). |
| `azimuth_error_rad` | `azimuth(dot) − azimuth(reference)`, azimuth = `atan2(Y, X)` about body +Z. **Positive = dot toward body +Y (left).** |
| `elevation_error_rad` | `elevation(dot) − elevation(reference)`, elevation = `atan2(Z, √(X²+Y²))`. **Positive = dot toward body +Z (up).** |
| `angle_to_reference_rad` | Total angle between the dot ray and the reference. |

- The **reference** is the camera boresight for "centre the dot" (phase 6), or
  the ray of a Ground Station **pixel set-point** (phase 7,
  `reference_from_pixel`).
- The errors are **direction offsets, not commands**. In the project frame a
  positive azimuth error is removed by a positive rotation about +Z, and a
  positive elevation error by a **negative** rotation about +Y (positive pitch
  moves +X toward −Z). The control law belongs to C9.
- A **lost target is never a zero error.** Validity is Unavailable, and
  `check_visual_observation` returns Unavailable.
- One point fixes only two angular degrees of freedom. Roll about the line of
  sight is not observed (contract v0.2).

## Results (synthetic, author's run)

| Test | Result |
|---|---|
| Exact hand-made images | Background median, dark level and threshold values; intensity-weighted centroid with three grey levels; 8-connectivity (a diagonal checkerboard is one component); label union of a U shape (no pixel lost), all to 1e-12. |
| Parity with the simulator | 20 frames from `simulator.pointing3d.render_virtual_point`: centroid, area and body ray identical to `simulator.vision.detect_point` + `ray_from_pixel` (≤ 1e-12). The C++ and Python conventions agree (J5 sign check). |
| Detection rate | 1000 random frames, 320×240, 60° FOV: dot 0.6–1.5°, background 150–230, dot 10–60, gradients up to ±0.15 levels/px, vignetting up to 30 %, noise up to 8 levels → **99.8 %** detected. Centroid RMS 0.078 px, max 0.205 px; ray error ≤ 0.04°. The 2 misses are TooManyCandidates: gradients brought part of the poster within about 25 levels of the dot. |
| No false detections | 300 frames with no dot visible and the same disturbances: **0 Detected, 0 Ambiguous**. Without the local-contrast check: 11 false detections. |
| Refusals | Two equal dots → Ambiguous; smaller shadow → dot still found; dot cut by the border → NotFound; faded print → LowContrast; covered camera → not detected; dark object > 4 % → NotFound; workspace overflow (too many blobs, too many runs per row) → TooManyCandidates; invalid frame or configuration → InvalidFrame. |
| Observation semantics | Signs (+10° left / +5° up measured within 0.02°); capture timestamp, epoch and frame id kept; Stale ageing; zero error for a set-point at the dot; lost target Unavailable; future frame / size mismatch / zero reference → Invalid. |

## Tools for real images

```
sensing_tool render out=dot.pgm az_deg=10 el_deg=5 noise=3     # synthetic frame
sensing_tool detect image=dot.pgm [hfov_deg=60] [set_u=… set_v=…]
```

`detect` runs the portable detector on any 8-bit binary PGM (P5). Frames saved
from the cube can therefore be analysed on the PC before the closed loop exists.
The pinhole from `hfov_deg` is an assumption until the camera is calibrated (S6).

## Decisions for the reviewer

1. **Global adaptive threshold plus local-contrast verification**, not a fully
   local adaptive threshold. It is cheap, deterministic, and was tested against
   gradients and vignetting. Strong uneven lighting that brings the poster close
   to the dot level is left to S9 (exposure control, lighting, or a local
   threshold).
2. **Border-touching dots are refused by default.** A cut dot biases the centroid
   toward the image centre. It can be enabled in `DetectionConfig`.
3. **Ambiguous is refused, never guessed.**
4. **Validity mapping:** no dot → Unavailable (no measurement), bad frame →
   Invalid.
5. **Errors relative to a reference ray.** Phase 6 and phase 7 differ only by
   the reference.

## Tests and evidence

`sensing.target_detection` (all rows above, plus the PGM round trip and the
refusal of malformed files) and `sensing.header_target_detection` /
`header_visual_observation`.

**Not executed:** real camera images, the frame rate and detection time on the
ESP32-S3, real lighting and motion blur.
