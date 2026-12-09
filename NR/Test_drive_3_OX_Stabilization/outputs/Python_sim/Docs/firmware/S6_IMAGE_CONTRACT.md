# S6 — Image contract, ownership and acquisition adapters

Owner: Sensing developer. Consumers: S7 (target detection), S8 (visual/inertial
coordination), the Simulator owner (synthetic images, J1), Control (frame
timing for C9).

Roadmap evidence for S6: *"capture timestamp, format/dimensions and buffer
lifetime verified. A synthetic image source allows S7 to begin before a camera
arrives."*

This delivery is the **contract and the synthetic source**. The physical camera
adapter needs the camera and a dependency decision (see *Camera adapter* below).
Nothing here has run on a camera.

## Files

| Path | Purpose |
|---|---|
| `Cube_Firmware/components/adcs_core/include/adcs/image_frame.hpp` | `ImageFrame` view, ownership rules, shape and S1 metadata checks, `FrameSequenceMonitor`. |
| `Cube_Firmware/components/adcs_core/include/adcs/camera_model.hpp` | Pinhole + radial distortion, camera-to-body rotation, pixel↔ray. |
| `Cube_Firmware/components/adcs_core/include/adcs/synthetic_image.hpp` | Synthetic camera frames rendered from simulation truth. |
| `Tests/firmware/sensing/test_image_contract.cpp`, `gen_golden_s6.py`, `golden_camera.inc`, `header_*.cpp` | Tests and golden vectors. |

All of it is header-only in `adcs_core` and portable (checked by
`sensing.portable_core_boundary`).

## ImageFrame

| Field | Meaning |
|---|---|
| `meta` (S1 `SampleMeta`) | `timestamp_us` = **capture (exposure) instant**, not processing or sending time. Plus clock domain, source, validity and epoch. |
| `frame_id` | Sequence number from the producer, per epoch. |
| `width`, `height` | Pixels, 2…1600 × 2…1200. |
| `stride_bytes` | Bytes from one row to the next, ≥ width (padded rows allowed). |
| `format` | `Gray8` only in contract v1 (0 black, 255 white). |
| `pixels` | **Borrowed** pointer (ownership rules below). |

Pixel coordinates `(u, v)`: u to the right, v down, pixel centres at integers.

Integration guard: `(height - 1) * stride_bytes + width` must fit in a 32-bit
byte span on both host and ESP32. An overflowing shape is `BadStride`, checked
without multiplying first. This does not establish buffer capacity: the producer
still guarantees sufficient owned storage for the borrowed view.

`check_image_frame` applies the S1 order:

1. Unavailable;
2. InvalidData — bad shape, null pointer, unknown format or bad metadata;
3. ClockMismatch;
4. FutureTimestamp;
5. Stale;
6. Usable.

A frame is a sample like any other.

### Ownership and lifetime

1. `ImageFrame` never owns memory. The producer (camera adapter, synthetic
   source, file replay) owns the buffer.
2. The buffer stays valid and unchanged from the moment it is handed to a
   consumer until that consumer **returns**.
3. Consumers work synchronously and **never keep the pointer**. They return
   only value types (S7 returns a `VisualObservation` with no pointers into the
   image).
4. On the ESP32 this maps directly to the driver calls:
   `esp_camera_fb_get()` → wrap → vision → `esp_camera_fb_return()`. A frame that
   is skipped is returned at once.

### FrameSequenceMonitor

`FrameSequenceMonitor` watches the frames actually delivered to vision:

- Accepted / AcceptedGap (lost frames counted from `frame_id`), Duplicate,
  OutOfOrder (older id or a timestamp that is not newer), Rejected (fails
  `check_image_frame`);
- the largest frame interval;
- the measured rate `(accepted − 1)/(last − first)`. This is the number for the
  Level 4 **≥ 15 frames per second** evidence on hardware.

## Camera model

- Camera axes: x right, y down, z along the optical axis.
- `camera_to_body` (`q_BC`) rotates camera vectors into the body frame.
- The **nominal** mounting is camera z → body +X, camera x → body −Y,
  camera y → body −Z. It equals the simulator's virtual camera
  (`simulator.pointing3d.ray_from_pixel` with `sign = −1`, `vertical_sign = −1`).
  A golden test proves the match on 30 pixels and three camera sizes, which
  checks the J5 sign convention.
- Intrinsics: `fx, fy, cx, cy` and Brown radial distortion `k1, k2`.
  - `camera_from_fov(w, h, hfov)` gives an **assumed** pinhole (square pixels,
    centre `((w−1)/2, (h−1)/2)`, no distortion) until a calibration exists.
  - Undistortion is iterative and is **refused** when it does not converge.
- `pixel_to_body_ray`, `body_ray_to_pixel` (refuses points behind the camera),
  `inside_image`.

**Calibration (to do with the real camera).** Take about 20 checkerboard images
with the delivered camera at the resolution actually used. Estimate
`fx, fy, cx, cy, k1, k2` on the PC, for example with OpenCV `calibrateCamera`
and two radial terms. Copy them into the configuration. Measure the camera
mounting against the cube faces. The lens of the delivered module is not known
here, so no field of view is assumed beyond the simulation defaults.

## Synthetic image source

`render_synthetic_frame(model, q_WB, scene, rng, buffer, size, frame)` draws the
poster dot as an **exact angular disk** around a world direction. It is projected
through the camera model at the true attitude, so perspective and distortion are
included. Pixels are anti-aliased by supersampling (default 4×4), so sub-pixel
centroids mean something. Optional effects:

- illumination gradient and vignetting;
- Gaussian noise (deterministic, S2 generator);
- a rectangular occluder (hand or cover);
- up to four dark distractor disks (shadows, a second dot).

The caller owns the buffer, so there is no allocation. Truth enters only here,
never the detector. Invalid inputs are refused: bad model, non-unit attitude,
small buffer, out-of-range levels or radius.

## Camera adapter (hardware step, not in this delivery)

The ESP32-S3 adapter is a thin layer outside `adcs_core`:

```cpp
camera_fb_t* fb = esp_camera_fb_get();               // driver owns the buffer
adcs::ImageFrame f;
f.meta = {capture_time_us(fb), adcs::ClockDomain::Monotonic, adcs::DataSource::Hardware,
          adcs::SampleValidity::Valid, epoch};
f.frame_id = next_id++;
f.width = fb->width; f.height = fb->height; f.stride_bytes = fb->width;   // PIXFORMAT_GRAYSCALE
f.pixels = fb->buf;
const auto observation = /* S7 */;                     // synchronous, keeps no pointer
esp_camera_fb_return(fb);
```

Open points before writing it:

1. **Dependency.** `esp32-camera` is an ESP-IDF *managed component*, while the C1
   build sets `IDF_COMPONENT_MANAGER=0` and `MINIMAL_BUILD`. Control (Simas)
   decides how it enters the firmware build.
2. **Capture time.** Find which instant `fb->timestamp` marks in the
   esp32-camera driver and whether a fixed offset to mid-exposure is needed.
   Measure it, for example with an LED toggled by a GPIO and seen in the image.
3. **Format.** Confirm that the delivered sensor (OV5640 or OV3660) streams
   `PIXFORMAT_GRAYSCALE` at the chosen resolution. If it does not, add a
   versioned format (for example YUV422 luminance) to this contract.
4. **Buffers.** `fb_count` and grab mode decide whether the newest or the
   oldest frame is delivered, which changes the latency.

## Decisions for the reviewer

1. **Non-owning view plus synchronous processing** instead of reference counting
   or copies. There is no heap use and no copy of a 76 kB frame, and it maps
   one-to-one to `esp_camera_fb_get/return`.
2. **Gray8 only** in contract v1. Detection needs luminance only.
3. **The capture instant is the timestamp.** The latency budget (about 0.1 s in
   the guide) is handled with it in S8.
4. **Nominal mounting equals the simulator convention.** The real mounting is
   configuration.
5. **The synthetic source lives in the portable core**, so a later J1/SIL bridge
   can render frames with the same code.

## Tests and evidence

`sensing.image_contract` covers:

- frame shape refusals and the S1 check order applied to frames;
- stride-aware pixel access;
- the sequence monitor: rate 20.0 Hz from 50 ms frames, gaps, duplicates,
  out-of-order by id and by time, rejected frames;
- camera parity with the simulator (30 golden pixels, ray and inverse
  projection to 1e-9 px);
- image-axis conventions; field-of-view edge;
- distortion round trip on 500 pixels with a rotated mounting;
- refusals (behind the camera, NaN, invalid model, non-convergent
  undistortion);
- synthetic frames: projection, sub-pixel centroid (< 0.05 px), dot area,
  untouched background, target behind the camera, occluder, distractor,
  vignetting, noise statistics and reproducibility, input refusals.

Plus `sensing.header_*` for the three new headers.

**Not executed:** any camera, the real capture timing, the frame rate on the
ESP32-S3.
