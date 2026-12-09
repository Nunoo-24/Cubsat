# S2-S9 integration at the Control boundary

2 November 2026. Review branch: `codex/sensing-integration-20261102`.
Base: main `2c5ff2b`; stacked Sensing head: `c839b40`.
This record describes the local integration tree, not an automatic merge of the
eight open PRs. The source commits remain attributed to the Sensing developer.

## Reviewed dependency order

| PR | Delivery | Evidence boundary |
|---|---|---|
| #19 | S2 simulated acquisition | Sensor models and deterministic tests, not real readings. |
| #20 | S3 calibration/estimation | Offline/synthetic accuracy; physical calibration and target timing pending. |
| #21 | S6 image contract | Gray8 ownership, timing and synthetic source; no camera adapter yet. |
| #22 | S7 target detection | Synthetic images, signs and unavailable states; no measured board frame rate. |
| #23 | S5 battery | Portable monitor and ADC adapter; real divider/range/reference checks pending. |
| #24 | S4 I2C drivers/recorder | Fake-register tests and ESP compilation; no measured bus/device behavior. |
| #25 | S8 visual/inertial draft | Tracker/history as a C9 candidate, not closed-loop pointing. |
| #26 | S9 robustness | Hypothetical sweeps and a hardware test plan, not Level 6 acceptance. |

The stack is linear: S2 -> S3 -> S6 -> S7 -> S5 -> S4 -> S8 -> S9. Preserve
ancestry when integrating the original PRs; a squash of early dependencies makes
later PRs show duplicate commits. A passing cumulative tree is not a claim that
each intermediate commit was separately built in this Windows review.

## Added Control integration

`adcs/sensing_consumer.hpp` and `src/sensing_consumer.cpp` construct a call-local
`SensingView` from the actual Sensing types. It provides:

- The canonical `TelemetrySnapshot`, always using `OperatingMode::Standby` in
  this stage, with the caller's uptime preserved separately from sample time.
- Explicit `DataCheck` results for attitude, wheel feedback, battery and visual
  pointing. Each channel has its own caller-supplied maximum age. Domain, epoch,
  representation and provenance are checked; an unexpected source is rejected.
- Unmodified sample values/metadata for diagnosis. Consumers must use a value
  only when its corresponding check is `Usable`. A stored Valid flag alone is
  insufficient: it can still be stale or from the wrong domain/source.
- Battery and pointing as local typed values, not additions to S1's shared
  snapshot or the TMTC schema. No new wire message or operating mode is defined.

The function reads no clock, device, socket or hidden global. Fixture/Simulated
acceptance in an explicitly selected context never authorizes physical actuation.
No producer is scheduled here. `app_main` demonstrates unavailable startup
inputs using these canonical defaults and remains in a cooperative Standby wait.
Its diagnostic now identifies shared contract 0.2 instead of the stale 0.1 label.

The Control consumer test also drives the actual S2 acquisition -> S3 static
calibration/estimator -> S1 snapshot path and S6 Gray8 -> S7 observation -> S8
tracker path. Inputs are explicitly synthetic. Wheels remain unavailable when
there is no wheel feedback; no zeros are fabricated as measured wheel speeds.
It checks stale/future/epoch/source boundaries, target loss and malformed data.

`main/sensing_compile_check.cpp` includes the Sensing algorithm headers and
explicitly instantiates the history/tracker templates in the ESP32 build. It has
no startup function and performs no device access. Thus the normal app cannot
silently skip the header-only modules merely because no hardware is available.

## Target driver compilation without changing normal startup

The default target remains a minimal Standby image. To compile the I2C/ADC
adapters in an additional, separate validation image, use CMake selection before
IDF dependency expansion:

```powershell
# In the activated ESP-IDF 6.1 terminal, from the repository root.
# Use the environment/output setup from BUILDING.md first.
$DriverBuild = Join-Path $OutputRoot 'build/adapters'
& $Python $Idf -C (Join-Path $RepoRoot 'firmware') -B $DriverBuild `
    -DIDF_TARGET=esp32s3 -DADCS_COMPILE_SENSING_DRIVERS=ON `
    "-DSDKCONFIG=$DriverBuild/sdkconfig" build
if ($LASTEXITCODE -ne 0) { throw 'Adapter build failed' }
```

This explicitly selects `main` and `sensing_drivers` and disables the minimal
dependency filter for that selection. Do not use a Kconfig-conditioned
`PRIV_REQUIRES`: in this IDF build, the early dependency pass can omit it even
when generated Kconfig later reports true. Inspect `project_description.json`
and `compile_commands.json`: the ADC, I2C bus and log-printer sources must appear.
The application does not call their initialization, but vendor driver startup
hooks and all actual board behavior require separate validation. This validation
image is not the default Standby image or authorization to flash hardware.

The independent S4 recorder remains a separate project:

```powershell
$RecorderBuild = Join-Path $OutputRoot 'build/recorder'
& $Python $Idf -C (Join-Path $RepoRoot 'Cube_Firmware/tools/sensing_recorder') `
    -B $RecorderBuild -DIDF_TARGET=esp32s3 `
    "-DSDKCONFIG=$RecorderBuild/sdkconfig" build
if ($LASTEXITCODE -ne 0) { throw 'Recorder build failed' }
```

The recorder initializes devices when actually run; compilation here does not run
it. Its GPIO/device assumptions must be checked before use on the delivered kit.

## Review fixes and regression protection

- S6 previously accepted shapes whose row stride can overflow 32-bit pixel
  addressing. `check_frame_shape` now bounds the last-row byte span before any
  multiplication. The Control regression failed on the original implementation
  and passes with the guard. Borrowed-buffer capacity remains the producer's duty.
- Python plant CTest invocations use `-I -B`: isolation otherwise ignores the
  `PYTHONDONTWRITEBYTECODE` environment setting and can write source-tree caches.
- The native firmware CI workflow runs CMake/CTest and requires Python plant
  checks (`ADCS_REQUIRE_PYTHON_TESTS=ON`). The older Python/Explorer workflow
  alone did not exercise the firmware. A workflow file is not evidence of a
  successful GitHub run before publication.
- S2's J1 note is aligned with the already adopted native C ABI/ctypes decision.
  Recorded files remain a useful offline test route; J1 implementation is pending.

## Remaining gates

No camera dependency or device mapping is silently selected. Physical camera
capture, board sensor calibration, ADC divider/reference validation, motor/CAN
integration, scheduling/timing, TMTC/C2 and the native bridge remain separate
work. The S8 candidate does not itself adopt a new C9 control strategy: roll,
lost-data reactions and use of the tracker must follow the existing decision
baseline and be validated with the actual controller. Baseline 1.1's inertial
roll/world-up reference is not made observable by a single dot.

All numerical plant/sensor/camera parameters remain hypothetical until measured.
No board execution, physical accuracy, frame-rate guarantee, SIL/PIL/HIL or
completion of a functional Level is claimed by this review.
