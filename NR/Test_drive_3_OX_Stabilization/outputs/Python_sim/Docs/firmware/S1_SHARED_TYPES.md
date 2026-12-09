# S1 — shared data types and telemetry snapshot boundary

C6 update: [shared contract 0.3](SHARED_CONTRACT_v0.3.md) appends effective
operating modes to the canonical enum; metadata, numeric types and snapshot
layout remain unchanged. [ICD 0.4](../TMTC_ICD_v0.4.md) defines their wire mapping.

Owner: Sensing developer. Consumers: Control developer (C-tasks), telemetry/wire
mapping (C2), Ground Station/Simulator owners (through the ICD only).

Baseline: [SHARED_CONTRACT_v0.1](SHARED_CONTRACT_v0.1.md) (availability rules, time and
validity semantics) and the three-wheel successor
[SHARED_CONTRACT_v0.2](SHARED_CONTRACT_v0.2.md) (full attitude, three wheel speeds,
epoch), with [ICD 0.3](../TMTC_ICD_v0.3.md) for the numeric tolerances and the legacy
Yaw projection rule. This delivery is the canonical C++ source for those semantics.
It is **fixture-level**: nothing here reads a device, runs an estimator or produces a
measurement.

## Scope

In: portable C++17 value types, pure availability/validity checks, the legacy Yaw
projection, an internal telemetry snapshot constructor, boundary tests.

Out (not done, by design): IMU/magnetometer/camera/ADC drivers, calibration, any
estimator or filter, image processing, motor command/status types (C3), wire encoding,
JSON, sockets, FreeRTOS, ESP-IDF, `tmtc_protocol.py` changes, new wire message IDs or
payload fields.

## Files

| Path | Purpose |
|---|---|
| `Cube_Firmware/components/adcs_core/include/adcs/data_types.hpp` | All shared types. |
| `Cube_Firmware/components/adcs_core/include/adcs/sample_validation.hpp` | `DataCheck`, `TimeContext`, ordered checks per sample type, quaternion predicate. |
| `Cube_Firmware/components/adcs_core/include/adcs/attitude_projection.hpp` | `project_legacy_yaw`: full attitude to the legacy Yaw projection. |
| `Cube_Firmware/components/adcs_core/include/adcs/telemetry_snapshot.hpp` | `make_telemetry_snapshot`. |
| `Tests/firmware/sensing/` | Tests, fixtures, golden vectors, CMake. |

Everything is **header-only**. No `.cpp` is added to `adcs_core`, so
`Cube_Firmware/components/adcs_core/sources.cmake` does not change. The only shared build
change is registering the test directory in the root `CMakeLists.txt`
(`add_subdirectory(Tests/firmware/sensing)`, Control-owned file).

## Types (namespace `adcs`)

| Type | Fields | Notes |
|---|---|---|
| `ClockDomain` | `Simulation`, `Monotonic` | |
| `DataSource` | `Fixture`, `Simulated`, `Hardware` | |
| `SampleValidity` | `Unavailable`, `Valid`, `Invalid` | |
| `OperatingMode` | `Standby` | Only mode so far; no wire string is implied. |
| `Vector3` | `x,y,z` (double) | Unit/frame given by the containing field. |
| `Quaternion` | `w,x,y,z` (double) | Hamilton, scalar first. Default is all zero (not a rotation). `Quaternion::identity()` is the identity. |
| `SampleMeta` | `timestamp_us` (u64), `clock_domain`, `source`, `validity`, `epoch` (u32) | Defaults: 0, `Monotonic`, `Fixture`, `Unavailable`, 0. |
| `ImuSample` | `meta`, `gyro_rad_s`, `specific_force_m_s2` | Normalized units, body frame. |
| `MagnetometerSample` | `meta`, `field_T` | Tesla, body frame. |
| `Attitude3DEstimate` | `meta`, `body_to_world`, `body_rate_rad_s` | Canonical full attitude. Body rate is not an Euler rate. |
| `WheelSpeedSample` | `meta`, `relative_rad_s[3]` | W1/W2/W3 relative to body, positive about each wheel's declared axis. |
| `AttitudeEstimate` | `meta`, `yaw_rad`, `body_yaw_rate_rad_s` | Legacy Yaw **projection** only (ICD `ATTITUDE_DATA`). |
| `TelemetrySnapshot` | `uptime_ms`, `operating_mode`, `attitude`, `wheels` | Defaults: 0, `Standby`, unavailable, unavailable. |

All types are trivially copyable value types (checked with `static_assert`); no heap, no
virtuals, no platform types.

## Check order (single source of truth)

`classify_sample` implements, in this exact order:

1. `Unavailable` validity -> `Unavailable` (wins even when every other field is invalid)
2. `Invalid` validity, an undeclared `SampleValidity`, a non-finite / out-of-range representation,
   an undeclared `DataSource`, or an undeclared sample or caller `ClockDomain` -> `InvalidData`
3. two declared clock domains that differ, or different epochs -> `ClockMismatch`
4. `timestamp_us > now_us` -> `FutureTimestamp` (tested **before** the unsigned subtraction)
5. `now_us - timestamp_us > max_age_us` -> `Stale` (age exactly at the limit is `Usable`)
6. otherwise `Usable`

Time, clock domain, epoch and the age limit come from the caller in `TimeContext`.

Metadata is validated once, in `classify_sample`, for every sample type. `is_declared(DataSource)` and
`is_declared(ClockDomain)` accept only the declared enumerators. Undeclared values can only come from
corrupted storage or a bad cast; two equal undeclared domains never count as a match, and the check
happens before any domain/epoch or timestamp comparison so a bad-metadata sample can never be
reported as `ClockMismatch`, `FutureTimestamp`, `Stale` or `Usable`. The switches in `is_declared`
intentionally have no `default:` so that adding an enumerator to `data_types.hpp` fails the build
(`-Wswitch` under `-Werror`) until the predicate is updated. The enums have a fixed underlying type
(`std::uint8_t`), so casting any 0..255 value to them is well defined.
Per-type representation rules: attitude 3D = unit quaternion (|norm-1| <= 1e-6, ICD 0.3)
and finite body rate; legacy yaw = finite and in [-pi, pi); wheels, IMU, magnetometer =
finite values. Range, calibration and plausibility judgements are deliberately not made.
`Fixture` and `Simulated` can be usable; `Hardware` is neither blocked nor authorized here
(an application decision).

## Legacy Yaw projection

`project_legacy_yaw` implements the ICD 0.3 rule: Euler yaw of `Rz(yaw) Ry(pitch) Rx(roll)`
and its derivative `(q sin(roll) + r cos(roll)) / cos(pitch)`. It returns `Unavailable` at
`|cos(pitch)| <= 1e-4` while the full attitude stays usable; an invalid input gives an
`Invalid` projection; metadata (time, domain, source, epoch) is copied. The tests compare
28 vectors against the simulator's own `euler_from_quaternion` (see
`Tests/firmware/sensing/golden_projection.inc`).

## Decisions where the contract text does not fix the detail

These are choices made by the Sensing author. Control/GS owners should confirm them.

1. **Epoch in `SampleMeta`.** v0.2 requires clock domain *and* epoch to match; v0.1 had no
   epoch field. Added `std::uint32_t epoch` (default 0). The simulator already carries an
   epoch.
2. **Snapshot content.** v0.1 listed `attitude: AttitudeEstimate` (scalar yaw). v0.2 says the
   snapshot carries the complete attitude and wheel feedback, so `TelemetrySnapshot` holds
   `Attitude3DEstimate` and `WheelSpeedSample`. The scalar yaw is derived with
   `project_legacy_yaw`; it is not stored twice.
3. **Normalization ownership.** The tolerance is declared once (`kQuaternionNormTolerance`).
   Nothing in S1 normalizes. A quaternion outside the tolerance is reported `InvalidData`,
   and a zero quaternion can never be turned into a pose.
4. **Default quaternion is zero**, not identity, so unfilled storage cannot masquerade as a
   valid attitude. Valid fixtures use `Quaternion::identity()` explicitly.
5. **Wheel feedback type.** `WheelSpeedSample` is only the relative-rate feedback sample.
   Mounting axes, signs and scales are experiment configuration and are not encoded. Motor
   command/status types (C3) are separate and must reuse this sample or document the
   difference rather than redefine it.
6. **Names.** `Attitude3DEstimate` and `WheelSpeedSample` are new names; `AttitudeEstimate`
   keeps its v0.1 name but now means the legacy projection.
7. **`double` everywhere**, as in v0.1. The ESP32-S3 has a single-precision FPU only, so
   double arithmetic is software-emulated there. It is correct but slower; measure before
   changing (a change needs a versioned contract update).

## Mapping to the wire (informational; wire is owned by GS/Simulator)

| Internal | ICD 0.3 |
|---|---|
| `Attitude3DEstimate.body_to_world` {w,x,y,z} | `ATTITUDE_3D_DATA.quaternion_wxyz` |
| `Attitude3DEstimate.body_rate_rad_s` | `ATTITUDE_3D_DATA.body_rate_rad_s` |
| `WheelSpeedSample.relative_rad_s` | `ATTITUDE_3D_DATA.wheel_speed_relative_rad_s` |
| `project_legacy_yaw(...)` yaw / rate | `ATTITUDE_DATA.yaw_rad` / `yaw_rate_rad_s` |
| `TelemetrySnapshot.uptime_ms` | `SYSTEM_STATUS.uptime_ms` |

A publisher must suppress a message whose source is not `Usable`; it must not publish zeros,
null or NaN. Metadata such as `SampleMeta` is internal and is not added to the wire.

## Using it (Control)

```cpp
#include "adcs/sample_validation.hpp"
#include "adcs/telemetry_snapshot.hpp"

adcs::TimeContext ctx{now_us, adcs::ClockDomain::Monotonic, epoch, /*max_age_us=*/50000};
if (adcs::check_attitude_3d(snapshot.attitude, ctx) == adcs::DataCheck::Usable) {
    // only here may the quaternion and body rate be used
}
```

`Tests/firmware/sensing/sensing_fixtures.hpp` provides `example_snapshot()` (fictitious
values) for consumer checks.

## Tests and evidence

Run from the repository root with the C1 recipes in [BUILDING.md](BUILDING.md); CTest now
lists the existing `control.startup_standby` plus:

| Test | Covers |
|---|---|
| `sensing.metadata` | regression for the PR #18 review: unknown `DataSource`, unknown sample/context `ClockDomain`, equal unknown domains, bad metadata combined with future/stale/epoch-mismatch (always `InvalidData`), `Unavailable` precedence over bad metadata, valid-but-different domains still `ClockMismatch`, epoch/age-boundary/valid-source behaviour preserved; every case runs through all five public check helpers |
| `sensing.validation` | defaults; unavailable wins over bad data; valid sample at time 0; NaN/inf/zero/non-unit quaternion, tolerance edges, `-q`; corrupted enum; domain and epoch mismatch; ordering of checks; future time incl. `UINT64_MAX` (no underflow); age exactly at the limit vs one microsecond over; legacy yaw range; wheels/IMU/magnetometer |
| `sensing.snapshot` | values, source and validity preserved; unavailable stays unavailable; mixed validity; no repair of off-norm data; value semantics; maximum uptime |
| `sensing.projection` | 28 golden vectors from the simulator reference, pure-yaw reduction, `q`/`-q`, +/-pi wrap, singularity band, validity and metadata propagation |
| `sensing.header_*` (4) | each public header compiles standalone |
| `sensing.portable_core_boundary` | S1 headers include no platform/clock/network/JSON/thread/I/O headers |

Verified in the author's Linux sandbox (original delivery, then the metadata-validation correction
after the PR #18 review):

- g++ 13.3 and clang++, `-std=c++17 -Wall -Wextra -Wpedantic -Werror` (the C1 policy): 10/10 CTest
  (`control.startup_standby` plus 9 `sensing.*`).
- g++ Debug with AddressSanitizer and UndefinedBehaviorSanitizer plus `-Wconversion -Wshadow
  -Wdouble-promotion -Wold-style-cast -Wcast-qual -Wswitch-enum`: 10/10, no warnings; Release `-O3`: 10/10;
  clang++ with `-Wconversion -Wshadow -Wswitch-enum`: 10/10. (The clang sanitizer runtime is not installed
  in that sandbox, so clang ran without sanitizers.)
- The new `sensing.metadata` regression test fails (85 failed checks) against the previous classifier and
  passes against the corrected one; the pre-existing tests pass against both.
- Mutation checks: the original 14 behaviour breaks, plus 10 on the metadata logic (missing source /
  sample-domain / context-domain check, predicates that accept everything, check moved after the
  `Unavailable`, mismatch or time checks, a rejected declared value, matching of equal undeclared
  domains) were all caught.
- Scratch C1/S1 fixture consumer (startup diagnostic plus snapshot and checks through the same
  `adcs_core`): passes with g++, clang++ and g++ ASan/UBSan.
- The four headers also compile with `-fno-exceptions -fno-rtti` under both compilers (a proxy, not a
  target build).

**Not verified by the author:** Windows/llvm-mingw build, Xtensa compilation of the headers, the ESP32-S3
firmware build, any hardware. After the correction these must be repeated by the reviewer; earlier
independent results cover only the code before it. These tests are fixture/boundary tests, not
evidence of physical accuracy, estimation, control or a completed level.

## What stays fixture/unavailable

All sample content is caller-supplied or fixture data. No estimator exists, so a real
`Attitude3DEstimate` is not produced yet (S2/S3). Wheel axes/signs, camera frame, calibration
and the unavailable-data publication policy toward the wire remain open and are owned by the
tasks named in the three-wheel update.

## Change control

Changing a name, meaning, unit, sign, time convention or check order requires a short update
to this file, a contract version note and review by the consumers. Adding a private helper
does not.
