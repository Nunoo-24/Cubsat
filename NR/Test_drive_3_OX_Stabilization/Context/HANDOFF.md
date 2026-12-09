# Test Drive 3 +OX stabilization handoff

## Source and build

- Snapshot source: `outputs/Python_sim/`.
- Base source tag: `3-axis-motor-manual-control-2026-12-06`.
- Target: ESP32-S3; toolchain: ESP-IDF 6.1.1.
- Build profile: `Cube_Firmware/runtime/board_profile_cube_ox.hpp`.
- Build defaults: `Cube_Firmware/sdkconfig.ox.defaults`.
- Release image hash: `28564f7d013f3dc00bb74c53978bcdc6fb9577046c2340770dacc8c171ac9659`.
- The image is a build candidate and has not passed physical stabilization.

## Implemented source path

Ground Station sends START/STOP and manages PID presets while idle. The Cube
reads the calibrated attitude, calculates +OX error and RPM PID outputs
locally, and sends coordinated RPM targets through the existing motor output
conversion and CAN transport. Direct single-wheel manual output is mutually
exclusive with local stabilization.

## Current evidence

The latest read-only Cube capture reports the manual-reference image, not the
+OX candidate: its capability list has `SET_WHEEL_RPM` and `STOP_WHEELS`, but
no stabilization commands. X/Y feedback was valid in 575/575 frames; Z was
valid in 28/575, with 6 replies from 115 queries.

Earlier +OX candidate captures received no motor replies and reached TX
error-passive/TX FIFO error. A previous supervised START failed on
`CAN_TX_FIFO_FULL`; stop transmission failed. The known-good manual image
proves that direct RPM commands worked in prior user-supervised runs, but it
does not prove the integrated +OX image's CAN setup or coordinated output.

## Next actions

1. Compare the manual reference image with the +OX candidate's CAN
   initialization, query frames, and effective controller settings. The
   exact build profile for the saved manual image is not available.
2. Restore sustained feedback on all three buses, particularly Z. Confirm the
   +OX candidate can send coordinated RPM targets and all-wheel STOP.
3. Before any energized trial, confirm all wheels are physically stopped and
   the operator is present with the area clear and stop method accessible.
4. Once output and stop work, perform the supervised one-minute
   characterization, analyze Cube attitude/rates and wheel telemetry, then
   iterate gains toward the four-second acceptance criterion.

## Publication boundaries

The archive omits `.git`, generated build output, `chat_outputs`, raw captures,
full-flash backups, rollback images, NVS data, and local Wi-Fi credentials.
Use the separately attached release `.bin` only with the explicit warning in
the release that CAN output/stop has not been commissioned.
