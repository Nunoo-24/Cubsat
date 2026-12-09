# +OX progress snapshot baseline

This source snapshot is based on the working three-axis manual motor-control
snapshot at tag `3-axis-motor-manual-control-2026-12-06` (`988ef9f`). It adds
Cube-local +OX RPM stabilization, preset management, Ground Station
START/STOP/status integration, commissioning notes, and the reconstructed
all-axis board profile.

The saved manual-reference app used for comparison has SHA-256
`bccd4bf4c4279d857a525e49c003c75755b93fac7f669b9b9c77d3287db0ff7c`. Its
binary and the full-flash rollback image are intentionally not included in
this public archive. The latest candidate app SHA-256 is recorded in
`Docs/integration/OX_CURRENT_STATUS.md` and is attached to the snapshot's
GitHub release. The candidate has known CAN TX/no-ACK and Z feedback issues;
it is not hardware-commissioned.

Private `chat_outputs`, generated build folders, live/raw telemetry captures,
NVS data, recovery images, and Wi-Fi credentials are omitted. Use the tracked
board profile and `sdkconfig.ox.defaults` to reproduce the ESP-IDF 6.1.1
build. Preserve NVS/calibration when deploying; never erase it as part of an
application update.
