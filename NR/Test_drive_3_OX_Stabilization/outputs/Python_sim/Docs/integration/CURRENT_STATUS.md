# Snapshot verification status — 2026-12-06

This is the dated snapshot status, not live telemetry. The canonical handoff is
[`../../HANDOFF.md`](../../HANDOFF.md), and the single project board is
[`COMMISSIONING_KANBAN.md`](COMMISSIONING_KANBAN.md).

## Published snapshot

- Repository: `Simons-3/cube-adcs-2026`.
- Display name: **3 axis motor manual control - 6.12.26**.
- Branch: `snapshot/3-axis-motor-manual-control-2026-12-06`.
- Tag: `3-axis-motor-manual-control-2026-12-06`.
- Release: <https://github.com/Simons-3/cube-adcs-2026/releases/tag/3-axis-motor-manual-control-2026-12-06>.
- The difficulties/recovery guide is included in the published branch and tag.
  The remote ref and fresh clone were checked before local cleanup.
- The release was cloned from GitHub into a fresh WSL checkout. Required README,
  handoff, setup, firmware build, Kanban and Simulator files are present.

## Software verification

- Fresh WSL virtual environment from `requirements.txt`: **541 Python tests
  passed, 88 skipped**.
- Fresh remote-clone CMake build succeeded; **82/82 CTest tests passed**.
- The ESP-IDF 6.1 firmware build was not run. The available IDF Python/tool
  environment was not verified as IDF 6.1, and the active local board profile
  is intentionally omitted because it contains private Cube configuration.
- Setup and test instructions were exercised in WSL. Native Windows, Linux and
  macOS are documented but untested.

## Hardware evidence and current connection status

The operator reported observing all three wheels move during manual control.
The third wheel encountered a current-threshold block; the exact reason is
unresolved. Earlier read-only Ground Station evidence showed Wi-Fi/TCP,
zero-target/near-zero RPM, approximately 25 V pack, and intermittent Z
freshness gaps. This is historical evidence only.

At the final cleanup review, no Ground Station process, Cube TCP link, or USB
device with VID:PID `303a:1001` was visible in the agent session. The Cube is
**not confirmed connected now**. No motor command or firmware flash occurred
during snapshot preparation.

## Cleanup status

Local cleanup has not yet been performed. After the final documentation commit
is published and a fresh clone is verified, remove only the explicitly
reviewed historical project/temp paths inside `Projetos`; preserve the named
snapshot and do not touch any path outside that directory.
