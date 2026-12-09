# Project guide entry point

This file is retained as a compatibility link for older notes. The current,
reviewed project guide is the root [`README.md`](../README.md); the detailed
architecture, measured state, limits/assumptions, recovery procedure, and next
actions are in [`HANDOFF.md`](../HANDOFF.md). Setup on WSL, Windows, Linux,
and macOS is in [`SETUP_ALL_PLATFORMS.md`](SETUP_ALL_PLATFORMS.md). Status and
future work live on the one authoritative
[commissioning Kanban](integration/COMMISSIONING_KANBAN.md).

Some historical commissioning records in `Docs/integration/` predate the
current Wi-Fi/TCP manual control implementation and contain assumptions later
withdrawn by the operator. Read them as dated evidence only. In particular,
the 12 V motor-phase limit, 5 A basis, 2.5 A tripwire, and 0.05 N·m velocity
torque cap were not verified hardware ratings. The handoff and Kanban state the
current interpretation.
