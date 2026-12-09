# Legacy USB three-axis motor-check handoff — superseded

This name was retained because earlier work linked to it. Its proposed USB
runtime motor-control path is obsolete. Current operator motor control runs
over the project's Wi-Fi/TCP TMTC connection; USB is reserved for flashing and
read-only probes. See the [root setup guide](../../README.md),
[`HANDOFF.md`](../../HANDOFF.md),
[`SETUP_ALL_PLATFORMS.md`](../SETUP_ALL_PLATFORMS.md), and
[`COMMISSIONING_KANBAN.md`](COMMISSIONING_KANBAN.md).

Current physical status: the operator reports having moved X, Y, and Z with
the manual Ground Station. The third wheel encountered a current-threshold
block, so its test is not a clean completed pass. Z telemetry has also shown
intermittent gaps. Diagnose those two issues before claiming full three-axis
commissioning.

Do not use the historical `power_percent` fields as an RPM percentage without
checking the current versioned ICD and source. Do not copy old provisional
5 A/2.5 A/0.05 N·m assumptions into a new profile. No physical test is
authorized by reading this historical specification.
