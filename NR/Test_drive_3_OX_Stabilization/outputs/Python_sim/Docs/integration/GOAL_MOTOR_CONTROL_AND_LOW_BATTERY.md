# Earlier motor/battery goal — superseded by snapshot handoff

This file used to be a paste-ready implementation goal. The project has since
changed to Wi-Fi/TCP TMTC manual RPM control, and several provisional current
and torque values in the old goal were guesses. Use the current
[HANDOFF](../../HANDOFF.md) and [Kanban](COMMISSIONING_KANBAN.md) instead.

Current battery policy: 3.8 V/cell-equivalent pack average produces a warning
and SOS; 3.5 V/cell-equivalent average produces critical motor-output inhibit.
The ESP stays awake and recoverable. The ADC measures pack voltage and does
not read individual cells.

The colleague demo evidence, historical command details, and timestamped
observations remain in [`RECOVERED_WIFI_MOTOR_FIRMWARE.md`](RECOVERED_WIFI_MOTOR_FIRMWARE.md),
[`MOTOR_CHECK_LOG_2026-11-27.md`](MOTOR_CHECK_LOG_2026-11-27.md), and
[`USB_MOTOR_CHECK_PROGRESS.md`](USB_MOTOR_CHECK_PROGRESS.md). Treat each as
dated evidence and follow the newest source-backed status in HANDOFF.
