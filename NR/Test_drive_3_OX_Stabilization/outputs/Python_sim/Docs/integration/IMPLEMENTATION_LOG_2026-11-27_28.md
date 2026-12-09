# Earlier integration log — archived summary

The original multi-day log mixed historical and later-corrected statements,
contained links to screenshots/raw CSV that are excluded from this public
snapshot, and described old USB/runtime states as if current. Its concise,
current conclusions are preserved in [`../../HANDOFF.md`](../../HANDOFF.md),
the [Kanban](COMMISSIONING_KANBAN.md), and the detailed timestamped
[`USB_MOTOR_CHECK_PROGRESS.md`](USB_MOTOR_CHECK_PROGRESS.md).

Useful surviving history:

- The Cube has been accessed over USB from WSL using usbipd for flashing and
  read-only probes. Current cross-platform steps are in
  [`../SETUP_ALL_PLATFORMS.md`](../SETUP_ALL_PLATFORMS.md).
- The current Ground Station runtime motor-control path is Wi-Fi/TCP TMTC,
  not the old USB-specific plans.
- The operator reported physical X, Y, and Z wheel movement; the third wheel
  encountered a current-threshold block. Exact cause remains open.
- Earlier November/December screens and raw sensor captures were excluded from
  the clean public snapshot. Older Git history retains the original commit
  content, but screenshots and raw telemetry are not present in this checkout.

Do not treat the withdrawn 12 V motor-phase limit, 5 A basis, 2.5 A tripwire,
or 0.05 N·m velocity torque assumption as verified hardware specifications.
