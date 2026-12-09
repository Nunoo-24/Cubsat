# Earlier USB three-axis motor-check plan — superseded

This planning document predates the current Cube Wi-Fi/TCP TMTC manual RPM
path. It must not be used as current connection instructions. Runtime motor
control is through Wi-Fi/TCP; USB is reserved for flashing and read-only
probes. See [`../../HANDOFF.md`](../../HANDOFF.md),
[`../SETUP_ALL_PLATFORMS.md`](../SETUP_ALL_PLATFORMS.md), and the
[current Kanban](COMMISSIONING_KANBAN.md).

The operator now reports having manually moved each physical X/Y/Z wheel with
the Ground Station. The third encountered a current-threshold block, and Z
feedback has had intermittent gaps. Exact threshold cause and Z root cause
remain open. The next steps are listed on the Kanban.

The old 5 A basis, 2.5 A ceiling, and 12 V voltage constraint in the original
plan were not verified hardware ratings. The 12 V figure was explicitly
withdrawn as invented; the other two were guesses. Do not copy them into the
current hardware profile.
