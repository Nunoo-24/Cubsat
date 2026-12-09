# NR — test-drive snapshots

Self-contained project snapshots of the AE CubeSat project are stored
here. Each includes its own source tree, project inputs, design/output files,
README, and context handoff. Run the commands from that snapshot's
`outputs/Python_sim` directory. The snapshots do not share runtime logs.

- [`Test_drive_1/`](Test_drive_1/README.md) — first full-direction test state
  (190 Python tests; original stronger roll tuning; baseline yaw-rate gain).
- [`Test_drive_2/`](Test_drive_2/README.md) — refreshed 17 October 2026 state
  (218 Python tests; three-axis host-SIL camera pointing with optional roll
  marker; current verification and context reports included).
- [`Test_drive_3_OX_Stabilization/`](Test_drive_3_OX_Stabilization/README.md)
  — working three-motor firmware snapshot extended with Cube-local +OX RPM
  stabilization. The image builds with ESP-IDF 6.1.1; physical CAN output and
  stabilization remain uncommissioned, and the known feedback/TX problems are
  documented in the snapshot's current-status report.

These are source snapshots inside the existing Git repository, not separate
Git repositories or GitHub branches. The live workspace's existing Git history
and uncommitted changes remain outside these folders. Each copy omits `.git`,
Python caches, generated build directories, and transient Ground Station logs.
