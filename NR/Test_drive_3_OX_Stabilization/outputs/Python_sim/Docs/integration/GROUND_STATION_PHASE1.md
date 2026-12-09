# Phase 1 — Ground Station integration

24 November 2026. Working branch: `feature/ground-station-integration`.

## Provenance and scope

The supplied Ground Station integration snapshot (`f8db638`, based on main
`78c4009`) was imported as a focused change. It retains the Tkinter UI,
3D view, charts, command library, control panel, simulator integration and
ICD 0.5 draft. No board firmware, physical motor owner or sensor calibration
was changed. The local source archive and its extracted repository are not
part of the deliverable.

ICD 0.5 is a draft, not the adopted firmware command interface. ICD 0.4 still
governs the firmware, whose only accepted wire command is `GET_STATUS`.
The Ground Station retains the simulator's control features but gates known
motion and tuning commands on the device's advertised capabilities. An
unknown device remains observational; STOP may be attempted, but its
acceptance is not guaranteed. Historical November 6 design notes document
the original assumptions, not the current physical sensor configuration or
the revised fail-closed capability policy.

## Acceptance gate

| Check | Required evidence |
| --- | --- |
| Repository organization | Source integrated on a feature branch, no generated archives, reviewable PR, old branches removed only when their heads are contained in main. |
| Reproducible launch | Ground Station and simulator launchers, documented Python/Tk requirements. |
| Software regression | Python simulator, protocol and GUI tests; browser checks; unchanged firmware checks. |
| Capability distinction | Simulation commands available only when advertised; unknown/legacy devices do not send motion or tuning commands. |
| Hardware boundary | No claim of real communication, sensor calibration, active torque or visual pointing acceptance. |

Local focused validation after the capability change: 61 Ground Station tests
and 14 TMTC command tests passed, including real Tk widgets. The scene script
passed Node syntax checking. A full local network-enabled run stalled and was
interrupted; network evidence must be established separately. The socket-based
link-loss test follows the same `ADCS_NETWORK_TESTS=1` opt-in as other network
tests, so the standard offline regression can run without socket access. The CI workflow
includes the full network regression and an explicit GUI run with a virtual
display. A merge is conditional on successful checks and the team's review.

## Subsequent work order

1. Finish Git organization and Ground Station integration (this phase).
2. Validate communication and data availability (simulator and physical link
   as distinct evidence).
3. Validate sensor acquisition and calibration.
4. Validate attitude estimation.
5. Validate reaction wheels and their feedback/limits.
6. Integrate control only after the preceding physical and safety acceptance.
7. Integrate vision after control acceptance.

Each phase requires its own acceptance evidence before starting the next.
