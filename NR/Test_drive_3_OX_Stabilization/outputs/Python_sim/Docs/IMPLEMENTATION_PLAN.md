# Implementation plan for the three project deliverables

This plan turns the current repository into three reviewable deliverables. The
software and interface already have substantial implementation; the work below
documents what exists, separates code from acceptance evidence, and closes the
remaining review gaps. This plan does not label unverified hardware behavior as
complete.

## Deliverable 1 — Design Description Report and TMTC annex

**Files:** [`Design_Description_Report.md`](Design_Description_Report.md) and
[`Design_Description_Report_Annex_Tmtc_ICD.md`](Design_Description_Report_Annex_Tmtc_ICD.md).

1. Describe mission purpose, system boundary, requirements, data/control paths,
   component design, interfaces, failure handling and verification approach.
2. Keep the report's system claims consistent with the code and the physical
   baseline. Label simulated, host-tested, flashed and physically verified
   behavior separately.
3. Include the current shared TMTC ICD as Annex A using
   `python3 tools/sync_report_icd_annex.py`. Keep
   [`../Shared/protocol/TMTC_ICD.md`](../Shared/protocol/TMTC_ICD.md) as the
   editable source of truth; regenerate the annex when the source changes.
4. Have a reviewer check terminology, units, message directions, limits and
   every hardware claim against the source documents and code.

**Acceptance:** report and annex render as Markdown; all links resolve; no
conflict with the current ICD, baseline or commissioning record; draft ICD
status and open physical acceptance work are explicit.

## Deliverable 2 — Ground Station software

**Location:** [`../Ground_Station/`](../Ground_Station/).

1. Keep the launcher, app composition, session controller, reusable feature
   behavior, transports, protocol validation, telemetry and views in their
   separate modules.
2. Explain how to install, launch, connect over simulator/TCP/USB, use each tab,
   inspect logs, and diagnose common connection/data problems.
3. Inventory implemented features and map every Python source file to its
   responsibility. Document which controls are capability-gated and which
   paths are legacy/read-only.
4. Review module/class/function boundaries and add concise comments only where
   ownership, asynchronous flow, safety behavior or a non-obvious algorithm
   would otherwise be hard to follow.
5. Review the GUI and protocol claims against current behavior; use the existing
   test suite when a release verification run is authorized and available.

**Acceptance:** Ground Station README, feature inventory and source map agree;
launch commands point at current modules; code comments explain decisions and
boundaries without repeating each line; limitations are plainly stated.

## Deliverable 3 — Cube firmware

**Location:** [`../Cube_Firmware/`](../Cube_Firmware/).

1. Explain the portable core, TMTC session, ESP-IDF runtime, board profile,
   sensor drivers, camera, battery warning, optional motor transport and tasks.
2. Document the exact build profile, toolchain, build command, output image,
   flash/rollback procedure and hardware gates. Never imply that building
   enables physical motor output or proves board behavior.
3. Inventory implemented source behavior and map each firmware source/config
   file to its responsibility. Distinguish default/disabled, optional, and
   physically accepted features.
4. Review headers and implementations for clear names, ownership, units,
   concurrency assumptions, error behavior and concise explanatory comments.
5. Reconcile all pin, battery, sensor, camera and CAN claims with the physical
   hardware baseline; unknown components and wiring remain open items.

**Acceptance:** firmware README, feature inventory, source map and build guide
agree; default profile and safety gates are explicit; hardware status is tied to
recorded evidence rather than source presence.

## Snapshot, cleanup and publication

1. Preserve the existing `Snapshot_1.12.26` tag and working tree history.
2. Exclude local virtual environments, downloaded tools, generated builds,
   screenshots/flash images in `chat_outputs`, and local board configuration.
   Keep only reproducible source, documentation, tests, small reference inputs
   and launchers in Git.
3. Review the final tree and the full staged change list before committing. Keep
   the refactor and docs together in a dated snapshot commit and tag it
   `Snapshot_2.12.26`.
4. Push the snapshot branch and tag to `Simons-3/cube-adcs-2026`; verify the
   remote commit and tag through the authenticated GitHub CLI.

**Publication gate:** `gh auth status` must succeed in this WSL session. The
user reports being logged in, but the latest CLI check here still reports the
stored token invalid and cannot reach the GitHub API. Publication must wait for
the WSL CLI session to validate. No token should be sent in chat.
