// Offline planner bundle. Edit planner.json or planner-notes.json and rebuild.
window.ADCS_PLANNER = {
  "schemaVersion": 1,
  "edition": "0.7-en",
  "repository": {
    "url": "https://github.com/Simons-3/cube-adcs-2026",
    "branch": "main",
    "analyzedCommit": "4db5432bc01f49c4f231ee62e638c5288c508519",
    "previousAnalyzedCommit": "da3c6662fbafa9e41bda4f4382ebe071a2a66f69",
    "checkedAt": "2026-10-23T11:19:39Z",
    "scope": "Complete Explorer review against integrated main: code, consumers, tests, contracts, maps, task scopes, decisions, source provenance and GitHub PR/issue/CI state.",
    "openPullRequests": [],
    "openIssues": [],
    "limitations": [
      "No open PRs or issues were returned by complete first pages (<100 entries) at this check; this does not establish that teammates have no private work.",
      "C1 host/ESP32 build results remain dated PR #7 records. No new firmware build, board execution, canonical S1 delivery, C ABI parity or GS application is claimed.",
      "152 Python tests with loopback network enabled, 12 DYN1 analytic trajectories, 5 synthetic detector checks and 4 mocked media lifecycle checks passed during this host review. No real webcam/calibration experiment was performed.",
      "PR #13/#15 source heads have successful GitHub validate checks. No workflow run was returned for main 4db5432 or PR #16; launcher paths are outside existing CI filters. These are separate from this review execution.",
      "Three wheels are user-reported. Mounting, inertias, friction, gains, camera intrinsics and limits remain unmeasured/hypothetical. A point observes two angular degrees of freedom; world-up/ideal state supplies roll.",
      "Real-browser Explorer visual QA remains unavailable under the prior local-file preview restriction; offline DOM checks do not establish layout or native browser quality."
    ],
    "githubObservation": {
      "checkedAt": "2026-10-23T11:19:39Z",
      "openPullRequestsReturned": 0,
      "openIssuesReturned": 0,
      "pageSize": 100,
      "complete": true,
      "mainWorkflowRunsReturned": 0,
      "sourceHeadCi": "PR #13 and #15 validate success; no PR #14/#16 checks returned."
    }
  },
  "subsystems": {
    "firmware": "Firmware",
    "protocol": "Shared protocol",
    "ground_station": "Ground Station",
    "simulation": "Simulation",
    "dynamics": "Dynamics model"
  },
  "taskStates": {
    "planned": "Planned",
    "in_progress": "In progress",
    "blocked": "Blocked",
    "implemented": "Implemented",
    "unknown": "Not verified"
  },
  "validationStates": {
    "recorded_pass": "Pass recorded",
    "not_verified": "Not verified",
    "failed": "Failed",
    "not_applicable": "Not applicable"
  },
  "validationKinds": {
    "native": "Host execution",
    "target_build": "Target compilation",
    "hardware": "Physical execution"
  },
  "evidence": {
    "main-tree": {
      "title": "Reviewed main tree",
      "kind": "code",
      "url": "https://github.com/Simons-3/cube-adcs-2026/tree/4db5432bc01f49c4f231ee62e638c5288c508519",
      "note": "Full integrated main tree reviewed on 23 October 2026; private work is not inferred."
    },
    "c1-code": {
      "title": "C1 startup implementation",
      "kind": "code",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Cube_Firmware/components/adcs_core/src/startup_status.cpp",
      "note": "",
      "path": "Cube_Firmware/components/adcs_core/src/startup_status.cpp"
    },
    "c1-doc": {
      "title": "C1 foundation and integration boundaries",
      "kind": "record",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Docs/firmware/C1_FOUNDATION.md",
      "note": "",
      "path": "Docs/firmware/C1_FOUNDATION.md",
      "sourceId": "foundation"
    },
    "protocol": {
      "title": "Python envelope codec",
      "kind": "code",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/tmtc_protocol.py",
      "note": "",
      "path": "tmtc_protocol.py",
      "sourceId": "protocol"
    },
    "icd": {
      "title": "Official preliminary TMTC ICD",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/e6cd7f72a46881dab8b4bdc2fdf1ee3a91f350a9/Docs/TMTC_ICD_v0.1.md",
      "note": "",
      "path": "Docs/TMTC_ICD_v0.1.md",
      "sourceId": "icd"
    },
    "gs-scope": {
      "title": "Ground Station planned scope",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Ground_Station/ground_station/README.md",
      "note": "",
      "path": "Ground_Station/ground_station/README.md",
      "sourceId": "gs"
    },
    "sim-scope": {
      "title": "Simulator planned scope",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Simulator/README.md",
      "note": "",
      "path": "Simulator/README.md",
      "sourceId": "sim"
    },
    "s1-spec": {
      "title": "Shared source-level S1 contract",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/e6cd7f72a46881dab8b4bdc2fdf1ee3a91f350a9/Docs/system_explorer/sources/SHARED_CONTRACT_v0.1.md",
      "note": "Dated documentary source. Its presence does not establish implementation or new owner approval.",
      "path": "Docs/system_explorer/sources/SHARED_CONTRACT_v0.1.md",
      "sourceId": "contract"
    },
    "c2-plan": {
      "title": "C2 proposal and open decisions",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/e6cd7f72a46881dab8b4bdc2fdf1ee3a91f350a9/Docs/system_explorer/sources/C2_PREPARATION_EN.md",
      "note": "Dated documentary source. Its presence does not establish implementation or new owner approval.",
      "path": "Docs/system_explorer/sources/C2_PREPARATION_EN.md",
      "sourceId": "c2"
    },
    "external": {
      "title": "Historical external-interface agreements",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/e6cd7f72a46881dab8b4bdc2fdf1ee3a91f350a9/Docs/system_explorer/sources/EXTERNAL_INTERFACES.md",
      "note": "Dated documentary source. Its presence does not establish implementation or new owner approval.",
      "path": "Docs/system_explorer/sources/EXTERNAL_INTERFACES.md",
      "sourceId": "external"
    },
    "architecture": {
      "title": "Functional architecture and ownership",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/e6cd7f72a46881dab8b4bdc2fdf1ee3a91f350a9/Docs/system_explorer/sources/ARCHITECTURE_AND_OWNERSHIP.md",
      "note": "Dated documentary source. Its presence does not establish implementation or new owner approval.",
      "path": "Docs/system_explorer/sources/ARCHITECTURE_AND_OWNERSHIP.md",
      "sourceId": "architecture"
    },
    "context": {
      "title": "Historical guide context and level criteria",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/e6cd7f72a46881dab8b4bdc2fdf1ee3a91f350a9/Docs/system_explorer/sources/PROJECT_CONTEXT.md",
      "note": "Dated documentary source. Its presence does not establish implementation or new owner approval.",
      "path": "Docs/system_explorer/sources/PROJECT_CONTEXT.md",
      "sourceId": "context"
    },
    "pr7": {
      "title": "PR #7: C1 foundation merged",
      "kind": "pull_request",
      "url": "https://github.com/Simons-3/cube-adcs-2026/pull/7",
      "note": "Merged state verified through GitHub on 22 October 2026. Test claims in a PR are recorded evidence, not rerun firmware tests."
    },
    "pr8": {
      "title": "PR #8: English explorer merged",
      "kind": "pull_request",
      "url": "https://github.com/Simons-3/cube-adcs-2026/pull/8",
      "note": "Merged state verified through GitHub on 22 October 2026. Test claims in a PR are recorded evidence, not rerun firmware tests."
    },
    "pr9": {
      "title": "PR #9: NDJSON example correction merged",
      "kind": "pull_request",
      "url": "https://github.com/Simons-3/cube-adcs-2026/pull/9",
      "note": "Merged state verified through GitHub on 22 October 2026. Test claims in a PR are recorded evidence, not rerun firmware tests."
    },
    "decisions": {
      "title": "Adopted decisions v1.0",
      "kind": "decision",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/780bcbf6dc59ea471a19b900523ef79693493670/Docs/decisions/DECISIONS_BASELINE_v1.0.md",
      "path": "Docs/decisions/DECISIONS_BASELINE_v1.0.md",
      "sourceId": "decisions",
      "note": "Pinned original adoption source; PR #12 verified merged. Scalar-only scope is superseded where baseline 1.1/ICD 0.3/contract 0.2 say so. No implementation or test pass follows from adoption."
    },
    "decision-handoff": {
      "title": "Decision adoption handoff",
      "kind": "decision",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/780bcbf6dc59ea471a19b900523ef79693493670/Docs/decisions/DECISIONS_BASELINE_v1.0.json",
      "path": "Docs/decisions/DECISIONS_BASELINE_v1.0.json",
      "sourceId": "decision-handoff",
      "note": "Pinned original adoption source; PR #12 verified merged. Scalar-only scope is superseded where baseline 1.1/ICD 0.3/contract 0.2 say so. No implementation or test pass follows from adoption."
    },
    "icd02": {
      "title": "TMTC ICD revision 0.2",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/780bcbf6dc59ea471a19b900523ef79693493670/Docs/TMTC_ICD_v0.2.md",
      "path": "Docs/TMTC_ICD_v0.2.md",
      "sourceId": "icd02",
      "note": "Pinned original adoption source; PR #12 verified merged. Scalar-only scope is superseded where baseline 1.1/ICD 0.3/contract 0.2 say so. No implementation or test pass follows from adoption."
    },
    "contract-current": {
      "title": "Versioned S1 source contract v0.1",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/780bcbf6dc59ea471a19b900523ef79693493670/Docs/firmware/SHARED_CONTRACT_v0.1.md",
      "path": "Docs/firmware/SHARED_CONTRACT_v0.1.md",
      "sourceId": "contract-current",
      "note": "Pinned original adoption source; PR #12 verified merged. Scalar-only scope is superseded where baseline 1.1/ICD 0.3/contract 0.2 say so. No implementation or test pass follows from adoption."
    },
    "pr12": {
      "title": "PR #12: adopted decisions and explorer update",
      "kind": "pull_request",
      "url": "https://github.com/Simons-3/cube-adcs-2026/pull/12",
      "note": "Merged as fc0e146; GitHub state verified at this full review."
    },
    "level0-merged": {
      "title": "Level 0/dashboard merged through PR #14",
      "kind": "code",
      "url": "https://github.com/Simons-3/cube-adcs-2026/pull/14",
      "note": "Integrated main da3c666; 68 host tests recorded, no hardware result."
    },
    "decisions11": {
      "title": "Three-wheel baseline 1.1",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Docs/decisions/DECISIONS_BASELINE_v1.1.md",
      "path": "Docs/decisions/DECISIONS_BASELINE_v1.1.md",
      "sourceId": "decisions11",
      "note": "Integrated by PR #15; reviewed at main 4db5432. Hypothetical numerical configuration is not identified hardware."
    },
    "icd03": {
      "title": "Additive full-attitude ICD 0.3",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Docs/TMTC_ICD_v0.3.md",
      "path": "Docs/TMTC_ICD_v0.3.md",
      "sourceId": "icd03",
      "note": "Integrated by PR #15; reviewed at main 4db5432. Hypothetical numerical configuration is not identified hardware."
    },
    "contract3d": {
      "title": "Prospective shared firmware contract 0.2",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Docs/firmware/SHARED_CONTRACT_v0.2.md",
      "path": "Docs/firmware/SHARED_CONTRACT_v0.2.md",
      "sourceId": "contract3d",
      "note": "Integrated by PR #15; reviewed at main 4db5432. Hypothetical numerical configuration is not identified hardware."
    },
    "plant3d": {
      "title": "Coupled three-wheel model and validation scope",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Docs/dynamics/THREE_AXIS.md",
      "path": "Docs/dynamics/THREE_AXIS.md",
      "sourceId": "plant3d",
      "note": "Integrated by PR #15; reviewed at main 4db5432. Hypothetical numerical configuration is not identified hardware."
    },
    "webcam3d": {
      "title": "Three-wheel webcam demonstration and limits",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Docs/Simulator/WEBCAM_3D.md",
      "path": "Docs/Simulator/WEBCAM_3D.md",
      "sourceId": "webcam3d",
      "note": "Integrated by PR #15; reviewed at main 4db5432. Hypothetical numerical configuration is not identified hardware."
    },
    "validation3d": {
      "title": "Executed three-wheel host validation",
      "kind": "record",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Docs/Simulator/VALIDATION_3D.md",
      "path": "Docs/Simulator/VALIDATION_3D.md",
      "sourceId": "validation3d",
      "note": "Integrated by PR #15; reviewed at main 4db5432. Hypothetical numerical configuration is not identified hardware."
    },
    "pr13": {
      "title": "PR #13 · merged",
      "kind": "pull_request",
      "url": "https://github.com/Simons-3/cube-adcs-2026/pull/13",
      "note": "Merged state verified on 23 October 2026 (00e2f49); dated delivery claims remain separate from new review execution."
    },
    "pr14": {
      "title": "PR #14 · merged",
      "kind": "pull_request",
      "url": "https://github.com/Simons-3/cube-adcs-2026/pull/14",
      "note": "Merged state verified on 23 October 2026 (da3c666); dated delivery claims remain separate from new review execution."
    },
    "pr15": {
      "title": "PR #15 · merged",
      "kind": "pull_request",
      "url": "https://github.com/Simons-3/cube-adcs-2026/pull/15",
      "note": "Merged state verified on 23 October 2026 (667fdb6); dated delivery claims remain separate from new review execution."
    },
    "pr16": {
      "title": "PR #16 · merged",
      "kind": "pull_request",
      "url": "https://github.com/Simons-3/cube-adcs-2026/pull/16",
      "note": "Merged state verified on 23 October 2026 (4db5432); dated delivery claims remain separate from new review execution."
    },
    "dyn1": {
      "title": "DYN1 ideal scalar regression",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Simulator/dynamics/README.md",
      "path": "Simulator/dynamics/README.md",
      "sourceId": "dyn1",
      "note": "Integrated main source; reviewed without changing engineering code."
    },
    "dyn-integration": {
      "title": "Integrated DYN1 host data path",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Docs/dynamics/SIMULATOR_INTEGRATION.md",
      "path": "Docs/dynamics/SIMULATOR_INTEGRATION.md",
      "sourceId": "dyn-integration",
      "note": "Integrated main source; reviewed without changing engineering code."
    },
    "level0": {
      "title": "Integrated Level 0 architecture and tests",
      "kind": "specification",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Docs/Simulator/LEVEL0.md",
      "path": "Docs/Simulator/LEVEL0.md",
      "sourceId": "level0",
      "note": "Integrated main source; reviewed without changing engineering code."
    },
    "launchers": {
      "title": "Windows application launchers",
      "kind": "record",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Interfaces/README.md",
      "path": "Interfaces/README.md",
      "sourceId": "launchers",
      "note": "Integrated main source; reviewed without changing engineering code."
    },
    "workflow": {
      "title": "Simulator and dynamics CI workflow",
      "kind": "record",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/.github/workflows/dynamics.yml",
      "path": ".github/workflows/dynamics.yml",
      "sourceId": "workflow",
      "note": "Integrated main source; reviewed without changing engineering code."
    },
    "plant-code": {
      "title": "Coupled three-wheel Python plant",
      "kind": "code",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Simulator/dynamics/three_axis.py",
      "path": "Simulator/dynamics/three_axis.py",
      "note": "Code reviewed at the published main SHA. Host-only scope; no S1/native/embedded/physical acceptance is implied."
    },
    "dyn1-code": {
      "title": "DYN1 ideal Yaw plant",
      "kind": "code",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Simulator/dynamics/yaw.py",
      "path": "Simulator/dynamics/yaw.py",
      "note": "Code reviewed at the published main SHA. Host-only scope; no S1/native/embedded/physical acceptance is implied."
    },
    "endpoint-code": {
      "title": "Python endpoint dispatch/publication",
      "kind": "code",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Simulator/endpoint.py",
      "path": "Simulator/endpoint.py",
      "note": "Code reviewed at the published main SHA. Host-only scope; no S1/native/embedded/physical acceptance is implied."
    },
    "orchestration-code": {
      "title": "Host scheduler and TCP server",
      "kind": "code",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Simulator/server.py",
      "path": "Simulator/server.py",
      "note": "Code reviewed at the published main SHA. Host-only scope; no S1/native/embedded/physical acceptance is implied."
    },
    "demo-code": {
      "title": "Python ideal-state pointing demonstration",
      "kind": "code",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Simulator/pointing3d.py",
      "path": "Simulator/pointing3d.py",
      "note": "Code reviewed at the published main SHA. Host-only scope; no S1/native/embedded/physical acceptance is implied."
    },
    "vision-code": {
      "title": "Host grayscale point detector / virtual image",
      "kind": "code",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Simulator/vision.py",
      "path": "Simulator/vision.py",
      "note": "Code reviewed at the published main SHA. Host-only scope; no S1/native/embedded/physical acceptance is implied."
    },
    "browser-input": {
      "title": "Explicit webcam/replay input lifecycle",
      "kind": "code",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/4db5432bc01f49c4f231ee62e638c5288c508519/Simulator/web/webcam.js",
      "path": "Simulator/web/webcam.js",
      "note": "Code reviewed at the published main SHA. Host-only scope; no S1/native/embedded/physical acceptance is implied."
    },
    "host-tests": {
      "title": "Reviewed executable host regression suite",
      "kind": "code",
      "url": "https://github.com/Simons-3/cube-adcs-2026/tree/4db5432bc01f49c4f231ee62e638c5288c508519/tests",
      "path": "tests",
      "note": "Versioned complete Python/network/browser regression sources executed in this review. Individual task claims apply to their covered host scope; no S1/native/embedded/physical acceptance is implied."
    },
    "ci13": {
      "title": "CI13 validate · success",
      "kind": "record",
      "url": "https://github.com/Simons-3/cube-adcs-2026/actions/runs/39835422987",
      "note": "Successful validate check verified on the merged PR source head; not a workflow run on main 4db5432."
    },
    "ci15": {
      "title": "CI15 validate · success",
      "kind": "record",
      "url": "https://github.com/Simons-3/cube-adcs-2026/actions/runs/39932650591",
      "note": "Successful validate check verified on the merged PR source head; not a workflow run on main 4db5432."
    },
    "review-record": {
      "title": "Complete Explorer review and fresh host execution record",
      "kind": "record",
      "url": "https://github.com/Simons-3/cube-adcs-2026/blob/c74a468d4a3553c927dbda88f59f6b206e7ab709/Docs/system_explorer/REVIEW_2026-10-23.md",
      "path": "Docs/system_explorer/REVIEW_2026-10-23.md",
      "note": "Versioned record of the 23 October review against main 4db5432, including fresh host checks, role-by-role scope and visual/physical limits. Raw local logs are not required to read this record."
    }
  },
  "tasks": [
    {
      "id": "C1",
      "title": "Firmware startup foundation",
      "subsystem": "firmware",
      "state": "implemented",
      "blocks": [
        "startup",
        "firmware"
      ],
      "description": "Portable C++17 startup diagnostics and ESP32-S3 application are integrated. Standby only; no application sensor, motor or network initialization.",
      "owner": "Control",
      "dependsOn": [],
      "decisions": [],
      "acceptance": [
        "One shared portable source list for host and ESP32-S3.",
        "Standby diagnostics without application actuation."
      ],
      "evidence": [
        "c1-code",
        "c1-doc",
        "pr7"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "recorded_pass",
          "evidence": [
            "pr7"
          ],
          "note": "Recorded in the linked evidence; not rerun by this planner review."
        },
        {
          "kind": "target_build",
          "state": "recorded_pass",
          "evidence": [
            "pr7"
          ],
          "note": "Recorded in the linked evidence; not rerun by this planner review."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        }
      ],
      "observationScope": "Integrated main and the linked dated sources; not a claim about unreviewed private work."
    },
    {
      "id": "TMTC-ENVELOPE",
      "title": "Shared Python message envelope",
      "subsystem": "protocol",
      "state": "implemented",
      "blocks": [
        "codec"
      ],
      "description": "Integrated Python codec enforces strict wire integers, finite JSON and bounded ordered NDJSON with valid-prefix retention before a fatal frame. Separate validate_attitude_3d checks the additive full-state payload; this does not deliver a C++ codec or GS UI.",
      "owner": "Shared protocol",
      "dependsOn": [],
      "decisions": [],
      "acceptance": [
        "Preserve strict safe integers and finite/framing checks.",
        "Keep common-envelope validation separate from application payload and endpoint dispatch."
      ],
      "evidence": [
        "protocol",
        "host-tests",
        "pr14",
        "pr15",
        "ci15"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "recorded_pass",
          "evidence": [
            "review-record",
            "host-tests",
            "pr15",
            "validation3d"
          ],
          "note": "Executed during this review at main 4db5432: 152 Python tests with network enabled, plus 12 DYN1 trajectories, 5 synthetic detector and 4 mock lifecycle checks. Applies only to the stated host scope; not S1/embedded/hardware acceptance."
        },
        {
          "kind": "target_build",
          "state": "not_applicable",
          "evidence": [],
          "note": "Python/browser host scope. Native C++/ESP32 compilation and parity are separate pending deliveries."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No measured device, real webcam/calibration, actuator or physical experiment was performed."
        }
      ],
      "observationScope": "Integrated Python-only scope at main 4db5432; reviewed and host tests rerun."
    },
    {
      "id": "TMTC-MIGRATION",
      "title": "Migrate shared consumers to ICD 0.2",
      "subsystem": "protocol",
      "state": "in_progress",
      "blocks": [
        "codec",
        "transport",
        "wire-mapping"
      ],
      "description": "Python shared validation and host endpoint rules for ICD 0.2/0.3 are integrated and tested. GS application and embedded/C++ consumers are still pending; this cross-consumer migration is partially complete.",
      "owner": "Shared protocol + endpoint owners",
      "dependsOn": [
        "TMTC-ENVELOPE"
      ],
      "decisions": [
        "D-C2-01",
        "D-C2-02",
        "D-C2-03",
        "D-C2-04",
        "D-CONTRACT-3D"
      ],
      "acceptance": [
        "Verify strict integer types and inclusive [0, 9007199254740991] boundaries without floating-point conversion.",
        "Verify exact empty command payloads, negative ACK, reserved directions, fatal errors and valid-before-invalid batch ordering.",
        "Coordinate STANDBY fixtures, sender sequence/exhaustion, usable-only publication and GS stale/reconnect behavior."
      ],
      "evidence": [
        "protocol",
        "endpoint-code",
        "icd02",
        "icd03",
        "contract3d",
        "pr14",
        "pr15"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "recorded_pass",
          "evidence": [
            "review-record",
            "host-tests",
            "pr15",
            "validation3d"
          ],
          "note": "Executed during this review at main 4db5432: 152 Python tests with network enabled, plus 12 DYN1 trajectories, 5 synthetic detector and 4 mock lifecycle checks. Applies only to the stated host scope; not S1/embedded/hardware acceptance."
        },
        {
          "kind": "target_build",
          "state": "not_applicable",
          "evidence": [],
          "note": "Python/browser host scope. Native C++/ESP32 compilation and parity are separate pending deliveries."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No measured device, real webcam/calibration, actuator or physical experiment was performed."
        }
      ],
      "observationScope": "Python/host portion verified at current main; no GS or C++ consumer delivery is inferred."
    },
    {
      "id": "S1",
      "title": "Shared data and telemetry snapshot delivery",
      "subsystem": "firmware",
      "state": "unknown",
      "blocks": [
        "samples",
        "validation",
        "snapshot"
      ],
      "description": "Canonical S1 C++ types/validation/snapshot source files are not delivered in reviewed main: only startup_status.cpp is registered. Prospective contract 0.2 defines full quaternion/body-rate/three-wheel semantics; Python-local sample records are not S1.",
      "owner": "Sensing",
      "dependsOn": [],
      "decisions": [
        "D-CONTRACT-3D"
      ],
      "acceptance": [
        "Deliver canonical 3D types, validity/clock/epoch rules, snapshot API and actual source/test manifests.",
        "Preserve legacy scalar projection compatibility without duplicate Control-side types."
      ],
      "evidence": [
        "contract3d",
        "c1-doc",
        "main-tree"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "target_build",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        }
      ],
      "observationScope": "Actual firmware tree/source manifest reviewed at main 4db5432; teammate private work is not assessed."
    },
    {
      "id": "C1-S1",
      "title": "Integrate delivered S1 with the foundation",
      "subsystem": "firmware",
      "state": "blocked",
      "blocks": [
        "firmware",
        "samples",
        "snapshot"
      ],
      "description": "Integration needs the actual S1 delivery and signatures. Do not create duplicate shared types to bypass this dependency.",
      "owner": "Control + Sensing",
      "dependsOn": [
        "C1",
        "S1"
      ],
      "decisions": [],
      "acceptance": [
        "Register actual S1 sources and tests.",
        "Verify a fixture-fed snapshot consumer and both builds."
      ],
      "evidence": [
        "c1-doc",
        "c2-plan"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "target_build",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        }
      ],
      "observationScope": "Integrated main and the linked dated sources; not a claim about unreviewed private work."
    },
    {
      "id": "C2",
      "title": "GET_STATUS service and command dispatch",
      "subsystem": "firmware",
      "state": "blocked",
      "blocks": [
        "tmtc",
        "dispatcher",
        "wire-mapping"
      ],
      "description": "The adopted ICD 0.2 defines byte-fed GET_STATUS handling and S1 snapshot mapping. C2 still needs actual S1 delivery/integration and conforming protocol consumers; the physical TCP adapter is separate work.",
      "owner": "Control",
      "dependsOn": [
        "C1-S1",
        "TMTC-MIGRATION"
      ],
      "decisions": [
        "D-C2-01",
        "D-C2-02",
        "D-C2-03",
        "D-C2-04",
        "D-CONTRACT-3D"
      ],
      "acceptance": [
        "Consume the delivered S1 API without duplicate types.",
        "Verify strict integers, exact empty GET_STATUS, positive/negative ACK, reserved directions, response order, fragmentation and fatal receive handling.",
        "Publish usable attitude only under configurable timing; verify Python/C++ fixtures."
      ],
      "evidence": [
        "decisions",
        "icd02",
        "c2-plan",
        "external"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "target_build",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        }
      ],
      "observationScope": "Integrated main and the linked dated sources; not a claim about unreviewed private work."
    },
    {
      "id": "GS-CLIENT",
      "title": "Ground Station client and displays",
      "subsystem": "ground_station",
      "state": "planned",
      "blocks": [
        "gs"
      ],
      "description": "Reviewed directory still contains a README and no executable GS client. Future application must adopt ICD 0.3 full attitude, independent availability/projection handling, endpoint selection and receive-age stale/reconnect states. Simulator dashboard is a separate host diagnostic UI.",
      "owner": "Ground Station",
      "dependsOn": [
        "TMTC-ENVELOPE"
      ],
      "decisions": [
        "D-C2-01",
        "D-C2-02",
        "D-CONTRACT-3D"
      ],
      "acceptance": [
        "Implement the adopted Level 0 transaction and configurable endpoint/port.",
        "Use GS monotonic receive time; no attitude until the first valid packet, stale at >=500 ms, reset availability on reconnect."
      ],
      "evidence": [
        "gs-scope",
        "icd03",
        "main-tree"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "target_build",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        }
      ],
      "observationScope": "Ground Station directory reviewed at current main; no application or GS integration test is claimed."
    },
    {
      "id": "SIM-ENDPOINT",
      "title": "Simulator Level 0 TCP endpoint",
      "subsystem": "simulation",
      "state": "implemented",
      "blocks": [
        "simulator",
        "transport"
      ],
      "description": "Integrated TCP/NDJSON server, Python command dispatch, bounded ordered error handling, sender sequences and loopback diagnostic dashboard. webcam3d adds coherent full-state publication; the dashboard and automated clients are not the Ground Station application.",
      "owner": "Cube Simulator",
      "dependsOn": [
        "TMTC-ENVELOPE"
      ],
      "decisions": [],
      "acceptance": [
        "Implement the adopted TCP transaction, port 5000 default and one active client.",
        "Verify availability, reconnect and sequence semantics; label fictitious data internally."
      ],
      "evidence": [
        "endpoint-code",
        "orchestration-code",
        "level0",
        "icd03",
        "pr14",
        "pr15",
        "host-tests"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "recorded_pass",
          "evidence": [
            "review-record",
            "host-tests",
            "pr15",
            "validation3d"
          ],
          "note": "Executed during this review at main 4db5432: 152 Python tests with network enabled, plus 12 DYN1 trajectories, 5 synthetic detector and 4 mock lifecycle checks. Applies only to the stated host scope; not S1/embedded/hardware acceptance."
        },
        {
          "kind": "target_build",
          "state": "not_applicable",
          "evidence": [],
          "note": "Python/browser host scope. Native C++/ESP32 compilation and parity are separate pending deliveries."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No measured device, real webcam/calibration, actuator or physical experiment was performed."
        }
      ],
      "observationScope": "Implemented host server/dashboard only; default CLI TCP 5000 / HTTP 8000, Windows launcher 5002 / 8002. No ESP32 Wi-Fi or GS application result."
    },
    {
      "id": "PLANT",
      "title": "Ideal rotational plant · DYN1 and coupled 3D",
      "subsystem": "dynamics",
      "state": "implemented",
      "blocks": [
        "dynamics"
      ],
      "description": "Integrated mathematical Python models: DYN1 scalar reduction and coupled quaternion/three-wheel rigid-body dynamics with explicit torques, inertia conventions, time and RK4. Parameters are hypothetical; physical identification/calibration is tracked separately in PLANT-ID.",
      "owner": "Dynamics Model",
      "dependsOn": [],
      "decisions": [
        "D-PLANT"
      ],
      "acceptance": [
        "Preserve coupled momentum/rotation/work-energy, nonlinear refinement and DYN1 reduction tests.",
        "Keep hypothetical fixture parameters, measured hardware parameters and physical acceptance distinct."
      ],
      "evidence": [
        "plant-code",
        "dyn1-code",
        "plant3d",
        "dyn1",
        "dyn-integration",
        "pr13",
        "pr15",
        "ci15",
        "host-tests"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "recorded_pass",
          "evidence": [
            "review-record",
            "host-tests",
            "pr15",
            "validation3d"
          ],
          "note": "Executed during this review at main 4db5432: 152 Python tests with network enabled, plus 12 DYN1 trajectories, 5 synthetic detector and 4 mock lifecycle checks. Applies only to the stated host scope; not S1/embedded/hardware acceptance."
        },
        {
          "kind": "target_build",
          "state": "not_applicable",
          "evidence": [],
          "note": "Python/browser host scope. Native C++/ESP32 compilation and parity are separate pending deliveries."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No measured device, real webcam/calibration, actuator or physical experiment was performed."
        }
      ],
      "observationScope": "Implemented ideal mathematical host model at main 4db5432; not a calibrated physical model or embedded algorithm."
    },
    {
      "id": "SIM-BRIDGE",
      "title": "Connect simulation to portable algorithms",
      "subsystem": "simulation",
      "state": "blocked",
      "blocks": [
        "portable-core",
        "sim-io",
        "sim-runtime"
      ],
      "description": "The selected SIL bridge is Python ctypes calling a native C++17 library through a versioned C ABI. Implementation remains blocked on the actual S1 types and reusable algorithms; adopting the interface is not a working bridge.",
      "owner": "Cube Simulator + Control + Sensing",
      "dependsOn": [
        "S1"
      ],
      "decisions": [
        "D-BRIDGE",
        "D-CONTRACT-3D"
      ],
      "acceptance": [
        "Implement explicit create/destroy/reset/synchronous step using canonical S1 types.",
        "Verify fixed layout/ownership, two-instance isolation, reset reproducibility, explicit time and direct-native/Python parity."
      ],
      "evidence": [
        "decisions",
        "icd02",
        "external",
        "s1-spec"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "target_build",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        }
      ],
      "observationScope": "Integrated main and the linked dated sources; not a claim about unreviewed private work."
    },
    {
      "id": "SENSORS",
      "title": "Acquire and normalize sensor samples",
      "subsystem": "firmware",
      "state": "planned",
      "blocks": [
        "inertial",
        "acquisition",
        "imu-driver",
        "mag-driver"
      ],
      "description": "Future IMU and magnetometer adapters supply normalized values with metadata. Pinout and guide device references are not physical validation.",
      "owner": "Sensing",
      "dependsOn": [],
      "decisions": [
        "D-HARDWARE"
      ],
      "acceptance": [
        "Verify actual device mapping and units.",
        "Provide timestamped samples with explicit validity."
      ],
      "evidence": [
        "s1-spec",
        "context",
        "architecture"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "target_build",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        }
      ],
      "observationScope": "Integrated main and the linked dated sources; not a claim about unreviewed private work."
    },
    {
      "id": "ESTIMATION",
      "title": "Onboard full-attitude estimation",
      "subsystem": "firmware",
      "state": "planned",
      "blocks": [
        "estimator"
      ],
      "description": "Canonical full quaternion/body-rate estimation, sensor calibration and validity remain future firmware work. Host demo uses ideal physical truth, not an IMU estimator; Euler-Yaw derivative differs from body-Z rate in general 3D motion.",
      "owner": "Sensing",
      "dependsOn": [
        "S1",
        "PLANT"
      ],
      "decisions": [],
      "acceptance": [
        "Deliver estimated quaternion/body angular velocity with canonical metadata and calibrated sensor inputs.",
        "Validate against independent ground truth; keep legacy Euler projection separately checked."
      ],
      "evidence": [
        "contract3d",
        "webcam3d",
        "main-tree"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "target_build",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        }
      ],
      "observationScope": "Integrated main and the linked dated sources; not a claim about unreviewed private work."
    },
    {
      "id": "ACTUATION",
      "title": "Motor command and CAN-FD adaptation",
      "subsystem": "firmware",
      "state": "planned",
      "blocks": [
        "actuator",
        "motor-service",
        "motor-adapter",
        "moteus",
        "wheel"
      ],
      "description": "The adopted mapping distinguishes Disabled, MotorTorque and RelativeWheelSpeed and converts desired body reaction torque to motor-on-wheel torque once in Motor Command & Status. Actual limits, expiry, feedback, signs/scales and acceptance still require delivered hardware evidence.",
      "owner": "Control",
      "dependsOn": [],
      "decisions": [
        "D-HARDWARE",
        "D-PLANT"
      ],
      "acceptance": [
        "Verify physical controller capabilities, limits, watchdog/expiry and disabled behavior before actuation.",
        "Preserve the adopted torque conversion and relative wheel-speed semantics."
      ],
      "evidence": [
        "decisions",
        "icd02",
        "external",
        "s1-spec",
        "context"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "target_build",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        }
      ],
      "observationScope": "Integrated main and the linked dated sources; not a claim about unreviewed private work."
    },
    {
      "id": "YAW-CONTROL",
      "title": "Onboard attitude control · Yaw regression and 3D",
      "subsystem": "firmware",
      "state": "planned",
      "blocks": [
        "controller",
        "modes"
      ],
      "description": "Portable/onboard control, modes, gains and verified actuation are not delivered. The integrated Python demonstration PD uses ideal state and hypothetical limits; it is tracked under SIM-3D-DEMO rather than counted as firmware control.",
      "owner": "Control + Dynamics",
      "dependsOn": [
        "PLANT",
        "ESTIMATION",
        "ACTUATION"
      ],
      "decisions": [],
      "acceptance": [
        "Implement and tune Yaw/body-rate control using usable estimates and the adopted sign conventions.",
        "Record convergence, configured limits and the corresponding level evidence."
      ],
      "evidence": [
        "contract3d",
        "demo-code",
        "webcam3d",
        "main-tree"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "target_build",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        }
      ],
      "observationScope": "Integrated main and the linked dated sources; not a claim about unreviewed private work."
    },
    {
      "id": "VISION",
      "title": "Onboard calibrated visual reference chain",
      "subsystem": "firmware",
      "state": "planned",
      "blocks": [
        "camera",
        "vision",
        "target"
      ],
      "description": "Host detection/input/virtual camera exist under HOST-VISION. Onboard camera adapters, calibrated intrinsics/mounting, canonical S1 estimates and portable visual processing remain pending. One point constrains direction (two DOF); roll reference is explicitly inertial/world-up.",
      "owner": "Sensing / Vision",
      "dependsOn": [],
      "decisions": [
        "D-HARDWARE",
        "D-VISION"
      ],
      "acceptance": [
        "Deliver calibrated camera-to-body geometry and timestamped ray/availability under contract 0.2.",
        "Use estimated capture-time attitude; validate latency, loss/occlusion and reacquisition on the intended platform."
      ],
      "evidence": [
        "contract3d",
        "webcam3d",
        "vision-code",
        "decisions11"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "target_build",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        }
      ],
      "observationScope": "Integrated main and the linked dated sources; not a claim about unreviewed private work."
    },
    {
      "id": "HW-TRANSPORT",
      "title": "Implement selected Wi-Fi TCP transport",
      "subsystem": "firmware",
      "state": "planned",
      "blocks": [
        "transport",
        "tmtc"
      ],
      "description": "ESP32 Wi-Fi/TCP adapter remains planned. The host TCP server is delivered separately and does not establish radio, ESP32 scheduling or physical link operation.",
      "owner": "Control with endpoint owners",
      "dependsOn": [],
      "decisions": [
        "D-TRANSPORT"
      ],
      "acceptance": [
        "Implement the adopted transport with bounded NDJSON framing and manual reconnect.",
        "Keep credentials local; verify actual network/target behavior separately from host tests."
      ],
      "evidence": [
        "decisions",
        "endpoint-code",
        "main-tree"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "target_build",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        }
      ],
      "observationScope": "Integrated main and the linked dated sources; not a claim about unreviewed private work."
    },
    {
      "id": "LEVEL-VALIDATION",
      "title": "Demonstrate the project levels",
      "subsystem": "simulation",
      "state": "planned",
      "blocks": [
        "cube",
        "simulator"
      ],
      "description": "Host TCP/HTTP and demonstration evidence is recorded, but the real GS application, portable algorithm parity, embedded timing and physical acceptance remain outstanding. No whole-project Level 0, SIL/PIL/HIL completion is inferred from the host demo.",
      "owner": "Project team",
      "dependsOn": [
        "GS-CLIENT",
        "SIM-ENDPOINT"
      ],
      "decisions": [],
      "acceptance": [
        "Record each level with its actual test environment.",
        "Keep host execution, target compilation and physical evidence separate."
      ],
      "evidence": [
        "pr14",
        "pr15",
        "pr16",
        "webcam3d",
        "contract3d",
        "context"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "target_build",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting validation result reviewed for this task."
        }
      ],
      "observationScope": "Integrated main and the linked dated sources; not a claim about unreviewed private work."
    },
    {
      "id": "SIM-3D-DEMO",
      "title": "Three-wheel webcam host demonstration",
      "subsystem": "simulation",
      "state": "implemented",
      "blocks": [
        "simulator",
        "sim-io",
        "sim-runtime",
        "dynamics"
      ],
      "description": "Integrated Python host demonstration connects bounded webcam/replay metadata or virtual-camera feedback to ideal-state PD, torque allocation/limits, a coupled physical plant, full quaternion display and additive telemetry. A point gives two angles; world-up/ideal state supplies roll. This does not complete the entire simulator or any Cube_Firmware/SIL/hardware level.",
      "owner": "Cube Simulator + Dynamics",
      "dependsOn": [
        "SIM-ENDPOINT",
        "PLANT",
        "HOST-VISION"
      ],
      "decisions": [
        "D-PLANT",
        "D-HARDWARE",
        "D-VISION"
      ],
      "acceptance": [
        "Verify horizontal/vertical/diagonal physical tracking and world-up roll without pixel-to-pose assignment.",
        "Verify capture/ingress clocks, loss/stale/recovery, bounded input/torque and all legacy TCP/HTTP regressions.",
        "Report physical/synthetic/mock/real-webcam evidence separately; preserve canonical S1 ownership."
      ],
      "evidence": [
        "demo-code",
        "webcam3d",
        "plant3d",
        "icd03",
        "validation3d",
        "pr15",
        "ci15",
        "host-tests"
      ],
      "validation": [
        {
          "kind": "native",
          "state": "recorded_pass",
          "evidence": [
            "review-record",
            "host-tests",
            "pr15",
            "validation3d"
          ],
          "note": "Executed during this review at main 4db5432: 152 Python tests with network enabled, plus 12 DYN1 trajectories, 5 synthetic detector and 4 mock lifecycle checks. Applies only to the stated host scope; not S1/embedded/hardware acceptance."
        },
        {
          "kind": "target_build",
          "state": "not_applicable",
          "evidence": [],
          "note": "Python/browser host scope. Native C++/ESP32 compilation and parity are separate pending deliveries."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No measured device, real webcam/calibration, actuator or physical experiment was performed."
        }
      ],
      "observationScope": "Integrated host demo at main 4db5432; hypothetical mounting, gains and limits, explicitly ideal feedback. Native algorithms/S1/bridge remain pending."
    },
    {
      "id": "PLANT-ID",
      "title": "Identify/calibrate physical model parameters",
      "subsystem": "dynamics",
      "state": "planned",
      "blocks": [
        "dynamics"
      ],
      "description": "Identify actual inertia tensor, wheel inertias/axes, friction and actuator response/limits with provenance and uncertainty. Existing mathematical-model tests do not supply these measurements.",
      "owner": "Dynamics Model + relevant hardware owners",
      "dependsOn": [],
      "decisions": [
        "D-PLANT",
        "D-HARDWARE"
      ],
      "evidence": [
        "decisions11",
        "plant3d"
      ],
      "acceptance": [
        "Record measured mounting/parameters separately from hypothetical fixtures.",
        "Validate the model against physical experiments before claiming calibrated behavior."
      ],
      "observationScope": "Scope reviewed at integrated main 4db5432; implementation, hypothetical fixtures and physical validation remain distinct.",
      "validation": [
        {
          "kind": "native",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting result for this dimension is claimed."
        },
        {
          "kind": "target_build",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting result for this dimension is claimed."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting result for this dimension is claimed."
        }
      ]
    },
    {
      "id": "HOST-VISION",
      "title": "Host webcam/replay detector and virtual camera",
      "subsystem": "simulation",
      "state": "implemented",
      "blocks": [
        "vision"
      ],
      "description": "Browser webcam lifecycle/replay, simple point detector, validated local metadata channel and synthetic virtual-camera route are implemented. Five detector and four media mocks plus host regressions are evidence; real webcam quality and calibration are not.",
      "owner": "Cube Simulator",
      "dependsOn": [],
      "decisions": [
        "D-VISION",
        "D-HARDWARE"
      ],
      "evidence": [
        "browser-input",
        "vision-code",
        "demo-code",
        "webcam3d",
        "pr15",
        "host-tests"
      ],
      "acceptance": [
        "Preserve explicit camera start/stop, aspect ratio, synthetic replay and bounded metadata-only ingress.",
        "Keep synthetic/mock evidence separate from real-camera/onboard sensing acceptance."
      ],
      "observationScope": "Scope reviewed at integrated main 4db5432; implementation, hypothetical fixtures and physical validation remain distinct.",
      "validation": [
        {
          "kind": "native",
          "state": "recorded_pass",
          "evidence": [
            "review-record",
            "host-tests",
            "pr15",
            "validation3d"
          ],
          "note": "Executed during this review at main 4db5432: 152 Python tests with network enabled, plus 12 DYN1 trajectories, 5 synthetic detector and 4 mock lifecycle checks. Applies only to the stated host scope; not S1/embedded/hardware acceptance."
        },
        {
          "kind": "target_build",
          "state": "not_applicable",
          "evidence": [],
          "note": "Python/browser host scope. Native C++/ESP32 compilation and parity are separate pending deliveries."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No measured device, real webcam/calibration, actuator or physical experiment was performed."
        }
      ]
    },
    {
      "id": "APP-LAUNCHERS",
      "title": "Windows simulator and Explorer launchers",
      "subsystem": "simulation",
      "state": "implemented",
      "blocks": [
        "sim-runtime"
      ],
      "description": "Integrated interfaces launchers select a Python runtime and open the host simulator or offline Explorer independently of working directory. Ground Station launcher is absent because its application is not implemented.",
      "owner": "Cube Simulator",
      "dependsOn": [],
      "decisions": [],
      "evidence": [
        "launchers",
        "pr16"
      ],
      "acceptance": [
        "Preserve independent working-directory operation and visible startup errors.",
        "Keep CLI defaults (5000/8000) distinct from launcher ports (5002/8002)."
      ],
      "observationScope": "Scope reviewed at integrated main 4db5432; implementation, hypothetical fixtures and physical validation remain distinct.",
      "validation": [
        {
          "kind": "native",
          "state": "recorded_pass",
          "evidence": [
            "pr16"
          ],
          "note": "Dated PR #16 record: actual Windows launchers exercised from another working directory, HTTP full-state/TCP query and Explorer dispatch. Not rerun in this review; scripts and their consumers were read."
        },
        {
          "kind": "target_build",
          "state": "not_applicable",
          "evidence": [],
          "note": "Windows command launchers are not an embedded/native algorithm build."
        },
        {
          "kind": "hardware",
          "state": "not_verified",
          "evidence": [],
          "note": "No supporting result for this dimension is claimed."
        }
      ]
    }
  ],
  "decisions": [
    {
      "id": "D-C2-01",
      "title": "Wire mode values",
      "state": "resolved",
      "owner": "GS + Cube Simulator + firmware",
      "blocks": [
        "tmtc",
        "modes",
        "snapshot"
      ],
      "question": "What does mode mean on the wire and which value represents firmware Standby?",
      "proposal": "The C2 plan proposes operational-mode semantics. The SIMULATION example is not an approved firmware mode.",
      "resolution": "Operational mode; Standby maps to STANDBY on both Simulator and ESP32. Adopted on 22 October 2026 under explicit user delegation; versioned in merged PR #12; original adoption was pending at its historical review. Implementation and consumer conformance remain separate delivery work.",
      "evidence": [
        "decisions",
        "decision-handoff",
        "icd02",
        "pr12",
        "c2-plan",
        "external"
      ]
    },
    {
      "id": "D-C2-02",
      "title": "Unavailable attitude publication",
      "state": "resolved",
      "owner": "GS + Cube Simulator + firmware",
      "blocks": [
        "telemetry",
        "snapshot",
        "gs"
      ],
      "question": "How should the endpoint and GS handle unavailable or unusable attitude?",
      "proposal": "C2 proposes keeping SYSTEM_STATUS and omitting ATTITUDE_DATA until usable; GS indication and timing still need agreement.",
      "resolution": "Publish usable attitude only; initial telemetry 10 Hz, source max age 250000 us, GS stale at 500 ms local receive age. Adopted on 22 October 2026 under explicit user delegation; versioned in merged PR #12; original adoption was pending at its historical review. Remaining delivery/evidence: Implement and verify availability, timeout and reconnect behavior.",
      "evidence": [
        "decisions",
        "decision-handoff",
        "icd02",
        "pr12",
        "c2-plan",
        "s1-spec"
      ]
    },
    {
      "id": "D-C2-03",
      "title": "Invalid GET_STATUS payload",
      "state": "resolved",
      "owner": "GS + Cube Simulator + firmware",
      "blocks": [
        "dispatcher",
        "codec"
      ],
      "question": "How should a valid envelope with non-empty GET_STATUS data be rejected?",
      "proposal": "C2 proposes ACK accepted=false without SYSTEM_STATUS; do not add reason/error fields without agreement.",
      "resolution": "GET_STATUS requires exactly data={}; invalid command payload receives negative ACK without SYSTEM_STATUS. Adopted on 22 October 2026 under explicit user delegation; versioned in merged PR #12; original adoption was pending at its historical review. Remaining delivery/evidence: Implement payload and direction validation and shared examples.",
      "evidence": [
        "decisions",
        "decision-handoff",
        "icd02",
        "pr12",
        "c2-plan"
      ]
    },
    {
      "id": "D-C2-04",
      "title": "Common integer range",
      "state": "resolved",
      "owner": "GS + Cube Simulator + firmware",
      "blocks": [
        "codec",
        "wire-mapping"
      ],
      "question": "Which exact integer range is supported across Python and the future C++ codec?",
      "proposal": "Agree and test a shared range; internal uint64_t does not authorize changing the wire contract.",
      "resolution": "Strict JSON integer sequence/time fields in [0, 9007199254740991]; internal uint64_t remains unchanged. Adopted on 22 October 2026 under explicit user delegation; versioned in merged PR #12; original adoption was pending at its historical review. Remaining delivery/evidence: Update Python and C++ validation and ICD; verify boundary behavior.",
      "evidence": [
        "decisions",
        "decision-handoff",
        "icd02",
        "pr12",
        "c2-plan"
      ]
    },
    {
      "id": "D-BRIDGE",
      "title": "Simulator/native-code bridge",
      "state": "resolved",
      "owner": "Cube Simulator + Control + Sensing",
      "blocks": [
        "portable-core",
        "sim-runtime"
      ],
      "question": "Which concrete ABI or bridge implements deterministic step and reset?",
      "proposal": "C ABI/native library is a candidate; no bridge choice is established by the handoff.",
      "resolution": "Native C++17 library with a versioned C ABI called from Python ctypes; synchronous deterministic step/reset. Adopted on 22 October 2026 under explicit user delegation; versioned in merged PR #12; original adoption was pending at its historical review. Remaining delivery/evidence: Implement J1; verify isolation, reset, time and native/Python parity.",
      "evidence": [
        "decisions",
        "decision-handoff",
        "icd02",
        "pr12",
        "external"
      ]
    },
    {
      "id": "D-PLANT",
      "title": "Plant parameter identification and validation",
      "state": "open",
      "owner": "Dynamics Model + Control + Cube Simulator",
      "blocks": [
        "dynamics",
        "controller",
        "wheel"
      ],
      "question": "Coupled three-wheel architecture is adopted and its ideal mathematical model is implemented. Parameter identification remains open: what measured inertia tensor, wheel axes/inertias, friction and actuator response/limits support physical use?",
      "proposal": "Record parameter provenance and an explicit motor-torque/body-reaction conversion point.",
      "resolution": "Current integrated baseline 1.1: three reported wheels, coupled quaternion/body-rate model and timestamped two-angle target direction; world-up/ideal state supplies roll in the host demo. Mathematical implementation is present; mounting, parameters, camera calibration and hardware acceptance remain unverified. Coupled three-wheel architecture is adopted with Hamilton quaternion state. Parameter identification remains open for actual mounting, inertia tensor, friction and actuator acceptance. Historical baseline 1.0 resolution retained: Aligned Yaw plant; explicit motor-on-wheel torque and one body-reaction sign conversion; initial RK4 1 ms plant and 10 ms algorithm test profile. Adopted on 22 October 2026 under explicit user delegation; versioned in merged PR #12; original adoption was pending at its historical review. Remaining delivery/evidence: Identify body/wheel inertias, friction and actuator response/limits with provenance. Verify numerical convergence and model invariants. Successor baseline 1.1: user-confirmed three wheels, coupled full attitude, timestamped 2D target direction and independent inertial/world-up roll. DYN1 is a regression; physical identification/acceptance remains open.",
      "evidence": [
        "decisions11",
        "pr15",
        "plant3d",
        "decisions",
        "decision-handoff",
        "icd02",
        "pr12",
        "external",
        "s1-spec",
        "contract3d"
      ]
    },
    {
      "id": "D-HARDWARE",
      "title": "Delivered devices and physical mappings",
      "state": "open",
      "owner": "Relevant firmware owners + project team",
      "blocks": [
        "camera",
        "inertial",
        "battery",
        "motor-adapter",
        "moteus"
      ],
      "question": "Three supplied wheels are user-confirmed. What are their actual mounting axes, device identities, wiring, signs/scales and accepted operating limits?",
      "proposal": "Verify the kit and mappings; guide references alone are not bench evidence.",
      "resolution": "Current integrated baseline 1.1: three reported wheels, coupled quaternion/body-rate model and timestamped two-angle target direction; world-up/ideal state supplies roll in the host demo. Mathematical implementation is present; mounting, parameters, camera calibration and hardware acceptance remain unverified. Normalized device-independent interfaces and hardware acceptance procedure; simulated vision starts with configurable GRAY8 320x240. Adopted on 22 October 2026 under explicit user delegation; versioned in merged PR #12; original adoption was pending at its historical review. Remaining delivery/evidence: Identify delivered devices and verify wiring, scales, calibration and operating limits before physical activation. Successor baseline 1.1: user-confirmed three wheels, coupled full attitude, timestamped 2D target direction and independent inertial/world-up roll. DYN1 is a regression; physical identification/acceptance remains open.",
      "evidence": [
        "decisions11",
        "pr15",
        "plant3d",
        "decisions",
        "decision-handoff",
        "icd02",
        "pr12",
        "context",
        "external",
        "contract3d"
      ]
    },
    {
      "id": "D-VISION",
      "title": "Visual/inertial strategy",
      "state": "resolved",
      "owner": "Sensing + Control",
      "blocks": [
        "vision",
        "estimator",
        "modes"
      ],
      "question": "How is visual error used coherently with inertial estimation/reference selection?",
      "proposal": "Select a strategy before the corresponding visual-pointing integration; no extra mandatory feedback path is assumed.",
      "resolution": "Current integrated baseline 1.1: three reported wheels, coupled quaternion/body-rate model and timestamped two-angle target direction; world-up/ideal state supplies roll in the host demo. Mathematical implementation is present; mounting, parameters, camera calibration and hardware acceptance remain unverified. Timestamped visual target direction updates the existing Yaw/body-rate chain; inertial hold during loss, limited reacquisition, no invented zero error. Adopted on 22 October 2026 under explicit user delegation; versioned in merged PR #12; original adoption was pending at its historical review. Remaining delivery/evidence: Implement sensing/control features and verify latency, occlusion, tracking and tuning. Successor baseline 1.1: user-confirmed three wheels, coupled full attitude, timestamped 2D target direction and independent inertial/world-up roll. DYN1 is a regression; physical identification/acceptance remains open.",
      "evidence": [
        "decisions11",
        "pr15",
        "plant3d",
        "decisions",
        "decision-handoff",
        "icd02",
        "pr12",
        "architecture",
        "external",
        "contract3d"
      ]
    },
    {
      "id": "D-TRANSPORT",
      "title": "Initial ESP32 communication transport",
      "state": "resolved",
      "owner": "Control + GS + Cube Simulator",
      "blocks": [
        "transport"
      ],
      "question": "Which initial physical transport and framing should the ESP32 endpoint use?",
      "proposal": "TCP over Wi-Fi is a candidate. BLE would need a separate transport/framing definition.",
      "resolution": "TCP/UTF-8 NDJSON over Wi-Fi station mode; cube server, GS client, configurable endpoint, default port 5000, one active GS connection. Adopted on 22 October 2026 under explicit user delegation; versioned in merged PR #12; original adoption was pending at its historical review. Remaining delivery/evidence: Implement adapters and verify real network/target operation separately from host tests.",
      "evidence": [
        "decisions",
        "decision-handoff",
        "icd02",
        "pr12",
        "external"
      ]
    },
    {
      "id": "D-CONTRACT-3D",
      "title": "Full-attitude source/wire contract successor",
      "state": "resolved",
      "owner": "Sensing canonical types + Control / endpoint consumers",
      "blocks": [
        "samples",
        "snapshot",
        "codec",
        "gs",
        "portable-core"
      ],
      "question": "Which three-wheel/full-attitude source and telemetry profile supersedes the scalar full-system assumption?",
      "proposal": "The earlier scalar S1/ICD profile remains a regression case rather than the full three-wheel contract.",
      "resolution": "Adopted baseline 1.1, prospective shared contract 0.2 and additive ICD 0.3 are integrated through PR #15. Hamilton wxyz body-to-world quaternion, body XYZ rate and W1/W2/W3 relative wheel rates are defined; canonical S1 headers, C++ mappings, native ABI and GS presentation remain delivery work. No new command or operating mode is introduced.",
      "evidence": [
        "decisions11",
        "contract3d",
        "icd03",
        "pr15"
      ]
    }
  ],
  "history": [
    {
      "id": "baseline-2026-10-22",
      "date": "2026-10-22",
      "fromCommit": null,
      "toCommit": "e6cd7f72a46881dab8b4bdc2fdf1ee3a91f350a9",
      "summary": "Initial planner baseline; no previous weekly comparison exists.",
      "changes": [
        {
          "category": "engineering",
          "text": "C1 startup foundation is integrated; host execution and ESP32-S3 compilation are recorded in PR #7.",
          "evidence": [
            "pr7"
          ],
          "tasks": [
            "C1"
          ]
        },
        {
          "category": "engineering",
          "text": "The shared Python TMTC envelope exists; network endpoints and application command handling remain separate work.",
          "evidence": [
            "protocol",
            "icd"
          ],
          "tasks": [
            "TMTC-ENVELOPE"
          ]
        },
        {
          "category": "documentation",
          "text": "The English explorer and its single-line NDJSON copy correction are integrated. These documentation changes do not establish new ADCS subsystem capabilities.",
          "evidence": [
            "pr8",
            "pr9"
          ],
          "tasks": []
        }
      ]
    },
    {
      "id": "decision-overlay-2026-10-22",
      "date": "2026-10-22",
      "fromCommit": "e6cd7f72a46881dab8b4bdc2fdf1ee3a91f350a9",
      "toCommit": "e6cd7f72a46881dab8b4bdc2fdf1ee3a91f350a9",
      "sourceCommit": "780bcbf6dc59ea471a19b900523ef79693493670",
      "publicationState": "pending_merge",
      "summary": "Decision adoption overlay from PR #12; main implementation review unchanged.",
      "changes": [
        {
          "category": "decision",
          "text": "Seven decisions resolved under explicit user delegation; plant/hardware questions narrowed to identification and validation. Source was PR #12, pending merge at the recorded review time.",
          "evidence": [
            "decisions",
            "decision-handoff",
            "pr12"
          ],
          "tasks": [
            "C2",
            "SIM-BRIDGE",
            "PLANT",
            "VISION",
            "HW-TRANSPORT"
          ]
        },
        {
          "category": "documentation",
          "text": "Explorer propagates ICD 0.2, canonical S1 specification and adopted interface/test settings. Historical snapshots and human notes are preserved. TMTC-MIGRATION tracks outstanding consumer conformance; no engineering or validation upgrade is claimed.",
          "evidence": [
            "icd02",
            "contract-current",
            "pr12"
          ],
          "tasks": [
            "TMTC-MIGRATION"
          ]
        }
      ]
    },
    {
      "id": "level0-main-followup-2026-10-23",
      "date": "2026-10-23",
      "summary": "Scoped follow-up: integrated Level 0; separate three-wheel feature and successor contracts",
      "fromCommit": "e6cd7f72a46881dab8b4bdc2fdf1ee3a91f350a9",
      "toCommit": "da3c6662fbafa9e41bda4f4382ebe071a2a66f69",
      "changes": [
        {
          "category": "engineering",
          "text": "PR #14 integrated the host Level 0 endpoint/dashboard into main; other firmware validation remains historical.",
          "tasks": [
            "SIM-ENDPOINT"
          ],
          "evidence": [
            "level0-merged"
          ]
        },
        {
          "category": "decision",
          "text": "User confirmed three wheels. Baseline 1.1 and ICD 0.3 supersede the complete-system one-axis assumption. 3D code remains an unmerged feature.",
          "tasks": [
            "PLANT",
            "SIM-3D-DEMO"
          ],
          "evidence": [
            "decisions11",
            "icd03"
          ]
        }
      ]
    },
    {
      "id": "full-main-review-2026-10-23",
      "date": "2026-10-23",
      "fromCommit": "da3c6662fbafa9e41bda4f4382ebe071a2a66f69",
      "toCommit": "4db5432bc01f49c4f231ee62e638c5288c508519",
      "summary": "Full integrated review: ideal plant, host 3D demo/input and launchers delivered; firmware, GS and physical identification remain separate.",
      "changes": [
        {
          "category": "engineering",
          "text": "PR #13 integrated DYN1; PR #15 integrated coupled three-wheel mathematical dynamics, ideal-state host demo, webcam/replay/virtual-camera code and additive telemetry. PLANT-ID preserves outstanding physical identification; onboard vision/control remain pending.",
          "tasks": [
            "PLANT",
            "PLANT-ID",
            "SIM-3D-DEMO",
            "HOST-VISION"
          ],
          "evidence": [
            "pr13",
            "pr15",
            "plant-code",
            "demo-code"
          ]
        },
        {
          "category": "engineering",
          "text": "PR #16 integrated Windows launchers. Host endpoint and shared Python conformance are distinct from the absent GS application and pending ESP32/native consumers.",
          "tasks": [
            "APP-LAUNCHERS",
            "SIM-ENDPOINT",
            "TMTC-MIGRATION"
          ],
          "evidence": [
            "pr16",
            "launchers",
            "endpoint-code"
          ]
        },
        {
          "category": "decision",
          "text": "Confirmed PR #12/#15 merged. Imported the already adopted D-CONTRACT-3D record; no technical decision was changed. Plant/hardware evidence questions remain open.",
          "tasks": [
            "S1",
            "PLANT-ID"
          ],
          "evidence": [
            "pr12",
            "pr15",
            "decisions11",
            "contract3d"
          ]
        },
        {
          "category": "validation",
          "text": "This review reran 152 Python tests with network enabled, 12 DYN1 analytic trajectories, five synthetic detector and four mocked lifecycle checks; all passed. PR #13/#15 validate checks were successful; no workflow run was returned for main 4db5432/launcher PR #16. No real webcam, target build, S1/native parity or physical acceptance was executed.",
          "tasks": [
            "PLANT",
            "SIM-ENDPOINT",
            "SIM-3D-DEMO",
            "HOST-VISION"
          ],
          "evidence": [
            "review-record",
            "host-tests",
            "validation3d",
            "ci13",
            "ci15",
            "workflow"
          ]
        },
        {
          "category": "documentation",
          "text": "Refresh all Explorer views, scoped highlights, dependencies, source hashes and stable commit links. Retain prior history and human notes; no percentage of whole-project completion is inferred.",
          "tasks": [],
          "evidence": [
            "review-record",
            "main-tree",
            "plant3d",
            "webcam3d"
          ]
        }
      ]
    }
  ],
  "decisionReview": {
    "checkedAt": "2026-10-23T11:19:39Z",
    "publicationState": "integrated",
    "pullRequest": 12,
    "url": "https://github.com/Simons-3/cube-adcs-2026/pull/12",
    "sourceCommit": "780bcbf6dc59ea471a19b900523ef79693493670",
    "baseCommit": "7702c34069bdfefa4a9b0c974b6d14445e4804ec",
    "authority": "Adopted under explicit user delegation; individual teammate approval is not claimed.",
    "scope": "PR #12 adoption verified merged. Baseline 1.1, ICD 0.3 and prospective source contract 0.2 are also integrated through PR #15; delivery and physical evidence remain separate.",
    "publicationStateMeaning": "GitHub state verified at checkedAt; this offline edition does not poll for later changes.",
    "mergedCommit": "fc0e1467cb79322846f2e7b70928fcbce23482c8"
  },
  "featureReview": {
    "publicationState": "integrated",
    "pullRequest": 15,
    "sourceCommit": "be225ba30c22bcdd6bf1f75e784c9e1b3f776b86",
    "mergedCommit": "667fdb6742aae549b881d40fa3eaeec9baba91e7",
    "dependencyPullRequest": 13,
    "dependencyMergedCommit": "00e2f49d4b5dc9955d0b6c44754654eebdf6a33e",
    "reviewedMain": "4db5432bc01f49c4f231ee62e638c5288c508519",
    "checkedAt": "2026-10-23T11:19:39Z",
    "scope": "Integrated coupled three-wheel Python host demonstration, ideal physical-state feedback and hypothetical parameters. Canonical S1, native algorithm bridge, embedded control, GS application and hardware acceptance remain pending.",
    "sources": [
      "decisions11",
      "plant3d",
      "webcam3d",
      "icd03",
      "contract3d"
    ]
  },
  "reviewExecution": {
    "testedCommit": "4db5432bc01f49c4f231ee62e638c5288c508519",
    "checkedAt": "2026-10-23T11:11:11Z",
    "pythonTests": 152,
    "networkEnabled": true,
    "analyticTrajectories": 12,
    "syntheticDetectorChecks": 5,
    "mockLifecycleChecks": 4,
    "hardwareExecuted": false,
    "realWebcamExecuted": false,
    "targetBuildExecuted": false,
    "nativeAlgorithmParityExecuted": false
  },
  "teamNotes": {}
};
