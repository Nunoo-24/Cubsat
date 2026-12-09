"""Regenerate the report's Annex A from the canonical shared TMTC ICD."""

from __future__ import annotations

import hashlib
from pathlib import Path


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
SOURCE = REPOSITORY_ROOT / "Shared/protocol/TMTC_ICD.md"
ANNEX = REPOSITORY_ROOT / "Docs/Design_Description_Report_Annex_Tmtc_ICD.md"


def build_annex(source_text: str) -> str:
    """Add a deterministic provenance header to an exact copy of the ICD."""
    digest = hashlib.sha256(source_text.encode("utf-8")).hexdigest()
    header = (
        "# Annex A — TMTC Interface Control Document\n\n"
        "Synchronized copy of [`Shared/protocol/TMTC_ICD.md`](../Shared/protocol/TMTC_ICD.md), "
        "the editable source of truth. Regenerate with "
        "`python3 tools/sync_report_icd_annex.py`; do not edit this copy by hand.\n\n"
        f"Source SHA-256: `{digest}`.\n\n---\n\n"
    )
    return header + source_text


def main() -> None:
    """Write the generated annex next to the design report."""
    source_text = SOURCE.read_text(encoding="utf-8")
    ANNEX.write_text(build_annex(source_text), encoding="utf-8")


if __name__ == "__main__":
    main()
