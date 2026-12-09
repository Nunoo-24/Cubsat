"""Direct launcher for the Cube ADCS Ground Station."""
from __future__ import annotations

import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
GROUND_STATION_ROOT = PROJECT_ROOT / "Ground_Station"
for path in (str(PROJECT_ROOT), str(GROUND_STATION_ROOT)):
    if path not in sys.path:
        sys.path.insert(0, path)

from ground_station.app import main


if __name__ == "__main__":
    main()
