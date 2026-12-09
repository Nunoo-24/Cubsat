# Ground Station

The Ground Station is the operator-facing Tk application. Start at the detailed
[Ground Station guide](ground_station/README.md) for installation, TCP/USB
connection modes, tabs, features, and troubleshooting.

From the repository root:

```bash
python -m pip install -r requirements.txt
python -m Ground_Station.ground_station --help
python -m Ground_Station.ground_station
```

For a local simulator demonstration, start `python -m Simulator` in another
terminal. On WSL, direct Cube USB requires usbipd attachment and permission to
open the serial port. Follow [`../Interfaces/README.md`](../Interfaces/README.md)
and the [USB session handoff](../Docs/integration/NEXT_SESSION_HANDOFF.md).

Feature status is listed in [`implemented_features.md`](implemented_features.md);
the full folder and source-file map is in
[`project_structure.md`](project_structure.md). The root project README covers
the whole repository.
