# Ground Station

This package contains the Cube ADCS desktop Ground Station. Its architecture,
cross-platform installation, simulator launch, physical Cube Wi-Fi/TCP
connection, USB probe role, manual control operation, and troubleshooting are
documented in the repository's [root README](../../README.md),
[`HANDOFF.md`](../../HANDOFF.md), and
[`Docs/SETUP_ALL_PLATFORMS.md`](../../Docs/SETUP_ALL_PLATFORMS.md).

From the repository root, activate the project's Python environment and run:

```bash
python -m Ground_Station.ground_station --transport tcp --host 127.0.0.1 --port 5002
```

That example is for the local simulator. For a Cube, use its current network
endpoint from the hardware profile and follow the connection procedure in the
setup guide. The currently observed project endpoint is `192.168.4.1:5000`.
Runtime wheel control is through Wi-Fi/TCP TMTC; USB is reserved for flashing
and read-only probes. The historical colleague demo uses a different firmware
and protocol and must not be confused with this Ground Station.

Command-line options:

```text
--transport tcp|serial|console|cubo-http
--host HOST                 TCP host (default 127.0.0.1)
--port PORT                 TCP port (default 5000)
--serial-port PORT          COM port or /dev device
--baudrate BAUD             Serial baud (default 115200)
--auto-connect              Connect to selected endpoint at startup
--read-only                 Block all state-changing TMTC commands
```

Do not open two instances against the same physical Cube. A serial port also
has a single-owner rule. See `python -m Ground_Station.ground_station --help`
for the options in this checkout.
