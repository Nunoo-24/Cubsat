"""Real Ground Station UI against the real C8 host TCP endpoint (no board)."""
import os
import subprocess
import sys
import time
from pathlib import Path
from unittest.mock import patch

if os.environ.get("ADCS_GS_TCP_TESTS") != "1":
    print("Set ADCS_GS_TCP_TESTS=1 and provide a Tk display for the C8 GS TCP test.")
    sys.exit(77)

sys.path.insert(0, str(Path(sys.argv[2])))
from Ground_Station.ground_station.ui.main_window import GroundStation
from Ground_Station.ground_station.protocol import capabilities as K


def wait_for(app, predicate, description, seconds=5):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        app.update()
        if predicate():
            return
        time.sleep(0.01)
    raise AssertionError(f"Timed out: {description}")


def connect(app):
    app.connect()
    wait_for(app, lambda: app.connected and not app.pending
             and app.control_supported is False, "C8 connection and negative discovery ACKs")
    assert app.caps is K.UNKNOWN
    assert app.availability(app.att1d_rx) == "NO DATA"
    assert app.availability(app.att3d_rx) == "NO DATA"
    assert app.control is None and app.camera is None


def query(app):
    seq = app.tx_seq
    old_status = app.status_rx
    app.get_status()
    wait_for(app, lambda: app.last_ack is not None
             and app.last_ack[:2] == (seq, True)
             and app.status_rx is not None and app.status_rx != old_status,
             "GET_STATUS ACK and status")
    assert app.status["mode"] == "STANDBY"
    return app.status["uptime_ms"]


process = subprocess.Popen([sys.argv[1]], stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                           text=True)
app = None
try:
    port = int(process.stdout.readline())
    app = GroundStation(port=port)
    app.withdraw()
    with patch("Ground_Station.ground_station.ui.main_window.messagebox") as dialogs, \
         patch("Ground_Station.ground_station.application.session_controller.messagebox", dialogs), \
         patch("Ground_Station.ground_station.features.pid.ground_station_controller.messagebox", dialogs):
        connect(app)
        first = query(app)
        assert app.att1d is None and app.att3d is None
        app.disconnect()
        assert app.availability(app.att3d_rx) == "DISCONNECTED"
        # The C8 poll loop closes the old connection on EOF.
        time.sleep(0.15)
        connect(app)
        assert query(app) >= first
        assert app.caps is K.UNKNOWN and app.control_supported is False
        assert app.att3d is None and app.att1d is None
        dialogs.showerror.assert_not_called()
    assert process.poll() is None
    print("C8 Ground Station: discovery, read-only status, missing data, manual reconnect passed")
finally:
    if app is not None:
        app.disconnect()
        for callback in app.tk.splitlist(app.tk.call("after", "info")):
            app.after_cancel(callback)
        app.destroy()
    process.terminate()
    try:
        process.wait(timeout=3)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=3)
