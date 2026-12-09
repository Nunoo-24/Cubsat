"""USB CDC serial TMTC transport. Opening the port never toggles reset lines."""
from __future__ import annotations
import socket

def serial_ports():
    """Return (device, description) pairs, or an empty list if pyserial is absent."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    return [(port.device, port.description or port.device) for port in list_ports.comports()]

def open_serial(port, baudrate=115200, timeout=0.25):
    """Open a serial TMTC stream without asking the adapter to reset the target."""
    try:
        import serial
    except ImportError as exc:
        raise RuntimeError("USB serial support requires pyserial. Install project requirements first.") from exc

    link = serial.Serial(
        port=None,
        baudrate=baudrate,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=timeout,
        write_timeout=2.0,
        xonxoff=False,
        rtscts=False,
        dsrdtr=False,
    )
    # Set modem-control states before opening. USB Serial/JTAG devices should
    # not be put into a reset/bootloader sequence when the GS connects.
    link.dtr = False
    link.rts = False
    link.port = port
    try:
        link.open()
    except Exception:
        link.close()
        raise
    return SerialLink(link)

class SerialLink:
    """Socket-shaped wrapper so the existing NDJSON reader can share serial I/O."""

    def __init__(self, serial_port):
        self._serial = serial_port

    def settimeout(self, seconds):
        self._serial.timeout = seconds

    def recv(self, size):
        try:
            data = self._serial.read(size)
        except Exception as exc:
            raise OSError(str(exc)) from exc
        if not data:
            raise socket.timeout("serial read timed out")
        return data

    def sendall(self, data):
        view = memoryview(data)
        sent = 0
        try:
            while sent < len(view):
                count = self._serial.write(view[sent:])
                if not count:
                    raise OSError("serial write returned no data")
                sent += count
        except Exception as exc:
            raise OSError(str(exc)) from exc

    def shutdown(self, _how):
        # A serial port has no half-close operation.
        return None

    def close(self):
        self._serial.close()
