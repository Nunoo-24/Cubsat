"""Own connection establishment outside the Tk window.

The controller reports results through the application's thread-safe event
queue. Tk widgets remain owned by the UI thread, while potentially blocking
serial/TCP opens run in a daemon worker.
"""
from __future__ import annotations

import socket
import threading
import time
import tkinter as tk
from tkinter import messagebox

from Shared.python.tmtc_protocol import NDJSONStreamDecoder
from ..protocol import capabilities as K
from ..transports.legacy_usb_console import CuboLogDecoder, MixedUsbStreamDecoder
from ..transports.legacy_wifi_http import CuboHttpDiagnosticsLink
from ..transports.usb_serial_tmtc import open_serial
from ..transports.wifi_tcp_tmtc import open_tcp, tcp_reconnect_delay

TCP_IDLE_TIMEOUT_S = 30.0
USB_CAPABILITY_RETRY_MS = 5000


class SessionController:
    """Start transport connections and publish success or failure events."""

    def __init__(self, event_queue):
        self._events = event_queue

    def start_connect(self, mode, endpoint, option, detail):
        """Open a transport on a daemon thread; return its Thread handle."""
        worker = threading.Thread(
            target=self._connect_worker,
            args=(mode, endpoint, option, detail),
            name="ground-station-connect",
            daemon=True,
        )
        worker.start()
        return worker

    def _connect_worker(self, mode, endpoint, option, detail):
        try:
            if mode == "Wi-Fi / TCP":
                link = open_tcp(endpoint, option)
            elif mode == "Wi-Fi / cubo HTTP diagnostics":
                link = CuboHttpDiagnosticsLink(endpoint)
            else:
                link = open_serial(endpoint, baudrate=option, timeout=0.25)
            self._events.put(("connected", link, detail, mode))
        except Exception as exc:
            self._events.put(("error", f"Connection failed: {exc}"))


class ConnectionManagerMixin:

    def _transport_changed(self, _event=None):
        if self.connected or self.connecting:
            return
        self._cancel_tcp_reconnect(disable=True)
        self._cancel_usb_reconnect(disable=True)
        self._apply_transport_widgets()
        mode = self.transport_var.get()
        if mode in ("USB Cable / Serial TMTC", "USB Cable / cubo diagnostics"):
            self.refresh_serial_ports(log_result=True)
            if mode == "USB Cable / cubo diagnostics":
                self.footer.set("Read-only console: displays diagnostic lines emitted by the installed cubo firmware.")
            else:
                self.footer.set("USB TMTC serial requires firmware that sends the Ground Station's NDJSON protocol.")
        elif mode == "Wi-Fi / cubo HTTP diagnostics":
            self.tcp_port_label.configure(text="PORT (80)")
            self.footer.set("Read-only legacy cubo diagnostics: GET /info and /log; no commands are sent.")
        else:
            self.tcp_port_label.configure(text="PORT")
            self.footer.set(f"Ready  -  Wi-Fi/TCP endpoint {self.host_var.get()}:{self.port_var.get()}")

    def _apply_transport_widgets(self):
        mode = self.transport_var.get()
        tcp = mode == "Wi-Fi / TCP"
        http = mode == "Wi-Fi / cubo HTTP diagnostics"
        self.tcp_port_label.configure(text="PORT (80)" if http else "PORT")
        read_only = mode in ("USB Cable / cubo diagnostics", "Wi-Fi / cubo HTTP diagnostics")
        mutable = not (self.connected or self.connecting)
        for widget in (self.host_label, self.host_entry, self.tcp_port_label, self.port_entry):
            widget.configure(state="normal" if (tcp or (http and widget in (self.host_label, self.host_entry)))
                             and mutable else "disabled")
        for widget in (self.serial_port_label, self.serial_port_combo, self.refresh_serial_btn,
                       self.baud_label, self.baud_entry):
            widget.configure(state="normal" if not tcp and mutable else "disabled")
        self.transport_combo.configure(state="readonly" if mutable else "disabled")
        self.stop_btn.configure(state="disabled" if read_only else "normal")

    def _is_usb_cable(self):
        return self.transport_var.get() in (
            "USB Cable / Serial TMTC", "USB Cable / cubo diagnostics")

    def _is_legacy_diagnostics(self):
        return self.transport_var.get() in (
            "USB Cable / cubo diagnostics", "Wi-Fi / cubo HTTP diagnostics")

    def _bootstrap_tmtc(self, link):
        """Discover the device after USB Serial/JTAG finishes its startup reset."""
        if self.sock is not link or not self.connected or self._is_legacy_diagnostics():
            return
        self.get_capabilities(quiet=True)
        self.get_status()
        if self._active_link_mode == "USB Cable / Serial TMTC":
            # The Cube can finish CAN/output initialization after the first
            # USB handshake. If that early capabilities snapshot omitted the
            # motor interface, refresh once after the runtime has settled.
            self._log("INFO", f"Scheduled USB Cube capability recheck in {USB_CAPABILITY_RETRY_MS} ms.")
            self.after(USB_CAPABILITY_RETRY_MS,
                       self._retry_usb_motor_capabilities, link)

    def _retry_usb_motor_capabilities(self, link):
        """Refresh an early USB capability snapshot; this never actuates."""
        if (self.sock is not link or not self.connected or
                self._active_link_mode != "USB Cable / Serial TMTC" or
                self._is_legacy_diagnostics()):
            return
        caps = self.caps
        wheel_range = caps.limits.get("wheel_rpm") if caps is not K.UNKNOWN else None
        self._log("INFO", f"USB capability recheck: device={caps.device}, "
                           f"SET_WHEEL_RPM={caps is not K.UNKNOWN and 'SET_WHEEL_RPM' in caps.commands}, "
                           f"wheel_rpm={wheel_range!r}.")
        if (caps is K.UNKNOWN or
                (caps.device == "CUBE" and "SET_WHEEL_RPM" not in caps.commands)):
            self._log("INFO", "Refreshing USB Cube capabilities after startup; motor commands remain disabled until advertised.")
            self.get_capabilities(quiet=True)

    def connect(self):
        if self.connected or self.connecting:
            return
        mode = self.transport_var.get()
        self._cancel_tcp_reconnect(disable=True)
        self._cancel_usb_reconnect(disable=True)
        if mode in ("Wi-Fi / TCP", "Wi-Fi / cubo HTTP diagnostics"):
            endpoint = self.host_var.get().strip()
            if mode == "Wi-Fi / TCP":
                try:
                    option = int(self.port_var.get())
                    if not 1 <= option <= 65535:
                        raise ValueError
                except ValueError:
                    messagebox.showerror("Invalid port", "TCP port must be an integer from 1 to 65535.")
                    return
                detail = f"{endpoint}:{option} (TCP)"
                self._tcp_endpoint = (endpoint, option, detail)
                self._tcp_reconnect_enabled = True
                self._tcp_reconnect_attempt = 0
                self._tcp_connected_once = False
            else:
                option = 80
                detail = f"{endpoint}:80 (read-only cubo HTTP diagnostics)"
        else:
            selected = self.serial_port_var.get().strip()
            endpoint = self._serial_devices.get(selected, selected).strip()
            if not endpoint:
                messagebox.showerror("Serial port required", "Select or enter a COM port or /dev/tty* path.")
                return
            try:
                option = int(self.baud_var.get())
                if not 300 <= option <= 4000000:
                    raise ValueError
            except ValueError:
                messagebox.showerror("Invalid baud rate", "Baud rate must be between 300 and 4000000.")
                return
            suffix = "cubo diagnostic console" if mode == "USB Cable / cubo diagnostics" else "TMTC serial"
            detail = f"{endpoint} @ {option} baud ({suffix})"
            self._usb_endpoint = (mode, endpoint, option, detail)
            self._usb_reconnect_enabled = True
            self._usb_reconnect_attempt = 0
            self._usb_connected_once = False
        self.connecting = True
        self.connect_btn.configure(state="disabled")
        self._apply_transport_widgets()
        self.conn_badge.set("\u25CF CONNECTING", "CONNECTING")
        self.footer.set(f"Connecting to {detail} ...")
        self.session_controller.start_connect(mode, endpoint, option, detail)

    def _teardown(self):
        s, self.sock = self.sock, None
        if s:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                s.close()
            except OSError:
                pass
        self.caps = K.UNKNOWN
        self._active_link_mode = None
        self._set_connection(False)

    def _cancel_tcp_reconnect(self, *, disable=False):
        job, self._tcp_reconnect_after = self._tcp_reconnect_after, None
        if job is not None:
            try:
                self.after_cancel(job)
            except (tk.TclError, ValueError):
                pass
        if disable:
            self._tcp_reconnect_enabled = False
            self._tcp_connected_once = False
            self._tcp_reconnect_attempt = 0

    def _schedule_tcp_reconnect(self):
        if (not self._tcp_reconnect_enabled or self._tcp_endpoint is None or
                self.transport_var.get() != "Wi-Fi / TCP" or
                self.connected or self.connecting or self._tcp_reconnect_after is not None):
            return
        delay = tcp_reconnect_delay(self._tcp_reconnect_attempt)
        self._tcp_reconnect_attempt += 1
        self.conn_badge.set("\u25CF RECONNECTING", "CONNECTING")
        host, port, _detail = self._tcp_endpoint
        self.footer.set(f"Wi-Fi link lost; retrying {host}:{port} in {delay} s")
        self._tcp_reconnect_after = self.after(delay * 1000, self._retry_tcp_connection)

    def _retry_tcp_connection(self):
        self._tcp_reconnect_after = None
        if (not self._tcp_reconnect_enabled or self._tcp_endpoint is None or
                self.transport_var.get() != "Wi-Fi / TCP" or
                self.connected or self.connecting):
            return
        host, port, detail = self._tcp_endpoint
        self.connecting = True
        self.connect_btn.configure(state="disabled")
        self._apply_transport_widgets()
        self.conn_badge.set("\u25CF RECONNECTING", "CONNECTING")
        self.footer.set(f"Reconnecting to {detail} ...")
        self.session_controller.start_connect("Wi-Fi / TCP", host, port, detail)

    def _cancel_usb_reconnect(self, *, disable=False):
        job, self._usb_reconnect_after = self._usb_reconnect_after, None
        if job is not None:
            try:
                self.after_cancel(job)
            except (tk.TclError, ValueError):
                pass
        if disable:
            self._usb_reconnect_enabled = False
            self._usb_reconnect_attempt = 0
            self._usb_connected_once = False

    def _schedule_usb_reconnect(self):
        if (not self._usb_reconnect_enabled or self._usb_endpoint is None or
                self.transport_var.get() not in (
                    "USB Cable / Serial TMTC", "USB Cable / cubo diagnostics") or
                self.connected or self.connecting or self._usb_reconnect_after is not None):
            return
        delay = tcp_reconnect_delay(self._usb_reconnect_attempt)
        self._usb_reconnect_attempt += 1
        self.conn_badge.set("\u25CF RECONNECTING", "CONNECTING")
        _mode, endpoint, _baudrate, _detail = self._usb_endpoint
        self.footer.set(f"USB link lost; retrying {endpoint} in {delay} s")
        self._usb_reconnect_after = self.after(delay * 1000, self._retry_usb_connection)

    def _retry_usb_connection(self):
        self._usb_reconnect_after = None
        if (not self._usb_reconnect_enabled or self._usb_endpoint is None or
                self.transport_var.get() not in (
                    "USB Cable / Serial TMTC", "USB Cable / cubo diagnostics") or
                self.connected or self.connecting):
            return
        mode, endpoint, baudrate, detail = self._usb_endpoint
        self.connecting = True
        self.connect_btn.configure(state="disabled")
        self._apply_transport_widgets()
        self.conn_badge.set("\u25CF RECONNECTING", "CONNECTING")
        self.footer.set(f"Reconnecting to {detail} ...")
        self.session_controller.start_connect(mode, endpoint, baudrate, detail)

    def disconnect(self):
        self._cancel_tcp_reconnect(disable=True)
        self._cancel_usb_reconnect(disable=True)
        self._teardown()
        self._log("INFO", "Disconnected by operator.")

    def _set_connection(self, value):
        if hasattr(self, "motor_telemetry"):
            if value and not self.connected:
                self.motor_session_id += 1
            self.motor_telemetry.set_connection(value, self.motor_session_id)
        if hasattr(self, "motor_test_panel"):
            if not value or not self.connected:
                self.motor_test_panel.set_connection(value)
        self.connected = value
        self.connecting = False
        self.connect_btn.configure(state="disabled" if value else "normal")
        self.disconnect_btn.configure(state="normal" if value else "disabled")
        self._apply_transport_widgets()
        if value:
            self.conn_badge.set("\u25CF CONNECTED", "LIVE")
            self.footer.set(f"Connected: {self.connection_description}")
        else:
            self.stabilization_device_status = None
            self.estimator_sources_pending = False
            self.estimator_sources_readback.reset()
            self.conn_badge.set("\u25CF DISCONNECTED", "DISCONNECTED")
            self.footer.set(f"Disconnected from {self.connection_description} - values are retained as history")
        self._refresh_stabilization_controls()

    def _reader_loop(self, s, mode):
        console_mode = mode in ("USB Cable / cubo diagnostics", "Wi-Fi / cubo HTTP diagnostics")
        hybrid_usb = mode == "USB Cable / Serial TMTC"
        decoder = (CuboLogDecoder() if console_mode else
                   MixedUsbStreamDecoder() if hybrid_usb else NDJSONStreamDecoder())
        reason = f"{self.connection_description} closed or the link failed."
        last_rx = time.monotonic()
        while self.sock is s and self.connected:
            try:
                chunk = s.recv(4096)
            except socket.timeout:
                if mode == "Wi-Fi / TCP" and time.monotonic() - last_rx >= TCP_IDLE_TIMEOUT_S:
                    reason = f"{self.connection_description} timed out without TCP telemetry."
                    break
                continue
            except OSError:
                break
            if not chunk:
                break
            rx_s = time.monotonic()
            last_rx = rx_s
            if console_mode:
                for line in decoder.feed(chunk):
                    self.events.put(("cubo_line", s, line, rx_s))
                continue
            if hybrid_usb:
                messages, lines, error = decoder.feed(chunk)
                for line in lines:
                    self.events.put(("cubo_line", s, line, rx_s))
                for msg in messages:
                    self.events.put(("rx", s, msg, rx_s))
                if error:
                    self.events.put(("transport_warning", s,
                        f"Discarded malformed USB TMTC record; continuing at next line: {error}"))
                continue
            result = decoder.feed_result(chunk)
            for msg in result.messages:
                self.events.put(("rx", s, msg, rx_s))
            if result.error:
                reason = f"Invalid incoming frame: {result.error}"
                break
        self.events.put(("lost", s, reason))
