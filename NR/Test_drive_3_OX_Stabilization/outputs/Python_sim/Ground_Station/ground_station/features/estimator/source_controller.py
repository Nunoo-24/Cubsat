"""Estimator-source selection requests and confirmed-state controls."""
from __future__ import annotations
import time
from ...protocol import capabilities as K
from .source_selection import (
    SOURCE_CONFIGURABLE_KEYS, build_source_selection, source_control_editable,
    stabilization_source_error,
)


class EstimatorSourceControllerMixin:

    def _estimator_sources_error(self):
        return stabilization_source_error(self.estimator_sources_status, self.estimator_sources_pending)

    def _request_estimator_sources_readback(self):
        if not (self.connected and K.supports(self.caps, "GET_ESTIMATOR_SOURCES")):
            self.estimator_sources_readback.requested(time.monotonic())
            return
        if any(kind == "GET_ESTIMATOR_SOURCES" for kind in self.pending_kind.values()):
            return
        now = time.monotonic()
        self.command("GET_ESTIMATOR_SOURCES", {}, quiet=True)
        # Count attempted polls too, including a local send failure, so an
        # absent peer cannot leave the UI pending indefinitely.
        self.estimator_sources_readback.requested(now)

    def _poll_estimator_sources_readback(self, now):
        if not self.estimator_sources_pending:
            return
        in_flight = any(kind == "GET_ESTIMATOR_SOURCES" for kind in self.pending_kind.values())
        decision = self.estimator_sources_readback.decision(now, in_flight=in_flight)
        if decision == "poll":
            self._request_estimator_sources_readback()
        elif decision == "timeout":
            self.estimator_sources_pending = False
            self.estimator_sources_readback.reset()
            self._refresh_estimator_sources_controls()
            self.estimator_sources_status_var.set(
                "Cube did not confirm the estimator source change before timeout")

    def _refresh_estimator_sources_controls(self):
        if not hasattr(self, "estimator_source_controls"):
            return
        supported = (self.connected and K.supports(self.caps, "SET_ESTIMATOR_SOURCES") and
                     K.supports(self.caps, "GET_ESTIMATOR_SOURCES"))
        active = (self.stabilization_device_status is not None and
                  self.stabilization_device_status["state"] in ("QUEUED", "RUNNING", "STABILIZED"))
        status = self.estimator_sources_status
        applied = isinstance(status, dict) and status.get("applied") is True
        for key, control in self.estimator_source_controls.items():
            # Gyro propagation is mandatory for the current attitude estimator.
            # Show the reported applied state, but never let this UI disable it.
            editable = source_control_editable(
                status, key, supported=supported and applied, active=active,
                pending=self.estimator_sources_pending)
            control.configure(state="normal" if editable else "disabled")
        if not supported:
            self.estimator_sources_status_var.set(
                "Estimator ablations disabled: Cube does not advertise source read/write support")
        elif active:
            self.estimator_sources_status_var.set("Estimator sources locked while stabilization is active")
        elif self.estimator_sources_pending:
            self.estimator_sources_status_var.set("Estimator ablation request pending; stabilization is inhibited")
        elif self.estimator_sources_status is None:
            self.estimator_sources_status_var.set("Waiting for Cube-reported applied estimator sources")
        else:
            s = self.estimator_sources_status
            state_text = "applied" if s["applied"] else "NOT applied"
            def source_text(key, name):
                value = "ON" if s[key] else "OFF"
                if key == "gyro_enabled":
                    return f"{name} {value} (required)"
                capability = SOURCE_CONFIGURABLE_KEYS[key]
                return f"{name} {value} ({'adjustable' if s[capability] else 'locked'})"
            self.estimator_sources_status_var.set(
                f"Cube estimator {state_text}: {source_text('gyro_enabled', 'gyro')} | "
                f"{source_text('magnetometer_enabled', 'mag')} | "
                f"{source_text('camera_enabled', 'camera')}"
                + (f" ({s['detail']})" if s["detail"] else ""))
        self._refresh_stabilization_controls()

    def _estimator_sources_changed(self):
        """Apply the whole estimator source selection as one disarmed-only command."""
        active = (self.stabilization_device_status is not None and
                  self.stabilization_device_status["state"] in ("QUEUED", "RUNNING", "STABILIZED"))
        if active:
            self._refresh_estimator_sources_controls()
            return
        if not (self.connected and K.supports(self.caps, "SET_ESTIMATOR_SOURCES") and
                K.supports(self.caps, "GET_ESTIMATOR_SOURCES")):
            self._refresh_estimator_sources_controls()
            return
        status = self.estimator_sources_status
        if not isinstance(status, dict) or status.get("applied") is not True or not status.get("gyro_enabled"):
            self._refresh_estimator_sources_controls()
            return
        requested = {key: bool(variable.get()) for key, variable in self.estimator_source_vars.items()}
        payload = build_source_selection(status, requested)
        for key, variable in self.estimator_source_vars.items():
            if key == "gyro_enabled" or payload is None or not status[SOURCE_CONFIGURABLE_KEYS[key]]:
                # Ignore programmatic/stale changes to required or fixed sources
                # and restore the Cube's authoritative value.
                variable.set(status[key])
        if payload is None:
            self._refresh_estimator_sources_controls()
            return
        self.estimator_sources_pending = True
        self._refresh_estimator_sources_controls()
        if self.command("SET_ESTIMATOR_SOURCES", payload, quiet=True) is None:
            self.estimator_sources_pending = False
            self.estimator_sources_readback.reset()
            self._refresh_estimator_sources_controls()
