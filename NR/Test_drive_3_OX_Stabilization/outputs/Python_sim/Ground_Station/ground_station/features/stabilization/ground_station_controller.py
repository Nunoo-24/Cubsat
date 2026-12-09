"""Ground Station stabilization selection and command workflow."""
from __future__ import annotations
from ...protocol import capabilities as K


class StabilizationControllerMixin:

    def _refresh_stabilization_controls(self):
        if not hasattr(self, "stabilize_button"):
            return
        supported = (self.connected and K.supports(self.caps, "STABILIZATION_COMMAND") and
                     K.supports(self.caps, "GET_STABILIZATION_STATUS"))
        sources_ready = self._estimator_sources_error() is None
        active = (self.stabilization_device_status is not None and
                  self.stabilization_device_status["state"] in ("QUEUED", "RUNNING", "STABILIZED"))
        self.stabilize_button.configure(
            text="STOP" if active else "STABILIZE",
            state="normal" if supported and (active or (not self.battery_motion_locked and
                (self.face_calibration.phase == "done" and self.stabilization_face_var.get() and
                 sources_ready))) else "disabled")

    def _begin_stabilization_face_pick(self):
        if self.face_calibration.phase != "done":
            self.stabilization_preview_var.set("Calibration required before stabilization")
            return
        self._stabilization_face_pick = True
        self.stabilization_preview_var.set("Click the visible cube face to select the target face")
        self._sync_calibration_ui()

    def _start_stabilization_target(self):
        if not self.connected or not K.supports(self.caps, "STABILIZATION_COMMAND"):
            self.stabilization_preview_var.set(
                "Cube-local stabilization is unavailable until firmware advertises the command")
            return
        active = (self.stabilization_device_status is not None and
                  self.stabilization_device_status["state"] in ("QUEUED", "RUNNING", "STABILIZED"))
        if active:
            self.command("STABILIZATION_COMMAND", {"intent": "STOP"})
            return
        if self.face_calibration.phase != "done":
            self.stabilization_preview_var.set("Calibrate the virtual cube before starting stabilization")
            return
        source_error = self._estimator_sources_error()
        if source_error:
            self.stabilization_preview_var.set(f"Stabilization inhibited: {source_error}")
            self._refresh_stabilization_controls()
            return
        face = self.stabilization_face_var.get()
        preset = self.device_pid_active or self.device_pid_selection.get()
        if not face or not preset or preset not in {item["name"] for item in self.device_pid_presets}:
            self.stabilization_preview_var.set(
                "Select a calibrated cube face and a Cube-stored PID preset first")
            return
        payload = {"intent": "START", "face": face,
                   "origin_axis": self.stabilization_axis_var.get(), "pid_preset": preset}
        if self.command("STABILIZATION_COMMAND", payload) is not None:
            self.stabilization_preview_var.set("Stabilization command queued; waiting for Cube status")
        self._refresh_stabilization_controls()

    def _refresh_stabilization_preview(self):
        if self.face_calibration.phase != "done":
            self.stabilization_preview_var.set("Calibration required before stabilization")
            return
        face = self.stabilization_face_var.get()
        if not face:
            self.stabilization_preview_var.set("Pick a cube face and choose its origin direction")
            return
        if self.stabilization_device_status is not None and self.stabilization_device_status["state"] != "IDLE":
            state = self.stabilization_device_status
            state_text = f"Cube {state['state'].lower()}: {state['detail']}"
        elif K.supports(self.caps, "STABILIZATION_COMMAND"):
            state_text = "Cube idle"
        else:
            state_text = "Cube-local stabilization unavailable"
        self.stabilization_preview_var.set(
            f"Selected target {face} to {self.stabilization_axis_var.get()} | "
            f"Cube calculates target from its first fresh calibrated attitude on START | {state_text}")
