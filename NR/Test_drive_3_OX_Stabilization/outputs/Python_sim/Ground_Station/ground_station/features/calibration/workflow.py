"""Ground Station virtual-cube calibration workflow."""
from __future__ import annotations
import math
import time
from ...protocol import capabilities as K
from ...ui import theme as T
from ...visualization.attitude_math import euler_zyx
from .virtual_cube_calibration import (
    CALIBRATION_CAPTURE_WINDOW_S, AttitudeTracker, CalibrationError,
    average_stationary_window, cube_calibration_transfer_payload, estimate_attitude,
    load_face_calibration, magnetic_reference_from_initial_pose, rotate,
    save_face_calibration, solve_partial_sensor_to_body,
)

RAD2DEG = 180.0 / math.pi


class CalibrationWorkflowMixin:

    def _sync_calibration_ui(self):
        if not hasattr(self, "calibration_button"):
            return
        phase = self.face_calibration.phase
        if hasattr(self, "calibration_save_button"):
            self.calibration_save_button.configure(
                state="normal" if phase == "done" and not self._calibration_persisted else "disabled")
        if phase == "done":
            self.calibration_button.configure(text="RECALIBRATE", state="normal")
            if self._calibration_status_state != "DONE_UNSAVED":
                suffix = "saved" if self._calibration_persisted else "save status unknown"
                self._calibration_status_var.set(f"Calibration done · {suffix}")
                self._calibration_status_state = "DONE"
        elif phase == "capturing":
            self.calibration_button.configure(text="RESTART", state="normal")
        elif phase == "select" and self.face_calibration.captures:
            self.calibration_button.configure(text="RESTART", state="normal")
        else:
            self.calibration_button.configure(text="CALIBRATE", state="normal")
        if self._calibration_status_state == "DONE":
            self.calibration_status_label.configure(fg=T.GOOD)
        elif self._calibration_status_state in ("ERROR", "DONE_UNSAVED"):
            self.calibration_status_label.configure(fg=T.WARN)
        elif self.face_calibration.phase == "capturing":
            self.calibration_status_label.configure(fg="#f1c75b")
        else:
            self.calibration_status_label.configure(fg=T.MUTED)
        self.cube.set_calibration_faces(
            self.face_calibration.face_states,
            selection_enabled=(self.face_calibration.phase == "select" or
                               (self._stabilization_face_pick and self.face_calibration.phase == "done")))
        self._refresh_stabilization_controls()

    def _restore_saved_calibration(self):
        try:
            restored = load_face_calibration(self.calibration_path)
        except (CalibrationError, OSError, ValueError) as error:
            self._calibration_status_var.set(f"Saved calibration ignored: {error}")
            self._calibration_status_state = "ERROR"
            self._log("WARN", f"Saved virtual-cube calibration ignored: {error}")
            self._sync_calibration_ui()
            return
        if restored is None:
            return
        self.face_calibration = restored
        self._calibration_persisted = True
        self._calibration_status_state = "DONE"
        self._calibration_status_var.set("Calibration done · saved")
        self._report_gyro_calibration_bias()
        self._sync_calibration_ui()
        self._log("INFO", "Loaded and revalidated the saved three-face virtual-cube calibration")

    def _begin_face_calibration(self):
        self._stabilization_face_pick = False
        self._cube_calibration_transfer_sent = False
        self._cube_calibration_transfer_seq = None
        self._cube_calibration_status_var.set("New calibration not transferred to Cube")
        self._calibration_persisted = False
        if not self.connected:
            self._calibration_status_var.set("Connect the cube over USB or Wi-Fi first")
            self._calibration_status_state = "ERROR"
            self._sync_calibration_ui()
            return
        self.face_calibration.start()
        self.usb_attitude_tracker = None
        self.usb_attitude_q = None
        self.usb_attitude_rx = None
        for label in (*self.q_vals, *self.e_vals):
            label.configure(text="-")
        self.norm_val.configure(text="-")
        self._calibration_status_var.set("Select a face; use one each from X, Y and Z")
        self._calibration_status_state = "SELECT"
        self._sync_calibration_ui()

    def _select_calibration_face(self, face):
        if self._stabilization_face_pick:
            self.stabilization_face_var.set(face)
            self._stabilization_face_pick = False
            self.stabilization_preview_var.set(f"Target face {face} selected; choose an origin axis")
            self._sync_calibration_ui()
            self._refresh_stabilization_preview()
            return
        try:
            self.face_calibration.select_face(face, time.monotonic())
        except CalibrationError as exc:
            self._calibration_status_var.set(str(exc))
            self._calibration_status_state = "ERROR"
            self._sync_calibration_ui()
            return
        self._calibration_status_var.set(
            f"Place face {face} upward — 5.0 s; hold still for the final 2 s")
        self._calibration_status_state = "CAPTURING"
        self._sync_calibration_ui()

    def _advance_face_calibration(self, now):
        if self.face_calibration.phase != "capturing":
            return
        remaining = self.face_calibration.remaining(now)
        if remaining is None:
            return
        if remaining > 0.0:
            face = self.face_calibration.selected_face
            if remaining > CALIBRATION_CAPTURE_WINDOW_S:
                text = f"Place face {face} upward — {remaining:0.1f} s; hold still near the end"
            else:
                text = f"Hold face {face} still — capture in {remaining:0.1f} s"
            self._calibration_status_var.set(text)
            self._sync_calibration_ui()
            return
        self._finish_face_calibration_capture(now)

    def _finish_face_calibration_capture(self, now):
        face = self.face_calibration.selected_face
        deadline = self.face_calibration.deadline
        start = deadline - CALIBRATION_CAPTURE_WINDOW_S
        imu_window = [(accel, gyro) for received, gyro, accel, _timestamp in self.cubo_imu_samples
                      if start <= received <= now]
        mag_window = [field for received, field, _timestamp in self.cubo_mag_samples
                      if start <= received <= now]
        latest = self.cubo_imu_latest
        try:
            result = self.face_calibration.capture(
                imu_window, mag_window, now,
                timestamp_us=None if latest is None else latest["timestamp_us"])
        except CalibrationError as exc:
            self._calibration_status_var.set(f"Capture failed: {exc}; click this face to retry")
            self._calibration_status_state = "ERROR"
            self._sync_calibration_ui()
            return

        if result is None:
            count = len(self.face_calibration.captures)
            captures = self.face_calibration.captures
            preview_error = None
            try:
                mount = solve_partial_sensor_to_body(
                    {key: value["accel"] for key, value in captures.items()})
                first = next(iter(captures.values()))
                latest = next(reversed(captures.values()))
                mag_ref = magnetic_reference_from_initial_pose(
                    rotate(mount, first["accel"]), rotate(mount, first["mag"]))
                gyro_bias = tuple(sum(value["gyro_bias"][i] for value in captures.values()) / count
                                  for i in range(3))
                initial_q = estimate_attitude(latest["accel"], latest["mag"], mount, mag_ref)
                self.usb_attitude_tracker = AttitudeTracker(
                    mount, gyro_bias, mag_ref, initial_q, latest["timestamp_us"])
                self.usb_attitude_q = initial_q
                self.usb_attitude_rx = now
                self._update_usb_attitude_panels(initial_q)
            except CalibrationError as exc:
                # Keep accepted face marks; the next face can make the
                # provisional sensor mounting and magnetic heading observable.
                preview_error = str(exc)
            if preview_error:
                self._calibration_status_var.set(f"Face saved; preview unavailable: {preview_error}")
                self._calibration_status_state = "ERROR"
            else:
                self._calibration_status_var.set(f"{count}/3 axes aligned — choose an unused X/Y/Z axis")
                self._calibration_status_state = "SELECT"
        else:
            mount = result["sensor_to_body"]
            mag_ref = result["magnetic_reference_world"]
            initial_q = estimate_attitude(result["initial_accel_sensor"], result["initial_mag_sensor"],
                                          mount, mag_ref)
            timestamp_us = result["timestamp_us"]
            if timestamp_us is None:
                timestamp_us = 0
            self.usb_attitude_tracker = AttitudeTracker(
                mount, result["gyro_bias_sensor"], mag_ref, initial_q, timestamp_us)
            self.usb_attitude_q = initial_q
            self.usb_attitude_rx = now
            self._update_usb_attitude_panels(initial_q)
            self._save_face_calibration()
        self._sync_calibration_ui()
        if result is not None:
            self._report_gyro_calibration_bias()
        self._maybe_upload_cube_calibration()

    def _save_face_calibration(self):
        """Persist an accepted calibration, with a retry path that needs no recapture."""
        if self.face_calibration.phase != "done":
            return False
        try:
            save_face_calibration(self.calibration_path, self.face_calibration.captures)
        except (OSError, CalibrationError, ValueError) as error:
            self._calibration_persisted = False
            self._calibration_status_var.set("Calibration done · NOT saved (retry SAVE)")
            self._calibration_status_state = "DONE_UNSAVED"
            self._log("WARN", f"Calibration is active but could not be saved to {self.calibration_path}: {error}")
            self._sync_calibration_ui()
            return False
        self._calibration_persisted = True
        self._calibration_status_var.set("Calibration done · saved")
        self._calibration_status_state = "DONE"
        self._log("INFO", f"Saved the validated three-face virtual-cube calibration to {self.calibration_path}")
        self._sync_calibration_ui()
        self._report_gyro_calibration_bias()
        return True

    def _report_gyro_calibration_bias(self):
        result = self.face_calibration.result
        if result is None:
            return
        bias = result["gyro_bias_sensor"]
        self._apply_cubo_diagnostics({
            "IMU gyro calibration bias (sensor frame, rad/s)":
                ", ".join(f"{value:+.7f}" for value in bias),
        }, "INFO")

    def _maybe_upload_cube_calibration(self):
        result = self.face_calibration.result
        if result is None or self._cube_calibration_transfer_sent or not self.connected:
            return
        if not K.supports(self.caps, "APPLY_SENSOR_CALIBRATION"):
            return
        try:
            payload = cube_calibration_transfer_payload(result)
        except CalibrationError as error:
            self._cube_calibration_status_var.set(f"Cube transfer unavailable: {error}")
            self._log("WARN", f"Cube calibration transfer could not be built: {error}")
            return
        seq = self.command("APPLY_SENSOR_CALIBRATION", payload, quiet=True)
        if seq is not None:
            self._cube_calibration_transfer_sent = True
            self._cube_calibration_transfer_seq = seq
            self._cube_calibration_status_var.set("Transfer sent; waiting for Cube queue status")
            self._log("INFO", "Sent sensor calibration to Cube; this does not authorize control")

    def _update_usb_attitude_panels(self, quaternion):
        for label, value in zip(self.q_vals, quaternion):
            label.configure(text=f"{value:+.5f}")
        self.norm_val.configure(text=f"{math.sqrt(sum(value * value for value in quaternion)):.6f}")
        euler = euler_zyx(quaternion)
        if euler is None:
            for label in self.e_vals:
                label.configure(text="n/a")
        else:
            for label, value in zip(self.e_vals, euler):
                label.configure(text=f"{value * RAD2DEG:+8.2f}°")
