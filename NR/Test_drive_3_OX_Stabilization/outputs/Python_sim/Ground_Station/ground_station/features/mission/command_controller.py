"""Ground Station mission command actions and form bindings."""
from __future__ import annotations
class MissionCommandControllerMixin:

    def point_at(self, azimuth_deg, elevation_deg):
        """Command the cube to point body +X at a world direction (oracle, no camera)."""
        return self.command("POINT_AT", {"azimuth_deg": azimuth_deg, "elevation_deg": elevation_deg})

    def stop(self):
        """Emergency stop: zero wheel torque, latched. Never opens a dialog, so it is safe on a hot key."""
        if self._is_legacy_diagnostics():
            self._log("WARN", "STOP not sent: legacy cubo diagnostics are read-only.")
            return None
        seq = self.command("STOP", {}, quiet=True)
        if seq is None:                      # never fail silently on the emergency button
            message = "STOP NOT SENT - no connection, or the send failed"
            self._log("ERROR", message)
            self.footer.set(message)
        return seq

    def turn_by(self, axis, delta_deg, rate_deg_s=20.0):
        """Turn by delta_deg about a body axis (YAW, PITCH or ROLL), then hold."""
        return self.command("TURN_BY", {"axis": axis, "delta_deg": delta_deg, "rate_deg_s": rate_deg_s})

    def spin(self, axis, rate_deg_s):
        """Spin continuously about a body axis until STOP or HOLD."""
        return self.command("SPIN", {"axis": axis, "rate_deg_s": rate_deg_s})

    def return_to_zero(self):
        """Return to the zero attitude (magnetic north on a real cube), then hold."""
        return self.command("RETURN_TO_ZERO", {})

    def get_capabilities(self, quiet=False):
        return self.command("GET_CAPABILITIES", {}, quiet=quiet)

    def search_start(self, pattern="COMBINED", rate_deg_s=20.0, elevation_deg=0.0):
        """Spin and search with the virtual camera: YAW_CIRCLE, PITCH_CIRCLE or COMBINED."""
        return self.command("SEARCH_START", {"pattern": pattern, "rate_deg_s": rate_deg_s,
                                             "elevation_deg": elevation_deg})

    def search_stop(self):
        return self.command("SEARCH_STOP", {})

    def hold(self):
        """Hold the current attitude; cancels pointing, search and lock."""
        return self.command("HOLD", {})

    def _escape_stop(self, _event=None):
        self.stop()

    def turn_by_from_ui(self):
        delta, rate = self._number(self.turn_delta, "Delta"), self._number(self.turn_rate, "Turn rate")
        if delta is not None and rate is not None:
            self.turn_by(self.motion_axis.get(), delta, rate)

    def spin_from_ui(self):
        rate = self._number(self.spin_rate, "Spin rate")
        if rate is not None:
            self.spin(self.motion_axis.get(), rate)

    def search_start_from_ui(self):
        rate, elev = self._number(self.search_rate, "Rate"), self._number(self.search_elev, "Elevation")
        if rate is not None and elev is not None:
            self.search_start(self.search_pattern.get(), rate, elev)

    def point_at_from_ui(self):
        az, el = self._number(self.point_az, "Azimuth"), self._number(self.point_el, "Elevation")
        if az is not None and el is not None:
            self.point_at(az, el)
