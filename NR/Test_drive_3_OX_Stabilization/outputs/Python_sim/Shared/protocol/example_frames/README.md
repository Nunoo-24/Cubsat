# TMTC example frames

Each line is one complete UTF-8 NDJSON message. Values are illustrative and
the monotonic timestamps are example values; they are not live hardware data.
The protocol module is a decoder/encoder library and does not provide a CLI,
so use these files as wire examples and validate them through the Python or C++
session tests. Do not pipe an example downlink into a physical Cube.

`motor_speeds.ndjson` shows an illustrative partial-valid measured-speed
downlink. Its values are fixtures, not a physical Cube reading.

`motor_diagnostics_partial.ndjson` shows independently valid diagnostics for
one controller while the other two are unavailable. It is a fixture, not a
physical Cube reading.

`motor_pulse_start.ndjson` and `motor_pulse_status.ndjson` show the empty
one-shot command and an illustrative configured-slot report. They are
fixtures, not actuation evidence; do not send them to a physical Cube.
