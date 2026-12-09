import base64
import unittest

from Ground_Station.ground_station.transports.legacy_usb_console import (
    CuboLogDecoder, MixedUsbStreamDecoder, parse_cubo_log_line, parse_sensor_csv_record,
    parse_usb_image_frame,
)
from Shared.python.tmtc_protocol import create_message, encode_message


class TestCuboConsole(unittest.TestCase):
    def test_chunked_diagnostic_lines_and_crlf(self):
        decoder = CuboLogDecoder()
        self.assertEqual(decoder.feed(b"I (10) cubo: arran"), [])
        self.assertEqual(decoder.feed(b"que\r\nW (20) power: low\n"),
                         ["I (10) cubo: arranque", "W (20) power: low"])

    def test_discards_overlong_line_then_resumes(self):
        decoder = CuboLogDecoder()
        self.assertEqual(decoder.feed(b"x" * (decoder.MAX_LINE_BYTES + 1) + b"\nOK\n"), ["OK"])

    def test_mixed_usb_stream_splits_diagnostics_and_tmtc_across_chunks(self):
        decoder = MixedUsbStreamDecoder()
        message = encode_message(create_message(5, "MOTOR_CHECK_STATUS", {
            "state": "RUNNING", "motor_number": 1, "power_percent": 10, "detail": "wheel 1"}))
        raw = (b"IMU,100,OK,0,0,0,0,0,9.8\n" + message +
               b"BATT,200,OK,13.4\n")
        messages, diagnostics, error = decoder.feed(raw[:17])
        self.assertEqual((messages, diagnostics, error), ([], [], None))
        messages, diagnostics, error = decoder.feed(raw[17:])
        self.assertEqual(error, None)
        self.assertEqual([m["msg_id"] for m in messages], ["MOTOR_CHECK_STATUS"])
        self.assertEqual(diagnostics, ["IMU,100,OK,0,0,0,0,0,9.8", "BATT,200,OK,13.4"])

    def test_mixed_usb_stream_discards_malformed_record_and_keeps_session(self):
        decoder = MixedUsbStreamDecoder()
        good_before = encode_message(create_message(1, "LINK_STATUS", {"state": "connected"}))
        good_after = encode_message(create_message(2, "LINK_STATUS", {"state": "connected"}))
        messages, diagnostics, error = decoder.feed(
            b"MAG,100,OK,0,0,0\n" + good_before + b"{broken}\n" + good_after)
        self.assertEqual([message["seq"] for message in messages], [1, 2])
        self.assertEqual(diagnostics, ["MAG,100,OK,0,0,0"])
        self.assertIsNotNone(error)

    def test_parses_live_camera_counter_from_cube_log(self):
        updates, level = parse_cubo_log_line(
            "I (7306) cubo: visao: 51 imagens, 0 falhas, 51 com alvo, 0 enviadas, pico 250/255")
        self.assertEqual(level, "INFO")
        self.assertEqual(updates["Camera frames processed"], "51")
        self.assertEqual(updates["Frames with target"], "51")
        self.assertEqual(updates["Camera results sent"], "0")
        self.assertEqual(updates["Peak detector score"], "250 / 255")

    def test_parses_legacy_http_battery_can_and_gyro_diagnostics(self):
        battery, battery_level = parse_cubo_log_line(
            "I (3323120) cubo: diag bateria: A0 1.536 V -> 23.23 V (moteus 22.63 V)")
        can, can_level = parse_cubo_log_line(
            "I (3323114) mcp2518fd: diag CAN0: modo 0 TEC=0 REC=0 | sem erros")
        bias, bias_level = parse_cubo_log_line(
            "I (3365124) cubo: giroscopio parado: desvio agora +0.94 +0.94 -1.13 graus/s (cru)")
        self.assertEqual(battery_level, "INFO")
        self.assertEqual(battery["Battery voltage"], "23.23 V (pack)")
        self.assertEqual(battery["Motor bus voltage (drive telemetry)"], "22.63 V (moteus bus)")
        self.assertEqual(can_level, "INFO")
        self.assertEqual(can["CAN0"], "mode 0, TEC 0, REC 0; sem erros")
        self.assertEqual(bias_level, "INFO")
        self.assertEqual(bias["Gyroscope startup bias"], "+0.94, +0.94, -1.13 deg/s")

    def test_parses_sensor_recorder_csv_as_live_diagnostics(self):
        imu, level = parse_cubo_log_line("IMU,1250000,OK,0.01,-0.02,0.03,1.0,2.0,9.7")
        mag, mag_level = parse_cubo_log_line("MAG,1251000,OK,1e-5,-2e-5,3e-5")
        self.assertEqual(level, "INFO")
        self.assertEqual(imu["IMU accelerometer (instant, m/s²)"], "+1.0000, +2.0000, +9.7000")
        self.assertEqual(imu["IMU gyroscope (instant, rad/s)"], "+0.01000, -0.02000, +0.03000")
        self.assertEqual(imu["IMU sample time"], "1.250000 s (boot monotonic)")
        self.assertEqual(mag_level, "INFO")
        self.assertIn("1e-05", mag["Magnetometer field (instant, T)"])
        self.assertEqual(parse_sensor_csv_record("IMU,100,OK,nan,0,0,0,0,0"), None)

    def test_parses_battery_divider_record(self):
        battery, level = parse_cubo_log_line("BATT,907209,OK,13.427")
        self.assertEqual(level, "INFO")
        self.assertEqual(battery["Battery voltage"], "13.43 V (D0 divider)")
        self.assertEqual(parse_cubo_log_line("BATT,1000000,ERROR"),
                         ({"Battery voltage": "Unavailable: ADC read error"}, "WARN"))
        self.assertEqual(parse_cubo_log_line("BATT,1000000,OK,nan"), ({}, "INFO"))

    def test_reports_no_mcp2518fd_response_as_motor_telemetry_unavailable(self):
        updates, level = parse_cubo_log_line(
            "# mcp2518fd-spi-probe: no valid device response; CS=GPIO3, "
            "SPI=GPIO7/8/9, DEVID=0x00 OSC=0x00000000; no CAN frame sent")
        self.assertEqual(level, "WARN")
        self.assertEqual(updates["MCP2518FD SPI"], "No response (DEVID 0x00; OSC 0x00000000)")
        self.assertEqual(updates["Motor bus voltage (drive telemetry)"],
                         "Unavailable: MCP2518FD is not responding")

    def test_decodes_bounded_usb_camera_jpeg_frame(self):
        jpeg = b"\xff\xd8\x01\x02\xff\xd9"
        line = f"IMAGE,123456,7,160,120,{len(jpeg)},{base64.b64encode(jpeg).decode()}"
        frame = parse_usb_image_frame(line)
        self.assertEqual(frame["frame_id"], 7)
        self.assertEqual((frame["width"], frame["height"]), (160, 120))
        self.assertEqual(frame["jpeg"], jpeg)
        self.assertIsNone(parse_usb_image_frame(line.replace(",6,", ",5,")))

    def test_console_decoder_accepts_full_size_base64_camera_line(self):
        jpeg = b"\xff\xd8" + bytes(179_996) + b"\xff\xd9"
        encoded = base64.b64encode(jpeg)
        raw = b"IMAGE,123456,7,160,120,180000," + encoded + b"\n"
        decoder = CuboLogDecoder()
        lines = []
        for start in range(0, len(raw), 4096):
            lines.extend(decoder.feed(raw[start:start + 4096]))
        self.assertEqual(len(lines), 1)
        frame = parse_usb_image_frame(lines[0])
        self.assertEqual(frame["jpeg"], jpeg)

    def test_parses_camera_detection_metadata_without_pixels(self):
        updates, level = parse_cubo_log_line("CAMERA,500000,OK,160,120,100,1,81.5,47.0,231,42")
        self.assertEqual(level, "INFO")
        self.assertEqual(updates["Camera frame"], "160 x 120; HFOV 100.0°")
        self.assertEqual(updates["Camera target"], "x=81.5px, y=47.0px; score 231/255")
        self.assertEqual(updates["Camera frames processed"], "42")
        self.assertEqual(parse_cubo_log_line("CAMERA,0,UNAVAILABLE"), ({"Camera telemetry": "UNAVAILABLE"}, "INFO"))

    def test_parses_sensor_and_camera_identity(self):
        imu, _ = parse_cubo_log_line(
            "I (1062) mpu6050: pronto (WHO_AM_I=0x70, +-8g, +-1000dps)")
        mag, _ = parse_cubo_log_line(
            "I (1073) lis3mdl: pronto (WHO_AM_I=0x3D, +-16 gauss)")
        camera, _ = parse_cubo_log_line(
            "I (1869) camera: pronta (160x120 RGB565, sensor 0x5640)")
        self.assertIn("WHO_AM_I 0x70", imu["IMU identity / range"])
        self.assertIn("WHO_AM_I 0x3D", mag["Magnetometer identity / range"])
        self.assertEqual(camera["Camera format"], "160 x 120 RGB565; sensor 0x5640")

    def test_parses_startup_bias_battery_and_can_warning(self):
        bias, _ = parse_cubo_log_line(
            "I (4339) cubo: giroscopio calibrado: desvio +0.79 +0.90 -1.11 graus/s (cru)")
        battery, level = parse_cubo_log_line("W (2838) power: sem bateria ligada (0.00 V): alarme suspenso")
        can, can_level = parse_cubo_log_line(
            "W (2429) mcp2518fd: CAN0: fila de envio cheia, ninguem confirma: TEC=128 erro-passivo")
        self.assertEqual(bias["Gyroscope startup bias"], "+0.79, +0.90, -1.11 deg/s")
        self.assertEqual(battery["Battery voltage"], "0.00 V")
        self.assertEqual(battery["Battery"], "Not connected")
        self.assertEqual(level, "WARN")
        self.assertEqual(can["CAN0"], "No acknowledgement; error-passive")
        self.assertEqual(can_level, "WARN")

    def test_unrecognized_line_is_preserved_without_fabricated_values(self):
        line = "I (3000) camera: unknown future diagnostic"
        updates, level = parse_cubo_log_line(line)
        self.assertEqual(updates, {"Firmware log uptime": "3.000 s"})
        self.assertEqual(level, "INFO")


if __name__ == "__main__":
    unittest.main()
