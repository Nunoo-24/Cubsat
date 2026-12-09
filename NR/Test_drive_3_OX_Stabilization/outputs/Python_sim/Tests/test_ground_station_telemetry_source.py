"""Transport labels for TMTC sensor and camera telemetry."""
import base64
from io import BytesIO
import zlib
import unittest

from PIL import Image, ImageDraw

from Ground_Station.ground_station.ui.main_window import GroundStation
from Ground_Station.ground_station.features.camera.frame_assembler import CameraFrameAssembler
from Ground_Station.ground_station.features.motors.motion_trace import new_motion_trace
from Ground_Station.ground_station.ui.features.camera_stream import LiveImageView


class _Variable:
    def __init__(self, value):
        self.value = value

    def get(self):
        return self.value


class _Tree:
    def insert(self, *_args, **_kwargs):
        pass

    def get_children(self):
        return []


class _ImageViewSink:
    """Run the production JPEG decoder/detector without constructing a Tk canvas."""

    def __init__(self):
        self._source = self._meta = None
        self._source_name = "USB"
        self.last_frame_error = None
        self._availability = "NO DATA"
        self._horizontal_fov_deg = 61.9
        self._detection = {"status": "NO FRAME", "point": None}
        self._errors = None

    def _paint(self):
        pass

    def set_jpeg(self, *args, **kwargs):
        return LiveImageView.set_jpeg(self, *args, **kwargs)


class _Receiver:
    def __init__(self, transport):
        self.transport_var = _Variable(transport)
        self.rx_count = 0
        self.telemetry_tree = _Tree()
        self.motor_motion_trace = new_motion_trace()
        self.camera_frame_assembler = CameraFrameAssembler()
        self.image_view = _ImageViewSink()
        self.received = []

    def _console(self, *_args):
        pass

    def _ingest_camera_frame(self, frame, _rx_s, *, source):
        shown = self.image_view.set_jpeg(frame["jpeg"], frame["width"], frame["height"],
                                         frame["frame_id"], _rx_s, source=source)
        self.received.append(("CAMERA_FRAME", source, frame, shown))

    def _ingest_imu_sample(self, _sample, _rx_s, *, source):
        self.received.append(("IMU_DATA", source))

    def _ingest_mag_sample(self, _sample, _rx_s, *, source):
        self.received.append(("MAG_DATA", source))


class GroundStationTelemetrySourceTests(unittest.TestCase):
    def test_sensor_and_camera_chunks_use_active_tmtc_transport_label(self):
        source_image = Image.new("RGB", (32, 24), "white")
        ImageDraw.Draw(source_image).ellipse((20, 4, 24, 8), fill="black")
        encoded = BytesIO()
        source_image.save(encoded, format="JPEG", quality=100, subsampling=0)
        jpeg = encoded.getvalue()
        split = len(jpeg) // 2
        crc = zlib.crc32(jpeg) & 0xFFFFFFFF

        def chunk(index, contents):
            return {
                "frame_id": 7, "timestamp_us": 123456,
                "width": 32, "height": 24,
                "chunk_index": index, "chunk_count": 2,
                "frame_bytes": len(jpeg), "crc32": crc,
                "jpeg_b64": base64.b64encode(contents).decode("ascii"),
            }

        data_by_id = {
            "IMU_DATA": {"timestamp_us": 10, "gyro_rad_s": [0, 0, 0],
                         "specific_force_m_s2": [0, 0, 9.8]},
            "MAG_DATA": {"timestamp_us": 10, "field_T": [0, 0, 1e-5]},
        }
        for mode, expected_source in (("USB Cable / Serial TMTC", "USB TMTC"),
                                      ("Wi-Fi / TCP", "Wi-Fi/TCP")):
            receiver = _Receiver(mode)
            for seq, (msg_id, data) in enumerate(data_by_id.items()):
                GroundStation._handle_rx(receiver, {
                    "version": 1, "seq": seq, "msg_id": msg_id, "t_ms": 0, "data": data,
                }, 1.0)
            for seq, payload in enumerate((chunk(1, jpeg[split:]), chunk(0, jpeg[:split])), 2):
                GroundStation._handle_rx(receiver, {
                    "version": 1, "seq": seq, "msg_id": "CAMERA_FRAME_CHUNK",
                    "t_ms": 0, "data": payload,
                }, 1.0 + seq / 10)
            self.assertEqual(receiver.received, [
                ("IMU_DATA", expected_source),
                ("MAG_DATA", expected_source),
                ("CAMERA_FRAME", expected_source, {
                    "timestamp_us": 123456, "frame_id": 7,
                    "width": 32, "height": 24, "jpeg": jpeg,
                }, True),
            ])
            self.assertEqual(receiver.image_view._availability, "LIVE")
            self.assertEqual(receiver.image_view._source_name, expected_source)
            self.assertEqual(receiver.image_view._detection["status"], "DETECTED")
            self.assertIsNotNone(receiver.image_view._errors)
            target_metrics = LiveImageView.target_metrics.fget(receiver.image_view)
            self.assertIn("DETECTED at x=", target_metrics)
            self.assertIn("camera-frame pitch=", target_metrics)
            self.assertIn("roll=", target_metrics)
            self.assertIsNone(receiver.image_view.last_frame_error)

    def test_target_metrics_report_low_contrast_for_decoded_frame(self):
        image = Image.new("L", (80, 60), 185)
        encoded = BytesIO()
        image.save(encoded, format="JPEG")
        view = _ImageViewSink()
        self.assertTrue(view.set_jpeg(encoded.getvalue(), 80, 60, 1, 0.0,
                                      source="Wi-Fi/TCP"))
        self.assertEqual("LOW_CONTRAST", LiveImageView.target_metrics.fget(view))


if __name__ == "__main__":
    unittest.main()
