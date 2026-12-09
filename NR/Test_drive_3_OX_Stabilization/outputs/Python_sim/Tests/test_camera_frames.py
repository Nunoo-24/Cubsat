import base64
import unittest
import zlib

from Ground_Station.ground_station.features.camera.frame_assembler import CameraFrameAssembler, decode_camera_frame_chunk
from Shared.python.tmtc_protocol import create_message, encode_message, MAX_MESSAGE_BYTES


def chunk_payload(frame, index, payload, whole, timestamp_us=123456):
    return {
        "frame_id": frame,
        "timestamp_us": timestamp_us,
        "width": 32,
        "height": 24,
        "chunk_index": index,
        "chunk_count": 2,
        "frame_bytes": len(whole),
        "crc32": zlib.crc32(whole) & 0xFFFFFFFF,
        "jpeg_b64": base64.b64encode(payload).decode("ascii"),
    }


class CameraFrameAssemblerTests(unittest.TestCase):
    def setUp(self):
        self.now = 5.0
        self.assembler = CameraFrameAssembler(clock=lambda: self.now)
        self.jpeg = b"\xff\xd8a small frame\xff\xd9"
        split = len(self.jpeg) // 2
        self.first = chunk_payload(7, 0, self.jpeg[:split], self.jpeg)
        self.second = chunk_payload(7, 1, self.jpeg[split:], self.jpeg)

    def test_reassembles_out_of_order_and_checks_integrity(self):
        self.assertIsNone(self.assembler.add(self.second))
        result = self.assembler.add(self.first)
        self.assertEqual(result, {
            "timestamp_us": 123456,
            "frame_id": 7,
            "width": 32,
            "height": 24,
            "jpeg": self.jpeg,
        })

    def test_rejects_wrong_crc_and_clears_incomplete_frame(self):
        bad_first = dict(self.first, crc32=0)
        bad_second = dict(self.second, crc32=0)
        self.assembler.add(bad_first)
        with self.assertRaisesRegex(ValueError, "checksum"):
            self.assembler.add(bad_second)
        self.assertEqual(self.assembler._pending, {})

    def test_conflicting_metadata_discards_frame(self):
        self.assembler.add(self.first)
        bad = dict(self.second, width=31)
        with self.assertRaisesRegex(ValueError, "metadata changed"):
            self.assembler.add(bad)
        self.assertEqual(self.assembler._pending, {})

    def test_expires_incomplete_frame(self):
        self.assembler.add(self.first)
        self.now += 2.1
        self.assertIsNone(self.assembler.add(self.second))
        self.assertEqual(len(self.assembler._pending), 1)

    def test_late_older_frame_does_not_replace_newer_completed_frame(self):
        older = b"\xff\xd8older frame\xff\xd9"
        newer = b"\xff\xd8newer frame\xff\xd9"

        def parts(frame_id, timestamp_us, jpeg):
            split = len(jpeg) // 2
            return (
                chunk_payload(frame_id, 0, jpeg[:split], jpeg, timestamp_us),
                chunk_payload(frame_id, 1, jpeg[split:], jpeg, timestamp_us),
            )

        old_first, old_last = parts(10, 100, older)
        new_first, new_last = parts(11, 200, newer)
        self.assertIsNone(self.assembler.add(old_first))
        self.assertIsNone(self.assembler.add(new_last))
        shown = self.assembler.add(new_first)
        self.assertEqual(shown["jpeg"], newer)
        self.assertIsNone(self.assembler.add(old_last))

    def test_rejects_oversized_fragment(self):
        bad = dict(self.first, jpeg_b64=base64.b64encode(b"x" * 511).decode("ascii"))
        with self.assertRaisesRegex(ValueError, "out of range"):
            decode_camera_frame_chunk(bad)

    def test_maximum_chunk_fits_existing_ndjson_frame_limit(self):
        payload = {
            "frame_id": 0xFFFFFFFF,
            "timestamp_us": 0xFFFFFFFFFFFFFFFF,
            "width": 640,
            "height": 640,
            "chunk_index": 511,
            "chunk_count": 512,
            "frame_bytes": 180_000,
            "crc32": 0xFFFFFFFF,
            "jpeg_b64": base64.b64encode(b"x" * 510).decode("ascii"),
        }
        self.assertLessEqual(len(encode_message(create_message(9_007_199_254_740_991,
                                                               "CAMERA_FRAME_CHUNK", payload))),
                             MAX_MESSAGE_BYTES)


if __name__ == "__main__":
    unittest.main()
