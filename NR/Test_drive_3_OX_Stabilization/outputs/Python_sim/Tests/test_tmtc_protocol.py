
"""
Automated tests for the Cube ADCS TMTC protocol.
"""

import unittest

from Shared.python.tmtc_protocol import (
    MAX_MESSAGE_BYTES,
    create_message,
    encode_message,
    decode_message,
    validate_message,
    NDJSONStreamDecoder,
)


class TestTMTCProtocol(unittest.TestCase):

    def test_create_message(self):
        message = create_message(1, "GET_STATUS", {})

        self.assertEqual(message["version"], 1)
        self.assertEqual(message["seq"], 1)
        self.assertEqual(message["msg_id"], "GET_STATUS")
        self.assertEqual(message["data"], {})
        self.assertIsInstance(message["t_ms"], int)

    def test_encode_decode(self):
        original = create_message(1, "GET_STATUS", {})

        encoded = encode_message(original)
        decoded = decode_message(encoded)

        self.assertIsInstance(encoded, bytes)
        self.assertTrue(encoded.endswith(b"\n"))
        self.assertEqual(decoded, original)

    def test_validate_valid_message(self):
        message = create_message(1, "GET_STATUS", {})

        self.assertTrue(validate_message(message))

    def test_validate_missing_field(self):
        message = create_message(1, "GET_STATUS", {})
        del message["data"]

        with self.assertRaises(ValueError):
            validate_message(message)

    def test_validate_invalid_version(self):
        message = create_message(1, "GET_STATUS", {})
        message["version"] = 2

        with self.assertRaises(ValueError):
            validate_message(message)

    def test_validate_boolean_sequence(self):
        message = create_message(1, "GET_STATUS", {})
        message["seq"] = True

        with self.assertRaises(ValueError):
            validate_message(message)

    def test_fragmented_message(self):
        message = create_message(1, "GET_STATUS", {})
        encoded = encode_message(message)

        decoder = NDJSONStreamDecoder()

        cut = len(encoded) // 2

        self.assertEqual(
            decoder.feed(encoded[:cut]), []
        )

        self.assertEqual(
            decoder.feed(encoded[cut:]), [message]
        )

    def test_multiple_messages(self):
        message1 = create_message(1, "GET_STATUS", {})
        message2 = create_message(2, "GET_STATUS", {})

        combined = (
            encode_message(message1)
            + encode_message(message2)
        )

        decoder = NDJSONStreamDecoder()

        self.assertEqual(
            decoder.feed(combined),
            [message1, message2]
        )

    def test_oversized_incomplete_message(self):
        decoder = NDJSONStreamDecoder()

        with self.assertRaises(ValueError):
            decoder.feed(
                b"x" * (MAX_MESSAGE_BYTES + 1)
            )

    def test_decode_invalid_json(self):
        invalid = b'{"version":1,,}\n'

        with self.assertRaises(ValueError):
            decode_message(invalid)

    def test_decode_invalid_utf8(self):
        invalid = b"\xff\n"

        with self.assertRaises(ValueError):
            decode_message(invalid)

    def test_decode_missing_newline(self):
        invalid = b'{"version":1}'

        with self.assertRaises(ValueError):
            decode_message(invalid)

    def test_decode_reject_nan(self):
        invalid = (
            b'{"version":1,"seq":1,"msg_id":"GET_STATUS",'
            b'"t_ms":1000,"data":{"value":NaN}}\n'
        )

        with self.assertRaises(ValueError):
            decode_message(invalid)

    def test_decode_reject_infinity(self):
        for value in (b"Infinity", b"-Infinity"):
            with self.subTest(value=value):
                invalid = (
                    b'{"version":1,"seq":1,'
                    b'"msg_id":"GET_STATUS",'
                    b'"t_ms":1000,"data":{"value":'
                    + value
                    + b'}}\n'
                )

                with self.assertRaises(ValueError):
                    decode_message(invalid)

    def test_encode_reject_invalid_message(self):
        message = create_message(1, "GET_STATUS", {})
        message["version"] = 2

        with self.assertRaises(ValueError):
            encode_message(message)

    def test_encode_reject_oversized_message(self):
        message = create_message(
            1,
            "GET_STATUS",
            {"blob": "x" * MAX_MESSAGE_BYTES},
        )

        with self.assertRaises(ValueError):
            encode_message(message)

    def test_decode_reject_oversized_message(self):
        encoded = (
            b'{"version":1,"seq":1,"msg_id":"GET_STATUS",'
            b'"t_ms":0,"data":{"blob":"'
            + b"x" * MAX_MESSAGE_BYTES
            + b'"}}\n'
        )

        with self.assertRaises(ValueError):
            decode_message(encoded)

        with self.assertRaises(ValueError):
            NDJSONStreamDecoder().feed(encoded)

if __name__ == "__main__":
    unittest.main()
