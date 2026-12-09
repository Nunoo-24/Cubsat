"""ICD 0.2 envelope/framing regressions, including fatal stream prefixes."""
import json
import unittest

from Shared.python.tmtc_protocol import (
    MAX_MESSAGE_BYTES, MAX_WIRE_INTEGER, NDJSONStreamDecoder, StreamDecodeError,
    create_message, decode_message, encode_message, validate_message,
)


def message(**changes):
    result = create_message(0, "GET_STATUS", {}, t_ms=0)
    result.update(changes)
    return result


class ICD02CodecTests(unittest.TestCase):
    def test_integer_limits_without_rounding(self):
        for field in ("seq", "t_ms"):
            for value in (0, MAX_WIRE_INTEGER):
                with self.subTest(field=field, value=value):
                    self.assertTrue(validate_message(message(**{field: value})))
            for value in (-1, MAX_WIRE_INTEGER + 1, True, False, 1.0, 1.5, "1", None):
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    validate_message(message(**{field: value}))

    def test_float_style_integer_forms_are_rejected_on_wire(self):
        for field in ("version", "seq", "t_ms"):
            for token in ("1.0", "1e0", "true"):
                raw = json.dumps(message(), separators=(",", ":")).replace(
                    f'"{field}":{1 if field == "version" else 0}',
                    f'"{field}":{token}',
                ).encode() + b"\n"
                with self.subTest(field=field, token=token):
                    self.assertIsNotNone(NDJSONStreamDecoder().feed_result(raw).error)

    def test_decode_alone_remains_syntax_only(self):
        self.assertEqual(decode_message(b'{"data":{}}\n'), {"data": {}})
        self.assertIsNotNone(NDJSONStreamDecoder().feed_result(b'{"data":{}}\n').error)

    def test_nonfinite_and_overflow_numbers_rejected(self):
        for token in ("NaN", "Infinity", "-Infinity", "1e999", "-1e999"):
            raw = ('{"version":1,"seq":0,"msg_id":"X","t_ms":0,'
                   '"data":{"nested":[' + token + ']}}\n').encode()
            with self.subTest(token=token), self.assertRaises(ValueError):
                decode_message(raw)
        for value in (float("nan"), float("inf"), -float("inf")):
            with self.subTest(value=value), self.assertRaises(ValueError):
                encode_message(message(data={"x": value}))

    def test_1024_byte_boundary_and_bounded_fragment_buffer(self):
        base = json.dumps(message(data={"x": ""}), separators=(",", ":")).encode()
        exact = base.replace(b'"x":""', b'"x":"' + b"x" * (MAX_MESSAGE_BYTES - len(base)) + b'"')
        self.assertEqual(len(exact), 1024)
        decoder = NDJSONStreamDecoder()
        self.assertIsNone(decoder.feed_result(exact).error)
        self.assertEqual(decoder.pending_bytes, 1024)
        result = decoder.feed_result(b"\n")
        self.assertIsNone(result.error)
        self.assertEqual(len(result.messages), 1)
        decoder = NDJSONStreamDecoder()
        self.assertIsNotNone(decoder.feed_result(exact + b"x").error)
        self.assertEqual(decoder.pending_bytes, 0)
        self.assertIsNotNone(decoder.feed_result(b"\n").error)

    def test_valid_prefix_retained_on_later_fatal_frame(self):
        good = encode_message(message())
        for bad in (b"not-json\n", b"\xff\n", b"\n", b"x" * 1025,
                    b'{"version":1,"seq":2,"msg_id":"X","t_ms":0,"data":[]}\n'):
            with self.subTest(bad=bad[:30]):
                result = NDJSONStreamDecoder().feed_result(good + bad + good)
                self.assertEqual(result.messages, (message(),))
                self.assertIsNotNone(result.error)

    def test_legacy_feed_error_exposes_completed_prefix(self):
        with self.assertRaises(StreamDecodeError) as captured:
            NDJSONStreamDecoder().feed(encode_message(message()) + b"invalid\n")
        self.assertEqual(captured.exception.messages, [message()])

    def test_every_fragmentation_boundary_including_utf8(self):
        original = message(note="ação")
        raw = encode_message(original) + encode_message(message(seq=1))
        for cut in range(len(raw) + 1):
            with self.subTest(cut=cut):
                decoder = NDJSONStreamDecoder()
                first = decoder.feed_result(raw[:cut])
                second = decoder.feed_result(raw[cut:])
                self.assertIsNone(first.error)
                self.assertIsNone(second.error)
                self.assertEqual(first.messages + second.messages,
                                 (original, message(seq=1)))

    def test_no_command_size_limit_on_valid_combined_chunk(self):
        raw = encode_message(message()) * 1000
        result = NDJSONStreamDecoder().feed_result(raw)
        self.assertEqual(len(result.messages), 1000)
        self.assertIsNone(result.error)
