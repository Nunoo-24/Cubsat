"""Bounded NDJSON JPEG fragment reassembly for Wi-Fi/TCP camera frames.

Each CAMERA_FRAME_CHUNK payload is kept below the TMTC line limit. This module
only validates/reassembles; the UI receives complete JPEG frames through the
same method used by the USB recorder.
"""
from __future__ import annotations

import base64
import binascii
import math
import time
import zlib


MAX_FRAME_BYTES = 180_000
MAX_CHUNKS = 512
MAX_PENDING_FRAMES = 3
FRAME_TTL_S = 2.0


def decode_camera_frame_chunk(data):
    """Validate a CAMERA_FRAME_CHUNK payload and return bytes plus metadata."""
    if not isinstance(data, dict) or set(data) != {
            "frame_id", "timestamp_us", "width", "height", "chunk_index",
            "chunk_count", "frame_bytes", "crc32", "jpeg_b64"}:
        raise ValueError("camera chunk has an invalid field set")
    ints = ("frame_id", "timestamp_us", "width", "height", "chunk_index",
            "chunk_count", "frame_bytes", "crc32")
    if any(type(data[key]) is not int for key in ints):
        raise ValueError("camera chunk integer fields must be integers")
    frame_id, timestamp_us = data["frame_id"], data["timestamp_us"]
    width, height = data["width"], data["height"]
    index, count, size, crc = (data[k] for k in ("chunk_index", "chunk_count", "frame_bytes", "crc32"))
    if not (0 <= frame_id <= 0xFFFFFFFF and 0 <= timestamp_us <= 0xFFFFFFFFFFFFFFFF):
        raise ValueError("camera frame identity is out of range")
    if not (2 <= width <= 640 and 2 <= height <= 640):
        raise ValueError("camera dimensions are out of range")
    if not (1 <= count <= MAX_CHUNKS and 0 <= index < count):
        raise ValueError("camera chunk index/count is out of range")
    if not (4 <= size <= MAX_FRAME_BYTES and 0 <= crc <= 0xFFFFFFFF):
        raise ValueError("camera frame size or checksum is out of range")
    encoded = data["jpeg_b64"]
    if not isinstance(encoded, str) or not encoded or len(encoded) > 700:
        raise ValueError("camera chunk payload is invalid or too large")
    try:
        chunk = base64.b64decode(encoded, validate=True)
    except (ValueError, binascii.Error) as exc:
        raise ValueError("camera chunk is not valid base64") from exc
    if not chunk or len(chunk) > 510:
        raise ValueError("decoded camera chunk size is out of range")
    return {"frame_id": frame_id, "timestamp_us": timestamp_us,
            "width": width, "height": height, "chunk_index": index,
            "chunk_count": count, "frame_bytes": size, "crc32": crc,
            "chunk": chunk}


class CameraFrameAssembler:
    """Reassemble a small bounded number of time-limited JPEG frames."""

    def __init__(self, *, clock=time.monotonic):
        self._clock = clock
        self._pending = {}
        self._last_completed_timestamp_us = None

    def clear(self):
        self._pending.clear()
        self._last_completed_timestamp_us = None

    def add(self, data, received_at=None):
        """Return a complete frame dict, or None until all fragments arrive."""
        chunk = decode_camera_frame_chunk(data)
        now = self._clock() if received_at is None else float(received_at)
        if not math.isfinite(now):
            raise ValueError("receive timestamp must be finite")
        self._expire(now)
        key = chunk["frame_id"]
        signature = tuple(chunk[name] for name in
                          ("timestamp_us", "width", "height", "chunk_count", "frame_bytes", "crc32"))
        state = self._pending.get(key)
        if state is None:
            if len(self._pending) >= MAX_PENDING_FRAMES:
                oldest = min(self._pending, key=lambda item: self._pending[item]["updated"])
                del self._pending[oldest]
            state = {"signature": signature, "chunks": {}, "updated": now}
            self._pending[key] = state
        elif state["signature"] != signature:
            del self._pending[key]
            raise ValueError("camera frame metadata changed between chunks")
        state["updated"] = now
        index, payload = chunk["chunk_index"], chunk["chunk"]
        previous = state["chunks"].get(index)
        if previous is not None and previous != payload:
            del self._pending[key]
            raise ValueError("conflicting duplicate camera chunk")
        state["chunks"][index] = payload
        if len(state["chunks"]) != chunk["chunk_count"]:
            return None
        jpeg = b"".join(state["chunks"][i] for i in range(chunk["chunk_count"]))
        del self._pending[key]
        if len(jpeg) != chunk["frame_bytes"]:
            raise ValueError("reassembled camera frame length does not match metadata")
        if (zlib.crc32(jpeg) & 0xFFFFFFFF) != chunk["crc32"]:
            raise ValueError("camera frame checksum mismatch")
        if not jpeg.startswith(b"\xff\xd8") or not jpeg.endswith(b"\xff\xd9"):
            raise ValueError("reassembled frame is not a JPEG")
        # Multiple frames may be in flight at once. A slow/incomplete older
        # frame must not overwrite a newer complete image in the live viewer.
        # Cube capture timestamps share a monotonic clock with its telemetry.
        timestamp_us = chunk["timestamp_us"]
        if (self._last_completed_timestamp_us is not None
                and timestamp_us <= self._last_completed_timestamp_us):
            return None
        self._last_completed_timestamp_us = timestamp_us
        return {"timestamp_us": chunk["timestamp_us"], "frame_id": key,
                "width": chunk["width"], "height": chunk["height"], "jpeg": jpeg}

    def _expire(self, now):
        for frame_id, state in list(self._pending.items()):
            if now - state["updated"] > FRAME_TTL_S:
                del self._pending[frame_id]
