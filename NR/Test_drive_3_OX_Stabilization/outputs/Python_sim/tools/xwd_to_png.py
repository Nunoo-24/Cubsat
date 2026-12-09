#!/usr/bin/env python3
"""Convert a TrueColor XWD capture to PNG using only Python's stdlib."""
import argparse
import struct
import zlib
from pathlib import Path


def chunk(kind, data):
    return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xffffffff)


def component(value, mask):
    if not mask:
        return 0
    shift = (mask & -mask).bit_length() - 1
    max_value = mask >> shift
    return (((value & mask) >> shift) * 255 + max_value // 2) // max_value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="TrueColor XWD input")
    parser.add_argument("output", type=Path, help="PNG output path")
    args = parser.parse_args(argv)

    raw = args.input.read_bytes()
    h = struct.unpack(">25I", raw[:100])
    header_size, width, height, byte_order, bpp, stride = h[0], h[4], h[5], h[7], h[11], h[12]
    red_mask, green_mask, blue_mask, ncolors = h[14], h[15], h[16], h[19]
    if bpp not in (24, 32):
        parser.error(f"unsupported XWD bits-per-pixel: {bpp}")
    pixels = raw[header_size + ncolors * 12:]
    row_bytes = (bpp + 7) // 8
    scanlines = bytearray()
    for y in range(height):
        scanlines.append(0)
        row = pixels[y * stride:(y + 1) * stride]
        for x in range(width):
            value = int.from_bytes(row[x * row_bytes:(x + 1) * row_bytes],
                                   "little" if byte_order == 0 else "big")
            scanlines.extend((component(value, red_mask), component(value, green_mask),
                              component(value, blue_mask)))
    png = (b"\x89PNG\r\n\x1a\n" +
           chunk(b"IHDR", struct.pack(">2I5B", width, height, 8, 2, 0, 0, 0)) +
           chunk(b"IDAT", zlib.compress(bytes(scanlines), 6)) + chunk(b"IEND", b""))
    args.output.write_bytes(png)
    print(f"{width}x{height} -> {args.output}")


if __name__ == "__main__":
    main()
