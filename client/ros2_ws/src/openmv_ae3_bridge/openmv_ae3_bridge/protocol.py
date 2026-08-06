"""OpenMV AE3 telemetry wire format -- host side.

Byte-compatible CPython mirror of ``device/protocol.py``. Keep the two in step;
the device file is the authoritative definition of the format.

Frame layout (all multi-byte fields little-endian)::

    offset size  field
    0      4     magic, b"OMV3"
    4      1     version
    5      1     msg_type
    6      1     flags
    7      1     reserved
    8      4     seq            uint32, per msg_type
    12     8     timestamp_us   uint64, device-monotonic since boot
    20     4     payload_len    uint32

RGB565 pixels are big-endian per pixel unless ``FLAG_BYTESWAPPED`` is set.
"""

from __future__ import annotations

import json
import struct
from typing import Any, NamedTuple

MAGIC = b"OMV3"
PROTO_VERSION = 1

HDR_FMT = "<4sBBBBIQI"
HDR_LEN = struct.calcsize(HDR_FMT)  # 24

# -- message types ----------------------------------------------------------
MSG_HELLO = 0x01
MSG_IMAGE = 0x02
MSG_DEPTH = 0x03
MSG_IMU = 0x04
MSG_AUDIO = 0x05
MSG_TAGS = 0x06
MSG_OVERLAY = 0x07
MSG_DEPTH_IMAGE = 0x08
MSG_STATS = 0x09
MSG_CONTROL = 0x20
MSG_ACK = 0x21

MSG_NAMES = {
    MSG_HELLO: "hello",
    MSG_IMAGE: "image",
    MSG_DEPTH: "depth",
    MSG_IMU: "imu",
    MSG_AUDIO: "audio",
    MSG_TAGS: "tags",
    MSG_OVERLAY: "overlay",
    MSG_DEPTH_IMAGE: "depth_image",
    MSG_STATS: "stats",
    MSG_CONTROL: "control",
    MSG_ACK: "ack",
}

JSON_TYPES = frozenset({MSG_HELLO, MSG_TAGS, MSG_STATS, MSG_CONTROL, MSG_ACK})
IMAGE_TYPES = frozenset({MSG_IMAGE, MSG_OVERLAY, MSG_DEPTH_IMAGE})

# -- header flags -----------------------------------------------------------
FLAG_BYTESWAPPED = 0x01
FLAG_SI_UNITS = 0x02

# -- pixel formats ----------------------------------------------------------
PIX_GRAYSCALE = 1
PIX_RGB565 = 2
PIX_JPEG = 3
PIX_BAYER = 4

PIX_NAMES = {
    PIX_GRAYSCALE: "grayscale",
    PIX_RGB565: "rgb565",
    PIX_JPEG: "jpeg",
    PIX_BAYER: "bayer",
}
PIX_BPP = {PIX_GRAYSCALE: 1, PIX_RGB565: 2, PIX_BAYER: 1}

# -- sub-headers ------------------------------------------------------------
IMG_HDR_FMT = "<HHBBBB"
IMG_HDR_LEN = struct.calcsize(IMG_HDR_FMT)  # 8

DEPTH_HDR_FMT = "<BBBBff"
DEPTH_HDR_LEN = struct.calcsize(DEPTH_HDR_FMT)  # 12

AUDIO_HDR_FMT = "<IBBH"
AUDIO_HDR_LEN = struct.calcsize(AUDIO_HDR_FMT)  # 8


# ---------------------------------------------------------------------------
# Header
# ---------------------------------------------------------------------------
class Header(NamedTuple):
    msg_type: int
    flags: int
    seq: int
    timestamp_us: int
    payload_len: int

    @property
    def name(self) -> str:
        return MSG_NAMES.get(self.msg_type, "0x%02x" % self.msg_type)


def pack_header(msg_type: int, seq: int, timestamp_us: int,
                payload_len: int, flags: int = 0) -> bytes:
    return struct.pack(
        HDR_FMT, MAGIC, PROTO_VERSION, msg_type, flags, 0,
        seq & 0xFFFFFFFF, timestamp_us & 0xFFFFFFFFFFFFFFFF, payload_len,
    )


def unpack_header(buf: bytes) -> Header:
    magic, ver, msg_type, flags, _rsv, seq, ts, plen = struct.unpack(HDR_FMT, buf)
    if magic != MAGIC:
        raise ValueError(f"bad magic {magic!r} -- stream out of sync")
    if ver != PROTO_VERSION:
        raise ValueError(f"unsupported protocol version {ver}")
    return Header(msg_type, flags, seq, ts, plen)


def pack_image_header(width: int, height: int, pixfmt: int,
                      quality: int = 0, flags: int = 0) -> bytes:
    return struct.pack(IMG_HDR_FMT, width, height, pixfmt, quality, flags, 0)


def unpack_image_header(buf) -> tuple:
    """Return (width, height, pixfmt, quality, flags)."""
    w, h, fmt, q, flags, _ = struct.unpack(IMG_HDR_FMT, bytes(buf[:IMG_HDR_LEN]))
    return w, h, fmt, q, flags


def pack_depth_header(rows: int, cols: int,
                      min_mm: float, max_mm: float) -> bytes:
    return struct.pack(DEPTH_HDR_FMT, rows, cols, 0, 0, min_mm, max_mm)


def unpack_depth_header(buf) -> tuple:
    """Return (rows, cols, min_mm, max_mm)."""
    rows, cols, _a, _b, dmin, dmax = struct.unpack(
        DEPTH_HDR_FMT, bytes(buf[:DEPTH_HDR_LEN]))
    return rows, cols, dmin, dmax


def pack_audio_header(sample_rate: int, channels: int, bits: int = 16) -> bytes:
    return struct.pack(AUDIO_HDR_FMT, sample_rate, channels, bits, 0)


def unpack_audio_header(buf) -> tuple:
    """Return (sample_rate, channels, bits)."""
    rate, ch, bits, _ = struct.unpack(AUDIO_HDR_FMT, bytes(buf[:AUDIO_HDR_LEN]))
    return rate, ch, bits


def pack_control(obj: dict, seq: int = 0) -> bytes:
    """Build a complete CONTROL message ready to write to the socket."""
    payload = json.dumps(obj).encode()
    return pack_header(MSG_CONTROL, seq, 0, len(payload)) + payload


# ---------------------------------------------------------------------------
# Payload decoding
# ---------------------------------------------------------------------------
class ImagePayload(NamedTuple):
    width: int
    height: int
    pixformat: int
    quality: int
    flags: int
    data: memoryview

    @property
    def pixformat_name(self) -> str:
        return PIX_NAMES.get(self.pixformat, "unknown")

    @property
    def byteswapped(self) -> bool:
        return bool(self.flags & FLAG_BYTESWAPPED)


class DepthPayload(NamedTuple):
    rows: int
    cols: int
    min_mm: float
    max_mm: float
    depth_mm: tuple  # row-major, length rows*cols


class ImuPayload(NamedTuple):
    accel: tuple   # (x, y, z)
    gyro: tuple    # (x, y, z)
    si_units: bool

    @property
    def units(self) -> str:
        return "m/s^2, rad/s" if self.si_units else "mg, mdps"


class AudioPayload(NamedTuple):
    sample_rate: int
    channels: int
    bits: int
    pcm: memoryview


def decode_image(payload: bytes) -> ImagePayload:
    w, h, fmt, q, flags, _ = struct.unpack(IMG_HDR_FMT, payload[:IMG_HDR_LEN])
    return ImagePayload(w, h, fmt, q, flags, memoryview(payload)[IMG_HDR_LEN:])


def decode_depth(payload: bytes) -> DepthPayload:
    rows, cols, _a, _b, dmin, dmax = struct.unpack(
        DEPTH_HDR_FMT, payload[:DEPTH_HDR_LEN])
    n = rows * cols
    values = struct.unpack_from(f"<{n}f", payload, DEPTH_HDR_LEN)
    return DepthPayload(rows, cols, dmin, dmax, values)


def decode_imu(payload: bytes, flags: int = 0) -> ImuPayload:
    ax, ay, az, gx, gy, gz = struct.unpack("<6f", payload[:24])
    return ImuPayload((ax, ay, az), (gx, gy, gz), bool(flags & FLAG_SI_UNITS))


def decode_audio(payload: bytes) -> AudioPayload:
    rate, ch, bits, _ = struct.unpack(AUDIO_HDR_FMT, payload[:AUDIO_HDR_LEN])
    return AudioPayload(rate, ch, bits, memoryview(payload)[AUDIO_HDR_LEN:])


def decode_json(payload: bytes) -> Any:
    return json.loads(bytes(payload).decode("utf-8", "replace"))


# ---------------------------------------------------------------------------
# Pixel conversion (numpy required)
# ---------------------------------------------------------------------------
def rgb565_to_rgb8(data, width: int, height: int, byteswap: bool = False):
    """Expand packed RGB565 to an (h, w, 3) uint8 array.

    The AE3 framebuffer is big-endian RGB565; ``byteswap`` selects the
    little-endian interpretation instead.
    """
    import numpy as np

    dtype = "<u2" if byteswap else ">u2"
    px = np.frombuffer(data, dtype=dtype, count=width * height)
    px = px.reshape(height, width).astype(np.uint16)

    r = ((px >> 11) & 0x1F).astype(np.uint8)
    g = ((px >> 5) & 0x3F).astype(np.uint8)
    b = (px & 0x1F).astype(np.uint8)

    # Replicate the high bits into the low ones so full-scale 5/6-bit values
    # map to 255 rather than 248/252.
    out = np.empty((height, width, 3), dtype=np.uint8)
    out[..., 0] = (r << 3) | (r >> 2)
    out[..., 1] = (g << 2) | (g >> 4)
    out[..., 2] = (b << 3) | (b >> 2)
    return out


def bayer_to_rgb8(data, width: int, height: int, pattern: str = "GRBG"):
    """Demosaic a raw CFA frame. Requires OpenCV; raises otherwise."""
    import cv2
    import numpy as np

    raw = np.frombuffer(data, dtype=np.uint8, count=width * height)
    raw = raw.reshape(height, width)
    code = {
        "BGGR": cv2.COLOR_BayerBG2RGB,
        "GBRG": cv2.COLOR_BayerGB2RGB,
        "RGGB": cv2.COLOR_BayerRG2RGB,
        "GRBG": cv2.COLOR_BayerGR2RGB,
    }[pattern.upper()]
    return cv2.cvtColor(raw, code)
