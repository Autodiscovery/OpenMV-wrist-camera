# protocol.py -- OpenMV AE3 telemetry wire format (device side)
#
# This file is the authoritative definition of the wire format.  A
# byte-compatible CPython copy lives in the ROS 2 package as
# openmv_ae3_bridge/protocol.py -- keep the two in step.
#
# Every message is a fixed 24-byte header followed by an opaque payload:
#
#   offset size  field
#   0      4     magic, b"OMV3"
#   4      1     version (PROTO_VERSION)
#   5      1     msg_type (MSG_*)
#   6      1     flags (FLAG_*)
#   7      1     reserved, 0
#   8      4     seq, uint32 little-endian, counts per msg_type
#   12     8     timestamp_us, uint64 device-monotonic microseconds since boot
#   20     4     payload_len, uint32 little-endian
#
# All multi-byte header and sub-header fields are little-endian.  Image pixel
# data is passed through byte-for-byte from the sensor framebuffer; RGB565 is
# big-endian per pixel unless FLAG_BYTESWAPPED is set.

import struct

MAGIC = b"OMV3"
PROTO_VERSION = 1

HDR_FMT = "<4sBBBBIQI"
HDR_LEN = 24  # struct.calcsize(HDR_FMT)

# -- message types ----------------------------------------------------------
MSG_HELLO = 0x01        # JSON: identity + capabilities + active config
MSG_IMAGE = 0x02        # image sub-header + pixels (raw or JPEG)
MSG_DEPTH = 0x03        # depth sub-header + rows*cols float32 millimetres
MSG_IMU = 0x04          # 6 x float32: accel xyz, gyro xyz
MSG_AUDIO = 0x05        # audio sub-header + signed 16-bit PCM
MSG_TAGS = 0x06         # JSON: list of AprilTag detections
MSG_OVERLAY = 0x07      # image sub-header + pixels, depth composited on top
MSG_DEPTH_IMAGE = 0x08  # image sub-header + pixels, colourised depth only
MSG_STATS = 0x09        # JSON: throughput / frame-rate / drop counters
MSG_CONTROL = 0x20      # JSON, client -> camera
MSG_ACK = 0x21          # JSON, camera -> client, reply to CONTROL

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

# -- header flags -----------------------------------------------------------
FLAG_BYTESWAPPED = 0x01  # RGB565 pixels are little-endian, not big-endian
FLAG_SI_UNITS = 0x02     # IMU payload is m/s^2 and rad/s (else mg and mdps)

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

# Bytes per pixel for the uncompressed formats (JPEG is variable).
PIX_BPP = {PIX_GRAYSCALE: 1, PIX_RGB565: 2, PIX_BAYER: 1}

# -- sub-headers ------------------------------------------------------------
# Image: width, height, pixfmt, quality (0 for raw), flags, reserved
IMG_HDR_FMT = "<HHBBBB"
IMG_HDR_LEN = 8

# Depth: rows, cols, reserved, reserved, min_mm, max_mm
DEPTH_HDR_FMT = "<BBBBff"
DEPTH_HDR_LEN = 12

# Audio: sample_rate, channels, bits_per_sample, reserved x2
AUDIO_HDR_FMT = "<IBBH"
AUDIO_HDR_LEN = 8


def pack_header(msg_type, seq, timestamp_us, payload_len, flags=0):
    """Build the 24-byte frame header."""
    return struct.pack(
        HDR_FMT, MAGIC, PROTO_VERSION, msg_type, flags, 0,
        seq & 0xFFFFFFFF, timestamp_us & 0xFFFFFFFFFFFFFFFF, payload_len,
    )


def unpack_header(buf):
    """Return (msg_type, flags, seq, timestamp_us, payload_len).

    Raises ValueError on a bad magic or an unsupported version.
    """
    magic, ver, msg_type, flags, _rsv, seq, ts, plen = struct.unpack(HDR_FMT, buf)
    if magic != MAGIC:
        raise ValueError("bad magic %r" % (magic,))
    if ver != PROTO_VERSION:
        raise ValueError("unsupported protocol version %d" % ver)
    return msg_type, flags, seq, ts, plen


def pack_image_header(width, height, pixfmt, quality=0, flags=0):
    return struct.pack(IMG_HDR_FMT, width, height, pixfmt, quality, flags, 0)


def unpack_image_header(buf):
    """Return (width, height, pixfmt, quality, flags)."""
    w, h, fmt, q, flags, _ = struct.unpack(IMG_HDR_FMT, buf[:IMG_HDR_LEN])
    return w, h, fmt, q, flags


def pack_depth_header(rows, cols, min_mm, max_mm):
    return struct.pack(DEPTH_HDR_FMT, rows, cols, 0, 0, min_mm, max_mm)


def unpack_depth_header(buf):
    """Return (rows, cols, min_mm, max_mm)."""
    rows, cols, _a, _b, dmin, dmax = struct.unpack(DEPTH_HDR_FMT, buf[:DEPTH_HDR_LEN])
    return rows, cols, dmin, dmax


def pack_audio_header(sample_rate, channels, bits=16):
    return struct.pack(AUDIO_HDR_FMT, sample_rate, channels, bits, 0)


def unpack_audio_header(buf):
    """Return (sample_rate, channels, bits)."""
    rate, ch, bits, _ = struct.unpack(AUDIO_HDR_FMT, buf[:AUDIO_HDR_LEN])
    return rate, ch, bits
