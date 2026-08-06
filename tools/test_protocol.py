#!/usr/bin/env python3
"""Conformance test: device/protocol.py must be byte-compatible with the host
mirror in openmv_ae3_bridge/protocol.py.

These two files are written independently (one for MicroPython, one for
CPython) and a silent divergence between them would corrupt every stream. This
test encodes with the device module and decodes with the host module, which is
exactly the direction the real system runs.

    py tools/test_protocol.py
"""

import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "device"))
sys.path.insert(0, os.path.join(ROOT, "client", "ros2_ws", "src",
                                "openmv_ae3_bridge"))

import protocol as DEV                                  # device/protocol.py
from openmv_ae3_bridge import protocol as HOST          # host mirror

FAILS = []
CHECKS = [0]


def check(name, cond, detail=""):
    CHECKS[0] += 1
    if cond:
        print(f"  ok    {name}")
    else:
        print(f"  FAIL  {name}  {detail}")
        FAILS.append(name)


def eq(name, a, b):
    check(name, a == b, f"{a!r} != {b!r}")


print("\n[1] header and sub-header sizes agree")
eq("HDR_LEN", DEV.HDR_LEN, HOST.HDR_LEN)
eq("HDR_LEN == 24", HOST.HDR_LEN, 24)
eq("HDR_LEN == calcsize", HOST.HDR_LEN, struct.calcsize(DEV.HDR_FMT))
eq("IMG_HDR_LEN", DEV.IMG_HDR_LEN, HOST.IMG_HDR_LEN)
eq("IMG_HDR_LEN == calcsize", DEV.IMG_HDR_LEN, struct.calcsize(DEV.IMG_HDR_FMT))
eq("DEPTH_HDR_LEN", DEV.DEPTH_HDR_LEN, HOST.DEPTH_HDR_LEN)
eq("DEPTH_HDR_LEN == calcsize", DEV.DEPTH_HDR_LEN,
   struct.calcsize(DEV.DEPTH_HDR_FMT))
eq("AUDIO_HDR_LEN", DEV.AUDIO_HDR_LEN, HOST.AUDIO_HDR_LEN)
eq("AUDIO_HDR_LEN == calcsize", DEV.AUDIO_HDR_LEN,
   struct.calcsize(DEV.AUDIO_HDR_FMT))

print("\n[2] message type and flag constants agree")
for name in ("MSG_HELLO", "MSG_IMAGE", "MSG_DEPTH", "MSG_IMU", "MSG_AUDIO",
             "MSG_TAGS", "MSG_OVERLAY", "MSG_DEPTH_IMAGE", "MSG_STATS",
             "MSG_CONTROL", "MSG_ACK", "FLAG_BYTESWAPPED", "FLAG_SI_UNITS",
             "PIX_GRAYSCALE", "PIX_RGB565", "PIX_JPEG", "PIX_BAYER",
             "PROTO_VERSION"):
    eq(name, getattr(DEV, name), getattr(HOST, name))
eq("MAGIC", DEV.MAGIC, HOST.MAGIC)
eq("MAGIC is OMV3", DEV.MAGIC, b"OMV3")

print("\n[3] device-encoded header decodes on the host")
ts = 0x0123456789AB
hdr = DEV.pack_header(DEV.MSG_IMAGE, 0xDEADBEEF, ts, 4096,
                      DEV.FLAG_BYTESWAPPED)
eq("header length", len(hdr), 24)
h = HOST.unpack_header(hdr)
eq("msg_type", h.msg_type, HOST.MSG_IMAGE)
eq("flags", h.flags, HOST.FLAG_BYTESWAPPED)
eq("seq", h.seq, 0xDEADBEEF)
eq("timestamp_us", h.timestamp_us, ts)
eq("payload_len", h.payload_len, 4096)
eq("header name", h.name, "image")

print("\n[4] host and device pack identical headers")
for mt in (DEV.MSG_IMU, DEV.MSG_DEPTH, DEV.MSG_TAGS):
    eq(f"identical bytes for type 0x{mt:02x}",
       DEV.pack_header(mt, 7, 12345, 99, 2),
       HOST.pack_header(mt, 7, 12345, 99, 2))

print("\n[5] bad magic and bad version are rejected")
try:
    HOST.unpack_header(b"XXXX" + hdr[4:])
    check("bad magic raises", False, "no exception")
except ValueError as e:
    check("bad magic raises ValueError", "magic" in str(e).lower())
try:
    HOST.unpack_header(hdr[:4] + bytes([99]) + hdr[5:])
    check("bad version raises", False, "no exception")
except ValueError as e:
    check("bad version raises ValueError", "version" in str(e).lower())

print("\n[6] image sub-header round-trip")
sub = DEV.pack_image_header(1280, 800, DEV.PIX_RGB565, 0,
                            DEV.FLAG_BYTESWAPPED)
eq("image sub-header length", len(sub), 8)
w, hh, fmt, q, flags = HOST.unpack_image_header(sub)
eq("width", w, 1280)
eq("height", hh, 800)
eq("pixformat", fmt, HOST.PIX_RGB565)
eq("quality", q, 0)
eq("sub flags", flags, HOST.FLAG_BYTESWAPPED)

img = HOST.decode_image(sub + b"\xAB\xCD" * 16)
eq("decode_image width", img.width, 1280)
eq("decode_image byteswapped", img.byteswapped, True)
eq("decode_image data length", len(img.data), 32)
eq("decode_image name", img.pixformat_name, "rgb565")

sub_jpeg = DEV.pack_image_header(1280, 800, DEV.PIX_JPEG, 50)
jpg = HOST.decode_image(sub_jpeg + b"\xFF\xD8\xFF")
eq("jpeg quality survives", jpg.quality, 50)
eq("jpeg format", jpg.pixformat, HOST.PIX_JPEG)

print("\n[7] depth payload round-trip (8x8 millimetres)")
depth = [float(100 + 10 * i) for i in range(64)]
depth[5] = 0.0                        # a zone with no return
body = (DEV.pack_depth_header(8, 8, min(depth), max(depth))
        + struct.pack("<64f", *depth))
eq("depth payload length", len(body), 12 + 256)
d = HOST.decode_depth(body)
eq("rows", d.rows, 8)
eq("cols", d.cols, 8)
eq("value count", len(d.depth_mm), 64)
eq("first value", d.depth_mm[0], 100.0)
eq("last value", d.depth_mm[63], 100.0 + 10 * 63)
eq("zero zone preserved", d.depth_mm[5], 0.0)
eq("max_mm", d.max_mm, max(depth))

print("\n[8] IMU payload round-trip and unit flag")
vals = (0.01, -9.81, 0.5, 0.001, -0.002, 0.003)
imu_payload = struct.pack("<6f", *vals)
eq("imu payload length", len(imu_payload), 24)
i_si = HOST.decode_imu(imu_payload, HOST.FLAG_SI_UNITS)
check("si flag detected", i_si.si_units is True)
eq("si units string", i_si.units, "m/s^2, rad/s")
check("accel matches", all(abs(a - b) < 1e-6 for a, b in zip(i_si.accel, vals[:3])))
check("gyro matches", all(abs(a - b) < 1e-6 for a, b in zip(i_si.gyro, vals[3:])))
i_raw = HOST.decode_imu(imu_payload, 0)
check("raw flag detected", i_raw.si_units is False)
eq("raw units string", i_raw.units, "mg, mdps")

print("\n[9] audio payload round-trip")
pcm = struct.pack("<8h", 0, 1000, -1000, 32767, -32768, 5, -5, 0)
apayload = DEV.pack_audio_header(16000, 1, 16) + pcm
a = HOST.decode_audio(apayload)
eq("sample_rate", a.sample_rate, 16000)
eq("channels", a.channels, 1)
eq("bits", a.bits, 16)
eq("pcm length", len(a.pcm), 16)
eq("pcm survives", struct.unpack("<8h", bytes(a.pcm))[3], 32767)

print("\n[10] control message framing (host -> device)")
ctrl = HOST.pack_control({"cmd": "set", "send_tags": True}, seq=3)
ch = HOST.unpack_header(ctrl[:24])
eq("control type", ch.msg_type, HOST.MSG_CONTROL)
eq("control seq", ch.seq, 3)
eq("control payload len", ch.payload_len, len(ctrl) - 24)
obj = HOST.decode_json(ctrl[24:])
eq("control cmd", obj["cmd"], "set")
check("control payload intact", obj["send_tags"] is True)
# The device parses control with its own unpack_header; prove it accepts ours.
dt, dflags, dseq, dts, dplen = DEV.unpack_header(ctrl[:24])
eq("device parses control type", dt, DEV.MSG_CONTROL)
eq("device parses control len", dplen, len(ctrl) - 24)

print("\n[11] RGB565 conversion (endianness and full-scale)")
try:
    import numpy as np
    # Big-endian 0xF800 = pure red, 0x07E0 = pure green, 0x001F = pure blue.
    be = bytes([0xF8, 0x00, 0x07, 0xE0, 0x00, 0x1F, 0xFF, 0xFF])
    rgb = HOST.rgb565_to_rgb8(be, 4, 1, byteswap=False)
    eq("red pixel", tuple(int(v) for v in rgb[0, 0]), (255, 0, 0))
    eq("green pixel", tuple(int(v) for v in rgb[0, 1]), (0, 255, 0))
    eq("blue pixel", tuple(int(v) for v in rgb[0, 2]), (0, 0, 255))
    eq("white pixel", tuple(int(v) for v in rgb[0, 3]), (255, 255, 255))
    # The same bytes read little-endian must NOT decode as red.
    sw = HOST.rgb565_to_rgb8(be, 4, 1, byteswap=True)
    check("byteswap changes the result",
          tuple(int(v) for v in sw[0, 0]) != (255, 0, 0))
    eq("shape", rgb.shape, (1, 4, 3))
except ImportError:
    print("  skip  numpy not installed -- RGB565 conversion not exercised")

print("\n" + "=" * 62)
if FAILS:
    print(f"FAILED: {len(FAILS)} of {CHECKS[0]} checks")
    for name in FAILS:
        print(f"  - {name}")
    sys.exit(1)
print(f"PASSED: all {CHECKS[0]} checks -- device and host wire formats agree")
