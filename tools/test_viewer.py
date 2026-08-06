#!/usr/bin/env python3
"""Test the browser viewer's HTTP and WebSocket relay without a browser.

Performs the RFC 6455 handshake by hand, counts relayed frames by type,
verifies each one still carries a valid protocol header after the round trip,
and exercises the control path (browser -> viewer -> camera -> ack).

    py tools/test_viewer.py --url http://127.0.0.1:8000 --seconds 6
"""

import argparse
import base64
import json
import os
import re
import socket
import struct
import sys
import urllib.request
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "client", "ros2_ws", "src",
                                "openmv_ae3_bridge"))

from openmv_ae3_bridge import protocol as P

FAILS = []


def check(name, cond, detail=""):
    if cond:
        print(f"  ok    {name}")
    else:
        print(f"  FAIL  {name}  {detail}")
        FAILS.append(name)


def ws_connect(host, port, path="/ws", timeout=10.0):
    key = base64.b64encode(os.urandom(16)).decode()
    sock = socket.create_connection((host, port), timeout)
    sock.sendall(
        f"GET {path} HTTP/1.1\r\nHost: {host}:{port}\r\n"
        f"Upgrade: websocket\r\nConnection: Upgrade\r\n"
        f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n"
        .encode()
    )
    buf = b""
    while b"\r\n\r\n" not in buf:
        chunk = sock.recv(4096)
        if not chunk:
            raise ConnectionError("server closed during handshake")
        buf += chunk
    head, _, rest = buf.partition(b"\r\n\r\n")
    text = head.decode("latin-1")
    if "101" not in text.split("\r\n")[0]:
        raise ConnectionError(f"handshake refused: {text.splitlines()[0]}")
    accept = re.search(r"Sec-WebSocket-Accept:\s*(\S+)", text, re.I)
    import hashlib
    expect = base64.b64encode(hashlib.sha1(
        key.encode() + b"258EAFA5-E914-47DA-95CA-C5AB0DC85B11").digest()).decode()
    if not accept or accept.group(1) != expect:
        raise ConnectionError("Sec-WebSocket-Accept mismatch")
    return sock, rest


class WsReader:
    def __init__(self, sock, initial=b""):
        self.sock = sock
        self.buf = bytearray(initial)

    def _need(self, n):
        while len(self.buf) < n:
            chunk = self.sock.recv(65536)
            if not chunk:
                raise ConnectionError("closed")
            self.buf.extend(chunk)

    def read(self):
        """Return (opcode, payload)."""
        self._need(2)
        b0, b1 = self.buf[0], self.buf[1]
        opcode = b0 & 0x0F
        masked = bool(b1 & 0x80)
        ln = b1 & 0x7F
        off = 2
        if ln == 126:
            self._need(4)
            ln = struct.unpack("!H", bytes(self.buf[2:4]))[0]
            off = 4
        elif ln == 127:
            self._need(10)
            ln = struct.unpack("!Q", bytes(self.buf[2:10]))[0]
            off = 10
        if masked:
            self._need(off + 4)
            off += 4
        self._need(off + ln)
        payload = bytes(self.buf[off:off + ln])
        del self.buf[:off + ln]
        return opcode, payload


def ws_send_text(sock, obj):
    payload = json.dumps(obj).encode()
    mask = os.urandom(4)
    masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
    n = len(payload)
    if n < 126:
        head = struct.pack("!BB", 0x81, 0x80 | n)
    elif n < 65536:
        head = struct.pack("!BBH", 0x81, 0x80 | 126, n)
    else:
        head = struct.pack("!BBQ", 0x81, 0x80 | 127, n)
    sock.sendall(head + mask + masked)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:8000")
    ap.add_argument("--seconds", type=float, default=6.0)
    args = ap.parse_args(argv)

    m = re.match(r"https?://([^:/]+):?(\d+)?", args.url)
    host, port = m.group(1), int(m.group(2) or 80)

    print("=" * 62)
    print(f"Viewer relay test against {host}:{port}")
    print("=" * 62)

    print("\n[1] HTTP endpoints")
    try:
        with urllib.request.urlopen(f"http://{host}:{port}/", timeout=8) as r:
            body = r.read().decode("utf-8", "replace")
        check("GET / returns 200", r.status == 200, str(r.status))
        check("page is the viewer", "OpenMV AE3 wrist camera" in body)
        check("page ships its own CSS", "--surface-1" in body)
        check("page ships its own JS", "handleFrame" in body)
        check("no external resource references",
              "http://" not in body.replace("http://www.w3.org", "")
              or "cdn" not in body.lower())
    except Exception as e:
        check("GET /", False, str(e))
    try:
        with urllib.request.urlopen(f"http://{host}:{port}/status", timeout=8) as r:
            status = json.loads(r.read())
        check("GET /status returns JSON", isinstance(status, dict))
        print(f"        status = {status}")
        check("viewer is connected to a camera", status.get("connected") is True,
              "camera link is down")
    except Exception as e:
        check("GET /status", False, str(e))
    try:
        urllib.request.urlopen(f"http://{host}:{port}/nope", timeout=8)
        check("unknown path 404s", False, "got 200")
    except urllib.error.HTTPError as e:
        check("unknown path 404s", e.code == 404, str(e.code))
    except Exception as e:
        check("unknown path 404s", False, str(e))

    print("\n[2] WebSocket handshake")
    try:
        sock, rest = ws_connect(host, port)
        check("handshake completed with valid accept key", True)
    except Exception as e:
        check("handshake", False, str(e))
        print("\nFAILED early")
        return 1

    reader = WsReader(sock, rest)
    sock.settimeout(args.seconds + 5)

    print(f"\n[3] relayed frames ({args.seconds:g}s)")
    counts = defaultdict(int)
    sizes = defaultdict(int)
    texts = []
    bad_headers = 0
    import time
    t_end = time.monotonic() + args.seconds
    sent_control = False
    try:
        while time.monotonic() < t_end:
            opcode, payload = reader.read()
            if opcode == 0x1:
                texts.append(json.loads(payload))
                continue
            if opcode == 0x8:
                break
            if opcode != 0x2:
                continue
            try:
                h = P.unpack_header(payload[:P.HDR_LEN])
            except ValueError:
                bad_headers += 1
                continue
            counts[h.msg_type] += 1
            sizes[h.msg_type] += len(payload)
            if h.payload_len != len(payload) - P.HDR_LEN:
                bad_headers += 1
            if not sent_control and counts.get(P.MSG_IMAGE, 0) > 2:
                ws_send_text(sock, {"cmd": "get"})
                sent_control = True
    except (socket.timeout, ConnectionError) as e:
        print(f"        stream stopped: {e}")

    for mt in sorted(counts):
        print(f"        {P.MSG_NAMES.get(mt, hex(mt)):<13} {counts[mt]:>5} frames  "
              f"{sizes[mt] / 1024:>9.1f} KB")
    check("binary frames were relayed", sum(counts.values()) > 0)
    check("image frames arrived", counts.get(P.MSG_IMAGE, 0) > 0)
    check("imu frames arrived", counts.get(P.MSG_IMU, 0) > 0)
    check("depth frames arrived", counts.get(P.MSG_DEPTH, 0) > 0)
    check("every relayed header parsed and matched its length",
          bad_headers == 0, f"{bad_headers} bad")

    print("\n[4] text channel and control round-trip")
    kinds = {t.get("type") for t in texts}
    print(f"        text messages: {len(texts)}, kinds={sorted(k for k in kinds if k)}")
    check("status message received", "status" in kinds)
    check("control result received", "control_result" in kinds,
          "the 'get' command produced no reply")
    for t in texts:
        if t.get("type") == "control_result":
            check("control was accepted by the camera", t.get("ok") is True,
                  str(t.get("error")))
            break
    ack = [mt for mt in counts if mt == P.MSG_ACK]
    check("camera ACK relayed to the browser", bool(ack),
          "no ACK message came back")

    sock.close()
    print("\n" + "=" * 62)
    if FAILS:
        print(f"FAILED: {len(FAILS)} check(s): {', '.join(FAILS)}")
        return 1
    print("PASSED: viewer relay serves the page and forwards both directions")
    return 0


if __name__ == "__main__":
    sys.exit(main())
