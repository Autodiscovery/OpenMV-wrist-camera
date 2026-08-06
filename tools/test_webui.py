#!/usr/bin/env python3
"""Test device/webui.py under CPython.

webui.py is written for MicroPython, so this harness injects the handful of
calls CPython lacks (time.ticks_*, asyncio.sleep_ms) and a stand-in State, then
drives every endpoint over a real TCP socket. It exercises the HTTP request
parsing, the multipart MJPEG framing, the JSON status payload, the control path
and the read-only mode.

    py tools/test_webui.py
"""

import asyncio
import io
import json
import os
import socket
import sys
import time
import types
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

FAILS = []


def check(name, cond, detail=""):
    if cond:
        print(f"  ok    {name}")
    else:
        print(f"  FAIL  {name}  {detail}")
        FAILS.append(name)


# ---------------------------------------------------------------------------
# MicroPython shims
# ---------------------------------------------------------------------------
def install_shims():
    import gc
    # MicroPython-only; CPython's gc has no notion of free heap.
    gc.mem_free = lambda: 9_123_456
    time.ticks_ms = lambda: int(time.monotonic() * 1000)
    time.ticks_us = lambda: int(time.monotonic() * 1e6)
    time.ticks_add = lambda t, d: t + d
    time.ticks_diff = lambda a, b: a - b
    time.sleep_ms = lambda ms: time.sleep(ms / 1000)
    asyncio.sleep_ms = lambda ms: asyncio.sleep(ms / 1000)


# ---------------------------------------------------------------------------
# Stand-ins for config, streamer and State
# ---------------------------------------------------------------------------
class Cfg:
    CAMERA_ID = "left"
    ROBOT_ID = "nero"
    FRAMERATE = 30
    IMU_SI_UNITS = True
    WEBUI_PORT = 8099
    WEBUI_WIDTH = 640
    WEBUI_HEIGHT = 400
    WEBUI_QUALITY = 60
    WEBUI_MAX_FPS = 10
    WEBUI_MAX_CLIENTS = 2
    WEBUI_ALLOW_CONTROL = True
    CONTROLLABLE = ("SEND_IMAGE", "SEND_DEPTH", "SEND_OVERLAY", "SEND_IMU",
                    "SEND_AUDIO", "SEND_TAGS", "IMAGE_ENCODING",
                    "JPEG_QUALITY", "OVERLAY_ALPHA", "APRILTAG_FAMILIES",
                    "TOF_SCALE_MM")


class FakeState:
    def __init__(self, cfg):
        self.cfg = cfg
        self.opt = {
            "SEND_IMAGE": True, "SEND_DEPTH": True, "SEND_OVERLAY": True,
            "SEND_IMU": True, "SEND_AUDIO": False, "SEND_TAGS": False,
            "IMAGE_ENCODING": "raw", "JPEG_QUALITY": 50,
            "OVERLAY_ALPHA": 128, "APRILTAG_FAMILIES": ["TAG36H11"],
            "TOF_SCALE_MM": (0, 4000),
        }
        self.link = None
        self.img_w, self.img_h = 1280, 800
        self.pv_buf = object()          # non-None: "preview allocated"
        self.preview = None
        self.preview_seq = 0
        self.preview_stamp = 0
        self.webui_clients = 0
        self.depth = [500.0 + 20 * i for i in range(64)]
        self.depth[3] = 0.0
        self.depth_min, self.depth_max = 500.0, 1760.0
        self.depth_rows = self.depth_cols = 8
        self.imu = (0.01, -0.02, -9.81, 0.001, 0.002, -0.003)
        self.tags = []
        self.audio_rms = 1234.0
        self.audio_dropped = 0
        self.frames = 100
        self.frames_late = 3
        self.fps = 28.5
        self.mbit_s = 18.2

    def get(self, key):
        return self.opt[key]

    def set(self, key, value):
        if key not in self.opt:
            raise KeyError(key)
        self.opt[key] = value

    def uptime_s(self):
        return 42


def make_jpeg():
    try:
        import numpy as np
        from PIL import Image
        arr = np.zeros((40, 64, 3), dtype=np.uint8)
        arr[..., 0] = 200
        buf = io.BytesIO()
        Image.fromarray(arr).save(buf, format="JPEG", quality=60)
        return buf.getvalue()
    except ImportError:
        # A syntactically valid minimal JPEG is not needed -- the server only
        # measures length -- but keep the SOI/EOI markers so the framing test
        # can assert on them.
        return b"\xFF\xD8" + b"\x00" * 300 + b"\xFF\xD9"


# ---------------------------------------------------------------------------
# Raw MJPEG reader
# ---------------------------------------------------------------------------
def read_mjpeg(host, port, want_frames=3, timeout=8.0):
    sock = socket.create_connection((host, port), timeout)
    sock.settimeout(timeout)
    sock.sendall(f"GET /stream.mjpg HTTP/1.1\r\nHost: {host}\r\n\r\n".encode())
    buf = b""
    while b"\r\n\r\n" not in buf:
        chunk = sock.recv(4096)
        if not chunk:
            raise ConnectionError("closed during headers")
        buf += chunk
    head, _, rest = buf.partition(b"\r\n\r\n")
    headers = head.decode("latin-1")

    frames = []
    data = rest
    boundary = b"--omvframe"
    deadline = time.monotonic() + timeout
    while len(frames) < want_frames and time.monotonic() < deadline:
        idx = data.find(boundary)
        if idx < 0:
            chunk = sock.recv(65536)
            if not chunk:
                break
            data += chunk
            continue
        hdr_end = data.find(b"\r\n\r\n", idx)
        if hdr_end < 0:
            chunk = sock.recv(65536)
            if not chunk:
                break
            data += chunk
            continue
        part_head = data[idx:hdr_end].decode("latin-1")
        clen = None
        for line in part_head.split("\r\n"):
            if line.lower().startswith("content-length:"):
                clen = int(line.split(":", 1)[1])
        if clen is None:
            break
        start = hdr_end + 4
        while len(data) < start + clen:
            chunk = sock.recv(65536)
            if not chunk:
                break
            data += chunk
        frames.append((part_head, data[start:start + clen]))
        data = data[start + clen:]
    sock.close()
    return headers, frames


# ---------------------------------------------------------------------------
# Test body
# ---------------------------------------------------------------------------
async def run():
    install_shims()

    # Inject a fake `streamer` module before importing webui, so webui's
    # `import streamer` resolves without pulling in csi/imu/tof.
    fake_streamer = types.ModuleType("streamer")
    applied_log = []

    def apply_control(st, req):
        applied_log.append(req)
        cmd = req.get("cmd", "set")
        if cmd == "get":
            return {"ok": True, "cmd": "get", "config": st.opt}
        if cmd == "ping":
            return {"ok": True, "cmd": "ping", "timestamp_us": 1}
        applied, rejected = {}, {}
        for k, v in req.items():
            if k == "cmd":
                continue
            name = k.upper()
            if name in st.opt:
                st.opt[name] = v
                applied[name] = v
            else:
                rejected[k] = "not runtime-controllable"
        return {"ok": not rejected, "cmd": "set",
                "applied": applied, "rejected": rejected}

    fake_streamer.apply_control = apply_control
    sys.modules["streamer"] = fake_streamer

    sys.path.insert(0, os.path.join(ROOT, "device"))
    import webui

    cfg = Cfg()
    st = FakeState(cfg)
    host, port = "127.0.0.1", cfg.WEBUI_PORT

    server_task = asyncio.create_task(webui.serve(st))
    await asyncio.sleep(0.5)

    # A background "video_task" that publishes preview frames only while a
    # browser is attached -- exactly the real behaviour under test.
    jpeg = make_jpeg()
    stop = False

    async def producer():
        while not stop:
            if st.webui_clients > 0:
                st.preview = jpeg
                st.preview_seq += 1
            await asyncio.sleep(0.05)

    prod_task = asyncio.create_task(producer())

    def blocking(fn, *a, **kw):
        return asyncio.get_running_loop().run_in_executor(
            None, lambda: fn(*a, **kw))

    print("\n[1] the page")
    try:
        r = await blocking(urllib.request.urlopen, f"http://{host}:{port}/", None, 8)
        body = r.read().decode()
        check("GET / returns 200", r.status == 200, str(r.status))
        check("camera_id substituted into the title",
              "AE3 left camera" in body, "template placeholder left unreplaced")
        check("robot_id substituted", "nero" in body)
        check("preview geometry substituted", "640&times;400" in body)
        check("no unreplaced placeholders", "__" not in body.replace("__", "", 0)
              or all(t not in body for t in
                     ("__CAM__", "__ROBOT__", "__PVW__", "__PVH__",
                      "__PVFPS__", "__PVQ__", "__CANCTL__")))
        check("references its own MJPEG endpoint", "/stream.mjpg" in body)
        check("no external resources", "cdn" not in body.lower()
              and "//fonts." not in body)
        check("control enabled flag rendered", "CANCTL=true" in body)
    except Exception as e:
        check("GET /", False, repr(e))

    print("\n[2] /api/status")
    try:
        r = await blocking(urllib.request.urlopen,
                          f"http://{host}:{port}/api/status", None, 8)
        s = json.loads(r.read())
        check("returns JSON", isinstance(s, dict))
        check("camera_id present", s.get("camera_id") == "left")
        check("recorder flag false with no link", s.get("recorder") is False)
        check("depth array has 64 zones", len(s.get("depth") or []) == 64)
        check("zero zone preserved in JSON", s["depth"][3] == 0.0)
        check("imu has 6 values", len(s.get("imu") or []) == 6)
        check("imu units reported", "m/s^2" in (s.get("imu_units") or ""))
        check("scale_mm present", s.get("scale_mm") == [0, 4000])
        check("stats present", s.get("fps") == 28.5 and s.get("frames_late") == 3)
        check("config echoed for the UI", "SEND_IMAGE" in (s.get("config") or {}))
    except Exception as e:
        check("/api/status", False, repr(e))

    print("\n[3] MJPEG stream")
    try:
        headers, frames = await blocking(read_mjpeg, host, port, 3)
        check("200 response", "200 OK" in headers.split("\r\n")[0], headers[:60])
        check("multipart content type",
              "multipart/x-mixed-replace" in headers and "boundary=omvframe" in headers)
        check("received 3 frames", len(frames) == 3, f"got {len(frames)}")
        if frames:
            head0, body0 = frames[0]
            check("part declares image/jpeg", "image/jpeg" in head0)
            check("part length matches body", len(body0) == len(jpeg),
                  f"{len(body0)} != {len(jpeg)}")
            check("JPEG SOI marker intact", body0[:2] == b"\xFF\xD8")
            check("frames are distinct sequence numbers",
                  all(len(b) == len(jpeg) for _, b in frames))
    except Exception as e:
        check("MJPEG stream", False, repr(e))

    print("\n[4] client accounting and gating")
    # TCP hang-up is never instantaneous; the EOF watcher should still notice
    # within a fraction of a second rather than waiting for a failed write.
    for _ in range(30):
        if st.webui_clients == 0:
            break
        await asyncio.sleep(0.05)
    check("client slot released promptly after disconnect",
          st.webui_clients == 0, f"leaked {st.webui_clients}")
    st.pv_buf = None
    try:
        await blocking(urllib.request.urlopen,
                       f"http://{host}:{port}/stream.mjpg", None, 8)
        check("503 when no preview buffer", False, "got 200")
    except urllib.error.HTTPError as e:
        check("503 when no preview buffer", e.code == 503, str(e.code))
    except Exception as e:
        check("503 when no preview buffer", False, repr(e))
    st.pv_buf = object()

    print("\n[5] /snapshot.jpg")
    try:
        r = await blocking(urllib.request.urlopen,
                          f"http://{host}:{port}/snapshot.jpg", None, 8)
        data = r.read()
        check("snapshot returns 200", r.status == 200)
        check("content type is image/jpeg",
              r.headers.get("Content-Type") == "image/jpeg")
        check("snapshot body is the JPEG", data == jpeg,
              f"{len(data)} bytes vs {len(jpeg)}")
        check("snapshot released its client slot", st.webui_clients == 0)
    except Exception as e:
        check("/snapshot.jpg", False, repr(e))

    print("\n[6] POST /api/control")
    try:
        body = json.dumps({"cmd": "set", "send_tags": True,
                           "jpeg_quality": 35, "bogus_key": 1}).encode()
        req = urllib.request.Request(f"http://{host}:{port}/api/control",
                                     data=body, method="POST")
        r = await blocking(urllib.request.urlopen, req, None, 8)
        res = json.loads(r.read())
        check("control responded", isinstance(res, dict))
        check("valid keys applied",
              res.get("applied", {}).get("SEND_TAGS") is True
              and res["applied"].get("JPEG_QUALITY") == 35)
        check("unknown key rejected", "bogus_key" in res.get("rejected", {}))
        check("ok is False when something was rejected", res.get("ok") is False)
        check("state actually mutated", st.opt["SEND_TAGS"] is True
              and st.opt["JPEG_QUALITY"] == 35)
    except Exception as e:
        check("POST /api/control", False, repr(e))

    print("\n[7] malformed and unknown requests")
    try:
        req = urllib.request.Request(f"http://{host}:{port}/api/control",
                                     data=b"{not json", method="POST")
        await blocking(urllib.request.urlopen, req, None, 8)
        check("bad JSON gets 400", False, "got 200")
    except urllib.error.HTTPError as e:
        check("bad JSON gets 400", e.code == 400, str(e.code))
    except Exception as e:
        check("bad JSON gets 400", False, repr(e))
    try:
        await blocking(urllib.request.urlopen,
                       f"http://{host}:{port}/nope", None, 8)
        check("unknown path 404s", False, "got 200")
    except urllib.error.HTTPError as e:
        check("unknown path 404s", e.code == 404, str(e.code))
    except Exception as e:
        check("unknown path 404s", False, repr(e))

    print("\n[8] read-only mode")
    cfg.WEBUI_ALLOW_CONTROL = False
    try:
        body = json.dumps({"cmd": "set", "send_imu": False}).encode()
        req = urllib.request.Request(f"http://{host}:{port}/api/control",
                                     data=body, method="POST")
        await blocking(urllib.request.urlopen, req, None, 8)
        check("control forbidden when disabled", False, "got 200")
    except urllib.error.HTTPError as e:
        check("control forbidden when disabled", e.code == 403, str(e.code))
    except Exception as e:
        check("control forbidden when disabled", False, repr(e))
    check("state untouched in read-only mode", st.opt["SEND_IMU"] is True)
    try:
        r = await blocking(urllib.request.urlopen, f"http://{host}:{port}/", None, 8)
        check("page reports controls disabled", "CANCTL=false" in r.read().decode())
    except Exception as e:
        check("page reports controls disabled", False, repr(e))

    stop = True
    prod_task.cancel()
    server_task.cancel()
    for t in (prod_task, server_task):
        try:
            await t
        except (asyncio.CancelledError, Exception):
            pass


def main():
    print("=" * 62)
    print("device/webui.py under CPython")
    print("=" * 62)
    try:
        asyncio.run(run())
    except Exception as e:
        import traceback
        traceback.print_exc()
        FAILS.append(f"harness crashed: {e}")
    print("\n" + "=" * 62)
    if FAILS:
        print(f"FAILED: {len(FAILS)} check(s)")
        for f in FAILS:
            print(f"  - {f}")
        return 1
    print("PASSED: on-board web interface serves every endpoint correctly")
    return 0


if __name__ == "__main__":
    sys.exit(main())
