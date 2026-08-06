#!/usr/bin/env python3
"""Device simulator -- speaks the AE3 protocol on a PC.

Encodes with **device/protocol.py**, the same module the camera runs, so the
client stack (net.py, bridge_node.py, viewer_server.py, viewer.html) can be
exercised end to end without the hardware. Useful for testing the viewer, the
ROS bridge and the discovery path before the firmware is flashed, and for
reproducing wire-format bugs off-robot.

    py tools/fake_camera.py --camera-id left
    py tools/fake_camera.py --width 1280 --height 800 --encoding raw --fps 2

Then point the viewer at it:

    py -m openmv_ae3_bridge.viewer_server --host 127.0.0.1
"""

import argparse
import json
import math
import os
import socket
import struct
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "device"))

import protocol as P  # device/protocol.py -- the camera's own encoder

T0 = time.monotonic()


def now_us():
    return int((time.monotonic() - T0) * 1e6)


def log(*a):
    print("[fake]", *a, flush=True)


# ---------------------------------------------------------------------------
# Synthetic sensor data
# ---------------------------------------------------------------------------
def make_rgb565_frame(w, h, phase, byteswap=False):
    """A colour gradient with a moving vertical bar, so motion and orientation
    are both obvious in the viewer."""
    import numpy as np

    xs = np.linspace(0, 31, w, dtype=np.uint16)[None, :]
    ys = np.linspace(0, 63, h, dtype=np.uint16)[:, None]
    r = np.broadcast_to(xs, (h, w)).astype(np.uint16)
    g = np.broadcast_to(ys, (h, w)).astype(np.uint16)
    b = np.full((h, w), 8, dtype=np.uint16)

    bar = int(phase * w) % w
    width = max(4, w // 40)
    r[:, bar:bar + width] = 31
    g[:, bar:bar + width] = 63
    b[:, bar:bar + width] = 31

    px = (r << 11) | (g << 5) | b
    return px.astype("<u2" if byteswap else ">u2").tobytes()


def make_gray_frame(w, h, phase):
    import numpy as np
    xs = np.linspace(0, 255, w, dtype=np.uint8)[None, :]
    img = np.broadcast_to(xs, (h, w)).copy()
    bar = int(phase * w) % w
    img[:, bar:bar + max(4, w // 40)] = 255
    return img.tobytes()


def make_jpeg_frame(w, h, phase, quality):
    """Minimal JPEG encoder path. Uses Pillow if present; otherwise falls back
    to raw so the simulator still runs."""
    try:
        import io

        import numpy as np
        from PIL import Image
    except ImportError:
        return None
    xs = np.linspace(0, 255, w, dtype=np.uint8)[None, :]
    ys = np.linspace(0, 255, h, dtype=np.uint8)[:, None]
    rgb = np.zeros((h, w, 3), dtype=np.uint8)
    rgb[..., 0] = np.broadcast_to(xs, (h, w))
    rgb[..., 1] = np.broadcast_to(ys, (h, w))
    bar = int(phase * w) % w
    rgb[:, bar:bar + max(4, w // 40)] = 255
    buf = io.BytesIO()
    Image.fromarray(rgb).save(buf, format="JPEG", quality=quality)
    return buf.getvalue()


def make_depth(t):
    """8x8 zones sweeping 200-3500 mm, with two dead zones."""
    cells = []
    for r in range(8):
        for c in range(8):
            d = 1800 + 1200 * math.sin(t * 0.8 + r * 0.4 + c * 0.25)
            cells.append(max(200.0, min(3500.0, d)))
    cells[0] = 0.0    # no return
    cells[63] = 0.0
    return cells


def make_imu(t):
    return (
        0.35 * math.sin(t * 2.1), 0.35 * math.cos(t * 1.7), -9.81 + 0.2 * math.sin(t * 3.3),
        0.20 * math.sin(t * 1.3), 0.20 * math.cos(t * 2.9), 0.10 * math.sin(t * 0.7),
    )


def make_audio(t, rate, n=512):
    """A 440 Hz tone with an amplitude sweep."""
    amp = 6000 * (0.4 + 0.6 * abs(math.sin(t * 0.4)))
    return struct.pack(
        f"<{n}h",
        *[int(amp * math.sin(2 * math.pi * 440 * (t + i / rate))) for i in range(n)],
    )


def make_tags(t, w, h):
    """One tag orbiting the frame centre, appearing every other second."""
    if int(t) % 2:
        return []
    cx = w / 2 + (w / 5) * math.cos(t * 0.9)
    cy = h / 2 + (h / 5) * math.sin(t * 0.9)
    s = min(w, h) / 12
    return [{
        "id": 7, "family": "TAG36H11",
        "cx": cx, "cy": cy,
        "rect": [int(cx - s), int(cy - s), int(2 * s), int(2 * s)],
        "corners": [[int(cx - s), int(cy - s)], [int(cx + s), int(cy - s)],
                    [int(cx + s), int(cy + s)], [int(cx - s), int(cy + s)]],
        "rotation": (t * 0.5) % (2 * math.pi),
        "decision_margin": 0.87, "hamming": 0, "goodness": 0.0,
        "translation_tagwidths": [0.2, -0.1, 8.0 + 2 * math.sin(t)],
        "rotation_rpy": [0.02, -0.05, (t * 0.5) % (2 * math.pi)],
    }]


# ---------------------------------------------------------------------------
# Connection handling
# ---------------------------------------------------------------------------
class Session:
    def __init__(self, sock, args):
        self.sock = sock
        self.args = args
        self.seq = {}
        self.lock = threading.Lock()
        self.alive = True
        self.tx = 0
        self.opt = {
            "SEND_IMAGE": True, "SEND_DEPTH": True, "SEND_OVERLAY": True,
            "SEND_DEPTH_IMAGE": False, "SEND_IMU": True,
            "SEND_AUDIO": args.audio, "SEND_TAGS": args.tags,
            "IMAGE_ENCODING": args.encoding, "JPEG_QUALITY": args.quality,
            "OVERLAY_ALPHA": 128, "TOF_SCALE_MM": [0, 4000],
            "APRILTAG_FAMILIES": ["TAG36H11"], "APRILTAG_SIZE_M": 0.035,
            "APRILTAG_EVERY_N": 2, "IMU_RATE_HZ": 30, "FRAMERATE": args.fps,
            "RGB565_BYTESWAP": args.byteswap,
        }

    def send(self, msg_type, parts, flags=0, ts=None):
        if not self.alive:
            return
        payload = b"".join(parts)
        with self.lock:
            n = self.seq.get(msg_type, 0)
            self.seq[msg_type] = n + 1
            hdr = P.pack_header(msg_type, n, now_us() if ts is None else ts,
                                len(payload), flags)
            try:
                self.sock.sendall(hdr + payload)
                self.tx += len(hdr) + len(payload)
            except OSError:
                self.alive = False

    def send_json(self, msg_type, obj):
        self.send(msg_type, (json.dumps(obj).encode(),))


def hello(sess, args):
    sess.send_json(P.MSG_HELLO, {
        "proto": "omv-ae3", "version": P.PROTO_VERSION,
        "camera_id": args.camera_id, "robot_id": args.robot_id,
        "image": {"width": args.width, "height": args.height,
                  "pixformat": "rgb565" if args.pixformat == "RGB565" else "grayscale",
                  "encoding": args.encoding, "framerate": args.fps,
                  "rgb565_byteswap": args.byteswap},
        "overlay": {"width": args.width // 2, "height": args.height // 2},
        "depth": {"rows": 8, "cols": 8, "rate_hz": 15, "units": "mm",
                  "scale_mm": [0, 4000]},
        "imu": {"rate_hz": 30, "units": "m/s^2,rad/s"},
        "audio": {"sample_rate": 16000, "channels": 1, "bits": 16},
        "device_timestamp_us": now_us(),
        "config": sess.opt,
        "simulated": True,
    })


def control_reader(sess):
    buf = bytearray()
    sess.sock.settimeout(0.5)
    while sess.alive:
        try:
            chunk = sess.sock.recv(4096)
        except socket.timeout:
            continue
        except OSError:
            break
        if not chunk:
            break
        buf.extend(chunk)
        while len(buf) >= P.HDR_LEN:
            try:
                mt, _fl, _sq, _ts, plen = P.unpack_header(bytes(buf[:P.HDR_LEN]))
            except ValueError as e:
                log("bad control header:", e)
                sess.alive = False
                return
            if len(buf) < P.HDR_LEN + plen:
                break
            payload = bytes(buf[P.HDR_LEN:P.HDR_LEN + plen])
            del buf[:P.HDR_LEN + plen]
            if mt != P.MSG_CONTROL:
                continue
            try:
                req = json.loads(payload)
            except ValueError:
                continue
            handle_control(sess, req)
    sess.alive = False


def handle_control(sess, req):
    cmd = req.get("cmd", "set")
    if cmd == "ping":
        sess.send_json(P.MSG_ACK, {"ok": True, "cmd": "ping",
                                   "timestamp_us": now_us()})
        return
    if cmd == "get":
        sess.send_json(P.MSG_ACK, {"ok": True, "cmd": "get", "config": sess.opt})
        return
    applied, rejected = {}, {}
    for key, value in req.items():
        if key == "cmd":
            continue
        name = key.upper()
        if name in sess.opt:
            sess.opt[name] = value
            applied[name] = value
        else:
            rejected[key] = "not runtime-controllable"
    log("control:", applied, "rejected:", rejected)
    sess.send_json(P.MSG_ACK, {"ok": not rejected, "cmd": "set",
                               "applied": applied, "rejected": rejected})


def serve(sess, args):
    threading.Thread(target=control_reader, args=(sess,), daemon=True).start()
    hello(sess, args)

    w, h = args.width, args.height
    ow, oh = w // 2, h // 2
    wire_fmt = P.PIX_RGB565 if args.pixformat == "RGB565" else P.PIX_GRAYSCALE

    t_img = t_imu = t_tof = t_aud = t_stat = time.monotonic()
    frame = 0
    last_tag_frame = -1
    frames_window = 0
    tx_window = sess.tx

    while sess.alive:
        now = time.monotonic()
        t = now - T0

        # -- image ---------------------------------------------------------
        if sess.opt["SEND_IMAGE"] and now - t_img >= 1.0 / max(0.1, args.fps):
            t_img = now
            frame += 1
            frames_window += 1
            phase = t * 0.15
            swap = bool(sess.opt["RGB565_BYTESWAP"])
            flags = P.FLAG_BYTESWAPPED if swap else 0
            if sess.opt["IMAGE_ENCODING"] == "jpeg":
                jpg = make_jpeg_frame(w, h, phase, sess.opt["JPEG_QUALITY"])
                if jpg is not None:
                    sub = P.pack_image_header(w, h, P.PIX_JPEG,
                                              sess.opt["JPEG_QUALITY"])
                    sess.send(P.MSG_IMAGE, (sub, jpg))
                else:
                    log("Pillow not installed -- falling back to raw")
                    sess.opt["IMAGE_ENCODING"] = "raw"
            if sess.opt["IMAGE_ENCODING"] != "jpeg":
                if wire_fmt == P.PIX_RGB565:
                    pixels = make_rgb565_frame(w, h, phase, swap)
                else:
                    pixels = make_gray_frame(w, h, phase)
                sub = P.pack_image_header(w, h, wire_fmt, 0, flags)
                sess.send(P.MSG_IMAGE, (sub, pixels), flags=flags)

            if sess.opt["SEND_OVERLAY"] and frame % 2 == 0:
                if wire_fmt == P.PIX_RGB565:
                    ov = make_rgb565_frame(ow, oh, phase, swap)
                    sub = P.pack_image_header(ow, oh, P.PIX_RGB565, 0, flags)
                    sess.send(P.MSG_OVERLAY, (sub, ov), flags=flags)

        # -- depth ---------------------------------------------------------
        if sess.opt["SEND_DEPTH"] and now - t_tof >= 1 / 15:
            t_tof = now
            cells = make_depth(t)
            valid = [c for c in cells if c > 0]
            sub = P.pack_depth_header(8, 8, min(valid), max(valid))
            sess.send(P.MSG_DEPTH, (sub, struct.pack("<64f", *cells)))

        # -- imu -----------------------------------------------------------
        rate = max(1, sess.opt["IMU_RATE_HZ"])
        if sess.opt["SEND_IMU"] and now - t_imu >= 1.0 / rate:
            t_imu = now
            sess.send(P.MSG_IMU, (struct.pack("<6f", *make_imu(t)),),
                      flags=P.FLAG_SI_UNITS)

        # -- audio ---------------------------------------------------------
        if sess.opt["SEND_AUDIO"] and now - t_aud >= 512 / 16000:
            t_aud = now
            sub = P.pack_audio_header(16000, 1, 16)
            sess.send(P.MSG_AUDIO, (sub, make_audio(t, 16000)))

        # -- tags ----------------------------------------------------------
        # Keyed off the frame counter *and* the last frame we reported on, so
        # this fires once per Nth image rather than once per loop iteration.
        if (sess.opt["SEND_TAGS"] and frame != last_tag_frame
                and frame % max(1, sess.opt["APRILTAG_EVERY_N"]) == 0):
            last_tag_frame = frame
            tags = make_tags(t, w, h)
            sess.send_json(P.MSG_TAGS, {
                "frame": frame, "timestamp_us": now_us(),
                "width": w, "height": h,
                "tag_size_m": sess.opt["APRILTAG_SIZE_M"], "tags": tags,
            })

        # -- stats ---------------------------------------------------------
        if now - t_stat >= 1.0:
            dt = now - t_stat
            t_stat = now
            mbit = (sess.tx - tx_window) * 8 / dt / 1e6
            tx_window = sess.tx
            sess.send_json(P.MSG_STATS, {
                "fps": round(frames_window / dt, 2),
                "target_fps": args.fps,
                "mbit_s": round(mbit, 2),
                "frames_total": frame, "frames_late": 0, "audio_dropped": 0,
                "mem_free": 9_000_000, "simulated": True,
                "counts": {P.MSG_NAMES.get(k, k): v for k, v in sess.seq.items()},
            })
            log(f"{frames_window / dt:.1f} fps  {mbit:.2f} Mbit/s")
            frames_window = 0

        time.sleep(0.001)


def beacon_thread(args, stop):
    payload = json.dumps({
        "proto": "omv-ae3", "version": P.PROTO_VERSION,
        "camera_id": args.camera_id, "robot_id": args.robot_id,
        "ip": "127.0.0.1", "port": args.port,
    }).encode()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    while not stop.is_set():
        for dest in (("255.255.255.255", args.discovery_port),
                     ("127.0.0.1", args.discovery_port)):
            try:
                sock.sendto(payload, dest)
            except OSError:
                pass
        stop.wait(1.0)


def main(argv=None):
    ap = argparse.ArgumentParser(description="OpenMV AE3 device simulator.")
    ap.add_argument("--camera-id", default="left", choices=["left", "right"])
    ap.add_argument("--robot-id", default="nero-sim")
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8081)
    ap.add_argument("--discovery-port", type=int, default=8079)
    ap.add_argument("--no-beacon", action="store_true")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=400)
    ap.add_argument("--pixformat", default="RGB565",
                    choices=["RGB565", "GRAYSCALE"])
    ap.add_argument("--encoding", default="raw", choices=["raw", "jpeg"])
    ap.add_argument("--quality", type=int, default=50)
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--byteswap", action="store_true")
    ap.add_argument("--tags", action="store_true")
    ap.add_argument("--audio", action="store_true")
    ap.add_argument("--once", action="store_true",
                    help="exit after the first client disconnects")
    args = ap.parse_args(argv)

    stop = threading.Event()
    if not args.no_beacon:
        threading.Thread(target=beacon_thread, args=(args, stop),
                         daemon=True).start()
        log(f"broadcasting discovery beacons on UDP {args.discovery_port}")

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.bind, args.port))
    srv.listen(1)
    log(f"listening on {args.bind}:{args.port} as camera_id={args.camera_id}")
    log(f"image {args.width}x{args.height} {args.pixformat} "
        f"{args.encoding} @ {args.fps} fps")

    try:
        while True:
            sock, addr = srv.accept()
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            log("client connected from", addr)
            sess = Session(sock, args)
            try:
                serve(sess, args)
            except (OSError, KeyboardInterrupt) as e:
                log("session ended:", e)
            finally:
                sess.alive = False
                try:
                    sock.close()
                except OSError:
                    pass
                log("client disconnected, sent", sess.tx, "bytes")
            if args.once:
                break
    except KeyboardInterrupt:
        log("stopped")
    finally:
        stop.set()
        srv.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
