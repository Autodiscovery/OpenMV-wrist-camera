#!/usr/bin/env python3
"""Run the real device/streamer.py under CPython against mocked hardware.

This is the integration test for the device code. It imports the *actual*
streamer, State, Link and protocol modules the camera runs, substituting only
the hardware drivers (csi / image / imu / tof / audio / network) and the
MicroPython-only builtins. Then it connects with the real client
(openmv_ae3_bridge.net) and verifies the whole path.

What this proves:
  * capture runs with no recorder attached (the web UI depends on it)
  * a recorder can attach, receive every stream, and detach cleanly
  * a second recorder is refused rather than doubling the bandwidth
  * control messages mutate state and are acknowledged
  * IMU cadence is held while a large frame is in flight
  * the web UI and the recorder coexist

What it cannot prove: real sensor behaviour, real Wi-Fi throughput, and whether
the OpenMV driver APIs behave as documented. Those need the hardware.

    py tools/test_streamer.py
"""

import asyncio
import io
import json
import os
import struct
import sys
import threading
import time
import types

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
# MicroPython builtins the device code assumes
# ---------------------------------------------------------------------------
def install_builtins():
    import gc
    gc.mem_free = lambda: 9_123_456
    gc.collect = getattr(gc, "collect", lambda: None)
    time.ticks_ms = lambda: int(time.monotonic() * 1000)
    time.ticks_us = lambda: int(time.monotonic() * 1e6)
    time.ticks_add = lambda t, d: t + d
    time.ticks_diff = lambda a, b: a - b
    time.sleep_ms = lambda ms: time.sleep(ms / 1000)
    asyncio.sleep_ms = lambda ms: asyncio.sleep(ms / 1000)


# ---------------------------------------------------------------------------
# Mock hardware
# ---------------------------------------------------------------------------
BPP = {"rgb565": 2, "grayscale": 1, "bayer": 1}


class FakeImage:
    def __init__(self, w, h, fmt):
        self._w, self._h, self._fmt = w, h, fmt
        self._buf = bytearray(w * h * BPP.get(fmt, 2))
        # Make the content non-trivial so a size/short-read bug shows up.
        for i in range(0, len(self._buf), 997):
            self._buf[i] = (i // 997) & 0xFF

    def width(self):
        return self._w

    def height(self):
        return self._h

    def format(self):
        return self._fmt

    def bytearray(self):
        return self._buf

    def size(self):
        return len(self._buf)

    def draw_image(self, *a, **kw):
        return self

    # Matches the real v5.0.0 board: the documented scalar `scale=` is
    # rejected with "object 'int' isn't a tuple or list". Only the tuple form
    # (or omitting scale) works.
    strict_draw_string = False
    draw_string_calls = [0]

    def draw_string(self, *a, **kw):
        FakeImage.draw_string_calls[0] += 1
        if FakeImage.strict_draw_string:
            scale = kw.get("scale")
            if isinstance(scale, int):
                raise TypeError("object 'int' isn't a tuple or list")
        return self

    def draw_line(self, *a, **kw):
        return self

    def draw_rectangle(self, *a, **kw):
        return self

    def set(self, *a, **kw):
        return self

    def to_jpeg(self, quality=90, copy=False, **kw):
        out = FakeImage(self._w, self._h, "jpeg")
        # Plausible JPEG size so the bandwidth numbers in the report are sane.
        body = bytes((i * 7) & 0xFF for i in range(self._w * self._h // 24))
        out._buf = bytearray(b"\xFF\xD8\xFF\xE0" + body + b"\xFF\xD9")
        return out

    def find_apriltags(self, **kw):
        return [FakeTag()]


class FakeTag:
    id = 7
    name = "TAG36H11"
    cxf = 111.5
    cyf = 77.25
    x, y, w, h = 100, 66, 24, 24
    corners = ((100, 66), (124, 66), (124, 90), (100, 90))
    rotation = 0.15
    decision_margin = 0.83
    hamming = 0
    goodness = 0.0
    x_translation = 0.2
    y_translation = -0.1
    z_translation = 8.4
    x_rotation = 0.01
    y_rotation = -0.02
    z_rotation = 0.15


def make_image_module():
    m = types.ModuleType("image")
    m.Image = FakeImage
    m.RGB565, m.GRAYSCALE, m.BAYER, m.JPEG = "rgb565", "grayscale", "bayer", "jpeg"
    m.BILINEAR, m.BICUBIC, m.AREA, m.NEAREST = 1, 2, 4, 0
    m.PALETTE_DEPTH, m.PALETTE_RAINBOW, m.PALETTE_IRONBOW = 1, 2, 3
    for i, fam in enumerate(("TAG16H5", "TAG25H9", "TAG36H10", "TAG36H11",
                             "TAGCIRCLE21H7", "TAGCIRCLE49H12",
                             "TAGCUSTOM48H12", "TAGSTANDARD41H12",
                             "TAGSTANDARD52H13")):
        setattr(m, fam, 1 << i)
    return m


class FakeCSI:
    def __init__(self, cid=-1, delays=True, fflush=True, stream=None):
        self._fmt = "rgb565"
        self._w, self._h = 320, 200
        self._fps = 30
        self._t_next = time.monotonic()
        self.snapshots = 0
        self.fflush = fflush
        self._poisoned = False

    def reset(self, hard=True):
        # Deliberately does NOT clear _poisoned -- matching the board, where
        # reset() is not enough to recover a wrecked frame-buffer pool.
        pass

    def pixformat(self, fmt=None):
        if fmt is not None:
            self._fmt = fmt
        return self._fmt

    def framesize(self, size=None):
        if isinstance(size, tuple):
            if self.reject_tuple_framesize:
                raise RuntimeError("Sensor control failed.")
            self._w, self._h = size
        elif isinstance(size, str):
            # Named constant: the mock encodes these as "NAME:WxH".
            _name, _, dims = size.partition(":")
            w, _, h = dims.partition("x")
            self._w, self._h = int(w), int(h)
        return (self._w, self._h)

    def framerate(self, rate=None):
        self._guard("framerate")
        if rate is not None:
            self._fps = rate
        return self._fps

    def framebuffers(self, n=None):
        self._guard("framebuffers")
        if n is not None and self.max_buffer_bytes is not None:
            bpp = 2 if self._fmt == "rgb565" else 1
            if self._w * self._h * bpp * n > self.max_buffer_bytes:
                # Real behaviour: the allocation fails AND wrecks the pool.
                self._poisoned = True
                raise RuntimeError("Sensor control failed.")
        return n or 2

    def width(self):
        return self._w

    def height(self):
        return self._h

    def readable(self):
        return time.monotonic() >= self._t_next

    def snapshot(self, time_=None, **kw):
        # `time=` is a keyword in the real API; accept and ignore it.
        # A mode can configure cleanly and still fail here: the AE3 raises
        # "Frame buffer error." when the frame-buffer pool cannot hold the
        # configured frame. max_frame_bytes emulates that ceiling.
        if self._poisoned:
            # Observed on the real board: once a framebuffers() allocation has
            # failed, the pool stays broken for this CSI object and every
            # snapshot fails regardless of size. Only a new CSI clears it.
            raise RuntimeError("Frame buffer error.")
        if self.max_frame_bytes is not None:
            need = self._w * self._h * (2 if self._fmt == "rgb565" else 1)
            if need > self.max_frame_bytes:
                raise RuntimeError("Frame buffer error.")
        self._t_next = time.monotonic() + 1.0 / max(1, self._fps)
        self.snapshots += 1
        return FakeImage(self._w, self._h, self._fmt)

    # -- fault injection, matching the real PAG7936 driver ------------------
    # OpenMV raises RuntimeError("Sensor control failed.") for unimplemented
    # controls. Subclasses below turn individual controls into that error so the
    # fallback paths are actually exercised.
    reject_tuple_framesize = False
    unsupported = ()
    max_frame_bytes = None    # ceiling for a single frame
    max_buffer_bytes = None   # ceiling for framebuffers(n) * frame size

    def _guard(self, name):
        if name in self.unsupported:
            raise RuntimeError("Sensor control failed.")

    def hmirror(self, v=None):
        return bool(v)

    def vflip(self, v=None):
        return bool(v)

    def transpose(self, v=None):
        return bool(v)

    def auto_exposure(self, enable, exposure_us=-1):
        self._guard("auto_exposure")

    def auto_gain(self, enable, **kw):
        self._guard("auto_gain")

    def auto_whitebal(self, enable, **kw):
        self._guard("auto_whitebal")

    def ioctl(self, *a):
        return None


def make_csi_module():
    m = types.ModuleType("csi")

    def CSI(*a, **kw):
        inst = FakeCSI(*a, **kw)
        m.instances.append(inst)
        return inst

    m.instances = []
    m.CSI = CSI
    m.RGB565, m.GRAYSCALE, m.BAYER, m.JPEG = "rgb565", "grayscale", "bayer", "jpeg"
    # Named constants are opaque tokens in the real firmware, not tuples --
    # encode them as strings so a test cannot accidentally pass a constant off
    # as a tuple and hide the very bug this is guarding.
    #
    # Sizes measured on the real AE3, NOT the generic OpenMV doc values: the
    # driver maps the standard names onto the PAG7936's native 16:10 modes.
    m.HD = "HD:1280x800"        # docs say 1280x720
    m.VGA = "VGA:640x400"       # docs say 640x480
    m.QVGA = "QVGA:320x200"     # docs say 320x240
    m.QQVGA = "QQVGA:160x100"
    m.XGA = "XGA:1024x768"
    m.SVGA = "SVGA:800x600"
    m.QCIF = "QCIF:176x144"
    return m


def make_imu_module():
    m = types.ModuleType("imu")
    m.reads = [0]

    def acceleration_mg():
        m.reads[0] += 1
        t = time.monotonic()
        import math
        return (30.0 * math.sin(t), 20.0 * math.cos(t), -1000.0)

    def angular_rate_mdps():
        import math
        t = time.monotonic()
        return (100.0 * math.sin(t * 2), -50.0, 25.0 * math.cos(t))

    m.acceleration_mg = acceleration_mg
    m.angular_rate_mdps = angular_rate_mdps
    return m


def make_tof_module():
    m = types.ModuleType("tof")
    m.TOF_VL53LX = 1

    def read_depth(hmirror=False, vflip=False, transpose=False, timeout=100):
        import math
        t = time.monotonic()
        cells = [max(150.0, 1500 + 900 * math.sin(t + i * 0.2)) for i in range(64)]
        cells[0] = 0.0
        valid = [c for c in cells if c > 0]
        return cells, min(valid), max(valid)

    m.init = lambda type=-1: None
    m.reset = lambda: None
    m.deinit = lambda: None
    m.width = lambda: 8
    m.height = lambda: 8
    m.refresh = lambda: 15
    m.type = lambda: 1
    m.read_depth = read_depth
    m.draw_depth = lambda *a, **kw: None
    return m


def make_audio_module():
    m = types.ModuleType("audio")
    m.state = {"streaming": False, "cb": None, "thread": None, "stop": False}

    def init(channels=1, frequency=16000, gain_db=24, highpass=0.9883, **kw):
        m.state["channels"] = channels
        m.state["frequency"] = frequency

    def start_streaming(cb):
        m.state["streaming"] = True
        m.state["cb"] = cb
        m.state["stop"] = False

        def pump():
            import math
            n = 512
            while not m.state["stop"]:
                t = time.monotonic()
                buf = bytearray(n * 2)
                for i in range(n):
                    v = int(5000 * math.sin(2 * math.pi * 440 * (t + i / 16000)))
                    struct.pack_into("<h", buf, i * 2, v)
                try:
                    cb(buf)
                except Exception:
                    pass
                time.sleep(n / 16000)

        th = threading.Thread(target=pump, daemon=True)
        m.state["thread"] = th
        th.start()

    def stop_streaming():
        m.state["streaming"] = False
        m.state["stop"] = True

    m.init = init
    m.start_streaming = start_streaming
    m.stop_streaming = stop_streaming
    return m


def make_network_module():
    m = types.ModuleType("network")
    m.STA_IF = 0

    class WLAN:
        PM_NONE = 0

        def __init__(self, iface=0):
            self._active = False

        def active(self, v=None):
            if v is not None:
                self._active = v
            return self._active

        def isconnected(self):
            return True

        def connect(self, ssid, pwd):
            pass

        def config(self, **kw):
            if "pm" in kw:
                return None
            raise ValueError("unsupported")

        def ipconfig(self, what):
            return ("127.0.0.1", "255.255.255.0")

    m.WLAN = WLAN
    m.hostname = lambda n=None: n
    return m


def make_machine_module():
    m = types.ModuleType("machine")

    class LED:
        def __init__(self, name):
            self.name = name

        def on(self):
            pass

        def off(self):
            pass

    m.LED = LED
    return m


# ---------------------------------------------------------------------------
# Harness
# ---------------------------------------------------------------------------
TCP_PORT = 8181
WEB_PORT = 8182


def install_mocks():
    install_builtins()
    for name, mod in (("image", make_image_module()),
                      ("csi", make_csi_module()),
                      ("imu", make_imu_module()),
                      ("tof", make_tof_module()),
                      ("audio", make_audio_module()),
                      ("network", make_network_module()),
                      ("machine", make_machine_module())):
        sys.modules[name] = mod
    sys.path.insert(0, os.path.join(ROOT, "device"))


def load_config():
    import config
    # Small frames so the test runs fast; the wire path is identical.
    config.WIDTH, config.HEIGHT = 320, 200
    config.FRAMERATE = 20
    config.AE_SETTLE_MS = 0
    config.TCP_PORT = TCP_PORT
    config.WEBUI_PORT = WEB_PORT
    config.DISCOVERY_ENABLED = False
    config.STATS_INTERVAL_MS = 500
    config.VERBOSE = False
    config.SEND_TAGS = True
    config.SEND_AUDIO = True
    config.WEBUI_MAX_FPS = 20
    config.IDLE_FPS = 5
    return config


def run_device(config, ready, stop):
    import streamer

    async def go():
        task = asyncio.create_task(streamer.main(config))
        ready.set()
        while not stop.is_set():
            await asyncio.sleep(0.05)
        task.cancel()
        try:
            await task
        except (asyncio.CancelledError, Exception):
            pass

    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    try:
        loop.run_until_complete(go())
    except Exception as e:
        print(f"  device loop crashed: {e!r}")
        import traceback
        traceback.print_exc()
        FAILS.append("device loop crashed")
    finally:
        loop.close()


def test_camera_init_faults(config):
    """Regression cover for the real boot failure on the PAG7936.

    'RuntimeError: Sensor control failed.' out of cam.framesize((1280, 800))
    aborted the whole boot, because the fallback only caught ValueError/OSError/
    TypeError. Every optional sensor control can raise the same thing.
    """
    import csi as csi_mod
    import streamer as dev

    print("\n[0] camera_init survives an unsupported sensor control")

    class Cfg1280:
        PIXFORMAT = "RGB565"
        WIDTH, HEIGHT = 1280, 800
        FRAMERATE = 30
        FRAMEBUFFERS = 2
        IDE_PREVIEW = False
        AE_SETTLE_MS = 0
        LOCK_EXPOSURE = LOCK_GAIN = LOCK_WHITEBALANCE = True
        HMIRROR = VFLIP = TRANSPOSE = False

    # 1. The exact production case: driver rejects tuples, accepts csi.HD.
    csi_mod.instances.clear()
    FakeCSI.reject_tuple_framesize = True
    FakeCSI.unsupported = ()
    try:
        cam, wire, w, h = dev.camera_init(Cfg1280)
        check("tuple rejected -> falls back to csi.HD", (w, h) == (1280, 800),
              f"got {w}x{h}")
    except Exception as e:
        check("tuple rejected -> falls back to csi.HD", False, repr(e))

    # 2. Every optional control unsupported: boot must still complete.
    csi_mod.instances.clear()
    FakeCSI.unsupported = ("framerate", "framebuffers", "auto_exposure",
                           "auto_gain", "auto_whitebal")
    try:
        cam, wire, w, h = dev.camera_init(Cfg1280)
        check("boots with every optional control unsupported",
              (w, h) == (1280, 800), f"got {w}x{h}")
    except Exception as e:
        check("boots with every optional control unsupported", False, repr(e))

    # 3. A size with no named constant still works via the tuple path, on a
    #    board whose driver accepts tuples.
    class CfgOdd(Cfg1280):
        WIDTH, HEIGHT = 480, 300

    csi_mod.instances.clear()
    FakeCSI.reject_tuple_framesize = False
    FakeCSI.unsupported = ()
    try:
        cam, wire, w, h = dev.camera_init(CfgOdd)
        check("unmapped size uses the tuple path", (w, h) == (480, 300),
              f"got {w}x{h}")
    except Exception as e:
        check("unmapped size uses the tuple path", False, repr(e))

    # 3b. The AE3 constant mapping: 320x200 must resolve via csi.QVGA, not a
    #     tuple, because this driver rejects tuples entirely.
    class Cfg320(Cfg1280):
        WIDTH, HEIGHT = 320, 200

    csi_mod.instances.clear()
    FakeCSI.reject_tuple_framesize = True
    try:
        cam, wire, w, h = dev.camera_init(Cfg320)
        check("320x200 resolves through csi.QVGA on a tuple-hostile driver",
              (w, h) == (320, 200), f"got {w}x{h}")
    except Exception as e:
        check("320x200 resolves through csi.QVGA on a tuple-hostile driver",
              False, repr(e))

    # 4. The observed AE3 failure: 1280x800 RGB565 configures fine but
    #    snapshot() raises "Frame buffer error." because the pool is too small.
    #    The ladder must find something that actually captures.
    #    1280x800 mono (1.0 MB) fits under this ceiling; RGB565 (2.0 MB) does
    #    not. The ladder should keep the geometry and drop colour first.
    csi_mod.instances.clear()
    FakeCSI.reject_tuple_framesize = True
    FakeCSI.unsupported = ("framebuffers",)
    FakeCSI.max_frame_bytes = 1_100_000
    try:
        cam, wire, w, h = dev.camera_init(Cfg1280)
        need = w * h * (2 if wire == 2 else 1)
        check("frame-buffer limit -> ladder finds a capturable mode",
              need <= FakeCSI.max_frame_bytes and w > 0,
              f"settled on {w}x{h} needing {need} bytes")
        check("a real frame can be captured in the chosen mode",
              cam.snapshot() is not None)
        check("keeps geometry, drops colour first",
              (w, h) == (1280, 800) and wire == 1,
              f"got {w}x{h} wire_fmt={wire}")
    except Exception as e:
        check("frame-buffer limit -> ladder finds a capturable mode",
              False, repr(e))

    # 5. Tighter ceiling: even full-size mono will not fit, so resolution has
    #    to go too. Colour is preferred again once the geometry is changing.
    csi_mod.instances.clear()
    FakeCSI.max_frame_bytes = 700_000     # fits 640x480 RGB565 (614 KB)
    try:
        cam, wire, w, h = dev.camera_init(Cfg1280)
        need = w * h * (2 if wire == 2 else 1)
        check("drops resolution when mono at full size still will not fit",
              need <= FakeCSI.max_frame_bytes and (w, h) != (1280, 800),
              f"got {w}x{h} needing {need} bytes")
    except Exception as e:
        check("drops resolution when mono at full size still will not fit",
              False, repr(e))

    # 6. Nothing captures at all: fail with an actionable message.
    csi_mod.instances.clear()
    FakeCSI.max_frame_bytes = 1
    try:
        dev.camera_init(Cfg1280)
        check("gives up cleanly when nothing captures", False,
              "camera_init returned instead of raising")
    except RuntimeError as e:
        check("gives up cleanly when nothing captures",
              "sensor_probe" in str(e), str(e)[:70])
    except Exception as e:
        check("gives up cleanly when nothing captures", False, repr(e))

    # 6b. The exact AE3 behaviour: framebuffers(2) fails at 1280x800 RGB565 AND
    #     wrecks the pool, so a shared CSI would then fail at every size. The
    #     fix is a fresh CSI per candidate; without it this cannot pass.
    csi_mod.instances.clear()
    FakeCSI.reject_tuple_framesize = True
    FakeCSI.unsupported = ()
    # 1280x800 cannot capture at all, and any framebuffers() call at that size
    # both fails and wrecks the pool -- so candidates 2 and 3 poison their CSI.
    # 640x400 RGB565 (512 KB) fits, but only reachable on an unpoisoned object.
    FakeCSI.max_frame_bytes = 700_000
    FakeCSI.max_buffer_bytes = 1_000_000

    class CfgTwoBuf(Cfg1280):
        FRAMEBUFFERS = 2

    try:
        cam, wire, w, h = dev.camera_init(CfgTwoBuf)
        check("a poisoned pool does not condemn later candidates",
              (w, h) == (640, 400), f"got {w}x{h}")
        check("chosen camera can really capture", cam.snapshot() is not None)
        check("recovered by rebuilding CSI, not reusing one",
              len(csi_mod.instances) > 1,
              f"only {len(csi_mod.instances)} CSI object(s) created")
    except Exception as e:
        check("a poisoned pool does not condemn later candidates",
              False, repr(e))
    FakeCSI.max_frame_bytes = None
    FakeCSI.max_buffer_bytes = None

    # 6c. Nothing captures until fflush is flipped to the documented default.
    csi_mod.instances.clear()
    FakeCSI.max_buffer_bytes = None

    class PickyCSI(FakeCSI):
        pass

    def _picky_snapshot(self, time_=None, **kw):
        if not self.fflush:
            raise RuntimeError("Frame buffer error.")
        return FakeCSI.snapshot(self, time_, **kw)

    PickyCSI.snapshot = _picky_snapshot
    real_ctor = csi_mod.CSI

    def picky_ctor(*a, **kw):
        inst = PickyCSI(*a, **kw)
        csi_mod.instances.append(inst)
        return inst

    csi_mod.CSI = picky_ctor

    class CfgNoPreview(Cfg1280):
        IDE_PREVIEW = False

    try:
        cam, wire, w, h = dev.camera_init(CfgNoPreview)
        check("retries with fflush=True when nothing captures",
              cam.fflush is True and (w, h) == (1280, 800),
              f"fflush={getattr(cam, 'fflush', '?')} at {w}x{h}")
    except Exception as e:
        check("retries with fflush=True when nothing captures", False, repr(e))
    finally:
        csi_mod.CSI = real_ctor

    # 7. ALLOW_SENSOR_FALLBACK=False means exactly that.
    class CfgStrict(Cfg1280):
        ALLOW_SENSOR_FALLBACK = False

    csi_mod.instances.clear()
    FakeCSI.max_frame_bytes = 700_000
    try:
        dev.camera_init(CfgStrict)
        check("strict mode does not silently downgrade", False,
              "fell back despite ALLOW_SENSOR_FALLBACK=False")
    except RuntimeError:
        check("strict mode does not silently downgrade", True)
    except Exception as e:
        check("strict mode does not silently downgrade", False, repr(e))

    FakeCSI.reject_tuple_framesize = False
    FakeCSI.unsupported = ()
    FakeCSI.max_frame_bytes = None
    csi_mod.instances.clear()


def test_drawing_faults():
    """A drawing call must never be able to kill the video stream.

    Regression cover for 'TypeError: object int isn't a tuple or list' out of
    draw_string(), which took down the whole streamer.
    """
    import image as image_mod
    import streamer as dev

    print("\n[0b] overlay drawing tolerates firmware signature differences")

    class St:
        cfg = type("C", (), {"OVERLAY_LABELS": True,
                             "TOF_SCALE_MM": (0, 4000)})()
        depth = [500.0 + 10 * i for i in range(64)]
        depth[7] = 0.0
        depth_min, depth_max = 500.0, 1130.0
        depth_rows = depth_cols = 8
        tags = []

        @staticmethod
        def get(k):
            return {"TOF_SCALE_MM": (0, 4000), "OVERLAY_ALPHA": 128}[k]

    dst = FakeImage(640, 400, "rgb565")

    # The board's behaviour: scalar scale= raises.
    FakeImage.strict_draw_string = True
    dev._TEXT_FORM = -1
    FakeImage.draw_string_calls[0] = 0
    try:
        dev.draw_depth_grid(St, dst, 128)
        check("draw_depth_grid survives a rejected draw_string form", True)
        check("labels were still drawn via a working form",
              FakeImage.draw_string_calls[0] >= 64,
              f"only {FakeImage.draw_string_calls[0]} calls")
        check("the working form was cached", dev._TEXT_FORM is not None
              and dev._TEXT_FORM >= 0, f"form={dev._TEXT_FORM}")
    except Exception as e:
        check("draw_depth_grid survives a rejected draw_string form",
              False, repr(e))

    # Nothing works at all: labels retire, the grid itself still renders.
    original = FakeImage.draw_string

    def always_fail(self, *a, **kw):
        raise TypeError("object 'int' isn't a tuple or list")

    FakeImage.draw_string = always_fail
    dev._TEXT_FORM = -1
    try:
        dev.draw_depth_grid(St, dst, 128)
        check("labels retire cleanly when no form works",
              dev._TEXT_FORM is None, f"form={dev._TEXT_FORM}")
        dev.draw_depth_grid(St, dst, 128)   # must not raise on the second pass
        check("subsequent frames skip labels without retrying", True)
    except Exception as e:
        check("labels retire cleanly when no form works", False, repr(e))
    finally:
        FakeImage.draw_string = original
        FakeImage.strict_draw_string = False
        dev._TEXT_FORM = -1


def main():
    print("=" * 66)
    print("device/streamer.py + webui.py under CPython with mocked hardware")
    print("=" * 66)

    install_mocks()
    config = load_config()
    test_camera_init_faults(config)
    test_drawing_faults()

    sys.path.insert(0, os.path.join(ROOT, "client", "ros2_ws", "src",
                                    "openmv_ae3_bridge"))
    from openmv_ae3_bridge import net
    from openmv_ae3_bridge import protocol as P

    ready = threading.Event()
    stop = threading.Event()
    th = threading.Thread(target=run_device, args=(config, ready, stop),
                          daemon=True)
    th.start()
    if not ready.wait(15):
        print("  FAIL  device never started")
        return 1
    time.sleep(2.0)   # let capture spin up with no recorder attached

    import streamer as dev_streamer
    import csi as csi_mod

    print("\n[1] capture runs with no recorder attached")
    cam = csi_mod.instances[0] if csi_mod.instances else None
    check("camera was created", cam is not None)
    snaps_idle = cam.snapshots if cam else 0
    check("frames captured before any client connected", snaps_idle > 0,
          f"{snaps_idle} snapshots")
    time.sleep(1.0)
    snaps_idle2 = cam.snapshots
    idle_fps = snaps_idle2 - snaps_idle
    check("idle capture is throttled, not flat out",
          0 < idle_fps <= config.IDLE_FPS + 3,
          f"{idle_fps} fps while idle (IDLE_FPS={config.IDLE_FPS})")

    print("\n[2] on-board web interface responds with no recorder")
    import urllib.request
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{WEB_PORT}/api/status",
                                    timeout=8) as r:
            s = json.loads(r.read())
        check("/api/status served", isinstance(s, dict))
        check("reports no recorder", s.get("recorder") is False)
        check("depth array populated by the real depth_task",
              s.get("depth") and len(s["depth"]) == 64)
        check("IMU populated by the real imu_task",
              s.get("imu") and abs(s["imu"][2] + 9.81) < 0.5,
              f"imu={s.get('imu')}")
    except Exception as e:
        check("/api/status", False, repr(e))

    print("\n[3] recorder connects and receives every stream")
    counts = {}
    imu_dev_dt = []
    hello = None
    try:
        stream = net.MessageStream("127.0.0.1", TCP_PORT, connect_timeout=8,
                                   read_timeout=8)
        t_end = time.monotonic() + 5.0
        last_imu_ts = None
        for msg in stream:
            counts[msg.msg_type] = counts.get(msg.msg_type, 0) + 1
            if msg.msg_type == P.MSG_IMU:
                if last_imu_ts is not None:
                    imu_dev_dt.append((msg.header.timestamp_us - last_imu_ts) / 1000)
                last_imu_ts = msg.header.timestamp_us
            if time.monotonic() > t_end:
                break
        hello = stream.hello
        stream.close()
    except Exception as e:
        check("recorder session", False, repr(e))
        stream = None
    time.sleep(0.5)

    for mt, name in ((P.MSG_HELLO, "hello"), (P.MSG_IMAGE, "image"),
                     (P.MSG_DEPTH, "depth"), (P.MSG_IMU, "imu"),
                     (P.MSG_OVERLAY, "overlay"), (P.MSG_AUDIO, "audio"),
                     (P.MSG_TAGS, "tags"), (P.MSG_STATS, "stats")):
        check(f"received {name}", counts.get(mt, 0) > 0,
              f"count={counts.get(mt, 0)}")

    if hello:
        check("hello reports the configured resolution",
              hello["image"]["width"] == 320 and hello["image"]["height"] == 200,
              str(hello.get("image")))
        check("hello advertises the web UI", hello.get("webui") is not None)

    print("\n[4] IMU cadence held while large frames were in flight")
    if imu_dev_dt:
        imu_dev_dt.sort()
        median = imu_dev_dt[len(imu_dev_dt) // 2]
        worst = imu_dev_dt[-1]
        expected = 1000.0 / config.IMU_RATE_HZ
        print(f"        median {median:.1f} ms, worst {worst:.1f} ms, "
              f"target {expected:.1f} ms, n={len(imu_dev_dt)}")
        check("median IMU period within 25% of target",
              abs(median - expected) < expected * 0.25,
              f"{median:.1f} vs {expected:.1f}")
        check("no IMU gap beyond 4x target", worst < expected * 4,
              f"worst {worst:.1f} ms")
    else:
        check("IMU intervals measured", False, "no samples")

    print("\n[5] control channel")
    try:
        stream2 = net.MessageStream("127.0.0.1", TCP_PORT, connect_timeout=8,
                                    read_timeout=8)
        stream2.send_control({"cmd": "set", "send_audio": False,
                              "jpeg_quality": 33, "not_a_key": 5})
        ack = None
        t_end = time.monotonic() + 5.0
        for msg in stream2:
            if msg.msg_type == P.MSG_ACK:
                ack = P.decode_json(msg.payload)
                break
            if time.monotonic() > t_end:
                break
        check("ACK received", ack is not None)
        if ack:
            check("valid keys applied",
                  ack.get("applied", {}).get("JPEG_QUALITY") == 33,
                  str(ack))
            check("SEND_AUDIO turned off", ack["applied"].get("SEND_AUDIO") is False)
            check("unknown key rejected", "not_a_key" in ack.get("rejected", {}))
        stream2.close()
    except Exception as e:
        check("control channel", False, repr(e))

    print("\n[6] a second recorder is refused")
    try:
        a = net.MessageStream("127.0.0.1", TCP_PORT, connect_timeout=8,
                              read_timeout=6)
        a.read_message()   # HELLO
        refused = False
        try:
            b = net.MessageStream("127.0.0.1", TCP_PORT, connect_timeout=4,
                                  read_timeout=3)
            try:
                b.read_message()
            except (ConnectionError, OSError, TimeoutError):
                refused = True
            b.close()
        except (ConnectionError, OSError, TimeoutError):
            refused = True
        check("second recorder does not get a stream", refused,
              "both connections were served")
        a.close()
    except Exception as e:
        check("second recorder test", False, repr(e))

    print("\n[7] capture survives recorder disconnect")
    time.sleep(1.0)
    before = cam.snapshots
    time.sleep(1.0)
    check("still capturing after all recorders left",
          cam.snapshots > before, "capture stalled")

    print("\n[8] a recorder that stops reading is shed, not tolerated")
    # The failure mode this covers: recorder crashes or its host starts
    # swapping, the socket buffer fills, and an unbounded send loop wedges the
    # lock that capture, IMU and the web preview all sit behind.
    import socket as _sock
    dead = _sock.create_connection(("127.0.0.1", TCP_PORT), 8)
    dead.settimeout(5)
    dead.recv(4096)                       # take HELLO, then go silent
    time.sleep(1.0)
    mid = cam.snapshots
    stall_wait = config.SOCK_SEND_TIMEOUT_MS / 1000.0 + 4.0
    print(f"        holding the socket open without reading for "
          f"{stall_wait:.0f}s (send timeout is "
          f"{config.SOCK_SEND_TIMEOUT_MS} ms)...")
    time.sleep(stall_wait)
    after = cam.snapshots
    check("capture recovered after the stalled recorder was dropped",
          after > mid + 3, f"only {after - mid} frames in {stall_wait:.0f}s")
    try:
        dead.close()
    except OSError:
        pass

    print("\n[9] IMU keeps sampling while the link is wedged")
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{WEB_PORT}/api/status",
                                    timeout=8) as r:
            s1 = json.loads(r.read())
        time.sleep(0.6)
        with urllib.request.urlopen(f"http://127.0.0.1:{WEB_PORT}/api/status",
                                    timeout=8) as r:
            s2 = json.loads(r.read())
        check("IMU still being sampled after the stall",
              s1.get("imu") != s2.get("imu"), "IMU values frozen")
        check("web UI still reachable after the stall", s2.get("fps") is not None)
    except Exception as e:
        check("status after stall", False, repr(e))

    print("\n[10] a fresh recorder can connect after all that")
    try:
        s3 = net.MessageStream("127.0.0.1", TCP_PORT, connect_timeout=8,
                               read_timeout=8)
        seen = set()
        t_end = time.monotonic() + 4.0
        for msg in s3:
            seen.add(msg.msg_type)
            if {P.MSG_HELLO, P.MSG_IMAGE, P.MSG_IMU, P.MSG_DEPTH} <= seen:
                break
            if time.monotonic() > t_end:
                break
        check("new session streams image, IMU and depth again",
              {P.MSG_HELLO, P.MSG_IMAGE, P.MSG_IMU, P.MSG_DEPTH} <= seen,
              f"only got {sorted(P.MSG_NAMES.get(m, m) for m in seen)}")
        s3.close()
    except Exception as e:
        check("reconnect after stall", False, repr(e))

    print("\n[11] on-board MJPEG snapshot still works after everything")
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{WEB_PORT}/snapshot.jpg",
                                    timeout=10) as r:
            data = r.read()
        check("snapshot served", r.status == 200 and len(data) > 100,
              f"{len(data)} bytes")
        check("snapshot is a JPEG", data[:2] == b"\xFF\xD8")
    except Exception as e:
        check("snapshot after session", False, repr(e))

    stop.set()
    th.join(timeout=10)

    print("\n" + "=" * 66)
    if FAILS:
        print(f"FAILED: {len(FAILS)} check(s)")
        for f in FAILS:
            print(f"  - {f}")
        return 1
    print("PASSED: the real device streamer works end to end against the "
          "real client")
    return 0


if __name__ == "__main__":
    sys.exit(main())
