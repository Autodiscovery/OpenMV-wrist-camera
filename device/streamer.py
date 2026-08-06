# streamer.py -- OpenMV AE3 wrist-camera multi-sensor streamer
#
# Runs on the camera. Captures continuously and fans the data out to two
# independent consumers:
#
#   * a ROS 2 recorder, which connects over TCP and receives the framed binary
#     protocol in protocol.py
#   * the on-board web interface in webui.py, for aiming and bring-up
#
# Neither is required. Capture runs whether or not anything is listening (at
# IDLE_FPS when nothing is), so the web page works standalone and a recorder can
# attach and detach mid-session without restarting anything.
#
# Design notes
# ------------
# * Every sensor lives in its own asyncio task, so a slow 2 MB image transmit
#   cannot skew the IMU cadence. Tasks share one socket through a lock, and a
#   message is always queued in a single critical section, so messages never
#   interleave on the wire.
# * The socket is non-blocking and written with an explicit send loop over a
#   memoryview. This matters: it streams straight out of the framebuffer with no
#   intermediate copy, which we cannot afford at 2 MB/frame.
# * Working buffers are allocated once at start-up. Allocating them per frame
#   fragments the heap within seconds.

import asyncio
import errno
import gc
import json
import socket
import struct
import time

import csi
import image
import network

import protocol as P

try:
    import imu as imu_mod
except ImportError:
    imu_mod = None
try:
    import tof as tof_mod
except ImportError:
    tof_mod = None
try:
    import audio as audio_mod
except ImportError:
    audio_mod = None


# ---------------------------------------------------------------------------
# Wrap-safe microsecond clock
# ---------------------------------------------------------------------------
# time.ticks_us() wraps; ticks_diff() does not. Accumulating diffs gives a
# monotonic 64-bit microsecond counter as long as we are called well inside one
# wrap period, which the 30 Hz IMU task guarantees.
_t_last = time.ticks_us()
_t_acc = 0


def now_us():
    global _t_last, _t_acc
    t = time.ticks_us()
    _t_acc += time.ticks_diff(t, _t_last)
    _t_last = t
    return _t_acc


def log(*args):
    print("[omv]", *args)


_SEEN = {}


def _once(key, message):
    """Log a recurring fault the first time and then every 100th time.

    A per-frame failure would otherwise flood the serial console and hide
    everything else.
    """
    n = _SEEN.get(key, 0)
    _SEEN[key] = n + 1
    if n == 0:
        log(message)
    elif n % 100 == 0:
        log("%s (x%d)" % (message, n))


# Ports vary in which of these they define, and EWOULDBLOCK is usually just an
# alias for EAGAIN. Resolve once here rather than risking an AttributeError
# inside an except handler.
_WOULD_BLOCK = tuple(
    e for e in (getattr(errno, "EAGAIN", None), getattr(errno, "EWOULDBLOCK", None))
    if e is not None
) or (11,)


def _would_block(exc):
    return bool(exc.args) and exc.args[0] in _WOULD_BLOCK


def _setsockopt(sock, level_name, opt_name, value):
    """Best-effort setsockopt: absent constants are not an error."""
    level = getattr(socket, level_name, None)
    opt = getattr(socket, opt_name, None)
    if level is None or opt is None:
        return
    try:
        sock.setsockopt(level, opt, value)
    except OSError:
        pass


# ---------------------------------------------------------------------------
# Runtime state
# ---------------------------------------------------------------------------
class State:
    """Mutable mirror of config.py, the device handles, live sensor snapshots
    and counters. Passed to every task; also what the web UI reads."""

    def __init__(self, cfg):
        self.cfg = cfg
        # Copy the runtime-controllable keys out of the config module so the
        # control channel can change them without touching the module.
        self.opt = {}
        for key in cfg.CONTROLLABLE:
            self.opt[key] = getattr(cfg, key)

        # Device handles, filled in by setup().
        self.cam = None
        self.wire_fmt = P.PIX_RGB565
        self.img_w = 0
        self.img_h = 0
        self.ov_buf = None      # depth-overlay composite
        self.at_buf = None      # AprilTag downscale (grayscale)
        self.di_buf = None      # standalone colourised depth
        self.pv_buf = None      # web UI preview

        # The connected ROS recorder, or None. Tasks publish through
        # State.publish so they do not care either way.
        self.link = None

        # Latest ToF reading, shared between the depth task, the overlay and
        # the web UI.
        self.depth = None        # list of 64 floats, millimetres
        self.depth_min = 0.0
        self.depth_max = 0.0
        self.depth_stamp = 0
        self.depth_rows = 8
        self.depth_cols = 8

        # Latest IMU sample, for the web UI (the TCP path streams directly).
        self.imu = (0.0,) * 6
        self.imu_stamp = 0

        # Latest AprilTag detections.
        self.tags = []

        # Latest web UI preview JPEG.
        self.preview = None
        self.preview_stamp = 0
        self.preview_seq = 0
        self.webui_clients = 0

        # Bounded microphone queue, drop-oldest.
        self.audio_q = []
        self.audio_dropped = 0
        self.audio_rms = 0.0

        # Telemetry awaiting transmission. IMU and depth are sampled on a rigid
        # schedule and queued here, so a slow link delays delivery without
        # skewing the sample cadence -- the timestamps stay exact, which is what
        # the training pipeline actually aligns on.
        self.tx_q = []
        self.telemetry_dropped = 0

        self.seq = {}
        self.counts = {}
        self.tx_bytes = 0
        self.frames = 0
        self.frames_late = 0
        self.fps = 0.0
        self.mbit_s = 0.0
        self.t_stats = time.ticks_ms()
        self.t_boot = time.ticks_ms()

    # -- config ------------------------------------------------------------
    def get(self, key):
        return self.opt[key]

    def set(self, key, value):
        if key not in self.opt:
            raise KeyError(key)
        self.opt[key] = value

    def next_seq(self, msg_type):
        n = self.seq.get(msg_type, 0)
        self.seq[msg_type] = (n + 1) & 0xFFFFFFFF
        self.counts[msg_type] = self.counts.get(msg_type, 0) + 1
        return n

    # -- fan-out -----------------------------------------------------------
    async def publish(self, msg_type, parts=(), flags=0, ts=None):
        """Send to the ROS recorder if one is attached; otherwise a no-op."""
        link = self.link
        if link is None or link.closed:
            return False
        return await link.send(msg_type, parts, flags, ts)

    async def publish_json(self, msg_type, obj):
        return await self.publish(msg_type, (json.dumps(obj).encode(),))

    def enqueue(self, msg_type, parts, flags=0, ts=None):
        """Queue a small telemetry message for transmission.

        Never blocks, so the caller's sampling schedule is unaffected by link
        conditions. Drops the oldest entry when full: with a wedged link, recent
        samples are more useful than a stale backlog.
        """
        if self.link is None or self.link.closed:
            return
        q = self.tx_q
        if len(q) >= self.cfg.TELEMETRY_QUEUE_DEPTH:
            q.pop(0)
            self.telemetry_dropped += 1
        q.append((msg_type, parts, flags,
                  now_us() if ts is None else ts))

    @property
    def has_consumer(self):
        link = self.link
        return (link is not None and not link.closed) or self.webui_clients > 0

    def uptime_s(self):
        return time.ticks_diff(time.ticks_ms(), self.t_boot) // 1000


# ---------------------------------------------------------------------------
# Framed non-blocking socket link
# ---------------------------------------------------------------------------
class Link:
    def __init__(self, sock, addr, st):
        self.sock = sock
        self.addr = addr
        self.st = st
        self.closed = False
        self.lock = asyncio.Lock()
        sock.setblocking(False)
        _setsockopt(sock, "IPPROTO_TCP", "TCP_NODELAY", 1)
        _setsockopt(sock, "SOL_SOCKET", "SO_SNDBUF", st.cfg.SOCK_SNDBUF)

    async def _write_all(self, buf):
        mv = memoryview(buf)
        total = len(mv)
        sent = 0
        timeout_ms = self.st.cfg.SOCK_SEND_TIMEOUT_MS
        stall_deadline = time.ticks_add(time.ticks_ms(), timeout_ms)
        while sent < total:
            if self.closed:
                raise OSError("link closed mid-message")
            try:
                n = self.sock.send(mv[sent:])
            except OSError as e:
                if _would_block(e):
                    # Bounded: a recorder that has stopped reading must not be
                    # allowed to wedge this lock forever. Everything else --
                    # capture, IMU, the web preview -- is behind it.
                    if time.ticks_diff(time.ticks_ms(), stall_deadline) > 0:
                        self.closed = True
                        raise OSError("send stalled for %d ms, dropping recorder"
                                      % timeout_ms)
                    await asyncio.sleep_ms(1)
                    continue
                self.closed = True
                raise
            if n <= 0:
                await asyncio.sleep_ms(1)
                continue
            sent += n
            stall_deadline = time.ticks_add(time.ticks_ms(), timeout_ms)
            # Yield mid-frame so the IMU task is not starved by a 2 MB image.
            await asyncio.sleep_ms(0)
        self.st.tx_bytes += total

    async def send(self, msg_type, parts=(), flags=0, ts=None):
        """Send one message. `parts` is a sequence of buffers concatenated as
        the payload. The whole message is written inside the lock so concurrent
        tasks cannot interleave their bytes."""
        if self.closed:
            return False
        plen = 0
        for p in parts:
            plen += len(p)
        try:
            async with self.lock:
                # Sequence numbers are allocated inside the lock so they match
                # transmission order rather than call order.
                hdr = P.pack_header(
                    msg_type, self.st.next_seq(msg_type),
                    now_us() if ts is None else ts, plen, flags,
                )
                await self._write_all(hdr)
                for p in parts:
                    await self._write_all(p)
        except OSError as e:
            log("send failed:", e)
            self.closed = True
            return False
        return True

    async def send_json(self, msg_type, obj):
        return await self.send(msg_type, (json.dumps(obj).encode(),))

    def close(self):
        self.closed = True
        try:
            self.sock.close()
        except OSError:
            pass


# ---------------------------------------------------------------------------
# Wi-Fi
# ---------------------------------------------------------------------------
def wifi_connect(cfg):
    hostname = cfg.WIFI_HOSTNAME.format(robot=cfg.ROBOT_ID, cam=cfg.CAMERA_ID)
    try:
        network.hostname(hostname)
    except (AttributeError, OSError):
        pass

    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)

    if cfg.WIFI_DISABLE_POWERSAVE:
        # Without this the CYW43439 parks the radio between beacons and adds
        # multi-hundred-millisecond latency spikes.
        for attempt in (
            lambda: wlan.config(pm=network.WLAN.PM_NONE),
            lambda: wlan.config(pm=0xA11140),
        ):
            try:
                attempt()
                break
            except (AttributeError, OSError, ValueError):
                continue

    if not wlan.isconnected():
        log("connecting to", cfg.WIFI_SSID, "as", hostname)
        wlan.connect(cfg.WIFI_SSID, cfg.WIFI_PASSWORD)
        deadline = time.ticks_add(time.ticks_ms(), cfg.WIFI_CONNECT_TIMEOUT_S * 1000)
        while not wlan.isconnected():
            if time.ticks_diff(deadline, time.ticks_ms()) <= 0:
                raise OSError("Wi-Fi connect timed out (SSID %s)" % cfg.WIFI_SSID)
            time.sleep_ms(200)

    addr = wlan.ipconfig("addr4")[0]
    log("Wi-Fi up, IP", addr)
    return wlan, addr


# ---------------------------------------------------------------------------
# Camera
# ---------------------------------------------------------------------------
# OpenMV raises RuntimeError("Sensor control failed.") for any control the
# driver for the fitted sensor does not implement -- note RuntimeError, not
# ValueError or OSError. Which controls exist varies by sensor, so every
# optional one is applied through _sensor_try: an unsupported control gets
# logged and skipped rather than aborting the boot and leaving the wrist camera
# dark.
_SENSOR_ERRORS = (RuntimeError, OSError, ValueError, TypeError, AttributeError)


def _sensor_try(label, fn, *args, **kwargs):
    try:
        fn(*args, **kwargs)
        log("sensor: %s ok" % label)
        return True
    except _SENSOR_ERRORS as e:
        log("sensor: %s NOT supported (%s)" % (label, e))
        return False


# The PAG7936 driver accepts only discrete framesize constants; an arbitrary
# (w, h) tuple raises "Sensor control failed."
#
# Measured on the AE3: the driver maps the standard names onto the sensor's
# native 16:10 modes, so they are NOT the sizes the generic OpenMV docs list --
#     csi.HD   -> 1280x800   (docs say 1280x720)
#     csi.VGA  ->  640x400   (docs say 640x480)
#     csi.QVGA ->  320x200   (docs say 320x240)
# which happens to line up with the PAG7936's 1280x800 / 640x400 / 320x200
# modes. The 4:3 sizes are mapped to the same constants so a config written
# against the generic docs still lands on the right mode; the size actually
# adopted is always read back from the sensor.
_FRAMESIZE_CONSTANTS = {
    (1280, 800): "HD",
    (1280, 720): "HD",
    (1024, 768): "XGA",
    (800, 600): "SVGA",
    (640, 400): "VGA",
    (640, 480): "VGA",
    (320, 200): "QVGA",
    (320, 240): "QVGA",
    (176, 144): "QCIF",
}

# The sensor's native modes, largest first -- used for the fallback ladder.
_NATIVE_MODES = ((1280, 800), (640, 400), (320, 200))


def _set_framesize_to(cam, wanted):
    """Set one sensor mode, trying the named constant before a raw tuple.

    Returns the resolution the sensor actually adopted, or None if neither form
    was accepted. Callers size every downstream buffer and message from the
    returned value, never from what was requested.
    """
    attempts = []
    name = _FRAMESIZE_CONSTANTS.get(tuple(wanted))
    if name is not None and hasattr(csi, name):
        attempts.append(("csi.%s" % name, getattr(csi, name)))
    attempts.append(("%dx%d tuple" % (wanted[0], wanted[1]), tuple(wanted)))

    for label, value in attempts:
        try:
            cam.framesize(value)
        except _SENSOR_ERRORS as e:
            log("  framesize %s rejected (%s)" % (label, e))
            continue
        got = (cam.width(), cam.height())
        if got[0] <= 0 or got[1] <= 0:
            log("  framesize %s gave a zero-sized frame" % label)
            continue
        log("  framesize %s accepted -> %dx%d" % (label, got[0], got[1]))
        return got
    return None


_PIXFMT_BY_NAME = {
    "RGB565": ("RGB565", P.PIX_RGB565, 2),
    "GRAYSCALE": ("GRAYSCALE", P.PIX_GRAYSCALE, 1),
    "BAYER": ("BAYER", P.PIX_BAYER, 1),
}


def _capture_works(cam):
    """Actually take a frame. Configuring a mode successfully does not mean the
    frame-buffer memory exists to hold it -- that only surfaces here, as
    'Frame buffer error.' """
    try:
        img = cam.snapshot()
    except _SENSOR_ERRORS as e:
        log("  capture check failed: %s" % e)
        return False
    if img is None:
        log("  capture check failed: snapshot returned None")
        return False
    return True


def _candidate_modes(cfg):
    """Fallback ladder, best first.

    Degrades in order of increasing deviation from what was configured:

      1. requested mode, fewer buffers  -- costs nothing in the image itself
      2. grayscale at the requested size -- halves the frame, keeps the geometry
      3. smaller frames in colour        -- changes framing and field of view
      4. smaller frames in grayscale

    Dropping colour before dropping resolution is deliberate: a resolution
    change alters framing and effective FoV, which silently invalidates
    comparisons against episodes recorded at the configured size, whereas losing
    colour is visible and uniform. Note also that grayscale-last would be dead
    code -- if 320x200 RGB565 (128 KB) cannot capture, neither can 1280x800
    grayscale (1 MB), so it would never be reached.
    """
    want = (cfg.WIDTH, cfg.HEIGHT)
    # None = never call framebuffers() at all. It goes first deliberately: the
    # documented AE3 example does not touch framebuffers(), and on this board a
    # *failed* framebuffers() call leaves the pool unusable -- every subsequent
    # snapshot then returns "Frame buffer error." at any size, including 64 KB
    # frames. Asking for a buffer count is an optimisation; capturing at all is
    # not, so try the untouched path first.
    bufs = [None]
    for n in (cfg.FRAMEBUFFERS, 1):
        if n is not None and n not in bufs:
            bufs.append(n)

    modes = []
    for nbuf in bufs:
        modes.append((cfg.PIXFORMAT, want, nbuf))
    if cfg.PIXFORMAT == "RGB565":
        modes.append(("GRAYSCALE", want, None))
    smaller = [s for s in _NATIVE_MODES if s[0] * s[1] < want[0] * want[1]]
    for size in smaller:
        modes.append((cfg.PIXFORMAT, size, None))
    if cfg.PIXFORMAT == "RGB565":
        for size in smaller:
            modes.append(("GRAYSCALE", size, None))
    return modes


def _fresh_csi(fflush):
    """Build a new CSI object, falling back to default arguments.

    A new object per attempt, rather than reset() on a shared one: on this
    board a failed framebuffers() allocation poisons the pool, and reset() does
    not clear it -- every later snapshot then fails at any size. Rebuilding is
    the only reliable way to un-stick it, so one bad candidate cannot condemn
    all the others behind it.
    """
    try:
        return csi.CSI(fflush=fflush)
    except _SENSOR_ERRORS:
        return csi.CSI()


def _apply_mode(cam, pixfmt_name, size, nbuf):
    """Configure one candidate. Returns (w, h) or None if it cannot be set."""
    csi_name = _PIXFMT_BY_NAME[pixfmt_name][0]
    try:
        cam.reset()
    except _SENSOR_ERRORS as e:
        log("  reset failed (%s)" % e)
        return None
    try:
        cam.pixformat(getattr(csi, csi_name))
    except _SENSOR_ERRORS as e:
        log("  pixformat %s rejected (%s)" % (pixfmt_name, e))
        return None
    got = _set_framesize_to(cam, size)
    if got is None:
        return None
    if nbuf is not None and not _sensor_try("framebuffers(%d)" % nbuf,
                                            cam.framebuffers, nbuf):
        # A failed allocation leaves the pool unusable; abandon this candidate
        # rather than capturing into a broken buffer.
        return None
    return got


def camera_init(cfg):
    if cfg.PIXFORMAT not in _PIXFMT_BY_NAME:
        raise ValueError("PIXFORMAT must be one of %s"
                         % list(_PIXFMT_BY_NAME))

    modes = _candidate_modes(cfg)
    if not getattr(cfg, "ALLOW_SENSOR_FALLBACK", True):
        modes = modes[:1]

    # The IDE-preview flush setting is part of the framebuffer configuration,
    # so if nothing captures with the configured value, try the documented
    # default before giving up.
    fflush_options = [cfg.IDE_PREVIEW]
    if True not in fflush_options:
        fflush_options.append(True)

    cam = None
    chosen = None
    for fflush in fflush_options:
        for pixfmt_name, size, nbuf in modes:
            log("trying %s %dx%d buffers=%s fflush=%s"
                % (pixfmt_name, size[0], size[1],
                   "untouched" if nbuf is None else nbuf, fflush))
            cam = _fresh_csi(fflush)
            got = _apply_mode(cam, pixfmt_name, size, nbuf)
            if got is None:
                gc.collect()
                continue
            if not _capture_works(cam):
                gc.collect()
                continue
            chosen = (pixfmt_name, got, nbuf, fflush)
            break
        if chosen is not None:
            break

    if chosen is None:
        raise RuntimeError(
            "no capture mode worked. Run sensor_probe.py from the OpenMV IDE "
            "to see what this board supports, then set PIXFORMAT/WIDTH/HEIGHT "
            "in config.py to a combination it reports as OK.")

    pixfmt_name, (w, h), nbuf, fflush = chosen
    wire_fmt = _PIXFMT_BY_NAME[pixfmt_name][1]
    log("capture confirmed: %s %dx%d buffers=%s fflush=%s"
        % (pixfmt_name, w, h,
           "untouched" if nbuf is None else nbuf, fflush))
    if fflush != cfg.IDE_PREVIEW:
        log("NOTE: had to set fflush=%s (IDE_PREVIEW=%s did not capture); "
            "this costs a framebuffer copy per frame"
            % (fflush, cfg.IDE_PREVIEW))

    if (pixfmt_name, w, h) != (cfg.PIXFORMAT, cfg.WIDTH, cfg.HEIGHT):
        log("=" * 60)
        log("NOTE: config asked for %s %dx%d but the board could only "
            "capture %s %dx%d."
            % (cfg.PIXFORMAT, cfg.WIDTH, cfg.HEIGHT, pixfmt_name, w, h))
        log("NOTE: everything downstream uses the actual mode, and HELLO "
            "reports it, so recordings are labelled correctly -- but set "
            "config.py to match so it does not vary between boots.")
        log("=" * 60)

    _sensor_try("framerate(%d)" % cfg.FRAMERATE, cam.framerate, cfg.FRAMERATE)
    if cfg.HMIRROR:
        _sensor_try("hmirror", cam.hmirror, True)
    if cfg.VFLIP:
        _sensor_try("vflip", cam.vflip, True)
    if cfg.TRANSPOSE:
        _sensor_try("transpose", cam.transpose, True)

    # Let 3A settle, then lock it: a drifting exposure or white balance makes
    # the same scene look different between episodes and the policy will learn
    # the drift instead of the task. If a lock is unsupported it is reported
    # above -- treat that as a caveat on your dataset, not a failure.
    if cfg.AE_SETTLE_MS > 0:
        try:
            cam.snapshot(time=cfg.AE_SETTLE_MS)
        except _SENSOR_ERRORS as e:
            log("sensor: settle snapshot failed (%s)" % e)
    if cfg.LOCK_EXPOSURE:
        _sensor_try("auto_exposure(False)", cam.auto_exposure, False)
    if cfg.LOCK_GAIN:
        _sensor_try("auto_gain(False)", cam.auto_gain, False)
    if cfg.LOCK_WHITEBALANCE:
        _sensor_try("auto_whitebal(False)", cam.auto_whitebal, False)

    # Re-read: some drivers adjust the mode as a side effect of the calls above.
    w, h = cam.width(), cam.height()
    log("camera %dx%d %s @ %d fps" % (w, h, pixfmt_name, cfg.FRAMERATE))
    return cam, wire_fmt, w, h


def bandwidth_note(cfg, w, h, wire_fmt):
    """Print the honest arithmetic for the configured mode."""
    bpp = P.PIX_BPP.get(wire_fmt, 2)
    per_frame = w * h * bpp
    mbit = per_frame * cfg.FRAMERATE * 8 / 1e6
    log("image payload: %d bytes/frame, %.1f Mbit/s at %d fps"
        % (per_frame, mbit, cfg.FRAMERATE))
    if cfg.IMAGE_ENCODING == "raw" and mbit > 25:
        log("WARNING: this exceeds what the CYW43439 radio can carry "
            "(~10-25 Mbit/s of real TCP goodput).")
        log("WARNING: frames will be dropped; expect roughly %.1f fps."
            % max(0.1, 20.0 / (per_frame * 8 / 1e6)))
        log("WARNING: see README.md 'Bandwidth' -- set IMAGE_ENCODING='jpeg' "
            "or reduce WIDTH/HEIGHT for a full-rate stream.")


# ---------------------------------------------------------------------------
# Sensor tasks
# ---------------------------------------------------------------------------
async def imu_task(st):
    if imu_mod is None:
        log("no imu module; IMU stream disabled")
        return
    ACC = 9.80665 / 1000.0               # milli-g -> m/s^2
    GYR = 0.017453292519943295 / 1000.0  # milli-deg/s -> rad/s
    next_t = time.ticks_ms()
    while True:
        period_ms = max(1, 1000 // max(1, st.get("IMU_RATE_HZ")))
        next_t = time.ticks_add(next_t, period_ms)
        delay = time.ticks_diff(next_t, time.ticks_ms())
        if delay > 0:
            await asyncio.sleep_ms(delay)
        else:
            # Behind schedule. Catch up rather than skip: this task only
            # samples and queues, so it is never blocked by the link, and every
            # sample carries the timestamp it was actually taken at.
            if delay < -1000:
                next_t = time.ticks_ms()   # far adrift, resync
            await asyncio.sleep_ms(0)

        if not st.get("SEND_IMU"):
            await asyncio.sleep_ms(50)
            next_t = time.ticks_ms()
            continue
        try:
            ax, ay, az = imu_mod.acceleration_mg()
            gx, gy, gz = imu_mod.angular_rate_mdps()
        except (OSError, RuntimeError) as e:
            log("imu read failed:", e)
            await asyncio.sleep_ms(100)
            continue

        si = st.cfg.IMU_SI_UNITS
        if si:
            vals = (ax * ACC, ay * ACC, az * ACC, gx * GYR, gy * GYR, gz * GYR)
        else:
            vals = (ax, ay, az, gx, gy, gz)
        st.imu = vals
        st.imu_stamp = now_us()
        st.enqueue(P.MSG_IMU, (struct.pack("<6f", *vals),),
                   flags=P.FLAG_SI_UNITS if si else 0, ts=st.imu_stamp)


async def depth_task(st):
    if tof_mod is None:
        log("no tof module; depth stream disabled")
        return
    cfg = st.cfg
    period_ms = max(1, 1000 // max(1, cfg.TOF_RATE_HZ))
    while True:
        await asyncio.sleep_ms(period_ms)
        try:
            depth, dmin, dmax = tof_mod.read_depth(
                hmirror=cfg.TOF_HMIRROR, vflip=cfg.TOF_VFLIP,
                transpose=cfg.TOF_TRANSPOSE, timeout=cfg.TOF_TIMEOUT_MS,
            )
        except (RuntimeError, OSError) as e:
            log("tof read failed (%s), resetting" % e)
            try:
                tof_mod.reset()
            except (RuntimeError, OSError):
                pass
            await asyncio.sleep_ms(100)
            continue

        st.depth = depth
        st.depth_min = dmin
        st.depth_max = dmax
        st.depth_stamp = now_us()

        if not st.get("SEND_DEPTH"):
            continue
        sub = P.pack_depth_header(st.depth_rows, st.depth_cols, dmin, dmax)
        body = struct.pack("<%df" % len(depth), *depth)
        st.enqueue(P.MSG_DEPTH, (sub, body), ts=st.depth_stamp)


async def telemetry_tx_task(st):
    """Drain the telemetry queue onto the link.

    Separating this from the sampling tasks is what keeps the IMU cadence rigid
    while a multi-megabyte frame is in flight: samples are taken on time and
    queued, and delivery catches up as soon as the socket lock frees.
    """
    while True:
        q = st.tx_q
        if not q:
            await asyncio.sleep_ms(2)
            continue
        if st.link is None or st.link.closed:
            q.clear()
            await asyncio.sleep_ms(20)
            continue
        msg_type, parts, flags, ts = q.pop(0)
        await st.publish(msg_type, parts, flags=flags, ts=ts)


async def audio_task(st):
    if audio_mod is None:
        log("no audio module; microphone disabled")
        return
    cfg = st.cfg
    sub = P.pack_audio_header(cfg.MIC_FREQUENCY, cfg.MIC_CHANNELS, 16)
    streaming = False

    def on_pcm(pcmbuf):
        # Called from the audio driver's scheduled context: copy out and return
        # immediately. Drop the oldest buffer rather than block, so a congested
        # link degrades audio instead of stalling video.
        q = st.audio_q
        if len(q) >= cfg.MIC_QUEUE_DEPTH:
            q.pop(0)
            st.audio_dropped += 1
        q.append(bytes(pcmbuf))

    try:
        while True:
            want = st.get("SEND_AUDIO")
            if want and not streaming:
                audio_mod.init(channels=cfg.MIC_CHANNELS,
                               frequency=cfg.MIC_FREQUENCY,
                               gain_db=cfg.MIC_GAIN_DB,
                               highpass=cfg.MIC_HIGHPASS)
                audio_mod.start_streaming(on_pcm)
                streaming = True
                log("microphone on (%d Hz, %d ch)"
                    % (cfg.MIC_FREQUENCY, cfg.MIC_CHANNELS))
            elif not want and streaming:
                audio_mod.stop_streaming()
                streaming = False
                st.audio_q = []
                st.audio_rms = 0.0
                log("microphone off")

            if not streaming:
                await asyncio.sleep_ms(50)
                continue
            if not st.audio_q:
                await asyncio.sleep_ms(5)
                continue

            buf = st.audio_q.pop(0)
            # Cheap level meter for the web UI: sample every 16th value so this
            # stays negligible next to the transmit cost.
            n = len(buf) // 2
            if n:
                acc = 0
                count = 0
                for i in range(0, n, 16):
                    v = struct.unpack_from("<h", buf, i * 2)[0]
                    acc += v * v
                    count += 1
                st.audio_rms = (acc / count) ** 0.5 if count else 0.0
            await st.publish(P.MSG_AUDIO, (sub, buf))
    finally:
        if streaming:
            try:
                audio_mod.stop_streaming()
            except (OSError, RuntimeError):
                pass


def _tag_families(names):
    mask = 0
    for name in names:
        const = getattr(image, name, None)
        if const is None:
            log("unknown AprilTag family %r, ignored" % (name,))
            continue
        mask |= const
    return mask or image.TAG36H11


def detect_tags(st, img, sx, sy):
    """Run find_apriltags on the downscaled grayscale copy and return
    detections with coordinates mapped back to full-resolution pixels."""
    families = _tag_families(st.get("APRILTAG_FAMILIES"))
    target = st.at_buf
    if target is not None:
        try:
            target.draw_image(img, 0, 0, x_scale=1.0 / sx, y_scale=1.0 / sy,
                              hint=image.BILINEAR)
        except (OSError, RuntimeError, ValueError):
            target = None  # conversion unsupported: fall back to full res
    if target is None:
        target, sx, sy = img, 1.0, 1.0

    w, h = target.width(), target.height()
    # A rough pinhole guess is enough for the relative pose the library
    # returns; the ROS node scales it by the real tag size.
    fx = fy = w * 1.0
    try:
        tags = target.find_apriltags(families=families, fx=fx, fy=fy,
                                     cx=w // 2, cy=h // 2)
    except (OSError, RuntimeError, MemoryError) as e:
        log("find_apriltags failed:", e)
        return []

    min_margin = st.get("APRILTAG_MIN_DECISION_MARGIN")
    max_hamming = st.get("APRILTAG_MAX_HAMMING")
    out = []
    for t in tags:
        if t.decision_margin < min_margin or t.hamming > max_hamming:
            continue
        out.append({
            "id": t.id,
            "family": t.name,
            "cx": t.cxf * sx,
            "cy": t.cyf * sy,
            "rect": [int(t.x * sx), int(t.y * sy),
                     int(t.w * sx), int(t.h * sy)],
            "corners": [[int(cx * sx), int(cy * sy)] for cx, cy in t.corners],
            "rotation": t.rotation,
            "decision_margin": t.decision_margin,
            "hamming": t.hamming,
            "goodness": t.goodness,
            # Translation is in tag widths; the client multiplies by the
            # physical tag edge length to get metres.
            "translation_tagwidths": [t.x_translation, t.y_translation,
                                      t.z_translation],
            "rotation_rpy": [t.x_rotation, t.y_rotation, t.z_rotation],
        })
    return out


# image.draw_string()'s accepted argument shapes vary between firmware builds
# (v5.0.0 on this board rejects the documented scalar `scale=`), and a drawing
# call is never worth losing the video stream over. Probe the call forms once,
# remember which worked, and disable labels permanently if none do.
_TEXT_FORM = -1          # -1 = not probed yet, None = unavailable
_DRAW_FAILED_ONCE = False


def _text_forms(dst, x, y, text, color, scale):
    return (
        lambda: dst.draw_string(x, y, text, color=color, scale=scale,
                                mono_space=False),
        lambda: dst.draw_string(x, y, text, color=color,
                                scale=(scale, scale), mono_space=False),
        lambda: dst.draw_string(x, y, text, color=color, scale=scale),
        lambda: dst.draw_string(x, y, text, color=color),
        lambda: dst.draw_string(x, y, text),
    )


def _draw_text(dst, x, y, text, color=(255, 255, 255), scale=1):
    """Draw a label, tolerating firmware differences in draw_string()."""
    global _TEXT_FORM
    if _TEXT_FORM is None:
        return False
    forms = _text_forms(dst, x, y, text, color, scale)
    if _TEXT_FORM >= 0:
        try:
            forms[_TEXT_FORM]()
            return True
        except Exception:
            _TEXT_FORM = -1        # re-probe: the image format may have changed
            forms = _text_forms(dst, x, y, text, color, scale)
    for i, form in enumerate(forms):
        try:
            form()
        except Exception:
            continue
        if _TEXT_FORM != i:
            log("draw_string: using call form %d" % i)
        _TEXT_FORM = i
        return True
    _TEXT_FORM = None
    log("draw_string: no working call form; overlay labels disabled")
    return False


def draw_depth_grid(st, dst, alpha, labels=True):
    """Composite the 8x8 depth array over `dst`, with the millimetre value in
    each cell. The number is what makes this readable over arbitrary scene
    colour, not the shade."""
    depth = st.depth
    if depth is None:
        return
    cfg = st.cfg
    dmax = st.depth_max if st.depth_max > 0 else cfg.TOF_SCALE_MM[1]
    # Substitute the far plane for invalid (zero) zones so they recede rather
    # than reading as "something 0 mm away".
    cells = [d if d > 0.0 else dmax for d in depth]

    cols, rows = st.depth_cols, st.depth_rows
    xs = dst.width() / cols
    ys = dst.height() / rows
    try:
        tof_mod.draw_depth(
            dst, cells, x=0, y=0, alpha=alpha, hint=image.BICUBIC,
            x_scale=xs, y_scale=ys, scale=st.get("TOF_SCALE_MM"),
            color_palette=image.PALETTE_DEPTH,
        )
    except (RuntimeError, OSError, ValueError, TypeError) as e:
        log("draw_depth failed:", e)
        return

    if not labels or not st.cfg.OVERLAY_LABELS:
        return
    for r in range(rows):
        for c in range(cols):
            v = depth[r * cols + c]
            label = "-" if v <= 0.0 else "%d" % int(v)
            if not _draw_text(dst, int(c * xs) + 2, int(r * ys) + 2, label):
                return          # labels unavailable; the colour ramp stands alone


def draw_tag_quads(st, dst, ox, oy):
    for t in st.tags:
        pts = [(int(x / ox), int(y / oy)) for x, y in t["corners"]]
        try:
            for i in range(4):
                dst.draw_line(pts[i][0], pts[i][1],
                              pts[(i + 1) % 4][0], pts[(i + 1) % 4][1],
                              color=(57, 135, 229), thickness=2)
        except Exception as e:
            log("draw_line failed (%s); tag outlines disabled" % e)
            return
        _draw_text(dst, pts[0][0], pts[0][1] - 10, "id %d" % t["id"],
                   color=(57, 135, 229), scale=2)


async def video_task(st):
    cfg = st.cfg
    cam = st.cam
    w, h = st.img_w, st.img_h
    ov = st.ov_buf
    ox = w / ov.width() if ov else 1.0
    oy = h / ov.height() if ov else 1.0
    ax = w / st.at_buf.width() if st.at_buf else 1.0
    ay = h / st.at_buf.height() if st.at_buf else 1.0
    pv = st.pv_buf
    px = w / pv.width() if pv else 1.0
    py = h / pv.height() if pv else 1.0
    preview_period_ms = max(1, 1000 // max(1, cfg.WEBUI_MAX_FPS))

    frame = 0
    t_preview = time.ticks_ms()

    while True:
        # With nothing listening, idle instead of running the sensor flat out.
        if not st.has_consumer:
            await asyncio.sleep_ms(max(1, 1000 // max(1, cfg.IDLE_FPS)))

        waited = 0
        while not cam.readable():
            await asyncio.sleep_ms(1)
            waited += 1
        if waited == 0:
            # A frame was already waiting when we got here, so the sensor
            # produced at least one while we were busy and the driver discarded
            # whatever did not fit the buffers. This counts the occasions we
            # were late, not the number of frames lost -- the driver does not
            # expose that, and one late pass at 800 ms costs roughly 24 frames
            # at 30 fps. Treat it as "are we keeping up", and compare fps
            # against FRAMERATE for the real shortfall.
            st.frames_late += 1

        img = cam.snapshot()
        if img is None:
            continue
        ts = now_us()
        frame += 1
        st.frames += 1

        # -- AprilTags ------------------------------------------------------
        if st.get("SEND_TAGS") and frame % max(1, st.get("APRILTAG_EVERY_N")) == 0:
            st.tags = detect_tags(st, img, ax, ay)
            await st.publish_json(P.MSG_TAGS, {
                "frame": frame, "timestamp_us": ts,
                "width": w, "height": h,
                "tag_size_m": st.get("APRILTAG_SIZE_M"),
                "tags": st.tags,
            })

        # -- raw image ------------------------------------------------------
        if st.get("SEND_IMAGE") and st.link is not None:
            flags = P.FLAG_BYTESWAPPED if st.get("RGB565_BYTESWAP") else 0
            if st.get("IMAGE_ENCODING") == "jpeg":
                q = st.get("JPEG_QUALITY")
                try:
                    jpg = img.to_jpeg(quality=q, copy=True)
                    sub = P.pack_image_header(w, h, P.PIX_JPEG, q)
                    await st.publish(P.MSG_IMAGE, (sub, jpg.bytearray()), ts=ts)
                    jpg = None
                except (MemoryError, OSError, RuntimeError) as e:
                    log("jpeg encode failed:", e)
                    gc.collect()
            else:
                sub = P.pack_image_header(w, h, st.wire_fmt, 0, flags)
                await st.publish(P.MSG_IMAGE, (sub, img.bytearray()),
                                 flags=flags, ts=ts)

        # -- depth overlay --------------------------------------------------
        if (ov is not None and st.get("SEND_OVERLAY") and st.link is not None
                and frame % max(1, st.get("OVERLAY_EVERY_N")) == 0):
            try:
                ov.draw_image(img, 0, 0, x_scale=1.0 / ox, y_scale=1.0 / oy,
                              hint=image.BILINEAR)
                draw_depth_grid(st, ov, st.get("OVERLAY_ALPHA"))
                if st.get("SEND_TAGS") and st.get("APRILTAG_DRAW_ON_OVERLAY"):
                    draw_tag_quads(st, ov, ox, oy)
                sub = P.pack_image_header(
                    ov.width(), ov.height(), P.PIX_RGB565, 0,
                    P.FLAG_BYTESWAPPED if st.get("RGB565_BYTESWAP") else 0)
                await st.publish(P.MSG_OVERLAY, (sub, ov.bytearray()), ts=ts)
            except Exception as e:
                # Deliberately broad. The overlay is a visualisation product --
                # the raw image and the raw depth array are both transmitted
                # separately, so nothing is lost by dropping it. Losing the
                # whole camera to a drawing bug would be a real loss.
                _once("overlay", "overlay failed (%s); continuing without it" % e)
                gc.collect()

        # -- standalone colourised depth ------------------------------------
        if (st.di_buf is not None and st.get("SEND_DEPTH_IMAGE")
                and st.link is not None and st.depth):
            try:
                draw_depth_grid(st, st.di_buf, 255, labels=False)
                sub = P.pack_image_header(st.di_buf.width(), st.di_buf.height(),
                                          P.PIX_RGB565, 0)
                await st.publish(P.MSG_DEPTH_IMAGE,
                                 (sub, st.di_buf.bytearray()), ts=ts)
            except Exception as e:
                _once("depth_image", "depth image failed (%s); continuing" % e)

        # -- web UI preview -------------------------------------------------
        # Only encoded while a browser is actually watching, so leaving the web
        # UI enabled costs nothing during a recording session.
        if (pv is not None and st.webui_clients > 0
                and time.ticks_diff(time.ticks_ms(), t_preview) >= preview_period_ms):
            t_preview = time.ticks_ms()
            try:
                pv.draw_image(img, 0, 0, x_scale=1.0 / px, y_scale=1.0 / py,
                              hint=image.BILINEAR)
                if st.get("SEND_DEPTH") and st.depth is not None:
                    draw_depth_grid(st, pv, st.get("OVERLAY_ALPHA"))
                if st.get("SEND_TAGS"):
                    draw_tag_quads(st, pv, px, py)
                jpg = pv.to_jpeg(quality=st.cfg.WEBUI_QUALITY, copy=True)
                st.preview = jpg.bytearray()
                st.preview_stamp = ts
                st.preview_seq += 1
            except Exception as e:
                _once("preview", "preview encode failed (%s); continuing" % e)
                gc.collect()

        await asyncio.sleep_ms(0)


async def stats_task(st):
    cfg = st.cfg
    last_bytes = st.tx_bytes
    last_frames = st.frames
    while True:
        await asyncio.sleep_ms(cfg.STATS_INTERVAL_MS)
        now = time.ticks_ms()
        dt = time.ticks_diff(now, st.t_stats) / 1000.0
        st.t_stats = now
        if dt <= 0:
            continue
        d_bytes = st.tx_bytes - last_bytes
        d_frames = st.frames - last_frames
        last_bytes = st.tx_bytes
        last_frames = st.frames
        st.fps = round(d_frames / dt, 2)
        st.mbit_s = round(d_bytes * 8 / dt / 1e6, 2)
        stats = {
            "fps": st.fps,
            "target_fps": cfg.FRAMERATE,
            "mbit_s": st.mbit_s,
            "frames_total": st.frames,
            "frames_late": st.frames_late,
            "audio_dropped": st.audio_dropped,
            "telemetry_dropped": st.telemetry_dropped,
            "telemetry_queued": len(st.tx_q),
            "mem_free": gc.mem_free(),
            "uptime_s": st.uptime_s(),
            "webui_clients": st.webui_clients,
            "counts": {P.MSG_NAMES.get(k, k): v for k, v in st.counts.items()},
        }
        if cfg.VERBOSE:
            log("%.1f/%d fps  %.2f Mbit/s  late %d  free %d  web %d"
                % (st.fps, cfg.FRAMERATE, st.mbit_s, st.frames_late,
                   stats["mem_free"], st.webui_clients))
        await st.publish_json(P.MSG_STATS, stats)


# ---------------------------------------------------------------------------
# Control channel
# ---------------------------------------------------------------------------
def apply_control(st, req):
    """Apply a control request. Shared by the TCP channel and the web UI."""
    cmd = req.get("cmd", "set")
    if cmd == "ping":
        return {"ok": True, "cmd": "ping", "timestamp_us": now_us()}
    if cmd == "get":
        return {"ok": True, "cmd": "get", "config": st.opt}
    if cmd != "set":
        return {"ok": False, "error": "unknown cmd %r" % cmd}

    applied, rejected = {}, {}
    for key, value in req.items():
        if key == "cmd":
            continue
        name = key.upper()
        if name not in st.opt:
            rejected[key] = "not runtime-controllable"
            continue
        try:
            st.set(name, value)
            applied[name] = value
        except (KeyError, ValueError, TypeError) as e:
            rejected[key] = str(e)
    if applied:
        log("control applied:", applied)
    return {"ok": not rejected, "cmd": "set",
            "applied": applied, "rejected": rejected}


async def control_task(link, st):
    """Read CONTROL messages from the connected recorder and apply them."""
    buf = bytearray()
    while not link.closed:
        try:
            chunk = link.sock.recv(1024)
        except OSError as e:
            if _would_block(e):
                await asyncio.sleep_ms(20)
                continue
            log("control recv failed:", e)
            link.closed = True
            return
        if not chunk:
            log("client closed the connection")
            link.closed = True
            return
        buf.extend(chunk)

        while len(buf) >= P.HDR_LEN:
            try:
                msg_type, _flags, _seq, _ts, plen = P.unpack_header(
                    bytes(buf[:P.HDR_LEN]))
            except ValueError as e:
                log("bad control header (%s), dropping connection" % e)
                link.closed = True
                return
            if len(buf) < P.HDR_LEN + plen:
                break
            payload = bytes(buf[P.HDR_LEN:P.HDR_LEN + plen])
            del buf[:P.HDR_LEN + plen]
            if msg_type != P.MSG_CONTROL:
                continue
            try:
                req = json.loads(payload)
            except ValueError:
                await link.send_json(P.MSG_ACK,
                                     {"ok": False, "error": "bad json"})
                continue
            await link.send_json(P.MSG_ACK, apply_control(st, req))


# ---------------------------------------------------------------------------
# Discovery
# ---------------------------------------------------------------------------
async def discovery_task(cfg, ip, port):
    """Broadcast a UDP beacon so the recorder can find us under DHCP."""
    if not cfg.DISCOVERY_ENABLED:
        return
    beacon = json.dumps({
        "proto": "omv-ae3",
        "version": P.PROTO_VERSION,
        "camera_id": cfg.CAMERA_ID,
        "robot_id": cfg.ROBOT_ID,
        "ip": ip,
        "port": port,
        "webui": cfg.WEBUI_PORT if cfg.WEBUI_ENABLED else None,
    }).encode()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    _setsockopt(sock, "SOL_SOCKET", "SO_BROADCAST", 1)
    dest = ("255.255.255.255", cfg.DISCOVERY_PORT)
    while True:
        try:
            sock.sendto(beacon, dest)
        except OSError:
            pass  # transient: no route while the link is re-associating
        await asyncio.sleep_ms(cfg.DISCOVERY_INTERVAL_MS)


# ---------------------------------------------------------------------------
# Recorder session
# ---------------------------------------------------------------------------
async def serve_client(sock, addr, st):
    cfg = st.cfg
    link = Link(sock, addr, st)
    log("recorder connected from", addr)

    await link.send_json(P.MSG_HELLO, {
        "proto": "omv-ae3",
        "version": P.PROTO_VERSION,
        "camera_id": cfg.CAMERA_ID,
        "robot_id": cfg.ROBOT_ID,
        "image": {"width": st.img_w, "height": st.img_h,
                  "pixformat": P.PIX_NAMES.get(st.wire_fmt),
                  "encoding": st.get("IMAGE_ENCODING"),
                  "framerate": cfg.FRAMERATE,
                  "rgb565_byteswap": st.get("RGB565_BYTESWAP")},
        "overlay": ({"width": st.ov_buf.width(), "height": st.ov_buf.height()}
                    if st.ov_buf else None),
        "depth": {"rows": st.depth_rows, "cols": st.depth_cols,
                  "rate_hz": cfg.TOF_RATE_HZ, "units": "mm",
                  "scale_mm": list(cfg.TOF_SCALE_MM)},
        "imu": {"rate_hz": st.get("IMU_RATE_HZ"),
                "units": "m/s^2,rad/s" if cfg.IMU_SI_UNITS else "mg,mdps"},
        "audio": {"sample_rate": cfg.MIC_FREQUENCY,
                  "channels": cfg.MIC_CHANNELS, "bits": 16},
        "webui": ({"port": cfg.WEBUI_PORT} if cfg.WEBUI_ENABLED else None),
        "device_timestamp_us": now_us(),
        "config": st.opt,
    })

    st.link = link
    try:
        # The sensor tasks are already running and publish through st.link;
        # this session only needs to service the control channel.
        await control_task(link, st)
    finally:
        st.link = None
        link.close()
        # Drop any queued telemetry: it belongs to the session that just ended.
        st.tx_q.clear()
        gc.collect()
        log("recorder disconnected from", addr, "| free mem", gc.mem_free())


async def accept_loop(st):
    cfg = st.cfg
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", cfg.TCP_PORT))
    # Backlog of 2 so a second recorder gets accepted and told "no" explicitly,
    # rather than being TCP-refused while we are busy inside a session.
    srv.listen(2)
    srv.setblocking(False)
    log("listening on 0.0.0.0:%d (camera_id=%s)" % (cfg.TCP_PORT, cfg.CAMERA_ID))

    while True:
        try:
            sock, addr = srv.accept()
        except OSError as e:
            if _would_block(e):
                await asyncio.sleep_ms(50)
                continue
            log("accept failed:", e)
            await asyncio.sleep_ms(500)
            continue

        if st.link is not None and not st.link.closed:
            # One recorder at a time: a second connection would double the
            # bandwidth we already cannot afford.
            log("refusing second recorder from", addr)
            try:
                sock.close()
            except OSError:
                pass
            continue
        try:
            await serve_client(sock, addr, st)
        except Exception as e:  # keep serving after a client-specific failure
            log("session error:", e)
            st.link = None
            try:
                sock.close()
            except OSError:
                pass
            gc.collect()


# ---------------------------------------------------------------------------
# Start-up
# ---------------------------------------------------------------------------
def _alloc_image(label, w, h, fmt, bpp):
    """Allocate one working image, halving the dimensions once if the heap
    cannot take it. Returns None if even the smaller size fails.

    The MicroPython heap here is around 4 MB (the 13.5 MB of SRAM is not all
    available to it, and the sensor framebuffers come out of a separate pool),
    so these allocations are worth reporting individually -- a silent MemoryError
    would otherwise show up much later as a dead overlay or a black web preview.
    """
    for attempt_w, attempt_h in ((w, h), (w // 2, h // 2)):
        if attempt_w < 32 or attempt_h < 32:
            break
        need = attempt_w * attempt_h * bpp
        try:
            img = image.Image(attempt_w, attempt_h, fmt)
        except (MemoryError, OSError, ValueError) as e:
            log("buffer %s: %dx%d (%d KB) failed (%s), free %d"
                % (label, attempt_w, attempt_h, need // 1024, e, gc.mem_free()))
            gc.collect()
            continue
        if (attempt_w, attempt_h) != (w, h):
            log("buffer %s: reduced to %dx%d to fit memory"
                % (label, attempt_w, attempt_h))
        log("buffer %s: %dx%d (%d KB), free %d"
            % (label, attempt_w, attempt_h, need // 1024, gc.mem_free()))
        return img
    log("buffer %s: DISABLED, not enough memory" % label)
    return None


def allocate_buffers(st):
    """Pre-allocate the working images once; per-frame allocation fragments the
    heap within seconds at these sizes."""
    cfg = st.cfg
    log("allocating working buffers, free mem", gc.mem_free())
    if tof_mod is not None:
        st.ov_buf = _alloc_image("depth overlay", cfg.OVERLAY_WIDTH,
                                 cfg.OVERLAY_HEIGHT, image.RGB565, 2)
    st.at_buf = _alloc_image("apriltag", cfg.APRILTAG_WIDTH,
                             cfg.APRILTAG_HEIGHT, image.GRAYSCALE, 1)
    st.di_buf = _alloc_image("depth image", 256, 256, image.RGB565, 2)
    if cfg.WEBUI_ENABLED:
        st.pv_buf = _alloc_image("web preview", cfg.WEBUI_WIDTH,
                                 cfg.WEBUI_HEIGHT, image.RGB565, 2)
    gc.collect()
    log("buffers allocated, free mem", gc.mem_free())


async def main(cfg):
    if cfg.CAMERA_ID not in ("left", "right"):
        raise ValueError('CAMERA_ID must be "left" or "right", got %r'
                         % (cfg.CAMERA_ID,))

    # Each stage announces itself before it runs, so if boot stops the last
    # line printed names the culprit. Silence after "init: X" means X hung.
    log("init: wifi")
    _wlan, ip = wifi_connect(cfg)
    log("init: camera")
    cam, wire_fmt, w, h = camera_init(cfg)
    bandwidth_note(cfg, w, h, wire_fmt)

    log("init: tof")
    if tof_mod is not None:
        try:
            tof_mod.init()
            log("ToF up: %dx%d @ %d Hz"
                % (tof_mod.width(), tof_mod.height(), tof_mod.refresh()))
        except (RuntimeError, OSError) as e:
            log("ToF init failed (%s); depth and overlay disabled" % e)
    else:
        log("no tof module on this firmware")

    st = State(cfg)
    st.cam = cam
    st.wire_fmt = wire_fmt
    st.img_w = w
    st.img_h = h
    if tof_mod is not None:
        try:
            st.depth_cols = tof_mod.width()
            st.depth_rows = tof_mod.height()
        except (RuntimeError, OSError):
            pass

    log("init: buffers")
    allocate_buffers(st)
    gc.collect()

    log("init: tasks")

    async def supervised(name, coro, essential):
        """Keep one task's failure from taking the rest down with it.

        asyncio.gather cancels every sibling when one task raises, so an
        unhandled error in, say, the microphone would silently kill capture and
        the web UI too. Non-essential tasks are logged and retired; essential
        ones still bring the streamer down so main.py can reboot it.
        """
        try:
            await coro
        except asyncio.CancelledError:
            raise
        except Exception as e:
            import sys
            log("task %r died: %r" % (name, e))
            sys.print_exception(e)
            if essential:
                raise
            log("task %r retired; the rest of the camera keeps running" % name)

    # (name, coroutine, essential). Only capture and the recorder socket are
    # essential; everything else can retire without ending the session.
    specs = [
        ("discovery", discovery_task(cfg, ip, cfg.TCP_PORT), False),
        ("accept", accept_loop(st), True),
        ("video", video_task(st), True),
        ("imu", imu_task(st), False),
        ("depth", depth_task(st), False),
        ("telemetry_tx", telemetry_tx_task(st), False),
        ("audio", audio_task(st), False),
        ("stats", stats_task(st), False),
    ]

    if cfg.WEBUI_ENABLED:
        try:
            import webui
            specs.append(("webui", webui.serve(st), False))
            log("web interface on http://%s:%d/" % (ip, cfg.WEBUI_PORT))
        except ImportError:
            log("webui.py not found on /flash; web interface disabled")

    await asyncio.gather(*[supervised(n, c, e) for n, c, e in specs])
