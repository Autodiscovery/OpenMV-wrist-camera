# OpenMV AE3 wrist cameras → ROS 2 Jazzy

Real-time multi-sensor streaming from OpenMV AE3 cameras mounted on the wrists of
an AgileX Nero arm, into a ROS 2 Jazzy recording pipeline for RL policy training.

Each camera streams over Wi-Fi:

| Stream | Source | Rate | Wire form |
|---|---|---|---|
| Image | PAG7936 1 MP global shutter | up to 30 fps | uncompressed RGB565 / mono8 / Bayer, or JPEG |
| Depth | VL53L8CX, 8×8 zones, ~4 m | 15 Hz | 64 × float32 millimetres |
| Depth overlay | composited on-device | ≤ image rate | RGB565 |
| IMU | LSM6DSM accel + gyro | 30 Hz | 6 × float32, SI units |
| Microphone | CMM-3526DB-26165 | 16 kHz | signed 16-bit PCM |
| AprilTags | detected on-device | configurable | JSON with 6-DoF pose |

`CAMERA_ID` (`"left"` / `"right"`) sets the topic namespace, the TF frame prefix
and the identity in the discovery beacon.

---

## ⚠ Bandwidth: read this before trusting the frame rate

**1280×800 @ 30 fps uncompressed cannot leave this board.** Not over Wi-Fi, and
not over USB either. The sensor produces it; no interface on the AE3 can carry
it. The code ships configured exactly as specified and will run — it will just
run slowly, and you should know why before you see it.

The arithmetic, for 1280×800 = 1,024,000 pixels:

| Mode | Bytes/frame | At 30 fps |
|---|---|---|
| RGB565 uncompressed | 2,048,000 | **491 Mbit/s** |
| Grayscale uncompressed | 1,024,000 | **246 Mbit/s** |
| 640×400 RGB565 uncompressed | 512,000 | 123 Mbit/s |
| 320×200 RGB565 uncompressed | 128,000 | 30.7 Mbit/s |
| 320×200 grayscale uncompressed | 64,000 | 15.4 Mbit/s |
| 1280×800 JPEG q50 | ~60–110 k | 14–26 Mbit/s |
| 1280×800 JPEG q35 | ~40–70 k | 10–17 Mbit/s |

Against that, the radio: the AE3's **CYW43439** is single-stream 802.11 b/g/n on
a 20 MHz channel — 65 Mbit/s PHY, and **10–25 Mbit/s of real TCP goodput** for
this class of module in a shared-airtime environment (two cameras on one AP is
exactly that environment). USB VCP is not a way out: it realistically delivers
10–40 MB/s against the 61.4 MB/s this mode needs.

So with `IMAGE_ENCODING = "raw"` at 1280×800 RGB565 you should expect roughly
**1–1.5 fps**, and the streamer says so in its boot log. The honest measure of
whether you are keeping up is the reported `fps` against `target_fps` in the
stats message. The companion `frames_late` counter records how often the sensor
already had a frame waiting before we asked for one — it is a "are we behind"
signal, not a count of frames lost, because the driver does not expose that
number and one 800 ms pass costs about 24 frames at 30 fps.

**Everything else fits with room to spare.** Depth is ~32 kbit/s, IMU ~12 kbit/s,
16 kHz mono audio 256 kbit/s, tags a few kbit/s. The image stream is the entire
problem; the other four sensors are free.

### Picking a profile

| What you want | Set in `device/config.py` |
|---|---|
| Exactly as specified — no compression, full resolution | `IMAGE_ENCODING = "raw"` (default). ~1–1.5 fps. |
| Full 1280×800 at a true 30 fps | `IMAGE_ENCODING = "jpeg"`, `JPEG_QUALITY = 40`–`50` |
| Uncompressed *and* 30 fps | `WIDTH, HEIGHT = 320, 200` and `PIXFORMAT = "GRAYSCALE"` (15.4 Mbit/s), or `"RGB565"` at 30.7 Mbit/s if the air is quiet |
| Highest fidelity per byte for training | `IMAGE_ENCODING = "jpeg"` at 640×400 — 30 fps with headroom for both arms |

Switchable at runtime too, without reflashing:

```bash
ros2 param set /openmv_ae3_left image_encoding jpeg   # then reconnect
```
or from the browser viewer's control row.

One editorial note, then it's your call: RL vision policies are normally trained
on 224×224 or smaller crops, so the 1280×800 raw stream is usually being
downsampled anyway. If that is true here, `jpeg` at 640×400 gets you a real
30 fps and better temporal alignment than 1.2 fps of pristine HD. But the code
does what you asked by default.

---

## Layout

```
device/                       → copy to the AE3's /flash (both cameras)
  main.py                     entry point, auto-runs on power-up
  config.py                   all settings; edit CAMERA_ID per camera
  protocol.py                 wire format (authoritative definition)
  streamer.py                 capture loop + one task per sensor
  webui.py                    on-board web interface

client/ros2_ws/src/openmv_ae3_bridge/
  openmv_ae3_bridge/
    protocol.py               CPython mirror of the wire format
    net.py                    UDP discovery + framed TCP reader
    bridge_node.py            ROS 2 node: publishes sensor_msgs
    viewer_server.py          stdlib-only HTTP + WebSocket relay
    viewer.html               browser dashboard
  launch/openmv_ae3.launch.py       one camera
  launch/dual_camera.launch.py      both + optional rosbag
  config/camera.yaml                parameters

tools/                        → testing, no hardware required
  run_all_tests.py            runs every suite below
  probe.py                    acceptance test against a real camera
  fake_camera.py              device simulator (speaks the real protocol)
  test_protocol.py            device encoder vs host decoder
  test_streamer.py            the real streamer.py on mocked hardware
  test_webui.py               the on-board web interface
  test_viewer.py              browser relay, HTTP + WebSocket
```

---

## 1. Flash the cameras

Copy the four files in `device/` to the AE3's `/flash` (drag and drop in the
OpenMV IDE, or mount it as a USB drive). Do it for both cameras, changing one
line each time:

```python
CAMERA_ID = "left"     # left camera
CAMERA_ID = "right"    # right camera
```

Set your Wi-Fi credentials in the same file — they ship as placeholders because
this repository is public:

```python
WIFI_SSID = "CHANGE_ME"
WIFI_PASSWORD = "CHANGE_ME"
```

To stop a local edit from being committed by accident:

```bash
git update-index --skip-worktree device/config.py
```

Power-cycle. On the serial console you should see:

```
[omv] OpenMV AE3 streamer starting -- camera_id=left robot_id=nero
[omv] free memory at boot: 4044704
[omv] Wi-Fi up, IP 192.168.123.152
[omv] framesize csi.HD accepted -> 1280x800
[omv] sensor: framebuffers(2) ok
[omv] sensor: framerate(30) ok
[omv] sensor: auto_exposure(False) ok
[omv] camera 1280x800 RGB565 @ 30 fps
[omv] image payload: 2048000 bytes/frame, 491.5 Mbit/s at 30 fps
[omv] WARNING: this exceeds what the CYW43439 radio can carry ...
[omv] ToF up: 8x8 @ 15 Hz
[omv] buffer depth overlay: 640x400 (500 KB), free 3512704
[omv] buffer web preview: 640x400 (500 KB), free 2489704
[omv] web interface on http://192.168.123.152:80/
[omv] listening on 0.0.0.0:8081 (camera_id=left)
```

Any `sensor: … NOT supported` lines are informational — that control does not
exist on this sensor and has been skipped. A boot only fails if no framesize at
all is accepted.

The onboard LED is the status indicator once USB is unplugged: blue while
joining Wi-Fi, green waiting for a recorder, green blinking while streaming,
red blinking after a fatal error (it reboots itself).

## 2. On-board web interface

The camera serves its own page — nothing to install, nothing to run on the PC.
Open `http://<camera-ip>/` from a laptop or a phone while you are physically
aiming the wrist:

| Endpoint | What it gives you |
|---|---|
| `/` | the page: MJPEG preview, depth grid, IMU readout, stream toggles |
| `/stream.mjpg` | `multipart/x-mixed-replace` MJPEG — renders natively, no JavaScript |
| `/snapshot.jpg` | one JPEG frame |
| `/api/status` | JSON: depth array, IMU, stats, tags, active config |
| `/api/control` | POST JSON, same semantics as the TCP control channel |

It works with no recorder connected, and attaching or detaching the ROS bridge
does not disturb it. Capture runs continuously and drops to `IDLE_FPS` (2) when
nothing is watching.

**The preview costs nothing when unused.** The downscaled JPEG is only encoded
while a browser is actually connected, so leaving `WEBUI_ENABLED = True` during
a recording session is free. Defaults are 640×400 at up to 10 fps, quality 60 —
this is for aiming and focus, not data collection; the full-resolution stream
goes to the recorder untouched.

**There is no authentication.** Anyone who can reach the camera's IP can change
stream settings. Set `WEBUI_ALLOW_CONTROL = False` to make the page read-only,
or `WEBUI_ENABLED = False` to switch it off entirely.

Because the AE3 serves the page from a fixed string in `webui.py`, there is no
filesystem read per request and no second file to keep in sync on `/flash`.

## 3. Browser viewer (richer, runs on the PC)

Zero dependencies — stdlib Python 3.9+, no ROS, no pip:

```bash
cd client/ros2_ws/src/openmv_ae3_bridge
python3 -m openmv_ae3_bridge.viewer_server --camera-id left
# open http://localhost:8000/
```

The camera is found by UDP broadcast, so no IP address is needed. Pass
`--host 10.0.0.51` to skip discovery, and `--bind 0.0.0.0` to open the page from
another machine.

The page shows the raw stream, the device-composited depth overlay, the 8×8
depth grid with millimetre values, IMU strip charts, the microphone waveform and
a tag table — plus a control row that toggles every stream live on the camera.

Two overlays are deliberately shown side by side:

* **Left panel** — the untouched sensor frame, with the depth grid and tag quads
  drawn *by the browser* from the separate depth and tag messages. The pixels
  going to ROS are never modified.
* **Right panel** — composited on the camera by `tof.draw_depth()` and sent as
  its own message, so it is byte-identical to what lands in the rosbag.

The depth grid prints the millimetre value in every cell, so nothing in it
depends on colour alone.

## 4. ROS 2 Jazzy bridge

```bash
cd client/ros2_ws
colcon build --packages-select openmv_ae3_bridge
source install/setup.bash

# one camera
ros2 launch openmv_ae3_bridge openmv_ae3.launch.py camera_id:=left

# both wrists, recording to an MCAP bag
ros2 launch openmv_ae3_bridge dual_camera.launch.py \
    record:=true bag_prefix:=episode_014
```

### Topics (per camera, `left` shown)

| Topic | Type |
|---|---|
| `/openmv_ae3_left/left/image_raw` | `sensor_msgs/Image` (`rgb8` / `mono8` / `bayer_grbg8`) |
| `/openmv_ae3_left/left/image_raw/compressed` | `sensor_msgs/CompressedImage` (JPEG mode) |
| `/openmv_ae3_left/left/camera_info` | `sensor_msgs/CameraInfo` |
| `/openmv_ae3_left/left/overlay/image_raw` | `sensor_msgs/Image` — depth composited |
| `/openmv_ae3_left/left/tof/image_raw` | `sensor_msgs/Image` `32FC1`, 8×8, metres |
| `/openmv_ae3_left/left/tof/points` | `sensor_msgs/PointCloud2` |
| `/openmv_ae3_left/left/imu/data` | `sensor_msgs/Imu` |
| `/openmv_ae3_left/left/audio` | `std_msgs/Int16MultiArray` |
| `/openmv_ae3_left/left/apriltags/poses` | `geometry_msgs/PoseArray` |
| `/openmv_ae3_left/left/apriltags/detections` | `std_msgs/String` (full JSON) |
| `/openmv_ae3_left/left/stats` | `std_msgs/String` |
| `/openmv_ae3_left/left/device_info` | `std_msgs/String` (latched) |

### Timestamps

Default `timestamp_mode: device` reconstructs every stamp from the camera's
monotonic microsecond clock plus one offset measured at connect. This is the
setting that matters for RL: it preserves the true relative timing between a
frame and the IMU samples around it. Arrival-time stamping folds 10–100 ms of
Wi-Fi jitter into your training data. Use `arrival` only if you need stamps that
are guaranteed monotonic in PC time.

### Before you use anything metric

`camera_matrix` defaults to all zeros, and the node deliberately leaves
`CameraInfo.k` zeroed rather than inventing a focal length. AprilTag poses and
the ToF point cloud are geometrically meaningless until you calibrate:

```bash
ros2 run camera_calibration cameracalibrator \
  --size 8x6 --square 0.025 \
  --ros-args -r image:=/openmv_ae3_left/left/image_raw
```

Paste the result into `config/camera.yaml`. The `tof_fov_deg` back-projection is
a zone-centre approximation of the VL53L8CX field of view, not a calibration —
fine for rviz, not for metric work.

The wrist→camera transform in the launch file is a **placeholder** (5 cm forward,
3 cm up). Measure yours.

---

## Toggling streams

Anything in `CONTROLLABLE` in `device/config.py` can be changed live — from the
viewer's control row, or as ROS parameters applied on connect:

```bash
ros2 launch openmv_ae3_bridge openmv_ae3.launch.py \
    camera_id:=left publish_tags:=true publish_audio:=true
```

AprilTag detection runs on a downscaled grayscale copy (640×400 by default);
`find_apriltags()` on a full 1280×800 frame costs over 100 ms and would halve
the frame rate. Coordinates are mapped back to full-resolution pixels before
they are reported. Families, tag size, minimum decision margin and the detection
interval are all configurable.

---

## Testing

Everything except the sensors themselves can be tested with no camera attached:

```bash
py tools/run_all_tests.py
```

| Suite | What it proves |
|---|---|
| `test_protocol.py` | `device/protocol.py` and the host mirror are byte-compatible — encodes with the device module, decodes with the host one, including RGB565 endianness and full-scale expansion |
| `test_streamer.py` | the **real** `streamer.py` runs end to end against mocked `csi`/`imu`/`tof`/`audio`/`network`, and the real client receives every stream |
| `test_webui.py` | every on-board endpoint, MJPEG multipart framing, control path, read-only mode |
| `test_viewer.py` | the PC viewer's HTTP page and WebSocket relay, both directions |
| `probe.py` + `fake_camera.py` | the client stack against a simulator that encodes with the camera's own protocol module |

The simulator is genuinely useful beyond CI: it lets you develop the ROS bridge
and the viewer before the cameras are on the robot.

```bash
py tools/fake_camera.py --camera-id left --width 1280 --height 800 --fps 2
py -m openmv_ae3_bridge.viewer_server --host 127.0.0.1
```

### Acceptance test on real hardware

Once flashed, this is the one command that tells you the camera is good:

```bash
py tools/probe.py --host 192.168.123.152 --save-frame frame.png
py tools/probe.py --camera-id left --enable tags audio    # via discovery
```

It reports per-stream rates and bandwidth, device-clock vs arrival jitter,
decodes one sample of every payload type, sanity-checks the IMU against gravity,
and exits non-zero if a required stream is missing. `--save-frame` writes a PNG
so you can confirm the colours (the RGB565 endianness check).

### What has and has not been verified

Verified off-hardware, on this repo's code: the wire format both directions, the
capture/fan-out architecture, IMU cadence under load, recorder attach/detach,
stalled-recorder recovery, all web endpoints, and the pixel decode (checked
visually against a known gradient).

**Not verified:** the OpenMV driver APIs behaving as documented, real sensor
data, real Wi-Fi throughput, and RGB565 byte order on actual silicon. Those need
the camera. `probe.py` is what closes that gap.

## Wire protocol

24-byte header, little-endian, then an opaque payload:

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | magic `OMV3` |
| 4 | 1 | version |
| 5 | 1 | message type |
| 6 | 1 | flags |
| 7 | 1 | reserved |
| 8 | 4 | sequence, per message type |
| 12 | 8 | device-monotonic microseconds |
| 20 | 4 | payload length |

Types: `0x01` hello, `0x02` image, `0x03` depth, `0x04` imu, `0x05` audio,
`0x06` tags, `0x07` overlay, `0x08` depth image, `0x09` stats, `0x20` control
(client → camera), `0x21` ack.

Flags: `0x01` RGB565 is little-endian, `0x02` IMU payload is SI.

`device/protocol.py` is the authoritative definition;
`openmv_ae3_bridge/protocol.py` is a byte-compatible CPython mirror. Change both
together.

Transport: the camera runs a TCP server on port 8081 and broadcasts a JSON
discovery beacon on UDP 8079 every second, so nothing needs a static IP.

---

## Design decisions worth knowing about

**Exposure and white balance are locked after a 2 s settle** (`LOCK_EXPOSURE`,
`LOCK_WHITEBALANCE`, `LOCK_GAIN`). A drifting AE/AWB makes the same scene look
different between episodes, and a policy will cheerfully learn the drift instead
of the task. Unlock only if you need it.

**One asyncio task per sensor, sharing the socket through a lock.** A 2 MB image
transmit takes the better part of a second at these rates; without task
separation it would skew every IMU sample behind it. Messages are queued in one
critical section, so they never interleave on the wire, and `_write_all` yields
mid-frame.

**Capture is always on; the recorder is optional.** The sensor tasks are not
owned by a connection. That is what lets the on-board web page work standalone
and lets the ROS bridge attach and detach mid-session without restarting
anything. With nothing watching, the loop idles at `IDLE_FPS`.

**IMU sampling is decoupled from transmission.** The IMU task only samples — at a
rigid 30 Hz — and queues; a separate task drains the queue onto the link. The
socket lock is held for the whole of a multi-megabyte frame, so if sampling and
sending shared a task the IMU would stall for the frame's duration and then
burst. Queuing keeps the *timestamps* exact even when delivery bunches, and the
timestamps are what the training pipeline aligns on. Backlog is bounded by
`TELEMETRY_QUEUE_DEPTH`, dropping oldest-first, and reported as
`telemetry_dropped`.

**A transmit that stalls for `SOCK_SEND_TIMEOUT_MS` drops the recorder.** This
one was found by `test_streamer.py`: a recorder that stops reading (crashed, host
swapping, Wi-Fi black hole) fills the socket buffer, and an unbounded send loop
then wedges the lock that capture, the IMU and the web preview all sit behind —
the whole camera goes dark with no error. Shedding the dead client instead keeps
everything else alive and lets the next recorder connect.

**The overlay is rendered at 640×400, every other frame.** It is a visualisation
product — the raw image and the raw depth array are both transmitted separately
and losslessly, so nothing is lost by keeping the composite off the critical
path.

**Zero-copy image transmit.** Frames are written straight out of the sensor
framebuffer via `memoryview`. At 2 MB/frame an intermediate copy is not
affordable.

**Working buffers are allocated once at start-up.** Allocating a 640×400 image
per frame fragments the MicroPython heap within seconds.

**Depth zeros become NaN in ROS**, not 0.0. A zero-millimetre reading means "no
return"; publishing it as 0.0 reads as an obstacle touching the lens.

---

## Troubleshooting

**Colours look wrong (sky orange, skin blue).** RGB565 byte order. Tick "Force
RGB565 byteswap" in the viewer to confirm, then make it permanent with
`RGB565_BYTESWAP = True` in `device/config.py` (or
`rgb565_byteswap_override: true` in `camera.yaml`). This is the one thing worth
checking visually on first run.

**No discovery beacon.** The recording PC must be on the same subnet, and some
APs block broadcast between clients — check client isolation. Set `host`
explicitly to bypass discovery:
`ros2 launch ... openmv_ae3.launch.py camera_id:=left host:=10.0.0.51`.

**Very low frame rate.** Expected in `raw` mode at 1280×800 — see Bandwidth
above. Compare `fps` against `target_fps` on
`/openmv_ae3_left/left/stats` (or the frame-rate tile in the viewer, which turns
amber below 60 % of target).

**Latency spikes of 100–300 ms.** Wi-Fi power save. `WIFI_DISABLE_POWERSAVE` is
`True` by default; if the log shows it could not be applied, the firmware may not
expose `PM_NONE` on this build.

**`RuntimeError: Sensor control failed.`** OpenMV raises this — a `RuntimeError`,
not a `ValueError` or `OSError` — for any control the driver for the fitted
sensor does not implement. The PAG7936 in particular rejects an arbitrary
`(w, h)` tuple passed to `framesize()`; it wants a named constant, and `csi.HD`
is 1280×800 on this board. `camera_init` now tries the named constant first,
falls back to the tuple, and applies every *optional* control through
`_sensor_try` so an unsupported one is logged and skipped rather than aborting
the boot. Watch the serial log for `sensor: … NOT supported` — if a 3A lock is
among them, that is a caveat on your dataset (see the exposure note above), not
a failure.

**`Frame buffer error.` from `snapshot()` at every size, even tiny ones.** This
is almost always a **poisoned frame-buffer pool**, not a memory shortage. On the
AE3, a `csi.framebuffers(n)` call that fails to allocate leaves the pool
unusable, and every later `snapshot()` on that CSI object then fails at *any*
size — a 64 KB frame included. `cam.reset()` does not clear it; only a new
`csi.CSI()` does.

The trigger is asking for more than fits: at 1280×800 RGB565 a buffer is 2.0 MB,
so `framebuffers(2)` fails and takes the whole camera down with it. The
documented AE3 example never calls `framebuffers()` at all, which is why
`FRAMEBUFFERS` now defaults to `None`.

The general lesson, learned the hard way here: **the documented example is the
only configuration known to work, and every deviation from it is a suspect.**
This project had made two — `fflush=False` and a `framebuffers()` call — and
both are now off by default, so the first thing `camera_init` tries is exactly:

```python
cam = csi.CSI()            # fflush=True
cam.reset()
cam.pixformat(csi.RGB565)
cam.framesize(csi.HD)      # 1280x800
cam.snapshot()
```

`camera_init` then *verifies by actually capturing a frame* — configuring a mode
proves nothing — and walks a fallback ladder on a **fresh CSI object per
candidate**, so one poisoned attempt cannot condemn the ones behind it: fewer
buffers → grayscale at the same size → smaller frames in colour → smaller in
grayscale, and finally the whole ladder again with `fflush=True` if the
configured value never captured. It logs the mode it settled on very loudly,
`HELLO` reports it, and everything downstream is sized from the real mode, so
recordings stay correctly labelled.

**Frame sizes are not the ones in the generic docs.** Measured on this board,
the driver maps the standard names onto the PAG7936's native 16:10 modes:

| Constant | Generic docs | Actual on the AE3 |
|---|---|---|
| `csi.HD` | 1280×720 | **1280×800** |
| `csi.VGA` | 640×480 | **640×400** |
| `csi.QVGA` | 320×240 | **320×200** |

Raw `(w, h)` tuples are rejected outright by this driver, so a named constant is
the only way in. `config.py` is written in pixels and mapped to the right
constant internally, and 4:3 sizes map to the nearest native mode.

To find out what your board actually supports rather than relying on the ladder,
copy `device/sensor_probe.py` to `/flash` and run it from the OpenMV IDE:

```python
import sensor_probe
```

It tries every pixel format × frame size × buffer count, captures in each, and
prints a table of what worked with the achieved frame rate. Put the winning
combination in `config.py` and set `ALLOW_SENSOR_FALLBACK = False` so a marginal
board cannot silently change resolution between episodes.

**Boot stops with no error.** Every stage prints `init: <stage>` before it runs
(`wifi`, `camera`, `tof`, `buffers`, `tasks`). The last line printed names the
stage that hung.

**`TypeError: object 'int' isn't a tuple or list` from a drawing call.** The
accepted argument shapes for `image.draw_string()` differ between firmware
builds — v5.0.0 on this board rejects the documented scalar `scale=1` and wants
`scale=(1, 1)`. Rather than pin a signature the docs get wrong, `_draw_text()`
probes the call forms once, logs `draw_string: using call form N`, and caches
the winner. If none work it logs `overlay labels disabled` and the colour ramp
carries on alone. `OVERLAY_LABELS = False` turns the labels off outright.

**One subsystem failing takes the whole camera down.** It should not, and no
longer does. `asyncio.gather` cancels every sibling when one task raises, so an
unhandled error in the overlay used to kill capture, the IMU and the web UI with
it. Tasks now run under a supervisor: only `video` and `accept` are essential,
and anything else logs `task 'x' died` plus a traceback and retires while the
rest of the camera keeps running. Overlay, depth-image and preview rendering
additionally catch broadly and log through `_once()`, which prints the first
occurrence and then every hundredth rather than flooding the console.

**`MemoryError` or a disabled buffer at start-up.** The MicroPython heap is about
**4 MB** — the AE3's 13.5 MB of SRAM is not all available to it, and the sensor
framebuffers come from a separate pool. Each working buffer is logged
individually at boot with its size and the remaining free heap; a buffer that
cannot be allocated is retried at half size and then disabled with
`buffer <name>: DISABLED`. Reduce `OVERLAY_WIDTH`/`OVERLAY_HEIGHT`,
`WEBUI_WIDTH`/`WEBUI_HEIGHT`, or `FRAMEBUFFERS`.

**ToF returns `RuntimeError` repeatedly.** The streamer resets the sensor and
retries automatically. Persistent failures usually mean the 15 Hz read is
contending with a long frame transmit — lower `TOF_RATE_HZ`.

**Both bridge nodes fight over discovery.** `SO_REUSEPORT` is set so the two
nodes and the viewer can all listen at once. On a platform without it, give each
node an explicit `host`.

**Camera pings but nothing connects.** If `ping <ip>` works but TCP 8081 and 80
are both closed, the streamer is not running — the files are not on `/flash`,
`main.py` crashed early, or the board is sitting in the IDE's REPL instead of
running `main.py`. Check the serial console: a successful boot prints
`listening on 0.0.0.0:8081`.

**Web page loads but the preview stays black.** The MJPEG stream only produces
frames while `pv_buf` was allocated at boot. Look for
`not enough memory for the web UI preview` in the serial log, and reduce
`WEBUI_WIDTH`/`WEBUI_HEIGHT` or `FRAMEBUFFERS`.

**Recorder keeps getting dropped.** Look for `send stalled for … ms, dropping
recorder`. The PC is not reading fast enough, or the link is saturated. That is
the bandwidth problem, not a bug — see Bandwidth above.

---

## Reference

* [OpenMV AE3 product page](https://openmv.io/collections/cameras/products/openmv-ae3)
* [AE3 quick reference](https://docs.openmv.io/v5.0.0/openmvcam/quickref/openmv-ae3.html)
* [`csi`](https://docs.openmv.io/v5.0.0/library/omv.csi.html) ·
  [`tof`](https://docs.openmv.io/v5.0.0/library/omv.tof.html) ·
  [`imu`](https://docs.openmv.io/v5.0.0/library/omv.imu.html) ·
  [`audio`](https://docs.openmv.io/v5.0.0/library/omv.audio.html)
