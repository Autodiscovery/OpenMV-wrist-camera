# config.py -- OpenMV AE3 wrist-camera streamer configuration
#
# Copy this file to the AE3's /flash alongside main.py, protocol.py and
# streamer.py.  Everything the streamer can be told at boot lives here; most
# values are also changeable at runtime over the control channel (see
# CONTROLLABLE at the bottom of this file).

# ---------------------------------------------------------------------------
# Identity
# ---------------------------------------------------------------------------
# Which wrist camera is this?  Used for the ROS 2 topic namespace, frame_ids
# and to tell the two units apart during discovery.  Must be "left" or "right".
CAMERA_ID = "left"

# Free-form label that travels in the HELLO message (handy when you have more
# than one arm on the same network).
ROBOT_ID = "nero"

# ---------------------------------------------------------------------------
# Wi-Fi
# ---------------------------------------------------------------------------
# Set these before flashing.  This repository is public, so real credentials
# must never be committed -- if you change them here, keep them out of git
# (`git update-index --skip-worktree device/config.py` is the quickest way to
# stop a local edit from being staged by accident).
WIFI_SSID = "CHANGE_ME"
WIFI_PASSWORD = "CHANGE_ME"

# DHCP hostname.  Resolves as e.g. "nero-left.local" on networks with mDNS.
WIFI_HOSTNAME = "{robot}-{cam}"

# Disable 802.11 power-save.  Leave True: on the CYW43439 power-save adds
# 100-300 ms of latency spikes, which is fatal for teleop and for IMU/frame
# time alignment.
WIFI_DISABLE_POWERSAVE = True

WIFI_CONNECT_TIMEOUT_S = 30
# Seconds between reconnect attempts if the link drops.
WIFI_RETRY_S = 3

# ---------------------------------------------------------------------------
# Network transport
# ---------------------------------------------------------------------------
# The camera runs a TCP server and the recording PC connects in.  A UDP
# discovery beacon is broadcast so the PC does not need to know the DHCP
# address in advance.
TCP_PORT = 8081
DISCOVERY_PORT = 8079
DISCOVERY_INTERVAL_MS = 1000
DISCOVERY_ENABLED = True

# Kernel send buffer.  Bigger = fewer stalls on large uncompressed frames.
SOCK_SNDBUF = 64 * 1024

# Give up on a transmit that makes no progress for this long and drop the
# recorder.  Without a bound, a recorder that stops reading (crashed, swapping,
# or a Wi-Fi black hole) wedges the socket lock and takes capture, the IMU and
# the on-board web preview down with it.  Better to shed the dead client and
# keep the camera alive for the next one.
SOCK_SEND_TIMEOUT_MS = 4000

# Only one recorder at a time; a second connection is closed immediately.
MAX_CLIENTS = 1

# Rigidly-timed sensors are sampled into a queue and transmitted separately, so
# a slow link delays delivery without corrupting the sample cadence.  These cap
# the backlog; the oldest are dropped once full.
TELEMETRY_QUEUE_DEPTH = 192

# ---------------------------------------------------------------------------
# Camera
# ---------------------------------------------------------------------------
# PAG7936 native modes: 1280x800@30, 640x400@120, 320x200@240.
WIDTH = 1280
HEIGHT = 800
FRAMERATE = 30

# "RGB565" (16 bpp colour), "GRAYSCALE" (8 bpp) or "BAYER" (8 bpp raw CFA).
PIXFORMAT = "RGB565"

# Wire format for the image payload:
#   "raw"  - no compression at all, exactly the sensor bytes (what you asked
#            for; see the bandwidth note in README.md before trusting the FPS)
#   "jpeg" - on-sensor-buffer JPEG, quality set by JPEG_QUALITY
IMAGE_ENCODING = "raw"
JPEG_QUALITY = 50

# Number of driver frame buffers, or None to never call framebuffers() at all.
#
# None is the default for a reason: on the AE3 a *failed* framebuffers() call
# leaves the frame-buffer pool unusable, and every subsequent snapshot then
# fails with "Frame buffer error." at any size -- even a 64 KB frame.  At
# 1280x800 RGB565 a buffer is 2.0 MB, so framebuffers(2) fails and takes the
# whole camera down with it.  The documented AE3 example never calls it; the
# driver manages the pool perfectly well on its own.
#
# Set this to an integer only if sensor_probe.py shows that count working.
FRAMEBUFFERS = None

# If the configured mode cannot actually capture a frame, walk a fallback ladder
# (fewer buffers, then smaller frames, then grayscale) until one works, and log
# loudly what was adopted.  A wrist camera that boots degraded and says so is
# more useful mid-experiment than one that refuses to start.
# Set False to fail hard instead -- worth doing once your mode is pinned down,
# so a marginal board cannot silently change resolution between episodes.
# Run sensor_probe.py from the OpenMV IDE to find what this board supports.
ALLOW_SENSOR_FALLBACK = True

# Passed as csi.CSI(fflush=...).  True is the constructor default and is what
# the documented AE3 example uses:
#
#     cam = csi.CSI()            # fflush=True
#     cam.reset()
#     cam.pixformat(csi.RGB565)
#     cam.framesize(csi.HD)      # 1280x800
#     cam.snapshot(time=2000)
#
# Setting it False skips the IDE preview copy and saves a framebuffer copy per
# frame, which is worth having on a headless wrist camera -- but it is a
# deviation from the only configuration OpenMV documents as working, so it
# stays off by default.  Set it False once sensor_probe.py confirms your board
# still captures with fflush=False; camera_init falls back to True and says so
# if it does not.
IDE_PREVIEW = True

# Let auto-exposure/auto-white-balance settle for this long at boot, then
# optionally lock them.  Locking is strongly recommended for RL data
# collection: a drifting AE/AWB makes the same scene look different across
# episodes, which the policy will happily overfit to.
AE_SETTLE_MS = 2000
LOCK_EXPOSURE = True
LOCK_WHITEBALANCE = True
LOCK_GAIN = True

# Wrist cameras are often mounted rotated.  Applied in the sensor, free.
HMIRROR = False
VFLIP = False
TRANSPOSE = False

# RGB565 byte order on the wire.  The AE3 framebuffer is big-endian RGB565.
# If colours look wrong in the viewer (sky orange, skin blue) flip this.
RGB565_BYTESWAP = False

# ---------------------------------------------------------------------------
# Streams -- each can also be toggled live from the client
# ---------------------------------------------------------------------------
SEND_IMAGE = True        # the raw (un-overlaid) image stream
SEND_DEPTH = True        # the 8x8 VL53L8CX array as numbers
SEND_OVERLAY = True      # image with the depth array composited on top
SEND_DEPTH_IMAGE = False # standalone colourised depth image
SEND_IMU = True
SEND_AUDIO = False       # off by default: see MIC_* below
SEND_TAGS = False        # AprilTag detection

# ---------------------------------------------------------------------------
# Time-of-flight (VL53L8CX, 8x8 zones, ~4 m, 15 Hz)
# ---------------------------------------------------------------------------
TOF_RATE_HZ = 15         # sensor maximum for the 8x8 mode
TOF_HMIRROR = True       # matches the orientation used in the OpenMV example
TOF_VFLIP = True
TOF_TRANSPOSE = False
TOF_TIMEOUT_MS = 100
# Depth range in mm used for colourising (does not clip the numeric data).
TOF_SCALE_MM = (0, 4000)

# ---------------------------------------------------------------------------
# Depth overlay
# ---------------------------------------------------------------------------
# The overlay is a *visualisation* product, not training data -- the raw image
# and the raw depth array are both transmitted separately and losslessly, so
# the composite is rendered small to keep it off the critical path.
OVERLAY_WIDTH = 640
OVERLAY_HEIGHT = 400
OVERLAY_ALPHA = 128      # 0..255 blend of depth over image
OVERLAY_EVERY_N = 2      # composite every Nth frame (1 = every frame)

# Print the millimetre value inside each of the 64 depth cells.  This is what
# makes the overlay readable over arbitrary scene colour -- the shade alone is
# ambiguous against a coloured background.  It costs 64 draw_string() calls per
# composited frame, so turn it off if the overlay is limiting your frame rate;
# the browser viewer draws its own labels from the depth message regardless.
OVERLAY_LABELS = True

# ---------------------------------------------------------------------------
# IMU (LSM6DSM)
# ---------------------------------------------------------------------------
IMU_RATE_HZ = 30
# Values are converted on-device to SI (m/s^2 and rad/s) so the ROS 2 node can
# fill sensor_msgs/Imu directly.  Set False to ship raw mg / mdps instead.
IMU_SI_UNITS = True

# ---------------------------------------------------------------------------
# Microphone (CMM-3526DB-26165 via the audio module)
# ---------------------------------------------------------------------------
MIC_CHANNELS = 1
MIC_FREQUENCY = 16000
MIC_GAIN_DB = 24
MIC_HIGHPASS = 0.9883
# Bounded queue of PCM buffers; oldest are dropped when the link can't keep up
# so audio never blocks the video path.
MIC_QUEUE_DEPTH = 8

# ---------------------------------------------------------------------------
# AprilTags
# ---------------------------------------------------------------------------
# Detection runs on a downscaled grayscale copy -- find_apriltags() on a full
# 1280x800 frame costs well over 100 ms and would halve the frame rate.
APRILTAG_WIDTH = 640
APRILTAG_HEIGHT = 400
APRILTAG_FAMILIES = ("TAG36H11",)
APRILTAG_EVERY_N = 2     # run detection every Nth frame
# Physical edge length of the printed tag, metres.  Only used to turn the
# library's "tag widths" translation into metres for the ROS PoseArray.
APRILTAG_SIZE_M = 0.035
# Reject weak detections.
APRILTAG_MIN_DECISION_MARGIN = 0.0
APRILTAG_MAX_HAMMING = 0
# Draw detections into the overlay image as well as reporting them.
APRILTAG_DRAW_ON_OVERLAY = True

# ---------------------------------------------------------------------------
# On-board web interface
# ---------------------------------------------------------------------------
# A small HTTP server on the camera itself: MJPEG preview, live depth grid, IMU
# readout and the same stream toggles as the TCP control channel.  Handy for
# aiming the camera and checking focus with nothing but a phone on the same
# Wi-Fi.  Open http://<camera-ip>/
#
# Cost when a browser is actually watching: one downscale + JPEG encode per
# preview frame.  Nothing is encoded while no browser is connected, so leaving
# this enabled costs nothing during a recording session.
WEBUI_ENABLED = True
WEBUI_PORT = 80

# Preview resolution and rate.  Kept well below the sensor mode on purpose --
# this is for aiming and sanity checks, not for data collection.
WEBUI_WIDTH = 640
WEBUI_HEIGHT = 400
WEBUI_QUALITY = 60
WEBUI_MAX_FPS = 10

# Concurrent browsers.  Each MJPEG viewer is its own TCP connection.
WEBUI_MAX_CLIENTS = 2

# When True the web UI can change the same keys the TCP client can (CONTROLLABLE
# below).  Set False to make the on-board page strictly read-only -- worth doing
# if the robot is on a shared network, since there is no authentication.
WEBUI_ALLOW_CONTROL = True

# ---------------------------------------------------------------------------
# Idle behaviour
# ---------------------------------------------------------------------------
# With no recorder connected and no browser watching, drop the capture loop to
# this rate instead of running the sensor flat out. Saves power on the wrist.
IDLE_FPS = 2

# ---------------------------------------------------------------------------
# Housekeeping
# ---------------------------------------------------------------------------
STATS_INTERVAL_MS = 1000  # STATS message + serial print cadence
VERBOSE = True

# Keys a connected client is allowed to change at runtime via a CONTROL
# message.  Anything not listed here is boot-time only.
CONTROLLABLE = (
    "SEND_IMAGE", "SEND_DEPTH", "SEND_OVERLAY", "SEND_DEPTH_IMAGE",
    "SEND_IMU", "SEND_AUDIO", "SEND_TAGS",
    "IMAGE_ENCODING", "JPEG_QUALITY", "FRAMERATE",
    "OVERLAY_ALPHA", "OVERLAY_EVERY_N",
    "APRILTAG_FAMILIES", "APRILTAG_EVERY_N", "APRILTAG_SIZE_M",
    "APRILTAG_MIN_DECISION_MARGIN", "APRILTAG_MAX_HAMMING",
    "APRILTAG_DRAW_ON_OVERLAY",
    "IMU_RATE_HZ", "TOF_SCALE_MM", "RGB565_BYTESWAP",
)
