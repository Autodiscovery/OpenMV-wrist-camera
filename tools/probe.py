#!/usr/bin/env python3
"""Connect to an AE3 camera, verify every stream, and print a report.

This is the acceptance test for a freshly flashed camera. It exercises the real
client path (openmv_ae3_bridge.net + protocol), so a pass here means the ROS
bridge and the browser viewer will work too.

    py tools/probe.py --host 192.168.123.152
    py tools/probe.py --camera-id left --seconds 10 --save-frame frame.png

Exit status is 0 if every enabled stream was seen, 1 otherwise.
"""

import argparse
import os
import statistics
import sys
import time
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "client", "ros2_ws", "src",
                                "openmv_ae3_bridge"))

from openmv_ae3_bridge import net
from openmv_ae3_bridge import protocol as P


def human(n):
    for unit in ("B", "KB", "MB", "GB"):
        if n < 1024 or unit == "GB":
            return f"{n:.1f} {unit}" if unit != "B" else f"{int(n)} B"
        n /= 1024


def main(argv=None):
    ap = argparse.ArgumentParser(description="Probe an OpenMV AE3 camera.")
    ap.add_argument("--host", default="", help="camera IP; omit to use discovery")
    ap.add_argument("--port", type=int, default=net.DEFAULT_TCP_PORT)
    ap.add_argument("--camera-id", default="left", choices=["left", "right"])
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--discovery-timeout", type=float, default=8.0)
    ap.add_argument("--enable", nargs="*", default=[],
                    help="streams to switch on first, e.g. --enable tags audio")
    ap.add_argument("--save-frame", default="",
                    help="write the first image to this path (.png needs Pillow)")
    args = ap.parse_args(argv)

    print("=" * 66)
    print("OpenMV AE3 camera probe")
    print("=" * 66)

    # -- locate ------------------------------------------------------------
    if args.host:
        host, port = args.host, args.port
        print(f"\n[connect] using {host}:{port}")
    else:
        print(f"\n[discover] listening for a '{args.camera_id}' beacon on "
              f"UDP {net.DEFAULT_DISCOVERY_PORT} "
              f"({args.discovery_timeout:g}s)...")
        beacons = net.discover(args.discovery_timeout, camera_id=args.camera_id)
        if not beacons:
            print("  FAIL  no discovery beacon received.")
            print("        The camera may not be running the streamer, may be on")
            print("        another subnet, or the AP may block client broadcast.")
            print("        Retry with --host <ip>.")
            return 1
        for b in beacons:
            print(f"  found {b.camera_id!r} on {b.robot_id!r} at {b.ip}:{b.port}")
        match = next((b for b in beacons if b.camera_id == args.camera_id), beacons[0])
        host, port = match.ip, match.port

    # -- connect -----------------------------------------------------------
    t_connect = time.monotonic()
    try:
        stream = net.MessageStream(host, port, connect_timeout=6.0,
                                  read_timeout=6.0)
    except (OSError, TimeoutError) as e:
        print(f"  FAIL  cannot connect to {host}:{port}: {e}")
        print("        Is the streamer running? Check the serial console for")
        print("        'listening on 0.0.0.0:8081'.")
        return 1
    print(f"  ok    TCP connected in {(time.monotonic() - t_connect) * 1000:.0f} ms")

    if args.enable:
        cmd = {"cmd": "set"}
        for name in args.enable:
            cmd[f"send_{name.lower()}"] = True
        stream.send_control(cmd)
        print(f"  ok    sent control: {cmd}")

    # -- collect -----------------------------------------------------------
    counts = defaultdict(int)
    bytes_by_type = defaultdict(int)
    arrivals = defaultdict(list)
    dev_stamps = defaultdict(list)
    first_image = None
    depth_sample = None
    imu_sample = None
    audio_sample = None
    tags_sample = None
    stats_sample = None
    total_bytes = 0
    errors = []

    print(f"\n[collect] listening for {args.seconds:g}s ...")
    t_end = time.monotonic() + args.seconds
    try:
        for msg in stream:
            now = time.monotonic()
            mt = msg.msg_type
            counts[mt] += 1
            n = P.HDR_LEN + len(msg.payload)
            bytes_by_type[mt] += n
            total_bytes += n
            arrivals[mt].append(now)
            dev_stamps[mt].append(msg.header.timestamp_us)

            try:
                if mt in P.IMAGE_TYPES and first_image is None and mt == P.MSG_IMAGE:
                    first_image = P.decode_image(msg.payload)
                elif mt == P.MSG_DEPTH:
                    depth_sample = P.decode_depth(msg.payload)
                elif mt == P.MSG_IMU:
                    imu_sample = P.decode_imu(msg.payload, msg.header.flags)
                elif mt == P.MSG_AUDIO:
                    audio_sample = P.decode_audio(msg.payload)
                elif mt == P.MSG_TAGS:
                    tags_sample = P.decode_json(msg.payload)
                elif mt == P.MSG_STATS:
                    stats_sample = P.decode_json(msg.payload)
            except Exception as e:
                errors.append(f"{msg.name}: {e}")

            if now >= t_end:
                break
    except (TimeoutError, ConnectionError, OSError, ValueError) as e:
        print(f"  WARN  stream ended early: {e}")
        errors.append(str(e))
    finally:
        stream.close()

    elapsed = args.seconds

    # -- report ------------------------------------------------------------
    print("\n[hello] device identity")
    hello = stream.hello
    if not hello:
        print("  FAIL  no HELLO message received")
    else:
        print(f"  camera_id      {hello.get('camera_id')}")
        print(f"  robot_id       {hello.get('robot_id')}")
        print(f"  protocol       v{hello.get('version')}")
        if hello.get("simulated"):
            print("  NOTE           this is the SIMULATOR, not real hardware")
        img = hello.get("image") or {}
        print(f"  image          {img.get('width')}x{img.get('height')} "
              f"{img.get('pixformat')} {img.get('encoding')} "
              f"@ {img.get('framerate')} fps")
        print(f"  rgb565_byteswap {img.get('rgb565_byteswap')}")
        d = hello.get("depth") or {}
        print(f"  depth          {d.get('rows')}x{d.get('cols')} "
              f"@ {d.get('rate_hz')} Hz in {d.get('units')}")
        i = hello.get("imu") or {}
        print(f"  imu            {i.get('rate_hz')} Hz, {i.get('units')}")

    print("\n[streams] observed over %.1fs" % elapsed)
    print(f"  {'stream':<13} {'count':>7} {'rate':>10} {'bytes':>11} {'Mbit/s':>8}")
    for mt in sorted(counts):
        rate = counts[mt] / elapsed
        mbit = bytes_by_type[mt] * 8 / elapsed / 1e6
        print(f"  {P.MSG_NAMES.get(mt, hex(mt)):<13} {counts[mt]:>7} "
              f"{rate:>7.1f}/s {human(bytes_by_type[mt]):>11} {mbit:>8.2f}")
    print(f"  {'TOTAL':<13} {sum(counts.values()):>7} {'':>10} "
          f"{human(total_bytes):>11} {total_bytes * 8 / elapsed / 1e6:>8.2f}")

    print("\n[timing] device clock vs arrival jitter")
    for mt in sorted(arrivals):
        ds = dev_stamps[mt]
        if len(ds) < 3:
            continue
        dev_dt = [(ds[i + 1] - ds[i]) / 1000.0 for i in range(len(ds) - 1)]
        arr = arrivals[mt]
        arr_dt = [(arr[i + 1] - arr[i]) * 1000.0 for i in range(len(arr) - 1)]
        print(f"  {P.MSG_NAMES.get(mt, hex(mt)):<13} "
              f"device {statistics.median(dev_dt):7.2f} ms "
              f"(sd {statistics.pstdev(dev_dt):6.2f})   "
              f"arrival {statistics.median(arr_dt):7.2f} ms "
              f"(sd {statistics.pstdev(arr_dt):6.2f})")
    monotonic_ok = all(
        all(ds[i + 1] >= ds[i] for i in range(len(ds) - 1))
        for ds in dev_stamps.values() if len(ds) > 1
    )
    print(f"  device timestamps monotonic per stream: "
          f"{'yes' if monotonic_ok else 'NO -- clock bug'}")

    print("\n[payloads] decoded samples")
    if first_image:
        expected = first_image.width * first_image.height * \
            P.PIX_BPP.get(first_image.pixformat, 0)
        got = len(first_image.data)
        ok = (first_image.pixformat == P.PIX_JPEG) or (expected == got)
        print(f"  image        {first_image.width}x{first_image.height} "
              f"{first_image.pixformat_name} "
              f"byteswapped={first_image.byteswapped} "
              f"payload={human(got)}")
        if not ok:
            print(f"    FAIL  expected {expected} pixel bytes, got {got}")
            errors.append("image payload size mismatch")
        else:
            print("    ok    payload size matches width*height*bpp")
    else:
        print("  image        (none received)")

    if depth_sample:
        vals = depth_sample.depth_mm
        valid = [v for v in vals if v > 0]
        print(f"  depth        {depth_sample.rows}x{depth_sample.cols}, "
              f"{len(valid)}/{len(vals)} zones with a return")
        print(f"    range      {min(valid) if valid else 0:.0f} .. "
              f"{max(valid) if valid else 0:.0f} mm "
              f"(header says {depth_sample.min_mm:.0f} .. "
              f"{depth_sample.max_mm:.0f})")
        if len(vals) != depth_sample.rows * depth_sample.cols:
            errors.append("depth value count mismatch")
    else:
        print("  depth        (none received)")

    if imu_sample:
        ax, ay, az = imu_sample.accel
        gx, gy, gz = imu_sample.gyro
        mag = (ax * ax + ay * ay + az * az) ** 0.5
        print(f"  imu          accel ({ax:+.3f}, {ay:+.3f}, {az:+.3f})  "
              f"gyro ({gx:+.3f}, {gy:+.3f}, {gz:+.3f})  [{imu_sample.units}]")
        if imu_sample.si_units:
            verdict = "plausible" if 7.0 < mag < 12.5 else "SUSPECT"
            print(f"    |accel| = {mag:.2f} m/s^2 -- {verdict} "
                  f"(gravity is 9.81; the camera should be still)")
            if verdict == "SUSPECT":
                errors.append(f"accel magnitude {mag:.2f} is not near 1g")
    else:
        print("  imu          (none received)")

    if audio_sample:
        import struct as _s
        n = len(audio_sample.pcm) // 2
        samples = _s.unpack(f"<{n}h", bytes(audio_sample.pcm))
        rms = (sum(s * s for s in samples) / n) ** 0.5 if n else 0
        print(f"  audio        {audio_sample.sample_rate} Hz, "
              f"{audio_sample.channels} ch, {audio_sample.bits}-bit, "
              f"{n} samples/buffer, RMS {rms:.0f}")
        if rms == 0:
            print("    WARN  RMS is exactly 0 -- microphone may not be capturing")
    else:
        print("  audio        (off or none received)")

    if tags_sample:
        tags = tags_sample.get("tags", [])
        print(f"  tags         {len(tags)} in the last frame, "
              f"tag_size={tags_sample.get('tag_size_m')} m")
        for t in tags[:4]:
            z = (t.get("translation_tagwidths") or [0, 0, 0])[2]
            print(f"    id {t['id']:<4} {t['family']:<16} "
                  f"centre ({t['cx']:.0f}, {t['cy']:.0f})  "
                  f"z~{z * tags_sample.get('tag_size_m', 0.035):.3f} m  "
                  f"margin {t['decision_margin']:.2f}")
    else:
        print("  tags         (off or none received)")

    if stats_sample:
        print(f"  stats        {stats_sample.get('fps')}/"
              f"{stats_sample.get('target_fps')} fps, "
              f"{stats_sample.get('mbit_s')} Mbit/s, "
              f"late {stats_sample.get('frames_late')}, "
              f"free RAM {stats_sample.get('mem_free', 0) // 1024} KB")

    # -- optional frame dump ----------------------------------------------
    if args.save_frame and first_image:
        try:
            if first_image.pixformat == P.PIX_JPEG:
                with open(args.save_frame, "wb") as fh:
                    fh.write(bytes(first_image.data))
                print(f"\n[save] wrote JPEG to {args.save_frame}")
            else:
                from PIL import Image
                if first_image.pixformat == P.PIX_RGB565:
                    arr = P.rgb565_to_rgb8(first_image.data, first_image.width,
                                           first_image.height,
                                           first_image.byteswapped)
                    Image.fromarray(arr).save(args.save_frame)
                else:
                    import numpy as np
                    arr = np.frombuffer(first_image.data, dtype=np.uint8)
                    arr = arr.reshape(first_image.height, first_image.width)
                    Image.fromarray(arr).save(args.save_frame)
                print(f"\n[save] wrote {args.save_frame} -- open it and check the "
                      f"colours look right")
        except ImportError:
            print("\n[save] Pillow not installed; skipping "
                  "(py -m pip install pillow)")
        except Exception as e:
            print(f"\n[save] failed: {e}")

    # -- verdict -----------------------------------------------------------
    print("\n" + "=" * 66)
    required = {P.MSG_HELLO: "hello", P.MSG_IMAGE: "image",
                P.MSG_DEPTH: "depth", P.MSG_IMU: "imu"}
    missing = [name for mt, name in required.items() if not counts.get(mt)]
    if errors:
        print("Problems:")
        for e in dict.fromkeys(errors):
            print(f"  - {e}")
    if missing:
        print(f"FAIL: no data on required stream(s): {', '.join(missing)}")
        return 1
    if errors:
        print("FAIL: decode or sanity errors above")
        return 1
    print("PASS: hello, image, depth and IMU all received and decoded cleanly")
    return 0


if __name__ == "__main__":
    sys.exit(main())
