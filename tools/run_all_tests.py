#!/usr/bin/env python3
"""Run every off-hardware test in one go.

    py tools/run_all_tests.py

Covers:
  1. protocol conformance   device/protocol.py vs the host mirror
  2. web interface          device/webui.py under CPython
  3. device integration     the real streamer.py against mocked hardware
  4. client stack           probe.py against the device simulator
  5. browser relay          viewer_server.py + the WebSocket path

None of this touches the camera. To test real hardware, flash device/ and run
    py tools/probe.py --host <camera-ip>
"""

import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
PKG = os.path.join(ROOT, "client", "ros2_ws", "src", "openmv_ae3_bridge")
PY = sys.executable

SIM_PORT = 8281
VIEW_PORT = 8280


def banner(n, title):
    print(f"\n{'=' * 70}\n[{n}] {title}\n{'=' * 70}", flush=True)


def run(cmd, cwd=None, timeout=300):
    proc = subprocess.run(cmd, cwd=cwd, timeout=timeout,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          text=True, errors="replace")
    tail = proc.stdout.strip().splitlines()
    for line in tail[-14:]:
        print("   " + line)
    return proc.returncode == 0


def main():
    results = {}

    banner(1, "Protocol conformance (device encoder vs host decoder)")
    results["protocol"] = run([PY, os.path.join(HERE, "test_protocol.py")])

    banner(2, "On-board web interface (device/webui.py)")
    results["webui"] = run([PY, os.path.join(HERE, "test_webui.py")])

    banner(3, "Device integration (real streamer.py, mocked hardware)")
    results["streamer"] = run([PY, os.path.join(HERE, "test_streamer.py")])

    banner(4, "Client stack against the device simulator")
    sim = subprocess.Popen(
        [PY, os.path.join(HERE, "fake_camera.py"),
         "--port", str(SIM_PORT), "--no-beacon",
         "--width", "320", "--height", "200", "--fps", "15",
         "--tags", "--audio"],
        stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    viewer = None
    try:
        time.sleep(2.5)
        results["probe"] = run(
            [PY, os.path.join(HERE, "probe.py"),
             "--host", "127.0.0.1", "--port", str(SIM_PORT), "--seconds", "5"])

        banner(5, "Browser relay (viewer_server.py + WebSocket)")
        viewer = subprocess.Popen(
            [PY, "-m", "openmv_ae3_bridge.viewer_server",
             "--host", "127.0.0.1", "--port", str(SIM_PORT),
             "--http-port", str(VIEW_PORT)],
            cwd=PKG, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
        time.sleep(3.0)
        results["viewer"] = run(
            [PY, os.path.join(HERE, "test_viewer.py"),
             "--url", f"http://127.0.0.1:{VIEW_PORT}", "--seconds", "5"])
    finally:
        for proc in (viewer, sim):
            if proc is not None:
                proc.terminate()
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()

    print(f"\n{'=' * 70}\nSUMMARY\n{'=' * 70}")
    for name, ok in results.items():
        print(f"  {'PASS' if ok else 'FAIL'}  {name}")
    failed = [n for n, ok in results.items() if not ok]
    if failed:
        print(f"\n{len(failed)} suite(s) failed: {', '.join(failed)}")
        return 1
    print("\nAll suites passed.")
    print("Note: this exercises no real hardware. Flash device/ and run")
    print("  py tools/probe.py --host <camera-ip>")
    print("to validate the camera itself.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
