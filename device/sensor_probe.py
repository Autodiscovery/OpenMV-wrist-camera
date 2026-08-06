# sensor_probe.py -- what can this AE3 actually capture?
#
# Standalone diagnostic. Copy to /flash and run it from the OpenMV IDE (or
# import it from the REPL); it does not need the rest of the streamer.
#
#     import sensor_probe
#
# It walks pixel format x frame size x buffer count, actually takes a frame in
# each combination, and prints a table of what worked. Run this once per board
# and put the winning combination in config.py -- it beats guessing from the
# datasheet, which lists sensor modes rather than what the driver plus the
# available frame-buffer memory can really deliver.

import gc
import time

import csi

PIXFORMATS = (
    ("RGB565", csi.RGB565, 2),
    ("GRAYSCALE", csi.GRAYSCALE, 1),
    ("BAYER", csi.BAYER, 1),
)

# On the AE3 the standard names map to the PAG7936's native 16:10 modes:
# csi.HD is 1280x800, csi.VGA is 640x400, csi.QVGA is 320x200. Raw (w, h)
# tuples are rejected by this driver, but they are probed anyway so the table
# records that fact rather than assuming it.
SIZES = (
    ("csi.HD", csi.HD),
    ("csi.VGA", getattr(csi, "VGA", None)),
    ("csi.QVGA", getattr(csi, "QVGA", None)),
    ("csi.QQVGA", getattr(csi, "QQVGA", None)),
    ("(1280,800)", (1280, 800)),
    ("(640,400)", (640, 400)),
    ("(320,200)", (320, 200)),
)

# None = never call framebuffers(). That is the documented AE3 path, and a
# *failed* framebuffers() call poisons the pool so that every later snapshot
# fails at any size -- which is why each combination below gets a brand new CSI
# object rather than sharing one.
BUFFERS = (None, 1, 2, 3)

FFLUSH = (True, False)


def line(char="-", n=78):
    print(char * n)


def try_combo(fflush, fmt_name, fmt, bpp, size_name, size, nbuf):
    """Configure and actually capture, in isolation. Returns (ok, detail)."""
    try:
        cam = csi.CSI(fflush=fflush)
    except Exception as e:
        return False, "CSI(fflush=%s): %s" % (fflush, e)
    try:
        cam.reset()
    except Exception as e:
        return False, "reset: %s" % e
    try:
        cam.pixformat(fmt)
    except Exception as e:
        return False, "pixformat: %s" % e
    try:
        cam.framesize(size)
    except Exception as e:
        return False, "framesize: %s" % e
    if nbuf is not None:
        try:
            cam.framebuffers(nbuf)
        except Exception as e:
            return False, "framebuffers(%d): %s" % (nbuf, e)
    try:
        w, h = cam.width(), cam.height()
    except Exception as e:
        return False, "size query: %s" % e

    # The real test: can it produce a frame?
    try:
        img = cam.snapshot()
    except Exception as e:
        return False, "snapshot: %s (would need %d KB/frame)" % (
            e, w * h * bpp // 1024)
    if img is None:
        return False, "snapshot returned None"

    # And can it sustain one? A single frame can succeed where the rotation
    # through multiple buffers does not.
    t0 = time.ticks_ms()
    frames = 0
    try:
        while frames < 10 and time.ticks_diff(time.ticks_ms(), t0) < 1500:
            if cam.snapshot() is not None:
                frames += 1
    except Exception as e:
        return False, "sustained capture failed after %d frames: %s" % (frames, e)
    dt = time.ticks_diff(time.ticks_ms(), t0) / 1000.0
    fps = frames / dt if dt > 0 else 0.0
    return True, "%dx%d  %d KB/frame  ~%.1f fps  free %d" % (
        w, h, w * h * bpp // 1024, fps, gc.mem_free())


def baseline():
    """The documented AE3 example, exactly as published, run first and alone.

    If this fails, nothing below is meaningful and the problem is the board or
    the firmware rather than any choice this project has made.
    """
    line("=")
    print("BASELINE: the quickref example verbatim")
    line("=")
    try:
        cam = csi.CSI()
        cam.reset()
        cam.pixformat(csi.RGB565)
        cam.framesize(csi.HD)
        cam.snapshot(time=2000)
        img = cam.snapshot()
        print("  OK   %dx%d, %d bytes -- the documented path works"
              % (img.width(), img.height(), img.size()))
        return True
    except Exception as e:
        print("  FAIL %s" % e)
        print("  The published example does not run on this board. Report this")
        print("  line to OpenMV along with the firmware banner.")
        return False
    finally:
        gc.collect()


def run():
    print()
    line("=")
    print("OpenMV AE3 sensor capability probe")
    line("=")
    print("free heap at start:", gc.mem_free())
    print()

    base_ok = baseline()
    print()

    working = []
    for fflush in FFLUSH:
        for fmt_name, fmt, bpp in PIXFORMATS:
            line()
            print("pixformat %s, fflush=%s" % (fmt_name, fflush))
            line()
            for size_name, size in SIZES:
                if size is None:
                    continue
                for nbuf in BUFFERS:
                    label = "%-10s %-11s buffers=%-9s" % (
                        fmt_name, size_name,
                        "untouched" if nbuf is None else nbuf)
                    ok, detail = try_combo(fflush, fmt_name, fmt, bpp,
                                           size_name, size, nbuf)
                    print("  %s %s %s"
                          % (label, "OK  " if ok else "FAIL", detail))
                    gc.collect()
                    if ok:
                        working.append((fmt_name, size_name, nbuf, fflush,
                                        detail))
                        # One working buffer count per size is enough.
                        break

    print()
    line("=")
    if not working:
        print("NOTHING WORKED -- capture failed in every combination.")
        print("Baseline example: %s" % ("OK" if base_ok else "also failed"))
        print("Check the camera module is seated, then report this output.")
    else:
        print("WORKING COMBINATIONS (best first):")
        for fmt_name, size_name, nbuf, fflush, detail in working:
            print("  %-10s %-11s buffers=%-9s fflush=%-5s %s"
                  % (fmt_name, size_name,
                     "untouched" if nbuf is None else nbuf, fflush, detail))
        fmt_name, size_name, nbuf, fflush, detail = working[0]
        print()
        print("Suggested config.py for the largest mode that captured:")
        print("  PIXFORMAT = %r" % fmt_name)
        print("  # framesize %s -> use the WIDTH/HEIGHT from the detail above"
              % size_name)
        print("  FRAMEBUFFERS = %s"
              % ("None  # do not call framebuffers()" if nbuf is None
                 else nbuf))
        print("  IDE_PREVIEW = %s" % fflush)
        print("  ALLOW_SENSOR_FALLBACK = False  # once pinned, fail loudly")
    line("=")
    print()
    return working


if __name__ == "__main__":
    run()
else:
    run()
