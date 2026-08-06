# main.py -- OpenMV AE3 wrist-camera streamer entry point
#
# Deploy to the AE3's /flash together with config.py, protocol.py and
# streamer.py.  main.py runs automatically on power-up.
#
# The LED is the only status indicator once USB is unplugged:
#   blue  breathing  -- bringing up Wi-Fi
#   green solid      -- Wi-Fi up, waiting for the recorder to connect
#   green blinking   -- streaming
#   red   blinking   -- fatal error, will reboot (see USB serial for why)

import asyncio
import gc
import time

import config
import streamer

try:
    from machine import LED
    _led_r, _led_g, _led_b = LED("LED_RED"), LED("LED_GREEN"), LED("LED_BLUE")
except (ImportError, ValueError, TypeError):
    _led_r = _led_g = _led_b = None


def _leds_off():
    for led in (_led_r, _led_g, _led_b):
        if led:
            try:
                led.off()
            except (OSError, AttributeError):
                pass


def _flash(led, times, on_ms=120, off_ms=200):
    if not led:
        time.sleep_ms(times * (on_ms + off_ms))
        return
    for _ in range(times):
        led.on()
        time.sleep_ms(on_ms)
        led.off()
        time.sleep_ms(off_ms)


def run():
    _leds_off()
    if _led_b:
        _led_b.on()
    print("[omv] OpenMV AE3 streamer starting -- camera_id=%s robot_id=%s"
          % (config.CAMERA_ID, config.ROBOT_ID))
    print("[omv] free memory at boot:", gc.mem_free())

    try:
        asyncio.run(streamer.main(config))
    finally:
        # MicroPython keeps the finished loop's task queue around; clear it or
        # the next asyncio.run() inherits cancelled tasks from this one.
        try:
            asyncio.new_event_loop()
        except AttributeError:
            pass
        _leds_off()


if __name__ == "__main__":
    backoff = config.WIFI_RETRY_S
    while True:
        try:
            run()
            # streamer.main() only returns if its task group unwinds, which
            # means something we cannot recover from in-place.
            print("[omv] streamer exited; restarting in %ds" % backoff)
        except KeyboardInterrupt:
            print("[omv] interrupted by user")
            _leds_off()
            break
        except Exception as e:
            # Deliberately broad: an unhandled exception here would leave the
            # wrist camera dark mid-episode.  Log it and come back up.
            import sys
            print("[omv] FATAL:", e)
            sys.print_exception(e)
            _leds_off()
            _flash(_led_r, 5)
        gc.collect()
        time.sleep(backoff)
        # Back off up to 30 s so a mis-typed SSID does not hammer the radio.
        backoff = min(30, backoff * 2)
