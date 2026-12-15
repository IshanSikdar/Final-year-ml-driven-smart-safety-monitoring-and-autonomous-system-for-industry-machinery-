# Small helpers so the same code runs on MicroPython (ESP32) and on CPython
# (laptop tests).
import time

try:
    import asyncio
except ImportError:  # Old MicroPython
    import uasyncio as asyncio  # noqa: F401

if hasattr(time, "ticks_ms"):
    def ticks_ms():
        return time.ticks_ms()

    def ticks_diff(a, b):
        return time.ticks_diff(a, b)
else:
    def ticks_ms():
        return int(time.monotonic() * 1000)

    def ticks_diff(a, b):
        return a - b


def log(*args):
    print("[{:>8}]".format(ticks_ms()), *args)
