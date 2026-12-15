#!/usr/bin/env python3
"""Stop main.py on the ESP32 so mpremote can talk to it.

Once real STM32 data is flowing, mpremote alone often cannot break into
main.py. This resets the board and sends Ctrl-C during boot. Then use
mpremote with `resume`, e.g.:
    python3 stop_main.py && mpremote connect /dev/ttyUSB0 resume cp ../device/model.json :model.json + reset
"""
import sys
import time

import serial

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
s = serial.Serial()
s.port, s.baudrate, s.timeout = port, 115200, 0.05
s.dtr = s.rts = False
s.open()
s.rts = True          # EN low: reset
time.sleep(0.2)
s.rts = False
out = b""
t = time.time()
while time.time() - t < 3:
    s.write(b"\x03")
    out += s.read(2000)
s.close()
print("main.py stopped" if b">>>" in out else "no REPL prompt seen; try again")
