# ESP32 arm monitor: Wi-Fi hotspot + dashboard + collision detection.
# Runs automatically on boot (MicroPython runs main.py after boot.py), and
# keeps itself running:
#   - Wi-Fi is started ONCE and re-enabled if it ever goes down. (Before,
#     every crash restarted the hotspot, which kicked all phones off, and then
#     failed to re-open port 80: an endless disconnect loop until RESET.)
#   - Each background job is supervised: if it raises, it is logged and
#     restarted after 1 s, without touching Wi-Fi or the web server.
#   - Anything that still escapes does a clean full reboot (machine.reset).
#   - Errors are appended to crash.log on the ESP32 (http://192.168.4.1/crash.log).
import gc
import random

import config
from compat import asyncio, log, ticks_ms, ticks_diff
from anomaly import Detector
from state import STATE
from stm32_link import Link
import web

CRASH_LOG = "crash.log"
CRASH_LOG_MAX = 3000          # bytes kept


def note_crash(where, err):
    msg = "[%d] %s: %r" % (ticks_ms(), where, err)
    log("ERROR", msg)
    try:
        try:
            with open(CRASH_LOG) as f:
                old = f.read()
        except OSError:
            old = ""
        old = (old + msg + "\n")[-CRASH_LOG_MAX:]
        with open(CRASH_LOG, "w") as f:
            f.write(old)
    except Exception:
        pass


class App:
    def __init__(self):
        self.detector = Detector()
        self.link = Link(self.on_sample)
        log("Detector:", self.detector.model_name())

    def on_sample(self, sample):
        ml = self.detector.update(sample)
        STATE.add_sample(sample, ml)
        # Auto-stop: only when the arm is running normally. If the STM32 has
        # already done its own collision reflex (estop 2) the arm is holding
        # position, which is safer than a HALT (limp servos).
        if (STATE.autostop and not STATE.autostop_fired
                and sample["estop"] == 0
                and ml["over"] >= config.AUTOSTOP_CONFIRM):
            STATE.autostop_fired = True
            self.link.send_halt()
            STATE.event("AUTO-STOP: ML detected a collision, HALT sent")

    def move(self, angles):
        """Send joint targets (clamped to the slider ranges)."""
        out = []
        for i in range(6):
            lo, hi = config.SLIDER_RANGES[i]
            out.append(round(max(lo, min(hi, angles[i]))))
        STATE.cmd = out
        self.link.send_move(out)

    async def automate(self):
        """Automate mode: move to a random safe pose every few seconds.
        Pauses while the arm is stopped, holding after a collision, or the
        STM32 link is down. The ML detector keeps running the whole time."""
        next_ms = ticks_ms()
        while True:
            await asyncio.sleep(0.25)
            s = STATE.sample
            if (STATE.mode != "auto" or s is None or s["estop"] != 0
                    or not STATE.link_ok()):
                next_ms = ticks_ms()
                continue
            if ticks_diff(ticks_ms(), next_ms) < 0:
                continue
            pose = list(s["angles"])
            for i in range(6):
                if STATE.cmd is None or random.random() < 0.6:
                    lo, hi = config.AUTO_RANGES[i]
                    pose[i] = lo + random.random() * (hi - lo)
            self.move(pose)
            lo, hi = config.AUTO_PERIOD_MS
            next_ms = ticks_ms() + lo + int(random.random() * (hi - lo))


AP = None


def start_wifi():
    global AP
    try:
        import network
    except ImportError:
        log("No network module (laptop test): skipping Wi-Fi")
        return
    network.WLAN(network.STA_IF).active(False)   # AP only: no channel hopping
    ap = network.WLAN(network.AP_IF)
    ap.active(True)
    ap.config(essid=config.AP_SSID, password=config.AP_PASSWORD,
              authmode=network.AUTH_WPA2_PSK)   # WPA2 only: newer phones
                                                 # reject mixed WPA1/WPA2
    for opt in ({"max_clients": 6}, {"pm": getattr(ap, "PM_NONE", 0)}):
        try:
            ap.config(**opt)    # optional: not every firmware has these
        except Exception:
            pass
    AP = ap
    log("Wi-Fi hotspot '%s' up, open http://%s" % (config.AP_SSID,
                                                   ap.ifconfig()[0]))


async def supervise(name, fn):
    """Run fn() forever; if it raises, log it and start it again."""
    while True:
        try:
            await fn()
        except Exception as e:
            note_crash(name, e)
            STATE.event("Recovered from an error in %s" % name)
        await asyncio.sleep(1)


async def housekeeping():
    while True:
        gc.collect()
        if AP is not None and not AP.active():
            note_crash("wifi", "hotspot was down, restarting it")
            start_wifi()
        await asyncio.sleep(5)


async def main():
    app = App()
    await web.serve(app)
    asyncio.create_task(housekeeping())
    asyncio.create_task(supervise("automate", app.automate))
    if AP is not None:
        asyncio.create_task(supervise("dns", lambda: web.dns_server(AP.ifconfig()[0])))
    await supervise("stm32 link", app.link.run)     # runs forever


def boot_event():
    try:
        import machine
        causes = {getattr(machine, k, -99): k for k in
                  ("PWRON_RESET", "HARD_RESET", "WDT_RESET",
                   "DEEPSLEEP_RESET", "SOFT_RESET")}
        cause = causes.get(machine.reset_cause(), str(machine.reset_cause()))
    except Exception:
        cause = "laptop test"
    STATE.event("ESP32 started (%s)" % cause)


def run():
    start_wifi()
    boot_event()
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        log("Stopped by user")
        raise
    except Exception as e:
        note_crash("main", e)
    # Something escaped every guard: reboot cleanly (Wi-Fi comes back too)
    import time
    time.sleep(1)
    try:
        import machine
        machine.reset()
    except ImportError:
        raise SystemExit(1)


run()
