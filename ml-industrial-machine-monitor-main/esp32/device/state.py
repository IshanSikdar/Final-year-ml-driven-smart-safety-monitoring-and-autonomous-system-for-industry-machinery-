# Shared state: latest sample, ML result, a fixed-size history ring and an
# event log. One instance (STATE) is used by all tasks.
import config
from compat import ticks_ms, ticks_diff

STATE_NAMES = {0: "RUNNING", 1: "E-STOP", 2: "COLLISION (STM32)"}


class Ring:
    """Fixed-size history of (seq, amps, expected) for the chart."""

    def __init__(self, n):
        self.n = n
        self.seq = [0] * n
        self.amps = [0.0] * n
        self.exp = [0.0] * n
        self.count = 0          # total samples ever added

    def add(self, seq, amps, expected):
        i = self.count % self.n
        self.seq[i] = seq
        self.amps[i] = amps
        self.exp[i] = -1.0 if expected is None else expected
        self.count += 1

    def since(self, after_seq, limit):
        """Samples with seq > after_seq, oldest first, at most `limit`."""
        have = min(self.count, self.n)
        out = []
        start = self.count - have
        for k in range(start, self.count):
            i = k % self.n
            if self.seq[i] > after_seq:
                out.append([self.seq[i], round(self.amps[i], 3),
                            None if self.exp[i] < 0 else round(self.exp[i], 3)])
        if len(out) > limit:
            out = out[-limit:]
        return out


class State:
    def __init__(self):
        self.sample = None        # dict: ms, amps, vib, temp, humid, angles, estop
        self.seq = 0              # increases with every valid sample
        self.last_rx = None       # ticks_ms of the last valid sample
        self.bad_lines = 0
        self.ml = None            # dict from Detector.update()
        self.autostop = config.AUTOSTOP_DEFAULT
        self.autostop_fired = False
        self.mode = config.MODE_DEFAULT   # "manual" or "auto"
        self.cmd = None           # last joint targets sent by the dashboard
        self.history = Ring(config.HISTORY_LEN)
        self.events = []          # newest last, max 15
        self._prev_estop = 0
        self._prev_ml = "OK"

    def link_ok(self):
        return (self.last_rx is not None and
                ticks_diff(ticks_ms(), self.last_rx) < config.LINK_TIMEOUT_MS)

    def event(self, text):
        self.events.append([ticks_ms(), text])
        if len(self.events) > 15:
            self.events.pop(0)

    def add_sample(self, sample, ml):
        self.seq += 1
        self.sample = sample
        self.ml = ml
        self.last_rx = ticks_ms()
        self.history.add(self.seq, sample["amps"], ml["expected"])

        est = sample["estop"]
        if est != self._prev_estop:
            if est == 2:
                self.event("STM32 detected a collision at %.2f A, arm backed off"
                           % sample["amps"])
            elif est == 1:
                self.event("Emergency stop active")
            else:
                self.event("Arm running again")
                self.autostop_fired = False
            self._prev_estop = est
        if ml["status"] != self._prev_ml:
            if ml["status"] != "OK":
                self.event("ML: %s (score %.2f)" % (ml["status"], ml["score"]))
            self._prev_ml = ml["status"]


STATE = State()
