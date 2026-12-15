# Fake STM32 for SIMULATE mode and for making test logs on the laptop.
# Produces the same $LOG lines as the real firmware, including its collision
# reflex (estop = 2 when current > 1.5 A for 3 samples at 10 Hz).
import math
import random

DEG = math.pi / 180.0
MAX_STEP = 10.0          # deg per 100 ms sample = 100 deg/s, like the firmware
STM32_THRESH_A = 1.5
JOINT_COST = (0.0015, 0.0025, 0.0020, 0.0008, 0.0006, 0.0005)  # A per deg/s


class SimSTM32:
    def __init__(self, seed=None, collisions=True):
        if seed is not None:
            random.seed(seed)
        self.ms = 1000
        self.angles = [90.0, 90.0, 90.0, 90.0, 90.0, 0.0]
        self.target = list(self.angles)
        self.estop = 0
        self.collisions = collisions
        self.hit = 0             # samples of collision left
        self.hit_amps = 0.0
        self.over = 0
        self.hold_until = 0
        self.next_hit_ms = 15000
        self.hits_injected = 0   # soft and hard alternate, soft first
        self.amps = 0.15
        self.external = False    # True once the dashboard sends moves

    def command(self, line):
        line = line.strip()
        if line.startswith("$CMD,HALT"):
            self.estop = 1
            self.target = list(self.angles)
        elif line.startswith("$CMD,RESUME"):
            self.estop = 0
            self.over = 0
        elif line.startswith("<") and line.endswith(">") and self.estop == 0:
            try:
                v = [float(x) for x in line[1:-1].split(",")]
            except ValueError:
                return
            if len(v) == 6:
                self.target = [max(0.0, min(180.0, a)) for a in v]
                self.external = True

    def _new_targets(self):
        for i in range(6):
            if random.random() < 0.5:
                lo, hi = (0, 90) if i == 5 else (30, 150)
                self.target[i] = lo + random.random() * (hi - lo)

    def step(self):
        """Advance 100 ms and return one $LOG line (with newline)."""
        self.ms += 100
        speeds = [0.0] * 6
        if self.estop == 0:
            if all(abs(self.target[i] - self.angles[i]) < 0.5 for i in range(6)):
                if not self.external and random.random() < 0.15:
                    self._new_targets()
            for i in range(6):
                d = self.target[i] - self.angles[i]
                d = max(-MAX_STEP, min(MAX_STEP, d))
                self.angles[i] += d
                speeds[i] = abs(d) * 10.0
        elif self.estop == 2 and self.ms >= self.hold_until:
            self.estop = 0      # Sim only: auto RESUME so the demo keeps going

        s = (self.angles[1] - 90.0) * DEG
        e = (self.angles[2] - 90.0) * DEG
        amps = 0.12 + 0.30 * abs(math.sin(s)) + 0.15 * abs(math.sin(s + e))
        for i in range(6):
            amps += JOINT_COST[i] * speeds[i]
        if self.estop == 1:
            amps = 0.03      # servos limp
        amps += random.gauss(0.0, 0.03) if hasattr(random, "gauss") else \
            (random.random() - 0.5) * 0.1

        # Fake collision while an MG995 joint moves. Alternates a soft hit
        # (below the STM32 fixed threshold) and a hard one (above it).
        moving = speeds[0] + speeds[1] + speeds[2] > 20
        if self.collisions and self.estop == 0 and self.hit == 0 \
                and moving and self.ms >= self.next_hit_ms:
            self.hit = 6
            soft = self.hits_injected % 2 == 0
            self.hits_injected += 1
            self.hit_amps = 0.5 if soft else 1.2
            self.next_hit_ms = self.ms + 20000 + int(random.random() * 10000)
        if self.hit > 0:
            amps += self.hit_amps
            self.hit -= 1
        amps = max(0.0, amps)
        self.amps = amps

        # Firmware reflex
        if self.estop == 0:
            self.over = self.over + 1 if amps > STM32_THRESH_A else 0
            if self.over >= 3:
                self.estop = 2
                self.hold_until = self.ms + 4000
                for i in range(6):
                    d = self.target[i] - self.angles[i]
                    if abs(d) > 0.05:
                        self.angles[i] += -8.0 if d > 0 else 8.0
                    self.target[i] = self.angles[i]

        a = self.angles
        return "$LOG,%d,%.3f,%.3f,%d,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d\n" % (
            self.ms, amps, 0.02 + speeds[0] / 5000.0, 27, 55,
            a[0], a[1], a[2], a[3], a[4], a[5], self.estop)
