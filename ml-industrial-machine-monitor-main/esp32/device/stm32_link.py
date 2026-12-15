# UART link to the STM32: reads $LOG telemetry, sends $CMD,HALT / $CMD,RESUME.
# In SIMULATE mode a SimSTM32 produces the lines instead.
import config
from compat import asyncio, log

LOG_FIELDS = 12


def parse_line(line):
    """Parse one $LOG line into a sample dict, or return None if invalid."""
    if not line.startswith("$LOG,"):
        return None
    parts = line.strip().split(",")[1:]
    if len(parts) != LOG_FIELDS:
        return None
    try:
        sample = {
            "ms": int(parts[0]),
            "amps": float(parts[1]),
            "vib": float(parts[2]),
            "temp": int(parts[3]),
            "humid": int(parts[4]),
            "angles": [float(p) for p in parts[5:11]],
            "estop": int(parts[11]),
        }
    except ValueError:
        return None
    if sample["estop"] not in (0, 1, 2):
        return None
    return sample


class Link:
    def __init__(self, on_sample):
        self.on_sample = on_sample   # called with each valid sample dict
        self.uart = None
        self.sim = None
        self.bad = 0
        if config.SIMULATE:
            from sim import SimSTM32
            self.sim = SimSTM32()
            log("SIMULATE mode: fake STM32 data")
        else:
            from machine import UART
            self.uart = UART(config.UART_ID, baudrate=config.UART_BAUD,
                             rx=config.UART_RX_PIN, tx=config.UART_TX_PIN,
                             rxbuf=1024)
            log("UART%d rx=GPIO%d tx=GPIO%d %d baud" % (
                config.UART_ID, config.UART_RX_PIN, config.UART_TX_PIN,
                config.UART_BAUD))

    def _send(self, text):
        log("->", text.strip())
        if self.sim is not None:
            self.sim.command(text)
        else:
            self.uart.write(text.encode())

    def send_halt(self):
        self._send("$CMD,HALT\n")

    def send_resume(self):
        self._send("$CMD,RESUME\n")

    def send_move(self, angles):
        """Joint targets in degrees, same "<b,s,e,wp,wr,c>" line ROS sends."""
        self._send("<%s>\n" % ",".join("%d" % round(a) for a in angles))

    def _handle(self, raw):
        try:
            line = raw.decode() if isinstance(raw, bytes) else raw
        except Exception:
            self.bad += 1
            return
        sample = parse_line(line)
        if sample is None:
            if line.strip():
                self.bad += 1
            return
        try:
            self.on_sample(sample)
        except Exception as e:
            log("on_sample error:", e)

    async def run(self):
        if self.sim is not None:
            while True:
                self._handle(self.sim.step())
                await asyncio.sleep(0.1)
        # Real UART: poll without blocking and split into lines ourselves
        buf = b""
        while True:
            n = self.uart.any()
            chunk = self.uart.read(n) if n else None
            if chunk:
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    self._handle(line)
                if len(buf) > 256:      # no newline for too long: junk
                    buf = b""
            await asyncio.sleep(0.01)
