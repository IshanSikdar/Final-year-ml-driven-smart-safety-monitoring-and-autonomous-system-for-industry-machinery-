#!/usr/bin/env python3
"""Live graph of the DHT11 temperature and humidity (last 5 minutes).

The DHT11 updates once per second. 0 / 0 from the firmware means the sensor
is not answering (not wired, or 5 failed reads in a row).

    ros2 run arm_description env_plot
"""
import collections
import threading
import time

import matplotlib
matplotlib.use('QtAgg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FuncAnimation  # noqa: E402
import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import Float32  # noqa: E402

WINDOW_S = 300.0


class EnvPlot(Node):
    def __init__(self):
        super().__init__('env_plot')
        self.t0 = time.monotonic()
        self.lock = threading.Lock()
        self.temp = collections.deque(maxlen=4000)
        self.humid = collections.deque(maxlen=4000)
        self.last = [None, None]
        self.create_subscription(Float32, '/arm/temperature', self.on_temp, 10)
        self.create_subscription(Float32, '/arm/humidity', self.on_humid, 10)

    def now(self):
        return time.monotonic() - self.t0

    def _add(self, dq, idx, v):
        with self.lock:
            self.last[idx] = (self.now(), v)
            # Telemetry is 10 Hz but the DHT11 changes once a second: keep
            # one point per change or per second to keep the plot light
            if not dq or dq[-1][1] != v or self.now() - dq[-1][0] >= 1.0:
                dq.append((self.now(), v))

    def on_temp(self, m):
        self._add(self.temp, 0, m.data)

    def on_humid(self, m):
        self._add(self.humid, 1, m.data)


def main():
    rclpy.init()
    node = EnvPlot()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    fig.canvas.manager.set_window_title('DHT11 temperature & humidity')
    tl, = a1.plot([], [], c='#dc2626', lw=2, drawstyle='steps-post')
    hl, = a2.plot([], [], c='#2563eb', lw=2, drawstyle='steps-post')
    a1.set_ylabel('Temperature (°C)')
    a2.set_ylabel('Humidity (%)')
    a2.set_xlabel('Time (s)')
    for a in (a1, a2):
        a.grid(alpha=0.3)
    t_txt = a1.text(0.99, 0.92, '', transform=a1.transAxes, ha='right', va='top',
                    fontsize=20, fontweight='bold', color='#dc2626')
    h_txt = a2.text(0.99, 0.92, '', transform=a2.transAxes, ha='right', va='top',
                    fontsize=20, fontweight='bold', color='#2563eb')
    status = fig.text(0.01, 0.985, '', ha='left', va='top', fontsize=11,
                      fontweight='bold')

    def update(_):
        with node.lock:
            tp, hm, last = list(node.temp), list(node.humid), list(node.last)
        t_now = node.now()
        x0 = max(0.0, t_now - WINDOW_S)
        a2.set_xlim(x0, max(60.0, t_now))
        if last[0] is None:
            status.set_text('waiting for /arm/temperature ... (is ROS running?)')
            status.set_color('#b45309')
            return []
        temp_v, hum_v = last[0][1], (last[1][1] if last[1] else 0.0)
        if temp_v == 0 and hum_v == 0:
            status.set_text('DHT11 not answering: check VCC / GND / DATA on A1 (PA1)')
            status.set_color('#dc2626')
        else:
            status.set_text('DHT11 OK')
            status.set_color('#15803d')
        for line, pts, ax, lo_floor, txt, unit, v in (
                (tl, tp, a1, 5, t_txt, '°C', temp_v),
                (hl, hm, a2, 10, h_txt, '%', hum_v)):
            good = [(x, y) for x, y in pts if y > 0]   # hide 0 = no reading
            if good:
                xs, ys = zip(*good)
                line.set_data(list(xs) + [t_now], list(ys) + [ys[-1]])
                vis = [y for x, y in good if x >= x0] or [ys[-1]]
                lo, hi = min(vis), max(vis)
                pad = max(lo_floor / 2, (hi - lo) * 0.3)
                ax.set_ylim(lo - pad, hi + pad)
            txt.set_text('—' if v == 0 else '%.0f %s' % (v, unit))
        return []

    _anim = FuncAnimation(fig, update, interval=500, cache_frame_data=False)  # noqa: F841
    plt.tight_layout(rect=(0, 0, 1, 0.96))
    try:
        plt.show()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
