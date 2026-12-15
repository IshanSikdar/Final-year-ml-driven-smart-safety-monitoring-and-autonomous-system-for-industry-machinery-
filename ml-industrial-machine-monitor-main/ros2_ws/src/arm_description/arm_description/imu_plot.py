#!/usr/bin/env python3
"""Live 6-axis graph of the MPU6050 on the wrist (/arm/imu, last 10 s).

Three panels:
  1. Acceleration X/Y/Z in g (gravity shows as ~1 g on the axis pointing down)
  2. Rotation speed X/Y/Z in deg/s (gyro)
  3. Tilt: roll and pitch in degrees (complementary filter of accel + gyro),
     plus vibration = | |a| - 1 g |

    ros2 run arm_description imu_plot
"""
import collections
import math
import threading
import time

import matplotlib
matplotlib.use('QtAgg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FuncAnimation  # noqa: E402
import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402

WINDOW_S = 10.0
G = 9.80665
COLORS = ('#dc2626', '#16a34a', '#2563eb')   # X red, Y green, Z blue


class ImuPlot(Node):
    def __init__(self):
        super().__init__('imu_plot')
        self.t0 = time.monotonic()
        self.lock = threading.Lock()
        self.buf = collections.deque(maxlen=1500)  # (t, ax, ay, az, gx, gy, gz, roll, pitch, vib)
        self.roll = None
        self.pitch = None
        self.last_t = None
        self.create_subscription(Imu, '/arm/imu', self.on_imu, 50)

    def on_imu(self, m):
        t = time.monotonic() - self.t0
        ax, ay, az = (m.linear_acceleration.x / G, m.linear_acceleration.y / G,
                      m.linear_acceleration.z / G)
        r2d = 180.0 / math.pi
        gx, gy, gz = (m.angular_velocity.x * r2d, m.angular_velocity.y * r2d,
                      m.angular_velocity.z * r2d)
        # Tilt from gravity, smoothed with the gyro (complementary filter)
        acc_roll = math.degrees(math.atan2(ay, az))
        acc_pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
        if self.roll is None or self.last_t is None or t - self.last_t > 0.5:
            self.roll, self.pitch = acc_roll, acc_pitch
        else:
            dt = t - self.last_t
            k = 0.96
            self.roll = k * (self.roll + gx * dt) + (1 - k) * acc_roll
            self.pitch = k * (self.pitch + gy * dt) + (1 - k) * acc_pitch
        self.last_t = t
        vib = abs(math.sqrt(ax * ax + ay * ay + az * az) - 1.0)
        with self.lock:
            self.buf.append((t, ax, ay, az, gx, gy, gz, self.roll, self.pitch, vib))


def main():
    rclpy.init()
    node = ImuPlot()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    fig, (a1, a2, a3) = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    fig.canvas.manager.set_window_title('Wrist MPU6050 (6-axis)')
    acc = [a1.plot([], [], c=c, lw=1.5, label=n)[0] for c, n in zip(COLORS, 'XYZ')]
    gyr = [a2.plot([], [], c=c, lw=1.5, label=n)[0] for c, n in zip(COLORS, 'XYZ')]
    roll_l, = a3.plot([], [], c='#9333ea', lw=1.8, label='Roll')
    pitch_l, = a3.plot([], [], c='#ea580c', lw=1.8, label='Pitch')
    a3b = a3.twinx()
    vib_l, = a3b.plot([], [], c='#6b7280', lw=1, alpha=0.7, label='Vibration (g)')
    a1.set_ylabel('Acceleration (g)')
    a2.set_ylabel('Rotation (deg/s)')
    a3.set_ylabel('Tilt (deg)')
    a3b.set_ylabel('Vibration (g)')
    a3.set_xlabel('Time (s)')
    for ax_ in (a1, a2, a3):
        ax_.grid(alpha=0.3)
    a1.legend(loc='upper left', ncol=3, fontsize=9)
    a2.legend(loc='upper left', ncol=3, fontsize=9)
    a3.legend(handles=[roll_l, pitch_l, vib_l], loc='upper left', ncol=3, fontsize=9)
    status = fig.text(0.99, 0.985, '', ha='right', va='top', fontsize=11,
                      fontweight='bold')

    def update(_):
        with node.lock:
            rows = list(node.buf)
        t_now = time.monotonic() - node.t0
        x0 = max(0.0, t_now - WINDOW_S)
        a3.set_xlim(x0, max(WINDOW_S, t_now))
        if not rows:
            status.set_text('waiting for /arm/imu ... (is the MPU6050 wired?)')
            status.set_color('#b45309')
            return []
        cols = list(zip(*rows))
        t = cols[0]
        for i, ln in enumerate(acc):
            ln.set_data(t, cols[1 + i])
        for i, ln in enumerate(gyr):
            ln.set_data(t, cols[4 + i])
        roll_l.set_data(t, cols[7])
        pitch_l.set_data(t, cols[8])
        vib_l.set_data(t, cols[9])

        vis = [r for r in rows if r[0] >= x0] or rows[-1:]

        def lim(ax_, idx, floor):
            vals = [r[i] for r in vis for i in idx]
            m = max(floor, max(abs(v) for v in vals) * 1.15)
            ax_.set_ylim(-m, m)
        lim(a1, (1, 2, 3), 1.2)
        lim(a2, (4, 5, 6), 30.0)
        lim(a3, (7, 8), 45.0)
        a3b.set_ylim(0, max(0.2, max(r[9] for r in vis) * 1.2))

        age = t_now - rows[-1][0]
        r = rows[-1]
        if age > 1.0:
            status.set_text('no IMU data for %.0f s' % age)
            status.set_color('#dc2626')
        else:
            status.set_text('roll %+.0f°  pitch %+.0f°  vibration %.3f g'
                            % (r[7], r[8], r[9]))
            status.set_color('#111827')
        return []

    _anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)  # noqa: F841
    plt.tight_layout(rect=(0, 0, 1, 0.97))
    try:
        plt.show()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
