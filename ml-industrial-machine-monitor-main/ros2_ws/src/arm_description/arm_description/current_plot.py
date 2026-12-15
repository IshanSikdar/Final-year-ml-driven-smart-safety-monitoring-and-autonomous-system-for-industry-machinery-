#!/usr/bin/env python3
"""Live graph of the servo current from /arm/current (last 30 s).

Shows the measured current, the collision threshold (dashed red) and shades
the time when the STM32 reported a collision (/arm/collision).

    ros2 run arm_description current_plot [--ros-args -p threshold:=1.5]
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
from matplotlib.widgets import Button  # noqa: E402
from std_msgs.msg import Bool, Float32, String  # noqa: E402

WINDOW_S = 30.0


class CurrentPlot(Node):
    def __init__(self):
        super().__init__('current_plot')
        self.declare_parameter('threshold', 1.5)
        self.threshold = float(self.get_parameter('threshold').value)
        self.t0 = time.monotonic()
        self.lock = threading.Lock()
        self.data = collections.deque(maxlen=2000)     # (t, amps)
        self.hits = collections.deque(maxlen=200)      # t of collision samples
        self.collision = False
        self.create_subscription(Float32, '/arm/current', self.on_current, 10)
        self.create_subscription(Bool, '/arm/collision', self.on_collision, 10)
        self.pub_cmd = self.create_publisher(String, '/arm/command', 10)

    def send(self, text):
        self.pub_cmd.publish(String(data=text))
        self.get_logger().info(f'Sent {text}')

    def now(self):
        return time.monotonic() - self.t0

    def on_current(self, msg):
        with self.lock:
            t = self.now()
            self.data.append((t, msg.data))
            if self.collision:
                self.hits.append(t)

    def on_collision(self, msg):
        self.collision = msg.data


def main():
    rclpy.init()
    node = CurrentPlot()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    fig, ax = plt.subplots(figsize=(10, 4.5))
    fig.canvas.manager.set_window_title('Arm servo current')
    (line,) = ax.plot([], [], color='#2563eb', lw=1.8, label='Measured current')
    ax.axhline(node.threshold, color='#dc2626', ls='--', lw=1.2,
               label=f'Collision threshold ({node.threshold:.2f} A)')
    hit_dots = ax.scatter([], [], color='#f59e0b', s=14, zorder=3,
                          label='STM32 collision state')
    ax.set_xlabel('Time (s)')
    ax.set_ylabel('Current (A)')
    ax.grid(alpha=0.3)
    ax.legend(loc='upper left', fontsize=9)
    readout = ax.text(0.99, 0.95, '', transform=ax.transAxes, ha='right',
                      va='top', fontsize=13, fontweight='bold')

    def update(_):
        with node.lock:
            pts = list(node.data)
            hits = list(node.hits)
        t_now = node.now()
        x0 = max(0.0, t_now - WINDOW_S)
        ax.set_xlim(x0, max(WINDOW_S, t_now))
        if pts:
            xs, ys = zip(*pts)
            line.set_data(xs, ys)
            vis = [y for x, y in pts if x >= x0] or [0.0]
            ax.set_ylim(0, max(node.threshold * 1.2, max(vis) * 1.15, 0.5))
            last = ys[-1]
            readout.set_text(f'{last:.2f} A' + ('   COLLISION' if node.collision else ''))
            readout.set_color('#dc2626' if node.collision else '#111827')
            if hits:
                hy = [dict(pts).get(h, node.threshold) for h in hits]
                hit_dots.set_offsets(list(zip(hits, hy)))
        else:
            readout.set_text('waiting for /arm/current ...')
        return line, hit_dots, readout

    _anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)  # noqa: F841
    plt.tight_layout(rect=(0, 0.1, 1, 1))
    # Buttons below the plot. RESUME clears a collision or emergency stop.
    b_resume = Button(fig.add_axes((0.62, 0.015, 0.17, 0.06)), 'RESUME',
                      color='#bbf7d0', hovercolor='#86efac')
    b_stop = Button(fig.add_axes((0.81, 0.015, 0.17, 0.06)), 'STOP',
                    color='#fecaca', hovercolor='#fca5a5')
    b_resume.on_clicked(lambda _e: node.send('RESUME'))
    b_stop.on_clicked(lambda _e: node.send('HALT'))
    try:
        plt.show()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
