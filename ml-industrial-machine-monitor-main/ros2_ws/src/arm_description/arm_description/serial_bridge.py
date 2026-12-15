#!/usr/bin/env python3
r"""
Bridge between ROS 2 and the STM32 arm controller over serial.

Out: /joint_states is sent as ``<b,s,e,wp,wr,c>\n``, each value in degrees
(0-180).

In: the firmware sends ``$LOG,ms,amps,vib,temp,humid,a0..a5,estop\n`` at
10 Hz. It is published on /arm/current, /arm/vibration,
/arm/servo_angles, /arm/estop and /arm/collision, and written to a CSV file
when ``log_dir`` is set. The estop field is 0 = running, 1 = emergency stop,
2 = collision detected (arm backed off and is holding).

Control: publish a String on /arm/command to send RESUME, HALT or
THRESH <amps> to the firmware, e.g.
``ros2 topic pub --once /arm/command std_msgs/String "data: RESUME"``.
"""
import csv
from datetime import datetime
import math
import os
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from sensor_msgs.msg import Imu, JointState

import serial

from std_msgs.msg import Bool, Float32, String

# URDF joint names, in the order the firmware expects them.
REVOLUTE_JOINTS = [
    'joint_base',
    'joint_shoulder',
    'joint_elbow',
    'joint_wrist_pitch',
    'joint_wrist_roll',
]
CLAW_JOINT = 'joint_claw'
CLAW_MAX_TRAVEL_M = 0.03  # Matches the URDF upper limit of joint_claw
SERVO_NAMES = ['base', 'shoulder', 'elbow', 'wrist_pitch', 'wrist_roll', 'claw']
LOG_FIELDS = 12  # After '$LOG': ms, amps, vib, temp, humid, 6 angles, estop


def clamp_deg(value):
    """Clamp an angle to the servo range [0, 180] degrees."""
    return max(0.0, min(180.0, value))


def rad_to_deg(rad_val):
    """Map a URDF angle in [-pi/2, +pi/2] rad to a servo angle in [0, 180] deg."""
    return clamp_deg(math.degrees(rad_val) + 90.0)


def claw_to_deg(metres):
    """Map prismatic claw travel in [0, 0.03] m to a servo angle in [0, 180] deg."""
    return clamp_deg(metres / CLAW_MAX_TRAVEL_M * 180.0)


class ArmSerialBridge(Node):
    """ROS 2 node that sends servo commands and receives arm telemetry."""

    def __init__(self):
        """Open the serial port, subscribe, and start reading telemetry."""
        super().__init__('arm_serial_bridge')

        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('log_dir', '')
        self._port = self.get_parameter('port').value
        self._baud = self.get_parameter('baud').value
        log_dir = self.get_parameter('log_dir').value

        self._warned_missing = set()
        self._rx_buf = b''
        self._last_cmd = [float('nan')] * len(SERVO_NAMES)
        self._bad_lines = 0
        self._ignore_until = 0.0
        self._next_connect_try = 0.0

        self.ser = None
        self._connect()

        self.pub_current = self.create_publisher(Float32, '/arm/current', 10)
        self.pub_vibration = self.create_publisher(Float32, '/arm/vibration', 10)
        self.pub_estop = self.create_publisher(Bool, '/arm/estop', 10)
        self.pub_angles = self.create_publisher(JointState, '/arm/servo_angles', 10)
        # The real arm pose (from STM32 telemetry) with URDF joint names and
        # units. RViz uses it in web mode, when no slider window publishes
        # /joint_states. A separate topic: publishing on /joint_states would
        # loop back into joint_callback as servo commands.
        self.pub_measured = self.create_publisher(
            JointState, '/arm/joint_states_measured', 10)
        self.pub_collision = self.create_publisher(Bool, '/arm/collision', 10)
        self.declare_parameter('imu_frame', 'claw_base')
        self._imu_frame = self.get_parameter('imu_frame').value
        self.pub_imu = self.create_publisher(Imu, '/arm/imu', 20)
        # DHT11; 0/0 from the firmware means "sensor not answering"
        self.pub_temp = self.create_publisher(Float32, '/arm/temperature', 10)
        self.pub_humid = self.create_publisher(Float32, '/arm/humidity', 10)
        self._was_collision = False

        self._csv_file = None
        self._csv = None
        if log_dir:
            self._open_csv(os.path.expanduser(log_dir))

        self.sub = self.create_subscription(
            JointState, '/joint_states', self.joint_callback, 10)
        self.sub_cmd = self.create_subscription(
            String, '/arm/command', self.command_callback, 10)
        self.rx_timer = self.create_timer(0.02, self.read_serial)

    def _open_csv(self, log_dir):
        """Start a new timestamped CSV file in log_dir."""
        os.makedirs(log_dir, exist_ok=True)
        name = datetime.now().strftime('arm_log_%Y%m%d_%H%M%S.csv')
        path = os.path.join(log_dir, name)
        self._csv_file = open(path, 'w', newline='')
        self._csv = csv.writer(self._csv_file)
        self._csv.writerow(
            ['host_time_s', 'mcu_ms', 'current_a', 'vibration_g', 'temp_c',
             'humidity_pct']
            + [f'angle_{n}_deg' for n in SERVO_NAMES]
            + [f'cmd_{n}_deg' for n in SERVO_NAMES]
            + ['estop'])
        self.get_logger().info(f'Logging telemetry to {path}')

    def _connect(self):
        """Try to open the serial port. Returns True when connected."""
        self._next_connect_try = time.monotonic() + 1.0
        try:
            self.ser = serial.Serial(self._port, self._baud, timeout=0)
            self.ser.reset_input_buffer()
        except (serial.SerialException, OSError) as e:
            self.ser = None
            self.get_logger().warn(
                f'STM32 not available on {self._port} ({e}); retrying every 1 s',
                throttle_duration_sec=10.0)
            return False
        self._rx_buf = b''
        # The ST-LINK buffers telemetry while the port is closed; skip that
        # stale backlog so logs start with live readings.
        self._ignore_until = time.monotonic() + 1.0
        self.get_logger().info(
            f'Connected to STM32 on {self._port} at {self._baud} baud')
        return True

    def _disconnect(self, reason):
        """Close a port that failed (e.g. USB unplugged) so it can reopen."""
        self.get_logger().error(f'Lost STM32 connection: {reason}. Reconnecting...')
        try:
            self.ser.close()
        except (serial.SerialException, OSError):
            pass
        self.ser = None

    def read_serial(self):
        """Read whatever bytes have arrived and handle each full line."""
        if self.ser is None:
            if time.monotonic() >= self._next_connect_try:
                self._connect()
            return
        try:
            waiting = self.ser.in_waiting
            if waiting:
                self._rx_buf += self.ser.read(waiting)
        except (serial.SerialException, OSError) as e:
            self._disconnect(e)
            return

        while b'\n' in self._rx_buf:
            line, self._rx_buf = self._rx_buf.split(b'\n', 1)
            self.handle_line(line.decode('ascii', errors='replace').strip())
        if len(self._rx_buf) > 512:  # No newline for a long time: drop junk
            self._rx_buf = b''

    def handle_line(self, line):
        """Parse one $LOG or $IMU telemetry line, publish it and log it."""
        if time.monotonic() < self._ignore_until:
            return
        if line.startswith('$IMU,'):
            self.handle_imu(line)
            return
        if line.startswith('$DHT,'):
            # DHT11 diagnostics: err,idle,b0..b4 (see DHT11_Read in main.c)
            self.get_logger().info(f'DHT11 diag {line[5:]}',
                                   throttle_duration_sec=2.0)
            return
        if not line.startswith('$LOG,'):
            return
        parts = line.split(',')[1:]
        try:
            if len(parts) != LOG_FIELDS:
                raise ValueError(f'{len(parts)} fields')
            mcu_ms = int(parts[0])
            amps, vib = float(parts[1]), float(parts[2])
            temp, humid = int(parts[3]), int(parts[4])
            angles = [float(p) for p in parts[5:11]]
            state = int(parts[11])
            estop = state == 1
            collision = state == 2
        except ValueError:
            self._bad_lines += 1
            self.get_logger().warn(
                f'Bad telemetry line ({self._bad_lines} so far): {line!r}',
                throttle_duration_sec=5.0)
            return

        self.pub_current.publish(Float32(data=amps))
        self.pub_vibration.publish(Float32(data=vib))
        self.pub_estop.publish(Bool(data=estop))
        self.pub_collision.publish(Bool(data=collision))
        self.pub_temp.publish(Float32(data=float(temp)))
        self.pub_humid.publish(Float32(data=float(humid)))
        if collision and not self._was_collision:
            self.get_logger().warn(
                f'COLLISION detected at {amps:.2f} A: arm backed off and is '
                'holding. Send RESUME on /arm/command to continue.')
        self._was_collision = collision
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(SERVO_NAMES)
        js.position = angles  # Degrees, as driven by the firmware
        self.pub_angles.publish(js)
        mj = JointState()
        mj.header.stamp = js.header.stamp
        mj.name = REVOLUTE_JOINTS + [CLAW_JOINT]
        mj.position = ([math.radians(a - 90.0) for a in angles[:5]]
                       + [angles[5] / 180.0 * CLAW_MAX_TRAVEL_M])
        self.pub_measured.publish(mj)

        if self._csv is not None:
            self._csv.writerow(
                [f'{time.time():.3f}', mcu_ms, amps, vib, temp, humid]
                + angles
                + [f'{c:.1f}' for c in self._last_cmd]
                + [state])
            self._csv_file.flush()

    def joint_callback(self, msg):
        """Convert a JointState message to a servo command and send it."""
        positions = dict(zip(msg.name, msg.position))

        missing = [j for j in REVOLUTE_JOINTS + [CLAW_JOINT] if j not in positions]
        if missing:
            key = tuple(missing)
            if key not in self._warned_missing:
                self._warned_missing.add(key)
                self.get_logger().warn(
                    f'JointState is missing {missing}; command not sent')
            return

        angles = [rad_to_deg(positions[j]) for j in REVOLUTE_JOINTS]
        angles.append(claw_to_deg(positions[CLAW_JOINT]))

        self._last_cmd = angles
        cmd = '<' + ','.join(f'{a:.1f}' for a in angles) + '>\n'
        if self.ser is None:
            return  # Not connected; read_serial keeps trying to reconnect
        try:
            self.ser.write(cmd.encode('ascii'))
        except (serial.SerialException, OSError) as e:
            self._disconnect(e)
            return
        self.get_logger().debug(f'Sent {cmd.strip()}')

    def handle_imu(self, line):
        """Publish ``$IMU,ms,ax,ay,az,gx,gy,gz`` (g, deg/s) as sensor_msgs/Imu."""
        parts = line.split(',')[1:]
        if len(parts) != 7:
            return
        try:
            ax, ay, az, gx, gy, gz = (float(p) for p in parts[1:])
        except ValueError:
            return
        g, d2r = 9.80665, math.pi / 180.0
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._imu_frame
        msg.orientation_covariance[0] = -1.0   # No orientation estimate
        msg.linear_acceleration.x = ax * g
        msg.linear_acceleration.y = ay * g
        msg.linear_acceleration.z = az * g
        msg.angular_velocity.x = gx * d2r
        msg.angular_velocity.y = gy * d2r
        msg.angular_velocity.z = gz * d2r
        self.pub_imu.publish(msg)

    def command_callback(self, msg):
        """Send RESUME, HALT or THRESH <amps> from /arm/command to the MCU."""
        words = msg.data.strip().upper().split()
        if words == ['RESUME']:
            line = '$CMD,RESUME\n'
        elif words == ['HALT']:
            line = '$CMD,HALT\n'
        elif len(words) == 2 and words[0] == 'THRESH':
            try:
                line = f'$CFG,THRESH,{float(words[1]):.3f}\n'
            except ValueError:
                self.get_logger().warn(f'Bad threshold: {msg.data!r}')
                return
        else:
            self.get_logger().warn(
                f'Unknown command {msg.data!r} (use RESUME, HALT, THRESH <amps>)')
            return
        if self.ser is None:
            self.get_logger().warn('Not connected; command not sent')
            return
        try:
            self.ser.write(line.encode('ascii'))
        except (serial.SerialException, OSError) as e:
            self._disconnect(e)
            return
        self.get_logger().info(f'Sent {line.strip()}')

    def destroy_node(self):
        """Close the CSV file and serial port, then destroy the node."""
        if getattr(self, '_csv_file', None) is not None:
            self._csv_file.close()
        if getattr(self, 'ser', None) is not None and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    """Run the serial bridge node."""
    rclpy.init(args=args)
    try:
        node = ArmSerialBridge()
    except serial.SerialException as e:
        rclpy.logging.get_logger('arm_serial_bridge').error(
            f'Could not open serial port: {e}')
        rclpy.shutdown()
        return 1

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    main()
