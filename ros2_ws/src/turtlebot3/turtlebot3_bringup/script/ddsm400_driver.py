#!/usr/bin/env python3
"""
ROS 2 driver node for DDSM400 Board Driver HAT (B) (ESP32 Serial console) + BNO085 IMU.
Supports both physical Serial ports (/dev/ttyACM0, /dev/ttyUSB0) and
TCP-to-USB bridge endpoints (e.g. tcp://127.0.0.1:9001 on Android Termux).
"""

import math
import os
import re
import socket
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from std_msgs.msg import Float32

try:
    import serial
except ImportError:
    serial = None


YAW_RE = re.compile(r'yaw:\s*([+-]?\d+(?:\.\d+)?)')


class DDSM400Driver(Node):
    def __init__(self):
        super().__init__('ddsm400_driver')

        default_stamped = (os.environ.get('ROS_DISTRO', 'jazzy') != 'humble')

        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('wheel_diameter', 0.0745)
        self.declare_parameter('wheel_base', 0.20)
        self.declare_parameter('left_id', 2)
        self.declare_parameter('right_id', 1)
        self.declare_parameter('left_dir', 1.0)
        self.declare_parameter('right_dir', -1.0)
        self.declare_parameter('accel', 10)
        self.declare_parameter('max_rpm', 200.0)
        self.declare_parameter('cmd_timeout', 1.0)
        self.declare_parameter('use_stamped', default_stamped)
        self.declare_parameter('dry_run', False)

        # BNO085 IMU parameters
        self.declare_parameter('enable_imu', True)
        self.declare_parameter('imu_period_ms', 100)
        self.declare_parameter('zero_yaw_on_start', True)

        self.port = str(self.get_parameter('port').value)
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.wheel_d = float(self.get_parameter('wheel_diameter').value)
        self.wheel_base = float(self.get_parameter('wheel_base').value)
        self.left_id = int(self.get_parameter('left_id').value)
        self.right_id = int(self.get_parameter('right_id').value)
        self.left_dir = float(self.get_parameter('left_dir').value)
        self.right_dir = float(self.get_parameter('right_dir').value)
        self.accel = int(self.get_parameter('accel').value)
        self.max_rpm = float(self.get_parameter('max_rpm').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.use_stamped = bool(self.get_parameter('use_stamped').value)
        self.dry_run = bool(self.get_parameter('dry_run').value)

        self.enable_imu = bool(self.get_parameter('enable_imu').value)
        self.imu_period_ms = max(10, int(self.get_parameter('imu_period_ms').value))
        self.zero_yaw_on_start = bool(self.get_parameter('zero_yaw_on_start').value)

        self.ser = None
        self.sock = None
        self.is_tcp = self.port.startswith('tcp://')

        self.io_lock = threading.Lock()
        self.state_lock = threading.Lock()
        self.print_lock = threading.Lock()
        self.stop_event = threading.Event()
        self.prompt_event = threading.Event()
        self.rx_thread = None

        self.rx_lines = []
        self.rx_lines_lock = threading.Lock()

        # Shared telemetry state
        self.imu_available = False
        self.imu_n_zero = False
        self.yaw_streaming = False
        self.current_yaw = None
        self.current_lin_x = 0.0
        self.current_ang_z = 0.0
        self.current_rpm_left = 0.0
        self.current_rpm_right = 0.0
        self.motor_state_label = 'IDLE'

        self.last_cmd_time = time.monotonic()
        self.last_tx_time = 0.0
        self.last_rpm_pair = (None, None)
        self.stopped_by_timeout = True

        self.is_tty = sys.stdout.isatty()
        self.dashboard_drawn = False
        self.last_non_tty_print = 0.0
        self.last_non_tty_snapshot = None

        self.yaw_pub = self.create_publisher(Float32, 'imu/yaw', 10)

        self._connect_transport()

        if self.use_stamped:
            self.sub = self.create_subscription(
                TwistStamped, 'cmd_vel', self._cb_twist_stamped, 10)
            msg_type_name = 'TwistStamped'
        else:
            self.sub = self.create_subscription(
                Twist, 'cmd_vel', self._cb_twist, 10)
            msg_type_name = 'Twist'

        self.get_logger().info(
            f'Ready | /cmd_vel ({msg_type_name}) | {self.port} | '
            f'imu={self.imu_available} | L=ID{self.left_id} R=ID{self.right_id}'
        )

        self._render_dashboard()
        self.watchdog_timer = self.create_timer(0.15, self._timer_cb)

    def _parse_tcp_endpoint(self):
        addr = self.port[len('tcp://'):].strip('/')
        if ':' in addr:
            host, port_str = addr.rsplit(':', 1)
            return host, int(port_str)
        return addr, 9001

    def _raw_write(self, data: bytes):
        if self.dry_run:
            return
        if self.is_tcp:
            if self.sock is None:
                return
            try:
                self.sock.sendall(data)
            except Exception:
                try:
                    self.sock.close()
                except Exception:
                    pass
                self.sock = None
                self.yaw_streaming = False
        else:
            if self.ser is None or not self.ser.is_open:
                return
            try:
                self.ser.write(data)
                self.ser.flush()
            except Exception:
                pass

    def _rx_loop(self):
        buf = ''
        while not self.stop_event.is_set():
            chunk = b''
            try:
                if self.is_tcp:
                    if self.sock is None:
                        time.sleep(0.1)
                        continue
                    chunk = self.sock.recv(1024)
                    if chunk == b'':
                        try:
                            self.sock.close()
                        except Exception:
                            pass
                        self.sock = None
                        self.yaw_streaming = False
                        continue
                else:
                    if self.ser is None or not self.ser.is_open:
                        time.sleep(0.1)
                        continue
                    chunk = self.ser.read(256)
            except socket.timeout:
                continue
            except Exception:
                time.sleep(0.05)
                continue

            if not chunk:
                continue

            text = chunk.decode('ascii', errors='replace')
            buf += text

            while '\n' in buf:
                line, buf = buf.split('\n', 1)
                clean = line.strip('\r ')
                if clean:
                    self._handle_rx_line(clean)

            if 'ddsm>' in buf:
                self.prompt_event.set()
                buf = buf.replace('ddsm>', '')

    def _handle_rx_line(self, line: str):
        if 'ddsm>' in line:
            self.prompt_event.set()

        m = YAW_RE.search(line)
        if m:
            yaw_deg = float(m.group(1))
            with self.state_lock:
                self.current_yaw = yaw_deg
            msg = Float32()
            msg.data = yaw_deg
            self.yaw_pub.publish(msg)
            return

        if 'IMU not running' in line:
            self.yaw_streaming = False

        with self.rx_lines_lock:
            self.rx_lines.append(line)
            if len(self.rx_lines) > 50:
                self.rx_lines.pop(0)

    def _pause_yaw_locked(self):
        if not self.yaw_streaming:
            return
        self.prompt_event.clear()
        self._raw_write(b'\n')
        self.prompt_event.wait(timeout=0.25)
        self.yaw_streaming = False

    def _exec_cmd_locked(self, cmd: str, wait_prompt: bool = True, timeout: float = 0.5):
        if self.dry_run:
            return []
        self._pause_yaw_locked()
        with self.rx_lines_lock:
            self.rx_lines.clear()
        self.prompt_event.clear()
        self._raw_write((cmd + '\n').encode('ascii'))
        self.last_tx_time = time.monotonic()
        if wait_prompt:
            self.prompt_event.wait(timeout=timeout)
        with self.rx_lines_lock:
            out = list(self.rx_lines)
            self.rx_lines.clear()
        return out

    def _send_motor_speeds_locked(self, rpm_left: float, rpm_right: float) -> bool:
        out_l = self._exec_cmd_locked(f'spd {self.left_id} {rpm_left:.1f} {self.accel}', wait_prompt=True, timeout=0.35)
        out_r = self._exec_cmd_locked(f'spd {self.right_id} {rpm_right:.1f} {self.accel}', wait_prompt=True, timeout=0.35)
        joined = ' '.join(out_l + out_r)
        if 'FAIL' in joined:
            # ESP32 may have rebooted or disabled motors -> auto re-enable once and retry
            self._exec_cmd_locked('log off', wait_prompt=True, timeout=0.5)
            self._exec_cmd_locked('on', wait_prompt=True, timeout=0.8)
            out_l = self._exec_cmd_locked(f'spd {self.left_id} {rpm_left:.1f} {self.accel}', wait_prompt=True, timeout=0.35)
            out_r = self._exec_cmd_locked(f'spd {self.right_id} {rpm_right:.1f} {self.accel}', wait_prompt=True, timeout=0.35)
            joined = ' '.join(out_l + out_r)
            return 'FAIL' not in joined
        return True

    def _init_esp32_console(self):
        with self.io_lock:
            time.sleep(0.15)
            self._raw_write(b'\n')
            time.sleep(0.15)
            self._exec_cmd_locked('log off', wait_prompt=True, timeout=0.6)
            on_out = self._exec_cmd_locked('on', wait_prompt=True, timeout=1.0)
            if 'FAIL' in ' '.join(on_out):
                self.get_logger().warn('ESP32 `on` returned FAIL (check motor power & HAT switch).')

            if self.enable_imu:
                out = self._exec_cmd_locked('imu 1', wait_prompt=True, timeout=1.8)
                joined = ' | '.join(out)
                if not out or 'not found' in joined or 'IMU not running' in joined:
                    self.imu_available = False
                    self.get_logger().warn(f'BNO085 IMU not detected ({joined})')
                else:
                    self.imu_available = True
                    self.imu_n_zero = ('n=0' in joined and 'n=1' not in joined)
                    if self.imu_n_zero:
                        self.get_logger().warn('BNO085 ACKed I2C but n=0 (no quaternion packets yet).')
                    if self.zero_yaw_on_start:
                        self._exec_cmd_locked('imu0', wait_prompt=True, timeout=0.6)
                    self._raw_write(f'yaw {self.imu_period_ms}\n'.encode('ascii'))
                    self.yaw_streaming = True

    def _connect_transport(self):
        if self.dry_run:
            self.get_logger().warn('Running in DRY_RUN mode.')
            return

        if self.is_tcp:
            host, tcp_port = self._parse_tcp_endpoint()
            try:
                sock = socket.create_connection((host, tcp_port), timeout=3.0)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.settimeout(0.2)
                self.sock = sock
            except Exception as exc:
                self.get_logger().error(f'Cannot connect to TCP bridge {host}:{tcp_port}: {exc}')
                self.sock = None
                return
        else:
            if serial is None:
                self.get_logger().error('pyserial is not installed.')
                return
            try:
                self.ser = serial.Serial(
                    port=self.port,
                    baudrate=self.baudrate,
                    timeout=0.1,
                    write_timeout=0.2,
                )
            except Exception as exc:
                self.get_logger().error(f'Cannot open serial port {self.port}: {exc}')
                self.ser = None
                return

        if self.rx_thread is None or not self.rx_thread.is_alive():
            self.rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
            self.rx_thread.start()

        self._init_esp32_console()

    def _render_dashboard(self, force: bool = False):
        with self.state_lock:
            lin_x = self.current_lin_x
            ang_z = self.current_ang_z
            rpm_l = self.current_rpm_left
            rpm_r = self.current_rpm_right
            yaw = self.current_yaw
            state_lbl = self.motor_state_label

        yaw_str = f'{yaw:+7.2f} deg' if yaw is not None else '   N/A     '
        if not self.imu_available:
            imu_tag = 'OFFLINE'
        elif self.imu_n_zero and (yaw is None or yaw == 0.0):
            imu_tag = 'NO_DATA(n=0)'
        else:
            imu_tag = 'STREAM' if self.yaw_streaming else 'PAUSED'

        mode_tag = 'DRY' if self.dry_run else state_lbl

        # Keep every line <= 60 chars so it never wraps on narrow tablet screens
        line1 = '============ DDSM400 + BNO085 LIVE ============'
        line2 = f'MOTOR: v={lin_x:+.2f} w={ang_z:+.2f} | L={rpm_l:+5.1f} R={rpm_r:+5.1f} [{mode_tag}]'
        line3 = f'IMU  : yaw={yaw_str} | /imu/yaw [{imu_tag}]'
        line4 = '==============================================='

        with self.print_lock:
            if self.is_tty:
                prefix = '\033[4A' if self.dashboard_drawn else '\n'
                sys.stdout.write(
                    f'{prefix}\r\033[K{line1}\n\r\033[K{line2}\n\r\033[K{line3}\n\r\033[K{line4}\n'
                )
                sys.stdout.flush()
                self.dashboard_drawn = True
            else:
                now = time.monotonic()
                snap = (lin_x, ang_z, rpm_l, rpm_r, yaw, mode_tag)
                if force or (snap != self.last_non_tty_snapshot and (now - self.last_non_tty_print) >= 0.4) or (now - self.last_non_tty_print) >= 2.0:
                    sys.stdout.write(f'{line2} || {line3}\n')
                    sys.stdout.flush()
                    self.last_non_tty_print = now
                    self.last_non_tty_snapshot = snap

    def _mps_to_rpm(self, v_mps: float) -> float:
        rpm = (v_mps / (math.pi * self.wheel_d)) * 60.0
        return max(-self.max_rpm, min(self.max_rpm, rpm))

    def _apply_velocity(self, lin_x: float, ang_z: float):
        self.last_cmd_time = time.monotonic()
        self.stopped_by_timeout = False

        if not self.dry_run and ((self.is_tcp and self.sock is None) or (not self.is_tcp and self.ser is None)):
            self._connect_transport()

        v_left = lin_x - (ang_z * self.wheel_base / 2.0)
        v_right = lin_x + (ang_z * self.wheel_base / 2.0)

        rpm_left = round(self._mps_to_rpm(v_left) * self.left_dir, 1)
        rpm_right = round(self._mps_to_rpm(v_right) * self.right_dir, 1)

        if rpm_left == 0.0:
            rpm_left = 0.0
        if rpm_right == 0.0:
            rpm_right = 0.0

        now = time.monotonic()
        pair = (rpm_left, rpm_right)
        changed = (pair != self.last_rpm_pair)

        if not changed:
            return
        if (now - self.last_tx_time) < 0.05 and pair != (0.0, 0.0):
            return

        with self.io_lock:
            ok = self._send_motor_speeds_locked(rpm_left, rpm_right)

        with self.state_lock:
            self.current_lin_x = lin_x
            self.current_ang_z = ang_z
            self.current_rpm_left = rpm_left
            self.current_rpm_right = rpm_right
            if not ok:
                self.motor_state_label = 'FAIL'
            else:
                self.motor_state_label = 'STOP' if pair == (0.0, 0.0) else 'RUN'

        self.last_rpm_pair = pair
        self._render_dashboard(force=True)

    def _cb_twist_stamped(self, msg: TwistStamped):
        self._apply_velocity(msg.twist.linear.x, msg.twist.angular.z)

    def _cb_twist(self, msg: Twist):
        self._apply_velocity(msg.linear.x, msg.angular.z)

    def _timer_cb(self):
        now = time.monotonic()

        if self.cmd_timeout > 0.0 and not self.stopped_by_timeout:
            if (now - self.last_cmd_time) > self.cmd_timeout:
                if self.last_rpm_pair != (0.0, 0.0):
                    with self.io_lock:
                        self._send_motor_speeds_locked(0.0, 0.0)
                    self.last_rpm_pair = (0.0, 0.0)
                with self.state_lock:
                    self.current_lin_x = 0.0
                    self.current_ang_z = 0.0
                    self.current_rpm_left = 0.0
                    self.current_rpm_right = 0.0
                    self.motor_state_label = 'STOP'
                self.stopped_by_timeout = True

        if not self.dry_run and self.enable_imu and self.imu_available and not self.yaw_streaming:
            if ((self.is_tcp and self.sock is not None) or (not self.is_tcp and self.ser is not None)):
                if (now - self.last_tx_time) >= 0.15:
                    if self.io_lock.acquire(blocking=False):
                        try:
                            if not self.yaw_streaming:
                                self._raw_write(f'yaw {self.imu_period_ms}\n'.encode('ascii'))
                                self.yaw_streaming = True
                        finally:
                            self.io_lock.release()

        self._render_dashboard()

    def shutdown_motors(self):
        self.stop_event.set()
        try:
            with self.io_lock:
                self._exec_cmd_locked(f'spd {self.left_id} 0 {self.accel}', wait_prompt=True, timeout=0.3)
                self._exec_cmd_locked(f'spd {self.right_id} 0 {self.accel}', wait_prompt=True, timeout=0.3)
                time.sleep(0.05)
                self._exec_cmd_locked('off', wait_prompt=True, timeout=0.3)
        finally:
            if self.is_tty and self.dashboard_drawn:
                with self.print_lock:
                    sys.stdout.write('\n')
                    sys.stdout.flush()
            if self.ser is not None and self.ser.is_open:
                self.ser.close()
            if self.sock is not None:
                try:
                    self.sock.close()
                except Exception:
                    pass


def main(args=None):
    rclpy.init(args=args)
    node = DDSM400Driver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_motors()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
