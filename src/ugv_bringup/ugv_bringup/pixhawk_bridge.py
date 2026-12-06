#!/usr/bin/env python3
"""
Pixhawk bridge: turns Pixhawk commands into a velocity command for the UGV.

Three modes, selected from the dashboard (topic /ugv/control_mode, 'pixhawk' | 'dummy' | 'manual'):

  pixhawk : read real commands from the Pixhawk.
            source='mavlink' (default) talks MAVLink directly with pymavlink and accepts
              - SET_POSITION_TARGET_LOCAL_NED in a body frame (vx forward, yaw_rate)
              - MANUAL_CONTROL (x = forward, r = yaw)
              - RC_CHANNELS (throttle/steering sticks), only if 'rc_channels' is listed
            source='ros' instead subscribes to a Twist topic (e.g. from MAVROS).
  dummy   : publishes dummy Pixhawk values (constant or a pattern, set from the dashboard)
            so the UGV can be driven with obstacle avoidance without a Pixhawk.
  manual  : arrow-key driving from the dashboard at manual_speed_fraction (25 %) of the
            limits, received on /ugv/manual_cmd. Stops if key updates stop (manual_timeout).

Output: /pixhawk/cmd_vel (Twist) -> safety_filter -> /cmd_vel -> motor driver.
        /pixhawk/status  (String, JSON for the dashboard)

This node never talks to the motors directly; the safety filter decides what moves.
"""

import json
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from ugv_bringup.pixhawk_logic import (
    from_set_position_target, from_manual_control, from_rc_channels, dummy_command,
)

try:
    from pymavlink import mavutil
    HAS_MAVLINK = True
except ImportError:
    HAS_MAVLINK = False

MODES = ('pixhawk', 'dummy', 'manual')
PROFILES = ('constant', 'pattern', 'stop')


class PixhawkBridge(Node):

    def __init__(self):
        super().__init__('pixhawk_bridge')
        p = self.declare_parameter
        p('initial_mode', 'pixhawk')
        p('source', 'mavlink')                       # 'mavlink' or 'ros'
        p('mavlink_connection', '/dev/ttyACM0')      # or 'udpin:0.0.0.0:14550', '/dev/ttyAMA2', ...
        p('mavlink_baud', 115200)
        p('mavlink_sysid', 2)                        # this UGV's MAVLink system id
        p('mavlink_inputs', ['velocity', 'manual_control'])  # add 'rc_channels' to drive from RC sticks
        p('rc_throttle_channel', 3)
        p('rc_steering_channel', 1)
        p('rc_rate_hz', 20.0)
        p('ros_input_topic', '/mavros/setpoint_velocity/cmd_vel_unstamped')
        p('max_linear', 0.35)
        p('max_angular', 1.5)
        p('command_timeout', 0.5)
        p('publish_rate', 20.0)
        p('dummy_linear', 0.20)
        p('dummy_angular', 0.0)
        p('manual_speed_fraction', 0.25)   # arrow keys drive at 25 % of max_linear / max_angular
        p('manual_timeout', 0.4)           # s; browser repeats key state every 100 ms

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.mode = g('initial_mode') if g('initial_mode') in MODES else 'pixhawk'
        self.source = g('source')
        self.inputs = set(g('mavlink_inputs'))
        self.max_lin = g('max_linear')
        self.max_ang = g('max_angular')
        self.timeout = g('command_timeout')

        self.lock = threading.Lock()
        self.px_cmd = (0.0, 0.0)
        self.px_t = 0.0
        self.px_msg = None
        self.hb_t = 0.0
        self.link_ok = False
        self.link_error = '' if (HAS_MAVLINK or self.source == 'ros') else 'pymavlink not installed'
        self.dummy = {'profile': 'constant', 'lin': g('dummy_linear'), 'ang': g('dummy_angular')}
        self.dummy_t0 = time.monotonic()
        self.manual_frac = g('manual_speed_fraction')
        self.manual_timeout = g('manual_timeout')
        self.manual_cmd = (0.0, 0.0)
        self.manual_t = 0.0

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'ugv/control_mode', self._mode_cb, latched)
        self.create_subscription(String, 'ugv/dummy_cmd', self._dummy_cb, latched)
        self.create_subscription(String, 'ugv/manual_cmd', self._manual_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, 'pixhawk/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, 'pixhawk/status', 10)

        self.running = True
        if self.source == 'ros':
            self.create_subscription(Twist, g('ros_input_topic'), self._ros_cmd_cb, 10)
            self.get_logger().info(f"Pixhawk source: ROS topic {g('ros_input_topic')}")
        elif HAS_MAVLINK:
            self.mav_thread = threading.Thread(target=self._mavlink_loop, daemon=True)
            self.mav_thread.start()
        else:
            self.get_logger().error("pymavlink not installed (pip3 install pymavlink); "
                                    "pixhawk mode will publish nothing, dummy mode still works")

        self.create_timer(1.0 / g('publish_rate'), self._tick)
        self.get_logger().info(f"Pixhawk bridge up, mode={self.mode}, source={self.source}")

    # ── dashboard inputs ──
    def _mode_cb(self, msg):
        m = msg.data.strip().lower()
        if m in MODES and m != self.mode:
            self.get_logger().info(f"Control mode -> {m}")
            self.mode = m
            self.dummy_t0 = time.monotonic()

    def _dummy_cb(self, msg):
        try:
            d = json.loads(msg.data)
            prof = d.get('profile', 'constant')
            lin = float(d.get('lin', 0.0))
            ang = float(d.get('ang', 0.0))
        except (ValueError, TypeError, AttributeError):
            self.get_logger().warn(f"Bad dummy command: {msg.data!r}")
            return
        if prof not in PROFILES:
            return
        self.dummy = {'profile': prof,
                      'lin': max(-self.max_lin, min(self.max_lin, lin)),
                      'ang': max(-self.max_ang, min(self.max_ang, ang))}
        self.dummy_t0 = time.monotonic()

    def _manual_cb(self, msg):
        """Key state from the dashboard: {"fwd": -1|0|1, "turn": -1|0|1} (turn +1 = left)."""
        try:
            d = json.loads(msg.data)
            fwd = max(-1, min(1, int(d.get('fwd', 0))))
            turn = max(-1, min(1, int(d.get('turn', 0))))
        except (ValueError, TypeError, AttributeError):
            return
        self.manual_cmd = (fwd * self.manual_frac * self.max_lin, turn * self.manual_frac * self.max_ang)
        self.manual_t = time.monotonic()

    # ── real Pixhawk via ROS topic ──
    def _ros_cmd_cb(self, msg):
        self._set_px((msg.linear.x, msg.angular.z), 'ros_twist')
        self.link_ok = True

    def _set_px(self, cmd, kind):
        lin = max(-self.max_lin, min(self.max_lin, cmd[0]))
        ang = max(-self.max_ang, min(self.max_ang, cmd[1]))
        with self.lock:
            self.px_cmd = (lin, ang)
            self.px_t = time.monotonic()
            self.px_msg = kind

    # ── real Pixhawk via MAVLink ──
    def _mavlink_loop(self):
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        conn_str, baud, sysid = g('mavlink_connection'), g('mavlink_baud'), g('mavlink_sysid')
        th_ch, st_ch = g('rc_throttle_channel'), g('rc_steering_channel')
        while self.running:
            try:
                master = mavutil.mavlink_connection(conn_str, baud=baud, source_system=sysid,
                                                    source_component=mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER)
            except Exception as e:  # serial not present, permission denied, ...
                self.link_ok = False
                self.link_error = f"open {conn_str}: {e}"
                time.sleep(2.0)
                continue
            self.link_error = ''
            self.get_logger().info(f"MAVLink opened on {conn_str}")
            last_hb_sent = 0.0
            streams_requested = False
            try:
                while self.running:
                    now = time.monotonic()
                    if now - last_hb_sent > 1.0:
                        master.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                                                  mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                        last_hb_sent = now
                    msg = master.recv_match(blocking=True, timeout=0.2)
                    if msg is None:
                        self.link_ok = (time.monotonic() - self.hb_t) < 3.0
                        continue
                    t = msg.get_type()
                    if t == 'HEARTBEAT' and msg.get_srcSystem() != sysid:
                        self.hb_t = time.monotonic()
                        self.link_ok = True
                        if not streams_requested and 'rc_channels' in self.inputs:
                            master.mav.command_long_send(
                                msg.get_srcSystem(), msg.get_srcComponent(),
                                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                mavutil.mavlink.MAVLINK_MSG_ID_RC_CHANNELS,
                                int(1e6 / g('rc_rate_hz')), 0, 0, 0, 0, 0)
                            streams_requested = True
                    elif t == 'SET_POSITION_TARGET_LOCAL_NED' and 'velocity' in self.inputs:
                        if msg.target_system not in (0, sysid):
                            continue
                        cmd = from_set_position_target(msg.type_mask, msg.coordinate_frame,
                                                       msg.vx, msg.yaw_rate)
                        if cmd is not None:
                            self._set_px(cmd, t)
                    elif t == 'MANUAL_CONTROL' and 'manual_control' in self.inputs:
                        if msg.target not in (0, sysid):
                            continue
                        self._set_px(from_manual_control(msg.x, msg.r, self.max_lin, self.max_ang), t)
                    elif t == 'RC_CHANNELS' and 'rc_channels' in self.inputs:
                        chans = [getattr(msg, f'chan{i}_raw') for i in range(1, 19)]
                        cmd = from_rc_channels(chans, th_ch, st_ch, self.max_lin, self.max_ang)
                        if cmd is not None:
                            self._set_px(cmd, t)
            except Exception as e:
                self.link_ok = False
                self.link_error = f"link lost: {e}"
                self.get_logger().warn(f"MAVLink error, reconnecting: {e}")
                try:
                    master.close()
                except Exception:
                    pass
                time.sleep(1.0)

    # ── output ──
    def _tick(self):
        now = time.monotonic()
        with self.lock:
            px_cmd, px_age, px_msg = self.px_cmd, now - self.px_t, self.px_msg
        out = None
        if self.mode == 'dummy':
            d = self.dummy
            out = dummy_command(d['profile'], d['lin'], d['ang'], now - self.dummy_t0)
        elif self.mode == 'manual':
            # Key released / tab closed / Wi-Fi dropped -> no fresh update -> nothing published
            # -> safety filter stops the robot.
            if self.manual_t and now - self.manual_t < self.manual_timeout:
                out = self.manual_cmd
        elif self.px_t and px_age < self.timeout:
            out = px_cmd
        # In pixhawk mode with no fresh command we publish nothing: the safety filter
        # times out and stops the robot.
        if out is not None:
            msg = Twist()
            msg.linear.x = float(out[0])
            msg.angular.z = float(out[1])
            self.cmd_pub.publish(msg)

        status = {
            'mode': self.mode,
            'source': self.source,
            'link_ok': bool(self.link_ok),
            'link_error': self.link_error,
            'heartbeat_age': round(now - self.hb_t, 1) if self.hb_t else None,
            'last_msg': px_msg,
            'cmd_age': round(px_age, 2) if self.px_t else None,
            'out_lin': round(out[0], 3) if out else None,
            'out_ang': round(out[1], 3) if out else None,
            'dummy': self.dummy,
        }
        self.status_pub.publish(String(data=json.dumps(status)))

    def stop(self):
        self.running = False


def main(args=None):
    rclpy.init(args=args)
    node = PixhawkBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
