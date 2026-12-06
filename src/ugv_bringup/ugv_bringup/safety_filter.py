#!/usr/bin/env python3
"""
Safety filter: the ONLY node that publishes /cmd_vel to the motor driver.

  /pixhawk/cmd_vel  (Twist, from pixhawk_bridge: real Pixhawk or dummy values)
  /scan             (LaserScan, RPLidar)
  /ugv/depth_sectors(Float32MultiArray [left, centre, right] m, -1 = unknown)
  /ugv/armed        (Bool heartbeat from the dashboard)
        |
        v
  safety_filter  -->  /cmd_vel            (Twist, consumed by ztr_motor_driver)
                 -->  /ugv/safety_status  (String, JSON for the dashboard)

The output is zero whenever: not armed, the arm heartbeat is stale, the input
command is stale, or the lidar scan is stale. Otherwise the requested command is
passed through, slowed down near obstacles, and (avoid_mode='steer') replaced by
an in-place turn toward the clearer side when the front corridor is blocked.

This is a software filter. It is not a substitute for a physical E-stop.
"""

import json
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32MultiArray, String
import tf2_ros

from ugv_bringup.safety_logic import (
    Footprint, SafetyConfig, FilterState, scan_to_points,
    compute_clearances, merge_depth, filter_command,
)


class SafetyFilter(Node):

    def __init__(self):
        super().__init__('safety_filter')
        p = self.declare_parameter
        p('footprint_front', 0.225)
        p('footprint_rear', 0.225)
        p('footprint_half_width', 0.205)
        p('front_stop', 0.30)
        p('front_slow', 0.80)
        p('rear_stop', 0.25)
        p('max_linear', 0.35)
        p('max_angular', 1.5)
        p('avoid_mode', 'steer')        # 'steer' or 'stop'
        p('avoid_turn_speed', 0.7)
        p('reverse_speed', 0.10)
        p('reverse_time', 1.0)
        p('cmd_timeout', 0.5)
        p('scan_timeout', 0.5)
        p('depth_timeout', 0.5)
        p('arm_timeout', 1.5)
        p('rate', 20.0)
        p('base_frame', 'base_link')
        # Used only if TF base_link <- laser is unavailable. Defaults match ugv.urdf.
        p('laser_x', 0.10)
        p('laser_y', 0.0)
        p('laser_yaw', 0.0)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.cfg = SafetyConfig(
            footprint=Footprint(g('footprint_front'), g('footprint_rear'), g('footprint_half_width')),
            front_stop=g('front_stop'), front_slow=g('front_slow'), rear_stop=g('rear_stop'),
            max_linear=g('max_linear'), max_angular=g('max_angular'),
            avoid_mode=g('avoid_mode'), avoid_turn_speed=g('avoid_turn_speed'),
            reverse_speed=g('reverse_speed'), reverse_time=g('reverse_time'),
        )
        self.cmd_timeout = g('cmd_timeout')
        self.scan_timeout = g('scan_timeout')
        self.depth_timeout = g('depth_timeout')
        self.arm_timeout = g('arm_timeout')
        self.base_frame = g('base_frame')
        self.fallback_laser = (g('laser_x'), g('laser_y'), g('laser_yaw'))
        self.laser_pose = None

        self.st = FilterState()
        self.cmd = (0.0, 0.0)
        self.cmd_t = 0.0
        self.scan_pts = []
        self.scan_t = 0.0
        self.depth = None
        self.depth_t = 0.0
        self.armed = False
        self.arm_t = 0.0

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(Twist, 'pixhawk/cmd_vel', self._cmd_cb, 10)
        self.create_subscription(LaserScan, 'scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Float32MultiArray, 'ugv/depth_sectors', self._depth_cb, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, 'ugv/armed', self._arm_cb, latched)

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.status_pub = self.create_publisher(String, 'ugv/safety_status', 10)
        self.create_timer(1.0 / g('rate'), self._tick)
        self.get_logger().info(
            f"Safety filter up: avoid_mode={self.cfg.avoid_mode}, max_linear={self.cfg.max_linear} m/s, "
            f"front_stop={self.cfg.front_stop} m (from bumper)")

    # ── inputs ──
    def _cmd_cb(self, msg):
        self.cmd = (float(msg.linear.x), float(msg.angular.z))
        self.cmd_t = time.monotonic()

    def _arm_cb(self, msg):
        self.armed = bool(msg.data)
        self.arm_t = time.monotonic()

    def _depth_cb(self, msg):
        if len(msg.data) == 3:
            self.depth = list(msg.data)
            self.depth_t = time.monotonic()

    def _laser_pose(self, frame):
        if self.laser_pose is None:
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, frame, Time())
                q = tf.transform.rotation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                self.laser_pose = (tf.transform.translation.x, tf.transform.translation.y, yaw)
                self.get_logger().info(f"Using TF {self.base_frame}<-{frame}: {self.laser_pose}")
            except tf2_ros.TransformException:
                return self.fallback_laser
        return self.laser_pose

    def _scan_cb(self, msg):
        lx, ly, lyaw = self._laser_pose(msg.header.frame_id or 'laser')
        self.scan_pts = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                       msg.range_min, msg.range_max, lx, ly, lyaw)
        self.scan_t = time.monotonic()

    # ── main loop ──
    def _tick(self):
        now = time.monotonic()
        lin = ang = 0.0
        cl = None
        if not (self.armed and now - self.arm_t < self.arm_timeout):
            state = 'DISARMED'
            self.st = FilterState()
        elif now - self.scan_t > self.scan_timeout:
            state = 'HALT_SCAN_STALE'
        elif now - self.cmd_t > self.cmd_timeout:
            state = 'HALT_NO_COMMAND'
            self.st.steer_dir = 0.0
        else:
            cl = compute_clearances(self.scan_pts, self.cfg)
            if self.depth is not None and now - self.depth_t < self.depth_timeout:
                cl = merge_depth(cl, self.depth)
            lin, ang, state = filter_command(self.cmd[0], self.cmd[1], cl, self.cfg, self.st, now)

        out = Twist()
        out.linear.x = float(lin)
        out.angular.z = float(ang)
        self.cmd_pub.publish(out)

        def fin(v):
            return round(v, 2) if v is not None and math.isfinite(v) else None
        status = {
            'state': state,
            'armed': self.armed,
            'in_lin': round(self.cmd[0], 3), 'in_ang': round(self.cmd[1], 3),
            'out_lin': round(lin, 3), 'out_ang': round(ang, 3),
            'cmd_age': round(now - self.cmd_t, 2) if self.cmd_t else None,
            'scan_age': round(now - self.scan_t, 2) if self.scan_t else None,
            'clear_front': fin(cl.front) if cl else None,
            'clear_rear': fin(cl.rear) if cl else None,
            'clear_left': fin(cl.left) if cl else None,
            'clear_right': fin(cl.right) if cl else None,
            'avoid_mode': self.cfg.avoid_mode,
        }
        self.status_pub.publish(String(data=json.dumps(status)))

    def stop(self):
        try:
            self.cmd_pub.publish(Twist())
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = SafetyFilter()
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
