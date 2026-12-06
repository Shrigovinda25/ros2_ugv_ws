#!/usr/bin/env python3
"""
Encoder-based wheel odometry node using lgpio interrupt callbacks.

Publishes nav_msgs/Odometry on /odom with proper covariance matrices
for consumption by robot_localization EKF.

GPIO Pins (Raspberry Pi 5, RP1 chip 4):
  Left  Encoder: Channel A = GPIO17, Channel B = GPIO27
  Right Encoder: Channel A = GPIO23, Channel B = GPIO24
"""

import math
import threading
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import lgpio

from ugv_bringup.drive_math import encoder_step


class EncoderOdom(Node):

    def __init__(self):
        super().__init__('encoder_odom')

        # Declare parameters with default values
        # MEASURE these on the robot. (The URDF wheels are drawn with r=0.08 m and a
        # 0.36 m track; whichever is correct, use the same numbers everywhere.)
        self.declare_parameter('wheel_radius', 0.035)
        self.declare_parameter('wheel_base', 0.20)
        self.declare_parameter('ppr', 600.0)
        # Edges counted per encoder pulse: the callbacks fire on BOTH edges of channel A -> 2.
        self.declare_parameter('edges_per_pulse', 2)

        self.declare_parameter('left_a_pin', 17)
        self.declare_parameter('left_b_pin', 27)
        self.declare_parameter('right_a_pin', 23)
        self.declare_parameter('right_b_pin', 24)

        self.declare_parameter('publish_tf', False)  # EKF publishes odom->base_link
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('update_rate', 50.0)

        # Read parameters
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.wheel_base = self.get_parameter('wheel_base').value
        self.ppr = self.get_parameter('ppr').value
        self.counts_per_rev = self.ppr * self.get_parameter('edges_per_pulse').value

        self.left_a_pin = self.get_parameter('left_a_pin').value
        self.left_b_pin = self.get_parameter('left_b_pin').value
        self.right_a_pin = self.get_parameter('right_a_pin').value
        self.right_b_pin = self.get_parameter('right_b_pin').value

        self.publish_tf = self.get_parameter('publish_tf').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        update_rate = self.get_parameter('update_rate').value

        # Robot Pose State
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # Encoder Tick Counts (modified by interrupt callbacks)
        self.left_ticks = 0
        self.right_ticks = 0
        self.prev_left_ticks = 0
        self.prev_right_ticks = 0

        self.lock = threading.Lock()

        # Initialize LGPIO on Chip 4 (RP1 for Raspberry Pi 5)
        self.chip = lgpio.gpiochip_open(4)

        # Claim encoder pins with pull-ups
        lgpio.gpio_claim_alert(self.chip, self.left_a_pin, lgpio.BOTH_EDGES, lgpio.SET_PULL_UP)
        lgpio.gpio_claim_input(self.chip, self.left_b_pin, lgpio.SET_PULL_UP)

        lgpio.gpio_claim_alert(self.chip, self.right_a_pin, lgpio.BOTH_EDGES, lgpio.SET_PULL_UP)
        lgpio.gpio_claim_input(self.chip, self.right_b_pin, lgpio.SET_PULL_UP)

        # Register interrupt callbacks for Channel A of each encoder (C-buffered alerts)
        self.cb_left = lgpio.callback(self.chip, self.left_a_pin, lgpio.BOTH_EDGES, self._left_callback)
        self.cb_right = lgpio.callback(self.chip, self.right_a_pin, lgpio.BOTH_EDGES, self._right_callback)

        # Publisher
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.last_time = self.get_clock().now()

        # Periodic odometry computation timer
        self.timer = self.create_timer(1.0 / update_rate, self.update_odometry)

        self.get_logger().info(
            f"Encoder Odometry Node initialized.\n"
            f"  Wheel: radius={self.wheel_radius}m, base={self.wheel_base}m, PPR={self.ppr}\n"
            f"  Left  Encoder: A=GPIO{self.left_a_pin}, B=GPIO{self.left_b_pin}\n"
            f"  Right Encoder: A=GPIO{self.right_a_pin}, B=GPIO{self.right_b_pin}\n"
            f"  Publish TF: {self.publish_tf}"
        )

    def _left_callback(self, chip, gpio, level, tick):
        """Interrupt callback for left encoder Channel A edge."""
        if level > 1:  # Filter out timeout alerts (level = 2)
            return
        b_val = lgpio.gpio_read(self.chip, self.left_b_pin)
        with self.lock:
            if level != b_val:
                self.left_ticks += 1
            else:
                self.left_ticks -= 1

    def _right_callback(self, chip, gpio, level, tick):
        """Interrupt callback for right encoder Channel A edge."""
        if level > 1:  # Filter out timeout alerts
            return
        b_val = lgpio.gpio_read(self.chip, self.right_b_pin)
        with self.lock:
            if level != b_val:
                self.right_ticks += 1
            else:
                self.right_ticks -= 1

    def update_odometry(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9

        if dt < 0.001:  # Guard against near-zero dt
            return

        # Snapshot tick counts atomically
        with self.lock:
            curr_left = self.left_ticks
            curr_right = self.right_ticks

        delta_left = curr_left - self.prev_left_ticks
        delta_right = curr_right - self.prev_right_ticks

        self.prev_left_ticks = curr_left
        self.prev_right_ticks = curr_right
        self.last_time = current_time

        # Distance and heading change (counts_per_rev = PPR x counted edges, fixes the old 2x error)
        distance, delta_theta = encoder_step(delta_left, delta_right, self.counts_per_rev,
                                             self.wheel_radius, self.wheel_base)

        # Mid-point integration (more accurate than Euler for arcs)
        mid_theta = self.theta + delta_theta / 2.0
        self.x += distance * math.cos(mid_theta)
        self.y += distance * math.sin(mid_theta)
        self.theta += delta_theta
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

        # Velocities
        linear_velocity = distance / dt
        angular_velocity = delta_theta / dt

        # Quaternion from yaw
        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        stamp = current_time.to_msg()

        # Optionally publish TF (disable when EKF handles it)
        if self.publish_tf:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self.odom_frame
            tf_msg.child_frame_id = self.base_frame
            tf_msg.transform.translation.x = self.x
            tf_msg.transform.translation.y = self.y
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation.x = 0.0
            tf_msg.transform.rotation.y = 0.0
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)

        # Publish Odometry message
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        # Pose covariance [x, y, z, roll, pitch, yaw] — 6x6 row-major
        odom.pose.covariance = [
            0.001, 0.0,   0.0,     0.0,     0.0,     0.0,
            0.0,   0.001, 0.0,     0.0,     0.0,     0.0,
            0.0,   0.0,   99999.0, 0.0,     0.0,     0.0,
            0.0,   0.0,   0.0,     99999.0, 0.0,     0.0,
            0.0,   0.0,   0.0,     0.0,     99999.0, 0.0,
            0.0,   0.0,   0.0,     0.0,     0.0,     0.03,
        ]

        odom.twist.twist.linear.x = linear_velocity
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.linear.z = 0.0
        odom.twist.twist.angular.x = 0.0
        odom.twist.twist.angular.y = 0.0
        odom.twist.twist.angular.z = angular_velocity

        # Twist covariance
        odom.twist.covariance = [
            0.001, 0.0,   0.0,     0.0,     0.0,     0.0,
            0.0,   0.001, 0.0,     0.0,     0.0,     0.0,
            0.0,   0.0,   99999.0, 0.0,     0.0,     0.0,
            0.0,   0.0,   0.0,     99999.0, 0.0,     0.0,
            0.0,   0.0,   0.0,     0.0,     99999.0, 0.0,
            0.0,   0.0,   0.0,     0.0,     0.0,     0.03,
        ]

        self.odom_pub.publish(odom)

    def destroy_node(self):
        self.cb_left.cancel()
        self.cb_right.cancel()
        lgpio.gpiochip_close(self.chip)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = EncoderOdom()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
