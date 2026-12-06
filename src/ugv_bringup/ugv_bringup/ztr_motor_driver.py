#!/usr/bin/env python3
"""
L298N Motor Driver Node for the differential-drive UGV.

Subscribes /cmd_vel (published ONLY by safety_filter) and drives the two
motor channels with PWM through gpiozero.

GPIO PIN MAPPING (matches controller.py wiring):
  Left  Motor: forward = GPIO16, backward = GPIO20
  Right Motor: forward = GPIO5,  backward = GPIO6
The launch file no longer overrides these, so the defaults below are what runs.

Watchdog: motors stop if no /cmd_vel arrives for cmd_vel_timeout seconds.
Motor.stop() is coasting, not braking, and is not an E-stop.
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist

from ugv_bringup.drive_math import wheel_speeds


class ZtrMotorDriver(Node):

    def __init__(self):
        super().__init__('ztr_motor_driver')
        from gpiozero import Motor  # imported here so drive_math can be tested off the Pi

        self.declare_parameter('left_fwd_pin', 16)
        self.declare_parameter('left_bwd_pin', 20)
        self.declare_parameter('right_fwd_pin', 5)
        self.declare_parameter('right_bwd_pin', 6)

        # Track width between wheel centres. URDF says 0.36 m; MEASURE the real robot.
        self.declare_parameter('wheel_base', 0.36)
        self.declare_parameter('max_linear_speed', 0.35)   # m/s, provisional ceiling (interface contract)
        self.declare_parameter('max_angular_speed', 1.5)   # rad/s
        self.declare_parameter('min_pwm', 15.0)            # % to overcome friction
        self.declare_parameter('max_pwm', 80.0)            # % safety limit
        self.declare_parameter('cmd_vel_timeout', 0.5)     # s
        self.declare_parameter('pwm_frequency', 1000)      # Hz

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.left_fwd_pin, self.left_bwd_pin = g('left_fwd_pin'), g('left_bwd_pin')
        self.right_fwd_pin, self.right_bwd_pin = g('right_fwd_pin'), g('right_bwd_pin')
        self.wheel_base = g('wheel_base')
        self.max_linear_speed = g('max_linear_speed')
        self.max_angular_speed = g('max_angular_speed')
        self.min_pwm = g('min_pwm')
        self.max_pwm = g('max_pwm')
        self.cmd_vel_timeout = g('cmd_vel_timeout')
        pwm_frequency = g('pwm_frequency')

        self.last_cmd_time = self.get_clock().now()
        self.motors_stopped = True

        self.get_logger().info("Initializing gpiozero Motor instances...")
        self.left_motor = Motor(forward=self.left_fwd_pin, backward=self.left_bwd_pin, pwm=True)
        self.right_motor = Motor(forward=self.right_fwd_pin, backward=self.right_bwd_pin, pwm=True)
        for m in (self.left_motor, self.right_motor):
            for dev in (m.forward_device, m.backward_device):
                try:
                    dev.frequency = pwm_frequency
                except Exception as e:  # some pin factories use a fixed PWM frequency
                    self.get_logger().warn(f"Could not set PWM frequency: {e}")

        self.cmd_vel_sub = self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)
        self.watchdog_timer = self.create_timer(0.1, self.check_watchdog)

        self.get_logger().info(
            f"ZTR Motor Driver ready.\n"
            f"  Left  Motor: FWD=GPIO{self.left_fwd_pin}, BWD=GPIO{self.left_bwd_pin}\n"
            f"  Right Motor: FWD=GPIO{self.right_fwd_pin}, BWD=GPIO{self.right_bwd_pin}\n"
            f"  wheel_base={self.wheel_base} m, limits: {self.max_linear_speed} m/s, "
            f"{self.max_angular_speed} rad/s, PWM {self.min_pwm}%-{self.max_pwm}% @ {pwm_frequency} Hz"
        )

    def cmd_vel_callback(self, msg: Twist):
        self.last_cmd_time = self.get_clock().now()
        linear_x = max(min(msg.linear.x, self.max_linear_speed), -self.max_linear_speed)
        angular_z = max(min(msg.angular.z, self.max_angular_speed), -self.max_angular_speed)
        left, right = wheel_speeds(linear_x, angular_z, self.wheel_base, self.max_linear_speed)
        self._set_motor(self.left_motor, left)
        self._set_motor(self.right_motor, right)
        self.motors_stopped = (abs(left) < 0.005 and abs(right) < 0.005)

    def _set_motor(self, motor_obj, speed: float):
        """Map a signed wheel speed (m/s) to a PWM duty cycle."""
        if abs(speed) < 0.005:
            motor_obj.stop()
            return
        speed_ratio = min(abs(speed) / self.max_linear_speed, 1.0)
        min_ratio = self.min_pwm / 100.0
        max_ratio = self.max_pwm / 100.0
        duty = min_ratio + speed_ratio * (max_ratio - min_ratio)
        if speed > 0:
            motor_obj.forward(duty)
        else:
            motor_obj.backward(duty)

    def _stop_motors(self):
        self.left_motor.stop()
        self.right_motor.stop()

    def check_watchdog(self):
        elapsed = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if elapsed > self.cmd_vel_timeout and not self.motors_stopped:
            self._stop_motors()
            self.motors_stopped = True
            self.get_logger().warn("cmd_vel timeout: motors stopped")

    def destroy_node(self):
        self._stop_motors()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ZtrMotorDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()   # stops motors (pure GPIO, works after ROS shutdown)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
