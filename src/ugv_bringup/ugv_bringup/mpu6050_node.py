#!/usr/bin/env python3

import math
import sys
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu

# Monkey patch smbus for mpu6050 library
import smbus2
sys.modules['smbus'] = smbus2
from mpu6050 import mpu6050

class Mpu6050Node(Node):

    def __init__(self):
        super().__init__('mpu6050_node')

        # Declare parameters
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x68)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('update_rate', 50.0)  # Hz
        self.declare_parameter('calibration_samples', 200)  # keep the robot still at startup

        i2c_bus = self.get_parameter('i2c_bus').value
        i2c_address = self.get_parameter('i2c_address').value
        self.frame_id = self.get_parameter('frame_id').value
        update_rate = self.get_parameter('update_rate').value

        self.get_logger().info(f"Initializing MPU6050 on I2C Bus {i2c_bus}, Address {hex(i2c_address)}...")

        try:
            self.sensor = mpu6050(i2c_address, bus=i2c_bus)
            self.get_logger().info("MPU6050 successfully initialized!")
        except Exception as e:
            self.get_logger().error(f"Failed to initialize MPU6050: {str(e)}")
            raise e

        # Gyro bias calibration: average N samples while the robot is stationary.
        self.gyro_bias = {'x': 0.0, 'y': 0.0, 'z': 0.0}
        n = int(self.get_parameter('calibration_samples').value)
        if n > 0:
            import time
            acc = {'x': 0.0, 'y': 0.0, 'z': 0.0}
            got = 0
            for _ in range(n):
                try:
                    g = self.sensor.get_gyro_data()
                    for k in acc:
                        acc[k] += g[k]
                    got += 1
                except Exception:
                    pass
                time.sleep(0.005)
            if got:
                self.gyro_bias = {k: v / got for k, v in acc.items()}
            self.get_logger().info(f"Gyro bias (deg/s): {self.gyro_bias} from {got} samples")

        # Publisher
        self.imu_pub = self.create_publisher(Imu, 'imu', 10)

        # Update timer
        self.timer = self.create_timer(1.0 / update_rate, self.publish_imu)

    def publish_imu(self):
        try:
            # Read accel, gyro, and temp (temp not published in Imu msg)
            accel = self.sensor.get_accel_data()
            gyro = self.sensor.get_gyro_data()
        except Exception as e:
            self.get_logger().warn(f"Failed to read from MPU6050: {str(e)}")
            return

        imu_msg = Imu()
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = self.frame_id

        # Acceleration is returned in m/s^2 by the mpu6050 library (Z ~ 9.8 when flat)
        imu_msg.linear_acceleration.x = float(accel['x'])
        imu_msg.linear_acceleration.y = float(accel['y'])
        imu_msg.linear_acceleration.z = float(accel['z'])

        # Gyro is returned in deg/s. ROS 2 Imu message requires rad/s.
        b = self.gyro_bias
        imu_msg.angular_velocity.x = float(gyro['x'] - b['x']) * (math.pi / 180.0)
        imu_msg.angular_velocity.y = float(gyro['y'] - b['y']) * (math.pi / 180.0)
        imu_msg.angular_velocity.z = float(gyro['z'] - b['z']) * (math.pi / 180.0)

        # Since MPU6050 is 6-axis (no magnetometer/absolute yaw), we do not provide orientation.
        # ROS convention for Imu msg with no orientation is setting the first element of covariance matrix to -1.
        imu_msg.orientation.x = 0.0
        imu_msg.orientation.y = 0.0
        imu_msg.orientation.z = 0.0
        imu_msg.orientation.w = 1.0
        imu_msg.orientation_covariance[0] = -1.0

        # Small diagonal covariances for gyro and accel
        imu_msg.angular_velocity_covariance = [
            0.0001, 0.0, 0.0,
            0.0, 0.0001, 0.0,
            0.0, 0.0, 0.0001
        ]
        imu_msg.linear_acceleration_covariance = [
            0.01, 0.0, 0.0,
            0.0, 0.01, 0.0,
            0.0, 0.0, 0.01
        ]

        self.imu_pub.publish(imu_msg)

def main(args=None):
    rclpy.init(args=args)
    code = 0
    try:
        node = Mpu6050Node()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as e:
        # e.g. [Errno 121] Remote I/O error = nothing answering at 0x68: check wiring / i2cdetect -y 1
        print(f"Exception in MPU6050 node: {e}", file=sys.stderr)
        code = 1
    finally:
        rclpy.try_shutdown()
    sys.exit(code)

if __name__ == '__main__':
    main()
