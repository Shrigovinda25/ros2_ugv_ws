#!/usr/bin/env python3
"""
L76X GPS ROS 2 Node
====================
Reads NMEA sentences from the L76X GPS module (hardware UART on the Raspberry Pi 5)
and publishes sensor_msgs/NavSatFix on /gps/fix.

Hardware Wiring:
  GPS TX  -> Pi RX (GPIO 15 / Pin 10)
  GPS RX  -> Pi TX (GPIO 14 / Pin 8)
  GPS VCC -> 3.3V,  GPS GND -> GND

Serial port: /dev/ttyAMA0 at 9600 baud (L76X default)

Conventions (sensor_msgs/NavSatFix):
  - No fix  -> status STATUS_NO_FIX and latitude/longitude/altitude = NaN
  - altitude is above the WGS84 ellipsoid (GGA MSL altitude + geoid separation)
  - header.stamp = time the RMC sentence carrying the fix was received (not publish time)
  - Fix is dropped if no valid RMC has been seen for fix_timeout seconds
"""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
import serial

try:
    import pynmea2
    HAS_PYNMEA2 = True
except ImportError:
    HAS_PYNMEA2 = False


class GPSNode(Node):
    """ROS 2 node that reads L76X GPS via serial and publishes NavSatFix."""

    def __init__(self):
        super().__init__('gps_node')
        self.log = self.get_logger()

        self.declare_parameter('serial_port', '/dev/ttyAMA0')
        self.declare_parameter('baudrate', 9600)
        self.declare_parameter('publish_rate', 5.0)  # Hz
        self.declare_parameter('frame_id', 'gps_link')
        self.declare_parameter('fix_timeout', 2.0)   # s without a valid RMC -> NO_FIX

        self.serial_port = self.get_parameter('serial_port').value
        self.baudrate = self.get_parameter('baudrate').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.frame_id = self.get_parameter('frame_id').value
        self.fix_timeout = self.get_parameter('fix_timeout').value

        if not HAS_PYNMEA2:
            self.log.error("pynmea2 library not installed! Run: pip3 install pynmea2")
            raise RuntimeError("Missing pynmea2 dependency")

        self.ser = None
        ports = []
        for p in [self.serial_port, '/dev/ttyAMA0', '/dev/serial0']:
            if p not in ports:
                ports.append(p)
        for port in ports:
            try:
                # timeout=0: never block the executor; we read whatever is buffered.
                self.ser = serial.Serial(port, self.baudrate, timeout=0)
                self.log.info(f"GPS serial opened on {port} @ {self.baudrate} baud")
                break
            except serial.SerialException as e:
                self.log.warn(f"Could not open {port}: {e}")
        if self.ser is None:
            raise RuntimeError("GPS serial port unavailable (enable UART in raspi-config, check wiring)")

        self.fix_pub = self.create_publisher(NavSatFix, 'gps/fix', 10)

        self.buf = b''
        self.lat = math.nan
        self.lon = math.nan
        self.alt_ellipsoid = math.nan
        self.hdop = math.nan
        self.num_sats = 0
        self.rmc_valid = False
        self.fix_wall = 0.0      # monotonic time of the last valid RMC
        self.fix_stamp = None    # ROS time of the last valid RMC

        self.create_timer(0.05, self._read_serial)
        self.create_timer(1.0 / self.publish_rate, self._publish_fix)
        self.log.info(f"L76X GPS node ready: {self.serial_port}, publishing /gps/fix at {self.publish_rate:.0f} Hz")

    def _read_serial(self):
        if self.ser is None or not self.ser.is_open:
            return
        try:
            n = self.ser.in_waiting
            if n:
                self.buf += self.ser.read(n)
        except serial.SerialException as e:
            self.log.warn(f"GPS serial read error: {e}", throttle_duration_sec=5.0)
            return
        if len(self.buf) > 8192:          # garbage / wrong baud: don't grow forever
            self.buf = self.buf[-1024:]
        while b'\n' in self.buf:
            raw, self.buf = self.buf.split(b'\n', 1)
            line = raw.decode('ascii', errors='ignore').strip()
            if not line.startswith('$'):
                continue
            try:
                msg = pynmea2.parse(line, check=True)   # verify checksum
            except (pynmea2.ParseError, pynmea2.ChecksumError, AttributeError, ValueError):
                continue
            kind = line[3:6]
            if kind == 'RMC':
                self._on_rmc(msg)
            elif kind == 'GGA':
                self._on_gga(msg)

    def _on_rmc(self, msg):
        if getattr(msg, 'status', 'V') == 'A':
            try:
                self.lat = float(msg.latitude)
                self.lon = float(msg.longitude)
            except (TypeError, ValueError):
                return
            self.rmc_valid = True
            self.fix_wall = time.monotonic()
            self.fix_stamp = self.get_clock().now().to_msg()
        else:
            self.rmc_valid = False

    def _on_gga(self, msg):
        try:
            qual = int(msg.gps_qual or 0)
        except ValueError:
            qual = 0
        if qual <= 0:
            self.hdop = math.nan
            self.num_sats = 0
            self.alt_ellipsoid = math.nan
            return
        try:
            msl = float(msg.altitude) if msg.altitude not in (None, '') else math.nan
            sep = float(msg.geo_sep) if msg.geo_sep not in (None, '') else 0.0
            self.alt_ellipsoid = msl + sep
        except (TypeError, ValueError):
            self.alt_ellipsoid = math.nan
        try:
            self.hdop = float(msg.horizontal_dil) if msg.horizontal_dil else math.nan
        except ValueError:
            self.hdop = math.nan
        try:
            self.num_sats = int(msg.num_sats) if msg.num_sats else 0
        except ValueError:
            self.num_sats = 0

    def _publish_fix(self):
        msg = NavSatFix()
        msg.header.frame_id = self.frame_id
        msg.status.service = NavSatStatus.SERVICE_GPS
        fresh = self.rmc_valid and (time.monotonic() - self.fix_wall) < self.fix_timeout
        if fresh:
            msg.header.stamp = self.fix_stamp
            msg.status.status = NavSatStatus.STATUS_FIX
            msg.latitude = self.lat
            msg.longitude = self.lon
            msg.altitude = self.alt_ellipsoid
            hdop = self.hdop if math.isfinite(self.hdop) else 20.0   # unknown -> very uncertain
            horiz = hdop * 2.5   # rough 1-sigma metres for a consumer-grade receiver
            vert = hdop * 5.0
            msg.position_covariance = [horiz ** 2, 0.0, 0.0,
                                       0.0, horiz ** 2, 0.0,
                                       0.0, 0.0, vert ** 2]
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        else:
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.status.status = NavSatStatus.STATUS_NO_FIX
            msg.latitude = math.nan
            msg.longitude = math.nan
            msg.altitude = math.nan
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self.fix_pub.publish(msg)

    def destroy_node(self):
        if self.ser and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = GPSNode()
    except RuntimeError as e:
        print(f"GPS Node failed to start: {e}")
        rclpy.try_shutdown()
        return
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
