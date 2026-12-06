#!/usr/bin/env python3
"""
UGV desktop dashboard (view-only, OpenCV window).

Shows the LiDAR radar, the safety filter state and the Pixhawk bridge status.
It does NOT open the camera (web_server owns it) and does NOT publish /cmd_vel
(safety_filter is the only /cmd_vel publisher). Use the web dashboard to arm,
disarm, switch modes or set dummy values.

Controls: q/ESC = quit, s = snapshot
"""

import json
import math
import threading
import time

import numpy as np
import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

RADAR = 420
DISPLAY_RANGE = 3.0
FOOT_FRONT, FOOT_REAR, FOOT_HALF_W = 0.225, 0.225, 0.205
LASER_X = 0.10   # laser position in base_link (matches ugv.urdf)

C_BG = (245, 248, 250)
C_GRID = (208, 220, 226)
C_TXT = (55, 41, 31)
C_RED = (68, 68, 239)
C_YEL = (6, 119, 217)
C_GRN = (129, 185, 16)
C_BLUE = (235, 99, 37)


class DashboardNode(Node):
    def __init__(self):
        super().__init__('ugv_dashboard')
        self.lock = threading.Lock()
        self.scan = None
        self.safety = {}
        self.pixhawk = {}
        self.create_subscription(LaserScan, 'scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(String, 'ugv/safety_status', self._safety_cb, 10)
        self.create_subscription(String, 'pixhawk/status', self._px_cb, 10)

    def _scan_cb(self, msg):
        with self.lock:
            self.scan = (list(msg.ranges), msg.angle_min, msg.angle_increment,
                         msg.range_min, msg.range_max, time.monotonic())

    def _safety_cb(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.safety = d

    def _px_cb(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.pixhawk = d

    def snapshot(self):
        with self.lock:
            return self.scan, dict(self.safety), dict(self.pixhawk)


def to_px(x, y, size):
    """base_link metres -> image pixels (x forward = up)."""
    c = size // 2
    k = (size // 2 - 15) / DISPLAY_RANGE
    return int(c - y * k), int(c - x * k)


def draw(scan, safety, px):
    img = np.full((RADAR + 110, RADAR, 3), C_BG, np.uint8)
    c = RADAR // 2
    k = (RADAR // 2 - 15) / DISPLAY_RANGE
    for r in (0.5, 1.0, 1.5, 2.0, 2.5, 3.0):
        cv2.circle(img, (c, c), int(r * k), C_GRID, 1)
    cv2.rectangle(img, to_px(FOOT_FRONT, FOOT_HALF_W, RADAR), to_px(-FOOT_REAR, -FOOT_HALF_W, RADAR), C_BLUE, 2)

    stale = True
    if scan:
        ranges, amin, ainc, rmin, rmax, t = scan
        stale = time.monotonic() - t > 0.5
        for i, d in enumerate(ranges):
            if not (math.isfinite(d) and rmin < d < rmax) or d > DISPLAY_RANGE:
                continue
            a = amin + i * ainc
            x, y = LASER_X + d * math.cos(a), d * math.sin(a)
            col = C_RED if d < 0.5 else (C_YEL if d < 1.0 else C_GRN)
            cv2.circle(img, to_px(x, y, RADAR), 2, col, -1)

    y0 = RADAR + 20
    st = safety.get('state', 'NO SAFETY FILTER')
    cv2.putText(img, f"STATE: {st}", (10, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                C_GRN if st in ('PASS', 'SLOWING') else C_RED, 2)
    cv2.putText(img, f"armed={safety.get('armed')}  out={safety.get('out_lin')} m/s {safety.get('out_ang')} rad/s",
                (10, y0 + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.45, C_TXT, 1)
    cv2.putText(img, f"mode={px.get('mode')}  link_ok={px.get('link_ok')}  last={px.get('last_msg')}",
                (10, y0 + 46), cv2.FONT_HERSHEY_SIMPLEX, 0.45, C_TXT, 1)
    cv2.putText(img, "LIDAR STALE" if stale else "lidar ok", (10, y0 + 70), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                C_RED if stale else C_GRN, 1)
    cv2.putText(img, "[q]uit [s]nap", (RADAR - 220, y0 + 70), cv2.FONT_HERSHEY_SIMPLEX, 0.45, C_TXT, 1)
    return img


def main():
    rclpy.init()
    node = DashboardNode()
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()
    try:
        while rclpy.ok():
            img = draw(*node.snapshot())
            cv2.imshow("UGV Dashboard (view only)", img)
            key = cv2.waitKey(50) & 0xFF
            if key in (ord('q'), 27):
                break
            elif key == ord('s'):
                fn = f"dashboard_{time.strftime('%H%M%S')}.png"
                cv2.imwrite(fn, img)
                print(f"  >>> Saved {fn}")
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
