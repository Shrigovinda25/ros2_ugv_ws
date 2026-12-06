#!/usr/bin/env python3
"""
UGV Web Dashboard server
========================
  • RealSense camera + threaded YOLOv8 detection, MJPEG feeds (RGB + depth)
  • Publishes forward depth sectors (/ugv/depth_sectors) for the safety filter
  • Dashboard controls:
        - control mode: 'pixhawk' (real Pixhawk commands), 'dummy' (dummy Pixhawk values)
          or 'manual' (arrow keys in the browser, 25 % speed)
        - arm / disarm (heartbeat on /ugv/armed; safety filter stops if it goes stale)
        - dummy command (profile constant/pattern/stop, linear, angular)
  • Telemetry: lidar scan, GPS, Pixhawk bridge status, safety filter status

This node does NOT publish /cmd_vel. Motion path:
  pixhawk_bridge -> /pixhawk/cmd_vel -> safety_filter -> /cmd_vel -> ztr_motor_driver
"""

import os
import math
import time
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import cv2

try:
    from ultralytics import YOLO
    HAS_YOLO = True
except ImportError:
    HAS_YOLO = False

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, NavSatFix, NavSatStatus
from std_msgs.msg import Bool, String, Float32MultiArray
from ament_index_python.packages import get_package_share_directory

from ugv_bringup.realsense_camera import CameraHub, HAS_RS

# ══════════════════════ CONFIG ══════════════════════
WEB_PORT = 8080
YOLO_IMGSZ = 160
CONF_THRESH = 0.40
INFER_EVERY = 3
GPS_STALE_S = 2.0
MODES = ('pixhawk', 'dummy', 'manual')
PROFILES = ('constant', 'pattern', 'stop')
# ════════════════════════════════════════════════════

BOX_COLORS = [(0, 255, 127), (255, 191, 0), (0, 165, 255), (255, 0, 255), (0, 255, 255)]

# Shared between HTTP threads, the video thread and the ROS thread. Always use STATE_LOCK.
STATE_LOCK = threading.Lock()
system_state = {
    "armed": False,
    "mode": "pixhawk",
    "dummy": {"profile": "constant", "lin": 0.20, "ang": 0.0},
    "state": "DISARMED",
    "lin_x": 0.0,
    "ang_z": 0.0,
    "fps": 0.0,
    "detections": [],
    "gps": {"lat": None, "lng": None, "valid": False, "fix_status": "NO FIX", "received_at": 0.0},
    "pixhawk": {},
    "safety": {},
    "scan": {"ranges": [], "angle_min": 0.0, "angle_increment": 0.0,
             "range_min": 0.0, "range_max": 10.0},
}


def snapshot_state():
    with STATE_LOCK:
        s = json.loads(json.dumps(system_state))
    g = s["gps"]
    if g["valid"] and time.time() - g["received_at"] > GPS_STALE_S:
        g["valid"] = False
        g["fix_status"] = "STALE"
    return s


class UGVWebNode(Node):
    def __init__(self):
        super().__init__('ugv_web_server_node')
        self.log = self.get_logger()

        share = get_package_share_directory('ugv_bringup')
        self.declare_parameter('initial_mode', 'pixhawk')
        self.declare_parameter('yolo_model', os.path.join(share, 'models', 'yolov8n.pt'))
        self.declare_parameter('www_dir', os.path.join(share, 'www'))
        self.www_dir = self.get_parameter('www_dir').value
        mode = self.get_parameter('initial_mode').value
        with STATE_LOCK:
            system_state["mode"] = mode if mode in MODES else 'pixhawk'

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.arm_pub = self.create_publisher(Bool, 'ugv/armed', latched)
        self.mode_pub = self.create_publisher(String, 'ugv/control_mode', latched)
        self.dummy_pub = self.create_publisher(String, 'ugv/dummy_cmd', latched)
        self.manual_pub = self.create_publisher(String, 'ugv/manual_cmd', 10)
        self.depth_pub = self.create_publisher(Float32MultiArray, 'ugv/depth_sectors', 10)

        self.create_subscription(LaserScan, 'scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, 'gps/fix', self._gps_cb, 10)
        self.create_subscription(String, 'pixhawk/status', self._px_status_cb, 10)
        self.create_subscription(String, 'ugv/safety_status', self._safety_cb, 10)

        self.cam = None
        if HAS_RS:
            try:
                self.cam = CameraHub(self.log)
            except Exception as e:
                self.log.warn(f"Camera unavailable: {e}")

        self.model = None
        model_path = self.get_parameter('yolo_model').value
        if HAS_YOLO and os.path.isfile(model_path):
            try:
                self.model = YOLO(model_path)
                self.log.info(f"YOLOv8 model loaded from {model_path}.")
            except Exception as e:
                self.log.warn(f"YOLO load failed: {e}")
        elif HAS_YOLO:
            self.log.warn(f"YOLO model not found at {model_path}; detection disabled")

        self.mjpeg_color = None
        self.mjpeg_depth = None
        self.mjpeg_lock = threading.Lock()

        self.publish_controls()
        self.create_timer(0.2, self._heartbeat)       # arm heartbeat, 5 Hz
        self.create_timer(0.1, self._publish_depth)   # depth sectors, 10 Hz

        self.video_thread = threading.Thread(target=self._process_video, daemon=True)
        self.video_thread.start()

    # ── control publishing ──
    def publish_controls(self):
        with STATE_LOCK:
            armed = system_state["armed"]
            mode = system_state["mode"]
            dummy = dict(system_state["dummy"])
        self.arm_pub.publish(Bool(data=armed))
        self.mode_pub.publish(String(data=mode))
        self.dummy_pub.publish(String(data=json.dumps(dummy)))

    def _heartbeat(self):
        with STATE_LOCK:
            armed = system_state["armed"]
        self.arm_pub.publish(Bool(data=armed))

    def _publish_depth(self):
        if self.cam is None:
            return
        self.depth_pub.publish(Float32MultiArray(data=[float(v) for v in self.cam.get_depth_sectors()]))

    # ── telemetry inputs ──
    def _scan_cb(self, msg):
        clean = [0.0 if (math.isinf(r) or math.isnan(r)) else round(float(r), 3) for r in msg.ranges]
        with STATE_LOCK:
            system_state["scan"] = {
                "ranges": clean, "angle_min": msg.angle_min, "angle_increment": msg.angle_increment,
                "range_min": msg.range_min, "range_max": msg.range_max,
            }

    def _gps_cb(self, msg):
        ok = (msg.status.status >= NavSatStatus.STATUS_FIX and math.isfinite(msg.latitude)
              and math.isfinite(msg.longitude) and -90.0 <= msg.latitude <= 90.0
              and -180.0 <= msg.longitude <= 180.0)
        with STATE_LOCK:
            system_state["gps"] = {
                "lat": float(msg.latitude) if ok else None,
                "lng": float(msg.longitude) if ok else None,
                "valid": ok,
                "fix_status": "FIX" if ok else "NO FIX",
                "received_at": time.time(),
            }

    def _px_status_cb(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        with STATE_LOCK:
            system_state["pixhawk"] = d

    def _safety_cb(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        with STATE_LOCK:
            system_state["safety"] = d
            system_state["state"] = d.get("state", "UNKNOWN")
            system_state["lin_x"] = d.get("out_lin", 0.0)
            system_state["ang_z"] = d.get("out_ang", 0.0)

    # ── video ──
    def _process_video(self):
        frame_cnt = 0
        t_start = time.time()
        fps_c = 0
        while rclpy.ok():
            if not self.cam:
                time.sleep(0.5)
                continue
            c, d, _ = self.cam.grab()
            frame_cnt += 1
            fps_c += 1
            now = time.time()
            if now - t_start >= 1.0:
                with STATE_LOCK:
                    system_state["fps"] = fps_c / (now - t_start)
                fps_c = 0
                t_start = now

            det_names = None
            if self.model and frame_cnt % INFER_EVERY == 0:
                det_names = []
                res = self.model.predict(c, imgsz=YOLO_IMGSZ, conf=CONF_THRESH, verbose=False, device="cpu")
                if res and res[0].boxes is not None:
                    b = res[0].boxes
                    for j in range(len(b)):
                        x1, y1, x2, y2 = [int(v) for v in b.xyxy[j].tolist()]
                        cid = int(b.cls[j].item())
                        conf = b.conf[j].item()
                        name = self.model.names.get(cid, "object")
                        det_names.append(name)
                        col = BOX_COLORS[cid % len(BOX_COLORS)]
                        cv2.rectangle(c, (x1, y1), (x2, y2), col, 2)
                        cv2.putText(c, f"{name} {conf:.0%}", (x1, max(y1 - 6, 15)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 2)
            if det_names is not None:
                with STATE_LOCK:
                    system_state["detections"] = sorted(set(det_names))

            _, enc_c = cv2.imencode('.jpg', c, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            depth_norm = cv2.normalize(d, None, 0, 255, cv2.NORM_MINMAX, cv2.CV_8U)
            depth_cm = cv2.applyColorMap(depth_norm, cv2.COLORMAP_JET)
            depth_cm[d == 0] = [0, 0, 0]
            _, enc_d = cv2.imencode('.jpg', depth_cm, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            with self.mjpeg_lock:
                self.mjpeg_color = enc_c.tobytes()
                self.mjpeg_depth = enc_d.tobytes()
            time.sleep(0.03)

    def get_color_mjpeg(self):
        with self.mjpeg_lock:
            return self.mjpeg_color

    def get_depth_mjpeg(self):
        with self.mjpeg_lock:
            return self.mjpeg_depth

    def shutdown(self):
        with STATE_LOCK:
            system_state["armed"] = False
        try:
            self.arm_pub.publish(Bool(data=False))
        except Exception:
            pass
        if self.cam:
            self.cam.stop()


# ─────────────────── Light HTTP & MJPEG Server ───────────────────
class DashboardHTTPHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        return  # mute HTTP spam logs to terminal

    def _json(self, code, obj):
        body = json.dumps(obj).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self):
        try:
            n = int(self.headers.get('Content-Length', 0))
            if n <= 0 or n > 4096:
                return None
            d = json.loads(self.rfile.read(n).decode('utf-8'))
            return d if isinstance(d, dict) else None
        except (ValueError, UnicodeDecodeError):
            return None

    def _mjpeg(self, getter):
        self.send_response(200)
        self.send_header('Content-type', 'multipart/x-mixed-replace; boundary=frame')
        self.end_headers()
        try:
            while rclpy.ok():
                f = getter()
                if f:
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n')
                    self.wfile.write(f'Content-Length: {len(f)}\r\n\r\n'.encode('ascii'))
                    self.wfile.write(f)
                    self.wfile.write(b'\r\n')
                else:
                    # Keep-alive write so a closed browser tab is detected even without frames.
                    self.wfile.write(b'\r\n')
                time.sleep(0.04)
        except (BrokenPipeError, ConnectionResetError, OSError):
            return

    def do_GET(self):
        u = urlparse(self.path)
        node = self.server.node

        if u.path == '/api/telemetry':
            self._json(200, snapshot_state())
            return
        elif u.path == '/video_feed':
            self._mjpeg(node.get_color_mjpeg)
            return
        elif u.path == '/depth_feed':
            self._mjpeg(node.get_depth_mjpeg)
            return
        else:
            fn = 'index.html' if u.path in ('', '/') else u.path.lstrip('/')
            fp = os.path.join(node.www_dir, fn)
            if os.path.exists(fp) and not os.path.isdir(fp):
                self.send_response(200)
                if fp.endswith('.js'):
                    self.send_header('Content-Type', 'application/javascript')
                elif fp.endswith('.css'):
                    self.send_header('Content-Type', 'text/css')
                elif fp.endswith('.png'):
                    self.send_header('Content-Type', 'image/png')
                else:
                    self.send_header('Content-Type', 'text/html')
                self.end_headers()
                with open(fp, 'rb') as f:
                    self.wfile.write(f.read())
            else:
                self.send_error(404, "File Not Found")

    def do_POST(self):
        node = self.server.node
        path = urlparse(self.path).path

        if path == '/api/toggle_arm':
            with STATE_LOCK:
                system_state["armed"] = not system_state["armed"]
                armed = system_state["armed"]
            node.publish_controls()
            node.log.info(f"Dashboard: {'ARMED' if armed else 'DISARMED'}")
            self._json(200, {"status": "armed" if armed else "disarmed"})

        elif path == '/api/disarm':
            with STATE_LOCK:
                system_state["armed"] = False
            node.publish_controls()
            self._json(200, {"status": "disarmed"})

        elif path == '/api/set_mode':
            d = self._read_json()
            mode = (d or {}).get('mode')
            if mode not in MODES:
                self._json(400, {"error": f"mode must be one of {MODES}"})
                return
            with STATE_LOCK:
                changed = system_state["mode"] != mode
                system_state["mode"] = mode
                if changed:
                    system_state["armed"] = False   # switching source always disarms
            node.publish_controls()
            node.log.info(f"Dashboard: mode -> {mode}" + (" (disarmed)" if changed else ""))
            self._json(200, {"status": "ok", "mode": mode, "disarmed": changed})

        elif path == '/api/manual_cmd':
            d = self._read_json()
            if d is None:
                self._json(400, {"error": "bad JSON"})
                return
            try:
                fwd = max(-1, min(1, int(d.get('fwd', 0))))
                turn = max(-1, min(1, int(d.get('turn', 0))))
            except (TypeError, ValueError):
                self._json(400, {"error": "fwd/turn must be -1, 0 or 1"})
                return
            with STATE_LOCK:
                mode = system_state["mode"]
            if mode != 'manual':
                self._json(409, {"error": "not in manual mode"})
                return
            node.manual_pub.publish(String(data=json.dumps({"fwd": fwd, "turn": turn})))
            self._json(200, {"status": "ok"})

        elif path == '/api/dummy_cmd':
            d = self._read_json()
            if d is None:
                self._json(400, {"error": "bad JSON"})
                return
            prof = d.get('profile', 'constant')
            try:
                lin = float(d.get('lin', 0.0))
                ang = float(d.get('ang', 0.0))
            except (TypeError, ValueError):
                self._json(400, {"error": "lin/ang must be numbers"})
                return
            if prof not in PROFILES or not (math.isfinite(lin) and math.isfinite(ang)):
                self._json(400, {"error": "invalid dummy command"})
                return
            dummy = {"profile": prof, "lin": max(-0.35, min(0.35, lin)), "ang": max(-1.5, min(1.5, ang))}
            with STATE_LOCK:
                system_state["dummy"] = dummy
            node.publish_controls()
            self._json(200, {"status": "ok", "dummy": dummy})

        else:
            self._json(404, {"error": "unknown endpoint"})


def run_http_server(node):
    s = ThreadingHTTPServer(('0.0.0.0', WEB_PORT), DashboardHTTPHandler)
    s.daemon_threads = True
    s.node = node
    node.log.info(f"Web Dashboard online at http://<robot-ip>:{WEB_PORT}")
    try:
        s.serve_forever()
    except Exception:
        pass


def main(args=None):
    rclpy.init(args=args)
    node = UGVWebNode()
    t = threading.Thread(target=run_http_server, args=(node,), daemon=True)
    t.start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
