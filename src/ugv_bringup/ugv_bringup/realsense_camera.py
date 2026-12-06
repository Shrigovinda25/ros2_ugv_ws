"""
Shared RealSense D435i capture thread (used by web_server).

Only one process can open the camera at a time, so only web_server opens it;
it republishes the forward depth sectors on /ugv/depth_sectors for the safety filter.
"""

import threading
import time

import numpy as np

try:
    import pyrealsense2 as rs
    HAS_RS = True
except ImportError:
    rs = None
    HAS_RS = False


def depth_sectors(depth, scale, row_lo=0.25, row_hi=0.65, pct=10, min_valid_frac=0.05):
    """Split the depth image into left/centre/right strips and return a near
    distance (m) per strip, or -1.0 when the strip has too little valid data.

    - Only a horizontal band (row_lo..row_hi of the height) is used, so the floor
      in the lower rows and the sky/ceiling in the upper rows don't dominate.
    - The pct-th percentile is used instead of the median so a narrow obstacle
      is not averaged away.
    - -1 means UNKNOWN (e.g. object closer than the D435 minimum range, ~0.2 m).
      Consumers must not treat it as clear; the safety filter just ignores it and
      relies on the lidar.
    """
    h, w = depth.shape
    band = depth[int(h * row_lo):int(h * row_hi), :]
    t = w // 3
    out = []
    for s in (band[:, :t], band[:, t:2 * t], band[:, 2 * t:]):
        v = s[s > 0]
        if v.size < max(50, min_valid_frac * s.size):
            out.append(-1.0)
        else:
            out.append(float(np.percentile(v, pct)) * scale)
    return out


class CameraHub:
    def __init__(self, logger, width=640, height=480, fps=15, clip_m=4.0):
        if not HAS_RS:
            raise RuntimeError('pyrealsense2 not installed')
        self.logger = logger
        self.pipeline = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        profile = self.pipeline.start(cfg)
        self.depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
        self.align = rs.align(rs.stream.color)
        self.clip = clip_m / self.depth_scale
        self.color_frame = np.zeros((height, width, 3), np.uint8)
        self.depth_frame = np.zeros((height, width), np.uint16)
        self.frame_t = 0.0
        self.lock = threading.Lock()
        self.running = True
        self._t = threading.Thread(target=self._capture_loop, daemon=True)
        self._t.start()
        logger.info('RealSense started.')

    def _capture_loop(self):
        while self.running:
            try:
                frames = self.pipeline.wait_for_frames(500)
                aligned = self.align.process(frames)
                cf = aligned.get_color_frame()
                df = aligned.get_depth_frame()
                if not cf or not df:
                    continue
                c = np.asanyarray(cf.get_data()).copy()
                d = np.asanyarray(df.get_data()).copy()
                d[d > self.clip] = 0
                with self.lock:
                    self.color_frame = c
                    self.depth_frame = d
                    self.frame_t = time.monotonic()
            except Exception:
                time.sleep(0.01)

    def grab(self):
        with self.lock:
            return self.color_frame.copy(), self.depth_frame.copy(), self.frame_t

    def get_depth_sectors(self, max_age=0.5):
        with self.lock:
            d = self.depth_frame.copy()
            age = time.monotonic() - self.frame_t
        if age > max_age:
            return [-1.0, -1.0, -1.0]
        return depth_sectors(d, self.depth_scale)

    def stop(self):
        self.running = False
        self._t.join(2)
        try:
            self.pipeline.stop()
        except Exception:
            pass
