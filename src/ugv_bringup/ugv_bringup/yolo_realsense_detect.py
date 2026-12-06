#!/usr/bin/env python3
"""
YOLOv8 + Intel RealSense D435i — Optimised Live Object Detection
=================================================================
High-performance version tuned for Raspberry Pi 5 (CPU-only).

Optimisations applied:
  • Threaded camera capture (camera never blocks inference)
  • Small YOLO input size (imgsz=160) — fast inference
  • Frame skipping — inference every N frames, bbox persists between
  • 640×480 @ 15 fps (lower fps keeps USB bandwidth down)
  • No depth post-processing filters (saves CPU)
  • Single-pass drawing

Controls:
  q / ESC  — Quit
  s        — Save snapshot
"""

import sys
import time
import threading
import numpy as np
import cv2

try:
    import pyrealsense2 as rs
except ImportError:
    print("[ERROR] pyrealsense2 not installed.")
    sys.exit(1)

try:
    from ultralytics import YOLO
except ImportError:
    print("[ERROR] ultralytics not installed.")
    sys.exit(1)


# ─────────────────────── Configuration ───────────────────────────
CAM_W, CAM_H, CAM_FPS = 640, 480, 15   # 15fps to reduce USB bandwidth
YOLO_IMGSZ    = 160                      # Tiny input → fast inference
CONF_THRESH   = 0.40
IOU_THRESH    = 0.45
INFER_EVERY   = 2                        # Run YOLO every N frames (1=every frame)
DEPTH_CLIP_M  = 5.0
def _default_model():
    try:
        import os
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory('ugv_bringup'), 'models', 'yolov8n.pt')
        if os.path.isfile(p):
            return p
    except Exception:
        pass
    return "yolov8n.pt"


MODEL_NAME    = _default_model()
# ─────────────────────────────────────────────────────────────────

# Bounding-box colours (BGR)
COLORS = [
    (0,255,127),(255,191,0),(0,165,255),(255,0,255),(0,255,255),
    (255,105,180),(50,205,50),(255,0,0),(0,0,255),(147,20,255),
]


class CameraThread:
    """Threaded RealSense capture — always has the latest frame ready."""

    def __init__(self):
        self.pipeline = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, CAM_W, CAM_H, rs.format.z16, CAM_FPS)
        cfg.enable_stream(rs.stream.color, CAM_W, CAM_H, rs.format.bgr8, CAM_FPS)

        profile = self.pipeline.start(cfg)
        self.depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
        self.align = rs.align(rs.stream.color)

        dev = profile.get_device()
        print(f"[CAM] {dev.get_info(rs.camera_info.name)}  "
              f"S/N:{dev.get_info(rs.camera_info.serial_number)}  "
              f"res:{CAM_W}x{CAM_H}@{CAM_FPS}")
        print(f"[CAM] Depth scale: {self.depth_scale:.6f} m/unit")

        self.color = np.zeros((CAM_H, CAM_W, 3), dtype=np.uint8)
        self.depth = np.zeros((CAM_H, CAM_W), dtype=np.uint16)
        self.lock = threading.Lock()
        self.running = True
        self.thread = threading.Thread(target=self._capture_loop, daemon=True)
        self.thread.start()

    def _capture_loop(self):
        clip_units = DEPTH_CLIP_M / self.depth_scale
        while self.running:
            try:
                frames = self.pipeline.wait_for_frames(timeout_ms=500)
            except RuntimeError:
                continue
            aligned = self.align.process(frames)
            cf = aligned.get_color_frame()
            df = aligned.get_depth_frame()
            if not cf or not df:
                continue
            c = np.asanyarray(cf.get_data())
            d = np.asanyarray(df.get_data())
            d[d > clip_units] = 0
            with self.lock:
                self.color = c
                self.depth = d

    def grab(self):
        with self.lock:
            return self.color.copy(), self.depth.copy()

    def stop(self):
        self.running = False
        self.thread.join(timeout=2)
        self.pipeline.stop()


def get_depth_m(depth_img, scale, x1, y1, x2, y2):
    """Median depth in metres from centre 40 % of bbox."""
    cx, cy = (x1+x2)//2, (y1+y2)//2
    mx, my = int((x2-x1)*0.2), int((y2-y1)*0.2)
    roi = depth_img[max(cy-my,0):min(cy+my,depth_img.shape[0]),
                    max(cx-mx,0):min(cx+mx,depth_img.shape[1])]
    v = roi[roi > 0]
    return float(np.median(v)) * scale if len(v) else -1.0


def draw_boxes(frame, dets, depth_img, scale, names):
    """Draw cached detections onto the current frame."""
    out = []
    for (x1,y1,x2,y2,conf,cls_id) in dets:
        x1,y1,x2,y2 = int(x1),int(y1),int(x2),int(y2)
        cls_id = int(cls_id)
        name = names[cls_id]
        dm = get_depth_m(depth_img, scale, x1, y1, x2, y2)
        col = COLORS[cls_id % len(COLORS)]

        cv2.rectangle(frame, (x1,y1), (x2,y2), col, 2)
        lbl = f"{name} {conf:.0%}" + (f" {dm:.2f}m" if dm > 0 else "")
        (tw,th),_ = cv2.getTextSize(lbl, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        cv2.rectangle(frame, (x1, y1-th-8), (x1+tw+4, y1), col, -1)
        cv2.putText(frame, lbl, (x1+2, y1-4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,0,0), 1, cv2.LINE_AA)
        out.append((name, conf, dm))
    return out


def main():
    print()
    print("=" * 60)
    print("  YOLOv8n + D435i — Optimised Live Detection")
    print("=" * 60)
    print()

    cam = CameraThread()

    print(f"[YOLO] Loading {MODEL_NAME} (imgsz={YOLO_IMGSZ}) ...")
    model = YOLO(MODEL_NAME)
    names = model.names
    print(f"[YOLO] Ready — {len(names)} classes, inference every {INFER_EVERY} frame(s)")
    print()
    print("[INFO] Running. Press 'q' or ESC to quit.")
    print()

    cached_dets = []        # persisted between skipped frames
    frame_idx = 0
    fps = 0.0
    fps_count = 0
    fps_t0 = time.time()
    inf_ms = 0.0

    try:
        while True:
            color, depth = cam.grab()

            # ── Run YOLO only every N frames ──
            if frame_idx % INFER_EVERY == 0:
                t0 = time.time()
                results = model.predict(
                    source=color,
                    imgsz=YOLO_IMGSZ,
                    conf=CONF_THRESH,
                    iou=IOU_THRESH,
                    verbose=False,
                    device="cpu",
                )
                inf_ms = (time.time() - t0) * 1000.0

                # Cache raw detections
                if results and results[0].boxes is not None and len(results[0].boxes):
                    b = results[0].boxes
                    cached_dets = list(zip(
                        b.xyxy[:,0].tolist(), b.xyxy[:,1].tolist(),
                        b.xyxy[:,2].tolist(), b.xyxy[:,3].tolist(),
                        b.conf.tolist(), b.cls.tolist()
                    ))
                else:
                    cached_dets = []

            frame_idx += 1

            # Draw persisted boxes on every frame (cheap)
            display = color.copy()
            det_info = draw_boxes(display, cached_dets, depth, cam.depth_scale, names)

            # Console print (throttled)
            if det_info and frame_idx % 30 == 0:
                s = ", ".join(
                    f"{n}({c:.0%},{d:.1f}m)" if d>0 else f"{n}({c:.0%})"
                    for n,c,d in det_info
                )
                print(f"  [DET] {s}")

            # FPS
            fps_count += 1
            now = time.time()
            if now - fps_t0 >= 1.0:
                fps = fps_count / (now - fps_t0)
                fps_count = 0
                fps_t0 = now

            # HUD bar
            ov = display.copy()
            cv2.rectangle(ov, (0,0), (display.shape[1], 28), (0,0,0), -1)
            cv2.addWeighted(ov, 0.6, display, 0.4, 0, display)
            hud = (f"FPS:{fps:.1f}  Inf:{inf_ms:.0f}ms  "
                   f"Obj:{len(cached_dets)}  [{CAM_W}x{CAM_H}]  "
                   f"[q]uit [s]ave")
            cv2.putText(display, hud, (6, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0,255,200), 1, cv2.LINE_AA)

            cv2.imshow("YOLOv8 + RealSense D435i", display)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            elif key == ord('s'):
                fn = f"yolo_{time.strftime('%H%M%S')}.png"
                cv2.imwrite(fn, display)
                print(f"  [SAVED] {fn}")

    except KeyboardInterrupt:
        print("\n[INFO] Interrupted.")
    finally:
        cam.stop()
        cv2.destroyAllWindows()
        print("[INFO] Done.")


if __name__ == '__main__':
    main()
