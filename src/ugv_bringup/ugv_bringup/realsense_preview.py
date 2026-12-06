#!/usr/bin/env python3
"""
Intel RealSense D435i — Live Depth + Color Preview
===================================================
Opens the D435i camera via pyrealsense2, streams color (RGB) and depth
frames, and displays three views side-by-side in a single OpenCV window:

  1. Color image (640×480)
  2. Depth image (colorized with JET colormap)
  3. Depth overlay on color (blended)

Controls:
  q / ESC  — Quit
  s        — Save current frame as PNG snapshot
  +/-      — Increase / decrease depth clipping distance

Designed to run standalone (no ROS 2 required).
"""

import sys
import time
import numpy as np
import cv2

try:
    import pyrealsense2 as rs
except ImportError:
    print("[ERROR] pyrealsense2 is not installed. Install with:")
    print("  pip3 install pyrealsense2")
    sys.exit(1)


# ─────────────────────────── Configuration ───────────────────────────
WIDTH = 640
HEIGHT = 480
FPS = 30
DEPTH_CLIP_M = 4.0          # Max depth clipping (meters)
COLORMAP = cv2.COLORMAP_JET  # Depth colormap
BLEND_ALPHA = 0.5            # Overlay blending factor
# ─────────────────────────────────────────────────────────────────────


def create_pipeline():
    """Configure and start the RealSense pipeline."""
    pipeline = rs.pipeline()
    config = rs.config()

    # Check that a RealSense device is connected
    ctx = rs.context()
    devices = ctx.query_devices()
    if len(devices) == 0:
        print("[ERROR] No Intel RealSense device detected!")
        print("  • Check USB connection (use USB 3.0 port)")
        print("  • Try: lsusb | grep Intel")
        sys.exit(1)

    dev = devices[0]
    dev_name = dev.get_info(rs.camera_info.name)
    dev_serial = dev.get_info(rs.camera_info.serial_number)
    dev_fw = dev.get_info(rs.camera_info.firmware_version)
    print(f"[INFO] Found device: {dev_name}")
    print(f"       Serial:   {dev_serial}")
    print(f"       Firmware: {dev_fw}")

    # Enable streams
    config.enable_stream(rs.stream.depth, WIDTH, HEIGHT, rs.format.z16, FPS)
    config.enable_stream(rs.stream.color, WIDTH, HEIGHT, rs.format.bgr8, FPS)

    # Start streaming
    profile = pipeline.start(config)

    # Get depth sensor and configure
    depth_sensor = profile.get_device().first_depth_sensor()
    depth_scale = depth_sensor.get_depth_scale()
    print(f"[INFO] Depth scale: {depth_scale:.6f} m/unit")

    # Try to enable auto-exposure
    if depth_sensor.supports(rs.option.enable_auto_exposure):
        depth_sensor.set_option(rs.option.enable_auto_exposure, 1)

    return pipeline, profile, depth_scale


def render_hud(frame, fps, depth_clip, min_depth, max_depth):
    """Draw heads-up display info on the frame."""
    h, w = frame.shape[:2]
    
    # Semi-transparent background bar
    overlay = frame.copy()
    cv2.rectangle(overlay, (0, 0), (w, 36), (0, 0, 0), -1)
    cv2.addWeighted(overlay, 0.6, frame, 0.4, 0, frame)

    # Info text
    info = (
        f"FPS: {fps:.1f}  |  "
        f"Clip: {depth_clip:.1f}m  |  "
        f"Depth range: {min_depth:.2f}m - {max_depth:.2f}m  |  "
        f"[q]uit  [s]ave  [+/-] clip"
    )
    cv2.putText(frame, info, (10, 24),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 200), 1, cv2.LINE_AA)


def main():
    print("=" * 60)
    print("  Intel RealSense D435i — Depth Camera Preview")
    print("=" * 60)
    print()

    pipeline, profile, depth_scale = create_pipeline()

    # Align depth to color
    align = rs.align(rs.stream.color)

    # Depth clipping
    depth_clip = DEPTH_CLIP_M

    # Temporal filter for smoother depth
    temporal_filter = rs.temporal_filter()
    spatial_filter = rs.spatial_filter()
    hole_filling = rs.hole_filling_filter()

    # FPS counter
    frame_count = 0
    fps = 0.0
    t_start = time.time()

    print()
    print("[INFO] Streaming started. Press 'q' or ESC to quit.")
    print()

    try:
        while True:
            # Wait for a coherent pair of frames
            frames = pipeline.wait_for_frames()

            # Align depth to color viewport
            aligned_frames = align.process(frames)
            depth_frame = aligned_frames.get_depth_frame()
            color_frame = aligned_frames.get_color_frame()

            if not depth_frame or not color_frame:
                continue

            # Apply post-processing filters
            depth_frame = spatial_filter.process(depth_frame)
            depth_frame = temporal_filter.process(depth_frame)
            depth_frame = hole_filling.process(depth_frame)

            # Convert to numpy arrays
            depth_image = np.asanyarray(depth_frame.get_data())
            color_image = np.asanyarray(color_frame.get_data())

            # Clip depth to max distance
            clip_dist_units = depth_clip / depth_scale
            depth_clipped = np.where(depth_image > clip_dist_units, 0, depth_image)

            # Stats
            valid_mask = depth_clipped > 0
            if np.any(valid_mask):
                min_depth_m = depth_clipped[valid_mask].min() * depth_scale
                max_depth_m = depth_clipped[valid_mask].max() * depth_scale
            else:
                min_depth_m = 0.0
                max_depth_m = 0.0

            # Normalize depth for colormap (0–255)
            depth_normalized = cv2.normalize(
                depth_clipped, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U
            )
            depth_colormap = cv2.applyColorMap(depth_normalized, COLORMAP)

            # Black out regions with no depth data
            depth_colormap[depth_clipped == 0] = [0, 0, 0]

            # Create blended overlay
            overlay = cv2.addWeighted(color_image, BLEND_ALPHA, depth_colormap, 1 - BLEND_ALPHA, 0)

            # Add labels to each panel
            label_color = (255, 255, 255)
            label_bg = (40, 40, 40)
            
            for img, label in [(color_image, "COLOR"), 
                               (depth_colormap, "DEPTH"), 
                               (overlay, "OVERLAY")]:
                (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
                cv2.rectangle(img, (5, HEIGHT - 35), (15 + tw, HEIGHT - 10), label_bg, -1)
                cv2.putText(img, label, (10, HEIGHT - 16),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, label_color, 2, cv2.LINE_AA)

            # Stack all three views horizontally
            combined = np.hstack([color_image, depth_colormap, overlay])

            # FPS calculation
            frame_count += 1
            elapsed = time.time() - t_start
            if elapsed >= 1.0:
                fps = frame_count / elapsed
                frame_count = 0
                t_start = time.time()

            # Draw HUD
            render_hud(combined, fps, depth_clip, min_depth_m, max_depth_m)

            # Display
            cv2.namedWindow("RealSense D435i Preview", cv2.WINDOW_AUTOSIZE)
            cv2.imshow("RealSense D435i Preview", combined)

            # Keyboard handling
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q') or key == 27:  # q or ESC
                break
            elif key == ord('s'):
                ts = time.strftime("%Y%m%d_%H%M%S")
                cv2.imwrite(f"realsense_color_{ts}.png", color_image)
                cv2.imwrite(f"realsense_depth_{ts}.png", depth_colormap)
                cv2.imwrite(f"realsense_overlay_{ts}.png", overlay)
                print(f"[SAVED] Snapshots saved with timestamp {ts}")
            elif key == ord('+') or key == ord('='):
                depth_clip = min(depth_clip + 0.5, 16.0)
                print(f"[INFO] Depth clip distance: {depth_clip:.1f}m")
            elif key == ord('-') or key == ord('_'):
                depth_clip = max(depth_clip - 0.5, 0.5)
                print(f"[INFO] Depth clip distance: {depth_clip:.1f}m")

    except KeyboardInterrupt:
        print("\n[INFO] Interrupted by user.")
    finally:
        print("[INFO] Stopping pipeline...")
        pipeline.stop()
        cv2.destroyAllWindows()
        print("[INFO] Done.")


if __name__ == '__main__':
    main()
