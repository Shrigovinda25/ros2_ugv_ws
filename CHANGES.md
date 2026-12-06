# ros2_ugv_ws changes (2026-11-16)

## New command flow: the Pixhawk sends cmd_vel

```
Pixhawk (MAVLink)  ─┐
                    ├─> pixhawk_bridge ─> /pixhawk/cmd_vel ─> safety_filter ─> /cmd_vel ─> ztr_motor_driver
Dummy values  ──────┘        ▲                                   ▲    ▲
(from dashboard)             │ /ugv/control_mode, /ugv/dummy_cmd │    │ /scan, /ugv/depth_sectors
                         web_server (dashboard) ── /ugv/armed ───┘
```

- **`pixhawk_bridge`** (new). There are two modes, and you switch between them on the dashboard:
  - **PIXHAWK**: reads MAVLink directly (pymavlink, default `/dev/ttyACM0` @ 115200). It accepts:
    - `SET_POSITION_TARGET_LOCAL_NED` in a body frame (BODY_NED / BODY_OFFSET_NED / BODY_FRD): `vx` = forward m/s, `yaw_rate` (MAVLink clockwise-positive, flipped to ROS). World-frame (LOCAL_NED) velocities are rejected because the UGV has no reliable heading.
    - `MANUAL_CONTROL`: `x` = forward, `r` = yaw.
    - `RC_CHANNELS`: throttle and steering sticks (ch3 and ch1). This one is off by default; add `rc_channels` to the `mavlink_inputs` parameter to enable it.
    - Or set `pixhawk_source:=ros` to take a Twist from a ROS topic instead (default `/mavros/setpoint_velocity/cmd_vel_unstamped`).
    If no command arrives for 0.5 s, the bridge publishes nothing and the safety filter stops the robot.
  - **DUMMY PIXHAWK**: publishes dummy values set on the dashboard. Profiles are `constant` (your linear/angular sliders), `pattern` (straight, left turn, straight, right turn, repeating) and `stop`.
  - **MANUAL**: drive with the arrow keys in the dashboard at 25 % speed (0.09 m/s, 0.375 rad/s). Up = forward, Down = reverse, Left/Right = turn; hold two keys for an arc. Releasing the keys, switching tabs or losing window focus sends a stop. If key updates stop arriving for 0.4 s (browser closed, Wi‑Fi drop), the bridge stops publishing and the safety filter halts. The safety filter still applies in this mode. Change the speed with the `manual_speed_fraction` parameter.
- **`safety_filter`** (new; replaces `obstacle_avoidance.py` and `fused_avoidance.py`, which are deleted). It is the only node that publishes `/cmd_vel`. It outputs zero when the robot is disarmed, when the dashboard arm heartbeat is older than 1.5 s, when the command is older than 0.5 s, or when the lidar scan is older than 0.5 s. Otherwise it passes the command through, slows down near obstacles, and with `avoid_mode:=steer` (the default) turns in place toward the clearer side while the front is blocked. If it is boxed in, it reverses briefly, then halts. `avoid_mode:=stop` only stops. All distances are measured from the robot's footprint (0.45 × 0.41 m), not from the lidar. Laser placement comes from TF.
- **Dashboard**: has PIXHAWK / DUMMY PIXHAWK / MANUAL buttons (switching modes always disarms), dummy controls, an arm switch, a big STOP button, safety filter status and Pixhawk link status. The GPS waypoint map, RRT planner and Wi‑Fi position input are removed.

### Run
```bash
ros2 launch ugv_bringup bringup.launch.py                                   # Pixhawk mode
ros2 launch ugv_bringup bringup.launch.py initial_mode:=dummy               # dummy Pixhawk
ros2 launch ugv_bringup bringup.launch.py pixhawk_connection:=udpin:0.0.0.0:14550   # Pixhawk over UDP / telemetry bridge
ros2 launch ugv_bringup bringup.launch.py avoid_mode:=stop                  # stop only, no steering
```
Then open `http://<pi-ip>:8080`, pick a mode, and arm.

### One-time setup on the Pi
```bash
pip3 install -r src/ugv_bringup/requirements.txt --break-system-packages   # pymavlink, pynmea2, ...
sudo cp src/ugv_bringup/udev/99-ugv.rules /etc/udev/rules.d/ && sudo udevadm control --reload && sudo udevadm trigger
sudo usermod -aG dialout $USER        # serial access for lidar / Pixhawk / GPS (log out and back in)
src/ugv_bringup/www/vendor/get_leaflet.sh   # optional: map library works offline
rm -rf build install log && colcon build --symlink-install
```

## Review fixes (all except the open dashboard: no password, path traversal, left as requested)

| # | Fix |
|---|---|
| 1 | `hardware.launch.py` no longer overrides the motor pins, so the corrected 16/20 and 5/6 mapping is what runs. **Bench-test with the wheels off the ground.** |
| 4 | GPS waypoint mode, dead-reckoned yaw and the wrong bearing sign are removed (the Pixhawk now does the steering). |
| 5 | Stale lidar, command, arm and depth data now stop the robot. GPS older than 2 s is shown as no lock. |
| 6 | The safety filter is a real filter: it passes the input through (including zeros) and uses a footprint-wide corridor. |
| 7 | Front, rear and side distances are measured from the bumper or wheel edges, not from the lidar. |
| 8 | Only `safety_filter` publishes `/cmd_vel`. `web_server` and `ugv_dashboard` publish no motion commands. |
| 9 | The motor driver uses `wheel_base/2` (0.36 m from the URDF, so **measure it**), scales both wheels together when one saturates, declares `pwm_frequency`, and caps speed at 0.35 m/s. |
| 10 | IMU and encoders can be enabled with `use_imu:=true` / `use_encoders:=true`. The EKF only starts if one of them is on, and SLAM only starts with `use_slam:=true` plus odom. The MPU6050 I2C error 121 is a wiring fault and still needs fixing on the hardware. |
| 11 | Nav2 is not part of this flow. Its output is remapped to `/nav/cmd_vel` so it can never drive the motors directly. |
| 12 | The Nav2 footprint polygon replaces the 0.15 m radius. Speeds are capped at 0.35, `trans_stopped_velocity` is 0.05, and debug trajectories are off. |
| 13 | The encoder 2× error is fixed with a new `edges_per_pulse` parameter (default 2). Wheel radius and track still need **measuring**. |
| 14 | The lidar port is `/dev/rplidar` (udev rule), then `/dev/serial/by-id`, then `/dev/ttyUSB0`. There is no more "pick ttyUSB1". |
| 15 | `gps_link` is added to the URDF. **The offset is a placeholder: measure it.** `base_footprint` is now the URDF root, and EKF, SLAM and Nav2 use it. |
| 16 | Wi‑Fi geolocation: Mozilla (dead) is removed, an API key is required, it publishes `STATUS_NO_FIX` with the correct covariance, and the `log_error` crash is fixed. It is no longer used for driving. |
| 17 | GPS: reads are non-blocking, no fix publishes NaN, altitude is above the ellipsoid, checksums are verified, the stamp is the fix time, and the fix times out after 2 s. |
| 18 | All nodes handle Jazzy `ExternalShutdownException` and use `rclpy.try_shutdown()`. The motor driver stops the motors on exit. |
| 19 | Depth sectors use a mid-height band and the 10th percentile. Unknown depth (−1) never counts as clear. |
| 20 | Only `web_server` opens the RealSense. `ugv_dashboard` is now a view-only lidar and status window. |
| 21 | RRT is removed. |
| 22 | The YOLO model is installed to `share/ugv_bringup/models/` and loaded from there. It is never auto-downloaded. |
| 23 | Hard-coded `/home/carrugv` paths and the forced `WAYLAND_DISPLAY` are removed. |
| 24–25 | The shared dashboard state is locked. MJPEG streams end when the browser tab closes. All POST bodies are validated. |
| 26 | The dashboard loads Leaflet from `www/vendor/` first and falls back to the CDN. The map defaults to Esri satellite, with CARTO streets as the second layer. OpenStreetMap's own servers block pages served from a local IP, so they are no longer used. With no internet, the map falls back to an offline grid. |
| 27 | The safety filter takes the laser pose from TF. The URDF has a note on checking the lidar's 0° direction. |
| 28 | EKF runs at 20 Hz (it missed 30 Hz on the Pi), unused IMU options are removed, and the MPU6050 calibrates gyro bias at startup (keep the robot still). |
| 29–30 | Speed limits are aligned to 0.35 m/s everywhere, and the DWB tuning is fixed. |
| 31–33 | `package.xml`, `setup.py` (recursive `www/` install, models, udev, all entry points), `requirements.txt` and the `wifi_geolocation` packaging are fixed. |
| 35–37 | URDF root inertia warning fixed, duplicated code removed, `innerHTML` replaced with `textContent`, `.gitignore` added, `yolo_realsense_detect` docstring corrected. |

Not changed on purpose: #2 and #3 (open dashboard, file reads), #34 (`ugv_interfaces` still unused).

## Tests
`src/ugv_bringup/test/test_safety_logic.py` and `test_pixhawk_logic.py` run without ROS (`python3 -m pytest src/ugv_bringup/test`). The bridge was also smoke-tested against real MAVLink packets over UDP. The safety filter, the web API and the dashboard UI (headless Chromium) were exercised with stubbed ROS. None of this was run on the robot or under real ROS 2.
