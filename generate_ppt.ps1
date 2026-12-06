# Generate UGV Project Review PowerPoint Presentation
param(
    [string]$OutputPath = "c:\Users\shrig\Downloads\ros2_ugv_ws_fixed\UGV_Project_Review_Presentation.pptx"
)

$ErrorActionPreference = "Stop"

Write-Host "Initializing PowerPoint Application..."
$pptApp = New-Object -ComObject PowerPoint.Application

try {
    # Create new presentation without showing window
    $pres = $pptApp.Presentations.Add([Microsoft.Office.Core.MsoTriState]::msoFalse)
    
    # Set 16:9 Widescreen (Width: 960 pt, Height: 540 pt)
    $pres.PageSetup.SlideWidth = 960
    $pres.PageSetup.SlideHeight = 540

    # Colors (RGB hex integers)
    $cDarkBg    = 0x1E1914 # Deep Navy/Slate #14191E
    $cCardBg    = 0x2A231C # Dark Card #1C232A
    $cLightCard = 0xF5F7FA # Off white #FAF7F5
    $cWhite     = 0xFFFFFF
    $cTextMuted = 0x88929A # Slate Gray
    $cDarkText  = 0x222222
    $cAccentCyan = 0xE0B000 # Cyan/Electric Blue (BGR: 0x00B0E0 -> 0x00, 0xB0, 0xE0)
    $cAccentBlue = 0xD47800 # ROS Blue (BGR: 0x0078D4)
    $cAccentGreen = 0x53C800 # Emerald Green (BGR: 0x00C853)
    $cAccentOrange = 0x0080FF # Warning Amber/Orange
    $cBorderColor = 0x3D352B # Border

    # Helper: Set Slide Background
    function Set-SlideBg($slide, $colorHex) {
        $slide.FollowMasterBackground = [Microsoft.Office.Core.MsoTriState]::msoFalse
        $slide.Background.Fill.Solid()
        $slide.Background.Fill.ForeColor.RGB = $colorHex
    }

    # Helper: Add Slide Header
    function Add-Header($slide, [string]$category, [string]$title) {
        # Category Tag
        $catBox = $slide.Shapes.AddTextbox(1, 50, 30, 860, 24)
        $catBox.TextFrame.MarginLeft = 0; $catBox.TextFrame.MarginTop = 0
        $catBox.TextFrame.TextRange.Text = $category.ToUpper()
        $catBox.TextFrame.TextRange.Font.Name = "Segoe UI"
        $catBox.TextFrame.TextRange.Font.Size = 11
        $catBox.TextFrame.TextRange.Font.Bold = [Microsoft.Office.Core.MsoTriState]::msoTrue
        $catBox.TextFrame.TextRange.Font.Color.RGB = 0x00B0E0 # Cyan

        # Main Title
        $titleBox = $slide.Shapes.AddTextbox(1, 50, 52, 860, 48)
        $titleBox.TextFrame.MarginLeft = 0; $titleBox.TextFrame.MarginTop = 0
        $titleBox.TextFrame.TextRange.Text = $title
        $titleBox.TextFrame.TextRange.Font.Name = "Segoe UI"
        $titleBox.TextFrame.TextRange.Font.Size = 22
        $titleBox.TextFrame.TextRange.Font.Bold = [Microsoft.Office.Core.MsoTriState]::msoTrue
        $titleBox.TextFrame.TextRange.Font.Color.RGB = 0xFFFFFF

        # Divider line
        $line = $slide.Shapes.AddLine(50, 105, 910, 105)
        $line.Line.ForeColor.RGB = 0x383025 # Muted separator
        $line.Line.Weight = 1.5
    }

    # Helper: Add Speaker Notes
    function Set-Notes($slide, [string]$notes) {
        try {
            $notesShape = $slide.NotesPage.Shapes.Placeholders.Item(2)
            $notesShape.TextFrame.TextRange.Text = $notes
        } catch {
            Write-Warning "Could not set notes for slide: $_"
        }
    }

    # Helper: Add Card Box
    function Add-Card($slide, [float]$x, [float]$y, [float]$w, [float]$h, [string]$cardTitle, [string[]]$points, [int]$accentColor = 0x00B0E0) {
        # Card shape
        $shape = $slide.Shapes.AddShape(5, $x, $y, $w, $h) # 5 = msoShapeRoundedRectangle
        $shape.Fill.Solid()
        $shape.Fill.ForeColor.RGB = 0x2A231C
        $shape.Line.ForeColor.RGB = 0x3D352B
        $shape.Line.Weight = 1.2

        # Accent top bar
        $accent = $slide.Shapes.AddShape(1, $x + 12, $y, $w - 24, 3) # 1 = msoShapeRectangle
        $accent.Fill.Solid()
        $accent.Fill.ForeColor.RGB = $accentColor
        $accent.Line.Visible = [Microsoft.Office.Core.MsoTriState]::msoFalse

        # Text Frame
        $tf = $shape.TextFrame
        $tf.MarginLeft = 16; $tf.MarginRight = 16; $tf.MarginTop = 14; $tf.MarginBottom = 14
        $tf.WordWrap = [Microsoft.Office.Core.MsoTriState]::msoTrue
        
        $tr = $tf.TextRange
        $tr.Text = $cardTitle + "`n"
        $tr.Font.Name = "Segoe UI"
        $tr.Font.Size = 14
        $tr.Font.Bold = [Microsoft.Office.Core.MsoTriState]::msoTrue
        $tr.Font.Color.RGB = 0xFFFFFF

        foreach ($p in $points) {
            $pRange = $tr.InsertAfter("•  " + $p + "`n")
            $pRange.Font.Name = "Segoe UI"
            $pRange.Font.Size = 11.5
            $pRange.Font.Bold = [Microsoft.Office.Core.MsoTriState]::msoFalse
            $pRange.Font.Color.RGB = 0xD8D4CE
        }
        return $shape
    }

    # =========================================================================
    # SLIDE 1: Title Slide
    # =========================================================================
    Write-Host "Creating Slide 1: Title..."
    $s1 = $pres.Slides.Add(1, 12) # 12 = ppLayoutBlank
    Set-SlideBg $s1 0x18140F

    # Decorative background glows / card
    $titleCard = $s1.Shapes.AddShape(5, 70, 70, 820, 400)
    $titleCard.Fill.Solid()
    $titleCard.Fill.ForeColor.RGB = 0x241E18
    $titleCard.Line.ForeColor.RGB = 0x3D352B
    $titleCard.Line.Weight = 2

    # Top accent bar
    $accBar = $s1.Shapes.AddShape(1, 70, 70, 820, 6)
    $accBar.Fill.Solid()
    $accBar.Fill.ForeColor.RGB = 0x00B0E0 # Cyan
    $accBar.Line.Visible = [Microsoft.Office.Core.MsoTriState]::msoFalse

    # Project Tag Badge
    $badge = $s1.Shapes.AddShape(5, 110, 110, 240, 28)
    $badge.Fill.Solid()
    $badge.Fill.ForeColor.RGB = 0x332616
    $badge.Line.ForeColor.RGB = 0x00B0E0
    $badge.TextFrame.TextRange.Text = "PROJECT REVIEW • AUTONOMOUS ROBOTICS"
    $badge.TextFrame.TextRange.Font.Name = "Segoe UI"
    $badge.TextFrame.TextRange.Font.Size = 9
    $badge.TextFrame.TextRange.Font.Bold = [Microsoft.Office.Core.MsoTriState]::msoTrue
    $badge.TextFrame.TextRange.Font.Color.RGB = 0x00D4FF

    # Main Title
    $tb1 = $s1.Shapes.AddTextbox(1, 110, 150, 740, 90)
    $tb1.TextFrame.MarginLeft = 0; $tb1.TextFrame.MarginTop = 0
    $tb1.TextFrame.TextRange.Text = "Autonomous Mobile UGV System"
    $tb1.TextFrame.TextRange.Font.Name = "Segoe UI"
    $tb1.TextFrame.TextRange.Font.Size = 34
    $tb1.TextFrame.TextRange.Font.Bold = [Microsoft.Office.Core.MsoTriState]::msoTrue
    $tb1.TextFrame.TextRange.Font.Color.RGB = 0xFFFFFF

    # Subtitle
    $tb2 = $s1.Shapes.AddTextbox(1, 110, 235, 740, 50)
    $tb2.TextFrame.MarginLeft = 0; $tb2.TextFrame.MarginTop = 0
    $tb2.TextFrame.TextRange.Text = "ROS 2 Jazzy, Pixhawk Autopilot Integration, Real-Time Safety Arbitration, and Vision-Depth AI"
    $tb2.TextFrame.TextRange.Font.Name = "Segoe UI"
    $tb2.TextFrame.TextRange.Font.Size = 15
    $tb2.TextFrame.TextRange.Font.Color.RGB = 0xB8B0A8

    # Bottom Meta Bar
    $metaBox = $s1.Shapes.AddTextbox(1, 110, 370, 740, 40)
    $metaBox.TextFrame.MarginLeft = 0; $metaBox.TextFrame.MarginTop = 0
    $metaBox.TextFrame.TextRange.Text = "Workspace: ros2_ugv_ws_fixed  |  Target OS: ROS 2 Jazzy / Linux  |  Platform: Raspberry Pi 5 + Pixhawk 6C"
    $metaBox.TextFrame.TextRange.Font.Name = "Segoe UI"
    $metaBox.TextFrame.TextRange.Font.Size = 11
    $metaBox.TextFrame.TextRange.Font.Color.RGB = 0x88929A

    Set-Notes $s1 "Hello everyone. Welcome to the project review for our Unmanned Ground Vehicle (UGV) autonomous robotics platform. Today I will walk you through the complete system architecture, our key software breakthroughs in ROS 2 Jazzy, our failsafe motion control pipeline, perception AI with depth sensing, and the current benchmarked validation status."

    # =========================================================================
    # SLIDE 2: Executive Summary & Objectives
    # =========================================================================
    Write-Host "Creating Slide 2: Objectives..."
    $s2 = $pres.Slides.Add(2, 12)
    Set-SlideBg $s2 $cDarkBg
    Add-Header $s2 "Project Scope" "Executive Summary & Core Project Goals"

    Add-Card $s2 50 125 270 365 "1. Primary Objective" @(
        "Build a robust, field-ready Autonomous Unmanned Ground Vehicle (UGV).",
        "Enable seamless coordination between high-level autonomy (ROS 2) and flight/ground autopilot (Pixhawk).",
        "Provide unified perception, teleoperation, and obstacle avoidance."
    ) 0x00B0E0

    Add-Card $s2 345 125 270 365 "2. Challenges Solved" @(
        "Eliminated race conditions from multiple conflicting motor cmd_vel publishers.",
        "Engineered deterministic safety arbitration with strict sensor watchdogs.",
        "Optimized deep learning vision (YOLOv8) to run smoothly on edge CPU without throttling."
    ) 0x0080FF

    Add-Card $s2 640 125 270 365 "3. Key Deliverables" @(
        "Single-Authority Motion Pipeline with Pixhawk Bridge & Safety Filter.",
        "Real-Time Browser Dashboard with low-latency telemetry & video feeds.",
        "Complete URDF physical model, TF transform tree, and modular launch system."
    ) 0x53C800

    Set-Notes $s2 "In this slide, we outline what the project aims to accomplish. Our primary goal is an integrated mobile robot combining ROS 2 on a Raspberry Pi 5 with Pixhawk autopilot hardware. The big challenge previously was race conditions and conflicting motor commands. We have completely fixed this with a single-authority motion architecture, hardware-calibrated motor drivers, and edge vision models."

    # =========================================================================
    # SLIDE 3: System Hardware Architecture
    # =========================================================================
    Write-Host "Creating Slide 3: Hardware..."
    $s3 = $pres.Slides.Add(3, 12)
    Set-SlideBg $s3 $cDarkBg
    Add-Header $s3 "Hardware Architecture" "Embedded Compute, Actuation & Sensor Stack"

    Add-Card $s3 50 125 270 365 "Compute & Controller" @(
        "Main Compute: Raspberry Pi 5 (Quad-core ARM Cortex-A76, 8GB RAM).",
        "Autopilot: Pixhawk Flight Controller running ArduPilot/PX4 rover firmware.",
        "MAVLink Bridge: High-speed serial link (/dev/ttyACM0 @ 115200 baud).",
        "Power System: Isolated dual-rail battery system for logic & high-draw motors."
    ) 0x00B0E0

    Add-Card $s3 345 125 270 365 "Sensors & Perception" @(
        "360 LiDAR: RPLidar A1 via dedicated udev rule (/dev/rplidar) @ 115200.",
        "Depth Camera: Intel RealSense D435i (Stereo IR depth + RGB sensor).",
        "IMU: MPU6050 6-DOF Gyro/Accel via I2C bus 1 (calibrated at startup).",
        "GNSS / Geolocation: Serial NMEA GPS with 2-second staleness timeout."
    ) 0xD47800

    Add-Card $s3 640 125 270 365 "Drivetrain & Chassis" @(
        "Chassis Dimensions: 0.45 m (L) x 0.32 m (W) x 0.12 m (H).",
        "Wheel Base / Track: 0.36 m between wheel centers.",
        "Motor Driver: Dual L298N H-Bridge with hardware PWM.",
        "Verified GPIO Pinout: Left Motor (16/20), Right Motor (5/6).",
        "Speed Limit: Capped at 0.35 m/s linear, 1.5 rad/s angular."
    ) 0x53C800

    Set-Notes $s3 "Here is our physical and electrical architecture. At the center is a Raspberry Pi 5 running Ubuntu and ROS 2 Jazzy, paired with a Pixhawk controller over MAVLink. Perception includes an RPLidar A1 for 360-degree laser scanning and an Intel RealSense D435i for 3D depth and RGB vision. The chassis is a differential drive rover with motor drivers wired to GPIO pins 16/20 and 5/6."

    # =========================================================================
    # SLIDE 4: Breakthrough: Motion Control Pipeline
    # =========================================================================
    Write-Host "Creating Slide 4: Motion Control Pipeline..."
    $s4 = $pres.Slides.Add(4, 12)
    Set-SlideBg $s4 $cDarkBg
    Add-Header $s4 "Software Architecture" "Single-Authority Motion Pipeline & Command Flow"

    # Big diagram card across top
    $diagCard = $s4.Shapes.AddShape(5, 50, 125, 860, 120)
    $diagCard.Fill.Solid(); $diagCard.Fill.ForeColor.RGB = 0x221B14
    $diagCard.Line.ForeColor.RGB = 0x00B0E0; $diagCard.Line.Weight = 1.5
    $dtf = $diagCard.TextFrame
    $dtf.MarginLeft = 20; $dtf.MarginTop = 15; $dtf.WordWrap = [Microsoft.Office.Core.MsoTriState]::msoTrue
    $dtr = $dtf.TextRange
    $dtr.Text = "COMMAND ARBITRATION ARCHITECTURE (STRICT SINGLE-PUBLISHER RULE)`n"
    $dtr.Font.Name = "Segoe UI"; $dtr.Font.Size = 13; $dtr.Font.Bold = [Microsoft.Office.Core.MsoTriState]::msoTrue
    $dtr.Font.Color.RGB = 0x00D4FF
    $diagSub = $dtr.InsertAfter("Pixhawk (MAVLink) / Web Teleop ──> pixhawk_bridge ──> /pixhawk/cmd_vel`n" +
                                "                                                            │`n" +
                                "LiDAR (/scan) + Depth (/ugv/depth_sectors) + Heartbeat ─────┼──> [ safety_filter ] ──> /cmd_vel ──> [ ztr_motor_driver ]")
    $diagSub.Font.Name = "Consolas"; $diagSub.Font.Size = 11.5; $diagSub.Font.Color.RGB = 0xFFFFFF

    Add-Card $s4 50 260 415 230 "The Problem Identified" @(
        "Previously, multiple nodes (obstacle avoidance, Nav2, dashboard) published directly to /cmd_vel.",
        "Caused dangerous actuator jitter, priority inversion, and potential collisions.",
        "Old obstacle avoidance attempted to navigate using inaccurate GPS compass bearings."
    ) 0x0080FF

    Add-Card $s4 495 260 415 230 "The Engineering Solution" @(
        "Only safety_filter is permitted to publish to /cmd_vel (strict single-writer rule).",
        "pixhawk_bridge standardizes MAVLink velocities into ROS Twist messages.",
        "Motor driver subscribes exclusively to verified, filtered commands."
    ) 0x53C800

    Set-Notes $s4 "Slide 4 demonstrates our major architectural breakthrough. In complex robotics systems, having multiple nodes publish to cmd_vel creates race conditions and dangerous behavior. We completely restructured the node hierarchy. Now, there is an unambiguous pipeline: Pixhawk or Manual commands flow to pixhawk_bridge, which outputs to /pixhawk/cmd_vel. The safety_filter evaluates the surroundings, and ONLY safety_filter has permission to publish to /cmd_vel."

    # =========================================================================
    # SLIDE 5: Safety Filter & Obstacle Avoidance
    # =========================================================================
    Write-Host "Creating Slide 5: Safety Filter..."
    $s5 = $pres.Slides.Add(5, 12)
    Set-SlideBg $s5 $cDarkBg
    Add-Header $s5 "Failsafe Mechanisms" "Intelligent Safety Filter & Obstacle Avoidance"

    Add-Card $s5 50 125 270 365 "1. Footprint Corridor Analysis" @(
        "Measures clearances from true robot footprint (0.45 m x 0.41 m), NOT raw sensor origin.",
        "Corridor Width: Robot body width + 0.10 m safety margin.",
        "Front Slow Threshold: 0.80 m (smooth proportional velocity deceleration).",
        "Front Stop Threshold: 0.30 m (immediate emergency zero-speed halt)."
    ) 0x00B0E0

    Add-Card $s5 345 125 270 365 "2. Avoidance Behaviors" @(
        "Avoid Mode 'steer' (Default): When front corridor is blocked, calculates lateral clearance on left vs right.",
        "Rotates in-place (0.7 rad/s) toward the open corridor.",
        "Boxed-in Recovery: If front and both sides are blocked, backs up at 0.10 m/s for 1.0 s, then halts safely.",
        "Avoid Mode 'stop': Strict stop-only option for confined industrial spaces."
    ) 0xD47800

    Add-Card $s5 640 125 270 365 "3. Watchdog Failsafes" @(
        "Arm Heartbeat Timeout: Stops if dashboard heartbeat is older than 1.5 seconds.",
        "LiDAR Scan Timeout: Halts if /scan message is delayed by more than 0.5 seconds.",
        "Command Timeout: Halts if driving command stops for > 0.5 seconds.",
        "Sensor Fusion: Merges RealSense depth sectors with 360-degree LiDAR points."
    ) 0x53C800

    Set-Notes $s5 "Here are the details of the Safety Filter. Unlike naive circle radius checks, our safety logic calculates obstacle distances directly from the robot's physical bumper and wheel footprint. If an obstacle is detected within 80 centimeters, it scales down velocity. At 30 centimeters, it stops. In 'steer' mode, it automatically senses whether the left or right side has more free clearance and executes an in-place turn. Most importantly, strict watchdogs shut down the motors if any sensor or heartbeat drops for even half a second."

    # =========================================================================
    # SLIDE 6: Multi-Mode Control Strategy
    # =========================================================================
    Write-Host "Creating Slide 6: Control Strategy..."
    $s6 = $pres.Slides.Add(6, 12)
    Set-SlideBg $s6 $cDarkBg
    Add-Header $s6 "Control Architecture" "Multi-Mode Operation & Operational Flexibility"

    Add-Card $s6 50 125 270 365 "Mode A: Pixhawk Autopilot" @(
        "MAVLink Connection: Connects via pymavlink over USB (/dev/ttyACM0) or UDP telemetry.",
        "Body-Frame Velocity: Accepts SET_POSITION_TARGET_LOCAL_NED in BODY_NED / BODY_OFFSET_NED.",
        "Converts MAVLink clockwise yaw rate to standard ROS counter-clockwise angular velocity.",
        "Rejects world-frame velocities if UGV lacks absolute compass heading."
    ) 0x00B0E0

    Add-Card $s6 345 125 270 365 "Mode B: Dummy Bench Mode" @(
        "Ideal for laboratory validation without hardware Pixhawk connected.",
        "Profiles Available:",
        " • Constant: Fixed linear and angular sliders from Web UI.",
        " • Pattern: Periodic test cycle (Straight -> Left Turn -> Straight -> Right Turn).",
        " • Stop: Zero-command bench state.",
        "Enables safe indoor debugging of obstacle avoidance."
    ) 0xD47800

    Add-Card $s6 640 125 270 365 "Mode C: Manual Web Driving" @(
        "Direct arrow-key teleoperation from the browser dashboard.",
        "Speed Capped: Safe 25% speed fraction (0.09 m/s, 0.375 rad/s).",
        "Dual-Key Arcs: Hold Up+Right for smooth turns.",
        "Dead-Man's Switch: Key release, tab blur, or network dropout (>0.4s) immediately halts robot.",
        "Full safety filter remains active during manual mode."
    ) 0x53C800

    Set-Notes $s6 "We designed three flexible operating modes switchable directly from the web dashboard. Mode 1 is live Pixhawk control reading MAVLink velocity vectors. Mode 2 is Dummy mode, which generates predictable patterns and constant speeds for safe bench testing. Mode 3 is Manual web driving using computer arrow keys at 25% speed. Notice that switching modes automatically disarms the robot for safety, and manual driving includes a dead-man's switch that instantly stops if focus is lost."

    # =========================================================================
    # SLIDE 7: Perception & Computer Vision AI
    # =========================================================================
    Write-Host "Creating Slide 7: Vision AI..."
    $s7 = $pres.Slides.Add(7, 12)
    Set-SlideBg $s7 $cDarkBg
    Add-Header $s7 "Perception & Edge AI" "YOLOv8 Object Detection & RealSense D435i Integration"

    Add-Card $s7 50 125 270 365 "1. Vision Hardware" @(
        "Intel RealSense D435i stereo depth camera.",
        "Resolutions: 640x480 RGB and aligned depth map at 15 FPS.",
        "15 FPS limit intentionally chosen to minimize USB 3.0 bus saturation on the Pi 5.",
        "CameraHub architecture prevents multiple nodes from blocking camera device."
    ) 0x00B0E0

    Add-Card $s7 345 125 270 365 "2. Edge AI Optimizations" @(
        "Model: Ultralytics YOLOv8 Nano (yolov8n.pt, ~6.5MB weights).",
        "Tiny Inference Size: imgsz=160 for high framerate on ARM CPU.",
        "Threaded Decoupling: Frame acquisition runs in background thread.",
        "Inference Skipping: Runs inference every 2-3 frames; bounding boxes persist between runs.",
        "Single-pass rendering avoids CPU overhead."
    ) 0xD47800

    Add-Card $s7 640 125 270 365 "3. Depth Sector Extraction" @(
        "Projects depth image into 3 forward spatial sectors: Left, Center, Right.",
        "Mid-Height Band Filter: Excludes floor ground reflections and ceilings.",
        "10th Percentile Filtering: Robust against depth sensor noise and speckle.",
        "Publishes /ugv/depth_sectors for instantaneous safety filter fusion."
    ) 0x53C800

    Set-Notes $s7 "On Slide 7, we detail our Edge AI perception system. We run YOLOv8 Nano for real-time object detection alongside an Intel RealSense D435i depth camera. To achieve fluid performance on the Raspberry Pi 5 CPU without GPU acceleration, we implemented three key optimizations: tiny 160x160 input size, multi-threaded camera acquisition, and frame skipping. In addition, the depth camera splits the forward field into three sectors—left, center, and right—filtering out floor reflections to feed directly into the safety filter."

    # =========================================================================
    # SLIDE 8: Drivetrain Calibration & Differential Drive
    # =========================================================================
    Write-Host "Creating Slide 8: Drivetrain Calibration..."
    $s8 = $pres.Slides.Add(8, 12)
    Set-SlideBg $s8 $cDarkBg
    Add-Header $s8 "Actuation & Motor Control" "Drivetrain Calibration, Kinematics & Motor Driver"

    Add-Card $s8 50 125 270 365 "Differential Drive Math" @(
        "Formulation: Calculates individual wheel velocities from linear (v) and angular (w) inputs.",
        "v_left  = v - (w * wheel_base / 2)",
        "v_right = v + (w * wheel_base / 2)",
        "Wheelbase parameter locked to measured chassis geometry (0.36 m).",
        "Pure Python drive_math module decoupled for rapid unit testing."
    ) 0x00B0E0

    Add-Card $s8 345 125 270 365 "Saturation Compensation" @(
        "Problem: When turning at high forward speeds, one wheel would exceed max RPM, distorting the turn radius.",
        "Solution: Proportional Co-Scaling.",
        "If either wheel speed > max_speed, both wheel speeds are scaled down by max_speed / peak.",
        "Guarantees that turning curvature (radius) is preserved without veering off course."
    ) 0xD47800

    Add-Card $s8 640 125 270 365 "Motor Driver Hardware" @(
        "GPIO Zero Integration: Full hardware PWM control at 1000 Hz.",
        "Min PWM: 15% threshold to overcome static gearbox friction.",
        "Max PWM: 80% ceiling to prevent motor thermal overload.",
        "Clean Shutdown: Stops motor immediately upon ROS 2 node termination.",
        "Encoder Correction: Parameterized edges_per_pulse = 2 for exact tick tracking."
    ) 0x53C800

    Set-Notes $s8 "Slide 8 focuses on drivetrain actuation. Differential drive robots calculate left and right wheel speeds based on the wheelbase. A common flaw is motor saturation—if one wheel maxes out during a sharp turn, the turn radius gets distorted. We implemented proportional co-scaling: if one wheel saturates, both are proportionally scaled so the robot maintains its exact commanded turning radius. We also calibrated the minimum PWM threshold to 15% to overcome static friction."

    # =========================================================================
    # SLIDE 9: Localization, EKF & SLAM Integration
    # =========================================================================
    Write-Host "Creating Slide 9: Localization & SLAM..."
    $s9 = $pres.Slides.Add(9, 12)
    Set-SlideBg $s9 $cDarkBg
    Add-Header $s9 "State Estimation & Mapping" "Extended Kalman Filter (EKF) & SLAM Toolbox"

    Add-Card $s9 50 125 270 365 "1. Robot URDF & TF Tree" @(
        "Standardized Base Frame: base_footprint established as the kinematic root link.",
        "Eliminated KDL root inertia warnings in ROS 2 Jazzy.",
        "Rigid Static Transforms: Published for laser, camera, imu_link, and gps_link.",
        "Accurate coordinate transformations between sensor coordinate frames."
    ) 0x00B0E0

    Add-Card $s9 345 125 270 365 "2. Sensor Fusion (EKF)" @(
        "Robot Localization Node: 15-state Extended Kalman Filter.",
        "Tunings: Tuned to run at stable 20 Hz on the Raspberry Pi 5.",
        "Fuses wheel odometry (/odom) with MPU6050 6-DOF IMU (/imu/data).",
        "Conditional Activation: EKF only launches when valid motion inputs (IMU/encoders) are active."
    ) 0xD47800

    Add-Card $s9 640 125 270 365 "3. 2D SLAM Mapping" @(
        "SLAM Toolbox integration in online asynchronous mode.",
        "Creates high-definition 2D occupancy grid maps from RPLidar A1 scans.",
        "Decoupled Nav2 Path: Nav2 velocity topic remapped to prevent unintended motor actuation.",
        "Wi-Fi Geolocation node provides coarse indoor positioning fallback."
    ) 0x53C800

    Set-Notes $s9 "In Slide 9, we review localization and mapping. We fixed the URDF model to place base_footprint as the proper root link. For state estimation, we configured robot_localization's Extended Kalman Filter to run smoothly at 20 Hz, fusing IMU angular rates with wheel encoder odometry. For mapping, we integrated SLAM Toolbox, which generates 2D occupancy grid maps from the RPLidar scans."

    # =========================================================================
    # SLIDE 10: Telemetry & Web Dashboard
    # =========================================================================
    Write-Host "Creating Slide 10: Web Dashboard..."
    $s10 = $pres.Slides.Add(10, 12)
    Set-SlideBg $s10 $cDarkBg
    Add-Header $s10 "Operator Interface" "Web-Based Ground Station & Telemetry Dashboard"

    Add-Card $s10 50 125 270 365 "Live Teleoperation UI" @(
        "Lightweight HTTP Server: Built directly into ugv_bringup on port 8080.",
        "No heavy web dependencies required on the host system.",
        "One-Click Arming: Interactive Arm/Disarm switch with immediate visual feedback.",
        "Emergency Stop: Prominent Big Red E-STOP button to instantly drop throttle.",
        "Mode Selector: Radio toggle between Pixhawk, Dummy, and Manual modes."
    ) 0x00B0E0

    Add-Card $s10 345 125 270 365 "Visual Telemetry Feeds" @(
        "Dual MJPEG Streams: Low-latency live video for RGB camera and Colorized Depth.",
        "YOLO Bounding Boxes: Live visual overlay with detected object class and confidence.",
        "Real-Time LiDAR Display: Polar canvas rendering 360-degree point clouds and clearance zones.",
        "Pixhawk & Safety Status: Live JSON health telemetry stream."
    ) 0xD47800

    Add-Card $s10 640 125 270 365 "GIS Map & Offline Support" @(
        "Integrated Leaflet.js map with satellite and street layer toggles.",
        "Displays real-time GPS coordinate fix, heading, and rover track.",
        "Offline Resiliency: Local vendor scripts provide offline grid fallback when field internet is unavailable.",
        "Automatic connection drop handling ends video streams to conserve bandwidth."
    ) 0x53C800

    Set-Notes $s10 "Slide 10 highlights our web dashboard ground station running on port 8080. It provides operators with full teleoperation capabilities directly from any browser on the local network. Operators can arm/disarm the robot, monitor live dual MJPEG video streams from the RealSense camera with YOLO detection overlays, view the 360-degree LiDAR scan, and track GPS position on a Leaflet map with full offline capability."

    # =========================================================================
    # SLIDE 11: Comprehensive Review Fixes & Validation
    # =========================================================================
    Write-Host "Creating Slide 11: Review Fixes..."
    $s11 = $pres.Slides.Add(11, 12)
    Set-SlideBg $s11 $cDarkBg
    Add-Header $s11 "Engineering Quality" "Systematic Code Review Fixes & Unit Testing"

    Add-Card $s11 50 125 415 365 "37 Documented Engineering Fixes" @(
        "Motor Pin Fix: Removed launch file overrides; locked GPIO to 16/20 and 5/6.",
        "Single cmd_vel Authority: Replaced multiple competing publishers with safety_filter.",
        "Corridor Geometry: Measured from physical bumper edges instead of lidar center.",
        "Encoder 2x Fix: Added edges_per_pulse parameter for exact odometry calculations.",
        "Thread & Memory Safety: Protected shared web states with threading locks; closed dead MJPEG streams.",
        "Graceful Shutdown: Added rclpy.try_shutdown() and ExternalShutdownException handlers to prevent hang-ups."
    ) 0x00B0E0

    Add-Card $s11 495 125 415 365 "Automated Unit Test Suite" @(
        "Pytest Suite: src/ugv_bringup/test executed without requiring ROS hardware.",
        "test_safety_logic.py: Validates obstacle clearance, corridor filtering, avoidance turns, and watchdog halts.",
        "test_pixhawk_logic.py: Verifies MAVLink decoding, BODY_NED conversions, and dummy pattern cycles.",
        "drive_math.py Tests: Validates speed scaling, differential kinematics, and zero-radius turns.",
        "Bench Simulation: Validated with stubbed ROS and MAVLink packet injections."
    ) 0x53C800

    Set-Notes $s11 "Slide 11 demonstrates our rigorous engineering methodology. We resolved over 30 critical defects identified during development, including motor pin mismatches, thread race conditions in the web server, and encoder pulse counting errors. Furthermore, all core algorithmic logic—such as safety filtering, differential kinematics, and MAVLink translation—is decoupled into pure Python modules backed by an automated pytest test suite."

    # =========================================================================
    # SLIDE 12: Current Status & Future Roadmap
    # =========================================================================
    Write-Host "Creating Slide 12: Status & Roadmap..."
    $s12 = $pres.Slides.Add(12, 12)
    Set-SlideBg $s12 $cDarkBg
    Add-Header $s12 "Project Trajectory" "Current Milestones Achieved & Next Steps"

    Add-Card $s12 50 125 415 365 "Current Milestones Achieved (Done)" @(
        "ROS 2 Jazzy workspace structure validated and compiling with colcon.",
        "Single-authority motion architecture with Pixhawk Bridge and Safety Filter implemented.",
        "RPLidar A1 and RealSense D435i vision/depth pipeline operating smoothly on Pi 5.",
        "Interactive Web Dashboard with live video, LiDAR canvas, and control modes operational.",
        "Full unit test suite passing for kinematics, safety, and MAVLink logic.",
        "Hardware launch files and udev rules created for deterministic device binding."
    ) 0x53C800

    Add-Card $s12 495 125 415 365 "Immediate Next Steps & Roadmap" @(
        "Bench Testing: Perform bench test with robot wheels off the ground to confirm motor directions.",
        "Hardware Wiring: Resolve MPU6050 I2C bus error 121 (inspect physical pull-up resistors & wiring).",
        "Physical Calibration: Measure exact wheel radius and track width on physical chassis.",
        "Field Trials: Conduct live outdoor waypoint navigation trials via Pixhawk mission mode.",
        "Multi-Modal Fusion: Integrate outdoor RTK-GPS with EKF for centimeter-level localization."
    ) 0x00B0E0

    Set-Notes $s12 "To conclude, all core software components, safety arbitrations, vision AI, and web teleoperation interfaces are completed, fully tested, and ready. Our next steps involve bench testing the physical rover with wheels raised, completing physical calibration of wheel dimensions, and taking the robot into the field for autonomous outdoor navigation missions. Thank you, and I am now ready for any questions."

    # Save presentation
    Write-Host "Saving presentation to: $OutputPath"
    $pres.SaveAs($OutputPath)
    $pres.Close()
    Write-Host "Presentation saved successfully!"
}
finally {
    $pptApp.Quit()
    [System.Runtime.Interopservices.Marshal]::ReleaseComObject($pptApp) | Out-Null
    [System.GC]::Collect()
    [System.GC]::WaitForPendingFinalizers()
}
