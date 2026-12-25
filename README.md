# RobotFoot — ROS 2 Jazzy + Gazebo Harmonic Soccer Simulation

A complete **ROS 2 Jazzy + Gazebo Harmonic** simulation of the **RobotFoot** humanoid soccer robot built directly from the original SolidWorks CAD parts of [`wael-suleiman-UdeS/RobotFoot`](https://github.com/wael-suleiman-UdeS/RobotFoot).

The robot uses **OpenCV** (via a real **USB webcam** or its **Gazebo head camera**) to detect a soccer ball, run toward it, position itself at the exact shooting spot, kick the ball into the goal with its right leg, and perform a celebratory **victory movement**.

| SolidWorks Front | SolidWorks Side | SolidWorks Back |
| :---: | :---: | :---: |
| ![SolidWorks Front](solidworks_cad/screenshots/screenshot.png) | ![SolidWorks Side](solidworks_cad/screenshots/screenshot2.png) | ![SolidWorks Back](solidworks_cad/screenshots/screenshot3.png) |

---

## Table of Contents

1. [What Was in the Original `RobotFoot-master` Folder?](#1-what-was-in-the-original-robotfoot-master-folder)
2. [Repository Structure & Included SolidWorks / URDF Files](#2-repository-structure--included-solidworks--urdf-files)
3. [SolidWorks CAD → URDF Pipeline](#3-solidworks-cad--urdf-pipeline)
4. [Exact 14-DOF URDF Specification](#4-exact-14-dof-urdf-specification)
5. [ROS 2 System Architecture & Topics](#5-ros-2-system-architecture--topics)
6. [OpenCV Ball Detection (USB Cam & Gazebo Cam)](#6-opencv-ball-detection-usb-cam--gazebo-cam)
7. [Autonomous Soccer State Machine (Run → Align → Shoot → Victory)](#7-autonomous-soccer-state-machine-run--align--shoot--victory)
8. [Installation, Build & Launch (Ubuntu 24.04 + ROS 2 Jazzy)](#8-installation-build--launch-ubuntu-2404--ros-2-jazzy)
9. [Launch Arguments & Interactive Controls](#9-launch-arguments--interactive-controls)
10. [Troubleshooting & Tuning](#10-troubleshooting--tuning)
11. [Real Hardware Build: ESP32 Controller, Power, Wiring, Custom PCB & Firmware](#11-real-hardware-build-esp32-controller-power-wiring-custom-pcb--firmware)

---

## 1. What Was in the Original `RobotFoot-master` Folder?

The original `RobotFoot-master` repository (`wael-suleiman-UdeS/RobotFoot`) is a 2013 Université de Sherbrooke RoboCup KidSize hardware project. **It did not include a URDF, SDF, Gazebo world, or ROS / ROS 2 package.** Here is what each original folder contained and what we extracted from it:

| Original Folder | Contents | Used in This ROS 2 Simulation? |
|---|---|---|
| `solidworks/` & `3D Models/` | SolidWorks assemblies (`AssemblageComplet.SLDASM`), part files, DXF/PDF drawings, and 13 `.STEP`/`.stp` exports. | **Yes** — all 13 `.STEP`/`.stp` CAD parts are included in `solidworks_cad/step/` and converted into the URDF `.stl` meshes. |
| `Matlab/Control/` & `Matlab/bezier/` | DH kinematics, Jacobian IK (`Main.m`), walking (`MouvementWalk.m`), right-leg kicking (`MouvementKickRightLeg.m`), and ZMP/Bézier CoM trajectories. | **Yes** — exact link lengths (`L4 = 0.093 m`, `L5 = 0.093 m`, `LTX = 0.037 m`, `LTZ = 0.122 m`, `LF = 0.037 m`) and kick phases. |
| `Embedded_Computer/` | Standalone C++ code (`RobotFoot.cpp`), XML servo config (`config.xml` for 14 HerculeX servos), and OpenCV vision (`ColorFinder.cpp`). | **Yes** — exact 14-DOF joint layout, HSV + morphology + circle ball-detection algorithm, and walk-vs-kick logic. |
| `Darwin/` | Reference DARwIn-OP C++ framework and Eigen library. | Reference only. |
| `cartectrl/`, `Altium/`, `PCB/` | STM32F4 microcontroller firmware and PCB schematics/layouts. | Replaced with our modern **ESP32 + PCA9685 + Split 6V Power + Custom Carrier PCB** in `hardware/` & `firmware/`. |
| `3D Printer/`, `config_moteurs/` | 3D printer firmware (`Configuration.h`) and servo setup files. | Hardware-only. |
| `doc/`, `Livrables/`, `Report/`, `Budget/`, `Marketing/` | ZMP/IK research papers, project reports, budgets, and French user manual. | Documentation reference only. |

---

## 2. Repository Structure & Included SolidWorks / URDF / Hardware Files

```text
robotfoot-ros2-gazebo/
├── README.md
├── firmware/
│   └── robotfoot_esp32/                        # Complete ESP32 Firmware (Arduino IDE + PlatformIO)
│       ├── robotfoot_esp32.ino                 # 14-servo PCA9685 + MPU6050 + Battery + Serial/UDP
│       ├── config.h                            # GPIO pinout, trim offsets, limits, Wi-Fi config
│       └── platformio.ini                      # One-click PlatformIO build config
├── hardware/
│   ├── HARDWARE_GUIDE.md                       # Complete BOM, power budget, pinouts, wiring & PCB guide
│   ├── diagrams/
│   │   ├── esp32_wiring_diagram.png            # Full color-coded ESP32 + split-rail power schematic
│   │   └── robotfoot_pcb_layout.png            # 85x75 mm 2-layer 2oz custom carrier PCB layout
│   └── pcb/
│       └── robotfoot_esp32_netlist.txt         # EasyEDA / KiCad schematic netlist
├── scripts/
│   └── convert_solidworks_to_stl.py            # Reproducible STEP -> ROS 2 STL mesh converter
├── solidworks_cad/
│   ├── screenshots/                            # Original SolidWorks reference renders
│   │   ├── screenshot.png
│   │   ├── screenshot2.png
│   │   ├── screenshot3.png
│   │   └── global.png
│   └── step/                                   # All 13 original SolidWorks CAD files (.STEP / .stp)
│       ├── Chest_Lower.STEP
│       ├── Chest_Middle.STEP
│       ├── Chest_Upper.STEP
│       ├── Head_Neck.STEP
│       ├── head_upper.STEP
│       ├── Leg_beringAttach.STEP
│       ├── Leg_Femur.STEP
│       ├── Leg_Foot.STEP
│       ├── Leg_Hanche.STEP
│       ├── Leg_LeftFoot.STEP
│       ├── Leg_RightFoot.STEP
│       ├── Leg_Tibia.STEP
│       └── servo.stp
└── src/
    ├── robotfoot_description/                  # Robot URDF, SolidWorks STL meshes, RViz display
    │   ├── urdf/robotfoot.urdf                 # Exact 14-DOF SolidWorks RobotFoot URDF
    │   ├── meshes/                             # 9 meter-scale binary STL meshes used by Gazebo/RViz
    │   ├── launch/display.launch.py
    │   └── rviz/robotfoot.rviz
    ├── robotfoot_simulation/                   # Gazebo Harmonic world, ros2_control config, launch
    │   ├── worlds/soccer_field.sdf             # Green soccer pitch, goal frame, glowing orange ball
    │   ├── config/robotfoot_controllers.yaml   # joint_state_broadcaster + whole_body_controller
    │   └── launch/soccer_sim.launch.py         # All-in-one simulation & vision launch
    ├── robotfoot_vision/                       # OpenCV USB cam & HSV/circle ball detector
    │   └── robotfoot_vision/
    │       ├── usb_camera_node.py              # OpenCV VideoCapture publisher (/usb_camera/image_raw)
    │       └── ball_detector_node.py           # HSV + morphology + circle detector (/ball_detection)
    ├── robotfoot_control/                      # Autonomous soccer behavior state machine
    │   └── robotfoot_control/
    │       └── soccer_behavior_node.py         # SEARCH -> RUN -> ALIGN_KICK -> SHOOT -> VICTORY
    └── robotfoot_hardware/                     # ROS 2 <-> ESP32 real-hardware bridge (USB Serial / Wi-Fi UDP)
        ├── launch/real_robot.launch.py         # Launch real ESP32 robot with USB cam + OpenCV
        └── robotfoot_hardware/
            └── esp32_bridge_node.py            # Streams 14 joints to ESP32 + publishes battery/IMU
```

---

## 3. SolidWorks CAD → URDF Pipeline

SolidWorks exports use **millimeters** and a **Y-up** coordinate frame (`X_sw` left/right, `Y_sw` up, `Z_sw` front/back). ROS 2 and Gazebo use **meters** and **REP-103** (`+X` forward, `+Y` left, `+Z` up).

We converted all 13 SolidWorks `.STEP`/`.stp` files in `solidworks_cad/step/` using **`gmsh`** and **`scripts/convert_solidworks_to_stl.py`** with the exact right-handed coordinate mapping:

```text
X_ros = Z_sw * 0.001   (Forward)
Y_ros = X_sw * 0.001   (Left)
Z_ros = Y_sw * 0.001   (Up)
```

### CAD Part → URDF Mesh Mapping

| SolidWorks CAD File(s) (`solidworks_cad/step/`) | Generated URDF Mesh (`src/robotfoot_description/meshes/`) | Robot Link(s) |
|---|---|---|
| `Chest_Lower.STEP` + `Chest_Middle.STEP` + `Chest_Upper.STEP` | `chest_shell.stl` | `torso_link` |
| `servo.stp` (HerculeX smart servo, instanced 14×) | `servo.stl` | `torso_link`, `head_link`, `*_hip_roll_link`, `*_thigh_link`, `*_ankle_link` |
| `Head_Neck.STEP` | `head_neck.stl` | `neck_link` |
| `head_upper.STEP` | `head_upper.stl` | `head_link` |
| `Leg_Hanche.STEP` | `hip_hanche.stl` | `r_hip_yaw_link`, `l_hip_yaw_link` |
| `Leg_Femur.STEP` | `femur.stl` | `r_thigh_link`, `l_thigh_link` |
| `Leg_Tibia.STEP` | `shin.stl` | `r_shin_link`, `l_shin_link` |
| `Leg_Foot.STEP` + `Leg_LeftFoot.STEP` | `left_foot.stl` | `l_foot_link` |
| `Leg_Foot.STEP` + `Leg_RightFoot.STEP` | `right_foot.stl` | `r_foot_link` |

To regenerate all `.stl` meshes from the `.STEP` files yourself:
```bash
sudo apt install -y gmsh python3-numpy
python3 scripts/convert_solidworks_to_stl.py
```

---

## 4. Exact 14-DOF URDF Specification

The URDF used in simulation is **[`src/robotfoot_description/urdf/robotfoot.urdf`](src/robotfoot_description/urdf/robotfoot.urdf)**.

### Key Dimensions (from `RobotFoot-master/Matlab/Control/Main.m`)
- **Hip half-width (`LTX`):** `0.037 m` (left hip at `y = +0.037 m`, right hip at `y = -0.037 m`)
- **Femur length (`L4`):** `0.093 m`
- **Tibia length (`L5`):** `0.093 m`
- **Standing torso origin height:** `0.256 m` above `base_footprint`
- **Head camera mount:** Directly on `head_link` at `pose="0.035 0.0 0.024 0 0 0"` (`z ≈ 0.417 m`), `horizontal_fov = 1.25 rad`, `640×480 @ 20 Hz`, publishing to `/sim_camera/image_raw`

### Actuated Joints (14 DOF — Matching `config.xml` 1-to-1)

| Group | Joint Name | Parent → Child | Axis | Limits (rad) | Effort / Vel |
|---|---|---|---|---|---|
| **Head** | `head_pan` | `torso_link` → `neck_link` | Z | `[-1.4, +1.4]` | `5 N·m / 3.5 rad/s` |
| **Head** | `head_tilt` | `neck_link` → `head_link` | Y | `[-0.75, +1.15]` | `5 N·m / 3.5 rad/s` |
| **Right Leg** | `r_hip_yaw` | `torso_link` → `r_hip_yaw_link` | Z | `[-0.8, +0.8]` | `18 N·m / 5 rad/s` |
| **Right Leg** | `r_hip_roll` | `r_hip_yaw_link` → `r_hip_roll_link` | X | `[-0.8, +0.8]` | `18 N·m / 5 rad/s` |
| **Right Leg** | `r_hip_pitch` | `r_hip_roll_link` → `r_thigh_link` | Y | `[-1.6, +1.2]` | `55 N·m / 15 rad/s` |
| **Right Leg** | `r_knee_pitch` | `r_thigh_link` → `r_shin_link` | Y | `[-0.1, +2.2]` | `55 N·m / 15 rad/s` |
| **Right Leg** | `r_ankle_pitch` | `r_shin_link` → `r_ankle_link` | Y | `[-1.1, +1.1]` | `25 N·m / 10 rad/s` |
| **Right Leg** | `r_ankle_roll` | `r_ankle_link` → `r_foot_link` | X | `[-0.7, +0.7]` | `18 N·m / 6 rad/s` |
| **Left Leg** | `l_hip_yaw` | `torso_link` → `l_hip_yaw_link` | Z | `[-0.8, +0.8]` | `18 N·m / 5 rad/s` |
| **Left Leg** | `l_hip_roll` | `l_hip_yaw_link` → `l_hip_roll_link` | X | `[-0.8, +0.8]` | `18 N·m / 5 rad/s` |
| **Left Leg** | `l_hip_pitch` | `l_hip_roll_link` → `l_thigh_link` | Y | `[-1.6, +1.2]` | `25 N·m / 8 rad/s` |
| **Left Leg** | `l_knee_pitch` | `l_thigh_link` → `l_shin_link` | Y | `[-0.1, +2.2]` | `25 N·m / 8 rad/s` |
| **Left Leg** | `l_ankle_pitch` | `l_shin_link` → `l_ankle_link` | Y | `[-1.1, +1.1]` | `18 N·m / 6 rad/s` |
| **Left Leg** | `l_ankle_roll` | `l_ankle_link` → `l_foot_link` | X | `[-0.7, +0.7]` | `18 N·m / 6 rad/s` |

### Gazebo Harmonic Plugins Used in `robotfoot.urdf`
- **`gz_ros2_control::GazeboSimROS2ControlPlugin`** — drives all 14 joints through `joint_state_broadcaster` and `whole_body_controller` (`joint_trajectory_controller/JointTrajectoryController`).
- **`gz::sim::systems::VelocityControl`** — subscribes to `/cmd_vel` on a low-friction planar base (`base_footprint`) shifted `-0.065 m` behind the toes so the robot moves holonomically without tipping over while `r_foot_link`'s active collision box cleanly strikes the physical soccer ball.
- **`head_camera` (`type="camera"`)** — rendered by `gz-sim-sensors-system` (`ogre2`) in `soccer_field.sdf` and bridged into ROS 2 via `ros_gz_bridge`.

---

## 5. ROS 2 System Architecture & Topics

```mermaid
flowchart LR
    subgraph Camera["Camera Input (camera_source)"]
        USB["usb_camera_node\n/usb_camera/image_raw"]
        SIM["Gazebo head_camera + ros_gz_bridge\n/sim_camera/image_raw"]
    end

    USB --> DET["ball_detector_node\n(OpenCV HSV + Circle)"]
    SIM --> DET

    DET -- "/ball_detection\n(PointStamped: norm x, y, radius)" --> CTRL["soccer_behavior_node\n(State Machine)"]
    DET -- "/ball_detection/image_annotated" --> HUD["OpenCV Window / rqt_image_view"]
    CTRL -- "/robotfoot/state" --> DET

    CTRL -- "/cmd_vel\n(Twist)" --> BRIDGE["ros_gz_bridge"]
    BRIDGE --> GZ["Gazebo Harmonic\n(soccer_field.sdf + robotfoot)"]
    CTRL -- "/whole_body_controller/joint_trajectory\n(JointTrajectory)" --> R2C["gz_ros2_control"]
    R2C --> GZ
```

| ROS 2 Topic | Message Type | Publisher → Subscriber | Description |
|---|---|---|---|
| `/usb_camera/image_raw` | `sensor_msgs/msg/Image` | `usb_camera_node` → `ball_detector_node` | Live frames from USB webcam (`camera_source:=usb`) |
| `/sim_camera/image_raw` | `sensor_msgs/msg/Image` | `ros_gz_bridge` → `ball_detector_node` | Live frames from Gazebo head camera (`camera_source:=sim`) |
| `/ball_detection` | `geometry_msgs/msg/PointStamped` | `ball_detector_node` → `soccer_behavior_node` | `x`: horiz offset `[-1, 1]`, `y`: vert offset `[-1, 1]`, `z`: apparent radius (`0.0` = not found) |
| `/ball_detection/image_annotated` | `sensor_msgs/msg/Image` | `ball_detector_node` → `rqt_image_view` | Annotated video with circle, crosshairs, distance, and robot state |
| `/robotfoot/state` | `std_msgs/msg/String` | `soccer_behavior_node` → `ball_detector_node` | Current state (`SEARCH`, `RUN_TO_BALL`, `ALIGN_KICK`, `SHOOT`, `VICTORY`, `COOLDOWN`) |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `soccer_behavior_node` → `ros_gz_bridge` | Base linear `(vx, vy)` and yaw `wz` velocity |
| `/whole_body_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | `soccer_behavior_node` → `gz_ros2_control` | 14-DOF joint position trajectories (running gait, power kick, victory dance) |
| `/clock` | `rosgraph_msgs/msg/Clock` | `ros_gz_bridge` → ROS 2 nodes | Gazebo simulation clock |

---

## 6. OpenCV Ball Detection (USB Cam & Gazebo Cam)

Implemented in [`ball_detector_node.py`](src/robotfoot_vision/robotfoot_vision/ball_detector_node.py) following `RobotFoot-master/Embedded_Computer/src/ImageProcessing/ColorFinder.cpp`:

1. **Gaussian Blur (`7×7`)** to smooth sensor noise.
2. **BGR → HSV Color Conversion** and color mask thresholding (`orange` default, plus `red`, `yellow`, `green`, `blue`, `white`).
3. **Morphological Erode + Dilate** (`5×5` ellipse kernel) to remove stray speckles.
4. **Circular Contour Selection** filtering by area, minimum radius (`7 px`), and circularity (`4π·Area / Perimeter² ≥ 0.30`), fitting `cv2.minEnclosingCircle`.
5. **`qos_profile_sensor_data`** subscription so both `RELIABLE` (`usb_camera_node`) and `BEST_EFFORT` (`ros_gz_bridge`) camera streams connect cleanly.

### Interactive OpenCV Window Controls
When `show_window:=true`:
- **Left-click directly on any ball** in the OpenCV window to sample a `7×7` HSV patch and lock onto **any physical ball color** under your room lighting!
- Press **`m`** to toggle the HSV binary mask overlay (see exactly which pixels OpenCV detects).
- Press **`r`** to reset back to the default `ball_color` preset.

---

## 7. Autonomous Soccer State Machine (Run → Align → Shoot → Victory)

Implemented in [`soccer_behavior_node.py`](src/robotfoot_control/robotfoot_control/soccer_behavior_node.py):

1. **`SEARCH`** — Holds `head_pan = 0.0`, `head_tilt = 0.70 rad` (~40° down) for 0.45 s so the head settles cleanly; if the ball is not seen after 2 s, sweeps the head left/right (and rotates slowly in `sim` mode).
2. **`RUN_TO_BALL`** — Locks `head_pan = 0.0` and `head_tilt = 0.70 rad` (zero head-tracking oscillation!). Uses pin-hole ground-plane projection to compute exact ball distance `(dx, dy)` in meters while running briskly with a synchronized 12-DOF bipedal gait.
3. **`ALIGN_KICK`** — Triggered once within `0.42 m` (or when the ball is close in `usb` mode). Uses fine holonomic stepping `(vx, vy, wz)` to position the robot at the **exact shooting spot** (`dx = 0.20 m` in front of the robot, `dy = -0.037 m` directly behind the right boot), then stops completely.
4. **`SHOOT`** — Fires **one uninterrupted 4-waypoint `JointTrajectory`** modeled on `MouvementKickRightLeg.m`:
   - `t = 0.40 s`: Weight shift onto left leg + right hip/knee wind-up (`r_hip_pitch = +0.62`, `r_knee_pitch = +1.15`).
   - `t = 0.56 s`: Explosive `0.16 s` forward whip (`r_hip_pitch = -1.08`, `r_knee_pitch = +0.03`, `r_ankle_pitch = +0.25`) driving the right boot straight through the soccer ball toward the goal.
   - `t = 1.05 s`: Follow-through hold.
   - `t = 1.65 s`: Smooth recovery to standing stance.
5. **`VICTORY`** — 5.6-second 14-DOF celebratory dance:
   - `0.0 – 2.6 s`: 360° celebratory spin with rhythmic knee-bounce and cheering head nods.
   - `2.6 – 4.4 s`: Alternating leg-tap sway dance.
   - `4.4 – 5.6 s`: Proud right-leg high-kick salute!
6. **`COOLDOWN`** — Returns to standing stance for 3 s, ready to track and shoot again.

---

## 8. Installation, Build & Launch (Ubuntu 24.04 + ROS 2 Jazzy)

### 1. Install Dependencies
```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-cv-bridge \
  python3-opencv
```

### 2. Clone & Build
```bash
git clone https://github.com/bti5aa/robotfoot-ros2-gazebo.git ~/robotfoot_ws
cd ~/robotfoot_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

*(If you already cloned earlier, just run `cd ~/robotfoot_ws && git pull && colcon build --symlink-install && source install/setup.bash`.)*

### 3. Launch

#### Mode A — Fully Autonomous in Gazebo (Simulated Head Camera)
RobotFoot spots the orange ball on the Gazebo soccer field, runs toward it, aligns at the exact standing spot, kicks it into the goal, and performs the victory dance:
```bash
ros2 launch robotfoot_simulation soccer_sim.launch.py camera_source:=sim
```

#### Mode B — Real USB Webcam + OpenCV
Hold a colored ball in front of your USB webcam (or **left-click directly on the ball** in the OpenCV window to lock onto its color). Move the ball left/right to steer RobotFoot in Gazebo, and bring it close to the camera to trigger `ALIGN_KICK → SHOOT → VICTORY`:
```bash
ros2 launch robotfoot_simulation soccer_sim.launch.py camera_source:=usb camera_index:=0 ball_color:=orange
```

#### Mode C — Preview the SolidWorks URDF in RViz Only
```bash
ros2 launch robotfoot_description display.launch.py
```

---

## 9. Launch Arguments & Interactive Controls

| Launch Argument | Default | Values / Description |
|---|---|---|
| `camera_source` | `usb` | `sim` (Gazebo head camera) or `usb` (physical USB webcam) |
| `camera_index` | `0` | OpenCV camera index (`0` = `/dev/video0`, `1` = `/dev/video1`) |
| `ball_color` | `orange` | `orange`, `red`, `yellow`, `green`, `blue`, or `white` |
| `show_window` | `true` | `true` to open the interactive OpenCV window, `false` for headless mode |

---

## 10. Troubleshooting & Tuning

- **Check that controllers are active:**
  ```bash
  ros2 control list_controllers
  ```
  You should see `joint_state_broadcaster [active]` and `whole_body_controller [active]`.
- **Check that camera frames and detections are flowing:**
  ```bash
  ros2 topic hz /sim_camera/image_raw       # or /usb_camera/image_raw
  ros2 topic echo /ball_detection
  ```
- **USB webcam won't open (`/dev/video0`):**
  List available cameras with `ls /dev/video*` and launch with `camera_index:=1` (or `2`), or check permissions (`sudo usermod -aG video $USER`).
- **Ball not detected under indoor lighting (USB mode):**
  Press **`m`** in the OpenCV window to inspect the mask, then **left-click directly on the ball** to lock onto its exact HSV color under your lighting!
- **Tune kick standing distance or speed:**
  Edit `TARGET_KICK_DX` (`0.20`), `TARGET_KICK_DY` (`-0.037`), or `run_speed` (`0.42`) in [`src/robotfoot_control/robotfoot_control/soccer_behavior_node.py`](src/robotfoot_control/robotfoot_control/soccer_behavior_node.py).

---

## 11. Real Hardware Build: ESP32 Controller, Power, Wiring, Custom PCB & Firmware

Full electrical schematics, BOM, power budget, pinouts, EasyEDA/KiCad netlist, and calibration steps are documented in **[`hardware/HARDWARE_GUIDE.md`](hardware/HARDWARE_GUIDE.md)**.

### Electrical & Power Summary
- **Controller:** ESP32 DevKit V1 + **PCA9685** 16-Channel 12-bit I2C PWM Servo Driver (`0x40`, safe boot `OE` on `GPIO23`) + **MPU6050** IMU (`0x68`)
- **Servos (14×):** 12× **DS3218 / DS3225** (or **MG996R**) leg servos + 2× head pan/tilt servos
- **Power (3S LiPo 11.1V 2200–3000mAh 30C + 20A Fuse + 20A Switch):**
  - **2× XL4016 (8–10A) Buck Converters @ 6.0V** (split high-current rails: Buck #1 feeds Head + Right Leg CH 0–7, Buck #2 feeds Left Leg CH 8–13, each with a `2200 µF 16V` + `100 nF` cap)
  - **1× Dedicated LM2596 / MP1584 Buck @ 5.0V** + `1N5822` Schottky + `470 µF` cap for clean isolated ESP32 `VIN` power (prevents ESP32 brownout resets!)
  - **Battery Monitor:** `100 kΩ / 22 kΩ` divider into `GPIO34` (3S cutoff warning at `10.2V`)
  - **Star Common Ground** linking battery, all 3 bucks, ESP32, PCA9685, MPU6050, and all 14 servos
- **Custom 85 × 75 mm 2-Layer 2 oz Carrier PCB:** Fits directly inside the SolidWorks `Chest_Middle.STEP` torso cavity — layout in [`hardware/diagrams/robotfoot_pcb_layout.png`](hardware/diagrams/robotfoot_pcb_layout.png) and netlist in [`hardware/pcb/robotfoot_esp32_netlist.txt`](hardware/pcb/robotfoot_esp32_netlist.txt).

| ESP32 Wiring Diagram | Custom 85×75 mm Carrier PCB |
| :---: | :---: |
| ![ESP32 Wiring](hardware/diagrams/esp32_wiring_diagram.png) | ![PCB Layout](hardware/diagrams/robotfoot_pcb_layout.png) |

### Flash ESP32 & Launch Real Hardware Mode
1. Flash [`firmware/robotfoot_esp32/robotfoot_esp32.ino`](firmware/robotfoot_esp32/robotfoot_esp32.ino) (Arduino IDE with `Adafruit PWM Servo Driver Library`, or `pio run -t upload` using `platformio.ini`).
2. Install `python3-serial` on Ubuntu and launch real hardware mode with your USB webcam:
   ```bash
   sudo apt install -y python3-serial
   sudo usermod -aG dialout $USER   # log out & back in once
   cd ~/robotfoot_ws && colcon build --symlink-install && source install/setup.bash

   # Run real ESP32 robot over USB Serial:
   ros2 launch robotfoot_hardware real_robot.launch.py transport:=serial serial_port:=/dev/ttyUSB0 camera_index:=0

   # Or wirelessly over Wi-Fi UDP (set USE_WIFI_UDP 1 in config.h):
   ros2 launch robotfoot_hardware real_robot.launch.py transport:=udp esp32_ip:=192.168.1.50 udp_port:=8888
   ```

