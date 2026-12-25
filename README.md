# RobotFoot ROS 2 Jazzy + Gazebo Harmonic Soccer Simulation

A complete ROS 2 Jazzy + Gazebo Harmonic workspace bringing the **RobotFoot** humanoid soccer robot (`wael-suleiman-UdeS/RobotFoot`) into simulation with:

- **20-DOF RobotFoot URDF** matching RobotFoot's real link dimensions (`L4=0.093 m`, `L5=0.093 m`, `LTX=0.037 m`, `LTZ=0.122 m`, `LF=0.037 m`) + `gz_ros2_control` + Gazebo head camera
- **Gazebo Harmonic Soccer Field** with green pitch, goal frame, and physical orange RoboCup soccer ball
- **OpenCV Ball Detection** (modeled after `RobotFoot-master/Embedded_Computer/src/ImageProcessing/ColorFinder.cpp`) supporting **both** a real **USB webcam** (`camera_source:=usb`) and the **Gazebo head camera** (`camera_source:=sim`)
- **Autonomous Soccer Controller**: `SEARCH -> RUN_TO_BALL -> SHOOT (right-leg kick) -> VICTORY (arms-up cheering dance)`

## Packages

| Package | Role |
|---|---|
| `robotfoot_description` | RobotFoot URDF (`robotfoot.urdf`), RViz config, and `display.launch.py` |
| `robotfoot_simulation` | Gazebo Harmonic world (`soccer_field.sdf`), `robotfoot_controllers.yaml`, and `soccer_sim.launch.py` |
| `robotfoot_vision` | `usb_camera_node` (USB webcam -> `/usb_camera/image_raw`) and `ball_detector_node` (OpenCV HSV + circle detection -> `/ball_detection`) |
| `robotfoot_control` | `soccer_behavior_node` (autonomous run, right-leg shoot, and victory movement) |

## Prerequisites (Ubuntu 24.04 + ROS 2 Jazzy)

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

## Build

```bash
cd ~/robotfoot_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run

### Option 1: Using your real USB Webcam (default)
Hold an **orange** ball (or pass `ball_color:=red`, `yellow`, `green`, `blue`) in front of your USB webcam:
- Move ball left/right -> RobotFoot steers and runs in Gazebo
- Bring ball close to the camera -> RobotFoot stops, shoots with its right leg, and performs its victory dance!

```bash
ros2 launch robotfoot_simulation soccer_sim.launch.py camera_source:=usb camera_index:=0 ball_color:=orange
```

### Option 2: Fully Autonomous in Gazebo (using RobotFoot's simulated head camera)
RobotFoot spots the orange soccer ball on the Gazebo pitch with its head camera, runs toward it, kicks it into the goal, and celebrates:

```bash
ros2 launch robotfoot_simulation soccer_sim.launch.py camera_source:=sim
```

### Option 3: Inspect the URDF in RViz only
```bash
ros2 launch robotfoot_description display.launch.py
```
