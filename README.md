# RobotFoot ROS 2 Jazzy + Gazebo Harmonic Soccer Simulation

A complete ROS 2 Jazzy + Gazebo Harmonic workspace using the **actual SolidWorks CAD model** from `wael-suleiman-UdeS/RobotFoot/solidworks/`:

- **Authentic 14-DOF SolidWorks RobotFoot URDF** built directly from the real SolidWorks `.STEP` parts (`Chest_Lower`, `Chest_Middle`, `Chest_Upper`, `Head_Neck`, `head_upper`, `Leg_Hanche`, `Leg_Femur`, `Leg_Tibia`, `Leg_Foot`, `Leg_LeftFoot`, `Leg_RightFoot`, and `servo.stp`) converted to meter-scale `.stl` meshes
- **Gazebo Harmonic Soccer Field** with green pitch, goal frame, and physical glowing orange RoboCup soccer ball
- **Upgraded OpenCV Ball Detection** (`robotfoot_vision`) supporting **both** a physical **USB webcam** (`camera_source:=usb`) and the **Gazebo head camera** (`camera_source:=sim`):
  - Uses `qos_profile_sensor_data` so Gazebo and USB camera streams always connect
  - **Left-click directly on any ball** in the OpenCV window to lock onto its exact HSV color!
  - Press **`m`** to toggle the HSV binary mask overlay, or **`r`** to reset to the preset color
- **Autonomous 14-DOF Soccer Controller**: `SEARCH -> RUN_TO_BALL -> SHOOT (right-leg power kick) -> VICTORY (360° victory spin, knee-bounce dance, & proud leg salute!)`

## Build / Pull Latest Changes

```bash
cd ~/robotfoot_ws
git pull
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Launch

### Option 1: Fully Autonomous in Gazebo (Gazebo head camera sees the orange ball on the pitch)
```bash
ros2 launch robotfoot_simulation soccer_sim.launch.py camera_source:=sim
```

### Option 2: Real USB Webcam + OpenCV
Hold a ball in front of your USB webcam (or **left-click directly on the ball** in the OpenCV window to lock onto any ball color!):
```bash
ros2 launch robotfoot_simulation soccer_sim.launch.py camera_source:=usb camera_index:=0 ball_color:=orange
```
Color presets: `orange`, `red`, `yellow`, `green`, `blue`, `white`.

### Option 3: Inspect the SolidWorks RobotFoot URDF in RViz only
```bash
ros2 launch robotfoot_description display.launch.py
```
