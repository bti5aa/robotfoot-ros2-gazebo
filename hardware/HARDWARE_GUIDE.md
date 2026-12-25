# RobotFoot ESP32 Hardware, Power Distribution, Wiring & Custom PCB Guide

This document provides the complete electrical, power, wiring, and PCB engineering package to build and run the **14-DOF SolidWorks RobotFoot** humanoid soccer robot on real hardware using an **ESP32** controller, connected to your **ROS 2 Jazzy + OpenCV USB Camera** pipeline.

---

## 1. System Architecture Overview

- **High-Level Vision & AI (PC / Laptop / Raspberry Pi):** Runs ROS 2 Jazzy + OpenCV USB Camera (`robotfoot_vision` + `robotfoot_control` + `robotfoot_hardware`).
- **Low-Level Real-Time Motion Controller (ESP32 DevKit V1):**
  - Drives all **14 servos** cleanly via a **PCA9685 16-Channel 12-bit I2C PWM Driver** (hardware PWM, zero jitter, only 2 GPIO pins).
  - Reads **MPU6050 6-axis IMU** on the same I2C bus for pitch/roll tilt monitoring and fall protection.
  - Monitors **3S LiPo battery voltage** via ADC (`GPIO34`) with low-voltage buzzer alarm.
  - Communicates with ROS 2 over **USB Serial (115200 baud)** or **Wi-Fi UDP (port 8888)**.

![Complete ESP32 Wiring Diagram](diagrams/esp32_wiring_diagram.png)

---

## 2. Complete Bill of Materials (BOM)

All parts are standard and widely available locally (e.g., RAM Electronics, Future Electronics, Makers Electronics, Amazon/AliExpress).

| Qty | Component | Specification | Purpose |
|---:|---|---|---|
| 1 | **ESP32 DevKit V1** (30-pin or 38-pin) | ESP32-WROOM-32, Wi-Fi + BT, 3.3V logic | Main robot microcontroller |
| 1 | **PCA9685** 16-Ch PWM Servo Driver | I2C (`0x40`), 12-bit, 50 Hz servo PWM | Drives all 14 servos (2 spare channels) |
| 12 | **Leg Servos** | **DS3218 / DS3225** (20–25 kg·cm @ 6V, recommended) or **MG996R** (10 kg·cm @ 6V, budget) | 6 DOF Right Leg + 6 DOF Left Leg |
| 2 | **Head Servos** | **MG996R** or **MG90S** metal gear | Head Pan + Head Tilt |
| 1 | **MPU6050** IMU Module | I2C (`0x68`), 3-axis Accel + 3-axis Gyro | Balance tilt feedback & fall detection |
| 1 | **3S LiPo Battery** | **11.1V, 2200–3000 mAh, 30C+** with XT60 | Main robot power source |
| 2 | **High-Current Buck Converters (Servo Rails)** | **XL4016 8A–12A** (or 2× **10A 6V UBEC**) set to **6.0V** | Split high-current servo power (Left Leg / Right Leg + Head) |
| 1 | **Logic Buck Converter (Clean 5V Rail)** | **LM2596** or **MP1584** (3A) set to **5.0V** | Isolated clean 5V power for ESP32 `VIN` |
| 1 | **Main Power Switch** | 20A Rocker / Toggle Switch | Master battery disconnect |
| 1 | **Blade Fuse + Holder** | **20A** Automotive Mini Blade Fuse | Short-circuit & fire protection |
| 2 | **Bulk Electrolytic Capacitors** | **2200 µF, 16V** Low-ESR | Absorbs servo startup/kick current spikes on 6V rails |
| 1 | **Logic Electrolytic Capacitor** | **470 µF, 16V** | Smooths 5V ESP32 logic rail |
| 3 | **Ceramic Decoupling Capacitors** | **100 nF (0.1 µF), 50V** | Filters high-frequency motor EMI noise |
| 1 | **Schottky Diode** | **1N5822** (3A) or **SS34** | Prevents backfeed & brownout drop on 5V logic rail |
| 2 | **Voltage Divider Resistors** | `R1 = 100 kΩ` (1%), `R2 = 22 kΩ` (1%) | Scales 3S LiPo (12.6V max → 2.27V) safely for ESP32 ADC |
| 2 | **I2C Pull-Up Resistors** | `4.7 kΩ` (optional — already on most PCA9685/MPU6050 breakout boards) | Clean 400 kHz Fast-Mode I2C |
| 1 | **Active Buzzer (3.3V/5V)** | Driven via `2N2222` NPN + `1 kΩ` base resistor | Low-battery & kick/victory audio cue |
| 2 | **Push Buttons** | Tactile 6×6 mm (Start/Mode + E-Stop) | Manual trigger & instant software torque kill |
| 2 | **LEDs + Resistors** | 1× Green, 1× Red + 2× `220 Ω` | Power/Ready & Fault/Low-Battery indicators |
| 1 | **USB Webcam** | 640×480+ UVC USB Camera | Mounted on `head_upper` plate (or connected to PC) |
| — | **Wires & Connectors** | 14 AWG silicone (battery/buck), 18 AWG (servo rails), 22 AWG (logic), XT60, 3-pin male headers | High-current safe power wiring |

---

## 3. Power Distribution & Current Budget (CRITICAL!)

> **Why a single LM2596 (3A) WILL FAIL on a 14-servo humanoid:**
> Each MG996R / DS3218 pulls ~0.5–0.8 A while holding posture and **1.5–2.5 A at peak kick/stall**.
> Across 14 servos, typical walking current is **5–8 A** and peak dynamic current can reach **14–18 A**.

### Power Rail Architecture (3 Isolated Regulated Rails + Common Star GND)

| Rail | Source | Output Voltage | Max Current | Feeds |
|---|---|---:|---:|---|
| **VBAT (Raw)** | 3S LiPo (11.1V nominal, 12.6V full, 10.2V cutoff) via 20A Fuse + Main Switch | 10.2–12.6 V | 20 A | Inputs of all 3 Buck Converters + Voltage Divider (`R1/R2`) |
| **V_SERVO_A** | Buck #1 (`XL4016` / `10A UBEC`) + `2200 µF` + `100 nF` | **6.0 V** | 8–10 A | PCA9685 `V+` (Ch 0–7: Head + Right Leg 6 servos) |
| **V_SERVO_B** | Buck #2 (`XL4016` / `10A UBEC`) + `2200 µF` + `100 nF` | **6.0 V** | 8–10 A | Dedicated 6V bus for Left Leg (Ch 8–13: 6 servos) |
| **V_LOGIC_5V** | Buck #3 (`LM2596` / `MP1584`) + `1N5822` + `470 µF` + `100 nF` | **5.0 V** | 2–3 A | ESP32 `VIN` pin ONLY |
| **V_3V3** | ESP32 onboard 3.3V regulator | **3.3 V** | 0.3 A | PCA9685 `VCC` (logic), MPU6050 `VCC` |

> **IMPORTANT WIRING RULES:**
> 1. **Tune ALL buck converters with a multimeter BEFORE connecting the ESP32 or servos!** (Set Buck #1 & #2 to **6.00 V**, Buck #3 to **5.00 V**.)
> 2. **NEVER power PCA9685 `VCC` with 5V** when connected to ESP32 — power PCA9685 `VCC` from **ESP32 `3V3`** so I2C SDA/SCL stays at 3.3V!
> 3. **Star Grounding:** Tie all `GND`s (`Battery -`, Buck #1/2/3 `GND`, ESP32 `GND`, PCA9685 `GND`, MPU6050 `GND`, Left-Leg Bus `GND`) together at **one central thick ground busbar / PCB ground pour** so high servo currents never induce voltage drops on the ESP32 ground reference.
> 4. **If powering ESP32 via USB during testing:** Disconnect Buck #3's 5V jumper (or keep the `1N5822` Schottky diode in series) so USB 5V and Buck 5V never fight each other.

---

## 4. Complete Pin-by-Pin Wiring Tables

### 4.1 ESP32 DevKit V1 GPIO Pinout

| ESP32 Pin | Direction | Connected To | Function |
|---|---|---|---|
| `VIN` (5V) | Power In | Buck #3 (`5.0V` via `1N5822` diode) | Clean logic power (remove jumper if USB-only) |
| `3V3` | Power Out | PCA9685 `VCC`, MPU6050 `VCC` | 3.3V logic reference for I2C |
| `GND` | Power | Star Common Ground | Shared ground reference |
| `GPIO21` | I2C SDA | PCA9685 `SDA` + MPU6050 `SDA` | I2C Data (400 kHz Fast Mode) |
| `GPIO22` | I2C SCL | PCA9685 `SCL` + MPU6050 `SCL` | I2C Clock (400 kHz Fast Mode) |
| `GPIO23` | Output | PCA9685 `OE` (Active LOW, `10 kΩ` pull-up to 3.3V) | Hardware Servo Output Enable (`HIGH` = instant disable!) |
| `GPIO34` | ADC1 In | Voltage Divider midpoint (`100 kΩ` to VBAT, `22 kΩ` to GND, `100 nF` to GND) | 3S LiPo battery voltage sensor |
| `GPIO25` | Output | Active Buzzer (via `1 kΩ` + `2N2222` NPN) | Audio alerts (boot, low battery, kick, victory) |
| `GPIO26` | Input (`INPUT_PULLUP`) | Start / Demo Button (other side to GND) | Cycles standalone demo / ready mode |
| `GPIO27` | Input (`INPUT_PULLUP`) | Emergency Stop Button (other side to GND) | Immediately sets `OE = HIGH` (cuts all servo PWM!) |
| `GPIO32` | Output | Green Status LED (via `220 Ω` to GND) | System OK / Connected to ROS 2 |
| `GPIO33` | Output | Red Fault LED (via `220 Ω` to GND) | Low battery / E-Stop / Fall detected |
| `USB` (UART0) | Serial 115200 | Ubuntu PC / Raspberry Pi | ROS 2 `esp32_bridge_node` + serial monitor |

> **Why `GPIO23` → PCA9685 `OE` with a `10 kΩ` pull-up?**
> At boot (before ESP32 code starts), the pull-up holds `OE = HIGH`, keeping all 14 servos limp so the robot **never jerks violently on power-up**. Once the ESP32 initializes safe standing angles, it pulls `OE = LOW` to gently energize the legs!

### 4.2 PCA9685 16-Channel Servo Map (Matches `robotfoot.urdf` 1-to-1)

| PCA9685 Ch | URDF Joint Name | Body Part | Power Rail | Default Home (deg) |
|---:|---|---|---|---:|
| **CH 0** | `head_pan` | Head Yaw | `V_SERVO_A` (6V) | 90° |
| **CH 1** | `head_tilt` | Head Pitch | `V_SERVO_A` (6V) | 90° |
| **CH 2** | `r_hip_yaw` | Right Hip Yaw | `V_SERVO_A` (6V) | 90° |
| **CH 3** | `r_hip_roll` | Right Hip Roll | `V_SERVO_A` (6V) | 90° |
| **CH 4** | `r_hip_pitch` | Right Hip Pitch | `V_SERVO_A` (6V) | 90° |
| **CH 5** | `r_knee_pitch` | Right Knee Pitch | `V_SERVO_A` (6V) | 90° |
| **CH 6** | `r_ankle_pitch` | Right Ankle Pitch | `V_SERVO_A` (6V) | 90° |
| **CH 7** | `r_ankle_roll` | Right Ankle Roll | `V_SERVO_A` (6V) | 90° |
| **CH 8** | `l_hip_yaw` | Left Hip Yaw | `V_SERVO_B` (6V) | 90° |
| **CH 9** | `l_hip_roll` | Left Hip Roll | `V_SERVO_B` (6V) | 90° |
| **CH 10** | `l_hip_pitch` | Left Hip Pitch | `V_SERVO_B` (6V) | 90° |
| **CH 11** | `l_knee_pitch` | Left Knee Pitch | `V_SERVO_B` (6V) | 90° |
| **CH 12** | `l_ankle_pitch` | Left Ankle Pitch | `V_SERVO_B` (6V) | 90° |
| **CH 13** | `l_ankle_roll` | Left Ankle Roll | `V_SERVO_B` (6V) | 90° |
| CH 14–15 | *(Spare)* | Future gripper / arm / fan | — | — |

> **How to wire the Split Servo Power (`V_SERVO_A` & `V_SERVO_B`) on a standard PCA9685 breakout board:**
> - Plug **CH 0–7** servo 3-pin cables directly into the PCA9685 board (powered by Buck #1 `V_SERVO_A` on the green screw terminal).
> - For **CH 8–13** (Left Leg): connect the **Signal (orange/yellow)** wire to PCA9685 CH 8–13 signal pins, and connect the **Red (`+6V`) and Brown/Black (`GND`)** wires to Buck #2 (`V_SERVO_B`) + Common GND! *(Or use our custom PCB below, which splits the CH 0–7 and CH 8–13 power pours automatically!)*

---

## 5. Custom Carrier PCB Design (Fits Inside SolidWorks `Chest_Middle`!)

The SolidWorks sheet-metal torso (`Chest_Middle.STEP`) has an internal bay of **`101.6 mm × 95.1 mm × 46.6 mm`**.
We designed a **2-layer, 2 oz copper, `85 mm × 75 mm` Carrier PCB** (`RobotFoot_ESP32_Carrier_v1`) that mounts directly inside `Chest_Middle` using 4× M3 standoffs!

![Custom 85x75mm Carrier PCB Layout](diagrams/robotfoot_pcb_layout.png)

### PCB Engineering Specifications (Ready for JLCPCB / PCBWay / EasyEDA / KiCad)
- **Board Dimensions:** `85.0 mm × 75.0 mm` (4× M3 mounting holes at `(4, 4)`, `(81, 4)`, `(4, 71)`, `(81, 71)` mm)
- **Layers & Copper Weight:** 2 Layers, **2 oz (70 µm) copper** (handles 10 A servo rails with < 10 °C temp rise!)
- **Trace Widths (IPC-2221 @ 2 oz copper):**
  - `VBAT` (20 A input bus): **4.5 mm** wide polygon pour (top + bottom stitched with via array)
  - `V_SERVO_A` & `V_SERVO_B` (10 A each): **3.0 mm** wide pours on Top layer
  - `GND` Plane: **Full solid copper pour** on Bottom layer (unbroken return path)
  - `5V` / `3.3V` Logic: **0.8 mm** traces
  - `I2C` (`SDA`/`SCL`) & PWM signals: **0.3 mm** traces, routed away from buck inductor switching nodes
- **Connector Layout (Plug-and-Play Modularity):**
  - **2× 15-pin female headers** for drop-in ESP32 DevKit V1 (no SMD soldering required!)
  - **1× 6-pin header** for PCA9685 breakout (or direct onboard PCA9685PW TSSOP-28 IC)
  - **1× 4-pin header** for MPU6050 breakout (mounted flat at board center for clean IMU axes)
  - **Left Edge:** 6× 3-pin shrouded servo headers (`CH 8–13`, Left Leg, fed by `V_SERVO_B`)
  - **Right Edge:** 8× 3-pin shrouded servo headers (`CH 0–7`, Right Leg + Head, fed by `V_SERVO_A`)
  - **Rear Edge:** XT60 battery input, 20A blade fuse clip, power switch header, 3× screw terminals for external buck converters (or onboard buck footprint headers)
  - **Front Edge:** Green/Red LEDs, Start & E-Stop buttons, active buzzer
- **See also:** [`pcb/robotfoot_esp32_netlist.txt`](pcb/robotfoot_esp32_netlist.txt) for the complete component-by-component netlist to import/recreate directly in EasyEDA or KiCad!

---

## 6. Flashing the ESP32 Firmware

The complete firmware is in [`firmware/robotfoot_esp32/`](../firmware/robotfoot_esp32/):

### Option A — Arduino IDE
1. Install **ESP32 Board Support** (`esp32` by Espressif) in Arduino IDE Boards Manager.
2. Install library **`Adafruit PWM Servo Driver Library`** (from Library Manager).
3. Open `firmware/robotfoot_esp32/robotfoot_esp32.ino`.
4. Edit `config.h` to tune per-servo trim offsets (`SERVO_TRIM_DEG[]`) and directions (`SERVO_DIR[]`), or set Wi-Fi SSID/password if using Wi-Fi UDP.
5. Select Board: **`ESP32 Dev Module`**, Baud: `115200`, and click **Upload**.

### Option B — PlatformIO
```bash
cd ~/robotfoot_ws/firmware/robotfoot_esp32
pio run --target upload
pio device monitor -b 115200
```

### Serial Calibration & Test Commands (115200 baud)
Open Serial Monitor and type:
- `CMD:STAND` — Move smoothly to standing stance
- `CMD:WALK` — Run bipedal walking gait
- `CMD:KICK` — Execute right-leg power kick
- `CMD:VICTORY` — Perform victory celebration dance
- `CMD:STOP` — Stop & hold standing stance
- `CMD:ESTOP` — Cut all servo PWM immediately (`OE = HIGH`)
- `CMD:ENABLE` — Re-enable servo PWM (`OE = LOW`)
- `S:4:105` — Move channel 4 (`r_hip_pitch`) directly to 105° (great for zero-offset calibration!)
- `J:0.0,0.7,0,0,-0.14,0.28,-0.14,0,0,0,-0.14,0.28,-0.14,0` — Stream all 14 joint angles in radians (used automatically by ROS 2 `esp32_bridge_node`!)

---

## 7. Connecting ROS 2 + OpenCV to the Real ESP32 Robot

Run the ROS 2 ↔ ESP32 hardware bridge (`robotfoot_hardware`) alongside your OpenCV ball detector and soccer controller:

### Via USB Serial (plug ESP32 into Ubuntu PC `/dev/ttyUSB0`)
```bash
# Give your user serial port permission once:
sudo usermod -aG dialout $USER   # (log out & back in once)

# Launch real hardware mode (USB Webcam + OpenCV + Soccer Controller + ESP32 Bridge):
ros2 launch robotfoot_hardware real_robot.launch.py \
  transport:=serial \
  serial_port:=/dev/ttyUSB0 \
  camera_index:=0 \
  ball_color:=orange
```

### Via Wi-Fi UDP (Wireless Untethered Robot!)
```bash
ros2 launch robotfoot_hardware real_robot.launch.py \
  transport:=udp \
  esp32_ip:=192.168.1.50 \
  udp_port:=8888 \
  camera_index:=0 \
  ball_color:=orange
```

### Mirror Gazebo Simulation Directly onto Real ESP32 Hardware!
Run Gazebo simulation (`soccer_sim.launch.py`) in Terminal 1, and in Terminal 2 launch ONLY the bridge:
```bash
ros2 run robotfoot_hardware esp32_bridge_node --ros-args -p transport:=serial -p serial_port:=/dev/ttyUSB0
```
Your real physical SolidWorks RobotFoot will mirror every walk, kick, and victory move in real time!
