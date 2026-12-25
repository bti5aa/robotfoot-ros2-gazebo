#ifndef ROBOTFOOT_CONFIG_H
#define ROBOTFOOT_CONFIG_H

// ===================== COMMUNICATION =====================
#define SERIAL_BAUD       115200

// Set USE_WIFI_UDP to 1 to also accept wireless UDP packets from ROS 2 (esp32_bridge_node)
#define USE_WIFI_UDP      0
#define WIFI_SSID         "YOUR_WIFI_SSID"
#define WIFI_PASSWORD     "YOUR_WIFI_PASSWORD"
#define UDP_LISTEN_PORT   8888

// ===================== ESP32 GPIO PINOUT =====================
#define PIN_I2C_SDA       21
#define PIN_I2C_SCL       22
#define PIN_SERVO_OE      23   // Active LOW -> PCA9685 OE pin (10k pull-up keeps servos safe at boot)
#define PIN_VBAT_ADC      34   // ADC1 input from 100k / 22k voltage divider
#define PIN_BUZZER        25   // Active buzzer via 2N2222 NPN + 1k base resistor
#define PIN_BTN_START     26   // Start / Standalone Demo button (INPUT_PULLUP)
#define PIN_BTN_ESTOP     27   // Emergency Stop button (INPUT_PULLUP -> sets OE=HIGH)
#define PIN_LED_GREEN     32   // Ready / ROS 2 connected LED
#define PIN_LED_RED       33   // Fault / Low-battery / E-Stop LED

// ===================== I2C ADDRESSES =====================
#define PCA9685_ADDR      0x40
#define MPU6050_ADDR      0x68
#define SERVO_PWM_FREQ    50   // 50 Hz standard digital/analog hobby servos

// ===================== BATTERY MONITOR (3S LiPo) =====================
// Voltage divider: VBAT -> R1 (100k) -> GPIO34 -> R2 (22k) -> GND
// Scale factor = (R1 + R2) / R2 = 122 / 22 = 5.5455
#define VBAT_DIVIDER_RATIO   5.5455f
#define VBAT_CALIB_FACTOR    1.03f   // Fine-tune with multimeter against actual LiPo voltage
#define VBAT_PRESENT_MIN     6.5f    // Ignore low-batt alarm if powered from USB only (< 6.5V)
#define VBAT_LOW_CUTOFF      10.2f   // 3.4V per cell for 3S LiPo

// ===================== 14-DOF SERVO CALIBRATION =====================
// Exact channel order matches robotfoot.urdf & whole_body_controller!
#define NUM_SERVOS        14

// Servo pulse limits (microseconds) for DS3218 / MG996R (500..2500 us -> 0..180 deg)
#define SERVO_MIN_US      500.0f
#define SERVO_MAX_US      2500.0f

// Maximum joint slew speed (rad/s) during normal interpolation (prevents current spikes)
#define MAX_SLEW_RAD_S    6.5f

// Channel indices
enum JointChannel : uint8_t {
  CH_HEAD_PAN      = 0,
  CH_HEAD_TILT     = 1,
  CH_R_HIP_YAW     = 2,
  CH_R_HIP_ROLL    = 3,
  CH_R_HIP_PITCH   = 4,
  CH_R_KNEE_PITCH  = 5,
  CH_R_ANKLE_PITCH = 6,
  CH_R_ANKLE_ROLL  = 7,
  CH_L_HIP_YAW     = 8,
  CH_L_HIP_ROLL    = 9,
  CH_L_HIP_PITCH   = 10,
  CH_L_KNEE_PITCH  = 11,
  CH_L_ANKLE_PITCH = 12,
  CH_L_ANKLE_ROLL  = 13
};

// Direction multiplier (+1.0 or -1.0) so physical servo rotation matches URDF positive axis!
// Flip any joint to -1.0 if that servo moves opposite to Gazebo.
static const float SERVO_DIR[NUM_SERVOS] = {
  +1.0f,  // 0: head_pan
  +1.0f,  // 1: head_tilt
  +1.0f,  // 2: r_hip_yaw
  +1.0f,  // 3: r_hip_roll
  +1.0f,  // 4: r_hip_pitch
  +1.0f,  // 5: r_knee_pitch
  +1.0f,  // 6: r_ankle_pitch
  +1.0f,  // 7: r_ankle_roll
  +1.0f,  // 8: l_hip_yaw
  +1.0f,  // 9: l_hip_roll
  -1.0f,  // 10: l_hip_pitch   (mirrored mounting on left leg)
  -1.0f,  // 11: l_knee_pitch  (mirrored mounting on left leg)
  -1.0f,  // 12: l_ankle_pitch (mirrored mounting on left leg)
  +1.0f   // 13: l_ankle_roll
};

// Mechanical zero trim offsets (degrees around 90 deg neutral).
// Calibrate each servo using serial command `S:<ch>:<deg>` and store offsets here!
static const float SERVO_TRIM_DEG[NUM_SERVOS] = {
  0.0f, 0.0f,
  0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
  0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f
};

// Safety joint limits in radians (matches robotfoot.urdf)
static const float SERVO_MIN_RAD[NUM_SERVOS] = {
  -1.40f, -0.75f,
  -0.80f, -0.80f, -1.60f, -0.10f, -1.10f, -0.70f,
  -0.80f, -0.80f, -1.60f, -0.10f, -1.10f, -0.70f
};

static const float SERVO_MAX_RAD[NUM_SERVOS] = {
  +1.40f, +1.15f,
  +0.80f, +0.80f, +1.20f, +2.20f, +1.10f, +0.70f,
  +0.80f, +0.80f, +1.20f, +2.20f, +1.10f, +0.70f
};

#endif  // ROBOTFOOT_CONFIG_H
