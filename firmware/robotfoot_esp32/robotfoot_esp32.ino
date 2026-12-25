/*
 * RobotFoot 14-DOF Humanoid Soccer Robot — ESP32 Controller Firmware
 *
 * Hardware:
 *   - ESP32 DevKit V1 (3.3V logic, 5V clean VIN)
 *   - PCA9685 16-Channel 12-bit I2C PWM Servo Driver (0x40, OE on GPIO23)
 *   - MPU6050 6-Axis IMU (0x68, balance pitch/roll & fall detection)
 *   - 14x Metal-Gear Servos (DS3218 / MG996R) on split 6.0V high-current rails
 *   - 3S LiPo battery voltage monitor on GPIO34
 *
 * Communication Protocol (USB Serial @ 115200 baud OR Wi-Fi UDP port 8888):
 *   - J:<a0>,<a1>,...,<a13>\n  -> Set all 14 joint target angles (radians, matches URDF)
 *   - S:<ch>:<deg>\n           -> Direct servo calibration (moves channel ch to deg [0..180])
 *   - CMD:STAND                -> Smooth athletic standing stance
 *   - CMD:WALK                 -> Standalone bipedal walking gait
 *   - CMD:KICK                 -> Standalone right-leg power kick
 *   - CMD:VICTORY              -> Standalone celebratory victory dance
 *   - CMD:STOP                 -> Stop motion & hold standing stance
 *   - CMD:ESTOP                -> Instant hardware PWM disable (PCA9685 OE = HIGH)
 *   - CMD:ENABLE               -> Re-enable servo PWM (PCA9685 OE = LOW)
 *
 * Telemetry Output (5 Hz over Serial):
 *   TEL:V=<volts>,P=<pitch_deg>,R=<roll_deg>,EN=<0|1>,MODE=<mode>
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
#include "config.h"

#if USE_WIFI_UDP
#include <WiFi.h>
#include <WiFiUdp.h>
WiFiUDP udp;
#endif

Adafruit_PWMServoDriver pca(PCA9685_ADDR);

// ===================== STATE VARIABLES =====================
enum RobotMode {
  MODE_STAND,
  MODE_ROS_STREAM,
  MODE_WALK,
  MODE_KICK,
  MODE_VICTORY,
  MODE_ESTOP
};

RobotMode currentMode = MODE_STAND;
bool servosEnabled = false;
bool mpuAvailable = false;

float currentRad[NUM_SERVOS];
float targetRad[NUM_SERVOS];
bool directCalibOverride = false;

float imuPitchDeg = 0.0f;
float imuRollDeg = 0.0f;
float vbatVolts = 0.0f;

unsigned long modeStartMs = 0;
unsigned long lastLoopMs = 0;
unsigned long lastTelemetryMs = 0;
unsigned long lastRosMsgMs = 0;

String serialBuf;

// ===================== HELPERS =====================
static inline float clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

void beep(int count, int onMs = 80, int offMs = 70) {
  for (int i = 0; i < count; ++i) {
    digitalWrite(PIN_BUZZER, HIGH);
    delay(onMs);
    digitalWrite(PIN_BUZZER, LOW);
    if (i + 1 < count) delay(offMs);
  }
}

void setServosEnabled(bool enable) {
  servosEnabled = enable;
  // PCA9685 OE is Active LOW: LOW = enabled, HIGH = outputs disabled (safe limp)
  digitalWrite(PIN_SERVO_OE, enable ? LOW : HIGH);
  digitalWrite(PIN_LED_GREEN, enable ? HIGH : LOW);
  digitalWrite(PIN_LED_RED, enable ? LOW : HIGH);
}

void writeServoDegrees(uint8_t ch, float deg) {
  if (ch >= NUM_SERVOS) return;
  deg = clampf(deg, 5.0f, 175.0f);
  float us = SERVO_MIN_US + (deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US);
  // 50 Hz period = 20000 us across 4096 ticks -> 0.2048 ticks/us
  uint16_t ticks = (uint16_t)(us * 4096.0f / 20000.0f);
  pca.setPWM(ch, 0, ticks);
}

void writeServoRadians(uint8_t ch, float rad) {
  if (ch >= NUM_SERVOS) return;
  rad = clampf(rad, SERVO_MIN_RAD[ch], SERVO_MAX_RAD[ch]);
  float deg = 90.0f + (rad * 57.2957795f) * SERVO_DIR[ch] + SERVO_TRIM_DEG[ch];
  writeServoDegrees(ch, deg);
}

void setStandingTargets(float out[NUM_SERVOS]) {
  for (int i = 0; i < NUM_SERVOS; ++i) out[i] = 0.0f;
  out[CH_HEAD_TILT]     =  0.30f;
  out[CH_R_HIP_PITCH]   = -0.14f;
  out[CH_R_KNEE_PITCH]  =  0.28f;
  out[CH_R_ANKLE_PITCH] = -0.14f;
  out[CH_L_HIP_PITCH]   = -0.14f;
  out[CH_L_KNEE_PITCH]  =  0.28f;
  out[CH_L_ANKLE_PITCH] = -0.14f;
}

void setMode(RobotMode m) {
  currentMode = m;
  modeStartMs = millis();
  directCalibOverride = false;
  if (m == MODE_ESTOP) {
    setServosEnabled(false);
    Serial.println("INFO:E-STOP ACTIVATED (servos disabled)");
  }
}

// ===================== MPU6050 IMU (I2C 0x68) =====================
bool initMPU6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B);  // PWR_MGMT_1
  Wire.write(0x00);  // Wake up MPU6050
  return (Wire.endTransmission(true) == 0);
}

void readMPU6050() {
  if (!mpuAvailable) return;
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);  // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return;
  if (Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)6, (uint8_t)true) != 6) return;

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();

  float fax = ax / 16384.0f;
  float fay = ay / 16384.0f;
  float faz = az / 16384.0f;

  float pitch = atan2f(-fax, sqrtf(fay * fay + faz * faz)) * 57.2957795f;
  float roll  = atan2f(fay, faz) * 57.2957795f;

  // Complementary smoothing
  imuPitchDeg = 0.8f * imuPitchDeg + 0.2f * pitch;
  imuRollDeg  = 0.8f * imuRollDeg  + 0.2f * roll;
}

// ===================== BATTERY MONITOR =====================
void readBattery() {
  uint32_t mv = analogReadMilliVolts(PIN_VBAT_ADC);
  float measured = (mv / 1000.0f) * VBAT_DIVIDER_RATIO * VBAT_CALIB_FACTOR;
  if (vbatVolts < 0.5f) {
    vbatVolts = measured;
  } else {
    vbatVolts = 0.9f * vbatVolts + 0.1f * measured;
  }
}

// ===================== BUILT-IN STANDALONE MOTIONS =====================
void updateBuiltinMotion(float elapsedSec) {
  if (currentMode == MODE_STAND) {
    setStandingTargets(targetRad);
  } else if (currentMode == MODE_WALK) {
    setStandingTargets(targetRad);
    float phase = elapsedSec * 5.5f;
    float s = sinf(phase);
    float c = cosf(phase);

    // Gentle stable real-hardware walking gait with lateral weight shift
    float shift = 0.14f * c;
    targetRad[CH_R_HIP_ROLL]    =  shift;
    targetRad[CH_L_HIP_ROLL]    =  shift;
    targetRad[CH_R_ANKLE_ROLL]  = -shift;
    targetRad[CH_L_ANKLE_ROLL]  = -shift;

    targetRad[CH_R_HIP_PITCH]   = -0.20f + 0.28f * s;
    targetRad[CH_R_KNEE_PITCH]  =  0.34f + 0.35f * max(0.0f, -s);
    targetRad[CH_R_ANKLE_PITCH] = -0.14f - 0.35f * targetRad[CH_R_KNEE_PITCH];

    targetRad[CH_L_HIP_PITCH]   = -0.20f - 0.28f * s;
    targetRad[CH_L_KNEE_PITCH]  =  0.34f + 0.35f * max(0.0f,  s);
    targetRad[CH_L_ANKLE_PITCH] = -0.14f - 0.35f * targetRad[CH_L_KNEE_PITCH];
  } else if (currentMode == MODE_KICK) {
    setStandingTargets(targetRad);
    if (elapsedSec < 0.60f) {
      // Shift onto left leg & wind up right leg
      targetRad[CH_L_HIP_ROLL]    =  0.18f;
      targetRad[CH_L_ANKLE_ROLL]  = -0.18f;
      targetRad[CH_R_HIP_ROLL]    =  0.10f;
      targetRad[CH_R_HIP_PITCH]   =  0.52f;
      targetRad[CH_R_KNEE_PITCH]  =  1.05f;
    } else if (elapsedSec < 1.15f) {
      // Kick forward!
      targetRad[CH_L_HIP_ROLL]    =  0.16f;
      targetRad[CH_L_ANKLE_ROLL]  = -0.16f;
      targetRad[CH_R_HIP_PITCH]   = -0.88f;
      targetRad[CH_R_KNEE_PITCH]  =  0.05f;
      targetRad[CH_R_ANKLE_PITCH] =  0.20f;
    } else if (elapsedSec < 1.90f) {
      // Recover to standing
      setStandingTargets(targetRad);
    } else {
      setMode(MODE_VICTORY);
    }
  } else if (currentMode == MODE_VICTORY) {
    setStandingTargets(targetRad);
    if (elapsedSec < 4.5f) {
      float bounce = 0.5f * (1.0f + sinf(elapsedSec * 6.5f));
      float sway   = sinf(elapsedSec * 4.0f);
      targetRad[CH_R_HIP_PITCH]   = -0.14f - 0.26f * bounce;
      targetRad[CH_R_KNEE_PITCH]  =  0.28f + 0.52f * bounce;
      targetRad[CH_R_ANKLE_PITCH] = -0.14f - 0.26f * bounce;
      targetRad[CH_L_HIP_PITCH]   = -0.14f - 0.26f * bounce;
      targetRad[CH_L_KNEE_PITCH]  =  0.28f + 0.52f * bounce;
      targetRad[CH_L_ANKLE_PITCH] = -0.14f - 0.26f * bounce;
      targetRad[CH_HEAD_PAN]      =  0.50f * sway;
      targetRad[CH_HEAD_TILT]     = -0.25f + 0.15f * sinf(elapsedSec * 6.5f);
    } else {
      setMode(MODE_STAND);
    }
  }
}

// ===================== COMMAND PARSER =====================
void handleCommandLine(String line) {
  line.trim();
  if (line.length() == 0) return;

  // 1. ROS 2 14-Joint Stream: J:a0,a1,...,a13
  if (line.startsWith("J:")) {
    if (currentMode == MODE_ESTOP) return;
    float parsed[NUM_SERVOS];
    int idx = 0;
    int start = 2;
    while (idx < NUM_SERVOS && start <= (int)line.length()) {
      int comma = line.indexOf(',', start);
      String tok = (comma < 0) ? line.substring(start) : line.substring(start, comma);
      parsed[idx++] = tok.toFloat();
      if (comma < 0) break;
      start = comma + 1;
    }
    if (idx == NUM_SERVOS) {
      for (int i = 0; i < NUM_SERVOS; ++i) {
        targetRad[i] = clampf(parsed[i], SERVO_MIN_RAD[i], SERVO_MAX_RAD[i]);
      }
      currentMode = MODE_ROS_STREAM;
      directCalibOverride = false;
      lastRosMsgMs = millis();
      if (!servosEnabled) setServosEnabled(true);
    }
    return;
  }

  // 2. Single-Servo Calibration: S:<ch>:<deg>
  if (line.startsWith("S:")) {
    int sep = line.indexOf(':', 2);
    if (sep > 2) {
      int ch = line.substring(2, sep).toInt();
      float deg = line.substring(sep + 1).toFloat();
      if (ch >= 0 && ch < NUM_SERVOS) {
        directCalibOverride = true;
        if (!servosEnabled) setServosEnabled(true);
        writeServoDegrees((uint8_t)ch, deg);
        Serial.printf("OK:CH%d=%.1fdeg\n", ch, deg);
      }
    }
    return;
  }

  // 3. High-Level Mode Commands
  if (line.startsWith("CMD:")) {
    String cmd = line.substring(4);
    cmd.toUpperCase();
    if (cmd == "ESTOP") {
      setMode(MODE_ESTOP);
      beep(3, 120, 80);
    } else if (cmd == "ENABLE") {
      setStandingTargets(targetRad);
      for (int i = 0; i < NUM_SERVOS; ++i) currentRad[i] = targetRad[i];
      setServosEnabled(true);
      setMode(MODE_STAND);
      beep(1, 100, 50);
    } else if (cmd == "STAND" || cmd == "STOP") {
      if (!servosEnabled) setServosEnabled(true);
      setMode(MODE_STAND);
    } else if (cmd == "WALK") {
      if (!servosEnabled) setServosEnabled(true);
      setMode(MODE_WALK);
    } else if (cmd == "KICK") {
      if (!servosEnabled) setServosEnabled(true);
      beep(1, 60, 40);
      setMode(MODE_KICK);
    } else if (cmd == "VICTORY") {
      if (!servosEnabled) setServosEnabled(true);
      beep(2, 70, 50);
      setMode(MODE_VICTORY);
    }
  }
}

void pollComms() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialBuf.length() > 0) {
        handleCommandLine(serialBuf);
        serialBuf = "";
      }
    } else if (serialBuf.length() < 240) {
      serialBuf += c;
    }
  }

#if USE_WIFI_UDP
  int pktLen = udp.parsePacket();
  if (pktLen > 0) {
    char buf[256];
    int n = udp.read(buf, sizeof(buf) - 1);
    if (n > 0) {
      buf[n] = '\0';
      handleCommandLine(String(buf));
    }
  }
#endif
}

const char* modeToStr(RobotMode m) {
  switch (m) {
    case MODE_STAND:      return "STAND";
    case MODE_ROS_STREAM: return "ROS";
    case MODE_WALK:       return "WALK";
    case MODE_KICK:       return "KICK";
    case MODE_VICTORY:    return "VICTORY";
    case MODE_ESTOP:      return "ESTOP";
    default:              return "UNK";
  }
}

// ===================== SETUP & LOOP =====================
void setup() {
  // CRITICAL: Keep PCA9685 disabled during boot to prevent violent servo jerk!
  pinMode(PIN_SERVO_OE, OUTPUT);
  digitalWrite(PIN_SERVO_OE, HIGH);

  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_BTN_START, INPUT_PULLUP);
  pinMode(PIN_BTN_ESTOP, INPUT_PULLUP);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  Serial.begin(SERIAL_BAUD);
  delay(200);
  Serial.println("\n=== RobotFoot 14-DOF ESP32 Controller Booting ===");

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);

  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(SERVO_PWM_FREQ);
  delay(20);

  mpuAvailable = initMPU6050();
  Serial.printf("INFO:MPU6050 %s\n", mpuAvailable ? "OK (0x68)" : "NOT FOUND (continuing without IMU)");

#if USE_WIFI_UDP
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("INFO:Connecting Wi-Fi");
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 8000) {
    delay(250);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    udp.begin(UDP_LISTEN_PORT);
    Serial.printf("\nINFO:Wi-Fi IP=%s UDP=%d\n", WiFi.localIP().toString().c_str(), UDP_LISTEN_PORT);
  } else {
    Serial.println("\nWARN:Wi-Fi timeout — using USB Serial only");
  }
#endif

  // Pre-load standing pose BEFORE enabling servo power output
  setStandingTargets(targetRad);
  for (int i = 0; i < NUM_SERVOS; ++i) {
    currentRad[i] = targetRad[i];
    writeServoRadians(i, currentRad[i]);
  }
  delay(100);
  setServosEnabled(true);
  setMode(MODE_STAND);
  beep(2, 60, 60);

  lastLoopMs = millis();
  Serial.println("INFO:RobotFoot ESP32 Ready! Send J:<14 rads>, CMD:KICK, CMD:VICTORY, or S:<ch>:<deg>");
}

void loop() {
  pollComms();

  // Hardware Emergency Stop button check
  if (digitalRead(PIN_BTN_ESTOP) == LOW && currentMode != MODE_ESTOP) {
    setMode(MODE_ESTOP);
    beep(3, 100, 60);
  }

  // Start / Standalone Demo button (triggers Kick -> Victory sequence!)
  static unsigned long lastBtnMs = 0;
  if (digitalRead(PIN_BTN_START) == LOW && millis() - lastBtnMs > 500) {
    lastBtnMs = millis();
    if (currentMode == MODE_ESTOP) {
      setServosEnabled(true);
      setMode(MODE_STAND);
      beep(1, 80, 40);
    } else if (currentMode == MODE_STAND) {
      setMode(MODE_KICK);
      beep(1, 60, 40);
    } else {
      setMode(MODE_STAND);
    }
  }

  unsigned long now = millis();

  // 50 Hz Servo Interpolation & Motion Loop (every 20 ms)
  if (now - lastLoopMs >= 20) {
    float dt = (now - lastLoopMs) / 1000.0f;
    lastLoopMs = now;

    readMPU6050();
    readBattery();

    // Battery safety alarm (only when 3S LiPo is connected, > 6.5V)
    bool lowBatt = (vbatVolts > VBAT_PRESENT_MIN && vbatVolts < VBAT_LOW_CUTOFF);
    if (lowBatt) {
      digitalWrite(PIN_LED_RED, (now / 250) % 2);
    }

    if (servosEnabled && !directCalibOverride) {
      if (currentMode != MODE_ROS_STREAM) {
        updateBuiltinMotion((now - modeStartMs) / 1000.0f);
      }

      // Smooth slew-rate limiting (higher speed allowed during ROS/kick)
      float maxStep = ((currentMode == MODE_KICK || currentMode == MODE_ROS_STREAM) ? 14.0f : MAX_SLEW_RAD_S) * dt;
      for (int i = 0; i < NUM_SERVOS; ++i) {
        float diff = targetRad[i] - currentRad[i];
        if (fabsf(diff) > maxStep) {
          currentRad[i] += (diff > 0.0f ? maxStep : -maxStep);
        } else {
          currentRad[i] = targetRad[i];
        }
        writeServoRadians(i, currentRad[i]);
      }
    }
  }

  // 5 Hz Telemetry Stream to ROS 2 / Serial Monitor
  if (now - lastTelemetryMs >= 200) {
    lastTelemetryMs = now;
    Serial.printf("TEL:V=%.2f,P=%.1f,R=%.1f,EN=%d,MODE=%s\n",
                  vbatVolts, imuPitchDeg, imuRollDeg, servosEnabled ? 1 : 0, modeToStr(currentMode));
  }
}
