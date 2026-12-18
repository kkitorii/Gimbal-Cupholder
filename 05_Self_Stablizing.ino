#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <SCServo.h>
#include <math.h>

// ============================================================
// 04_SSF_FAST_SAFE
// ST3215 ID1 = Pitch, ID2 = Roll (same mapping as input code)
// ESP32 Serial2 RX=16, TX=17 / MPU6050 SDA=21, SCL=22
// ============================================================

MPU6050 mpu(Wire);
SMS_STS st;

enum Axis { PITCH = 0, ROLL = 1 };
const uint8_t MOTOR_ID[2] = {1, 2};
const int SENSOR_SIGN[2] = {+1, -1};  


const bool SENSOR_ON_MOVING_PART = true;

const float COUNT_PER_DEG = 4096.0f / 360.0f;
const int SPEED = 1500;
const int ACC = 60;

// Set this to the VERIFIED collision-free travel for each axis.
const float LIMIT_DEG = 30.0f;
const int LIMIT = (int)(LIMIT_DEG * COUNT_PER_DEG + 0.5f);
const float MAX_STEP_DEG = 3.0f;
const float CONTROL_GAIN = 1.0f;

const float ALPHA = 0.45f;
const float DEADBAND = 0.7f;
const float MAX_SENSOR_ANGLE = 60.0f;
const unsigned long CONTROL_MS = 30;
const unsigned long PRINT_MS = 250;

// Fault if commanded to move but actual encoder position hardly changes.
// This timer is NOT restarted on each new target command.
const unsigned long STALL_TIMEOUT_MS = 2000;
const int STALL_ERROR_COUNTS = 20;
const int PROGRESS_COUNTS = 3;
const int POSITION_TOLERANCE = 8;
const int COMMAND_CHANGE_COUNTS = 3;
const uint8_t MAX_FEEDBACK_FAILURES = 3;
const uint8_t MAX_COMMAND_FAILURES = 3;

float angle[2] = {0.0f, 0.0f};
float angleZero[2] = {0.0f, 0.0f};
int centerPos[2] = {-1, -1};
int targetPos[2] = {-1, -1};
int progressPos[2] = {-1, -1};
unsigned long lastProgressMs[2] = {0, 0};
uint8_t feedbackFailures[2] = {0, 0};
uint8_t commandFailures[2] = {0, 0};
bool hasLargeError[2] = {false, false};
bool armed = false;
bool captured = false;
bool ready = false;
unsigned long lastControl = 0;
unsigned long lastPrint = 0;

bool readMotor(int axis, int &pos) {
  // Retry one transient read failure before reporting it.
  for (int attempt = 0; attempt < 2; attempt++) {
    pos = st.ReadPos(MOTOR_ID[axis]);
    if (pos >= 0 && pos <= 4095) return true;
    delay(1);
  }
  return false;
}

void resetTracking(int axis, int pos) {
  targetPos[axis] = pos;
  progressPos[axis] = pos;
  lastProgressMs[axis] = millis();
  hasLargeError[axis] = false;
  feedbackFailures[axis] = 0;
  commandFailures[axis] = 0;
}

void calibrateSensor() {
  Serial.println("Keep sensor STILL and LEVEL!");
  delay(1500);
  mpu.calcOffsets();
  Serial.println("Capturing LEVEL reference...");
  unsigned long start = millis();
  while (millis() - start < 2000) {
    mpu.update();
    delay(2);
  }
  angleZero[PITCH] = mpu.getAngleY();
  angleZero[ROLL] = mpu.getAngleX();
  angle[PITCH] = 0.0f;
  angle[ROLL] = 0.0f;
  Serial.print("Pitch Zero: ");
  Serial.println(angleZero[PITCH], 2);
  Serial.print("Roll Zero: ");
  Serial.println(angleZero[ROLL], 2);
}

void updateSensors() {
  float rawPitch = mpu.getAngleY() - angleZero[PITCH];
  float rawRoll = mpu.getAngleX() - angleZero[ROLL];
  angle[PITCH] = ALPHA * rawPitch + (1.0f - ALPHA) * angle[PITCH];
  angle[ROLL] = ALPHA * rawRoll + (1.0f - ALPHA) * angle[ROLL];
}

void menu() {
  Serial.println("===== TWO AXIS GIMBAL / FAST SAFE =====");
  Serial.println("p: Start BOTH motors");
  Serial.println("c: Return BOTH motors to center");
  Serial.println("s: Stop and hold BOTH motors");
  Serial.println("t: Disable BOTH motor torque");
  Serial.println("h: Help");
}

void holdStop() {
  armed = false;
  for (int i = 0; i < 2; i++) {
    int pos;
    if (readMotor(i, pos) && captured &&
        abs(pos - centerPos[i]) <= LIMIT + 3) {
      resetTracking(i, pos);
      st.WritePosEx(MOTOR_ID[i], pos, SPEED, ACC);
    } else {
      Serial.print("ID");
      Serial.print(MOTOR_ID[i]);
      Serial.println(" position hold not verified");
    }
  }
  Serial.println("DISARMED: BOTH motors hold (if feedback available)");
}

bool arm() {
  if (armed || !captured) {
    Serial.println("Motor center not captured or already armed");
    return false;
  }

  for (int i = 0; i < 2; i++) {
    int pos;
    if (!readMotor(i, pos) || st.Ping(MOTOR_ID[i]) != MOTOR_ID[i]) {
      Serial.print("ID"); Serial.print(MOTOR_ID[i]);
      Serial.println(" feedback/Ping failed");
      return false;
    }
    if (st.readByte(MOTOR_ID[i], 33) != 0) {
      Serial.print("ID"); Serial.print(MOTOR_ID[i]);
      Serial.println(" position mode required");
      return false;
    }
    if (abs(pos - centerPos[i]) > LIMIT) {
      Serial.print("ID"); Serial.print(MOTOR_ID[i]);
      Serial.println(" outside travel range");
      return false;
    }
    resetTracking(i, pos);
  }

  for (int i = 0; i < 2; i++) {
    // Torque enable result convention preserved from original sketch.
    int result = st.EnableTorque(MOTOR_ID[i], 1);
    Serial.print("ID"); Serial.print(MOTOR_ID[i]);
    Serial.print(" torque result: "); Serial.println(result);
    if (result != 1) {
      Serial.println("Torque enable failed");
      for (int j = 0; j < 2; j++) st.EnableTorque(MOTOR_ID[j], 0);
      return false;
    }
    if (st.WritePosEx(MOTOR_ID[i], targetPos[i], SPEED, ACC) != 1) {
      Serial.print("ID"); Serial.print(MOTOR_ID[i]);
      Serial.println(" initial motor command failed");
      for (int j = 0; j < 2; j++) st.EnableTorque(MOTOR_ID[j], 0);
      return false;
    }
  }

  armed = true;
  lastControl = millis();
  Serial.println("ARMED: AUTO_2AXIS");
  return true;
}

void startControl() {
  if (armed) {
    Serial.println("Already armed");
    return;
  }
  if (!captured) {
    Serial.println("Motor centers not captured");
    return;
  }
  for (int i = 0; i < 2; i++) {
    if (!isfinite(angle[i]) || fabsf(angle[i]) > MAX_SENSOR_ANGLE) {
      Serial.println("Sensor angle exceeds safety limit");
      return;
    }
  }
  arm();
}

bool checkStall(int axis, int pos) {
  unsigned long now = millis();
  int error = abs(targetPos[axis] - pos);

  if (error < STALL_ERROR_COUNTS) {
    hasLargeError[axis] = false;
    progressPos[axis] = pos;
    lastProgressMs[axis] = now;
    return true;
  }

  if (!hasLargeError[axis]) {
    hasLargeError[axis] = true;
    progressPos[axis] = pos;
    lastProgressMs[axis] = now;
  } else if (abs(pos - progressPos[axis]) >= PROGRESS_COUNTS) {
    progressPos[axis] = pos;
    lastProgressMs[axis] = now;
  }

  if (now - lastProgressMs[axis] > STALL_TIMEOUT_MS) {
    Serial.print("ID"); Serial.print(MOTOR_ID[axis]);
    Serial.println(" STALL: motor did not move toward target");
    Serial.print("Current: "); Serial.println(pos);
    Serial.print("Target: "); Serial.println(targetPos[axis]);
    Serial.print("Error counts: "); Serial.println(error);
    Serial.print("Voltage: ");
    Serial.println(st.ReadVoltage(MOTOR_ID[axis]) / 10.0f);
    Serial.print("Temperature: ");
    Serial.println(st.ReadTemper(MOTOR_ID[axis]));
    return false;
  }
  return true;
}

bool controlAxis(int axis) {
  int pos;
  if (!readMotor(axis, pos)) {
    feedbackFailures[axis]++;
    Serial.print("ID"); Serial.print(MOTOR_ID[axis]);
    Serial.println(" feedback failed");
    return feedbackFailures[axis] < MAX_FEEDBACK_FAILURES;
  }
  feedbackFailures[axis] = 0;

  if (!isfinite(angle[axis])) {
    Serial.println("Invalid sensor angle");
    return false;
  }
  if (abs(pos - centerPos[axis]) > LIMIT + 3) {
    Serial.print("ID"); Serial.print(MOTOR_ID[axis]);
    Serial.println(" travel fault");
    return false;
  }
  if (!checkStall(axis, pos)) return false;

  int nextPos;
  if (fabsf(angle[axis]) <= DEADBAND) {
    // Cancel a stale target when sensor is already level.
    if (abs(targetPos[axis] - pos) <= POSITION_TOLERANCE) return true;
    nextPos = pos;
  } else {
    float correction = -SENSOR_SIGN[axis] * angle[axis] * CONTROL_GAIN;
    const int maxStepCounts = (int)lroundf(MAX_STEP_DEG * COUNT_PER_DEG);

    if (SENSOR_ON_MOVING_PART) {
      // The sensor measures cup error: make a small correction from actual pos.
      correction = constrain(correction, -MAX_STEP_DEG, MAX_STEP_DEG);
      nextPos = pos + (int)lroundf(correction * COUNT_PER_DEG);
    } else {
      // Base-fixed sensor measures vehicle tilt: absolute target from center.
      correction = constrain(correction, -LIMIT_DEG, LIMIT_DEG);
      int desired = centerPos[axis] +
                    (int)lroundf(correction * COUNT_PER_DEG);
      nextPos = constrain(desired, pos - maxStepCounts, pos + maxStepCounts);
    }
  }

  nextPos = constrain(nextPos, centerPos[axis] - LIMIT,
                      centerPos[axis] + LIMIT);
  nextPos = constrain(nextPos, 0, 4095);

  if (abs(nextPos - targetPos[axis]) < COMMAND_CHANGE_COUNTS) return true;

  int result = st.WritePosEx(MOTOR_ID[axis], nextPos, SPEED, ACC);
  if (result != 1) {
    commandFailures[axis]++;
    Serial.print("ID"); Serial.print(MOTOR_ID[axis]);
    Serial.println(" motor command failed");
    return commandFailures[axis] < MAX_COMMAND_FAILURES;
  }
  commandFailures[axis] = 0;
  targetPos[axis] = nextPos;
  return true;
}

void control() {
  if (!armed) return;
  if (millis() - lastControl < CONTROL_MS) return;
  lastControl = millis();

  for (int i = 0; i < 2; i++) {
    if (!isfinite(angle[i]) || fabsf(angle[i]) > MAX_SENSOR_ANGLE) {
      Serial.print("ID"); Serial.print(MOTOR_ID[i]);
      Serial.println(" sensor safety limit exceeded");
      holdStop();
      return;
    }
  }

  if (!controlAxis(PITCH)) {
    Serial.println("Pitch control fault");
    holdStop();
    return;
  }
  if (!controlAxis(ROLL)) {
    Serial.println("Roll control fault");
    holdStop();
    return;
  }
}

void returnCenter() {
  if (!captured) return;
  armed = false;
  for (int i = 0; i < 2; i++) {
    int result = st.WritePosEx(MOTOR_ID[i], centerPos[i], SPEED, ACC);
    Serial.print("ID"); Serial.print(MOTOR_ID[i]);
    Serial.print(" return result: "); Serial.println(result);
    resetTracking(i, centerPos[i]);
  }
  Serial.println("Returning BOTH motors to center");
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("===== BUILD: 04_SSF_FAST_SAFE =====");
  Serial.print("SENSOR_ON_MOVING_PART = ");
  Serial.println(SENSOR_ON_MOVING_PART ? "true" : "false");

  Wire.begin(21, 22);
  Serial2.begin(1000000, SERIAL_8N1, 16, 17);
  st.pSerial = &Serial2;
  delay(1000);

  if (mpu.begin() != 0) {
    Serial.println("MPU6050 error");
    while (true) delay(1000);
  }
  calibrateSensor();

  for (int i = 0; i < 2; i++) {
    int ping = st.Ping(MOTOR_ID[i]);
    int mode = st.readByte(MOTOR_ID[i], 33);
    Serial.print("ID"); Serial.print(MOTOR_ID[i]);
    Serial.print(" Ping="); Serial.print(ping);
    Serial.print(" Mode="); Serial.println(mode);
    if (ping != MOTOR_ID[i] || mode != 0) {
      Serial.println("Motor check failed");
      while (true) delay(1000);
    }
  }

  for (int i = 0; i < 2; i++) {
    int pos;
    if (!readMotor(i, pos)) {
      Serial.println("Initial motor position read failed");
      while (true) delay(1000);
    }
    if (pos < LIMIT || pos > 4095 - LIMIT) {
      Serial.println("Motor near encoder boundary");
      while (true) delay(1000);
    }
    centerPos[i] = pos;
    resetTracking(i, pos);
    Serial.print("ID"); Serial.print(MOTOR_ID[i]);
    Serial.print(" center captured: "); Serial.println(pos);
  }

  captured = true;
  ready = true;
  Serial.println("===== INITIALIZATION COMPLETE =====");
  menu();
}

void loop() {
  if (!ready) {
    delay(100);
    return;
  }
  mpu.update();
  updateSensors();

  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'p': startControl(); break;
      case 'c': returnCenter(); break;
      case 's': if (armed) holdStop(); break;
      case 't':
        armed = false;
        for (int i = 0; i < 2; i++) {
          Serial.print("ID"); Serial.print(MOTOR_ID[i]);
          Serial.print(" torque OFF: ");
          Serial.println(st.EnableTorque(MOTOR_ID[i], 0));
        }
        break;
      case 'h': menu(); break;
    }
  }

  control();

  if (millis() - lastPrint >= PRINT_MS) {
    lastPrint = millis();
    int pos1, pos2;
    bool ok1 = readMotor(PITCH, pos1);
    bool ok2 = readMotor(ROLL, pos2);
    Serial.print("Pitch:"); Serial.print(angle[PITCH], 2);
    Serial.print(" Roll:"); Serial.print(angle[ROLL], 2);
    if (ok1) {
      Serial.print(" ID1:"); Serial.print(pos1);
      Serial.print(" M1_deg:");
      Serial.print((pos1 - centerPos[PITCH]) / COUNT_PER_DEG, 2);
    }
    if (ok2) {
      Serial.print(" ID2:"); Serial.print(pos2);
      Serial.print(" M2_deg:");
      Serial.print((pos2 - centerPos[ROLL]) / COUNT_PER_DEG, 2);
    }
    Serial.print(" T1:"); Serial.print(targetPos[PITCH]);
    Serial.print(" T2:"); Serial.print(targetPos[ROLL]);
    Serial.print(" State:");
    Serial.println(armed ? "AUTO_2AXIS" : "DISARMED");
  }
}
