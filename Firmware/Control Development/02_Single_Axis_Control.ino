#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <SCServo.h>

// ==============================
// Sensor and motor
// ==============================

MPU6050 mpu(Wire);
SMS_STS st;

const uint8_t MOTOR_ID = 1;

// ==============================
// Sensor parameters 
// ==============================

const float MAX_ANGLE = 30.0;
const float DEADBAND = 0.5;
const float ALPHA = 0.2;

float pitchZero = 0;
float rollZero = 0;

float filteredPitch = 0;
float filteredRoll = 0;

// ==============================
// Motor parameters
// ==============================

const float COUNT_PER_DEG = 4096.0 / 360.0;

const int SPEED = 500;
const int ACC = 20;

const int DIRECTION = 1;

const float MOTOR_MAX_ANGLE = 15.0;

int centerPos = -1;
int targetPos = -1;
int lastTarget = -1;

bool enabled = false;

unsigned long lastControl = 0;
unsigned long lastPrint = 0;

// ==============================
// Sensor calibration
// ==============================

void calibrateSensor() {

  Serial.println("Keep sensor STILL!");

  delay(1000);
  mpu.calcOffsets();

  Serial.println("Keep sensor LEVEL!");

  delay(2000);

  unsigned long start = millis();

  while (millis() - start < 2000) {
    mpu.update();
    delay(2);
  }

  pitchZero = mpu.getAngleY();
  rollZero = mpu.getAngleX();

  filteredPitch = 0;
  filteredRoll = 0;

  Serial.println("Calibration Complete!");
}

// ==============================
// Start control
// ==============================

void startControl() {

  enabled = false;

  centerPos = st.ReadPos(MOTOR_ID);

  Serial.print("Initial motor position: ");
  Serial.println(centerPos);

  if (centerPos < 0 || centerPos > 4095) {
    Serial.println("Position read failed");
    return;
  }

  // Ensure sufficient travel in both directions
  int margin = ceil(
    MOTOR_MAX_ANGLE * COUNT_PER_DEG
  );

  if (centerPos < margin ||
      centerPos > 4095 - margin) {

    Serial.println("Motor too close to encoder limit");
    Serial.println("Use c to move motor to center");

    return;
  }

  int torqueResult = st.EnableTorque(MOTOR_ID, 1);

  Serial.print("Enable torque result: ");
  Serial.println(torqueResult);

  if (torqueResult != 1) {
    Serial.println("Torque enable failed");
    return;
  }

  delay(100);

  Serial.print("Torque status: ");
  Serial.println(st.readByte(MOTOR_ID, 40));

  targetPos = centerPos;
  lastTarget = centerPos;

  enabled = true;

  Serial.println("===== CONTROL STARTED =====");
}

// ==============================
// Stop control
// ==============================

void stopControl() {

  enabled = false;

  st.EnableTorque(MOTOR_ID, 0);

  Serial.println("===== CONTROL STOPPED =====");
}

// ==============================
// Setup
// ==============================

void setup() {

  Serial.begin(115200);

  // MPU6050
  Wire.begin(21, 22);

  // ST3215
  Serial2.begin(
    1000000, SERIAL_8N1, 16, 17
  );

  st.pSerial = &Serial2;

  delay(1000);

  if (mpu.begin() != 0) {

    Serial.println("MPU6050 Error!");

    while (true) delay(1000);
  }

  calibrateSensor();

  Serial.println("===== SINGLE AXIS TEST =====");

  Serial.print("Motor 1 Ping: ");
  Serial.println(st.Ping(MOTOR_ID));

  Serial.print("Motor 1 position: ");
  Serial.println(st.ReadPos(MOTOR_ID));

  Serial.println("c: Move motor to center (2048)");
  Serial.println("g: Start control");
  Serial.println("z: Reset sensor zero");
  Serial.println("s: Stop control");
}

// ==============================
// Main loop
// ==============================

void loop() {

  mpu.update();

  // Serial commands
  if (Serial.available()) {

    char cmd = Serial.read();

    if (cmd == 'g' && !enabled) {

      startControl();

    } else if (cmd == 's') {

      stopControl();

    } else if (cmd == 'z' && !enabled) {

      pitchZero = mpu.getAngleY();
      rollZero = mpu.getAngleX();

      filteredPitch = 0;
      filteredRoll = 0;

      Serial.println("Sensor zero reset");

    } else if (cmd == 'c' && !enabled) {

      if (st.EnableTorque(MOTOR_ID, 1) == 1) {

        delay(100);

        Serial.print("Center command result: ");

        Serial.println(
          st.WritePosEx(MOTOR_ID, 2048, SPEED, ACC)
        );
      }
    }
  }

  // ==============================
  // 20 ms control interval
  // ==============================

  if (millis() - lastControl < 20) return;

  lastControl = millis();

  // 1. 영점 기준 기울기 계산

  float pitch = mpu.getAngleY() - pitchZero;
  float roll = mpu.getAngleX() - rollZero;

  // 2. 저역통과 필터

  filteredPitch = ALPHA * pitch
                + (1 - ALPHA) * filteredPitch;

  filteredRoll = ALPHA * roll
               + (1 - ALPHA) * filteredRoll;

  // 3. 데드밴드 적용

  float errorPitch = filteredPitch;
  float errorRoll = filteredRoll;

  if (abs(errorPitch) < DEADBAND) errorPitch = 0;
  if (abs(errorRoll) < DEADBAND) errorRoll = 0;

  // 4. 보정각 계산 (기존 코드 유지)

  float correctionPitch = constrain(
    -errorPitch, -MAX_ANGLE, MAX_ANGLE
  );

  float correctionRoll = constrain(
    -errorRoll, -MAX_ANGLE, MAX_ANGLE
  );

  // ==============================
  // 5. Motor position control
  // ==============================

  if (enabled) {

    float motorCorrection = constrain(
      correctionPitch,
      -MOTOR_MAX_ANGLE,
      MOTOR_MAX_ANGLE
    );

    targetPos = centerPos + lround(
      DIRECTION * motorCorrection * COUNT_PER_DEG
    );

    targetPos = constrain(targetPos, 0, 4095);

    if (abs(targetPos - lastTarget) >= 2) {

      int result = st.WritePosEx(
        MOTOR_ID,
        targetPos,
        SPEED,
        ACC
      );

      if (result != 1) {

        Serial.println("Motor command failed");

        stopControl();

        return;
      }

      lastTarget = targetPos;
    }
  }

  // ==============================
  // 6. Monitoring
  // ==============================

  if (millis() - lastPrint >= 100) {

    lastPrint = millis();

    Serial.print("Pitch:");
    Serial.print(filteredPitch, 2);

    Serial.print("\tRoll:");
    Serial.print(filteredRoll, 2);

    Serial.print("\tPitch_Correction:");
    Serial.print(correctionPitch, 2);

    Serial.print("\tRoll_Correction:");
    Serial.print(correctionRoll, 2);

    if (enabled) {

      int actualPos = st.ReadPos(MOTOR_ID);

      Serial.print("\tTarget:");
      Serial.print(targetPos);

      Serial.print("\tActual:");
      Serial.print(actualPos);

      if (actualPos >= 0 && actualPos <= 4095) {

        float motorAngle =
          (actualPos - centerPos) / COUNT_PER_DEG;

        Serial.print("\tMotor_Angle:");
        Serial.print(motorAngle, 2);
      }

      Serial.print("\tState:ON");

    } else {

      Serial.print("\tState:OFF");
    }

    Serial.println();
  }
}