#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <SCServo.h>
#include <math.h>

// ==============================
// Sensor and motors
// ==============================

MPU6050 mpu(Wire);
SMS_STS st;

byte ID[2] = {1, 2};

// ID 1: Pitch
// ID 2: Roll

// ==============================
// Sensor parameters
// ==============================

const float MAX_ANGLE = 30.0;
const float DEADBAND = 0.5;
const float ALPHA = 0.5;

float pitchZero = 0;
float rollZero = 0;

float filteredPitch = 0;
float filteredRoll = 0;

// ==============================
// Motor parameters
// ==============================

const float COUNT_PER_DEG = 4096.0 / 360.0;

u16 Speed[2] = {1000, 1000};
byte ACC[2] = {40, 40};

const int PITCH_DIRECTION = 1;
const int ROLL_DIRECTION = 1;

const float PITCH_MAX_ANGLE = 30.0;
const float ROLL_MAX_ANGLE = 30.0;

s16 centerPos[2] = {-1, -1};
s16 targetPos[2] = {-1, -1};
s16 lastTarget[2] = {-1, -1};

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
// Stop control
// ==============================

void stopControl() {

  enabled = false;

  st.EnableTorque(ID[0], 0);

  delay(100);

  st.EnableTorque(ID[1], 0);

  Serial.println("===== CONTROL STOPPED =====");
}

// ==============================
// Start control
// ==============================

void startControl() {

  enabled = false;

  // Read both initial positions

  for (int i = 0; i < 2; i++) {

    centerPos[i] = st.ReadPos(ID[i]);

    Serial.print("Motor ");
    Serial.print(ID[i]);
    Serial.print(" initial position: ");
    Serial.println(centerPos[i]);

    if (centerPos[i] < 0 ||
        centerPos[i] > 4095) {

      Serial.println("Position read failed");

      return;
    }

    delay(100);
  }

  // Check available rotation range

  int pitchMargin = ceil(
    PITCH_MAX_ANGLE * COUNT_PER_DEG
  );

  int rollMargin = ceil(
    ROLL_MAX_ANGLE * COUNT_PER_DEG
  );

  if (centerPos[0] < pitchMargin ||
      centerPos[0] > 4095 - pitchMargin ||
      centerPos[1] < rollMargin ||
      centerPos[1] > 4095 - rollMargin) {

    Serial.println("Motor too close to encoder limit");
    Serial.println("Use c to move motors to center");

    return;
  }

  // Enable both motor torques

  for (int i = 0; i < 2; i++) {

    int result = st.EnableTorque(ID[i], 1);

    Serial.print("Motor ");
    Serial.print(ID[i]);
    Serial.print(" torque result: ");
    Serial.println(result);

    if (result != 1) {

      Serial.println("Torque enable failed");

      stopControl();

      return;
    }

    delay(100);

    Serial.print("Torque status: ");
    Serial.println(st.readByte(ID[i], 40));

    targetPos[i] = centerPos[i];
    lastTarget[i] = centerPos[i];
  }

  // Reset targets to current positions

  st.SyncWritePosEx(
    ID, 2, centerPos, Speed, ACC
  );

  enabled = true;

  Serial.println("===== DUAL AXIS CONTROL STARTED =====");
}

// ==============================
// Move both motors to center
// ==============================

void centerMotors() {

  s16 center[2] = {2048, 2048};

  for (int i = 0; i < 2; i++) {

    if (st.EnableTorque(ID[i], 1) != 1) {

      Serial.println("Torque enable failed");

      stopControl();

      return;
    }

    delay(100);
  }

  st.SyncWritePosEx(
    ID, 2, center, Speed, ACC
  );

  Serial.println("Both motors moving to center");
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

  Serial.println("===== DUAL AXIS TEST =====");

  for (int i = 0; i < 2; i++) {

    Serial.print("Motor ");
    Serial.print(ID[i]);
    Serial.print(" Ping: ");
    Serial.println(st.Ping(ID[i]));

    delay(100);

    Serial.print("Motor position: ");
    Serial.println(st.ReadPos(ID[i]));

    delay(100);
  }

  Serial.println("c: Move both motors to center");
  Serial.println("g: Start dual axis control");
  Serial.println("z: Reset sensor zero");
  Serial.println("s: Stop control");
}

// ==============================
// Main loop
// ==============================

void loop() {

  mpu.update();

  // ==============================
  // Serial commands
  // ==============================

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

      centerMotors();
    }
  }

  // ==============================
  // 20 ms control interval
  // ==============================

  if (millis() - lastControl < 20) return;

  lastControl = millis();

  // 1. Sensor angle

  float pitch = mpu.getAngleY() - pitchZero;
  float roll = mpu.getAngleX() - rollZero;

  if (!isfinite(pitch) || !isfinite(roll)) {

    Serial.println("Invalid sensor angle");

    if (enabled) stopControl();

    return;
  }

  // 2. Low-pass filter

  filteredPitch = ALPHA * pitch
                + (1 - ALPHA) * filteredPitch;

  filteredRoll = ALPHA * roll
               + (1 - ALPHA) * filteredRoll;

  // 3. Deadband

  float errorPitch = filteredPitch;
  float errorRoll = filteredRoll;

  if (abs(errorPitch) < DEADBAND)
    errorPitch = 0;

  if (abs(errorRoll) < DEADBAND)
    errorRoll = 0;

  // 4. Correction angle

  float correctionPitch = constrain(
    -errorPitch, -MAX_ANGLE, MAX_ANGLE
  );

  float correctionRoll = constrain(
    -errorRoll, -MAX_ANGLE, MAX_ANGLE
  );

  // ==============================
  // 5. Dual motor position control
  // ==============================

  if (enabled) {

    // Pitch motor correction

    float pitchCorrection = constrain(
      correctionPitch,
      -PITCH_MAX_ANGLE,
      PITCH_MAX_ANGLE
    );

    // Roll motor correction

    float rollCorrection = constrain(
      correctionRoll,
      -ROLL_MAX_ANGLE,
      ROLL_MAX_ANGLE
    );

    // Motor 1 target position

    targetPos[0] = centerPos[0] + lround(
      PITCH_DIRECTION
      * pitchCorrection
      * COUNT_PER_DEG
    );

    // Motor 2 target position

    targetPos[1] = centerPos[1] + lround(
      ROLL_DIRECTION
      * rollCorrection
      * COUNT_PER_DEG
    );

    // Encoder range limit

    targetPos[0] = constrain(
      targetPos[0], 0, 4095
    );

    targetPos[1] = constrain(
      targetPos[1], 0, 4095
    );

    // Avoid unnecessary commands

    if (abs(targetPos[0] - lastTarget[0]) >= 2 ||
        abs(targetPos[1] - lastTarget[1]) >= 2) {

      // Send both motor commands simultaneously

      st.SyncWritePosEx(
        ID, 2, targetPos, Speed, ACC
      );

      lastTarget[0] = targetPos[0];
      lastTarget[1] = targetPos[1];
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

      int actualPitch = st.ReadPos(ID[0]);
      int actualRoll = st.ReadPos(ID[1]);

      Serial.print("\tP_Target:");
      Serial.print(targetPos[0]);

      Serial.print("\tP_Actual:");
      Serial.print(actualPitch);

      Serial.print("\tR_Target:");
      Serial.print(targetPos[1]);

      Serial.print("\tR_Actual:");
      Serial.print(actualRoll);

      // Check communication

      if (actualPitch < 0 || actualPitch > 4095 ||
          actualRoll < 0 || actualRoll > 4095) {

        Serial.println("\tMotor feedback error");

        stopControl();

        return;
      }

      // Actual motor angles

      float pitchMotorAngle =
        (actualPitch - centerPos[0])
        / COUNT_PER_DEG;

      float rollMotorAngle =
        (actualRoll - centerPos[1])
        / COUNT_PER_DEG;

      Serial.print("\tP_Motor_Angle:");
      Serial.print(pitchMotorAngle, 2);

      Serial.print("\tR_Motor_Angle:");
      Serial.print(rollMotorAngle, 2);

      Serial.print("\tState:ON");

    } else {

      Serial.print("\tState:OFF");
    }

    Serial.println();
  }
}