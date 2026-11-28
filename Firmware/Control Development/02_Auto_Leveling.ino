/*
  
  FIRST TEST: Pitch motor only (USE_ROLL_MOTOR = false).
  The IMU must be RIGIDLY MOUNTED ON THE MOVING CUP PLATFORM,
  not on the vehicle base. Place the cup platform level before power-on.

*/

#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <SCServo.h>
#include <math.h>

// ---------- Hardware ----------
const bool USE_ROLL_MOTOR = false;  // start with ONE pitch motor
const uint8_t PITCH_ID = 1;
const uint8_t ROLL_ID  = 1;         // okay because each is on its own UART

// Change sign if motor moves in the direction that INCREASES cup tilt.
const int PITCH_DIRECTION = -1;
const int ROLL_DIRECTION  = -1;

// ---------- Conservative first-test settings ----------
const float FILTER_ALPHA    = 0.25f;
const float DEADBAND_DEG    = 0.7f;
const float MAX_STEP_DEG    = 0.5f;  // max commanded correction per cycle
const float MAX_TRAVEL_DEG  = 5.0f;  // initial motor home +/-5 degrees
const float MAX_TILT_DEG    = 30.0f; // out-of-range reading disables movement
const float ARM_LEVEL_DEG   = 2.0f;  // start only while nearly level
const float COUNTS_PER_DEG  = 4096.0f / 360.0f;
const uint16_t MOTOR_SPEED  = 120;
const uint8_t MOTOR_ACC     = 10;
const uint32_t CONTROL_MS   = 50;
const uint32_t PRINT_MS     = 200;

// ---------- Objects and state ----------
MPU6050 mpu(Wire);
SMS_STS pitchMotor;
SMS_STS rollMotor;

float pitchZero = 0.0f, rollZero = 0.0f;
float pitchFiltered = 0.0f, rollFiltered = 0.0f;
int pitchHome = -1, rollHome = -1;
bool running = false;
uint32_t lastControl = 0, lastPrint = 0;

int readPosChecked(SMS_STS &servo, uint8_t id) {
  int pos = servo.ReadPos(id);
  return (pos >= 0 && pos <= 4095) ? pos : -1;
}

void stopNewMovement() {
  running = false;
  // Hold current encoder position rather than continue toward last target.
  int p = readPosChecked(pitchMotor, PITCH_ID);
  if (p >= 0) pitchMotor.WritePosEx(PITCH_ID, p, MOTOR_SPEED, MOTOR_ACC);
  if (USE_ROLL_MOTOR) {
    int r = readPosChecked(rollMotor, ROLL_ID);
    if (r >= 0) rollMotor.WritePosEx(ROLL_ID, r, MOTOR_SPEED, MOTOR_ACC);
  }
  Serial.println("STOP: new corrections disabled (motor torque remains ON)");
}

// Direct tilt-angle correction; ST3215 handles the inner position PID.
// q_target = q_actual + limited(-tilt * counts/deg), bounded around HOME.
int computeTarget(int actual, int home, float cupTilt, int motorDirection) {
  if (fabsf(cupTilt) <= DEADBAND_DEG) return actual;

  float changeDeg = motorDirection * cupTilt;
  changeDeg = constrain(changeDeg, -MAX_STEP_DEG, MAX_STEP_DEG);
  int changeCounts = (int)lroundf(changeDeg * COUNTS_PER_DEG);
  int maxTravelCounts = (int)lroundf(MAX_TRAVEL_DEG * COUNTS_PER_DEG);
  int lower = max(0, home - maxTravelCounts);
  int upper = min(4095, home + maxTravelCounts);

  return constrain(actual + changeCounts, lower, upper);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("Gimbal internal-PID-only control");
  Serial.println("Keep MOVING CUP PLATFORM level and still during calibration.");

  Wire.begin(21, 22);
  if (mpu.begin() != 0) {
    Serial.println("ERROR: MPU6050 connection failed");
    while (true) delay(1000);
  }
  delay(1000);
  mpu.calcOffsets(); // do not move during this step

  // Allow orientation estimator to settle before recording level reference.
  uint32_t start = millis();
  while (millis() - start < 2000) {
    mpu.update();
    delay(2);
  }
  pitchZero = mpu.getAngleY();
  rollZero  = mpu.getAngleX();
  Serial.println("IMU calibration done.");

  // From the user's working motor_test.ino: 1 Mbps, RX16 / TX17.
  Serial2.begin(1000000, SERIAL_8N1, 16, 17);
  pitchMotor.pSerial = &Serial2;

  if (USE_ROLL_MOTOR) {
    Serial1.begin(1000000, SERIAL_8N1, 26, 25);
    rollMotor.pSerial = &Serial1;
  }
  delay(300);

  pitchHome = readPosChecked(pitchMotor, PITCH_ID);
  if (pitchHome < 0) {
    Serial.println("ERROR: pitch servo not responding. Check ID/power/UART.");
    while (true) delay(1000);
  }
  if (USE_ROLL_MOTOR) {
    rollHome = readPosChecked(rollMotor, ROLL_ID);
    if (rollHome < 0) {
      Serial.println("ERROR: roll servo not responding. Check ID/power/UART.");
      while (true) delay(1000);
    }
  }

  Serial.print("Pitch home: "); Serial.println(pitchHome);
  if (USE_ROLL_MOTOR) {
    Serial.print("Roll home: "); Serial.println(rollHome);
  }
  Serial.println("READY: send g to START / s to STOP.");
}

void loop() {
  // Keep IMU filter running continuously (not only at control interval).
  mpu.update();

  // Process user commands.
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 's' || c == 'S') {
      stopNewMovement();
    } else if (c == 'g' || c == 'G') {
      if (fabsf(pitchFiltered) <= ARM_LEVEL_DEG &&
          (!USE_ROLL_MOTOR || fabsf(rollFiltered) <= ARM_LEVEL_DEG)) {
        running = true;
        Serial.println("CONTROL ON");
      } else {
        Serial.println("START BLOCKED: level cup first (within +/-2 deg)");
      }
    }
  }

  uint32_t now = millis();
  if (now - lastControl < CONTROL_MS) return;
  lastControl = now;

  float pitch = mpu.getAngleY() - pitchZero;
  float roll  = mpu.getAngleX() - rollZero;

  if (!isfinite(pitch) || !isfinite(roll) ||
      fabsf(pitch) > MAX_TILT_DEG || fabsf(roll) > MAX_TILT_DEG) {
    if (running) stopNewMovement();
    Serial.println("ERROR: invalid/excessive tilt; control disabled");
    return;
  }

  pitchFiltered += FILTER_ALPHA * (pitch - pitchFiltered);
  rollFiltered  += FILTER_ALPHA * (roll - rollFiltered);

  // Read encoder feedback before each new command.
  int pitchNow = readPosChecked(pitchMotor, PITCH_ID);
  int rollNow = USE_ROLL_MOTOR ? readPosChecked(rollMotor, ROLL_ID) : -1;

  if (pitchNow < 0 || (USE_ROLL_MOTOR && rollNow < 0)) {
    running = false; // do not send further commands on communication fault
    Serial.println("ERROR: servo position read failed; control disabled");
    return;
  }

  int pitchTarget = computeTarget(pitchNow, pitchHome,
                                  pitchFiltered, PITCH_DIRECTION);
  int rollTarget = USE_ROLL_MOTOR
      ? computeTarget(rollNow, rollHome, rollFiltered, ROLL_DIRECTION)
      : -1;

  if (running) {
    if (pitchTarget != pitchNow) {
      pitchMotor.WritePosEx(PITCH_ID, pitchTarget, MOTOR_SPEED, MOTOR_ACC);
    }
    if (USE_ROLL_MOTOR && rollTarget != rollNow) {
      rollMotor.WritePosEx(ROLL_ID, rollTarget, MOTOR_SPEED, MOTOR_ACC);
    }
  }

  if (now - lastPrint >= PRINT_MS) {
    lastPrint = now;
    Serial.print("Pitch:"); Serial.print(pitchFiltered, 2);
    Serial.print(" Roll:"); Serial.print(rollFiltered, 2);
    Serial.print(" P_now:"); Serial.print(pitchNow);
    Serial.print(" P_target:"); Serial.print(pitchTarget);
    if (USE_ROLL_MOTOR) {
      Serial.print(" R_now:"); Serial.print(rollNow);
      Serial.print(" R_target:"); Serial.print(rollTarget);
    }
    Serial.print(" State:"); Serial.println(running ? "ON" : "OFF");
  }
}
