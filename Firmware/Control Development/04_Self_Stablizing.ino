
#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <SCServo.h>
#include <math.h>

// =================================
// 1. Sensor and motors
// =================================

MPU6050 mpu(Wire);
SMS_STS st;

const uint8_t MOTOR_ID[2] = {1, 2};

enum Axis {
  PITCH = 0,
  ROLL  = 1
};

// =================================
// 2. Motor parameters
// =================================

const float COUNT_PER_DEG = 4096.0f / 360.0f;

const int SPEED = 500;
const int ACC = 40;

// Each motor: +/-45 degrees
const int LIMIT = 512;

// Maximum correction per command
const float MAX_STEP_DEG = 10.0f;

// =================================
// 3. Sensor parameters
// =================================

const float ALPHA = 0.3f;
const float DEADBAND = 0.7f;

// Pitch direction: tested
// Roll direction: tested
const int SENSOR_SIGN[2] = {
  -1,  // ID1 Pitch
  +1   // ID2 Roll
};

float angle[2] = {0, 0};
float angleZero[2] = {0, 0};

// =================================
// 4. Control parameters
// =================================

const unsigned long CONTROL_MS = 30;
const unsigned long MOVE_TIMEOUT_MS = 2000;

const unsigned long SETTLE_MS = 50;
const int POSITION_TOLERANCE = 8;  //1 degree안에 들어오면 이동 완료

const float MAX_SENSOR_ANGLE = 60.0f;

// =================================
// 5. Motor states
// =================================

int centerPos[2] = {-1, -1};
int targetPos[2] = {-1, -1};

bool armed = false;
bool captured = false;
bool ready = false;

bool pending[2] = {false, false};

unsigned long lastControl = 0;
unsigned long lastPrint = 0;

unsigned long lastMove[2] = {0, 0};

// =================================
// 6. Read motor position
// =================================

bool readMotor(int axis, int &pos) {

  pos = st.ReadPos(MOTOR_ID[axis]);

  return (pos >= 0 && pos <= 4095);
}

// =================================
// 7. Sensor calibration
// =================================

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
  angleZero[ROLL]  = mpu.getAngleX();

  angle[PITCH] = 0;
  angle[ROLL] = 0;

  Serial.print("Pitch Zero: ");
  Serial.println(angleZero[PITCH], 2);

  Serial.print("Roll Zero: ");
  Serial.println(angleZero[ROLL], 2);

  Serial.println("Sensor calibration complete!");
}

// =================================
// 8. Update sensor angles
// =================================

void updateSensors() {

  float rawPitch =
    mpu.getAngleY() - angleZero[PITCH];

  float rawRoll =
    mpu.getAngleX() - angleZero[ROLL];

  angle[PITCH] =
    ALPHA * rawPitch +
    (1.0f - ALPHA) * angle[PITCH];

  angle[ROLL] =
    ALPHA * rawRoll +
    (1.0f - ALPHA) * angle[ROLL];
}

// =================================
// 9. Serial menu
// =================================

void menu() {

  Serial.println("==============================");
  Serial.println("===== TWO AXIS GIMBAL =====");
  Serial.println("==============================");

  Serial.println("p: Start BOTH motors");
  Serial.println("c: Return BOTH motors to center");
  Serial.println("s: Stop and hold BOTH motors");
  Serial.println("t: Disable BOTH motor torque");
  Serial.println("h: Help");
}

// =================================
// 10. Stop and hold both motors
// =================================

void holdStop() {

  armed = false;

  for (int i = 0; i < 2; i++) {

    pending[i] = false;

    int pos;

    if (readMotor(i, pos) &&
        captured &&
        abs(pos - centerPos[i]) <= LIMIT + 3) {

      targetPos[i] = pos;

      st.WritePosEx(
        MOTOR_ID[i],
        targetPos[i],
        SPEED,
        ACC
      );

    } else {

      Serial.print("ID");
      Serial.print(MOTOR_ID[i]);
      Serial.println(" position hold not verified");
    }
  }

  Serial.println("DISARMED: BOTH motors hold");
}

// =================================
// 11. Enable both motors
// =================================

bool arm() {

  if (armed || !captured) {

    Serial.println("Motor center not captured");

    return false;
  }

  // Check both motors before enabling either
  for (int i = 0; i < 2; i++) {

    int pos;

    if (!readMotor(i, pos)) {

      Serial.print("ID");
      Serial.print(MOTOR_ID[i]);
      Serial.println(" feedback failed");

      return false;
    }

    if (st.Ping(MOTOR_ID[i]) != MOTOR_ID[i]) {

      Serial.print("ID");
      Serial.print(MOTOR_ID[i]);
      Serial.println(" Ping failed");

      return false;
    }

    if (st.readByte(MOTOR_ID[i], 33) != 0) {

      Serial.print("ID");
      Serial.print(MOTOR_ID[i]);
      Serial.println(" position mode required");

      return false;
    }

    if (abs(pos - centerPos[i]) > LIMIT) {

      Serial.print("ID");
      Serial.print(MOTOR_ID[i]);
      Serial.println(" outside travel range");

      return false;
    }

    targetPos[i] = pos;
  }

  // Set current position as target
  for (int i = 0; i < 2; i++) {

    st.WritePosEx(
      MOTOR_ID[i],
      targetPos[i],
      SPEED,
      ACC
    );
  }

  delay(100);

  // Enable torque on both motors
  for (int i = 0; i < 2; i++) {

    int result = st.EnableTorque(MOTOR_ID[i], 1);

    Serial.print("ID");
    Serial.print(MOTOR_ID[i]);
    Serial.print(" torque result: ");
    Serial.println(result);

    if (result != 1) {

      Serial.println("Torque enable failed");

      // Disable both for safety
      for (int j = 0; j < 2; j++) {
        st.EnableTorque(MOTOR_ID[j], 0);
      }

      return false;
    }
  }

  // Re-send current positions
  for (int i = 0; i < 2; i++) {

    st.WritePosEx(
      MOTOR_ID[i],
      targetPos[i],
      SPEED,
      ACC
    );

    pending[i] = false;
    lastMove[i] = millis();
  }

  armed = true;

  Serial.println("ARMED: BOTH MOTORS");

  return true;
}

// =================================
// 12. Start two-axis control
// =================================

void startControl() {

  if (armed) {

    Serial.println("Already armed");

    return;
  }

  if (!captured) {

    Serial.println("Motor centers not captured");

    return;
  }

  // Do not run with unverified direction
  if (SENSOR_SIGN[PITCH] == 0 ||
      SENSOR_SIGN[ROLL] == 0) {

    Serial.println("ERROR: Sensor direction not configured");
    Serial.println("Verify Pitch and Roll directions first");

    return;
  }

  for (int i = 0; i < 2; i++) {

    if (!isfinite(angle[i]) ||
        fabs(angle[i]) > MAX_SENSOR_ANGLE) {

      Serial.println("Sensor angle exceeds safety limit");

      return;
    }
  }

  if (!arm()) return;

  lastControl = millis();

  Serial.println("==============================");
  Serial.println("===== AUTO PITCH + ROLL =====");
  Serial.println("==============================");
}

// =================================
// 13. Control one axis
// =================================

bool controlAxis(int axis) {

  int pos;

  if (!readMotor(axis, pos)) {

    Serial.print("ID");
    Serial.print(MOTOR_ID[axis]);
    Serial.println(" feedback failed");

    return false;
  }

  float measuredAngle = angle[axis];

  if (!isfinite(measuredAngle)) {
    return false;
  }

  // Check motor travel range
  if (abs(pos - centerPos[axis]) > LIMIT + 3) {

    Serial.print("ID");
    Serial.print(MOTOR_ID[axis]);
    Serial.println(" travel fault");

    return false;
  }

  // Check previous command independently
  if (pending[axis]) {

    int positionError = abs(pos - targetPos[axis]);

    if (positionError > POSITION_TOLERANCE) {

      if (millis() - lastMove[axis] >
          MOVE_TIMEOUT_MS) {

        Serial.print("ID");
        Serial.print(MOTOR_ID[axis]);
        Serial.println(" MOTION TIMEOUT");

        Serial.print("Build: 04_SSF_TOL5_DIAG");
        Serial.println();

        Serial.print("Motor ID: ");
        Serial.println(MOTOR_ID[axis]);

        Serial.print("Current: ");
        Serial.println(pos);

        Serial.print("Target: ");
        Serial.println(targetPos[axis]);

        Serial.print("Error: ");
        Serial.println(positionError);

        Serial.print("Allowed Error: ");
        Serial.println(POSITION_TOLERANCE);

        Serial.print("Elapsed ms: ");
        Serial.println(millis() - lastMove[axis]);

        Serial.print("Voltage: ");
        Serial.println(
          st.ReadVoltage(MOTOR_ID[axis]) / 10.0
        );

        Serial.print("Temperature: ");
        Serial.println(
          st.ReadTemper(MOTOR_ID[axis])
        );

        return false;
      }

      return true;
    }

    // Wait 50ms after reaching target
    if (millis() - lastMove[axis] < SETTLE_MS) {
      return true;
    }

    pending[axis] = false;
  }

  // Deadband
  if (fabs(measuredAngle) <= DEADBAND) {
    return true;
  }

  // Calculate correction
  float correction = constrain(
    -SENSOR_SIGN[axis] * measuredAngle,
    -MAX_STEP_DEG,
    MAX_STEP_DEG
  );

  // Current position-based target
  int nextPos = pos + (int)lroundf(
    correction * COUNT_PER_DEG
  );

  // Individual motor travel limit
  nextPos = constrain(
    nextPos,
    centerPos[axis] - LIMIT,
    centerPos[axis] + LIMIT
  );

  nextPos = constrain(nextPos, 0, 4095);

  if (nextPos == targetPos[axis]) {
    return true;
  }

  targetPos[axis] = nextPos;

  // Send command to corresponding motor
  int result = st.WritePosEx(
    MOTOR_ID[axis],
    targetPos[axis],
    SPEED,
    ACC
  );

  if (result != 1) {

    Serial.print("ID");
    Serial.print(MOTOR_ID[axis]);
    Serial.println(" motor command failed");

    return false;
  }

  lastMove[axis] = millis();
  pending[axis] = true;

  return true;
}

// =================================
// 14. Two-axis control
// =================================

void control() {

  if (!armed) return;

  if (millis() - lastControl < CONTROL_MS) {
    return;
  }

  lastControl = millis();

  // Sensor safety limit for both axes
  for (int i = 0; i < 2; i++) {

    if (fabs(angle[i]) > MAX_SENSOR_ANGLE) {

      Serial.print("ID");
      Serial.print(MOTOR_ID[i]);
      Serial.println(" sensor safety limit exceeded");

      holdStop();

      return;
    }
  }

  // Process Pitch and Roll independently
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

// =================================
// 15. Return both motors to center
// =================================

void returnCenter() {

  if (!captured) return;

  armed = false;

  for (int i = 0; i < 2; i++) {

    pending[i] = false;

    int result = st.WritePosEx(
      MOTOR_ID[i],
      centerPos[i],
      SPEED,
      ACC
    );

    Serial.print("ID");
    Serial.print(MOTOR_ID[i]);
    Serial.print(" return result: ");
    Serial.println(result);
  }

  Serial.println("Returning BOTH motors to center");
}

// =================================
// 16. Setup
// =================================

void setup() {

  Serial.begin(115200);
  delay(200);

  Serial.println();
  Serial.println("===== BUILD: 04_SSF_TOL5_DIAG =====");

  Serial.print("POSITION_TOLERANCE = ");
  Serial.println(POSITION_TOLERANCE);

  Wire.begin(21, 22);

  Serial2.begin(
    1000000,
    SERIAL_8N1,
    16,
    17
  );

  st.pSerial = &Serial2;

  delay(1000);

  if (mpu.begin() != 0) {

    Serial.println("MPU6050 error");

    while (true) delay(1000);
  }

  // Automatic sensor calibration
  calibrateSensor();

  // Check both motors
  for (int i = 0; i < 2; i++) {

    int ping = st.Ping(MOTOR_ID[i]);
    int mode = st.readByte(MOTOR_ID[i], 33);

    Serial.print("ID");
    Serial.print(MOTOR_ID[i]);
    Serial.print(" Ping=");
    Serial.print(ping);
    Serial.print(" Mode=");
    Serial.println(mode);

    if (ping != MOTOR_ID[i] || mode != 0) {

      Serial.println("Motor check failed");

      while (true) delay(1000);
    }
  }

  // Automatically capture both motor positions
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
    targetPos[i] = pos;

    Serial.print("ID");
    Serial.print(MOTOR_ID[i]);
    Serial.print(" center captured: ");
    Serial.println(centerPos[i]);
  }

  captured = true;
  ready = true;

  Serial.println("===== INITIALIZATION COMPLETE =====");

  menu();
}

// =================================
// 17. Main loop
// =================================

void loop() {

  if (!ready) {
    delay(100);
    return;
  }

  mpu.update();

  updateSensors();

  // Serial commands
  if (Serial.available()) {

    char c = Serial.read();

    switch (c) {

      case 'p':
        startControl();
        break;

      case 'c':
        returnCenter();
        break;

      case 's':
        if (armed) holdStop();
        break;

      case 't':

        armed = false;

        for (int i = 0; i < 2; i++) {

          pending[i] = false;

          Serial.print("ID");
          Serial.print(MOTOR_ID[i]);
          Serial.print(" torque OFF: ");

          Serial.println(
            st.EnableTorque(MOTOR_ID[i], 0)
          );
        }

        break;

      case 'h':
        menu();
        break;
    }
  }

  // Automatic two-axis control
  control();

  // Monitoring
  if (millis() - lastPrint >= 200) {

    lastPrint = millis();

    int pos1, pos2;

    bool ok1 = readMotor(PITCH, pos1);
    bool ok2 = readMotor(ROLL, pos2);

    Serial.print("Pitch:");
    Serial.print(angle[PITCH], 2);

    Serial.print(" Roll:");
    Serial.print(angle[ROLL], 2);

    if (ok1) {

      Serial.print(" ID1:");
      Serial.print(pos1);

      Serial.print(" M1_deg:");

      Serial.print(
        (pos1 - centerPos[PITCH]) / COUNT_PER_DEG,
        2
      );
    }

    if (ok2) {

      Serial.print(" ID2:");
      Serial.print(pos2);

      Serial.print(" M2_deg:");

      Serial.print(
        (pos2 - centerPos[ROLL]) / COUNT_PER_DEG,
        2
      );
    }

    Serial.print(" T1:");
    Serial.print(targetPos[PITCH]);

    Serial.print(" T2:");
    Serial.print(targetPos[ROLL]);

    Serial.print(" State:");

    Serial.println(
      armed ? "AUTO_2AXIS" : "DISARMED"
    );
  }
}
