#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <SCServo.h>
#include <math.h>

// ==============================
// 1. Sensor and motor
// ==============================

MPU6050 mpu(Wire);
SMS_STS st;

const uint8_t MOTOR_ID = 1;

// ==============================
// 2. Motor parameters
// ==============================

const float COUNT_PER_DEG = 4096.0f / 360.0f;

const int SPEED = 500;
const int ACC = 30;

// 초기 모터 위치 기준 이동 제한: 약 +/-10도
const int LIMIT = 512;

// 한 번의 제어에서 최대 보정각: 5도
const float MAX_STEP_DEG = 5.0f;

// ==============================
// 3. Sensor parameters
// ==============================

const float ALPHA = 0.2f;
const float DEADBAND = 0.7f;

// 엔코더 증가 시 Pitch 감소
const int SENSOR_SIGN = -1;

float pitchZero = 0;
float filteredPitch = 0;

// ==============================
// 4. Control parameters
// ==============================

const unsigned long CONTROL_MS = 50;
const unsigned long MOVE_TIMEOUT_MS = 2000;

const float MAX_SENSOR_ANGLE = 60.0f;

int centerPos = -1;
int targetPos = -1;

bool armed = false;
bool captured = false;
bool ready = false;
bool pending = false;

unsigned long lastControl = 0;
unsigned long lastPrint = 0;
unsigned long lastMove = 0;

// ==============================
// 5. Read ID1 position
// ==============================

bool readMotor1(int &pos) {

  pos = st.ReadPos(MOTOR_ID);

  if (pos < 0 || pos > 4095) {
    return false;
  }

  return true;
}

// ==============================
// 6. Sensor calibration
// ==============================

void calibrateSensor() {

  Serial.println("Keep sensor STILL and LEVEL!");

  delay(1500);

  // 센서 오프셋 보정
  mpu.calcOffsets();

  Serial.println("Capturing LEVEL reference...");

  unsigned long start = millis();

  while (millis() - start < 2000) {

    mpu.update();

    delay(2);
  }

  // 부팅 시 센서 영점 저장
  pitchZero = mpu.getAngleY();

  filteredPitch = 0;

  Serial.print("Pitch Zero: ");
  Serial.println(pitchZero, 2);

  Serial.println("Sensor calibration complete!");
}

// ==============================
// 7. Serial menu
// ==============================

void menu() {

  Serial.println("==============================");
  Serial.println("===== ID1 PITCH CONTROL (AUTO CENTER) =====");
  Serial.println("==============================");

  Serial.println("p: Start Pitch stabilization");
  Serial.println("c: Return to motor center");
  Serial.println("s: Stop and hold position");
  Serial.println("t: Disable ID1 torque");
  Serial.println("h: Help");
}

// ==============================
// 8. Stop and hold
// ==============================

void holdStop() {

  armed = false;
  pending = false;

  int now;

  if (readMotor1(now) &&
      captured &&
      abs(now - centerPos) <= LIMIT + 3) {

    targetPos = now;

    int result = st.WritePosEx(
      MOTOR_ID,
      targetPos,
      SPEED,
      ACC
    );

    Serial.print("DISARMED: Hold result=");
    Serial.println(result);

  } else {

    Serial.println("Position hold not verified.");
    Serial.println("Support structure and check motor.");
  }
}

// ==============================
// 9. Enable ID1 motor
// ==============================

bool arm() {

  if (armed || !captured) {

    Serial.println("Motor center was not captured at startup");

    return false;
  }

  int pos;

  if (!readMotor1(pos)) {

    Serial.println("ID1 feedback failed");

    return false;
  }

  // ID1 통신 확인
  if (st.Ping(MOTOR_ID) != MOTOR_ID) {

    Serial.println("ID1 Ping failed");

    return false;
  }

  // 위치제어 모드 확인
  if (st.readByte(MOTOR_ID, 33) != 0) {

    Serial.println("ID1 position mode required");

    return false;
  }

  // 저장된 기준 위치에서 벗어났는지 확인
  if (abs(pos - centerPos) > LIMIT) {

    Serial.println("ID1 outside allowed travel range");

    return false;
  }

  // 현재 위치를 목표 위치로 먼저 설정
  targetPos = pos;

  st.WritePosEx(
    MOTOR_ID,
    targetPos,
    SPEED,
    ACC
  );

  delay(100);

  // ID1만 토크 활성화
  int result = st.EnableTorque(MOTOR_ID, 1);

  Serial.print("ID1 torque result: ");
  Serial.println(result);

  if (result != 1) {

    Serial.println("ID1 torque enable failed");

    return false;
  }

  // 토크 활성화 후 현재 위치 재설정
  st.WritePosEx(
    MOTOR_ID,
    targetPos,
    SPEED,
    ACC
  );

  armed = true;
  pending = false;

  lastMove = millis();

  Serial.println("ARMED");

  return true;
}

// ==============================
// 10. Start Pitch control
// ==============================

void startPitch() {

  if (abs(SENSOR_SIGN) != 1) {

    Serial.println("Sensor direction not configured");

    return;
  }

  if (armed) {

    Serial.println("Already armed");

    return;
  }

  if (!captured) {

    Serial.println("Motor center was not captured at startup");

    return;
  }

  float pitch = filteredPitch;

  if (!isfinite(pitch)) {

    Serial.println("Invalid sensor angle");

    return;
  }

  // 기존 +/-2도 시작 조건 제거
  // 안전 한계 +/-12도 유지
  if (fabs(pitch) > MAX_SENSOR_ANGLE) {

    Serial.println("Pitch exceeds safety limit.");
    Serial.println("Return closer to LEVEL before starting.");

    return;
  }

  if (!arm()) return;

  lastControl = millis();

  Serial.println("===== AUTO PITCH STARTED =====");
}

// ==============================
// 11. Self-stabilizing control
// ==============================

void control() {

  if (!armed ||
      millis() - lastControl < CONTROL_MS) {

    return;
  }

  lastControl = millis();

  float pitch = filteredPitch;

  int pos;

  // 모터 피드백 확인
  if (!readMotor1(pos)) {

    Serial.println("ID1 feedback failed");

    holdStop();

    return;
  }

  if (!isfinite(pitch)) {

    Serial.println("Invalid sensor angle");

    holdStop();

    return;
  }

  // 센서 기울기 안전 제한
  if (fabs(pitch) > MAX_SENSOR_ANGLE) {

    Serial.println("Pitch safety limit exceeded");

    holdStop();

    return;
  }

  // 모터 이동 범위 확인
  if (abs(pos - centerPos) > LIMIT + 3) {

    Serial.println("ID1 travel fault");

    holdStop();

    return;
  }

  // 이전 모터 명령 완료 확인
  if (millis() - lastMove > MOVE_TIMEOUT_MS) {

    Serial.println("===== MOTION TIMEOUT =====");

    Serial.print("Current Position: ");
    Serial.println(pos);

    Serial.print("Target Position: ");
    Serial.println(targetPos);

    Serial.print("Position Error: ");
    Serial.println(abs(pos - targetPos));

    Serial.print("Motor Voltage: ");
    Serial.println(st.ReadVoltage(MOTOR_ID) / 10.0);

    Serial.print("Motor Temperature: ");
    Serial.println(st.ReadTemper(MOTOR_ID));

    holdStop();
   }

  // 데드밴드 적용
  if (fabs(pitch) <= DEADBAND) {
    return;
  }

  // 기울기 반대 방향 보정
  float correction = constrain(
    -SENSOR_SIGN * pitch,
    -MAX_STEP_DEG,
    MAX_STEP_DEG
  );

  // 현재 엔코더 위치 기준 목표 위치 계산
  int nextPos = pos + (int)lroundf(
    correction * COUNT_PER_DEG
  );

  // 초기 위치 기준 이동 제한
  nextPos = constrain(
    nextPos,
    centerPos - LIMIT,
    centerPos + LIMIT
  );

  nextPos = constrain(nextPos, 0, 4095);

  if (nextPos == targetPos) {
    return;
  }

  targetPos = nextPos;

  // ID1에만 회전 명령 전송
  int result = st.WritePosEx(
    MOTOR_ID,
    targetPos,
    SPEED,
    ACC
  );

  if (result != 1) {

    Serial.println("ID1 motor command failed");

    holdStop();

    return;
  }

  lastMove = millis();
  pending = true;
}

// ==============================
// 12. Return to center
// ==============================

void returnCenter() {

  if (!armed || !captured) {

    Serial.println("ID1 is not armed");

    return;
  }

  // 자동 보정 중지
  armed = false;
  pending = false;

  targetPos = centerPos;

  int result = st.WritePosEx(
    MOTOR_ID,
    targetPos,
    SPEED,
    ACC
  );

  Serial.print("Return command result: ");
  Serial.println(result);

  Serial.println("Returning to motor center");
}

// ==============================
// 13. Setup
// ==============================

void setup() {

  Serial.begin(115200);

  // MPU6050
  Wire.begin(21, 22);

  // ST3215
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

  // 부팅 시 센서 영점 자동 보정
  calibrateSensor();

  // ID1 통신 및 위치제어 모드 확인
  int ping = st.Ping(MOTOR_ID);
  int mode = st.readByte(MOTOR_ID, 33);

  Serial.printf(
    "ID1 Ping=%d Mode=%d\n",
    ping,
    mode
  );

  if (ping != MOTOR_ID || mode != 0) {

    Serial.println("ID1 motor check failed");

    while (true) delay(1000);
  }

  // 부팅 시 ID1 현재 위치 자동 저장
  int initialPos;

  if (!readMotor1(initialPos)) {

    Serial.println("ID1 initial position read failed");

    while (true) delay(1000);
  }

  // 엔코더 경계 검사
  if (initialPos < LIMIT ||
      initialPos > 4095 - LIMIT) {

    Serial.println("ID1 near encoder boundary");
    Serial.println("Power off and check mechanical assembly");

    while (true) delay(1000);
  }

  centerPos = initialPos;
  targetPos = initialPos;
  captured = true;

  Serial.print("ID1 center automatically captured: ");
  Serial.println(centerPos);

  ready = true;

  Serial.println("===== INITIALIZATION COMPLETE =====");

  menu();
}

// ==============================
// 14. Main loop
// ==============================

void loop() {

  if (!ready) {

    delay(100);

    return;
  }

  // 센서 업데이트
  mpu.update();

  // Pitch 계산
  float rawPitch = mpu.getAngleY() - pitchZero;

  // 저역통과 필터
  filteredPitch =
    ALPHA * rawPitch +
    (1.0f - ALPHA) * filteredPitch;

  // Serial commands
  if (Serial.available()) {

    char c = Serial.read();

    switch (c) {

      case 'p':
        startPitch();
        break;

      case 'c':
        returnCenter();
        break;

      case 's':
        if (armed) holdStop();
        break;

      case 't':

        armed = false;
        pending = false;

        Serial.print("ID1 torque OFF: ");

        Serial.println(
          st.EnableTorque(MOTOR_ID, 0)
        );

        break;

      case 'h':
        menu();
        break;
    }
  }

  // Automatic Pitch control
  control();

  // Monitoring: every 200 ms
  if (millis() - lastPrint >= 200) {

    lastPrint = millis();

    int pos;

    bool ok = readMotor1(pos);

    Serial.print("Pitch:");
    Serial.print(filteredPitch, 2);

    if (ok) {

      Serial.print(" ID1:");
      Serial.print(pos);

      if (captured) {

        float motorAngle =
          (pos - centerPos) / COUNT_PER_DEG;

        Serial.print(" M1_deg:");
        Serial.print(motorAngle, 2);

        Serial.print(" Target:");
        Serial.print(targetPos);
      }

    } else {

      Serial.print(" ID1_FEEDBACK_ERROR");
    }

    Serial.print(" State:");

    Serial.println(
      armed ? "AUTO_PITCH" : "DISARMED"
    );
  }
}