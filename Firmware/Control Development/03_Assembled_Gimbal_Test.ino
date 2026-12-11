#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <SCServo.h>
#include <math.h>

// ==============================
// Sensor and motor
// ==============================

MPU6050 mpu(Wire);
SMS_STS st;

// ID 1: Pitch, ID 2: Roll
byte ID[2] = {1, 2};

// ==============================
// Motor parameters
// ==============================

u16 Speed[2] = {500, 500};
byte ACC[2] = {50, 50};

const float COUNT_PER_DEG = 4096.0f / 360.0f;

// 최대 회전 범위: 약 ±20도
const int LIMIT = 600;

// 명령 1회당 회전각: 약 5도
const int STEP = 10;

s16 centerPos[2] = {-1, -1};
s16 targetPos[2] = {-1, -1};

// ==============================
// Sensor parameters
// ==============================

float pitchZero = 0;
float rollZero = 0;

// ==============================
// System state
// ==============================

bool armed = false;
bool captured = false;
bool ready = false;

unsigned long lastPrint = 0;
unsigned long lastMove = 0;

// ==============================
// Read motor positions
// ==============================

bool readBoth(s16 *p) {

  for (int i = 0; i < 2; i++) {

    int v = st.ReadPos(ID[i]);

    // 엔코더 위치 및 통신 상태 확인
    if (v < 0 || v > 4095)
      return false;

    p[i] = v;
  }

  return true;
}

// ==============================
// Serial command menu
// ==============================

void menu() {

  Serial.println("z: capture LEVEL position and sensor zero (once per boot)");

  Serial.println("g: arm at captured center; support empty cup");

  Serial.println("p/o: ID1 +5/-5 deg; r/f: ID2 +5/-5 deg");

  Serial.println("c: return to captured center; s: stop/hold current position");

  Serial.println("t: torque OFF (support both rings first); h: help");
}

// ==============================
// Stop control
// ==============================

void holdStop() {

  armed = false;

  s16 now[2];

  // 현재 위치가 허용 회전 범위 이내인지 확인
  if (readBoth(now) && captured &&
      abs(now[0] - centerPos[0]) <= LIMIT &&
      abs(now[1] - centerPos[1]) <= LIMIT) {

    // 현재 위치를 목표 위치로 설정
    targetPos[0] = now[0];
    targetPos[1] = now[1];

    st.SyncWritePosEx(
      ID, 2, targetPos, Speed, ACC
    );

    Serial.println("DISARMED: hold measured position");

  } else {

    Serial.println("DISARMED: hold not verified; last motor command may persist. Support rings and cut power if unsafe.");
  }
}

// ==============================
// Capture initial position
// ==============================

void capture() {

  // 기준 위치는 부팅 후 한 번만 저장
  if (armed || captured) {

    Serial.println("Capture allowed once per boot, before arming");

    return;
  }

  s16 p[2];

  if (!readBoth(p)) {

    Serial.println("Position read failed");

    return;
  }

  // 양방향 회전에 필요한 엔코더 범위 확인
  for (int i = 0; i < 2; i++) {

    if (p[i] < LIMIT ||
        p[i] > 4095 - LIMIT) {

      Serial.println("Near encoder boundary. Power off and check mechanical assembly.");

      return;
    }
  }

  float py = mpu.getAngleY();
  float rx = mpu.getAngleX();

  if (!isfinite(py) || !isfinite(rx)) {

    Serial.println("Invalid sensor");

    return;
  }

  // 현재 모터 위치를 수평 기준 위치로 저장
  centerPos[0] = p[0];
  centerPos[1] = p[1];

  targetPos[0] = p[0];
  targetPos[1] = p[1];

  // 현재 센서 각도를 영점으로 설정
  pitchZero = py;
  rollZero = rx;

  captured = true;

  Serial.printf(
    "Captured center: ID1=%d ID2=%d\n",
    p[0], p[1]
  );
}

// ==============================
// Start manual control
// ==============================

void arm() {

  if (armed || !captured) {

    Serial.println("Capture center with z first");

    return;
  }

  s16 p[2];

  if (!readBoth(p)) {

    Serial.println("Feedback failed");

    return;
  }

  // 모터 통신, 위치제어 모드 및 기준 위치 확인
  for (int i = 0; i < 2; i++) {

    if (st.Ping(ID[i]) != ID[i] ||
        st.readByte(ID[i], 33) != 0 ||
        abs(p[i] - centerPos[i]) > 3) {

      Serial.println("Arm rejected: check position mode, communication and return rings to captured center manually with torque OFF");

      return;
    }
  }

  // 현재 위치를 초기 목표 위치로 설정
  targetPos[0] = p[0];
  targetPos[1] = p[1];

  st.SyncWritePosEx(
    ID, 2, targetPos, Speed, ACC
  );

  // 두 모터의 토크 활성화
  for (int i = 0; i < 2; i++) {

    if (st.EnableTorque(ID[i], 1) != 1) {

      Serial.println("Torque enable failed; support rings and switch off power if needed");

      return;
    }
  }

  st.SyncWritePosEx(
    ID, 2, targetPos, Speed, ACC
  );

  armed = true;

  lastMove = millis();

  Serial.println("ARMED: manual jog only");
}

// ==============================
// Manual motor control
// ==============================

void moveCommand(char c) {

  if (!armed) {

    Serial.println("Arm with g first");

    return;
  }

  // 이전 회전 명령 이후 최소 1초 대기
  if (millis() - lastMove < 1000) {

    Serial.println("Wait for motion to settle");

    return;
  }

  s16 p[2];

  if (!readBoth(p)) {

    holdStop();

    return;
  }

  // 이전 목표 위치 도달 및 회전 범위 확인
  for (int i = 0; i < 2; i++) {

    if (abs(p[i] - targetPos[i]) > 5 ||
        abs(p[i] - centerPos[i]) > LIMIT) {

      Serial.println("Motion not settled or outside test window");

      holdStop();

      return;
    }
  }

  // ==============================
  // Motor target position
  // ==============================

  if (c == 'c') {

    // 두 모터의 기준 위치 복귀
    targetPos[0] = centerPos[0];
    targetPos[1] = centerPos[1];

  } else {

    // p, o: 모터 1
    // r, f: 모터 2
    int i = (c == 'p' || c == 'o') ? 0 : 1;

    // p, r: 엔코더 증가 방향
    // o, f: 엔코더 감소 방향
    int d = (c == 'p' || c == 'r') ? STEP : -STEP;

    // 초기 위치 기준 최대 회전 범위 제한
    targetPos[i] = constrain(
      (int)targetPos[i] + d,
      (int)centerPos[i] - LIMIT,
      (int)centerPos[i] + LIMIT
    );
  }

  // 어댑터 1개를 이용한 두 모터 동시 위치 명령
  st.SyncWritePosEx(
    ID, 2, targetPos, Speed, ACC
  );

  lastMove = millis();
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

    Serial.println("MPU6050 error");

    return;
  }

  // ==============================
  // Sensor calibration
  // ==============================

  Serial.println("Keep sensor STILL and support empty rings");

  delay(2000);

  mpu.calcOffsets();

  // ==============================
  // Motor communication check
  // ==============================

  for (int i = 0; i < 2; i++) {

    int ping = st.Ping(ID[i]);

    // Mode 0: 위치제어 모드
    int mode = st.readByte(ID[i], 33);

    Serial.printf(
      "ID%d Ping=%d Mode=%d\n",
      ID[i], ping, mode
    );

    if (ping != ID[i] || mode != 0) {

      Serial.println("Motor check failed; no motion commands enabled");

      return;
    }
  }

  ready = true;

  menu();
}

// ==============================
// Main loop
// ==============================

void loop() {

  if (!ready) {

    delay(100);

    return;
  }

  mpu.update();

  // ==============================
  // 1. Serial commands
  // ==============================

  if (Serial.available()) {

    char c = Serial.read();

    switch (c) {

      // 수평 기준 위치 및 센서 영점 저장
      case 'z':

        capture();

        break;

      // 수동 제어 시작
      case 'g':

        arm();

        break;

      // 모터 회전 및 기준 위치 복귀
      case 'p':
      case 'o':
      case 'r':
      case 'f':
      case 'c':

        moveCommand(c);

        break;

      // 제어 중지 및 현재 위치 유지
      case 's':

        if (armed)
          holdStop();

        break;

      // 모터 토크 해제
      case 't':

        armed = false;

        {
          int a = st.EnableTorque(ID[0], 0);
          int b = st.EnableTorque(ID[1], 0);

          Serial.printf(
            "Torque OFF replies: %d, %d (verify both)\n",
            a, b
          );
        }

        break;

      case 'h':

        menu();

        break;
    }
  }

  // ==============================
  // 2. Monitoring interval
  // ==============================

  if (millis() - lastPrint >= 200) {

    lastPrint = millis();

    // 영점 기준 Pitch 및 Roll 계산
    float pitch = mpu.getAngleY() - pitchZero;
    float roll = mpu.getAngleX() - rollZero;

    // 실제 모터 엔코더 위치 측정
    s16 p[2];

    bool ok = readBoth(p);

    // ==============================
    // 3. Safety check
    // ==============================

    // 통신 오류, 센서 오류 및 회전 범위 초과 확인
    if (armed &&
        (!ok ||
         !isfinite(pitch) ||
         !isfinite(roll) ||
         abs(p[0] - centerPos[0]) > LIMIT ||
         abs(p[1] - centerPos[1]) > LIMIT)) {

      Serial.println("Feedback or travel fault");

      holdStop();

      return;
    }

    // ==============================
    // 4. Sensor monitoring
    // ==============================

    Serial.printf(
      "Pitch:%.2f Roll:%.2f",
      pitch, roll
    );

    // ==============================
    // 5. Motor monitoring
    // ==============================

    if (ok) {

      Serial.printf(
        " ID1:%d ID2:%d",
        p[0], p[1]
      );

      if (captured) {

        // 기준 위치 대비 실제 모터 회전각 및 목표 위치
        Serial.printf(
          " M1_deg:%.2f M2_deg:%.2f T1:%d T2:%d",
          (p[0] - centerPos[0]) / COUNT_PER_DEG,
          (p[1] - centerPos[1]) / COUNT_PER_DEG,
          targetPos[0],
          targetPos[1]
        );
      }

    } else {

      Serial.print(" Feedback_ERROR");
    }

    Serial.printf(
      " State:%s\n",
      armed ? "ARMED" : "DISARMED"
    );
  }
}