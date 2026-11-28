
#include <Wire.h>
#include <MPU6050_light.h>

MPU6050 mpu(Wire);

const float MAX_ANGLE = 30.0;
const float DEADBAND = 0.5;
const float ALPHA = 0.2;

float pitchZero = 0;
float rollZero = 0;

float filteredPitch = 0;
float filteredRoll = 0;

unsigned long lastPrint = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  if (mpu.begin() != 0) {
    Serial.println("MPU6050 Error!");
    while (true) delay(1000);
  }

  // 센서를 움직이지 않고 보정
  delay(1000);
  mpu.calcOffsets();

  // 센서를 수평으로 유지하고 영점 설정
  Serial.println("Keep sensor LEVEL!");
  delay(2000);

  // 각도 추정값 안정화
  unsigned long start = millis();
  while (millis() - start < 2000) {
    mpu.update();
    delay(2);
  }

  pitchZero = mpu.getAngleY();
  rollZero = mpu.getAngleX();

  Serial.println("Calibration Complete!");
}

void loop() {
  mpu.update();

  // 20ms마다 필터 및 보정각 갱신
  static unsigned long lastControl = 0;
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

  // 4. 보정각 계산
  float correctionPitch = constrain(
    -errorPitch, -MAX_ANGLE, MAX_ANGLE
  );

  float correctionRoll = constrain(
    -errorRoll, -MAX_ANGLE, MAX_ANGLE
  );

  // 5. 출력
  if (millis() - lastPrint >= 100) {
    Serial.print("Pitch:");
    Serial.print(filteredPitch, 2);

    Serial.print("\tRoll:");
    Serial.print(filteredRoll, 2);

    Serial.print("\tPitch_Correction:");
    Serial.print(correctionPitch, 2);

    Serial.print("\tRoll_Correction:");
    Serial.println(correctionRoll, 2);

    lastPrint = millis();
  }
}
