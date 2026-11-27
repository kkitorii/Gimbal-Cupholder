
#include <Wire.h>
#include <MPU6050_light.h>

MPU6050 mpu(Wire);

unsigned long lastPrint = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  // MPU6050 연결 확인
  byte status = mpu.begin();

  if (status != 0) {
    Serial.println("MPU6050 Error!");
    while (true) {
      delay(1000);
    }
  }

  // 초기 센서 보정
  Serial.println("Keep sensor still!");
  delay(1000);
  mpu.calcOffsets();

  Serial.println("MPU6050 Ready!");
}

void loop() {

  // 센서값 갱신
  mpu.update();

  // 실제 기울기 측정
  float pitch = mpu.getAngleY();
  float roll  = mpu.getAngleX();

  // 0.1초마다 출력
  if (millis() - lastPrint >= 100) {

    Serial.print("Pitch:");
    Serial.print(pitch, 2);

    Serial.print("\tRoll:");
    Serial.println(roll, 2);

    lastPrint = millis();
  }
}
