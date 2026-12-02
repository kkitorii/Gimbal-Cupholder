#include <Arduino.h>
#include <SCServo.h>

SMS_STS st;

const int SPEED = 500;
const int ACC = 20;

int centerPos[3] = {-1, -1, -1};

void printPositions() {
  Serial.print("Motor 1 position: ");
  Serial.println(st.ReadPos(1));
  delay(100);

  Serial.print("Motor 2 position: ");
  Serial.println(st.ReadPos(2));
}

void rotateMotor(uint8_t id) {

  centerPos[id] = st.ReadPos(id);

  Serial.print("Motor ID: ");
  Serial.println(id);

  Serial.print("Initial position: ");
  Serial.println(centerPos[id]);

  if (centerPos[id] < 0 || centerPos[id] > 4095) {
    Serial.println("Position read failed");
    return;
  }

  int targetPos;

  if (centerPos[id] <= 2047) {
    targetPos = centerPos[id] + 2048;
  } else {
    targetPos = centerPos[id] - 2048;
  }

  Serial.print("Enable torque result: ");
  Serial.println(st.EnableTorque(id, 1));

  delay(100);

  Serial.print("Torque status: ");
  Serial.println(st.readByte(id, 40));

  Serial.print("Target position: ");
  Serial.println(targetPos);

  Serial.print("Write result: ");
  Serial.println(st.WritePosEx(
    id, targetPos, SPEED, ACC
  ));

  delay(6000);

  Serial.println("===== AFTER ROTATION =====");
  printPositions();
}

void returnMotor(uint8_t id) {

  if (centerPos[id] < 0 || centerPos[id] > 4095) {
    Serial.println("No initial position");
    return;
  }

  st.EnableTorque(id, 1);
  delay(100);

  st.WritePosEx(id, centerPos[id], SPEED, ACC);

  delay(6000);

  Serial.println("===== AFTER RETURN =====");
  printPositions();
}

void setup() {

  Serial.begin(115200);
  Serial2.begin(1000000, SERIAL_8N1, 16, 17);

  st.pSerial = &Serial2;

  delay(1000);

  Serial.println("===== TWO MOTOR TEST =====");

  Serial.print("Ping ID 1: ");
  Serial.println(st.Ping(1));

  delay(100);

  Serial.print("Ping ID 2: ");
  Serial.println(st.Ping(2));

  delay(100);

  printPositions();

  Serial.println("1: Rotate motor 1");
  Serial.println("2: Rotate motor 2");
  Serial.println("3: Return motor 1");
  Serial.println("4: Return motor 2");
  Serial.println("p: Read both positions");
  Serial.println("s: Disable both torques");
}

void loop() {

  if (!Serial.available()) return;

  char cmd = Serial.read();

  switch (cmd) {

    case '1':
      rotateMotor(1);
      break;

    case '2':
      rotateMotor(2);
      break;

    case '3':
      returnMotor(1);
      break;

    case '4':
      returnMotor(2);
      break;

    case 'p':
      printPositions();
      break;

    case 's':
      st.EnableTorque(1, 0);
      delay(100);
      st.EnableTorque(2, 0);
      Serial.println("Both torques disabled");
      break;
  }
}