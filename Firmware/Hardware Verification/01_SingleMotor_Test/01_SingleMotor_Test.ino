#include <Arduino.h>
#include <SCServo.h>

SMS_STS st;

const uint8_t MOTOR_ID = 1;
const int SPEED = 500;
const int ACC = 20;

int centerPos = -1;
int targetPos = -1;

void setup() {
  Serial.begin(115200);
  Serial2.begin(1000000, SERIAL_8N1, 16, 17);

  st.pSerial = &Serial2;

  delay(1000);

  Serial.println("===== ST3215 MOTOR TEST =====");

  Serial.print("Ping: ");
  Serial.println(st.Ping(MOTOR_ID));

  delay(100);

  Serial.print("Mode: ");
  Serial.println(st.readByte(MOTOR_ID, 33));

  delay(100);

  Serial.print("Voltage: ");
  Serial.println(st.ReadVoltage(MOTOR_ID) / 10.0);

  delay(100);

  Serial.print("Temperature: ");
  Serial.println(st.ReadTemper(MOTOR_ID));

  Serial.println("g: Rotate 180 degrees");
  Serial.println("r: Return");
  Serial.println("s: Disable torque");
}

void loop() {

  if (!Serial.available()) return;

  char cmd = Serial.read();

  if (cmd == 'g') {

    centerPos = st.ReadPos(MOTOR_ID);

    Serial.print("Initial position: ");
    Serial.println(centerPos);

    if (centerPos < 0 || centerPos > 4095) {
      Serial.println("Position read failed");
      return;
    }

    // Calculate 180-degree target
    if (centerPos <= 2047) {
      targetPos = centerPos + 2048;
    } else {
      targetPos = centerPos - 2048;
    }

    // Enable motor torque
    int torqueResult = st.EnableTorque(MOTOR_ID, 1);

    Serial.print("Enable torque result: ");
    Serial.println(torqueResult);

    delay(100);

    Serial.print("Torque status: ");
    Serial.println(st.readByte(MOTOR_ID, 40));

    // Send position command
    int writeResult = st.WritePosEx(
      MOTOR_ID,
      targetPos,
      SPEED,
      ACC
    );

    Serial.print("Target position: ");
    Serial.println(targetPos);

    Serial.print("Write result: ");
    Serial.println(writeResult);

    delay(6000);

    Serial.print("Actual position: ");
    Serial.println(st.ReadPos(MOTOR_ID));
  }

  else if (cmd == 'r') {

    if (centerPos < 0 || centerPos > 4095) {
      Serial.println("No initial position");
      return;
    }

    st.EnableTorque(MOTOR_ID, 1);

    delay(100);

    st.WritePosEx(
      MOTOR_ID,
      centerPos,
      SPEED,
      ACC
    );

    delay(6000);

    Serial.print("Returned position: ");
    Serial.println(st.ReadPos(MOTOR_ID));
  }

  else if (cmd == 's') {

    st.EnableTorque(MOTOR_ID, 0);

    Serial.println("Torque disabled");
  }
}