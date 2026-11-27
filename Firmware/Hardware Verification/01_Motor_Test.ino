
#include <SCServo.h>

SMS_STS st;

int centerPos;
int targetPos;

void setup() {
  Serial.begin(115200);

  Serial2.begin(1000000, SERIAL_8N1, 16, 17);
  st.pSerial = &Serial2;

  delay(1000);

  // Wait for motor connection
  while (st.Ping(1) == -1) {
    Serial.println("Motor not connected");
    delay(1000);
  }

  centerPos = st.ReadPos(1);

  if (centerPos < 0 || centerPos > 4095) {
    Serial.println("Position read failed");
    while (true) {
      delay(1000);
    }
  }

  targetPos = centerPos <= 3924
              ? centerPos + 171
              : centerPos - 171;

  Serial.println("Motor connected!");
  st.EnableTorque(1, 1);
}

void loop() {
  st.WritePosEx(1, targetPos, 300, 20);
  Serial.println("Moving 15 degrees");
  delay(2000);

  st.WritePosEx(1, centerPos, 300, 20);
  Serial.println("Returning");
  delay(2000);
}
