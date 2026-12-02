#include <Arduino.h>
#include <SCServo.h>

SMS_STS st;

void setup() {
  Serial.begin(115200);
  Serial2.begin(1000000, SERIAL_8N1, 16, 17);
  st.pSerial = &Serial2;

  delay(1000);

  Serial.print("Ping ID 1: ");
  Serial.println(st.Ping(1));

  if (st.Ping(1) != 1) {
    Serial.println("Motor not found");
    return;
  }

  st.unLockEprom(1);
  delay(100);

  st.writeByte(1, SMS_STS_ID, 2);
  delay(100);

  st.LockEprom(2);
  delay(100);

  Serial.print("Ping ID 2: ");
  Serial.println(st.Ping(2));

  Serial.print("Ping ID 1: ");
  Serial.println(st.Ping(1));
}

void loop() {
}