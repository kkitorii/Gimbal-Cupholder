#include <Arduino.h>
#include <SCServo.h>

SMS_STS st;

byte ID[2] = {1, 2};

s16 centerPos[2] = {-1, -1};
s16 targetPos[2];

u16 Speed[2] = {500, 500};
byte ACC[2] = {20, 20};

bool initialized = false;

void printPositions() {

  Serial.print("Motor 1 position: ");
  Serial.println(st.ReadPos(1));

  delay(100);

  Serial.print("Motor 2 position: ");
  Serial.println(st.ReadPos(2));
}

void setup() {

  Serial.begin(115200);
  Serial2.begin(1000000, SERIAL_8N1, 16, 17);

  st.pSerial = &Serial2;

  delay(1000);

  Serial.println("===== DUAL MOTOR SYNC TEST =====");

  Serial.print("Ping ID 1: ");
  Serial.println(st.Ping(1));

  delay(100);

  Serial.print("Ping ID 2: ");
  Serial.println(st.Ping(2));

  delay(100);

  printPositions();

  Serial.println("g: Rotate both motors 180 degrees");
  Serial.println("r: Return both motors");
  Serial.println("p: Read both positions");
  Serial.println("s: Disable both torques");
}

void loop() {

  if (!Serial.available()) return;

  char cmd = Serial.read();

  if (cmd == 'g') {

    // Read both initial positions
    for (int i = 0; i < 2; i++) {

      centerPos[i] = st.ReadPos(ID[i]);

      if (centerPos[i] < 0 || centerPos[i] > 4095) {
        Serial.println("Position read failed");
        initialized = false;
        return;
      }

      if (centerPos[i] <= 2047) {
        targetPos[i] = centerPos[i] + 2048;
      } else {
        targetPos[i] = centerPos[i] - 2048;
      }

      delay(100);
    }

    // Enable both motor torques
    for (int i = 0; i < 2; i++) {

      int result = st.EnableTorque(ID[i], 1);

      Serial.print("Motor ");
      Serial.print(ID[i]);
      Serial.print(" torque result: ");
      Serial.println(result);

      if (result != 1) {
        initialized = false;
        Serial.println("Torque enable failed");
        return;
      }

      delay(100);
    }

    initialized = true;

    Serial.print("Motor 1 target: ");
    Serial.println(targetPos[0]);

    Serial.print("Motor 2 target: ");
    Serial.println(targetPos[1]);

    // Simultaneous position command
    st.SyncWritePosEx(
      ID, 2, targetPos, Speed, ACC
    );

    Serial.println("Both motors moving");

    delay(6000);

    Serial.println("===== AFTER ROTATION =====");
    printPositions();
  }

  else if (cmd == 'r') {

    if (!initialized) {
      Serial.println("No initial positions");
      return;
    }

    st.EnableTorque(1, 1);
    delay(100);

    st.EnableTorque(2, 1);
    delay(100);

    // Simultaneous return
    st.SyncWritePosEx(
      ID, 2, centerPos, Speed, ACC
    );

    Serial.println("Both motors returning");

    delay(6000);

    Serial.println("===== AFTER RETURN =====");
    printPositions();
  }

  else if (cmd == 'p') {
    printPositions();
  }

  else if (cmd == 's') {

    st.EnableTorque(1, 0);
    delay(100);

    st.EnableTorque(2, 0);

    Serial.println("Both torques disabled");
  }
}