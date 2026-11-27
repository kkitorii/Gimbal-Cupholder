
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("ESP32 Start!");
}

void loop() {
  Serial.println("ESP32 Connected!");
  delay(1000);
}
