#include <Arduino.h>

#define IR_PIN 1

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000) { delay(10); }
  pinMode(IR_PIN, INPUT_PULLUP);
  Serial.println("=== IR obstacle test (OUT=1) ===");
}

void loop() {
  Serial.println(digitalRead(IR_PIN) == LOW ? "OBSTACLE detected" : "Clear");
  delay(300);
}
