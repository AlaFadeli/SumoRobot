#include <Arduino.h>

#define PIN_A 5
#define PIN_B 16
#define SAMPLES 40

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000) { delay(10); }
  pinMode(PIN_A, OUTPUT);
  pinMode(PIN_B, INPUT_PULLDOWN);
  Serial.println("=== WIRE TESTER: one wire between GPIO 5 and GPIO 16 ===");
}

void loop() {
  int okHigh = 0, okLow = 0;
  for (int i = 0; i < SAMPLES; i++) {
    digitalWrite(PIN_A, HIGH); delay(12);
    if (digitalRead(PIN_B) == 1) okHigh++;
    digitalWrite(PIN_A, LOW);  delay(12);
    if (digitalRead(PIN_B) == 0) okLow++;
  }
  Serial.print("high ok: "); Serial.print(okHigh);
  Serial.print("/40  low ok: "); Serial.print(okLow);
  if (okHigh == SAMPLES && okLow == SAMPLES) Serial.println("  -> PASS");
  else if (okHigh == 0)                      Serial.println("  -> FAIL (no connection)");
  else                                       Serial.println("  -> INTERMITTENT (discard wire)");
}
