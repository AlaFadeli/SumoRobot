#include <Arduino.h>

// Bench test for one ultrasonic module.
//
// WIRING WARNING: a HC-SR04 drives ECHO to VCC. Powered from 5 V that is a 5 V
// signal on a 3.3 V GPIO and it will damage the pin. Either power the module
// from 3V3 and accept its reduced range, use a 3.3 V part (RCWL-1601,
// JSN-SR04T-3.3V), or divide ECHO down (1k series, 2k to GND) before the pin.
//
// TRIG/ECHO use the left flank pins of the RoboKO harness. ECHO must pass the
// 1k/2k divider: the module is powered from 5 V.
#define TRIG_PIN 11
#define ECHO_PIN 12

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000) { delay(10); }
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT_PULLDOWN);
  digitalWrite(TRIG_PIN, LOW);
  Serial.println("=== ultrasonic test (TRIG=11, ECHO=12) ===");
}

void loop() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long d = pulseIn(ECHO_PIN, HIGH, 30000UL);
  Serial.print("duration="); Serial.print(d); Serial.print(" us");
  if (d == 0) Serial.println("  -> NO ECHO");
  else { Serial.print("  -> "); Serial.print(d / 58.0, 1); Serial.println(" cm"); }
  delay(500);
}
