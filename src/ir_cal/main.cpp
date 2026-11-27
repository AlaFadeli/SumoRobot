#include <Arduino.h>

// Calibration for a 3-pin (digital-out) IR reflectance module.
// The module only gives HIGH/LOW, but near the comparator threshold the
// output chatters. Counting samples turns that into a soft 0..100% value:
//   ~0%   = solidly detecting (strong reflection: white, or black too close)
//   ~100% = solidly NOT detecting (no reflection: matte black, or too far)
//   30-70% = sitting on the threshold -> adjust pot or standoff
//
// Output is LOW when the module detects an obstacle.

#define IR_PIN 1
#define WINDOW_MS 200

static float readDuty() {
  uint32_t high = 0, total = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < WINDOW_MS) {
    if (digitalRead(IR_PIN)) high++;
    total++;
  }
  if (total == 0) return 50.0f;
  return 100.0f * (float)high / (float)total;
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000) { delay(10); }
  pinMode(IR_PIN, INPUT_PULLUP);
  Serial.println("=== IR calibration (3-pin module, OUT=1) ===");
  Serial.println("Slide a WHITE card under the sensor, then matte BLACK.");
  Serial.println("Record the distance where duty jumps. Repeat per pot setting.");
}

void loop() {
  float d = readDuty();
  Serial.print("duty=");
  Serial.print(d, 1);
  Serial.print("%  ");

  if (d < 2.0f) {
    Serial.println("DETECTING (strong reflection: white, or target very close)");
  } else if (d > 98.0f) {
    Serial.println("NOT DETECTING (weak reflection: matte black, or too far)");
  } else {
    Serial.println("ON THRESHOLD (unstable - good spot for fine tuning)");
  }

  delay(150);
}
