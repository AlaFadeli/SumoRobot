#include <Arduino.h>

// Fast black/white classifier for a 3-pin (digital-out) IR module.
//
// Works on reflected IR, not colour:
//   WHITE -> strong reflection -> output LOW  -> WHITE
//   BLACK -> weak reflection   -> output HIGH -> BLACK
//
// Calibrate the pot and standoff with the ir_cal environment first.
// Requires a fixed standoff and matte targets. Mid-reflectance objects
// (skin, grey cardboard, glossy surfaces) are NOT distinguishable from
// either state by this sensor - it only sees "bright" vs "dark".
//
// Timing: 5 samples over ~1 ms per majority vote, 3 agreeing votes to
// accept a change -> verdict settles in ~3 ms.

#define IR_PIN 1
#define SAMPLES 5          // reads per majority vote
#define SAMPLE_GAP_US 200  // 5 x 200 us = 1 ms per vote
#define CONFIRM 3          // consecutive agreeing votes before changing state

static bool last = false;   // false = BLACK, true = WHITE
static bool known = false;

// Number of LOW (= detecting = white) reads out of SAMPLES.
static int readLowCount() {
  int low = 0;
  for (int i = 0; i < SAMPLES; i++) {
    if (digitalRead(IR_PIN) == LOW) low++;
    delayMicroseconds(SAMPLE_GAP_US);
  }
  return low;
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000) { delay(10); }
  pinMode(IR_PIN, INPUT_PULLUP);
  Serial.println("=== IR BLACK/WHITE fast (OUT=1, standoff 8-10 mm, matte targets) ===");
}

void loop() {
  int low = readLowCount();
  bool white = (low * 2 > SAMPLES);   // majority of 5 -> 3 or more LOW

  if (!known) {
    known = true;
    last = white;
    Serial.print(white ? "WHITE" : "BLACK");
    Serial.print("  (low ");
    Serial.print(low);
    Serial.println("/5)");
    return;
  }

  if (white != last) {
    // Confirm with the next votes so a single noisy window cannot flip it.
    int agree = 1;
    int agreeLow = low;
    for (int i = 1; i < CONFIRM; i++) {
      int l = readLowCount();
      if ((l * 2 > SAMPLES) != white) break;
      agreeLow = l;
      agree++;
    }
    if (agree >= CONFIRM) {
      last = white;
      Serial.print(white ? "WHITE" : "BLACK");
      Serial.print("  (low ");
      Serial.print(agreeLow);
      Serial.println("/5)");
      return;
    }
  }

  // Heartbeat once per second: proves it is alive and shows the raw count.
  static unsigned long lastBeat = 0;
  if (millis() - lastBeat > 1000) {
    lastBeat = millis();
    Serial.print("low=");
    Serial.print(low);
    Serial.print("/5  -> ");
    Serial.println(last ? "WHITE" : "BLACK");
  }
}
