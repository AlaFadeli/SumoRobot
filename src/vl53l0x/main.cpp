#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>

// Bench test for BOTH front laser rangefinders at once.
//
// Two VL53L0X on one I2C bus: both power up answering 0x29, so they cannot be
// used together until each is moved to its own address. XSHUT does that: hold
// both in reset, release one and move it to 0x30, then release the other and
// move it to 0x31. Same scheme the RoboKO firmware uses.
//
// RoboKO harness: SDA 8, SCL 9, left XSHUT 16, right XSHUT 17.
// Addresses: left 0x30, right 0x31 (as in config.h).

#define SDA_PIN 8
#define SCL_PIN 9
#define XSHUT_L 16
#define XSHUT_R 17

#define ADDR_L 0x30
#define ADDR_R 0x31

VL53L0X sensor_l;
VL53L0X sensor_r;

static bool release(VL53L0X& sensor, uint8_t xshut, uint8_t address,
                    const char* name) {
  digitalWrite(xshut, HIGH);
  delay(20);  // let the module boot and answer at 0x29

  sensor.setTimeout(500);
  if (!sensor.init()) {
    Serial.print("  ");
    Serial.print(name);
    Serial.println(": init failed");
    return false;
  }
  sensor.setAddress(address);
  sensor.startContinuous();
  Serial.print("  ");
  Serial.print(name);
  Serial.print(": ok at 0x");
  Serial.println(address, HEX);
  return true;
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000) { delay(10); }

  // Both in reset, so neither sits on 0x29 while the other is configured.
  pinMode(XSHUT_L, OUTPUT);
  pinMode(XSHUT_R, OUTPUT);
  digitalWrite(XSHUT_L, LOW);
  digitalWrite(XSHUT_R, LOW);
  delay(10);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  Serial.println("=== VL53L0X test: two modules (SDA=8, SCL=9) ===");

  const bool ok_l = release(sensor_l, XSHUT_L, ADDR_L, "left ");
  const bool ok_r = release(sensor_r, XSHUT_R, ADDR_R, "right");

  if (!ok_l || !ok_r) {
    Serial.println("  one module missing: check SDA/SCL, 3V3, GND and XSHUT");
  }
  Serial.println("reading left and right every 200 ms...");
}

void loop() {
  static uint32_t last = 0;
  const uint32_t now = millis();
  if (now - last < 200) return;
  last = now;

  const uint16_t l = sensor_l.readRangeContinuousMillimeters();
  const uint16_t r = sensor_r.readRangeContinuousMillimeters();

  Serial.print("L=");
  if (sensor_l.timeoutOccurred()) Serial.print("TIMEOUT");
  else Serial.print(l);
  Serial.print(" mm   R=");
  if (sensor_r.timeoutOccurred()) Serial.print("TIMEOUT");
  else Serial.print(r);
  Serial.println(" mm");
}
