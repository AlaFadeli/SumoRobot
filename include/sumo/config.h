// Central physical and hardware configuration.
//
// This is the only place physical numbers may appear. Every value carries a
// Provenance so measured facts are never confused with guesses.
//
// Reference: chassis_option3i_light.step
//   X 197.5 mm, Y 194.2 mm, Z 1.5..75 mm
//   frontmost Y = -94.2, rearmost Y = +100

#pragma once

#include <cstddef>
#include <cstdint>

#include "types.h"

namespace sumo {

constexpr uint8_t kMaxSensors = 12;
constexpr uint8_t kMaxUltrasonic = 4;
constexpr uint8_t kMaxToF = 4;

enum class SensorRole : uint8_t {
  EDGE,      // dohyo boundary (white ring) - safety critical
  OPPONENT   // opponent presence / direction
};

enum class SensorType : uint8_t {
  DIGITAL_REFLECTANCE,  // 3-pin IR module, comparator output (what we have)
  DIGITAL_PROXIMITY,
  ANALOG_REFLECTANCE   // e.g. TCRT5000 with AOUT; threshold applies
};

enum class Polarity : uint8_t {
  ACTIVE_LOW,   // output LOW while the target is detected
  ACTIVE_HIGH
};

struct SensorConfig {
  const char* id = "";
  SensorRole role = SensorRole::EDGE;
  SensorType type = SensorType::DIGITAL_REFLECTANCE;

  Vec2 position_mm;              // chassis frame, +X left, -Y forward
  float orientation_deg = 0.0f;  // 0 = facing forward (-Y), + = toward left

  uint8_t gpio = 0;

  // Calibrated detection polarity. Never assume it: measure it.
  Polarity polarity = Polarity::ACTIVE_LOW;

  // Analog threshold (0..4095 on an ESP32-S3 ADC). Ignored by digital sensors.
  int threshold = 0;

  bool present = true;
  Provenance position_provenance = Provenance::ESTIMATED;
  Provenance polarity_provenance = Provenance::UNVERIFIED;
};

struct BatteryConfig {
  float nominal_v = 0.0f;      // UNVERIFIED until the pack is chosen
  float cutoff_v = 0.0f;
  uint16_t capacity_mah = 0;
  Provenance provenance = Provenance::UNVERIFIED;
};

struct MotorDriverConfig {
  const char* model = "none";
  uint8_t pwm_bits = 8;
  uint32_t pwm_hz = 20000;  // above hearing, below the BTS7960 switching limit

  // TB6612FNG-style: one PWM + two direction pins per side, one standby.
  uint8_t stby_gpio = 0xFF;
  uint8_t pwma_gpio = 0xFF;  // left
  uint8_t ain1_gpio = 0xFF;
  uint8_t ain2_gpio = 0xFF;
  uint8_t pwmb_gpio = 0xFF;  // right
  uint8_t bin1_gpio = 0xFF;
  uint8_t bin2_gpio = 0xFF;

  // BTS7960-style: one high-current module per side, each with LPWM/RPWM and
  // an enable that may be hard-wired to 3V3 (then leave the pin at 0xFF).
  uint8_t left_lpwm_gpio = 0xFF;
  uint8_t left_rpwm_gpio = 0xFF;
  uint8_t left_en_gpio = 0xFF;
  uint8_t right_lpwm_gpio = 0xFF;
  uint8_t right_rpwm_gpio = 0xFF;
  uint8_t right_en_gpio = 0xFF;

  // Optional current-sense outputs (R_IS / L_IS). Analog, not used yet; a
  // stall or a shove on the pusher shows up here before the encoders (none).
  uint8_t left_is_adc = 0xFF;
  uint8_t right_is_adc = 0xFF;

  // Measured deadband: the smallest duty that actually turns the wheel.
  uint8_t deadband_duty = 0;
  // Maximum change of the normalised command per second (current limiting).
  float slew_per_s = 8.0f;

  bool present = false;
  Provenance provenance = Provenance::UNVERIFIED;
};

struct RobotConfig {
  // ---- chassis, measured from the CAD model -------------------------------
  float width_mm = 197.5f;
  float length_mm = 194.2f;
  float min_z_mm = 1.5f;
  float max_z_mm = 75.0f;
  float nose_y_mm = -94.2f;
  float rear_y_mm = 100.0f;

  // ---- drive --------------------------------------------------------------
  // Longitudinal / vertical position of the motor shaft centre. The axle runs
  // along X, so both wheels turn about the same transverse line.
  float motor_axle_y_mm = -30.0f;
  float motor_axle_z_mm = 6.5f;
  float motor_track_width_mm = 160.0f;  // wheel contact centreline distance
  float wheel_diameter_mm = 0.0f;       // must be measured

  int8_t left_motor_direction = +1;   // flip to -1 if the motor runs backwards
  int8_t right_motor_direction = +1;

  Provenance axle_provenance = Provenance::UNVERIFIED;
  Provenance track_provenance = Provenance::ESTIMATED;
  Provenance wheel_provenance = Provenance::UNVERIFIED;
  Provenance direction_provenance = Provenance::UNVERIFIED;

  // ---- speed limits, normalised -----------------------------------------
  float max_speed = 0.85f;
  float search_speed = 0.45f;
  float escape_speed = 0.70f;

  // ---- electronics ------------------------------------------------------
  BatteryConfig battery;
  MotorDriverConfig driver;

  // ---- sensors -----------------------------------------------------------
  uint8_t sensor_confirm_reads = 3;  // consecutive equal reads to accept
  SensorConfig sensors[kMaxSensors];
  uint8_t sensor_count = 0;

  // ---- ranging (opponent only) ------------------------------------------
  // HC-SR04-style ultrasonic modules. ECHO must be divided down at 5 V.
  struct UltrasonicConfig {
    const char* id = "";
    Vec2 position_mm;
    float orientation_deg = 0.0f;  // 0 = forward, +90 = left, -90 = right
    uint8_t trig_gpio = 0xFF;
    uint8_t echo_gpio = 0xFF;
    uint16_t min_range_mm = 20;
    uint16_t max_range_mm = 600;
    bool present = false;
    Provenance provenance = Provenance::UNVERIFIED;
  } ultrasonic[kMaxSensors];
  uint8_t ultrasonic_count = 0;

  // ---- I2C time-of-flight rangefinders (VL53L0X) -----------------------
  // Two on one bus need separate addresses, achieved by sequencing XSHUT pins.
  struct ToFConfig {
    const char* id = "";
    Vec2 position_mm;
    float orientation_deg = 0.0f;  // 0 = forward (-Y), + = left, - = right
    uint8_t i2c_address = 0x29;
    uint8_t xshut_gpio = 0xFF;     // 0xFF = not controllable from software
    uint16_t min_range_mm = 30;
    uint16_t max_range_mm = 1200;
    bool present = false;
    Provenance provenance = Provenance::UNVERIFIED;
  } tof[kMaxToF];
  uint8_t tof_count = 0;

  // ---- I²C bus pins ----------------------------------------------------
  int8_t i2c_sda_gpio = 21;
  int8_t i2c_scl_gpio = 47;

  // ---- operator interface (RoboKO) -------------------------------------
  // START is a momentary button to GND. The RGB LED is a single WS2812 on the
  // DevKitC-1; -1 means the board has none.
  uint8_t start_button_gpio = 0xFF;
  int16_t status_led_gpio = -1;

  // 3-switch DIP. A switch that is ON closes its pin to GND; OFF leaves the
  // pin on its pull-up. 0xFF = not fitted.
  uint8_t dip_gpio[3] = {39, 40, 41};

  // ---- derived ---------------------------------------------------------
  float noseToAxleMm() const { return motor_axle_y_mm - nose_y_mm; }

  float distanceFromNoseMm(float y_mm) const { return y_mm - nose_y_mm; }

  float trackWidthM() const { return motor_track_width_mm * 0.001f; }

  float frontOverhangMm() const { return motor_axle_y_mm - nose_y_mm; }

  float rearOverhangMm() const { return rear_y_mm - motor_axle_y_mm; }

  bool axleBehindMidpoint() const { return motor_axle_y_mm > 0.5f * (nose_y_mm + rear_y_mm); }

  const SensorConfig* find(const char* id) const {
    for (uint8_t i = 0; i < sensor_count && i < kMaxSensors; ++i) {
      const char* a = sensors[i].id;
      const char* b = id;
      while (*a && *a == *b) { ++a; ++b; }
      if (*a == '\0' && *b == '\0') return &sensors[i];
    }
    return nullptr;
  }

  bool validate(const char** err) const {
    if (sensor_count > kMaxSensors) { if (err) *err = "too many sensors"; return false; }
    if (!(nose_y_mm < 0.0f)) { if (err) *err = "nose must be at negative Y"; return false; }
    if (!(rear_y_mm > 0.0f)) { if (err) *err = "rear must be at positive Y"; return false; }
    if (!(motor_axle_y_mm > nose_y_mm)) { if (err) *err = "axle must be behind the nose"; return false; }
    if (motor_track_width_mm <= 0.0f) { if (err) *err = "track width must be positive"; return false; }
    if (sensor_confirm_reads == 0) { if (err) *err = "confirm reads must be >= 1"; return false; }
    for (uint8_t i = 0; i < sensor_count; ++i) {
      if (sensors[i].role == SensorRole::EDGE &&
          sensors[i].polarity_provenance == Provenance::UNVERIFIED) {
        if (err) *err = "edge sensor polarity is unverified";
        return false;
      }
    }
    return true;
  }
};

// Which opponent sensors are physically installed. Overridden by -DSUMO_EDGE_SENSORS
// (1 = bench/single, 3 = full three-module) and -DSUMO_SIDE_ULTRASONIC (0 = off,
// 2 = two HC-SR04 side-flank), -DSUMO_FRONT_TOF (0 = off, 2 = two VL53L0X).
//
// The default build: three edge IR modules + two front VL53L0X ToF pair.
#ifndef SUMO_USE_REAL_MOTORS
#define SUMO_USE_REAL_MOTORS 0
#endif
#ifndef SUMO_SIDE_ULTRASONIC
#define SUMO_SIDE_ULTRASONIC 0
#endif
#ifndef SUMO_FRONT_TOF
#define SUMO_FRONT_TOF 2
#endif

// Auto-start. In MINI-GAME mode the robot no longer waits for START: after
// AUTOSTART_DELAY_MS from power-up the match begins by itself. That delay IS
// the rule's stand-still, so the wheels stay off until it has run out. A START
// press during the delay begins the match at once. TEST mode (DIP 7) still
// waits for START, and never auto-starts.
//
// -DSUMO_AUTOSTART=0 restores the old behaviour: always wait for START.
#ifndef SUMO_AUTOSTART
#define SUMO_AUTOSTART 1
#endif
#ifndef AUTOSTART_DELAY_MS
#define AUTOSTART_DELAY_MS 5000
#endif

// Ranging sensors, shared by every build. `present` mirrors the -D flags so the
// perception layer only ever fuses sensors the build actually declares.
//
// Every pin and position here is a placeholder with ESTIMATED provenance: the
// modules are not fitted yet, and the Arduino glue refuses to instantiate a
// present sensor whose pins are still 0xFF.
inline void configureRanging(RobotConfig& c) {
  // ---- side ultrasonic: two HC-SR04 on the flanks, facing outward --------
  c.ultrasonic_count = SUMO_SIDE_ULTRASONIC;
  {
    c.ultrasonic[0].id = "us_left";
    c.ultrasonic[0].position_mm = Vec2{+95.0f, -20.0f};
    c.ultrasonic[0].orientation_deg = +90.0f;
    c.ultrasonic[0].trig_gpio = 11;
    c.ultrasonic[0].echo_gpio = 12;  // through a 1k/2k divider
    c.ultrasonic[0].present = (SUMO_SIDE_ULTRASONIC >= 1);
    c.ultrasonic[0].provenance = Provenance::ESTIMATED;

    c.ultrasonic[1].id = "us_right";
    c.ultrasonic[1].position_mm = Vec2{-95.0f, -20.0f};
    c.ultrasonic[1].orientation_deg = -90.0f;
    c.ultrasonic[1].trig_gpio = 13;
    c.ultrasonic[1].echo_gpio = 14;  // through a 1k/2k divider
    c.ultrasonic[1].present = (SUMO_SIDE_ULTRASONIC >= 2);
    c.ultrasonic[1].provenance = Provenance::ESTIMATED;
  }

  // ---- front ToF: two VL53L0X, 88 mm behind the nose, splayed ±18° ------
  // Both power up at 0x29; XSHUT sequencing moves them to 0x30 and 0x31.
  c.tof_count = SUMO_FRONT_TOF;
  {
    c.tof[0].id = "tof_left";
    c.tof[0].position_mm = Vec2{+40.0f, -88.0f};
    c.tof[0].orientation_deg = +18.0f;
    c.tof[0].i2c_address = 0x30;
    c.tof[0].xshut_gpio = 16;
    c.tof[0].min_range_mm = 30;
    c.tof[0].max_range_mm = 1200;
    c.tof[0].present = (SUMO_FRONT_TOF >= 1);
    c.tof[0].provenance = Provenance::ESTIMATED;

    c.tof[1].id = "tof_right";
    c.tof[1].position_mm = Vec2{-40.0f, -88.0f};
    c.tof[1].orientation_deg = -18.0f;
    c.tof[1].i2c_address = 0x31;
    c.tof[1].xshut_gpio = 17;
    c.tof[1].min_range_mm = 30;
    c.tof[1].max_range_mm = 1200;
    c.tof[1].present = (SUMO_FRONT_TOF >= 2);
    c.tof[1].provenance = Provenance::ESTIMATED;
  }

  // ---- I²C bus, measured on the wired harness ---------------------------
  c.i2c_sda_gpio = 8;
  c.i2c_scl_gpio = 9;

  // ---- operator interface ------------------------------------------------
  c.start_button_gpio = 21;  // momentary to GND
  c.dip_gpio[0] = 39;        // 3-switch DIP, each ON closes to GND
  c.dip_gpio[1] = 40;
  c.dip_gpio[2] = 41;
  c.status_led_gpio = 48;    // WS2812 data on the DevKitC-1

  // ---- drive electronics -------------------------------------------------
  // Two BTS7960 modules, one per side. This is the RoboKO reference wiring:
  //   left  RPWM 4 / LPWM 5      right RPWM 6 / LPWM 7      shared EN 15
  // A positive command drives RPWM, exactly as the reference sketch does.
  // It stays UNVERIFIED until the bench sketch or TEST mode has spun the
  // wheels; `present` follows the build flag so a real build really drives.
  c.driver.model = "BTS7960";
  c.driver.pwm_bits = 8;
  c.driver.pwm_hz = 20000;
  c.driver.left_rpwm_gpio = 4;
  c.driver.left_lpwm_gpio = 5;
  c.driver.left_en_gpio = 15;
  c.driver.right_rpwm_gpio = 6;
  c.driver.right_lpwm_gpio = 7;
  c.driver.right_en_gpio = 15;  // both modules share one enable
  c.driver.deadband_duty = 0;   // measure with the bench sketch
  c.driver.slew_per_s = 8.0f;
  c.driver.present = (SUMO_USE_REAL_MOTORS != 0);
  c.driver.provenance = Provenance::UNVERIFIED;

  // Battery left uninitialised — the user chooses the pack.
  c.battery.nominal_v = 0.0f;
  c.battery.provenance = Provenance::UNVERIFIED;
}

// The target build: two front edge sensors and one rear.
inline RobotConfig targetConfig() {
  RobotConfig c;
  configureRanging(c);

  // Edge sensors. Polarity ACTIVE_LOW was measured on this hardware: a white
  // card drove the module output LOW, a black tyre drove it HIGH.
  c.sensor_count = 3;

  c.sensors[0].id = "edge_fl";
  c.sensors[0].role = SensorRole::EDGE;
  c.sensors[0].type = SensorType::DIGITAL_REFLECTANCE;
  c.sensors[0].position_mm = Vec2{+60.0f, -74.2f};  // 20 mm behind the nose
  c.sensors[0].orientation_deg = 0.0f;
  c.sensors[0].gpio = 1;
  c.sensors[0].polarity = Polarity::ACTIVE_LOW;
  c.sensors[0].position_provenance = Provenance::ESTIMATED;
  c.sensors[0].polarity_provenance = Provenance::MEASURED_HARDWARE;

  c.sensors[1].id = "edge_fr";
  c.sensors[1].role = SensorRole::EDGE;
  c.sensors[1].type = SensorType::DIGITAL_REFLECTANCE;
  c.sensors[1].position_mm = Vec2{-60.0f, -74.2f};
  c.sensors[1].orientation_deg = 0.0f;
  c.sensors[1].gpio = 2;
  c.sensors[1].polarity = Polarity::ACTIVE_LOW;
  c.sensors[1].position_provenance = Provenance::ESTIMATED;
  c.sensors[1].polarity_provenance = Provenance::MEASURED_HARDWARE;

  c.sensors[2].id = "edge_rear";
  c.sensors[2].role = SensorRole::EDGE;
  c.sensors[2].type = SensorType::DIGITAL_REFLECTANCE;
  c.sensors[2].position_mm = Vec2{0.0f, +88.0f};  // 12 mm in from the rear edge
  c.sensors[2].orientation_deg = 180.0f;
  c.sensors[2].gpio = 10;
  c.sensors[2].polarity = Polarity::ACTIVE_LOW;
  c.sensors[2].position_provenance = Provenance::ESTIMATED;
  c.sensors[2].polarity_provenance = Provenance::MEASURED_HARDWARE;

  return c;
}

// The bench build: exactly one IR module, the one that is actually wired: the
// front-left module on GPIO 1 at (+60, -74.2).
//
// Only the front-left edge is covered. The two other positions of the target
// build are absent rather than silently unwatched, so the perception layer
// cannot claim coverage the hardware does not have.
//
// The declared position sets the escape direction: a front-left sensor turns
// the escape into BACK_RIGHT. Move it back to (0, -74.2) for a clean straight
// reverse if the module is plugged in at the nose centre instead.
inline RobotConfig benchConfig() {
  RobotConfig c;
  configureRanging(c);

  c.sensor_count = 1;

  c.sensors[0].id = "edge_fl";
  c.sensors[0].role = SensorRole::EDGE;
  c.sensors[0].type = SensorType::DIGITAL_REFLECTANCE;
  c.sensors[0].position_mm = Vec2{+60.0f, -74.2f};  // 20 mm behind the nose
  c.sensors[0].orientation_deg = 0.0f;
  c.sensors[0].gpio = 1;
  c.sensors[0].polarity = Polarity::ACTIVE_LOW;
  c.sensors[0].position_provenance = Provenance::ESTIMATED;
  c.sensors[0].polarity_provenance = Provenance::MEASURED_HARDWARE;

  return c;
}

// Ranging-only build: no edge modules at all. Used to prove the ToF pair (or
// the side ultrasonic) in isolation on the bench. Safety is deliberately
// reduced here, so this configuration must never be run on a dohyo.
inline RobotConfig rangingOnlyConfig() {
  RobotConfig c;
  configureRanging(c);

  c.sensor_count = 0;

  return c;
}

// Which firmware configuration runs.
//   SUMO_EDGE_SENSORS=3  the target build: two front + one rear edge module
//   SUMO_EDGE_SENSORS=1  one edge module on GPIO 5 (bench)
//   SUMO_EDGE_SENSORS=0  no edge modules: sensor bench only, never on a dohyo
#ifndef SUMO_EDGE_SENSORS
#define SUMO_EDGE_SENSORS 1
#endif

inline RobotConfig defaultConfig() {
#if SUMO_EDGE_SENSORS >= 3
  return targetConfig();
#elif SUMO_EDGE_SENSORS <= 0
  return rangingOnlyConfig();
#else
  return benchConfig();
#endif
}

} // namespace sumo
