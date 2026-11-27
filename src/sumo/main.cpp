// Sumo controller: the whole logic, all sensors, one 500 Hz loop.
//
// Layers, top to bottom:
//   strategy.h   what to do        (FSM, edge override first)
//   perception.h what is out there (edge report, opponent report)
//   control.h    wheels            (intent -> left/right)
//   motor.h      how hard          (slew limit + deadband lift -> LPWM/RPWM)
//   this file    hardware          (IR pins, VL53L0X task, HC-SR04, BTS7960)
//
// The loop never blocks. Slower sensors are either interrupt-driven (HC-SR04)
// or run on the other core (VL53L0X), so the safety path is never waiting on an
// I2C transaction or an echo.

#include <Arduino.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "sumo/config.h"
#include "sumo/control.h"
#include "sumo/motor.h"
#include "sumo/perception.h"
#include "sumo/sensor.h"
#include "sumo/strategy.h"
#include "sumo/types.h"

#if SUMO_FRONT_TOF > 0
#include <VL53L0X.h>
#endif

#ifndef SUMO_USE_REAL_MOTORS
#define SUMO_USE_REAL_MOTORS 0
#endif

// ---------------------------------------------------------------------------
// Digital input: one virtual call per IR sensor per tick, nothing more.
// ---------------------------------------------------------------------------
class ArduinoDigitalInput : public sumo::IDigitalInput {
 public:
  bool read(uint8_t gpio) override { return digitalRead(gpio) == HIGH; }
};

// ---------------------------------------------------------------------------
// HC-SR04 (optional, SUMO_SIDE_ULTRASONIC > 0)
//
// The echo width is captured by an interrupt, so a ping never stalls the loop:
// triggering costs 10 us and the measurement arrives on its own. ECHO swings to
// VCC; at 5 V it must go through a 1k/2k divider before the pin.
// ---------------------------------------------------------------------------
class UltrasonicSensor {
 public:
  void begin(const sumo::RobotConfig::UltrasonicConfig& c) {
    cfg_ = c;
    pinMode(cfg_.trig_gpio, OUTPUT);
    digitalWrite(cfg_.trig_gpio, LOW);
    pinMode(cfg_.echo_gpio, INPUT);
    attachInterruptArg(digitalPinToInterrupt(cfg_.echo_gpio),
                       &UltrasonicSensor::onEdge, this, CHANGE);
  }

  void ping() {
    ready_ = false;
    digitalWrite(cfg_.trig_gpio, HIGH);
    delayMicroseconds(10);
    digitalWrite(cfg_.trig_gpio, LOW);
  }

  bool take(uint16_t& mm) {
    if (!ready_) return false;
    ready_ = false;
    return sumo::ultraRangeValid(cfg_.min_range_mm, cfg_.max_range_mm,
                                 width_us_, mm);
  }

 private:
  static void onEdge(void* arg) {
    auto* self = static_cast<UltrasonicSensor*>(arg);
    const uint32_t t = micros();
    if (digitalRead(self->cfg_.echo_gpio)) {
      self->rise_us_ = t;
    } else {
      self->width_us_ = t - self->rise_us_;
      self->ready_ = true;
    }
  }

  sumo::RobotConfig::UltrasonicConfig cfg_;
  volatile uint32_t rise_us_ = 0;
  volatile uint32_t width_us_ = 0;
  volatile bool ready_ = false;
};

// ---------------------------------------------------------------------------
// BTS7960 (SUMO_USE_REAL_MOTORS=1)
//
// One module per side. Each module has LPWM and RPWM plus an enable. Only one
// PWM half is ever non-zero; both zero means coast. There is no standby pin and
// no brake, so a direction change passes through coast for one tick.
// ---------------------------------------------------------------------------
class Bts7960Bridge : public sumo::IBridgeDriver {
 public:
  explicit Bts7960Bridge(const sumo::MotorDriverConfig& d) : d_(d) {
#if SUMO_USE_REAL_MOTORS
    if (!d_.present) return;
    enable(d_.left_en_gpio);
    enable(d_.right_en_gpio);
    attach(d_.left_lpwm_gpio);
    attach(d_.left_rpwm_gpio);
    attach(d_.right_lpwm_gpio);
    attach(d_.right_rpwm_gpio);
#endif
  }

  void write(const sumo::MotorOutput& out) override {
#if SUMO_USE_REAL_MOTORS
    ledcWrite(d_.left_lpwm_gpio, out.left.forward);
    ledcWrite(d_.left_rpwm_gpio, out.left.reverse);
    ledcWrite(d_.right_lpwm_gpio, out.right.forward);
    ledcWrite(d_.right_rpwm_gpio, out.right.reverse);
#else
    (void)out;
#endif
  }

  void coast() override { write(sumo::MotorOutput{}); }

 private:
#if SUMO_USE_REAL_MOTORS
  void enable(uint8_t pin) {
    if (pin == 0xFF) return;  // tied to 3V3 on the module
    pinMode(pin, OUTPUT);
    digitalWrite(pin, HIGH);
  }
  void attach(uint8_t pin) {
    if (pin == 0xFF) return;
    ledcAttach(pin, d_.pwm_hz, d_.pwm_bits);
    ledcWrite(pin, 0);
  }
#endif

  sumo::MotorDriverConfig d_;
};

// ---------------------------------------------------------------------------
// VL53L0X pair (SUMO_FRONT_TOF > 0)
//
// Both modules power up at 0x29. XSHUT is held low, then each module is released
// in turn, initialised and moved to its own address. After that a task on the
// other core reads them back-to-back and publishes a snapshot; the control loop
// only ever copies that snapshot, so I2C latency never reaches the safety path.
// ---------------------------------------------------------------------------
static sumo::RobotConfig g_cfg;

#if SUMO_FRONT_TOF > 0
struct TofSnapshot {
  uint16_t mm[sumo::kMaxToF] = {0};
  bool valid[sumo::kMaxToF] = {false};
  uint32_t stamp_ms = 0;
};

static VL53L0X g_tof_dev[sumo::kMaxToF];
static bool g_tof_ok[sumo::kMaxToF] = {false};
static TofSnapshot g_tof_snap;
static portMUX_TYPE g_tof_mux = portMUX_INITIALIZER_UNLOCKED;

static void tofPublish(const TofSnapshot& s) {
  taskENTER_CRITICAL(&g_tof_mux);
  g_tof_snap = s;
  taskEXIT_CRITICAL(&g_tof_mux);
}

static void tofTask(void*) {
  for (;;) {
    TofSnapshot next;
    next.stamp_ms = millis();
    for (uint8_t i = 0; i < sumo::kMaxToF; ++i) {
      if (!g_tof_ok[i]) continue;
      const uint16_t mm = g_tof_dev[i].readRangeContinuousMillimeters();
      const bool timeout = g_tof_dev[i].timeoutOccurred();
      const sumo::RobotConfig::ToFConfig& c = g_cfg.tof[i];
      next.mm[i] = mm;
      next.valid[i] = !timeout && mm >= c.min_range_mm && mm <= c.max_range_mm;
    }
    // Publish even when nothing is seen: an invalid sample is information, and
    // it must reach the control loop instead of leaving a stale distance.
    tofPublish(next);
    vTaskDelay(1);
  }
}

static void tofBegin() {
  Wire.begin(g_cfg.i2c_sda_gpio, g_cfg.i2c_scl_gpio);
  Wire.setClock(400000);

  // Hold every module in reset first, so none sits on 0x29 while another is
  // being addressed.
  uint8_t present = 0;
  for (uint8_t i = 0; i < sumo::kMaxToF; ++i) {
    if (!g_cfg.tof[i].present) continue;
    ++present;
    if (g_cfg.tof[i].xshut_gpio == 0xFF) continue;
    pinMode(g_cfg.tof[i].xshut_gpio, OUTPUT);
    digitalWrite(g_cfg.tof[i].xshut_gpio, LOW);
  }
  if (present > 1) {
    Serial.println("!! two ToF modules without XSHUT: both answer at 0x29.");
  }
  delay(10);

  for (uint8_t i = 0; i < sumo::kMaxToF; ++i) {
    if (!g_cfg.tof[i].present) continue;
    const uint8_t xshut = g_cfg.tof[i].xshut_gpio;
    if (xshut != 0xFF) {
      digitalWrite(xshut, HIGH);
      delay(10);
    }
    g_tof_dev[i].setTimeout(500);
    if (!g_tof_dev[i].init()) {
      Serial.print("!! ");
      Serial.print(g_cfg.tof[i].id);
      Serial.println(": init failed");
      continue;
    }
    g_tof_dev[i].setAddress(g_cfg.tof[i].i2c_address);
    g_tof_dev[i].setMeasurementTimingBudget(20000);  // 20 ms per ranging
    g_tof_dev[i].startContinuous(0);
    g_tof_ok[i] = true;
  }

  if (present > 0) {
    xTaskCreatePinnedToCore(tofTask, "tof", 4096, nullptr, 3, nullptr, 0);
  }
}
#endif  // SUMO_FRONT_TOF

// ---------------------------------------------------------------------------
// Application state
// ---------------------------------------------------------------------------
static ArduinoDigitalInput g_input;
static sumo::IrSensor* g_sensors[sumo::kMaxSensors];
static bool g_detecting[sumo::kMaxSensors];
static sumo::Strategy g_strategy;
static bool g_fault = false;

static UltrasonicSensor g_us[sumo::kMaxUltrasonic];
static uint8_t g_us_present[sumo::kMaxUltrasonic];
static uint8_t g_us_count = 0;
static sumo::ProximitySample g_us_samples[sumo::kMaxUltrasonic];
static sumo::ProximitySample g_tof_samples[sumo::kMaxToF];
static uint32_t g_next_ping_ms = 0;
static uint8_t g_ping_slot = 0;
static constexpr uint32_t kPingSpacingMs = 60;

static sumo::SimMotorDriver g_sim(g_cfg);
static sumo::CommandShaper g_shaper;
static sumo::NullBridgeDriver g_null_bridge;
sumo::IBridgeDriver* g_bridge = &g_null_bridge;

static constexpr float kAssumedMaxSpeedMps = 0.50f;
static uint32_t g_last_poll_ms = 0;
static uint32_t g_last_telemetry_ms = 0;
static sumo::BehaviorOutput g_last_out;

// ---------------------------------------------------------------------------
// Wiring report
// ---------------------------------------------------------------------------
static void reportSensorCoverage() {
  float widest = 0.0f;
  for (uint8_t i = 0; i < g_cfg.sensor_count; ++i) {
    const sumo::SensorConfig& s = g_cfg.sensors[i];
    if (s.role != sumo::SensorRole::EDGE) continue;
    if (s.position_mm.y >= g_cfg.motor_axle_y_mm) continue;
    const float ax = s.position_mm.x < 0 ? -s.position_mm.x : s.position_mm.x;
    if (ax > widest) widest = ax;
  }
  const float blind = 0.5f * g_cfg.width_mm - widest;
  Serial.print("front sensors span ");
  Serial.print(2.0f * widest, 1);
  Serial.print(" mm of ");
  Serial.print(g_cfg.width_mm, 1);
  Serial.print(" mm -> ");
  Serial.print(blind, 1);
  Serial.println(" mm unprotected at each front corner");
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000) { delay(10); }

  g_cfg = sumo::defaultConfig();

  const char* err = nullptr;
  if (!g_cfg.validate(&err)) {
    g_fault = true;
    Serial.print("!! configuration invalid: ");
    Serial.println(err ? err : "unknown");
    Serial.println("!! the robot will stay stopped");
  }

  for (uint8_t i = 0; i < g_cfg.sensor_count; ++i) {
    pinMode(g_cfg.sensors[i].gpio, INPUT_PULLUP);
    g_sensors[i] = new sumo::IrSensor(g_cfg.sensors[i], g_input);
  }

  for (uint8_t i = 0; i < g_cfg.ultrasonic_count && i < sumo::kMaxUltrasonic; ++i) {
    if (!g_cfg.ultrasonic[i].present) continue;
    g_us[i].begin(g_cfg.ultrasonic[i]);
    g_us_present[g_us_count++] = i;
  }

#if SUMO_USE_REAL_MOTORS
  static Bts7960Bridge real_bridge(g_cfg.driver);
  if (g_cfg.driver.present) {
    g_bridge = &real_bridge;
  } else {
    Serial.println("!! SUMO_USE_REAL_MOTORS=1 but driver.present=false: staying simulated");
  }
#endif

#if SUMO_FRONT_TOF > 0
  tofBegin();
#endif

  g_shaper.configure(g_cfg.driver.pwm_bits, g_cfg.driver.deadband_duty,
                     g_cfg.driver.slew_per_s);
  g_strategy.begin(millis());

  Serial.println("=== sumo controller ===");
  Serial.print("loop 500 Hz  |  ToF task on core 0  |  motors: ");
  Serial.println(SUMO_USE_REAL_MOTORS ? g_cfg.driver.model : "simulated");
  Serial.print("chassis ");
  Serial.print(g_cfg.width_mm, 1);
  Serial.print(" x ");
  Serial.print(g_cfg.length_mm, 1);
  Serial.println(" mm");
  Serial.print("nose y=");
  Serial.print(g_cfg.nose_y_mm, 1);
  Serial.print(" mm  axle y=");
  Serial.print(g_cfg.motor_axle_y_mm, 1);
  Serial.print(" mm (");
  Serial.print(sumo::toString(g_cfg.axle_provenance));
  Serial.print(")  NOSE_TO_AXLE=");
  Serial.print(g_cfg.noseToAxleMm(), 1);
  Serial.println(" mm");
  Serial.print("overhang: front ");
  Serial.print(g_cfg.frontOverhangMm(), 1);
  Serial.print(" mm  rear ");
  Serial.print(g_cfg.rearOverhangMm(), 1);
  Serial.println(" mm");
  reportSensorCoverage();

  if (!g_cfg.axleBehindMidpoint()) {
    Serial.println("!! the axle is ahead of the chassis midpoint: measure the shaft.");
  }
  Serial.print("track=");
  Serial.print(g_cfg.motor_track_width_mm, 1);
  Serial.print(" mm (");
  Serial.print(sumo::toString(g_cfg.track_provenance));
  Serial.print(")  wheel dia=");
  Serial.print(g_cfg.wheel_diameter_mm, 1);
  Serial.print(" mm (");
  Serial.print(sumo::toString(g_cfg.wheel_provenance));
  Serial.println(")");

  for (uint8_t i = 0; i < g_cfg.sensor_count; ++i) {
    const sumo::SensorConfig& s = g_cfg.sensors[i];
    Serial.print("  ");
    Serial.print(s.id);
    Serial.print(" gpio=");
    Serial.print(s.gpio);
    Serial.print(" at (");
    Serial.print(s.position_mm.x, 1);
    Serial.print(", ");
    Serial.print(s.position_mm.y, 1);
    Serial.print(") mm from nose=");
    Serial.print(g_cfg.distanceFromNoseMm(s.position_mm.y), 1);
    Serial.print(" mm  ");
    Serial.print(s.role == sumo::SensorRole::EDGE ? "EDGE" : "OPPONENT");
    Serial.print(" ");
    Serial.println(s.polarity == sumo::Polarity::ACTIVE_LOW ? "active-low" : "active-high");
  }
  Serial.println();

  {
    uint8_t edge_count = 0;
    bool front = false;
    bool rear = false;
    for (uint8_t i = 0; i < g_cfg.sensor_count; ++i) {
      const sumo::SensorConfig& s = g_cfg.sensors[i];
      if (s.role != sumo::SensorRole::EDGE || !s.present) continue;
      ++edge_count;
      if (s.position_mm.y < g_cfg.motor_axle_y_mm) {
        front = true;
      } else {
        rear = true;
      }
    }
    Serial.print("edge coverage: ");
    Serial.print(edge_count);
    Serial.print(" sensor(s)  front=");
    Serial.print(front ? "yes" : "no");
    Serial.print("  rear=");
    Serial.println(rear ? "yes" : "no");
    if (!rear) {
      Serial.println("!! no rear edge sensor: a reverse onto the rear edge is undetected.");
    }
    if (edge_count < 2) {
      Serial.println("!! one edge sensor only: a single approach direction is covered.");
    }
    if (edge_count == 0) {
      Serial.println("!! no edge sensor: SENSOR BENCH ONLY, never run this on a dohyo.");
    }
  }

  {
    uint8_t us = 0;
    uint8_t tof = 0;
    for (uint8_t i = 0; i < sumo::kMaxUltrasonic; ++i) {
      if (g_cfg.ultrasonic[i].present) ++us;
    }
    for (uint8_t i = 0; i < sumo::kMaxToF; ++i) {
      if (g_cfg.tof[i].present) ++tof;
    }
    Serial.print("opponent sensors: ");
    Serial.print(us);
    Serial.print(" ultrasonic, ");
    Serial.print(tof);
    Serial.println(" tof (declared)");
#if SUMO_FRONT_TOF > 0
    {
      uint8_t ok = 0;
      for (uint8_t i = 0; i < sumo::kMaxToF; ++i) {
        if (g_tof_ok[i]) ++ok;
      }
      Serial.print("tof initialised: ");
      Serial.print(ok);
      Serial.println(" of 2");
    }
#endif
    if (us == 0 && tof == 0) {
      Serial.println("!! no opponent sensor: the robot will search and never attack");
    }
  }

  // setup() may have blocked for seconds waiting for USB serial. Starting the
  // timers from 0 would make the first loop integrate that whole block as one
  // step and teleport the simulated pose.
  g_last_poll_ms = millis();
  g_last_telemetry_ms = g_last_poll_ms;
  g_bridge->coast();
}

void loop() {
  const uint32_t now = millis();

  // 500 Hz sensor/decision rate, non-blocking.
  if (now - g_last_poll_ms < 2) return;
  const uint32_t dt_ms = now - g_last_poll_ms;
  g_last_poll_ms = now;

  // Cap the integration step: a long stall must not become one huge jump.
  const float dt_s = (dt_ms > 50u ? 50u : dt_ms) * 0.001f;

  // ---- acquire: IR, fastest and safety critical --------------------------
  for (uint8_t i = 0; i < g_cfg.sensor_count; ++i) {
    g_sensors[i]->update(now, g_cfg.sensor_confirm_reads);
    g_detecting[i] = g_sensors[i]->detecting();
  }

  // ---- acquire: HC-SR04, harvest previous ping then start the next --------
  if (g_us_count > 0 && now >= g_next_ping_ms) {
    const uint8_t prev = g_us_present[(g_ping_slot + g_us_count - 1) % g_us_count];
    uint16_t mm = 0;
    g_us_samples[prev].valid = g_us[prev].take(mm);
    g_us_samples[prev].distance_mm = g_us_samples[prev].valid ? mm : 0;

    g_us[g_us_present[g_ping_slot]].ping();
    g_ping_slot = static_cast<uint8_t>((g_ping_slot + 1) % g_us_count);
    g_next_ping_ms = now + kPingSpacingMs;
  }

  // ---- acquire: ToF, copy the other core's snapshot ----------------------
#if SUMO_FRONT_TOF > 0
  {
    TofSnapshot snap;
    taskENTER_CRITICAL(&g_tof_mux);
    snap = g_tof_snap;
    taskEXIT_CRITICAL(&g_tof_mux);
    for (uint8_t i = 0; i < sumo::kMaxToF; ++i) {
      g_tof_samples[i].valid = snap.valid[i];
      g_tof_samples[i].distance_mm = snap.mm[i];
    }
  }
#endif

  // ---- perceive ----------------------------------------------------------
  sumo::BehaviorInput in;
  in.now_ms = now;
  in.edge = sumo::EdgeDetector::evaluate(g_cfg, g_detecting, now);
  in.opponent = sumo::OpponentDetector::evaluateProximity(
      g_cfg, g_us_samples, g_tof_samples, now);
  if (!in.opponent.detected) {
    in.opponent = sumo::OpponentDetector::evaluate(g_cfg, g_detecting, now);
  }

  // ---- decide ------------------------------------------------------------
  const sumo::BehaviorOutput out = g_strategy.update(in, g_cfg);
  g_last_out = out;

  // ---- act ---------------------------------------------------------------
  sumo::WheelCommand wheels;
  if (g_fault) {
    wheels.left = 0.0f;
    wheels.right = 0.0f;
  } else {
    wheels = sumo::intentToWheels(out.intent, out.speed);
  }

  const sumo::MotorOutput duties = g_shaper.update(wheels.left, wheels.right, dt_s);
  g_bridge->write(duties);

  // The simulated drivetrain still runs, for telemetry and for the bench.
  g_sim.setSpeeds(wheels.left, wheels.right);
  g_sim.integrate(dt_s, kAssumedMaxSpeedMps);

  // ---- report: 10 Hz, outside the control path ---------------------------
  if (now - g_last_telemetry_ms >= 100) {
    g_last_telemetry_ms = now;
    Serial.print(now);
    Serial.print("ms ");
    Serial.print(sumo::toString(out.state));
    Serial.print(" -> ");
    Serial.print(sumo::toString(out.intent));
    Serial.print(" (");
    Serial.print(wheels.left, 2);
    Serial.print(", ");
    Serial.print(wheels.right, 2);
    Serial.print(") pwm=(");
    Serial.print(duties.left.forward);
    Serial.print("/");
    Serial.print(duties.left.reverse);
    Serial.print(" ");
    Serial.print(duties.right.forward);
    Serial.print("/");
    Serial.print(duties.right.reverse);
    Serial.print(") edge=");
    Serial.print(in.edge.active_count);
    Serial.print(" opp=");
    Serial.print(sumo::toString(in.opponent.direction));
    Serial.print(" pose=(");
    Serial.print(g_sim.pose().p.x, 2);
    Serial.print(", ");
    Serial.print(g_sim.pose().p.y, 2);
    Serial.print(") h=");
    Serial.println(g_sim.pose().heading, 2);
  }
}
