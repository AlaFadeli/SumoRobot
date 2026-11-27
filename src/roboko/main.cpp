// RoboKO 2026: mini-game strategy + sensor bench, chosen by a DIP switch.
//
//   3-switch DIP: each switch ON = closes to GND.
//   DIP pattern (ON=1, OFF=0) selects the strategy:
//     0 = Auto (normal manager, rush opening)
//     1 = Rush
//     2 = Matador
//     3 = Flank
//     4 = Winged-opponent counter
//     5 = Sidestep left opening
//     6 = Sidestep right opening
//     7 = Test mode (print sensors, no motors)
//
//   DIP closed to GND (LOW)  -> TEST       sensor dashboard, START = motor test
//   DIP open         (HIGH)  -> MINI-GAME  autostart after 5 s, 30 s match
//
// The mode is latched in setup(). Change the DIP only while the robot is off.
//
// This file is hardware glue only: pins, the VL53L0X task, the HC-SR04
// interrupts, the BTS7960 bridge and the operator interface. Every decision
// lives in include/sumo/minigame.h, which the host suite runs without a board.
//
// Power-up state is safe: both PWM halves are zero and the shared BTS7960
// enable is LOW. In MINI-GAME mode the match begins by itself AUTOSTART_DELAY_MS
// after power-up and the wheels stay off until then; a START press ends the
// delay early. Build with -DSUMO_AUTOSTART=0 to wait for START instead. TEST
// mode is the one exception, and it asks for three seconds of warning first.

#include <Arduino.h>
#include <Wire.h>

#include "sumo/config.h"
#include "sumo/minigame.h"
#include "sumo/motor.h"
#include "sumo/sensor.h"
#include "sumo/types.h"

#if SUMO_FRONT_TOF > 0
#include <VL53L0X.h>
#endif

// 3-switch DIP. A switch that is ON closes its pin to GND. 0xFF = not fitted.
// The pins themselves live in RobotConfig (config.h).
static uint8_t g_dip_value = 0;

// ---------------------------------------------------------------------------
// Digital input for the IR modules
// ---------------------------------------------------------------------------
class ArduinoDigitalInput : public sumo::IDigitalInput {
 public:
  bool read(uint8_t gpio) override { return digitalRead(gpio) == HIGH; }
};

// ---------------------------------------------------------------------------
// HS-SR04 on the flanks. The echo width is captured by an interrupt, so a ping
// costs 10 us of trigger time and never stalls the control loop. ECHO swings to
// VCC; at 5 V it must pass a 1k/2k divider before the pin.
// ---------------------------------------------------------------------------
class UltrasonicSensor {
 public:
  void begin(const sumo::RobotConfig::UltrasonicConfig& c) {
    cfg_ = c;
    pinMode(cfg_.trig_gpio, OUTPUT);
    digitalWrite(cfg_.trig_gpio, LOW);
    pinMode(cfg_.echo_gpio, INPUT_PULLDOWN);
    attachInterruptArg(digitalPinToInterrupt(cfg_.echo_gpio),
                       &UltrasonicSensor::onEdge, this, CHANGE);
  }

  void ping() {
    ready_ = false;
    digitalWrite(cfg_.trig_gpio, HIGH);
    delayMicroseconds(10);
    digitalWrite(cfg_.trig_gpio, LOW);
  }

  // Harvest the previous ping. False means no echo arrived or it was outside
  // the usable window, which the strategy reads as "nothing there".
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
// BTS7960 bridge, one module per side.
//
// A positive command drives RPWM, exactly like the reference sketch:
//   left RPWM 4 / LPWM 5, right RPWM 6 / LPWM 7, shared enable 15.
// Both PWM halves at zero is COAST: the BTS7960 has no brake. The enable is a
// separate switch, so STOP can mean "no power at all", not just "duty zero".
// ---------------------------------------------------------------------------
class Bts7960Bridge : public sumo::IBridgeDriver {
 public:
  explicit Bts7960Bridge(const sumo::MotorDriverConfig& d) : d_(d) {
#if SUMO_USE_REAL_MOTORS
    enablePin(d_.left_en_gpio);
    enablePin(d_.right_en_gpio);
    setEnabled(false);
    attach(d_.left_rpwm_gpio);
    attach(d_.left_lpwm_gpio);
    attach(d_.right_rpwm_gpio);
    attach(d_.right_lpwm_gpio);
#endif
  }

  void write(const sumo::MotorOutput& out) override {
#if SUMO_USE_REAL_MOTORS
    ledcWrite(d_.left_rpwm_gpio, out.left.forward);
    ledcWrite(d_.left_lpwm_gpio, out.left.reverse);
    ledcWrite(d_.right_rpwm_gpio, out.right.forward);
    ledcWrite(d_.right_lpwm_gpio, out.right.reverse);
#else
    (void)out;
#endif
  }

  void coast() override { write(sumo::MotorOutput{}); }

  void setEnabled(bool enabled) override {
#if SUMO_USE_REAL_MOTORS
    if (!enabled) {
      ledcWrite(d_.left_rpwm_gpio, 0);
      ledcWrite(d_.left_lpwm_gpio, 0);
      ledcWrite(d_.right_rpwm_gpio, 0);
      ledcWrite(d_.right_lpwm_gpio, 0);
    }
    driveEnablePin(d_.left_en_gpio, enabled);
    driveEnablePin(d_.right_en_gpio, enabled);
#else
    (void)enabled;
#endif
  }

 private:
#if SUMO_USE_REAL_MOTORS
  static void enablePin(uint8_t pin) {
    if (pin == 0xFF) return;
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  static void driveEnablePin(uint8_t pin, bool on) {
    if (pin == 0xFF) return;  // module enable tied to 3V3
    digitalWrite(pin, on ? HIGH : LOW);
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
// VL53L0X pair. Both power up at 0x29, so XSHUT holds one down while the other
// is moved to its own address. A core-0 task reads them back-to-back and
// publishes a snapshot; the control loop only copies it.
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
      next.mm[i] = mm;
      next.valid[i] = !timeout;
    }
    tofPublish(next);
    vTaskDelay(1);
  }
}

static void tofBegin() {
  Wire.begin(g_cfg.i2c_sda_gpio, g_cfg.i2c_scl_gpio);
  Wire.setClock(400000);

  uint8_t present = 0;
  for (uint8_t i = 0; i < sumo::kMaxToF; ++i) {
    if (!g_cfg.tof[i].present) continue;
    ++present;
    if (g_cfg.tof[i].xshut_gpio == 0xFF) continue;
    pinMode(g_cfg.tof[i].xshut_gpio, OUTPUT);
    digitalWrite(g_cfg.tof[i].xshut_gpio, LOW);
  }
  if (present > 1 && g_cfg.tof[0].xshut_gpio == 0xFF) {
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
    g_tof_dev[i].setMeasurementTimingBudget(20000);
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
static int8_t g_idx_fl = -1;
static int8_t g_idx_fr = -1;
static int8_t g_idx_rear = -1;

static UltrasonicSensor g_us[sumo::kMaxUltrasonic];
static uint8_t g_us_slot[sumo::kMaxUltrasonic];
static uint8_t g_us_count = 0;
static uint16_t g_us_mm[sumo::kMaxUltrasonic] = {sumo::kNoEchoMm, sumo::kNoEchoMm};

static bool g_fault = false;

static sumo::CommandShaper g_shaper;
static sumo::NullBridgeDriver g_null_bridge;
sumo::IBridgeDriver* g_bridge = &g_null_bridge;

static sumo::MiniGameStrategy g_game;
static sumo::FirmwareMode g_mode = sumo::FirmwareMode::MINI_GAME;

// ---------------------------------------------------------------------------
// Operator interface
// ---------------------------------------------------------------------------
static void led(uint8_t r, uint8_t g, uint8_t b) {
  if (g_cfg.status_led_gpio < 0) return;
  rgbLedWrite(static_cast<uint8_t>(g_cfg.status_led_gpio), r, g, b);
}

// 500 Hz polling with an 8-sample majority: about 16 ms of denoise, fast
// enough that a deliberate press cannot be missed.
class Button {
 public:
  bool update(bool raw) {
    if (raw == stable_) {
      agree_ = 0;
      return stable_;
    }
    if (++agree_ >= 8) {
      stable_ = raw;
      agree_ = 0;
    }
    return stable_;
  }
  bool pressed() const { return stable_; }

 private:
  bool stable_ = false;
  uint8_t agree_ = 0;
};

static Button g_start;

// Bit 0 = switch 1, bit 1 = switch 2, bit 2 = switch 3. ON sets the bit.
static uint8_t readDipValue() {
#if defined(SUMO_FORCE_MODE)
  // Compile-time override: skip DIP reading entirely.
  return SUMO_FORCE_MODE;
#else
  for (uint8_t i = 0; i < 3; ++i) {
    if (g_cfg.dip_gpio[i] != 0xFF) pinMode(g_cfg.dip_gpio[i], INPUT_PULLUP);
  }
  delay(2);
  uint8_t v = 0;
  for (uint8_t i = 0; i < 3; ++i) {
    if (g_cfg.dip_gpio[i] == 0xFF) continue;
    if (digitalRead(g_cfg.dip_gpio[i]) == LOW) v |= static_cast<uint8_t>(1u << i);
  }
  return v;
#endif
}

// 7 (all ON) = TEST. Everything else = MINI-GAME, so a loose DIP wire can never
// put the robot into TEST mode, where the wheels can turn.
static sumo::FirmwareMode modeFromDipValue(uint8_t v) {
  return v == 7 ? sumo::FirmwareMode::TEST : sumo::FirmwareMode::MINI_GAME;
}

// ---------------------------------------------------------------------------
// Wiring report
// ---------------------------------------------------------------------------
static int8_t indexOf(const char* id) {
  for (uint8_t i = 0; i < g_cfg.sensor_count && i < sumo::kMaxSensors; ++i) {
    const char* a = g_cfg.sensors[i].id;
    const char* b = id;
    while (*a && *a == *b) {
      ++a;
      ++b;
    }
    if (*a == '\0' && *b == '\0') return static_cast<int8_t>(i);
  }
  return -1;
}

static void reportWiring() {
  Serial.println("=== RoboKO 2026 ===");
  Serial.print("mode: ");
  Serial.println(sumo::toString(g_mode));
  Serial.print("chassis ");
  Serial.print(g_cfg.width_mm, 1);
  Serial.print(" x ");
  Serial.print(g_cfg.length_mm, 1);
  Serial.println(" mm");

  Serial.print("motors: ");
#if SUMO_USE_REAL_MOTORS
  Serial.print(g_cfg.driver.model);
#else
  Serial.print("simulated (SUMO_USE_REAL_MOTORS=0)");
#endif
  Serial.print("  L R/L=");
  Serial.print(g_cfg.driver.left_rpwm_gpio);
  Serial.print("/");
  Serial.print(g_cfg.driver.left_lpwm_gpio);
  Serial.print("  R R/L=");
  Serial.print(g_cfg.driver.right_rpwm_gpio);
  Serial.print("/");
  Serial.print(g_cfg.driver.right_lpwm_gpio);
  Serial.print("  EN=");
  Serial.println(g_cfg.driver.left_en_gpio);
  if (g_cfg.driver.provenance == sumo::Provenance::UNVERIFIED) {
    Serial.println("!! motor pin map is UNVERIFIED: run TEST mode before a match.");
  }

  Serial.print("IR: ");
  for (uint8_t i = 0; i < g_cfg.sensor_count; ++i) {
    Serial.print(g_cfg.sensors[i].id);
    Serial.print("=");
    Serial.print(g_cfg.sensors[i].gpio);
    if (i + 1 < g_cfg.sensor_count) Serial.print(" ");
  }
  Serial.print("  I2C SDA/SCL=");
  Serial.print(g_cfg.i2c_sda_gpio);
  Serial.print("/");
  Serial.print(g_cfg.i2c_scl_gpio);
  Serial.print("  XSHUT=");
  Serial.print(g_cfg.tof[0].xshut_gpio);
  Serial.print("/");
  Serial.print(g_cfg.tof[1].xshut_gpio);
  Serial.print("  START=");
  Serial.print(g_cfg.start_button_gpio);
  Serial.printf("  DIP pins=%u/%u/%u value=%u\n",
                g_cfg.dip_gpio[0], g_cfg.dip_gpio[1], g_cfg.dip_gpio[2], g_dip_value);
  if (g_dip_value != 7) {
    Serial.println("DIP value != 7 (TEST): running the default mini-game.");
  }

  Serial.print("line sensors: front-left=");
  Serial.print(g_idx_fl);
  Serial.print(" front-right=");
  Serial.print(g_idx_fr);
  Serial.print(" rear=");
  Serial.println(g_idx_rear);
  if (g_idx_fl < 0 || g_idx_fr < 0) {
    Serial.println("!! a front line sensor is missing: a crossing would be blind.");
  }
  if (g_idx_rear < 0) {
    Serial.println("!! no rear line sensor: reversing over the line is blind.");
  }

#if SUMO_FRONT_TOF > 0
  uint8_t ok = 0;
  for (uint8_t i = 0; i < sumo::kMaxToF; ++i) {
    if (g_tof_ok[i]) ++ok;
  }
  Serial.print("tof: ");
  Serial.print(ok);
  Serial.println(" of 2 initialised");
#endif
  Serial.print("side ultrasonic: ");
  Serial.println(g_us_count);
}

// ---------------------------------------------------------------------------
// Shared ranging service: one HC-SR04 per slot, alternating every 60 ms.
// ---------------------------------------------------------------------------
static uint32_t g_next_ping = 0;
static uint8_t g_ping_slot = 0;
static constexpr uint32_t kPingSpacingMs = 60;

static void serviceUltrasonic(uint32_t now) {
  if (g_us_count == 0 || now < g_next_ping) return;
  const uint8_t prev = g_us_slot[(g_ping_slot + g_us_count - 1) % g_us_count];
  uint16_t mm = 0;
  g_us_mm[prev] = g_us[prev].take(mm) ? mm : sumo::kNoEchoMm;
  g_us[g_us_slot[g_ping_slot]].ping();
  g_ping_slot = static_cast<uint8_t>((g_ping_slot + 1) % g_us_count);
  g_next_ping = now + kPingSpacingMs;
}

// ---------------------------------------------------------------------------
// TEST mode: dashboard + explicit motor test
// ---------------------------------------------------------------------------
static sumo::MotorOutput dutyOf(float left, float right) {
  sumo::MotorOutput out;
  out.left = sumo::bridgeDuty(left, g_cfg.driver.pwm_bits, g_cfg.driver.deadband_duty);
  out.right = sumo::bridgeDuty(right, g_cfg.driver.pwm_bits, g_cfg.driver.deadband_duty);
  return out;
}

// The only path in the whole firmware that turns a wheel outside a match.
static void motorTest() {
  Serial.println("MOTOR TEST in 3 s: put the robot on blocks, wheels free.");
  led(0, 0, 40);
  delay(3000);

  struct Step {
    const char* name;
    float left;
    float right;
  };
  static const Step steps[] = {
      {"LEFT forward", 0.59f, 0.0f},  {"LEFT back", -0.59f, 0.0f},
      {"RIGHT forward", 0.0f, 0.59f}, {"RIGHT back", 0.0f, -0.59f},
      {"BOTH forward", 0.59f, 0.59f}, {"BOTH back", -0.59f, -0.59f},
  };

  led(40, 40, 0);
  g_bridge->setEnabled(true);
  for (const Step& s : steps) {
    Serial.printf("  %s\n", s.name);
    g_bridge->write(dutyOf(s.left, s.right));
    delay(700);
    g_bridge->coast();
    delay(300);
  }
  g_bridge->coast();
  g_bridge->setEnabled(false);
  led(0, 0, 40);
  Serial.println("Motor test done. Wrong way? Swap that side's RPWM/LPWM pair.");
}

static void runTestMode(uint32_t now) {
  static uint32_t last_print = 0;

  if (now - last_print >= 100) {
    last_print = now;

    int raw[sumo::kMaxSensors];
    for (uint8_t i = 0; i < g_cfg.sensor_count; ++i) {
      raw[i] = analogRead(g_cfg.sensors[i].gpio);  // 0 or 4095 on a digital OUT
    }

    uint16_t left_mm = sumo::kNoEchoMm;
    uint16_t right_mm = sumo::kNoEchoMm;
#if SUMO_FRONT_TOF > 0
    TofSnapshot snap;
    taskENTER_CRITICAL(&g_tof_mux);
    snap = g_tof_snap;
    taskEXIT_CRITICAL(&g_tof_mux);
    if (snap.valid[0]) left_mm = snap.mm[0];
    if (snap.valid[1]) right_mm = snap.mm[1];
#endif

    Serial.print("IR");
    for (uint8_t i = 0; i < g_cfg.sensor_count; ++i) {
      Serial.print(" ");
      Serial.print(g_cfg.sensors[i].id);
      Serial.print(" raw=");
      Serial.print(raw[i]);
      Serial.print(" det=");
      Serial.print(g_detecting[i] ? 1 : 0);
    }
    Serial.print(" | laser L=");
    Serial.print(left_mm);
    Serial.print(" R=");
    Serial.print(right_mm);
    Serial.print(" | us L=");
    Serial.print(g_us_mm[0]);
    Serial.print(" R=");
    Serial.println(g_us_mm[1]);

    const bool line = (g_idx_fl >= 0 && g_detecting[g_idx_fl]) ||
                      (g_idx_fr >= 0 && g_detecting[g_idx_fr]) ||
                      (g_idx_rear >= 0 && g_detecting[g_idx_rear]);
    const bool object = left_mm < sumo::kDetectMm || right_mm < sumo::kDetectMm;

    if (line && object) {
      led(40, 40, 0);  // yellow
    } else if (line) {
      led(40, 0, 0);  // red
    } else if (object) {
      led(0, 40, 0);  // green
    } else {
      led(0, 0, 10);  // dim blue
    }
  }

  if (g_start.update(digitalRead(g_cfg.start_button_gpio) == LOW) && g_start.pressed()) {
    motorTest();
    // Wait for the button to come back up before the next dashboard update.
    while (digitalRead(g_cfg.start_button_gpio) == LOW) delay(10);
    g_start.update(false);
  }
}

// ---------------------------------------------------------------------------
// MINI-GAME mode
// ---------------------------------------------------------------------------
static uint32_t g_last_poll = 0;

#if SUMO_AUTOSTART
// Boot auto-start, armed at the end of setup() in MINI-GAME mode only. Until
// the delay runs out the strategy stays in WAIT, so motors_enabled is false and
// GPIO 15 stays LOW. A START press ends the delay at once.
static bool g_autostart_armed = false;
static uint32_t g_autostart_boot = 0;
static uint8_t g_autostart_shown_s = 0xFF;

// Amber, one flash per second: distinct from the idle blue and the blue
// countdown blink.
static void ledAutostart(uint32_t now) {
  if ((now - g_autostart_boot) % 1000u < 120u) {
    led(50, 20, 0);
  } else {
    led(8, 3, 0);
  }
}
#endif

static void ledForState(const sumo::MiniGameOutput& out, uint32_t now) {
  switch (out.state) {
    case sumo::MiniGameState::WAIT:
      led(0, 0, 12);
      break;
    case sumo::MiniGameState::COUNTDOWN:
      if ((now / 125) % 2) {
        led(0, 0, 60);
      } else {
        led(0, 0, 0);
      }
      break;
    case sumo::MiniGameState::SCAN:
      led(0, 12, 0);
      break;
    case sumo::MiniGameState::PUSH:
      led(0, 60, 0);
      break;
    case sumo::MiniGameState::EDGE:
      led(60, 0, 0);
      break;
    case sumo::MiniGameState::GUARD:
      led(45, 30, 0);
      break;
    case sumo::MiniGameState::DONE:
      led(30, 0, 30);
      break;
  }
}

static void runMiniGame(uint32_t now) {
  if (now - g_last_poll < 2) return;
  const uint32_t dt_ms = now - g_last_poll;
  g_last_poll = now;
  const float dt_s = (dt_ms > 50u ? 50u : dt_ms) * 0.001f;

  // ---- IR: fastest, and the only thing that can stop the robot -----------
  for (uint8_t i = 0; i < g_cfg.sensor_count; ++i) {
    g_sensors[i]->update(now, g_cfg.sensor_confirm_reads);
    g_detecting[i] = g_sensors[i]->detecting();
  }

  // ---- HC-SR04: harvest the previous ping, then start the next -----------
  serviceUltrasonic(now);

  // ---- ToF: copy the other core's snapshot -------------------------------
  uint16_t tof_left = sumo::kNoEchoMm;
  uint16_t tof_right = sumo::kNoEchoMm;
#if SUMO_FRONT_TOF > 0
  {
    TofSnapshot snap;
    taskENTER_CRITICAL(&g_tof_mux);
    snap = g_tof_snap;
    taskEXIT_CRITICAL(&g_tof_mux);
    if (snap.valid[0]) tof_left = snap.mm[0];
    if (snap.valid[1]) tof_right = snap.mm[1];
  }
#endif

  sumo::MiniGameInput in;
  in.now_ms = now;
  in.start_pressed = g_start.update(digitalRead(g_cfg.start_button_gpio) == LOW);
#if SUMO_AUTOSTART
  if (g_autostart_armed) {
    const uint32_t elapsed = now - g_autostart_boot;
    const uint32_t left_ms =
        elapsed < AUTOSTART_DELAY_MS ? AUTOSTART_DELAY_MS - elapsed : 0u;
    const uint8_t left_s = static_cast<uint8_t>((left_ms + 999u) / 1000u);
    if (left_s != g_autostart_shown_s) {
      g_autostart_shown_s = left_s;
      if (left_s == 0) {
        Serial.println("autostart: match begins");
      } else {
        Serial.print("autostart in ");
        Serial.print(left_s);
        Serial.println(" s");
      }
    }
    if (in.start_pressed || left_ms == 0) {
      g_autostart_armed = false;
      in.force_start = true;
    }
  }
#endif
  in.line.front_left = g_idx_fl >= 0 && g_detecting[g_idx_fl];
  in.line.front_right = g_idx_fr >= 0 && g_detecting[g_idx_fr];
  in.line.rear = g_idx_rear >= 0 && g_detecting[g_idx_rear];
  in.left_mm = tof_left;
  in.right_mm = tof_right;
  in.side_left_mm = g_us_mm[0];
  in.side_right_mm = g_us_mm[1];

  const sumo::MiniGameOutput out = g_game.update(in);

  // ---- act ---------------------------------------------------------------

  if (g_fault) {
    g_bridge->setEnabled(false);
    g_bridge->coast();
    g_shaper.reset();
    return;
  }

  g_bridge->setEnabled(out.motors_enabled);
  if (!out.motors_enabled) {
    g_shaper.reset();
    g_bridge->coast();
  } else {
    const sumo::MotorOutput duties = g_shaper.update(out.wheels.left, out.wheels.right, dt_s);
    g_bridge->write(duties);
  }

#if SUMO_AUTOSTART
  // The autostart delay owns the LED while it runs: WAIT would show idle blue.
  if (g_autostart_armed) {
    ledAutostart(now);
  } else {
    ledForState(out, now);
  }
#else
  ledForState(out, now);
#endif

  // ---- telemetry, 10 Hz, outside the decision path -----------------------
  static uint32_t last_print = 0;
  static sumo::MiniGameState last_state = sumo::MiniGameState::WAIT;
  if (out.state != last_state) {
    last_state = out.state;
    Serial.print("state -> ");
    Serial.println(sumo::toString(out.state));
    if (out.state == sumo::MiniGameState::DONE) {
      Serial.print("match over: ");
      Serial.print(sumo::toString(out.end));
      Serial.print(", pushes=");
      Serial.print(out.pushes);
      Serial.print(", locked bonus=");
      Serial.print(out.bonus_locked_s);
      Serial.println(" s");
    }
  }
  if (now - last_print >= 100) {
    last_print = now;
    Serial.print(now);
    Serial.print("ms ");
    Serial.print(sumo::toString(out.state));
    Serial.print(" wheels=(");
    Serial.print(out.wheels.left, 2);
    Serial.print(", ");
    Serial.print(out.wheels.right, 2);
    Serial.print(") line=");
    Serial.print(in.line.front_left);
    Serial.print(in.line.front_right);
    Serial.print(in.line.rear);
    Serial.print(" laser=");
    Serial.print(tof_left);
    Serial.print("/");
    Serial.print(tof_right);
    Serial.print(" us=");
    Serial.print(g_us_mm[0]);
    Serial.print("/");
    Serial.print(g_us_mm[1]);
    Serial.print(" pushes=");
    Serial.print(out.pushes);
    Serial.print(" bonus=");
    Serial.println(out.bonus_locked_s);
  }
}

// ---------------------------------------------------------------------------
// setup / loop
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000) {
    delay(10);
  }

  g_cfg = sumo::defaultConfig();

  const char* err = nullptr;
  if (!g_cfg.validate(&err)) {
    g_fault = true;
    Serial.print("!! configuration invalid: ");
    Serial.println(err ? err : "unknown");
    Serial.println("!! the robot will stay stopped");
  }

  g_dip_value = readDipValue();
  g_mode = modeFromDipValue(g_dip_value);

  if (g_cfg.start_button_gpio != 0xFF) {
    pinMode(g_cfg.start_button_gpio, INPUT_PULLUP);
  }
  analogReadResolution(12);

  if (g_cfg.status_led_gpio >= 0) {
    led(0, 0, 0);
  }

  for (uint8_t i = 0; i < g_cfg.sensor_count; ++i) {
    pinMode(g_cfg.sensors[i].gpio, INPUT_PULLUP);
    g_sensors[i] = new sumo::IrSensor(g_cfg.sensors[i], g_input);
  }
  g_idx_fl = indexOf("edge_fl");
  g_idx_fr = indexOf("edge_fr");
  g_idx_rear = indexOf("edge_rear");

  for (uint8_t i = 0; i < g_cfg.ultrasonic_count && i < sumo::kMaxUltrasonic; ++i) {
    if (!g_cfg.ultrasonic[i].present) continue;
    g_us[i].begin(g_cfg.ultrasonic[i]);
    g_us_slot[g_us_count++] = i;
  }

#if SUMO_USE_REAL_MOTORS
  static Bts7960Bridge real_bridge(g_cfg.driver);
  g_bridge = &real_bridge;
#endif

#if SUMO_FRONT_TOF > 0
  tofBegin();
#endif

  // The reference sketch steps straight to the wanted command. A little slew
  // keeps the inrush sane while still reaching full scale in about 30 ms,
  // which an edge retreat cannot afford to stretch.
  g_cfg.driver.slew_per_s = 30.0f;
  g_shaper.configure(g_cfg.driver.pwm_bits, g_cfg.driver.deadband_duty,
                     g_cfg.driver.slew_per_s);
  g_shaper.reset();

  g_game.begin(millis());
  reportWiring();

  g_last_poll = millis();
  g_next_ping = g_last_poll;

#if SUMO_AUTOSTART
  // Armed only now, after every sensor has been initialised: the delay is
  // measured from a robot that is actually ready to see the dohyo.
  g_autostart_armed = (g_mode == sumo::FirmwareMode::MINI_GAME) && !g_fault;
  g_autostart_boot = millis();
  g_autostart_shown_s = static_cast<uint8_t>((AUTOSTART_DELAY_MS + 999u) / 1000u);
#endif
  g_bridge->setEnabled(false);
  g_bridge->coast();

  Serial.println();
  if (g_mode == sumo::FirmwareMode::TEST) {
    Serial.println("TEST MODE: dashboard at 10 Hz. START = motor test.");
  } else {
#if SUMO_AUTOSTART
    Serial.print("MINI-GAME: autostart in ");
    Serial.print((AUTOSTART_DELAY_MS + 999u) / 1000u);
    Serial.println(" s. START begins at once.");
#else
    Serial.println("MINI-GAME: press START. The match starts after a 5 s countdown.");
#endif
  }
}

void loop() {
  const uint32_t now = millis();
  if (g_mode == sumo::FirmwareMode::TEST) {
    // Keep the IR state fresh for the dashboard without a second sensor path.
    for (uint8_t i = 0; i < g_cfg.sensor_count; ++i) {
      g_sensors[i]->update(now, g_cfg.sensor_confirm_reads);
      g_detecting[i] = g_sensors[i]->detecting();
    }
    serviceUltrasonic(now);
    runTestMode(now);
    return;
  }
  runMiniGame(now);
}
