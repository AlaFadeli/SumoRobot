// BTS7960 bench test: prove the driver, the direction and the deadband before
// the motors are allowed anywhere near the competition logic.
//
// Two BTS7960 modules, one per side. Each module has:
//   LPWM  forward PWM input        RPWM  reverse PWM input
//   L_EN  left enable (active high) R_EN  right enable (active high)
//   L_IS / R_IS  current sense (analog, optional)
//
// The sketch starts COASTING and only moves on an explicit command, so a reset
// or a wrong port never sends the robot across the bench. A watchdog coasts
// again if the host stops talking for WATCHDOG_MS.
//
// Wiring (matches config.h; verify against your harness):
//   LEFT   LPWM=5   RPWM=4   EN=15
//   RIGHT  LPWM=7   RPWM=6   EN=15
// Tie L_EN and R_EN of one module together to its EN pin. If an enable is hard
// wired to 3V3, set that pin to PIN_NONE.
//
// POWER: the BTS7960 does not current-limit. Use a bench supply with a current
// limit, or keep the wheels off the ground, for the first ramp.

#include <Arduino.h>

// ---- pin map --------------------------------------------------------------
static constexpr uint8_t PIN_NONE = 0xFF;

static constexpr uint8_t LEFT_LPWM = 5;
static constexpr uint8_t LEFT_RPWM = 4;
static constexpr uint8_t LEFT_EN = 15;   // both modules share one enable
static constexpr uint8_t RIGHT_LPWM = 7;
static constexpr uint8_t RIGHT_RPWM = 6;
static constexpr uint8_t RIGHT_EN = 15;

// Optional analog current sense (L_IS / R_IS): not wired on this harness, so
// it is not read at all. Do not guard analogRead() with #if on a constexpr --
// the preprocessor cannot see C++ constants and always takes the branch.
// To add it: give the pin a number below and read it in the status line.
static constexpr int LEFT_IS_ADC = -1;
static constexpr int RIGHT_IS_ADC = -1;

// ---- tuning ---------------------------------------------------------------
static constexpr uint32_t PWM_HZ = 20000;      // above hearing
static constexpr uint8_t PWM_BITS = 8;
static constexpr uint32_t WATCHDOG_MS = 4000;  // coast if the host goes quiet
static constexpr float RAMP_PER_S = 2.0f;      // command units per second
static constexpr uint32_t CAL_STEP_MS = 250;   // slow ramp for deadband search

static constexpr uint16_t PWM_FULL = (1u << PWM_BITS) - 1;

// ---- state ----------------------------------------------------------------
enum class Mode : uint8_t { COAST, DRIVE, SWEEP, CALIBRATE };

static Mode g_mode = Mode::COAST;
static float g_speed = 0.35f;   // command magnitude used by f/b/l/r
static float g_target_left = 0.0f;   // what the mode asked for
static float g_target_right = 0.0f;
static float g_left = 0.0f;     // shaped commands actually driven, -1..1
static float g_right = 0.0f;
static uint32_t g_last_cmd_ms = 0;
static uint32_t g_last_print_ms = 0;
static uint32_t g_last_cal_ms = 0;
static uint16_t g_cal_duty = 0;
static uint16_t g_deadband = 0;
static uint32_t g_sweep_ms = 0;

static void applyDuty(uint8_t pin, uint16_t duty) {
  if (pin == PIN_NONE) return;
  ledcWrite(pin, duty);
}

// Plain logic level, for the raw DC test: no PWM, no channel, no slew.
static void applyLevel(uint8_t pin, uint8_t level) {
  if (pin == PIN_NONE) return;
  digitalWrite(pin, level);
}

// One side, one active half-bridge. Zero leaves both halves off (coast).
// A positive command drives RPWM, the same mapping as the production firmware
// in src/roboko/main.cpp, so a direction proven here transfers unchanged.
static void writeSide(uint8_t lpwm, uint8_t rpwm, float cmd) {
  uint16_t fwd = 0;
  uint16_t rev = 0;
  if (cmd > 0.0f) {
    float d = cmd;
    if (d > 1.0f) d = 1.0f;
    fwd = static_cast<uint16_t>(d * PWM_FULL + 0.5f);
  } else if (cmd < 0.0f) {
    float d = -cmd;
    if (d > 1.0f) d = 1.0f;
    rev = static_cast<uint16_t>(d * PWM_FULL + 0.5f);
  }
  applyDuty(rpwm, fwd);
  applyDuty(lpwm, rev);
}

static void coast() {
  g_mode = Mode::COAST;
  g_target_left = 0.0f;
  g_target_right = 0.0f;
  g_left = 0.0f;
  g_right = 0.0f;
  writeSide(LEFT_LPWM, LEFT_RPWM, 0.0f);
  writeSide(RIGHT_LPWM, RIGHT_RPWM, 0.0f);
}

static const char* modeName(Mode m) {
  switch (m) {
    case Mode::COAST: return "COAST";
    case Mode::DRIVE: return "DRIVE";
    case Mode::SWEEP: return "SWEEP";
    case Mode::CALIBRATE: return "CALIBRATE";
  }
  return "?";
}

// Raw DC test: no PWM, no channel, no slew, no deadband. Each direction is held
// as a constant logic level, so the wheel must turn or the power path is dead.
// A positive command drives RPWM (as in the production firmware), so phase A is
// the same direction `f` will give -- what matters is that A and B differ.
static void rawDcTest() {
  Serial.println();
  Serial.println("RAW DC test: 2 s per direction, EN held HIGH. Watch the wheel.");

  ledcDetach(LEFT_LPWM);
  ledcDetach(LEFT_RPWM);
  ledcDetach(RIGHT_LPWM);
  ledcDetach(RIGHT_RPWM);
  applyLevel(LEFT_LPWM, LOW);
  applyLevel(LEFT_RPWM, LOW);
  applyLevel(RIGHT_LPWM, LOW);
  applyLevel(RIGHT_RPWM, LOW);
  if (LEFT_LPWM != PIN_NONE) pinMode(LEFT_LPWM, OUTPUT);
  if (LEFT_RPWM != PIN_NONE) pinMode(LEFT_RPWM, OUTPUT);
  if (RIGHT_LPWM != PIN_NONE) pinMode(RIGHT_LPWM, OUTPUT);
  if (RIGHT_RPWM != PIN_NONE) pinMode(RIGHT_RPWM, OUTPUT);
  if (LEFT_EN != PIN_NONE) digitalWrite(LEFT_EN, HIGH);
  if (RIGHT_EN != PIN_NONE) digitalWrite(RIGHT_EN, HIGH);

  for (uint8_t cycle = 1; cycle <= 2; ++cycle) {
    Serial.print("  cycle ");
    Serial.print(cycle);
    Serial.println("  A: RPWM=HIGH LPWM=LOW   (same as f, wheel forward)");
    applyLevel(LEFT_RPWM, HIGH);
    applyLevel(LEFT_LPWM, LOW);
    applyLevel(RIGHT_RPWM, HIGH);
    applyLevel(RIGHT_LPWM, LOW);
    delay(2000);

    Serial.print("  cycle ");
    Serial.print(cycle);
    Serial.println("  B: RPWM=LOW LPWM=HIGH   (same as b, wheel backward)");
    applyLevel(LEFT_RPWM, LOW);
    applyLevel(LEFT_LPWM, HIGH);
    applyLevel(RIGHT_RPWM, LOW);
    applyLevel(RIGHT_LPWM, HIGH);
    delay(2000);
  }

  applyLevel(LEFT_LPWM, LOW);
  applyLevel(LEFT_RPWM, LOW);
  applyLevel(RIGHT_LPWM, LOW);
  applyLevel(RIGHT_RPWM, LOW);
  Serial.println("RAW DC test done: outputs LOW (coast).");
  Serial.println("  never turned  -> power side: B+/B- volts, VCC ~5 V, pins 3+4 >3 V");
  Serial.println("  only one way  -> one half-bridge: that RPWM/LPWM wire, or a dead side");
  Serial.println("  both ways     -> driver fine, fault is in the PWM path");

  if (LEFT_LPWM != PIN_NONE) ledcAttach(LEFT_LPWM, PWM_HZ, PWM_BITS);
  if (LEFT_RPWM != PIN_NONE) ledcAttach(LEFT_RPWM, PWM_HZ, PWM_BITS);
  if (RIGHT_LPWM != PIN_NONE) ledcAttach(RIGHT_LPWM, PWM_HZ, PWM_BITS);
  if (RIGHT_RPWM != PIN_NONE) ledcAttach(RIGHT_RPWM, PWM_HZ, PWM_BITS);
  coast();
}

// Keep the sign of each drive target but move it to the new speed magnitude.
static void retargetDrive() {
  if (g_mode != Mode::DRIVE) return;
  g_target_left = (g_target_left > 0.0f) ? g_speed
                  : (g_target_left < 0.0f) ? -g_speed : 0.0f;
  g_target_right = (g_target_right > 0.0f) ? g_speed
                    : (g_target_right < 0.0f) ? -g_speed : 0.0f;
}

static void help() {
  Serial.println();
  Serial.println("commands (single key, no Enter):");
  Serial.println("  f  both wheels forward      b  both wheels backward");
  Serial.println("  l  spin left                r  spin right");
  Serial.println("  +  speed up 5%              -  speed down 5%");
  Serial.println("  t  slow forward/reverse sweep (watch the wheels)");
  Serial.println("  c  deadband ramp: duty climbs 0..60% and back");
  Serial.println("  k  store the current CAL duty as the deadband");
  Serial.println("  d  RAW DC: 2 s each direction, no PWM (power-path check)");
  Serial.println("  s  stop (coast)             ?  this help");
  Serial.println("  space/any other key: stop");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000) { delay(10); }

  if (LEFT_EN != PIN_NONE) {
    pinMode(LEFT_EN, OUTPUT);
    digitalWrite(LEFT_EN, HIGH);
  }
  if (RIGHT_EN != PIN_NONE) {
    pinMode(RIGHT_EN, OUTPUT);
    digitalWrite(RIGHT_EN, HIGH);
  }
  if (LEFT_LPWM != PIN_NONE) ledcAttach(LEFT_LPWM, PWM_HZ, PWM_BITS);
  if (LEFT_RPWM != PIN_NONE) ledcAttach(LEFT_RPWM, PWM_HZ, PWM_BITS);
  if (RIGHT_LPWM != PIN_NONE) ledcAttach(RIGHT_LPWM, PWM_HZ, PWM_BITS);
  if (RIGHT_RPWM != PIN_NONE) ledcAttach(RIGHT_RPWM, PWM_HZ, PWM_BITS);

  coast();

  Serial.println("=== BTS7960 bench test ===");
  Serial.print("PWM ");
  Serial.print(PWM_HZ);
  Serial.print(" Hz, ");
  Serial.print(PWM_BITS);
  Serial.println("-bit");
  Serial.print("left  LPWM=");
  Serial.print(LEFT_LPWM);
  Serial.print(" RPWM=");
  Serial.print(LEFT_RPWM);
  Serial.print(" EN=");
  Serial.println(LEFT_EN);
  Serial.print("right LPWM=");
  Serial.print(RIGHT_LPWM);
  Serial.print(" RPWM=");
  Serial.print(RIGHT_RPWM);
  Serial.print(" EN=");
  Serial.println(RIGHT_EN);
  Serial.println("starts COASTING; nothing moves until you press a key");
  help();

  g_last_cmd_ms = millis();
  g_last_print_ms = g_last_cmd_ms;
}

static void handleKey(int key) {
  g_last_cmd_ms = millis();
  switch (key) {
    case 'f': g_mode = Mode::DRIVE; g_target_left = +g_speed; g_target_right = +g_speed; break;
    case 'b': g_mode = Mode::DRIVE; g_target_left = -g_speed; g_target_right = -g_speed; break;
    case 'l': g_mode = Mode::DRIVE; g_target_left = -g_speed; g_target_right = +g_speed; break;
    case 'r': g_mode = Mode::DRIVE; g_target_left = +g_speed; g_target_right = -g_speed; break;
    case '+':
      g_speed += 0.05f;
      if (g_speed > 1.0f) g_speed = 1.0f;
      retargetDrive();
      Serial.print("speed "); Serial.println(g_speed, 2);
      break;
    case '-':
      g_speed -= 0.05f;
      if (g_speed < 0.05f) g_speed = 0.05f;
      retargetDrive();
      Serial.print("speed "); Serial.println(g_speed, 2);
      break;
    case 't':
      g_mode = Mode::SWEEP;
      g_sweep_ms = millis();
      Serial.println("sweep: slow forward then reverse");
      break;
    case 'c':
      g_mode = Mode::CALIBRATE;
      g_cal_duty = 0;
      g_last_cal_ms = millis();
      Serial.println("deadband ramp: watch for the first movement, then press k");
      break;
    case 'k':
      g_deadband = g_cal_duty;
      Serial.print("deadband stored: ");
      Serial.print(g_deadband);
      Serial.print(" / ");
      Serial.println(PWM_FULL);
      break;
    case 's':
    case ' ':
    case -1:
      coast();
      Serial.println("coast");
      break;
    case 'd':
      rawDcTest();
      break;
    default:
      help();
      coast();
      break;
  }
}

void loop() {
  // ---- input -------------------------------------------------------------
  while (Serial.available() > 0) {
    handleKey(Serial.read());
  }
  const uint32_t now = millis();

  // ---- watchdog ----------------------------------------------------------
  if (g_mode != Mode::COAST && now - g_last_cmd_ms > WATCHDOG_MS) {
    Serial.println("watchdog: no command, coasting");
    coast();
  }

  // ---- mode --------------------------------------------------------------
  switch (g_mode) {
    case Mode::COAST:
      g_target_left = 0.0f;
      g_target_right = 0.0f;
      break;

    case Mode::DRIVE:
      // targets were set by the key handler; no further change
      break;

    case Mode::SWEEP: {
      // A sweep is an explicit, attended action: keep the watchdog fed while
      // it runs, so it is not cut short. Press s to stop.
      g_last_cmd_ms = now;
      // 1.2 s forward ramp, 1.2 s reverse ramp, repeat.
      const uint32_t phase = (now - g_sweep_ms) % 2400u;
      const float t = (phase < 1200u) ? (phase / 1200.0f) : ((2400u - phase) / 1200.0f);
      g_target_left = (phase < 1200u) ? t * 0.6f : -t * 0.6f;
      g_target_right = g_target_left;
      break;
    }

    case Mode::CALIBRATE:
      g_last_cmd_ms = now;
      if (now - g_last_cal_ms >= CAL_STEP_MS) {
        g_last_cal_ms = now;
        ++g_cal_duty;
        if (g_cal_duty > (PWM_FULL * 6u) / 10u) g_cal_duty = 0;  // loop 0..60%
      }
      g_target_left = 0.0f;
      g_target_right = 0.0f;
      break;
  }

  // ---- output: slew toward the target, then quantise ---------------------
  if (g_mode == Mode::CALIBRATE) {
    // Calibration bypasses the deadband lift so the raw duty is honest.
    applyDuty(LEFT_RPWM, g_cal_duty);
    applyDuty(LEFT_LPWM, 0);
    applyDuty(RIGHT_RPWM, g_cal_duty);
    applyDuty(RIGHT_LPWM, 0);
  } else {
    const float max_step = RAMP_PER_S * 0.002f;  // this loop runs ~500 Hz
    auto slew = [max_step](float cur, float target) {
      const float d = target - cur;
      if (d > max_step) return cur + max_step;
      if (d < -max_step) return cur - max_step;
      return target;
    };
    g_left = slew(g_left, g_target_left);
    g_right = slew(g_right, g_target_right);

    // Deadband lift: stretch a non-zero command from [0,1] onto [db,1].
    float out_l = g_left;
    float out_r = g_right;
    if (g_deadband > 0 && out_l != 0.0f) {
      const float db = static_cast<float>(g_deadband) / PWM_FULL;
      out_l = (out_l > 0 ? 1.0f : -1.0f) * (db + (1.0f - db) * fabsf(out_l));
    }
    if (g_deadband > 0 && out_r != 0.0f) {
      const float db = static_cast<float>(g_deadband) / PWM_FULL;
      out_r = (out_r > 0 ? 1.0f : -1.0f) * (db + (1.0f - db) * fabsf(out_r));
    }
    writeSide(LEFT_LPWM, LEFT_RPWM, out_l);
    writeSide(RIGHT_LPWM, RIGHT_RPWM, out_r);
  }

  // ---- status at 5 Hz ----------------------------------------------------
  if (now - g_last_print_ms >= 200) {
    g_last_print_ms = now;
    Serial.print(modeName(g_mode));
    Serial.print(' ');
    if (g_mode == Mode::CALIBRATE) {
      Serial.print("duty=");
      Serial.print(g_cal_duty);
    } else {
      Serial.print("cmd=(");
      Serial.print(g_left, 2);
      Serial.print(", ");
      Serial.print(g_right, 2);
      Serial.print(")");
    }
    Serial.print(" speed=");
    Serial.print(g_speed, 2);
    Serial.print(" db=");
    Serial.print(g_deadband);
    Serial.println();
  }

  delay(2);
}
