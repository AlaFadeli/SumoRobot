#include <Arduino.h>
#include "drive_logic.h"

// Bench environment: the three real IR sensors, the real decision logic, and
// simulated motors. Nothing is driven electrically, so it is safe to run
// before the motor drivers arrive.
//
// Slide a white card under a sensor: the robot model moves and the serial log
// shows the command the motors would receive, plus the decision time.
//
// When the drivers arrive, replace the "MOTOR LAYER" block. Nothing else
// changes.

static drive::Debouncer deb[drive::SENSOR_COUNT];
static drive::Logic logic;
static drive::SimBot bot;

static uint32_t lastPollUs = 0;
static uint32_t lastStatusMs = 0;
static uint32_t worstDecisionUs = 0;

static const char* modeName(drive::Mode m) {
  switch (m) {
    case drive::Mode::ATTACK: return "ATTACK";
    case drive::Mode::ESCAPE: return "ESCAPE";
    case drive::Mode::ADVANCE: return "ADVANCE";
    case drive::Mode::TRAPPED: return "TRAPPED";
  }
  return "?";
}

static void printPose() {
  Serial.print("pos=(");
  Serial.print(bot.p.x, 3);
  Serial.print(", ");
  Serial.print(bot.p.y, 3);
  Serial.print(") th=");
  Serial.print(bot.p.theta, 2);
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000) { delay(10); }

  for (uint8_t i = 0; i < drive::SENSOR_COUNT; i++) {
    pinMode(drive::SENSOR_PIN[i], INPUT_PULLUP);
  }

  Serial.println("=== drive_bench: real sensors, simulated motors ===");
  Serial.print("FL=GPIO");
  Serial.print(drive::SENSOR_PIN[0]);
  Serial.print("  FR=GPIO");
  Serial.print(drive::SENSOR_PIN[1]);
  Serial.print("  R=GPIO");
  Serial.print(drive::SENSOR_PIN[2]);
  Serial.println("   (LOW = white)");
  Serial.print("worst-case detection latency = ");
  Serial.print((drive::POLL_US * drive::CONFIRM_READS) / 1000.0f, 2);
  Serial.println(" ms");
  Serial.println("Slide a white card under a sensor. 'FL FR R=100' = front left.");
  Serial.println();
}

void loop() {
  const uint32_t nowUs = micros();

  // Non-blocking poll: the loop runs freely between samples.
  if (nowUs - lastPollUs < drive::POLL_US) return;
  lastPollUs = nowUs;

  // --- sensor layer ---
  bool white[drive::SENSOR_COUNT];
  bool changed = false;
  for (uint8_t i = 0; i < drive::SENSOR_COUNT; i++) {
    const bool raw = (digitalRead(drive::SENSOR_PIN[i]) == LOW);
    if (deb[i].update(raw)) changed = true;
    white[i] = deb[i].stable;
  }

  // --- decision layer ---
  const uint32_t t0 = micros();
  const drive::Cmd cmd = logic.decide(white, millis());
  const uint32_t decisionUs = micros() - t0;
  if (decisionUs > worstDecisionUs) worstDecisionUs = decisionUs;

  // --- motor layer (simulated) ---
  // Replace this block when the drivers arrive:
  //   driveLeft ((int)(cmd.left  * 255.0f));
  //   driveRight((int)(cmd.right * 255.0f));
  bot.step(cmd, drive::POLL_US / 1000000.0f);

  if (changed) {
    Serial.print("FL FR R=");
    Serial.print(white[0] ? '1' : '0');
    Serial.print(white[1] ? '1' : '0');
    Serial.print(white[2] ? '1' : '0');
    Serial.print("  ");
    Serial.print(modeName(logic.mode));
    Serial.print("  cmd=(");
    Serial.print(cmd.left, 2);
    Serial.print(", ");
    Serial.print(cmd.right, 2);
    Serial.print(")  decide=");
    Serial.print(decisionUs);
    Serial.print("us  ");
    printPose();
    Serial.println();
  }

  if (millis() - lastStatusMs >= 1000) {
    lastStatusMs = millis();
    Serial.print("  status FL FR R=");
    Serial.print(white[0] ? '1' : '0');
    Serial.print(white[1] ? '1' : '0');
    Serial.print(white[2] ? '1' : '0');
    Serial.print("  ");
    Serial.print(modeName(logic.mode));
    Serial.print("  v=");
    Serial.print(bot.v, 3);
    Serial.print("  worst_decide=");
    Serial.print(worstDecisionUs);
    Serial.print("us  ");
    printPose();
    Serial.println();
  }
}
