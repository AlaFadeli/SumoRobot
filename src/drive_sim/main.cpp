#include <Arduino.h>
#include "drive_logic.h"

// Hardware-free simulation: a virtual ring, a virtual robot carrying the three
// sensors at their configured positions, the real decision logic, and a motor
// model with a first-order lag so overshoot is visible.
//
// No pins are touched. Runs on a bare board.
//
// The first thing to look at is the boot report: it prints how far the front
// sensors sit ahead of the drive axle and how far the robot travels before the
// wheels actually reverse. If the second number is larger than the first, the
// robot leaves the ring before it can react, and the log will say OFF RING.

static drive::SimBot bot;
static drive::Logic logic;
static drive::Debouncer deb[drive::SENSOR_COUNT];

static bool lastWhite[drive::SENSOR_COUNT] = {false, false, false};
static drive::Mode lastMode = drive::Mode::ATTACK;
static bool offRing = false;
static uint32_t offRingCount = 0;

static const float DT = 0.0002f;  // 200 us per step, matches POLL_US

#define REAR_TEST_AT_MS 8000
#define REAR_TEST_FOR_MS 1200

static void printPose() {
  Serial.print("pos=(");
  Serial.print(bot.p.x, 3);
  Serial.print(", ");
  Serial.print(bot.p.y, 3);
  Serial.print(") th=");
  Serial.print(bot.p.theta, 2);
  Serial.print(" r=");
  Serial.print(sqrtf(bot.p.x * bot.p.x + bot.p.y * bot.p.y), 3);
}

static const char* modeName(drive::Mode m) {
  switch (m) {
    case drive::Mode::ATTACK: return "ATTACK";
    case drive::Mode::ESCAPE: return "ESCAPE";
    case drive::Mode::ADVANCE: return "ADVANCE";
    case drive::Mode::TRAPPED: return "TRAPPED";
  }
  return "?";
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000) { delay(10); }

  // Start near the far edge, facing outward.
  bot.p.x = 0.70f;
  bot.p.y = 0.0f;
  bot.p.theta = 0.0f;

  const float ahead = drive::FRONT_SENSOR_X * 1000.0f;
  const float travel = drive::reactionTravel() * 1000.0f;

  Serial.println("=== drive_sim: logic + virtual ring, no hardware ===");
  Serial.print("ring r=");
  Serial.print(drive::RING_RADIUS, 2);
  Serial.print("m  v_max=");
  Serial.print(drive::V_MAX, 2);
  Serial.print("m/s  track=");
  Serial.print(drive::WHEELBASE * 1000.0f, 0);
  Serial.print("mm  motor tau=");
  Serial.print(drive::MOTOR_TAU * 1000.0f, 0);
  Serial.println("ms");
  Serial.println();
  Serial.print("front sensors are ");
  Serial.print(ahead, 1);
  Serial.println(" mm ahead of the axle");
  Serial.print("reaction travel is  ");
  Serial.print(travel, 1);
  Serial.println(" mm (distance covered before the wheels reverse)");
  Serial.print("=> margin ");
  Serial.print(ahead - travel, 1);
  Serial.println(" mm");
  if (ahead < travel) {
    Serial.println("!! NEGATIVE MARGIN: the wheels reach the edge before the");
    Serial.println("!! drivetrain can reverse. Move the sensors forward.");
  }
  Serial.println();
  Serial.println("sensors FL FR R  (1 = white = ring edge)");
  Serial.println();
}

void loop() {
  static uint32_t simUs = 0;
  static uint32_t nextStatusUs = 0;

  const uint32_t nowMs = simUs / 1000;

  // --- sensor layer ---
  bool white[drive::SENSOR_COUNT];
  bool anyChange = false;
  for (uint8_t i = 0; i < drive::SENSOR_COUNT; i++) {
    const bool raw = drive::sensorSeesWhite(bot.p, i);
    if (deb[i].update(raw)) anyChange = true;
    white[i] = deb[i].stable;
    if (white[i] != lastWhite[i]) {
      lastWhite[i] = white[i];
      anyChange = true;
    }
  }

#if REAR_TEST_AT_MS
  static bool announced = false;
  if (nowMs >= REAR_TEST_AT_MS && nowMs < REAR_TEST_AT_MS + REAR_TEST_FOR_MS) {
    if (!announced) {
      announced = true;
      Serial.println("--- injecting REAR white for 1.2 s (branch test) ---");
    }
    white[2] = true;
  }
#endif

  // --- decision layer ---
  const drive::Cmd cmd = logic.decide(white, nowMs);
  if (logic.mode != lastMode) {
    lastMode = logic.mode;
    anyChange = true;
  }

  // --- motor layer (simulated, with lag) ---
  bot.step(cmd, DT);

  // The wheel contact point is the axle: once it is outside the ring the
  // robot has left the arena, whatever the logic says afterwards.
  const float r = sqrtf(bot.p.x * bot.p.x + bot.p.y * bot.p.y);
  if (r > drive::RING_RADIUS && !offRing) {
    offRing = true;
    offRingCount++;
    Serial.print("!! OFF RING at t=");
    Serial.print(nowMs);
    Serial.print("ms  r=");
    Serial.print(r, 3);
    Serial.print("m  (event #");
    Serial.print(offRingCount);
    Serial.println(")");
  } else if (r <= drive::RING_RADIUS && offRing) {
    offRing = false;
  }

  if (anyChange) {
    Serial.print("t=");
    Serial.print(nowMs);
    Serial.print("ms  FL FR R=");
    Serial.print(white[0] ? '1' : '0');
    Serial.print(white[1] ? '1' : '0');
    Serial.print(white[2] ? '1' : '0');
    Serial.print("  ");
    Serial.print(modeName(logic.mode));
    Serial.print("  cmd=(");
    Serial.print(cmd.left, 2);
    Serial.print(", ");
    Serial.print(cmd.right, 2);
    Serial.print(")  ");
    printPose();
    Serial.println();
  }

  if (simUs >= nextStatusUs) {
    nextStatusUs = simUs + 500000;
    Serial.print("  status t=");
    Serial.print(nowMs);
    Serial.print("ms v=");
    Serial.print(bot.v, 3);
    Serial.print(" vl=");
    Serial.print(bot.vl, 3);
    Serial.print(" vr=");
    Serial.print(bot.vr, 3);
    Serial.print("  ");
    printPose();
    Serial.println();
  }

  simUs += (uint32_t)(DT * 1000000.0f);
  delayMicroseconds((unsigned)(DT * 1000000.0f));
}
