#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "sumo/config.h"
#include "sumo/control.h"
#include "sumo/minigame.h"
#include "sumo/motor.h"
#include "sumo/perception.h"
#include "sumo/sensor.h"
#include "sumo/strategy.h"
#include "sumo/types.h"

// Host-side tests for the hardware-independent core: configuration maths,
// sensor polarity/debounce, edge and opponent perception, intent mapping and
// the behaviour state machine. No Arduino, no board, no mocks beyond a pin.

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond)                                                          \
  do {                                                                       \
    ++g_checks;                                                              \
    if (!(cond)) {                                                           \
      ++g_failures;                                                          \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);            \
    }                                                                        \
  } while (0)

#define CHECK_NEAR(a, b, eps)                                                \
  do {                                                                       \
    ++g_checks;                                                              \
    const double va_ = (a);                                                  \
    const double vb_ = (b);                                                  \
    if (std::fabs(va_ - vb_) > (eps)) {                                      \
      ++g_failures;                                                          \
      std::printf("FAIL %s:%d  %s=%.6f  %s=%.6f\n", __FILE__, __LINE__, #a,  \
                  va_, #b, vb_);                                             \
    }                                                                        \
  } while (0)

// ---------------------------------------------------------------------------
// Fake pin
// ---------------------------------------------------------------------------
class FakeInput : public sumo::IDigitalInput {
 public:
  bool level = true;  // HIGH
  bool read(uint8_t) override { return level; }
};

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------
static void testConfig() {
  const sumo::RobotConfig cfg = sumo::targetConfig();

  const char* err = nullptr;
  CHECK(cfg.validate(&err));
  if (err) std::printf("  unexpected config error: %s\n", err);

  // The specification's own worked example.
  CHECK_NEAR(cfg.noseToAxleMm(), 64.2, 0.05);
  CHECK_NEAR(cfg.nose_y_mm, -94.2, 0.001);
  CHECK_NEAR(cfg.rear_y_mm, 100.0, 0.001);

  // Every longitudinal reference is expressed from the nose.
  CHECK_NEAR(cfg.distanceFromNoseMm(cfg.nose_y_mm), 0.0, 0.001);
  CHECK_NEAR(cfg.distanceFromNoseMm(cfg.motor_axle_y_mm), 64.2, 0.05);

  // Overhangs are complementary and sum to the chassis length.
  CHECK_NEAR(cfg.frontOverhangMm(), 64.2, 0.05);
  CHECK_NEAR(cfg.rearOverhangMm(), 130.0, 0.05);
  CHECK_NEAR(cfg.frontOverhangMm() + cfg.rearOverhangMm(),
             cfg.length_mm, 0.05);

  // The axle is transverse: left and right wheels share one Y.
  CHECK(cfg.sensors[0].position_mm.y == cfg.sensors[1].position_mm.y);

  CHECK(cfg.sensor_count == 3);
  CHECK(cfg.find("edge_fl") != nullptr);
  CHECK(cfg.find("edge_fr") != nullptr);
  CHECK(cfg.find("edge_rear") != nullptr);
  CHECK(cfg.find("nope") == nullptr);

  // The RoboKO reference wiring, adopted as the single source of truth.
  CHECK(cfg.sensors[0].gpio == 1);   // front-left
  CHECK(cfg.sensors[1].gpio == 2);   // front-right
  CHECK(cfg.sensors[2].gpio == 10);  // rear
  CHECK(cfg.driver.left_rpwm_gpio == 4);
  CHECK(cfg.driver.left_lpwm_gpio == 5);
  CHECK(cfg.driver.right_rpwm_gpio == 6);
  CHECK(cfg.driver.right_lpwm_gpio == 7);
  CHECK(cfg.driver.left_en_gpio == 15);
  CHECK(cfg.driver.right_en_gpio == 15);  // both modules share one enable
  CHECK(cfg.i2c_sda_gpio == 8);
  CHECK(cfg.i2c_scl_gpio == 9);
  CHECK(cfg.tof[0].xshut_gpio == 16);
  CHECK(cfg.tof[1].xshut_gpio == 17);
  CHECK(cfg.ultrasonic[0].trig_gpio == 11);
  CHECK(cfg.ultrasonic[0].echo_gpio == 12);
  CHECK(cfg.ultrasonic[1].trig_gpio == 13);
  CHECK(cfg.ultrasonic[1].echo_gpio == 14);
  CHECK(cfg.start_button_gpio == 21);
  CHECK(cfg.dip_gpio[0] == 39);
  CHECK(cfg.dip_gpio[1] == 40);
  CHECK(cfg.dip_gpio[2] == 41);
  CHECK(cfg.status_led_gpio == 48);

  // Front sensors must be closer to the nose than to the axle.
  for (uint8_t i = 0; i < cfg.sensor_count; ++i) {
    const sumo::SensorConfig& s = cfg.sensors[i];
    if (s.role != sumo::SensorRole::EDGE) continue;
    CHECK(s.position_mm.y > cfg.nose_y_mm);
    CHECK(s.position_mm.y < cfg.rear_y_mm);
  }
}

static void testConfigValidationRejectsBadGeometry() {
  sumo::RobotConfig cfg = sumo::targetConfig();
  cfg.nose_y_mm = +10.0f;  // nose must be at negative Y
  const char* err = nullptr;
  CHECK(!cfg.validate(&err));
  CHECK(err != nullptr);

  cfg = sumo::targetConfig();
  cfg.motor_axle_y_mm = cfg.nose_y_mm - 5.0f;  // axle in front of the nose
  err = nullptr;
  CHECK(!cfg.validate(&err));

  cfg = sumo::targetConfig();
  cfg.sensors[0].polarity_provenance = sumo::Provenance::UNVERIFIED;
  err = nullptr;
  CHECK(!cfg.validate(&err));
}

// ---------------------------------------------------------------------------
// Single-sensor bench configuration
// ---------------------------------------------------------------------------
static void testBenchConfig() {
  const sumo::RobotConfig cfg = sumo::benchConfig();

  const char* err = nullptr;
  CHECK(cfg.validate(&err));
  if (err) std::printf("  unexpected config error: %s\n", err);

  // Exactly one sensor, and it is the one physically wired: front-left.
  CHECK(cfg.sensor_count == 1);
  CHECK(cfg.find("edge_fl") != nullptr);
  CHECK(cfg.sensors[0].gpio == 1);

  // No rear coverage may be claimed.
  bool rear = false;
  for (uint8_t i = 0; i < cfg.sensor_count; ++i) {
    if (cfg.sensors[i].role == sumo::SensorRole::EDGE &&
        cfg.sensors[i].position_mm.y > cfg.motor_axle_y_mm) {
      rear = true;
    }
  }
  CHECK(!rear);

  // A front-left sensor must escape back-right, not straight back.
  bool d[sumo::kMaxSensors] = {false};
  d[0] = true;
  const sumo::EdgeReport r = sumo::EdgeDetector::evaluate(cfg, d, 0);
  CHECK(r.detected);
  CHECK(sumo::escapeIntent(cfg, r) == sumo::Intent::BACK_RIGHT);

  // Declared at the nose centre it must produce a straight reverse instead.
  sumo::RobotConfig centre = sumo::benchConfig();
  centre.sensors[0].position_mm = sumo::Vec2{0.0f, -74.2f};
  const sumo::EdgeReport c = sumo::EdgeDetector::evaluate(centre, d, 0);
  CHECK(sumo::escapeIntent(centre, c) == sumo::Intent::BACKWARD);
}

// ---------------------------------------------------------------------------
// Ultrasonic ranging and proximity fusion
// ---------------------------------------------------------------------------
static void testUltrasonicRange() {
  uint16_t mm = 0;

  // No echo / too short to be real.
  CHECK(!sumo::ultraRangeValid(20, 600, 0, mm));
  CHECK(!sumo::ultraRangeValid(20, 600, 100, mm));

  // ~34 mm: inside the window.
  CHECK(sumo::ultraRangeValid(20, 600, 200, mm));
  CHECK(mm == 34);

  // ~300 mm.
  CHECK(sumo::ultraRangeValid(20, 600, 1750, mm));
  CHECK(mm == 300);

  // ~599 mm: still inside 600.
  CHECK(sumo::ultraRangeValid(20, 600, 3493, mm));
  CHECK(mm == 599);

  // ~686 mm: beyond the configured range, so not a detection.
  CHECK(!sumo::ultraRangeValid(20, 600, 4000, mm));

  // Round-trip symmetry: twice the width is twice the distance.
  uint16_t a = 0;
  uint16_t b = 0;
  CHECK(sumo::ultraRangeValid(20, 600, 1000, a));
  CHECK(sumo::ultraRangeValid(20, 600, 2000, b));
  CHECK(b >= a * 2 - 1 && b <= a * 2 + 1);
}

static void testProximityFusion() {
  sumo::RobotConfig cfg = sumo::targetConfig();

  // The ranging sensors are off by default; switch all four on for the test.
  cfg.ultrasonic[0].present = true;  // left,  +90
  cfg.ultrasonic[1].present = true;  // right, -90
  cfg.tof[0].present = true;         // front left,  +18
  cfg.tof[1].present = true;         // front right, -18

  sumo::ProximitySample us[sumo::kMaxUltrasonic];
  sumo::ProximitySample tof[sumo::kMaxToF];

  // Nothing seen: no opponent, and no invented direction.
  sumo::OpponentReport r =
      sumo::OpponentDetector::evaluateProximity(cfg, us, tof, 0);
  CHECK(!r.detected);
  CHECK(r.direction == sumo::Direction::NONE);
  CHECK(r.active_count == 0);

  // Front ToF alone: FRONT.
  tof[0].valid = true;
  tof[0].distance_mm = 400;
  r = sumo::OpponentDetector::evaluateProximity(cfg, us, tof, 0);
  CHECK(r.detected);
  CHECK(r.direction == sumo::Direction::FRONT);
  CHECK(r.active_count == 1);

  // Left ultrasonic alone: LEFT.
  tof[0].valid = false;
  us[0].valid = true;
  us[0].distance_mm = 250;
  r = sumo::OpponentDetector::evaluateProximity(cfg, us, tof, 0);
  CHECK(r.direction == sumo::Direction::LEFT);

  // Left ultrasonic and front-right ToF: the front one wins because its
  // bearing is smaller, so the robot drives at the opponent instead of
  // turning away from it.
  us[0].valid = true;
  tof[1].valid = true;
  tof[1].distance_mm = 300;
  r = sumo::OpponentDetector::evaluateProximity(cfg, us, tof, 0);
  CHECK(r.direction == sumo::Direction::FRONT);
  CHECK(r.active_count == 2);

  // Right ultrasonic alone: RIGHT.
  tof[1].valid = false;
  us[0].valid = false;
  us[1].valid = true;
  us[1].distance_mm = 250;
  r = sumo::OpponentDetector::evaluateProximity(cfg, us, tof, 0);
  CHECK(r.direction == sumo::Direction::RIGHT);

  // A sensor that is declared but absent must be ignored even if its sample
  // happens to be valid.
  cfg.ultrasonic[1].present = false;
  r = sumo::OpponentDetector::evaluateProximity(cfg, us, tof, 0);
  CHECK(!r.detected);
}

// ---------------------------------------------------------------------------
// Sensor polarity and debounce
// ---------------------------------------------------------------------------
static void testSensorActiveLow() {
  sumo::RobotConfig cfg = sumo::targetConfig();
  FakeInput in;
  sumo::IrSensor s(cfg.sensors[0], in);

  CHECK(cfg.sensors[0].polarity == sumo::Polarity::ACTIVE_LOW);

  // Black surface -> module output HIGH -> not detecting.
  in.level = true;
  for (uint32_t t = 0; t < 20; ++t) s.update(t, 3);
  CHECK(!s.detecting());
  CHECK(s.state().raw_high);

  // White surface -> output LOW. Three agreeing reads are required.
  in.level = false;
  s.update(20, 3);
  CHECK(!s.detecting());
  s.update(21, 3);
  CHECK(!s.detecting());
  s.update(22, 3);
  CHECK(s.detecting());
  CHECK(!s.state().raw_high);
  CHECK(s.state().changes == 1);

  // A single glitch must not change the accepted state.
  in.level = true;
  s.update(23, 3);
  CHECK(s.detecting());
  in.level = false;
  s.update(24, 3);
  CHECK(s.detecting());
  CHECK(s.state().changes == 1);

  // Three consecutive black reads do drop it.
  in.level = true;
  s.update(25, 3);
  s.update(26, 3);
  s.update(27, 3);
  CHECK(!s.detecting());
  CHECK(s.state().changes == 2);
}

static void testSensorActiveHigh() {
  sumo::RobotConfig cfg = sumo::targetConfig();
  cfg.sensors[0].polarity = sumo::Polarity::ACTIVE_HIGH;

  FakeInput in;
  sumo::IrSensor s(cfg.sensors[0], in);

  in.level = false;
  for (uint32_t t = 0; t < 10; ++t) s.update(t, 3);
  CHECK(!s.detecting());

  in.level = true;
  for (uint32_t t = 10; t < 13; ++t) s.update(t, 3);
  CHECK(s.detecting());
}

// ---------------------------------------------------------------------------
// Edge perception
// ---------------------------------------------------------------------------
static void testEdgeDetection() {
  const sumo::RobotConfig cfg = sumo::targetConfig();
  bool detecting[sumo::kMaxSensors] = {false};

  // Nothing detecting.
  sumo::EdgeReport r = sumo::EdgeDetector::evaluate(cfg, detecting, 0);
  CHECK(!r.detected);
  CHECK(r.active_count == 0);

  // Both front sensors: the escape direction is straight back.
  detecting[0] = true;
  detecting[1] = true;
  r = sumo::EdgeDetector::evaluate(cfg, detecting, 0);
  CHECK(r.detected);
  CHECK(r.active_count == 2);
  CHECK(r.active_mask == 0x3u);
  CHECK(r.escape_dir.y > 0.0f);  // +Y is rearward
  CHECK_NEAR(r.escape_dir.x, 0.0, 1e-3);
  CHECK_NEAR(r.mean_x_mm, 0.0, 1e-3);

  // Front-left only: escape points back and to the right (-X).
  detecting[1] = false;
  r = sumo::EdgeDetector::evaluate(cfg, detecting, 0);
  CHECK(r.active_count == 1);
  CHECK(r.escape_dir.y > 0.0f);
  CHECK(r.escape_dir.x < 0.0f);

  // Front-right only: mirror image.
  detecting[0] = false;
  detecting[1] = true;
  r = sumo::EdgeDetector::evaluate(cfg, detecting, 0);
  CHECK(r.escape_dir.x > 0.0f);
  CHECK(r.escape_dir.y > 0.0f);

  // Rear only: escape points forward (-Y).
  detecting[1] = false;
  detecting[2] = true;
  r = sumo::EdgeDetector::evaluate(cfg, detecting, 0);
  CHECK(r.detected);
  CHECK(r.escape_dir.y < 0.0f);
  CHECK_NEAR(r.escape_dir.x, 0.0, 1e-3);
}

static void testEscapeIntent() {
  const sumo::RobotConfig cfg = sumo::targetConfig();

  auto eval = [&](bool fl, bool fr, bool rear) {
    bool d[sumo::kMaxSensors] = {false};
    d[0] = fl;
    d[1] = fr;
    d[2] = rear;
    return sumo::escapeIntent(cfg,
                              sumo::EdgeDetector::evaluate(cfg, d, 0));
  };

  CHECK(eval(true, true, false) == sumo::Intent::BACKWARD);
  CHECK(eval(true, false, false) == sumo::Intent::BACK_RIGHT);
  CHECK(eval(false, true, false) == sumo::Intent::BACK_LEFT);
  CHECK(eval(false, false, true) == sumo::Intent::FORWARD);

  // Front and rear together cancel longitudinally, so the answer must be a
  // rotation rather than a blind reverse.
  const sumo::Intent both = eval(true, true, true);
  CHECK(both == sumo::Intent::ROTATE_LEFT || both == sumo::Intent::ROTATE_RIGHT);

  // No edge at all must never produce motion.
  bool none[sumo::kMaxSensors] = {false};
  CHECK(sumo::escapeIntent(cfg, sumo::EdgeDetector::evaluate(cfg, none, 0)) ==
        sumo::Intent::STOP);
}

// ---------------------------------------------------------------------------
// Opponent perception
// ---------------------------------------------------------------------------
static void testOpponentDetection() {
  sumo::RobotConfig cfg = sumo::targetConfig();

  // No opponent hardware installed: the layer must report nothing, and must
  // not claim a direction.
  bool edge_only[sumo::kMaxSensors] = {true, true, false};
  sumo::OpponentReport r =
      sumo::OpponentDetector::evaluate(cfg, edge_only, 0);
  CHECK(!r.detected);
  CHECK(r.direction == sumo::Direction::NONE);

  // Add a forward-facing opponent sensor and confirm it is not confused with
  // the edge sensors.
  cfg.sensors[3].id = "opp_front";
  cfg.sensors[3].role = sumo::SensorRole::OPPONENT;
  cfg.sensors[3].type = sumo::SensorType::DIGITAL_PROXIMITY;
  cfg.sensors[3].position_mm = sumo::Vec2{0.0f, -90.0f};
  cfg.sensors[3].orientation_deg = 0.0f;
  cfg.sensors[3].gpio = 7;
  cfg.sensors[3].polarity = sumo::Polarity::ACTIVE_LOW;
  cfg.sensors[3].polarity_provenance = sumo::Provenance::MEASURED_HARDWARE;
  cfg.sensor_count = 4;

  bool d[sumo::kMaxSensors] = {false};
  d[3] = true;
  r = sumo::OpponentDetector::evaluate(cfg, d, 0);
  CHECK(r.detected);
  CHECK(r.direction == sumo::Direction::FRONT);

  // Edge sensors firing must not be read as an opponent.
  bool e[sumo::kMaxSensors] = {true, true, true, false};
  r = sumo::OpponentDetector::evaluate(cfg, e, 0);
  CHECK(!r.detected);
}

static void testDirectionBands() {
  CHECK(sumo::directionFromOrientation(0.0f) == sumo::Direction::FRONT);
  CHECK(sumo::directionFromOrientation(20.0f) == sumo::Direction::FRONT);
  CHECK(sumo::directionFromOrientation(-20.0f) == sumo::Direction::FRONT);
  CHECK(sumo::directionFromOrientation(50.0f) == sumo::Direction::FRONT_LEFT);
  CHECK(sumo::directionFromOrientation(-50.0f) == sumo::Direction::FRONT_RIGHT);
  CHECK(sumo::directionFromOrientation(90.0f) == sumo::Direction::LEFT);
  CHECK(sumo::directionFromOrientation(-90.0f) == sumo::Direction::RIGHT);
  CHECK(sumo::directionFromOrientation(150.0f) == sumo::Direction::REAR_LEFT);
  CHECK(sumo::directionFromOrientation(-150.0f) == sumo::Direction::REAR_RIGHT);
  CHECK(sumo::directionFromOrientation(180.0f) == sumo::Direction::REAR_LEFT);
}

// ---------------------------------------------------------------------------
// Intent -> wheels
// ---------------------------------------------------------------------------
static void testIntentToWheels() {
  const float s = 0.8f;

  sumo::WheelCommand w = sumo::intentToWheels(sumo::Intent::STOP, s);
  CHECK_NEAR(w.left, 0.0, 1e-6);
  CHECK_NEAR(w.right, 0.0, 1e-6);

  w = sumo::intentToWheels(sumo::Intent::FORWARD, s);
  CHECK_NEAR(w.left, s, 1e-6);
  CHECK_NEAR(w.right, s, 1e-6);

  w = sumo::intentToWheels(sumo::Intent::BACKWARD, s);
  CHECK_NEAR(w.left, -s, 1e-6);
  CHECK_NEAR(w.right, -s, 1e-6);

  // Left wheel is at +X. Turning left means the right wheel goes faster.
  w = sumo::intentToWheels(sumo::Intent::TURN_LEFT, s);
  CHECK(w.right > w.left);
  CHECK(w.left > 0.0f);

  w = sumo::intentToWheels(sumo::Intent::TURN_RIGHT, s);
  CHECK(w.left > w.right);
  CHECK(w.right > 0.0f);

  // In-place rotation is antisymmetric.
  w = sumo::intentToWheels(sumo::Intent::ROTATE_LEFT, s);
  CHECK_NEAR(w.left, -s, 1e-6);
  CHECK_NEAR(w.right, s, 1e-6);

  w = sumo::intentToWheels(sumo::Intent::ROTATE_RIGHT, s);
  CHECK_NEAR(w.left, s, 1e-6);
  CHECK_NEAR(w.right, -s, 1e-6);

  // Retreating turns still reverse: both wheels negative.
  w = sumo::intentToWheels(sumo::Intent::BACK_LEFT, s);
  CHECK(w.left < 0.0f);
  CHECK(w.right < 0.0f);
  CHECK(w.left < w.right);  // left drags, right drives
}

static void testSimMotorPolarity() {
  sumo::RobotConfig cfg = sumo::targetConfig();
  sumo::SimMotorDriver drv(cfg);

  drv.setSpeeds(0.5f, 0.5f);
  CHECK_NEAR(drv.command().left, 0.5, 1e-6);
  CHECK_NEAR(drv.command().right, 0.5, 1e-6);

  // Command saturation.
  drv.setSpeeds(2.0f, -2.0f);
  CHECK_NEAR(drv.command().left, 1.0, 1e-6);
  CHECK_NEAR(drv.command().right, -1.0, 1e-6);

  // Flipping a motor's direction inverts its command.
  cfg.right_motor_direction = -1;
  sumo::SimMotorDriver flipped(cfg);
  flipped.setSpeeds(0.5f, 0.5f);
  CHECK_NEAR(flipped.command().left, 0.5, 1e-6);
  CHECK_NEAR(flipped.command().right, -0.5, 1e-6);

  // Forward motion must increase distance along -Y (forward is -Y).
  cfg = sumo::targetConfig();
  sumo::SimMotorDriver m(cfg);
  m.setSpeeds(1.0f, 1.0f);
  for (int i = 0; i < 100; ++i) m.integrate(0.01f, 0.5f);
  CHECK(m.pose().p.y < 0.0f);
  CHECK_NEAR(m.pose().p.x, 0.0, 1e-3);
  CHECK_NEAR(m.pose().heading, 0.0, 1e-3);
}

// ---------------------------------------------------------------------------
// Strategy state machine
// ---------------------------------------------------------------------------
static void runTo(sumo::Strategy& s, const sumo::RobotConfig& cfg, uint32_t to_ms,
                  const sumo::BehaviorInput& in = sumo::BehaviorInput{}) {
  sumo::BehaviorInput tick = in;
  for (uint32_t t = 0; t <= to_ms; t += 10) {
    tick.now_ms = t;
    s.update(tick, cfg);
  }
}

static sumo::BehaviorInput edgeIn(uint32_t now, bool fl, bool fr, bool rear) {
  const sumo::RobotConfig cfg = sumo::targetConfig();
  bool d[sumo::kMaxSensors] = {false};
  d[0] = fl;
  d[1] = fr;
  d[2] = rear;
  sumo::BehaviorInput in;
  in.now_ms = now;
  in.edge = sumo::EdgeDetector::evaluate(cfg, d, now);
  return in;
}

static void testStartupSequence() {
  const sumo::RobotConfig cfg = sumo::targetConfig();
  sumo::Strategy s;
  s.begin(0);

  sumo::BehaviorInput in;
  in.now_ms = 0;
  sumo::BehaviorOutput out = s.update(in, cfg);
  CHECK(out.state == sumo::State::INITIALIZING);
  CHECK(out.intent == sumo::Intent::STOP);

  in.now_ms = 1190;
  s.update(in, cfg);
  CHECK(s.state() == sumo::State::INITIALIZING);

  in.now_ms = 1200;
  s.update(in, cfg);
  CHECK(s.state() == sumo::State::IDLE);

  in.now_ms = 1490;
  s.update(in, cfg);
  CHECK(s.state() == sumo::State::IDLE);

  in.now_ms = 1500;
  out = s.update(in, cfg);
  CHECK(s.state() == sumo::State::SEARCHING);
  // Searching must move, not stand still.
  CHECK(out.intent != sumo::Intent::STOP);
}

static void testEdgeOverridesStartup() {
  const sumo::RobotConfig cfg = sumo::targetConfig();
  sumo::Strategy s;
  s.begin(0);

  // Edge detected while still initialising: safety wins immediately.
  sumo::BehaviorInput in = edgeIn(10, true, true, false);
  sumo::BehaviorOutput out = s.update(in, cfg);
  CHECK(out.state == sumo::State::EDGE_ESCAPE);
  CHECK(out.intent == sumo::Intent::BACKWARD);
}

static void testOpponentTrackingToAttack() {
  const sumo::RobotConfig cfg = sumo::targetConfig();
  sumo::Strategy s;
  s.begin(0);
  runTo(s, cfg, 1500);
  CHECK(s.state() == sumo::State::SEARCHING);

  sumo::BehaviorInput in;
  in.opponent.detected = true;
  in.opponent.direction = sumo::Direction::FRONT;

  in.now_ms = 1510;
  s.update(in, cfg);
  CHECK(s.state() == sumo::State::SEARCHING);  // one frame is not enough

  in.now_ms = 1520;
  s.update(in, cfg);
  CHECK(s.state() == sumo::State::TRACKING);

  in.now_ms = 1530;
  s.update(in, cfg);
  CHECK(s.state() == sumo::State::TRACKING);

  in.now_ms = 1540;
  s.update(in, cfg);
  CHECK(s.state() == sumo::State::TRACKING);

  in.now_ms = 1550;
  const sumo::BehaviorOutput out = s.update(in, cfg);
  CHECK(s.state() == sumo::State::ATTACKING);
  CHECK(out.intent == sumo::Intent::FORWARD);
  CHECK_NEAR(out.speed, cfg.max_speed, 1e-6);
}

static void testTurnTowardSideOpponent() {
  const sumo::RobotConfig cfg = sumo::targetConfig();
  sumo::Strategy s;
  s.begin(0);
  runTo(s, cfg, 1500);

  sumo::BehaviorInput in;
  in.opponent.detected = true;
  in.opponent.direction = sumo::Direction::FRONT_LEFT;

  in.now_ms = 1510;
  s.update(in, cfg);
  in.now_ms = 1520;
  const sumo::BehaviorOutput out = s.update(in, cfg);

  CHECK(s.state() == sumo::State::TRACKING);
  CHECK(out.intent == sumo::Intent::TURN_LEFT);

  // An opponent on the side must never be attacked head-on.
  CHECK(out.intent != sumo::Intent::FORWARD);
}

static void testOpponentLossHysteresis() {
  const sumo::RobotConfig cfg = sumo::targetConfig();
  sumo::Strategy s;
  s.begin(0);
  runTo(s, cfg, 1500);

  sumo::BehaviorInput in;
  in.opponent.detected = true;
  in.opponent.direction = sumo::Direction::FRONT;
  for (uint32_t t = 1510; t <= 1600; t += 10) {
    in.now_ms = t;
    s.update(in, cfg);
  }
  CHECK(s.state() == sumo::State::ATTACKING);

  // Seven quiet frames: still attacking.
  in.opponent = {};
  for (uint32_t t = 1610; t <= 1670; t += 10) {
    in.now_ms = t;
    s.update(in, cfg);
  }
  CHECK(s.state() == sumo::State::ATTACKING);

  // Eighth quiet frame: give up and search.
  in.now_ms = 1680;
  s.update(in, cfg);
  CHECK(s.state() == sumo::State::SEARCHING);
}

static void testEdgeInterruptsAttack() {
  const sumo::RobotConfig cfg = sumo::targetConfig();
  sumo::Strategy s;
  s.begin(0);
  runTo(s, cfg, 1500);

  sumo::BehaviorInput in;
  in.opponent.detected = true;
  in.opponent.direction = sumo::Direction::FRONT;
  for (uint32_t t = 1510; t <= 1600; t += 10) {
    in.now_ms = t;
    s.update(in, cfg);
  }
  CHECK(s.state() == sumo::State::ATTACKING);

  // Front-left edge while attacking: retreat away from that side, do not
  // continue the attack.
  sumo::BehaviorInput e = edgeIn(1610, true, false, false);
  e.opponent = in.opponent;
  sumo::BehaviorOutput out = s.update(e, cfg);
  CHECK(out.state == sumo::State::EDGE_ESCAPE);
  CHECK(out.intent == sumo::Intent::BACK_RIGHT);

  // The same edge must keep the robot escaping on the next tick.
  e.now_ms = 1620;
  out = s.update(e, cfg);
  CHECK(out.state == sumo::State::EDGE_ESCAPE);
  CHECK(out.intent == sumo::Intent::BACK_RIGHT);
}

static void testEscapeRecoverySearch() {
  const sumo::RobotConfig cfg = sumo::targetConfig();
  sumo::Strategy s;
  s.begin(0);
  runTo(s, cfg, 1500);

  sumo::BehaviorInput e = edgeIn(1510, false, false, true);  // rear edge
  sumo::BehaviorOutput out = s.update(e, cfg);
  CHECK(out.state == sumo::State::EDGE_ESCAPE);
  CHECK(out.intent == sumo::Intent::FORWARD);

  // Edge clears. The hold keeps retreating for 150 ms.
  sumo::BehaviorInput quiet;
  quiet.now_ms = 1560;
  out = s.update(quiet, cfg);
  CHECK(out.state == sumo::State::EDGE_ESCAPE);
  CHECK(out.intent == sumo::Intent::FORWARD);

  quiet.now_ms = 1660;  // 150 ms after the last detection
  out = s.update(quiet, cfg);
  CHECK(out.state == sumo::State::RECOVERY);

  // Recovery sweeps, then hands back to search.
  quiet.now_ms = 1860;
  out = s.update(quiet, cfg);
  CHECK(out.state == sumo::State::RECOVERY);
  CHECK(out.intent == sumo::Intent::ROTATE_LEFT ||
        out.intent == sumo::Intent::ROTATE_RIGHT);

  quiet.now_ms = 2060;  // 400 ms of recovery
  out = s.update(quiet, cfg);
  CHECK(out.state == sumo::State::SEARCHING);
}

static void testSearchIsNotConstant() {
  const sumo::RobotConfig cfg = sumo::targetConfig();
  sumo::Strategy s;
  s.begin(0);
  runTo(s, cfg, 1500);

  // Over two search periods the pattern must include rotation, forward motion
  // and both rotation directions, so it cannot be predicted and exploited.
  bool saw_forward = false;
  bool saw_rotate_left = false;
  bool saw_rotate_right = false;

  sumo::BehaviorInput in;
  for (uint32_t t = 1500; t <= 1500 + 3 * 1200; t += 10) {
    in.now_ms = t;
    const sumo::BehaviorOutput out = s.update(in, cfg);
    CHECK(out.state == sumo::State::SEARCHING);
    if (out.intent == sumo::Intent::FORWARD) saw_forward = true;
    if (out.intent == sumo::Intent::ROTATE_LEFT) saw_rotate_left = true;
    if (out.intent == sumo::Intent::ROTATE_RIGHT) saw_rotate_right = true;
  }
  CHECK(saw_forward);
  CHECK(saw_rotate_left);
  CHECK(saw_rotate_right);
}

static void testEdgeAlwaysBeatsOpponent() {  const sumo::RobotConfig cfg = sumo::targetConfig();

  // Exhaustively: for every state we can reach, an edge must win.
  const bool combos[4][3] = {
      {true, true, false}, {true, false, false},
      {false, true, false}, {false, false, true},
  };

  for (const auto& c : combos) {
    sumo::Strategy s;
    s.begin(0);
    runTo(s, cfg, 1500);

    sumo::BehaviorInput in;
    in.opponent.detected = true;
    in.opponent.direction = sumo::Direction::FRONT;
    for (uint32_t t = 1510; t <= 1600; t += 10) {
      in.now_ms = t;
      s.update(in, cfg);
    }
    CHECK(s.state() == sumo::State::ATTACKING);

    sumo::BehaviorInput e = edgeIn(1610, c[0], c[1], c[2]);
    e.opponent = in.opponent;
    const sumo::BehaviorOutput out = s.update(e, cfg);
    CHECK(out.state == sumo::State::EDGE_ESCAPE);
    CHECK(out.intent != sumo::Intent::FORWARD ||
          c[2]);  // forward is legal only when the rear sensor is the one firing
  }
}

// ---------------------------------------------------------------------------
// Motor shaping: deadband lift and slew limiting
// ---------------------------------------------------------------------------
static void testBridgeDuty() {
  // Exactly zero must leave both half-bridges off, not at the deadband floor.
  sumo::BridgeDuty z = sumo::bridgeDuty(0.0f, 8, 51);
  CHECK(z.forward == 0);
  CHECK(z.reverse == 0);

  // Sign selects one half only; the other stays at zero.
  sumo::BridgeDuty f = sumo::bridgeDuty(1.0f, 8, 0);
  CHECK(f.forward == 255);
  CHECK(f.reverse == 0);

  sumo::BridgeDuty r = sumo::bridgeDuty(-1.0f, 8, 0);
  CHECK(r.forward == 0);
  CHECK(r.reverse == 255);

  // A tiny command is lifted over the measured deadband instead of vanishing.
  sumo::BridgeDuty tiny = sumo::bridgeDuty(0.01f, 8, 51);
  CHECK(tiny.forward >= 51);
  CHECK(tiny.forward <= 255);

  // The lift is monotonic: more command is never less duty.
  sumo::BridgeDuty a = sumo::bridgeDuty(0.25f, 8, 51);
  sumo::BridgeDuty b = sumo::bridgeDuty(0.50f, 8, 51);
  CHECK(b.forward > a.forward);

  // Out-of-range input saturates, never wraps.
  sumo::BridgeDuty big = sumo::bridgeDuty(4.0f, 8, 0);
  CHECK(big.forward == 255);
}

static void testCommandShaperSlew() {
  sumo::CommandShaper sh;
  sh.configure(8, 0, 1.0f);  // full scale in one second

  // A step target cannot be reached in one tick: 100 ms of a 1/s slew is 10%.
  sumo::MotorOutput o = sh.update(1.0f, 1.0f, 0.1f);
  CHECK_NEAR(sh.left(), 0.1, 0.001);
  CHECK(o.left.forward == static_cast<uint16_t>(0.1f * 255.0f + 0.5f));

  // Ten ticks of 100 ms reach the target.
  for (int i = 0; i < 9; ++i) sh.update(1.0f, 1.0f, 0.1f);
  CHECK_NEAR(sh.left(), 1.0, 0.001);

  // Releasing the command ramps down, it does not snap to zero.
  o = sh.update(0.0f, 0.0f, 0.1f);
  CHECK_NEAR(sh.left(), 0.9, 0.001);
  CHECK(o.left.forward > 0);

  // reset() is the emergency stop: both sides zero at once.
  sh.reset();
  CHECK(sh.left() == 0.0f);
  CHECK(sh.right() == 0.0f);
  o = sh.update(0.0f, 0.0f, 0.01f);
  CHECK(o.left.forward == 0);
  CHECK(o.right.forward == 0);
}

static void testCommandShaperSaturation() {
  sumo::CommandShaper sh;
  sh.configure(8, 0, 100.0f);  // effectively instant
  const sumo::MotorOutput o = sh.update(3.0f, -3.0f, 1.0f);
  CHECK(o.left.forward == 255);
  CHECK(o.left.reverse == 0);
  CHECK(o.right.reverse == 255);
  CHECK(o.right.forward == 0);
}

static void testRangingOnlyConfig() {
  const sumo::RobotConfig cfg = sumo::rangingOnlyConfig();
  const char* err = nullptr;
  CHECK(cfg.validate(&err));
  CHECK(cfg.sensor_count == 0);
  // The ToF pair is declared but not present unless the -D flag enables it.
  CHECK(cfg.tof_count == SUMO_FRONT_TOF);
  CHECK(cfg.tof[0].orientation_deg > 0.0f);   // left, splayed inward
  CHECK(cfg.tof[1].orientation_deg < 0.0f);
  CHECK(cfg.i2c_sda_gpio == 8);
  CHECK(cfg.i2c_scl_gpio == 9);
  // Two ToF on one bus need distinct addresses and distinct XSHUT pins.
  CHECK(cfg.tof[0].i2c_address != cfg.tof[1].i2c_address);
  CHECK(cfg.tof[0].xshut_gpio != cfg.tof[1].xshut_gpio);
}

static void testEscapeCacheAgreesWithRecompute() {
  const sumo::RobotConfig cfg = sumo::targetConfig();
  const bool d[sumo::kMaxSensors] = {true, false, false};
  const sumo::EdgeReport e =
      sumo::EdgeDetector::evaluate(cfg, d, 0);

  sumo::Vec2 outward[sumo::kMaxSensors];
  for (uint8_t i = 0; i < sumo::kMaxSensors; ++i) {
    outward[i] = cfg.sensors[i].position_mm.normalized();
  }

  CHECK(sumo::escapeIntent(cfg, e) == sumo::escapeIntent(cfg, e, outward));
}

// ---------------------------------------------------------------------------
// Pin map: one wiring plan, shared by every build and every bench
// ---------------------------------------------------------------------------
static void testPinMapIsConsistent() {
  const sumo::RobotConfig cfg = sumo::targetConfig();

  int pins[32];
  int n = 0;
  auto add = [&](int p) {
    if (p >= 0 && p != 0xFF && n < 32) pins[n++] = p;
  };

  for (uint8_t i = 0; i < cfg.sensor_count; ++i) add(cfg.sensors[i].gpio);
  for (uint8_t i = 0; i < sumo::kMaxUltrasonic; ++i) {
    if (!cfg.ultrasonic[i].present) continue;
    add(cfg.ultrasonic[i].trig_gpio);
    add(cfg.ultrasonic[i].echo_gpio);
  }
  for (uint8_t i = 0; i < sumo::kMaxToF; ++i) {
    if (!cfg.tof[i].present) continue;
    add(cfg.tof[i].xshut_gpio);
  }
  add(cfg.i2c_sda_gpio);
  add(cfg.i2c_scl_gpio);
  add(cfg.driver.left_rpwm_gpio);
  add(cfg.driver.left_lpwm_gpio);
  add(cfg.driver.right_rpwm_gpio);
  add(cfg.driver.right_lpwm_gpio);
  add(cfg.driver.left_en_gpio);
  add(cfg.start_button_gpio);
  for (uint8_t i = 0; i < 3; ++i) add(cfg.dip_gpio[i]);
  add(cfg.status_led_gpio);

  CHECK(n > 0);

  // GPIO 19/20 are the native USB pair; GPIO 33..37 belong to the octal PSRAM
  // on the N16R8 module. No signal may land there.
  for (int i = 0; i < n; ++i) {
    CHECK(pins[i] >= 0 && pins[i] <= 48);
    CHECK(pins[i] != 19 && pins[i] != 20);
    CHECK(pins[i] < 33 || pins[i] > 37);
  }

  // No two signals may share a pin. The single allowed duplicate is the
  // BTS7960 enable, which drives both modules.
  const int shared_enable = cfg.driver.left_en_gpio;
  int seen[32];
  int m = 0;
  for (int i = 0; i < n; ++i) {
    bool duplicate = false;
    for (int j = 0; j < m; ++j) {
      if (seen[j] == pins[i]) duplicate = true;
    }
    if (duplicate) {
      CHECK(pins[i] == shared_enable);
    } else {
      seen[m++] = pins[i];
    }
  }
  CHECK(cfg.driver.right_en_gpio == shared_enable);
}

// ---------------------------------------------------------------------------
// RoboKO mini-game
// ---------------------------------------------------------------------------
static void startMatch(sumo::MiniGameStrategy& game, sumo::MiniGameInput& in) {
  in = sumo::MiniGameInput{};
  game.begin(0);

  in.now_ms = 10;
  in.start_pressed = true;
  game.update(in);

  in.start_pressed = false;
  in.now_ms = 5020;  // countdown began at 10 ms, so 5010 ms have passed
  const sumo::MiniGameOutput out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::SCAN);
  CHECK(out.motors_enabled);
}

// One push long enough to be counted, then a clean release.
static sumo::MiniGameOutput pushOnce(sumo::MiniGameStrategy& game,
                                     sumo::MiniGameInput& in, uint32_t& t) {
  in.left_mm = 300;
  in.right_mm = 300;
  in.now_ms = t + 10;
  game.update(in);

  in.now_ms = t + 510;  // > kMinPushMs
  game.update(in);

  in.left_mm = sumo::kNoEchoMm;
  in.right_mm = sumo::kNoEchoMm;
  in.now_ms = t + 520;
  const sumo::MiniGameOutput out = game.update(in);
  t = in.now_ms;
  return out;
}

static void testMiniGameModeSelection() {
  // DIP open reads HIGH -> match; DIP closed to GND reads LOW -> bench.
  CHECK(sumo::modeFromDipLevel(true) == sumo::FirmwareMode::MINI_GAME);
  CHECK(sumo::modeFromDipLevel(false) == sumo::FirmwareMode::TEST);
  CHECK(std::strcmp(sumo::toString(sumo::FirmwareMode::MINI_GAME), "MINI-GAME") == 0);
  CHECK(std::strcmp(sumo::toString(sumo::FirmwareMode::TEST), "TEST") == 0);
}

static void testMiniGameStartSequence() {
  sumo::MiniGameStrategy game;
  sumo::MiniGameInput in;
  game.begin(0);

  in.now_ms = 100;
  sumo::MiniGameOutput out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::WAIT);
  CHECK(!out.motors_enabled);
  CHECK(out.wheels.left == 0.0f && out.wheels.right == 0.0f);

  // An object in front must not move a robot that has not been started.
  in.left_mm = 100;
  in.now_ms = 150;
  out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::WAIT);
  CHECK(!out.motors_enabled);
  in.left_mm = sumo::kNoEchoMm;

  in.start_pressed = true;
  in.now_ms = 200;
  out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::COUNTDOWN);
  CHECK(!out.motors_enabled);

  in.start_pressed = false;
  in.now_ms = 200 + sumo::kStartDelayMs - 1;
  out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::COUNTDOWN);
  CHECK(out.wheels.left == 0.0f && out.wheels.right == 0.0f);

  in.now_ms = 200 + sumo::kStartDelayMs;
  out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::SCAN);
  CHECK(out.motors_enabled);
  CHECK(out.wheels.left != 0.0f || out.wheels.right != 0.0f);
}

static void testMiniGameForceStart() {
  // Autostart path: the stand-still has already been served, so one update
  // goes from WAIT straight into the running match, motors on.
  sumo::MiniGameStrategy game;
  sumo::MiniGameInput in;
  game.begin(0);

  in.now_ms = 5000;
  in.force_start = true;
  sumo::MiniGameOutput out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::SCAN);
  CHECK(out.motors_enabled);

  // The pulse is one-shot; the match keeps running normally afterwards.
  in.force_start = false;
  in.now_ms += 10;
  out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::SCAN);

  // START pressed during the countdown ends it at once.
  sumo::MiniGameStrategy early;
  sumo::MiniGameInput e;
  early.begin(0);

  e.now_ms = 100;
  e.start_pressed = true;
  out = early.update(e);
  CHECK(out.state == sumo::MiniGameState::COUNTDOWN);

  e.start_pressed = false;
  e.now_ms = 300;
  e.force_start = true;
  out = early.update(e);
  CHECK(out.state == sumo::MiniGameState::SCAN);
  CHECK(out.motors_enabled);

  // After the match it must not resurrect.
  e.force_start = false;
  e.now_ms += sumo::kMatchMs + 10;
  out = early.update(e);
  CHECK(out.state == sumo::MiniGameState::DONE);

  e.force_start = true;
  e.now_ms += 10;
  out = early.update(e);
  CHECK(out.state == sumo::MiniGameState::DONE);
  CHECK(!out.motors_enabled);
}

static void testMiniGameScanAlternates() {
  sumo::MiniGameStrategy game;
  sumo::MiniGameInput in;
  startMatch(game, in);

  // No object: spin, then advance, then spin again.
  in.now_ms += 10;
  const sumo::MiniGameOutput spin = game.update(in);
  CHECK(spin.state == sumo::MiniGameState::SCAN);
  CHECK(spin.wheels.left * spin.wheels.right < 0.0f);  // spinning in place

  in.now_ms += sumo::kSpinMs + 10;
  const sumo::MiniGameOutput advance = game.update(in);
  CHECK(advance.state == sumo::MiniGameState::SCAN);
  CHECK(advance.wheels.left > 0.0f && advance.wheels.right > 0.0f);
}

static void testMiniGamePushesAndCounts() {
  sumo::MiniGameStrategy game;
  sumo::MiniGameInput in;
  startMatch(game, in);
  uint32_t t = in.now_ms;

  in.left_mm = 200;
  in.right_mm = 200;
  in.now_ms = t + 10;
  sumo::MiniGameOutput out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::PUSH);
  CHECK(out.wheels.left > 0.5f && out.wheels.right > 0.5f);
  CHECK(game.pushes() == 0);

  // Still pushing at 510 ms: counted only when the contact ends.
  in.now_ms = t + 510;
  game.update(in);
  CHECK(game.pushes() == 0);

  in.left_mm = sumo::kNoEchoMm;
  in.right_mm = sumo::kNoEchoMm;
  in.now_ms = t + 520;
  out = game.update(in);
  CHECK(game.pushes() == 1);
  CHECK(out.state == sumo::MiniGameState::SCAN);
}

static void testMiniGameShortContactNotCounted() {
  sumo::MiniGameStrategy game;
  sumo::MiniGameInput in;
  startMatch(game, in);

  in.left_mm = 200;
  in.now_ms += 10;
  game.update(in);

  in.left_mm = sumo::kNoEchoMm;
  in.now_ms += 100;  // < kMinPushMs
  game.update(in);
  CHECK(game.pushes() == 0);
}

static void testMiniGameSteering() {
  sumo::MiniGameStrategy game;
  sumo::MiniGameInput in;
  startMatch(game, in);

  // Closer on the left: the left wheel must slow down, turning left.
  in.left_mm = 200;
  in.right_mm = 300;
  in.now_ms += 10;
  sumo::MiniGameOutput out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::PUSH);
  CHECK(out.wheels.left < out.wheels.right);

  // A saturated error may not exceed full scale.
  in.left_mm = 30;
  in.right_mm = 400;
  in.now_ms += 10;
  out = game.update(in);
  CHECK(out.wheels.left <= 1.0f && out.wheels.left >= -1.0f);
  CHECK(out.wheels.right <= 1.0f && out.wheels.right >= -1.0f);
}

static void testMiniGameEdgePatterns() {
  struct Case {
    bool fl, fr, rear;
    uint8_t mode;
  };
  static const Case cases[] = {
      {true, false, false, 1}, {false, true, false, 2}, {true, true, false, 3},
      {false, false, true, 4}, {true, false, true, 5},  {false, true, true, 6},
      {true, true, true, 7},
  };

  for (const Case& c : cases) {
    sumo::MiniGameStrategy game;
    sumo::MiniGameInput in;
    startMatch(game, in);

    in.line.front_left = c.fl;
    in.line.front_right = c.fr;
    in.line.rear = c.rear;
    in.now_ms += 10;
    const sumo::MiniGameOutput out = game.update(in);

    CHECK(out.state == sumo::MiniGameState::EDGE);
    CHECK(out.edge_mode == c.mode);
    // The first phase is always a retreat, never a drive over the line.
    if (!c.rear) {
      CHECK(out.wheels.left <= 0.0f && out.wheels.right <= 0.0f);
    }
  }
}

static void testMiniGameLineOutranksPush() {
  sumo::MiniGameStrategy game;
  sumo::MiniGameInput in;
  startMatch(game, in);

  in.left_mm = 200;  // pushing
  in.now_ms += 10;
  CHECK(game.update(in).state == sumo::MiniGameState::PUSH);

  in.line.front_left = true;
  in.now_ms += 10;
  const sumo::MiniGameOutput out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::EDGE);
  CHECK(out.wheels.left < 0.0f && out.wheels.right < 0.0f);
}

static void testMiniGameEscapesThenResumes() {
  sumo::MiniGameStrategy game;
  sumo::MiniGameInput in;
  startMatch(game, in);

  const uint32_t t = in.now_ms;
  in.line.front_left = true;
  in.now_ms = t + 10;
  CHECK(game.update(in).state == sumo::MiniGameState::EDGE);

  in.line.front_left = false;
  in.now_ms = t + 10 + sumo::kEdgeBackMs + sumo::kEdgeTurnMs;
  const sumo::MiniGameOutput out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::SCAN);
  CHECK(out.wheels.left > 0.0f && out.wheels.right > 0.0f);  // inward
}

static void testMiniGameLineFaultStops() {
  sumo::MiniGameStrategy game;
  sumo::MiniGameInput in;
  startMatch(game, in);

  in.line.front_left = true;
  in.now_ms += 10;
  game.update(in);

  // Stay on white; each completed retreat restarts the escape.
  for (int i = 0; i < 20 && game.state() != sumo::MiniGameState::DONE; ++i) {
    in.now_ms += sumo::kEdgeBackMs + sumo::kEdgeTurnMs;
    game.update(in);
  }

  CHECK(game.state() == sumo::MiniGameState::DONE);
  CHECK(game.end() == sumo::MiniGameEnd::LINE);
  const sumo::MiniGameOutput out = game.update(in);
  CHECK(!out.motors_enabled);
  CHECK(out.wheels.left == 0.0f && out.wheels.right == 0.0f);
}

static void testMiniGameTimeEnds() {
  sumo::MiniGameStrategy game;
  sumo::MiniGameInput in;
  startMatch(game, in);

  const uint32_t run_start = in.now_ms;
  in.now_ms = run_start + sumo::kMatchMs;
  const sumo::MiniGameOutput out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::DONE);
  CHECK(out.end == sumo::MiniGameEnd::TIME);
  CHECK(!out.motors_enabled);
}

static void testMiniGameGuardAndBonusLock() {
  sumo::MiniGameStrategy game;
  sumo::MiniGameInput in;
  startMatch(game, in);
  uint32_t t = in.now_ms;

  for (int i = 0; i < sumo::kGuardAfterPushes; ++i) {
    const sumo::MiniGameOutput out = pushOnce(game, in, t);
    CHECK(out.state == sumo::MiniGameState::SCAN);
  }
  CHECK(game.pushes() == sumo::kGuardAfterPushes);

  in.now_ms = t + 10;
  sumo::MiniGameOutput out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::GUARD);
  CHECK(out.bonus_locked_s > 0);
  CHECK(out.bonus_locked_s < sumo::kMatchMs / 1000);

  const uint32_t locked = out.bonus_locked_s;

  // The bonus is irrevocable: time passing and new objects cannot change it.
  in.now_ms += 5000;
  out = game.update(in);
  CHECK(out.bonus_locked_s == locked);
  CHECK(out.pushes == sumo::kGuardAfterPushes);

  // A new arrival wakes the guard after the cooldown.
  in.left_mm = 250;
  in.now_ms += 10;
  out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::GUARD);
  CHECK(out.wheels.left > 0.0f && out.wheels.right > 0.0f);
  CHECK(out.bonus_locked_s == locked);
}

static void testMiniGameGuardIgnoresDistantObject() {
  sumo::MiniGameStrategy game;
  sumo::MiniGameInput in;
  startMatch(game, in);
  uint32_t t = in.now_ms;

  for (int i = 0; i < sumo::kGuardAfterPushes; ++i) {
    pushOnce(game, in, t);
  }
  in.now_ms = t + 10;
  CHECK(game.update(in).state == sumo::MiniGameState::GUARD);

  // 350 mm is outside kGuardMm: hold still.
  in.left_mm = 350;
  in.now_ms += 10;
  const sumo::MiniGameOutput out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::GUARD);
  CHECK(out.wheels.left == 0.0f && out.wheels.right == 0.0f);
}

static void testMiniGameDoneIsFinal() {
  sumo::MiniGameStrategy game;
  sumo::MiniGameInput in;
  startMatch(game, in);

  in.now_ms = in.now_ms + sumo::kMatchMs;
  CHECK(game.update(in).state == sumo::MiniGameState::DONE);

  in.start_pressed = true;
  in.now_ms += 1000;
  const sumo::MiniGameOutput out = game.update(in);
  CHECK(out.state == sumo::MiniGameState::DONE);
  CHECK(!out.motors_enabled);
}

// ---------------------------------------------------------------------------
int main() {
  std::printf("sumo core tests\n");

  testConfig();
  testConfigValidationRejectsBadGeometry();
  testBenchConfig();
  testUltrasonicRange();
  testProximityFusion();
  testSensorActiveLow();
  testSensorActiveHigh();
  testEdgeDetection();
  testEscapeIntent();
  testOpponentDetection();
  testDirectionBands();
  testIntentToWheels();
  testSimMotorPolarity();
  testStartupSequence();
  testEdgeOverridesStartup();
  testOpponentTrackingToAttack();
  testTurnTowardSideOpponent();
  testOpponentLossHysteresis();
  testEdgeInterruptsAttack();
  testEscapeRecoverySearch();
  testSearchIsNotConstant();
  testEdgeAlwaysBeatsOpponent();
  testBridgeDuty();
  testCommandShaperSlew();
  testCommandShaperSaturation();
  testRangingOnlyConfig();
  testEscapeCacheAgreesWithRecompute();
  testPinMapIsConsistent();
  testMiniGameModeSelection();
  testMiniGameStartSequence();
  testMiniGameForceStart();
  testMiniGameScanAlternates();
  testMiniGamePushesAndCounts();
  testMiniGameShortContactNotCounted();
  testMiniGameSteering();
  testMiniGameEdgePatterns();
  testMiniGameLineOutranksPush();
  testMiniGameEscapesThenResumes();
  testMiniGameLineFaultStops();
  testMiniGameTimeEnds();
  testMiniGameGuardAndBonusLock();
  testMiniGameGuardIgnoresDistantObject();
  testMiniGameDoneIsFinal();

  std::printf("%d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
