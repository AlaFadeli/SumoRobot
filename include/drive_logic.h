#pragma once
// Shared driving logic for the sumo robot.
//
// Geometry measured from chassis_option3i_light.step (197.5 x 194.2 x 73.5 mm).
// In that model +Y is the REAR (rear plate at y=+100) and -Y is the nose
// (blade tip at y=-94.2). This firmware uses its own frame instead: +X is
// forward, +Y is left, origin at the drive axle.
//
// Robot frame:
//
//            +X (forward, blade)
//                 ^
//        FL o     |     o FR
//                 |
//          -------+-------  drive axle (y = 0 in this frame)
//                 |
//                 o R       rear sensor
//
// Priority:
//   rear white  -> never reverse (advance, or pivot if boxed in)
//   front white -> retreat away from that side
//   otherwise   -> attack
//
// No Arduino calls and no delays in the decision path, so it can be tested
// on the host and reused unchanged once the motors exist.

#include <stdint.h>
#include <math.h>

namespace drive {

// ---------------------------------------------------------------------------
// Wiring
// ---------------------------------------------------------------------------

constexpr uint8_t SENSOR_COUNT = 3;

// Index 0 = FRONT_LEFT, 1 = FRONT_RIGHT, 2 = REAR.
// RoboKO harness: GPIO 1 / 2 / 10.
constexpr uint8_t SENSOR_PIN[SENSOR_COUNT] = {1, 2, 10};

// ---------------------------------------------------------------------------
// Geometry, metres
// ---------------------------------------------------------------------------

// Measured from the model: drive axle at y=-37 mm, ends at y=-94.2 (ramp) and
// y=+100 (flat plate). The axle is therefore 57.2 mm from the ramp end and
// 137.0 mm from the plate end. The axle is at the BACK, so the nose is the
// plate end: 137 mm of chassis sits ahead of the wheels.
constexpr float AXLE_TO_NOSE = 0.137f;  // front overhang
constexpr float AXLE_TO_TAIL = 0.057f;  // rear overhang

// Sensors sit 20 mm behind the nose. This is the number that decides whether
// edge detection can work: it is how far the sensors lead the wheels.
constexpr float SENSOR_FROM_NOSE = 0.020f;
constexpr float FRONT_SENSOR_X   = AXLE_TO_NOSE - SENSOR_FROM_NOSE;  // +0.117
constexpr float FRONT_SENSOR_Y   = 0.060f;  // 120 mm apart, inboard of the wheels

// Rear sensor: 45 mm behind the axle, 12 mm in from the tail.
constexpr float REAR_SENSOR_X = -0.045f;

struct SensorGeom {
  float x;
  float y;
};

constexpr SensorGeom SENSOR_GEOM[SENSOR_COUNT] = {
    {FRONT_SENSOR_X, +FRONT_SENSOR_Y},  // front left
    {FRONT_SENSOR_X, -FRONT_SENSOR_Y},  // front right
    {REAR_SENSOR_X, 0.0f},              // rear centre
};

// ---------------------------------------------------------------------------
// Timing. Worst-case detection latency = POLL_US * CONFIRM_READS.
// ---------------------------------------------------------------------------

constexpr uint32_t POLL_US       = 200;  // one sensor pass every 200 us
constexpr uint8_t  CONFIRM_READS = 3;    // consecutive equal reads to accept

// ---------------------------------------------------------------------------
// Motion
// ---------------------------------------------------------------------------

constexpr float V_MAX     = 0.35f;  // m/s per wheel
constexpr float WHEELBASE = 0.160f; // TRACK WIDTH: wheel centres 160 mm apart
constexpr float MOTOR_TAU = 0.060f; // s, first-order response of the drivetrain

// Ring radius. 0.385 = mini sumo (77 cm dohyo). 0.77 = the 20 cm class.
constexpr float RING_RADIUS = 0.77f;

// Keep retreating for this long after the last white reading.
constexpr uint32_t ESCAPE_HOLD_MS = 200;

// ---------------------------------------------------------------------------
// Wheel command: -1..1 per side, positive = forward
// ---------------------------------------------------------------------------
struct Cmd {
  float left;
  float right;
};

constexpr Cmd CMD_FORWARD{1.00f, 1.00f};
constexpr Cmd CMD_REVERSE{-0.70f, -0.70f};
constexpr Cmd CMD_CREEP_BACK{-0.35f, -0.35f};
constexpr Cmd CMD_BACK_RIGHT{-0.20f, -0.80f};  // retreat, rotate clockwise
constexpr Cmd CMD_BACK_LEFT{-0.80f, -0.20f};   // retreat, rotate anticlockwise
constexpr Cmd CMD_PIVOT_RIGHT{0.80f, -0.80f};  // in place, clockwise
constexpr Cmd CMD_PIVOT_LEFT{-0.80f, 0.80f};   // in place, anticlockwise

// ---------------------------------------------------------------------------
// Sensor debounce
// ---------------------------------------------------------------------------
struct Debouncer {
  bool stable = false;
  uint8_t count = 0;

  bool update(bool raw) {
    if (raw == stable) {
      count = 0;
      return false;
    }
    if (++count >= CONFIRM_READS) {
      stable = raw;
      count = 0;
      return true;
    }
    return false;
  }
};

// ---------------------------------------------------------------------------
// Decision logic
// ---------------------------------------------------------------------------
enum class Mode : uint8_t { ATTACK, ESCAPE, ADVANCE, TRAPPED };

struct Logic {
  Mode mode = Mode::ATTACK;
  uint32_t escapeUntilMs = 0;

  Cmd decide(const bool white[SENSOR_COUNT], uint32_t nowMs) {
    const bool fl = white[0];
    const bool fr = white[1];
    const bool rear = white[2];
    const bool front = fl || fr;

    // 1. Rear sensor outranks everything: reversing while it sees white drives
    //    the wheels over the back edge.
    if (rear) {
      if (front) {
        // Boxed in. Pivoting keeps the rear sensor's position fixed.
        mode = Mode::TRAPPED;
        if (fl && !fr) return CMD_PIVOT_RIGHT;
        if (fr && !fl) return CMD_PIVOT_LEFT;
        return CMD_PIVOT_LEFT;
      }
      mode = Mode::ADVANCE;
      return CMD_FORWARD;
    }

    // 2. Front edge: retreat, rotating away from the side that saw it.
    if (front) {
      escapeUntilMs = nowMs + ESCAPE_HOLD_MS;
      mode = Mode::ESCAPE;
      if (fl && fr) return CMD_REVERSE;
      if (fl) return CMD_BACK_RIGHT;
      return CMD_BACK_LEFT;
    }

    // 3. Still inside the hold window: do not re-attack yet.
    if (nowMs < escapeUntilMs) {
      mode = Mode::ESCAPE;
      return CMD_CREEP_BACK;
    }

    // 4. Clear: attack.
    mode = Mode::ATTACK;
    return CMD_FORWARD;
  }
};

// ---------------------------------------------------------------------------
// Differential drive model with a first-order motor lag, so the simulation
// shows the overshoot a real drivetrain has instead of an instant reversal.
// ---------------------------------------------------------------------------
struct Pose {
  float x = 0.0f;
  float y = 0.0f;
  float theta = 0.0f;  // radians, 0 = +X
};

struct SimBot {
  Pose p;
  float v = 0.0f;    // m/s, actual
  float w = 0.0f;    // rad/s, actual
  float vl = 0.0f;   // actual left wheel speed
  float vr = 0.0f;   // actual right wheel speed

  void step(const Cmd& c, float dt) {
    const float vlCmd = c.left * V_MAX;
    const float vrCmd = c.right * V_MAX;
    const float k = dt / (MOTOR_TAU + dt);
    vl += (vlCmd - vl) * k;
    vr += (vrCmd - vr) * k;

    v = 0.5f * (vl + vr);
    w = (vr - vl) / WHEELBASE;
    p.x += v * cosf(p.theta) * dt;
    p.y += v * sinf(p.theta) * dt;
    p.theta += w * dt;
  }
};

// ---------------------------------------------------------------------------
// Arena geometry for the hardware-free simulation
// ---------------------------------------------------------------------------
inline void sensorPoint(const Pose& p, uint8_t i, float& sx, float& sy) {
  const SensorGeom& g = SENSOR_GEOM[i];
  sx = p.x + cosf(p.theta) * g.x - sinf(p.theta) * g.y;
  sy = p.y + sinf(p.theta) * g.x + cosf(p.theta) * g.y;
}

inline bool sensorSeesWhite(const Pose& p, uint8_t i) {
  float sx, sy;
  sensorPoint(p, i, sx, sy);
  return (sx * sx + sy * sy) > (RING_RADIUS * RING_RADIUS);
}

// Distance the robot travels after the command before the wheels actually
// reverse: a first estimate of how much margin the sensor position buys.
inline float reactionTravel() {
  // step from +V_MAX to -0.70*V_MAX through a first-order lag
  return (V_MAX + 0.70f * V_MAX) * MOTOR_TAU;
}

}  // namespace drive
