#pragma once
// Control: movement intentions become wheel commands, wheel commands become
// hardware writes. Nothing here knows about strategy or sensors.

#include <cmath>
#include <cstdint>

#include "config.h"
#include "perception.h"
#include "types.h"

namespace sumo {

// ---------------------------------------------------------------------------
// Intent -> wheel speeds
//
// Differential drive. Left wheel sits at +X, so a positive heading rate means
// the right wheel travels further: turning left requires right > left.
// ---------------------------------------------------------------------------
inline WheelCommand intentToWheels(Intent intent, float speed) {
  const float s = speed;
  const float arc = 0.55f;  // inner wheel factor for arcing turns

  switch (intent) {
    case Intent::STOP: return {0.0f, 0.0f};
    case Intent::FORWARD: return {s, s};
    case Intent::BACKWARD: return {-s, -s};
    case Intent::TURN_LEFT: return {arc * s, s};
    case Intent::TURN_RIGHT: return {s, arc * s};
    case Intent::ROTATE_LEFT: return {-s, s};
    case Intent::ROTATE_RIGHT: return {s, -s};
    // Reverse while rotating: the slower wheel is the one being dragged.
    case Intent::BACK_LEFT: return {-s, -arc * s};
    case Intent::BACK_RIGHT: return {-arc * s, -s};
  }
  return {0.0f, 0.0f};
}

// ---------------------------------------------------------------------------
// Edge escape direction
//
// Each detected edge sensor makes one direction unsafe: the one that carries
// that sensor further outside. A candidate move is rejected if it does that for
// any active sensor. Among the moves that remain, the one pointing most toward
// the interior wins. Sensors on opposite edges therefore cannot produce a
// translation at all, and the robot rotates instead.
//
// `outward_cached`, when given, holds the pre-normalised outward vector of every
// sensor, indexed like cfg.sensors. The strategy caches it once so the 500 Hz
// path does no square roots. Passing nullptr recomputes it, which is what the
// unit tests do.
// ---------------------------------------------------------------------------
inline Intent escapeIntent(const RobotConfig& cfg, const EdgeReport& edge,
                           const Vec2* outward_cached = nullptr) {
  if (!edge.detected) return Intent::STOP;

  struct Candidate {
    Intent intent;
    Vec2 dir;
  };
  static const Candidate kCandidates[] = {
      {Intent::FORWARD, Vec2{0.0f, -1.0f}},
      {Intent::BACKWARD, Vec2{0.0f, 1.0f}},
      {Intent::TURN_LEFT, Vec2{0.7071f, -0.7071f}},
      {Intent::TURN_RIGHT, Vec2{-0.7071f, -0.7071f}},
      {Intent::BACK_LEFT, Vec2{0.7071f, 0.7071f}},
      {Intent::BACK_RIGHT, Vec2{-0.7071f, 0.7071f}},
  };

  const Vec2 want = edge.escape_dir.normalized();

  Intent best = Intent::STOP;
  float best_score = -2.0f;

  for (const Candidate& c : kCandidates) {
    bool safe = true;
    for (uint8_t i = 0; i < cfg.sensor_count && i < kMaxSensors; ++i) {
      if (!(edge.active_mask & (1u << i))) continue;
      const Vec2 outward = outward_cached ? outward_cached[i]
                                         : cfg.sensors[i].position_mm.normalized();
      if (c.dir.dot(outward) > 0.0f) {
        safe = false;
        break;
      }
    }
    if (!safe) continue;

    const float score = want.dot(c.dir);
    if (score > best_score) {
      best_score = score;
      best = c.intent;
    }
  }

  if (best != Intent::STOP) return best;

  // Boxed in: every translation drives an active sensor over its edge. A
  // rotation keeps the sensor positions, so turn away from the busiest side.
  return (edge.mean_x_mm > 0.0f) ? Intent::ROTATE_RIGHT : Intent::ROTATE_LEFT;
}

// ---------------------------------------------------------------------------
// Motor driver abstraction
// ---------------------------------------------------------------------------
class IMotorDriver {
 public:
  virtual ~IMotorDriver() = default;
  // Normalised -1..1 per side. Polarity is applied inside the driver.
  virtual void setSpeeds(float left, float right) = 0;
  virtual void stop() { setSpeeds(0.0f, 0.0f); }
};

// Records commands and integrates a differential-drive pose, so behaviour can
// be validated before any motor exists. Also used by the host tests.
class SimMotorDriver : public IMotorDriver {
 public:
  explicit SimMotorDriver(const RobotConfig& cfg) : cfg_(cfg) {}

  void setSpeeds(float left, float right) override {
    cmd_.left = clamp(left * static_cast<float>(cfg_.left_motor_direction));
    cmd_.right = clamp(right * static_cast<float>(cfg_.right_motor_direction));
  }

  const WheelCommand& command() const { return cmd_; }
  const Pose& pose() const { return pose_; }

  void integrate(float dt_s, float v_max_mps) {
    const float vl = cmd_.left * v_max_mps;
    const float vr = cmd_.right * v_max_mps;
    const float v = 0.5f * (vl + vr);
    const float w = (vr - vl) / cfg_.trackWidthM();

    const Vec2 fwd = headingVector(pose_.heading);
    pose_.p = pose_.p + fwd * (v * dt_s);
    pose_.heading += w * dt_s;
  }

 private:
  static float clamp(float v) { return v > 1.0f ? 1.0f : (v < -1.0f ? -1.0f : v); }

  const RobotConfig& cfg_;
  WheelCommand cmd_;
  Pose pose_;
};

}  // namespace sumo
