#pragma once
// Perception: turns calibrated sensor states into two independent reports.
//
// Edge detection and opponent detection are deliberately separate types with
// separate evaluators. They are different sensing tasks and are never mixed.

#include <cstdint>

#include <cstdlib>

#include "config.h"
#include "types.h"

namespace sumo {

// ---------------------------------------------------------------------------
// Dohyo edge
// ---------------------------------------------------------------------------
struct EdgeReport {
  bool detected = false;
  uint32_t active_mask = 0;   // bit i set = cfg.sensors[i] is detecting
  uint8_t active_count = 0;
  Vec2 escape_dir;            // chassis frame, points toward the dohyo interior
  float mean_x_mm = 0.0f;     // lateral bias of the active sensors
};

struct EdgeDetector {
  // `detecting` is indexed exactly like cfg.sensors.
  static EdgeReport evaluate(const RobotConfig& cfg, const bool* detecting,
                             uint32_t now_ms) {
    (void)now_ms;
    EdgeReport r;

    for (uint8_t i = 0; i < cfg.sensor_count && i < kMaxSensors; ++i) {
      const SensorConfig& s = cfg.sensors[i];
      if (s.role != SensorRole::EDGE || !s.present || !detecting[i]) continue;

      r.detected = true;
      r.active_mask |= (1u << i);
      ++r.active_count;
      r.mean_x_mm += s.position_mm.x;

      // The boundary lies at the sensor, so the interior is the opposite
      // direction from the chassis centre to that sensor.
      const Vec2 outward = s.position_mm.normalized();
      r.escape_dir = r.escape_dir - outward;
    }

    if (r.active_count > 0) r.mean_x_mm /= static_cast<float>(r.active_count);
    return r;
  }
};

// ---------------------------------------------------------------------------
// Opponent
// ---------------------------------------------------------------------------
struct OpponentReport {
  bool detected = false;
  Direction direction = Direction::NONE;
  uint32_t active_mask = 0;
  uint8_t active_count = 0;
};

inline Direction directionFromOrientation(float deg) {
  // Normalise to (-180, 180].
  while (deg <= -180.0f) deg += 360.0f;
  while (deg > 180.0f) deg -= 360.0f;

  if (deg > -30.0f && deg <= 30.0f) return Direction::FRONT;
  if (deg > 30.0f && deg <= 75.0f) return Direction::FRONT_LEFT;
  if (deg > 75.0f && deg <= 120.0f) return Direction::LEFT;
  if (deg > 120.0f) return Direction::REAR_LEFT;
  if (deg > -75.0f && deg <= -30.0f) return Direction::FRONT_RIGHT;
  if (deg > -120.0f && deg <= -75.0f) return Direction::RIGHT;
  return Direction::REAR_RIGHT;
}

// A distance measurement from a ranging sensor. `valid` means something was
// seen inside the sensor's usable window; an empty cone is not a detection.
struct ProximitySample {
  bool valid = false;
  uint16_t distance_mm = 0;
};

struct OpponentDetector {
  static OpponentReport evaluate(const RobotConfig& cfg, const bool* detecting,
                                 uint32_t now_ms) {
    (void)now_ms;
    OpponentReport r;

    for (uint8_t i = 0; i < cfg.sensor_count && i < kMaxSensors; ++i) {
      const SensorConfig& s = cfg.sensors[i];
      if (s.role != SensorRole::OPPONENT || !s.present || !detecting[i]) continue;

      r.detected = true;
      r.active_mask |= (1u << i);
      ++r.active_count;

      // First hit wins. With a single forward-facing sensor that is FRONT;
      // a multi-sensor array would need a fusion rule, which the hardware does
      // not currently justify.
      if (r.direction == Direction::NONE) {
        r.direction = directionFromOrientation(s.orientation_deg);
      }
    }
    return r;
  }

  // Fuse the ranging sensors. The sample nearest to straight ahead wins, so a
  // front pair reporting together reads as FRONT rather than as two flanks.
  // Side ultrasonic are included on the same footing: whichever sensor has the
  // smallest absolute bearing is the one the robot should turn toward.
  static OpponentReport evaluateProximity(const RobotConfig& cfg,
                                          const ProximitySample* us,
                                          const ProximitySample* tof,
                                          uint32_t now_ms) {
    (void)now_ms;
    OpponentReport r;
    float best_abs = 1e6f;

    auto consider = [&](const ProximitySample& s, float angle_deg,
                        uint32_t bit) {
      if (!s.valid) return;
      r.detected = true;
      r.active_mask |= bit;
      ++r.active_count;
      const float a = angle_deg < 0.0f ? -angle_deg : angle_deg;
      if (a < best_abs) {
        best_abs = a;
        r.direction = directionFromOrientation(angle_deg);
      }
    };

    for (uint8_t i = 0; i < kMaxUltrasonic; ++i) {
      if (!cfg.ultrasonic[i].present) continue;
      consider(us[i], cfg.ultrasonic[i].orientation_deg, 1u << i);
    }
    for (uint8_t i = 0; i < kMaxToF; ++i) {
      if (!cfg.tof[i].present) continue;
      consider(tof[i], cfg.tof[i].orientation_deg, 1u << (16u + i));
    }
    return r;
  }
};

}  // namespace sumo
