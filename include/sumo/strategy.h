#pragma once
// Strategy: a finite-state machine that emits movement intentions.
//
// Safety is not a state you can be talked out of. Edge detection is evaluated
// first on every tick and returns immediately, so no strategic transition can
// ever outrank it.
//
//   INITIALIZING -> IDLE -> SEARCHING
//   SEARCHING  + opponent      -> TRACKING
//   TRACKING   + centred       -> ATTACKING
//   TRACKING   + opponent lost -> SEARCHING
//   ATTACKING  + off centre    -> TRACKING
//   ATTACKING  + opponent lost -> SEARCHING
//   any        + edge          -> EDGE_ESCAPE      (overrides everything)
//   EDGE_ESCAPE + clear hold   -> RECOVERY
//   RECOVERY   + timeout       -> SEARCHING

#include <cstdint>

#include "config.h"
#include "control.h"
#include "perception.h"
#include "types.h"

namespace sumo {

struct BehaviorInput {
  uint32_t now_ms = 0;
  EdgeReport edge;
  OpponentReport opponent;
};

struct BehaviorOutput {
  State state = State::INITIALIZING;
  Intent intent = Intent::STOP;
  float speed = 0.0f;
};

// Timing and hysteresis. These are behaviour parameters, not physics, so they
// live here rather than in RobotConfig.
constexpr uint32_t kInitMs = 1200;          // sensors settle after power-up
constexpr uint32_t kIdleMs = 300;
constexpr uint8_t kOpponentOnFrames = 2;    // fast to acquire
constexpr uint8_t kOpponentOffFrames = 8;   // slow to lose (hysteresis)
constexpr uint8_t kCenterFrames = 3;
constexpr uint32_t kEdgeClearHoldMs = 150;  // keep retreating this long
constexpr uint32_t kRecoveryMs = 400;
constexpr uint32_t kSearchPeriodMs = 1200;
constexpr uint32_t kSearchRotateMs = 700;

class Strategy {
 public:
  void begin(uint32_t now_ms) {
    state_ = State::INITIALIZING;
    state_since_ = now_ms;
    last_edge_ms_ = now_ms;
    opp_on_ = 0;
    opp_off_ = 0;
    centered_ = 0;
    search_flip_ = 0;
    last_search_period_ = 0;
    escape_intent_ = Intent::BACKWARD;
  }

  State state() const { return state_; }

  BehaviorOutput update(const BehaviorInput& in, const RobotConfig& cfg) {
    BehaviorOutput out;
    const uint32_t now = in.now_ms;

    // ---- safety first, always --------------------------------------------
    if (in.edge.detected) {
      ensureEscapeCache(cfg);
      if (state_ != State::EDGE_ESCAPE) enter(State::EDGE_ESCAPE, now);
      last_edge_ms_ = now;
      escape_intent_ = escapeIntent(cfg, in.edge, outward_);
      out.state = state_;
      out.intent = escape_intent_;
      out.speed = cfg.escape_speed;
      return out;
    }

    // ---- opponent filtering (runs every tick) -----------------------------
    if (in.opponent.detected) {
      opp_off_ = 0;
      if (opp_on_ < 255) ++opp_on_;
    } else {
      opp_on_ = 0;
      if (opp_off_ < 255) ++opp_off_;
    }
    const bool opponent_visible = opp_on_ >= kOpponentOnFrames;
    const bool opponent_lost = opp_off_ >= kOpponentOffFrames;

    switch (state_) {
      case State::INITIALIZING:
        out.intent = Intent::STOP;
        if (now - state_since_ >= kInitMs) enter(State::IDLE, now);
        break;

      case State::IDLE:
        if (now - state_since_ >= kIdleMs) {
          enter(State::SEARCHING, now);
          out.intent = searchIntent(now);
          out.speed = cfg.search_speed;
        } else {
          out.intent = Intent::STOP;
        }
        break;

      case State::SEARCHING:
        if (opponent_visible) {
          enter(State::TRACKING, now);
          out.intent = turnToward(in.opponent.direction);
          out.speed = cfg.search_speed;
          break;
        }
        out.intent = searchIntent(now);
        out.speed = cfg.search_speed;
        break;

      case State::TRACKING:
        if (opponent_lost) {
          enter(State::SEARCHING, now);
          out.intent = Intent::STOP;
          break;
        }
        if (in.opponent.direction == Direction::FRONT) {
          if (++centered_ >= kCenterFrames) {
            enter(State::ATTACKING, now);
            out.intent = Intent::FORWARD;
            out.speed = cfg.max_speed;
            break;
          }
        } else {
          centered_ = 0;
        }
        out.intent = turnToward(in.opponent.direction);
        out.speed = cfg.search_speed;
        break;

      case State::ATTACKING:
        if (opponent_lost) {
          enter(State::SEARCHING, now);
          out.intent = Intent::STOP;
          break;
        }
        // Only a *seen* opponent that has moved off centre ends the attack.
        // A one- or two-frame dropout must not stop the push, so the frame
        // counter keeps attacking until kOpponentOffFrames is reached.
        if (in.opponent.detected && in.opponent.direction != Direction::FRONT) {
          if (++centered_ >= kCenterFrames) {
            enter(State::TRACKING, now);
            out.intent = turnToward(in.opponent.direction);
            out.speed = cfg.search_speed;
            break;
          }
        } else {
          centered_ = 0;
        }
        out.intent = Intent::FORWARD;
        out.speed = cfg.max_speed;
        break;

      case State::EDGE_ESCAPE:
        // Reached only when the edge is no longer detected.
        if (now - last_edge_ms_ < kEdgeClearHoldMs) {
          out.intent = escape_intent_;
          out.speed = cfg.escape_speed;
        } else {
          enter(State::RECOVERY, now);
          out.intent = Intent::STOP;
        }
        break;

      case State::RECOVERY:
        if (now - state_since_ >= kRecoveryMs) {
          enter(State::SEARCHING, now);
          out.intent = searchIntent(now);
          out.speed = cfg.search_speed;
          break;
        }
        // Sweep both ways so the scan is not predictable.
        out.intent = ((now - state_since_) / 200) % 2 ? Intent::ROTATE_LEFT
                                                      : Intent::ROTATE_RIGHT;
        out.speed = cfg.search_speed;
        break;
    }

    out.state = state_;
    return out;
  }

 private:
  void enter(State s, uint32_t now) {
    state_ = s;
    state_since_ = now;
    centered_ = 0;
    if (s == State::SEARCHING) last_search_period_ = 0;
  }

  // One-time cost: the outward unit vector of every sensor. Computed on the
  // first edge event after a (re)configuration, then reused for the life of the
  // robot so the safety path never calls sqrt().
  void ensureEscapeCache(const RobotConfig& cfg) {
    if (escape_ready_) return;
    for (uint8_t i = 0; i < kMaxSensors; ++i) {
      outward_[i] = (i < cfg.sensor_count)
                        ? cfg.sensors[i].position_mm.normalized()
                        : Vec2{0.0f, 0.0f};
    }
    escape_ready_ = true;
  }

  static Intent turnToward(Direction d) {
    switch (d) {
      case Direction::FRONT: return Intent::FORWARD;
      case Direction::FRONT_LEFT: return Intent::TURN_LEFT;
      case Direction::FRONT_RIGHT: return Intent::TURN_RIGHT;
      case Direction::LEFT: return Intent::ROTATE_LEFT;
      case Direction::RIGHT: return Intent::ROTATE_RIGHT;
      case Direction::REAR_LEFT: return Intent::ROTATE_LEFT;
      case Direction::REAR_RIGHT: return Intent::ROTATE_RIGHT;
      case Direction::REAR: return Intent::ROTATE_LEFT;
      case Direction::NONE: return Intent::STOP;
    }
    return Intent::STOP;
  }

  // Alternate rotation and forward motion, flipping the rotation direction each
  // period so the search cannot be predicted.
  Intent searchIntent(uint32_t now) {
    const uint32_t t = now - state_since_;
    const uint32_t period = t / kSearchPeriodMs;
    if (period != last_search_period_) {
      last_search_period_ = period;
      search_flip_ ^= 1u;
    }
    const uint32_t phase = t % kSearchPeriodMs;
    if (phase < kSearchRotateMs) {
      return search_flip_ ? Intent::ROTATE_LEFT : Intent::ROTATE_RIGHT;
    }
    return Intent::FORWARD;
  }

  State state_ = State::INITIALIZING;
  uint32_t state_since_ = 0;
  uint32_t last_edge_ms_ = 0;
  uint8_t opp_on_ = 0;
  uint8_t opp_off_ = 0;
  uint8_t centered_ = 0;
  uint32_t last_search_period_ = 0;
  uint8_t search_flip_ = 0;
  Intent escape_intent_ = Intent::BACKWARD;
  Vec2 outward_[kMaxSensors];
  bool escape_ready_ = false;
};

}  // namespace sumo
