#pragma once
// RoboKO 2026 mini-game strategy.
//
// Same shape as `Strategy` in strategy.h: pure logic, no Arduino, no
// allocation, so the whole match can be replayed on the host. It differs in one
// important way: the white line is an *edge*, not an opponent, and it outranks
// every other behaviour on every tick.
//
// States
//   WAIT      motors off, waiting for START
//   COUNTDOWN 5 s, motors off (the rules require standing still)
//   SCAN      look for an object: spin, advance, repeat
//   PUSH      an object is within kDetectMm: steer into it
//   EDGE      a line sensor saw white: retreat, turn away, resume
//   GUARD     own half presumed clear: hold still, only answer new arrivals
//   DONE      time up or line fault: motors off
//
// Scoring model (from the rules):
//   +2 object falls, +4 object leaves the arena or crosses into the other half,
//   +1/s left once your own half is clear, -2 for an object received.
// The firmware can only observe "I pushed something for long enough"; it counts
// that as a cleared object. Once four are counted the half is presumed clear and
// the remaining time is *locked* as a bonus, because the rules make that bonus
// irrevocable.
//
// The line is read before anything else. If a retreat cannot get the robot off
// the line after kEdgeRestartLimit attempts the match is over (end = LINE)
// rather than driving blind across it: crossing ends the match anyway.

#include <cstdint>

#include "types.h"

namespace sumo {

// ---------------------------------------------------------------------------
// Build-time strategy selection (the mode DIP, read once at power-up)
// ---------------------------------------------------------------------------
enum class FirmwareMode : uint8_t {
  MINI_GAME,  // DIP open: START, countdown, 30 s match
  TEST        // DIP closed to GND: sensor dashboard, START = motor test
};

// The switch is wired to GND with the internal pull-up: closed reads LOW.
constexpr FirmwareMode modeFromDipLevel(bool pin_high) {
  return pin_high ? FirmwareMode::MINI_GAME : FirmwareMode::TEST;
}

inline const char* toString(FirmwareMode m) {
  return m == FirmwareMode::TEST ? "TEST" : "MINI-GAME";
}

// ---------------------------------------------------------------------------
// Match states and results
// ---------------------------------------------------------------------------
enum class MiniGameState : uint8_t { WAIT, COUNTDOWN, SCAN, PUSH, EDGE, GUARD, DONE };

inline const char* toString(MiniGameState s) {
  switch (s) {
    case MiniGameState::WAIT: return "WAIT";
    case MiniGameState::COUNTDOWN: return "COUNTDOWN";
    case MiniGameState::SCAN: return "SCAN";
    case MiniGameState::PUSH: return "PUSH";
    case MiniGameState::EDGE: return "EDGE";
    case MiniGameState::GUARD: return "GUARD";
    case MiniGameState::DONE: return "DONE";
  }
  return "?";
}

enum class MiniGameEnd : uint8_t {
  NONE,  // still running
  TIME,  // 30 s elapsed
  LINE   // could not get off the white line: stopped to avoid a crossing
};

inline const char* toString(MiniGameEnd e) {
  switch (e) {
    case MiniGameEnd::NONE: return "none";
    case MiniGameEnd::TIME: return "time";
    case MiniGameEnd::LINE: return "line";
  }
  return "?";
}

// Which line sensors see white. Kept as named booleans rather than a bit mask
// so the strategy does not depend on the order of cfg.sensors.
struct LineContacts {
  bool front_left = false;
  bool front_right = false;
  bool rear = false;

  bool any() const { return front_left || front_right || rear; }
};

// ---------------------------------------------------------------------------
// Behaviour parameters. These are game tactics, not physics, so they live here
// rather than in RobotConfig. The PWM counts of the reference sketch are
// divided by 255 to give the normalised -1..1 the control layer expects.
// ---------------------------------------------------------------------------
constexpr uint32_t kStartDelayMs = 5000;   // rule: stand still for 5 s
constexpr uint32_t kMatchMs = 30000;       // rule: 30 s match
constexpr uint16_t kNoEchoMm = 9999;       // "nothing in front" for a rangefinder
constexpr uint16_t kDetectMm = 400;        // laser sees an object below this
constexpr uint16_t kSideMm = 250;          // ultrasonic sees something beside us
constexpr uint32_t kSpinMs = 600;
constexpr uint32_t kAdvanceMs = 300;
constexpr uint32_t kEdgeBackMs = 250;
constexpr uint32_t kEdgeTurnMs = 250;
constexpr uint32_t kInwardMs = 600;
constexpr uint32_t kMinPushMs = 400;       // shorter contact does not count
constexpr uint8_t kGuardAfterPushes = 4;   // four objects: own half is clear
constexpr uint16_t kGuardMm = 300;
constexpr uint32_t kGuardBurstMs = 700;
constexpr uint32_t kGuardBackMs = 350;
constexpr uint32_t kGuardCooldownMs = 1500;
constexpr uint8_t kEdgeRestartLimit = 10;  // ~5 s stuck on white -> stop

// Normalised speeds, each written as the reference's PWM count over 255.
constexpr float kFullSpeed = 1.0f;
constexpr float kPivotSpeed = 180.0f / 255.0f;
constexpr float kTurnSpeed = 200.0f / 255.0f;
constexpr float kPushSpeed = 200.0f / 255.0f;
constexpr float kScanSpin = 150.0f / 255.0f;
constexpr float kScanAdvance = 150.0f / 255.0f;
constexpr float kInwardSpeed = 170.0f / 255.0f;
constexpr float kGuardPushSpeed = 160.0f / 255.0f;
constexpr float kGuardBackSpeed = 200.0f / 255.0f;

// Steering gain: 0.8 of the left/right distance error, clamped to 100 PWM
// counts, exactly as the reference sketch did it.
constexpr float kSteerGain = 0.8f;
constexpr float kSteerMaxPwm = 100.0f;
constexpr float kSteerMax = kSteerMaxPwm / 255.0f;

// ---------------------------------------------------------------------------
// Input / output
// ---------------------------------------------------------------------------
struct MiniGameInput {
  uint32_t now_ms = 0;
  bool start_pressed = false;  // debounced, true while held

  // The stand-still has already been served: begin the match now. Used by the
  // boot auto-start once its delay is over, and by START pressed during it.
  // Ignored once the match is running or finished.
  bool force_start = false;

  LineContacts line;

  // Front ToF pair, mm. kNoEchoMm when the cone is empty.
  uint16_t left_mm = kNoEchoMm;
  uint16_t right_mm = kNoEchoMm;

  // Side ultrasonic, mm. kNoEchoMm when nothing is beside us.
  uint16_t side_left_mm = kNoEchoMm;
  uint16_t side_right_mm = kNoEchoMm;
};

struct MiniGameOutput {
  MiniGameState state = MiniGameState::WAIT;
  WheelCommand wheels;  // normalised -1..1, already safe for the shaper
  bool motors_enabled = false;
  uint8_t pushes = 0;
  uint32_t bonus_locked_s = 0;
  MiniGameEnd end = MiniGameEnd::NONE;
  uint8_t edge_mode = 0;  // 1..7, diagnostic only
};

// ---------------------------------------------------------------------------
// The state machine
// ---------------------------------------------------------------------------
class MiniGameStrategy {
 public:
  void begin(uint32_t now_ms) {
    state_ = MiniGameState::WAIT;
    state_since_ = now_ms;
    run_start_ = now_ms;
    pushes_ = 0;
    bonus_locked_s_ = 0;
    end_ = MiniGameEnd::NONE;
    edge_mode_ = 0;
    edge_mask_ = 0;
    edge_restarts_ = 0;
    inward_until_ = now_ms;
    push_start_ = now_ms;
    scan_since_ = now_ms;
    scan_spinning_ = true;
    last_seen_ = 1;
    guard_cool_ = now_ms;
    guard_phase_ = 0;
    guard_since_ = now_ms;
    wheels_ = WheelCommand{};
  }

  MiniGameOutput update(const MiniGameInput& in) {
    const uint32_t now = in.now_ms;

    // A start that has already served the stand-still enters the match on this
    // very update: WAIT -> COUNTDOWN with the countdown marked as elapsed.
    if (in.force_start && state_ != MiniGameState::DONE) {
      if (state_ == MiniGameState::WAIT) enter(MiniGameState::COUNTDOWN, now);
      if (state_ == MiniGameState::COUNTDOWN) state_since_ = now - kStartDelayMs;
    }

    switch (state_) {
      case MiniGameState::WAIT:
        if (in.start_pressed) enter(MiniGameState::COUNTDOWN, now);
        break;

      case MiniGameState::COUNTDOWN:
        if (now - state_since_ >= kStartDelayMs) {
          run_start_ = now;
          pushes_ = 0;
          bonus_locked_s_ = 0;
          end_ = MiniGameEnd::NONE;
          edge_restarts_ = 0;
          guard_phase_ = 0;
          guard_cool_ = now;
          scan_spinning_ = true;
          scan_since_ = now;
          inward_until_ = now;
          enter(MiniGameState::SCAN, now);
          runScan(in, now);
        }
        break;

      case MiniGameState::DONE:
        break;

      default:
        stepRunning(in);
        break;
    }

    return output();
  }

  MiniGameState state() const { return state_; }
  uint8_t pushes() const { return pushes_; }
  uint32_t bonusLockedS() const { return bonus_locked_s_; }
  MiniGameEnd end() const { return end_; }
  bool running() const {
    return state_ == MiniGameState::SCAN || state_ == MiniGameState::PUSH ||
           state_ == MiniGameState::EDGE || state_ == MiniGameState::GUARD;
  }

 private:
  void enter(MiniGameState s, uint32_t now) {
    state_ = s;
    state_since_ = now;
    if (s == MiniGameState::WAIT || s == MiniGameState::COUNTDOWN ||
        s == MiniGameState::DONE || s == MiniGameState::GUARD) {
      wheels_ = WheelCommand{};
    }
  }

  static uint8_t maskOf(const LineContacts& c) {
    return static_cast<uint8_t>((c.front_left ? 1u : 0u) |
                                (c.front_right ? 2u : 0u) | (c.rear ? 4u : 0u));
  }

  // The reference sketch's seven escape patterns.
  static uint8_t modeOf(const LineContacts& c) {
    if (c.rear && c.front_left && c.front_right) return 7;
    if (c.rear && c.front_left) return 5;
    if (c.rear && c.front_right) return 6;
    if (c.rear) return 4;
    if (c.front_left && c.front_right) return 3;
    if (c.front_left) return 1;
    return 2;  // front-right only
  }

  // A signed command is clamped here, before the shaper: a saturated steering
  // term must never ask for more than full scale.
  static float clamp1(float v) {
    if (v > 1.0f) return 1.0f;
    if (v < -1.0f) return -1.0f;
    return v;
  }

  void drive(float left, float right) { wheels_ = WheelCommand{clamp1(left), clamp1(right)}; }

  void stepRunning(const MiniGameInput& in) {
    const uint32_t now = in.now_ms;

    if (now - run_start_ >= kMatchMs) {
      end_ = MiniGameEnd::TIME;
      enter(MiniGameState::DONE, now);
      return;
    }

    // The line outranks everything. A running EDGE keeps going until it has
    // finished its retreat, even after the sensors are already clear.
    if (state_ == MiniGameState::EDGE || in.line.any()) {
      if (state_ != MiniGameState::EDGE) startEdge(in.line, now);
      if (state_ == MiniGameState::EDGE) runEdge(in.line, now);
      return;
    }

    // Own half presumed clear: lock the remaining seconds and guard.
    if (state_ != MiniGameState::GUARD && pushes_ >= kGuardAfterPushes) {
      const uint32_t elapsed = now - run_start_;
      bonus_locked_s_ = elapsed < kMatchMs ? (kMatchMs - elapsed) / 1000u : 0u;
      guard_phase_ = 0;
      guard_cool_ = now;
      enter(MiniGameState::GUARD, now);
      return;
    }

    if (state_ == MiniGameState::GUARD) {
      runGuard(in, now);
      return;
    }

    const bool contact = in.left_mm < kDetectMm || in.right_mm < kDetectMm;
    if (contact) {
      if (state_ != MiniGameState::PUSH) {
        enter(MiniGameState::PUSH, now);
        push_start_ = now;
      }
      runPush(in.left_mm, in.right_mm, kPushSpeed);
      return;
    }

    // Leaving PUSH without a line interrupt counts the object, but only if the
    // contact lasted long enough to be a real push rather than a grazing pass.
    if (state_ == MiniGameState::PUSH && now - push_start_ > kMinPushMs) {
      ++pushes_;
    }
    if (state_ != MiniGameState::SCAN) {
      enter(MiniGameState::SCAN, now);
      scan_spinning_ = true;
      scan_since_ = now;
    }
    runScan(in, now);
  }

  void startEdge(const LineContacts& c, uint32_t now) {
    // A line interrupt during a real push still counts the object: the pusher
    // was already committed before the sensor saw white.
    if (state_ == MiniGameState::PUSH && now - push_start_ > kMinPushMs) {
      ++pushes_;
    }
    edge_mask_ = maskOf(c);
    edge_mode_ = modeOf(c);
    edge_restarts_ = 0;
    enter(MiniGameState::EDGE, now);
  }

  void runEdge(const LineContacts& c, uint32_t now) {
    const uint8_t now_mask = maskOf(c);
    if (now_mask != 0 && now_mask != edge_mask_) {
      startEdge(c, now);  // a different pattern: restart with the new one
      return;
    }

    const uint32_t t = now - state_since_;

    // Phase 1: retreat. Never translate further over the line.
    if (t < kEdgeBackMs) {
      switch (edge_mode_) {
        case 4: drive(kFullSpeed, kFullSpeed); break;            // rear: forward
        case 5:
        case 6:
        case 7: drive(-kPivotSpeed, kPivotSpeed); break;          // both ends
        default: drive(-kFullSpeed, -kFullSpeed); break;          // front
      }
      return;
    }

    // Phase 2: turn the front away from the line.
    if (t < kEdgeBackMs + kEdgeTurnMs) {
      switch (edge_mode_) {
        case 4: drive(kFullSpeed, kFullSpeed); break;
        case 5:
        case 7: drive(kTurnSpeed, -kTurnSpeed); break;  // rotate right
        case 6: drive(-kTurnSpeed, kTurnSpeed); break;  // rotate left
        case 1: drive(kTurnSpeed, -kTurnSpeed); break;
        case 2: drive(-kTurnSpeed, kTurnSpeed); break;
        default: drive(-kFullSpeed, -kFullSpeed); break;
      }
      return;
    }

    // Still white after a whole retreat: repeat it instead of driving back in.
    if (now_mask != 0) {
      if (++edge_restarts_ >= kEdgeRestartLimit) {
        end_ = MiniGameEnd::LINE;
        enter(MiniGameState::DONE, now);
        return;
      }
      state_since_ = now;
      return;
    }

    inward_until_ = now + kInwardMs;
    scan_spinning_ = false;
    scan_since_ = now;
    enter(MiniGameState::SCAN, now);
    drive(kInwardSpeed, kInwardSpeed);  // start leaving the line this tick
  }

  void runScan(const MiniGameInput& in, uint32_t now) {
    if (now < inward_until_) {
      drive(kInwardSpeed, kInwardSpeed);  // leave the line first
      return;
    }
    if (in.side_left_mm < kSideMm && in.side_left_mm <= in.side_right_mm) {
      last_seen_ = -1;
      drive(-kScanSpin, kScanSpin);
      return;
    }
    if (in.side_right_mm < kSideMm) {
      last_seen_ = 1;
      drive(kScanSpin, -kScanSpin);
      return;
    }

    const uint32_t t = now - scan_since_;
    if (scan_spinning_) {
      if (t > kSpinMs) {
        scan_spinning_ = false;
        scan_since_ = now;
      }
    } else if (t > kAdvanceMs) {
      scan_spinning_ = true;
      scan_since_ = now;
    }

    if (scan_spinning_) {
      drive(static_cast<float>(last_seen_) * kScanSpin, -static_cast<float>(last_seen_) * kScanSpin);
    } else {
      drive(kScanAdvance, kScanAdvance);
    }
  }

  void runPush(uint16_t left_mm, uint16_t right_mm, float speed) {
    const bool see_left = left_mm < kDetectMm;
    const bool see_right = right_mm < kDetectMm;

    if (see_left && see_right) {
      float turn = kSteerGain * (static_cast<float>(left_mm) -
                                 static_cast<float>(right_mm));
      if (turn > kSteerMaxPwm) turn = kSteerMaxPwm;
      if (turn < -kSteerMaxPwm) turn = -kSteerMaxPwm;
      const float tn = turn / 255.0f;
      drive(speed + tn, speed - tn);
      last_seen_ = (turn >= 0.0f) ? 1 : -1;
    } else if (see_left) {
      drive(speed - kSteerMax, speed);
      last_seen_ = -1;
    } else {
      drive(speed, speed - kSteerMax);
      last_seen_ = 1;
    }
  }

  void runGuard(const MiniGameInput& in, uint32_t now) {
    // Phase 0 may hand over to phase 1 in this same tick, so the first push
    // command is not delayed by a control period.
    if (guard_phase_ == 0) {
      if (now > guard_cool_ && (in.left_mm < kGuardMm || in.right_mm < kGuardMm)) {
        guard_phase_ = 1;
        guard_since_ = now;
      } else {
        drive(0.0f, 0.0f);
        return;
      }
    }

    if (guard_phase_ == 1) {
      runPush(in.left_mm, in.right_mm, kGuardPushSpeed);
      if (now - guard_since_ > kGuardBurstMs) {
        guard_phase_ = 2;
        guard_since_ = now;
      }
      return;
    }

    drive(-kGuardBackSpeed, -kGuardBackSpeed);
    if (now - guard_since_ > kGuardBackMs) {
      guard_phase_ = 0;
      guard_cool_ = now + kGuardCooldownMs;
    }
  }

  MiniGameOutput output() const {
    MiniGameOutput o;
    o.state = state_;
    o.motors_enabled = running();
    o.wheels = o.motors_enabled ? wheels_ : WheelCommand{};
    o.pushes = pushes_;
    o.bonus_locked_s = bonus_locked_s_;
    o.end = end_;
    o.edge_mode = edge_mode_;
    return o;
  }

  MiniGameState state_ = MiniGameState::WAIT;
  uint32_t state_since_ = 0;
  uint32_t run_start_ = 0;

  uint8_t pushes_ = 0;
  uint32_t bonus_locked_s_ = 0;
  MiniGameEnd end_ = MiniGameEnd::NONE;

  uint8_t edge_mode_ = 0;
  uint8_t edge_mask_ = 0;
  uint8_t edge_restarts_ = 0;

  uint32_t inward_until_ = 0;
  uint32_t push_start_ = 0;
  uint32_t scan_since_ = 0;
  bool scan_spinning_ = true;
  int8_t last_seen_ = 1;

  uint32_t guard_cool_ = 0;
  uint8_t guard_phase_ = 0;
  uint32_t guard_since_ = 0;

  WheelCommand wheels_;
};

}  // namespace sumo
