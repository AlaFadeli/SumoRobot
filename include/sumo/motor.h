#pragma once
// Motor output shaping. Pure arithmetic, no Arduino, so the host tests cover
// the parts that decide how hard the BTS7960 is driven.
//
// Two things happen between the strategy's normalised -1..1 command and the
// PWM registers:
//
//   1. Slew limiting. The command may only change by `slew_per_s` per second.
//      This is what keeps the current draw inside the pack's limit and stops
//      the robot from doing a wheelie when the state machine slams from STOP to
//      ATTACK. It costs one multiply per side per tick.
//
//   2. Deadband lift. Real gearmotors do not turn below a few percent duty; a
//      small command would otherwise be silently lost. A non-zero magnitude is
//      stretched from [0,1] onto [deadband,1], while exactly zero stays zero so
//      STOP still coasts.
//
// The bridge direction is *not* decided here: the command's sign alone selects
// LPWM or RPWM. BTS7960 has no direction pin and no brake, so a sign change is
// always a coast-then-drive, never a shoot-through.

#include <cmath>
#include <cstdint>

namespace sumo {

struct BridgeDuty {
  uint16_t forward = 0;  // LPWM
  uint16_t reverse = 0;  // RPWM
};

struct MotorOutput {
  BridgeDuty left;
  BridgeDuty right;
};

// The control loop shapes the command; a bridge only has to push the two
// half-bridge duties onto its pins. Keeping this interface free of Arduino
// lets the bench and the host tests substitute a recorder.
//
// `setEnabled(false)` must remove drive power, not just zero the duty: the
// BTS7960 enables are the only thing between a bug and a moving wheel, so the
// RoboKO build keeps them low until START has been pressed and the countdown
// has finished.
class IBridgeDriver {
 public:
  virtual ~IBridgeDriver() = default;
  virtual void write(const MotorOutput& out) = 0;
  virtual void coast() = 0;
  virtual void setEnabled(bool enabled) { (void)enabled; }
};

class NullBridgeDriver : public IBridgeDriver {
 public:
  void write(const MotorOutput&) override {}
  void coast() override {}
};

// How hard a magnitude is driven, before quantisation. `deadband` is a
// fraction of full scale, 0..1.
inline float liftDeadband(float magnitude, float deadband) {
  if (magnitude <= 0.0f) return 0.0f;
  if (magnitude > 1.0f) magnitude = 1.0f;
  if (deadband < 0.0f) deadband = 0.0f;
  if (deadband > 0.95f) deadband = 0.95f;
  return deadband + magnitude * (1.0f - deadband);
}

// One side: a signed command becomes a single active half-bridge. Exactly zero
// leaves both halves off, which is the only safe representation of STOP.
inline BridgeDuty bridgeDuty(float command, uint8_t bits, uint8_t deadband_duty) {
  BridgeDuty d;
  if (command == 0.0f) return d;

  const int32_t full = (int32_t{1} << bits) - 1;
  const float deadband = static_cast<float>(deadband_duty) / static_cast<float>(full);
  const float magnitude = liftDeadband(std::fabs(command), deadband);
  int32_t duty = static_cast<int32_t>(magnitude * static_cast<float>(full) + 0.5f);
  if (duty > full) duty = full;
  if (duty < 0) duty = 0;

  if (command > 0.0f) {
    d.forward = static_cast<uint16_t>(duty);
  } else {
    d.reverse = static_cast<uint16_t>(duty);
  }
  return d;
}

// Stateful shaper. One instance owns both sides; call update() once per tick.
class CommandShaper {
 public:
  void configure(uint8_t bits, uint8_t deadband_duty, float slew_per_s) {
    bits_ = bits;
    deadband_duty_ = deadband_duty;
    slew_per_s_ = slew_per_s;
  }

  // Advance the normalised commands toward their targets and return the duties.
  MotorOutput update(float left, float right, float dt_s) {
    const float max_delta = slew_per_s_ * (dt_s > 0.0f ? dt_s : 0.0f);
    left_ = slew(left_, clamp(left), max_delta);
    right_ = slew(right_, clamp(right), max_delta);

    MotorOutput out;
    out.left = bridgeDuty(left_, bits_, deadband_duty_);
    out.right = bridgeDuty(right_, bits_, deadband_duty_);
    return out;
  }

  // Drop to zero immediately. Used on boot, on a fault and before power-down.
  void reset() {
    left_ = 0.0f;
    right_ = 0.0f;
  }

  float left() const { return left_; }
  float right() const { return right_; }

 private:
  static float clamp(float v) {
    if (v > 1.0f) return 1.0f;
    if (v < -1.0f) return -1.0f;
    return v;
  }

  static float slew(float current, float target, float max_delta) {
    const float delta = target - current;
    if (delta > max_delta) return current + max_delta;
    if (delta < -max_delta) return current - max_delta;
    return target;
  }

  uint8_t bits_ = 8;
  uint8_t deadband_duty_ = 0;
  float slew_per_s_ = 8.0f;
  float left_ = 0.0f;
  float right_ = 0.0f;
};

}  // namespace sumo
