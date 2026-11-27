#pragma once
// Sensor acquisition: polarity handling and debouncing.
//
// The module only produces a comparator bit. Calibrated polarity turns that
// into "target detected"; consecutive-read confirmation turns it into a state
// that does not chatter on noise.

#include <cstdint>

#include "config.h"
#include "types.h"

namespace sumo {

// Hardware port abstraction, so the core never includes Arduino.h and can be
// exercised on the host.
class IDigitalInput {
 public:
  virtual ~IDigitalInput() = default;
  virtual bool read(uint8_t gpio) = 0;  // true = pin HIGH
};

struct SensorState {
  bool detecting = false;     // calibrated: true = target present (white)
  bool raw_high = false;      // last raw pin level
  uint32_t last_change_ms = 0;
  uint32_t changes = 0;       // diagnostic: how often it toggled
};

class IrSensor {
 public:
  IrSensor(const SensorConfig& cfg, IDigitalInput& input)
      : cfg_(cfg), input_(input) {}

  // Call at a fixed rate. confirm_reads consecutive equal samples are required
  // before the detected state changes.
  void update(uint32_t now_ms, uint8_t confirm_reads) {
    const bool high = input_.read(cfg_.gpio);
    state_.raw_high = high;

    const bool detected = (cfg_.polarity == Polarity::ACTIVE_LOW) ? !high : high;
    if (detected == state_.detecting) {
      agree_ = 0;
      return;
    }
    if (++agree_ >= confirm_reads) {
      state_.detecting = detected;
      state_.last_change_ms = now_ms;
      ++state_.changes;
      agree_ = 0;
    }
  }

  bool detecting() const { return state_.detecting; }
  const SensorState& state() const { return state_; }
  const SensorConfig& config() const { return cfg_; }

 private:
  const SensorConfig& cfg_;
  IDigitalInput& input_;
  SensorState state_;
  uint8_t agree_ = 0;
};

// ---------------------------------------------------------------------------
// Ultrasonic ranging maths
//
// The module reports the round-trip echo width. Sound travels 0.343 mm/us, so
// the one-way distance is width * 343 / 2000. Pure arithmetic, so the host can
// test it without a sensor.
// ---------------------------------------------------------------------------
inline bool ultraRangeValid(uint16_t min_mm, uint16_t max_mm,
                            uint32_t duration_us, uint16_t& distance_mm) {
  const uint32_t mm = (duration_us * 343u) / 2000u;
  if (mm < min_mm || mm > max_mm) return false;
  distance_mm = static_cast<uint16_t>(mm);
  return true;
}

}  // namespace sumo
