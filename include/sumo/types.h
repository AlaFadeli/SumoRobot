#pragma once
// Core value types. No hardware, no Arduino, no allocation.
//
// Chassis frame, exactly as the CAD model defines it:
//   X : transverse, +X = LEFT as seen by the robot facing forward
//   Y : longitudinal, forward = -Y, rear = +Y
//   Z : vertical, +Z = up
//   origin at the chassis centre
//
// Heading is measured from the forward direction (-Y), positive toward +X
// (i.e. positive heading = turned to the left).
//
// Units: lengths are millimetres in configuration (matching the CAD model) and
// metres in kinematics. Names carry the unit so the two cannot be mixed by
// accident. Speeds are normalised to -1..1.

#include <cmath>
#include <cstdint>

namespace sumo {

struct Vec2 {
  float x = 0.0f;  // +X = left
  float y = 0.0f;  // +Y = rear

  constexpr Vec2() = default;
  constexpr Vec2(float x_, float y_) : x(x_), y(y_) {}

  Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
  Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
  Vec2 operator*(float k) const { return {x * k, y * k}; }

  float dot(const Vec2& o) const { return x * o.x + y * o.y; }
  float length() const { return std::sqrt(x * x + y * y); }

  Vec2 normalized() const {
    const float l = length();
    return l > 1e-6f ? Vec2{x / l, y / l} : Vec2{0.0f, 0.0f};
  }
};

// Forward unit vector for a given heading.
inline Vec2 headingVector(float heading) {
  return Vec2{std::sin(heading), -std::cos(heading)};
}

struct Pose {
  Vec2 p;
  float heading = 0.0f;  // radians, 0 = facing -Y
};

// Where a value came from. Every physical number in the configuration carries
// one of these, so measured facts are never confused with guesses.
enum class Provenance : uint8_t {
  MEASURED_CAD,      // read from chassis_option3i_light.step
  MEASURED_HARDWARE, // measured on the assembled robot
  ESTIMATED,         // reasoned from the CAD, not verified
  UNVERIFIED         // placeholder, must be checked before use
};

inline const char* toString(Provenance p) {
  switch (p) {
    case Provenance::MEASURED_CAD: return "CAD";
    case Provenance::MEASURED_HARDWARE: return "measured";
    case Provenance::ESTIMATED: return "estimated";
    case Provenance::UNVERIFIED: return "UNVERIFIED";
  }
  return "?";
}

// A movement intention, produced by the strategy layer. The control layer
// turns it into wheel speeds; nothing above that layer knows about wheels.
enum class Intent : uint8_t {
  STOP,
  FORWARD,
  BACKWARD,
  TURN_LEFT,
  TURN_RIGHT,
  ROTATE_LEFT,
  ROTATE_RIGHT,
  BACK_LEFT,
  BACK_RIGHT
};

inline const char* toString(Intent i) {
  switch (i) {
    case Intent::STOP: return "STOP";
    case Intent::FORWARD: return "FORWARD";
    case Intent::BACKWARD: return "BACKWARD";
    case Intent::TURN_LEFT: return "TURN_LEFT";
    case Intent::TURN_RIGHT: return "TURN_RIGHT";
    case Intent::ROTATE_LEFT: return "ROTATE_LEFT";
    case Intent::ROTATE_RIGHT: return "ROTATE_RIGHT";
    case Intent::BACK_LEFT: return "BACK_LEFT";
    case Intent::BACK_RIGHT: return "BACK_RIGHT";
  }
  return "?";
}

// Direction of a detected object, relative to the robot.
enum class Direction : uint8_t {
  NONE,
  FRONT,
  FRONT_LEFT,
  FRONT_RIGHT,
  LEFT,
  RIGHT,
  REAR,
  REAR_LEFT,
  REAR_RIGHT
};

inline const char* toString(Direction d) {
  switch (d) {
    case Direction::NONE: return "NONE";
    case Direction::FRONT: return "FRONT";
    case Direction::FRONT_LEFT: return "FRONT_LEFT";
    case Direction::FRONT_RIGHT: return "FRONT_RIGHT";
    case Direction::LEFT: return "LEFT";
    case Direction::RIGHT: return "RIGHT";
    case Direction::REAR: return "REAR";
    case Direction::REAR_LEFT: return "REAR_LEFT";
    case Direction::REAR_RIGHT: return "REAR_RIGHT";
  }
  return "?";
}

// Normalised wheel speeds, +1 = full forward.
struct WheelCommand {
  float left = 0.0f;
  float right = 0.0f;
};

enum class State : uint8_t {
  INITIALIZING,
  IDLE,
  SEARCHING,
  TRACKING,
  ATTACKING,
  EDGE_ESCAPE,
  RECOVERY
};

inline const char* toString(State s) {
  switch (s) {
    case State::INITIALIZING: return "INITIALIZING";
    case State::IDLE: return "IDLE";
    case State::SEARCHING: return "SEARCHING";
    case State::TRACKING: return "TRACKING";
    case State::ATTACKING: return "ATTACKING";
    case State::EDGE_ESCAPE: return "EDGE_ESCAPE";
    case State::RECOVERY: return "RECOVERY";
  }
  return "?";
}

}  // namespace sumo
