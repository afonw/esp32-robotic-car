#pragma once

#include <U8g2lib.h>

namespace proximity {

enum class Direction : uint8_t {
  FrontLeft60, FrontLeft40, FrontLeft20, FrontCenter,
  FrontRight20, FrontRight40, FrontRight60, Left, Right, Count
};

struct Frame {
  bool running = true;
  float frontMaxCm = 70.0f;
  float sideMinCm = 4.0f;
  float sideMaxCm = 30.0f;

  void set(Direction direction, float cm);
  void disable(Direction direction);
  bool enabled(Direction direction) const;
  float distance(Direction direction) const;

 private:
  uint16_t enabled_ = 0;
  float distances_[static_cast<unsigned>(Direction::Count)] = {};
};

// A custom bitmap uses 64 × 60 XBM pixels in program memory.
extern const uint8_t defaultVehicle[];

bool draw(U8G2& display, const Frame& frame, const uint8_t* vehicle = defaultVehicle);

} // namespace proximity
