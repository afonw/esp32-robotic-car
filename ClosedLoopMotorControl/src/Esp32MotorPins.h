#pragma once

#include <stdint.h>

namespace esp32_motor_pins {

// Wheel order is FL, FR, RL, RR for both examples and the adapter.
constexpr int kPwm[] = {11, 12, 13, 14};
constexpr int kDirection[] = {15, 16, 17, 18};
constexpr int kEncoder[] = {10, 9, 3, 8};
constexpr int kBootButton = 0;
constexpr uint32_t kPwmFrequencyHz = 490;
constexpr uint32_t kEncoderDebounceUs = 500;
constexpr int kForwardLevel = 1;

} // namespace esp32_motor_pins
