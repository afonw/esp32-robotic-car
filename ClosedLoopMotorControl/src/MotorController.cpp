#include "MotorController.h"

#include <math.h>

namespace {

constexpr int64_t CONTROL_INTERVAL_US = 20000;
constexpr int64_t STARTUP_TIMEOUT_US = 400000;
constexpr int64_t MIN_STALL_TIMEOUT_US = 350000;
constexpr int64_t MIN_COAST_QUIET_US = 250000;
constexpr int64_t MAX_COAST_QUIET_US = 1000000;
constexpr int64_t COAST_TIMEOUT_US = 2000000;
constexpr float US_PER_SECOND = 1000000.0f;

template <typename T>
T limitToRange(T value, T lower, T upper) {
  return value < lower ? lower : (value > upper ? upper : value);
}

int64_t estimatePeriod(const MotorEncoderSnapshot& encoder, int64_t startedUs) {
  // Only use pairs of edges captured during this run.
  uint8_t intervals = 0;
  while (intervals + 1 < kMotorEncoderHistoryLength && encoder.edgesUs[intervals + 1] >= startedUs &&
         encoder.edgesUs[intervals + 1] != 0) {
    ++intervals;
  }
  return intervals == 0 ? 0 : (encoder.edgesUs[0] - encoder.edgesUs[intervals]) / intervals;
}

}  // namespace

MotorController::MotorController(MotorHardware& hardware, const MotorCalibration& calibration, MotorTuning tuning)
    : hardware_(hardware), calibration_(calibration), tuning_(tuning) {}

bool MotorController::begin() {
  if (initializationAttempted_) return ready_;
  initializationAttempted_ = true;
  if (!configurationIsValid()) return false;
  if (!hardware_.begin()) {
    hardware_.disableOutputs();
    return false;
  }

  lastUpdateUs_ = hardware_.nowMicros();
  ready_ = true;
  return true;
}

void MotorController::setTarget(MotorWheel wheel, uint8_t power, MotorDirection direction) {
  const auto index = static_cast<uint8_t>(wheel);
  if (!ready_ || index >= kMotorWheelCount) return;

  auto& motor = motors_[index];
  motor.targetCps = tuning_.maxTargetCps * (power / 255.0f);
  motor.requestedDirection = direction;
  if (power == 0) {
    stopWheel(index, MotorState::Stopped);
  } else if (motor.direction != direction &&
             (motor.state == MotorState::Starting || motor.state == MotorState::Running)) {
    coastWheel(index);
  } else if (motor.state == MotorState::Starting) {
    writeDuty(index, startupDuty(index));
  }
}

void MotorController::update() {
  if (!ready_ || hardware_.nowMicros() - lastUpdateUs_ < CONTROL_INTERVAL_US) return;

  MotorEncoderSnapshot snapshots[kMotorWheelCount];
  const int64_t nowUs = hardware_.snapshotEncoders(snapshots);
  const float dtSeconds = (nowUs - lastUpdateUs_) / US_PER_SECOND;
  lastUpdateUs_ = nowUs;
  for (uint8_t wheel = 0; wheel < kMotorWheelCount && ready_; ++wheel) {
    updateWheel(wheel, snapshots[wheel], nowUs, dtSeconds);
  }
}

MotorStatus MotorController::getStatus(MotorWheel wheel) {
  const auto index = static_cast<uint8_t>(wheel);
  if (index >= kMotorWheelCount || (!ready_ && !outputFault_)) {
    return {0, 0, 0, 0, MotorState::Unavailable};
  }

  MotorEncoderSnapshot snapshots[kMotorWheelCount];
  hardware_.snapshotEncoders(snapshots);
  const auto& motor = motors_[index];
  const MotorState state = outputFault_ ? MotorState::OutputFault : motor.state;
  return {motor.targetCps, motor.measuredCps, snapshots[index].count, motor.duty, state};
}

bool MotorController::configurationIsValid() const {
  if (!isfinite(tuning_.maxTargetCps) || tuning_.maxTargetCps / 255.0f <= 0 ||
      tuning_.startupPwmTicks > kMotorFullPwmTicks || !isfinite(tuning_.kp) || tuning_.kp < 0 ||
      !isfinite(tuning_.ki) || tuning_.ki < 0) {
    return false;
  }

  uint16_t previousPwm = 0;
  for (uint8_t point = 0; point < kMotorCalibrationPointCount; ++point) {
    const uint16_t pwm = calibration_.pwmTicks[point];
    if (pwm <= previousPwm || pwm > kMotorFullPwmTicks) return false;
    previousPwm = pwm;
  }
  for (const auto& speeds : calibration_.countsPerSecond) {
    float previousCps = 0;
    for (float speed : speeds) {
      if (!isfinite(speed) || speed <= previousCps) return false;
      previousCps = speed;
    }
  }
  return true;
}

void MotorController::writeDuty(uint8_t wheel, uint16_t duty) {
  if (motors_[wheel].duty == duty) return;
  if (!hardware_.writePwm(static_cast<MotorWheel>(wheel), duty)) {
    outputFault_ = true;
    ready_ = false;
    hardware_.disableOutputs();
    for (auto& motor : motors_) motor.duty = 0;
    return;
  }
  motors_[wheel].duty = duty;
}

float MotorController::mappedDuty(uint8_t wheel, float targetCps) const {
  const auto& speeds = calibration_.countsPerSecond[wheel];
  const auto& pwm = calibration_.pwmTicks;
  if (targetCps <= speeds[0]) return pwm[0];
  for (uint8_t upper = 1; upper < kMotorCalibrationPointCount; ++upper) {
    if (targetCps <= speeds[upper]) {
      const uint8_t lower = upper - 1;
      const float proportion = (targetCps - speeds[lower]) / (speeds[upper] - speeds[lower]);
      return pwm[lower] + proportion * (pwm[upper] - pwm[lower]);
    }
  }
  return pwm[kMotorCalibrationPointCount - 1];
}

uint16_t MotorController::startupDuty(uint8_t wheel) const {
  const float duty = mappedDuty(wheel, motors_[wheel].targetCps);
  return duty < tuning_.startupPwmTicks ? tuning_.startupPwmTicks : static_cast<uint16_t>(lroundf(duty));
}

void MotorController::stopWheel(uint8_t wheel, MotorState nextState) {
  auto& motor = motors_[wheel];
  writeDuty(wheel, 0);
  motor.integral = 0;
  motor.measuredCps = 0;
  motor.state = nextState;
}

void MotorController::startWheel(uint8_t wheel) {
  auto& motor = motors_[wheel];
  motor.startedUs = hardware_.markRunStart(static_cast<MotorWheel>(wheel));
  motor.integral = 0;
  motor.measuredCps = 0;
  motor.lastPeriodUs = 0;
  motor.state = MotorState::Starting;
  writeDuty(wheel, startupDuty(wheel));
}

void MotorController::coastWheel(uint8_t wheel) {
  auto& motor = motors_[wheel];
  stopWheel(wheel, MotorState::Coasting);
  motor.coastStartedUs = hardware_.nowMicros();
  motor.coastQuietUs = 2 * limitToRange(motor.lastPeriodUs, MIN_COAST_QUIET_US / 2, MAX_COAST_QUIET_US / 2);
}

void MotorController::updateRunningWheel(uint8_t wheel, const MotorEncoderSnapshot& encoder, int64_t nowUs,
                                         float dtSeconds) {
  auto& motor = motors_[wheel];
  const int64_t ageUs = nowUs - encoder.edgesUs[0];
  const float targetTimeoutUs = ceilf(2.0f * US_PER_SECOND / motor.targetCps);
  if (ageUs >= MIN_STALL_TIMEOUT_US && ageUs >= targetTimeoutUs) {
    stopWheel(wheel, MotorState::StallFault);
    return;
  }

  const float feedforward = mappedDuty(wheel, motor.targetCps);
  motor.lastPeriodUs = estimatePeriod(encoder, motor.startedUs);
  if (motor.lastPeriodUs == 0) {
    // The first edge confirms movement. A second edge establishes speed.
    writeDuty(wheel, static_cast<uint16_t>(lroundf(feedforward)));
    return;
  }

  const int64_t periodUs = motor.lastPeriodUs > ageUs ? motor.lastPeriodUs : ageUs;
  motor.measuredCps = US_PER_SECOND / periodUs;
  const float error = motor.targetCps - motor.measuredCps;
  const float baseDuty = feedforward + tuning_.kp * error;
  const float candidateIntegral = motor.integral + tuning_.ki * error * dtSeconds;
  const float candidateDuty = baseDuty + candidateIntegral;
  if ((candidateDuty <= kMotorFullPwmTicks || error < 0) && (candidateDuty >= 0 || error > 0)) {
    motor.integral = candidateIntegral;
  }
  const float duty = limitToRange(baseDuty + motor.integral, 0.0f, static_cast<float>(kMotorFullPwmTicks));
  writeDuty(wheel, static_cast<uint16_t>(lroundf(duty)));
}

void MotorController::updateWheel(uint8_t wheel, const MotorEncoderSnapshot& encoder, int64_t nowUs,
                                  float dtSeconds) {
  auto& motor = motors_[wheel];
  switch (motor.state) {
    case MotorState::Stopped:
      if (motor.targetCps > 0) {
        if (motor.direction == motor.requestedDirection) startWheel(wheel);
        else coastWheel(wheel);
      }
      break;

    case MotorState::Coasting: {
      const int64_t quietSinceUs = motor.coastStartedUs > encoder.edgesUs[0] ? motor.coastStartedUs : encoder.edgesUs[0];
      if (nowUs - motor.coastStartedUs >= COAST_TIMEOUT_US) {
        stopWheel(wheel, MotorState::CoastFault);
      } else if (nowUs - quietSinceUs >= motor.coastQuietUs) {
        motor.direction = motor.requestedDirection;
        hardware_.writeDirection(static_cast<MotorWheel>(wheel), motor.direction);
        startWheel(wheel);
      }
      break;
    }

    case MotorState::Starting:
      if (encoder.firstRunEdgeUs != 0 && encoder.firstRunEdgeUs - motor.startedUs < STARTUP_TIMEOUT_US) {
        motor.state = MotorState::Running;
        updateRunningWheel(wheel, encoder, nowUs, dtSeconds);
      } else if (nowUs - motor.startedUs >= STARTUP_TIMEOUT_US) {
        stopWheel(wheel, MotorState::StartupFault);
      }
      break;

    case MotorState::Running:
      updateRunningWheel(wheel, encoder, nowUs, dtSeconds);
      break;

    default:
      break;
  }
}
