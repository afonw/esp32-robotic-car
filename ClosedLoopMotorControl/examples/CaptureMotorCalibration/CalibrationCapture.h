#pragma once

#include <cmath>
#include <stddef.h>

#include <MotorController.h>

namespace calibration_capture {

constexpr size_t kSweepCount = kMotorWheelCount + 1;
constexpr uint8_t kTestDuty8bit[kMotorCalibrationPointCount] = {50, 101, 153, 204, 255};
constexpr uint16_t kLutTicksPerCaptureTick = 4;

struct Measurement {
  uint32_t durationUs;
  uint32_t pulses[kMotorWheelCount];
};

using SweepResults = Measurement[kSweepCount][kMotorCalibrationPointCount];

enum class EncoderCheck { AllDriven, OnlyDrivenPulses, InactivePulses, DrivenZero };
enum class ExportResult { Ready, EncoderMappingFailed, InvalidSpeed };

inline EncoderCheck checkEncoders(size_t sweep, const Measurement& measurement) {
  if (sweep == 0) return EncoderCheck::AllDriven;

  const size_t drivenWheel = sweep - 1;
  for (size_t wheel = 0; wheel < kMotorWheelCount; ++wheel) {
    if (wheel != drivenWheel && measurement.pulses[wheel] != 0) {
      return EncoderCheck::InactivePulses;
    }
  }
  return measurement.pulses[drivenWheel] == 0 ? EncoderCheck::DrivenZero
                                             : EncoderCheck::OnlyDrivenPulses;
}

inline ExportResult buildCalibration(const SweepResults& results, MotorCalibration& calibration) {
  for (size_t sweep = 1; sweep < kSweepCount; ++sweep) {
    for (const auto& measurement : results[sweep]) {
      if (checkEncoders(sweep, measurement) != EncoderCheck::OnlyDrivenPulses) {
        return ExportResult::EncoderMappingFailed;
      }
    }
  }

  for (size_t point = 0; point < kMotorCalibrationPointCount; ++point) {
    const auto& measurement = results[0][point];
    if (measurement.durationUs == 0) return ExportResult::InvalidSpeed;

    calibration.pwmTicks[point] = kTestDuty8bit[point] * kLutTicksPerCaptureTick;
    for (size_t wheel = 0; wheel < kMotorWheelCount; ++wheel) {
      const float speed = measurement.pulses[wheel] * 1000000.0f / measurement.durationUs;
      const float previous = point == 0 ? 0.0f : calibration.countsPerSecond[wheel][point - 1];
      if (!std::isfinite(speed) || speed <= previous) return ExportResult::InvalidSpeed;
      calibration.countsPerSecond[wheel][point] = speed;
    }
  }
  return ExportResult::Ready;
}

} // namespace calibration_capture
