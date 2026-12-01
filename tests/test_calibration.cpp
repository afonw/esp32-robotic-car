#include <cassert>

#include "../ClosedLoopMotorControl/examples/CaptureMotorCalibration/CalibrationCapture.h"

using namespace calibration_capture;

void fillMeasurements(SweepResults& results) {
  for (size_t point = 0; point < kMotorCalibrationPointCount; ++point) {
    auto& all = results[0][point];
    all.durationUs = point % 2 == 0 ? 1000000 : 1250000;
    for (size_t wheel = 0; wheel < kMotorWheelCount; ++wheel) {
      all.pulses[wheel] = (point + 1) * (10 + 5 * wheel);
      auto& individual = results[wheel + 1][point];
      individual.durationUs = 1000000;
      individual.pulses[wheel] = all.pulses[wheel];
    }
  }
}

int main() {
  SweepResults results = {};
  fillMeasurements(results);
  MotorCalibration calibration = {};

  assert(checkEncoders(0, results[0][0]) == EncoderCheck::AllDriven);
  assert(checkEncoders(1, results[1][0]) == EncoderCheck::OnlyDrivenPulses);
  assert(buildCalibration(results, calibration) == ExportResult::Ready);
  const uint16_t expectedPwm[] = {200, 404, 612, 816, 1020};
  for (size_t point = 0; point < kMotorCalibrationPointCount; ++point) {
    assert(calibration.pwmTicks[point] == expectedPwm[point]);
  }
  assert(calibration.countsPerSecond[0][0] == 10.0f);
  assert(calibration.countsPerSecond[0][1] == 16.0f);
  assert(calibration.countsPerSecond[3][4] == 125.0f);

  results[1][0].pulses[2] = 2;
  assert(checkEncoders(1, results[1][0]) == EncoderCheck::InactivePulses);
  assert(buildCalibration(results, calibration) == ExportResult::EncoderMappingFailed);
  results[1][0].pulses[2] = 0;

  results[4][2].pulses[3] = 0;
  assert(checkEncoders(4, results[4][2]) == EncoderCheck::DrivenZero);
  assert(buildCalibration(results, calibration) == ExportResult::EncoderMappingFailed);
  results[4][2].pulses[3] = 75;

  // Rising pulse totals can represent equal speeds when the durations differ.
  results[0][2].pulses[3] = 40;
  assert(buildCalibration(results, calibration) == ExportResult::InvalidSpeed);
  results[0][2].pulses[3] = 75;

  results[0][0].pulses[0] = 0;
  assert(buildCalibration(results, calibration) == ExportResult::InvalidSpeed);
  results[0][0].pulses[0] = 10;

  results[0][3].durationUs = 0;
  assert(buildCalibration(results, calibration) == ExportResult::InvalidSpeed);
}
