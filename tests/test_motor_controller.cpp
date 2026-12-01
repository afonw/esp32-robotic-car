#include "MotorController.h"

#include <cassert>
#include <cmath>
#include <limits>

namespace {

constexpr MotorWheel kWheel = MotorWheel::FL;
constexpr MotorDirection kForward = MotorDirection::Forward;
constexpr MotorDirection kReverse = MotorDirection::Reverse;
constexpr MotorCalibration kCalibration = {
    {200, 400, 600, 800, 1000},
    {
        {10, 25, 45, 65, 85},
        {12, 28, 48, 68, 88},
        {11, 26, 46, 66, 86},
        {13, 29, 49, 69, 89},
    },
};
constexpr MotorTuning kTuning = {77.0f, 200, 4.0f, 8.0f};

class TestHardware : public MotorHardware {
 public:
  bool begin() override {
    ++beginCalls;
    return initializeOk;
  }

  int64_t nowMicros() override { return timeUs; }

  int64_t snapshotEncoders(MotorEncoderSnapshot (&snapshots)[kMotorWheelCount]) override {
    for (size_t wheel = 0; wheel < kMotorWheelCount; ++wheel) snapshots[wheel] = encoders[wheel];
    return timeUs;
  }

  int64_t markRunStart(MotorWheel wheel) override {
    encoders[static_cast<size_t>(wheel)].firstRunEdgeUs = 0;
    return timeUs;
  }

  bool writePwm(MotorWheel wheel, uint16_t dutyTicks) override {
    if (!writesOk) return false;
    duty[static_cast<size_t>(wheel)] = dutyTicks;
    return true;
  }

  void writeDirection(MotorWheel wheel, MotorDirection direction) override {
    directions[static_cast<size_t>(wheel)] = direction;
  }

  void disableOutputs() override {
    disabled = true;
    for (auto& ticks : duty) ticks = 0;
  }

  void advance(int64_t durationUs) { timeUs += durationUs; }

  void edge(MotorWheel wheel = kWheel) {
    auto& encoder = encoders[static_cast<size_t>(wheel)];
    for (size_t i = kMotorEncoderHistoryLength - 1; i > 0; --i) {
      encoder.edgesUs[i] = encoder.edgesUs[i - 1];
    }
    encoder.edgesUs[0] = timeUs;
    if (encoder.firstRunEdgeUs == 0) encoder.firstRunEdgeUs = timeUs;
    ++encoder.count;
  }

  int beginCalls = 0;
  bool initializeOk = true;
  bool writesOk = true;
  bool disabled = false;
  uint16_t duty[kMotorWheelCount] = {};
  MotorDirection directions[kMotorWheelCount] = {};

 private:
  int64_t timeUs = 1000000;
  MotorEncoderSnapshot encoders[kMotorWheelCount] = {};
};

struct Bench {
  TestHardware hardware;
  MotorController controller{hardware, kCalibration, kTuning};

  Bench() { assert(controller.begin()); }

  void updateAfter(int64_t durationUs) {
    hardware.advance(durationUs);
    controller.update();
  }

  void start(uint8_t power = 128, MotorDirection direction = kForward) {
    controller.setTarget(kWheel, power, direction);
    updateAfter(20000);
  }

  MotorStatus status() { return controller.getStatus(kWheel); }
};

void testSpeedFeedbackAndStop() {
  Bench bench;
  assert(bench.status().state == MotorState::Stopped);
  bench.hardware.edge();
  bench.start();
  assert(bench.status().state == MotorState::Starting);
  assert(bench.status().encoderCount == 1);
  assert(std::fabs(bench.status().targetCountsPerSecond - 77.0f * 128 / 255) < 0.01f);
  assert(bench.hardware.duty[0] == 537);
  assert(bench.hardware.duty[1] == 0);

  bench.hardware.advance(40000);
  bench.hardware.edge();
  bench.controller.update();
  assert(bench.status().state == MotorState::Running);
  assert(bench.status().measuredCountsPerSecond == 0);
  assert(bench.hardware.duty[0] == 537);

  bench.hardware.advance(40000);
  bench.hardware.edge();
  bench.controller.update();
  assert(std::fabs(bench.status().measuredCountsPerSecond - 25.0f) < 0.01f);
  assert(bench.hardware.duty[0] > 537);

  bench.controller.setTarget(kWheel, 0, kForward);
  assert(bench.status().state == MotorState::Stopped);
  assert(bench.status().targetCountsPerSecond == 0);
  assert(bench.hardware.duty[0] == 0);
}

void testStartupTimeoutAndRecovery() {
  Bench bench;
  bench.start();
  bench.hardware.advance(400000);
  bench.hardware.edge();
  bench.controller.update();
  assert(bench.status().state == MotorState::StartupFault);
  assert(bench.hardware.duty[0] == 0);

  bench.start();
  assert(bench.status().state == MotorState::StartupFault);
  bench.controller.setTarget(kWheel, 0, kForward);
  bench.start();
  bench.hardware.advance(399999);
  bench.hardware.edge();
  bench.updateAfter(40000);
  assert(bench.status().state == MotorState::Running);
}

void testLowSpeedStallAndDutyLimit() {
  Bench lowSpeed;
  lowSpeed.start(1);
  lowSpeed.hardware.advance(40000);
  lowSpeed.hardware.edge();
  lowSpeed.updateAfter(350000);
  assert(lowSpeed.status().state == MotorState::Running);
  lowSpeed.updateAfter(7000000);
  assert(lowSpeed.status().state == MotorState::StallFault);
  assert(lowSpeed.hardware.duty[0] == 0);

  Bench slowWheelAtHighTarget;
  slowWheelAtHighTarget.start(255);
  for (int edge = 0; edge < 2; ++edge) {
    slowWheelAtHighTarget.hardware.advance(200000);
    slowWheelAtHighTarget.hardware.edge();
    slowWheelAtHighTarget.controller.update();
  }
  assert(slowWheelAtHighTarget.status().state == MotorState::Running);
  assert(slowWheelAtHighTarget.status().pwmTicks == kMotorFullPwmTicks);
}

void testReversalWaitsForQuietEncoder() {
  Bench bench;
  bench.start();
  bench.controller.setTarget(kWheel, 128, kReverse);
  assert(bench.status().state == MotorState::Coasting);
  assert(bench.hardware.duty[0] == 0);
  assert(bench.hardware.directions[0] == kForward);
  bench.hardware.advance(200000);
  bench.hardware.edge();
  bench.updateAfter(100000);
  assert(bench.status().state == MotorState::Coasting);
  assert(bench.hardware.directions[0] == kForward);
  bench.updateAfter(150000);
  assert(bench.status().state == MotorState::Starting);
  assert(bench.hardware.directions[0] == kReverse);
  assert(bench.hardware.duty[0] > 0);
}

void testCoastTimeout() {
  Bench bench;
  bench.start();
  bench.controller.setTarget(kWheel, 128, kReverse);
  for (int i = 0; i < 10; ++i) {
    bench.hardware.advance(200000);
    bench.hardware.edge();
    bench.controller.update();
  }
  assert(bench.status().state == MotorState::CoastFault);
  assert(bench.hardware.directions[0] == kForward);
  assert(bench.hardware.duty[0] == 0);
}

void testOutputFaultDisablesAllWheels() {
  Bench bench;
  bench.start();
  bench.hardware.writesOk = false;
  bench.controller.setTarget(MotorWheel::FR, 128, kForward);
  bench.updateAfter(20000);
  assert(bench.hardware.disabled);
  for (size_t i = 0; i < kMotorWheelCount; ++i) {
    assert(bench.hardware.duty[i] == 0);
    assert(bench.controller.getStatus(static_cast<MotorWheel>(i)).state == MotorState::OutputFault);
  }
  assert(!bench.controller.begin());
  assert(bench.hardware.beginCalls == 1);
}

void testInitializationFailures() {
  TestHardware hardware;
  hardware.initializeOk = false;
  MotorController controller(hardware, kCalibration, kTuning);
  assert(!controller.begin());
  assert(hardware.disabled);
  assert(controller.getStatus(kWheel).state == MotorState::Unavailable);

  TestHardware unused;
  auto invalidCalibration = kCalibration;
  invalidCalibration.countsPerSecond[0][1] = invalidCalibration.countsPerSecond[0][0];
  MotorController flatTable(unused, invalidCalibration, kTuning);
  assert(!flatTable.begin());
  invalidCalibration = kCalibration;
  invalidCalibration.countsPerSecond[2][4] = std::numeric_limits<float>::quiet_NaN();
  MotorController nonFiniteTable(unused, invalidCalibration, kTuning);
  assert(!nonFiniteTable.begin());
  assert(unused.beginCalls == 0);
}

} // namespace

int main() {
  testSpeedFeedbackAndStop();
  testStartupTimeoutAndRecovery();
  testLowSpeedStallAndDutyLimit();
  testReversalWaitsForQuietEncoder();
  testCoastTimeout();
  testOutputFaultDisablesAllWheels();
  testInitializationFailures();
}
