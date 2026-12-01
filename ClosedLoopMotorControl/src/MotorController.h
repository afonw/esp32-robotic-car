#pragma once

#include <stdint.h>

constexpr uint8_t kMotorWheelCount = 4;
constexpr uint8_t kMotorCalibrationPointCount = 5;
constexpr uint8_t kMotorEncoderHistoryLength = 4;
constexpr uint16_t kMotorFullPwmTicks = 1024;

enum class MotorWheel : uint8_t { FL, FR, RL, RR };
enum class MotorDirection : uint8_t { Forward, Reverse };
enum class MotorState : uint8_t {
  Stopped, Starting, Running, Coasting, StartupFault, StallFault, CoastFault, OutputFault, Unavailable
};

struct MotorStatus {
  float targetCountsPerSecond;
  float measuredCountsPerSecond;
  uint32_t encoderCount;
  uint16_t pwmTicks;
  MotorState state;
};

struct MotorCalibration {
  uint16_t pwmTicks[kMotorCalibrationPointCount];
  float countsPerSecond[kMotorWheelCount][kMotorCalibrationPointCount];
};

struct MotorTuning {
  float maxTargetCps;
  uint16_t startupPwmTicks;
  float kp;
  float ki;
};

struct MotorEncoderSnapshot {
  uint32_t count;
  int64_t edgesUs[kMotorEncoderHistoryLength];
  int64_t firstRunEdgeUs;
};

class MotorHardware {
 public:
  virtual ~MotorHardware() = default;
  // Initialize each wheel with zero PWM, forward direction, and empty encoder history.
  virtual bool begin() = 0;
  // All timestamps use the same monotonic microsecond clock. Zero marks a missing edge.
  virtual int64_t nowMicros() = 0;
  // Copy all counts and edge timestamps (newest first), then read time atomically with the copy.
  virtual int64_t snapshotEncoders(MotorEncoderSnapshot (&snapshots)[kMotorWheelCount]) = 0;
  // Clear firstRunEdgeUs and read time atomically. The next accepted edge sets firstRunEdgeUs.
  virtual int64_t markRunStart(MotorWheel wheel) = 0;
  // Translate 0 through kMotorFullPwmTicks to the native PWM range, including off and full duty.
  virtual bool writePwm(MotorWheel wheel, uint16_t dutyTicks) = 0;
  virtual void writeDirection(MotorWheel wheel, MotorDirection direction) = 0;
  // Force all PWM outputs inactive even after a partial initialization or write failure.
  virtual void disableOutputs() = 0;
};

class MotorController {
 public:
  // The hardware and calibration must outlive the controller. Use one task for all calls.
  MotorController(MotorHardware& hardware, const MotorCalibration& calibration, MotorTuning tuning);
  MotorController(const MotorController&) = delete;
  MotorController& operator=(const MotorController&) = delete;

  bool begin();
  void setTarget(MotorWheel wheel, uint8_t power, MotorDirection direction);
  void update();
  MotorStatus getStatus(MotorWheel wheel);

 private:
  struct WheelControl {
    float targetCps = 0;
    float measuredCps = 0;
    float integral = 0;
    int64_t startedUs = 0;
    int64_t coastStartedUs = 0;
    int64_t coastQuietUs = 0;
    int64_t lastPeriodUs = 0;
    uint16_t duty = 0;
    MotorDirection direction = MotorDirection::Forward;
    MotorDirection requestedDirection = MotorDirection::Forward;
    MotorState state = MotorState::Stopped;
  };

  bool configurationIsValid() const;
  void writeDuty(uint8_t wheel, uint16_t duty);
  float mappedDuty(uint8_t wheel, float targetCps) const;
  uint16_t startupDuty(uint8_t wheel) const;
  void stopWheel(uint8_t wheel, MotorState nextState);
  void startWheel(uint8_t wheel);
  void coastWheel(uint8_t wheel);
  void updateRunningWheel(uint8_t wheel, const MotorEncoderSnapshot& encoder, int64_t nowUs, float dtSeconds);
  void updateWheel(uint8_t wheel, const MotorEncoderSnapshot& encoder, int64_t nowUs, float dtSeconds);

  MotorHardware& hardware_;
  const MotorCalibration& calibration_;
  const MotorTuning tuning_;
  WheelControl motors_[kMotorWheelCount];
  bool initializationAttempted_ = false;
  bool ready_ = false;
  bool outputFault_ = false;
  int64_t lastUpdateUs_ = 0;
};
