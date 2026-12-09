#pragma once

#include <Arduino.h>
#include <stdint.h>

// ============================================================================
// General-Purpose Limits & Reference Defaults
// ============================================================================
namespace MotorCfg {
  constexpr uint8_t  MAX_MOTORS             = 8;  // ESP32-S3 has 8 hardware LEDC channels
  constexpr uint8_t  MAX_LUT_POINTS         = 8;
  constexpr uint8_t  DEFAULT_SLOTS_PER_REV  = 20; // Standard 20-slot optical encoder disc (0 = disable slot cal)

  // Reference defaults (can all be overridden via MotorSetup / MotorHardware)
  constexpr uint32_t DEFAULT_PWM_FREQ_HZ    = 490;
  constexpr uint8_t  DEFAULT_PWM_RES_BITS   = 10;
  constexpr uint16_t DEFAULT_MAX_POWER      = 255;
  constexpr float    DEFAULT_MAX_CPS        = 77.0f;

  constexpr uint32_t DEFAULT_CONTROL_MS     = 20;       // 50 Hz closed-loop control
  constexpr int64_t  DEFAULT_DEBOUNCE_US    = 1500;     // 1.5 ms rising-edge debounce
  constexpr int64_t  MIN_SPEED_EXPIRY_US    = 400000;   // 400 ms min zero-speed expiry
  constexpr int64_t  MAX_SPEED_EXPIRY_US    = 10000000; // 10 s cap for ultra-low speeds
  constexpr int64_t  DEFAULT_KICK_MAX_US    = 120000;   // 120 ms max kick-start window

  // Reference PI gains at 10-bit (1024) scale — auto-scaled for any pwmResBits
  constexpr float DEFAULT_KP                = 7.0f;
  constexpr float DEFAULT_KI                = 28.0f;
  constexpr float DEFAULT_MAX_INTEGRAL      = 350.0f;
  constexpr float DEFAULT_SPEED_EMA         = 0.55f;
  constexpr float DEFAULT_ACCEL_CPS_S       = 220.0f;
}

enum class MotorDir : uint8_t {
  Reverse = 0,
  Forward = 1
};

enum class WheelRunState : uint8_t {
  Stopped = 0,
  KickStart,
  Running
};

struct LutPoint {
  float cps;
  float duty; // PWM ticks in the motor's configured [0 .. maxDuty] range

  constexpr LutPoint() : cps(0.0f), duty(0.0f) {}
  constexpr LutPoint(float c, float d) : cps(c), duty(d) {}
};

// Per-motor physical wiring & polarity
struct MotorHardware {
  int      pwmPin        = -1;
  int      dirPin        = -1;
  int      encoderPin    = -1;
  int      forwardLevel  = HIGH; // Pin level for MotorDir::Forward (HIGH or LOW)
  uint16_t kickStartDuty = 0;    // 0 = auto (~21.5% of maxDuty)
};

// Shared or per-motor PWM, power scale, and control loop settings
struct MotorSetup {
  uint32_t pwmFreqHz           = MotorCfg::DEFAULT_PWM_FREQ_HZ;    // LEDC PWM frequency (Hz)
  uint8_t  pwmResBits          = MotorCfg::DEFAULT_PWM_RES_BITS;   // LEDC resolution (1..14 bits)
  uint16_t maxPower            = MotorCfg::DEFAULT_MAX_POWER;      // Input power range [0..maxPower]
  float    maxTargetCps        = MotorCfg::DEFAULT_MAX_CPS;        // Target counts/sec at power == maxPower
  uint32_t controlPeriodMs     = MotorCfg::DEFAULT_CONTROL_MS;     // Closed-loop update period (ms)
  int64_t  encoderDebounceUs   = MotorCfg::DEFAULT_DEBOUNCE_US;    // Encoder rising-edge debounce (us)
  int64_t  kickMaxDurationUs   = MotorCfg::DEFAULT_KICK_MAX_US;    // Max kick-start window (us)
  uint8_t  encoderSlotsPerRev  = MotorCfg::DEFAULT_SLOTS_PER_REV;  // Slots/rev for 360-deg eccentricity cancellation
  float    kp                  = -1.0f;                            // < 0 -> auto-scaled from DEFAULT_KP
  float    ki                  = -1.0f;                            // < 0 -> auto-scaled from DEFAULT_KI
  float    maxIntegralDuty     = -1.0f;                            // < 0 -> auto-scaled from DEFAULT_MAX_INTEGRAL
  float    speedEmaAlpha       = MotorCfg::DEFAULT_SPEED_EMA;
  float    accelLimitCpsPerSec = MotorCfg::DEFAULT_ACCEL_CPS_S;    // 0 disables acceleration ramp
  uint16_t powerDeadband       = 1;                                // power < deadband -> stop
};

struct MotorTelemetry {
  uint16_t      commandedPower;
  MotorDir      commandedDir;
  MotorDir      activeDir;
  WheelRunState state;
  float         targetCps;
  float         rampedTargetCps;
  float         measuredCps;
  float         ffDuty;
  float         piDuty;
  uint8_t       speedIntervals;
  uint32_t      slotCalUpdates;
  float         integralDuty;
  uint16_t      outputDuty;
  uint16_t      kickDuty;
  uint16_t      maxDuty;
  uint32_t      totalPulses;
};

// ============================================================================
// ClosedLoopMotor: Independent encoder-speed PI controller
// ============================================================================
class ClosedLoopMotor {
 public:
  ClosedLoopMotor();
  ClosedLoopMotor(int pwmPin, int dirPin, int encoderPin, int forwardLevel = HIGH);

  bool begin(const MotorSetup& setup = MotorSetup());
  bool begin(const MotorHardware& hw, const MotorSetup& setup = MotorSetup());

  // Primary API: send (power 0..maxPower, direction) + optional kick-start duty (0..maxDuty)
  void setPower(uint16_t power, MotorDir dir, uint16_t kickStartDuty = 0);
  void setPower(uint16_t power, bool forward, uint16_t kickStartDuty = 0);
  void setSignedPower(int32_t signedPower, uint16_t kickStartDuty = 0);
  void stop();

  // Call frequently in loop() (runs internally at setup.controlPeriodMs).
  // Returns true on ticks when a closed-loop update actually executed.
  bool update();
  // Common control tick called by MotorController
  bool updateAt(int64_t nowUs, float dtSec);

  // Open-loop direct duty control (for calibration sweeps)
  bool writeRawDuty(uint16_t duty, MotorDir dir);
  void setOpenLoopBypass(bool enabled);
  bool isOpenLoopBypass() const { return openLoopBypass_; }
  bool isInitialized() const { return initialized_; }

  // Hardware & resolution info
  uint16_t getMaxDuty() const { return maxDuty_; }
  uint8_t  getPwmResBits() const { return setup_.pwmResBits; }
  uint32_t getPwmFreqHz() const { return setup_.pwmFreqHz; }
  uint16_t getMaxPower() const { return setup_.maxPower; }
  void     setMaxPower(uint16_t maxPower);

  // Live tuning
  void  setGains(float kp, float ki);
  float getKp() const { return kp_; }
  float getKi() const { return ki_; }

  void  setMaxTargetCps(float maxCps);
  float getMaxTargetCps() const { return setup_.maxTargetCps; }

  void     setPowerDeadband(uint16_t deadband);
  uint16_t getPowerDeadband() const { return setup_.powerDeadband; }

  void  setAccelLimit(float cpsPerSec);
  float getAccelLimit() const { return setup_.accelLimitCpsPerSec; }

  void     setKickStartDuty(uint16_t duty);
  uint16_t getKickStartDuty() const { return defaultKickDuty_; }

  // Calibration LUT
  void    setLut(const LutPoint* points, uint8_t count);
  uint8_t getLut(LutPoint* outPoints, uint8_t maxCount) const;
  void    setLinearFeedforward(float minMoveDuty, float maxSpeedCps, float maxSpeedDuty);
  float   lookupFeedforwardDuty(float targetCps) const;

  // Per-motor NVS persistence
  bool saveToNvs(const char* key = "m0", const char* ns = "motor_cal") const;
  bool loadFromNvs(const char* key = "m0", const char* ns = "motor_cal");

  // Telemetry & encoder
  MotorTelemetry getTelemetry() const;
  uint32_t       getEncoderCount() const;
  void           resetEstimator();

 private:
  static constexpr uint8_t MAX_SLOTS_PER_REV = 32;

  struct EncoderISRState {
    // 21 edges = 20 full slot intervals = 1 complete 360-deg revolution on a 20-slot disc
    static constexpr uint8_t HISTORY_SIZE = 21;
    portMUX_TYPE      mux;
    int64_t           debounceUs;
    volatile uint32_t pulseCount;
    volatile int64_t  edgeHistoryUs[HISTORY_SIZE];
    volatile uint8_t  historyHead;
    volatile uint8_t  historyCount;
    volatile int64_t  lastPeriodUs;
  };

  static void ARDUINO_ISR_ATTR onEncoderPulse(void* arg);

  int64_t  computeSpeedExpiryUs(float targetCps) const;
  uint16_t clampDuty(float duty) const;
  void     resetSlotWeights();
  void     updateSpeedEstimate(int64_t nowUs, float dtSec);
  void     updateControl(int64_t nowUs, float dtSec);
  void     applyHardwareOutput(MotorDir dir, uint16_t duty);
  void     applyDefaultLinearLut();

  MotorHardware   hw_;
  MotorSetup      setup_;
  EncoderISRState encoder_;

  bool     initialized_;
  bool     openLoopBypass_;
  bool     hasRunSpeed_;
  uint16_t maxDuty_;
  int64_t  lastControlUs_;

  // Commanded & active runtime state
  uint16_t      cmdPower_;
  MotorDir      cmdDir_;
  uint16_t      cmdKickOverride_;
  MotorDir      activeDir_;
  WheelRunState runState_;
  int64_t       stateEnteredUs_;
  uint32_t      lastEstimatorPulseCount_;

  // Encoder-speed estimate and PI state
  float    targetCps_;
  float    rampedTargetCps_;
  float    steadyHoldSec_;
  float    measuredCps_;
  float    integral_;
  float    lastFfDuty_;
  float    lastPiDuty_;
  uint16_t outputDuty_;
  uint16_t handoffDuty_ = 0;
  bool startupIntegralReady_ = false;
  uint8_t speedIntervals_ = 0;
  uint32_t slotCalUpdates_ = 0;

  // Online per-slot geometric width table (cancels 1/rev optical disc eccentricity)
  float    slotWeight_[MAX_SLOTS_PER_REV];

  // Tuning & calibration
  float    kp_;
  float    ki_;
  float    maxIntegral_;
  uint16_t defaultKickDuty_;
  uint8_t  lutCount_;
  LutPoint lut_[MotorCfg::MAX_LUT_POINTS];
};

// ============================================================================
// MotorController: General-Purpose Multi-Motor Manager (1..8 Motors)
// ============================================================================
class MotorController {
 public:
  MotorController();

  // Initialize any 1..8 motors with custom pins, PWM freq/bits, and power scale
  bool begin(const MotorHardware* hardwareList,
             uint8_t              motorCount,
             const MotorSetup&    setup       = MotorSetup(),
             bool                 loadFromNvs = false);

  uint8_t getMotorCount() const { return motorCount_; }
  ClosedLoopMotor&       motor(uint8_t index);
  const ClosedLoopMotor& motor(uint8_t index) const;

  // Primary API: send (power 0..maxPower, direction) + optional kick-start duty (0..maxDuty)
  void setMotor(uint8_t motorIndex, uint16_t power, MotorDir dir, uint16_t kickStartDuty = 0);
  void setMotor(uint8_t motorIndex, uint16_t power, bool forward, uint16_t kickStartDuty = 0);
  void setMotorSigned(uint8_t motorIndex, int32_t signedPower, uint16_t kickStartDuty = 0);

  void stopAll();
  bool update();

  // Direct open-loop control (calibration sweeps)
  bool writeRawDuty(uint8_t motorIndex, uint16_t duty, MotorDir dir);
  void setOpenLoopBypass(bool enabled);
  bool isOpenLoopBypass() const { return openLoopBypass_; }

  // Shared configuration across all active motors
  uint16_t getMaxDuty() const { return motorCount_ > 0 ? motors_[0].getMaxDuty() : 0; }
  uint16_t getMaxPower() const { return motorCount_ > 0 ? motors_[0].getMaxPower() : 0; }
  uint8_t  getPwmResBits() const { return motorCount_ > 0 ? motors_[0].getPwmResBits() : 0; }
  uint32_t getPwmFreqHz() const { return motorCount_ > 0 ? motors_[0].getPwmFreqHz() : 0; }

  void  setGains(float kp, float ki);
  float getKp() const { return motorCount_ > 0 ? motors_[0].getKp() : 0.0f; }
  float getKi() const { return motorCount_ > 0 ? motors_[0].getKi() : 0.0f; }

  void  setMaxTargetCps(float maxCps);
  float getMaxTargetCps() const { return motorCount_ > 0 ? motors_[0].getMaxTargetCps() : 0.0f; }

  void     setMaxPower(uint16_t maxPower);
  void     setPowerDeadband(uint16_t deadband);
  uint16_t getPowerDeadband() const { return motorCount_ > 0 ? motors_[0].getPowerDeadband() : 1; }

  void  setAccelLimit(float cpsPerSec);
  float getAccelLimit() const { return motorCount_ > 0 ? motors_[0].getAccelLimit() : 0.0f; }

  void     setKickStartDuty(uint8_t motorIndex, uint16_t duty);
  void     setAllKickStartDuty(uint16_t duty);
  uint16_t getKickStartDuty(uint8_t motorIndex) const;

  // Calibration LUTs & NVS
  void    resetLinearCalibration();
  void    setMotorLut(uint8_t motorIndex, const LutPoint* points, uint8_t count);
  uint8_t getMotorLut(uint8_t motorIndex, LutPoint* outPoints, uint8_t maxCount) const;
  float   lookupFeedforwardDuty(uint8_t motorIndex, float targetCps) const;

  bool saveCalibrationToNvs(const char* ns = "motor_cal") const;
  bool loadCalibrationFromNvs(const char* ns = "motor_cal");

  // Telemetry & encoders
  MotorTelemetry getTelemetry(uint8_t motorIndex) const;
  uint32_t       getEncoderCount(uint8_t motorIndex) const;
  void           snapshotEncoderCounts(uint32_t* outCounts) const;

  static const char* stateName(WheelRunState state);

 private:
  ClosedLoopMotor motors_[MotorCfg::MAX_MOTORS];
  uint8_t         motorCount_;
  bool            initialized_;
  bool            openLoopBypass_;
  uint32_t        controlPeriodMs_;
  int64_t         lastControlUs_;
};

// ============================================================================
// Drop-In Global Helper Functions (Mode 2)
// ============================================================================
extern MotorController gMotors;

bool initMotors(const MotorHardware* hardwareList,
                uint8_t              motorCount,
                const MotorSetup&    setup       = MotorSetup(),
                bool                 loadFromNvs = false);
void setMotor(uint8_t motorIndex, uint16_t power, MotorDir dir, uint16_t kickStartDuty = 0);
void setMotor(uint8_t motorIndex, uint16_t power, bool forward, uint16_t kickStartDuty = 0);
void setMotorSigned(uint8_t motorIndex, int32_t signedPower, uint16_t kickStartDuty = 0);
void stopAllMotors();
bool updateMotors();
