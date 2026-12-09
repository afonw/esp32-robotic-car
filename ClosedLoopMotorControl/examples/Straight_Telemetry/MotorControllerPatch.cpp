#include "MotorControllerPatch.h"

#include <Preferences.h>
#include <esp_timer.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

namespace {
  constexpr int64_t  PI_HANDOFF_US         = 50000;        // 50 ms smooth PI blend after first 2 edges
  constexpr int64_t  STARTUP_I_TIMEOUT_US  = 400000;
  constexpr float    STARTUP_I_ENABLE_FRACTION = 0.98f;
  constexpr float    STARTUP_POSITIVE_P_LIMIT = 45.0f;    // PWM counts on the 10-bit scale
  constexpr float    MAX_I_ERROR_CPS       = 6.0f;         // Conditional integration error clamp
  constexpr float    SLOT_CAL_ALPHA        = 0.25f;        // Online per-slot eccentricity learning rate
  constexpr uint32_t MOTOR_NVS_MAGIC       = 0x4D433231UL; // "MC21"
  constexpr uint32_t MOTOR_NVS_MAGIC_V22   = 0x4D433232UL; // "MC22" compat

  struct StoredMotorCal {
    uint32_t magic;
    uint16_t savedMaxDuty;
    float    kp;
    float    ki;
    float    maxTargetCps;
    uint16_t kickDuty;
    uint8_t  lutCount;
    LutPoint lut[MotorCfg::MAX_LUT_POINTS];
  };

  struct StoredMotorCalV22 {
    uint32_t magic;
    uint16_t savedMaxDuty;
    float    kp;
    float    ki;
    float    maxTargetCps;
    float    unusedTrim;
    uint16_t kickDuty;
    uint8_t  lutCount;
    LutPoint lut[MotorCfg::MAX_LUT_POINTS];
  };

  inline float clampF(float value, float lo, float hi) {
    if (value < lo) return lo;
    if (value > hi) return hi;
    return value;
  }

  inline int64_t clampI64(int64_t value, int64_t lo, int64_t hi) {
    if (value < lo) return lo;
    if (value > hi) return hi;
    return value;
  }

  inline uint16_t computeMaxDuty(uint8_t resBits) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    return static_cast<uint16_t>(1U << resBits);
#else
    return static_cast<uint16_t>((1U << resBits) - 1U);
#endif
  }
}

// ============================================================================
// ClosedLoopMotor Implementation
// ============================================================================
ClosedLoopMotor::ClosedLoopMotor()
    : hw_(),
      setup_(),
      initialized_(false),
      openLoopBypass_(false),
      hasRunSpeed_(false),
      maxDuty_(computeMaxDuty(MotorCfg::DEFAULT_PWM_RES_BITS)),
      lastControlUs_(0),
      cmdPower_(0),
      cmdDir_(MotorDir::Forward),
      cmdKickOverride_(0),
      activeDir_(MotorDir::Forward),
      runState_(WheelRunState::Stopped),
      stateEnteredUs_(0),
      lastEstimatorPulseCount_(0),
      targetCps_(0.0f),
      rampedTargetCps_(0.0f),
      steadyHoldSec_(0.0f),
      measuredCps_(0.0f),
      integral_(0.0f),
      lastFfDuty_(0.0f),
      lastPiDuty_(0.0f),
      outputDuty_(0),
      kp_(MotorCfg::DEFAULT_KP),
      ki_(MotorCfg::DEFAULT_KI),
      maxIntegral_(MotorCfg::DEFAULT_MAX_INTEGRAL),
      defaultKickDuty_(220),
      lutCount_(0) {
  encoder_.mux          = portMUX_INITIALIZER_UNLOCKED;
  encoder_.debounceUs   = MotorCfg::DEFAULT_DEBOUNCE_US;
  encoder_.pulseCount   = 0;
  encoder_.historyHead  = 0;
  encoder_.historyCount = 0;
  encoder_.lastPeriodUs = 0;
  for (uint8_t i = 0; i < EncoderISRState::HISTORY_SIZE; ++i) {
    encoder_.edgeHistoryUs[i] = 0;
  }
  resetSlotWeights();
  applyDefaultLinearLut();
}

ClosedLoopMotor::ClosedLoopMotor(int pwmPin, int dirPin, int encoderPin, int forwardLevel)
    : ClosedLoopMotor() {
  hw_.pwmPin       = pwmPin;
  hw_.dirPin       = dirPin;
  hw_.encoderPin   = encoderPin;
  hw_.forwardLevel = forwardLevel;
}

void ClosedLoopMotor::resetSlotWeights() {
  for (uint8_t i = 0; i < MAX_SLOTS_PER_REV; ++i) {
    slotWeight_[i] = 1.0f;
  }
}

bool ClosedLoopMotor::begin(const MotorSetup& setup) {
  return begin(hw_, setup);
}

bool ClosedLoopMotor::begin(const MotorHardware& hw, const MotorSetup& setup) {
  hw_    = hw;
  setup_ = setup;

  if (hw_.pwmPin < 0 || hw_.dirPin < 0 || hw_.encoderPin < 0) {
    Serial.println(F("ERROR: ClosedLoopMotor pins must be >= 0"));
    return false;
  }

  if (setup_.pwmResBits < 1)  setup_.pwmResBits = MotorCfg::DEFAULT_PWM_RES_BITS;
  if (setup_.pwmResBits > 14) setup_.pwmResBits = 14;
  if (setup_.pwmFreqHz == 0)  setup_.pwmFreqHz  = MotorCfg::DEFAULT_PWM_FREQ_HZ;
  if (setup_.maxPower == 0)   setup_.maxPower   = MotorCfg::DEFAULT_MAX_POWER;
  if (setup_.maxTargetCps <= 0.1f) setup_.maxTargetCps = MotorCfg::DEFAULT_MAX_CPS;
  if (setup_.controlPeriodMs == 0) setup_.controlPeriodMs = MotorCfg::DEFAULT_CONTROL_MS;
  if (setup_.powerDeadband < 1)    setup_.powerDeadband   = 1;
  if (setup_.encoderSlotsPerRev > MAX_SLOTS_PER_REV ||
      setup_.encoderSlotsPerRev >= EncoderISRState::HISTORY_SIZE) {
    setup_.encoderSlotsPerRev = 0;
  }

  maxDuty_ = computeMaxDuty(setup_.pwmResBits);
  const float dutyScale = static_cast<float>(maxDuty_) / 1024.0f;

  kp_          = (setup_.kp >= 0.0f) ? setup_.kp : (MotorCfg::DEFAULT_KP * dutyScale);
  ki_          = (setup_.ki >= 0.0f) ? setup_.ki : (MotorCfg::DEFAULT_KI * dutyScale);
  maxIntegral_ = (setup_.maxIntegralDuty >= 0.0f)
                     ? setup_.maxIntegralDuty
                     : (MotorCfg::DEFAULT_MAX_INTEGRAL * dutyScale);
  defaultKickDuty_ = (hw_.kickStartDuty > 0)
                         ? clampDuty(static_cast<float>(hw_.kickStartDuty))
                         : clampDuty(220.0f * dutyScale);

  pinMode(hw_.pwmPin, OUTPUT);
  digitalWrite(hw_.pwmPin, LOW);
  pinMode(hw_.dirPin, OUTPUT);
  digitalWrite(hw_.dirPin, hw_.forwardLevel);

  if (!ledcAttach(hw_.pwmPin, setup_.pwmFreqHz, setup_.pwmResBits)) {
    Serial.printf("ERROR: ledcAttach failed on GPIO %d (freq=%lu, bits=%u)\n",
                  hw_.pwmPin,
                  static_cast<unsigned long>(setup_.pwmFreqHz),
                  setup_.pwmResBits);
    return false;
  }
  ledcWrite(hw_.pwmPin, 0);

  encoder_.debounceUs = (setup_.encoderDebounceUs >= 0) ? setup_.encoderDebounceUs : 0;
  pinMode(hw_.encoderPin, INPUT_PULLUP);
  resetEstimator();
  attachInterruptArg(digitalPinToInterrupt(hw_.encoderPin), onEncoderPulse, &encoder_, RISING);

  applyDefaultLinearLut();

  lastControlUs_  = esp_timer_get_time();
  openLoopBypass_ = false;
  initialized_    = true;
  stop();
  return true;
}

void ARDUINO_ISR_ATTR ClosedLoopMotor::onEncoderPulse(void* arg) {
  auto* enc = static_cast<EncoderISRState*>(arg);
  const int64_t nowUs = esp_timer_get_time();

  portENTER_CRITICAL_ISR(&enc->mux);
  if (enc->historyCount > 0) {
    const int64_t dt = nowUs - enc->edgeHistoryUs[enc->historyHead];
    if (dt < enc->debounceUs) {
      portEXIT_CRITICAL_ISR(&enc->mux);
      return;
    }
    enc->lastPeriodUs = dt;
    enc->historyHead  = (enc->historyHead + 1) % EncoderISRState::HISTORY_SIZE;
  } else {
    enc->historyHead  = 0;
    enc->lastPeriodUs = 0;
  }

  enc->edgeHistoryUs[enc->historyHead] = nowUs;
  if (enc->historyCount < EncoderISRState::HISTORY_SIZE) {
    enc->historyCount = enc->historyCount + 1;
  }
  enc->pulseCount = enc->pulseCount + 1;
  portEXIT_CRITICAL_ISR(&enc->mux);
}

uint16_t ClosedLoopMotor::clampDuty(float duty) const {
  if (duty <= 0.0f) return 0;
  if (duty >= static_cast<float>(maxDuty_)) return maxDuty_;
  return static_cast<uint16_t>(lroundf(duty));
}

void ClosedLoopMotor::applyHardwareOutput(MotorDir dir, uint16_t duty) {
  if (duty > maxDuty_) duty = maxDuty_;
  const int dirLevel = (dir == MotorDir::Forward)
                           ? hw_.forwardLevel
                           : (hw_.forwardLevel == HIGH ? LOW : HIGH);
  digitalWrite(hw_.dirPin, dirLevel);
  ledcWrite(hw_.pwmPin, duty);
  activeDir_  = dir;
  outputDuty_ = duty;
}

void ClosedLoopMotor::setPower(uint16_t power, MotorDir dir, uint16_t kickStartDuty) {
  if (power > setup_.maxPower) power = setup_.maxPower;
  if (kickStartDuty > maxDuty_) kickStartDuty = maxDuty_;

  if (power == 0 || power < setup_.powerDeadband) {
    cmdPower_        = 0;
    cmdDir_          = dir;
    cmdKickOverride_ = 0;
    targetCps_       = 0.0f;
    rampedTargetCps_ = 0.0f;
    steadyHoldSec_   = 0.0f;
    integral_        = 0.0f;
    lastFfDuty_      = 0.0f;
    lastPiDuty_      = 0.0f;
    runState_        = WheelRunState::Stopped;
    if (initialized_ && !openLoopBypass_) {
      applyHardwareOutput(activeDir_, 0);
    }
    return;
  }

  cmdPower_        = power;
  cmdDir_          = dir;
  cmdKickOverride_ = kickStartDuty;
  targetCps_       = (setup_.maxTargetCps * static_cast<float>(power)) / static_cast<float>(setup_.maxPower);
}

void ClosedLoopMotor::setPower(uint16_t power, bool forward, uint16_t kickStartDuty) {
  setPower(power, forward ? MotorDir::Forward : MotorDir::Reverse, kickStartDuty);
}

void ClosedLoopMotor::setSignedPower(int32_t signedPower, uint16_t kickStartDuty) {
  if (signedPower == 0) {
    stop();
    return;
  }
  const bool forward = (signedPower > 0);
  int32_t mag        = forward ? signedPower : -signedPower;
  if (mag > static_cast<int32_t>(setup_.maxPower)) mag = setup_.maxPower;
  setPower(static_cast<uint16_t>(mag),
           forward ? MotorDir::Forward : MotorDir::Reverse,
           kickStartDuty);
}

void ClosedLoopMotor::stop() {
  setPower(0, activeDir_, 0);
}

bool ClosedLoopMotor::writeRawDuty(uint16_t duty, MotorDir dir) {
  if (!initialized_) return false;
  applyHardwareOutput(dir, duty);
  return true;
}

void ClosedLoopMotor::setOpenLoopBypass(bool enabled) {
  openLoopBypass_ = enabled;
  if (!enabled) {
    lastControlUs_ = esp_timer_get_time();
    integral_      = 0.0f;
    resetEstimator();
  }
}

bool ClosedLoopMotor::update() {
  if (!initialized_ || openLoopBypass_) return false;

  const int64_t nowUs     = esp_timer_get_time();
  const int64_t elapsedUs = nowUs - lastControlUs_;
  const int64_t periodUs  = static_cast<int64_t>(setup_.controlPeriodMs) * 1000LL;
  if (elapsedUs < periodUs) return false;

  lastControlUs_ = nowUs;
  float dtSec    = static_cast<float>(elapsedUs) * 1e-6f;
  if (dtSec > 0.1f) dtSec = 0.1f;

  return updateAt(nowUs, dtSec);
}

bool ClosedLoopMotor::updateAt(int64_t nowUs, float dtSec) {
  if (!initialized_ || openLoopBypass_) return false;
  updateSpeedEstimate(nowUs, dtSec);
  updateControl(nowUs, dtSec);
  return true;
}

void ClosedLoopMotor::resetEstimator() {
  portENTER_CRITICAL(&encoder_.mux);
  encoder_.historyHead     = 0;
  encoder_.historyCount    = 0;
  encoder_.lastPeriodUs    = 0;
  lastEstimatorPulseCount_ = encoder_.pulseCount;
  portEXIT_CRITICAL(&encoder_.mux);
  measuredCps_ = 0.0f;
  speedIntervals_ = 0;
  slotCalUpdates_ = 0;
  resetSlotWeights();
}

int64_t ClosedLoopMotor::computeSpeedExpiryUs(float targetCps) const {
  if (targetCps <= 0.05f) return MotorCfg::MIN_SPEED_EXPIRY_US;
  const int64_t scaledUs = static_cast<int64_t>(ceilf((2.5f * 1000000.0f) / targetCps));
  return clampI64(scaledUs, MotorCfg::MIN_SPEED_EXPIRY_US, MotorCfg::MAX_SPEED_EXPIRY_US);
}

void ClosedLoopMotor::updateSpeedEstimate(int64_t nowUs, float dtSec) {
  uint32_t snapPulseCount;
  uint8_t  snapHistCount;
  uint8_t  snapHead;
  int64_t  snapLastPeriodUs;
  int64_t  snapEdges[EncoderISRState::HISTORY_SIZE];

  portENTER_CRITICAL(&encoder_.mux);
  snapPulseCount   = encoder_.pulseCount;
  snapHistCount    = encoder_.historyCount;
  snapHead         = encoder_.historyHead;
  snapLastPeriodUs = encoder_.lastPeriodUs;
  for (uint8_t j = 0; j < EncoderISRState::HISTORY_SIZE; ++j) {
    snapEdges[j] = encoder_.edgeHistoryUs[j];
  }
  portEXIT_CRITICAL(&encoder_.mux);

  // Track how long the setpoint has been at steady cruise (vs dynamically ramping)
  if (runState_ == WheelRunState::Running && targetCps_ > 0.1f &&
      fabsf(rampedTargetCps_ - targetCps_) < 0.05f) {
    steadyHoldSec_ += dtSec;
  } else {
    steadyHoldSec_ = 0.0f;
  }

  if (snapHistCount == 0) {
    measuredCps_ = 0.0f;
    speedIntervals_ = 0;
    return;
  }

  const int64_t newestEdgeUs = snapEdges[snapHead];
  const int64_t elapsedUs    = nowUs - newestEdgeUs;
  const int64_t expiryUs     = (runState_ == WheelRunState::Running)
                                   ? computeSpeedExpiryUs(targetCps_)
                                   : MotorCfg::MIN_SPEED_EXPIRY_US;

  if (elapsedUs >= expiryUs) {
    measuredCps_ = 0.0f;
    speedIntervals_ = 0;
    portENTER_CRITICAL(&encoder_.mux);
    if (encoder_.pulseCount == snapPulseCount) {
      encoder_.historyCount = 0;
      encoder_.lastPeriodUs = 0;
    }
    portEXIT_CRITICAL(&encoder_.mux);
    return;
  }

  if (snapHistCount < 2) {
    lastEstimatorPulseCount_ = snapPulseCount;
    return;
  }

  const uint8_t slotsPerRev = setup_.encoderSlotsPerRev;
  const bool isSteady       = (steadyHoldSec_ >= 0.12f);
  const float emaAlpha      = isSteady ? setup_.speedEmaAlpha : 1.0f;
  const bool decelerating   = (rampedTargetCps_ < measuredCps_ - 1.5f);
  const int64_t overdueThreshUs =
      decelerating ? ((snapLastPeriodUs * 27LL) / 25LL) : ((snapLastPeriodUs * 27LL) / 20LL);

  const bool overdueDecay = (snapLastPeriodUs > 0) &&
                            (elapsedUs > overdueThreshUs) &&
                            (elapsedUs > 0);
  const bool newPulseArrived = (snapPulseCount != lastEstimatorPulseCount_);

  if (!newPulseArrived) {
    if (overdueDecay) {
      const float nextSlotW = (slotsPerRev > 0) ? slotWeight_[snapPulseCount % slotsPerRev] : 1.0f;
      const float decayCps  = (nextSlotW * 1000000.0f) / static_cast<float>(elapsedUs);
      if (decayCps < measuredCps_) {
        measuredCps_ = emaAlpha * decayCps + (1.0f - emaAlpha) * measuredCps_;
      }
    }
    return;
  }

  lastEstimatorPulseCount_ = snapPulseCount;

  // Learn slot geometry only during the first three eligible cruise revolutions.
  // Freeze the weights afterward so cruise feedback does not keep recalibrating.
  if (slotsPerRev >= 4 && snapHistCount >= static_cast<uint8_t>(slotsPerRev + 1)) {
    const float revSec = static_cast<float>(slotsPerRev) / fmaxf(8.0f, targetCps_);
    const float calStartSec =
        fmaxf(0.35f, static_cast<float>(slotsPerRev + 1) / fmaxf(8.0f, targetCps_)) + 0.15f;
    if (steadyHoldSec_ >= calStartSec && steadyHoldSec_ < calStartSec + 3.0f * revSec &&
        fabsf(measuredCps_ - targetCps_) <= targetCps_ * 0.05f) {
      const uint8_t prevIdx =
          (snapHead + EncoderISRState::HISTORY_SIZE - 1) % EncoderISRState::HISTORY_SIZE;
      const uint8_t revIdx =
          (snapHead + EncoderISRState::HISTORY_SIZE - slotsPerRev) % EncoderISRState::HISTORY_SIZE;
      const int64_t dt1Us   = newestEdgeUs - snapEdges[prevIdx];
      const int64_t dtRevUs = newestEdgeUs - snapEdges[revIdx];
      if (dt1Us > 0 && dtRevUs > 0) {
        const uint8_t slotIdx = static_cast<uint8_t>((snapPulseCount - 1U) % slotsPerRev);
        const float obsWeight = clampF(
            (static_cast<float>(slotsPerRev) * static_cast<float>(dt1Us)) / static_cast<float>(dtRevUs),
            0.80f, 1.20f);
        slotWeight_[slotIdx] += SLOT_CAL_ALPHA * (obsWeight - slotWeight_[slotIdx]);
        ++slotCalUpdates_;

        // Re-normalize so the 20 slot weights always sum to exact slotsPerRev (zero speed bias)
        float sumW = 0.0f;
        for (uint8_t s = 0; s < slotsPerRev; ++s) sumW += slotWeight_[s];
        if (sumW > 0.1f) {
          const float norm = static_cast<float>(slotsPerRev) / sumW;
          for (uint8_t s = 0; s < slotsPerRev; ++s) slotWeight_[s] *= norm;
        }
      }
    }
  }

  const uint8_t bestIntervals = isSteady && snapHistCount >= 3 ? 2 : 1;
  const uint8_t olderIdx =
      (snapHead + EncoderISRState::HISTORY_SIZE - bestIntervals) % EncoderISRState::HISTORY_SIZE;
  const int64_t bestSpanUs = newestEdgeUs - snapEdges[olderIdx];
  if (bestSpanUs <= 0) return;
  speedIntervals_ = bestIntervals;

  float effectiveSlots = static_cast<float>(bestIntervals);
  if (slotsPerRev >= 4) {
    effectiveSlots = 0.0f;
    for (uint8_t m = 0; m < bestIntervals; ++m) {
      const uint8_t slotIdx = static_cast<uint8_t>((snapPulseCount - 1U - m) % slotsPerRev);
      effectiveSlots += slotWeight_[slotIdx];
    }
  }

  float rawCps = (effectiveSlots * 1000000.0f) / static_cast<float>(bestSpanUs);
  if (overdueDecay) {
    const float nextSlotW = (slotsPerRev > 0) ? slotWeight_[snapPulseCount % slotsPerRev] : 1.0f;
    const float decayCps  = (nextSlotW * 1000000.0f) / static_cast<float>(elapsedUs);
    if (decayCps < rawCps) {
      rawCps = decayCps;
    }
  }

  if (measuredCps_ <= 0.01f) {
    measuredCps_ = rawCps;
  } else {
    measuredCps_ = emaAlpha * rawCps + (1.0f - emaAlpha) * measuredCps_;
  }
}

void ClosedLoopMotor::updateControl(int64_t nowUs, float dtSec) {
  // 1. Stop
  if (cmdPower_ == 0 || targetCps_ <= 0.0f) {
    runState_        = WheelRunState::Stopped;
    rampedTargetCps_ = 0.0f;
    steadyHoldSec_   = 0.0f;
    integral_        = 0.0f;
    lastFfDuty_      = 0.0f;
    lastPiDuty_      = 0.0f;
    applyHardwareOutput(activeDir_, 0);
    return;
  }

  const uint16_t kickDuty = (cmdKickOverride_ > 0) ? cmdKickOverride_ : defaultKickDuty_;

  // 2. Flip direction immediately if commanded direction changed
  if (cmdDir_ != activeDir_) {
    activeDir_ = cmdDir_;
    runState_  = WheelRunState::Stopped;
  }

  // 3. Stopped -> KickStart
  if (runState_ == WheelRunState::Stopped) {
    resetEstimator();
    activeDir_          = cmdDir_;
    runState_           = WheelRunState::KickStart;
    stateEnteredUs_     = nowUs;
    hasRunSpeed_        = false;
    startupIntegralReady_ = false;
    rampedTargetCps_    = 0.0f;
    integral_           = 0.0f;
  }

  // Symmetric acceleration & deceleration rate preserves Mecanum omni velocity vectors
  if (setup_.accelLimitCpsPerSec > 0.0f) {
    const float maxStep = setup_.accelLimitCpsPerSec * dtSec;
    if (rampedTargetCps_ < targetCps_) {
      rampedTargetCps_ = fminf(targetCps_, rampedTargetCps_ + maxStep);
    } else if (rampedTargetCps_ > targetCps_) {
      rampedTargetCps_ = fmaxf(targetCps_, rampedTargetCps_ - maxStep);
    }
  } else {
    rampedTargetCps_ = targetCps_;
  }

  const float ffDuty = lookupFeedforwardDuty(rampedTargetCps_);

  // 4. KickStart: wait for a speed estimate from two fresh edges, or for the timeout
  if (runState_ == WheelRunState::KickStart) {
    const bool speedAvailable = measuredCps_ > 0.0f;
    const bool kickExpired    = ((nowUs - stateEnteredUs_) >= setup_.kickMaxDurationUs);

    if (!speedAvailable && !kickExpired) {
      lastFfDuty_ = ffDuty;
      const float kickTargetDuty = fmaxf(static_cast<float>(kickDuty), ffDuty);
      lastPiDuty_ = kickTargetDuty - ffDuty;
      applyHardwareOutput(activeDir_, clampDuty(kickTargetDuty));
      return;
    }

    runState_       = WheelRunState::Running;
    stateEnteredUs_ = nowUs;
  }

  // 5. Hold smooth feedforward until 2 edges produce a valid speed estimate
  if (!hasRunSpeed_) {
    if (measuredCps_ > 0.0f) {
      hasRunSpeed_    = true;
      stateEnteredUs_ = nowUs;
      handoffDuty_    = outputDuty_;
    } else {
      const float holdDuty = fmaxf(static_cast<float>(kickDuty), ffDuty);
      lastFfDuty_          = ffDuty;
      lastPiDuty_          = holdDuty - ffDuty;
      applyHardwareOutput(activeDir_, clampDuty(holdDuty));
      stateEnteredUs_ = nowUs;
      return;
    }
  }

  const float handoffFraction =
      fminf(1.0f, static_cast<float>(nowUs - stateEnteredUs_) / PI_HANDOFF_US);
  const float dutyScale = static_cast<float>(maxDuty_) / 1024.0f;
  const float error     = rampedTargetCps_ - measuredCps_;

  if (!startupIntegralReady_) {
    const float enableSpeed = targetCps_ * STARTUP_I_ENABLE_FRACTION;
    startupIntegralReady_ = (rampedTargetCps_ >= enableSpeed && measuredCps_ >= enableSpeed) ||
                            nowUs - stateEnteredUs_ >= STARTUP_I_TIMEOUT_US;
  }
  const float positivePLimit = startupIntegralReady_ ? 70.0f : STARTUP_POSITIVE_P_LIMIT;
  const float pTerm = clampF(kp_ * error, -100.0f * dutyScale, positivePLimit * dutyScale);
  const float uPre = ffDuty + pTerm + integral_;
  const float speedIRate = ki_ * clampF(error, -MAX_I_ERROR_CPS, MAX_I_ERROR_CPS);
  // Feedforward and P handle launch. Allow negative integration immediately
  // and give a loaded wheel access to full PI if it has not reached the band.
  const float integralRate = startupIntegralReady_ ? speedIRate : fminf(speedIRate, 0.0f);
  const bool satHigh = (uPre >= static_cast<float>(maxDuty_) && integralRate > 0.0f);
  const bool satLow  = (uPre <= 0.0f && integralRate < 0.0f);
  if (handoffFraction >= 1.0f && !satHigh && !satLow) {
    integral_ += integralRate * dtSec;
    if (integral_ > maxIntegral_)  integral_ = maxIntegral_;
    if (integral_ < -maxIntegral_) integral_ = -maxIntegral_;
  }

  // Transition from the last applied startup duty once feedback is valid.
  const float requestedDuty = clampF(ffDuty + pTerm + integral_, 0.0f, maxDuty_);
  const float appliedDuty = handoffDuty_ + handoffFraction * (requestedDuty - handoffDuty_);

  lastFfDuty_ = ffDuty;
  lastPiDuty_ = appliedDuty - ffDuty;
  applyHardwareOutput(activeDir_, clampDuty(appliedDuty));
}

void ClosedLoopMotor::applyDefaultLinearLut() {
  const float dutyScale = static_cast<float>(maxDuty_) / 1024.0f;
  setLinearFeedforward(80.0f * dutyScale, setup_.maxTargetCps, 0.90f * static_cast<float>(maxDuty_));
}

void ClosedLoopMotor::setLut(const LutPoint* points, uint8_t count) {
  if (!points || count < 2) return;
  if (count > MotorCfg::MAX_LUT_POINTS) count = MotorCfg::MAX_LUT_POINTS;
  lutCount_ = count;
  for (uint8_t i = 0; i < count; ++i) {
    lut_[i] = points[i];
  }
}

uint8_t ClosedLoopMotor::getLut(LutPoint* outPoints, uint8_t maxCount) const {
  if (!outPoints || maxCount == 0) return 0;
  const uint8_t n = (lutCount_ < maxCount) ? lutCount_ : maxCount;
  for (uint8_t i = 0; i < n; ++i) {
    outPoints[i] = lut_[i];
  }
  return n;
}

void ClosedLoopMotor::setLinearFeedforward(float minMoveDuty, float maxSpeedCps, float maxSpeedDuty) {
  if (maxSpeedCps <= 0.1f) maxSpeedCps = setup_.maxTargetCps;
  lutCount_ = 2;
  lut_[0]   = LutPoint(0.0f, minMoveDuty);
  lut_[1]   = LutPoint(maxSpeedCps, maxSpeedDuty);
}

float ClosedLoopMotor::lookupFeedforwardDuty(float targetCps) const {
  if (targetCps <= 0.0f || lutCount_ < 2) return 0.0f;

  for (uint8_t i = 0; i < lutCount_ - 1; ++i) {
    if (targetCps <= lut_[i + 1].cps) {
      const float span = lut_[i + 1].cps - lut_[i].cps;
      if (span <= 0.001f) return lut_[i + 1].duty;
      const float frac = (targetCps - lut_[i].cps) / span;
      return lut_[i].duty + frac * (lut_[i + 1].duty - lut_[i].duty);
    }
  }

  const float topSpan = lut_[lutCount_ - 1].cps - lut_[lutCount_ - 2].cps;
  if (topSpan <= 0.001f) return static_cast<float>(maxDuty_);
  const float slope  = (lut_[lutCount_ - 1].duty - lut_[lutCount_ - 2].duty) / topSpan;
  const float extrap = lut_[lutCount_ - 1].duty + slope * (targetCps - lut_[lutCount_ - 1].cps);
  return fminf(extrap, static_cast<float>(maxDuty_));
}

void ClosedLoopMotor::setGains(float kp, float ki) {
  kp_ = (kp >= 0.0f) ? kp : 0.0f;
  ki_ = (ki >= 0.0f) ? ki : 0.0f;
}

void ClosedLoopMotor::setMaxTargetCps(float maxCps) {
  if (maxCps >= 1.0f && maxCps <= 5000.0f) {
    setup_.maxTargetCps = maxCps;
    if (cmdPower_ > 0) {
      targetCps_ = (setup_.maxTargetCps * static_cast<float>(cmdPower_)) / static_cast<float>(setup_.maxPower);
    }
  }
}

void ClosedLoopMotor::setMaxPower(uint16_t maxPower) {
  if (maxPower >= 1) {
    setup_.maxPower = maxPower;
    if (cmdPower_ > setup_.maxPower) cmdPower_ = setup_.maxPower;
    if (cmdPower_ > 0) {
      targetCps_ = (setup_.maxTargetCps * static_cast<float>(cmdPower_)) / static_cast<float>(setup_.maxPower);
    }
  }
}

void ClosedLoopMotor::setPowerDeadband(uint16_t deadband) {
  setup_.powerDeadband = (deadband < 1) ? 1 : deadband;
}

void ClosedLoopMotor::setAccelLimit(float cpsPerSec) {
  setup_.accelLimitCpsPerSec = (cpsPerSec > 0.0f) ? cpsPerSec : 0.0f;
}

void ClosedLoopMotor::setKickStartDuty(uint16_t duty) {
  defaultKickDuty_ = (duty > maxDuty_) ? maxDuty_ : duty;
}

bool ClosedLoopMotor::saveToNvs(const char* key, const char* ns) const {
  if (!key || !ns) return false;
  StoredMotorCal blob{};
  blob.magic        = MOTOR_NVS_MAGIC;
  blob.savedMaxDuty = maxDuty_;
  blob.kp           = kp_;
  blob.ki           = ki_;
  blob.maxTargetCps = setup_.maxTargetCps;
  blob.kickDuty     = defaultKickDuty_;
  blob.lutCount     = lutCount_;
  for (uint8_t i = 0; i < lutCount_ && i < MotorCfg::MAX_LUT_POINTS; ++i) {
    blob.lut[i] = lut_[i];
  }

  Preferences prefs;
  if (!prefs.begin(ns, false)) return false;
  const size_t written = prefs.putBytes(key, &blob, sizeof(blob));
  prefs.end();
  return written == sizeof(blob);
}

bool ClosedLoopMotor::loadFromNvs(const char* key, const char* ns) {
  if (!key || !ns) return false;
  Preferences prefs;
  if (!prefs.begin(ns, true)) return false;

  const size_t totalLen = prefs.getBytesLength(key);
  if (totalLen == sizeof(StoredMotorCal)) {
    StoredMotorCal blob{};
    const size_t len = prefs.getBytes(key, &blob, sizeof(blob));
    prefs.end();
    if (len != sizeof(blob) || blob.magic != MOTOR_NVS_MAGIC ||
        blob.savedMaxDuty == 0 || blob.lutCount < 2 || blob.lutCount > MotorCfg::MAX_LUT_POINTS) {
      return false;
    }
    const float scale   = static_cast<float>(maxDuty_) / static_cast<float>(blob.savedMaxDuty);
    kp_                 = blob.kp * scale;
    ki_                 = blob.ki * scale;
    setup_.maxTargetCps = blob.maxTargetCps;
    defaultKickDuty_    = clampDuty(static_cast<float>(blob.kickDuty) * scale);
    lutCount_           = blob.lutCount;
    for (uint8_t i = 0; i < lutCount_; ++i) {
      lut_[i].cps  = blob.lut[i].cps;
      lut_[i].duty = blob.lut[i].duty * scale;
    }
    return true;
  }

  if (totalLen == sizeof(StoredMotorCalV22)) {
    StoredMotorCalV22 blob{};
    const size_t len = prefs.getBytes(key, &blob, sizeof(blob));
    prefs.end();
    if (len != sizeof(blob) || blob.magic != MOTOR_NVS_MAGIC_V22 ||
        blob.savedMaxDuty == 0 || blob.lutCount < 2 || blob.lutCount > MotorCfg::MAX_LUT_POINTS) {
      return false;
    }
    const float scale   = static_cast<float>(maxDuty_) / static_cast<float>(blob.savedMaxDuty);
    kp_                 = blob.kp * scale;
    ki_                 = blob.ki * scale;
    setup_.maxTargetCps = blob.maxTargetCps;
    defaultKickDuty_    = clampDuty(static_cast<float>(blob.kickDuty) * scale);
    lutCount_           = blob.lutCount;
    for (uint8_t i = 0; i < lutCount_; ++i) {
      lut_[i].cps  = blob.lut[i].cps;
      lut_[i].duty = blob.lut[i].duty * scale;
    }
    return true;
  }

  prefs.end();
  return false;
}

MotorTelemetry ClosedLoopMotor::getTelemetry() const {
  MotorTelemetry t{};
  t.commandedPower  = cmdPower_;
  t.commandedDir    = cmdDir_;
  t.activeDir       = activeDir_;
  t.state           = runState_;
  t.targetCps       = targetCps_;
  t.rampedTargetCps = rampedTargetCps_;
  t.measuredCps     = measuredCps_;
  t.ffDuty          = lastFfDuty_;
  t.piDuty          = lastPiDuty_;
  t.speedIntervals  = speedIntervals_;
  t.slotCalUpdates  = slotCalUpdates_;
  t.integralDuty    = integral_;
  t.outputDuty      = outputDuty_;
  t.kickDuty        = (cmdKickOverride_ > 0) ? cmdKickOverride_ : defaultKickDuty_;
  t.maxDuty         = maxDuty_;
  t.totalPulses     = getEncoderCount();
  return t;
}

uint32_t ClosedLoopMotor::getEncoderCount() const {
  EncoderISRState& enc = const_cast<EncoderISRState&>(encoder_);
  portENTER_CRITICAL(&enc.mux);
  const uint32_t count = enc.pulseCount;
  portEXIT_CRITICAL(&enc.mux);
  return count;
}

// ============================================================================
// MotorController (General-Purpose 1..N Manager)
// ============================================================================
MotorController gMotors;

MotorController::MotorController()
    : motorCount_(0),
      initialized_(false),
      openLoopBypass_(false),
      controlPeriodMs_(MotorCfg::DEFAULT_CONTROL_MS),
      lastControlUs_(0) {}

bool MotorController::begin(const MotorHardware* hardwareList,
                            uint8_t              motorCount,
                            const MotorSetup&    setup,
                            bool                 loadFromNvs) {
  if (!hardwareList || motorCount == 0 || motorCount > MotorCfg::MAX_MOTORS) {
    Serial.printf("ERROR: motorCount must be 1..%u\n", MotorCfg::MAX_MOTORS);
    return false;
  }

  motorCount_      = motorCount;
  controlPeriodMs_ = (setup.controlPeriodMs > 0) ? setup.controlPeriodMs : MotorCfg::DEFAULT_CONTROL_MS;

  for (uint8_t i = 0; i < motorCount_; ++i) {
    if (!motors_[i].begin(hardwareList[i], setup)) {
      initialized_ = false;
      return false;
    }
  }

  if (loadFromNvs) {
    loadCalibrationFromNvs();
  }

  lastControlUs_  = esp_timer_get_time();
  openLoopBypass_ = false;
  initialized_    = true;
  stopAll();
  return true;
}

ClosedLoopMotor& MotorController::motor(uint8_t index) {
  if (index >= MotorCfg::MAX_MOTORS) index = 0;
  return motors_[index];
}

const ClosedLoopMotor& MotorController::motor(uint8_t index) const {
  if (index >= MotorCfg::MAX_MOTORS) index = 0;
  return motors_[index];
}

void MotorController::setMotor(uint8_t motorIndex, uint16_t power, MotorDir dir, uint16_t kickStartDuty) {
  if (motorIndex >= motorCount_) return;
  motors_[motorIndex].setPower(power, dir, kickStartDuty);
}

void MotorController::setMotor(uint8_t motorIndex, uint16_t power, bool forward, uint16_t kickStartDuty) {
  if (motorIndex >= motorCount_) return;
  motors_[motorIndex].setPower(power, forward, kickStartDuty);
}

void MotorController::setMotorSigned(uint8_t motorIndex, int32_t signedPower, uint16_t kickStartDuty) {
  if (motorIndex >= motorCount_) return;
  motors_[motorIndex].setSignedPower(signedPower, kickStartDuty);
}

void MotorController::stopAll() {
  for (uint8_t i = 0; i < motorCount_; ++i) {
    motors_[i].stop();
  }
}

bool MotorController::update() {
  if (!initialized_ || openLoopBypass_) return false;

  const int64_t nowUs     = esp_timer_get_time();
  const int64_t elapsedUs = nowUs - lastControlUs_;
  const int64_t periodUs  = static_cast<int64_t>(controlPeriodMs_) * 1000LL;
  if (elapsedUs < periodUs) return false;

  lastControlUs_ = nowUs;
  float dtSec    = static_cast<float>(elapsedUs) * 1e-6f;
  if (dtSec > 0.1f) dtSec = 0.1f;

  for (uint8_t i = 0; i < motorCount_; ++i) {
    motors_[i].updateAt(nowUs, dtSec);
  }
  return true;
}

bool MotorController::writeRawDuty(uint8_t motorIndex, uint16_t duty, MotorDir dir) {
  if (!initialized_ || motorIndex >= motorCount_) return false;
  return motors_[motorIndex].writeRawDuty(duty, dir);
}

void MotorController::setOpenLoopBypass(bool enabled) {
  openLoopBypass_ = enabled;
  for (uint8_t i = 0; i < motorCount_; ++i) {
    motors_[i].setOpenLoopBypass(enabled);
  }
  if (!enabled) {
    lastControlUs_ = esp_timer_get_time();
  }
}

void MotorController::setGains(float kp, float ki) {
  for (uint8_t i = 0; i < motorCount_; ++i) motors_[i].setGains(kp, ki);
}

void MotorController::setMaxTargetCps(float maxCps) {
  for (uint8_t i = 0; i < motorCount_; ++i) motors_[i].setMaxTargetCps(maxCps);
}

void MotorController::setMaxPower(uint16_t maxPower) {
  for (uint8_t i = 0; i < motorCount_; ++i) motors_[i].setMaxPower(maxPower);
}

void MotorController::setPowerDeadband(uint16_t deadband) {
  for (uint8_t i = 0; i < motorCount_; ++i) motors_[i].setPowerDeadband(deadband);
}

void MotorController::setAccelLimit(float cpsPerSec) {
  for (uint8_t i = 0; i < motorCount_; ++i) motors_[i].setAccelLimit(cpsPerSec);
}

void MotorController::setKickStartDuty(uint8_t motorIndex, uint16_t duty) {
  if (motorIndex < motorCount_) motors_[motorIndex].setKickStartDuty(duty);
}

void MotorController::setAllKickStartDuty(uint16_t duty) {
  for (uint8_t i = 0; i < motorCount_; ++i) motors_[i].setKickStartDuty(duty);
}

uint16_t MotorController::getKickStartDuty(uint8_t motorIndex) const {
  return (motorIndex < motorCount_) ? motors_[motorIndex].getKickStartDuty() : 0;
}

void MotorController::resetLinearCalibration() {
  const float scale = static_cast<float>(getMaxDuty()) / 1024.0f;
  for (uint8_t i = 0; i < motorCount_; ++i) {
    motors_[i].setGains(MotorCfg::DEFAULT_KP * scale, MotorCfg::DEFAULT_KI * scale);
    motors_[i].setLinearFeedforward(80.0f * scale,
                                    motors_[i].getMaxTargetCps(),
                                    0.90f * static_cast<float>(motors_[i].getMaxDuty()));
  }
}

void MotorController::setMotorLut(uint8_t motorIndex, const LutPoint* points, uint8_t count) {
  if (motorIndex < motorCount_) motors_[motorIndex].setLut(points, count);
}

uint8_t MotorController::getMotorLut(uint8_t motorIndex, LutPoint* outPoints, uint8_t maxCount) const {
  return (motorIndex < motorCount_) ? motors_[motorIndex].getLut(outPoints, maxCount) : 0;
}

float MotorController::lookupFeedforwardDuty(uint8_t motorIndex, float targetCps) const {
  return (motorIndex < motorCount_) ? motors_[motorIndex].lookupFeedforwardDuty(targetCps) : 0.0f;
}

bool MotorController::saveCalibrationToNvs(const char* ns) const {
  bool ok = true;
  char key[8];
  for (uint8_t i = 0; i < motorCount_; ++i) {
    snprintf(key, sizeof(key), "m%u", i);
    if (!motors_[i].saveToNvs(key, ns)) ok = false;
  }
  return ok;
}

bool MotorController::loadCalibrationFromNvs(const char* ns) {
  bool anyLoaded = false;
  char key[8];
  for (uint8_t i = 0; i < motorCount_; ++i) {
    snprintf(key, sizeof(key), "m%u", i);
    if (motors_[i].loadFromNvs(key, ns)) anyLoaded = true;
  }
  return anyLoaded;
}

MotorTelemetry MotorController::getTelemetry(uint8_t motorIndex) const {
  return (motorIndex < motorCount_) ? motors_[motorIndex].getTelemetry() : MotorTelemetry{};
}

uint32_t MotorController::getEncoderCount(uint8_t motorIndex) const {
  return (motorIndex < motorCount_) ? motors_[motorIndex].getEncoderCount() : 0;
}

void MotorController::snapshotEncoderCounts(uint32_t* outCounts) const {
  if (!outCounts) return;
  for (uint8_t i = 0; i < motorCount_; ++i) {
    outCounts[i] = motors_[i].getEncoderCount();
  }
}

const char* MotorController::stateName(WheelRunState state) {
  switch (state) {
    case WheelRunState::Stopped:   return "STOP";
    case WheelRunState::KickStart: return "KICK";
    case WheelRunState::Running:   return "RUN";
    default:                       return "?";
  }
}

// ============================================================================
// Drop-In Global Helper Functions (Mode 2)
// ============================================================================
bool initMotors(const MotorHardware* hardwareList,
                uint8_t              motorCount,
                const MotorSetup&    setup,
                bool                 loadFromNvs) {
  return gMotors.begin(hardwareList, motorCount, setup, loadFromNvs);
}

void setMotor(uint8_t motorIndex, uint16_t power, MotorDir dir, uint16_t kickStartDuty) {
  gMotors.setMotor(motorIndex, power, dir, kickStartDuty);
}

void setMotor(uint8_t motorIndex, uint16_t power, bool forward, uint16_t kickStartDuty) {
  gMotors.setMotor(motorIndex, power, forward, kickStartDuty);
}

void setMotorSigned(uint8_t motorIndex, int32_t signedPower, uint16_t kickStartDuty) {
  gMotors.setMotorSigned(motorIndex, signedPower, kickStartDuty);
}

void stopAllMotors() {
  gMotors.stopAll();
}

bool updateMotors() {
  return gMotors.update();
}
