/*
  ESP32-S3 forward motor calibration. Secure the chassis with the wheels raised.
  Open Serial Monitor at 115200 baud with Newline, then release and press BOOT.
  Send STOP to abort. Reset the board to run another capture.
*/

#include <Arduino.h>
#include <Esp32MotorPins.h>
#include <string.h>

#include "CalibrationCapture.h"

using namespace esp32_motor_pins;
using namespace calibration_capture;

constexpr uint8_t CAPTURE_PWM_RESOLUTION_BITS = 8;
constexpr uint32_t BOOT_DEBOUNCE_MS = 30;
constexpr uint8_t WARMUP_PWM = 80;
constexpr uint32_t WARMUP_MS = 2000;
constexpr uint32_t SETTLE_MS = 2000;
constexpr uint32_t MEASURE_US = 1000000;
constexpr const char* SWEEP_NAMES[kSweepCount] = {"ALL", "FL", "FR", "RL", "RR"};

struct EncoderState {
  uint32_t count;
  uint32_t lastEdgeUs;
};

struct EncoderSnapshot {
  uint32_t counts[kMotorWheelCount];
  uint32_t sampledAtUs;
};

enum class TestPhase { Idle, WaitingForStart, Warmup, Settling, Measuring };

EncoderState encoders[kMotorWheelCount] = {};
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
bool pwmAttached[kMotorWheelCount] = {};
TestPhase phase = TestPhase::Idle;
uint32_t phaseStartedMs = 0;
size_t sweepIndex = 0;
size_t testPoint = 0;
EncoderSnapshot baseline = {};
SweepResults results = {};
bool bootButtonPressed = false;
bool bootButtonArmed = false;
uint32_t bootButtonChangedMs = 0;
char commandLine[4];
size_t commandLength = 0;
bool commandOverflow = false;

void ARDUINO_ISR_ATTR onEncoderPulse(void* argument);
bool bootStartRequested(uint32_t nowMs);
EncoderSnapshot snapshotEncoderCounts();
void serviceSerial();
void disableMotorOutputs();
bool setTestMotorPwm(uint8_t pwm);
void startMotorPhase(TestPhase nextPhase, uint8_t pwm);
void finishMeasurement();
const char* encoderCheckName(EncoderCheck check);
void printResults();

void setup() {
  for (size_t wheel = 0; wheel < kMotorWheelCount; ++wheel) {
    pinMode(kPwm[wheel], OUTPUT);
    digitalWrite(kPwm[wheel], LOW);
    pinMode(kDirection[wheel], OUTPUT);
    digitalWrite(kDirection[wheel], kForwardLevel);
  }

  Serial.begin(115200);
  for (size_t wheel = 0; wheel < kMotorWheelCount; ++wheel) {
    const int pin = kPwm[wheel];
    pwmAttached[wheel] = ledcAttach(pin, kPwmFrequencyHz, CAPTURE_PWM_RESOLUTION_BITS);
    if (!pwmAttached[wheel] || !ledcWrite(pin, 0)) {
      disableMotorOutputs();
      Serial.printf("ERROR: Could not initialize motor PWM on GPIO %d\n", pin);
      return;
    }
  }

  for (size_t wheel = 0; wheel < kMotorWheelCount; ++wheel) {
    const int pin = kEncoder[wheel];
    pinMode(pin, INPUT_PULLUP);
    attachInterruptArg(digitalPinToInterrupt(pin), onEncoderPulse, &encoders[wheel], RISING);
  }

  pinMode(kBootButton, INPUT_PULLUP);
  bootButtonPressed = digitalRead(kBootButton) == LOW;
  bootButtonChangedMs = millis();
  phase = TestPhase::WaitingForStart;
  Serial.println("Release and press BOOT to start forward motor calibration. Send STOP to abort.");
}

void loop() {
  serviceSerial();

  const uint32_t nowMs = millis();
  const uint32_t elapsedMs = nowMs - phaseStartedMs;
  switch (phase) {
    case TestPhase::Idle:
      break;
    case TestPhase::WaitingForStart:
      if (bootStartRequested(nowMs)) startMotorPhase(TestPhase::Warmup, WARMUP_PWM);
      break;
    case TestPhase::Warmup:
      if (elapsedMs >= WARMUP_MS) startMotorPhase(TestPhase::Settling, kTestDuty8bit[testPoint]);
      break;
    case TestPhase::Settling:
      if (elapsedMs >= SETTLE_MS) {
        baseline = snapshotEncoderCounts();
        phase = TestPhase::Measuring;
      }
      break;
    case TestPhase::Measuring:
      if (static_cast<uint32_t>(micros() - baseline.sampledAtUs) >= MEASURE_US) finishMeasurement();
      break;
  }

  delay(1);
}

void ARDUINO_ISR_ATTR onEncoderPulse(void* argument) {
  auto& encoder = *static_cast<EncoderState*>(argument);
  const uint32_t nowUs = micros();
  portENTER_CRITICAL_ISR(&encoderMux);
  if (encoder.count == 0 || nowUs - encoder.lastEdgeUs >= kEncoderDebounceUs) {
    encoder.lastEdgeUs = nowUs;
    ++encoder.count;
  }
  portEXIT_CRITICAL_ISR(&encoderMux);
}

bool bootStartRequested(uint32_t nowMs) {
  const bool pressed = digitalRead(kBootButton) == LOW;
  if (pressed != bootButtonPressed) {
    bootButtonPressed = pressed;
    bootButtonChangedMs = nowMs;
  }

  if (nowMs - bootButtonChangedMs < BOOT_DEBOUNCE_MS) return false;
  if (!pressed) bootButtonArmed = true;
  return bootButtonArmed && pressed;
}

EncoderSnapshot snapshotEncoderCounts() {
  EncoderSnapshot snapshot;
  portENTER_CRITICAL(&encoderMux);
  snapshot.sampledAtUs = micros();
  for (size_t wheel = 0; wheel < kMotorWheelCount; ++wheel) {
    snapshot.counts[wheel] = encoders[wheel].count;
  }
  portEXIT_CRITICAL(&encoderMux);
  return snapshot;
}

void serviceSerial() {
  for (uint8_t chars = 0; chars < 32 && Serial.available() > 0; ++chars) {
    const char incoming = static_cast<char>(Serial.read());
    if (incoming == '\r') continue;
    if (incoming == '\n') {
      if (!commandOverflow && commandLength == sizeof(commandLine) &&
          memcmp(commandLine, "STOP", sizeof(commandLine)) == 0 && phase != TestPhase::Idle) {
        disableMotorOutputs();
        Serial.println("Calibration aborted. Reset the board to run again.");
      }
      commandLength = 0;
      commandOverflow = false;
    } else if (commandLength < sizeof(commandLine)) {
      commandLine[commandLength++] = incoming;
    } else {
      commandOverflow = true;
    }
  }
}

void disableMotorOutputs() {
  phase = TestPhase::Idle;
  for (size_t wheel = 0; wheel < kMotorWheelCount; ++wheel) {
    if (pwmAttached[wheel]) {
      ledcWrite(kPwm[wheel], 0);
      ledcDetach(kPwm[wheel]);
      pwmAttached[wheel] = false;
    }
    pinMode(kPwm[wheel], OUTPUT);
    digitalWrite(kPwm[wheel], LOW);
  }
}

bool setTestMotorPwm(uint8_t pwm) {
  for (size_t wheel = 0; wheel < kMotorWheelCount; ++wheel) {
    const int pin = kPwm[wheel];
    const bool active = sweepIndex == 0 || sweepIndex == wheel + 1;
    if (!ledcWrite(pin, active ? pwm : 0)) {
      disableMotorOutputs();
      Serial.printf("ERROR: Could not set motor PWM on GPIO %d\n", pin);
      return false;
    }
  }
  return true;
}

void startMotorPhase(TestPhase nextPhase, uint8_t pwm) {
  if (setTestMotorPwm(pwm)) {
    phaseStartedMs = millis();
    phase = nextPhase;
  }
}

void finishMeasurement() {
  const EncoderSnapshot end = snapshotEncoderCounts();
  auto& measurement = results[sweepIndex][testPoint];
  measurement.durationUs = end.sampledAtUs - baseline.sampledAtUs;
  for (size_t wheel = 0; wheel < kMotorWheelCount; ++wheel) {
    measurement.pulses[wheel] = end.counts[wheel] - baseline.counts[wheel];
  }

  ++testPoint;
  if (testPoint < kMotorCalibrationPointCount) {
    startMotorPhase(TestPhase::Settling, kTestDuty8bit[testPoint]);
    return;
  }

  if (!setTestMotorPwm(0)) return;
  ++sweepIndex;
  if (sweepIndex == kSweepCount) {
    disableMotorOutputs();
    printResults();
    return;
  }

  testPoint = 0;
  startMotorPhase(TestPhase::Warmup, WARMUP_PWM);
}

const char* encoderCheckName(EncoderCheck check) {
  switch (check) {
    case EncoderCheck::AllDriven: return "ALL_DRIVEN";
    case EncoderCheck::OnlyDrivenPulses: return "ONLY_DRIVEN_PULSES";
    case EncoderCheck::InactivePulses: return "INACTIVE_PULSES";
    case EncoderCheck::DrivenZero: return "DRIVEN_ZERO";
  }
  return "UNKNOWN";
}

void printResults() {
  Serial.println("Sweep,PWM_8bit,Duration_us,FL_count,FR_count,RL_count,RR_count,Encoder_check");
  for (size_t sweep = 0; sweep < kSweepCount; ++sweep) {
    for (size_t point = 0; point < kMotorCalibrationPointCount; ++point) {
      const auto& measurement = results[sweep][point];
      Serial.printf("%s,%u,%lu,%lu,%lu,%lu,%lu,%s\n", SWEEP_NAMES[sweep],
                    static_cast<unsigned>(kTestDuty8bit[point]),
                    static_cast<unsigned long>(measurement.durationUs),
                    static_cast<unsigned long>(measurement.pulses[0]),
                    static_cast<unsigned long>(measurement.pulses[1]),
                    static_cast<unsigned long>(measurement.pulses[2]),
                    static_cast<unsigned long>(measurement.pulses[3]),
                    encoderCheckName(checkEncoders(sweep, measurement)));
    }
  }

  MotorCalibration calibration = {};
  const ExportResult result = buildCalibration(results, calibration);
  if (result == ExportResult::EncoderMappingFailed) {
    Serial.println("\n// LUT export skipped. Investigate INACTIVE_PULSES or DRIVEN_ZERO in the CSV.");
    return;
  }
  if (result == ExportResult::InvalidSpeed) {
    Serial.println("\n// LUT export skipped. All-wheel speeds must be positive and strictly increasing.");
    return;
  }

  Serial.println("\nconstexpr MotorCalibration kCalibration = {");
  Serial.print("  {");
  for (size_t point = 0; point < kMotorCalibrationPointCount; ++point) {
    if (point > 0) Serial.print(", ");
    Serial.print(calibration.pwmTicks[point]);
  }
  Serial.println("},");
  Serial.println("  {");
  for (const auto& speeds : calibration.countsPerSecond) {
    Serial.print("    {");
    for (size_t point = 0; point < kMotorCalibrationPointCount; ++point) {
      if (point > 0) Serial.print(", ");
      // Nine significant digits round-trip a float. The decimal point permits the f suffix.
      Serial.printf("%#.9gf", static_cast<double>(speeds[point]));
    }
    Serial.println("},");
  }
  Serial.println("  },");
  Serial.println("};");
}
