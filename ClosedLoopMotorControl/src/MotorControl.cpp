#include "MotorControl.h"

#if defined(ARDUINO_ARCH_ESP32)

#include <Arduino.h>
#include <esp_timer.h>

#include "Esp32MotorPins.h"

namespace {

constexpr uint8_t PWM_RESOLUTION_BITS = 10;
static_assert((1U << PWM_RESOLUTION_BITS) == kMotorFullPwmTicks, "PWM resolution must match the controller");

// All-wheel forward sweep. The raw 8-bit LEDC duties are scaled by four.
constexpr MotorCalibration kCalibration = {
  {200, 404, 612, 816, 1020},
  {
    {14, 29, 48, 67, 86},
    {13, 31, 49, 70, 89},
    {13, 30, 49, 67, 87},
    {13, 30, 48, 67, 84},
  },
};
constexpr MotorTuning TUNING = {77.0f, 200, 4.0f, 8.0f};

class Esp32MotorHardware : public MotorHardware {
 public:
  bool begin() override {
    for (uint8_t wheel = 0; wheel < kMotorWheelCount; ++wheel) {
      const int pwmPin = esp32_motor_pins::kPwm[wheel];
      const int directionPin = esp32_motor_pins::kDirection[wheel];
      pinMode(pwmPin, OUTPUT);
      digitalWrite(pwmPin, LOW);
      pinMode(directionPin, OUTPUT);
      digitalWrite(directionPin, esp32_motor_pins::kForwardLevel);
    }
    for (int pin : esp32_motor_pins::kPwm) {
      if (!ledcAttach(pin, esp32_motor_pins::kPwmFrequencyHz, PWM_RESOLUTION_BITS) || !ledcWrite(pin, 0)) {
        return false;
      }
    }
    for (uint8_t wheel = 0; wheel < kMotorWheelCount; ++wheel) {
      auto& encoder = encoders_[wheel];
      encoder.mux = &encoderMux_;
      const int pin = esp32_motor_pins::kEncoder[wheel];
      pinMode(pin, INPUT_PULLUP);
      attachInterruptArg(digitalPinToInterrupt(pin), recordEncoderEdge, &encoder, RISING);
    }
    return true;
  }

  int64_t nowMicros() override {
    return esp_timer_get_time();
  }

  int64_t snapshotEncoders(MotorEncoderSnapshot (&snapshots)[kMotorWheelCount]) override {
    portENTER_CRITICAL(&encoderMux_);
    for (uint8_t wheel = 0; wheel < kMotorWheelCount; ++wheel) snapshots[wheel] = encoders_[wheel].snapshot;
    const int64_t nowUs = esp_timer_get_time();
    portEXIT_CRITICAL(&encoderMux_);
    return nowUs;
  }

  int64_t markRunStart(MotorWheel wheel) override {
    portENTER_CRITICAL(&encoderMux_);
    encoders_[static_cast<uint8_t>(wheel)].snapshot.firstRunEdgeUs = 0;
    const int64_t nowUs = esp_timer_get_time();
    portEXIT_CRITICAL(&encoderMux_);
    return nowUs;
  }

  bool writePwm(MotorWheel wheel, uint16_t dutyTicks) override {
    return ledcWrite(esp32_motor_pins::kPwm[static_cast<uint8_t>(wheel)], dutyTicks);
  }

  void writeDirection(MotorWheel wheel, MotorDirection direction) override {
    const int level = direction == MotorDirection::Forward ? esp32_motor_pins::kForwardLevel
                                                           : !esp32_motor_pins::kForwardLevel;
    digitalWrite(esp32_motor_pins::kDirection[static_cast<uint8_t>(wheel)], level);
  }

  void disableOutputs() override {
    for (int pin : esp32_motor_pins::kPwm) {
      ledcDetach(pin);
      pinMode(pin, OUTPUT);
      digitalWrite(pin, LOW);
    }
  }

 private:
  struct Encoder {
    MotorEncoderSnapshot snapshot;
    portMUX_TYPE* mux;
  };

  static void ARDUINO_ISR_ATTR recordEncoderEdge(void* argument) {
    auto& encoder = *static_cast<Encoder*>(argument);
    auto& snapshot = encoder.snapshot;
    portENTER_CRITICAL_ISR(encoder.mux);
    const int64_t nowUs = esp_timer_get_time();
    if (snapshot.edgesUs[0] == 0 || nowUs - snapshot.edgesUs[0] >= esp32_motor_pins::kEncoderDebounceUs) {
      for (uint8_t edge = kMotorEncoderHistoryLength - 1; edge > 0; --edge) {
        snapshot.edgesUs[edge] = snapshot.edgesUs[edge - 1];
      }
      snapshot.edgesUs[0] = nowUs;
      if (snapshot.firstRunEdgeUs == 0) snapshot.firstRunEdgeUs = nowUs;
      ++snapshot.count;
    }
    portEXIT_CRITICAL_ISR(encoder.mux);
  }

  Encoder encoders_[kMotorWheelCount] = {};
  portMUX_TYPE encoderMux_ = portMUX_INITIALIZER_UNLOCKED;
};

Esp32MotorHardware hardware;
MotorController controller(hardware, kCalibration, TUNING);

}  // namespace

bool beginMotorControl() {
  return controller.begin();
}

void setMotorTarget(MotorWheel wheel, uint8_t power, MotorDirection direction) {
  controller.setTarget(wheel, power, direction);
}

void updateMotorControl() {
  controller.update();
}

MotorStatus getMotorStatus(MotorWheel wheel) {
  return controller.getStatus(wheel);
}

#endif  // ARDUINO_ARCH_ESP32
