/*
  ESP32-S3 closed-loop motor bench test.
  Secure the chassis with space for the wheels to turn, then press BOOT to arm.
  Serial Monitor at 115200 baud with Newline: FL,128,F or ALL,255,F.
  Wheel names: FL, FR, RL, RR, ALL. Directions: F and R. STOP ends a run.
  Runs last at most 15 seconds. The CSV summary prints after the motors stop.
*/

#include <Arduino.h>
#include <string.h>

#include <Esp32MotorPins.h>
#include <MotorControl.h>

constexpr int BOOT_BUTTON_PIN = esp32_motor_pins::kBootButton;
constexpr uint32_t BOOT_DEBOUNCE_MS = 30;
constexpr uint32_t RUN_LIMIT_MS = 15000;
constexpr const char* WHEEL_NAMES[] = {"FL", "FR", "RL", "RR"};
constexpr size_t WHEEL_COUNT = sizeof(WHEEL_NAMES) / sizeof(WHEEL_NAMES[0]);

bool controllerReady = false;
bool armed = false;
bool bootReading = false;
bool bootReleased = false;
uint32_t bootChangedMs = 0;
bool benchRunning = false;
uint32_t runStartedMs = 0;
uint32_t baselineCounts[WHEEL_COUNT];

char commandLine[24];
size_t commandLength = 0;
bool commandOverflow = false;

void updateBenchArming();
void serviceBenchSerial();
void handleBenchCommand(char* line);
void serviceBenchRun();
void finishBenchRun();
const char* motorStateName(MotorState state);

void setup() {
  Serial.begin(115200);
  controllerReady = beginMotorControl();
  if (!controllerReady) {
    Serial.println("ERROR: Motor PWM initialization failed.");
    return;
  }

  pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);
  bootReading = digitalRead(BOOT_BUTTON_PIN) == LOW;
  bootChangedMs = millis();
}

void loop() {
  if (controllerReady) {
    updateBenchArming();
    updateMotorControl();
    serviceBenchRun();
    if (controllerReady) serviceBenchSerial();
  }
  delay(1);
}

void updateBenchArming() {
  if (armed) return;

  const uint32_t nowMs = millis();
  const bool pressed = digitalRead(BOOT_BUTTON_PIN) == LOW;
  if (pressed != bootReading) {
    bootReading = pressed;
    bootChangedMs = nowMs;
  }
  if (nowMs - bootChangedMs < BOOT_DEBOUNCE_MS) return;

  if (!pressed) bootReleased = true;
  armed = bootReleased && pressed;
}

void serviceBenchSerial() {
  // Leave time for the controller even if commands arrive continuously.
  for (size_t bytes = 0; bytes < sizeof(commandLine) && Serial.available() > 0; ++bytes) {
    const char character = static_cast<char>(Serial.read());
    if (character == '\r') continue;
    if (character == '\n') {
      if (commandOverflow) {
        Serial.println("ERROR: Command too long.");
      } else if (commandLength > 0) {
        commandLine[commandLength] = '\0';
        handleBenchCommand(commandLine);
      }
      commandLength = 0;
      commandOverflow = false;
    } else if (commandLength < sizeof(commandLine) - 1) {
      commandLine[commandLength++] = character;
    } else {
      commandOverflow = true;
    }
  }
}

void handleBenchCommand(char* line) {
  if (strcmp(line, "STOP") == 0) {
    finishBenchRun();
    return;
  }
  if (!armed) {
    Serial.println("ERROR: Press BOOT to arm the motor test.");
    return;
  }

  char* powerText = strchr(line, ',');
  char* directionText = powerText ? strchr(powerText + 1, ',') : nullptr;
  if (!directionText || directionText == powerText + 1 ||
      (strcmp(directionText + 1, "F") != 0 && strcmp(directionText + 1, "R") != 0)) {
    Serial.println("ERROR: Use WHEEL,POWER,F or WHEEL,POWER,R.");
    return;
  }
  *powerText++ = '\0';
  const MotorDirection direction = directionText[1] == 'F' ? MotorDirection::Forward : MotorDirection::Reverse;

  const bool allWheels = strcmp(line, "ALL") == 0;
  size_t selectedWheel = 0;
  while (selectedWheel < WHEEL_COUNT && strcmp(line, WHEEL_NAMES[selectedWheel]) != 0) ++selectedWheel;
  if (!allWheels && selectedWheel == WHEEL_COUNT) {
    Serial.println("ERROR: Use FL, FR, RL, RR, or ALL.");
    return;
  }

  unsigned int power = 0;
  for (const char* digit = powerText; digit < directionText; ++digit) {
    if (*digit < '0' || *digit > '9') {
      Serial.println("ERROR: Power must be an integer from 0 to 255.");
      return;
    }
    power = 10 * power + (*digit - '0');
    if (power > 255) {
      Serial.println("ERROR: Power must be an integer from 0 to 255.");
      return;
    }
  }
  if (power == 0) {
    finishBenchRun();
    return;
  }

  for (size_t index = 0; index < WHEEL_COUNT; ++index) {
    const auto wheel = static_cast<MotorWheel>(index);
    baselineCounts[index] = getMotorStatus(wheel).encoderCount;
    const uint8_t wheelPower = allWheels || selectedWheel == index ? static_cast<uint8_t>(power) : 0;
    setMotorTarget(wheel, wheelPower, direction);
  }
  runStartedMs = millis();
  benchRunning = true;
}

void serviceBenchRun() {
  if (!benchRunning) return;

  if (millis() - runStartedMs >= RUN_LIMIT_MS) {
    finishBenchRun();
    return;
  }
  for (size_t index = 0; index < WHEEL_COUNT; ++index) {
    const MotorState state = getMotorStatus(static_cast<MotorWheel>(index)).state;
    if (state == MotorState::StartupFault || state == MotorState::StallFault ||
        state == MotorState::CoastFault || state == MotorState::OutputFault || state == MotorState::Unavailable) {
      finishBenchRun();
      return;
    }
  }
}

void finishBenchRun() {
  if (!benchRunning) return;

  MotorStatus results[WHEEL_COUNT];
  for (size_t index = 0; index < WHEEL_COUNT; ++index) {
    results[index] = getMotorStatus(static_cast<MotorWheel>(index));
  }
  for (size_t index = 0; index < WHEEL_COUNT; ++index) {
    setMotorTarget(static_cast<MotorWheel>(index), 0, MotorDirection::Forward);
  }
  benchRunning = false;
  if (getMotorStatus(MotorWheel::FL).state == MotorState::OutputFault) {
    controllerReady = false;
    for (auto& result : results) result.state = MotorState::OutputFault;
  }

  Serial.println("Wheel,Target_cps,Measured_cps,PWM_ticks,Encoder_pulses,Status");
  for (size_t index = 0; index < WHEEL_COUNT; ++index) {
    const auto& result = results[index];
    Serial.printf("%s,%.3f,%.3f,%u,%lu,%s\n", WHEEL_NAMES[index], result.targetCountsPerSecond,
                  result.measuredCountsPerSecond, static_cast<unsigned>(result.pwmTicks),
                  static_cast<unsigned long>(result.encoderCount - baselineCounts[index]), motorStateName(result.state));
  }
}

const char* motorStateName(MotorState state) {
  switch (state) {
    case MotorState::Stopped: return "STOPPED";
    case MotorState::Starting: return "STARTING";
    case MotorState::Running: return "RUNNING";
    case MotorState::Coasting: return "COASTING";
    case MotorState::StartupFault: return "STARTUP_FAULT";
    case MotorState::StallFault: return "STALL_FAULT";
    case MotorState::CoastFault: return "COAST_FAULT";
    case MotorState::OutputFault: return "OUTPUT_FAULT";
    case MotorState::Unavailable: return "UNAVAILABLE";
  }
  return "UNAVAILABLE";
}
