/*
  Lab 7 Part II — Mecanum robot obstacle avoidance with fixed-center sonar
  Xufeng (aFoN) Wang, November 30, 2026
  ESP32-S3 maze driving with side IR steering, forward sonar, and dual OLEDs

  Sensor and servo pins retained from Lab_6_II:
    Servo PWM: GPIO 21
    Ultrasonic TRIG: GPIO 47
    Ultrasonic ECHO: GPIO 45
    Yellow veer LED: GPIO 38
    Sharp IR distance sensors: left GPIO 4, right GPIO 5
    OLED SDA/SCL: GPIO 41/42
    0.91-inch SSD1306: address 0x78
    0.96-inch SH1106: address 0x7A, portrait orientation

  The sonar stays at the 79-degree center in RUN. The 0.96-inch OLED
  displays up to six forward-sonar bars on its 70 cm scale. Side IR uses
  three bands over 4–30 cm.

  Double-tap the ESP-NOW remote to toggle STOP and RUN. The RGB LED is
  steady red in STOP and steady green in RUN. STOP turns off the motors,
  servo pulses, sonar pings, and IR sampling. A remote timeout also stops.
  In RUN, an echo at 40 cm or closer stops the motors and lights the red
  LED while forward ranging continues. Motion resumes after a valid
  reading above 50 cm. A side IR reading
  below 10 cm commands a veer away from the wall until that side reaches
  12 cm. A left veer lights green
  (GPIO 40), and a right veer lights yellow (GPIO 38).
  GPIOs 38–40 are all off when driving straight or in remote STOP.

  HC-SR04 echo duration includes the outgoing and return trips:
    distance_cm = echo_us / (2 * 29.1) = echo_us / 58.2

  If the sensor ECHO output is 5 V, use a voltage divider before GPIO 45.
*/

#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <Adafruit_NeoPixel.h>
#include "MotorControllerPatch.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// Constants

// ---------------------- Pins ----------------------
const int SERVO_PIN = 21;
const int TRIG_PIN = 47;
const int ECHO_PIN = 45;
constexpr uint8_t IR_LEFT_PIN = 4;
constexpr uint8_t IR_RIGHT_PIN = 5;
const int I2C_SDA_PIN = 41;
const int I2C_SCL_PIN = 42;

// Servo settings
const uint32_t SERVO_FREQUENCY_HZ = 50;
const uint32_t SERVO_PERIOD_US = 1000000UL / SERVO_FREQUENCY_HZ;
const uint8_t SERVO_PWM_RESOLUTION = 14;
const uint8_t SERVO_PWM_CHANNEL = 4; // Keep channels 0–3 available to the motors.
const int SERVO_MIN_PULSE_US = 550;
const int SERVO_MAX_PULSE_US = 2400;
const int SERVO_CENTER_DEG = 79;

// Fixed-center sonar timing
const unsigned long SONAR_PING_INTERVAL_MS = 120;
const unsigned long SERVO_SETTLE_MS = 90; // Wait after enabling the centered servo.
const unsigned long ECHO_TIMEOUT_US = 25000;     // Up to about 4.3 m
const float SOUND_ONE_WAY_US_PER_CM = 29.1f;
const float ECHO_US_PER_CM = 2.0f * SOUND_ONE_WAY_US_PER_CM;

// Motor wiring and per-wheel speed calibration.
constexpr uint8_t MOTOR_COUNT = 4;
constexpr uint8_t LUT_POINTS = 8;
constexpr int MAX_MOTOR_POWER = 255;
constexpr uint16_t FORWARD_POWER = 120; // 0–255 speed command
constexpr float MAX_TARGET_CPS = 77.0f;
constexpr float DRIVE_ACCEL_CPS_S = 280.0f;
constexpr float DRIVE_KP = 7.0f;
constexpr float DRIVE_KI = 28.0f;
const MotorHardware ROBOT_MOTORS[MOTOR_COUNT] = {
  // PWM, DIR, encoder, forward level, kick-start duty (10-bit)
  {11, 15, 10, HIGH, 260}, // FL
  {12, 16,  9, HIGH, 250}, // FR
  {13, 17,  3, HIGH, 265}, // RL
  {14, 18,  8, HIGH, 270}  // RR
};
const LutPoint ROBOT_LUTS[MOTOR_COUNT][LUT_POINTS] = {
  {{0.0f, 27}, {7.0f, 120}, {10.0f, 160}, {13.5f, 210}, {19.5f, 280}, {31.0f, 420}, {58.0f, 720}, {85.0f, 1020}}, // FL
  {{0.0f, 20}, {7.5f, 120}, {10.5f, 160}, {14.0f, 210}, {20.0f, 280}, {34.0f, 420}, {59.0f, 720}, {87.0f, 1020}}, // FR
  {{0.0f, 34}, {7.5f, 120}, {11.0f, 160}, {14.5f, 210}, {20.0f, 280}, {34.0f, 420}, {58.0f, 720}, {86.0f, 1020}}, // RL
  {{0.0f, 20}, {7.5f, 120}, {10.0f, 160}, {14.0f, 210}, {19.0f, 280}, {31.0f, 420}, {57.0f, 720}, {84.0f, 1020}}  // RR
};

// LED pins
const int YELLOW_LED_PIN = 38;
const int RED_LED_PIN = 39;
const int GREEN_LED_PIN = 40;
const int RGB_LED_PIN = 48;

const float STOP_DISTANCE_CM = 30.0f;
const float RESUME_DISTANCE_CM = 40.0f;

// Wire format and channel used by ESP32C3_TapRemote_AP_OTA.
constexpr uint8_t WIFI_CHANNEL = 1;
constexpr uint32_t PACKET_MAGIC = 0xAFC3B123;
constexpr uint8_t MSG_PRESS = 1;
constexpr uint8_t MSG_ACK = 2;
constexpr uint8_t MSG_QUERY = 3;
constexpr uint8_t MSG_STATUS = 4;
constexpr uint8_t REMOTE_COLOR_OFF = 0;
constexpr uint8_t REMOTE_COLOR_GREEN = 2;
constexpr uint32_t REMOTE_TIMEOUT_MS = 3500; // Handset polls every 1000 ms
constexpr uint8_t RADIO_QUEUE_LENGTH = 10;
const uint8_t BROADCAST_MAC[ESP_NOW_ETH_ALEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

struct __attribute__((packed)) RadioPacket {
  uint32_t magic;
  uint32_t remoteSession;
  uint32_t sequence;
  uint8_t type;
  uint8_t color;
};
static_assert(sizeof(RadioPacket) == 14, "RadioPacket size mismatch");

struct ReceivedPacket {
  RadioPacket packet;
  uint8_t sourceMac[ESP_NOW_ETH_ALEN];
  uint32_t receivedAtMs;
};

// Sonar display geometry
const int SONAR_DISPLAY_WIDTH = 64;
const int SONAR_CAR_TOP_Y = 54;
const float RADAR_CENTER_X = 31.5f;
const int RADAR_CENTER_Y = 58;
const float RADAR_X_SCALE = 0.94f;
const float RADAR_SECTOR_HALF_WIDTH_DEG = 6.7f;
const float RADAR_BAND_RADII_PX[] = {15.5f, 19.2f, 22.9f, 26.6f, 30.3f, 34.0f};
const float RADAR_BAND_HALF_THICKNESS_PX = 1.12f;
const uint8_t RADAR_BAND_COUNT = sizeof(RADAR_BAND_RADII_PX) / sizeof(RADAR_BAND_RADII_PX[0]);
const float RADAR_RANGE_CM = 70.0f;
constexpr float IR_VEER_ENGAGE_CM = 16.0f;
constexpr float IR_VEER_RELEASE_CM = 17.0f;
constexpr int IR_VEER_OFFSET = 8;
constexpr float IR_MIN_DISTANCE_CM = 4.0f;
constexpr float IR_MAX_DISTANCE_CM = 30.0f;
constexpr unsigned long IR_SAMPLE_INTERVAL_MS = 1;

// Hardware objects and state

bool servoReady = false;
unsigned long nextSonarPingMs = 0;

U8G2_SSD1306_128X32_UNIVISION_F_HW_I2C oledStatus(
  U8G2_R2,
  U8X8_PIN_NONE
);
U8G2_SH1106_128X64_NONAME_F_HW_I2C oledScan(
  U8G2_R1, // portrait orientation; logical canvas is 64 x 128
  U8X8_PIN_NONE
);

Adafruit_NeoPixel rgbLED(1, RGB_LED_PIN, NEO_GRB + NEO_KHZ800);

bool runRequested = false;
bool motorsRunning = false;
int driveOffset = 0;
bool motorsReady = false;
bool sonarBlocked = false;

QueueHandle_t radioQueue = nullptr;
bool haveRemote = false;
uint8_t remoteMac[ESP_NOW_ETH_ALEN];
uint32_t remoteSession = 0;
uint32_t lastPressSequence = 0;
uint32_t lastRemotePacketMs = 0;

struct LowPassFilter {
  const float cutoffHz;
  float output = 0.0f;
  unsigned long lastUs = 0;
  bool initialized = false;

  explicit LowPassFilter(float cutoffHz) : cutoffHz(cutoffHz) {}

  float LPF(float input) {
    unsigned long now = micros();

    // Start at the first reading to avoid a transient from zero.
    if (!initialized) {
      output = input;
      lastUs = now;
      initialized = true;
      return output;
    }

    float dt = (now - lastUs) * 1e-6f;
    lastUs = now;
    if (dt <= 0.0f) return output;

    // First-order RC filter. Each instance keeps its own reading and timing.
    float rc = 1.0f / (2.0f * PI * cutoffHz);
    float alpha = dt / (rc + dt);
    output += alpha * (input - output);
    return output;
  }
};

LowPassFilter irLeftLPF(200.0f);
LowPassFilter irRightLPF(200.0f);

float leftDistanceCm = NAN;
float rightDistanceCm = NAN;
bool leftWallClose = false;
bool rightWallClose = false;
unsigned long lastIrSampleMs = 0;

void setup() {
  Serial.begin(115200);

  analogReadResolution(10);
  analogSetPinAttenuation(IR_LEFT_PIN, ADC_11db);
  analogSetPinAttenuation(IR_RIGHT_PIN, ADC_11db);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
  servoReady = ledcAttachChannel(SERVO_PIN, SERVO_FREQUENCY_HZ, SERVO_PWM_RESOLUTION, SERVO_PWM_CHANNEL);
  if (servoReady) holdServoAtCenter();
  else Serial.println("ERROR: Servo PWM attach failed on GPIO 21");

  motorsReady = initDriveMotors();
  if (!motorsReady) Serial.println("MotorController initialization failed.");
  pinMode(YELLOW_LED_PIN, OUTPUT);
  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(GREEN_LED_PIN, OUTPUT);
  rgbLED.begin();
  rgbLED.setBrightness(50);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000);
  oledStatus.setI2CAddress(0x78);
  oledStatus.begin();
  oledStatus.setPowerSave(0);
  oledScan.setI2CAddress(0x7A);
  oledScan.begin();
  oledScan.setPowerSave(0);
  setRunMode(false);

  Serial.println(SERVO_CENTER_DEG);
  if (initEspNow()) {
    Serial.println("ESP-NOW ready on channel 1. Double-tap to start or stop.");
  }
}

void loop() {
  serviceEspNow();
  if (!runRequested) return;

  updateMotors();
  const unsigned long now = millis();
  if (now - lastIrSampleMs >= IR_SAMPLE_INTERVAL_MS) {
    lastIrSampleMs = now;
    readIrSensors();
    static unsigned long lastIrOnlyDisplayMs = 0;
    if (!servoReady && now - lastIrOnlyDisplayMs >= SONAR_PING_INTERVAL_MS) {
      lastIrOnlyDisplayMs = now;
      updateScanOLED(false, -1.0f);
    }
  }
  if (servoReady) serviceSonar();
  serviceEspNow();

  serviceDrive(false);
  updateMotors();
}

float distanceMeasure(float IRVoltage) {
  // Zero voltage has no finite distance. The OLED shows a dash for NaN.
  if (IRVoltage <= 0.0f) return NAN;
  return 12.806 * pow(IRVoltage, -1.12);
}

bool wallClose(float distanceCm, bool wasClose) {
  const float threshold = wasClose ? IR_VEER_RELEASE_CM : IR_VEER_ENGAGE_CM;
  return isfinite(distanceCm) && distanceCm < threshold;
}

void readIrSensors() {
  const float leftVoltage = analogReadMilliVolts(IR_LEFT_PIN) / 1000.0f;
  const float rightVoltage = analogReadMilliVolts(IR_RIGHT_PIN) / 1000.0f;
  leftDistanceCm = distanceMeasure(irLeftLPF.LPF(leftVoltage));
  rightDistanceCm = distanceMeasure(irRightLPF.LPF(rightVoltage));
  leftWallClose = wallClose(leftDistanceCm, leftWallClose);
  rightWallClose = wallClose(rightDistanceCm, rightWallClose);
}

// ---------------------- STOP and RUN modes ----------------------
void Red_LED(bool on) {
  digitalWrite(RED_LED_PIN, on ? HIGH : LOW);
}

void Green_LED(bool on) {
  digitalWrite(GREEN_LED_PIN, on ? HIGH : LOW);
}

void setRunMode(bool enabled) {
  runRequested = enabled;
  if (!enabled) {
    stopMotors();
    if (servoReady) ledcWrite(SERVO_PIN, 0);
  } else {
    irLeftLPF.initialized = false;
    irRightLPF.initialized = false;
    leftWallClose = false;
    rightWallClose = false;
    lastIrSampleMs = millis();
    readIrSensors();
    if (servoReady) {
      holdServoAtCenter();
      nextSonarPingMs = millis() + SERVO_SETTLE_MS;
    }
  }

  rgbLED.setPixelColor(0, enabled ? rgbLED.Color(0, 255, 0) : rgbLED.Color(255, 0, 0));
  rgbLED.show();
  updateDriveIndicators();
  updateStatusOLED();
  updateScanOLED(false, -1.0f);
}

// ---------------------- Fixed-center sonar ----------------------
void serviceSonar() {
  const unsigned long nowMs = millis();
  if ((long)(nowMs - nextSonarPingMs) < 0) return;
  nextSonarPingMs = nowMs + SONAR_PING_INTERVAL_MS;

  unsigned long echoUs = 0;
  float distanceCm = -1.0f;
  const bool echoValid = measureDistance(echoUs, distanceCm);
  const bool wasBlocked = sonarBlocked;
  if (echoValid) {
    if (distanceCm <= STOP_DISTANCE_CM) sonarBlocked = true;
    else if (distanceCm > RESUME_DISTANCE_CM) sonarBlocked = false;
  }

  serviceDrive(sonarBlocked != wasBlocked);
  updateScanOLED(echoValid, distanceCm);
  reportSonarMeasurement(echoValid, echoUs, distanceCm);
}

void holdServoAtCenter() {
  const uint32_t pulseUs = map(SERVO_CENTER_DEG, 0, 180, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
  const uint32_t duty = (pulseUs * (1UL << SERVO_PWM_RESOLUTION) + SERVO_PERIOD_US / 2) / SERVO_PERIOD_US;
  ledcWrite(SERVO_PIN, duty);
}

// ---------------------- Ultrasonic measurement ----------------------
bool measureDistance(unsigned long& echoDurationUs, float& distanceCm) {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  echoDurationUs = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (echoDurationUs == 0) {
    distanceCm = -1.0f;
    return false;
  }

  distanceCm = echoDurationUs / ECHO_US_PER_CM;
  return true;
}

void reportSonarMeasurement(bool echoValid, unsigned long echoUs, float distanceCm) {
  Serial.print("Distance_cm:");
  if (echoValid) Serial.print(distanceCm, 1);
  else Serial.print(-1.0f, 1);
  Serial.print("\tEcho_us:");
  Serial.print(echoValid ? echoUs : 0);
  Serial.print("\tServo_deg:");
  Serial.print(SERVO_CENTER_DEG);
  Serial.print("\tDrive:");
  Serial.println(motorsRunning ? "RUN" : "STOP");
}

// ---------------------- Closed-loop wheel speed control ----------------------
bool initDriveMotors() {
  // Keep all drivers off even if initialization stops at the first failed wheel.
  for (const MotorHardware& motor : ROBOT_MOTORS) {
    pinMode(motor.pwmPin, OUTPUT);
    digitalWrite(motor.pwmPin, LOW);
  }

  MotorSetup config;
  config.pwmFreqHz = 490;
  config.pwmResBits = 10;
  config.maxPower = MAX_MOTOR_POWER;
  config.maxTargetCps = MAX_TARGET_CPS;
  config.accelLimitCpsPerSec = DRIVE_ACCEL_CPS_S;
  config.encoderSlotsPerRev = 20;
  config.kp = DRIVE_KP;
  config.ki = DRIVE_KI;
  if (!initMotors(ROBOT_MOTORS, MOTOR_COUNT, config)) return false;

  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    gMotors.setMotorLut(i, ROBOT_LUTS[i], LUT_POINTS);
  }
  gMotors.loadCalibrationFromNvs();
  // Use the same speed scale for every wheel with either calibration source.
  gMotors.setMaxTargetCps(MAX_TARGET_CPS);
  return true;
}

// Steer by commanding different power on the left and right sides.
// Offset -100 is full left, +100 is full right, and 0 is straight.
void Veer(MotorDir direction, int offset, int power) {
  const int steering = constrain(offset, -100, 100);
  const int speed = constrain(power, 0, MAX_MOTOR_POWER);
  const int longitudinal = direction == MotorDir::Forward ? 100 : -100;

  // Scale both sides together so the faster side stays at the requested power.
  const int scale = 100 + abs(steering);
  const int leftPower = speed * (longitudinal + steering) / scale;
  const int rightPower = speed * (longitudinal - steering) / scale;
  setMotorSigned(0, leftPower);  // FL
  setMotorSigned(1, rightPower); // FR
  setMotorSigned(2, leftPower);  // RL
  setMotorSigned(3, rightPower); // RR
  motorsRunning = speed > 0;
  driveOffset = steering;
}

void stopMotors() {
  stopAllMotors();
  motorsRunning = false;
  driveOffset = 0;
}

void updateDriveIndicators() {
  Red_LED(runRequested && sonarBlocked);
  Green_LED(motorsRunning && driveOffset < 0);
  digitalWrite(YELLOW_LED_PIN, motorsRunning && driveOffset > 0 ? HIGH : LOW);
}

void serviceDrive(bool sonarBlockChanged) {
  // An ultrasonic stop takes priority over any side-wall steering command.
  if (!runRequested || !servoReady || !motorsReady || sonarBlocked) {
    if (motorsRunning) stopMotors();
    else if (!sonarBlockChanged) return;
  } else {
    int offset = 0;
    // With both walls close, steer away from the nearer wall. An exact tie goes straight.
    if (leftWallClose && (!rightWallClose || leftDistanceCm < rightDistanceCm)) {
      offset = IR_VEER_OFFSET;
    } else if (rightWallClose && (!leftWallClose || rightDistanceCm < leftDistanceCm)) {
      offset = -IR_VEER_OFFSET;
    }
    if (motorsRunning && offset == driveOffset) return;
    Veer(MotorDir::Forward, offset, FORWARD_POWER);
  }

  updateDriveIndicators();
  updateStatusOLED();
}

// ---------------------- ESP-NOW tap remote ----------------------
void onEspNowReceive(const esp_now_recv_info_t* info, const uint8_t* data, int length) {
  if (!info || !info->src_addr || !data || length != sizeof(RadioPacket)) return;

  ReceivedPacket received;
  memcpy(&received.packet, data, sizeof(received.packet));
  if (received.packet.magic != PACKET_MAGIC ||
      (received.packet.type != MSG_PRESS && received.packet.type != MSG_QUERY)) return;

  memcpy(received.sourceMac, info->src_addr, sizeof(received.sourceMac));
  received.receivedAtMs = millis();
  // The Wi-Fi callback only queues packets. The main loop owns the motors.
  xQueueSend(radioQueue, &received, 0);
}

bool initEspNow() {
  if (!WiFi.mode(WIFI_STA) || esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK ||
      esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW radio initialization failed.");
    return false;
  }

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST_MAC, sizeof(BROADCAST_MAC));
  peer.channel = WIFI_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  radioQueue = xQueueCreate(RADIO_QUEUE_LENGTH, sizeof(ReceivedPacket));
  if (!radioQueue || esp_now_add_peer(&peer) != ESP_OK ||
      esp_now_register_recv_cb(onEspNowReceive) != ESP_OK) {
    Serial.println("ESP-NOW receiver setup failed.");
    esp_now_deinit();
    if (radioQueue) vQueueDelete(radioQueue);
    radioQueue = nullptr;
    return false;
  }
  return true;
}

void sendRemoteReply(uint8_t type, const RadioPacket& request) {
  const RadioPacket reply = {
    PACKET_MAGIC, request.remoteSession, request.sequence, type,
    runRequested ? REMOTE_COLOR_GREEN : REMOTE_COLOR_OFF
  };
  esp_now_send(BROADCAST_MAC, reinterpret_cast<const uint8_t*>(&reply), sizeof(reply));
}

void stopIfRemoteTimedOut() {
  if (runRequested && millis() - lastRemotePacketMs >= REMOTE_TIMEOUT_MS) {
    setRunMode(false);
    Serial.println("ESP-NOW remote timed out. Drive stopped.");
  }
}

void serviceEspNow() {
  stopIfRemoteTimedOut();
  if (!radioQueue) return;

  ReceivedPacket received;
  for (uint8_t i = 0; i < RADIO_QUEUE_LENGTH && xQueueReceive(radioQueue, &received, 0) == pdTRUE; ++i) {
    if (millis() - received.receivedAtMs >= REMOTE_TIMEOUT_MS) continue;

    const RadioPacket& packet = received.packet;
    const bool currentRemote = haveRemote && packet.remoteSession == remoteSession &&
                               memcmp(remoteMac, received.sourceMac, sizeof(remoteMac)) == 0;
    if (currentRemote) lastRemotePacketMs = received.receivedAtMs;

    if (packet.type == MSG_QUERY) {
      sendRemoteReply(MSG_STATUS, packet);
      continue;
    }
    if (runRequested && !currentRemote) continue;

    if (!currentRemote || packet.sequence > lastPressSequence) {
      haveRemote = true;
      memcpy(remoteMac, received.sourceMac, sizeof(remoteMac));
      remoteSession = packet.remoteSession;
      lastPressSequence = packet.sequence;
      lastRemotePacketMs = received.receivedAtMs;
      setRunMode(!runRequested);
    }
    // A retry gets another acknowledgment without toggling drive again.
    sendRemoteReply(MSG_ACK, packet);
  }
}

// ---------------------- 0.91-inch OLED: drive command ----------------------
void drawDriveArrow(int offset) {
  // Outline of the forward arrow, rotated around the center for a veer.
  const int8_t x[] = {0, 10, 4, 4, -4, -4, -10};
  const int8_t y[] = {-12, 0, 0, 12, 12, 0, 0};
  for (int i = 0; i < 7; ++i) {
    const int next = (i + 1) % 7;
    if (offset == 0) {
      oledStatus.drawLine(104 + x[i], 15 + y[i], 104 + x[next], 15 + y[next]);
    } else {
      const int sign = offset > 0 ? 1 : -1;
      oledStatus.drawLine(104 - sign * y[i], 15 + sign * x[i],
                          104 - sign * y[next], 15 + sign * x[next]);
    }
  }
}

void updateStatusOLED() {
  oledStatus.clearBuffer();
  oledStatus.setFont(u8g2_font_5x8_tr);
  oledStatus.drawStr(0, 8, motorsRunning ? "Direction: Forward" : "Direction: Stop");
  oledStatus.setCursor(0, 19);
  oledStatus.print("Power: ");
  oledStatus.print(motorsRunning ? FORWARD_POWER : 0);

  if (motorsRunning) {
    oledStatus.setCursor(0, 30);
    oledStatus.print(driveOffset > 0 ? "Veer right +" :
                     driveOffset < 0 ? "Veer left " : "Straight ");
    oledStatus.print(driveOffset);
    drawDriveArrow(driveOffset);
  } else {
    const char* reason = !runRequested ? "Remote stop" :
                         sonarBlocked ? "Sonar blocked" : "Drive unavailable";
    oledStatus.drawStr(0, 30, reason);
    oledStatus.setFont(u8g2_font_7x13B_tr);
    oledStatus.drawStr(94, 20, "STOP");
  }
  oledStatus.sendBuffer();
}

// ---------------------- 0.96-inch OLED: top-down sonar display ----------------------
void drawDistanceBars(float distanceCm) {
  const float range = constrain(distanceCm, 0.0f, RADAR_RANGE_CM);
  const int bandCount = (int)ceilf(range * RADAR_BAND_COUNT / RADAR_RANGE_CM);
  const float rightSlope = RADAR_X_SCALE * tanf(radians(RADAR_SECTOR_HALF_WIDTH_DEG));
  const float leftSlope = -rightSlope;

  for (int band = 0; band < bandCount; ++band) {
    const float radius = RADAR_BAND_RADII_PX[band];
    const float inner = radius - RADAR_BAND_HALF_THICKNESS_PX;
    const float outer = radius + RADAR_BAND_HALF_THICKNESS_PX;
    const float innerSquared = inner * inner;
    const float outerSquared = outer * outer;

    for (int y = RADAR_CENTER_Y - (int)outer; y < SONAR_CAR_TOP_Y; ++y) {
      const int dy = RADAR_CENTER_Y - y;
      const int left = max(0, (int)ceilf(RADAR_CENTER_X + dy * leftSlope));
      const int right = min(SONAR_DISPLAY_WIDTH - 1, (int)floorf(RADAR_CENTER_X + dy * rightSlope));
      for (int x = left; x <= right; ++x) {
        const float dx = (x - RADAR_CENTER_X) / RADAR_X_SCALE;
        const float distanceSquared = dx * dx + dy * dy;
        if (distanceSquared >= innerSquared && distanceSquared <= outerSquared) {
          oledScan.drawPixel(x, y);
        }
      }
    }
  }
}

// Top-down car artwork from the approved 64 x 128 OLED preview.
const int SONAR_CAR_HEIGHT = 60;
const uint8_t SONAR_CAR_ARTWORK[] PROGMEM = {
  0x00, 0x00, 0x00, 0xE0, 0x07, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0xFC, 0x3F, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x80, 0x03, 0xC0, 0x01, 0x00, 0x00,
  0x00, 0x00, 0x60, 0x00, 0x00, 0x06, 0x00, 0x00,
  0x00, 0x00, 0x10, 0x06, 0x60, 0x08, 0x00, 0x00,
  0x00, 0x00, 0x90, 0x07, 0xE0, 0x09, 0x00, 0x00,
  0x00, 0x00, 0xC8, 0x03, 0xC0, 0x13, 0x00, 0x00,
  0x00, 0x00, 0xC8, 0x03, 0xC0, 0x13, 0x00, 0x00,
  0x00, 0x00, 0xE4, 0x00, 0x00, 0x27, 0x00, 0x00,
  0x00, 0x00, 0x04, 0x00, 0x00, 0x20, 0x00, 0x00,
  0x00, 0x00, 0x04, 0x00, 0x00, 0x20, 0x00, 0x00,
  0x00, 0x00, 0x07, 0x00, 0x00, 0xE0, 0x01, 0x00,
  0x00, 0x80, 0x47, 0x00, 0x00, 0xE2, 0x03, 0x00,
  0x00, 0x80, 0x47, 0x00, 0x00, 0xC2, 0x03, 0x00,
  0x00, 0x80, 0x23, 0x00, 0x00, 0xC4, 0x03, 0x00,
  0x00, 0x80, 0x23, 0x00, 0x00, 0xC4, 0x03, 0x00,
  0x00, 0x80, 0x23, 0xF0, 0x0F, 0xC4, 0x03, 0x00,
  0x00, 0x80, 0x23, 0x7C, 0x3F, 0xC4, 0x03, 0x00,
  0x00, 0x80, 0x23, 0x9E, 0x7F, 0xC4, 0x03, 0x00,
  0x00, 0x80, 0x23, 0xEF, 0xFF, 0xC4, 0x03, 0x00,
  0x00, 0x00, 0x83, 0xF3, 0xFF, 0xC1, 0x01, 0x00,
  0x00, 0x00, 0x82, 0xFD, 0xFF, 0x41, 0x00, 0x00,
  0x00, 0x00, 0x02, 0xFF, 0xFF, 0x40, 0x00, 0x00,
  0x00, 0x00, 0x07, 0xFF, 0xFF, 0xE0, 0x00, 0x00,
  0x00, 0x00, 0x02, 0xFE, 0x7F, 0x40, 0x00, 0x00,
  0x00, 0x00, 0x42, 0xFE, 0x7F, 0x42, 0x00, 0x00,
  0x00, 0x00, 0xA2, 0x00, 0x00, 0x45, 0x00, 0x00,
  0x00, 0x00, 0xA2, 0x00, 0x00, 0x45, 0x00, 0x00,
  0x00, 0x00, 0x22, 0xF1, 0x8F, 0x44, 0x00, 0x00,
  0x00, 0x00, 0x22, 0x11, 0x88, 0x44, 0x00, 0x00,
  0x00, 0x00, 0x22, 0x11, 0x88, 0x44, 0x00, 0x00,
  0x00, 0x00, 0x22, 0x11, 0x88, 0x44, 0x00, 0x00,
  0x00, 0x00, 0x22, 0x11, 0x88, 0x44, 0x00, 0x00,
  0x00, 0x00, 0x22, 0x11, 0x88, 0x44, 0x00, 0x00,
  0x00, 0x00, 0x22, 0x11, 0x88, 0x44, 0x00, 0x00,
  0x00, 0x00, 0x22, 0x11, 0x88, 0x44, 0x00, 0x00,
  0x00, 0x00, 0x22, 0x11, 0x88, 0x44, 0x00, 0x00,
  0x00, 0x00, 0x22, 0x11, 0x88, 0x44, 0x00, 0x00,
  0x00, 0x00, 0x22, 0x11, 0x88, 0x44, 0x00, 0x00,
  0x00, 0x00, 0x22, 0x11, 0x88, 0x44, 0x00, 0x00,
  0x00, 0x00, 0x22, 0x11, 0x88, 0x44, 0x00, 0x00,
  0x00, 0x00, 0x22, 0x11, 0x88, 0x44, 0x00, 0x00,
  0x00, 0x00, 0x22, 0xF1, 0x8F, 0x44, 0x00, 0x00,
  0x00, 0x00, 0x22, 0x01, 0x80, 0x44, 0x00, 0x00,
  0x00, 0x00, 0xA2, 0x00, 0x00, 0x45, 0x00, 0x00,
  0x00, 0x00, 0xA3, 0x00, 0x00, 0xC5, 0x01, 0x00,
  0x00, 0x80, 0x43, 0xFE, 0x7F, 0xC2, 0x03, 0x00,
  0x00, 0x80, 0x43, 0xFF, 0xFF, 0xC2, 0x03, 0x00,
  0x00, 0x80, 0x03, 0xFF, 0xFF, 0xC1, 0x03, 0x00,
  0x00, 0x80, 0x83, 0xFF, 0xFF, 0xE1, 0x03, 0x00,
  0x00, 0x80, 0xC7, 0xFF, 0xFF, 0xE3, 0x03, 0x00,
  0x00, 0x80, 0xC7, 0xFF, 0xFF, 0xE1, 0x03, 0x00,
  0x00, 0x80, 0x87, 0xFF, 0xFF, 0xE1, 0x03, 0x00,
  0x00, 0x80, 0x07, 0x00, 0x00, 0xE0, 0x03, 0x00,
  0x00, 0x00, 0x6B, 0x00, 0x00, 0xD6, 0x01, 0x00,
  0x00, 0x00, 0x88, 0x01, 0x80, 0x09, 0x00, 0x00,
  0x00, 0x00, 0x10, 0xE0, 0x07, 0x08, 0x00, 0x00,
  0x00, 0x00, 0x20, 0x00, 0x00, 0x04, 0x00, 0x00,
  0x00, 0x00, 0xC0, 0x00, 0x00, 0x03, 0x00, 0x00,
  0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00,
};

void drawIrSide(bool isLeft, float distanceCm) {
  char reading[8];
  const char side = isLeft ? 'L' : 'R';
  if (!isfinite(distanceCm)) {
    snprintf(reading, sizeof(reading), "%c:--", side);
  } else if (distanceCm > IR_MAX_DISTANCE_CM) {
    snprintf(reading, sizeof(reading), "%c:>30", side);
  } else if (distanceCm < IR_MIN_DISTANCE_CM) {
    snprintf(reading, sizeof(reading), "%c:<4", side);
  } else {
    snprintf(reading, sizeof(reading), "%c:%ldCM", side, lroundf(distanceCm));
  }
  const int labelX = isLeft ? 1 : SONAR_DISPLAY_WIDTH - 1 - oledScan.getStrWidth(reading);
  oledScan.drawStr(labelX, 125, reading);

  if (!isfinite(distanceCm) || distanceCm > IR_MAX_DISTANCE_CM) return;
  constexpr int bandCount = 3;
  const float fraction = (distanceCm - IR_MIN_DISTANCE_CM) / (IR_MAX_DISTANCE_CM - IR_MIN_DISTANCE_CM);
  const int visibleBands = constrain((int)ceilf(fraction * bandCount), 1, bandCount);
  for (int band = 0; band < visibleBands; ++band) {
    const int radius = 9 + 4 * band;
    const int inner = radius - 1;
    const int yExtent = (radius + 1) / 2;
    for (int dy = -yExtent; dy <= yExtent; ++dy) {
      for (int dx = inner - 2; dx <= radius; ++dx) {
        const int radiusSquared = dx * dx + dy * dy;
        if (radiusSquared < inner * inner || radiusSquared > radius * radius) continue;
        const int x = 20 - dx;
        oledScan.drawPixel(isLeft ? x : SONAR_DISPLAY_WIDTH - 1 - x, 89 + dy);
      }
    }
  }
}

void updateScanOLED(bool echoValid, float distanceCm) {
  oledScan.clearBuffer();
  oledScan.setFont(u8g2_font_4x6_tr);
  oledScan.setFontMode(1);
  oledScan.setBitmapMode(1);
  oledScan.setDrawColor(1);

  oledScan.drawRBox(40, 4, 22, 11, 3);
  oledScan.setDrawColor(0);
  oledScan.drawStr(runRequested ? 45 : 43, 12, runRequested ? "RUN" : "STOP");
  oledScan.setDrawColor(1);

  if (runRequested) {
    char distanceLabel[12];
    if (echoValid) {
      snprintf(distanceLabel, sizeof(distanceLabel), "%ld CM", lroundf(distanceCm));
    } else {
      strcpy(distanceLabel, "NO ECHO");
    }
    oledScan.drawStr(2, 12, distanceLabel);

    drawIrSide(true, leftDistanceCm);
    drawIrSide(false, rightDistanceCm);

    drawDistanceBars(echoValid ? distanceCm : RADAR_RANGE_CM);
  }

  oledScan.drawXBMP(0, SONAR_CAR_TOP_Y, SONAR_DISPLAY_WIDTH, SONAR_CAR_HEIGHT, SONAR_CAR_ARTWORK);
  oledScan.sendBuffer();
}
