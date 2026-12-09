/*
  Lab 7 Part II — Independent Wheel-Speed PI Telemetry

  Join Wi-Fi Lab7-Telemetry (password lab7drive) and open http://192.168.4.1.
  Both modes command 45.29 counts/s at each wheel for 10 seconds.
    1. Straight Speed PI: Loaded feedforward, 320 counts/s².
    2. Baseline Speed PI: Unloaded feedforward, 220 counts/s².
*/

#include <Arduino.h>
#include "MotorControllerPatch.h"
#include <WiFi.h>
#include <atomic>
#include <esp_http_server.h>
#include <esp_timer.h>
#include <math.h>
#include <string.h>

// Motor wiring and per-wheel feedforward calibration with equal speed commands
constexpr uint8_t  MOTOR_COUNT     = 4;
constexpr uint8_t  LUT_POINTS      = 8;
constexpr int      MAX_MOTOR_POWER = 255;
constexpr uint16_t FORWARD_POWER   = 150; // 45.29 cps
constexpr float    MAX_TARGET_CPS  = 77.0f;

// Breakaway-matched kick-start duties from floor p1 measurements (FL, FR, RL, RR)
const MotorHardware ROBOT_MOTORS[MOTOR_COUNT] = {
  // PWM, DIR, encoder, forward level, kick-start duty (10-bit)
  {11, 15, 10, HIGH, 260}, // FL
  {12, 16,  9, HIGH, 250}, // FR
  {13, 17,  3, HIGH, 265}, // RL
  {14, 18,  8, HIGH, 270}  // RR
};

// Unloaded bench calibration LUTs
const LutPoint UNLOADED_LUTS[MOTOR_COUNT][LUT_POINTS] = {
  {{0.0f, 27}, {7.0f, 120}, {10.0f, 160}, {13.5f, 210}, {19.5f, 280}, {31.0f, 420}, {58.0f, 720}, {85.0f, 1020}}, // FL
  {{0.0f, 20}, {7.5f, 120}, {10.5f, 160}, {14.0f, 210}, {20.0f, 280}, {34.0f, 420}, {59.0f, 720}, {87.0f, 1020}}, // FR
  {{0.0f, 34}, {7.5f, 120}, {11.0f, 160}, {14.5f, 210}, {20.0f, 280}, {34.0f, 420}, {58.0f, 720}, {86.0f, 1020}}, // RL
  {{0.0f, 20}, {7.5f, 120}, {10.0f, 160}, {14.0f, 210}, {19.0f, 280}, {31.0f, 420}, {57.0f, 720}, {84.0f, 1020}}  // RR
};

// Measured floor rolling load at 45.29 cps ({620, 602, 626, 658} - {579, 556, 561, 585})
// Scaled smoothly across 0..77 cps via Coulomb (65%) + viscous (35% * cps / 45.294) model
constexpr float LOADED_FF_OFFSET_AT_45[MOTOR_COUNT] = {41.0f, 46.0f, 65.0f, 73.0f};

constexpr float PATCH_KP = 7.0f;
constexpr float PATCH_KI = 28.0f;

constexpr unsigned long RUN_DURATION_MS      = 10000;
constexpr unsigned long SAMPLE_INTERVAL_MS   = 20;
constexpr unsigned long SPEED_AVERAGE_MS     = 1000;
constexpr unsigned long SETTLING_HOLD_MS     = 200;
constexpr float         BASELINE_SPEED_TOLERANCE = 0.08f;
// Tightest 0.01%-step band held by all four wheels during the last 5 s of the floor run.
constexpr float         STRAIGHT_SPEED_TOLERANCE = 0.0043f;
constexpr unsigned int  BASELINE_ACCEL_CPS_S = 220;
constexpr unsigned int  FAST_ACCEL_CPS_S     = 280;
constexpr size_t        MAX_SAMPLES          = RUN_DURATION_MS / SAMPLE_INTERVAL_MS + 10;

constexpr char WIFI_NAME[]     = "Lab7-Telemetry";
constexpr char WIFI_PASSWORD[] = "lab7drive";

const char* const WHEEL_NAMES[MOTOR_COUNT] = {"FL", "FR", "RL", "RR"};

enum class TestProfile : uint8_t {
  StraightLoaded = 0,
  BaselineUnload = 2
};

struct WheelSample {
  float         targetCps;
  float         rampedTargetCps;
  float         measuredCps;
  uint16_t      outputDuty;
  uint32_t      encoderPulses;
  WheelRunState runState;
  float         ffDuty;
  float         piDuty;
  uint16_t      kickDuty;
  uint8_t       speedIntervals;
  uint32_t      slotCalUpdates;
  uint16_t      commandedPower;
  float         integralDuty;
};

struct RunSample {
  unsigned long elapsedMs;
  WheelSample   wheels[MOTOR_COUNT];
  float         mean1sCps[MOTOR_COUNT];
  bool          withinBand;
};

RunSample samples[MAX_SAMPLES];
size_t        sampleCount      = 0;
int64_t       runStartedUs     = 0;
unsigned long settledAtMs      = 0;
unsigned long heldToEndAtMs    = 0;
unsigned int  runAccelCpsS     = FAST_ACCEL_CPS_S;
TestProfile   requestedProfile = TestProfile::StraightLoaded;
TestProfile   runProfile       = TestProfile::StraightLoaded;
uint32_t      encoderBaseline[MOTOR_COUNT];

std::atomic<bool> saveNvsPending{false};
std::atomic<int>  lastNvsSaveCode{0}; // 0=none, 1=saved, -1=error

enum class RunState { Idle, StartPending, Running, StopPending, Ready, Error };
std::atomic<RunState> runState{RunState::Idle};

void applyFloorLutProfile(TestProfile profile) {
  const float maxD = static_cast<float>(gMotors.getMaxDuty());
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    LutPoint lut[LUT_POINTS];
    for (uint8_t p = 0; p < LUT_POINTS; ++p) {
      lut[p] = UNLOADED_LUTS[i][p];
      if (profile != TestProfile::BaselineUnload && lut[p].cps > 0.1f) {
        // 65% Coulomb rolling resistance + 35% speed-proportional roller drag
        const float scale  = 0.65f + 0.35f * (lut[p].cps / 45.2941f);
        const float offset = LOADED_FF_OFFSET_AT_45[i] * scale;
        lut[p].duty        = fminf(maxD, lut[p].duty + offset);
      }
    }
    gMotors.setMotorLut(i, lut, LUT_POINTS);
  }
}

bool initDriveMotors() {
  for (const MotorHardware& motor : ROBOT_MOTORS) {
    pinMode(motor.pwmPin, OUTPUT);
    digitalWrite(motor.pwmPin, LOW);
  }

  MotorSetup config;
  config.pwmFreqHz          = 490;
  config.pwmResBits         = 10;
  config.maxPower           = MAX_MOTOR_POWER;
  config.maxTargetCps       = MAX_TARGET_CPS;
  config.encoderSlotsPerRev = 20;
  config.kp                 = PATCH_KP;
  config.ki                 = PATCH_KI;
  if (!initMotors(ROBOT_MOTORS, MOTOR_COUNT, config)) return false;

  applyFloorLutProfile(TestProfile::StraightLoaded);
  gMotors.setGains(PATCH_KP, PATCH_KI);
  gMotors.setMaxTargetCps(MAX_TARGET_CPS);
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    gMotors.setKickStartDuty(i, ROBOT_MOTORS[i].kickStartDuty);
  }
  return true;
}

float speedTolerance(TestProfile profile) {
  return profile == TestProfile::BaselineUnload ? BASELINE_SPEED_TOLERANCE : STRAIGHT_SPEED_TOLERANCE;
}

void updateSpeedLock(size_t row, unsigned long& inBandSinceMs) {
  RunSample& sample = samples[row];
  sample.withinBand = false;
  if (sample.elapsedMs < SPEED_AVERAGE_MS) return;

  // Time-weighted average of the latest second, including a partial
  // sample interval at the start of the window when needed.
  const unsigned long cutoffMs = sample.elapsedMs - SPEED_AVERAGE_MS;
  float area[MOTOR_COUNT] = {};
  for (size_t i = row; i > 0 && samples[i].elapsedMs > cutoffMs; --i) {
    const RunSample& left  = samples[i - 1];
    const RunSample& right = samples[i];
    if (right.elapsedMs <= left.elapsedMs) continue;
    const unsigned long startMs = max(cutoffMs, left.elapsedMs);
    const float fraction = static_cast<float>(startMs - left.elapsedMs) /
                           static_cast<float>(right.elapsedMs - left.elapsedMs);
    for (uint8_t wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
      const float end   = right.wheels[wheel].measuredCps;
      const float begin = left.wheels[wheel].measuredCps;
      const float start = begin + fraction * (end - begin);
      area[wheel] += (start + end) * 0.5f * static_cast<float>(right.elapsedMs - startMs);
    }
  }

  const float tolerance = speedTolerance(runProfile);
  sample.withinBand = true;
  for (uint8_t wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    const float target = sample.wheels[wheel].targetCps;
    sample.mean1sCps[wheel] = area[wheel] / SPEED_AVERAGE_MS;
    sample.withinBand &= fabsf(sample.mean1sCps[wheel] - target) <= target * tolerance;
  }

  if (!sample.withinBand) {
    inBandSinceMs = 0;
  } else if (inBandSinceMs == 0) {
    inBandSinceMs = sample.elapsedMs;
  }
  const bool locked = inBandSinceMs > 0 && sample.elapsedMs - inBandSinceMs >= SETTLING_HOLD_MS;
  heldToEndAtMs = locked ? inBandSinceMs : 0;
  if (locked && settledAtMs == 0) settledAtMs = inBandSinceMs;
}

void captureSample(unsigned long elapsedMs) {
  if (sampleCount >= MAX_SAMPLES) return;
  RunSample& sample = samples[sampleCount++];
  sample.elapsedMs  = elapsedMs;
  for (uint8_t wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    const MotorTelemetry telemetry = gMotors.getTelemetry(wheel);
    sample.wheels[wheel] = {
      telemetry.targetCps, telemetry.rampedTargetCps, telemetry.measuredCps, telemetry.outputDuty,
      telemetry.totalPulses - encoderBaseline[wheel], telemetry.state,
      telemetry.ffDuty, telemetry.piDuty, telemetry.kickDuty,
      telemetry.speedIntervals, telemetry.slotCalUpdates, telemetry.commandedPower,
      telemetry.integralDuty
    };
  }
}

const char* profileName(TestProfile p) {
  switch (p) {
    case TestProfile::StraightLoaded: return "straight-pi";
    case TestProfile::BaselineUnload: return "baseline-unloaded";
    default:                          return "unknown";
  }
}

constexpr char CONTROL_PAGE[] = R"HTML(
<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Lab 7 Mecanum Precision Speed Lock</title>
<style>
  body{font:1rem system-ui,sans-serif;margin:1.5rem auto;padding:0 1rem;max-width:36rem;line-height:1.45}
  button,a{font:inherit;padding:.6rem .85rem;display:inline-block;margin:.25rem .2rem;cursor:pointer}
  .note{font-size:.9rem;color:#444}
  [hidden]{display:none}
</style>
<h1>Mecanum Wheel-Speed PI</h1>
<p class="note">Each motor tracks its assigned command using its own encoder.</p>
<p id="status" role="status"><b>Connecting…</b></p>
<div>
  <button id="straight" disabled>10s Straight Speed PI (45.3 cps)</button>
  <button id="base" disabled>10s Baseline (Unloaded 220)</button>
  <button id="stop" disabled>Stop</button>
</div>
<div style="margin-top:.5rem">
  <button id="saveNvs" disabled>Save Reference Floor LUT + Gains to NVS</button>
  <span id="nvsMsg" class="note"></span>
</div>
<a id="download" href="/telemetry.csv" hidden>Download CSV</a>
<script>
  const statusLine = document.querySelector('#status');
  const straight = document.querySelector('#straight');
  const base = document.querySelector('#base');
  const stop = document.querySelector('#stop');
  const saveNvs = document.querySelector('#saveNvs');
  const nvsMsg = document.querySelector('#nvsMsg');
  const download = document.querySelector('#download');
  const states = {
    idle: 'Ready to run', starting: 'Starting…', running: 'Motors running…',
    stopping: 'Stopping…', error: 'Motor initialization failed.'
  };
  async function refresh() {
    try {
      const response = await fetch('/status', {cache: 'no-store'});
      if (!response.ok) throw Error();
      const [state, ramp, settlingMs, mode, nvsCode, tolerance, heldToEndMs] =
        (await response.text()).split(',');
      if (nvsCode === '1') nvsMsg.textContent = 'Saved floor calibration to NVS!';
      else if (nvsCode === '-1') nvsMsg.textContent = 'NVS save failed.';
      statusLine.textContent = state === 'ready'
        ? `Mode ${mode} (${ramp} cps/s², ±${tolerance}%). ${Number(settlingMs) ? `First 200 ms hold at ${settlingMs} ms.` : 'No 200 ms hold.'} ${Number(heldToEndMs) ? `Held through the end from ${heldToEndMs} ms.` : 'No sustained hold through the end.'} CSV ready.`
        : states[state];
      const canStart = (state === 'idle' || state === 'ready');
      straight.disabled = base.disabled = saveNvs.disabled = !canStart;
      stop.disabled = (state !== 'running' && state !== 'starting');
      download.hidden = (state !== 'ready');
    } catch {
      statusLine.textContent = 'Disconnected. Rejoin Lab7-Telemetry.';
      straight.disabled = base.disabled = saveNvs.disabled = stop.disabled = true;
      download.hidden = true;
    }
  }
  async function command(path) {
    straight.disabled = base.disabled = saveNvs.disabled = stop.disabled = true;
    try { await fetch(path, {method: 'POST'}); }
    finally { await refresh(); }
  }
  straight.onclick = () => command('/start-loaded');
  base.onclick = () => command('/start');
  stop.onclick = () => command('/stop');
  saveNvs.onclick = async () => {
    nvsMsg.textContent = 'Saving…';
    await fetch('/save-nvs', {method: 'POST'});
    setTimeout(refresh, 150);
  };
  refresh();
  setInterval(refresh, 500);
</script>
</html>
)HTML";

esp_err_t servePage(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  return httpd_resp_send(req, CONTROL_PAGE, HTTPD_RESP_USE_STRLEN);
}

esp_err_t serveStatus(httpd_req_t* req) {
  const char* stateStr = "error";
  const RunState state = runState.load();
  switch (state) {
    case RunState::Idle:         stateStr = "idle"; break;
    case RunState::StartPending: stateStr = "starting"; break;
    case RunState::Running:      stateStr = "running"; break;
    case RunState::StopPending:  stateStr = "stopping"; break;
    case RunState::Ready:        stateStr = "ready"; break;
    case RunState::Error:        break;
  }
  char ready[96];
  if (state == RunState::Ready) {
    snprintf(ready, sizeof(ready), "%s,%u,%lu,%s,%d,%.2f,%lu",
             stateStr, runAccelCpsS, settledAtMs, profileName(runProfile),
             lastNvsSaveCode.load(), speedTolerance(runProfile) * 100.0f, heldToEndAtMs);
  } else {
    snprintf(ready, sizeof(ready), "%s,,,,%d,,", stateStr, lastNvsSaveCode.load());
  }
  httpd_resp_set_type(req, "text/plain");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, ready, HTTPD_RESP_USE_STRLEN);
}

esp_err_t handleSaveNvs(httpd_req_t* req) {
  const RunState state = runState.load();
  if (state != RunState::Idle && state != RunState::Ready) {
    httpd_resp_set_status(req, "409 Conflict");
    return httpd_resp_sendstr(req, "Stop motors before saving NVS.");
  }
  saveNvsPending.store(true);
  return httpd_resp_send(req, nullptr, 0);
}

esp_err_t requestStart(httpd_req_t* req) {
  const RunState state = runState.load();
  if ((state == RunState::Idle || state == RunState::Ready) && !saveNvsPending.load()) {
    requestedProfile = strcmp(req->uri, "/start-loaded") == 0
        ? TestProfile::StraightLoaded
        : TestProfile::BaselineUnload;
    runState.store(RunState::StartPending);
    return httpd_resp_send(req, nullptr, 0);
  }
  httpd_resp_set_status(req, "409 Conflict");
  return httpd_resp_sendstr(req, "A run cannot start now.");
}

esp_err_t requestStop(httpd_req_t* req) {
  RunState state = runState.load();
  while (state == RunState::StartPending || state == RunState::Running) {
    if (runState.compare_exchange_strong(state, RunState::StopPending)) break;
  }
  return httpd_resp_send(req, nullptr, 0);
}

esp_err_t serveCsv(httpd_req_t* req) {
  if (runState.load() != RunState::Ready) {
    httpd_resp_set_status(req, "409 Conflict");
    return httpd_resp_sendstr(req, "No finished run to download.");
  }

  httpd_resp_set_type(req, "text/csv");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  const char* disposition = runProfile == TestProfile::StraightLoaded
      ? "attachment; filename=lab7-wheel-telemetry-straight-pi.csv"
      : "attachment; filename=lab7-wheel-telemetry-baseline-pi.csv";
  httpd_resp_set_hdr(req, "Content-Disposition", disposition);

  esp_err_t result = httpd_resp_send_chunk(req, "elapsed_ms", HTTPD_RESP_USE_STRLEN);
  for (const char* wheel : WHEEL_NAMES) {
    if (result != ESP_OK) return result;
    char header[288];
    const int length = snprintf(header, sizeof(header),
      ",%s_targetCps,%s_rampedTargetCps,%s_measuredCps,%s_outputDuty"
      ",%s_encoderPulses,%s_state,%s_ffDuty,%s_piDuty,%s_kickDuty,%s_mean1sCps"
      ",%s_speedIntervals,%s_slotCalUpdates,%s_commandedPower,%s_integralDuty",
      wheel, wheel, wheel, wheel, wheel, wheel, wheel, wheel, wheel, wheel,
      wheel, wheel, wheel, wheel);
    if (length < 0 || static_cast<size_t>(length) >= sizeof(header)) return ESP_FAIL;
    result = httpd_resp_send_chunk(req, header, length);
  }
  if (result != ESP_OK) return result;
  const float tolerancePct = speedTolerance(runProfile) * 100.0f;
  result = httpd_resp_sendstr_chunk(req,
      ",accel_cps_per_s,all_within_tolerance,settled_at_ms,tolerance_pct,profile,held_to_end_at_ms\n");
  char settled[24] = {}, heldToEnd[24] = {};
  if (settledAtMs > 0) snprintf(settled, sizeof(settled), "%lu", settledAtMs);
  if (heldToEndAtMs > 0) snprintf(heldToEnd, sizeof(heldToEnd), "%lu", heldToEndAtMs);
  for (size_t row = 0; row < sampleCount && result == ESP_OK; ++row) {
    const RunSample& sample = samples[row];
    const bool averageReady = sample.elapsedMs >= SPEED_AVERAGE_MS;
    char line[640];
    size_t used = snprintf(line, sizeof(line), "%lu", sample.elapsedMs);
    for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
      const WheelSample& wheel = sample.wheels[i];
      char average[24] = {};
      if (averageReady) snprintf(average, sizeof(average), "%.3f", sample.mean1sCps[i]);
      const int length = snprintf(line + used, sizeof(line) - used,
        ",%.2f,%.2f,%.2f,%u,%lu,%s,%.2f,%.2f,%u,%s,%u,%lu,%u,%.2f",
        wheel.targetCps, wheel.rampedTargetCps, wheel.measuredCps,
        static_cast<unsigned int>(wheel.outputDuty),
        static_cast<unsigned long>(wheel.encoderPulses), MotorController::stateName(wheel.runState),
        wheel.ffDuty, wheel.piDuty, static_cast<unsigned int>(wheel.kickDuty), average,
        static_cast<unsigned int>(wheel.speedIntervals),
        static_cast<unsigned long>(wheel.slotCalUpdates),
        static_cast<unsigned int>(wheel.commandedPower), wheel.integralDuty);
      if (length < 0 || static_cast<size_t>(length) >= sizeof(line) - used) return ESP_FAIL;
      used += length;
    }
    const int length = snprintf(line + used, sizeof(line) - used, ",%u,%s,%s,%.2f,%s,%s\n",
      runAccelCpsS, averageReady ? (sample.withinBand ? "1" : "0") : "", settled,
      tolerancePct, profileName(runProfile), heldToEnd);
    if (length < 0 || static_cast<size_t>(length) >= sizeof(line) - used) return ESP_FAIL;
    result = httpd_resp_send_chunk(req, line, used + length);
  }
  return result == ESP_OK ? httpd_resp_send_chunk(req, nullptr, 0) : result;
}

bool startControlPage() {
  const IPAddress address(192, 168, 4, 1);
  if (!WiFi.mode(WIFI_AP) ||
      !WiFi.softAPConfig(address, address, IPAddress(255, 255, 255, 0)) ||
      !WiFi.softAP(WIFI_NAME, WIFI_PASSWORD)) return false;

  httpd_config_t config    = HTTPD_DEFAULT_CONFIG();
  config.max_uri_handlers  = 12;
  config.recv_wait_timeout = 2;
  config.send_wait_timeout = 2;
  httpd_handle_t server    = nullptr;
  if (httpd_start(&server, &config) != ESP_OK) return false;

  const httpd_uri_t routes[] = {
    {.uri = "/",              .method = HTTP_GET,  .handler = servePage},
    {.uri = "/status",        .method = HTTP_GET,  .handler = serveStatus},
    {.uri = "/save-nvs",      .method = HTTP_POST, .handler = handleSaveNvs},
    {.uri = "/start",         .method = HTTP_POST, .handler = requestStart},
    {.uri = "/start-loaded",  .method = HTTP_POST, .handler = requestStart},
    {.uri = "/stop",          .method = HTTP_POST, .handler = requestStop},
    {.uri = "/telemetry.csv", .method = HTTP_GET,  .handler = serveCsv}
  };
  for (const httpd_uri_t& route : routes) {
    if (httpd_register_uri_handler(server, &route) != ESP_OK) {
      httpd_stop(server);
      return false;
    }
  }
  return true;
}

void startRun() {
  sampleCount   = 0;
  settledAtMs   = 0;
  heldToEndAtMs = 0;
  runProfile    = requestedProfile;
  runAccelCpsS = (runProfile == TestProfile::BaselineUnload) ? BASELINE_ACCEL_CPS_S : FAST_ACCEL_CPS_S;

  applyFloorLutProfile(runProfile);
  gMotors.setAccelLimit(runAccelCpsS);
  gMotors.snapshotEncoderCounts(encoderBaseline);
  for (uint8_t wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    setMotorSigned(wheel, FORWARD_POWER);
  }
  runStartedUs = esp_timer_get_time();
  captureSample(0);
}

void finishRun() {
  stopAllMotors();
  unsigned long inBandSinceMs = 0;
  for (size_t row = 0; row < sampleCount; ++row) {
    updateSpeedLock(row, inBandSinceMs);
  }
  runState.store(sampleCount > 0 ? RunState::Ready : RunState::Idle);
}

void setup() {
  if (!initDriveMotors()) runState.store(RunState::Error);
  if (!startControlPage()) runState.store(RunState::Error);
}

void loop() {
  const RunState beforeStart = runState.load();
  if ((beforeStart == RunState::Idle || beforeStart == RunState::Ready) &&
      saveNvsPending.exchange(false)) {
    applyFloorLutProfile(TestProfile::StraightLoaded);
    gMotors.setGains(PATCH_KP, PATCH_KI);
    gMotors.setMaxTargetCps(MAX_TARGET_CPS);
    for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
      gMotors.setKickStartDuty(i, ROBOT_MOTORS[i].kickStartDuty);
    }
    lastNvsSaveCode.store(gMotors.saveCalibrationToNvs() ? 1 : -1);
  }

  RunState state = RunState::StartPending;
  if (runState.compare_exchange_strong(state, RunState::Running)) {
    startRun();
    state = RunState::Running;
  } else {
    state = runState.load();
  }

  const unsigned long elapsedMs =
      (state == RunState::Running)
          ? static_cast<unsigned long>((esp_timer_get_time() - runStartedUs + 500LL) / 1000LL)
          : 0UL;

  if (state == RunState::StopPending ||
      (state == RunState::Running && elapsedMs >= RUN_DURATION_MS)) {
    finishRun();
    state = RunState::Ready;
  }

  // Capture samples strictly when updateMotors() executes a 20 ms control tick
  if (updateMotors() && state == RunState::Running) {
    const unsigned long tickElapsedMs =
        static_cast<unsigned long>((esp_timer_get_time() - runStartedUs + 500LL) / 1000LL);
    captureSample(tickElapsedMs);
  }
  delay(1);
}
