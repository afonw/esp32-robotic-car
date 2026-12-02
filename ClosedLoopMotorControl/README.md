# Closed-Loop Motor Control

The controller regulates the speed of four DC motors independently. A lookup table (LUT) estimates the PWM duty for each requested wheel speed. The controller measures speed from encoder edges and applies proportional-integral (PI) feedback to adjust the duty. Speed is measured in encoder counts per second (CPS). The single-channel encoders report speed magnitude, and the motor driver sets direction.

**The library requires one working encoder on each of the four wheels.**

## Benefits

- **Full 8-bit speed command range.** `0` stops the wheel, and every value from `1` to `255` requests a distinct speed. With direct 8-bit PWM such as Arduino's `analogWrite()`, low duty values can leave the motor stationary until it overcomes static friction. This library applies a calibrated startup duty and then adjusts PWM to track the requested speed. The lowest sustainable speed depends on the motor, load, and encoder resolution.
- **Per-wheel speed control without manual PWM offsets.** Send the same speed command to all four wheels. Each wheel uses its own calibration table and encoder feedback to hold the target speed within its operating range, even when the motors need different PWM duties.

## ESP32-S3 reference hardware

The reference setup uses an ESP32-S3-WROOM-1-N16R8, a motor driver with PWM and direction inputs for each channel, and four optical encoders. The driver must stop driving a channel when its PWM input is LOW. Use a common ground between the ESP32, driver, and encoders, and confirm that encoder outputs are compatible with 3.3 V GPIO. Follow your driver's motor supply and input requirements.

| Wheel | PWM GPIO | Direction GPIO | Encoder GPIO |
| --- | ---: | ---: | ---: |
| Front left (FL) | 11 | 15 | 10 |
| Front right (FR) | 12 | 16 | 9 |
| Rear left (RL) | 13 | 17 | 3 |
| Rear right (RR) | 14 | 18 | 8 |

The reference driver's forward direction is HIGH. The adapter uses 490 Hz, 10-bit PWM. The encoder inputs use pull-ups and count rising edges, with a 500 µs debounce interval. GPIO 0 is the active-low BOOT button. GPIO 3 is a strapping pin sampled at reset. Check the boot behavior with your encoder connected. The shared pin settings are in [Esp32MotorPins.h](src/Esp32MotorPins.h).

## Install and run

1. Install the ESP32 board package in Arduino IDE. Select **ESP32S3 Dev Module**. The reference settings use Arduino-ESP32 4.0.0, 16 MB flash, and OPI PSRAM. Match the flash and PSRAM settings to your board. Enable **USB CDC On Boot** if you use the ESP32-S3 native USB port for Serial Monitor.
2. Copy the [ClosedLoopMotorControl](.) directory into your sketchbook's `libraries` directory and restart Arduino IDE. Open **File → Examples → ClosedLoopMotorControl → MotorSpeedBench**.
3. Secure the chassis with all wheels clear of the bench and upload the sketch. Open Serial Monitor at **115200 baud** with **Newline**. Release BOOT, then press it to arm the bench.
4. Send `FL,128,F` to test one wheel or `ALL,255,F` to test all four. Use `FL`, `FR`, `RL`, `RR`, or `ALL` for the wheel selection and `F` or `R` for direction. Power 0–255 requests 0–77 CPS with the supplied tuning. The bench stops on power zero, `STOP`, a controller fault, or 15 seconds after the latest valid nonzero command. It then prints a CSV summary of the target, measured speed, PWM duty, encoder pulses, and status.

The defaults come from a forward sweep on the reference car. Breakaway duty, minimum sustained speed, coast-down timing, PI tuning, and the ability to hold 77 CPS under load still need physical verification. Reverse bench results are also pending.

## Capture your lookup tables

1. Open **File → Examples → ClosedLoopMotorControl → CaptureMotorCalibration**. Keep the chassis secured with all wheels free to turn. Upload the sketch and open Serial Monitor at 115200 baud with Newline.
2. Release BOOT, then press it to start the sweep. The sketch tests all wheels together, then each wheel individually. Each sweep warms up for two seconds at duty 80, then tests 8-bit PWM duties 50, 101, 153, 204, and 255. It settles for two seconds and counts pulses for about one second at each duty. Send `STOP` to cancel. Reset the board to run it again.
3. Save the serial output. The CSV includes the elapsed measurement time in microseconds, encoder counts for all four wheels, and a wiring check. The individual-wheel rows identify pulses on inactive wheels and zero counts on the driven wheel.
4. After the last sweep, copy the printed `constexpr MotorCalibration kCalibration` declaration into [MotorControl.cpp](src/MotorControl.cpp) in place of the existing declaration. Rebuild and upload **MotorSpeedBench** with the new table.

The lookup tables use the all-wheel sweep to account for the motors operating together. The sketch calculates CPS from each count and its measurement duration, then multiplies the 8-bit duty by four to obtain the corresponding 10-bit duty. It prints the C++ declaration when every individual-wheel check passes and each wheel's all-wheel speeds are positive and strictly increasing. If export is withheld, use the CSV to find the wiring or speed measurement to check before rerunning the sweep. The reference adapter uses the forward table for both directions.

The screenshot shows a calibration run from the `CalibrationTool` sketch, with measured wheel speeds and the resulting lookup table for each wheel.

![Arduino Serial Monitor showing measured wheel speeds and four motor lookup tables](docs/motor-lut-capture.png)

## Use the library in a sketch

The ESP32-S3 wrapper uses the reference pinout and tuning. Call its functions from one task. Call `updateMotorControl()` frequently so it can service the 20 ms feedback interval.

```cpp
#include <MotorControl.h>

bool motorsReady = false;

void setup() {
  motorsReady = beginMotorControl();
}

void loop() {
  if (motorsReady) {
    updateMotorControl();
  }
}
```

After initialization and a deliberate start command in your application, request a speed with `setMotorTarget(MotorWheel::FL, 128, MotorDirection::Forward)`. A target of zero stops that wheel and clears its startup, stall, or coast fault. Read the requested and measured speed, accumulated encoder count, PWM ticks, and state with `getMotorStatus(MotorWheel::FL)`. A PWM output fault disables every output for the rest of the session.

## Port the C++ controller

Build [MotorController.cpp](src/MotorController.cpp) with [MotorController.h](src/MotorController.h) in your own C++11 or later project. Implement `MotorHardware` for your board and construct `MotorController` with your adapter, a calibration table, and tuning. Keep the adapter and calibration table alive for the lifetime of the controller.

- Configure four independent PWM channels and direction outputs. Start with all PWM channels at zero and directions set to forward. Translate the controller's 0–1024 PWM ticks to your board's duty range, with 1024 representing full duty. Implement output shutdown by forcing all four PWM outputs inactive.
- Timestamp debounced rising edges in monotonic microseconds. For each wheel, keep a cumulative count and the four latest edge timestamps, newest first, with zero for unused entries. Protect snapshots and run-start markers from concurrent interrupt updates. `snapshotEncoders()` returns the time taken in the same critical section as the snapshot. `markRunStart()` clears that wheel's first-run edge marker and returns the time in the same critical section. Record the next accepted timestamp in the marker once. Extend any wrapping hardware clock before passing timestamps to the core.
- Calibrate on the new hardware. Supply five strictly increasing PWM points and five positive, strictly increasing CPS readings per wheel in FL, FR, RL, RR order. Set the speed limit, startup duty, and PI gains for the new system.
- Call `begin()` once, then call `update()` frequently from the same task as `setTarget()` and `getStatus()`. Use the ESP32 implementation in [MotorControl.cpp](src/MotorControl.cpp) as an adapter example.

The packaged Arduino examples target ESP32-S3. Arduino and STM32 ports require the matching board adapter and calibration.

## Run the host tests

Run these commands from the repository root with a C++11 compiler.

```sh
mkdir -p build
c++ -std=c++11 -I ClosedLoopMotorControl/src \
  ClosedLoopMotorControl/src/MotorController.cpp tests/test_motor_controller.cpp \
  -o build/test_motor_controller
c++ -std=c++11 -I ClosedLoopMotorControl/src tests/test_calibration.cpp -o build/test_calibration
./build/test_motor_controller && ./build/test_calibration
```
