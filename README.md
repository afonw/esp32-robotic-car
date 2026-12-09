# ESP32 Robotic Car

## Purpose

The project builds on an introductory diploma-level robotics car. It uses a four-wheel ESP32-S3 platform to learn how to measure and calibrate motor speed, control a mecanum drivetrain, exchange commands and status with a handheld remote, and show useful sensor readings on small displays.

## Published subprojects

| Subproject | What it provides |
| --- | --- |
| [Closed-Loop Motor Control](ClosedLoopMotorControl/) | A portable C++ speed controller, an ESP32-S3 Arduino adapter, a calibration sketch, and a serial bench-test sketch. |
| [OLED Proximity Display](OLEDProximityDisplay/) | A reusable 64 × 128 portrait display for seven forward directions and two side readings. |

The [PI tuning notes](ClosedLoopMotorControl/#floor-tuning) include the Wi-Fi telemetry sketch, two floor-test plots, and guidance on overshoot and deadband.

## Experiments and goals

| Area | Prototype and learning goal |
| --- | --- |
| **Closed-loop motor control** | Use one encoder per wheel to measure speed. A per-wheel lookup table estimates the PWM duty, and a PI controller adjusts it to hold the requested speed. The 0–255 command range represents speed targets. At the same target, different wheels can use different PWM duties without manual offsets. |
| **Mecanum drive** | Upgrade the chassis for omnidirectional motion. The current veer mixer combines forward or reverse motion with a lateral bias by sending signed commands to the two diagonal wheel pairs. The next algorithm step is to mix independent forward, strafe, and rotation commands into four wheel-speed targets and scale them together when they exceed the available speed. |
| **Two-way ESP-NOW remote** | The ESP32-C3 tap remote sends commands and status queries, and the ESP32-S3 car returns acknowledgements and RUN/STOP status. The sonar sketch also stops the car after 3.5 seconds without a packet from the active remote. |
| **Car sonar interface** | Choose how to show distance and direction on a small display. A servo sweeps the ultrasonic sensor across seven directions. The portrait OLED shows a top-down car, segmented range bars, and a live reading. The smaller OLED reports servo and sonar status. The obstacle-stop experiment uses separate stop and resume distances to avoid repeated switching near one threshold. |
| **IMU bubble level** | Use filtered MPU6050 acceleration to estimate tilt and move a bubble on the portrait OLED. The second OLED shows six raw accelerometer and gyroscope readings for debugging. |
| **Basic PID control experiments** | Compare PI wheel-speed control with PD pitch control on a teeterboard. The balance prototype estimates pitch and pitch rate from the accelerometer and gyroscope, then sends a bounded speed request to the four wheel controllers. |

Other experiments include a handheld IMU peak dashboard with resettable threshold indicators, filtered Sharp infrared distance readings, and an RGB indicator that changes its flash rate with sonar distance or balance error. Calibration CSV and Serial Plotter traces help compare sensor and controller behavior during bench tests.

The encoder wiring bench check detected pulses only on the driven wheel in all 20 single-wheel measurements. Physical validation of wheel-speed control under load and in reverse remains pending. The sonar, remote, IMU display, and balancing experiments are development sketches.

## Reference hardware settings

GPIO numbers refer to the board named in each section. The motor driver model and motor supply voltage depend on the build.

### ESP32-S3 car

The reference car uses an ESP32-S3-WROOM-1-N16R8. The documented Arduino settings are **ESP32S3 Dev Module**, Arduino-ESP32 **4.0.0**, **16 MB flash**, and **OPI PSRAM**. The BOOT button is active-low on GPIO 0. Serial diagnostics run at 115200 baud.

| Wheel | PWM GPIO | Direction GPIO | Encoder GPIO |
| --- | ---: | ---: | ---: |
| Front left (FL) | 11 | 15 | 10 |
| Front right (FR) | 12 | 16 | 9 |
| Rear left (RL) | 13 | 17 | 3 |
| Rear right (RR) | 14 | 18 | 8 |

The motor driver uses a HIGH direction signal for forward and a LOW PWM signal for stop. PWM runs at 490 Hz. The published examples use 8-bit duty for open-loop characterization and 10-bit duty with a 200-tick startup floor for closed-loop control. Each optical encoder input uses a pull-up, rising-edge interrupts, and a 500 µs debounce interval. GPIO 3 is a strapping pin sampled at reset. The N16R8 module reserves GPIOs 35–37 for OPI PSRAM.

| Peripheral | Reference settings |
| --- | --- |
| I²C bus and OLEDs | SDA GPIO 41, SCL GPIO 42, 400 kHz reference setting. The 0.91-inch SSD1306 is 128 × 32 at 7-bit address `0x3C` (`0x78` in U8g2), rotated 180°. The 0.96-inch SH1106 is 128 × 64 at `0x3D` (`0x7A` in U8g2), rotated to portrait. |
| MPU6050 IMU | Shares the OLED I²C bus. Probe `0x68` and `0x69`. Use ±2 g acceleration and ±250°/s gyro ranges. |
| HC-SR04 sonar | Trigger GPIO 47 and echo GPIO 45. The sonar sketch uses a 25 ms echo timeout. Level-shift a 5 V echo before connecting it to the ESP32-S3 input. |
| Sonar servo | GPIO 21, 50 Hz, 550–2400 µs pulse range, and a 90° reference scan center. |
| Sharp analog IR distance sensors | Left GPIO 4 and right GPIO 5, with 10-bit ADC readings and 11 dB attenuation. The GP2Y0A21YK0F experiment takes a median of 25 samples. The GP2Y0A41SK experiment uses a 10 Hz low-pass filter. |
| Status indicators | Red on GPIO 39, green on GPIO 40, and an onboard RGB pixel on GPIO 48. |

### ESP32-C3 handheld controller

The reference handheld board is a Waveshare ESP32-C3-LCD-1.47-M with a 172 × 320 LCD and onboard QMI8658 IMU. BOOT is on GPIO 9 and Serial runs at 115200 baud. The tap-remote experiments use ESP-NOW channel 1.

| Peripheral | Reference settings |
| --- | --- |
| QMI8658 IMU | I²C bus 0 at 400 kHz, SDA GPIO 4, SCL GPIO 3. Probe `0x6B` and `0x6A`. Use ±4 g acceleration and ±512°/s gyro ranges. Calibrate with the handheld flat. |
| IMU dashboard LEDs | Red GPIO 10, green GPIO 0, and yellow GPIO 1. Press BOOT to clear the recorded peaks and turn off the indicators. |

See the [MIT license](LICENSE) for reuse terms.
