# OLED Proximity Display

Render distance readings on a monochrome **64 × 128 portrait OLED**. The display accepts distances in centimeters from your application, so the same UI can show ultrasonic, infrared, time-of-flight, or simulated readings. Each direction is enabled independently.

## Full display

![All seven front directions with six blocks each, plus left and right indicators with three blocks each](docs/full-display.png)

The seven front directions span −60° to +60° in 20° steps. Each draws up to six blocks. The left and right indicators beside the vehicle draw up to three blocks each. The default ranges are 0–70 cm in front and 4–30 cm on the sides. Longer front readings fill the six blocks. Side readings above range show a label with no blocks. Pass `NAN` for an unavailable reading, or disable the direction to hide it.

## Run the demo

1. Install U8g2 and copy this directory into your Arduino sketchbook's `libraries` directory.
2. Open [ProximityDemo](examples/ProximityDemo/). It uses a full-buffer SH1106 constructor with `U8G2_R1`, which rotates a 128 × 64 panel to a 64 × 128 canvas. For a different U8g2-supported OLED, select its full-buffer constructor and the rotation that gives a 64 × 128 logical canvas.
3. Upload the demo. It alternates every three seconds between the single front indicator and the full display, using example distances.

## Enable one, some, or all directions

![Center-only example at 42 cm](docs/center-only.png)

Create a frame, set the readings you want to show, then draw and send the buffer. A new frame begins with every direction disabled.

```cpp
#include <OLEDProximityDisplay.h>

using proximity::Direction;

// After initializing your U8g2 display as oled:
proximity::Frame frame;
frame.set(Direction::FrontCenter, 42);  // One forward reading

// Add any subset as more sensors become available:
frame.set(Direction::FrontLeft20, 58);
frame.set(Direction::Right, 24);

if (proximity::draw(oled, frame)) oled.sendBuffer();
```

For the full fan, set all seven front readings plus `Direction::Left` and `Direction::Right`, as the demo does. Call `frame.disable(direction)` to remove one reading. Set `frame.running = false` to show the STOP badge and vehicle. The top readout uses the center reading when enabled, or the nearest valid front reading when center is disabled. Adjust the display scales with `frontMaxCm`, `sideMinCm`, and `sideMaxCm`.

For your own artwork, pass a 64 × 60 XBM bitmap in program memory as the third argument to `draw`. Pass `nullptr` to omit the vehicle. The caller owns sensor timing, pins, I²C address, and display initialization.
