#include <OLEDProximityDisplay.h>

using proximity::Direction;
using proximity::Frame;

// Pick the full-buffer constructor and rotation for your display.
U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R1, U8X8_PIN_NONE);

void setup() {
  oled.begin();
}

void loop() {
  Frame frame;
  const bool showAll = (millis() / 3000UL) % 2 != 0;
  if (!showAll) {
    frame.set(Direction::FrontCenter, 42);
  } else {
    for (unsigned i = 0; i < static_cast<unsigned>(Direction::Left); ++i) {
      frame.set(static_cast<Direction>(i), 70);
    }
    frame.set(Direction::Left, 30);
    frame.set(Direction::Right, 30);
  }
  if (proximity::draw(oled, frame)) oled.sendBuffer();
  delay(50);
}
