// OLED (SSD1306 128x64 I2C) + 3 buttons on the removable display board.
#pragma once
#include <Arduino.h>

namespace UI {
  void begin();
  void update();              // call from loop(); redraws at ~15 Hz, polls buttons
  bool present();             // display board plugged in (DET low or OLED answers)
  void modeChanged();
  void message(const char *msg, uint16_t ms = 1200);
  bool dirty();               // settings changed since the last save
  void markSaved();
}
