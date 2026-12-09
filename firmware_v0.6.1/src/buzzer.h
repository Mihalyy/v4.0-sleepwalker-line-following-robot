// Passive buzzer on PB14, square wave toggled by a TIM5 update interrupt (non-blocking).
#pragma once
#include <Arduino.h>

namespace Buzzer {
  enum Sound { CLICK, OK, ERROR, START, GO, CHECKPOINT, LOST, FINISH, BATTERY, SAVED, ARMED, BOOT };
  void begin();
  void tone(uint16_t hz, uint16_t ms);   // queue a note (hz = 0 is a rest)
  void play(Sound s);
  void startup(float vbat, bool battery); // drone-ESC style power-on tune + one beep per cell
  void update();                         // call often from loop()
  void silence();
  bool busy();
}
