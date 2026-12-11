// TB6612 drive (TIM1 PWM at 20 kHz) + quadrature encoders (TIM3/TIM4) + wheel speed loop.
#pragma once
#include <Arduino.h>

namespace Motors {
  void begin();
  void enable(bool on);               // STBY pin; on = also clears a stall cut-out
  void setPwm(int left, int right);   // direct, -1000..1000 (after direction flips)
  void setSpeed(float vL, float vR);  // mm/s targets; used by update()
  void update(float dt);              // call every tick: encoders, then speed loop if active
  void stop();                        // brake, clear targets and integrators, leaves STBY on
  void coast();                       // PWM 0, STBY off

  int32_t countL();
  int32_t countR();
  void resetCounts();
  float speedL();                     // mm/s, filtered
  float speedR();
  float distMM();                     // mean distance since resetCounts()
  float mmPerCount();
  int pwmL();
  int pwmR();
  bool encoderFault();                // = stalled(): kept for the follower's checks
  bool stalled();                     // stall cut-out tripped: motors off until enable(true)
  void clearFault();
}

namespace Battery {
  void update();                      // call ~20 Hz
  float volts();
  bool present();
  float comp();                       // VBAT_NOMINAL / V (1.0 without battery)
}
