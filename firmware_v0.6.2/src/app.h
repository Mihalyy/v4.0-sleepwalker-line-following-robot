// Robot modes: menu, calibration, arming/start, run, stop, and the bring-up tests.
#pragma once
#include <Arduino.h>
#include "follower.h"

namespace App {
  enum Mode : uint8_t {
    MENU, SENSORS, CAL_HAND, CAL_AUTO, READY, ARMED, COUNTDOWN, RUN, STOPPED,
    MOTOR_TEST, ENC_TEST, FF_CAL, SURFACE, MANUAL_PWM, MANUAL_SPEED, PLAN_EDIT
  };
  Mode mode();
  void setMode(Mode m);
  void tick(float dt);          // 500 Hz, after sensors were read
  void slowUpdate();            // ~50 Hz housekeeping (display plug/unplug, battery guard)

  void requestRun();            // from the menu: READY screen (display still on)
  void startCountdown(uint16_t ms);
  void arm(bool needLift);      // wait until placed on the line, then start
  void stopRun(StopReason r);
  int  startCheckpoint();       // plan checkpoint the next run starts from
  int  startJunction();         // junction index the next run starts from (retry: last red checkpoint)
  void clearResume();           // next run starts from S.startCP again
  StopReason lastStop();
  float lastRunSeconds();
  float lastRunDist();

  void startCal(bool automatic);
  int  finishCal();             // returns good channels (0 = failed, old calibration kept)

  void startMotorTest();
  int  motorTestStep();         // -1 waiting (lift wheels), 0..3 running, 4 = done
  int32_t motorTestDelta(int i);// L fwd, L rev, R fwd, R rev
  void startFFCal();
  int  ffCalState();            // 0 running, 1 done, -1 failed

  // surface test (red checkpoint check): 0 = white, 1 = black, 2 = red
  void surfaceCapture(int idx);
  bool surfaceHave(int idx);
  uint16_t surfaceRaw(int idx, int ch);
  int  surfaceCapturing();      // -1 idle, else idx
  float surfaceRedRatio();      // 1 = red reads like white, 0 = like black
  void surfaceApply();          // set cpLo/cpHi from the red reading
  void surfaceReset();

  void manualPwm(int l, int r, uint32_t ms);
  void manualSpeed(float l, float r, uint32_t ms);
}
