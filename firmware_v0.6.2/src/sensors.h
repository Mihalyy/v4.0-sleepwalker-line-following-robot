// 16 x TCRT5000 through the CD74HC4067 mux. Index 0 = far left (U1/L4) ... 15 = far right (U16/R4).
// Mux channel n reads SENSE_(n+1) = U(n+1), so channel order is already left to right.
#pragma once
#include <Arduino.h>
#include "config.h"

namespace Sensors {
  extern const float posX[NUM_SENSORS];  // mm from centreline (minus = left), robot frame
  extern uint16_t raw[NUM_SENSORS];      // last raw ADC reading 0..4095 (white = high)
  extern uint16_t val[NUM_SENSORS];      // calibrated 0..1000, 1000 = fully on the line
  extern bool     dead[NUM_SENSORS];     // calibration saw no contrast on this channel

  void begin();
  void readRaw();          // ~120 us (or ~500 us with ambient cancel)
  void normalize();        // raw -> val using S.calMin/S.calMax
  uint16_t readOne(uint8_t ch);
  uint16_t readVbatRaw();
  void ledsOn(bool on);

  void calStart();
  void calUpdate();        // call after readRaw() while sweeping
  int  calFinish();        // stores into S, returns number of good channels
  int  goodChannels();
  extern uint16_t calLo[NUM_SENSORS], calHi[NUM_SENSORS];  // running min/max during calibration
}
