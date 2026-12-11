// Settings kept in flash (EEPROM emulation in the last flash sector).
#pragma once
#include <Arduino.h>
#include "config.h"

enum BranchPolicy : uint8_t { BRANCH_STRAIGHT = 0, BRANCH_LEFT = 1, BRANCH_RIGHT = 2 };
enum SpeedMode    : uint8_t { SPEED_OPEN = 0, SPEED_ENCODER = 1 };

struct Settings {
  uint32_t magic;
  uint16_t version;
  uint16_t size;

  // --- Line PID (error in mm, output = wheel speed difference in mm/s) ---
  float kp;          // mm/s per mm
  float ki;          // mm/s per mm*s
  float kd;          // mm/s per mm/s  (= seconds)
  float baseSpeed;   // mm/s on a straight
  float maxSpeed;    // mm/s wheel limit
  float turnSlow;    // 0..0.9: fraction of speed dropped at large error
  float accel;       // mm/s^2 start ramp

  // --- Motors ---
  float ffL, ffR;    // PWM (0..1000) per mm/s at 11.1 V
  float mkp, mki;    // wheel speed PI
  float deadband;    // PWM added to overcome friction
  float wheelDia;    // mm
  float cpr;         // encoder counts per wheel turn (x4 quadrature)
  uint8_t speedMode; // SpeedMode
  uint8_t invL, invR;       // motor direction flip
  uint8_t encInvL, encInvR; // encoder direction flip

  // --- Line logic ---
  uint8_t lineWhite;     // 0 = black line on white (BRC), 1 = white line on black
  uint8_t branch;        // BranchPolicy
  uint8_t ambient;       // 1 = subtract LED-off reading (ambient light cancel)
  uint8_t autoArm;       // 1 = with no display, start when placed on the line
  float thresh;          // 0..1000, sensor counts as "on line" above this
  float gapMM;           // drive straight this far over a gap before searching
  float finishMM;        // stop after this much all-black (0 = off)
  float searchSpeed;     // mm/s wheel speed while pivot-searching
  float lostTimeout;     // s of searching before giving up
  float calPwm;          // PWM used by the auto-calibration sweep
  float calSweepMM;      // wheel travel per calibration swing (about +-34 deg)

  // --- Red checkpoint detection ---
  uint8_t cpEnable;
  uint8_t cpCount;       // how many of the 8 centre sensors must read "grey"
  float cpLo, cpHi;      // grey band (normalised 0..1000)
  float cpMinMM;         // band must last this far

  // --- Track features (BRC arena) ---
  uint8_t autoInvert;    // 1 = switch to white-line mode inside black boxes automatically
  uint8_t nudgeStart;    // 1 = turning a wheel backwards by hand starts the run (start box)
  uint8_t startCP;       // start from this plan checkpoint (0 = START)
  float jGapMM;          // junction events closer than this are merged
  float jHoldMM;         // a plan move (L/R/S) stays active this far after its junction
  float jSpanMM;         // a wide region only counts as a junction if it spans this much (or 2 lines); 0 = any
  uint8_t deadEnd;       // 1 = after a dead end, drive back and take a branch not driven yet
  float deadAng;         // came back at least this many degrees from the line-end heading = dead end
  char plan[64];         // junction plan: S/L/R per junction, O/Q = 360 deg loop left/right, C = checkpoint marker
  float loopPitch;       // v0.6.1 coil chain: distance between curls when O/Q follow each other in the plan
  float loopFwd;         // v0.6 planned loop: drive this far past the crossing (sensor arm) before spinning
  float loopLead;        // stop the 360 deg spin this many degrees early (it coasts)
  float wigSpeed;        // v0.6 speed cap on squiggly lines (0 = off)

  // --- Corner handling (v0.3) ---
  float cornerSpeed;     // mm/s cap while a corner is remembered, and the restart speed after a pivot
  float cornerMM;        // forget a remembered corner after this much travel
  float turnExit;        // pivot until the line is within this many mm of the centre

  uint8_t buzzer;        // 0 = silent
  uint8_t telemetry;     // 1 = stream run data on serial
  float vbatScale;       // divider factor, adjust with a meter

  // --- Calibration (raw ADC 0..4095) ---
  uint16_t calMin[NUM_SENSORS];
  uint16_t calMax[NUM_SENSORS];
  uint8_t  calValid;

  uint32_t crc;
};

extern Settings S;

void settingsDefaults();
bool settingsLoad();   // false = flash empty/corrupt, defaults loaded
bool settingsSave();
