// Line analysis (blobs, branches, gaps, inverted boxes) and the run controller (PID, junction plan).
#pragma once
#include <Arduino.h>

struct LineInfo {
  bool  seen;        // a line is under the sensors
  float pos;         // chosen steering target, mm (minus = left)
  int   blobs;       // separate line regions
  int   nOn;         // sensors over the line
  bool  wide;        // wider than one line or several lines: junction, crossing, corner, ...
  bool  allOn;       // nearly every sensor dark (box, finish, robot lifted)
  int   wideSide;    // -1 wide part extends left, +1 right, 2 both, 0 none
  int   grey;        // centre sensors in the checkpoint grey band
  bool  valid;       // clean single line near the centre (used to arm/start)
  bool  inverted;    // analysed as a white line on black
  // v0.3 corner handling
  int   cornerSide;  // -1/+1: the line's own region reaches the outer wing on one side only (90-ish corner)
  int   acuteSide;   // -1/+1: a separate region far out on one side while the line is near the centre (acute corner ahead)
  float nearC;       // centre of the region closest to the robot centre (999 = none)
  int   sides;       // bit 0: a region at <= -30 mm, bit 1: a region at >= +30 mm
  // v0.4 junction confirmation
  float spanL, spanR; // outer edges of all dark regions, mm
  // v0.5 straight through forks
  bool  plain;       // one thin region (a plain line): its edges are remembered as the through-line
  bool  hold;        // a fork that can't be resolved yet: hold the heading instead
};

enum StopReason : uint8_t { STOP_NONE, STOP_USER, STOP_LOST, STOP_FINISH, STOP_LIFTED, STOP_BATTERY, STOP_ENCODER, STOP_STALL };
const char *stopReasonName(StopReason r);

// Junction plan: S/L/R per junction event, 'C' marks a checkpoint (retry point) between junctions.
namespace Plan {
  char action(int junction);        // 'S', 'L', 'R', or 0 past the end of the plan
  int  checkpoints();               // number of 'C' markers
  int  cpJunction(int cp);          // junction index where checkpoint cp (1..n) starts; 0 for cp 0
  int  cpAt(int junction);          // last checkpoint reached once this many junctions are done
  int  length();                    // number of S/L/R moves
}

namespace Follower {
  enum Phase : uint8_t { FOLLOW, GAP, SEARCH, TURN, LOOP };
  LineInfo analyze(float lastPos, uint8_t policy, bool inverted = false);
  void start(int startJunction);    // reset PID, counters, ramp; plan resumes at startJunction
  StopReason tick(float dt);        // one control step; returns != STOP_NONE to stop
  Phase phase();
  const LineInfo &info();
  float error();
  float runSeconds();
  int checkpoints();                // red checkpoints detected (grey band)
  int lastRedJunction();            // junction index at the last red checkpoint crossed (-1 none)
  int junction();                   // junction index (next junction to come)
  int lastPlanCP();                 // last plan checkpoint passed (for retries)
  char activeMove();                // move currently in force ('S','L','R') or 0
  bool backtracking();              // true between a detected dead end and the recovery junction
  int lastRecoveryJunction();       // junction where the last dead-end recovery turned (-1 none)
  bool inverted();

  // run log for tuning (dump with the "log" command)
  struct LogEntry { int16_t err10; int16_t vL; int16_t vR; uint8_t phase; uint8_t nOn; };
  int logCount();
  const LogEntry &logAt(int i);
}
