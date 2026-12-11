#include "app.h"
#include "config.h"
#include "settings.h"
#include "sensors.h"
#include "motors.h"
#include "buzzer.h"
#include "ui.h"
#include "console.h"

namespace App {

static Mode m = MENU;
static uint32_t modeMs = 0;
static StopReason lastReason = STOP_NONE;
static float lastSecs = 0, lastDist = 0;

// arming
static bool needLift = false; static uint32_t liftMs = 0, validMs = 0;
static int32_t armCntL = 0, armCntR = 0;
static int resumeCP = -1;          // plan checkpoint to resume from after a stop (-1 = use S.startCP)
static int resumeJ = -1;           // junction index to resume from after a stop (-1 = from resumeCP/startCP)
static int runStartJ = 0;          // junction index the current run started at
static bool retryArm = false;      // armed for a RETRY: quicker start
static uint32_t countdownEnd = 0, nextBeep = 0;

// tests
static int mtStep = 0; static int32_t mtDelta[4]; static int32_t mtStart = 0;
static int ffState = 0;
static int calPhase = 0; static uint32_t calPhaseMs = 0;
static uint32_t manualEnd = 0; static int manL = 0, manR = 0; static float manVL = 0, manVR = 0;

// surface
static uint32_t surfAcc[NUM_SENSORS]; static int surfN = 0; static int surfIdx = -1;
static uint16_t surf[3][NUM_SENSORS]; static bool surfHave[3] = {false, false, false};

Mode mode() { return m; }
void setMode(Mode nm) {
  m = nm; modeMs = millis();
  UI::modeChanged();
}

static void motorsOff() { Motors::stop(); Motors::coast(); }

void requestRun() {
  if (!S.calValid) { UI::message("Calibrate first!"); Buzzer::play(Buzzer::ERROR); return; }
  clearResume();
  setMode(READY);
}

void startCountdown(uint16_t ms) {
  countdownEnd = millis() + ms; nextBeep = millis();
  setMode(COUNTDOWN);
}

void arm(bool lift) {
  needLift = lift; retryArm = lift; liftMs = 0; validMs = 0;
  Motors::coast();
  Motors::resetCounts(); armCntL = 0; armCntR = 0;
  Buzzer::play(Buzzer::ARMED);
  setMode(ARMED);
  out.print(F("ARMED: place the robot on the line"));
  if (S.nudgeStart) out.print(F(" or turn a wheel backwards"));
  out.print(F(" to start (junction ")); out.print(startJunction()); out.println(')');
}

int startCheckpoint() { return resumeCP >= 0 ? resumeCP : S.startCP; }
int startJunction() { return resumeJ >= 0 ? resumeJ : Plan::cpJunction(startCheckpoint()); }
void clearResume() { resumeCP = -1; resumeJ = -1; }

static void beginRun() {
  runStartJ = startJunction();
  Follower::start(runStartJ);
  Motors::enable(true);
  Buzzer::play(Buzzer::GO);
  setMode(RUN);
}

void stopRun(StopReason r) {
  bool wasRunning = m == RUN;
  Motors::stop();
  lastReason = r;
  if (wasRunning) {
    lastSecs = Follower::runSeconds(); lastDist = Motors::distMM();
    // (also after "finish": a robot lifted mid-run reads all black like the finish box. A fresh
    // run from START is recognised at the start instead: nudge-started inside the black START box.)
    {
      // RETRY: the referee puts the robot back on the last red checkpoint line it passed. The plan
      // resumes at the junction count we had there: the latest of this run's start, the last red
      // line the sensors saw, and the last 'C' marker in the plan.
      resumeCP = Follower::lastPlanCP();
      int j = max(runStartJ, Plan::cpJunction(resumeCP));
      if (Follower::lastRedJunction() >= 0) j = max(j, Follower::lastRedJunction());
      resumeJ = j;
    }
    Buzzer::play(r == STOP_FINISH ? Buzzer::FINISH : r == STOP_BATTERY ? Buzzer::BATTERY :
                 r == STOP_USER ? Buzzer::OK : r == STOP_STALL ? Buzzer::ERROR : Buzzer::LOST);
    out.print(F("STOP: ")); out.print(stopReasonName(r));
    out.print(F("  t=")); out.print(lastSecs, 2); out.print(F(" s  dist="));
    out.print(lastDist, 0); out.print(F(" mm  checkpoints=")); out.println(Follower::checkpoints());
  }
  setMode(STOPPED);
}

StopReason lastStop() { return lastReason; }
float lastRunSeconds() { return lastSecs; }
float lastRunDist() { return lastDist; }

void startCal(bool automatic) {
  Sensors::calStart();
  calPhase = 0; calPhaseMs = millis();
  if (automatic) { Motors::enable(true); Motors::resetCounts(); }
  setMode(automatic ? CAL_AUTO : CAL_HAND);
}

int finishCal() {
  motorsOff();
  int good = Sensors::calFinish();
  if (good) Buzzer::play(Buzzer::OK); else Buzzer::play(Buzzer::ERROR);
  out.print(F("Calibration: ")); out.print(good); out.println(F("/16 channels OK"));
  for (int i = 0; i < NUM_SENSORS; i++) {
    out.print(i + 1); out.print(':'); out.print(Sensors::calLo[i]); out.print('-');
    out.print(Sensors::calHi[i]); out.print(i == 15 ? '\n' : ' ');
  }
  setMode(SENSORS);
  return good;
}

void startMotorTest() {
  mtStep = -1; for (int i = 0; i < 4; i++) mtDelta[i] = 0;
  Motors::resetCounts(); Motors::enable(true);
  mtStart = Motors::countL();
  setMode(MOTOR_TEST);
}
int motorTestStep() { return mtStep; }
int32_t motorTestDelta(int i) { return mtDelta[i]; }

void startFFCal() { ffState = 0; Motors::resetCounts(); Motors::enable(true); setMode(FF_CAL); }
int ffCalState() { return ffState; }

void surfaceCapture(int idx) {
  for (int i = 0; i < NUM_SENSORS; i++) surfAcc[i] = 0;
  surfN = 0; surfIdx = idx;
}
bool surfaceHave(int idx) { return surfHave[idx]; }
uint16_t surfaceRaw(int idx, int ch) { return surf[idx][ch]; }
int surfaceCapturing() { return surfIdx; }
void surfaceReset() { surfHave[0] = surfHave[1] = surfHave[2] = false; surfIdx = -1; }
float surfaceRedRatio() {
  if (!surfHave[0] || !surfHave[1] || !surfHave[2]) return -1;
  float sum = 0; int n = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    float w = surf[0][i], b = surf[1][i], r = surf[2][i];
    if (w - b < 200) continue;
    sum += (r - b) / (w - b); n++;
  }
  return n ? sum / n : -1;
}
void surfaceApply() {
  float r = surfaceRedRatio();
  if (r < 0) return;
  float nv = (1.0f - r) * 1000.0f;   // where red lands on the 0..1000 scale (1000 = black)
  S.cpLo = constrain(nv - 150, 0.0f, 1000.0f);
  S.cpHi = constrain(nv + 150, 0.0f, 1000.0f);
}

void manualPwm(int l, int r, uint32_t ms) {
  manL = l; manR = r; manualEnd = millis() + ms;
  Motors::enable(true); Motors::setPwm(l, r);
  setMode(MANUAL_PWM);
}
void manualSpeed(float l, float r, uint32_t ms) {
  manVL = l; manVR = r; manualEnd = millis() + ms;
  Motors::enable(true); Motors::clearFault(); Motors::setSpeed(l, r);
  setMode(MANUAL_SPEED);
}

void tick(float dt) {
  uint32_t now = millis();
  uint32_t t = now - modeMs;
  // stall cut-out in a test mode (in RUN the run stops with "STALLED" instead)
  static bool stallSeen = false;
  if (Motors::stalled() && m != RUN) {
    if (!stallSeen) {
      stallSeen = true;
      Buzzer::play(Buzzer::ERROR);
      out.println(F("STALL: a wheel was driven hard but didn't turn for 0.3 s. Motors cut. "
                    "Check the wheels turn freely and the motor/encoder cable is plugged in."));
      if (m == MANUAL_PWM || m == MANUAL_SPEED) { motorsOff(); setMode(MENU); }
    }
  } else if (!Motors::stalled()) stallSeen = false;
  switch (m) {
    case CAL_HAND:
      Sensors::calUpdate();
      if (t > 20000) finishCal();
      break;

    case CAL_AUTO: {
      Sensors::calUpdate();
      // Pivot right, left, right, left, then back to the start angle, so the line passes under
      // every sensor. Each swing ends when the left wheel has rolled calSweepMM (encoders), or
      // after 1.2 s without encoders.
      static const int8_t target[] = {1, -1, 1, -1, 0};
      int &phase = calPhase; uint32_t &phaseMs = calPhaseMs;
      if (phase >= 5) { finishCal(); break; }
      float dL = Motors::countL() * Motors::mmPerCount();
      float goal = target[phase] * S.calSweepMM;
      int dir = phase == 0 ? 1 : (target[phase] > target[phase - 1] ? 1 : -1);
      bool reached = dir > 0 ? dL >= goal : dL <= goal;
      if (reached || now - phaseMs > (phase == 0 || phase == 4 ? 700u : 1200u)) { phase++; phaseMs = now; break; }
      int p = (int)S.calPwm;
      Motors::setPwm(dir * p, -dir * p);
      break;
    }

    case ARMED: {
      const LineInfo li = Follower::analyze(0, BRANCH_STRAIGHT);
      if (needLift) {                         // must see "not on a line" first (picked up)
        if (!li.valid) { if (!liftMs) liftMs = now; if (now - liftMs > 300) needLift = false; }
        else liftMs = 0;
        break;
      }
      if (li.valid) {
        if (!validMs) validMs = now;
        // a RETRY starts faster: on the line for 0.4 s, then 0.3 s (the first start keeps 1 s + 0.6 s)
        if (now - validMs > (retryArm ? 400u : 1000u)) { Buzzer::play(Buzzer::START); startCountdown(retryArm ? 300 : 600); }
      } else validMs = 0;
      // start box: everything is black, so "placed on the line" can't trigger. Turning either
      // wheel backwards by about 1/8 turn by hand starts the run instead.
      if (S.nudgeStart) {
        int32_t th = (int32_t)(S.cpr / 8);
        if (Motors::countL() < armCntL - th || Motors::countR() < armCntR - th) {
          // inside the black START box = a fresh run from the start of the plan; on a line = RETRY
          if (li.allOn) clearResume();
          Buzzer::play(Buzzer::START); startCountdown(retryArm && !li.allOn ? 300 : 1000);
        }
      }
      break;
    }

    case COUNTDOWN:
      if ((int32_t)(now - nextBeep) >= 0 && countdownEnd - now > 900) {
        Buzzer::play(Buzzer::CLICK); nextBeep = now + 1000;
      }
      if ((int32_t)(now - countdownEnd) >= 0) beginRun();
      break;

    case RUN: {
      StopReason r = Motors::stalled() ? STOP_STALL : Follower::tick(dt);
      if (r != STOP_NONE) stopRun(r);
      else if (S.telemetry) {
        static uint8_t div = 0;
        if (++div >= 10) { div = 0; Console::telemetry(); }
      }
      break;
    }

    case MOTOR_TEST: {
      // 2 s to lift the wheels, then each step: 900 ms drive at 30 %, 400 ms rest
      if (t < 2000) { Motors::setPwm(0, 0); mtStep = -1; break; }
      t -= 2000;
      int step = t / 1300; int phase = t % 1300;
      if (step >= 4) { motorsOff(); mtStep = 4; break; }
      int32_t c = step < 2 ? Motors::countL() : Motors::countR();
      if (step != mtStep) { mtStep = step; mtStart = c; }
      if (phase < 900) {
        int p = (step % 2 == 0) ? 300 : -300;
        if (step < 2) Motors::setPwm(p, 0); else Motors::setPwm(0, p);
        mtDelta[step] = c - mtStart;
      } else Motors::setPwm(0, 0);
      break;
    }

    case FF_CAL: {
      static float sumL, sumR; static int n;
      if (t < 2000) { Motors::setPwm(0, 0); break; }    // time to lift the wheels
      t -= 2000;
      if (t < 800) { Motors::setPwm(500, 500); sumL = sumR = 0; n = 0; }
      else if (t < 1800) { Motors::setPwm(500, 500); sumL += Motors::speedL(); sumR += Motors::speedR(); n++; }
      else if (ffState == 0) {
        motorsOff();
        float vl = n ? sumL / n : 0, vr = n ? sumR / n : 0;
        float c = Battery::comp();
        if (vl > 50 && vr > 50) {
          S.ffL = 500.0f / (vl * c); S.ffR = 500.0f / (vr * c);
          ffState = 1; Buzzer::play(Buzzer::OK);
        } else { ffState = -1; Buzzer::play(Buzzer::ERROR); }
        out.print(F("FF cal: vL=")); out.print(vl, 0); out.print(F(" vR=")); out.print(vr, 0);
        out.print(F(" mm/s -> ffl=")); out.print(S.ffL, 3); out.print(F(" ffr=")); out.println(S.ffR, 3);
        if (ffState < 0) out.println(F("FF cal failed: no encoder speed (check wiring / cpr)"));
      }
      break;
    }

    case SURFACE:
    case SENSORS:
      if (surfIdx >= 0) {
        for (int i = 0; i < NUM_SENSORS; i++) surfAcc[i] += Sensors::raw[i];
        if (++surfN >= 128) {
          for (int i = 0; i < NUM_SENSORS; i++) surf[surfIdx][i] = surfAcc[i] / surfN;
          surfHave[surfIdx] = true;
          Console::printSurface(surfIdx);
          surfIdx = -1;
          Buzzer::play(Buzzer::OK);
        }
      }
      break;

    case MANUAL_PWM:
    case MANUAL_SPEED:
      if ((int32_t)(now - manualEnd) >= 0) { motorsOff(); setMode(MENU); out.println(F("motor test timeout")); }
      else if (m == MANUAL_SPEED) Motors::setSpeed(manVL, manVR);
      break;

    default: break;
  }
}

void slowUpdate() {
  // battery guard
  static uint32_t lowMs = 0, lastWarn = 0;
  if (Battery::present()) {
    float v = Battery::volts();
    if (v < VBAT_CUTOFF) {
      if (!lowMs) lowMs = millis();
      if (millis() - lowMs > 2000 && (m == RUN || m == COUNTDOWN || m == ARMED)) stopRun(STOP_BATTERY);
    } else lowMs = 0;
    // warn only after 2 s below the threshold: switching on/off passes through it for a moment
    static uint32_t warnMs = 0;
    if (v < VBAT_WARN) { if (!warnMs) warnMs = millis(); } else warnMs = 0;
    if (warnMs && millis() - warnMs > 2000 && m != RUN && millis() - lastWarn > 20000) {
      lastWarn = millis(); Buzzer::play(Buzzer::BATTERY);
    }
  }

  // display plugged / unplugged
  bool disp = UI::present();
  static bool lastDisp = disp;
  if (disp != lastDisp) {
    lastDisp = disp;
    if (!disp) {
      // unplugging the display = "arm" when we're idle and calibrated
      if ((m == READY || m == MENU || m == STOPPED) && S.calValid && S.autoArm) arm(m == STOPPED);
      else if (m == SENSORS || m == CAL_HAND) setMode(MENU);
    } else if (m == ARMED) setMode(MENU);    // display back on: cancel arming
  }

  // after a stop with no display: re-arm for the retry (pick up, place at the checkpoint)
  // The plan resumes at the last plan checkpoint ('C') the robot passed.
  if (m == STOPPED && !disp && S.autoArm && S.calValid && lastReason != STOP_BATTERY &&
      millis() - modeMs > 500) arm(true);
}

}  // namespace App
