#include "follower.h"
#include "config.h"
#include "settings.h"
#include "sensors.h"
#include "motors.h"
#include "buzzer.h"

const char *stopReasonName(StopReason r) {
  switch (r) {
    case STOP_USER: return "stopped";
    case STOP_LOST: return "line lost";
    case STOP_FINISH: return "finish";
    case STOP_LIFTED: return "lifted/all black";
    case STOP_BATTERY: return "battery low";
    case STOP_ENCODER: return "encoder fault";
    default: return "-";
  }
}

// ------------------------------------------------------------------ plan
namespace Plan {
static bool isMove(char c) { return c == 'S' || c == 'L' || c == 'R'; }
char action(int j) {
  int n = 0;
  for (int k = 0; S.plan[k] && k < (int)sizeof(S.plan); k++)
    if (isMove(S.plan[k])) { if (n == j) return S.plan[k]; n++; }
  return 0;
}
int length() {
  int n = 0;
  for (int k = 0; S.plan[k] && k < (int)sizeof(S.plan); k++) if (isMove(S.plan[k])) n++;
  return n;
}
int checkpoints() {
  int c = 0;
  for (int k = 0; S.plan[k] && k < (int)sizeof(S.plan); k++) if (S.plan[k] == 'C') c++;
  return c;
}
int cpJunction(int cp) {
  if (cp <= 0) return 0;
  int n = 0, c = 0;
  for (int k = 0; S.plan[k] && k < (int)sizeof(S.plan); k++) {
    if (isMove(S.plan[k])) n++;
    else if (S.plan[k] == 'C' && ++c == cp) return n;
  }
  return n;   // past the last marker: end of plan
}
int cpAt(int j) {
  int n = 0, c = 0, last = 0;
  for (int k = 0; S.plan[k] && k < (int)sizeof(S.plan); k++) {
    if (isMove(S.plan[k])) n++;
    else if (S.plan[k] == 'C') { c++; if (n <= j) last = c; }
  }
  return last;
}
}  // namespace Plan

// ------------------------------------------------------------------ follower
namespace Follower {

static const float WIDE_MM = 36.0f;        // a 20 mm line spans <= 3 sensors (16 mm)
static const float EDGE_MM = 8.0f;         // aim this far inside the edge of a wide region
static const float FAT_MM = 24.0f;         // a 2 cm line spans at most ~3 sensors (<= 23 mm)
static const float CENTER_GAP_MM = 18.0f;  // line lost while this centred -> treat as a gap
static const float HINT_MM = 150.0f;       // remember a corner side for this far
static const float LIFT_MM = 500.0f;       // all-black this far -> robot was lifted / stuck
static const float LIFT_S = 3.0f;
static const float START_BOX_MM = 500.0f;  // finish box ignored this close to the start
static const float OUTER_MM = 50.0f;       // a region reaching this far out on one side = corner
static const float ACUTE_MM = 36.0f;       // a separate region this far out = acute branch ahead
static const float PLAIN_CLEAR_MM = 40.0f; // this much plain centred line after a corner = it was a T/stub
static const float FRESH_MM = 40.0f;       // a corner seen this recently beats "where the line was last"
static const float GAP_HEAD_K = 2.0f;      // mm of steering per degree of heading drift in a gap
static const float TURN_FLIP_DEG = 230.0f; // pivoted this far without finding the line: try the other way

static LineInfo li;
static Phase ph = FOLLOW;
static float lastPos = 0, err = 0, errPrev = 0, dFilt = 0, integ = 0;
static float ramp = 0;
static float lastSeenDist = 0; static uint32_t lastSeenMs = 0;
static int sideHint = 0; static float hintDist = 0;
static float allOnDist = 0; static uint32_t allOnMs = 0;
static float cpBand = 0, cpLastDist = -1000;
static int cpCount = 0;
static uint32_t startMs = 0;
static float prevDist = 0;
// junctions / plan
static int jIdx = 0;
static bool inWide = false; static float wideEndDist = -1000;
static char move = 0; static float moveUntil = 0;
// inversion
static bool inv = false; static float invCand = 0;
static float plainDist = 0;        // distance on a plain single line since the last wide region
// v0.3 corner memory / turn / gap heading
static int corner = 0; static float cornerDist = 0, cornerPlain = 0;
static int lastSides = 0;
static int turnDir = 0, turnFlips = 0; static float turnStartRot = 0; static uint32_t turnStartMs = 0;
static float gapHead = 0;

static float rotDeg() {   // robot heading change since resetCounts(), from the encoders (+ = right)
  return (Motors::countL() - Motors::countR()) * Motors::mmPerCount() / TRACK_WIDTH_MM * 57.29578f;
}
static bool encOK() { return S.speedMode == SPEED_ENCODER && !Motors::encoderFault(); }

static const int LOG_N = 2000;
static LogEntry logBuf[LOG_N];
static int logN = 0, logDiv = 0;

LineInfo analyze(float last, uint8_t policy, bool inverted) {
  LineInfo r = {};
  r.inverted = inverted;
  struct Blob { int l, r; float c; };
  Blob b[8]; int nb = 0;
  bool on[NUM_SENSORS];
  uint16_t v[NUM_SENSORS];
  int good = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    v[i] = inverted ? 1000 - Sensors::val[i] : Sensors::val[i];
    on[i] = !Sensors::dead[i] && v[i] > S.thresh;
    if (!Sensors::dead[i]) good++;
    if (on[i]) r.nOn++;
  }
  for (int i = 0; i < NUM_SENSORS && nb < 8; ) {
    if (!on[i]) { i++; continue; }
    int l = i; while (i < NUM_SENSORS && on[i]) i++;
    int rr = i - 1;
    // weighted centroid including the neighbours' partial readings
    float sw = 0, sx = 0;
    for (int k = max(0, l - 1); k <= min(NUM_SENSORS - 1, rr + 1); k++) {
      if (Sensors::dead[k]) continue;
      float w = v[k];
      sw += w; sx += w * Sensors::posX[k];
    }
    b[nb++] = { l, rr, sw > 0 ? sx / sw : Sensors::posX[l] };
  }
  r.blobs = nb;
  r.allOn = good > 0 && r.nOn >= good - 1 && r.nOn >= 4;

  // checkpoint grey band on the 8 centre sensors
  for (int i = 4; i < 12; i++)
    if (!Sensors::dead[i] && Sensors::val[i] >= S.cpLo && Sensors::val[i] <= S.cpHi) r.grey++;

  // v0.3 corner evidence
  r.nearC = 999; r.sides = 0; r.cornerSide = 0; r.acuteSide = 0;
  for (int k = 0; k < nb; k++) {
    float c = 0.5f * (Sensors::posX[b[k].l] + Sensors::posX[b[k].r]);
    if (fabsf(c) < fabsf(r.nearC)) r.nearC = c;
    if (c <= -30) r.sides |= 1;
    if (c >= 30) r.sides |= 2;
  }
  if (nb > 0 && !r.allOn) {
    int mainB = 0; float bestD = 1e9f;          // the region holding the current line
    for (int k = 0; k < nb; k++) {
      float lo = Sensors::posX[b[k].l], hi = Sensors::posX[b[k].r];
      float d = last < lo ? lo - last : (last > hi ? last - hi : 0);
      if (d < bestD) { bestD = d; mainB = k; }
    }
    float mlo = Sensors::posX[b[mainB].l], mhi = Sensors::posX[b[mainB].r];
    bool reachL = mlo <= -OUTER_MM && mlo < last - 25, reachR = mhi >= OUTER_MM && mhi > last + 25;
    if (reachL != reachR) r.cornerSide = reachL ? -1 : 1;
    if (nb >= 2 && fabsf(last) < 20) {
      bool l = false, rr = false;
      for (int k = 0; k < nb; k++) {
        if (k == mainB) continue;
        float c = 0.5f * (Sensors::posX[b[k].l] + Sensors::posX[b[k].r]);
        if (c <= -ACUTE_MM) l = true;
        if (c >= ACUTE_MM) rr = true;
      }
      if (l != rr) r.acuteSide = l ? -1 : 1;
    }
  }

  if (nb == 0) { r.seen = false; r.pos = last; return r; }
  r.seen = true;

  // pick a blob
  int pick = 0;
  if (policy == BRANCH_LEFT) pick = 0;
  else if (policy == BRANCH_RIGHT) pick = nb - 1;
  else {
    float best = 1e9f;
    for (int k = 0; k < nb; k++) {
      float lo = Sensors::posX[b[k].l], hi = Sensors::posX[b[k].r];
      float d = last < lo ? lo - last : (last > hi ? last - hi : 0);
      if (d < best) { best = d; pick = k; }
    }
  }
  const Blob &p = b[pick];
  float lo = Sensors::posX[p.l], hi = Sensors::posX[p.r];
  float width = hi - lo;
  r.wide = width >= WIDE_MM || nb > 1;
  if (width >= WIDE_MM) {
    bool extL = lo < last - 20, extR = hi > last + 20;
    r.wideSide = extL && extR ? 2 : extL ? -1 : extR ? 1 : 0;
    if (policy == BRANCH_LEFT) r.pos = lo + EDGE_MM;
    else if (policy == BRANCH_RIGHT) r.pos = hi - EDGE_MM;
    else r.pos = constrain(last, lo + EDGE_MM, hi - EDGE_MM);   // straight through
  } else {
    // Wider than a plain line (a branch starting to merge or split): when going straight, don't
    // let the extra width pull the centroid toward the branch, stay where the line was.
    if (width > FAT_MM && policy == BRANCH_STRAIGHT) r.pos = constrain(last, lo + EDGE_MM, hi - EDGE_MM);
    else r.pos = p.c;
    if (nb > 1) r.wideSide = pick == 0 ? 1 : (pick == nb - 1 ? -1 : 2);  // other branch side
  }
  r.valid = nb == 1 && width < WIDE_MM && fabsf(p.c) < 15 && r.nOn <= 4;
  return r;
}

// Inside the black boxes the line is white. Switch when nearly everything is dark but a narrow
// light strip remains; switch back when nearly everything is light again.
static void updateInversion(float dd) {
  if (!S.autoInvert) { inv = false; return; }
  int dark = 0, good = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (Sensors::dead[i]) continue;
    good++;
    if (Sensors::val[i] > S.thresh) dark++;
  }
  int light = good - dark;
  if (!inv) {
    bool cand = dark >= good - 4 && light >= 1 && light <= 4;
    if (cand) { invCand += dd + 0.2f; if (invCand > 15) { inv = true; invCand = 0; } }
    else invCand = 0;
  } else {
    bool back = dark <= 4;               // mostly white floor again
    if (back) { invCand += dd + 0.2f; if (invCand > 10) { inv = false; invCand = 0; } }
    else invCand = 0;
  }
}

void start(int startJunction) {
  ph = FOLLOW; lastPos = 0; err = errPrev = dFilt = integ = 0; ramp = 0;
  Motors::resetCounts(); Motors::clearFault();
  prevDist = 0; lastSeenDist = 0; lastSeenMs = millis();
  sideHint = 0; hintDist = 0; allOnDist = 0; allOnMs = 0;
  cpBand = 0; cpLastDist = -1000; cpCount = 0;
  jIdx = startJunction; inWide = false; wideEndDist = -1000; move = 0; moveUntil = 0;
  inv = false; invCand = 0; plainDist = 0;
  corner = 0; cornerDist = 0; cornerPlain = 0; lastSides = 0;
  turnDir = 0; turnFlips = 0; turnStartRot = 0; turnStartMs = 0; gapHead = 0;
  startMs = millis();
  logN = 0; logDiv = 0;
}

StopReason tick(float dt) {
  uint32_t now = millis();
  float dist = Motors::distMM();
  float dd = fabsf(dist - prevDist); prevDist = dist;

  updateInversion(dd);

  // junction events: a new wide region after at least jGapMM of plain line
  uint8_t policy = (move && dist < moveUntil) ? (move == 'L' ? BRANCH_LEFT : move == 'R' ? BRANCH_RIGHT : BRANCH_STRAIGHT)
                                              : S.branch;
  li = analyze(lastPos, policy, inv);
  if (li.wide && !li.allOn && !inWide && dist - wideEndDist > S.jGapMM) {
    char a = Plan::action(jIdx);
    move = a ? a : 0;
    moveUntil = dist + S.jHoldMM;
    jIdx++;
    if (move) {
      policy = move == 'L' ? BRANCH_LEFT : move == 'R' ? BRANCH_RIGHT : BRANCH_STRAIGHT;
      li = analyze(lastPos, policy, inv);     // apply the move on this very tick
    }
  }
  if (li.seen && !li.allOn) lastSides = li.sides;
  if (li.wide) plainDist = 0;
  else if (li.seen) plainDist += dd > 0 ? dd : 0.5f;   // 0.5 mm/tick fallback without encoders
  if (li.wide) inWide = true;
  else if (inWide) { inWide = false; wideEndDist = dist; }
  if (move && dist >= moveUntil) move = 0;

  // remember which side a corner/branch went, for searching after the line ends
  if (li.wide && (li.wideSide == -1 || li.wideSide == 1)) { sideHint = li.wideSide; hintDist = dist; }
  if (li.wide && li.wideSide == 2) {
    sideHint = policy == BRANCH_RIGHT ? 1 : (policy == BRANCH_LEFT ? -1 : sideHint);
    hintDist = dist;
  }
  if (move == 'L') { sideHint = -1; hintDist = dist; }
  if (move == 'R') { sideHint = 1; hintDist = dist; }
  if (sideHint && fabsf(dist - hintDist) > HINT_MM && (now - lastSeenMs) < 50) sideHint = 0;

  // corner memory: latched by a one-sided reach to the outer wing, an acute side region, or a plan
  // move. Cleared by plain centred line (it was a T or a stub) or after cornerMM of travel.
  if (ph != TURN) {
    int side = li.cornerSide ? li.cornerSide : li.acuteSide ? li.acuteSide : (move == 'L' ? -1 : move == 'R' ? 1 : 0);
    if (side && move != 'S') { corner = side; cornerDist = dist; cornerPlain = 0; }
    if (corner) {
      if (li.seen && !li.wide && fabsf(li.pos) < 15) cornerPlain += dd;
      else if (li.wide) cornerPlain = 0;
      if (cornerPlain > PLAIN_CLEAR_MM || dist - cornerDist > S.cornerMM) corner = 0;
    }
  }

  // all black: finish box, or lifted
  if (li.allOn) {
    if (!allOnMs) allOnMs = now;
    allOnDist += dd;
    if (S.finishMM > 0 && allOnDist > S.finishMM && dist > START_BOX_MM) return STOP_FINISH;
    if (allOnDist > LIFT_MM || (now - allOnMs) > LIFT_S * 1000) return STOP_LIFTED;
  } else { allOnDist = 0; allOnMs = 0; }

  // red checkpoint (grey band across the centre)
  if (S.cpEnable) {
    if (li.grey >= S.cpCount) cpBand += dd + (dd == 0 ? 0.5f : 0);
    else {
      if (cpBand >= S.cpMinMM && dist - cpLastDist > 100) {
        cpCount++; cpLastDist = dist; Buzzer::play(Buzzer::CHECKPOINT);
      }
      cpBand = 0;
    }
  }

  float speed = 0;
  float vL, vR;
  ramp = min(S.baseSpeed, ramp + S.accel * dt);

  // TURN: pivot toward the remembered corner until the line is near the centre, then restart slowly
  if (ph == TURN) {
    if (li.seen && !li.allOn && fabsf(li.nearC) < S.turnExit) {
      ph = FOLLOW; corner = 0; sideHint = 0; integ = 0; dFilt = 0;
      li.pos = li.nearC; errPrev = li.pos;
      ramp = min(ramp, S.cornerSpeed);
      lastPos = li.pos; lastSeenDist = dist; lastSeenMs = now;
    } else {
      if (li.seen && !li.allOn) lastSeenMs = now;
      float rot = fabsf(rotDeg() - turnStartRot);
      if (encOK() && rot > TURN_FLIP_DEG && turnFlips < 1) { turnDir = -turnDir; turnStartRot = rotDeg(); turnFlips++; }
      if (now - turnStartMs > (uint32_t)((S.lostTimeout + 1.5f) * 1000)) return STOP_LOST;
      // slow the pivot once the line shows up, so it doesn't swing past the centre
      float v = (li.seen && !li.allOn) ? max(120.0f, 0.6f * S.searchSpeed) : S.searchSpeed;
      vL = turnDir * v; vR = -turnDir * v;
      Motors::setSpeed(vL, vR);
      if (li.seen) err = li.pos;
      errPrev = err; ramp = 0;
      goto log;
    }
  }

  if (li.seen && !li.allOn) {
    if (ph == SEARCH) { integ = 0; dFilt = 0; errPrev = li.pos; ramp = min(ramp, S.cornerSpeed); }  // no derivative kick
    ph = FOLLOW;
    lastPos = li.pos; lastSeenDist = dist; lastSeenMs = now;
    err = li.pos;
    speed = ramp * (1.0f - S.turnSlow * min(1.0f, fabsf(err) / 50.0f));
    if (li.wide) speed = min(speed, 0.6f * S.baseSpeed);
    // brake into a remembered corner
    if (corner && (li.cornerSide || li.acuteSide || dist - cornerDist < 80)) speed = min(speed, S.cornerSpeed);
    gapHead = rotDeg();
  } else if (li.allOn) {
    // box / wide band: hold the heading, slowly
    ph = FOLLOW; err = 0; lastSeenDist = dist; lastSeenMs = now;
    speed = min(ramp, 0.6f * S.baseSpeed);
  } else {
    float since = fabsf(dist - lastSeenDist);
    float gapTime = S.gapMM / max(S.baseSpeed, 100.0f) * 1.5f;
    if (corner && ph != GAP) {
      // line ended at a remembered corner: pivot toward it. A corner seen in the last FRESH_MM wins;
      // otherwise go toward the side where the line was last seen.
      ph = TURN; turnFlips = 0; turnStartRot = rotDeg(); turnStartMs = now;
      turnDir = (dist - cornerDist < FRESH_MM) ? corner : lastSides == 1 ? -1 : lastSides == 2 ? 1 : corner;
      vL = turnDir * S.searchSpeed; vR = -turnDir * S.searchSpeed;
      Motors::setSpeed(vL, vR);
      errPrev = err;
      goto log;
    }
    // a corner hint only matters right after the corner; on a plain straight line a gap is a gap
    bool centred = fabsf(lastPos) < CENTER_GAP_MM && (sideHint == 0 || plainDist > 40);
    // with working encoders a gap is measured in mm only; without them, also limit by time
    bool inGap = encOK() ? since < S.gapMM : (since < S.gapMM && (now - lastSeenMs) < gapTime * 1000);
    if (ph != SEARCH && centred && inGap) {
      ph = GAP;                      // dashed line / red checkpoint that reads white
      // hold the heading the robot had on the line (encoder difference) instead of driving blind
      err = encOK() ? constrain((gapHead - rotDeg()) * GAP_HEAD_K, -20.0f, 20.0f) : 0;
      speed = min(ramp, 0.7f * S.baseSpeed);
    } else {
      ph = SEARCH;
      if ((now - lastSeenMs) > S.lostTimeout * 1000 + gapTime * 1000) return STOP_LOST;
      int dir = sideHint ? sideHint : (lastPos < 0 ? -1 : 1);
      vL = dir * S.searchSpeed; vR = -dir * S.searchSpeed;   // pivot toward the line
      Motors::setSpeed(vL, vR);
      errPrev = err;
      goto log;
    }
  }

  {
    float de = (err - errPrev) / dt; errPrev = err;
    dFilt += 0.3f * (de - dFilt);
    integ += err * dt;
    if (S.ki > 0) integ = constrain(integ, -300.0f / S.ki, 300.0f / S.ki);
    float u = S.kp * err + S.ki * integ + S.kd * dFilt;
    u = constrain(u, -S.maxSpeed, S.maxSpeed);
    vL = speed + u; vR = speed - u;          // line to the right (+) -> left wheel faster
    float m = max(vL, vR);
    if (m > S.maxSpeed) { vL -= m - S.maxSpeed; vR -= m - S.maxSpeed; }
    float floorV = -0.5f * S.maxSpeed;
    vL = max(vL, floorV); vR = max(vR, floorV);
    Motors::setSpeed(vL, vR);
  }

log:
  if (Motors::encoderFault() && S.speedMode == SPEED_ENCODER) {
    static bool warned = false;
    if (!warned) { Buzzer::play(Buzzer::ERROR); warned = true; }   // keeps running open loop
  }
  if (++logDiv >= 10 && logN < LOG_N) {    // 50 Hz
    logDiv = 0;
    logBuf[logN++] = { (int16_t)(err * 10), (int16_t)Motors::speedL(), (int16_t)Motors::speedR(),
                       (uint8_t)(ph | (inv ? 0x10 : 0) | (move == 'L' ? 0x20 : move == 'R' ? 0x40 : 0)),
                       (uint8_t)li.nOn };
  }
  return STOP_NONE;
}

Phase phase() { return ph; }
const LineInfo &info() { return li; }
float error() { return err; }
float runSeconds() { return (millis() - startMs) * 1e-3f; }
int checkpoints() { return cpCount; }
int junction() { return jIdx; }
int lastPlanCP() { return Plan::cpAt(jIdx); }
char activeMove() { return move; }
bool inverted() { return inv; }
int logCount() { return logN; }
const LogEntry &logAt(int i) { return logBuf[i]; }

}  // namespace Follower
