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
    case STOP_STALL: return "STALLED";
    default: return "-";
  }
}

// ------------------------------------------------------------------ plan
namespace Plan {
static bool isMove(char c) { return c == 'S' || c == 'L' || c == 'R' || c == 'O' || c == 'Q'; }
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
static const float HOLD_MM = 120.0f;       // straight-through edge tracking uses the plain line seen this recently
static const float RED_LATCH_MM = 40.0f;   // after the centre leaves a red band the curved wing tips are still on it

static LineInfo li;
static Phase ph = FOLLOW;
static float lastPos = 0, err = 0, errPrev = 0, dFilt = 0, integ = 0;
static float ramp = 0;
static float lastSeenDist = 0; static uint32_t lastSeenMs = 0;
static int sideHint = 0; static float hintDist = 0;
static float allOnDist = 0; static uint32_t allOnMs = 0;
static float cpBand = 0, cpLastDist = -1000;
static int cpCount = 0;
static int cpJunc = -1;             // junction index when the last red checkpoint was crossed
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
// v0.5 dashed curves: heading samples every 10 mm on plain line, so a gap keeps turning at the same rate
static const int CURV_N = 8;
static float lastGapDist = -1000;   // where the last gap was: dashed sections are taken at cornerSpeed
static float curvHist[CURV_N]; static int curvN = 0; static float curvD = 0, gapCurv = 0;

static float rotDeg() {   // robot heading change since resetCounts(), from the encoders (+ = right)
  return (Motors::countL() - Motors::countR()) * Motors::mmPerCount() / TRACK_WIDTH_MM * 57.29578f;
}
static bool encOK() { return S.speedMode == SPEED_ENCODER && !Motors::encoderFault(); }

// v0.4 junction confirmation: a wide region only becomes a junction if it really branches
static bool pend = false, epiJ = false; static float b2 = 0;
// v0.4 odometry (encoders only): x/y in mm, th in rad, + = turning right
static float ox = 0, oy = 0, oth = 0, dth = 0, pL = 0, pR = 0, trailD = 0;
static const int TRAIL_N = 12;
static float trailX[TRAIL_N], trailY[TRAIL_N]; static int trailN = 0;
// v0.4 junction memory for dead-end recovery ("I was here; these branches are still unexplored")
struct Junc { float x, y, home; float open[3]; uint8_t nOpen; int16_t idx; };
static const int JMAX = 32;
static Junc juncs[JMAX]; static int nJ = 0;
static bool back = false; static float backDist = 0;
static float srot = 0, lossH = 0, lossX = 0, lossY = 0;
static const float DEAD_OFF_MM = 35.0f;  // a dead end retraces the same line; a hairpin comes back on a parallel one
static bool reacq = false; static float reX = 0, reY = 0, reD = 0, reH0 = 0;
static bool hasTarget = false; static float moveTarget = 0;
static int lastRecovery = -1;      // junction index of the last dead-end recovery
// v0.5 red lines / forks / bars
static float redUntil = -1000; static bool redLatch = false;
static float thrLo = 0, thrHi = 0, thrD = -1000; static bool thrOK = false;   // through-line edges on the last plain line
static float plainHead = 0, plainPos = 0;
static float barDist = -1000;
static float cornerRot = 0;          // heading when the current corner was latched
// v0.6 squiggles: a swing to one side then the other within 250 mm = wavy line, slow to wigSpeed for 300 mm
static float wigUntil = -1000, wigD = -1000; static int wigSide = 0;
// v0.6 planned loops (plan O / Q): drive the axle onto the loop's crossing, then spin 360 deg on the encoders
static int loopPh = 0, loopDir = -1; static float loopD = 0, loopHead = 0, loopRot0 = 0, loopRun = 172;

static float angDiff(float a, float b) { return fabsf(atan2f(sinf(a - b), cosf(a - b))); }
static float sAng(float a, float b) { return atan2f(sinf(a - b), cosf(a - b)); }

static void odometry(float dist) {
  float k = Motors::mmPerCount();
  float l = Motors::countL() * k, r = Motors::countR() * k;
  float dl = l - pL, dr = r - pR; pL = l; pR = r;
  float c = 0.5f * (dl + dr);
  dth = (dl - dr) / TRACK_WIDTH_MM; oth += dth;
  ox += c * cosf(oth); oy += c * sinf(oth);
  if (fabsf(dist - trailD) >= 10) {
    trailD = dist;
    if (trailN == TRAIL_N) {
      memmove(trailX, trailX + 1, sizeof(float) * (TRAIL_N - 1));
      memmove(trailY, trailY + 1, sizeof(float) * (TRAIL_N - 1));
      trailN--;
    }
    trailX[trailN] = ox; trailY[trailN] = oy; trailN++;
  }
}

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
  // checkpoint grey band on the 8 centre sensors
  for (int i = 4; i < 12; i++)
    if (!Sensors::dead[i] && Sensors::val[i] >= S.cpLo && Sensors::val[i] <= S.cpHi) r.grey++;
  for (int i = 0; i < NUM_SENSORS; i++) {
    v[i] = inverted ? 1000 - Sensors::val[i] : Sensors::val[i];
    on[i] = !Sensors::dead[i] && v[i] > S.thresh;
    if (!Sensors::dead[i]) good++;
  }
  // v0.5 red checkpoint lines read in the grey band (cpLo..cpHi), the black line above cpHi. A grey
  // reading only counts as line when a neighbour is really black (the edge of a black line); other grey
  // is red and is dropped, so a red line can't look like a junction, a finish box or a line end.
  // Applied over a red band (grey across the centre) and for RED_LATCH_MM after it (the wing tips sit behind).
  if (S.cpEnable && !inverted && (r.grey >= S.cpCount || redLatch)) {
    bool blk[NUM_SENSORS];
    for (int i = 0; i < NUM_SENSORS; i++) blk[i] = !Sensors::dead[i] && v[i] > S.cpHi;
    for (int i = 0; i < NUM_SENSORS; i++) {
      if (!on[i] || blk[i]) continue;
      bool nb = (i > 0 && blk[i - 1]) || (i < NUM_SENSORS - 1 && blk[i + 1]);
      if (!nb) { on[i] = false; v[i] = 0; }
    }
  }
  for (int i = 0; i < NUM_SENSORS; i++) if (on[i]) r.nOn++;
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
  r.spanL = Sensors::posX[b[0].l]; r.spanR = Sensors::posX[b[nb - 1].r];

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
  // v0.5 straight on past a branch that leaves from one side (a shallow Y, the strokes of the "2026"
  // digits): ride the edge of the through-line that stays where it was on the plain line. Holding
  // `last` has no feedback and the robot slides into the fork. Not for a bar across the whole row.
  bool haveThr = false; float thr = 0;
  if (policy == BRANCH_STRAIGHT && !inverted && thrOK && width > FAT_MM && !(r.spanL <= -40 && r.spanR >= 40)) {
    float w = thrHi - thrLo;
    if (fabsf(hi - thrHi) <= 8 && lo < thrLo - 10) { haveThr = true; thr = hi - 0.5f * w; thrHi = hi; thrLo = hi - w; }
    else if (fabsf(lo - thrLo) <= 8 && hi > thrHi + 10) { haveThr = true; thr = lo + 0.5f * w; thrLo = lo; thrHi = lo + w; }
    else r.hold = true;          // can't tell which edge is the through-line yet: hold the heading (encoders)
  }
  if (nb == 1 && width <= 16) { thrLo = lo; thrHi = hi; r.plain = true; }
  // two tiny regions (2-3 sensors) are the curved wing passing a line end or dash end, not a branch
  r.wide = width >= WIDE_MM || (nb > 1 && r.nOn >= 4);
  if (width >= WIDE_MM) {
    bool extL = lo < last - 20, extR = hi > last + 20;
    r.wideSide = extL && extR ? 2 : extL ? -1 : extR ? 1 : 0;
    if (policy == BRANCH_LEFT) r.pos = lo + EDGE_MM;
    else if (policy == BRANCH_RIGHT) r.pos = hi - EDGE_MM;
    else r.pos = haveThr ? thr : constrain(last, lo + EDGE_MM, hi - EDGE_MM);   // straight through
  } else {
    // Wider than a plain line (a branch starting to merge or split): when going straight, don't
    // let the extra width pull the centroid toward the branch, stay where the line was.
    if (haveThr) r.pos = thr;
    else if (width > FAT_MM && policy == BRANCH_STRAIGHT) r.pos = constrain(last, lo + EDGE_MM, hi - EDGE_MM);
    else r.pos = p.c;
    if (nb > 1) r.wideSide = pick == 0 ? 1 : (pick == nb - 1 ? -1 : 2);  // other branch side
  }
  r.valid = nb == 1 && width < WIDE_MM && fabsf(p.c) < 15 && r.nOn <= 4;
  return r;
}

// One confirmed junction. Normally: the plan move. Right after a dead end: an unexplored branch.
static char junctionEvent(const LineInfo &l) {
  const float H = PI / 2;
  if (back) {
    back = false;
    // (if no remembered junction is close, it was not a real dead end or odometry drifted: use the plan)
    // the junction we passed on the way in = the stored one closest to where the sensor row is now
    float sx = ox + SENSOR_ARM_MM * cosf(oth), sy = oy + SENSOR_ARM_MM * sinf(oth);
    int J = -1; float best = 250;
    for (int k = nJ - 1; k >= 0; k--) {
      float d = hypotf(juncs[k].x - sx, juncs[k].y - sy);
      if (d < best) { best = d; J = k; }
    }
    if (J >= 0) {
      char a = 'S';
      Junc &q = juncs[J];
      int pick = -1;
      for (int i = 0; i < q.nOpen; i++)
        if (angDiff(q.open[i], oth + PI) > PI / 3) { pick = i; break; }   // not the spur we came back on
      float target = q.home;                                            // all explored: go home
      if (pick >= 0) {
        target = q.open[pick];
        for (int i = pick; i < q.nOpen - 1; i++) q.open[i] = q.open[i + 1];
        q.nOpen--;
      }
      float rel = sAng(target, oth);
      a = rel < -PI / 4 ? 'L' : rel > PI / 4 ? 'R' : 'S';
      moveTarget = target; hasTarget = true;
      jIdx = q.idx + 1;              // the plan carries on as if we had turned here the first time
      nJ = J + 1;                    // forget the junctions on the dead-end spur
      lastRecovery = q.idx;
      return a;
    }
  }
  char a = Plan::action(jIdx);
  if (!a) a = 'S';
  Junc q;
  q.x = ox + SENSOR_ARM_MM * cosf(oth); q.y = oy + SENSOR_ARM_MM * sinf(oth);
  q.home = oth + PI; q.idx = jIdx; q.nOpen = 0;
  if ((l.wideSide == -1 || l.wideSide == 2) && a != 'L') q.open[q.nOpen++] = oth - H;
  if ((l.wideSide == 1 || l.wideSide == 2) && a != 'R') q.open[q.nOpen++] = oth + H;
  if (a != 'S') q.open[q.nOpen++] = oth;           // straight on may exist too
  if (nJ == JMAX) { memmove(juncs, juncs + 1, sizeof(Junc) * (JMAX - 1)); nJ--; }
  juncs[nJ++] = q;
  jIdx++;
  hasTarget = false;
  return a;
}

// Dead end = the line ended, the robot pivoted (SEARCH or TURN), and the line it found again leads
// back the way it came: heading 120 mm after finding it vs heading before losing it > deadAng.
static void deadEndWatch(float dist, Phase was, Phase now_) {
  if (!S.deadEnd || Motors::encoderFault()) { reacq = false; back = false; return; }
  bool pivotNow = now_ == SEARCH || now_ == TURN, pivotWas = was == SEARCH || was == TURN;
  if (pivotNow && !pivotWas) {
    srot = 0;
    lossH = trailN > 6 ? atan2f(oy - trailY[trailN - 7], ox - trailX[trailN - 7]) : oth;
    lossX = ox; lossY = oy;
  }
  if (pivotNow) srot += fabsf(dth);
  if (now_ == FOLLOW && pivotWas && srot > PI / 2) { reacq = true; reX = ox; reY = oy; reD = dist; reH0 = lossH; }
  if (reacq && now_ == FOLLOW && fabsf(dist - reD) > 120) {
    float h = atan2f(oy - reY, ox - reX);
    float off = fabsf((ox - lossX) * sinf(reH0) - (oy - lossY) * cosf(reH0));   // sideways from the old line
    if (angDiff(h, reH0) > S.deadAng * DEG_TO_RAD && off < DEAD_OFF_MM) { back = true; backDist = dist; Buzzer::play(Buzzer::CHECKPOINT); }
    reacq = false;
  }
  if (back && fabsf(dist - backDist) > 3000) back = false;   // never found the junction: give up
}

// Inside the black boxes the line is white. Switch when nearly everything is dark but a narrow
// light strip remains; switch back when nearly everything is light again.
static void updateInversion(float dd) {
  if (!S.autoInvert) { inv = false; return; }
  int dark = 0, good = 0, grey = 0;
  float darkTh = S.thresh;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (Sensors::dead[i]) continue;
    good++;
    if (Sensors::val[i] > darkTh) { dark++; if (Sensors::val[i] <= S.cpHi) grey++; }
  }
  int light = good - dark;
  if (!inv) {
    // a black box is really black: mostly grey-band "dark" is a red checkpoint line, not a box
    bool cand = dark >= good - 4 && light >= 1 && light <= 4 && !(S.cpEnable && grey >= 5);
    if (cand) {
      // the light strip must be ONE strip where the line was. Entering the finish box with a curved
      // wing leaves the two outer ends light for a moment: that is not a white line.
      int first = -1, last = -1, runs = 0; bool prevL = false;
      for (int i = 0; i < NUM_SENSORS; i++) {
        bool L = !Sensors::dead[i] && Sensors::val[i] <= darkTh;
        if (L && !prevL) runs++;
        if (L) { if (first < 0) first = i; last = i; }
        prevL = L;
      }
      cand = !(first == 0 && last == NUM_SENSORS - 1 && runs > 1);
    }
    if (cand) { invCand += dd + 0.2f; if (invCand > 15) { inv = true; invCand = 0; } }
    else invCand = 0;
  } else {
    bool back = dark <= 4;               // mostly white floor again
    if (back) { invCand += dd + 0.2f; if (invCand > 10) { inv = false; invCand = 0; } }
    else invCand = 0;
  }
}

// v0.6 planned loop: phase 1 drives straight (heading hold) until the axle is over the crossing, phase 2 spins 360 deg
static const uint32_t LOOP_MAX_MS = 6000;
static uint32_t loopMs = 0;

static void loopTick(uint32_t now, float dist) {
  ph = LOOP; lastSeenMs = now; lastSeenDist = dist; pend = false; corner = 0; sideHint = 0;
  bool bail = Motors::encoderFault() || now - loopMs > LOOP_MAX_MS;   // no encoders = no angle: give up, keep following
  if (bail) loopPh = 3;
  if (loopPh == 1) {
    if (dist - loopD < loopRun) {
      float e = constrain((loopHead - rotDeg()) * GAP_HEAD_K, -20.0f, 20.0f);
      float v = min(max(ramp, 150.0f), S.cornerSpeed), u = S.kp * e;
      Motors::setSpeed(v + u, v - u);
      return;
    }
    loopPh = 2; loopRot0 = rotDeg();
  }
  float turned = fabsf(rotDeg() - loopRot0);
  if (!bail && turned < 360.0f - S.loopLead) {
    float v = turned > 300 ? max(120.0f, 0.6f * S.searchSpeed) : S.searchSpeed;   // ease off for the last 60 deg
    Motors::setSpeed(loopDir * v, -loopDir * v);
    return;
  }
  // Coil chain: the next plan entry is a loop too, so the next curl is loopPitch further on. Its crossing is already
  // behind the sensor row and can't be seen as a junction: count it here, drive one pitch on the old heading, loop again.
  char nx = Plan::action(jIdx);
  if (!bail && (nx == 'O' || nx == 'Q') && S.loopPitch > 0) {
    jIdx++;
    loopDir = nx == 'O' ? -1 : 1; loopPh = 1; loopD = dist; loopRun = S.loopPitch; loopMs = now;
    loopHead += roundf((rotDeg() - loopHead) / 360.0f) * 360.0f;   // same heading as before, one turn on
    return;
  }
  // done: line following again, slowly, with fresh junction state (the next coil may already be under the row)
  loopPh = 0; ph = FOLLOW; lastPos = 0; err = errPrev = 0; integ = dFilt = 0;
  ramp = min(ramp, S.cornerSpeed); inWide = false; wideEndDist = dist - S.jGapMM - 1; plainDist = 0;
  curvN = 0; gapCurv = 0; gapHead = rotDeg();
  Motors::setSpeed(0, 0);
}

void start(int startJunction) {
  ph = FOLLOW; lastPos = 0; err = errPrev = dFilt = integ = 0; ramp = 0;
  Motors::resetCounts(); Motors::clearFault();
  prevDist = 0; lastSeenDist = 0; lastSeenMs = millis();
  sideHint = 0; hintDist = 0; allOnDist = 0; allOnMs = 0;
  cpBand = 0; cpLastDist = -1000; cpCount = 0; cpJunc = -1;
  jIdx = startJunction; inWide = false; wideEndDist = -1000; move = 0; moveUntil = 0;
  inv = false; invCand = 0; plainDist = 0;
  corner = 0; cornerDist = 0; cornerPlain = 0; lastSides = 0;
  turnDir = 0; turnFlips = 0; turnStartRot = 0; turnStartMs = 0; gapHead = 0;
  curvN = 0; curvD = 0; gapCurv = 0; lastGapDist = -1000;
  pend = epiJ = false; b2 = 0;
  ox = oy = oth = dth = pL = pR = trailD = 0; trailN = 0; nJ = 0;
  back = false; srot = 0; reacq = false; hasTarget = false; lastRecovery = -1;
  redUntil = -1000; redLatch = false; thrLo = thrHi = 0; thrD = -1000; thrOK = false;
  plainHead = plainPos = 0; barDist = -1000; cornerRot = 0;
  wigUntil = wigD = -1000; wigSide = 0; loopPh = 0;
  startMs = millis();
  logN = 0; logDiv = 0;
}

StopReason tick(float dt) {
  uint32_t now = millis();
  float dist = Motors::distMM();
  float dd = fabsf(dist - prevDist); prevDist = dist;
  Phase phWas = ph;

  updateInversion(dd);

  // junction events: a new wide region after at least jGapMM of plain line
  uint8_t policy = (move && dist < moveUntil) ? (move == 'L' ? BRANCH_LEFT : move == 'R' ? BRANCH_RIGHT : BRANCH_STRAIGHT)
                                              : S.branch;
  redLatch = dist < redUntil;
  thrOK = dist - thrD < HOLD_MM;
  li = analyze(lastPos, policy, inv);
  if (li.grey >= S.cpCount) redUntil = dist + RED_LATCH_MM;
  if (li.plain) { thrD = dist; plainHead = rotDeg(); plainPos = li.pos; }
  odometry(dist);
  float span, speed;   // declared before the gotos below
  if (loopPh) { loopTick(now, dist); goto log; }
  // A junction = a new wide region (after jGapMM of plain line) that really branches: two separate
  // lines for 5 mm, or a span of jSpanMM. Steep curves (the wavy line) and corners don't count.
  if (li.wide && !inWide && !li.allOn && dist - wideEndDist > S.jGapMM) { pend = true; b2 = 0; }
  if (pend && li.blobs >= 2) b2 += dd > 0 ? dd : 0.25f;
  span = li.seen ? li.spanR - li.spanL : 0;
  if (pend && li.wide && !li.allOn && (S.jSpanMM <= 0 || b2 >= 5 || span >= S.jSpanMM)) {
    pend = false; epiJ = true; wigUntil = -1000;   // a junction ends a squiggle zone
    char a = junctionEvent(li);
    if (a == 'O' || a == 'Q') {
      // planned 360 deg loop (coil / "l" loop). The sensor row is 172 mm ahead of the axle and can't trace a
      // 20-50 mm curl, so the robot puts its axle over the loop's crossing and turns a full turn there.
      move = 0; hasTarget = false; loopDir = a == 'O' ? -1 : 1; loopPh = 1; loopD = dist; loopHead = rotDeg(); loopMs = now; loopRun = S.loopFwd;
      loopTick(now, dist); goto log;
    }
    move = a == 'S' ? 0 : a;
    moveUntil = dist + (hasTarget && move ? 400 : S.jHoldMM);
    if (move) {
      policy = move == 'L' ? BRANCH_LEFT : move == 'R' ? BRANCH_RIGHT : BRANCH_STRAIGHT;
      li = analyze(lastPos, policy, inv);     // apply the move on this very tick
    }
  }
  if (li.seen && !li.allOn) lastSides = li.sides;
  if (li.wide) plainDist = 0;
  else if (li.seen) plainDist += dd > 0 ? dd : 0.5f;   // 0.5 mm/tick fallback without encoders
  if (li.wide) inWide = true;
  else if (inWide && li.blobs <= 1) {   // a branch still in view keeps the episode open
    inWide = false;
    if (epiJ) wideEndDist = dist;
    epiJ = false; pend = false;
  }
  // a dead-end recovery turn is held until the robot really points down the new branch
  if (move && hasTarget && angDiff(oth, moveTarget) < 0.2f) moveUntil = min(moveUntil, dist);
  if (move && dist >= moveUntil) { move = 0; hasTarget = false; }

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
    int side = inv ? 0 : li.cornerSide ? li.cornerSide : li.acuteSide ? li.acuteSide : (move == 'L' ? -1 : move == 'R' ? 1 : 0);
    // a bar across the whole row (a T, the capacitor "=" before a gap) is not a corner
    if (li.seen && !li.allOn && li.spanL <= -OUTER_MM && li.spanR >= OUTER_MM) { corner = 0; barDist = dist; }
    else if (side && move != 'S' && dist - barDist > 60) { if (corner != side) cornerRot = rotDeg(); corner = side; cornerDist = dist; cornerPlain = 0; }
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
  } else {
    // drove right through a short finish box (sensors already out the far side): that's a finish too
    if (S.finishMM > 0 && allOnDist > 0.6f * S.finishMM && dist > START_BOX_MM) return STOP_FINISH;
    allOnDist = 0; allOnMs = 0;
  }

  // red checkpoint (grey band across the centre)
  if (S.cpEnable) {
    if (li.grey >= S.cpCount) cpBand += dd + (dd == 0 ? 0.5f : 0);
    else {
      if (cpBand >= S.cpMinMM && dist - cpLastDist > 100) {
        cpCount++; cpJunc = jIdx; cpLastDist = dist; Buzzer::play(Buzzer::CHECKPOINT);
      }
      cpBand = 0;
    }
  }

  speed = 0;
  float vL, vR;
  // Fastest the wheels can really go (85 % PWM, leaving room for the speed loop): `max` or `speed`
  // above it can't be reached and only pins the motors at full PWM with no room to steer.
  float ffMax, vMax;                     // (no initialisers: 'goto log' jumps past here)
  ffMax = max(max(S.ffL, S.ffR), 0.3f);
  vMax = min(S.maxSpeed, 0.85f * PWM_MAX / (ffMax * Battery::comp()));
  ramp = min(min(S.baseSpeed, vMax), ramp + S.accel * dt);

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
    // fork not resolved yet (both edges moved): keep the heading of the plain line before it
    if (li.hold && encOK()) { err = constrain(plainPos + (plainHead - rotDeg()) * GAP_HEAD_K, -20.0f, 20.0f); lastPos = err; }
    speed = ramp * (1.0f - S.turnSlow * min(1.0f, fabsf(err) / 50.0f));
    if (li.wide) speed = min(speed, 0.6f * S.baseSpeed);
    // brake into a remembered corner
    if (corner && (li.cornerSide || li.acuteSide || dist - cornerDist < 80)) speed = min(speed, S.cornerSpeed);
    if (dist - lastGapDist < 250) speed = min(speed, S.cornerSpeed);   // dashed line: slow until 250 mm after the last gap
    // squiggles: the line swings > 18 mm to one side, then to the other within 250 mm. Slow to wigSpeed for 300 mm so the
    // sensor row follows every wave (the referee wants to see the robot zigzag). Not while settling after a junction turn
    // or while driving back from a dead end.
    if (S.wigSpeed > 0 && !li.wide && !move && !back && dist - wideEndDist > 200 && fabsf(li.pos) > 18) {
      int sd = li.pos > 0 ? 1 : -1;
      if (sd != wigSide && dist - wigD < 250) wigUntil = dist + 300;
      if (sd != wigSide || dist - wigD > 250) wigSide = sd;
      wigD = dist;
    }
    if (S.wigSpeed > 0 && dist < wigUntil) speed = min(speed, S.wigSpeed);
    gapHead = rotDeg();
    if (!li.wide) {
      if (fabsf(dist - curvD) >= 10) {
        curvD = dist;
        if (curvN == CURV_N) { memmove(curvHist, curvHist + 1, sizeof(float) * (CURV_N - 1)); curvN--; }
        curvHist[curvN++] = gapHead;
      }
      // deg per mm over the last ~70 mm; capped at a 200 mm radius
      gapCurv = curvN == CURV_N ? constrain((curvHist[CURV_N - 1] - curvHist[0]) / (10.0f * (CURV_N - 1)), -0.29f, 0.29f) : 0;
    } else { curvN = 0; gapCurv = 0; }
  } else if (li.allOn) {
    // box / wide band: hold the heading, slowly
    ph = FOLLOW; err = 0; lastSeenDist = dist; lastSeenMs = now;
    speed = min(ramp, 0.6f * S.baseSpeed);
  } else {
    float since = fabsf(dist - lastSeenDist);
    float gapTime = S.gapMM / max(S.baseSpeed, 100.0f) * 1.5f;
    // the robot already turned most of the way toward the remembered corner: a line end now is a gap (dashes after it)
    bool turned = encOK() && (rotDeg() - cornerRot) * corner > 35 && fabsf(lastPos) < 30;
    if (corner && ph != GAP && !turned) {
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
    bool centred = turned || (fabsf(lastPos) < CENTER_GAP_MM && (sideHint == 0 || plainDist > 40));
    // with working encoders a gap is measured in mm only; without them, also limit by time
    bool inGap = encOK() ? since < S.gapMM : (since < S.gapMM && (now - lastSeenMs) < gapTime * 1000);
    if (ph != SEARCH && centred && inGap) {
      ph = GAP;                      // dashed line / red checkpoint that reads white
      // hold the heading the robot had on the line (encoder difference) instead of driving blind
      // keep the heading the line had, still turning at the rate it was curving (dashed curves)
      err = encOK() ? constrain((gapHead + gapCurv * since - rotDeg()) * GAP_HEAD_K, -20.0f, 20.0f) : 0;
      speed = min(min(ramp, 0.7f * S.baseSpeed), dist - lastGapDist < 250 ? S.cornerSpeed : 1e9f);
      lastGapDist = dist;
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
    u = constrain(u, -vMax, vMax);
    vL = speed + u; vR = speed - u;          // line to the right (+) -> left wheel faster
    float m = max(vL, vR);
    if (m > vMax) { vL -= m - vMax; vR -= m - vMax; }
    float floorV = -0.5f * vMax;
    vL = max(vL, floorV); vR = max(vR, floorV);
    Motors::setSpeed(vL, vR);
  }

log:
  deadEndWatch(dist, phWas, ph);
  // (a stall / encoder fault stops the run in App::tick: Motors::stalled())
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
int lastRedJunction() { return cpJunc; }
int junction() { return jIdx; }
int lastPlanCP() { return Plan::cpAt(jIdx); }
char activeMove() { return move; }
bool backtracking() { return back; }
int lastRecoveryJunction() { return lastRecovery; }
bool inverted() { return inv; }
int logCount() { return logN; }
const LogEntry &logAt(int i) { return logBuf[i]; }

}  // namespace Follower
