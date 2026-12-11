#include "params.h"
#include "settings.h"

static const char *const OFFON[] = {"off", "on"};
static const char *const NOYES[] = {"no", "yes"};
static const char *const BRANCH[] = {"straight", "left", "right"};
static const char *const SPDMODE[] = {"open", "encoder"};
static const char *const LINECOL[] = {"black", "white"};

#define PF(k, l, f, st, lo, hi, d) {k, l, P_FLOAT, &S.f, st, lo, hi, d, nullptr}
#define U(k, l, f, st, lo, hi)    {k, l, P_U8, &S.f, st, lo, hi, 0, nullptr}
#define E(k, l, f, names, n)      {k, l, P_ENUM, &S.f, 1, 0, (n) - 1, 0, names}

const Param PARAMS[] = {
  // line PID
  PF("kp",       "Kp",          kp,          0.5f, 0, 100, 1),
  PF("ki",       "Ki",          ki,          0.5f, 0, 100, 1),
  PF("kd",       "Kd",          kd,          0.01f, 0, 5, 2),
  PF("speed",    "Base speed",  baseSpeed,   25, 0, 2500, 0),
  PF("max",      "Max speed",   maxSpeed,    50, 100, 3000, 0),
  PF("turnslow", "Turn slow",   turnSlow,    0.05f, 0, 0.9f, 2),
  PF("accel",    "Accel",       accel,       250, 250, 20000, 0),
  // line logic
  E("branch",   "Branch",      branch,      BRANCH, 3),
  PF("gap",      "Gap mm",      gapMM,       10, 0, 300, 0),
  PF("finish",   "Finish mm",   finishMM,    10, 0, 500, 0),
  PF("thresh",   "Threshold",   thresh,      25, 100, 900, 0),
  PF("search",   "Search spd",  searchSpeed, 25, 50, 1000, 0),
  PF("lost",     "Lost time s", lostTimeout, 0.1f, 0.2f, 5, 1),
  PF("cornerspd","Corner spd",  cornerSpeed, 25, 100, 2000, 0),
  PF("cornermm", "Corner mem mm",cornerMM,   10, 50, 600, 0),
  PF("turnexit", "Turn exit mm",turnExit,    2, 8, 40, 0),
  E("line",     "Line color",  lineWhite,   LINECOL, 2),
  E("ambient",  "Amb cancel",  ambient,     OFFON, 2),
  E("autoarm",  "Auto arm",    autoArm,     OFFON, 2),
  // plan / track features
  E("autoinv",  "Auto invert", autoInvert,  OFFON, 2),
  E("nudge",    "Nudge start", nudgeStart,  OFFON, 2),
  U("startcp",  "Start at CP", startCP,     1, 0, 20),
  PF("jgap",    "Junct gap mm",jGapMM,      5, 0, 300, 0),
  PF("jhold",   "Move hold mm",jHoldMM,     10, 20, 500, 0),
  PF("jspan",   "Junct span mm",jSpanMM,    4, 0, 136, 0),
  E("deadend",  "Dead-end back",deadEnd,    OFFON, 2),
  PF("deadang", "Dead-end deg",deadAng,     5, 90, 180, 0),
  PF("loopfwd", "Loop fwd mm", loopFwd,     4, 0, 300, 0),
  PF("looppitch", "Coil pitch mm", loopPitch, 2, 0, 300, 0),
  PF("looplead","Loop lead deg",loopLead,   1, 0, 45, 0),
  PF("wigspd",  "Wiggle speed",wigSpeed,    10, 0, 2000, 0),
  // checkpoint
  E("cp",       "Checkpoint",  cpEnable,    OFFON, 2),
  U("cpcount",  "CP sensors",  cpCount,     1, 1, 8),
  PF("cplo",     "CP grey lo",  cpLo,        25, 0, 1000, 0),
  PF("cphi",     "CP grey hi",  cpHi,        25, 0, 1000, 0),
  PF("cpmm",     "CP min mm",   cpMinMM,     1, 1, 50, 0),
  // motors
  E("spdmode",  "Speed ctrl",  speedMode,   SPDMODE, 2),
  PF("ffl",      "FF left",     ffL,         0.01f, 0.05f, 5, 2),
  PF("ffr",      "FF right",    ffR,         0.01f, 0.05f, 5, 2),
  PF("mkp",      "Wheel Kp",    mkp,         0.05f, 0, 5, 2),
  PF("mki",      "Wheel Ki",    mki,         0.5f, 0, 50, 1),
  PF("deadband", "Deadband",    deadband,    5, 0, 300, 0),
  PF("wheel",    "Wheel dia",   wheelDia,    0.5f, 10, 80, 1),
  PF("cpr",      "Enc CPR",     cpr,         2, 20, 5000, 0),
  E("invl",     "Flip mot L",  invL,        NOYES, 2),
  E("invr",     "Flip mot R",  invR,        NOYES, 2),
  E("encinvl",  "Flip enc L",  encInvL,     NOYES, 2),
  E("encinvr",  "Flip enc R",  encInvR,     NOYES, 2),
  PF("calpwm",   "Cal PWM",     calPwm,      10, 80, 600, 0),
  PF("calsweep", "Cal sweep mm",calSweepMM,  5, 10, 150, 0),
  // system
  E("buzzer",   "Buzzer",      buzzer,      OFFON, 2),
  E("telemetry","Telemetry",   telemetry,   OFFON, 2),
  PF("vbatscale","Vbat scale",  vbatScale,   0.005f, 4, 7, 3),
};
const int NUM_PARAMS = sizeof(PARAMS) / sizeof(PARAMS[0]);

const Param *findParam(const char *key) {
  for (int i = 0; i < NUM_PARAMS; i++) if (!strcasecmp(PARAMS[i].key, key)) return &PARAMS[i];
  return nullptr;
}

float paramGet(const Param *p) {
  if (p->type == P_FLOAT) return *(float *)p->ptr;
  return *(uint8_t *)p->ptr;
}

void paramSet(const Param *p, float v) {
  if (v < p->lo) v = p->lo;
  if (v > p->hi) v = p->hi;
  if (p->type == P_FLOAT) *(float *)p->ptr = v;
  else *(uint8_t *)p->ptr = (uint8_t)lroundf(v);
}

void paramFormat(const Param *p, char *buf, size_t n) {
  if (p->type == P_ENUM) { snprintf(buf, n, "%s", p->names[*(uint8_t *)p->ptr]); return; }
  float v = paramGet(p);
  // newlib-nano printf has no %f: format by hand
  long scale = 1; for (int i = 0; i < p->dec; i++) scale *= 10;
  long iv = lroundf(fabsf(v) * scale);
  if (p->dec == 0) snprintf(buf, n, "%s%ld", v < 0 ? "-" : "", iv);
  else snprintf(buf, n, "%s%ld.%0*ld", v < 0 ? "-" : "", iv / scale, p->dec, iv % scale);
}
