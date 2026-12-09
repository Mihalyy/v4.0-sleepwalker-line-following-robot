#include "ui.h"
#include <Wire.h>
#include <U8g2lib.h>
#include "config.h"
#include "settings.h"
#include "params.h"
#include "sensors.h"
#include "motors.h"
#include "buzzer.h"
#include "follower.h"
#include "app.h"
#include "console.h"

static U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);

namespace UI {

// ------------------------------------------------------------------ buttons
enum Btn { B_PREV, B_NEXT, B_OK };
enum Ev { EV_NONE, EV_PREV, EV_NEXT, EV_OK, EV_BACK };
static const uint32_t pins[3] = {PIN_BTN_PREV, PIN_BTN_NEXT, PIN_BTN_OK};
static bool stable[3], lastRaw[3];
static uint32_t changeMs[3], pressMs[3], repeatMs[3];
static bool longFired = false;
static int repeatCount = 0;

static Ev pollButtons() {
  uint32_t now = millis();
  Ev ev = EV_NONE;
  for (int i = 0; i < 3; i++) {
    bool r = digitalRead(pins[i]) == HIGH;           // buttons switch to 3V3
    if (r != lastRaw[i]) { lastRaw[i] = r; changeMs[i] = now; }
    if (now - changeMs[i] < 20 || r == stable[i]) {
      // held: auto-repeat for prev/next, long press for OK
      if (stable[i]) {
        if (i == B_OK && !longFired && now - pressMs[i] > 600) { longFired = true; ev = EV_BACK; }
        if (i != B_OK && now - pressMs[i] > 400 && now - repeatMs[i] > 80) {
          repeatMs[i] = now; repeatCount++; ev = i == B_PREV ? EV_PREV : EV_NEXT;
        }
      }
      continue;
    }
    stable[i] = r;
    if (r) {                                         // pressed
      pressMs[i] = now; repeatMs[i] = now;
      if (i == B_PREV) { ev = EV_PREV; repeatCount = 0; }
      if (i == B_NEXT) { ev = EV_NEXT; repeatCount = 0; }
      if (i == B_OK) longFired = false;
    } else if (i == B_OK && !longFired) ev = EV_OK;  // released before the long press
  }
  return ev;
}

// ------------------------------------------------------------------ menus
static void actRun()     { App::requestRun(); }
static void actCalAuto() { App::startCal(true); }
static void actCalHand() { App::startCal(false); }
static void actSensors() { App::setMode(App::SENSORS); }
static void actMotor()   { App::startMotorTest(); }
static void actEnc()     { Motors::resetCounts(); App::setMode(App::ENC_TEST); }
static void actFF()      { App::startFFCal(); }
static void actSurface() { App::surfaceReset(); App::setMode(App::SURFACE); }
static int planCur = 0;
static void actPlan()    { planCur = 0; App::setMode(App::PLAN_EDIT); }
static void actBuzz()    { bool b = S.buzzer; S.buzzer = 1; Buzzer::play(Buzzer::FINISH); S.buzzer = b; }
static void actSave()    {
  Motors::coast();
  if (settingsSave()) { markSaved(); message("Saved"); Buzzer::play(Buzzer::SAVED); }
  else { message("SAVE FAILED"); Buzzer::play(Buzzer::ERROR); }
}
static void actDefaults() {
  Settings keep = S;
  settingsDefaults();
  memcpy(S.calMin, keep.calMin, sizeof(S.calMin));
  memcpy(S.calMax, keep.calMax, sizeof(S.calMax));
  S.calValid = keep.calValid;
  message("Defaults (not saved)");
}

enum Kind : uint8_t { K_PARAM, K_ACTION, K_SUB };
struct Menu;
struct Item { const char *label; Kind kind; const char *key; void (*act)(); const Menu *sub; };
struct Menu { const char *title; const Item *items; uint8_t n; };
#define P(k)        {nullptr, K_PARAM, k, nullptr, nullptr}
#define A(l, f)     {l, K_ACTION, nullptr, f, nullptr}
#define SUB(l, m)   {l, K_SUB, nullptr, nullptr, &m}
#define MENU_DEF(name, title, ...) \
  static const Item name##_items[] = {__VA_ARGS__}; \
  static const Menu name = {title, name##_items, sizeof(name##_items) / sizeof(Item)};

MENU_DEF(mPid, "PID & SPEED", P("kp"), P("ki"), P("kd"), P("speed"), P("max"), P("turnslow"), P("accel"))
MENU_DEF(mLine, "LINE LOGIC", P("branch"), P("gap"), P("finish"), P("thresh"), P("search"), P("lost"),
         P("cornerspd"), P("cornermm"), P("turnexit"), P("line"), P("ambient"), P("autoarm"))
MENU_DEF(mPlan, "PLAN", A("Edit plan", actPlan), P("startcp"), P("branch"), P("autoinv"), P("nudge"),
         P("jgap"), P("jspan"), P("jhold"), P("deadend"), P("deadang"))
MENU_DEF(mCp, "CHECKPOINT", A("Red surface test", actSurface), P("cp"), P("cpcount"), P("cplo"),
         P("cphi"), P("cpmm"))
MENU_DEF(mMot, "MOTORS", A("Motor test", actMotor), A("Encoder view", actEnc), A("FF auto-cal", actFF),
         P("spdmode"), P("ffl"), P("ffr"), P("mkp"), P("mki"), P("deadband"), P("wheel"), P("cpr"),
         P("invl"), P("invr"), P("encinvl"), P("encinvr"), P("calpwm"), P("calsweep"))
MENU_DEF(mTest, "TESTS", A("Sensor view", actSensors), A("Motor test", actMotor), A("Encoder view", actEnc),
         A("FF auto-cal", actFF), A("Red surface test", actSurface), A("Buzzer", actBuzz))
MENU_DEF(mSys, "SYSTEM", P("buzzer"), P("telemetry"), P("vbatscale"), A("Save settings", actSave),
         A("Load defaults", actDefaults))
MENU_DEF(mMain, "SLEEPWALKER", A("Run", actRun), A("Calibrate (auto)", actCalAuto),
         A("Calibrate (hand)", actCalHand), A("Sensor view", actSensors), SUB("Plan", mPlan), SUB("PID & speed", mPid),
         SUB("Line logic", mLine), SUB("Checkpoint", mCp), SUB("Motors", mMot), SUB("Tests", mTest),
         SUB("System", mSys), A("Save settings", actSave))

static const Menu *stack[4] = {&mMain}; static uint8_t cursor[4] = {0}; static int depth = 0;
static bool editing = false; static float editOld = 0;
static bool isDirty = false;
static bool rawView = false;

// ------------------------------------------------------------------ display presence
static bool oledOk = false, detLow = false, wasPresent = false;
static uint32_t lastProbe = 0, lastDraw = 0, msgUntil = 0;
static char msgBuf[24];
static bool needDraw = true;

static bool probe() {
  Wire.beginTransmission(OLED_ADDR);
  return Wire.endTransmission() == 0;
}

bool present() { return detLow || oledOk; }
bool dirty() { return isDirty; }
void markSaved() { isDirty = false; }
void modeChanged() { needDraw = true; editing = false; }
void message(const char *m, uint16_t ms) {
  strncpy(msgBuf, m, sizeof(msgBuf) - 1); msgBuf[sizeof(msgBuf) - 1] = 0;
  msgUntil = millis() + ms; needDraw = true;
  out.print(F("> ")); out.println(m);
}

void begin() {
  for (int i = 0; i < 3; i++) pinMode(pins[i], INPUT_PULLDOWN);
  pinMode(PIN_DISP_DET, INPUT_PULLUP);
  Wire.setSCL(PIN_SCL);
  Wire.setSDA(PIN_SDA);
  Wire.begin();
  Wire.setClock(400000);
  detLow = digitalRead(PIN_DISP_DET) == LOW;
  oledOk = probe();
  if (oledOk) { oled.setBusClock(400000); oled.begin(); }
  wasPresent = present();
}

// ------------------------------------------------------------------ drawing helpers
static void header(const char *title) {
  char b[24];
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(0, 8, title);
  if (isDirty) oled.drawStr(oled.getStrWidth(title) + 2, 8, "*");
  if (Battery::present()) {
    long dv = lroundf(Battery::volts() * 10);
    snprintf(b, sizeof(b), "%ld.%ldV", dv / 10, dv % 10);
  } else snprintf(b, sizeof(b), "USB");
  oled.drawStr(128 - oled.getStrWidth(b), 8, b);
  oled.drawHLine(0, 10, 128);
}

static void fmt1(char *b, size_t n, float v) {   // one decimal without printf float support
  long x = lroundf(v * 10);
  snprintf(b, n, "%s%ld.%ld", x < 0 ? "-" : "", labs(x) / 10, labs(x) % 10);
}

static void drawBars(int top, int h, bool showRaw) {
  for (int i = 0; i < NUM_SENSORS; i++) {
    int x = i * 8;
    int v = showRaw ? Sensors::raw[i] * 1000 / 4095 : Sensors::val[i];
    int bh = v * h / 1000;
    if (Sensors::dead[i] && !showRaw) { oled.drawLine(x + 1, top, x + 6, top + h - 1); oled.drawLine(x + 6, top, x + 1, top + h - 1); continue; }
    oled.drawFrame(x, top, 7, h);
    oled.drawBox(x, top + h - bh, 7, bh);
    if (!showRaw && Sensors::val[i] > S.thresh) oled.drawPixel(x + 3, top - 2);
  }
}

static void drawMenu() {
  const Menu *mn = stack[depth];
  header(mn->title);
  int cur = cursor[depth];
  int first = cur - 2; if (first > mn->n - 5) first = mn->n - 5; if (first < 0) first = 0;
  char val[16];
  for (int row = 0; row < 5 && first + row < mn->n; row++) {
    int idx = first + row;
    const Item &it = mn->items[idx];
    int y = 21 + row * 10;
    const char *label = it.label;
    const Param *p = nullptr;
    if (it.kind == K_PARAM) { p = findParam(it.key); label = p ? p->label : it.key; }
    bool sel = idx == cur;
    if (sel) { oled.drawBox(0, y - 8, 128, 10); oled.setDrawColor(0); }
    oled.drawStr(2, y, label);
    if (p) {
      paramFormat(p, val, sizeof(val));
      int w = oled.getStrWidth(val);
      if (sel && editing) { oled.setDrawColor(sel ? 0 : 1); oled.drawStr(126 - w - 12, y, "<"); oled.drawStr(126 - 6, y, ">"); oled.drawStr(126 - w - 6, y, val); }
      else oled.drawStr(126 - w, y, val);
    } else if (it.kind == K_SUB) oled.drawStr(120, y, ">");
    oled.setDrawColor(1);
  }
}

static void drawSensors(const char *title) {
  header(title);
  drawBars(14, 28, rawView);
  LineInfo li = Follower::analyze(0, S.branch);
  char b[32], p[12];
  if (li.seen) {
    int px = 64 + (int)(li.pos * 63 / 70);
    oled.drawTriangle(px - 3, 48, px + 3, 48, px, 44);
    fmt1(p, sizeof(p), li.pos);
    snprintf(b, sizeof(b), "pos %s n%d b%d%s", p, li.nOn, li.blobs, li.wide ? " W" : "");
  } else snprintf(b, sizeof(b), "no line  %s", rawView ? "RAW" : "CAL");
  oled.drawStr(0, 63, b);
}

static void drawCentered(int y, const char *s) { oled.drawStr((128 - oled.getStrWidth(s)) / 2, y, s); }

static void draw() {
  oled.clearBuffer();
  oled.setFont(u8g2_font_6x10_tf);
  char b[40];
  switch (App::mode()) {
    case App::MENU: drawMenu(); break;
    case App::SENSORS: drawSensors(rawView ? "SENSORS raw" : "SENSORS"); break;
    case App::CAL_HAND: {
      header("CALIBRATE");
      drawBars(14, 24, true);
      int good = 0;
      for (int i = 0; i < NUM_SENSORS; i++) if (Sensors::calHi[i] > Sensors::calLo[i] + 250) good++;
      snprintf(b, sizeof(b), "Sweep over line %d/16", good); oled.drawStr(0, 52, b);
      oled.drawStr(0, 63, "OK=done  hold=cancel");
      break;
    }
    case App::CAL_AUTO: header("CALIBRATE"); drawCentered(36, "Sweeping..."); drawCentered(52, "any key = abort"); break;
    case App::READY:
      header("READY");
      oled.drawStr(0, 24, "Unplug display =");
      oled.drawStr(0, 34, " start when placed");
      oled.drawStr(0, 48, "OK = go in 3 s");
      oled.drawStr(0, 60, "hold OK = back");
      break;
    case App::ARMED:
      header("ARMED");
      snprintf(b, sizeof(b), "from CP %d (i:%03d)", App::startCheckpoint(), App::startJunction());
      drawCentered(26, b);
      drawCentered(40, S.nudgeStart ? "Place / nudge wheel" : "Place on line");
      drawCentered(56, "any key = cancel");
      break;
    case App::PLAN_EDIT: {
      header("PLAN");
      int len = strlen(S.plan);
      int moves = 0; for (int k = 0; k < planCur && k < len; k++) if (S.plan[k] != 'C') moves++;
      snprintf(b, sizeof(b), "pos %d  i:%03d  CPs %d", planCur, moves, Plan::checkpoints());
      oled.drawStr(0, 21, b);
      for (int k = 0; k <= len && k < 63; k++) {
        int x = (k % 21) * 6, y = 33 + (k / 21) * 10;
        char ch[2] = { k < len ? S.plan[k] : '_', 0 };
        if (k == planCur) { oled.drawBox(x, y - 8, 6, 10); oled.setDrawColor(0); }
        oled.drawStr(x, y, ch);
        oled.setDrawColor(1);
      }
      oled.drawStr(0, 63, "</>:S L R C del OK:>");
      break;
    }
    case App::COUNTDOWN: header("START"); drawCentered(40, "GO..."); break;
    case App::RUN: header("RUN"); drawCentered(36, "RUNNING"); drawCentered(52, "any key = stop"); break;
    case App::STOPPED: {
      header("STOPPED");
      drawCentered(24, stopReasonName(App::lastStop()));
      char t[12]; fmt1(t, sizeof(t), App::lastRunSeconds());
      snprintf(b, sizeof(b), "%s s  %ld mm", t, lroundf(App::lastRunDist())); drawCentered(36, b);
      snprintf(b, sizeof(b), "i:%03d  next CP %d", Follower::junction(), App::startCheckpoint()); drawCentered(48, b);
      drawCentered(62, "OK = menu");
      break;
    }
    case App::MOTOR_TEST: {
      header("MOTOR TEST");
      int st = App::motorTestStep();
      static const char *names[] = {"L fwd", "L rev", "R fwd", "R rev"};
      if (st < 0) { drawCentered(30, "LIFT THE WHEELS"); drawCentered(44, "starting..."); break; }
      for (int i = 0; i < 4; i++) {
        snprintf(b, sizeof(b), "%s%s enc %+ld", i == st ? ">" : " ", names[i], (long)App::motorTestDelta(i));
        oled.drawStr(0, 22 + i * 10, b);
      }
      if (st >= 4) {
        bool ok = App::motorTestDelta(0) > 20 && App::motorTestDelta(1) < -20 &&
                  App::motorTestDelta(2) > 20 && App::motorTestDelta(3) < -20;
        oled.drawStr(0, 63, ok ? "Encoders OK  OK=back" : "Check enc/flip  OK");
      } else oled.drawStr(0, 63, "fwd must read +");
      break;
    }
    case App::ENC_TEST: {
      header("ENCODERS");
      char s1[12], s2[12];
      snprintf(b, sizeof(b), "L %ld  R %ld", (long)Motors::countL(), (long)Motors::countR()); oled.drawStr(0, 24, b);
      fmt1(s1, sizeof(s1), Motors::countL() / S.cpr); fmt1(s2, sizeof(s2), Motors::countR() / S.cpr);
      snprintf(b, sizeof(b), "turns L %s R %s", s1, s2); oled.drawStr(0, 36, b);
      snprintf(b, sizeof(b), "mm/s L %ld R %ld", lroundf(Motors::speedL()), lroundf(Motors::speedR())); oled.drawStr(0, 48, b);
      oled.drawStr(0, 62, "OK=zero  hold=back");
      break;
    }
    case App::FF_CAL: {
      header("FF AUTO-CAL");
      int st = App::ffCalState();
      if (st == 0) { drawCentered(30, "LIFT THE WHEELS"); drawCentered(44, "measuring..."); }
      else if (st > 0) {
        char a[12], c[12]; fmt1(a, sizeof(a), S.ffL * 100); fmt1(c, sizeof(c), S.ffR * 100);
        snprintf(b, sizeof(b), "ffL %s ffR %s e-2", a, c); drawCentered(32, b);
        drawCentered(48, "Save to keep. OK");
      } else { drawCentered(32, "FAILED: no speed"); drawCentered(48, "check encoders"); }
      break;
    }
    case App::SURFACE: {
      header("RED TEST");
      static const char *nm[] = {"WHITE", "BLACK", "RED"};
      int cap = App::surfaceCapturing();
      int next = !App::surfaceHave(0) ? 0 : !App::surfaceHave(1) ? 1 : !App::surfaceHave(2) ? 2 : 3;
      for (int k = 0; k < 3; k++) {
        if (!App::surfaceHave(k)) continue;
        long s = 0; for (int i = 4; i < 12; i++) s += App::surfaceRaw(k, i);
        snprintf(b, sizeof(b), "%-5s centre %ld", nm[k], s / 8); oled.drawStr(0, 22 + k * 10, b);
      }
      if (cap >= 0) drawCentered(62, "measuring...");
      else if (next < 3) { snprintf(b, sizeof(b), "Put on %s, OK", nm[next]); oled.drawStr(0, 62, b); }
      else {
        float r = App::surfaceRedRatio();
        const char *v = r < 0 ? "no contrast?" : r > 0.8f ? "red ~ WHITE" : r < 0.2f ? "red ~ BLACK" : "red = GREY";
        oled.drawStr(0, 52, v);
        oled.drawStr(0, 62, "OK=set CP band");
      }
      break;
    }
    case App::MANUAL_PWM: case App::MANUAL_SPEED: header("MOTOR (serial)"); drawCentered(40, "any key = stop"); break;
  }
  if ((int32_t)(millis() - msgUntil) < 0) {
    oled.setDrawColor(0); oled.drawBox(4, 22, 120, 22); oled.setDrawColor(1);
    oled.drawFrame(4, 22, 120, 22); drawCentered(37, msgBuf);
  }
  oled.sendBuffer();
}

// ------------------------------------------------------------------ input handling
static void menuEvent(Ev ev) {
  const Menu *mn = stack[depth];
  uint8_t &cur = cursor[depth];
  const Item &it = mn->items[cur];
  const Param *p = it.kind == K_PARAM ? findParam(it.key) : nullptr;
  if (editing && p) {
    float step = p->step * (repeatCount > 15 ? 10 : 1);
    if (ev == EV_PREV) { paramSet(p, paramGet(p) - step); isDirty = true; }
    if (ev == EV_NEXT) { paramSet(p, paramGet(p) + step); isDirty = true; }
    if (ev == EV_OK) editing = false;
    if (ev == EV_BACK) { paramSet(p, editOld); editing = false; }
    return;
  }
  switch (ev) {
    case EV_PREV: cur = cur == 0 ? mn->n - 1 : cur - 1; break;
    case EV_NEXT: cur = cur + 1 >= mn->n ? 0 : cur + 1; break;
    case EV_BACK: if (depth > 0) depth--; break;
    case EV_OK:
      if (it.kind == K_SUB && depth < 3) { stack[++depth] = it.sub; cursor[depth] = 0; }
      else if (it.kind == K_ACTION && it.act) it.act();
      else if (p) { editing = true; editOld = paramGet(p); }
      break;
    default: break;
  }
}

static void handle(Ev ev) {
  if (ev == EV_NONE) return;
  needDraw = true;
  switch (App::mode()) {
    case App::MENU: menuEvent(ev); break;
    case App::SENSORS:
      if (ev == EV_OK) rawView = !rawView;
      if (ev == EV_BACK) App::setMode(App::MENU);
      break;
    case App::CAL_HAND:
      if (ev == EV_OK) { App::finishCal(); isDirty = true; }
      if (ev == EV_BACK) App::setMode(App::MENU);
      break;
    case App::CAL_AUTO: Motors::stop(); Motors::coast(); App::setMode(App::MENU); break;
    case App::READY:
      if (ev == EV_OK) App::startCountdown(3000);
      if (ev == EV_BACK) App::setMode(App::MENU);
      break;
    case App::ARMED: case App::COUNTDOWN: App::setMode(App::MENU); break;
    case App::RUN: App::stopRun(STOP_USER); break;
    case App::STOPPED: if (ev == EV_OK || ev == EV_BACK) App::setMode(App::MENU); break;
    case App::MOTOR_TEST: case App::FF_CAL: case App::MANUAL_PWM: case App::MANUAL_SPEED:
      Motors::stop(); Motors::coast();
      if (App::mode() == App::FF_CAL && App::ffCalState() > 0) isDirty = true;
      App::setMode(App::MENU);
      break;
    case App::PLAN_EDIT: {
      // Prev/Next cycle the character under the cursor: S L R C (delete). OK = next position.
      static const char cyc[] = {'S', 'L', 'R', 'O', 'Q', 'C', 'x'};
      int len = strlen(S.plan);
      if (ev == EV_BACK) {                                // drop deleted marks, leave
        int w = 0; for (int r = 0; S.plan[r]; r++) if (S.plan[r] != 'x') S.plan[w++] = S.plan[r];
        S.plan[w] = 0;
        App::setMode(App::MENU); break;
      }
      if (ev == EV_OK) {
        if (planCur < len && S.plan[planCur] == 'x') {   // delete
          memmove(&S.plan[planCur], &S.plan[planCur + 1], len - planCur);
        } else planCur = planCur >= len ? 0 : planCur + 1;
        break;
      }
      if (planCur >= len) {                               // past the end: append
        if (len < (int)sizeof(S.plan) - 1) { S.plan[len] = 'S'; S.plan[len + 1] = 0; }
      } else {
        int k = 0; while (k < 5 && cyc[k] != S.plan[planCur]) k++;
        k = (k + (ev == EV_NEXT ? 1 : 4)) % 5;
        S.plan[planCur] = cyc[k];
      }
      isDirty = true;
      break;
    }
    case App::ENC_TEST:
      if (ev == EV_OK) Motors::resetCounts();
      if (ev == EV_BACK) App::setMode(App::MENU);
      break;
    case App::SURFACE: {
      if (ev == EV_BACK) { App::setMode(App::MENU); break; }
      if (ev != EV_OK || App::surfaceCapturing() >= 0) break;
      int next = !App::surfaceHave(0) ? 0 : !App::surfaceHave(1) ? 1 : !App::surfaceHave(2) ? 2 : 3;
      if (next < 3) App::surfaceCapture(next);
      else if (App::surfaceRedRatio() >= 0) { App::surfaceApply(); isDirty = true; message("CP band set"); }
      break;
    }
  }
}

void update() {
  uint32_t now = millis();
  App::Mode md = App::mode();
  bool running = md == App::RUN;

  // presence: DET pin always, I2C probe every 500 ms (never while running)
  detLow = digitalRead(PIN_DISP_DET) == LOW;
  if (!running && now - lastProbe > 500) { lastProbe = now; oledOk = probe(); }
  bool pres = present();
  if (pres && !wasPresent) { delay(50); oledOk = probe(); if (oledOk) oled.begin(); needDraw = true; }
  wasPresent = pres;

  Ev ev = pres ? pollButtons() : EV_NONE;
  if (ev != EV_NONE && md != App::RUN) Buzzer::play(Buzzer::CLICK);
  handle(ev);

  if (!oledOk) return;
  // while running only redraw on events (a frame takes ~25 ms of I2C)
  bool live = md == App::SENSORS || md == App::CAL_HAND || md == App::ENC_TEST || md == App::MOTOR_TEST ||
              md == App::FF_CAL || md == App::SURFACE || md == App::MENU || md == App::READY ||
              md == App::PLAN_EDIT || md == App::ARMED;
  if (needDraw || (live && now - lastDraw > 66)) {
    if (running && !needDraw) return;
    needDraw = false; lastDraw = now;
    draw();
  }
}

}  // namespace UI
