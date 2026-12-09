#include "console.h"
#include "config.h"
#include "settings.h"
#include "params.h"
#include "sensors.h"
#include "motors.h"
#include "buzzer.h"
#include "follower.h"
#include "app.h"
#include "ui.h"

#if defined(STM32_CORE_VERSION_MAJOR) && STM32_CORE_VERSION_MAJOR >= 3
static Uart SerialJ5(digitalPinToPinName(PIN_J5_RX), digitalPinToPinName(PIN_J5_TX));   // core 3.x
#else
static HardwareSerial SerialJ5(PIN_J5_RX, PIN_J5_TX);                                    // core 2.x
#endif
DualOut out;

size_t DualOut::write(uint8_t c) { return write(&c, 1); }
size_t DualOut::write(const uint8_t *buf, size_t n) {
  // The USB send buffer only holds about 128 bytes, so a long print (like 'help') must go out
  // in pieces. Wait at most 50 ms in total, so a stalled PC can never freeze the robot.
  if (Serial) {
    uint32_t t0 = millis();
    size_t sent = 0;
    while (sent < n && millis() - t0 < 50) {
      int room = Serial.availableForWrite();
      if (room <= 0) continue;
      size_t k = n - sent;
      if (k > (size_t)room) k = (size_t)room;
      sent += Serial.write(buf + sent, k);
    }
  }
  SerialJ5.write(buf, n);
  return n;
}

namespace Console {

enum Stream : uint8_t { ST_OFF, ST_RAW, ST_VAL, ST_POS, ST_ENC, ST_BAR };
static Stream stream = ST_OFF;
static uint32_t lastStream = 0;
static char line[64]; static uint8_t len = 0;

void begin() {
  Serial.begin(115200);
  SerialJ5.begin(115200);
}

static void printF(float v, int d) { out.print(v, d); }

static void help() {
  out.println(F(
    "Sleepwalker " FW_VERSION " commands:\n"
    "  status              battery, mode, calibration, encoders\n"
    "  raw | val           one line of 16 raw ADC / calibrated values (left -> right)\n"
    "  stream raw|val|pos|enc|bar|off   20 Hz stream (raw = red-checkpoint logging,\n"
    "                      bar = # for each sensor that sees dark, sensor 1 first)\n"
    "  ch <1-16>           read one mux channel 20x (single-sensor bring-up)\n"
    "  led on|off          wing IR LEDs\n"
    "  cal hand | cal auto | cal end    calibrate (hand sweep / robot pivots)\n"
    "  surface white|black|red|show|apply   red checkpoint surface test\n"
    "  get [key]           list settings     set <key> <value>\n"
    "  save | load | defaults\n"
    "  pwm <l> <r> [ms]    raw motor PWM -1000..1000 (default 2000 ms)\n"
    "  spd <l> <r> [ms]    wheel speed mm/s using the speed loop\n"
    "  mtest | fftest      motor/encoder direction test, feed-forward auto-cal (lift wheels!)\n"
    "  enc [reset]         encoder counts\n"
    "  beep                buzzer test\n"
    "  run | arm | stop    start in 3 s / start when placed / stop\n"
    "  plan [SLROQC...]    show / set the junction plan (S/L/R, O/Q = 360 loop L/R, C = checkpoint)\n"
    "  log                 dump the last run (50 Hz: ms,err_mm,vL,vR,phase,nOn)"));
}

static void printRow(const uint16_t *v) {
  for (int i = 0; i < NUM_SENSORS; i++) { out.print(v[i]); out.print(i == NUM_SENSORS - 1 ? '\n' : ','); }
}

static void status() {
  out.print(F("mode=")); out.print((int)App::mode());
  out.print(F(" vbat=")); printF(Battery::volts(), 2); out.print(Battery::present() ? F(" V") : F(" V (no battery)"));
  out.print(F(" display=")); out.print(UI::present() ? F("yes") : F("no"));
  out.print(F(" cal=")); out.print(Sensors::goodChannels()); out.print(F("/16"));
  out.print(F(" encL=")); out.print(Motors::countL()); out.print(F(" encR=")); out.print(Motors::countR());
  out.print(F(" unsaved=")); out.println(UI::dirty() ? F("yes") : F("no"));
  out.print(F("plan=\"")); out.print(S.plan); out.print(F("\" moves=")); out.print(Plan::length());
  out.print(F(" checkpoints=")); out.print(Plan::checkpoints());
  out.print(F(" next start CP=")); out.println(App::startCheckpoint());
}

void printSurface(int idx) {
  static const char *nm[] = {"white", "black", "red"};
  out.print(F("surface ")); out.print(nm[idx]); out.print(F(": "));
  uint16_t v[NUM_SENSORS];
  for (int i = 0; i < NUM_SENSORS; i++) v[i] = App::surfaceRaw(idx, i);
  printRow(v);
  float r = App::surfaceRedRatio();
  if (r >= 0) {
    out.print(F("red ratio (1 = like white, 0 = like black): ")); printF(r, 2);
    out.println(r > 0.8f ? F("  -> IR sees red as WHITE: checkpoints look like gaps") :
                r < 0.2f ? F("  -> IR sees red as BLACK: checkpoints look like crossings") :
                           F("  -> red reads GREY: checkpoint detection can work ('surface apply')"));
  }
}

void telemetry() {
  if (!Serial || Serial.availableForWrite() < 48) return;
  const LineInfo &li = Follower::info();
  char b[64];
  snprintf(b, sizeof(b), "T,%lu,%d,%d,%d,%d,%d\n", millis(), (int)lroundf(Follower::error() * 10),
           (int)Motors::speedL(), (int)Motors::speedR(), (int)Follower::phase(), li.nOn);
  Serial.write(b);
}

static void doStream() {
  if (stream == ST_OFF || millis() - lastStream < 50) return;
  lastStream = millis();
  switch (stream) {
    case ST_RAW: printRow(Sensors::raw); break;
    case ST_VAL: printRow(Sensors::val); break;
    case ST_BAR:  // quick visual check without the display: '#' = dark (raw below 2500), '.' = white
      for (int i = 0; i < NUM_SENSORS; i++) out.print(Sensors::raw[i] < 2500 ? '#' : '.');
      out.println();
      break;
    case ST_POS: {
      LineInfo li = Follower::analyze(0, S.branch);
      out.print(F("pos=")); printF(li.pos, 1); out.print(F(" seen=")); out.print(li.seen);
      out.print(F(" blobs=")); out.print(li.blobs); out.print(F(" nOn=")); out.print(li.nOn);
      out.print(F(" wide=")); out.print(li.wide); out.print(F(" grey=")); out.println(li.grey);
      break;
    }
    case ST_ENC:
      out.print(F("encL=")); out.print(Motors::countL()); out.print(F(" encR=")); out.print(Motors::countR());
      out.print(F(" vL=")); printF(Motors::speedL(), 0); out.print(F(" vR=")); printF(Motors::speedR(), 0);
      out.print(F(" pwmL=")); out.print(Motors::pwmL()); out.print(F(" pwmR=")); out.println(Motors::pwmR());
      break;
    default: break;
  }
}

static void exec(char *cmd) {
  char *argv[5]; int argc = 0;
  for (char *t = strtok(cmd, " \t"); t && argc < 5; t = strtok(nullptr, " \t")) argv[argc++] = t;
  if (!argc) return;
  const char *c = argv[0];
  bool busy = App::mode() == App::RUN || App::mode() == App::CAL_AUTO;
  // any command stops a run / motor test first (safety)
  if (App::mode() == App::RUN) App::stopRun(STOP_USER);
  if (App::mode() == App::MANUAL_PWM || App::mode() == App::MANUAL_SPEED || App::mode() == App::MOTOR_TEST ||
      App::mode() == App::FF_CAL || App::mode() == App::CAL_AUTO) {
    Motors::stop(); Motors::coast(); App::setMode(App::MENU);
  }
  if (busy && !strcmp(c, "stop")) return;

  if (!strcmp(c, "help") || !strcmp(c, "?")) help();
  else if (!strcmp(c, "status")) status();
  else if (!strcmp(c, "raw")) { Sensors::readRaw(); printRow(Sensors::raw); }
  else if (!strcmp(c, "val")) printRow(Sensors::val);
  else if (!strcmp(c, "stream")) {
    const char *a = argc > 1 ? argv[1] : "off";
    stream = !strcmp(a, "raw") ? ST_RAW : !strcmp(a, "val") ? ST_VAL : !strcmp(a, "pos") ? ST_POS :
             !strcmp(a, "enc") ? ST_ENC : !strcmp(a, "bar") ? ST_BAR : ST_OFF;
  }
  else if (!strcmp(c, "ch") && argc > 1) {
    int ch = constrain(atoi(argv[1]), 1, 16) - 1;
    for (int i = 0; i < 20; i++) { out.print(Sensors::readOne(ch)); out.print(i == 19 ? '\n' : ' '); delay(20); }
  }
  else if (!strcmp(c, "led") && argc > 1) Sensors::ledsOn(!strcmp(argv[1], "on"));
  else if (!strcmp(c, "cal") && argc > 1) {
    if (!strcmp(argv[1], "hand")) { App::startCal(false); out.println(F("sweep the sensors over the line, then 'cal end'")); }
    else if (!strcmp(argv[1], "auto")) App::startCal(true);
    else if (!strcmp(argv[1], "end")) { if (App::mode() == App::CAL_HAND) App::finishCal(); }
  }
  else if (!strcmp(c, "surface") && argc > 1) {
    const char *a = argv[1];
    if (App::mode() != App::SENSORS && App::mode() != App::SURFACE) App::setMode(App::SURFACE);
    if (!strcmp(a, "white")) App::surfaceCapture(0);
    else if (!strcmp(a, "black")) App::surfaceCapture(1);
    else if (!strcmp(a, "red")) App::surfaceCapture(2);
    else if (!strcmp(a, "show")) { for (int k = 0; k < 3; k++) if (App::surfaceHave(k)) printSurface(k); }
    else if (!strcmp(a, "apply")) {
      App::surfaceApply();
      out.print(F("cplo=")); printF(S.cpLo, 0); out.print(F(" cphi=")); printF(S.cpHi, 0); out.println(F(" (save to keep)"));
    }
  }
  else if (!strcmp(c, "get")) {
    char v[16];
    for (int i = 0; i < NUM_PARAMS; i++) {
      if (argc > 1 && strcasecmp(argv[1], PARAMS[i].key)) continue;
      paramFormat(&PARAMS[i], v, sizeof(v));
      out.print(PARAMS[i].key); out.print(F(" = ")); out.print(v);
      if (PARAMS[i].type == P_ENUM) {
        out.print(F("   ("));
        for (int k = 0; k <= (int)PARAMS[i].hi; k++) { out.print(k); out.print('='); out.print(PARAMS[i].names[k]); out.print(k < PARAMS[i].hi ? F(", ") : F(")")); }
      }
      out.println();
    }
  }
  else if (!strcmp(c, "set") && argc > 2) {
    const Param *p = findParam(argv[1]);
    if (!p) { out.println(F("unknown key (try 'get')")); return; }
    float v = atof(argv[2]);
    if (p->type == P_ENUM) for (int k = 0; k <= (int)p->hi; k++) if (!strcasecmp(argv[2], p->names[k])) v = k;
    paramSet(p, v);
    char b[16]; paramFormat(p, b, sizeof(b));
    out.print(p->key); out.print(F(" = ")); out.println(b);
  }
  else if (!strcmp(c, "save")) { Motors::coast(); out.println(settingsSave() ? F("saved") : F("SAVE FAILED")); UI::markSaved(); }
  else if (!strcmp(c, "load")) out.println(settingsLoad() ? F("loaded") : F("flash empty: defaults"));
  else if (!strcmp(c, "defaults")) {
    Settings keep = S; settingsDefaults();
    memcpy(S.calMin, keep.calMin, sizeof(S.calMin)); memcpy(S.calMax, keep.calMax, sizeof(S.calMax));
    S.calValid = keep.calValid;
    out.println(F("defaults loaded (calibration kept, not saved)"));
  }
  else if (!strcmp(c, "pwm") && argc > 2) App::manualPwm(atoi(argv[1]), atoi(argv[2]), argc > 3 ? atoi(argv[3]) : 2000);
  else if (!strcmp(c, "spd") && argc > 2) App::manualSpeed(atof(argv[1]), atof(argv[2]), argc > 3 ? atoi(argv[3]) : 2000);
  else if (!strcmp(c, "mtest")) { out.println(F("lift the wheels: starts in 2 s")); App::startMotorTest(); }
  else if (!strcmp(c, "fftest")) { out.println(F("lift the wheels: starts in 2 s")); App::startFFCal(); }
  else if (!strcmp(c, "enc")) {
    if (argc > 1 && !strcmp(argv[1], "reset")) Motors::resetCounts();
    out.print(F("encL=")); out.print(Motors::countL()); out.print(F(" encR=")); out.println(Motors::countR());
  }
  else if (!strcmp(c, "beep")) { bool b = S.buzzer; S.buzzer = 1; Buzzer::play(Buzzer::FINISH); S.buzzer = b; }
  else if (!strcmp(c, "run")) { if (S.calValid) App::startCountdown(3000); else out.println(F("calibrate first")); }
  else if (!strcmp(c, "arm")) { if (S.calValid) App::arm(false); else out.println(F("calibrate first")); }
  else if (!strcmp(c, "stop")) { Motors::stop(); Motors::coast(); App::setMode(App::MENU); }
  else if (!strcmp(c, "plan")) {
    if (argc > 1) {
      int w = 0;
      for (int a = 1; a < argc; a++)
        for (const char *q = argv[a]; *q && w < (int)sizeof(S.plan) - 1; q++) {
          char ch = toupper(*q);
          if (ch == 'S' || ch == 'L' || ch == 'R' || ch == 'O' || ch == 'Q' || ch == 'C') S.plan[w++] = ch;
        }
      S.plan[w] = 0;
    }
    out.print(F("plan ")); out.print(S.plan); out.print(F("   (")); out.print(Plan::length());
    out.print(F(" moves, ")); out.print(Plan::checkpoints()); out.println(F(" checkpoints; 'save' to keep)"));
    int j = 0;
    for (int k = 0; S.plan[k]; k++) {
      if (S.plan[k] == 'C') { out.print(F(" |CP")); out.print(Plan::cpAt(j)); out.print('|'); continue; }
      out.print(' '); out.print(j++); out.print('='); out.print(S.plan[k]);
    }
    out.println();
  }
  else if (!strcmp(c, "log")) {
    out.println(F("ms,err_mm,vL,vR,flags,nOn   (flags: low 4 bits 0=follow 1=gap 2=search 3=turn; +16 inverted, +32 move L, +64 move R)"));
    for (int i = 0; i < Follower::logCount(); i++) {
      const Follower::LogEntry &e = Follower::logAt(i);
      out.print(i * 20); out.print(','); printF(e.err10 / 10.0f, 1); out.print(',');
      out.print(e.vL); out.print(','); out.print(e.vR); out.print(','); out.print(e.phase); out.print(',');
      out.println(e.nOn);
      if ((i & 31) == 0) delay(5);
    }
  }
  else { out.print(F("? ")); out.println(c); }
}

// Terminals send more than plain letters: Backspace (8 or 127), arrow keys (ESC [ A ...) and,
// when text is pasted, non-ASCII spaces. Clean them up so a command never fails on hidden bytes.
static uint8_t escState = 0;   // 0 = normal, 1 = got ESC, 2 = inside ESC [ ... sequence
static void feed(int ch) {
  if (escState == 1) { escState = (ch == '[' || ch == 'O') ? 2 : 0; return; }
  if (escState == 2) { if (ch >= 0x40 && ch <= 0x7E) escState = 0; return; }
  if (ch == 27) { escState = 1; return; }
  if (ch == '\r' || ch == '\n') {
    if (len) { line[len] = 0; out.println(); exec(line); len = 0; }
    return;
  }
  if (ch == 8 || ch == 127) { if (len) len--; return; }   // Backspace removes the last character
  if (ch >= 0x80) ch = ' ';                                // pasted non-breaking space etc.
  else if (ch < 32) return;                                // other control characters
  if (len < sizeof(line) - 1) line[len++] = (char)ch;
}

void poll() {
  while (Serial.available()) feed(Serial.read());
  while (SerialJ5.available()) feed(SerialJ5.read());
  doStream();
}

}  // namespace Console
