#include "settings.h"
#include <EEPROM.h>

Settings S;

static const uint32_t MAGIC = 0x534C5750;  // "SLWP"
static const uint16_t VERSION = 6;   // v0.6.1 added looppitch (v0.6.0 loop + squiggle settings): old saves load defaults

static uint32_t fnv1a(const uint8_t *p, size_t n) {
  uint32_t h = 2166136261u;
  while (n--) { h ^= *p++; h *= 16777619u; }
  return h;
}

void settingsDefaults() {
  memset(&S, 0, sizeof(S));
  S.magic = MAGIC; S.version = VERSION; S.size = sizeof(Settings);

  S.kp = 6.0f;  S.ki = 0.0f;  S.kd = 0.25f;
  S.baseSpeed = 400; S.maxSpeed = 1000; S.turnSlow = 0.4f; S.accel = 2000;

  S.ffL = 0.753f; S.ffR = 0.750f; // fftest on Sleepwalker, 10 Dec 2026 (redo after motor/gear changes)
  S.mkp = 0.4f; S.mki = 4.0f;
  S.deadband = 40;
  S.wheelDia = 32;
  S.cpr = 408;                    // JGA25-370 on Sleepwalker (hand check pending)
  S.speedMode = SPEED_ENCODER;    // encoder test passed 10 Dec 2026
  S.invL = 0; S.invR = 1; S.encInvL = 1; S.encInvR = 0;   // Sleepwalker wiring, checked 10 Dec 2026

  S.lineWhite = 0;
  S.branch = BRANCH_STRAIGHT;
  S.ambient = 0;
  S.autoArm = 1;
  S.thresh = 500;
  S.gapMM = 60;
  S.finishMM = 200;
  S.searchSpeed = 250;
  S.lostTimeout = 1.5f;
  S.calPwm = 180;
  S.calSweepMM = 45;

  S.cpEnable = 0; S.cpCount = 5; S.cpLo = 200; S.cpHi = 700; S.cpMinMM = 6;   // red CP marks are for the operator only (10 Dec): detection off by default

  S.autoInvert = 1; S.nudgeStart = 1; S.startCP = 0;
  S.jGapMM = 40; S.jHoldMM = 120; S.jSpanMM = 70;
  S.deadEnd = 1; S.deadAng = 155;
  S.loopFwd = 172; S.loopPitch = 143; S.loopLead = 8; S.wigSpeed = 250;
  S.plan[0] = 0;
  S.cornerSpeed = 350; S.cornerMM = 220; S.turnExit = 22;

  S.buzzer = 1;
  S.telemetry = 0;
  S.vbatScale = VBAT_DIVIDER;

  for (int i = 0; i < NUM_SENSORS; i++) { S.calMin[i] = 0; S.calMax[i] = 4095; }
  S.calValid = 0;
}

bool settingsLoad() {
  eeprom_buffer_fill();
  Settings tmp;
  uint8_t *p = (uint8_t *)&tmp;
  for (size_t i = 0; i < sizeof(Settings); i++) p[i] = eeprom_buffered_read_byte(i);
  bool ok = tmp.magic == MAGIC && tmp.version == VERSION && tmp.size == sizeof(Settings) &&
            tmp.crc == fnv1a(p, offsetof(Settings, crc));
  if (ok) S = tmp; else settingsDefaults();
  return ok;
}

// The EEPROM emulation uses the last flash sector (0x08020000-0x0803FFFF on the F401CC).
// If the program ever grows into it, saving would erase our own code: refuse instead.
extern "C" uint32_t _sidata, _sdata, _edata;
static const uint32_t EEPROM_SECTOR_START = 0x08020000;
uint32_t programEnd() { return (uint32_t)&_sidata + ((uint32_t)&_edata - (uint32_t)&_sdata); }

bool settingsSave() {
  if (programEnd() > EEPROM_SECTOR_START) return false;
  S.magic = MAGIC; S.version = VERSION; S.size = sizeof(Settings);
  S.crc = fnv1a((const uint8_t *)&S, offsetof(Settings, crc));
  const uint8_t *p = (const uint8_t *)&S;
  for (size_t i = 0; i < sizeof(Settings); i++) eeprom_buffered_write_byte(i, p[i]);
  eeprom_buffer_flush();  // erases + writes the sector (~1 s, motors must be off)
  // verify
  eeprom_buffer_fill();
  for (size_t i = 0; i < sizeof(Settings); i++)
    if (eeprom_buffered_read_byte(i) != p[i]) return false;
  return true;
}
