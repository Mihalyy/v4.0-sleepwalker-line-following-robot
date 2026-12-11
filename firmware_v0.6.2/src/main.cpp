// Sleepwalker line follower: BINUS Robotics Cup 2026.
// Black Pill STM32F401CC, 16 x TCRT5000 via CD74HC4067, TB6612FNG, JGA25-370 encoder motors.
// See README.md for bring-up steps and how to start a run.
#include <Arduino.h>
#include "config.h"
#include "settings.h"
#include "sensors.h"
#include "motors.h"
#include "buzzer.h"
#include "follower.h"
#include "app.h"
#include "ui.h"
#include "console.h"

static uint32_t lastTick = 0, lastSlow = 0, lastBat = 0, bootMs = 0;
static bool bootArmChecked = false;

void setup() {
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LOW);   // on during boot
  Motors::begin();                     // first: keeps STBY low so the motors can't twitch
  Sensors::begin();
  Buzzer::begin();
  Console::begin();
  bool loaded = settingsLoad();
  UI::begin();
  for (int i = 0; i < 20; i++) Battery::update();

  out.print(F("\n" FW_NAME " firmware " FW_VERSION "  ("));
  out.print(loaded ? F("settings loaded") : F("no saved settings: defaults"));
  out.print(F(", calibration ")); out.print(S.calValid ? F("OK") : F("missing"));
  out.print(F(", display ")); out.print(UI::present() ? F("on") : F("off"));
  out.println(F(")  type 'help'"));

  Buzzer::startup(Battery::volts(), Battery::present());
  bootMs = millis();
  lastTick = micros();
  digitalWrite(PIN_STATUS_LED, HIGH);
}

void loop() {
  uint32_t nowUs = micros();
  if (nowUs - lastTick >= TICK_US) {
    uint32_t late = nowUs - lastTick;
    lastTick += TICK_US;
    if (late > 5 * TICK_US) lastTick = nowUs;       // fell behind (e.g. display frame): resync
    float dt = TICK_US * 1e-6f;
    Sensors::readRaw();
    Sensors::normalize();
    Motors::update(dt);
    App::tick(dt);
  }

  uint32_t now = millis();
  if (now - lastBat >= 50) { lastBat = now; Battery::update(); }
  if (now - lastSlow >= 20) { lastSlow = now; App::slowUpdate(); }

  // powered up without a display: go straight to "armed" (start when placed on the line)
  if (!bootArmChecked && now - bootMs > 1500) {
    bootArmChecked = true;
    if (!UI::present() && S.autoArm && S.calValid && App::mode() == App::MENU) App::arm(false);
  }

  Buzzer::update();
  Console::poll();
  if (App::mode() != App::RUN || now % 10 == 0) UI::update();

  // status LED: slow blink idle, fast blink armed, solid while running
  uint32_t period = App::mode() == App::RUN ? 0 : App::mode() == App::ARMED ? 200 : 1000;
  digitalWrite(PIN_STATUS_LED, period == 0 ? LOW : ((now / (period / 2)) & 1) ? HIGH : LOW);
}
