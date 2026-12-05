#include "buzzer.h"
#include "config.h"
#include "settings.h"

namespace Buzzer {

struct Note { uint16_t hz, ms; };
static HardwareTimer *tim = nullptr;
static Note q[24];
static uint8_t head = 0, tail = 0;
static bool playing = false;
static uint32_t noteEnd = 0;
static volatile bool level = false;

// J7 is an MH-FMD module: "low-level trigger" (PNP driver), so LOW = coil on.
// Idle the pin HIGH, otherwise the coil draws DC current the whole time.
static inline void buzzerIdle() { GPIOB->BSRR = GPIO_PIN_14; level = true; }

static void isr() {
  level = !level;
  GPIOB->BSRR = level ? GPIO_PIN_14 : ((uint32_t)GPIO_PIN_14 << 16);
}

void begin() {
  pinMode(PIN_BUZZER, OUTPUT);
  buzzerIdle();
  tim = new HardwareTimer(TIM5);
  tim->attachInterrupt(isr);
}

static void startNote(const Note &n) {
  if (n.hz == 0 || !S.buzzer) { tim->pause(); buzzerIdle(); }
  else { tim->pause(); tim->setOverflow(2u * n.hz, HERTZ_FORMAT); tim->resume(); }
  noteEnd = millis() + n.ms;
  playing = true;
}

void silence() {
  head = tail = 0; playing = false;
  if (tim) tim->pause();
  buzzerIdle();
}

void tone(uint16_t hz, uint16_t ms) {
  uint8_t next = (tail + 1) % 24;
  if (next == head) return;           // queue full
  q[tail] = {hz, ms};
  tail = next;
}

void update() {
  if (playing && (int32_t)(millis() - noteEnd) < 0) return;
  if (head != tail) { startNote(q[head]); head = (head + 1) % 24; }
  else if (playing) { playing = false; tim->pause(); buzzerIdle(); }
}

bool busy() { return playing || head != tail; }

void play(Sound s) {
  switch (s) {
    case CLICK:      tone(3000, 15); break;
    case OK:         tone(2000, 60); break;
    case ERROR:      tone(400, 300); break;
    case START:      tone(2000, 80); tone(0, 120); tone(2000, 80); break;
    case GO:         tone(3200, 150); break;
    case CHECKPOINT: tone(3500, 50); tone(0, 30); tone(3500, 50); break;
    case LOST:       tone(1200, 120); tone(800, 120); tone(500, 250); break;
    case FINISH:     tone(1500, 100); tone(2000, 100); tone(2600, 200); break;
    case BATTERY:    tone(500, 200); tone(0, 100); tone(500, 200); tone(0, 100); tone(500, 200); break;
    case SAVED:      tone(2500, 50); tone(0, 40); tone(3000, 80); break;
    case ARMED:      tone(1800, 40); break;
    case BOOT:       tone(1400, 120); tone(0, 40); tone(1870, 120); tone(0, 40); tone(2490, 180); break;
  }
}

// Power-on tune, like a drone ESC: three rising notes, then one short beep per LiPo cell,
// then a long "ready" beep. On USB/bench power (no battery) only the rising notes play.
// A pack below VBAT_WARN ends with the low-battery tone instead of the ready beep.
void startup(float vbat, bool battery) {
  play(BOOT);
  if (!battery) return;
  int cells = (int)ceilf(vbat / 4.35f);              // 4.35 V = LiHV full, so 12.6 V reads as 3 cells
  cells = constrain(cells, 1, 6);
  tone(0, 350);
  for (int i = 0; i < cells; i++) { tone(2490, 90); tone(0, 160); }
  tone(0, 200);
  if (vbat < VBAT_WARN) play(BATTERY);
  else tone(1870, 400);                              // long "ready" beep
}

}  // namespace Buzzer
