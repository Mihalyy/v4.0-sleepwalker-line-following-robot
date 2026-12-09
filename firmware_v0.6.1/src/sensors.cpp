#include "sensors.h"
#include "settings.h"

namespace Sensors {

// x of U1..U16 in the robot frame (doc section 5.2). The wing sensors also sit further back
// (y up to 27 mm) but only x matters for the steering error.
const float posX[NUM_SENSORS] = {
  -67.64f, -59.93f, -51.32f, -40.93f, -28.0f, -20.0f, -12.0f, -4.0f,
    4.0f,   12.0f,   20.0f,   28.0f,   40.93f,  51.32f,  59.93f,  67.64f };

uint16_t raw[NUM_SENSORS];
uint16_t val[NUM_SENSORS];
bool dead[NUM_SENSORS];
uint16_t calLo[NUM_SENSORS], calHi[NUM_SENSORS];

static const uint16_t MIN_RANGE = 250;      // ADC counts of white/black contrast needed
static const uint32_t MUX_SETTLE_US = 4;
static const uint32_t LED_SETTLE_US = 250;  // phototransistor with 4K7 load is slow

// ---- bare-metal ADC1: ~3 us per conversion (analogRead() re-initialises the ADC every call) ----
static void adcInit() {
  __HAL_RCC_ADC1_CLK_ENABLE();
  ADC->CCR = (ADC->CCR & ~ADC_CCR_ADCPRE) | ADC_CCR_ADCPRE_0;  // PCLK2 / 4 = 21 MHz
  ADC1->CR1 = 0;                                               // 12-bit, no scan
  ADC1->CR2 = ADC_CR2_ADON;
  ADC1->SMPR2 = (3u << (3 * ADC_CH_SIG)) | (7u << (3 * ADC_CH_VBAT));  // 56 / 480 cycles
  ADC1->SQR1 = 0;                                              // 1 conversion
  delayMicroseconds(20);
}

static inline uint16_t adcRead(uint8_t ch) {
  ADC1->SQR3 = ch;
  ADC1->SR = 0;
  ADC1->CR2 |= ADC_CR2_SWSTART;
  uint32_t guard = 0;
  while (!(ADC1->SR & ADC_SR_EOC)) { if (++guard > 20000) return 0; }
  return (uint16_t)ADC1->DR;
}

static inline void muxSelect(uint8_t ch) {
  // S0..S3 = PA4..PA7: set the 1-bits and reset the 0-bits in one store
  GPIOA->BSRR = ((uint32_t)(ch & 0xF) << 4) | ((uint32_t)(~ch & 0xF) << (4 + 16));
}

void ledsOn(bool on) { digitalWrite(PIN_LED_GATE, on ? HIGH : LOW); }

void begin() {
  pinMode(PIN_SIG, INPUT_ANALOG);
  pinMode(PIN_VBAT, INPUT_ANALOG);
  pinMode(PIN_S0, OUTPUT); pinMode(PIN_S1, OUTPUT);
  pinMode(PIN_S2, OUTPUT); pinMode(PIN_S3, OUTPUT);
  pinMode(PIN_LED_GATE, OUTPUT);
  ledsOn(true);
  adcInit();
  for (int i = 0; i < NUM_SENSORS; i++) { raw[i] = 0; val[i] = 0; dead[i] = false; }
}

uint16_t readOne(uint8_t ch) {
  muxSelect(ch);
  delayMicroseconds(MUX_SETTLE_US);
  adcRead(ADC_CH_SIG);              // throw-away conversion after switching
  return adcRead(ADC_CH_SIG);
}

uint16_t readVbatRaw() { adcRead(ADC_CH_VBAT); return adcRead(ADC_CH_VBAT); }

void readRaw() {
  for (uint8_t ch = 0; ch < NUM_SENSORS; ch++) raw[ch] = readOne(ch);
  if (S.ambient) {
    ledsOn(false);
    delayMicroseconds(LED_SETTLE_US);
    for (uint8_t ch = 0; ch < NUM_SENSORS; ch++) {
      uint16_t amb = readOne(ch);
      raw[ch] = raw[ch] > amb ? raw[ch] - amb : 0;
    }
    ledsOn(true);
  }
}

void normalize() {
  for (int i = 0; i < NUM_SENSORS; i++) {
    int lo = S.calMin[i], hi = S.calMax[i];
    int range = hi - lo;
    if (!S.calValid || range < MIN_RANGE) {
      dead[i] = S.calValid;          // uncalibrated: not dead, just crude
      if (!S.calValid) { lo = 300; hi = 3000; range = hi - lo; }
      else { val[i] = 0; continue; }
    } else dead[i] = false;
    // black reflects less -> lower voltage -> higher "on line" value
    int v = (int32_t)(hi - (int)raw[i]) * 1000 / range;
    v = constrain(v, 0, 1000);
    if (S.lineWhite) v = 1000 - v;
    val[i] = (uint16_t)v;
  }
}

void calStart() {
  for (int i = 0; i < NUM_SENSORS; i++) { calLo[i] = 4095; calHi[i] = 0; }
}

void calUpdate() {
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (raw[i] < calLo[i]) calLo[i] = raw[i];
    if (raw[i] > calHi[i]) calHi[i] = raw[i];
  }
}

int calFinish() {
  int good = 0;
  for (int i = 0; i < NUM_SENSORS; i++) if (calHi[i] > calLo[i] + MIN_RANGE) good++;
  if (good == 0) return 0;  // keep the old calibration
  for (int i = 0; i < NUM_SENSORS; i++) {
    // shrink the range a little so real readings reach 0 and 1000
    int span = (int)calHi[i] - (int)calLo[i];
    S.calMin[i] = calLo[i] + span / 20;
    S.calMax[i] = calHi[i] - span / 20;
  }
  S.calValid = 1;
  normalize();
  return good;
}

int goodChannels() {
  if (!S.calValid) return 0;
  int g = 0;
  for (int i = 0; i < NUM_SENSORS; i++) if (S.calMax[i] > S.calMin[i] + MIN_RANGE) g++;
  return g;
}

}  // namespace Sensors
