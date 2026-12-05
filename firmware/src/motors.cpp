#include "motors.h"
#include "config.h"
#include "settings.h"
#include "sensors.h"

namespace Motors {

static HardwareTimer *pwmTim = nullptr;
static uint32_t pwmTop = 1;
static TIM_HandleTypeDef hEncL, hEncR;

static int32_t cntL = 0, cntR = 0;
static uint16_t lastRawL = 0, lastRawR = 0;
static const int RING = 8;                 // speed window = 8 ticks = 16 ms
static int32_t ringL[RING], ringR[RING];
static uint32_t ringT[RING];
static int ringIdx = 0;
static float spdL = 0, spdR = 0;

static bool closedLoop = false;            // setSpeed() active (vs setPwm())
static float tgtL = 0, tgtR = 0;
static float iL = 0, iR = 0;
static int outL = 0, outR = 0;
static bool fault = false;
static uint32_t faultMs = 0;

static void encInit(TIM_HandleTypeDef &h, TIM_TypeDef *inst, uint16_t pins, uint8_t af) {
  GPIO_InitTypeDef g = {};
  g.Pin = pins;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_PULLUP;          // board has 10k pull-ups too; this helps on the breadboard
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Alternate = af;
  HAL_GPIO_Init(GPIOB, &g);

  h.Instance = inst;
  h.Init.Prescaler = 0;
  h.Init.CounterMode = TIM_COUNTERMODE_UP;
  h.Init.Period = 0xFFFF;
  h.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  h.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  TIM_Encoder_InitTypeDef e = {};
  e.EncoderMode = TIM_ENCODERMODE_TI12;    // x4 counting
  e.IC1Polarity = TIM_ICPOLARITY_RISING;
  e.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  e.IC1Prescaler = TIM_ICPSC_DIV1;
  e.IC1Filter = 8;                         // digital glitch filter
  e.IC2Polarity = TIM_ICPOLARITY_RISING;
  e.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  e.IC2Prescaler = TIM_ICPSC_DIV1;
  e.IC2Filter = 8;
  HAL_TIM_Encoder_Init(&h, &e);
  HAL_TIM_Encoder_Start(&h, TIM_CHANNEL_ALL);
}

void begin() {
  pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, LOW);
  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  digitalWrite(PIN_AIN1, LOW); digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW); digitalWrite(PIN_BIN2, LOW);

  pwmTim = new HardwareTimer(TIM1);
  pwmTim->setMode(1, TIMER_OUTPUT_COMPARE_PWM1, PIN_PWMA);
  pwmTim->setMode(2, TIMER_OUTPUT_COMPARE_PWM1, PIN_PWMB);
  pwmTim->setOverflow(PWM_FREQ_HZ, HERTZ_FORMAT);
  pwmTop = pwmTim->getOverflow(TICK_FORMAT);
  pwmTim->setCaptureCompare(1, 0, TICK_COMPARE_FORMAT);
  pwmTim->setCaptureCompare(2, 0, TICK_COMPARE_FORMAT);
  pwmTim->resume();

  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();
  __HAL_RCC_TIM4_CLK_ENABLE();
  encInit(hEncL, TIM3, GPIO_PIN_4 | GPIO_PIN_5, GPIO_AF2_TIM3);
  encInit(hEncR, TIM4, GPIO_PIN_6 | GPIO_PIN_7, GPIO_AF2_TIM4);
  resetCounts();
}

void enable(bool on) { digitalWrite(PIN_STBY, on ? HIGH : LOW); }

static void drive(int ch, int cmd) {
  // cmd -1000..1000. PWM low phase = short brake (IN pins stay set) -> fairly linear speed.
  if (cmd > PWM_MAX) cmd = PWM_MAX;
  if (cmd < -PWM_MAX) cmd = -PWM_MAX;
  uint32_t pin1 = ch == 0 ? PIN_AIN1 : PIN_BIN1;
  uint32_t pin2 = ch == 0 ? PIN_AIN2 : PIN_BIN2;
  if (cmd > 0)      { digitalWrite(pin1, HIGH); digitalWrite(pin2, LOW); }
  else if (cmd < 0) { digitalWrite(pin1, LOW);  digitalWrite(pin2, HIGH); }
  else              { digitalWrite(pin1, HIGH); digitalWrite(pin2, HIGH); }  // brake
  uint32_t duty = (uint32_t)abs(cmd) * pwmTop / PWM_MAX;
  if (cmd == 0) duty = pwmTop;  // brake needs PWM high with both IN high
  pwmTim->setCaptureCompare(ch == 0 ? 1 : 2, duty, TICK_COMPARE_FORMAT);
}

static void apply(int l, int r) {
  outL = constrain(l, -PWM_MAX, PWM_MAX);
  outR = constrain(r, -PWM_MAX, PWM_MAX);
  drive(0, S.invL ? -outL : outL);
  drive(1, S.invR ? -outR : outR);
}

void setPwm(int left, int right) { closedLoop = false; apply(left, right); }

void setSpeed(float vL, float vR) {
  if (!closedLoop) { iL = iR = 0; }
  closedLoop = true; tgtL = vL; tgtR = vR;
}

void stop() {
  closedLoop = false; tgtL = tgtR = 0; iL = iR = 0;
  apply(0, 0);
}

void coast() {
  closedLoop = false; tgtL = tgtR = 0; iL = iR = 0;
  outL = outR = 0;
  pwmTim->setCaptureCompare(1, 0, TICK_COMPARE_FORMAT);
  pwmTim->setCaptureCompare(2, 0, TICK_COMPARE_FORMAT);
  digitalWrite(PIN_AIN1, LOW); digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW); digitalWrite(PIN_BIN2, LOW);
  enable(false);
}

float mmPerCount() { return (PI * S.wheelDia) / (S.cpr > 1 ? S.cpr : 1); }

static void readEncoders() {
  uint16_t rl = (uint16_t)TIM3->CNT, rr = (uint16_t)TIM4->CNT;
  int16_t dl = (int16_t)(rl - lastRawL), dr = (int16_t)(rr - lastRawR);
  lastRawL = rl; lastRawR = rr;
  cntL += S.encInvL ? -dl : dl;
  cntR += S.encInvR ? -dr : dr;
  uint32_t now = micros();
  int old = ringIdx;                         // oldest entry
  float dt = (now - ringT[old]) * 1e-6f;
  if (dt > 1e-4f) {
    float k = mmPerCount() / dt;
    float sl = (cntL - ringL[old]) * k, sr = (cntR - ringR[old]) * k;
    spdL += 0.5f * (sl - spdL);
    spdR += 0.5f * (sr - spdR);
  }
  ringL[ringIdx] = cntL; ringR[ringIdx] = cntR; ringT[ringIdx] = now;
  ringIdx = (ringIdx + 1) % RING;
}

static float wheel(float tgt, float meas, float &integ, float ff, float dt) {
  float out = ff * tgt * Battery::comp();
  if (S.speedMode == SPEED_ENCODER && !fault) {
    float e = tgt - meas;
    integ += S.mki * e * dt;
    integ = constrain(integ, -400.0f, 400.0f);
    out += S.mkp * e + integ;
  }
  if (fabsf(tgt) > 1.0f) out += tgt > 0 ? S.deadband : -S.deadband;
  else { integ *= 0.9f; if (fabsf(meas) < 30) out = 0; }
  return out;
}

void update(float dt) {
  readEncoders();
  if (!closedLoop) return;
  int l = (int)wheel(tgtL, spdL, iL, S.ffL, dt);
  int r = (int)wheel(tgtR, spdR, iR, S.ffR, dt);
  apply(l, r);
  // encoder fault: strong PWM for 400 ms but a wheel reads no motion -> fall back to open loop
  if (S.speedMode == SPEED_ENCODER && !fault) {
    bool stuck = (abs(outL) > 350 && fabsf(spdL) < 15) || (abs(outR) > 350 && fabsf(spdR) < 15);
    if (stuck) { if (!faultMs) faultMs = millis(); else if (millis() - faultMs > 400) fault = true; }
    else faultMs = 0;
  }
}

int32_t countL() { return cntL; }
int32_t countR() { return cntR; }
void resetCounts() {
  noInterrupts();
  lastRawL = (uint16_t)TIM3->CNT; lastRawR = (uint16_t)TIM4->CNT;
  interrupts();
  cntL = cntR = 0; spdL = spdR = 0;
  uint32_t now = micros();
  for (int i = 0; i < RING; i++) { ringL[i] = ringR[i] = 0; ringT[i] = now; }
}
float speedL() { return spdL; }
float speedR() { return spdR; }
float distMM() { return 0.5f * (cntL + cntR) * mmPerCount(); }
int pwmL() { return outL; }
int pwmR() { return outR; }
bool encoderFault() { return fault; }
void clearFault() { fault = false; faultMs = 0; }

}  // namespace Motors

namespace Battery {
static float v = 0;
static bool first = true;
void update() {
  float adcV = Sensors::readVbatRaw() * (3.3f / 4095.0f);
  float nv = adcV * S.vbatScale;
  if (first) { v = nv; first = false; } else v += 0.1f * (nv - v);
}
float volts() { return v; }
bool present() { return v > VBAT_PRESENT; }
float comp() {
  if (!present()) return 1.0f;
  return constrain(VBAT_NOMINAL / v, 0.8f, 1.3f);
}
}  // namespace Battery
