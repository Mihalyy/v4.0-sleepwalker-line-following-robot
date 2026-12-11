// Sleepwalker firmware: pins and fixed constants.
// Pin map from "Line Following Robot V4.0.md", section 6.3 (checked against the V4.0 board).
#pragma once
#include <Arduino.h>

#define FW_NAME    "Sleepwalker"
#define FW_VERSION "0.6.2"

// ---------- Sensor wing (J4: 3V3, SIG, GND, S0, S1, S2, S3, LED_GATE) ----------
#define PIN_SIG        PA0   // mux output -> ADC1 channel 0
#define ADC_CH_SIG     0
#define PIN_S0         PA4   // S0..S3 must stay on PA4..PA7 (written in one BSRR store)
#define PIN_S1         PA5
#define PIN_S2         PA6
#define PIN_S3         PA7
#define PIN_LED_GATE   PB10  // high = all 16 IR LEDs on (Q1 AO3400, 10k pull-down)

// ---------- Battery sense: R3 10k / R4 2K2 divider on A1 ----------
#define PIN_VBAT       PA1
#define ADC_CH_VBAT    1
#define VBAT_DIVIDER   5.545f  // battery V = ADC V x 5.545
#define VBAT_NOMINAL   11.1f   // 3S nominal, used for speed compensation
#define VBAT_PRESENT   6.0f    // below this we assume USB / bench power (no battery)
#define VBAT_WARN      10.5f
#define VBAT_CUTOFF    9.9f

// ---------- TB6612FNG.  Channel A = left motor (J2), channel B = right motor (J3) ----------
#define PIN_PWMA       PA8   // TIM1_CH1
#define PIN_PWMB       PA9   // TIM1_CH2
#define PIN_STBY       PA10  // 10k pull-down R6: driver off until we drive it high
#define PIN_AIN1       PB12
#define PIN_AIN2       PB13
#define PIN_BIN1       PA15  // JTDI after reset; pinMode() turns it into a GPIO (SWD still works)
#define PIN_BIN2       PB3   // JTDO/SWO after reset; same as above
#define PWM_FREQ_HZ    20000
#define PWM_MAX        1000  // motor commands are -1000..+1000
#define PWM_SLEW_PER_S 20000 // PWM ramp limit: 0 -> full in 50 ms, full fwd -> full rev in 100 ms
#define MOTOR_R_OHM    3.5f  // JGA25-370 winding, measured 3.5 / 4.2 ohm (11 Dec)
#define MOTOR_I_LIMIT  1.5f  // estimated current cap per motor, A (TB6612: 1.2 A cont., 3.2 A peak)
#define STALL_PWM      250   // stall cut-out: |PWM| above this ...
#define STALL_SPEED    20    // ... with the wheel below this many mm/s ...
#define STALL_MS       300   // ... for this long -> motors off, run stops ("stalled")

// ---------- Encoders (hardware quadrature) ----------
// Left  = PB4 (A) / PB5 (B) on TIM3.  Right = PB6 (A) / PB7 (B) on TIM4.

// ---------- Display board (J6: GND, 3V3, SCL, SDA, BTN1, BTN2, BTN3, DET) ----------
#define PIN_SCL        PB8
#define PIN_SDA        PB9
#define PIN_BTN_PREV   PB0   // BTN1, switches to 3V3
#define PIN_BTN_NEXT   PB1   // BTN2, switches to 3V3
#define PIN_BTN_OK     PB2   // BTN3, switches to 3V3 (hold = Back)
#define PIN_DISP_DET   PC15  // display ties it to GND
#define OLED_ADDR      0x3C

// ---------- Buzzer J7 (passive): tone made by TIM5 interrupt, NOT hardware PWM ----------
// PB14's only timer output is TIM1_CH2N, the complement of PWMB, so it must stay a GPIO.
#define PIN_BUZZER     PB14

// ---------- Misc ----------
#define PIN_STATUS_LED PC13  // Black Pill blue LED, active low
#define PIN_J5_TX      PA2   // USART2 on J5
#define PIN_J5_RX      PA3
// NOTE: the Black Pill "KEY" button is on PA0 (= SIG). Don't press it while running.

// ---------- Control loop ----------
#define TICK_US        2000  // 500 Hz: read 16 sensors, update PID and wheel speed loops
#define NUM_SENSORS    16
#define TRACK_WIDTH_MM 186.0f  // wheel centre to wheel centre (frame draft 4); pivot angle + dead-end odometry
#define SENSOR_ARM_MM  172.0f  // wheel axle to sensor row (frame draft 4); where a junction really is
