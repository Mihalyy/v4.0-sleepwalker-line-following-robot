// Serial console on USB-C (CDC) and J5 (USART2, A2/A3), both at 115200. Type "help".
#pragma once
#include <Arduino.h>

class DualOut : public Print {
public:
  size_t write(uint8_t c) override;
  size_t write(const uint8_t *buf, size_t n) override;
};
extern DualOut out;

namespace Console {
  void begin();
  void poll();            // read commands, run streams
  void telemetry();       // one run-data line (called from RUN at 50 Hz when enabled)
  void printSurface(int idx);
}
