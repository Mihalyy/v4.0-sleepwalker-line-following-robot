// Table of tunable settings, shared by the OLED menu and the serial "get"/"set" commands.
#pragma once
#include <Arduino.h>

enum ParamType : uint8_t { P_FLOAT, P_U8, P_ENUM };

struct Param {
  const char *key;      // serial name
  const char *label;    // menu label (<= 12 chars)
  ParamType type;
  void *ptr;
  float step, lo, hi;
  uint8_t dec;          // decimals shown
  const char *const *names;  // P_ENUM labels
};

extern const Param PARAMS[];
extern const int NUM_PARAMS;

const Param *findParam(const char *key);
float paramGet(const Param *p);
void  paramSet(const Param *p, float v);   // clamps to lo..hi
void  paramFormat(const Param *p, char *buf, size_t n);
