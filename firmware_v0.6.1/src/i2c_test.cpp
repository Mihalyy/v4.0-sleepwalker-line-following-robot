#include <Wire.h>
void setup() {
  Serial.begin(115200);
  Wire.setSCL(PB8); Wire.setSDA(PB9); Wire.begin();
  pinMode(PB0, INPUT_PULLDOWN); pinMode(PB1, INPUT_PULLDOWN);
  pinMode(PB2, INPUT);          // already pulled down on the Black Pill
  pinMode(PC15, INPUT_PULLUP);  // DET
}
void loop() {
  for (byte a = 1; a < 127; a++) { Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.print("I2C 0x"); Serial.println(a, HEX); } }
  Serial.print("UP "); Serial.print(digitalRead(PB0));
  Serial.print("  DOWN "); Serial.print(digitalRead(PB1));
  Serial.print("  SELECT "); Serial.print(digitalRead(PB2));
  Serial.print("  plugged "); Serial.println(!digitalRead(PC15));
  delay(500);
}