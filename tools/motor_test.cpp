// Motor test for the HW-039 driver: 0 -> 100 -> -100 -> 0 %, then repeats after 3 s.
// Run: pio run -e motor_test -t upload -t monitor
#include <Arduino.h>

const int RPWM = 23;     // forward
const int LPWM = 19;     // reverse
const int STEP_MS = 50;  // time per 1 %: 5 s from 0 to 100

void setMotor(int percent) {
  int duty = abs(percent) * 255 / 100;
  ledcWrite(percent > 0 ? LPWM : RPWM, 0);  // never both at once
  ledcWrite(percent > 0 ? RPWM : LPWM, duty);
}

void ramp(int from, int to) {
  int step = to > from ? 1 : -1;
  for (int p = from; p != to + step; p += step) {
    setMotor(p);
    if (p % 10 == 0) Serial.printf("PWM %d %%\n", p);
    delay(STEP_MS);
  }
}

void setup() {
  ledcAttach(RPWM, 20000, 8);  // 20 kHz, 0-255
  ledcAttach(LPWM, 20000, 8);
  setMotor(0);
  Serial.begin(115200);
  Serial.println("\nMotor test starts in 3 s");
}

void loop() {
  delay(3000);
  ramp(0, 100);
  ramp(100, -100);
  ramp(-100, 0);
}
