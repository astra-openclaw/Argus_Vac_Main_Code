// Offline only: simulated millis and speed storage, no step pulses or motor.
#include <cassert>
#include <cstdio>
#include <AccelStepper.h>
unsigned long simulated_ms = 0;
#define millis() simulated_ms
#include "../Arduino_Mega_Manual_Control/Arduino_Mega_Manual_Control.ino"
#undef millis

int ramp(int percent) {
  drive(percent, 0);
  unsigned long start = simulated_ms;
  while (leftMotor.speed() != leftTarget) {
    ++simulated_ms;
    updateMotorSpeeds();
    assert(simulated_ms-start < 2000);
  }
  return simulated_ms-start;
}
int main() {
  setup();
  for (int p : {12, 18, 35, 100}) {
    int up = ramp(p);
    int reverse = ramp(-p);
    int zero = ramp(0);
    printf("%d%%: up %d ms; reversal %d ms; ramp to zero %d ms\n",p,up,reverse,zero);
    int rate = p * 35;
    assert(up == 10*((rate+44)/45) && zero == up);
    assert(reverse == 10*((2*rate+44)/45));
  }
  ramp(35);
  for (char c : {'M',':','0',',','0','\n'}) handleInput(espParser,c);
  assert(leftTarget == 0 && leftMotor.speed() == 1225);
  handleInput(espParser,'S');
  assert(leftMotor.speed()==0 && !linkActive);
  drive(35,35);
  simulated_ms += 100;
  updateMotorSpeeds();
  assert(leftMotor.speed()==180);
  puts("PASS: ramped zero, explicit S, elapsed-time cap");
}
