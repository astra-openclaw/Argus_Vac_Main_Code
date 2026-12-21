#include <AccelStepper.h>
#include <EEPROM.h>
#include "Protocol.h"

using namespace argus33;

// Preserve the existing Mega STEP/DIR assignments and drive calibration.
AccelStepper leftMotor(AccelStepper::DRIVER, 24, 25);
AccelStepper rightMotor(AccelStepper::DRIVER, 22, 23);
const float MaxStepRate = 3500.0;
const float Acceleration = 4500.0;
Control control;
char input[MaxFrame];
size_t length = 0;
bool collecting = false;
uint32_t lastRamp = 0;

void applyStopped() {
  if (!control.armed) {
    leftMotor.setSpeed(0);
    rightMotor.setSpeed(0);
  }
}

void revoke() {
  control.stop();
  applyStopped();
}

void consume(char value) {
  if (value == '@') {
    // A new header can recover framing, but never preserve a partial command.
    if (collecting) revoke();
    length = 0;
    input[length++] = value;
    collecting = true;
  } else if (value == '\n') {
    if (!collecting) return;
    input[length] = '\0';
    collecting = false;
    Frame request, reply;
    if (!parse(input, request) || !control.accept(request, millis(), reply)) {
      revoke();
      return;
    }
    applyStopped();
    char acknowledgement[MaxFrame];
    if (!formatAck(acknowledgement, sizeof(acknowledgement), reply)) {
      revoke();
      return;
    }
    Serial.print(acknowledgement);
  } else if (collecting) {
    if (length >= sizeof(input) - 1 || value < 32 || value > 126) {
      collecting = false;
      revoke();
    } else {
      input[length++] = value;
    }
  } else {
    // Legacy ASCII and unexpected bytes cannot produce motion.
    revoke();
  }
}

float approach(float current, float target, float change) {
  if (target > current + change) return current + change;
  if (target < current - change) return current - change;
  return target;
}

void configureMotor(AccelStepper& motor) {
  motor.setMaxSpeed(MaxStepRate);
  motor.setPinsInverted(true, false, false);
  motor.setMinPulseWidth(20);
  motor.setSpeed(0);
}

// Two EEPROM records keep the last committed boot identity intact through a
// power loss while writing the next one. No motor session is possible until
// the new record has been written and read back.
const uint8_t BootMarker = 0xA3;
const int BootSlotSize = 9;

uint32_t readBootIdentity(int slot) {
  int address = slot * BootSlotSize;
  if (EEPROM.read(address) != BootMarker) return 0;
  uint32_t identity, inverse;
  EEPROM.get(address + 1, identity);
  EEPROM.get(address + 5, inverse);
  return identity && inverse == ~identity ? identity : 0;
}

uint32_t nextBootIdentity() {
  uint32_t first = readBootIdentity(0);
  uint32_t second = readBootIdentity(1);
  uint32_t prior = first >= second ? first : second;
  if (prior == UINT32_MAX) return 0;
  uint32_t identity = prior + 1;
  int slot = first >= second ? 1 : 0;
  int address = slot * BootSlotSize;
  if (EEPROM.read(address) == BootMarker) EEPROM.update(address, 0);
  if (EEPROM.read(address) == BootMarker) return 0;
  EEPROM.put(address + 1, identity);
  uint32_t inverse = ~identity;
  EEPROM.put(address + 5, inverse);
  EEPROM.update(address, BootMarker);
  return readBootIdentity(slot) == identity ? identity : 0;
}

void setup() {
  Serial.begin(115200);
  configureMotor(leftMotor);
  configureMotor(rightMotor);
  control.boot = nextBootIdentity();
  lastRamp = millis();
}

void loop() {
  control.tick(millis());
  applyStopped();
  // Bound serial work so continuous incoming noise cannot starve the watchdog.
  for (uint8_t i = 0; i < 24 && Serial.available(); ++i) {
    uint8_t value = Serial.read();
    // High-bit framing cannot accidentally drive the old USB legacy sketch.
    if (value & 0x80) consume(char(value & 0x7f));
    else { collecting = false; revoke(); }
    control.tick(millis());
    applyStopped();
  }
  uint32_t now = millis();
  uint32_t elapsed = now - lastRamp;
  if (elapsed >= 10) {
    lastRamp = now;
    if (elapsed > 40) elapsed = 40;
    if (control.armed) {
      float change = Acceleration * elapsed / 1000.0;
      leftMotor.setSpeed(approach(leftMotor.speed(), MaxStepRate * control.left / 100.0, change));
      rightMotor.setSpeed(approach(rightMotor.speed(), -MaxStepRate * control.right / 100.0, change));
    }
  }
  leftMotor.runSpeed();
  rightMotor.runSpeed();
}
