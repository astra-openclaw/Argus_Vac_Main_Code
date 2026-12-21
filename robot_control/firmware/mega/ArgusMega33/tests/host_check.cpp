#include <cassert>
#include <cstring>
#include "../Protocol.h"

using namespace argus33;

Frame request(const char command, const Control& control, uint32_t sequence = 0,
              int left = 0, int right = 0) {
  return {command, control.boot, control.epoch, sequence, left, right};
}

int main() {
  assert(crc16("123456789", 9) == 0x29b1);
  char text[MaxFrame];
  const char* payload = "D,1,2,4294967295,-100,100";
  snprintf(text, sizeof(text), "@%s,%04X", payload, unsigned(crc16(payload, strlen(payload))));
  Frame parsed, reply;
  assert(parse(text, parsed) && parsed.sequence == UINT32_MAX);
  assert(parsed.left == -100 && parsed.right == 100);
  char invalid[] = "@A,1,2,0,0,0,0000";
  assert(!parse(invalid, parsed));

  Control control;
  control.boot = 7;
  auto oldArm = request('A', control);
  assert(control.accept(oldArm, 100, reply));
  auto drive = request('D', control, 1, -12, 34);
  assert(control.accept(drive, 110, reply));
  assert(control.armed && control.left == -12 && control.right == 34);
  // Health probes cannot prolong a driving lease.
  assert(control.accept({'Q', 0, 0, 91, 0, 0}, 400, reply));
  control.tick(459);
  assert(control.armed);
  control.tick(460);
  assert(!control.armed && control.left == 0 && control.right == 0);
  assert(!control.accept(oldArm, 461, reply));
  assert(!control.accept(drive, 462, reply));

  assert(control.accept(request('A', control), 500, reply));
  auto valid = request('D', control, 1, 10, 20);
  assert(control.accept(valid, 510, reply));
  assert(!control.accept(valid, 520, reply));  // duplicate revokes
  assert(!control.armed && control.left == 0 && control.right == 0);
  assert(control.accept(request('A', control), 530, reply));
  auto staleArm = request('A', control);
  assert(control.accept({'S', 0, 0, 12, 0, 0}, 531, reply));
  assert(!control.armed && !control.accept(staleArm, 532, reply));

  // A fresh boot does not accept commands from an earlier boot.
  Control rebooted;
  rebooted.boot = 8;
  assert(!rebooted.accept(oldArm, 0, reply));
  // Watchdog remains correct across millis() wrap.
  assert(rebooted.accept(request('A', rebooted), UINT32_MAX - 100, reply));
  rebooted.tick(249);
  assert(!rebooted.armed);

  assert(formatAck(text, sizeof(text), {'S', 8, 2, 12, 0, 0}));
  assert(strncmp(text, "!S,8,2,12,0,0,", 14) == 0);
  puts("PASS V3.3 Mega protocol, replay rejection, Stop and independent lease");
}
