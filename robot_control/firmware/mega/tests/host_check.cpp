#include <cassert>
#include <string>
#include "../Arduino_Mega_Manual_Control/Arduino_Mega_Manual_Control.ino"

void feed(const std::string &bytes) {
  for (char c : bytes) handleInput(espParser, c);
}

int main() {
  setup();
  feed("M:35,-12\r\n");
  assert(linkActive && leftTarget == 1225 && rightTarget == 420);
  for (auto bad : {"M:12,13junk\n", "M:999999,1\n", "M:1,101\n", "M:,2\n",
                   "M:000000000000000000000000000000000F12\n", "M:1,2S1\n"}) {
    feed("M:-100,100;");
    assert(linkActive && leftTarget == -3500 && rightTarget == -3500);
    feed(bad);
    assert(!linkActive && leftTarget == 0 && rightTarget == 0);
  }
  feed("M:20,20\nM:1,X");
  assert(!linkActive);
  handleInput(usbParser, 'F');
  feed("S");
  assert(!linkActive);
  feed("F\nM:10,10\n");
  assert(linkActive && leftTarget == 350);
  feed("\nS\n");
  assert(!linkActive);
  // Legacy letters drive only from USB. From the ESP32 link they are ignored,
  // so a frame that lost its 'M' cannot become a 50% drive command.
  feed("F");
  assert(!linkActive);
  feed(":12,12\n");
  assert(!linkActive && leftTarget == 0 && rightTarget == 0);
  handleInput(usbParser, 'F');
  assert(linkActive);
  feed("X");
  assert(!linkActive);
  puts("PASS Mega: valid commands, malformed frames, overflows, recovery, Stop and USB-only legacy letters");
}
