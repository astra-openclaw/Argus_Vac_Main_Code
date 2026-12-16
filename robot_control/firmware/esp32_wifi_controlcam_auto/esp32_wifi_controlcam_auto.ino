
#include <WiFi.h>
#ifdef ARDUINO_ARCH_ESP32
#include <esp_system.h>
#endif
#include <WebServer.h>
#include <errno.h>
#include <stdlib.h>
#include "DriveControl.h"
#include "ControlPacketParser.h"
#include "PhoneStart.h"
#include "ManualGuard.h"
#include "LidarMap.h"

// Argus Vac camera relay and joystick
// Board: NodeMCU-32 / ESP32-WROOM-32

#include "config.h"

// ESP32 -> Arduino Mega Serial1
const int MEGA_RX_PIN = 16;   // ESP32 RX2
const int MEGA_TX_PIN = 17;   // ESP32 TX2 -> Mega D19

const int MEGA_BAUD = 9600;

// Orange Pi GPIO UART: Pi TX -> GPIO25 RX; Pi RX <- GPIO26 TX; shared GND.
const int PI_RX_PIN = 25;
const int PI_TX_PIN = 26;
const int PI_BAUD = 115200;
ControlPacketParser gpioControl;

// Orange Pi -> ESP32 programming USB
const int CAMERA_BAUD = 115200;
const size_t MAX_JPEG = 24000;

// Motor command timing
const unsigned long SEND_INTERVAL = 100;

WebServer server(80);

// CAMERA FRAME BUFFERS

// Two buffers: receiving + completed frame
uint8_t jpegBuffers[2][MAX_JPEG];

uint8_t activeFrame = 0;
size_t activeLength = 0;
bool frameReady = false;
unsigned long frameTime = 0;

// USB preview packet: "AVF1" + uint32 length (little endian) + JPEG.
// USB map packet: "AVL1" + uint32 length (little endian, 72) + 72 range bins.

enum CameraState {
  WAIT_MAGIC,
  READ_LENGTH,
  READ_JPEG
};

CameraState cameraState = WAIT_MAGIC;

const uint8_t MAGIC[4] = {'A','V','F','1'};
const uint8_t MAP_MAGIC[4] = {'A','V','L','1'};
bool controlPacket = false;
bool mapPacket = false;
const uint8_t CONTROL_MAGIC[4] = {0xA5, 0xDA, 0xC3, 0xBC};
const size_t MAX_CONTROL = 160;
char controlBuffer[MAX_CONTROL + 1];
uint8_t mapBuffer[LidarMap::BinCount];
void processControlPacket(char* payload, bool viaGPIO = false);

uint8_t magicPos = 0;
uint8_t lengthPos = 0;
uint32_t expectedLength = 0;
size_t receivedLength = 0;

unsigned long lastCameraByte = 0;

// CONTROL OWNERSHIP AND MEGA OUTPUT

DriveControl control;
ManualGuard manualGuard;
PhoneStart phoneStart;
LidarMap lidarMap;
uint32_t bootId = 0;
int resetReason = 0;
// Longest gap between loop() passes since boot. If this approaches the
// 350 ms drive lease, HTTP or serial work is delaying the Pi's commands.
unsigned long maxLoopGapMs = 0;
bool phoneSessionActive = false;
uint32_t phoneLastHeartbeat = 0;
unsigned long lastMotorSend = 0;

void sendImmediateStop() {
  // End any partial packet before the Mega's single-character stop command.
  Serial2.print("\nS\n");
}

void sendToMega(int left, int right) {
  // Reverse translation while preserving yaw: (L, R) -> (-R, -L).
  Serial2.print("M:");
  Serial2.print(-right);
  Serial2.print(",");
  Serial2.println(-left);
}

void updateMotors() {
  unsigned long now = millis();
  bool expired = manualGuard.tick(control, now);
  expired = control.expire(now) || expired;
  bool phoneOwnsState = phoneSessionActive &&
      ((control.mode == DriveMode::Stopped && control.epoch == phoneStart.epoch) ||
       (control.mode == DriveMode::Automatic && control.epoch == uint32_t(phoneStart.epoch + 1)));
  if (phoneSessionActive && !phoneOwnsState) phoneSessionActive = false;
  if (phoneOwnsState && uint32_t(now - phoneLastHeartbeat) >= 1000) {
    phoneSessionActive = false;
    phoneStart.pending = false;
    control.stop("Phone connection lost; select control again");
    expired = true;
  }
  if (expired) {
    sendImmediateStop();
    lastMotorSend = now;
  }
  if (now - lastMotorSend < SEND_INTERVAL) return;
  lastMotorSend = now;
  if (control.mode == DriveMode::Stopped) {
    sendImmediateStop();
  } else {
    sendToMega(control.left, control.right);
  }
}

// CAMERA SERIAL RECEIVER

void resetCameraParser() {
  cameraState = WAIT_MAGIC;
  magicPos = 0;
  lengthPos = 0;
  expectedLength = 0;
  receivedLength = 0;
  controlPacket = false;
  mapPacket = false;
}

void processCameraByte(uint8_t b) {

  lastCameraByte = millis();

  if (cameraState == WAIT_MAGIC) {

    if (magicPos == 0) {
      controlPacket = b == CONTROL_MAGIC[0];
      mapPacket = false;
    }
    if (!controlPacket && magicPos == 2 && b == MAP_MAGIC[2]) mapPacket = true;
    const uint8_t* expectedMagic = controlPacket ? CONTROL_MAGIC : (mapPacket ? MAP_MAGIC : MAGIC);
    if (b == expectedMagic[magicPos]) {
      magicPos++;
    } else {
      magicPos = (b == MAGIC[0] || b == CONTROL_MAGIC[0]) ? 1 : 0;
      controlPacket = b == CONTROL_MAGIC[0];
      mapPacket = false;
    }

    if (magicPos == 4) {
      cameraState = READ_LENGTH;
      magicPos = 0;
      lengthPos = 0;
      expectedLength = 0;
    }

    return;
  }

  if (cameraState == READ_LENGTH) {
    if (controlPacket && b < 0x80) {
      resetCameraParser();
      return;
    }
    expectedLength |= controlPacket
        ? ((uint32_t)(b & 0x7f) << (7 * lengthPos))
        : ((uint32_t)b << (8 * lengthPos));

    lengthPos++;

    if (lengthPos == (controlPacket ? 2 : 4)) {

      if ((mapPacket && expectedLength != LidarMap::BinCount) ||
          (!mapPacket && (expectedLength < (controlPacket ? 1u : 4u) ||
                          expectedLength > (controlPacket ? MAX_CONTROL : MAX_JPEG)))) {
        resetCameraParser();
        return;
      }

      receivedLength = 0;
      cameraState = READ_JPEG;
    }

    return;
  }

  if (cameraState == READ_JPEG) {

    if (mapPacket) {
      mapBuffer[receivedLength++] = b;
      if (receivedLength == expectedLength) {
        lidarMap.updateBins(mapBuffer, receivedLength, millis());
        resetCameraParser();
      }
      return;
    }

    if (controlPacket) {
      if (b < 0x80) {
        resetCameraParser();
        return;
      }
      controlBuffer[receivedLength++] = (char)(b & 0x7f);
      if (receivedLength == expectedLength) {
        controlBuffer[receivedLength] = '\0';
        // Embedded NUL bytes cannot truncate a validated command.
        if (strlen(controlBuffer) == expectedLength) processControlPacket(controlBuffer);
        resetCameraParser();
      }
      return;
    }

    uint8_t receivingBuffer = 1 - activeFrame;

    jpegBuffers[receivingBuffer][receivedLength++] = b;

    if (receivedLength == expectedLength) {

      uint8_t* image = jpegBuffers[receivingBuffer];

      bool validJPEG =
        image[0] == 0xFF &&
        image[1] == 0xD8 &&
        image[expectedLength - 2] == 0xFF &&
        image[expectedLength - 1] == 0xD9;

      if (validJPEG) {
        activeFrame = receivingBuffer;
        activeLength = expectedLength;
        frameReady = true;
        frameTime = millis();
      }

      resetCameraParser();
    }
  }
}

void receiveCamera() {

  if (cameraState != WAIT_MAGIC &&
      millis() - lastCameraByte > 1500) {
    resetCameraParser();
  }

  // Limit serial processing each pass,
  // so Wi-Fi and motor handling still run.
  int budget = 4096;

  while (Serial.available() > 0 && budget-- > 0) {
    int value = Serial.read();

    if (value >= 0) {
      processCameraByte((uint8_t)value);
    }
  }
}

void receiveGpioControl() {
  gpioControl.expire(millis());
  int budget = 256;
  while (Serial1.available() > 0 && budget-- > 0) {
    int value = Serial1.read();
    if (value >= 0 && gpioControl.feed((uint8_t)value, millis())) {
      processControlPacket(gpioControl.payload, true);
    }
  }
}

// WEBPAGE

#include "PhonePage.h"


// HTTP HANDLERS

void handleHome() {
  server.send_P(200, "text/html", PAGE_HTML);
}

const char* modeName() {
  if (control.mode == DriveMode::Manual) return "manual";
  if (control.mode == DriveMode::Automatic) return "auto";
  return "stopped";
}

void formatState(char* response, size_t capacity, bool includeSession = false,
                 uint32_t requestId = 0, int status = 200) {
  phoneStart.expire(millis(), control.epoch, control.mode == DriveMode::Stopped);
  char token[17];
  char followToken[17];
  snprintf(token, sizeof(token), "%08lx%08lx",
           (unsigned long)(control.session >> 32), (unsigned long)(control.session & 0xffffffff));
  snprintf(followToken, sizeof(followToken), "%08lx%08lx",
           (unsigned long)(phoneStart.requestToken >> 32), (unsigned long)(phoneStart.requestToken & 0xffffffff));
  snprintf(response, capacity,
           "{\"mode\":\"%s\",\"epoch\":%lu,\"reason\":\"%s\","
           "\"boot_id\":%lu,\"uptime_ms\":%lu,\"reset_reason\":%d,"
           "\"lease_ms\":%lu,\"max_auto_percent\":%d,\"left\":%d,\"right\":%d,"
           "\"request_id\":%lu,\"status\":%d,\"follow_pending\":%s,\"follow_token\":\"%s\","
           "\"follow_kind\":\"%s\",\"assist\":%s,\"guard\":\"%s\",\"guard_latched\":%s,"
           "\"max_loop_ms\":%lu%s%s%s}",
           modeName(), (unsigned long)control.epoch, control.reason,
           (unsigned long)bootId, (unsigned long)millis(), resetReason,
           (unsigned long)DriveControl::TimeoutMs, DriveControl::AutoLimit,
           control.left, control.right, (unsigned long)requestId, status,
           phoneStart.pending ? "true" : "false", phoneStart.pending ? followToken : "",
           phoneStart.roaming ? "roam" : "tape",
           manualGuard.selected ? "true" : "false", manualGuard.state(millis()), manualGuard.latched ? "true" : "false",
           (unsigned long)maxLoopGapMs,
           includeSession ? ",\"session\":\"" : "",
           includeSession ? token : "", includeSession ? "\"" : "");
}

void sendState(bool includeSession = false) {
  char response[768];
  formatState(response, sizeof(response), includeSession);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", response);
}

bool parseUnsigned(const String& value, uint32_t& result) {
  if (!value.length() || value.length() > 10) return false;
  for (size_t i = 0; i < value.length(); ++i) {
    if (value[i] < '0' || value[i] > '9') return false;
  }
  errno = 0;
  char* end = nullptr;
  unsigned long long number = strtoull(value.c_str(), &end, 10);
  if (errno || *end || number > UINT32_MAX) return false;
  result = (uint32_t)number;
  return true;
}

bool readUnsigned(const char* key, uint32_t& result) {
  return server.hasArg(key) && parseUnsigned(server.arg(key), result);
}

bool parseToken(const String& value, uint64_t& result) {
  if (value.length() != 16) return false;
  for (size_t i = 0; i < value.length(); ++i) {
    char c = value[i];
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'))) return false;
  }
  errno = 0;
  char* end = nullptr;
  result = strtoull(value.c_str(), &end, 16);
  return !errno && !*end && result != 0;
}

bool readToken(uint64_t& result) {
  return server.hasArg("session") && parseToken(server.arg("session"), result);
}

bool parsePercent(const String& value, int limit, int& result) {
  if (!value.length() || value.length() > 4) return false;
  size_t digit = value[0] == '-' ? 1 : 0;
  if (digit == value.length()) return false;
  for (; digit < value.length(); ++digit) {
    if (value[digit] < '0' || value[digit] > '9') return false;
  }
  char* end = nullptr;
  long number = strtol(value.c_str(), &end, 10);
  if (*end || number < -limit || number > limit) return false;
  result = (int)number;
  return true;
}

bool readPercent(const char* key, int limit, int& result) {
  return server.hasArg(key) && parsePercent(server.arg(key), limit, result);
}

void writeControlBytes(const uint8_t* bytes, size_t count, bool viaGPIO) {
  if (viaGPIO) Serial1.write(bytes, count);
  else Serial.write(bytes, count);
}

void processControlPacket(char* payload, bool viaGPIO) {
  char* parts[7];
  size_t count = 0;
  char* position = payload;
  do {
    if (count == 7) return;
    parts[count++] = position;
    char* comma = strchr(position, ',');
    if (!comma) break;
    *comma = '\0';
    position = comma + 1;
  } while (true);

  uint32_t requestId = 0, epoch = 0, sequence = 0;
  uint64_t token = 0;
  int left = 0, right = 0, status = 400;
  bool includeSession = false;
  bool includeGuardToken = false;
  bool compactReply = false;
  updateMotors();
  if (count >= 2 && parseUnsigned(String(parts[0]), requestId)) {
    if (strcmp(parts[1], "state") == 0 && count == 2) {
      status = 200;
    } else if (viaGPIO && count == 3 && strcmp(parts[1], "map") == 0) {
      // Display only. Return normal status without renewing the drive lease.
      status = lidarMap.updateHex(parts[2], millis()) ? 200 : 400;
    } else if (viaGPIO && strcmp(parts[1], "garm") == 0 && count == 3 &&
               parseUnsigned(String(parts[2]), epoch)) {
      if (epoch != control.epoch) status = 409;
      else {
        token = ((uint64_t)esp_random() << 32) | esp_random();
        manualGuard.connect(token ? token : 1);
        if (manualGuard.tick(control, millis())) sendImmediateStop();
        status = 200; includeGuardToken = true;
      }
    } else if (viaGPIO && strcmp(parts[1], "gupdate") == 0 && count == 5 &&
               parseToken(String(parts[2]), token) && parseUnsigned(String(parts[3]), sequence) &&
               parsePercent(String(parts[4]), 2, left) && left >= 0) {
      status = manualGuard.report(token, sequence, left, millis()) ? 200 : 409;
      if (manualGuard.tick(control, millis())) sendImmediateStop();
    } else if (strcmp(parts[1], "claim") == 0 && count == 4 &&
               parseUnsigned(String(parts[2]), epoch) && parseToken(String(parts[3]), token)) {
      status = phoneStart.claim(epoch, token, control.epoch,
                                control.mode == DriveMode::Stopped, millis()) ? 200 : 409;
    } else if (strcmp(parts[1], "arm") == 0 && count == 3 &&
               parseUnsigned(String(parts[2]), epoch)) {
      token = ((uint64_t)esp_random() << 32) | esp_random();
      if (!token) token = 1;
      if (control.arm(DriveMode::Automatic, epoch, token, millis())) {
        manualGuard.selected = false;
        sendImmediateStop();
        lastMotorSend = millis();
        status = 200;
        includeSession = true;
      } else {
        status = 409;
      }
    } else if (strcmp(parts[1], "drive") == 0 && count == 6 &&
               parseToken(String(parts[2]), token) &&
               parseUnsigned(String(parts[3]), sequence) &&
               parsePercent(String(parts[4]), DriveControl::AutoLimit, left) &&
               parsePercent(String(parts[5]), DriveControl::AutoLimit, right)) {
      status = control.command(DriveMode::Automatic, token, sequence, left, right, millis())
                   ? 204 : 409;
      compactReply = true;
    } else if (strcmp(parts[1], "stop") == 0 && count == 3 &&
               parseToken(String(parts[2]), token)) {
      if (control.stopAutomatic(token, millis())) {
        sendImmediateStop();
        lastMotorSend = millis();
        status = 200;
      } else {
        status = 409;
      }
    }
  }
  char response[768];
  if (compactReply) {
    // Drive commands arrive about 10 times per second. A short reply keeps
    // the UART (and this loop) free: ~80 bytes instead of ~400 at 115200 baud.
    snprintf(response, sizeof(response),
             "{\"request_id\":%lu,\"status\":%d,\"mode\":\"%s\",\"epoch\":%lu,\"boot_id\":%lu}",
             (unsigned long)requestId, status, modeName(), (unsigned long)control.epoch,
             (unsigned long)bootId);
  } else {
    formatState(response, sizeof(response), includeSession, requestId, status);
  }
  if (includeGuardToken) {
    size_t length = strlen(response);
    snprintf(response + length - 1, sizeof(response) - length + 1,
             ",\"guard_token\":\"%08lx%08lx\"}",
             (unsigned long)(manualGuard.token >> 32), (unsigned long)(manualGuard.token & 0xffffffff));
  }
  const uint8_t marker[] = {'A', 'V', 'R', '1'};
  uint32_t length = strlen(response);
  uint8_t lengthBytes[4];
  for (int i = 0; i < 4; ++i) lengthBytes[i] = (length >> (8 * i)) & 0xff;
  writeControlBytes(marker, sizeof(marker), viaGPIO);
  writeControlBytes(lengthBytes, sizeof(lengthBytes), viaGPIO);
  writeControlBytes((const uint8_t*)response, length, viaGPIO);
}

void handleState() {
  updateMotors();
  sendState();
}

void handleLidar() {
  char encoded[LidarMap::BinCount * 2 + 1];
  lidarMap.encodeHex(encoded);
  uint32_t now = millis();
  char response[256];
  snprintf(response, sizeof(response),
           "{\"fresh\":%s,\"age_ms\":%lu,\"step_deg\":5,\"unit_cm\":5,\"sensor_forward_cm\":8,\"bins\":\"%s\"}",
           lidarMap.fresh(now) ? "true" : "false",
           (unsigned long)lidarMap.age(now), encoded);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", response);
}

void handleFollowStart(bool roaming = false) {
  updateMotors();
  uint32_t expectedEpoch;
  if (!readUnsigned("epoch", expectedEpoch)) {
    server.send(400, "text/plain", "Current epoch required");
    return;
  }
  uint64_t token = ((uint64_t)esp_random() << 32) | esp_random();
  if (!token) token = 1;
  if (!phoneStart.request(expectedEpoch, control.epoch, control.mode == DriveMode::Stopped,
                          millis(), token, roaming)) {
    server.send(409, "text/plain", "Press Stop and select control again");
    return;
  }
  phoneSessionActive = true;
  phoneLastHeartbeat = millis();
  sendState();
}

void handleFollowHeartbeat() {
  updateMotors();
  uint64_t token;
  if (!readToken(token) || !phoneSessionActive || token != phoneStart.requestToken) {
    server.send(409, "text/plain", "Phone session ended");
    return;
  }
  phoneLastHeartbeat = millis();
  server.send(204, "text/plain", "");
}

void handleArm(DriveMode mode, bool assisted = false) {
  updateMotors();
  uint32_t expectedEpoch;
  if (!readUnsigned("epoch", expectedEpoch)) {
    server.send(400, "text/plain", "Current epoch required");
    return;
  }
  if (assisted && !manualGuard.clear(millis())) {
    if (expectedEpoch == control.epoch) {
      manualGuard.selected = true;
      manualGuard.latched = true;
      control.stop(manualGuard.code == 1 ? "Camera obstacle; assisted drive stopped"
                                        : "Camera unavailable; assisted drive stopped");
      sendImmediateStop();
    }
    server.send(409, "text/plain", "Camera guard must report a fresh clear view");
    return;
  }
  uint64_t token = ((uint64_t)esp_random() << 32) | esp_random();
  if (!token) token = 1;
  if (!control.arm(mode, expectedEpoch, token, millis())) {
    server.send(409, "text/plain", "State changed; select control again");
    return;
  }
  manualGuard.selected = assisted;
  if (assisted) manualGuard.latched = false;
  sendImmediateStop();
  lastMotorSend = millis();
  sendState(true);
}

void handleCommand(DriveMode mode) {
  updateMotors();
  uint32_t sequence;
  uint64_t token;
  int left, right;
  int limit = mode == DriveMode::Automatic ? DriveControl::AutoLimit : 100;
  if (!readToken(token) || !readUnsigned("seq", sequence) ||
      !readPercent("l", limit, left) || !readPercent("r", limit, right)) {
    server.send(400, "text/plain", "Valid session, sequence and wheel percentages required");
    return;
  }
  if (mode == DriveMode::Manual && manualGuard.selected && !manualGuard.permits(left, right, millis())) {
    if (control.mode == mode && control.session == token) {
      manualGuard.latched = true;
      control.stop("Assisted drive requires clear view and forward 0-35 commands");
      sendImmediateStop();
    }
    server.send(409, "text/plain", "Assisted drive blocked");
    return;
  }
  if (!control.command(mode, token, sequence, left, right, millis())) {
    server.send(409, "text/plain", "Control session expired, superseded or sequence already used");
    return;
  }
  server.send(204, "text/plain", "");
}

void handleStop() {
  control.stop("Operator stop; select control again");
  sendImmediateStop();
  lastMotorSend = millis();
  sendState();
}

void handleAutoStop() {
  updateMotors();
  uint64_t token;
  if (!readToken(token)) {
    server.send(400, "text/plain", "Valid automatic session required");
    return;
  }
  if (!control.stopAutomatic(token, millis())) {
    server.send(409, "text/plain", "Automatic session is no longer current");
    return;
  }
  sendImmediateStop();
  lastMotorSend = millis();
  sendState();
}

void handleFrame() {

  if (!frameReady ||
      millis() - frameTime > 3000) {
    server.send(503, "text/plain", "No fresh frame");
    return;
  }

  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(activeLength);
  server.send(200, "image/jpeg", "");

  WiFiClient client = server.client();

  size_t sent = 0;
  unsigned long start = millis();

  // Send image in chunks to avoid large writes
  while (sent < activeLength &&
         millis() - start < 80) {

    size_t chunk = activeLength - sent;
    if (chunk > 1024) chunk = 1024;

    updateMotors();
    size_t n = client.write(
      jpegBuffers[activeFrame] + sent,
      chunk
    );

    if (n == 0) break;
    sent += n;
  }
}

// SETUP

void setup() {

  // USB serial: Orange Pi JPEG data
  // Must enlarge buffer BEFORE begin()
  Serial.setRxBufferSize(32768);
  Serial.begin(CAMERA_BAUD);
  Serial1.setRxBufferSize(512);
  Serial1.begin(PI_BAUD, SERIAL_8N1, PI_RX_PIN, PI_TX_PIN);

  // Motor commands use UART2.
  Serial2.begin(
    MEGA_BAUD,
    SERIAL_8N1,
    MEGA_RX_PIN,
    MEGA_TX_PIN
  );

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);

  server.on("/", HTTP_GET, handleHome);
  server.on("/drive", HTTP_GET, []() { handleCommand(DriveMode::Manual); });
  server.on("/drive", HTTP_POST, []() { handleCommand(DriveMode::Manual); });
  server.on("/state", HTTP_GET, handleState);
  server.on("/lidar", HTTP_GET, handleLidar);
  server.on("/follow/start", HTTP_POST, []() { handleFollowStart(false); });
  server.on("/roam/start", HTTP_POST, []() { handleFollowStart(true); });
  server.on("/follow/heartbeat", HTTP_POST, handleFollowHeartbeat);
  server.on("/manual/arm", HTTP_POST, []() { handleArm(DriveMode::Manual); });
  server.on("/assist/arm", HTTP_POST, []() { handleArm(DriveMode::Manual, true); });
  server.on("/auto/arm", HTTP_POST, []() { handleArm(DriveMode::Automatic); });
  server.on("/auto/drive", HTTP_POST, []() { handleCommand(DriveMode::Automatic); });
  server.on("/auto/stop", HTTP_POST, handleAutoStop);
  server.on("/stop", HTTP_POST, handleStop);
  server.on("/frame", HTTP_GET, handleFrame);

  server.begin();

  bootId = esp_random();
#ifdef ARDUINO_ARCH_ESP32
  resetReason = static_cast<int>(esp_reset_reason());
#endif
  control.reset(esp_random());
  lastMotorSend = millis();

  // Start stopped
  sendImmediateStop();
}

// MAIN LOOP

void loop() {

  static unsigned long lastLoop = 0;
  unsigned long loopStart = millis();
  if (lastLoop && loopStart - lastLoop > maxLoopGapMs) maxLoopGapMs = loopStart - lastLoop;
  lastLoop = loopStart;

  // Send motor commands before and after camera/HTTP work.
  updateMotors();

  // Read incoming JPEG bytes
  receiveCamera();
  receiveGpioControl();

  // Handle browser requests
  server.handleClient();

  updateMotors();

  delay(1);
}
