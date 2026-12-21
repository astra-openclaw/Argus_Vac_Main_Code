#pragma once

#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace argus33 {

const uint32_t LeaseMs = 350;
const size_t MaxFrame = 80;

uint16_t crc16(const char* data, size_t size) {
  uint16_t crc = 0xffff;
  for (size_t i = 0; i < size; ++i) {
    crc ^= uint16_t(uint8_t(data[i])) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit)
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

struct Frame {
  char command;
  uint32_t boot;
  uint32_t epoch;
  uint32_t sequence;
  int left;
  int right;
};

bool number(const char*& pos, uint32_t& result, uint32_t maximum) {
  result = 0;
  if (*pos < '0' || *pos > '9') return false;
  do {
    uint32_t digit = *pos++ - '0';
    if (result > maximum / 10 || (result == maximum / 10 && digit > maximum % 10))
      return false;
    result = result * 10 + digit;
  } while (*pos >= '0' && *pos <= '9');
  return true;
}

bool percent(const char*& pos, int& result) {
  bool negative = *pos == '-';
  if (negative) ++pos;
  uint32_t magnitude;
  if (!number(pos, magnitude, 100)) return false;
  result = negative ? -int(magnitude) : int(magnitude);
  return true;
}

bool comma(const char*& pos) {
  if (*pos != ',') return false;
  ++pos;
  return true;
}

bool parse(char* frame, Frame& out) {
  if (frame[0] != '@') return false;
  char* checksum = strrchr(frame, ',');
  if (!checksum || strlen(checksum + 1) != 4) return false;
  uint16_t expected = 0;
  for (const char* p = checksum + 1; *p; ++p) {
    uint8_t digit;
    if (*p >= '0' && *p <= '9') digit = *p - '0';
    else if (*p >= 'A' && *p <= 'F') digit = *p - 'A' + 10;
    else return false;
    expected = (expected << 4) | digit;
  }
  if (crc16(frame + 1, checksum - frame - 1) != expected) return false;
  *checksum = '\0';
  const char* pos = frame + 1;
  out.command = *pos++;
  return (out.command == 'Q' || out.command == 'A' || out.command == 'D' || out.command == 'S')
      && comma(pos) && number(pos, out.boot, UINT32_MAX)
      && comma(pos) && number(pos, out.epoch, UINT32_MAX)
      && comma(pos) && number(pos, out.sequence, UINT32_MAX)
      && comma(pos) && percent(pos, out.left)
      && comma(pos) && percent(pos, out.right) && *pos == '\0';
}

bool formatAck(char* output, size_t capacity, const Frame& f) {
  char payload[MaxFrame];
  int length = snprintf(payload, sizeof(payload), "%c,%lu,%lu,%lu,%d,%d",
      f.command, (unsigned long)f.boot, (unsigned long)f.epoch,
      (unsigned long)f.sequence, f.left, f.right);
  if (length <= 0 || size_t(length) >= sizeof(payload)) return false;
  int written = snprintf(output, capacity, "!%s,%04X\n", payload,
      unsigned(crc16(payload, length)));
  return written > 0 && size_t(written) < capacity;
}

// Motor callbacks are performed by the sketch immediately after this state changes.
struct Control {
  uint32_t boot = 0;
  uint32_t epoch = 1;
  uint32_t sequence = 0;
  uint32_t renewed = 0;
  bool armed = false;
  int left = 0, right = 0;

  void stop() {
    armed = false;
    left = right = 0;
    sequence = 0;
    if (epoch != UINT32_MAX) ++epoch;
  }

  void tick(uint32_t now) {
    if (armed && uint32_t(now - renewed) >= LeaseMs) stop();
  }

  bool accept(const Frame& request, uint32_t now, Frame& reply) {
    tick(now);
    if (request.command == 'S') {
      stop();
      if (request.left || request.right) return false;
    } else if (request.command == 'Q') {
      if (request.boot || request.epoch || request.left || request.right) {
        stop();
        return false;
      }
    } else if (request.command == 'A') {
      if (!boot || epoch == UINT32_MAX || armed || request.boot != boot ||
          request.epoch != epoch || request.sequence || request.left || request.right) {
        stop();
        return false;
      }
      armed = true;
      sequence = 0;
      renewed = now;
    } else if (request.command == 'D') {
      if (!armed || request.boot != boot || request.epoch != epoch ||
          sequence == UINT32_MAX || request.sequence != sequence + 1) {
        stop();
        return false;
      }
      sequence = request.sequence;
      renewed = now;
      left = request.left;
      right = request.right;
    } else {
      stop();
      return false;
    }
    reply = {request.command, boot, epoch, request.sequence, left, right};
    return true;
  }
};

}  // namespace argus33
