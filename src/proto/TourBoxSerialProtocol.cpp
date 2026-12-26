#include "proto/TourBoxSerialProtocol.h"

#include <string.h>

namespace navio {
namespace tourbox {
namespace {

constexpr uint8_t kUnlockResponse[kUnlockResponseSize] = {
    0x21, 0xC0, 0x31, 0x7C, 0xE5, 0x7A, 0xA0, 0xDA,
    0x16, 0xD7, 0x68, 0xBD, 0xF0, 0x00, 0x00, 0x00,
    0x11, 0x00, 0x00, 0x06, 0x00, 0x01, 0x01, 0x01,
    0x00, 0x00
};

constexpr uint8_t kConfigSlots[kConfigSlotCount] = {
    0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0B, 0x0C, 0x0D,
    0x0E, 0x0F, 0x26, 0x27, 0x28, 0x29, 0x3B, 0x3C, 0x3D,
    0x3E, 0x3F, 0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46,
    0x47, 0x48, 0x49, 0x4A, 0x4B, 0x4C, 0x4D, 0x4E, 0x4F,
    0x50, 0x51, 0x52, 0x53, 0x54, 0xA8, 0xA9, 0xAA, 0xAB
};

constexpr uint8_t kD5Mask[kD5BodySize] = {
    0xFB, 0x12, 0x88, 0x98, 0xA7, 0xF8,
    0x3A, 0x6F, 0xDB, 0x35, 0xEC, 0x5B
};

}  // namespace

namespace {
constexpr uint8_t kButtonPressCodes[] = {
    0x00, 0x01, 0x02, 0x03, 0x10, 0x11, 0x12, 0x13, 0x22, 0x23, 0x2A
};
constexpr uint8_t kEncoderCwCodes[] = {0x49, 0x44, 0x4F};
constexpr uint8_t kEncoderCcwCodes[] = {0x09, 0x04, 0x0F};
constexpr uint8_t kEncoderClickCodes[] = {0x0A, 0x37, 0x38};
}  // namespace

bool buttonEventCode(ButtonControl control, bool pressed, uint8_t* code) {
  const size_t index = static_cast<size_t>(control);
  if (!code || index >= sizeof(kButtonPressCodes)) return false;
  *code = kButtonPressCodes[index];
  if (!pressed) *code |= 0x80;
  return true;
}

bool encoderEventCode(EncoderControl control, EncoderDirection direction, uint8_t* code) {
  const size_t index = static_cast<size_t>(control);
  if (!code || index >= sizeof(kEncoderCwCodes)) return false;
  *code = direction == EncoderDirection::Clockwise
      ? kEncoderCwCodes[index] : kEncoderCcwCodes[index];
  return true;
}

bool encoderClickEventCode(EncoderControl control, bool pressed, uint8_t* code) {
  const size_t index = static_cast<size_t>(control);
  if (!code || index >= sizeof(kEncoderClickCodes)) return false;
  *code = kEncoderClickCodes[index];
  if (!pressed) *code |= 0x80;
  return true;
}

bool decodeConfigFrame(const uint8_t* frame, size_t frameLen,
                       uint8_t* values, size_t valueCapacity) {
  if (!frame || !values || frameLen != kConfigFrameSize ||
      valueCapacity < kConfigSlotCount) {
    return false;
  }
  if (frame[0] != 0xB5 || frame[1] != 0x00 || frame[2] != 0x5D ||
      frame[93] != 0xFE) {
    return false;
  }
  for (size_t i = 0; i < kConfigSlotCount; ++i) {
    if (frame[3 + i * 2] != kConfigSlots[i]) return false;
  }
  for (size_t i = 0; i < kConfigSlotCount; ++i) {
    values[i] = frame[4 + i * 2];
  }
  return true;
}

SerialReplyResult makeStartupReply(const uint8_t* request, size_t requestLen,
                                   uint8_t* response, size_t responseCapacity,
                                   size_t* responseLen) {
  if (responseLen) *responseLen = 0;
  if (!request || !response || !responseLen || requestLen == 0) {
    return SerialReplyResult::Malformed;
  }

  // Observed normal unlock request: 55 00 07 88 94 00 1A FE.
  // The Neo handler branches on the leading 0x55 and sends a 26-byte reply.
  if (request[0] == 0x55) {
    if (requestLen != kUnlockRequestSize) return SerialReplyResult::Malformed;
    if (responseCapacity < kUnlockResponseSize) return SerialReplyResult::BufferTooSmall;
    memcpy(response, kUnlockResponse, sizeof(kUnlockResponse));
    *responseLen = sizeof(kUnlockResponse);
    return SerialReplyResult::ResponseReady;
  }

  // Captured D5 frame: D5 00 0F [12-byte body] FE.
  if (request[0] == 0xD5) {
    if (requestLen != kD5FrameSize || request[1] != 0x00 ||
        request[2] != 0x0F || request[15] != 0xFE) {
      return SerialReplyResult::Malformed;
    }
    if (responseCapacity < kD5ResponseSize) return SerialReplyResult::BufferTooSmall;
    for (size_t i = 0; i < kD5BodySize; ++i) {
      response[i] = request[3 + i] ^ kD5Mask[i];
    }
    *responseLen = kD5ResponseSize;
    return SerialReplyResult::ResponseReady;
  }

  return SerialReplyResult::Unsupported;
}

}  // namespace tourbox
}  // namespace navio
