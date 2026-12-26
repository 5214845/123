#pragma once

#include <stddef.h>
#include <stdint.h>

namespace navio {
namespace tourbox {

// Wire evidence from TourBox Neo USBPcap captures. This is a protocol helper
// only; it does not register a USB CDC interface or alter the production HID path.
constexpr size_t kUnlockRequestSize = 8;
constexpr size_t kUnlockResponseSize = 26;
constexpr size_t kD5FrameSize = 16;
constexpr size_t kD5BodySize = 12;
constexpr size_t kD5ResponseSize = 12;
constexpr size_t kConfigFrameSize = 94;
constexpr size_t kConfigSlotCount = 45;

enum class SerialReplyResult : uint8_t {
  ResponseReady,
  Unsupported,
  Malformed,
  BufferTooSmall
};

// Decode the observed 94-byte B5 config frame. Slot IDs are validated in order;
// values are returned verbatim because both 0x00 and 0x08 variants are captured.
bool decodeConfigFrame(const uint8_t* frame, size_t frameLen,
                       uint8_t* values, size_t valueCapacity);

// Decode one captured startup request and build its captured wire-compatible
// reply. On any non-ResponseReady result, responseLen is set to zero.
SerialReplyResult makeStartupReply(const uint8_t* request, size_t requestLen,
                                   uint8_t* response, size_t responseCapacity,
                                   size_t* responseLen);

// Logical TourBox control IDs. These are not Navio K1-K12 positions; physical
// Navio-to-TourBox assignment is intentionally left configurable/unassigned.
enum class ButtonControl : uint8_t {
  Tall, Side, Top, Short, Up, Down, Left, Right, C1, C2, Tour, Count
};
enum class EncoderControl : uint8_t { Scroll, Knob, Dial, Count };
enum class EncoderDirection : uint8_t { CounterClockwise, Clockwise };

bool buttonEventCode(ButtonControl control, bool pressed, uint8_t* code);
bool encoderEventCode(EncoderControl control, EncoderDirection direction, uint8_t* code);
bool encoderClickEventCode(EncoderControl control, bool pressed, uint8_t* code);

}  // namespace tourbox
}  // namespace navio
