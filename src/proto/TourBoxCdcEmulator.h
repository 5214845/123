#pragma once

#include <stddef.h>
#include <stdint.h>

#include "proto/TourBoxSerialProtocol.h"

#ifndef NAVIO_TOURBOX_SERIAL_EMULATION
#define NAVIO_TOURBOX_SERIAL_EMULATION 0
#endif

#if NAVIO_TOURBOX_SERIAL_EMULATION
#include <USBCDC.h>

namespace navio {

using tourbox::ButtonControl;
using tourbox::EncoderControl;
using tourbox::EncoderDirection;

class TourBoxCdcEmulator {
 public:
  bool begin();
  void poll();

  // One input event is one byte on the captured CDC bulk-IN stream.
  bool sendEventByte(uint8_t code);
  bool sendButton(ButtonControl control, bool pressed);
  bool sendEncoder(EncoderControl control, EncoderDirection direction);
  bool sendEncoderClick(EncoderControl control, bool pressed);

  uint32_t acceptedConfigFrames() const { return acceptedConfigFrames_; }

 private:
  void acceptByte_(uint8_t byte);
  void processFrame_();
  void resetFrame_();

  USBCDC cdc_{0};
  uint8_t rx_[94] = {};
  size_t rxLength_ = 0;
  size_t expectedLength_ = 0;
  uint32_t acceptedConfigFrames_ = 0;
};

}  // namespace navio
#endif
