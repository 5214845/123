#include "proto/TourBoxCdcEmulator.h"

#if NAVIO_TOURBOX_SERIAL_EMULATION

#include <Arduino.h>
#include <USB.h>
#include <string.h>

namespace navio {
using namespace tourbox;

bool TourBoxCdcEmulator::begin() {
  // Use the ESP32 core CDC ACM descriptor path. This keeps the device-level
  // class at CDC (0x02), like the captured Neo, and exposes a normal COM port.
  USB.VID(0xC251);
  USB.PID(0x2005);
  USB.manufacturerName("TourBoxTech");
  USB.productName("TourBox NEO");
  USB.serialNumber("NAVIO-NEO-TEST");
  USB.usbClass(0x02);
  USB.usbSubClass(0x00);
  USB.usbProtocol(0x00);
  USB.usbPower(100);

  // Prevent host DTR/RTS toggles from invoking the ESP32 bootloader reset path.
  cdc_.enableReboot(false);
  cdc_.setRxBufferSize(256);
  cdc_.begin(115200);
  return USB.begin();
}

void TourBoxCdcEmulator::poll() {
  while (cdc_.available() > 0) {
    const int value = cdc_.read();
    if (value < 0) break;
    acceptByte_(static_cast<uint8_t>(value));
  }
}

void TourBoxCdcEmulator::acceptByte_(uint8_t byte) {
  if (rxLength_ == 0) {
    switch (byte) {
      case 0x55: expectedLength_ = 8; break;
      case 0xD5: expectedLength_ = 16; break;
      case 0xB5: expectedLength_ = 94; break;
      default: return;
    }
    rx_[0] = byte;
    rxLength_ = 1;
    return;
  }

  if (rxLength_ >= sizeof(rx_)) {
    resetFrame_();
    return;
  }
  rx_[rxLength_++] = byte;
  if (rxLength_ == expectedLength_) processFrame_();
}

void TourBoxCdcEmulator::processFrame_() {
  if (rx_[0] == 0xB5) {
    uint8_t values[45] = {};
    // No immediate reply to a valid 94-byte B5 configuration frame.
    if (decodeConfigFrame(rx_, rxLength_, values, sizeof(values))) ++acceptedConfigFrames_;
    resetFrame_();
    return;
  }

  uint8_t response[26] = {};
  size_t responseLength = 0;
  const SerialReplyResult result = makeStartupReply(
      rx_, rxLength_, response, sizeof(response), &responseLength);
  if (result == SerialReplyResult::ResponseReady && responseLength > 0) {
    cdc_.write(response, responseLength);
    cdc_.flush();
  }
  resetFrame_();
}

void TourBoxCdcEmulator::resetFrame_() {
  rxLength_ = 0;
  expectedLength_ = 0;
}

bool TourBoxCdcEmulator::sendEventByte(uint8_t code) {
  if (cdc_.write(&code, 1) != 1) return false;
  cdc_.flush();
  return true;
}

bool TourBoxCdcEmulator::sendButton(ButtonControl control, bool pressed) {
  uint8_t code = 0;
  return buttonEventCode(control, pressed, &code) && sendEventByte(code);
}

bool TourBoxCdcEmulator::sendEncoder(EncoderControl control, EncoderDirection direction) {
  uint8_t code = 0;
  return encoderEventCode(control, direction, &code) && sendEventByte(code);
}

bool TourBoxCdcEmulator::sendEncoderClick(EncoderControl control, bool pressed) {
  uint8_t code = 0;
  return encoderClickEventCode(control, pressed, &code) && sendEventByte(code);
}

}  // namespace navio

#endif  // NAVIO_TOURBOX_SERIAL_EMULATION
