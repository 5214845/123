#include "proto/VendorHid.h"

#include <Arduino.h>
#include <string.h>

#include "proto/Crc.h"

#if CONFIG_TINYUSB_HID_ENABLED

namespace navio {

namespace {

constexpr uint8_t REPORT_ID_VENDOR = 6;
constexpr uint8_t REPORT_ID_EVENTS = 7;
constexpr uint8_t kEventMagic = 0x4E;
constexpr uint8_t kEventProtocolVersion = 1;
constexpr UBaseType_t kEventQueueDepth = 16;
constexpr uint8_t kMaxEventsPerPoll = 4;

constexpr uint8_t kVendorDescriptor[] = {
    0x06, 0x00, 0xFF,  // Usage Page (Vendor Defined 0xFF00)
    0x09, 0x01,        // Usage (0x01)
    0xA1, 0x01,        // Collection (Application)

    // Report ID 6: existing Config Protocol v2, host output + device input.
    0x85, REPORT_ID_VENDOR,
    0x15, 0x00,        //   Logical Minimum (0)
    0x26, 0xFF, 0x00,  //   Logical Maximum (255)
    0x75, 0x08,        //   Report Size (8 bits)
    0x95, VENDOR_REPORT_SIZE,
    0x09, 0x02,        //   Usage (0x02)
    0x81, 0x02,        //   Input (Data, Variable, Absolute)
    0x09, 0x03,        //   Usage (0x03)
    0x91, 0x02,        //   Output (Data, Variable, Absolute)

    // Report ID 7: asynchronous physical-input events, device to host only.
    0x85, REPORT_ID_EVENTS,
    0x95, VENDOR_EVENT_REPORT_SIZE,
    0x09, 0x04,        //   Usage (0x04)
    0x81, 0x02,        //   Input (Data, Variable, Absolute)
    0xC0               // End Collection
};

}  // namespace

VendorHid* VendorHid::s_self = nullptr;

bool VendorHid::begin() {
  if (begun_) return true;
  if (!TinyUSBDevice.isInitialized()) TinyUSBDevice.begin();
  s_self = this;
  rxQueue_ = xQueueCreate(4, sizeof(Frame));
  eventQueue_ = xQueueCreate(kEventQueueDepth, sizeof(Frame));
  if (!rxQueue_ || !eventQueue_) {
    if (rxQueue_) vQueueDelete(rxQueue_);
    if (eventQueue_) vQueueDelete(eventQueue_);
    rxQueue_ = nullptr;
    eventQueue_ = nullptr;
    return false;
  }

  hid_.setReportDescriptor(kVendorDescriptor, sizeof(kVendorDescriptor));
  hid_.setBootProtocol(HID_ITF_PROTOCOL_NONE);
  hid_.setPollInterval(1);
  hid_.enableOutEndpoint(true);
  hid_.setReportCallback(nullptr, onSetReport);
  begun_ = hid_.begin();
  if (!begun_) {
    vQueueDelete(rxQueue_);
    vQueueDelete(eventQueue_);
    rxQueue_ = nullptr;
    eventQueue_ = nullptr;
  }
  return begun_;
}

bool VendorHid::sendReport(const uint8_t* data, size_t len) {
  if (!begun_ || !data || len != VENDOR_REPORT_SIZE) return false;
  return hid_.sendReport(REPORT_ID_VENDOR, data, len);
}

bool VendorHid::sendInputEvent(uint8_t type, uint8_t controlId, uint8_t value) {
  if (!begun_ || !eventQueue_ || (type != 1 && type != 2)) return false;

  Frame frame{};
  frame.data[0] = kEventMagic;
  frame.data[1] = kEventProtocolVersion;
  frame.data[2] = eventSequence_++;
  frame.data[3] = type;
  frame.data[4] = controlId;
  frame.data[5] = value;
  frame.data[6] = 0;  // flags，v1 保留
  const uint32_t now = millis();
  frame.data[7] = static_cast<uint8_t>(now);
  frame.data[8] = static_cast<uint8_t>(now >> 8);
  frame.data[9] = static_cast<uint8_t>(now >> 16);
  frame.data[10] = static_cast<uint8_t>(now >> 24);
  frame.data[62] = crc8(frame.data, 62);
  frame.len = VENDOR_EVENT_REPORT_SIZE;

  if (xQueueSend(eventQueue_, &frame, 0) != pdTRUE) {
    droppedEvents_.fetch_add(1, std::memory_order_relaxed);
    return false;
  }
  return true;
}

void VendorHid::onSetReport(uint8_t reportId, hid_report_type_t reportType,
                            const uint8_t* buffer, uint16_t len) {
  if (!s_self || !buffer ||
      (reportType != HID_REPORT_TYPE_OUTPUT && reportType != HID_REPORT_TYPE_INVALID)) {
    return;
  }
  if (reportId == REPORT_ID_VENDOR) {
    s_self->onHostOutput(buffer, len);
  } else if (reportId == 0 && len > 0 && buffer[0] == REPORT_ID_VENDOR) {
    s_self->onHostOutput(buffer + 1, len - 1);
  }
}

void VendorHid::onHostOutput(const uint8_t* data, size_t len) {
  if (len != VENDOR_REPORT_SIZE) return;
  Frame frame;
  memcpy(frame.data, data, len);
  frame.len = len;
  if (xQueueSend(rxQueue_, &frame, 0) != pdTRUE) {
    droppedFrames_.fetch_add(1, std::memory_order_relaxed);
  }
}

void VendorHid::poll() {
  if (!begun_) return;
  if (uint32_t dropped = droppedFrames_.exchange(0, std::memory_order_relaxed)) {
    Serial.printf("[Navio] Vendor HID queue overflow: %lu dropped\n",
                  static_cast<unsigned long>(dropped));
  }
  if (uint32_t dropped = droppedEvents_.exchange(0, std::memory_order_relaxed)) {
    Serial.printf("[Navio] Vendor HID event queue overflow: %lu dropped\n",
                  static_cast<unsigned long>(dropped));
  }

  Frame frame;
  while (xQueueReceive(rxQueue_, &frame, 0) == pdTRUE) {
    if (onFrame) onFrame(frame.data, frame.len);
  }

  // Do not remove an event until TinyUSB accepts its report. A temporarily busy
  // endpoint therefore causes bounded back-pressure instead of silent loss.
  for (uint8_t sent = 0; sent < kMaxEventsPerPoll; ++sent) {
    if (xQueuePeek(eventQueue_, &frame, 0) != pdTRUE) break;
    if (!hid_.sendReport(REPORT_ID_EVENTS, frame.data, frame.len)) break;
    xQueueReceive(eventQueue_, &frame, 0);
  }
}

}  // namespace navio

#endif  // CONFIG_TINYUSB_HID_ENABLED
