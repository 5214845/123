// Experimental TourBox Neo CDC-only test firmware.
// The production Navio HID/BLE firmware remains in main.cpp.
#include <Arduino.h>

#include "Config.h"
#include "Pins.h"
#include "input/Encoders.h"
#include "input/InputEvents.h"
#include "input/MatrixScanner.h"
#include "proto/TourBoxCdcEmulator.h"

#if NAVIO_TOURBOX_SERIAL_EMULATION

// The Arduino ESP32 TinyUSB archive may retain DFU/NCM class objects even
// though this test firmware advertises CDC only. These weak, inert callbacks
// satisfy those unused link references; no DFU or network interface is exposed.
extern "C" {
__attribute__((weak)) void tud_dfu_runtime_reboot_to_dfu_cb(void) {}
__attribute__((weak)) uint32_t tud_dfu_get_timeout_cb(uint8_t, uint8_t) {
  return 0;
}
__attribute__((weak)) void tud_dfu_download_cb(
    uint8_t, uint16_t, const uint8_t*, uint16_t) {}
__attribute__((weak)) void tud_dfu_manifest_cb(uint8_t) {}
__attribute__((weak)) bool tud_network_recv_cb(const uint8_t*, uint16_t) {
  return false;
}
}

using namespace navio;
using namespace navio::tourbox;

static MatrixScanner matrix;
static Encoders encoders;
static TourBoxCdcEmulator tourboxCdc;

static void dispatchNeoButton(Btn id, bool pressed) {
  // Navio's 12 generic K buttons have not yet been assigned to TourBox names.
  // Do not guess their logical mapping.
  switch (id) {
    case Btn::EncCenterPress:
      tourboxCdc.sendEncoderClick(EncoderControl::Knob, pressed);
      break;
    case Btn::EncLargePress:
      tourboxCdc.sendEncoderClick(EncoderControl::Dial, pressed);
      break;
    case Btn::WheelPress:
      tourboxCdc.sendEncoderClick(EncoderControl::Scroll, pressed);
      break;
    default:
      break;
  }
}

static void dispatchNeoEncoder(Enc id, int8_t direction) {
  // Provisional role mapping by hardware label: Center=Knob, Large=Dial, Wheel=Scroll.
  static constexpr EncoderControl kMap[ENC_COUNT] = {
      EncoderControl::Knob, EncoderControl::Dial, EncoderControl::Scroll
  };
  const size_t index = static_cast<size_t>(id);
  if (index >= ENC_COUNT) return;
  tourboxCdc.sendEncoder(kMap[index],
      direction > 0 ? EncoderDirection::Clockwise : EncoderDirection::CounterClockwise);
}

void setup() {
  Serial.begin(115200);
#if !NAVIO_IGNORE_MATRIX
  matrix.begin();
#endif
  encoders.begin();

  if (!tourboxCdc.begin()) {
    Serial.println("[TourBox] CDC start failed");
  } else {
    Serial.println("[TourBox] Neo CDC test mode ready");
  }
}

void loop() {
  tourboxCdc.poll();

#if !NAVIO_IGNORE_MATRIX
  matrix.poll();
  if (uint16_t dropped = matrix.takeDroppedEvents()) {
    Serial.printf("[TourBox] matrix dropped %u events\n", dropped);
  }
  BtnEvent button;
  while (matrix.next(button)) dispatchNeoButton(button.id, button.pressed);
#endif

  encoders.poll();
  if (uint16_t dropped = encoders.takeDroppedEvents()) {
    Serial.printf("[TourBox] encoder dropped %u events\n", dropped);
  }
  EncoderEvent encoder;
  while (encoders.next(encoder)) dispatchNeoEncoder(encoder.id, encoder.dir);

  delay(1);
}

#endif  // NAVIO_TOURBOX_SERIAL_EMULATION
