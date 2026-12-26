#include "diag/Ch340Diagnostics.h"

#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>

#ifndef NAVIO_CH340_LOG_LEVEL
#define NAVIO_CH340_LOG_LEVEL 2
#endif

namespace navio {

namespace {
const char* levelName(Ch340LogLevel level) {
  switch (level) {
    case Ch340LogLevel::Error: return "ERROR";
    case Ch340LogLevel::Warn: return "WARN";
    case Ch340LogLevel::Info: return "INFO";
    case Ch340LogLevel::Debug: return "DEBUG";
    default: return "UNKNOWN";
  }
}
}  // namespace

void ch340DiagnosticsBegin() {
  // ARDUINO_USB_CDC_ON_BOOT=0 maps Serial to UART0, separate from USB CDC
  // instance g_cdc used for the TourBox host protocol.
  Serial.begin(115200, SERIAL_8N1, 44, 43);
  delay(30);
  Serial.println("[BOOT][INFO] UART0_READY baud=115200 rx=GPIO44 tx=GPIO43");
}

void ch340Log(Ch340LogLevel level, const char* module, const char* format, ...) {
  if (static_cast<uint8_t>(level) > NAVIO_CH340_LOG_LEVEL || !module || !format) return;
  char message[192];
  va_list args;
  va_start(args, format);
  vsnprintf(message, sizeof(message), format, args);
  va_end(args);
  Serial.printf("[%s][%s] %s\n", module, levelName(level), message);
}

}  // namespace navio
