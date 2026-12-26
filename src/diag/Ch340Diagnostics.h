#pragma once

#include <stdint.h>

namespace navio {

enum class Ch340LogLevel : uint8_t {
  Error = 0,
  Warn = 1,
  Info = 2,
  Debug = 3,
};

// UART0 is routed to the external CH340: ESP32-S3 TX GPIO43, RX GPIO44.
void ch340DiagnosticsBegin();
void ch340Log(Ch340LogLevel level, const char* module, const char* format, ...);

}  // namespace navio
