#pragma once

#include <stdint.h>

namespace navio {

// VHCI trace diagnostics for the tourbox_elite_plus_standalone target.
//
// The implementation hooks the ESP32-S3 VHCI boundary (Host <-> Controller)
// through linker --wrap on esp_vhci_host_send_packet() and
// esp_vhci_host_register_callback(). It records the complete H4 bytes in
// both directions with 64-bit timestamps and never changes BLE state,
// connection parameters, MTU, PHY or USB CDC behaviour.
//
// The hooks start the recorder lazily on the first VHCI registration or TX
// call, so no explicit call is required before NimBLEDevice::init().
// vhciTraceBegin() is provided for callers that want to initialise early.

enum class VhciTraceDir : uint8_t {
  TxHostToController = 1,
  RxControllerToHost = 2,
};

// Packet counters. All fields are updated under the trace ring critical
// section; snapshots via vhciTraceGetStats() are internally consistent.
struct VhciTraceStats {
  uint64_t tx_bytes;    // total original H4 length seen on TX (sum of len)
  uint64_t rx_bytes;    // total original H4 length seen on RX (sum of len)
  uint32_t tx_seen;     // TX calls observed (enqueued + dropped)
  uint32_t rx_seen;     // RX callbacks observed (enqueued + dropped)
  uint32_t tx_stored;   // TX records written to the ring
  uint32_t rx_stored;   // RX records written to the ring
  uint32_t tx_dropped;  // TX records dropped because the ring was full
  uint32_t rx_dropped;  // RX records dropped because the ring was full
  uint32_t truncated;   // packets longer than the record payload capacity
  uint32_t bad_args;    // callbacks with null data or zero length
  uint32_t task_create_failed;  // 1 if the output task could not be created
};

// Idempotent. Starts the recorder task (and, if compiled in, the optional
// GPIO sync pulse). Safe to call more than once and from the hook itself.
void vhciTraceBegin();

// Returns a consistent snapshot of the counters. Safe to call when the
// recorder has not been started (all counters are zero).
void vhciTraceGetStats(VhciTraceStats* out);

}  // namespace navio
