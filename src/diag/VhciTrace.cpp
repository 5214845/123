#include "diag/VhciTrace.h"

#include <Arduino.h>
#include <esp_bt.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stdio.h>
#include <string.h>

#ifndef VHCI_TRACE_SYNC_GPIO
// Optional sync-pulse output. Disabled (-1) by default so this diagnostic
// build does not drive any pin that has not been confirmed free on the board.
// Set to e.g. 17 only after schematic/header verification.
#define VHCI_TRACE_SYNC_GPIO -1
#endif

#if VHCI_TRACE_SYNC_GPIO >= 0
#include <driver/gpio.h>
#endif

namespace navio {

namespace {

// ---- Configuration --------------------------------------------------------

constexpr uint8_t kDirTx = static_cast<uint8_t>(VhciTraceDir::TxHostToController);
constexpr uint8_t kDirRx = static_cast<uint8_t>(VhciTraceDir::RxControllerToHost);

// One full H4 packet: 1 type byte + up to 263 payload bytes covers:
//   ACL  : 1 + CONFIG_BT_NIMBLE_TRANSPORT_ACL_SIZE (255) = 256
//   CMD  : 1 + 3 header + 255 params = 259
//   EVT  : 1 + 2 header + 255 params = 258
constexpr uint16_t kMaxPacket = 264;

// 128 * 280 = 35,840 bytes of static DRAM for the ring.
constexpr uint32_t kRingCapacity = 128;
constexpr uint32_t kRingMask = kRingCapacity - 1;
static_assert((kRingCapacity & kRingMask) == 0, "ring capacity must be power of two");

constexpr uint8_t kFlagTruncated = 0x01;
constexpr uint8_t kFlagBadArg = 0x02;

constexpr UBaseType_t kTaskPriority = 1;
constexpr uint32_t kTaskStackBytes = 4096;
constexpr BaseType_t kTaskCore = 0;
constexpr uint32_t kStatsPeriodMs = 5000;
constexpr uint32_t kIdlePollMs = 20;

// ---- Record and ring state ------------------------------------------------

struct VhciTraceRecord {
  uint64_t ts_us;
  uint32_t seq;
  uint16_t len;   // original H4 length as passed to the VHCI boundary
  uint8_t dir;    // kDirTx / kDirRx
  uint8_t flags;  // kFlagTruncated / kFlagBadArg
  uint8_t data[kMaxPacket];
};

static_assert(sizeof(VhciTraceRecord) == 280, "unexpected VhciTraceRecord layout");

VhciTraceRecord s_ring[kRingCapacity];
uint32_t s_writeCount = 0;
uint32_t s_readCount = 0;
uint32_t s_nextSeq = 0;
VhciTraceStats s_stats = {};
volatile bool s_taskStarted = false;
portMUX_TYPE s_ringMux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE s_stateMux = portMUX_INITIALIZER_UNLOCKED;

// Two shadow registration slots: the controller may still hold the pointer
// from a previous registration while esp_nimble_hci_deinit() registers the
// dummy callback. Alternating slots keeps the previously registered callback
// structure and its original function pointer intact during the switch.
struct VhciCallbackSlot {
  esp_vhci_host_callback_t cb;
  int (*orig_recv)(uint8_t* data, uint16_t len);
};

VhciCallbackSlot s_callbackSlots[2] = {};
uint8_t s_callbackSlotInUse = 0;

void recordPacket(uint8_t dir, const uint8_t* data, uint16_t len);

int traceNotifyHostRecv0(uint8_t* data, uint16_t len) {
  recordPacket(kDirRx, data, len);
  int (*orig)(uint8_t*, uint16_t) = s_callbackSlots[0].orig_recv;
  return orig != nullptr ? orig(data, len) : 0;
}

int traceNotifyHostRecv1(uint8_t* data, uint16_t len) {
  recordPacket(kDirRx, data, len);
  int (*orig)(uint8_t*, uint16_t) = s_callbackSlots[1].orig_recv;
  return orig != nullptr ? orig(data, len) : 0;
}

// ---- Helpers --------------------------------------------------------------

bool statsEqual(const VhciTraceStats& a, const VhciTraceStats& b) {
  return a.tx_bytes == b.tx_bytes && a.rx_bytes == b.rx_bytes &&
         a.tx_seen == b.tx_seen && a.rx_seen == b.rx_seen &&
         a.tx_stored == b.tx_stored && a.rx_stored == b.rx_stored &&
         a.tx_dropped == b.tx_dropped && a.rx_dropped == b.rx_dropped &&
         a.truncated == b.truncated && a.bad_args == b.bad_args &&
         a.task_create_failed == b.task_create_failed;
}

void snapshotStats(VhciTraceStats* out) {
  portENTER_CRITICAL_SAFE(&s_ringMux);
  *out = s_stats;
  portEXIT_CRITICAL_SAFE(&s_ringMux);
}

const char kHex[] = "0123456789abcdef";

void emitRecordLine(char* line, size_t cap, const VhciTraceRecord& rec) {
  int n = snprintf(line, cap, "[VHCI] %s t=%llu seq=%lu len=%u f=%u ",
                   rec.dir == kDirTx ? "TX" : "RX",
                   static_cast<unsigned long long>(rec.ts_us),
                   static_cast<unsigned long>(rec.seq),
                   static_cast<unsigned>(rec.len),
                   static_cast<unsigned>(rec.flags));
  if (n < 0) return;
  size_t pos = static_cast<size_t>(n);
  if (pos >= cap) pos = cap - 1;

  size_t emitLen = 0;
  if ((rec.flags & kFlagBadArg) == 0) {
    emitLen = rec.len > kMaxPacket ? kMaxPacket : rec.len;
  }
  for (size_t i = 0; i < emitLen && pos + 2 < cap; ++i) {
    const uint8_t b = rec.data[i];
    line[pos++] = kHex[b >> 4];
    line[pos++] = kHex[b & 0x0F];
  }
  if (pos + 1 < cap) line[pos++] = '\n';
  line[pos] = '\0';
  if (Serial) {
    Serial.write(reinterpret_cast<const uint8_t*>(line), pos);
  }
}

void emitStatsLine(char* line, size_t cap, const VhciTraceStats& st) {
  int n = snprintf(line, cap,
                   "[VHCI] STAT tx_seen=%lu rx_seen=%lu tx_stored=%lu rx_stored=%lu "
                   "tx_drop=%lu rx_drop=%lu tx_bytes=%llu rx_bytes=%llu trunc=%lu badarg=%lu task_fail=%lu\n",
                   static_cast<unsigned long>(st.tx_seen),
                   static_cast<unsigned long>(st.rx_seen),
                   static_cast<unsigned long>(st.tx_stored),
                   static_cast<unsigned long>(st.rx_stored),
                   static_cast<unsigned long>(st.tx_dropped),
                   static_cast<unsigned long>(st.rx_dropped),
                   static_cast<unsigned long long>(st.tx_bytes),
                   static_cast<unsigned long long>(st.rx_bytes),
                   static_cast<unsigned long>(st.truncated),
                   static_cast<unsigned long>(st.bad_args),
                   static_cast<unsigned long>(st.task_create_failed));
  if (n <= 0) return;
  size_t len = static_cast<size_t>(n);
  if (len >= cap) len = cap - 1;
  if (Serial) {
    Serial.write(reinterpret_cast<const uint8_t*>(line), len);
  }
}

// ---- Optional GPIO sync pulse ---------------------------------------------

#if VHCI_TRACE_SYNC_GPIO >= 0
esp_timer_handle_t s_syncTimer = nullptr;
int s_syncLevel = 0;

void syncTimerCallback(void*) {
  s_syncLevel = s_syncLevel == 0 ? 1 : 0;
  gpio_set_level(static_cast<gpio_num_t>(VHCI_TRACE_SYNC_GPIO), s_syncLevel);
}

void startSyncPulse() {
  gpio_config_t cfg = {};
  cfg.pin_bit_mask = 1ULL << VHCI_TRACE_SYNC_GPIO;
  cfg.mode = GPIO_MODE_OUTPUT;
  cfg.pull_up_en = GPIO_PULLUP_DISABLE;
  cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
  cfg.intr_type = GPIO_INTR_DISABLE;
  gpio_config(&cfg);
  gpio_set_level(static_cast<gpio_num_t>(VHCI_TRACE_SYNC_GPIO), 0);

  esp_timer_create_args_t args = {};
  args.callback = &syncTimerCallback;
  args.arg = nullptr;
  args.dispatch_method = ESP_TIMER_TASK;
  args.name = "vhci_sync";
  if (esp_timer_create(&args, &s_syncTimer) == ESP_OK && s_syncTimer != nullptr) {
    // 100 ms period: 50 ms high / 50 ms low.
    esp_timer_start_periodic(s_syncTimer, 100000ULL);
  }
}
#endif

// ---- Output task ----------------------------------------------------------

void outputTask(void*) {
  static char s_line[768];

  if (Serial) {
    int n = snprintf(s_line, sizeof(s_line),
                     "[VHCI] READY ring=%lu max_pkt=%u sync_gpio=%d\n",
                     static_cast<unsigned long>(kRingCapacity),
                     static_cast<unsigned>(kMaxPacket),
                     static_cast<int>(VHCI_TRACE_SYNC_GPIO));
    if (n > 0) {
      size_t len = static_cast<size_t>(n);
      if (len >= sizeof(s_line)) len = sizeof(s_line) - 1;
      Serial.write(reinterpret_cast<const uint8_t*>(s_line), len);
    }
  }

  VhciTraceStats lastPrinted = {};
  uint32_t lastStatsMs = static_cast<uint32_t>(esp_timer_get_time() / 1000ULL);

  for (;;) {
    VhciTraceRecord rec = {};
    bool haveRecord = false;

    portENTER_CRITICAL_SAFE(&s_ringMux);
    if (s_readCount != s_writeCount) {
      rec = s_ring[s_readCount & kRingMask];
      s_readCount++;
      haveRecord = true;
    }
    portEXIT_CRITICAL_SAFE(&s_ringMux);

    if (haveRecord) {
      emitRecordLine(s_line, sizeof(s_line), rec);
      vTaskDelay(1);
    } else {
      vTaskDelay(pdMS_TO_TICKS(kIdlePollMs));
    }

    VhciTraceStats now;
    snapshotStats(&now);
    const uint32_t nowMs = static_cast<uint32_t>(esp_timer_get_time() / 1000ULL);
    const bool dropChanged = (now.tx_dropped != lastPrinted.tx_dropped) ||
                             (now.rx_dropped != lastPrinted.rx_dropped);
    if (!statsEqual(now, lastPrinted) &&
        (dropChanged || (uint32_t)(nowMs - lastStatsMs) >= kStatsPeriodMs)) {
      emitStatsLine(s_line, sizeof(s_line), now);
      lastPrinted = now;
      lastStatsMs = nowMs;
    }
  }
}

// ---- Recorder start -------------------------------------------------------

void startRecorderOnce() {
  if (s_taskStarted) return;

  bool claimed = false;
  portENTER_CRITICAL_SAFE(&s_stateMux);
  if (!s_taskStarted) {
    s_taskStarted = true;
    claimed = true;
  }
  portEXIT_CRITICAL_SAFE(&s_stateMux);
  if (!claimed) return;

#if VHCI_TRACE_SYNC_GPIO >= 0
  startSyncPulse();
#endif

  const BaseType_t ok = xTaskCreatePinnedToCore(outputTask, "vhci_trace",
                                                kTaskStackBytes, nullptr,
                                                kTaskPriority, nullptr, kTaskCore);
  if (ok != pdPASS) {
    portENTER_CRITICAL_SAFE(&s_ringMux);
    s_stats.task_create_failed = 1;
    portEXIT_CRITICAL_SAFE(&s_ringMux);
  }
}

// ---- Packet ingestion (hook context, must stay short and non-blocking) ----

void recordPacket(uint8_t dir, const uint8_t* data, uint16_t len) {
  const uint64_t tsUs = static_cast<uint64_t>(esp_timer_get_time());

  uint8_t flags = 0;
  if (data == nullptr || len == 0) {
    flags |= kFlagBadArg;
  } else if (len > kMaxPacket) {
    flags |= kFlagTruncated;
  }

  portENTER_CRITICAL_SAFE(&s_ringMux);
  const uint32_t seq = s_nextSeq++;
  if (dir == kDirTx) {
    s_stats.tx_seen++;
    s_stats.tx_bytes += len;
  } else {
    s_stats.rx_seen++;
    s_stats.rx_bytes += len;
  }
  if (flags & kFlagTruncated) s_stats.truncated++;
  if (flags & kFlagBadArg) s_stats.bad_args++;

  if ((uint32_t)(s_writeCount - s_readCount) >= kRingCapacity) {
    if (dir == kDirTx) {
      s_stats.tx_dropped++;
    } else {
      s_stats.rx_dropped++;
    }
  } else {
    VhciTraceRecord* rec = &s_ring[s_writeCount & kRingMask];
    rec->ts_us = tsUs;
    rec->seq = seq;
    rec->len = len;
    rec->dir = dir;
    rec->flags = flags;
    const size_t copyLen = (flags & kFlagBadArg) ? 0
                           : (len > kMaxPacket ? kMaxPacket : len);
    if (copyLen > 0) {
      memcpy(rec->data, data, copyLen);
    }
    s_writeCount++;
    if (dir == kDirTx) {
      s_stats.tx_stored++;
    } else {
      s_stats.rx_stored++;
    }
  }
  portEXIT_CRITICAL_SAFE(&s_ringMux);
}

}  // namespace

void vhciTraceBegin() { startRecorderOnce(); }

void vhciTraceGetStats(VhciTraceStats* out) {
  if (out == nullptr) return;
  snapshotStats(out);
}

// ---- Linker --wrap hooks --------------------------------------------------
//
// The build adds, only for [env:tourbox_elite_plus_standalone]:
//   -Wl,--wrap=esp_vhci_host_send_packet
//   -Wl,--wrap=esp_vhci_host_register_callback
// The wrapped functions are provided by libbt.a(bt.c.obj). References from
// libNimBLE-Arduino.a(esp_nimble_hci.c.o) are redirected here. The original
// functions are reached through __real_* with unchanged arguments/return.
// These have C language linkage, so the emitted symbol names are exactly
// __wrap_esp_vhci_host_send_packet and
// __wrap_esp_vhci_host_register_callback (the enclosing namespace does not
// affect extern "C" symbol names).

extern "C" {

void __real_esp_vhci_host_send_packet(uint8_t* data, uint16_t len);
esp_err_t __real_esp_vhci_host_register_callback(const esp_vhci_host_callback_t* callback);

void __wrap_esp_vhci_host_send_packet(uint8_t* data, uint16_t len) {
  startRecorderOnce();
  recordPacket(kDirTx, data, len);
  __real_esp_vhci_host_send_packet(data, len);
}

esp_err_t __wrap_esp_vhci_host_register_callback(const esp_vhci_host_callback_t* callback) {
  startRecorderOnce();
  if (callback == nullptr) {
    return __real_esp_vhci_host_register_callback(callback);
  }

  const uint8_t slotIndex = s_callbackSlotInUse ^ 1u;
  s_callbackSlotInUse = slotIndex;
  VhciCallbackSlot& slot = s_callbackSlots[slotIndex];
  slot.orig_recv = callback->notify_host_recv;
  slot.cb.notify_host_send_available = callback->notify_host_send_available;
  slot.cb.notify_host_recv = (slotIndex == 0) ? traceNotifyHostRecv0
                                              : traceNotifyHostRecv1;
  return __real_esp_vhci_host_register_callback(&slot.cb);
}

}  // extern "C"

}  // namespace navio
