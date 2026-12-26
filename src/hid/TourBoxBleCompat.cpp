#include "hid/TourBoxBleCompat.h"
#include "diag/Ch340Diagnostics.h"

#include <Arduino.h>

#include <string>
#include <cstring>

namespace navio {
namespace {

constexpr char kServiceUuid[] = "0000fff0-0000-1000-8000-00805f9b34fb";
constexpr char kNotifyUuid[]  = "0000fff1-0000-1000-8000-00805f9b34fb";
constexpr char kWriteUuid[]   = "0000fff2-0000-1000-8000-00805f9b34fb";
constexpr char kSecondNotifyUuid[] = "0000fff5-0000-1000-8000-00805f9b34fb";

constexpr uint8_t kUnlockCommand[] = {0x55, 0x00, 0x07, 0x88, 0x94, 0x00, 0x1a, 0xfe};

// Android BLE FFF2 commands discovered in the APK:
//   75 00 05 00 07 FE  (startup/handshake)
//   75 00 05 00 01 FE  (fallback/validation)
// Android's response parser expects a 5-byte command-specific prefix,
// followed by a BE16 body length and FE, then the response body.
constexpr uint8_t kAndroid75StartupCommand[] = {0x75, 0x00, 0x05, 0x00, 0x07, 0xfe};
constexpr uint8_t kAndroid75FallbackCommand[] = {0x75, 0x00, 0x05, 0x00, 0x01, 0xfe};
constexpr uint8_t kAndroid75StartupResponsePrefix[] = {0x75, 0x00, 0x07, 0x00, 0x07};
constexpr uint8_t kAndroid75FallbackResponsePrefix[] = {0x75, 0x00, 0x07, 0x00, 0x01};

// Known-good 26-byte response documented by AndyCappDev/tuxbox from a
// Windows BLE capture of a TourBox Elite. This replaces the prototype's
// speculative final byte (0x03) with the captured value (0x02). Elite Plus
// parity still needs an on-device Console test.
constexpr uint8_t kUnlockResponse[] = {
    0x07, 0xca, 0x31, 0x78, 0x1b, 0xb2, 0xb5, 0xdb, 0x1d, 0xd5, 0x6c, 0x07, 0xf0,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x03, 0x02, 0x04, 0x00, 0x00
};

struct ConfigChunk {
  const uint8_t* bytes;
  size_t length;
  const char* label;
};

constexpr uint8_t kConfig1[] = {
    0xb5, 0x00, 0x5d, 0x04, 0x00, 0x05, 0x00, 0x06, 0x00, 0x07,
    0x00, 0x08, 0x00, 0x09, 0x00, 0x0b, 0x00, 0x0c, 0x00, 0x0d};
constexpr uint8_t kConfig2[] = {
    0x00, 0x0e, 0x00, 0x0f, 0x00, 0x26, 0x00, 0x27, 0x00, 0x28,
    0x00, 0x29, 0x00, 0x3b, 0x00, 0x3c, 0x00, 0x3d, 0x00, 0x3e};
constexpr uint8_t kConfig3[] = {
    0x00, 0x3f, 0x00, 0x40, 0x00, 0x41, 0x00, 0x42, 0x00, 0x43,
    0x00, 0x44, 0x00, 0x45, 0x00, 0x46, 0x00, 0x47, 0x00, 0x48};
constexpr uint8_t kConfig4[] = {
    0x00, 0x49, 0x00, 0x4a, 0x00, 0x4b, 0x00, 0x4c, 0x00, 0x4d,
    0x00, 0x4e, 0x00, 0x4f, 0x00, 0x50, 0x00, 0x51, 0x00, 0x52};
constexpr uint8_t kConfig5[] = {
    0x00, 0x53, 0x00, 0x54, 0x00, 0xa8, 0x00, 0xa9, 0x00, 0xaa, 0x00, 0xab, 0x00, 0xfe};

constexpr ConfigChunk kConfigChunks[] = {
    {kConfig1, sizeof(kConfig1), "CFG1"},
    {kConfig2, sizeof(kConfig2), "CFG2"},
    {kConfig3, sizeof(kConfig3), "CFG3"},
    {kConfig4, sizeof(kConfig4), "CFG4"},
    {kConfig5, sizeof(kConfig5), "CFG5"},
};

TourBoxBleCompat* s_compat = nullptr;

class NotifyCallbacks final : public NimBLECharacteristicCallbacks {
 public:
  void onSubscribe(NimBLECharacteristic* characteristic, NimBLEConnInfo& connInfo,
                   uint16_t subValue) override {
    (void)characteristic;
    (void)connInfo;
    if (s_compat) s_compat->onNotifySubscription(connInfo, subValue);
  }
};

class Fff5NotifyCallbacks final : public NimBLECharacteristicCallbacks {
 public:
  void onSubscribe(NimBLECharacteristic* characteristic, NimBLEConnInfo& connInfo,
                   uint16_t subValue) override {
    (void)characteristic;
    if (s_compat) s_compat->onFff5NotifySubscription(connInfo, subValue);
  }
};

class WriteCallbacks final : public NimBLECharacteristicCallbacks {
 public:
  void onWrite(NimBLECharacteristic* characteristic, NimBLEConnInfo& connInfo) override {
    if (!s_compat || !characteristic) return;
    std::string value = characteristic->getValue();
    s_compat->onWriteFromGatt(connInfo.getConnHandle(),
                              reinterpret_cast<const uint8_t*>(value.data()), value.size());
  }
};

static NotifyCallbacks s_notifyCallbacks;
static Fff5NotifyCallbacks s_fff5NotifyCallbacks;
static WriteCallbacks s_writeCallbacks;

void printHex(const uint8_t* data, size_t length) {
  for (size_t i = 0; i < length; ++i) {
    if (i) Serial.print(' ');
    if (data[i] < 0x10) Serial.print('0');
    Serial.print(data[i], HEX);
  }
}

}  // namespace

bool TourBoxBleCompat::begin(NimBLEServer* server, SubscribeHandler subscribeHandler) {
  server_ = server;
  subscribeHandler_ = subscribeHandler;
  if (!server) {
    Serial.println("[TourBox] cannot create FFF0 service: NimBLEServer is null");
    return false;
  }

  s_compat = this;
  NimBLEService* service = server->createService(kServiceUuid);
  if (!service) {
    Serial.println("[TourBox] FFF0 service creation failed");
    s_compat = nullptr;
    server_ = nullptr;
    subscribeHandler_ = nullptr;
    return false;
  }

  notifyCharacteristic_ = service->createCharacteristic(
      kNotifyUuid, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  writeCharacteristic_ = service->createCharacteristic(
      kWriteUuid, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  fff5NotifyCharacteristic_ = service->createCharacteristic(
      kSecondNotifyUuid, NIMBLE_PROPERTY::NOTIFY);
  if (!notifyCharacteristic_ || !writeCharacteristic_ || !fff5NotifyCharacteristic_) {
    Serial.println("[TourBox] FFF1/FFF2/FFF5 characteristic creation failed");
    s_compat = nullptr;
    server_ = nullptr;
    subscribeHandler_ = nullptr;
    return false;
  }

  notifyCharacteristic_->setCallbacks(&s_notifyCallbacks);
  writeCharacteristic_->setCallbacks(&s_writeCallbacks);
  fff5NotifyCharacteristic_->setCallbacks(&s_fff5NotifyCallbacks);
  notifyCharacteristic_->setValue(reinterpret_cast<const uint8_t*>(""), 0);
  gattEventQueue_ = xQueueCreate(64, sizeof(GattEvent));
  protocolTxQueue_ = xQueueCreate(8, sizeof(NotifyFrame));
  inputTxQueue_ = xQueueCreate(24, sizeof(NotifyFrame));
  if (!gattEventQueue_ || !protocolTxQueue_ || !inputTxQueue_) {
    Serial.println("[TourBox] BLE GATT/TX queue allocation failed");
    if (gattEventQueue_) vQueueDelete(gattEventQueue_);
    if (protocolTxQueue_) vQueueDelete(protocolTxQueue_);
    if (inputTxQueue_) vQueueDelete(inputTxQueue_);
    gattEventQueue_ = nullptr;
    protocolTxQueue_ = nullptr;
    inputTxQueue_ = nullptr;
    s_compat = nullptr;
    server_ = nullptr;
    subscribeHandler_ = nullptr;
    return false;
  }
  service->start();

  Serial.println("[TourBox] FFF0 service ready (FFF1 notify, FFF2 write, FFF5 notify)");
  ch340Log(Ch340LogLevel::Info, "BLE", "FFF0 service ready; FFF1 notify, FFF2 write, FFF5 notify");
  return true;
}

void TourBoxBleCompat::requestRecovery() {
  bool expected = false;
  if (!recoveryRequested_.compare_exchange_strong(expected, true, std::memory_order_acq_rel,
                                                   std::memory_order_acquire)) return;
  sessionEpoch_.fetch_add(1, std::memory_order_acq_rel);
  activeConnHandle_.store(0xFFFF, std::memory_order_release);
  connected_.store(false, std::memory_order_release);
  notifyEnabled_.store(false, std::memory_order_release);
  configured_.store(false, std::memory_order_release);
}

void TourBoxBleCompat::postGattEvent_(const GattEvent& event) {
  if (recoveryRequested_.load(std::memory_order_acquire)) {
    droppedGattEvents_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  if (!gattEventQueue_ || xQueueSend(gattEventQueue_, &event, pdMS_TO_TICKS(5)) != pdTRUE) {
    droppedGattEvents_.fetch_add(1, std::memory_order_relaxed);
    requestRecovery();
    Serial.printf("[TourBox] GATT event queue overflow after 5ms backpressure; recovery requested type=%u handle=%u\n",
                  static_cast<unsigned>(event.type), event.connHandle);
  }
}

void TourBoxBleCompat::onConnected(uint16_t connHandle) {
  if (recoveryRequested_.load(std::memory_order_acquire)) return;
  activeConnHandle_.store(connHandle, std::memory_order_release);
  sessionEpoch_.fetch_add(1, std::memory_order_acq_rel);
  connected_.store(false, std::memory_order_release);
  notifyEnabled_.store(false, std::memory_order_release);
  configured_.store(false, std::memory_order_release);
  GattEvent event{};
  event.type = GattEventType::Connect;
  event.connHandle = connHandle;
  event.generation = sessionEpoch_.load(std::memory_order_acquire);
  postGattEvent_(event);
}

void TourBoxBleCompat::onDisconnected(uint16_t connHandle) {
  if (recoveryRequested_.load(std::memory_order_acquire)) return;
  uint16_t expected = connHandle;
  if (!activeConnHandle_.compare_exchange_strong(expected, 0xFFFF,
                                                  std::memory_order_acq_rel,
                                                  std::memory_order_acquire)) return;
  sessionEpoch_.fetch_add(1, std::memory_order_acq_rel);
  connected_.store(false, std::memory_order_release);
  notifyEnabled_.store(false, std::memory_order_release);
  configured_.store(false, std::memory_order_release);
  GattEvent event{};
  event.type = GattEventType::Disconnect;
  event.connHandle = connHandle;
  event.generation = sessionEpoch_.load(std::memory_order_acquire);
  postGattEvent_(event);
}

void TourBoxBleCompat::onNotifySubscription(NimBLEConnInfo& connInfo, uint16_t subValue) {
  const uint16_t handle = connInfo.getConnHandle();
  if (recoveryRequested_.load(std::memory_order_acquire) ||
      activeConnHandle_.load(std::memory_order_acquire) != handle) return;
  if (subscribeHandler_) subscribeHandler_(connInfo, subValue);
  GattEvent event{};
  event.type = GattEventType::NotifySubscription;
  event.connHandle = handle;
  event.subValue = subValue;
  event.generation = sessionEpoch_.load(std::memory_order_acquire);
  postGattEvent_(event);
}

void TourBoxBleCompat::onFff5NotifySubscription(NimBLEConnInfo& connInfo, uint16_t subValue) {
  const uint16_t handle = connInfo.getConnHandle();
  if (recoveryRequested_.load(std::memory_order_acquire) ||
      activeConnHandle_.load(std::memory_order_acquire) != handle) return;
  GattEvent event{};
  event.type = GattEventType::Fff5Subscription;
  event.connHandle = handle;
  event.subValue = subValue;
  event.generation = sessionEpoch_.load(std::memory_order_acquire);
  postGattEvent_(event);
}

void TourBoxBleCompat::onWriteFromGatt(uint16_t connHandle, const uint8_t* data, size_t length) {
  if (!data || length == 0 || length > 64 ||
      recoveryRequested_.load(std::memory_order_acquire) ||
      activeConnHandle_.load(std::memory_order_acquire) != connHandle) return;
  GattEvent event{};
  event.type = GattEventType::Write;
  event.connHandle = connHandle;
  event.length = static_cast<uint8_t>(length);
  memcpy(event.data, data, length);
  event.generation = sessionEpoch_.load(std::memory_order_acquire);
  postGattEvent_(event);
}

void TourBoxBleCompat::resetSession_() {
  sessionEpoch_.fetch_add(1, std::memory_order_acq_rel);
  notifyEnabled_.store(false, std::memory_order_release);
  fff5NotifyEnabled_ = false;
  unlocked_ = false;
  configured_.store(false, std::memory_order_release);
  android75Started_ = false;
  android75FallbackCount_ = 0;
  for (bool& seen : configSeen_) seen = false;
}

void TourBoxBleCompat::resetSessionStateForConnect_() {
  notifyEnabled_.store(false, std::memory_order_release);
  fff5NotifyEnabled_ = false;
  unlocked_ = false;
  configured_.store(false, std::memory_order_release);
  android75Started_ = false;
  android75FallbackCount_ = 0;
  for (bool& seen : configSeen_) seen = false;
  connected_.store(true, std::memory_order_release);
  Serial.println("[TourBox] connection accepted");
}

bool TourBoxBleCompat::enqueueProtocolNotify_(const uint8_t* data, size_t length,
                                               const char* label) {
  if (!data || length == 0 || length > 40 ||
      recoveryRequested_.load(std::memory_order_acquire) || !protocolTxQueue_) {
    Serial.printf("[TourBox] FFF1 protocol TX rejected (%s) len=%u\n",
                  label, static_cast<unsigned>(length));
    return false;
  }
  NotifyFrame frame{};
  frame.length = static_cast<uint8_t>(length);
  memcpy(frame.data, data, length);
  frame.inputEvent = false;
  const uint32_t frameEpoch = processingGattEpoch_ != 0
      ? processingGattEpoch_ : sessionEpoch_.load(std::memory_order_acquire);
  if (recoveryRequested_.load(std::memory_order_acquire) ||
      frameEpoch != sessionEpoch_.load(std::memory_order_acquire)) return false;
  frame.generation = frameEpoch;
  if (xQueueSend(protocolTxQueue_, &frame, 0) != pdTRUE) {
    Serial.printf("[TourBox] FFF1 protocol TX queue full (%s)\n", label);
    return false;
  }
  return true;
}

bool TourBoxBleCompat::notifyNow_(const NotifyFrame& frame) {
  if (recoveryRequested_.load(std::memory_order_acquire) ||
      frame.generation != sessionEpoch_.load(std::memory_order_acquire) ||
      activeConnHandle_.load(std::memory_order_acquire) == 0xFFFF ||
      !connected_.load(std::memory_order_acquire) ||
      !notifyEnabled_.load(std::memory_order_acquire) || !notifyCharacteristic_) return false;
  bool expected = false;
  if (!notifyInFlight_.compare_exchange_strong(expected, true, std::memory_order_acq_rel,
                                                std::memory_order_acquire)) return false;
  const bool stillValid =
      !recoveryRequested_.load(std::memory_order_acquire) &&
      frame.generation == sessionEpoch_.load(std::memory_order_acquire) &&
      activeConnHandle_.load(std::memory_order_acquire) != 0xFFFF &&
      connected_.load(std::memory_order_acquire) &&
      notifyEnabled_.load(std::memory_order_acquire);
  bool ok = false;
  if (stillValid) {
    notifyCharacteristic_->setValue(frame.data, frame.length);
    ok = notifyCharacteristic_->notify();
  }
  notifyInFlight_.store(false, std::memory_order_release);
  if (ok) {
    Serial.printf("[TourBox] FFF1 TX %s len=%u ok=1 data=",
                  frame.inputEvent ? "input-event" : "protocol",
                  static_cast<unsigned>(frame.length));
    printHex(frame.data, frame.length);
    Serial.println();
  }
  return ok;
}

void TourBoxBleCompat::poll() {
  if (recoveryRequested_.load(std::memory_order_acquire)) return;

  GattEvent event{};
  while (gattEventQueue_ && xQueueReceive(gattEventQueue_, &event, 0) == pdTRUE) {
    if (recoveryRequested_.load(std::memory_order_acquire)) return;
    if (event.generation != sessionEpoch_.load(std::memory_order_acquire)) continue;
    const uint16_t active = activeConnHandle_.load(std::memory_order_acquire);
    if (event.type == GattEventType::Connect) {
      if (active == event.connHandle) resetSessionStateForConnect_();
      continue;
    }
    if (event.type == GattEventType::Disconnect) {
      if (active == 0xFFFF || active == event.connHandle) {
        connected_.store(false, std::memory_order_release);
        resetSession_();
      }
      continue;
    }
    if (active != event.connHandle || !connected_.load(std::memory_order_acquire)) continue;
    if (event.type == GattEventType::NotifySubscription) {
      const bool enabled = (event.subValue & 1U) != 0;
      notifyEnabled_.store(enabled, std::memory_order_release);
      if (!enabled) resetSession_();
      Serial.printf("[TourBox] FFF1 notify %s (CCCD=%04X)\n",
                    enabled ? "enabled" : "disabled", event.subValue);
    } else if (event.type == GattEventType::Fff5Subscription) {
      fff5NotifyEnabled_ = (event.subValue & 1U) != 0;
      Serial.printf("[TourBox] FFF5 notify %s (CCCD=%04X)\n",
                    fff5NotifyEnabled_ ? "enabled" : "disabled", event.subValue);
    } else if (event.type == GattEventType::Write) {
      Serial.printf("[TourBox] FFF2 RX len=%u data=",
                    static_cast<unsigned>(event.length));
      printHex(event.data, event.length);
      Serial.println();
      processingGattEpoch_ = event.generation;
      handleWrite_(event.data, event.length);
      processingGattEpoch_ = 0;
    }
  }

  // Drop only stale-session frames. Protocol replies and input events have
  // independent queues, so input pressure cannot erase a protocol response.
  NotifyFrame frame{};
  while (protocolTxQueue_ && xQueuePeek(protocolTxQueue_, &frame, 0) == pdTRUE &&
         frame.generation != sessionEpoch_.load(std::memory_order_acquire)) {
    (void)xQueueReceive(protocolTxQueue_, &frame, 0);
  }
  while (inputTxQueue_ && xQueuePeek(inputTxQueue_, &frame, 0) == pdTRUE &&
         frame.generation != sessionEpoch_.load(std::memory_order_acquire)) {
    (void)xQueueReceive(inputTxQueue_, &frame, 0);
  }

  if (!connected_.load(std::memory_order_acquire) ||
      !notifyEnabled_.load(std::memory_order_acquire)) return;
  QueueHandle_t source = nullptr;
  if (preferProtocolTx_) {
    if (protocolTxQueue_ && xQueuePeek(protocolTxQueue_, &frame, 0) == pdTRUE) {
      source = protocolTxQueue_;
      preferProtocolTx_ = false;
    } else if (inputTxQueue_ && xQueuePeek(inputTxQueue_, &frame, 0) == pdTRUE) {
      source = inputTxQueue_;
      preferProtocolTx_ = true;
    }
  } else {
    if (inputTxQueue_ && xQueuePeek(inputTxQueue_, &frame, 0) == pdTRUE) {
      source = inputTxQueue_;
      preferProtocolTx_ = true;
    } else if (protocolTxQueue_ && xQueuePeek(protocolTxQueue_, &frame, 0) == pdTRUE) {
      source = protocolTxQueue_;
      preferProtocolTx_ = false;
    }
  }
  if (source && notifyNow_(frame)) {
    NotifyFrame completed{};
    (void)xQueueReceive(source, &completed, 0);
  }
}

bool TourBoxBleCompat::finishRecovery() {
  if (!recoveryRequested_.load(std::memory_order_acquire) ||
      notifyInFlight_.load(std::memory_order_acquire) ||
      (server_ && server_->getConnectedCount() != 0)) return false;
  GattEvent staleGatt{};
  while (gattEventQueue_ && xQueueReceive(gattEventQueue_, &staleGatt, 0) == pdTRUE) {}
  NotifyFrame stale{};
  while (protocolTxQueue_ && xQueueReceive(protocolTxQueue_, &stale, 0) == pdTRUE) {}
  while (inputTxQueue_ && xQueueReceive(inputTxQueue_, &stale, 0) == pdTRUE) {}
  activeConnHandle_.store(0xFFFF, std::memory_order_release);
  connected_.store(false, std::memory_order_release);
  notifyEnabled_.store(false, std::memory_order_release);
  configured_.store(false, std::memory_order_release);
  const uint32_t dropped = droppedGattEvents_.exchange(0, std::memory_order_relaxed);
  Serial.printf("[TourBox] BLE recovery complete; dropped_gatt=%lu\n",
                static_cast<unsigned long>(dropped));
  recoveryRequested_.store(false, std::memory_order_release);
  return true;
}

bool TourBoxBleCompat::sendNotify_(const uint8_t* data, size_t length, const char* label) {
  return enqueueProtocolNotify_(data, length, label);
}

bool TourBoxBleCompat::sendEvent(uint8_t payload) {
  // Snapshot before readiness checks so a racing disconnect cannot relabel an
  // old physical input edge as belonging to the replacement BLE session.
  const uint32_t eventSessionEpoch = sessionEpoch_.load(std::memory_order_acquire);
  if (!configured_.load(std::memory_order_acquire) ||
      !connected_.load(std::memory_order_acquire) ||
      !notifyEnabled_.load(std::memory_order_acquire) ||
      recoveryRequested_.load(std::memory_order_acquire) || !inputTxQueue_) {
    Serial.printf("[TourBox] input 0x%02X suppressed: protocol not ready\n", payload);
    return false;
  }
  NotifyFrame frame{};
  frame.length = 1;
  frame.data[0] = payload;
  frame.inputEvent = true;
  frame.generation = eventSessionEpoch;
  if (xQueueSend(inputTxQueue_, &frame, 0) != pdTRUE) {
    Serial.printf("[TourBox] FFF1 input TX queue full payload=%02X\n", payload);
    return false;
  }
  return true;
}

bool TourBoxBleCompat::isHapticByteOffset_(size_t offset) const {
  // The source prototype ignored every even offset from 4 through 92
  // because those bytes appeared to vary with haptic settings.
  return offset >= 4 && offset <= 92 && (offset % 2 == 0);
}

bool TourBoxBleCompat::matchesConfigChunk_(const uint8_t* data, size_t length,
                                            size_t index) const {
  if (!data || index >= 5 || length != kConfigChunks[index].length) return false;
  size_t start = 0;
  for (size_t i = 0; i < index; ++i) start += kConfigChunks[i].length;
  for (size_t i = 0; i < length; ++i) {
    if (isHapticByteOffset_(start + i)) continue;
    if (data[i] != kConfigChunks[index].bytes[i]) return false;
  }
  return true;
}

void TourBoxBleCompat::handleAndroid75_(const uint8_t* data, size_t length, bool fallback) {
  const uint8_t* command = fallback ? kAndroid75FallbackCommand : kAndroid75StartupCommand;
  const size_t commandLength = fallback ? sizeof(kAndroid75FallbackCommand)
                                        : sizeof(kAndroid75StartupCommand);
  if (length != commandLength || memcmp(data, command, commandLength) != 0) return;

  if (fallback) {
    ++android75FallbackCount_;
  } else {
    android75Started_ = true;
  }

  const uint8_t* prefix = fallback ? kAndroid75FallbackResponsePrefix
                                   : kAndroid75StartupResponsePrefix;
  uint8_t response[5 + 3 + sizeof(kUnlockResponse)] = {};
  memcpy(response, prefix, 5);
  response[5] = static_cast<uint8_t>((sizeof(kUnlockResponse) >> 8) & 0xff);
  response[6] = static_cast<uint8_t>(sizeof(kUnlockResponse) & 0xff);
  response[7] = 0xfe;
  memcpy(response + 8, kUnlockResponse, sizeof(kUnlockResponse));

  ch340Log(Ch340LogLevel::Info, "BLE-75",
           "%s request accepted; response frame len=%u body=%u",
           fallback ? "0001 fallback" : "0007 startup",
           static_cast<unsigned>(sizeof(response)),
           static_cast<unsigned>(sizeof(kUnlockResponse)));
  sendNotify_(response, sizeof(response),
              fallback ? "android-75-0001-response" : "android-75-0007-response");
}

void TourBoxBleCompat::handleWrite_(const uint8_t* data, size_t length) {
  if ((length == sizeof(kAndroid75StartupCommand) &&
       memcmp(data, kAndroid75StartupCommand, sizeof(kAndroid75StartupCommand)) == 0) ||
      (length == sizeof(kAndroid75FallbackCommand) &&
       memcmp(data, kAndroid75FallbackCommand, sizeof(kAndroid75FallbackCommand)) == 0)) {
    const bool fallback = data[4] == 0x01;
    handleAndroid75_(data, length, fallback);
    return;
  }

  bool unlock = length == sizeof(kUnlockCommand) &&
                memcmp(data, kUnlockCommand, sizeof(kUnlockCommand)) == 0;
  if (unlock) {
    unlocked_ = true;
    configured_ = false;
    for (bool& seen : configSeen_) seen = false;
    Serial.println("[TourBox] unlock command accepted (static prototype response)");
    ch340Log(Ch340LogLevel::Info, "BLE-55", "unlock request accepted; sending 26-byte 02/04 response");
    sendNotify_(kUnlockResponse, sizeof(kUnlockResponse), "unlock-response");
    return;
  }

  for (size_t i = 0; i < 5; ++i) {
    if (!matchesConfigChunk_(data, length, i)) continue;
    if (!unlocked_) {
      Serial.printf("[TourBox] %s received before unlock; not accepted\n", kConfigChunks[i].label);
      return;
    }
    if (!configSeen_[i]) {
      configSeen_[i] = true;
      unsigned count = 0;
      for (bool seen : configSeen_) if (seen) ++count;
      Serial.printf("[TourBox] %s accepted (%u/5)\n", kConfigChunks[i].label, count);
      if (count == 5) {
        configured_ = true;
        Serial.println("[TourBox] initialization gate open; input notifications enabled");
        ch340Log(Ch340LogLevel::Info, "BLE-CONFIG", "five configuration chunks accepted; FFF1 input enabled");
      }
    } else {
      Serial.printf("[TourBox] duplicate %s\n", kConfigChunks[i].label);
    }
    return;
  }

  Serial.println("[TourBox] unknown FFF2 command");
}

}  // namespace navio
