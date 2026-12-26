#include "hid/BleTransport.h"
#include "diag/Ch340Diagnostics.h"

#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>
#include <Preferences.h>
#include <host/ble_store.h>

#include "hid/HidUsage.h"
#include "hid/TourBoxBleCompat.h"

namespace navio {

// ---------------------------------------------------------------------------
// HID Report Map：键盘(报告1) + 消费控制(报告2) + 鼠标(报告3)。
// 逐字节采用 HijelHID（NimBLE 2.3.8+）已验证可用的描述符——HID 描述符的细微
// 偏差主机栈不会报错，只会静默丢弃报告（D12 教训）。
// ---------------------------------------------------------------------------
#if NAVIO_TOURBOX_TEST
// Match the supplied Console-discoverable prototype: one vendor-defined 8-byte
// input report and one 8-byte output report. Actual TourBox events still use FFF1.
static const uint8_t kTourBoxMinimalReportMap[] = {
    0x06, 0x00, 0xFF, 0x09, 0x01, 0xA1, 0x01, 0x85, 0x01,
    0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x08,
    0x09, 0x01, 0x81, 0x02, 0x95, 0x08, 0x09, 0x01, 0x91, 0x02, 0xC0
};
#endif

static const uint8_t kReportMap[] = {
    // ── Keyboard (Report ID 0x01) ──────────────────────────────────────
    0x05, 0x01,        // Usage Page (Generic Desktop)
    0x09, 0x06,        // Usage (Keyboard)
    0xA1, 0x01,        // Collection (Application)
    0x85, 0x01,        //   Report ID (1)
    0x05, 0x07,        //   Usage Page (Key Codes)
    0x19, 0xE0,        //   Usage Minimum (Left Control)
    0x29, 0xE7,        //   Usage Maximum (Right GUI)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x01,        //   Logical Maximum (1)
    0x75, 0x01,        //   Report Size (1 bit)
    0x95, 0x08,        //   Report Count (8)
    0x81, 0x02,        //   Input (Data, Variable, Absolute) — modifier byte
    0x95, 0x01,        //   Report Count (1)
    0x75, 0x08,        //   Report Size (8 bits)
    0x81, 0x01,        //   Input (Constant) — reserved byte
    0x95, 0x05,        //   Report Count (5)
    0x75, 0x01,        //   Report Size (1 bit)
    0x05, 0x08,        //   Usage Page (LEDs)
    0x19, 0x01,        //   Usage Minimum (Num Lock)
    0x29, 0x05,        //   Usage Maximum (Kana)
    0x91, 0x02,        //   Output (Data, Variable, Absolute)
    0x95, 0x01,        //   Report Count (1)
    0x75, 0x03,        //   Report Size (3 bits)
    0x91, 0x01,        //   Output (Constant) — padding
    0x95, 0x06,        //   Report Count (6)
    0x75, 0x08,        //   Report Size (8 bits)
    0x15, 0x00,        //   Logical Minimum (0)
    0x26, 0xE7, 0x00,  //   Logical Maximum (0xE7)
    0x05, 0x07,        //   Usage Page (Key Codes)
    0x19, 0x00,        //   Usage Minimum (0)
    0x2A, 0xE7, 0x00,  //   Usage Maximum (0xE7)
    0x81, 0x00,        //   Input (Data, Array, Absolute) — 6-key rollover
    0xC0,              // End Collection (Keyboard)
    // ── Consumer Control (Report ID 0x02) ─────────────────────────────
    0x05, 0x0C,        // Usage Page (Consumer)
    0x09, 0x01,        // Usage (Consumer Control)
    0xA1, 0x01,        // Collection (Application)
    0x85, 0x02,        //   Report ID (2)
    0x15, 0x00,        //   Logical Minimum (0)
    0x26, 0xFF, 0x03,  //   Logical Maximum (0x3FF)
    0x19, 0x00,        //   Usage Minimum (0)
    0x2A, 0xFF, 0x03,  //   Usage Maximum (0x3FF)
    0x75, 0x10,        //   Report Size (16 bits)
    0x95, 0x01,        //   Report Count (1)
    0x81, 0x00,        //   Input (Data, Array, Absolute)
    0xC0,              // End Collection (Consumer Control)
    // ── Mouse (Report ID 0x03)：3 键 + X/Y/滚轮（相对值） ──────────────
    0x05, 0x01,        // Usage Page (Generic Desktop)
    0x09, 0x02,        // Usage (Mouse)
    0xA1, 0x01,        // Collection (Application)
    0x09, 0x01,        //   Usage (Pointer)
    0xA1, 0x00,        //   Collection (Physical)
    0x85, 0x03,        //     Report ID (3)
    0x05, 0x09,        //     Usage Page (Button)
    0x19, 0x01,        //     Usage Minimum (1)
    0x29, 0x03,        //     Usage Maximum (3)
    0x15, 0x00,        //     Logical Minimum (0)
    0x25, 0x01,        //     Logical Maximum (1)
    0x95, 0x03,        //     Report Count (3)
    0x75, 0x01,        //     Report Size (1 bit)
    0x81, 0x02,        //     INPUT (Data, Variable, Absolute)
    0x95, 0x01,        //     Report Count (1)
    0x75, 0x05,        //     Report Size (5 bits)
    0x81, 0x03,        //     INPUT (Constant) — padding
    0x05, 0x01,        //     Usage Page (Generic Desktop)
    0x09, 0x30,        //     Usage (X)
    0x09, 0x31,        //     Usage (Y)
    0x09, 0x38,        //     Usage (Wheel)
    0x15, 0x81,        //     Logical Minimum (-127)
    0x25, 0x7F,        //     Logical Maximum (127)
    0x75, 0x08,        //     Report Size (8 bits)
    0x95, 0x03,        //     Report Count (3)
    0x81, 0x06,        //     INPUT (Data, Variable, Relative)
    0xC0,              //   End Collection (Physical)
    0xC0,              // End Collection (Mouse)
};

static NimBLEServer* server = nullptr;
static NimBLEHIDDevice* hid = nullptr;
static NimBLECharacteristic* chrKeyboard = nullptr;  // 报告 1
static NimBLECharacteristic* chrKeyboardOutput = nullptr;
static NimBLECharacteristic* chrConsumer = nullptr;  // 报告 2
static NimBLECharacteristic* chrMouse = nullptr;     // 报告 3

static BleTransport* s_self = nullptr;

#if NAVIO_TOURBOX_TEST
static void handleTourBoxNotifySubscription(NimBLEConnInfo& connInfo, uint16_t subValue) {
  if (s_self) s_self->onSubscribe_(connInfo, 4, subValue);
}
#endif

BleBondAddress fromNimBLEAddress(const NimBLEAddress& address) {
  BleBondAddress result;
  result.type = address.getType();
  memcpy(result.value, address.getVal(), sizeof(result.value));
  return result;
}

NimBLEAddress toNimBLEAddress(const BleBondAddress& address) {
  ble_addr_t native;
  native.type = address.type;
  memcpy(native.val, address.value, sizeof(native.val));
  return NimBLEAddress(native);
}

bool sameAddress(const BleBondAddress& a, const BleBondAddress& b) {
  return a.type == b.type && memcmp(a.value, b.value, sizeof(a.value)) == 0;
}


class BondStoreCallbacks : public NimBLEDeviceCallbacks {
 public:
  int onStoreStatus(struct ble_store_status_event* event, void* arg) override {
    (void)arg;
    if (event->event_code == BLE_STORE_EVENT_FULL) return 0;
    return BLE_HS_ENOMEM;
  }
};

static BondStoreCallbacks bondStoreCallbacks;

class ServerCallbacks : public NimBLEServerCallbacks {
 public:
  void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override {
    (void)pServer;
    if (s_self) s_self->onConnect_(connInfo);
  }
  void onIdentity(NimBLEConnInfo& connInfo) override {
    if (s_self) s_self->onPeerSecurity_(connInfo);
  }
  void onAuthenticationComplete(NimBLEConnInfo& connInfo) override {
    if (s_self) s_self->onPeerSecurity_(connInfo);
  }
  void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) override {
    (void)pServer;
    if (s_self) s_self->onDisconnect_(connInfo.getConnHandle(), reason);
  }
};

class ReportCallbacks : public NimBLECharacteristicCallbacks {
 public:
  explicit ReportCallbacks(uint8_t reportId) : reportId_(reportId) {}

  void onSubscribe(NimBLECharacteristic* characteristic, NimBLEConnInfo& connInfo,
                   uint16_t subValue) override {
    (void)characteristic;
    if (s_self) s_self->onSubscribe_(connInfo, reportId_, subValue);
  }

 private:
  uint8_t reportId_;
};

int handleCccdWrite(ble_gap_event* event, void* arg) {
  (void)arg;
  if (!s_self || event->type != BLE_GAP_EVENT_SUBSCRIBE ||
      event->subscribe.reason != BLE_GAP_SUBSCRIBE_REASON_WRITE) {
    return 0;
  }

  ble_gap_conn_desc desc;
  if (ble_gap_conn_find(event->subscribe.conn_handle, &desc) != 0) return 0;
  s_self->onCccdWrite_(event->subscribe.conn_handle, event->subscribe.attr_handle,
                       NimBLEAddress(desc.peer_id_addr), NimBLEAddress(desc.peer_ota_addr));
  return 0;
}

void BleTransport::begin() {
  s_self = this;
  eventQueue_ = xQueueCreate(32, sizeof(Event));
  if (!eventQueue_) {
    Serial.println("[Navio] BLE event queue allocation failed");
    return;
  }

#if NAVIO_TOURBOX_TEST
  NimBLEDevice::init("TourBox Elite Plus");
  if (!NimBLEDevice::setOwnAddrType(BLE_OWN_ADDR_PUBLIC)) {
    Serial.println("[TourBox] WARNING: could not select public BLE address type");
  }
  NimBLEDevice::setPower(9);
  NimBLEDevice::setMTU(517);
#else
  NimBLEDevice::init("TourBox Elite Plus");
#endif
  NimBLEDevice::setDeviceCallbacks(&bondStoreCallbacks);
  if (!NimBLEDevice::setCustomGapHandler(handleCccdWrite)) {
    Serial.println("[Navio] BLE CCCD persistence handler registration failed");
  }
#if NAVIO_TOURBOX_TEST
  NimBLEDevice::setSecurityAuth(/*bond*/ true, /*mitm*/ false, /*secure conn*/ false);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
#else
  NimBLEDevice::setSecurityAuth(/*bond*/ true, /*mitm*/ false, /*secure conn*/ true);
#endif

  server = NimBLEDevice::createServer();
  server->advertiseOnDisconnect(false);
  server->setCallbacks(new ServerCallbacks(), false);

  hid = new NimBLEHIDDevice(server);
#if NAVIO_TOURBOX_TEST
  hid->setManufacturer("TourBox Tech");
  hid->setPnp(0x02, 0xC251, 0x2005, 0x0240);
#else
  hid->setManufacturer("TourBox Tech");
  hid->setPnp(0x01, 0x02E5, 0xBEEF, 0x0100);  // SIG source + Espressif VID
#endif
#if NAVIO_TOURBOX_TEST
  hid->setHidInfo(0x00, 0x02);
#else
  hid->setHidInfo(0x00, 0x01);
#endif
#if NAVIO_TOURBOX_TEST
  hid->setReportMap(const_cast<uint8_t*>(kTourBoxMinimalReportMap), sizeof(kTourBoxMinimalReportMap));
#else
  hid->setReportMap(const_cast<uint8_t*>(kReportMap), sizeof(kReportMap));
#endif
  hid->setBatteryLevel(100);

#if NAVIO_TOURBOX_TEST
  // Advertise the same firmware revision through Device Information Service.
  // This is version identity only; no OTA/DFU endpoint is implemented here.
  NimBLEService* deviceInfo = server->createService("180A");
  if (deviceInfo) {
    NimBLECharacteristic* firmwareRevision =
        deviceInfo->createCharacteristic("2A26", NIMBLE_PROPERTY::READ);
    if (firmwareRevision) {
      static const uint8_t kFirmwareRevision[] = {'2', '.', '4'};
      firmwareRevision->setValue(kFirmwareRevision, sizeof(kFirmwareRevision));
    }
    deviceInfo->start();
    Serial.println("[TourBox] DIS firmware revision advertised as 2.4");
  } else {
    Serial.println("[TourBox] DIS service creation failed");
  }
#endif

  static ReportCallbacks keyboardCallbacks(1);
  static ReportCallbacks consumerCallbacks(2);
  static ReportCallbacks mouseCallbacks(3);
#if NAVIO_TOURBOX_TEST
  chrKeyboard = hid->getInputReport(1);
  chrKeyboardOutput = hid->getOutputReport(1);
  chrConsumer = nullptr;
  chrMouse = nullptr;
  if (chrKeyboard) chrKeyboard->setCallbacks(&keyboardCallbacks);
  if (chrKeyboardOutput) {
    static const uint8_t emptyOutput[8] = {};
    chrKeyboardOutput->setValue(emptyOutput, sizeof(emptyOutput));
  }
#else
  chrKeyboard = hid->getInputReport(1);
  chrConsumer = hid->getInputReport(2);
  chrMouse = hid->getInputReport(3);
  chrKeyboard->setCallbacks(&keyboardCallbacks);
  chrConsumer->setCallbacks(&consumerCallbacks);
  chrMouse->setCallbacks(&mouseCallbacks);
#endif

  NimBLEAdvertising* adv = server->getAdvertising();
#if NAVIO_TOURBOX_TEST
  // Mirror the prototype's packet split: short UUIDs + complete name in ADV,
  // full 128-bit FFF0 UUID + connection parameters in scan response.
  adv->setPreferredParams(0x06, 0x12);
  adv->setMinInterval(0x20);
  adv->setMaxInterval(0x40);
  adv->enableScanResponse(true);
  NimBLEAdvertisementData advertisementData;
  NimBLEAdvertisementData scanResp;
  // Windows Console 5.14.0 requires the complete Manufacturer Data bytes
  // 54 42 45 20 01. Android's manufacturerData payload excludes the first
  // two company-ID bytes (0x4254), so payload[2] remains 0x01 for its filter.
  static constexpr uint8_t kElitePlusDiscoveryMarker[] = {
      0x54, 0x42, 0x45, 0x20, 0x01
  };
  advertisementData.setFlags(0x06);
  advertisementData.addServiceUUID(NimBLEUUID("FFF0"));
  advertisementData.addServiceUUID(hid->getHidService()->getUUID());
  advertisementData.setName("TourBox Elite Plus", true);
  // FFF0 is already advertised as a 16-bit UUID in the primary packet.
  // Keep scan response space for the APK discovery marker.
  scanResp.setManufacturerData(kElitePlusDiscoveryMarker, sizeof(kElitePlusDiscoveryMarker));
  scanResp.setPreferredParams(0x06, 0x12);
  scanResp.setAppearance(0x03C0);
  adv->setAdvertisementData(advertisementData);
  adv->setScanResponseData(scanResp);
#else
  adv->setAppearance(0x03C1);  // HID Keyboard
  adv->addServiceUUID(hid->getHidService()->getUUID());
  adv->addServiceUUID(hid->getBatteryService()->getUUID());
  adv->setPreferredParams(0x06, 0x06);  // 首选连接间隔 7.5ms；实际参数由主机决定
  adv->enableScanResponse(true);
  NimBLEAdvertisementData scanResp;
  scanResp.setName("TourBox Elite Plus");
  adv->setScanResponseData(scanResp);
#endif

#if NAVIO_TOURBOX_TEST
  if (!tourBoxCompat_.begin(server, handleTourBoxNotifySubscription)) {
    Serial.println("[TourBox] FFF0 compatibility service initialization failed; BLE advertising disabled");
    return;
  }
#endif

  pairingMode_ = NimBLEDevice::getNumBonds() == 0;
  ch340Log(Ch340LogLevel::Info, "BLE", "BLE stack initialized; existing bonds=%d",
           NimBLEDevice::getNumBonds());
  updateAdvertising_();
}

uint32_t BleTransport::currentEventGeneration_() const {
#if NAVIO_TOURBOX_TEST
  return tourBoxCompat_.generation();
#else
  return 0;
#endif
}

void BleTransport::postEvent_(const Event& event) {
#if NAVIO_TOURBOX_TEST
  if (tourBoxCompat_.recoveryRequested() ||
      eventResyncPending_.load(std::memory_order_acquire)) {
    droppedEvents_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
#endif
  if (!eventQueue_ || xQueueSend(eventQueue_, &event, 0) != pdTRUE) {
    droppedEvents_.fetch_add(1, std::memory_order_relaxed);
#if NAVIO_TOURBOX_TEST
    eventResyncPending_.store(true, std::memory_order_release);
#endif
  }
}

void BleTransport::onConnect_(const NimBLEConnInfo& connInfo) {
#if NAVIO_TOURBOX_TEST
  tourBoxCompat_.onConnected(connInfo.getConnHandle());
#endif
  Event event{};
  event.type = EventType::Connect;
  event.connHandle = connInfo.getConnHandle();
  event.peerAddress = fromNimBLEAddress(connInfo.getIdAddress());
  event.otaAddress = fromNimBLEAddress(connInfo.getAddress());
  event.generation = currentEventGeneration_();
  postEvent_(event);
}

void BleTransport::onPeerSecurity_(const NimBLEConnInfo& connInfo) {
  Event event{};
  event.type = EventType::Security;
  event.connHandle = connInfo.getConnHandle();
  event.peerAddress = fromNimBLEAddress(connInfo.getIdAddress());
  event.otaAddress = fromNimBLEAddress(connInfo.getAddress());
  event.generation = currentEventGeneration_();
  postEvent_(event);
}

void BleTransport::onDisconnect_(uint16_t connHandle, int reason) {
#if NAVIO_TOURBOX_TEST
  tourBoxCompat_.onDisconnected(connHandle);
#endif
  Event event{};
  event.type = EventType::Disconnect;
  event.connHandle = connHandle;
  event.subValue = static_cast<uint16_t>(reason);
  event.generation = currentEventGeneration_();
  postEvent_(event);
}

void BleTransport::onSubscribe_(const NimBLEConnInfo& connInfo, uint8_t reportId, uint16_t subValue) {
  Event event{};
  event.type = EventType::Subscribe;
  event.connHandle = connInfo.getConnHandle();
  event.reportId = reportId;
  event.subValue = subValue;
  event.peerAddress = fromNimBLEAddress(connInfo.getIdAddress());
  event.otaAddress = fromNimBLEAddress(connInfo.getAddress());
  event.generation = currentEventGeneration_();
  postEvent_(event);
}

void BleTransport::onCccdWrite_(uint16_t connHandle, uint16_t attrHandle,
                                const NimBLEAddress& peerAddress,
                                const NimBLEAddress& otaAddress) {
  Event event{};
  event.type = EventType::PersistCccd;
  event.connHandle = connHandle;
  event.subValue = attrHandle;
  event.peerAddress = fromNimBLEAddress(peerAddress);
  event.otaAddress = fromNimBLEAddress(otaAddress);
  event.generation = currentEventGeneration_();
  postEvent_(event);
}

void BleTransport::persistCccd_(const Event& event) {
  NimBLEAddress peer = toNimBLEAddress(event.peerAddress);
  ble_store_key_cccd key = {};
  key.peer_addr = *peer.getBase();
  key.chr_val_handle = event.subValue;

  ble_store_value_cccd value = {};
  if (ble_store_read_cccd(&key, &value) != 0) {
    Serial.printf("[Navio] BLE CCCD read failed for attribute %u\n", event.subValue);
    return;
  }
  if (ble_store_delete_cccd(&key) != 0) {
    Serial.printf("[Navio] BLE CCCD delete failed for attribute %u\n", event.subValue);
    return;
  }
  if (value.flags && ble_store_write_cccd(&value) != 0) {
    Serial.printf("[Navio] BLE CCCD rewrite failed for attribute %u\n", event.subValue);
    return;
  }
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.printf("[BLE] CCCD persisted attribute=%u flags=%04X\n", event.subValue, value.flags);
#endif
}

void BleTransport::poll() {
#if NAVIO_TOURBOX_TEST
  if (!tourBoxCompat_.recoveryRequested() &&
      eventResyncPending_.exchange(false, std::memory_order_acq_rel)) {
    // NimBLE callbacks update the compat session handle before posting to this
    // secondary queue. Reconcile this queue from live peer state and keep a
    // healthy BLE connection instead of forcing an unnecessary reconnect.
    Event stale{};
    while (eventQueue_ && xQueueReceive(eventQueue_, &stale, 0) == pdTRUE) {}
    const uint8_t peerCount = server ? server->getConnectedCount() : 0;
    const uint16_t activeHandle = tourBoxCompat_.activeConnectionHandle();

    if (peerCount == 0) {
      if (activeHandle != 0xFFFF) tourBoxCompat_.onDisconnected(activeHandle);
      connected_ = false;
      connHandle_ = 0xFFFF;
      subscriptions_ = 0;
      primed_ = false;
      peerAddress_ = {};
      state_.releaseAll();
      Serial.println("[BLE_DIAG] transport event queue resynchronized: disconnected");
      if (advertisingWanted_) updateAdvertising_();
    } else if (activeHandle != 0xFFFF) {
      connected_ = true;
      connHandle_ = activeHandle;
      subscriptions_ = 0;
      primed_ = false;
      peerAddress_ = {};
      advertising_ = false;
      state_.releaseAll();
      Serial.printf("[BLE_DIAG] transport event queue resynchronized: connected handle=%u; link kept\n",
                    activeHandle);
    } else {
      // Wait for the connect callback to publish the authoritative handle.
      eventResyncPending_.store(true, std::memory_order_release);
      return;
    }
  }

  if (tourBoxCompat_.recoveryRequested()) {
    if (!unifiedRecoveryStarted_) {
      if (server) {
        server->getAdvertising()->stop();
        advertising_ = false;
      }
      if (connected_) releaseAll();
      connected_ = false;
      subscriptions_ = 0;
      primed_ = false;
      peerAddress_ = {};
      connHandle_ = 0xFFFF;
      unifiedRecoveryStarted_ = true;
      Serial.println("[BLE_DIAG] unified BLE/GATT recovery started");
    }

    if (tourBoxCompat_.notifyInFlight()) return;
    if (server) {
      const auto peers = server->getPeerDevices();
      for (uint16_t handle : peers) server->disconnect(handle);
    }
    Event stale{};
    while (eventQueue_ && xQueueReceive(eventQueue_, &stale, 0) == pdTRUE) {}
    tourBoxCompat_.poll();
    if (server && server->getConnectedCount() != 0) return;
    if (tourBoxCompat_.notifyInFlight() || !tourBoxCompat_.finishRecovery()) return;

    eventResyncPending_.store(false, std::memory_order_release);
    unifiedRecoveryStarted_ = false;
    Serial.println("[BLE_DIAG] unified BLE/GATT recovery complete");
    if (advertisingWanted_) updateAdvertising_();
    return;
  }
#endif

  if (uint32_t dropped = droppedEvents_.exchange(0, std::memory_order_relaxed)) {
    Serial.printf("[Navio] BLE event queue overflow: %lu dropped\n",
                  static_cast<unsigned long>(dropped));
  }

  Event event{};
  while (eventQueue_ && xQueueReceive(eventQueue_, &event, 0) == pdTRUE) {
#if NAVIO_TOURBOX_TEST
    if (event.generation != currentEventGeneration_()) continue;
    if (eventResyncPending_.load(std::memory_order_acquire)) break;
#endif
#if ARDUINO_USB_CDC_ON_BOOT
    uint8_t protocolMode = 0xFF;
    NimBLEAttValue modeValue = hid->getProtocolMode()->getValue();
    if (modeValue.size()) protocolMode = modeValue.data()[0];
    Serial.printf("[BLE] event=%u handle=%u report=%u sub=%u proto=%u subscriptions=%02X reason=%u\n",
                  static_cast<unsigned>(event.type), event.connHandle, event.reportId,
                  event.subValue, protocolMode, subscriptions_, event.subValue);
#endif
    switch (event.type) {
      case EventType::Connect:
        state_.releaseAll();
        subscriptions_ = 0;
        primed_ = false;
        connected_ = true;
        connHandle_ = event.connHandle;
        ch340Log(Ch340LogLevel::Info, "BLE", "connected handle=%u",
                 static_cast<unsigned>(event.connHandle));
        peerAddress_ = event.peerAddress;
        advertising_ = false;
        break;
      case EventType::Security:
        if (connected_ && event.connHandle == connHandle_ &&
            !toNimBLEAddress(event.peerAddress).isNull()) {
          peerAddress_ = event.peerAddress;
        }
        break;
      case EventType::Disconnect:
        if (!connected_) {
          advertising_ = false;
          if (!server || server->getConnectedCount() == 0) updateAdvertising_();
          break;
        }
        if (event.connHandle != connHandle_) break;
        connected_ = false;
        ch340Log(Ch340LogLevel::Info, "BLE", "disconnected handle=%u reason=%u",
                 static_cast<unsigned>(event.connHandle), static_cast<unsigned>(event.subValue));
        subscriptions_ = 0;
        peerAddress_ = {};
        state_.releaseAll();
        if (!server || server->getConnectedCount() == 0) updateAdvertising_();
        break;
      case EventType::Subscribe:
        if (!connected_ || event.connHandle != connHandle_) break;
#if NAVIO_TOURBOX_TEST
        if (event.reportId == 4) {
          // FFF1 subscription is independent of standard HID report subscriptions.
          break;
        }
#endif
        if (event.reportId < 1 || event.reportId > 3) break;
        if (event.subValue & 1) {
          subscriptions_ |= 1U << (event.reportId - 1);
        } else {
          subscriptions_ &= ~(1U << (event.reportId - 1));
        }
        if (subscriptions_) pairingMode_ = false;
        break;
      case EventType::PersistCccd:
        persistCccd_(event);
        break;
    }
  }

#if NAVIO_TOURBOX_TEST
  // GATT callbacks only enqueue data. Commands and serialized FFF1 TX run here.
  tourBoxCompat_.poll();
#endif

  // Reconcile a missed disconnect callback from NimBLE's authoritative peer count.
  if (connected_ && server && server->getConnectedCount() == 0) {
    Serial.println("[Navio] BLE connection state recovered after missed event");
    connected_ = false;
#if NAVIO_TOURBOX_TEST
    tourBoxCompat_.onDisconnected(connHandle_);
#endif
    subscriptions_ = 0;
    peerAddress_ = {};
    state_.releaseAll();
  }

  // Retry advertising without changing the configured advertising parameters.
  static uint32_t lastAdvertisingRecoveryCheckMs = 0;
  const uint32_t now = millis();
  if (static_cast<uint32_t>(now - lastAdvertisingRecoveryCheckMs) >= 1000) {
    lastAdvertisingRecoveryCheckMs = now;
    if (server && advertisingWanted_ && !connected_ &&
        server->getConnectedCount() == 0 &&
        !server->getAdvertising()->isAdvertising()) {
      updateAdvertising_();
    }
  }
}

void BleTransport::updateAdvertising_() {
  if (!server) return;
  NimBLEAdvertising* advertising = server->getAdvertising();
  const bool shouldAdvertise = advertisingWanted_ && !connected_;
  const bool actuallyAdvertising = advertising->isAdvertising();

  if (!shouldAdvertise) {
    if (actuallyAdvertising) advertising->stop();
    advertising_ = false;
    return;
  }

  // Keep the cached state aligned with NimBLE's actual GAP advertising state.
  if (actuallyAdvertising) {
    advertising_ = true;
    return;
  }
  advertising_ = false;

  advertising_ = advertising->start();
  Serial.printf("[Navio] BLE advertising start %s\n", advertising_ ? "ok" : "failed");
}

void BleTransport::restartAdvertising_() {
  if (server) server->getAdvertising()->stop();
  advertising_ = false;
  updateAdvertising_();
}

bool BleTransport::enterPairing() {
  ch340Log(Ch340LogLevel::Warn, "PAIR", "clearing all BLE bonds and host store");
  if (!clearBonds()) {
    ch340Log(Ch340LogLevel::Error, "PAIR", "BLE bond/store cleanup failed");
    return false;
  }
  pairingMode_ = true;
  advertisingWanted_ = true;
  restartAdvertising_();
  ch340Log(Ch340LogLevel::Info, "PAIR", "bond cleanup complete; pairing advertising restarted");
  return true;
}

uint8_t BleTransport::bondCount() {
  return static_cast<uint8_t>(min(NimBLEDevice::getNumBonds(), static_cast<int>(BLE_BOND_MAX)));
}

bool BleTransport::readBond(uint8_t index, BleBondInfo& out) {
  if (index >= bondCount()) return false;
  NimBLEAddress address = NimBLEDevice::getBondedAddress(index);
  if (address.isNull()) return false;
  out = {};
  out.address = fromNimBLEAddress(address);
  out.channel = BLE_CHANNEL_UNASSIGNED;
  out.lastUsedSeq = 0;
  out.connected = connected_ && sameAddress(peerAddress_, out.address);
  return true;
}



bool BleTransport::deleteBond(const BleBondAddress& address) {
  NimBLEAddress nimAddress = toNimBLEAddress(address);
  if (!NimBLEDevice::isBonded(nimAddress)) return false;
  if (connected_ && sameAddress(peerAddress_, address)) {
    releaseAll();
    server->disconnect(connHandle_);
  }
  if (!NimBLEDevice::deleteBond(nimAddress)) return false;
  restartAdvertising_();
  return true;
}

bool BleTransport::clearBonds() {
  if (connected_ && server) {
    releaseAll();
    server->disconnect(connHandle_);
  }
  if (!NimBLEDevice::deleteAllBonds()) {
    Serial.println("[BLE] failed to delete bonded peers");
    ch340Log(Ch340LogLevel::Error, "PAIR", "NimBLE deleteAllBonds failed");
    return false;
  }
  const int storeResult = ble_store_clear();
  if (storeResult != 0) {
    Serial.printf("[BLE] host store clear failed: %d\n", storeResult);
    return false;
  }
  pairingMode_ = true;
  advertisingWanted_ = true;
  restartAdvertising_();
  return true;
}

void BleTransport::pauseAdvertising() {
  advertisingWanted_ = false;
  updateAdvertising_();
}

void BleTransport::resumeAdvertising() {
  advertisingWanted_ = true;
  updateAdvertising_();
}

void BleTransport::prepareForDeepSleep() {
  if (!server) return;
  advertisingWanted_ = false;
  restartAdvertising_();
  if (connected_) {
    releaseAll();
    server->disconnect(connHandle_);
  }
  delay(50);
  if (!NimBLEDevice::deinit(false)) Serial.println("[Navio] BLE shutdown before deep sleep failed");
}

bool BleTransport::reportReady_(uint8_t reportId) const {
  return connected_ && reportId >= 1 && reportId <= 3 &&
         (subscriptions_ & (1U << (reportId - 1)));
}

void BleTransport::updateBattery(uint8_t pct) {
  // notify=true：Windows 等主机不主动轮询 BAS，静默写入永远到不了 UI
  if (hid) hid->setBatteryLevel(pct, true);
}

// —— 报告发送 ——//

// 键盘报告为纯 8 字节（mods+reserved+6键），不带 Report ID 前缀
// （Report Reference descriptor 已标明报告归属；对照 HijelHID 验证实现）
void BleTransport::sendKeyboardReport_() {
  if (!chrKeyboard || !reportReady_(1)) {
    lastNotifyOk_ = false;
    return;
  }
  // 预热：连接后首帧 notify 会被主机握手期丢弃，先发空报告垫场
  if (!primed_) {
    uint8_t empty[8] = {};
    chrKeyboard->setValue(empty, 8);
    if (!chrKeyboard->notify()) {
#if ARDUINO_USB_CDC_ON_BOOT
      Serial.println("[BLE] keyboard prime notify failed");
#endif
      lastNotifyOk_ = false;
      return;
    }
    primed_ = true;
    delay(50);
  }
  uint8_t report[8] = {state_.mods(), 0, 0, 0, 0, 0, 0, 0};
  memcpy(report + 2, state_.keys(), 6);
  chrKeyboard->setValue(report, sizeof(report));
  lastNotifyOk_ = chrKeyboard->notify();
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.printf("[BLE] keyboard report mods=%02X keys=%02X %02X %02X %02X %02X %02X ok=%u\n",
                report[0], report[2], report[3], report[4], report[5], report[6], report[7],
                static_cast<unsigned>(lastNotifyOk_));
#endif
}

void BleTransport::pressChord(uint8_t modMask, uint16_t usage) {
  if (!reportReady_(1)) {
#if ARDUINO_USB_CDC_ON_BOOT
    Serial.printf("[BLE] drop key=%02X connected=%u subscriptions=%02X\n",
                  usage, static_cast<unsigned>(connected_), subscriptions_);
#endif
    lastNotifyOk_ = false;
    return;
  }
  state_.pressChord(modMask, usage);
  sendKeyboardReport_();
}

void BleTransport::releaseChord(uint8_t modMask, uint16_t usage) {
  state_.releaseChord(modMask, usage);
  sendKeyboardReport_();
}

void BleTransport::releaseAll() {
  state_.releaseAll();
  sendKeyboardReport_();
  sendConsumerReport_();
}

void BleTransport::consumerPress(uint16_t usage) {
  if (!reportReady_(2)) return;
  state_.pressConsumer(usage);
  sendConsumerReport_();
}

void BleTransport::consumerRelease(uint16_t usage) {
  state_.releaseConsumer(usage);
  sendConsumerReport_();
}

void BleTransport::sendConsumerReport_() {
  if (!chrConsumer || !reportReady_(2)) return;
  uint16_t usage = state_.consumerUsage();
  uint8_t report[2] = {static_cast<uint8_t>(usage & 0xFF),
                       static_cast<uint8_t>(usage >> 8)};
  chrConsumer->setValue(report, 2);
  chrConsumer->notify();
}

void BleTransport::mouseWheel(int8_t dy) {
  if (!chrMouse || !reportReady_(3)) return;
  uint8_t report[4] = {0, 0, 0, static_cast<uint8_t>(dy)};  // 按钮, X, Y, 滚轮
  chrMouse->setValue(report, 4);
  chrMouse->notify();
}

}  // namespace navio
