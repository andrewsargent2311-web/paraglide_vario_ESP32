#include "ble_manager.h"
#include "EngineNmea.h"
#include "Gps.h"
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <atomic>
#include <string>
#include <strings.h>

// =====================================================
// PROTOCOL: both device kinds use the Nordic UART Service; its TX
// characteristic notifies ASCII NMEA. MTU-sized notifications are treated
// as arbitrary stream fragments and reassembled into lines.
// =====================================================
static const char* NUS_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
static const char* NUS_CHAR_TX_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";  // notify: peripheral -> us

// Seconds per scan burst while a Pair screen is open, and while hunting
// for a remembered device -- NimBLEScan::start() below is given a
// callback so this never blocks the caller.
#define BLE_SCAN_WINDOW_S 4
// How often bleManagerLoop() starts a fresh scan burst to look for a
// remembered device that isn't currently connected.
#define BLE_RECONNECT_RETRY_MS 15000UL
static const char* NVS_NAMESPACE = "conn";  // shared with wifi_manager.cpp
static const char* NVS_KEY_BLE_ON = "bleOn";  // pilot's Bluetooth on/off choice

std::atomic<bool> bleEnabled(false);

static SemaphoreHandle_t bleStateMutex = nullptr;
static SemaphoreHandle_t engineDataMutex = nullptr;
static SemaphoreHandle_t bleDeviceMutex = nullptr;
static SemaphoreHandle_t gpsDataMutex = nullptr;

static constexpr TickType_t kDeviceMutexTimeout = pdMS_TO_TICKS(20);

static BleScanResult scanResults[BLE_MAX_SCAN_RESULTS];
static uint8_t scanResultCount = 0;
static std::atomic<bool> scanWanted(false);  // true while a Pair screen is open
static std::atomic<uint8_t> scanRole(static_cast<uint8_t>(BleDeviceRole::Engine));

using NotifyHandler = void (*)(NimBLERemoteCharacteristic* pChar, uint8_t* pData,
                               size_t length, bool isNotify);
static void engineNotifyCallback(NimBLERemoteCharacteristic* pChar, uint8_t* pData,
                                 size_t length, bool isNotify);
static void gpsNotifyCallback(NimBLERemoteCharacteristic* pChar, uint8_t* pData,
                              size_t length, bool isNotify);

// =====================================================
// DEVICE SLOTS -- one per BleDeviceRole. rememberedName/Address are
// written only under bleDeviceMutex; `connected` and `generation` are
// atomics shared by the NimBLE host task, backgroundTask() and the menu.
// `generation` is bumped whenever a pending/in-flight connect for this
// slot must be abandoned (forget, re-pair, Bluetooth off).
// =====================================================
struct BleSlot {
  const char* logName;
  const char* nvsAddrKey;
  const char* nvsNameKey;
  NotifyHandler notify;
  char rememberedName[BLE_DEVICE_NAME_MAX_LEN] = "";
  char rememberedAddress[18] = "";
  std::atomic<bool> connected{false};
  std::atomic<uint32_t> generation{0U};
  NimBLEClient* client = nullptr;  // created once in loadBleSettings(), owned by NimBLE
};

// The engine slot keeps the original NVS keys, so a meter paired with
// older firmware is still remembered after the update.
static BleSlot slots[kBleRoleCount] = {
  {"engine meter", "bleAddr", "bleName", engineNotifyCallback},
  {"GPS", "bleGpsAddr", "bleGpsName", gpsNotifyCallback},
};

static BleSlot& slotFor(BleDeviceRole role) {
  uint8_t index = static_cast<uint8_t>(role);
  if (index >= kBleRoleCount) index = 0U;
  return slots[index];
}

static BleDeviceRole otherRole(BleDeviceRole role) {
  return role == BleDeviceRole::Engine ? BleDeviceRole::Gps : BleDeviceRole::Engine;
}

static bool slotHasRemembered(const BleSlot& slot) {
  return slot.rememberedAddress[0] != '\0' || slot.rememberedName[0] != '\0';
}

// A match against a remembered device is recorded here (NOT as a
// pointer into the scan's own device cache -- that cache gets cleared by
// onScanComplete() right after the burst ends, so anything we want to
// survive past the burst has to be copied out into plain fields while
// still inside onResult()). One pending connect at a time; the other
// slot is picked up by the next retry burst.
static std::atomic<bool> connectPending(false);
// Set by onScanComplete() once the scan that found the saved device has
// fully stopped. bleManagerLoop() then does the (blocking) connect on its
// own task -- never on the NimBLE host task, which would deadlock.
static std::atomic<bool> connectScanDone(false);
static char pendingConnectAddress[18] = "";
static uint8_t pendingConnectAddressType = 0;
static char pendingConnectName[BLE_DEVICE_NAME_MAX_LEN] = "";
static BleDeviceRole pendingConnectRole = BleDeviceRole::Engine;
static uint32_t pendingConnectGeneration = 0;
static std::atomic<bool> connectInProgress(false);

static constexpr size_t kEngineFifoCapacity = 256U;
static constexpr size_t kLegacyPacketCapacity = 10U;
static constexpr TickType_t kEngineDataMutexTimeout = pdMS_TO_TICKS(20);
static uint8_t engineNmeaFifo[kEngineFifoCapacity];
static size_t engineNmeaHead = 0U;
static size_t engineNmeaTail = 0U;
static size_t engineNmeaCount = 0U;
static uint8_t legacyEnginePacket[kLegacyPacketCapacity];
static size_t legacyEnginePacketLen = 0U;
static bool legacyEnginePacketIsNew = false;
static std::atomic<uint32_t> engineNotificationDrops(0U);
static EngineNmeaLineAssembler engineLineAssembler;
static EngineNmeaCounters engineNmeaCounters = {};

// BLE GPS: the line assembler runs on the NimBLE host task only (inside
// gpsNotifyCallback()); finished GGA/RMC lines go into this FIFO, which
// loop() drains via bleGpsTakeBytes(). ~150 bytes/s at 1 Hz, so 1 KB
// rides out several seconds of loop() stall.
static constexpr size_t kGpsFifoCapacity = 1024U;
static constexpr TickType_t kGpsDataMutexTimeout = pdMS_TO_TICKS(5);
static uint8_t gpsNmeaFifo[kGpsFifoCapacity];
static size_t gpsNmeaHead = 0U;
static size_t gpsNmeaTail = 0U;
static size_t gpsNmeaCount = 0U;
static EngineNmeaLineAssembler gpsLineAssembler;
static std::atomic<uint32_t> gpsNotificationDrops(0U);

static unsigned long lastReconnectAttempt = 0;

static void startScanBurst();
static void onScanComplete(const NimBLEScanResults& results, int reason);
static bool tryConnect(BleDeviceRole role, const NimBLEAddress& address, const char* name,
                       uint32_t generation);
static bool rememberDevice(BleSlot& slot, const char* address, const char* name,
                           uint32_t generation);
static void decodeEnginePacket(const uint8_t* buf, size_t len);
static void handleEngineNmeaLine(const char* line, size_t len, void* context);
static void printEngineDebug();

struct EngineDataBatch {
  uint8_t nmea[kEngineFifoCapacity];
  size_t nmeaLen;
  uint8_t legacy[kLegacyPacketCapacity];
  size_t legacyLen;
  bool legacyIsNew;
};

[[nodiscard]] static bool takeEngineData(EngineDataBatch& batch);

// =====================================================
// DECODED ENGINE TELEMETRY -- see ble_manager.h for field docs. Written
// only from bleManagerLoop() (main/UI core), so no separate mutex is
// needed; notification bytes are passed over the mutex-protected FIFO.
// =====================================================
#define ENGINE_DATA_TIMEOUT_MS 2000UL
#define ENGINE_PKT_HEADER 0xAE
#define ENGINE_PKT_LEN_LEGACY 9
#define ENGINE_PKT_LEN_WITH_BATTERY 10

volatile bool engineDataValid = false;
volatile float engineRpm = 0.0f;
volatile float engineEgtC = 0.0f;
volatile float engineChtC = 0.0f;
volatile uint8_t engineBatteryPercent = 0;
volatile bool engineBatteryPercentValid = false;
volatile uint32_t engineHoursX100 = 0;
volatile bool engineHoursValid = false;
volatile bool engineEgtFault = false;
volatile bool engineChtFault = false;

static unsigned long lastEngineDataMillis = 0;

// =====================================================
// SLOT QUERIES (any task)
// =====================================================
bool bleIsConnected(BleDeviceRole role) {
  return slotFor(role).connected.load();
}

bool bleHasRememberedDevice(BleDeviceRole role) {
  return slotHasRemembered(slotFor(role));
}

void bleRememberedLabel(BleDeviceRole role, char* out, size_t outSize) {
  if (out == nullptr || outSize == 0U) return;
  out[0] = '\0';
  if (bleDeviceMutex == nullptr ||
      xSemaphoreTake(bleDeviceMutex, kDeviceMutexTimeout) != pdTRUE) {
    return;
  }
  const BleSlot& slot = slotFor(role);
  const char* label = slot.rememberedName[0] != '\0' ? slot.rememberedName
                                                     : slot.rememberedAddress;
  snprintf(out, outSize, "%s", label);
  xSemaphoreGive(bleDeviceMutex);
}

bool bleIsRememberedAddress(BleDeviceRole role, const char* address) {
  if (address == nullptr || address[0] == '\0' || bleDeviceMutex == nullptr ||
      xSemaphoreTake(bleDeviceMutex, kDeviceMutexTimeout) != pdTRUE) {
    return false;
  }
  const BleSlot& slot = slotFor(role);
  const bool match = slot.rememberedAddress[0] != '\0' &&
                     strcasecmp(address, slot.rememberedAddress) == 0;
  xSemaphoreGive(bleDeviceMutex);
  return match;
}

// True if the advertised device is the one remembered in `slot` (by
// address, or by name when no address was saved / it changed).
static bool slotMatchesAdvert(const BleSlot& slot, const char* addr, const char* name) {
  if (bleDeviceMutex == nullptr ||
      xSemaphoreTake(bleDeviceMutex, pdMS_TO_TICKS(10)) != pdTRUE) {
    return false;  // try again on the next advertisement
  }
  const bool addressMatch = slot.rememberedAddress[0] != '\0' &&
                            strcasecmp(addr, slot.rememberedAddress) == 0;
  const bool nameMatch = !addressMatch && slot.rememberedName[0] != '\0' &&
                         name[0] != '\0' && strcmp(name, slot.rememberedName) == 0;
  xSemaphoreGive(bleDeviceMutex);
  return addressMatch || nameMatch;
}

// =====================================================
// SCAN CALLBACKS: runs on the BLE stack's own task. NimBLEScanCallbacks::
// onResult() fires once per device per scan result, AFTER scan-response
// data (if the device sends any -- which is where a lot of peripherals,
// especially small nRF52 boards, put their name to leave room for a
// service UUID in the primary advertising packet) has been merged in.
// That merge is exactly the step the classic Bluedroid-based BLE library
// has a long-standing open bug against, which is why this port is here.
// =====================================================
static void recordScanResult(const char* addr, const char* name, uint8_t addrType, int rssi) {
  if (bleStateMutex == nullptr || xSemaphoreTake(bleStateMutex, pdMS_TO_TICKS(50)) != pdTRUE) {
    return;
  }
  int slot = -1;
  for (uint8_t i = 0; i < scanResultCount; i++) {
    if (strcasecmp(addr, scanResults[i].address) == 0) {
      slot = i;
      break;
    }
  }
  if (slot < 0 && scanResultCount < BLE_MAX_SCAN_RESULTS) {
    slot = scanResultCount++;
  }
  if (slot >= 0) {
    snprintf(scanResults[slot].address, sizeof(scanResults[slot].address), "%s", addr);
    scanResults[slot].addressType = addrType;
    // Only replace the stored name if this result actually contains one --
    // kept as a defensive no-op belt-and-braces even though NimBLE's
    // onResult() should already have the merged/complete name whenever
    // the device sent one at all.
    if (name[0] != '\0') {
      snprintf(scanResults[slot].name, sizeof(scanResults[slot].name), "%s", name);
    }
    scanResults[slot].rssi = rssi;
  }
  xSemaphoreGive(bleStateMutex);
}

// Auto-reconnect match -- only while no Pair screen is open (the pilot is
// choosing a device; a background connect would stall that list) and no
// other connect is pending. Copies everything needed out to plain fields
// now: the scan's own device cache doesn't survive past onScanComplete().
static void checkReconnectMatch(const char* addr, const char* name, uint8_t addrType) {
  if (scanWanted.load() || connectPending.load()) return;
  for (uint8_t i = 0U; i < kBleRoleCount; ++i) {
    const BleDeviceRole role = static_cast<BleDeviceRole>(i);
    BleSlot& slot = slotFor(role);
    if (slot.connected.load() || !slotHasRemembered(slot)) continue;
    if (!slotMatchesAdvert(slot, addr, name)) continue;

    snprintf(pendingConnectAddress, sizeof(pendingConnectAddress), "%s", addr);
    pendingConnectAddressType = addrType;
    snprintf(pendingConnectName, sizeof(pendingConnectName), "%s", name);
    pendingConnectRole = role;
    pendingConnectGeneration = slot.generation.load();
    connectPending.store(true);
    Serial.printf("[BLE] Found saved %s: %s (%s)\n", slot.logName,
                  name[0] != '\0' ? name : "unnamed", addr);
    NimBLEDevice::getScan()->stop();  // onScanComplete() does the actual connect once this settles
    return;
  }
}

class VarioScanCallbacks : public NimBLEScanCallbacks {
  // NimBLE-Arduino 2.x reports "scan finished" ONLY through this callback.
  void onScanEnd(const NimBLEScanResults& results, int reason) override {
    onScanComplete(results, reason);
  }

  void onResult(const NimBLEAdvertisedDevice* advertisedDevice) override {
    char addr[18];
    char name[BLE_DEVICE_NAME_MAX_LEN] = "";
    snprintf(addr, sizeof(addr), "%s", advertisedDevice->getAddress().toString().c_str());
    if (advertisedDevice->haveName()) {
      snprintf(name, sizeof(name), "%s", advertisedDevice->getName().c_str());
    }
    const int rssi = advertisedDevice->getRSSI();
    const uint8_t addrType = advertisedDevice->getAddress().getType();

    recordScanResult(addr, name, addrType, rssi);
    checkReconnectMatch(addr, name, addrType);
  }
};
static VarioScanCallbacks scanCallbacks;

// =====================================================
// NOTIFY CALLBACKS: run on the BLE stack task and only copy bytes into
// fixed FIFOs under a bounded mutex wait.
// =====================================================
static void engineNotifyCallback(NimBLERemoteCharacteristic* pChar, uint8_t* pData, size_t length, bool isNotify) {
  (void)pChar;
  (void)isNotify;
  if (engineDataMutex == nullptr || pData == nullptr || length == 0U) {
    engineNotificationDrops.fetch_add(1U);
    return;
  }
  if (xSemaphoreTake(engineDataMutex, kEngineDataMutexTimeout) != pdTRUE) {
    engineNotificationDrops.fetch_add(1U);
    return;
  }

  // TRANSITIONAL: remove once all engine meters run the NMEA firmware
  if ((length == ENGINE_PKT_LEN_LEGACY || length == ENGINE_PKT_LEN_WITH_BATTERY) &&
      pData[0] == ENGINE_PKT_HEADER) {
    memcpy(legacyEnginePacket, pData, length);
    legacyEnginePacketLen = length;
    legacyEnginePacketIsNew = true;
  } else if (length <= kEngineFifoCapacity - engineNmeaCount) {
    for (size_t i = 0U; i < length; ++i) {
      engineNmeaFifo[engineNmeaTail] = pData[i];
      engineNmeaTail = (engineNmeaTail + 1U) % kEngineFifoCapacity;
    }
    engineNmeaCount += length;
  } else {
    engineNotificationDrops.fetch_add(1U);
  }

  if (xSemaphoreGive(engineDataMutex) != pdTRUE) {
    engineNotificationDrops.fetch_add(1U);
  }
}

static void pushGpsByte(uint8_t byte) {
  gpsNmeaFifo[gpsNmeaTail] = byte;
  gpsNmeaTail = (gpsNmeaTail + 1U) % kGpsFifoCapacity;
  ++gpsNmeaCount;
}

// Line handler for gpsLineAssembler: queues whole GGA/RMC lines only, so a
// full FIFO or a missed mutex drops a complete sentence, never half of one.
static void forwardGpsLine(const char* line, size_t len, void* context) {
  (void)context;
  if (!isForwardedBleGpsSentence(line, len)) return;
  if (gpsDataMutex == nullptr ||
      xSemaphoreTake(gpsDataMutex, kGpsDataMutexTimeout) != pdTRUE) {
    gpsNotificationDrops.fetch_add(1U);
    return;
  }
  const size_t needed = len + 2U;  // + CR LF for TinyGPSPlus
  if (needed <= kGpsFifoCapacity - gpsNmeaCount) {
    for (size_t i = 0U; i < len; ++i) {
      pushGpsByte(static_cast<uint8_t>(line[i]));
    }
    pushGpsByte('\r');
    pushGpsByte('\n');
  } else {
    gpsNotificationDrops.fetch_add(1U);
  }
  if (xSemaphoreGive(gpsDataMutex) != pdTRUE) {
    gpsNotificationDrops.fetch_add(1U);
  }
}

static void gpsNotifyCallback(NimBLERemoteCharacteristic* pChar, uint8_t* pData, size_t length, bool isNotify) {
  (void)pChar;
  (void)isNotify;
  if (pData == nullptr || length == 0U) return;
  gpsLineAssembler.feed(pData, length, forwardGpsLine, nullptr);
}

size_t bleGpsTakeBytes(uint8_t* out, size_t capacity) {
  if (out == nullptr || capacity == 0U || gpsDataMutex == nullptr ||
      xSemaphoreTake(gpsDataMutex, kGpsDataMutexTimeout) != pdTRUE) {
    return 0U;
  }
  const size_t count = gpsNmeaCount < capacity ? gpsNmeaCount : capacity;
  for (size_t i = 0U; i < count; ++i) {
    out[i] = gpsNmeaFifo[gpsNmeaHead];
    gpsNmeaHead = (gpsNmeaHead + 1U) % kGpsFifoCapacity;
  }
  gpsNmeaCount -= count;
  if (xSemaphoreGive(gpsDataMutex) != pdTRUE) {
    gpsNotificationDrops.fetch_add(1U);
  }
  return count;
}

// =====================================================
// CLIENT CALLBACK: one per slot, keeps that slot's `connected` honest, so
// a drop gets picked up by bleManagerLoop()'s reconnect timer instead of
// the menu silently still claiming to be connected.
// =====================================================
class VarioClientCallbacks : public NimBLEClientCallbacks {
 public:
  explicit VarioClientCallbacks(BleDeviceRole role) : role_(role) {}
  void onConnect(NimBLEClient* client) override { (void)client; }
  void onDisconnect(NimBLEClient* client, int reason) override {
    (void)client;
    BleSlot& slot = slotFor(role_);
    Serial.printf("[BLE] %s disconnected, reason=%d\n", slot.logName, reason);
    slot.connected = false;
  }

 private:
  BleDeviceRole role_;
};
static VarioClientCallbacks clientCallbacks[kBleRoleCount] = {
  VarioClientCallbacks(BleDeviceRole::Engine),
  VarioClientCallbacks(BleDeviceRole::Gps),
};

// =====================================================
// SETUP / PERSISTENCE
// =====================================================
static void readNvsString(Preferences& prefs, const char* key, char* out, size_t outSize) {
  out[0] = '\0';
  if (prefs.isKey(key) && prefs.getString(key, out, outSize) == 0U) {
    out[0] = '\0';  // stored value unreadable or too long -- treat as not saved
  }
  out[outSize - 1U] = '\0';
}

static void createSlotClients() {
  for (uint8_t i = 0U; i < kBleRoleCount; ++i) {
    BleSlot& slot = slots[i];
    slot.client = NimBLEDevice::createClient();
    if (slot.client == nullptr) {
      Serial.printf("[BLE] Failed to create BLE client for %s\n", slot.logName);
      continue;
    }
    slot.client->setClientCallbacks(&clientCallbacks[i], /*deleteOnDisconnect=*/false);
    slot.client->setConnectTimeout(5000);
  }
}

void loadBleSettings() {
  if (bleStateMutex == nullptr) bleStateMutex = xSemaphoreCreateMutex();
  if (engineDataMutex == nullptr) engineDataMutex = xSemaphoreCreateMutex();
  if (bleDeviceMutex == nullptr) bleDeviceMutex = xSemaphoreCreateMutex();
  if (gpsDataMutex == nullptr) gpsDataMutex = xSemaphoreCreateMutex();

  Preferences prefs;
  const bool prefsOpen = prefs.begin(NVS_NAMESPACE, /*readOnly=*/true);
  bool bleOnSaved = false;
  bool bleOnValue = false;
  if (prefsOpen) {
    for (BleSlot& slot : slots) {
      readNvsString(prefs, slot.nvsAddrKey, slot.rememberedAddress, sizeof(slot.rememberedAddress));
      readNvsString(prefs, slot.nvsNameKey, slot.rememberedName, sizeof(slot.rememberedName));
    }
    // Pilot's saved on/off choice. If it has never been saved (older firmware),
    // fall back to the old behaviour: on only when a device is remembered.
    bleOnSaved = prefs.isKey(NVS_KEY_BLE_ON);
    bleOnValue = prefs.getBool(NVS_KEY_BLE_ON, false);
    prefs.end();
  }

  NimBLEDevice::init("ParaVario");
  if (!NimBLEDevice::setMTU(247U)) {
    Serial.println("[BLE] Could not set preferred MTU to 247");
  }
  createSlotClients();

  bool haveRemembered = false;
  for (const BleSlot& slot : slots) {
    haveRemembered = haveRemembered || slotHasRemembered(slot);
  }
  const bool startEnabled = bleOnSaved ? bleOnValue : haveRemembered;
  if (startEnabled) {
    Serial.println("[BLE] Bluetooth was left on -- starting it to look for remembered devices");
    bleSetEnabled(true, /*persist=*/false);  // already what's saved (or legacy default)
  } else if (haveRemembered) {
    Serial.println("[BLE] Bluetooth was left off -- not auto-connecting");
  }
}

// =====================================================
// SCANNING
// =====================================================
static void startScanBurst() {
  if (!bleEnabled) return;

  NimBLEScan* pScan = NimBLEDevice::getScan();
  const bool dense = scanWanted.load();
  pScan->setScanCallbacks(&scanCallbacks, dense);
  pScan->setActiveScan(true);
  pScan->setInterval(dense ? 100 : 160);
  pScan->setWindow(dense ? 99 : 40);
  pScan->start(BLE_SCAN_WINDOW_S * 1000, /*isContinue=*/false, /*restart=*/true);  // ms; completion arrives via onScanEnd()
}

static bool anySlotNeedsReconnect() {
  for (const BleSlot& slot : slots) {
    if (slotHasRemembered(slot) && !slot.connected.load()) return true;
  }
  return false;
}

static void onScanComplete(const NimBLEScanResults& results, int reason) {
  (void)results;
  (void)reason;
  NimBLEDevice::getScan()->clearResults();  // free the stack's own cache -- we keep our own list in scanResults[]

  if (connectPending.load()) {
    connectScanDone.store(true);  // bleManagerLoop() performs the connect
    return;  // don't immediately restart scanning right after a match
  }

  if (scanWanted) {
    startScanBurst();  // keep the Pair screen's list refreshing
  } else if (bleEnabled && anySlotNeedsReconnect()) {
    Serial.println("[BLE] Saved device not found in this scan; will retry");
  }
}

void bleStartScan(BleDeviceRole role) {
  scanRole.store(static_cast<uint8_t>(role));  // even when off: the Pair screen title reads it
  if (!bleEnabled) return;

  if (bleStateMutex != nullptr && xSemaphoreTake(bleStateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    scanResultCount = 0;  // fresh list each time a Pair screen is opened
    xSemaphoreGive(bleStateMutex);
  }

  scanWanted = true;
  startScanBurst();
}

void bleStopScan() {
  scanWanted = false;
  NimBLEDevice::getScan()->stop();
}

BleDeviceRole bleScanRole() {
  return scanRole.load() == static_cast<uint8_t>(BleDeviceRole::Gps) ? BleDeviceRole::Gps
                                                                      : BleDeviceRole::Engine;
}

uint8_t bleScanResultCount() {
  uint8_t n = 0;
  if (bleStateMutex != nullptr && xSemaphoreTake(bleStateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    n = scanResultCount;
    xSemaphoreGive(bleStateMutex);
  }
  return n;
}

BleScanResult bleScanResultAt(uint8_t index) {
  BleScanResult r = {};
  if (bleStateMutex != nullptr && xSemaphoreTake(bleStateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    if (index < scanResultCount) r = scanResults[index];
    xSemaphoreGive(bleStateMutex);
  }
  return r;
}

// =====================================================
// CONNECTING
// =====================================================
static bool connectionStillWanted(const BleSlot& slot, uint32_t generation) {
  return bleEnabled && generation == slot.generation.load();
}

static bool rememberDevice(BleSlot& slot, const char* address, const char* name, uint32_t generation) {
  if (bleDeviceMutex == nullptr ||
      xSemaphoreTake(bleDeviceMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
    Serial.println("[BLE] Could not lock saved-device settings");
    return false;
  }

  if (!connectionStillWanted(slot, generation)) {
    xSemaphoreGive(bleDeviceMutex);
    return false;
  }

  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, /*readOnly=*/false)) {
    xSemaphoreGive(bleDeviceMutex);
    Serial.println("[BLE] Could not open saved-device settings");
    return false;
  }
  size_t addressBytes = prefs.putString(slot.nvsAddrKey, address);
  size_t nameBytes = 0;
  if (name[0] != '\0') {
    nameBytes = prefs.putString(slot.nvsNameKey, name);
  }
  if (addressBytes == 0 || name[0] == '\0' || nameBytes == 0) {
    prefs.remove(slot.nvsNameKey);
  }
  prefs.end();
  if (addressBytes == 0) {
    xSemaphoreGive(bleDeviceMutex);
    Serial.printf("[BLE] Could not save %s address\n", slot.logName);
    return false;
  }

  snprintf(slot.rememberedAddress, sizeof(slot.rememberedAddress), "%s", address);
  snprintf(slot.rememberedName, sizeof(slot.rememberedName), "%s", nameBytes > 0 ? name : "");
  xSemaphoreGive(bleDeviceMutex);
  if (name[0] != '\0' && nameBytes == 0) {
    Serial.printf("[BLE] Saved %s address, but could not save its name\n", slot.logName);
  }
  return true;
}

// Disconnects `slot` after a failed/abandoned connect step. Always false.
static bool abandonConnect(BleSlot& slot, const char* why) {
  Serial.printf("[BLE] %s: %s\n", slot.logName, why);
  if (slot.client != nullptr && slot.client->isConnected()) {
    slot.client->disconnect();
  }
  return false;
}

// Connects slot.client and subscribes to the NUS TX characteristic with
// the slot's notify handler. Disconnects again on any failure.
static bool connectAndSubscribe(BleSlot& slot, const NimBLEAddress& address, uint32_t generation) {
  // NimBLEAddress carries the public/random type discovered during
  // scanning, so this connect uses the correct type instead of silently
  // assuming public like the classic library's BLEAddress did.
  if (!slot.client->connect(address)) {
    Serial.printf("[BLE] %s: connect failed\n", slot.logName);
    return false;
  }
  if (!connectionStillWanted(slot, generation)) {
    return abandonConnect(slot, "connection cancelled while connecting");
  }

  NimBLERemoteService* pService = slot.client->getService(NUS_SERVICE_UUID);
  if (pService == nullptr) {
    return abandonConnect(slot, "connected, but the Nordic UART Service wasn't found -- "
                                "this device doesn't send NMEA over NUS");
  }
  if (!connectionStillWanted(slot, generation)) {
    return abandonConnect(slot, "connection cancelled during service discovery");
  }

  NimBLERemoteCharacteristic* pChar = pService->getCharacteristic(NUS_CHAR_TX_UUID);
  if (pChar == nullptr || !pChar->canNotify()) {
    return abandonConnect(slot, "NUS TX characteristic missing or doesn't support notify");
  }
  if (!pChar->subscribe(true, slot.notify)) {
    return abandonConnect(slot, "failed to subscribe to notifications");
  }
  if (!connectionStillWanted(slot, generation)) {
    return abandonConnect(slot, "connection cancelled during notification setup");
  }
  return true;
}

// Returns true if the connection AND the NUS TX subscription both succeeded.
static bool tryConnect(BleDeviceRole role, const NimBLEAddress& address, const char* name,
                       uint32_t generation) {
  bool expected = false;
  if (!connectInProgress.compare_exchange_strong(expected, true)) {
    Serial.println("[BLE] Connection attempt already in progress");
    return false;
  }

  struct ConnectAttemptGuard {
    ~ConnectAttemptGuard() { connectInProgress.store(false); }
  } connectAttemptGuard;

  BleSlot& slot = slotFor(role);
  if (!connectionStillWanted(slot, generation)) {
    Serial.printf("[BLE] %s: connection attempt cancelled before connecting\n", slot.logName);
    return false;
  }
  if (slot.client == nullptr) {
    Serial.printf("[BLE] %s: no BLE client available\n", slot.logName);
    return false;
  }
  if (slot.client->isConnected()) {
    slot.client->disconnect();
  }
  slot.connected = false;

  Serial.printf("[BLE] Connecting %s to %s (%s, type=%d)...\n", slot.logName, name,
                address.toString().c_str(), address.getType());
  if (!connectAndSubscribe(slot, address, generation)) {
    return false;
  }

  if (!rememberDevice(slot, address.toString().c_str(), name, generation)) {
    return abandonConnect(slot, "connected, but could not save device settings");
  }
  if (!connectionStillWanted(slot, generation)) {
    return abandonConnect(slot, "connection cancelled while saving device settings");
  }
  slot.connected = true;
  Serial.printf("[BLE] %s connected and subscribed, MTU %u\n", slot.logName,
                static_cast<unsigned>(slot.client->getMTU()));
  return true;
}

bool bleConnectToScanResult(uint8_t index) {
  BleScanResult r = bleScanResultAt(index);
  if (r.address[0] == '\0') return false;

  const BleDeviceRole role = bleScanRole();
  // One physical device can only fill one slot: re-pairing it in the
  // other slot moves it (and drops that slot's connection to it).
  if (bleIsRememberedAddress(otherRole(role), r.address)) {
    Serial.printf("[BLE] %s was saved as the %s; moving it\n", r.address,
                  slotFor(otherRole(role)).logName);
    bleForgetDevice(otherRole(role));
  }

  BleSlot& slot = slotFor(role);
  const uint32_t generation = slot.generation.fetch_add(1) + 1;
  connectPending.store(false);
  connectScanDone.store(false);
  bleStopScan();
  return tryConnect(role, NimBLEAddress(std::string(r.address), r.addressType), r.name,
                    generation);
}

static void disconnectSlot(BleSlot& slot) {
  slot.generation.fetch_add(1);
  if (slot.client != nullptr && slot.client->isConnected()) {
    slot.client->disconnect();
  }
  slot.connected = false;
}

void bleForgetDevice(BleDeviceRole role) {
  BleSlot& slot = slotFor(role);
  connectPending.store(false);
  connectScanDone.store(false);
  bleStopScan();
  disconnectSlot(slot);

  if (bleDeviceMutex == nullptr ||
      xSemaphoreTake(bleDeviceMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
    Serial.println("[BLE] Could not lock saved-device settings to forget device");
    return;
  }
  slot.rememberedAddress[0] = '\0';
  slot.rememberedName[0] = '\0';
  Preferences prefs;
  if (prefs.begin(NVS_NAMESPACE, /*readOnly=*/false)) {
    prefs.remove(slot.nvsAddrKey);
    prefs.remove(slot.nvsNameKey);
    prefs.end();
  } else {
    Serial.println("[BLE] Could not open saved-device settings to forget device");
  }
  xSemaphoreGive(bleDeviceMutex);
}

// =====================================================
// ON / OFF + BACKGROUND RECONNECT
// =====================================================
void bleSetEnabled(bool enabled, bool persist) {
  bleEnabled = enabled;

  if (persist) {
    Preferences prefs;
    if (prefs.begin(NVS_NAMESPACE, /*readOnly=*/false)) {
      if (prefs.putBool(NVS_KEY_BLE_ON, enabled) == 0U) {
        Serial.println("[BLE] Could not save Bluetooth on/off setting");
      }
      prefs.end();
    } else {
      Serial.println("[BLE] Could not open settings to save Bluetooth on/off");
    }
  }

  if (!enabled) {
    connectPending.store(false);
    connectScanDone.store(false);
    bleStopScan();
    for (BleSlot& slot : slots) {
      disconnectSlot(slot);
    }
  } else {
    // Kick off a scan burst right away, so an auto-reconnect (or the
    // pilot opening a Pair screen right after turning this on) doesn't
    // have to wait for the next bleManagerLoop() tick.
    startScanBurst();
  }
}

static void processEngineData() {
  EngineDataBatch batch = {};
  if (takeEngineData(batch)) {
    if (batch.legacyIsNew) decodeEnginePacket(batch.legacy, batch.legacyLen);
    if (batch.nmeaLen > 0U) {
      engineLineAssembler.feed(batch.nmea, batch.nmeaLen, handleEngineNmeaLine, nullptr);
    }
    if (batch.legacyIsNew || batch.nmeaLen > 0U) printEngineDebug();
  }
  if (engineDataValid && millis() - lastEngineDataMillis > ENGINE_DATA_TIMEOUT_MS) {
    engineDataValid = false;  // engine meter went quiet -- out of range, off, or disconnected
    engineBatteryPercentValid = false;
    engineHoursValid = false;
  }
}

// Runs the connect a scan match queued up, once that scan has stopped.
static void runPendingConnect() {
  connectScanDone.store(false);
  connectPending.store(false);
  lastReconnectAttempt = millis();
  BleSlot& slot = slotFor(pendingConnectRole);
  if (!bleEnabled || slot.connected.load() || !slotHasRemembered(slot) ||
      pendingConnectGeneration != slot.generation.load()) {
    Serial.printf("[BLE] Pending %s reconnect cancelled\n", slot.logName);
    return;
  }
  const NimBLEAddress addr(std::string(pendingConnectAddress), pendingConnectAddressType);
  if (!tryConnect(pendingConnectRole, addr, pendingConnectName, pendingConnectGeneration)) {
    Serial.printf("[BLE] %s reconnect failed; will retry\n", slot.logName);
  }
}

void bleManagerLoop() {
  processEngineData();

  if (connectPending.load() && connectScanDone.load()) {
    runPendingConnect();
    return;
  }

  if (!bleEnabled || connectPending.load() || scanWanted.load()) return;
  if (!anySlotNeedsReconnect()) return;

  unsigned long now = millis();
  if (now - lastReconnectAttempt < BLE_RECONNECT_RETRY_MS) return;

  lastReconnectAttempt = now;
  startScanBurst();  // checkReconnectMatch() queues the actual connect on a match
}

// =====================================================
// TRANSITIONAL LEGACY PACKET DECODE -- supports old meter firmware only.
// New meter firmware uses the NMEA parser in EngineNmea.cpp.
// =====================================================
static void decodeEnginePacket(const uint8_t* buf, size_t len) {
  if ((len != ENGINE_PKT_LEN_LEGACY && len != ENGINE_PKT_LEN_WITH_BATTERY) ||
      buf == nullptr || buf[0] != ENGINE_PKT_HEADER) {
    return;
  }

  uint8_t chk = 0;
  for (size_t i = 0; i < len - 1; i++) chk ^= buf[i];
  if (chk != buf[len - 1]) {
    return;
  }

  uint16_t rpmRaw = (uint16_t)buf[1] | ((uint16_t)buf[2] << 8);
  int16_t egtRaw = (int16_t)((uint16_t)buf[3] | ((uint16_t)buf[4] << 8));
  int16_t chtRaw = (int16_t)((uint16_t)buf[5] | ((uint16_t)buf[6] << 8));
  uint8_t flags = buf[7];

  engineRpm = (float)rpmRaw;
  engineEgtC = egtRaw / 10.0f;
  engineChtC = chtRaw / 10.0f;
  engineBatteryPercentValid =
      len == ENGINE_PKT_LEN_WITH_BATTERY && buf[8] <= 100;
  if (engineBatteryPercentValid) {
    engineBatteryPercent = buf[8];
  }
  engineEgtFault = (flags & 0x01) != 0;
  engineChtFault = (flags & 0x02) != 0;
  engineDataValid = true;
  lastEngineDataMillis = millis();
}

[[nodiscard]] static bool takeEngineData(EngineDataBatch& batch) {
  if (engineDataMutex == nullptr ||
      xSemaphoreTake(engineDataMutex, kEngineDataMutexTimeout) != pdTRUE) {
    return false;
  }

  batch.nmeaLen = engineNmeaCount;
  for (size_t i = 0U; i < batch.nmeaLen; ++i) {
    batch.nmea[i] = engineNmeaFifo[engineNmeaHead];
    engineNmeaHead = (engineNmeaHead + 1U) % kEngineFifoCapacity;
  }
  engineNmeaCount = 0U;
  engineNmeaTail = engineNmeaHead;
  batch.legacyLen = legacyEnginePacketLen;
  batch.legacyIsNew = legacyEnginePacketIsNew;
  if (legacyEnginePacketIsNew) {
    memcpy(batch.legacy, legacyEnginePacket, legacyEnginePacketLen);
  }
  legacyEnginePacketLen = 0U;
  legacyEnginePacketIsNew = false;

  if (xSemaphoreGive(engineDataMutex) != pdTRUE) {
    engineNotificationDrops.fetch_add(1U);
    return false;
  }
  return true;
}

static void handleEngineNmeaLine(const char* line, size_t len, void* context) {
  (void)context;
  EngineReading reading = {};
  if (!parseEngineSentence(line, len, reading, engineNmeaCounters)) return;

  if (reading.rpmUpdated) engineRpm = reading.rpm;
  if (reading.egtUpdated) {
    engineEgtC = reading.egtC;
    engineEgtFault = reading.egtFault;
  }
  if (reading.chtUpdated) {
    engineChtC = reading.chtC;
    engineChtFault = reading.chtFault;
  }
  if (reading.batteryUpdated) {
    engineBatteryPercent = reading.batteryPercent;
    engineBatteryPercentValid = true;
  }
  if (reading.hoursUpdated) {
    engineHoursX100 = reading.hoursX100;
    engineHoursValid = true;
  }
  if (reading.rpmUpdated || reading.egtUpdated || reading.chtUpdated) {
    engineDataValid = true;
    lastEngineDataMillis = millis();
  }
}

static void printEngineDebug() {
  static unsigned long lastDebugMillis = 0U;
  const unsigned long now = millis();
  if (now - lastDebugMillis < 1000UL) return;
  lastDebugMillis = now;
  const uint32_t rejected = engineNmeaCounters.checksumRejected +
                            engineNmeaCounters.malformedRejected +
                            engineLineAssembler.overflowCount() +
                            engineNotificationDrops.load();
  char hoursBuf[16];
  if (engineHoursValid) {
    formatEngineHours(engineHoursX100, hoursBuf, sizeof(hoursBuf));
  } else {
    snprintf(hoursBuf, sizeof(hoursBuf), "--");
  }
  Serial.printf("[ENG] rpm=%.1f cht=%.1f egt=%.1f faults=%d/%d battery=%u%% hours=%s valid=%d reject=%lu\n",
                engineRpm, engineChtC, engineEgtC, engineChtFault ? 1 : 0,
                engineEgtFault ? 1 : 0, static_cast<unsigned>(engineBatteryPercent),
                hoursBuf, engineDataValid ? 1 : 0,
                static_cast<unsigned long>(rejected));
}
