#ifndef BLE_MANAGER_H
#define BLE_MANAGER_H

#include <Arduino.h>
#include <atomic>

// =====================================================
// BLUETOOTH (BLE CENTRAL) MANAGER -- NimBLE-Arduino port
//
// This board (ESP32-S3) only has a Bluetooth LOW ENERGY radio -- there is
// no Classic Bluetooth (BR/EDR) on the S3. That means this can scan for
// and connect to other BLE peripherals (a BLE engine meter, a BLE GPS),
// but it can never see or pair with phones/headsets/GPS mice etc. using
// Classic BT profiles the way a phone's Bluetooth settings screen does.
//
// PROTOCOL: both supported device kinds advertise the Nordic UART Service
// (NUS) and notify ASCII NMEA on its TX characteristic:
//   - the nRF52840 engine meter sends EMS, PEMBAT and PEMHRS sentences.
//     Notifications are reassembled into CRLF/LF-delimited lines before
//     validation and decoded updates are exposed below.
//   - a BLE GPS (Stodeus UltraBip) sends GGA/RMC at 1 Hz once it has a
//     fix, plus $LK8EX1/$LXWP0 vario sentences that are dropped here.
//     It switches its Bluetooth off if nothing connects within 5 minutes
//     of power-on, so turn the vario on first.
//
// This file requires the "NimBLE-Arduino" library (h2zero) instead of the
// arduino-esp32 core's bundled classic BLE library -- install it via
// Library Manager. NimBLE fixes two problems the classic library has:
// it reliably merges scan-response data (device names) into the scan
// result, and its NimBLEAddress type carries the public/random address
// type discovered during scanning through to connect(), instead of
// silently assuming "public" the way the classic BLEAddress does.
// =====================================================

#define BLE_MAX_SCAN_RESULTS 12
#define BLE_DEVICE_NAME_MAX_LEN 32

struct BleScanResult {
  char name[BLE_DEVICE_NAME_MAX_LEN];  // "" if the device didn't advertise a name
  char address[18];                    // "AA:BB:CC:DD:EE:FF\0"
  uint8_t addressType;                 // 0 = public, 1 = random (NimBLEAddress::getType())
  int rssi;
};

// Each paired device sits in its own slot, chosen by the pilot when
// pairing (Connections > Bluetooth > Pair Engine Meter / Pair GPS). Both
// slots can be connected at the same time; each has its own remembered
// device (persisted to flash), connection state and auto-reconnect.
//   Engine -- nRF52840 engine meter, NMEA EMS/PEMBAT/PEMHRS over NUS
//   Gps    -- BLE GPS such as the Stodeus UltraBip, NMEA GGA/RMC over NUS
enum class BleDeviceRole : uint8_t { Engine = 0, Gps = 1 };
constexpr uint8_t kBleRoleCount = 2U;

// Whether the pilot has turned Bluetooth on from the menu. The on/off choice
// is saved to flash and restored at boot (see loadBleSettings()). If it has
// never been saved, it starts on only when a device was remembered, so the
// vario can go looking for it.
extern std::atomic<bool> bleEnabled;

// True while the device in `role`'s slot is connected and subscribed.
[[nodiscard]] bool bleIsConnected(BleDeviceRole role);

// True if `role`'s slot has a remembered device it auto-reconnects to.
[[nodiscard]] bool bleHasRememberedDevice(BleDeviceRole role);

// Copies the remembered device's name (or its address if it advertised no
// name) for `role` into out; "" if none is remembered.
void bleRememberedLabel(BleDeviceRole role, char* out, size_t outSize);

// True if `address` is the device remembered in `role`'s slot.
[[nodiscard]] bool bleIsRememberedAddress(BleDeviceRole role, const char* address);

// Call once from setup(), after Serial is up. Reads both slots' remembered
// devices back from flash and initializes the BLE stack; if a device was
// remembered, turns Bluetooth on and starts looking for it.
void loadBleSettings();

// Call every backgroundTask() tick (cheap no-op when Bluetooth is off) --
// decodes engine data and drives the auto-reconnect retry timer.
void bleManagerLoop();

// Turns the BLE radio on/off. Called from Connections > Bluetooth's
// on/off toggle. Turning off disconnects both slots and stops any scan.
// persist=true (default) saves the choice to flash so it survives a restart.
void bleSetEnabled(bool enabled, bool persist = true);

// Starts (or keeps alive) a continuous scan, refreshing
// bleScanResultCount()/bleScanResultAt() live as advertisements come in
// -- call when a Pair screen opens. `role` is the slot a device picked
// from this scan goes into. No-op if Bluetooth is off.
void bleStartScan(BleDeviceRole role);

// Stops scanning -- call when leaving the Pair screen (no point burning
// radio time once the pilot isn't looking at the list).
void bleStopScan();

// The slot the current/last scan pairs into (see bleStartScan()).
[[nodiscard]] BleDeviceRole bleScanRole();

// Read-only view of the current scan results for the menu to render.
// Mutex-protected internally against the scan callback's own task, so
// it's safe to call from the menu's draw code.
uint8_t bleScanResultCount();
BleScanResult bleScanResultAt(uint8_t index);

// Connects to whichever device is at `index` in the current scan results
// and remembers it (persisted to flash) in the bleScanRole() slot, so
// future boots auto-reconnect to it. If that device was remembered in the
// other slot, it is moved. Returns true if the connection (and NUS
// characteristic subscription) actually succeeded.
bool bleConnectToScanResult(uint8_t index);

// Disconnects (if connected) and forgets `role`'s remembered device --
// future boots won't try to auto-reconnect it until a new one is paired.
void bleForgetDevice(BleDeviceRole role);

// Moves up to `capacity` bytes of BLE GPS NMEA (GGA/RMC lines only, CRLF
// terminated) into `out` and returns how many. Call from loop() (Core 1),
// which feeds them into TinyGPSPlus -- see Gps.h.
[[nodiscard]] size_t bleGpsTakeBytes(uint8_t* out, size_t capacity);

// =====================================================
// DECODED ENGINE TELEMETRY
//
// bleManagerLoop() validates NMEA EMS, PEMBAT and PEMHRS sentences and updates
// these values. Pages/menus should read these fields rather than consume
// the NUS notification stream directly.
//
// engineDataValid is automatically cleared ~2s after the last valid EMS
// sentence (engine meter out of range, powered off, or disconnected) so a
// stale reading doesn't sit on screen looking current -- always check it
// before displaying engineRpm/engineEgtC/engineChtC.
// =====================================================
extern volatile bool engineDataValid;
extern volatile float engineRpm;     // RPM
extern volatile float engineEgtC;    // Exhaust gas temp, deg C
extern volatile float engineChtC;    // Cylinder head temp, deg C
extern volatile uint8_t engineBatteryPercent;  // 0-100 from PEMBAT sentences
extern volatile bool engineBatteryPercentValid;
extern volatile uint32_t engineHoursX100;   // engine hours x100 from PEMHRS sentences
extern volatile bool engineHoursValid;      // false until the first PEMHRS arrives; cleared when the meter goes quiet
extern volatile bool engineEgtFault; // true if the EGT thermocouple amp reported a fault (open/short circuit)
extern volatile bool engineChtFault; // same, for the CHT channel

#endif  // BLE_MANAGER_H
