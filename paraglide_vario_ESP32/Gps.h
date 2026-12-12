#pragma once
// Gps -- the shared TinyGPSPlus object. UART init and the decode loop stay
// inline in setup()/loop().
#include <Arduino.h>
#include <TinyGPS++.h>
#include "settings.h"

// =====================================================
// GPS LC76G
// =====================================================
#define GPS_RX_PIN 44
#define GPS_TX_PIN 43
#define GPS_BAUD 115200

// The position every page, the IGC recorder, FANET etc. read. Fed from
// whichever source selectGpsSource() picks (see loop()).
extern TinyGPSPlus gps;

// =====================================================
// EXTERNAL BLE GPS (e.g. Stodeus UltraBip)
//
// A BLE GPS paired in the GPS slot (Connections > Bluetooth) sends NMEA
// over the Nordic UART Service. ble_manager.cpp keeps only the GGA/RMC
// lines (isForwardedBleGpsSentence()) and hands them to loop(), which
// always feeds them into bleGps so its fix can be judged, and also into
// gps while the BLE source is the active one.
// =====================================================

// Parser for the BLE GPS stream only. Owned by loop() (Core 1).
extern TinyGPSPlus bleGps;

enum class GpsActiveSource : uint8_t { Internal = 0, Ble };

// The UltraBip sends a fix once per second, so allow two missed fixes
// before Auto falls back to the internal receiver.
constexpr uint32_t kBleGpsFixMaxAgeMs = 3000U;

// True when `parser` holds a location updated less than maxAge_ms ago.
[[nodiscard]] bool gpsFixIsFresh(const TinyGPSPlus& parser, uint32_t maxAge_ms);

// Which source feeds `gps`: Internal and Ble are fixed choices; Auto uses
// the BLE GPS while it has a fresh fix and the internal receiver otherwise.
[[nodiscard]] GpsActiveSource selectGpsSource(GpsSourceMode mode, bool bleFixFresh);

// True for the NMEA lines worth passing from the BLE GPS to TinyGPSPlus:
// GGA and RMC from any talker ($GPGGA, $GNRMC, ...). Everything else the
// UltraBip sends ($LK8EX1, $LXWP0 at 10 Hz) is dropped -- the vario has
// its own barometer. `line` starts at '$' and has no CR/LF. TinyGPSPlus
// still checks the checksum of the lines that pass.
[[nodiscard]] bool isForwardedBleGpsSentence(const char* line, size_t len);

// The source loop() last fed into `gps`, for the menu. Core 1 only.
[[nodiscard]] GpsActiveSource gpsActiveSource();
void setGpsActiveSource(GpsActiveSource source);
