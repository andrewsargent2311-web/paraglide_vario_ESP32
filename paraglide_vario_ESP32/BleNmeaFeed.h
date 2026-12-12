#ifndef BLE_NMEA_FEED_H
#define BLE_NMEA_FEED_H

// =====================================================
// BLUETOOTH GPS-VARIO FEED -- GPS fixes and barometric pressure from a
// Bluetooth GPS-vario (Stodeus UltraBip), used in place of the wired LC76G
// receiver and, if the pilot picks it, the internal BMP580.
//
// The UltraBip streams NMEA text over BLE: $LK8EX1 (pressure) at 10 Hz and
// GGA + RMC at 1 Hz once it has a fix. ble_manager.cpp collects the raw
// notification bytes; BleNmeaFeed reassembles them into whole, checksum-
// validated lines and:
//
//  - GPS: passes only GGA/RMC lines WITH a fix to the shared TinyGPSPlus,
//    so every existing GPS consumer (IGC, FANET, wind, airspace, clock
//    sync, QNH) picks them up unchanged. While the Bluetooth GPS delivered
//    a fix within kGpsFixTimeout_ms it is the active source and the wired
//    receiver's sentences are discarded (two receivers mixed into one
//    TinyGPSPlus would make the position jump between them). Once the
//    fixes stop, the wired receiver takes over again by itself.
//
//  - Baro: keeps the newest $LK8EX1 pressure for the vario (Vario.cpp
//    decides whether to use it -- see varioUseBluetoothBaro).
//
// Pure logic, no hardware -- covered by test/test_native/test_ble_nmea_feed.cpp.
// =====================================================

#include <stddef.h>
#include <stdint.h>

#include "EngineNmea.h"

class TinyGPSPlus;

enum class NmeaGpsSentence : uint8_t {
  kNotGps,  // not GGA/RMC, or failed validation (bad checksum, malformed)
  kNoFix,   // valid GGA/RMC, but the receiver reports no fix
  kFix,     // valid GGA/RMC carrying a position fix
};

// Classifies one NMEA line (starting with '$', without CR/LF). Validates
// the envelope and checksum. Only GGA and RMC count -- they are the two
// sentences TinyGPSPlus decodes -- with any GNSS talker ($GP, $GN, $GL...).
[[nodiscard]] NmeaGpsSentence classifyGpsSentence(const char* line, size_t len);

// Parses the pressure field of a checksum-valid $LK8EX1 line
// ("$LK8EX1,pressure_Pa,altitude,vario_cms,temp,battery,*CS"). Returns
// false if the line is not LK8EX1, fails validation, reports "no pressure"
// (999999) or the pressure is outside kLk8ex1Min/MaxPressure_hPa.
[[nodiscard]] bool parseLk8ex1Pressure(const char* line, size_t len, float& pressure_hPa);
constexpr float kLk8ex1MinPressure_hPa = 300.0f;   // ~9000 m
constexpr float kLk8ex1MaxPressure_hPa = 1100.0f;  // below sea level, high pressure

class BleNmeaFeed {
 public:
  // How long after the last Bluetooth fix the Bluetooth GPS stays the
  // active source. 3 s = three missed 1 Hz fixes.
  static constexpr uint32_t kGpsFixTimeout_ms = 3000U;
  // How long after the last $LK8EX1 pressure the Bluetooth baro counts as
  // fresh. 1 s = ten missed 10 Hz samples.
  static constexpr uint32_t kBaroTimeout_ms = 1000U;

  // Feeds raw Bluetooth bytes (arbitrary fragments, as notifications
  // arrive). Each complete GGA/RMC line with a fix is encoded into `gps`;
  // each valid $LK8EX1 pressure becomes the newest baro sample, stamped
  // now_ms. Must always be called from the same task that owns `gps`.
  void feed(const uint8_t* data, size_t len, TinyGPSPlus& gps, uint32_t now_ms);

  // True while the Bluetooth GPS should be used instead of the wired one.
  [[nodiscard]] bool gpsActive(uint32_t now_ms) const;

  // True while Bluetooth pressure samples keep arriving.
  [[nodiscard]] bool baroFresh(uint32_t now_ms) const;

  // Hands out the newest pressure sample once. Returns false when no new
  // sample arrived since the last call. Several samples arriving in one
  // feed() share one timestamp, so only the newest of them is kept.
  [[nodiscard]] bool takeBaroSample(float& pressure_hPa, uint32_t& sample_ms);

  [[nodiscard]] uint32_t gpsFixSentenceCount() const { return gpsFixSentences_; }
  [[nodiscard]] uint32_t baroSampleCount() const { return baroSamples_; }

 private:
  struct LineContext {
    BleNmeaFeed* self;
    TinyGPSPlus* gps;
    uint32_t now_ms;
  };
  static void onLine(const char* line, size_t len, void* context);
  void handleGpsLine(const char* line, size_t len, TinyGPSPlus& gps, uint32_t now_ms);

  EngineNmeaLineAssembler assembler_;
  bool haveGpsFix_ = false;
  uint32_t lastGpsFix_ms_ = 0U;
  uint32_t gpsFixSentences_ = 0U;

  bool haveBaro_ = false;
  bool baroUnread_ = false;
  float baroPressure_hPa_ = 0.0f;
  uint32_t lastBaro_ms_ = 0U;
  uint32_t baroSamples_ = 0U;
};

#endif  // BLE_NMEA_FEED_H
