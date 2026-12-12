#include "Gps.h"

TinyGPSPlus gps;
TinyGPSPlus bleGps;

static GpsActiveSource activeGpsSource = GpsActiveSource::Internal;

bool gpsFixIsFresh(const TinyGPSPlus& parser, uint32_t maxAge_ms) {
  return parser.location.isValid() && parser.location.age() < maxAge_ms;
}

GpsActiveSource selectGpsSource(GpsSourceMode mode, bool bleFixFresh) {
  switch (mode) {
    case GPS_SOURCE_INTERNAL: return GpsActiveSource::Internal;
    case GPS_SOURCE_BLE: return GpsActiveSource::Ble;
    case GPS_SOURCE_AUTO:
    default:
      return bleFixFresh ? GpsActiveSource::Ble : GpsActiveSource::Internal;
  }
}

bool isForwardedBleGpsSentence(const char* line, size_t len) {
  // "$ttSSS" -- '$', two-letter talker, three-letter sentence id -- then
  // at least a comma before any data.
  constexpr size_t kIdEnd = 6U;
  if (line == nullptr || len <= kIdEnd || line[0] != '$' || line[kIdEnd] != ',') {
    return false;
  }
  const char* id = line + 3;
  return (id[0] == 'G' && id[1] == 'G' && id[2] == 'A') ||
         (id[0] == 'R' && id[1] == 'M' && id[2] == 'C');
}

GpsActiveSource gpsActiveSource() {
  return activeGpsSource;
}

void setGpsActiveSource(GpsActiveSource source) {
  activeGpsSource = source;
}
