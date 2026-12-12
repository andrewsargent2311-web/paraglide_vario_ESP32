#include "BleNmeaFeed.h"

#include <string.h>
#include <TinyGPS++.h>

namespace {

// Longest line accepted; matches the line assembler, which already drops
// anything longer. Standard NMEA caps a sentence at 82 characters.
constexpr size_t kBleGpsMaxLineLen = EngineNmeaLineAssembler::kLineCapacity;

// GGA field 6 = fix quality ("0" = no fix). RMC field 2 = status ("A" = valid).
constexpr size_t kGgaFixQualityField = 6U;
constexpr size_t kRmcStatusField = 2U;

int bleGpsHexValue(char ch) {
  if (ch >= '0' && ch <= '9') return ch - '0';
  if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
  if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
  return -1;
}

// Checks '$', a '*' followed by exactly two hex digits at the end, and the
// XOR checksum. On success starIndex is the position of '*'.
bool bleGpsValidEnvelope(const char* line, size_t len, size_t& starIndex) {
  if (line == nullptr || len < 4U || len > kBleGpsMaxLineLen || line[0] != '$') {
    return false;
  }
  starIndex = len - 3U;
  if (line[starIndex] != '*') return false;

  const int high = bleGpsHexValue(line[starIndex + 1U]);
  const int low = bleGpsHexValue(line[starIndex + 2U]);
  if (high < 0 || low < 0) return false;

  uint8_t checksum = 0U;
  for (size_t i = 1U; i < starIndex; ++i) {
    checksum ^= static_cast<uint8_t>(line[i]);
  }
  return checksum == static_cast<uint8_t>((high << 4) | low);
}

// Finds field `field` (1 = first field after the identifier) between the
// identifier's comma and '*'. Returns false if the line has fewer fields.
bool bleGpsField(const char* line, size_t identifierEnd, size_t starIndex,
                 size_t field, size_t& start, size_t& end) {
  size_t pos = identifierEnd;  // points at a ',' (or '*')
  for (size_t n = 1U; n <= field; ++n) {
    if (pos >= starIndex || line[pos] != ',') return false;
    start = pos + 1U;
    end = start;
    while (end < starIndex && line[end] != ',') ++end;
    pos = end;
  }
  return true;
}

// Parses an unsigned decimal number ("101325" or "101325.5") spanning
// exactly [start, end). At most 7 integer and 3 fraction digits.
bool bleGpsParseDecimal(const char* text, size_t start, size_t end, float& value) {
  constexpr size_t kMaxIntDigits = 7U;
  constexpr size_t kMaxFracDigits = 3U;
  if (end <= start) return false;
  uint32_t intPart = 0U;
  size_t intDigits = 0U;
  size_t pos = start;
  while (pos < end && text[pos] >= '0' && text[pos] <= '9') {
    if (++intDigits > kMaxIntDigits) return false;
    intPart = intPart * 10U + static_cast<uint32_t>(text[pos] - '0');
    ++pos;
  }
  if (intDigits == 0U) return false;
  float fraction = 0.0f;
  if (pos < end && text[pos] == '.') {
    ++pos;
    float scale = 0.1f;
    size_t fracDigits = 0U;
    while (pos < end && text[pos] >= '0' && text[pos] <= '9') {
      if (++fracDigits > kMaxFracDigits) return false;
      fraction += static_cast<float>(text[pos] - '0') * scale;
      scale *= 0.1f;
      ++pos;
    }
  }
  if (pos != end) return false;
  value = static_cast<float>(intPart) + fraction;
  return true;
}

}  // namespace

bool parseLk8ex1Pressure(const char* line, size_t len, float& pressure_hPa) {
  size_t starIndex = 0U;
  if (!bleGpsValidEnvelope(line, len, starIndex)) return false;

  constexpr size_t kIdentifierEnd = 7U;  // "$LK8EX1" -- the ',' after it
  if (starIndex <= kIdentifierEnd || line[kIdentifierEnd] != ',' ||
      memcmp(line + 1U, "LK8EX1", 6U) != 0) {
    return false;
  }

  size_t start = 0U;
  size_t end = 0U;
  if (!bleGpsField(line, kIdentifierEnd, starIndex, 1U, start, end)) return false;

  constexpr float kNoPressure_Pa = 999999.0f;
  float pressure_Pa = 0.0f;
  if (!bleGpsParseDecimal(line, start, end, pressure_Pa) || pressure_Pa == kNoPressure_Pa) {
    return false;
  }
  const float hPa = pressure_Pa / 100.0f;
  if (hPa < kLk8ex1MinPressure_hPa || hPa > kLk8ex1MaxPressure_hPa) return false;
  pressure_hPa = hPa;
  return true;
}

NmeaGpsSentence classifyGpsSentence(const char* line, size_t len) {
  size_t starIndex = 0U;
  if (!bleGpsValidEnvelope(line, len, starIndex)) return NmeaGpsSentence::kNotGps;

  // Identifier: talker "G?" + "GGA"/"RMC", e.g. $GPGGA, $GNRMC.
  constexpr size_t kIdentifierEnd = 6U;
  if (starIndex <= kIdentifierEnd || line[kIdentifierEnd] != ',' || line[1] != 'G') {
    return NmeaGpsSentence::kNotGps;
  }
  const bool isGga = memcmp(line + 3U, "GGA", 3U) == 0;
  const bool isRmc = memcmp(line + 3U, "RMC", 3U) == 0;
  if (!isGga && !isRmc) return NmeaGpsSentence::kNotGps;

  size_t start = 0U;
  size_t end = 0U;
  const size_t field = isGga ? kGgaFixQualityField : kRmcStatusField;
  if (!bleGpsField(line, kIdentifierEnd, starIndex, field, start, end)) {
    return NmeaGpsSentence::kNotGps;
  }
  if (end - start != 1U) return NmeaGpsSentence::kNoFix;
  const char value = line[start];
  const bool fix = isGga ? (value >= '1' && value <= '9') : (value == 'A');
  return fix ? NmeaGpsSentence::kFix : NmeaGpsSentence::kNoFix;
}

void BleNmeaFeed::feed(const uint8_t* data, size_t len, TinyGPSPlus& gps,
                       uint32_t now_ms) {
  LineContext context = {this, &gps, now_ms};
  assembler_.feed(data, len, &BleNmeaFeed::onLine, &context);
}

bool BleNmeaFeed::gpsActive(uint32_t now_ms) const {
  return haveGpsFix_ && (now_ms - lastGpsFix_ms_) < kGpsFixTimeout_ms;
}

bool BleNmeaFeed::baroFresh(uint32_t now_ms) const {
  return haveBaro_ && (now_ms - lastBaro_ms_) < kBaroTimeout_ms;
}

bool BleNmeaFeed::takeBaroSample(float& pressure_hPa, uint32_t& sample_ms) {
  if (!baroUnread_) return false;
  baroUnread_ = false;
  pressure_hPa = baroPressure_hPa_;
  sample_ms = lastBaro_ms_;
  return true;
}

void BleNmeaFeed::onLine(const char* line, size_t len, void* context) {
  LineContext* ctx = static_cast<LineContext*>(context);
  if (ctx == nullptr || ctx->self == nullptr || ctx->gps == nullptr) return;
  BleNmeaFeed& self = *ctx->self;

  float pressure_hPa = 0.0f;
  if (parseLk8ex1Pressure(line, len, pressure_hPa)) {
    self.haveBaro_ = true;
    self.baroUnread_ = true;
    self.baroPressure_hPa_ = pressure_hPa;
    self.lastBaro_ms_ = ctx->now_ms;
    ++self.baroSamples_;
    return;
  }
  self.handleGpsLine(line, len, *ctx->gps, ctx->now_ms);
}

void BleNmeaFeed::handleGpsLine(const char* line, size_t len, TinyGPSPlus& gps,
                                uint32_t now_ms) {
  // Lines without a fix are deliberately NOT encoded: a no-fix GGA would
  // still overwrite the wired receiver's satellite count and HDOP.
  if (classifyGpsSentence(line, len) != NmeaGpsSentence::kFix) return;

  for (size_t i = 0U; i < len; ++i) {  // len <= kBleGpsMaxLineLen (validated above)
    (void)gps.encode(line[i]);
  }
  (void)gps.encode('\r');
  (void)gps.encode('\n');

  haveGpsFix_ = true;
  lastGpsFix_ms_ = now_ms;
  ++gpsFixSentences_;
}
