// Tests for the GPS source selection and BLE GPS sentence filter in Gps.cpp
// (used to feed a Stodeus UltraBip's NMEA into the shared `gps` object).
#include <gtest/gtest.h>

#include <string.h>

#include "EngineNmea.h"
#include "Gps.h"

namespace {

// Textbook NMEA examples with valid checksums.
const char kGga[] = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47";
const char kRmc[] = "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A";

bool forwarded(const char* line) {
  return isForwardedBleGpsSentence(line, strlen(line));
}

void encodeLine(TinyGPSPlus& parser, const char* line) {
  for (const char* c = line; *c != '\0'; ++c) parser.encode(*c);
  parser.encode('\r');
  parser.encode('\n');
}

}  // namespace

TEST(GpsSourceSelection, FixedModesIgnoreBleFixState) {
  EXPECT_EQ(selectGpsSource(GPS_SOURCE_INTERNAL, true), GpsActiveSource::Internal);
  EXPECT_EQ(selectGpsSource(GPS_SOURCE_INTERNAL, false), GpsActiveSource::Internal);
  EXPECT_EQ(selectGpsSource(GPS_SOURCE_BLE, true), GpsActiveSource::Ble);
  EXPECT_EQ(selectGpsSource(GPS_SOURCE_BLE, false), GpsActiveSource::Ble);
}

TEST(GpsSourceSelection, AutoPrefersBleOnlyWhileItHasAFreshFix) {
  EXPECT_EQ(selectGpsSource(GPS_SOURCE_AUTO, true), GpsActiveSource::Ble);
  EXPECT_EQ(selectGpsSource(GPS_SOURCE_AUTO, false), GpsActiveSource::Internal);
}

TEST(GpsSourceSelection, OutOfRangeModeBehavesLikeAuto) {
  const GpsSourceMode corrupt = static_cast<GpsSourceMode>(GPS_SOURCE_COUNT + 3);
  EXPECT_EQ(selectGpsSource(corrupt, true), GpsActiveSource::Ble);
  EXPECT_EQ(selectGpsSource(corrupt, false), GpsActiveSource::Internal);
}

TEST(BleGpsSentenceFilter, ForwardsGgaAndRmcFromAnyTalker) {
  EXPECT_TRUE(forwarded(kGga));
  EXPECT_TRUE(forwarded(kRmc));
  EXPECT_TRUE(forwarded("$GNGGA,,,,,,0,00,,,M,,M,,*56"));
  EXPECT_TRUE(forwarded("$GNRMC,,V,,,,,,,,,,N*4D"));
}

TEST(BleGpsSentenceFilter, DropsVarioAndOtherSentences) {
  EXPECT_FALSE(forwarded("$LK8EX1,101325,99999,9999,25,1032,*35"));
  EXPECT_FALSE(forwarded("$LXWP0,Y,,1234.5,0.12,,,,,,,,*5D"));
  EXPECT_FALSE(forwarded("$GPGSV,3,1,11,03,03,111,00*74"));
  EXPECT_FALSE(forwarded("$EMS,101325,450,1200,250,2200,18000,55000,8500,310000*70"));
}

TEST(BleGpsSentenceFilter, RejectsMalformedAndTruncatedLines) {
  EXPECT_FALSE(isForwardedBleGpsSentence(nullptr, 10U));
  EXPECT_FALSE(forwarded(""));
  EXPECT_FALSE(forwarded("$GPGGA"));         // no field separator
  EXPECT_FALSE(forwarded("GPGGA,123519"));   // missing '$'
  EXPECT_FALSE(forwarded("$GPGGAX,123519"));  // longer sentence id
  EXPECT_FALSE(isForwardedBleGpsSentence(kGga, 6U));  // length cuts before the comma
}

TEST(BleGpsSentenceFilter, KeepsOnlyPositionLinesFromAMixedUltraBipStream) {
  // Arrange: what the UltraBip notifies -- 10 Hz vario sentences around
  // the 1 Hz position sentences -- split into arbitrary BLE-sized chunks.
  char stream[512];
  snprintf(stream, sizeof(stream),
           "$LK8EX1,101325,99999,9999,25,1032,*35\r\n%s\r\n"
           "$LXWP0,Y,,1234.5,0.12,,,,,,,,*5D\r\n%s\r\n",
           kGga, kRmc);
  struct Collector {
    TinyGPSPlus parser;
    int forwardedLines = 0;
  } collector;
  auto handler = [](const char* line, size_t len, void* context) {
    auto* c = static_cast<Collector*>(context);
    if (!isForwardedBleGpsSentence(line, len)) return;
    ++c->forwardedLines;
    for (size_t i = 0U; i < len; ++i) c->parser.encode(line[i]);
    c->parser.encode('\r');
    c->parser.encode('\n');
  };
  EngineNmeaLineAssembler assembler;
  const size_t total = strlen(stream);

  // Act
  constexpr size_t kChunk = 20U;
  for (size_t offset = 0U; offset < total; offset += kChunk) {
    const size_t n = (total - offset) < kChunk ? (total - offset) : kChunk;
    assembler.feed(reinterpret_cast<const uint8_t*>(stream) + offset, n, handler, &collector);
  }

  // Assert
  EXPECT_EQ(collector.forwardedLines, 2);
  EXPECT_EQ(collector.parser.failedChecksum(), 0U);
  ASSERT_TRUE(collector.parser.location.isValid());
  EXPECT_NEAR(collector.parser.location.lat(), 48.1173, 0.0001);
  EXPECT_NEAR(collector.parser.location.lng(), 11.516667, 0.0001);
  EXPECT_TRUE(collector.parser.date.isValid());
}

TEST(GpsFixFreshness, EmptyParserHasNoFreshFix) {
  TinyGPSPlus parser;
  EXPECT_FALSE(gpsFixIsFresh(parser, kBleGpsFixMaxAgeMs));
}

TEST(GpsFixFreshness, JustDecodedFixIsFreshButNotWithZeroAllowance) {
  TinyGPSPlus parser;
  encodeLine(parser, kGga);

  ASSERT_TRUE(parser.location.isValid());
  EXPECT_TRUE(gpsFixIsFresh(parser, kBleGpsFixMaxAgeMs));
  EXPECT_FALSE(gpsFixIsFresh(parser, 0U));
}
