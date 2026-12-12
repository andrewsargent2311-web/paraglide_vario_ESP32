#include <gtest/gtest.h>

#include <math.h>
#include <string.h>

#include <TinyGPS++.h>

#include "BleNmeaFeed.h"
#include "Vario.h"

namespace {

// Checksums computed independently (XOR of the bytes between '$' and '*').
const char* const kGgaFix =
    "$GPGGA,123519.00,5212.345,N,00456.789,E,1,08,0.9,545.4,M,46.9,M,,*6C";
const char* const kRmcFix =
    "$GPRMC,123519.00,A,5212.345,N,00456.789,E,022.4,084.4,120926,,,A*56";
const char* const kGnGgaDgpsFix =
    "$GNGGA,123520.00,5212.345,N,00456.789,E,2,10,0.8,546.0,M,46.9,M,,*74";
const char* const kGgaNoFix = "$GPGGA,123519.00,,,,,0,00,99.9,,,,,,*52";
const char* const kRmcNoFix = "$GPRMC,123519.00,V,,,,,,,120926,,,N*7E";
const char* const kLk8ex1 = "$LK8EX1,101325,99999,12,25,999,*13";
const char* const kEms = "$EMS,999999,9999,9999,9999,99,18000,55000,99,310000*7C";
const char* const kGsa = "$GPGSA,A,3,04,05,,09,12,,,24,,,,,2.5,1.3,2.1*39";

NmeaGpsSentence classify(const char* line) {
  return classifyGpsSentence(line, strlen(line));
}

// Sends `sentence` + CRLF to the feed in pieces of `chunkSize` bytes, the
// way BLE notifications split a stream at arbitrary points.
void feedLine(BleNmeaFeed& feed, TinyGPSPlus& gps, const char* sentence,
              uint32_t now_ms, size_t chunkSize = 20U) {
  uint8_t framed[128];
  const size_t sentenceLen = strlen(sentence);
  ASSERT_LT(sentenceLen + 2U, sizeof(framed));
  memcpy(framed, sentence, sentenceLen);
  framed[sentenceLen] = '\r';
  framed[sentenceLen + 1U] = '\n';
  const size_t total = sentenceLen + 2U;
  for (size_t offset = 0U; offset < total; offset += chunkSize) {
    const size_t len = (total - offset < chunkSize) ? total - offset : chunkSize;
    feed.feed(framed + offset, len, gps, now_ms);
  }
}

TEST(BleGpsClassify, GgaWithFixQualityAboveZeroIsFix) {
  EXPECT_EQ(NmeaGpsSentence::kFix, classify(kGgaFix));
  EXPECT_EQ(NmeaGpsSentence::kFix, classify(kGnGgaDgpsFix));
}

TEST(BleGpsClassify, RmcWithStatusAIsFix) {
  EXPECT_EQ(NmeaGpsSentence::kFix, classify(kRmcFix));
}

TEST(BleGpsClassify, GgaAndRmcWithoutFixAreNoFix) {
  EXPECT_EQ(NmeaGpsSentence::kNoFix, classify(kGgaNoFix));
  EXPECT_EQ(NmeaGpsSentence::kNoFix, classify(kRmcNoFix));
}

TEST(BleGpsClassify, OtherSentencesAreNotGps) {
  EXPECT_EQ(NmeaGpsSentence::kNotGps, classify(kLk8ex1));
  EXPECT_EQ(NmeaGpsSentence::kNotGps, classify(kEms));
  EXPECT_EQ(NmeaGpsSentence::kNotGps, classify(kGsa));
}

TEST(BleGpsClassify, BadChecksumIsRejected) {
  char corrupted[96];
  strcpy(corrupted, kGgaFix);
  corrupted[20] = '9';  // change a latitude digit, keep the old checksum
  EXPECT_EQ(NmeaGpsSentence::kNotGps, classify(corrupted));
}

TEST(BleGpsClassify, MalformedInputIsRejected) {
  EXPECT_EQ(NmeaGpsSentence::kNotGps, classifyGpsSentence(nullptr, 10U));
  EXPECT_EQ(NmeaGpsSentence::kNotGps, classify(""));
  EXPECT_EQ(NmeaGpsSentence::kNotGps, classify("$*00"));
  EXPECT_EQ(NmeaGpsSentence::kNotGps, classify("GPGGA,1*00"));
  // Missing checksum digits.
  EXPECT_EQ(NmeaGpsSentence::kNotGps, classify("$GPRMC,123519.00,A*5"));
  // Too few fields to reach the fix field: "$GPGGA,1,2*" checksum 0x55.
  EXPECT_EQ(NmeaGpsSentence::kNotGps, classify("$GPGGA,1,2*55"));
}

TEST(BleGpsFeed, FixSentencesReachTinyGps) {
  BleNmeaFeed feed;
  TinyGPSPlus gps;
  feedLine(feed, gps, kGgaFix, 1000U);
  feedLine(feed, gps, kRmcFix, 1000U);

  ASSERT_TRUE(gps.location.isValid());
  EXPECT_NEAR(52.20575, gps.location.lat(), 1e-5);
  EXPECT_NEAR(4.946483, gps.location.lng(), 1e-5);
  EXPECT_NEAR(545.4, gps.altitude.meters(), 1e-3);
  EXPECT_EQ(8U, gps.satellites.value());
  EXPECT_TRUE(gps.date.isValid());
  EXPECT_EQ(2026, gps.date.year());
  EXPECT_EQ(2U, feed.gpsFixSentenceCount());
  EXPECT_EQ(0U, gps.failedChecksum());
}

TEST(BleGpsFeed, NoFixSentencesAreNotEncoded) {
  BleNmeaFeed feed;
  TinyGPSPlus gps;
  feedLine(feed, gps, kGgaNoFix, 1000U);
  feedLine(feed, gps, kRmcNoFix, 1000U);

  EXPECT_FALSE(gps.satellites.isValid());  // wired receiver's count stays untouched
  EXPECT_EQ(0U, gps.passedChecksum());
  EXPECT_FALSE(feed.gpsActive(1000U));
}

TEST(BleGpsFeed, BaroAndEngineSentencesDoNotReachTinyGps) {
  BleNmeaFeed feed;
  TinyGPSPlus gps;
  feedLine(feed, gps, kLk8ex1, 1000U);
  feedLine(feed, gps, kEms, 1000U);

  EXPECT_EQ(0U, gps.charsProcessed());
  EXPECT_FALSE(feed.gpsActive(1000U));
}

TEST(BleGpsFeed, ByteByByteFragmentsAreReassembled) {
  BleNmeaFeed feed;
  TinyGPSPlus gps;
  feedLine(feed, gps, kGgaFix, 1000U, 1U);
  EXPECT_TRUE(gps.location.isValid());
  EXPECT_EQ(1U, feed.gpsFixSentenceCount());
}

TEST(BleGpsFeed, InactiveBeforeAnyFix) {
  BleNmeaFeed feed;
  EXPECT_FALSE(feed.gpsActive(0U));
  EXPECT_FALSE(feed.gpsActive(12345U));
}

TEST(BleGpsFeed, ActiveUntilFixTimeout) {
  BleNmeaFeed feed;
  TinyGPSPlus gps;
  feedLine(feed, gps, kGgaFix, 5000U);

  EXPECT_TRUE(feed.gpsActive(5000U));
  EXPECT_TRUE(feed.gpsActive(5000U + BleNmeaFeed::kGpsFixTimeout_ms - 1U));
  EXPECT_FALSE(feed.gpsActive(5000U + BleNmeaFeed::kGpsFixTimeout_ms));
}

TEST(BleGpsFeed, NoFixSentenceDoesNotExtendActivity) {
  BleNmeaFeed feed;
  TinyGPSPlus gps;
  feedLine(feed, gps, kGgaFix, 1000U);
  feedLine(feed, gps, kGgaNoFix, 3500U);
  EXPECT_FALSE(feed.gpsActive(1000U + BleNmeaFeed::kGpsFixTimeout_ms));
}

TEST(BleGpsFeed, ActivitySurvivesMillisWrap) {
  BleNmeaFeed feed;
  TinyGPSPlus gps;
  const uint32_t nearWrap_ms = 0xFFFFFF00U;
  feedLine(feed, gps, kGgaFix, nearWrap_ms);
  EXPECT_TRUE(feed.gpsActive(nearWrap_ms + 1000U));  // wraps past zero
  EXPECT_FALSE(feed.gpsActive(nearWrap_ms + BleNmeaFeed::kGpsFixTimeout_ms));
}

const char* const kLk8ex1Pa950 = "$LK8EX1,95012,99999,250,18,1075,*28";
const char* const kLk8ex1Decimal = "$LK8EX1,95012.5,99999,250,18,1075,*33";
const char* const kLk8ex1NoPressure = "$LK8EX1,999999,1234,9999,99,999,*2E";
const char* const kLk8ex1TooLow = "$LK8EX1,25000,99999,12,25,999,*20";
const char* const kLk8ex1Letter = "$LK8EX1,95O12,99999,12,25,999,*57";
const char* const kLk8ex1Empty = "$LK8EX1,,99999,12,25,999,*17";
const char* const kLk8ex1Pa95000 = "$LK8EX1,95000,99999,12,25,999,*2B";
const char* const kLk8ex1Pa94990 = "$LK8EX1,94990,99999,12,25,999,*2A";

bool parsePressure(const char* line, float& pressure_hPa) {
  return parseLk8ex1Pressure(line, strlen(line), pressure_hPa);
}

TEST(BleBaroParse, PressureInPascalBecomesHectopascal) {
  float pressure_hPa = 0.0f;
  ASSERT_TRUE(parsePressure(kLk8ex1, pressure_hPa));
  EXPECT_FLOAT_EQ(1013.25f, pressure_hPa);
  ASSERT_TRUE(parsePressure(kLk8ex1Pa950, pressure_hPa));
  EXPECT_FLOAT_EQ(950.12f, pressure_hPa);
}

TEST(BleBaroParse, DecimalPascalIsAccepted) {
  float pressure_hPa = 0.0f;
  ASSERT_TRUE(parsePressure(kLk8ex1Decimal, pressure_hPa));
  EXPECT_NEAR(950.125f, pressure_hPa, 1e-3f);
}

TEST(BleBaroParse, MissingOrImplausiblePressureIsRejected) {
  float pressure_hPa = 123.0f;
  EXPECT_FALSE(parsePressure(kLk8ex1NoPressure, pressure_hPa));
  EXPECT_FALSE(parsePressure(kLk8ex1TooLow, pressure_hPa));
  EXPECT_FALSE(parsePressure(kLk8ex1Letter, pressure_hPa));
  EXPECT_FALSE(parsePressure(kLk8ex1Empty, pressure_hPa));
  EXPECT_FLOAT_EQ(123.0f, pressure_hPa);  // untouched on failure
}

TEST(BleBaroParse, OtherSentencesAndBadChecksumAreRejected) {
  float pressure_hPa = 0.0f;
  EXPECT_FALSE(parsePressure(kGgaFix, pressure_hPa));
  EXPECT_FALSE(parsePressure(kEms, pressure_hPa));
  EXPECT_FALSE(parsePressure("$LK8EX1,101325,99999,12,25,999,*14", pressure_hPa));
  EXPECT_FALSE(parseLk8ex1Pressure(nullptr, 20U, pressure_hPa));
}

TEST(BleBaroFeed, NewestSampleIsHandedOutOnce) {
  BleNmeaFeed feed;
  TinyGPSPlus gps;
  float pressure_hPa = 0.0f;
  uint32_t sample_ms = 0U;
  EXPECT_FALSE(feed.takeBaroSample(pressure_hPa, sample_ms));

  feedLine(feed, gps, kLk8ex1Pa95000, 2000U);
  feedLine(feed, gps, kLk8ex1Pa94990, 2000U);  // same batch: newest wins
  ASSERT_TRUE(feed.takeBaroSample(pressure_hPa, sample_ms));
  EXPECT_FLOAT_EQ(949.90f, pressure_hPa);
  EXPECT_EQ(2000U, sample_ms);
  EXPECT_FALSE(feed.takeBaroSample(pressure_hPa, sample_ms));
  EXPECT_EQ(2U, feed.baroSampleCount());
  EXPECT_EQ(0U, gps.charsProcessed());  // baro never reaches TinyGPSPlus
}

TEST(BleBaroFeed, FreshUntilBaroTimeout) {
  BleNmeaFeed feed;
  TinyGPSPlus gps;
  EXPECT_FALSE(feed.baroFresh(0U));
  feedLine(feed, gps, kLk8ex1Pa95000, 7000U);
  EXPECT_TRUE(feed.baroFresh(7000U + BleNmeaFeed::kBaroTimeout_ms - 1U));
  EXPECT_FALSE(feed.baroFresh(7000U + BleNmeaFeed::kBaroTimeout_ms));
}

TEST(BleBaroFeed, RejectedPressureLeavesNoSample) {
  BleNmeaFeed feed;
  TinyGPSPlus gps;
  feedLine(feed, gps, kLk8ex1NoPressure, 1000U);
  float pressure_hPa = 0.0f;
  uint32_t sample_ms = 0U;
  EXPECT_FALSE(feed.takeBaroSample(pressure_hPa, sample_ms));
  EXPECT_FALSE(feed.baroFresh(1000U));
}

TEST(BleBaroFeed, MixedStreamFeedsBothGpsAndBaro) {
  BleNmeaFeed feed;
  TinyGPSPlus gps;
  feedLine(feed, gps, kLk8ex1Pa95000, 1000U, 7U);
  feedLine(feed, gps, kGgaFix, 1000U, 7U);
  feedLine(feed, gps, kLk8ex1Pa94990, 1000U, 7U);
  feedLine(feed, gps, kRmcFix, 1000U, 7U);

  EXPECT_TRUE(gps.location.isValid());
  EXPECT_EQ(2U, feed.gpsFixSentenceCount());
  EXPECT_EQ(2U, feed.baroSampleCount());
  EXPECT_TRUE(feed.gpsActive(1000U));
  EXPECT_TRUE(feed.baroFresh(1000U));
}

// Pressure (hPa) at a given standard-atmosphere altitude -- the inverse of
// the vario's altitude formula.
float pressureAtAltitude(float altitude_m) {
  return 1013.25f * powf(1.0f - altitude_m / 44330.0f, 1.0f / 0.1903f);
}

// Bluetooth pressure samples drive the same estimator as the BMP580: a
// steady 2 m/s climb at 10 Hz must come out as ~2 m/s.
TEST(BleBaroVario, SteadyClimbFromBluetoothPressure) {
  const uint32_t start_ms = 600000U;
  const float startAlt_m = 1500.0f;
  const float climb_mps = 2.0f;
  uint32_t sample_ms = start_ms;
  for (int i = 0; i < 80; ++i) {  // 8 s of samples
    sample_ms = start_ms + static_cast<uint32_t>(i) * 100U;
    const float alt_m = startAlt_m + climb_mps * static_cast<float>(i) * 0.1f;
    updateVarioFromPressure(pressureAtAltitude(alt_m), sample_ms);
  }
  EXPECT_NEAR(climb_mps, currentClimbRateMS, 0.2f);
  EXPECT_NEAR(startAlt_m + climb_mps * 7.9f, currentPressureAltStdM, 0.5f);

  // Bluetooth silent: the climb rate must not stay frozen.
  varioExpireIfStale(sample_ms + VARIO_STALE_TIMEOUT_MS);
  EXPECT_FLOAT_EQ(0.0f, currentClimbRateMS);
}

TEST(BleBaroVario, ImplausiblePressureIsIgnored) {
  const float before = currentPressureHpa;
  updateVarioFromPressure(NAN, 900000U);
  updateVarioFromPressure(50.0f, 900100U);
  updateVarioFromPressure(2000.0f, 900200U);
  if (isnan(before)) {
    EXPECT_TRUE(isnan(currentPressureHpa));
  } else {
    EXPECT_FLOAT_EQ(before, currentPressureHpa);
  }
}

}  // namespace
