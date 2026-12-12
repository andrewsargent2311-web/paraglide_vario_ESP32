#ifndef SETTINGS_H
#define SETTINGS_H

#include <Arduino.h>
#include <time.h>

// =====================================================
// UNITS
// =====================================================
enum AltitudeUnit { ALT_UNIT_METERS = 0,
                     ALT_UNIT_FEET };

enum SpeedUnit { SPEED_UNIT_KMH = 0,
                 SPEED_UNIT_MS,
                 SPEED_UNIT_MPH };

extern AltitudeUnit altitudeUnit;
extern SpeedUnit speedUnit;

// Converts a value already in metres into the pilot's chosen display unit.
float altitudeToDisplay(float meters);
// "m" or "ft" -- matches whatever altitudeToDisplay() just converted to.
const char* altitudeUnitLabel();

// Converts a value already in km/h (GPS ground speed) into the pilot's
// chosen display unit.
float speedKphToDisplay(float kph);
// "km/h", "m/s" or "mph" -- matches speedKphToDisplay().
const char* speedUnitLabel();

// =====================================================
// CLOCK / TIMEZONE
// The system clock (see syncClockFromGPS() in the main .ino) always holds
// true UTC -- it is never adjusted for timezone or DST. All of that is
// applied only when producing a value for on-screen display, via
// getPilotLocalTime() below, so nothing about how the clock is synced or
// stored needs to change based on this setting.
//
// TZ_MODE_AUTO_NZ (the default) reproduces the app's original behaviour:
// NZ time with daylight saving applied automatically, via the NZ_TIMEZONE
// POSIX rule (set once at boot in the main .ino's setup()).
//
// TZ_MODE_MANUAL applies a fixed whole-hour offset from UTC instead
// (utcOffsetHours, -12..+14) -- intended for use outside NZ, where the
// NZ DST rule wouldn't apply anyway. A manual offset does NOT self-adjust
// for DST; if you're using it in a DST-observing region, you'll need to
// change it by hand around the local DST transition dates.
// =====================================================
enum TimeZoneMode { TZ_MODE_AUTO_NZ = 0,
                     TZ_MODE_MANUAL };

extern TimeZoneMode timeZoneMode;
extern int8_t utcOffsetHours;  // only used while timeZoneMode == TZ_MODE_MANUAL

// Fills outTm with the pilot-facing local time (right now), honouring
// timeZoneMode/utcOffsetHours above. Always reads the live system clock.
void getPilotLocalTime(struct tm* outTm);
// The same conversion for any moment, such as when a past flight started.
void pilotLocalTimeFromEpoch(time_t epoch, struct tm* outTm);

// =====================================================
// VARIO BEEP TIMING
// Controls the climb-tone pulse pattern in updateVario() (main .ino):
// as lift gets stronger, the gap between beeps shrinks from
// climbGapMaxMs down to climbGapMinMs, AND each beep's length also
// shrinks, from climbPulseMaxMs down to climbPulseMinMs -- both compress
// together toward the continuous-tone region. Adjustable in 100ms steps,
// 100-1000ms, via Config > Vario Beep in the menu. Defaults match the
// values that used to be hard-coded (100/500/100/400).
//
// NOTE: each of the 4 values below is an independent menu choice --
// nothing enforces climbGapMinMs <= climbGapMaxMs or
// climbPulseMinMs <= climbPulseMaxMs. If either pair ends up inverted,
// the interpolation in updateVario() runs backwards (gaps or pulses
// would lengthen as lift gets stronger, instead of shrinking) -- worth
// keeping min <= max for each pair.
// =====================================================
extern unsigned long climbGapMinMs;
extern unsigned long climbGapMaxMs;
extern unsigned long climbPulseMinMs;
extern unsigned long climbPulseMaxMs;

// NOTE: these four are no longer used by the audio code (the climb cadence
// now follows the BlueFly curve, blueflyBeepDurationMs() in the main .ino)
// and Config > Vario Beep no longer edits them -- it now sets the climb and
// sink volumes below. They're left declared/persisted so existing stored
// settings still load cleanly.

// =====================================================
// VARIO CLIMB / SINK VOLUME
// Independent loudness of the climb beeps and the sink tone, 0-100% in
// 10% steps (Config > Vario Beep in the menu). Defined, loaded and saved
// in the main .ino (loadVarioVolumes()/saveVarioVolumes(), own keys in the
// same NVS namespace) -- NOT part of loadSettings()/saveSettings().
// 100% = full tone-generator level; lower values are scaled in dB (see
// VARIO_VOLUME_DB_PER_PERCENT in the main .ino). 0% = silent.
// =====================================================
#define VARIO_VOLUME_DEFAULT_CLIMB_PERCENT 100

// Defined in the main .ino (needs VARIO_VOLUME_DB_PER_PERCENT, defined
// there). Declared here so other .cpp files can reuse the exact same
// 0-100% -> linear-gain formula rather than duplicating it -- used for
// the vario climb/sink/buzzer volumes and the ADS-B Alert Volume
// (VoiceAlert.cpp) alike.
float varioVolumeToGain(uint8_t percent);

#define VARIO_VOLUME_DEFAULT_SINK_PERCENT 60

extern uint8_t climbVolumePercent;
extern uint8_t sinkVolumePercent;

void loadVarioVolumes();
void saveVarioVolumes();

// =====================================================
// LIFT THRESHOLD (Config > Lift Threshold)
// Climb beeps start once lift is above this. Stored as whole tenths of a
// m/s (1 = 0.1 m/s) so it stays on an exact 0.1 step, from 0.0 to 1.0 m/s.
// Loaded and saved with the volumes above, by loadVarioVolumes() and
// saveVarioVolumes(). The sink indicator on the Paraglider page doesn't
// use this: it keeps CLIMB_DEADBAND_MS (DrawPages.h).
// =====================================================
#define LIFT_THRESHOLD_DEFAULT_TENTHS 1
#define LIFT_THRESHOLD_MAX_TENTHS 10

extern uint8_t liftThresholdTenths;

// =====================================================
// BUZZER VOLUME (main / master volume)
// Applied to the ES8311 codec's DAC digital volume register (0x32) by
// applyBuzzerVolume() (main .ino) -- called once at boot (es8311Init())
// and again immediately whenever this changes via Config > Volume in the
// menu.
//
// 10-100% in 10% steps, scaled in dB (loudness is roughly logarithmic, so
// equal dB steps sound like equal loudness steps). Each 10% step is
// BUZZER_VOLUME_DB_PER_STEP dB, and 100% is BUZZER_VOLUME_MAX_DB, so with
// the defaults below:
//     100% = +12 dB   90% = +9   80% = +6   70% = +3   60% = 0 dB
//      50% = -3 dB    40% = -6   30% = -9   20% = -12  10% = -15 dB
//
// ES8311 register 0x32: 0x00 = -95.5dB, 0xBF = 0dB, 0xFF = +32dB, in
// 0.5dB steps. (0xFF is NOT "0dB / loudest-but-clean" -- it is +32dB of
// digital gain, which clips the tones badly. That is why 100% here stops at
// +12 dB: above roughly that, the loudest tone at full climb/sink volume
// starts to clip.) Raise BUZZER_VOLUME_MAX_DB for more headroom at your own
// risk.
//
// The default (80% = +6 dB) matches the previous default level (+6.5 dB).
// Older builds stored this value on a different (linear-register) scale --
// loadVarioVolumes() (main .ino) converts a stored old-scale value once,
// keeping the same loudness where it fits in the new range.
// =====================================================
#define BUZZER_VOLUME_MAX_DB 12.0f
#define BUZZER_VOLUME_DB_PER_STEP 3.0f  // dB per 10% step

// dB (relative to the codec's 0dB point) that a master volume percentage maps to.
static inline float buzzerVolumePercentToDb(uint8_t percent) {
  return BUZZER_VOLUME_MAX_DB - ((100 - (int)percent) / 10.0f) * BUZZER_VOLUME_DB_PER_STEP;
}

extern uint8_t buzzerVolumePercent;

// =====================================================
// ADS-B ALERTS
// A "new threat" is any tracked aircraft within adsbAlertRadiusKm
// horizontally AND adsbAlertVerticalFt vertically -- see the threat scan
// in performADSBUpdate() in the main .ino.
// =====================================================
extern float adsbAlertRadiusKm;    // horizontal trigger distance, km
extern float adsbAlertVerticalFt;  // vertical trigger distance, ft

// Whether a new threat auto-switches the display to the ADS-B page.
// The 5s intercept alarm tone / voice alert (see adsbAlarmMode) fires
// regardless of this setting -- it only controls what's on screen, not
// the audio alert.
extern bool adsbAutoJumpEnabled;

// Traffic page declutter (ADSB Settings). Both only change what's drawn:
// voice and siren alerts are unaffected.
//
// Hide (the default) removes ADS-B aircraft the feed reports on the ground, or
// that are below 200 ft pressure altitude AND below 40 kt. Helicopters and
// FANET contacts are never hidden. See adsbTrackHidden() in DrawPages.cpp.
extern bool adsbHideGroundTraffic;

// Relevant = aircraft within 7,000 ft of you, All = every aircraft, Off = icons
// only. Either way, no more than 8 labels are drawn.
enum AdsbLabelMode {
  ADSB_LABELS_RELEVANT = 0,
  ADSB_LABELS_ALL,
  ADSB_LABELS_OFF,
  ADSB_LABEL_MODE_COUNT
};
extern uint8_t adsbLabelMode;

// Dashed airspace outlines behind the traffic, independently toggled for
// controlled airspace, CFZs and MBZs (default on). Display only: airspace
// warnings don't depend on these settings. See drawAirspaceOutlines() in
// DrawPages.cpp.
constexpr uint8_t ADSB_AIRSPACE_GROUP_MASK_ALL = 0x07;
extern uint8_t adsbAirspaceGroupMask;

// ADS-B audio alert mode: cycles Off -> Alarm -> Voice -> Off (the
// "Alarm Sound" menu item). Off mutes both; Alarm plays the existing 5s
// two-tone siren; Voice speaks the traffic's clock position, heading,
// altitude and distance instead (see VoiceAlert.h). Independent of the
// main vario mute (buzzerMuted in the main .ino).
enum AdsbAlarmMode : uint8_t {
  ADSB_ALARM_OFF = 0,
  ADSB_ALARM_TONE = 1,
  ADSB_ALARM_VOICE = 2,
};
extern uint8_t adsbAlarmMode;

// Loudness of whichever of the above is currently selected, 0-100% in
// 10% steps -- same dB-scaled formula as the vario volumes (see
// varioVolumeToGain()). Config > ADSB Settings > Alert Volume.
extern uint8_t adsbAlertVolumePercent;

// Intercept alarm state -- defined in the main .ino (the 5s two-tone
// siren's own state machine, see updateI2sAudioBuzzer()). Declared here,
// not just used locally, so the ADSB Settings > Alert Volume > Test item
// (menu.cpp) can start the same siren directly for a preview.
extern bool interceptAlarmActive;
extern unsigned long interceptAlarmStart;

// Shows/hides the airspace-intrusion banner (drawn whenever the pilot is
// inside tracked airspace -- see OpenAirScanner.h/.cpp). Deliberately
// NOT persisted -- no loadSettings()/saveSettings() entry below -- so it
// always starts back on at boot regardless of how it was last left, and
// can never accidentally stay silenced into a flight where it matters.
extern bool airspaceAlertBarEnabled;

// Shows/hides the "Airspace Info" bar (ADS-B page only, bottom of
// screen -- see drawAirspaceInfoBar(), DrawPages.cpp). Unlike
// airspaceAlertBarEnabled above, this one IS persisted -- it's a
// pilot preference about a purely informational readout (current
// airspace name + recommended frequency, CFZ included), not a safety
// alert that should always default back on. See settings.h's
// PERSISTENCE section below.
extern bool airspaceInfoBarEnabled;

// Paramotor page shows CHT and, when enabled, EGT. Persisted; default off
// because not every engine meter has an EGT probe.
extern bool paramotorShowEgt;

// Turns the IGC flight recorder on/off -- see setFlightRecorderEnabled()
// (main .ino), applied immediately on change via Flight Recordings >
// Recording in menu.cpp. Deliberately NOT persisted -- like
// airspaceAlertBarEnabled above, always resets to true at boot
// regardless of how it was last left, so a flight can never
// accidentally go unrecorded because it was switched off during ground
// testing and never switched back on.
extern bool flightRecorderEnabled;

// When on, IGC recording auto-stops once ground speed has stayed below
// IGC_AUTOSTOP_SPEED_KPH (5 km/h) for IGC_AUTOSTOP_SUSTAIN_MS (20s) --
// see updateIgcRecorder(), main .ino. Off by default -- unlike
// flightRecorderEnabled/airspaceAlertBarEnabled above, this one IS
// persisted, since it's an ordinary recording-behaviour preference
// rather than a safety net that must always default back on.
extern bool igcAutoStopEnabled;

// =====================================================
// ADS-B RANGE RINGS
// The "far" (default) range rings drawn by drawADSBPage() -- outer and
// inner -- shown whenever no relevant aircraft is close enough to zoom in
// on. Chosen from a fixed preset list (see ADSB_RING_OUTER_CHOICES_KM in
// menu.cpp); inner is always half of outer. Default (30km/15km) matches the
// app's original hardcoded values.
//
// Auto-zoom steps in from this range to 60, 30, 10 or 5 km, never wider than
// this setting. See updateTrafficZoom() in DrawPages.cpp.
//
// performADSBUpdate() also reads adsbRingOuterKm directly, as the radius
// it requests from the adsb.fi API -- see the comment there for why that
// matters.
// =====================================================
extern float adsbRingOuterKm;
extern float adsbRingInnerKm;

// =====================================================
// WEATHER
// =====================================================
// How often updateWeather() polls the Zephyr station network.
extern unsigned long weatherPollIntervalMs;

// How many of the tracked stations drawWeatherPage() actually draws.
// TRACKED_METERS (main .ino) is the max number of stations collected and
// sorted by distance -- this must never exceed it.
extern uint8_t weatherStationsShown;

// Preferred weather data source for the Weather page -- WiFi-fetched
// Zephyr network stations (localMeters[], main .ino), or locally-received
// FANET Service (type 4) weather-station beacons (fanetWeatherStations[],
// DrawPages.h/.cpp). Regardless of which is preferred, drawWeatherPage()
// falls back to FANET stations if the preferred source currently has no
// data -- FANET needs no WiFi/internet and is often available when
// Zephyr isn't (mid-flight, out of WiFi range). Applied at draw time, not
// cached -- see Config > Weather Settings > Source in menu.cpp. Persisted.
enum WeatherSource { WEATHER_SOURCE_ZEPHYR = 0,
                      WEATHER_SOURCE_FANET };

extern WeatherSource weatherSource;

// Which receiver feeds the shared `gps` object (see selectGpsSource() in
// Gps.h): the built-in LC76G, a BLE GPS paired in the Bluetooth GPS slot
// (e.g. a Stodeus UltraBip), or Auto -- the BLE GPS while it has a fresh
// fix, the internal receiver otherwise. Persisted; Auto by default, which
// behaves exactly like the internal-only firmware when no BLE GPS is paired.
enum GpsSourceMode { GPS_SOURCE_AUTO = 0,
                     GPS_SOURCE_INTERNAL,
                     GPS_SOURCE_BLE,
                     GPS_SOURCE_COUNT };

extern GpsSourceMode gpsSourceMode;

// Wind speed, gust, and estimated airspeed readouts (Weather page and the
// Paraglider page's WIND/AIRSPEED box) are converted with the same
// speedKphToDisplay()/speedUnitLabel() used for GPS ground speed above,
// so all speed readouts in the app always agree on units.

// =====================================================
// VARIO MUTE
// Toggled by a long-press of the page button (see updatePageButton() in
// the main .ino). Lives here (rather than the .ino) so it persists the
// same way as every other setting on this page -- see loadSettings()/
// saveSettings() below.
// =====================================================
extern bool buzzerMuted;

// =====================================================
// WIFI ENABLE
// Turns the ESP32's WiFi radio fully on or off -- see setWifiEnabled()
// (main .ino), applied at boot and immediately on change via
// Connections > WiFi in menu.cpp. Off stops the radio itself (and with
// it, the Zephyr weather fetch and ADS-B fetch, both of which need WiFi
// -- see weatherSource above for the FANET-based fallback that keeps the
// Weather page useful without it). Persisted.
// =====================================================
extern bool wifiEnabled;

// =====================================================
// TERRAIN DEM FILE SELECTION
// The *.ADEM tile getGroundElevationM() (TerrainDem.h) reads from. Chosen
// from the Map menu screen (menu.cpp's scanMapFiles()/setSelectedDemFile())
// -- always go through setSelectedDemFile() to change it, never assign it
// directly, since a scan running on the other core could otherwise read a
// half-written filename. DEM_FILENAME_MAX_LEN also bounds mapFileNames[]
// in menu.cpp and is shared (via this header) with TerrainDem.h.
// =====================================================
#define DEM_FILENAME_MAX_LEN 32
extern char selectedDemFile[DEM_FILENAME_MAX_LEN];

// =====================================================
// VOICE PROFILE SELECTION
// Empty selects the existing flat /VOICE/V###.PCM layout ("Default").
// Named profiles live in /VOICE/<NAME>/ and are limited to 12 characters.
// =====================================================
#define VOICE_PROFILE_NAME_MAX 13
extern char voiceProfile[VOICE_PROFILE_NAME_MAX];

// =====================================================
// FANET RADIO ENABLE
// Turns the FANET radio (SX1262/HT-RA62, see Sx126xLink.h) fully on or
// off. OFF puts the chip itself into low-power sleep over SPI (no RX, no
// TX, no beacons) via Sx126xLink::setEnabled(), rather than just muting
// the software stack -- useful for RF-quiet bench testing. Applied at
// boot (setup(), main .ino) and immediately on change via
// setFanetEnabled() (main .ino) -- see Config > FANET in menu.cpp.
// Persisted, so it survives a reboot.
// =====================================================
extern bool fanetEnabled;

// =====================================================
// FANET MESSAGING ENABLE
// Turns FANET text messaging (Type 3 packets -- see Fanet.h/.cpp and
// FanetMessaging.h) on or off, independent of fanetEnabled above (which
// governs the radio itself). OFF means sendFanetMessagePreset() always
// fails and incoming messages are silently ignored (no banner, no
// tone) -- see FanetMessaging.h. Applied immediately on change via
// Connections > FANET Messaging in menu.cpp. Persisted, so it survives
// a reboot.
// =====================================================
extern bool fanetMessagingEnabled;

// =====================================================
// SCREEN ORIENTATION
// The case can be mounted either way up; this flips the display 180
// degrees to match, via u8g2.setDisplayRotation() (see
// applyScreenOrientation(), main .ino). "GPS Bottom" is the default and
// matches how the app has always shipped; "GPS Top" is for the case
// mounted the other way up. Applied at boot and immediately on change --
// see Config > Screen in menu.cpp. Persisted.
// =====================================================
enum ScreenOrientation { SCREEN_ORIENTATION_GPS_BOTTOM = 0,
                          SCREEN_ORIENTATION_GPS_TOP };

extern ScreenOrientation screenOrientation;

// =====================================================
// MAIN PAGE SELECTION
// Mirrors activePages[0] (menu.h/.ino) as a plain value rather than the
// Page enum itself, since Page is defined in menu.h and menu.h already
// includes this header -- storing the enum here would be circular.
// 0 = PAGE_PARAGLIDER, 1 = PAGE_PARAMOTOR. setup() (main .ino) and the
// Main Page Select handler (menu.cpp) are responsible for keeping
// activePages[0]/currentPage in sync with this value.
// =====================================================
extern uint8_t mainPageSelection;

// =====================================================
// PERSISTENCE (NVS, via the Preferences library, namespace "vario")
// loadSettings() reads every value on this page from flash, falling back
// to that value's compiled-in default (above) for any key that's never
// been written -- e.g. first boot after a fresh flash. Call once, early
// in the main .ino's setup(), before anything (buzzer volume, climb
// tone, etc.) reads these values.
//
// saveSettings() writes every value on this page to flash in one go.
// Call it after any single value changes (see the menu.cpp selection
// handlers and the mute toggle in the main .ino) -- simpler than a
// bespoke save function per setting, and NVS write endurance is a
// complete non-issue at menu-interaction frequency.
// =====================================================
void loadSettings();
void saveSettings();

#endif  // SETTINGS_H
