/**
 * DIY 24GHz ESP32 Softball Radar Gun (V6 Portrait Firmware)
 * Hardware Platform: Cheap Yellow Display (CYD) 2.8" ESP32-2432S028R
 * Radar Sensor: TR21M 24GHz Speed Radar Module
 * Orientation: PORTRAIT 240x320 Pixels
 *
 * Instructions: Place this file in your PlatformIO project's 'src' directory as 'main.cpp'.
 */

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <XPT2046_Touchscreen.h>
#include <FS.h>
#include <SD.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>

// --- Standard Adafruit GFX Custom Fonts ---
#include <Fonts/FreeSans9pt7b.h>
#include <Fonts/FreeSansOblique9pt7b.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include <Fonts/FreeSansBoldOblique12pt7b.h>
#include <Fonts/FreeSansBoldOblique18pt7b.h>

// --- FUNCTION PROTOTYPES (Required for PlatformIO) ---
void drawUI();
void processRadarData(String radarString);
void processTouch();
void queueAudioFile(String path);
void serviceAudio();
void stopAudioNow();
void queueSpeedAnnouncement(float speed);
float applyCosineMath(float rawSpeed);
uint8_t radarSensitivityByte();
void sendRadarFormat();
void sendRadarCalibration();
void configureRadarHardware();
void commitPeakReading();
void handleClear();
void handleRoot();
void handleApiLive();
void handleApiSessions();
void handleApiSession();
void handleApiDeleteHit();
void handleApiExport();
void handleApiRename();
void handleApiContinue();
void handleApiDeleteSession();
void handleApiLastSpeed();
void handleApiToggleSession();
void handleApiToggleUnit();
void handleApiCalib();
void handleApiSetCalib();
void handleApiReadRadar();
String radarReadbackDecoded();
void handleCaptivePortal();
void listSessionsFromSD();
void viewSessionData(String filename);
bool insertTopHit(float speed, float raw);
void rewriteActiveSessionFile();
void loadActiveSessionTopHits();
void pruneSessionsTo(int maxKeep);
void loadViewedSessionFromFile(String filename);
void rewriteSessionFile(String filename);
void deletePitchFromSession(int idx);
void clearAllPitchesInSession();
bool checkSdCardPresent();
void exportSessionToSD(String filename);
void sdBusClaim();
void sdBusRelease();
void exportSessionFileFromDisk(String filename);
void startWifiAP();

// --- Screen Routing State Enum ---
enum ScreenState {
  SCREEN_MAIN,
  SCREEN_OPTIONS,
  SCREEN_AUDIO_SETUP,
  SCREEN_CALIBRATION,
  SCREEN_AIM,
  SCREEN_SESSION_LIST,
  SCREEN_SESSION_VIEW
};
ScreenState currentScreen = SCREEN_MAIN;

bool onboardSpeakerEnabled = true;
// Radar sensitivity as a discrete LEVEL matching the TR21M manual's scale,
// sent to the module as-is. Range 1..15 (0x01..0x0F); SMALLER = MORE sensitive.
// Default 3 = the sweet spot found in testing (fewest false positives).
int calibrationSensitivity = 3;

// --- Verified CYD Screen Pins (using HSPI Bus) ---
#define TFT_MISO 12
#define TFT_MOSI 13
#define TFT_CLK  14
#define TFT_CS   15
#define TFT_DC   2
#define TFT_RST  -1
#define TFT_BL   21 

// --- Verified CYD Touchscreen Pins (using VSPI Bus) ---
#define XPT2046_IRQ  36
#define XPT2046_MOSI 32
#define XPT2046_MISO 39
#define XPT2046_CLK  25
#define XPT2046_CS   33

#define FLASH_CS 4

// --- CYD microSD card pins (its OWN dedicated SPI bus, separate from both
// the display (HSPI 12/13/14) and the touchscreen (25/32/39)). The SD slot
// will NOT respond if you try to reach it over the touch bus, which is the
// classic "SD.begin succeeds but card not detected" trap. ---
#define SD_CS    5
#define SD_SCK   18
#define SD_MISO  19
#define SD_MOSI  23
// SD bus speed. The reference CYD project (thelastoutpostworkshop) runs the
// card at 80MHz. If the card is flaky/unreadable, drop this to 40000000L or
// 20000000L -- some cards/wiring can't sustain 80MHz reliably.
#define SD_SPI_SPEED 80000000L

// Speaker / DAC Pin
#define SPEAKER_PIN 26

// Radar Module UART RX/TX
#define RADAR_RX_PIN 22  
#define RADAR_TX_PIN 27  

// --- Hardware Instantiation ---
SPIClass hspi(HSPI);
// Dedicated VSPI handle for the microSD card, per the proven CYD reference
// (SPIClass sd_spi(VSPI); SD.begin(SD_CS, sd_spi, speed, "/sd")). On this
// board the touchscreen also lives on VSPI, so the two can't both own the
// bus pins at once -- sdBusClaim()/sdBusRelease() re-point the bus per access
// and hand it back to the touch controller afterward.
SPIClass sd_spi(VSPI);
Adafruit_ILI9341 tft = Adafruit_ILI9341(&hspi, TFT_DC, TFT_CS, TFT_RST);
XPT2046_Touchscreen ts(XPT2046_CS, XPT2046_IRQ);
Preferences preferences;
WebServer server(80);
DNSServer dnsServer;

// --- Calibration and Session Variables ---
float speedMultiplier = 1.0f; 
int radarAngleOffset = 0;     
// Ignore any reading below this speed. Stored as a float in mph (the internal
// base unit) so the slider can step cleanly in EITHER mph or km/h without
// round-trip rounding drift. Display + stepping happen in the active unit.
float minDetectSpeed = 15.0f;

// Software speed OFFSET, added to every calibrated reading (after the cosine
// and the multiplier). Lets you trim the gun to a known reference -- e.g. a
// raw 16 reading with a +2 offset reports 18. Stored mph-base; shown/stepped
// in the active unit.
float speedOffset = 0.0f;

// PEAK HOLD: when a reading arrives we don't commit it immediately. We open a
// window (adjustable 1.0-4.0s) and keep only the HIGHEST speed seen in it, then
// commit that peak. This way the slow pitch the radar sees first doesn't win --
// the faster bat/exit speed that lands in the same window does.
int peakWindowMs = 2000;
// After a speed is committed, hold off starting the next reading until its
// call-out has finished AND this cool-down has elapsed, so consecutive pitches
// don't stack on top of each other. Adjustable 0..10s in the calibration menu.
int speedCooldownSec = 4;
unsigned long speedCooldownUntil = 0;

// AIM ASSIST: live raw reading (latest legit frame, ignores the min-speed gate)
// plus a held peak, used by the aim screen / phone aim tab to find on-axis.
float lastRawReading = 0.0f;
float aimPeak = 0.0f;

// Reject any reading above this as corrupt/merged UART junk (mph base).
#define MAX_VALID_SPEED_MPH 200.0f

// Set to 0 to compile out the 1Hz [DIAG] serial line entirely.
#define DIAG_ENABLED 1

// 1Hz diagnostics (reset every second after printing).
unsigned long diagFramesRx = 0;   // radar V+/V- frames parsed this window
unsigned long diagCommits  = 0;   // peaks committed this window
unsigned long diagMaxLoopUs = 0;  // worst loop() duration this window
float diagMaxSeen = 0;            // highest legit speed the radar reported this window (mph)
unsigned long diagJunk = 0;       // frames rejected by the 200mph sanity ceiling
unsigned long diagLastMs = 0;
bool peakHoldActive = false;
float peakHoldSpeed = 0.0f;
float peakHoldRaw = 0.0f;
unsigned long peakHoldStartMs = 0;
float lastRecordedSpeed = 0.0f;
bool isKmhMode = false;       
bool isSessionActive = true;  

// Multi-Session Tracking
int currentSessionId = 1;
String activeSessionFile = "";
String viewingSessionFile = ""; 

int sessionCount = 0;
float sessionSum = 0;
float sessionAverage = 0;
float sessionMax = 0;
unsigned long speedSeq = 0;   // increments each new reading; phone polls this

// Internal Session List Buffer
String sessionFiles[5];
int numSessionFiles = 0;

// Capped storage: each session file holds only the N fastest hits, and only the
// last few session files are kept (oldest auto-deleted on a new session). Keeps
// LittleFS from ever filling. The phone keeps the full live history for export.
#define MAX_SESSION_HITS 20
#define MAX_SESSIONS_KEPT 3
float topSpeeds[MAX_SESSION_HITS];   // sorted DESC, mph base
float topRaws[MAX_SESSION_HITS];
int   topCount = 0;

// Storage state
bool sdMounted = false;

// Per-pitch session viewer state
#define MAX_PITCHES_PER_SESSION 200
float viewedPitchSpeeds[MAX_PITCHES_PER_SESSION];
float viewedPitchRaw[MAX_PITCHES_PER_SESSION];
String viewedPitchUnits[MAX_PITCHES_PER_SESSION];
int viewedPitchCount = 0;
// Stats for the session currently OPEN in the viewer (CYD session view + the
// phone's session view). Kept separate from the active-recording session stats
// so deleting a hit recomputes the right numbers without corrupting the other.
float viewedAverage = 0;
float viewedMax = 0;
int sessionViewPage = 0;
const int ROWS_PER_PAGE = 4;
String sessionExportStatus = "";
bool sessionPendingExport = false;
String pendingExportFile = "";
unsigned long lastSdCheckMs = 0;
bool wifiActive = true;   // softAP is brought up in setup() and stays up

// Audio Files Speech Announcement Buffers
String audioPlayQueue[32];
int queueHead = 0;

// RAM staging buffer: each spoken-number WAV is read fully into here, the SD
// bus is released, THEN we stream from RAM. This prevents SD reads from
// contending with speaker playback over the shared SPI bus.
// 32KB ~= 2.6s of 12.5kHz 8-bit audio, longer than any single number word.
#define WAV_RAM_BUF_SIZE 32768
uint8_t wavRamBuf[WAV_RAM_BUF_SIZE];
int queueTail = 0;

// Non-blocking playback state. Instead of playing a whole file in one blocking
// loop (which froze the radar reader + web + touch for seconds), we output a
// small CHUNK of samples per loop() pass and keep our place between passes.
size_t wavLen = 0;      // valid audio bytes loaded for the current file
size_t wavPos = 0;      // next sample to output
bool   wavPlaying = false;
#define AUDIO_CHUNK_SAMPLES 192   // ~15ms of audio per loop pass at 80us/sample

void queueAudioFile(String path) {
  audioPlayQueue[queueTail] = path;
  queueTail = (queueTail + 1) % 32;
}

// Hard mute: silence the speaker immediately and drop everything queued, so a
// mid-announcement mute really does shut up and stops all audio work.
void stopAudioNow() {
  wavPlaying = false;
  wavPos = 0;
  wavLen = 0;
  queueHead = queueTail;          // discard anything still queued
  dacWrite(SPEAKER_PIN, 0);       // park the DAC low (no DC hum)
}

// Service audio a CHUNK at a time. Called every loop() pass. Never blocks for
// more than ~15ms, so the radar reader / web / touch keep running between
// chunks. When muted it does nothing (and clears any leftover playback).
void serviceAudio() {
  if (!onboardSpeakerEnabled) {                 // muted: no audio processing at all
    if (wavPlaying || queueHead != queueTail) stopAudioNow();
    return;
  }

  // Idle + something queued -> load the next word into RAM (brief SD read).
  if (!wavPlaying && queueHead != queueTail) {
    String path = audioPlayQueue[queueHead];
    queueHead = (queueHead + 1) % 32;
    if (!sdMounted) { Serial.println("[AUDIO] Skipped '" + path + "': no SD."); return; }
    sdBusClaim();
    File wavFile = SD.open(path);
    if (!wavFile) { Serial.println("[AUDIO] Not found: " + path); sdBusRelease(); return; }
    uint8_t hdr[44];
    wavFile.read(hdr, 44);                       // skip 44-byte WAV header
    wavLen = wavFile.read(wavRamBuf, WAV_RAM_BUF_SIZE);
    wavFile.close();
    sdBusRelease();
    wavPos = 0;
    wavPlaying = (wavLen > 0);
  }

  // Output one bounded chunk; resume here next pass.
  if (wavPlaying) {
    size_t end = wavPos + AUDIO_CHUNK_SAMPLES;
    if (end > wavLen) end = wavLen;
    for (; wavPos < end; wavPos++) {
      dacWrite(SPEAKER_PIN, wavRamBuf[wavPos]);
      delayMicroseconds(80);
    }
    if (wavPos >= wavLen) wavPlaying = false;     // file done -> next word next pass
  }
}

void queueSpeedAnnouncement(float speed) {
  int integerPart = (int)speed;
  // Round the single decimal digit, carrying into the integer if it rounds to 10.
  int decimalPart = (int)((speed - integerPart) * 10.0f + 0.5f);
  if (decimalPart >= 10) { integerPart += 1; decimalPart = 0; }

  bool spokeInteger = false;

  // Hundreds: 100/200/300 -> "one/two/three hundred"
  if (integerPart >= 100) {
    int hundreds = integerPart / 100;
    queueAudioFile("/" + String(hundreds) + "00.wav");
    integerPart %= 100;
    spokeInteger = true;
  }

  // Tens/units, with proper teen handling.
  if (integerPart >= 20) {
    int tens = (integerPart / 10) * 10;          // 20,30,...,90
    queueAudioFile("/" + String(tens) + ".wav");
    integerPart %= 10;
    if (integerPart > 0) queueAudioFile("/" + String(integerPart) + ".wav"); // 1-9
    spokeInteger = true;
  } else if (integerPart >= 10) {
    // 10-19 are single words: ten, eleven, ... nineteen
    queueAudioFile("/" + String(integerPart) + ".wav");
    spokeInteger = true;
  } else if (integerPart >= 1) {
    queueAudioFile("/" + String(integerPart) + ".wav"); // 1-9
    spokeInteger = true;
  }

  // Only say "zero" when the WHOLE integer part is zero (e.g. "zero point five"),
  // never after a clean hundred like 300 ("three hundred", not "...hundred zero").
  if (!spokeInteger) {
    queueAudioFile("/zero.wav");
  }

  queueAudioFile("/point.wav");
  queueAudioFile("/" + String(decimalPart) + ".wav");  // 0-9

  if (isKmhMode) queueAudioFile("/kmh.wav");
  else queueAudioFile("/mph.wav");
}

// ===========================================================================
//  RADAR-SIDE CALIBRATION
//  The TR21M takes its settings over UART as 0x43 0x46 [func] [b1] [b2] [b3]
//  0x0D 0x0A. We push the calibration values to the MODULE rather than only
//  massaging numbers in software, so the radar itself does the filtering.
//
//  Function 0x02 = output format: [direction] [frames/sec] [unit]
//  Function 0x01 = detection:     [min speed] [angle]      [sensitivity]
//
//  IMPORTANT: the exact byte encodings (especially the sensitivity scale and
//  whether min-speed is mph or km/h) come from your TR21M manual. The mappings
//  below are a sensible starting point built from your configureRadarHardware
//  values -- verify against the manual and tweak radarSensitivityByte() / the
//  min-speed unit if detection behaves unexpectedly.
// ===========================================================================

// The sensitivity slider is a direct LEVEL (1..15 = 0x01..0x0F) matching the
// manual, sent to the module verbatim (clamped to the valid range).
uint8_t radarSensitivityByte() {
  int lvl = calibrationSensitivity;
  if (lvl < 1) lvl = 1;
  if (lvl > 15) lvl = 15;
  return (uint8_t)lvl;
}

// Function 0x02: output format. Direction 0x00 = both approaching/departing,
// frames 0x00 = ~22fps, unit 0x01 = mph. This is fixed (not slider-driven).
void sendRadarFormat() {
  uint8_t cmd[] = {0x43, 0x46, 0x02, 0x00, 0x00, 0x01, 0x0D, 0x0A};
  Serial2.write(cmd, sizeof(cmd));
  Serial2.flush();
  Serial.println("[RADAR] Sent format: both-dir, 22fps, mph (43 46 02 00 00 01).");
}

// Function 0x01: push the current MIN SPEED / ANGLE / SENSITIVITY sliders to
// the module. Called at boot and whenever one of those sliders changes.
// (VELOCITY BIAS stays software-only -- the radar has no output-multiplier.)
void sendRadarCalibration() {
  uint8_t minByte = (uint8_t)constrain((int)(minDetectSpeed + 0.5f), 0, 255);
  uint8_t angByte = (uint8_t)constrain(radarAngleOffset, 0, 255);
  uint8_t senByte = radarSensitivityByte();
  uint8_t cmd[] = {0x43, 0x46, 0x01, minByte, angByte, senByte, 0x0D, 0x0A};
  Serial2.write(cmd, sizeof(cmd));
  Serial2.flush();
  Serial.printf("[RADAR] Sent calib: min=%u angle=%u sens=0x%02X\n",
                (unsigned)minByte, (unsigned)angByte, (unsigned)senByte);
}

// Helper: pull the 2 hex chars following a token (e.g. "X3:") and return as int.
static int hexAfterToken(String &s, const char *token) {
  int i = s.indexOf(token);
  if (i < 0) return -1;
  i += strlen(token);
  while (i < (int)s.length() && s[i] == ' ') i++;        // skip any spaces
  String v = "";
  while (i < (int)s.length() && v.length() < 2) {        // read up to 2 hex digits
    char c = s[i];
    bool isHex = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
    if (!isHex) break;
    v += c; i++;
  }
  if (v.length() == 0) return -1;
  return (int)strtol(v.c_str(), NULL, 16);
}

// Ask the module what it's actually set to (func 0x07, standard-protocol query),
// read the reply, and decode it into the app's own framing. Briefly blocks
// (~0.6s) -- only ever called from a manual button, never the hot path.
String radarReadbackDecoded() {
  while (Serial2.available()) Serial2.read();                 // drain pending frames
  uint8_t q[] = {0x43, 0x46, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  Serial2.write(q, sizeof(q));
  Serial2.flush();

  String resp = "";
  unsigned long t0 = millis();
  while (millis() - t0 < 600) {
    while (Serial2.available()) resp += (char)Serial2.read();
    if (resp.indexOf("X0:") >= 0) break;                     // last field -> X6 is fully in
    if (resp.length() > 1500) break;
  }

  int x1 = hexAfterToken(resp, "X1:");
  if (x1 < 0) return "";                                      // no readable reply
  int x2 = hexAfterToken(resp, "X2:");
  int x3 = hexAfterToken(resp, "X3:");
  int x4 = hexAfterToken(resp, "X4:");
  int x5 = hexAfterToken(resp, "X5:");
  int x6 = hexAfterToken(resp, "X6:");

  // The min-speed byte is whatever we sent (mph-base in this firmware), so show
  // it in the active unit to match the slider. Everything else is 1:1.
  float minDisp = isKmhMode ? x1 * 1.60934f : (float)x1;
  String out = "Min speed: " + String((int)(minDisp + 0.5f)) + (isKmhMode ? " km/h" : " mph") + "\n";
  out += "Angle: " + String(x2) + " deg\n";
  out += "Sensitivity: Lv " + String(x3) + "\n";
  String dir = (x4 == 0) ? "Both" : (x4 == 1) ? "Toward" : (x4 == 2) ? "Away" : "?";
  out += "Direction: " + dir + "\n";
  String fps = (x5 == 0) ? "~22 fps" : (x5 == 1) ? "~11 fps" : ("~" + String(22 >> x5) + " fps");
  out += "Frame rate: " + fps + "\n";
  // Unit the radar outputs in. This firmware always configures mph, so anything
  // other than a clear km/h or m/s reads back as MPH (never a bare "?").
  String un = (x6 == 0) ? "KM/H" : (x6 == 2) ? "m/s" : "MPH";
  out += "Unit: " + un;
  return out;
}

// Configure the module from scratch: output format + current calibration.
// Used at boot (pushes your saved sliders to the radar) and by the calibration
// RESET button (after restoring default slider values).
void configureRadarHardware() {
  Serial.println("[RADAR] Configuring module...");
  sendRadarFormat();
  delay(50);
  sendRadarCalibration();
  delay(50);
}

float applyCosineMath(float rawSpeed) {
  if (radarAngleOffset <= 0) return rawSpeed * speedMultiplier;
  float rad = radarAngleOffset * (PI / 180.0f);
  float cosineValue = cos(rad);
  if (cosineValue < 0.15f) return rawSpeed * speedMultiplier; 
  return (rawSpeed / cosineValue) * speedMultiplier;
}

// ---------------------------------------------------------------------------
//  PHONE COMPANION WEB APP
//  Served over the CYD's WiFi softAP. A single-page app that shows the live
//  speed, max/avg, and the recorded sessions (tap a session to see its hits).
//  "Voice Recite" uses the PHONE's own speech synthesis to announce each new
//  speed in a natural voice using the phone's own speech synthesis -- no SD
//  audio or onboard speaker needed.
// ---------------------------------------------------------------------------
void handleRoot() {
  // Page is served from flash (PROGMEM raw literal) to keep it out of RAM.
  static const char PAGE[] PROGMEM = R"HTMLPAGE(<!DOCTYPE html>
<html lang="en"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>ball.statistics</title>
<style>
*{box-sizing:border-box;margin:0;padding:0;-webkit-tap-highlight-color:transparent}
body{font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif;background:#fafafa;color:#18181b;padding:clamp(14px,3vw,30px);max-width:min(680px,100%);margin:0 auto}
.top{display:flex;justify-content:space-between;align-items:center;margin-bottom:14px}
.brand{font-family:ui-monospace,Menlo,Consolas,monospace;font-weight:600;font-size:15px;letter-spacing:.5px}
.ap{font-size:12px;color:#52525b;display:flex;align-items:center;gap:5px}
.ap b{color:#18181b}
.panel{background:#000;border-radius:14px;padding:clamp(20px,4vw,40px) 16px;text-align:center;color:#fff;margin-bottom:14px}
.panel .lbl{font-size:clamp(11px,2.4vw,15px);letter-spacing:2px;color:#a1a1aa;font-weight:700}
.panel .big{font-size:clamp(42px,11vw,140px);font-weight:800;font-style:italic;line-height:1.05;margin:6px 0 2px}
.panel .unit{font-size:clamp(13px,3vw,22px);color:#d4d4d8;letter-spacing:1px}
.accent{width:42px;height:5px;background:#ef4444;border-radius:3px;margin:8px auto 0}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin-bottom:14px}
.card{background:#fff;border:1.5px solid #18181b;border-radius:12px;padding:14px}
.card h4{font-size:11px;letter-spacing:1px;color:#52525b}
.card .v{font-size:clamp(26px,5.5vw,46px);font-weight:700;color:#ef4444;margin-top:4px}
.voice{background:#fff;border:1.5px solid #e4e4e7;border-radius:12px;padding:14px;display:flex;align-items:center;justify-content:space-between;margin-bottom:14px}
.voice .l{display:flex;align-items:center;gap:10px}
.voice .t b{display:block;font-size:14px}
.voice .t span{font-size:11px;color:#71717a;letter-spacing:.5px}
.sw{width:48px;height:28px;border-radius:20px;background:#d4d4d8;position:relative;cursor:pointer;transition:.2s;flex:0 0 auto}
.sw.on{background:#ef4444}
.sw i{position:absolute;top:3px;left:3px;width:22px;height:22px;border-radius:50%;background:#fff;transition:.2s}
.sw.on i{left:23px}
.sec{background:#fff;border:1.5px solid #e4e4e7;border-radius:12px;padding:14px}
.sec .hd{display:flex;justify-content:space-between;align-items:center;font-size:11px;letter-spacing:1px;color:#52525b;font-weight:700;margin-bottom:8px}
.row{display:flex;justify-content:space-between;align-items:center;padding:11px 8px;border-radius:8px;cursor:pointer}
.row:active{background:#f4f4f5}
.row+.row{border-top:1px solid #f1f1f3}
.row .a{font-size:13px;color:#3f3f46}.row .a b{color:#18181b}
.row .b{font-size:14px;font-weight:700;color:#18181b}
.row .chev{color:#a1a1aa;margin-left:6px}
.empty{color:#a1a1aa;font-size:13px;text-align:center;padding:14px}
.back{font-size:13px;color:#ef4444;font-weight:600;cursor:pointer;display:inline-flex;align-items:center;gap:4px;margin-bottom:4px}
.hit{display:flex;align-items:center;justify-content:space-between;padding:10px 8px;font-size:14px}
.hit+.hit{border-top:1px solid #f1f1f3}.hit .n{color:#71717a}.hit b{color:#18181b}
.exp{display:inline-block;margin:10px 0 6px;padding:7px 12px;background:#18181b;color:#fff;border-radius:8px;font-size:12px;font-weight:600;text-decoration:none}
.exp:active{background:#3f3f46}
.del{color:#ef4444;font-size:15px;font-weight:700;padding:2px 8px;cursor:pointer;border-radius:6px}
.del:active{background:#fee2e2}
.panel{cursor:pointer;position:relative}
.hint{font-size:clamp(10px,2.2vw,13px);color:#a1a1aa;letter-spacing:1px;margin-top:8px}
.exp-btn{position:absolute;top:12px;right:12px;width:34px;height:34px;border-radius:9px;background:rgba(255,255,255,.12);color:#fff;display:flex;align-items:center;justify-content:center;font-size:17px;line-height:1;cursor:pointer}
.exp-btn:active{background:rgba(255,255,255,.28)}
#focus{position:fixed;inset:0;background:#000;color:#fff;display:none;flex-direction:column;align-items:center;justify-content:center;z-index:999;cursor:pointer;text-align:center;padding:20px;overflow:hidden}
#focus.on{display:flex}
#focus .fbig{font-size:clamp(72px,26vw,340px);font-weight:800;font-style:italic;line-height:.92;max-width:100%}
#focus .funit{font-size:clamp(22px,7vw,72px);color:#d4d4d8;letter-spacing:3px;margin-top:6px}
#focus .fx{position:absolute;top:18px;right:22px;font-size:13px;color:#71717a;letter-spacing:2px}
.sessbtn{width:100%;border:none;border-radius:12px;padding:15px;font-size:15px;font-weight:700;color:#fff;letter-spacing:.5px;cursor:pointer;margin-bottom:14px}
.sessbtn.start{background:#22c55e}
.sessbtn.end{background:#ef4444}
.sessbtn:active{opacity:.85}
.gear{width:34px;height:34px;border-radius:9px;background:#18181b;color:#fff;display:flex;align-items:center;justify-content:center;font-size:18px;cursor:pointer}
.gear:active{background:#3f3f46}
.crow{display:flex;justify-content:space-between;align-items:center;padding:13px 6px}
.crow+.crow{border-top:1px solid #f1f1f3}
.crow .cl{font-size:14px;color:#3f3f46}
.crow .cc{display:flex;align-items:center;gap:12px}
.crow .cc button{width:36px;height:36px;border-radius:8px;border:1.5px solid #e4e4e7;background:#fff;font-size:19px;font-weight:700;cursor:pointer;color:#18181b;line-height:1}
.crow .cc button:active{background:#f4f4f5}
.crow .cc b{min-width:66px;text-align:center;font-size:15px}
.rstat{padding:12px 6px;font-size:14px;color:#3f3f46}
.rstat b{color:#18181b}
.rbtns{display:flex;gap:8px;padding:2px 6px 12px}
.rbtns button{flex:1;padding:11px;border-radius:9px;border:1.5px solid #18181b;background:#18181b;color:#fff;font-weight:700;font-size:14px;cursor:pointer}
.rbtns .rclr{background:#fff;color:#ef4444;border-color:#fca5a5}
.rrow{display:flex;justify-content:space-between;align-items:center;padding:11px 6px}
.rrow+.rrow{border-top:1px solid #f1f1f3}
.rrow .ri{color:#a1a1aa;font-size:13px;width:42px}
.rrow b{font-size:16px;color:#18181b}
.rrow .rt{color:#a1a1aa;font-size:12px}
.rempty{padding:26px 10px;color:#a1a1aa;font-size:14px;text-align:center;line-height:1.5}
.tabs{display:flex;gap:6px;padding:6px 4px 10px}
.tab{flex:1;text-align:center;padding:9px;border-radius:9px;background:#f4f4f5;color:#71717a;font-size:13px;font-weight:600;cursor:pointer}
.tab.on{background:#18181b;color:#fff}
.aimbox{text-align:center;padding:12px 6px 6px}
.aimlbl{color:#a1a1aa;font-size:12px;letter-spacing:.1em}
.aimbig{font-size:64px;font-weight:800;line-height:1.1;color:#18181b}
.aimu{color:#a1a1aa;font-size:13px}
.aimpk{margin-top:12px;color:#ef4444;font-size:18px;font-weight:700}
.aimrst{margin-top:14px;padding:10px 18px;border-radius:9px;border:1.5px solid #e4e4e7;background:#fff;font-weight:700;cursor:pointer;color:#18181b}
.aimhint{margin-top:14px;color:#a1a1aa;font-size:12px;line-height:1.5}
.popup{position:fixed;inset:0;background:rgba(0,0,0,.55);display:none;align-items:center;justify-content:center;z-index:50}
.popinner{background:#18181b;color:#fff;border-radius:14px;padding:18px 22px;min-width:220px;box-shadow:0 10px 40px rgba(0,0,0,.5)}
.poptitle{color:#60a5fa;font-size:12px;letter-spacing:.08em;margin-bottom:8px}
.popinner pre{font:15px/1.55 ui-monospace,monospace;margin:0;white-space:pre-wrap}
@media(min-width:700px){
.brand{font-size:18px}
.card{padding:20px}.card h4{font-size:12px}
.voice{padding:18px}.sec{padding:18px}
.sessbtn{padding:18px;font-size:17px}
.row .a{font-size:15px}.row .b{font-size:16px}
.hit{font-size:16px}
}
</style></head><body>
<div class="top"><div class="brand">ball.statistics</div>
<div style="display:flex;align-items:center;gap:10px">
<div class="ap">&#128246; <b>RADAR-AP</b></div>
<div class="gear" onclick="exportToggle()" title="Recorded hits">&#11015;</div>
<div class="gear" onclick="settingsToggle()" title="Settings">&#9881;</div>
</div></div>

<div class="panel" onclick="toggleUnit()">
<div class="exp-btn" onclick="event.stopPropagation();focusOn()">&#10530;</div>
<div class="lbl">LIVE EXIT SPEED</div>
<div class="big" id="spd">--</div>
<div class="unit" id="unit">MPH</div>
<div class="accent"></div>
<div class="hint">TAP TO SWITCH MPH / KM&#183;H</div>
</div>

<button class="sessbtn start" id="sessbtn" onclick="toggleSession()">START SESSION</button>

<div class="grid">
<div class="card"><h4>MAX VELO</h4><div class="v" id="max">--</div></div>
<div class="card"><h4>AVG SPEED</h4><div class="v" id="avg">--</div></div>
</div>

<div class="voice">
<div class="l">&#128266;<div class="t"><b>Voice Recite</b><span>ANNOUNCE SPEEDS VIA PHONE</span></div></div>
<div class="sw" id="sw" onclick="tog()"><i></i></div>
</div>

<div id="view"></div>

<div id="focus" onclick="focusOff()">
<div class="fx">TAP TO EXIT</div>
<div class="fbig" id="fspd">--</div>
<div class="funit" id="funit">MPH</div>
</div>
<script>
var voice=false,lastSeq=-1,unit="MPH",activeFile="",inited=false,shownHits=0,calibViewing=false;
function tog(){voice=!voice;document.getElementById('sw').classList.toggle('on',voice);
 if(voice){var u=new SpeechSynthesisUtterance('Voice on');speechSynthesis.speak(u);}}
function say(n){if(!voice)return;
 var whole=Math.floor(n), dec=Math.round((n-whole)*10);
 if(dec>=10){whole+=1;dec=0;}
 var t=whole+' point '+dec+(unit=='KM_H'?' kilometers per hour':' miles per hour');
 var u=new SpeechSynthesisUtterance(t);u.rate=1;speechSynthesis.speak(u);}
function toggleUnit(){fetch('/api/toggleunit').then(r=>r.json()).then(d=>{unit=d.unit;live();}).catch(e=>{});}
function focusOn(){document.getElementById('focus').classList.add('on');live();}
function focusOff(){document.getElementById('focus').classList.remove('on');}
var calib=null;
var panelKind='';        // '', 'settings', 'export'
var settingsTab='calib'; // 'calib' or 'aim' within the settings panel
var aimPeakVal=0;
function closePanel(){panelKind='';calibViewing=false;settingsTab='calib';sessions();}
function settingsToggle(){if(panelKind=='settings'){closePanel();}else{panelKind='settings';calibViewing=true;settingsTab='calib';openSettings();}}
function exportToggle(){if(panelKind=='export'){closePanel();}else{panelKind='export';calibViewing=true;exportOpen();}}
function setTab(t){settingsTab=t;openSettings();}
function openSettings(){curFile="";if(settingsTab=='calib'){calibOpen();}else{aimPeakVal=0;renderAim();}}
function tabBar(){return '<div class="tabs"><span class="tab'+(settingsTab=='calib'?' on':'')+'" onclick="setTab(\'calib\')">Calibration</span><span class="tab'+(settingsTab=='aim'?' on':'')+'" onclick="setTab(\'aim\')">Aim Assist</span></div>';}
function calibOpen(){calibViewing=true;curFile="";fetch('/api/calib').then(r=>r.json()).then(d=>{calib=d;renderCalib();}).catch(e=>{});}
function closeCalib(){closePanel();}
function calibSet(k,v){fetch('/api/setcalib?k='+k+'&v='+v).then(r=>r.json()).then(d=>{calib=d;renderCalib();}).catch(e=>{});}
// ---- aim assist tab: live raw reading + held peak, polled fast while open ----
function renderAim(){
 var h='<div class="sec"><div class="hd"><span>SETTINGS</span><span class="back" onclick="closePanel()">&#10005; Close</span></div>';
 h+=tabBar();
 h+='<div class="aimbox"><div class="aimlbl">LIVE</div><div class="aimbig" id="aimlive">0.0</div><div class="aimu" id="aimunit">MPH</div>';
 h+='<div class="aimpk">PEAK <b id="aimpeak">0.0</b></div>';
 h+='<button class="aimrst" onclick="aimReset()">Reset peak</button>';
 h+='<div class="aimhint">Sweep the gun until PEAK stops rising &mdash; that\'s on-axis.</div></div></div>';
 document.getElementById('view').innerHTML=h;
}
function aimReset(){aimPeakVal=0;var pe=document.getElementById('aimpeak');if(pe)pe.textContent='0.0';}
setInterval(function(){
 if(panelKind=='settings'&&settingsTab=='aim'){
  fetch('/api/live').then(r=>r.json()).then(d=>{
   var raw=d.raw||0,u=d.unit=='KM_H'?'KM/H':'MPH';
   if(raw>aimPeakVal)aimPeakVal=raw;
   var le=document.getElementById('aimlive');if(le)le.textContent=raw.toFixed(1);
   var pe=document.getElementById('aimpeak');if(pe)pe.textContent=aimPeakVal.toFixed(1);
   var ue=document.getElementById('aimunit');if(ue)ue.textContent=u;
  }).catch(e=>{});
 }
},200);
// ---- read-back popup ----
function readRadar(){fetch('/api/readradar').then(r=>r.json()).then(d=>{showPopup(d.ok?d.text:'No reply from the radar.');}).catch(e=>{showPopup('Read failed.');});}
function showPopup(txt){var p=document.getElementById('popup');if(!p){p=document.createElement('div');p.id='popup';p.className='popup';document.body.appendChild(p);}
 p.innerHTML='<div class="popinner"><div class="poptitle">RADAR SETTINGS</div><pre>'+txt+'</pre></div>';p.style.display='flex';
 clearTimeout(window._popt);window._popt=setTimeout(function(){p.style.display='none';},2500);}

// ---- phone-side full recorder (keeps every hit it sees while connected) ----
var recHits=[];
try{recHits=JSON.parse(localStorage.getItem('recHits')||'[]');}catch(e){recHits=[];}
function recordHit(s,u){recHits.push({s:s,u:u,t:Date.now()});try{localStorage.setItem('recHits',JSON.stringify(recHits));}catch(e){}if(panelKind=='export')exportOpen();}
function clearRec(){if(!confirm('Clear all recorded hits stored on this phone?'))return;recHits=[];try{localStorage.removeItem('recHits');}catch(e){}exportOpen();}
function recStats(){var n=recHits.length,mx=0,sum=0;for(var i=0;i<n;i++){if(recHits[i].s>mx)mx=recHits[i].s;sum+=recHits[i].s;}return{n:n,mx:mx,avg:n?sum/n:0};}
function exportOpen(){curFile="";var st=recStats();
 var h='<div class="sec"><div class="hd"><span>RECORDED HITS</span><span class="back" onclick="closePanel()">&#10005; Close</span></div>';
 h+='<div class="rstat"><b>'+st.n+'</b> hits &middot; avg <b>'+st.avg.toFixed(1)+'</b> &middot; max <b>'+st.mx.toFixed(1)+'</b></div>';
 h+='<div class="rbtns"><button onclick="exportImg(0)">Save PNG</button><button onclick="exportImg(1)">Save JPG</button><button class="rclr" onclick="clearRec()">Clear</button></div>';
 if(st.n==0){h+='<div class="rempty">No hits recorded yet. Keep this page open while you play and every hit is saved here.</div>';}
 else{for(var i=recHits.length-1;i>=0;i--){var x=recHits[i];h+='<div class="rrow"><span class="ri">#'+(i+1)+'</span><b>'+x.s.toFixed(1)+' '+x.u+'</b><span class="rt">'+new Date(x.t).toLocaleTimeString()+'</span></div>';}}
 h+='</div>';document.getElementById('view').innerHTML=h;
}
function exportImg(jpg){var st=recStats(),n=recHits.length;
 var W=540,pad=26,lh=30,head=140,H=head+n*lh+pad;if(H<320)H=320;
 var c=document.createElement('canvas');c.width=W;c.height=H;var x=c.getContext('2d');
 x.fillStyle='#ffffff';x.fillRect(0,0,W,H);
 x.fillStyle='#18181b';x.font='bold 28px sans-serif';x.fillText('ball.statistics',pad,46);
 x.fillStyle='#71717a';x.font='13px sans-serif';x.fillText(new Date().toLocaleString(),pad,70);
 x.fillStyle='#ef4444';x.font='bold 20px sans-serif';
 x.fillText('hits '+st.n+'      avg '+st.avg.toFixed(1)+'      max '+st.mx.toFixed(1),pad,104);
 x.strokeStyle='#e4e4e7';x.beginPath();x.moveTo(pad,head-16);x.lineTo(W-pad,head-16);x.stroke();
 for(var i=0;i<n;i++){var hh=recHits[i],y=head+i*lh;
  x.fillStyle='#a1a1aa';x.font='14px sans-serif';x.fillText('#'+(i+1),pad,y);
  x.fillStyle='#18181b';x.font='bold 18px sans-serif';x.fillText(hh.s.toFixed(1)+' '+hh.u,pad+56,y);
  x.fillStyle='#a1a1aa';x.font='13px sans-serif';x.fillText(new Date(hh.t).toLocaleTimeString(),W-pad-120,y);}
 var url=c.toDataURL(jpg?'image/jpeg':'image/png',0.92);
 var a=document.createElement('a');a.href=url;a.download='ballstats.'+(jpg?'jpg':'png');document.body.appendChild(a);a.click();a.remove();
}
function crow(lbl,k,val,step,dec,suf){
 var disp=(dec>0)?Number(val).toFixed(dec):Math.round(val);
 var lo=(Number(val)-step).toFixed(2), hi=(Number(val)+step).toFixed(2);
 return '<div class="crow"><span class="cl">'+lbl+'</span><span class="cc">'+
  '<button onclick="calibSet(\''+k+'\','+lo+')">&minus;</button>'+
  '<b>'+disp+(suf||'')+'</b>'+
  '<button onclick="calibSet(\''+k+'\','+hi+')">+</button></span></div>';
}
function renderCalib(){var d=calib;if(!d)return;var u=d.unit;
 var h='<div class="sec"><div class="hd"><span>SETTINGS</span><span class="back" onclick="closePanel()">&#10005; Close</span></div>';
 h+=tabBar();
 h+=crow('speed offset','off',d.off,1,0,' '+u);
 h+=crow('radar sens (level)','sens',d.sens,1,0,'');
 h+=crow('pitch angle','ang',d.ang,5,0,'&deg;');
 h+=crow('min speed','min',d.min,2,0,' '+u);
 h+=crow('window','win',d.win,0.5,1,'s');
 h+=crow('cool down','cool',d.cool,1,0,'s');
 h+='<div class="rbtns"><button onclick="readRadar()">Read radar settings</button></div>';
 h+='</div>';
 document.getElementById('view').innerHTML=h;
}
function toggleSession(){fetch('/api/togglesession').then(r=>r.json()).then(d=>{
 activeFile=d.active?(d.file||""):"";
 if(d.active&&d.file){curFile=d.file;open1(d.file);}   // opened the new live session
 else{curFile="";sessions();}                           // ended -> back to list
 live();
}).catch(e=>{});}
function live(){fetch('/api/live').then(r=>r.json()).then(d=>{
 unit=d.unit;document.getElementById('unit').textContent=d.unit=='KM_H'?'KM/H':'MPH';
 document.getElementById('spd').textContent=d.speed.toFixed(1);
 document.getElementById('fspd').textContent=d.speed.toFixed(1);
 document.getElementById('funit').textContent=d.unit=='KM_H'?'KM/H':'MPH';
 document.getElementById('max').textContent=d.max.toFixed(1)+' '+(d.unit=='KM_H'?'KM/H':'MPH');
 document.getElementById('avg').textContent=d.avg.toFixed(1)+' '+(d.unit=='KM_H'?'KM/H':'MPH');
 activeFile=d.activeFile||"";
 var sb=document.getElementById('sessbtn');
 if(d.active){sb.textContent='END SESSION';sb.className='sessbtn end';}
 else{sb.textContent='START SESSION';sb.className='sessbtn start';}
 var newData=(d.seq!=lastSeq);
 if(newData){if(lastSeq!=-1&&d.speed>0){say(d.speed);recordHit(d.speed,d.unit=='KM_H'?'KM/H':'MPH');}lastSeq=d.seq;}
 if(!inited){inited=true; if(activeFile)open1(activeFile); else sessions();}
 else if(newData && curFile && curFile==activeFile){liveRefresh();}
}).catch(e=>{});}
function esc(s){return s.replace(/[^a-zA-Z0-9_.\-]/g,'');}
var curFile="";
function sessions(){fetch('/api/sessions').then(r=>r.json()).then(d=>{
 var h='<div class="sec"><div class="hd"><span>RECORDED SESSIONS</span><span>COUNT: '+d.length+'</span></div>';
 if(d.length==0)h+='<div class="empty">No sessions recorded yet.</div>';
 d.forEach(s=>{var badge=s.active?' <span style="color:#16a34a;font-weight:700">&#9679; LIVE</span>':'';
  h+='<div class="row" onclick="open1(\''+esc(s.file)+'\')"><div class="a"><b>'+s.name+'</b>'+badge+'<br>'+s.count+' pitches</div><div style="display:flex;align-items:center"><span class="b">'+s.avg.toFixed(1)+'</span><span class="chev">&#8250;</span></div></div>';});
 h+='</div>';document.getElementById('view').innerHTML=h;curFile="";});}
function hitRow(v,i,u){return '<div class="hit"><span class="n">#'+(i+1)+'</span><span style="flex:1;text-align:right;margin-right:10px"><b>'+v.toFixed(1)+' '+u+'</b></span><span class="del" onclick="delHit('+i+')">&#10005;</span></div>';}
function render(d){
 var u=(d.unit=='KM_H'?'KM/H':'MPH'); var isA=d.active;
 var h='<div class="sec"><span class="back" onclick="sessions()">&#8249; Back to sessions</span>';
 h+='<div class="hd" style="margin-top:8px"><span>'+d.name+(isA?' <span style="color:#16a34a">&#9679; LIVE</span>':'')+'</span><span id="savg">AVG '+d.avg.toFixed(1)+'</span></div>';
 h+='<div><span class="exp" onclick="rename1()">&#9998; Rename</span> ';
 if(!isA)h+='<span class="exp" onclick="cont1()">&#9654; Continue</span> ';
 h+='<a class="exp" href="/api/export?f='+encodeURIComponent(curFile)+'" download>&#8681; Export</a> ';
 h+='<span class="exp" style="background:#b91c1c" onclick="delSess()">&#128465; Delete</span></div>';
 h+='<div id="hitlist">';
 if(d.hits.length==0)h+='<div class="empty" id="emptyh">No hits in this session yet.</div>';
 d.hits.forEach((v,i)=>{h+=hitRow(v,i,u);});
 h+='</div></div>';
 document.getElementById('view').innerHTML=h; shownHits=d.hits.length;
}
function open1(f){curFile=f;fetch('/api/session?f='+encodeURIComponent(f)).then(r=>r.json()).then(render);}
// Live update of the open active session: append only NEW rows, no rebuild,
// so the page doesn't jump and a delete-in-progress isn't clobbered.
function liveRefresh(){fetch('/api/session?f='+encodeURIComponent(curFile)).then(r=>r.json()).then(d=>{
 if(curFile!=activeFile)return;
 var list=document.getElementById('hitlist'); if(!list){render(d);return;}
 var av=document.getElementById('savg'); if(av)av.textContent='AVG '+d.avg.toFixed(1);
 var u=(d.unit=='KM_H'?'KM/H':'MPH');
 if(d.hits.length<shownHits){render(d);return;}            // count shrank: full redraw
 var em=document.getElementById('emptyh'); if(em&&d.hits.length>0)em.remove();
 for(var i=shownHits;i<d.hits.length;i++){var t=document.createElement('template');t.innerHTML=hitRow(d.hits[i],i,u);list.appendChild(t.content.firstChild);}
 shownHits=d.hits.length;
}).catch(e=>{});}
function delHit(i){if(!confirm('Delete hit #'+(i+1)+'?'))return;
 fetch('/api/delhit?f='+encodeURIComponent(curFile)+'&i='+i).then(r=>r.json()).then(render);}
function rename1(){var n=prompt('Name this session (e.g. whose it is):');if(n===null)return;
 fetch('/api/rename?f='+encodeURIComponent(curFile)+'&name='+encodeURIComponent(n)).then(()=>open1(curFile));}
function cont1(){fetch('/api/continue?f='+encodeURIComponent(curFile)).then(()=>{activeFile=curFile;open1(curFile);});}
function delSess(){if(!confirm('Delete this entire session?'))return;
 fetch('/api/delsession?f='+encodeURIComponent(curFile)).then(()=>{curFile="";sessions();});}
live();setInterval(live,700);setInterval(()=>{if(!calibViewing&&curFile=="")sessions();},5000);
setTimeout(()=>{if(!inited){inited=true;sessions();}},1800);
</script></body></html>)HTMLPAGE";
  server.send_P(200, "text/html", PAGE);
}

// Catch-all for the captive portal. Any request that doesn't match one of our
// routes (in particular the OS connectivity-check URLs like
// captive.apple.com/hotspot-detect.html or /generate_204) is redirected to the
// portal page, which makes the phone automatically open ball.statistics when it
// joins the AP. We redirect to the friendly hostname (the wildcard DNS resolves
// it to us) so the captive browser shows "ball.statistics".
void handleCaptivePortal() {
  server.sendHeader("Location", "http://ball.statistics/", true);
  server.send(302, "text/plain", "");
}

// "sess_12.csv" -> 12 ; returns 0 if not parseable.
int extractSessionId(String fname) {
  int us = fname.indexOf('_');
  int dot = fname.indexOf('.');
  if (us >= 0 && dot > us) return fname.substring(us + 1, dot).toInt();
  return 0;
}

// A session's display name: the contents of its companion .nam file if present,
// otherwise a friendly "Session N".
String sessionDisplayName(String csvName) {
  String namePath = "/sessions/" + csvName;
  namePath.replace(".csv", ".nam");
  File nf = LittleFS.open(namePath, FILE_READ);
  if (nf) {
    String n = nf.readString(); nf.close(); n.trim();
    if (n.length() > 0) return n;
  }
  String nice = csvName; nice.replace("sess_", "Session "); nice.replace(".csv", "");
  return nice;
}

// --- Top-N capped session storage helpers ---------------------------------
// Insert (speed, raw) into the descending top-N. Returns true if it made the
// cut, meaning the on-disk file needs rewriting.
bool insertTopHit(float speed, float raw) {
  if (topCount >= MAX_SESSION_HITS && speed <= topSpeeds[MAX_SESSION_HITS - 1]) return false;
  int i = (topCount < MAX_SESSION_HITS) ? topCount : (MAX_SESSION_HITS - 1);
  while (i > 0 && topSpeeds[i - 1] < speed) {
    topSpeeds[i] = topSpeeds[i - 1];
    topRaws[i]   = topRaws[i - 1];
    i--;
  }
  topSpeeds[i] = speed; topRaws[i] = raw;
  if (topCount < MAX_SESSION_HITS) topCount++;
  return true;
}

// Rewrite the active session file from the current top-N (header + <=N lines,
// the same "speed,unit,raw" format every reader already understands).
void rewriteActiveSessionFile() {
  File f = LittleFS.open(activeSessionFile, FILE_WRITE);   // FILE_WRITE truncates
  if (!f) return;
  f.println("SPEED,UNIT");
  for (int i = 0; i < topCount; i++)
    f.println(String(topSpeeds[i], 1) + "," + (isKmhMode ? "KM_H" : "MPH") + "," + String(topRaws[i], 0));
  f.close();
}

// Load the active session's stored hits back into the top-N RAM (after boot or
// when resuming a session) so subsequent hits merge correctly.
void loadActiveSessionTopHits() {
  topCount = 0;
  File f = LittleFS.open(activeSessionFile, FILE_READ);
  if (!f) return;
  while (f.available()) {
    String line = f.readStringUntil('\n'); line.trim();
    if (line.length() == 0 || line.startsWith("SPEED")) continue;
    int c1 = line.indexOf(',');
    float sp = (c1 > 0) ? line.substring(0, c1).toFloat() : line.toFloat();
    float rw = 0;
    if (c1 > 0) { int c2 = line.indexOf(',', c1 + 1); if (c2 > 0) rw = line.substring(c2 + 1).toFloat(); }
    if (sp > 0) insertTopHit(sp, rw);
  }
  f.close();
}

// Keep only the newest `maxKeep` session files; delete the oldest beyond that
// (and their companion .nam). Called before creating a new session.
void pruneSessionsTo(int maxKeep) {
  for (;;) {
    File dir = LittleFS.open("/sessions");
    if (!dir) return;
    int count = 0, minId = 2147483647; String minName = "";
    File file = dir.openNextFile();
    while (file) {
      String fn = String(file.name());
      int sl = fn.lastIndexOf('/'); if (sl >= 0) fn = fn.substring(sl + 1);
      if (fn.endsWith(".csv")) {
        count++;
        int id = extractSessionId(fn);
        if (id < minId) { minId = id; minName = fn; }
      }
      file = dir.openNextFile();
    }
    dir.close();
    if (count <= maxKeep || minName == "") return;
    LittleFS.remove("/sessions/" + minName);
    String nam = "/sessions/" + minName; nam.replace(".csv", ".nam");
    LittleFS.remove(nam);
  }
}

// Escape a string so it's safe inside a JSON double-quoted value.
String jsonEscape(String s) {
  String o = "";
  for (unsigned int i = 0; i < s.length(); i++) {
    char c = s.charAt(i);
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if (c >= 32) o += c;
  }
  return o;
}

// Recompute the live session stat globals from the active session file (used
// when "continuing" an existing session so its count/avg/max are correct).
void loadActiveSessionStats() {
  sessionCount = 0; sessionSum = 0; sessionMax = 0;
  File rf = LittleFS.open(activeSessionFile, FILE_READ);
  if (rf) {
    while (rf.available()) {
      String line = rf.readStringUntil('\n'); line.trim();
      if (line.length() > 0 && !line.startsWith("SPEED")) {
        int ci = line.indexOf(',');
        if (ci > 0) {
          float s = line.substring(0, ci).toFloat();
          if (s > 0) { sessionCount++; sessionSum += s; if (s > sessionMax) sessionMax = s; }
        }
      }
    }
    rf.close();
  }
  sessionAverage = sessionCount > 0 ? sessionSum / sessionCount : 0.0f;
}

// Live telemetry: current speed, session max/avg/count, and a sequence number
// the phone watches to know when a *new* reading arrived (so it speaks once).
// Values are stored mph-base internally; convert to the active unit here so the
// phone shows the SAME number as the CYD (and the voice speaks the right one).
// Also reports which session is currently active so the phone can auto-open it.
void handleApiLive() {
  float conv = isKmhMode ? 1.60934f : 1.0f;
  String activeBase = "";
  if (isSessionActive) {
    activeBase = activeSessionFile;
    int sl = activeBase.lastIndexOf('/');
    if (sl >= 0) activeBase = activeBase.substring(sl + 1);
  }
  String json = "{";
  json += "\"speed\":" + String(lastRecordedSpeed * conv, 1);
  json += ",\"max\":" + String(sessionMax * conv, 1);
  json += ",\"avg\":" + String(sessionAverage * conv, 1);
  json += ",\"count\":" + String(sessionCount);
  json += ",\"seq\":" + String(speedSeq);
  json += ",\"raw\":" + String(lastRawReading * conv, 1);
  json += ",\"active\":" + String(isSessionActive ? "true" : "false");
  json += ",\"activeFile\":\"" + activeBase + "\"";
  json += ",\"unit\":\"" + String(isKmhMode ? "KM_H" : "MPH") + "\"}";
  server.send(200, "application/json", json);
}

// List of recorded sessions, newest first, each with display name, count, avg,
// and whether it's the currently active (recording) session.
void handleApiSessions() {
  // Collect .csv filenames.
  String files[40]; int nf = 0;
  File dir = LittleFS.open("/sessions");
  if (dir) {
    File f = dir.openNextFile();
    while (f && nf < 40) {
      if (!f.isDirectory()) {
        String fname = String(f.name());
        int sl = fname.lastIndexOf('/'); if (sl >= 0) fname = fname.substring(sl + 1);
        if (fname.endsWith(".csv")) files[nf++] = fname;
      }
      f = dir.openNextFile();
    }
  }
  // Sort by session id, newest (highest id) first.
  for (int i = 0; i < nf; i++)
    for (int j = i + 1; j < nf; j++)
      if (extractSessionId(files[j]) > extractSessionId(files[i])) {
        String t = files[i]; files[i] = files[j]; files[j] = t;
      }

  float conv = isKmhMode ? 1.60934f : 1.0f;
  String json = "[";
  for (int i = 0; i < nf; i++) {
    int c = 0; float sum = 0;
    File rf = LittleFS.open("/sessions/" + files[i], FILE_READ);
    if (rf) {
      while (rf.available()) {
        String line = rf.readStringUntil('\n'); line.trim();
        if (line.length() > 0 && !line.startsWith("SPEED")) {
          int ci = line.indexOf(',');
          if (ci > 0) { float s = line.substring(0, ci).toFloat(); if (s > 0) { c++; sum += s; } }
        }
      }
      rf.close();
    }
    bool active = (("/sessions/" + files[i]) == activeSessionFile && isSessionActive);
    if (i > 0) json += ",";
    json += "{\"file\":\"" + files[i] + "\",\"name\":\"" + jsonEscape(sessionDisplayName(files[i])) +
            "\",\"count\":" + String(c) +
            ",\"avg\":" + String(c > 0 ? (sum / c) * conv : 0.0f, 1) +
            ",\"active\":" + String(active ? "true" : "false") + "}";
  }
  json += "]";
  server.send(200, "application/json", json);
}

// All recorded hits for one session file.
void handleApiSession() {
  String fname = server.arg("f");
  // basic sanitisation: only allow our own filenames
  if (fname.indexOf("..") >= 0 || fname.indexOf('/') >= 0) { server.send(400, "application/json", "{}"); return; }
  bool active = (("/sessions/" + fname) == activeSessionFile && isSessionActive);
  String json = "{\"name\":\"" + jsonEscape(sessionDisplayName(fname)) +
                "\",\"file\":\"" + fname +
                "\",\"active\":" + String(active ? "true" : "false") +
                ",\"unit\":\"" + String(isKmhMode ? "KM_H" : "MPH") + "\",\"hits\":[";
  float conv = isKmhMode ? 1.60934f : 1.0f;   // stored mph-base -> active unit
  int c = 0; float sum = 0; bool first = true;
  File rf = LittleFS.open("/sessions/" + fname, FILE_READ);
  if (rf) {
    while (rf.available()) {
      String line = rf.readStringUntil('\n'); line.trim();
      if (line.length() > 0 && !line.startsWith("SPEED")) {
        int ci = line.indexOf(',');
        if (ci > 0) {
          float s = line.substring(0, ci).toFloat();
          if (s > 0) { if (!first) json += ","; first = false; json += String(s * conv, 1); c++; sum += s; }
        }
      }
    }
    rf.close();
  }
  json += "],\"avg\":" + String(c > 0 ? (sum / c) * conv : 0.0f, 1) + "}";
  server.send(200, "application/json", json);
}

// Rename a session: store a display name in a companion .nam file.
void handleApiRename() {
  String fname = server.arg("f");
  String name = server.arg("name");
  if (fname.indexOf("..") >= 0 || fname.indexOf('/') >= 0) { server.send(400, "application/json", "{}"); return; }
  name.trim();
  String namePath = "/sessions/" + fname;
  namePath.replace(".csv", ".nam");
  if (name.length() == 0) {
    LittleFS.remove(namePath);   // empty name -> revert to default
  } else {
    File nf = LittleFS.open(namePath, FILE_WRITE);
    if (nf) { nf.print(name.substring(0, 40)); nf.close(); }
  }
  Serial.println("[WEB] Renamed " + fname + " -> " + name);
  server.send(200, "application/json", "{\"ok\":true}");
}

// Continue (resume recording into) an existing session. Makes it the active
// session so new pitches append to it, and the CYD main screen shows END SESSION.
void handleApiContinue() {
  String fname = server.arg("f");
  if (fname.indexOf("..") >= 0 || fname.indexOf('/') >= 0) { server.send(400, "application/json", "{}"); return; }
  if (!LittleFS.exists("/sessions/" + fname)) { server.send(404, "application/json", "{}"); return; }
  activeSessionFile = "/sessions/" + fname;
  isSessionActive = true;
  int id = extractSessionId(fname);
  if (id > 0) currentSessionId = id;
  loadActiveSessionStats();
  loadActiveSessionTopHits();   // sync top-N RAM with the resumed file
  preferences.begin("radar", false);
  preferences.putBool("active", true);
  preferences.putInt("sessId", currentSessionId);
  preferences.end();
  if (currentScreen == SCREEN_MAIN) drawUI();
  Serial.println("[WEB] Continuing session " + fname);
  server.send(200, "application/json", "{\"ok\":true}");
}

// Start/end a session from the phone -- mirrors the CYD's START/END button.
// Starting creates a fresh session file (new id) and zeroes the live stats.
// Returns the new active state and the new session's filename (if started).
void handleApiToggleSession() {
  isSessionActive = !isSessionActive;
  String fileBase = "";
  if (isSessionActive) {
    pruneSessionsTo(MAX_SESSIONS_KEPT - 1);   // keep <=2 so this new one makes 3
    currentSessionId++;
    preferences.begin("radar", false);
    preferences.putInt("sessId", currentSessionId);
    preferences.end();
    activeSessionFile = "/sessions/sess_" + String(currentSessionId) + ".csv";
    sessionCount = 0; sessionSum = 0; sessionAverage = 0; sessionMax = 0; topCount = 0;
    File f = LittleFS.open(activeSessionFile, FILE_WRITE);
    if (f) { f.println("SPEED,UNIT"); f.close(); }
    fileBase = activeSessionFile;
    int sl = fileBase.lastIndexOf('/'); if (sl >= 0) fileBase = fileBase.substring(sl + 1);
  }
  preferences.begin("radar", false);
  preferences.putBool("active", isSessionActive);
  preferences.end();
  if (currentScreen == SCREEN_MAIN) drawUI();
  Serial.println(String("[WEB] Session ") + (isSessionActive ? "started" : "ended"));
  server.send(200, "application/json",
              String("{\"active\":") + (isSessionActive ? "true" : "false") +
              ",\"file\":\"" + fileBase + "\"}");
}

// Toggle MPH <-> KM/H from the phone (tapping the speed panel). Mirrors the
// CYD unit button and redraws whatever the CYD is showing so they stay in sync.
void handleApiToggleUnit() {
  isKmhMode = !isKmhMode;
  preferences.begin("radar", false);
  preferences.putBool("kmh", isKmhMode);
  preferences.end();
  drawUI();
  Serial.println(String("[WEB] Unit -> ") + (isKmhMode ? "KM/H" : "MPH"));
  server.send(200, "application/json",
              String("{\"unit\":\"") + (isKmhMode ? "KM_H" : "MPH") + "\"}");
}

// Current calibration values for the phone's calibration menu. min/offset are
// converted to the active display unit; the rest are unit-independent.
void handleApiCalib() {
  float conv = isKmhMode ? 1.60934f : 1.0f;
  String json = "{";
  json += "\"sens\":" + String(calibrationSensitivity);
  json += ",\"ang\":" + String(radarAngleOffset);
  json += ",\"min\":" + String(minDetectSpeed * conv, 0);
  json += ",\"off\":" + String(speedOffset * conv, 0);
  json += ",\"win\":" + String(peakWindowMs / 1000.0f, 1);
  json += ",\"cool\":" + String(speedCooldownSec);
  json += ",\"unit\":\"" + String(isKmhMode ? "KM/H" : "MPH") + "\"}";
  server.send(200, "application/json", json);
}

// Set one calibration value from the phone (?k=<key>&v=<value>). Radar-side
// values are re-pushed to the module; software ones aren't. min/offset arrive
// in the active unit and are converted back to mph-base for storage. Returns
// the refreshed calibration JSON so the menu updates in place.
void handleApiSetCalib() {
  String k = server.arg("k");
  float v = server.arg("v").toFloat();
  bool radarParam = false;
  preferences.begin("radar", false);
  if (k == "sens") {
    calibrationSensitivity = (int)constrain(v, 1.0f, 15.0f);
    preferences.putInt("senslvl", calibrationSensitivity);
    radarParam = true;
  } else if (k == "ang") {
    radarAngleOffset = (int)constrain(v, 0.0f, 60.0f);
    preferences.putInt("angle", radarAngleOffset);
    radarParam = true;
  } else if (k == "min") {
    float mph = isKmhMode ? v / 1.60934f : v;
    minDetectSpeed = constrain(mph, 0.0f, 200.0f);
    preferences.putInt("minspd", (int)(minDetectSpeed + 0.5f));
    radarParam = true;
  } else if (k == "off") {
    float mph = isKmhMode ? v / 1.60934f : v;
    speedOffset = constrain(mph, -20.0f, 20.0f);
    preferences.putFloat("offset", speedOffset);
  } else if (k == "cool") {
    speedCooldownSec = (int)constrain(v, 0.0f, 10.0f);
    preferences.putInt("cooldown", speedCooldownSec);
  } else if (k == "win") {
    int ms = (int)(v * 1000.0f + 0.5f);
    ms = ((ms + 250) / 500) * 500;            // snap to 0.5s
    peakWindowMs = constrain(ms, 1000, 4000);
    preferences.putInt("window", peakWindowMs);
  }
  preferences.end();
  if (radarParam) sendRadarCalibration();
  if (currentScreen == SCREEN_CALIBRATION) drawUI();
  Serial.println("[WEB] Calib set " + k + "=" + String(v, 2));
  handleApiCalib();   // return the updated values
}

// Query the radar and return its decoded settings (app framing) for the phone's
// read-back popup.
void handleApiReadRadar() {
  String info = radarReadbackDecoded();
  bool ok = info.length() > 0;
  info.replace("\\", "\\\\");
  info.replace("\"", "\\\"");
  info.replace("\n", "\\n");
  server.send(200, "application/json",
              String("{\"ok\":") + (ok ? "true" : "false") + ",\"text\":\"" + info + "\"}");
}

// Delete an entire session (its .csv and companion .nam). If it was the active
// recording session, end the active state too.
void handleApiDeleteSession() {
  String fname = server.arg("f");
  if (fname.indexOf("..") >= 0 || fname.indexOf('/') >= 0) { server.send(400, "application/json", "{}"); return; }
  String csvPath = "/sessions/" + fname;
  String namPath = csvPath; namPath.replace(".csv", ".nam");
  LittleFS.remove(csvPath);
  LittleFS.remove(namPath);
  if (csvPath == activeSessionFile) {
    isSessionActive = false;
    preferences.begin("radar", false);
    preferences.putBool("active", false);
    preferences.end();
    if (currentScreen == SCREEN_MAIN) drawUI();
  }
  Serial.println("[WEB] Deleted session " + fname);
  server.send(200, "application/json", "{\"ok\":true}");
}

// Delete one hit (by 0-based index) from a session file, rewriting it on
// LittleFS. Called from the phone's session view. Returns the updated hits.
void handleApiDeleteHit() {
  String fname = server.arg("f");
  int idx = server.arg("i").toInt();
  if (fname.indexOf("..") >= 0 || fname.indexOf('/') >= 0) { server.send(400, "application/json", "{}"); return; }

  // IMPORTANT: do NOT buffer all hits into String arrays on the stack -- with
  // MAX_PITCHES_PER_SESSION=200 that is 400 String objects (~6.4KB) on an 8KB
  // task stack, which overflowed and caused a Double-exception reboot. Instead
  // stream the file line-by-line into a temp file, skipping the deleted index,
  // then swap it in. This uses O(1) stack and preserves the raw column.
  String srcPath = "/sessions/" + fname;
  String tmpPath = "/sessions/~tmp.csv";
  LittleFS.remove(tmpPath);  // clear any leftover from a previous run

  File rf = LittleFS.open(srcPath, FILE_READ);
  File wf = LittleFS.open(tmpPath, FILE_WRITE);
  if (rf && wf) {
    wf.println("SPEED,UNIT");
    int i = 0;
    while (rf.available()) {
      String line = rf.readStringUntil('\n'); line.trim();
      if (line.length() == 0 || line.startsWith("SPEED")) continue;
      if (i != idx) wf.println(line);   // copy every data line except the one deleted
      i++;
    }
  }
  if (rf) rf.close();
  if (wf) wf.close();

  // Swap temp file in for the original.
  LittleFS.remove(srcPath);
  LittleFS.rename(tmpPath, srcPath);

  Serial.println("[WEB] Deleted hit #" + String(idx) + " from " + fname);

  // Keep MAX VELO / AVG SPEED in sync everywhere:
  //  - if this is the active session, recompute its stats so the phone's live
  //    cards (and the CYD) reflect the deletion immediately;
  //  - if the CYD is currently showing this session, reload it and redraw.
  if (("/sessions/" + fname) == activeSessionFile) {
    loadActiveSessionStats();
  loadActiveSessionTopHits();   // sync top-N RAM with the resumed file
  }
  if (currentScreen == SCREEN_SESSION_VIEW && viewingSessionFile == fname) {
    loadViewedSessionFromFile(fname);
    drawUI();
  }

  // Reuse the session reader to return the fresh list.
  handleApiSession();
}

// Export a session as a downloadable CSV (the phone's browser saves the file).
void handleApiExport() {
  String fname = server.arg("f");
  if (fname.indexOf("..") >= 0 || fname.indexOf('/') >= 0) { server.send(400, "text/plain", "bad request"); return; }
  String csv = "SPEED,UNIT\n";
  File rf = LittleFS.open("/sessions/" + fname, FILE_READ);
  if (rf) {
    while (rf.available()) {
      String line = rf.readStringUntil('\n'); line.trim();
      if (line.length() > 0 && !line.startsWith("SPEED")) csv += line + "\n";
    }
    rf.close();
  }
  server.sendHeader("Content-Disposition", "attachment; filename=" + fname);
  server.send(200, "text/csv", csv);
}

// Kept for backward compatibility with anything polling the old endpoint.
void handleApiLastSpeed() {
  handleApiLive();
}

// On the CYD, the touchscreen and SD card share the VSPI peripheral but are
// wired to different pins. Only one can own the bus pins at a time. claim
// points VSPI at the SD card's pins (via the dedicated sd_spi object, exactly
// as the reference project does); release hands the pins back to the
// touchscreen. Touch isn't polled during an SD read, so they never contend.
void sdBusClaim() {
  SPI.end();
  sd_spi.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
}
void sdBusRelease() {
  sd_spi.end();
  SPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
}

bool checkSdCardPresent() {
  // Claim the shared bus for the SD pins, probe, then release back to touch.
  // Matches the proven reference: SD.begin(SD_CS, sd_spi, SD_SPI_SPEED, "/sd").
  sdBusClaim();
  SD.end();
  if (!SD.begin(SD_CS, sd_spi, SD_SPI_SPEED, "/sd")) {
    Serial.println("[SD] SD.begin() failed - check card inserted & FAT32 formatted. If persistent, lower SD_SPI_SPEED.");
    sdBusRelease();
    return false;
  }
  uint8_t cardType = SD.cardType();
  if (cardType == CARD_NONE) {
    Serial.println("[SD] SD.begin() ok but cardType=NONE (no card responding on bus).");
    sdBusRelease();
    return false;
  }
  uint64_t cardSizeMB = SD.cardSize() / (1024 * 1024);
  Serial.print("[SD] Card OK. Type=");
  Serial.print(cardType);
  Serial.print(" Size=");
  Serial.print((uint32_t)cardSizeMB);
  Serial.println("MB");
  sdBusRelease();
  return true;
}

// Copies a session CSV straight from LittleFS to the SD card, byte for byte.
// Used both for the manual Export button and the automatic retry that runs
// from loop() once a card is detected after being absent.
void exportSessionFileFromDisk(String filename) {
  File inFile = LittleFS.open("/sessions/" + filename, FILE_READ);
  if (!inFile) return;
  sdBusClaim();
  File outFile = SD.open("/" + filename, FILE_WRITE);
  if (!outFile) { inFile.close(); sdBusRelease(); return; }
  while (inFile.available()) outFile.write(inFile.read());
  inFile.close();
  outFile.close();
  sdBusRelease();
}

void listSessionsFromSD() {
  numSessionFiles = 0;
  File dir = LittleFS.open("/sessions");
  if (!dir) return;

  File file = dir.openNextFile();
  while (file && numSessionFiles < 5) {
    if (!file.isDirectory()) {
      String fname = String(file.name());
      int sl = fname.lastIndexOf('/'); if (sl >= 0) fname = fname.substring(sl + 1);
      if (fname.endsWith(".csv")) {
        sessionFiles[numSessionFiles] = fname;
        numSessionFiles++;
      }
    }
    file = dir.openNextFile();
  }
  // Newest (highest id) first.
  for (int i = 0; i < numSessionFiles; i++)
    for (int j = i + 1; j < numSessionFiles; j++)
      if (extractSessionId(sessionFiles[j]) > extractSessionId(sessionFiles[i])) {
        String t = sessionFiles[i]; sessionFiles[i] = sessionFiles[j]; sessionFiles[j] = t;
      }
}

void continueSessionOnDevice(String fname) {
  // fname is a basename like "sess_3.csv". Resume recording into it.
  activeSessionFile = "/sessions/" + fname;
  isSessionActive = true;
  int id = extractSessionId(fname);
  if (id > 0) currentSessionId = id;
  loadActiveSessionStats();
  loadActiveSessionTopHits();   // sync top-N RAM with the resumed file
  preferences.begin("radar", false);
  preferences.putBool("active", true);
  preferences.putInt("sessId", currentSessionId);
  preferences.end();
  Serial.println("[CYD] Continuing session " + fname);
  drawUI();
}

// Reads a session CSV into the viewer arrays and recomputes the viewed
// average/max. Does NOT touch the active-session stats or the screen/page, so
// it's safe to call to refresh the open view after an edit from either side.
void loadViewedSessionFromFile(String filename) {
  viewedPitchCount = 0;
  float viewSum = 0, viewMax = 0;

  File f = LittleFS.open("/sessions/" + filename, FILE_READ);
  if (f) {
    while (f.available()) {
      String line = f.readStringUntil('\n');
      line.trim();
      if (line.length() > 0 && !line.startsWith("SPEED")) {
        int commaIdx = line.indexOf(',');
        if (commaIdx > 0) {
          float spd = line.substring(0, commaIdx).toFloat();
          String rest = line.substring(commaIdx + 1);
          // rest is "UNIT" or "UNIT,RAW". Split off an optional raw value.
          String unit = rest; float raw = spd;
          int c2 = rest.indexOf(',');
          if (c2 >= 0) { unit = rest.substring(0, c2); raw = rest.substring(c2 + 1).toFloat(); }
          if (spd > 0 && viewedPitchCount < MAX_PITCHES_PER_SESSION) {
            viewedPitchSpeeds[viewedPitchCount] = spd;
            viewedPitchRaw[viewedPitchCount] = raw;
            viewedPitchUnits[viewedPitchCount] = unit;
            viewSum += spd;
            if (spd > viewMax) viewMax = spd;
            viewedPitchCount++;
          }
        }
      }
    }
    f.close();
  }

  viewedAverage = viewedPitchCount > 0 ? (viewSum / viewedPitchCount) : 0.0f;
  viewedMax = viewMax;
}

void viewSessionData(String filename) {
  viewingSessionFile = filename;
  currentScreen = SCREEN_SESSION_VIEW;
  sessionViewPage = 0;
  sessionExportStatus = "";
  loadViewedSessionFromFile(filename);
  drawUI();
}

// Rewrites the session CSV on LittleFS from the current in-memory pitch
// arrays. LittleFS has no in-place line delete, so any delete/clear has to
// rewrite the whole file.
void rewriteSessionFile(String filename) {
  String path = "/sessions/" + filename;
  LittleFS.remove(path);
  File f = LittleFS.open(path, FILE_WRITE);
  if (f) {
    f.println("SPEED,UNIT");
    for (int i = 0; i < viewedPitchCount; i++) {
      f.println(String(viewedPitchSpeeds[i], 1) + "," + viewedPitchUnits[i] + "," + String(viewedPitchRaw[i], 0));
    }
    f.close();
  }
}

void deletePitchFromSession(int idx) {
  if (idx < 0 || idx >= viewedPitchCount) return;
  for (int i = idx; i < viewedPitchCount - 1; i++) {
    viewedPitchSpeeds[i] = viewedPitchSpeeds[i + 1];
    viewedPitchRaw[i] = viewedPitchRaw[i + 1];
    viewedPitchUnits[i] = viewedPitchUnits[i + 1];
  }
  viewedPitchCount--;

  // Recompute the viewed session's average + max from what's left.
  float viewSum = 0, viewMax = 0;
  for (int i = 0; i < viewedPitchCount; i++) {
    viewSum += viewedPitchSpeeds[i];
    if (viewedPitchSpeeds[i] > viewMax) viewMax = viewedPitchSpeeds[i];
  }
  viewedAverage = viewedPitchCount > 0 ? (viewSum / viewedPitchCount) : 0.0f;
  viewedMax = viewMax;

  rewriteSessionFile(viewingSessionFile);

  // If this IS the active recording session, refresh the active-session stats
  // too so the phone's live MAX VELO / AVG SPEED cards update immediately.
  if (("/sessions/" + viewingSessionFile) == activeSessionFile) {
    loadActiveSessionStats();
  loadActiveSessionTopHits();   // sync top-N RAM with the resumed file
  }

  int maxPage = max(0, (viewedPitchCount - 1) / ROWS_PER_PAGE);
  if (sessionViewPage > maxPage) sessionViewPage = maxPage;

  sessionExportStatus = "";
  drawUI();
}

void clearAllPitchesInSession() {
  viewedPitchCount = 0;
  viewedAverage = 0;
  viewedMax = 0;
  sessionViewPage = 0;
  rewriteSessionFile(viewingSessionFile);
  if (("/sessions/" + viewingSessionFile) == activeSessionFile) {
    loadActiveSessionStats();
  loadActiveSessionTopHits();   // sync top-N RAM with the resumed file   // active session emptied -> stats go to zero
  }
  sessionExportStatus = "Cleared.";
  drawUI();
}

// Exports the currently viewed session to the SD card. If no card is
// present, the data already lives safely on LittleFS (it was written there
// pitch-by-pitch as it was recorded), so we just flag it as pending and try
// again next time the EXPORT button is tapped or a card is inserted.
void exportSessionToSD(String filename) {
  sdMounted = checkSdCardPresent();

  if (!sdMounted) {
    sessionPendingExport = true;
    pendingExportFile = filename;
    sessionExportStatus = "No SD card. Saved locally - will export later.";
    drawUI();
    return;
  }

  exportSessionFileFromDisk(filename);
  sessionPendingExport = false;
  sessionExportStatus = "Exported to SD as /" + filename;
  drawUI();
}

// Draws a horizontal slider track at vertical position y for a value expressed
// as a 0..1 fraction: grey background, red filled portion, and a round knob at
// the value position so the bar visibly reacts to the number.
void drawSliderBar(int y, float frac) {
  if (frac < 0) frac = 0;
  if (frac > 1) frac = 1;
  const int x0 = 60, w = 120;
  tft.fillRect(x0, y, w, 4, tft.color565(228, 228, 231));          // track (grey)
  int fillW = (int)(w * frac + 0.5f);
  tft.fillRect(x0, y, fillW, 4, tft.color565(239, 68, 68));        // filled (red)
  int knobX = x0 + fillW;
  tft.fillCircle(knobX, y + 2, 6, tft.color565(239, 68, 68));      // knob
  tft.fillCircle(knobX, y + 2, 3, ILI9341_WHITE);                  // knob centre
}

void drawUI() {
  if (currentScreen == SCREEN_MAIN) {
    tft.fillScreen(ILI9341_WHITE);
    int16_t x1, y1; uint16_t w, h;

    // Big bold-italic speed, centered. The integer part is drawn as large as
    // will fit; the decimal point + first decimal digit are drawn one size
    // smaller, so a full 4-digit reading (e.g. 149.5) stays large and never
    // runs past the edge of its row.
    String speedStr;
    if (lastRecordedSpeed == 0.0f) {
      speedStr = "0.0";
    } else {
      float speedVal = isKmhMode ? lastRecordedSpeed * 1.60934f : lastRecordedSpeed;
      speedStr = String(speedVal, 1);
    }
    int dotIdx = speedStr.indexOf('.');
    String intPart  = (dotIdx >= 0) ? speedStr.substring(0, dotIdx) : speedStr;
    String fracPart = (dotIdx >= 0) ? speedStr.substring(dotIdx)    : "";   // e.g. ".5"

    tft.setFont(&FreeSansBoldOblique18pt7b);
    const int maxSpeedW = 236;   // hard width cap: the number must never overflow the row

    int16_t ix1, iy1, fx1, fy1; uint16_t iw, ih, fw, fh;
    // Pick the LARGEST integer size (3 down to 1) whose integer part plus the
    // one-size-smaller decimal part still fits inside maxSpeedW.
    int bigSize = 3, smallSize = 2;
    for (; bigSize >= 1; bigSize--) {
      smallSize = (bigSize > 1) ? bigSize - 1 : 1;
      tft.setTextSize(bigSize);
      tft.getTextBounds(intPart, 0, 0, &ix1, &iy1, &iw, &ih);
      tft.setTextSize(smallSize);
      tft.getTextBounds(fracPart, 0, 0, &fx1, &fy1, &fw, &fh);
      if ((int)(iw + fw) <= maxSpeedW) break;
    }
    if (bigSize < 1) {
      bigSize = 1; smallSize = 1;
      tft.setTextSize(bigSize);   tft.getTextBounds(intPart, 0, 0, &ix1, &iy1, &iw, &ih);
      tft.setTextSize(smallSize); tft.getTextBounds(fracPart, 0, 0, &fx1, &fy1, &fw, &fh);
    }

    int totalW = (int)iw + (int)fw;
    int startX = (240 - totalW) / 2;     // centre the whole composite on the row
    int speedBaseY = 150;

    tft.setTextColor(ILI9341_BLACK);
    // Integer part (large): place its visual left edge at startX.
    tft.setTextSize(bigSize);
    tft.setCursor(startX - ix1, speedBaseY);
    tft.print(intPart);
    // Decimal part (smaller): flush against the integer's right edge, same baseline.
    tft.setTextSize(smallSize);
    tft.setCursor(startX + (int)iw - fx1, speedBaseY);
    tft.print(fracPart);

    // Unit (MPH / KM/H) just below the speed, grey bold-italic, centered.
    tft.setFont(&FreeSansBoldOblique12pt7b);
    tft.setTextSize(1);
    tft.setTextColor(tft.color565(148, 163, 184));
    String uStr = isKmhMode ? "KM/H" : "MPH";
    tft.getTextBounds(uStr, 0, 0, &x1, &y1, &w, &h);
    tft.setCursor((240 - w) / 2 - x1, speedBaseY + 44);
    tft.print(uStr);

    // Bottom filled rounded buttons (fills, no border outlines).
    // Layout: UNIT (left)  |  SESSION (centered middle)  |  OPTS (right)
    tft.setFont();
    tft.setTextSize(1);

    // UNIT (light) -- left.
    tft.fillRoundRect(4, 269, 62, 40, 9, ILI9341_WHITE);
    tft.setTextColor(tft.color565(24, 24, 27));
    String s2 = isKmhMode ? "KM/H" : "MPH";
    tft.getTextBounds(s2, 0, 0, &x1, &y1, &w, &h);
    tft.setCursor(4 + (62 - w) / 2, 285);
    tft.print(s2);

    // SESSION: centered middle. Green to START, red to END.
    uint16_t sessBtnColor = isSessionActive ? tft.color565(239, 68, 68)   // red = END
                                            : tft.color565(34, 197, 94);  // green = START
    tft.fillRoundRect(70, 269, 100, 40, 9, sessBtnColor);
    tft.setTextColor(ILI9341_WHITE);
    String s1 = isSessionActive ? "END SESSION" : "START SESSION";
    tft.getTextBounds(s1, 0, 0, &x1, &y1, &w, &h);
    tft.setCursor(70 + (100 - w) / 2, 285);
    tft.print(s1);

    // OPTIONS (dark) with a small red gear glyph -- right.
    tft.fillRoundRect(174, 269, 62, 40, 9, ILI9341_WHITE);
    tft.drawCircle(188, 289, 4, tft.color565(239, 68, 68));
    tft.fillCircle(188, 289, 1, tft.color565(239, 68, 68));
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setCursor(198, 285);
    tft.print("OPTS");
  } 
  else if (currentScreen == SCREEN_OPTIONS) {
    tft.fillScreen(ILI9341_WHITE);

    tft.setFont(&FreeSansBoldOblique12pt7b);
    tft.setTextSize(1);
    tft.setTextColor(tft.color565(239, 68, 68)); 
    tft.setCursor(12, 24);
    tft.print("Configurations");

    tft.drawFastHLine(0, 36, 240, tft.color565(228, 228, 231));

    // Borderless option rows: dark label + thin divider beneath each.
    tft.setFont(&FreeSansOblique9pt7b);
    tft.setTextSize(1);
    tft.setTextColor(tft.color565(24, 24, 27));

    tft.setCursor(20, 78); tft.print("Audio");
    tft.drawFastHLine(12, 92, 216, tft.color565(228, 228, 231));

    tft.setCursor(20, 122); tft.print("Sessions");
    tft.drawFastHLine(12, 136, 216, tft.color565(228, 228, 231));

    tft.setCursor(20, 166); tft.print("Calibration");
    tft.drawFastHLine(12, 180, 216, tft.color565(228, 228, 231));

    tft.setCursor(20, 210); tft.print("Aim Assist");
    tft.drawFastHLine(12, 224, 216, tft.color565(228, 228, 231));

    tft.setFont(&FreeSansBold12pt7b);
    tft.setTextSize(1);
    tft.setTextColor(tft.color565(239, 68, 68));
    tft.setCursor(28, 286);
    tft.print("back");
  }
  else if (currentScreen == SCREEN_AUDIO_SETUP) {
    tft.fillScreen(ILI9341_WHITE);
    tft.setTextSize(1);
    
    tft.setFont(&FreeSans9pt7b);
    tft.setTextColor(tft.color565(239, 68, 68)); 
    tft.setCursor(12, 24);
    tft.print("AUDIO");

    tft.drawFastHLine(0, 36, 240, tft.color565(228, 228, 231));

    // Speed call-outs play through the onboard speaker jack. Tap to mute/unmute.
    tft.setFont(&FreeSans9pt7b);
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setCursor(20, 80); tft.print("SPEAKER (CALL-OUTS)");
    tft.setFont();
    tft.setTextColor(onboardSpeakerEnabled ? tft.color565(16, 150, 110) : ILI9341_DARKGREY);
    tft.setCursor(20, 104); tft.print(onboardSpeakerEnabled ? "ACTIVE  (TAP TO MUTE)" : "MUTED  (TAP TO ENABLE)");
    tft.drawFastHLine(12, 122, 216, tft.color565(228, 228, 231));

    tft.setFont();
    tft.setTextColor(tft.color565(148, 163, 184));
    tft.setCursor(20, 150); tft.print("When active, speed is said");
    tft.setCursor(20, 164); tft.print("aloud through the wired speaker.");

    tft.setFont(&FreeSansBold12pt7b);
    tft.setTextColor(tft.color565(239, 68, 68));
    tft.setCursor(28, 286);
    tft.print("back");
  }
  else if (currentScreen == SCREEN_SESSION_LIST) {
    tft.fillScreen(ILI9341_WHITE);
    tft.setTextSize(1);
    tft.setFont(&FreeSans9pt7b);
    tft.setTextColor(tft.color565(239, 68, 68)); 
    tft.setCursor(12, 24); tft.print("RECORDED SESSIONS");
    tft.drawFastHLine(0, 36, 240, tft.color565(228, 228, 231));

    tft.setFont();
    tft.setTextSize(1);
    if (numSessionFiles == 0) {
      tft.setTextColor(tft.color565(24, 24, 27));
      tft.setCursor(12, 50); tft.print("No sessions found in memory.");
    } else {
      for (int i=0; i<numSessionFiles; i++) {
        int yPos = 45 + (i * 40);
        bool act = (("/sessions/" + sessionFiles[i]) == activeSessionFile && isSessionActive);
        tft.setTextColor(tft.color565(24, 24, 27));
        tft.setCursor(20, yPos + 10); tft.print(sessionDisplayName(sessionFiles[i]));
        tft.setTextColor(act ? tft.color565(16, 150, 110) : tft.color565(120, 120, 128));
        tft.setCursor(20, yPos + 24); tft.print(act ? "ACTIVE" : sessionFiles[i]);

        tft.setTextColor(tft.color565(239, 68, 68));
        tft.setCursor(185, yPos + 14); tft.print("DEL");
        tft.drawFastHLine(12, yPos + 30, 216, tft.color565(228, 228, 231));
      }
    }

    tft.setFont(&FreeSansBold12pt7b);
    tft.setTextColor(tft.color565(239, 68, 68));
    tft.setCursor(28, 286); tft.print("back");
  }
  else if (currentScreen == SCREEN_SESSION_VIEW) {
    tft.fillScreen(ILI9341_WHITE);
    tft.setTextSize(1);
    int16_t bx1, by1; uint16_t bw, bh;

    // Title = session display name (so renames from the phone show here) + N badge
    tft.setFont(&FreeSansOblique9pt7b);
    tft.setTextColor(tft.color565(239, 68, 68));
    String sTitle = sessionDisplayName(viewingSessionFile);
    if (sTitle.length() > 16) sTitle = sTitle.substring(0, 16);
    tft.setCursor(12, 24); tft.print(sTitle);
    tft.fillRoundRect(186, 8, 46, 20, 5, tft.color565(244, 244, 245));
    tft.setFont();
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setCursor(194, 14); tft.print("N=" + String(viewedPitchCount));

    // Stats card: AVG EXIT VELO + STATUS
    tft.fillRoundRect(8, 34, 224, 52, 8, tft.color565(244, 244, 245));
    float avgDisp = isKmhMode ? viewedAverage * 1.60934f : viewedAverage;
    String unitLbl = isKmhMode ? "KM/H" : "MPH";
    tft.setTextColor(tft.color565(120, 120, 128));
    tft.setCursor(20, 48); tft.print("AVG EXIT VELO");
    tft.setCursor(140, 48); tft.print("STATUS");
    tft.setFont(&FreeSans9pt7b);
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setCursor(20, 76); tft.print(String(avgDisp, 1) + " " + unitLbl);
    bool active = (viewingSessionFile == activeSessionFile && isSessionActive);
    tft.setTextColor(active ? tft.color565(16, 150, 110) : tft.color565(120, 120, 128));
    tft.setCursor(140, 76); tft.print(active ? "ACTIVE" : "SAVED");

    int totalPages = max(1, (viewedPitchCount + ROWS_PER_PAGE - 1) / ROWS_PER_PAGE);
    if (sessionViewPage >= totalPages) sessionViewPage = totalPages - 1;
    if (sessionViewPage < 0) sessionViewPage = 0;

    // Pitch rows: #N  RAW:xx  CORR:xx.x UNIT   [x delete]
    tft.setFont();
    if (viewedPitchCount == 0) {
      tft.setTextColor(tft.color565(120, 120, 128));
      tft.setCursor(16, 120); tft.print("No pitches recorded yet.");
    } else {
      int startIdx = sessionViewPage * ROWS_PER_PAGE;
      for (int row = 0; row < ROWS_PER_PAGE; row++) {
        int idx = startIdx + row;
        if (idx >= viewedPitchCount) break;
        int yPos = 98 + row * 30;
        float corrDisp = isKmhMode ? viewedPitchSpeeds[idx] * 1.60934f : viewedPitchSpeeds[idx];
        tft.setTextColor(tft.color565(113, 113, 122));
        tft.setCursor(14, yPos); tft.print("#" + String(idx + 1));
        tft.setTextColor(tft.color565(24, 24, 27));
        tft.setCursor(48, yPos); tft.print("RAW:" + String(viewedPitchRaw[idx], 0));
        tft.setTextColor(tft.color565(239, 68, 68));
        tft.setCursor(118, yPos); tft.print("CORR:" + String(corrDisp, 1) + " " + unitLbl);
        // delete (x) on the far right
        tft.setTextColor(tft.color565(200, 60, 60));
        tft.setCursor(220, yPos); tft.print("x");
        tft.drawFastHLine(12, yPos + 10, 216, tft.color565(228, 228, 231));
      }
    }

    // Page nav (only if more than one page)
    if (totalPages > 1) {
      tft.setTextColor(tft.color565(24, 24, 27));
      tft.setCursor(26, 232); tft.print("<");
      tft.setCursor(96, 232); tft.print("Page " + String(sessionViewPage + 1) + "/" + String(totalPages));
      tft.setCursor(210, 232); tft.print(">");
    }

    if (sessionExportStatus.length() > 0) {
      tft.setTextColor(tft.color565(180, 120, 0));
      tft.setCursor(12, 248); tft.print(sessionExportStatus);
    }

    // Bottom buttons: RESET (clear) / SAVE (export) / CONT (resume) / OK (back)
    bool isActiveSess = (viewingSessionFile == activeSessionFile && isSessionActive);
    tft.fillRoundRect(6, 258, 52, 38, 7, tft.color565(228, 228, 231));
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setCursor(14, 274); tft.print("RESET");

    tft.fillRoundRect(62, 258, 52, 38, 7, tft.color565(239, 68, 68));
    tft.setTextColor(ILI9341_WHITE);
    tft.setCursor(74, 274); tft.print("SAVE");

    // CONT continues recording into this session; greys to LIVE if already active.
    tft.fillRoundRect(118, 258, 52, 38, 7, isActiveSess ? tft.color565(200, 200, 204) : tft.color565(16, 185, 129));
    tft.setTextColor(ILI9341_WHITE);
    tft.setCursor(isActiveSess ? 130 : 126, 274); tft.print(isActiveSess ? "LIVE" : "CONT");

    tft.fillRoundRect(174, 258, 58, 38, 7, tft.color565(24, 24, 27));
    tft.setTextColor(ILI9341_WHITE);
    tft.setCursor(196, 274); tft.print("OK");
  }
  else if (currentScreen == SCREEN_CALIBRATION) {
    tft.fillScreen(ILI9341_WHITE);
    tft.setTextSize(1);

    tft.setFont();
    tft.setTextColor(tft.color565(239, 68, 68));
    tft.setCursor(12, 16); tft.print("CALIBRATION");

    // READ (query radar) + RESET, packed into the top bar.
    tft.fillRect(124, 4, 48, 18, ILI9341_WHITE);
    tft.drawRect(124, 4, 48, 18, tft.color565(24, 24, 27));
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setCursor(132, 12); tft.print("READ");
    tft.fillRect(178, 4, 48, 18, tft.color565(120, 120, 128));
    tft.setTextColor(ILI9341_WHITE);
    tft.setCursor(186, 12); tft.print("RESET");

    tft.drawFastHLine(0, 28, 240, tft.color565(228, 228, 231));

    // --- S1: SPEED OFFSET (software, active unit, -20..+20) ---
    tft.setFont(&FreeSansOblique9pt7b);
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setCursor(12, 50); tft.print("spd offset");
    tft.setFont();
    tft.setTextColor(tft.color565(239, 68, 68));
    {
      int offDisp = isKmhMode ? (int)round(speedOffset * 1.60934f) : (int)round(speedOffset);
      String os = (offDisp >= 0 ? "+" : "") + String(offDisp) + (isKmhMode ? "k" : "m");
      tft.setCursor(178, 42); tft.print(os);
    }
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setTextSize(2); tft.setCursor(22, 60); tft.print("-"); tft.setCursor(198, 60); tft.print("+"); tft.setTextSize(1);
    drawSliderBar(69, (speedOffset + 20.0f) / 40.0f);

    // --- S2: RADAR SENSITIVITY LEVEL 1..15 (0x01..0x0F, smaller = more sens) ---
    tft.setFont(&FreeSansOblique9pt7b);
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setCursor(12, 90); tft.print("radar sens");
    tft.setFont();
    tft.setTextColor(tft.color565(239, 68, 68));
    tft.setCursor(182, 82); tft.print("Lv "); tft.print(calibrationSensitivity);
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setTextSize(2); tft.setCursor(22, 100); tft.print("-"); tft.setCursor(198, 100); tft.print("+"); tft.setTextSize(1);
    drawSliderBar(109, (calibrationSensitivity - 1) / 14.0f);

    // --- S3: PITCH ANGLE (deg) 0..60 ---
    tft.setFont(&FreeSansOblique9pt7b);
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setCursor(12, 130); tft.print("pitch ang");
    tft.setFont();
    tft.setTextColor(tft.color565(239, 68, 68));
    tft.setCursor(182, 122); tft.print(radarAngleOffset); tft.print("deg");
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setTextSize(2); tft.setCursor(22, 140); tft.print("-"); tft.setCursor(198, 140); tft.print("+"); tft.setTextSize(1);
    drawSliderBar(149, radarAngleOffset / 60.0f);

    // --- S4: MIN DETECT SPEED (active unit) ---
    tft.setFont(&FreeSansOblique9pt7b);
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setCursor(12, 170); tft.print("min speed");
    tft.setFont();
    tft.setTextColor(tft.color565(239, 68, 68));
    {
      int minDisp = isKmhMode ? (int)(minDetectSpeed * 1.60934f + 0.5f) : (int)(minDetectSpeed + 0.5f);
      tft.setCursor(182, 162); tft.print(minDisp); tft.print(isKmhMode ? "k" : "m");
    }
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setTextSize(2); tft.setCursor(22, 180); tft.print("-"); tft.setCursor(198, 180); tft.print("+"); tft.setTextSize(1);
    drawSliderBar(189, minDetectSpeed / 60.0f);

    // --- S5: PEAK WINDOW (1.0-4.0s) ---
    tft.setFont(&FreeSansOblique9pt7b);
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setCursor(12, 210); tft.print("window");
    tft.setFont();
    tft.setTextColor(tft.color565(239, 68, 68));
    tft.setCursor(182, 202); tft.print(String(peakWindowMs / 1000.0f, 1)); tft.print("s");
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setTextSize(2); tft.setCursor(22, 220); tft.print("-"); tft.setCursor(198, 220); tft.print("+"); tft.setTextSize(1);
    drawSliderBar(229, (peakWindowMs - 1000) / 3000.0f);

    // --- S6: COOL DOWN after a read, software, 0..10s ---
    tft.setFont(&FreeSansOblique9pt7b);
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setCursor(12, 250); tft.print("cool down");
    tft.setFont();
    tft.setTextColor(tft.color565(239, 68, 68));
    tft.setCursor(186, 242); tft.print(speedCooldownSec); tft.print("s");
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.setTextSize(2); tft.setCursor(22, 260); tft.print("-"); tft.setCursor(198, 260); tft.print("+"); tft.setTextSize(1);
    drawSliderBar(269, speedCooldownSec / 10.0f);

    tft.setFont(&FreeSansBold12pt7b);
    tft.setTextColor(tft.color565(239, 68, 68));
    tft.setCursor(28, 296); tft.print("back");
  }
  else if (currentScreen == SCREEN_AIM) {
    tft.fillScreen(ILI9341_WHITE);
    tft.setTextSize(1);
    tft.setFont();
    tft.setTextColor(tft.color565(113, 113, 122));
    tft.setCursor(12, 16); tft.print("Sweep until the peak stops rising.");

    // Live raw reading, large.
    tft.setFont(&FreeSansBoldOblique18pt7b);
    tft.setTextColor(ILI9341_BLACK);
    {
      int live = isKmhMode ? (int)(lastRawReading * 1.60934f + 0.5f) : (int)(lastRawReading + 0.5f);
      String s = String(live);
      int16_t x1b, y1b; uint16_t w, h;
      tft.getTextBounds(s, 0, 0, &x1b, &y1b, &w, &h);
      tft.setCursor((240 - w) / 2, 120); tft.print(s);
    }
    tft.setFont();
    tft.setTextColor(tft.color565(113, 113, 122));
    tft.setCursor(98, 138); tft.print(isKmhMode ? "KM/H live" : "MPH live");

    // Held peak.
    tft.setTextColor(tft.color565(239, 68, 68));
    tft.setFont(&FreeSansBold12pt7b);
    {
      int pk = isKmhMode ? (int)(aimPeak * 1.60934f + 0.5f) : (int)(aimPeak + 0.5f);
      String s = "PEAK " + String(pk);
      tft.setCursor(60, 185); tft.print(s);
    }

    // Reset peak + Back: white rectangles, dark border, centered black text.
    tft.setFont();
    tft.setTextSize(1);
    tft.setTextColor(tft.color565(24, 24, 27));
    tft.fillRoundRect(4, 230, 90, 40, 9, ILI9341_WHITE);
    tft.setCursor(28 + (90 - 3 * 12) / 2, 243); tft.print("rst");   // "RST" = 3 chars
    tft.fillRoundRect(126, 230, 90, 40, 9, ILI9341_WHITE);
    tft.setCursor(126 + (90 - 4 * 12) / 2, 243); tft.print("back"); // "BACK" = 4 chars
    tft.setTextSize(1);
  }
}

// Commit the held peak once the window closes: record it to the session,
// announce it once, and bump the sequence so the phone speaks it a single time.
void commitPeakReading() {
  float calibratedValue = peakHoldSpeed;
  float rawVal = peakHoldRaw;
  peakHoldActive = false;

  lastRecordedSpeed = calibratedValue;

  if (isSessionActive) {
    sessionCount++;
    sessionSum += calibratedValue;
    sessionAverage = sessionSum / sessionCount;
    if (calibratedValue > sessionMax) sessionMax = calibratedValue;

    // Keep only the top-N fastest on disk: insert into RAM, and rewrite the
    // file only when this hit actually cracks the top-N (rare once full).
    if (insertTopHit(calibratedValue, rawVal)) rewriteActiveSessionFile();
  }

  speedSeq++;  // new committed reading: phone speaks it once
  diagCommits++;

  float announceVal = isKmhMode ? calibratedValue * 1.60934f : calibratedValue;
  if (onboardSpeakerEnabled) queueSpeedAnnouncement(announceVal);
  if (currentScreen == SCREEN_MAIN) drawUI();

  // Start the post-read cool-down. If a call-out was queued, loop() pushes this
  // out to N seconds AFTER the audio finishes; if muted, this baseline applies.
  speedCooldownUntil = millis() + (unsigned long)speedCooldownSec * 1000UL;

  Serial.print("[PEAK] Committed: "); Serial.println(calibratedValue);
}

void processRadarData(String radarString) {
  radarString.trim();

  if (radarString.startsWith("V+") || radarString.startsWith("V-")) {
    float rawVal = radarString.substring(2).toFloat();
    diagFramesRx++;   // a real radar frame arrived (for the rx/s diagnostic)

    if (rawVal >= 1.0f && calibrationSensitivity > 0) {
      float calibratedValue = applyCosineMath(rawVal) + speedOffset;   // software offset

      // SANITY CEILING: a real softball reading is never 200+ mph. Frames like
      // a merged "26001.90" are UART framing junk -- reject them so they can't
      // poison peak-hold, get recorded, or trigger a missing-WAV lookup.
      if (calibratedValue > MAX_VALID_SPEED_MPH) { diagJunk++; return; }

      // Track the fastest legit reading this second (answers "is the radar even
      // SEEING the fast hit?" -- independent of whether it gets recorded).
      if (calibratedValue > diagMaxSeen) diagMaxSeen = calibratedValue;

      // AIM ASSIST feed: the latest reading + a held peak, IGNORING the min-speed
      // gate (so even a slow hand-wave registers while you're aiming). In aim
      // mode we never record or announce -- just update the live readout.
      lastRawReading = calibratedValue;
      if (currentScreen == SCREEN_AIM) {
        if (calibratedValue > aimPeak) aimPeak = calibratedValue;
        drawUI();
        return;
      }

      // MIN DETECT SPEED filter: ignore anything below the user's threshold so
      // low-speed noise / false reads don't get recorded or announced.
      if (calibratedValue < minDetectSpeed) return;

      // PEAK HOLD: open (or extend into) the window and keep the highest speed.
      // The actual record/announce happens in commitPeakReading() once the
      // window closes (see loop()).
      if (!peakHoldActive) {
        // Lock-out: don't START a new reading while the previous call-out is
        // still playing (mid-word or queued), or within the cool-down after it.
        if (wavPlaying || queueHead != queueTail) return;
        if (millis() < speedCooldownUntil) return;
        peakHoldActive = true;
        peakHoldStartMs = millis();
        peakHoldSpeed = calibratedValue;
        peakHoldRaw = rawVal;
      } else if (calibratedValue > peakHoldSpeed) {
        peakHoldSpeed = calibratedValue;
        peakHoldRaw = rawVal;
      }

      // Show the running peak climbing on the main screen (number only rises
      // during the window, then holds at the peak once committed).
      lastRecordedSpeed = peakHoldSpeed;
      if (currentScreen == SCREEN_MAIN) drawUI();
    }
  }
}

void processTouch() {
  if (ts.touched()) {
    TS_Point p = ts.getPoint();
    int screenX = map(p.x, 200, 3700, 0, 240);
    int screenY = map(p.y, 200, 3800, 0, 320);

    delay(100); 

    if (currentScreen == SCREEN_MAIN) {
      if (screenY >= 250 && screenY <= 300) {
        if (screenX >= 4 && screenX <= 66) {
          // UNIT (left)
          isKmhMode = !isKmhMode;
          preferences.begin("radar", false);
          preferences.putBool("kmh", isKmhMode);
          preferences.end();
          drawUI();
        } else if (screenX >= 70 && screenX <= 170) {
          // SESSION (centered middle)
          isSessionActive = !isSessionActive;
          if (isSessionActive) {
            pruneSessionsTo(MAX_SESSIONS_KEPT - 1);   // keep <=2 so this new one makes 3
            currentSessionId++;
            preferences.begin("radar", false);
            preferences.putInt("sessId", currentSessionId);
            preferences.end();
            activeSessionFile = "/sessions/sess_" + String(currentSessionId) + ".csv";
            sessionCount = 0; sessionSum = 0; sessionAverage = 0; sessionMax = 0; topCount = 0;
            
            File f = LittleFS.open(activeSessionFile, FILE_WRITE);
            if (f) { f.println("SPEED,UNIT"); f.close(); }
          }
          preferences.begin("radar", false);
          preferences.putBool("active", isSessionActive);
          preferences.end();
          drawUI();
        } else if (screenX >= 174 && screenX <= 236) {
          // OPTS (right)
          currentScreen = SCREEN_OPTIONS;
          drawUI();
        }
      }
    } 
    else if (currentScreen == SCREEN_OPTIONS) {
      if (screenX >= 12 && screenX <= 228 && screenY >= 54 && screenY <= 92) {
        currentScreen = SCREEN_AUDIO_SETUP; drawUI();
      }
      else if (screenX >= 12 && screenX <= 228 && screenY >= 98 && screenY <= 136) {
        listSessionsFromSD();
        currentScreen = SCREEN_SESSION_LIST; drawUI();
      }
      else if (screenX >= 12 && screenX <= 228 && screenY >= 142 && screenY <= 180) {
        currentScreen = SCREEN_CALIBRATION; drawUI();
      }
      else if (screenX >= 12 && screenX <= 228 && screenY >= 186 && screenY <= 224) {
        aimPeak = 0.0f;   // fresh peak each time you enter
        currentScreen = SCREEN_AIM; drawUI();
      }
      else if (screenX >= 12 && screenX <= 228 && screenY >= 256 && screenY <= 300) {
        currentScreen = SCREEN_MAIN; drawUI();
      }
    }
    else if (currentScreen == SCREEN_AUDIO_SETUP) {
      // Speaker mute/unmute (the whole speaker section is tappable).
      if (screenX >= 12 && screenX <= 228 && screenY >= 50 && screenY <= 122) {
        onboardSpeakerEnabled = !onboardSpeakerEnabled;
        if (!onboardSpeakerEnabled) stopAudioNow();   // mute = shut up now, drop the queue
        preferences.begin("radar", false);
        preferences.putBool("speaker", onboardSpeakerEnabled);
        preferences.end();
        drawUI();
      }
      else if (screenX >= 12 && screenX <= 228 && screenY >= 256 && screenY <= 300) {
        currentScreen = SCREEN_OPTIONS; drawUI();
      }
    }
    else if (currentScreen == SCREEN_SESSION_LIST) {
      if (screenY >= 45 && screenY <= 245) {
        int row = (screenY - 45) / 40;
        if (row >= 0 && row < numSessionFiles) {
          if (screenX >= 170 && screenX <= 228) {
            LittleFS.remove("/sessions/" + sessionFiles[row]);
            listSessionsFromSD();
            drawUI();
          } else if (screenX >= 12 && screenX <= 162) {
            viewSessionData(sessionFiles[row]);
          }
        }
      }
      if (screenX >= 12 && screenX <= 228 && screenY >= 256 && screenY <= 300) {
        currentScreen = SCREEN_OPTIONS; drawUI();
      }
    }
    else if (currentScreen == SCREEN_SESSION_VIEW) {
      int totalPages = max(1, (viewedPitchCount + ROWS_PER_PAGE - 1) / ROWS_PER_PAGE);

      // Pitch rows: tap the 'x' on the right to delete that pitch.
      if (screenY >= 88 && screenY <= 88 + ROWS_PER_PAGE * 30) {
        int row = (screenY - 88) / 30;
        int idx = sessionViewPage * ROWS_PER_PAGE + row;
        if (idx >= 0 && idx < viewedPitchCount && screenX >= 206 && screenX <= 234) {
          deletePitchFromSession(idx);
        }
      }
      // Page nav arrows (y ~226-240)
      else if (screenY >= 224 && screenY <= 242 && totalPages > 1) {
        if (screenX >= 12 && screenX <= 60 && sessionViewPage > 0) {
          sessionViewPage--; drawUI();
        } else if (screenX >= 200 && screenX <= 234 && sessionViewPage < totalPages - 1) {
          sessionViewPage++; drawUI();
        }
      }
      // RESET (clear all)
      else if (screenX >= 6 && screenX <= 58 && screenY >= 258 && screenY <= 296) {
        clearAllPitchesInSession();
      }
      // SAVE (export to SD)
      else if (screenX >= 62 && screenX <= 114 && screenY >= 258 && screenY <= 296) {
        exportSessionToSD(viewingSessionFile);
      }
      // CONT (continue/resume this session on the device)
      else if (screenX >= 118 && screenX <= 170 && screenY >= 258 && screenY <= 296) {
        if (!(viewingSessionFile == activeSessionFile && isSessionActive))
          continueSessionOnDevice(viewingSessionFile);
      }
      // OK (back to list)
      else if (screenX >= 174 && screenX <= 232 && screenY >= 258 && screenY <= 296) {
        listSessionsFromSD();
        currentScreen = SCREEN_SESSION_LIST; drawUI();
      }
    }
    else if (currentScreen == SCREEN_CALIBRATION) {
      // READ: query the radar and show its decoded settings for ~2.5s.
      if (screenX >= 124 && screenX <= 172 && screenY >= 2 && screenY <= 24) {
        String info = radarReadbackDecoded();
        tft.fillScreen(ILI9341_WHITE);
        tft.setFont(); tft.setTextSize(1);
        tft.setTextColor(tft.color565(96, 165, 250));
        tft.setCursor(12, 14); tft.print("RADAR SETTINGS");
        tft.setTextColor(ILI9341_BLACK); tft.setFont(&FreeSansOblique9pt7b);
        if (info.length() == 0) {
          tft.setCursor(12, 70); tft.print("No reply from"); tft.setCursor(12, 100); tft.print("the radar.");
        } else {
          int y = 50, start = 0;
          while (start < (int)info.length()) {
            int nl = info.indexOf('\n', start);
            String line = (nl < 0) ? info.substring(start) : info.substring(start, nl);
            tft.setCursor(12, y); tft.print(line);
            y += 28;
            if (nl < 0) break;
            start = nl + 1;
          }
        }
        delay(2500);
        drawUI();   // back to the calibration screen
      }
      // RESET to defaults.
      else if (screenX >= 178 && screenX <= 226 && screenY >= 2 && screenY <= 24) {
        calibrationSensitivity = 3; radarAngleOffset = 0;
        minDetectSpeed = 15.0f; speedOffset = 0.0f; speedCooldownSec = 4; peakWindowMs = 2000;
        preferences.begin("radar", false);
        preferences.putInt("senslvl", 3);
        preferences.putInt("angle", 0);
        preferences.putInt("minspd", 15);
        preferences.putFloat("offset", 0.0f);
        preferences.putInt("cooldown", 4);
        preferences.putInt("window", 2000);
        preferences.end();
        configureRadarHardware();   // restore the radar module to default settings
        drawUI();
      }

      // S1: SPEED OFFSET (software only). Steps 1 in the ACTIVE unit, +-20 mph. taps y42-80
      else if (screenX >= 12 && screenX <= 52 && screenY >= 42 && screenY <= 80) {
        if (isKmhMode) { int k = (int)round(speedOffset * 1.60934f) - 1; speedOffset = k / 1.60934f; }
        else           { speedOffset = speedOffset - 1.0f; }
        if (speedOffset < -20.0f) speedOffset = -20.0f;
        preferences.begin("radar", false); preferences.putFloat("offset", speedOffset); preferences.end();
        drawUI();
      }
      else if (screenX >= 188 && screenX <= 228 && screenY >= 42 && screenY <= 80) {
        if (isKmhMode) { int k = (int)round(speedOffset * 1.60934f) + 1; speedOffset = k / 1.60934f; }
        else           { speedOffset = speedOffset + 1.0f; }
        if (speedOffset > 20.0f) speedOffset = 20.0f;
        preferences.begin("radar", false); preferences.putFloat("offset", speedOffset); preferences.end();
        drawUI();
      }

      // S2: RADAR SENSITIVITY LEVEL 1..15 -> pushed to the module. taps y82-120
      else if (screenX >= 12 && screenX <= 52 && screenY >= 82 && screenY <= 120) {
        calibrationSensitivity = max(1, calibrationSensitivity - 1);
        preferences.begin("radar", false); preferences.putInt("senslvl", calibrationSensitivity); preferences.end();
        sendRadarCalibration();
        drawUI();
      }
      else if (screenX >= 188 && screenX <= 228 && screenY >= 82 && screenY <= 120) {
        calibrationSensitivity = min(15, calibrationSensitivity + 1);
        preferences.begin("radar", false); preferences.putInt("senslvl", calibrationSensitivity); preferences.end();
        sendRadarCalibration();
        drawUI();
      }

      // S3: PITCH ANGLE -> pushed to the module. taps y122-160
      else if (screenX >= 12 && screenX <= 52 && screenY >= 122 && screenY <= 160) {
        radarAngleOffset = max(0, radarAngleOffset - 5);
        preferences.begin("radar", false); preferences.putInt("angle", radarAngleOffset); preferences.end();
        sendRadarCalibration();
        drawUI();
      }
      else if (screenX >= 188 && screenX <= 228 && screenY >= 122 && screenY <= 160) {
        radarAngleOffset = min(60, radarAngleOffset + 5);
        preferences.begin("radar", false); preferences.putInt("angle", radarAngleOffset); preferences.end();
        sendRadarCalibration();
        drawUI();
      }

      // S4: MIN DETECT SPEED -> pushed to the module. Steps active unit, step 2. taps y162-200
      else if (screenX >= 12 && screenX <= 52 && screenY >= 162 && screenY <= 200) {
        if (isKmhMode) { int k = (int)(minDetectSpeed * 1.60934f + 0.5f); k = max(0, k - 2); minDetectSpeed = k / 1.60934f; }
        else           { int m = (int)(minDetectSpeed + 0.5f);            m = max(0, m - 2); minDetectSpeed = (float)m; }
        preferences.begin("radar", false); preferences.putInt("minspd", (int)(minDetectSpeed + 0.5f)); preferences.end();
        sendRadarCalibration();
        drawUI();
      }
      else if (screenX >= 188 && screenX <= 228 && screenY >= 162 && screenY <= 200) {
        if (isKmhMode) { int k = (int)(minDetectSpeed * 1.60934f + 0.5f); k = min(96, k + 2); minDetectSpeed = k / 1.60934f; }
        else           { int m = (int)(minDetectSpeed + 0.5f);            m = min(60, m + 2); minDetectSpeed = (float)m; }
        preferences.begin("radar", false); preferences.putInt("minspd", (int)(minDetectSpeed + 0.5f)); preferences.end();
        sendRadarCalibration();
        drawUI();
      }

      // S5: PEAK WINDOW (software). 1.0-4.0s, step 0.5s. taps y202-240
      else if (screenX >= 12 && screenX <= 52 && screenY >= 202 && screenY <= 240) {
        peakWindowMs = max(1000, peakWindowMs - 500);
        preferences.begin("radar", false); preferences.putInt("window", peakWindowMs); preferences.end();
        drawUI();
      }
      else if (screenX >= 188 && screenX <= 228 && screenY >= 202 && screenY <= 240) {
        peakWindowMs = min(4000, peakWindowMs + 500);
        preferences.begin("radar", false); preferences.putInt("window", peakWindowMs); preferences.end();
        drawUI();
      }

      // S6: COOL DOWN after a read (software only). 0..10s. taps y242-280
      else if (screenX >= 12 && screenX <= 52 && screenY >= 242 && screenY <= 280) {
        speedCooldownSec = max(0, speedCooldownSec - 1);
        preferences.begin("radar", false); preferences.putInt("cooldown", speedCooldownSec); preferences.end();
        drawUI();
      }
      else if (screenX >= 188 && screenX <= 228 && screenY >= 242 && screenY <= 280) {
        speedCooldownSec = min(10, speedCooldownSec + 1);
        preferences.begin("radar", false); preferences.putInt("cooldown", speedCooldownSec); preferences.end();
        drawUI();
      }

      else if (screenX >= 12 && screenX <= 228 && screenY >= 286 && screenY <= 314) {
        currentScreen = SCREEN_OPTIONS;
        drawUI();
      }
    }
    else if (currentScreen == SCREEN_AIM) {
      // RST: reset the held peak.
      if (screenX >= 24 && screenX <= 114 && screenY >= 230 && screenY <= 270) {
        aimPeak = 0.0f;
        drawUI();
      }
      // BACK: leave aim assist.
      else if (screenX >= 126 && screenX <= 216 && screenY >= 230 && screenY <= 270) {
        currentScreen = SCREEN_OPTIONS;
        drawUI();
      }
    }
  }
}

// (Re)starts the WiFi softAP + DNS + web server so the phone panel works.
void startWifiAP() {
  // Cycle the mode cleanly before enabling the AP to avoid "enable AP first!"
  // / init errors on some cores.
  WiFi.mode(WIFI_OFF);
  delay(60);
  WiFi.mode(WIFI_AP);
  delay(60);
  WiFi.softAP("Softball-Radar-WiFi", "123456789");
  delay(100);
  // Captive portal: answer EVERY DNS query with our own IP ("*"), so when a
  // phone connects and runs its "is there internet?" check, that request lands
  // on our web server. The onNotFound handler then redirects it to the portal,
  // which makes ball.statistics pop up automatically on connect.
  dnsServer.setTTL(0);
  dnsServer.start(53, "*", WiFi.softAPIP());
  server.begin();
  wifiActive = true;
  Serial.print("[WiFi] softAP up: 'Softball-Radar-WiFi' (pwd 123456789) at ");
  Serial.println(WiFi.softAPIP());
}

void setup() {
  Serial.begin(115200);
  // Big RX buffer (default is 256B ~= 32 frames). At ~22fps a 2KB buffer holds
  // ~10s of frames, so even a long stall doesn't lose readings -- loop() drains
  // them all next pass. setRxBufferSize must be called BEFORE begin().
  Serial2.setRxBufferSize(2048);
  Serial2.begin(9600, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  Serial2.setTimeout(15);

  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);

  hspi.begin(TFT_CLK, TFT_MISO, TFT_MOSI, TFT_CS);
  SPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);

  tft.begin();
  tft.setRotation(0); 
  
  ts.begin();
  ts.setRotation(0);

  preferences.begin("radar", false);
  speedMultiplier = 1.0f;   // velo mod retired -- pinned to 1.0 (no longer a setting)
  radarAngleOffset = preferences.getInt("angle", 0);
  isKmhMode = preferences.getBool("kmh", false);
  isSessionActive = preferences.getBool("active", true);
  calibrationSensitivity = preferences.getInt("senslvl", 3);
  minDetectSpeed = (float)preferences.getInt("minspd", 15);
  speedOffset = preferences.getFloat("offset", 0.0f);
  speedCooldownSec = preferences.getInt("cooldown", 4);
  peakWindowMs = preferences.getInt("window", 2000);
  onboardSpeakerEnabled = preferences.getBool("speaker", true);
  currentSessionId = preferences.getInt("sessId", 1);
  preferences.end();

  // IMPORTANT: Sessions are natively handled by LittleFS! SD Card used only for WAV files.
  if (LittleFS.begin(true)) {
    LittleFS.mkdir("/sessions"); 
    activeSessionFile = "/sessions/sess_" + String(currentSessionId) + ".csv";
    if (!LittleFS.exists(activeSessionFile)) {
      File f = LittleFS.open(activeSessionFile, FILE_WRITE);
      if (f) { f.println("SPEED,UNIT"); f.close(); }
    }
    loadActiveSessionTopHits();   // restore top-N RAM if resuming after a reboot
  }

  // Attempt SD mount on the card's OWN dedicated SPI bus (pins 18/19/23).
  // Earlier versions wrongly reached for the card over the touchscreen bus,
  // which is why the card mounted-but-never-read. We still deassert the TFT
  // and touch chip-selects first so neither device interferes during init.
  pinMode(TFT_CS, OUTPUT);
  digitalWrite(TFT_CS, HIGH);
  pinMode(XPT2046_CS, OUTPUT);
  digitalWrite(XPT2046_CS, HIGH);

  sdMounted = checkSdCardPresent();

  // Report whether the spoken-number WAV files are actually present, since
  // missing files are a common "connects but plays nothing" cause.
  if (sdMounted) {
    sdBusClaim();
    const char* probe[] = {"/0.wav", "/1.wav", "/point.wav", "/mph.wav"};
    for (int i = 0; i < 4; i++) {
      Serial.print("[SD] ");
      Serial.print(probe[i]);
      Serial.println(SD.exists(probe[i]) ? " : found" : " : MISSING");
    }
    sdBusRelease();
  } else {
    Serial.println("[SD] Card not available - speed call-outs will be silent.");
  }

  // Register the web routes. WiFi is brought up just below (always-on now).
  server.on("/", handleRoot);
  server.on("/api/speed", handleApiLastSpeed);
  server.on("/api/live", handleApiLive);
  server.on("/api/sessions", handleApiSessions);
  server.on("/api/session", handleApiSession);
  server.on("/api/delhit", handleApiDeleteHit);
  server.on("/api/export", handleApiExport);
  server.on("/api/rename", handleApiRename);
  server.on("/api/continue", handleApiContinue);
  server.on("/api/togglesession", handleApiToggleSession);
  server.on("/api/toggleunit", handleApiToggleUnit);
  server.on("/api/calib", handleApiCalib);
  server.on("/api/setcalib", handleApiSetCalib);
  server.on("/api/readradar", handleApiReadRadar);
  server.on("/api/delsession", handleApiDeleteSession);
  server.onNotFound(handleCaptivePortal);   // captive portal catch-all

  // Push the saved calibration (min speed / angle / sensitivity) and output
  // format to the radar module. Sent at the end of setup so the module has
  // finished powering up and is ready to accept the commands.
  configureRadarHardware();

  // Bring up the WiFi phone-panel and show the main screen.
  startWifiAP();
  currentScreen = SCREEN_MAIN;
  drawUI();
}

void loop() {
  unsigned long loopT0 = micros();

  // Service the WiFi softAP / DNS / web server (WiFi is always up now).
  if (wifiActive) {
    dnsServer.processNextRequest();
    server.handleClient();
  }
  serviceAudio();
  // When a speed call-out finishes playing, (re)start the cool-down from that
  // moment so the next reading waits the full cool-down AFTER the audio, not
  // after the commit. (When muted there is no audio, so the baseline holds.)
  {
    static bool wasAnnouncing = false;
    bool nowAnnouncing = (wavPlaying || queueHead != queueTail);   // mid-word OR queued
    if (wasAnnouncing && !nowAnnouncing) speedCooldownUntil = millis() + (unsigned long)speedCooldownSec * 1000UL;
    wasAnnouncing = nowAnnouncing;
  }
  processTouch();

  // Peak-hold: once the window since the first reading of an event has elapsed,
  // commit the highest speed seen (records + announces it once).
  if (peakHoldActive && millis() - peakHoldStartMs >= (unsigned long)peakWindowMs) {
    commitPeakReading();
  }

  // If a session export was deferred because no SD card was present,
  // periodically re-check for a card and export automatically once found.
  if (sessionPendingExport && millis() - lastSdCheckMs > 3000) {
    lastSdCheckMs = millis();
    if (checkSdCardPresent()) {
      sdMounted = true;
      exportSessionFileFromDisk(pendingExportFile);
      sessionPendingExport = false;
      if (currentScreen == SCREEN_SESSION_VIEW && viewingSessionFile == pendingExportFile) {
        sessionExportStatus = "Card detected - exported automatically.";
        drawUI();
      }
    }
  }

  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    if (input.length() > 0) {
      if (!input.startsWith("V")) input = "V+" + input;
      Serial.println("[TEST] Serial input -> " + input);
      processRadarData(input);
    }
  }

  // Drain up to 32 complete radar frames this pass (not just one), parsing
  // byte-by-byte so we never block on a partial line. The cap guarantees the
  // loop can't get stuck even under continuous input -- the 2KB UART buffer
  // holds the rest for next pass. Peak-hold keeps the highest regardless.
  {
    static char rxbuf[24];
    static uint8_t rxlen = 0;
    int framesThisPass = 0;
    while (Serial2.available() > 0 && framesThisPass < 32) {
      char c = (char)Serial2.read();
      if (c == '\n' || c == '\r') {
        if (rxlen > 0) { rxbuf[rxlen] = 0; processRadarData(String(rxbuf)); rxlen = 0; framesThisPass++; }
      } else if (rxlen < sizeof(rxbuf) - 1) {
        rxbuf[rxlen++] = c;
      } else {
        rxlen = 0;   // overrun on a malformed line: drop it
      }
    }
  }

#if DIAG_ENABLED
  // --- 1Hz diagnostics over USB serial (received vs committed tells us if fast
  // hits are being DROPPED by the CYD vs never SEEN by the radar; maxLoop shows
  // the worst blocking; heap watches for the slow leak behind the reboots). ---
  {
    unsigned long dt = micros() - loopT0;
    if (dt > diagMaxLoopUs) diagMaxLoopUs = dt;
    if (millis() - diagLastMs >= 1000) {
      Serial.printf("[DIAG] rx/s=%lu maxSeen=%.1f junk=%lu commit/s=%lu maxLoop=%lums heap=%u\n",
                    diagFramesRx, diagMaxSeen, diagJunk, diagCommits, diagMaxLoopUs / 1000, (unsigned)ESP.getFreeHeap());
      diagFramesRx = 0; diagCommits = 0; diagMaxLoopUs = 0; diagMaxSeen = 0; diagJunk = 0; diagLastMs = millis();
    }
  }
#endif
}