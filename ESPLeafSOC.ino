// ESPLeafSOC.ino
// ==============
// Branch: round-full-colour-TFT-display
// ESP32 / LilyGo T-CAN485 - round 1.28" 240x240 GC9A01 gauge display
// Original project: https://github.com/PaulKennett/LeafSOCdisplay
// This fork:        https://github.com/Mozzie-AU/ESPLeafSOC
//
// Authors:
//   Ray (Mozzie-AU) - hardware build, testing, project direction
//   Claude (Anthropic AI) - ESP32 refactor, code architecture assistance
//
// What's different on this branch vs master (OLED/rect-TFT):
//   - All OLED (U8g2) and square/rectangular TFT display code removed.
//   - Single GC9A01 240x240 round display via LovyanGFX, hardware SPI on
//     the same 5-pin header used by the OLED (CLK/MOSI/CS/DC/RST).
//   - No more multi-page display / test-mode page cycling - the round
//     display only ever shows one combined gauge layout:
//       * Range figure, large, dead centre of the screen
//       * kWh figure, smaller font, centred directly above the range
//       * SOC% figure, smaller font, centred at the bottom
//   - 20-segment colour arc ring around the perimeter, running from the
//     7 o'clock position clockwise (through 12) to the 5 o'clock position
//     (300 degrees of sweep, 60 degree gap left at the bottom/6 o'clock).
//     Segments light up left-to-right as SOC% rises, coloured on a
//     6-stop gradient: red -> orange -> yellow -> blue -> green -> white
//     (4 segments per colour band, linearly blended segment-to-segment).
//   - The range figure itself is drawn in the SAME gradient colour,
//     picked at the point on the gradient corresponding to current SOC%
//     (white at 100%, grading down to red as the battery depletes) - so
//     the big number and the ring always tell a consistent story.
//   - Backlight brightness is PWM-controlled via IO12, adjustable from
//     the web portal (0-255) and stored in NVS. NOTE (hardware TODO):
//     IO12 / BLK still needs to be added to the adapter PCB schematic -
//     see project notes. On the existing 5-pin OLED header this is a
//     new wire, not present on old installs.
//
// Hardware: LilyGo T-CAN485 (confirmed from LilyGO pinout diagram)
//   CAN TX:  GPIO27 (required by TWAI driver but not driven - listen-only mode)
//   CAN RX:  GPIO26
//   CAN SE:  GPIO23 (SN65HVD231 silent/enable - must be driven LOW to enable RX)
//   WS2812:  GPIO4  (onboard RGB LED, CAN status indicator - unchanged)
//   GC9A01 round display (hardware SPI, reuses the 12-pin IO header):
//     CLK:   GPIO33
//     MOSI:  GPIO32
//     CS:    GPIO25
//     DC:    GPIO18
//     RST:   GPIO5
//     BL:    GPIO12  (PWM backlight brightness control - NEW for this branch)
//
// Libraries required:
//   LovyanGFX     - GC9A01 round display (https://github.com/lovyan03/LovyanGFX)
//   ESPAsyncWebServer + AsyncTCP - WiFi config portal
//   Preferences   - NVS storage (built into ESP32 Arduino core)
//   FastLED       - WS2812 LED
//   driver/twai.h - CAN bus (built into ESP32 Arduino core)
//
// ============================================================
// TODO (this branch):
//   1. Confirm LovyanGFX fillArc() angle convention on real hardware -
//      code below assumes 0 degrees = 12 o'clock, increasing clockwise.
//      If the ring appears rotationally offset, adjust ANGLE_OFFSET_DEG.
//   2. Tune GAUGE_R0/GAUGE_R1 (ring radius band) and font sizes once
//      the physical display is on the bench - values below are a
//      starting estimate for a 240x240 panel, not yet hardware-verified.
//   3. Add IO12 (BLK) to the adapter PCB schematic/gerber.
// ============================================================
// Hardware note: IO12/BLK has been added to the adapter PCB schematic
// and new boards are on order - the wiring above is confirmed, not
// speculative, as of this revision.
//
// Rotation: 4-way (0/90/180/270) now supported in setup - see
// displayRotation (stored in NVS as degrees) and the web portal select.
//
// Captive portal: DNSServer now catches all DNS queries in AP mode and
// redirects to our own IP, with the standard OS probe URLs (Android/
// iOS/macOS/Windows/Firefox) redirected too - this is what triggers the
// automatic "Sign in to network" popup, so the portal is reachable
// without relying on mDNS (which is unreliable on Android in particular).

#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <ESPmDNS.h>
#include <FastLED.h>
#include "driver/twai.h"
#include <DNSServer.h>
#include <SPI.h>
#include <FS.h>
#include <SD.h>

// ------------------------------------------------------------
// Version
// ------------------------------------------------------------
#define VERSION   "ESPLeafSOC v1.1-round-tft (dev)"
#define DATE      "July 2026"
#define AUTHOR    "Mozzie-AU"

// ------------------------------------------------------------
// Hardware pin definitions
// ------------------------------------------------------------
#define CAN_TX_PIN      27
#define CAN_RX_PIN      26
#define CAN_SE_PIN      23
// TFT_CLK_PIN / TFT_MOSI_PIN / TFT_CS_PIN / TFT_DC_PIN / TFT_RST_PIN /
// TFT_BL_PIN now live in LGFX_GC9A01.h alongside the LGFX class itself
#define WS2812_PIN      4
#define WS2812_COUNT    1
// SD card (TF slot), SPI - per LilyGO's official T-CAN485 pinout table.
// Separate SPI peripheral (HSPI) to the display's (VSPI), so no bus
// contention with the GC9A01 - see LGFX_GC9A01.h.
#define SD_MISO_PIN     2
#define SD_MOSI_PIN     15
#define SD_SCLK_PIN     14
#define SD_CS_PIN       13

// ------------------------------------------------------------
// CAN / Leaf constants (unchanged from master)
// ------------------------------------------------------------
#define GIDS_TURTLE     8
#define WH_PER_GID      75.0F

// ------------------------------------------------------------
// WiFi AP settings
// ------------------------------------------------------------
#define WIFI_SSID       "ESPLeafSOC"
#define WIFI_PASSWORD   "leafsoc1"
#define WIFI_PORTAL_TIMEOUT_S  60

// ------------------------------------------------------------
// NVS key names (Preferences namespace "leafsoc")
// ------------------------------------------------------------
#define NVS_NAMESPACE     "leafsoc"
#define NVS_KM_PER_KWH    "kmkwh"
#define NVS_ROTATION      "rotation"
#define NVS_BRIGHTNESS    "brightness"
#define NVS_DEBUG_LOG     "dbglog"

// ------------------------------------------------------------
// LovyanGFX panel/bus configuration for GC9A01, 240x240 round
// (class + display pin defines live in LGFX_GC9A01.h)
// ------------------------------------------------------------
#include "LGFX_GC9A01.h"

LGFX gfx;

// Off-screen composition buffer - the whole gauge is drawn here, then
// pushed to the panel in one transfer. Drawing (fillScreen + 20 arc
// segments + text) direct to the panel over SPI was visible as a black
// flash on every redraw; compositing first avoids the panel ever
// showing an intermediate/blank frame. 240x240 @ 16-bit = 115200 bytes,
// comfortably within a plain ESP32's internal SRAM even with WiFi/
// AsyncWebServer running - no PSRAM required for this.
static LGFX_Sprite canvas(&gfx);
bool canvasReady = false;   // true once canvas.createSprite() succeeds - see drawGauge()

// ------------------------------------------------------------
// LED (unchanged - CAN status indicator, separate to the display)
// ------------------------------------------------------------
CRGB leds[WS2812_COUNT];

enum LedState { LED_BOOT, LED_CAN_STATUS, LED_SAVED };
LedState ledState = LED_BOOT;
unsigned long savedFlashStart = 0;

// ------------------------------------------------------------
// Runtime variables (unchanged from master)
// ------------------------------------------------------------
uint16_t rawGids     = 0;
uint16_t rawGids2    = 0;
uint16_t rawSoc2     = 0;
uint16_t rawSoc      = 0;
uint8_t  rawSoh      = 0;
float    SocPct      = 0.0F;
float    kWh         = 0.0F;
int      range       = 0;

unsigned long lastCanRxTime = 0;
#define CAN_TIMEOUT_MS  1500

// ------------------------------------------------------------
// Settings (loaded from NVS on boot)
// ------------------------------------------------------------
Preferences prefs;

float    kmPerKwh        = 6.4F;
int      displayRotation = 0;      // degrees: 0, 90, 180, or 270 - 0 is now
                                    // the default (connector at bottom)
int      brightness      = 180;    // 0-255, IO12 PWM

bool     displayNeedsUpdate = false;

// ------------------------------------------------------------
// SD card debug logging - separate SPI bus (HSPI) to the display's
// (VSPI). Off by default; toggled from the web portal, persisted to
// NVS. One CSV file per logging session (LOG0001.CSV, LOG0002.CSV, ...)
// so sessions don't run together, throttled to once a second so it
// can't fill the card or block the main loop for long on a slow write.
// ------------------------------------------------------------
SPIClass sdSPI(HSPI);
bool     sdReady          = false;   // true once SD.begin() succeeds
bool     debugLogEnabled  = false;   // loaded from NVS, toggled via portal
File     logFile;
char     logFileName[32]  = "";
unsigned long lastLogWriteMs = 0;
#define LOG_INTERVAL_MS 1000

// ------------------------------------------------------------
// Web server
// ------------------------------------------------------------
AsyncWebServer server(80);
DNSServer dnsServer;   // catches all DNS queries in AP mode and redirects
                       // them to our own IP - see initWifi(). This is what
                       // triggers the OS's automatic "Sign in to network"
                       // captive-portal popup, so the portal is reachable
                       // even when mDNS doesn't resolve (notably Android).
bool wifiActive = false;
unsigned long wifiStartTime = 0;

// ------------------------------------------------------------
// Gauge ring geometry / colour gradient
// ------------------------------------------------------------
#define GAUGE_SEGMENTS   20
#define GAUGE_CX         120
#define GAUGE_CY         120
#define GAUGE_R0         104   // inner radius of ring band
#define GAUGE_R1         118   // outer radius of ring band
#define GAUGE_START_DEG  210   // 7 o'clock, clockwise sweep from here
#define GAUGE_SWEEP_DEG  300   // to 5 o'clock (leaves 60 deg gap at bottom)
#define GAUGE_GAP_DEG    2.0F  // visual gap between segments
#define ANGLE_OFFSET_DEG (-90.0F) // ring rotated 90deg anticlockwise vs text -
                                // bump further if still rotationally offset
#define RANGE_FONT_SCALE 1.2F   // range digits 20% larger than base Font7 size
#define RANGE_COLOR_R 0         // static "aqua blue" for range digits/icon -
#define RANGE_COLOR_G 190       // adjust here if the shade needs tuning once
#define RANGE_COLOR_B 255       // seen on the physical panel

// 6-stop gradient: red -> orange -> yellow -> blue -> green -> white
// 5 bands across 20 segments = 4 segments per band, linearly blended
// segment-to-segment rather than hard-stepped.
struct GradColor { uint8_t r, g, b; };
const GradColor GRADIENT_STOPS[6] = {
  {255,   0,   0},   // red    - empty
  {255, 140,   0},   // orange
  {255, 220,   0},   // yellow
  { 30,  90, 255},   // blue
  {  0, 200,  60},   // green
  {255, 255, 255},   // white  - full
};

// frac: 0.0 = empty (red) .. 1.0 = full (white)
GradColor gradientColor(float frac) {
  frac = constrain(frac, 0.0F, 1.0F);
  float scaled = frac * 5.0F;           // 5 bands between 6 stops
  int   band   = (int)scaled;
  if (band > 4) band = 4;
  float t = scaled - band;
  const GradColor& a = GRADIENT_STOPS[band];
  const GradColor& b = GRADIENT_STOPS[band + 1];
  GradColor out;
  out.r = (uint8_t)(a.r + (b.r - a.r) * t);
  out.g = (uint8_t)(a.g + (b.g - a.g) * t);
  out.b = (uint8_t)(a.b + (b.b - a.b) * t);
  return out;
}

// ------------------------------------------------------------
// Forward declarations
// ------------------------------------------------------------
void loadSettings();
void saveSettings();
void initSD();
void startDebugLog();
void stopDebugLog();
void writeDebugLogRow();
void initCAN();
void initWifi();
void stopWifi();
void processCanMessage(uint32_t id, uint8_t* data);
void updateDisplay();
void drawGauge();
void drawRangeIcon(lgfx::LovyanGFX& d, int cx, int cy, uint32_t color);
void updateLed();

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  Serial.println(VERSION);

  FastLED.addLeds<WS2812B, WS2812_PIN, GRB>(leds, WS2812_COUNT);
  FastLED.setBrightness(40);
  leds[0] = CRGB::Blue;
  FastLED.show();

  pinMode(CAN_SE_PIN, OUTPUT);
  digitalWrite(CAN_SE_PIN, LOW);

  loadSettings();

  initSD();
  if (debugLogEnabled) {
    startDebugLog();   // no-ops safely if the card isn't present
  }

  gfx.init();
  gfx.setRotation(displayRotation / 90);   // LovyanGFX: 0=0,1=90,2=180,3=270 deg

  canvas.setColorDepth(16);
  canvasReady = (canvas.createSprite(240, 240) != nullptr);
  if (!canvasReady) {
    Serial.println("WARNING: canvas.createSprite() failed - low heap? "
                    "Falling back to direct-to-panel drawing (flickery "
                    "but functional) instead of risking a crash.");
  }
  gfx.setBrightness(0);           // backlight OFF until content is drawn -
                                  // avoids a garbage/blank-frame flash on
                                  // cold power-up
  gfx.fillScreen(TFT_BLACK);

  // Splash screen - small font, several short lines so nothing gets
  // clipped by the round bezel (a wider single-line font clipped badly
  // on early builds - see project notes).
  gfx.setTextDatum(lgfx::middle_center);
  gfx.setTextColor(TFT_WHITE);
  gfx.setFont(&fonts::Font2);
  gfx.setTextSize(1);
  int splashY = 66;
  const int splashStep = 20;
  gfx.drawString("ESPLeafSOC v1.1", GAUGE_CX, splashY); splashY += splashStep;
  gfx.drawString("round-tft branch", GAUGE_CX, splashY); splashY += splashStep;
  gfx.drawString("Based on Paul Kennett's", GAUGE_CX, splashY); splashY += splashStep;
  gfx.drawString("LeafSOCdisplay project", GAUGE_CX, splashY); splashY += splashStep;
  gfx.drawString("Fork: Mozzie-AU", GAUGE_CX, splashY); splashY += splashStep;
  gfx.drawString("github.com/Mozzie-AU", GAUGE_CX, splashY); splashY += splashStep;
  gfx.drawString("/ESPLeafSOC", GAUGE_CX, splashY);

  gfx.setBrightness(brightness);  // content is ready - backlight on now
  unsigned long splashStart = millis();

  initWifi();
  initCAN();

  // Hold the splash for a fixed minimum, regardless of how long WiFi/mDNS
  // and CAN setup above actually took (those can vary run to run, which
  // previously made total splash time inconsistent - see project notes).
  #define SPLASH_MIN_MS 1800
  unsigned long splashElapsed = millis() - splashStart;
  if (splashElapsed < SPLASH_MIN_MS) {
    delay(SPLASH_MIN_MS - splashElapsed);
  }

  // Always draw the gauge once here, regardless of whether any CAN
  // message has arrived yet. Without this, the splash could be stuck on
  // screen indefinitely if CAN data is slow to start (or absent) - the
  // main loop only redraws when rawGids/rawSoc actually change from
  // their initial 0, so it would otherwise never take over from the
  // splash at all. This draws the "waiting for data" placeholder state
  // (dash bars, --%, neutral grey) if nothing has arrived yet, or the
  // first real reading if it has.
  updateDisplay();
  rawGids2 = rawGids;
  rawSoc2  = rawSoc;
}

// ============================================================
// MAIN LOOP
// ============================================================
void loop() {
  if (wifiActive) {
    dnsServer.processNextRequest();
    if (WiFi.softAPgetStationNum() > 0) {
      wifiStartTime = millis();
    } else if (millis() - wifiStartTime > WIFI_PORTAL_TIMEOUT_S * 1000UL) {
      stopWifi();
    }
  }

  twai_message_t message;
  if (twai_receive(&message, pdMS_TO_TICKS(10)) == ESP_OK) {
    if (!(message.rtr)) {
      processCanMessage(message.identifier, message.data);
    }
  }

  if (rawGids != rawGids2 || rawSoc != rawSoc2 || displayNeedsUpdate) {
    displayNeedsUpdate = false;
    updateDisplay();
    rawGids2 = rawGids;
    rawSoc2  = rawSoc;
  }

  writeDebugLogRow();

  updateLed();
}

// ============================================================
// SETTINGS - NVS load/save
// ============================================================
void loadSettings() {
  prefs.begin(NVS_NAMESPACE, false);

  kmPerKwh = prefs.getFloat(NVS_KM_PER_KWH, 6.4F);
  if (kmPerKwh < 1.0F || kmPerKwh > 20.0F) kmPerKwh = 6.4F;

  displayRotation = prefs.getInt(NVS_ROTATION, 0);
  if (displayRotation != 0 && displayRotation != 90 &&
      displayRotation != 180 && displayRotation != 270) displayRotation = 0;

  brightness = prefs.getInt(NVS_BRIGHTNESS, 180);
  if (brightness < 0 || brightness > 255) brightness = 180;

  debugLogEnabled = prefs.getBool(NVS_DEBUG_LOG, false);

  prefs.end();

  Serial.printf("Settings loaded: kmPerKwh=%.2f rotation=%d brightness=%d "
                "debugLog=%d\n",
                kmPerKwh, displayRotation, brightness, debugLogEnabled);
}

void saveSettings() {
  prefs.begin(NVS_NAMESPACE, false);
  prefs.putFloat(NVS_KM_PER_KWH, kmPerKwh);
  prefs.putInt(NVS_ROTATION, displayRotation);
  prefs.putInt(NVS_BRIGHTNESS, brightness);
  prefs.putBool(NVS_DEBUG_LOG, debugLogEnabled);
  prefs.end();

  // Reconcile actual logging state to the (possibly just-changed) setting,
  // rather than tracking a separate "was it on before" flag - idempotent,
  // and handles the SD card being absent (logFile just stays closed).
  if (debugLogEnabled && !logFile) {
    startDebugLog();
  } else if (!debugLogEnabled && logFile) {
    stopDebugLog();
  }

  gfx.setRotation(displayRotation / 90);
  gfx.setBrightness(brightness);

  ledState = LED_SAVED;
  savedFlashStart = millis();
  Serial.println("Settings saved to NVS");
}

// ============================================================
// SD CARD - debug logging (separate SPI bus to the display, see
// SD_*_PIN defines above)
// ============================================================
void initSD() {
  sdSPI.begin(SD_SCLK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  sdReady = SD.begin(SD_CS_PIN, sdSPI);
  if (sdReady) {
    Serial.printf("SD card ready: %llu MB total, %llu MB used\n",
                  SD.totalBytes() / (1024ULL * 1024ULL),
                  SD.usedBytes()  / (1024ULL * 1024ULL));
  } else {
    Serial.println("SD card not found/not readable - debug logging "
                    "unavailable this boot (card absent is fine if you "
                    "don't have one in yet).");
  }
}

// Finds the next unused LOG####.CSV name so each logging session gets
// its own file rather than sessions running together in one growing log.
void findNextLogFileName() {
  for (int i = 1; i <= 9999; i++) {
    snprintf(logFileName, sizeof(logFileName), "/LOG%04d.CSV", i);
    if (!SD.exists(logFileName)) return;
  }
  // Fell through 9999 files (very unlikely) - overwrite the last one
  // rather than refuse to log at all.
  snprintf(logFileName, sizeof(logFileName), "/LOG9999.CSV");
}

void startDebugLog() {
  if (!sdReady) {
    Serial.println("Debug log requested but SD card is not ready - "
                    "skipping (check the diagnostics page for SD status).");
    return;
  }
  findNextLogFileName();
  logFile = SD.open(logFileName, FILE_WRITE);
  if (!logFile) {
    Serial.printf("Debug log: failed to open %s for writing\n", logFileName);
    return;
  }
  logFile.println("millis,rawGids,rawSoc,socPct,kWh,range,rawSoh,"
                   "canAgeMs,freeHeap,canvasReady,wifiActive");
  logFile.flush();
  lastLogWriteMs = millis();
  Serial.printf("Debug log started: %s\n", logFileName);
}

void stopDebugLog() {
  if (logFile) {
    logFile.close();
    Serial.printf("Debug log closed: %s\n", logFileName);
  }
}

void writeDebugLogRow() {
  if (!debugLogEnabled || !sdReady || !logFile) return;
  if (millis() - lastLogWriteMs < LOG_INTERVAL_MS) return;
  lastLogWriteMs = millis();

  unsigned long canAge = (lastCanRxTime == 0) ? 0 : (millis() - lastCanRxTime);
  logFile.printf("%lu,%u,%u,%.1f,%.1f,%d,%u,%lu,%u,%d,%d\n",
                 millis(), rawGids, rawSoc, SocPct, kWh, range, rawSoh,
                 canAge, ESP.getFreeHeap(), (int)canvasReady, (int)wifiActive);
  logFile.flush();   // flush (not close) after every row - survives a
                      // sudden power loss without the cost of reopening
                      // the file each time
}

// ============================================================
// CAN - init and message processing (unchanged from master)
// ============================================================
void initCAN() {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
    (gpio_num_t)CAN_TX_PIN,
    (gpio_num_t)CAN_RX_PIN,
    TWAI_MODE_LISTEN_ONLY
  );
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    Serial.println("ERROR: TWAI driver install failed");
    return;
  }
  if (twai_start() != ESP_OK) {
    Serial.println("ERROR: TWAI start failed");
    return;
  }
  Serial.println("TWAI CAN started (listen-only, 500kbps)");
}

void processCanMessage(uint32_t id, uint8_t* data) {
  if (id == 0x5BC) {
    rawGids = (data[0] << 2) | (data[1] >> 6);
    kWh   = ((float)rawGids * WH_PER_GID) / 1000.0F;
    range = (int)(kmPerKwh * ((rawGids - GIDS_TURTLE) * WH_PER_GID) / 1000.0F);
    rawSoh = (data[4] >> 1) & 0x7F;
    lastCanRxTime = millis();
    if (ledState != LED_SAVED) ledState = LED_CAN_STATUS;

  } else if (id == 0x55B) {
    rawSoc  = (data[0] << 2) | (data[1] >> 6);
    SocPct  = rawSoc / 10.0F;
    lastCanRxTime = millis();
    if (ledState != LED_SAVED) ledState = LED_CAN_STATUS;
  }
}

// ============================================================
// DISPLAY - single gauge layout
// ============================================================
void updateDisplay() {
  drawGauge();
}

// Simple vector fuel-pump silhouette, drawn with primitives (no icon font
// needed). Sized to sit in roughly one digit's width, to the left of the
// range figure. Proportions are a first guess - not yet checked against
// the physical panel, tweak ICON_* below once it's visible on hardware.
#define ICON_W 24
#define ICON_H 31
void drawRangeIcon(lgfx::LovyanGFX& d, int cx, int cy, uint32_t color) {
  int left = cx - ICON_W / 2;
  int top  = cy - ICON_H / 2;

  // Pump cabinet body
  d.drawRoundRect(left, top + 7, 14, 24, 2, color);
  // Little "screen" on the cabinet
  d.drawRect(left + 2, top + 11, 10, 6, color);
  // Pump head / top cap
  d.fillRect(left + 1, top + 4, 12, 4, color);
  // Hose from the head, out and down to a nozzle
  d.drawLine(left + 13, top + 5, left + 22, top + 12, color);
  d.drawLine(left + 22, top + 12, left + 22, top + 24, color);
  // Nozzle
  d.fillTriangle(left + 18, top + 24, left + 25, top + 24, left + 22, top + 30, color);
}

void drawGauge() {
  // Fall back to drawing straight to the panel if the sprite failed to
  // allocate (e.g. low heap) - keeps the display working (with the
  // original flicker) instead of risking a crash on a null sprite buffer.
  lgfx::LovyanGFX& d = canvasReady ? static_cast<lgfx::LovyanGFX&>(canvas)
                                    : static_cast<lgfx::LovyanGFX&>(gfx);
  if (!canvasReady) gfx.startWrite();

  d.fillScreen(TFT_BLACK);

  // haveSoc/haveGids track whether each CAN message has actually been
  // seen since boot - used to avoid colouring/labelling the gauge as if
  // real data were present (e.g. false "0% = red") before it has.
  bool haveSoc  = (rawSoc  != 0);
  bool haveGids = (rawGids != 0);

  float frac = constrain(SocPct / 100.0F, 0.0F, 1.0F);
  int litSegments = haveSoc ? (int)round(frac * GAUGE_SEGMENTS) : 0;

  // --- 20-segment colour ring, 7 o'clock -> clockwise -> 5 o'clock ---
  float segSweep = (float)GAUGE_SWEEP_DEG / GAUGE_SEGMENTS;
  for (int i = 0; i < GAUGE_SEGMENTS; i++) {
    float segFrac = (i + 0.5F) / GAUGE_SEGMENTS;  // colour sampled at segment centre
    GradColor c = gradientColor(segFrac);
    uint32_t color = (i < litSegments)
      ? d.color888(c.r, c.g, c.b)
      : d.color888(30, 30, 30);   // unlit segments - dim grey background

    float a0 = ANGLE_OFFSET_DEG + GAUGE_START_DEG + i * segSweep + (GAUGE_GAP_DEG / 2.0F);
    float a1 = ANGLE_OFFSET_DEG + GAUGE_START_DEG + (i + 1) * segSweep - (GAUGE_GAP_DEG / 2.0F);
    // NOTE: fillArc angle convention assumed 0 deg = 12 o'clock, clockwise.
    // Verify on hardware - see TODO #1 at top of file.
    d.fillArc(GAUGE_CX, GAUGE_CY, GAUGE_R0, GAUGE_R1, a0, a1, color);
  }

  // --- Range figure - large, dead centre ---
  // Layout: [icon]  157  km   - grouped and centred as a whole.
  // Range figure + icon are a static "aqua blue" (was white, then a
  // gradient) - white wasn't the look wanted either way; the ring
  // segments below keep their own colour gradient regardless.
  uint32_t rangeColor888 = d.color888(RANGE_COLOR_R, RANGE_COLOR_G, RANGE_COLOR_B);

  char rangeBuf[8];
  snprintf(rangeBuf, sizeof(rangeBuf), "%d", range);

  d.setFont(&fonts::Font7);   // 7-seg style numeral font
  d.setTextSize(RANGE_FONT_SCALE);
  // Fixed reference width ("888") rather than the live string's width -
  // Font7 has no glyph for '-' (a "---" placeholder rendered as blank
  // and threw the layout width to ~0), and a fixed slot also stops the
  // whole icon/number/km group shifting sideways as digit count changes.
  int numW = d.textWidth("888");

  d.setFont(&fonts::Font4);
  d.setTextSize(1);
  int kmCharW = max(d.textWidth("k"), d.textWidth("m"));
  int kmLineH = d.fontHeight();

  const int iconGap = 6;
  int totalW = ICON_W + iconGap + numW + iconGap + kmCharW;
  int startX = GAUGE_CX - totalW / 2;
  int centreY = GAUGE_CY + 6;

  drawRangeIcon(d, startX + ICON_W / 2, centreY, rangeColor888);

  if (haveGids) {
    d.setFont(&fonts::Font7);
    d.setTextSize(RANGE_FONT_SCALE);
    d.setTextDatum(lgfx::middle_right);
    d.setTextColor(rangeColor888);
    d.drawString(rangeBuf, startX + ICON_W + iconGap + numW, centreY);
  } else {
    // No GIDS message seen yet - draw a graphical dash placeholder
    // (guaranteed to render regardless of font glyph coverage) instead
    // of leaving the slot blank.
    int dashY = centreY;
    int dashH = 6;
    int dashGap = 8;
    int dashW = (numW - dashGap * 2) / 3;
    int dashX = startX + ICON_W + iconGap;
    for (int dashIdx = 0; dashIdx < 3; dashIdx++) {
      d.fillRoundRect(dashX + dashIdx * (dashW + dashGap), dashY - dashH / 2,
                      dashW, dashH, 2, rangeColor888);
    }
  }

  // "km" stacked vertically (k above m) rather than side-by-side, so the
  // label uses one character's width instead of two.
  d.setFont(&fonts::Font4);
  d.setTextSize(1);
  d.setTextDatum(lgfx::middle_center);
  d.setTextColor(TFT_WHITE);
  int kmX = startX + ICON_W + iconGap + numW + iconGap + kmCharW / 2;
  d.drawString("k", kmX, centreY - kmLineH / 2 + 1);
  d.drawString("m", kmX, centreY + kmLineH / 2 - 1);

  d.setTextDatum(lgfx::middle_center);

  // --- kWh figure - smaller font, centred above the range figure ---
  d.setFont(&fonts::Font4);
  d.setTextSize(1);
  d.setTextColor(TFT_WHITE);
  char kwhBuf[10];
  if (haveGids) {
    snprintf(kwhBuf, sizeof(kwhBuf), "%.1f kWh", kWh);
  } else {
    snprintf(kwhBuf, sizeof(kwhBuf), "--.- kWh");
  }
  d.drawString(kwhBuf, GAUGE_CX, GAUGE_CY - 46);

  // --- SOC% figure - smaller font, centred at the bottom ---
  d.setFont(&fonts::Font4);
  d.setTextSize(1);
  d.setTextColor(TFT_WHITE);
  char socBuf[8];
  if (haveSoc) {
    snprintf(socBuf, sizeof(socBuf), "%.0f%%", SocPct);
  } else {
    snprintf(socBuf, sizeof(socBuf), "--%%");
  }
  d.drawString(socBuf, GAUGE_CX, GAUGE_CY + 90);

  if (canvasReady) {
    canvas.pushSprite(0, 0);
  } else {
    gfx.endWrite();
  }
}

// ============================================================
// WIFI - config portal (simplified: no page/OLED-driver options)
// ============================================================
void initWifi() {
  WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("WiFi AP started: SSID=%s IP=%s\n",
                WIFI_SSID, WiFi.softAPIP().toString().c_str());

  // Captive portal: catch every DNS query and answer with our own IP, so
  // phones/laptops connecting to the AP auto-prompt "Sign in to network"
  // and land on the config page directly - no reliance on mDNS, which is
  // unreliable on Android in particular.
  dnsServer.start(53, "*", WiFi.softAPIP());

  if (MDNS.begin("espleafsoc")) {
    Serial.println("mDNS started: http://espleafsoc.local");
    MDNS.addService("http", "tcp", 80);
  } else {
    Serial.println("mDNS start failed - use 192.168.4.1");
  }

  server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) {
    String html = "<!DOCTYPE html><html><head>"
      "<meta name='viewport' content='width=device-width,initial-scale=1'>"
      "<title>ESPLeafSOC Config</title>"
      "<style>"
      "body{font-family:sans-serif;max-width:400px;margin:20px auto;padding:0 10px}"
      "h2{color:#2a6;margin-bottom:4px}"
      "label{display:block;margin-top:12px;font-weight:bold}"
      "select,input{width:100%;padding:6px;margin-top:4px;font-size:1em;box-sizing:border-box}"
      "input[type=submit]{background:#2a6;color:#fff;border:none;padding:12px;"
      "margin-top:20px;cursor:pointer;border-radius:4px;font-size:1em}"
      ".info{color:#666;font-size:0.85em;margin-top:4px}"
      "table{width:100%;border-collapse:collapse;margin-top:8px}"
      "td{padding:6px 4px;border-bottom:1px solid #eee}"
      "td.val{text-align:right;font-weight:bold;font-family:monospace}"
      "</style></head><body>"

      "<h2>ESPLeafSOC (round display)</h2>"
      "<form action='/save' method='POST'>"

      "<label>km per kWh</label>"
      "<input type='number' name='kmkwh' min='1' max='20' step='0.01' value='"
      + String(kmPerKwh, 2) + "'>"
      "<div class='info'>Your average efficiency. Used to calculate range estimate.</div>"

      "<label>Display Rotation</label>"
      "<select name='rotation'>"
      "<option value='0'"   + String(displayRotation==0  ?" selected":"") + ">0&deg; (default, connector at bottom)</option>"
      "<option value='90'"  + String(displayRotation==90 ?" selected":"") + ">90&deg;</option>"
      "<option value='180'" + String(displayRotation==180?" selected":"") + ">180&deg;</option>"
      "<option value='270'" + String(displayRotation==270?" selected":"") + ">270&deg;</option>"
      "</select>"
      "<div class='info'>Match your physical display mount / connector exit orientation.</div>"

      "<label>Backlight brightness (" + String(brightness) + ")</label>"
      "<input type='range' name='brightness' min='0' max='255' value='" + String(brightness) + "'>"

      "<label style='display:flex;align-items:center;gap:8px;margin-top:16px'>"
      "<input type='checkbox' name='dbglog' value='1' style='width:auto'"
      + String(debugLogEnabled ? " checked" : "") + "> Enable SD debug log</label>"
      "<div class='info'>Logs one row/second (timestamp, GIDS, SOC%, kWh, "
      "range, CAN age, free heap) to a new LOG####.CSV file on the SD "
      "card each time it's turned on.</div>"

      "<input type='submit' value='Save'>"
      "</form>"

      "<h3>Diagnostics</h3>"
      "<table>"
      "<tr><td>Raw GIDS</td><td class='val'>" + String(rawGids) + "</td></tr>"
      "<tr><td>Raw SOC (0.1%)</td><td class='val'>" + String(rawSoc) + "</td></tr>"
      "<tr><td>SOC%</td><td class='val'>" + String(SocPct, 1) + "</td></tr>"
      "<tr><td>SoH%</td><td class='val'>" + String(rawSoh) + "</td></tr>"
      "<tr><td>kWh</td><td class='val'>" + String(kWh, 1) + "</td></tr>"
      "<tr><td>Range (km)</td><td class='val'>" + String(range) + "</td></tr>"
      "<tr><td>CAN age (ms)</td><td class='val'>" +
        String(lastCanRxTime == 0 ? 0 : millis() - lastCanRxTime) + "</td></tr>"
      "<tr><td>SD card</td><td class='val'>" +
        String(sdReady ? "Ready" : "Not found") + "</td></tr>" +
      (sdReady ?
        "<tr><td>SD free space</td><td class='val'>" +
          String((SD.totalBytes() - SD.usedBytes()) / (1024ULL * 1024ULL)) +
          " MB</td></tr>"
        : "") +
      "<tr><td>Debug log</td><td class='val'>" +
        String(logFile ? logFileName : "Off") + "</td></tr>"
      "</table>"

      "</body></html>";
    request->send(200, "text/html", html);
  });

  server.on("/save", HTTP_POST, [](AsyncWebServerRequest* request) {
    if (request->hasParam("kmkwh", true)) {
      kmPerKwh = request->getParam("kmkwh", true)->value().toFloat();
    }
    if (request->hasParam("rotation", true)) {
      displayRotation = request->getParam("rotation", true)->value().toInt();
    }
    if (request->hasParam("brightness", true)) {
      brightness = request->getParam("brightness", true)->value().toInt();
    }
    // Checkbox: present in the POST body only when checked, so its
    // absence means "off" rather than "unchanged" - always set it.
    debugLogEnabled = request->hasParam("dbglog", true);
    saveSettings();
    displayNeedsUpdate = true;
    request->redirect("/");
  });

  // Captive-portal detection endpoints - each OS probes a specific URL to
  // decide whether a "Sign in to network" popup is needed. Redirecting all
  // of them to our own page is what actually triggers that popup.
  server.on("/generate_204", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->redirect("http://192.168.4.1/");   // Android
  });
  server.on("/gen_204", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->redirect("http://192.168.4.1/");   // Android (older)
  });
  server.on("/hotspot-detect.html", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->redirect("http://192.168.4.1/");   // iOS / macOS
  });
  server.on("/library/test/success.html", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->redirect("http://192.168.4.1/");   // older iOS
  });
  server.on("/connecttest.txt", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->redirect("http://192.168.4.1/");   // Windows
  });
  server.on("/ncsi.txt", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->redirect("http://192.168.4.1/");   // Windows NCSI
  });
  server.on("/success.txt", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->redirect("http://192.168.4.1/");   // Firefox
  });
  // Anything else unmatched (other OS variants, favicon requests, etc.) -
  // send it to the config page too, rather than a bare 404.
  server.onNotFound([](AsyncWebServerRequest* request) {
    request->redirect("http://192.168.4.1/");
  });

  server.begin();
  wifiActive = true;
  wifiStartTime = millis();
}

void stopWifi() {
  server.end();
  dnsServer.stop();
  WiFi.softAPdisconnect(true);
  wifiActive = false;
  Serial.println("WiFi portal closed (timeout, no clients)");
}

// ============================================================
// LED state machine (unchanged from master)
// ============================================================
#define LED_SAVED_FADE_MS  3000

void updateLed() {
  unsigned long now = millis();

  switch (ledState) {
    case LED_BOOT: {
      uint8_t b = (uint8_t)(127.5F + 127.5F * sin(now / 500.0F));
      leds[0] = CRGB(0, 0, b);
      FastLED.show();
      break;
    }
    case LED_CAN_STATUS: {
      float staleness;
      if (lastCanRxTime == 0) {
        staleness = 1.0F;
      } else {
        unsigned long age = now - lastCanRxTime;
        staleness = (float)age / (float)CAN_TIMEOUT_MS;
        staleness = constrain(staleness, 0.0F, 1.0F);
      }
      uint8_t redComponent   = (uint8_t)(255.0F * staleness);
      uint8_t greenComponent = (uint8_t)(255.0F * (1.0F - staleness));
      float pulse = 0.4F + 0.6F * (0.5F + 0.5F * sin(now / 500.0F));
      leds[0] = CRGB((uint8_t)(redComponent * pulse), (uint8_t)(greenComponent * pulse), 0);
      FastLED.show();
      break;
    }
    case LED_SAVED: {
      unsigned long elapsed = now - savedFlashStart;
      if (elapsed >= LED_SAVED_FADE_MS) {
        ledState = (wifiActive && lastCanRxTime == 0) ? LED_BOOT : LED_CAN_STATUS;
        break;
      }
      float fadeFraction = 1.0F - ((float)elapsed / (float)LED_SAVED_FADE_MS);
      uint8_t b = (uint8_t)(255.0F * fadeFraction);
      leds[0] = CRGB(b, b, b);
      FastLED.show();
      break;
    }
  }
}
