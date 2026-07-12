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

#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <ESPmDNS.h>
#include <FastLED.h>
#include "driver/twai.h"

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

// ------------------------------------------------------------
// LovyanGFX panel/bus configuration for GC9A01, 240x240 round
// (class + display pin defines live in LGFX_GC9A01.h)
// ------------------------------------------------------------
#include "LGFX_GC9A01.h"

LGFX gfx;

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
// Web server
// ------------------------------------------------------------
AsyncWebServer server(80);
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
void initCAN();
void initWifi();
void stopWifi();
void processCanMessage(uint32_t id, uint8_t* data);
void updateDisplay();
void drawGauge();
void drawRangeIcon(int cx, int cy, uint32_t color);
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

  gfx.init();
  gfx.setRotation(displayRotation / 90);   // LovyanGFX: 0=0,1=90,2=180,3=270 deg
  gfx.setBrightness(brightness);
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

  initWifi();
  initCAN();

  delay(1000);
}

// ============================================================
// MAIN LOOP
// ============================================================
void loop() {
  if (wifiActive) {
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

  if (rawGids != rawGids2 || displayNeedsUpdate) {
    displayNeedsUpdate = false;
    updateDisplay();
    rawGids2 = rawGids;
  }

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

  prefs.end();

  Serial.printf("Settings loaded: kmPerKwh=%.2f rotation=%d brightness=%d\n",
                kmPerKwh, displayRotation, brightness);
}

void saveSettings() {
  prefs.begin(NVS_NAMESPACE, false);
  prefs.putFloat(NVS_KM_PER_KWH, kmPerKwh);
  prefs.putInt(NVS_ROTATION, displayRotation);
  prefs.putInt(NVS_BRIGHTNESS, brightness);
  prefs.end();

  gfx.setRotation(displayRotation / 90);
  gfx.setBrightness(brightness);

  ledState = LED_SAVED;
  savedFlashStart = millis();
  Serial.println("Settings saved to NVS");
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
void drawRangeIcon(int cx, int cy, uint32_t color) {
  int left = cx - ICON_W / 2;
  int top  = cy - ICON_H / 2;

  // Pump cabinet body
  gfx.drawRoundRect(left, top + 7, 14, 24, 2, color);
  // Little "screen" on the cabinet
  gfx.drawRect(left + 2, top + 11, 10, 6, color);
  // Pump head / top cap
  gfx.fillRect(left + 1, top + 4, 12, 4, color);
  // Hose from the head, out and down to a nozzle
  gfx.drawLine(left + 13, top + 5, left + 22, top + 12, color);
  gfx.drawLine(left + 22, top + 12, left + 22, top + 24, color);
  // Nozzle
  gfx.fillTriangle(left + 18, top + 24, left + 25, top + 24, left + 22, top + 30, color);
}

void drawGauge() {
  gfx.startWrite();
  gfx.fillScreen(TFT_BLACK);

  // Current fraction of "full" - drives both the ring fill and the
  // range figure's colour. Using SOC% here (0-100), not range, since
  // SOC% is the BMS-trusted figure (see master branch changelog v13/v14).
  float frac = constrain(SocPct / 100.0F, 0.0F, 1.0F);
  int litSegments = (int)round(frac * GAUGE_SEGMENTS);

  // --- 20-segment colour ring, 7 o'clock -> clockwise -> 5 o'clock ---
  float segSweep = (float)GAUGE_SWEEP_DEG / GAUGE_SEGMENTS;
  for (int i = 0; i < GAUGE_SEGMENTS; i++) {
    float segFrac = (i + 0.5F) / GAUGE_SEGMENTS;  // colour sampled at segment centre
    GradColor c = gradientColor(segFrac);
    uint32_t color = (i < litSegments)
      ? gfx.color888(c.r, c.g, c.b)
      : gfx.color888(30, 30, 30);   // unlit segments - dim grey background

    float a0 = ANGLE_OFFSET_DEG + GAUGE_START_DEG + i * segSweep + (GAUGE_GAP_DEG / 2.0F);
    float a1 = ANGLE_OFFSET_DEG + GAUGE_START_DEG + (i + 1) * segSweep - (GAUGE_GAP_DEG / 2.0F);
    // NOTE: fillArc angle convention assumed 0 deg = 12 o'clock, clockwise.
    // Verify on hardware - see TODO #1 at top of file.
    gfx.fillArc(GAUGE_CX, GAUGE_CY, GAUGE_R0, GAUGE_R1, a0, a1, color);
  }

  // --- Range figure - large, dead centre, coloured on same gradient ---
  // Layout: [icon]  157  km   - grouped and centred as a whole.
  GradColor rangeColor = gradientColor(frac);
  uint32_t rangeColor888 = gfx.color888(rangeColor.r, rangeColor.g, rangeColor.b);
  char rangeBuf[8];
  if (rawGids != 0) {
    snprintf(rangeBuf, sizeof(rangeBuf), "%d", range);
  } else {
    snprintf(rangeBuf, sizeof(rangeBuf), "---");
  }

  gfx.setFont(&fonts::Font7);   // 7-seg style numeral font
  gfx.setTextSize(RANGE_FONT_SCALE);
  int numW = gfx.textWidth(rangeBuf);

  gfx.setFont(&fonts::Font4);
  gfx.setTextSize(1);
  int kmCharW = max(gfx.textWidth("k"), gfx.textWidth("m"));
  int kmLineH = gfx.fontHeight();

  const int iconGap = 6;
  int totalW = ICON_W + iconGap + numW + iconGap + kmCharW;
  int startX = GAUGE_CX - totalW / 2;
  int centreY = GAUGE_CY + 6;

  drawRangeIcon(startX + ICON_W / 2, centreY, rangeColor888);

  gfx.setFont(&fonts::Font7);
  gfx.setTextSize(RANGE_FONT_SCALE);
  gfx.setTextDatum(lgfx::middle_left);
  gfx.setTextColor(rangeColor888);
  gfx.drawString(rangeBuf, startX + ICON_W + iconGap, centreY);

  // "km" stacked vertically (k above m) rather than side-by-side, so the
  // label uses one character's width instead of two.
  gfx.setFont(&fonts::Font4);
  gfx.setTextSize(1);
  gfx.setTextDatum(lgfx::middle_center);
  gfx.setTextColor(TFT_WHITE);
  int kmX = startX + ICON_W + iconGap + numW + iconGap + kmCharW / 2;
  gfx.drawString("k", kmX, centreY - kmLineH / 2 + 1);
  gfx.drawString("m", kmX, centreY + kmLineH / 2 - 1);

  gfx.setTextDatum(lgfx::middle_center);

  // --- kWh figure - smaller font, centred above the range figure ---
  gfx.setFont(&fonts::Font4);
  gfx.setTextSize(1);
  gfx.setTextColor(TFT_WHITE);
  char kwhBuf[10];
  if (rawGids != 0) {
    snprintf(kwhBuf, sizeof(kwhBuf), "%.1f kWh", kWh);
  } else {
    snprintf(kwhBuf, sizeof(kwhBuf), "--.- kWh");
  }
  gfx.drawString(kwhBuf, GAUGE_CX, GAUGE_CY - 46);

  // --- SOC% figure - smaller font, centred at the bottom ---
  gfx.setFont(&fonts::Font4);
  gfx.setTextSize(1);
  gfx.setTextColor(TFT_WHITE);
  char socBuf[8];
  if (rawSoc != 0) {
    snprintf(socBuf, sizeof(socBuf), "%.0f%%", SocPct);
  } else {
    snprintf(socBuf, sizeof(socBuf), "--%%");
  }
  gfx.drawString(socBuf, GAUGE_CX, GAUGE_CY + 90);

  gfx.endWrite();
}

// ============================================================
// WIFI - config portal (simplified: no page/OLED-driver options)
// ============================================================
void initWifi() {
  WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("WiFi AP started: SSID=%s IP=%s\n",
                WIFI_SSID, WiFi.softAPIP().toString().c_str());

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
    saveSettings();
    displayNeedsUpdate = true;
    request->redirect("/");
  });

  server.begin();
  wifiActive = true;
  wifiStartTime = millis();
}

void stopWifi() {
  server.end();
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
