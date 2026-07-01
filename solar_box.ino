/*******************************************************************************
 *  SOLAR POWER SPLITTER CONTROLLER — v5
 *  (LovyanGFX + SD logging + History UI + WebServer + OTA + dynamic thresholds)
 *  Board: ESP32-S3 2.8" ILI9341 + FT6336 touch (ES3C28P, lcdwiki)
 *  Sensor: INA226 (single, on common input, R100 shunt removed, external 50A/75mV shunt)
 *  Relays: IO2 = Relay A (priority, always ON in auto mode)
 *          IO3 = Relay B (auto-ON above threshold / auto-OFF below, hysteresis)
 *
 *  FULL DOCUMENTATION: see README.md and docs/ in this repo.
 *
 *  Wi-Fi access point: SSID "solar-box", password "12345678"
 *  Default device IP: 192.168.4.1
 *
 *  Web dashboard (http://192.168.4.1) tabs:
 *    - Live      — real-time power/voltage/current, relay state, 5-min chart
 *    - Settings  — mode, thresholds (fixed W or dynamic % of recent peak),
 *                  manual relay control, firmware update link
 *    - Calendar / Power / Energy — browse history, download any day's CSV
 *    - Debug     — live boot/sensor log, I2C bus scanner, remote reboot,
 *                  all without a USB cable
 *
 *  OTA firmware updates over Wi-Fi at /update — no USB cable needed after
 *  the first flash (which must use a partition scheme with two app slots,
 *  see README.md).
 *
 *  microSD logging (4-bit SDIO, board's built-in slot)
 *  Pins confirmed by the official lcdwiki pinout table for ES3C28P:
 *    CLK=GPIO38, CMD=GPIO40, D0=GPIO39, D1=GPIO41, D2=GPIO48, D3=GPIO47
 *  Card must be formatted as FAT32.
 *  Log format: /logs/YYYY-MM-DD.csv, rows "epoch,powerW,busV,currentA"
 *
 *  Date/time setup screen at boot (+/- arrows) — kept as a fallback if the
 *  phone hasn't connected to Wi-Fi yet; also settable automatically from
 *  the browser. Time runs through system time()/settimeofday() — no RTC.
 *
 *  CONFIRMED WORKING on this board:
 *    - LovyanGFX display + touch, 1:1 coordinates, 320x240 orientation
 *    - panel offset_rotation=3, touch offset_rotation=2 (see lgfx_config.h)
 *
 *  IMPORTANT: lgfx_config.h must sit in the same folder as this .ino file!
 *  It is board-specific and NOT included in this repo — copy your own.
 *
 *  REQUIRED LIBRARIES (Arduino IDE -> Library Manager):
 *    - LovyanGFX (lovyan03)
 *    - INA226 (Rob Tillaart)
 *    - SD_MMC, WiFi, WebServer, DNSServer, Update — bundled with ESP32 core
 *
 *  Tools -> USB CDC On Boot -> Enabled  (REQUIRED or Serial stays silent)
 *  Tools -> Partition Scheme -> anything with two OTA app slots (REQUIRED
 *    for /update to work — "No OTA" schemes will fail with "not enough
 *    space"). See README.md for board-specific recommendations.
 *
 *  CONNECTING FROM YOUR PHONE:
 *    1. Connect to Wi-Fi network "solar-box" (password "12345678")
 *    2. Open http://192.168.4.1 in the browser
 *    3. Date/time is set automatically when the page loads
 *    4. Everything else (thresholds, relays, history, OTA) is on the same
 *       dashboard
 *******************************************************************************/

#include <LovyanGFX.h>
#include "lgfx_config.h"
#include <Wire.h>
#include <INA226.h>
#include <Preferences.h>
#include <SD_MMC.h>
#include <FS.h>
#include <time.h>
#include <sys/time.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Update.h>
#include <stdarg.h>

// ───────────────────────── DEBUG FLAGS ─────────────────────────
#define ENABLE_SOUND   0   // sound disabled for now — waiting on lcdwiki hardware reply
#define ENABLE_INA226  1
#define ENABLE_SD      1
#define ENABLE_WEBSRV  1

// ───────────────────────── WI-FI / WEB SERVER ─────────────────────────
#define WIFI_AP_SSID     "solar-box"
#define WIFI_AP_PASS     "12345678"

// ───────────────────────── PINS (besides display/touch — those live in lgfx_config.h) ─────────────────────────
#define RELAY_A_PIN      2     // IO2 — priority output
#define RELAY_B_PIN      3     // IO3 — secondary output (auto >110W / <90W)

// I2C for INA226 — reuses the SAME pins as touch (shared bus on the board)
#define I2C_SDA_PIN      16
#define I2C_SCL_PIN      15

// microSD — 4-bit SDIO, board's built-in slot (confirmed by official lcdwiki table)
#define SD_CLK_PIN       38
#define SD_CMD_PIN       40
#define SD_D0_PIN        39
#define SD_D1_PIN        41
#define SD_D2_PIN        48
#define SD_D3_PIN        47

// UI button struct
struct Btn { int x, y, w, h; const char* label; };

// per-day aggregated stats for the Power/Energy tabs
// (hoisted to the top of the file, outside #if/#else — otherwise Arduino
//  auto-prototyping generates a prototype for readDayStats() BEFORE this
//  type is declared and the sketch fails to compile)
struct DayStats {
  bool valid = false;
  int recordCount = 0;
  float peakW = 0;
  float totalWh = 0;
  float lastPowerSamples[60];  // downsampled points for the mini-chart
  int sampleCount = 0;
};

// forward-declarations: these functions are called before their definition
// in several places in the file (web server, date setup screen), and
// Arduino's auto-prototyping doesn't always handle functions that have
// default parameters or are declared inside #if/#endif blocks — so we
// declare them explicitly here.
void drawButton(Btn b, bool active, const char* customLabel = nullptr);
bool inBtn(Btn b, int x, int y);
void fullRedraw();
void drawHistoryScreen();
void setRelayA(bool on);
void setRelayB(bool on);
bool dayHasLog(int year, int month, int day);
DayStats readDayStats(int year, int month, int day);
void calcMonthlyEnergy();
void logMsg(const String& msg);
void logMsgf(const char* fmt, ...);
void scanI2CBus();
void updatePeakWindow();
void updateDynamicThreshold();
unsigned long getRelayBOnSecondsToday();
void drawGraphStatsOverlay();

// ───────────────────────── OBJECTS ─────────────────────────
LGFX tft;
INA226* ina226 = nullptr;
Preferences prefs;

// ───────────────────────── SETTINGS / STATE ─────────────────────────
float THRESHOLD_ON  = 110.0;
float THRESHOLD_OFF = 90.0;

bool autoMode   = true;
bool relayAOn   = false;
bool relayBOn   = false;

float busVoltage = 0;
float currentA   = 0;
float powerW     = 0;

#define GRAPH_POINTS 80
float graphData[GRAPH_POINTS];
int graphIndex = 0;

unsigned long lastReadMs  = 0;
const unsigned long READ_INTERVAL = 500;   // INA226 polling / on-screen graph refresh
const unsigned long LOG_INTERVAL  = 5000;  // SD write — less frequent, to go easy on the card
unsigned long lastLogMs = 0;

// live ring buffer for the web dashboard's mini-chart: one point every
// LIVE_SAMPLE_INTERVAL, holding LIVE_BUFFER_POINTS points (5 minutes @ 5s)
#define LIVE_BUFFER_POINTS 60
float liveBuffer[LIVE_BUFFER_POINTS];
int liveBufferIndex = 0;
int liveBufferCount = 0;
unsigned long lastLiveSampleMs = 0;
const unsigned long LIVE_SAMPLE_INTERVAL = 5000;

// monthly energy counter shown on the main screen ("This month: X.X kWh")
float monthlyKwh = 0;
unsigned long lastMonthlyCalcMs = 0;
const unsigned long MONTHLY_CALC_INTERVAL = 300000; // recompute every 5 minutes

// ───────────────────────── AUTO THRESHOLD (dynamic, % of recent peak) ─────────────────────────
bool thrAutoMode = false;        // false = fixed W thresholds (old behavior), true = % of recent peak
float thrAutoPercent = 80.0;     // Relay B turns ON at this % of the recent peak
#define PEAK_WINDOW_LEN 30       // 30 buckets
const unsigned long PEAK_BUCKET_MS = 30000; // 30s per bucket -> 15 minute rolling window
float peakWindowBuffer[PEAK_WINDOW_LEN];
int peakWindowIndex = 0;
int peakWindowCount = 0;
float peakWindowCurrentBucket = 0;
unsigned long lastPeakBucketMs = 0;
float recentPeakW = 0;

// ───────────────────────── RELAY B DAILY ON-TIME TRACKING (for graph-tap stats) ─────────────────────────
unsigned long relayBOnAccumSec = 0;   // accumulated seconds relay B has been ON today
unsigned long relayBOnStartMs = 0;    // millis() when relay B last turned ON
int relayBAccumDay = -1;              // day-of-month the accumulator currently covers
bool showGraphStats = false;          // true while the tap-to-see-stats overlay is showing

// ───────────────────────── WEB DEBUG LOG (visible without a USB cable) ─────────────────────────
#define LOG_BUFFER_LINES 40
String logBuffer[LOG_BUFFER_LINES];
int logBufferHead = 0;
int logBufferCount = 0;
unsigned long lastDiagLogMs = 0;
const unsigned long DIAG_LOG_INTERVAL = 5000; // periodic INA226 reading dump, every 5s

// appends a line to the in-RAM log buffer (shown on the web "Debug" tab) and
// also prints it to Serial as before — so both a phone browser and a USB
// serial monitor can be used to see what's happening on the board.
void logMsg(const String& msg) {
  Serial.println(msg);
  logBuffer[logBufferHead] = msg;
  logBufferHead = (logBufferHead + 1) % LOG_BUFFER_LINES;
  if (logBufferCount < LOG_BUFFER_LINES) logBufferCount++;
}

void logMsgf(const char* fmt, ...) {
  char buf[128];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  logMsg(String(buf));
}

bool wasTouching = false;
bool sdReady = false;
bool dateTimeSetExternally = false;  // true once date arrives from the phone via /api/settime

// history/calendar screen navigation state (used by both the UI and the web API)
int calYear  = 2026;
int calMonth = 6;      // 1-12, month currently being viewed
int selDay   = 15;     // selected day for the Power/Energy tabs

#if ENABLE_WEBSRV
WebServer webServer(80);
DNSServer dnsServer;
#define DNS_PORT 53
#endif

// current app screen
enum Screen { SCR_DATETIME_SETUP, SCR_MAIN, SCR_HISTORY };
Screen currentScreen = SCR_DATETIME_SETUP;

// history screen tab
enum HistTab { TAB_CALENDAR, TAB_POWER, TAB_ENERGY };
HistTab currentHistTab = TAB_CALENDAR;

// ───────────────────────── UI COLORS ─────────────────────────
#define COL_BG       TFT_BLACK
#define COL_PANEL    0x10A2
#define COL_TXT      TFT_WHITE
#define COL_TXT_DIM  0x8410
#define COL_GREEN    TFT_GREEN
#define COL_RED      TFT_RED
#define COL_YELLOW   TFT_YELLOW
#define COL_GRAPH    TFT_CYAN
#define COL_ACCENT   0x041F   // bluish accent for tabs/selection

// ───────────────────────── DATE/TIME ENTRY AT BOOT ─────────────────────────
struct DateTimeInput {
  int year  = 2026;
  int month = 1;   // 1-12
  int day   = 1;   // 1-31
  int hour  = 0;   // 0-23
  int minute = 0;  // 0-59
};
DateTimeInput dtInput;

int daysInMonth(int y, int m) {
  static const int dim[] = {31,28,31,30,31,30,31,31,30,31,30,31};
  if (m == 2 && ((y % 4 == 0 && y % 100 != 0) || y % 400 == 0)) return 29;
  return dim[m-1];
}

// editor fields: 0=year 1=month 2=day 3=hour 4=minute
struct DTField { int x, y, w; const char* label; };
DTField dtFields[5] = {
  {30,  90, 70, "Year"},
  {110, 90, 50, "Mon"},
  {170, 90, 50, "Day"},
  {235, 90, 40, "Hr"},
  {280, 90, 40, "Min"}
};
Btn btnDtUp[5], btnDtDown[5];
Btn btnDtConfirm = {90, 180, 140, 40, "DONE"};

void buildDtButtons() {
  for (int i = 0; i < 5; i++) {
    btnDtUp[i]   = {dtFields[i].x, dtFields[i].y - 30, dtFields[i].w, 26, "+"};
    btnDtDown[i] = {dtFields[i].x, dtFields[i].y + 28, dtFields[i].w, 26, "-"};
  }
}

void clampDate() {
  if (dtInput.month < 1) dtInput.month = 12;
  if (dtInput.month > 12) dtInput.month = 1;
  int dim = daysInMonth(dtInput.year, dtInput.month);
  if (dtInput.day > dim) dtInput.day = dim;
  if (dtInput.day < 1) dtInput.day = dim;
  if (dtInput.hour < 0) dtInput.hour = 23;
  if (dtInput.hour > 23) dtInput.hour = 0;
  if (dtInput.minute < 0) dtInput.minute = 59;
  if (dtInput.minute > 59) dtInput.minute = 0;
}

void drawDateTimeScreen() {
  tft.fillScreen(COL_BG);
  tft.setTextDatum(lgfx::top_left);
  tft.setTextColor(COL_TXT, COL_BG);
  tft.setTextSize(2);
  tft.drawString("Set date / time", 20, 20);
  tft.setTextSize(1);
  tft.setTextColor(COL_TXT_DIM, COL_BG);
  tft.drawString("Used for SD log file names", 20, 50);

  int values[5] = {dtInput.year, dtInput.month, dtInput.day, dtInput.hour, dtInput.minute};
  for (int i = 0; i < 5; i++) {
    drawButton(btnDtUp[i], false);
    drawButton(btnDtDown[i], false);

    tft.fillRoundRect(dtFields[i].x, dtFields[i].y, dtFields[i].w, 26, 4, COL_PANEL);
    tft.drawRoundRect(dtFields[i].x, dtFields[i].y, dtFields[i].w, 26, 4, COL_ACCENT);
    tft.setTextDatum(lgfx::middle_center);
    tft.setTextColor(COL_TXT, COL_PANEL);
    char buf[8];
    if (i == 0) snprintf(buf, sizeof(buf), "%04d", values[i]);
    else snprintf(buf, sizeof(buf), "%02d", values[i]);
    tft.drawString(buf, dtFields[i].x + dtFields[i].w/2, dtFields[i].y + 13);

    tft.setTextDatum(lgfx::top_left);
    tft.setTextColor(COL_TXT_DIM, COL_BG);
    tft.drawString(dtFields[i].label, dtFields[i].x, dtFields[i].y + 30);
  }

  drawButton(btnDtConfirm, true);

  tft.setTextDatum(lgfx::top_left);
  tft.setTextColor(COL_GRAPH, COL_BG);
  char wifiBuf[40];
  snprintf(wifiBuf, sizeof(wifiBuf), "Wi-Fi: %s / %s", WIFI_AP_SSID, WIFI_AP_PASS);
  tft.drawString(wifiBuf, 20, 156);
  tft.setTextColor(COL_TXT_DIM, COL_BG);
  tft.drawString("http://192.168.4.1 sets time automatically", 20, 170);
}

void applyDateTimeAndCommit() {
  struct tm t = {0};
  t.tm_year = dtInput.year - 1900;
  t.tm_mon  = dtInput.month - 1;
  t.tm_mday = dtInput.day;
  t.tm_hour = dtInput.hour;
  t.tm_min  = dtInput.minute;
  t.tm_sec  = 0;
  time_t epoch = mktime(&t);
  struct timeval tv = { .tv_sec = epoch, .tv_usec = 0 };
  settimeofday(&tv, nullptr);
  logMsgf("[DT] Time set: %04d-%02d-%02d %02d:%02d",
    dtInput.year, dtInput.month, dtInput.day, dtInput.hour, dtInput.minute);
}

void handleDateTimeTouch(int x, int y) {
  int* fields[5] = {&dtInput.year, &dtInput.month, &dtInput.day, &dtInput.hour, &dtInput.minute};
  for (int i = 0; i < 5; i++) {
    if (inBtn(btnDtUp[i], x, y))   { (*fields[i])++; clampDate(); drawDateTimeScreen(); return; }
    if (inBtn(btnDtDown[i], x, y)) { (*fields[i])--; clampDate(); drawDateTimeScreen(); return; }
  }
  if (inBtn(btnDtConfirm, x, y)) {
    applyDateTimeAndCommit();
    calcMonthlyEnergy();
    currentScreen = SCR_MAIN;
    fullRedraw();
    return;
  }
}

// ───────────────────────── SD CARD: INIT AND LOGGING ─────────────────────────
#if ENABLE_SD
bool initSD() {
  SD_MMC.setPins(SD_CLK_PIN, SD_CMD_PIN, SD_D0_PIN, SD_D1_PIN, SD_D2_PIN, SD_D3_PIN);
  if (!SD_MMC.begin("/sdcard", false)) {  // false = 4-bit mode (true would be 1-bit)
    logMsg("[SD] Card not found or init failed");
    return false;
  }
  uint8_t cardType = SD_MMC.cardType();
  if (cardType == CARD_NONE) {
    logMsg("[SD] No card in slot");
    return false;
  }
  uint64_t cardSizeMB = SD_MMC.cardSize() / (1024 * 1024);
  logMsgf("[SD] OK, size: %llu MB", cardSizeMB);

  if (!SD_MMC.exists("/logs")) {
    SD_MMC.mkdir("/logs");
    logMsg("[SD] Created /logs folder");
  }
  return true;
}

// today's log file path, e.g. /logs/2026-06-30.csv
void getTodayLogPath(char* out, size_t outLen) {
  time_t now = time(nullptr);
  struct tm* t = localtime(&now);
  snprintf(out, outLen, "/logs/%04d-%02d-%02d.csv",
    t->tm_year + 1900, t->tm_mon + 1, t->tm_mday);
}

void logToSD() {
  if (!sdReady) return;
  char path[40];
  getTodayLogPath(path, sizeof(path));

  bool isNewFile = !SD_MMC.exists(path);
  File f = SD_MMC.open(path, FILE_APPEND);
  if (!f) {
    logMsg("[SD] Could not open log file for writing");
    return;
  }
  if (isNewFile) {
    f.println("epoch,powerW,busV,currentA");
  }
  time_t now = time(nullptr);
  char line[64];
  snprintf(line, sizeof(line), "%ld,%.1f,%.2f,%.2f", (long)now, powerW, busVoltage, currentA);
  f.println(line);
  f.close();
}

// checks whether a log exists for a given day of the month (for calendar highlighting)
bool dayHasLog(int year, int month, int day) {
  if (!sdReady) return false;
  char path[40];
  snprintf(path, sizeof(path), "/logs/%04d-%02d-%02d.csv", year, month, day);
  return SD_MMC.exists(path);
}

// per-day aggregated stats for the Power/Energy tabs
// (struct DayStats is declared at the top of the file, outside conditional compilation)

// reads a day's file and aggregates the data; downsamples to 60 points for the chart
DayStats readDayStats(int year, int month, int day) {
  DayStats ds;
  char path[40];
  snprintf(path, sizeof(path), "/logs/%04d-%02d-%02d.csv", year, month, day);
  if (!SD_MMC.exists(path)) return ds;

  File f = SD_MMC.open(path, FILE_READ);
  if (!f) return ds;

  if (f.available()) f.readStringUntil('\n');  // skip header row

  long prevEpoch = -1;
  float prevPower = 0;
  float sumWhAccum = 0;

  static float allPower[2000];  // buffer for one day's points (at LOG_INTERVAL=5s that's up to ~17280/day worst case, but we only need the chart profile, so we cap how much we read)
  int n = 0;

  while (f.available() && n < 2000) {
    String row = f.readStringUntil('\n');
    row.trim();
    if (row.length() == 0) continue;
    int c1 = row.indexOf(',');
    int c2 = row.indexOf(',', c1 + 1);
    int c3 = row.indexOf(',', c2 + 1);
    if (c1 < 0 || c2 < 0 || c3 < 0) continue;

    long epoch = row.substring(0, c1).toInt();
    float pw   = row.substring(c1 + 1, c2).toFloat();

    if (prevEpoch >= 0) {
      float dtHours = (epoch - prevEpoch) / 3600.0;
      if (dtHours > 0 && dtHours < 1.0) sumWhAccum += prevPower * dtHours;
    }
    prevEpoch = epoch;
    prevPower = pw;

    allPower[n++] = pw;
    if (pw > ds.peakW) ds.peakW = pw;
    ds.recordCount++;
  }
  f.close();

  ds.totalWh = sumWhAccum;
  ds.valid = (ds.recordCount > 0);

  int outPoints = min(n, 60);
  ds.sampleCount = outPoints;
  for (int i = 0; i < outPoints && n > 0; i++) {
    int srcIdx = (n == 1) ? 0 : (i * (n - 1)) / (outPoints > 1 ? outPoints - 1 : 1);
    ds.lastPowerSamples[i] = allPower[srcIdx];
  }
  return ds;
}

// sums totalWh across every logged day in the current month and stores the
// result (in kWh) in the global monthlyKwh, shown on the main screen.
// Called once after the date/time is confirmed (boot screen or from the
// phone) and then re-checked every MONTHLY_CALC_INTERVAL from loop().
void calcMonthlyEnergy() {
  if (!sdReady) { monthlyKwh = 0; return; }
  time_t now = time(nullptr);
  struct tm* t = localtime(&now);
  int y = t->tm_year + 1900;
  int mo = t->tm_mon + 1;
  int dim = daysInMonth(y, mo);

  float totalWh = 0;
  for (int d = 1; d <= dim; d++) {
    if (!dayHasLog(y, mo, d)) continue;
    DayStats ds = readDayStats(y, mo, d);
    if (ds.valid) totalWh += ds.totalWh;
  }
  monthlyKwh = totalWh / 1000.0;
}
#else
bool initSD() { return false; }
void getTodayLogPath(char* out, size_t outLen) { out[0] = 0; }
void logToSD() {}
bool dayHasLog(int year, int month, int day) { return false; }
DayStats readDayStats(int year, int month, int day) { return DayStats(); }
void calcMonthlyEnergy() { monthlyKwh = 0; }
#endif

// ───────────────────────── WEB SERVER: HTML SETTINGS PAGE ─────────────────────────
#if ENABLE_WEBSRV

const char SETTINGS_PAGE_TEMPLATE[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Solar Box</title>
<script src="https://cdnjs.cloudflare.com/ajax/libs/Chart.js/4.4.1/chart.umd.js"></script>
<style>
  body { font-family: -apple-system, sans-serif; background:#111; color:#eee; margin:0; padding:16px; }
  h1 { font-size:18px; margin:0 0 4px; }
  .sub { color:#888; font-size:13px; margin-bottom:16px; }
  .card { background:#1c1c1c; border-radius:10px; padding:16px; margin-bottom:14px; }
  .row { display:flex; align-items:center; justify-content:space-between; margin-bottom:12px; }
  .row:last-child { margin-bottom:0; }
  label { font-size:14px; color:#ccc; }
  input[type=number] { width:90px; padding:8px; border-radius:6px; border:1px solid #444; background:#222; color:#fff; font-size:15px; }
  button { padding:10px 16px; border-radius:8px; border:none; background:#2e7d32; color:#fff; font-size:14px; cursor:pointer; }
  button.secondary { background:#333; }
  button:disabled { opacity:0.4; cursor:not-allowed; }
  .status { font-size:13px; padding:8px 12px; border-radius:6px; margin-bottom:14px; }
  .status.ok { background:#1b3a1b; color:#7fd17f; }
  .status.err { background:#3a1b1b; color:#d17f7f; }
  .toggle-row { display:flex; gap:8px; }
  .toggle-row button { flex:1; }
  .toggle-row button.active { background:#2e7d32; }
  .toggle-row button.inactive { background:#333; }
  .tabs { display:flex; gap:6px; margin-bottom:14px; }
  .tabs button { flex:1; background:#222; padding:10px 6px; font-size:13px; }
  .tabs button.active { background:#2e7d32; }
  .tabpane { display:none; }
  .tabpane.active { display:block; }
  .calgrid { display:grid; grid-template-columns:repeat(7,1fr); gap:4px; margin-top:8px; }
  .calcell { aspect-ratio:1; border-radius:6px; background:#222; display:flex; align-items:center; justify-content:center; font-size:13px; cursor:pointer; border:1px solid #333; }
  .calcell.has { background:#1b3a1b; color:#7fd17f; border-color:#2e7d32; }
  .calcell.sel { outline:2px solid #4fa6e0; outline-offset:-2px; }
  .calcell.empty { visibility:hidden; cursor:default; }
  .calhead { font-size:11px; color:#777; text-align:center; }
  .monthnav { display:flex; align-items:center; justify-content:space-between; margin-bottom:4px; }
  .monthnav button { padding:6px 12px; background:#222; }
  .statgrid { display:grid; grid-template-columns:repeat(3,1fr); gap:8px; margin-bottom:14px; }
  .statbox { background:#222; border-radius:8px; padding:10px; text-align:center; }
  .statbox .v { font-size:18px; font-weight:600; }
  .statbox .l { font-size:11px; color:#888; margin-top:2px; }
  .chartwrap { position:relative; width:100%; height:220px; }
</style>
</head>
<body>
  <h1>Solar Box</h1>
  <div class="sub">Settings and history</div>

  <div class="tabs">
    <button id="tabLive" class="active" onclick="switchTab('live')">Live</button>
    <button id="tabSettings" onclick="switchTab('settings')">Settings</button>
    <button id="tabCalendar" onclick="switchTab('calendar')">Calendar</button>
    <button id="tabPower" onclick="switchTab('power')">Power</button>
    <button id="tabEnergy" onclick="switchTab('energy')">Energy</button>
    <button id="tabDebug" onclick="switchTab('debug')">Debug</button>
  </div>

  <div id="paneLive" class="tabpane active">
    <div class="statgrid">
      <div class="statbox"><div class="v" id="livePower">—</div><div class="l">Power (W)</div></div>
      <div class="statbox"><div class="v" id="liveVoltage">—</div><div class="l">Voltage (V)</div></div>
      <div class="statbox"><div class="v" id="liveCurrent">—</div><div class="l">Current (A)</div></div>
    </div>
    <div class="card">
      <div class="row"><label>Mode</label><span id="liveMode">—</span></div>
      <div class="row"><label>Relay A</label><span id="liveRelayA">—</span></div>
      <div class="row"><label>Relay B</label><span id="liveRelayB">—</span></div>
      <div class="row"><label>This month</label><span id="liveMonthKwh">—</span></div>
    </div>
    <div class="card">
      <div class="sub" style="margin-bottom:8px;">Last 5 minutes</div>
      <div class="chartwrap" style="height:160px;"><canvas id="liveChart" role="img" aria-label="Power over the last 5 minutes"></canvas></div>
    </div>
  </div>

  <div id="paneSettings" class="tabpane">
    <div id="dtStatus" class="status ok">Syncing time...</div>

    <div class="card">
      <div class="row"><label>Mode</label>
        <div class="toggle-row" style="width:160px;">
          <button id="btnAuto" onclick="setMode(true)">Auto</button>
          <button id="btnManual" onclick="setMode(false)">Manual</button>
        </div>
      </div>
      <div class="row"><label>Threshold mode</label>
        <div class="toggle-row" style="width:160px;">
          <button id="btnThrFixed" onclick="setThrMode(false)">Fixed</button>
          <button id="btnThrAuto" onclick="setThrMode(true)">Auto %</button>
        </div>
      </div>
      <div id="fixedThrRow">
        <div class="row"><label>Relay B on threshold (W)</label><input type="number" id="thrOn" step="1"></div>
        <div class="row"><label>Relay B off threshold (W)</label><input type="number" id="thrOff" step="1"></div>
      </div>
      <div id="autoThrRow" style="display:none;">
        <div class="row"><label>Target % of recent peak</label><input type="number" id="thrAutoPercent" step="5" min="30" max="100"></div>
        <div class="row"><label>Recent peak (15 min)</label><span id="recentPeakLabel">—</span></div>
        <div class="row"><label>Computed ON threshold</label><span id="computedThrLabel">—</span></div>
      </div>
      <div class="row" id="manualRelayRow" style="display:none;">
        <label>Relay A / B (manual mode)</label>
        <div class="toggle-row" style="width:160px;">
          <button id="btnRelayA" onclick="toggleRelay('A')">A</button>
          <button id="btnRelayB" onclick="toggleRelay('B')">B</button>
        </div>
      </div>
      <div class="row" style="margin-top:8px;">
        <button onclick="saveSettings()" style="width:100%;">Save settings</button>
      </div>
    </div>

    <div class="card">
      <div class="row"><label>SD card</label><span id="sdStatus">—</span></div>
      <div class="row"><label>Device time</label><span id="curTime">—</span></div>
      <div class="row"><label>Firmware</label><a href="/update">Update via Wi-Fi &rarr;</a></div>
    </div>
  </div>

  <div id="paneCalendar" class="tabpane">
    <div class="card">
      <div class="monthnav">
        <button onclick="calShiftMonth(-1)">&lt;</button>
        <span id="calMonthLabel" style="font-size:15px; font-weight:500;"></span>
        <button onclick="calShiftMonth(1)">&gt;</button>
      </div>
      <div class="calgrid" id="calWeekdays"></div>
      <div class="calgrid" id="calDays"></div>
    </div>
    <div class="card">
      <div class="row"><label>Selected day</label><span id="calSelLabel">—</span></div>
      <div class="row"><label>Energy</label><span id="calSelWh">—</span></div>
      <div class="row"><label>Peak power</label><span id="calSelPeak">—</span></div>
      <div class="row"><label>Records</label><span id="calSelCount">—</span></div>
      <div class="row" style="margin-top:8px;">
        <button id="btnDownloadDay" class="secondary" onclick="downloadSelectedDay()" style="width:100%;" disabled>Download CSV</button>
      </div>
    </div>
  </div>

  <div id="panePower" class="tabpane">
    <div class="statgrid">
      <div class="statbox"><div class="v" id="pwPeak">—</div><div class="l">Peak (W)</div></div>
      <div class="statbox"><div class="v" id="pwRecords">—</div><div class="l">Records</div></div>
      <div class="statbox"><div class="v" id="pwDate">—</div><div class="l">Date</div></div>
    </div>
    <div class="chartwrap"><canvas id="powerChart" role="img" aria-label="Solar panel power over time for the selected day"></canvas></div>
  </div>

  <div id="paneEnergy" class="tabpane">
    <div class="statgrid">
      <div class="statbox"><div class="v" id="enTotal">—</div><div class="l">Total (Wh)</div></div>
      <div class="statbox"><div class="v" id="enKwh">—</div><div class="l">Total (kWh)</div></div>
      <div class="statbox"><div class="v" id="enDate">—</div><div class="l">Date</div></div>
    </div>
    <div class="chartwrap"><canvas id="energyChart" role="img" aria-label="Cumulative energy generated over the selected day"></canvas></div>
  </div>

  <div id="paneDebug" class="tabpane">
    <div class="card">
      <div class="row"><label>Live log</label><button class="secondary" onclick="loadLog()" style="width:auto; padding:6px 10px;">Refresh</button></div>
      <pre id="logBox" style="background:#000; color:#8f8; font-size:11px; padding:8px; border-radius:6px; height:300px; overflow-y:auto; white-space:pre-wrap; word-break:break-all; margin:8px 0 0;"></pre>
    </div>
    <div class="card">
      <button onclick="scanI2C()" class="secondary" style="width:100%;">Scan I2C bus</button>
    </div>
    <div class="card">
      <button onclick="rebootDevice()" style="width:100%; background:#7a2e2e;">Reboot device</button>
      <div id="rebootStatus" class="warn" style="font-size:12px; margin-top:8px; color:#d17f7f; display:none;"></div>
    </div>
  </div>

<script>
let state = { autoMode: true, relayA: false, relayB: false, thrAutoMode: false, thrAutoPercent: 80 };
let cal = { year: 2026, month: 6, selDay: 15 };
let powerChartInst = null, energyChartInst = null;
const monthNames = ['Jan','Feb','Mar','Apr','May','Jun','Jul','Aug','Sep','Oct','Nov','Dec'];
const wdNames = ['Mo','Tu','We','Th','Fr','Sa','Su'];

const switchTab = (name) => {
  ['live','settings','calendar','power','energy','debug'].forEach(t => {
    document.getElementById('tab' + t[0].toUpperCase() + t.slice(1)).classList.toggle('active', t === name);
    document.getElementById('pane' + t[0].toUpperCase() + t.slice(1)).classList.toggle('active', t === name);
  });
  if (name === 'live') startLivePolling(); else stopLivePolling();
  if (name === 'debug') startDebugPolling(); else stopDebugPolling();
  if (name === 'calendar') renderCalendar();
  if (name === 'power') loadDayData('power');
  if (name === 'energy') loadDayData('energy');
};

const syncTime = () => {
  const now = new Date();
  const payload = {
    year: now.getFullYear(), month: now.getMonth()+1, day: now.getDate(),
    hour: now.getHours(), minute: now.getMinutes()
  };
  fetch('/api/settime', {
    method: 'POST',
    headers: {'Content-Type':'application/json'},
    body: JSON.stringify(payload)
  }).then(r => r.json()).then(d => {
    document.getElementById('dtStatus').textContent = 'Time synced: ' + d.applied;
    document.getElementById('dtStatus').className = 'status ok';
    cal.year = d.applied.split('-')[0] * 1;
    cal.month = d.applied.split('-')[1] * 1;
    cal.selDay = parseInt(d.applied.split('-')[2]);
  }).catch(() => {
    document.getElementById('dtStatus').textContent = 'Failed to set time';
    document.getElementById('dtStatus').className = 'status err';
  });
};

let liveChartInst = null;
let livePollTimer = null;

const startLivePolling = () => {
  loadLive();
  if (livePollTimer) clearInterval(livePollTimer);
  livePollTimer = setInterval(loadLive, 1000);
};

const stopLivePolling = () => {
  if (livePollTimer) { clearInterval(livePollTimer); livePollTimer = null; }
};

const loadLive = () => {
  fetch('/api/live').then(r => r.json()).then(d => {
    document.getElementById('livePower').textContent = d.powerW.toFixed(1);
    document.getElementById('liveVoltage').textContent = d.busV.toFixed(2);
    document.getElementById('liveCurrent').textContent = d.currentA.toFixed(2);
    document.getElementById('liveMode').textContent = d.autoMode ? 'Auto' : 'Manual';
    document.getElementById('liveRelayA').textContent = d.relayA ? 'ON' : 'OFF';
    document.getElementById('liveRelayB').textContent = d.relayB ? 'ON' : 'OFF';
    document.getElementById('liveMonthKwh').textContent = d.monthlyKwh.toFixed(1) + ' kWh';
    renderLiveChart(d.samples || []);
  }).catch(() => {});
};

const renderLiveChart = (samples) => {
  const labels = samples.map((v, i) => i);
  if (liveChartInst) {
    liveChartInst.data.labels = labels;
    liveChartInst.data.datasets[0].data = samples;
    liveChartInst.update('none');
    return;
  }
  liveChartInst = new Chart(document.getElementById('liveChart'), {
    type: 'line',
    data: { labels, datasets: [{ data: samples, borderColor: '#4fa6e0', backgroundColor: 'rgba(79,166,224,0.12)', fill: true, borderWidth: 2, pointRadius: 0, tension: 0.3 }] },
    options: { responsive: true, maintainAspectRatio: false, animation: false, plugins: { legend: { display: false } },
      scales: { x: { ticks: { display: false }, grid: { display: false } }, y: { ticks: { color: '#999' }, grid: { color: '#2a2a2a' }, title: { display: true, text: 'W', color: '#aaa' } } } }
  });
};

const downloadSelectedDay = () => {
  window.location.href = '/api/download?year=' + cal.year + '&month=' + cal.month + '&day=' + cal.selDay;
};

let debugPollTimer = null;

const startDebugPolling = () => {
  loadLog();
  if (debugPollTimer) clearInterval(debugPollTimer);
  debugPollTimer = setInterval(loadLog, 2000);
};

const stopDebugPolling = () => {
  if (debugPollTimer) { clearInterval(debugPollTimer); debugPollTimer = null; }
};

const loadLog = () => {
  fetch('/api/log').then(r => r.json()).then(d => {
    const box = document.getElementById('logBox');
    const atBottom = box.scrollTop + box.clientHeight >= box.scrollHeight - 10;
    box.textContent = (d.lines || []).join('\n');
    if (atBottom) box.scrollTop = box.scrollHeight;
  }).catch(() => {});
};

const rebootDevice = () => {
  if (!confirm('Reboot the Solar Box now? Wi-Fi will drop for a few seconds.')) return;
  const status = document.getElementById('rebootStatus');
  status.style.display = 'block';
  status.textContent = 'Rebooting...';
  fetch('/api/reboot', { method: 'POST' }).catch(() => {});
  setTimeout(() => { status.textContent = 'Device should be back online now. Reconnect to Wi-Fi if needed.'; }, 6000);
};

const scanI2C = () => {
  fetch('/api/i2cscan', { method: 'POST' }).then(() => { setTimeout(loadLog, 500); }).catch(() => {});
};

const loadStatus = () => {
  fetch('/api/status').then(r => r.json()).then(d => {
    state.autoMode = d.autoMode; state.relayA = d.relayA; state.relayB = d.relayB;
    state.thrAutoMode = d.thrAutoMode; state.thrAutoPercent = d.thrAutoPercent;
    document.getElementById('thrOn').value = d.thrOn;
    document.getElementById('thrOff').value = d.thrOff;
    document.getElementById('thrAutoPercent').value = d.thrAutoPercent;
    document.getElementById('recentPeakLabel').textContent = d.recentPeakW.toFixed(0) + ' W';
    document.getElementById('computedThrLabel').textContent = d.thrOn.toFixed(0) + ' W';
    document.getElementById('sdStatus').textContent = d.sdReady ? 'Connected' : 'Not found';
    document.getElementById('curTime').textContent = d.curTime;
    renderModeButtons();
  });
};

const renderModeButtons = () => {
  document.getElementById('btnAuto').className = state.autoMode ? 'active' : 'inactive';
  document.getElementById('btnManual').className = !state.autoMode ? 'active' : 'inactive';
  document.getElementById('manualRelayRow').style.display = state.autoMode ? 'none' : 'flex';
  document.getElementById('btnRelayA').className = state.relayA ? 'active' : 'inactive';
  document.getElementById('btnRelayB').className = state.relayB ? 'active' : 'inactive';
  document.getElementById('btnThrFixed').className = !state.thrAutoMode ? 'active' : 'inactive';
  document.getElementById('btnThrAuto').className = state.thrAutoMode ? 'active' : 'inactive';
  document.getElementById('fixedThrRow').style.display = state.thrAutoMode ? 'none' : 'block';
  document.getElementById('autoThrRow').style.display = state.thrAutoMode ? 'block' : 'none';
};

const setMode = (auto) => { state.autoMode = auto; renderModeButtons(); };
const setThrMode = (auto) => { state.thrAutoMode = auto; renderModeButtons(); };
const toggleRelay = (which) => {
  if (which === 'A') state.relayA = !state.relayA; else state.relayB = !state.relayB;
  renderModeButtons();
};

const saveSettings = () => {
  const payload = {
    autoMode: state.autoMode,
    relayA: state.relayA,
    relayB: state.relayB,
    thrAutoMode: state.thrAutoMode,
    thrAutoPercent: parseFloat(document.getElementById('thrAutoPercent').value),
    thrOn: parseFloat(document.getElementById('thrOn').value),
    thrOff: parseFloat(document.getElementById('thrOff').value)
  };
  fetch('/api/settings', {
    method: 'POST',
    headers: {'Content-Type':'application/json'},
    body: JSON.stringify(payload)
  }).then(r => r.json()).then(() => { loadStatus(); });
};

const pad2 = (n) => n < 10 ? '0' + n : '' + n;

const calShiftMonth = (delta) => {
  cal.month += delta;
  if (cal.month < 1) { cal.month = 12; cal.year--; }
  if (cal.month > 12) { cal.month = 1; cal.year++; }
  renderCalendar();
};

const daysInMonth = (y, m) => {
  return new Date(y, m, 0).getDate();
};

const renderCalendar = () => {
  document.getElementById('calMonthLabel').textContent = monthNames[cal.month-1] + ' ' + cal.year;
  document.getElementById('calWeekdays').innerHTML = wdNames.map(w => '<div class="calhead">' + w + '</div>').join('');

  fetch('/api/month?year=' + cal.year + '&month=' + cal.month).then(r => r.json()).then(d => {
    const dim = daysInMonth(cal.year, cal.month);
    let firstDow = new Date(cal.year, cal.month - 1, 1).getDay();
    firstDow = (firstDow + 6) % 7;

    let html = '';
    for (let i = 0; i < firstDow; i++) html += '<div class="calcell empty"></div>';
    for (let day = 1; day <= dim; day++) {
      const has = d.days.includes(day);
      const sel = day === cal.selDay;
      html += '<div class="calcell ' + (has ? 'has ' : '') + (sel ? 'sel' : '') + '" onclick="calSelectDay(' + day + ')">' + day + '</div>';
    }
    document.getElementById('calDays').innerHTML = html;
    loadDaySummary();
  });
};

const calSelectDay = (day) => {
  cal.selDay = day;
  renderCalendar();
};

const loadDaySummary = () => {
  fetch('/api/day?year=' + cal.year + '&month=' + cal.month + '&day=' + cal.selDay).then(r => r.json()).then(d => {
    const label = pad2(cal.selDay) + ' ' + monthNames[cal.month-1] + ' ' + cal.year;
    document.getElementById('calSelLabel').textContent = label;
    const btn = document.getElementById('btnDownloadDay');
    if (!d.valid) {
      document.getElementById('calSelWh').textContent = 'no data';
      document.getElementById('calSelPeak').textContent = '—';
      document.getElementById('calSelCount').textContent = '—';
      if (btn) btn.disabled = true;
      return;
    }
    document.getElementById('calSelWh').textContent = d.totalWh.toFixed(1) + ' Wh';
    document.getElementById('calSelPeak').textContent = d.peakW.toFixed(0) + ' W';
    document.getElementById('calSelCount').textContent = d.recordCount;
    if (btn) btn.disabled = false;
  });
};

const loadDayData = (which) => {
  fetch('/api/day?year=' + cal.year + '&month=' + cal.month + '&day=' + cal.selDay).then(r => r.json()).then(d => {
    const dateLabel = pad2(cal.selDay) + ' ' + monthNames[cal.month-1] + ' ' + cal.year;
    if (which === 'power') {
      document.getElementById('pwDate').textContent = dateLabel;
      document.getElementById('pwPeak').textContent = d.valid ? d.peakW.toFixed(0) : '—';
      document.getElementById('pwRecords').textContent = d.valid ? d.recordCount : '—';
      renderPowerChart(d);
    } else {
      document.getElementById('enDate').textContent = dateLabel;
      document.getElementById('enTotal').textContent = d.valid ? d.totalWh.toFixed(1) : '—';
      document.getElementById('enKwh').textContent = d.valid ? (d.totalWh/1000).toFixed(3) : '—';
      renderEnergyChart(d);
    }
  });
};

const renderPowerChart = (d) => {
  const labels = (d.samples || []).map((v, i) => i);
  if (powerChartInst) powerChartInst.destroy();
  powerChartInst = new Chart(document.getElementById('powerChart'), {
    type: 'line',
    data: { labels, datasets: [{ data: d.samples || [], borderColor: '#eda100', backgroundColor: 'rgba(237,161,0,0.12)', fill: true, borderWidth: 2, pointRadius: 0, tension: 0.3 }] },
    options: { responsive: true, maintainAspectRatio: false, plugins: { legend: { display: false } },
      scales: { x: { ticks: { display: false }, grid: { display: false } }, y: { ticks: { color: '#999' }, grid: { color: '#2a2a2a' }, title: { display: true, text: 'W', color: '#aaa' } } } }
  });
};

const renderEnergyChart = (d) => {
  const samples = d.samples || [];
  const intervalHours = samples.length > 1 ? 24 / samples.length : 0;
  let running = 0;
  const cum = samples.map(v => { running += v * intervalHours; return running; });
  const labels = cum.map((v, i) => i);
  if (energyChartInst) energyChartInst.destroy();
  energyChartInst = new Chart(document.getElementById('energyChart'), {
    type: 'line',
    data: { labels, datasets: [{ data: cum, borderColor: '#3fae5a', backgroundColor: 'rgba(63,174,90,0.12)', fill: true, borderWidth: 2, pointRadius: 0, tension: 0.2 }] },
    options: { responsive: true, maintainAspectRatio: false, plugins: { legend: { display: false } },
      scales: { x: { ticks: { display: false }, grid: { display: false } }, y: { ticks: { color: '#999' }, grid: { color: '#2a2a2a' }, title: { display: true, text: 'Wh', color: '#aaa' } } } }
  });
};

syncTime();
loadStatus();
startLivePolling();
setInterval(loadStatus, 4000);
</script>
</body>
</html>
)HTML";

// very simple JSON parser for our specific flat objects (no libraries)
float jsonGetFloat(const String& body, const char* key, float def) {
  String pat = String("\"") + key + "\":";
  int idx = body.indexOf(pat);
  if (idx < 0) return def;
  idx += pat.length();
  return body.substring(idx).toFloat();
}
int jsonGetInt(const String& body, const char* key, int def) {
  return (int)jsonGetFloat(body, key, (float)def);
}
bool jsonGetBool(const String& body, const char* key, bool def) {
  String pat = String("\"") + key + "\":";
  int idx = body.indexOf(pat);
  if (idx < 0) return def;
  idx += pat.length();
  return body.substring(idx, idx + 4).indexOf("true") >= 0;
}

void handleRoot() {
  webServer.send_P(200, "text/html", SETTINGS_PAGE_TEMPLATE);
}

void handleApiStatus() {
  time_t now = time(nullptr);
  struct tm* t = localtime(&now);
  char timeBuf[24];
  snprintf(timeBuf, sizeof(timeBuf), "%04d-%02d-%02d %02d:%02d",
    t->tm_year + 1900, t->tm_mon + 1, t->tm_mday, t->tm_hour, t->tm_min);

  char buf[320];
  snprintf(buf, sizeof(buf),
    "{\"autoMode\":%s,\"relayA\":%s,\"relayB\":%s,\"thrOn\":%.0f,\"thrOff\":%.0f,"
    "\"thrAutoMode\":%s,\"thrAutoPercent\":%.0f,\"recentPeakW\":%.0f,"
    "\"sdReady\":%s,\"curTime\":\"%s\"}",
    autoMode ? "true" : "false",
    relayAOn ? "true" : "false",
    relayBOn ? "true" : "false",
    THRESHOLD_ON, THRESHOLD_OFF,
    thrAutoMode ? "true" : "false", thrAutoPercent, recentPeakW,
    sdReady ? "true" : "false",
    timeBuf);
  webServer.send(200, "application/json", buf);
}

void handleApiSettings() {
  if (webServer.method() != HTTP_POST) { webServer.send(405, "text/plain", "Method not allowed"); return; }
  String body = webServer.arg("plain");

  bool newAuto = jsonGetBool(body, "autoMode", autoMode);
  float newThrOn  = jsonGetFloat(body, "thrOn", THRESHOLD_ON);
  float newThrOff = jsonGetFloat(body, "thrOff", THRESHOLD_OFF);
  bool newThrAutoMode = jsonGetBool(body, "thrAutoMode", thrAutoMode);
  float newThrAutoPercent = jsonGetFloat(body, "thrAutoPercent", thrAutoPercent);
  bool wantRelayA = jsonGetBool(body, "relayA", relayAOn);
  bool wantRelayB = jsonGetBool(body, "relayB", relayBOn);

  autoMode = newAuto;
  thrAutoMode = newThrAutoMode;
  thrAutoPercent = constrain(newThrAutoPercent, 30.0f, 100.0f);
  prefs.putBool("thrAuto", thrAutoMode);
  prefs.putFloat("thrPct", thrAutoPercent);

  if (!thrAutoMode) {
    // only take the fixed W values from the request when NOT in auto mode —
    // otherwise the dynamically-computed threshold would get overwritten
    THRESHOLD_ON = newThrOn;
    THRESHOLD_OFF = newThrOff;
    prefs.putFloat("thrOn", THRESHOLD_ON);
    prefs.putFloat("thrOff", THRESHOLD_OFF);
  }
  prefs.putBool("auto", autoMode);

  if (!autoMode) {
    setRelayA(wantRelayA);
    setRelayB(wantRelayB);
  }

  if (currentScreen == SCR_MAIN) fullRedraw();

  webServer.send(200, "application/json", "{\"ok\":true}");
}

void handleApiSetTime() {
  if (webServer.method() != HTTP_POST) { webServer.send(405, "text/plain", "Method not allowed"); return; }
  String body = webServer.arg("plain");

  int y = jsonGetInt(body, "year", 2026);
  int mo = jsonGetInt(body, "month", 1);
  int d = jsonGetInt(body, "day", 1);
  int h = jsonGetInt(body, "hour", 0);
  int mi = jsonGetInt(body, "minute", 0);

  struct tm t = {0};
  t.tm_year = y - 1900;
  t.tm_mon  = mo - 1;
  t.tm_mday = d;
  t.tm_hour = h;
  t.tm_min  = mi;
  t.tm_sec  = 0;
  time_t epoch = mktime(&t);
  struct timeval tv = { .tv_sec = epoch, .tv_usec = 0 };
  settimeofday(&tv, nullptr);

  dtInput.year = y; dtInput.month = mo; dtInput.day = d; dtInput.hour = h; dtInput.minute = mi;
  calYear = y; calMonth = mo; selDay = d;
  dateTimeSetExternally = true;

  logMsgf("[WEB] Time set from phone: %04d-%02d-%02d %02d:%02d", y, mo, d, h, mi);

  // if the date setup screen was waiting on input, close it and go to the main screen
  if (currentScreen == SCR_DATETIME_SETUP) {
    currentScreen = SCR_MAIN;
  }

  calcMonthlyEnergy();
  if (currentScreen == SCR_MAIN) fullRedraw();

  char buf[64];
  snprintf(buf, sizeof(buf), "{\"ok\":true,\"applied\":\"%04d-%02d-%02d %02d:%02d\"}", y, mo, d, h, mi);
  webServer.send(200, "application/json", buf);
}

// returns which days of a given month have a log file, for calendar highlighting
// GET /api/month?year=2026&month=6 -> {"days":[1,2,5,12,...]}
void handleApiMonth() {
  int y = webServer.hasArg("year")  ? webServer.arg("year").toInt()  : calYear;
  int mo = webServer.hasArg("month") ? webServer.arg("month").toInt() : calMonth;

  String json = "{\"days\":[";
  bool first = true;
  int dim = daysInMonth(y, mo);
  for (int d = 1; d <= dim; d++) {
    if (dayHasLog(y, mo, d)) {
      if (!first) json += ",";
      json += String(d);
      first = false;
    }
  }
  json += "]}";
  webServer.send(200, "application/json", json);
}

// returns aggregated stats + downsampled power samples for one day
// GET /api/day?year=2026&month=6&day=15
void handleApiDay() {
  int y  = webServer.hasArg("year")  ? webServer.arg("year").toInt()  : calYear;
  int mo = webServer.hasArg("month") ? webServer.arg("month").toInt() : calMonth;
  int d  = webServer.hasArg("day")   ? webServer.arg("day").toInt()   : selDay;

  DayStats ds = readDayStats(y, mo, d);

  String json = "{";
  json += "\"valid\":"; json += ds.valid ? "true" : "false"; json += ",";
  json += "\"recordCount\":"; json += String(ds.recordCount); json += ",";
  json += "\"peakW\":"; json += String(ds.peakW, 1); json += ",";
  json += "\"totalWh\":"; json += String(ds.totalWh, 1); json += ",";
  json += "\"samples\":[";
  for (int i = 0; i < ds.sampleCount; i++) {
    if (i > 0) json += ",";
    json += String(ds.lastPowerSamples[i], 1);
  }
  json += "]}";
  webServer.send(200, "application/json", json);
}

// returns current live readings + relay/mode state + last 5 minutes of
// downsampled power samples, for the web dashboard's "Live" tab
// GET /api/live
void handleApiLive() {
  String json = "{";
  json += "\"powerW\":" + String(powerW, 1) + ",";
  json += "\"busV\":" + String(busVoltage, 2) + ",";
  json += "\"currentA\":" + String(currentA, 2) + ",";
  json += "\"relayA\":"; json += relayAOn ? "true" : "false"; json += ",";
  json += "\"relayB\":"; json += relayBOn ? "true" : "false"; json += ",";
  json += "\"autoMode\":"; json += autoMode ? "true" : "false"; json += ",";
  json += "\"monthlyKwh\":" + String(monthlyKwh, 1) + ",";
  json += "\"thrOn\":" + String(THRESHOLD_ON, 0) + ",";
  json += "\"samples\":[";
  int count = liveBufferCount;
  int startIdx = (liveBufferIndex - count + LIVE_BUFFER_POINTS) % LIVE_BUFFER_POINTS;
  for (int i = 0; i < count; i++) {
    int idx = (startIdx + i) % LIVE_BUFFER_POINTS;
    if (i > 0) json += ",";
    json += String(liveBuffer[idx], 1);
  }
  json += "]}";
  webServer.send(200, "application/json", json);
}

// streams a day's raw CSV log file to the browser as a download
// GET /api/download?year=2026&month=6&day=15
void handleApiDownload() {
  int y  = webServer.hasArg("year")  ? webServer.arg("year").toInt()  : calYear;
  int mo = webServer.hasArg("month") ? webServer.arg("month").toInt() : calMonth;
  int d  = webServer.hasArg("day")   ? webServer.arg("day").toInt()   : selDay;

  char path[40];
  snprintf(path, sizeof(path), "/logs/%04d-%02d-%02d.csv", y, mo, d);

  if (!sdReady || !SD_MMC.exists(path)) {
    webServer.send(404, "text/plain", "No log for this day");
    return;
  }

  File f = SD_MMC.open(path, FILE_READ);
  if (!f) {
    webServer.send(500, "text/plain", "Could not open log file");
    return;
  }

  char fname[32];
  snprintf(fname, sizeof(fname), "%04d-%02d-%02d.csv", y, mo, d);
  webServer.sendHeader("Content-Disposition", String("attachment; filename=\"") + fname + "\"");
  webServer.streamFile(f, "text/csv");
  f.close();
}

// returns the in-RAM debug log buffer as JSON — lets you watch boot/INA226/
// SD messages from a phone browser without a USB cable plugged in
// GET /api/log
void handleApiLog() {
  String json = "{\"lines\":[";
  int start = (logBufferHead - logBufferCount + LOG_BUFFER_LINES) % LOG_BUFFER_LINES;
  for (int i = 0; i < logBufferCount; i++) {
    int idx = (start + i) % LOG_BUFFER_LINES;
    if (i > 0) json += ",";
    String esc = logBuffer[idx];
    esc.replace("\\", "\\\\");
    esc.replace("\"", "\\\"");
    json += "\"" + esc + "\"";
  }
  json += "]}";
  webServer.send(200, "application/json", json);
}

// reboots the board on request from the web Debug tab
// POST /api/reboot
void handleApiReboot() {
  logMsg("[WEB] Reboot requested from browser");
  webServer.send(200, "application/json", "{\"ok\":true}");
  delay(300);
  ESP.restart();
}

// re-scans the I2C bus on request and logs results — useful after
// re-checking wiring without wanting to reboot the whole board
// POST /api/i2cscan
void handleApiI2cScan() {
  scanI2CBus();
  webServer.send(200, "application/json", "{\"ok\":true}");
}

// ───────────────────────── OTA FIRMWARE UPDATE (Wi-Fi, no USB needed) ─────────────────────────
const char OTA_PAGE_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Solar Box &mdash; Firmware Update</title>
<style>
  body { font-family: -apple-system, sans-serif; background:#111; color:#eee; margin:0; padding:16px; }
  h1 { font-size:18px; margin:0 0 4px; }
  .card { background:#1c1c1c; border-radius:10px; padding:16px; margin-top:14px; }
  input[type=file] { width:100%; margin-bottom:12px; color:#eee; }
  button { padding:10px 16px; border-radius:8px; border:none; background:#2e7d32; color:#fff; font-size:14px; width:100%; cursor:pointer; }
  .warn { color:#d17f7f; font-size:13px; margin-top:10px; }
  .ok { color:#7fd17f; font-size:13px; margin-top:10px; }
  a { color:#4fa6e0; }
  progress { width:100%; margin-top:10px; }
</style>
</head>
<body>
  <h1>Solar Box &mdash; Firmware Update</h1>
  <div class="card">
    <form id="otaForm">
      <input type="file" id="fwFile" accept=".bin">
      <button type="submit">Upload &amp; flash</button>
      <progress id="prog" value="0" max="100" style="display:none;"></progress>
      <div id="otaStatus"></div>
    </form>
    <div class="warn">Upload the compiled .bin (Arduino IDE: Sketch &rarr; Export Compiled Binary). Keep the board powered during the upload &mdash; it reboots automatically once flashing finishes.</div>
  </div>
  <div class="card"><a href="/">&larr; Back to dashboard</a></div>
<script>
const form = document.getElementById('otaForm');
const prog = document.getElementById('prog');
const status = document.getElementById('otaStatus');
form.addEventListener('submit', (e) => {
  e.preventDefault();
  const file = document.getElementById('fwFile').files[0];
  if (!file) { status.textContent = 'Choose a .bin file first'; status.className = 'warn'; return; }
  const data = new FormData();
  data.append('firmware', file);
  const xhr = new XMLHttpRequest();
  xhr.open('POST', '/update');
  xhr.upload.onprogress = (ev) => {
    if (ev.lengthComputable) {
      prog.style.display = 'block';
      prog.value = (ev.loaded / ev.total) * 100;
    }
  };
  xhr.onload = () => {
    status.textContent = xhr.status === 200 ? 'Flashed OK, rebooting...' : 'Upload failed: ' + xhr.responseText;
    status.className = xhr.status === 200 ? 'ok' : 'warn';
  };
  xhr.onerror = () => { status.textContent = 'Upload failed (connection lost)'; status.className = 'warn'; };
  xhr.send(data);
});
</script>
</body>
</html>
)HTML";

void handleOtaPage() {
  webServer.send_P(200, "text/html", OTA_PAGE_HTML);
}

void handleOtaUpload() {
  HTTPUpload& upload = webServer.upload();
  if (upload.status == UPLOAD_FILE_START) {
    logMsgf("[OTA] Update start: %s", upload.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      Update.printError(Serial);
      logMsg("[OTA] Update.begin() failed");
    }
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
      Update.printError(Serial);
      logMsg("[OTA] write error");
    }
  } else if (upload.status == UPLOAD_FILE_END) {
    if (Update.end(true)) {
      logMsgf("[OTA] Update success: %u bytes", upload.totalSize);
    } else {
      Update.printError(Serial);
      logMsg("[OTA] Update.end() failed");
    }
  }
}

void handleOtaUploadComplete() {
  webServer.sendHeader("Connection", "close");
  if (Update.hasError()) {
    webServer.send(200, "text/plain", "OTA FAILED — check /api/log or Serial for details");
  } else {
    webServer.send(200, "text/plain", "OTA OK, rebooting...");
  }
  delay(500);
  ESP.restart();
}

// captive portal redirect
void handleCaptivePortalRedirect() {
  webServer.sendHeader("Location", String("http://") + WiFi.softAPIP().toString() + "/", true);
  webServer.send(302, "text/plain", "");
}

void initWebServer() {
  WiFi.mode(WIFI_AP);
  delay(500);
  WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);

  IPAddress ip = WiFi.softAPIP();
  logMsgf("[WEB] AP started: %s  IP: %s", WIFI_AP_SSID, ip.toString().c_str());

  dnsServer.start(DNS_PORT, "*", ip);

  webServer.on("/", HTTP_GET, handleRoot);
  webServer.on("/api/status", HTTP_GET, handleApiStatus);
  webServer.on("/api/settings", HTTP_POST, handleApiSettings);
  webServer.on("/api/settime", HTTP_POST, handleApiSetTime);
  webServer.on("/api/month", HTTP_GET, handleApiMonth);
  webServer.on("/api/day", HTTP_GET, handleApiDay);
  webServer.on("/api/live", HTTP_GET, handleApiLive);
  webServer.on("/api/download", HTTP_GET, handleApiDownload);
  webServer.on("/api/log", HTTP_GET, handleApiLog);
  webServer.on("/api/reboot", HTTP_POST, handleApiReboot);
  webServer.on("/api/i2cscan", HTTP_POST, handleApiI2cScan);
  webServer.on("/update", HTTP_GET, handleOtaPage);
  webServer.on("/update", HTTP_POST, handleOtaUploadComplete, handleOtaUpload);
  webServer.on("/generate_204", HTTP_GET, handleCaptivePortalRedirect);
  webServer.on("/gen_204", HTTP_GET, handleCaptivePortalRedirect);
  webServer.on("/hotspot-detect.html", HTTP_GET, handleCaptivePortalRedirect);
  webServer.on("/library/test/success.html", HTTP_GET, handleCaptivePortalRedirect);
  webServer.on("/ncsi.txt", HTTP_GET, handleCaptivePortalRedirect);
  webServer.on("/connecttest.txt", HTTP_GET, handleCaptivePortalRedirect);
  webServer.onNotFound(handleCaptivePortalRedirect);

  webServer.begin();
  logMsg("[WEB] Web server started on port 80");
}
#else
void initWebServer() {}
#endif

// ───────────────────────── BASIC UI HELPERS ─────────────────────────
bool inBtn(Btn b, int x, int y) {
  return (x >= b.x && x <= b.x + b.w && y >= b.y && y <= b.y + b.h);
}

void drawButton(Btn b, bool active, const char* customLabel) {
  uint16_t fill = active ? COL_GREEN : COL_PANEL;
  uint16_t textColor = active ? TFT_BLACK : COL_TXT;
  tft.fillRoundRect(b.x, b.y, b.w, b.h, 8, fill);
  tft.drawRoundRect(b.x, b.y, b.w, b.h, 8, COL_TXT_DIM);

  // IMPORTANT: explicitly fix all text parameters before drawing — earlier
  // calls (drawMainStats with setTextSize(2), the graphs, etc.) may have
  // left a different font size/padding/datum behind, which made the
  // button text render outside the visible area and look "empty".
  // setTextSize(1) here is mandatory.
  tft.setTextSize(1);
  tft.setTextPadding(0);
  tft.setTextDatum(lgfx::middle_center);
  tft.setTextColor(textColor, fill);

  const char* txt = customLabel ? customLabel : b.label;
  tft.drawString(txt, b.x + b.w/2, b.y + b.h/2);
}

// ───────────────────────── MAIN SCREEN (MONITORING) ─────────────────────────
Btn btnModeToggle = {10, 10, 100, 36, "MODE"};
Btn btnRelayA     = {10, 150, 145, 42, "RELAY A"};
Btn btnRelayB     = {165, 150, 145, 42, "RELAY B"};
Btn btnThrUp      = {270, 10, 40, 36, "+"};
Btn btnThrDown    = {220, 10, 40, 36, "-"};
Btn btnHistory    = {220, 198, 90, 36, "HISTORY"};

void drawHeader() {
  tft.fillRect(0, 0, 320, 50, COL_BG);
  drawButton(btnModeToggle, autoMode, autoMode ? "AUTO" : "MANUAL");

  // yellow = fixed W threshold, cyan = dynamically computed from % of recent peak
  tft.setTextColor(thrAutoMode ? COL_GRAPH : COL_YELLOW, COL_BG);
  char buf[16];
  if (thrAutoMode) {
    snprintf(buf, sizeof(buf), "%.0f%%", thrAutoPercent);
  } else {
    snprintf(buf, sizeof(buf), "%.0fW", THRESHOLD_ON);
  }
  tft.setTextDatum(lgfx::middle_center);
  tft.drawString(buf, 200, 28);

  drawButton(btnThrDown, false);
  drawButton(btnThrUp, false);
}

void drawMainStats() {
  tft.fillRect(0, 70, 320, 70, COL_BG);

  tft.setTextDatum(lgfx::top_left);
  tft.setTextColor(COL_GRAPH, COL_BG);
  tft.setTextSize(2);
  char buf[24];
  snprintf(buf, sizeof(buf), "%.1f W", powerW);
  tft.drawString(buf, 10, 73);

  tft.setTextSize(1);
  tft.setTextColor(COL_TXT_DIM, COL_BG);
  snprintf(buf, sizeof(buf), "%.2f V", busVoltage);
  tft.drawString(buf, 170, 75);
  snprintf(buf, sizeof(buf), "%.2f A", currentA);
  tft.drawString(buf, 170, 90);

  if (sdReady) {
    tft.setTextColor(COL_GREEN, COL_BG);
    tft.drawString("SD", 250, 75);
  } else {
    tft.setTextColor(COL_RED, COL_BG);
    tft.drawString("NO SD", 250, 75);
  }

  tft.setTextColor(COL_TXT_DIM, COL_BG);
  snprintf(buf, sizeof(buf), "M:%.1f kWh", monthlyKwh);
  tft.drawString(buf, 250, 90);
}

void drawGraph() {
  int gx = 10, gy = 105, gw = 300, gh = 35;
  tft.fillRect(gx, gy, gw, gh, COL_BG);
  tft.drawRect(gx, gy, gw, gh, COL_TXT_DIM);

  float maxV = 250.0;
  float stepX = (float)gw / GRAPH_POINTS;

  for (int i = 1; i < GRAPH_POINTS; i++) {
    int idx0 = (graphIndex + i - 1) % GRAPH_POINTS;
    int idx1 = (graphIndex + i) % GRAPH_POINTS;
    float v0 = graphData[idx0];
    float v1 = graphData[idx1];
    int y0 = gy + gh - (int)((v0 / maxV) * gh);
    int y1 = gy + gh - (int)((v1 / maxV) * gh);
    int x0 = gx + (int)((i-1) * stepX);
    int x1 = gx + (int)(i * stepX);
    y0 = constrain(y0, gy, gy + gh);
    y1 = constrain(y1, gy, gy + gh);
    tft.drawLine(x0, y0, x1, y1, COL_GRAPH);
  }
  int thrY = gy + gh - (int)((THRESHOLD_ON / maxV) * gh);
  thrY = constrain(thrY, gy, gy + gh);
  for (int x = gx; x < gx + gw; x += 6) {
    tft.drawPixel(x, thrY, COL_RED);
  }
}

void drawRelays() {
  drawButton(btnRelayA, relayAOn);
  drawButton(btnRelayB, relayBOn);

  tft.setTextDatum(lgfx::middle_center);
  tft.setTextSize(1);
  tft.setTextColor(COL_TXT, relayAOn ? COL_GREEN : COL_PANEL);
  tft.drawString(relayAOn ? "ON" : "OFF", btnRelayA.x + btnRelayA.w/2, btnRelayA.y + 32);
  tft.setTextColor(COL_TXT, relayBOn ? COL_GREEN : COL_PANEL);
  tft.drawString(relayBOn ? "ON" : "OFF", btnRelayB.x + btnRelayB.w/2, btnRelayB.y + 32);
}

void drawFooter() {
  tft.fillRect(0, 198, 320, 42, COL_BG);
  tft.setTextDatum(lgfx::top_left);
  tft.setTextSize(1);
  tft.setTextColor(COL_TXT_DIM, COL_BG);
  char buf[40];
  if (thrAutoMode) {
    snprintf(buf, sizeof(buf), "Auto thr: %.0fW (peak %.0fW)", THRESHOLD_ON, recentPeakW);
    tft.drawString(buf, 10, 210);
  } else {
    tft.drawString(autoMode ? "Auto: A always ON" : "Manual: tap to toggle", 10, 210);
  }
  drawButton(btnHistory, false);
}

void fullRedraw() {
  tft.fillScreen(COL_BG);
  drawHeader();
  drawMainStats();
  drawGraph();
  drawRelays();
  drawFooter();
}

// draws a panel over the graph/stats area with today's peak power, energy,
// and relay B on-time — shown when the person taps the graph on Main screen
void drawGraphStatsOverlay() {
  int px = 10, py = 70, pw = 300, ph = 70;
  tft.fillRoundRect(px, py, pw, ph, 8, COL_PANEL);
  tft.drawRoundRect(px, py, pw, ph, 8, COL_ACCENT);

  time_t now = time(nullptr);
  struct tm* t = localtime(&now);
  DayStats ds = readDayStats(t->tm_year + 1900, t->tm_mon + 1, t->tm_mday);
  unsigned long secs = getRelayBOnSecondsToday();

  tft.setTextDatum(lgfx::top_left);
  tft.setTextSize(1);
  char buf[48];

  tft.setTextColor(COL_TXT, COL_PANEL);
  snprintf(buf, sizeof(buf), "Peak today: %.0f W", ds.valid ? ds.peakW : 0);
  tft.drawString(buf, px + 10, py + 8);

  snprintf(buf, sizeof(buf), "Energy today: %.2f kWh", ds.valid ? ds.totalWh / 1000.0 : 0);
  tft.drawString(buf, px + 10, py + 26);

  snprintf(buf, sizeof(buf), "Relay B on: %luh %02lum", secs / 3600, (secs % 3600) / 60);
  tft.drawString(buf, px + 10, py + 44);

  tft.setTextColor(COL_TXT_DIM, COL_PANEL);
  tft.drawString("(tap to close)", px + pw - 100, py + ph - 14);
}

void handleMainTouch(int x, int y) {
  // if the tap-to-see-stats overlay is showing, any tap dismisses it first
  if (showGraphStats) {
    showGraphStats = false;
    fullRedraw();
    return;
  }

  if (inBtn(btnModeToggle, x, y)) {
    autoMode = !autoMode;
    prefs.putBool("auto", autoMode);
    fullRedraw();
    return;
  }
  if (inBtn(btnThrUp, x, y)) {
    if (thrAutoMode) {
      thrAutoPercent = min(100.0f, thrAutoPercent + 5);
      prefs.putFloat("thrPct", thrAutoPercent);
    } else {
      THRESHOLD_ON += 5;
      THRESHOLD_OFF = THRESHOLD_ON - 20;
      prefs.putFloat("thrOn", THRESHOLD_ON);
      prefs.putFloat("thrOff", THRESHOLD_OFF);
    }
    drawHeader();
    return;
  }
  if (inBtn(btnThrDown, x, y)) {
    if (thrAutoMode) {
      thrAutoPercent = max(30.0f, thrAutoPercent - 5);
      prefs.putFloat("thrPct", thrAutoPercent);
    } else {
      THRESHOLD_ON = max(20.0f, THRESHOLD_ON - 5);
      THRESHOLD_OFF = THRESHOLD_ON - 20;
      prefs.putFloat("thrOn", THRESHOLD_ON);
      prefs.putFloat("thrOff", THRESHOLD_OFF);
    }
    drawHeader();
    return;
  }
  if (inBtn(btnHistory, x, y)) {
    currentScreen = SCR_HISTORY;
    currentHistTab = TAB_CALENDAR;
    drawHistoryScreen();
    return;
  }
  // tap on the graph area shows today's peak / energy / relay B on-time
  if (x >= 10 && x <= 310 && y >= 105 && y <= 140) {
    showGraphStats = true;
    drawGraphStatsOverlay();
    return;
  }
  if (!autoMode) {
    if (inBtn(btnRelayA, x, y)) { setRelayA(!relayAOn); drawRelays(); return; }
    if (inBtn(btnRelayB, x, y)) { setRelayB(!relayBOn); drawRelays(); return; }
  }
}

// ───────────────────────── RELAYS ─────────────────────────
void setRelayA(bool on) {
  if (relayAOn == on) return;
  relayAOn = on;
  digitalWrite(RELAY_A_PIN, on ? HIGH : LOW);
}

// checks whether the calendar day has rolled over since we last counted
// relay B on-time, and if so resets today's accumulator to zero
void checkRelayBDayRollover() {
  time_t now = time(nullptr);
  struct tm* t = localtime(&now);
  if (t->tm_mday != relayBAccumDay) {
    relayBAccumDay = t->tm_mday;
    relayBOnAccumSec = 0;
    if (relayBOn) relayBOnStartMs = millis();  // restart the running count for the new day
  }
}

// returns how many seconds relay B has been ON today (accumulated + any
// currently-running ON period), used by the tap-to-see-stats overlay
unsigned long getRelayBOnSecondsToday() {
  checkRelayBDayRollover();
  unsigned long secs = relayBOnAccumSec;
  if (relayBOn) secs += (millis() - relayBOnStartMs) / 1000;
  return secs;
}

void setRelayB(bool on) {
  if (relayBOn == on) return;
  checkRelayBDayRollover();
  if (on) {
    relayBOnStartMs = millis();
  } else {
    relayBOnAccumSec += (millis() - relayBOnStartMs) / 1000;
  }
  relayBOn = on;
  digitalWrite(RELAY_B_PIN, on ? HIGH : LOW);
}

// scans the I2C bus (0x08-0x77) and logs every address that responds.
// Run automatically at boot right before initINA226(), and also available
// on-demand from the web Debug tab — very useful when a sensor shows
// "NOT FOUND": tells you whether the bus is alive at all, and whether the
// device answered on a different address than the code expects.
void scanI2CBus() {
  logMsg("[I2C] Scanning bus...");
  int found = 0;
  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      logMsgf("[I2C] Device found at 0x%02X", addr);
      found++;
    }
  }
  if (found == 0) {
    logMsg("[I2C] No devices found — check wiring/power/pull-ups");
  } else {
    logMsgf("[I2C] Scan done, %d device(s) found", found);
  }
}

// ───────────────────────── INA226 ─────────────────────────
#if ENABLE_INA226
bool initINA226() {
  // 0x40-0x4F is the full valid range for a genuine INA226 (set by A0/A1
  // pin strapping). 0x18 added as a long-shot for clone boards with a
  // non-standard address; harmless to try even if it's actually some
  // other chip on the bus (begin() checks the manufacturer ID register).
  uint8_t addrs[] = {0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47, 0x18};
  for (uint8_t a : addrs) {
    logMsgf("[INA] Probing 0x%02X...", a);
    INA226* testDev = new INA226(a, &Wire);
    if (testDev->begin()) {
      ina226 = testDev;
      ina226->setMaxCurrentShunt(20.0, 0.0015); // 50A/75mV shunt
      logMsgf("[INA] Confirmed INA226 at 0x%02X", a);
      return true;
    }
    delete testDev;
  }
  return false;
}

void readINA226() {
  if (ina226 == nullptr) return;
  busVoltage = ina226->getBusVoltage();
  currentA   = ina226->getCurrent();
  powerW     = ina226->getPower();
  if (powerW <= 0.01) powerW = busVoltage * currentA;
  if (powerW < 0) powerW = 0;
}
#else
bool initINA226() { return false; }
void readINA226() { busVoltage = 0; currentA = 0; powerW = 0; }
#endif

// ───────────────────────── AUTO THRESHOLD (dynamic, % of recent peak) ─────────────────────────
// feeds the rolling peak-tracking buffer; called every READ_INTERVAL cycle
// from loop(). Keeps a max-per-bucket over PEAK_WINDOW_LEN buckets
// (PEAK_WINDOW_LEN * PEAK_BUCKET_MS = ~15 minutes) and recomputes recentPeakW.
void updatePeakWindow() {
  if (powerW > peakWindowCurrentBucket) peakWindowCurrentBucket = powerW;

  unsigned long now = millis();
  if (now - lastPeakBucketMs < PEAK_BUCKET_MS) return;
  lastPeakBucketMs = now;

  peakWindowBuffer[peakWindowIndex] = peakWindowCurrentBucket;
  peakWindowIndex = (peakWindowIndex + 1) % PEAK_WINDOW_LEN;
  if (peakWindowCount < PEAK_WINDOW_LEN) peakWindowCount++;
  peakWindowCurrentBucket = 0;

  float mx = 0;
  for (int i = 0; i < peakWindowCount; i++) {
    if (peakWindowBuffer[i] > mx) mx = peakWindowBuffer[i];
  }
  recentPeakW = mx;
}

// when thrAutoMode is on, recomputes THRESHOLD_ON/OFF as a percentage of the
// recent peak instead of using the fixed W values. Called every
// READ_INTERVAL cycle, right before updateAutoLogic().
void updateDynamicThreshold() {
  if (!thrAutoMode) return;
  if (recentPeakW < 5.0) return;  // not enough signal yet — keep last known threshold
  float newOn = constrain(recentPeakW * (thrAutoPercent / 100.0f), 20.0f, 500.0f);
  THRESHOLD_ON = newOn;
  THRESHOLD_OFF = newOn * 0.85f;  // ~15% hysteresis band below ON
}

// ───────────────────────── AUTO MODE LOGIC ─────────────────────────
void updateAutoLogic() {
  if (!autoMode) return;
  setRelayA(true);
  if (!relayBOn && powerW > THRESHOLD_ON) {
    setRelayB(true);
  } else if (relayBOn && powerW < THRESHOLD_OFF) {
    setRelayB(false);
  }
}

// ───────────────────────── HISTORY SCREEN: SHARED ─────────────────────────
Btn btnTabCal    = {5,   55, 100, 32, "CALENDAR"};
Btn btnTabPower  = {110, 55, 100, 32, "POWER"};
Btn btnTabEnergy = {215, 55, 100, 32, "ENERGY"};
Btn btnBackMain  = {5, 5, 90, 36, "BACK"};

// calendar navigation state (declared at the top of the file, see SETTINGS / STATE block)
Btn btnCalPrev = {5,   90, 32, 28, "<"};
Btn btnCalNext = {283, 90, 32, 28, ">"};

void drawTabs() {
  tft.fillRect(0, 50, 320, 38, COL_BG);
  drawButton(btnTabCal,    currentHistTab == TAB_CALENDAR);
  drawButton(btnTabPower,  currentHistTab == TAB_POWER);
  drawButton(btnTabEnergy, currentHistTab == TAB_ENERGY);
}

void drawHistoryHeader() {
  tft.fillRect(0, 0, 320, 50, COL_BG);
  drawButton(btnBackMain, false);
}

// ───────────────────────── TAB: CALENDAR ─────────────────────────
static const char* monthNamesRu[] = {"Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec"};

// 0=Mon ... 6=Sun, using Zeller's congruence for the Gregorian calendar
int dayOfWeekMon0(int y, int m, int d) {
  static const int t[] = {0,3,2,5,0,3,5,1,4,6,2,4};
  if (m < 3) y -= 1;
  int dow = (y + y/4 - y/100 + y/400 + t[m-1] + d) % 7;  // 0=Sun
  return (dow + 6) % 7;  // shift to 0=Mon
}

#define CAL_CELL_W 42
#define CAL_CELL_H 18
#define CAL_GRID_X 10
#define CAL_GRID_Y 126

Btn calDayBtn[42];  // up to 6 weeks * 7 days
int calDayBtnDay[42];

void drawCalendarTab() {
  tft.fillRect(0, 88, 320, 150, COL_BG);

  char buf[24];
  snprintf(buf, sizeof(buf), "%s %d", monthNamesRu[calMonth-1], calYear);
  tft.setTextDatum(lgfx::middle_center);
  tft.setTextColor(COL_TXT, COL_BG);
  tft.drawString(buf, 160, 100);
  drawButton(btnCalPrev, false);
  drawButton(btnCalNext, false);

  const char* wd[] = {"Mo","Tu","We","Th","Fr","Sa","Su"};
  for (int i = 0; i < 7; i++) {
    tft.setTextColor(COL_TXT_DIM, COL_BG);
    tft.drawString(wd[i], CAL_GRID_X + i*CAL_CELL_W + CAL_CELL_W/2, CAL_GRID_Y - 9);
  }

  int firstDow = dayOfWeekMon0(calYear, calMonth, 1);
  int dim = daysInMonth(calYear, calMonth);

  int btnIdx = 0;
  for (int i = 0; i < 42; i++) calDayBtnDay[i] = 0;

  for (int d = 1; d <= dim; d++) {
    int cellIdx = firstDow + (d - 1);
    int row = cellIdx / 7;
    int col = cellIdx % 7;
    int x = CAL_GRID_X + col * CAL_CELL_W;
    int y = CAL_GRID_Y + row * CAL_CELL_H;

    bool hasLog = dayHasLog(calYear, calMonth, d);
    bool isSel = (d == selDay);

    uint16_t fill = hasLog ? COL_GREEN : COL_PANEL;
    uint16_t txtCol = hasLog ? TFT_BLACK : COL_TXT_DIM;
    tft.fillRoundRect(x+1, y+1, CAL_CELL_W-2, CAL_CELL_H-2, 4, fill);
    if (isSel) {
      tft.drawRoundRect(x, y, CAL_CELL_W, CAL_CELL_H, 5, COL_ACCENT);
      tft.drawRoundRect(x+1, y+1, CAL_CELL_W-2, CAL_CELL_H-2, 4, COL_ACCENT);
    }
    tft.setTextColor(txtCol, fill);
    snprintf(buf, sizeof(buf), "%d", d);
    tft.drawString(buf, x + CAL_CELL_W/2, y + CAL_CELL_H/2);

    calDayBtn[btnIdx] = {x, y, CAL_CELL_W, CAL_CELL_H, ""};
    calDayBtnDay[btnIdx] = d;
    btnIdx++;
  }
}

void handleCalendarTouch(int x, int y) {
  if (inBtn(btnCalPrev, x, y)) {
    calMonth--; if (calMonth < 1) { calMonth = 12; calYear--; }
    if (selDay > daysInMonth(calYear, calMonth)) selDay = daysInMonth(calYear, calMonth);
    drawCalendarTab();
    return;
  }
  if (inBtn(btnCalNext, x, y)) {
    calMonth++; if (calMonth > 12) { calMonth = 1; calYear++; }
    if (selDay > daysInMonth(calYear, calMonth)) selDay = daysInMonth(calYear, calMonth);
    drawCalendarTab();
    return;
  }
  for (int i = 0; i < 42; i++) {
    if (calDayBtnDay[i] == 0) continue;
    if (inBtn(calDayBtn[i], x, y)) {
      selDay = calDayBtnDay[i];
      drawCalendarTab();
      return;
    }
  }
}

// ───────────────────────── TAB: POWER ─────────────────────────
void drawPowerTab() {
  tft.fillRect(0, 88, 320, 150, COL_BG);

  char buf[40];
  snprintf(buf, sizeof(buf), "%02d %s %d", selDay, monthNamesRu[calMonth-1], calYear);
  tft.setTextDatum(lgfx::top_left);
  tft.setTextColor(COL_TXT, COL_BG);
  tft.drawString(buf, 10, 92);

  DayStats ds = readDayStats(calYear, calMonth, selDay);
  if (!ds.valid) {
    tft.setTextColor(COL_TXT_DIM, COL_BG);
    tft.drawString("No records for this day", 10, 130);
    return;
  }

  snprintf(buf, sizeof(buf), "Peak %.0f W  /  %d records", ds.peakW, ds.recordCount);
  tft.setTextColor(COL_TXT_DIM, COL_BG);
  tft.drawString(buf, 10, 112);

  int gx = 10, gy = 135, gw = 300, gh = 90;
  tft.drawRect(gx, gy, gw, gh, COL_TXT_DIM);

  float maxV = max(50.0f, ds.peakW * 1.15f);
  int pts = ds.sampleCount;
  if (pts < 2) return;
  float stepX = (float)gw / (pts - 1);

  for (int i = 1; i < pts; i++) {
    float v0 = ds.lastPowerSamples[i-1];
    float v1 = ds.lastPowerSamples[i];
    int y0 = gy + gh - (int)((v0 / maxV) * gh);
    int y1 = gy + gh - (int)((v1 / maxV) * gh);
    int x0 = gx + (int)((i-1) * stepX);
    int x1 = gx + (int)(i * stepX);
    y0 = constrain(y0, gy, gy + gh);
    y1 = constrain(y1, gy, gy + gh);
    tft.drawLine(x0, y0, x1, y1, COL_YELLOW);
  }
}

// ───────────────────────── TAB: ENERGY ─────────────────────────
void drawEnergyTab() {
  tft.fillRect(0, 88, 320, 150, COL_BG);

  char buf[40];
  snprintf(buf, sizeof(buf), "%02d %s %d", selDay, monthNamesRu[calMonth-1], calYear);
  tft.setTextDatum(lgfx::top_left);
  tft.setTextColor(COL_TXT, COL_BG);
  tft.drawString(buf, 10, 92);

  DayStats ds = readDayStats(calYear, calMonth, selDay);
  if (!ds.valid) {
    tft.setTextColor(COL_TXT_DIM, COL_BG);
    tft.drawString("No records for this day", 10, 130);
    return;
  }

  snprintf(buf, sizeof(buf), "Total: %.1f Wh (%.3f kWh)", ds.totalWh, ds.totalWh / 1000.0);
  tft.setTextColor(COL_GREEN, COL_BG);
  tft.drawString(buf, 10, 112);

  // cumulative energy chart (Wh) drawn over the power profile
  int gx = 10, gy = 135, gw = 300, gh = 90;
  tft.drawRect(gx, gy, gw, gh, COL_TXT_DIM);

  int pts = ds.sampleCount;
  if (pts < 2) return;

  static float cum[60];
  float intervalHours = 24.0 / pts;  // approximate, since samples are evenly spaced after downsampling
  float running = 0;
  for (int i = 0; i < pts; i++) {
    running += ds.lastPowerSamples[i] * intervalHours;
    cum[i] = running;
  }
  float maxCum = max(1.0f, cum[pts-1]);
  float stepX = (float)gw / (pts - 1);

  for (int i = 1; i < pts; i++) {
    int y0 = gy + gh - (int)((cum[i-1] / maxCum) * gh);
    int y1 = gy + gh - (int)((cum[i] / maxCum) * gh);
    int x0 = gx + (int)((i-1) * stepX);
    int x1 = gx + (int)(i * stepX);
    y0 = constrain(y0, gy, gy + gh);
    y1 = constrain(y1, gy, gy + gh);
    tft.drawLine(x0, y0, x1, y1, COL_GREEN);
  }
}

// ───────────────────────── HISTORY SCREEN: SHARED CONTROL ─────────────────────────
void drawHistoryScreen() {
  tft.fillScreen(COL_BG);
  drawHistoryHeader();
  drawTabs();
  switch (currentHistTab) {
    case TAB_CALENDAR: drawCalendarTab(); break;
    case TAB_POWER:    drawPowerTab();    break;
    case TAB_ENERGY:   drawEnergyTab();   break;
  }
}

void handleHistoryTouch(int x, int y) {
  if (inBtn(btnBackMain, x, y)) {
    currentScreen = SCR_MAIN;
    fullRedraw();
    return;
  }
  if (inBtn(btnTabCal, x, y))    { currentHistTab = TAB_CALENDAR; drawHistoryScreen(); return; }
  if (inBtn(btnTabPower, x, y))  { currentHistTab = TAB_POWER;    drawHistoryScreen(); return; }
  if (inBtn(btnTabEnergy, x, y)) { currentHistTab = TAB_ENERGY;   drawHistoryScreen(); return; }

  if (currentHistTab == TAB_CALENDAR) handleCalendarTouch(x, y);
  // the Power/Energy tabs aren't interactive yet beyond switching the day in Calendar
}

// ───────────────────────── SETUP ─────────────────────────
void setup() {
  Serial.begin(115200);
  delay(300);
  logMsg("");
  logMsg("=== SOLAR MONITOR v5 (LovyanGFX + SD log + WebServer + OTA) BOOT ===");

  logMsg("[1] Relay pins...");
  pinMode(RELAY_A_PIN, OUTPUT);
  pinMode(RELAY_B_PIN, OUTPUT);
  digitalWrite(RELAY_A_PIN, LOW);
  digitalWrite(RELAY_B_PIN, LOW);
  logMsg("[1] OK");

  logMsg("[2] Preferences (NVS)...");
  prefs.begin("solar", false);
  autoMode      = prefs.getBool("auto", true);
  THRESHOLD_ON  = prefs.getFloat("thrOn", 110.0);
  THRESHOLD_OFF = prefs.getFloat("thrOff", 90.0);
  thrAutoMode   = prefs.getBool("thrAuto", false);
  thrAutoPercent = prefs.getFloat("thrPct", 80.0);
  logMsg("[2] OK");

  logMsg("[3] tft.init()...");
  tft.init();
  tft.setBrightness(255);
  logMsg("[3] OK");

  Wire.setClock(400000);

  tft.fillScreen(COL_BG);
  tft.setTextDatum(lgfx::top_left);
  tft.setTextColor(COL_TXT, COL_BG);
  tft.setTextSize(2);
  tft.drawString("Solar Monitor v5", 50, 80);
  tft.setTextSize(1);
  tft.drawString("Initializing...", 50, 120);

  scanI2CBus();

#if ENABLE_INA226
  logMsg("[4] initINA226()...");
  if (!initINA226()) {
    logMsg("[4] INA226 NOT FOUND (continuing anyway)");
    tft.setTextColor(COL_RED, COL_BG);
    tft.drawString("INA226 NOT FOUND!", 50, 140);
    delay(1200);
  } else {
    logMsg("[4] INA226 OK");
  }
#else
  logMsg("[4] INA226 disabled, skipping");
#endif

#if ENABLE_WEBSRV
  logMsg("[6b] initWebServer()...");
  initWebServer();
  logMsg("[6b] OK");
#else
  logMsg("[6b] WebServer disabled, skipping");
#endif

#if ENABLE_SD
  logMsg("[5] initSD()...");
  sdReady = initSD();
  if (!sdReady) {
    tft.setTextColor(COL_RED, COL_BG);
    tft.drawString("SD CARD NOT FOUND!", 50, 155);
    delay(1200);
  }
#else
  logMsg("[5] SD disabled, skipping");
  sdReady = false;
#endif

#if ENABLE_SOUND
  logMsg("[6] i2sInit()...");
  i2sInit();
  logMsg("[6] OK");
#else
  logMsg("[6] Sound disabled (waiting on lcdwiki hardware reply)");
#endif

  for (int i = 0; i < GRAPH_POINTS; i++) graphData[i] = 0;

  // default date initialization: keep dtInput's current value as-is,
  // the user will confirm/adjust it on the setup screen
  buildDtButtons();
  calYear = dtInput.year;
  calMonth = dtInput.month;
  selDay = dtInput.day;

  logMsg("[7] Switching to date/time setup screen...");
  currentScreen = SCR_DATETIME_SETUP;
  drawDateTimeScreen();

  logMsg("=== BOOT COMPLETE, ENTERING LOOP ===");
}

// ───────────────────────── LOOP ─────────────────────────
void loop() {
  unsigned long now = millis();

#if ENABLE_WEBSRV
  webServer.handleClient();
  dnsServer.processNextRequest();
#endif

  // sensor read + relay auto-logic run continuously, regardless of which
  // screen is showing, so relays keep responding and the web dashboard
  // stays live even while the History screen is open on the device
  if (now - lastReadMs >= READ_INTERVAL) {
    lastReadMs = now;
    readINA226();
    graphData[graphIndex] = powerW;
    graphIndex = (graphIndex + 1) % GRAPH_POINTS;

    updatePeakWindow();
    updateDynamicThreshold();
    updateAutoLogic();

    if (currentScreen == SCR_MAIN && !showGraphStats) {
      drawMainStats();
      drawGraph();
      drawRelays();
    }
  }

  if (sdReady && now - lastLogMs >= LOG_INTERVAL) {
    lastLogMs = now;
    logToSD();
  }

  // feed the web dashboard's 5-minute mini-chart buffer
  if (now - lastLiveSampleMs >= LIVE_SAMPLE_INTERVAL) {
    lastLiveSampleMs = now;
    liveBuffer[liveBufferIndex] = powerW;
    liveBufferIndex = (liveBufferIndex + 1) % LIVE_BUFFER_POINTS;
    if (liveBufferCount < LIVE_BUFFER_POINTS) liveBufferCount++;
  }

  // periodic INA226 reading dump into the debug log — lets you watch live
  // values from the web "Debug" tab without a USB cable plugged in
  if (now - lastDiagLogMs >= DIAG_LOG_INTERVAL) {
    lastDiagLogMs = now;
    logMsgf("[INA] P=%.1fW V=%.2fV I=%.2fA  thr=%.0f/%.0fW  A=%s B=%s",
      powerW, busVoltage, currentA, THRESHOLD_ON, THRESHOLD_OFF,
      relayAOn ? "ON" : "off", relayBOn ? "ON" : "off");
  }

  // periodically re-check the monthly kWh counter (new logs may have been
  // written since the last calculation, or the month may have rolled over)
  if (sdReady && now - lastMonthlyCalcMs >= MONTHLY_CALC_INTERVAL) {
    lastMonthlyCalcMs = now;
    calcMonthlyEnergy();
    if (currentScreen == SCR_MAIN) drawMainStats();
  }

  uint16_t tx, ty;
  bool touching = tft.getTouch(&tx, &ty);
  if (touching && !wasTouching) {
    switch (currentScreen) {
      case SCR_DATETIME_SETUP: handleDateTimeTouch(tx, ty); break;
      case SCR_MAIN:            handleMainTouch(tx, ty);     break;
      case SCR_HISTORY:         handleHistoryTouch(tx, ty);  break;
    }
  }
  wasTouching = touching;
}



