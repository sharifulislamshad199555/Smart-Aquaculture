
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_ADS1X15.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <RTClib.h>
#include <Preferences.h>
#include <LittleFS.h>
#include <time.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

const char* DEFAULT_WIFI_SSID = "Shariful";               // slot 1 default (optional)
const char* DEFAULT_WIFI_PASS = "shariful1083";

const char* AP_SSID     = "AquaSmart-AP";                 // ESP32's own hotspot
const char* AP_PASSWORD = "aquasmart123";                 // min 8 characters - change it

const uint32_t WIFI_TRY_MS      = 15000;                  // try each saved network this long
const uint32_t WIFI_AP_AFTER_MS = 30000;                  // start ESP32 hotspot after this if offline

const int32_t  TZ_OFFSET_SEC  = 6 * 3600;                 // Asia/Dhaka = UTC+6
const char*    NTP_SERVER_1   = "pool.ntp.org";
const char*    NTP_SERVER_2   = "time.google.com";
const uint32_t NTP_RESYNC_MS  = 6UL * 3600UL * 1000UL;

const float TURB_HYSTERESIS   = 5.0f;                     // NTU
const float TEMP_CRIT_MARGIN  = 2.0f;
const float PH_CRIT_MARGIN    = 1.0f;
const float TDS_CRIT_FACTOR   = 1.5f;
const float TURB_CRIT_ADD     = 30.0f;                    // NTU above limit = CRITICAL
const bool  FAULT_IS_CRITICAL = true;
const uint32_t WARMUP_GRACE_MS = 20000;

const float PH_SENSOR_MIN = 3.5f;                         // pH outside this = sensor error
const float PH_SENSOR_MAX = 10.0f;

const float GAS_INDEX_SCALE    = 100.0f;                  // gas index = volts x 100
const float TURB_DIVIDER_RATIO = 0.60f;                   // 15k / (10k + 15k)

const uint32_t HEATER_MIN_ON_MS   = 60000UL;
const uint32_t HEATER_MIN_OFF_MS  = 60000UL;
const uint32_t PUMP_MIN_SWITCH_MS = 30000UL;              // air/filter/light anti-chatter

const uint32_t BUZZ_ON_MS  = 1000;
const uint32_t BUZZ_OFF_MS = 3000;

// ---- Logging ----
const uint32_t LOG_INTERVAL_MS = 600000UL;                // one record every 10 minutes
const uint16_t RAM_POINTS      = 144;                     // 24 hours of 10-minute records (graph)
const uint32_t STALE_MS        = 15000;

// Flash log: two files. Each holds about 10 days (~180 KB), so the
// old file plus the current file always cover at least 10 days.
const char*    LOG_FILE      = "/aqua_log.csv";
const char*    LOG_OLD       = "/aqua_log_old.csv";
const char*    LOG_HEADER    = "time,rtc_valid,temp_C,ph,turbidity_NTU,tds_ppm,gas_index,heater,air,filter,light,alerts\n";
const uint32_t LOG_MAX_BYTES = 180UL * 1024UL;

// =====================================================================
//  2. PIN MAP (DO NOT CHANGE)
// =====================================================================
const uint8_t PIN_SDA          = 8;
const uint8_t PIN_SCL          = 9;
const uint8_t PIN_DS18B20      = 18;
const uint8_t PIN_BUZZER       = 1;
const uint8_t PIN_RELAY_HEATER = 10;   // IN1
const uint8_t PIN_RELAY_AIR    = 11;   // IN2
const uint8_t PIN_RELAY_FILTER = 12;   // IN3
const uint8_t PIN_RELAY_LIGHT  = 13;   // IN4
const uint8_t ADS_ADDR         = 0x48;
const uint8_t OLED_I2C_ADDR    = 0x3C;

enum { DEV_HEATER, DEV_AIR, DEV_FILTER, DEV_LIGHT, DEV_COUNT };
enum { CH_PH = 0, CH_TDS = 1, CH_GAS = 2, CH_TURB = 3 };

// =====================================================================
//  3. PROFILES (starting values, editable from the dashboard)
// =====================================================================
uint8_t activeProfile = 0;                                // 0 = Aquarium, 1 = Fish Pond
const char* PROFILE_NAME[2]  = { "Aquarium", "Fish Pond" };
const char* PROFILE_SHORT[2] = { "Aquarium", "Pond" };

// Freshwater starting ranges. Always confirm for your fish species.
float P_TMIN[2]   = { 24.0f,  22.0f  };
float P_TMAX[2]   = { 28.0f,  30.0f  };
float P_PHMIN[2]  = { 6.5f,   6.5f   };
float P_PHMAX[2]  = { 8.0f,   9.0f   };
float P_TDSMIN[2] = { 150.0f, 200.0f };
float P_TDSMAX[2] = { 400.0f, 800.0f };
float P_TURB[2]   = { 10.0f,  25.0f  };

// =====================================================================
//  4. GLOBAL SETTINGS (saved in flash, editable from the dashboard)
// =====================================================================
float G_GAS_BASE   = 100.0f;   // gas baseline index
float G_GAS_WARN   = 20.0f;    // +/- change for WARNING
float G_GAS_CRIT   = 40.0f;    // +/- change for CRITICAL
float G_PH_V7      = 2.50f;    // sensor V in pH 7.00 buffer (PLACEHOLDER)
float G_PH_V4      = 1.64f;    // sensor V in pH 4.00 buffer (PLACEHOLDER)
float G_TDS_CAL    = 1.00f;    // TDS factor = known_ppm / measured_ppm
float G_TURB_CLEAR = 4.20f;    // TS-300B sensor V in clear water (PLACEHOLDER)
float G_TURB_STDV  = 3.00f;    // TS-300B sensor V in standard solution (PLACEHOLDER)
float G_TURB_STDN  = 100.0f;   // NTU of the standard solution
float G_AIR_ON_MIN  = 120.0f;  // air pump ON minutes per cycle
float G_FILT_ON_MIN = 60.0f;   // filter ON minutes per cycle
float G_AUTO_DAYS   = 0.0f;    // 0 = unlimited, else 1, 3 or 7

struct GParam { const char* key; const char* label; float* v; float mn; float mx; };
enum { G_GASBASE, G_GASWARN, G_GASCRIT, G_PV7, G_PV4, G_TDSCAL, G_TCLEAR, G_TSTDV, G_TSTDN,
       G_AIRON, G_FILTON, NG };
GParam GP[NG] = {
  { "gasBase", "Gas baseline (index)",            &G_GAS_BASE,   0,    400   },
  { "gasWarn", "Gas warning change (+/-)",        &G_GAS_WARN,   5,    100   },
  { "gasCrit", "Gas critical change (+/-)",       &G_GAS_CRIT,   10,   200   },
  { "pV7",     "pH 7.00 buffer voltage (V)",      &G_PH_V7,      0,    3.3f  },
  { "pV4",     "pH 4.00 buffer voltage (V)",      &G_PH_V4,      0,    3.3f  },
  { "tdsCal",  "TDS factor",                      &G_TDS_CAL,    0.2f, 3.0f  },
  { "tClear",  "Turbidity clear voltage (V)",     &G_TURB_CLEAR, 0.5f, 5.6f  },
  { "tStdV",   "Turbidity standard voltage (V)",  &G_TURB_STDV,  0.2f, 5.6f  },
  { "tStdN",   "Turbidity standard (NTU)",        &G_TURB_STDN,  1,    4000  },
  { "airOn",   "Air pump ON time (min)",          &G_AIR_ON_MIN, 1,    600   },
  { "filtOn",  "Filter ON time (min)",            &G_FILT_ON_MIN,1,    600   },
};

struct PParam { const char* key; const char* label; float* arr; float mn; float mx; };
enum { P_TMIN_I, P_TMAX_I, P_PHMIN_I, P_PHMAX_I, P_TDSMIN_I, P_TDSMAX_I, P_TURB_I, NP };
PParam PP[NP] = {
  { "tmin",   "Temperature min (C)",   P_TMIN,   10,   35   },
  { "tmax",   "Temperature max (C)",   P_TMAX,   10,   35   },
  { "phmin",  "pH min",                P_PHMIN,  4.0f, 10   },
  { "phmax",  "pH max",                P_PHMAX,  4.0f, 10   },
  { "tdsmin", "TDS min (ppm)",         P_TDSMIN, 0,    5000 },
  { "tdsmax", "TDS max (ppm)",         P_TDSMAX, 0,    5000 },
  { "turb",   "Turbidity limit (NTU)", P_TURB,   0,    1000 },
};

// ---- Schedule windows (minutes after midnight). Same start and end = all day ----
struct Win { uint16_t s; uint16_t e; };
Win W_CYC   = { 0, 0 };        // air + filter cycle window (default all day)
Win W_LIGHT = { 480, 1200 };   // light 08:00 - 20:00

// ---- Wi-Fi slots: 0 = phone hotspot, 1 = laptop hotspot ----
String   wifiSsid[2];
String   wifiPass[2];
uint8_t  wifiSlot     = 0;
bool     wifiTry      = false;
uint32_t wifiTryStart = 0;
uint32_t wifiLastTry  = 0;

// =====================================================================
//  5. TYPES AND GLOBAL STATE
// =====================================================================
extern const char DASHBOARD_HTML[];

enum : uint8_t { ST_OK, ST_WARN, ST_CRIT, ST_FAULT };

struct Reading {
  float    value = 0;
  bool     valid = false;
  uint8_t  status = ST_FAULT;
  uint32_t lastGoodMs = 0;
  char     note[56]   = "Waiting for first reading";
  char     detail[48] = "";
};

Reading rTemp, rPh, rTurb, rTds, rGas;
Reading* const SENS[5] = { &rTemp, &rPh, &rTurb, &rTds, &rGas };
const char* const SENS_NAMES[5] = { "Temperature", "pH", "Turbidity", "TDS", "Gas" };

struct Device {
  const char* name;
  uint8_t  pin;
  bool     autoMode;
  bool     manualOn;
  bool     on;
  bool     changedOnce;
  uint32_t lastChangeMs;
  uint32_t minOnMs;
  uint32_t minOffMs;
  char     note[60];
};

Device devs[DEV_COUNT] = {
  { "Heater",      PIN_RELAY_HEATER, true, false, false, false, 0, HEATER_MIN_ON_MS, HEATER_MIN_OFF_MS, "AUTO" },
  { "Air Pump",    PIN_RELAY_AIR,    true, false, false, false, 0, PUMP_MIN_SWITCH_MS, PUMP_MIN_SWITCH_MS, "AUTO" },
  { "Filter Pump", PIN_RELAY_FILTER, true, false, false, false, 0, PUMP_MIN_SWITCH_MS, PUMP_MIN_SWITCH_MS, "AUTO" },
  { "Light",       PIN_RELAY_LIGHT,  true, false, false, false, 0, PUMP_MIN_SWITCH_MS, PUMP_MIN_SWITCH_MS, "AUTO" },
};

bool     turbLatch = false;
bool     autoEnded = false;
uint32_t autoStartMs = 0;

struct LogRec {
  uint32_t ts;
  float    temp, ph, turb, tds, gas;
  uint8_t  outputs;
  uint8_t  alerts;
  uint8_t  flags;      // bit0 = time valid
};

LogRec   logBuf[RAM_POINTS];   // RAM copy for the 24-hour graph
uint16_t logHead  = 0;
uint16_t logCount = 0;
uint32_t lastLogMs = 0;

bool flashOk = false;          // LittleFS mounted

const uint8_t MAX_ALERTS = 8;
const uint8_t MAX_RECS   = 6;
char    alertMsg[MAX_ALERTS][96];
uint8_t alertCount = 0;
char    recMsg[MAX_RECS][120];
uint8_t recCount = 0;
bool    criticalActive = false;
uint8_t critCount = 0;
uint8_t sensorsValid = 0;

bool     buzzerMuted    = false;
bool     buzzActive     = false;
bool     buzzPhaseOn    = false;
uint32_t buzzPhaseStart = 0;

const uint8_t GAS_HIST_N = 60;                  // 5 s samples = 5 minutes
float    gasHist[GAS_HIST_N];
uint8_t  gasHistHead  = 0;
uint8_t  gasHistCount = 0;
uint32_t lastGasHistMs = 0;

// ADS1115
Adafruit_ADS1115 ads;
bool     adsOk = false;
float    adcV[4]       = {0, 0, 0, 0};
int16_t  adcRaw[4]     = {0, 0, 0, 0};
uint16_t adcSamples[4] = {0, 0, 0, 0};
uint8_t  adsChannel = 0;
uint32_t lastAdsSampleMs = 0, lastAdsCheckMs = 0, lastAdsInitMs = 0;
float    turbSensorV = 0;
bool     turbOverCal = false;

// DS18B20
OneWire oneWire(PIN_DS18B20);
DallasTemperature tempBus(&oneWire);
int      tempDevices = 0;
bool     tempPending = false;
uint32_t tempReqMs = 0, lastTempReqMs = 0, lastTempScanMs = 0;
uint8_t  tempFailCount = 0;

// RTC + NTP
RTC_DS3231 rtc;
bool     rtcOk = false;
bool     timeValid = false;
uint32_t epochNow = 0;
bool     ntpSynced = false;
uint32_t lastNtpSyncMs = 0;

// OLED
Adafruit_SSD1306 display(128, 64, &Wire, -1);
bool     oledOk = false;
uint32_t lastOledMs = 0;

Preferences prefs;

WebServer server(80);
bool     apActive = false;
bool     wasWifiConnected = false;
uint32_t wifiStartMs = 0, lastWifiCheckMs = 0;

uint32_t lastSensorCalcMs = 0, lastRtcMs = 0, lastSerialMs = 0;

// =====================================================================
//  6. HELPERS
// =====================================================================
const char* statusName(uint8_t s) {
  switch (s) {
    case ST_OK:   return "OK";
    case ST_WARN: return "WARN";
    case ST_CRIT: return "CRIT";
    default:      return "FAULT";
  }
}

void setValid(Reading& r, float v) {
  r.value = v;
  r.valid = true;
  r.lastGoodMs = millis();
}

void setFault(Reading& r, const char* why) {
  r.valid = false;
  r.status = ST_FAULT;
  snprintf(r.note, sizeof r.note, "%s", why);
}

void applyRange(Reading& r, float lo, float hi, float critLo, float critHi) {
  if (!r.valid) { r.status = ST_FAULT; return; }
  if (r.value < critLo || r.value > critHi) r.status = ST_CRIT;
  else if (r.value < lo || r.value > hi)   r.status = ST_WARN;
  else                                     r.status = ST_OK;

  if (r.status == ST_OK)      snprintf(r.note, sizeof r.note, "Within configured range");
  else if (r.value > hi)      snprintf(r.note, sizeof r.note, "%s", r.status == ST_CRIT ? "Critically HIGH" : "Above limit");
  else                        snprintf(r.note, sizeof r.note, "%s", r.status == ST_CRIT ? "Critically LOW"  : "Below limit");
}

bool adcUsable(uint8_t ch) { return adsOk && adcSamples[ch] >= 6; }

void addAlert(const char* s) {
  if (alertCount < MAX_ALERTS) { snprintf(alertMsg[alertCount], sizeof alertMsg[0], "%s", s); alertCount++; }
}
void addRec(const char* s) {
  if (recCount < MAX_RECS) { snprintf(recMsg[recCount], sizeof recMsg[0], "%s", s); recCount++; }
}

void fmtNum(char* out, size_t n, float v, int dec) {
  if (isnan(v)) snprintf(out, n, "---");
  else          snprintf(out, n, "%.*f", dec, v);
}

uint32_t localSecondsOfDay() {
  return (uint32_t)(((int64_t)epochNow + TZ_OFFSET_SEC) % 86400LL);
}

uint16_t nowMinuteOfDay() { return (uint16_t)(localSecondsOfDay() / 60); }

void formatHM(char* out, size_t n) {
  uint32_t s = localSecondsOfDay();
  snprintf(out, n, "%02lu:%02lu", (unsigned long)(s / 3600), (unsigned long)((s % 3600) / 60));
}

void formatTs(uint32_t ts, bool epochMode, char* out, size_t n) {
  if (!epochMode) { snprintf(out, n, "uptime %lus", (unsigned long)ts); return; }
  time_t t = (time_t)((int64_t)ts + TZ_OFFSET_SEC);
  struct tm tmv;
  gmtime_r(&t, &tmv);
  strftime(out, n, "%Y-%m-%d %H:%M:%S", &tmv);
}

String jsonEsc(const String& s) {
  String o;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((uint8_t)c < 32)  { o += ' '; }
    else                       { o += c; }
  }
  return o;
}

// "HH:MM" <-> minutes
bool parseHM(const String& s, uint16_t& out) {
  if (s.length() < 4 || s.length() > 5) return false;
  int c = s.indexOf(':');
  if (c < 1) return false;
  int h = s.substring(0, c).toInt();
  int m = s.substring(c + 1).toInt();
  if (h < 0 || h > 23 || m < 0 || m > 59) return false;
  out = (uint16_t)(h * 60 + m);
  return true;
}

String fmtHM(uint16_t mins) {
  char b[8];
  snprintf(b, sizeof b, "%02u:%02u", (unsigned)(mins / 60), (unsigned)(mins % 60));
  return String(b);
}

// Is minute-of-day inside window? Supports windows past midnight.
bool inWin(uint16_t nm, Win w) {
  if (w.s == w.e) return true;                     // same start and end = all day
  if (w.s < w.e)  return nm >= w.s && nm < w.e;
  return nm >= w.s || nm < w.e;
}

// =====================================================================
//  7. FLASH STORAGE FOR SETTINGS (keys must be 15 characters or fewer)
// =====================================================================
void loadSettings() {
  prefs.begin("aqua", true);
  for (uint8_t i = 0; i < NG; i++) *GP[i].v = prefs.getFloat(GP[i].key, *GP[i].v);
  for (uint8_t i = 0; i < NP; i++) {
    for (uint8_t p = 0; p < 2; p++) {
      char k[12];
      snprintf(k, sizeof k, "%s%u", PP[i].key, p);
      PP[i].arr[p] = prefs.getFloat(k, PP[i].arr[p]);
    }
  }
  G_AUTO_DAYS = prefs.getFloat("autoDays", G_AUTO_DAYS);
  W_CYC.s   = prefs.getUShort("cycS", W_CYC.s);
  W_CYC.e   = prefs.getUShort("cycE", W_CYC.e);
  W_LIGHT.s = prefs.getUShort("litS", W_LIGHT.s);
  W_LIGHT.e = prefs.getUShort("litE", W_LIGHT.e);
  prefs.end();
}

void saveSettings() {
  prefs.begin("aqua", false);
  for (uint8_t i = 0; i < NG; i++) prefs.putFloat(GP[i].key, *GP[i].v);
  for (uint8_t i = 0; i < NP; i++) {
    for (uint8_t p = 0; p < 2; p++) {
      char k[12];
      snprintf(k, sizeof k, "%s%u", PP[i].key, p);
      prefs.putFloat(k, PP[i].arr[p]);
    }
  }
  prefs.putFloat("autoDays", G_AUTO_DAYS);
  prefs.end();
}

void saveSchedule() {
  prefs.begin("aqua", false);
  prefs.putUShort("cycS", W_CYC.s);
  prefs.putUShort("cycE", W_CYC.e);
  prefs.putUShort("litS", W_LIGHT.s);
  prefs.putUShort("litE", W_LIGHT.e);
  prefs.end();
}

void loadWifi() {
  prefs.begin("aqua", true);
  wifiSsid[0] = prefs.getString("wS0", "");
  wifiPass[0] = prefs.getString("wP0", "");
  wifiSsid[1] = prefs.getString("wS1", "");
  wifiPass[1] = prefs.getString("wP1", "");
  prefs.end();
  if (wifiSsid[0].length() == 0 && strcmp(DEFAULT_WIFI_SSID, "YOUR_WIFI_NAME") != 0) {
    wifiSsid[0] = DEFAULT_WIFI_SSID;
    wifiPass[0] = DEFAULT_WIFI_PASS;
  }
}

void saveWifiSlot(uint8_t s) {
  prefs.begin("aqua", false);
  if (s == 0) { prefs.putString("wS0", wifiSsid[0]); prefs.putString("wP0", wifiPass[0]); }
  else        { prefs.putString("wS1", wifiSsid[1]); prefs.putString("wP1", wifiPass[1]); }
  prefs.end();
}

// =====================================================================
//  8. ANALOG INPUTS (ADS1115) - round-robin, non-blocking
// =====================================================================
void initADS() {
  adsOk = ads.begin(ADS_ADDR);
  if (adsOk) {
    ads.setGain(GAIN_ONE);                 // +/-4.096 V, 0.125 mV per count
    ads.setDataRate(RATE_ADS1115_128SPS);
  }
  lastAdsInitMs = millis();
  Serial.printf("ADS1115: %s\n", adsOk ? "OK" : "NOT FOUND");
}

void updateADS() {
  uint32_t now = millis();

  if (now - lastAdsCheckMs >= 2000) {
    lastAdsCheckMs = now;
    Wire.beginTransmission(ADS_ADDR);
    bool present = (Wire.endTransmission() == 0);
    if (adsOk && !present) {
      adsOk = false;
      for (uint8_t c = 0; c < 4; c++) adcSamples[c] = 0;
      Serial.println("ADS1115 not responding on I2C");
    }
    if (!adsOk && present && now - lastAdsInitMs >= 5000) initADS();
  }
  if (!adsOk) return;

  if (now - lastAdsSampleMs < 20) return;
  lastAdsSampleMs = now;

  int16_t raw = ads.readADC_SingleEnded(adsChannel);
  float   v   = raw * 0.000125f;
  adcRaw[adsChannel] = raw;
  if (adcSamples[adsChannel] == 0) adcV[adsChannel] = v;
  else adcV[adsChannel] += 0.25f * (v - adcV[adsChannel]);
  if (adcSamples[adsChannel] < 65535) adcSamples[adsChannel]++;
  adsChannel = (adsChannel + 1) % 4;
}

// =====================================================================
//  9. TEMPERATURE (DS18B20) - non-blocking conversion
// =====================================================================
void initTemperature() {
  tempBus.begin();
  tempBus.setWaitForConversion(false);
  tempDevices = tempBus.getDeviceCount();
  Serial.printf("DS18B20 devices found: %d\n", tempDevices);
}

void updateTemperature() {
  uint32_t now = millis();

  if (tempDevices == 0) {
    setFault(rTemp, "DS18B20 not found - check wiring and 4.7k pull-up");
    snprintf(rTemp.detail, sizeof rTemp.detail, "GPIO18 - no device");
    if (now - lastTempScanMs >= 5000) {
      lastTempScanMs = now;
      tempBus.begin();
      tempDevices = tempBus.getDeviceCount();
    }
    return;
  }

  if (!tempPending && now - lastTempReqMs >= 2000) {
    tempBus.requestTemperatures();
    tempPending = true;
    tempReqMs = now;
    lastTempReqMs = now;
    return;
  }

  if (tempPending && now - tempReqMs >= 800) {
    tempPending = false;
    float t = tempBus.getTempCByIndex(0);
    if (t == DEVICE_DISCONNECTED_C || t < -55.0f || t > 125.0f) {
      tempFailCount++;
      setFault(rTemp, "Invalid DS18B20 reading - check sensor/wiring");
      if (tempFailCount >= 5) {
        tempFailCount = 0;
        tempBus.begin();
        tempDevices = tempBus.getDeviceCount();
      }
    } else {
      tempFailCount = 0;
      setValid(rTemp, t);
      snprintf(rTemp.detail, sizeof rTemp.detail, "DS18B20, 12-bit");
    }
  }
}

// =====================================================================
//  10. TIME: DS3231 RTC, synced from NTP when Wi-Fi is online
// =====================================================================
void syncRtcFromNtp() {
  if (!rtcOk || !wasWifiConnected) return;
  uint32_t now = millis();
  if (ntpSynced && now - lastNtpSyncMs < NTP_RESYNC_MS) return;

  time_t t = time(nullptr);
  if (t <= 1700000000) return;

  rtc.adjust(DateTime((uint32_t)t));
  ntpSynced = true;
  lastNtpSyncMs = now;
  Serial.println("RTC synced from NTP");
}

void updateRTC() {
  if (rtcOk) {
    DateTime n = rtc.now();
    if (!rtc.lostPower() && n.year() >= 2024) {
      epochNow = n.unixtime();
      timeValid = true;
      return;
    }
  }
  time_t t = time(nullptr);
  if (t > 1700000000) { epochNow = (uint32_t)t; timeValid = true; }
  else                { timeValid = false; }
}

// =====================================================================
//  11. TURBIDITY (voltage -> NTU, two-point linear)
// =====================================================================
bool turbSignalUsable() {
  return adcUsable(CH_TURB) && adcV[CH_TURB] <= 3.20f && turbSensorV >= 0.20f && turbSensorV <= 5.60f;
}

float voltageToNtu(float v, bool& overCal) {
  float span = G_TURB_CLEAR - G_TURB_STDV;
  float ntu  = (G_TURB_CLEAR - v) / span * G_TURB_STDN;
  if (ntu < 0.0f) ntu = 0.0f;
  overCal = (ntu > G_TURB_STDN * 1.10f);
  if (ntu > 2000.0f) ntu = 2000.0f;
  return ntu;
}

// =====================================================================
//  12. ANALOG SENSOR CALCULATION (every 500 ms)
// =====================================================================
// pH electrode slope scales with absolute temperature (Nernst)
float phTempFactor() {
  float t = rTemp.valid ? rTemp.value : 25.0f;
  return (t + 273.15f) / 298.15f;
}

void calcAnalogSensors() {
  // ---- pH (A0) ----
  if (!adcUsable(CH_PH)) {
    setFault(rPh, adsOk ? "Waiting for ADC samples" : "ADS1115 communication error");
  } else if (adcV[CH_PH] < 0.05f || adcV[CH_PH] > 3.25f) {
    setFault(rPh, "Voltage out of range - check electrode/module wiring");
  } else if (fabs(G_PH_V4 - G_PH_V7) < 0.05f) {
    setFault(rPh, "pH not calibrated - capture pH 7 and pH 4 buffers");
  } else {
    float slopeCal = (G_PH_V4 - G_PH_V7) / 3.0f;            // volts per pH at 25 C
    float ph = 7.0f - (adcV[CH_PH] - G_PH_V7) / (slopeCal * phTempFactor());
    if (ph < PH_SENSOR_MIN || ph > PH_SENSOR_MAX) {
      setFault(rPh, "Sensor error: pH outside 3.5-10 - check electrode");
    } else {
      setValid(rPh, ph);
      float t = rTemp.valid ? rTemp.value : 25.0f;
      snprintf(rPh.detail, sizeof rPh.detail, "2-point cal, %.1fC", t);
    }
  }

  // ---- TDS (A1), temperature compensated ----
  if (!adcUsable(CH_TDS)) {
    setFault(rTds, adsOk ? "Waiting for ADC samples" : "ADS1115 communication error");
  } else if (adcV[CH_TDS] < 0.02f || adcV[CH_TDS] > 3.25f) {
    setFault(rTds, "No or railed signal - check probe and wiring");
  } else {
    float tc   = rTemp.valid ? rTemp.value : 25.0f;
    float comp = 1.0f + 0.02f * (tc - 25.0f);
    float vc   = adcV[CH_TDS] / comp;
    float tds  = (133.42f * vc * vc * vc - 255.86f * vc * vc + 857.39f * vc) * 0.5f * G_TDS_CAL;
    if (tds < 0) tds = 0;
    setValid(rTds, tds);
    snprintf(rTds.detail, sizeof rTds.detail, "%s", rTemp.valid ? "temp compensated" : "25C assumed");
  }

  // ---- Gas MQ-135 (A2): index = volts x 100 ----
  if (!adcUsable(CH_GAS)) {
    setFault(rGas, adsOk ? "Waiting for ADC samples" : "ADS1115 communication error");
  } else if (adcV[CH_GAS] > 3.25f) {
    setFault(rGas, "Input railed - check MQ-135 wiring");
  } else if (adcV[CH_GAS] < 0.02f) {
    setFault(rGas, "No gas signal - check MQ-135 power and wiring");
  } else {
    setValid(rGas, adcV[CH_GAS] * GAS_INDEX_SCALE);
    snprintf(rGas.detail, sizeof rGas.detail, "%.3f V | base %.1f", adcV[CH_GAS], G_GAS_BASE);
  }

  // ---- Turbidity TS-300B (A3): NTU from voltage ----
  turbSensorV = adcV[CH_TURB] / TURB_DIVIDER_RATIO;
  turbOverCal = false;
  if (!adcUsable(CH_TURB)) {
    setFault(rTurb, adsOk ? "Waiting for ADC samples" : "ADS1115 communication error");
  } else if (adcV[CH_TURB] > 3.20f) {
    setFault(rTurb, "ADC near 3.3V limit - check divider");
  } else if (adcRaw[CH_TURB] < 20 || turbSensorV < 0.20f) {
    setFault(rTurb, "No signal - check TS-300B power and AO wiring");
  } else if (turbSensorV > 5.60f) {
    setFault(rTurb, "Sensor voltage too high - check 5V supply");
  } else if (G_TURB_CLEAR - G_TURB_STDV < 0.05f) {
    setFault(rTurb, "Invalid calibration - clear must read higher V than standard");
  } else {
    float ntu = voltageToNtu(turbSensorV, turbOverCal);
    setValid(rTurb, ntu);
    snprintf(rTurb.detail, sizeof rTurb.detail, "2-point cal, std %.0f NTU", G_TURB_STDN);
  }
}

// =====================================================================
//  13. STATUS EVALUATION
// =====================================================================
void evaluateGasStatus() {
  if (!rGas.valid) { rGas.status = ST_FAULT; return; }

  float d  = rGas.value - G_GAS_BASE;
  float ad = fabs(d);
  if (ad >= G_GAS_CRIT) {
    rGas.status = ST_CRIT;
    snprintf(rGas.note, sizeof rGas.note, "CRITICAL %+.0f from baseline", d);
  } else if (ad >= G_GAS_WARN) {
    rGas.status = ST_WARN;
    snprintf(rGas.note, sizeof rGas.note, "WARNING %+.0f from baseline", d);
  } else {
    rGas.status = ST_OK;
    snprintf(rGas.note, sizeof rGas.note, "Normal %+.0f from baseline", d);
  }
}

void evaluateSensorStatus() {
  const uint8_t pid = activeProfile;
  uint32_t now = millis();

  // Stale data becomes invalid (never shown as current)
  for (uint8_t i = 0; i < 5; i++) {
    if (SENS[i]->valid && now - SENS[i]->lastGoodMs > STALE_MS)
      setFault(*SENS[i], "No new data - check sensor and wiring");
  }

  applyRange(rTemp, P_TMIN[pid], P_TMAX[pid], P_TMIN[pid] - TEMP_CRIT_MARGIN, P_TMAX[pid] + TEMP_CRIT_MARGIN);
  applyRange(rPh,   P_PHMIN[pid], P_PHMAX[pid], P_PHMIN[pid] - PH_CRIT_MARGIN, P_PHMAX[pid] + PH_CRIT_MARGIN);

  if (rTurb.valid && turbOverCal) {
    rTurb.status = ST_WARN;
    snprintf(rTurb.note, sizeof rTurb.note, "Beyond calibration - recalibrate");
  } else {
    applyRange(rTurb, 0.0f, P_TURB[pid], -1.0f, P_TURB[pid] + TURB_CRIT_ADD);
  }

  applyRange(rTds, P_TDSMIN[pid], P_TDSMAX[pid], P_TDSMIN[pid] * 0.5f, P_TDSMAX[pid] * TDS_CRIT_FACTOR);
  evaluateGasStatus();

  sensorsValid = 0;
  for (uint8_t i = 0; i < 5; i++) if (SENS[i]->valid) sensorsValid++;
}

void evaluateAlerts() {
  const uint8_t pid = activeProfile;
  char buf[96];
  bool warm = millis() > WARMUP_GRACE_MS;

  alertCount = 0; recCount = 0; critCount = 0; criticalActive = false;

  for (uint8_t i = 0; i < 5; i++) {
    const Reading& r = *SENS[i];
    bool isCrit = (r.status == ST_CRIT) || (r.status == ST_FAULT && FAULT_IS_CRITICAL && warm);
    if (isCrit) { criticalActive = true; critCount++; }
    if (r.status != ST_OK) {
      snprintf(buf, sizeof buf, "%s %s: %s", isCrit ? "CRIT" : "WARN", SENS_NAMES[i], r.note);
      addAlert(buf);
    }
  }

  if (!timeValid) addAlert("WARN Time not valid - log uses uptime seconds");
  if (!wasWifiConnected) addAlert(apActive ? "WARN Wi-Fi offline - hotspot mode active" : "WARN Wi-Fi connecting...");
  if (!flashOk) addAlert("WARN Flash log not available - records kept in RAM only");
  if (sensorsValid == 0) addAlert("WARN All sensors offline - devices still run; use MANUAL if needed");
  if (!rTemp.valid) addAlert("WARN Heater locked OFF - temperature invalid or stale");

  if (!rTemp.valid)                    addRec("Temperature sensor: check DS18B20 wiring and the 4.7k pull-up resistor. Heater is locked OFF for safety.");
  else if (rTemp.value > P_TMAX[pid])  addRec("Temperature is too high: heater is OFF. Check cooling, shade and water circulation.");
  else if (rTemp.value < P_TMIN[pid])  addRec("Temperature is too low: check the heater and its relay.");

  if (!rPh.valid)                      addRec("pH unavailable: check the electrode, module and buffer calibration.");
  else if (rPh.value < P_PHMIN[pid])   addRec("pH is low: test with a reference kit and find the cause. Nothing is dosed automatically.");
  else if (rPh.value > P_PHMAX[pid])   addRec("pH is high: test with a reference kit and find the cause. Nothing is dosed automatically.");

  if (!rTurb.valid)                    addRec("Turbidity unavailable: check TS-300B wiring. Air pump and filter keep their schedule.");
  else if (turbOverCal)                addRec("Turbidity is beyond the calibrated range: recalibrate with a standard solution.");
  else if (rTurb.status != ST_OK)      addRec("Water is turbid: air pump and filter run together until the water clears.");

  if (!rTds.valid)                     addRec("TDS unavailable: check the TDS probe and meter power.");
  else if (rTds.value > P_TDSMAX[pid]) addRec("TDS is unusually high: check feeding and waste, consider a partial water change.");
  else if (rTds.value < P_TDSMIN[pid]) addRec("TDS is low: check the water source and recent water changes.");

  if (!rGas.valid)                     addRec("Gas sensor unavailable: check MQ-135 5V heater power and wiring.");
  else if (rGas.status != ST_OK)       addRec("Gas changed from baseline: check ventilation, cover and feeding.");
}

// =====================================================================
//  14. RELAYS / AUTOMATION
// =====================================================================
void setOutput(uint8_t i, bool on) {
  Device& d = devs[i];
  if (d.changedOnce && d.on == on) return;
  d.on = on;
  d.changedOnce = true;
  d.lastChangeMs = millis();
  digitalWrite(d.pin, on ? LOW : HIGH);            // Active-LOW relay
  Serial.printf("%s -> %s\n", d.name, on ? "ON" : "OFF");
}

void applyDevice(uint8_t i, bool autoWant, const char* why) {
  Device& d = devs[i];

  if (!d.autoMode) {                                // MANUAL always wins
    snprintf(d.note, sizeof d.note, "MANUAL: %s", d.manualOn ? "ON" : "OFF");
    setOutput(i, d.manualOn);
    return;
  }

  snprintf(d.note, sizeof d.note, "%s", why);
  if (autoWant == d.on) return;

  if (d.changedOnce) {
    uint32_t elapsed = millis() - d.lastChangeMs;
    if (autoWant  && elapsed < d.minOffMs) return;
    if (!autoWant && elapsed < d.minOnMs)  return;
  }
  setOutput(i, autoWant);
}

// Heater safety: runs after every mode. Invalid/stale temperature or
// reaching the maximum forces the heater OFF, even in MANUAL mode.
void heaterSafety() {
  const uint8_t pid = activeProfile;
  Device& d = devs[DEV_HEATER];

  bool unsafe = !rTemp.valid || rTemp.value >= P_TMAX[pid];
  if (!unsafe) return;

  if (d.on) setOutput(DEV_HEATER, false);
  d.manualOn = false;                               // dashboard shows OFF until user asks again
  snprintf(d.note, sizeof d.note, "%s",
           rTemp.valid ? "SAFETY OFF: reached maximum temperature"
                       : "SAFETY OFF: temperature invalid or stale");
}

// Air/filter cycle inside W_CYC: air ON for airOn minutes, then filter ON for filtOn minutes.
// With a valid clock the cycle starts at the window start. Without a clock it runs on the device timer.
void cycleState(bool& airSlot, bool& inWindow, const char*& src) {
  uint32_t airSec  = (uint32_t)(G_AIR_ON_MIN  * 60.0f + 0.5f);
  uint32_t filtSec = (uint32_t)(G_FILT_ON_MIN * 60.0f + 0.5f);
  uint32_t cycle   = airSec + filtSec;
  if (cycle == 0) { airSlot = false; inWindow = false; src = "none"; return; }

  if (timeValid) {
    uint32_t sod = localSecondsOfDay();
    inWindow = inWin((uint16_t)(sod / 60), W_CYC);
    uint32_t startSec = (W_CYC.s == W_CYC.e) ? 0 : (uint32_t)W_CYC.s * 60UL;
    uint32_t since = (sod >= startSec) ? (sod - startSec) : (sod + 86400UL - startSec);
    airSlot = (since % cycle) < airSec;
    src = "clock";
  } else {
    inWindow = true;                                // no clock: ignore window, keep cycle running
    airSlot = ((millis() / 1000UL) % cycle) < airSec;
    src = "timer";
  }
}

void checkAutoExpiry() {
  if (G_AUTO_DAYS < 0.5f) return;
  bool any = false;
  for (uint8_t i = 0; i < DEV_COUNT; i++) if (devs[i].autoMode) any = true;
  if (!any) return;

  uint32_t limit = (uint32_t)(G_AUTO_DAYS * 86400000.0f);
  if (millis() - autoStartMs < limit) return;

  for (uint8_t i = 0; i < DEV_COUNT; i++) {
    if (devs[i].autoMode) {
      devs[i].autoMode = false;
      devs[i].manualOn = devs[i].on;
    }
  }
  autoEnded = true;
  Serial.println("Auto period ended - devices switched to MANUAL");
}

long autoLeftSec() {
  if (G_AUTO_DAYS < 0.5f) return -1;
  bool any = false;
  for (uint8_t i = 0; i < DEV_COUNT; i++) if (devs[i].autoMode) any = true;
  if (!any) return -1;
  long total = (long)(G_AUTO_DAYS * 86400.0f);
  long used  = (long)((millis() - autoStartMs) / 1000UL);
  return (total - used > 0) ? (total - used) : 0;
}

void updateAutomation() {
  const uint8_t pid = activeProfile;

  // HEATER (auto): ON below minimum, OFF at maximum; invalid temperature = OFF
  bool heaterWant = devs[DEV_HEATER].on;
  const char* heaterWhy = "AUTO: holding (inside band)";
  if (!rTemp.valid)                     { heaterWant = false; heaterWhy = "AUTO: OFF - no valid temperature"; }
  else if (rTemp.value < P_TMIN[pid])   { heaterWant = true;  heaterWhy = "AUTO: heating (below minimum)"; }
  else if (rTemp.value >= P_TMAX[pid])  { heaterWant = false; heaterWhy = "AUTO: OFF (reached maximum)"; }

  // Turbidity latch with hysteresis. Invalid turbidity never stops the schedule.
  if (rTurb.valid) {
    if (rTurb.value >= P_TURB[pid])                        turbLatch = true;
    else if (rTurb.value <= P_TURB[pid] - TURB_HYSTERESIS) turbLatch = false;
  } else {
    turbLatch = false;
  }

  bool airSlot = false, cycInWin = false;
  const char* src = "";
  cycleState(airSlot, cycInWin, src);

  bool airWant, filterWant;
  char airWhy[60], filterWhy[60];

  if (turbLatch) {
    // Water is dirty: both pumps run together until the water clears
    airWant    = true;
    filterWant = true;
    snprintf(airWhy,    sizeof airWhy,    "AUTO: ON (water turbid - both pumps)");
    snprintf(filterWhy, sizeof filterWhy, "AUTO: ON (water turbid - both pumps)");
  } else {
    airWant    = cycInWin && airSlot;
    filterWant = cycInWin && !airSlot;
    if (airWant)    snprintf(airWhy, sizeof airWhy, "AUTO: ON (air slot, %s)", src);
    else            snprintf(airWhy, sizeof airWhy, "AUTO: OFF (%s)", cycInWin ? "filter slot" : "outside cycle");
    if (filterWant) snprintf(filterWhy, sizeof filterWhy, "AUTO: ON (filter slot, %s)", src);
    else            snprintf(filterWhy, sizeof filterWhy, "AUTO: OFF (%s)", cycInWin ? "air slot" : "outside cycle");
  }

  // LIGHT: its own window, needs a valid clock
  bool lightWant = false;
  const char* lightWhy = "AUTO: OFF - time not valid";
  if (timeValid) {
    lightWant = inWin(nowMinuteOfDay(), W_LIGHT);
    lightWhy  = lightWant ? "AUTO: ON (light window)" : "AUTO: OFF (outside light window)";
  }

  applyDevice(DEV_HEATER, heaterWant, heaterWhy);
  heaterSafety();                                   // safety always has the last word
  applyDevice(DEV_AIR,    airWant,    airWhy);
  applyDevice(DEV_FILTER, filterWant, filterWhy);
  applyDevice(DEV_LIGHT,  lightWant,  lightWhy);

  for (uint8_t i = 0; i < DEV_COUNT; i++)
    digitalWrite(devs[i].pin, devs[i].on ? LOW : HIGH);
}

// =====================================================================
//  15. BUZZER (1 s ON / 3 s OFF, first beep immediate, mute keeps visuals)
// =====================================================================
void updateBuzzer() {
  uint32_t now = millis();
  bool shouldRun = criticalActive && !buzzerMuted;

  if (!shouldRun) {
    buzzActive = false;
    digitalWrite(PIN_BUZZER, LOW);
    return;
  }
  if (!buzzActive) {
    buzzActive = true;
    buzzPhaseOn = true;
    buzzPhaseStart = now;
  }
  if (buzzPhaseOn) {
    digitalWrite(PIN_BUZZER, HIGH);
    if (now - buzzPhaseStart >= BUZZ_ON_MS) { buzzPhaseOn = false; buzzPhaseStart = now; }
  } else {
    digitalWrite(PIN_BUZZER, LOW);
    if (now - buzzPhaseStart >= BUZZ_OFF_MS) { buzzPhaseOn = true; buzzPhaseStart = now; }
  }
}

// =====================================================================
//  16. FLASH LOG (LittleFS): one record every 10 min, at least 10 days
// =====================================================================
// One CSV line for one record
size_t formatLogLine(const LogRec& r, char* line, size_t n) {
  char tbuf[32], a[12], b[12], c[12], d[12], e[12];
  formatTs(r.ts, (r.flags & 1), tbuf, sizeof tbuf);
  fmtNum(a, sizeof a, r.temp, 1);
  fmtNum(b, sizeof b, r.ph, 2);
  fmtNum(c, sizeof c, r.turb, 1);
  fmtNum(d, sizeof d, r.tds, 0);
  fmtNum(e, sizeof e, r.gas, 1);
  int w = snprintf(line, n, "%s,%d,%s,%s,%s,%s,%s,%d,%d,%d,%d,%u\n",
                   tbuf, r.flags & 1, a, b, c, d, e,
                   (r.outputs >> 0) & 1, (r.outputs >> 1) & 1,
                   (r.outputs >> 2) & 1, (r.outputs >> 3) & 1,
                   (unsigned)r.alerts);
  return w > 0 ? (size_t)w : 0;
}

// Mount flash. Formats only if mounting fails.
bool initFlashLog() {
  flashOk = LittleFS.begin(true);
  if (!flashOk) {
    Serial.println("LittleFS mount failed - log will be RAM only");
    return false;
  }
  if (!LittleFS.exists(LOG_FILE)) {
    File f = LittleFS.open(LOG_FILE, FILE_WRITE);
    if (f) { f.print(LOG_HEADER); f.close(); }
  }
  Serial.printf("Flash log ready: %u of %u bytes used\n",
                (unsigned)LittleFS.usedBytes(), (unsigned)LittleFS.totalBytes());
  return true;
}

// Current file becomes the old file; a fresh current file starts
void rotateLog() {
  LittleFS.remove(LOG_OLD);
  LittleFS.rename(LOG_FILE, LOG_OLD);
  File nf = LittleFS.open(LOG_FILE, FILE_WRITE);
  if (nf) { nf.print(LOG_HEADER); nf.close(); }
  Serial.println("Flash log rotated");
}

// Write one record to flash right away (nothing waits in RAM)
void appendFlash(const LogRec& rec) {
  if (!flashOk) return;

  File f = LittleFS.open(LOG_FILE, FILE_APPEND);
  if (!f) { Serial.println("Flash append failed"); return; }

  if (f.size() >= LOG_MAX_BYTES) {
    f.close();
    rotateLog();
    f = LittleFS.open(LOG_FILE, FILE_APPEND);
    if (!f) return;
  }

  char line[200];
  formatLogLine(rec, line, sizeof line);
  f.print(line);
  f.close();
}

// Stream a file line by line into the HTTP response
void sendFileLines(const char* path, bool skipHeader) {
  File f = LittleFS.open(path, FILE_READ);
  if (!f) return;
  bool first = true;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    bool isHeader = first;
    first = false;
    if (isHeader && skipHeader) continue;
    if (line.length() == 0) continue;
    server.sendContent(line + "\n");
  }
  f.close();
}

// =====================================================================
//  17. DATA LOGGING (every 10 minutes) AND GAS HISTORY
// =====================================================================
void pushGasHist() {
  if (!rGas.valid) return;
  gasHist[gasHistHead] = rGas.value;
  gasHistHead = (gasHistHead + 1) % GAS_HIST_N;
  if (gasHistCount < GAS_HIST_N) gasHistCount++;
}

void updateLogging() {
  uint32_t now = millis();
  if (now - lastLogMs < LOG_INTERVAL_MS) return;
  lastLogMs = now;

  LogRec rec;
  rec.ts      = timeValid ? epochNow : now / 1000;
  rec.flags   = timeValid ? 1 : 0;
  rec.temp    = rTemp.valid ? rTemp.value : NAN;
  rec.ph      = rPh.valid   ? rPh.value   : NAN;
  rec.turb    = rTurb.valid ? rTurb.value : NAN;
  rec.tds     = rTds.valid  ? rTds.value  : NAN;
  rec.gas     = rGas.valid  ? rGas.value  : NAN;
  rec.outputs = 0;
  for (uint8_t i = 0; i < DEV_COUNT; i++) if (devs[i].on) rec.outputs |= (1 << i);
  rec.alerts  = alertCount;

  // RAM copy for the 24-hour graph
  logBuf[logHead] = rec;
  logHead = (logHead + 1) % RAM_POINTS;
  if (logCount < RAM_POINTS) logCount++;

  // Flash copy, written immediately
  appendFlash(rec);
}

// =====================================================================
//  18. WI-FI: phone hotspot -> laptop hotspot -> ESP32 hotspot
// =====================================================================
String wifiStatusText() {
  if (wasWifiConnected) return "Connected: " + WiFi.SSID();
  if (wifiTry && wifiSsid[wifiSlot].length()) return "Trying: " + wifiSsid[wifiSlot];
  if (apActive) return String("Hotspot: ") + AP_SSID;
  return "Offline";
}

void wifiStartAttempt() {
  for (uint8_t k = 0; k < 2; k++) {
    uint8_t s = (wifiSlot + k) % 2;
    if (wifiSsid[s].length()) {
      wifiSlot = s;
      WiFi.begin(wifiSsid[s].c_str(), wifiPass[s].c_str());
      wifiTry = true;
      wifiTryStart = millis();
      return;
    }
  }
  wifiTry = false;
}

void updateWiFi() {
  uint32_t now = millis();
  if (now - lastWifiCheckMs < 1000) return;
  lastWifiCheckMs = now;

  bool conn = (WiFi.status() == WL_CONNECTED);

  if (conn) {
    if (!wasWifiConnected) {
      Serial.print("Wi-Fi connected. Dashboard: http://");
      Serial.println(WiFi.localIP());
    }
    wasWifiConnected = true;
    wifiTry = false;
  } else {
    if (wasWifiConnected) {
      Serial.println("Wi-Fi lost - reconnecting");
      wasWifiConnected = false;
      wifiLastTry = 0;
    }
    if (wifiTry && now - wifiTryStart >= WIFI_TRY_MS) {
      wifiTry = false;
      wifiSlot = (wifiSlot + 1) % 2;
      wifiLastTry = 0;
    }
    if (!wifiTry && now - wifiLastTry >= 1000) {
      wifiLastTry = now;
      wifiStartAttempt();
    }
  }

  if (!conn && !apActive && now - wifiStartMs > WIFI_AP_AFTER_MS) {
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(AP_SSID, AP_PASSWORD);
    apActive = true;
    Serial.print("Hotspot started: ");
    Serial.print(AP_SSID);
    Serial.print("  Dashboard: http://");
    Serial.println(WiFi.softAPIP());
  }
}

// =====================================================================
//  19. OLED (128 x 64, one screen)
//  Aquarium  HH:MM   OK/WARN/ALARM
//  Temp      TDS
//  pH        Gas
//  Turb      Buzzer
//  Light  Air  Filt  Heat (ON/OFF)
// =====================================================================
void sensorText(char* out, size_t n, const char* label, const Reading& r, const char* unit, int dec) {
  if (!r.valid) snprintf(out, n, "%s ---", label);
  else          snprintf(out, n, "%s %.*f%s", label, dec, r.value, unit);
}

void drawSingleScreen() {
  display.clearDisplay();
  display.setTextSize(1);

  bool anyNotOk = false;
  for (uint8_t i = 0; i < 5; i++) if (SENS[i]->status != ST_OK) anyNotOk = true;
  const char* stTxt = criticalActive ? "ALARM" : (anyNotOk ? "WARN" : "OK");

  if (criticalActive) {
    display.fillRect(0, 0, 128, 10, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
  } else {
    display.setTextColor(SSD1306_WHITE);
  }

  display.setCursor(2, 1);
  display.print(PROFILE_SHORT[activeProfile]);

  char hm[8] = "--:--";
  if (timeValid) formatHM(hm, sizeof hm);
  display.setCursor(52, 1);
  display.print(hm);

  display.setCursor(126 - 6 * (int)strlen(stTxt), 1);
  display.print(stTxt);

  display.setTextColor(SSD1306_WHITE);
  display.drawFastHLine(0, 11, 128, SSD1306_WHITE);

  char b[20];
  sensorText(b, sizeof b, "Temp", rTemp, "C", 1);   display.setCursor(2, 14); display.print(b);
  sensorText(b, sizeof b, "pH",   rPh,   "",  2);   display.setCursor(2, 23); display.print(b);
  sensorText(b, sizeof b, "Turb", rTurb, "NTU", 0); display.setCursor(2, 32); display.print(b);

  sensorText(b, sizeof b, "TDS",  rTds,  "ppm", 0); display.setCursor(66, 14); display.print(b);
  sensorText(b, sizeof b, "Gas",  rGas,  "",    0); display.setCursor(66, 23); display.print(b);
  snprintf(b, sizeof b, "Buzz %s", buzzerMuted ? "OFF" : "ON");
  display.setCursor(66, 32); display.print(b);

  display.drawFastVLine(63, 13, 28, SSD1306_WHITE);

  display.drawFastHLine(0, 42, 128, SSD1306_WHITE);
  const uint8_t order[4]  = { DEV_LIGHT, DEV_AIR, DEV_FILTER, DEV_HEATER };
  const char*   labels[4] = { "Light", "Air", "Filt", "Heat" };
  for (uint8_t c = 0; c < 4; c++) {
    int x  = c * 32;
    int lw = 6 * (int)strlen(labels[c]);
    display.setCursor(x + (32 - lw) / 2, 45);
    display.print(labels[c]);

    const char* st = devs[order[c]].on ? "ON" : "OFF";
    int sw = 6 * (int)strlen(st);
    display.setCursor(x + (32 - sw) / 2, 54);
    display.print(st);

    if (c > 0) display.drawFastVLine(x, 43, 21, SSD1306_WHITE);
  }

  display.display();
}

void updateOLED() {
  if (!oledOk) return;
  uint32_t now = millis();
  if (now - lastOledMs < 500) return;
  lastOledMs = now;
  drawSingleScreen();
}

// =====================================================================
//  20. JSON HELPERS
// =====================================================================
void appendSensor(String& j, const char* name, const char* unit, const Reading& r, int dec, bool first) {
  if (!first) j += ',';
  j += "{\"name\":\""; j += name;
  j += "\",\"unit\":\""; j += unit;
  j += "\",\"value\":"; j += r.valid ? String(r.value, dec) : String("null");
  j += ",\"status\":\""; j += statusName(r.status);
  j += "\",\"connected\":"; j += r.valid ? "true" : "false";
  j += ",\"note\":\""; j += jsonEsc(String(r.note));
  j += "\",\"detail\":\""; j += jsonEsc(String(r.detail));
  j += "\"}";
}

void appendParam(String& j, const char* k, const char* l, float v, float mn, float mx) {
  j += "{\"k\":\""; j += k;
  j += "\",\"l\":\""; j += l;
  j += "\",\"v\":"; j += String(v, 3);
  j += ",\"mn\":"; j += String(mn, 2);
  j += ",\"mx\":"; j += String(mx, 2);
  j += "}";
}

void sendErr(uint16_t code, const String& why) {
  server.send(code, "application/json", "{\"ok\":false,\"reason\":\"" + jsonEsc(why) + "\"}");
}

// Float -> JSON number or null
void jsonNum(char* o, size_t n, float v) {
  if (isnan(v)) snprintf(o, n, "null");
  else          snprintf(o, n, "%.2f", v);
}

// =====================================================================
//  21. WEB HANDLERS
// =====================================================================
void handleRoot() {
  server.send(200, "text/html; charset=utf-8", DASHBOARD_HTML);
}

void handleStatus() {
  char tbuf[32] = "TIME NOT SET";
  if (timeValid) formatTs(epochNow, true, tbuf, sizeof tbuf);

  bool anyAuto = false;
  for (uint8_t i = 0; i < DEV_COUNT; i++) if (devs[i].autoMode) anyAuto = true;

  String j;
  j.reserve(3000);
  j  = "{";
  j += "\"profile\":\""; j += PROFILE_NAME[activeProfile]; j += "\",";
  j += "\"profileId\":"; j += activeProfile; j += ",";
  j += "\"muted\":"; j += buzzerMuted ? "true" : "false"; j += ",";
  j += "\"critical\":"; j += criticalActive ? "true" : "false"; j += ",";
  j += "\"sensorsValid\":"; j += sensorsValid; j += ",";
  j += "\"time\":\""; j += tbuf; j += "\",";
  j += "\"timeValid\":"; j += timeValid ? "true" : "false"; j += ",";
  j += "\"ntp\":"; j += ntpSynced ? "true" : "false"; j += ",";
  j += "\"wifi\":\""; j += jsonEsc(wifiStatusText()); j += "\",";
  j += "\"ip\":\""; j += (wasWifiConnected ? WiFi.localIP() : WiFi.softAPIP()).toString(); j += "\",";
  j += "\"tempOk\":"; j += rTemp.valid ? "true" : "false"; j += ",";
  j += "\"autoDays\":"; j += (int)G_AUTO_DAYS; j += ",";
  j += "\"autoLeft\":"; j += String(autoLeftSec()); j += ",";
  j += "\"anyAuto\":"; j += anyAuto ? "true" : "false"; j += ",";
  j += "\"autoEnded\":"; j += autoEnded ? "true" : "false"; j += ",";
  j += "\"gasBase\":"; j += String(G_GAS_BASE, 1); j += ",";
  j += "\"gasWarn\":"; j += String(G_GAS_WARN, 0); j += ",";
  j += "\"gasCrit\":"; j += String(G_GAS_CRIT, 0); j += ",";

  j += "\"sensors\":[";
  appendSensor(j, "Temperature", "C",   rTemp, 1, true);
  appendSensor(j, "pH",          "pH",  rPh,   2, false);
  appendSensor(j, "Turbidity",   "NTU", rTurb, 1, false);
  appendSensor(j, "TDS",         "ppm", rTds,  0, false);
  appendSensor(j, "Gas",         "idx", rGas,  1, false);
  j += "],";

  j += "\"devices\":[";
  for (uint8_t i = 0; i < DEV_COUNT; i++) {
    if (i) j += ',';
    j += "{\"name\":\""; j += devs[i].name;
    j += "\",\"on\":"; j += devs[i].on ? "true" : "false";
    j += ",\"auto\":"; j += devs[i].autoMode ? "true" : "false";
    j += ",\"note\":\""; j += jsonEsc(String(devs[i].note)); j += "\"}";
  }
  j += "],";

  j += "\"alerts\":[";
  for (uint8_t i = 0; i < alertCount; i++) { if (i) j += ','; j += '"'; j += jsonEsc(String(alertMsg[i])); j += '"'; }
  j += "],";

  j += "\"recs\":[";
  for (uint8_t i = 0; i < recCount; i++) { if (i) j += ','; j += '"'; j += jsonEsc(String(recMsg[i])); j += '"'; }
  j += "]}";

  server.send(200, "application/json", j);
}

void handleSettingsGet() {
  String j;
  j.reserve(3500);
  j = "{\"pid\":"; j += activeProfile; j += ",\"g\":[";
  for (uint8_t i = 0; i < NG; i++) {
    if (i) j += ',';
    appendParam(j, GP[i].key, GP[i].label, *GP[i].v, GP[i].mn, GP[i].mx);
  }
  j += "],\"p\":[";
  for (uint8_t i = 0; i < NP; i++) {
    if (i) j += ',';
    appendParam(j, PP[i].key, PP[i].label, PP[i].arr[activeProfile], PP[i].mn, PP[i].mx);
  }
  j += "],\"wifi\":[";
  for (uint8_t s = 0; s < 2; s++) {
    if (s) j += ',';
    j += "{\"ssid\":\""; j += jsonEsc(wifiSsid[s]); j += "\"}";
  }
  j += "],\"sched\":{\"cS\":\""; j += fmtHM(W_CYC.s);
  j += "\",\"cE\":\""; j += fmtHM(W_CYC.e);
  j += "\",\"lS\":\""; j += fmtHM(W_LIGHT.s);
  j += "\",\"lE\":\""; j += fmtHM(W_LIGHT.e);
  j += "\"},\"autoDays\":"; j += (int)G_AUTO_DAYS;
  j += "}";
  server.send(200, "application/json", j);
}

// Validates everything first; nothing changes if any value is wrong
void handleSettingsPost() {
  float gs[NG];
  float ps[NP];
  for (uint8_t i = 0; i < NG; i++) gs[i] = *GP[i].v;
  for (uint8_t i = 0; i < NP; i++) ps[i] = PP[i].arr[activeProfile];

  for (uint8_t i = 0; i < NG; i++) {
    String s = server.arg(GP[i].key);
    s.trim();
    if (!s.length()) continue;
    float v = s.toFloat();
    if (!(v >= GP[i].mn && v <= GP[i].mx)) {
      sendErr(400, String(GP[i].label) + " must be between " + String(GP[i].mn, 2) + " and " + String(GP[i].mx, 2));
      return;
    }
    gs[i] = v;
  }

  for (uint8_t i = 0; i < NP; i++) {
    String s = server.arg(PP[i].key);
    s.trim();
    if (!s.length()) continue;
    float v = s.toFloat();
    if (!(v >= PP[i].mn && v <= PP[i].mx)) {
      sendErr(400, String(PP[i].label) + " must be between " + String(PP[i].mn, 2) + " and " + String(PP[i].mx, 2));
      return;
    }
    ps[i] = v;
  }

  if (!(ps[P_TMIN_I] < ps[P_TMAX_I]))     { sendErr(400, "Temperature min must be below max"); return; }
  if (!(ps[P_PHMIN_I] < ps[P_PHMAX_I]))   { sendErr(400, "pH min must be below pH max"); return; }
  if (!(ps[P_TDSMIN_I] < ps[P_TDSMAX_I])) { sendErr(400, "TDS min must be below TDS max"); return; }
  if (!(gs[G_GASWARN] < gs[G_GASCRIT]))   { sendErr(400, "Gas warning must be below gas critical"); return; }
  if (!(gs[G_TSTDV] < gs[G_TCLEAR] - 0.05f)) { sendErr(400, "Turbidity standard V must be lower than clear V"); return; }

  for (uint8_t i = 0; i < NG; i++) *GP[i].v = gs[i];
  for (uint8_t i = 0; i < NP; i++) PP[i].arr[activeProfile] = ps[i];
  saveSettings();
  server.send(200, "application/json", "{\"ok\":true}");
}

// Schedules: HH:MM for each. Same start and end = all day.
void handleSchedule() {
  uint16_t cs, ce, ls, le;
  if (!parseHM(server.arg("cS"), cs) || !parseHM(server.arg("cE"), ce) ||
      !parseHM(server.arg("lS"), ls) || !parseHM(server.arg("lE"), le)) {
    sendErr(400, "use HH:MM format for all four times");
    return;
  }
  W_CYC   = { cs, ce };
  W_LIGHT = { ls, le };
  saveSchedule();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleProfile() {
  int p = server.arg("p").toInt();
  if (p == 0 || p == 1) activeProfile = (uint8_t)p;
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleMute() {
  buzzerMuted = (server.arg("v") == "1");
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleMode() {
  String m = server.arg("m");
  if (m == "auto") {
    for (uint8_t i = 0; i < DEV_COUNT; i++) devs[i].autoMode = true;
    autoStartMs = millis();
    autoEnded = false;
  } else if (m == "manual") {
    for (uint8_t i = 0; i < DEV_COUNT; i++) {
      devs[i].autoMode = false;
      devs[i].manualOn = devs[i].on;
    }
  } else {
    sendErr(400, "mode must be auto or manual");
    return;
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleAutoDays() {
  int d = server.arg("d").toInt();
  if (!(d == 0 || d == 1 || d == 3 || d == 7)) { sendErr(400, "choose 0, 1, 3 or 7 days"); return; }
  G_AUTO_DAYS = (float)d;
  autoStartMs = millis();
  autoEnded = false;
  saveSettings();
  server.send(200, "application/json", "{\"ok\":true}");
}

// Per-device control. ON/OFF switches that device to MANUAL.
// Heater ON is refused unless temperature is valid, fresh and below maximum.
void handleDevice() {
  int id = server.arg("id").toInt();
  if (id < 0 || id >= DEV_COUNT) { sendErr(400, "invalid device"); return; }

  Device& d = devs[id];
  String mode  = server.arg("mode");
  String state = server.arg("state");

  if (state == "on" && id == DEV_HEATER) {
    if (!rTemp.valid) {
      sendErr(409, "heater locked: temperature is invalid or stale");
      return;
    }
    if (rTemp.value >= P_TMAX[activeProfile]) {
      sendErr(409, "heater locked: temperature is already at or above maximum");
      return;
    }
  }

  if (mode == "auto") {
    d.autoMode = true;
  } else if (mode == "manual") {
    d.autoMode = false;
    d.manualOn = d.on;
  }
  if (state == "on")  { d.manualOn = true;  d.autoMode = false; }
  if (state == "off") { d.manualOn = false; d.autoMode = false; }

  if (!d.autoMode) setOutput(id, d.manualOn);
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleGasBaseline() {
  float v;
  if (server.hasArg("v") && server.arg("v").length()) {
    v = server.arg("v").toFloat();
    if (v < 0.0f || v > 400.0f) { sendErr(400, "enter a value from 0 to 400"); return; }
  } else {
    if (!rGas.valid) { sendErr(409, "no gas reading yet"); return; }
    v = rGas.value;
  }
  G_GAS_BASE = v;
  saveSettings();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleGasSuggest() {
  if (gasHistCount < 12) { sendErr(409, "need about 1 minute of readings first"); return; }
  float sum = 0;
  for (uint8_t i = 0; i < gasHistCount; i++) sum += gasHist[i];
  float mean = sum / gasHistCount;
  float var = 0;
  for (uint8_t i = 0; i < gasHistCount; i++) var += (gasHist[i] - mean) * (gasHist[i] - mean);
  float sd = sqrt(var / gasHistCount);
  String j = "{\"ok\":true,\"suggest\":" + String(mean, 1) + ",\"sd\":" + String(sd, 1) +
             ",\"n\":" + String((int)gasHistCount) + "}";
  server.send(200, "application/json", j);
}

void handlePhCapture() {
  int p = server.arg("p").toInt();
  if (!adcUsable(CH_PH) || adcV[CH_PH] < 0.05f || adcV[CH_PH] > 3.25f) {
    sendErr(409, "no pH signal - check electrode and wait a moment");
    return;
  }
  if (p == 7)      G_PH_V7 = adcV[CH_PH];
  else if (p == 4) G_PH_V4 = adcV[CH_PH];
  else { sendErr(400, "use p=7 or p=4"); return; }
  saveSettings();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleTurbClear() {
  if (!turbSignalUsable()) { sendErr(409, "no turbidity signal"); return; }
  if (turbSensorV <= G_TURB_STDV + 0.05f) {
    sendErr(409, "clear water must read a higher voltage than the standard");
    return;
  }
  G_TURB_CLEAR = turbSensorV;
  saveSettings();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleTurbStd() {
  float ntu = server.arg("ntu").toFloat();
  if (ntu <= 0.0f || ntu > 4000.0f) { sendErr(400, "enter a valid NTU value"); return; }
  if (!turbSignalUsable()) { sendErr(409, "no turbidity signal"); return; }
  if (turbSensorV >= G_TURB_CLEAR - 0.05f) {
    sendErr(409, "standard must read a lower voltage than clear water");
    return;
  }
  G_TURB_STDV = turbSensorV;
  G_TURB_STDN = ntu;
  saveSettings();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleWifi() {
  int slot = server.arg("slot").toInt();
  if (slot < 0 || slot > 1) { sendErr(400, "invalid slot"); return; }
  String ssid = server.arg("ssid");
  String pass = server.arg("pass");
  ssid.trim();
  if (ssid.length() > 32) { sendErr(400, "network name is too long"); return; }
  if (ssid.length() && pass.length() < 8) { sendErr(400, "password must be at least 8 characters"); return; }

  wifiSsid[slot] = ssid;
  wifiPass[slot] = pass;
  saveWifiSlot((uint8_t)slot);

  wifiSlot = (uint8_t)slot;
  wifiTry = false;
  wifiLastTry = 0;
  WiFi.disconnect();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleTime() {
  uint32_t e = strtoul(server.arg("epoch").c_str(), nullptr, 10);
  if (!rtcOk || e < 1700000000UL) { sendErr(400, "invalid time or RTC not found"); return; }
  rtc.adjust(DateTime(e));
  server.send(200, "application/json", "{\"ok\":true}");
}

// Graph: last 24 hours (144 records of 10 min) from the RAM copy
void handleHistory() {
  uint16_t n = (logCount < RAM_POINTS) ? logCount : RAM_POINTS;
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "application/json", "");
  server.sendContent("[");

  char line[260];
  char a[16], b[16], c[16], d[16], e[16];
  for (uint16_t k = 0; k < n; k++) {
    uint16_t idx = (logHead + RAM_POINTS - n + k) % RAM_POINTS;
    const LogRec& r = logBuf[idx];
    jsonNum(a, sizeof a, r.temp);
    jsonNum(b, sizeof b, r.ph);
    jsonNum(c, sizeof c, r.turb);
    jsonNum(d, sizeof d, r.tds);
    jsonNum(e, sizeof e, r.gas);
    snprintf(line, sizeof line,
             "%s{\"t\":%lu,\"rtc\":%s,\"temp\":%s,\"ph\":%s,\"turb\":%s,\"tds\":%s,\"gas\":%s,\"alerts\":%u}",
             k ? "," : "", (unsigned long)r.ts, (r.flags & 1) ? "true" : "false",
             a, b, c, d, e, (unsigned)r.alerts);
    server.sendContent(line);
  }
  server.sendContent("]");
  server.sendContent("");
}

// CSV download: old file, then current file, from flash (at least 10 days)
void handleCsv() {
  server.sendHeader("Content-Disposition", "attachment; filename=aqua_log.csv");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");

  if (flashOk) {
    bool hasOld = LittleFS.exists(LOG_OLD);
    if (hasOld) sendFileLines(LOG_OLD, false);      // old file brings the header
    sendFileLines(LOG_FILE, hasOld);                // skip header if already sent
  } else {
    server.sendContent(LOG_HEADER);                 // fallback: RAM copy only
    char line[200];
    for (uint16_t k = 0; k < logCount; k++) {
      uint16_t idx = (logHead + RAM_POINTS - logCount + k) % RAM_POINTS;
      formatLogLine(logBuf[idx], line, sizeof line);
      server.sendContent(line);
    }
  }
  server.sendContent("");
}

void handleNotFound() {
  server.send(404, "text/plain", "Not found");
}

void setupRoutes() {
  server.on("/",                HTTP_GET,  handleRoot);
  server.on("/api/status",      HTTP_GET,  handleStatus);
  server.on("/api/settings",    HTTP_GET,  handleSettingsGet);
  server.on("/api/settings",    HTTP_POST, handleSettingsPost);
  server.on("/api/schedule",    HTTP_POST, handleSchedule);
  server.on("/api/history",     HTTP_GET,  handleHistory);
  server.on("/api/csv",         HTTP_GET,  handleCsv);
  server.on("/api/profile",     HTTP_POST, handleProfile);
  server.on("/api/mute",        HTTP_POST, handleMute);
  server.on("/api/mode",        HTTP_POST, handleMode);
  server.on("/api/autodays",    HTTP_POST, handleAutoDays);
  server.on("/api/device",      HTTP_POST, handleDevice);
  server.on("/api/gasbaseline", HTTP_POST, handleGasBaseline);
  server.on("/api/gassuggest",  HTTP_GET,  handleGasSuggest);
  server.on("/api/phcap",       HTTP_POST, handlePhCapture);
  server.on("/api/turbclear",   HTTP_POST, handleTurbClear);
  server.on("/api/turbstd",     HTTP_POST, handleTurbStd);
  server.on("/api/wifi",        HTTP_POST, handleWifi);
  server.on("/api/time",        HTTP_POST, handleTime);
  server.onNotFound(handleNotFound);
}

// =====================================================================
//  22. SERIAL MONITOR
// =====================================================================
void printSerialStatus() {
  char a[16];
  Serial.printf("--- up %lus | %s | profile %s ---\n",
                (unsigned long)(millis() / 1000),
                wifiStatusText().c_str(), PROFILE_NAME[activeProfile]);
  for (uint8_t i = 0; i < 5; i++) {
    int dec = (i == 1) ? 2 : 1;
    if (i == 3) dec = 0;
    fmtNum(a, sizeof a, SENS[i]->valid ? SENS[i]->value : NAN, dec);
    Serial.printf("  %-11s %-10s %s\n", SENS_NAMES[i], a, statusName(SENS[i]->status));
  }
  Serial.printf("  Heater:%s Air:%s Filter:%s Light:%s Alerts:%u\n",
                devs[0].on ? "ON" : "OFF", devs[1].on ? "ON" : "OFF",
                devs[2].on ? "ON" : "OFF", devs[3].on ? "ON" : "OFF",
                (unsigned)alertCount);
}

// =====================================================================
//  23. SETUP
// =====================================================================
void setup() {
  // SAFE STATE FIRST: relays OFF (Active-LOW -> HIGH), buzzer OFF
  for (uint8_t i = 0; i < DEV_COUNT; i++) {
    digitalWrite(devs[i].pin, HIGH);
    pinMode(devs[i].pin, OUTPUT);
    digitalWrite(devs[i].pin, HIGH);
  }
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_BUZZER, OUTPUT);

  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== Smart Aquaculture System starting ===");

  loadSettings();
  loadWifi();
  initFlashLog();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  oledOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR);
  if (oledOk) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("Smart Aquaculture");
    display.println("Starting...");
    display.display();
  } else {
    Serial.println("OLED not found at 0x3C");
  }

  initADS();
  initTemperature();

  rtcOk = rtc.begin();
  Serial.printf("DS3231: %s\n", rtcOk ? "OK" : "NOT FOUND");

  configTime(TZ_OFFSET_SEC, 0, NTP_SERVER_1, NTP_SERVER_2);

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  wifiStartMs = millis();
  autoStartMs = millis();
  wifiStartAttempt();

  setupRoutes();
  server.begin();

  lastLogMs = millis();
  Serial.println("Setup complete.");
}

// =====================================================================
//  24. MAIN LOOP (non-blocking)
//  Automation runs every second regardless of sensor state,
//  so the project keeps running on schedule even if sensors fail.
// =====================================================================
void loop() {
  server.handleClient();
  uint32_t now = millis();

  updateWiFi();
  updateADS();
  updateTemperature();

  if (now - lastSensorCalcMs >= 500) {
    lastSensorCalcMs = now;
    calcAnalogSensors();
    evaluateSensorStatus();
    evaluateAlerts();
  }

  if (now - lastGasHistMs >= 5000) {
    lastGasHistMs = now;
    pushGasHist();
  }

  if (now - lastRtcMs >= 1000) {
    lastRtcMs = now;
    syncRtcFromNtp();
    updateRTC();
    checkAutoExpiry();
    updateAutomation();
    updateLogging();
  }

  updateBuzzer();
  updateOLED();

  if (now - lastSerialMs >= 5000) {
    lastSerialMs = now;
    printSerialStatus();
  }
}

// =====================================================================
//  25. DASHBOARD (HTML / CSS / JavaScript, served from flash)
//  ON = green, OFF = red, AUTO = violet, MANUAL = amber
//  Sensors: Temp orange, pH violet, Turbidity gold, TDS sky blue, Gas teal
// =====================================================================
const char DASHBOARD_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Smart Aquaculture Dashboard</title>
<style>
:root{
  --bg1:#07182E; --bg2:#0C3560;
  --blobA:rgba(0,150,255,.45); --blobB:rgba(0,220,160,.22);
  --glass:rgba(255,255,255,.08); --glass2:rgba(255,255,255,.14);
  --gBorder:rgba(255,255,255,.22);
  --txt:#FFFFFF; --mut:#CFE0F2; --inp:rgba(7,24,46,.6); --line:rgba(255,255,255,.2);
  --btn:rgba(255,255,255,.12); --btnBorder:rgba(255,255,255,.30);
  --shadow:0 10px 34px rgba(0,0,0,.38);
  --ok:#3DF5A4;    --onOk:#04240F;
  --crit:#FF5C6C;  --onCrit:#FFFFFF;
  --warn:#FFC93C;  --onWarn:#2B1A00;
  --fault:#9AA8B8;
  --auto:#B794FF;  --onAuto:#1B0A3D;
  --man:#FFA94D;   --onMan:#2A1400;
  --acc:#56C8FF;
  --c0:#FF9F43; --c1:#C58BFF; --c2:#F2C14E; --c3:#4FD8FF; --c4:#5EF0D0;
}
body.light{
  --bg1:#EEF6FD; --bg2:#CFE6F8;
  --blobA:rgba(0,110,200,.22); --blobB:rgba(0,180,130,.16);
  --glass:rgba(255,255,255,.66); --glass2:rgba(255,255,255,.86);
  --gBorder:rgba(7,40,80,.16);
  --txt:#0A2140; --mut:#2F4E70; --inp:#FFFFFF; --line:rgba(7,40,80,.2);
  --btn:rgba(255,255,255,.92); --btnBorder:rgba(7,40,80,.28);
  --shadow:0 10px 30px rgba(7,40,80,.14);
  --ok:#0A7A44;    --onOk:#FFFFFF;
  --crit:#C4232F;  --onCrit:#FFFFFF;
  --warn:#A65F00;  --onWarn:#FFFFFF;
  --fault:#56657A;
  --auto:#6A36D6;  --onAuto:#FFFFFF;
  --man:#B8570A;   --onMan:#FFFFFF;
  --acc:#0662A8;
  --c0:#C2410C; --c1:#7C3AED; --c2:#8A5A00; --c3:#0369A1; --c4:#0F766E;
}
*{box-sizing:border-box}
html,body{min-height:100%}
body{
  margin:0;font-family:system-ui,Segoe UI,Arial,sans-serif;color:var(--txt);font-size:14px;
  background:
    radial-gradient(circle at 12% 8%, var(--blobA), transparent 38%),
    radial-gradient(circle at 88% 35%, var(--blobB), transparent 40%),
    radial-gradient(circle at 40% 100%, var(--blobA), transparent 45%),
    linear-gradient(160deg, var(--bg1), var(--bg2));
  background-attachment:fixed;
}
.glass{
  background:var(--glass);
  backdrop-filter:blur(16px) saturate(150%);
  -webkit-backdrop-filter:blur(16px) saturate(150%);
  border:1px solid var(--gBorder);
  box-shadow:var(--shadow);
  border-radius:16px;
}
header.top{
  display:flex;align-items:center;gap:10px;flex-wrap:wrap;
  padding:12px 16px;position:sticky;top:10px;z-index:10;margin:10px auto 0;width:min(1200px,calc(100% - 20px));
  border-radius:18px;
}
.brand{font-size:18px;font-weight:800;margin-right:auto;letter-spacing:.2px;
  background:linear-gradient(90deg,var(--acc),var(--ok));-webkit-background-clip:text;background-clip:text;color:transparent}
.pills{display:flex;gap:8px;flex-wrap:wrap;align-items:center}
.pill{
  font-size:12px;font-weight:700;padding:6px 11px;border-radius:14px;white-space:nowrap;color:var(--txt);
  background:var(--glass2);border:1px solid var(--gBorder);
}
.dot{display:inline-block;width:9px;height:9px;border-radius:50%;margin-right:6px;background:var(--fault);box-shadow:0 0 8px currentColor}
.dot.ok{background:var(--ok);color:var(--ok)} .dot.bad{background:var(--crit);color:var(--crit)}
.ham{font-size:20px;line-height:1;padding:7px 12px;color:var(--acc)}
main{max-width:1200px;margin:0 auto;padding:16px}
h2{font-size:20px;margin:6px 0 12px;font-weight:800;color:var(--txt)}
h3{font-size:12px;margin:14px 0 8px;color:var(--acc);font-weight:800;text-transform:uppercase;letter-spacing:.7px}
.panel{padding:16px;margin-bottom:14px}
.layout{display:grid;grid-template-columns:1fr;gap:14px}
@media(min-width:900px){.layout{grid-template-columns:1.2fr 1fr}}
.sensors{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:12px}
.card,.dev{padding:14px;border-left:5px solid var(--fault);background:var(--glass2)}
.nm{font-size:13px;font-weight:800;display:flex;justify-content:space-between;align-items:center;gap:6px;color:var(--sc,var(--acc))}
.nm .ico{width:10px;height:10px;border-radius:50%;background:var(--sc,var(--acc));box-shadow:0 0 8px var(--sc,var(--acc));display:inline-block;margin-right:6px}
.vl{font-size:30px;font-weight:800;margin:6px 0 2px;color:var(--txt)}
.vl small{font-size:13px;color:var(--sc,var(--mut));font-weight:700}
.tag{font-size:11px;font-weight:800;padding:3px 9px;border-radius:8px;letter-spacing:.3px}
.tag.ok{background:var(--ok);color:var(--onOk)}
.tag.warn{background:var(--warn);color:var(--onWarn)}
.tag.crit{background:var(--crit);color:var(--onCrit)}
.tag.fault{background:var(--fault);color:#fff}
.nt{font-size:12px;color:var(--mut);margin-top:4px;min-height:14px;font-weight:500}
.ok{border-left-color:var(--ok)!important}
.warn{border-left-color:var(--warn)!important}
.crit{border-left-color:var(--crit)!important}
.fault{border-left-color:var(--fault)!important}
.modebar{display:flex;border:1px solid var(--gBorder);border-radius:12px;overflow:hidden;margin-bottom:8px}
.modebar button{flex:1;border-radius:0;border:0}
.devgrid{display:grid;grid-template-columns:repeat(auto-fit,minmax(170px,1fr));gap:12px}
.dev .state{font-size:26px;font-weight:800;margin:6px 0}
.dev .state.on{color:var(--ok)}
.dev .state.off{color:var(--crit)}
.mbadge{font-size:11px;font-weight:800;padding:3px 8px;border-radius:8px;letter-spacing:.3px}
.mbadge.auto{background:var(--auto);color:var(--onAuto)}
.mbadge.man{background:var(--man);color:var(--onMan)}
.onoff{display:flex;gap:6px;margin-top:8px}
.onoff button{flex:1}
button,select,input{
  font:inherit;padding:9px 11px;border-radius:11px;border:1px solid var(--btnBorder);
  background:var(--btn);color:var(--txt);cursor:pointer;font-weight:700;
  backdrop-filter:blur(8px);-webkit-backdrop-filter:blur(8px);transition:transform .08s,background .2s,box-shadow .2s;
}
button:hover{transform:translateY(-1px)}
button:active{transform:translateY(0)}
button:disabled{opacity:.4;cursor:not-allowed;transform:none}
input,select{background:var(--inp);color:var(--txt);border:1px solid var(--line)}
input{width:100%}
input::placeholder{color:var(--mut);opacity:.85}
button.bon.active{background:var(--ok);color:var(--onOk);border-color:var(--ok);box-shadow:0 4px 16px rgba(61,245,164,.35)}
button.boff.active{background:var(--crit);color:var(--onCrit);border-color:var(--crit);box-shadow:0 4px 16px rgba(255,92,108,.35)}
button.mauto.active{background:var(--auto);color:var(--onAuto);border-color:var(--auto);box-shadow:0 4px 16px rgba(183,148,255,.35)}
button.mman.active{background:var(--man);color:var(--onMan);border-color:var(--man);box-shadow:0 4px 16px rgba(255,169,77,.35)}
button.bmute.on{background:var(--ok);color:var(--onOk);border-color:var(--ok)}
button.bmute.off{background:var(--crit);color:var(--onCrit);border-color:var(--crit)}
button.sm{padding:5px 10px;font-size:12px}
button.wide{width:100%}
ul{padding-left:18px;margin:4px 0}
li{margin:7px 0;font-size:13px;font-weight:600;color:var(--txt)}
li.lw{color:var(--warn)}
li.lc{color:var(--crit)}
li.lok{color:var(--ok)}
canvas{width:100%;height:120px;border-radius:14px;display:block;margin-bottom:12px;background:var(--glass);border:1px solid var(--gBorder);backdrop-filter:blur(10px)}
.foot{color:var(--mut);font-size:12px;margin-top:12px;font-weight:600}
.note2{font-size:12px;color:var(--mut);font-weight:500}
.lbl-acc{color:var(--acc);font-weight:800}
#msg{min-height:18px;font-size:13px;margin:8px 0;font-weight:800}
.okmsg{color:var(--ok)} .badmsg{color:var(--crit)}
#overlay{position:fixed;inset:0;background:rgba(0,0,0,.35);backdrop-filter:blur(3px);display:none;z-index:20}
#overlay.open{display:block}
#drawer{
  position:fixed;top:0;left:0;height:100%;width:min(390px,94%);overflow-y:auto;z-index:21;padding:18px;
  background:var(--glass2);backdrop-filter:blur(22px) saturate(160%);-webkit-backdrop-filter:blur(22px) saturate(160%);
  border-right:1px solid var(--gBorder);box-shadow:var(--shadow);
  transform:translateX(-105%);transition:transform .28s ease;border-radius:0 18px 18px 0;
}
body.light #drawer{background:rgba(255,255,255,.92)}
#drawer.open{transform:none}
.dhead{display:flex;justify-content:space-between;align-items:center;margin-bottom:6px}
.grp{display:grid;gap:8px;margin-bottom:6px}
.row{display:flex;gap:8px;flex-wrap:wrap}
.row button{flex:1}
.fld{display:grid;grid-template-columns:1fr 110px;gap:8px;align-items:center;font-size:13px;color:var(--txt);font-weight:700}
.wifirow{border:1px solid var(--gBorder);border-radius:14px;padding:12px;margin-bottom:10px;background:var(--glass)}
.sched{display:grid;grid-template-columns:1fr 1fr;gap:8px;align-items:center;font-size:13px;font-weight:700}
</style>
</head>
<body>

<header class="top glass">
  <button class="ham" onclick="toggleMenu(true)" aria-label="Menu">&#9776;</button>
  <div class="brand">Smart Aquaculture</div>
  <div class="pills">
    <span class="pill"><span id="linkDot" class="dot"></span><span id="link">Connecting</span></span>
    <span class="pill" id="wifi">Wi-Fi: --</span>
    <span class="pill" id="clock">--:--:--</span>
    <button class="sm" id="themeBtn" onclick="toggleTheme()">Light mode</button>
  </div>
</header>

<div id="overlay" onclick="toggleMenu(false)"></div>

<aside id="drawer">
  <div class="dhead"><b style="font-size:17px" class="lbl-acc">Settings</b><button class="sm" onclick="toggleMenu(false)">Close</button></div>

  <h3>Profile</h3>
  <div class="grp">
    <select id="profile" onchange="req('/api/profile?p='+this.value).then(loadSettings)">
      <option value="0">Aquarium</option>
      <option value="1">Fish Pond</option>
    </select>
    <div class="note2">The thresholds below apply to the selected profile.</div>
  </div>

  <h3>Automatic control duration</h3>
  <div class="grp">
    <select id="autoDays" onchange="req('/api/autodays?d='+this.value)">
      <option value="0">Unlimited</option>
      <option value="1">1 day</option>
      <option value="3">3 days</option>
      <option value="7">7 days</option>
    </select>
    <div class="note2">After this time, AUTO switches every device to MANUAL and keeps its current state.</div>
  </div>

  <h3>Schedules (24-hour clock)</h3>
  <div class="grp">
    <div class="sched">
      <span>Light ON from</span><input type="time" id="litS">
      <span>Light OFF at</span><input type="time" id="litE">
      <span>Air + filter from</span><input type="time" id="cycS">
      <span>Air + filter until</span><input type="time" id="cycE">
    </div>
    <div class="note2">Same start and end time means all day. Air pump runs for the Air ON minutes, then the filter runs for the Filter ON minutes, repeating. When the water is turbid, both run together until it clears. Turbidity sensor faults do not stop the schedule. Without a valid clock, the cycle runs on the device timer.</div>
    <button class="wide" onclick="saveSchedule()">Save schedules</button>
  </div>

  <h3>Gas baseline (index)</h3>
  <div class="grp">
    <div class="note2">Current baseline: <b id="gasBaseTxt">--</b> | Now: <b id="gasNow">--</b></div>
    <input id="gasIn" type="number" step="0.1" min="0" max="400" placeholder="Type a baseline, e.g. 100">
    <div class="row">
      <button onclick="setGasTyped()">Set typed value</button>
      <button onclick="if(confirm('Use the CURRENT reading as baseline? Do this in clean air.')) req('/api/gasbaseline').then(loadSettings)">Use current</button>
    </div>
    <div class="row"><button onclick="gasSuggest()">Suggest from last 5 min</button></div>
    <div class="note2" id="gSug"></div>
  </div>

  <h3>pH calibration</h3>
  <div class="grp">
    <div class="note2">Rinse the electrode, place it in the buffer, wait about 1 minute, then press the button.</div>
    <div class="row">
      <button onclick="req('/api/phcap?p=7').then(loadSettings)">Capture pH 7.00</button>
      <button onclick="req('/api/phcap?p=4').then(loadSettings)">Capture pH 4.00</button>
    </div>
  </div>

  <h3>Turbidity calibration</h3>
  <div class="grp">
    <div class="row">
      <button onclick="if(confirm('Use CURRENT reading as 0 NTU (clear water)?')) req('/api/turbclear').then(loadSettings)">Set 0 NTU</button>
      <button onclick="turbStd()">Set standard</button>
    </div>
  </div>

  <h3>Wi-Fi</h3>
  <div class="wifirow">
    <div class="note2"><b>Phone hotspot</b> (slot 1) - saved: <span id="ssid0">--</span></div>
    <input id="wsid0" placeholder="Hotspot name (SSID)" style="margin:6px 0">
    <input id="wpw0" type="password" placeholder="Password (min 8)" style="margin-bottom:6px">
    <button class="wide" onclick="saveWifi(0)">Save phone hotspot</button>
  </div>
  <div class="wifirow">
    <div class="note2"><b>Laptop hotspot</b> (slot 2) - saved: <span id="ssid1">--</span></div>
    <input id="wsid1" placeholder="Hotspot name (SSID)" style="margin:6px 0">
    <input id="wpw1" type="password" placeholder="Password (min 8)" style="margin-bottom:6px">
    <button class="wide" onclick="saveWifi(1)">Save laptop hotspot</button>
  </div>
  <div class="note2">If neither hotspot connects, the ESP32 starts its own hotspot: <b>AquaSmart-AP</b>, dashboard at 192.168.4.1. Phone and laptop hotspots should use 2.4 GHz.</div>

  <h3>Sensor and automation values</h3>
  <div class="note2" style="margin-bottom:6px">General</div>
  <div class="grp" id="gset"></div>
  <div class="note2" style="margin:10px 0 6px">Profile: <b id="pNameLbl">--</b></div>
  <div class="grp" id="pset"></div>
  <div class="row" style="margin-top:10px">
    <button style="flex:1" onclick="saveSettings()">Save values</button>
    <button onclick="loadSettings()">Reload</button>
  </div>

  <h3>Other</h3>
  <div class="grp">
    <button class="wide" id="buzzBtn" onclick="req('/api/mute?v='+(S&&S.muted?0:1))">Buzzer</button>
    <button class="wide" onclick="req('/api/time?epoch='+Math.floor(Date.now()/1000))">Sync RTC time from this device</button>
    <button class="wide" onclick="location.href='/api/csv'">Download CSV (10-minute records, about 10 days)</button>
  </div>
</aside>

<main>
  <div id="msg"></div>
  <div id="banner"></div>

  <div class="layout">
    <div>
      <h2>Live Sensors</h2>
      <div class="sensors" id="sensors"></div>

      <h2 style="margin-top:22px">Device Control</h2>
      <div class="panel glass">
        <div class="modebar">
          <button id="gAuto" class="mauto" onclick="req('/api/mode?m=auto')">AUTO</button>
          <button id="gMan" class="mman" onclick="req('/api/mode?m=manual')">MANUAL</button>
        </div>
        <div class="note2"><span id="modeTxt">--</span> | <span id="autoLeft">--</span></div>
        <div class="note2" style="margin-top:4px">ON and OFF always work. Pressing them switches that device to MANUAL. Heater ON needs a valid, fresh temperature below the maximum.</div>
      </div>
      <div class="devgrid" id="devices"></div>

      <h3 style="margin-top:18px">Recommendations</h3>
      <div class="panel glass"><ul id="recs"></ul></div>
    </div>

    <div>
      <h2>History (last 24 hours)</h2>
      <canvas id="cTemp"></canvas>
      <canvas id="cPh"></canvas>
      <canvas id="cTurb"></canvas>
      <canvas id="cTds"></canvas>
      <canvas id="cGas"></canvas>

      <h3 style="margin-top:14px">Alerts</h3>
      <div class="panel glass"><ul id="alerts"></ul></div>
    </div>
  </div>

  <div class="foot" id="foot"></div>
</main>

<script>
const $ = id => document.getElementById(id);
let S = null, SET = null;
const CLS = {OK:'ok', WARN:'warn', CRIT:'crit', FAULT:'fault'};
const SCOL = ['--c0','--c1','--c2','--c3','--c4'];
const CHARTS = [
  ['cTemp','temp','Temperature','C','--c0'],
  ['cPh','ph','pH','','--c1'],
  ['cTurb','turb','Turbidity','NTU','--c2'],
  ['cTds','tds','TDS','ppm','--c3'],
  ['cGas','gas','Gas index','','--c4']
];

/* ---------- theme and menu ---------- */
function applyTheme(){
  const light = localStorage.getItem('aqt') === 'light';
  document.body.classList.toggle('light', light);
  $('themeBtn').textContent = light ? 'Dark mode' : 'Light mode';
}
function toggleTheme(){
  const nowLight = document.body.classList.contains('light');
  localStorage.setItem('aqt', nowLight ? 'dark' : 'light');
  applyTheme();
  loadHistory();
}
function toggleMenu(open){
  $('drawer').classList.toggle('open', open);
  $('overlay').classList.toggle('open', open);
  if (open) loadSettings();
}

/* ---------- messages and requests ---------- */
function say(text, ok){
  const m = $('msg');
  m.textContent = text;
  m.className = ok ? 'okmsg' : 'badmsg';
  clearTimeout(say.t);
  say.t = setTimeout(() => { m.textContent = ''; }, 4000);
}

async function req(url, body){
  try{
    const opt = {method:'POST'};
    if (body) opt.body = new URLSearchParams(body);
    const r = await fetch(url, opt);
    const t = await r.text();
    let why = t;
    try { why = JSON.parse(t).reason || t; } catch(e) {}
    say(r.ok ? 'Saved' : ('Not saved: ' + why), r.ok);
    poll();
    return r.ok;
  }catch(e){
    say('Device not reachable', false);
    return false;
  }
}

/* ---------- status ---------- */
async function poll(){
  try{
    const r = await fetch('/api/status', {cache:'no-store'});
    S = await r.json();
    $('link').textContent = 'Device ONLINE';
    $('linkDot').className = 'dot ok';
    renderStatus();
  }catch(e){
    $('link').textContent = 'Device OFFLINE';
    $('linkDot').className = 'dot bad';
  }
}

function fmtLeft(sec){
  const d = Math.floor(sec / 86400), h = Math.floor((sec % 86400) / 3600), m = Math.floor((sec % 3600) / 60);
  return (d ? d + 'd ' : '') + h + 'h ' + m + 'm';
}

function renderStatus(){
  $('clock').textContent = S.timeValid ? S.time : 'Time not set';
  $('wifi').textContent  = 'Wi-Fi: ' + S.wifi;

  let banner = '';
  if (S.sensorsValid === 0) banner = '<div class="panel glass" style="border-color:var(--warn)"><b style="color:var(--warn)">All sensors offline.</b> <span class="note2">The project keeps running on schedule. Use the ON / OFF buttons for manual control.</span></div>';
  if (!S.tempOk) banner += '<div class="panel glass" style="border-color:var(--crit)"><b style="color:var(--crit)">Heater locked OFF.</b> <span class="note2">Temperature is invalid or stale. Heater will not run until a valid reading returns.</span></div>';
  $('banner').innerHTML = banner;

  $('sensors').innerHTML = S.sensors.map((s, i) => `
    <div class="card glass ${CLS[s.status] || 'fault'}" style="--sc:var(${SCOL[i]})">
      <div class="nm"><span><i class="ico"></i>${s.name}</span><span class="tag ${(CLS[s.status] || 'fault')}">${s.status}</span></div>
      <div class="vl">${s.value === null ? '--' : s.value}<small> ${s.unit}</small></div>
      <div class="nt">${s.note}</div>
      <div class="nt">${s.detail}</div>
    </div>`).join('');

  const nAuto = S.devices.filter(d => d.auto).length;
  $('gAuto').classList.toggle('active', nAuto === S.devices.length);
  $('gMan').classList.toggle('active', nAuto === 0);
  $('modeTxt').innerHTML = nAuto === S.devices.length
    ? '<b style="color:var(--auto)">All devices AUTO</b>'
    : (nAuto === 0 ? '<b style="color:var(--man)">All devices MANUAL</b>' : '<b>Mixed mode</b>');
  if (S.autoLeft > 0) $('autoLeft').textContent = 'Auto ends in ' + fmtLeft(S.autoLeft);
  else if (S.autoEnded) $('autoLeft').textContent = 'Auto period finished - now MANUAL';
  else $('autoLeft').textContent = 'No time limit';
  if (document.activeElement !== $('autoDays')) $('autoDays').value = S.autoDays;

  $('devices').innerHTML = S.devices.map((d, i) => {
    const heaterLocked = (i === 0) && !S.tempOk;
    return `
    <div class="dev glass ${d.on ? 'ok' : 'crit'}">
      <div class="nm">
        <b>${d.name}</b>
        <span class="mbadge ${d.auto ? 'auto' : 'man'}">${d.auto ? 'AUTO' : 'MANUAL'}</span>
      </div>
      <div class="state ${d.on ? 'on' : 'off'}">${d.on ? 'ON' : 'OFF'}</div>
      <div class="nt">${d.note}</div>
      <div class="onoff">
        <button class="bon ${d.on ? 'active' : ''}" ${heaterLocked ? 'disabled' : ''}
          onclick="req('/api/device?id=${i}&state=on')">ON</button>
        <button class="boff ${d.on ? '' : 'active'}" onclick="req('/api/device?id=${i}&state=off')">OFF</button>
      </div>
      <div class="row" style="margin-top:8px">
        <button class="sm mauto ${d.auto ? 'active' : ''}" onclick="req('/api/device?id=${i}&mode=auto')">Auto</button>
        <button class="sm mman ${d.auto ? '' : 'active'}" onclick="req('/api/device?id=${i}&mode=manual')">Manual</button>
      </div>
    </div>`;
  }).join('');

  $('alerts').innerHTML = S.alerts.length
    ? S.alerts.map(a => `<li class="${a.startsWith('CRIT') ? 'lc' : (a.startsWith('WARN') ? 'lw' : '')}">${a}</li>`).join('')
    : '<li class="lok">No active alerts</li>';
  $('recs').innerHTML = S.recs.length
    ? S.recs.map(a => `<li>${a}</li>`).join('')
    : '<li class="lok">Everything looks normal</li>';

  if (document.activeElement !== $('profile')) $('profile').value = S.profileId;
  $('buzzBtn').textContent = 'Buzzer: ' + (S.muted ? 'Disabled' : 'Enabled');
  $('buzzBtn').className = 'wide bmute ' + (S.muted ? 'off' : 'on');

  $('gasBaseTxt').textContent = S.gasBase;
  $('gasNow').textContent = S.sensors[4].value === null ? '--' : S.sensors[4].value;
  $('foot').textContent = 'IP ' + S.ip + ' | NTP ' + (S.ntp ? 'synced' : 'not yet') + ' | ' + S.profile + ' | Records every 10 min, saved to flash';
}

/* ---------- settings ---------- */
async function loadSettings(){
  try{
    const r = await fetch('/api/settings', {cache:'no-store'});
    SET = await r.json();
    buildSettings();
  }catch(e){ say('Cannot load settings', false); }
}

function field(p){
  return '<label class="fld"><span>' + p.l + '</span><input type="number" step="any" data-k="' + p.k +
         '" value="' + p.v + '" min="' + p.mn + '" max="' + p.mx + '"></label>';
}

function buildSettings(){
  $('gset').innerHTML = SET.g.map(field).join('');
  $('pset').innerHTML = SET.p.map(field).join('');
  if (S) $('pNameLbl').textContent = S.profile;
  $('ssid0').textContent = SET.wifi[0].ssid || 'not set';
  $('ssid1').textContent = SET.wifi[1].ssid || 'not set';
  $('autoDays').value = SET.autoDays;
  $('litS').value = SET.sched.lS;
  $('litE').value = SET.sched.lE;
  $('cycS').value = SET.sched.cS;
  $('cycE').value = SET.sched.cE;
}

async function saveSettings(){
  const body = {};
  document.querySelectorAll('#drawer input[data-k]').forEach(el => {
    if (el.value !== '') body[el.dataset.k] = el.value;
  });
  const ok = await req('/api/settings', body);
  if (ok) loadSettings();
}

function saveSchedule(){
  const body = {
    lS: $('litS').value, lE: $('litE').value,
    cS: $('cycS').value, cE: $('cycE').value
  };
  if (!body.lS || !body.lE || !body.cS || !body.cE) { say('Set all four times', false); return; }
  req('/api/schedule', body).then(loadSettings);
}

function setGasTyped(){
  const v = $('gasIn').value;
  if (v === '') { say('Type a baseline value (0 to 400)', false); return; }
  req('/api/gasbaseline?v=' + encodeURIComponent(v)).then(loadSettings);
}

async function gasSuggest(){
  try{
    const r = await fetch('/api/gassuggest', {cache:'no-store'});
    const j = await r.json();
    if (!r.ok || !j.ok) { $('gSug').textContent = j.reason || 'Not available yet'; return; }
    $('gSug').innerHTML = 'Suggested baseline: <b>' + j.suggest.toFixed(1) + '</b> (average of ' + j.n +
      ' readings, spread +/-' + j.sd.toFixed(1) + ') ' +
      '<button class="sm" onclick="req(\'/api/gasbaseline?v=' + j.suggest.toFixed(1) + '\').then(loadSettings)">Apply</button>';
  }catch(e){ say('Device not reachable', false); }
}

function saveWifi(slot){
  const ssid = $('wsid' + slot).value.trim();
  const pass = $('wpw' + slot).value;
  req('/api/wifi', {slot: String(slot), ssid: ssid, pass: pass}).then(ok => {
    if (ok) { $('wpw' + slot).value = ''; loadSettings(); }
  });
}

function turbStd(){
  const v = prompt('NTU value of your standard solution (for example 100):');
  if (v && Number(v) > 0) req('/api/turbstd?ntu=' + encodeURIComponent(v)).then(loadSettings);
}

/* ---------- charts (24 hours) ---------- */
function cv(name){ return getComputedStyle(document.body).getPropertyValue(name).trim(); }

function drawChart(id, key, title, unit, colVar, h){
  const c = $(id), x = c.getContext('2d');
  const dpr = window.devicePixelRatio || 1, W = c.clientWidth, H = c.clientHeight;
  const col = cv(colVar);
  c.width = W * dpr; c.height = H * dpr;
  x.setTransform(dpr, 0, 0, dpr, 0, 0);
  x.clearRect(0, 0, W, H);
  x.font = '700 12px system-ui';

  const pts = h.map((p, i) => ({i: i, v: p[key]})).filter(p => p.v !== null && p.v !== undefined);
  if (!pts.length) { x.fillStyle = cv('--mut'); x.fillText(title + ': no data yet', 10, 20); return; }

  let mn = Math.min(...pts.map(p => p.v)), mx = Math.max(...pts.map(p => p.v));
  if (mx - mn < 0.001) { mn -= 1; mx += 1; }
  const L = 42, R = 12, T = 26, B = 20, n = Math.max(h.length - 1, 1);
  const X = i => L + (W - L - R) * i / n;
  const Y = v => T + (H - T - B) * (1 - (v - mn) / (mx - mn));

  x.strokeStyle = cv('--line'); x.lineWidth = 1;
  x.beginPath(); x.moveTo(L, T); x.lineTo(L, H - B); x.lineTo(W - R, H - B); x.stroke();

  const grd = x.createLinearGradient(0, T, 0, H - B);
  grd.addColorStop(0, col);
  grd.addColorStop(1, 'rgba(0,0,0,0)');
  x.globalAlpha = 0.20;
  x.beginPath();
  pts.forEach((p, k) => { if (k) x.lineTo(X(p.i), Y(p.v)); else x.moveTo(X(p.i), Y(p.v)); });
  x.lineTo(X(pts[pts.length - 1].i), H - B); x.lineTo(X(pts[0].i), H - B); x.closePath();
  x.fillStyle = grd; x.fill();
  x.globalAlpha = 1;

  x.strokeStyle = col; x.lineWidth = 2.5; x.lineJoin = 'round'; x.beginPath();
  pts.forEach((p, k) => { if (k) x.lineTo(X(p.i), Y(p.v)); else x.moveTo(X(p.i), Y(p.v)); });
  x.stroke();

  const last = pts[pts.length - 1].v;
  x.fillStyle = col;
  x.fillText(title + ': ' + last.toFixed(2) + ' ' + unit, L, 17);
  x.fillStyle = cv('--mut');
  x.fillText(mx.toFixed(1), 4, T + 4);
  x.fillText(mn.toFixed(1), 4, H - B);
  const f = h[0], l = h[h.length - 1];
  const fmt = t => new Date(t * 1000).toLocaleTimeString([], {hour:'2-digit', minute:'2-digit'});
  if (f && l && f.rtc) { x.fillText(fmt(f.t), L, H - 4); x.fillText(fmt(l.t), W - R - 50, H - 4); }
}

async function loadHistory(){
  try{
    const r = await fetch('/api/history', {cache:'no-store'});
    const h = await r.json();
    CHARTS.forEach(c => drawChart(c[0], c[1], c[2], c[3], c[4], h));
  }catch(e){}
}

window.addEventListener('resize', loadHistory);

/* ---------- start ---------- */
applyTheme();
poll();
loadSettings();
loadHistory();
setInterval(poll, 1000);
setInterval(loadHistory, 60000);
</script>
</body>
</html>
)rawliteral";