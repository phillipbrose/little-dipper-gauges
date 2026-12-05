/*
  LittleDipperGauges.ino
  Lonely Binary ESP32-S3 Gold (N16R8)

  Board: ESP32S3 Dev Module
  PSRAM: OPI PSRAM
  Flash Size: 16MB (128Mb)
  Flash Mode: QIO 80MHz
  Partition Scheme: 16M Flash (3MB APP/9.9MB FATFS)  — this scheme already has OTA slots
  USB Mode: Hardware CDC and JTAG

  First load this file over UART. Later updates: Arduino IDE Network Port
  or SETTINGS → Firmware upload (.bin). Use the AP password you set in AP_PASS.

  Direct AP: the name in boatName, with the AP password you set in AP_PASS
  Open http://gauges  or  http://gauges.local  or  http://192.168.4.1
  OpenCPN: UDP 10110 NMEA 0183
  OTA: Arduino IDE network port gauges / the OTA password you set in OTA_PASS
       or SETTINGS firmware upload. Use partitions.csv in this folder.

  Philia graphics kept. Added: Faria match, diagnostics clear,
  temp/oil curve, fuel hold-last-good, AP-first (no deep-sleep kill).
*/

#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <WiFiUdp.h>
#include <Preferences.h>
#include <WiFiClientSecure.h>
#include "mbedtls/base64.h"
#include "FFat.h"
#include <ArduinoOTA.h>
#include <Update.h>

struct Sample {
  uint32_t epoch;
  uint16_t rpm, tempX10, oilX10;
  uint8_t fuelL, fuelR;
};
const int RING = 2400;
Sample ring[RING];
int ringHead = 0, ringCount = 0;


DNSServer dns;
WiFiUDP nmeaUdp;
Preferences prefs;
WebServer server(80);

const char* AP_PASS  = "CHANGE_ME";
const char* OTA_PASS = "CHANGE_ME";
String boatName = "LittleDipper";
bool showFuelAnalog = true, showFuelFill = true;
bool showTach = true, showTempG = true, showOilG = true, showBatt = true;
bool showLA = true, showRA = true, showLD = true, showRD = true;

String staSsid, staPass;
String smtpHost = "";
int smtpPort = 465;
String smtpUser, smtpPass, smtpFrom, emailTo, smsNum;
String smsCarrier = "";
bool sendEmailOn = false, sendSmsOn = false;
bool alEnTemp = true, alEnOil = true, alEnRpm = true, alEnFuel = true, alEnHours = true, alEnBox = false, alEnBatt = true;
bool latchedTemp=false, latchedOil=false, latchedRpm=false, latchedFuel=false, latchedOilH=false, latchedBox=false;
bool pendingMail = false;
char pendingSub[96] = "";
char pendingBody[220] = "";
String lastNotify = "none";
String lastAlertMsg = "none";
bool prevTrip = false;
float liveGph = 0, liveTteH = -1, lastGalSum = -1;
uint32_t lastGalMs = 0;
bool warmSeen = false, warmDone = false;
uint32_t warmStartMs = 0, warmSec = 0;
float warmStartF = 0, warmSlope = 0;
struct AlEvt { uint32_t ms; char kind[16]; uint16_t rpm, temp, oil; };
AlEvt alHist[12];
int alHistN = 0;
void pushAl(const char* k, float rpm, float tempF, float oilPsi) {
  AlEvt e;
  e.ms = millis();
  strncpy(e.kind, k, 15); e.kind[15] = 0;
  e.rpm = (uint16_t)constrain((int)rpm, 0, 20000);
  e.temp = (uint16_t)constrain((int)tempF, 0, 400);
  e.oil = (uint16_t)constrain((int)oilPsi, 0, 200);
  if (alHistN < 12) alHist[alHistN++] = e;
  else {
    for (int i = 1; i < 12; i++) alHist[i-1] = alHist[i];
    alHist[11] = e;
  }
}

String staState = "off";
String staWhy = "";
uint32_t staStartMs = 0;

const int PIN_TEMP  = 9;   // grey hat has no GPIO 4
const int PIN_OIL   = 5;
const int PIN_FUEL1 = 7;
const int PIN_FUEL2 = 10;
const int PIN_TACH  = 6;
const int PIN_BATT  = 8;
const int PIN_IGN   = 15;  // reserved ignition-on

const float DIVIDER_RATIO = 5.0f;
const float BATT_DIVIDER = 5.0f;
const float TEMP_V_LO = 0.40f, TEMP_V_HI = 2.80f, TEMP_F_LO = 100.0f, TEMP_F_HI = 250.0f;
const float OIL_V_LO  = 0.40f, OIL_V_HI  = 2.80f, OIL_PSI_LO = 0.0f,  OIL_PSI_HI = 80.0f;
const float FUEL_OFF_V = 0.20f;
const float CHIP_HOT_C = 75.0f, CHIP_SLEEP_SEC = 30.0f;
const float RUN_RPM = 500.0f, OIL_RUN_RPM = 800.0f;
const uint32_t LOG_MS = 8000;
const uint16_t NMEA_PORT = 10110;

float TACH_PPR = 4.0f;
float FUEL_L_V_E = 2.80f, FUEL_L_V_F = 0.63f;
float FUEL_R_V_E = 2.80f, FUEL_R_V_F = 0.63f;
float ALARM_TEMP_F = 205.0f, ALARM_OIL_LO = 15.0f, ALARM_OIL_HI = 75.0f;
float ALARM_RPM = 5200.0f, ALARM_FUEL = 15.0f, ALARM_BATT_LO = 11.80f;
float battScale = 1.0f;
float OIL_INTERVAL_H = 50.0f, hoursRunning = 0, hoursAtOil = 0;

volatile uint32_t tachPulses = 0, tachLastUs = 0;
float rpmSmoothed = 0, rpmRaw = 0;
int64_t epochOffsetMs = 0;
bool haveClock = false, ffatOk = false;
uint32_t lastLogMs = 0, lastHourMs = 0, lastNmeaMs = 0, lastSaveMs = 0;
float lastTempF = 100, lastOil = 0, lastF1 = 0, lastF2 = 0;

float tachRaw[8] = {0}, tachTrue[8] = {0};
int tachN = 0;
float fuelV[2][8] = {{0},{0}}, fuelG[2][8] = {{0},{0}};
int fuelN[2] = {0,0};
float fuelMarkV[2] = {-1,-1};
float fuelPV[2][8] = {{0},{0}}, fuelPP[2][8] = {{0},{0}};
int fuelPN[2] = {0,0};
float tempVpt[8] = {0}, tempFpt[8] = {0}; int tempN = 0;
float oilVpt[8] = {0}, oilPpt[8] = {0}; int oilN = 0;
float smVT = 0, smVO = 0, smVF1 = 0, smVF2 = 0, smVB = 0;
float holdF1 = -1, holdF2 = -1;
bool emaInit = false;
uint32_t staJoinAt = 0;
bool staTried = false;

void IRAM_ATTR tachISR() {
  uint32_t now = micros();
  if (now - tachLastUs > 400) { tachPulses++; tachLastUs = now; }
}

float readPinVolts(int pin) {
  uint32_t sum = 0;
  for (int i = 0; i < 24; i++) sum += analogReadMilliVolts(pin);
  return (sum / 24.0f) / 1000.0f;
}
float readSenderVolts(int pin) { return readPinVolts(pin) * DIVIDER_RATIO; }

float lerp(float v, float v0, float v1, float y0, float y1) {
  if (v1 == v0) return y0;
  float t = (v - v0) / (v1 - v0);
  if (t < 0) t = 0;
  if (t > 1) t = 1;
  return y0 + t * (y1 - y0);
}
float fuelPercent(float v, float vEmpty, float vFull) {
  if (v < FUEL_OFF_V) return 0;
  return lerp(v, vEmpty, vFull, 0, 100);
}

void addFuelPoint(int t, float v, float gal) {
  if (t < 0 || t > 1 || v < FUEL_OFF_V || v > 12) return;
  if (gal < 0) gal = 0;
  int hit = -1;
  for (int i = 0; i < fuelN[t]; i++) if (fabsf(fuelV[t][i] - v) < 0.05f) { hit = i; break; }
  if (hit >= 0) { fuelV[t][hit] = v; fuelG[t][hit] = gal; }
  else if (fuelN[t] < 8) { fuelV[t][fuelN[t]] = v; fuelG[t][fuelN[t]] = gal; fuelN[t]++; }
  else {
    int k = 0;
    for (int i = 1; i < 8; i++) if (fabsf(fuelV[t][i] - v) < fabsf(fuelV[t][k] - v)) k = i;
    fuelV[t][k] = v; fuelG[t][k] = gal;
  }
}

float fuelGallons(int t, float v) {
  if (v < FUEL_OFF_V) return 0;
  int n = fuelN[t];
  if (n <= 0) return -1;
  int idx[8];
  for (int i = 0; i < n; i++) idx[i] = i;
  for (int a = 0; a < n; a++)
    for (int b = a + 1; b < n; b++)
      if (fuelV[t][idx[b]] > fuelV[t][idx[a]]) { int tmp = idx[a]; idx[a] = idx[b]; idx[b] = tmp; }
  if (n == 1) return (fabsf(v - fuelV[t][idx[0]]) < 0.08f) ? fuelG[t][idx[0]] : -1;
  if (v >= fuelV[t][idx[0]]) return fuelG[t][idx[0]];
  if (v <= fuelV[t][idx[n-1]]) return fuelG[t][idx[n-1]];
  for (int i = 0; i < n - 1; i++) {
    float x0 = fuelV[t][idx[i]], x1 = fuelV[t][idx[i+1]];
    if (v <= x0 && v >= x1) return lerp(v, x0, x1, fuelG[t][idx[i]], fuelG[t][idx[i+1]]);
  }
  return fuelG[t][idx[n-1]];
}

float fuelPctFromCurve(float gal, int t, float fallbackPct) {
  if (gal < 0 || fuelN[t] < 2) return fallbackPct;
  float mx = 0;
  for (int i = 0; i < fuelN[t]; i++) if (fuelG[t][i] > mx) mx = fuelG[t][i];
  if (mx < 1) return fallbackPct;
  float p = 100.0f * gal / mx;
  if (p < 0) p = 0;
  if (p > 100) p = 100;
  return p;
}

void addCalPoint(float v, float y, float* xv, float* yv, int& n, float nearV) {
  if (v < 0.05f || v > 16) return;
  int hit = -1;
  for (int i = 0; i < n; i++) if (fabsf(xv[i] - v) < nearV) { hit = i; break; }
  if (hit >= 0) { xv[hit] = v; yv[hit] = y; }
  else if (n < 8) { xv[n] = v; yv[n] = y; n++; }
  else {
    int k = 0;
    for (int i = 1; i < 8; i++) if (fabsf(xv[i] - v) < fabsf(xv[k] - v)) k = i;
    xv[k] = v; yv[k] = y;
  }
}
float applyAnalogCurve(float v, const float* xv, const float* yv, int n, float v0, float v1, float y0, float y1) {
  if (n <= 0) return lerp(v, v0, v1, y0, y1);
  float x[8], y[8];
  for (int i = 0; i < n; i++) { x[i] = xv[i]; y[i] = yv[i]; }
  for (int i = 0; i < n; i++)
    for (int j = i + 1; j < n; j++)
      if (x[j] < x[i]) { float a = x[i]; x[i] = x[j]; x[j] = a; a = y[i]; y[i] = y[j]; y[j] = a; }
  if (n == 1) return y[0];
  if (v <= x[0]) return y[0];
  if (v >= x[n-1]) return y[n-1];
  for (int i = 0; i < n - 1; i++)
    if (v <= x[i+1]) return lerp(v, x[i], x[i+1], y[i], y[i+1]);
  return y[n-1];
}
float emaStep(float prev, float now, float a) { return prev + a * (now - prev); }

void sampleAnalog() {
  float vT = readSenderVolts(PIN_TEMP);
  float vO = readSenderVolts(PIN_OIL);
  float vF1 = readSenderVolts(PIN_FUEL1);
  float vF2 = readSenderVolts(PIN_FUEL2);
  float vB = readPinVolts(PIN_BATT) * BATT_DIVIDER;
  if (!emaInit) { smVT = vT; smVO = vO; smVF1 = vF1; smVF2 = vF2; smVB = vB; emaInit = true; }
  else {
    smVT = emaStep(smVT, vT, 0.08f);
    smVO = emaStep(smVO, vO, 0.06f);
    smVB = emaStep(smVB, vB, 0.12f);
    if (vF1 >= FUEL_OFF_V) smVF1 = emaStep(smVF1, vF1, 0.12f);
    if (vF2 >= FUEL_OFF_V) smVF2 = emaStep(smVF2, vF2, 0.12f);
  }
  if (vF1 >= FUEL_OFF_V) holdF1 = smVF1;
  if (vF2 >= FUEL_OFF_V) holdF2 = smVF2;
}

void addTachPoint(float raw, float laser) {
  if (raw < 80 || laser < 80) return;
  int hit = -1;
  for (int i = 0; i < tachN; i++) if (fabsf(tachRaw[i] - raw) < 90) { hit = i; break; }
  if (hit >= 0) { tachRaw[hit] = raw; tachTrue[hit] = laser; }
  else if (tachN < 8) { tachRaw[tachN] = raw; tachTrue[tachN] = laser; tachN++; }
  else {
    int n = 0; float best = 1e9;
    for (int i = 0; i < 8; i++) { float d = fabsf(tachRaw[i] - raw); if (d < best) { best = d; n = i; } }
    tachRaw[n] = raw; tachTrue[n] = laser;
  }
}

float applyTachCurve(float raw) {
  if (raw < 30) return 0;
  if (tachN <= 0) return raw;
  float x[8], y[8];
  int n = tachN;
  for (int i = 0; i < n; i++) { x[i] = tachRaw[i]; y[i] = tachTrue[i]; }
  for (int i = 0; i < n; i++)
    for (int j = i + 1; j < n; j++)
      if (x[j] < x[i]) { float a = x[i]; x[i] = x[j]; x[j] = a; a = y[i]; y[i] = y[j]; y[j] = a; }
  if (n == 1) return raw * (y[0] / (x[0] < 1 ? 1 : x[0]));
  if (raw <= x[0]) return y[0];
  if (raw >= x[n-1]) return y[n-1];
  for (int i = 0; i < n - 1; i++)
    if (raw <= x[i+1]) return lerp(raw, x[i], x[i+1], y[i], y[i+1]);
  return raw;
}

float readRpm() {
  static uint32_t lastMs = 0, lastCount = 0;
  uint32_t now = millis();
  uint32_t dt = now - lastMs;
  if (dt < 400) return rpmSmoothed;
  noInterrupts();
  uint32_t c = tachPulses;
  interrupts();
  uint32_t dc = c - lastCount;
  lastCount = c;
  lastMs = now;
  float inst = (dt > 0 && TACH_PPR > 0) ? (dc * 60000.0f / dt / TACH_PPR) : 0;
  rpmRaw = rpmRaw * 0.55f + inst * 0.45f;
  if (inst < 20 && rpmRaw < 40) rpmRaw = 0;
  rpmSmoothed = applyTachCurve(rpmRaw);
  return rpmSmoothed;
}

uint32_t nowEpoch() {
  if (!haveClock) return millis() / 1000;
  return (uint32_t)((epochOffsetMs + (int64_t)millis()) / 1000);
}

void savePrefs() {
  prefs.putFloat("lE", FUEL_L_V_E); prefs.putFloat("lF", FUEL_L_V_F);
  prefs.putFloat("rE", FUEL_R_V_E); prefs.putFloat("rF", FUEL_R_V_F);
  prefs.putFloat("aT", ALARM_TEMP_F); prefs.putFloat("aOL", ALARM_OIL_LO);
  prefs.putFloat("aOH", ALARM_OIL_HI); prefs.putFloat("aR", ALARM_RPM);
  prefs.putFloat("aF", ALARM_FUEL); prefs.putFloat("aBL", ALARM_BATT_LO); prefs.putFloat("bSc", battScale); prefs.putFloat("oilI", OIL_INTERVAL_H);
  prefs.putFloat("hrs", hoursRunning); prefs.putFloat("oilH", hoursAtOil);
  prefs.putFloat("ppr", TACH_PPR);
  prefs.putInt("tn", tachN);
  for (int i = 0; i < 8; i++) {
    char kr[6], kt[6];
    snprintf(kr, sizeof(kr), "tr%d", i);
    snprintf(kt, sizeof(kt), "tt%d", i);
    prefs.putFloat(kr, tachRaw[i]);
    prefs.putFloat(kt, tachTrue[i]);
  }
  prefs.putInt("fn0", fuelN[0]); prefs.putInt("fn1", fuelN[1]);
  for (int t = 0; t < 2; t++)
    for (int i = 0; i < 8; i++) {
      char kv[8], kg[8];
      snprintf(kv, sizeof(kv), "fv%d%d", t, i);
      snprintf(kg, sizeof(kg), "fg%d%d", t, i);
      prefs.putFloat(kv, fuelV[t][i]);
      prefs.putFloat(kg, fuelG[t][i]);
    }
  prefs.putString("name", boatName);
  prefs.putBool("showFA", showFuelAnalog);
  prefs.putBool("showFF", showFuelFill);
  prefs.putBool("sTc", showTach);
  prefs.putBool("sTp", showTempG);
  prefs.putBool("sOi", showOilG);
  prefs.putBool("sBt", showBatt);
  prefs.putBool("sLA", showLA);
  prefs.putBool("sRA", showRA);
  prefs.putBool("sLD", showLD);
  prefs.putBool("sRD", showRD);
  prefs.putString("staS", staSsid);
  prefs.putString("staP", staPass);
  prefs.putString("smH", smtpHost);
  prefs.putInt("smPo", smtpPort);
  prefs.putString("smU", smtpUser);
  prefs.putString("smPw", smtpPass);
  prefs.putString("smF", smtpFrom);
  prefs.putString("emTo", emailTo);
  prefs.putString("smsN", smsNum);
  prefs.putString("smsC", smsCarrier);
  prefs.putBool("enEm", sendEmailOn);
  prefs.putBool("enSm", sendSmsOn);
  prefs.putBool("aeT", alEnTemp);
  prefs.putBool("aeO", alEnOil);
  prefs.putBool("aeR", alEnRpm);
  prefs.putBool("aeF", alEnFuel);
  prefs.putBool("aeH", alEnHours);
  prefs.putBool("aeB", alEnBox);
  prefs.putBool("aeV", alEnBatt);
  prefs.putInt("tnT", tempN); prefs.putInt("tnO", oilN);
  prefs.putInt("fpn0", fuelPN[0]); prefs.putInt("fpn1", fuelPN[1]);
  for (int i = 0; i < 8; i++) {
    char k[10];
    snprintf(k, sizeof(k), "tv%d", i); prefs.putFloat(k, tempVpt[i]);
    snprintf(k, sizeof(k), "tf%d", i); prefs.putFloat(k, tempFpt[i]);
    snprintf(k, sizeof(k), "ov%d", i); prefs.putFloat(k, oilVpt[i]);
    snprintf(k, sizeof(k), "op%d", i); prefs.putFloat(k, oilPpt[i]);
  }
  for (int t = 0; t < 2; t++)
    for (int i = 0; i < 8; i++) {
      char k[10];
      snprintf(k, sizeof(k), "fpv%d%d", t, i); prefs.putFloat(k, fuelPV[t][i]);
      snprintf(k, sizeof(k), "fpp%d%d", t, i); prefs.putFloat(k, fuelPP[t][i]);
    }
}

void loadPrefs() {
  prefs.begin("dipper", false);
  FUEL_L_V_E = prefs.getFloat("lE", 2.80f); FUEL_L_V_F = prefs.getFloat("lF", 0.63f);
  FUEL_R_V_E = prefs.getFloat("rE", 2.80f); FUEL_R_V_F = prefs.getFloat("rF", 0.63f);
  ALARM_TEMP_F = prefs.getFloat("aT", 205); ALARM_OIL_LO = prefs.getFloat("aOL", 15);
  ALARM_OIL_HI = prefs.getFloat("aOH", 75); ALARM_RPM = prefs.getFloat("aR", 5200);
  ALARM_FUEL = prefs.getFloat("aF", 15); ALARM_BATT_LO = prefs.getFloat("aBL", 11.80f); battScale = prefs.getFloat("bSc", 1.0f); OIL_INTERVAL_H = prefs.getFloat("oilI", 50);
  if (battScale < 0.7f || battScale > 1.4f) battScale = 1.0f;
  hoursRunning = prefs.getFloat("hrs", 0); hoursAtOil = prefs.getFloat("oilH", 0);
  TACH_PPR = prefs.getFloat("ppr", 4.0f);
  if (TACH_PPR < 0.2f || TACH_PPR > 40) TACH_PPR = 4;
  tachN = prefs.getInt("tn", 0);
  if (tachN < 0) tachN = 0;
  if (tachN > 8) tachN = 8;
  for (int i = 0; i < 8; i++) {
    char kr[6], kt[6];
    snprintf(kr, sizeof(kr), "tr%d", i);
    snprintf(kt, sizeof(kt), "tt%d", i);
    tachRaw[i] = prefs.getFloat(kr, 0);
    tachTrue[i] = prefs.getFloat(kt, 0);
  }
  fuelN[0] = prefs.getInt("fn0", 0); fuelN[1] = prefs.getInt("fn1", 0);
  if (fuelN[0] < 0 || fuelN[0] > 8) fuelN[0] = 0;
  if (fuelN[1] < 0 || fuelN[1] > 8) fuelN[1] = 0;
  for (int t = 0; t < 2; t++)
    for (int i = 0; i < 8; i++) {
      char kv[8], kg[8];
      snprintf(kv, sizeof(kv), "fv%d%d", t, i);
      snprintf(kg, sizeof(kg), "fg%d%d", t, i);
      fuelV[t][i] = prefs.getFloat(kv, 0);
      fuelG[t][i] = prefs.getFloat(kg, 0);
    }
  boatName = prefs.getString("name", "LittleDipper");
  if (boatName.length() < 1 || boatName.length() > 32) boatName = "LittleDipper";
  showFuelAnalog = prefs.getBool("showFA", true);
  showFuelFill = prefs.getBool("showFF", true);
  showTach = prefs.getBool("sTc", true);
  showTempG = prefs.getBool("sTp", true);
  showOilG = prefs.getBool("sOi", true);
  showBatt = prefs.getBool("sBt", true);
  showLA = prefs.getBool("sLA", showFuelAnalog);
  showRA = prefs.getBool("sRA", showFuelAnalog);
  showLD = prefs.getBool("sLD", showFuelFill);
  showRD = prefs.getBool("sRD", showFuelFill);
  showFuelAnalog = showLA || showRA;
  showFuelFill = showLD || showRD;
  staSsid = prefs.getString("staS", "");
  staPass = prefs.getString("staP", "");
  smtpHost = prefs.getString("smH", "");
  smtpPort = prefs.getInt("smPo", 465);
  smtpUser = prefs.getString("smU", "");
  smtpPass = prefs.getString("smPw", "");
  smtpFrom = prefs.getString("smF", "");
  emailTo = prefs.getString("emTo", "");
  smsNum = prefs.getString("smsN", "");
  smsCarrier = prefs.getString("smsC", "");
  sendEmailOn = prefs.getBool("enEm", false);
  sendSmsOn = prefs.getBool("enSm", false);
  alEnTemp = prefs.getBool("aeT", true);
  alEnOil = prefs.getBool("aeO", true);
  alEnRpm = prefs.getBool("aeR", true);
  alEnFuel = prefs.getBool("aeF", true);
  alEnHours = prefs.getBool("aeH", true);
  alEnBox = prefs.getBool("aeB", false);
  alEnBatt = prefs.getBool("aeV", true);
  tempN = prefs.getInt("tnT", 0); oilN = prefs.getInt("tnO", 0);
  if (tempN < 0 || tempN > 8) tempN = 0;
  if (oilN < 0 || oilN > 8) oilN = 0;
  fuelPN[0] = prefs.getInt("fpn0", 0); fuelPN[1] = prefs.getInt("fpn1", 0);
  if (fuelPN[0] < 0 || fuelPN[0] > 8) fuelPN[0] = 0;
  if (fuelPN[1] < 0 || fuelPN[1] > 8) fuelPN[1] = 0;
  for (int i = 0; i < 8; i++) {
    char k[10];
    snprintf(k, sizeof(k), "tv%d", i); tempVpt[i] = prefs.getFloat(k, 0);
    snprintf(k, sizeof(k), "tf%d", i); tempFpt[i] = prefs.getFloat(k, 0);
    snprintf(k, sizeof(k), "ov%d", i); oilVpt[i] = prefs.getFloat(k, 0);
    snprintf(k, sizeof(k), "op%d", i); oilPpt[i] = prefs.getFloat(k, 0);
  }
  for (int t = 0; t < 2; t++)
    for (int i = 0; i < 8; i++) {
      char k[10];
      snprintf(k, sizeof(k), "fpv%d%d", t, i); fuelPV[t][i] = prefs.getFloat(k, 0);
      snprintf(k, sizeof(k), "fpp%d%d", t, i); fuelPP[t][i] = prefs.getFloat(k, 0);
    }
}

static void ringPush(const Sample& s) {
  ring[ringHead] = s;
  ringHead = (ringHead + 1) % RING;
  if (ringCount < RING) ringCount++;
}
static void persistSample(const Sample& s) {
  if (!ffatOk) return;
  File f = FFat.open("/runlog.bin", FILE_APPEND);
  if (!f) return;
  if (f.size() > 400000) { f.close(); FFat.remove("/runlog.bin"); f = FFat.open("/runlog.bin", FILE_APPEND); if (!f) return; }
  f.write((uint8_t*)&s, sizeof(s));
  f.close();
}
static void loadLog() {
  if (!ffatOk) return;
  File f = FFat.open("/runlog.bin", FILE_READ);
  if (!f) return;
  Sample s;
  while (f.available() >= (int)sizeof(s)) {
    if (f.read((uint8_t*)&s, sizeof(s)) != sizeof(s)) break;
    ringPush(s);
  }
  f.close();
}
static void maybeLog(float rpm, float tempF, float oilPsi, float fuel1, float fuel2) {
  uint32_t now = millis();
  if (rpm >= RUN_RPM) {
    if (lastHourMs == 0) lastHourMs = now;
    hoursRunning += (now - lastHourMs) / 3600000.0f;
    lastHourMs = now;
    if (now - lastSaveMs > 60000) { lastSaveMs = now; savePrefs(); }
  } else lastHourMs = now;
  if (rpm < RUN_RPM || now - lastLogMs < LOG_MS) return;
  lastLogMs = now;
  Sample s;
  s.epoch = nowEpoch();
  s.rpm = (uint16_t)constrain((int)rpm, 0, 20000);
  s.tempX10 = (uint16_t)constrain((int)(tempF * 10), 0, 4000);
  s.oilX10 = (uint16_t)constrain((int)(oilPsi * 10), 0, 2000);
  s.fuelL = (uint8_t)constrain((int)fuel1, 0, 100);
  s.fuelR = (uint8_t)constrain((int)fuel2, 0, 100);
  ringPush(s);
  persistSample(s);
}

uint8_t nmeaXor(const char* s) {
  uint8_t c = 0;
  if (*s == '$') s++;
  while (*s && *s != '*') c ^= (uint8_t)*s++;
  return c;
}
void sendUdp(const char* line) {
  nmeaUdp.beginPacket(IPAddress(255,255,255,255), NMEA_PORT);
  nmeaUdp.print(line);
  nmeaUdp.endPacket();
  nmeaUdp.beginPacket(IPAddress(192,168,4,255), NMEA_PORT);
  nmeaUdp.print(line);
  nmeaUdp.endPacket();
}
void sendNmea() {
  if (millis() - lastNmeaMs < 1000) return;
  lastNmeaMs = millis();
  char body[96], line[112];
  snprintf(body, sizeof(body), "$IIRPM,E,1,%.0f,,A", rpmSmoothed);
  snprintf(line, sizeof(line), "%s*%02X\r\n", body, nmeaXor(body));
  sendUdp(line);
  snprintf(body, sizeof(body), "$IIXDR,C,%.1f,F,ENGTEMP,P,%.1f,P,ENGOIL", lastTempF, lastOil);
  snprintf(line, sizeof(line), "%s*%02X\r\n", body, nmeaXor(body));
  sendUdp(line);
}

const char PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<title>Little Dipper</title>
<style>
*{box-sizing:border-box}
html,body{margin:0;background:#1a1a1a;font-family:"Times New Roman",Times,serif;
--bez0:#f2f2f2;--bez1:#bdbdbd;--bez2:#7a7a7a;--face0:#f7f7f7;--face1:#d8d8d8;--face-stroke:#bbb;--inner:#ececec;--tick:#222;--g-ink:#222;--ndl:#111;--ndl-stroke:#000;--hub:#2a2a2a}
body.night{--bez0:#3a3a3a;--bez1:#222;--bez2:#0a0a0a;--face0:#2a2a2a;--face1:#141414;--face-stroke:#444;--inner:#1a1a1a;--tick:#eee;--g-ink:#fff;--ndl:#fff;--ndl-stroke:#ccc;--hub:#888}
:root{--bez0:#f2f2f2;--bez1:#bdbdbd;--bez2:#7a7a7a;--face0:#f7f7f7;--face1:#d8d8d8;--inner:#ececec;--tick:#222;--label:#222;--unit:#111;--sub:#333;--needle:#111;--hub:#2a2a2a;--hub2:#111;--ring:#bbb}
body.night .tick{stroke:#fff}body.night .glab{fill:#fff}
body.night{--bez0:#3a3a3a;--bez1:#1c1c1c;--bez2:#0a0a0a;--face0:#2a2a2a;--face1:#121212;--inner:#1a1a1a;--tick:#f2f2f2;--label:#ffffff;--unit:#ffffff;--sub:#eeeeee;--needle:#ffffff;--hub:#d8d8d8;--hub2:#fff;--ring:#555}
.wrap{max-width:430px;margin:0 auto;padding:12px 12px 64px}
.panel{background:#2a241c;border-radius:8px;border:1px solid #5a4c3a;padding:14px 12px 10px}
.title{text-align:center;letter-spacing:.28em;font-size:13px;color:#fff;margin:2px 0 8px}
.alarms{display:grid;grid-template-columns:repeat(auto-fit,minmax(48px,1fr));gap:6px;margin:0 0 10px}
.al.hide{display:none}
.al{display:flex;flex-direction:column;align-items:center;gap:4px}
.al span{font-family:system-ui,sans-serif;font-size:11px;letter-spacing:.06em;color:#fff}
.lamp{width:20px;height:20px;border-radius:50%;background:radial-gradient(circle at 35% 30%,#d8d8d8,#8a8a8a 55%,#5a5a5a)}
.lamp.on{background:radial-gradient(circle at 35% 30%,#ff8a8a,#d02020 55%,#7a0000);box-shadow:0 0 8px #ff2a2a}
.nav,.sub{display:flex;flex-wrap:wrap;gap:6px;justify-content:center;margin:0 0 10px}
.nav button,.sub button,.btn{font-family:system-ui,sans-serif;font-size:12px;padding:6px 10px;border-radius:16px;border:1px solid #5a4c3a;background:#1c1814;color:#fff;cursor:pointer}
.nav button.on,.sub button.on{background:#cfc3ad;color:#111;border-color:#cfc3ad}
.tach-box,.cell,.card{background:#2a241c;border:1px solid #5a4c3a;border-radius:4px}
.tach-box{padding:8px 8px 4px}
.row{display:grid;grid-template-columns:1fr 52px 1fr;gap:8px;margin-top:8px}
.cell{padding:6px}
.mid{display:flex;flex-direction:column;align-items:center;justify-content:center;gap:14px}
.g{position:relative;width:100%;aspect-ratio:1}
.g svg{width:100%;height:100%;display:block;shape-rendering:geometricPrecision}
.needle{transform-origin:100px 100px;transition:transform .25s linear}
.readout{text-align:center;font-size:14px;color:#fff;margin-top:2px}
.foot{text-align:center;font-size:13px;color:#fff;margin-top:8px;font-family:system-ui,sans-serif}
.page-gas .tach-box,.page-gas #row-mid,.page-gas .fuel-row .mid,.page-gas .mid,
.page-oil .tach-box,.page-oil .fuel-row,.page-oil #cell-temp,.page-oil .mid,
.page-temp .tach-box,.page-temp .fuel-row,.page-temp #cell-oil,.page-temp .mid,
.page-tach #row-mid,.page-tach .fuel-row,.page-volt #row-mid,.page-volt .fuel-row,.page-volt .tach-box{display:none}
.page-gas #batt-box,.page-oil #batt-box,.page-temp #batt-box,.page-tach #batt-box{display:none}
.page-gas .fuel-row{grid-template-columns:1fr 1fr}
.fuel-cap{text-align:center;font-size:15px;letter-spacing:.18em;color:#fff;margin:10px 0 2px;font-family:"Times New Roman",Times,serif;font-weight:bold}
.tach-box.hide,#row-mid.hide{display:none !important}
 .cell.hide{display:none !important}
.row.one{grid-template-columns:1fr !important}
.row.one .mid{display:none}
.fuel-row.hide,.fuel-cap.hide{display:none !important}
.page-oil .fuel-cap,.page-temp .fuel-cap,.page-tach .fuel-cap,.page-volt .fuel-cap{display:none}
.page-oil #row-mid,.page-temp #row-mid{grid-template-columns:1fr}
.page-oil #cell-oil,.page-temp #cell-temp{max-width:320px;margin:0 auto;width:100%}
.page-tach .tach-box,.page-volt #batt-box{max-width:360px;margin:0 auto;display:block}
.cal{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:8px}
.hint{font-family:system-ui,sans-serif;font-size:14px;color:#fff;text-align:center;margin-top:6px}
#gauges.on,#diag.on,#set.on{display:block}
#gauges,#diag,#set{display:none}
.card{padding:8px;margin-top:8px}
.card h3{margin:0 0 6px;text-align:center;font-size:14px;letter-spacing:.12em;color:#fff;font-weight:normal}
.card p{margin:0 0 6px;font-family:system-ui,sans-serif;font-size:14px;color:#fff;text-align:center}
canvas{width:100%;height:180px;background:#1c1814;border-radius:4px;display:block}
.note{font-family:system-ui,sans-serif;font-size:14px;color:#fff;text-align:center;margin-top:6px}
#diag .note,#temp-live,#oil-live,#tach-live{
  font-size:15px;color:#fff;background:#2a241c;padding:8px 6px;border-radius:4px;margin-top:6px;text-align:center;
}
.livev{font-family:system-ui,sans-serif;font-size:15px;color:#ffffff;background:#1c1814;padding:8px 10px;text-align:center;margin:8px 0 0}
#gauges .card,#gauges .tach-box,#gauges .cell,#diag .card{
  background:#2a241c;border-color:#5a4c3a;
}
#gauges .title,#gauges .al span,#gauges .readout,#gauges .foot,#gauges .note,#gauges .hint,#gauges .fuel-cap,#gauges .card h3,#gauges .card p,
#diag .card h3,#diag .card p,#diag .note,#diag .hint,#diag .livev,#foot{
  color:#fff;font-size:15px;
}
.panel{background:#2a241c;border-color:#5a4c3a}
.title,.al span,.foot{color:#fff}
#set .card{background:#2a241c;border-color:#5a4c3a}
#set .card h3{color:#e8dcc8}
#set .card p,#set .note,#set label.rowl,#set #sta-live,#set #sta-scan,#set #mail-stat,#set #tach-pts,#set #temp-pts,#set #oil-pts,#set #maint-txt,#set #temp-live,#set #oil-live,#set #tach-live{color:#fff;font-size:15px}
#set label.rowl input,#set select{background:#111;color:#fff;border-color:#5a4c3a}
label.rowl{display:flex;justify-content:space-between;align-items:center;font-family:system-ui,sans-serif;font-size:12px;margin:6px 0;color:#4a3f2e}
label.rowl input{width:88px;padding:4px;border:1px solid #c9bda6;border-radius:4px;background:#f7f3ea}
.tabs-fixed{position:fixed;left:0;right:0;bottom:0;display:flex;background:#2a2a2a;z-index:20}
.tabs-fixed button{flex:1;padding:12px 6px;border:0;background:#2a2a2a;color:#cfc3ad;font-family:system-ui,sans-serif;font-size:12px;letter-spacing:.06em}
.tabs-fixed button.on{background:#4a4034;color:#f7f3ea}
body.night{background:#000}
body.night .g svg{filter:brightness(.82)}
body.night .panel{background:#141414;border-color:#333}
body.night .title,.al span,.card h3,.note,.hint,.foot,body.night label.rowl{color:#9a8a70}
body.night .tach-box,.cell,.card,canvas{background:#1c1c1c;border-color:#333}
body.night .nav button,.sub button,.btn{background:#222;color:#ddd;border-color:#444}
body.night .nav button.on,.sub button.on{background:#cfc3ad;color:#111}
body.night .readout,.fuel-cap{color:#fff}
body.night .fuel-cap{color:#fff}
body.night .g .gbez{fill:#2a2a2a}
body.night .g .gface{fill:#161616;stroke:#444}
body.night .g .ginner{fill:#0e0e0e}
body.night .g .tick{stroke:#fff}
body.night .g .glab{fill:#fff}
body.night .g .gunit,body.night .g .gsub{fill:#fff}
body.night .g .needle polygon{fill:#fff;stroke:#ddd}
body.night .g .ghub{fill:#ccc}
body.night .g .ghub2{fill:#fff}
body.night .g .brand{fill:#8a7348}
.title,.al span,.readout,.foot,.fuel-cap,.hint,.note,.card h3,.card p,#sess-txt,.livev{color:#ffffff}
.panel{background:#2a2520;border-color:#4a4034}
.tach-box,.cell,.card{background:#2a2520;border-color:#4a4034}
</style></head>
<body>
<div class="wrap"><div class="panel">
  <div class="title" id="brand-title">LITTLE DIPPER</div>
  <div class="alarms">
    <div class="al" id="al-temp"><div class="lamp" id="a-temp"></div><span>TEMP</span></div>
    <div class="al" id="al-oil"><div class="lamp" id="a-oil"></div><span>OIL</span></div>
    <div class="al" id="al-rpm"><div class="lamp" id="a-rpm"></div><span>TACH</span></div>
    <div class="al" id="al-fl"><div class="lamp" id="a-fl"></div><span>LEFT</span></div>
    <div class="al" id="al-fr"><div class="lamp" id="a-fr"></div><span>RIGHT</span></div>
    <div class="al hide" id="al-hrs"><div class="lamp" id="a-hrs"></div><span>HOURS</span></div>
    <div class="al hide" id="al-box"><div class="lamp" id="a-box"></div><span>BOX</span></div>
    <div class="al hide" id="al-batt"><div class="lamp" id="a-batt"></div><span>VOLTS</span></div>
  </div>
  <div id="gauges" class="on">
    <div class="nav">
      <button data-page="all" class="on">All gauges</button>
      <button data-page="gas">Gas gauges</button>
      <button data-page="oil">Oil pressure</button>
      <button data-page="temp">Engine temperature</button>
      <button data-page="tach">Tachometer</button>
      <button data-page="volt">Volts</button>
    </div>
    <div id="stage" class="page-all">
      <div class="tach-box"><div class="g" id="g-rpm"></div><div class="readout" id="t-rpm">0 rpm</div></div>
      <div class="row" id="row-mid">
        <div class="cell" id="cell-temp"><div class="g" id="g-temp"></div><div class="readout" id="t-temp">— F</div></div>
        <div class="mid"><div class="lamp" id="l1"></div></div>
        <div class="cell" id="cell-oil"><div class="g" id="g-oil"></div><div class="readout" id="t-oil">— psi</div></div>
      </div>
      <div class="fuel-cap" id="cap-analog">ANALOG GAS</div>
      <div class="row fuel-row" id="row-fuel-a">
        <div class="cell" id="cell-f1a"><div class="g" id="g-f1a"></div><div class="readout" id="t-f1a">— %</div></div>
        <div class="mid"><div class="lamp" id="l2a"></div></div>
        <div class="cell" id="cell-f2a"><div class="g" id="g-f2a"></div><div class="readout" id="t-f2a">— %</div></div>
      </div>
      <div class="fuel-cap" id="cap-fill">DIGITAL GAS</div>
      <div class="row fuel-row" id="row-fuel-f">
        <div class="cell" id="cell-f1f"><div class="g" id="g-f1f"></div><div class="readout" id="t-f1f">— %</div></div>
        <div class="mid"><div class="lamp" id="l2f"></div></div>
        <div class="cell" id="cell-f2f"><div class="g" id="g-f2f"></div><div class="readout" id="t-f2f">— %</div></div>
      </div>
      <div class="tach-box" id="batt-box"><div class="g" id="g-batt"></div><div class="readout" id="t-batt">— V</div></div>
    </div>
  </div>
  <div id="diag">
    <div class="sub">
      <button data-d="fuelrpm" class="on">Fuel vs RPM</button>
      <button data-d="tempt">Temp / time</button>
      <button data-d="oilt">Oil / time</button>
      <button data-d="temprpm">Temp vs RPM</button>
      <button data-d="oilrpm">Oil vs RPM</button>
      <button data-d="env">Oil envelope</button>
      <button data-d="gph">Fuel use</button>
      <button data-d="split">Fuel split</button>
      <button data-d="warm">Warm-up</button>
      <button data-d="hist">History</button>
      <button data-d="batt">Battery</button>
      <button data-d="sess">Session</button>
    </div>
    <div class="card" id="d-fuelrpm"><h3>FUEL vs TACH</h3><canvas id="c-fuelrpm" width="400" height="180"></canvas>
      <p class="livev" id="dv-fuel">Left — V · Right — V</p></div>
    <div class="card" id="d-tempt" style="display:none"><h3>TEMP / TIME</h3><canvas id="c-tempt" width="400" height="180"></canvas>
      <p class="livev" id="dv-temp">Temp — V</p></div>
    <div class="card" id="d-oilt" style="display:none"><h3>OIL / TIME</h3><canvas id="c-oilt" width="400" height="180"></canvas>
      <p class="livev" id="dv-oil">Oil — V</p></div>
    <div class="card" id="d-temprpm" style="display:none"><h3>TEMP vs RPM</h3><canvas id="c-temprpm" width="400" height="180"></canvas>
      <p class="livev" id="dv-temprpm">Temp — V</p></div>
    <div class="card" id="d-oilrpm" style="display:none"><h3>OIL vs RPM</h3><canvas id="c-oilrpm" width="400" height="180"></canvas>
      <p class="livev" id="dv-oilrpm">Oil — V</p>
      <p class="note">Red dashed line is a minimum oil band that rises with RPM. Points under it are low for that speed.</p></div>
    <div class="card" id="d-env" style="display:none"><h3>OIL vs RPM ENVELOPE</h3>
      <canvas id="c-env" width="400" height="180"></canvas>
      <p class="livev" id="dv-env">Oil — psi at — rpm</p>
      <p class="note">Green line is the lowest oil this log has seen in each RPM band.</p></div>
    <div class="card" id="d-gph" style="display:none"><h3>FUEL USE</h3>
      <p class="livev" id="dv-gph">GPH — · time to empty —</p>
      <p class="note" id="gph-txt">Needs the empty/fill gallons model and a run over 500 rpm. Uses digital-tank gallons.</p></div>
    <div class="card" id="d-split" style="display:none"><h3>LEFT vs RIGHT FUEL</h3><canvas id="c-split" width="400" height="180"></canvas>
      <p class="livev" id="dv-split">Split —</p>
      <p class="note">A dead sender or a tank going dry shows up as a growing split.</p></div>
    <div class="card" id="d-warm" style="display:none"><h3>WARM-UP</h3>
      <p class="livev" id="dv-warm">Warm-up —</p>
      <p class="note">From the first logged run above 500 rpm until 160 F, or the end of that run.</p></div>
    <div class="card" id="d-hist" style="display:none"><h3>ALARM HISTORY</h3>
      <p class="livev" id="dv-alarms">No trips this power cycle.</p>
      <p class="note">Last 12 trips this boot. Temp, oil, tach, fuel, hours, box.</p></div>
    <div class="card" id="d-batt" style="display:none"><h3>BATTERY</h3>
      <p class="livev" id="dv-batt">House — V</p>
      <p class="note">GPIO 8 through a 5:1 divider. Same module style as the senders. Low-volt lamp uses the Settings setpoint.</p></div>
    <div class="card" id="d-sess" style="display:none"><h3>SESSION</h3><p class="livev" id="dv-sess">volts —</p><p id="sess-txt">No log yet.</p>
      <p><a class="btn" href="/log.csv">Download CSV</a></p>
      <p class="note">Clears charts and stored run samples only. Empty / fill, Faria match, tach/temp/oil curves, and engine hours stay.</p>
      <p><button class="btn" onclick="clearDiag()">Clear diagnostics and start over</button></p>
      <p id="diag-clear-msg" class="note"></p></div>
  </div>
  <div id="set">
    <div class="card"><h3>NIGHT DIM</h3><p><button class="btn" onclick="toggleNight()">Toggle night panel</button></p></div>
    <div class="card">
      <h3>BOAT / HOTSPOT NAME</h3>
      <p class="note">This is the Wi-Fi name your phone joins and the title on every page. Letters, numbers, space, dash. Max 32. The AP password is the value you set in AP_PASS. After you save, forget the old network and join the new name.</p>
      <label class="rowl">Name <input id="boatName" type="text" maxlength="32"></label>
      <p><button class="btn" onclick="saveBoatName()">Save name</button></p>
      <p id="name-stat" class="note"></p>
    </div>
    <div class="card">
      <h3>GAUGE DISPLAY</h3>
      <p class="note">Checked gauges appear on All gauges. Fuel checks also apply on Gas gauges. Unchecked faces are hidden so the rest stay larger. Oil / temp / tach pages still open that one gauge.</p>
      <label class="rowl">Tachometer <input type="checkbox" id="showTach"></label>
      <label class="rowl">Engine temperature <input type="checkbox" id="showTempG"></label>
      <label class="rowl">Oil pressure <input type="checkbox" id="showOilG"></label>
      <label class="rowl">Battery volts <input type="checkbox" id="showBatt"></label>
      <label class="rowl">Left analog gas <input type="checkbox" id="showLA"></label>
      <label class="rowl">Right analog gas <input type="checkbox" id="showRA"></label>
      <label class="rowl">Left digital gas <input type="checkbox" id="showLD"></label>
      <label class="rowl">Right digital gas <input type="checkbox" id="showRD"></label>
      <p><button class="btn" onclick="saveFuelShow()">Save gauge display</button></p>
      <div class="cal">
        <button class="btn" onclick="fuelAct('L','E')">Left empty reset</button>
        <button class="btn" onclick="fuelAct('R','E')">Right empty reset</button>
        <button class="btn" onclick="fuelAct('L','F')">Left tank full</button>
        <button class="btn" onclick="fuelAct('R','F')">Right tank full</button>
        <button class="btn" onclick="fuelAct('L','M')">Left about to add</button>
        <button class="btn" onclick="fuelAct('R','M')">Right about to add</button>
        <button class="btn" onclick="fuelAdd('L')">Left added</button>
        <button class="btn" onclick="fuelAdd('R')">Right added</button>
        <label class="rowl">Faria left % <input id="fariaL" type="number" min="0" max="100" placeholder="35"></label>
        <label class="rowl">Faria right % <input id="fariaR" type="number" min="0" max="100" placeholder="40"></label>
        <button class="btn" onclick="fuelMatch('L')">Match left to Faria</button>
        <button class="btn" onclick="fuelMatch('R')">Match right to Faria</button>
        <button class="btn" onclick="fuelAct('L','C')">Clear left Faria pts</button>
        <button class="btn" onclick="fuelAct('R','C')">Clear right Faria pts</button>
      </div>
      <label class="rowl" id="gal-row">Gallons just added <input id="add-gal" type="number" step="0.1"></label>
      <div class="hint" id="cal-hint">Key on, boat level. Empty when that tank is dry. Tank full when it is brimmed — locks Holley full voltage. About to add before the pump. Type gallons, then Added. Match Faria copies the analog needle onto Analog Gauge.</div>
    </div>
    <div class="card">
      <h3>TACHOMETER CURVE</h3>
      <p id="tach-live">Board RPM —</p>
      <label class="rowl">Laser / belt RPM <input id="s-laser" type="number"></label>
      <p><button class="btn" onclick="addTachPt()">Add this point</button>
         <button class="btn" onclick="clrTachPts()">Clear curve</button></p>
      <p id="tach-pts" class="note">No points yet.</p>
      <label class="rowl">PPR coarse <input id="s-ppr" type="number" step="0.01"></label>
      <p><button class="btn" onclick="savePpr()">Save PPR</button></p>
      <p class="note" style="text-align:left">How to set the tach:<br>
      1. Run the engine at a steady RPM. Stay there.<br>
      2. Read that speed on the laser tach (or count marks on the belt).<br>
      3. Type that number in Laser / belt RPM.<br>
      4. Tap Add this point. The board stores board RPM vs laser RPM.<br>
      5. Repeat at other speeds — idle, then higher, up to 8 points.<br>
      6. The needle follows a curve between those marks. Gauges, log, and OpenCPN all use it.<br>
      7. A new point near an old speed replaces that slot. Clear curve wipes all points.<br>
      Leave PPR alone unless the raw board RPM is wildly wrong before you add points. PPR is only a coarse scale. If idle is right and high RPM is still low after the curve, the isolator is missing pulses — a curve cannot invent those.</p>
    </div>
    <div class="card">
      <h3>ENGINE TEMP CURVE</h3>
      <p id="temp-live">Temp volts —</p>
      <label class="rowl">Faria temp F <input id="s-tfaria" type="number"></label>
      <p><button class="btn" onclick="addFacePt('TV','s-tfaria')">Add temp point</button>
         <button class="btn" onclick="addFacePt('TC','')">Clear temp curve</button></p>
      <p class="note">Key on, engine warming. Type the analog Faria number, tap Add. Repeat as it climbs. Same look as the tach curve.</p>
    </div>
    <div class="card">
      <h3>OIL PRESSURE CURVE</h3>
      <p id="oil-live">Oil volts —</p>
      <label class="rowl">Faria oil psi <input id="s-ofaria" type="number"></label>
      <p><button class="btn" onclick="addFacePt('OV','s-ofaria')">Add oil point</button>
         <button class="btn" onclick="addFacePt('OC','')">Clear oil curve</button></p>
      <p class="note">Type the analog Faria psi while running, tap Add. Repeat at idle and cruise.</p>
    </div>
    <div class="card">
      <h3>BATTERY VOLTS MATCH</h3>
      <p id="batt-live">Volts —</p>
      <label class="rowl">Meter at battery posts V <input id="s-bmeter" type="number" step="0.01"></label>
      <p><button class="btn" onclick="matchBatt(false)">Match meter</button>
         <button class="btn" onclick="matchBatt(true)">Clear volt match</button></p>
      <p class="note" style="text-align:left">How to set volts:<br>
      1. Wire the 5:1 divider first. GPIO 8 must see a real battery, not a floating pin.<br>
      2. Engine off, house loads quiet if you can.<br>
      3. Put a voltmeter on the battery posts, not on the divider.<br>
      4. Type that number. Tap Match meter.<br>
      5. The board stores meter ÷ board reading and uses it on the gauge, lamp, log, and texts.<br>
      6. One point is enough. Clear volt match goes back to raw 5:1 math.<br>
      Match is refused under about 8 V (not wired) or if the meter number is wild.</p>
    </div>
    <div class="card">
      <h3>ALARM SETPOINTS</h3>
      <label class="rowl">Temp high F <input id="s-temp" type="number"></label>
      <label class="rowl">Oil low psi <input id="s-oilL" type="number"></label>
      <label class="rowl">Oil high psi <input id="s-oilH" type="number"></label>
      <label class="rowl">Tach high rpm <input id="s-rpm" type="number"></label>
      <label class="rowl">Fuel low % <input id="s-fuel" type="number"></label>
      <label class="rowl">Battery low V <input id="s-batt" type="number" step="0.1"></label>
      <p><button class="btn" onclick="saveAlarms()">Save alarms</button></p>
    </div>

    <div class="card">
      <h3>WHICH ALARMS TEXT / EMAIL</h3>
      <p class="note">Checked boxes appear as lamps on every page (gray = ok, red = alarm). Unchecked boxes are hidden. Texts/emails still send only while the engine is running, once when an alarm first trips, then silence until it clears.</p>
      <label class="rowl">Temp high <input type="checkbox" id="aeT"></label>
      <label class="rowl">Oil pressure <input type="checkbox" id="aeO"></label>
      <label class="rowl">Tach high <input type="checkbox" id="aeR"></label>
      <label class="rowl">Fuel low <input type="checkbox" id="aeF"></label>
      <label class="rowl">Oil hours due <input type="checkbox" id="aeH"></label>
      <label class="rowl">Box hot <input type="checkbox" id="aeB"></label>
      <label class="rowl">Battery low <input type="checkbox" id="aeV"></label>
      <p><button class="btn" onclick="saveAlertEn()">Save which alarms send</button></p>
    </div>
    <div class="card">
      <h3>BOAT / HOTSPOT WI-FI</h3>
      <p class="note">This radio is 2.4 GHz only. Scan lists only 2.4 GHz home/hotspot names the S3 can join (WPA/WPA2/WPA3). 5 GHz, hotel login pages, and work/enterprise networks are hidden. LittleDipper stays on either way.</p>
      <p><button class="btn" onclick="scanWifi()">Scan 2.4 GHz names</button></p>
      <p id="sta-scan" class="note"></p>
      <label class="rowl">Network name <input id="staS" type="text"></label>
      <label class="rowl">Password <input id="staP" type="password"></label>
      <p><button class="btn" onclick="saveWifi()">Connect</button>
         <button class="btn" onclick="forgetWifi()">Forget</button></p>
      <p id="sta-live" class="note" style="text-align:left;margin-top:8px">Status: idle. Not joining a boat network.</p>
    </div>
    <div class="card">
      <h3>EMAIL</h3>
      <p class="note">Gmail: create an App Password at Google Account → Security → 2-Step → App passwords. Do not use your normal Gmail password. Host smtp.gmail.com port 465. Outlook: smtp.office365.com port 587 may fail on this board; 465 SSL works more often.</p>
      <label class="rowl">Send email <input type="checkbox" id="enEm"></label>
      <label class="rowl">SMTP host <input id="smH" type="text"></label>
      <label class="rowl">SMTP port <input id="smPo" type="number"></label>
      <label class="rowl">Username <input id="smU" type="text"></label>
      <label class="rowl">App password <input id="smPw" type="password"></label>
      <label class="rowl">From address <input id="smF" type="text"></label>
      <label class="rowl">To email <input id="emTo" type="text"></label>
      <p><button class="btn" onclick="saveMail()">Save email</button>
         <button class="btn" onclick="testAlert()">Send test</button></p>
      <p id="mail-stat" class="note"></p>
    </div>
    <div class="card">
      <h3>TEXT (EMAIL-TO-SMS)</h3>
      <p class="note">Uses the same email server. Enter your 10-digit number and carrier. Verizon = vtext.com, AT&T = txt.att.net, T-Mobile = tmomail.net, Google Fi = msg.fi.google.com. One message per trip, only when the engine is running. Test button works now even at the dock.</p>
      <label class="rowl">Send text <input type="checkbox" id="enSm"></label>
      <label class="rowl">Phone <input id="smsN" type="text"></label>
      <label class="rowl">Carrier
        <select id="smsC" style="width:160px">
          <option value="vtext.com">Verizon</option>
          <option value="txt.att.net">AT&T</option>
          <option value="tmomail.net">T-Mobile</option>
          <option value="msg.fi.google.com">Google Fi</option>
          <option value="email.uscc.net">US Cellular</option>
        </select>
      </label>
      <p><button class="btn" onclick="saveMail()">Save text</button>
         <button class="btn" onclick="testAlert()">Send test</button></p>
    </div>

    <div class="card">
      <h3>MAINTENANCE</h3>
      <p id="maint-txt">—</p>
      <label class="rowl">Oil interval hours <input id="s-oilI" type="number"></label>
      <p><button class="btn" onclick="saveMaint()">Save interval</button>
         <button class="btn" onclick="oilDone()">Oil changed</button></p>
    </div>
    
    <div class="card">
      <h3>FIRMWARE UPDATE (WI-FI)</h3>
      <p class="note" style="text-align:left">After this version is on the S3 once via UART, you do not need the cable for later code changes.<br><br>
      Phone / laptop on LittleDipper:<br>
      1. On the computer: Arduino IDE → Sketch → Export compiled Binary. Look in the sketch folder for LittleDipperGauges.ino.bin (or .merged.bin — use the one named .ino.bin).<br>
      2. Pick that file below and tap Upload firmware. The board reboots when it is done.<br>
      3. Or from the IDE: Tools → Port → gauges at 192.168.4.1 (or Network Port). Use the OTA password you set in OTA_PASS.<br><br>
      Stay on this page until it says OK. If an upload dies halfway, plug UART and flash again.</p>
      <form method="POST" action="/update" enctype="multipart/form-data">
        <input type="file" name="update" accept=".bin">
        <p><button class="btn" type="submit">Upload firmware</button></p>
      </form>
    </div>
    <div class="card"><h3>OPENCPN</h3><p>Join LittleDipper. Connections → UDP 0.0.0.0 port 10110 NMEA 0183.</p></div>
  </div>
  <div class="foot" id="foot">live</div>
</div></div>
<div class="tabs-fixed">
  <button class="on" id="tab-g" onclick="showMain('g')">GAUGES</button>
  <button id="tab-d" onclick="showMain('d')">DIAGNOSTICS</button>
  <button id="tab-s" onclick="showMain('s')">SETTINGS</button>
</div>
<script>
const SWEEP=240,START=-120;
function polar(cx,cy,r,deg){const a=(deg-90)*Math.PI/180;return [cx+r*Math.cos(a),cy+r*Math.sin(a)];}
function ticks(min,max,major,minor){
  let s='';
  for(let v=min;v<=max+0.001;v+=minor){
    const t=(v-min)/(max-min), d=START+t*SWEEP, long=(Math.abs((v-min)%major)<0.001);
    const a=polar(100,100,long?80:84,d), b=polar(100,100,86,d);
    s+=`<line class="tick" x1="${a[0].toFixed(1)}" y1="${a[1].toFixed(1)}" x2="${b[0].toFixed(1)}" y2="${b[1].toFixed(1)}" stroke="var(--tick)" stroke-width="${long?2.2:1}"/>`;
  }
  return s;
}
function labels(items){
  return items.map(([v,txt,min,max])=>{
    const t=(v-min)/(max-min), d=START+t*SWEEP, p=polar(100,100,68,d);
    return `<text class="glab" x="${p[0].toFixed(1)}" y="${p[1].toFixed(1)}" text-anchor="middle" dominant-baseline="middle" font-size="13" fill="var(--label)">${txt}</text>`;
  }).join('');
}
function face(id,opts){
  const {min,max,major,minor,labs,brand,unit,sub}=opts;
  document.getElementById(id).innerHTML=`<svg viewBox="0 0 200 200" width="400" height="400" shape-rendering="geometricPrecision" text-rendering="geometricPrecision">
    <defs><radialGradient id="bez${id}" cx="35%" cy="30%"><stop offset="0%" stop-color="var(--bez0)"/><stop offset="55%" stop-color="var(--bez1)"/><stop offset="100%" stop-color="var(--bez2)"/></radialGradient>
    <radialGradient id="face${id}" cx="50%" cy="45%"><stop offset="0%" stop-color="var(--face0)"/><stop offset="100%" stop-color="var(--face1)"/></radialGradient></defs>
    <circle cx="100" cy="100" r="98" fill="url(#bez${id})"/>
    <circle cx="100" cy="100" r="86" fill="url(#face${id})" stroke="var(--ring)"/>
    <circle cx="100" cy="100" r="58" fill="var(--inner)"/>
    ${ticks(min,max,major,minor)}${labels(labs)}
    <rect x="68" y="84" width="64" height="26" rx="5" fill="rgba(12,10,8,.88)" stroke="#cfc3ad" stroke-width="1"/>
    <text class="gbox" id="box-${id}" x="100" y="102" text-anchor="middle" font-size="15" font-weight="700" fill="#fff">—</text>
    <text x="100" y="128" text-anchor="middle" font-size="15" font-style="italic" fill="#8a7348">${brand||''}</text>
    <text x="100" y="144" text-anchor="middle" font-size="12" font-weight="700" fill="var(--unit)">${unit||''}</text>
    <text x="100" y="158" text-anchor="middle" font-size="11" fill="var(--sub)">${sub||''}</text>
    <g class="needle" id="n-${id}"><polygon points="100,28 104,108 100,116 96,108" fill="var(--needle)" stroke="var(--needle)" stroke-width=".7"/></g>
    <circle cx="100" cy="100" r="9" fill="var(--hub)"/><circle cx="100" cy="100" r="4.5" fill="var(--hub2)"/>
  </svg>`;
}
function setNeedle(id,v,min,max){
  const el=document.getElementById('n-'+id); if(!el) return;
  const t=Math.max(0,Math.min(1,(v-min)/(max-min)));
  el.style.transform=`rotate(${START+t*SWEEP}deg)`;
}
function setBox(id,txt){
  const el=document.getElementById('box-'+id); if(el) el.textContent=txt;
}
face('g-rpm',{min:0,max:60,major:10,minor:5,brand:'Philia',unit:'RPM x 100',labs:[[0,'0',0,60],[10,'10',0,60],[20,'20',0,60],[30,'30',0,60],[40,'40',0,60],[50,'50',0,60],[60,'60',0,60]]});
face('g-temp',{min:100,max:250,major:75,minor:25,brand:'Philia',unit:'TEMP',labs:[[100,'100',100,250],[175,'175',100,250],[250,'250',100,250]]});
face('g-oil',{min:0,max:80,major:40,minor:10,brand:'Philia',unit:'OIL',labs:[[0,'0',0,80],[40,'40',0,80],[80,'80',0,80]]});
face('g-f1a',{min:0,max:100,major:50,minor:10,brand:'Philia',unit:'LEFT',sub:'ANALOG GAUGE',labs:[[0,'E',0,100],[50,'1/2',0,100],[100,'F',0,100]]});
face('g-f2a',{min:0,max:100,major:50,minor:10,brand:'Philia',unit:'RIGHT',sub:'ANALOG GAUGE',labs:[[0,'E',0,100],[50,'1/2',0,100],[100,'F',0,100]]});
face('g-f1f',{min:0,max:100,major:50,minor:10,brand:'Philia',unit:'LEFT',sub:'DIGITAL GAUGE',labs:[[0,'E',0,100],[50,'1/2',0,100],[100,'F',0,100]]});
face('g-f2f',{min:0,max:100,major:50,minor:10,brand:'Philia',unit:'RIGHT',sub:'DIGITAL GAUGE',labs:[[0,'E',0,100],[50,'1/2',0,100],[100,'F',0,100]]});
face('g-batt',{min:10,max:16,major:2,minor:0.5,brand:'Philia',unit:'VOLTS',labs:[[10,'10',10,16],[12,'12',10,16],[14,'14',10,16],[16,'16',10,16]]});
const stage=document.getElementById('stage');
function setPage(name){
  stage.className='page-'+name;
  if(window._lastD) paintFuelRows(window._lastD);
  document.querySelectorAll('.nav button').forEach(b=>b.classList.toggle('on',b.dataset.page===name));
  try{localStorage.setItem('ld-page',name);}catch(e){}
}
document.querySelectorAll('.nav button').forEach(b=>b.addEventListener('click',()=>setPage(b.dataset.page)));
try{const saved=localStorage.getItem('ld-page'); if(saved) setPage(saved);}catch(e){}
function showMain(which){
  document.getElementById('gauges').classList.toggle('on', which==='g');
  document.getElementById('diag').classList.toggle('on', which==='d');
  document.getElementById('set').classList.toggle('on', which==='s');
  document.getElementById('tab-g').classList.toggle('on', which==='g');
  document.getElementById('tab-d').classList.toggle('on', which==='d');
  document.getElementById('tab-s').classList.toggle('on', which==='s');
  if(which==='d') loadLog();
  if(which==='s') loadCfg();
}
document.querySelectorAll('.sub button').forEach(b=>b.addEventListener('click',()=>{
  document.querySelectorAll('.sub button').forEach(x=>x.classList.toggle('on',x===b));
  ['fuelrpm','tempt','oilt','temprpm','oilrpm','env','gph','split','warm','hist','batt','sess'].forEach(id=>{
    const el=document.getElementById('d-'+id); if(el) el.style.display=(b.dataset.d===id)?'block':'none';
  });
  loadLog();
}));
function lamp(id,on){ const e=document.getElementById(id); if(e) e.classList.toggle('on',!!on); }
function showAl(id,on){ const e=document.getElementById(id); if(e) e.classList.toggle('hide',!on); }
function hideEl(id,hide){ const e=document.getElementById(id); if(e) e.classList.toggle('hide',!!hide); }
function paintFuelRows(d){
  const page=(stage.className||'').replace('page-','');
  const sT=d.showTach!==false, sTp=d.showTempG!==false, sO=d.showOilG!==false, sB=d.showBatt!==false;
  const sLA=d.showLA!==false, sRA=d.showRA!==false, sLD=d.showLD!==false, sRD=d.showRD!==false;
  if(page==='all'){
    hideEl('g-rpm', !sT); hideEl('t-rpm', !sT);
    const tb=document.querySelector('.tach-box'); if(tb) tb.classList.toggle('hide', !sT);
    hideEl('batt-box', !sB);
    hideEl('cell-temp', !sTp); hideEl('cell-oil', !sO);
    const mid=document.querySelector('#row-mid .mid'); if(mid) mid.classList.toggle('hide', !(sTp&&sO));
    const rm=document.getElementById('row-mid'); if(rm){ rm.classList.toggle('hide', !sTp && !sO); rm.classList.toggle('one', (sTp&&!sO)||(!sTp&&sO)); }
    hideEl('cell-f1a', !sLA); hideEl('cell-f2a', !sRA);
    hideEl('cell-f1f', !sLD); hideEl('cell-f2f', !sRD);
    hideEl('row-fuel-a', !(sLA||sRA)); hideEl('cap-analog', !(sLA||sRA));
    hideEl('row-fuel-f', !(sLD||sRD)); hideEl('cap-fill', !(sLD||sRD));
    const ra=document.getElementById('row-fuel-a'); if(ra) ra.classList.toggle('one', (sLA&&!sRA)||(!sLA&&sRA));
    const rf=document.getElementById('row-fuel-f'); if(rf) rf.classList.toggle('one', (sLD&&!sRD)||(!sLD&&sRD));
    const ma=document.getElementById('l2a'); if(ma&&ma.parentElement) ma.parentElement.classList.toggle('hide', !(sLA&&sRA));
    const mf=document.getElementById('l2f'); if(mf&&mf.parentElement) mf.parentElement.classList.toggle('hide', !(sLD&&sRD));
  } else if(page==='volt'){
    hideEl('batt-box', false);
  } else if(page==='gas'){
    hideEl('cell-f1a', !sLA); hideEl('cell-f2a', !sRA);
    hideEl('cell-f1f', !sLD); hideEl('cell-f2f', !sRD);
    hideEl('row-fuel-a', !(sLA||sRA)); hideEl('cap-analog', !(sLA||sRA));
    hideEl('row-fuel-f', !(sLD||sRD)); hideEl('cap-fill', !(sLD||sRD));
  }
}
async function saveFuelShow(){
  await fetch('/cfg?showTach='+on('showTach')+'&showTempG='+on('showTempG')+'&showOilG='+on('showOilG')+'&showBatt='+on('showBatt')+'&showLA='+on('showLA')+'&showRA='+on('showRA')+'&showLD='+on('showLD')+'&showRD='+on('showRD'));
  loadCfg();
}
function toggleNight(){
  document.body.classList.toggle('night');
  try{localStorage.setItem('ld-night', document.body.classList.contains('night')?'1':'0');}catch(e){}
}
try{ if(localStorage.getItem('ld-night')==='1') document.body.classList.add('night'); }catch(e){}
async function fuelMatch(t){
  const p=document.getElementById(t==='R'?'fariaR':'fariaL').value;
  const r=await (await fetch('/cal?t='+t+'&k=P&p='+p,{cache:'no-store'})).text();
  document.getElementById('cal-hint').textContent=r;
}
async function clearDiag(){
  if(!confirm('Clear all diagnostics charts and the stored run log? Calibration and engine hours are kept.')) return;
  const r=await (await fetch('/logclear',{cache:'no-store'})).text();
  const m=document.getElementById('diag-clear-msg');
  if(m) m.textContent=r;
  loadLog();
}
async function matchBatt(clear){
  const p=clear?'0':document.getElementById('s-bmeter').value;
  const r=await (await fetch('/cal?k='+(clear?'BC':'BM')+'&p='+p,{cache:'no-store'})).text();
  const el=document.getElementById('batt-live'); if(el) el.textContent=r;
}
async function addFacePt(k,id){
  const p=id?document.getElementById(id).value:'0';
  const r=await (await fetch('/cal?k='+k+'&p='+p,{cache:'no-store'})).text();
  const el=document.getElementById(k.charAt(0)==='T'?'temp-live':'oil-live');
  if(el) el.textContent=r;
}
async function fuelAct(t,k){
  if(k==='E' && !confirm('Reset '+ (t==='R'?'right':'left') +' tank curve? Only when that tank is actually empty.')) return;
  const r=await (await fetch('/cal?t='+t+'&k='+k,{cache:'no-store'})).text();
  document.getElementById('cal-hint').textContent=r;
}
async function fuelAdd(t){
  const g=document.getElementById('add-gal').value;
  const r=await (await fetch('/cal?t='+t+'&k=A&g='+g,{cache:'no-store'})).text();
  document.getElementById('cal-hint').textContent=r;
}
async function loadCfg(){
  try{
    const c=await (await fetch('/cfg',{cache:'no-store'})).json();
    document.getElementById('s-temp').value=c.temp;
    document.getElementById('s-oilL').value=c.oilLo;
    document.getElementById('s-oilH').value=c.oilHi;
    document.getElementById('s-rpm').value=c.rpm;
    document.getElementById('s-fuel').value=c.fuel;
    if(document.getElementById('s-batt')) document.getElementById('s-batt').value=(c.battLo!=null?c.battLo:11.8);
    document.getElementById('s-oilI').value=c.oilI;
    if(document.getElementById('s-ppr') && c.ppr!=null) document.getElementById('s-ppr').value=Number(c.ppr).toFixed(3);
    const due=Math.max(0,(c.oilH+c.oilI)-c.hrs);
    document.getElementById('maint-txt').textContent='Engine hours '+c.hrs.toFixed(1)+' · last oil at '+c.oilH.toFixed(1)+' h · '+due.toFixed(1)+' h until change';

    chk('aeT',c.aeT); chk('aeO',c.aeO); chk('aeR',c.aeR); chk('aeF',c.aeF); chk('aeH',c.aeH); chk('aeB',c.aeB); chk('aeV',c.aeV!==false);
    chk('showTach',c.showTach!==false); chk('showTempG',c.showTempG!==false); chk('showOilG',c.showOilG!==false); chk('showBatt',c.showBatt!==false);
    chk('showLA',c.showLA!==false); chk('showRA',c.showRA!==false); chk('showLD',c.showLD!==false); chk('showRD',c.showRD!==false);
    paintFuelRows(c);
    chk('enEm',c.enEm); chk('enSm',c.enSm);
    const setv=(id,v)=>{ const e=document.getElementById(id); if(e && v!=null) e.value=v; };
    setv('staS',c.staS); setv('boatName',c.boatName); setv('smH',c.smH); setv('smPo',c.smPo); setv('smU',c.smU); setv('smF',c.smF); setv('emTo',c.emTo); setv('smsN',c.smsN);
    setBrand(c.boatName||'LittleDipper');
    if(c.smsC) document.getElementById('smsC').value=c.smsC;
    paintSta(c);
    const ms=document.getElementById('mail-stat');
    if(ms && c.lastAlert) ms.textContent='Last send: '+c.lastAlert;
    const box=document.getElementById('tach-pts');
    const pts=c.pts||[];
    box.textContent=pts.length? (pts.length+'/8  '+pts.map((p,i)=>(i+1)+': raw '+Math.round(p.raw)+' → laser '+Math.round(p.true)).join(' · ')) : 'No points yet.';
  }catch(e){}
}
async function addTachPt(){ await fetch('/cfg?laser='+document.getElementById('s-laser').value); loadCfg(); }
async function clrTachPts(){ await fetch('/cfg?curveClear=1'); loadCfg(); }
async function savePpr(){ await fetch('/cfg?ppr='+document.getElementById('s-ppr').value); loadCfg(); }
function setBrand(n){
  if(!n) return;
  const t=document.getElementById('brand-title'); if(t) t.textContent=String(n).toUpperCase();
  document.title=n;
}
async function saveBoatName(){
  const n=document.getElementById('boatName').value;
  const r=await (await fetch('/cfg?boatName='+encodeURIComponent(n),{cache:'no-store'})).json();
  setBrand(r.boatName||n);
  const s=document.getElementById('name-stat');
  if(s) s.textContent='Saved as '+(r.boatName||n)+'. Forget the old Wi-Fi on the phone, then join '+(r.boatName||n)+' with the AP password you set in AP_PASS.';
}

function chk(id,on){ const e=document.getElementById(id); if(e) e.checked=!!on; }
function on(id){ const e=document.getElementById(id); return e && e.checked ? '1':'0'; }
function val(id){ const e=document.getElementById(id); return e ? encodeURIComponent(e.value) : ''; }
async function saveAlertEn(){
  await fetch('/cfg?aeT='+on('aeT')+'&aeO='+on('aeO')+'&aeR='+on('aeR')+'&aeF='+on('aeF')+'&aeH='+on('aeH')+'&aeB='+on('aeB')+'&aeV='+on('aeV'));
  loadCfg();
}
function paintSta(c){
  const el=document.getElementById('sta-live'); if(!el) return;
  const st=c.staState||'off';
  if(st==='connected') el.textContent='Status: connected to '+(c.staS||'')+'  ·  '+c.staIp+'  ·  '+(c.staRssi!=null?c.staRssi+' dBm':'');
  else if(st==='connecting') el.textContent='Status: trying to connect to '+(c.staS||'')+' … '+(c.boatName||'hotspot')+' stays up.';
  else if(st==='scanning') el.textContent='Status: scanning 2.4 GHz only …';
  else if(st==='failed') el.textContent='Status: could not join '+(c.staS||'')+(c.staWhy?(' — '+c.staWhy):'')+'. Check 2.4 GHz name and password.';
  else el.textContent='Status: idle. Not joining a boat network. AP '+(c.boatName||'hotspot')+' is on.';
}
async function pollSta(){
  if(!document.getElementById('set') || !document.getElementById('set').classList.contains('on')) return;
  try{
    const c=await (await fetch('/sta',{cache:'no-store'})).json();
    paintSta(c);
  }catch(e){}
}
setInterval(pollSta, 1000);
async function scanWifi(){
  document.getElementById('sta-scan').textContent='Scanning 2.4 GHz only…';
  const live=document.getElementById('sta-live');
  if(live) live.textContent='Status: scanning 2.4 GHz only …';
  try{
    const list=await (await fetch('/scan',{cache:'no-store'})).json();
    if(!list.length){ document.getElementById('sta-scan').textContent='No joinable 2.4 GHz names. Turn on 2.4 GHz on Starlink or the phone hotspot.'; return; }
    document.getElementById('sta-scan').innerHTML=list.map(x=>'<button class="btn" data-ss="'+String(x.ss).replace(/"/g,'')+'">'+x.ss+'  ch'+x.ch+'  '+x.rssi+' dBm  '+x.sec+'</button>').join(' ');
    document.querySelectorAll('#sta-scan button').forEach(b=>b.onclick=()=>{document.getElementById('staS').value=b.dataset.ss;});
  }catch(e){ document.getElementById('sta-scan').textContent='Scan failed. Stay on LittleDipper and try again.'; }
}
async function saveWifi(){
  const live=document.getElementById('sta-live');
  if(live) live.textContent='Status: trying to connect to '+document.getElementById('staS').value+' …';
  await fetch('/cfg?staS='+val('staS')+'&staP='+val('staP')+'&staGo=1');
  setTimeout(pollSta, 800);
  setTimeout(pollSta, 2500);
  setTimeout(pollSta, 6000);
  setTimeout(loadCfg, 7000);
}
async function forgetWifi(){ await fetch('/cfg?staForget=1'); loadCfg(); }
async function saveMail(){
  await fetch('/cfg?enEm='+on('enEm')+'&enSm='+on('enSm')+'&smH='+val('smH')+'&smPo='+val('smPo')+'&smU='+val('smU')+'&smPw='+val('smPw')+'&smF='+val('smF')+'&emTo='+val('emTo')+'&smsN='+val('smsN')+'&smsC='+document.getElementById('smsC').value);
  loadCfg();
}
async function testAlert(){
  document.getElementById('mail-stat').textContent='Sending test…';
  const r=await (await fetch('/alerttest',{cache:'no-store'})).text();
  document.getElementById('mail-stat').textContent=r;
}
async function saveAlarms(){
  await fetch('/cfg?temp='+document.getElementById('s-temp').value+'&oilLo='+document.getElementById('s-oilL').value+'&oilHi='+document.getElementById('s-oilH').value+'&rpm='+document.getElementById('s-rpm').value+'&fuel='+document.getElementById('s-fuel').value+'&battLo='+(document.getElementById('s-batt')?document.getElementById('s-batt').value:'11.8'));
  loadCfg();
}
async function saveMaint(){ await fetch('/cfg?oilI='+document.getElementById('s-oilI').value); loadCfg(); }
async function oilDone(){ await fetch('/cfg?oilReset=1'); loadCfg(); }
function axis(ctx,w,h,pad,xmin,xmax,ymin,ymax,xlab){
  ctx.clearRect(0,0,w,h);
  ctx.fillStyle=document.body.classList.contains('night')?'#1c1c1c':'#f7f3ea';
  ctx.fillRect(0,0,w,h);
  ctx.strokeStyle='#c9bda6'; ctx.strokeRect(pad,10,w-pad-8,h-pad-10);
  ctx.fillStyle='#7a6a50'; ctx.font='10px system-ui';
  ctx.fillText(xlab,w-70,h-4);
  ctx.fillText(String(Math.round(ymin)),4,h-pad);
  ctx.fillText(String(Math.round(ymax)),4,18);
}
function toX(v,min,max,w,pad){return pad+(v-min)/(max-min||1)*(w-pad-8);}
function toY(v,min,max,h,pad){return (h-pad-10)-(v-min)/(max-min||1)*(h-pad-20)+10;}
function drawLine(cid,pts,ymin,ymax,color){
  const c=document.getElementById(cid),ctx=c.getContext('2d'),w=c.width,h=c.height,pad=36;
  if(!pts.length){axis(ctx,w,h,pad,0,1,ymin,ymax,'time');return;}
  const xmin=pts[0][0], xmax=pts[pts.length-1][0]||xmin+1;
  axis(ctx,w,h,pad,xmin,xmax,ymin,ymax,'time');
  ctx.beginPath(); ctx.strokeStyle=color; ctx.lineWidth=1.6;
  pts.forEach((p,i)=>{const x=toX(p[0],xmin,xmax,w,pad),y=toY(p[1],ymin,ymax,h,pad); i?ctx.lineTo(x,y):ctx.moveTo(x,y);});
  ctx.stroke();
}
function drawScatter(cid,pts,xmin,xmax,ymin,ymax,xlab){
  const c=document.getElementById(cid),ctx=c.getContext('2d'),w=c.width,h=c.height,pad=36;
  axis(ctx,w,h,pad,xmin,xmax,ymin,ymax,xlab);
  ctx.fillStyle='#8a7348';
  pts.forEach(p=>{ctx.beginPath();ctx.arc(toX(p[0],xmin,xmax,w,pad),toY(p[1],ymin,ymax,h,pad),2.2,0,6.3);ctx.fill();});
}
let logCache=[];
async function loadLog(){
  try{ logCache=await (await fetch('/log',{cache:'no-store'})).json(); }catch(e){ logCache=[]; }
  const pts=logCache;
  drawScatter('c-fuelrpm', pts.map(p=>[p.rpm,(p.fuelL+p.fuelR)/2]), 0, 6000, 0, 100, 'rpm');
  drawLine('c-tempt', pts.map(p=>[p.t,p.tempF]), 100, 250, '#a33');
  drawLine('c-oilt', pts.map(p=>[p.t,p.oilPsi]), 0, 80, '#356');
  drawScatter('c-temprpm', pts.map(p=>[p.rpm,p.tempF]), 0, 6000, 100, 250, 'rpm');
  drawScatter('c-oilrpm', pts.map(p=>[p.rpm,p.oilPsi]), 0, 6000, 0, 80, 'rpm');
  drawScatter('c-env', pts.map(p=>[p.rpm,p.oilPsi]), 0, 6000, 0, 80, 'rpm');
  (function(){
    const c=document.getElementById('c-env'); if(!c||!pts.length) return;
    const bands={};
    pts.forEach(p=>{ const b=Math.floor(p.rpm/500)*500; if(bands[b]==null||p.oilPsi<bands[b]) bands[b]=p.oilPsi; });
    const line=Object.keys(bands).map(Number).sort((a,b)=>a-b).map(b=>[b,bands[b]]);
    const ctx=c.getContext('2d'),w=c.width,h=c.height,pad=36;
    ctx.strokeStyle='#3a6'; ctx.lineWidth=2; ctx.beginPath();
    line.forEach((p,i)=>{ const x=toX(p[0],0,6000,w,pad), y=toY(p[1],0,80,h,pad); i?ctx.lineTo(x,y):ctx.moveTo(x,y); });
    ctx.stroke();
  })();
  const oc=document.getElementById('c-oilrpm');
  if(oc){
    const ctx=oc.getContext('2d'),w=oc.width,h=oc.height,pad=36;
    ctx.strokeStyle='#c44'; ctx.setLineDash([5,4]); ctx.beginPath();
    for(let rpm=0;rpm<=6000;rpm+=200){
      const band=Math.max(12, 12+(rpm-800)*0.006);
      const X=toX(rpm,0,6000,w,pad), Y=toY(band,0,80,h,pad);
      rpm?ctx.lineTo(X,Y):ctx.moveTo(X,Y);
    }
    ctx.stroke(); ctx.setLineDash([]);
  }
  if(document.getElementById('c-split')){
    drawLine('c-split', pts.map(p=>[p.t,p.fuelL]), 0, 100, '#8a7348');
    if(pts.length>1){
      const sc=document.getElementById('c-split'),ctx=sc.getContext('2d'),w=sc.width,h=sc.height,pad=36;
      const xmin=pts[0].t, xmax=pts[pts.length-1].t||xmin+1;
      ctx.beginPath(); ctx.strokeStyle='#5a8'; ctx.lineWidth=1.6;
      pts.forEach((p,i)=>{const x=toX(p.t,xmin,xmax,w,pad),y=toY(p.fuelR,0,100,h,pad); i?ctx.lineTo(x,y):ctx.moveTo(x,y);});
      ctx.stroke();
    }
  }
  const run=pts.filter(p=>p.rpm>=500);
  let warm='Need a logged run above 500 rpm.';
  if(run.length>=3){
    const t0=run[0].t, T0=run[0].tempF;
    let done=run.find(p=>p.tempF>=160); if(!done) done=run[run.length-1];
    const mins=(done.t-t0)/60;
    if(mins>=0.2){
      const sl=(done.tempF-T0)/mins;
      warm='Start '+Math.round(T0)+' F → '+Math.round(done.tempF)+' F in '+mins.toFixed(1)+' min · '+sl.toFixed(1)+' F/min'+(done.tempF>=160?' · reached 160 F':' · not yet 160 F');
    }
  }
  const we=document.getElementById('dv-warm'); if(we) we.textContent=warm;
  fetch('/ahist',{cache:'no-store'}).then(r=>r.json()).then(rows=>{
    const h=document.getElementById('hist-txt');
    if(!h) return;
    h.textContent=rows && rows.length ? rows.join('\n') : 'No alarms stored yet.';
    h.style.whiteSpace='pre-wrap';
  }).catch(()=>{});
  if(!pts.length){ document.getElementById('sess-txt').textContent='No run log yet.'; return; }
  const maxRpm=Math.max(...pts.map(p=>p.rpm)), maxT=Math.max(...pts.map(p=>p.tempF)), minO=Math.min(...pts.map(p=>p.oilPsi));
  document.getElementById('sess-txt').textContent=pts.length+' samples · max RPM '+Math.round(maxRpm)+' · max temp '+Math.round(maxT)+' F · min oil '+Math.round(minO)+' psi';
}
async function tick(){
  try{
    const d=await (await fetch('/data',{cache:'no-store'})).json();
    window._lastD=d;
    setNeedle('g-rpm',d.rpm/100,0,60);
    setNeedle('g-temp',d.tempF,100,250);
    setNeedle('g-oil',d.oilPsi,0,80);
    setNeedle('g-f1a',d.fuelA1,0,100);
    setNeedle('g-f2a',d.fuelA2,0,100);
    setNeedle('g-f1f',d.fuelF1,0,100);
    setNeedle('g-f2f',d.fuelF2,0,100);
    setNeedle('g-batt',d.battV||10,10,16);
    setBox('g-rpm', Math.round(d.rpm));
    setBox('g-temp', Math.round(d.tempF)+' F');
    setBox('g-oil', Math.round(d.oilPsi)+' psi');
    setBox('g-f1a', Math.round(d.fuelA1)+'%');
    setBox('g-f2a', Math.round(d.fuelA2)+'%');
    setBox('g-f1f', Math.round(d.fuelF1)+'%');
    setBox('g-f2f', Math.round(d.fuelF2)+'%');
    setBox('g-batt', (d.battV!=null?Number(d.battV).toFixed(1):'—')+' V');
    paintFuelRows(d);
    document.getElementById('t-rpm').textContent=Math.round(d.rpm)+' rpm';
    document.getElementById('t-temp').textContent=Math.round(d.tempF)+' F';
    document.getElementById('t-oil').textContent=Math.round(d.oilPsi)+' psi';
    const tb=document.getElementById('t-batt'); if(tb) tb.textContent=(d.battV!=null?Number(d.battV).toFixed(2):'—')+' V';
    const bl=document.getElementById('batt-live');
    if(bl && d.battV!=null){
      const raw=(d.battRaw!=null)?Number(d.battRaw):Number(d.battV);
      const sc=(d.battScale!=null)?Number(d.battScale):1;
      if(!bl.dataset.lock) bl.textContent='Board '+raw.toFixed(2)+' V · gauge '+Number(d.battV).toFixed(2)+' V · scale '+sc.toFixed(3);
    }
    const e1a=document.getElementById('t-f1a'); if(e1a) e1a.textContent='LEFT ANALOG GAS  '+Math.round(d.fuelA1)+'%';
    const e2a=document.getElementById('t-f2a'); if(e2a) e2a.textContent='RIGHT ANALOG GAS  '+Math.round(d.fuelA2)+'%';
    const e1f=document.getElementById('t-f1f'); if(e1f) e1f.textContent='LEFT DIGITAL GAS  '+Math.round(d.fuelF1)+'%'+(d.gal1>=0?' · '+Number(d.gal1).toFixed(1)+' gal':'');
    const e2f=document.getElementById('t-f2f'); if(e2f) e2f.textContent='RIGHT DIGITAL GAS  '+Math.round(d.fuelF2)+'%'+(d.gal2>=0?' · '+Number(d.gal2).toFixed(1)+' gal':'');
    if(d.boatName) setBrand(d.boatName);
    showAl('al-temp',d.aeT); showAl('al-oil',d.aeO); showAl('al-rpm',d.aeR); showAl('al-fl',d.aeF); showAl('al-fr',d.aeF); showAl('al-hrs',d.aeH); showAl('al-box',d.aeB); showAl('al-batt',d.aeV);
    lamp('a-temp',d.aeT&&d.aTemp); lamp('a-oil',d.aeO&&d.aOil); lamp('a-rpm',d.aeR&&d.aRpm); lamp('a-fl',d.aeF&&d.aFuelL); lamp('a-fr',d.aeF&&d.aFuelR); lamp('a-hrs',d.aeH&&d.aHours); lamp('a-box',d.aeB&&d.aBox); lamp('a-batt',d.aeV&&d.aBatt);
    const tl=document.getElementById('tach-live');
    if(tl) tl.textContent='Board RPM '+Math.round(d.rpm)+(d.rawRpm!=null?' · raw '+Math.round(d.rawRpm):'');
    const tlv=document.getElementById('temp-live');
    if(tlv) tlv.textContent='Temp '+Math.round(d.tempF)+' F · '+Number(d.vTemp).toFixed(2)+' V';
    const olv=document.getElementById('oil-live');
    if(olv) olv.textContent='Oil '+Math.round(d.oilPsi)+' psi · '+Number(d.vOil).toFixed(2)+' V';
    const vset=(id,t)=>{ const e=document.getElementById(id); if(e) e.textContent=t; };
    vset('dv-fuel','Left '+Number(d.vFuel1||0).toFixed(3)+' V · Right '+Number(d.vFuel2||0).toFixed(3)+' V');
    vset('dv-temp','Temp '+Number(d.vTemp||0).toFixed(3)+' V');
    vset('dv-oil','Oil '+Number(d.vOil||0).toFixed(3)+' V');
    vset('dv-temprpm','Temp '+Number(d.vTemp||0).toFixed(3)+' V');
    vset('dv-oilrpm','Oil '+Number(d.vOil||0).toFixed(3)+' V');
    vset('dv-sess','Temp '+Number(d.vTemp||0).toFixed(3)+' V · Oil '+Number(d.vOil||0).toFixed(3)+' V · Left fuel '+Number(d.vFuel1||0).toFixed(3)+' V · Right fuel '+Number(d.vFuel2||0).toFixed(3)+' V');
    const gph=Number(d.gph||0), tte=Number(d.tteH);
    vset('dv-gph', 'GPH '+(gph>0.05?gph.toFixed(1):'—')+' · time to empty '+(tte>0?tte.toFixed(1)+' h':'—'));
    const g1=Number(d.gal1||0), g2=Number(d.gal2||0), spl=Math.abs(g1-g2);
    vset('dv-split','Left '+g1.toFixed(1)+' gal · Right '+g2.toFixed(1)+' gal · diff '+spl.toFixed(1)+' gal');
    const sm=document.getElementById('split-msg');
    if(sm) sm.textContent=(g1+g2)<0.2?'Both tanks look empty or unlocked.':'Lower side is '+(g1<g2?'LEFT':'RIGHT')+(spl>3?' — check sender or fueling.':' — split is normal.');
    vset('dv-env','Oil '+Math.round(d.oilPsi||0)+' psi at '+Math.round(d.rpm||0)+' rpm');
    let warm='Start the engine to log warm-up.';
    if(d.warmSec>0) warm=(d.warmDone?'Reached 160 F in ':'Warming ') + Math.round(d.warmSec/60)+' min '+Math.round(d.warmSec%60)+' s · '+Number(d.warmSlope||0).toFixed(1)+' F/min · start '+Math.round(d.warmStartF||0)+' F';
    vset('dv-warm', warm);
    const ah=d.alHist||[];
    vset('dv-alarms', ah.length?ah.map(x=>x.k+' @ '+x.rpm+' rpm / '+x.temp+' F / '+x.oil+' psi').join(' · '):'No trips this power cycle.');
    vset('dv-batt', d.battV!=null ? ('House '+Number(d.battV).toFixed(2)+' V') : 'Not wired yet');
    const vv=(x)=> (x==null||isNaN(x))?'—':Number(x).toFixed(3);
    const fuelV='Left '+vv(d.vFuel1)+' V · Right '+vv(d.vFuel2)+' V';
    const tempV='Temp '+vv(d.vTemp)+' V';
    const oilV='Oil '+vv(d.vOil)+' V';
    const setn=(id,t)=>{ const e=document.getElementById(id); if(e) e.textContent=t; };
    setn('dv-fuel', fuelV);
    setn('dv-temp', tempV);
    setn('dv-oil', oilV);
    setn('dv-temprpm', tempV);
    setn('dv-oilrpm', oilV);
    setn('dv-sess', tempV+' · '+oilV+' · '+fuelV);
    const hot=d.aeB&&d.aBox, lowv=d.aeV&&d.aBatt, any=(d.aeT&&d.aTemp)||(d.aeO&&d.aOil)||(d.aeR&&d.aRpm)||(d.aeF&&(d.aFuelL||d.aFuelR))||(d.aeH&&d.aHours)||hot||lowv;
    document.getElementById('foot').textContent=(any?'ALARM  ·  ':'live  ·  ')+(hot?'BOX HOT  ·  ':'')+Math.round(d.chipC)+' C · '+(d.hours||0).toFixed(1)+' h';
    document.getElementById('foot').style.color=any||hot?'#a33':'#8a7b63';
  }catch(e){ document.getElementById('foot').textContent='waiting for ESP32...'; }
}
setNeedle('g-rpm',0,0,60); setNeedle('g-temp',100,100,250); setNeedle('g-batt',12.6,10,16);
setNeedle('g-oil',0,0,80); setNeedle('g-f1a',0,0,100); setNeedle('g-f2a',0,0,100);
setNeedle('g-f1f',0,0,100); setNeedle('g-f2f',0,0,100);
fetch('/sync?e='+Math.floor(Date.now()/1000)).catch(()=>{});
tick(); setInterval(tick,500);
</script>
</body></html>
)HTML";


String b64enc(const String& in) {
  unsigned char out[192];
  size_t olen = 0;
  if (mbedtls_base64_encode(out, sizeof(out), &olen, (const unsigned char*)in.c_str(), in.length()) != 0) return "";
  out[olen] = 0;
  return String((char*)out);
}

String smtpRead(WiFiClientSecure& c) {
  uint32_t t0 = millis();
  String line = "";
  while (millis() - t0 < 8000) {
    while (c.available()) {
      char ch = (char)c.read();
      line += ch;
      if (ch == '\n') return line;
    }
    delay(5);
  }
  return line;
}

bool smtpExpect(WiFiClientSecure& c, char ok) {
  String r = smtpRead(c);
  return r.length() && r[0] == ok;
}

String smsAddr() {
  String n = smsNum;
  n.replace("-", ""); n.replace(" ", ""); n.replace("(", ""); n.replace(")", "");
  if (n.length() < 10 || smsCarrier.length() < 3) return "";
  return n + "@" + smsCarrier;
}

String sendSmtp(const String& to, const String& subject, const String& body) {
  if (WiFi.status() != WL_CONNECTED) return "not on internet Wi-Fi";
  if (smtpHost.length() < 3 || smtpUser.length() < 3 || smtpPass.length() < 3) return "SMTP not filled in";
  if (to.indexOf('@') < 1) return "bad To address";
  String from = smtpFrom.length() ? smtpFrom : smtpUser;
  WiFiClientSecure c;
  c.setInsecure();
  c.setTimeout(8);
  if (!c.connect(smtpHost.c_str(), smtpPort)) return "SMTP connect failed";
  if (!smtpExpect(c, '2')) { c.stop(); return "no SMTP banner"; }
  c.print("EHLO littledipper\r\n");
  if (!smtpExpect(c, '2')) { c.stop(); return "EHLO failed"; }
  delay(200);
  while (c.available()) c.read();
  c.print("AUTH LOGIN\r\n");
  if (!smtpExpect(c, '3')) { c.stop(); return "AUTH not accepted"; }
  c.print(b64enc(smtpUser)); c.print("\r\n");
  if (!smtpExpect(c, '3')) { c.stop(); return "username rejected"; }
  c.print(b64enc(smtpPass)); c.print("\r\n");
  if (!smtpExpect(c, '2')) { c.stop(); return "password rejected (use an app password)"; }
  c.print("MAIL FROM:<"); c.print(from); c.print(">\r\n");
  if (!smtpExpect(c, '2')) { c.stop(); return "MAIL FROM rejected"; }
  c.print("RCPT TO:<"); c.print(to); c.print(">\r\n");
  if (!smtpExpect(c, '2')) { c.stop(); return "RCPT rejected"; }
  c.print("DATA\r\n");
  if (!smtpExpect(c, '3')) { c.stop(); return "DATA rejected"; }
  c.print("From: "); c.print(from); c.print("\r\n");
  c.print("To: "); c.print(to); c.print("\r\n");
  c.print("Subject: "); c.print(subject); c.print("\r\n");
  c.print("\r\n");
  c.print(body); c.print("\r\n.\r\n");
  if (!smtpExpect(c, '2')) { c.stop(); return "message rejected"; }
  c.print("QUIT\r\n");
  c.stop();
  return "sent";
}

String sendAlertNow(const String& body) {
  String result = "";
  if (sendEmailOn && emailTo.length()) {
    String r = sendSmtp(emailTo, boatName + " ALARM", body);
    result += "email: " + r + "  ";
  }
  if (sendSmsOn) {
    String to = smsAddr();
    if (to.length()) {
      String r = sendSmtp(to, "LD ALARM", body);
      result += "sms: " + r;
    } else result += "sms: missing number/carrier";
  }
  if (!sendEmailOn && !sendSmsOn) result = "email and text are both off";
  lastAlertMsg = result;
  Serial.println(result);
  return result;
}

void checkAlerts() {
  static uint32_t lastMs = 0;
  if (millis() - lastMs < 1500) return;
  lastMs = millis();
  const float rpm = rpmSmoothed;
  if (rpm < RUN_RPM) { prevTrip = false; return; }
  const float vT = readSenderVolts(PIN_TEMP);
  const float vO = readSenderVolts(PIN_OIL);
  const float vF1 = readSenderVolts(PIN_FUEL1);
  const float vF2 = readSenderVolts(PIN_FUEL2);
  const float tempF = lerp(vT, TEMP_V_LO, TEMP_V_HI, TEMP_F_LO, TEMP_F_HI);
  const float oilPsi = lerp(vO, OIL_V_LO, OIL_V_HI, OIL_PSI_LO, OIL_PSI_HI);
  const float fuel1b = fuelPercent(vF1, FUEL_L_V_E, FUEL_L_V_F);
  const float fuel2b = fuelPercent(vF2, FUEL_R_V_E, FUEL_R_V_F);
  const float gal1 = fuelGallons(0, vF1);
  const float gal2 = fuelGallons(1, vF2);
  const float fuel1 = fuelPctFromCurve(gal1, 0, fuel1b);
  const float fuel2 = fuelPctFromCurve(gal2, 1, fuel2b);
  const bool running = rpm >= OIL_RUN_RPM;
  bool bits = false;
  String body = boatName + " alarm\n";
  if (alEnTemp && tempF >= ALARM_TEMP_F) { bits = true; body += "TEMP " + String(tempF, 0) + " F\n"; }
  if (alEnOil && running && (oilPsi <= ALARM_OIL_LO || oilPsi >= ALARM_OIL_HI)) { bits = true; body += "OIL " + String(oilPsi, 0) + " psi\n"; }
  if (alEnRpm && rpm >= ALARM_RPM) { bits = true; body += "TACH " + String(rpm, 0) + " rpm\n"; }
  if (alEnFuel && ((fuel1 > 0.5f && fuel1 <= ALARM_FUEL) || (fuel2 > 0.5f && fuel2 <= ALARM_FUEL))) {
    bits = true;
    body += "FUEL L " + String(fuel1, 0) + "% R " + String(fuel2, 0) + "%\n";
  }
  if (alEnHours && hoursRunning - hoursAtOil >= OIL_INTERVAL_H) { bits = true; body += "OIL HOURS DUE " + String(hoursRunning, 1) + " h\n"; }
  if (alEnBox && temperatureRead() >= 70) { bits = true; body += "BOX HOT " + String(temperatureRead(), 0) + " C\n"; }
  if (alEnBatt && (smVB * battScale) >= 6.0f && (smVB * battScale) <= ALARM_BATT_LO) { bits = true; body += "BATT " + String(smVB * battScale, 2) + " V\n"; }
  if (bits && !prevTrip) sendAlertNow(body);
  prevTrip = bits;
}


void handleAlertTest() {
  String body = boatName + " TEST\nIf you received this, email/text is working.\n";
  String r = sendAlertNow(body);
  server.send(200, "text/plain", r);
}

String cleanBoatName(const String& raw) {
  String s = raw;
  s.trim();
  String out = "";
  for (size_t i = 0; i < s.length() && out.length() < 32; i++) {
    char c = s[i];
    if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == ' ' || c == '-' || c == '_')
      out += c;
  }
  while (out.length() && (out[0] == ' ' || out[0] == '-' || out[0] == '_')) out.remove(0, 1);
  while (out.length() && (out[out.length()-1] == ' ' || out[out.length()-1] == '-')) out.remove(out.length()-1, 1);
  if (out.length() < 1) out = "LittleDipper";
  return out;
}

void keepHotspot() {
  IPAddress apIP(192, 168, 4, 1);
  WiFi.softAPConfig(apIP, apIP, IPAddress(255, 255, 255, 0));
  WiFi.softAP(boatName.c_str(), AP_PASS, 6, 0, 4);
  dns.stop();
  dns.start(53, "*", apIP);
}

bool staAuthOk(wifi_auth_mode_t a) {
  return a == WIFI_AUTH_OPEN || a == WIFI_AUTH_WPA_PSK || a == WIFI_AUTH_WPA2_PSK
      || a == WIFI_AUTH_WPA_WPA2_PSK || a == WIFI_AUTH_WPA3_PSK
      || a == WIFI_AUTH_WPA2_WPA3_PSK;
}

const char* authLabel(wifi_auth_mode_t a) {
  if (a == WIFI_AUTH_OPEN) return "open";
  if (a == WIFI_AUTH_WPA_PSK) return "WPA";
  if (a == WIFI_AUTH_WPA2_PSK) return "WPA2";
  if (a == WIFI_AUTH_WPA_WPA2_PSK) return "WPA/WPA2";
  if (a == WIFI_AUTH_WPA3_PSK) return "WPA3";
  if (a == WIFI_AUTH_WPA2_WPA3_PSK) return "WPA2/WPA3";
  return "other";
}

void startBoatWifi() {
  if (!staSsid.length()) { staState = "off"; staWhy = ""; return; }
  staState = "connecting";
  staWhy = "";
  staStartMs = millis();
  staTried = true;
  staJoinAt = 0;
  WiFi.mode(WIFI_AP_STA);
  delay(80);
  keepHotspot();
  WiFi.disconnect(false, false);
  delay(50);
  WiFi.begin(staSsid.c_str(), staPass.c_str());
  Serial.print("STA begin ");
  Serial.println(staSsid);
}

void refreshStaState() {
  if (!staSsid.length()) { staState = "off"; return; }
  wl_status_t s = WiFi.status();
  if (s == WL_CONNECTED) {
    staState = "connected";
    staWhy = "";
    return;
  }
  if (staState == "scanning") return;
  if (s == WL_NO_SSID_AVAIL) { staState = "failed"; staWhy = "name not found on 2.4 GHz"; return; }
  if (s == WL_CONNECT_FAILED) { staState = "failed"; staWhy = "password rejected"; return; }
  if (s == WL_CONNECTION_LOST) { staState = "failed"; staWhy = "connection lost"; return; }
  if (staStartMs && millis() - staStartMs > 18000 && s != WL_CONNECTED) {
    staState = "failed";
    if (!staWhy.length()) staWhy = "timed out";
    return;
  }
  if (staState != "failed") staState = "connecting";
}

void handleScan() {
  staState = "scanning";
  WiFi.mode(WIFI_AP_STA);
  delay(50);
  int n = WiFi.scanNetworks(false, false);
  String json = "[";
  int out = 0;
  for (int i = 0; i < n && out < 24; i++) {
    String ss = WiFi.SSID(i);
    int ch = WiFi.channel(i);
    wifi_auth_mode_t enc = WiFi.encryptionType(i);
    if (!ss.length()) continue;
    if (ch < 1 || ch > 14) continue;
    if (!staAuthOk(enc)) continue;
    ss.replace("\"", "");
    if (out) json += ",";
    json += "{\"ss\":\"" + ss + "\",\"rssi\":" + String(WiFi.RSSI(i)) +
            ",\"ch\":" + String(ch) + ",\"sec\":\"" + String(authLabel(enc)) + "\"}";
    out++;
  }
  json += "]";
  WiFi.scanDelete();
  keepHotspot();
  refreshStaState();
  server.send(200, "application/json", json);
}

void handleSta() {
  refreshStaState();
  String json = "{";
  json += "\"staState\":\"" + staState + "\"";
  json += ",\"boatName\":\"" + boatName + "\"";
  json += ",\"showFA\":" + String(showFuelAnalog ? "true" : "false");
  json += ",\"showFF\":" + String(showFuelFill ? "true" : "false");
  json += ",\"showTach\":" + String(showTach ? "true" : "false");
  json += ",\"showTempG\":" + String(showTempG ? "true" : "false");
  json += ",\"showOilG\":" + String(showOilG ? "true" : "false");
  json += ",\"showLA\":" + String(showLA ? "true" : "false");
  json += ",\"showRA\":" + String(showRA ? "true" : "false");
  json += ",\"showLD\":" + String(showLD ? "true" : "false");
  json += ",\"showRD\":" + String(showRD ? "true" : "false");
  json += ",\"staS\":\"" + staSsid + "\"";
  json += ",\"staOn\":" + String(WiFi.status() == WL_CONNECTED ? "true" : "false");
  json += ",\"staIp\":\"" + String(WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("-")) + "\"";
  json += ",\"staRssi\":" + String(WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0);
  json += ",\"staWhy\":\"" + staWhy + "\"";
  json += "}";
  server.send(200, "application/json", json);
}



void setupOta() {
  ArduinoOTA.setHostname("gauges");
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA
    .onStart([]() { Serial.println("OTA start"); })
    .onEnd([]() { Serial.println("OTA end"); })
    .onError([](ota_error_t e) { Serial.printf("OTA err %u\n", e); });
  ArduinoOTA.begin();
}

void handleUpdateFinish() {
  server.sendHeader("Connection", "close");
  if (Update.hasError()) server.send(200, "text/plain", "Update failed. Stay on UART if needed.");
  else server.send(200, "text/plain", "Update ok. Rebooting...");
  delay(800);
  if (!Update.hasError()) ESP.restart();
}

void handleUpdateUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    Serial.print("Update ");
    Serial.println(up.filename);
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (Update.write(up.buf, up.currentSize) != up.currentSize) Update.printError(Serial);
  } else if (up.status == UPLOAD_FILE_END) {
    if (Update.end(true)) Serial.printf("Update %u bytes\n", up.totalSize);
    else Update.printError(Serial);
  }
}

void handleRoot() { server.send_P(200, "text/html", PAGE); }

void handleSync() {
  if (server.hasArg("e")) {
    uint32_t e = (uint32_t)server.arg("e").toInt();
    epochOffsetMs = ((int64_t)e * 1000) - (int64_t)millis();
    haveClock = true;
  }
  server.send(200, "text/plain", "ok");
}

void handleCal() {
  const String tank = server.arg("t");
  const String kind = server.arg("k");
  const int ti = (tank == "R") ? 1 : 0;
  sampleAnalog();
  float v = (ti == 1) ? smVF2 : smVF1;
  if (kind == "P" || kind == "E" || kind == "F" || kind == "M" || kind == "A") {
    float h = (ti == 1) ? holdF2 : holdF1;
    if (v < FUEL_OFF_V && h >= FUEL_OFF_V) v = h;
  }
  char buf[180];
  if (kind == "E") {
    if (v < FUEL_OFF_V) { snprintf(buf, sizeof(buf), "Holley looks off (%.3f V). Key on.", v); }
    else {
      fuelN[ti] = 0;
      for (int i = 0; i < 8; i++) { fuelV[ti][i] = 0; fuelG[ti][i] = 0; }
      addFuelPoint(ti, v, 0);
      if (ti) FUEL_R_V_E = v; else FUEL_L_V_E = v;
      fuelMarkV[ti] = -1;
      savePrefs();
      snprintf(buf, sizeof(buf), "%s EMPTY reset: %.3f V = 0 gal. Next fills rebuild this tank.", ti ? "Right" : "Left", v);
    }
  } else if (kind == "F") {
    if (v < FUEL_OFF_V) snprintf(buf, sizeof(buf), "Holley looks off (%.3f V). Key on, tank full, then tap Full.", v);
    else {
      if (ti) FUEL_R_V_F = v; else FUEL_L_V_F = v;
      savePrefs();
      snprintf(buf, sizeof(buf), "%s FULL locked at %.3f V (Holley). Analog match uses this as F.", ti ? "Right" : "Left", v);
    }
  } else if (kind == "M") {
    if (v < FUEL_OFF_V) snprintf(buf, sizeof(buf), "Holley looks off (%.3f V). Key on, then mark.", v);
    else {
      fuelMarkV[ti] = v;
      snprintf(buf, sizeof(buf), "%s marked BEFORE add at %.3f V. Pump, then type gallons and tap Added.", ti ? "Right" : "Left", v);
    }
  } else if (kind == "A") {
    float gal = server.hasArg("g") ? server.arg("g").toFloat() : 0;
    if (gal < 0.5f) snprintf(buf, sizeof(buf), "Enter gallons added (0.5 or more).");
    else if (fuelMarkV[ti] < FUEL_OFF_V) snprintf(buf, sizeof(buf), "Tap About to add first, then pump, then Added.");
    else if (v < FUEL_OFF_V) snprintf(buf, sizeof(buf), "Holley looks off after fill (%.3f V).", v);
    else if (fuelN[ti] < 1) snprintf(buf, sizeof(buf), "Tap Empty reset on a dry tank first so 0 gal is known.");
    else {
      float before = fuelGallons(ti, fuelMarkV[ti]);
      if (before < 0) before = 0;
      addFuelPoint(ti, v, before + gal);
      if (ti) { if (v < FUEL_R_V_F) FUEL_R_V_F = v; } else { if (v < FUEL_L_V_F) FUEL_L_V_F = v; }
      fuelMarkV[ti] = -1;
      savePrefs();
      snprintf(buf, sizeof(buf), "%s +%.1f gal at %.3f V, now ~%.1f gal, %d points", ti ? "Right" : "Left", gal, v, before + gal, fuelN[ti]);
    }
  } else if (kind == "P") {
    float pct = server.arg("p").toFloat();
    if (v < FUEL_OFF_V) snprintf(buf, sizeof(buf), "Holley looks off (%.3f V). Key on.", v);
    else if (pct < 0 || pct > 100) snprintf(buf, sizeof(buf), "Type 0-100 from the Faria needle.");
    else {
      addCalPoint(v, pct, fuelPV[ti], fuelPP[ti], fuelPN[ti], 0.08f);
      savePrefs();
      snprintf(buf, sizeof(buf), "%s Faria %.0f%% locked at %.3f V (%d pts). Empty/fill still work.", ti?"Right":"Left", pct, v, fuelPN[ti]);
    }
  } else if (kind == "C") {
    fuelPN[ti] = 0;
    for (int i = 0; i < 8; i++) { fuelPV[ti][i] = 0; fuelPP[ti][i] = 0; }
    savePrefs();
    snprintf(buf, sizeof(buf), "%s Faria match points cleared. Empty/fill curve kept.", ti?"Right":"Left");
  } else if (kind == "TV") {
    float f = server.arg("p").toFloat();
    addCalPoint(smVT, f, tempVpt, tempFpt, tempN, 0.08f);
    savePrefs();
    snprintf(buf, sizeof(buf), "Temp point %.0f F at %.3f V (%d/8)", f, smVT, tempN);
  } else if (kind == "OV") {
    float p = server.arg("p").toFloat();
    addCalPoint(smVO, p, oilVpt, oilPpt, oilN, 0.08f);
    savePrefs();
    snprintf(buf, sizeof(buf), "Oil point %.0f psi at %.3f V (%d/8)", p, smVO, oilN);
  } else if (kind == "TC") {
    tempN = 0; for (int i = 0; i < 8; i++) { tempVpt[i] = 0; tempFpt[i] = 0; }
    savePrefs();
    snprintf(buf, sizeof(buf), "Temp curve cleared.");
  } else if (kind == "OC") {
    oilN = 0; for (int i = 0; i < 8; i++) { oilVpt[i] = 0; oilPpt[i] = 0; }
    savePrefs();
    snprintf(buf, sizeof(buf), "Oil curve cleared.");
  } else if (kind == "BM") {
    float meter = server.arg("p").toFloat();
    float raw = smVB;
    if (raw < 8.0f) snprintf(buf, sizeof(buf), "Board sees %.2f V. Wire the 5:1 to GPIO 8 first.", raw);
    else if (meter < 9.0f || meter > 16.5f) snprintf(buf, sizeof(buf), "Type the meter reading at the posts (about 9-16.5 V).");
    else {
      float s = meter / raw;
      if (s < 0.70f || s > 1.40f) snprintf(buf, sizeof(buf), "Match %.3f is too far off. Check the divider and meter.", s);
      else {
        battScale = s;
        savePrefs();
        snprintf(buf, sizeof(buf), "Matched. Meter %.2f V / board %.2f V = scale %.3f. Gauge now %.2f V.", meter, raw, battScale, raw * battScale);
      }
    }
  } else if (kind == "BC") {
    battScale = 1.0f;
    savePrefs();
    snprintf(buf, sizeof(buf), "Volt match cleared. Gauge uses raw 5:1 again (%.2f V).", smVB);
  } else snprintf(buf, sizeof(buf), "unknown");
  server.send(200, "text/plain", buf);
}

void handleCfg() {
  if (server.hasArg("temp")) ALARM_TEMP_F = server.arg("temp").toFloat();
  if (server.hasArg("oilLo")) ALARM_OIL_LO = server.arg("oilLo").toFloat();
  if (server.hasArg("oilHi")) ALARM_OIL_HI = server.arg("oilHi").toFloat();
  if (server.hasArg("rpm")) ALARM_RPM = server.arg("rpm").toFloat();
  if (server.hasArg("fuel")) ALARM_FUEL = server.arg("fuel").toFloat();
  if (server.hasArg("battLo")) ALARM_BATT_LO = server.arg("battLo").toFloat();
  if (server.hasArg("oilI")) OIL_INTERVAL_H = server.arg("oilI").toFloat();
  if (server.hasArg("oilReset")) hoursAtOil = hoursRunning;
  if (server.hasArg("ppr")) {
    float p = server.arg("ppr").toFloat();
    if (p >= 0.25f && p <= 32) TACH_PPR = p;
  }
  if (server.hasArg("laser")) addTachPoint(rpmRaw, server.arg("laser").toFloat());
  if (server.hasArg("curveClear")) { tachN = 0; for (int i = 0; i < 8; i++) { tachRaw[i] = 0; tachTrue[i] = 0; } }
  if (server.hasArg("tempFaria")) addCalPoint(smVT, server.arg("tempFaria").toFloat(), tempVpt, tempFpt, tempN, 0.08f);
  if (server.hasArg("tempClear")) { tempN = 0; for (int i = 0; i < 8; i++) { tempVpt[i] = 0; tempFpt[i] = 0; } }
  if (server.hasArg("oilFaria")) addCalPoint(smVO, server.arg("oilFaria").toFloat(), oilVpt, oilPpt, oilN, 0.08f);
  if (server.hasArg("oilClear")) { oilN = 0; for (int i = 0; i < 8; i++) { oilVpt[i] = 0; oilPpt[i] = 0; } }
  if (server.hasArg("staS")) staSsid = server.arg("staS");
  if (server.hasArg("staP")) staPass = server.arg("staP");
  if (server.hasArg("smH")) smtpHost = server.arg("smH");
  if (server.hasArg("smPo")) smtpPort = server.arg("smPo").toInt();
  if (server.hasArg("smU")) smtpUser = server.arg("smU");
  if (server.hasArg("smPw") && server.arg("smPw").length()) smtpPass = server.arg("smPw");
  if (server.hasArg("smF")) smtpFrom = server.arg("smF");
  if (server.hasArg("emTo")) emailTo = server.arg("emTo");
  if (server.hasArg("smsN")) smsNum = server.arg("smsN");
  if (server.hasArg("smsC")) smsCarrier = server.arg("smsC");
  if (server.hasArg("enEm")) sendEmailOn = server.arg("enEm") == "1";
  if (server.hasArg("enSm")) sendSmsOn = server.arg("enSm") == "1";
  if (server.hasArg("aeT")) alEnTemp = server.arg("aeT") == "1";
  if (server.hasArg("aeO")) alEnOil = server.arg("aeO") == "1";
  if (server.hasArg("aeR")) alEnRpm = server.arg("aeR") == "1";
  if (server.hasArg("aeF")) alEnFuel = server.arg("aeF") == "1";
  if (server.hasArg("aeH")) alEnHours = server.arg("aeH") == "1";
  if (server.hasArg("aeB")) alEnBox = server.arg("aeB") == "1";
  if (server.hasArg("aeV")) alEnBatt = server.arg("aeV") == "1";
  if (server.hasArg("showTach")) showTach = server.arg("showTach") == "1";
  if (server.hasArg("showTempG")) showTempG = server.arg("showTempG") == "1";
  if (server.hasArg("showOilG")) showOilG = server.arg("showOilG") == "1";
  if (server.hasArg("showBatt")) showBatt = server.arg("showBatt") == "1";
  if (server.hasArg("showLA")) showLA = server.arg("showLA") == "1";
  if (server.hasArg("showRA")) showRA = server.arg("showRA") == "1";
  if (server.hasArg("showLD")) showLD = server.arg("showLD") == "1";
  if (server.hasArg("showRD")) showRD = server.arg("showRD") == "1";
  showFuelAnalog = showLA || showRA;
  showFuelFill = showLD || showRD;
  if (server.hasArg("boatName")) {
    String n = cleanBoatName(server.arg("boatName"));
    if (n != boatName) {
      boatName = n;
      keepHotspot();
    }
  }
  if (server.hasArg("staGo")) startBoatWifi();
  if (server.hasArg("staForget")) {
    staSsid = ""; staPass = "";
    staState = "off"; staWhy = "";
    staJoinAt = 0; staTried = true;
    WiFi.disconnect(false, false);
    WiFi.mode(WIFI_AP);
    delay(50);
    keepHotspot();
  }
  if (server.hasArg("testMail")) lastAlertMsg = sendAlertNow(boatName + " TEST email");
  if (server.hasArg("testSms")) lastAlertMsg = sendAlertNow(boatName + " TEST text");

  if (server.args() > 0) savePrefs();
  String json = "{";
  json += "\"temp\":" + String(ALARM_TEMP_F, 0);
  json += ",\"oilLo\":" + String(ALARM_OIL_LO, 0);
  json += ",\"oilHi\":" + String(ALARM_OIL_HI, 0);
  json += ",\"rpm\":" + String(ALARM_RPM, 0);
  json += ",\"fuel\":" + String(ALARM_FUEL, 0);
  json += ",\"battLo\":" + String(ALARM_BATT_LO, 2);
  json += ",\"oilI\":" + String(OIL_INTERVAL_H, 0);
  json += ",\"hrs\":" + String(hoursRunning, 2);
  json += ",\"oilH\":" + String(hoursAtOil, 2);
  json += ",\"ppr\":" + String(TACH_PPR, 3);
  json += ",\"boatName\":\"" + boatName + "\"";
  json += ",\"showFA\":" + String(showFuelAnalog ? "true" : "false");
  json += ",\"showFF\":" + String(showFuelFill ? "true" : "false");
  json += ",\"showTach\":" + String(showTach ? "true" : "false");
  json += ",\"showTempG\":" + String(showTempG ? "true" : "false");
  json += ",\"showOilG\":" + String(showOilG ? "true" : "false");
  json += ",\"showBatt\":" + String(showBatt ? "true" : "false");
  json += ",\"showLA\":" + String(showLA ? "true" : "false");
  json += ",\"showRA\":" + String(showRA ? "true" : "false");
  json += ",\"showLD\":" + String(showLD ? "true" : "false");
  json += ",\"showRD\":" + String(showRD ? "true" : "false");
  json += ",\"pts\":[";
  for (int i = 0; i < tachN; i++) {
    if (i) json += ",";
    json += "{\"raw\":" + String(tachRaw[i], 0) + ",\"true\":" + String(tachTrue[i], 0) + "}";
  }
  json += "]";
  json += ",\"tempPts\":[";
  for (int i = 0; i < tempN; i++) {
    if (i) json += ",";
    json += "{\"v\":" + String(tempVpt[i], 3) + ",\"f\":" + String(tempFpt[i], 0) + "}";
  }
  json += "],\"oilPts\":[";
  for (int i = 0; i < oilN; i++) {
    if (i) json += ",";
    json += "{\"v\":" + String(oilVpt[i], 3) + ",\"p\":" + String(oilPpt[i], 0) + "}";
  }
  json += "]";
  json += ",\"vTemp\":" + String(smVT, 3) + ",\"vOil\":" + String(smVO, 3);
  refreshStaState();
  json += ",\"staS\":\"" + staSsid + "\"";
  json += ",\"staOn\":" + String(WiFi.status() == WL_CONNECTED ? "true" : "false");
  json += ",\"staIp\":\"" + String(WiFi.status()==WL_CONNECTED ? WiFi.localIP().toString() : String("-")) + "\"";
  json += ",\"staState\":\"" + staState + "\"";
  json += ",\"staWhy\":\"" + staWhy + "\"";
  json += ",\"staRssi\":" + String(WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0);
  json += ",\"smH\":\"" + smtpHost + "\"";
  json += ",\"smPo\":" + String(smtpPort);
  json += ",\"smU\":\"" + smtpUser + "\"";
  json += ",\"smF\":\"" + smtpFrom + "\"";
  json += ",\"emTo\":\"" + emailTo + "\"";
  json += ",\"smsN\":\"" + smsNum + "\"";
  json += ",\"smsC\":\"" + smsCarrier + "\"";
  json += ",\"enEm\":" + String(sendEmailOn ? "true" : "false");
  json += ",\"enSm\":" + String(sendSmsOn ? "true" : "false");
  json += ",\"aeT\":" + String(alEnTemp ? "true" : "false");
  json += ",\"aeO\":" + String(alEnOil ? "true" : "false");
  json += ",\"aeR\":" + String(alEnRpm ? "true" : "false");
  json += ",\"aeF\":" + String(alEnFuel ? "true" : "false");
  json += ",\"aeH\":" + String(alEnHours ? "true" : "false");
  json += ",\"aeB\":" + String(alEnBox ? "true" : "false");
  json += ",\"aeV\":" + String(alEnBatt ? "true" : "false");
  json += ",\"showFA\":" + String(showFuelAnalog ? "true" : "false");
  json += ",\"showFF\":" + String(showFuelFill ? "true" : "false");
  json += ",\"showTach\":" + String(showTach ? "true" : "false");
  json += ",\"showTempG\":" + String(showTempG ? "true" : "false");
  json += ",\"showOilG\":" + String(showOilG ? "true" : "false");
  json += ",\"showLA\":" + String(showLA ? "true" : "false");
  json += ",\"showRA\":" + String(showRA ? "true" : "false");
  json += ",\"showLD\":" + String(showLD ? "true" : "false");
  json += ",\"showRD\":" + String(showRD ? "true" : "false");
  json += ",\"lastAlert\":\"" + lastAlertMsg + "\"";
  json += "}";
  server.send(200, "application/json", json);
}

void handleData() {
  sampleAnalog();
  const float vT = smVT;
  const float vO = smVO;
  const float vF1 = (smVF1 >= FUEL_OFF_V) ? smVF1 : ((holdF1 >= FUEL_OFF_V) ? holdF1 : smVF1);
  const float vF2 = (smVF2 >= FUEL_OFF_V) ? smVF2 : ((holdF2 >= FUEL_OFF_V) ? holdF2 : smVF2);
  const float rpm = readRpm();
  const float tempF = applyAnalogCurve(vT, tempVpt, tempFpt, tempN, TEMP_V_LO, TEMP_V_HI, TEMP_F_LO, TEMP_F_HI);
  const float oilPsi = applyAnalogCurve(vO, oilVpt, oilPpt, oilN, OIL_V_LO, OIL_V_HI, OIL_PSI_LO, OIL_PSI_HI);
  float analog1 = fuelPercent(vF1, FUEL_L_V_E, FUEL_L_V_F);
  float analog2 = fuelPercent(vF2, FUEL_R_V_E, FUEL_R_V_F);
  if (fuelPN[0] > 0) analog1 = applyAnalogCurve(vF1, fuelPV[0], fuelPP[0], fuelPN[0], FUEL_L_V_E, FUEL_L_V_F, 0, 100);
  if (fuelPN[1] > 0) analog2 = applyAnalogCurve(vF2, fuelPV[1], fuelPP[1], fuelPN[1], FUEL_R_V_E, FUEL_R_V_F, 0, 100);
  const float two1 = fuelPercent(vF1, FUEL_L_V_E, FUEL_L_V_F);
  const float two2 = fuelPercent(vF2, FUEL_R_V_E, FUEL_R_V_F);
  const float gal1 = fuelGallons(0, vF1);
  const float gal2 = fuelGallons(1, vF2);
  const float fill1 = fuelPctFromCurve(gal1, 0, two1);
  const float fill2 = fuelPctFromCurve(gal2, 1, two2);
  const float fuel1 = showFuelAnalog ? analog1 : fill1;
  const float fuel2 = showFuelAnalog ? analog2 : fill2;
  lastTempF = tempF; lastOil = oilPsi; lastF1 = fuel1; lastF2 = fuel2;
  const bool running = rpm >= OIL_RUN_RPM;
  const bool aTemp = tempF >= ALARM_TEMP_F;
  const bool aOil = running && (oilPsi <= ALARM_OIL_LO || oilPsi >= ALARM_OIL_HI);
  const bool aRpm = rpm >= ALARM_RPM;
  const bool aFuelL = fuel1 > 0.5f && fuel1 <= ALARM_FUEL;
  const bool aFuelR = fuel2 > 0.5f && fuel2 <= ALARM_FUEL;
  const bool aHours = hoursRunning - hoursAtOil >= OIL_INTERVAL_H;
  const bool aBox = temperatureRead() >= 70;
  const float battV = smVB * battScale;
  const bool aBatt = (battV >= 6.0f && battV <= ALARM_BATT_LO);
  static bool pT=false,pO=false,pR=false,pFL=false,pFR=false,pH=false,pB=false,pV=false;
  if (aTemp && !pT) pushAl("temp", rpm, tempF, oilPsi);
  if (aOil && !pO) pushAl("oil", rpm, tempF, oilPsi);
  if (aRpm && !pR) pushAl("tach", rpm, tempF, oilPsi);
  if (aFuelL && !pFL) pushAl("fuel L", rpm, tempF, oilPsi);
  if (aFuelR && !pFR) pushAl("fuel R", rpm, tempF, oilPsi);
  if (aHours && !pH) pushAl("oil hrs", rpm, tempF, oilPsi);
  if (aBox && !pB) pushAl("box hot", rpm, tempF, oilPsi);
  if (aBatt && !pV) pushAl("batt low", rpm, battV, oilPsi);
  pT=aTemp; pO=aOil; pR=aRpm; pFL=aFuelL; pFR=aFuelR; pH=aHours; pB=aBox; pV=aBatt;
  const float galSum = gal1 + gal2;
  const uint32_t nowMs = millis();
  if (running) {
    if (lastGalMs && nowMs - lastGalMs >= 15000 && lastGalSum >= 0) {
      const float hrs = (nowMs - lastGalMs) / 3600000.0f;
      const float dgal = lastGalSum - galSum;
      if (hrs > 0 && dgal >= -0.2f && dgal < 40) {
        float g = dgal / hrs;
        if (g < 0) g = 0;
        liveGph = (liveGph > 0) ? (0.7f * liveGph + 0.3f * g) : g;
      }
    }
    lastGalSum = galSum;
    lastGalMs = nowMs;
    liveTteH = (liveGph >= 0.15f) ? (galSum / liveGph) : -1;
    if (!warmSeen) { warmSeen = true; warmStartMs = nowMs; warmStartF = tempF; }
    if (!warmDone) {
      warmSec = (nowMs - warmStartMs) / 1000;
      if (warmSec >= 30) warmSlope = (tempF - warmStartF) / (warmSec / 60.0f);
      if (tempF >= 160) warmDone = true;
    }
  }
  maybeLog(rpm, tempF, oilPsi, fuel1, fuel2);
  String json = "{";
  json += "\"rpm\":" + String(rpm, 0);
  json += ",\"rawRpm\":" + String(rpmRaw, 0);
  json += ",\"tempF\":" + String(tempF, 1);
  json += ",\"oilPsi\":" + String(oilPsi, 1);
  json += ",\"fuel1\":" + String(fuel1, 1);
  json += ",\"fuel2\":" + String(fuel2, 1);
  json += ",\"fuelA1\":" + String(analog1, 1);
  json += ",\"fuelA2\":" + String(analog2, 1);
  json += ",\"fuelF1\":" + String(fill1, 1);
  json += ",\"fuelF2\":" + String(fill2, 1);
  json += ",\"showFA\":" + String(showFuelAnalog ? "true" : "false");
  json += ",\"showFF\":" + String(showFuelFill ? "true" : "false");
  json += ",\"showTach\":" + String(showTach ? "true" : "false");
  json += ",\"showTempG\":" + String(showTempG ? "true" : "false");
  json += ",\"showOilG\":" + String(showOilG ? "true" : "false");
  json += ",\"showLA\":" + String(showLA ? "true" : "false");
  json += ",\"showRA\":" + String(showRA ? "true" : "false");
  json += ",\"showLD\":" + String(showLD ? "true" : "false");
  json += ",\"showRD\":" + String(showRD ? "true" : "false");
  json += ",\"gal1\":" + String(gal1, 2);
  json += ",\"gal2\":" + String(gal2, 2);
  json += ",\"vTemp\":" + String(vT, 3);
  json += ",\"vOil\":" + String(vO, 3);
  json += ",\"vFuel1\":" + String(vF1, 3);
  json += ",\"vFuel2\":" + String(vF2, 3);
  json += ",\"chipC\":" + String(temperatureRead(), 1);
  json += ",\"hours\":" + String(hoursRunning, 2);
  json += ",\"boatName\":\"" + boatName + "\"";
  json += ",\"showFA\":" + String(showFuelAnalog ? "true" : "false");
  json += ",\"showFF\":" + String(showFuelFill ? "true" : "false");
  json += ",\"showTach\":" + String(showTach ? "true" : "false");
  json += ",\"showTempG\":" + String(showTempG ? "true" : "false");
  json += ",\"showOilG\":" + String(showOilG ? "true" : "false");
  json += ",\"showLA\":" + String(showLA ? "true" : "false");
  json += ",\"showRA\":" + String(showRA ? "true" : "false");
  json += ",\"showLD\":" + String(showLD ? "true" : "false");
  json += ",\"showRD\":" + String(showRD ? "true" : "false");
  json += ",\"aTemp\":" + String(aTemp ? "true" : "false");
  json += ",\"aOil\":" + String(aOil ? "true" : "false");
  json += ",\"aRpm\":" + String(aRpm ? "true" : "false");
  json += ",\"aFuelL\":" + String(aFuelL ? "true" : "false");
  json += ",\"aFuelR\":" + String(aFuelR ? "true" : "false");
  json += ",\"aHours\":" + String(aHours ? "true" : "false");
  json += ",\"aBox\":" + String(aBox ? "true" : "false");
  json += ",\"aeT\":" + String(alEnTemp ? "true" : "false");
  json += ",\"aeO\":" + String(alEnOil ? "true" : "false");
  json += ",\"aeR\":" + String(alEnRpm ? "true" : "false");
  json += ",\"aeF\":" + String(alEnFuel ? "true" : "false");
  json += ",\"aeH\":" + String(alEnHours ? "true" : "false");
  json += ",\"aeB\":" + String(alEnBox ? "true" : "false");
  json += ",\"aeV\":" + String(alEnBatt ? "true" : "false");
  json += ",\"aBatt\":" + String(aBatt ? "true" : "false");
  json += ",\"battV\":" + String(battV, 2);
  json += ",\"battRaw\":" + String(smVB, 2);
  json += ",\"battScale\":" + String(battScale, 3);
  json += ",\"showBatt\":" + String(showBatt ? "true" : "false");
  json += ",\"gph\":" + String(liveGph, 2);
  json += ",\"tteH\":" + String(liveTteH, 2);
  json += ",\"gal1\":" + String(gal1, 2);
  json += ",\"gal2\":" + String(gal2, 2);
  json += ",\"warmSec\":" + String(warmSec);
  json += ",\"warmSlope\":" + String(warmSlope, 1);
  json += ",\"warmDone\":" + String(warmDone ? "true" : "false");
  json += ",\"warmStartF\":" + String(warmStartF, 0);
  json += ",\"alHist\":[";
  for (int i = 0; i < alHistN; i++) {
    if (i) json += ",";
    json += "{\"k\":\"" + String(alHist[i].kind) + "\",\"ms\":" + String(alHist[i].ms) +
            ",\"rpm\":" + String(alHist[i].rpm) + ",\"temp\":" + String(alHist[i].temp) +
            ",\"oil\":" + String(alHist[i].oil) + "}";
  }
  json += "]";
  json += "}";
  server.send(200, "application/json", json);
}

void handleAhist() {
  String json = "[";
  for (int i = 0; i < alHistN; i++) {
    if (i) json += ",";
    json += "\"";
    json += String(alHist[i].kind);
    json += "  rpm=";
    json += String(alHist[i].rpm);
    json += "  temp=";
    json += String(alHist[i].temp);
    json += "F  oil=";
    json += String(alHist[i].oil);
    json += "psi\"";
  }
  json += "]";
  server.send(200, "application/json", json);
}
void handleLogClear() {
  ringHead = 0;
  ringCount = 0;
  lastLogMs = 0;
  liveGph = 0; liveTteH = -1; lastGalSum = -1; lastGalMs = 0;
  warmSeen = false; warmDone = false; warmStartMs = 0; warmSec = 0; warmStartF = 0; warmSlope = 0;
  alHistN = 0;
  if (ffatOk) FFat.remove("/runlog.bin");
  server.send(200, "text/plain", "Diagnostics cleared. Fuel empty/fill and Faria match were kept.");
}

void handleLog() {
  String json = "[";
  int n = ringCount;
  int start = (ringHead - n + RING) % RING;
  for (int i = 0; i < n; i++) {
    const Sample& s = ring[(start + i) % RING];
    if (i) json += ",";
    json += "{\"t\":" + String(s.epoch) + ",\"rpm\":" + String(s.rpm) +
            ",\"tempF\":" + String(s.tempX10 / 10.0f, 1) +
            ",\"oilPsi\":" + String(s.oilX10 / 10.0f, 1) +
            ",\"fuelL\":" + String(s.fuelL) + ",\"fuelR\":" + String(s.fuelR) + "}";
  }
  json += "]";
  server.send(200, "application/json", json);
}

void handleCsv() {
  String csv = "epoch,rpm,temp_f,oil_psi,fuel_l_pct,fuel_r_pct\r\n";
  int n = ringCount;
  int start = (ringHead - n + RING) % RING;
  for (int i = 0; i < n; i++) {
    const Sample& s = ring[(start + i) % RING];
    csv += String(s.epoch) + "," + String(s.rpm) + "," + String(s.tempX10 / 10.0f, 1) + "," +
           String(s.oilX10 / 10.0f, 1) + "," + String(s.fuelL) + "," + String(s.fuelR) + "\r\n";
  }
  server.sendHeader("Content-Disposition", "attachment; filename=little-dipper.csv");
  server.send(200, "text/csv", csv);
}

void setup() {
  Serial.begin(115200);
  delay(400);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_TEMP, ADC_11db);
  analogSetPinAttenuation(PIN_OIL, ADC_11db);
  analogSetPinAttenuation(PIN_FUEL1, ADC_11db);
  analogSetPinAttenuation(PIN_FUEL2, ADC_11db);
  analogSetPinAttenuation(PIN_BATT, ADC_11db);
  pinMode(PIN_TACH, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_TACH), tachISR, FALLING);
  loadPrefs();
  ffatOk = FFat.begin(false);
  if (!ffatOk) ffatOk = FFat.begin(true);
  loadLog();
  WiFi.persistent(false);
  WiFi.setSleep(false);
  WiFi.mode(WIFI_AP);
  delay(50);
  IPAddress apIP(192, 168, 4, 1);
  WiFi.softAPConfig(apIP, apIP, IPAddress(255, 255, 255, 0));
  bool apOk = WiFi.softAP(boatName.c_str(), AP_PASS, 6, 0, 4);
  delay(250);
  dns.start(53, "*", apIP);
  MDNS.begin("gauges");
  MDNS.addService("http", "tcp", 80);
  nmeaUdp.begin(NMEA_PORT);
  Serial.print("AP ");
  Serial.print(boatName);
  Serial.print(apOk ? " UP  " : " FAILED  ");
  Serial.println(WiFi.softAPIP());
  Serial.print("Connect to ");
  Serial.print(boatName);
  Serial.println(" (use the AP password you set in AP_PASS) then http://192.168.4.1");
  if (staSsid.length()) {
    staJoinAt = millis() + 8000;
    Serial.print("STA will join later: ");
    Serial.println(staSsid);
  }
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/log", handleLog);
  server.on("/log.csv", handleCsv);
  server.on("/logclear", handleLogClear);
  server.on("/ahist", handleAhist);
  server.on("/sync", handleSync);
  server.on("/cal", handleCal);
  server.on("/cfg", handleCfg);
  server.on("/scan", handleScan);
  server.on("/sta", handleSta);
  server.on("/alerttest", handleAlertTest);
  server.on("/update", HTTP_POST, handleUpdateFinish, handleUpdateUpload);
  server.on("/generate_204", handleRoot);
  server.on("/hotspot-detect.html", handleRoot);
  server.onNotFound(handleRoot);
  server.begin();
  setupOta();
}

void thermalGuard() {
  /* Do not take Wi-Fi down. Chip temp warning is shown on the footer only. */
}

void loop() {
  dns.processNextRequest();
  server.handleClient();
  sendNmea();
  static uint32_t lastSample = 0;
  if (millis() - lastSample > 400) {
    lastSample = millis();
    readRpm();
    sampleAnalog();
    checkAlerts();
  }
  if (!staTried && staJoinAt && millis() >= staJoinAt && staSsid.length()) {
    startBoatWifi();
  }
  static uint32_t lastSta = 0;
  if (millis() - lastSta > 1000) {
    lastSta = millis();
    refreshStaState();
  }
  ArduinoOTA.handle();
}
