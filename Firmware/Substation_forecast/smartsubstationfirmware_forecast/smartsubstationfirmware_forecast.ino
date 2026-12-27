
#define USE_TLS 1                // 1 = WiFiClientSecure (HiveMQ cloud, port 8883)
#include "config.h"
static const char* NODE_ID   = "SubstationRTU01";
#define TZ_OFFSET_SEC 19800                

#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include <WiFi.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <sys/time.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#if USE_TLS
#include <WiFiClientSecure.h>
#endif
#include "forecaster.h"
#define T_FORECAST "substation/forecast"
static SubstationForecaster forecaster;
static ForecastResult fResult;
//pins
#define PIN_V     35
#define PIN_I0    34   // incomer
#define PIN_I1    32   // feeder 1
#define PIN_I2    33   // feeder 2
#define PIN_R1    26
#define PIN_R2    27
#define PIN_R3    14
#define PIN_R4    13
#define PIN_LED_WIFI  2
#define PIN_LED_FAULT 5     // optional external LED
#define PIN_LED_SOLAR 18    // optional external LED

#define T_TELE   "substation/telemetry"
#define T_FAULT  "substation/fault"
#define T_SOLAR  "substation/solar"
#define T_STATUS "substation/status"
#define T_CMD    "substation/command"
#define T_EVENT  "substation/event"
#define T_WAVE   "substation/wave"
#define T_SET    "substation/settings"
//const
#define MAINS_HZ      50.0f
#define V_NOM         230.0f
#define WIN_US        60000UL     
#define SWEEP_US      100UL       
#define MAX_N         700
#define REC_PTS       96          
#define REC_WIN       6           
#define EV_MAX        50
#define ZWIN          30
#define ZMIN          15
#define I_DEADBAND    0.03f       
#define INRUSH_MS     500         
#define INST_MULT     8.0f        
#define RESET_S       2.0f        
#define HEAL_DELAY_MS 100
#define HEAL_CONFIRM_MS 350
#define VAMP_MIN      60.0f       
#define VAMP_MAX      1400.0f
#define IAMP_MIN      2.0f       
static const float SQRT2 = 1.41421356f;

enum Mode      : uint8_t { M_BOOT, M_SETUP, M_CAL, M_RUN };
enum HealState : uint8_t { H_IDLE, H_WAIT, H_CONFIRM };
enum RecState  : uint8_t { REC_IDLE, REC_POST, REC_READY };
enum CmdType   : uint8_t { C_NONE, C_CAL, C_CALSKIP, C_CALRESET, C_OPEN, C_CLOSE,
                           C_TRIPALL, C_RESTORE, C_INJECT, C_INJOFF, C_RESETWH };

struct Cmd      { uint8_t type; int8_t feeder; float mult; bool stuck; };
struct Settings { float isF, tmsF, isI, tmsI, bulbW[3], zThr, injMult, solOnV, solOffV; };
struct Calib    { float kv; float ki[3]; float th[3]; uint8_t mode; };   // mode 0 none,1 estimated,2 full
struct Chan     { float V, I, P, pf; };
struct Feeder   { bool closed, tripped, bkrFail; uint32_t closeMs; char code[12]; };
struct Prot     { float acc; bool pick; int inst; };
struct Zdet     { float buf[ZWIN]; int n, idx, hits, frozen; float mean, sigma; bool alarm; };
struct Event    { uint32_t sec; uint16_t ms; char type[14]; char src[9]; float val; char txt[46]; };
struct Cplx     { float re, im; };
struct WinRes   { float vamp, vphi; float ire[3], iim[3]; float mean[4]; int mn[4], mx[4]; };
struct Avg      { float vamp; float ire[3], iim[3]; };
struct RecWin   { int16_t v[REC_PTS], i0[REC_PTS], i1[REC_PTS], i2[REC_PTS]; };
struct Solar    { float v, i, w; bool on, autoMode; };
struct Snap {
  Chan inc, f1, f2;
  float wh1, wh2;
  bool c1, c2, t1, t2, r4, transferred, zAlarm, anyFault;
  char fc1[12], fc2[12], mode[12];
  float acc1, acc2, accI, injMult, zMean, zSigma, healMs;
  int injF;
  uint8_t calMode;
};

static Settings cfg;
static Calib    cal;
static Cplx     idleI[3];
static Chan     ch[3];                 
static Feeder   fd[2];
static Prot     prot[3];               
static Zdet     zd[3];
static float    whF[2];
static volatile Mode modeId = M_BOOT;
static bool     r4On = false, transferred = false;
static float    healMs = 0;
static HealState healState = H_IDLE;
static uint32_t healT0 = 0, healT1 = 0;
static float    healI2before = 0;
static int      injF = 0;              
static float    injMult = 1.0f;
static bool     injStuck = false;
static WinRes   lastW;
static uint32_t lastWinUs = 0;

static int16_t  rawS[4][MAX_N];
static float    cosT[MAX_N], sinT[MAX_N];
static int      winN = 0;
static uint32_t winDurUs = 0;

static RecWin   recRing[REC_WIN], recFrozen[REC_WIN];
static int      recHead = 0, recCount = 0, recPostLeft = 0;
static volatile RecState recState = REC_IDLE;
static uint32_t recId = 0, recSec = 0, recDtUs = 625;
static uint16_t recMs = 0;
static char     recLabel[20] = "";

static Event    evRing[EV_MAX];
static volatile uint32_t evCount = 0;
static uint32_t evPublished = 0;
static portMUX_TYPE evMux   = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;
static Snap     snapShared;

static QueueHandle_t cmdQ;
static Solar    sol = {0, 0, 0, false, true};
static bool     inaOk = false;
static Adafruit_INA219 ina;
static Preferences prefs;

#if USE_TLS
static WiFiClientSecure netClient;
#else
static WiFiClient netClient;
#endif
static PubSubClient mqtt(netClient);

static bool  settingsDirty = true;
static float pSum[3] = {0, 0, 0};
static int   pCnt = 0;
static uint32_t zLast = 0;

static float wrapPi(float x) {
  while (x > PI)  x -= 2.0f * PI;
  while (x < -PI) x += 2.0f * PI;
  return x;
}
static float fin(float x) { return isfinite(x) ? x : 0.0f; }
static void relayWrite(int pin, bool on) { digitalWrite(pin, on ? LOW : HIGH); }   
static const char* modeName(Mode m) {
  switch (m) { case M_BOOT: return "BOOT"; case M_SETUP: return "SETUP"; case M_CAL: return "CALIBRATING"; default: return "RUN"; }
}
static const char* eventSeverity(const char* t) {
  if (!strcmp(t, "TRIP") || !strcmp(t, "BKR_FAIL") || !strcmp(t, "XFER_FAIL") || !strcmp(t, "CAL_FAIL")) return "CRITICAL";
  if (!strcmp(t, "PICKUP") || !strcmp(t, "ANOMALY") || !strcmp(t, "XFER_BLOCK") ||
      !strcmp(t, "VOLT_HIGH") || !strcmp(t, "VOLT_LOW")) return "WARNING";
  return "INFO";
}

static void logEvent(const char* type, const char* src, float val, const char* txt) {
  Event e;
  struct timeval tv; gettimeofday(&tv, nullptr);
  e.sec = (uint32_t)tv.tv_sec; e.ms = (uint16_t)(tv.tv_usec / 1000);
  strncpy(e.type, type, sizeof(e.type) - 1); e.type[sizeof(e.type) - 1] = 0;
  strncpy(e.src, src, sizeof(e.src) - 1);    e.src[sizeof(e.src) - 1] = 0;
  strncpy(e.txt, txt, sizeof(e.txt) - 1);    e.txt[sizeof(e.txt) - 1] = 0;
  e.val = fin(val);
  portENTER_CRITICAL(&evMux);
  evRing[evCount % EV_MAX] = e;
  evCount = evCount + 1;
  portEXIT_CRITICAL(&evMux);
  Serial.printf("[EVENT] %-10s %-4s %8.2f  %s\n", e.type, e.src, e.val, e.txt);
}

static void defaultSettings() {
  cfg.isF = 0.80f; cfg.tmsF = 0.10f; cfg.isI = 1.20f; cfg.tmsI = 0.25f;
  cfg.bulbW[0] = cfg.bulbW[1] = cfg.bulbW[2] = 60.0f;
  cfg.zThr = 3.0f; cfg.injMult = 4.0f; cfg.solOnV = 4.0f; cfg.solOffV = 3.0f;
}
static void defaultCal() {
  cal.kv = 0.70f;
  for (int i = 0; i < 3; i++) { cal.ki[i] = 0.0161f; cal.th[i] = 0.0f; }   
  cal.mode = 0;
}
static void saveSettings() {
  prefs.begin("rtu", false);
  prefs.putFloat("isF", cfg.isF);   prefs.putFloat("tmsF", cfg.tmsF);
  prefs.putFloat("isI", cfg.isI);   prefs.putFloat("tmsI", cfg.tmsI);
  prefs.putFloat("b1", cfg.bulbW[0]); prefs.putFloat("b2", cfg.bulbW[1]); prefs.putFloat("b3", cfg.bulbW[2]);
  prefs.putFloat("zThr", cfg.zThr); prefs.putFloat("inj", cfg.injMult);
  prefs.putFloat("solOn", cfg.solOnV); prefs.putFloat("solOff", cfg.solOffV);
  prefs.end();
}
static void saveCal() {
  prefs.begin("rtu", false);
  prefs.putFloat("kv", cal.kv);
  prefs.putFloat("ki0", cal.ki[0]); prefs.putFloat("ki1", cal.ki[1]); prefs.putFloat("ki2", cal.ki[2]);
  prefs.putFloat("th0", cal.th[0]); prefs.putFloat("th1", cal.th[1]); prefs.putFloat("th2", cal.th[2]);
  prefs.putUChar("calMode", cal.mode);
  prefs.end();
}
static void loadAll() {
  defaultSettings(); defaultCal();
  prefs.begin("rtu", false);
  cfg.isF = prefs.getFloat("isF", cfg.isF);   cfg.tmsF = prefs.getFloat("tmsF", cfg.tmsF);
  cfg.isI = prefs.getFloat("isI", cfg.isI);   cfg.tmsI = prefs.getFloat("tmsI", cfg.tmsI);
  cfg.bulbW[0] = prefs.getFloat("b1", cfg.bulbW[0]);
  cfg.bulbW[1] = prefs.getFloat("b2", cfg.bulbW[1]);
  cfg.bulbW[2] = prefs.getFloat("b3", cfg.bulbW[2]);
  cfg.zThr = prefs.getFloat("zThr", cfg.zThr); cfg.injMult = prefs.getFloat("inj", cfg.injMult);
  cfg.solOnV = prefs.getFloat("solOn", cfg.solOnV); cfg.solOffV = prefs.getFloat("solOff", cfg.solOffV);
  cal.kv = prefs.getFloat("kv", cal.kv);
  cal.ki[0] = prefs.getFloat("ki0", cal.ki[0]); cal.ki[1] = prefs.getFloat("ki1", cal.ki[1]); cal.ki[2] = prefs.getFloat("ki2", cal.ki[2]);
  cal.th[0] = prefs.getFloat("th0", cal.th[0]); cal.th[1] = prefs.getFloat("th1", cal.th[1]); cal.th[2] = prefs.getFloat("th2", cal.th[2]);
  cal.mode = prefs.getUChar("calMode", 0);
  prefs.end();
}
//z score
static void zPush(Zdet& d, float x) {
  d.buf[d.idx] = x; d.idx = (d.idx + 1) % ZWIN; if (d.n < ZWIN) d.n++;
}
static void zStats(Zdet& d) {
  if (d.n == 0) { d.mean = 0; d.sigma = 0; return; }
  float s = 0; for (int i = 0; i < d.n; i++) s += d.buf[i];
  d.mean = s / d.n;
  float v = 0; for (int i = 0; i < d.n; i++) { float t = d.buf[i] - d.mean; v += t * t; }
  d.sigma = sqrtf(v / d.n);
}
static void zReset(Zdet& d) { d.n = 0; d.idx = 0; d.hits = 0; d.frozen = 0; d.alarm = false; d.mean = 0; d.sigma = 0; }
static void zResetAll() { for (int i = 0; i < 3; i++) zReset(zd[i]); }

static bool zStep(Zdet& d, float x, float& zOut) {
  zOut = 0;
  if (d.n < ZMIN) { zPush(d, x); zStats(d); return false; }
  float floorS = fmaxf(2.0f, 0.03f * fabsf(d.mean));      
  float s = fmaxf(d.sigma, floorS);
  float z = fabsf(x - d.mean) / s; zOut = z;
  if (z > cfg.zThr) {
    d.hits++; d.frozen++;                                  
    if (d.frozen > 15) { zReset(d); zPush(d, x); zStats(d); return false; }   
  } else {
    d.hits = 0; d.frozen = 0; d.alarm = false;
    zPush(d, x); zStats(d);
  }
  if (d.hits >= 2 && !d.alarm) { d.alarm = true; return true; }
  return false;
}


static void acquireWindow() {
  uint32_t t0 = micros(), ts = t0; int n = 0;
  for (;;) {
    ts = micros();
    if (n >= MAX_N || (uint32_t)(ts - t0) >= WIN_US) break;
    rawS[0][n] = analogRead(PIN_V);
    rawS[1][n] = analogRead(PIN_I0);
    rawS[2][n] = analogRead(PIN_I1);
    rawS[3][n] = analogRead(PIN_I2);
    n++;
    while ((uint32_t)(micros() - ts) < SWEEP_US) { }
  }
  winN = n; winDurUs = ts - t0;
}

static void dftWindow(WinRes& w) {
  memset(&w, 0, sizeof(w));
  int n = winN;
  if (n < 40) return;
  float dt = (float)winDurUs * 1e-6f / (float)n;
  float th = 2.0f * PI * MAINS_HZ * dt;
  for (int k = 0; k < n; k++) { float a = (float)k * th; cosT[k] = cosf(a); sinT[k] = sinf(a); }
  float a[4], b[4];
  for (int c = 0; c < 4; c++) {
    long sum = 0; int mn = 4095, mx = 0;
    for (int k = 0; k < n; k++) { int v = rawS[c][k]; sum += v; if (v < mn) mn = v; if (v > mx) mx = v; }
    float mean = (float)sum / n, sa = 0, sb = 0;
    for (int k = 0; k < n; k++) { float x = (float)rawS[c][k] - mean; sa += x * cosT[k]; sb += x * sinT[k]; }
    a[c] = 2.0f * sa / n; b[c] = 2.0f * sb / n;
    w.mean[c] = mean; w.mn[c] = mn; w.mx[c] = mx;
  }
  float vre = a[0], vim = -b[0];
  w.vamp = hypotf(vre, vim);
  w.vphi = atan2f(vim, vre);
  float cp = cosf(w.vphi), sp = sinf(w.vphi);
  for (int c = 1; c < 4; c++) {                 
    float ire = a[c], iim = -b[c];
    w.ire[c - 1] = ire * cp + iim * sp;
    w.iim[c - 1] = iim * cp - ire * sp;
  }
}

static void measureAvg(int nWin, Avg& r) {
  memset(&r, 0, sizeof(r));
  for (int k = 0; k < nWin; k++) {
    acquireWindow(); WinRes w; dftWindow(w); lastW = w;
    r.vamp += w.vamp;
    for (int c = 0; c < 3; c++) { r.ire[c] += w.ire[c]; r.iim[c] += w.iim[c]; }
    vTaskDelay(1);
  }
  float inv = 1.0f / (float)nWin;
  r.vamp *= inv; for (int c = 0; c < 3; c++) { r.ire[c] *= inv; r.iim[c] *= inv; }
}

static void updateMeasurements(const WinRes& w, float dt) {
  float vrms = (w.vamp > 20.0f) ? w.vamp * cal.kv / SQRT2 : 0.0f;
  for (int c = 0; c < 3; c++) {
    float nr = w.ire[c] - idleI[c].re, ni = w.iim[c] - idleI[c].im;
    float amp = hypotf(nr, ni);
    float I = amp * cal.ki[c] / SQRT2;
    float pf = 1.0f;
    if (I < I_DEADBAND || vrms < 10.0f) { I = (I < I_DEADBAND) ? 0.0f : I; }
    else { float th = wrapPi(-atan2f(ni, nr) - cal.th[c]); pf = cosf(th); }
    ch[c].V = vrms; ch[c].I = I; ch[c].pf = pf; ch[c].P = vrms * I * pf;
  }
  whF[0] += ch[1].P * dt / 3600.0f;       
  whF[1] += ch[2].P * dt / 3600.0f;
}

//recorder
static int16_t clip16(float x) { if (x > 32000.0f) x = 32000.0f; if (x < -32000.0f) x = -32000.0f; return (int16_t)x; }

static void recWrite(const WinRes& w) {
  RecWin& r = recRing[recHead];
  int n = winN; if (n < 40) return;
  recDtUs = winDurUs / REC_PTS;
  float pol[3];                                   
  for (int c = 0; c < 3; c++) pol[c] = (cosf(cal.th[c]) < 0.0f) ? -1.0f : 1.0f;
  for (int k = 0; k < REC_PTS; k++) {
    int idx = (k * n) / REC_PTS;
    float v  = ((float)rawS[0][idx] - w.mean[0]) * cal.kv * 10.0f;                       
    float i0 = ((float)rawS[1][idx] - w.mean[1]) * cal.ki[0] * 100.0f * pol[0];          
    float i1 = ((float)rawS[2][idx] - w.mean[2]) * cal.ki[1] * 100.0f * pol[1];
    float i2 = ((float)rawS[3][idx] - w.mean[3]) * cal.ki[2] * 100.0f * pol[2];
    if (injF == 1 && fd[0].closed) { float ex = (injMult - 1.0f) * i1; i1 += ex; i0 += ex; }
    if (injF == 2 && fd[1].closed) { float ex = (injMult - 1.0f) * i2; i2 += ex; i0 += ex; }
    r.v[k] = clip16(v); r.i0[k] = clip16(i0); r.i1[k] = clip16(i1); r.i2[k] = clip16(i2);
  }
  recHead = (recHead + 1) % REC_WIN; if (recCount < REC_WIN) recCount++;
}
static void recTrigger(const char* label) {
  if (recState != REC_IDLE) return;
  struct timeval tv; gettimeofday(&tv, nullptr);
  recSec = (uint32_t)tv.tv_sec; recMs = (uint16_t)(tv.tv_usec / 1000);
  strncpy(recLabel, label, sizeof(recLabel) - 1); recLabel[sizeof(recLabel) - 1] = 0;
  recPostLeft = 4;               // decremented once at the end of this same window
  recState = REC_POST;
}
static void recAfterWindow() {
  if (recState != REC_POST) return;
  if (--recPostLeft <= 0) {
    for (int i = 0; i < REC_WIN; i++) recFrozen[i] = recRing[(recHead + i) % REC_WIN];
    recId++;
    recState = REC_READY;
  }
}
//relay
static void openFeeder(int fi, const char* code, bool isProtTrip) {
  relayWrite(fi ? PIN_R2 : PIN_R1, false);
  fd[fi].closed = false; fd[fi].tripped = isProtTrip;
  strncpy(fd[fi].code, code, 11); fd[fi].code[11] = 0;
  prot[fi].acc = 0; prot[fi].pick = false; prot[fi].inst = 0;
}
static void closeFeeder(int fi, const char* by) {
  if (fi == 0 && r4On) {                                   
    relayWrite(PIN_R4, false); r4On = false; transferred = false;
    logEvent("RESTORE", "F1", 0, "critical load returned to feeder 1");
  }
  relayWrite(fi ? PIN_R2 : PIN_R1, true);
  fd[fi].closed = true; fd[fi].tripped = false; fd[fi].bkrFail = false; fd[fi].code[0] = 0;
  fd[fi].closeMs = millis();
  prot[fi].acc = 0; prot[fi].pick = false; prot[fi].inst = 0;
  if (fi == 0) healState = H_IDLE;
  zResetAll();
  logEvent("CLOSE", fi ? "F2" : "F1", 0, by);
}
static void tripFeeder(int fi, const char* why, float I) {
  char txt[46]; snprintf(txt, sizeof(txt), "%s trip at %.2f A", why, I);
  if (injStuck && injF == fi + 1) {
    fd[fi].bkrFail = true;
    logEvent("BKR_FAIL", fi ? "F2" : "F1", I, "breaker failed (simulated), backup acts");
    recTrigger("breaker failure");
    return;
  }
  openFeeder(fi, why, true);
  if (injF == fi + 1) injF = 0;                            
  logEvent("TRIP", fi ? "F2" : "F1", I, txt);
  recTrigger(fi ? "F2 trip" : "F1 trip");
  zResetAll();
  if (fi == 0) { healState = H_WAIT; healT0 = millis(); }
}
static void tripAll(const char* why, float I, bool protection) {
  for (int fi = 0; fi < 2; fi++) if (fd[fi].closed) openFeeder(fi, why, protection);
  injF = 0; injStuck = false; healState = H_IDLE;
  if (protection) { logEvent("TRIP", "INC", I, "incomer backup trip, all feeders open"); recTrigger("incomer trip"); }
  else logEvent("OPEN", "INC", 0, "all feeders opened manually");
  zResetAll();
}

//idmt
static int idmtStep(Prot& p, float I, float Is, float tms, float dt, bool blocked, const char* src) {
  if (blocked) return 0;
  if (I > Is) {
    if (!p.pick) { p.pick = true; logEvent("PICKUP", src, I, "current above pickup, timer started"); }
    float d = expm1f(0.02f * logf(I / Is)); if (d < 1e-6f) d = 1e-6f;
    float top = tms * 0.14f / d; if (top < 0.02f) top = 0.02f;      
    p.acc += dt / top;
    if (I > INST_MULT * Is) p.inst++; else p.inst = 0;
    if (p.inst >= 2) return 2;
    if (p.acc >= 1.0f) return 1;
  } else {
    p.inst = 0;
    p.acc -= dt / RESET_S;
    if (p.acc <= 0) { p.acc = 0; if (p.pick) { p.pick = false; logEvent("DROPOUT", src, I, "current back below pickup"); } }
  }
  return 0;
}

static void protectionStep(float dt) {
  uint32_t now = millis();
  float If[2] = { ch[1].I, ch[2].I };
  if (injF > 0 && fd[injF - 1].closed) {                   
    int k = injF - 1;
    float exI = (injMult - 1.0f) * ch[k + 1].I, exP = (injMult - 1.0f) * ch[k + 1].P;
    ch[k + 1].I += exI; ch[0].I += exI; ch[k + 1].P += exP; ch[0].P += exP;
    If[k] = ch[k + 1].I;
  }
  bool blockedAny = false;
  for (int fi = 0; fi < 2; fi++) {
    if (!fd[fi].closed) { prot[fi].acc = 0; prot[fi].pick = false; prot[fi].inst = 0; continue; }
    bool blocked = (now - fd[fi].closeMs) < INRUSH_MS;
    if (blocked) blockedAny = true;
    int r = idmtStep(prot[fi], If[fi], cfg.isF, cfg.tmsF, dt, blocked, fi ? "F2" : "F1");
    if (r && !fd[fi].bkrFail) tripFeeder(fi, r == 2 ? "INST" : "IDMT", If[fi]);
  }
  int ri = idmtStep(prot[2], ch[0].I, cfg.isI, cfg.tmsI, dt, blockedAny, "INC");
  if (ri) tripAll(ri == 2 ? "INST" : "BACKUP", ch[0].I, true);
}

static void healStep(uint32_t now) {
  float b3I = cfg.bulbW[2] / V_NOM;
  if (healState == H_WAIT && (now - healT0) >= HEAL_DELAY_MS) {
    if (cfg.bulbW[2] <= 0) { healState = H_IDLE; return; }                     // no critical load fitted
    if (!(fd[1].closed && !fd[1].tripped)) {
      logEvent("XFER_BLOCK", "F2", 0, "feeder 2 not available"); healState = H_IDLE; return;
    }
    float i2 = ch[2].I;
    if (i2 + b3I > 0.9f * cfg.isF) {
      logEvent("XFER_BLOCK", "F2", i2, "no headroom on feeder 2"); healState = H_IDLE; return;
    }
    relayWrite(PIN_R4, true); r4On = true; fd[1].closeMs = now; zResetAll();
    healI2before = i2; healT1 = now;
    logEvent("TRANSFER", "F2", (float)(now - healT0), "critical load switched to feeder 2");
    healState = H_CONFIRM;
  } else if (healState == H_CONFIRM && (now - healT1) >= HEAL_CONFIRM_MS) {
    float rise = ch[2].I - healI2before;
    if (rise >= 0.5f * b3I) {
      transferred = true; healMs = (float)(now - healT0);
      logEvent("RESTORED", "F2", healMs, "supply restored to critical load");
    } else {
      relayWrite(PIN_R4, false); r4On = false;
      logEvent("XFER_FAIL", "F2", rise, "no current rise on F2, transfer undone");
    }
    healState = H_IDLE;
  }
}

static void anomalyStep(uint32_t now) {
  for (int c = 0; c < 3; c++) pSum[c] += ch[c].P;
  pCnt++;
  if (now - zLast < 2000) return;
  zLast = now;
  if (pCnt == 0) return;
  static const char* nm[3] = { "INC", "F1", "F2" };
  for (int c = 0; c < 3; c++) {
    float avg = pSum[c] / pCnt; pSum[c] = 0; float z;
    if (zStep(zd[c], avg, z)) logEvent("ANOMALY", nm[c], z, "power deviates from rolling baseline");
  }
  pCnt = 0;
}
static void voltStep(uint32_t now) {
  static uint32_t hiT = 0, loT = 0; static bool hiAl = false, loAl = false;
  float v = ch[0].V;
  if (v > 262.0f) { if (!hiT) hiT = now; if (!hiAl && now - hiT > 3000) { hiAl = true; logEvent("VOLT_HIGH", "INC", v, "over-voltage for 3 s"); } }
  else { hiT = 0; hiAl = false; }
  if (v > 50.0f && v < 185.0f) { if (!loT) loT = now; if (!loAl && now - loT > 3000) { loAl = true; logEvent("VOLT_LOW", "INC", v, "under-voltage for 3 s"); } }
  else { loT = 0; loAl = false; }
}

static void publishSnapshot() {
  Snap s; memset(&s, 0, sizeof(s));
  s.inc = ch[0]; s.f1 = ch[1]; s.f2 = ch[2];
  s.wh1 = whF[0]; s.wh2 = whF[1];
  s.c1 = fd[0].closed; s.c2 = fd[1].closed; s.t1 = fd[0].tripped; s.t2 = fd[1].tripped;
  strncpy(s.fc1, fd[0].code, 11); strncpy(s.fc2, fd[1].code, 11);
  s.acc1 = prot[0].acc; s.acc2 = prot[1].acc; s.accI = prot[2].acc;
  s.injMult = injF ? injMult : 1.0f; s.injF = injF;
  s.r4 = r4On; s.transferred = transferred; s.healMs = healMs; s.calMode = cal.mode;
  strncpy(s.mode, modeName(modeId), 11);
  s.zMean = zd[0].mean; s.zSigma = zd[0].sigma;
  s.zAlarm = zd[0].alarm || zd[1].alarm || zd[2].alarm;
  s.anyFault = fd[0].tripped || fd[1].tripped;
  portENTER_CRITICAL(&dataMux); snapShared = s; portEXIT_CRITICAL(&dataMux);
}
//calibrate
static void printSignalCheck(const WinRes& w) {
  static const char* nm[4] = { "V   ZMPT101B     GPIO35", "I0  incomer ACS712 GPIO34",
                               "I1  feeder1 ACS712 GPIO32", "I2  feeder2 ACS712 GPIO33" };
  Serial.println("---- SIGNAL CHECK (no multimeter needed) ----");
  for (int c = 0; c < 4; c++) {
    float mv = w.mean[c] * 3300.0f / 4095.0f, pp = (w.mx[c] - w.mn[c]) * 3300.0f / 4095.0f;
    const char* v = (mv < 900 || mv > 1700) ? "CHECK sensor 5V, divider, wiring (should sit near 1250 mV)" : "ok";
    Serial.printf("  %-26s mid %5.0f mV  swing %5.0f mV  %s\n", nm[c], mv, pp, v);
  }
  const char* vv = "ok";
  if (w.vamp < VAMP_MIN) vv = "NO MAINS SEEN: check ZMPT101B live/neutral and fuse";
  else if (w.vamp < 150) vv = "small: turn ZMPT101B trimpot clockwise a little";
  else if (w.vamp > 1100) vv = "too big: turn ZMPT101B trimpot anticlockwise a little";
  Serial.printf("  Voltage amplitude %.0f counts (good 150-1100)  %s\n", w.vamp, vv);
  Serial.println("---------------------------------------------");
}

static void waitMs(uint32_t ms) {
  uint32_t t = millis();
  while ((uint32_t)(millis() - t) < ms) { acquireWindow(); publishSnapshot(); vTaskDelay(1); }
}
static void startRun() {
  modeId = M_RUN;
  closeFeeder(0, "startup");
  waitMs(300);
  closeFeeder(1, "startup");
  zLast = millis();
}
static bool calFail(const char* why) {
  relayWrite(PIN_R1, false); relayWrite(PIN_R2, false); relayWrite(PIN_R4, false); r4On = false;
  fd[0].closed = fd[1].closed = false;
  logEvent("CAL_FAIL", "CAL", 0, why);
  Serial.printf(">>> CALIBRATION FAILED: %s\n>>> Fix the problem and type CAL again.\n", why);
  if (cal.mode > 0) { Serial.println(">>> Keeping the previous calibration and resuming protection."); startRun(); }
  else modeId = M_SETUP;
  return false;
}
static const char* acsGuess(float ki) {
  float s = 2.0f * 0.8059f / ki;      // sensor mV per amp, given the 10k/10k divider
  if (s > 150 && s < 230) return "looks like a 5 A module (185 mV/A)";
  if (s > 80 && s <= 150) return "looks like a 20 A module (100 mV/A)";
  if (s > 50 && s <= 80)  return "looks like a 30 A module (66 mV/A)";
  return "unusual sensitivity, check sensor type";
}

static bool calibrationRun() {
  modeId = M_CAL; injF = 0; injStuck = false; healState = H_IDLE;
  logEvent("CAL_START", "CAL", 0, "auto-calibration started");
  Serial.println("\n=== AUTO CALIBRATION ===  (do not touch the bulbs; ~15 s)");
  Serial.printf("Assumed: mains %.0f V, bulb1 %.0f W, bulb2 %.0f W\n", V_NOM, cfg.bulbW[0], cfg.bulbW[1]);
  relayWrite(PIN_R1, false); relayWrite(PIN_R2, false); relayWrite(PIN_R4, false);
  r4On = false; transferred = false; fd[0].closed = fd[1].closed = false;
  for (int i = 0; i < 2; i++) { fd[i].tripped = false; fd[i].code[0] = 0; fd[i].bkrFail = false; }
  waitMs(2000);

  Avg A0; measureAvg(16, A0);                                   
  printSignalCheck(lastW);
  if (A0.vamp < VAMP_MIN)  return calFail("no mains voltage seen on the ZMPT101B");
  if (A0.vamp > VAMP_MAX)  return calFail("ZMPT101B signal too large (turn trimpot anticlockwise)");
  float kv = V_NOM * SQRT2 / A0.vamp;
  Cplx idle[3];
  for (int c = 0; c < 3; c++) { idle[c].re = A0.ire[c]; idle[c].im = A0.iim[c]; }

 
  Serial.println("step 1/2: feeder 1 with bulb 1 only ...");
  relayWrite(PIN_R4, true); relayWrite(PIN_R1, true); relayWrite(PIN_R2, false);
  waitMs(2500);
  Avg A1; measureAvg(24, A1);
  float n0r = A1.ire[0] - idle[0].re, n0i = A1.iim[0] - idle[0].im;
  float n1r = A1.ire[1] - idle[1].re, n1i = A1.iim[1] - idle[1].im;
  float n2r = A1.ire[2] - idle[2].re, n2i = A1.iim[2] - idle[2].im;
  float amp0a = hypotf(n0r, n0i), amp1 = hypotf(n1r, n1i), amp2x = hypotf(n2r, n2i);
  if (amp1 < IAMP_MIN) return calFail("no current seen on feeder 1 (check bulb 1, relay R1, feeder-1 ACS712 and its divider)");
  if (amp0a < IAMP_MIN) return calFail("no current seen on incomer ACS712 (check its wiring and divider)");
  if (amp2x > 0.4f * amp1) Serial.println("  warning: feeder-2 sensor sees current while feeder 2 is open; check wiring");
  float I1exp = cfg.bulbW[0] / V_NOM;
  float ki1 = I1exp * SQRT2 / amp1, ki0a = I1exp * SQRT2 / amp0a;
  float th1 = -atan2f(n1i, n1r), th0a = -atan2f(n0i, n0r);

  Serial.println("step 2/2: feeder 2 with bulb 2 only ...");
  relayWrite(PIN_R1, false); relayWrite(PIN_R4, false); relayWrite(PIN_R2, true);
  waitMs(2500);
  Avg A2; measureAvg(24, A2);
  float m0r = A2.ire[0] - idle[0].re, m0i = A2.iim[0] - idle[0].im;
  float m2r = A2.ire[2] - idle[2].re, m2i = A2.iim[2] - idle[2].im;
  float amp0b = hypotf(m0r, m0i), amp2 = hypotf(m2r, m2i);
  if (amp2 < IAMP_MIN) return calFail("no current seen on feeder 2 (check bulb 2, relay R2, feeder-2 ACS712 and its divider)");
  float I2exp = cfg.bulbW[1] / V_NOM;
  float ki2 = I2exp * SQRT2 / amp2, ki0b = I2exp * SQRT2 / amp0b;
  float th2 = -atan2f(m2i, m2r), th0b = -atan2f(m0i, m0r);

  relayWrite(PIN_R2, false);
  cal.kv = kv;
  cal.ki[0] = 0.5f * (ki0a + ki0b); cal.ki[1] = ki1; cal.ki[2] = ki2;
  cal.th[0] = atan2f(sinf(th0a) + sinf(th0b), cosf(th0a) + cosf(th0b)); cal.th[1] = th1; cal.th[2] = th2;
  cal.mode = 2;
  for (int c = 0; c < 3; c++) idleI[c] = idle[c];
  saveCal();

  Serial.println("\n>>> CALIBRATION OK");
  Serial.printf("  voltage scale %.4f V/count (mains assumed %.0f V)\n", cal.kv, V_NOM);
  Serial.printf("  incomer  %.5f A/count  phase %.1f deg   %s\n", cal.ki[0], cal.th[0] * 57.2958f, acsGuess(cal.ki[0]));
  Serial.printf("  feeder 1 %.5f A/count  phase %.1f deg   %s\n", cal.ki[1], cal.th[1] * 57.2958f, acsGuess(cal.ki[1]));
  Serial.printf("  feeder 2 %.5f A/count  phase %.1f deg   %s\n", cal.ki[2], cal.th[2] * 57.2958f, acsGuess(cal.ki[2]));
  Serial.println("  accuracy is limited by the bulb wattage (+-5..10 %) and the 230 V assumption");
  logEvent("CAL_OK", "CAL", cal.ki[1], "calibration saved");
  startRun();
  return true;
}

static void calSkip() {
  modeId = M_CAL;
  relayWrite(PIN_R1, false); relayWrite(PIN_R2, false); relayWrite(PIN_R4, false);
  fd[0].closed = fd[1].closed = false; r4On = false;
  waitMs(1500);
  Avg A0; measureAvg(16, A0);
  printSignalCheck(lastW);
  if (A0.vamp < VAMP_MIN) { calFail("no mains voltage seen on the ZMPT101B"); return; }
  cal.kv = V_NOM * SQRT2 / A0.vamp;
  for (int c = 0; c < 3; c++) { cal.ki[c] = 0.0161f; cal.th[c] = 0.0f; idleI[c].re = A0.ire[c]; idleI[c].im = A0.iim[c]; }
  cal.mode = 1; saveCal();
  logEvent("CAL_OK", "CAL", 0, "ESTIMATED calibration (20 A module assumed)");
  Serial.println(">>> Using ESTIMATED current scale (20 A modules assumed). Currents may be off. Type CAL for a proper one.");
  startRun();
}

static void handleCmd(const Cmd& c) {
  switch (c.type) {
    case C_CAL:      calibrationRun(); break;
    case C_CALSKIP:  calSkip(); break;
    case C_CALRESET:
      cal.mode = 0; saveCal(); tripAll("RESET", 0, false); modeId = M_SETUP;
      logEvent("CAL_RESET", "CAL", 0, "calibration erased"); break;
    case C_OPEN:
      if (modeId == M_RUN && fd[c.feeder].closed) {
        openFeeder(c.feeder, "MANUAL", false); zResetAll();
        logEvent("OPEN", c.feeder ? "F2" : "F1", 0, "opened by operator");
      } break;
    case C_CLOSE:
      if (modeId == M_RUN && !fd[c.feeder].closed) closeFeeder(c.feeder, "closed by operator");
      break;
    case C_TRIPALL:  if (modeId == M_RUN) tripAll("MANUAL", 0, false); break;
    case C_RESTORE:
      if (modeId == M_RUN) {
        injF = 0; injStuck = false;
        if (!fd[0].closed) closeFeeder(0, "restore command");
        else if (r4On) { relayWrite(PIN_R4, false); r4On = false; transferred = false;
                         logEvent("RESTORE", "F1", 0, "critical load returned to feeder 1"); }
        if (!fd[1].closed) closeFeeder(1, "restore command");
      } break;
    case C_INJECT:
      if (modeId == M_RUN) {
        injF = c.feeder + 1; injMult = (c.mult > 1.0f) ? c.mult : cfg.injMult; injStuck = c.stuck;
        char t[46]; snprintf(t, sizeof(t), "x%.1f TEST fault on F%d%s", injMult, injF, injStuck ? " breaker stuck" : "");
        logEvent("INJECT", injF == 1 ? "F1" : "F2", injMult, t);
      } break;
    case C_INJOFF:   injF = 0; injStuck = false; logEvent("INJECT_OFF", "TEST", 0, "test fault removed"); break;
    case C_RESETWH:  whF[0] = whF[1] = 0; break;
    default: break;
  }
}

static void protInit() {
  relayWrite(PIN_R1, false); relayWrite(PIN_R2, false); relayWrite(PIN_R4, false);
  memset(ch, 0, sizeof(ch)); memset(fd, 0, sizeof(fd)); memset(prot, 0, sizeof(prot));
  memset(idleI, 0, sizeof(idleI)); memset(&snapShared, 0, sizeof(snapShared));
  for (int i = 0; i < 3; i++) zReset(zd[i]);
  modeId = M_BOOT;
  waitMs(1500);                                         
  Avg A0; measureAvg(16, A0);
  if (A0.vamp > VAMP_MIN) for (int c = 0; c < 3; c++) { idleI[c].re = A0.ire[c]; idleI[c].im = A0.iim[c]; }
  Serial.printf("Sampling: %d samples per 60 ms window (%.0f per mains cycle)\n", winN, winN / 3.0f);
  printSignalCheck(lastW);
  logEvent("BOOT", "RTU", 0, "protection task started");
  if (cal.mode > 0) { Serial.printf("Saved calibration found (mode %d). Starting protection.\n", cal.mode); startRun(); }
  else {
    modeId = M_SETUP;
    Serial.println("\n>>> NOT CALIBRATED. Fit all three bulbs, mains ON, then type:  CAL");
  }
  lastWinUs = micros();
}

static void protLoopOnce() {
  Cmd c;
  while (xQueueReceive(cmdQ, &c, 0) == pdTRUE) handleCmd(c);
  acquireWindow();
  WinRes w; dftWindow(w); lastW = w;
  uint32_t nowUs = micros();
  float dt = (float)(uint32_t)(nowUs - lastWinUs) * 1e-6f; lastWinUs = nowUs;
  if (dt < 0.03f) dt = 0.03f;
  if (dt > 0.25f) dt = 0.25f;
  if (modeId == M_RUN || modeId == M_SETUP) updateMeasurements(w, dt);
  recWrite(w);
  uint32_t now = millis();
  if (modeId == M_RUN) { protectionStep(dt); healStep(now); anomalyStep(now); voltStep(now); }
  recAfterWindow();
  publishSnapshot();
  if (modeId == M_RUN) {
    bool hasActiveFault = (injF > 0) || fd[0].tripped || fd[1].tripped || fd[0].bkrFail || fd[1].bkrFail;
    forecaster.sampleCurrentPower(ch[0].P, hasActiveFault);
  }
  vTaskDelay(1);
}
static void protTask(void*) { protInit(); for (;;) protLoopOnce(); }

static bool jsonStr(const char* js, const char* key, char* out, size_t n) {
  char pat[24]; snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char* p = strstr(js, pat); if (!p) return false;
  p += strlen(pat); while (*p == ' ' || *p == ':') p++;
  size_t i = 0;
  if (*p == '"') { p++; while (*p && *p != '"' && i < n - 1) out[i++] = *p++; }
  else { while (*p && *p != ',' && *p != '}' && *p != ' ' && i < n - 1) out[i++] = *p++; }
  out[i] = 0; return i > 0;
}
static bool jsonNum(const char* js, const char* key, float& v) { char t[24]; if (!jsonStr(js, key, t, sizeof(t))) return false; v = (float)atof(t); return true; }
static bool jsonBool(const char* js, const char* key, bool& v) { char t[12]; if (!jsonStr(js, key, t, sizeof(t))) return false; v = (!strcmp(t, "true") || !strcmp(t, "1")); return true; }

static void sendCmd(uint8_t type, int fdr, float mult, bool stuck) {
  Cmd c; c.type = type; c.feeder = (int8_t)fdr; c.mult = mult; c.stuck = stuck;
  xQueueSend(cmdQ, &c, 0);
}

static void showSettings() {
  Serial.printf("  IS_F=%.2f A  TMS_F=%.2f | IS_I=%.2f A  TMS_I=%.2f | INJ_MULT=%.1f\n", cfg.isF, cfg.tmsF, cfg.isI, cfg.tmsI, cfg.injMult);
  Serial.printf("  BULB1_W=%.0f  BULB2_W=%.0f  BULB3_W=%.0f (0 = no critical bulb) | Z_THR=%.1f | SOLAR_ON_V=%.1f SOLAR_OFF_V=%.1f\n",
                cfg.bulbW[0], cfg.bulbW[1], cfg.bulbW[2], cfg.zThr, cfg.solOnV, cfg.solOffV);
}
static bool applySetting(const char* keyIn, float v) {
  char k[16]; size_t i = 0; for (; keyIn[i] && i < sizeof(k) - 1; i++) k[i] = (char)toupper((unsigned char)keyIn[i]); k[i] = 0;
  if      (!strcmp(k, "IS_F"))       cfg.isF = v;
  else if (!strcmp(k, "TMS_F"))      cfg.tmsF = v;
  else if (!strcmp(k, "IS_I"))       cfg.isI = v;
  else if (!strcmp(k, "TMS_I"))      cfg.tmsI = v;
  else if (!strcmp(k, "BULB1_W"))    cfg.bulbW[0] = v;
  else if (!strcmp(k, "BULB2_W"))    cfg.bulbW[1] = v;
  else if (!strcmp(k, "BULB3_W"))    cfg.bulbW[2] = v;
  else if (!strcmp(k, "Z_THR"))      cfg.zThr = v;
  else if (!strcmp(k, "INJ_MULT"))   cfg.injMult = v;
  else if (!strcmp(k, "SOLAR_ON_V")) cfg.solOnV = v;
  else if (!strcmp(k, "SOLAR_OFF_V")) cfg.solOffV = v;
  else { Serial.println("unknown setting (type SHOW)"); return false; }
  saveSettings(); showSettings(); settingsDirty = true; return true;
}

static void printHelp() {
  Serial.println(
    "\nCOMMANDS (type then Enter)\n"
    "  CAL                 auto-calibrate with the bulbs (needs mains ON)\n"
    "  CALSKIP             skip calibration, use estimates\n"
    "  CALRESET            erase calibration\n"
    "  STATUS / SHOW       live values / settings\n"
    "  INJECT 1 [x] [STUCK] software test fault on feeder 1 (x = multiplier, default 4)\n"
    "  INJECT 2 [x]        same on feeder 2      INJECT OFF  remove it\n"
    "  RESTORE             close feeders again after a trip\n"
    "  OPEN 1|2  CLOSE 1|2 operate a feeder     TRIPALL  open both\n"
    "  SET <KEY> <VALUE>   IS_F TMS_F IS_I TMS_I BULB1_W BULB2_W BULB3_W Z_THR INJ_MULT SOLAR_ON_V SOLAR_OFF_V\n"
    "  RESETWH             zero the energy counters\n");
}

static void printStatus() {
  Snap s; portENTER_CRITICAL(&dataMux); s = snapShared; portEXIT_CRITICAL(&dataMux);
  Serial.printf("[%s] V=%.1f | INC %.2fA %.0fW pf%.2f | F1 %.2fA %.0fW %s acc%.2f | F2 %.2fA %.0fW %s acc%.2f | R4 %s | solar %.2fV %s\n",
    s.mode, s.inc.V, s.inc.I, s.inc.P, s.inc.pf, s.f1.I, s.f1.P, s.c1 ? "CLOSED" : "OPEN", s.acc1,
    s.f2.I, s.f2.P, s.c2 ? "CLOSED" : "OPEN", s.acc2, s.r4 ? "ON(F2)" : "off", sol.v, sol.on ? "LOADED" : "idle");
}

static void handleLine(char* line) {
  for (char* p = line; *p; ++p) *p = (char)toupper((unsigned char)*p);
  char* tok[4]; int nt = 0; char* sp = nullptr;
  char* t = strtok_r(line, " \t\r\n", &sp);
  while (t && nt < 4) { tok[nt++] = t; t = strtok_r(nullptr, " \t\r\n", &sp); }
  if (nt == 0) return;
  if      (!strcmp(tok[0], "HELP")) printHelp();
  else if (!strcmp(tok[0], "CAL")) sendCmd(C_CAL, 0, 0, false);
  else if (!strcmp(tok[0], "CALSKIP")) sendCmd(C_CALSKIP, 0, 0, false);
  else if (!strcmp(tok[0], "CALRESET")) sendCmd(C_CALRESET, 0, 0, false);
  else if (!strcmp(tok[0], "STATUS")) printStatus();
  else if (!strcmp(tok[0], "SHOW")) showSettings();
  else if (!strcmp(tok[0], "TRIPALL")) sendCmd(C_TRIPALL, 0, 0, false);
  else if (!strcmp(tok[0], "RESTORE")) sendCmd(C_RESTORE, 0, 0, false);
  else if (!strcmp(tok[0], "RESETWH")) sendCmd(C_RESETWH, 0, 0, false);
  else if ((!strcmp(tok[0], "OPEN") || !strcmp(tok[0], "CLOSE")) && nt >= 2) {
    int f = atoi(tok[1]); if (f < 1 || f > 2) { Serial.println("feeder must be 1 or 2"); return; }
    sendCmd(!strcmp(tok[0], "OPEN") ? C_OPEN : C_CLOSE, f - 1, 0, false);
  }
  else if (!strcmp(tok[0], "INJECT") && nt >= 2) {
    if (!strcmp(tok[1], "OFF")) { sendCmd(C_INJOFF, 0, 0, false); return; }
    int f = atoi(tok[1]); if (f < 1 || f > 2) { Serial.println("feeder must be 1 or 2"); return; }
    float m = 0; bool stuck = false;
    for (int i = 2; i < nt; i++) { if (!strcmp(tok[i], "STUCK")) stuck = true; else m = (float)atof(tok[i]); }
    sendCmd(C_INJECT, f - 1, m, stuck);
  }
  else if (!strcmp(tok[0], "SET") && nt >= 3) applySetting(tok[1], (float)atof(tok[2]));
  else Serial.println("unknown command, type HELP");
}

static void serialPoll() {
  static char buf[64]; static int n = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') { if (n > 0) { buf[n] = 0; handleLine(buf); n = 0; } }
    else if (n < (int)sizeof(buf) - 1) buf[n++] = c;
  }
}

static void onMqtt(char* topic, byte* payload, unsigned int len) {
  static char buf[256];
  if (len >= sizeof(buf)) len = sizeof(buf) - 1;
  memcpy(buf, payload, len); buf[len] = 0;
  char cmd[20]; if (!jsonStr(buf, "cmd", cmd, sizeof(cmd))) return;
  for (char* p = cmd; *p; ++p) *p = (char)toupper((unsigned char)*p);
  if (!strcmp(cmd, "RELAY")) {                                  // old dashboard toggles
    char tg[12]; bool st = false; jsonStr(buf, "target", tg, sizeof(tg)); jsonBool(buf, "state", st);
    if (!strcmp(tg, "feeder1")) sendCmd(st ? C_CLOSE : C_OPEN, 0, 0, false);
    else if (!strcmp(tg, "feeder2")) sendCmd(st ? C_CLOSE : C_OPEN, 1, 0, false);
    else if (!strcmp(tg, "solar")) { sol.autoMode = false; relayWrite(PIN_R3, st); sol.on = st; }
  }
  else if (!strcmp(cmd, "TRIP_ALL"))      sendCmd(C_TRIPALL, 0, 0, false);
  else if (!strcmp(cmd, "RESTORE_ALL") || !strcmp(cmd, "RESTORE")) sendCmd(C_RESTORE, 0, 0, false);
  else if (!strcmp(cmd, "RESET_ENERGY"))  sendCmd(C_RESETWH, 0, 0, false);
  else if (!strcmp(cmd, "CAL") || !strcmp(cmd, "CAL_AUTO")) sendCmd(C_CAL, 0, 0, false);
  else if (!strcmp(cmd, "CAL_SKIP"))      sendCmd(C_CALSKIP, 0, 0, false);
  else if (!strcmp(cmd, "CAL_RESET"))     sendCmd(C_CALRESET, 0, 0, false);
  else if (!strcmp(cmd, "INJECT_OFF"))    sendCmd(C_INJOFF, 0, 0, false);
  else if (!strcmp(cmd, "SOLAR_AUTO"))    sol.autoMode = true;
  else if (!strcmp(cmd, "EMU_ON"))        forecaster.emulatorActive = true;
  else if (!strcmp(cmd, "EMU_OFF"))       forecaster.emulatorActive = false;
  else if (!strcmp(cmd, "COMP_ON"))       forecaster.setMode(true);
  else if (!strcmp(cmd, "COMP_OFF"))      forecaster.setMode(false);
  else if (!strcmp(cmd, "INJECT")) {
    float f = 1, m = 0; bool stuck = false; jsonNum(buf, "feeder", f); jsonNum(buf, "mult", m); jsonBool(buf, "stuck", stuck);
    int fi = (int)f; if (fi < 1 || fi > 2) return;
    sendCmd(C_INJECT, fi - 1, m, stuck);
  }
  else if (!strcmp(cmd, "SET")) { char k[16]; float v; if (jsonStr(buf, "key", k, sizeof(k)) && jsonNum(buf, "val", v)) applySetting(k, v); }
  else if (!strcmp(cmd, "TIME")) {
    float t; if (jsonNum(buf, "t", t) && time(nullptr) < 1700000000) { struct timeval tv; tv.tv_sec = (time_t)t; tv.tv_usec = 0; settimeofday(&tv, nullptr); }
  }
}

static bool mqttConnect() {
  char will[96]; snprintf(will, sizeof(will), "{\"node\":\"%s\",\"status\":\"OFFLINE\"}", NODE_ID);
  bool ok = MQTT_USER[0] ? mqtt.connect(NODE_ID, MQTT_USER, MQTT_PASS, T_STATUS, 1, true, will)
                         : mqtt.connect(NODE_ID, T_STATUS, 1, true, will);
  if (ok) {
    mqtt.subscribe(T_CMD);
    char st[120]; snprintf(st, sizeof(st), "{\"node\":\"%s\",\"status\":\"ONLINE\",\"ip\":\"%s\"}", NODE_ID, WiFi.localIP().toString().c_str());
    mqtt.publish(T_STATUS, st, true);
    Serial.println("[MQTT] connected");
    settingsDirty = true;
  }
  return ok;
}

static void publishTelemetry() {
  Snap s; portENTER_CRITICAL(&dataMux); s = snapShared; portEXIT_CRITICAL(&dataMux);
  static char buf[1100];
  struct timeval tv; gettimeofday(&tv, nullptr);
  snprintf(buf, sizeof(buf),
    "{\"ts\":%lu,\"t\":%lu,\"node\":\"%s\",\"rssi\":%d,\"mode\":\"%s\",\"cal\":%u,"
    "\"ai_anomaly\":%s,\"ai_mean\":%.1f,\"ai_sigma\":%.1f,\"global_fault\":%s,"
    "\"incomer\":{\"v\":%.1f,\"i\":%.3f,\"w\":%.1f,\"pf\":%.2f},"
    "\"feeder1\":{\"v\":%.1f,\"i\":%.3f,\"w\":%.1f,\"pf\":%.2f,\"wh\":%.2f,\"relay\":%s,\"fault\":%s,\"fault_code\":\"%s\",\"idmt\":%.2f},"
    "\"feeder2\":{\"v\":%.1f,\"i\":%.3f,\"w\":%.1f,\"pf\":%.2f,\"wh\":%.2f,\"relay\":%s,\"fault\":%s,\"fault_code\":\"%s\",\"idmt\":%.2f},"
    "\"idmt_inc\":%.2f,\"r4\":%s,\"transferred\":%s,\"heal_ms\":%.0f,\"inject\":%d,\"inj_mult\":%.1f}",
    (unsigned long)millis(), (unsigned long)tv.tv_sec, NODE_ID, (int)WiFi.RSSI(), s.mode, (unsigned)s.calMode,
    s.zAlarm ? "true" : "false", fin(s.zMean), fin(s.zSigma), s.anyFault ? "true" : "false",
    fin(s.inc.V), fin(s.inc.I), fin(s.inc.P), fin(s.inc.pf),
    fin(s.inc.V), fin(s.f1.I), fin(s.f1.P), fin(s.f1.pf), fin(s.wh1), s.c1 ? "true" : "false", s.t1 ? "true" : "false", s.fc1, fin(s.acc1),
    fin(s.inc.V), fin(s.f2.I), fin(s.f2.P), fin(s.f2.pf), fin(s.wh2), s.c2 ? "true" : "false", s.t2 ? "true" : "false", s.fc2, fin(s.acc2),
    fin(s.accI), s.r4 ? "true" : "false", s.transferred ? "true" : "false", fin(s.healMs), s.injF, fin(s.injMult));
  mqtt.publish(T_TELE, buf, true);
}

static void publishSettings() {
  char b[400];
  snprintf(b, sizeof(b),
    "{\"is_f\":%.2f,\"tms_f\":%.2f,\"is_i\":%.2f,\"tms_i\":%.2f,\"bulb1\":%.0f,\"bulb2\":%.0f,\"bulb3\":%.0f,"
    "\"z_thr\":%.1f,\"inj_mult\":%.1f,\"sol_on\":%.1f,\"sol_off\":%.1f,\"inst_mult\":%.0f,\"reset_s\":%.1f,\"cal\":%u}",
    cfg.isF, cfg.tmsF, cfg.isI, cfg.tmsI, cfg.bulbW[0], cfg.bulbW[1], cfg.bulbW[2],
    cfg.zThr, cfg.injMult, cfg.solOnV, cfg.solOffV, (float)INST_MULT, (float)RESET_S, (unsigned)cal.mode);
  mqtt.publish(T_SET, b, true);
}

static void publishSolar() {
  char b[200];
  snprintf(b, sizeof(b), "{\"ts\":%lu,\"solar_v\":%.2f,\"solar_i\":%.3f,\"solar_w\":%.3f,\"batt_v\":0,\"batt_i\":0,\"solar_active\":%s}",
           (unsigned long)millis(), fin(sol.v), fin(sol.i), fin(sol.w), sol.on ? "true" : "false");
  mqtt.publish(T_SOLAR, b, true);
}

static void publishEvents() {
  while (evPublished < evCount) {
    if (evCount - evPublished > EV_MAX) evPublished = evCount - EV_MAX;
    Event e; portENTER_CRITICAL(&evMux); e = evRing[evPublished % EV_MAX]; portEXIT_CRITICAL(&evMux);
    evPublished++;
    const char* sev = eventSeverity(e.type);
    char b[260];
    snprintf(b, sizeof(b), "{\"t\":%lu,\"ms\":%u,\"type\":\"%s\",\"source\":\"%s\",\"value\":%.2f,\"detail\":\"%s\",\"severity\":\"%s\",\"node\":\"%s\"}",
             (unsigned long)e.sec, (unsigned)e.ms, e.type, e.src, e.val, e.txt, sev, NODE_ID);
    mqtt.publish(T_EVENT, b);
    if (strcmp(sev, "INFO")) mqtt.publish(T_FAULT, b);          
  }
}

static void waveStep() {
  static int wIdx = 0;
  if (recState != REC_READY) { wIdx = 0; return; }
  static char b[1000];
  if (wIdx == 0) {
    snprintf(b, sizeof(b), "{\"id\":%lu,\"meta\":1,\"label\":\"%s\",\"t\":%lu,\"ms\":%u,\"pts\":%d,\"wins\":%d,\"dt_us\":%lu,\"trip_pt\":%d,\"sv\":10,\"si\":100,\"ch\":[\"v\",\"i_inc\",\"i_f1\",\"i_f2\"]}",
             (unsigned long)recId, recLabel, (unsigned long)recSec, (unsigned)recMs, REC_PTS, REC_WIN, (unsigned long)recDtUs, 3 * REC_PTS);
    mqtt.publish(T_WAVE, b); wIdx = 1; return;
  }
  int k = wIdx - 1, win = k / 4, c = k % 4;
  const int16_t* src = (c == 0) ? recFrozen[win].v : (c == 1) ? recFrozen[win].i0 : (c == 2) ? recFrozen[win].i1 : recFrozen[win].i2;
  int len = snprintf(b, sizeof(b), "{\"id\":%lu,\"ch\":\"%s\",\"w\":%d,\"d\":[", (unsigned long)recId,
                     c == 0 ? "v" : c == 1 ? "i_inc" : c == 2 ? "i_f1" : "i_f2", win);
  for (int i = 0; i < REC_PTS && len < (int)sizeof(b) - 10; i++) len += snprintf(b + len, sizeof(b) - len, i ? ",%d" : "%d", src[i]);
  snprintf(b + len, sizeof(b) - len, "]}");
  mqtt.publish(T_WAVE, b);
  wIdx++;
  if (wIdx - 1 >= REC_WIN * 4) { wIdx = 0; recState = REC_IDLE; }
}

static void solarStep(uint32_t now) {
  if (!inaOk) return;
  sol.v = ina.getBusVoltage_V();
  float mA = ina.getCurrent_mA();
  sol.i = mA / 1000.0f; sol.w = sol.v * sol.i;
  forecaster.updateSolarObservation(sol.w);
  if (!sol.autoMode) return;
  static uint32_t lastSw = 0;
  if (now - lastSw < 5000) return;
  if (!sol.on && sol.v >= cfg.solOnV) {
    relayWrite(PIN_R3, true); sol.on = true; lastSw = now; logEvent("SOLAR_ON", "SOL", sol.v, "panel loaded");
  } else if (sol.on && sol.v <= cfg.solOffV) {
    relayWrite(PIN_R3, false); sol.on = false; lastSw = now; logEvent("SOLAR_OFF", "SOL", sol.v, "panel load removed");
  }
}
//forecast
static void forecastTick(uint32_t now) {
  bool tF1 = false, tF2 = false;
  if (!forecaster.step(now, fResult, tF1, tF2)) return;
  if (forecaster.emulatorActive && modeId == M_RUN) {         
    if (!fd[0].tripped && tF1 != fd[0].closed) { sendCmd(tF1 ? C_CLOSE : C_OPEN, 0, 0, false); logEvent("SCHED", "F1", 0, tF1 ? "scheduled close" : "scheduled open"); }
    if (!fd[1].tripped && tF2 != fd[1].closed) { sendCmd(tF2 ? C_CLOSE : C_OPEN, 1, 0, false); logEvent("SCHED", "F2", 0, tF2 ? "scheduled close" : "scheduled open"); }
  }
  if (!mqtt.connected()) return;
  static char fBuf[1400];
  int len = snprintf(fBuf, sizeof(fBuf), "{\"slot\":%d,\"mae\":%.1f,\"comp\":%s,\"emu\":%s,\"act_w\":%.1f,\"f_d\":[",
                     fResult.current_slot, fResult.current_mae, fResult.compressed_mode ? "true" : "false",
                     fResult.emulator_active ? "true" : "false", fResult.latest_p_incomer);
  for (int k = 0; k < 48; k++) len += snprintf(fBuf + len, sizeof(fBuf) - len, k ? ",%.0f" : "%.0f", fResult.demand[k]);
  len += snprintf(fBuf + len, sizeof(fBuf) - len, "],\"f_s\":[");
  for (int k = 0; k < 48; k++) len += snprintf(fBuf + len, sizeof(fBuf) - len, k ? ",%.0f" : "%.0f", fResult.solar[k]);
  len += snprintf(fBuf + len, sizeof(fBuf) - len, "],\"f_gen\":[");
  for (int k = 0; k < 48; k++) len += snprintf(fBuf + len, sizeof(fBuf) - len, k ? ",%.0f" : "%.0f", fResult.gen_req[k]);
  snprintf(fBuf + len, sizeof(fBuf) - len, "]}");
  mqtt.publish(T_FORECAST, fBuf, true);                         
}

static void netTask(void*) {
  Wire.begin(21, 22);
  inaOk = ina.begin();
  if (inaOk) ina.setCalibration_16V_400mA();
  Serial.printf("INA219: %s\n", inaOk ? "found" : "NOT found (solar monitoring disabled)");
#if USE_TLS
  netClient.setInsecure();
#endif
  WiFi.mode(WIFI_STA); WiFi.setAutoReconnect(true); WiFi.begin(WIFI_SSID, WIFI_PASS);
  mqtt.setServer(MQTT_HOST, MQTT_PORT); mqtt.setCallback(onMqtt); mqtt.setBufferSize(1536);
  uint32_t lastSet = 0, lastTele = 0, lastSol = 0, lastPrint = 0, lastMq = 0, lastWifi = millis();
  bool ntp = false;
  for (;;) {
    uint32_t now = millis();
    if (WiFi.status() != WL_CONNECTED) {
      digitalWrite(PIN_LED_WIFI, LOW);
      if (now - lastWifi > 10000) { lastWifi = now; WiFi.disconnect(); WiFi.begin(WIFI_SSID, WIFI_PASS); }
    } else {
      digitalWrite(PIN_LED_WIFI, HIGH);
      if (!ntp) { configTime(TZ_OFFSET_SEC, 0, "pool.ntp.org", "time.google.com"); ntp = true; Serial.printf("[WiFi] connected, IP %s\n", WiFi.localIP().toString().c_str()); }
      if (!mqtt.connected()) { if (now - lastMq > 5000) { lastMq = now; mqttConnect(); } }
      else mqtt.loop();
    }
    serialPoll();
    if (now - lastSol >= 1000) { lastSol = now; solarStep(now); }
    Snap s; portENTER_CRITICAL(&dataMux); s = snapShared; portEXIT_CRITICAL(&dataMux);
    digitalWrite(PIN_LED_FAULT, s.anyFault ? HIGH : LOW);
    digitalWrite(PIN_LED_SOLAR, sol.on ? HIGH : LOW);
    if (mqtt.connected()) {
      publishEvents();
      if (now - lastTele >= 2000) { lastTele = now; publishTelemetry(); publishSolar(); }
      if (settingsDirty || now - lastSet >= 30000) { settingsDirty = false; lastSet = now; publishSettings(); }
      waveStep();
    }
    if (now - lastPrint >= 5000) { lastPrint = now; if (modeId == M_RUN) printStatus(); }
    forecastTick(now);
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void setup() {
  pinMode(PIN_R1, OUTPUT); pinMode(PIN_R2, OUTPUT); pinMode(PIN_R3, OUTPUT); pinMode(PIN_R4, OUTPUT);
  relayWrite(PIN_R1, false); relayWrite(PIN_R2, false); relayWrite(PIN_R3, false); relayWrite(PIN_R4, false);
  pinMode(PIN_LED_WIFI, OUTPUT); pinMode(PIN_LED_FAULT, OUTPUT); pinMode(PIN_LED_SOLAR, OUTPUT);
  Serial.begin(115200); delay(300);
  Serial.println("\n=== Embedded IoT Substation Automation & Protection RTU v2 ===");
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  loadAll();
  forecaster.begin();
  cmdQ = xQueueCreate(8, sizeof(Cmd));
  xTaskCreatePinnedToCore(protTask, "prot", 8192, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(netTask, "net", 10240, nullptr, 1, nullptr, 0);
}

void loop() { vTaskDelete(nullptr); }
