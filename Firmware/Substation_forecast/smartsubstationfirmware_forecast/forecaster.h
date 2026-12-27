#ifndef FORECASTER_H
#define FORECASTER_H
#include <Arduino.h>
#include <Preferences.h>
#include <time.h>
#include <math.h>
#define TOTAL_SLOTS       48
#define SEC_PER_SLOT_REAL 1800UL
#define SEC_PER_SLOT_COMP 30UL
#define P_BASE_NORM       200.0f
#ifndef NN_BLEND
#define NN_BLEND          0.5f   // 0 = slot averages only (safe). Raise to ~0.5 ONLY after pasting TRAINED weights below
                                 // and checking the Colab recursive MAE beats the baselines.
#endif
#define PANEL_PEAK_W      1.5f   // real rated peak output of YOUR small solar panel (W)
#define NN_MAX_W          400.0f // sanity clamp on every network output
namespace TinyML {
  #undef B1
  // !!! PLACEHOLDER WEIGHTS - NOT TRAINED. Replace all of W1,B1,W2,B2,W3,B3 with the Colab output. !!!
 static const float W1[16][5] = {
  {-0.0989f, -0.2505f, 0.3537f, 0.7550f, 0.2495f},
  {-0.0271f, -0.5277f, 0.2159f, -0.1749f, -0.0758f},
  {0.0474f, -0.1681f, -0.0003f, 0.0790f, -0.2157f},
  {-0.3475f, 0.2021f, 0.0061f, 0.2979f, 0.0823f},
  {0.4273f, -0.0171f, 0.1324f, -0.9789f, -0.3143f},
  {-0.0461f, -0.0860f, 0.3951f, -0.9198f, -0.0317f},
  {0.1455f, 0.0313f, 0.0875f, 0.8670f, -0.0459f},
  {0.2360f, 0.5990f, 0.1978f, -0.1293f, -0.1690f},
  {-0.1906f, -0.0052f, -0.0938f, -0.9089f, 0.0887f},
  {-0.1749f, -0.4153f, -0.1311f, -0.1625f, -0.4587f},
  {-0.1026f, -0.3063f, -0.4055f, -0.3372f, -0.0940f},
  {0.1767f, -0.2254f, 0.4310f, -0.4656f, 0.3918f},
  {-0.1799f, -0.5620f, 0.3525f, 0.2466f, -0.1839f},
  {-0.3399f, -0.0496f, -0.4115f, 0.5645f, -0.0230f},
  {0.0314f, -0.0965f, 0.1554f, 0.7489f, -0.0608f},
  {0.5820f, 0.3578f, -0.1169f, 0.0192f, 0.1186f}
};
static const float B1[16] = {0.0069f, -0.0350f, -0.3092f, -0.4162f, 0.1934f, 0.2387f, 0.2265f, -0.0233f, 0.3222f, 0.3707f, -0.4393f, 0.0785f, -0.2930f, -0.1555f, 0.0944f, -0.2801f};
static const float W2[16][16] = {
  {-0.0533f, 0.0704f, 0.1783f, -0.1135f, -0.0705f, 0.1555f, -0.1273f, 0.0466f, 0.0345f, -0.2325f, 0.1464f, 0.1629f, 0.0225f, -0.0987f, 0.1469f, -0.2148f},
  {-0.2131f, 0.1320f, 0.1027f, 0.1990f, -0.2049f, -0.2516f, -0.2579f, 0.0338f, -0.0049f, -0.1332f, -0.0557f, -0.2036f, 0.2231f, 0.1282f, -0.1318f, -0.2930f},
  {-0.3772f, 0.0240f, 0.0071f, 0.3178f, 0.0635f, 0.2552f, -0.0292f, 0.2185f, 0.0866f, -0.2038f, 0.0762f, 0.1573f, -0.0333f, -0.1808f, -0.0821f, 0.0051f},
  {-0.0819f, 0.0601f, -0.1030f, 0.1883f, -0.1690f, 0.1698f, -0.0819f, 0.2199f, -0.1933f, 0.1157f, 0.1095f, -0.0428f, 0.1845f, -0.0663f, -0.1842f, -0.2216f},
  {-0.8488f, 0.1613f, -0.2123f, -0.2106f, 0.0350f, -0.0845f, 0.0753f, 0.0198f, 0.1550f, 0.0619f, 0.1161f, -0.1997f, -0.6787f, -0.5230f, -0.0744f, 0.1388f},
  {-0.0810f, -0.2517f, -0.0898f, 0.1517f, -0.0648f, -0.1641f, -0.0495f, -0.0481f, -0.1307f, -0.2467f, -0.0542f, 0.0205f, -0.0014f, 0.3453f, 0.2018f, 0.1021f},
  {-0.0518f, -0.6556f, 0.2144f, -0.1989f, -0.7772f, -0.1325f, 0.3842f, 0.2287f, -0.8653f, -0.4391f, 0.1135f, -0.0974f, -0.1284f, -0.5883f, 0.2531f, 0.1627f},
  {0.3050f, -0.2437f, -0.0014f, 0.2831f, -0.2738f, -0.0246f, -0.0150f, -0.1058f, -0.2332f, 0.0770f, 0.2328f, -0.0365f, 0.1906f, 0.2450f, 0.1558f, 0.1028f},
  {-0.2833f, 0.0159f, 0.1384f, 0.4345f, 0.1884f, 0.2638f, -0.2892f, -0.0112f, 0.1721f, 0.2798f, -0.2081f, 0.0756f, -0.0104f, 0.1098f, -0.3075f, 0.3327f},
  {0.2041f, -0.1282f, 0.1245f, 0.0939f, -0.2792f, -0.1912f, 0.2623f, -0.1890f, -0.2531f, 0.1450f, -0.2385f, 0.0166f, 0.0210f, 0.2604f, 0.0465f, 0.2260f},
  {0.2749f, 0.1885f, -0.0482f, -0.5243f, -0.1408f, 0.1425f, -0.1606f, -0.1170f, 0.2722f, 0.2916f, -0.2254f, 0.1918f, -0.3048f, -0.0204f, 0.0109f, -0.1987f},
  {0.1335f, -0.2801f, -0.0846f, 0.4431f, -0.1036f, -0.0848f, 0.2569f, 0.0380f, -0.3500f, -0.0639f, 0.1398f, 0.1889f, 0.2434f, 0.0877f, -0.1503f, -0.0058f},
  {-0.1779f, -0.1773f, 0.2123f, -0.0089f, 0.1256f, 0.4063f, 0.0542f, 0.0041f, 0.2917f, 0.1420f, -0.1549f, 0.2280f, -0.3119f, -0.1401f, 0.0535f, -0.2244f},
  {0.0003f, -0.0788f, -0.0642f, 0.2178f, 0.1364f, -0.2100f, -0.2419f, -0.2164f, -0.0516f, 0.0433f, -0.0008f, 0.0148f, 0.2222f, -0.2071f, 0.1437f, 0.2047f},
  {0.2935f, -0.3674f, 0.2121f, 0.6717f, -0.2112f, -0.1921f, 0.3431f, -0.5996f, -0.3876f, -0.1227f, 0.2456f, -0.0504f, 0.1799f, 0.1527f, 0.0565f, 0.2177f},
  {0.3679f, 0.0563f, 0.0290f, 0.1886f, -0.1264f, -0.1772f, 0.2730f, -0.3722f, 0.0849f, -0.1525f, -0.0025f, -0.0868f, -0.0753f, 0.1237f, 0.2898f, -0.1247f}
};
static const float B2[16] = {0.1681f, -0.0366f, -0.0677f, -0.1972f, 0.1585f, 0.0844f, -0.2750f, 0.0966f, 0.2045f, 0.1383f, -0.0110f, 0.0135f, 0.0922f, -0.1687f, 0.0892f, 0.0835f};
static const float W3[16] = {-0.0535f, -0.1186f, -0.0739f, 0.2122f, -0.1938f, 0.0255f, 0.4660f, 0.0729f, -0.1545f, 0.0733f, -0.2001f, 0.0497f, -0.1436f, -0.0543f, 0.2752f, 0.1646f};
static const float B3 = 0.1949f;
  inline float relu(float v) { return v > 0.0f ? v : 0.0f; }
  float predict(float sin_t, float cos_t, float is_weekend, float prev_norm, float yest_norm) {
    float in[5] = {sin_t, cos_t, is_weekend, prev_norm, yest_norm};
    float h1[16];
    for (int i = 0; i < 16; i++) { float sum = B1[i]; for (int j = 0; j < 5; j++) sum += W1[i][j] * in[j]; h1[i] = relu(sum); }
    float h2[16];
    for (int i = 0; i < 16; i++) { float sum = B2[i]; for (int j = 0; j < 16; j++) sum += W2[i][j] * h1[j]; h2[i] = relu(sum); }
    float out = B3;
    for (int j = 0; j < 16; j++) out += W3[j] * h2[j];
    return relu(out);
  }
}
struct ForecastResult {
  float demand[TOTAL_SLOTS]; float solar[TOTAL_SLOTS]; float net[TOTAL_SLOTS]; float gen_req[TOTAL_SLOTS];
  int current_slot; float current_mae; float latest_p_incomer; bool compressed_mode; bool emulator_active;
};
class SubstationForecaster {
private:
  float baselineWeekday[TOTAL_SLOTS]; float baselineWeekend[TOTAL_SLOTS]; float yesterdayDemand[TOTAL_SLOTS];
  float slotEnergyAccum; int slotSampleCount; bool slotTainted;
  portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED; Preferences prefs; bool compressedMode; int currentSlot; uint32_t slotTimer;
  float lastSlotDemand; float latestIncomerP; float peakSolarW; float cloudFactor; float cumAbsError; int evalCount;
  int8_t jitterF1; int8_t jitterF2;
  float dayAhead[TOTAL_SLOTS]; bool haveDayAhead = false; float fcAbsErr = 0.0f; int fcN = 0; bool realInit = false;
public:
  bool emulatorActive;
  SubstationForecaster() : slotEnergyAccum(0.0f), slotSampleCount(0), slotTainted(false),
    compressedMode(true), currentSlot(0), slotTimer(0), lastSlotDemand(60.0f), latestIncomerP(0.0f), peakSolarW(45.0f),
    cloudFactor(1.0f), cumAbsError(0.0f), evalCount(0), jitterF1(0), jitterF2(0), emulatorActive(false) {}
  void begin() {
    prefs.begin("forecast", false);
    for (int i = 0; i < TOTAL_SLOTS; i++) {
      char k1[8], k2[8]; snprintf(k1, sizeof(k1), "wd%d", i); snprintf(k2, sizeof(k2), "we%d", i);
      float defaultLoad = (i >= 14 && i <= 18) ? 120.0f : ((i >= 36 && i <= 43) ? 180.0f : 60.0f);
      baselineWeekday[i] = prefs.getFloat(k1, defaultLoad); baselineWeekend[i] = prefs.getFloat(k2, defaultLoad * 0.75f);
      yesterdayDemand[i] = baselineWeekday[i];
    }
    prefs.end(); slotTimer = millis();
  }
  void setMode(bool compressed) { portENTER_CRITICAL(&dataMux); compressedMode = compressed; realInit = false; slotTimer = millis(); portEXIT_CRITICAL(&dataMux); }
  bool isCompressed() { portENTER_CRITICAL(&dataMux); bool m = compressedMode; portEXIT_CRITICAL(&dataMux); return m; }
  void sampleCurrentPower(float incomerW, bool faultActive) {
    portENTER_CRITICAL(&dataMux); slotEnergyAccum += incomerW; slotSampleCount++; latestIncomerP = incomerW;
    if (faultActive) slotTainted = true;
    portEXIT_CRITICAL(&dataMux);
  }
  void updateSolarObservation(float measuredSolarW) {
    portENTER_CRITICAL(&dataMux);
    if (!compressedMode && realInit && currentSlot >= 16 && currentSlot <= 32) {
      float shape = sinf(PI * (currentSlot - 12) / 24.0f);
      if (shape > 0.3f && measuredSolarW >= 0.0f) {
        float ratio = measuredSolarW / (PANEL_PEAK_W * shape);
        cloudFactor = 0.8f * cloudFactor + 0.2f * constrain(ratio, 0.2f, 1.0f);
      }
    }
    portEXIT_CRITICAL(&dataMux);
  }
  float getCloud() { return cloudFactor; }
  int getSlot() { return currentSlot; }
  bool step(uint32_t now, ForecastResult& result, bool& schedF1, bool& schedF2) {
    uint32_t durMs; portENTER_CRITICAL(&dataMux); durMs = (compressedMode ? SEC_PER_SLOT_COMP : SEC_PER_SLOT_REAL) * 1000UL; portEXIT_CRITICAL(&dataMux);
    time_t rawtime; time(&rawtime); struct tm ti; localtime_r(&rawtime, &ti);
    bool isWeekend = (ti.tm_wday == 0 || ti.tm_wday == 6);
    if (emulatorActive) {
      int sF1 = currentSlot + jitterF1; int sF2 = currentSlot + jitterF2;
      schedF1 = (sF1 >= 14 && sF1 <= 20) || (sF1 >= 36 && sF1 <= 44);
      schedF2 = (sF2 >= 16 && sF2 <= 19) || (sF2 >= 38 && sF2 <= 43);
    }
    int clockSlot = ti.tm_hour * 2 + ti.tm_min / 30;
    if (!compressedMode) {
      if (ti.tm_year < 100) return false;                 // clock not synced yet
      if (!realInit) { realInit = true; currentSlot = clockSlot; slotEnergyAccum = 0; slotSampleCount = 0; return false; }
      if (clockSlot == currentSlot) return false;
    } else {
      if (now - slotTimer < durMs) return false;
    }
    slotTimer = now;
    float avgDemand = lastSlotDemand; bool tainted = false;
    portENTER_CRITICAL(&dataMux);
    if (slotSampleCount > 0) avgDemand = slotEnergyAccum / (float)slotSampleCount;
    slotEnergyAccum = 0.0f; slotSampleCount = 0; tainted = slotTainted; slotTainted = false;
    portEXIT_CRITICAL(&dataMux);
    if (!tainted) {
      float& bSlot = isWeekend ? baselineWeekend[currentSlot] : baselineWeekday[currentSlot];
      bSlot = 0.80f * bSlot + 0.20f * avgDemand;
      if (haveDayAhead) { fcAbsErr += fabsf(avgDemand - dayAhead[currentSlot]); fcN++; }
      yesterdayDemand[currentSlot] = avgDemand; lastSlotDemand = avgDemand;
    }
    currentSlot = compressedMode ? (currentSlot + 1) % TOTAL_SLOTS : clockSlot;
    if (currentSlot == 0) {
      jitterF1 = (int8_t)random(-1, 2); jitterF2 = (int8_t)random(-1, 2);
    }
    result.current_slot = currentSlot; result.current_mae = fcN > 0 ? (fcAbsErr / (float)fcN) : -1.0f;   // -1 = not measured yet
    result.latest_p_incomer = latestIncomerP; result.compressed_mode = compressedMode; result.emulator_active = emulatorActive;
    float runningSimLoad = lastSlotDemand;
    for (int i = 0; i < TOTAL_SLOTS; i++) {
      int s = (currentSlot + i) % TOTAL_SLOTS;
      float theta = 2.0f * PI * (float)s / 48.0f; float sin_t = sinf(theta); float cos_t = cosf(theta);
      float norm_prev = runningSimLoad / P_BASE_NORM; float norm_yest = yesterdayDemand[s] / P_BASE_NORM;
      float mlpOut = TinyML::predict(sin_t, cos_t, isWeekend ? 1.0f : 0.0f, norm_prev, norm_yest);
      float predDemand = constrain(mlpOut * P_BASE_NORM, 0.0f, NN_MAX_W);
      float finalDemand = NN_BLEND * predDemand + (1.0f - NN_BLEND) * (isWeekend ? baselineWeekend[s] : baselineWeekday[s]);
      result.demand[s] = finalDemand; runningSimLoad = finalDemand;
      float solGen = 0.0f; if (s >= 12 && s <= 36) solGen = peakSolarW * sinf(PI * (float)(s - 12) / 24.0f) * cloudFactor;
      result.solar[s] = solGen; float net = finalDemand - solGen; result.net[s] = net > 0.0f ? net : 0.0f; result.gen_req[s] = result.net[s] * 1.10f;
    }
    if (currentSlot == 0) { memcpy(dayAhead, result.demand, sizeof(dayAhead)); haveDayAhead = true; }   // forecast issued at midnight
    return true;
  }
};
#endif
