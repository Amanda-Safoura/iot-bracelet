#pragma once
#include <Wire.h>
#include "MAX30105.h"          // SparkFun MAX3010x (fonctionne aussi pour le MAX30102)
#include "heartRate.h"
#include "types.h"

// ======================================================================
//  MAX30102 : échantillons rouge/IR bruts (100 Hz) + BPM + SpO2 locaux
// ======================================================================
MAX30105 particleSensor;
bool     hrOk = false, fingerOn = false, haveBeat = false;
uint32_t ppgTotal = 0, lastBeatSample = 0, lastBeatMs = 0, beatFlashMs = 0;
float    bpmNow = 0;

const uint8_t RATE_SIZE = 4;
float    rates[RATE_SIZE];
uint8_t  rateSpot = 0, rateCount = 0;

// SpO2 (estimation, non calibrée) : rapport AC/DC rouge sur AC/DC IR
float    dcR = 0, dcI = 0, acfR = 0, acfI = 0, sqR = 0, sqI = 0;
uint16_t spo2Cnt = 0, settle = 0;
float    spo2Est = 0;
bool     spo2Ok = false;

bool hrInit() {
  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) return false;
  // LED 0x5F (~19 mA, haute luminosité pour le poignet), moyenne 4, mode 2 (rouge+IR), 400 Hz brut -> 100 échantillons/s, impulsion 411 µs, plage ADC 8192
  particleSensor.setup(0x5F, 4, 2, 400, 411, 8192);
  return true;
}

static void resetHr() {
  haveBeat = false; bpmNow = 0; rateCount = 0; rateSpot = 0;
  spo2Est = 0; spo2Ok = false; spo2Cnt = 0; settle = 0;
}

static void updateSpo2() {
  if (settle < 200) { spo2Ok = false; return; }          // 2 s de stabilisation
  float acR = sqrtf(sqR), acI = sqrtf(sqI);
  if (dcR < 1 || dcI < 1 || acR < 1 || acI < 30) { spo2Ok = false; return; }
  float R = (acR / dcR) / (acI / dcI);
  float s = 110.0f - 25.0f * R;
  spo2Ok = (bpmNow > 0 && R > 0.3f && R < 1.6f && s >= 70.0f && s <= 100.5f);
  if (spo2Ok) {
    s = constrain(s, 70.0f, 100.0f);
    spo2Est = (spo2Est == 0) ? s : (0.8f * spo2Est + 0.2f * s);
  }
}

static void onPpgSample(uint32_t red, uint32_t ir) {
  if (cur && cur->m.ppgN < PPG_CAP) cur->ppg[cur->m.ppgN++] = { red, ir };
  ppgTotal++;

  if ((long)ir < FINGER_IR_MIN) {                        // pas de doigt
    fingerOn = false;
    resetHr();
    dcR = red; dcI = ir; acfR = acfI = sqR = sqI = 0;
    return;
  }
  if (!fingerOn) {                                       // doigt à peine posé
    fingerOn = true;
    resetHr();
    dcR = red; dcI = ir; acfR = acfI = sqR = sqI = 0;
  }

  // --- SpO2 : composantes continue / alternative ---
  dcR += 0.02f * (red - dcR);  dcI += 0.02f * (ir - dcI);
  acfR += 0.2f * ((red - dcR) - acfR);
  acfI += 0.2f * ((ir  - dcI) - acfI);
  sqR += 0.01f * (acfR * acfR - sqR);
  sqI += 0.01f * (acfI * acfI - sqI);
  if (settle < 1000) settle++;
  if (++spo2Cnt >= PPG_RATE_HZ) { spo2Cnt = 0; updateSpo2(); }

  // --- BPM : détection de battement (temps mesuré en nombre d'échantillons = précis) ---
  if (checkForBeat((long)ir)) {
    beatFlashMs = millis();
    if (haveBeat) {
      uint32_t deltaMs = (ppgTotal - lastBeatSample) * (1000 / PPG_RATE_HZ);
      float bpm = 60000.0f / deltaMs;
      if (bpm > 40.0f && bpm < 200.0f) {
        rates[rateSpot] = bpm;
        rateSpot = (rateSpot + 1) % RATE_SIZE;
        if (rateCount < RATE_SIZE) rateCount++;
        float sum = 0;
        for (uint8_t i = 0; i < rateCount; i++) sum += rates[i];
        bpmNow = sum / rateCount;
      }
    }
    haveBeat = true;
    lastBeatSample = ppgTotal;
    lastBeatMs = millis();
  }
}

void ppgPoll() {
  static uint32_t lastTry = 0;
  if (!hrOk) {
    if (millis() - lastTry > 5000) {
      lastTry = millis();
      hrOk = hrInit();
      if (hrOk) Wire.setClock(400000);
    }
    return;
  }

  particleSensor.check();                                // vide le FIFO du capteur
  while (particleSensor.available()) {
    uint32_t red = particleSensor.getFIFORed();
    uint32_t ir  = particleSensor.getFIFOIR();
    particleSensor.nextSample();
    onPpgSample(red, ir);
  }

  if (bpmNow > 0 && (millis() - lastBeatMs) > BPM_TIMEOUT_MS) {   // valeur périmée
    bpmNow = 0; rateCount = 0; rateSpot = 0; spo2Ok = false;
  }
}
