#pragma once
#include <Arduino.h>
#include <sys/time.h>
#include <time.h>
#include "config.h"

// ======================================================================
//  Structures partagées
// ======================================================================
struct MpuSample { int16_t ax, ay, az, gx, gy, gz; };      // valeurs brutes (12 octets)
struct PpgSample { uint32_t red, ir; };                    // valeurs brutes (8 octets)

struct BatchMeta {
  uint32_t magic;
  uint32_t batchId;
  int64_t  mpuStartMs;      // epoch ms du 1er échantillon MPU
  int64_t  ppgStartMs;      // epoch ms du 1er échantillon PPG
  uint16_t mpuN, ppgN;
  float    tempC;
  uint32_t profileVersion;
  uint32_t steps;
  uint16_t bpm;             // 0 = indisponible
  uint16_t kcal;
  int8_t   spo2;            // -1 = indisponible
  uint8_t  spo2Valid;
  int8_t   battery;         // -1 = inconnue
  uint8_t  pad;
};

struct Batch { BatchMeta m; MpuSample* mpu; PpgSample* ppg; };

struct Profile {
  float    weightKg;
  float    heightCm;
  uint32_t version;
  uint32_t goalSteps;
  uint32_t goalKcal;
  uint16_t batchIntervalS;
  char     patientName[32];
};

// ======================================================================
//  Globales (une seule unité de compilation : le .ino)
// ======================================================================
Profile            gProfile = { DEFAULT_WEIGHT_KG, DEFAULT_HEIGHT_CM, 0,
                                DEFAULT_GOAL_STEPS, DEFAULT_GOAL_KCAL, BATCH_DEFAULT_S, "" };
volatile uint32_t  gPatientBannerUntilMs = 0;
volatile bool      gProfileDirty = false;
volatile uint16_t  gBatchTarget  = BATCH_DEFAULT_S * MPU_RATE_HZ;
portMUX_TYPE       gProfMux = portMUX_INITIALIZER_UNLOCKED;

Batch              gPool[2];
Batch*             cur = nullptr;                // lot en cours de remplissage
QueueHandle_t      gReadyQ = nullptr;            // lots complets -> tâche réseau
QueueHandle_t      gFreeQ  = nullptr;            // tampons libres -> acquisition
uint32_t           nextBatchId = 1;
uint32_t           droppedBatches = 0;

volatile uint32_t  steps = 0;
volatile bool      ntpSynced  = false;           // fixé par le callback SNTP
volatile bool      everSynced = false;
struct tm          nowTm;

void cutBatch();                                  // défini dans le .ino

// ======================================================================
//  Profil (partagé entre la boucle et la tâche réseau)
// ======================================================================
Profile profileGet() {
  Profile p;
  portENTER_CRITICAL(&gProfMux);
  p = gProfile;
  portEXIT_CRITICAL(&gProfMux);
  return p;
}

void profileSet(Profile p) {
  p.batchIntervalS = constrain(p.batchIntervalS, BATCH_MIN_S, BATCH_MAX_S);
  portENTER_CRITICAL(&gProfMux);
  gProfile = p;
  gBatchTarget = p.batchIntervalS * MPU_RATE_HZ;
  portEXIT_CRITICAL(&gProfMux);
  gProfileDirty = true;
}

// ======================================================================
//  Utilitaires
// ======================================================================
int64_t epochMs() {
  struct timeval tv;
  gettimeofday(&tv, nullptr);
  return (int64_t)tv.tv_sec * 1000LL + tv.tv_usec / 1000;
}

void fmtIso(int64_t ms, char* out, size_t n) {
  int64_t s = ms / 1000;
  int msp = (int)(ms % 1000);
  if (msp < 0) { msp += 1000; s--; }
  time_t t = (time_t)(s + TZ_OFFSET_S);
  struct tm tmv;
  gmtime_r(&t, &tmv);
  snprintf(out, n, "%04d-%02d-%02dT%02d:%02d:%02d.%03d%s",
           tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
           tmv.tm_hour, tmv.tm_min, tmv.tm_sec, msp, TZ_OFFSET_STR);
}

// Estimation simple (formule du .ino d'origine)
float kmFromSteps(uint32_t st, const Profile& p) {
  return st * (p.heightCm * 0.415f / 100.0f) / 1000.0f;
}
float kcalFromSteps(uint32_t st, const Profile& p) {
  return 0.57f * p.weightKg * kmFromSteps(st, p);
}

void resetBatch(Batch* b) {
  memset(&b->m, 0, sizeof(BatchMeta));
  b->m.magic = BATCH_MAGIC;
}
