/*
 * Montre / bracelet connecté — ESP32-C3 Mini
 * OLED 1.3" I2C (SH1106) + MPU-6050 (0x68) + MAX30102 (0x57) sur le même bus I2C
 * Spécification : "Spécification des données — Bracelet Connecté v3" (lots JSON ESP32 <-> API)
 *
 * Bibliothèques à installer (Gestionnaire de bibliothèques) :
 *   - Adafruit GFX, Adafruit SH110X (ou Adafruit SSD1306)
 *   - SparkFun MAX3010x Pulse and Proximity Sensor Library
 *   - ArduinoJson (v7)
 * Carte : ESP32C3 Dev Module, partition "Default 4MB with spiffs" (pour LittleFS)
 *
 * Fichiers : config.h / secrets.h (réglages) — types.h (structures) — imu.h (MPU-6050 + pas)
 *            ppg.h (MAX30102 : BPM, SpO2) — ui.h (OLED) — chime.h (carillon)
 *            storage.h (tampon flash) — net.h (WiFi, NTP, API)
 */
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <Preferences.h>
#include <math.h>

#include "config.h"
#include "types.h"
#include "chime.h"
#include "imu.h"
#include "ppg.h"
#include "ui.h"
#include "storage.h"
#include "net.h"

Preferences prefs;
long     currentDayKey = -1;
time_t   lastSecond    = 0;
uint32_t lastSaveMs = 0, lastDrawMs = 0, lastImuMs = 0, lastPpgMs = 0, lastBatMs = 0;

bool mpuOk_ui() { return mpuOk; }

long dayKeyOf(const struct tm &t) { return (long)(t.tm_year + 1900) * 1000L + t.tm_yday; }

time_t compileTime() {
  const char* months = "JanFebMarAprMayJunJulAugSepOctNovDec";
  char m[4] = {0};
  int d = 1, y = 2026, hh = 0, mm = 0, ss = 0;
  sscanf(__DATE__, "%3s %d %d", m, &d, &y);
  sscanf(__TIME__, "%d:%d:%d", &hh, &mm, &ss);
  struct tm t = {};
  const char* p = strstr(months, m);
  t.tm_mon = p ? (p - months) / 3 : 0;
  t.tm_mday = d; t.tm_year = y - 1900;
  t.tm_hour = hh; t.tm_min = mm; t.tm_sec = ss;
  return mktime(&t);
}

// ----------------------- Sauvegardes (NVS) -----------------------
void savePrefs() {
  prefs.begin("pod", false);
  prefs.putUInt("steps", steps);
  prefs.putLong("day", currentDayKey);
  prefs.putULong("epoch", (uint32_t)time(nullptr));
  prefs.end();
}

void saveProfile() {
  Profile p = profileGet();
  prefs.begin("pod", false);
  prefs.putFloat("wkg", p.weightKg);
  prefs.putFloat("hcm", p.heightCm);
  prefs.putUInt("pver", p.version);
  prefs.putUInt("gst", p.goalSteps);
  prefs.putUInt("gkc", p.goalKcal);
  prefs.putUShort("bint", p.batchIntervalS);
  prefs.end();
}

// ----------------------- Fin d'un lot : on fige, on date, on passe au réseau -----------------------
void cutBatch() {
  Batch* b = cur;
  int64_t nowMs = epochMs();
  b->m.mpuStartMs = nowMs - (int64_t)b->m.mpuN * 1000 / MPU_RATE_HZ;   // ancré sur l'horloge réelle
  b->m.ppgStartMs = nowMs - (int64_t)b->m.ppgN * 1000 / PPG_RATE_HZ;
  b->m.tempC = mpuReadTemp();
  b->m.batchId = nextBatchId++;

  Profile p = profileGet();
  b->m.profileVersion = p.version;
  b->m.steps    = steps;
  b->m.bpm      = bpmNow > 0 ? (uint16_t)(bpmNow + 0.5f) : 0;
  b->m.kcal     = (uint16_t)kcalFromSteps(steps, p);
  b->m.spo2Valid = (fingerOn && spo2Ok) ? 1 : 0;
  b->m.spo2     = b->m.spo2Valid ? (int8_t)(spo2Est + 0.5f) : -1;
  b->m.battery  = batteryPct;

  if (nextBatchId % 10 == 0) {                                          // id persistant (croissant après redémarrage)
    prefs.begin("pod", false);
    prefs.putUInt("bid", nextBatchId);
    prefs.end();
  }

  Batch* nb = nullptr;
  if (xQueueReceive(gFreeQ, &nb, 0) == pdTRUE) {
    xQueueSend(gReadyQ, &b, 0);
    cur = nb;
  } else {
    droppedBatches++;                                                   // réseau trop lent : on écrase ce lot
    Serial.println("Lot perdu : aucun tampon libre");
  }
  resetBatch(cur);
}

// ----------------------- setup -----------------------
void setup() {
  Serial.begin(115200);
  delay(300);

  buzzerInit();
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

#if OLED_IS_SH1106
  bool oledOk = display.begin(OLED_ADDR, true);
#else
  bool oledOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
#endif
  if (!oledOk) Serial.println("Erreur : écran OLED non détecté");

  mpuOk = mpuInit();
  Serial.println(mpuOk ? "MPU-6050 OK" : "Erreur : MPU-6050 non détecté");
  hrOk = hrInit();
  Serial.println(hrOk ? "MAX30102 OK" : "Erreur : MAX30102 non détecté");
  Wire.setClock(400000);

  // Tampons des lots (tas) : 2 x ~44 Ko
  for (int i = 0; i < 2; i++) {
    gPool[i].mpu = (MpuSample*)heap_caps_malloc(MPU_CAP * sizeof(MpuSample), MALLOC_CAP_8BIT);
    gPool[i].ppg = (PpgSample*)heap_caps_malloc(PPG_CAP * sizeof(PpgSample), MALLOC_CAP_8BIT);
    if (!gPool[i].mpu || !gPool[i].ppg) { Serial.println("RAM insuffisante pour les lots"); while (1) delay(1000); }
    resetBatch(&gPool[i]);
  }
  cur = &gPool[0];
  gReadyQ = xQueueCreate(2, sizeof(Batch*));
  gFreeQ  = xQueueCreate(2, sizeof(Batch*));
  Batch* other = &gPool[1];
  xQueueSend(gFreeQ, &other, 0);

  // Fuseau + heure de départ (dernière heure sauvegardée ou heure de compilation)
  setenv("TZ", TZ_INFO, 1);
  tzset();

  prefs.begin("pod", false);
  uint32_t savedEpoch = prefs.getULong("epoch", 0);
  long     savedDay   = prefs.getLong("day", -1);
  uint32_t savedSteps = prefs.getUInt("steps", 0);
  uint32_t savedBid   = prefs.getUInt("bid", 0);
  Profile p = profileGet();
  p.weightKg       = prefs.getFloat("wkg", p.weightKg);
  p.heightCm       = prefs.getFloat("hcm", p.heightCm);
  p.version        = prefs.getUInt("pver", 0);
  p.goalSteps      = prefs.getUInt("gst", p.goalSteps);
  p.goalKcal       = prefs.getUInt("gkc", p.goalKcal);
  p.batchIntervalS = prefs.getUShort("bint", p.batchIntervalS);
  prefs.end();
  profileSet(p);
  gProfileDirty = false;

  time_t startTime = compileTime();
  if ((time_t)savedEpoch > startTime) startTime = savedEpoch;
  struct timeval tv = { startTime, 0 };
  settimeofday(&tv, nullptr);

  time_t now = time(nullptr);
  localtime_r(&now, &nowTm);
  currentDayKey = dayKeyOf(nowTm);
  if (savedDay == currentDayKey) steps = savedSteps;
  lastChimeKey = chimeKeyOf(nowTm);                       // pas de carillon au démarrage

  storeInit();
  nextBatchId = savedBid + 10;
  if (pendN && pendIds[pendN - 1] >= nextBatchId) nextBatchId = pendIds[pendN - 1] + 1;

  batteryUpdate();
  sntp_set_time_sync_notification_cb(onTimeSync);
  xTaskCreate(netTask, "net", 12288, nullptr, 1, nullptr);

  drawScreen();
}

// ----------------------- loop -----------------------
void loop() {
  uint32_t nowMs = millis();

  // 1) Capteurs : le MAX30102 (FIFO de 32 échantillons ≈ 320 ms) est lu souvent,
  //    la FIFO du MPU-6050 (≈ 1,7 s de marge) un peu moins.
  if (nowMs - lastPpgMs >= 20) { lastPpgMs = nowMs; ppgPoll(); }
  if (nowMs - lastImuMs >= 40) { lastImuMs = nowMs; mpuPoll(); }

  chimeTask();

  // 2) Une fois par seconde : heure, carillon, minuit
  time_t t = time(nullptr);
  if (t != lastSecond) {
    lastSecond = t;
    localtime_r(&t, &nowTm);
    checkChime();
#if STEPS_RESET_DAILY
    long dk = dayKeyOf(nowTm);
    if (dk != currentDayKey) { currentDayKey = dk; steps = 0; savePrefs(); }
#endif
  }
  if (ntpSynced) { ntpSynced = false; savePrefs(); }       // heure fiable : on la mémorise

  // 3) Profil reçu de l'API -> sauvegarde
  if (gProfileDirty) { gProfileDirty = false; saveProfile(); }

  // 4) Batterie (toutes les 10 s) et affichage
  if (nowMs - lastBatMs >= 10000) { lastBatMs = nowMs; batteryUpdate(); }
  if (nowMs - lastDrawMs >= DRAW_INTERVAL_MS) { lastDrawMs = nowMs; drawScreen(); }

  // 5) Sauvegarde périodique (10 min)
  if (nowMs - lastSaveMs >= 10UL * 60UL * 1000UL) { lastSaveMs = nowMs; savePrefs(); }

  delay(2);
}

