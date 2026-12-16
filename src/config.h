#pragma once
#include <Arduino.h>
#include "secrets.h"

// ---------------- Broches ----------------
#define SDA_PIN       8
#define SCL_PIN       9
#define BUZZER_PIN    2

// ---------------- Batterie ----------------
// -1 = pas de mesure (affiche "?" et envoie null). Sinon GPIO ADC (0..4 sur C3)
// relié au milieu d'un pont diviseur (ex. 2 x 100k) branché sur la batterie LiPo.
#define BAT_ADC_PIN   -1
#define BAT_DIVIDER   2.0f
#define BAT_MV_EMPTY  3300
#define BAT_MV_FULL   4200

// ---------------- Écran ----------------
#define OLED_IS_SH1106  1        // 1 = SH1106 (1.3" courant), 0 = SSD1306
#define OLED_ADDR       0x3C
#define DRAW_INTERVAL_MS 200

// ---------------- Buzzer / carillon ----------------
#define USE_CHIME       1        // 0 = pas de carillon
#define BUZZER_ACTIVE   1        // 1 = buzzer actif, 0 = passif
#define BUZZER_FREQ     2000
#define CHIME_BEEP_MS   2000
#define CHIME_GAP_MS    1000

// ---------------- Heure ----------------
#define TZ_INFO         "WAT-1"  // Bénin UTC+1
#define TZ_OFFSET_S     3600
#define TZ_OFFSET_STR   "+01:00"
#define NTP_SRV_1       "pool.ntp.org"
#define NTP_SRV_2       "time.google.com"

// ---------------- Réseau ----------------
#define WIFI_TIMEOUT_MS 15000
#define WIFI_RETRY_MS   30000
#define SEND_RETRY_MS   15000
#define MAX_STORED_BATCHES 20    // lots gardés en flash hors ligne (~42 Ko chacun)

// ---------------- Format des lots (spec v3) ----------------
#define SCHEMA_VERSION      2    // valeur de l'exemple du PDF (titre : v3) -> à confirmer
#define MPU_RATE_HZ         50
#define PPG_RATE_HZ         100
#define MPU_ACCEL_RANGE_G   4
#define MPU_GYRO_RANGE_DPS  500
#define MPU_ACCEL_LSB       8192.0f   // ±4 g
#define MPU_GYRO_LSB        65.5f     // ±500 °/s
#define BATCH_MIN_S         5
#define BATCH_MAX_S         30
#define BATCH_DEFAULT_S     30
#define MPU_CAP             (MPU_RATE_HZ * BATCH_MAX_S)
#define PPG_CAP             (PPG_RATE_HZ * BATCH_MAX_S + 300)
#define BATCH_MAGIC         0xBA7C0001u

// ---------------- Profil par défaut (avant 1re synchro API) ----------------
#define DEFAULT_WEIGHT_KG   60.0f
#define DEFAULT_HEIGHT_CM   144.0f
#define DEFAULT_GOAL_STEPS  10000
#define DEFAULT_GOAL_KCAL   300

// ---------------- Podomètre ----------------
#define MPU_ADDR 0x68
const float    STEP_THRESHOLD_G  = 0.15f;
const uint32_t MIN_STEP_MS       = 300;
const uint32_t MAX_STEP_GAP_MS   = 1200;
const uint8_t  STEPS_TO_VALIDATE = 5;
#define STEPS_RESET_DAILY 1      // 1 = remise à zéro à minuit

// ---------------- Pouls ----------------
const long     FINGER_IR_MIN  = 30000;
const uint32_t BPM_TIMEOUT_MS = 5000;
