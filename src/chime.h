#pragma once
#include "types.h"

// Carillon (repris du .ino) : x coups de 2 s à l'heure, 1 coup à la demi-heure
bool     chimeOn        = false;
#if USE_CHIME
long     lastChimeKey   = -1;
int      chimeRemaining = 0;
uint32_t chimeTs        = 0;
#endif

void buzzerSet(bool on) {
#if BUZZER_ACTIVE
  digitalWrite(BUZZER_PIN, on ? HIGH : LOW);
#else
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWriteTone(BUZZER_PIN, on ? BUZZER_FREQ : 0);
  #else
    ledcWriteTone(0, on ? BUZZER_FREQ : 0);
  #endif
#endif
}

void buzzerInit() {
#if BUZZER_ACTIVE
  pinMode(BUZZER_PIN, OUTPUT);
#else
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(BUZZER_PIN, BUZZER_FREQ, 8);
  #else
    ledcSetup(0, BUZZER_FREQ, 8);
    ledcAttachPin(BUZZER_PIN, 0);
  #endif
#endif
  buzzerSet(false);
}

long chimeKeyOf(const struct tm &t) {
  return ((long)t.tm_year * 366L + t.tm_yday) * 48L + t.tm_hour * 2 + (t.tm_min >= 30 ? 1 : 0);
}

#if USE_CHIME
void startChime(int count) {
  chimeRemaining = count;
  chimeOn = true;
  chimeTs = millis();
  buzzerSet(true);
}

void chimeTask() {
  if (chimeRemaining <= 0) return;
  uint32_t now = millis();
  if (chimeOn) {
    if (now - chimeTs >= CHIME_BEEP_MS) {
      buzzerSet(false); chimeOn = false; chimeRemaining--; chimeTs = now;
    }
  } else if (now - chimeTs >= CHIME_GAP_MS) {
    buzzerSet(true); chimeOn = true; chimeTs = now;
  }
}

void checkChime() {
  bool boundary = (nowTm.tm_min == 0 || nowTm.tm_min == 30) && nowTm.tm_sec < 10;
  if (!boundary) return;
  long key = chimeKeyOf(nowTm);
  if (key == lastChimeKey) return;
  lastChimeKey = key;
  if (nowTm.tm_min == 0) {
    int h12 = nowTm.tm_hour % 12;
    if (h12 == 0) h12 = 12;
    startChime(h12);
  } else {
    startChime(1);
  }
}
#else
void chimeTask() {}
void checkChime() {}
#endif
