#pragma once
#include <WiFi.h>
#include <Adafruit_GFX.h>
#include "types.h"
#include "ppg.h"

#if OLED_IS_SH1106
  #include <Adafruit_SH110X.h>
  Adafruit_SH1106G display(128, 64, &Wire, -1);
  #define OLED_WHITE SH110X_WHITE
#else
  #include <Adafruit_SSD1306.h>
  Adafruit_SSD1306 display(128, 64, &Wire, -1);
  #define OLED_WHITE SSD1306_WHITE
#endif

bool mpuOk_ui();            // (voir .ino) état du MPU pour l'affichage

// ---------------- Batterie ----------------
int8_t batteryPct = -1;

void batteryUpdate() {
#if BAT_ADC_PIN >= 0
  uint32_t mv = 0;
  for (int i = 0; i < 8; i++) mv += analogReadMilliVolt(BAT_ADC_PIN);
  float v = (mv / 8.0f) * BAT_DIVIDER;
  batteryPct = (int8_t)constrain((int)((v - BAT_MV_EMPTY) * 100.0f / (BAT_MV_FULL - BAT_MV_EMPTY)), 0, 100);
#else
  batteryPct = -1;
#endif
}

static void drawBattery(int x, int y, int pct) {
  display.drawRect(x, y, 20, 9, OLED_WHITE);
  display.fillRect(x + 20, y + 2, 2, 5, OLED_WHITE);
  if (pct >= 0) {
    display.fillRect(x + 2, y + 2, (pct * 16) / 100, 5, OLED_WHITE);
  } else {
    display.setCursor(x + 7, y + 1);
    display.print("?");
  }
}

static void drawHeart(int x, int y, bool big) {
  int r = big ? 4 : 3;
  display.fillCircle(x + r,     y + r, r, OLED_WHITE);
  display.fillCircle(x + 3 * r, y + r, r, OLED_WHITE);
  display.fillTriangle(x, y + r + 1, x + 4 * r, y + r + 1, x + 2 * r, y + 4 * r + 1, OLED_WHITE);
}

// y =  0..15 : heure (HH:MM:SS) + NTP/WiFi à droite
// y = 18..25 : date
// y = 30..45 : coeur + BPM (+ SpO2 ou "doigt?")
// y = 48..55 : pas / objectif
// y = 56..63 : kcal + batterie
void drawScreen() {
  static const char* JOURS[] = { "Dim", "Lun", "Mar", "Mer", "Jeu", "Ven", "Sam" };
  char buf[28];
  Profile p = profileGet();
  float kcal = kcalFromSteps(steps, p);

  display.clearDisplay();
  display.setTextColor(OLED_WHITE);

  if (p.patientName[0] != '\0' && (long)(gPatientBannerUntilMs - millis()) > 0) {
    display.setTextSize(1);
    display.setCursor(0, 8);
    display.print("PATIENT ATTRIBUE :");
    display.drawFastHLine(0, 20, 128, OLED_WHITE);
    display.setTextSize(2);
    display.setCursor(0, 30);
    display.print(p.patientName);
    display.display();
    return;
  }

  display.setTextSize(2);
  display.setCursor(0, 0);
  snprintf(buf, sizeof(buf), "%02d:%02d:%02d", nowTm.tm_hour, nowTm.tm_min, nowTm.tm_sec);
  display.print(buf);

  display.setTextSize(1);
  display.setCursor(104, 0);
  display.print(everSynced ? "NTP" : "est");
  display.setCursor(104, 9);
  display.print(WiFi.status() == WL_CONNECTED ? "WiFi" : "off");

  display.setCursor(0, 18);
  snprintf(buf, sizeof(buf), "%s %02d/%02d/%04d", JOURS[nowTm.tm_wday],
           nowTm.tm_mday, nowTm.tm_mon + 1, nowTm.tm_year + 1900);
  display.print(buf);
  if (mpuOk_ui()) {
    float tempC = mpuReadTemp();
    snprintf(buf, sizeof(buf), "%.1fC", tempC);
    display.setCursor(92, 18);
    display.print(buf);
  }

  bool beating = (millis() - beatFlashMs) < 150 && fingerOn;
  drawHeart(0, 30, beating);
  display.setTextSize(2);
  display.setCursor(20, 30);
  if (!hrOk) {
    display.setTextSize(1);
    display.setCursor(20, 34);
    display.print("MAX30102 ?");
  } else {
    if (bpmNow > 0) display.print((int)(bpmNow + 0.5f)); else display.print("--");
    display.setTextSize(1);
    display.setCursor(60, 37);
    display.print("bpm");
    display.setCursor(90, 34);
    if (!fingerOn)       display.print("doigt?");
    else if (spo2Ok)     { snprintf(buf, sizeof(buf), "O2 %d%%", (int)(spo2Est + 0.5f)); display.print(buf); }
    else                 display.print("O2 --");
  }

  display.setTextSize(1);
  display.setCursor(0, 48);
  if (!mpuOk_ui()) display.print("MPU-6050 non detecte!");
  else {
    snprintf(buf, sizeof(buf), "Pas %lu/%lu", (unsigned long)steps, (unsigned long)p.goalSteps);
    display.print(buf);
  }

  display.setCursor(0, 56);
  snprintf(buf, sizeof(buf), "%d kcal", (int)kcal);
  display.print(buf);
  if (batteryPct >= 0) {
    snprintf(buf, sizeof(buf), "%d%%", batteryPct);
    display.setCursor(74, 56);
    display.print(buf);
  } else if (p.patientName[0] != '\0') {
    snprintf(buf, sizeof(buf), "%.8s", p.patientName);
    display.setCursor(52, 56);
    display.print(buf);
  }
  drawBattery(104, 55, batteryPct);

  display.display();
}
