#pragma once
#include <Wire.h>
#include "types.h"
#include "chime.h"

// ======================================================================
//  MPU-6050 : accès I2C direct (sans bibliothèque), échantillonnage par FIFO
//  matérielle à 50 Hz -> cadence exacte même si la boucle est occupée
//  (affichage, etc.). Séquence de détection/réveil identique à mpu6050.cpp.
// ======================================================================
bool     mpuOk = false;
float    mpuTempC = 30.0f;
uint8_t  mpuFails = 0;
uint32_t mpuOverflows = 0;

static bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}

static bool mpuRead(uint8_t reg, uint8_t* dst, uint8_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)len, true) != len) return false;
  for (uint8_t i = 0; i < len; i++) dst[i] = Wire.read();
  return true;
}

bool mpuInit() {
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;

  uint8_t who = 0;
  mpuRead(0x75, &who, 1);
  Serial.printf("MPU-6050 WHO_AM_I = 0x%02X\n", who);

  if (!mpuWrite(0x6B, 0x00)) return false;        // réveil (SLEEP = 0)
  delay(50);
  mpuWrite(0x1B, 0x08);                           // gyro ±500 °/s
  mpuWrite(0x1C, 0x08);                           // accel ±4 g
  mpuWrite(0x1A, 0x04);                           // filtre passe-bas ~21 Hz (sortie gyro 1 kHz)
  mpuWrite(0x19, (1000 / MPU_RATE_HZ) - 1);       // diviseur -> 50 Hz
  mpuWrite(0x6A, 0x04);                           // reset FIFO
  delay(10);
  mpuWrite(0x23, 0x78);                           // FIFO : accel XYZ + gyro XYZ (12 octets)
  mpuWrite(0x6A, 0x40);                           // FIFO activée
  mpuFails = 0;
  return true;
}

float mpuReadTemp() {
  uint8_t b[2];
  if (mpuRead(0x41, b, 2)) {
    int16_t r = (int16_t)((b[0] << 8) | b[1]);
    mpuTempC = r / 340.0f + 36.53f;
  }
  return mpuTempC;
}

// ----------------------- Détection des pas (repris du .ino) -----------------------
uint8_t  streak = 0;
uint32_t lastStepMs = 0;
float    filt = 1.0f, baseline = 1.0f, prevDyn = 0.0f;

void detectSteps(float mag) {
  filt     += 0.35f * (mag - filt);
  baseline += 0.01f * (filt - baseline);
  float dyn = filt - baseline;
  uint32_t now = millis();

  if (prevDyn <= STEP_THRESHOLD_G && dyn > STEP_THRESHOLD_G &&
      (now - lastStepMs) >= MIN_STEP_MS) {
    if ((now - lastStepMs) > MAX_STEP_GAP_MS) streak = 0;
    lastStepMs = now;
    streak++;
    if (streak == STEPS_TO_VALIDATE)     steps += STEPS_TO_VALIDATE;
    else if (streak > STEPS_TO_VALIDATE) steps++;
  }
  prevDyn = dyn;
}

static void onMpuSample(const MpuSample& s) {
  if (cur && cur->m.mpuN < MPU_CAP) cur->mpu[cur->m.mpuN++] = s;

  float ax = s.ax / MPU_ACCEL_LSB, ay = s.ay / MPU_ACCEL_LSB, az = s.az / MPU_ACCEL_LSB;
  if (chimeOn) streak = 0;                         // vibrations du buzzer : on ne compte pas
  else detectSteps(sqrtf(ax * ax + ay * ay + az * az));

  if (cur && cur->m.mpuN >= gBatchTarget) cutBatch();
}

void mpuPoll() {
  static uint32_t lastTry = 0;
  if (!mpuOk) {
    if (millis() - lastTry > 2000) { lastTry = millis(); mpuOk = mpuInit(); }
    return;
  }

  uint8_t c[2];
  if (!mpuRead(0x72, c, 2)) {
    if (++mpuFails > 10) mpuOk = false;
    return;
  }
  mpuFails = 0;

  uint16_t cnt = (uint16_t)((c[0] << 8) | c[1]);
  if (cnt >= 1000) {                               // FIFO (1024 o) presque pleine : on repart de zéro
    mpuWrite(0x6A, 0x44);
    mpuOverflows++;
    return;
  }

  uint16_t n = cnt / 12;
  while (n) {
    uint8_t k = n > 5 ? 5 : n;
    uint8_t buf[60];
    if (!mpuRead(0x74, buf, k * 12)) break;
    for (uint8_t i = 0; i < k; i++) {
      const uint8_t* p = buf + i * 12;
      MpuSample s;
      s.ax = (int16_t)((p[0]  << 8) | p[1]);
      s.ay = (int16_t)((p[2]  << 8) | p[3]);
      s.az = (int16_t)((p[4]  << 8) | p[5]);
      s.gx = (int16_t)((p[6]  << 8) | p[7]);
      s.gy = (int16_t)((p[8]  << 8) | p[9]);
      s.gz = (int16_t)((p[10] << 8) | p[11]);
      onMpuSample(s);
    }
    n -= k;
  }
}
