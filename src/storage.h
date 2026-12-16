#pragma once
#include <LittleFS.h>
#include "types.h"

// ======================================================================
//  Tampon hors ligne en flash (LittleFS) : un fichier /b/<batch_id>.bin par lot
//  Utilisé uniquement par la tâche réseau (et au démarrage).
// ======================================================================
bool     fsOk = false;
uint32_t pendIds[MAX_STORED_BATCHES];
uint8_t  pendN = 0;

String pendPath(uint32_t id) { return String("/b/") + id + ".bin"; }

void storeRemove(uint32_t id) {
  LittleFS.remove(pendPath(id));
  for (uint8_t i = 0; i < pendN; i++) {
    if (pendIds[i] == id) {
      for (uint8_t j = i; j + 1 < pendN; j++) pendIds[j] = pendIds[j + 1];
      pendN--;
      break;
    }
  }
}

void storePurgeUpTo(int64_t ack) {
  while (pendN > 0 && (int64_t)pendIds[0] <= ack) storeRemove(pendIds[0]);
}

bool storeInit() {
  fsOk = LittleFS.begin(true);
  if (!fsOk) { Serial.println("LittleFS indisponible : pas de tampon hors ligne"); return false; }
  LittleFS.mkdir("/b");
  File d = LittleFS.open("/b");
  if (!d) return false;
  File e = d.openNextFile();
  while (e) {
    String n = e.name();
    int sl = n.lastIndexOf('/');
    if (sl >= 0) n = n.substring(sl + 1);
    uint32_t id = strtoul(n.c_str(), nullptr, 10);
    e.close();
    if (id > 0 && pendN < MAX_STORED_BATCHES) pendIds[pendN++] = id;
    e = d.openNextFile();
  }
  d.close();
  for (uint8_t i = 1; i < pendN; i++) {                 // tri croissant
    uint32_t v = pendIds[i]; int j = i - 1;
    while (j >= 0 && pendIds[j] > v) { pendIds[j + 1] = pendIds[j]; j--; }
    pendIds[j + 1] = v;
  }
  Serial.printf("Tampon hors ligne : %u lot(s) en attente\n", pendN);
  return true;
}

bool storeSave(const Batch& b) {
  if (!fsOk) return false;
  size_t need = sizeof(BatchMeta) + b.m.mpuN * sizeof(MpuSample) + b.m.ppgN * sizeof(PpgSample);
  while (pendN >= MAX_STORED_BATCHES || (LittleFS.totalBytes() - LittleFS.usedBytes()) < need + 8192) {
    if (pendN == 0) return false;
    Serial.printf("Flash pleine : lot %lu abandonné\n", (unsigned long)pendIds[0]);
    storeRemove(pendIds[0]);                              // on sacrifie le plus ancien
  }
  String path = pendPath(b.m.batchId);
  File f = LittleFS.open(path, FILE_WRITE);
  if (!f) return false;
  size_t w = f.write((const uint8_t*)&b.m, sizeof(BatchMeta));
  w += f.write((const uint8_t*)b.mpu, b.m.mpuN * sizeof(MpuSample));
  w += f.write((const uint8_t*)b.ppg, b.m.ppgN * sizeof(PpgSample));
  f.close();
  if (w != need) { LittleFS.remove(path); return false; }
  pendIds[pendN++] = b.m.batchId;
  return true;
}

// Source de données d'un lot : soit en RAM, soit relue depuis la flash (par blocs,
// sans jamais recharger le lot entier en mémoire).
struct BatchSource {
  BatchMeta m;
  const Batch* ram = nullptr;
  File     f;
  uint32_t mpuOff = 0, ppgOff = 0;
  uint8_t  cache[512];
  uint32_t cStart = 0, cLen = 0;

  void openRam(const Batch* b) { ram = b; m = b->m; }

  bool openFile(uint32_t id) {
    f = LittleFS.open(pendPath(id), FILE_READ);
    if (!f) return false;
    if (f.read((uint8_t*)&m, sizeof(m)) != sizeof(m)) return false;
    if (m.magic != BATCH_MAGIC || m.mpuN > MPU_CAP || m.ppgN > PPG_CAP) return false;
    if (f.size() != sizeof(m) + m.mpuN * sizeof(MpuSample) + m.ppgN * sizeof(PpgSample)) return false;
    mpuOff = sizeof(m);
    ppgOff = mpuOff + m.mpuN * sizeof(MpuSample);
    cLen = 0;
    return true;
  }

  bool rd(uint32_t off, void* dst, size_t len) {
    if (!(cLen && off >= cStart && off + len <= cStart + cLen)) {
      if (!f.seek(off)) return false;
      cLen = f.read(cache, sizeof(cache));
      cStart = off;
      if (cLen < len) { cLen = 0; return false; }
    }
    memcpy(dst, cache + (off - cStart), len);
    return true;
  }

  MpuSample mpu(uint16_t i) {
    if (ram) return ram->mpu[i];
    MpuSample s = {};
    rd(mpuOff + i * sizeof(MpuSample), &s, sizeof(s));
    return s;
  }
  PpgSample ppg(uint16_t i) {
    if (ram) return ram->ppg[i];
    PpgSample s = {};
    rd(ppgOff + i * sizeof(PpgSample), &s, sizeof(s));
    return s;
  }
  ~BatchSource() { if (f) f.close(); }
};
