
#pragma once

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <ArduinoJson.h>          // ArduinoJson 7.x
#include <esp_sntp.h>

#include "types.h"
#include "storage.h"

// ======================================================================
//  RÉSEAU : WiFi + NTP + HTTP + PROFIL
//
//  Fonctionnement dans une tâche FreeRTOS séparée.
//  La boucle principale (capteurs, écran) n'est jamais bloquée
//  par les opérations réseau.
//
//  LOGS : WIFI / NTP / HTTP / BATCH / QUEUE / STORAGE / PROFILE
// ======================================================================


// ======================================================================
//  VARIABLES GLOBALES
// ======================================================================

static int64_t  gAck = -1;
static uint32_t nextSendOk = 0;
static bool     sntpStarted = false;


// ======================================================================
//  WIFI
// ======================================================================

static bool wifiUp() {
  return WiFi.status() == WL_CONNECTED;
}


// ======================================================================
//  CALLBACK NTP
// ======================================================================

void onTimeSync(struct timeval* tv) {

  ntpSynced = true;
  everSynced = true;

  Serial.println("[NTP] Synchronisation horaire réussie !");

  if (tv != nullptr) {
    Serial.printf("[NTP] Epoch : %lld\n",
                  (long long)tv->tv_sec);
  }
}


// ======================================================================
//  ÉCRITURE HTTP CHUNKED PAR BLOCS DE 1 KO
// ======================================================================

class ChunkWriter : public Print {

 public:

  explicit ChunkWriter(Client& c) : cl(c) {}

  size_t write(uint8_t b) override {
    return write(&b, 1);
  }

  size_t write(const uint8_t* p, size_t len) override {

    size_t total = len;

    while (len) {

      size_t k = min(len, sizeof(buf) - n);

      memcpy(buf + n, p, k);

      n += k;
      p += k;
      len -= k;

      if (n == sizeof(buf)) {
        flushChunk();
      }
    }

    return total;
  }

  void flushChunk() {

    if (n && ok) {

      char h[12];

      int hl = snprintf(h, sizeof(h), "%X\r\n", (unsigned)n);

      ok = ok
        && cl.write((const uint8_t*)h, hl) == (size_t)hl
        && cl.write(buf, n) == n
        && cl.write((const uint8_t*)"\r\n", 2) == 2;
    }

    n = 0;
  }

  bool finish() {

    flushChunk();

    ok = ok &&
      cl.write((const uint8_t*)"0\r\n\r\n", 5) == 5;

    return ok;
  }

 private:

  Client& cl;

  uint8_t buf[1024];

  size_t n = 0;

  bool ok = true;
};


// ======================================================================
//  CONSTRUCTION DU JSON DU LOT
// ======================================================================

static void writeBatchJson(Print& o, BatchSource& s, bool buffered) {

  char line[224];
  char iso[40];

  const BatchMeta& m = s.m;

  int n;


  // --------------------------------------------------
  // Métadonnées générales
  // --------------------------------------------------

  fmtIso(epochMs(), iso, sizeof(iso));

  n = snprintf(line, sizeof(line),

    "{\"schema_version\":%d,\"device_id\":\"%s\",\"batch_id\":%lu,\"sent_at\":\"%s\","
    "\"buffered\":%s,\"profile_version\":%lu,",

    SCHEMA_VERSION,
    DEVICE_ID,
    (unsigned long)m.batchId,
    iso,
    buffered ? "true" : "false",
    (unsigned long)m.profileVersion
  );

  o.write((const uint8_t*)line, n);


  // --------------------------------------------------
  // MPU6050
  // --------------------------------------------------

  fmtIso(m.mpuStartMs, iso, sizeof(iso));

  n = snprintf(line, sizeof(line),

    "\"mpu6050\":{\"start_time\":\"%s\",\"sample_rate_hz\":%d,\"accel_range_g\":%d,"
    "\"gyro_range_dps\":%d,\"temperature_c\":%.1f,\"samples\":[",

    iso,
    MPU_RATE_HZ,
    MPU_ACCEL_RANGE_G,
    MPU_GYRO_RANGE_DPS,
    m.tempC
  );

  o.write((const uint8_t*)line, n);


  for (uint16_t i = 0; i < m.mpuN; i++) {

    MpuSample q = s.mpu(i);

    n = snprintf(line, sizeof(line),

      "%s{\"t_ms\":%lu,\"accel_g\":{\"x\":%.4f,\"y\":%.4f,\"z\":%.4f},"
      "\"gyro_dps\":{\"x\":%.2f,\"y\":%.2f,\"z\":%.2f}}",

      i ? "," : "",

      (unsigned long)(i * 1000UL / MPU_RATE_HZ),

      q.ax / MPU_ACCEL_LSB,
      q.ay / MPU_ACCEL_LSB,
      q.az / MPU_ACCEL_LSB,

      q.gx / MPU_GYRO_LSB,
      q.gy / MPU_GYRO_LSB,
      q.gz / MPU_GYRO_LSB
    );

    o.write((const uint8_t*)line, n);
  }


  // --------------------------------------------------
  // MAX30102
  // --------------------------------------------------

  fmtIso(m.ppgStartMs, iso, sizeof(iso));

  n = snprintf(line, sizeof(line),

    "]},\"max30102\":{\"start_time\":\"%s\",\"sample_rate_hz\":%d,\"samples\":[",

    iso,
    PPG_RATE_HZ
  );

  o.write((const uint8_t*)line, n);


  for (uint16_t i = 0; i < m.ppgN; i++) {

    PpgSample q = s.ppg(i);

    n = snprintf(line, sizeof(line),

      "%s{\"t_ms\":%lu,\"red\":%lu,\"ir\":%lu}",

      i ? "," : "",

      (unsigned long)(i * 1000UL / PPG_RATE_HZ),

      (unsigned long)q.red,
      (unsigned long)q.ir
    );

    o.write((const uint8_t*)line, n);
  }


  // --------------------------------------------------
  // Métriques locales
  // --------------------------------------------------

  char bpm[12];
  char spo2[12];
  char bat[12];

  if (m.bpm > 0)
    snprintf(bpm, sizeof(bpm), "%u", m.bpm);
  else
    strcpy(bpm, "null");

  if (m.spo2Valid)
    snprintf(spo2, sizeof(spo2), "%d", m.spo2);
  else
    strcpy(spo2, "null");

  if (m.battery >= 0)
    snprintf(bat, sizeof(bat), "%d", m.battery);
  else
    strcpy(bat, "null");


  n = snprintf(line, sizeof(line),

    "]},\"local_metrics\":{\"steps\":%lu,\"heart_rate_bpm\":%s,\"spo2_percent\":%s,"
    "\"spo2_valid\":%s,\"calories_walk_kcal\":%u,\"battery_percent\":%s}}",

    (unsigned long)m.steps,

    bpm,
    spo2,

    m.spo2Valid ? "true" : "false",

    m.kcal,

    bat
  );

  o.write((const uint8_t*)line, n);
}


// ======================================================================
//  TRAITEMENT DE LA RÉPONSE DE L'API
// ======================================================================

static void applyReply(const String& body) {

  gAck = -1;

  if (!body.length()) {

    Serial.println("[HTTP][ATTENTION] Corps de réponse vide");

    return;
  }


  JsonDocument d;

  DeserializationError error = deserializeJson(d, body);

  if (error) {

    Serial.printf("[HTTP][ERREUR] JSON invalide : %s\n",
                  error.c_str());

    return;
  }


  // --------------------------------------------------
  // Réception du profil
  // --------------------------------------------------

  Profile p = profileGet();

  uint32_t pv = d["profile_version"] | 0u;

  if (pv > p.version) {

    Serial.printf("[PROFILE] Nouveau profil reçu : v%lu\n",
                  (unsigned long)pv);

    p.version = pv;

    p.weightKg = d["weight_kg"] | p.weightKg;

    p.heightCm = d["height_cm"] | p.heightCm;

    p.goalSteps =
      d["goals"]["daily_steps"] | p.goalSteps;

    p.goalKcal =
      d["goals"]["daily_calories_kcal"] | p.goalKcal;

    p.batchIntervalS =
      d["settings"]["batch_interval_s"] | p.batchIntervalS;

    const char* pname = d["patient_name"] | "";
    if (pname[0] != '\0') {
      strncpy(p.patientName, pname, sizeof(p.patientName) - 1);
      p.patientName[sizeof(p.patientName) - 1] = '\0';
      gPatientBannerUntilMs = millis() + 4000;
    }

    // Les fréquences MPU et PPG restent fixes :
    // MPU = 50 Hz / PPG = 100 Hz.

    profileSet(p);

    Serial.println("[PROFILE] Profil appliqué et sauvegardé");

  } else {

    Serial.printf("[PROFILE] Aucun nouveau profil (version actuelle : %lu)\n",
                  (unsigned long)p.version);
  }


  // --------------------------------------------------
  // ACK
  // --------------------------------------------------

  if (d["ack"]["last_batch_id"].is<int64_t>()) {

    gAck = d["ack"]["last_batch_id"].as<int64_t>();

    Serial.printf("[BATCH] ACK serveur : %lld\n",
                  (long long)gAck);

  } else {

    Serial.println("[BATCH][ATTENTION] Aucun ACK valide dans la réponse");
  }

  // --------------------------------------------------
  // Vibration / Alerte à distance ("vibrate": true)
  // --------------------------------------------------

  if (d["vibrate"] | false) {

    const char* pattern = d["vibrate_pattern"] | "manual";

    Serial.printf("[VIBRATE] Ordre reçu du serveur (%s)\n", pattern);

#if USE_CHIME
    startChime(strcmp(pattern, "alert") == 0 ? 3 : 2);
#endif
  }
}


// ======================================================================
//  ENVOI HTTP
// ======================================================================

template <class C>
static bool postOn(
  C& cl,
  BatchSource& src,
  bool buffered,
  String& body,
  int& status
) {

  Serial.println();
  Serial.println("========== HTTP POST ==========");

  Serial.printf("[HTTP] Serveur : %s:%d\n",
                API_HOST, API_PORT);

  Serial.printf("[HTTP] Endpoint : %s\n", API_PATH);

  Serial.printf("[HTTP] Batch ID : %lu\n",
                (unsigned long)src.m.batchId);

  Serial.printf("[HTTP] Mode : %s\n",
                buffered ? "BUFFERED" : "DIRECT");


  // --------------------------------------------------
  // Connexion
  // --------------------------------------------------

  cl.setTimeout(10);

  Serial.println("[HTTP] Connexion au serveur...");

  if (!cl.connect(API_HOST, API_PORT)) {

    Serial.println("[HTTP][ERREUR] Connexion impossible");

    return false;
  }

  Serial.println("[HTTP] Connexion établie");


  // --------------------------------------------------
  // En-têtes HTTP
  // --------------------------------------------------

  cl.printf(

    "POST %s HTTP/1.1\r\n"
    "Host: %s\r\n"
    "Content-Type: application/json\r\n"
    "Transfer-Encoding: chunked\r\n"
    "Connection: close\r\n",

    API_PATH,
    API_HOST
  );


  if (strlen(API_TOKEN)) {

    cl.printf("Authorization: Bearer %s\r\n",
              API_TOKEN);
  }

  cl.print("\r\n");


  // --------------------------------------------------
  // Envoi JSON
  // --------------------------------------------------

  ChunkWriter cw(cl);

  Serial.println("[HTTP] Sérialisation et envoi du JSON...");

  writeBatchJson(cw, src, buffered);


  if (!cw.finish()) {

    Serial.println("[HTTP][ERREUR] Échec de l'envoi des chunks");

    cl.stop();

    return false;
  }

  Serial.println("[HTTP] Corps JSON envoyé avec succès");


  // --------------------------------------------------
  // Réception réponse
  // --------------------------------------------------

  String resp;

  resp.reserve(768);

  uint32_t t0 = millis();

  Serial.println("[HTTP] Attente de la réponse serveur...");


  while (
    (cl.connected() || cl.available()) &&
    millis() - t0 < 15000
  ) {

    while (cl.available()) {

      char ch = cl.read();

      if (resp.length() < 2048) {
        resp += ch;
      }
    }

    delay(5);
  }


  bool timedOut = (millis() - t0 >= 15000);

  if (timedOut) {

    Serial.println("[HTTP][ATTENTION] Timeout de réception");
  }


  cl.stop();


  // --------------------------------------------------
  // Analyse réponse
  // --------------------------------------------------

  Serial.printf("[HTTP] Taille réponse : %u octets\n",
                (unsigned)resp.length());


  if (!resp.startsWith("HTTP/")) {

    Serial.println("[HTTP][ERREUR] Réponse HTTP invalide");

    return false;
  }


  status = resp.substring(9, 12).toInt();

  Serial.printf("[HTTP] Status HTTP : %d\n", status);


  int a = resp.indexOf('{');

  int b = resp.lastIndexOf('}');


  body = (a >= 0 && b > a)
    ? resp.substring(a, b + 1)
    : String();


  if (!body.length()) {

    Serial.println("[HTTP][ATTENTION] Aucun JSON trouvé dans la réponse");

  } else {

    Serial.printf("[HTTP] JSON reçu : %u octets\n",
                  (unsigned)body.length());
  }


  if (timedOut) {
    return false;
  }


  Serial.println("========== FIN HTTP ==========");

  return true;
}


// ======================================================================
//  POST BATCH
// ======================================================================

static bool postBatch(BatchSource& src, bool buffered) {

  Serial.printf(
    "\n[BATCH] Début envoi du lot %lu (%s)\n",

    (unsigned long)src.m.batchId,

    buffered ? "BUFFERED" : "DIRECT"
  );


  String body;

  int status = 0;

  bool ok;


  // --------------------------------------------------
  // TLS ou HTTP
  // --------------------------------------------------

#if API_USE_TLS

  Serial.println("[HTTP] Utilisation de TLS");

  WiFiClientSecure c;

  #ifdef API_ROOT_CA

    c.setCACert(API_ROOT_CA);

  #else

    Serial.println("[HTTP][ATTENTION] TLS sans vérification du certificat");

    c.setInsecure();

  #endif

  ok = postOn(c, src, buffered, body, status);

#else

  Serial.println("[HTTP] Utilisation de HTTP non chiffré");

  WiFiClient c;

  ok = postOn(c, src, buffered, body, status);

#endif


  // --------------------------------------------------
  // Vérification HTTP
  // --------------------------------------------------

  if (!ok || status < 200 || status >= 300) {

    Serial.printf(
      "[BATCH][ERREUR] Échec du lot %lu (ok=%d, HTTP=%d)\n",

      (unsigned long)src.m.batchId,

      ok,

      status
    );

    return false;
  }


  Serial.println("[BATCH] Réponse HTTP valide");


  // --------------------------------------------------
  // Traitement réponse API
  // --------------------------------------------------

  applyReply(body);


  // --------------------------------------------------
  // Vérification ACK
  // --------------------------------------------------

  Serial.printf("[BATCH] Vérification ACK : reçu=%lld / attendu=%lu\n",

                (long long)gAck,

                (unsigned long)src.m.batchId);


  if (gAck < (int64_t)src.m.batchId) {

    Serial.println("[BATCH][ATTENTION] Lot non confirmé par le serveur");

    return false;
  }


  Serial.printf(
    "[BATCH] Lot %lu envoyé et confirmé avec succès (%s)\n",

    (unsigned long)src.m.batchId,

    buffered ? "BUFFERED" : "DIRECT"
  );


  return true;
}


// ======================================================================
//  GESTION DES NOUVEAUX LOTS
// ======================================================================

static void handleFresh(Batch* b) {

  Serial.println();
  Serial.println("========== NOUVEAU LOT ==========");

  Serial.printf("[QUEUE] Lot reçu : %lu\n",
                (unsigned long)b->m.batchId);


  bool sent = false;


  // --------------------------------------------------
  // Tentative d'envoi direct
  // --------------------------------------------------

  if (wifiUp() && everSynced && pendN == 0 && millis() >= nextSendOk) {

    Serial.println("[QUEUE] Conditions réunies pour l'envoi direct");

    {
      BatchSource s;

      s.openRam(b);

      sent = postBatch(s, false);
    }


    if (!sent) {

      Serial.println("[QUEUE] Échec de l'envoi direct");

      nextSendOk = millis() + SEND_RETRY_MS;

    } else {

      Serial.println("[QUEUE] Envoi direct terminé");

      if (gAck >= 0) {

        Serial.printf("[STORAGE] Nettoyage des lots jusqu'à ACK %lld\n",
                      (long long)gAck);

        storePurgeUpTo(gAck);
      }
    }

  } else {

    Serial.println("[QUEUE] Envoi direct impossible");

    if (!wifiUp()) {
      Serial.println("[QUEUE] Cause : WiFi déconnecté");
    }

    if (!everSynced) {
      Serial.println("[QUEUE] Cause : heure non synchronisée");
    }

    if (pendN > 0) {
      Serial.printf("[QUEUE] Cause : %u lot(s) en attente\n",
                    (unsigned)pendN);
    }

    if (millis() < nextSendOk) {
      Serial.println("[QUEUE] Cause : délai avant nouvel essai");
    }
  }


  // --------------------------------------------------
  // Sauvegarde en flash si non envoyé
  // --------------------------------------------------

  if (!sent) {

    Serial.printf("[STORAGE] Sauvegarde du lot %lu en flash...\n",
                  (unsigned long)b->m.batchId);


    if (!storeSave(*b)) {

      Serial.printf(
        "[STORAGE][ERREUR] Lot %lu perdu : sauvegarde impossible\n",

        (unsigned long)b->m.batchId
      );

    } else {

      Serial.printf(
        "[STORAGE] Lot %lu sauvegardé avec succès\n",

        (unsigned long)b->m.batchId
      );
    }
  }


  // --------------------------------------------------
  // Libération du buffer
  // --------------------------------------------------

  if (xQueueSend(gFreeQ, &b, 0) != pdTRUE) {

    Serial.println("[QUEUE][ERREUR] Impossible de rendre le buffer");

  } else {

    Serial.println("[QUEUE] Buffer rendu à l'acquisition");
  }


  Serial.println("========== FIN NOUVEAU LOT ==========");
}


// ======================================================================
//  ENVOI DES LOTS EN ATTENTE
// ======================================================================

static void drainOne() {

  if (!pendN || millis() < nextSendOk) {
    return;
  }


  uint32_t id = pendIds[0];

  Serial.println();
  Serial.println("========== DRAIN STORAGE ==========");

  Serial.printf("[QUEUE] Traitement du lot en attente : %lu\n",
                (unsigned long)id);


  bool ok = false;

  bool readable = true;


  // --------------------------------------------------
  // Lecture du fichier
  // --------------------------------------------------

  {
    BatchSource s;

    Serial.printf("[STORAGE] Ouverture du lot %lu...\n",
                  (unsigned long)id);

    readable = s.openFile(id);


    if (readable) {

      Serial.println("[STORAGE] Fichier ouvert avec succès");

      ok = postBatch(s, true);

    } else {

      Serial.println("[STORAGE][ERREUR] Lecture du fichier impossible");
    }

  } // Le fichier est refermé ici, avant suppression.


  // --------------------------------------------------
  // Fichier corrompu
  // --------------------------------------------------

  if (!readable) {

    Serial.printf("[STORAGE] Suppression du lot corrompu : %lu\n",
                  (unsigned long)id);

    storeRemove(id);

    return;
  }


  // --------------------------------------------------
  // Envoi réussi
  // --------------------------------------------------

  if (ok) {

    Serial.printf("[STORAGE] Lot %lu confirmé par le serveur\n",
                  (unsigned long)id);

    Serial.printf("[STORAGE] Suppression du lot %lu\n",
                  (unsigned long)id);

    storeRemove(id);


    if (gAck >= 0) {

      Serial.printf("[STORAGE] Nettoyage jusqu'à ACK %lld\n",
                    (long long)gAck);

      storePurgeUpTo(gAck);
    }


    Serial.println("[QUEUE] Traitement du lot terminé");

  } else {

    Serial.printf(
      "[STORAGE][ATTENTION] Échec du lot %lu, nouvel essai programmé\n",

      (unsigned long)id
    );

    nextSendOk = millis() + SEND_RETRY_MS;
  }


  Serial.println("========== FIN DRAIN STORAGE ==========");
}


// ======================================================================
//  GESTION WIFI + NTP
// ======================================================================

static void wifiManage() {

  static bool connecting = false;

  static bool wasUp = false;

  static uint32_t startTs = 0;

  static uint32_t nextTry = 0;


  // --------------------------------------------------
  // WiFi connecté
  // --------------------------------------------------

  if (wifiUp()) {

    if (!wasUp) {

      Serial.println();
      Serial.println("[WIFI] Connexion établie !");

      Serial.printf("[WIFI] SSID : %s\n",
                    WiFi.SSID().c_str());

      Serial.printf("[WIFI] Adresse IP : %s\n",
                    WiFi.localIP().toString().c_str());

      Serial.printf("[WIFI] RSSI : %d dBm\n",
                    WiFi.RSSI());
    }


    connecting = false;

    wasUp = true;


    // --------------------------------------------------
    // Démarrage NTP
    // --------------------------------------------------

    if (!sntpStarted) {

      Serial.println("[NTP] Démarrage de la synchronisation...");

      // Enregistrement du callback avant le démarrage SNTP.
      sntp_set_time_sync_notification_cb(onTimeSync);

      configTzTime(
        TZ_INFO,
        NTP_SRV_1,
        NTP_SRV_2
      );

      sntpStarted = true;
    }

    return;
  }


  // --------------------------------------------------
  // WiFi déconnecté
  // --------------------------------------------------

  if (wasUp) {

    Serial.println("[WIFI][ATTENTION] Connexion perdue");

    wasUp = false;
  }


  // --------------------------------------------------
  // Connexion en cours
  // --------------------------------------------------

  if (connecting) {

    if (millis() - startTs > WIFI_TIMEOUT_MS) {

      Serial.println("[WIFI][ERREUR] Timeout de connexion");

      WiFi.disconnect();

      connecting = false;

      nextTry = millis() + WIFI_RETRY_MS;

      Serial.println("[WIFI] Nouvelle tentative programmée");
    }

    return;
  }


  // --------------------------------------------------
  // Nouvelle tentative
  // --------------------------------------------------

  if ((int32_t)(millis() - nextTry) >= 0) {

    Serial.println();

    Serial.printf("[WIFI] Connexion au réseau : %s\n",
                  WIFI_SSID);

    WiFi.begin(WIFI_SSID, WIFI_PASS);

    connecting = true;

    startTs = millis();
  }
}


// ======================================================================
//  TÂCHE RÉSEAU FREERTOS
// ======================================================================

static void netTask(void*) {

  Serial.println();
  Serial.println("================================");
  Serial.println("[NETWORK] Démarrage de netTask");
  Serial.println("================================");


  // --------------------------------------------------
  // Configuration WiFi
  // --------------------------------------------------

  WiFi.mode(WIFI_STA);

  WiFi.setAutoReconnect(false);

  Serial.println("[WIFI] Mode station activé");


  // --------------------------------------------------
  // Boucle principale de la tâche
  // --------------------------------------------------

  for (;;) {

    Batch* b;


    // ----------------------------------------------
    // Traitement des nouveaux lots
    // ----------------------------------------------

    while (xQueueReceive(gReadyQ, &b, 0) == pdTRUE) {

      handleFresh(b);
    }


    // ----------------------------------------------
    // Gestion connexion WiFi
    // ----------------------------------------------

    wifiManage();


    // ----------------------------------------------
    // Envoi des lots en attente
    // ----------------------------------------------

    if (wifiUp() && everSynced) {

      drainOne();
    }


    // ----------------------------------------------
    // Pause FreeRTOS
    // ----------------------------------------------

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}
