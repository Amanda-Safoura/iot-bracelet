#pragma once
// ⚠ Ne partage jamais ce fichier (dépôt Git, cours vendus, etc.)

#define WIFI_SSID   "TECNO SPARK 20"
#define WIFI_PASS   "Andrysse05"

#define DEVICE_ID   "BRACELET_01"

#define API_HOST    "iot-we96.onrender.com"
#define API_PORT    443
#define API_PATH    "/api/iot/ingest"
#define API_USE_TLS 1          // 1 = HTTPS, 0 = HTTP simple (tests sur réseau local)
#define API_TOKEN   "aedbf7b8527bb57d70e53d23f67aa7e5da955eb212dce1c420fe637e2564b1e7"         // "" = pas d'en-tête Authorization ; sinon "Bearer <token>"
// Pour vérifier le certificat du serveur, définis API_ROOT_CA (PEM) ; sinon TLS non vérifié (tests)
// #define API_ROOT_CA "-----BEGIN CERTIFICATE-----\n...\n-----END CERTIFICATE-----\n"
