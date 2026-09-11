#pragma once
#include <stdint.h>
// Vorlage fuer include/fb_secret.h (nicht versioniert, siehe .gitignore).
//
// Gemeinsamer Schluessel mit der Akku-Fernbedienung (XIAO ESP32S3, ESPHome-Config
// schraegaufzug-fernbedienung.yaml). Jedes ESP-NOW-Paket traegt einen HMAC-SHA256
// ueber diesen Schluessel; ohne passenden Schluessel lehnt remote_rx.cpp alles ab.
//
// Anlegen: 32 Zufallsbytes erzeugen (z. B. python3 -c "import secrets;
// print(secrets.token_hex(32))"), hier als Bytes eintragen und denselben Wert als
// fb_espnow_key (Hex-String) in /config/esphome/secrets.yaml hinterlegen.
static const uint8_t FB_KEY[32] = {
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};
