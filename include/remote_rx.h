#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>
#include "drive_control.h"

// ============================================================
//  ESP-NOW-Empfang der Akku-Fernbedienung (XIAO ESP32S3, ESPHome)
//  Details und Sicherheitsregeln siehe remote_rx.cpp.
// ============================================================

void remoteBegin(DriveControl& drive);   // nach webBegin(), nur im STA-Modus
void remoteLoop();                        // aus loop(): empfangene Befehle ausfuehren
void remoteStatusJson(JsonObject o);      // Zustand fuer /api/status
