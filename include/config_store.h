#pragma once
#include <Arduino.h>

// Zentrale Laufzeit-Konfiguration (Single-Source-of-Truth).
// Beim Boot aus NVS geladen; Defaults kommen aus config.h.
struct Config {
  uint16_t magic;          // CONFIG_MAGIC, validiert NVS-Inhalt
  uint8_t  version;        // CONFIG_VERSION
  char     deviceName[32]; // HA-Anzeigename; Quelle für Hostname/Topic
  char     wifiSsid[33];
  char     wifiPass[64];
  char     mqttHost[64];   // leer => MQTT deaktiviert
  uint16_t mqttPort;
  char     mqttUser[33];
  char     mqttPass[64];
  uint32_t ussBaud;
  uint8_t  ussSlaveAddr;
  float    refFreqHz;
  float    setpointMinHz;
  float    setpointMaxHz;
  char     language[3];    // "de" | "en" (Gerätesprache: MQTT + Web-Default)

  // --- Schleichgang-Automatik (Plan-Schritt 3) -------------------------
  // Neue Felder werden beim Laden alter NVS-Blobs mit 0 befüllt; configLoad()
  // ersetzt 0 durch die Defaults (siehe fillCreepDefaults).
  uint8_t  creepEnabled;   // 0 = Automatik aus, 1 = an
  uint16_t creepReserveMs; // Umschaltpunkt: so viel vor dem erwarteten Ende
  uint32_t travelMsUp;     // gemessene Fahrzeit Endlage->Endlage, aufwärts
  uint32_t travelMsDown;   // dito abwärts

  // --- Positionsfahrt (Plan-Schritt 4) --------------------------------
  // Streckenmaß als Wegintegral |f_ist| dt in Hz·s. Unabhängig von der
  // Fahrgeschwindigkeit: eine Fahrt im Schleichgang liefert denselben Wert
  // wie eine schnelle, weil langsamer = länger. Eine reine Zeitmessung
  // täte das nicht.
  float    distUp;         // Hz·s für die volle Strecke aufwärts
  float    distDown;       // dito abwärts
  uint8_t  gotoEnabled;    // Positionsfahrt erlaubt (0/1)

  // Ist ein echtes Netzschütz verbaut? Aktuell nein (GPIO5 unbenutzt), soll
  // aber nachgerüstet werden. Solange 0, läuft der USS-Poller unabhängig vom
  // Relais-Zustand — sonst gäbe es ohne "Netz ein" gar keine Fahrterkennung.
  // Sobald ein Schütz da ist: auf 1 setzen, dann gilt Relais aus = kein Poll.
  uint8_t  hasContactor;
};

void    configLoad();               // NVS -> globales Config; ungültig => Defaults
Config& configGet();                // Zugriff auf geladenes Config
bool    configSave(const Config& c);// Config -> NVS (atomar)
void    configFactoryReset();       // NVS-Namespace leeren
String  configHostname();           // aus deviceName, [a-z0-9-], Fallback mm440-bridge
String  configMqttBase();           // aus deviceName, [a-z0-9-], Fallback mm440
