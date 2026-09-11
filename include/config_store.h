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

  // --- Wegbasierter Umschaltpunkt --------------------------------------
  // Der Schleichgang beginnt bei einer festen REST-STRECKE, nicht nach einer
  // festen Zeit. Entscheidend ist, dass das Wegintegral geschwindigkeits-
  // unabhängig ist: eine Kalibrierfahrt bei 20 Hz liefert denselben Hz·s-Wert
  // wie eine bei 50 Hz. Damit überlebt die Kalibrierung jede Änderung an
  // P1001/P1120/P1121 — die alte Zeitmessung tat das nicht und war nach jeder
  // Geschwindigkeitsänderung wertlos.
  float    trackLengthM;   // Streckenlänge [m], nur für Anzeige und Umrechnung
  float    creepReserveM;  // Schleichgang ab dieser Reststrecke [m]
  uint8_t  distCalUp;      // distUp stammt aus echter Messung, nicht aus Default
  uint8_t  distCalDown;    // dito abwärts

  // Ist ein echtes Netzschütz verbaut? Aktuell nein (GPIO5 unbenutzt), soll
  // aber nachgerüstet werden. Solange 0, läuft der USS-Poller unabhängig vom
  // Relais-Zustand — sonst gäbe es ohne "Netz ein" gar keine Fahrterkennung.
  // Sobald ein Schütz da ist: auf 1 setzen, dann gilt Relais aus = kein Poll.
  uint8_t  hasContactor;

  // WLAN-Sendeleistung als wifi_power_t-Rohwert (Viertel-dBm): 78=19.5dBm(max),
  // 60=15, 44=11, 20=5, 8=2 dBm. 0 = nicht setzen (Treiber-Default/Max).
  // Der ESP32-C3 Super Mini hat eine schlecht angepasste PCB-Antenne; reduzierte
  // Leistung kann den Link paradoxerweise verbessern. Über UI live einstellbar.
  int8_t   wifiTxPower;

  // --- Persistierte Position (ueberlebt Aus-/Einschalten) --------------
  // Ohne diese Felder war die Position nur im RAM: nach jedem Boot
  // pos_known=false -> der Wagen schlich von Fahrtbeginn an bis zur Endlage
  // (stoerende Referenzfahrt). Jetzt wird die zuletzt bekannte Position bei
  // jedem Fahrtende gesichert und beim Boot zurueckgelesen. Die Bremse haelt
  // den Wagen spannungslos an Ort und Stelle -> der Wert stimmt beim naechsten
  // Einschalten. Alte NVS-Blobs liefern posKnown=0 -> sicheres Altverhalten.
  uint8_t  posKnown;       // 1 = gespeicherte Position gueltig
  float    posPct;         // zuletzt bekannte Position [%], 0..100

  // --- Akku-Fernbedienung (ESP-NOW, siehe remote_rx.cpp) ---------------
  // 1 = Auf/Ab per Fernbedienung erlaubt. Alte NVS-Blobs liefern 0 = gesperrt:
  // nach dem Update bewusst AUS, bis der Nutzer am Aufzug einschaltet.
  // Stopp von der Fernbedienung wirkt unabhaengig davon immer.
  uint8_t  remoteEnabled;
};

void    configLoad();               // NVS -> globales Config; ungültig => Defaults
Config& configGet();                // Zugriff auf geladenes Config
bool    configSave(const Config& c);// Config -> NVS (atomar)
void    configFactoryReset();       // NVS-Namespace leeren
String  configHostname();           // aus deviceName, [a-z0-9-], Fallback mm440-bridge
String  configMqttBase();           // aus deviceName, [a-z0-9-], Fallback mm440
