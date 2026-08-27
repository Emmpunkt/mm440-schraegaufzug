#pragma once
#include <Arduino.h>

// ============================================================
//  Fahrparameter mit Klarnamen
//
//  Kapselt die MM440-P-Nummern, damit Web-UI und Home Assistant ohne
//  Parameternummern auskommen. Alle hier gefuehrten Parameter sind
//  Float (Doppelwort) und wirken SOFORT -- deshalb duerfen sie nur bei
//  stehendem Antrieb geschrieben werden (siehe handleDriveCfgPost).
//
//  minV/maxV sind bewusst enger als der Umrichter erlaubt: sie sollen
//  Vertipper abfangen, nicht die Moeglichkeiten ausreizen. Wer mehr
//  braucht, nutzt weiterhin die rohe Parameterseite mit P-Nummer.
// ============================================================

struct DriveParam {
  uint16_t    pnu;
  const char* key;      // stabiler Schluessel fuer API/MQTT-Topics
  const char* nameDe;
  const char* nameEn;
  const char* unit;
  float       minV, maxV, step;
};

static const DriveParam DRIVE_PARAMS[] = {
  // Obergrenze = P1082 (f_max, am Gerät 85 Hz). Hoeher einzustellen brachte
  // nichts, der Umrichter begrenzt ohnehin. Ab P0310 = 50 Hz laeuft der Motor im
  // FELDSCHWAECHBEREICH: verfuegbares Moment faellt ~1/f, das Kippmoment ~1/f².
  // Beim Aufzug ist das Lastmoment aber konstant (Schwerkraft) -- die Reserve
  // schrumpft also mit steigender Frequenz. Vor Dauerbetrieb > 60 Hz einen
  // Lasttest fahren und dabei r0027 (Strom) und den Gleichlauf beobachten.
  {1001, "speed_full",  "Fahrgeschwindigkeit",     "Travel speed",  "Hz", 5.0f, 85.0f, 1.0f},
  {1002, "speed_creep", "Schleichgeschwindigkeit", "Creep speed",   "Hz", 2.0f, 30.0f, 0.5f},
  {1120, "ramp_up",     "Anfahrrampe",             "Accel ramp",    "s",  0.5f, 20.0f, 0.1f},
  {1121, "ramp_down",   "Bremsrampe",              "Decel ramp",    "s",  0.1f, 20.0f, 0.1f},
  {1216, "brake_open",  "Bremse lueften",          "Brake release", "s",  0.0f,  5.0f, 0.1f},
  {1217, "brake_close", "Bremse einfallen",        "Brake engage",  "s",  0.0f,  5.0f, 0.1f},
};
static const uint8_t DRIVE_PARAM_COUNT =
  sizeof(DRIVE_PARAMS) / sizeof(DRIVE_PARAMS[0]);

inline const DriveParam* driveParamByKey(const char* key) {
  for (uint8_t i = 0; i < DRIVE_PARAM_COUNT; i++)
    if (strcmp(DRIVE_PARAMS[i].key, key) == 0) return &DRIVE_PARAMS[i];
  return nullptr;
}
