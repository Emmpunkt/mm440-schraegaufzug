#pragma once
#include <Arduino.h>
#include "uss_master.h"
#include "config_store.h"
#include "mm440.h"

// ============================================================
//  Zustandsmaschine: Netzschütz (Relais) + USS + Betriebslogik
// ============================================================

enum class DriveState : uint8_t {
  MAINS_OFF = 0,   // Relais aus, Umrichter spannungslos
  BOOTING,         // Relais an, Umrichter fährt hoch
  READY,           // Kommunikation ok, Motor steht
  RUNNING,         // Motor läuft
  FAULT,           // Antrieb meldet Störung
  COMM_LOST        // Relais an, aber keine USS-Antwort
};

const char* driveStateName(DriveState s);

class DriveControl {
public:
  void begin(const Config& c);
  void loop();                       // zyklisch aus main-loop aufrufen

  // Befehle
  // Not-Aus-Reset / Start: 500-ms-Impuls auf GPIO5, parallel zum Handtaster am
  // XPS-AK-Sicherheitsrelais. Nur eine ANFORDERUNG -- das XPS gibt nur frei, wenn
  // keine Not-Aus-Lage ansteht, und ein Reset schaltet nur Leistung, keine Fahrt.
  // Das Netz selbst schaltet der externe (WLAN-)Automat, nicht mehr der ESP.
  void resetPulse();
  void run(bool on);                 // EIN/AUS1
  void setSetpointHz(float hz);      // begrenzt auf SETPOINT_MIN/MAX
  void reverse(bool rev);
  void ackFault();

  // Status
  DriveState state() const { return _state; }
  bool  resetActive() const { return _resetPulseUntil != 0; } // Reset-Impuls laeuft
  bool  running() const;
  bool  fault() const;
  bool  alarm() const;
  float actualHz() const;            // aus HIW skaliert
  float setpointHz() const { return _setpointHz; }
  uint16_t zsw() const { return _uss.zsw(); }
  // Kein echtes Netzschuetz verbaut -> _relayOn ist hier kein Kriterium mehr
  // (sonst meldet HA dauerhaft "keine Kommunikation", obwohl USS laeuft).
  bool  commOk() const { return _commFails == 0 && _state != DriveState::BOOTING
                             && _state != DriveState::COMM_LOST; }
  float currentA() const { return _currentA; }
  float dcLinkV()  const { return _dcLinkV; }
  float outVoltV() const { return _outVoltV; }
  uint16_t faultNum() const { return _faultNum; }
  uint16_t warnNum()  const { return _warnNum; }

  // Parameterzugriff (Durchreiche an USS, nur bei aktiver Kommunikation)
  bool readParam(uint16_t pnu, uint8_t index, uint32_t& value, uint16_t& err);
  bool writeParam(uint16_t pnu, uint8_t index, uint32_t value, bool dw, uint16_t& err);
  bool saveToEeprom(uint16_t& err);  // P0971 = 1

  // --- r2036-Feasibility (Plan-Schritt 1) -------------------------------
  // Setzt zusaetzliche Bits im gesendeten Steuerwort, die jeden Zyklus
  // ueberleben (applyControlWord() ODER-t sie ein). Nur fuer den Test der
  // BiCo-Einspeisung gedacht -- NICHT sicherheitsrelevant, kein Motorstart
  // (P0700=2 -> STW ist keine Befehlsquelle, HSW bleibt 0).
  void setTestBits(uint16_t mask);
  uint16_t testBits() const { return _testBits; }
  uint16_t stw() const { return _uss.stw(); }
  bool pokeExchange();               // einen USS-Zyklus erzwingen

  // --- Schleichgang (Plan-Schritt 3, seit 2026-07-20 ueber Hardware) ---
  // Schleichgang laeuft nicht mehr ueber STW-Bit 14, sondern ueber PIN_CREEP:
  // LOW = PhotoMOS aus -> Vorendschalter-Kette offen -> MM440-DIN6 Low -> FFB
  // waehlt FF2 (P1002) statt FF1 (P1001). Der Vorendschalter liegt in derselben
  // Kette und erzwingt Schleichgang autark, auch ohne ESP. KEIN Fahrbefehl.
  void setCreep(bool on);
  bool creep() const { return _creepOn; }

  // Fahrterkennung / Zeitmessung
  enum class Dir : uint8_t { NONE = 0, UP, DOWN };
  bool     traveling()   const { return _travelActive; }
  Dir      travelDir()   const { return _travelDir; }
  uint32_t travelMs()    const;      // seit Fahrtbeginn, 0 wenn keine Fahrt
  bool     creepAuto()   const { return _creepAuto; }   // von der Automatik gesetzt
  uint16_t din()         const { return _din; }
  bool     endOben()     const { return (_din & DIN::END_OBEN)  == 0; }  // betätigt
  bool     endUnten()    const { return (_din & DIN::END_UNTEN) == 0; }
  bool     calibrated()  const { return _calibratedUp || _calibratedDown; }
  uint32_t lastTravelMs() const { return _lastTravelMs; }  // letzte Vollfahrt

  // --- Positionsfahrt (Plan-Schritt 4) ---------------------------------
  // Position als Prozent der Strecke: 0 % = untere Endlage, 100 % = obere.
  // Geschaetzt aus dem Wegintegral |f_ist| dt, an jeder Endlage neu
  // referenziert. Ohne Geber gibt es keine echte Messung -- die Schaetzung
  // driftet zwischen zwei Endlagenfahrten und ist nur so gut wie die
  // letzte Referenzierung.
  bool  posKnown() const { return _posKnown; }
  float posPct()   const { return _posPct; }
  float posM()     const { return _posPct / 100.0f * configGet().trackLengthM; }
  // Ist der wegbasierte Umschaltpunkt einsatzbereit? Braucht eine referenzierte
  // Position UND ein gemessenes Streckenmass fuer die jeweilige Richtung.
  // Sonst laeuft die Automatik im alten Zeitmodus (siehe travelTick()).
  bool  distCal(Dir d) const {
    return (d == Dir::UP) ? configGet().distCalUp : configGet().distCalDown;
  }
  bool  creepByPath() const {
    return _posKnown && configGet().distCalUp && configGet().distCalDown;
  }
  bool  gotoActive() const { return _gotoActive; }
  float gotoTarget() const { return _gotoTarget; }
  const char* gotoError() const { return _gotoErr; }

  // Zielfahrt starten. false = abgelehnt (Grund steht in gotoError()).
  bool gotoPct(float target);
  void gotoAbort();                  // Zielfahrt abbrechen + Stopp senden

  // Referenzfahrt manuell scharfstellen: Position auf "unbekannt" setzen und
  // das im NVS persistieren. Die naechste vom Nutzer ausgeloeste Fahrt schleicht
  // dann von Anfang an bis zur Endlage und referenziert sich dort neu. KEIN
  // autonomes Losfahren -- nur der naechste Fahrbefehl wird zur Referenzfahrt.
  void requestHoming();

  void liftUp();                     // Fahrbefehle als STW-Impuls
  void liftDown();
  void liftStop();

  const UssStats& ussStats() const { return _uss.stats(); }

private:
  void applyControlWord();
  void relayWrite(bool on);
  void pollExtra();                  // rotierender PKW-Zusatz-Read
  void travelTick();                 // Fahrterkennung + Schleichgang-Automatik
  void posTick(uint32_t nowMs);      // Positionsschaetzung fortschreiben
  void stwPulseBit(uint8_t bit, uint32_t ms);   // Impuls mit Mindestdauer [ms]

  UssMaster _uss;
  DriveState _state = DriveState::BOOTING;
  bool _relayOn = false;
  uint32_t _resetPulseUntil = 0;     // Ende des GPIO5-Reset-Impulses (0 = inaktiv)
  bool _runRequest = false;
  bool _reverse = false;
  float _setpointHz = 0.0f;
  float _refFreqHz = 50.0f;
  float _setpointMinHz = 0.0f;
  float _setpointMaxHz = 50.0f;
  uint8_t _ackCycles = 0;            // Quittier-Flanke über n Zyklen
  uint16_t _testBits = 0;            // Zusatzbits im STW (r2036-Feasibility)
  bool _creepOn = true;              // Schleichgang-Ausgang; true = schleichen (sicherer Default)

  // Schleichgang-Automatik
  uint16_t _din = 0xFFFF;            // r0722, Default: alles "frei"
  bool     _travelActive = false;
  bool     _creepAuto = false;       // Schleichgang von der Automatik gesetzt
  bool     _startedAtEnd = false;    // Fahrt begann in einer Endlage
  bool     _endSeen = false;         // Ziel-Endschalter sprach waehrend der Fahrt an
  bool     _startSwWas = false;      // Start-Endschalter im letzten Tick betaetigt?

  // Positionsfahrt
  bool     _posKnown = false;        // erst nach Referenzierung an einer Endlage
  float    _posPct = 0.0f;
  float    _distAcc = 0.0f;          // Wegintegral der laufenden Fahrt [Hz*s]
  float    _distPendUp = 0.0f;       // verworfene Messung, wartet auf Bestaetigung
  float    _distPendDown = 0.0f;
  bool     _distForceUp = false;     // naechste Vollfahrt kalibriert ohne Fenster
  bool     _distForceDown = false;
  uint32_t _lastPosTick = 0;
  bool     _gotoActive = false;
  float    _gotoTarget = 0.0f;
  const char* _gotoErr = "";
  uint32_t _travelLimitMs = 0;       // Zwangsstopp, wenn Fahrt zu lang dauert
  bool     _calibratedUp = false, _calibratedDown = false;
  Dir      _travelDir = Dir::NONE;
  uint32_t _travelStart = 0;
  uint32_t _lastTravelMs = 0;
  uint32_t _bootStart = 0;
  uint32_t _lastPoll = 0;
  uint16_t _commFails = 0;
  float _currentA = 0, _dcLinkV = 0, _outVoltV = 0;
  uint16_t _faultNum = 0, _warnNum = 0;
  uint8_t _pollIdx = 0;
};
