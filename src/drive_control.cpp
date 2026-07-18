#include "drive_control.h"
#include "config.h"
#include "mm440.h"
#include "mm440_faults.h"
#include <string.h>

const char* driveStateName(DriveState s) {
  switch (s) {
    case DriveState::MAINS_OFF: return "MAINS_OFF";
    case DriveState::BOOTING:   return "BOOTING";
    case DriveState::READY:     return "READY";
    case DriveState::RUNNING:   return "RUNNING";
    case DriveState::FAULT:     return "FAULT";
    case DriveState::COMM_LOST: return "COMM_LOST";
  }
  return "?";
}

void DriveControl::relayWrite(bool on) {
  _relayOn = on;
  digitalWrite(PIN_RELAY, (on == RELAY_ACTIVE_HIGH) ? HIGH : LOW);
}

void DriveControl::begin(const Config& c) {
  pinMode(PIN_RELAY, OUTPUT);
  relayWrite(false);
  _refFreqHz     = c.refFreqHz;
  _setpointMinHz = c.setpointMinHz;
  _setpointMaxHz = c.setpointMaxHz;
  _uss.begin(Serial1, c.ussBaud, PIN_RS485_TX, PIN_RS485_RX,
             PIN_RS485_DE, c.ussSlaveAddr);
  _uss.setControl(STW::READY, 0);
}

bool DriveControl::running() const { return _uss.zsw() & ZSW::RUNNING; }
bool DriveControl::fault()   const { return _uss.zsw() & ZSW::FAULT; }
bool DriveControl::alarm()   const { return _uss.zsw() & ZSW::ALARM; }

float DriveControl::actualHz() const {
  return (float)_uss.hiw() * _refFreqHz / (float)USS_FULLSCALE;
}

void DriveControl::mainsOn() {
  if (_relayOn) return;
  relayWrite(true);
  _bootStart = millis();
  _commFails = 0;
  _state = DriveState::BOOTING;
}

void DriveControl::mainsOff() {
  // Sicherheit: Motor erst stoppen, dann Schütz fallen lassen
  _runRequest = false;
  if (_relayOn && commOk() && running()) {
    applyControlWord();
    for (uint8_t i = 0; i < 30 && running(); i++) { // max ~3 s Auslauf abwarten
      _uss.exchange();
      delay(100);
    }
  }
  relayWrite(false);
  _state = DriveState::MAINS_OFF;
}

void DriveControl::run(bool on) {
  _runRequest = on;
  applyControlWord();
}

void DriveControl::setSetpointHz(float hz) {
  _setpointHz = constrain(hz, _setpointMinHz, _setpointMaxHz);
  applyControlWord();
}

void DriveControl::reverse(bool rev) {
  _reverse = rev;
  applyControlWord();
}

void DriveControl::ackFault() {
  _ackCycles = 3;          // Quittierbit über 3 Zyklen setzen (Flanke)
  applyControlWord();
}

void DriveControl::applyControlWord() {
  uint16_t stw = _runRequest ? STW::RUN : STW::READY;
  if (_reverse) stw |= STW::REVERSE;
  if (_ackCycles) stw |= STW::ACK_FAULT;
  stw |= _testBits;                  // Testbits (r2036-Feasibility)
  int16_t hsw = (int16_t)lroundf(_setpointHz / _refFreqHz * USS_FULLSCALE);
  _uss.setControl(stw, hsw);
}

static float bitsToFloat(uint32_t b) { float f; memcpy(&f, &b, 4); return f; }

void DriveControl::pollExtra() {
  uint32_t raw; uint16_t err;

  // Digitaleingaenge JEDEN Zyklus lesen, nicht rotierend: ein Endschalter kann
  // sehr kurz ansprechen, wenn der Wagen im Nachlauf ueber den Nocken rollt.
  // Mit 400-ms-Rotation wurde genau das einmal komplett verpasst.
  if (_uss.readParam(PNU::R_DIN, 0, raw, err)) _din = raw & 0xFFFF;

  switch (_pollIdx) {
    case 0: if (_uss.readParam(PNU::R_CURRENT,  0, raw, err)) _currentA = bitsToFloat(raw); break;
    case 1: if (_uss.readParam(PNU::R_DCLINK,   0, raw, err)) _dcLinkV  = bitsToFloat(raw); break;
    case 2: if (_uss.readParam(PNU::R_VOLT_OUT, 0, raw, err)) _outVoltV = bitsToFloat(raw); break;
  }
  _pollIdx = (_pollIdx + 1) % 3;
  if (fault()) { if (_uss.readParam(PNU::R_FAULT, 0, raw, err)) _faultNum = raw & 0xFFFF; }
  else _faultNum = 0;
  if (alarm()) { if (_uss.readParam(PNU::R_ALARM, 0, raw, err)) _warnNum = raw & 0xFFFF; }
  else _warnNum = 0;
}

void DriveControl::loop() {
  // Ohne verbautes Netzschuetz haengt der Umrichter dauerhaft am Netz. Dann
  // muss unabhaengig vom (fiktiven) Relais gepollt werden, sonst gaebe es
  // keine Fahrterkennung. Gesendet wird dabei nur READY (ohne ON_OFF1) --
  // das kann keinen Motorstart ausloesen.
  // Ist ein Schuetz verbaut, bleibt MAINS_OFF ein echter Zustand: Relais aus
  // heisst Umrichter spannungsfrei, dann ist Pollen sinnlos.
  if (!configGet().hasContactor) {
    if (_state == DriveState::MAINS_OFF) _state = DriveState::READY;
  } else if (!_relayOn) {
    _state = DriveState::MAINS_OFF;
    return;
  }

  if (_state == DriveState::BOOTING) {
    if (millis() - _bootStart < DRIVE_BOOT_MS) return;
    _state = DriveState::READY;
  }

  if (millis() - _lastPoll < USS_POLL_MS) return;
  _lastPoll = millis();

  applyControlWord();
  bool ok = _uss.exchange();

  if (ok) {
    _commFails = 0;
    if (_ackCycles) { _ackCycles--; if (!_ackCycles) applyControlWord(); }
    if (fault())        _state = DriveState::FAULT;
    else if (running()) _state = DriveState::RUNNING;
    else                _state = DriveState::READY;
    pollExtra();                       // rotierender Zusatz-Read (trägt PZD)
    travelTick();                      // Fahrterkennung + Schleichgang-Automatik
  } else {
    if (_commFails < 0xFFFF) _commFails++;
    if (_commFails >= COMM_LOST_AFTER) _state = DriveState::COMM_LOST;
  }
}

// PKW-Zugriff bewusst unabhaengig vom Netzschuetz-Zustand: am Pruefstand
// haengt der Antrieb dauerhaft am Netz. Die Telegramme senden weiterhin das
// aktuelle Steuerwort (READY, kein RUN) im PZD mit -> kein Motorstart.
// Bei fehlender Antwort meldet die USS-Schicht selbst den Fehlercode.
bool DriveControl::readParam(uint16_t pnu, uint8_t index,
                             uint32_t& value, uint16_t& err) {
  return _uss.readParam(pnu, index, value, err);
}

bool DriveControl::writeParam(uint16_t pnu, uint8_t index, uint32_t value,
                              bool dw, uint16_t& err) {
  return _uss.writeParam(pnu, index, value, dw, err);
}

// ============================================================
//  Schleichgang-Automatik (Plan-Schritt 3)
//
//  Der ESP entscheidet WANN, der Umrichter macht WAS: gemessen wird die
//  Fahrzeit Endlage->Endlage je Richtung; ab (Fahrzeit - Reserve) wird
//  STW-Bit 14 gesetzt, die FFB waehlt dann FF2 (Schleichfrequenz) statt FF1.
//
//  Sicherheit: Bit 14 ist KEIN Fahrbefehl. Faellt die Automatik aus oder
//  schaltet sie nicht, faehrt der Aufzug wie bisher bis zum Endschalter --
//  die Endlagenabschaltung im Umrichter bleibt davon voellig unberuehrt.
// ============================================================

uint32_t DriveControl::travelMs() const {
  return _travelActive ? (millis() - _travelStart) : 0;
}

void DriveControl::setCreep(bool on) {
  const uint16_t bit = 1u << 14;
  uint16_t next = on ? (_testBits | bit) : (uint16_t)(_testBits & ~bit);
  if (next != _testBits) { _testBits = next; applyControlWord(); }
}


// ============================================================
//  Positionsfahrt (Plan-Schritt 4)
//
//  Es gibt KEINEN Geber. Die Position wird aus dem Wegintegral
//  |f_ist| dt geschaetzt und an jeder Endlage auf 0 % bzw. 100 %
//  neu referenziert. Zwischen zwei Endlagenfahrten driftet sie
//  (Schlupf, Seildehnung, Last) -- sie ist eine Komfortfunktion,
//  keine Messung.
//
//  Sicherheit: Der Zielstopp ist ein zusaetzlicher Halt, KEIN Ersatz
//  fuer die Endlagen. Verrechnet sich die Schaetzung, faehrt der Wagen
//  bis zum Endschalter und wird dort abgeschaltet wie eh und je.
//  Zusaetzlich greift ein Zeit-Limit (siehe _travelLimitMs).
// ============================================================

void DriveControl::stwPulseBit(uint8_t bit, uint8_t cycles) {
  uint16_t base = _testBits;
  _testBits = base | (uint16_t)(1u << bit);
  applyControlWord();
  for (uint8_t i = 0; i < cycles; i++) _uss.exchange();
  _testBits = base;                       // nur das Impuls-Bit zuruecknehmen
  applyControlWord();
  _uss.exchange();
}

void DriveControl::liftUp()   { stwPulseBit(12, 5); }
void DriveControl::liftDown() { stwPulseBit(15, 5); }
void DriveControl::liftStop() { stwPulseBit(13, 10); }

// Position aus der Istfrequenz integrieren. Bewusst NICHT ueber die reine
// Zeit: im Schleichgang vergeht Zeit, ohne dass entsprechend Weg entsteht.
void DriveControl::posTick(uint32_t nowMs) {
  if (_lastPosTick == 0) { _lastPosTick = nowMs; return; }
  float dt = (nowMs - _lastPosTick) / 1000.0f;
  _lastPosTick = nowMs;
  if (dt <= 0.0f || dt > 2.0f) return;          // Ausreisser/Neustart ignorieren

  float f = actualHz();
  if (fabsf(f) < 0.5f) return;

  const Config& c = configGet();
  float dist = (f > 0) ? c.distUp : c.distDown; // Hz*s fuer die volle Strecke
  if (dist <= 1.0f) return;

  _distAcc += fabsf(f) * dt;
  float deltaPct = (fabsf(f) * dt / dist) * 100.0f;
  if (_posKnown) {
    _posPct += (f > 0) ? deltaPct : -deltaPct;
    if (_posPct < 0.0f)   _posPct = 0.0f;
    if (_posPct > 100.0f) _posPct = 100.0f;
  }
}

bool DriveControl::gotoPct(float target) {
  const Config& c = configGet();
  if (!c.gotoEnabled)          { _gotoErr = "Positionsfahrt deaktiviert"; return false; }
  if (target < 0.0f || target > 100.0f) { _gotoErr = "Ziel 0..100 %"; return false; }
  if (!_posKnown)              { _gotoErr = "Position unbekannt - erst eine Endlage anfahren"; return false; }
  if (fault())                 { _gotoErr = "Stoerung steht an"; return false; }
  if (!commOk())               { _gotoErr = "keine USS-Kommunikation"; return false; }

  float diff = target - _posPct;
  if (fabsf(diff) < 1.0f)      { _gotoErr = "Ziel bereits erreicht"; return false; }

  _gotoTarget = target;
  _gotoActive = true;
  _gotoErr    = "";
  // Zeitlimit grosszuegig: volle Strecke + 50 % Reserve. Greift nur, wenn
  // Schaetzung UND Endschalter versagen -- dann ist Stoppen richtig.
  uint32_t full = (diff > 0) ? c.travelMsUp : c.travelMsDown;
  _travelLimitMs = full + full / 2 + 10000;

  if (diff > 0) liftUp(); else liftDown();
  return true;
}

void DriveControl::gotoAbort() {
  if (_gotoActive) { _gotoActive = false; _gotoTarget = 0.0f; }
  _travelLimitMs = 0;
  liftStop();
}

void DriveControl::travelTick() {
  Config& c = configGet();
  const bool run = running();
  const uint32_t now = millis();

  // Referenzierung: an einer Endlage ist die Position exakt bekannt.
  // Gilt auch im Stillstand -- so wird die Schaetzung nach jedem Boot
  // gueltig, sobald der Wagen einmal eine Endlage beruehrt.
  if (endUnten())     { _posPct = 0.0f;   _posKnown = true; }
  else if (endOben()) { _posPct = 100.0f; _posKnown = true; }

  posTick(now);

  // --- Fahrtbeginn -------------------------------------------------------
  if (!_travelActive) {
    if (run) {
      _travelActive = true;
      _travelStart  = millis();
      _travelDir    = Dir::NONE;
      _creepAuto    = false;
      _endSeen      = false;
      _startSwWas   = false;
      _distAcc      = 0.0f;
      _lastPosTick  = now;
      // Ausgangslage: startet die Fahrt aus einer Endlage heraus? Nur dann
      // kann daraus eine kalibrierfaehige Vollfahrt werden.
      _startedAtEnd = endOben() || endUnten();
    }
    return;
  }

  // Richtung erst festlegen, wenn die Istfrequenz aussagekraeftig ist
  if (_travelDir == Dir::NONE) {
    float f = actualHz();
    if      (f >  1.0f) _travelDir = Dir::UP;
    else if (f < -1.0f) _travelDir = Dir::DOWN;
  }

  // Ziel-Endschalter merken, sobald er WAEHREND der Fahrt anspricht. Beim
  // Fahrtende ist er u. U. schon wieder frei (Nachlauf ueber den Nocken) --
  // ein Blick nur auf den Endzustand wuerde die Vollfahrt dann verwerfen.
  if ((_travelDir == Dir::UP   && endOben()) ||
      (_travelDir == Dir::DOWN && endUnten())) _endSeen = true;

  // Messbeginn = Moment, in dem der Wagen den START-Endschalter VERLAESST.
  // Grund: nach jeder Fahrt rollt der Wagen im Nachlauf ueber den Nocken
  // hinaus und steht dann daneben -- der Schalter ist beim naechsten Start
  // also frei. Wuerde nur der Zustand bei Fahrtbeginn zaehlen, kaeme nie eine
  // kalibrierfaehige Vollfahrt zustande. So wird ausserdem die reine Strecke
  // zwischen den Schaltern gemessen, unabhaengig von der Warteposition.
  if (_travelDir != Dir::NONE) {
    bool startSw = (_travelDir == Dir::UP) ? endUnten() : endOben();
    if (_startSwWas && !startSw) {      // fallende Flanke = Schalter verlassen
      _travelStart  = millis();
      _startedAtEnd = true;
      _endSeen      = false;           // Zielschalter kommt erst noch
    }
    _startSwWas = startSw;
  }

  // --- Fahrt laeuft: Zielfahrt, Umschaltpunkt, Zeitlimit -----------------
  if (run) {
    // Zeitlimit: letzte Rueckfallebene, wenn Schaetzung und Endschalter
    // beide nicht greifen. Stoppen ist hier immer die sichere Richtung.
    if (_travelLimitMs && (now - _travelStart) > _travelLimitMs) {
      _gotoErr = "Zeitlimit erreicht - Fahrt gestoppt";
      _gotoActive = false; _travelLimitMs = 0;
      if (_creepAuto) { setCreep(false); _creepAuto = false; }
      liftStop();
      return;
    }

    // Zielfahrt: kurz vor dem Ziel schleichen, am Ziel stoppen.
    if (_gotoActive && _posKnown && _travelDir != Dir::NONE) {
      float rest = fabsf(_gotoTarget - _posPct);
      bool  towards = ((_gotoTarget > _posPct) && _travelDir == Dir::UP) ||
                      ((_gotoTarget < _posPct) && _travelDir == Dir::DOWN);
      if (!towards || rest < 0.4f) {          // erreicht oder vorbei
        _gotoActive = false; _travelLimitMs = 0;
        liftStop();
        return;
      }
      uint32_t full = (_travelDir == Dir::UP) ? c.travelMsUp : c.travelMsDown;
      float reservePct = full ? (100.0f * c.creepReserveMs / (float)full) : 5.0f;
      if (!_creepAuto && rest <= reservePct) { setCreep(true); _creepAuto = true; }
    }

    if (c.creepEnabled && !_creepAuto && _travelDir != Dir::NONE) {
      uint32_t expected = (_travelDir == Dir::UP) ? c.travelMsUp : c.travelMsDown;
      uint32_t switchAt = (expected > c.creepReserveMs)
                        ? (expected - c.creepReserveMs) : 0;
      if (millis() - _travelStart >= switchAt) {
        setCreep(true);
        _creepAuto = true;
      }
    }
    return;
  }

  // --- Fahrt beendet -----------------------------------------------------
  uint32_t dur = millis() - _travelStart;
  // _endSeen zaehlt, nicht der Momentanzustand (siehe Kommentar oben)
  bool endedAtEnd = _endSeen;

  // Kalibrieren nur bei echter Vollfahrt Endlage->Endlage, und NUR wenn der
  // Schleichgang nie aktiv war: sonst enthaelt die Messung den langsamen
  // Endabschnitt, der gelernte Wert waechst, beim naechsten Mal wird gar nicht
  // mehr umgeschaltet -- der Wert wuerde zwischen zu gross und zu klein
  // pendeln statt zu konvergieren. Eine Kalibrierfahrt braucht darum
  // durchgehend volle Fahrt (Automatik aus oder Umschaltpunkt nie erreicht).
  // Die 2-s-Schwelle verwirft Tipp-Fahrten und Messfehler.
  if (_startedAtEnd && endedAtEnd && !_creepAuto
      && _travelDir != Dir::NONE && dur > 2000) {
    uint32_t& stored = (_travelDir == Dir::UP) ? c.travelMsUp : c.travelMsDown;
    _lastTravelMs = dur;
    // Nur bei merklicher Abweichung ins NVS schreiben (Flash-Zyklen sparen)
    uint32_t diff = (dur > stored) ? (dur - stored) : (stored - dur);
    stored = dur;
    if (_travelDir == Dir::UP) _calibratedUp = true; else _calibratedDown = true;
    if (diff > 500) configSave(c);
  }

  // Wegintegral der Vollfahrt als Streckenmass sichern (gleiche Bedingungen
  // wie die Zeitmessung: echte Endlage-zu-Endlage-Fahrt, kein Schleichgang).
  if (_startedAtEnd && endedAtEnd && !_creepAuto
      && _travelDir != Dir::NONE && dur > 2000 && _distAcc > 1.0f) {
    if (_travelDir == Dir::UP) c.distUp = _distAcc; else c.distDown = _distAcc;
  }

  if (_creepAuto) { setCreep(false); _creepAuto = false; }
  _gotoActive    = false;
  _travelLimitMs = 0;
  _travelActive  = false;
  _travelDir     = Dir::NONE;
}

// Testbits ins Steuerwort legen und sofort wirksam machen. Sie ueberleben den
// zyklischen loop()-Aufruf, weil applyControlWord() sie jedes Mal ein-ODER-t.
void DriveControl::setTestBits(uint16_t mask) {
  _testBits = mask;
  applyControlWord();
}

// Einen USS-Zyklus erzwingen -- wie readParam() bewusst unabhaengig vom
// Netzschuetz, damit der Test auch ohne mainsOn() laeuft.
bool DriveControl::pokeExchange() {
  applyControlWord();
  return _uss.exchange();
}

bool DriveControl::saveToEeprom(uint16_t& err) {
  return writeParam(PNU::P_RAM2EEPROM, 0, 1, false, err);
}
