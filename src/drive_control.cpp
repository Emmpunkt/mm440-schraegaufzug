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
  // Schleichgang-Ausgang zuerst sicher: LOW = PhotoMOS aus = Kette offen =
  // Schleichgang. Analog zum Relais und passend zu "Position unbekannt -> langsam".
  pinMode(PIN_CREEP, OUTPUT);
  digitalWrite(PIN_CREEP, LOW);
  _creepOn = true;
  _refFreqHz     = c.refFreqHz;
  _setpointMinHz = c.setpointMinHz;
  _setpointMaxHz = c.setpointMaxHz;
  // Zuletzt bekannte Position aus dem NVS uebernehmen. So entfaellt die
  // Schleich-Referenzfahrt nach jedem Einschalten -- die erste Fahrt laeuft
  // gleich mit voller Fahrt und schleicht nur die Reststrecke vor der Endlage.
  // posKnown=0 (neuer/alter Blob ohne Wert) -> Altverhalten: schleichen bis Endlage.
  _posKnown = (c.posKnown != 0);
  _posPct   = c.posPct;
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

void DriveControl::resetPulse() {
  // 500-ms-Impuls auf GPIO5 -> Reset-Eingang des XPS-AK (parallel zum Handtaster).
  // Beendet wird der Impuls in loop(). Kein Motorstart, keine Netzschaltung.
  relayWrite(true);
  _resetPulseUntil = millis() + 500;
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
  // Reset-Impuls (XPS-AK) nach 500 ms beenden. Signed-Differenz -> rollover-fest.
  if (_resetPulseUntil && (int32_t)(millis() - _resetPulseUntil) >= 0) {
    relayWrite(false);
    _resetPulseUntil = 0;
  }

  // Das Netz schaltet der externe (WLAN-)Automat; der ESP pollt IMMER. Ist der
  // Umrichter aus (Automat aus oder XPS nicht freigegeben), antwortet USS nicht
  // -> nach COMM_LOST_AFTER Fehlversuchen COMM_LOST. Ein Reset-Impuls gibt frei,
  // dann kommt USS und der Zustand geht auf READY.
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
  if (on == _creepOn) return;
  _creepOn = on;
  // HIGH = volle Fahrt (PhotoMOS an, Kette zu), LOW = Schleichgang (Kette offen).
  // Der Vorendschalter in derselben Kette kann Schleichgang unabhaengig erzwingen.
  digitalWrite(PIN_CREEP, on ? LOW : HIGH);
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

// Impulsdauer der STW-Fahrbits (Auf 12 / Ab 15 / Stopp 13).
// Die freien Funktionsbloecke im MM440 (XOR -> RS-FF) werden nicht laufend, sondern in
// festen Zeitscheiben berechnet (MM4: Groessenordnung 128 ms). Frueher hielt der Impuls
// 5 bzw. 10 USS-Zyklen = ca. 50-100 ms bzw. 100-200 ms und fiel bei Auf/Ab immer wieder
// zwischen zwei Abtastungen -> "Auf/Ab startet intermittierend nicht" (Fahrtest 2026-07,
// Fernbedienungstest 2026-09-11; Stopp mit 10 Zyklen fiel praktisch nie aus).
// Jetzt zeitbasiert >= 2 Zeitscheiben. Das bleibt ein kurzer Impuls, KEIN Dauerpegel
// (Arbeitsregel 2b): aus dem Stand kann der Wagen in 300 ms keinen Endschalter-Nocken
// erreichen und ueberfahren; steht er am Endschalter, gewinnt dessen Reset (reset-dominant).
static constexpr uint32_t STW_PULSE_MS = 300;

void DriveControl::stwPulseBit(uint8_t bit, uint32_t ms) {
  uint16_t base = _testBits;
  _testBits = base | (uint16_t)(1u << bit);
  applyControlWord();
  uint32_t t0 = millis();
  uint8_t n = 0;
  // Telegramme mit gesetztem Bit, bis die Mindestdauer um ist (mind. 3 Stueck,
  // falls millis() sehr grob laeuft). Ein USS-Timeout verlaengert den Impuls nur.
  do { _uss.exchange(); n++; } while ((millis() - t0) < ms || n < 3);
  _testBits = base;                       // nur das Impuls-Bit zuruecknehmen
  applyControlWord();
  _uss.exchange();
}

// Schleichgang-Reserve als Prozent der Strecke. Quelle ist eine Laengenangabe
// in Metern, weil die sich am Bauwerk nachmessen laesst -- im Gegensatz zu einer
// Zeit, die von Geschwindigkeit und Rampe abhaengt.
static float reservePct(const Config& c) {
  if (c.trackLengthM <= 0.1f) return 5.0f;      // Streckenlaenge unplausibel
  float p = 100.0f * c.creepReserveM / c.trackLengthM;
  if (p < 0.5f)  p = 0.5f;                      // sonst kommt der Schleichgang nie
  if (p > 40.0f) p = 40.0f;                     // sonst kriecht der halbe Weg
  return p;
}

void DriveControl::liftUp()   { stwPulseBit(12, STW_PULSE_MS); }
void DriveControl::liftDown() { stwPulseBit(15, STW_PULSE_MS); }
void DriveControl::liftStop() { stwPulseBit(13, STW_PULSE_MS); }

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
  // Ohne gemessenes Streckenmass ist die Prozentangabe auf einer erfundenen Skala
  // gerechnet (abgeleiteter Default). Eine Zielfahrt darauf zu stuetzen hiesse,
  // an einer geschaetzten Stelle zu stoppen -- lieber ablehnen.
  {
    const bool distOk = (target > _posPct) ? c.distCalUp : c.distCalDown;
    if (!distOk) { _gotoErr = "Strecke nicht vermessen - erst einmal Endlage zu Endlage fahren"; return false; }
  }
  if (fault())                 { _gotoErr = "Stoerung steht an"; return false; }
  if (!commOk())               { _gotoErr = "keine USS-Kommunikation"; return false; }

  float diff = target - _posPct;
  if (fabsf(diff) < 1.0f)      { _gotoErr = "Ziel bereits erreicht"; return false; }

  _gotoTarget = target;
  _gotoActive = true;
  _gotoErr    = "";
  // Zeitlimit als LETZTER Notnagel -- es greift erst, wenn Positionsschaetzung
  // UND Endschalter versagen. Deshalb bewusst sehr grosszuegig: die gespeicherte
  // Fahrzeit stammt aus einer Fahrt mit der damaligen Geschwindigkeit. Faehrt der
  // Aufzug jetzt langsamer, ist die echte Fahrt laenger als die Messung, und ein
  // knappes Limit wuerde die Zielfahrt mitten auf der Strecke abwuergen. Ein
  // spaeter greifender Notnagel ist harmloser als ein staendiger Fehlausloeser --
  // die harte Grenze ist ohnehin der Endschalter im Umrichter.
  uint32_t full = (diff > 0) ? c.travelMsUp : c.travelMsDown;
  _travelLimitMs = full * 2 + 30000;

  if (diff > 0) liftUp(); else liftDown();
  return true;
}

void DriveControl::gotoAbort() {
  if (_gotoActive) { _gotoActive = false; _gotoTarget = 0.0f; }
  _travelLimitMs = 0;
  liftStop();
}

// Referenzfahrt scharfstellen. Position auf "unbekannt" setzen und das im NVS
// persistieren -- so ueberlebt die Anforderung auch einen Reboot vor der naechsten
// Fahrt. Kein Fahrbefehl: die naechste vom Nutzer ausgeloeste Fahrt schleicht dann
// von Anfang an (siehe travelTick: !_posKnown -> setCreep) und referenziert sich an
// der Endlage neu; danach wird posKnown=1 wieder gesichert.
void DriveControl::requestHoming() {
  _posKnown = false;
  // Die naechste Vollfahrt je Richtung darf das Streckenmass ohne
  // Plausibilitaetsfenster neu setzen -- Rettungsweg fuer eine verkorkste
  // Kalibrierung (nur RAM, geht bei Reboot verloren; dann greift die
  // Zwei-Fahrten-Bestaetigung).
  _distForceUp = _distForceDown = true;
  Config& c = configGet();
  if (c.posKnown != 0) { c.posKnown = 0; configSave(c); }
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
      // Auch das Wegintegral ab hier messen: die Position wird an den Schaltern
      // referenziert (100 % / 0 %), das Streckenmass muss also genau die Strecke
      // Schalter->Schalter sein -- ohne den Weg, den der Wagen vorher noch auf
      // bzw. neben dem Nocken zurueckgelegt hat.
      _distAcc      = 0.0f;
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
      if (!_creepAuto && rest <= reservePct(c)) { setCreep(true); _creepAuto = true; }
    }

    // Umschaltpunkt zur Endlage ueber die RESTSTRECKE: geschwindigkeitsunabhaengig,
    // ueberlebt jede Aenderung an Frequenz und Rampen.
    //
    // Fehlt die Voraussetzung -- Position nicht referenziert oder Streckenmass nie
    // gemessen -- wird NICHT geschaetzt, sondern von Anfang an geschlichen.
    // Begruendung: ohne bekannte Position ist unbekannt, wie weit es bis zur
    // Endlage ist; der Wagen koennte einen Meter davor stehen. Die einzige sichere
    // Annahme ist "koennte gleich da sein".
    //
    // Der frueher hier stehende Zeit-Fallback (travelMs - reserve) war dafuer
    // untauglich und geradezu gefaehrlich: travelMs stammt aus einer Fahrt mit der
    // DAMALIGEN Geschwindigkeit. Wurde die Geschwindigkeit erhoeht, ist die echte
    // Fahrt kuerzer als der gespeicherte Umschaltpunkt -- der Schleichgang kam dann
    // gar nicht mehr, und zwar lautlos. Er versagte also genau im Erhoehungsfall,
    // fuer den er gedacht war. Nicht wieder einbauen.
    if (c.creepEnabled && !_creepAuto && _travelDir != Dir::NONE) {
      const bool distOk = (_travelDir == Dir::UP) ? c.distCalUp : c.distCalDown;
      bool wantCreep;
      if (_posKnown && distOk) {
        float rest = (_travelDir == Dir::UP) ? (100.0f - _posPct) : _posPct;
        wantCreep = (rest <= reservePct(c));
      } else {
        wantCreep = true;                      // Position unbekannt -> langsam
      }
      if (wantCreep) {
        setCreep(true); _creepAuto = true;     // in die Endlagen-Reserve eingetreten -> latchen
      } else {
        // Ausserhalb der Reserve die volle Fahrt AKTIV herstellen. Ohne diese Zeile
        // behaelt der Schleichgang-Ausgang nur seinen letzten Zustand -- und der ist
        // nach dem Booten Schleichgang (siehe begin()). Genau daran lag es, dass die
        // erste Fahrt nach dem Einschalten (beim Parken oben: die Abwaertsfahrt)
        // komplett im Schleichgang lief, obwohl die Position bekannt war.
        setCreep(false);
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
  const bool fullRun = _startedAtEnd && endedAtEnd
                    && _travelDir != Dir::NONE && dur > 2000;
  bool needSave = false;

  if (fullRun && !_creepAuto) {
    uint32_t& stored = (_travelDir == Dir::UP) ? c.travelMsUp : c.travelMsDown;
    _lastTravelMs = dur;
    // Nur bei merklicher Abweichung ins NVS schreiben (Flash-Zyklen sparen)
    uint32_t diff = (dur > stored) ? (dur - stored) : (stored - dur);
    stored = dur;
    if (_travelDir == Dir::UP) _calibratedUp = true; else _calibratedDown = true;
    if (diff > 500) needSave = true;
  }

  // Wegintegral der Vollfahrt als Streckenmass sichern. Anders als die
  // Zeitmessung darf das AUCH mit aktivem Schleichgang passieren: |f| dt ist
  // geschwindigkeitsunabhaengig, langsamer heisst nur laenger. Genau deshalb
  // schaukelt sich hier nichts auf -- die Strecke kalibriert sich bei jeder
  // Vollfahrt nach, statt nur bei einer riskanten Fahrt mit voller Geschwindigkeit
  // in den Endschalter.
  if (fullRun && _distAcc > 1.0f) {
    float&   stored = (_travelDir == Dir::UP) ? c.distUp    : c.distDown;
    uint8_t& cal    = (_travelDir == Dir::UP) ? c.distCalUp : c.distCalDown;
    float&   pending = (_travelDir == Dir::UP) ? _distPendUp : _distPendDown;
    // Plausibilitaet: eine einzelne Fehlmessung darf eine gute Kalibrierung
    // nicht zerstoeren. Beim ersten Mal gibt es nichts zu schuetzen.
    //
    // Aber: das Fenster darf eine SCHLECHTE Kalibrierung nicht fuer immer
    // festhalten. Genau das ist passiert: distDown stand bei ca. 1/3 des echten
    // Werts, jede korrekte Vollfahrt lag damit ueber 2x und wurde verworfen ->
    // Position erreichte abwaerts schon auf halber Strecke 0 m, der Wagen
    // schlich den Rest. Darum: liegt eine Messung ausserhalb des Fensters, wird
    // sie vorgemerkt. Bestaetigt die naechste Vollfahrt derselben Richtung sie
    // (+-10 %), ist die gespeicherte Kalibrierung die Ausreisserin und wird
    // ersetzt. Nach "Referenzfahrt anfordern" gilt die naechste Messung direkt.
    const bool inWindow  = _distAcc > stored * 0.5f && _distAcc < stored * 2.0f;
    const bool confirmed = pending > 1.0f && fabsf(_distAcc - pending) < pending * 0.10f;
    const bool force = (_travelDir == Dir::UP) ? _distForceUp : _distForceDown;
    if (!cal || inWindow || confirmed || force) {
      float diff = fabsf(_distAcc - stored);
      stored = _distAcc;
      cal    = 1;
      pending = 0.0f;
      if (diff > stored * 0.02f) needSave = true;   // erst ab 2 % ins NVS
    } else {
      pending = _distAcc;                           // vormerken, naechste Fahrt entscheidet
    }
    if (_travelDir == Dir::UP) _distForceUp = false; else _distForceDown = false;
  }

  // Aktuelle Position mitsichern: nach der Fahrt steht der Wagen still (an einer
  // Endlage oder mitten auf der Strecke, z. B. nach Zielfahrt/Stopp), die Position
  // ist stabil. Beim naechsten Boot liest begin() sie zurueck -> keine
  // Schleich-Referenzfahrt. Nur bei merklicher Aenderung schreiben (Flash sparen).
  {
    const uint8_t pk = _posKnown ? 1 : 0;
    if (pk != c.posKnown || fabsf(_posPct - c.posPct) > 1.0f) {
      c.posKnown = pk;
      c.posPct   = _posPct;
      needSave   = true;
    }
  }

  if (needSave) configSave(c);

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

// Einen USS-Zyklus erzwingen (fuer statische Tests). Der Umrichter haengt am
// externen Automaten; der ESP pollt ohnehin unabhaengig.
bool DriveControl::pokeExchange() {
  applyControlWord();
  return _uss.exchange();
}

bool DriveControl::saveToEeprom(uint16_t& err) {
  return writeParam(PNU::P_RAM2EEPROM, 0, 1, false, err);
}
