# Plan: Schrägaufzug — sanfter Präzisions-Halt (Schleichgang) + HA-Fernsteuerung

## Context

Der Umrichter wird überhaupt eingesetzt, um **sanft zu beschleunigen und zu bremsen**.
Beschleunigen klappt; **am Ende muss aber hart gebremst werden**, damit der Aufzug den
Endschalter nicht zu weit überfährt — genau der sanfte Halt geht dabei verloren.

Zusätzlich soll der Aufzug **über Home Assistant fernsteuerbar** werden (Auf/Ab/Stopp),
und HA soll auch bei **Tasterfahrt** den Zustand sehen (Rückmeldung).

Aktueller Stand: Steuerung läuft **autark im Umrichter** (`P0700=2`, freie
Funktionsblöcke: Selbsthaltung, Richtungsverriegelung, Endschalter, Bremse). Der ESP
(`mm440-uss-bridge`, IP 192.168.2.154, WLAN-only, OTA vorbereitet) ist derzeit **reiner
Monitor**. USS-Kommunikation gesund (0,16 % Fehler, nur Motor-EMV-Timeouts).

**Ziel:** Präziser, sanfter Halt an den Endlagen über einen **Schleichgang** (letzte
Strecke langsam), plus **HA-Fernsteuerung** — beides **ohne** die Sicherheitslogik aus
dem Umrichter zu nehmen.

## Leitprinzip (Sicherheit)

- Endschalter, Richtungsverriegelung, Bremse bleiben **fest im Umrichter-FFB** — unabhängig
  von ESP/WLAN/USS. Fällt der ESP aus, stoppt der Aufzug trotzdem an den Enden.
- Schleichgang und HA-Befehle sind **Komfort**, nicht sicherheitsrelevant. Ein verlorenes
  USS-Telegramm bedeutet höchstens „Stopp etwas härter" bzw. „Befehl nochmal drücken".

## Architektur

Drei zusammenspielende Bausteine; Kern-Idee: **Der ESP entscheidet WANN, der Umrichter
macht WAS** — über den bereits im Umrichter vorhandenen USS-Steuerwort-Binektor.

### 1. USS-Befehlspfad in die FFB (Basis für HA-Steuerung + Schleichgang)

- Der MM440 stellt das empfangene USS-Steuerwort bit-weise als Binektor bereit:
  **`r2036` = „CtrlWrd1 from COM link (USS)"**. Damit lassen sich einzelne Steuerwort-Bits
  des ESP als „Soft-Taster" in die FFB einspeisen — **parallel** zu den echten Tastern,
  **hinter** Richtungssperre und Endschalter-Gattern.
- Bit-Zuordnung (freie STW-Bits, da `P0700=2` das STW nicht als Befehlsquelle nutzt):
  - HA-Auf  → `r2036.<b1>` → OR in RS-FF1-Set (parallel zu r0722.0 / DIN1)
  - HA-Ab   → `r2036.<b2>` → OR in RS-FF2-Set (parallel zu r0722.1 / DIN2)
  - HA-Stopp→ `r2036.<b3>` → in den Stop-Eingang (parallel zu r0722.2 / DIN3)
  - Schleichgang → `r2036.<b4>` → FF-Auswahl (siehe 2.)
- BiCo-Erweiterung im Umrichter: die vier `r2036`-Bits an den genannten Stellen ODER-en.
  Codierung wie gehabt `(PNU<<16)|Bit`, jede Zeile per USS mit Read-back schreiben.

### 2. Schleichgang (zweite Festfrequenz + Umschaltung)

- Neue **Festfrequenz FF2 = Schleichgeschwindigkeit** (z. B. 5–10 Hz), `P1002`.
- FF-Auswahl gaten: Vollfahrt = FF1, Schleichgang = FF2. Im Direktanwahl-Modus (`P1016=1`)
  addieren sich angewählte FFs → daher kleine FFB-Logik: `P1020`(FF1-Sel) = „EIN UND NICHT
  Schleich", `P1021`(FF2-Sel) = „EIN UND Schleich" (ein zusätzliches AND + NOT, FFBs sind
  frei). So **ersetzt** der Schleichgang die Vollfahrt statt zu addieren.
- Die Umschaltung FF1→FF2 läuft über die vorhandene Rampe (`P1121`) — also weicher
  Übergang auf Schleichgeschwindigkeit, kein Ruck.

### 3. ESP: Fahrterkennung, Zeitmessung, Schleichgang-Trigger (Kernlogik)

- **Fahrterkennung** aus ZSW (läuft + Richtung, `ZSW::RUNNING` + Richtungsbit `r0052`/DIR)
  — funktioniert für Taster- **und** HA-Fahrten gleichermaßen.
- **Kalibrierung:** ESP misst die Fahrzeit **Endschalter→Endschalter** je Richtung
  (Start bis Stop-durch-Endlage) und speichert sie (NVS). Selbstkalibrierend.
- **Schleichgang-Trigger:** ab `T_voll = T_gemessen − Schleich-Reserve` schaltet der ESP
  per USS-Bit auf Schleichgang. Die Reserve wählt man konservativ, sodass der Schleichgang
  **immer vor** dem Endschalter beginnt; er absorbiert Streuungen.
- **Steuer-Buttons:** WebUI/HA-Buttons Auf/Ab/Stopp setzen die entsprechenden STW-Bits
  (kurzer Impuls für die RS-FF-Selbsthaltung).
- **Rückmeldung an HA:** `/api/status` + MQTT um `direction` (auf/ab/idle), `phase`
  (beschleunigen/vollfahrt/schleichgang/halt) und `travel_pct`/`elapsed` erweitern; neue
  HA-Sensoren/Buttons. Damit sieht HA auch Tasterfahrten.

### 4. Positionsfahrt per Schieberegler (Ausbaustufe, nach der Kalibrierung)

Wunsch des Nutzers (2026-07-18): ein **Schieberegler in WebUI und HA**, mit dem der
Aufzug an eine bestimmte Stelle geschickt wird.

- **Einheit: Prozent der Gesamtstrecke** — 0 % = unterer Endschalter, 100 % = oberer.
  Keine Meter-Angabe, damit keine zusätzliche Streckenlänge konfiguriert werden muss.
- **Voraussetzung: die Zeitberechnung muss funktionieren.** Die Position wird aus der
  kalibrierten Fahrzeit interpoliert (Position = verstrichene Zeit / Gesamtfahrzeit),
  es gibt keinen Geber. Diese Stufe kommt daher **erst nach** Schleichgang (2) und
  Kalibrierung (3) — vorher gibt es nichts, worauf sie sich stützen könnte.
- Ablauf: ESP kennt die aktuelle Schätzposition (fortgeschrieben aus Fahrtzeit +
  Richtung), fährt in Zielrichtung los, schaltet vor dem Ziel auf Schleichgang und
  stoppt per STW-Stopp-Bit bei Erreichen der Zielzeit.
- **Bekannte Schwäche, offen zu diskutieren:** die Schätzposition driftet mit jeder
  Fahrt (Schlupf, Last, Rampen). Gegenmittel: jede Fahrt bis in eine Endlage
  **re-referenziert** auf 0 % bzw. 100 %. Zwischenpositionen sind also nur so genau
  wie die Zeit seit der letzten Endlagenfahrt.
- HA: `number`-Entity (0–100 %, Slider-Mode) per MQTT-Discovery, plus Sensor für die
  aktuelle Schätzposition. WebUI: `<input type=range>` neben den Auf/Ab/Stopp-Buttons.

## Betroffene Dateien (bei Umsetzung in diesem Repo)

- `src/uss_master.*` / `src/drive_control.*` — STW-Bits gezielt setzen (Auf/Ab/Stopp/Schleich),
  Richtung/Phase aus ZSW ableiten, Fahrt-Timer + NVS-Kalibrierung.
- `src/net_web.cpp` — Status-Felder (direction/phase/travel), WebUI-Buttons, i18n.
- `src/net_mqtt.cpp` — State-Felder + Discovery (Buttons Auf/Ab/Stopp, Sensoren Richtung/Phase).
- `include/config_store.*` — Schleichfrequenz, Schleich-Reserve, gemessene Fahrzeiten (NVS).
- Umrichter (per USS, kein Repo-File): FF2 (`P1002`), FF-Select-Gates, `r2036`-BiCo-Verschaltung.
- Manifest `MM440_Schraegaufzug_Parametersatz.md` um die neuen BiCo-Zeilen ergänzen.

## Offene Entscheidungen / Tunables (vor dem Bau festzulegen)

1. **Scope:** in dieses Repo erweitern (empfohlen — reine Ergänzung) oder separates Projekt.
2. **Schleichfrequenz** (Startwert ~7 Hz) und **Schleich-Reserve** (Zeit/Strecke am Ende).
3. **Kalibrierung automatisch** (ESP misst) vs. fest eingetragene Fahrzeit.
4. **STW-Bit-Belegung** (welche freien Steuerwort-Bits → r2036) — am Umrichter gegenlesen.
5. Optional statt Zeit: **Vor-Endschalter** (Schleich-Schalter) als positionsgenaue Variante
   (Hardware, robuster, aber 2 Schalter montieren). Nutzer tendiert zu Zeit — reicht ihm.

## Verifikation (schrittweise, aufgebockt zuerst)

1. ~~**r2036-Feasibility am lebenden Antrieb**~~ — **erledigt 2026-07-18, positiv.**
   `r2036` bildet das gesendete STW 1:1 bit-identisch ab, auch bei `P0700 = 2`.
   Bit 12 und 15 verifiziert. Details in `PROJEKT-KONTEXT.md` §4, Endpunkt
   `GET /api/stwtest?bit=N`.
2. **BiCo-Einspeisung:** HA-Auf/Ab/Stopp als Soft-Taster testen (aufgebockt) — Selbsthaltung,
   Richtungssperre, Endschalter müssen weiter greifen (während Auffahrt „Ab" → nichts).
3. **Schleichgang:** Vollfahrt → nach `T_voll` Umschaltung auf FF2 sichtbar (Ist-Frequenz
   fällt auf Schleichwert), Endschalter stoppt **sanft**; Nachlauf/Überfahrt messen, Reserve
   justieren.
4. **Kalibrierung:** eine Referenzfahrt je Richtung, gemessene Zeit prüfen, Umschaltpunkt
   plausibel.
5. **HA-Rückmeldung:** Tasterfahrt → HA zeigt Richtung/Phase korrekt; HA-Buttons lösen Fahrt aus.
6. Erst dann **mit Last**; Bremszeiten (`P1216/P1217`) und Schleich-Reserve final justieren.
7. **Positions-Slider** (Ausbaustufe 4): Ziel 50 % anfahren, Abweichung messen; danach
   Endlagenfahrt zur Re-Referenzierung, erneut 50 % — Wiederholgenauigkeit bewerten.

**Kalibrierung ist nicht einmalig:** `P1121` (Stop-Rampe, aktuell bewusst hart auf 0,1 s)
und `P1001` (Fahrfrequenz, aktuell 55 Hz) wird der Nutzer später noch ändern. Beide gehen
direkt in die Fahrzeit ein → **nach jeder Änderung neu einmessen.** Die gemessenen Zeiten
deshalb zusammen mit den Randbedingungen speichern, unter denen sie entstanden sind.

## Hinweis

Umfang ist real (Firmware + FFB + HA), aber sauber additiv — die bestehende autarke
Sicherheitslogik bleibt unangetastet. Empfohlener erster Schritt beim Bauen: die
**r2036-Feasibility** (Schritt 1) — sie ist das einzige echte Restrisiko und in Minuten geklärt.
