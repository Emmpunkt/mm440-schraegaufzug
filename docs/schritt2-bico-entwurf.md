# Plan-Schritt 2: BiCo-Einspeisung der r2036-Bits — Entwurf

**Status: ENTWURF, noch nichts geschrieben.** Stand 2026-07-18.
Alle Ist-Werte in diesem Dokument sind am Gerät ausgelesen, nicht angenommen.

---

## 1. Ausgangslage (verifiziert)

- `r2036` bildet das per USS gesendete Steuerwort **1:1 bit-identisch** ab
  (Bits 12, 13, 14, 15 einzeln getestet, Antrieb blieb dabei ruhig).
- **BiCo-Codierung bestätigt:** Wert = `PNU × 65536 + Bit`. Gegengelesen an vier
  bestehenden Verschaltungen: OR1[0] = 185401344 = 2829×65536 (r2829.0),
  OR1[1] = 186384384 (r2844.0), OR2[0] = 185532416 (r2831.0),
  P2810[0] = 47316994 = 722×65536+2 (r0722.2). Alle exakt.
- **Freie FFB-Blöcke** (aus `P2801`, Freigabe = 0): **AND3** (Idx 2),
  **XOR1–3** (6,7,8), **NOT3** (11), D-FF1/2 (12,13).
  Belegt: AND1/2, OR1/2/3, NOT1/2, RS-FF1/2 — deckt sich mit dem Manifest.
- **Alle Logikblöcke haben nur 2 Eingänge** (Index 2 → Fehler 3). Es gibt also
  **keinen freien OR-Eingang** — jeder Soft-Taster braucht ein eigenes Gatter.
- `P2014 = 0` (USS-Telegrammausfallzeit aus). **Bewusst so lassen:** mit
  Überwachung würde ein ESP-/WLAN-Ausfall eine Störung auslösen und der Aufzug
  ließe sich auch per Taster nicht mehr fahren.

## 2. Bit-Belegung (festgelegt)

Zuordnung nach Risiko: die **echt unbelegten** Bits 12/15 bekommen die
**Fahrbefehle**, die nur *bedingt* freien Motorpoti-Bits 13/14 bekommen
**Stopp und Schleichgang**. Falls die MOP-Bits wider Erwarten doch einmal
durchgreifen (z. B. wenn `P1000` je auf MOP gestellt würde), ist ein ungewolltes
„Stopp" oder „langsamer" harmlos — ein ungewolltes „Auf" wäre es nicht.

| STW-Bit | Funktion | BiCo-Quelle | Wert (dez) |
|---|---|---|---|
| 12 | HA-Auf | `r2036.12` | 133431308 |
| 13 | HA-Stopp | `r2036.13` | 133431309 |
| 14 | Schleichgang | `r2036.14` | 133431310 |
| 15 | HA-Ab | `r2036.15` | 133431311 |

> ⚠️ **`P1000` muss auf 3 (Festfrequenz) bleiben.** Wird es je auf 1 (Motorpoti)
> gestellt, wirken Bit 13/14 doppelt. Ebenso `P0700 = 2` beibehalten.

## 3. Verschaltung

### 3.1 Auf / Ab — XOR als Pseudo-ODER

Die RS-FF-Set-Eingänge haben nur eine Quelle, freie OR-Blöcke gibt es keine.
Deshalb XOR als Ersatz-ODER: `XOR(Taster, USS-Bit)` = ODER, **außer** wenn beide
gleichzeitig 1 sind.

**Fehlerfall bewertet:** gleichzeitig Taster + HA-Befehl → Set-Impuls bleibt aus →
die Fahrt **startet nicht**. Läuft sie bereits, hält die RS-FF-Selbsthaltung sie
weiter (der Set-Impuls wird nicht mehr gebraucht). Der Fehlerfall ist damit
„fährt nicht los" — sicher, nicht gefährlich. Akzeptiert.

| PNU | IND | Wert (BOP) | dez | Bedeutung |
|---|---|---|---|---|
| P2822 | 0 | 722.0 | 47316992 | XOR1 = Auf-Taster |
| P2822 | 1 | 2036.12 | 133431308 | XOR1 = HA-Auf |
| P2840 | 0 | 2823.0 | 185008128 | RS-FF1 Set = XOR1 (statt 722.0) |
| P2824 | 0 | 722.1 | 47316993 | XOR2 = Ab-Taster |
| P2824 | 1 | 2036.15 | 133431311 | XOR2 = HA-Ab |
| P2843 | 0 | 2825.0 | 185139200 | RS-FF2 Set = XOR2 (statt 722.1) |

### 3.2 Stopp — in den bestehenden Stop-Pfad, nicht daneben

Der Stop-Öffner `r0722.2` speist heute **beide** AND-Blöcke (AND1[0], AND2[0]).
Statt einen zweiten Reset-Pfad zu bauen, wird an dieser einen Stelle ein
kombiniertes Stop-Signal eingehängt — dann wirkt der HA-Stopp automatisch über
die vorhandene Kaskade AND→NOT→OR→RS-FF-Reset auf **beide** Richtungen, und
Reset-Dominanz bleibt erhalten.

`Stop_kombiniert = Stop-Taster UND NICHT HA-Stopp`

XOR3 dient dabei als Inverter (`XOR(x, Fest-1) = NOT x`), weil NOT3 für den
Schleichgang gebraucht wird.

| PNU | IND | Wert (BOP) | dez | Bedeutung |
|---|---|---|---|---|
| P2826 | 0 | 2036.13 | 133431309 | XOR3 = HA-Stopp |
| P2826 | 1 | Fest-1 | 65536 | XOR3 invertiert → /HA-Stopp |
| P2814 | 0 | 722.2 | 47316994 | AND3 = Stop-Taster (Öffner) |
| P2814 | 1 | 2827.0 | 185270272 | AND3 = /HA-Stopp |
| P2810 | 0 | 2815.0 | 184483840 | **AND1 = Stop_kombiniert** (statt 722.2) |
| P2812 | 0 | 2815.0 | 184483840 | **AND2 = Stop_kombiniert** (statt 722.2) |

**Ausfallverhalten:** sendet der ESP nichts, ist `r2036.13 = 0` → XOR3 = 1 →
AND3 = Stop-Taster → **Verhalten exakt wie heute**. Der Stop-Pfad wird durch den
Umbau nicht schwächer.

### 3.3 Schleichgang — FF-Umschaltung ohne zusätzliches AND

Bei `P1016 = 1` (Direktanwahl) **addieren** sich angewählte Festfrequenzen —
FF1 und FF2 gleichzeitig ergäben 55 + 5 = 60 Hz. Der Schleichgang muss FF1 also
**ersetzen**, nicht ergänzen:

| PNU | IND | Wert (BOP) | dez | Bedeutung |
|---|---|---|---|---|
| P2832 | – | 2036.14 | 133431310 | NOT3 = /Schleich |
| P1020 | 0 | 2833.0 | 185663488 | FF1 angewählt, **außer** bei Schleich (statt r2821.0) |
| P1021 | 0 | 2036.14 | 133431310 | FF2 angewählt bei Schleich |

Kein AND nötig: eine FF-Anwahl ohne EIN bewirkt nichts, die Kopplung an `r2821.0`
kann daher entfallen. Der Übergang FF1→FF2 läuft über die Rampe `P1121` —
**derzeit 0,1 s, also ruckartig.** Für den Schleichgang-Test muss `P1121` vorher
auf einen weicheren Wert, sonst misst man den harten Übergang statt des sanften.

### 3.4 Freigaben (zuletzt, siehe Reihenfolge)

| PNU | IND | Wert | Block |
|---|---|---|---|
| P2801 | 2 | 1 | AND3 |
| P2801 | 6 | 1 | XOR1 |
| P2801 | 7 | 1 | XOR2 |
| P2801 | 8 | 1 | XOR3 |
| P2801 | 11 | 1 | NOT3 |

## 4. Schreibreihenfolge (wichtig)

1. **Erst die neuen Blöcke verschalten** (3.1 XOR1/XOR2, 3.2 XOR3/AND3, 3.3 NOT3) —
   solange sie nicht freigegeben sind, wirken sie nicht.
2. **Dann die Freigaben** (3.4).
3. **Dann die Umhängungen** auf die neuen Ausgänge: P2840[0], P2843[0], P1020, P1021.
4. **Zuletzt der Stop-Pfad** (P2810[0], P2812[0]) — der sicherheitskritischste Schritt.
5. Jede Zeile **per Read-back verifizieren** (`GET /api/param`), bevor die nächste kommt.
6. **Noch nicht ins EEPROM sichern.** Erst nach erfolgreichem Test; bis dahin ist ein
   Netz-Aus der Rückweg zum alten Stand.

**Zwischenzustand ist sicher:** solange XOR3 nicht freigegeben ist, liefert AND3 = 0,
d. h. der Aufzug fährt nicht. Kein Zustand in dieser Reihenfolge erzeugt eine
ungewollte Fahrt.

## 5. Test (aufgebockt, mit Bediener vor Ort)

1. **Taster unverändert:** Auf / Ab / Stopp per Taster — muss exakt wie vorher wirken.
   Richtungsverriegelung prüfen (während Auffahrt „Ab" tippen → nichts).
2. **Endschalter:** beide Endlagen anfahren, muss weiter stoppen.
3. **HA-Auf / HA-Ab** einzeln über kurze STW-Impulse — Selbsthaltung muss greifen.
4. **HA-Stopp** während einer Taster-Fahrt → muss stoppen.
5. **Gleichzeitig-Fall** bewusst provozieren (Taster + HA-Befehl) → erwartetes
   Verhalten: startet nicht. Bestätigen, dass nichts Unerwartetes passiert.
6. **ESP stromlos machen während einer Taster-Fahrt** → Aufzug muss normal
   weiterfahren und an der Endlage stoppen. Das ist der wichtigste Test.
7. Schleichgang (3.3) erst danach, und erst nach Anpassung von `P1121`.

## 6. Offen / noch zu klären

- **Verhält sich `r2036` bei ESP-Ausfall wie erwartet?** Unklar ist, ob der
  Umrichter das letzte empfangene Steuerwort einfriert oder auf 0 geht. Bei
  eingefrorenem Wert könnte ein Bit hängen bleiben. Da alle Bits nur kurz gepulst
  werden und der Ruhezustand 0 ist, ist das Zeitfenster klein — aber Test 6 oben
  deckt es ab. Bei Bedarf vorher separat prüfen (Bit setzen, ESP resetten,
  r2036 per BOP lesen).
- Firmware-Seite (Impulslänge der Set-Bits, Watchdog der die Bits zurücknimmt)
  wird in Schritt 2b gebaut, nachdem die Verschaltung steht.
