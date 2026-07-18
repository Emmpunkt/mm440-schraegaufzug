# MM440 Schrägaufzug — Parameter-Manifest

Quelle der Wahrheit für die USS/RS485-Parametrierung des MICROMASTER 440
(Materialaufzug, Selbsthaltung + Endschalter komplett in den freien
Funktionsblöcken des Umrichters, keine Zusatzrelais).

Anbindung: ESP32-C3 → USS über RS485 an Klemme 29 (P+) / 30 (N–).
Dieses MD ist die Spezifikation. Der ESP schreibt die Werte per USS-PKW.
BOP/AOP oder Siemens STARTER funktionieren mit demselben Satz.

> ⚠️ **Dieses Manifest ist SOLL, nicht IST.** Nach der Erstinbetriebnahme wurde am
> Gerät nachjustiert. Ausgelesener Ist-Stand 2026-07-18 (Abweichungen):
> `P1001 = 55 Hz` (statt 40), `P1082 = 85 Hz` (statt 50), `P1120 = 4,5 s` (statt 2,0),
> **`P1121 = 0,1 s`** (statt 2,0 — bewusst harte Stop-Rampe gegen Überfahren des
> Endschalters, wird später wieder weicher), `P1135 = 0,2 s`, `P1216 = 0,3 s`,
> `P1217 = 0,2 s` (statt je 1,0). `P1002 = 5 Hz` = Werksdefault, nie bewusst gesetzt.
> Vollständige Einordnung in `PROJEKT-KONTEXT.md`.

---

## 0. Grundregeln / Reihenfolge (unbedingt einhalten)

1. `P0003 = 3` (Expert) zuerst — sonst sind viele PNU nicht schreibbar.
2. Motordaten (Phase 2) nur bei `P0010 = 1`, danach `P0010 = 0`.
3. `P0700 = 2` VOR den BiCo-Umbelegungen (P0700 setzt BiCo-Defaults zurück).
4. OFF2/OFF3/Impulsfreigabe (Phase 9) prüfen, bevor der erste Fahrbefehl kommt.
5. Motor-ID (`P1910 = 1`) braucht anschließend einen echten EIN-Befehl —
   am besten einmalig bei der Inbetriebnahme (BOP-Hand oder bewusster ON).
6. Erst entlastet/aufgebockt testen, dann mit Last (Bremszeiten P1216/P1217).

RS-FF im MM440 ist **Reset-dominant** — darauf beruht die Richtungsverriegelung
(„Ab" während Auffahrt tut nichts, erst Stop). Test: bei Auffahrt Ab tippen → nichts.

---

## 1. Zugriff & Befehlsquelle

| PNU   | IND | Wert | Typ | Bemerkung |
|-------|-----|------|-----|-----------|
| P0003 | –   | 3    | U16 | Expert |
| P0010 | –   | 0    | U16 | (falls noch in IBN) |
| P0700 | 0   | 2    | U16 | Befehlsquelle Klemmen |
| P0725 | –   | 1    | U16 | PNP / high-aktiv |

## 2. Motor-Schnellinbetriebnahme  (nur bei P0010 = 1)

| PNU   | IND | Wert        | Typ   | Bemerkung |
|-------|-----|-------------|-------|-----------|
| P0010 | –   | 1           | U16   | IBN starten |
| P0100 | –   | 0           | U16   | kW, 50 Hz |
| P0300 | 0   | 1           | U16   | Asynchronmotor |
| P0304 | 0   | <Typenschild> | Float | Bemessungsspannung (Stern!) |
| P0305 | 0   | <Typenschild> | Float | Bemessungsstrom |
| P0307 | 0   | 0.75        | Float | Leistung [kW] |
| P0308 | 0   | <Typenschild> | Float | cos φ |
| P0310 | 0   | 50          | Float | Bemessungsfrequenz |
| P0311 | 0   | <Typenschild> | Float | Bemessungsdrehzahl |
| P0335 | 0   | 0           | U16   | eigengekühlt |
| P0640 | 0   | 150         | Float | Überlastfaktor [%] |
| P1300 | 0   | 20          | U16   | Sensorless Vector |
| P1080 | 0   | 0           | Float | f_min (ggf. 1–2 Hz Reserve) |
| P1082 | 0   | 50          | Float | f_max |
| P1120 | 0   | 2.0         | Float | Hochlauf [s] |
| P1121 | 0   | 2.0         | Float | Rücklauf [s] |
| P1135 | 0   | 1.0         | Float | AUS3-Rücklauf [s] |
| P0010 | –   | 0           | U16   | IBN beenden |
| P1910 | –   | 1           | U16   | Motor-ID (danach EIN geben) |

## 3. Digitaleingänge als BiCo-Quellen

`P07xx = 99` macht den DIN zur reinen BiCo-Quelle (Zustand auf `r0722.x`),
ohne eine eingebaute Funktion auszulösen.

| PNU   | IND | Wert | Typ | DIN / Signal |
|-------|-----|------|-----|--------------|
| P0701 | 0   | 99   | U16 | DIN1 Auf      → r0722.0 |
| P0702 | 0   | 99   | U16 | DIN2 Ab       → r0722.1 |
| P0703 | 0   | 99   | U16 | DIN3 Stop (Ö) → r0722.2 |
| P0704 | 0   | 99   | U16 | DIN4 EndOben  → r0722.3 |
| P0705 | 0   | 99   | U16 | DIN5 EndUnten → r0722.4 |

## 4. Freie Funktionsblöcke aktivieren

Wert 1 genügt zum Freischalten. P2801 ist ein Array; IND = Blockindex.
(Rechenreihenfolge/Priorität ist bei den langsamen Tastersignalen unkritisch.)

| PNU   | IND | Wert | Block |
|-------|-----|------|-------|
| P2800 | –   | 1    | FFB Master-Freigabe |
| P2801 | 0   | 1    | AND1 |
| P2801 | 1   | 1    | AND2 |
| P2801 | 3   | 1    | OR1 |
| P2801 | 4   | 1    | OR2 |
| P2801 | 5   | 1    | OR3 |
| P2801 | 9   | 1    | NOT1 |
| P2801 | 10  | 1    | NOT2 |
| P2801 | 14  | 1    | RS-FF1 |
| P2801 | 15  | 1    | RS-FF2 |

## 5. FFB-Verschaltung  (BiCo — siehe Schreibhinweise!)

Werte in BOP-Schreibweise `pnnnn.bit`. Über USS als codierter 32-Bit-Wert
schreiben und per Read-back verifizieren (Abschnitt „USS-Schreibhinweise").

| PNU   | IND | Wert (BOP) | Ergibt | Bedeutung |
|-------|-----|-----------|--------|-----------|
| P2810 | 0   | 722.2     | r2811  | AND1 = Stop |
| P2810 | 1   | 722.3     | r2811  | AND1 = EndOben → EN_auf |
| P2812 | 0   | 722.2     | r2813  | AND2 = Stop |
| P2812 | 1   | 722.4     | r2813  | AND2 = EndUnten → EN_ab |
| P2828 | –   | 2811.0    | r2829  | NOT1 = /EN_auf → Sperre_auf |
| P2830 | –   | 2813.0    | r2831  | NOT2 = /EN_ab  → Sperre_ab |
| P2816 | 0   | 2829.0    | r2817  | OR1 = Sperre_auf |
| P2816 | 1   | 2844.0    | r2817  | OR1 = Q_ab → Reset_auf |
| P2818 | 0   | 2831.0    | r2819  | OR2 = Sperre_ab |
| P2818 | 1   | 2841.0    | r2819  | OR2 = Q_auf → Reset_ab |
| P2840 | 0   | 722.0     | r2841  | RS-FF1 Set = Auf-Taster |
| P2840 | 1   | 2817.0    | r2841  | RS-FF1 Reset = Reset_auf → Q_auf |
| P2843 | 0   | 722.1     | r2844  | RS-FF2 Set = Ab-Taster |
| P2843 | 1   | 2819.0    | r2844  | RS-FF2 Reset = Reset_ab → Q_ab |
| P2820 | 0   | 2841.0    | r2821  | OR3 = Q_auf |
| P2820 | 1   | 2844.0    | r2821  | OR3 = Q_ab → EIN |

## 6. Umrichter-Befehle & Sollwert

| PNU   | IND | Wert (BOP) | Typ  | Bemerkung |
|-------|-----|-----------|------|-----------|
| P0840 | 0   | 2821.0    | BiCo | EIN/AUS1 = OR3 (EIN) |
| P1113 | 0   | 2844.0    | BiCo | Reverse = Q_ab (Abfahrt) |
| P1000 | 0   | 3         | U16  | Sollwert = Festfrequenz |
| P1001 | 0   | 40        | Float| FF1 [Hz] (moderat starten) |
| P1016 | –   | 1         | U16  | FF Direktanwahl |
| P1020 | 0   | 2821.0    | BiCo | FF1 angewählt sobald EIN |

## 7. Haltebremse (MHB)

| PNU   | IND | Wert  | Typ  | Bemerkung |
|-------|-----|-------|------|-----------|
| P1215 | 0   | 1     | U16  | MHB freigeben |
| P0731 | 0   | 52.C  | BiCo | DOUT1 = „Motorhaltebremse aktiv" (=52.12) |
| P0748 | –   | 0     | U16  | DOUT nicht invertiert → fail-safe |
| P1216 | 0   | 1.0   | Float| Lüftzeit ≥ Bremsöffnungs- + Relaiszeit |
| P1217 | 0   | 1.0   | Float| Einfallzeit ≥ Bremsschließ- + Relaiszeit |

## 8. Bremswiderstand / Abfahrt

| PNU   | IND | Wert | Typ | Bemerkung |
|-------|-----|------|-----|-----------|
| P1237 | 0   | 2    | U16 | Chopper aktiv (Einschaltdauer je nach R) |
| P1240 | 0   | 0    | U16 | Vdc-max-Regler AUS |

## 9. OFF2/OFF3/Impulsfreigabe — MÜSSEN „Fest-1" sein

Nach Werksreset + P0700=2 stehen die auf 1 (dauerhaft inaktiv). Prüfen; falls
dort ein `722.x` steht, mit `1` überschreiben, sonst hält ein offener Eingang
den Antrieb in OFF2.

| PNU   | IND | Sollwert | Bemerkung |
|-------|-----|----------|-----------|
| P0844 | 0   | 1        | 1. OFF2 inaktiv |
| P0848 | 0   | 1        | 1. OFF3 inaktiv |
| P0852 | 0   | 1        | Impulsfreigabe |

---

## USS-Schreibhinweise (für Claude Code)

PKW-Auftragskennungen (AK, oberes Nibble der PKE, PNU in den unteren 11 Bit):

- Wort, nicht indiziert:      AK = 2
- Doppelwort/Float, n. ind.:  AK = 3
- Wort, indiziert (Array):    AK = 7   (Index in IND)
- Doppelwort/Float, indiziert:AK = 8   (Index in IND)

Regeln:
- IND „–" = 0 senden. Die meisten Befehls-/BiCo-PNU sind CDS/DDS-indiziert → IND 0.
- Float als IEEE-754 32-Bit in die beiden PWE-Wörter.
- Nach jedem Schreiben mit AK = 1/6 (Lesen) zurücklesen und vergleichen.
  Bei Abweichung stoppen und melden (keine „blinde" Fortsetzung).
- Schreib-Reihenfolge = Abschnittsreihenfolge 0 → 9. Phase 2 zwischen
  `P0010 = 1` und `P0010 = 0` klammern.

**BiCo-Codierung (offen/zu verifizieren):** Die als „pnnnn.bit" markierten Werte
(Abschnitt 5, 6 und P0731) sind KEINE reinen Zahlen. Der MM440 speichert sie als
codierten 32-Bit-Wert. Diese Codierung ist hier NICHT gesichert hinterlegt.
Vorgehen:
1. Einen dieser Parameter einmal am BOP setzen (z. B. `P0840 = 2821.0`),
2. per USS zurücklesen, den Rohwert notieren,
3. daraus die Codierungsregel ableiten und für die übrigen BiCo-PNU anwenden,
4. jeden BiCo-Schreibvorgang per Read-back bestätigen.

Alternativ (pragmatisch): die ~14 BiCo-Zeilen aus Abschnitt 5/6 + P0731 am BOP
eintippen, den kompletten numerischen Rest über USS. Weniger Bring-up-Risiko.

---

## Prompt-Vorschlag für Claude Code

> Lies dieses Manifest. Erzeuge im bestehenden USS-Scaffold eine Funktion, die
> die Parameter in Abschnittsreihenfolge (0→9) per USS-PKW schreibt, mit
> Read-back-Verifikation nach jedem Schreiben und Abbruch bei Abweichung.
> Behandle U16/Float/indizierte PNU gemäß „USS-Schreibhinweise". Für die
> BiCo-Parameter zuerst die Codierung per Read-back eines am BOP gesetzten
> Referenzwerts bestimmen; bis dahin diese Zeilen überspringen und protokollieren.
