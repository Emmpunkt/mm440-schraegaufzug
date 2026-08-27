# MM440 Schrägaufzug — Steuerung mit sanftem Präzisions-Halt

Steuerung für einen **Materialaufzug (Schrägaufzug)** mit Siemens **MICROMASTER 440**
Frequenzumrichter. Ein ESP32-C3 hängt per **USS/RS485** am Umrichter und ergänzt ihn
um Schleichgang, Positionsfahrt, Web-Oberfläche und Home-Assistant-Anbindung.

Aufbauend auf dem eingefrorenen Vorgängerprojekt
**[mm440-uss-bridge](https://github.com/Emmpunkt/mm440-uss-bridge)** — dort liegt die
reine Monitor- und Parametrier-Bridge, die die USS-Grundlagen implementiert
(PKW/PZD, BiCo-Codierung, PNU ≥ 2000). Dieses Repo baut darauf auf und macht daraus
eine Aufzugssteuerung.

---

## ⚠️ Sicherheitshinweis

Das ist ein **Aufzug**. Die komplette Sicherheitslogik läuft **autark im Umrichter**
in den freien Funktionsblöcken (FFB): Endschalter, Richtungsverriegelung,
Selbsthaltung, Haltebremse. Das bleibt so.

- Der ESP ist **kein Sicherheitskreis**. Er steuert Komfortfunktionen
  (Schleichgang, Fernbedienung, Positionsfahrt), **nie** die Endabschaltung.
- Fällt ESP, WLAN oder USS aus, stoppt der Aufzug weiterhin an den Endlagen —
  am realen Gerät durch Abklemmen der Datenleitung während der Fahrt verifiziert.
- Fahrbefehle werden **immer als kurzer Impuls** gesendet, nie als Dauerpegel.
  Warum das wichtig ist, steht weiter unten unter *Gelernte Lektionen*.

**Nachbau auf eigene Gefahr.** Wer das übernimmt, muss die eigene Mechanik,
Endschalter und Bremse selbst bewerten.

---

## Was es kann

| Funktion | Beschreibung |
|---|---|
| **Schleichgang** | Der ESP schaltet eine einstellbare Reststrecke vor der Endlage selbsttätig auf eine zweite Festfrequenz. Der Wagen kommt langsam an — kurzer Bremsweg, kein Überfahren. |
| **Fernsteuerung** | Auf / Ab / Stopp über Web-UI und Home Assistant, parallel zu den vorhandenen Tastern und **hinter** allen Sicherheitsgattern. |
| **Positionsfahrt** | Schieberegler in Metern. Position wird aus dem Wegintegral der Istfrequenz geschätzt und an jeder Endlage neu referenziert. |
| **Fahrparameter** | Geschwindigkeiten, Rampen und Bremsenzeiten unter Klarnamen — ohne P-Nummern zu kennen. |
| **Rückmeldung** | Richtung, Fahrzeit, Schleichgang, Endlagen — auch bei Tasterfahrten, weil der Zustand aus dem Umrichter gelesen wird. |
| **Diagnose** | Istfrequenz, Motorstrom, Zwischenkreis- und Ausgangsspannung, Stör-/Warntexte im Klartext, WLAN-Signal, USS-Statistik. |
| **Sonstiges** | Zweisprachig DE/EN, OTA-Update, Konfiguration im NVS, AP-Fallback ohne WLAN. |

Die **Kalibrieranleitung steht im Gerät selbst** (Web-UI → Schleichgang-Automatik →
„? Kalibrieren"), damit man sie nicht in der Dokumentation suchen muss.

---

## Architektur

**Der ESP entscheidet WANN, der Umrichter macht WAS.**

Die Fahrbefehle laufen als „Soft-Taster" über das USS-Steuerwort in dieselbe
FFB-Logik wie die echten Taster — parallel dazu und hinter Richtungssperre und
Endschalter-Gattern. Möglich wird das durch **`r2036`** („CtrlWrd1 from COM link"):
Der MM440 stellt das per USS empfangene Steuerwort bit-weise als Binektor bereit,
auch wenn `P0700 = 2` (Befehlsquelle Klemmen) es nicht als Befehlsquelle nutzt.

```
Taster ──┐
         ├─XOR─→ RS-FF Set ─→ Selbsthaltung ─→ EIN
USS-Bit ─┘                          ↑
                                    │
Endschalter ──AND──NOT──OR──────────┘  (Reset, dominant)
```

Belegung der Steuerwort-Bits: 12 = Auf, 13 = Stopp, 14 = Schleichgang, 15 = Ab.
Die Fahrbefehle liegen bewusst auf den echt unbelegten Bits 12/15; 13/14 sind
MM440-Motorpoti-Bits, die bei `P1000 = 3` nachweislich wirkungslos sind.

---

## Hardware

| Funktion | Pin (ESP32-C3 Super Mini) | Hinweis |
|---|---|---|
| RS485 TX (→ DI) | GPIO21 | UART1 |
| RS485 RX (← RO) | GPIO20 | Pegelwandler erforderlich |
| RS485 DE + RE | GPIO4 | HIGH = senden |
| Netzschütz | GPIO5 | optional, siehe Einstellungen |

RS485 an MM440 Klemme **29 (P+)** / **30 (N−)**, `P2010 = 8` (38400 Baud),
`P2012 = 2` (PZD), `P2013 = 4` (PKW).

Die vollständige Umrichter-Parametrierung inklusive FFB-Verschaltung liegt in
[`MM440_Schraegaufzug_Parametersatz.md`](MM440_Schraegaufzug_Parametersatz.md).

---

## Bauen und flashen

```bash
# Zugangsdaten anlegen (nicht versioniert)
cp include/config.example.h include/config.h
$EDITOR include/config.h          # WLAN, MQTT, OTA-Passwort

# OTA-Ziel anlegen (nicht versioniert)
cat > platformio_local.ini <<'EOF'
[env:ota]
upload_port  = 192.168.1.50
upload_flags = --auth=DEIN_OTA_PASSWORT
EOF

pio run -e esp32c3_supermini            # bauen
pio run -e esp32c3_supermini -t upload  # erster Flash über USB
pio run -e ota -t upload                # danach drahtlos
```

**Immer `-e <env>` angeben** — ohne `-e` versucht PlatformIO alle Environments
(auch `ota`) und schlägt fehl.

Der USB-Flash braucht `upload_speed = 115200` und `--no-stub`; der native USB-CDC
des C3 verträgt weder höhere Baudraten noch den Flash-Stub. Beides steht schon in
der `platformio.ini`.

---

## REST-API

```
GET  /api/status                          Gesamtstatus inkl. Fahrt und Position
GET  /api/drivecfg                        Fahrparameter mit Klarnamen
POST /api/drivecfg  {"key":"ramp_down","value":1.5}
POST /api/drivecfg  {"save":true}         RAM → EEPROM (P0971)
GET  /api/drive?cmd=up|down|stop
GET  /api/drive?cmd=creep_on|creep_off
GET  /api/drive?cmd=auto_on|auto_off
GET  /api/drive?cmd=reserve&m=1.0     Schleichgang-Reserve vor der Endlage
GET  /api/drive?cmd=tracklen&m=15     Streckenlänge
GET  /api/drive?cmd=goto&m=7.5        Ziel in Metern (alternativ &pct=50)
GET  /api/param?pnu=2010&idx=0            Rohzugriff auf beliebige Parameter
POST /api/param     {"pnu":1120,"idx":0,"value":10,"dw":false}
```

Fahrparameter lassen sich **nur im Stillstand** schreiben — sie wirken sofort.

---

## Gelernte Lektionen

Beim Bauen sind ein paar Dinge teuer erarbeitet worden. Wer Ähnliches vorhat:

- **`r2036` bildet das USS-Steuerwort 1:1 ab**, auch bei `P0700 = 2`. Das ist der
  Schlüssel für Soft-Taster ohne Eingriff in die Sicherheitslogik.
- **BiCo-Codierung:** ein Wert `rNNNN.b` wird als `PNU × 65536 + Bit` geschrieben.
- **PNU ≥ 2000:** Basis-PNU = `PNU − 2000`, Seitenbit `0x8000` im **IND**.
- **Ein überfahrbarer Endschalter plus ein dauerhaft anstehendes Fahrsignal hebelt
  die Endlagenabschaltung aus.** Der Endschalter stoppt, der Wagen rollt über den
  Nocken, der Reset fällt weg — und ein *gehaltener* Taster setzt die Selbsthaltung
  sofort neu. Genau so ist hier ein Wagen auf Block gefahren. Fahrsignale deshalb
  immer nur pulsen, und Nocken so bauen, dass sie betätigt bleiben.
- **Fahrparameter nie bei laufendem Antrieb schreiben** — sie wirken sofort.
- **Umschaltpunkte über den Weg definieren, nicht über die Zeit.** Eine gemessene
  Fahrzeit ist nach der nächsten Geschwindigkeitsänderung wertlos. Das Wegintegral
  `|f_ist| dt` ist dagegen geschwindigkeitsunabhängig — langsamer heißt nur länger.
  Damit lässt sich gefahrlos bei niedriger Geschwindigkeit kalibrieren, und der
  Wert gilt anschließend bei voller Fahrt.
- **Einzelmessungen über USS sind nicht atomar.** Jeder Parameter ist ein eigenes
  Telegramm; wer fünf Werte liest, hat 1,5 s Zeitversatz in einer Zeile. Für
  Beweise den Eingang stabil halten und mehrfach messen.

---

## Lizenz

MIT — siehe [LICENSE](LICENSE).
