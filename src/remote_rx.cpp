#include "remote_rx.h"
#include <WiFi.h>
#include <esp_now.h>
#include <Preferences.h>
#include "mbedtls/md.h"
#include "config_store.h"
#include "fb_secret.h"

// ============================================================
//  ESP-NOW-Empfang der Akku-Fernbedienung
// ------------------------------------------------------------
//  Sender: XIAO ESP32S3 mit ESPHome (schraegaufzug-fernbedienung.yaml). Pro
//  Tastendruck EIN Paket direkt an diesen ESP -- kein Router, keine Anmeldung.
//  Fehlt die Bestaetigung, wiederholt die Fernbedienung mit DEMSELBEN Zaehler
//  (ggf. auf einem anderen Kanal) und verwirft den Befehl nach ~1,5 s.
//
//  Sicherheit (nicht wegoptimieren!):
//  - Angenommen wird nur ein Paket vom bekannten Absender, mit gueltigem HMAC
//    (gemeinsamer Schluessel in fb_secret.h) und einem Zaehler GROESSER als dem
//    zuletzt angenommenen. Wiederholte oder aufgezeichnete Pakete werden so nie
//    ein zweites Mal ausgefuehrt -- auch nicht nach einem Neustart (Zaehler im NVS).
//  - Der Empfangs-Callback laeuft im WLAN-Task: dort NICHTS schalten (die
//    Fahrbefehle fahren blockierend mehrere USS-Zyklen). Er legt das Paket nur
//    in eine Queue; ausgefuehrt wird in remoteLoop() aus der Hauptschleife.
//  - Stopp wirkt immer. Auf/Ab nur mit Freigabe (Config.remoteEnabled), ohne
//    Stoerung und mit USS-Verbindung. Fahrbefehle sind STW-Impulse
//    (liftUp/liftDown), nie Dauersignale -- die Selbsthaltung sitzt im Umrichter.
// ============================================================

namespace {

constexpr uint8_t REMOTE_MAC[6] = {0x34, 0x85, 0x18, 0x71, 0x67, 0xF0};
constexpr uint8_t PKT_VERSION = 1;
constexpr size_t  TAG_LEN = 8;              // HMAC-SHA256, auf 8 Byte gekuerzt

// Muss byte-genau zu includes/schraegaufzug_fernbedienung.h (ESPHome) passen.
struct __attribute__((packed)) FbPacket {
  uint8_t  magic[2];   // 'F','B'
  uint8_t  version;    // PKT_VERSION
  uint8_t  cmd;        // 0 = Lebenszeichen, 1 = Auf, 2 = Stopp, 3 = Ab
  uint32_t seq;        // streng monoton steigend (little endian)
  uint16_t batMv;      // Akkuspannung der Fernbedienung [mV], 0 = unbekannt
  uint8_t  channel;    // Kanal, auf dem gesendet wurde
  uint8_t  attempt;    // Sendeversuch 1..n
  uint8_t  tag[TAG_LEN];
};
static_assert(sizeof(FbPacket) == 20, "Paketformat muss zur Fernbedienung passen");

struct RxItem {
  uint8_t src[6];
  uint8_t len;
  uint8_t data[sizeof(FbPacket)];
};

DriveControl*  drv = nullptr;
QueueHandle_t  rxQueue = nullptr;
bool           active = false;              // ESP-NOW initialisiert
uint32_t       lastSeq = 0;                 // zuletzt angenommener Zaehler (NVS)
uint32_t       seenAt = 0;                  // millis() des letzten gueltigen Pakets, 0 = nie
uint8_t        lastCmd = 0;
const char*    lastResult = "";
uint16_t       lastBatMv = 0;
uint8_t        lastChannel = 0, lastAttempt = 0;
uint32_t       rxOk = 0, rxDup = 0, rxBad = 0, rxForeign = 0;
volatile uint32_t rxDropped = 0;            // Queue voll (im WLAN-Task gezaehlt)

void onRecv(const uint8_t* src, const uint8_t* data, int len) {
  // WLAN-Task: nur kopieren und weiterreichen -- keine Logik, kein USS.
  if (!rxQueue || len <= 0) return;
  RxItem it;
  memcpy(it.src, src, 6);
  it.len = (uint8_t)(len < (int)sizeof(it.data) ? len : (int)sizeof(it.data));
  memcpy(it.data, data, it.len);
  if (len != (int)sizeof(FbPacket)) it.len = 0;   // falsche Laenge -> in handle() verwerfen
  if (xQueueSend(rxQueue, &it, 0) != pdTRUE) rxDropped++;
}

bool tagOk(const FbPacket& p) {
  uint8_t full[32];
  const mbedtls_md_info_t* info = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  if (mbedtls_md_hmac(info, FB_KEY, sizeof(FB_KEY),
                      reinterpret_cast<const uint8_t*>(&p), offsetof(FbPacket, tag),
                      full) != 0)
    return false;
  uint8_t diff = 0;                         // Vergleich mit konstanter Laufzeit
  for (size_t i = 0; i < TAG_LEN; i++) diff |= full[i] ^ p.tag[i];
  return diff == 0;
}

void saveSeq(uint32_t s) {
  Preferences pr;
  if (pr.begin("fbrx", false)) { pr.putUInt("seq", s); pr.end(); }
}

const char* cmdName(uint8_t c) {
  switch (c) { case 1: return "auf"; case 2: return "stopp"; case 3: return "ab"; default: return "ping"; }
}

void handle(const RxItem& it) {
  if (memcmp(it.src, REMOTE_MAC, 6) != 0) { rxForeign++; return; }
  FbPacket p;
  if (it.len != sizeof(p)) { rxBad++; return; }
  memcpy(&p, it.data, sizeof(p));
  if (p.magic[0] != 'F' || p.magic[1] != 'B' || p.version != PKT_VERSION ||
      p.cmd > 3 || !tagOk(p)) {
    rxBad++;
    return;
  }
  if (p.seq <= lastSeq) { rxDup++; return; }   // Wiederholung oder Aufzeichnung
  lastSeq = p.seq;
  saveSeq(lastSeq);                             // VOR dem Ausfuehren sichern
  rxOk++;
  seenAt = millis();
  if (seenAt == 0) seenAt = 1;
  lastCmd = p.cmd;
  if (p.batMv) lastBatMv = p.batMv;             // beim Weck-Druck oft noch ungemessen (0)
  lastChannel = p.channel;
  lastAttempt = p.attempt;

  const Config& c = configGet();
  switch (p.cmd) {
    case 2:                                     // Stopp: immer, bricht auch Zielfahrt ab
      drv->gotoAbort();
      lastResult = "ok";
      break;
    case 1:
    case 3:
      if (!c.remoteEnabled)    lastResult = "disabled";
      else if (drv->fault())   lastResult = "fault";
      else if (!drv->commOk()) lastResult = "nocomm";
      else {
        if (p.cmd == 1) drv->liftUp(); else drv->liftDown();
        lastResult = "ok";
      }
      break;
    default:
      lastResult = "ping";
  }
  Serial.printf("[fb] seq=%u %s -> %s (Kanal %u, Versuch %u, %u mV)\n",
                (unsigned)p.seq, cmdName(p.cmd), lastResult,
                p.channel, p.attempt, p.batMv);
}

}  // namespace

void remoteBegin(DriveControl& drive) {
  drv = &drive;
  Preferences pr;
  if (pr.begin("fbrx", true)) { lastSeq = pr.getUInt("seq", 0); pr.end(); }
  rxQueue = xQueueCreate(8, sizeof(RxItem));
  // Arduino-Default ist Modem-Sleep: das Funkmodul schlaeft zwischen den
  // Beacons und verpasst dabei ESP-NOW-Pakete der Fernbedienung.
  WiFi.setSleep(false);
  if (esp_now_init() != ESP_OK) {
    Serial.println("[fb] esp_now_init fehlgeschlagen -- Fernbedienung inaktiv");
    return;
  }
  esp_now_register_recv_cb(onRecv);
  active = true;
  Serial.printf("[fb] ESP-NOW aktiv, Kanal %d, letzter Zaehler %u\n",
                WiFi.channel(), (unsigned)lastSeq);
}

void remoteLoop() {
  if (!rxQueue) return;
  RxItem it;
  while (xQueueReceive(rxQueue, &it, 0) == pdTRUE) handle(it);
}

void remoteStatusJson(JsonObject o) {
  const Config& c = configGet();
  o["active"]       = active;
  o["enabled"]      = (bool)c.remoteEnabled;
  o["seen"]         = seenAt != 0;
  o["ago_s"]        = seenAt ? (millis() - seenAt) / 1000 : 0;
  o["cmd"]          = cmdName(lastCmd);
  o["result"]       = lastResult;
  o["bat_mv"]       = lastBatMv;
  o["channel"]      = lastChannel;
  o["attempt"]      = lastAttempt;
  o["lift_channel"] = WiFi.channel();
  o["rx_ok"]        = rxOk;
  o["rx_dup"]       = rxDup;
  o["rx_bad"]       = rxBad;
  o["rx_foreign"]   = rxForeign;
  o["rx_dropped"]   = (uint32_t)rxDropped;
}
