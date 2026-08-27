#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include "net_mqtt.h"
#include "config.h"
#include "mm440_faults.h"
#include "drive_params.h"
#include "config_store.h"

static WiFiClient wifiClient;
static PubSubClient mqtt(wifiClient);
static DriveControl* drv = nullptr;
static bool enabled = false;
static uint32_t lastState = 0;
static uint32_t lastParams = 0;
static uint32_t lastReconnect = 0;
static char devId[16];

static char mqttHost[64]; static uint16_t mqttPort;
static char mqttUser[33]; static char mqttPass[64];
static String baseTopic; static String haName;
static bool langEn = false;   // Gerätesprache für Entitätsnamen/Texte
static const char* L(const char* de, const char* en) { return langEn ? en : de; }

static String topic(const char* sub) {
  return baseTopic + "/" + sub;
}

// ------------------------------------------------------------
// HA MQTT Discovery — ein Gerät, mehrere Entitäten
// ------------------------------------------------------------
static void addDevice(JsonDocument& d) {
  JsonObject dev = d["device"].to<JsonObject>();
  dev["identifiers"][0] = devId;
  dev["name"] = haName.c_str();
  dev["manufacturer"] = "Siemens/DIY";
  dev["model"] = "MM440 USS Bridge (ESP32-C3)";
}

static void publishDiscovery() {
  struct Ent { const char* comp; const char* oid; const char* name;
               void (*fill)(JsonDocument&); };

  // Frueher publizierte Entitaeten entfernen: ein leeres RETAINED Payload auf
  // dem Discovery-Topic loescht sie in HA. Ohne das blieben Netzschuetz,
  // Motor-Start und Sollfrequenz als "nicht verfuegbar" stehen. Beim Aufzug
  // sind sie wirkungslos: P0700=2, das USS-Steuerwort ist keine Befehlsquelle
  // fuer Start/Stopp, und ein echtes Netzschuetz ist gar nicht verbaut.
  {
    struct Gone { const char* comp; const char* oid; };
    // Das alte Netzschuetz-"switch" wird geloescht: GPIO5 ist jetzt ein
    // 500-ms-Reset-Impuls (XPS-AK-Quittierung), kein gehaltenes Schuetz mehr.
    // Ersetzt durch den Button "reset" (siehe unten).
    static const Gone GONE[] = {
      {"switch", "run"}, {"number", "setpoint"}, {"switch", "mains"},
    };
    for (uint8_t g = 0; g < sizeof(GONE)/sizeof(GONE[0]); g++) {
      String gt = String(HA_DISCOVERY_PREFIX) + "/" + GONE[g].comp + "/"
                + devId + "/" + GONE[g].oid + "/config";
      mqtt.publish(gt.c_str(), "", true);
    }
  }

  auto pub = [](const char* comp, const char* oid, JsonDocument& d) {
    String t = String(HA_DISCOVERY_PREFIX) + "/" + comp + "/" + devId + "/" + oid + "/config";
    String out; serializeJson(d, out);
    mqtt.publish(t.c_str(), out.c_str(), true);
  };

  // Istfrequenz
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Istfrequenz","Actual frequency");
    d["unique_id"] = String(devId) + "_freq";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ value_json.actual_hz | round(1) }}";
    d["unit_of_measurement"] = "Hz";
    d["state_class"] = "measurement";
    d["availability_topic"] = topic("availability");
    pub("sensor", "freq", d);
  }
  // Störung
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Störung","Fault");
    d["unique_id"] = String(devId) + "_fault";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ 'ON' if value_json.fault else 'OFF' }}";
    d["device_class"] = "problem";
    d["availability_topic"] = topic("availability");
    pub("binary_sensor", "fault", d);
  }
  // Quittier-Button
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Störung quittieren","Acknowledge fault");
    d["unique_id"] = String(devId) + "_ack";
    d["command_topic"] = topic("cmd/ack");
    d["availability_topic"] = topic("availability");
    pub("button", "ack", d);
  }
  // Warnung (binary)
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Warnung","Warning");
    d["unique_id"] = String(devId) + "_warn";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ 'ON' if value_json.alarm else 'OFF' }}";
    d["device_class"] = "problem";
    d["availability_topic"] = topic("availability");
    pub("binary_sensor", "warn", d);
  }
  // Motorstrom
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Motorstrom","Motor current");
    d["unique_id"] = String(devId) + "_curr";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ value_json.current_a | round(2) }}";
    d["unit_of_measurement"] = "A";
    d["device_class"] = "current"; d["state_class"] = "measurement";
    d["availability_topic"] = topic("availability");
    pub("sensor", "curr", d);
  }
  // Zwischenkreisspannung
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Zwischenkreisspannung","DC-link voltage");
    d["unique_id"] = String(devId) + "_dclink";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ value_json.dclink_v | round(0) }}";
    d["unit_of_measurement"] = "V";
    d["device_class"] = "voltage"; d["state_class"] = "measurement";
    d["availability_topic"] = topic("availability");
    pub("sensor", "dclink", d);
  }
  // Ausgangsspannung
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Ausgangsspannung","Output voltage");
    d["unique_id"] = String(devId) + "_uout";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ value_json.outvolt_v | round(0) }}";
    d["unit_of_measurement"] = "V";
    d["device_class"] = "voltage"; d["state_class"] = "measurement";
    d["availability_topic"] = topic("availability");
    pub("sensor", "uout", d);
  }
  // Störungstext
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Störungstext","Fault text");
    d["unique_id"] = String(devId) + "_ftext";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ value_json.fault_text }}";
    d["availability_topic"] = topic("availability");
    pub("sensor", "ftext", d);
  }
  // Warnungstext
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Warnungstext","Warning text");
    d["unique_id"] = String(devId) + "_wtext";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ value_json.warn_text }}";
    d["availability_topic"] = topic("availability");
    pub("sensor", "wtext", d);
  }
  // WLAN-Signal (RSSI)
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("WLAN-Signal", "Wi-Fi signal");
    d["unique_id"] = String(devId) + "_rssi";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ value_json.rssi }}";
    d["unit_of_measurement"] = "dBm";
    d["device_class"] = "signal_strength"; d["state_class"] = "measurement";
    d["entity_category"] = "diagnostic";
    d["availability_topic"] = topic("availability");
    pub("sensor", "rssi", d);
  }

  // ---------------- Netzschuetz ----------------
  // Start / Not-Aus-Reset: HA-Button (momentan). Loest per GPIO5 einen 500-ms-
  // Impuls auf den XPS-AK-Reset aus (parallel zum Handtaster) -- damit laesst sich
  // der Aufzug vom Belade-Ende per HA einschalten. KEINE Sicherheitsfunktion: das
  // XPS gibt nur frei, wenn keine Not-Aus-Lage ansteht, und Reset schaltet nur
  // Leistung, keine Fahrt.
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Start / Reset", "Start / reset");
    d["unique_id"] = String(devId) + "_reset";
    d["command_topic"] = topic("cmd/reset");
    d["icon"] = "mdi:lock-reset";
    d["availability_topic"] = topic("availability");
    pub("button", "reset", d);
  }

  // ---------------- Aufzug: Fahrbefehle als Buttons ----------------
  // Impulse, keine Dauersignale -- die Selbsthaltung sitzt im Umrichter.
  struct Btn { const char* oid; const char* de; const char* en; const char* payload; };
  static const Btn BTNS[] = {
    {"lift_up",   "Aufzug auf",   "Lift up",   "up"},
    {"lift_down", "Aufzug ab",    "Lift down", "down"},
    {"lift_stop", "Aufzug Stopp", "Lift stop", "stop"},
  };
  for (uint8_t i = 0; i < 3; i++) {
    JsonDocument d; addDevice(d);
    d["name"] = L(BTNS[i].de, BTNS[i].en);
    d["unique_id"] = String(devId) + "_" + BTNS[i].oid;
    d["command_topic"] = topic("cmd/lift");
    d["payload_press"] = BTNS[i].payload;
    d["availability_topic"] = topic("availability");
    pub("button", BTNS[i].oid, d);
  }

  // ---------------- Referenzfahrt anfordern ----------------
  // Setzt die Position auf "unbekannt" -> die naechste Fahrt schleicht bis zur
  // Endlage und referenziert sich neu. Impuls-Button, kein autonomes Losfahren.
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Referenzfahrt anfordern", "Request homing");
    d["unique_id"] = String(devId) + "_homing";
    d["command_topic"] = topic("cmd/homing");
    d["icon"] = "mdi:map-marker-question";
    d["availability_topic"] = topic("availability");
    pub("button", "homing", d);
  }

  // ---------------- Schleichgang-Automatik ----------------
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Schleichgang-Automatik", "Creep automation");
    d["unique_id"] = String(devId) + "_creepauto";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ 'ON' if value_json.travel.cfg_enabled else 'OFF' }}";
    d["command_topic"] = topic("cmd/auto");
    d["availability_topic"] = topic("availability");
    d["icon"] = "mdi:speedometer-slow";
    pub("switch", "creepauto", d);
  }
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Reserve vor Endlage", "Reserve before limit");
    d["unique_id"] = String(devId) + "_reserve";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ value_json.travel.cfg_reserve_m | round(1) }}";
    d["command_topic"] = topic("cmd/reserve");
    d["min"] = 0.1; d["max"] = 10; d["step"] = 0.1;
    d["unit_of_measurement"] = "m"; d["mode"] = "box";
    d["entity_category"] = "config";
    d["availability_topic"] = topic("availability");
    pub("number", "reserve", d);
  }

  // ---------------- Fahrparameter (Klarnamen statt P-Nummern) ----------------
  // Eigenes State-Topic: die Werte kommen per USS-Read und werden deshalb
  // seltener publiziert als der Live-Status.
  for (uint8_t i = 0; i < DRIVE_PARAM_COUNT; i++) {
    const DriveParam& pp = DRIVE_PARAMS[i];
    JsonDocument d; addDevice(d);
    d["name"] = L(pp.nameDe, pp.nameEn);
    d["unique_id"] = String(devId) + "_" + pp.key;
    d["state_topic"] = topic("params");
    d["value_template"] = String("{{ value_json.") + pp.key + " }}";
    d["command_topic"] = topic("cmd/dp/") + pp.key;
    d["min"] = pp.minV; d["max"] = pp.maxV; d["step"] = pp.step;
    d["unit_of_measurement"] = pp.unit; d["mode"] = "box";
    d["entity_category"] = "config";
    d["availability_topic"] = topic("availability");
    pub("number", pp.key, d);
  }

  // ---------------- Fahrt-Rueckmeldung ----------------
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Fahrtrichtung", "Travel direction");
    d["unique_id"] = String(devId) + "_dir";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ value_json.travel.dir }}";
    d["icon"] = "mdi:swap-vertical";
    d["availability_topic"] = topic("availability");
    pub("sensor", "dir", d);
  }
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Fahrzeit", "Travel time");
    d["unique_id"] = String(devId) + "_elapsed";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ (value_json.travel.elapsed_ms / 1000) | round(1) }}";
    d["unit_of_measurement"] = "s"; d["state_class"] = "measurement";
    d["availability_topic"] = topic("availability");
    pub("sensor", "elapsed", d);
  }
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Schleichgang", "Creep mode");
    d["unique_id"] = String(devId) + "_creep";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ 'ON' if value_json.travel.creep else 'OFF' }}";
    d["icon"] = "mdi:tortoise";
    d["availability_topic"] = topic("availability");
    pub("binary_sensor", "creep", d);
  }
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Positionsfahrt erlauben", "Allow position travel");
    d["unique_id"] = String(devId) + "_gotoen";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ 'ON' if value_json.travel.cfg_goto else 'OFF' }}";
    d["command_topic"] = topic("cmd/gotoen");
    d["icon"] = "mdi:elevator-up";
    d["entity_category"] = "config";
    d["availability_topic"] = topic("availability");
    pub("switch", "gotoen", d);
  }
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Zielposition", "Target position");
    d["unique_id"] = String(devId) + "_goto";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ value_json.travel.goto_target_m | round(1) }}";
    d["command_topic"] = topic("cmd/goto");
    // Endanschlag = Streckenlaenge zum Zeitpunkt der Discovery. Wird die Laenge
    // spaeter geaendert, zieht der Schieber erst beim naechsten MQTT-Reconnect nach.
    d["min"] = 0; d["max"] = configGet().trackLengthM; d["step"] = 0.1;
    d["unit_of_measurement"] = "m"; d["mode"] = "slider";
    d["icon"] = "mdi:elevator";
    d["availability_topic"] = topic("availability");
    pub("number", "goto", d);
  }
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Position", "Position");
    d["unique_id"] = String(devId) + "_pos";
    d["state_topic"] = topic("state");
    // Bei unbekannter Position bewusst 'unknown' statt einer erfundenen Zahl
    d["value_template"] =
      "{{ value_json.travel.pos_pct | round(1) if value_json.travel.pos_known else 'unknown' }}";
    d["unit_of_measurement"] = "%"; d["state_class"] = "measurement";
    d["icon"] = "mdi:elevator-passenger";
    d["availability_topic"] = topic("availability");
    pub("sensor", "pos", d);
  }
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Position (Meter)", "Position (metres)");
    d["unique_id"] = String(devId) + "_posm";
    d["state_topic"] = topic("state");
    d["value_template"] =
      "{{ value_json.travel.pos_m | round(2) if value_json.travel.pos_known else 'unknown' }}";
    d["unit_of_measurement"] = "m"; d["state_class"] = "measurement";
    d["icon"] = "mdi:arrow-expand-vertical";
    d["availability_topic"] = topic("availability");
    pub("sensor", "posm", d);
  }
  {
    // Diagnose: laeuft die Automatik wegbasiert oder nur im Zeit-Fallback?
    // Der Unterschied ist sicherheitsrelevant genug, um ihn sichtbar zu machen.
    JsonDocument d; addDevice(d);
    d["name"] = L("Streckenmessung gültig", "Distance calibrated");
    d["unique_id"] = String(devId) + "_distcal";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ 'ON' if value_json.travel.creep_by_path else 'OFF' }}";
    d["entity_category"] = "diagnostic";
    d["icon"] = "mdi:ruler";
    d["availability_topic"] = topic("availability");
    pub("binary_sensor", "distcal", d);
  }
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Endlage oben", "Top limit");
    d["unique_id"] = String(devId) + "_endtop";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ 'ON' if value_json.travel.end_oben else 'OFF' }}";
    d["availability_topic"] = topic("availability");
    pub("binary_sensor", "endtop", d);
  }
  {
    JsonDocument d; addDevice(d);
    d["name"] = L("Endlage unten", "Bottom limit");
    d["unique_id"] = String(devId) + "_endbot";
    d["state_topic"] = topic("state");
    d["value_template"] = "{{ 'ON' if value_json.travel.end_unten else 'OFF' }}";
    d["availability_topic"] = topic("availability");
    pub("binary_sensor", "endbot", d);
  }
}

// Fahrparameter per USS lesen und publizieren. Bewusst selten (siehe mqttLoop):
// jeder Wert kostet ein PKW-Telegramm.
static void publishParams() {
  JsonDocument d;
  for (uint8_t i = 0; i < DRIVE_PARAM_COUNT; i++) {
    uint32_t raw; uint16_t err;
    if (drv->readParam(DRIVE_PARAMS[i].pnu, 0, raw, err)) {
      float f; memcpy(&f, &raw, 4);
      d[DRIVE_PARAMS[i].key] = f;
    }
  }
  String out; serializeJson(d, out);
  mqtt.publish(topic("params").c_str(), out.c_str(), true);
}

static void publishState() {
  JsonDocument d;
  d["state"] = driveStateName(drv->state());
  d["running"] = drv->running();
  d["fault"] = drv->fault();
  d["alarm"] = drv->alarm();
  d["comm_ok"] = drv->commOk();
  d["actual_hz"] = drv->actualHz();
  d["setpoint_hz"] = drv->setpointHz();
  d["zsw"] = drv->zsw();
  d["current_a"] = drv->currentA();
  d["dclink_v"]  = drv->dcLinkV();
  d["outvolt_v"] = drv->outVoltV();
  d["rssi"]      = (int)WiFi.RSSI();
  d["fault_text"] = drv->fault() ? faultLabel(drv->faultNum(), langEn) : String("");
  d["warn_text"]  = drv->alarm() ? warnLabel(drv->warnNum(), langEn)  : String("");
  {
    const Config& c = configGet();
    JsonObject t = d["travel"].to<JsonObject>();
    const char* dn = "idle";
    switch (drv->travelDir()) {
      case DriveControl::Dir::UP:   dn = "up";   break;
      case DriveControl::Dir::DOWN: dn = "down"; break;
      default: break;
    }
    t["active"]         = drv->traveling();
    t["dir"]            = dn;
    t["elapsed_ms"]     = drv->travelMs();
    t["creep"]          = drv->creep();
    t["creep_auto"]     = drv->creepAuto();
    t["end_oben"]       = drv->endOben();
    t["end_unten"]      = drv->endUnten();
    t["cfg_enabled"]    = (bool)c.creepEnabled;
    t["cfg_reserve_ms"] = c.creepReserveMs;
    t["cfg_reserve_m"]  = c.creepReserveM;
    t["cfg_track_m"]    = c.trackLengthM;
    t["creep_by_path"]  = drv->creepByPath();
    t["pos_known"]      = drv->posKnown();
    t["pos_pct"]        = drv->posPct();
    t["pos_m"]          = drv->posM();
    t["goto_active"]    = drv->gotoActive();
    t["goto_target"]    = drv->gotoTarget();
    t["goto_target_m"]  = drv->gotoTarget() / 100.0f * c.trackLengthM;
    t["cfg_goto"]       = (bool)c.gotoEnabled;
    t["cfg_up_ms"]      = c.travelMsUp;
    t["cfg_down_ms"]    = c.travelMsDown;
  }
  String out; serializeJson(d, out);
  mqtt.publish(topic("state").c_str(), out.c_str(), true);
}

static void onMessage(char* t, byte* payload, unsigned int len) {
  String tp(t);
  String pl; pl.reserve(len);
  for (unsigned int i = 0; i < len; i++) pl += (char)payload[i];

  if (tp == topic("cmd/reset"))    { drv->resetPulse(); }   // HA-Button-Press
  else if (tp == topic("cmd/run")) { drv->run(pl == "ON"); }
  else if (tp == topic("cmd/setpoint")) { drv->setSetpointHz(pl.toFloat()); }
  else if (tp == topic("cmd/ack")) { drv->ackFault(); }
  // --- Aufzug: Fahrbefehle als kurze STW-Impulse (nie Dauerpegel!) ---
  else if (tp == topic("cmd/lift")) {
    uint8_t bit = 0xFF; uint8_t cycles = 5;
    (void)bit; (void)cycles;
    if      (pl == "up")   drv->liftUp();
    else if (pl == "down") drv->liftDown();
    else if (pl == "stop") drv->gotoAbort();   // stoppt + bricht Zielfahrt ab
  }
  else if (tp == topic("cmd/goto")) {           // Nutzlast jetzt in Metern
    const Config& c = configGet();
    if (c.trackLengthM > 0.1f) drv->gotoPct(pl.toFloat() / c.trackLengthM * 100.0f);
  }
  else if (tp == topic("cmd/gotoen")) {
    Config& c = configGet();
    c.gotoEnabled = (pl == "ON") ? 1 : 0;
    if (!c.gotoEnabled) drv->gotoAbort();
    configSave(c);
  }
  else if (tp == topic("cmd/homing")) { drv->requestHoming(); }
  else if (tp == topic("cmd/auto")) {
    Config& c = configGet();
    c.creepEnabled = (pl == "ON") ? 1 : 0;
    configSave(c);
  }
  else if (tp == topic("cmd/reserve")) {
    float m = pl.toFloat();                    // jetzt in Metern, nicht Sekunden
    if (m >= 0.1f && m <= 10.0f) {
      Config& c = configGet();
      c.creepReserveM = m;
      configSave(c);
    }
  }
  else if (tp.startsWith(topic("cmd/dp/"))) {
    String key = tp.substring(topic("cmd/dp/").length());
    const DriveParam* dp = driveParamByKey(key.c_str());
    // Fahrparameter wirken sofort -> nur im Stillstand schreiben
    if (dp && !drv->running() && !drv->traveling()) {
      float v = pl.toFloat();
      if (v >= dp->minV && v <= dp->maxV) {
        uint32_t bits; memcpy(&bits, &v, 4);
        uint16_t err;
        drv->writeParam(dp->pnu, 0, bits, true, err);
      }
    }
    publishParams();
  }
  publishState();
}

static void connect() {
  String will = topic("availability");
  if (mqtt.connect(devId, mqttUser, mqttPass,
                   will.c_str(), 0, true, "offline")) {
    mqtt.publish(will.c_str(), "online", true);
    mqtt.subscribe(topic("cmd/#").c_str());
    publishDiscovery();
    publishState();
    publishParams();
  }
}

void mqttBegin(DriveControl& drive, const Config& c) {
  drv = &drive;
  if (strlen(c.mqttHost) == 0) { enabled = false; return; }
  enabled = true;
  strncpy(mqttHost, c.mqttHost, sizeof(mqttHost) - 1); mqttHost[sizeof(mqttHost)-1] = '\0';
  strncpy(mqttUser, c.mqttUser, sizeof(mqttUser) - 1); mqttUser[sizeof(mqttUser)-1] = '\0';
  strncpy(mqttPass, c.mqttPass, sizeof(mqttPass) - 1); mqttPass[sizeof(mqttPass)-1] = '\0';
  mqttPort  = c.mqttPort;
  baseTopic = configMqttBase();
  haName    = c.deviceName;
  langEn    = (strcmp(c.language, "en") == 0);
  snprintf(devId, sizeof(devId), "mm440_%06lx",
           (unsigned long)(ESP.getEfuseMac() & 0xFFFFFF));
  mqtt.setServer(mqttHost, mqttPort);
  mqtt.setBufferSize(1024);          // Discovery-Payloads > 256 Byte
  mqtt.setCallback(onMessage);
}

void mqttLoop() {
  if (!enabled || WiFi.status() != WL_CONNECTED) return;
  if (!mqtt.connected()) {
    if (millis() - lastReconnect > 5000) { lastReconnect = millis(); connect(); }
    return;
  }
  mqtt.loop();
  if (millis() - lastState > 1000) { lastState = millis(); publishState(); }
  // Fahrparameter kosten je ein PKW-Telegramm -> deutlich seltener,
  // und nie waehrend einer Fahrt (da zaehlt jede Regelrate).
  if (millis() - lastParams > 30000 && !drv->traveling()) {
    lastParams = millis(); publishParams();
  }
}
