#pragma once
#include "drive_control.h"
#include "config_store.h"

// Startet WLAN (STA, Fallback AP) und den Webserver auf Port 80.
// REST-API:
//   GET  /api/status                        -> JSON-Gesamtstatus
//   POST /api/cmd    {"cmd":"reset"}          -> 500ms-Impuls, XPS-AK-Reset
//                    {"cmd":"run","on":true}
//                    {"cmd":"setpoint","hz":25.0}
//                    {"cmd":"reverse","on":false}
//                    {"cmd":"ack"}
//                    {"cmd":"save"}          (P0971=1, RAM->EEPROM)
//   GET  /api/param?pnu=2010&idx=0          -> Parameter lesen
//   POST /api/param  {"pnu":1120,"idx":0,"value":10,"dw":false}
//   GET  /api/stwtest?bit=12                -> r2036-Feasibility (Bit 12|15)
//   GET  /api/drive?cmd=up|down|stop|creep_on|creep_off|auto_on|auto_off
//                   |reserve&ms=4000        -> Soft-Taster + Schleichgang
void webBegin(DriveControl& drive, const Config& c);
void webLoop();
bool wifiIsAp();
String wifiIp();
