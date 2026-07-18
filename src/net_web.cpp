#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include "net_web.h"
#include "config.h"
#include "config_store.h"
#include "mm440.h"
#include "mm440_faults.h"
#include "drive_params.h"

static WebServer server(80);
static DriveControl* drv = nullptr;
static bool apMode = false;
static uint32_t rebootAt = 0;   // 0 = kein Reboot geplant

bool wifiIsAp() { return apMode; }
String wifiIp() { return apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString(); }

// ------------------------------------------------------------
// Eingebettete Oberfläche (eine Seite, pollt /api/status)
// ------------------------------------------------------------
static const char INDEX_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="de"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MM440 Bridge</title>
<style>
 body{font-family:system-ui,sans-serif;background:#111;color:#eee;margin:0;padding:1rem;max-width:640px;margin-inline:auto}
 h1{font-size:1.2rem} .card{background:#1c1c1e;border-radius:10px;padding:1rem;margin-bottom:1rem}
 .row{display:flex;justify-content:space-between;align-items:center;margin:.4rem 0}
 button{background:#2d6cdf;color:#fff;border:0;border-radius:8px;padding:.6rem 1rem;font-size:1rem;cursor:pointer}
 button.red{background:#c0392b} button.grey{background:#444}
 .big{font-size:2rem;font-weight:700} .st{padding:.15rem .6rem;border-radius:6px;font-weight:600}
 .st.RUNNING{background:#1e8e3e}.st.READY{background:#2d6cdf}.st.FAULT{background:#c0392b}
 .st.MAINS_OFF{background:#555}.st.BOOTING{background:#b07d0f}.st.COMM_LOST{background:#8e44ad}
 .row{flex-wrap:wrap;gap:.4rem}
 .btns{display:grid;grid-template-columns:repeat(3,1fr);gap:.5rem;margin:.6rem 0 .2rem}
 .btns button{width:100%;padding:.7rem .2rem}
 .btns2{display:grid;grid-template-columns:repeat(2,1fr);gap:.5rem;margin:.6rem 0 .2rem}
 .btns2 button{width:100%}
 .prow{display:flex;flex-direction:column;gap:.2rem;margin:.55rem 0}
 .prow .lbl{font-size:.9rem;color:#aaa}
 .prow .ctl{display:flex;gap:.4rem;align-items:center}
 .prow input{flex:1;min-width:0;background:#2a2a2c;color:#eee;border:1px solid #444;border-radius:6px;padding:.45rem}
 .prow button{flex:0 0 auto;padding:.45rem .8rem;font-size:.9rem}
 details.help{margin-top:.5rem;font-size:.85rem}
 details.help summary{cursor:pointer;color:#2d6cdf;list-style:none;font-size:.85rem}
 details.help summary::-webkit-details-marker{display:none}
 details.help .htxt{white-space:pre-line;color:#bbb;margin-top:.5rem;line-height:1.45}
 input[type=range]{width:100%} input[type=number],input[type=text]{background:#2a2a2c;color:#eee;border:1px solid #444;border-radius:6px;padding:.4rem;width:6rem}
 .warn{color:#e6b400} .err{color:#ff6b6b} label{font-size:.9rem;color:#aaa}
</style></head><body>
<h1>MM440 USS Bridge</h1>
<div style="text-align:right"><a id="lang" style="color:#888;cursor:pointer;margin-right:.8rem">DE | EN</a><a href="/settings" style="color:#2d6cdf" data-i18n="settings">&#9881; Einstellungen</a></div>

<div class="card">
 <div class="row"><span data-i18n="zustand">Zustand</span><span id="state" class="st">–</span></div>
 <div class="row"><span data-i18n="istfreq">Istfrequenz</span><span class="big"><span id="hz">0.0</span> Hz</span></div>
 <div class="row"><span>ZSW</span><code id="zsw">0x0000</code></div>
 <div class="row"><span data-i18n="strom">Motorstrom</span><span><span id="cur">0.0</span> A</span></div>
 <div class="row"><span data-i18n="zk">Zwischenkreis</span><span><span id="dc">0</span> V</span></div>
 <div class="row"><span data-i18n="uout">Ausgangsspannung</span><span><span id="uo">0</span> V</span></div>
 <div class="row"><span id="fault" class="err"></span><span id="warntxt" class="warn"></span></div>
 <div class="row"><span id="alarm" class="warn"></span><span id="comm"></span></div>
 <div class="row"><span data-i18n="wlan">WLAN</span><span><span id="rssi">–</span> dBm <span id="rssiq"></span></span></div>
</div>

<div class="card">
 <div class="row"><b data-i18n="netz">Netzsch&uuml;tz</b><span id="mstate">&ndash;</span></div>
 <div class="btns2">
  <button id="mOn" onclick="cmd({cmd:'mains',on:true})" data-i18n="ein">Ein</button>
  <button id="mOff" class="red" onclick="cmd({cmd:'mains',on:false})" data-i18n="aus">Aus</button>
 </div>
 <div class="row" style="font-size:.8rem;color:#888"><span id="mhint"></span></div>
</div>

<div class="card">
 <b data-i18n="lift">Aufzug</b>
 <div class="row"><span data-i18n="fahrt">Fahrt</span><span id="tstate">&ndash;</span></div>
 <div class="row"><span data-i18n="creepst">Schleichgang</span><span id="tcreep">&ndash;</span></div>
 <div class="row"><span data-i18n="endsw">Endschalter</span><span id="tend">&ndash;</span></div>
 <div class="btns">
  <button onclick="dcmd('up')" data-i18n="auf">Auf</button>
  <button class="red" onclick="dcmd('stop')" data-i18n="stopp">Stopp</button>
  <button onclick="dcmd('down')" data-i18n="ab">Ab</button>
 </div>
 <div class="row" style="justify-content:flex-end">
  <button class="grey" style="padding:.4rem .8rem;font-size:.85rem"
          onclick="cmd({cmd:'ack'})" data-i18n="quit">Quittieren</button>
 </div>
</div>

<div class="card">
 <b data-i18n="posit">Position</b>
 <div class="row"><label><input type="checkbox" id="gen" onchange="dcmd(this.checked?'goto_on':'goto_off')"> <span data-i18n="posan">Positionsfahrt erlauben</span></label></div>
 <div class="row"><span data-i18n="poscur">Aktuell</span>
  <span><b><span id="pospct">&ndash;</span></b> <span id="posunk" class="warn"></span></span></div>
 <div class="row"><label><span data-i18n="posziel">Ziel:</span> <b><span id="gv">50</span> %</b></label></div>
 <input type="range" id="gsl" min="0" max="100" step="1" value="50"
        oninput="document.getElementById('gv').textContent=this.value">
 <div class="btns2">
  <button onclick="gogo()" data-i18n="anfahren">Anfahren</button>
  <button class="red" onclick="dcmd('stop')" data-i18n="stopp">Stopp</button>
 </div>
 <div class="row"><span id="gmsg" style="font-size:.85rem"></span></div>
 <div class="row" style="font-size:.8rem;color:#888"><span data-i18n="poshint">Schätzung ohne Geber: wird an jeder Endlage neu referenziert und driftet dazwischen. Der Endschalter bleibt die harte Grenze.</span></div>
</div>

<div class="card">
 <b data-i18n="autom">Schleichgang-Automatik</b>
 <div class="row"><label><input type="checkbox" id="autoc" onchange="dcmd(this.checked?'auto_on':'auto_off')"> <span data-i18n="autoon">aktiv</span></label>
  <span id="swinfo" style="font-size:.85rem;color:#888"></span></div>
 <div class="prow"><span class="lbl" data-i18n="reserve">Reserve vor Endlage</span>
  <span class="ctl"><input type="number" id="res" step="0.5" min="0.5" max="30">
   <span style="color:#888">s</span>
   <button class="grey" onclick="setres()" data-i18n="uebern">&Uuml;bernehmen</button></span></div>
 <div class="row"><span data-i18n="fzeit">Fahrzeit auf / ab</span>
  <span><span id="tup">&ndash;</span> / <span id="tdown">&ndash;</span> s</span></div>
 <div class="row" style="font-size:.8rem;color:#888"><span data-i18n="reshint">Hinweis: im Schleichgang dauert die Reststrecke rund viermal so lang wie die eingestellte Reserve.</span></div>
 <details class="help"><summary data-i18n="helpsum">? Kalibrieren &ndash; Kurzanleitung</summary>
  <div class="htxt" data-i18n="helptxt"></div></details>
</div>

<div class="card">
 <b data-i18n="fparam">Fahrparameter</b>
 <div id="dcfg"></div>
 <div class="row"><button class="grey" onclick="dsave()" data-i18n="persist">Dauerhaft speichern</button>
  <span id="dcmsg" style="font-size:.85rem"></span></div>
</div>

<div class="card" style="font-size:.85rem;color:#888" id="stats"></div>
<footer style="text-align:center;margin:1.4rem 0 .3rem;opacity:.55">
 <a href="https://github.com/Emmpunkt/mm440-uss-bridge" target="_blank" rel="noopener" style="color:#999;text-decoration:none;font-size:.78rem">
  <img src="data:image/png;base64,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" alt="Logo" style="height:26px;vertical-align:middle;margin-right:.4rem;opacity:.9">
  github.com/Emmpunkt/mm440-uss-bridge
 </a>
</footer>

<script>
async function cmd(o){await fetch('/api/cmd',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(o)});poll();}
window.LANG='de';
const I18N={de:{settings:"⚙ Einstellungen",wlan:"WLAN",qExc:"Ausgezeichnet",qGood:"Gut",qFair:"Mittel",qWeak:"Schwach",zustand:"Zustand",istfreq:"Istfrequenz",strom:"Motorstrom",zk:"Zwischenkreis",uout:"Ausgangsspannung",stopp:"Stopp",quit:"Quittieren",fault:"Störung",warn:"Warnung",noreply:"USS: keine Antwort",lift:"Aufzug",fahrt:"Fahrt",creepst:"Schleichgang",endsw:"Endschalter",auf:"Auf",ab:"Ab",autom:"Schleichgang-Automatik",autoon:"aktiv",reserve:"Reserve vor Endlage",uebern:"\u00dcbernehmen",fzeit:"Fahrzeit auf / ab",reshint:"Hinweis: im Schleichgang dauert die Reststrecke rund viermal so lang wie die eingestellte Reserve.",fparam:"Fahrparameter",persist:"Dauerhaft speichern",set:"Setzen",idle:"steht",updir:"f\u00e4hrt auf",downdir:"f\u00e4hrt ab",yes:"ja",no:"nein",free:"frei",oben:"oben",unten:"unten",saved:"gespeichert",running:"Antrieb l\u00e4uft",posit:"Position",poscur:"Aktuell",posziel:"Ziel:",anfahren:"Anfahren",unbekannt:"unbekannt \u2013 erst eine Endlage anfahren",poshint:"Sch\u00e4tzung ohne Geber: wird an jeder Endlage neu referenziert und driftet dazwischen. Der Endschalter bleibt die harte Grenze.",fahrtzu:"f\u00e4hrt zu",posan:"Positionsfahrt erlauben",netz:"Netzsch\u00fctz",ein:"Ein",aus:"Aus",nc:"kein Sch\u00fctz verbaut \u2013 Umrichter dauerhaft am Netz",mon:"eingeschaltet",moff:"ausgeschaltet",helpsum:"? Kalibrieren \u2013 Kurzanleitung",helptxt:"WANN neu kalibrieren?\nImmer nach einer Aenderung von Fahrgeschwindigkeit, Anfahr- oder Bremsrampe. Diese Werte gehen direkt in die Fahrzeit ein \u2014 eine alte Messung passt dann nicht mehr.\n\n1) FAHRZEIT messen (fuer den Schleichgang)\n\u2022 Automatik hier ausschalten.\n\u2022 Wagen in eine Endlage fahren, bis der Endschalter stoppt.\n\u2022 Komplett bis zur anderen Endlage durchfahren, ohne unterwegs zu stoppen.\n\u2022 Der Wert wird automatisch uebernommen (Fahrzeit auf / ab).\n\u2022 Dasselbe in der Gegenrichtung.\n\u2022 Automatik wieder einschalten.\n\n2) RESERVE einstellen\nAbstand vor der Endlage, ab dem langsam gefahren wird. Achtung: die Strecke dauert im Schleichgang rund viermal so lang. 4 s Reserve ergeben also etwa 12 s Kriechen; fuer rund 5 s Kriechen 1,5 s einstellen.\n\n3) POSITION kalibrieren (fuer den Schieberegler)\nLaeuft in denselben Fahrten wie Schritt 1 mit \u2014 wichtig ist nur, dass die Automatik dabei AUS ist und durchgehend voll gefahren wird.\n\nWICHTIG\n\u2022 Nur Fahrten von Endlage zu Endlage ohne Schleichgang werden als Messung gewertet. Alles andere wird verworfen \u2014 kaputt gehen kann dabei nichts.\n\u2022 Fahrbefehle immer nur antippen, nie gedrueckt halten. Ein gehaltener Taster setzt die Fahrt nach dem Endschalter sofort neu.\n\u2022 Nach dem Einschalten ist die Position unbekannt, bis der Wagen einmal eine Endlage beruehrt hat."},en:{settings:"⚙ Settings",wlan:"Wi-Fi",qExc:"Excellent",qGood:"Good",qFair:"Fair",qWeak:"Weak",zustand:"State",istfreq:"Actual frequency",strom:"Motor current",zk:"DC link",uout:"Output voltage",stopp:"Stop",quit:"Acknowledge",idx:"Idx",fault:"Fault",warn:"Warning",noreply:"USS: no reply",lift:"Lift",fahrt:"Travel",creepst:"Creep",endsw:"Limit switches",auf:"Up",ab:"Down",autom:"Creep automation",autoon:"enabled",reserve:"Reserve before limit",uebern:"Apply",fzeit:"Travel time up / down",reshint:"Note: in creep mode the remaining distance takes about four times the configured reserve.",fparam:"Drive parameters",persist:"Store permanently",set:"Set",idle:"idle",updir:"going up",downdir:"going down",yes:"yes",no:"no",free:"clear",oben:"top",unten:"bottom",saved:"saved",running:"drive is running",posit:"Position",poscur:"Current",posziel:"Target:",anfahren:"Go to",unbekannt:"unknown \u2013 reach a limit switch first",poshint:"Estimate without encoder: re-referenced at every limit switch, drifts in between. The limit switch remains the hard stop.",fahrtzu:"going to",posan:"Allow position travel",netz:"Mains contactor",ein:"On",aus:"Off",nc:"no contactor fitted \u2013 inverter permanently powered",mon:"on",moff:"off",helpsum:"? Calibration \u2013 quick guide",helptxt:"WHEN to recalibrate?\nAfter every change to travel speed, accel or decel ramp. These feed directly into travel time \u2014 an old measurement no longer fits.\n\n1) MEASURE TRAVEL TIME (for creep mode)\n\u2022 Switch the automation off here.\n\u2022 Drive to a limit switch until it stops.\n\u2022 Run all the way to the opposite limit without stopping.\n\u2022 The value is stored automatically (travel time up / down).\n\u2022 Repeat in the other direction.\n\u2022 Switch the automation back on.\n\n2) SET THE RESERVE\nDistance before the limit where creep starts. Note: that stretch takes about four times longer at creep speed. 4 s reserve gives roughly 12 s of crawling; for about 5 s set 1.5 s.\n\n3) CALIBRATE POSITION (for the slider)\nHappens during the same runs as step 1 \u2014 all that matters is that the automation is OFF and the run is at full speed throughout.\n\nIMPORTANT\n\u2022 Only limit-to-limit runs without creep count as a measurement. Anything else is discarded \u2014 nothing can break.\n\u2022 Always tap travel commands, never hold them. A held button re-triggers the run right after the limit switch.\n\u2022 After power-up the position is unknown until the car has touched a limit."}};
const FAULTS={1:["Überstrom","Overcurrent"],2:["Überspannung","Overvoltage"],3:["Unterspannung","Undervoltage"],4:["Umrichter-Übertemperatur","Inverter over-temperature"],5:["Umrichter I²t","Inverter I²t"],11:["Motor-Übertemperatur","Motor over-temperature"],12:["Umrichtertemp Signalverlust","Inverter temp signal lost"],15:["Motortemp Signalverlust","Motor temp signal lost"],20:["Netzphasenausfall","Mains phase loss"],21:["Erdschluss","Earth fault"],22:["Leistungsteil-Störung (HW)","Power stack fault (HW)"],23:["Ausgangsfehler","Output fault"],30:["Lüfter defekt","Fan failed"],35:["Auto-Wiederanlauf","Auto restart"],41:["Motordaten-Identifikation","Motor data identification"],42:["Drehzahlregler-Optimierung","Speed control optimization"],51:["Parameter-EEPROM","Parameter EEPROM"],52:["Leistungsteil (Lesefehler)","Power stack (read error)"],60:["Asic-Timeout","ASIC timeout"],70:["CB-Sollwert (Comm-Board)","CB setpoint (comm board)"],71:["USS BOP-Link Telegrammausfall","USS BOP-link telegram loss"],72:["USS COM-Link Telegrammausfall","USS COM-link telegram loss"],80:["ADC Signalverlust","ADC signal lost"],85:["Externe Störung","External fault"],101:["Stapelüberlauf","Stack overflow"],221:["PID-Rückführung < min","PID feedback < min"],222:["PID-Rückführung > max","PID feedback > max"],450:["BIST-Diagnose","BIST diagnostics"]},WARNS={501:["Strombegrenzung","Current limit"],502:["Überspannungsgrenze","Overvoltage limit"],503:["Unterspannungsgrenze","Undervoltage limit"],504:["Umrichter-Übertemperatur","Inverter over-temperature"],505:["Umrichter I²t","Inverter I²t"],506:["Umrichter-Lastspiel","Inverter duty cycle"],511:["Motor-Übertemperatur","Motor over-temperature"],512:["Motortemp Signalverlust","Motor temp signal lost"],520:["Kühlkörper-Übertemperatur","Heatsink over-temperature"],521:["Umgebungs-Übertemperatur","Ambient over-temperature"],522:["I²C Lesetimeout","I²C read timeout"],523:["Ausgangsfehler","Output fault"],541:["Motordaten-Identifikation aktiv","Motor data identification active"],542:["Drehzahlregler-Opt aktiv","Speed control opt active"],590:["Geber Signalverlust","Encoder signal lost"],600:["RTOS Overrun","RTOS overrun"],700:["CB-Warnung","CB warning"],710:["USS BOP-Link Komm-Fehler","USS BOP-link comm error"],711:["USS COM-Link Komm-Fehler","USS COM-link comm error"],910:["Vdc-max-Regler inaktiv","Vdc-max controller inactive"],911:["Vdc-max-Regler aktiv","Vdc-max controller active"],920:["ADC-Parameter falsch","ADC parameters wrong"],922:["Keine Last am Umrichter","No load on inverter"],923:["JOG links+rechts gleichzeitig","JOG left+right simultaneously"]};
function t(k){return (I18N[window.LANG]||I18N.de)[k]||k;}
function wq(r){var k=r>=-60?'qExc':r>=-70?'qGood':r>=-80?'qFair':'qWeak';return t(k);}
function pad4(n){return ('000'+n).slice(-4);}
function ftext(n){var e=FAULTS[n];return e?e[window.LANG=='en'?1:0]:(n?'F'+pad4(n):'');}
function wtext(n){var e=WARNS[n];return e?e[window.LANG=='en'?1:0]:(n?'A'+pad4(n):'');}
function applyLang(l){window.LANG=(l=='en'?'en':'de');localStorage.lang=window.LANG;document.documentElement.lang=window.LANG;document.querySelectorAll('[data-i18n]').forEach(function(e){e.textContent=t(e.dataset.i18n);});}

// --- Aufzug-Bedienung + Fahrparameter -------------------------------
async function dcmd(c){try{await fetch('/api/drive?cmd='+c);}catch(e){}poll();}
async function setres(){
 const v=Math.round(parseFloat(document.getElementById('res').value)*1000);
 if(!isFinite(v))return;
 await fetch('/api/drive?cmd=reserve&ms='+v);poll();}
let DCFG=null;
async function dload(){
 try{
  const r=await(await fetch('/api/drivecfg')).json();DCFG=r;
  const box=document.getElementById('dcfg');box.innerHTML='';
  r.params.forEach(function(p){
   const row=document.createElement('div');row.className='prow';
   const lbl=document.createElement('span');lbl.className='lbl';
   lbl.textContent=p.name+' ('+p.unit+')';lbl.title='P'+p.pnu;
   const ctl=document.createElement('span');ctl.className='ctl';
   const inp=document.createElement('input');
   inp.type='number';inp.step=p.step;inp.min=p.min;inp.max=p.max;
   inp.id='dp_'+p.key;
   inp.value=(p.value==null?'':Math.round(p.value*1000)/1000);
   const btn=document.createElement('button');
   btn.className='grey';btn.textContent=t('set');
   btn.onclick=function(){dset(p.key);};
   ctl.appendChild(inp);ctl.appendChild(btn);
   row.appendChild(lbl);row.appendChild(ctl);box.appendChild(row);
  });
 }catch(e){}}
async function dset(key){
 const el=document.getElementById('dp_'+key);
 const msg=document.getElementById('dcmsg');
 try{
  const r=await(await fetch('/api/drivecfg',{method:'POST',
   headers:{'Content-Type':'application/json'},
   body:JSON.stringify({key:key,value:parseFloat(el.value)})})).json();
  if(r.ok){if(r.value!=null)el.value=Math.round(r.value*1000)/1000;
           msg.textContent='OK (RAM)';msg.className='';}
  else{msg.textContent=r.err||'Fehler';msg.className='err';}
 }catch(e){msg.textContent='Fehler';msg.className='err';}}
async function dsave(){
 const msg=document.getElementById('dcmsg');
 try{
  const r=await(await fetch('/api/drivecfg',{method:'POST',
   headers:{'Content-Type':'application/json'},body:JSON.stringify({save:true})})).json();
  msg.textContent=r.ok?t('saved'):'Fehler';msg.className=r.ok?'':'err';
 }catch(e){msg.textContent='Fehler';msg.className='err';}}
async function gogo(){
 const v=document.getElementById('gsl').value;
 const m=document.getElementById('gmsg');
 try{
  const r=await fetch('/api/drive?cmd=goto&pct='+v);
  if(r.ok){m.textContent='';m.className='';}
  else{const j=await r.json();m.textContent=j.err||'abgelehnt';m.className='err';}
 }catch(e){m.textContent='Fehler';m.className='err';}
 poll();}
async function poll(){try{
 const s=await(await fetch('/api/status')).json();
 const st=document.getElementById('state');st.textContent=s.state;st.className='st '+s.state;
 document.getElementById('hz').textContent=s.actual_hz.toFixed(1);
 document.getElementById('zsw').textContent='0x'+s.zsw.toString(16).padStart(4,'0');
 document.getElementById('cur').textContent=(s.current_a||0).toFixed(2);
 document.getElementById('dc').textContent=Math.round(s.dclink_v||0);
 document.getElementById('uo').textContent=Math.round(s.outvolt_v||0);
 document.getElementById('fault').textContent=s.fault?(t('fault')+': '+ftext(s.fault_num)):'';
 document.getElementById('warntxt').textContent=s.alarm?(t('warn')+': '+wtext(s.warn_num)):'';
 document.getElementById('alarm').textContent='';
 document.getElementById('comm').textContent=s.comm_ok?'':t('noreply');
 document.getElementById('comm').className=s.comm_ok?'':'err';
 document.getElementById('rssi').textContent=(s.rssi||0);document.getElementById('rssiq').textContent=s.rssi?('('+wq(s.rssi)+')'):'';
 document.getElementById('mstate').textContent=s.mains?t('mon'):t('moff');
 document.getElementById('mhint').textContent=s.has_contactor?'':t('nc');
 if(s.travel){const tr=s.travel;
  document.getElementById('tstate').textContent=
   tr.active?(tr.dir=='up'?t('updir'):tr.dir=='down'?t('downdir'):t('fahrt'))+' \u00b7 '+(tr.elapsed_ms/1000).toFixed(1)+' s':t('idle');
  document.getElementById('tcreep').textContent=
   tr.creep?(t('yes')+(tr.creep_auto?' (auto)':'')):t('no');
  const ends=[];if(tr.end_oben)ends.push(t('oben'));if(tr.end_unten)ends.push(t('unten'));
  document.getElementById('tend').textContent=ends.length?ends.join(', '):t('free');
  const ac=document.getElementById('autoc');
  if(document.activeElement!==ac)ac.checked=!!tr.cfg_enabled;
  const rs=document.getElementById('res');
  if(document.activeElement!==rs)rs.value=(tr.cfg_reserve_ms/1000);
  document.getElementById('tup').textContent=(tr.cfg_up_ms/1000).toFixed(1);
  document.getElementById('tdown').textContent=(tr.cfg_down_ms/1000).toFixed(1);
  const ge=document.getElementById('gen');
  if(document.activeElement!==ge)ge.checked=!!tr.cfg_goto;
  document.getElementById('pospct').textContent=
   tr.pos_known?(tr.pos_pct.toFixed(1)+' %'):'\u2013';
  document.getElementById('posunk').textContent=tr.pos_known?'':t('unbekannt');
  if(tr.goto_active)document.getElementById('gmsg').textContent=
   t('fahrtzu')+' '+tr.goto_target.toFixed(0)+' %';
  else if(tr.goto_err)document.getElementById('gmsg').textContent=tr.goto_err;
  document.getElementById('swinfo').textContent=
   'Umschaltpunkt '+(tr.switch_up_ms/1000).toFixed(1)+' / '+(tr.switch_down_ms/1000).toFixed(1)+' s';
 }
 document.getElementById('stats').textContent=
  `TX ${s.uss.tx} · OK ${s.uss.ok} · Timeout ${s.uss.timeout} · BCC ${s.uss.bcc} · IP ${s.ip}`;
}catch(e){}}
document.getElementById('lang').onclick=function(){applyLang(window.LANG=='de'?'en':'de');};
fetch('/api/config').then(function(r){return r.json();}).then(function(c){applyLang(localStorage.lang||c.language||'de');}).catch(function(){applyLang(localStorage.lang||'de');});
setInterval(poll,1000);poll();dload();
</script></body></html>)HTML";

static const char SETTINGS_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="de"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MM440 Einstellungen</title>
<style>
 body{font-family:system-ui,sans-serif;background:#111;color:#eee;margin:0;padding:1rem;max-width:640px;margin-inline:auto}
 h1{font-size:1.2rem} .card{background:#1c1c1e;border-radius:10px;padding:1rem;margin-bottom:1rem}
 label{display:block;font-size:.9rem;color:#aaa;margin:.5rem 0 .2rem}
 input,select{background:#2a2a2c;color:#eee;border:1px solid #444;border-radius:6px;padding:.5rem;width:100%;box-sizing:border-box}
 button{background:#2d6cdf;color:#fff;border:0;border-radius:8px;padding:.6rem 1rem;font-size:1rem;cursor:pointer;margin-top:1rem}
 button.red{background:#c0392b} a{color:#2d6cdf} .msg{margin-top:.6rem}
</style></head><body>
<h1 data-i18n="title">MM440 Einstellungen</h1><a href="/" data-i18n="back">&larr; zur&uuml;ck</a> <a id="lang" style="float:right;color:#888;cursor:pointer">DE | EN</a>
<div class="card"><b data-i18n="device">Ger&auml;t</b>
 <label data-i18n="name">Name (HA-Anzeigename)</label><input id="deviceName">
 <label data-i18n="langlabel">Sprache / Language</label><select id="language"><option value="de">Deutsch</option><option value="en">English</option></select></div>
<div class="card"><b data-i18n="wlan">WLAN</b>
 <label>SSID</label><input id="wifiSsid">
 <label><span data-i18n="pass">Passwort</span> <span id="wifiPassHint" style="color:#888"></span></label>
 <input id="wifiPass" type="password" data-i18n-ph="unchanged" placeholder="leer = unver&auml;ndert"></div>
<div class="card"><b data-i18n="mqtt">MQTT</b> <span data-i18n="mqtthint">(Host leer = deaktiviert)</span>
 <label>Host</label><input id="mqttHost">
 <label>Port</label><input id="mqttPort" type="number">
 <label data-i18n="user">Benutzer</label><input id="mqttUser">
 <label><span data-i18n="pass">Passwort</span> <span id="mqttPassHint" style="color:#888"></span></label>
 <input id="mqttPass" type="password" data-i18n-ph="unchanged" placeholder="leer = unver&auml;ndert"></div>
<div class="card"><b data-i18n="uss">USS / Antrieb</b>
 <label>Baud</label><select id="ussBaud">
  <option>9600</option><option>19200</option><option>38400</option>
  <option>57600</option><option>115200</option></select>
 <label data-i18n="addr">USS-Adresse (0-31)</label><input id="ussSlaveAddr" type="number">
 <label data-i18n="reffreq">Bezugsfrequenz P2000 (Hz)</label><input id="refFreqHz" type="number" step="0.1">
 <label data-i18n="spmin">Sollwert min (Hz)</label><input id="setpointMinHz" type="number" step="0.1">
 <label data-i18n="spmax">Sollwert max (Hz)</label><input id="setpointMaxHz" type="number" step="0.1">
 <label style="display:flex;align-items:center;gap:.5rem;margin-top:.8rem">
  <input id="hasContactor" type="checkbox" style="width:auto">
  <span data-i18n="contactor">Netzsch&uuml;tz verbaut</span></label>
 <div style="font-size:.8rem;color:#888" data-i18n="contactorhint">Erst aktivieren, wenn das Sch&uuml;tz wirklich verbaut ist. Danach bedeutet &bdquo;Netz aus&ldquo; auch wirklich spannungsfrei &ndash; und es wird nicht mehr gepollt.</div></div>
<div class="card">
 <b data-i18n="param">Parameter (direkt, mit P-Nummer)</b>
 <div style="font-size:.8rem;color:#888;margin-bottom:.4rem" data-i18n="paramhint">Rohzugriff auf beliebige Umrichter-Parameter. Die gebr&auml;uchlichen Fahrparameter stehen mit Klarnamen auf der Startseite.</div>
 <div class="row">
  <span>P<input type="number" id="pnu" value="2010" min="0" max="3999">
   <span data-i18n="idx">Idx</span> <input type="number" id="idx" value="0" min="0" max="255" style="width:4rem"></span>
  <button class="grey" data-i18n="read" onclick="pread()">Lesen</button></div>
 <div class="row">
  <span><span data-i18n="wert">Wert</span> <input type="text" id="pval" value="0">
   <select id="ptype" style="background:#2a2a2c;color:#eee;border:1px solid #444;border-radius:6px;padding:.4rem">
    <option value="int" data-i18n="int">Ganzzahl</option><option value="float">Float</option></select></span>
  <span><button data-i18n="write" onclick="pwrite()">Schreiben</button>
        <button class="grey" onclick="cmd({cmd:'save'})" title="P0971=1">EEPROM</button></span></div>
 <div id="pres" class="row"></div>
</div>

<button data-i18n="save" onclick="save()">Speichern &amp; Neustart</button>
<button class="red" data-i18n="freset" onclick="freset()" style="float:right">Werkseinstellungen</button>
<div id="msg" class="msg"></div>
<script>
const F=['deviceName','wifiSsid','mqttHost','mqttPort','mqttUser','ussBaud','ussSlaveAddr','refFreqHz','setpointMinHz','setpointMaxHz','language'];
window.LANG='de';
const I18N={de:{title:"MM440 Einstellungen",back:"← zurück",device:"Gerät",name:"Name (HA-Anzeigename)",langlabel:"Sprache / Language",wlan:"WLAN",pass:"Passwort",unchanged:"leer = unverändert",set:"(gesetzt)",mqtt:"MQTT",mqtthint:"(Host leer = deaktiviert)",user:"Benutzer",uss:"USS / Antrieb",addr:"USS-Adresse (0-31)",reffreq:"Bezugsfrequenz P2000 (Hz)",spmin:"Sollwert min (Hz)",spmax:"Sollwert max (Hz)",save:"Speichern & Neustart",freset:"Werkseinstellungen",savedok:"Gespeichert. Neustart läuft …",saveerr:"Fehler",fconfirm:"Wirklich auf Werkseinstellungen zurücksetzen?",fmsg:"Zurückgesetzt. Neustart (AP-Modus) …",param:"Parameter (direkt, mit P-Nummer)",paramhint:"Rohzugriff auf beliebige Umrichter-Parameter. Die gebräuchlichen Fahrparameter stehen mit Klarnamen auf der Startseite.",contactor:"Netzsch\u00fctz verbaut",contactorhint:"Erst aktivieren, wenn das Sch\u00fctz wirklich verbaut ist. Danach bedeutet \u201eNetz aus\u201c auch wirklich spannungsfrei \u2013 und es wird nicht mehr gepollt.",idx:"Idx",read:"Lesen",wert:"Wert",int:"Ganzzahl",write:"Schreiben"},en:{title:"MM440 Settings",back:"← back",device:"Device",name:"Name (HA display name)",langlabel:"Language / Sprache",wlan:"Wi-Fi",pass:"Password",unchanged:"empty = unchanged",set:"(set)",mqtt:"MQTT",mqtthint:"(host empty = disabled)",user:"User",uss:"USS / Drive",addr:"USS address (0-31)",reffreq:"Reference frequency P2000 (Hz)",spmin:"Setpoint min (Hz)",spmax:"Setpoint max (Hz)",save:"Save & restart",freset:"Factory reset",savedok:"Saved. Restarting …",saveerr:"Error",fconfirm:"Really reset to factory defaults?",fmsg:"Reset. Restarting (AP mode) …",param:"Parameters (direct, by P number)",paramhint:"Raw access to any inverter parameter. The common drive parameters are on the start page with plain names.",contactor:"Mains contactor fitted",contactorhint:"Only enable once the contactor is actually installed. After that \u201emains off\u201c really means de-energised \u2013 and polling stops.",idx:"Idx",read:"Read",wert:"Value",int:"Integer",write:"Write"}};
function t(k){return (I18N[window.LANG]||I18N.de)[k]||k;}
function applyLang(l){window.LANG=(l=='en'?'en':'de');localStorage.lang=window.LANG;document.documentElement.lang=window.LANG;document.querySelectorAll('[data-i18n]').forEach(function(e){e.textContent=t(e.dataset.i18n);});document.querySelectorAll('[data-i18n-ph]').forEach(function(e){e.placeholder=t(e.dataset.i18nPh);});}

// Rohbits <-> Float (IEEE754, 32 Bit) — MM4-Float-Parameter sind immer Doppelwort
function bitsToFloat(u){const b=new ArrayBuffer(4),v=new DataView(b);v.setUint32(0,u>>>0);return v.getFloat32(0);}
function floatToBits(f){const b=new ArrayBuffer(4),v=new DataView(b);v.setFloat32(0,f);return v.getUint32(0);}
function pIsFloat(){return document.getElementById('ptype').value=='float';}
async function pread(){
 const p=document.getElementById('pnu').value,i=document.getElementById('idx').value;
 const r=await(await fetch(`/api/param?pnu=${p}&idx=${i}`)).json();
 if(r.ok){
  const val=pIsFloat()?bitsToFloat(r.value):r.value;
  document.getElementById('pres').textContent=`P${p}[${i}] = ${val}`;
  document.getElementById('pval').value=val;
 }else document.getElementById('pres').textContent=`Fehler 0x${(r.err||0).toString(16)}`;}
async function pwrite(){
 const raw=document.getElementById('pval').value;
 let val,dw;
 if(pIsFloat()){val=floatToBits(parseFloat(raw))>>>0;dw=true;}
 else{const v=Math.trunc(+raw);val=v>>>0;dw=v>0xFFFF;}   // negatives Wort: Zweierkomplement via >>>0
 const b={pnu:+document.getElementById('pnu').value,idx:+document.getElementById('idx').value,value:val,dw:dw};
 const r=await(await fetch('/api/param',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b)})).json();
 document.getElementById('pres').textContent=r.ok?'Geschrieben (RAM). Für Persistenz: EEPROM.':`Fehler 0x${(r.err||0).toString(16)}`;}

async function load(){const c=await(await fetch('/api/config')).json();
 window.LANG=localStorage.lang||c.language||'de';
 for(const k of F){const e=document.getElementById(k);if(e)e.value=c[k];}
 document.getElementById('hasContactor').checked=!!c.hasContactor;
 document.getElementById('wifiPassHint').textContent=c.wifiPassSet?t('set'):'';
 document.getElementById('mqttPassHint').textContent=c.mqttPassSet?t('set'):'';
 applyLang(window.LANG);}
async function save(){const b={};
 for(const k of F){const e=document.getElementById(k);if(e)b[k]=e.value;}
 b.mqttPort=+b.mqttPort;b.ussBaud=+b.ussBaud;b.ussSlaveAddr=+b.ussSlaveAddr;
 b.refFreqHz=+b.refFreqHz;b.setpointMinHz=+b.setpointMinHz;b.setpointMaxHz=+b.setpointMaxHz;
 b.hasContactor=document.getElementById('hasContactor').checked?1:0;
 const wp=document.getElementById('wifiPass').value;if(wp)b.wifiPass=wp;
 const mp=document.getElementById('mqttPass').value;if(mp)b.mqttPass=mp;
 const r=await fetch('/api/config',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b)});
 const j=await r.json();
 document.getElementById('msg').textContent=j.ok?t('savedok'):(t('saveerr')+': '+(j.err||r.status));}
async function freset(){if(!confirm(t('fconfirm')))return;
 await fetch('/api/factoryreset',{method:'POST'});
 document.getElementById('msg').textContent=t('fmsg');}
document.getElementById('lang').onclick=function(){applyLang(window.LANG=='de'?'en':'de');};
load();
</script></body></html>)HTML";

// ------------------------------------------------------------
// Handler
// ------------------------------------------------------------
static void handleStatus() {
  JsonDocument d;
  d["state"] = driveStateName(drv->state());
  d["mains"] = drv->mainsRelay();
  d["has_contactor"] = (bool)configGet().hasContactor;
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
  d["fault_num"] = drv->faultNum();
  d["warn_num"]  = drv->warnNum();
  bool en = strcmp(configGet().language, "en") == 0;
  d["fault_text"] = drv->fault() ? faultLabel(drv->faultNum(), en) : String("");
  d["warn_text"]  = drv->alarm() ? warnLabel(drv->warnNum(), en)  : String("");
  d["rssi"] = (int)WiFi.RSSI();
  d["ip"] = wifiIp();
  // --- Schleichgang-Automatik + Fahrterkennung ---
  JsonObject t = d["travel"].to<JsonObject>();
  const char* dirName = "idle";
  switch (drv->travelDir()) {
    case DriveControl::Dir::UP:   dirName = "up";   break;
    case DriveControl::Dir::DOWN: dirName = "down"; break;
    default: break;
  }
  const Config& cc = configGet();
  t["active"]      = drv->traveling();
  t["dir"]         = dirName;
  t["elapsed_ms"]  = drv->travelMs();
  t["creep"]       = drv->creep();
  t["creep_auto"]  = drv->creepAuto();
  t["end_oben"]    = drv->endOben();
  t["end_unten"]   = drv->endUnten();
  t["din"]         = drv->din();
  t["calibrated"]  = drv->calibrated();
  t["last_ms"]     = drv->lastTravelMs();
  t["cfg_enabled"] = (bool)cc.creepEnabled;
  t["cfg_reserve_ms"] = cc.creepReserveMs;
  t["pos_known"]   = drv->posKnown();
  t["pos_pct"]     = drv->posPct();
  t["goto_active"] = drv->gotoActive();
  t["goto_target"] = drv->gotoTarget();
  t["goto_err"]    = drv->gotoError();
  t["cfg_goto"]    = (bool)cc.gotoEnabled;
  t["cfg_up_ms"]   = cc.travelMsUp;
  t["cfg_down_ms"] = cc.travelMsDown;
  // Umschaltpunkt, wie ihn die Automatik gerade verwenden wuerde
  t["switch_up_ms"]   = cc.travelMsUp   > cc.creepReserveMs ? cc.travelMsUp   - cc.creepReserveMs : 0;
  t["switch_down_ms"] = cc.travelMsDown > cc.creepReserveMs ? cc.travelMsDown - cc.creepReserveMs : 0;

  JsonObject u = d["uss"].to<JsonObject>();
  u["tx"] = drv->ussStats().txCount;
  u["ok"] = drv->ussStats().rxOk;
  u["timeout"] = drv->ussStats().timeouts;
  u["bcc"] = drv->ussStats().bccErrors;
  String out; serializeJson(d, out);
  server.send(200, "application/json", out);
}

static void handleCmd() {
  JsonDocument d;
  if (deserializeJson(d, server.arg("plain"))) {
    server.send(400, "application/json", "{\"ok\":false}"); return;
  }
  const char* cmd = d["cmd"] | "";
  bool ok = true;
  if      (!strcmp(cmd, "mains"))    { d["on"].as<bool>() ? drv->mainsOn() : drv->mainsOff(); }
  else if (!strcmp(cmd, "run"))      { drv->run(d["on"].as<bool>()); }
  else if (!strcmp(cmd, "setpoint")) { drv->setSetpointHz(d["hz"].as<float>()); }
  else if (!strcmp(cmd, "reverse"))  { drv->reverse(d["on"].as<bool>()); }
  else if (!strcmp(cmd, "ack"))      { drv->ackFault(); }
  else if (!strcmp(cmd, "save"))     { uint16_t e; ok = drv->saveToEeprom(e); }
  else ok = false;
  server.send(ok ? 200 : 400, "application/json",
              ok ? "{\"ok\":true}" : "{\"ok\":false}");
}

static void handleParamGet() {
  uint16_t pnu = server.arg("pnu").toInt();
  uint8_t  idx = server.arg("idx").toInt();
  uint32_t val; uint16_t err;
  JsonDocument d;
  if (drv->readParam(pnu, idx, val, err)) { d["ok"] = true; d["value"] = val; }
  else { d["ok"] = false; d["err"] = err; }
  String out; serializeJson(d, out);
  server.send(200, "application/json", out);
}

static void handleParamPost() {
  JsonDocument d;
  if (deserializeJson(d, server.arg("plain"))) {
    server.send(400, "application/json", "{\"ok\":false}"); return;
  }
  uint32_t err32; uint16_t err;
  bool ok = drv->writeParam(d["pnu"].as<uint16_t>(), d["idx"].as<uint8_t>(),
                            d["value"].as<uint32_t>(), d["dw"].as<bool>(), err);
  (void)err32;
  JsonDocument r; r["ok"] = ok; if (!ok) r["err"] = err;
  String out; serializeJson(r, out);
  server.send(200, "application/json", out);
}

// ---------------------------------------------------------------
//  /api/stwtest?bit=N  -- r2036-Feasibility (Plan-Schritt 1)
//
//  Setzt ein freies STW-Bit, liest r2036 gegen und meldet, welches
//  Bit dort ankommt. Das Testbit wird immer wieder zurueckgenommen,
//  auch im Fehlerfall.
//
//  Bit 12 und 15: im MM440-STW1 unbelegt, kein Motorstart moeglich
//    (P0700=2 -> STW keine Befehlsquelle, ON_OFF1 aus, HSW = 0).
//  Bit 13/14 (Motorpoti hoch/runter): vermutlich wirkungslos, weil
//    P1000=3 (Festfrequenz) den MOP nicht als Sollwertquelle nutzt --
//    aber UNGEPRUEFT. Falls die Bits doch durchgreifen, kann der
//    Aufzug FAHREN. Deshalb nur mit "&confirm=motion" und nur mit
//    Bediener vor Ort, aufgebockt.
//  Bit 8/9 (JOG): bewusst gesperrt, hoechstes Risiko und nicht noetig.
// ---------------------------------------------------------------
static void handleStwTest() {
  int bit = server.hasArg("bit") ? server.arg("bit").toInt() : 12;
  bool risky = (bit == 13 || bit == 14);
  if (bit != 12 && bit != 15 && !risky) {
    server.send(400, "application/json",
                "{\"ok\":false,\"err\":\"nur Bit 12/15 (frei) oder 13/14 (MOP, mit confirm); 8/9=JOG gesperrt\"}");
    return;
  }
  if (risky && server.arg("confirm") != "motion") {
    server.send(400, "application/json",
                "{\"ok\":false,\"err\":\"Bit 13/14 kann den Aufzug bewegen - nur aufgebockt und mit &confirm=motion\"}");
    return;
  }

  uint32_t before = 0, after = 0;
  uint16_t errB = 0, errA = 0;

  drv->setTestBits(0);
  drv->pokeExchange();
  bool okB = drv->readParam(PNU::R_CTRLWORD_COM, 0, before, errB);

  drv->setTestBits((uint16_t)(1u << bit));
  uint16_t stwSent = drv->stw();
  // Mehrere Zyklen: die PKW-Antwort kann noch den Stand vor dem Setzen zeigen.
  for (int i = 0; i < 3; i++) drv->pokeExchange();
  bool okA = drv->readParam(PNU::R_CTRLWORD_COM, 0, after, errA);

  drv->setTestBits(0);                 // immer zuruecknehmen
  drv->pokeExchange();

  JsonDocument d;
  d["ok"]          = okB && okA;
  d["bit"]         = bit;
  d["stwSent"]     = stwSent;
  d["r2036Before"] = before;
  d["r2036After"]  = after;
  d["diffMask"]    = before ^ after;
  if (!okB) d["errBefore"] = errB;
  if (!okA) d["errAfter"]  = errA;
  String out; serializeJson(d, out);
  server.send(200, "application/json", out);
}

// ---------------------------------------------------------------
//  /api/drive?cmd=up|down|stop|creep_on|creep_off
//
//  Soft-Taster ueber das USS-Steuerwort (Plan-Schritt 2).
//  Bit 12 = Auf, 15 = Ab, 13 = Stopp, 14 = Schleichgang.
//
//  up/down/stop sind IMPULSE -- die Selbsthaltung (RS-FF) im
//  Umrichter haelt den Zustand, das Bit wird sofort zurueckgenommen.
//  Stopp bekommt mehr Zyklen, damit ein verlorenes Telegramm
//  (USS-Fehlerquote ~0,16 % durch Motor-EMV) ihn nicht verschluckt.
//
//  Der Stop-TASTER wirkt unabhaengig davon weiter -- er ist der
//  Sicherheitsweg, dieser Endpunkt ist nur Komfort.
// ---------------------------------------------------------------
static void handleDriveCmd() {
  String cmd = server.arg("cmd");
  JsonDocument d;
  bool ok = true;

  if      (cmd == "up")   drv->liftUp();
  else if (cmd == "down") drv->liftDown();
  else if (cmd == "stop") { drv->gotoAbort(); }   // stoppt und bricht Zielfahrt ab
  else if (cmd == "creep_on")  { drv->setCreep(true);  drv->pokeExchange(); }
  else if (cmd == "creep_off") { drv->setCreep(false); drv->pokeExchange(); }
  // --- Positionsfahrt ---
  else if (cmd == "goto") {
    float pct = server.arg("pct").toFloat();
    if (!drv->gotoPct(pct)) {
      JsonDocument r; r["ok"] = false; r["err"] = drv->gotoError();
      String o; serializeJson(r, o);
      server.send(409, "application/json", o);
      return;
    }
  }
  // Automatik zur Laufzeit schalten / Reserve setzen (persistent im NVS)
  else if (cmd == "goto_on" || cmd == "goto_off") {
    Config& c = configGet();
    c.gotoEnabled = (cmd == "goto_on") ? 1 : 0;
    if (!c.gotoEnabled) drv->gotoAbort();
    configSave(c);
  }
  else if (cmd == "auto_on" || cmd == "auto_off") {
    Config& c = configGet();
    c.creepEnabled = (cmd == "auto_on") ? 1 : 0;
    configSave(c);
  }
  // Fahrzeit-Annahme von Hand setzen (z. B. als Startwert vor der Kalibrierung)
  else if (cmd == "settravel") {
    long up = server.hasArg("up")   ? server.arg("up").toInt()   : 0;
    long dn = server.hasArg("down") ? server.arg("down").toInt() : 0;
    if ((up && (up < 2000 || up > 600000)) || (dn && (dn < 2000 || dn > 600000))) {
      server.send(400, "application/json",
                  "{\"ok\":false,\"err\":\"up/down 2000..600000 ms\"}");
      return;
    }
    Config& c = configGet();
    if (up) c.travelMsUp   = (uint32_t)up;
    if (dn) c.travelMsDown = (uint32_t)dn;
    configSave(c);
  }
  else if (cmd == "reserve") {
    long ms = server.arg("ms").toInt();
    if (ms < 500 || ms > 30000) {
      server.send(400, "application/json",
                  "{\"ok\":false,\"err\":\"ms 500..30000\"}");
      return;
    }
    Config& c = configGet();
    c.creepReserveMs = (uint16_t)ms;
    configSave(c);
  }
  else ok = false;

  if (!ok) {
    server.send(400, "application/json",
                "{\"ok\":false,\"err\":\"cmd: up|down|stop|creep_on|creep_off\"}");
    return;
  }
  // Rueckmeldung aus dem Antrieb, damit der Effekt sofort sichtbar ist
  uint32_t v; uint16_t e;
  d["ok"]      = true;
  d["cmd"]     = cmd;
  d["zsw"]     = drv->zsw();
  d["running"] = drv->running();
  if (drv->readParam(2841, 0, v, e)) d["q_auf"]  = v;   // RS-FF1
  if (drv->readParam(2844, 0, v, e)) d["q_ab"]   = v;   // RS-FF2
  if (drv->readParam(2821, 0, v, e)) d["ein"]    = v;   // OR3
  String out; serializeJson(d, out);
  server.send(200, "application/json", out);
}

// ---------------------------------------------------------------
//  /api/drivecfg  -- Fahrparameter unter Klarnamen (ohne P-Nummern)
//
//  GET  -> alle Werte + Metadaten (Name, Einheit, Grenzen)
//  POST {"key":"ramp_down","value":1.5}   -> schreiben (RAM)
//  POST {"save":true}                     -> P0971: RAM -> EEPROM
//
//  Schreiben NUR bei stehendem Antrieb: diese Parameter wirken sofort,
//  eine Aenderung waehrend der Fahrt beschleunigt/bremst im Betrieb.
// ---------------------------------------------------------------
static float bitsToF(uint32_t b) { float f; memcpy(&f, &b, 4); return f; }
static uint32_t fToBits(float f) { uint32_t b; memcpy(&b, &f, 4); return b; }

static void handleDriveCfgGet() {
  bool en = strcmp(configGet().language, "en") == 0;
  JsonDocument d;
  JsonArray arr = d["params"].to<JsonArray>();
  for (uint8_t i = 0; i < DRIVE_PARAM_COUNT; i++) {
    const DriveParam& p = DRIVE_PARAMS[i];
    JsonObject o = arr.add<JsonObject>();
    o["key"]  = p.key;
    o["name"] = en ? p.nameEn : p.nameDe;
    o["unit"] = p.unit;
    o["pnu"]  = p.pnu;
    o["min"]  = p.minV; o["max"] = p.maxV; o["step"] = p.step;
    uint32_t raw; uint16_t err;
    if (drv->readParam(p.pnu, 0, raw, err)) o["value"] = bitsToF(raw);
    else { o["value"] = nullptr; o["err"] = err; }
  }
  d["running"] = drv->running();   // UI sperrt das Schreiben waehrend der Fahrt
  String out; serializeJson(d, out);
  server.send(200, "application/json", out);
}

static void handleDriveCfgPost() {
  JsonDocument d;
  if (deserializeJson(d, server.arg("plain"))) {
    server.send(400, "application/json", "{\"ok\":false,\"err\":\"JSON\"}"); return;
  }
  uint16_t err = 0;

  if (d["save"].is<bool>() && d["save"].as<bool>()) {
    bool ok = drv->saveToEeprom(err);
    JsonDocument r; r["ok"] = ok; if (!ok) r["err"] = err;
    String out; serializeJson(r, out);
    server.send(200, "application/json", out);
    return;
  }

  const char* key = d["key"] | "";
  const DriveParam* p = driveParamByKey(key);
  if (!p) { server.send(400, "application/json",
                        "{\"ok\":false,\"err\":\"unbekannter key\"}"); return; }

  if (drv->running() || drv->traveling()) {
    server.send(409, "application/json",
                "{\"ok\":false,\"err\":\"Antrieb laeuft - Fahrparameter nur im Stillstand\"}");
    return;
  }

  float v = d["value"] | NAN;
  if (isnan(v) || v < p->minV || v > p->maxV) {
    JsonDocument r; r["ok"] = false;
    r["err"] = String("Wert ausserhalb ") + p->minV + ".." + p->maxV;
    String out; serializeJson(r, out);
    server.send(400, "application/json", out);
    return;
  }

  bool ok = drv->writeParam(p->pnu, 0, fToBits(v), true, err);
  // Read-back: der MM440 rundet intern, der UI-Wert soll das zeigen
  uint32_t raw; float back = NAN;
  if (ok && drv->readParam(p->pnu, 0, raw, err)) back = bitsToF(raw);
  JsonDocument r;
  r["ok"] = ok; r["key"] = p->key;
  if (!isnan(back)) r["value"] = back;
  if (!ok) r["err"] = err;
  String out; serializeJson(r, out);
  server.send(200, "application/json", out);
}

static void handleConfigGet() {
  const Config& c = configGet();
  JsonDocument d;
  d["deviceName"]   = c.deviceName;
  d["wifiSsid"]     = c.wifiSsid;
  d["wifiPassSet"]  = strlen(c.wifiPass) > 0;
  d["mqttHost"]     = c.mqttHost;
  d["mqttPort"]     = c.mqttPort;
  d["mqttUser"]     = c.mqttUser;
  d["mqttPassSet"]  = strlen(c.mqttPass) > 0;
  d["ussBaud"]      = c.ussBaud;
  d["ussSlaveAddr"] = c.ussSlaveAddr;
  d["refFreqHz"]    = c.refFreqHz;
  d["setpointMinHz"]= c.setpointMinHz;
  d["setpointMaxHz"]= c.setpointMaxHz;
  d["language"]     = c.language;
  d["hasContactor"] = c.hasContactor;
  d["hostname"]     = configHostname();
  d["mqttBase"]     = configMqttBase();
  String out; serializeJson(d, out);
  server.send(200, "application/json", out);
}

static void handleConfigPost() {
  JsonDocument d;
  if (deserializeJson(d, server.arg("plain"))) {
    server.send(400, "application/json", "{\"ok\":false,\"err\":\"JSON\"}"); return;
  }
  Config c = configGet();          // Basis: aktuelle Werte (für write-only Passwörter)

  auto setStr = [](char* dst, size_t n, JsonVariant v) {
    if (!v.isNull()) { strncpy(dst, v.as<const char*>(), n - 1); dst[n - 1] = '\0'; }
  };
  setStr(c.deviceName, sizeof(c.deviceName), d["deviceName"]);
  setStr(c.wifiSsid,   sizeof(c.wifiSsid),   d["wifiSsid"]);
  setStr(c.mqttHost,   sizeof(c.mqttHost),   d["mqttHost"]);
  setStr(c.mqttUser,   sizeof(c.mqttUser),   d["mqttUser"]);
  // Passwörter write-only: nur übernehmen wenn nicht-leer gesendet
  if (!d["wifiPass"].isNull() && strlen(d["wifiPass"]) > 0)
    setStr(c.wifiPass, sizeof(c.wifiPass), d["wifiPass"]);
  if (!d["mqttPass"].isNull() && strlen(d["mqttPass"]) > 0)
    setStr(c.mqttPass, sizeof(c.mqttPass), d["mqttPass"]);
  if (!d["mqttPort"].isNull())      c.mqttPort      = d["mqttPort"].as<uint16_t>();
  if (!d["ussBaud"].isNull())       c.ussBaud       = d["ussBaud"].as<uint32_t>();
  if (!d["ussSlaveAddr"].isNull())  c.ussSlaveAddr  = d["ussSlaveAddr"].as<uint8_t>();
  if (!d["refFreqHz"].isNull())     c.refFreqHz     = d["refFreqHz"].as<float>();
  if (!d["setpointMinHz"].isNull()) c.setpointMinHz = d["setpointMinHz"].as<float>();
  if (!d["setpointMaxHz"].isNull()) c.setpointMaxHz = d["setpointMaxHz"].as<float>();
  if (!d["hasContactor"].isNull()) c.hasContactor = d["hasContactor"].as<int>() ? 1 : 0;
  if (!d["language"].isNull()) {
    const char* l = d["language"].as<const char*>();
    strncpy(c.language, (l && strcmp(l, "en") == 0) ? "en" : "de", sizeof(c.language) - 1);
    c.language[sizeof(c.language) - 1] = '\0';
  }

  // Validierung
  const char* err = nullptr;
  if (strlen(c.deviceName) == 0) err = "Name leer";
  else if (strlen(c.mqttHost) > 0 && c.mqttPort < 1) err = "Port ungueltig";
  else if (!(c.ussBaud == 9600 || c.ussBaud == 19200 || c.ussBaud == 38400 ||
             c.ussBaud == 57600 || c.ussBaud == 115200)) err = "Baud ungueltig";
  else if (c.ussSlaveAddr > 31) err = "Adresse 0-31";
  else if (!(c.refFreqHz > 0 && c.refFreqHz <= 650)) err = "Bezugsfreq ungueltig";
  else if (!(c.setpointMinHz >= 0 && c.setpointMaxHz > c.setpointMinHz &&
             c.setpointMaxHz <= 650)) err = "Sollwertgrenzen ungueltig";
  if (err) {
    JsonDocument r; r["ok"] = false; r["err"] = err;
    String out; serializeJson(r, out);
    server.send(400, "application/json", out); return;
  }
  if (!configSave(c)) {
    server.send(500, "application/json", "{\"ok\":false,\"err\":\"NVS\"}"); return;
  }
  server.send(200, "application/json", "{\"ok\":true}");
  rebootAt = millis() + 500;       // nach dem Senden neu starten
}

static void handleFactoryReset() {
  configFactoryReset();
  server.send(200, "application/json", "{\"ok\":true}");
  rebootAt = millis() + 500;
}

// ------------------------------------------------------------
void webBegin(DriveControl& drive, const Config& c) {
  drv = &drive;

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(configHostname().c_str());
  if (strlen(c.wifiSsid) > 0 && strcmp(c.wifiSsid, "CHANGE_ME") != 0) {
    WiFi.begin(c.wifiSsid, c.wifiPass);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED &&
           millis() - t0 < WIFI_CONNECT_TIMEOUT_MS) delay(100);
  }
  if (WiFi.status() != WL_CONNECTED) {
    apMode = true;
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
  }

  server.on("/", HTTP_GET, [](){
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, "text/html", INDEX_HTML);
  });
  server.on("/settings", HTTP_GET, [](){
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, "text/html", SETTINGS_HTML);
  });
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/config", HTTP_GET, handleConfigGet);
  server.on("/api/config", HTTP_POST, handleConfigPost);
  server.on("/api/factoryreset", HTTP_POST, handleFactoryReset);
  server.on("/api/cmd", HTTP_POST, handleCmd);
  server.on("/api/param", HTTP_GET, handleParamGet);
  server.on("/api/param", HTTP_POST, handleParamPost);
  server.on("/api/stwtest", HTTP_GET, handleStwTest);
  server.on("/api/drive", HTTP_GET, handleDriveCmd);
  server.on("/api/drivecfg", HTTP_GET, handleDriveCfgGet);
  server.on("/api/drivecfg", HTTP_POST, handleDriveCfgPost);
  server.begin();
}

void webLoop() {
  server.handleClient();
  if (rebootAt && millis() > rebootAt) { delay(50); ESP.restart(); }
}
