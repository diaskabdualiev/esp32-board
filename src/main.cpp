#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <BLEGamepadClient.h>

// ── WiFi ──────────────────────────────────────────────────────────────────────
#define WIFI_SSID "AlashElectronics"
#define WIFI_PASS "28071917"

// ── Motor driver pins (PWM, DIR) ──────────────────────────────────────────────
//   PWM=0  DIR=x  → OUT_A=LOW,  OUT_B=LOW   (brake)
//   PWM=1  DIR=0  → OUT_A=HIGH, OUT_B=LOW   (forward)
//   PWM=1  DIR=1  → OUT_A=LOW,  OUT_B=HIGH  (reverse)
//
//   ROBOT LAYOUT (top view):
//   [M1 LF]───[M2 RF]
//      │           │
//   [M3 LR]───[M4 RR]
//
//   LEFT SIDE  (left stick Y):  M1(32/33) + M3(23/22)
//   RIGHT SIDE (right stick Y): M2(25/26) + M4(17/16)

struct Motor { uint8_t chan, pwm, dir; };

static const Motor M[] = {
    {0, 32, 33},  // M1 — Left  Front
    {1, 25, 26},  // M2 — Right Front
    {2, 23, 22},  // M3 — Left  Rear
    {3, 17, 16},  // M4 — Right Rear
};

#define PWM_FREQ  1000
#define PWM_BITS  8

// ── Servers ───────────────────────────────────────────────────────────────────
WebServer        http(80);
WebSocketsServer ws(81);

// ── Controller ────────────────────────────────────────────────────────────────
XboxController controller;

// ── Shared state ──────────────────────────────────────────────────────────────
struct State {
    bool  ble=false;
    float lx=0,ly=0,rx=0,ry=0,lt=0,rt=0;
    bool  A=0,B=0,X=0,Y=0,LB=0,RB=0,LS=0,RS=0;
    bool  up=0,dn=0,lf=0,ri=0;
    float ml=0, mr=0;   // left side / right side speed (-1..1)
} g;

// ── Motor helper ──────────────────────────────────────────────────────────────
void drive(const Motor& m, float val) {
    if (fabsf(val) < 0.05f) { ledcWrite(m.chan, 0); return; }
    digitalWrite(m.dir, val > 0 ? LOW : HIGH);
    ledcWrite(m.chan, (uint8_t)(fabsf(val) * 255.0f));
}

void driveLeft(float v)  { drive(M[0], v); drive(M[2], v); }
void driveRight(float v) { drive(M[1], v); drive(M[3], v); }

void stopAll() {
    for (auto& m : M) ledcWrite(m.chan, 0);
}

// ── HTML ──────────────────────────────────────────────────────────────────────
static const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en"><head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>AlashElectronics</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{background:#080b10;color:#ccd6f6;font-family:monospace;min-height:100vh}
header{background:#0d1117;border-bottom:1px solid #1e2a3a;padding:12px 18px;display:flex;align-items:center;gap:10px}
h1{color:#64ffda;font-size:1.1rem;letter-spacing:3px;text-transform:uppercase;flex:1}
.badge{padding:3px 9px;border-radius:12px;font-size:.68rem;letter-spacing:1px}
.ok{background:#64ffda18;color:#64ffda;border:1px solid #64ffda50}
.err{background:#ff6b6b18;color:#ff6b6b;border:1px solid #ff6b6b50}
.warn{background:#ffd70018;color:#ffd700;border:1px solid #ffd70050}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:10px;padding:12px}
.card{background:#0d1117;border:1px solid #1e2a3a;border-radius:10px;padding:13px}
.ct{font-size:.62rem;letter-spacing:2px;color:#4a7a6a;margin-bottom:10px;text-transform:uppercase}
/* joystick */
.jw{display:flex;gap:12px;align-items:center}
.joy{position:relative;width:88px;height:88px;border-radius:50%;background:#0a0f15;border:2px solid #1e2a3a;flex-shrink:0}
.jdot{position:absolute;width:16px;height:16px;background:#64ffda;border-radius:50%;transform:translate(-50%,-50%);top:50%;left:50%;box-shadow:0 0 7px #64ffda80;transition:left .04s,top .04s}
.ax{font-size:.68rem;color:#4a7a6a;line-height:1.8}
.av{color:#64ffda}
/* triggers */
.tr{display:flex;align-items:center;gap:7px;margin-bottom:6px}
.tl{font-size:.62rem;color:#4a7a6a;width:16px}
.tb{flex:1;height:6px;background:#0a0f15;border-radius:3px;overflow:hidden}
.tf{height:100%;background:#f6a623;width:0;border-radius:3px;transition:width .05s}
.tv{font-size:.62rem;color:#f6a623;width:30px;text-align:right}
/* buttons */
.bg{display:grid;grid-template-columns:repeat(4,1fr);gap:5px}
.b{padding:5px 3px;text-align:center;border-radius:5px;background:#0a0f15;border:1px solid #1e2a3a;font-size:.62rem;transition:all .1s}
.b.on{background:#64ffda22;border-color:#64ffda;color:#64ffda}
/* motor bars */
.mrow{margin-bottom:8px}
.mh{display:flex;justify-content:space-between;font-size:.62rem;margin-bottom:3px}
.mlabel{color:#4a7a6a}
.mpin{color:#496080;font-size:.58rem}
.mval{color:#64ffda}
.mtrack{position:relative;height:7px;background:#0a0f15;border-radius:4px}
.mfill{position:absolute;height:100%;border-radius:4px;transition:all .05s}
.mmid{position:absolute;left:50%;top:0;width:1px;height:100%;background:#1e2a3a}
/* robot diagram */
.robot{display:grid;grid-template-columns:1fr 1fr;grid-template-rows:auto auto;gap:6px;max-width:280px;margin:0 auto}
.wheel{background:#0a0f15;border:1px solid #1e2a3a;border-radius:7px;padding:7px 10px;font-size:.6rem;text-align:center;transition:all .1s}
.wheel .stick{font-size:.55rem;color:#4a7a6a}
.wheel .pins{color:#496080;font-size:.55rem;margin-top:2px}
.wheel.fwd{border-color:#64ffda;background:#64ffda15}
.wheel.rev{border-color:#ff6b6b;background:#ff6b6b15}
.robot-mid{grid-column:span 2;text-align:center;font-size:.6rem;color:#2a4a3a;padding:2px 0}
/* span full */
.s2{grid-column:span 2}
@media(max-width:480px){.grid{grid-template-columns:1fr}.s2{grid-column:span 1}}
</style></head>
<body>
<header>
  <h1>Alash Electronics</h1>
  <span id="bs" class="badge err">BLE ✗</span>
  <span id="ws" class="badge warn">WS…</span>
</header>
<div class="grid">

  <!-- Left stick -->
  <div class="card">
    <div class="ct">Left Stick → Left Motors</div>
    <div class="jw">
      <div class="joy"><div class="jdot" id="ld"></div></div>
      <div class="ax">X&nbsp;<span class="av" id="lx">0.00</span><br>Y&nbsp;<span class="av" id="ly">0.00</span></div>
    </div>
  </div>

  <!-- Right stick -->
  <div class="card">
    <div class="ct">Right Stick → Right Motors</div>
    <div class="jw">
      <div class="joy"><div class="jdot" id="rd"></div></div>
      <div class="ax">X&nbsp;<span class="av" id="rx">0.00</span><br>Y&nbsp;<span class="av" id="ry">0.00</span></div>
    </div>
  </div>

  <!-- Triggers -->
  <div class="card">
    <div class="ct">Triggers</div>
    <div class="tr"><span class="tl">LT</span><div class="tb"><div class="tf" id="ltf"></div></div><span class="tv" id="ltv">0.00</span></div>
    <div class="tr"><span class="tl">RT</span><div class="tb"><div class="tf" id="rtf"></div></div><span class="tv" id="rtv">0.00</span></div>
  </div>

  <!-- Buttons -->
  <div class="card">
    <div class="ct">Buttons</div>
    <div class="bg">
      <div class="b" id="bA">A</div><div class="b" id="bB">B</div>
      <div class="b" id="bX">X</div><div class="b" id="bY">Y</div>
      <div class="b" id="bLB">LB</div><div class="b" id="bRB">RB</div>
      <div class="b" id="bUP">▲</div><div class="b" id="bDN">▼</div>
      <div class="b" id="bDL">◄</div><div class="b" id="bDR">►</div>
      <div class="b" id="bLS">LS</div><div class="b" id="bRS">RS</div>
    </div>
  </div>

  <!-- Robot diagram + pin map -->
  <div class="card s2">
    <div class="ct">Robot Layout &amp; Pin Map</div>
    <div class="robot">
      <div class="wheel" id="wLF">
        <div>◈ LEFT FRONT</div>
        <div class="pins">PWM GPIO32 · DIR GPIO33</div>
        <div class="stick">← Left Stick Y</div>
      </div>
      <div class="wheel" id="wRF">
        <div>◈ RIGHT FRONT</div>
        <div class="pins">PWM GPIO25 · DIR GPIO26</div>
        <div class="stick">Right Stick Y →</div>
      </div>
      <div class="robot-mid">── chassis ──</div>
      <div class="wheel" id="wLR">
        <div>◈ LEFT REAR</div>
        <div class="pins">PWM GPIO23 · DIR GPIO22</div>
        <div class="stick">← Left Stick Y</div>
      </div>
      <div class="wheel" id="wRR">
        <div>◈ RIGHT REAR</div>
        <div class="pins">PWM GPIO17 · DIR GPIO16</div>
        <div class="stick">Right Stick Y →</div>
      </div>
    </div>
  </div>

  <!-- Motor outputs -->
  <div class="card s2">
    <div class="ct">Motor Output — Tank Drive</div>
    <div class="mrow">
      <div class="mh">
        <span><span class="mlabel">M1 LEFT FRONT</span> <span class="mpin">PWM:32 DIR:33</span></span>
        <span class="mval" id="v1">0.00</span>
      </div>
      <div class="mtrack"><div class="mmid"></div><div class="mfill" id="f1"></div></div>
    </div>
    <div class="mrow">
      <div class="mh">
        <span><span class="mlabel">M2 RIGHT FRONT</span> <span class="mpin">PWM:25 DIR:26</span></span>
        <span class="mval" id="v2">0.00</span>
      </div>
      <div class="mtrack"><div class="mmid"></div><div class="mfill" id="f2"></div></div>
    </div>
    <div class="mrow">
      <div class="mh">
        <span><span class="mlabel">M3 LEFT REAR</span> <span class="mpin">PWM:23 DIR:22</span></span>
        <span class="mval" id="v3">0.00</span>
      </div>
      <div class="mtrack"><div class="mmid"></div><div class="mfill" id="f3"></div></div>
    </div>
    <div class="mrow" style="margin-bottom:0">
      <div class="mh">
        <span><span class="mlabel">M4 RIGHT REAR</span> <span class="mpin">PWM:17 DIR:16</span></span>
        <span class="mval" id="v4">0.00</span>
      </div>
      <div class="mtrack"><div class="mmid"></div><div class="mfill" id="f4"></div></div>
    </div>
  </div>

</div>
<script>
const $=id=>document.getElementById(id);
function connect(){
  const s=new WebSocket('ws://'+location.hostname+':81');
  s.onopen=()=>{$('ws').textContent='WS ✓';$('ws').className='badge ok'};
  s.onclose=()=>{$('ws').textContent='WS ✗';$('ws').className='badge err';setTimeout(connect,2000)};
  s.onerror=()=>{};
  s.onmessage=e=>{
    const d=JSON.parse(e.data);
    $('bs').textContent=d.ble?'BLE ✓':'BLE ✗';
    $('bs').className='badge '+(d.ble?'ok':'err');
    if(!d.ble)return;
    joy('ld',d.lx,d.ly); joy('rd',d.rx,d.ry);
    $('lx').textContent=d.lx.toFixed(2); $('ly').textContent=d.ly.toFixed(2);
    $('rx').textContent=d.rx.toFixed(2); $('ry').textContent=d.ry.toFixed(2);
    tri('ltf','ltv',d.lt); tri('rtf','rtv',d.rt);
    ['A','B','X','Y','LB','RB','UP','DN','DL','DR','LS','RS'].forEach(k=>btn('b'+k,d['b'+k]));
    // motor bars: M1,M3=left  M2,M4=right
    bar('f1','v1',d.ml); bar('f2','v2',d.mr);
    bar('f3','v3',d.ml); bar('f4','v4',d.mr);
    // wheel highlights
    wheel('wLF',d.ml); wheel('wLR',d.ml);
    wheel('wRF',d.mr); wheel('wRR',d.mr);
  };
}
function joy(id,x,y){const e=$(id);e.style.left=(50+x*43)+'%';e.style.top=(50-y*43)+'%'}
function tri(fi,vi,v){$(fi).style.width=(v*100)+'%';$(vi).textContent=v.toFixed(2)}
function btn(id,on){$(id).className='b'+(on?' on':'')}
function bar(id,vid,v){
  const e=$(id),p=Math.abs(v)*50;
  $(vid).textContent=v.toFixed(2);
  e.style.background=v>=0?'#64ffda':'#ff6b6b';
  if(v>=0){e.style.left='50%';e.style.width=p+'%'}
  else{e.style.left=(50-p)+'%';e.style.width=p+'%'}
}
function wheel(id,v){
  const e=$(id);
  e.className='wheel'+(v>0.05?' fwd':v<-0.05?' rev':'');
}
connect();
</script>
</body></html>)HTML";

// ── WebSocket ─────────────────────────────────────────────────────────────────
void onWsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t len) {}

void broadcastState() {
    char buf[512];
    snprintf(buf, sizeof(buf),
        "{\"ble\":%s,"
        "\"lx\":%.2f,\"ly\":%.2f,\"rx\":%.2f,\"ry\":%.2f,"
        "\"lt\":%.2f,\"rt\":%.2f,"
        "\"bA\":%s,\"bB\":%s,\"bX\":%s,\"bY\":%s,"
        "\"bLB\":%s,\"bRB\":%s,"
        "\"bUP\":%s,\"bDN\":%s,\"bDL\":%s,\"bDR\":%s,"
        "\"bLS\":%s,\"bRS\":%s,"
        "\"ml\":%.2f,\"mr\":%.2f}",
        g.ble?"true":"false",
        g.lx,g.ly,g.rx,g.ry,g.lt,g.rt,
        g.A?"true":"false", g.B?"true":"false",
        g.X?"true":"false", g.Y?"true":"false",
        g.LB?"true":"false",g.RB?"true":"false",
        g.up?"true":"false",g.dn?"true":"false",
        g.lf?"true":"false",g.ri?"true":"false",
        g.LS?"true":"false",g.RS?"true":"false",
        g.ml,g.mr
    );
    ws.broadcastTXT(buf);
}

// ─────────────────────────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);

    // Motor pins
    for (auto& m : M) {
        pinMode(m.dir, OUTPUT);
        digitalWrite(m.dir, LOW);
        ledcSetup(m.chan, PWM_FREQ, PWM_BITS);
        ledcAttachPin(m.pwm, m.chan);
        ledcWrite(m.chan, 0);
    }

    // WiFi STA
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.printf("\nConnecting to \"%s\"", WIFI_SSID);
    while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
    Serial.printf("\nConnected!  Open: http://%s\n\n", WiFi.localIP().toString().c_str());

    // HTTP
    http.on("/", HTTP_GET, []() { http.send_P(200, "text/html", PAGE); });
    http.begin();

    // WebSocket
    ws.begin();
    ws.onEvent(onWsEvent);

    // BLE
    controller.begin();
    Serial.println("BLE: scanning for Xbox controller...");
}

// ─────────────────────────────────────────────────────────────────────────────
static uint32_t lastBcast = 0;

void loop() {
    http.handleClient();
    ws.loop();

    g.ble = controller.isConnected();

    if (g.ble) {
        XboxControlsState s;
        controller.read(&s);

        g.lx=s.leftStickX;  g.ly=s.leftStickY;
        g.rx=s.rightStickX; g.ry=s.rightStickY;
        g.lt=s.leftTrigger; g.rt=s.rightTrigger;
        g.A=s.buttonA; g.B=s.buttonB; g.X=s.buttonX; g.Y=s.buttonY;
        g.LB=s.leftBumper;  g.RB=s.rightBumper;
        g.LS=s.leftStickButton; g.RS=s.rightStickButton;
        g.up=s.dpadUp; g.dn=s.dpadDown; g.lf=s.dpadLeft; g.ri=s.dpadRight;

        // Tank drive: left Y → left side, right Y → right side
        g.ml = -s.leftStickY;
        g.mr = -s.rightStickY;

        driveLeft(-g.ml);
        driveRight(g.mr);
    } else {
        stopAll();
        g.ml = g.mr = 0;
    }

    if (millis() - lastBcast >= 100) {
        lastBcast = millis();
        broadcastState();
    }
}
