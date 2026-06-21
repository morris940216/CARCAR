/*
  智能物流閃電麥香 — 主控 ESP32 V7.8
  RFID + QRCode + 美化網頁 + 相機手動載入 + 四向按鈕連續控制

  這份燒到：主控 ESP32
  不要燒到 ESP32-CAM，也不要燒到 Uno。

  ESP32 <-> Uno：
  ESP32 GPIO17 TX → Uno D11 RX
  Uno D12 TX → 分壓後 → ESP32 GPIO16 RX
  ESP32 GND → Uno / Sensor Shield GND

  RC522：
  SDA / SS → GPIO5
  SCK      → GPIO18
  MOSI     → GPIO23
  MISO     → GPIO19
  RST      → GPIO22
  3.3V     → ESP32 3V3
  GND      → ESP32 GND

  ESP32-CAM：
  使用你前面固定 IP 192.168.4.50 的相機程式
  QRCode 掃到後送到：
  http://192.168.4.1/qr?code=FOOD
*/

#include <WiFi.h>
#include <WebServer.h>
#include <esp_wifi.h>
#include <SPI.h>
#include <MFRC522.h>

// ===== WiFi AP =====
const char* AP_SSID = "Lightning-Maixiang";
const char* AP_PASS = "12345678";

// ===== ESP32 <-> Uno =====
const int UNO_RX_PIN = 16;
const int UNO_TX_PIN = 17;
const unsigned long UNO_BAUD = 38400;

WebServer server(80);
HardwareSerial UnoSerial(2);

// ===== RFID RC522 =====
#define RFID_SS_PIN 5
#define RFID_RST_PIN 22

MFRC522 rfid(RFID_SS_PIN, RFID_RST_PIN);

String lastUid = "NONE";
String cargoName = "無貨物";
String cargoType = "NONE";
bool cargoPresent = false;

unsigned long lastRfidMs = 0;
const unsigned long RFID_SCAN_MS = 5000;

// ===== ESP32-CAM QRCode 回傳 =====
String lastQrCode = "NONE";
String qrCargoName = "未辨識";
String qrCargoType = "NONE";
unsigned long lastQrMs = 0;
const unsigned long QR_TIMEOUT_MS = 20000;

// ===== Uno 回傳資料 =====
int latestLeft = 0;
int latestRight = 0;

int currentMode = 0;
int currentDistance = -1;
int lineL = 0;
int lineR = 0;
int alertLevel = 0;

char teleBuf[96];
byte teleLen = 0;

// ===== 時間控制 =====
unsigned long lastControlMs = 0;
unsigned long lastHeartbeatMs = 0;
unsigned long lastRepeatMs = 0;

const unsigned long FAILSAFE_MS = 2200;
const unsigned long HEARTBEAT_MS = 180;
const unsigned long REPEAT_MS = 120;

// ===== 網頁 =====
const char PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>閃電麥香 V7.9</title>
<style>
:root{
  --bg1:#06111f;
  --bg2:#102b45;
  --card:rgba(255,255,255,.105);
  --card2:rgba(0,0,0,.23);
  --line:rgba(255,255,255,.17);
  --muted:#b8c7d8;
  --green:#31e58e;
  --blue:#4cb7ff;
  --yellow:#ffd166;
  --red:#ff5468;
}
*{
  box-sizing:border-box;
  user-select:none;
  -webkit-user-select:none;
  -webkit-tap-highlight-color:transparent;
}
html,body{
  margin:0;
  width:100%;
  min-height:100%;
  overflow-x:hidden;
  overflow-y:auto;
  touch-action:auto;
  background:
    radial-gradient(circle at 15% 0%, rgba(76,183,255,.24), transparent 28%),
    radial-gradient(circle at 85% 12%, rgba(49,229,142,.16), transparent 26%),
    linear-gradient(155deg,var(--bg1),var(--bg2));
  color:white;
  font-family:Arial,"Noto Sans TC",sans-serif;
}
.app{
  min-height:100vh;
  max-width:760px;
  margin:auto;
  padding:16px;
  padding-bottom:46px;
  display:flex;
  flex-direction:column;
  gap:12px;
}
.hero{
  border-radius:28px;
  padding:18px;
  background:linear-gradient(135deg,rgba(255,255,255,.16),rgba(255,255,255,.06));
  border:1px solid var(--line);
  box-shadow:0 16px 48px rgba(0,0,0,.25);
}
.top{
  display:flex;
  justify-content:space-between;
  align-items:center;
  gap:12px;
}
.title{
  font-size:28px;
  font-weight:1000;
  letter-spacing:.5px;
}
.badge{
  padding:10px 14px;
  border-radius:999px;
  background:linear-gradient(135deg,var(--green),var(--blue));
  color:#06111f;
  font-weight:1000;
  white-space:nowrap;
}
.statusLine{
  margin-top:12px;
  display:grid;
  grid-template-columns:1fr 1fr 1fr;
  gap:8px;
}
.pill{
  padding:10px 12px;
  border-radius:18px;
  background:rgba(0,0,0,.21);
  border:1px solid rgba(255,255,255,.12);
}
.pill .k{
  font-size:12px;
  color:var(--muted);
}
.pill .v{
  margin-top:4px;
  font-size:18px;
  font-weight:1000;
}
.card{
  background:var(--card);
  border:1px solid var(--line);
  border-radius:26px;
  padding:14px;
  box-shadow:0 14px 38px rgba(0,0,0,.18);
  backdrop-filter: blur(8px);
}
.grid{
  display:grid;
  grid-template-columns:1fr 1fr;
  gap:10px;
}
.box{
  background:var(--card2);
  border:1px solid rgba(255,255,255,.08);
  border-radius:22px;
  padding:13px;
  min-height:76px;
}
.label{
  color:var(--muted);
  font-size:13px;
  margin-bottom:5px;
}
.value{
  font-size:23px;
  font-weight:1000;
  word-break:break-all;
}
.uid{font-size:16px;}
.cargo{ color:var(--green); }
.danger{ color:var(--red); }
.slow{ color:var(--yellow); }
.safe{ color:var(--green); }
.none{ color:var(--muted); }
.row{
  display:grid;
  grid-template-columns:1fr 1fr 1fr 1fr;
  gap:9px;
}
button{
  border:0;
  border-radius:18px;
  padding:14px 8px;
  font-size:18px;
  font-weight:1000;
  color:white;
  background:rgba(255,255,255,.15);
  box-shadow:inset 0 0 0 1px rgba(255,255,255,.16), 0 8px 18px rgba(0,0,0,.14);
  touch-action:none;
}
button:active{
  transform:scale(.96);
}
.active{
  background:linear-gradient(135deg,var(--green),var(--blue));
  color:#04131b;
}
.stop{
  margin-top:10px;
  width:100%;
  background:linear-gradient(135deg,var(--red),#b00022);
  font-size:23px;
}
.drive{
  display:flex;
  flex-direction:column;
}
.padWrap{
  display:flex;
  align-items:center;
  justify-content:center;
  padding:12px 0;
}
.pad{
  position:relative;
  width:min(72vw,310px);
  height:min(72vw,310px);
  border-radius:50%;
  background:
    radial-gradient(circle,rgba(255,255,255,.21),rgba(255,255,255,.045)),
    linear-gradient(135deg,rgba(49,229,142,.12),rgba(76,183,255,.11));
  border:1px solid rgba(255,255,255,.22);
  box-shadow:inset 0 0 40px rgba(255,255,255,.06), 0 16px 42px rgba(0,0,0,.24);
  touch-action:none;
}
.pad:before,.pad:after{
  content:"";
  position:absolute;
  background:rgba(255,255,255,.16);
  left:50%;
  top:50%;
  transform:translate(-50%,-50%);
}
.pad:before{ width:80%; height:2px; }
.pad:after{ width:2px; height:80%; }
.dir{
  position:absolute;
  font-size:25px;
  color:rgba(255,255,255,.55);
  font-weight:1000;
}
.up{top:7%;left:50%;transform:translateX(-50%);}
.down{bottom:7%;left:50%;transform:translateX(-50%);}
.left{left:7%;top:50%;transform:translateY(-50%);}
.right{right:7%;top:50%;transform:translateY(-50%);}
.knob{
  position:absolute;
  width:86px;
  height:86px;
  border-radius:50%;
  left:calc(50% - 43px);
  top:calc(50% - 43px);
  background:linear-gradient(135deg,var(--green),var(--blue));
  color:#02151e;
  font-weight:1000;
  display:flex;
  align-items:center;
  justify-content:center;
  z-index:2;
  box-shadow:0 12px 28px rgba(0,0,0,.24);
  touch-action:none;
}
.dpad{
  display:grid;
  grid-template-columns:1fr 1fr 1fr;
  gap:10px;
  margin-top:10px;
}
.blank{ visibility:hidden; }
.smallStop{
  background:linear-gradient(135deg,var(--red),#b00022);
}
.barOuter{
  height:11px;
  background:rgba(255,255,255,.13);
  border-radius:999px;
  overflow:hidden;
}
.bar{
  height:100%;
  width:0;
  background:linear-gradient(90deg,var(--green),var(--yellow),var(--red));
}
.camActions{
  display:grid;
  grid-template-columns:1fr 1fr;
  gap:9px;
  margin-top:10px;
}
.camFrame{
  display:none;
  width:100%;
  border-radius:20px;
  background:#000;
  margin-top:10px;
}
@media(max-width:460px){
  .title{font-size:23px;}
  .grid{grid-template-columns:1fr;}
  .statusLine{grid-template-columns:1fr;}
  .value{font-size:21px;}
  .uid{font-size:15px;}
  .pad{
    width:min(82vw,292px);
    height:min(82vw,292px);
  }
  .knob{
    width:76px;
    height:76px;
    left:calc(50% - 38px);
    top:calc(50% - 38px);
  }
}
</style>
</head>
<body>
<div class="app">
  <div class="hero">
    <div class="top">
      <div class="title">閃電麥香 V7.9</div>
      <div class="badge">ONLINE</div>
    </div>
    <div class="statusLine">
      <div class="pill"><div class="k">模式</div><div id="heroMode" class="v">手動</div></div>
      <div class="pill"><div class="k">距離</div><div id="heroDist" class="v">-- cm</div></div>
      <div class="pill"><div class="k">狀態</div><div id="heroAlert" class="v safe">SAFE</div></div>
    </div>
  </div>

  <div class="card grid">
    <div class="box">
      <div class="label">貨物狀態</div>
      <div id="cargoStateText" class="value none">無貨物</div>
    </div>
    <div class="box">
      <div class="label">貨物品類</div>
      <div id="cargoText" class="value none">無貨物</div>
    </div>
    <div class="box">
      <div class="label">RFID UID</div>
      <div id="uidText" class="value uid">NONE</div>
    </div>
    <div class="box">
      <div class="label">QRCode</div>
      <div id="qrText" class="value uid">NONE</div>
    </div>
    <div class="box">
      <div class="label">QRCode辨識</div>
      <div id="qrCargoText" class="value cargo">未辨識</div>
    </div>
    <div class="box">
      <div class="label">循跡感測</div>
      <div id="lineText" class="value">L0 R0</div>
    </div>
  </div>

  <div class="barOuter">
    <div id="bar" class="bar"></div>
  </div>

  <div class="card">
    <div class="label">相機畫面</div>
    <div class="camActions">
      <button onclick="loadCam()">載入畫面</button>
      <button onclick="scanQR()">掃描QR</button>
      <button onclick="window.open('http://192.168.4.50/','_blank')">開啟相機</button>
      <button onclick="window.open('http://192.168.4.50/scanqr','_blank')">相機掃描頁</button>
    </div>
    <img id="camFrame" class="camFrame">
  </div>

  <div class="card">
    <div class="row">
      <button id="btnM" class="active" onclick="modeCmd('M')">手動</button>
      <button id="btnT" onclick="modeCmd('T')">循跡</button>
      <button id="btnO" onclick="modeCmd('O')">避障</button>
      <button id="btnP" onclick="modeCmd('P')">停車</button>
    </div>
    <button class="stop" onclick="stopNow()">🛑 緊急停止</button>
  </div>

  <div class="card drive">
    <div class="padWrap">
      <div id="pad" class="pad">
        <div class="dir up">▲</div>
        <div class="dir down">▼</div>
        <div class="dir left">◀</div>
        <div class="dir right">▶</div>
        <div id="knob" class="knob">DRIVE</div>
      </div>
    </div>

    <div class="dpad">
      <button class="blank"></button>
      <button data-drive="F">▲</button>
      <button class="blank"></button>
      <button data-drive="L">◀</button>
      <button class="smallStop" onclick="stopNow()">■</button>
      <button data-drive="R">▶</button>
      <button class="blank"></button>
      <button data-drive="B">▼</button>
      <button class="blank"></button>
    </div>
  </div>
</div>

<script>
const MAX_PWM = 235;
const BUTTON_PWM = 205;

let curL = 0;
let curR = 0;
let lastL = 999;
let lastR = 999;
let dragging = false;
let driving = false;
let pid = null;
let timer = null;

const pad = document.getElementById('pad');
const knob = document.getElementById('knob');

function sendRaw(path) {
  const img = new Image();
  img.src = path + (path.indexOf('?') >= 0 ? '&' : '?') + '_=' + Date.now();
}

function sendCmd(c) {
  sendRaw('/cmd?c=' + encodeURIComponent(c));
}

function sendDrive(l, r) {
  sendRaw('/drive?l=' + l + '&r=' + r);
}

function modeCmd(c) {
  stopDrive(false);
  sendCmd(c);
  setActive(c);
}

function setActive(c) {
  ['M','T','O','P'].forEach(x => {
    let b = document.getElementById('btn' + x);
    if (b) b.classList.toggle('active', x === c);
  });
}

function startTimer() {
  if (timer) return;

  timer = setInterval(() => {
    sendCmd('H');

    if (driving || curL !== lastL || curR !== lastR) {
      lastL = curL;
      lastR = curR;
      sendDrive(curL, curR);
    }
  }, 75);
}

function stopNow() {
  curL = 0;
  curR = 0;
  lastL = 999;
  lastR = 999;
  dragging = false;
  driving = false;
  pid = null;
  resetKnob();
  sendCmd('S');
  sendDrive(0, 0);
  setActive('M');
}

function setKnob(dx, dy) {
  const r = pad.clientWidth / 2;
  const k = knob.clientWidth / 2;
  const move = r - k - 12;

  knob.style.left = (r + dx * move - k) + 'px';
  knob.style.top = (r + dy * move - k) + 'px';
}

function resetKnob() {
  setKnob(0, 0);
}

function updateJoy(e) {
  e.preventDefault();

  const rect = pad.getBoundingClientRect();

  let dx = (e.clientX - rect.left - rect.width / 2) / (rect.width / 2);
  let dy = (e.clientY - rect.top - rect.height / 2) / (rect.height / 2);

  const m = Math.hypot(dx, dy);

  if (m > 1) {
    dx /= m;
    dy /= m;
  }

  if (Math.abs(dx) < 0.08) dx = 0;
  if (Math.abs(dy) < 0.08) dy = 0;

  setKnob(dx, dy);

  const f = -dy;
  const t = dx;

  curL = Math.max(-255, Math.min(255, Math.round((f + t) * MAX_PWM)));
  curR = Math.max(-255, Math.min(255, Math.round((f - t) * MAX_PWM)));
}

pad.addEventListener('pointerdown', e => {
  e.preventDefault();
  dragging = true;
  driving = true;
  pid = e.pointerId;
  pad.setPointerCapture(pid);
  startTimer();
  updateJoy(e);
  sendDrive(curL, curR);
});

pad.addEventListener('pointermove', e => {
  if (dragging && e.pointerId === pid) updateJoy(e);
});

pad.addEventListener('pointerup', e => {
  if (e.pointerId === pid) stopDrive(true);
});

pad.addEventListener('pointercancel', e => {
  if (e.pointerId === pid) stopDrive(true);
});

function stopDrive(sendStop) {
  curL = 0;
  curR = 0;
  dragging = false;
  driving = false;
  pid = null;
  resetKnob();

  if (sendStop) {
    lastL = 999;
    lastR = 999;
    sendDrive(0, 0);
  }
}

function setButtonDrive(dir) {
  if (dir === 'F') {
    curL = BUTTON_PWM;
    curR = BUTTON_PWM;
  } else if (dir === 'B') {
    curL = -BUTTON_PWM;
    curR = -BUTTON_PWM;
  } else if (dir === 'L') {
    curL = -BUTTON_PWM;
    curR = BUTTON_PWM;
  } else if (dir === 'R') {
    curL = BUTTON_PWM;
    curR = -BUTTON_PWM;
  }

  driving = true;
  startTimer();
  lastL = 999;
  lastR = 999;
  sendDrive(curL, curR);
}

document.querySelectorAll('[data-drive]').forEach(btn => {
  btn.addEventListener('pointerdown', e => {
    e.preventDefault();
    btn.setPointerCapture(e.pointerId);
    setButtonDrive(btn.dataset.drive);
  });

  btn.addEventListener('pointerup', e => {
    e.preventDefault();
    stopDrive(true);
  });

  btn.addEventListener('pointercancel', e => {
    e.preventDefault();
    stopDrive(true);
  });

  btn.addEventListener('pointerleave', e => {
    if (driving) stopDrive(true);
  });
});

function loadCam(){
  const img = document.getElementById('camFrame');
  img.style.display = 'block';
  img.src = 'http://192.168.4.50/stream?_=' + Date.now();
}

function scanQR(){
  fetch('http://192.168.4.50/scanqr?_=' + Date.now(), {cache:'no-store'})
    .then(r => r.text())
    .then(t => {
      console.log('QR scan:', t);
      setTimeout(updateStatus, 600);
    })
    .catch(e => {
      window.open('http://192.168.4.50/scanqr','_blank');
    });
}

function modeName(m) {
  return ['手動','循跡','避障','停車'][m] || '手動';
}

function updateStatus() {
  fetch('/status?_=' + Date.now(), {cache:'no-store'})
    .then(r => r.json())
    .then(s => {
      const mode = modeName(s.mode);
      document.getElementById('modeText')?.remove;
      document.getElementById('heroMode').textContent = mode;
      document.getElementById('lineText').textContent = 'L' + s.l + ' R' + s.r;

      let d = s.dist;
      document.getElementById('heroDist').textContent = (d < 0 ? '--' : d) + ' cm';

      let alertText = s.alert == 2 ? 'STOP' : s.alert == 1 ? 'SLOW' : 'SAFE';
      let alertClass = s.alert == 2 ? 'danger' : s.alert == 1 ? 'slow' : 'safe';

      let heroAlert = document.getElementById('heroAlert');
      heroAlert.className = 'v ' + alertClass;
      heroAlert.textContent = alertText;

      let cargoPresent = !!s.cargoPresent;
      let cargoStateEl = document.getElementById('cargoStateText');
      cargoStateEl.textContent = cargoPresent ? '有貨物' : '無貨物';
      cargoStateEl.className = 'value ' + (cargoPresent ? 'cargo' : 'none');

      document.getElementById('uidText').textContent = s.uid || 'NONE';

      let cargoEl = document.getElementById('cargoText');
      cargoEl.textContent = s.cargo || '無貨物';
      cargoEl.className = 'value ' + (cargoPresent ? 'cargo' : 'none');

      document.getElementById('qrText').textContent = s.qr || 'NONE';
      document.getElementById('qrCargoText').textContent = s.qrCargo || '未辨識';

      let qrEl = document.getElementById('qrCargoText');
      if ((s.qrType || '') === 'UNKNOWN') {
        qrEl.style.color = '#ffd166';
      } else if ((s.qrType || '') === 'NONE') {
        qrEl.style.color = '#b7c7d8';
      } else {
        qrEl.style.color = '#31e58e';
      }

      let w = 0;
      if (d > 0) w = Math.max(0, Math.min(100, 100 - d));
      document.getElementById('bar').style.width = w + '%';

      setActive(['M','T','O','P'][s.mode] || 'M');
    })
    .catch(e => {});
}

window.addEventListener('blur', stopNow);

document.addEventListener('visibilitychange', () => {
  if (document.hidden) stopNow();
});

resetKnob();
startTimer();
sendCmd('M');
sendDrive(0, 0);
setInterval(updateStatus, 300);
updateStatus();
</script>
</body>
</html>
)HTML";

// ===== RFID 函式 =====
String uidToString(MFRC522::Uid *uid) {
  String s = "";

  for (byte i = 0; i < uid->size; i++) {
    if (uid->uidByte[i] < 0x10) s += "0";
    s += String(uid->uidByte[i], HEX);

    if (i < uid->size - 1) s += ":";
  }

  s.toUpperCase();
  return s;
}

void setNoCargo() {
  cargoPresent = false;
  lastUid = "NONE";
  cargoType = "NONE";
  cargoName = "無貨物";
}

void identifyCargo(String uid) {
  cargoPresent = true;
  lastUid = uid;

  if (uid == "A1:B2:C3:D4") {
    cargoType = "FOOD";
    cargoName = "食品類";
  } else if (uid == "B3:3C:54:A8") {
    cargoType = "ELECTRONIC";
    cargoName = "電子零件";
  } else if (uid == "55:66:77:88") {
    cargoType = "MEDICAL";
    cargoName = "醫療用品";
  } else if (uid == "E3:9B:7D:FA") {
    cargoType = "FRAGILE";
    cargoName = "易碎品";
  } else if (uid == "B1:C9:0B:1D") {
    cargoType = "DOCUMENT";
    cargoName = "文件包裹";
  } else {
    cargoType = "UNKNOWN";
    cargoName = "未知貨物";
  }

  Serial.print("RFID UID: ");
  Serial.print(lastUid);
  Serial.print("  Cargo: ");
  Serial.println(cargoName);
}

void readRFID() {
  unsigned long now = millis();

  if (now - lastRfidMs < RFID_SCAN_MS) return;
  lastRfidMs = now;

  if (!rfid.PICC_IsNewCardPresent()) {
    setNoCargo();
    return;
  }

  if (!rfid.PICC_ReadCardSerial()) {
    setNoCargo();
    return;
  }

  String uid = uidToString(&rfid.uid);
  identifyCargo(uid);

  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
}

// ===== QRCode 函式 =====
void identifyQRCodeCargo(String code) {
  code.trim();
  lastQrCode = code;
  lastQrMs = millis();

  if (code == "FOOD") {
    qrCargoType = "FOOD";
    qrCargoName = "食品類";
  } else if (code == "ELECTRONIC") {
    qrCargoType = "ELECTRONIC";
    qrCargoName = "電子零件";
  } else if (code == "MEDICAL") {
    qrCargoType = "MEDICAL";
    qrCargoName = "醫療用品";
  } else if (code == "FRAGILE") {
    qrCargoType = "FRAGILE";
    qrCargoName = "易碎品";
  } else if (code == "DOCUMENT") {
    qrCargoType = "DOCUMENT";
    qrCargoName = "文件包裹";
  } else if (code == "STATION_A") {
    qrCargoType = "STATION";
    qrCargoName = "站點 A";
  } else if (code == "STATION_B") {
    qrCargoType = "STATION";
    qrCargoName = "站點 B";
  } else {
    qrCargoType = "UNKNOWN";
    qrCargoName = "未知 QRCode";
  }

  Serial.print("QRCode received: ");
  Serial.print(lastQrCode);
  Serial.print("  Result: ");
  Serial.println(qrCargoName);
}

// ===== ESP32 -> Uno =====
void sendToUno(const String &payload) {
  byte ck = 0;

  for (unsigned int i = 0; i < payload.length(); i++) {
    ck ^= (byte)payload[i];
  }

  char tail[5];
  snprintf(tail, sizeof(tail), "*%02X", ck);

  UnoSerial.print(payload);
  UnoSerial.print(tail);
  UnoSerial.print('\n');
}

void sendImportantCommand(const String &payload) {
  sendToUno(payload);
  delay(2);
  sendToUno(payload);
}

void sendDriveCommand(int l, int r) {
  latestLeft = constrain(l, -255, 255);
  latestRight = constrain(r, -255, 255);

  sendToUno("=" + String(latestLeft) + "," + String(latestRight));
}

// ===== Uno 回傳資料解析 =====
void parseTelemetry(char *line) {
  if (line[0] != '#') return;

  char *p = line + 1;
  currentMode = atoi(p);

  p = strchr(p, ',');
  if (!p) return;
  currentDistance = atoi(++p);

  p = strchr(p, ',');
  if (!p) return;
  lineL = atoi(++p);

  p = strchr(p, ',');
  if (!p) return;
  lineR = atoi(++p);

  p = strchr(p, ',');
  if (!p) return;
  alertLevel = atoi(++p);
}

void readUnoTelemetry() {
  while (UnoSerial.available() > 0) {
    char c = UnoSerial.read();

    if (c == '\n' || c == '\r') {
      teleBuf[teleLen] = '\0';
      parseTelemetry(teleBuf);
      teleLen = 0;
    } else if (teleLen < sizeof(teleBuf) - 1) {
      teleBuf[teleLen++] = c;
    } else {
      teleLen = 0;
    }
  }
}

// ===== JSON 處理 =====
String jsonEscape(String s) {
  s.replace("\\", "\\\\");
  s.replace("\"", "\\\"");
  return s;
}

// ===== HTTP Handler =====
void handleRoot() {
  server.send_P(200, "text/html", PAGE);
}

void handleCmd() {
  lastControlMs = millis();

  String c = server.arg("c");
  c.trim();
  c.toUpperCase();

  if (c.length() < 1) {
    server.send(400, "text/plain", "NO CMD");
    return;
  }

  char cmd = c.charAt(0);

  if (cmd == 'M') currentMode = 0;
  if (cmd == 'T') currentMode = 1;
  if (cmd == 'O' || cmd == 'A') currentMode = 2;
  if (cmd == 'P') currentMode = 3;
  if (cmd == 'S') currentMode = 0;

  if (String("MTOSFBLRHP").indexOf(cmd) >= 0) {
    if (cmd == 'S' || cmd == 'M' || cmd == 'T' || cmd == 'O' || cmd == 'P') {
      latestLeft = 0;
      latestRight = 0;
      sendImportantCommand(String(cmd));
    } else if (cmd == 'H') {
      sendToUno("H");
    } else {
      sendToUno(String(cmd));
    }
  }

  server.send(200, "text/plain", "OK");
}

void handleDrive() {
  lastControlMs = millis();

  int l = server.arg("l").toInt();
  int r = server.arg("r").toInt();

  sendDriveCommand(l, r);

  server.send(200, "text/plain", "OK");
}

void handleQR() {
  String code = server.arg("code");
  code.trim();

  if (code.length() == 0) {
    server.send(400, "text/plain", "NO QR CODE");
    return;
  }

  identifyQRCodeCargo(code);

  server.send(200, "text/plain", "QR OK");
}

void handleStatus() {
  bool qrFresh = lastQrMs > 0 && millis() - lastQrMs <= QR_TIMEOUT_MS;

  String qrCodeText = qrFresh ? lastQrCode : "NONE";
  String qrNameText = qrFresh ? qrCargoName : "未辨識";
  String qrTypeText = qrFresh ? qrCargoType : "NONE";

  String json = "{";
  json += "\"mode\":" + String(currentMode) + ",";
  json += "\"dist\":" + String(currentDistance) + ",";
  json += "\"l\":" + String(lineL) + ",";
  json += "\"r\":" + String(lineR) + ",";
  json += "\"alert\":" + String(alertLevel) + ",";
  json += "\"cargoPresent\":" + String(cargoPresent ? "true" : "false") + ",";
  json += "\"uid\":\"" + jsonEscape(lastUid) + "\",";
  json += "\"cargo\":\"" + jsonEscape(cargoName) + "\",";
  json += "\"cargoType\":\"" + jsonEscape(cargoType) + "\",";
  json += "\"qr\":\"" + jsonEscape(qrCodeText) + "\",";
  json += "\"qrCargo\":\"" + jsonEscape(qrNameText) + "\",";
  json += "\"qrType\":\"" + jsonEscape(qrTypeText) + "\"";
  json += "}";

  server.send(200, "application/json", json);
}

// ===== Setup / Loop =====
void setup() {
  Serial.begin(115200);

  UnoSerial.begin(UNO_BAUD, SERIAL_8N1, UNO_RX_PIN, UNO_TX_PIN);

  SPI.begin(18, 19, 23, RFID_SS_PIN);
  rfid.PCD_Init();

  Serial.println();
  Serial.println("RFID RC522 ready");

  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);

  IPAddress ip(192, 168, 4, 1);
  IPAddress gw(192, 168, 4, 1);
  IPAddress sn(255, 255, 255, 0);

  WiFi.softAPConfig(ip, gw, sn);
  WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 4);
  esp_wifi_set_ps(WIFI_PS_NONE);

  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/drive", handleDrive);
  server.on("/status", handleStatus);
  server.on("/qr", handleQR);

  server.onNotFound([]() {
    server.send(404, "text/plain", "not found");
  });

  server.begin();

  lastControlMs = millis();

  sendImportantCommand("M");
  sendImportantCommand("=0,0");

  Serial.println("ESP32 V7.9 ready");
  Serial.print("SSID: ");
  Serial.println(AP_SSID);
  Serial.print("IP: ");
  Serial.println(WiFi.softAPIP());
}

void loop() {
  server.handleClient();

  readUnoTelemetry();
  readRFID();

  unsigned long now = millis();

  if (now - lastHeartbeatMs >= HEARTBEAT_MS) {
    lastHeartbeatMs = now;
    sendToUno("H");
  }

  if (now - lastRepeatMs >= REPEAT_MS) {
    lastRepeatMs = now;
    sendToUno("=" + String(latestLeft) + "," + String(latestRight));
  }

  if (now - lastControlMs > FAILSAFE_MS) {
    latestLeft = 0;
    latestRight = 0;
    sendImportantCommand("S");
    lastControlMs = now;
  }

  delay(1);
}
