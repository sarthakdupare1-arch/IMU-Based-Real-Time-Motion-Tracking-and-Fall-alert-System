#include <Wire.h>
#include <math.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <WebServer.h>

// ─── WiFi + Pushbullet config ─────────────────────────────
#define WIFI_SSID        "iPhone"
#define WIFI_PASSWORD    "12344321"
#define PUSHBULLET_TOKEN "o.bFQx1ve3F1tKK58LRi6Nx61jv3QbVpJh"

// ─── Hardware pins ────────────────────────────────────────
#define MPU_ADDR   0x68
#define LED_PIN    2
#define BUZZER_PIN 4

// ─── Detection thresholds (now mutable via web UI) ────────
float FREEFALL_THRESHOLD   = 0.8f;
float IMPACT_THRESHOLD     = 3.2f;
float GYRO_FALL_THRESHOLD  = 120.0f;
float FALLEN_ROLL_MIN      = 40.0f;
float FALLEN_PITCH_MIN     = 40.0f;
int   FREEFALL_CONFIRM_MS  = 220;
int   FALLEN_CONFIRM_MS    = 2000;
int   ALERT_COOLDOWN_MS    = 10000;

#define ALPHA                 0.98f
#define PUSHBULLET_COOLDOWN_MS 15000

// ─── Globals ──────────────────────────────────────────────
float axOffset = 0, ayOffset = 0, azOffset = 0;
float gxOffset = 0, gyOffset_val = 0, gzOffset = 0;
float roll = 0, pitch = 0, yaw = 0;
float lastAx = 0, lastAy = 0, lastAz = 0;
float lastAccelMag = 0, lastRotSpeed = 0;
unsigned long lastTime   = 0;
unsigned long lastPushAt = 0;

// ─── Alert log (ring buffer, last 20 alerts) ──────────────
#define ALERT_LOG_SIZE 20
struct AlertEntry {
  String message;
  String level;   // "info", "warning", "danger", "success"
  unsigned long timestamp;
};
AlertEntry alertLog[ALERT_LOG_SIZE];
int alertLogHead = 0;
int alertLogCount = 0;

void logAlert(String msg, String level) {
  alertLog[alertLogHead] = { msg, level, millis() };
  alertLogHead = (alertLogHead + 1) % ALERT_LOG_SIZE;
  if (alertLogCount < ALERT_LOG_SIZE) alertLogCount++;
}

// ─── State machine ────────────────────────────────────────
enum State {
  NORMAL,
  FREEFALL_DETECTED,
  IMPACT_DETECTED,
  POSSIBLY_FALLEN,
  FALLEN_ALERT
};
State currentState       = NORMAL;
unsigned long stateEnteredAt = 0;
unsigned long lastAlertAt    = 0;
int freeFallCount = 0;
int impactCount   = 0;

// ─── Web server ───────────────────────────────────────────
WebServer server(80);

String getStateString() {
  switch(currentState) {
    case NORMAL:            return "NORMAL";
    case FREEFALL_DETECTED: return "FREE FALL";
    case IMPACT_DETECTED:   return "IMPACT";
    case POSSIBLY_FALLEN:   return "POSSIBLY FALLEN";
    case FALLEN_ALERT:      return "FALLEN";
  }
  return "UNKNOWN";
}

// Serve the main HTML dashboard
void handleRoot() {
  String html = R"rawhtml(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Fall Detector</title>
<style>
  @import url('https://fonts.googleapis.com/css2?family=IBM+Plex+Mono:wght@400;600&family=IBM+Plex+Sans:wght@400;500;600&display=swap');
  *, *::before, *::after { box-sizing: border-box; margin: 0; padding: 0; }
  :root {
    --bg: #0f1117;
    --surface: #181c27;
    --surface2: #1e2335;
    --border: rgba(255,255,255,0.08);
    --text: #e8eaf0;
    --muted: #7a8099;
    --accent: #4fc3f7;
    --green: #4caf82;
    --amber: #f5a623;
    --red: #e05252;
    --mono: 'IBM Plex Mono', monospace;
    --sans: 'IBM Plex Sans', sans-serif;
  }
  body { background: var(--bg); color: var(--text); font-family: var(--sans); font-size: 14px; line-height: 1.6; min-height: 100vh; }
  header { padding: 16px 24px; border-bottom: 1px solid var(--border); display: flex; align-items: center; gap: 12px; }
  header h1 { font-size: 15px; font-weight: 600; letter-spacing: 0.04em; text-transform: uppercase; color: var(--accent); }
  .dot { width: 8px; height: 8px; border-radius: 50%; background: var(--green); animation: pulse 1.5s ease-in-out infinite; }
  @keyframes pulse { 0%,100%{opacity:1} 50%{opacity:0.3} }
  .uptime { margin-left: auto; font-family: var(--mono); font-size: 12px; color: var(--muted); }
  main { max-width: 900px; margin: 0 auto; padding: 20px 16px; display: grid; gap: 16px; }

  .status-bar {
    background: var(--surface);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 16px 20px;
    display: flex;
    align-items: center;
    gap: 16px;
  }
  .status-label { font-size: 11px; text-transform: uppercase; letter-spacing: 0.1em; color: var(--muted); }
  .status-value {
    font-family: var(--mono);
    font-size: 18px;
    font-weight: 600;
    padding: 4px 16px;
    border-radius: 6px;
    background: rgba(255,255,255,0.05);
  }
  .status-value.NORMAL      { color: var(--green);  border-left: 3px solid var(--green); }
  .status-value.FREEFALL    { color: var(--amber);  border-left: 3px solid var(--amber); }
  .status-value.IMPACT      { color: var(--amber);  border-left: 3px solid var(--amber); }
  .status-value.POSSIBLY    { color: var(--amber);  border-left: 3px solid var(--amber); }
  .status-value.FALLEN      { color: var(--red);    border-left: 3px solid var(--red);   animation: flash 0.6s ease-in-out infinite alternate; }
  @keyframes flash { from{opacity:1} to{opacity:0.4} }

  .grid-3 { display: grid; grid-template-columns: repeat(3, 1fr); gap: 12px; }
  .grid-2 { display: grid; grid-template-columns: repeat(2, 1fr); gap: 16px; }
  .card {
    background: var(--surface);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 16px 18px;
  }
  .card-title {
    font-size: 11px;
    text-transform: uppercase;
    letter-spacing: 0.1em;
    color: var(--muted);
    margin-bottom: 10px;
  }
  .metric { font-family: var(--mono); font-size: 22px; font-weight: 600; color: var(--text); }
  .metric-unit { font-size: 12px; color: var(--muted); font-weight: 400; margin-left: 4px; }
  .bar-row { display: flex; align-items: center; gap: 10px; margin: 6px 0; }
  .bar-label { width: 36px; font-family: var(--mono); font-size: 11px; color: var(--muted); }
  .bar-track { flex: 1; height: 6px; background: rgba(255,255,255,0.07); border-radius: 3px; overflow: hidden; }
  .bar-fill { height: 100%; border-radius: 3px; transition: width 0.3s ease; }
  .bar-val { width: 48px; text-align: right; font-family: var(--mono); font-size: 11px; color: var(--muted); }

  .alert-log { max-height: 220px; overflow-y: auto; display: flex; flex-direction: column; gap: 6px; }
  .alert-log::-webkit-scrollbar { width: 4px; }
  .alert-log::-webkit-scrollbar-track { background: transparent; }
  .alert-log::-webkit-scrollbar-thumb { background: var(--border); border-radius: 2px; }
  .alert-item {
    display: flex;
    align-items: flex-start;
    gap: 10px;
    padding: 8px 10px;
    border-radius: 6px;
    border-left: 3px solid transparent;
    font-size: 13px;
  }
  .alert-item.info    { background: rgba(79,195,247,0.07); border-color: var(--accent); }
  .alert-item.warning { background: rgba(245,166,35,0.07); border-color: var(--amber); }
  .alert-item.danger  { background: rgba(224,82,82,0.09);  border-color: var(--red);   }
  .alert-item.success { background: rgba(76,175,130,0.07); border-color: var(--green); }
  .alert-time { font-family: var(--mono); font-size: 11px; color: var(--muted); white-space: nowrap; margin-top: 1px; }
  .no-alerts { color: var(--muted); font-size: 13px; text-align: center; padding: 24px 0; }

  .thresholds-grid { display: grid; gap: 14px; }
  .th-row { display: grid; grid-template-columns: 1fr auto; align-items: center; gap: 12px; }
  .th-info { }
  .th-name { font-size: 13px; font-weight: 500; }
  .th-desc { font-size: 11px; color: var(--muted); margin-top: 2px; }
  .th-control { display: flex; align-items: center; gap: 8px; }
  .th-control input[type=number] {
    width: 80px;
    background: var(--surface2);
    border: 1px solid var(--border);
    border-radius: 6px;
    color: var(--text);
    font-family: var(--mono);
    font-size: 13px;
    padding: 5px 8px;
    text-align: right;
    outline: none;
    transition: border-color 0.2s;
  }
  .th-control input[type=number]:focus { border-color: var(--accent); }
  .th-unit { font-size: 11px; color: var(--muted); min-width: 24px; }
  .save-btn {
    width: 100%;
    margin-top: 6px;
    padding: 10px;
    background: rgba(79,195,247,0.1);
    border: 1px solid rgba(79,195,247,0.3);
    border-radius: 8px;
    color: var(--accent);
    font-family: var(--sans);
    font-size: 13px;
    font-weight: 600;
    cursor: pointer;
    letter-spacing: 0.04em;
    transition: background 0.2s, border-color 0.2s;
  }
  .save-btn:hover { background: rgba(79,195,247,0.18); border-color: rgba(79,195,247,0.5); }
  .save-msg { text-align: center; font-size: 12px; color: var(--green); margin-top: 8px; min-height: 18px; transition: opacity 0.5s; }

  section-title { display: block; font-size: 12px; font-weight: 600; letter-spacing: 0.06em; text-transform: uppercase; color: var(--muted); margin-bottom: 10px; }
</style>
</head>
<body>
<header>
  <div class="dot" id="dot"></div>
  <h1>Fall Detection System</h1>
  <span class="uptime" id="uptime">--</span>
</header>
<main>

  <!-- Status -->
  <div class="status-bar">
    <div>
      <div class="status-label">System state</div>
      <div class="status-value NORMAL" id="sysState">NORMAL</div>
    </div>
    <div style="margin-left:auto; text-align:right;">
      <div class="status-label">Last updated</div>
      <div style="font-family:var(--mono); font-size:12px; color:var(--muted)" id="lastUpdate">--</div>
    </div>
  </div>

  <!-- Sensor metrics -->
  <div class="grid-3">
    <div class="card">
      <div class="card-title">Accel magnitude</div>
      <div class="metric" id="accelMag">--<span class="metric-unit">g</span></div>
    </div>
    <div class="card">
      <div class="card-title">Rotation speed</div>
      <div class="metric" id="rotSpeed">--<span class="metric-unit">°/s</span></div>
    </div>
    <div class="card">
      <div class="card-title">Motion state</div>
      <div class="metric" style="font-size:15px" id="motionState">--</div>
    </div>
  </div>

  <!-- Axes + Orientation -->
  <div class="grid-2">
    <div class="card">
      <div class="card-title">Accelerometer (g)</div>
      <div class="bar-row"><div class="bar-label">X</div><div class="bar-track"><div class="bar-fill" id="barAx" style="background:var(--accent);width:50%"></div></div><div class="bar-val" id="valAx">0.00</div></div>
      <div class="bar-row"><div class="bar-label">Y</div><div class="bar-track"><div class="bar-fill" id="barAy" style="background:var(--green);width:50%"></div></div><div class="bar-val" id="valAy">0.00</div></div>
      <div class="bar-row"><div class="bar-label">Z</div><div class="bar-track"><div class="bar-fill" id="barAz" style="background:var(--amber);width:50%"></div></div><div class="bar-val" id="valAz">0.00</div></div>
    </div>
    <div class="card">
      <div class="card-title">Orientation (°)</div>
      <div class="bar-row"><div class="bar-label">Roll</div><div class="bar-track"><div class="bar-fill" id="barRoll" style="background:var(--accent);width:50%"></div></div><div class="bar-val" id="valRoll">0.0</div></div>
      <div class="bar-row"><div class="bar-label">Pitch</div><div class="bar-track"><div class="bar-fill" id="barPitch" style="background:var(--green);width:50%"></div></div><div class="bar-val" id="valPitch">0.0</div></div>
      <div class="bar-row"><div class="bar-label">Yaw</div><div class="bar-track"><div class="bar-fill" id="barYaw" style="background:var(--muted);width:50%"></div></div><div class="bar-val" id="valYaw">0.0</div></div>
    </div>
  </div>

  <!-- Alerts + Thresholds -->
  <div class="grid-2">

    <div class="card">
      <div class="card-title">Alert log</div>
      <div class="alert-log" id="alertLog">
        <div class="no-alerts">No alerts yet.</div>
      </div>
    </div>

    <div class="card">
      <div class="card-title">Detection thresholds</div>
      <div class="thresholds-grid">
        <div class="th-row">
          <div class="th-info"><div class="th-name">Free-fall sensitivity</div><div class="th-desc">Below this g-force = free fall</div></div>
          <div class="th-control"><input type="number" id="th_freefall" step="0.05" min="0.1" max="2" value="0.8"><span class="th-unit">g</span></div>
        </div>
        <div class="th-row">
          <div class="th-info"><div class="th-name">Impact threshold</div><div class="th-desc">Above this g-force = impact</div></div>
          <div class="th-control"><input type="number" id="th_impact" step="0.1" min="1" max="10" value="3.2"><span class="th-unit">g</span></div>
        </div>
        <div class="th-row">
          <div class="th-info"><div class="th-name">Gyro fall threshold</div><div class="th-desc">Rotation speed for a fall spin</div></div>
          <div class="th-control"><input type="number" id="th_gyro" step="5" min="30" max="500" value="120"><span class="th-unit">°/s</span></div>
        </div>
        <div class="th-row">
          <div class="th-info"><div class="th-name">Horizontal roll angle</div><div class="th-desc">Min roll to be "on the ground"</div></div>
          <div class="th-control"><input type="number" id="th_roll" step="5" min="10" max="90" value="40"><span class="th-unit">°</span></div>
        </div>
        <div class="th-row">
          <div class="th-info"><div class="th-name">Horizontal pitch angle</div><div class="th-desc">Min pitch to be "on the ground"</div></div>
          <div class="th-control"><input type="number" id="th_pitch" step="5" min="10" max="90" value="40"><span class="th-unit">°</span></div>
        </div>
        <div class="th-row">
          <div class="th-info"><div class="th-name">Fallen confirm time</div><div class="th-desc">Seconds motionless to confirm fall</div></div>
          <div class="th-control"><input type="number" id="th_fallen_ms" step="500" min="500" max="10000" value="2000"><span class="th-unit">ms</span></div>
        </div>
        <div class="th-row">
          <div class="th-info"><div class="th-name">Alert cooldown</div><div class="th-desc">Minimum gap between alerts</div></div>
          <div class="th-control"><input type="number" id="th_cooldown" step="1000" min="1000" max="60000" value="10000"><span class="th-unit">ms</span></div>
        </div>
      </div>
      <button class="save-btn" onclick="saveThresholds()">Save thresholds</button>
      <div class="save-msg" id="saveMsg"></div>
    </div>

  </div>
</main>

<script>
let startMs = Date.now();

function barWidth(val, min, max) {
  return Math.min(100, Math.max(0, ((val - min) / (max - min)) * 100)).toFixed(1) + '%';
}

function fmtTime(ms) {
  let s = Math.floor(ms / 1000);
  let m = Math.floor(s / 60); s %= 60;
  let h = Math.floor(m / 60); m %= 60;
  return (h ? h + 'h ' : '') + (m ? m + 'm ' : '') + s + 's';
}

async function fetchData() {
  try {
    const r = await fetch('/data');
    const d = await r.json();

    // State
    const sv = document.getElementById('sysState');
    sv.textContent = d.state;
    sv.className = 'status-value ' + d.stateClass;

    document.getElementById('lastUpdate').textContent = new Date().toLocaleTimeString();
    document.getElementById('uptime').textContent = 'Up ' + fmtTime(Date.now() - startMs);

    // Metrics
    document.getElementById('accelMag').innerHTML = d.accelMag.toFixed(2) + '<span class="metric-unit">g</span>';
    document.getElementById('rotSpeed').innerHTML = d.rotSpeed.toFixed(1) + '<span class="metric-unit">&deg;/s</span>';
    document.getElementById('motionState').textContent = d.motionState;

    // Accel bars (range -2 to +2g)
    document.getElementById('valAx').textContent = d.ax.toFixed(2);
    document.getElementById('barAx').style.width = barWidth(d.ax, -2, 2);
    document.getElementById('valAy').textContent = d.ay.toFixed(2);
    document.getElementById('barAy').style.width = barWidth(d.ay, -2, 2);
    document.getElementById('valAz').textContent = d.az.toFixed(2);
    document.getElementById('barAz').style.width = barWidth(d.az, -2, 2);

    // Orientation bars (range -180 to +180)
    document.getElementById('valRoll').textContent = d.roll.toFixed(1);
    document.getElementById('barRoll').style.width = barWidth(d.roll, -180, 180);
    document.getElementById('valPitch').textContent = d.pitch.toFixed(1);
    document.getElementById('barPitch').style.width = barWidth(d.pitch, -180, 180);
    document.getElementById('valYaw').textContent = d.yaw.toFixed(1);
    document.getElementById('barYaw').style.width = barWidth(d.yaw % 180, -180, 180);

    // Alert log
    const log = document.getElementById('alertLog');
    if (d.alerts && d.alerts.length > 0) {
      log.innerHTML = d.alerts.map(a =>
        `<div class="alert-item ${a.level}">
          <span style="flex:1">${a.message}</span>
          <span class="alert-time">${a.time}</span>
        </div>`
      ).join('');
    } else {
      log.innerHTML = '<div class="no-alerts">No alerts yet.</div>';
    }
  } catch(e) {
    document.getElementById('dot').style.background = 'var(--red)';
  }
}

async function loadThresholds() {
  try {
    const r = await fetch('/thresholds');
    const d = await r.json();
    document.getElementById('th_freefall').value   = d.freefall;
    document.getElementById('th_impact').value     = d.impact;
    document.getElementById('th_gyro').value       = d.gyro;
    document.getElementById('th_roll').value       = d.roll;
    document.getElementById('th_pitch').value      = d.pitch;
    document.getElementById('th_fallen_ms').value  = d.fallen_ms;
    document.getElementById('th_cooldown').value   = d.cooldown;
  } catch(e) {}
}

async function saveThresholds() {
  const params = new URLSearchParams({
    freefall:  document.getElementById('th_freefall').value,
    impact:    document.getElementById('th_impact').value,
    gyro:      document.getElementById('th_gyro').value,
    roll:      document.getElementById('th_roll').value,
    pitch:     document.getElementById('th_pitch').value,
    fallen_ms: document.getElementById('th_fallen_ms').value,
    cooldown:  document.getElementById('th_cooldown').value
  });
  try {
    const r = await fetch('/setThresholds?' + params.toString());
    const msg = document.getElementById('saveMsg');
    if (r.ok) {
      msg.textContent = 'Thresholds saved successfully.';
      msg.style.color = 'var(--green)';
    } else {
      msg.textContent = 'Failed to save.';
      msg.style.color = 'var(--red)';
    }
    msg.style.opacity = '1';
    setTimeout(() => { msg.style.opacity = '0'; }, 2500);
  } catch(e) {}
}

loadThresholds();
fetchData();
setInterval(fetchData, 1000);
</script>
</body>
</html>
)rawhtml";
  server.send(200, "text/html", html);
}

// Serve live JSON sensor data
void handleData() {
  String stateStr = getStateString();
  String stateClass = "NORMAL";
  if (currentState == FREEFALL_DETECTED) stateClass = "FREEFALL";
  else if (currentState == IMPACT_DETECTED) stateClass = "IMPACT";
  else if (currentState == POSSIBLY_FALLEN) stateClass = "POSSIBLY";
  else if (currentState == FALLEN_ALERT) stateClass = "FALLEN";

  String motionState = "STILL";
  if (lastAccelMag < FREEFALL_THRESHOLD)      motionState = "FREE FALL";
  else if (lastAccelMag > IMPACT_THRESHOLD)    motionState = "IMPACT";
  else if (lastAccelMag > 1.2f)               motionState = "MOVING";

  // Build alerts JSON array (newest first)
  String alertsJson = "[";
  int count = 0;
  for (int i = 0; i < alertLogCount; i++) {
    int idx = ((alertLogHead - 1 - i) + ALERT_LOG_SIZE) % ALERT_LOG_SIZE;
    if (count > 0) alertsJson += ",";
    unsigned long secs = alertLog[idx].timestamp / 1000;
    unsigned long m = (secs / 60) % 60;
    unsigned long s = secs % 60;
    unsigned long h = secs / 3600;
    char timeBuf[12];
    snprintf(timeBuf, sizeof(timeBuf), "%02lu:%02lu:%02lu", h, m, s);
    String msg = alertLog[idx].message;
    msg.replace("\"", "'");
    alertsJson += "{\"message\":\"" + msg + "\",\"level\":\"" + alertLog[idx].level + "\",\"time\":\"" + String(timeBuf) + "\"}";
    count++;
  }
  alertsJson += "]";

  String json = "{";
  json += "\"state\":\"" + stateStr + "\",";
  json += "\"stateClass\":\"" + stateClass + "\",";
  json += "\"motionState\":\"" + motionState + "\",";
  json += "\"ax\":" + String(lastAx, 3) + ",";
  json += "\"ay\":" + String(lastAy, 3) + ",";
  json += "\"az\":" + String(lastAz, 3) + ",";
  json += "\"accelMag\":" + String(lastAccelMag, 3) + ",";
  json += "\"rotSpeed\":" + String(lastRotSpeed, 2) + ",";
  json += "\"roll\":" + String(roll, 2) + ",";
  json += "\"pitch\":" + String(pitch, 2) + ",";
  json += "\"yaw\":" + String(yaw, 2) + ",";
  json += "\"alerts\":" + alertsJson;
  json += "}";

  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", json);
}

// Serve current threshold values
void handleGetThresholds() {
  String json = "{";
  json += "\"freefall\":" + String(FREEFALL_THRESHOLD, 2) + ",";
  json += "\"impact\":"   + String(IMPACT_THRESHOLD, 2)   + ",";
  json += "\"gyro\":"     + String(GYRO_FALL_THRESHOLD, 1) + ",";
  json += "\"roll\":"     + String(FALLEN_ROLL_MIN, 1)    + ",";
  json += "\"pitch\":"    + String(FALLEN_PITCH_MIN, 1)   + ",";
  json += "\"fallen_ms\":" + String(FALLEN_CONFIRM_MS)    + ",";
  json += "\"cooldown\":"  + String(ALERT_COOLDOWN_MS);
  json += "}";
  server.send(200, "application/json", json);
}

// Apply new thresholds from query params
void handleSetThresholds() {
  bool changed = false;
  if (server.hasArg("freefall"))  { FREEFALL_THRESHOLD  = server.arg("freefall").toFloat();  changed = true; }
  if (server.hasArg("impact"))    { IMPACT_THRESHOLD    = server.arg("impact").toFloat();    changed = true; }
  if (server.hasArg("gyro"))      { GYRO_FALL_THRESHOLD = server.arg("gyro").toFloat();      changed = true; }
  if (server.hasArg("roll"))      { FALLEN_ROLL_MIN     = server.arg("roll").toFloat();      changed = true; }
  if (server.hasArg("pitch"))     { FALLEN_PITCH_MIN    = server.arg("pitch").toFloat();     changed = true; }
  if (server.hasArg("fallen_ms")) { FALLEN_CONFIRM_MS   = server.arg("fallen_ms").toInt();   changed = true; }
  if (server.hasArg("cooldown"))  { ALERT_COOLDOWN_MS   = server.arg("cooldown").toInt();    changed = true; }

  if (changed) {
    Serial.println("[Web] Thresholds updated via dashboard.");
    logAlert("Thresholds updated via web dashboard.", "info");
  }
  server.send(200, "text/plain", "OK");
}

// ─── Pushbullet notification ──────────────────────────────
void sendPushbullet(String title, String body) {
  unsigned long now = millis();
  if (now - lastPushAt < PUSHBULLET_COOLDOWN_MS) { Serial.println("[Pushbullet] Cooldown."); return; }
  if (WiFi.status() != WL_CONNECTED) { Serial.println("[Pushbullet] No WiFi."); return; }
  WiFiClientSecure client; client.setInsecure();
  HTTPClient https;
  https.begin(client, "https://api.pushbullet.com/v2/pushes");
  https.addHeader("Content-Type", "application/json");
  https.addHeader("Access-Token", PUSHBULLET_TOKEN);
  String payload = "{\"type\":\"note\",\"title\":\"" + title + "\",\"body\":\"" + body + "\"}";
  int httpCode = https.POST(payload);
  if (httpCode == 200) { lastPushAt = now; Serial.println("[Pushbullet] OK"); }
  else Serial.println("[Pushbullet] Failed: " + String(httpCode));
  https.end();
}

// ─── Sensor read ──────────────────────────────────────────
void readSensors(float &ax, float &ay, float &az,
                 float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B); Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);
  int16_t AcX = Wire.read()<<8|Wire.read();
  int16_t AcY = Wire.read()<<8|Wire.read();
  int16_t AcZ = Wire.read()<<8|Wire.read();
  Wire.read(); Wire.read();
  int16_t GyX = Wire.read()<<8|Wire.read();
  int16_t GyY = Wire.read()<<8|Wire.read();
  int16_t GyZ = Wire.read()<<8|Wire.read();
  ax=AcX/16384.0f; ay=AcY/16384.0f; az=AcZ/16384.0f;
  gx=GyX/131.0f;   gy=GyY/131.0f;   gz=GyZ/131.0f;
}

// ─── Calibration ──────────────────────────────────────────
void calibrate() {
  Serial.println("Calibrating — keep sensor flat and still...");
  float sax=0,say=0,saz=0,sgx=0,sgy=0,sgz=0;
  float ax,ay,az,gx,gy,gz;
  for (int i=0;i<200;i++) { readSensors(ax,ay,az,gx,gy,gz); sax+=ax;say+=ay;saz+=az;sgx+=gx;sgy+=gy;sgz+=gz; delay(10); }
  axOffset=sax/200.0f; ayOffset=say/200.0f; azOffset=(saz/200.0f)-1.0f;
  gxOffset=sgx/200.0f; gyOffset_val=sgy/200.0f; gzOffset=sgz/200.0f;
  Serial.println("Calibration done!");
}

void updateAlertOutputs() {
  bool active = (currentState != NORMAL);
  digitalWrite(LED_PIN, active); digitalWrite(BUZZER_PIN, active);
}

// ─── Fall detection state machine ─────────────────────────
void runFallDetection(float accelMag, float rotSpeed, unsigned long now) {
  if (accelMag < FREEFALL_THRESHOLD) freeFallCount++;
  else freeFallCount = 0;
  bool freeFalling = (freeFallCount * 200 >= FREEFALL_CONFIRM_MS);

  if (accelMag > IMPACT_THRESHOLD) impactCount++;
  else { impactCount = 0; }
  bool impactDetected = (impactCount >= 1);

  bool isHorizontal = (fabs(roll) > FALLEN_ROLL_MIN || fabs(pitch) > FALLEN_PITCH_MIN);
  bool fallSpin = (rotSpeed > GYRO_FALL_THRESHOLD);

  switch (currentState) {
    case NORMAL:
      if (freeFalling) {
        currentState = FREEFALL_DETECTED; stateEnteredAt = now;
        Serial.println(">> FREE FALL detected!");
        logAlert("Free fall detected!", "warning");
        sendPushbullet("WARNING: Free Fall", "The sensor detected free fall!");
      } else if (impactDetected && fallSpin) {
        currentState = IMPACT_DETECTED; stateEnteredAt = now;
        Serial.println(">> IMPACT + SPIN detected!");
        logAlert("Impact + rotation detected.", "warning");
        sendPushbullet("WARNING: Impact", "Sudden impact with rotation detected.");
      }
      break;

    case FREEFALL_DETECTED:
      if (impactDetected) {
        currentState = IMPACT_DETECTED; stateEnteredAt = now;
        Serial.println(">> IMPACT after free fall!");
        logAlert("Impact after free fall!", "danger");
        sendPushbullet("WARNING: Impact After Free Fall", "Impact after free fall — check immediately!");
      } else if (now - stateEnteredAt > 1000) {
        currentState = NORMAL; freeFallCount = 0;
        Serial.println(">> No impact — NORMAL");
        logAlert("Free fall ended with no impact — back to normal.", "info");
      }
      break;

    case IMPACT_DETECTED:
      if (isHorizontal) {
        currentState = POSSIBLY_FALLEN; stateEnteredAt = now;
        Serial.println(">> Horizontal — monitoring...");
        logAlert("Person appears horizontal after impact. Monitoring...", "warning");
        sendPushbullet("ALERT: Possibly Fallen", "Person horizontal after impact.");
      } else if (now - stateEnteredAt > 1500 && !isHorizontal) {
        currentState = NORMAL; impactCount = 0;
        Serial.println(">> Person upright — NORMAL");
        logAlert("Person upright after impact — no fall.", "success");
      }
      break;

    case POSSIBLY_FALLEN:
      if (!isHorizontal) {
        currentState = NORMAL; impactCount = freeFallCount = 0;
        Serial.println(">> Person recovered!");
        logAlert("Person recovered on their own — false alarm.", "success");
        sendPushbullet("OK: False Alarm", "Person recovered. No fall confirmed.");
      } else if (now - stateEnteredAt > FALLEN_CONFIRM_MS) {
        currentState = FALLEN_ALERT; stateEnteredAt = now; lastAlertAt = now;
        Serial.println("!!! FALL CONFIRMED !!!");
        logAlert("FALL CONFIRMED — person has been down for " + String(FALLEN_CONFIRM_MS/1000) + "+ seconds!", "danger");
        sendPushbullet("EMERGENCY: Fall Confirmed", "Person on ground 3+ seconds — check immediately!");
      }
      break;

    case FALLEN_ALERT:
      if (!isHorizontal) {
        currentState = NORMAL; impactCount = freeFallCount = 0;
        Serial.println(">> Person stood up!");
        logAlert("Person stood up — alert cleared.", "success");
        sendPushbullet("OK: Person Stood Up", "Alert cleared — person stood up.");
      } else if (now - lastAlertAt > ALERT_COOLDOWN_MS) {
        lastAlertAt = now;
        Serial.println(">> Still down — sending repeat alert!");
        logAlert("Person STILL on the ground — needs help!", "danger");
        sendPushbullet("EMERGENCY: Still on Ground", "Person still on the ground — needs immediate help!");
      }
      break;
  }

  updateAlertOutputs();
}

// ─── Setup ────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  pinMode(LED_PIN, OUTPUT); pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW); digitalWrite(BUZZER_PIN, LOW);
  delay(1000);

  Serial.print("Connecting to WiFi");
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 20) { delay(500); Serial.print("."); attempts++; }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi OK! IP: " + WiFi.localIP().toString());
    Serial.println("Dashboard: http://" + WiFi.localIP().toString());

    server.on("/",             handleRoot);
    server.on("/data",         handleData);
    server.on("/thresholds",   handleGetThresholds);
    server.on("/setThresholds",handleSetThresholds);
    server.begin();
    Serial.println("Web server started.");
    logAlert("System online. Dashboard at http://" + WiFi.localIP().toString(), "info");
    sendPushbullet("System Online", "Fall Detection active. Dashboard: http://" + WiFi.localIP().toString());
  } else {
    Serial.println("\nWiFi FAILED — detection still works, web UI disabled.");
    logAlert("WiFi connection failed. Web UI unavailable.", "warning");
  }

  // MPU6050 init
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission(true);
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1C); Wire.write(0x00); Wire.endTransmission(true);
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1B); Wire.write(0x00); Wire.endTransmission(true);
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission(true);
  delay(200);

  calibrate();
  lastTime = millis();
  Serial.println("Fall Detection System ACTIVE");
}

// ─── Loop ─────────────────────────────────────────────────
void loop() {
  server.handleClient();  // handle web requests every loop

  float ax, ay, az, gx, gy, gz;
  readSensors(ax, ay, az, gx, gy, gz);
  ax -= axOffset; ay -= ayOffset; az -= azOffset;
  gx -= gxOffset; gy -= gyOffset_val; gz -= gzOffset;

  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0f;
  lastTime = now;

  float accelRoll  = atan2(ay, az) * 180.0f / PI;
  float accelPitch = atan2(-ax, sqrt(ay*ay + az*az)) * 180.0f / PI;
  roll  = ALPHA * (roll  + gx * dt) + (1.0f - ALPHA) * accelRoll;
  pitch = ALPHA * (pitch + gy * dt) + (1.0f - ALPHA) * accelPitch;
  yaw  += gz * dt;

  float accelMag = sqrt(ax*ax + ay*ay + az*az);
  float rotSpeed = sqrt(gx*gx + gy*gy + gz*gz);

  // Store for /data endpoint
  lastAx = ax; lastAy = ay; lastAz = az;
  lastAccelMag = accelMag;
  lastRotSpeed = rotSpeed;

  runFallDetection(accelMag, rotSpeed, now);
  delay(200);
}
