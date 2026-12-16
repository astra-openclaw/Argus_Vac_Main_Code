#pragma once

// Phone UI only. Drive state and HTTP handlers live in the sketch.
const char PAGE_HTML[] PROGMEM = R"ARGUS(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport"
 content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">

<title>Argus Vac</title>

<style>
* { box-sizing: border-box; }

body {
  margin: 0;
  background: #0b1118;
  color: #dce7ec;
  font-family: ui-monospace, SFMono-Regular, Consolas, monospace;
  text-align: center;
}

main {
  max-width: 680px;
  margin: auto;
  padding: 14px;
}

h2 {
  margin: 7px 0 14px;
  font-size: 19px;
  font-weight: 600;
  letter-spacing: 3px;
}

.view-tabs {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 8px;
  margin-bottom: 10px;
}
.view-tabs button {
  margin: 0;
  padding: 10px;
  background: #16212b;
  color: #a4b7bf;
  font: 12px ui-monospace, SFMono-Regular, Consolas, monospace;
  letter-spacing: .5px;
}
.view-tabs button.selected {
  background: #17323a;
  color: #bce9e5;
  box-shadow: inset 0 -2px #4ca8a4;
}
.sensor-panel[hidden] { display: none; }
.map-card {
  padding: 9px;
  border: 1px solid #34505a;
  border-radius: 4px;
  background: #111d26;
}
.map-heading {
  display: flex;
  flex-wrap: wrap;
  justify-content: space-between;
  gap: 5px 12px;
  padding: 2px 3px 9px;
  color: #a9c8ce;
  font-size: 11px;
  letter-spacing: 1px;
}
#lidarCanvas {
  display: block;
  width: 100%;
  aspect-ratio: 1;
  border: 1px solid #29424b;
  background: #0b171e;
}
.map-card.stale #lidarCanvas { opacity: .6; }
.map-details {
  display: grid;
  grid-template-columns: minmax(0, 1fr) auto;
  align-items: center;
  gap: 10px;
  margin-top: 8px;
  text-align: left;
}
.map-details .status { margin: 0; min-width: 0; overflow-wrap: anywhere; }
.map-details select {
  flex: none;
  border: 1px solid #45606a;
  border-radius: 3px;
  padding: 6px;
  background: #13232c;
  color: #dce7ec;
  font: 11px ui-monospace, SFMono-Regular, Consolas, monospace;
}

.camera {
  width: 100%;
  aspect-ratio: 4/3;
  background: #050505;
  border: 1px solid #34444e;
  border-radius: 12px;
  object-fit: contain;
}

.status {
  font-size: 12px;
  color: #aab8c4;
  margin: 8px;
}
.warning { color: #ff9b88; font-weight: bold; }

#stick {
  position: relative;
  margin: 20px auto;
  width: 210px;
  height: 210px;
  border-radius: 50%;
  background: #263743;
  border: 2px solid #647887;
  touch-action: none;
  user-select: none;
}

#knob {
  position: absolute;
  width: 66px;
  height: 66px;
  border-radius: 50%;
  background: #70b9d3;
  border: 3px solid #b9e8f8;
  left: 50%;
  top: 50%;
  transform: translate(-50%,-50%);
  pointer-events: none;
}

.readout {
  display: flex;
  justify-content: space-around;
  padding: 9px;
  background: #1b2b35;
  border-radius: 9px;
}

button {
  padding: 13px 30px;
  border: 0;
  border-radius: 9px;
  background: #d94b4b;
  color: white;
  font-weight: bold;
  font-size: 16px;
  margin-top: 14px;
}
#stop {
  position: sticky;
  bottom: 10px;
  z-index: 2;
  width: 100%;
  box-shadow: 0 4px 18px #0009;
}
</style>
</head>

<body>
<main>
<h2>ARGUS VAC</h2>

<div class="view-tabs">
  <button id="viewLidar" class="selected" type="button">LiDAR map</button>
  <button id="viewCamera" type="button">Camera · later</button>
</div>
<section id="lidarPanel" class="sensor-panel" aria-label="Live LiDAR map">
  <div id="mapCard" class="map-card stale">
    <div class="map-heading"><span>RPLIDAR C1 / LIVE SCAN</span><span>72 × 5° · ROBOT FRAME</span></div>
    <canvas id="lidarCanvas" aria-label="Robot centered range map; forward is up"></canvas>
    <div class="map-details">
      <div id="mapStatus" class="status">Waiting for LiDAR scan...</div>
      <select id="mapRange" aria-label="Map distance">
        <option value="100">1 m view</option>
        <option value="200" selected>2 m view</option>
        <option value="400">4 m view</option>
        <option value="800">8 m view</option>
      </select>
    </div>
  </div>
  <p class="status">ARROW = ROBOT FORWARD · RANGE ORIGIN 8 CM AHEAD OF CENTER · BLANK = UNKNOWN</p>
</section>
<section id="cameraPanel" class="sensor-panel" hidden>
  <img id="camera" class="camera" alt="Optional camera preview">
  <div id="cameraStatus" class="status">Camera preview is available when enabled on the Pi.</div>
</section>

<div id="stick">
  <div id="knob"></div>
</div>

<div class="readout">
  <span>LEFT: <b id="left">0%</b></span>
  <span>RIGHT: <b id="right">0%</b></span>
</div>

<div id="driveMode" class="status">Stopped</div>
<div id="guardStatus" class="status">Camera assistance unavailable</div>
<button id="assist">ENABLE CAMERA-ASSISTED DRIVE</button>
<button id="manual">UNASSISTED MANUAL (NO CAMERA STOP)</button>
<button id="follow">START LINE FOLLOWING</button>
<button id="roam">START LIDAR ROAMING</button>
<p class="status">LiDAR roaming requires a clear route. Keep STOP within reach. Scan or connection loss ends the run.</p>
<button id="stop">STOP</button>
<p class="status">Camera-assisted drive: forward only, 35% limit. Release joystick to stop. Tape following and unassisted manual have no obstacle stop.</p>
</main>

<script>
// Joystick

const stick = document.getElementById("stick");
const knob = document.getElementById("knob");

let leftSpeed = 0;
let rightSpeed = 0;
let dragging = false;

function updateReadout() {
  document.getElementById("left").textContent =
    leftSpeed + "%";

  document.getElementById("right").textContent =
    rightSpeed + "%";
}

function moveStick(e) {
  const rect = stick.getBoundingClientRect();

  const cx = rect.left + rect.width / 2;
  const cy = rect.top + rect.height / 2;

  const radius = 70;

  let dx = e.clientX - cx;
  let dy = e.clientY - cy;

  const distance = Math.hypot(dx, dy);

  if (distance > radius) {
    dx = dx * radius / distance;
    dy = dy * radius / distance;
  }

  knob.style.left =
    `calc(50% + ${dx}px)`;

  knob.style.top =
    `calc(50% + ${dy}px)`;

  const steering = dx / radius;
  const throttle = -dy / radius;

  // Mix throttle and steering, keeping both outputs within 100%.
  let l = throttle + steering;
  let r = throttle - steering;

  const scale = Math.max(1, Math.abs(l), Math.abs(r));

  leftSpeed = Math.round(l / scale * 100);
  rightSpeed = Math.round(r / scale * 100);
  if (manualAssist) {
    leftSpeed = Math.max(0, Math.round(leftSpeed * .35));
    rightSpeed = Math.max(0, Math.round(rightSpeed * .35));
  }

  updateReadout();
}

let manualSession = "";
let manualAssist = false;
let followToken = "";
let manualEpoch = "";
let sequence = 0;
let mode = "stopped";
let intent = 0;
let sending = false;
let stateGeneration = 0;
let stateRequest = 0;
let latestStateApplied = 0;
const modeLabel = document.getElementById("driveMode");

function centerStick() {
  dragging = false;
  knob.style.left = "50%";
  knob.style.top = "50%";
  leftSpeed = 0;
  rightSpeed = 0;
  updateReadout();
}

async function post(path, fields = {}) {
  return fetch(path, {
    method: "POST",
    body: new URLSearchParams(fields),
    cache: "no-store"
  });
}

async function refreshState() {
  const observedGeneration = stateGeneration;
  const request = ++stateRequest;
  const reply = await fetch("/state", {cache: "no-store"});
  const state = await reply.json();
  if (observedGeneration !== stateGeneration || request < latestStateApplied) return state;
  latestStateApplied = request;
  mode = state.mode;
  modeLabel.textContent = state.mode === "auto" && state.follow_kind === "roam"
    ? "LiDAR navigation running · press STOP anytime"
    : state.mode + " — " + state.reason;
  document.getElementById("guardStatus").textContent = state.assist
      ? (state.guard === "clear" ? (state.guard_latched ? "View clear — re-enable assisted drive to resume" : "Camera assistance active — watched front region only")
         : (state.guard === "blocked" ? "OBSTACLE WARNING — assisted drive stopped" : "CAMERA UNAVAILABLE — assisted drive stopped"))
      : "Camera: " + (state.guard || "unavailable") + " — unassisted mode has no obstacle stop";
  document.getElementById("guardStatus").className = "status" + (state.assist && (state.guard !== "clear" || state.guard_latched) ? " warning" : "");
  if (manualSession && String(state.epoch) !== manualEpoch) {
    manualSession = "";
    centerStick();
  }
  return state;
}

async function selectManual(expectedIntent, assisted = false) {
  followToken = "";
  const state = await refreshState();
  if (expectedIntent !== intent) return false;
  const reply = await post(assisted ? "/assist/arm" : "/manual/arm", {epoch: String(state.epoch)});
  if (!reply.ok) {
    await refreshState();
    if (assisted) modeLabel.textContent = "Camera view not ready — assisted drive remains stopped";
    return false;
  }
  const selected = await reply.json();
  if (expectedIntent !== intent) return false;
  ++stateGeneration;
  manualSession = selected.session;
  manualAssist = assisted;
  manualEpoch = String(selected.epoch);
  sequence = 0;
  mode = "manual";
  modeLabel.textContent = "manual — ready";
  return true;
}

async function operatorStop() {
  ++intent;
  ++stateGeneration;
  manualSession = "";
  followToken = "";
  centerStick();
  mode = "stopped";
  modeLabel.textContent = "stopped — stop requested";
  // This has its own request and never waits for a drive request to finish.
  try {
    await post("/stop");
    await refreshState();
  } catch (error) {
    modeLabel.textContent = "Connection lost — reconnect and select control again";
  }
}

async function sendDrive() {
  if (!manualSession || mode !== "manual" || sending || document.hidden) return;
  const sentIntent = intent;
  const sentSession = manualSession;
  sending = true;
  try {
    const reply = await post("/drive", {
      session: sentSession,
      seq: String(++sequence),
      l: String(leftSpeed),
      r: String(rightSpeed)
    });
    if (!reply.ok && sentIntent === intent && sentSession === manualSession) {
      manualSession = "";
      centerStick();
      await refreshState();
    }
  } catch (error) {
    if (sentIntent === intent) {
      manualSession = "";
      centerStick();
      modeLabel.textContent = "Connection lost — select control again";
    }
  } finally {
    sending = false;
  }
}

function releaseStick() {
  ++intent;
  centerStick();
  sendDrive();
}

stick.addEventListener("pointerdown", async event => {
  const thisIntent = ++intent;
  stick.setPointerCapture(event.pointerId);
  try {
    const current = await refreshState();
    if (thisIntent !== intent) return;
    if (current.mode === "stopped") {
      modeLabel.textContent = "Choose assisted or unassisted manual control first";
      return;
    }
    dragging = true;
    // A deliberate joystick gesture takes over automatic control.
    if (!manualSession && !await selectManual(thisIntent, true)) return;
    if (thisIntent !== intent || !dragging) return;
    moveStick(event);
    sendDrive();
  } catch (error) {
    manualSession = "";
    centerStick();
  }
});

stick.addEventListener("pointermove", event => {
  if (dragging && manualSession) moveStick(event);
});
stick.addEventListener("pointerup", releaseStick);
stick.addEventListener("pointercancel", releaseStick);

document.getElementById("manual").onclick = async () => {
  centerStick();
  const thisIntent = ++intent;
  try {
    if (await selectManual(thisIntent)) sendDrive();
  } catch (error) {
    modeLabel.textContent = "Connection lost — select control again";
  }
};
document.getElementById("stop").onclick = operatorStop;
document.getElementById("assist").onclick = async () => {
  centerStick();
  const thisIntent = ++intent;
  try { if (await selectManual(thisIntent, true)) sendDrive(); }
  catch (error) { modeLabel.textContent = "Camera assistance unavailable — check the Pi"; }
};
async function startAutomatic(roaming) {
  const thisIntent = ++intent;
  centerStick();
  try {
    const state = await refreshState();
    if (thisIntent !== intent) return;
    const reply = await post(roaming ? "/roam/start" : "/follow/start", {epoch: String(state.epoch)});
    if (!reply.ok) { modeLabel.textContent = "Press STOP, then try again"; return; }
    const started = await reply.json();
    if (thisIntent !== intent) return;
    if (document.hidden) { await operatorStop(); return; }
    followToken = started.follow_token;
    modeLabel.textContent = roaming ? "Lidar roaming requested" : "Line following requested";
    setTimeout(async () => {
      if (thisIntent !== intent) return;
      try {
        const current = await refreshState();
        if (thisIntent === intent && current.mode === "stopped")
          modeLabel.textContent = "Run stopped or unavailable — check the Pi and sensor, then press STOP to retry";
      } catch (error) { /* The heartbeat watchdog handles connection loss. */ }
    }, 3000);
  } catch (error) {
    modeLabel.textContent = "Connection lost — reconnect and select control again";
  }
}
document.getElementById("follow").onclick = () => startAutomatic(false);
document.getElementById("roam").onclick = () => startAutomatic(true);
window.addEventListener("blur", () => {if (manualSession || followToken) operatorStop();});
window.addEventListener("pagehide", () => {if (manualSession || followToken) operatorStop();});
document.addEventListener("visibilitychange", () => {
  if (document.hidden && (manualSession || followToken)) operatorStop();
});

let heartbeatMisses = 0;
async function sendHeartbeat() {
  if (!followToken || document.hidden) return;
  const sentToken = followToken;
  try {
    const reply = await post("/follow/heartbeat", {session: sentToken});
    if (followToken !== sentToken) return;
    // A refusal means the robot ended this run; stop sending.
    if (!reply.ok) { followToken = ""; return; }
    heartbeatMisses = 0;
  } catch (error) {
    // One dropped Wi-Fi request is not a lost run. Keep sending: the ESP32
    // still stops the robot by itself if no heartbeat arrives for 1 s.
    if (followToken === sentToken && ++heartbeatMisses >= 2)
      modeLabel.textContent = "Weak Wi-Fi to the robot. Stay close; it stops by itself if the link drops";
  }
}
setInterval(sendHeartbeat, 400);

// A manual page refreshes only its own valid manual session.
setInterval(sendDrive, 100);
setInterval(() => refreshState().catch(() => {}), 500);
refreshState().catch(() => {});

// Read-only sensor views. Range data never drives the robot from this page.
const mapCanvas = document.getElementById("lidarCanvas");
const mapStatus = document.getElementById("mapStatus");
const mapCard = document.getElementById("mapCard");
const mapRange = document.getElementById("mapRange");
const camera = document.getElementById("camera");
const cameraStatus = document.getElementById("cameraStatus");
let selectedView = "lidar";
let latestScan = null;
let displaySteps = Array(72).fill(0);
let lastDisplayBins = "";
let lidarPending = false;
let cameraTimer;

function updateDisplaySteps(bins) {
  if (bins === lastDisplayBins) return;
  lastDisplayBins = bins;
  for (let i = 0; i < 72; i++) {
    const raw = parseInt(bins.slice(i * 2, i * 2 + 2), 16) || 0;
    const prior = displaySteps[i];
    // Display-only jitter reduction: new, missing, or changed objects update
    // immediately. Small range noise is blended; drive decisions use raw C1.
    displaySteps[i] = (!raw || !prior || Math.abs(raw - prior) > 12)
      ? raw : prior * .35 + raw * .65;
  }
}

function drawLidar(scan) {
  const context = mapCanvas.getContext("2d");
  if (!context) return;
  const size = Math.max(240, Math.round(mapCanvas.getBoundingClientRect().width || 300));
  const ratio = Math.min(2, window.devicePixelRatio || 1);
  mapCanvas.width = Math.round(size * ratio);
  mapCanvas.height = Math.round(size * ratio);
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  const middle = size / 2;
  const rangeCm = Number(mapRange.value) || 200;
  const scale = size * .44 / rangeCm;
  const sensorY = middle - (scan.sensor_forward_cm || 8) * scale;

  context.fillStyle = "#0b171e";
  context.fillRect(0, 0, size, size);
  context.strokeStyle = "#25414a";
  context.lineWidth = 1;
  context.font = "10px monospace";
  context.fillStyle = "#8aa9b0";
  for (let ring = 1; ring <= 4; ring++) {
    const radius = size * .44 * ring / 4;
    context.beginPath();
    context.arc(middle, middle, radius, 0, Math.PI * 2);
    context.stroke();
    context.fillText((rangeCm * ring / 400).toFixed(1) + " m", middle + 5, middle - radius - 4);
  }
  context.beginPath();
  context.moveTo(middle, 8);
  context.lineTo(middle, size - 8);
  context.moveTo(8, middle);
  context.lineTo(size - 8, middle);
  context.stroke();

  const points = [];
  for (let i = 0; i < 72; i++) {
    const steps = displaySteps[i];
    if (!steps) { points.push(null); continue; }
    const cm = steps * 5;
    const angle = i * Math.PI / 36;
    const x = middle + Math.sin(angle) * cm * scale;
    const y = sensorY - Math.cos(angle) * cm * scale;
    points.push(x >= 2 && x <= size - 2 && y >= 2 && y <= size - 2 ? {x, y, cm} : null);
  }
  if (scan.fresh) {
    context.lineWidth = 1.3;
    context.strokeStyle = "#478d91";
    for (let i = 0; i < 72; i++) {
      const a = points[i], b = points[(i + 1) % 72];
      if (!a || !b || Math.abs(a.cm - b.cm) > 25 + Math.min(a.cm, b.cm) * .15) continue;
      context.beginPath();
      context.moveTo(a.x, a.y);
      context.lineTo(b.x, b.y);
      context.stroke();
    }
  }
  for (const point of points) {
    if (!point) continue;
    context.beginPath();
    context.arc(point.x, point.y, point.cm < 40 ? 2.7 : 1.8, 0, Math.PI * 2);
    context.fillStyle = point.cm < 40 ? "#f0a46c" : "#8bd4d0";
    context.fill();
  }

  // Chassis circle and single heading arrow share the robot coordinate frame.
  context.beginPath();
  context.arc(middle, middle, 15 * scale, 0, Math.PI * 2);
  context.strokeStyle = "#d7e1df";
  context.lineWidth = 1.5;
  context.stroke();
  context.beginPath();
  context.moveTo(middle, middle + 4);
  context.lineTo(middle, middle - 15 * scale - 5);
  context.stroke();
  context.beginPath();
  context.moveTo(middle, middle - 15 * scale - 7);
  context.lineTo(middle - 4, middle - 15 * scale - 1);
  context.lineTo(middle + 4, middle - 15 * scale - 1);
  context.fillStyle = "#d7e1df";
  context.fill();
  context.fillStyle = "#a9c8ce";
  context.fillText("FWD 000°", middle - 24, 17);
}

async function refreshLidar() {
  if (lidarPending || selectedView !== "lidar" || document.hidden) return;
  lidarPending = true;
  try {
    const reply = await fetch("/lidar", {cache: "no-store"});
    if (!reply.ok) throw new Error("LiDAR unavailable");
    const scan = await reply.json();
    if (typeof scan.bins !== "string" || !/^[0-9A-F]{144}$/.test(scan.bins))
      throw new Error("Invalid LiDAR data");
    latestScan = scan;
    if (scan.fresh) updateDisplaySteps(scan.bins);
    drawLidar(scan);
    mapCard.className = "map-card" + (scan.fresh ? "" : " stale");
    const hasReturns = /[1-9A-F]/.test(scan.bins);
    const returns = (scan.bins.match(/.{2}/g) || []).filter(value => value !== "00").length;
    mapStatus.textContent = scan.fresh
      ? (hasReturns ? "LIVE / " + scan.age_ms + " ms / " + returns + " returns"
                    : "SCAN ACTIVE / NO RETURNS")
      : (hasReturns ? "STALE / CHECK PI + C1" : "WAITING FOR C1 SCAN");
  } catch (error) {
    mapCard.className = "map-card stale";
    mapStatus.textContent = "DISCONNECTED / CHECK PI LINK";
  } finally {
    lidarPending = false;
  }
}

function requestFrame() {
  if (selectedView === "camera" && !document.hidden)
    camera.src = "/frame?t=" + Date.now();
}
camera.onload = () => {
  cameraStatus.textContent = "Camera connected";
  cameraTimer = setTimeout(requestFrame, 450);
};
camera.onerror = () => {
  cameraStatus.textContent = "Camera preview is not enabled on the Pi";
  cameraTimer = setTimeout(requestFrame, 1200);
};
function selectView(view) {
  selectedView = view;
  document.getElementById("lidarPanel").hidden = view !== "lidar";
  document.getElementById("cameraPanel").hidden = view !== "camera";
  document.getElementById("viewLidar").className = view === "lidar" ? "selected" : "";
  document.getElementById("viewCamera").className = view === "camera" ? "selected" : "";
  clearTimeout(cameraTimer);
  if (view === "camera") requestFrame();
  else refreshLidar().catch(() => {});
}
document.getElementById("viewLidar").onclick = () => selectView("lidar");
document.getElementById("viewCamera").onclick = () => selectView("camera");
mapRange.onchange = () => { if (latestScan) drawLidar(latestScan); };
setInterval(() => refreshLidar().catch(() => {}), 200);
setTimeout(() => refreshLidar().catch(() => {}), 0);

</script>
</body>
</html>
)ARGUS";
