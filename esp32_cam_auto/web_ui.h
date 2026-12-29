#pragma once
#include <Arduino.h>

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="vi">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Smart Harvesting · Autonomous Vision</title>
  <style>
    :root {
      --bg: #0b0f14;
      --surface: #121821;
      --surface-2: #18202c;
      --border: #243042;
      --text: #e6edf5;
      --muted: #8b9bb0;
      --accent: #22c55e;
      --accent-dim: rgba(34, 197, 94, 0.14);
      --danger: #ef4444;
      --danger-dim: rgba(239, 68, 68, 0.16);
      --xoai: #facc15;
      --bingo: #fb923c;
      --hong: #f43f5e;
      --info: #38bdf8;
      --radius: 10px;
      --mono: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
    }

    * { box-sizing: border-box; margin: 0; padding: 0; }

    body {
      font-family: system-ui, -apple-system, "Segoe UI", Roboto, sans-serif;
      background: radial-gradient(circle at top right, #131d2b 0%, var(--bg) 52%);
      color: var(--text);
      min-height: 100vh;
      padding: 14px;
    }

    .app {
      max-width: 1220px;
      margin: 0 auto;
      display: flex;
      flex-direction: column;
      gap: 14px;
    }

    /* Header */
    .topbar {
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      justify-content: space-between;
      gap: 12px;
      background: var(--surface);
      border: 1px solid var(--border);
      border-radius: var(--radius);
      padding: 12px 16px;
    }

    .brand {
      display: flex;
      align-items: center;
      gap: 12px;
    }

    .brand-mark {
      width: 34px;
      height: 34px;
      border-radius: 8px;
      background: linear-gradient(135deg, #16a34a, #0ea5e9);
      display: grid;
      place-items: center;
      font-weight: 800;
      font-size: 13px;
      letter-spacing: 0.5px;
      color: #07111a;
      box-shadow: 0 0 18px rgba(34, 197, 94, 0.25);
    }

    .brand h1 {
      font-size: 15px;
      font-weight: 700;
      letter-spacing: 0.6px;
      text-transform: uppercase;
    }

    .brand p {
      font-size: 11px;
      color: var(--muted);
      font-family: var(--mono);
      margin-top: 2px;
    }

    .badges {
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      gap: 8px;
    }

    .badge {
      display: inline-flex;
      align-items: center;
      gap: 6px;
      font-family: var(--mono);
      font-size: 11px;
      font-weight: 600;
      padding: 5px 10px;
      border-radius: 999px;
      border: 1px solid var(--border);
      background: var(--surface-2);
      color: var(--text);
      letter-spacing: 0.4px;
    }

    .dot {
      width: 7px;
      height: 7px;
      border-radius: 50%;
      background: var(--muted);
    }

    .badge.online { border-color: rgba(34,197,94,0.45); background: var(--accent-dim); color: #86efac; }
    .badge.online .dot { background: var(--accent); box-shadow: 0 0 8px var(--accent); }
    .badge.offline { border-color: rgba(239,68,68,0.45); background: var(--danger-dim); color: #fca5a5; }
    .badge.offline .dot { background: var(--danger); }

    .badge.state-standby { color: var(--muted); }
    .badge.state-auto { border-color: rgba(34,197,94,0.55); background: var(--accent-dim); color: #86efac; }
    .badge.state-auto .dot { background: var(--accent); animation: pulse 1.2s infinite; }
    .badge.state-estop { border-color: rgba(239,68,68,0.65); background: var(--danger-dim); color: #fca5a5; }
    .badge.state-estop .dot { background: var(--danger); }

    @keyframes pulse {
      0%, 100% { opacity: 1; transform: scale(1); }
      50% { opacity: 0.45; transform: scale(0.8); }
    }

    /* Main Grid */
    .grid {
      display: grid;
      grid-template-columns: minmax(0, 1.4fr) 340px;
      gap: 14px;
      align-items: start;
    }

    @media (max-width: 900px) {
      .grid { grid-template-columns: 1fr; }
    }

    .card {
      background: var(--surface);
      border: 1px solid var(--border);
      border-radius: var(--radius);
      overflow: hidden;
    }

    .card-head {
      display: flex;
      align-items: center;
      justify-content: space-between;
      padding: 10px 14px;
      border-bottom: 1px solid var(--border);
      background: rgba(24, 32, 44, 0.55);
    }

    .card-title {
      font-size: 11px;
      font-weight: 700;
      letter-spacing: 0.9px;
      text-transform: uppercase;
      color: var(--muted);
    }

    .card-meta {
      font-family: var(--mono);
      font-size: 11px;
      color: var(--info);
    }

    .card-body {
      padding: 12px 14px;
      display: flex;
      flex-direction: column;
      gap: 10px;
    }

    /* Viewport */
    .viewport-wrap {
      padding: 12px;
      background: #080c11;
    }

    .cam-box {
      position: relative;
      width: 100%;
      aspect-ratio: 4 / 3;
      background: #0d131a;
      border: 1px solid #1e2a3a;
      border-radius: 8px;
      overflow: hidden;
    }

    .cam-box img {
      width: 100%;
      height: 100%;
      object-fit: contain;
      display: block;
    }

    .cam-box canvas {
      position: absolute;
      inset: 0;
      width: 100%;
      height: 100%;
      pointer-events: none;
    }

    .cam-overlay-info {
      position: absolute;
      left: 10px;
      bottom: 10px;
      background: rgba(11, 15, 20, 0.78);
      border: 1px solid rgba(36, 48, 66, 0.9);
      border-radius: 6px;
      padding: 4px 8px;
      font-family: var(--mono);
      font-size: 11px;
      color: var(--muted);
      pointer-events: none;
    }

    .viewport-footer {
      display: flex;
      flex-wrap: wrap;
      justify-content: space-between;
      align-items: center;
      gap: 8px;
      padding: 8px 14px 12px;
      font-family: var(--mono);
      font-size: 11px;
      color: var(--muted);
      border-top: 1px solid var(--border);
    }

    .legend {
      display: flex;
      flex-wrap: wrap;
      gap: 12px;
    }

    .legend-item {
      display: inline-flex;
      align-items: center;
      gap: 5px;
    }

    .swatch {
      width: 9px;
      height: 9px;
      border-radius: 2px;
    }

    /* Sidebar stack */
    .side {
      display: flex;
      flex-direction: column;
      gap: 14px;
    }

    /* Controls */
    .btn {
      width: 100%;
      border: 1px solid var(--border);
      background: var(--surface-2);
      color: var(--text);
      border-radius: 8px;
      padding: 10px 12px;
      font-size: 13px;
      font-weight: 600;
      cursor: pointer;
      transition: background 0.15s, border-color 0.15s, transform 0.05s;
      display: inline-flex;
      align-items: center;
      justify-content: center;
      gap: 8px;
    }

    .btn:active { transform: translateY(1px); }
    .btn:hover { background: #1f2a3a; }

    .btn-auto {
      padding: 12px;
      font-size: 13px;
      letter-spacing: 0.4px;
      border-color: rgba(34, 197, 94, 0.55);
      background: rgba(22, 163, 74, 0.22);
      color: #bbf7d0;
    }
    .btn-auto:hover { background: rgba(22, 163, 74, 0.34); }
    .btn-auto.active {
      background: #16a34a;
      border-color: #22c55e;
      color: #052e16;
      box-shadow: 0 0 18px rgba(34, 197, 94, 0.25);
    }

    .btn-estop {
      padding: 11px;
      font-size: 12px;
      letter-spacing: 0.6px;
      background: rgba(239, 68, 68, 0.16);
      border-color: rgba(239, 68, 68, 0.6);
      color: #fecaca;
    }
    .btn-estop:hover { background: rgba(239, 68, 68, 0.28); }

    .btn-row {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 8px;
    }

    .btn-flash.on {
      border-color: rgba(250, 204, 21, 0.7);
      background: rgba(250, 204, 21, 0.16);
      color: #fef08a;
    }

    .field {
      display: flex;
      flex-direction: column;
      gap: 5px;
    }

    .field label {
      font-size: 11px;
      color: var(--muted);
      text-transform: uppercase;
      letter-spacing: 0.5px;
    }

    select {
      width: 100%;
      background: var(--bg);
      color: var(--text);
      border: 1px solid var(--border);
      border-radius: 7px;
      padding: 8px 10px;
      font-size: 12px;
      font-family: var(--mono);
      outline: none;
    }

    /* Filter Pills */
    .pills {
      display: grid;
      grid-template-columns: repeat(4, 1fr);
      gap: 6px;
    }

    .pill {
      padding: 7px 4px;
      border-radius: 7px;
      border: 1px solid var(--border);
      background: var(--bg);
      color: var(--muted);
      font-size: 11px;
      font-weight: 600;
      cursor: pointer;
      text-align: center;
      transition: all 0.15s;
    }

    .pill.active {
      color: var(--text);
      background: var(--surface-2);
      border-color: var(--info);
    }
    .pill[data-target="xoai"].active { border-color: var(--xoai); color: var(--xoai); }
    .pill[data-target="bi_ngo"].active { border-color: var(--bingo); color: var(--bingo); }
    .pill[data-target="hong"].active { border-color: var(--hong); color: var(--hong); }

    /* Fruit Status Rows */
    .fruit-list {
      display: flex;
      flex-direction: column;
      gap: 7px;
    }

    .fruit-row {
      display: grid;
      grid-template-columns: 10px 62px 1fr auto;
      align-items: center;
      gap: 8px;
      padding: 8px 10px;
      border-radius: 7px;
      background: var(--bg);
      border: 1px solid #1b2533;
      font-size: 12px;
    }

    .fruit-row.detected { border-color: rgba(255,255,255,0.22); background: #141c27; }
    .fruit-name { font-weight: 600; }
    .fruit-stat {
      font-family: var(--mono);
      font-size: 11px;
      color: var(--muted);
    }
    .fruit-badge {
      font-family: var(--mono);
      font-size: 10px;
      padding: 2px 6px;
      border-radius: 4px;
      background: #1b2432;
      color: var(--muted);
    }
    .fruit-row.detected .fruit-badge {
      background: rgba(34, 197, 94, 0.18);
      color: #86efac;
    }

    /* Dataset Capture */
    .capture-grid {
      display: grid;
      grid-template-columns: repeat(2, 1fr);
      gap: 6px;
    }

    .cap-btn {
      padding: 8px 6px;
      border-radius: 7px;
      border: 1px solid var(--border);
      background: var(--bg);
      color: var(--text);
      font-size: 11px;
      font-weight: 600;
      cursor: pointer;
      display: flex;
      flex-direction: column;
      align-items: center;
      gap: 3px;
    }
    .cap-btn:hover { background: var(--surface-2); }
    .cap-btn.xoai { border-top: 2px solid var(--xoai); }
    .cap-btn.bi_ngo { border-top: 2px solid var(--bingo); }
    .cap-btn.hong { border-top: 2px solid var(--hong); }
    .cap-btn.mix { border-top: 2px solid #f97316; }
    .cap-count {
      font-family: var(--mono);
      font-size: 10px;
      color: var(--muted);
    }

    /* Console Log */
    .console {
      background: #070a0e;
      border: 1px solid #1b2533;
      border-radius: 7px;
      padding: 8px 10px;
      height: 128px;
      overflow-y: auto;
      font-family: var(--mono);
      font-size: 11px;
      line-height: 1.48;
      color: #93c5fd;
    }
    .log-line { white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
    .log-line.warn { color: #fde047; }
    .log-line.err { color: #fca5a5; }
    .log-line.ok { color: #86efac; }
  </style>
</head>
<body>
<div class="app">
  <!-- Header -->
  <header class="topbar">
    <div class="brand">
      <div class="brand-mark">SH</div>
      <div>
        <h1>SMART HARVESTING &middot; AUTONOMOUS VISION</h1>
        <p>ESP32-CAM AI-Thinker &bull; 3-Class Fruit Pipeline (Xo&agrave;i / B&iacute; ng&ocirc; / H&#7891;ng)</p>
      </div>
    </div>
    <div class="badges">
      <span id="camBadge" class="badge offline"><span class="dot"></span><span id="camText">OFFLINE</span></span>
      <span class="badge"><span id="fpsText">0.0 FPS</span></span>
      <span id="stateBadge" class="badge state-standby"><span class="dot"></span><span id="stateText">STANDBY</span></span>
    </div>
  </header>

  <!-- Main Grid -->
  <main class="grid">
    <!-- Left: Vision Viewport -->
    <section class="card">
      <div class="card-head">
        <span class="card-title">Live Vision Viewport (QVGA 320&times;240)</span>
        <span id="modeMeta" class="card-meta">AI: BUILT-IN HSV</span>
      </div>
      <div class="viewport-wrap">
        <div class="cam-box">
          <img id="stream" alt="Đang chờ luồng camera ESP32-CAM...">
          <canvas id="overlay"></canvas>
          <div id="hudHint" class="cam-overlay-info">Target: ALL &bull; 0 detections</div>
        </div>
      </div>
      <div class="viewport-footer">
        <div class="legend">
          <span class="legend-item"><span class="swatch" style="background:var(--xoai)"></span>Xo&agrave;i (V&agrave;ng)</span>
          <span class="legend-item"><span class="swatch" style="background:var(--bingo)"></span>B&iacute; ng&ocirc; (Cam)</span>
          <span class="legend-item"><span class="swatch" style="background:var(--hong)"></span>H&#7891;ng (Mix v&agrave;ng-cam)</span>
        </div>
        <span>AP: 192.168.4.1</span>
      </div>
    </section>

    <!-- Right: Mission Control & Dataset -->
    <aside class="side">
      <!-- Autonomous Control -->
      <section class="card">
        <div class="card-head">
          <span class="card-title">Autonomous Control</span>
          <span class="card-meta" id="flashMeta">FLASH OFF</span>
        </div>
        <div class="card-body">
          <button id="autoBtn" class="btn btn-auto" onclick="toggleAuto()">B&#7854;T &#272;&#7846;U T&#7920; &#272;&#7896;NG</button>
          <button class="btn btn-estop" onclick="triggerEstop()">D&#7914;NG KH&#7848;N C&#7844;P (E-STOP)</button>
          <div class="btn-row">
            <button id="flashBtn" class="btn btn-flash" onclick="toggleFlash()">&#272;&egrave;n Flash: T&#7854;T</button>
            <button class="btn" onclick="refreshStatus()">&#272;&#7891;ng b&#7897;</button>
          </div>
          <div class="field">
            <label for="aiSource">Ngu&#7891;n AI nh&#7853;n di&#7879;n</label>
            <select id="aiSource" onchange="onAiSourceChange()">
              <option value="hsv">Built-in HSV (Test nhanh)</option>
              <option value="yolo">External YOLO (Laptop)</option>
            </select>
          </div>
        </div>
      </section>

      <!-- 3-Fruit Target & Detection -->
      <section class="card">
        <div class="card-head">
          <span class="card-title">3-Fruit Target &amp; Detection</span>
          <span class="card-meta" id="targetMeta">FILTER: ALL</span>
        </div>
        <div class="card-body">
          <div class="pills">
            <button class="pill active" data-target="all" onclick="setTarget('all')">T&#7845;t c&#7843;</button>
            <button class="pill" data-target="xoai" onclick="setTarget('xoai')">Xo&agrave;i</button>
            <button class="pill" data-target="bi_ngo" onclick="setTarget('bi_ngo')">B&iacute; ng&ocirc;</button>
            <button class="pill" data-target="hong" onclick="setTarget('hong')">H&#7891;ng</button>
          </div>
          <div class="fruit-list">
            <div class="fruit-row" id="row-xoai">
              <span class="swatch" style="background:var(--xoai);border-radius:50%"></span>
              <span class="fruit-name">Xo&agrave;i</span>
              <span class="fruit-stat" id="stat-xoai">-- , -- | 0 px</span>
              <span class="fruit-badge" id="bdg-xoai">IDLE</span>
            </div>
            <div class="fruit-row" id="row-bi_ngo">
              <span class="swatch" style="background:var(--bingo);border-radius:50%"></span>
              <span class="fruit-name">B&iacute; ng&ocirc;</span>
              <span class="fruit-stat" id="stat-bi_ngo">-- , -- | 0 px</span>
              <span class="fruit-badge" id="bdg-bi_ngo">IDLE</span>
            </div>
            <div class="fruit-row" id="row-hong">
              <span class="swatch" style="background:var(--hong);border-radius:50%"></span>
              <span class="fruit-name">H&#7891;ng</span>
              <span class="fruit-stat" id="stat-hong">-- , -- | 0 px</span>
              <span class="fruit-badge" id="bdg-hong">IDLE</span>
            </div>
          </div>
        </div>
      </section>

      <!-- Dataset Capture -->
      <section class="card">
        <div class="card-head">
          <span class="card-title">Dataset Capture (YOLO Train)</span>
          <span class="card-meta" id="capTotal">0 imgs</span>
        </div>
        <div class="card-body">
          <div class="capture-grid">
            <button class="cap-btn xoai" onclick="captureDataset('xoai')">
              <span>Ch&#7909;p Xo&agrave;i</span>
              <span class="cap-count" id="cnt-xoai">0 &#7843;nh</span>
            </button>
            <button class="cap-btn bi_ngo" onclick="captureDataset('bi_ngo')">
              <span>Ch&#7909;p B&iacute; ng&ocirc;</span>
              <span class="cap-count" id="cnt-bi_ngo">0 &#7843;nh</span>
            </button>
            <button class="cap-btn hong" onclick="captureDataset('hong')">
              <span>Ch&#7909;p H&#7891;ng</span>
              <span class="cap-count" id="cnt-hong">0 &#7843;nh</span>
            </button>
            <button class="cap-btn mix" onclick="captureDataset('hong_bi_ngo')">
              <span>Ch&#7909;p H&#7891;ng + B&iacute; ng&ocirc;</span>
              <span class="cap-count" id="cnt-hong_bi_ngo">0 &#7843;nh</span>
            </button>
          </div>
        </div>
      </section>

      <!-- Telemetry Log Console -->
      <section class="card">
        <div class="card-head">
          <span class="card-title">Telemetry Log</span>
          <span class="card-meta">115200 SERIAL</span>
        </div>
        <div class="card-body">
          <div class="console" id="logBox"></div>
        </div>
      </section>
    </aside>
  </main>
</div>

<canvas id="proc" width="160" height="120" style="display:none"></canvas>

<script>
  const PW = 160, PH = 120;
  const CELL = 8; // 20 x 15 grid clustering
  const GW = PW / CELL, GH = PH / CELL;

  const CLASSES = {
    xoai:   { label: "XOAI",  color: "#facc15" },
    bi_ngo: { label: "BI NGO", color: "#fb923c" },
    hong:   { label: "HONG",  color: "#f43f5e" }
  };

  const img = document.getElementById("stream");
  const overlay = document.getElementById("overlay");
  const octx = overlay.getContext("2d");
  const proc = document.getElementById("proc");
  const pctx = proc.getContext("2d", { willReadFrequently: true });
  const logBox = document.getElementById("logBox");

  let autoMode = false;
  let estopActive = false;
  let flashOn = false;
  let targetFilter = "all";
  let aiSource = "hsv";
  let lastSendTime = 0;
  let frameCount = 0;
  let fpsTimer = performance.now();
  const capCounts = { xoai: 0, bi_ngo: 0, hong: 0, hong_bi_ngo: 0 };

  function addLog(msg, cls = "") {
    const t = new Date().toTimeString().slice(0, 8);
    const div = document.createElement("div");
    div.className = "log-line " + cls;
    div.textContent = `[${t}] ${msg}`;
    logBox.appendChild(div);
    while (logBox.children.length > 40) logBox.removeChild(logBox.firstChild);
    logBox.scrollTop = logBox.scrollHeight;
  }

  function api(path, quiet = false) {
    return fetch(path)
      .then(r => r.text())
      .then(t => { if (!quiet && t) addLog(t); return t; })
      .catch(() => { if (!quiet) addLog("LOI KET NOI: " + path, "err"); return null; });
  }

  function updateStateUI() {
    const autoBtn = document.getElementById("autoBtn");
    const sb = document.getElementById("stateBadge");
    const st = document.getElementById("stateText");

    if (autoMode) {
      autoBtn.classList.add("active");
      autoBtn.textContent = "D\u1eeaNG T\u1ef0 \u0110\u1ed8NG";
      sb.className = "badge state-auto";
      st.textContent = "AUTO ACTIVE";
    } else if (estopActive) {
      autoBtn.classList.remove("active");
      autoBtn.textContent = "B\u1eaeT \u0110\u1ea6U T\u1ef0 \u0110\u1ed8NG";
      sb.className = "badge state-estop";
      st.textContent = "E-STOP";
    } else {
      autoBtn.classList.remove("active");
      autoBtn.textContent = "B\u1eaeT \u0110\u1ea6U T\u1ef0 \u0110\u1ed8NG";
      sb.className = "badge state-standby";
      st.textContent = "STANDBY";
    }

    const fb = document.getElementById("flashBtn");
    fb.classList.toggle("on", flashOn);
    fb.textContent = flashOn ? "\u0110\u00e8n Flash: B\u1eacT" : "\u0110\u00e8n Flash: T\u1eaeT";
    document.getElementById("flashMeta").textContent = flashOn ? "FLASH ON" : "FLASH OFF";

    document.querySelectorAll(".pill").forEach(p => {
      p.classList.toggle("active", p.dataset.target === targetFilter);
    });
    document.getElementById("targetMeta").textContent = "FILTER: " + targetFilter.toUpperCase();
  }

  function setOnlineUI(online, errCode = 0) {
    const cb = document.getElementById("camBadge");
    const ct = document.getElementById("camText");
    cb.className = "badge " + (online ? "online" : "offline");
    ct.textContent = online ? "ONLINE" : (errCode ? `ERR 0x${errCode.toString(16)}` : "OFFLINE");
  }

  async function refreshStatus() {
    try {
      const r = await fetch("/status");
      const s = await r.json();
      setOnlineUI(Boolean(s.camera), s.err || 0);
      autoMode = Boolean(s.auto);
      flashOn = Boolean(s.flash);
      if (s.target) targetFilter = s.target;
      updateStateUI();
    } catch {
      setOnlineUI(false);
    }
  }

  async function toggleAuto() {
    const next = autoMode ? 0 : 1;
    const res = await api(`/auto?state=${next}`);
    if (res !== null) {
      autoMode = next === 1;
      if (autoMode) estopActive = false;
      updateStateUI();
    }
  }

  async function triggerEstop() {
    const res = await api("/estop", true);
    if (res !== null) {
      autoMode = false;
      estopActive = true;
      updateStateUI();
      addLog("ESTOP ACTIVATED", "err");
    }
  }

  async function toggleFlash() {
    const next = flashOn ? 0 : 1;
    const res = await api(`/flash?state=${next}`);
    if (res !== null) {
      flashOn = next === 1;
      updateStateUI();
    }
  }

  async function setTarget(t) {
    targetFilter = t;
    updateStateUI();
    await api(`/config?target=${t}`);
  }

  function onAiSourceChange() {
    aiSource = document.getElementById("aiSource").value;
    document.getElementById("modeMeta").textContent =
      aiSource === "hsv" ? "AI: BUILT-IN HSV" : "AI: EXTERNAL YOLO";
    addLog(
      aiSource === "hsv"
        ? "Chuyen sang Built-in HSV (trinh duyet gui /target)"
        : "Chuyen sang External YOLO (tam ngung gui /target tu web)",
      "warn"
    );
  }

  async function captureDataset(cls) {
    try {
      const r = await fetch("/capture?t=" + Date.now(), { cache: "no-store" });
      if (!r.ok) throw new Error("HTTP " + r.status);
      const blob = await r.blob();
      const url = URL.createObjectURL(blob);
      const a = document.createElement("a");
      a.href = url;
      a.download = `${cls}_${Date.now()}.jpg`;
      document.body.appendChild(a);
      a.click();
      a.remove();
      URL.revokeObjectURL(url);

      capCounts[cls]++;
      document.getElementById("cnt-" + cls).textContent = `${capCounts[cls]} \u1ea3nh`;
      const total = capCounts.xoai + capCounts.bi_ngo + capCounts.hong + capCounts.hong_bi_ngo;
      document.getElementById("capTotal").textContent = `${total} imgs`;
      addLog(`Da chup dataset: ${cls} (#${capCounts[cls]})`, "ok");
    } catch {
      addLog(`Chup dataset ${cls} that bai`, "err");
    }
  }

  // RGB (0..255) -> HSV (H: 0..360, S: 0..1, V: 0..1)
  function rgbToHsv(r, g, b) {
    r /= 255; g /= 255; b /= 255;
    const max = Math.max(r, g, b), min = Math.min(r, g, b);
    const d = max - min;
    let h = 0;
    if (d !== 0) {
      if (max === r) h = ((g - b) / d) % 6;
      else if (max === g) h = (b - r) / d + 2;
      else h = (r - g) / d + 4;
      h *= 60;
      if (h < 0) h += 360;
    }
    return [h, max === 0 ? 0 : d / max, max];
  }

  // Phân loại pixel vào dải ứng viên trái cây (vàng / cam / đỏ-cam)
  function fruitHueBucket(h, s, v) {
    if (s < 0.42 || v < 0.28) return 0; // bỏ nền trắng/xám/tối
    if (h >= 42 && h <= 68) return 1;   // vàng (xoài / đỉnh hồng)
    if (h >= 16 && h < 42) return 2;    // cam (bí ngô / thân hồng)
    if (h <= 15 || h >= 348) return 3;  // đỏ-cam (đáy hồng)
    return 0;
  }

  function drawHudFrame(w, h) {
    octx.strokeStyle = "rgba(56, 189, 248, 0.35)";
    octx.lineWidth = 1.5;
    const c = Math.max(14, Math.min(w, h) * 0.06);
    const p = 10;
    // 4 corner brackets
    octx.beginPath();
    octx.moveTo(p, p + c); octx.lineTo(p, p); octx.lineTo(p + c, p);
    octx.moveTo(w - p - c, p); octx.lineTo(w - p, p); octx.lineTo(w - p, p + c);
    octx.moveTo(p, h - p - c); octx.lineTo(p, h - p); octx.lineTo(p + c, h - p);
    octx.moveTo(w - p - c, h - p); octx.lineTo(w - p, h - p); octx.lineTo(w - p, h - p - c);
    octx.stroke();

    // Subtle center crosshair
    octx.strokeStyle = "rgba(230, 237, 245, 0.25)";
    octx.lineWidth = 1;
    const mx = w / 2, my = h / 2;
    octx.beginPath();
    octx.moveTo(mx - 12, my); octx.lineTo(mx + 12, my);
    octx.moveTo(mx, my - 12); octx.lineTo(mx, my + 12);
    octx.stroke();
  }

  function detectHSV() {
    pctx.drawImage(img, 0, 0, PW, PH);
    const data = pctx.getImageData(0, 0, PW, PH).data;

    // Grid statistics for clustering separate fruits
    const gTotal = new Uint16Array(GW * GH);
    const gY = new Uint16Array(GW * GH);
    const gO = new Uint16Array(GW * GH);
    const gR = new Uint16Array(GW * GH);

    for (let y = 0; y < PH; y++) {
      const gy = (y / CELL) | 0;
      for (let x = 0; x < PW; x++) {
        const i = (y * PW + x) * 4;
        const [h, s, v] = rgbToHsv(data[i], data[i + 1], data[i + 2]);
        const b = fruitHueBucket(h, s, v);
        if (!b) continue;
        const gi = gy * GW + ((x / CELL) | 0);
        gTotal[gi]++;
        if (b === 1) gY[gi]++;
        else if (b === 2) gO[gi]++;
        else gR[gi]++;
      }
    }

    // Connected components on grid cells
    const visited = new Uint8Array(GW * GH);
    const detections = [];

    for (let gy = 0; gy < GH; gy++) {
      for (let gx = 0; gx < GW; gx++) {
        const start = gy * GW + gx;
        if (visited[start] || gTotal[start] < 10) continue;

        const q = [start];
        visited[start] = 1;
        let minGX = gx, maxGX = gx, minGY = gy, maxGY = gy;
        let sumY = 0, sumO = 0, sumR = 0, sumT = 0;

        while (q.length) {
          const cur = q.pop();
          const cx = cur % GW, cy = (cur / GW) | 0;
          if (cx < minGX) minGX = cx;
          if (cx > maxGX) maxGX = cx;
          if (cy < minGY) minGY = cy;
          if (cy > maxGY) maxGY = cy;
          sumY += gY[cur];
          sumO += gO[cur];
          sumR += gR[cur];
          sumT += gTotal[cur];

          for (let dy = -1; dy <= 1; dy++) {
            for (let dx = -1; dx <= 1; dx++) {
              const nx = cx + dx, ny = cy + dy;
              if (nx < 0 || nx >= GW || ny < 0 || ny >= GH) continue;
              const ni = ny * GW + nx;
              if (!visited[ni] && gTotal[ni] >= 8) {
                visited[ni] = 1;
                q.push(ni);
              }
            }
          }
        }

        if (sumT < 45) continue; // lọc nhiễu / quả châu rất nhỏ

        const rY = sumY / sumT;
        const rO = sumO / sumT;
        const rR = sumR / sumT;

        // Phân loại theo phân bố Hue trong từng cụm
        let cls = null;
        if (rR >= 0.16 && (rY >= 0.10 || rO >= 0.20)) {
          cls = "hong";    // mix vàng - cam - đỏ cam
        } else if (rY >= 0.25 && rO >= 0.25) {
          cls = "hong";    // gradient vàng - cam
        } else if (rY >= 0.55) {
          cls = "xoai";    // vàng đều
        } else if (rO >= 0.55 && rY < 0.25 && rR < 0.16) {
          cls = "bi_ngo";  // cam đồng nhất
        } else if (rY > rO && rY > 0.35) {
          cls = "xoai";
        } else if (rO > 0.35) {
          cls = "bi_ngo";
        }
        if (!cls) continue;

        const x1 = minGX * CELL;
        const y1 = minGY * CELL;
        const x2 = (maxGX + 1) * CELL;
        const y2 = (maxGY + 1) * CELL;
        detections.push({
          cls,
          x1, y1, x2, y2,
          cx: Math.round((x1 + x2) / 2),
          cy: Math.round((y1 + y2) / 2),
          area: sumT
        });
      }
    }

    return detections;
  }

  function updateFruitCards(bestByCls) {
    ["xoai", "bi_ngo", "hong"].forEach(cls => {
      const row = document.getElementById("row-" + cls);
      const stat = document.getElementById("stat-" + cls);
      const bdg = document.getElementById("bdg-" + cls);
      const d = bestByCls[cls];
      if (d) {
        row.classList.add("detected");
        stat.textContent = `(${d.cx}, ${d.cy}) | ${d.area} px`;
        bdg.textContent = (targetFilter === "all" || targetFilter === cls) ? "LOCKED" : "SEEN";
      } else {
        row.classList.remove("detected");
        stat.textContent = "-- , -- | 0 px";
        bdg.textContent = "IDLE";
      }
    });
  }

  function processFrame() {
    const w = overlay.clientWidth;
    const h = overlay.clientHeight;
    if (!w || !h) return;
    if (overlay.width !== w || overlay.height !== h) {
      overlay.width = w;
      overlay.height = h;
    }
    octx.clearRect(0, 0, w, h);
    drawHudFrame(w, h);

    if (aiSource !== "hsv") {
      updateFruitCards({});
      document.getElementById("hudHint").textContent = "External YOLO mode (Laptop)";
      return;
    }

    const dets = detectHSV();
    const sx = w / PW, sy = h / PH;
    const bestByCls = {};

    dets.forEach(d => {
      if (!bestByCls[d.cls] || d.area > bestByCls[d.cls].area) bestByCls[d.cls] = d;
      const meta = CLASSES[d.cls];
      const allowed = (targetFilter === "all" || targetFilter === d.cls);
      const bx = d.x1 * sx, by = d.y1 * sy;
      const bw = (d.x2 - d.x1) * sx, bh = (d.y2 - d.y1) * sy;

      octx.strokeStyle = meta.color;
      octx.globalAlpha = allowed ? 1 : 0.35;
      octx.lineWidth = allowed ? 2.5 : 1.5;
      octx.strokeRect(bx, by, bw, bh);

      const tag = `${meta.label} (${d.cx},${d.cy})`;
      octx.font = "bold 11px ui-monospace, Consolas, monospace";
      const tw = octx.measureText(tag).width + 10;
      const ly = Math.max(0, by - 18);
      octx.fillStyle = meta.color;
      octx.fillRect(bx, ly, tw, 17);
      octx.fillStyle = "#0b0f14";
      octx.fillText(tag, bx + 5, ly + 12);
      octx.globalAlpha = 1;
    });

    updateFruitCards(bestByCls);
    document.getElementById("hudHint").textContent =
      `Target: ${targetFilter.toUpperCase()} \u2022 ${dets.length} detections`;

    // Tự động gửi /target nếu đang bật AUTO ở chế độ HSV
    if (autoMode && dets.length) {
      const candidates = dets.filter(d => targetFilter === "all" || d.cls === targetFilter);
      if (candidates.length) {
        candidates.sort((a, b) => b.area - a.area);
        const top = candidates[0];
        const now = performance.now();
        if (now - lastSendTime >= 250) {
          lastSendTime = now;
          api(`/target?cls=${top.cls}&x=${top.cx}&y=${top.cy}&area=${top.area}&conf=0.80`);
        }
      }
    }
  }

  function loadNextFrame() {
    img.src = "/capture?t=" + Date.now();
  }

  img.onload = () => {
    frameCount++;
    const now = performance.now();
    if (now - fpsTimer >= 1000) {
      const fps = (frameCount * 1000) / (now - fpsTimer);
      document.getElementById("fpsText").textContent = `${fps.toFixed(1)} FPS`;
      frameCount = 0;
      fpsTimer = now;
    }
    setOnlineUI(true);
    processFrame();
    setTimeout(loadNextFrame, 55);
  };

  img.onerror = () => {
    setOnlineUI(false);
    setTimeout(loadNextFrame, 900);
  };

  updateStateUI();
  refreshStatus();
  addLog("System UI ready. Waiting for camera stream...", "ok");
  loadNextFrame();
</script>
</body>
</html>
)rawliteral";
