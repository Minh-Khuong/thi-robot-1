"""
Tạo file HTML 3D tương tác 100% độc lập (nhúng trực tiếp three.min.js + OrbitControls.js)
để mở trực tiếp từ file:/// không bao giờ bị màn hình đen.

Chạy:
  py build_3d_viewer.py
"""
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
THREE_JS = (BASE_DIR / "lib" / "three.min.js").read_text(encoding="utf-8")
ORBIT_JS = (BASE_DIR / "lib" / "OrbitControls.js").read_text(encoding="utf-8")
OUT_HTML = BASE_DIR / "sim_3d_interactive.html"

TEMPLATE = r"""<!doctype html>
<html lang="vi">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>6-DOF Robot Arm · Studio CAD 3D Simulator</title>
  <style>
    :root {
      --bg: #d8e0ea;
      --panel: rgba(15, 23, 42, 0.88);
      --border: rgba(148, 163, 184, 0.28);
      --text: #f1f5f9;
      --muted: #94a3b8;
      --accent: #22c55e;
      --cyan: #38bdf8;
      --yellow: #facc15;
      --mono: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
    }
    * { box-sizing: border-box; margin: 0; padding: 0; }
    html, body {
      width: 100%; height: 100%; overflow: hidden;
      background: var(--bg); color: var(--text);
      font-family: system-ui, -apple-system, "Segoe UI", Roboto, sans-serif;
      user-select: none;
    }
    #canvas-wrap { position: fixed; inset: 0; }
    canvas { display: block; width: 100%; height: 100%; }

    #errBox {
      display: none; position: fixed; left: 24px; top: 90px; max-width: 560px;
      background: #7f1d1d; color: #fecaca; border: 1px solid #ef4444;
      border-radius: 10px; padding: 14px; font-family: var(--mono); font-size: 12px;
      z-index: 999; white-space: pre-wrap;
    }

    .topbar {
      position: fixed; top: 12px; left: 12px; right: 348px;
      display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between;
      gap: 8px; padding: 9px 13px;
      background: var(--panel); backdrop-filter: blur(12px);
      border: 1px solid var(--border); border-radius: 11px;
      z-index: 10;
    }
    .title-block h1 { font-size: 13px; font-weight: 700; letter-spacing: 0.4px; }
    .title-block p { font-size: 10.5px; color: var(--muted); font-family: var(--mono); margin-top: 2px; }
    .cam-pills { display: flex; flex-wrap: wrap; gap: 5px; }
    .pill {
      padding: 5px 9px; border-radius: 7px; font-size: 11px; font-weight: 600;
      border: 1px solid var(--border); background: rgba(30, 41, 59, 0.82);
      color: var(--text); cursor: pointer; transition: all 0.15s;
    }
    .pill:hover { border-color: var(--cyan); color: #fff; }
    .pill.active { background: rgba(56, 189, 248, 0.24); border-color: var(--cyan); color: #e0f2fe; }
    .pill.fpv.active { background: rgba(34, 197, 94, 0.26); border-color: var(--accent); color: #dcfce7; }

    .transport {
      position: fixed; bottom: 12px; left: 12px; right: 348px;
      display: flex; align-items: center; gap: 9px; padding: 9px 13px;
      background: var(--panel); backdrop-filter: blur(12px);
      border: 1px solid var(--border); border-radius: 11px;
      z-index: 10;
    }
    .tbtn {
      padding: 6px 11px; border-radius: 7px; border: 1px solid var(--border);
      background: rgba(30, 41, 59, 0.9); color: var(--text);
      font-size: 11.5px; font-weight: 600; cursor: pointer; white-space: nowrap;
    }
    .tbtn:hover { background: rgba(51, 65, 85, 0.95); }
    .tbtn.primary { background: #16a34a; border-color: #22c55e; color: #052e16; }
    .tbtn.primary:hover { background: #22c55e; }
    .scrubber { flex: 1; accent-color: var(--cyan); cursor: pointer; }
    .time-readout { font-family: var(--mono); font-size: 11px; color: var(--muted); min-width: 90px; text-align: right; }

    .sidebar {
      position: fixed; top: 12px; right: 12px; bottom: 12px; width: 324px;
      background: var(--panel); backdrop-filter: blur(14px);
      border: 1px solid var(--border); border-radius: 11px;
      padding: 11px; display: flex; flex-direction: column; gap: 9px;
      overflow-y: auto; z-index: 10;
    }
    .mode-switch { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }
    .mode-btn {
      padding: 7px; border-radius: 7px; border: 1px solid var(--border);
      background: rgba(15, 23, 42, 0.85); color: var(--muted);
      font-size: 11px; font-weight: 700; cursor: pointer;
    }
    .mode-btn.active { background: rgba(34, 197, 94, 0.22); border-color: var(--accent); color: #dcfce7; }

    .phase-card {
      background: rgba(15, 23, 42, 0.8); border: 1px solid var(--border);
      border-radius: 8px; padding: 9px;
    }
    .phase-title { font-size: 11.5px; font-weight: 700; color: var(--yellow); font-family: var(--mono); }
    .phase-sub { font-size: 11px; color: var(--muted); margin-top: 2px; }

    .joint-list { display: flex; flex-direction: column; gap: 6px; }
    .joint-item {
      background: rgba(15, 23, 42, 0.68); border: 1px solid rgba(148,163,184,0.16);
      border-radius: 7px; padding: 6px 8px;
    }
    .joint-head { display: flex; justify-content: space-between; align-items: center; font-size: 11px; }
    .joint-name { font-weight: 600; display: flex; align-items: center; gap: 6px; }
    .jdot { width: 8px; height: 8px; border-radius: 50%; display: inline-block; }
    .joint-val { font-family: var(--mono); font-weight: 700; font-size: 11px; }
    .joint-slider { width: 100%; margin-top: 3px; accent-color: var(--cyan); cursor: pointer; }
    .joint-hint { font-size: 10px; color: var(--muted); font-family: var(--mono); margin-top: 1px; }

    .telemetry {
      display: grid; grid-template-columns: repeat(3, 1fr); gap: 5px;
      background: rgba(15, 23, 42, 0.75); border: 1px solid var(--border);
      border-radius: 8px; padding: 7px; text-align: center;
    }
    .tel-lbl { font-size: 9.5px; color: var(--muted); font-family: var(--mono); }
    .tel-val { font-size: 12px; font-weight: 700; color: var(--cyan); font-family: var(--mono); margin-top: 1px; }

    .toggles { display: flex; flex-direction: column; gap: 5px; font-size: 11px; color: var(--muted); }
    .toggles label { display: flex; align-items: center; gap: 7px; cursor: pointer; }

    .hint-bar {
      position: fixed; left: 14px; bottom: 66px;
      background: rgba(15, 23, 42, 0.78); border: 1px solid var(--border);
      border-radius: 7px; padding: 4px 9px;
      font-size: 10.5px; font-family: var(--mono); color: #cbd5e1;
      pointer-events: none; z-index: 9;
    }
    .fpv-badge {
      position: fixed; left: 14px; top: 76px; display: none;
      background: rgba(22, 163, 74, 0.92); color: #052e16;
      font-family: var(--mono); font-size: 11px; font-weight: 800;
      padding: 5px 10px; border-radius: 6px; z-index: 10;
    }
    @media (max-width: 920px) {
      .topbar, .transport { right: 12px; }
      .sidebar { display: none; }
    }
  </style>
</head>
<body>
<div id="canvas-wrap"></div>
<div id="errBox"></div>

<div class="topbar">
  <div class="title-block">
    <h1>6-DOF ROBOT ARM (IC DAY ROI 109010009-1) &middot; STUDIO 3D</h1>
    <p>50.5cm Kit &bull; CH0: 0&deg;&rarr;180&deg; (Ro sau) &bull; Flipped-Up G6 Gripper + ESP32-CAM</p>
  </div>
  <div class="cam-pills">
    <button class="pill active" onclick="setCamPreset('iso', this)">3/4 T&#7893;ng th&#7875;</button>
    <button class="pill" onclick="setCamPreset('side', this)">M&#7863;t b&ecirc;n</button>
    <button class="pill" onclick="setCamPreset('top', this)">T&#7915; tr&ecirc;n xu&#7889;ng</button>
    <button class="pill" onclick="setCamPreset('gripper', this)">C&#7853;n c&#7843;nh Ng&agrave;m k&#7865;p</button>
    <button class="pill fpv" onclick="setCamPreset('fpv', this)">FPV ESP32-CAM</button>
    <button id="themeBtn" class="pill" onclick="toggleTheme()">Studio: S&aacute;ng</button>
  </div>
</div>

<div id="fpvBadge" class="fpv-badge">LIVE POV: ESP32-CAM OV2640 (MOUNTED ON TOP OF GRIPPER)</div>
<div class="hint-bar">Chu&#7897;t tr&aacute;i: Xoay 360&deg; &bull; Cu&#7897;n: Zoom &bull; Chu&#7897;t ph&#7843;i: K&eacute;o khung h&igrave;nh</div>

<div class="transport">
  <button id="playBtn" class="tbtn primary" onclick="togglePlay()">T&#7841;m d&#7915;ng</button>
  <button class="tbtn" onclick="replaySim()">Ch&#7841;y l&#7841;i</button>
  <button id="spdBtn" class="tbtn" onclick="cycleSpeed()">1.0x</button>
  <input id="scrubber" class="scrubber" type="range" min="0" max="1000" value="0" oninput="onScrub(this.value)">
  <span id="timeText" class="time-readout">0.00s / 21.00s</span>
</div>

<aside class="sidebar">
  <div class="mode-switch">
    <button id="btnAuto" class="mode-btn active" onclick="setMode('auto')">AUTO DEMO (0&deg;&rarr;180&deg;)</button>
    <button id="btnManual" class="mode-btn" onclick="setMode('manual')">TEST TH&#7910; C&Ocirc;NG</button>
  </div>

  <div class="phase-card">
    <div id="phaseTitle" class="phase-title">PHASE 1: HOME (DOI 3s)</div>
    <div id="phaseSub" class="phase-sub">Dung thang 90 deg, CH0 = 0 (huong cay)</div>
  </div>

  <div class="joint-list" id="jointList"></div>

  <div class="telemetry">
    <div><div class="tel-lbl">TIP X</div><div id="tipX" class="tel-val">0.0 cm</div></div>
    <div><div class="tel-lbl">TIP Y (CAO)</div><div id="tipY" class="tel-val">50.5 cm</div></div>
    <div><div class="tel-lbl">TIP Z</div><div id="tipZ" class="tel-val">0.0 cm</div></div>
  </div>

  <div class="toggles">
    <label><input type="checkbox" id="chkEnv" checked onchange="toggleEnv(this.checked)"> Hi&#7875;n th&#7883; C&acirc;y th&ocirc;ng &amp; R&#7893; sau (180&deg;)</label>
    <label><input type="checkbox" id="chkWire" checked onchange="toggleWires(this.checked)"> Hi&#7875;n th&#7883; D&acirc;y servo 3 m&agrave;u</label>
    <label><input type="checkbox" id="chkInvertGrip" onchange="setInvertGrip(this.checked)"> &#272;&#7843;o chi&#7873;u k&#7865;p CH5 (90&deg;=M&#7903; / 160&deg;=&#272;&oacute;ng)</label>
  </div>
</aside>

<script>
__THREE_JS_INLINE__
</script>
<script>
__ORBIT_JS_INLINE__
</script>
<script>
(() => {
  try {
    if (typeof THREE === "undefined") throw new Error("THREE.js failed to initialize.");

    // === 1. SCENE, RENDERER & PROCEDURAL STUDIO SOFTBOX ENVIRONMENT ===
    const wrap = document.getElementById("canvas-wrap");
    const scene = new THREE.Scene();
    let lightTheme = true;
    scene.background = new THREE.Color(0xd8e0ea);

    const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setSize(window.innerWidth, window.innerHeight);
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.12;
    renderer.outputEncoding = THREE.sRGBEncoding;
    wrap.appendChild(renderer.domElement);

    // Procedural Studio Softbox Environment Map -> makes silver tube & anodized black aluminum gleam!
    const pmrem = new THREE.PMREMGenerator(renderer);
    const envScene = new THREE.Scene();
    envScene.background = new THREE.Color(0x94a3b8);
    const addSoftbox = (x, y, z, w, h, d, hex) => {
      const m = new THREE.Mesh(
        new THREE.BoxGeometry(w, h, d),
        new THREE.MeshBasicMaterial({ color: hex })
      );
      m.position.set(x, y, z);
      envScene.add(m);
    };
    addSoftbox(0, 26, 0, 38, 1, 38, 0xffffff);     // bright overhead softbox
    addSoftbox(28, 12, 18, 1, 20, 26, 0xfff7ed);   // warm right fill panel
    addSoftbox(-28, 14, -14, 1, 20, 26, 0xe0f2fe); // cool left rim panel
    addSoftbox(0, 10, 30, 30, 16, 1, 0xf8fafc);    // front soft reflection
    addSoftbox(0, -14, 0, 50, 1, 50, 0x334155);    // studio floor bounce
    const envRT = pmrem.fromScene(envScene, 0.04);
    scene.environment = envRT.texture;
    pmrem.dispose();

    // Camera framed so full 50.5cm arm + front tree (+X) + rear basket (-X) all fit cleanly!
    const mainCam = new THREE.PerspectiveCamera(40, window.innerWidth / window.innerHeight, 0.5, 450);
    mainCam.position.set(14, 42, 92);

    const controls = new THREE.OrbitControls(mainCam, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.06;
    controls.target.set(8, 22, 0); // offset +X so tree isn't hidden under right sidebar
    controls.maxPolarAngle = Math.PI * 0.495;
    controls.minDistance = 10;
    controls.maxDistance = 180;
    controls.update();

    // Studio 3-point lighting
    const hemi = new THREE.HemisphereLight(0xffffff, 0x475569, 0.92);
    scene.add(hemi);

    const keyLight = new THREE.DirectionalLight(0xfffaf0, 1.35);
    keyLight.position.set(42, 78, 52);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.set(2048, 2048);
    keyLight.shadow.camera.near = 10;
    keyLight.shadow.camera.far = 200;
    const sd = 58;
    keyLight.shadow.camera.left = -sd; keyLight.shadow.camera.right = sd;
    keyLight.shadow.camera.top = sd; keyLight.shadow.camera.bottom = -sd;
    keyLight.shadow.bias = -0.0004;
    scene.add(keyLight);

    const rimLight = new THREE.DirectionalLight(0xbae6fd, 0.72);
    rimLight.position.set(-48, 44, -40);
    scene.add(rimLight);

    // === 2. PHOTOREALISTIC PBR MATERIALS ===
    function makeBrushedTexture(baseHex, streakHex) {
      const c = document.createElement("canvas");
      c.width = 256; c.height = 256;
      const ctx = c.getContext("2d");
      ctx.fillStyle = baseHex;
      ctx.fillRect(0, 0, 256, 256);
      ctx.strokeStyle = streakHex;
      ctx.globalAlpha = 0.16;
      for (let i = 0; i < 280; i++) {
        const y = Math.random() * 256;
        ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(256, y); ctx.stroke();
      }
      const tex = new THREE.CanvasTexture(c);
      tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
      return tex;
    }

    const matBlackAlu = new THREE.MeshStandardMaterial({
      color: 0x262b33, map: makeBrushedTexture("#272c35", "#4b5563"),
      metalness: 0.72, roughness: 0.36, envMapIntensity: 1.1
    });
    const matSilverTube = new THREE.MeshStandardMaterial({
      color: 0xf1f5f9, map: makeBrushedTexture("#e2e8f0", "#ffffff"),
      metalness: 0.95, roughness: 0.16, envMapIntensity: 1.35
    });
    const matSteelBolt = new THREE.MeshStandardMaterial({
      color: 0xe5e7eb, metalness: 0.92, roughness: 0.22, envMapIntensity: 1.2
    });
    const matRedWasher = new THREE.MeshStandardMaterial({
      color: 0xdc2626, metalness: 0.75, roughness: 0.28
    });
    const matServoBody = new THREE.MeshStandardMaterial({
      color: 0x1b1e24, metalness: 0.22, roughness: 0.52
    });
    const matPurpleLbl = new THREE.MeshStandardMaterial({ color: 0x9333ea, roughness: 0.42 });
    const matRedLbl = new THREE.MeshStandardMaterial({ color: 0xdc2626, roughness: 0.36 });
    const matPcbGreen = new THREE.MeshStandardMaterial({ color: 0x15803d, metalness: 0.2, roughness: 0.42 });
    const matRubber = new THREE.MeshStandardMaterial({ color: 0x111317, roughness: 0.92 });

    // Workbench floor + grid + reach ring
    const floorMatLight = new THREE.MeshStandardMaterial({ color: 0xcbd5e1, roughness: 0.80, metalness: 0.08 });
    const floorMatDark  = new THREE.MeshStandardMaterial({ color: 0x111722, roughness: 0.78, metalness: 0.15 });
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(280, 280), floorMatLight);
    floor.rotation.x = -Math.PI / 2;
    floor.receiveShadow = true;
    scene.add(floor);

    let grid = new THREE.GridHelper(130, 26, 0x64748b, 0x94a3b8);
    grid.position.y = 0.03;
    scene.add(grid);

    const reachRing = new THREE.Mesh(
      new THREE.RingGeometry(42.6, 43.2, 96),
      new THREE.MeshBasicMaterial({ color: 0x0284c7, side: THREE.DoubleSide, transparent: true, opacity: 0.38 })
    );
    reachRing.rotation.x = -Math.PI / 2;
    reachRing.position.y = 0.05;
    scene.add(reachRing);

    // === 3. REALISTIC MECHANICAL COMPONENT BUILDERS ===
    function makeBolt(r = 0.22, h = 0.20, redWasher = false) {
      const g = new THREE.Group();
      const head = new THREE.Mesh(new THREE.CylinderGeometry(r, r, h, 6), matSteelBolt);
      head.castShadow = true;
      g.add(head);
      if (redWasher) {
        const w = new THREE.Mesh(new THREE.CylinderGeometry(r * 1.6, r * 1.6, 0.08, 16), matRedWasher);
        w.position.y = -h * 0.45;
        g.add(w);
      }
      return g;
    }

    function makeServoHorn25T(r = 1.05, h = 0.28) {
      const g = new THREE.Group();
      const disc = new THREE.Mesh(new THREE.CylinderGeometry(r, r, h, 24), matSilverTube);
      disc.castShadow = true;
      g.add(disc);
      const center = makeBolt(0.24, 0.14);
      center.position.y = h * 0.55;
      g.add(center);
      for (let i = 0; i < 4; i++) {
        const a = (i / 4) * Math.PI * 2 + Math.PI / 4;
        const b = makeBolt(0.13, 0.12);
        b.position.set(Math.cos(a) * r * 0.65, h * 0.52, Math.sin(a) * r * 0.65);
        g.add(b);
      }
      return g;
    }

    function makeServo(labelMat, isDS3218 = false, withRedWashers = false) {
      const g = new THREE.Group();
      const body = new THREE.Mesh(new THREE.BoxGeometry(4.0, 4.0, 2.0), matServoBody);
      body.castShadow = true; body.receiveShadow = true;
      g.add(body);
      const tabs = new THREE.Mesh(new THREE.BoxGeometry(5.4, 0.35, 2.0), matServoBody);
      tabs.position.y = 0.9;
      g.add(tabs);
      if (isDS3218) {
        const band = new THREE.Mesh(
          new THREE.BoxGeometry(4.08, 1.6, 2.08),
          new THREE.MeshStandardMaterial({ color: 0x333842, metalness: 0.85, roughness: 0.25 })
        );
        g.add(band);
      }
      const l1 = new THREE.Mesh(new THREE.BoxGeometry(2.5, 1.15, 0.06), labelMat);
      l1.position.set(0, -0.3, 1.03);
      const l2 = l1.clone(); l2.position.z = -1.03;
      g.add(l1, l2);
      for (const sx of [-2.35, 2.35]) {
        for (const sz of [-0.55, 0.55]) {
          const b = makeBolt(0.16, 0.26, withRedWashers);
          b.position.set(sx, 1.15, sz);
          g.add(b);
        }
      }
      return g;
    }

    function makeRoundedPlate(width, height, depth) {
      const r = width * 0.5;
      const bodyH = Math.max(0.5, height - width);
      const sh = new THREE.Shape();
      sh.absarc(0, bodyH * 0.5, r, 0, Math.PI, false);
      sh.absarc(0, -bodyH * 0.5, r, Math.PI, Math.PI * 2, false);
      sh.closePath();
      // Weight-reduction / mounting holes along the plate
      for (const hy of [-bodyH * 0.32, 0, bodyH * 0.32]) {
        const hole = new THREE.Path();
        hole.absarc(0, hy, r * 0.26, 0, Math.PI * 2, true);
        sh.holes.push(hole);
      }
      const geom = new THREE.ExtrudeGeometry(sh, { depth: depth, bevelEnabled: true, bevelThickness: 0.05, bevelSize: 0.05, bevelSegments: 2 });
      geom.center();
      const mesh = new THREE.Mesh(geom, matBlackAlu);
      mesh.castShadow = true; mesh.receiveShadow = true;
      return mesh;
    }

    function makeSpurGear(radius, teeth, thickness) {
      const shape = new THREE.Shape();
      const step = (Math.PI * 2) / teeth;
      const rIn = radius * 0.78;
      const rOut = radius;
      for (let i = 0; i < teeth; i++) {
        const a0 = i * step;
        const a1 = a0 + step * 0.22;
        const a2 = a0 + step * 0.48;
        const a3 = a0 + step * 0.70;
        if (i === 0) shape.moveTo(Math.cos(a0) * rIn, Math.sin(a0) * rIn);
        else shape.lineTo(Math.cos(a0) * rIn, Math.sin(a0) * rIn);
        shape.lineTo(Math.cos(a1) * rOut, Math.sin(a1) * rOut);
        shape.lineTo(Math.cos(a2) * rOut, Math.sin(a2) * rOut);
        shape.lineTo(Math.cos(a3) * rIn, Math.sin(a3) * rIn);
      }
      shape.closePath();
      const centerHole = new THREE.Path();
      centerHole.absarc(0, 0, radius * 0.22, 0, Math.PI * 2, true);
      shape.holes.push(centerHole);
      const geom = new THREE.ExtrudeGeometry(shape, { depth: thickness, bevelEnabled: false });
      geom.center();
      const mesh = new THREE.Mesh(geom, matBlackAlu);
      mesh.castShadow = true;
      return mesh;
    }

    // === 4. BUILD EXACT IC DAY ROI 109010009-1 6-DOF ROBOT ARM ===
    const BASE_Y = 7.5, L1 = 10.5, L2 = 12.5, L3 = 8.5, L4 = 11.5;

    const armRoot = new THREE.Group();
    scene.add(armRoot);

    // Double-U anodized black base (9.0 x 8.4 cm) with red washers & perimeter bolts
    const basePlateBot = new THREE.Mesh(new THREE.BoxGeometry(9.0, 0.35, 8.4), matBlackAlu);
    basePlateBot.position.y = 0.18; basePlateBot.castShadow = true; basePlateBot.receiveShadow = true;
    armRoot.add(basePlateBot);
    const basePlateTop = new THREE.Mesh(new THREE.BoxGeometry(9.0, 0.35, 8.4), matBlackAlu);
    basePlateTop.position.y = 2.85; basePlateTop.castShadow = true;
    armRoot.add(basePlateTop);
    for (const sx of [-4.1, 4.1]) {
      const wall = new THREE.Mesh(new THREE.BoxGeometry(0.32, 2.65, 8.2), matBlackAlu);
      wall.position.set(sx, 1.5, 0); wall.castShadow = true;
      armRoot.add(wall);
      for (const sz of [-3.2, 0, 3.2]) {
        const b = makeBolt(0.22, 0.2, true);
        b.position.set(sx * 0.80, 3.08, sz);
        armRoot.add(b);
      }
    }
    const s0 = makeServo(matPurpleLbl, false, true);
    s0.position.set(0, 2.0, 0);
    armRoot.add(s0);

    // J0: BASE_YAW (CH0)
    const baseYawGroup = new THREE.Group();
    armRoot.add(baseYawGroup);

    const turntable = makeServoHorn25T(2.2, 0.45);
    turntable.position.y = 4.35;
    baseYawGroup.add(turntable);
    const u0Bot = new THREE.Mesh(new THREE.BoxGeometry(4.6, 0.38, 5.2), matBlackAlu);
    u0Bot.position.y = 4.82; u0Bot.castShadow = true;
    baseYawGroup.add(u0Bot);
    for (const sz of [-2.45, 2.45]) {
      const side = makeRoundedPlate(3.6, 4.2, 0.32);
      side.position.set(0, 6.45, sz);
      baseYawGroup.add(side);
    }

    // J1: SHOULDER_PITCH (CH1 at Y = 7.5 cm)
    const shoulderGroup = new THREE.Group();
    shoulderGroup.position.set(0, BASE_Y, 0);
    baseYawGroup.add(shoulderGroup);

    const s1 = makeServo(matRedLbl, true, false);
    s1.rotation.z = Math.PI / 2;
    s1.position.set(-1.7, 0.0, 0.0);
    shoulderGroup.add(s1);
    for (const sz of [-2.75, 2.75]) {
      const horn = makeServoHorn25T(1.15, 0.28);
      horn.rotation.x = sz > 0 ? Math.PI / 2 : -Math.PI / 2;
      horn.position.set(0, 0, sz);
      shoulderGroup.add(horn);
    }
    // Rounded-end dual parallel plates (L1 = 10.5 cm)
    for (const sz of [-1.95, 1.95]) {
      const plate = makeRoundedPlate(2.8, L1 + 1.8, 0.34);
      plate.position.set(0, L1 * 0.5, sz);
      shoulderGroup.add(plate);
    }
    const midBrace = new THREE.Mesh(new THREE.BoxGeometry(2.2, 0.5, 3.6), matBlackAlu);
    midBrace.position.set(0, L1 * 0.5, 0);
    shoulderGroup.add(midBrace);

    // J2: ELBOW_PITCH (CH2)
    const elbowGroup = new THREE.Group();
    elbowGroup.position.set(0, L1, 0);
    shoulderGroup.add(elbowGroup);

    const s2 = makeServo(matPurpleLbl, false, false);
    s2.position.set(0, 0.8, 0);
    elbowGroup.add(s2);
    for (const sz of [-2.25, 2.25]) {
      const h2 = makeServoHorn25T(1.0, 0.24);
      h2.rotation.x = sz > 0 ? Math.PI / 2 : -Math.PI / 2;
      h2.position.set(0, 0, sz);
      elbowGroup.add(h2);
    }
    // Machined silver 4-bolt flange collars + MIRROR-BRIGHT SILVER ALUMINUM TUBE (L2 = 12.5 cm)
    const colBot = makeServoHorn25T(1.45, 0.65);
    colBot.position.y = 3.1;
    elbowGroup.add(colBot);
    const aluTube = new THREE.Mesh(new THREE.CylinderGeometry(0.92, 0.92, L2 - 4.3, 36), matSilverTube);
    aluTube.position.y = 3.4 + (L2 - 4.3) * 0.5; aluTube.castShadow = true;
    elbowGroup.add(aluTube);
    const colTop = makeServoHorn25T(1.45, 0.65);
    colTop.position.y = L2 - 0.8;
    elbowGroup.add(colTop);

    // J3: WRIST_PITCH (CH3)
    const wristPitchGroup = new THREE.Group();
    wristPitchGroup.position.set(0, L2, 0);
    elbowGroup.add(wristPitchGroup);

    const s3 = makeServo(matPurpleLbl, false, false);
    s3.position.set(0, 0.8, 0);
    wristPitchGroup.add(s3);
    for (const sz of [-2.25, 2.25]) {
      const h3 = makeServoHorn25T(0.95, 0.24);
      h3.rotation.x = sz > 0 ? Math.PI / 2 : -Math.PI / 2;
      h3.position.set(0, 0, sz);
      wristPitchGroup.add(h3);
    }
    const wristBox = new THREE.Mesh(new THREE.BoxGeometry(3.5, 4.8, 3.8), matBlackAlu);
    wristBox.position.set(0, 4.9, 0); wristBox.castShadow = true;
    wristPitchGroup.add(wristBox);
    const s4 = makeServo(matPurpleLbl, false, false);
    s4.position.set(0, 5.2, 0);
    wristPitchGroup.add(s4);

    // J4: WRIST_ROLL (CH4 locked 90°)
    const wristRollGroup = new THREE.Group();
    wristRollGroup.position.set(0, L3, 0);
    wristPitchGroup.add(wristRollGroup);

    const wristHorn = makeServoHorn25T(1.45, 0.42);
    wristHorn.position.y = 0.0;
    wristRollGroup.add(wristHorn);

    // === J5: EXACT G6 55MM PARALLEL GRIPPER (CH5: 90°..160°) — FLIPPED UPSIDE-UP ===
    // Triangular central base hub
    const gripBase = new THREE.Mesh(new THREE.BoxGeometry(0.85, 2.4, 5.8), matBlackAlu);
    gripBase.position.set(0, 1.4, 0); gripBase.castShadow = true;
    wristRollGroup.add(gripBase);
    for (const bz of [-1.4, 0, 1.4]) {
      const b = makeBolt(0.16, 0.25);
      b.rotation.z = Math.PI / 2; b.position.set(0.5, 1.2, bz);
      wristRollGroup.add(b);
    }

    // Gripper Servo (CH5) FLIPPED ON TOP (-X local => TOP when reaching toward +X!)
    const s5 = makeServo(matPurpleLbl, false, false);
    s5.rotation.z = Math.PI / 2;
    s5.position.set(-2.1, 2.2, 0.2);
    wristRollGroup.add(s5);

    // Detailed ESP32-CAM AI-Thinker mounted on top of gripper servo
    const camModule = new THREE.Group();
    camModule.position.set(-3.75, 2.4, 0.2);
    const pcb = new THREE.Mesh(new THREE.BoxGeometry(0.32, 3.8, 2.7), matPcbGreen);
    pcb.castShadow = true;
    camModule.add(pcb);
    const rfCan = new THREE.Mesh(new THREE.BoxGeometry(0.24, 1.85, 1.65), matSilverTube);
    rfCan.position.set(-0.22, -0.45, 0);
    camModule.add(rfCan);
    const lensHousing = new THREE.Mesh(new THREE.BoxGeometry(0.82, 0.85, 0.85), matServoBody);
    lensHousing.position.set(-0.25, 1.7, 0);
    camModule.add(lensHousing);
    const lensGlass = new THREE.Mesh(
      new THREE.CylinderGeometry(0.32, 0.32, 0.24, 18),
      new THREE.MeshStandardMaterial({ color: 0x0ea5e9, metalness: 0.92, roughness: 0.08 })
    );
    lensGlass.position.set(-0.25, 2.15, 0);
    camModule.add(lensGlass);
    const flashLed = new THREE.Mesh(
      new THREE.BoxGeometry(0.18, 0.36, 0.36),
      new THREE.MeshBasicMaterial({ color: 0xfef08a })
    );
    flashLed.position.set(-0.22, 1.48, 0.88);
    camModule.add(flashLed);
    wristRollGroup.add(camModule);

    // Real First-Person ESP32-CAM PerspectiveCamera
    const espCam = new THREE.PerspectiveCamera(62, window.innerWidth / window.innerHeight, 0.5, 250);
    espCam.position.set(-4.0, 4.7, 0.2);
    espCam.up.set(-1, 0, 0);
    espCam.lookAt(-3.6, 35, 0.2);
    wristRollGroup.add(espCam);

    // 2 interlocking 16-tooth spur gears + true 4-bar parallel linkage
    const gearL = makeSpurGear(1.38, 16, 0.42);
    gearL.rotation.y = Math.PI / 2;
    gearL.position.set(0.28, 2.75, -1.28);
    wristRollGroup.add(gearL);

    const gearR = makeSpurGear(1.38, 16, 0.42);
    gearR.rotation.y = Math.PI / 2;
    gearR.position.set(0.28, 2.75, 1.28);
    wristRollGroup.add(gearR);

    // Driven gear crank bars + stabilizer links + parallel clamping fingers
    function makeCrankBar(len) {
      const m = new THREE.Mesh(new THREE.BoxGeometry(0.32, len, 0.52), matBlackAlu);
      m.position.y = len * 0.5; m.castShadow = true;
      const g = new THREE.Group(); g.add(m);
      return g;
    }
    const crankL = makeCrankBar(3.2); crankL.position.set(0.35, 2.75, -1.28); wristRollGroup.add(crankL);
    const crankR = makeCrankBar(3.2); crankR.position.set(0.35, 2.75,  1.28); wristRollGroup.add(crankR);
    const stabL  = makeCrankBar(3.2); stabL.position.set(0.05, 4.15, -0.75);  wristRollGroup.add(stabL);
    const stabR  = makeCrankBar(3.2); stabR.position.set(0.05, 4.15,  0.75);  wristRollGroup.add(stabR);

    function makeJawFinger(side) {
      const g = new THREE.Group();
      const arm = new THREE.Mesh(new THREE.BoxGeometry(0.45, 4.8, 0.62), matBlackAlu);
      arm.position.set(0, 2.4, 0); arm.castShadow = true;
      g.add(arm);
      const pad = new THREE.Mesh(new THREE.BoxGeometry(0.52, 3.2, 0.24), matRubber);
      pad.position.set(0, 3.1, -side * 0.34);
      g.add(pad);
      const pin = makeBolt(0.16, 0.55);
      pin.rotation.z = Math.PI / 2; pin.position.set(0.1, 0.3, 0);
      g.add(pin);
      return g;
    }
    const jawL = makeJawFinger(-1);
    const jawR = makeJawFinger(1);
    wristRollGroup.add(jawL, jawR);

    const graspAnchor = new THREE.Object3D();
    graspAnchor.position.set(0, 8.2, 0);
    wristRollGroup.add(graspAnchor);

    const tipAnchor = new THREE.Object3D();
    tipAnchor.position.set(0, L4, 0);
    wristRollGroup.add(tipAnchor);

    // === 5. EXTERNAL 3-COLOR SERVO WIRE HARNESS (routed outside brackets, never piercing tube) ===
    const wireColors = [0x92400e, 0xdc2626, 0xf97316];
    const wireMeshes = [null, null, null];
    const wireGroup = new THREE.Group();
    scene.add(wireGroup);

    function updateWires() {
      const ptsLocal = [
        [armRoot, new THREE.Vector3(-1.5, 2.4, 2.6)],
        [shoulderGroup, new THREE.Vector3(-1.6, 1.5, 2.6)],
        [shoulderGroup, new THREE.Vector3(-1.4, 6.5, 2.4)],
        [elbowGroup, new THREE.Vector3(-1.5, 2.2, 2.2)],
        [elbowGroup, new THREE.Vector3(-1.3, 7.5, 1.4)],
        [wristPitchGroup, new THREE.Vector3(-1.6, 2.0, 2.1)],
        [wristRollGroup, new THREE.Vector3(-1.8, 1.6, 1.5)],
      ];
      for (let w = 0; w < 3; w++) {
        if (wireMeshes[w]) {
          wireGroup.remove(wireMeshes[w]);
          wireMeshes[w].geometry.dispose();
        }
        const offset = (w - 1) * 0.16;
        const worldPts = ptsLocal.map(([obj, v]) => {
          const p = v.clone();
          p.z += offset;
          return obj.localToWorld(p);
        });
        const curve = new THREE.CatmullRomCurve3(worldPts);
        const geom = new THREE.TubeGeometry(curve, 26, 0.08, 6, false);
        wireMeshes[w] = new THREE.Mesh(geom, new THREE.MeshStandardMaterial({ color: wireColors[w], roughness: 0.6 }));
        wireGroup.add(wireMeshes[w]);
      }
    }

    // === 6. REALISTIC ENVIRONMENT: FROSTED PINE TREE, 3 FRUITS & REAR BASKET ===
    const envGroup = new THREE.Group();
    scene.add(envGroup);

    let invertGrip = false;
    function setArmAngles(a) {
      baseYawGroup.rotation.y = THREE.MathUtils.degToRad(a[0]);
      shoulderGroup.rotation.z = -THREE.MathUtils.degToRad(a[1] - 90);
      elbowGroup.rotation.z = -THREE.MathUtils.degToRad(a[2] - 90);
      wristPitchGroup.rotation.z = -THREE.MathUtils.degToRad(a[3] - 90);
      wristRollGroup.rotation.y = THREE.MathUtils.degToRad(a[4] - 90);

      const gAng = THREE.MathUtils.clamp(a[5], 90, 160);
      const rawFrac = (gAng - 90) / 70;
      const openFrac = invertGrip ? (1.0 - rawFrac) : rawFrac;

      // Kinematic 4-bar parallel linkage: crank angle sweeps 10°..56°
      const crankAng = THREE.MathUtils.degToRad(10 + openFrac * 46);
      gearL.rotation.x = openFrac * 0.85;
      gearR.rotation.x = -openFrac * 0.85 + (Math.PI / 16);
      crankL.rotation.x = -crankAng;
      crankR.rotation.x =  crankAng;
      stabL.rotation.x  = -crankAng;
      stabR.rotation.x  =  crankAng;

      const tipY = 2.75 + 3.2 * Math.cos(crankAng);
      const tipZ = 1.28 + 3.2 * Math.sin(crankAng);
      jawL.position.set(0.2, tipY, -tipZ * 0.82);
      jawR.position.set(0.2, tipY,  tipZ * 0.82);
      armRoot.updateMatrixWorld(true);
    }

    const HOME       = [0,   90,  90,  90, 90,  90];
    const APPROACH   = [0,  108, 112, 140, 90, 155];
    const GRASP      = [0,  108, 112, 140, 90, 105];
    const PULL_DOWN  = [0,  114, 122, 124, 90, 105];
    const LIFT_COMP  = [0,   94,  96, 102, 90, 105];
    const YAW_BACK   = [180, 94,  96, 102, 90, 105];
    const DROP_POSE  = [180, 106, 118, 146, 90, 105];
    const RELEASE    = [180, 106, 118, 146, 90, 155];
    const RAISE_BACK = [180, 90,  90,  90, 90,  90];

    setArmAngles(APPROACH);
    const fruitHomePos = new THREE.Vector3();
    graspAnchor.getWorldPosition(fruitHomePos);

    setArmAngles(DROP_POSE);
    const dropWorldPos = new THREE.Vector3();
    graspAnchor.getWorldPosition(dropWorldPos);

    // Pine tree at +X
    const treeX = fruitHomePos.x + 15.5;
    const trunk = new THREE.Mesh(
      new THREE.CylinderGeometry(1.8, 2.6, 48, 14),
      new THREE.MeshStandardMaterial({ color: 0x4b3621, roughness: 0.9 })
    );
    trunk.position.set(treeX, 24, 0); trunk.castShadow = true;
    envGroup.add(trunk);

    const pineMat1 = new THREE.MeshStandardMaterial({ color: 0x1e4d2b, roughness: 0.82 });
    const pineMat2 = new THREE.MeshStandardMaterial({ color: 0x266337, roughness: 0.78 });
    const snowMat  = new THREE.MeshStandardMaterial({ color: 0xf1f5f9, roughness: 0.65 });
    [
      [16, 16, 18, pineMat1],
      [27, 13.5, 16, pineMat2],
      [37, 10.5, 14, pineMat1],
      [46, 7.2, 11, pineMat2],
    ].forEach(([y, r, h, m]) => {
      const cone = new THREE.Mesh(new THREE.ConeGeometry(r, h, 18), m);
      cone.position.set(treeX, y, 0); cone.castShadow = true; cone.receiveShadow = true;
      envGroup.add(cone);
      const rim = new THREE.Mesh(new THREE.TorusGeometry(r * 0.85, 0.25, 6, 18), snowMat);
      rim.rotation.x = Math.PI / 2; rim.position.set(treeX, y - h * 0.42, 0);
      envGroup.add(rim);
    });

    const berryMat = new THREE.MeshStandardMaterial({ color: 0xdc2626, roughness: 0.22, metalness: 0.1 });
    [[treeX - 11.5, 22, 5.2], [treeX - 10.8, 22.8, 4.6], [treeX - 10.2, 31, -5.5], [treeX - 9.6, 31.6, -4.8]].forEach(([bx, by, bz]) => {
      const b = new THREE.Mesh(new THREE.SphereGeometry(0.62, 12, 12), berryMat);
      b.position.set(bx, by, bz);
      envGroup.add(b);
    });

    function makePersimmon() {
      const g = new THREE.Group();
      const body = new THREE.Mesh(
        new THREE.SphereGeometry(1.9, 24, 18),
        new THREE.MeshStandardMaterial({ color: 0xf97316, roughness: 0.20, metalness: 0.05 })
      );
      body.scale.set(1.0, 0.84, 1.0); body.castShadow = true;
      g.add(body);
      const bottom = new THREE.Mesh(
        new THREE.SphereGeometry(1.75, 20, 14, 0, Math.PI * 2, Math.PI * 0.45, Math.PI * 0.55),
        new THREE.MeshStandardMaterial({ color: 0xea3c12, roughness: 0.18 })
      );
      bottom.scale.set(1.02, 0.86, 1.02);
      g.add(bottom);
      const leafMat = new THREE.MeshStandardMaterial({ color: 0x22c55e, roughness: 0.55 });
      for (let i = 0; i < 5; i++) {
        const a = (i / 5) * Math.PI * 2;
        const leaf = new THREE.Mesh(new THREE.ConeGeometry(0.45, 1.25, 6), leafMat);
        leaf.position.set(Math.cos(a) * 0.65, 1.55, Math.sin(a) * 0.65);
        leaf.rotation.z = -Math.cos(a) * 1.15;
        leaf.rotation.x = Math.sin(a) * 1.15;
        g.add(leaf);
      }
      return g;
    }

    function makeMango() {
      const m = new THREE.Mesh(
        new THREE.SphereGeometry(1.45, 20, 16),
        new THREE.MeshStandardMaterial({ color: 0xfacc15, roughness: 0.22 })
      );
      m.scale.set(0.9, 1.55, 0.85); m.castShadow = true;
      return m;
    }

    function makePumpkin() {
      const g = new THREE.Group();
      const pMat = new THREE.MeshStandardMaterial({ color: 0xf97316, roughness: 0.24 });
      for (let i = 0; i < 8; i++) {
        const a = (i / 8) * Math.PI * 2;
        const lobe = new THREE.Mesh(new THREE.SphereGeometry(1.15, 14, 12), pMat);
        lobe.scale.set(0.75, 1.0, 0.75);
        lobe.position.set(Math.cos(a) * 0.95, 0, Math.sin(a) * 0.95);
        lobe.castShadow = true;
        g.add(lobe);
      }
      return g;
    }

    const targetFruit = makePersimmon();
    targetFruit.position.copy(fruitHomePos);
    scene.add(targetFruit);

    const cordMat = new THREE.MeshStandardMaterial({ color: 0x0ea5e9, roughness: 0.45 });
    const cordUpper = new THREE.Mesh(new THREE.CylinderGeometry(0.10, 0.10, 5.2, 8), cordMat);
    cordUpper.position.set(fruitHomePos.x, fruitHomePos.y + 7.2, fruitHomePos.z);
    envGroup.add(cordUpper);
    const coupler = new THREE.Mesh(
      new THREE.CylinderGeometry(0.45, 0.45, 1.6, 14),
      new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.65, roughness: 0.30 })
    );
    coupler.position.set(fruitHomePos.x, fruitHomePos.y + 4.3, fruitHomePos.z);
    envGroup.add(coupler);
    const cordLower = new THREE.Mesh(new THREE.CylinderGeometry(0.10, 0.10, 2.7, 8), cordMat);
    cordLower.position.set(fruitHomePos.x, fruitHomePos.y + 2.4, fruitHomePos.z);
    envGroup.add(cordLower);

    const decMango = makeMango();
    decMango.position.set(fruitHomePos.x + 3.5, fruitHomePos.y + 7.0, 9.5);
    envGroup.add(decMango);
    const decPumpkin = makePumpkin();
    decPumpkin.position.set(fruitHomePos.x + 3.0, fruitHomePos.y - 3.5, -9.5);
    envGroup.add(decPumpkin);

    // Rear Storage Basket at -X (CH0 = 180°)
    const basketGroup = new THREE.Group();
    basketGroup.position.set(dropWorldPos.x, 0, dropWorldPos.z);
    const bMat = new THREE.MeshStandardMaterial({ color: 0x1e3a5f, roughness: 0.45, metalness: 0.25, transparent: true, opacity: 0.85 });
    const bRimMat = new THREE.MeshStandardMaterial({ color: 0x0284c7, roughness: 0.32, metalness: 0.45 });
    const bw = 15, bd = 15, bh = 11;
    const bFloor = new THREE.Mesh(new THREE.BoxGeometry(bw, 0.6, bd), bMat);
    bFloor.position.y = 0.3; bFloor.receiveShadow = true;
    basketGroup.add(bFloor);
    [
      [0, bh / 2, -bd / 2, bw, bh, 0.5],
      [0, bh / 2,  bd / 2, bw, bh, 0.5],
      [-bw / 2, bh / 2, 0, 0.5, bh, bd],
      [ bw / 2, bh / 2, 0, 0.5, bh, bd],
    ].forEach(([x, y, z, sx, sy, sz]) => {
      const w = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), bMat);
      w.position.set(x, y, z); w.castShadow = true; w.receiveShadow = true;
      basketGroup.add(w);
    });
    [
      [0, bh, -bd / 2, bw + 0.6, 0.55, 0.7],
      [0, bh,  bd / 2, bw + 0.6, 0.55, 0.7],
      [-bw / 2, bh, 0, 0.7, 0.55, bd + 0.6],
      [ bw / 2, bh, 0, 0.7, 0.55, bd + 0.6],
    ].forEach(([x, y, z, sx, sy, sz]) => {
      const r = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), bRimMat);
      r.position.set(x, y, z); basketGroup.add(r);
    });
    envGroup.add(basketGroup);

    // === 7. UI SLIDERS & ANIMATION TIMELINE ===
    const JOINT_META = [
      { name: "CH0 | J0 BASE_YAW",       min: 0,  max: 180, color: "#c084fc", hint: "0\u00b0=C\u00e2y \u2192 180\u00b0=R\u1ed5 sau" },
      { name: "CH1 | J1 SHOULDER_PITCH", min: 0,  max: 180, color: "#ef4444", hint: "Servo \u0111\u1ecf DS3218 | 90\u00b0=\u0111\u1ee9ng" },
      { name: "CH2 | J2 ELBOW_PITCH",    min: 0,  max: 180, color: "#c084fc", hint: "\u1ed0ng nh\u00f4m b\u1ea1c | 90\u00b0=\u0111\u1ee9ng" },
      { name: "CH3 | J3 WRIST_PITCH",    min: 0,  max: 180, color: "#c084fc", hint: "C\u1ed5 tay g\u1eadp | 90\u00b0=\u0111\u1ee9ng" },
      { name: "CH4 | J4 WRIST_ROLL",     min: 0,  max: 180, color: "#94a3b8", hint: "Kh\u00f3a c\u1ed1 \u0111\u1ecbnh 90\u00b0" },
      { name: "CH5 | J5 GRIPPER",        min: 90, max: 160, color: "#22c55e", hint: "Gi\u1edbi h\u1ea1n an to\u00e0n [90\u00b0..160\u00b0]" },
    ];

    const jointListEl = document.getElementById("jointList");
    const sliders = [], valEls = [];
    JOINT_META.forEach((m, i) => {
      const div = document.createElement("div");
      div.className = "joint-item";
      div.innerHTML = `
        <div class="joint-head">
          <span class="joint-name"><span class="jdot" style="background:${m.color}"></span>${m.name}</span>
          <span id="jv${i}" class="joint-val" style="color:${m.color}">${HOME[i].toFixed(1)}&deg;</span>
        </div>
        <input id="js${i}" class="joint-slider" type="range" min="${m.min}" max="${m.max}" step="0.5" value="${HOME[i]}">
        <div class="joint-hint">${m.hint}</div>`;
      jointListEl.appendChild(div);
      const sl = div.querySelector(`#js${i}`);
      sl.addEventListener("input", () => {
        if (mode !== "manual") setMode("manual");
        curAngles[i] = parseFloat(sl.value);
      });
      sliders.push(sl);
      valEls.push(div.querySelector(`#jv${i}`));
    });

    const SEGMENTS = [
      ["PHASE 1: HOME (\u0110\u1ee2I 3s)",          "\u0110\u1ee9ng th\u1eb3ng 90\u00b0, CH0 = 0\u00b0 h\u01b0\u1edbng c\u00e2y", 3.0, HOME,       HOME,       "attached"],
      ["PHASE 2: V\u01af\u01a0N T\u1edaI & M\u1ede K\u1eb8P", "Servo k\u1eb9p + ESP32-CAM \u1edf TR\u00caN, CH5 \u2192 155\u00b0", 2.6, HOME,       APPROACH,   "attached"],
      ["PHASE 3: K\u1eb8P TR\u00c1I (GRASP)",       "\u0110\u00f3ng m\u01b0\u1ee3t CH5: 155\u00b0 \u2192 105\u00b0",         1.2, APPROACH,   GRASP,      "attached"],
      ["PHASE 4: K\u00c9O XU\u1ed0NG T\u00c1CH KH\u1edaP", "T\u00e1ch kh\u1edbp x\u00e1m tr\u00ean d\u00e2y xanh",          1.4, GRASP,      PULL_DOWN,  "held"],
      ["PHASE 5: N\u00c2NG G\u1eccN CHU\u1ea8N B\u1eca XOAY", "Thu g\u1ea7n tr\u1ee5c \u0111\u1ee9ng gi\u1ea3m qu\u00e1n t\u00ednh", 2.0, PULL_DOWN,  LIFT_COMP,  "held"],
      ["PHASE 6: XOAY \u0110\u1ebe CH0: 0\u00b0 \u2192 180\u00b0", "Quay ch\u1eadm ~47\u00b0/s ra r\u1ed5 ph\u00eda sau",  3.8, LIFT_COMP,  YAW_BACK,   "held"],
      ["PHASE 7: V\u01af\u01a0N RA R\u1ed4 SAU",    "\u0110\u01b0a tr\u00e1i ngay tr\u00ean mi\u1ec7ng r\u1ed5 (-X)",       1.6, YAW_BACK,   DROP_POSE,  "held"],
      ["PHASE 7: TH\u1ea2 TR\u00c1I V\u00c0O R\u1ed4", "M\u1edf CH5 \u2192 155\u00b0, tr\u00e1i r\u01a1i v\u00e0o r\u1ed5", 1.2, DROP_POSE,  RELEASE,    "falling"],
      ["PHASE 8: THU V\u1ec0 TR\u1ee4C \u0110\u1ee8NG", "\u0110\u00f3ng CH5 \u2192 90\u00b0, n\u00e2ng th\u1eb3ng \u0111\u1ee9ng", 1.6, RELEASE,    RAISE_BACK, "in_basket"],
      ["PHASE 8: XOAY CH0: 180\u00b0 \u2192 0\u00b0", "Tr\u1ea3 ch\u1eadm \u0111\u1ebf CH0 v\u1ec1 Home 0\u00b0",          2.6, RAISE_BACK, HOME,       "in_basket"],
    ];
    const TOTAL_DUR = SEGMENTS.reduce((acc, s) => acc + s[2], 0);

    let mode = "auto";
    let playing = true;
    let speedMul = 1.0;
    let simTime = 0.0;
    let curAngles = [...HOME];
    let activeCam = mainCam;

    function easeInOut(t) {
      t = Math.max(0, Math.min(1, t));
      return t * t * (3 - 2 * t);
    }

    window.setInvertGrip = (v) => { invertGrip = v; };
    window.togglePlay = () => {
      playing = !playing;
      document.getElementById("playBtn").textContent = playing ? "T\u1ea1m d\u1eebng" : "Ti\u1ebfp t\u1ee5c";
    };
    window.replaySim = () => {
      setMode("auto"); simTime = 0; playing = true;
      document.getElementById("playBtn").textContent = "T\u1ea1m d\u1eebng";
    };
    const SPEEDS = [0.5, 1.0, 1.5];
    let spdIdx = 1;
    window.cycleSpeed = () => {
      spdIdx = (spdIdx + 1) % SPEEDS.length;
      speedMul = SPEEDS[spdIdx];
      document.getElementById("spdBtn").textContent = speedMul.toFixed(1) + "x";
    };
    window.onScrub = (v) => {
      if (mode !== "auto") setMode("auto");
      simTime = (parseFloat(v) / 1000) * TOTAL_DUR;
    };
    window.setMode = (m) => {
      mode = m;
      document.getElementById("btnAuto").classList.toggle("active", m === "auto");
      document.getElementById("btnManual").classList.toggle("active", m === "manual");
      if (m === "manual") {
        document.getElementById("phaseTitle").textContent = "CH\u1ebe \u0110\u1ed8 TEST TH\u1ee6 C\u00d4NG";
        document.getElementById("phaseSub").textContent = "K\u00e9o thanh tr\u01b0\u1ee3t CH0..CH5 \u0111\u1ec3 ki\u1ec3m tra t\u1eebng kh\u1edbp";
      }
    };
    window.toggleEnv = (on) => { envGroup.visible = on; targetFruit.visible = on; };
    window.toggleWires = (on) => { wireGroup.visible = on; };
    window.toggleTheme = () => {
      lightTheme = !lightTheme;
      scene.background = new THREE.Color(lightTheme ? 0xd8e0ea : 0x0d1219);
      floor.material = lightTheme ? floorMatLight : floorMatDark;
      scene.remove(grid);
      grid = new THREE.GridHelper(130, 26, lightTheme ? 0x64748b : 0x334155, lightTheme ? 0x94a3b8 : 0x1e293b);
      grid.position.y = 0.03;
      scene.add(grid);
      document.getElementById("themeBtn").textContent = lightTheme ? "Studio: S\u00e1ng" : "Studio: T\u1ed1i";
    };

    window.setCamPreset = (preset, btn) => {
      document.querySelectorAll(".cam-pills .pill:not(#themeBtn)").forEach(p => p.classList.remove("active"));
      if (btn) btn.classList.add("active");
      const fpvBadge = document.getElementById("fpvBadge");
      if (preset === "fpv") {
        activeCam = espCam;
        controls.enabled = false;
        fpvBadge.style.display = "block";
        return;
      }
      activeCam = mainCam;
      controls.enabled = true;
      fpvBadge.style.display = "none";
      if (preset === "iso") {
        mainCam.position.set(14, 42, 92); controls.target.set(8, 22, 0);
      } else if (preset === "side") {
        mainCam.position.set(6, 26, 98); controls.target.set(6, 22, 0);
      } else if (preset === "top") {
        mainCam.position.set(4, 110, 12); controls.target.set(4, 12, 0);
      } else if (preset === "gripper") {
        const p = new THREE.Vector3(); graspAnchor.getWorldPosition(p);
        mainCam.position.set(p.x + 12, p.y + 8, p.z + 18);
        controls.target.copy(p);
      }
      controls.update();
    };

    window.addEventListener("resize", () => {
      const aspect = window.innerWidth / window.innerHeight;
      mainCam.aspect = aspect; mainCam.updateProjectionMatrix();
      espCam.aspect = aspect; espCam.updateProjectionMatrix();
      renderer.setSize(window.innerWidth, window.innerHeight);
    });

    // === 8. MAIN ANIMATION LOOP ===
    let lastTs = performance.now();
    const tmpTip = new THREE.Vector3();
    const tmpGrasp = new THREE.Vector3();

    function animate(now) {
      requestAnimationFrame(animate);
      const dt = Math.min(0.05, (now - lastTs) / 1000);
      lastTs = now;

      let fstate = "attached";
      let segT = 0;

      if (mode === "auto") {
        if (playing) simTime = (simTime + dt * speedMul) % TOTAL_DUR;
        let acc = 0;
        for (const seg of SEGMENTS) {
          if (simTime <= acc + seg[2] || seg === SEGMENTS[SEGMENTS.length - 1]) {
            segT = Math.max(0, Math.min(1, (simTime - acc) / seg[2]));
            const te = easeInOut(segT);
            for (let i = 0; i < 6; i++) curAngles[i] = seg[3][i] + (seg[4][i] - seg[3][i]) * te;
            document.getElementById("phaseTitle").textContent = seg[0];
            document.getElementById("phaseSub").textContent = seg[1];
            fstate = seg[5];
            break;
          }
          acc += seg[2];
        }
        document.getElementById("scrubber").value = Math.round((simTime / TOTAL_DUR) * 1000);
        document.getElementById("timeText").textContent = `${simTime.toFixed(2)}s / ${TOTAL_DUR.toFixed(2)}s`;
      }

      setArmAngles(curAngles);
      updateWires();

      graspAnchor.getWorldPosition(tmpGrasp);
      if (mode === "manual" || fstate === "attached") {
        targetFruit.position.copy(fruitHomePos);
        cordLower.visible = true;
      } else if (fstate === "held") {
        targetFruit.position.copy(tmpGrasp);
        cordLower.visible = false;
      } else if (fstate === "falling") {
        const ft = Math.min(1, segT / 0.72);
        targetFruit.position.set(
          dropWorldPos.x,
          dropWorldPos.y - (dropWorldPos.y - 2.3) * (ft * ft),
          dropWorldPos.z
        );
        cordLower.visible = false;
      } else {
        targetFruit.position.set(dropWorldPos.x, 2.3, dropWorldPos.z);
        cordLower.visible = false;
      }

      for (let i = 0; i < 6; i++) {
        sliders[i].value = curAngles[i];
        valEls[i].textContent = `${curAngles[i].toFixed(1)}\u00b0`;
      }
      tipAnchor.getWorldPosition(tmpTip);
      document.getElementById("tipX").textContent = `${tmpTip.x.toFixed(1)} cm`;
      document.getElementById("tipY").textContent = `${tmpTip.y.toFixed(1)} cm`;
      document.getElementById("tipZ").textContent = `${tmpTip.z.toFixed(1)} cm`;

      if (controls.enabled) controls.update();
      renderer.render(scene, activeCam);
    }

    requestAnimationFrame(animate);
  } catch (err) {
    const box = document.getElementById("errBox");
    box.style.display = "block";
    box.textContent = "LOI KHOI TAO 3D:\n" + (err && err.stack ? err.stack : String(err));
  }
})();
</script>
</body>
</html>
"""

html = TEMPLATE.replace("__THREE_JS_INLINE__", THREE_JS).replace("__ORBIT_JS_INLINE__", ORBIT_JS)
OUT_HTML.write_text(html, encoding="utf-8")
print(f"Generated standalone 3D viewer: {OUT_HTML} ({OUT_HTML.stat().st_size / 1024:.1f} KB)")
