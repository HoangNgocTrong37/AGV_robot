#!/usr/bin/env python3
"""
Interactive ROS 1 Navigation Web Dashboard for AGV (AMCL + move_base + DWA).
Features:
  - Live /map, /scan, AMCL /particlecloud, Robot pose (map -> base_link)
  - Live Global Path (/move_base/GlobalPlanner/plan) & Local DWA Trajectory (/move_base/DWAPlannerROS/local_plan)
  - Click-and-drag on map to send 2D Nav Goal (/move_base_simple/goal)
  - Click-and-drag on map to set 2D Pose Estimate (/initialpose)
  - Cancel Goal / Emergency STOP (/move_base/cancel + zero /cmd_vel)
  - Manual WASD / Arrow teleop fallback
"""

import base64
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rospy
import tf
from actionlib_msgs.msg import GoalID, GoalStatusArray
from geometry_msgs.msg import PoseArray, PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import BatteryState, LaserScan

STATUS_TEXT = {
    0: "PENDING",
    1: "ACTIVE (Đang bám quỹ đạo)",
    2: "PREEMPTED (Đã hủy)",
    3: "SUCCEEDED (Đã tới đích!)",
    4: "ABORTED (Bị chặn / Không tìm thấy đường)",
    5: "REJECTED",
    6: "PREEMPTING",
    7: "RECALLING",
    8: "RECALLED",
    9: "LOST",
}

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>AGV ROS 1 Navigation — Chọn điểm & Bám quỹ đạo</title>
<style>
  * { box-sizing: border-box; font-family: system-ui, -apple-system, sans-serif; }
  body { margin: 0; background: #0f172a; color: #e2e8f0; display: flex; flex-direction: column; height: 100vh; }
  header { padding: 10px 16px; background: #1e293b; border-bottom: 1px solid #334155; display: flex; flex-wrap: wrap; gap: 10px; align-items: center; justify-content: space-between; }
  .stats { display: flex; gap: 10px; font-size: 13px; flex-wrap: wrap; }
  .pill { background: #0f172a; padding: 4px 10px; border-radius: 6px; border: 1px solid #334155; }
  .pill.active { border-color: #22c55e; color: #86efac; }
  .pill.warn { border-color: #f59e0b; color: #fcd34d; }
  main { flex: 1; display: flex; min-height: 0; }
  #canvasWrap { flex: 1; position: relative; background: #020617; overflow: hidden; cursor: crosshair; }
  canvas { width: 100%; height: 100%; display: block; }
  aside { width: 295px; background: #1e293b; border-left: 1px solid #334155; padding: 14px; display: flex; flex-direction: column; gap: 13px; overflow-y: auto; }
  h3 { margin: 0 0 6px; font-size: 13px; color: #94a3b8; text-transform: uppercase; letter-spacing: .04em; }
  .mode-row { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
  button { background: #334155; color: #f8fafc; border: 1px solid #475569; border-radius: 8px; padding: 10px 8px; font-size: 13px; font-weight: 600; cursor: pointer; user-select: none; }
  button:hover { background: #475569; }
  button.selected-goal { background: #9333ea; border-color: #d8b4fe; }
  button.selected-pose { background: #0284c7; border-color: #7dd3fc; }
  button.stop { background: #dc2626; border-color: #f87171; width: 100%; padding: 12px; font-size: 15px; }
  button.stop:hover { background: #b91c1c; }
  .dpad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; }
  .legend { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; font-size: 12px; color: #cbd5e1; }
  .dot { display: inline-block; width: 10px; height: 10px; border-radius: 50%; margin-right: 6px; vertical-align: middle; }
  #msg { font-size: 12px; color: #38bdf8; min-height: 28px; word-break: break-word; }
  .hint { font-size: 12px; color: #94a3b8; line-height: 1.45; }
  label.chk { display: flex; align-items: center; gap: 8px; font-size: 13px; cursor: pointer; }
</style>
</head>
<body>
<header>
  <strong>AGV ROS 1 Navigation — AMCL + GlobalPlanner + DWA</strong>
  <div class="stats">
    <span class="pill" id="stNav">Trạng thái: IDLE</span>
    <span class="pill" id="stPose">Pose: --</span>
    <span class="pill" id="stBatt">Pin: --</span>
    <span class="pill" id="stZoom">Zoom: 100%</span>
  </div>
</header>
<main>
  <div id="canvasWrap"><canvas id="mapCanvas"></canvas></div>
  <aside>
    <div>
      <h3>Chế độ click trên bản đồ</h3>
      <div class="mode-row">
        <button id="btnModeGoal" class="selected-goal" onclick="setMode('goal')">🎯 2D Nav Goal</button>
        <button id="btnModePose" onclick="setMode('pose')">📍 2D Pose Est.</button>
      </div>
      <div style="margin-top:8px;">
        <button class="stop" onclick="cancelAndStop()">⛔ HỦY ĐÍCH / DỪNG KHẨN CẤP</button>
      </div>
      <div id="msg" style="margin-top:6px;">Click (hoặc kéo chuột chọn hướng) trên bản đồ để đặt đích.</div>
    </div>

    <div>
      <h3>Hiển thị</h3>
      <label class="chk"><input type="checkbox" id="chkFollow"> Tự bám theo xe (tắt để kéo xem map)</label>
      <div class="legend" style="margin-top:8px;">
        <span><i class="dot" style="background:#22c55e"></i>Quỹ đạo toàn cục</span>
        <span><i class="dot" style="background:#facc15"></i>Quỹ đạo DWA</span>
        <span><i class="dot" style="background:#f43f5e"></i>Tia Lidar</span>
        <span><i class="dot" style="background:#e879f9"></i>Điểm đích</span>
        <span><i class="dot" style="background:#38bdf8"></i>Vị trí xe</span>
        <span><i class="dot" style="background:#a855f7"></i>Vùng né vật cản</span>
      </div>
    </div>

    <div>
      <h3>Lái tay (WASD / Mũi tên)</h3>
      <div class="dpad">
        <div></div>
        <button onmousedown="startMove(1,0)" onmouseup="stopMove()" onmouseleave="stopMove()" ontouchstart="startMove(1,0);return false" ontouchend="stopMove()">▲ W</button>
        <div></div>
        <button onmousedown="startMove(0,1)" onmouseup="stopMove()" onmouseleave="stopMove()" ontouchstart="startMove(0,1);return false" ontouchend="stopMove()">◀ A</button>
        <button onclick="centerOnRobot()" title="Căn giữa vào xe">⌖</button>
        <button onmousedown="startMove(0,-1)" onmouseup="stopMove()" onmouseleave="stopMove()" ontouchstart="startMove(0,-1);return false" ontouchend="stopMove()">▶ D</button>
        <div></div>
        <button onmousedown="startMove(-1,0)" onmouseup="stopMove()" onmouseleave="stopMove()" ontouchstart="startMove(-1,0);return false" ontouchend="stopMove()">▼ S</button>
        <div></div>
      </div>
    </div>

    <div class="hint">
      • <b>Bước 1:</b> Nếu tia Lidar đỏ chưa khớp tường trắng, chọn <b>2D Pose Est.</b> rồi click-kéo đúng vị trí & hướng đầu xe hiện tại.<br>
      • <b>Bước 2:</b> Chọn <b>2D Nav Goal</b>, click (hoặc kéo chọn hướng) vào vùng trống trên bản đồ → xe tự sinh đường xanh lá và bám theo né vật cản.<br>
      • <b>Kéo chuột phải</b> (hoặc giữ Shift+kéo) để dịch chuyển bản đồ, <b>cuộn chuột</b> để zoom.<br>
      • <b>Space:</b> Hủy đích & dừng khẩn cấp.
    </div>
  </aside>
</main>
<script>
const canvas = document.getElementById('mapCanvas');
const ctx = canvas.getContext('2d');
let mode = 'goal';
let zoom = 1.2;
let panX = 0.0, panY = 0.0; // world coordinates at screen center
let panInitialized = false;
let lastState = null;

// Drag interaction state
let dragMode = null; // 'nav', 'pan'
let dragStartScreen = null;
let dragStartWorld = null;
let dragCurWorld = null;
let panStart = null;

// Teleop state
let moveTimer = null;
let curCmd = {v: 0, w: 0};
let keysDown = new Set();

function resize() {
  canvas.width = canvas.parentElement.clientWidth;
  canvas.height = canvas.parentElement.clientHeight;
}
window.addEventListener('resize', resize);
resize();

function setMode(m) {
  mode = m;
  document.getElementById('btnModeGoal').className = (m === 'goal') ? 'selected-goal' : '';
  document.getElementById('btnModePose').className = (m === 'pose') ? 'selected-pose' : '';
  document.getElementById('msg').textContent = (m === 'goal')
    ? 'Chế độ 2D Nav Goal: click-kéo trên bản đồ để chọn đích & hướng.'
    : 'Chế độ 2D Pose Estimate: click-kéo đúng vị trí & hướng hiện tại của xe.';
}

function getPpm() { return 90 * zoom; }

function worldToScreen(wx, wy) {
  const ppm = getPpm();
  return [canvas.width / 2 + (wx - panX) * ppm, canvas.height / 2 - (wy - panY) * ppm];
}

function screenToWorld(sx, sy) {
  const ppm = getPpm();
  return [panX + (sx - canvas.width / 2) / ppm, panY - (sy - canvas.height / 2) / ppm];
}

function centerOnRobot() {
  if (lastState) { panX = lastState.pose.x; panY = lastState.pose.y; }
}

canvas.addEventListener('contextmenu', e => e.preventDefault());

canvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  zoom *= (e.deltaY < 0 ? 1.15 : 0.87);
  zoom = Math.max(0.3, Math.min(8.0, zoom));
  document.getElementById('stZoom').textContent = 'Zoom: ' + Math.round(zoom * 100) + '%';
}, {passive: false});

canvas.addEventListener('mousedown', (e) => {
  const rect = canvas.getBoundingClientRect();
  const sx = e.clientX - rect.left, sy = e.clientY - rect.top;
  if (e.button === 2 || e.shiftKey) {
    dragMode = 'pan';
    dragStartScreen = [sx, sy];
    panStart = [panX, panY];
  } else if (e.button === 0) {
    dragMode = 'nav';
    dragStartWorld = screenToWorld(sx, sy);
    dragCurWorld = dragStartWorld;
  }
});

canvas.addEventListener('mousemove', (e) => {
  if (!dragMode) return;
  const rect = canvas.getBoundingClientRect();
  const sx = e.clientX - rect.left, sy = e.clientY - rect.top;
  if (dragMode === 'pan') {
    const ppm = getPpm();
    panX = panStart[0] - (sx - dragStartScreen[0]) / ppm;
    panY = panStart[1] + (sy - dragStartScreen[1]) / ppm;
  } else if (dragMode === 'nav') {
    dragCurWorld = screenToWorld(sx, sy);
  }
});

window.addEventListener('mouseup', () => {
  if (dragMode === 'nav' && dragStartWorld && dragCurWorld) {
    const dx = dragCurWorld[0] - dragStartWorld[0];
    const dy = dragCurWorld[1] - dragStartWorld[1];
    let yaw = 0.0;
    if (Math.hypot(dx, dy) > 0.06) {
      yaw = Math.atan2(dy, dx);
    } else if (lastState && mode === 'goal') {
      // Point toward goal from current robot pose if user just single-clicked
      yaw = Math.atan2(dragStartWorld[1] - lastState.pose.y, dragStartWorld[0] - lastState.pose.x);
    }
    const endpoint = (mode === 'goal') ? '/api/goal' : '/api/initialpose';
    fetch(endpoint, {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({x: dragStartWorld[0], y: dragStartWorld[1], yaw})
    }).then(r => r.json()).then(d => {
      document.getElementById('msg').textContent = d.msg || 'OK';
    }).catch(() => {});
  }
  dragMode = null;
  dragStartWorld = null;
  dragCurWorld = null;
});

function cancelAndStop() {
  keysDown.clear();
  stopMove();
  fetch('/api/cancel', {method: 'POST'}).then(() => {
    document.getElementById('msg').textContent = 'Đã hủy điểm đích & dừng khẩn cấp!';
  }).catch(() => {});
}

function sendCmd(v, w) {
  fetch('/api/cmd', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({v, w})
  }).catch(() => {});
}

function startMove(linDir, angDir) {
  curCmd = {v: linDir * 0.18, w: angDir * 0.70};
  sendCmd(curCmd.v, curCmd.w);
  if (moveTimer) clearInterval(moveTimer);
  moveTimer = setInterval(() => sendCmd(curCmd.v, curCmd.w), 120);
}

function stopMove() {
  if (moveTimer) { clearInterval(moveTimer); moveTimer = null; }
  curCmd = {v: 0, w: 0};
  sendCmd(0, 0);
}

function updateFromKeys() {
  let lin = 0, ang = 0;
  if (keysDown.has('KeyW') || keysDown.has('ArrowUp')) lin += 1;
  if (keysDown.has('KeyS') || keysDown.has('ArrowDown')) lin -= 1;
  if (keysDown.has('KeyA') || keysDown.has('ArrowLeft')) ang += 1;
  if (keysDown.has('KeyD') || keysDown.has('ArrowRight')) ang -= 1;
  if (lin === 0 && ang === 0) stopMove();
  else startMove(lin, ang);
}

window.addEventListener('keydown', (e) => {
  if (e.code === 'Space') { e.preventDefault(); cancelAndStop(); return; }
  if (['KeyW','KeyA','KeyS','KeyD','ArrowUp','ArrowDown','ArrowLeft','ArrowRight'].includes(e.code)) {
    e.preventDefault();
    if (!keysDown.has(e.code)) { keysDown.add(e.code); updateFromKeys(); }
  }
});
window.addEventListener('keyup', (e) => { if (keysDown.delete(e.code)) updateFromKeys(); });
window.addEventListener('blur', () => { keysDown.clear(); stopMove(); });

let mapImgCanvas = document.createElement('canvas');
let mapImgCtx = mapImgCanvas.getContext('2d');
let cachedMapHash = '';

function drawArrow(wx, wy, yaw, color, lenM) {
  const [sx, sy] = worldToScreen(wx, wy);
  const [ex, ey] = worldToScreen(wx + lenM * Math.cos(yaw), wy + lenM * Math.sin(yaw));
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = 3;
  ctx.beginPath(); ctx.moveTo(sx, sy); ctx.lineTo(ex, ey); ctx.stroke();
  const ang = Math.atan2(ey - sy, ex - sx);
  ctx.beginPath();
  ctx.moveTo(ex, ey);
  ctx.lineTo(ex - 10 * Math.cos(ang - 0.45), ey - 10 * Math.sin(ang - 0.45));
  ctx.lineTo(ex - 10 * Math.cos(ang + 0.45), ey - 10 * Math.sin(ang + 0.45));
  ctx.closePath(); ctx.fill();
}

function drawState(s) {
  lastState = s;
  const rx = s.pose.x, ry = s.pose.y, ryaw = s.pose.yaw;
  if (!panInitialized || document.getElementById('chkFollow').checked) {
    panX = rx; panY = ry; panInitialized = true;
  }

  document.getElementById('stPose').textContent =
    `Pose: (${rx.toFixed(2)}, ${ry.toFixed(2)})m, ${(ryaw * 180 / Math.PI).toFixed(0)}°`;
  document.getElementById('stBatt').textContent =
    `Pin: ${s.battery.v.toFixed(2)}V | ${(s.battery.i * 1000).toFixed(0)}mA`;
  const stNav = document.getElementById('stNav');
  stNav.textContent = 'Nav: ' + s.nav_status;
  stNav.className = 'pill ' + (s.nav_status.includes('ACTIVE') ? 'active' : (s.nav_status.includes('ABORTED') ? 'warn' : ''));

  ctx.fillStyle = '#020617';
  ctx.fillRect(0, 0, canvas.width, canvas.height);

  const ppm = getPpm();

  // Draw static map
  if (s.map && s.map.w > 0 && s.map.h > 0) {
    const hash = s.map.w + 'x' + s.map.h + ':' + s.map.ox + ':' + s.map.oy;
    if (hash !== cachedMapHash) {
      cachedMapHash = hash;
      const raw = Uint8Array.from(atob(s.map.b64), c => c.charCodeAt(0));
      mapImgCanvas.width = s.map.w;
      mapImgCanvas.height = s.map.h;
      const img = mapImgCtx.createImageData(s.map.w, s.map.h);
      const d = img.data;
      for (let gy = 0; gy < s.map.h; gy++) {
        const dstRow = (s.map.h - 1 - gy) * s.map.w;
        const srcRow = gy * s.map.w;
        for (let gx = 0; gx < s.map.w; gx++) {
          const val = raw[srcRow + gx];
          const idx = (dstRow + gx) * 4;
          if (val === 255) { d[idx]=15; d[idx+1]=23; d[idx+2]=42; d[idx+3]=255; }
          else if (val > 50) { d[idx]=248; d[idx+1]=250; d[idx+2]=252; d[idx+3]=255; }
          else { d[idx]=51; d[idx+1]=65; d[idx+2]=85; d[idx+3]=255; }
        }
      }
      mapImgCtx.putImageData(img, 0, 0);
    }
    const [ox, oyTop] = worldToScreen(s.map.ox, s.map.oy + s.map.h * s.map.res);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(mapImgCanvas, ox, oyTop, s.map.w * s.map.res * ppm, s.map.h * s.map.res * ppm);
  }

  // Draw live Local Costmap obstacle & inflation halo (purple/orange)
  if (s.costmap_cells && s.costmap_cells.length > 0) {
    const cellPx = Math.max(2, 0.05 * ppm);
    for (const c of s.costmap_cells) {
      const [sx, sy] = worldToScreen(c[0], c[1]);
      if (c[2] >= 99) ctx.fillStyle = 'rgba(249,115,22,0.75)';
      else ctx.fillStyle = 'rgba(168,85,247,0.28)';
      ctx.fillRect(sx - cellPx / 2, sy - cellPx / 2, cellPx, cellPx);
    }
  }

  // Draw AMCL particle cloud
  ctx.fillStyle = 'rgba(251,146,60,0.45)';
  for (const p of s.particles) {
    const [px, py] = worldToScreen(p[0], p[1]);
    ctx.fillRect(px - 1, py - 1, 2.5, 2.5);
  }

  // Draw Global Path (bright green)
  if (s.global_plan && s.global_plan.length > 1) {
    ctx.strokeStyle = '#22c55e';
    ctx.lineWidth = 3;
    ctx.beginPath();
    s.global_plan.forEach((pt, idx) => {
      const [sx, sy] = worldToScreen(pt[0], pt[1]);
      if (idx === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
    });
    ctx.stroke();
  }

  // Draw Local DWA Trajectory (yellow)
  if (s.local_plan && s.local_plan.length > 1) {
    ctx.strokeStyle = '#facc15';
    ctx.lineWidth = 3.5;
    ctx.beginPath();
    s.local_plan.forEach((pt, idx) => {
      const [sx, sy] = worldToScreen(pt[0], pt[1]);
      if (idx === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
    });
    ctx.stroke();
  }

  // Draw Laser Scan points (red)
  ctx.fillStyle = '#f43f5e';
  for (const pt of s.scan) {
    const [sx, sy] = worldToScreen(pt[0], pt[1]);
    ctx.fillRect(sx - 1.5, sy - 1.5, 3, 3);
  }

  // Draw active Goal arrow (magenta)
  if (s.goal) {
    drawArrow(s.goal.x, s.goal.y, s.goal.yaw, '#e879f9', 0.30);
    const [gx, gy] = worldToScreen(s.goal.x, s.goal.y);
    ctx.strokeStyle = '#e879f9'; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(gx, gy, 7, 0, Math.PI * 2); ctx.stroke();
  }

  // Draw Robot footprint & heading (cyan)
  const [rsx, rsy] = worldToScreen(rx, ry);
  ctx.save();
  ctx.translate(rsx, rsy);
  ctx.rotate(-ryaw);
  ctx.strokeStyle = '#38bdf8';
  ctx.fillStyle = 'rgba(56,189,248,0.28)';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.rect(-0.05 * ppm, -0.13 * ppm, 0.27 * ppm, 0.26 * ppm);
  ctx.fill(); ctx.stroke();
  ctx.strokeStyle = '#22d3ee';
  ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(0.24 * ppm, 0); ctx.stroke();
  ctx.restore();

  // Draw interactive drag preview arrow
  if (dragMode === 'nav' && dragStartWorld && dragCurWorld) {
    const dx = dragCurWorld[0] - dragStartWorld[0];
    const dy = dragCurWorld[1] - dragStartWorld[1];
    const yaw = Math.hypot(dx, dy) > 0.06 ? Math.atan2(dy, dx) : 0.0;
    drawArrow(dragStartWorld[0], dragStartWorld[1], yaw, mode === 'goal' ? '#d946ef' : '#38bdf8', 0.35);
  }
}

async function poll() {
  try {
    const r = await fetch('/api/state');
    if (r.ok) drawState(await r.json());
  } catch (_) {}
  setTimeout(poll, 220);
}
poll();
</script>
</body>
</html>
"""


class NavWebBridge:
    def __init__(self):
        rospy.init_node("nav_web_ui", anonymous=False)
        self.http_port = int(rospy.get_param("~port", 8080))

        self.lock = threading.Lock()
        self.map_payload = None
        self.costmap_cells = []
        self.scan_pts = []
        self.particles = []
        self.global_plan = []
        self.local_plan = []
        self.goal = None
        self.nav_status = "IDLE"
        self.pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
        self.battery = {"v": 0.0, "i": 0.0}

        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=5)
        self.goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=2)
        self.initpose_pub = rospy.Publisher("/initialpose", PoseWithCovarianceStamped, queue_size=2)
        self.cancel_pub = rospy.Publisher("/move_base/cancel", GoalID, queue_size=2)
        self.tf_listener = tf.TransformListener()

        self.last_cmd_ts = 0.0
        self.cmd_active = False

        rospy.Subscriber("/map", OccupancyGrid, self.map_cb, queue_size=1)
        rospy.Subscriber("/move_base/local_costmap/costmap", OccupancyGrid, self.local_costmap_cb, queue_size=1)
        rospy.Subscriber("/scan", LaserScan, self.scan_cb, queue_size=1)
        rospy.Subscriber("/particlecloud", PoseArray, self.particles_cb, queue_size=1)
        rospy.Subscriber("/move_base/GlobalPlanner/plan", Path, self.global_plan_cb, queue_size=1)
        rospy.Subscriber("/move_base/DWAPlannerROS/local_plan", Path, self.local_plan_cb, queue_size=1)
        rospy.Subscriber("/move_base/status", GoalStatusArray, self.status_cb, queue_size=1)
        rospy.Subscriber("/battery_state", BatteryState, self.batt_cb, queue_size=1)
        rospy.Subscriber("/odom", Odometry, self.odom_cb, queue_size=1)

        rospy.Timer(rospy.Duration(0.1), self.watchdog_cb)

    def map_cb(self, msg):
        w, h, data = msg.info.width, msg.info.height, msg.data
        min_x, max_x, min_y, max_y = w, -1, h, -1
        for gy in range(h):
            row = gy * w
            for gx in range(w):
                if data[row + gx] != -1:
                    if gx < min_x: min_x = gx
                    if gx > max_x: max_x = gx
                    if gy < min_y: min_y = gy
                    if gy > max_y: max_y = gy
        if max_x < min_x:
            return
        pad = 6
        min_x, min_y = max(0, min_x - pad), max(0, min_y - pad)
        max_x, max_y = min(w - 1, max_x + pad), min(h - 1, max_y + pad)
        cw, ch = max_x - min_x + 1, max_y - min_y + 1
        buf = bytearray(cw * ch)
        idx = 0
        for gy in range(min_y, max_y + 1):
            row = gy * w
            for gx in range(min_x, max_x + 1):
                v = data[row + gx]
                buf[idx] = 255 if v < 0 else min(100, v)
                idx += 1
        payload = {
            "w": cw,
            "h": ch,
            "res": round(msg.info.resolution, 4),
            "ox": round(msg.info.origin.position.x + min_x * msg.info.resolution, 4),
            "oy": round(msg.info.origin.position.y + min_y * msg.info.resolution, 4),
            "b64": base64.b64encode(bytes(buf)).decode("ascii"),
        }
        with self.lock:
            self.map_payload = payload

    def local_costmap_cb(self, msg):
        frame = msg.header.frame_id or "odom"
        tx, ty, yaw = 0.0, 0.0, 0.0
        if frame != "map":
            try:
                trans, rot = self.tf_listener.lookupTransform("map", frame, rospy.Time(0))
                tx, ty = trans[0], trans[1]
                yaw = tf.transformations.euler_from_quaternion(rot)[2]
            except Exception:
                return
        c, s = math.cos(yaw), math.sin(yaw)
        w, h, res = msg.info.width, msg.info.height, msg.info.resolution
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        data = msg.data
        cells = []
        for gy in range(h):
            row = gy * w
            ly = oy + (gy + 0.5) * res
            for gx in range(w):
                v = data[row + gx]
                if v >= 35:
                    lx = ox + (gx + 0.5) * res
                    mx = tx + c * lx - s * ly
                    my = ty + s * lx + c * ly
                    cells.append([round(mx, 2), round(my, 2), int(v)])
        with self.lock:
            self.costmap_cells = cells

    def odom_cb(self, msg):
        try:
            trans, rot = self.tf_listener.lookupTransform("map", "base_link", rospy.Time(0))
            yaw = tf.transformations.euler_from_quaternion(rot)[2]
            with self.lock:
                self.pose = {"x": trans[0], "y": trans[1], "yaw": yaw}
            return
        except Exception:
            pass
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        yaw = tf.transformations.euler_from_quaternion([o.x, o.y, o.z, o.w])[2]
        with self.lock:
            self.pose = {"x": p.x, "y": p.y, "yaw": yaw}

    def scan_cb(self, msg):
        try:
            trans, rot = self.tf_listener.lookupTransform("map", msg.header.frame_id, rospy.Time(0))
        except Exception:
            return
        yaw = tf.transformations.euler_from_quaternion(rot)[2]
        tx, ty = trans[0], trans[1]
        pts = []
        ang, inc = msg.angle_min, msg.angle_increment
        for i, r in enumerate(msg.ranges):
            if i % 2 == 0 and math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                a = yaw + ang
                pts.append([round(tx + r * math.cos(a), 3), round(ty + r * math.sin(a), 3)])
            ang += inc
        with self.lock:
            self.scan_pts = pts

    def particles_cb(self, msg):
        step = max(1, len(msg.poses) // 120)
        pts = [[round(p.position.x, 3), round(p.position.y, 3)] for p in msg.poses[::step]]
        with self.lock:
            self.particles = pts

    def global_plan_cb(self, msg):
        step = max(1, len(msg.poses) // 120)
        pts = [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)] for p in msg.poses[::step]]
        if msg.poses:
            last = msg.poses[-1].pose.position
            pts.append([round(last.x, 3), round(last.y, 3)])
        with self.lock:
            self.global_plan = pts

    def local_plan_cb(self, msg):
        frame = msg.header.frame_id or "odom"
        tx, ty, yaw = 0.0, 0.0, 0.0
        if frame != "map":
            try:
                trans, rot = self.tf_listener.lookupTransform("map", frame, rospy.Time(0))
                tx, ty = trans[0], trans[1]
                yaw = tf.transformations.euler_from_quaternion(rot)[2]
            except Exception:
                return
        c, s = math.cos(yaw), math.sin(yaw)
        pts = []
        for p in msg.poses:
            px, py = p.pose.position.x, p.pose.position.y
            mx = tx + c * px - s * py
            my = ty + s * px + c * py
            pts.append([round(mx, 3), round(my, 3)])
        with self.lock:
            self.local_plan = pts

    def status_cb(self, msg):
        if not msg.status_list:
            st = "IDLE"
        else:
            code = msg.status_list[-1].status
            st = STATUS_TEXT.get(code, str(code))
        with self.lock:
            self.nav_status = st

    def batt_cb(self, msg):
        with self.lock:
            self.battery = {"v": msg.voltage, "i": msg.current}

    def send_goal(self, x, y, yaw):
        ps = PoseStamped()
        ps.header.stamp = rospy.Time.now()
        ps.header.frame_id = "map"
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        q = tf.transformations.quaternion_from_euler(0.0, 0.0, float(yaw))
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
        self.goal_pub.publish(ps)
        with self.lock:
            self.goal = {"x": float(x), "y": float(y), "yaw": float(yaw)}
        return "Đã gửi đích: (%.2f, %.2f)m, góc %.0f°" % (x, y, math.degrees(yaw))

    def send_initialpose(self, x, y, yaw):
        pwc = PoseWithCovarianceStamped()
        pwc.header.stamp = rospy.Time.now()
        pwc.header.frame_id = "map"
        pwc.pose.pose.position.x = float(x)
        pwc.pose.pose.position.y = float(y)
        q = tf.transformations.quaternion_from_euler(0.0, 0.0, float(yaw))
        pwc.pose.pose.orientation.x, pwc.pose.pose.orientation.y, pwc.pose.pose.orientation.z, pwc.pose.pose.orientation.w = q
        pwc.pose.covariance[0] = 0.15
        pwc.pose.covariance[7] = 0.15
        pwc.pose.covariance[35] = 0.15
        self.initpose_pub.publish(pwc)
        return "Đã đặt lại vị trí xe AMCL: (%.2f, %.2f)m, góc %.0f°" % (x, y, math.degrees(yaw))

    def cancel_and_stop(self):
        self.cancel_pub.publish(GoalID())
        self.cmd_pub.publish(Twist())
        self.cmd_active = False
        with self.lock:
            self.goal = None
            self.global_plan = []
            self.local_plan = []

    def set_cmd(self, v, w):
        if abs(v) > 1e-4 or abs(w) > 1e-4:
            self.cancel_pub.publish(GoalID())
        tw = Twist()
        tw.linear.x = max(-0.35, min(0.35, float(v)))
        tw.angular.z = max(-1.5, min(1.5, float(w)))
        self.cmd_pub.publish(tw)
        self.last_cmd_ts = time.time()
        self.cmd_active = (abs(tw.linear.x) > 1e-4 or abs(tw.angular.z) > 1e-4)

    def watchdog_cb(self, _event):
        if self.cmd_active and (time.time() - self.last_cmd_ts > 0.35):
            self.cmd_pub.publish(Twist())
            self.cmd_active = False

    def get_state(self):
        with self.lock:
            return {
                "pose": dict(self.pose),
                "battery": dict(self.battery),
                "map": self.map_payload,
                "costmap_cells": list(self.costmap_cells),
                "scan": list(self.scan_pts),
                "particles": list(self.particles),
                "global_plan": list(self.global_plan),
                "local_plan": list(self.local_plan),
                "goal": dict(self.goal) if self.goal else None,
                "nav_status": self.nav_status,
            }


def run_server(bridge):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _json(self, code, obj):
            body = json.dumps(obj).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/" or self.path.startswith("/?"):
                body = HTML_PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/api/state":
                self._json(200, bridge.get_state())
            else:
                self.send_error(404)

        def do_POST(self):
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(raw.decode("utf-8")) if raw else {}
            except Exception:
                data = {}
            if self.path == "/api/goal":
                msg = bridge.send_goal(data.get("x", 0.0), data.get("y", 0.0), data.get("yaw", 0.0))
                self._json(200, {"ok": True, "msg": msg})
            elif self.path == "/api/initialpose":
                msg = bridge.send_initialpose(data.get("x", 0.0), data.get("y", 0.0), data.get("yaw", 0.0))
                self._json(200, {"ok": True, "msg": msg})
            elif self.path == "/api/cancel":
                bridge.cancel_and_stop()
                self._json(200, {"ok": True})
            elif self.path == "/api/cmd":
                bridge.set_cmd(data.get("v", 0.0), data.get("w", 0.0))
                self._json(200, {"ok": True})
            else:
                self.send_error(404)

    server = ThreadingHTTPServer(("0.0.0.0", bridge.http_port), Handler)
    rospy.loginfo("Navigation Web Dashboard running at http://0.0.0.0:%d", bridge.http_port)
    th = threading.Thread(target=server.serve_forever, daemon=True)
    th.start()
    rospy.spin()
    server.shutdown()


if __name__ == "__main__":
    bridge = NavWebBridge()
    run_server(bridge)
