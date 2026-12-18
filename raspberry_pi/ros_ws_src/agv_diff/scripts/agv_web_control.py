#!/usr/bin/env python3
"""
Unified AGV ROS 1 Web Control Center (Raspberry Pi 3 + Arduino Nano + LDS-006 + INA219)
Features:
  - Mode switcher: Navigation (AMCL + move_base + DWA) <-> SLAM (gmapping)
  - 1-click Auto-Localize (replaces manual 2D Pose Estimate)
  - Start SLAM & Save Map (.pgm/.yaml + latest_map)
  - RViz-style live Local Costmap obstacle avoidance halo (Lethal / Inscribed / Inflation)
  - Real-time Hardware Health panel (Arduino Nano, Encoders, INA219, Lidar LDS-006, Pi 3 CPU/RAM/IP)
  - Click-and-drag 2D Nav Goal, live Global & Local DWA paths, Emergency Stop & WASD teleop
"""

import base64
import json
import math
import os
import signal
import socket
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import rospy
import tf
from actionlib_msgs.msg import GoalID, GoalStatusArray
from geometry_msgs.msg import Point, PoseArray, PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import Empty
from visualization_msgs.msg import Marker, MarkerArray

STATUS_TEXT = {
    0: "PENDING",
    1: "ACTIVE (Đang bám quỹ đạo)",
    2: "PREEMPTED (Đã hủy)",
    3: "SUCCEEDED (Đã tới đích!)",
    4: "ABORTED (Bị chặn / Không có đường)",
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
<title>AGV Control Center — SLAM & Navigation</title>
<style>
  * { box-sizing: border-box; font-family: system-ui, -apple-system, sans-serif; }
  body { margin: 0; background: #0f172a; color: #e2e8f0; display: flex; flex-direction: column; height: 100vh; }
  header { padding: 8px 14px; background: #1e293b; border-bottom: 1px solid #334155; display: flex; flex-wrap: wrap; gap: 10px; align-items: center; justify-content: space-between; }
  .stats { display: flex; gap: 8px; font-size: 12px; flex-wrap: wrap; align-items: center; }
  .pill { background: #0f172a; padding: 4px 9px; border-radius: 6px; border: 1px solid #334155; }
  .pill.nav { border-color: #a855f7; color: #e9d5ff; }
  .pill.slam { border-color: #10b981; color: #a7f3d0; }
  .pill.active { border-color: #22c55e; color: #86efac; }
  .pill.warn { border-color: #f59e0b; color: #fcd34d; }
  main { flex: 1; display: flex; min-height: 0; }
  #canvasWrap { flex: 1; position: relative; background: #020617; overflow: hidden; cursor: crosshair; }
  canvas { width: 100%; height: 100%; display: block; }
  aside { width: 325px; background: #1e293b; border-left: 1px solid #334155; padding: 12px; display: flex; flex-direction: column; gap: 11px; overflow-y: auto; }
  .card { background: #0f172a; border: 1px solid #334155; border-radius: 10px; padding: 10px; }
  h3 { margin: 0 0 8px; font-size: 12px; color: #94a3b8; text-transform: uppercase; letter-spacing: .05em; }
  .row2 { display: grid; grid-template-columns: 1fr 1fr; gap: 7px; }
  button { background: #334155; color: #f8fafc; border: 1px solid #475569; border-radius: 8px; padding: 9px 7px; font-size: 13px; font-weight: 600; cursor: pointer; user-select: none; }
  button:hover { background: #475569; }
  button:disabled { opacity: 0.5; cursor: not-allowed; }
  button.primary { background: #7c3aed; border-color: #c4b5fd; }
  button.primary:hover { background: #6d28d9; }
  button.slam-btn { background: #059669; border-color: #6ee7b7; }
  button.slam-btn:hover { background: #047857; }
  button.auto-btn { background: #0284c7; border-color: #7dd3fc; width: 100%; }
  button.auto-btn:hover { background: #0369a1; }
  button.save-btn { background: #d97706; border-color: #fcd34d; width: 100%; }
  button.save-btn:hover { background: #b45309; }
  button.stop { background: #dc2626; border-color: #f87171; width: 100%; padding: 11px; font-size: 14px; }
  button.stop:hover { background: #b91c1c; }
  .dpad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; }
  .hw-list { display: flex; flex-direction: column; gap: 5px; font-size: 12px; }
  .hw-item { display: flex; justify-content: space-between; align-items: center; gap: 6px; padding: 4px 6px; background: #1e293b; border-radius: 6px; }
  .badge { font-size: 11px; font-weight: 700; padding: 2px 6px; border-radius: 4px; }
  .ok { background: #064e3b; color: #34d399; }
  .warnb { background: #78350f; color: #fbbf24; }
  .err { background: #7f1d1d; color: #fca5a5; }
  .legend { display: grid; grid-template-columns: 1fr 1fr; gap: 5px; font-size: 11.5px; color: #cbd5e1; margin-top: 6px; }
  .dot { display: inline-block; width: 10px; height: 10px; border-radius: 3px; margin-right: 5px; vertical-align: middle; }
  label.chk { display: flex; align-items: center; gap: 7px; font-size: 12.5px; cursor: pointer; margin-bottom: 4px; }
  #msg { font-size: 12px; color: #38bdf8; min-height: 22px; margin-top: 6px; word-break: break-word; }
  .hint { font-size: 11.5px; color: #94a3b8; line-height: 1.4; }
</style>
</head>
<body>
<header>
  <strong>AGV Control Center — ROS 1 Noetic</strong>
  <div class="stats">
    <span class="pill" id="stMode">Mode: --</span>
    <span class="pill" id="stNav">Nav: IDLE</span>
    <span class="pill" id="stPose">Pose: --</span>
    <span class="pill" id="stZoom">Zoom: 120%</span>
  </div>
</header>
<main>
  <div id="canvasWrap"><canvas id="mapCanvas"></canvas></div>
  <aside>
    <div class="card">
      <h3>Chế độ & Bản đồ</h3>
      <div class="row2">
        <button id="btnNav" class="primary" onclick="switchMode('nav')">🎯 Tự hành (NAV)</button>
        <button id="btnSlam" class="slam-btn" onclick="switchMode('slam')">🗺️ Quét Map (SLAM)</button>
      </div>
      <div style="margin-top:7px;" id="navActions">
        <button id="btnAutoLoc" class="auto-btn" onclick="autoLocalize()">🧭 Tự định vị (Auto-Localize)</button>
      </div>
      <div style="margin-top:7px;" class="row2">
        <button id="btnSaveMap" class="save-btn" onclick="saveMap()">💾 Lưu Map</button>
        <button id="btnLidar" onclick="toggleLidar()">📡 Bật/Tắt Lidar</button>
      </div>
      <div style="margin-top:7px;">
        <button class="stop" onclick="cancelAndStop()">⛔ HỦY ĐÍCH / DỪNG KHẨN CẤP</button>
      </div>
      <div id="msg">Click-kéo trên bản đồ (chế độ NAV) để chọn điểm đích.</div>
    </div>

    <div class="card">
      <h3>Hiển thị (kiểu RViz)</h3>
      <label class="chk"><input type="checkbox" id="chkCostmap" checked> Vùng tránh vật cản (Local Costmap)</label>
      <label class="chk"><input type="checkbox" id="chkScan" checked> Tia quét Lidar LDS-006</label>
      <label class="chk"><input type="checkbox" id="chkFollow"> Tự bám theo xe</label>
      <div class="legend">
        <span><i class="dot" style="background:#ef4444"></i>Vật cản cứng</span>
        <span><i class="dot" style="background:#06b6d4"></i>Vùng cấm thân xe</span>
        <span><i class="dot" style="background:#a855f7"></i>Vùng phồng né</span>
        <span><i class="dot" style="background:#22c55e"></i>Quỹ đạo toàn cục</span>
        <span><i class="dot" style="background:#facc15"></i>Quỹ đạo DWA</span>
        <span><i class="dot" style="background:#e879f9"></i>Điểm đích</span>
      </div>
    </div>

    <div class="card">
      <h3>Trạng thái linh kiện</h3>
      <div class="hw-list" id="hwPanel">Đang đọc trạng thái...</div>
    </div>

    <div class="card">
      <h3>Lái tay (WASD / Phím mũi tên)</h3>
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
      • <b>NAV:</b> Bấm <b>Tự định vị</b> để khớp bản đồ, rồi click-kéo trên vùng trống để xe tự chạy & né vật cản.<br>
      • <b>SLAM:</b> Bấm <b>Quét Map</b> → lái xe chậm bằng WASD → bấm <b>Lưu Bản Đồ</b> → chuyển lại <b>Tự hành</b>.<br>
      • <b>Chuột phải kéo</b> để di chuyển bản đồ, <b>cuộn chuột</b> để zoom, <b>Space</b> dừng khẩn cấp.
    </div>
  </aside>
</main>
<script>
const canvas = document.getElementById('mapCanvas');
const ctx = canvas.getContext('2d');
let zoom = 1.2, panX = 0.0, panY = 0.0, panInitialized = false;
let lastState = null, currentMode = 'nav';
let dragMode = null, dragStartScreen = null, dragStartWorld = null, dragCurWorld = null, panStart = null;
let moveTimer = null, curCmd = {v: 0, w: 0}, keysDown = new Set();

function resize() {
  canvas.width = canvas.parentElement.clientWidth;
  canvas.height = canvas.parentElement.clientHeight;
}
window.addEventListener('resize', resize);
resize();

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
function setMsg(t) { document.getElementById('msg').textContent = t; }

async function switchMode(mode) {
  setMsg('Đang chuyển sang chế độ ' + mode.toUpperCase() + '...');
  document.getElementById('btnNav').disabled = true;
  document.getElementById('btnSlam').disabled = true;
  try {
    const r = await fetch('/api/mode', {
      method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({mode})
    });
    const d = await r.json();
    cachedMapHash = '';
    cachedMapMeta = null;
    lastMapSeq = -1;
    setMsg(d.msg || 'Đã chuyển chế độ');
  } catch (e) { setMsg('Lỗi chuyển chế độ'); }
  document.getElementById('btnNav').disabled = false;
  document.getElementById('btnSlam').disabled = false;
}

async function autoLocalize() {
  const btn = document.getElementById('btnAutoLoc');
  btn.disabled = true;
  setMsg('Đang tự động khớp vòng quét Lidar với bản đồ...');
  try {
    const r = await fetch('/api/auto_localize', {method: 'POST'});
    const d = await r.json();
    setMsg(d.msg || (d.ok ? 'Tự định vị thành công!' : 'Lỗi tự định vị'));
    if (d.ok) { panX = d.x; panY = d.y; }
  } catch (e) { setMsg('Lỗi gọi Auto-Localize'); }
  btn.disabled = false;
}

async function toggleLidar() {
  const isOn = lastState && lastState.hw && lastState.hw.lidar && lastState.hw.lidar.st === 'OK';
  setMsg(isOn ? 'Đang tắt Lidar...' : 'Đang bật Lidar...');
  try {
    const r = await fetch('/api/lidar', {
      method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({on: !isOn})
    });
    const d = await r.json();
    setMsg(d.msg || 'OK');
  } catch (e) { setMsg('Lỗi bật/tắt Lidar'); }
}

async function saveMap() {
  const btn = document.getElementById('btnSaveMap');
  btn.disabled = true;
  setMsg('Đang lưu bản đồ (.pgm / .yaml)...');
  try {
    const r = await fetch('/api/save_map', {method: 'POST'});
    const d = await r.json();
    setMsg(d.ok ? ('Đã lưu: ' + d.path) : ('Lỗi lưu map: ' + d.error));
  } catch (e) { setMsg('Lỗi kết nối khi lưu map'); }
  btn.disabled = false;
}

function cancelAndStop() {
  keysDown.clear();
  stopMove();
  fetch('/api/cancel', {method: 'POST'}).then(() => setMsg('Đã hủy đích & dừng khẩn cấp!')).catch(() => {});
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
    dragMode = 'pan'; dragStartScreen = [sx, sy]; panStart = [panX, panY];
  } else if (e.button === 0 && currentMode === 'nav') {
    dragMode = 'goal'; dragStartWorld = screenToWorld(sx, sy); dragCurWorld = dragStartWorld;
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
  } else if (dragMode === 'goal') {
    dragCurWorld = screenToWorld(sx, sy);
  }
});

window.addEventListener('mouseup', () => {
  if (dragMode === 'goal' && dragStartWorld && dragCurWorld) {
    const dx = dragCurWorld[0] - dragStartWorld[0];
    const dy = dragCurWorld[1] - dragStartWorld[1];
    let yaw = 0.0;
    if (Math.hypot(dx, dy) > 0.06) yaw = Math.atan2(dy, dx);
    else if (lastState) yaw = Math.atan2(dragStartWorld[1] - lastState.pose.y, dragStartWorld[0] - lastState.pose.x);
    fetch('/api/goal', {
      method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({x: dragStartWorld[0], y: dragStartWorld[1], yaw})
    }).then(r => r.json()).then(d => setMsg(d.msg || 'Đã gửi đích')).catch(() => {});
  }
  dragMode = null; dragStartWorld = null; dragCurWorld = null;
});

function sendCmd(v, w) {
  fetch('/api/cmd', {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({v, w})}).catch(() => {});
}
function startMove(linDir, angDir) {
  curCmd = {v: linDir * 0.18, w: angDir * 0.70};
  sendCmd(curCmd.v, curCmd.w);
  if (moveTimer) clearInterval(moveTimer);
  moveTimer = setInterval(() => sendCmd(curCmd.v, curCmd.w), 120);
}
function stopMove() {
  if (moveTimer) { clearInterval(moveTimer); moveTimer = null; }
  curCmd = {v: 0, w: 0}; sendCmd(0, 0);
}
function updateFromKeys() {
  let lin = 0, ang = 0;
  if (keysDown.has('KeyW') || keysDown.has('ArrowUp')) lin += 1;
  if (keysDown.has('KeyS') || keysDown.has('ArrowDown')) lin -= 1;
  if (keysDown.has('KeyA') || keysDown.has('ArrowLeft')) ang += 1;
  if (keysDown.has('KeyD') || keysDown.has('ArrowRight')) ang -= 1;
  if (lin === 0 && ang === 0) stopMove(); else startMove(lin, ang);
}
window.addEventListener('keydown', (e) => {
  if (e.code === 'Space') { e.preventDefault(); cancelAndStop(); return; }
  if (['KeyW','KeyA','KeyS','KeyD','ArrowUp','ArrowDown','ArrowLeft','ArrowRight'].includes(e.code)) {
    e.preventDefault(); if (!keysDown.has(e.code)) { keysDown.add(e.code); updateFromKeys(); }
  }
});
window.addEventListener('keyup', (e) => { if (keysDown.delete(e.code)) updateFromKeys(); });
window.addEventListener('blur', () => { keysDown.clear(); stopMove(); });

let mapImgCanvas = document.createElement('canvas'), mapImgCtx = mapImgCanvas.getContext('2d'), cachedMapHash = '';
let cachedMapMeta = null, lastMapSeq = -1;
let cmCanvas = document.createElement('canvas'), cmCtx = cmCanvas.getContext('2d');

function drawArrow(wx, wy, yaw, color, lenM) {
  const [sx, sy] = worldToScreen(wx, wy);
  const [ex, ey] = worldToScreen(wx + lenM * Math.cos(yaw), wy + lenM * Math.sin(yaw));
  ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = 3;
  ctx.beginPath(); ctx.moveTo(sx, sy); ctx.lineTo(ex, ey); ctx.stroke();
  const ang = Math.atan2(ey - sy, ex - sx);
  ctx.beginPath(); ctx.moveTo(ex, ey);
  ctx.lineTo(ex - 10 * Math.cos(ang - 0.45), ey - 10 * Math.sin(ang - 0.45));
  ctx.lineTo(ex - 10 * Math.cos(ang + 0.45), ey - 10 * Math.sin(ang + 0.45));
  ctx.closePath(); ctx.fill();
}

function renderHw(hw) {
  if (!hw) return;
  const badge = (st) => `<span class="badge ${st==='OK'?'ok':(st==='WARN'?'warnb':'err')}">${st}</span>`;
  document.getElementById('hwPanel').innerHTML = `
    <div class="hw-item"><span><b>Arduino Nano</b> (${hw.nano.hz} Hz | L:${hw.nano.encL} R:${hw.nano.encR})</span>${badge(hw.nano.st)}</div>
    <div class="hw-item"><span><b>Lidar LDS-006</b> (${hw.lidar.hz} Hz | ${hw.lidar.pts}/360 tia)</span>${badge(hw.lidar.st)}</div>
    <div class="hw-item"><span><b>INA219</b> (${hw.ina.v.toFixed(2)}V | ${hw.ina.ma.toFixed(0)}mA)</span>${badge(hw.ina.st)}</div>
    <div class="hw-item"><span><b>Pi 3</b> (${hw.pi.temp}°C | RAM ${hw.pi.ram}% | ${hw.pi.ip})</span>${badge(hw.pi.st)}</div>
    <div class="hw-item"><span><b>Costmap</b> (${hw.nav.lethal} vật cản | ${hw.nav.inflated} ô né)</span>${badge(hw.nav.st)}</div>
  `;
}

function drawState(s) {
  lastState = s;
  currentMode = s.mode;
  const rx = s.pose.x, ry = s.pose.y, ryaw = s.pose.yaw;
  if (!panInitialized || document.getElementById('chkFollow').checked) {
    panX = rx; panY = ry; panInitialized = true;
  }

  const stMode = document.getElementById('stMode');
  stMode.textContent = (s.mode === 'slam') ? 'Mode: QUÉT MAP (SLAM)' : 'Mode: TỰ HÀNH (NAV)';
  stMode.className = 'pill ' + (s.mode === 'slam' ? 'slam' : 'nav');
  document.getElementById('navActions').style.display = (s.mode === 'nav') ? 'block' : 'none';

  document.getElementById('stPose').textContent = `Pose: (${rx.toFixed(2)}, ${ry.toFixed(2)})m, ${(ryaw*180/Math.PI).toFixed(0)}°`;
  const stNav = document.getElementById('stNav');
  stNav.textContent = (s.mode === 'slam') ? 'SLAM: Đang quét...' : ('Nav: ' + s.nav_status);
  stNav.className = 'pill ' + (s.nav_status.includes('ACTIVE') ? 'active' : (s.nav_status.includes('ABORTED') ? 'warn' : ''));
  renderHw(s.hw);

  ctx.fillStyle = '#020617';
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  const ppm = getPpm();

  // 1. Static / SLAM Map (only decodes when map seq changes)
  if (s.map && s.map.w > 0 && s.map.h > 0) {
    lastMapSeq = s.map.seq;
    cachedMapMeta = {w: s.map.w, h: s.map.h, res: s.map.res, ox: s.map.ox, oy: s.map.oy};
    const hash = s.mode + ':' + s.map.seq;
    if (hash !== cachedMapHash && s.map.b64) {
      cachedMapHash = hash;
      const raw = Uint8Array.from(atob(s.map.b64), c => c.charCodeAt(0));
      mapImgCanvas.width = s.map.w; mapImgCanvas.height = s.map.h;
      const img = mapImgCtx.createImageData(s.map.w, s.map.h);
      const d = img.data;
      for (let gy = 0; gy < s.map.h; gy++) {
        const dstRow = (s.map.h - 1 - gy) * s.map.w, srcRow = gy * s.map.w;
        for (let gx = 0; gx < s.map.w; gx++) {
          const val = raw[srcRow + gx], idx = (dstRow + gx) * 4;
          if (val === 255) { d[idx]=15; d[idx+1]=23; d[idx+2]=42; d[idx+3]=255; }
          else if (val > 50) { d[idx]=248; d[idx+1]=250; d[idx+2]=252; d[idx+3]=255; }
          else { d[idx]=51; d[idx+1]=65; d[idx+2]=85; d[idx+3]=255; }
        }
      }
      mapImgCtx.putImageData(img, 0, 0);
    }
  }
  if (cachedMapMeta && mapImgCanvas.width > 0) {
    const [ox, oyTop] = worldToScreen(cachedMapMeta.ox, cachedMapMeta.oy + cachedMapMeta.h * cachedMapMeta.res);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(mapImgCanvas, ox, oyTop, cachedMapMeta.w * cachedMapMeta.res * ppm, cachedMapMeta.h * cachedMapMeta.res * ppm);
  }

  // 2. RViz-style Local Costmap Obstacle Avoidance Layer (Lethal / Inscribed / Inflation gradient)
  if (document.getElementById('chkCostmap').checked && s.costmap && s.costmap.w > 0) {
    const cm = s.costmap;
    const raw = Uint8Array.from(atob(cm.b64), c => c.charCodeAt(0));
    if (cmCanvas.width !== cm.w || cmCanvas.height !== cm.h) {
      cmCanvas.width = cm.w; cmCanvas.height = cm.h;
    }
    const img = cmCtx.createImageData(cm.w, cm.h);
    const d = img.data;
    for (let gy = 0; gy < cm.h; gy++) {
      const dstRow = (cm.h - 1 - gy) * cm.w, srcRow = gy * cm.w;
      for (let gx = 0; gx < cm.w; gx++) {
        const v = raw[srcRow + gx], idx = (dstRow + gx) * 4;
        if (v === 0 || v === 255) { d[idx+3] = 0; }
        else if (v >= 100) { d[idx]=239; d[idx+1]=68; d[idx+2]=68; d[idx+3]=220; } // Lethal red
        else if (v >= 98)  { d[idx]=6; d[idx+1]=182; d[idx+2]=212; d[idx+3]=180; } // Inscribed cyan
        else {
          // RViz gradient: blue (low cost) -> purple -> magenta (high cost)
          const t = v / 98.0;
          d[idx]   = Math.round(59 + t * 180);
          d[idx+1] = Math.round(130 - t * 90);
          d[idx+2] = Math.round(246 - t * 60);
          d[idx+3] = Math.round(45 + t * 135);
        }
      }
    }
    cmCtx.putImageData(img, 0, 0);
    // Clip local_costmap cleanly to a circle centered on the robot (R = 1.30m)
    const [rcx, rcy] = worldToScreen(rx, ry);
    const radPx = 1.30 * ppm;
    const detRadPx = 1.05 * ppm;
    ctx.save();
    ctx.beginPath();
    ctx.arc(rcx, rcy, radPx, 0, Math.PI * 2);
    ctx.clip();
    const [sx0, sy0] = worldToScreen(cm.mx, cm.my);
    ctx.translate(sx0, sy0);
    ctx.rotate(-cm.myaw);
    ctx.imageSmoothingEnabled = false;
    const wPx = cm.w * cm.res * ppm, hPx = cm.h * cm.res * ppm;
    ctx.drawImage(cmCanvas, 0, -hPx, wPx, hPx);
    ctx.restore();

    // Draw circular obstacle detection zone boundary (dashed radar ring)
    ctx.save();
    ctx.strokeStyle = 'rgba(168,85,247,0.55)';
    ctx.lineWidth = 1.5;
    ctx.setLineDash([6, 4]);
    ctx.beginPath();
    ctx.arc(rcx, rcy, detRadPx, 0, Math.PI * 2);
    ctx.stroke();
    ctx.strokeStyle = 'rgba(168,85,247,0.28)';
    ctx.lineWidth = 1;
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.arc(rcx, rcy, radPx, 0, Math.PI * 2);
    ctx.stroke();
    ctx.restore();
  }

  // 3. Global Path (green) & Local DWA Trajectory (yellow)
  if (s.global_plan && s.global_plan.length > 1) {
    ctx.strokeStyle = '#22c55e'; ctx.lineWidth = 3; ctx.beginPath();
    s.global_plan.forEach((pt, i) => { const [x, y] = worldToScreen(pt[0], pt[1]); if (i===0) ctx.moveTo(x,y); else ctx.lineTo(x,y); });
    ctx.stroke();
  }
  if (s.local_plan && s.local_plan.length > 1) {
    ctx.strokeStyle = '#facc15'; ctx.lineWidth = 3.5; ctx.beginPath();
    s.local_plan.forEach((pt, i) => { const [x, y] = worldToScreen(pt[0], pt[1]); if (i===0) ctx.moveTo(x,y); else ctx.lineTo(x,y); });
    ctx.stroke();
  }

  // 4. Laser Scan
  if (document.getElementById('chkScan').checked) {
    ctx.fillStyle = '#f43f5e';
    for (const pt of s.scan) {
      const [sx, sy] = worldToScreen(pt[0], pt[1]);
      ctx.fillRect(sx - 1.5, sy - 1.5, 3, 3);
    }
  }

  // 5. Goal Arrow
  if (s.mode === 'nav' && s.goal) {
    drawArrow(s.goal.x, s.goal.y, s.goal.yaw, '#e879f9', 0.30);
    const [gx, gy] = worldToScreen(s.goal.x, s.goal.y);
    ctx.strokeStyle = '#e879f9'; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(gx, gy, 7, 0, Math.PI * 2); ctx.stroke();
  }

  // 6. Robot Footprint & Heading
  const [rsx, rsy] = worldToScreen(rx, ry);
  ctx.save();
  ctx.translate(rsx, rsy);
  ctx.rotate(-ryaw);
  ctx.strokeStyle = '#38bdf8'; ctx.fillStyle = 'rgba(56,189,248,0.28)'; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.rect(-0.05 * ppm, -0.13 * ppm, 0.27 * ppm, 0.26 * ppm); ctx.fill(); ctx.stroke();
  ctx.strokeStyle = '#22d3ee'; ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(0.24 * ppm, 0); ctx.stroke();
  ctx.restore();

  // 7. Drag preview arrow for 2D Nav Goal
  if (dragMode === 'goal' && dragStartWorld && dragCurWorld) {
    const dx = dragCurWorld[0] - dragStartWorld[0], dy = dragCurWorld[1] - dragStartWorld[1];
    const yaw = Math.hypot(dx, dy) > 0.06 ? Math.atan2(dy, dx) : 0.0;
    drawArrow(dragStartWorld[0], dragStartWorld[1], yaw, '#d946ef', 0.35);
  }
}

async function poll() {
  try {
    const r = await fetch('/api/state?map_seq=' + lastMapSeq);
    if (r.ok) drawState(await r.json());
  } catch (_) {}
  setTimeout(poll, 220);
}
poll();
</script>
</body>
</html>
"""


class AgvControlCenter:
    def __init__(self):
        rospy.init_node("agv_web_control", anonymous=False)
        self.http_port = int(rospy.get_param("~port", 8080))
        self.initial_mode = rospy.get_param("~initial_mode", "nav")
        self.map_dir = os.path.expanduser(rospy.get_param("~map_dir", "~/robot_ws/src/agv_diff/maps"))
        os.makedirs(self.map_dir, exist_ok=True)

        self.lock = threading.Lock()
        self.mode_lock = threading.Lock()
        self.mode = "idle"
        self.mode_proc = None

        # Map & Nav state
        self.map_payload = None
        self.map_raw_grid = None  # numpy uint8 (h, w) for Auto-Localize
        self.map_meta = None      # (w, h, res, ox, oy)
        self.map_seq = 0

        self.costmap_payload = None
        self.costmap_lethal = 0
        self.costmap_inflated = 0
        self.last_costmap_ts = 0.0

        self.scan_pts_map = []
        self.last_scan_base = None  # numpy (N, 2) in base_link frame for Auto-Localize
        self.scan_valid_cnt = 0
        self.scan_times = deque(maxlen=20)

        self.tick_times = deque(maxlen=40)
        self.enc_l = 0
        self.enc_r = 0
        self.bus_v = 0.0
        self.curr_ma = 0.0
        self.last_batt_ts = 0.0

        self.global_plan = []
        self.local_plan = []
        self.goal = None
        self.nav_status = "IDLE"
        self.pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}

        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=5)
        self.goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=2)
        self.initpose_pub = rospy.Publisher("/initialpose", PoseWithCovarianceStamped, queue_size=2)
        self.cancel_pub = rospy.Publisher("/move_base/cancel", GoalID, queue_size=2)
        self.zone_pub = rospy.Publisher("/agv/obstacle_zone_marker", MarkerArray, queue_size=2, latch=True)
        self.tf_listener = tf.TransformListener()

        self.last_cmd_ts = 0.0
        self.cmd_active = False
        self.pi_ip = self._get_ip()

        rospy.Subscriber("/map", OccupancyGrid, self.map_cb, queue_size=1)
        rospy.Subscriber("/move_base/local_costmap/costmap", OccupancyGrid, self.costmap_cb, queue_size=1)
        rospy.Subscriber("/scan", LaserScan, self.scan_cb, queue_size=1)
        rospy.Subscriber("/wheel_ticks", Float32MultiArray, self.ticks_cb, queue_size=5)
        rospy.Subscriber("/battery_state", BatteryState, self.batt_cb, queue_size=2)
        rospy.Subscriber("/odom", Odometry, self.odom_cb, queue_size=2)
        rospy.Subscriber("/move_base/GlobalPlanner/plan", Path, self.global_plan_cb, queue_size=1)
        rospy.Subscriber("/move_base/DWAPlannerROS/local_plan", Path, self.local_plan_cb, queue_size=1)
        rospy.Subscriber("/move_base/status", GoalStatusArray, self.status_cb, queue_size=1)

        rospy.Timer(rospy.Duration(0.1), self.watchdog_cb)
        rospy.Timer(rospy.Duration(0.5), self.publish_zone_markers)
        rospy.on_shutdown(self.shutdown_mode_proc)

        # Start initial mode in background thread so HTTP comes up immediately
        latest = os.path.join(self.map_dir, "latest_map.yaml")
        start_mode = self.initial_mode if (self.initial_mode == "slam" or os.path.exists(latest)) else "slam"
        threading.Thread(target=self.switch_mode, args=(start_mode,), daemon=True).start()

    def _get_ip(self):
        try:
            out = subprocess.check_output(["hostname", "-I"], timeout=2).decode().strip()
            for tok in out.split():
                if "." in tok and not tok.startswith("127."):
                    return tok
        except Exception:
            pass
        return "192.168.60.10"

    def _get_pi_stats(self):
        temp = 0.0
        try:
            with open("/sys/class/thermal/thermal_zone0/temp") as f:
                temp = round(int(f.read().strip()) / 1000.0, 1)
        except Exception:
            pass
        ram_pct = 0
        try:
            mem = {}
            with open("/proc/meminfo") as f:
                for line in f:
                    k, v = line.split(":", 1)
                    mem[k.strip()] = int(v.strip().split()[0])
            used = mem["MemTotal"] - mem.get("MemAvailable", mem.get("MemFree", 0))
            ram_pct = int(round(used * 100.0 / max(1, mem["MemTotal"])))
        except Exception:
            pass
        st = "OK" if (temp < 72.0 and ram_pct < 85) else ("WARN" if temp < 82.0 else "ERR")
        return {"temp": temp, "ram": ram_pct, "ip": self.pi_ip, "st": st}

    def shutdown_mode_proc(self):
        with self.mode_lock:
            if self.mode_proc and self.mode_proc.poll() is None:
                try:
                    os.killpg(os.getpgid(self.mode_proc.pid), signal.SIGINT)
                    self.mode_proc.wait(timeout=5)
                except Exception:
                    try:
                        os.killpg(os.getpgid(self.mode_proc.pid), signal.SIGKILL)
                    except Exception:
                        pass
            self.mode_proc = None

    def switch_mode(self, new_mode):
        if new_mode not in ("nav", "slam"):
            return {"ok": False, "msg": "Chế độ không hợp lệ"}
        if new_mode == "nav" and not os.path.exists(os.path.join(self.map_dir, "latest_map.yaml")):
            return {"ok": False, "msg": "Chưa có bản đồ latest_map.yaml — hãy Quét & Lưu Map trước!"}

        self.cancel_and_stop()
        self.shutdown_mode_proc()

        with self.lock:
            self.mode = new_mode
            self.map_payload = None
            self.map_raw_grid = None
            self.costmap_payload = None
            self.costmap_lethal = 0
            self.costmap_inflated = 0
            self.global_plan = []
            self.local_plan = []
            self.goal = None
            self.nav_status = "IDLE"

        launch_file = "nav_nodes.launch" if new_mode == "nav" else "slam_nodes.launch"
        cmd = ["roslaunch", "agv_diff", launch_file]
        with self.mode_lock:
            self.mode_proc = subprocess.Popen(
                cmd,
                stdout=open("/tmp/agv_mode.log", "wb"),
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        time.sleep(1.5)
        msg = "Đã bật chế độ TỰ HÀNH (Navigation + né vật cản)" if new_mode == "nav" else "Đã bật chế độ QUÉT MAP (SLAM gmapping)"
        rospy.loginfo(msg)
        return {"ok": True, "msg": msg}

    def map_cb(self, msg):
        w, h = msg.info.width, msg.info.height
        arr = np.array(msg.data, dtype=np.int16).reshape((h, w))
        known = arr != -1
        if not np.any(known):
            return
        ys, xs = np.where(known)
        pad = 6
        min_x, max_x = max(0, int(xs.min()) - pad), min(w - 1, int(xs.max()) + pad)
        min_y, max_y = max(0, int(ys.min()) - pad), min(h - 1, int(ys.max()) + pad)
        crop = arr[min_y : max_y + 1, min_x : max_x + 1]
        u8 = np.where(crop < 0, 255, np.clip(crop, 0, 100)).astype(np.uint8)
        ch, cw = u8.shape
        ox = round(msg.info.origin.position.x + min_x * msg.info.resolution, 4)
        oy = round(msg.info.origin.position.y + min_y * msg.info.resolution, 4)
        res = round(msg.info.resolution, 4)
        with self.lock:
            self.map_seq += 1
            self.map_raw_grid = u8
            self.map_meta = (cw, ch, res, ox, oy)
            self.map_payload = {
                "seq": self.map_seq,
                "w": cw, "h": ch, "res": res, "ox": ox, "oy": oy,
                "b64": base64.b64encode(u8.tobytes()).decode("ascii"),
            }

    def costmap_cb(self, msg):
        frame = msg.header.frame_id or "odom"
        tx, ty, yaw = 0.0, 0.0, 0.0
        if frame != "map":
            try:
                trans, rot = self.tf_listener.lookupTransform("map", frame, rospy.Time(0))
                tx, ty = trans[0], trans[1]
                yaw = tf.transformations.euler_from_quaternion(rot)[2]
            except Exception:
                return
        w, h, res = msg.info.width, msg.info.height, msg.info.resolution
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        c, s = math.cos(yaw), math.sin(yaw)
        mx = tx + c * ox - s * oy
        my = ty + s * ox + c * oy

        arr = np.array(msg.data, dtype=np.int16)
        u8 = np.where(arr < 0, 255, np.clip(arr, 0, 100)).astype(np.uint8)
        lethal = int(np.sum((u8 >= 99) & (u8 <= 100)))
        inflated = int(np.sum((u8 > 0) & (u8 < 99)))
        with self.lock:
            self.costmap_lethal = lethal
            self.costmap_inflated = inflated
            self.last_costmap_ts = time.time()
            self.costmap_payload = {
                "w": w, "h": h, "res": round(res, 4),
                "mx": round(mx, 4), "my": round(my, 4), "myaw": round(yaw, 4),
                "b64": base64.b64encode(u8.tobytes()).decode("ascii"),
            }

    def ticks_cb(self, msg):
        now = time.time()
        with self.lock:
            self.tick_times.append(now)
            if len(msg.data) >= 4:
                self.enc_l = int(msg.data[0])
                self.enc_r = int(msg.data[1])
                self.bus_v = float(msg.data[2])
                self.curr_ma = float(msg.data[3])

    def batt_cb(self, msg):
        with self.lock:
            self.bus_v = msg.voltage
            self.curr_ma = abs(msg.current) * 1000.0
            self.last_batt_ts = time.time()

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
        now = time.time()
        # 1. Store scan points in base_link frame (for Auto-Localize, independent of AMCL!)
        try:
            b_tr, b_rot = self.tf_listener.lookupTransform("base_link", msg.header.frame_id, rospy.Time(0))
            byaw = tf.transformations.euler_from_quaternion(b_rot)[2]
            btx, bty = b_tr[0], b_tr[1]
        except Exception:
            btx, bty, byaw = 0.105, 0.0, math.pi

        base_pts = []
        valid_cnt = 0
        ang, inc = msg.angle_min, msg.angle_increment
        for i, r in enumerate(msg.ranges):
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                valid_cnt += 1
                if i % 2 == 0:
                    a = byaw + ang
                    base_pts.append((btx + r * math.cos(a), bty + r * math.sin(a)))
            ang += inc

        # 2. Project to map (or odom) frame for display
        map_pts = []
        try:
            m_tr, m_rot = self.tf_listener.lookupTransform("map", msg.header.frame_id, rospy.Time(0))
        except Exception:
            try:
                m_tr, m_rot = self.tf_listener.lookupTransform("odom", msg.header.frame_id, rospy.Time(0))
            except Exception:
                m_tr, m_rot = None, None
        if m_tr is not None:
            myaw = tf.transformations.euler_from_quaternion(m_rot)[2]
            mtx, mty = m_tr[0], m_tr[1]
            ang = msg.angle_min
            for i, r in enumerate(msg.ranges):
                if i % 2 == 0 and math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                    a = myaw + ang
                    map_pts.append([round(mtx + r * math.cos(a), 3), round(mty + r * math.sin(a), 3)])
                ang += inc

        with self.lock:
            self.scan_times.append(now)
            self.scan_valid_cnt = valid_cnt
            self.scan_pts_map = map_pts
            self.last_scan_base = np.array(base_pts, dtype=np.float32) if base_pts else None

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
        pts = [[round(tx + c * p.pose.position.x - s * p.pose.position.y, 3),
                round(ty + s * p.pose.position.x + c * p.pose.position.y, 3)] for p in msg.poses]
        with self.lock:
            self.local_plan = pts

    def status_cb(self, msg):
        st = STATUS_TEXT.get(msg.status_list[-1].status, "IDLE") if msg.status_list else "IDLE"
        with self.lock:
            self.nav_status = st

    def auto_localize(self):
        with self.lock:
            raw = self.map_raw_grid.copy() if self.map_raw_grid is not None else None
            meta = self.map_meta
            pts_base = self.last_scan_base.copy() if self.last_scan_base is not None else None
        if raw is None or meta is None:
            return {"ok": False, "msg": "Chưa có dữ liệu bản đồ /map!"}
        if pts_base is None or len(pts_base) < 20:
            return {"ok": False, "msg": "Chưa đủ tia Lidar /scan để khớp!"}

        w, h, res, ox, oy = meta
        occ = (raw > 50) & (raw < 255)
        free = raw == 0
        if not np.any(occ) or not np.any(free):
            return {"ok": False, "msg": "Bản đồ trống, không thể tự định vị."}

        # Build resolution-independent separable Gaussian likelihood field (sigma=8cm)
        sigma_c = max(1.5, 0.08 / res)
        blur_r = min(8, max(3, int(round(0.18 / res))))
        tmp = np.zeros((h, w), dtype=np.float32)
        occ_f = occ.astype(np.float32)
        for dx in range(-blur_r, blur_r + 1):
            wt = math.exp(-(dx * dx) / (2.0 * sigma_c * sigma_c))
            if dx == 0:
                np.maximum(tmp, occ_f * wt, out=tmp)
            elif dx > 0:
                np.maximum(tmp[:, dx:], occ_f[:, :-dx] * wt, out=tmp[:, dx:])
            else:
                np.maximum(tmp[:, :dx], occ_f[:, -dx:] * wt, out=tmp[:, :dx])
        score_grid = np.zeros((h, w), dtype=np.float32)
        for dy in range(-blur_r, blur_r + 1):
            wt = math.exp(-(dy * dy) / (2.0 * sigma_c * sigma_c))
            if dy == 0:
                np.maximum(score_grid, tmp * wt, out=score_grid)
            elif dy > 0:
                np.maximum(score_grid[dy:, :], tmp[:-dy, :] * wt, out=score_grid[dy:, :])
            else:
                np.maximum(score_grid[:dy, :], tmp[-dy:, :] * wt, out=score_grid[:dy, :])

        # Subsample scan to ~80 points and coarse free grid to ~15cm spacing
        step_p = max(1, len(pts_base) // 80)
        pts_c = pts_base[::step_p]
        stride = max(2, int(round(0.15 / res)))
        fy, fx = np.where(free)
        mask = ((fx % stride) == 0) & ((fy % stride) == 0)
        cand_x = ox + (fx[mask] + 0.5) * res
        cand_y = oy + (fy[mask] + 0.5) * res

        best = (-1.0, 0.0, 0.0, 0.0)
        for ang in np.linspace(-math.pi, math.pi, 48, endpoint=False):
            c, s = math.cos(ang), math.sin(ang)
            rx_p = c * pts_c[:, 0] - s * pts_c[:, 1]
            ry_p = s * pts_c[:, 0] + c * pts_c[:, 1]
            gx = np.floor((cand_x[:, None] + rx_p[None, :] - ox) / res).astype(np.int32)
            gy = np.floor((cand_y[:, None] + ry_p[None, :] - oy) / res).astype(np.int32)
            ok = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
            vals = np.where(ok, score_grid[np.clip(gy, 0, h - 1), np.clip(gx, 0, w - 1)], 0.0).mean(axis=1)
            idx = int(np.argmax(vals))
            if vals[idx] > best[0]:
                best = (float(vals[idx]), float(cand_x[idx]), float(cand_y[idx]), float(ang))

        # Fine refinement around best coarse match using full scan
        _, bx, by, byaw = best
        grid_xy = np.array([(bx + dx, by + dy) for dx in np.linspace(-0.18, 0.18, 13)
                            for dy in np.linspace(-0.18, 0.18, 13)], dtype=np.float32)
        cx_f, cy_f = grid_xy[:, 0], grid_xy[:, 1]
        best = (-1.0, bx, by, byaw)
        for ddeg in np.linspace(-9.0, 9.0, 13):
            ang = byaw + math.radians(ddeg)
            c, s = math.cos(ang), math.sin(ang)
            rx_p = c * pts_base[:, 0] - s * pts_base[:, 1]
            ry_p = s * pts_base[:, 0] + c * pts_base[:, 1]
            gx = np.floor((cx_f[:, None] + rx_p[None, :] - ox) / res).astype(np.int32)
            gy = np.floor((cy_f[:, None] + ry_p[None, :] - oy) / res).astype(np.int32)
            ok = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
            vals = np.where(ok, score_grid[np.clip(gy, 0, h - 1), np.clip(gx, 0, w - 1)], 0.0).mean(axis=1)
            idx = int(np.argmax(vals))
            if vals[idx] > best[0]:
                best = (float(vals[idx]), float(cx_f[idx]), float(cy_f[idx]), float(ang))

        score, fx_b, fy_b, fyaw_b = best
        fyaw_b = math.atan2(math.sin(fyaw_b), math.cos(fyaw_b))

        # Publish /initialpose to AMCL
        pwc = PoseWithCovarianceStamped()
        pwc.header.stamp = rospy.Time.now()
        pwc.header.frame_id = "map"
        pwc.pose.pose.position.x = fx_b
        pwc.pose.pose.position.y = fy_b
        q = tf.transformations.quaternion_from_euler(0.0, 0.0, fyaw_b)
        pwc.pose.pose.orientation.x, pwc.pose.pose.orientation.y, pwc.pose.pose.orientation.z, pwc.pose.pose.orientation.w = q
        pwc.pose.covariance[0] = 0.10
        pwc.pose.covariance[7] = 0.10
        pwc.pose.covariance[35] = 0.08
        self.initpose_pub.publish(pwc)
        time.sleep(0.15)
        try:
            rospy.wait_for_service("/request_nomotion_update", timeout=1.0)
            rospy.ServiceProxy("/request_nomotion_update", Empty)()
        except Exception:
            pass

        return {
            "ok": True,
            "x": fx_b, "y": fy_b, "yaw_deg": round(math.degrees(fyaw_b), 1),
            "score": round(score * 100.0, 1),
            "msg": "Tự định vị OK: (%.2f, %.2f)m, góc %.0f° — độ khớp %.1f%%" % (
                fx_b, fy_b, math.degrees(fyaw_b), score * 100.0
            ),
        }

    def save_map(self):
        if self.mode != "slam":
            return {"ok": False, "error": "Hãy bấm 'Quét Map (SLAM)' để quét bản đồ mới trước khi lưu!"}
        stamp = time.strftime("%Y%m%d_%H%M%S")
        base = os.path.join(self.map_dir, "map_" + stamp)
        latest = os.path.join(self.map_dir, "latest_map")
        try:
            subprocess.check_call(["rosrun", "map_server", "map_saver", "-f", base], timeout=15)
            subprocess.call(["cp", base + ".pgm", latest + ".pgm"])
            with open(base + ".yaml", "r", encoding="utf-8") as f:
                ytext = f.read()
            lines = ytext.splitlines()
            out_lines = ["image: latest_map.pgm" if l.startswith("image:") else l for l in lines]
            with open(latest + ".yaml", "w", encoding="utf-8") as f:
                f.write("\n".join(out_lines) + "\n")
            return {"ok": True, "path": base + ".yaml"}
        except Exception as exc:
            return {"ok": False, "error": str(exc)}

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

    def publish_zone_markers(self, _event=None):
        """Publish RViz circular obstacle detection zone (R=1.05m & R=1.30m) + footprint."""
        ma = MarkerArray()
        now = rospy.Time.now()

        def make_circle(mid, radius, r, g, b, a, width):
            m = Marker()
            m.header.frame_id = "base_link"
            m.header.stamp = now
            m.ns = "agv_obstacle_zone"
            m.id = mid
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = width
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, a
            for deg in range(0, 361, 6):
                rad = math.radians(deg)
                m.points.append(Point(radius * math.cos(rad), radius * math.sin(rad), 0.02))
            return m

        ma.markers.append(make_circle(0, 1.05, 0.85, 0.27, 0.94, 0.90, 0.02))
        ma.markers.append(make_circle(1, 1.30, 0.66, 0.33, 0.97, 0.45, 0.012))
        self.zone_pub.publish(ma)

    def toggle_lidar(self, enable):
        import serial as pyserial
        if not enable:
            subprocess.call(["pkill", "-INT", "-f", "[n]eato_laser_publisher"])
            time.sleep(0.8)
            subprocess.call(["pkill", "-KILL", "-f", "[n]eato_laser_publisher"])
            try:
                s = pyserial.Serial("/dev/ttyAMA0", 115200, timeout=0.2)
                s.write(b"$"); s.flush(); time.sleep(0.05)
                s.write(b"stoplds$"); s.flush(); time.sleep(0.1)
                s.close()
            except Exception:
                pass
            return {"ok": True, "msg": "Đã tắt Lidar LDS-006"}
        else:
            # Start neato_laser_publisher if not already running
            chk = subprocess.call(["pgrep", "-f", "[n]eato_laser_publisher"],
                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            if chk != 0:
                subprocess.Popen(
                    ["rosrun", "xv_11_laser_driver", "neato_laser_publisher",
                     "_port:=/dev/ttyAMA0", "_baud_rate:=115200",
                     "_frame_id:=laser_frame", "_firmware_version:=2",
                     "__name:=lds006_lidar"],
                    stdout=open("/tmp/agv_lidar.log", "wb"),
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
            return {"ok": True, "msg": "Đã bật lại Lidar LDS-006"}

    def watchdog_cb(self, _event):
        if self.cmd_active and (time.time() - self.last_cmd_ts > 0.35):
            self.cmd_pub.publish(Twist())
            self.cmd_active = False

    def _calc_hz(self, times):
        now = time.time()
        if not times or (now - times[-1]) > 1.5:
            return 0.0
        if len(times) < 2:
            return 1.0
        dt = times[-1] - times[0]
        return round((len(times) - 1) / dt, 1) if dt > 0.05 else 0.0

    def get_state(self, client_map_seq=-1):
        now = time.time()
        pi_stats = self._get_pi_stats()
        with self.lock:
            nano_hz = self._calc_hz(self.tick_times)
            lidar_hz = self._calc_hz(self.scan_times)
            nano_st = "OK" if nano_hz >= 5.0 else ("WARN" if nano_hz > 0 else "ERR")
            lidar_st = "OK" if (lidar_hz >= 2.0 and self.scan_valid_cnt >= 100) else ("WARN" if lidar_hz > 0 else "ERR")
            ina_ok = (self.bus_v > 1.0 and (now - self.last_batt_ts) < 3.0)
            ina_st = "OK" if ina_ok else "ERR"
            cm_ok = (self.mode == "nav" and (now - self.last_costmap_ts) < 3.0)
            nav_st = "OK" if (self.mode == "slam" or cm_ok) else "WARN"
            mp = None
            if self.map_payload is not None and self.map_payload["seq"] != client_map_seq:
                mp = self.map_payload
            return {
                "mode": self.mode,
                "pose": dict(self.pose),
                "map": mp,
                "costmap": self.costmap_payload if self.mode == "nav" else None,
                "scan": list(self.scan_pts_map),
                "global_plan": list(self.global_plan) if self.mode == "nav" else [],
                "local_plan": list(self.local_plan) if self.mode == "nav" else [],
                "goal": dict(self.goal) if (self.mode == "nav" and self.goal) else None,
                "nav_status": self.nav_status,
                "hw": {
                    "nano": {"st": nano_st, "hz": nano_hz, "encL": self.enc_l, "encR": self.enc_r},
                    "lidar": {"st": lidar_st, "hz": lidar_hz, "pts": self.scan_valid_cnt},
                    "ina": {"st": ina_st, "v": self.bus_v, "ma": self.curr_ma},
                    "pi": pi_stats,
                    "nav": {"st": nav_st, "lethal": self.costmap_lethal, "inflated": self.costmap_inflated},
                },
            }


def run_server(ctrl):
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
            elif self.path.startswith("/api/state"):
                mseq = -1
                if "map_seq=" in self.path:
                    try:
                        mseq = int(self.path.split("map_seq=", 1)[1].split("&")[0])
                    except ValueError:
                        mseq = -1
                self._json(200, ctrl.get_state(mseq))
            else:
                self.send_error(404)

        def do_POST(self):
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(raw.decode("utf-8")) if raw else {}
            except Exception:
                data = {}
            if self.path == "/api/mode":
                self._json(200, ctrl.switch_mode(data.get("mode", "nav")))
            elif self.path == "/api/auto_localize":
                self._json(200, ctrl.auto_localize())
            elif self.path == "/api/save_map":
                self._json(200, ctrl.save_map())
            elif self.path == "/api/goal":
                msg = ctrl.send_goal(data.get("x", 0.0), data.get("y", 0.0), data.get("yaw", 0.0))
                self._json(200, {"ok": True, "msg": msg})
            elif self.path == "/api/cancel":
                ctrl.cancel_and_stop()
                self._json(200, {"ok": True})
            elif self.path == "/api/cmd":
                ctrl.set_cmd(data.get("v", 0.0), data.get("w", 0.0))
                self._json(200, {"ok": True})
            elif self.path == "/api/lidar":
                self._json(200, ctrl.toggle_lidar(bool(data.get("on", True))))
            else:
                self.send_error(404)

    server = ThreadingHTTPServer(("0.0.0.0", ctrl.http_port), Handler)
    rospy.loginfo("AGV Unified Control Center running at http://0.0.0.0:%d", ctrl.http_port)
    th = threading.Thread(target=server.serve_forever, daemon=True)
    th.start()
    rospy.spin()
    server.shutdown()


if __name__ == "__main__":
    ctrl = AgvControlCenter()
    run_server(ctrl)
