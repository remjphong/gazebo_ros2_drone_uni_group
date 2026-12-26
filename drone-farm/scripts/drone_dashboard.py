#!/usr/bin/env python3
"""Real-time Vietnamese Web Dashboard for Agri-Drone 1ha Simulation (http://127.0.0.1:8088).

Zero external web dependencies (uses stdlib http.server + ROS 2 + cv2 already installed).
Shows:
  - Drone status (mode, ENU pose, AGL altitude, speed, roll/pitch, safety level)
  - Battery level (%)
  - Spray tank level (ml / 1000 ml, %, active dose HIGH/MEDIUM, flow rate ml/s)
  - Current task & Next task (Vietnamese)
  - Sensor detections (LiDAR obstacles + RGB-D disease color severity + live camera stream)
  - Live 2D Farm Map (drone, home pad, LiDAR obstacles, path, diseased spots)
"""

import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict, List, Optional

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String

HTML_PAGE = """<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>Agri-Drone 1ha — Giám Sát Thời Gian Thực</title>
<style>
  :root {
    --bg: #0b1220; --card: #131d31; --border: #24324d;
    --text: #e6eefc; --muted: #8ea1c2;
    --green: #22c55e; --yellow: #facc15; --red: #ef4444; --blue: #38bdf8; --cyan: #06b6d4;
  }
  * { box-sizing: border-box; font-family: system-ui, -apple-system, 'Segoe UI', Roboto, sans-serif; }
  body { margin: 0; background: var(--bg); color: var(--text); padding: 14px; }
  header { display: flex; justify-content: space-between; align-items: center; margin-bottom: 12px;
           padding: 10px 16px; background: var(--card); border: 1px solid var(--border); border-radius: 12px; }
  header h1 { margin: 0; font-size: 18px; letter-spacing: 0.3px; }
  .pill { padding: 4px 12px; border-radius: 999px; font-weight: 700; font-size: 12px; }
  .pill.ok { background: rgba(34,197,94,.18); color: var(--green); border: 1px solid var(--green); }
  .pill.warn { background: rgba(250,204,21,.18); color: var(--yellow); border: 1px solid var(--yellow); }
  .pill.danger { background: rgba(239,68,68,.2); color: var(--red); border: 1px solid var(--red); }
  .grid { display: grid; grid-template-columns: 1.2fr 1fr 1fr; gap: 12px; }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 12px; padding: 14px; }
  .card h2 { margin: 0 0 10px; font-size: 13px; text-transform: uppercase; color: var(--muted); letter-spacing: 0.8px; }
  .metric-row { display: flex; justify-content: space-between; margin: 6px 0; font-size: 14px; }
  .bar-bg { width: 100%; height: 14px; background: #1e293b; border-radius: 999px; overflow: hidden; margin: 6px 0 10px; }
  .bar-fill { height: 100%; transition: width 0.25s ease, background 0.25s ease; }
  .task-box { padding: 12px; border-radius: 10px; background: #0f172a; border-left: 4px solid var(--blue); margin-bottom: 10px; }
  .task-box.next { border-left-color: var(--green); }
  .task-box.spraying { border-left-color: var(--cyan); background: rgba(6,182,212,.14); animation: pulse 1.2s infinite; }
  @keyframes pulse { 0%,100% { box-shadow: 0 0 0 0 rgba(6,182,212,.45); } 50% { box-shadow: 0 0 0 8px rgba(6,182,212,0); } }
  .task-label { font-size: 11px; text-transform: uppercase; color: var(--muted); margin-bottom: 4px; }
  .task-text { font-size: 15px; font-weight: 600; line-height: 1.35; }
  .cam-wrap { position: relative; border-radius: 10px; overflow: hidden; background: #020617; aspect-ratio: 4/3; }
  .cam-wrap img { width: 100%; height: 100%; object-fit: cover; display: block; }
  .spray-badge { position: absolute; bottom: 10px; left: 10px; padding: 6px 12px; border-radius: 8px;
                 font-weight: 700; font-size: 13px; background: rgba(6,182,212,.92); color: #041019; display: none; }
  canvas { width: 100%; height: 370px; background: #09101d; border-radius: 10px; border: 1px solid #1e293b; display: block; }
  .sensor-item { background: #0f172a; padding: 10px; border-radius: 8px; margin-bottom: 8px; font-size: 13px; }
  .mono { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; }
  @media (max-width: 1080px) { .grid { grid-template-columns: 1fr; } }
</style>
</head>
<body>
  <header>
    <h1>AGRI-DRONE 1HA — KHUNG THEO DÕI THỜI GIAN THỰC</h1>
    <div style="display:flex; gap:8px; align-items:center;">
      <span id="conn-pill" class="pill warn">ĐANG KẾT NỐI...</span>
      <span id="safety-pill" class="pill ok">AN TOÀN: CLEAR</span>
    </div>
  </header>

  <div class="grid">
    <!-- Cột 1: Công việc hiện tại, kế tiếp & Pin / Bình thuốc -->
    <div style="display:flex; flex-direction:column; gap:12px;">
      <div class="card">
        <h2>Nhiệm vụ & Kế hoạch tiếp theo</h2>
        <div id="curr-task-box" class="task-box">
          <div class="task-label">Drone đang làm gì</div>
          <div id="curr-task" class="task-text">Đang khởi động hệ thống...</div>
        </div>
        <div class="task-box next">
          <div class="task-label">Công việc tiếp theo drone sẽ làm</div>
          <div id="next-task" class="task-text">Chờ tín hiệu định vị GPS & EKF2</div>
        </div>
      </div>

      <div class="card">
        <h2>Pin & Bình thuốc phun (1000 ml)</h2>
        <div class="metric-row"><span>Mức pin</span><strong id="bat-val" class="mono">--%</strong></div>
        <div class="bar-bg"><div id="bat-bar" class="bar-fill" style="width:0%; background:var(--green);"></div></div>

        <div class="metric-row"><span>Nước trong bình xịt</span><strong id="tank-val" class="mono">1000 / 1000 ml (100%)</strong></div>
        <div class="bar-bg"><div id="tank-bar" class="bar-fill" style="width:100%; background:var(--blue);"></div></div>

        <div class="metric-row"><span>Trạng thái vòi phun</span><strong id="spray-state">TẮT</strong></div>
        <div class="metric-row"><span>Liều lượng / Lưu lượng</span><strong id="spray-dose" class="mono">0 ml/s</strong></div>
        <div class="metric-row"><span>Tổng đã phun</span><strong id="spray-total" class="mono">0.0 ml</strong></div>
      </div>

      <div class="card">
        <h2>Tình trạng bay Drone</h2>
        <div class="metric-row"><span>Chế độ bay (PX4)</span><strong id="flight-mode" class="mono">--</strong></div>
        <div class="metric-row"><span>Tọa độ ENU (E, N)</span><strong id="pose-xy" class="mono">--</strong></div>
        <div class="metric-row"><span>Độ cao (AGL)</span><strong id="alt-agl" class="mono">-- m</strong></div>
        <div class="metric-row"><span>Tốc độ ngang</span><strong id="speed-xy" class="mono">-- m/s</strong></div>
        <div class="metric-row"><span>Góc nghiêng (Roll / Pitch)</span><strong id="tilt-rp" class="mono">--° / --°</strong></div>
      </div>
    </div>

    <!-- Cột 2: Cảm biến phát hiện & Live Camera -->
    <div style="display:flex; flex-direction:column; gap:12px;">
      <div class="card">
        <h2>Camera D435i — Nhận diện sâu bệnh (Đỏ=Nặng / Vàng=Nhẹ)</h2>
        <div class="cam-wrap">
          <img id="cam-img" src="/stream/camera.mjpg" alt="Live Camera D435i" />
          <div id="spray-badge" class="spray-badge">ĐANG PHUN THUỐC...</div>
        </div>
      </div>

      <div class="card">
        <h2>Cảm biến đã phát hiện gì</h2>
        <div class="sensor-item">
          <div class="task-label">Camera RGB-D (HSV + Depth)</div>
          <div id="sensor-cam">Chưa phát hiện vùng sâu bệnh</div>
        </div>
        <div class="sensor-item">
          <div class="task-label">LiDAR 360° (Tránh vật cản)</div>
          <div id="sensor-lidar">Không có vật cản gần</div>
        </div>
        <div class="sensor-item">
          <div class="task-label">Danh sách mục tiêu đã ghi nhận</div>
          <div id="sensor-targets" class="mono" style="font-size:12px; color:#cbd5e1;">(Trống)</div>
        </div>
      </div>
    </div>

    <!-- Cột 3: Bản đồ 2D thời gian thực -->
    <div style="display:flex; flex-direction:column; gap:12px;">
      <div class="card" style="flex:1;">
        <h2>Bản đồ 2D Nông trại 1ha (Thời gian thực)</h2>
        <canvas id="map-canvas" width="640" height="460"></canvas>
        <div style="display:flex; flex-wrap:wrap; gap:10px; margin-top:10px; font-size:12px; color:var(--muted);">
          <span><b style="color:#38bdf8;">●</b> Drone</span>
          <span><b style="color:#22c55e;">■</b> Bãi đáp</span>
          <span><b style="color:#ef4444;">●</b> Vùng bệnh (Đỏ/Vàng)</span>
          <span><b style="color:#f59e0b;">▲</b> Vật cản (D435i/LiDAR) — VC#</span>
          <span><b style="color:#a78bfa;">---</b> Quỹ đạo A*</span>
        </div>
      </div>
    </div>
  </div>

<script>
const canvas = document.getElementById('map-canvas');
const ctx = canvas.getContext('2d');

let cachedDiseaseAreas = [];
let cachedMissionId = '';

function getStableDiseaseAreas(s) {
  const mid = (s && s.decision && s.decision.mission_id) ? String(s.decision.mission_id) : '';
  if (mid && mid !== cachedMissionId) {
    cachedMissionId = mid;
    cachedDiseaseAreas = [];
  }
  const dAreas = (s && s.decision && Array.isArray(s.decision.disease_areas) && s.decision.disease_areas.length > 0)
    ? s.decision.disease_areas : null;
  if (dAreas) {
    cachedDiseaseAreas = dAreas;
    return cachedDiseaseAreas;
  }
  const pAreas = (s && s.perception && Array.isArray(s.perception.disease_areas) && s.perception.disease_areas.length > 0)
    ? s.perception.disease_areas : null;
  if (pAreas) {
    cachedDiseaseAreas = pAreas;
    return cachedDiseaseAreas;
  }
  return cachedDiseaseAreas;
}

function drawMap(s) {
  const W = canvas.width, H = canvas.height;
  ctx.clearRect(0, 0, W, H);
  // Top-down view framing exact 40x40m garden [-20,20] x [-40,0] plus main_pad [0,-56]
  const minX = -32, maxX = 32, minY = -62, maxY = 12;
  const pad = 26;
  const spanX = maxX - minX, spanY = maxY - minY;
  const scale = Math.min((W - pad * 2) / spanX, (H - pad * 2) / spanY);
  const ox = (W - spanX * scale) / 2;
  const oy = (H - spanY * scale) / 2;
  const toPx = (x, y) => [ox + (x - minX) * scale, H - oy - (y - minY) * scale];

  // Grid lines every 5m
  ctx.strokeStyle = '#142033'; ctx.lineWidth = 1;
  for (let gx = -30; gx <= 30; gx += 5) {
    const [px] = toPx(gx, minY);
    ctx.beginPath(); ctx.moveTo(px, oy); ctx.lineTo(px, H - oy); ctx.stroke();
  }
  for (let gy = -60; gy <= 10; gy += 5) {
    const [, py] = toPx(minX, gy);
    ctx.beginPath(); ctx.moveTo(ox, py); ctx.lineTo(W - ox, py); ctx.stroke();
  }

  // 40m x 40m Demo Garden boundary
  const fb = (s.navigation && s.navigation.farm_demo_bounds_xy) || [-25, 25, -45, 5];
  const [fx0, fy1] = toPx(fb[0], fb[3]);
  const [fx1, fy0] = toPx(fb[1], fb[2]);
  ctx.fillStyle = 'rgba(34, 197, 94, 0.06)';
  ctx.fillRect(fx0, fy1, fx1 - fx0, fy0 - fy1);
  ctx.strokeStyle = 'rgba(34, 197, 94, 0.55)'; ctx.lineWidth = 1.5;
  ctx.setLineDash([4, 3]);
  ctx.strokeRect(fx0, fy1, fx1 - fx0, fy0 - fy1);
  ctx.setLineDash([]);
  ctx.fillStyle = '#86efac'; ctx.font = 'bold 11px monospace';
  ctx.fillText('VƯỜN DEMO 50m × 50m (2500 m²)', fx0 + 6, fy1 - 6);

  // Mapped disease areas (ALWAYS unified rectangular boxes, never dots)
  const areas = getStableDiseaseAreas(s);
  if (areas.length > 0) {
    for (const a of areas) {
      if (!a.bbox_xy || a.bbox_xy.length < 4) continue;
      const [ax0, ay1] = toPx(a.bbox_xy[0], a.bbox_xy[3]);
      const [ax1, ay0] = toPx(a.bbox_xy[1], a.bbox_xy[2]);
      const isSev = a.severity === 'severe';
      if (a.sprayed) {
        ctx.fillStyle = 'rgba(34, 197, 94, 0.25)';
        ctx.strokeStyle = '#22c55e';
      } else if (isSev) {
        ctx.fillStyle = 'rgba(239, 68, 68, 0.28)';
        ctx.strokeStyle = '#ef4444';
      } else {
        ctx.fillStyle = 'rgba(250, 204, 21, 0.25)';
        ctx.strokeStyle = '#facc15';
      }
      ctx.lineWidth = 2;
      ctx.fillRect(ax0, ay1, Math.max(8, ax1 - ax0), Math.max(8, ay0 - ay1));
      ctx.strokeRect(ax0, ay1, Math.max(8, ax1 - ax0), Math.max(8, ay0 - ay1));
      ctx.fillStyle = '#f8fafc'; ctx.font = '10px monospace';
      const lbl = `${a.sprayed ? '✓ ' : ''}${Number(a.area_m2 || 0).toFixed(0)}m²`;
      ctx.fillText(lbl, ax0 + 3, ay1 + 12);
    }
  }

  // Mapped obstacles from D435i Depth + LiDAR 360: cluster nearby 1m cells so each obstacle is clearly labeled
  const obsList = (s.navigation && s.navigation.mapped_obstacles_xy) || [];
  const obsVisited = new Array(obsList.length).fill(false);
  const obsClusters = [];
  for (let i = 0; i < obsList.length; i++) {
    if (obsVisited[i]) continue;
    const queue = [i];
    obsVisited[i] = true;
    const pts = [];
    while (queue.length > 0) {
      const idx = queue.pop();
      const cur = obsList[idx];
      pts.push(cur);
      for (let j = 0; j < obsList.length; j++) {
        if (!obsVisited[j]) {
          const dx = Number(obsList[j][0]) - Number(cur[0]);
          const dy = Number(obsList[j][1]) - Number(cur[1]);
          if (Math.hypot(dx, dy) <= 4.2) {
            obsVisited[j] = true;
            queue.push(j);
          }
        }
      }
    }
    let sx = 0, sy = 0;
    for (const p of pts) { sx += Number(p[0]); sy += Number(p[1]); }
    const cx = sx / pts.length, cy = sy / pts.length;
    let maxR = 0.8;
    for (const p of pts) {
      const d = Math.hypot(Number(p[0]) - cx, Number(p[1]) - cy);
      if (d > maxR) maxR = d;
    }
    obsClusters.push({ cx, cy, count: pts.length, rM: Math.min(4.5, maxR + 0.6) });
  }
  obsClusters.sort((a, b) => (a.cx - b.cx) || (a.cy - b.cy));

  for (let k = 0; k < obsClusters.length; k++) {
    const c = obsClusters[k];
    const [oxp, oyp] = toPx(c.cx, c.cy);
    const rPx = Math.max(8, Math.abs(toPx(c.cx + c.rM, c.cy)[0] - oxp));

    // Translucent dashed footprint
    ctx.save();
    ctx.fillStyle = 'rgba(245, 158, 11, 0.16)';
    ctx.strokeStyle = '#f59e0b';
    ctx.lineWidth = 1.4;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.arc(oxp, oyp, rPx, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    ctx.restore();

    // Solid diamond center marker with dark outline
    ctx.fillStyle = '#f59e0b';
    ctx.strokeStyle = '#0f172a';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(oxp, oyp - 5.5);
    ctx.lineTo(oxp + 5.5, oyp);
    ctx.lineTo(oxp, oyp + 5.5);
    ctx.lineTo(oxp - 5.5, oyp);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Explicit obstacle label directly on the 2D map
    const tag = `VC#${k + 1} (${c.cx.toFixed(0)},${c.cy.toFixed(0)}) · ${c.count}ô`;
    ctx.font = 'bold 10px monospace';
    const tw = ctx.measureText(tag).width;
    const lx = (oxp + rPx + 6 + tw > ctx.canvas.width - 4) ? Math.max(4, oxp - rPx - 6 - tw) : (oxp + rPx + 4);
    const ly = Math.max(12, Math.min(ctx.canvas.height - 6, oyp + 3));
    ctx.fillStyle = 'rgba(15, 23, 42, 0.88)';
    ctx.fillRect(lx - 2, ly - 10, tw + 4, 13);
    ctx.fillStyle = '#fbbf24';
    ctx.fillText(tag, lx, ly);
  }
  // Obstacles are ONLY rendered dynamically once detected by D435i depth or 2D LiDAR

  // Full optimal Phase-2 TSP+A* route preview (amber/violet dashed)
  const opt = (s.navigation && s.navigation.optimal_route_enu) || [];
  if (opt.length > 1) {
    ctx.strokeStyle = '#c084fc'; ctx.setLineDash([7, 5]); ctx.lineWidth = 2;
    ctx.beginPath();
    opt.forEach((p, idx) => {
      const [px, py] = toPx(p[0], p[1]);
      if (idx === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    });
    ctx.stroke(); ctx.setLineDash([]);
  }

  // Flight trail (solid light blue)
  const trail = s.trail || [];
  if (trail.length > 1) {
    ctx.strokeStyle = 'rgba(56,189,248,0.45)'; ctx.lineWidth = 2;
    ctx.beginPath();
    trail.forEach((p, idx) => {
      const [px, py] = toPx(p[0], p[1]);
      if (idx === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    });
    ctx.stroke();
  }

  // Active upcoming waypoints (bright cyan dashed)
  const wps = (s.navigation && s.navigation.waypoints_world_enu_m) || [];
  if (wps.length > 0 && s.drone.pose_world_enu) {
    ctx.strokeStyle = '#22d3ee'; ctx.setLineDash([5, 3]); ctx.lineWidth = 2.2;
    ctx.beginPath();
    const [sx, sy] = toPx(s.drone.pose_world_enu[0], s.drone.pose_world_enu[1]);
    ctx.moveTo(sx, sy);
    for (const w of wps) {
      const [wx, wy] = toPx(w[0], w[1]);
      ctx.lineTo(wx, wy);
    }
    ctx.stroke(); ctx.setLineDash([]);
  }

  // Home pad
  const home = (s.drone && s.drone.home_world_enu_m) || [0, -56, 0.35];
  const [hx, hy] = toPx(home[0], home[1]);
  ctx.fillStyle = '#22c55e'; ctx.fillRect(hx - 6, hy - 6, 12, 12);
  ctx.fillStyle = '#86efac'; ctx.font = '10px monospace'; ctx.fillText('main_pad', hx + 9, hy + 4);

  // Drone + ground FOV/spray halo + next-moment carrot vector
  if (s.drone && s.drone.pose_world_enu) {
    const [dx, dy] = toPx(s.drone.pose_world_enu[0], s.drone.pose_world_enu[1]);
    if (s.drone.carrot_enu) {
      const [cx, cy] = toPx(s.drone.carrot_enu[0], s.drone.carrot_enu[1]);
      ctx.strokeStyle = '#a3e635'; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(dx, dy); ctx.lineTo(cx, cy); ctx.stroke();
      ctx.fillStyle = '#a3e635'; ctx.beginPath(); ctx.arc(cx, cy, 3.2, 0, Math.PI * 2); ctx.fill();
    }
    if (s.drone.spray_active) {
      ctx.fillStyle = 'rgba(6,182,212,0.35)';
      ctx.beginPath(); ctx.arc(dx, dy, Math.max(10, 2.2 * scale), 0, Math.PI * 2); ctx.fill();
    } else if (s.decision && s.decision.mission_phase === 'SCOUT') {
      const sw = 7.57 * scale;
      ctx.strokeStyle = 'rgba(56,189,248,0.35)'; ctx.lineWidth = 1;
      ctx.strokeRect(dx - sw, dy - sw * 0.75, sw * 2, sw * 1.5);
    }
    ctx.fillStyle = '#38bdf8';
    ctx.beginPath(); ctx.arc(dx, dy, 6, 0, Math.PI * 2); ctx.fill();
    ctx.strokeStyle = '#fff'; ctx.lineWidth = 2; ctx.stroke();
  }
}

async function poll() {
  try {
    const r = await fetch('/api/state');
    const s = await r.json();
    const d = s.drone || {}, nav = s.navigation || {}, saf = s.safety || {}, dec = s.decision || {}, per = s.perception || {};

    const cp = document.getElementById('conn-pill');
    cp.textContent = d.connected ? 'PX4 ĐÃ KẾT NỐI' : 'CHỜ PX4...';
    cp.className = 'pill ' + (d.connected ? 'ok' : 'warn');

    const sp = document.getElementById('safety-pill');
    const sl = saf.safety_level || nav.safety_level || 'CLEAR';
    sp.textContent = 'AN TOÀN: ' + sl;
    sp.className = 'pill ' + (sl === 'CLEAR' ? 'ok' : (sl === 'CAUTION' ? 'warn' : 'danger'));

    document.getElementById('curr-task').textContent = dec.current_task_vi || 'Đang chờ lệnh điều hướng...';
    document.getElementById('next-task').textContent = dec.next_task_vi || 'Tiếp tục hành trình theo tuyến';
    const cbox = document.getElementById('curr-task-box');
    cbox.className = 'task-box' + (d.spray_active ? ' spraying' : '');

    const bat = Number(d.battery_percent ?? 0);
    document.getElementById('bat-val').textContent = bat.toFixed(1) + '%';
    const bbar = document.getElementById('bat-bar');
    bbar.style.width = Math.max(0, Math.min(100, bat)) + '%';
    bbar.style.background = bat > 40 ? 'var(--green)' : (bat > 25 ? 'var(--yellow)' : 'var(--red)');

    const tCap = Number(d.tank_capacity_ml ?? 1000);
    const tPct = Number(d.tank_percent ?? 100);
    const tRem = d.tank_remaining_ml != null ? Number(d.tank_remaining_ml) : (tCap * tPct / 100.0);
    document.getElementById('tank-val').textContent = `${tRem.toFixed(0)} / ${tCap.toFixed(0)} ml (${tPct.toFixed(1)}%)`;
    const tbar = document.getElementById('tank-bar');
    tbar.style.width = Math.max(0, Math.min(100, tPct)) + '%';
    tbar.style.background = tPct > 30 ? 'var(--blue)' : (tPct > 10 ? 'var(--yellow)' : 'var(--red)');

    const spraying = !!d.spray_active;
    document.getElementById('spray-state').textContent = spraying ? `ĐANG PHUN (${d.spray_level || 'HIGH'})` : 'TẮT';
    document.getElementById('spray-state').style.color = spraying ? 'var(--cyan)' : 'var(--muted)';
    document.getElementById('spray-dose').textContent = spraying ? `${d.spray_rate_ml_s || 0} ml/s (${d.spray_color || ''})` : '0 ml/s';
    document.getElementById('spray-total').textContent = `${Number(d.total_sprayed_ml ?? 0).toFixed(1)} ml`;
    const sbadge = document.getElementById('spray-badge');
    sbadge.style.display = spraying ? 'block' : 'none';
    sbadge.textContent = `ĐANG PHUN ${d.spray_level || ''} (${d.spray_rate_ml_s || 0} ml/s)`;

    document.getElementById('flight-mode').textContent = `${d.flight_mode || '--'} (${dec.mission_phase || 'INIT'})`;
    if (d.pose_world_enu) {
      const homeZ = (d.home_world_enu_m && d.home_world_enu_m[2]) || 0.35;
      document.getElementById('pose-xy').textContent = `${d.pose_world_enu[0].toFixed(2)}, ${d.pose_world_enu[1].toFixed(2)}`;
      document.getElementById('alt-agl').textContent = (d.pose_world_enu[2] - homeZ).toFixed(2) + ' m';
    }
    if (d.velocity_enu_mps) {
      const spd = Math.hypot(d.velocity_enu_mps[0], d.velocity_enu_mps[1]);
      document.getElementById('speed-xy').textContent = spd.toFixed(2) + ' m/s';
    }
    document.getElementById('tilt-rp').textContent = `${Number(d.roll_deg ?? 0).toFixed(1)}° / ${Number(d.pitch_deg ?? 0).toFixed(1)}°`;

    const ld = per.live_detection;
    if (ld && ld.detected) {
      const vn = ld.severity === 'severe' ? 'BỆNH NẶNG (MÀU ĐỎ -> PHUN LIỀU CAO)' : 'BỆNH NHẸ (MÀU VÀNG -> PHUN LIỀU VỪA)';
      document.getElementById('sensor-cam').innerHTML = `<b style="color:${ld.severity==='severe'?'#ef4444':'#facc15'}">${vn}</b> (tin cậy ${(ld.confidence*100).toFixed(0)}%)`;
    } else {
      document.getElementById('sensor-cam').textContent = 'Cây khỏe mạnh / chưa thấy vết bệnh dưới camera';
    }
    const minD = saf.min_obstacle_dist_m ?? nav.min_obstacle_dist_m;
    const cells = nav.lidar_obstacle_cells ?? 0;
    document.getElementById('sensor-lidar').textContent =
      minD != null ? `Vật cản gần nhất: ${Number(minD).toFixed(2)} m | Số ô vật cản nhớ: ${cells} | Mức: ${sl}` : `Thông thoáng | Số ô vật cản nhớ: ${cells}`;

    const areas = getStableDiseaseAreas(s);
    const tlist = areas.map(a => `• ${a.sprayed ? '✓ ' : ''}${a.target_id}: ${a.severity==='severe'?'ĐỎ':'VÀNG'} (${Number(a.area_m2).toFixed(0)}m²) tại [${a.world_xyz_m[0].toFixed(1)}, ${a.world_xyz_m[1].toFixed(1)}]`);
    document.getElementById('sensor-targets').innerHTML = tlist.length ? tlist.join('<br/>') : '(Chưa xác nhận vùng bệnh nào)';

    drawMap(s);
  } catch (e) {}
}
setInterval(poll, 100);
poll();
</script>
</body>
</html>
"""


class DashboardState:
    def __init__(self):
        self.lock = threading.Lock()
        self.drone: Dict[str, Any] = {}
        self.navigation: Dict[str, Any] = {}
        self.safety: Dict[str, Any] = {}
        self.decision: Dict[str, Any] = {}
        self.perception: Dict[str, Any] = {}
        self.trail: List[List[float]] = []
        self.latest_jpeg: Optional[bytes] = None

    def snapshot(self) -> Dict[str, Any]:
        with self.lock:
            return {
                "drone": dict(self.drone),
                "navigation": dict(self.navigation),
                "safety": dict(self.safety),
                "decision": dict(self.decision),
                "perception": dict(self.perception),
                "trail": list(self.trail),
            }


STATE = DashboardState()


class DashboardHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        return  # Keep terminal clean

    def do_GET(self):
        if self.path == "/" or self.path.startswith("/index.html"):
            body = HTML_PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path.startswith("/api/state"):
            body = json.dumps(STATE.snapshot(), ensure_ascii=False).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path.startswith("/stream/camera.mjpg"):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            blank = np.zeros((360, 480, 3), dtype=np.uint8)
            cv2.putText(blank, "Waiting for D435i Camera...", (70, 180), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (140, 160, 190), 2)
            _, blank_buf = cv2.imencode(".jpg", blank)
            blank_bytes = blank_buf.tobytes()
            try:
                while True:
                    with STATE.lock:
                        jpg = STATE.latest_jpeg or blank_bytes
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                    time.sleep(0.12)
            except Exception:
                pass
        else:
            self.send_response(404)
            self.end_headers()


class DashboardNode(Node):
    def __init__(self):
        super().__init__("drone_dashboard_node")
        self.bridge = CvBridge()
        self.create_subscription(String, "/drone/status", self._on_drone, 20)
        self.create_subscription(String, "/navigation/status", self._on_nav, 10)
        self.create_subscription(String, "/navigation/safety", self._on_safety, 20)
        self.create_subscription(String, "/decision/command", self._on_dec, 10)
        self.create_subscription(String, "/perception/targets", self._on_perc, 10)
        self.create_subscription(Image, "/perception/annotated_image", self._on_img, qos_profile_sensor_data)
        self.get_logger().info("Agri-Drone Real-Time Dashboard running at http://127.0.0.1:8088")

    def _on_drone(self, msg: String):
        try:
            d = json.loads(msg.data)
            with STATE.lock:
                STATE.drone = d
                pose = d.get("pose_world_enu")
                if isinstance(pose, list) and len(pose) >= 2:
                    if not STATE.trail or math.hypot(pose[0] - STATE.trail[-1][0], pose[1] - STATE.trail[-1][1]) >= 0.4:
                        STATE.trail.append([round(float(pose[0]), 2), round(float(pose[1]), 2)])
                        if len(STATE.trail) > 400:
                            STATE.trail = STATE.trail[-400:]
        except Exception:
            pass

    def _on_nav(self, msg: String):
        try:
            with STATE.lock:
                STATE.navigation = json.loads(msg.data)
        except Exception:
            pass

    def _on_safety(self, msg: String):
        try:
            with STATE.lock:
                STATE.safety = json.loads(msg.data)
        except Exception:
            pass

    def _on_dec(self, msg: String):
        try:
            with STATE.lock:
                STATE.decision = json.loads(msg.data)
        except Exception:
            pass

    def _on_perc(self, msg: String):
        try:
            with STATE.lock:
                STATE.perception = json.loads(msg.data)
        except Exception:
            pass

    def _on_img(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 78])
            if ok:
                with STATE.lock:
                    STATE.latest_jpeg = buf.tobytes()
        except Exception:
            pass


def main(args=None):
    server = ThreadingHTTPServer(("0.0.0.0", 8088), DashboardHandler)
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    print("[DASHBOARD] Real-time HUD ready at: http://127.0.0.1:8088", flush=True)

    rclpy.init(args=args)
    node = DashboardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
