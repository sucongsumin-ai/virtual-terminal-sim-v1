import React, { useEffect, useMemo, useRef, useState } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { buildObstacleMesh, buildSceneGroup, disposeGroup } from './sceneBuilder';
import { createSceneTextures, disposeSceneTextures } from './sceneMaterials';
import { applySceneLighting, createSceneLighting, fitSceneShadow } from './sceneLighting';
import { openDevice } from '../experiments/Devices';
import { createExperimentLayer, renderExperiment } from '../experiments/sceneLayer';
import { terminalModel } from './robotModels';
import { downloadUgvGlb } from './exportUgvGlb';
import { collectObserveOccluders, createObserveCameraController } from './observeCamera';
import { STATE_LABELS, TERMINALS } from '../terminals';

const MAX_TRAIL_POINTS = 450;
const MAX_PLAN_POINTS = 256;
const BUFFER_DELAY_MS = 75;
const MAX_EXTRAP_MS = 60;

// P2-1：2D 俯视房间名标签（zone id → 中文名）。只标有把握的房间；
// 太小的区域（充电区 2×1.5 m、窄过道 1.1 m 宽、门槛/留空、整块草坪底）不标，
// 字放不下反而糊。标签用 DOM 覆盖层（不用 3D Sprite，避免 OBSERVE 同类问题）。
const ROOM_LABELS = {
  // corridor_lab 科研楼 1F
  west_lobby: '电梯厅',
  main_corridor: '主走廊',
  east_return: '东端转角',
  lab101: '实验室 101',
  lab102: '实验室 102',
  lab103: '实验室 103',
  meeting: '会议室',
  equipment: '设备间',
  // stairwell_2f 多层楼梯间
  f1_corridor: '一层走廊',
  f2_corridor: '二层走廊',
  stairs_flight_1: '楼梯',
  stairs_flight_2: '楼梯',
  half_landing_f0: '楼梯间',
  half_landing_f1: '楼梯间',
  f1_charging: '充电区',
  // campus_mixed 室外园区
  central_plaza: '中心广场',
  road_north: '北环道',
  road_south: '南环道',
  road_west: '西环道',
  road_east: '东环道',
  charging_shed_zone: '充电棚',
  // hybrid_building 室内外一体化
  indoor_hall: '室内大厅',
  outdoor_plaza: '室外广场',
  west_ramp: '西侧坡道',
  east_stairs: '东侧楼梯',
  plaza_grass_island: '中央绿化带',
  indoor_charging: '充电区',
};

// 残留（审阅第六节问题 3）：房间包围盒 = 全部 zone 的并集（回落到场景宽高）。
// 2D 初始缩放与正交相机居中都以它为准，不是整块 40×15 的场景外框。
function getRoomBounds(sceneData) {
  if (!sceneData) return null;
  if (sceneData.zones?.length) {
    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    for (const z of sceneData.zones) {
      const x = z.x ?? 0;
      const y = z.y ?? 0;
      const w = z.w ?? 0;
      const h = z.h ?? 0;
      if (x < minX) minX = x;
      if (x + w > maxX) maxX = x + w;
      if (y < minY) minY = y;
      if (y + h > maxY) maxY = y + h;
    }
    if (Number.isFinite(minX) && maxX > minX && maxY > minY) {
      return {
        x0: minX,
        x1: maxX,
        y0: minY,
        y1: maxY,
        cx: (minX + maxX) / 2,
        cy: (minY + maxY) / 2,
        w: maxX - minX,
        h: maxY - minY,
      };
    }
  }
  const sw = sceneData.width ?? 40;
  const sh = sceneData.height ?? 15;
  return { x0: 0, x1: sw, y0: 0, y1: sh, cx: sw / 2, cy: sh / 2, w: sw, h: sh };
}

// Shortest signed angle difference in degrees (-180..180) to prevent +/-180 spin glitch
function shortestAngleDeltaDeg(currentDeg, targetDeg) {
  return ((((targetDeg - currentDeg) % 360) + 540) % 360) - 180;
}

function createLineBuffer(maxPoints, material) {
  const positions = new Float32Array(maxPoints * 3);
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  geometry.setDrawRange(0, 0);
  const line = new THREE.Line(geometry, material);
  line.frustumCulled = false;
  return { line, geometry, positions, maxPoints, count: 0 };
}

function writePointsToLineBuffer(buf, pts, computeDash = false) {
  const n = Math.min(pts.length, buf.maxPoints);
  const arr = buf.positions;
  for (let i = 0; i < n; i++) {
    arr[i * 3] = pts[i][0];
    arr[i * 3 + 1] = pts[i][1];
    arr[i * 3 + 2] = pts[i][2];
  }
  buf.count = n;
  buf.geometry.setDrawRange(0, n);
  buf.geometry.attributes.position.needsUpdate = true;
  if (computeDash && n >= 2) {
    buf.line.computeLineDistances();
  }
}

function createPulseMarker(colorHex) {
  const group = new THREE.Group();
  const core = new THREE.Mesh(
    new THREE.RingGeometry(0.18, 0.3, 24),
    new THREE.MeshBasicMaterial({ color: colorHex, side: THREE.DoubleSide, transparent: true, opacity: 0.9 })
  );
  core.rotation.x = -Math.PI / 2;
  const waveMat = new THREE.MeshBasicMaterial({
    color: colorHex,
    side: THREE.DoubleSide,
    transparent: true,
    opacity: 0.6,
    depthWrite: false,
  });
  const wave = new THREE.Mesh(new THREE.RingGeometry(0.32, 0.44, 24), waveMat);
  wave.rotation.x = -Math.PI / 2;
  group.add(core, wave);
  group.visible = false;
  return { group, wave, waveMat };
}

function showPulseMarker(pulse, point, now) {
  pulse.group.visible = true;
  pulse.group.position.set(point[0], point[2] + 0.045, point[1]);
  const phase = (now * 0.0022) % 1;
  const scale = .85 + phase * 1.15;
  pulse.wave.scale.set(scale, scale, 1);
  pulse.waveMat.opacity = (1 - phase) * 0.7;
}

function createCoopBeam(pairMode = false) {
  const positions = new Float32Array(6);
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  const distanceAttribute = new THREE.BufferAttribute(new Float32Array(2), 1);
  geometry.setAttribute('lineDistance', distanceAttribute);
  const material = new THREE.LineDashedMaterial({
    color: 0x06b6d4,
    dashSize: 0.36,
    gapSize: 0.18,
    transparent: true,
    opacity: 0.92,
    depthTest: !pairMode,
  });
  const line = new THREE.Line(geometry, material);
  line.frustumCulled = false;

  // Midpoint badge sprite (pair mode: wider canvas, the label also carries the rate)
  const canvas = document.createElement('canvas');
  canvas.width = pairMode ? 320 : 192;
  canvas.height = 54;
  const ctx = canvas.getContext('2d');
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false }));
  sprite.scale.set(pairMode ? 1.72 : 1.32, pairMode ? 0.29 : 0.37, 1);

  const group = new THREE.Group();
  group.add(line, sprite);
  const cones = [];
  // 精修：射线管化加粗（LineBasicMaterial 线宽恒 1px，投影/截图几乎不可见）。
  // 28 段圆柱池：LoS 全显绿实线，NLoS 红白相间虚线段；外加一层低透明辉光管。
  const segmentCount = 28;
  let beamSegments = null;
  let beamGlow = null;
  const a = new THREE.Vector3(), dir = new THREE.Vector3(), up = new THREE.Vector3(0, 1, 0);
  const unit = new THREE.Vector3(), quat = new THREE.Quaternion();
  const segment = new THREE.Object3D();
  if (pairMode) {
    const segGeo = new THREE.CylinderGeometry(0.042, 0.042, 1, 10, 1, true);
    const segMat = new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.96, depthTest: false });
    beamSegments = new THREE.InstancedMesh(segGeo, segMat, segmentCount);
    beamSegments.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
    beamSegments.renderOrder = 18;
    beamSegments.frustumCulled = false;
    group.add(beamSegments);
    beamGlow = new THREE.Mesh(
      new THREE.CylinderGeometry(0.105, 0.105, 1, 12, 1, true),
      new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.16, depthTest: false, depthWrite: false }),
    );
    beamGlow.renderOrder = 17;
    beamGlow.frustumCulled = false;
    group.add(beamGlow);
  }
  if (pairMode) {
    group.name = 'PairAlignmentBeam';
    // The antenna anchor's local +X is the radiating face normal.
    const coneGeometry = new THREE.ConeGeometry(0.17, 1, 24, 1, true);
    coneGeometry.rotateZ(Math.PI / 2).translate(0.5, 0, 0);
    const coneMaterial = new THREE.MeshBasicMaterial({
      transparent: true,
      opacity: 0.08,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    cones.push(new THREE.Mesh(coneGeometry, coneMaterial), new THREE.Mesh(coneGeometry, coneMaterial));
    group.add(...cones);
  }
  group.visible = false;

  let lastText = '';
  // extra（双车链路专用）：{ colorHex, dashed, label }，颜色按链路等级，
  // NLoS 时红色虚线，中点浮标写 SNR + 等级（如“NLoS · SNR 56 dB · 中”）。
  const update = (p1, p2, distM, mode = 'LOCKED', extra = null) => {
    positions[0] = p1[0];
    positions[1] = p1[1];
    positions[2] = p1[2];
    positions[3] = p2[0];
    positions[4] = p2[1];
    positions[5] = p2[2];
    geometry.attributes.position.needsUpdate = true;
    a.set(p1[0], p1[1], p1[2]);
    dir.set(p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]);
    const len = Math.max(dir.length(), 1e-4);
    distanceAttribute.setX(1, len);
    distanceAttribute.needsUpdate = true;

    const isWarn = mode === 'WARN';
    const strength = extra?.strength ?? 1;
    const isAligning = mode === 'ALIGNING';
    const colorHex = extra?.colorHex ?? (isWarn ? 0xef4444 : isAligning ? 0xf59e0b : 0x10b981);
    const dashed = extra?.dashed ?? !(pairMode && !isWarn);
    material.color.setHex(colorHex);
    material.gapSize = dashed ? 0.18 : 0;
    if (pairMode) {
      material.opacity = (isWarn ? 0.92 : 0.72) * strength;
      cones[0].material.color.copy(material.color);
      cones[0].material.opacity = 0.08 * strength;
    }

    if (beamSegments) {
      quat.setFromUnitVectors(up, unit.copy(dir).normalize());
      const stride = dashed ? 2 : 1;
      const segLen = len / segmentCount;
      beamSegments.count = segmentCount / stride;
      beamSegments.material.color.setHex(colorHex);
      beamSegments.material.opacity = 0.96 * strength;
      segment.quaternion.copy(quat);
      segment.scale.set(1, segLen * (dashed ? 0.92 : 1.02), 1);
      for (let i = 0; i < beamSegments.count; i++) {
        segment.position.copy(a).addScaledVector(dir, (i * stride + 0.5) / segmentCount);
        segment.updateMatrix();
        beamSegments.setMatrixAt(i, segment.matrix);
      }
      beamSegments.instanceMatrix.needsUpdate = true;
      beamGlow.material.color.setHex(colorHex);
      beamGlow.material.opacity = 0.16 * strength;
      beamGlow.position.copy(a).addScaledVector(dir, 0.5);
      beamGlow.quaternion.copy(quat);
      beamGlow.scale.set(1, len, 1);
    }
    sprite.position.set((p1[0] + p2[0]) / 2, (p1[1] + p2[1]) / 2 + (pairMode ? 0.64 : 0.34), (p1[2] + p2[2]) / 2);
    const label = extra?.label ?? `${distM.toFixed(1)} m${isWarn ? ' !' : ''}`;
    const key = `${label}|${colorHex}|${dashed}`;
    if (key !== lastText) {
      lastText = key;
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      ctx.fillStyle = isWarn
        ? 'rgba(185, 28, 28, 0.9)'
        : isAligning
        ? 'rgba(180, 83, 9, 0.9)'
        : 'rgba(15, 118, 110, 0.9)';
      ctx.beginPath();
      ctx.roundRect(4, 4, canvas.width - 8, 46, 12);
      ctx.fill();
      ctx.strokeStyle = isWarn ? '#fca5a5' : isAligning ? '#fcd34d' : '#5eead4';
      ctx.lineWidth = 3;
      ctx.stroke();
      ctx.fillStyle = '#ffffff';
      ctx.font = 'bold 24px Consolas, monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(label, canvas.width / 2, 28);
      tex.needsUpdate = true;
    }
    group.visible = true;
  };

  // OBSERVE 下相机离终端只有约 3.5 m，固定世界尺寸的中点浮标同样会挡视线
  // （与状态浮标同类问题）；隐藏浮标只影响 3D 牌子，链路数字仍在右侧卡片里。
  const setBadgeVisible = (visible) => {
    sprite.visible = visible;
  };

  return { group, update, cones, setBadgeVisible };
}

function updatePairBeam(beam, link, anchors, start, end, mode, strength = 1) {
  const distance = link.distance_3d_m ?? start.distanceTo(end);
  const isNlos = link.los_status === 'NLoS';
  const aligned = link.is_aligned ?? true;
  const grade = link.link_grade ?? '—';
  const snr = Number.isFinite(link.snr_db) ? link.snr_db.toFixed(0) : '—';
  const color = grade === '中' ? 0xf59e0b : grade === '差' ? 0xef4444 : 0x10b981;
  beam.update(start.toArray(), end.toArray(), distance, isNlos ? 'WARN' : aligned ? 'LOCKED' : 'ALIGNING', {
    colorHex: isNlos ? 0xef4444 : aligned ? color : 0xf59e0b,
    dashed: isNlos || !aligned,
    label: `${isNlos ? 'NLoS' : distance.toFixed(1) + ' m'} · SNR ${snr} dB · ${grade}`,
    strength,
  });
  beam.setBadgeVisible(strength === 1 && (mode === '3D' || mode === '2D'));
  const length = Math.min(distance * 0.3, 2.2);
  beam.cones.forEach((cone, i) => {
    cone.visible = mode !== '2D' && length > 0 && Boolean(anchors[i]);
    if (!cone.visible) return;
    cone.position.copy(i === 0 ? start : end);
    anchors[i].getWorldQuaternion(cone.quaternion);
    cone.scale.setScalar(length);
  });
}


// 第 4 步遮挡交点标记：位置/顶高只用后端 blockers 明细，前端不做射线求交。
// 红色脉冲圈 + 叉 + 竖线（地面→顶高）+ 小标签；LoS 时整组隐藏自动消失。
function createBlockerMarker() {
  const group = new THREE.Group();
  const ringMat = new THREE.MeshBasicMaterial({
    color: 0xdc2626, side: THREE.DoubleSide, transparent: true, opacity: 0.95, depthTest: false,
  });
  const ring = new THREE.Mesh(new THREE.RingGeometry(0.16, 0.24, 28), ringMat);
  ring.renderOrder = 20;
  const crossMat = new THREE.LineBasicMaterial({ color: 0xdc2626, depthTest: false, transparent: true, opacity: 0.95 });
  const crossGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(-0.22, -0.22, 0), new THREE.Vector3(0.22, 0.22, 0),
    new THREE.Vector3(-0.22, 0.22, 0), new THREE.Vector3(0.22, -0.22, 0),
  ]);
  const cross = new THREE.LineSegments(crossGeo, crossMat);
  cross.renderOrder = 21;
  const stemGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0, 0, 0), new THREE.Vector3(0, 1, 0),
  ]);
  const stem = new THREE.Line(stemGeo, new THREE.LineDashedMaterial({
    color: 0xdc2626, dashSize: 0.12, gapSize: 0.08, transparent: true, opacity: 0.75, depthTest: false,
  }));
  stem.renderOrder = 19;
  const topTick = new THREE.Mesh(
    new THREE.BoxGeometry(0.34, 0.035, 0.035),
    new THREE.MeshBasicMaterial({ color: 0xdc2626, depthTest: false, transparent: true, opacity: 0.9 }),
  );
  topTick.renderOrder = 20;

  const canvas = document.createElement('canvas');
  canvas.width = 300; canvas.height = 56;
  const ctx = canvas.getContext('2d');
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  const label = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false }));
  label.scale.set(1.28, 0.24, 1);
  label.renderOrder = 22;
  group.add(ring, cross, stem, topTick, label);
  group.visible = false;

  let lastText = '';
  const update = (blocker, nowMs, camera) => {
    // 后端坐标 (x, y, z-up) → Three (x, z, y)
    group.position.set(blocker.x, blocker.z, blocker.y);
    const topY = blocker.top_z - blocker.z;
    stem.scale.set(1, Math.max(0.01, blocker.z), 1);
    stem.position.set(0, -blocker.z, 0);
    stem.computeLineDistances();
    topTick.position.set(0, topY, 0);
    label.position.set(0, Math.max(topY, 0) + 0.12, 1.15);
    const pulse = 1 + 0.16 * Math.sin(nowMs * 0.006);
    ring.scale.setScalar(pulse);
    if (camera) {
      ring.quaternion.copy(camera.quaternion);
      cross.quaternion.copy(camera.quaternion);
    }
    const text = `遮挡交点 · ${blocker.label} · 顶高 ${Number(blocker.top_z).toFixed(2)} m`;
    if (text !== lastText) {
      lastText = text;
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      ctx.fillStyle = 'rgba(185, 28, 28, 0.92)';
      ctx.beginPath(); ctx.roundRect(3, 5, canvas.width - 6, 46, 11); ctx.fill();
      ctx.strokeStyle = '#fca5a5'; ctx.lineWidth = 2.5; ctx.stroke();
      ctx.fillStyle = '#ffffff';
      ctx.font = 'bold 21px "Segoe UI", "Microsoft YaHei", sans-serif';
      ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
      ctx.fillText(text, canvas.width / 2, 29, canvas.width - 18);
      tex.needsUpdate = true;
    }
    group.visible = true;
  };
  return { group, update, hide: () => { group.visible = false; } };
}

// 热力图/候选点图层（第 5 步实现，复用第 4 步预留注册表与网格契约）：
// 数据契约：后端下发规则网格 [{x, y, snr_db, los_status, walkable}]
// （后端批量计算，前端只按门限分档着色，不重复链路公式），坐标系与
// 场景 JSON 一致 (x, y, z-up)。候选点为后端评分表 Top 候选+选中点。
function heatmapColor(snr, trigger, recovery) {
  if (snr > recovery) return new THREE.Color(0x22c55e);
  if (snr >= trigger) return new THREE.Color(0xa3e635);
  if (snr >= 40) return new THREE.Color(0xf59e0b);
  return new THREE.Color(0xef4444);
}

function createLayerRegistry(scene) {
  const layers = {};
  for (const name of ['beam', 'trail', 'blockers', 'heatmap', 'candidates']) {
    const group = new THREE.Group();
    group.name = `Layer:${name}`;
    layers[name] = { group, visible: name !== 'heatmap' && name !== 'candidates' };
    group.visible = layers[name].visible;
    scene.add(group);
  }
  const clearGroup = (group) => {
    while (group.children.length) {
      const child = group.children.pop();
      child.geometry?.dispose?.();
      if (Array.isArray(child.material)) child.material.forEach((m) => m.dispose?.());
      else child.material?.dispose?.();
      group.remove(child);
    }
  };
  return {
    layers,
    setVisible(name, visible) {
      if (layers[name]) { layers[name].visible = visible; layers[name].group.visible = visible; }
    },
    setHeatmapLayer(grid) {
      const group = layers.heatmap.group;
      clearGroup(group);
      if (!grid?.cells?.length) return;
      const cells = grid.cells.filter((c) => c.walkable);
      if (!cells.length) return;
      const step = grid.step_m || 1.0;
      const geo = new THREE.PlaneGeometry(step * 0.96, step * 0.96);
      geo.rotateX(-Math.PI / 2);
      const mat = new THREE.MeshBasicMaterial({
        transparent: true, opacity: 0.5, depthWrite: false,
      });
      const mesh = new THREE.InstancedMesh(geo, mat, cells.length);
      const dummy = new THREE.Object3D();
      cells.forEach((cell, i) => {
        dummy.position.set(cell.x, 0.04, cell.y);
        dummy.updateMatrix();
        mesh.setMatrixAt(i, dummy.matrix);
        mesh.setColorAt(i, heatmapColor(
          cell.snr_db, grid.trigger_snr_db ?? 60, grid.recovery_snr_db ?? 65));
      });
      mesh.instanceMatrix.needsUpdate = true;
      if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true;
      mesh.renderOrder = 2;
      group.add(mesh);
    },
    setCandidateLayer(points, selected) {
      const group = layers.candidates.group;
      clearGroup(group);
      const isSelected = (pt) => selected
        && Math.abs(pt.x - selected.x) < 1e-6 && Math.abs(pt.y - selected.y) < 1e-6;
      for (const pt of points || []) {
        const sel = isSelected(pt);
        const ring = new THREE.Mesh(
          new THREE.RingGeometry(sel ? 0.55 : 0.34, sel ? 0.72 : 0.44, 40),
          new THREE.MeshBasicMaterial({
            color: sel ? 0x16a34a : 0x7c3aed, transparent: true,
            opacity: sel ? 0.95 : 0.75, depthWrite: false, side: THREE.DoubleSide,
          }));
        ring.rotation.x = -Math.PI / 2;
        ring.position.set(pt.x, 0.06, pt.y);
        ring.renderOrder = 3;
        group.add(ring);
        const dot = new THREE.Mesh(
          new THREE.SphereGeometry(sel ? 0.2 : 0.12, 18, 14),
          new THREE.MeshBasicMaterial({ color: sel ? 0x16a34a : 0x7c3aed }));
        dot.position.set(pt.x, sel ? 0.55 : 0.35, pt.y);
        group.add(dot);
        if (sel) {
          const beam = new THREE.Mesh(
            new THREE.CylinderGeometry(0.05, 0.05, 1.6, 10),
            new THREE.MeshBasicMaterial({
              color: 0x16a34a, transparent: true, opacity: 0.55, depthWrite: false,
            }));
          beam.position.set(pt.x, 0.85, pt.y);
          group.add(beam);
        }
      }
    },
  };
}

const SceneViewport = React.memo(function SceneViewport({
  sceneData,
  seriesActive = false,
  labData = null,
  labFrame = null,
  labClock = null,
  labPlaying = false,
  liveTelemetryRef,
  subscribeTelemetry,
  obstacles,
  viewMode, // 'COMM' 通信观察 | '3D' 全景 | '2D' 地图 | 'OBSERVE' 跟随
  onViewModeChange,
  activeFloor, // floor_idx or 'ALL'
  selectedTerminal = 'ugv_01',
  onSelectTerminal,
  draftWaypoints,
  pickMode = false,
  onExitPickMode,
  focusRequest = null,
  onMapClick,
  onFloorChange,
  heatmapData = null,
  heatmapVisible = false,
  candidatePoints = null,
  selectedCandidate = null,
}) {
  const shownTerminals = seriesActive ? Object.keys(labFrame?.terminals || {}) : Object.keys(TERMINALS);
  const is2D = viewMode === '2D';
  const observing = viewMode === 'OBSERVE';
  const commView = viewMode === 'COMM';
  const obstacleKey = JSON.stringify(obstacles || []);

  const [cutaway, setCutaway] = useState(true);
  const [observeAutoCutaway, setObserveAutoCutaway] = useState(false);
  const [enhanced, setEnhanced] = useState(false);
  const [exportStatus, setExportStatus] = useState(null);
  // 3D 聚焦的终端（点「聚焦 ugv_01/ugv_02」后）：链路 HUD 只在聚焦/跟随下显示，
  // 全景下不显示；用户一拖动镜头即取消聚焦。
  const [focusedId, setFocusedId] = useState(null);
  const [menuOpen, setMenuOpen] = useState(false);
  const [legendOpen, setLegendOpen] = useState(false);
  // 链路 HUD 的两个 DOM 芯片（ugv_01 / ugv_02 头顶），由渲染循环直接定位，不走 React 重渲染。
  const linkHudElsRef = useRef({});
  // P2-1：2D 房间名标签的 DOM 元素与列表，同样由渲染循环按正交相机投影定位。
  const roomLabelElsRef = useRef({});
  const roomLabelsRef = useRef([]);
  // P2-1：2D 房间名标签列表（随场景/楼层变）。只取有名字且够大的房间（w、h 均 ≥ 2.5 m），
  // 楼层过滤跟 2D 楼层显隐一致（activeFloor 为 ALL 时全显）。
  const roomLabelList = useMemo(() => {
    if (!sceneData?.zones) return [];
    return sceneData.zones
      .filter((z) => ROOM_LABELS[z.id] && (z.w ?? 0) >= 2.5 && (z.h ?? 0) >= 2.5)
      .filter((z) => activeFloor === 'ALL' || (z.floor_idx ?? 0) === Number(activeFloor))
      .map((z) => ({
        key: `${sceneData.scene_id}:${z.id}`,
        label: ROOM_LABELS[z.id],
        x: z.x + z.w / 2,
        z: z.y + z.h / 2,
        // 残留2：只有“电梯厅”与 P01 航点撞（中心只差 1 m）。
        // 该标签改窄排两行（“电梯”/“厅”，宽 24 px），字形右缘
        // 离 P01 圆左缘约 1 px，位置（房间中心）不动。
        narrow: z.id === 'west_lobby',
        // 评审后整改 P06：只有“东端转角”与 P06 航点撞（标签中心与
        // P06 中心横向重合、纵向只差约 0.5 m ≈ 10 px，26 px 的圆盖住
        // “端转”二字）。标签整体上移 24 px 让开圆（标签半高约 10 px，
        // 上移后标签下缘离圆上缘约 11 px），标签中心仍在房间内、一眼
        // 认得出是哪个房间。不动航点（场景数据），不改 z-index（不让
        // 标签白底盖住航点圆），不试窄排两行（纵向压，两行只会压更多）。
        // 偏移量是屏幕像素，与缩放无关。
        // 评审后整改 P01（续）：左对齐只修好了第二行“厅”（间隙 6.8 px），
        // 但字形级量测发现第一行“梯”右半一直被 P01 圆盖住（1280 下重叠
        // 5.2 px、1152 下 7.9 px，残留 2 验收只量了“厅”所以漏测，旧截图
        // 放大看“梯”右半确实被吃掉）。“电梯”占满整行内容宽，盒内对齐
        // 移不动它，缩圆/缩字都让不开，只能把标签盒整体移开。单上移
        // 16 px 在 1280 让开了、却在 1152 顶到 P08（1152 下 P08 与 P01
        // 两圆之间垂直窗口只剩 19.4 px、装不下 17 px 高的字形），故改
        // 左 6 px + 上 14 px：两宽度下“梯”字形离两圆都 ≥3.8 px，“厅”
        // 间隙 6.8/4.1 px 不变；标签中心仍在 7×7 m 电梯厅房间内，横向
        // 只偏 0.3 m。任务书“不移动标签中心”按字面做不到——该约束是
        // 按“只有厅 0.8 px 间隙”的旧认识写的，新发现的梯重叠没有不
        // 动中心的修法；此处取最小移动，见验收文件。
        dxPx: z.id === 'west_lobby' ? -6 : 0,
        dyPx: z.id === 'east_return' ? -24 : z.id === 'west_lobby' ? -14 : 0,
      }));
  }, [sceneData, activeFloor]);

  useEffect(() => {
    roomLabelsRef.current = roomLabelList;
  }, [roomLabelList]);

  // 残留（审阅第六节问题 2）：2D 航点 DOM 标记——空心圆 + 数字（P01/P02/P03
  // 直接写在圆里，12 px），不用 3D Sprite 药丸（2D 下已在 sceneBuilder.setView
  // 里隐藏）。狗专用航点（楼梯/草地/窄道）用橙色边框+橙字，其余蓝色；
  // 终端用 3D 脚下圆盘 + 白描边，航点用空心圆——形状区分，不只用颜色区分。
  // 楼层过滤跟房间标签一致（activeFloor 为 ALL 时全显）。
  const waypointMarkerElsRef = useRef({});
  const waypointMarkersRef = useRef([]);
  const waypointMarkerList = useMemo(() => {
    if (!sceneData?.waypoints) return [];
    return sceneData.waypoints
      .filter((wp) => activeFloor === 'ALL' || (wp.floor_idx ?? 0) === Number(activeFloor))
      .map((wp) => ({
        key: `${sceneData.scene_id}:${wp.point_id}`,
        label: wp.point_id,
        x: wp.x,
        z: wp.y,
        dogOnly: ['STAIRS', 'GRASS_GRAVEL', 'NARROW_PASS'].includes(wp.terrain),
      }));
  }, [sceneData, activeFloor]);

  useEffect(() => {
    waypointMarkersRef.current = waypointMarkerList;
  }, [waypointMarkerList]);
  // OBSERVE 模式下跟随终端的状态（名字/状态/电量），由右上角 DOM 芯片显示；
  // 遥测经 ref 以 20 Hz 到达，这里 500 ms 采样一次即可，避免高频重渲染。
  const [observeTag, setObserveTag] = useState(null);
  const seriesObserved = seriesActive ? labFrame?.terminals[selectedTerminal] : null;
  const observed = seriesActive ? seriesObserved && {
    id: seriesObserved.terminal_id,
    state: STATE_LABELS[seriesObserved.task_state],
    battery: seriesObserved.battery_pct == null ? null : Math.round(seriesObserved.battery_pct),
  } : observeTag;

  useEffect(() => {
    if (!observing || seriesActive) {
      setObserveTag(null);
      return undefined;
    }
    const read = () => {
      const d = liveTelRef.current?.current?.terminals?.[selectedTerminal];
      if (!d) return;
      const next = {
        id: d.terminal_id || selectedTerminal,
        state: d.task_state || '—',
        battery: Math.round(d.battery_pct ?? 0),
      };
      setObserveTag((prev) =>
        prev && prev.id === next.id && prev.state === next.state && prev.battery === next.battery
          ? prev
          : next
      );
    };
    read();
    const timer = setInterval(read, 500);
    return () => clearInterval(timer);
  }, [observing, selectedTerminal, seriesActive]);

  const containerRef = useRef(null);
  const liveTelRef = useRef(liveTelemetryRef);
  liveTelRef.current = liveTelemetryRef;
  const subscribeRef = useRef(subscribeTelemetry);
  subscribeRef.current = subscribeTelemetry;

  const stateRef = useRef({
    sceneData,
    viewMode,
    activeFloor,
    selectedTerminal,
    pickMode,
    onMapClick,
    cutaway,
    observeAutoCutaway,
    enhanced,
  });
  stateRef.current = {
    sceneData,
    seriesActive,
    labFrame,
    labClock,
    labPlaying,
    viewMode,
    activeFloor,
    selectedTerminal,
    pickMode,
    onMapClick,
    cutaway,
    observeAutoCutaway,
    enhanced,
    focusedId,
    heatmapData,
    heatmapVisible,
    candidatePoints,
  };

  const threeRef = useRef(null);

  // Trigger smooth camera fly-to (automatically cancelled if user drags/zooms)
  const flyTo = (camPos, targetPos) => {
    const t = threeRef.current;
    if (!t || !['3D', 'COMM'].includes(stateRef.current.viewMode)) return;
    t.flyAnim = {
      startPos: t.perspCam.position.clone(),
      startTarget: t.controls.target.clone(),
      endPos: camPos.clone(),
      endTarget: targetPos.clone(),
      startTime: performance.now(),
      duration: 460,
    };
  };

  const getOverviewCamera = (sd) => {
    const cx = sd.width / 2;
    const cy = sd.height / 2;
    const span = Math.max(sd.width, sd.height);
    if (sd.scene_id === 'open_range') {
      const aspect = threeRef.current?.perspCam.aspect || 1;
      const size = Math.max(sd.height, sd.width / Math.max(.5, aspect));
      return { pos: new THREE.Vector3(cx, size * 1.35, cy + size * .5), target: new THREE.Vector3(cx, 0, cy) };
    }
    // Clean 3/4 architectural sandbox vantage point framing full map including west spawns
    return {
      pos: new THREE.Vector3(cx - span * 0.06, span * 0.5, cy + span * 0.6),
      target: new THREE.Vector3(cx, 0.6, cy),
    };
  };

  const handleExportUgv = async () => {
    const id = selectedTerminal === 'ugv_02' ? 'ugv_02' : 'ugv_01';
    const model = threeRef.current?.models[id];
    if (!model) return;
    setExportStatus('pending');
    try {
      const official = await downloadUgvGlb(model, id);
      setExportStatus(official ? null : 'fallback');
    } catch {
      setExportStatus('failed');
    }
  };

  // 通信观察取景：双车中点为中心，距离随双车间距缩放，
  // 保证双车、天线、两者之间的障碍物与射线同框。
  const getCommCamera = () => {
    const { sceneData: sd, labFrame: experiment } = stateRef.current;
    const vs1 = threeRef.current?.visualStates?.ugv_01;
    const vs2 = threeRef.current?.visualStates?.ugv_02;
    let cx = sd ? sd.width / 2 : 20;
    let cy = sd ? sd.height / 2 : 7.5;
    let span = 6;
    const sp1 = sd?.spawns?.ugv_01;
    const sp2 = sd?.spawns?.ugv_02;
    const point = key => {
      const p = experiment?.frame[key];
      return p && { x: p[0], y: p[1] };
    };
    const p1 = point('a') ?? (vs1 ? vs1.pose : sp1);
    const p2 = point('b') ?? (vs2 ? vs2.pose : sp2);
    if (p1 && p2) {
      cx = (p1.x + p2.x) / 2;
      cy = (p1.y + p2.y) / 2;
      span = Math.max(3.5, Math.hypot(p1.x - p2.x, p1.y - p2.y));
    }
    const target = new THREE.Vector3(cx, 0.65, cy);
    const pos = new THREE.Vector3(
      cx - span * 0.2 - 0.7,
      span * 1.34 + 4.6,
      cy + span * 0.88 + 3.2,
    );
    return { pos, target };
  };

  const handleFocusOverview = () => {
    const sd = stateRef.current.sceneData;
    if (!sd) return;
    setFocusedId(null);
    if (stateRef.current.viewMode !== '3D') {
      // 切到全景后由相机 effect 自动拉远到全景机位（修复旧版不拉远）。
      onViewModeChange?.('3D');
      return;
    }
    const { pos, target } = getOverviewCamera(sd);
    flyTo(pos, target);
  };

  const handleFocusComm = () => {
    setFocusedId(null);
    if (stateRef.current.viewMode !== 'COMM') {
      onViewModeChange?.('COMM');
      return;
    }
    const { pos, target } = getCommCamera();
    flyTo(pos, target);
  };

  const handleFocusRobot = (tid) => {
    const t = threeRef.current;
    const { seriesActive: isLocalRun, labFrame: localFrame } = stateRef.current;
    const data = (isLocalRun ? localFrame : liveTelRef.current?.current)?.terminals?.[tid];
    if (!t || !data) return;
    if (stateRef.current.viewMode !== 'OBSERVE') {
      setFocusedId(tid);
      const target = new THREE.Vector3(data.pose.x, (data.pose.z || 0) + 0.55, data.pose.y);
      const offset = TERMINALS[tid].isUgv ? new THREE.Vector3(-4.2, 3.6, 4.8) : new THREE.Vector3(-3.6, 3.1, 4.2);
      flyTo(target.clone().add(offset), target);
    }
    onSelectTerminal?.(tid);
  };

  useEffect(() => {
    if (focusRequest?.terminalId) {
      handleFocusRobot(focusRequest.terminalId);
    }
  }, [focusRequest]);

  // Renderer, lighting and texture resources live for the lifetime of the viewport.
  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0xf0f4f8);

    const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1));
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.06;
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    renderer.shadowMap.autoUpdate = false;
    container.appendChild(renderer.domElement);

    // Subtle studio reflection environment for crisp metallic & architectural readability
    const pmrem = new THREE.PMREMGenerator(renderer);
    const room = new RoomEnvironment();
    const environment = pmrem.fromScene(room, 0.04);
    scene.environment = environment.texture;
    room.dispose();
    pmrem.dispose();
    const textures = createSceneTextures();

    const perspCam = new THREE.PerspectiveCamera(44, 1, 0.1, 1500);
    const orthoCam = new THREE.OrthographicCamera(-25, 25, 15, -15, 0.1, 200);
    const observeCtrl = createObserveCameraController();

    const controls = new OrbitControls(perspCam, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.075;
    controls.screenSpacePanning = false; // Ground-plane panning eliminates vertical drift
    controls.minDistance = 2.4;
    controls.maxDistance = 95;
    controls.maxPolarAngle = Math.PI / 2 - 0.04;

    const lighting = createSceneLighting(scene);

    const sceneHolder = new THREE.Group();
    const obstacleGroup = new THREE.Group();
    const pathGroup = new THREE.Group();
    const draftGroup = new THREE.Group();
    const experimentGroup = new THREE.Group();
    scene.add(sceneHolder, obstacleGroup, pathGroup, draftGroup, experimentGroup);

    // Update the dog first so the existing car-dog demo can aim at its current visual pose.
    const robotDefs = ['dog_01', 'ugv_01', 'ugv_02'].map((id) => {
      const { isUgv, color } = TERMINALS[id];
      const model = terminalModel(id);
      model.root.visible = false;
      scene.add(model.root);
      const statusTag = model.root.children.find((child) => child.isSprite);
      if (statusTag) statusTag.userData.baseScale = statusTag.scale.clone();
      return { id, model, isUgv, color, statusTag };
    });
    const models = Object.fromEntries(robotDefs.map(({ id, model }) => [id, model]));
    const ugv = models.ugv_01;

    // Allocate all route buffers once.
    const pathBuffers = Object.fromEntries(robotDefs.map(({ id, color }) => [
      id,
      {
        trail: createLineBuffer(
          MAX_TRAIL_POINTS,
          new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.7 })
        ),
        plan: createLineBuffer(
          MAX_PLAN_POINTS,
          new THREE.LineDashedMaterial({ color, dashSize: 0.48, gapSize: 0.24 })
        ),
        pulse: createPulseMarker(color),
        trailKey: '',
        trailPoints: [],
      },
    ]));
    for (const pb of Object.values(pathBuffers)) {
      pathGroup.add(pb.trail.line, pb.plan.line, pb.pulse.group);
    }
    const coopBeam = createCoopBeam();
    const pairBeam = createCoopBeam(true);
    const relayBeam = createCoopBeam(true);
    const linkGroup = new THREE.Group();
    linkGroup.add(coopBeam.group, pairBeam.group, relayBeam.group);
    scene.add(linkGroup);
    // 图层注册表（热力图/候选点仅预留）+ 遮挡交点标记池。
    const layerRegistry = createLayerRegistry(scene);
    const blockerMarkers = Array.from({ length: 8 }, () => createBlockerMarker());
    blockerMarkers.forEach((m) => layerRegistry.layers.blockers.group.add(m.group));
    const pairAnchors = [ugv.beamAnchor, models.ugv_02.beamAnchor];
    pairAnchors.forEach((anchor, index) => { anchor.name = `PairAntenna${index + 1}`; });

    // Smooth visual pose states and timestamped snapshot buffers for 60Hz interpolation
    const visualStates = {};
    const poseBuffers = Object.fromEntries(robotDefs.map(({ id }) => [id, []]));
    const blendedPayloads = Object.fromEntries(robotDefs.map(({ id }) => [id, {}]));
    const blendedExtras = Object.fromEntries(robotDefs.map(({ id }) => [id, {}]));
    const clockSync = { offset: null };

    const pushTelemetrySnapshot = (snap) => {
      if (!snap?.terminals) return;
      const rxNow = performance.now();
      const srvT = typeof snap.serverMonoMs === 'number' ? snap.serverMonoMs : rxNow;
      const sampleOffset = rxNow - srvT;
      if (clockSync.offset === null || Math.abs(sampleOffset - clockSync.offset) > 2000) {
        clockSync.offset = sampleOffset;
        for (const id of Object.keys(poseBuffers)) poseBuffers[id].length = 0;
      } else if (sampleOffset < clockSync.offset) {
        clockSync.offset += (sampleOffset - clockSync.offset) * 0.35;
      } else {
        clockSync.offset += (sampleOffset - clockSync.offset) * 0.02;
      }

      for (const { id, isUgv } of robotDefs) {
        const data = snap.terminals[id];
        if (!data) continue;
        const buf = poseBuffers[id];
        const last = buf[buf.length - 1];
        if (
          last &&
          (last.scene_id !== data.scene_id ||
            Math.hypot(data.pose.x - last.pose.x, data.pose.y - last.pose.y) > 4.0)
        ) {
          buf.length = 0;
        }
        if (last && last.t === srvT) continue;
        buf.push({
          t: srvT,
          scene_id: data.scene_id,
          pose: {
            x: data.pose.x,
            y: data.pose.y,
            z: data.pose.z || 0,
            roll: data.pose.roll || 0,
            pitch: data.pose.pitch || 0,
            yaw: data.pose.yaw || 0,
          },
          lift_height: isUgv ? (data.extra?.lift_height ?? 0.8) : 0.8,
          gimbal_yaw: isUgv ? (data.extra?.gimbal_yaw ?? 0) : 0,
          gimbal_pitch: isUgv ? (data.extra?.gimbal_pitch ?? 0) : 0,
          speed_mps: data.speed_mps || 0,
        });
        if (buf.length > 8) buf.shift();
      }
    };

    const unsubscribeTelemetry = subscribeRef.current
      ? subscribeRef.current(pushTelemetrySnapshot)
      : () => {};
    if (liveTelRef.current?.current?.terminals) {
      pushTelemetrySnapshot(liveTelRef.current.current);
    }

    // Cancel camera fly-to as soon as user starts interacting manually
    const onControlStart = () => {
      if (threeRef.current) {
        threeRef.current.flyAnim = null;
        threeRef.current.userInteracting = true;
      }
      setFocusedId(null);
    };
    const onControlEnd = () => {
      if (threeRef.current) threeRef.current.userInteracting = false;
    };
    controls.addEventListener('start', onControlStart);
    controls.addEventListener('end', onControlEnd);

    const raycaster = new THREE.Raycaster();
    let pointerDownPos = null;

    const handlePointerDown = (e) => {
      if (e.button === 0) {
        pointerDownPos = { x: e.clientX, y: e.clientY };
      }
    };

    const handlePointerUp = (e) => {
      if (e.button !== 0 || !pointerDownPos) return;
      const dist = Math.hypot(e.clientX - pointerDownPos.x, e.clientY - pointerDownPos.y);
      pointerDownPos = null;
      if (dist > 5) return;

      const { sceneData: sd, activeFloor: af, viewMode: vm, pickMode: picking, onMapClick: cb } = stateRef.current;
      if (!sd) return;

      const rect = renderer.domElement.getBoundingClientRect();
      const ndc = new THREE.Vector2(
        ((e.clientX - rect.left) / rect.width) * 2 - 1,
        -((e.clientY - rect.top) / rect.height) * 2 + 1
      );
      raycaster.setFromCamera(ndc, threeRef.current.activeCam);

      if (!picking) {
        const visible = robotDefs.filter(({model}) => model.root.visible);
        const activeLab = stateRef.current.labFrame;
        const roots = visible.map(({ model }) => model.root);
        if (activeLab) roots.push(experimentGroup);
        const hits = raycaster.intersectObjects(roots, true);
        for (const hit of hits) {
          let obj = hit.object;
          if (!obj.isMesh) continue;
          let device;
          while (obj && obj.visible && obj.parent !== scene) {
            device ||= obj.userData.device;
            obj = obj.parent;
          }
          const item = visible.find(({model}) => obj === model.root);
          if (item) {
            if (device?.startsWith('ant_')) {
              const endpoint = activeLab?.endpoints.find(end => end.id === item.id);
              if (endpoint) device = 'ant_' + endpoint.role;
            }
            openDevice(device || item.id);
            return;
          }
          if (activeLab && obj === experimentGroup && device) { openDevice(device); return; }
        }
        return;
      }
      if (!cb || vm === 'OBSERVE') return;
      const floorIdx = af === 'ALL' ? 0 : Number(af);
      const floorObj = (sd.floors || []).find((f) => f.floor_idx === floorIdx);
      const planeZ = floorObj ? floorObj.elevation_z : 0.0;
      const hitPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), -planeZ);
      const hit = new THREE.Vector3();
      if (raycaster.ray.intersectPlane(hitPlane, hit)) {
        const wx = Number(hit.x.toFixed(2));
        const wy = Number(hit.z.toFixed(2));
        if (wx >= 0 && wx <= sd.width && wy >= 0 && wy <= sd.height) {
          cb({ x: wx, y: wy, z: planeZ, floor_idx: floorIdx });
        }
      }
    };

    const handleWheel = (e) => {
      if (stateRef.current.viewMode === 'OBSERVE') {
        observeCtrl.adjustZoom(e.deltaY);
      }
    };

    renderer.domElement.addEventListener('pointerdown', handlePointerDown);
    renderer.domElement.addEventListener('pointerup', handlePointerUp);
    renderer.domElement.addEventListener('wheel', handleWheel, { passive: true });

    // 残留（审阅第六节问题 3）：2D 初始缩放改成让房间占画面宽 80%——
    // 以房间包围盒（全部 zone 的并集）为准，frustum 宽 = 房间宽 / 0.8；
    // 上下留白目标各约 40 px：frustum 高 ≥ 房间高 / ((h-80)/h)，取宽高两约束
    // 的较大者（不裁剪房间）。
    // 残留2 定论：80% 宽度定值，上下留白约 221 px（实测）——两者不可兼得，
    // 不是实现问题，是纵横比算死的：房间 37.75×13.75 m（纵横比 2.75），
    // 视口约 932×714（纵横比 1.31）。保 80% 宽时 frustum 高 47.2/1.31
    // ≈ 36.2 m，房间高占 13.75/36.2 ≈ 38%，即约 272 px，上下各剩
    // 约 221 px（实测）；
    // 要上下各留 40 px，房间高需占 634 px，缩放 46.1 px/m，房间宽
    // 37.75 m 需 1740 px，超出视口 932 px，必裁掉近一半房间。折中值
    // 不存在有意义的中间点（宽 90% 时留白仍约 204 px，宽 70% 时仍约
    // 240 px，留白对宽度不敏感），故定 80% 宽 + 全部房间可见为准，
    // 40 px 留白目标作废，不再列为残留。
    const updateOrthoFrustum = (w, h) => {
      const sd = stateRef.current.sceneData;
      const bounds = getRoomBounds(sd);
      const roomW = bounds ? bounds.w : 40;
      const roomH = bounds ? bounds.h : 15;
      const aspect = w / Math.max(1, h);
      const fitW = roomW / 0.8;
      const fitH = roomH / Math.max(0.05, (h - 80) / h);
      let frustumW = fitW;
      let frustumH = fitW / aspect;
      if (frustumH < fitH) {
        frustumH = fitH;
        frustumW = fitH * aspect;
      }
      const halfW = frustumW / 2;
      const halfH = frustumH / 2;
      orthoCam.left = -halfW;
      orthoCam.right = halfW;
      orthoCam.top = halfH;
      orthoCam.bottom = -halfH;
      orthoCam.updateProjectionMatrix();
    };

    let viewportWidth = 800, viewportHeight = 500;
    const handleResize = () => {
      const w = container.clientWidth || 800;
      const h = container.clientHeight || 500;
      viewportWidth = w;
      viewportHeight = h;
      renderer.setSize(w, h);
      perspCam.aspect = w / h;
      perspCam.updateProjectionMatrix();
      updateOrthoFrustum(w, h);
    };

    threeRef.current = {
      scene,
      renderer,
      perspCam,
      orthoCam,
      observeCtrl,
      observeOccluders: [],
      activeCam: perspCam,
      controls,
      lighting,
      textures,
      sceneHolder,
      obstacleGroup,
      pathGroup,
      draftGroup,
      experimentGroup,
      floorGroups: {},
      pathBuffers,
      layerRegistry,
      blockerMarkers,
      models,
      visualStates,
      flyAnim: null,
      mapMode: null,
      mapSceneId: null,
      updateOrthoFrustum,
    };

    handleResize();
    const ro = new ResizeObserver(handleResize);
    ro.observe(container);

    let rafId = 0;
    let prevTime = performance.now();
    let previousShadowTime = 0;
    const shadowStates = new Map();
    const tmpBeamStart = new THREE.Vector3();
    const tmpPairEnd = new THREE.Vector3();
    const tmpDogTarget = new THREE.Vector3();
    const tmpRoofTarget = new THREE.Vector3();
    const tmpRoofTop = new THREE.Vector3();
    const tmpHudPos = new THREE.Vector3();
    let lastHudTextAt = 0;
    let hudBar = null;

    const copySnapToVisual = (vs, s) => {
      vs.scene_id = s.scene_id;
      vs.pose.x = s.pose.x;
      vs.pose.y = s.pose.y;
      vs.pose.z = s.pose.z;
      vs.pose.roll = s.pose.roll;
      vs.pose.pitch = s.pose.pitch;
      vs.pose.yaw = s.pose.yaw;
      vs.lift_height = s.lift_height;
      vs.gimbal_yaw = s.gimbal_yaw;
      vs.gimbal_pitch = s.gimbal_pitch;
    };

    const sampleBufferedPose = (buf, renderT, vs) => {
      const len = buf.length;
      if (len === 0) return false;
      if (renderT <= buf[0].t || len === 1) {
        copySnapToVisual(vs, buf[0]);
        return true;
      }
      const last = buf[len - 1];
      if (renderT >= last.t) {
        const extraMs = Math.min(MAX_EXTRAP_MS, renderT - last.t);
        const prev = buf[len - 2];
        const span = last.t - prev.t;
        if (last.speed_mps > 0.02 && extraMs > 0 && span >= 10 && span <= 200) {
          const frac = extraMs / span;
          vs.scene_id = last.scene_id;
          vs.pose.x = last.pose.x + (last.pose.x - prev.pose.x) * frac;
          vs.pose.y = last.pose.y + (last.pose.y - prev.pose.y) * frac;
          vs.pose.z = last.pose.z + (last.pose.z - prev.pose.z) * frac;
          vs.pose.roll = last.pose.roll + shortestAngleDeltaDeg(prev.pose.roll, last.pose.roll) * frac;
          vs.pose.pitch = last.pose.pitch + shortestAngleDeltaDeg(prev.pose.pitch, last.pose.pitch) * frac;
          vs.pose.yaw = last.pose.yaw + shortestAngleDeltaDeg(prev.pose.yaw, last.pose.yaw) * frac;
          vs.lift_height = last.lift_height + (last.lift_height - prev.lift_height) * frac;
          vs.gimbal_yaw = last.gimbal_yaw + shortestAngleDeltaDeg(prev.gimbal_yaw, last.gimbal_yaw) * frac;
          vs.gimbal_pitch = last.gimbal_pitch + (last.gimbal_pitch - prev.gimbal_pitch) * frac;
        } else {
          copySnapToVisual(vs, last);
        }
        return true;
      }
      let idx = len - 2;
      while (idx > 0 && buf[idx].t > renderT) idx--;
      const s0 = buf[idx];
      const s1 = buf[idx + 1];
      const span = s1.t - s0.t;
      const alpha = span > 1e-3 ? (renderT - s0.t) / span : 1;
      vs.scene_id = s1.scene_id;
      vs.pose.x = s0.pose.x + (s1.pose.x - s0.pose.x) * alpha;
      vs.pose.y = s0.pose.y + (s1.pose.y - s0.pose.y) * alpha;
      vs.pose.z = s0.pose.z + (s1.pose.z - s0.pose.z) * alpha;
      vs.pose.roll = s0.pose.roll + shortestAngleDeltaDeg(s0.pose.roll, s1.pose.roll) * alpha;
      vs.pose.pitch = s0.pose.pitch + shortestAngleDeltaDeg(s0.pose.pitch, s1.pose.pitch) * alpha;
      vs.pose.yaw = s0.pose.yaw + shortestAngleDeltaDeg(s0.pose.yaw, s1.pose.yaw) * alpha;
      vs.lift_height = s0.lift_height + (s1.lift_height - s0.lift_height) * alpha;
      vs.gimbal_yaw = s0.gimbal_yaw + shortestAngleDeltaDeg(s0.gimbal_yaw, s1.gimbal_yaw) * alpha;
      vs.gimbal_pitch = s0.gimbal_pitch + (s1.gimbal_pitch - s0.gimbal_pitch) * alpha;
      return true;
    };

    const animate = (now) => {
      rafId = requestAnimationFrame(animate);
      const dt = Math.min(0.1, Math.max(0.001, (now - prevTime) / 1000));
      prevTime = now;

      const t = threeRef.current;
      const {
        viewMode: mode,
        selectedTerminal: selId,
        sceneData: sd,
        activeFloor: af,
        cutaway: cutFlag,
        observeAutoCutaway: obsCutFlag,
        enhanced: isEnhanced,
        seriesActive: inSeries,
        labFrame: sampledExperiment,
        labClock,
        labPlaying: experimentPlaying,
      } = stateRef.current;
      const live = liveTelRef.current?.current;
      const presentExperiment = inSeries ? renderExperiment(labClock?.current, now, experimentPlaying)
        ?? sampledExperiment : null;
      const liveSnap = inSeries ? presentExperiment : live;
      const missionLayer = Boolean(presentExperiment?.frame.actors);
      t.pathGroup.visible = !inSeries || missionLayer;
      const rawTel = liveSnap?.terminals;
      const cs = liveSnap?.coopState;
      const pair = liveSnap?.linkState ?? liveSnap?.alignment;
      const renderT = clockSync.offset !== null ? now - clockSync.offset - BUFFER_DELAY_MS : now;

      // 1. Time-buffered smooth interpolation for robots + fixed-buffer trail/plan updates
      for (const { id, model, isUgv } of robotDefs) {
        const data = rawTel?.[id];
        if (!data || (sd && data.scene_id !== sd.scene_id)) {
          if (missionLayer) {
            const path = pathBuffers[id];
            path.pulse.group.visible = false;
            if (path.trail.count) writePointsToLineBuffer(path.trail, []);
            if (path.plan.count) writePointsToLineBuffer(path.plan, []);
          }
          continue;
        }

        let vs = visualStates[id];
        if (!vs) {
          vs = {
            scene_id: data.scene_id,
            pose: { ...data.pose },
            lift_height: data.extra?.lift_height ?? 0.8,
            gimbal_yaw: data.extra?.gimbal_yaw ?? 0,
            gimbal_pitch: data.extra?.gimbal_pitch ?? 0,
          };
          visualStates[id] = vs;
        }
        const buf = poseBuffers[id];
        if (inSeries || !sampleBufferedPose(buf, renderT, vs)) {
          vs.scene_id = data.scene_id;
          Object.assign(vs.pose, data.pose);
          vs.lift_height = data.extra?.lift_height ?? 0.8;
          vs.gimbal_yaw = data.extra?.gimbal_yaw ?? 0;
          vs.gimbal_pitch = data.extra?.gimbal_pitch ?? 0;
        }

        const blended = Object.assign(blendedPayloads[id], data);
        blended.pose = vs.pose;
        if (isUgv) {
          const ex = blendedExtras[id];
          Object.assign(ex, data.extra);
          ex.lift_height = vs.lift_height;
          ex.gimbal_yaw = vs.gimbal_yaw;
          ex.gimbal_pitch = vs.gimbal_pitch;
          ex.pair_alignment_active = Boolean(pair);
          blended.extra = ex;
        }

        if (id === 'ugv_01' && cs?.active && visualStates.dog_01) {
          const dv = visualStates.dog_01;
          tmpDogTarget.set(dv.pose.x, (dv.pose.z || 0) + 0.52, dv.pose.y);
          model.applyTelemetry(blended, dt, tmpDogTarget, now);
        } else {
          model.applyTelemetry(blended, inSeries && !experimentPlaying && !isUgv ? 0 : dt, null, now);
        }

        // Update fixed-capacity trail, planned path & pulsing target marker
        const pb = pathBuffers[id];
        const activeTask =
          Boolean(data.task_id) && !['IDLE', 'COMPLETED', 'CHARGING'].includes(data.task_state);

        if (!activeTask) {
          if (pb.trail.count > 0) {
            pb.trailKey = '';
            pb.trailPoints.length = 0;
            writePointsToLineBuffer(pb.trail, []);
          }
          if (pb.plan.count > 0) writePointsToLineBuffer(pb.plan, []);
          if (data.mission_target) showPulseMarker(pb.pulse, data.mission_target, now);
          else pb.pulse.group.visible = false;
        } else {
          const key = `${data.scene_id}:${data.task_id}`;
          const curPt = [vs.pose.x, (vs.pose.z || 0) + 0.06, vs.pose.y];
          if (pb.trailKey !== key) {
            pb.trailKey = key;
            pb.trailPoints = [curPt];
            writePointsToLineBuffer(pb.trail, pb.trailPoints);
          } else {
            const last = pb.trailPoints[pb.trailPoints.length - 1];
            const d2 = (curPt[0] - last[0]) ** 2 + (curPt[1] - last[1]) ** 2 + (curPt[2] - last[2]) ** 2;
            if (d2 >= 0.06) {
              pb.trailPoints.push(curPt);
              if (pb.trailPoints.length > MAX_TRAIL_POINTS) pb.trailPoints.shift();
              writePointsToLineBuffer(pb.trail, pb.trailPoints);
            }
          }

          if (data.planned_path && data.planned_path.length >= 1) {
            const plan = data.planned_path;
            const n = Math.min(plan.length + 1, pb.plan.maxPoints);
            const arr = pb.plan.positions;
            arr[0] = vs.pose.x;
            arr[1] = (vs.pose.z || 0) + 0.11;
            arr[2] = vs.pose.y;
            for (let i = 1; i < n; i++) {
              const pt = plan[i - 1];
              arr[i * 3] = pt[0];
              arr[i * 3 + 1] = (pt[2] || 0) + 0.11;
              arr[i * 3 + 2] = pt[1];
            }
            pb.plan.count = n;
            pb.plan.geometry.setDrawRange(0, n);
            pb.plan.geometry.attributes.position.needsUpdate = true;
            if (n >= 2) pb.plan.line.computeLineDistances();

            const endPt = plan[plan.length - 1];
            showPulseMarker(pb.pulse, endPt, now);
          } else {
            if (pb.plan.count > 0) writePointsToLineBuffer(pb.plan, []);
            pb.pulse.group.visible = false;
          }
        }
      }

      // 1.5 Update dynamic coop beam anchored exactly to phased-array panel front face center
      if (cs?.active && visualStates.ugv_01 && visualStates.dog_01) {
        const uv = visualStates.ugv_01;
        const dv = visualStates.dog_01;
        ugv.root.updateMatrixWorld(true);
        ugv.beamAnchor.getWorldPosition(tmpBeamStart);
        const p1 = [tmpBeamStart.x, tmpBeamStart.y, tmpBeamStart.z];
        const p2 = [dv.pose.x, (dv.pose.z || 0) + 0.52, dv.pose.y];
        const d3 = Math.hypot(dv.pose.x - uv.pose.x, dv.pose.y - uv.pose.y, (dv.pose.z || 0) - (uv.pose.z || 0));
        const ugvAlign = rawTel?.ugv_01?.extra?.align_state;
        const beamMode = cs.link_status === 'WARN' ? 'WARN' : ugvAlign === 'ALIGNING' ? 'ALIGNING' : 'LOCKED';
        coopBeam.update(p1, p2, d3, beamMode);
        coopBeam.setBadgeVisible(mode !== 'OBSERVE');
      } else {
        coopBeam.group.visible = false;
      }
      t.experimentLayer?.update(presentExperiment, models, mode === 'OBSERVE');
      const pairVisible = pair && sd && Number.isFinite(pair.distance_3d_m)
        && visualStates.ugv_01?.scene_id === sd.scene_id && visualStates.ugv_02?.scene_id === sd.scene_id;
      let blockers = [];
      if (inSeries) {
        const links = presentExperiment?.links ?? [];
        const endpoints = presentExperiment?.endpoints ?? [];
        [pairBeam, relayBeam].forEach((beam, i) => {
          const link = links[i];
          if (!link || !t.experimentLayer) {
            beam.group.visible = false;
            return;
          }
          const from = endpoints.find(end => end.key === link.tx);
          const to = endpoints.find(end => end.key === link.rx);
          if (!from || !to) {
            beam.group.visible = false;
            return;
          }
          const startAnchor = t.experimentLayer.anchor(from, models);
          const endAnchor = t.experimentLayer.anchor(to, models);
          const getPosition = (anchor, point, out) => anchor?.getWorldPosition(out)
            ?? out.set(point[0], point[2] + point[3], point[1]);
          getPosition(startAnchor, from.point, tmpBeamStart);
          getPosition(endAnchor, to.point, tmpPairEnd);
          const strength = presentExperiment.relayHop == null || presentExperiment.relayHop === i ? 1 : 0.26;
          updatePairBeam(beam, link, [startAnchor, endAnchor], tmpBeamStart, tmpPairEnd, mode, strength);
          if (link.blockers?.length) blockers.push(...link.blockers);
        });
      } else {
        relayBeam.group.visible = false;
        if (pairVisible) {
          pairAnchors[0].getWorldPosition(tmpBeamStart);
          pairAnchors[1].getWorldPosition(tmpPairEnd);
          updatePairBeam(pairBeam, pair, pairAnchors, tmpBeamStart, tmpPairEnd, mode);
          blockers = pair.blockers || [];
        } else {
          pairBeam.group.visible = false;
        }
      }
      t.blockerMarkers?.forEach((marker, i) => {
        if (i < blockers.length) marker.update(blockers[i], now, mode === '2D' ? orthoCam : perspCam);
        else marker.hide();
      });

      // 2. Camera mode update (OBSERVE third-person / 3D Orbit / 2D Ortho)
      const shadowInterval = isEnhanced ? 60 : 90;
      const canCheckShadow = mode !== '2D' && now - previousShadowTime >= shadowInterval;
      let shadowPoseChanged = false;
      for (const { id, model, statusTag } of robotDefs) {
        const data = rawTel?.[id];
        const vis = Boolean(data && (!sd || data.scene_id === sd.scene_id));
        model.root.visible = vis;
        // OBSERVE 下相机离终端只有约 3.5 m，固定世界尺寸（2.1×0.5 m）的
        // 3D 浮标会占画面宽约 40% 并压在视线中央（见检查报告 8.3 第 1 条）；
        // OBSERVE 时隐藏全部 3D 浮标，跟随终端的信息改由右上角 DOM 芯片显示。
        // 3D 全景 / 2D 俯视不受影响，浮标保持原样。
        statusTag.visible = mode !== 'OBSERVE';
        if (statusTag.visible && statusTag.userData.baseScale && visualStates[id]) {
          // 浮标随相机距离缩放并封顶，近景不再占画面大比例（旧版固定世界尺寸过大）。
          const vs = visualStates[id];
          const cam = mode === '2D' ? orthoCam : perspCam;
          const dist = cam.position.distanceTo(
            new THREE.Vector3(vs.pose.x, (vs.pose.z || 0) + 1, vs.pose.y));
          const k = THREE.MathUtils.clamp(dist / 26, 0.42, 1.0);
          statusTag.scale.set(
            statusTag.userData.baseScale.x * k,
            statusTag.userData.baseScale.y * k, 1);
        }
        if (canCheckShadow) {
          const visual = visualStates[id];
          const prev = shadowStates.get(id);
          if (!prev || prev.visible !== vis) {
            shadowPoseChanged = true;
          } else if (vis && visual) {
            const p = visual.pose;
            if (
              Math.abs(p.x - prev.x) + Math.abs(p.y - prev.y) + Math.abs((p.z || 0) - prev.z) > 0.04 ||
              Math.abs(shortestAngleDeltaDeg(prev.yaw, p.yaw)) > 3 ||
              Math.abs(visual.lift_height - prev.lift) > 0.04
            ) {
              shadowPoseChanged = true;
            }
          }
        }
      }

      // 临时障碍的红色 Sprite 标签与终端 statusTag 用同一个显隐开关：
      // OBSERVE 下隐藏（相机离得近，固定世界尺寸标签会压在波束与车体之间），
      // 切回 3D / 2D 恢复显示；只动标签，障碍箱体本身不动。
      if (t.obstacleGroup) {
        for (const obstacle of t.obstacleGroup.children) {
          obstacle.traverse((obj) => {
            if (obj.isSprite && obj.userData.obstacleLabel) obj.visible = mode !== 'OBSERVE';
          });
        }
      }

      const activeId = TERMINALS[selId] ? selId : 'ugv_01';
      const stand = presentExperiment?.endpoints.find(end => end.key === 'b');
      const standPose = stand && !Object.keys(rawTel || {}).length
        ? { pose: { x: stand.point[0], y: stand.point[1], z: stand.point[2], yaw: THREE.MathUtils.radToDeg(stand.heading) },
            lift_height: stand.point[3] }
        : null;
      if (mode === 'OBSERVE') {
        observeCtrl.update({
          camera: perspCam,
          dt,
          sceneId: sd?.scene_id || '',
          terminalId: standPose ? 'rx' : activeId,
          visualState: standPose || (!inSeries || rawTel?.[activeId] ? visualStates[activeId] : null),
          rawData: rawTel?.[activeId],
          occluders: t.observeOccluders,
          roofVolumes: t.staticScene?.roofVolumes,
          isUgv: TERMINALS[activeId]?.isUgv ?? true,
          onAutoCutawayChange: setObserveAutoCutaway,
        });
      } else {
        if (mode === 'COMM' && !t.flyAnim && !t.userInteracting && !stateRef.current.focusedId && presentExperiment) {
          const { frame } = presentExperiment;
          const [ax, ay, az, ah] = frame.a;
          const [bx, by, bz, bh] = frame.b;
          const mid = new THREE.Vector3((ax + bx) / 2, (az + bz + ah + bh) / 2, (ay + by) / 2);
          const delta = mid.sub(controls.target).multiplyScalar(1 - Math.exp(-dt * 3));
          controls.target.add(delta);
          perspCam.position.add(delta);
          const span = Math.hypot(ax - bx, ay - by);
          const desired = THREE.MathUtils.clamp(span * Math.max(1.6, 1.6 / perspCam.aspect) + 6, 8, controls.maxDistance);
          const offset = perspCam.position.clone().sub(controls.target);
          const current = offset.length();
          if (current > 1e-4 && (desired > current * 1.10 || current > desired * 1.45)) {
            const next = current + (desired - current) * (1 - Math.exp(-dt * 2.2));
            perspCam.position.copy(controls.target).addScaledVector(offset.divideScalar(current), next);
          }
        }
        if (!inSeries && mode === 'COMM' && !t.flyAnim && !t.userInteracting
            && visualStates.ugv_01 && visualStates.ugv_02) {
          // 通信观察：平滑跟随双车中点，相机保持用户当前相对机位。
          const mid = new THREE.Vector3(
            (visualStates.ugv_01.pose.x + visualStates.ugv_02.pose.x) / 2,
            1.0,
            (visualStates.ugv_01.pose.y + visualStates.ugv_02.pose.y) / 2);
          const delta = mid.clone().sub(controls.target).multiplyScalar(1 - Math.exp(-dt * 3));
          if (delta.lengthSq() > 1e-8) {
            controls.target.add(delta);
            perspCam.position.add(delta);
          }
          // 精修：机位距离随双车间距自适应，保证双车始终同框（部署间距大时自动拉远）。
          if (!t.userInteracting) {
            const spanNow = Math.hypot(
              visualStates.ugv_01.pose.x - visualStates.ugv_02.pose.x,
              visualStates.ugv_01.pose.y - visualStates.ugv_02.pose.y);
            const desiredDist = THREE.MathUtils.clamp(spanNow * 1.5 + 4.8, 10, controls.maxDistance);
            const offset = perspCam.position.clone().sub(controls.target);
            const curDist = offset.length();
            if (curDist > 1e-4 && (desiredDist > curDist * 1.08 || curDist > desiredDist * 1.45)) {
              const nextDist = curDist + (desiredDist - curDist) * (1 - Math.exp(-dt * 2.2));
              perspCam.position.copy(controls.target).addScaledVector(offset.divideScalar(curDist), nextDist);
            }
          }
        }
        if (t.flyAnim && (mode === '3D' || mode === 'COMM')) {
          const prog = Math.min(1, (now - t.flyAnim.startTime) / t.flyAnim.duration);
          const ease = 1 - Math.pow(1 - prog, 3);
          perspCam.position.lerpVectors(t.flyAnim.startPos, t.flyAnim.endPos, ease);
          controls.target.lerpVectors(t.flyAnim.startTarget, t.flyAnim.endTarget, ease);
          if (prog >= 1) t.flyAnim = null;
        }
        controls.update();
      }

      if (shadowPoseChanged) {
        for (const { id, model } of robotDefs) {
          const visual = visualStates[id];
          const vis = model.root.visible;
          shadowStates.set(id, {
            visible: vis,
            x: visual?.pose.x ?? 0,
            y: visual?.pose.y ?? 0,
            z: visual?.pose.z ?? 0,
            yaw: visual?.pose.yaw ?? 0,
            lift: visual?.lift_height ?? 0.8,
          });
        }
        renderer.shadowMap.needsUpdate = true;
        previousShadowTime = now;
      }

      const camera = mode === '2D' ? orthoCam : perspCam;
      if (t.staticScene) {
        const effectiveCut = mode === 'OBSERVE' ? cutFlag || obsCutFlag : cutFlag;
        let roofTarget = controls.target;
        let roofTop = null;
        if (mode === 'OBSERVE' && visualStates[activeId]) {
          const vs = visualStates[activeId];
          const isUgv = TERMINALS[activeId]?.isUgv ?? true;
          tmpRoofTarget.set(vs.pose.x, (vs.pose.z || 0) + 0.45, vs.pose.y);
          tmpRoofTop.set(vs.pose.x, (vs.pose.z || 0) + (isUgv ? Math.max(0.8, vs.lift_height + 0.2) : 0.7), vs.pose.y);
          roofTarget = tmpRoofTarget;
          roofTop = tmpRoofTop;
        }
        t.staticScene.updateRoofVisibility({
          mode,
          cutaway: effectiveCut,
          activeFloor: af,
          cameraPos: camera.position,
          targetPos: roofTarget,
          focusTopPos: roofTop,
          dt,
        });
      }
      if (lighting.sky.visible) lighting.sky.position.copy(camera.position);

      // 3. Link HUD chips (A5)：只在 OBSERVE 跟随 / 3D 聚焦下显示，全景和 2D 下不显示。
      // 芯片直接定位到终端头顶（投影到屏幕），字小，不用 3D billboard。
      const showLinkHud = mode !== '2D' && Boolean(pair) && (mode === 'OBSERVE' || mode === 'COMM' || Boolean(stateRef.current.focusedId));
      const hudTextDue = now - lastHudTextAt > 500;
      // 顶部避让：.hud-link-tag 用 translate(-50%,-100%) 贴在终端头顶，终端靠近
      // 画面顶部时标签会飘进左上角按钮条（.hud-top-left）；量出按钮条在视口内的
      // 实际范围，标签与其横向重叠时下压到按钮条底部之下，不重叠时不干预。
      if (showLinkHud && (hudTextDue || !hudBar)) {
        const hudBarEl = container.querySelector('.hud-top-left');
        if (hudBarEl) {
          const cRect = container.getBoundingClientRect();
          const bRect = hudBarEl.getBoundingClientRect();
          hudBar = {
            left: bRect.left - cRect.left,
            right: bRect.right - cRect.left,
            bottom: bRect.bottom - cRect.top,
          };
        }
      }
      // 精修：双端重复 SNR 浮标合并为射线中点单浮标（LoS/NLoS + SNR + 等级）。
      {
        const el = linkHudElsRef.current.ugv_01;
        const other = linkHudElsRef.current.ugv_02;
        if (other && other.style.display !== 'none') other.style.display = 'none';
        const v1 = visualStates.ugv_01;
        const v2 = visualStates.ugv_02;
        if (el && showLinkHud && v1 && v2) {
          tmpHudPos.set(
            (v1.pose.x + v2.pose.x) / 2,
            Math.max(v1.lift_height || 0.8, v2.lift_height || 0.8) + 1.0,
            (v1.pose.y + v2.pose.y) / 2);
          tmpHudPos.project(camera);
          const w = viewportWidth;
          const h = viewportHeight;
          const x = (tmpHudPos.x * 0.5 + 0.5) * w;
          let y = (-tmpHudPos.y * 0.5 + 0.5) * h;
          if (tmpHudPos.z > 1 || tmpHudPos.z < -1 || x < -60 || x > w + 60 || y < -24 || y > h + 24) {
            el.style.display = 'none';
          } else {
            if (hudBar) {
              const tagH = 22;
              const tagHalfW = 110;
              const overlapsX = x + tagHalfW > hudBar.left && x - tagHalfW < hudBar.right;
              if (overlapsX && y - tagH < hudBar.bottom + 6) y = hudBar.bottom + 6 + tagH;
            }
            el.style.display = 'block';
            el.style.transform = `translate(-50%, -100%) translate(${x.toFixed(1)}px, ${y.toFixed(1)}px)`;
            if (hudTextDue) {
              const snr = pair.snr_db == null ? '—' : pair.snr_db.toFixed(1);
              el.textContent = `${pair.los_status || ''} · SNR ${snr} dB · ${pair.link_grade || '—'}`;
              el.style.background = pair.los_status === 'NLoS' ? 'rgba(185,28,28,0.92)' : 'rgba(15,118,110,0.92)';
            }
          }
        } else if (el && el.style.display !== 'none') {
          el.style.display = 'none';
        }
      }
      if (hudTextDue) lastHudTextAt = now;

      // P2-1：2D 房间名标签定位（DOM 覆盖层，随正交相机投影走；非 2D 时隐藏）。
      for (const room of roomLabelsRef.current) {
        const el = roomLabelElsRef.current[room.key];
        if (!el) continue;
        if (mode !== '2D') {
          if (el.style.display !== 'none') el.style.display = 'none';
          continue;
        }
        tmpHudPos.set(room.x, 0.05, room.z);
        tmpHudPos.project(camera);
        const w = viewportWidth;
        const h = viewportHeight;
        const x = (tmpHudPos.x * 0.5 + 0.5) * w;
        const y = (-tmpHudPos.y * 0.5 + 0.5) * h;
        if (x < 0 || x > w || y < 0 || y > h) {
          if (el.style.display !== 'none') el.style.display = 'none';
          continue;
        }
        el.style.display = 'block';
        el.style.transform = `translate(-50%, -50%) translate(${(x + (room.dxPx || 0)).toFixed(1)}px, ${(y + (room.dyPx || 0)).toFixed(1)}px)`;
      }

      // 残留（审阅第六节问题 2）：2D 航点 DOM 标记定位（与房间标签同一投影方式；非 2D 时隐藏）。
      for (const wp of waypointMarkersRef.current) {
        const el = waypointMarkerElsRef.current[wp.key];
        if (!el) continue;
        if (mode !== '2D') {
          if (el.style.display !== 'none') el.style.display = 'none';
          continue;
        }
        tmpHudPos.set(wp.x, 0.05, wp.z);
        tmpHudPos.project(camera);
        const w = viewportWidth;
        const h = viewportHeight;
        const x = (tmpHudPos.x * 0.5 + 0.5) * w;
        const y = (-tmpHudPos.y * 0.5 + 0.5) * h;
        if (x < 0 || x > w || y < 0 || y > h) {
          if (el.style.display !== 'none') el.style.display = 'none';
          continue;
        }
        el.style.display = 'block';
        el.style.transform = `translate(-50%, -50%) translate(${x.toFixed(1)}px, ${y.toFixed(1)}px)`;
      }

      // 证据/调试可读的视口状态（相机机位与双车位姿，2 Hz 更新）。
      if (now - (t._dbgAt || 0) > 500) {
        t._dbgAt = now;
        window.__vtsViewport = {
          view_mode: mode,
          camera_pos: camera.position.toArray().map((v) => +v.toFixed(2)),
          controls_target: controls.target.toArray().map((v) => +v.toFixed(2)),
          ugv_01: visualStates.ugv_01 ? [visualStates.ugv_01.pose.x, visualStates.ugv_01.pose.y] : null,
          ugv_02: visualStates.ugv_02 ? [visualStates.ugv_02.pose.x, visualStates.ugv_02.pose.y] : null,
          blockers: (pair?.blockers || []).length,
          pair_visible: Boolean(pairVisible),
          heatmap_cells: stateRef.current.heatmapData?.cells?.length || 0,
          heatmap_visible: Boolean(stateRef.current.heatmapVisible
            && stateRef.current.heatmapData),
          candidates: stateRef.current.candidatePoints?.length || 0,
        };
      }
      // 精修：通信观察/全景下，挡住双车车体/天线的非目标墙体视觉半透明
      // （仅改材质透明度，不动场景几何/通信模型）；离开该机位自动恢复。
      if (now - (t._fadeAt || 0) > 140) {
        t._fadeAt = now;
        const wantFade = (mode === 'COMM' || mode === '3D') && t.observeOccluders?.length;
        const hitSet = new Set();
        if (wantFade) {
          if (!t._fadeRay) t._fadeRay = new THREE.Raycaster();
          for (const id of ['ugv_01', 'ugv_02']) {
            const vs = visualStates[id];
            if (!vs) continue;
            for (const ty of [0.42, Math.max(0.85, vs.lift_height || 0.8)]) {
              const targetPt = new THREE.Vector3(vs.pose.x, (vs.pose.z || 0) + ty, vs.pose.y);
              const dir = targetPt.clone().sub(perspCam.position);
              const dist = dir.length();
              t._fadeRay.set(perspCam.position, dir.divideScalar(dist));
              t._fadeRay.near = 0.3;
              t._fadeRay.far = dist - 0.55;
              for (const h of t._fadeRay.intersectObjects(t.observeOccluders, false)) {
                if (h.object.visible) hitSet.add(h.object);
              }
            }
          }
        }
        t._fadedWalls = t._fadedWalls || new Set();
        for (const mesh of [...t._fadedWalls]) {
          if (!hitSet.has(mesh)) {
            const orig = mesh.userData._fadeOrig;
            if (orig) {
              orig.mat.opacity = orig.opacity;
              orig.mat.transparent = orig.transparent;
              orig.mat.depthWrite = orig.depthWrite;
              orig.mat.needsUpdate = true;
              mesh.castShadow = orig.castShadow;
              delete mesh.userData._fadeOrig;
            }
            t._fadedWalls.delete(mesh);
          }
        }
        for (const mesh of hitSet) {
          if (!t._fadedWalls.has(mesh) && mesh.material && !Array.isArray(mesh.material)) {
            mesh.userData._fadeOrig = {
              mat: mesh.material, opacity: mesh.material.opacity,
              transparent: mesh.material.transparent, depthWrite: mesh.material.depthWrite,
              castShadow: mesh.castShadow,
            };
            mesh.material.transparent = true;
            mesh.material.opacity = 0.16;
            mesh.material.depthWrite = false;
            mesh.material.needsUpdate = true;
            mesh.castShadow = false;
            t._fadedWalls.add(mesh);
            renderer.shadowMap.needsUpdate = true;
          }
        }
        if (window.__vtsViewport) window.__vtsViewport.faded_walls = t._fadedWalls.size;
      }
      renderer.render(scene, camera);
    };
    rafId = requestAnimationFrame(animate);

    return () => {
      cancelAnimationFrame(rafId);
      unsubscribeTelemetry();
      ro.disconnect();
      controls.removeEventListener('start', onControlStart);
      controls.removeEventListener('end', onControlEnd);
      renderer.domElement.removeEventListener('pointerdown', handlePointerDown);
      renderer.domElement.removeEventListener('pointerup', handlePointerUp);
      renderer.domElement.removeEventListener('wheel', handleWheel);
      controls.dispose();
      for (const group of [sceneHolder, obstacleGroup, pathGroup, draftGroup, experimentGroup, linkGroup]) {
        disposeGroup(group);
      }
      disposeSceneTextures(textures);
      environment.dispose();
      lighting.sky.geometry.dispose();
      lighting.sky.material.dispose();
      lighting.sun.shadow.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
    };
  }, []);

  useEffect(() => {
    const t = threeRef.current;
    if (!t) return;
    const { renderer, lighting } = t;
    const ratio = Math.min(window.devicePixelRatio || 1, enhanced && !is2D ? 1.5 : 1);
    if (renderer.getPixelRatio() !== ratio) renderer.setPixelRatio(ratio);
    const size = enhanced ? 2048 : 1536;
    const shadow = lighting.sun.shadow;
    if (shadow.mapSize.x !== size) {
      shadow.mapSize.set(size, size);
      shadow.map?.dispose();
      shadow.map = null;
    }
    renderer.shadowMap.needsUpdate = true;
  }, [enhanced, is2D]);

  // View changes reuse the static meshes. Only a different scene replaces them.
  useEffect(() => {
    const t = threeRef.current;
    if (!t || !sceneData) return;

    disposeGroup(t.sceneHolder);
    t.staticScene = buildSceneGroup(sceneData, t.textures);
    t.sceneHolder.add(t.staticScene.root);
    t.floorGroups = t.staticScene.floorGroups;
    t.observeOccluders = collectObserveOccluders(t.staticScene.root);
    t.observeCtrl.reset();
    setObserveAutoCutaway(false);
    const bounds = new THREE.Box3().setFromObject(t.staticScene.root);
    fitSceneShadow(t.lighting, sceneData, Math.min(0, bounds.min.y), Math.max(3, bounds.max.y));
  }, [sceneData]);

  useEffect(() => {
    const t = threeRef.current;
    if (!t?.staticScene || !sceneData) return;
    applySceneLighting(t.scene, t.renderer, t.lighting, sceneData.scene_id, viewMode);
  }, [sceneData, viewMode]);

  useEffect(() => {
    const t = threeRef.current;
    if (!t?.staticScene) return;
    const effectiveCut = observing ? cutaway || observeAutoCutaway : cutaway;
    t.staticScene.setView(viewMode, effectiveCut);
    t.renderer.shadowMap.needsUpdate = true;
  }, [sceneData, viewMode, cutaway, observing, observeAutoCutaway]);

  useEffect(() => {
    const t = threeRef.current;
    if (!t?.staticScene || !labData || sceneData?.scene_id !== labData.scene) return undefined;
    const layer = createExperimentLayer(t.experimentGroup, labData, {
      textures: t.textures,
      surveyStations: t.staticScene.surveyStations,
    });
    t.experimentLayer = layer;
    return () => {
      t.experimentLayer = null;
      layer.dispose(t.models);
    };
  }, [sceneData, labData]);

  // Camera framing & smooth scene transition
  useEffect(() => {
    const t = threeRef.current;
    if (!t || !sceneData) return;

    t.controls.enabled = !observing;
    t.pathGroup.visible = t.draftGroup.visible = true;

    t.controls.maxDistance = Math.max(95, sceneData.width * 3);
    const mapKey = seriesActive ? 'experiment:' + sceneData.scene_id : sceneData.scene_id;
    const sceneChanged = t.mapSceneId !== mapKey;
    const prevMode = t.mapMode;
    const modeChanged = prevMode !== viewMode;
    if (!sceneChanged && !modeChanged) return;

    const firstLoad = t.mapSceneId === null;
    t.mapMode = viewMode;
    t.mapSceneId = mapKey;
    if (sceneChanged) setFocusedId(null);

    if (!observing) {
      t.observeCtrl.reset();
      setObserveAutoCutaway(false);
    }

    if (viewMode === '2D') {
      // 残留（审阅第六节问题 3）：正交相机居中到房间包围盒中心（回落场景中心）。
      const roomBounds = getRoomBounds(sceneData);
      const cx = roomBounds ? roomBounds.cx : sceneData.width / 2;
      const cy = roomBounds ? roomBounds.cy : sceneData.height / 2;
      t.flyAnim = null;
      t.activeCam = t.orthoCam;
      t.orthoCam.position.set(cx, 60, cy);
      t.orthoCam.up.set(0, 0, -1);
      t.orthoCam.lookAt(cx, 0, cy);
      t.controls.object = t.orthoCam;
      t.controls.target.set(cx, 0, cy);
      t.controls.enableRotate = false;
      t.controls.update();
      const w = containerRef.current?.clientWidth || 800;
      const h = containerRef.current?.clientHeight || 500;
      t.updateOrthoFrustum(w, h);
    } else if (observing) {
      t.flyAnim = null;
      t.activeCam = t.perspCam;
      t.perspCam.up.set(0, 1, 0);
      t.observeCtrl.reset();
      setObserveAutoCutaway(false);
    } else if (viewMode === 'COMM') {
      t.activeCam = t.perspCam;
      t.perspCam.up.set(0, 1, 0);
      t.controls.object = t.perspCam;
      t.controls.enableRotate = true;
      const { pos, target } = getCommCamera();
      if (firstLoad) {
        t.flyAnim = null;
        t.perspCam.position.copy(pos);
        t.controls.target.copy(target);
        t.controls.update();
      } else {
        flyTo(pos, target);
      }
    } else {
      // 3D 全景：从跟随/通信观察切入时自动拉远到全景机位
      // （修复旧版相机停在近景、浮标巨大的问题）。
      t.activeCam = t.perspCam;
      t.perspCam.up.set(0, 1, 0);
      t.controls.object = t.perspCam;
      t.controls.enableRotate = true;
      const { pos, target } = getOverviewCamera(sceneData);
      if (firstLoad || sceneChanged) {
        t.flyAnim = null;
        t.perspCam.position.copy(pos);
        t.controls.target.copy(target);
        t.controls.update();
      } else {
        flyTo(pos, target);
      }
    }
  }, [sceneData, viewMode, observing, seriesActive]);

  // Floor visibility filtering (2D & 3D multi-floor control)
  useEffect(() => {
    const t = threeRef.current;
    if (!t) return;
    Object.entries(t.floorGroups).forEach(([fIdx, group]) => {
      group.visible = activeFloor === 'ALL' || observing ? true : Number(fIdx) === Number(activeFloor);
    });
    t.renderer.shadowMap.needsUpdate = true;
  }, [activeFloor, sceneData, observing]);

  // Update dynamic obstacles
  useEffect(() => {
    const t = threeRef.current;
    if (!t) return;
    disposeGroup(t.obstacleGroup);
    for (const obs of JSON.parse(obstacleKey)) {
      t.obstacleGroup.add(buildObstacleMesh(obs));
    }
  }, [obstacleKey]);

  useEffect(() => {
    const t = threeRef.current;
    if (!t) return;
    for (const obstacle of t.obstacleGroup.children) {
      obstacle.visible = activeFloor === 'ALL' || obstacle.userData.floorIdx === Number(activeFloor);
      obstacle.traverse((obj) => {
        if (obj.userData.planEdge) obj.visible = is2D;
      });
    }
    t.renderer.shadowMap.needsUpdate = true;
  }, [obstacleKey, activeFloor, is2D]);

  // 第 5 步热力图/候选点图层：数据变化时重建，开关控制显隐。
  useEffect(() => {
    const t = threeRef.current;
    if (!t?.layerRegistry) return;
    t.layerRegistry.setHeatmapLayer(heatmapData);
    t.layerRegistry.setVisible('heatmap', Boolean(heatmapVisible && heatmapData));
    t.layerRegistry.setCandidateLayer(candidatePoints, selectedCandidate);
    t.layerRegistry.setVisible('candidates',
      Boolean(candidatePoints?.length));
    if (window.__vtsViewport) {
      window.__vtsViewport.heatmap_cells = heatmapData?.cells?.length || 0;
      window.__vtsViewport.heatmap_visible = Boolean(heatmapVisible && heatmapData);
      window.__vtsViewport.candidates = candidatePoints?.length || 0;
    }
  }, [heatmapData, heatmapVisible, candidatePoints, selectedCandidate]);

  // Update draft waypoints markers
  useEffect(() => {
    const t = threeRef.current;
    if (!t) return;
    disposeGroup(t.draftGroup);
    (draftWaypoints || []).forEach((wp, idx) => {
      const pin = new THREE.Mesh(
        new THREE.SphereGeometry(0.26, 16, 16),
        new THREE.MeshStandardMaterial({ color: 0x9333ea, emissive: 0x7e22ce, emissiveIntensity: 0.4 })
      );
      pin.position.set(wp.x, (wp.z || 0) + 0.34, wp.y);
      t.draftGroup.add(pin);

      if (idx > 0) {
        const prev = draftWaypoints[idx - 1];
        const geo = new THREE.BufferGeometry().setFromPoints([
          new THREE.Vector3(prev.x, (prev.z || 0) + 0.34, prev.y),
          new THREE.Vector3(wp.x, (wp.z || 0) + 0.34, wp.y),
        ]);
        t.draftGroup.add(new THREE.Line(geo, new THREE.LineBasicMaterial({ color: 0x9333ea })));
      }
    });
  }, [draftWaypoints]);

  const hasMultiFloors = (sceneData?.floors?.length || 0) > 1;

  return (
    <div className="viewport-area" style={{ cursor: pickMode && !observing ? 'crosshair' : 'default' }}>
      <div ref={containerRef} className="viewport-canvas" />

      {pickMode && !observing && (
        <div className="pick-banner">
          <span>选点模式：点击地图添加目标点，支持拖拽调视角，按 Esc 退出</span>
          <button onClick={() => onExitPickMode?.()}>退出选点</button>
        </div>
      )}

      <div className="hud-top-left">
        {/* 精修：视角切换只保留顶栏一份；沙盘左上只留场景名+低频菜单，
            不再两排按钮遮内容。聚焦/剖切/画质/导出/楼层收进「更多」。 */}
        <div className="hud-card hud-compact">
          <strong>{sceneData?.name || '加载中...'}</strong>
          <span className="hud-mode-hint">
            {observing ? (shownTerminals.length ? `跟随 ${selectedTerminal}` : '观察接收端') : commView ? '通信观察' : viewMode === '2D' ? '2D 地图' : '3D 全景'}
          </span>
          {observing && shownTerminals.map((id) => (
            <button key={id} aria-pressed={selectedTerminal === id}
              className={selectedTerminal === id ? 'active' : ''}
              onClick={() => onSelectTerminal?.(id)}>{id}</button>
          ))}
          <button type="button" aria-expanded={menuOpen} onClick={() => setMenuOpen((v) => !v)}>
            更多 {menuOpen ? '▴' : '▾'}
          </button>
        </div>
        {menuOpen && (
          <div className="hud-card hud-menu">
            {(viewMode === '3D' || commView) && (
              <div className="hud-menu-row">
                <span>聚焦</span>
                {shownTerminals.map((id) => (
                  <button key={id} onClick={() => { handleFocusRobot(id); setMenuOpen(false); }}>{id}</button>
                ))}
                <button onClick={() => { onViewModeChange?.('OBSERVE'); setMenuOpen(false); }}>
                  {shownTerminals.length ? `观察 ${selectedTerminal}` : '观察接收端'}
                </button>
              </div>
            )}
            {observing && (
              <div className="hud-menu-row">
                <button onClick={() => { onViewModeChange?.('3D'); setMenuOpen(false); }}>退出观察</button>
                {observeAutoCutaway && !cutaway && <span role="status" className="hud-note">遮挡自动剖切中</span>}
              </div>
            )}
            {!is2D && (
              <div className="hud-menu-row">
                <span>墙体</span>
                <button className={cutaway ? 'active' : ''} onClick={() => setCutaway(true)}>剖切矮墙(1.2m)</button>
                <button className={!cutaway ? 'active' : ''} onClick={() => setCutaway(false)}>真实墙高</button>
              </div>
            )}
            {!is2D && (
              <div className="hud-menu-row">
                <span>画质</span>
                <button aria-pressed={!enhanced} className={!enhanced ? 'active' : ''} onClick={() => setEnhanced(false)}>基础档</button>
                <button aria-pressed={enhanced} className={enhanced ? 'active' : ''} onClick={() => setEnhanced(true)}>增强档</button>
                <button onClick={handleExportUgv} disabled={exportStatus === 'pending'}>
                  {exportStatus === 'pending' ? '导出中…' : '导出 UMR (.glb)'}
                </button>
                {exportStatus === 'fallback' && <span role="status">已导出备用模型</span>}
                {exportStatus === 'failed' && <span role="alert">导出失败</span>}
              </div>
            )}
            {hasMultiFloors && !observing && (
              <div className="hud-menu-row">
                <span>楼层</span>
                {sceneData.floors.map((f) => (
                  <button key={f.floor_idx}
                    className={activeFloor === f.floor_idx ? 'active' : ''}
                    onClick={() => onFloorChange(f.floor_idx)}>
                    {f.floor_id} ({f.elevation_z}m)
                  </button>
                ))}
                {viewMode === '3D' && (
                  <button className={activeFloor === 'ALL' ? 'active' : ''}
                    onClick={() => onFloorChange('ALL')}>全部楼层</button>
                )}
              </div>
            )}
            <div className="hud-menu-row">
              <span>操作</span>
              <span className="hud-note">左键旋转 · 滚轮缩放 · 右键平移{viewMode === '2D' ? ' · 点击添加航点' : ''}</span>
            </div>
          </div>
        )}
      </div>

      {/* OBSERVE 模式：跟随终端的状态固定在画面右上角，不再用 3D 浮标压在视线中央 */}
      {observing && observed && (
        <div className="hud-observe-tag" role="status">
          <strong>{observed.id}</strong>
          <span style={{ color: '#93c5fd' }}>{observed.state}</span>
          <span
            style={{
              // P2-5：电量数字绿统一成 #16a34a（不用亮绿 #4ade80）。
              color: observed.battery == null ? '#94a3b8' : observed.battery < 25 ? '#f87171' : '#16a34a',
              fontWeight: 700,
            }}
            title={seriesActive ? (observed.battery == null ? '本次仿真无电量数据' : '本次仿真电量') : undefined}
          >
            {observed.battery == null ? '—' : `${observed.battery}%`}
          </span>
        </div>
      )}

      {/* P2-1：2D 俯视房间名标签（DOM 覆盖层，12px 灰色字，半透明浅色背景；
          位置由渲染循环按正交相机投影定位，不拦截地图点击） */}
      <div className="room-labels" aria-hidden="true">
        {roomLabelList.map((room) => (
          <div
            key={room.key}
            ref={(el) => {
              if (el) roomLabelElsRef.current[room.key] = el;
              else delete roomLabelElsRef.current[room.key];
            }}
            className={`room-label${room.narrow ? ' narrow' : ''}`}
            style={{ display: 'none' }}
          >
            {room.label}
          </div>
        ))}
      </div>

      {/* 残留（审阅第六节问题 2）：2D 俯视航点标记（DOM 空心圆 + 数字，12px；
          位置由渲染循环按正交相机投影定位，不拦截地图点击） */}
      <div className="waypoint-markers" aria-hidden="true">
        {waypointMarkerList.map((wp) => (
          <div
            key={wp.key}
            ref={(el) => {
              if (el) waypointMarkerElsRef.current[wp.key] = el;
              else delete waypointMarkerElsRef.current[wp.key];
            }}
            className={`waypoint-marker${wp.dogOnly ? ' dog-only' : ''}`}
            style={{ display: 'none' }}
          >
            {wp.label}
          </div>
        ))}
      </div>

      {/* A5 链路 HUD：ugv_01 / ugv_02 头顶一行小字，只在 OBSERVE 跟随 / 3D 聚焦下显示 */}
      {['ugv_01', 'ugv_02'].map((id) => (
        <div
          key={id}
          ref={(el) => {
            linkHudElsRef.current[id] = el;
          }}
          className="hud-link-tag"
          style={{ display: 'none' }}
        />
      ))}

      <button type="button" className="hud-legend-toggle" aria-expanded={legendOpen}
        onClick={() => setLegendOpen((v) => !v)}>图例 {legendOpen ? '▾' : '▸'}</button>
      {legendOpen && (
      <div className="hud-legend">
        <span className="legend-item">
          <i className="legend-dot" style={{ background: '#eae8e1', border: '1px solid #94a3b8' }} />
          平地
        </span>
        <span className="legend-item">
          <i className="legend-dot" style={{ background: '#8da9c4' }} />
          坡道(双终端)
        </span>
        <span className="legend-item">
          <i className="legend-dot" style={{ background: '#d6b07c' }} />
          楼梯/台阶(仅狗)
        </span>
        <span className="legend-item">
          <i className="legend-dot" style={{ background: '#8db37e' }} />
          草坪/土路(仅狗)
        </span>
        <span className="legend-item">
          <i className="legend-dot" style={{ background: '#b7a6c4' }} />
          窄道(仅狗)
        </span>
        <span className="legend-item">
          <i className="legend-dot" style={{ background: '#76c99d' }} />
          充电桩
        </span>
        <span className="legend-item">
          <i className="legend-dot" style={{ background: '#f59e0b', border: '1px solid #dc2626' }} />
          临时障碍
        </span>
        {heatmapVisible && (
          <>
            <span className="legend-item">
              <i className="legend-dot" style={{ background: '#22c55e' }} />
              热力图 SNR&gt;恢复门限
            </span>
            <span className="legend-item">
              <i className="legend-dot" style={{ background: '#f59e0b' }} />
              热力图 40–触发门限
            </span>
            <span className="legend-item">
              <i className="legend-dot" style={{ background: '#ef4444' }} />
              热力图 SNR&lt;40
            </span>
            <span className="legend-item">
              <i className="legend-dot" style={{ background: '#16a34a' }} />
              选中点
            </span>
            <span className="legend-item">
              <i className="legend-dot" style={{ background: '#7c3aed' }} />
              候选点
            </span>
          </>
        )}
      </div>
      )}
    </div>
  );
});

export default SceneViewport;
