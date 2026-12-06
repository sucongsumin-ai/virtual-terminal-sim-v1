import React, { useEffect, useRef, useState } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { buildObstacleMesh, buildSceneGroup, disposeGroup } from './sceneBuilder';
import { createSceneTextures, disposeSceneTextures } from './sceneMaterials';
import { applySceneLighting, createSceneLighting, fitSceneShadow } from './sceneLighting';
import { createDogModel, createUgvModel } from './robotModels';
import { downloadUgvGlb } from './exportUgvGlb';
import { TERMINALS } from '../terminals';

const MAX_TRAIL_POINTS = 450;
const MAX_PLAN_POINTS = 256;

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

function createCoopBeam(pairMode = false) {
  const positions = new Float32Array(6);
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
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

  // Midpoint distance badge sprite
  const canvas = document.createElement('canvas');
  canvas.width = 192;
  canvas.height = 54;
  const ctx = canvas.getContext('2d');
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false }));
  sprite.scale.set(pairMode ? 1.34 : 1.65, pairMode ? 0.38 : 0.46, 1);

  const group = new THREE.Group();
  group.add(line, sprite);
  const cones = [];
  if (pairMode) {
    group.name = 'PairAlignmentBeam';
    // The antenna anchor's local +X is the radiating face normal.
    const coneGeometry = new THREE.ConeGeometry(0.25, 1, 24, 1, true);
    coneGeometry.rotateZ(Math.PI / 2).translate(0.5, 0, 0);
    const coneMaterial = new THREE.MeshBasicMaterial({
      transparent: true,
      opacity: 0.22,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    cones.push(new THREE.Mesh(coneGeometry, coneMaterial), new THREE.Mesh(coneGeometry, coneMaterial));
    group.add(...cones);
  }
  group.visible = false;

  let lastText = '';
  const update = (p1, p2, distM, mode = 'LOCKED') => {
    positions[0] = p1[0];
    positions[1] = p1[1];
    positions[2] = p1[2];
    positions[3] = p2[0];
    positions[4] = p2[1];
    positions[5] = p2[2];
    geometry.attributes.position.needsUpdate = true;
    line.computeLineDistances();

    const isWarn = mode === 'WARN';
    const isAligning = mode === 'ALIGNING';
    material.color.setHex(isWarn ? 0xef4444 : isAligning ? 0xf59e0b : 0x10b981);
    material.gapSize = pairMode && !isWarn ? 0 : 0.18;
    if (pairMode) {
      material.opacity = isWarn ? 0.92 : 0.72;
      cones[0].material.color.copy(material.color);
    }

    sprite.position.set((p1[0] + p2[0]) / 2, (p1[1] + p2[1]) / 2 + (pairMode ? 0.64 : 0.34), (p1[2] + p2[2]) / 2);
    const label = `${distM.toFixed(1)} m${isWarn ? ' !' : ''}`;
    const key = `${label}|${mode}`;
    if (key !== lastText) {
      lastText = key;
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      ctx.fillStyle = isWarn
        ? 'rgba(185, 28, 28, 0.9)'
        : isAligning
        ? 'rgba(180, 83, 9, 0.9)'
        : 'rgba(15, 118, 110, 0.9)';
      ctx.beginPath();
      ctx.roundRect(4, 4, 184, 46, 12);
      ctx.fill();
      ctx.strokeStyle = isWarn ? '#fca5a5' : isAligning ? '#fcd34d' : '#5eead4';
      ctx.lineWidth = 3;
      ctx.stroke();
      ctx.fillStyle = '#ffffff';
      ctx.font = 'bold 24px Consolas, monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(label, 96, 28);
      tex.needsUpdate = true;
    }
    group.visible = true;
  };

  return { group, update, cones };
}

export default function SceneViewport({
  sceneData,
  telemetry,
  coopState,
  alignment,
  obstacles,
  viewMode, // '3D' | '2D' | 'FPV'
  activeFloor, // floor_idx or 'ALL'
  selectedTerminal = 'ugv_01',
  onSelectTerminal,
  draftWaypoints,
  pickMode = false,
  onExitPickMode,
  focusRequest = null,
  onMapClick,
  onFloorChange,
}) {
  const is2D = viewMode === '2D';
  const firstPerson = viewMode === 'FPV';
  const obstacleKey = JSON.stringify(obstacles || []);

  const [cutaway, setCutaway] = useState(true);
  const [enhanced, setEnhanced] = useState(false);
  const [exportStatus, setExportStatus] = useState(null);
  const [followTarget, setFollowTarget] = useState(null);
  useEffect(() => {
    setFollowTarget((current) => (current ? selectedTerminal : null));
  }, [selectedTerminal]);

  const containerRef = useRef(null);
  const telemetryRef = useRef(telemetry);
  telemetryRef.current = telemetry;
  const coopStateRef = useRef(coopState);
  coopStateRef.current = coopState;
  const alignmentRef = useRef(alignment);
  alignmentRef.current = alignment;

  const stateRef = useRef({
    sceneData,
    viewMode,
    activeFloor,
    selectedTerminal,
    followTarget,
    pickMode,
    onMapClick,
  });
  stateRef.current = {
    sceneData,
    viewMode,
    activeFloor,
    selectedTerminal,
    followTarget,
    pickMode,
    onMapClick,
  };

  const threeRef = useRef(null);

  // Trigger smooth camera fly-to (automatically cancelled if user drags/zooms)
  const flyTo = (camPos, targetPos) => {
    const t = threeRef.current;
    if (!t || stateRef.current.viewMode !== '3D') return;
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
    // Clean 3/4 architectural sandbox vantage point framing full map including west spawns
    return {
      pos: new THREE.Vector3(cx - span * 0.08, span * 0.68, cy + span * 0.8),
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

  const handleFocusOverview = () => {
    setFollowTarget(null);
    const sd = stateRef.current.sceneData;
    if (!sd) return;
    const { pos, target } = getOverviewCamera(sd);
    flyTo(pos, target);
  };

  const handleFocusRobot = (tid) => {
    const t = threeRef.current;
    const data = telemetryRef.current?.[tid];
    if (!t || !data) return;
    const target = new THREE.Vector3(data.pose.x, (data.pose.z || 0) + 0.55, data.pose.y);
    const offset = TERMINALS[tid].isUgv ? new THREE.Vector3(-4.2, 3.6, 4.8) : new THREE.Vector3(-3.6, 3.1, 4.2);
    flyTo(target.clone().add(offset), target);
    onSelectTerminal?.(tid);
  };

  useEffect(() => {
    if (focusRequest?.terminalId) {
      handleFocusRobot(focusRequest.terminalId);
    }
  }, [focusRequest]);

  const handleToggleFollow = () => {
    setFollowTarget((prev) => {
      if (prev) return null;
      const tid = stateRef.current.selectedTerminal || 'ugv_01';
      handleFocusRobot(tid);
      return tid;
    });
  };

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

    const perspCam = new THREE.PerspectiveCamera(44, 1, 0.1, 260);
    const orthoCam = new THREE.OrthographicCamera(-25, 25, 15, -15, 0.1, 200);
    const fpvCam = new THREE.PerspectiveCamera(64, 1, 0.05, 150);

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
    scene.add(sceneHolder, obstacleGroup, pathGroup, draftGroup);

    // Update the dog first so the existing car-dog demo can aim at its current visual pose.
    const robotDefs = ['dog_01', 'ugv_01', 'ugv_02'].map((id) => {
      const { isUgv, color } = TERMINALS[id];
      const model = isUgv ? createUgvModel(id, color) : createDogModel();
      model.root.visible = false;
      scene.add(model.root);
      const statusTag = model.root.children.find((child) => child.isSprite);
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
    pathGroup.add(coopBeam.group, pairBeam.group);
    const pairAnchors = [ugv.beamAnchor, models.ugv_02.beamAnchor];
    pairAnchors.forEach((anchor, index) => { anchor.name = `PairAntenna${index + 1}`; });

    // Smooth visual pose states for 60Hz interpolation
    const visualStates = {};

    // Cancel camera fly-to as soon as user starts interacting manually
    const onControlStart = () => {
      if (threeRef.current) threeRef.current.flyAnim = null;
    };
    controls.addEventListener('start', onControlStart);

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
      if (!sd || !cb || vm === 'FPV' || !picking) return;

      const rect = renderer.domElement.getBoundingClientRect();
      const ndc = new THREE.Vector2(
        ((e.clientX - rect.left) / rect.width) * 2 - 1,
        -((e.clientY - rect.top) / rect.height) * 2 + 1
      );
      raycaster.setFromCamera(ndc, threeRef.current.activeCam);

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

    renderer.domElement.addEventListener('pointerdown', handlePointerDown);
    renderer.domElement.addEventListener('pointerup', handlePointerUp);

    const updateOrthoFrustum = (w, h) => {
      const sd = stateRef.current.sceneData;
      const sw = sd ? sd.width : 40;
      const sh = sd ? sd.height : 20;
      const aspect = w / Math.max(1, h);
      const pad = 1.16;
      let halfH = (sh * pad) / 2;
      let halfW = halfH * aspect;
      if (halfW < (sw * pad) / 2) {
        halfW = (sw * pad) / 2;
        halfH = halfW / aspect;
      }
      orthoCam.left = -halfW;
      orthoCam.right = halfW;
      orthoCam.top = halfH;
      orthoCam.bottom = -halfH;
      orthoCam.updateProjectionMatrix();
    };

    const handleResize = () => {
      const w = container.clientWidth || 800;
      const h = container.clientHeight || 500;
      renderer.setSize(w, h);
      perspCam.aspect = w / h;
      perspCam.updateProjectionMatrix();
      fpvCam.aspect = w / h;
      fpvCam.updateProjectionMatrix();
      updateOrthoFrustum(w, h);
    };

    threeRef.current = {
      scene,
      renderer,
      perspCam,
      orthoCam,
      fpvCam,
      activeCam: perspCam,
      controls,
      lighting,
      textures,
      sceneHolder,
      obstacleGroup,
      pathGroup,
      draftGroup,
      floorGroups: {},
      pathBuffers,
      models,
      visualStates,
      flyAnim: null,
      lastFollowPos: null,
      mapMode: null,
      mapSceneId: null,
      updateOrthoFrustum,
    };

    handleResize();
    const ro = new ResizeObserver(handleResize);
    ro.observe(container);

    let rafId = 0;
    let prevTime = performance.now();
    let prevCameraKey = '';
    let previousShadowTime = 0;
    const shadowPoses = new Map();
    const tmpPos = new THREE.Vector3();
    const tmpQuat = new THREE.Quaternion();
    const tmpBeamStart = new THREE.Vector3();
    const tmpPairEnd = new THREE.Vector3();
    const tmpDogTarget = new THREE.Vector3();
    const fpvForward = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), -Math.PI / 2);

    const animate = (now) => {
      rafId = requestAnimationFrame(animate);
      const dt = Math.min(0.1, Math.max(0.001, (now - prevTime) / 1000));
      prevTime = now;

      const t = threeRef.current;
      const { viewMode: mode, selectedTerminal: selId, sceneData: sd, followTarget: followId } = stateRef.current;
      const rawTel = telemetryRef.current;
      const cs = coopStateRef.current;
      const pair = alignmentRef.current;
      const posAlpha = 1 - Math.exp(-dt * 14);
      const actAlpha = 1 - Math.exp(-dt * 12);

      // 1. 60Hz smooth interpolation for robots + fixed-buffer trail/plan updates
      for (const { id, model, isUgv } of robotDefs) {
        const data = rawTel?.[id];
        if (!data || (sd && data.scene_id !== sd.scene_id)) continue;

        let vs = visualStates[id];
        const snap =
          !vs ||
          vs.scene_id !== data.scene_id ||
          Math.hypot(data.pose.x - vs.pose.x, data.pose.y - vs.pose.y) > 4.0;

        if (snap) {
          vs = {
            scene_id: data.scene_id,
            pose: { ...data.pose },
            lift_height: data.extra?.lift_height ?? 0.8,
            gimbal_yaw: data.extra?.gimbal_yaw ?? 0,
            gimbal_pitch: data.extra?.gimbal_pitch ?? 0,
          };
          visualStates[id] = vs;
        } else {
          vs.pose.x += (data.pose.x - vs.pose.x) * posAlpha;
          vs.pose.y += (data.pose.y - vs.pose.y) * posAlpha;
          vs.pose.z += ((data.pose.z || 0) - (vs.pose.z || 0)) * posAlpha;
          vs.pose.roll += shortestAngleDeltaDeg(vs.pose.roll || 0, data.pose.roll || 0) * posAlpha;
          vs.pose.pitch += shortestAngleDeltaDeg(vs.pose.pitch || 0, data.pose.pitch || 0) * posAlpha;
          vs.pose.yaw += shortestAngleDeltaDeg(vs.pose.yaw || 0, data.pose.yaw || 0) * posAlpha;
          if (isUgv) {
            vs.lift_height += ((data.extra?.lift_height ?? 0.8) - vs.lift_height) * actAlpha;
            vs.gimbal_yaw += shortestAngleDeltaDeg(vs.gimbal_yaw, data.extra?.gimbal_yaw ?? 0) * actAlpha;
            vs.gimbal_pitch += ((data.extra?.gimbal_pitch ?? 0) - vs.gimbal_pitch) * actAlpha;
          }
        }

        const blended = {
          ...data,
          pose: vs.pose,
          extra:
            isUgv
              ? {
                  ...data.extra,
                  lift_height: vs.lift_height,
                  gimbal_yaw: vs.gimbal_yaw,
                  gimbal_pitch: vs.gimbal_pitch,
                  pair_alignment_active: Boolean(pair),
                }
              : data.extra,
        };
        if (id === 'ugv_01' && cs?.active && visualStates.dog_01) {
          const dv = visualStates.dog_01;
          tmpDogTarget.set(dv.pose.x, (dv.pose.z || 0) + 0.52, dv.pose.y);
          model.applyTelemetry(blended, dt, tmpDogTarget, now);
        } else {
          model.applyTelemetry(blended, dt, null, now);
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
          pb.pulse.group.visible = false;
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
            const planPts = [
              [vs.pose.x, (vs.pose.z || 0) + 0.11, vs.pose.y],
              ...data.planned_path.map(([px, py, pz]) => [px, (pz || 0) + 0.11, py]),
            ];
            writePointsToLineBuffer(pb.plan, planPts, true);
            const endPt = data.planned_path[data.planned_path.length - 1];
            pb.pulse.group.visible = true;
            pb.pulse.group.position.set(endPt[0], (endPt[2] || 0) + 0.045, endPt[1]);
            const pulseT = (now * 0.0022) % 1;
            const scale = 0.85 + pulseT * 1.15;
            pb.pulse.wave.scale.set(scale, scale, 1);
            pb.pulse.waveMat.opacity = (1 - pulseT) * 0.7;
          } else {
            if (pb.plan.count > 0) writePointsToLineBuffer(pb.plan, []);
            pb.pulse.group.visible = false;
          }
        }
      }

      // 1.5 Update dynamic coop beam anchored exactly to phased-array panel front face center
      if (cs?.active && visualStates.ugv_01 && visualStates.dog_01 && mode !== 'FPV') {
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
      } else {
        coopBeam.group.visible = false;
      }
      const pairVisible = pair && mode !== 'FPV' && sd
        && visualStates.ugv_01?.scene_id === sd.scene_id && visualStates.ugv_02?.scene_id === sd.scene_id;
      if (pairVisible) {
        ugv.beamAnchor.getWorldPosition(tmpBeamStart);
        models.ugv_02.beamAnchor.getWorldPosition(tmpPairEnd);
        const beamMode = pair.los_status === 'NLoS' ? 'WARN' : pair.is_aligned ? 'LOCKED' : 'ALIGNING';
        pairBeam.update(tmpBeamStart.toArray(), tmpPairEnd.toArray(), pair.distance_3d_m, beamMode);
        const length = Math.min(pair.distance_3d_m * 0.42, 3.2);
        pairBeam.cones.forEach((cone, index) => {
          cone.visible = mode !== '2D' && length > 0;
          if (!cone.visible) return;
          cone.position.copy(index === 0 ? tmpBeamStart : tmpPairEnd);
          pairAnchors[index].getWorldQuaternion(cone.quaternion);
          cone.scale.setScalar(length);
        });
      } else {
        pairBeam.group.visible = false;
      }

      // 2. Camera mode update (FPV / Smooth Fly-to / Soft Follow / Orbit)
      let shadowPoseChanged = false;
      for (const { id, model, statusTag } of robotDefs) {
        const data = rawTel?.[id];
        model.root.visible = Boolean(data && (!sd || data.scene_id === sd.scene_id) && (mode !== 'FPV' || id !== selId));
        statusTag.visible = mode !== 'FPV';
        const visual = visualStates[id];
        if (mode !== '2D') {
          let key = '';
          if (model.root.visible && visual) {
            const { pose, lift_height, gimbal_yaw, gimbal_pitch } = visual;
            key = `${pose.x.toFixed(2)}:${pose.y.toFixed(2)}:${pose.z.toFixed(2)}:${Math.round(pose.yaw)}:${Math.round(pose.pitch)}:${Math.round(pose.roll)}:${lift_height.toFixed(2)}:${Math.round(gimbal_yaw)}:${Math.round(gimbal_pitch)}`;
          }
          if (shadowPoses.get(id) !== key) shadowPoseChanged = true;
          if (now - previousShadowTime >= 30) shadowPoses.set(id, key);
        }
      }
      if (mode === 'FPV') {
        const model = models[selId] || ugv;
        model.cameraMount.getWorldPosition(tmpPos);
        model.cameraMount.getWorldQuaternion(tmpQuat).multiply(fpvForward);
        const cameraKey = `${sd?.scene_id}:${selId}`;
        const snap = cameraKey !== prevCameraKey || fpvCam.position.distanceToSquared(tmpPos) > 16;
        const alpha = snap ? 1 : 1 - Math.exp(-dt * 11);
        fpvCam.position.lerp(tmpPos, alpha);
        fpvCam.quaternion.slerp(tmpQuat, alpha);
        prevCameraKey = cameraKey;
      } else {
        prevCameraKey = '';

        // Smooth fly-to transition
        if (t.flyAnim && mode === '3D') {
          const prog = Math.min(1, (now - t.flyAnim.startTime) / t.flyAnim.duration);
          const ease = 1 - Math.pow(1 - prog, 3);
          perspCam.position.lerpVectors(t.flyAnim.startPos, t.flyAnim.endPos, ease);
          controls.target.lerpVectors(t.flyAnim.startTarget, t.flyAnim.endTarget, ease);
          if (prog >= 1) t.flyAnim = null;
        } else if (followId && mode === '3D') {
          // Soft delta-follow: tracks robot motion while letting user freely orbit/zoom
          const vs = visualStates[followId];
          if (vs) {
            const cur = new THREE.Vector3(vs.pose.x, (vs.pose.z || 0) + 0.55, vs.pose.y);
            if (t.lastFollowPos && t.lastFollowId === followId) {
              const delta = cur.clone().sub(t.lastFollowPos);
              if (delta.lengthSq() < 16) {
                controls.target.add(delta);
                perspCam.position.add(delta);
              }
            }
            t.lastFollowPos = cur;
            t.lastFollowId = followId;
          }
        } else {
          t.lastFollowPos = null;
          t.lastFollowId = null;
        }

        controls.update();
      }

      if (shadowPoseChanged && now - previousShadowTime >= 30) {
        renderer.shadowMap.needsUpdate = true;
        previousShadowTime = now;
      }
      const camera = mode === 'FPV' ? fpvCam : t.activeCam;
      if (lighting.sky.visible) lighting.sky.position.copy(camera.position);
      renderer.render(scene, camera);
    };
    rafId = requestAnimationFrame(animate);

    return () => {
      cancelAnimationFrame(rafId);
      ro.disconnect();
      controls.removeEventListener('start', onControlStart);
      renderer.domElement.removeEventListener('pointerdown', handlePointerDown);
      renderer.domElement.removeEventListener('pointerup', handlePointerUp);
      controls.dispose();
      for (const group of [sceneHolder, obstacleGroup, pathGroup, draftGroup]) {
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
    const bounds = new THREE.Box3().setFromObject(t.staticScene.root);
    fitSceneShadow(t.lighting, sceneData, Math.min(0, bounds.min.y), Math.max(3, bounds.max.y));
  }, [sceneData]);

  useEffect(() => {
    const t = threeRef.current;
    if (!t?.staticScene) return;
    t.staticScene.setView(viewMode, cutaway);
    applySceneLighting(t.scene, t.renderer, t.lighting, sceneData.scene_id, viewMode);
  }, [sceneData, viewMode, cutaway, is2D]);

  // Camera framing & smooth scene transition
  useEffect(() => {
    const t = threeRef.current;
    if (!t || !sceneData) return;

    t.controls.enabled = !firstPerson;
    t.pathGroup.visible = t.draftGroup.visible = !firstPerson;

    if (firstPerson) return;

    const sceneChanged = t.mapSceneId !== sceneData.scene_id;
    const modeChanged = t.mapMode !== viewMode;
    if (!sceneChanged && !modeChanged) return;

    const firstLoad = t.mapSceneId === null;
    t.mapMode = viewMode;
    t.mapSceneId = sceneData.scene_id;

    if (sceneChanged) {
      setFollowTarget(null);
      t.lastFollowPos = null;
    }

    const cx = sceneData.width / 2;
    const cy = sceneData.height / 2;

    if (viewMode === '2D') {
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
    } else {
      t.activeCam = t.perspCam;
      t.perspCam.up.set(0, 1, 0);
      t.controls.object = t.perspCam;
      t.controls.enableRotate = true;
      const { pos, target } = getOverviewCamera(sceneData);
      if (firstLoad || modeChanged) {
        t.flyAnim = null;
        t.perspCam.position.copy(pos);
        t.controls.target.copy(target);
        t.controls.update();
      } else {
        flyTo(pos, target);
      }
    }
  }, [sceneData, viewMode, firstPerson]);

  // Floor visibility filtering (2D & 3D multi-floor control)
  useEffect(() => {
    const t = threeRef.current;
    if (!t) return;
    Object.entries(t.floorGroups).forEach(([fIdx, group]) => {
      group.visible = activeFloor === 'ALL' || firstPerson ? true : Number(fIdx) === Number(activeFloor);
    });
    t.renderer.shadowMap.needsUpdate = true;
  }, [activeFloor, sceneData, firstPerson]);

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
    <div className="viewport-area" style={{ cursor: pickMode && !firstPerson ? 'crosshair' : 'default' }}>
      <div ref={containerRef} className="viewport-canvas" />

      {pickMode && !firstPerson && (
        <div className="pick-banner">
          <span>选点模式：点击地图添加目标点，支持拖拽调视角，按 Esc 退出</span>
          <button onClick={() => onExitPickMode?.()}>退出选点</button>
        </div>
      )}

      <div className="hud-top-left">
        <div className="hud-card">
          <strong>{sceneData?.name || '加载中...'}</strong>
          <div style={{ color: '#5a6d85', marginTop: 2 }}>
            {firstPerson
              ? '第一视角 · 随终端移动与转向'
              : viewMode === '2D'
              ? '2D 俯视调度视图 · 点击地图添加航点 · 滚轮缩放/右键平移'
              : '3D 建筑沙盘 · 左键旋转 / 右键贴地平移 / 点击选点'}
          </div>
        </div>

        {viewMode === '3D' && (
          <div className="hud-card" style={{ display: 'flex', alignItems: 'center', gap: 5, flexWrap: 'wrap' }}>
            <button onClick={handleFocusOverview}>全景</button>
            {Object.keys(TERMINALS).map((id) => (
              <button key={id} onClick={() => handleFocusRobot(id)}>聚焦 {id}</button>
            ))}
            <button className={followTarget ? 'active' : ''} onClick={handleToggleFollow}>
              {followTarget ? `跟随中: ${followTarget}` : '跟随: 关'}
            </button>
            <span style={{ color: '#cbd5e1' }}>|</span>
            <button className={cutaway ? 'active' : ''} onClick={() => setCutaway(true)}>
              剖切矮墙(1.2m)
            </button>
            <button className={!cutaway ? 'active' : ''} onClick={() => setCutaway(false)}>
              真实墙高
            </button>
          </div>
        )}

        {firstPerson && (
          <div className="hud-card" style={{ display: 'flex', gap: 6 }}>
            {Object.keys(TERMINALS).map((id) => (
              <button
                key={id}
                aria-pressed={selectedTerminal === id}
                className={selectedTerminal === id ? 'active' : ''}
                onClick={() => onSelectTerminal?.(id)}
              >
                {id} 视角
              </button>
            ))}
          </div>
        )}

        {!is2D && (
          <div className="hud-card" role="group" aria-label="渲染画质" style={{ display: 'flex', alignSelf: 'flex-start', gap: 5 }}>
            <button aria-pressed={!enhanced} className={!enhanced ? 'active' : ''} onClick={() => setEnhanced(false)}>
              基础档
            </button>
            <button aria-pressed={enhanced} className={enhanced ? 'active' : ''} onClick={() => setEnhanced(true)}>
              增强档
            </button>
          </div>
        )}

        {!is2D && (
          <div className="hud-card" style={{ alignSelf: 'flex-start' }}>
            <button onClick={handleExportUgv} disabled={exportStatus === 'pending'}>
              {exportStatus === 'pending' ? '正在导出 UMR…' : '导出 UMR 3D (.glb)'}
            </button>
            {exportStatus === 'fallback' && <span role="status"> 已导出备用底盘模型</span>}
            {exportStatus === 'failed' && <span role="alert"> 导出失败，请重试</span>}
          </div>
        )}

        {hasMultiFloors && !firstPerson && (
          <div className="hud-card" style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
            <span style={{ fontWeight: 700, color: '#475569' }}>选点/显示楼层：</span>
            {sceneData.floors.map((f) => (
              <button
                key={f.floor_idx}
                className={activeFloor === f.floor_idx ? 'active' : ''}
                onClick={() => onFloorChange(f.floor_idx)}
              >
                {f.floor_id} ({f.elevation_z}m)
              </button>
            ))}
            {viewMode === '3D' && (
              <button
                className={activeFloor === 'ALL' ? 'active' : ''}
                onClick={() => onFloorChange('ALL')}
              >
                全部楼层
              </button>
            )}
          </div>
        )}
      </div>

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
      </div>
    </div>
  );
}
