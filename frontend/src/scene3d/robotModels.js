import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';

function matStd(color, roughness = 0.45, metalness = 0.2, extra = {}) {
  return new THREE.MeshStandardMaterial({ color, roughness, metalness, ...extra });
}

function addMesh(parent, geo, mat, pos = [0, 0, 0], rot = [0, 0, 0], cast = true) {
  const mesh = new THREE.Mesh(geo, mat);
  mesh.position.set(pos[0], pos[1], pos[2]);
  mesh.rotation.set(rot[0], rot[1], rot[2]);
  mesh.castShadow = cast;
  mesh.receiveShadow = true;
  parent.add(mesh);
  return mesh;
}

function extrudeProfile(points, depth, bevel = 0.018) {
  const shape = new THREE.Shape();
  shape.moveTo(points[0][0], points[0][1]);
  for (let i = 1; i < points.length; i++) {
    shape.lineTo(points[i][0], points[i][1]);
  }
  shape.closePath();
  const geo = new THREE.ExtrudeGeometry(shape, {
    depth: Math.max(0.01, depth - bevel * 2),
    bevelEnabled: bevel > 0,
    bevelThickness: bevel,
    bevelSize: bevel,
    bevelSegments: 2,
    curveSegments: 8,
  });
  geo.center();
  return geo;
}

// Shared radial contact shadow texture for grounded architectural-model feel
let sharedShadowTex = null;
function createContactShadow(rx, rz, opacity = 0.36) {
  if (!sharedShadowTex) {
    const c = document.createElement('canvas');
    c.width = c.height = 128;
    const ctx = c.getContext('2d');
    const g = ctx.createRadialGradient(64, 64, 14, 64, 64, 62);
    g.addColorStop(0, 'rgba(15, 23, 42, 0.72)');
    g.addColorStop(0.58, 'rgba(15, 23, 42, 0.28)');
    g.addColorStop(1, 'rgba(15, 23, 42, 0.0)');
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, 128, 128);
    sharedShadowTex = new THREE.CanvasTexture(c);
  }
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(rx * 2, rz * 2),
    new THREE.MeshBasicMaterial({
      map: sharedShadowTex,
      transparent: true,
      opacity,
      depthWrite: false,
    })
  );
  mesh.rotation.x = -Math.PI / 2;
  mesh.position.y = 0.016;
  return mesh;
}

function applyPose(root, { x, y, z, roll, pitch, yaw }) {
  root.position.set(x, z, y);
  root.rotation.set(
    THREE.MathUtils.degToRad(roll || 0),
    -THREE.MathUtils.degToRad(yaw || 0),
    THREE.MathUtils.degToRad(pitch || 0)
  );
}

function createStatusTag(initialTitle) {
  const canvas = document.createElement('canvas');
  canvas.width = 280;
  canvas.height = 66;
  const ctx = canvas.getContext('2d');
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  const mat = new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false });
  const sprite = new THREE.Sprite(mat);
  sprite.scale.set(2.1, 0.5, 1);

  let lastKey = '';
  const update = (id, state, batteryPct, accentColor) => {
    const key = `${id}|${state}|${Math.round(batteryPct)}`;
    if (key === lastKey) return;
    lastKey = key;

    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = 'rgba(15, 23, 42, 0.86)';
    ctx.beginPath();
    ctx.roundRect(4, 4, 272, 58, 12);
    ctx.fill();

    ctx.strokeStyle = state === 'ERROR' ? '#ef4444' : accentColor;
    ctx.lineWidth = 3.5;
    ctx.stroke();

    ctx.fillStyle = '#ffffff';
    ctx.font = 'bold 21px "Segoe UI", sans-serif';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    ctx.fillText(id, 18, 33);

    ctx.fillStyle = state === 'ERROR' ? '#fca5a5' : '#93c5fd';
    ctx.font = 'bold 17px Consolas, monospace';
    ctx.textAlign = 'center';
    ctx.fillText(state, 156, 33);

    ctx.fillStyle = batteryPct < 25 ? '#f87171' : '#4ade80';
    ctx.textAlign = 'right';
    ctx.fillText(`${Math.round(batteryPct)}%`, 262, 33);

    tex.needsUpdate = true;
  };

  update(initialTitle, 'IDLE', 100, '#3b82f6');
  return { sprite, update };
}

export function createUgvModel() {
  const root = new THREE.Group();
  root.rotation.order = 'YZX';

  // Soft ground contact shadow ring
  root.add(createContactShadow(0.92, 0.68, 0.34));

  const matSlate = matStd(0x263f5c, 0.38, 0.34);
  const matBlue = matStd(0x1b75d0, 0.33, 0.28);
  const matGraphite = matStd(0x1d2630, 0.62, 0.22);
  const matMetal = matStd(0x9fb0c0, 0.34, 0.62);
  const matDarkMetal = matStd(0x4b5c6e, 0.42, 0.55);
  const matRubber = matStd(0x14191f, 0.9, 0.05);
  const matSensor = matStd(0x0c131c, 0.16, 0.45);
  const matHeadlight = matStd(0xa5f3fc, 0.2, 0.1, { emissive: 0x38bdf8, emissiveIntensity: 0.75 });
  const matTaillight = matStd(0xf87171, 0.25, 0.1, { emissive: 0xdc2626, emissiveIntensity: 0.65 });
  const matStatusGreen = matStd(0x4ade80, 0.25, 0.1, { emissive: 0x22c55e, emissiveIntensity: 0.8 });

  // 1. Low-CG graphite underbody tub
  addMesh(root, new RoundedBoxGeometry(1.16, 0.17, 0.64, 2, 0.03), matGraphite, [0, 0.255, 0]);
  addMesh(root, new RoundedBoxGeometry(0.18, 0.04, 0.56, 1, 0.01), matDarkMetal, [0.6, 0.21, 0], [0, 0, 0.42]);

  // 2. Chamfered main industrial body shell
  const hullGeo = extrudeProfile(
    [
      [-0.62, -0.11],
      [0.54, -0.11],
      [0.65, -0.02],
      [0.57, 0.12],
      [-0.55, 0.12],
      [-0.63, 0.04],
    ],
    0.72,
    0.022
  );
  addMesh(root, hullGeo, matSlate, [0, 0.43, 0]);

  const capGeo = extrudeProfile(
    [
      [-0.5, -0.04],
      [0.48, -0.04],
      [0.54, 0.045],
      [-0.48, 0.045],
    ],
    0.66,
    0.016
  );
  addMesh(root, capGeo, matBlue, [0.02, 0.55, 0]);

  // Segmented top service hatches
  addMesh(root, new RoundedBoxGeometry(0.3, 0.026, 0.5, 2, 0.01), matGraphite, [0.33, 0.598, 0]);
  addMesh(root, new RoundedBoxGeometry(0.42, 0.024, 0.54, 2, 0.01), matDarkMetal, [-0.14, 0.597, 0]);
  addMesh(root, new RoundedBoxGeometry(0.2, 0.03, 0.46, 2, 0.01), matGraphite, [-0.46, 0.598, 0]);
  addMesh(root, new RoundedBoxGeometry(0.03, 0.025, 0.3, 1, 0.008), matMetal, [-0.57, 0.58, 0]);
  addMesh(root, new RoundedBoxGeometry(0.025, 0.022, 0.12, 1, 0.006), matStatusGreen, [-0.57, 0.53, 0]);

  // 3. Layered bumpers & front sensor visor
  addMesh(root, new RoundedBoxGeometry(0.11, 0.11, 0.82, 2, 0.028), matGraphite, [0.64, 0.28, 0]);
  addMesh(root, new RoundedBoxGeometry(0.06, 0.045, 0.56, 2, 0.014), matRubber, [0.69, 0.275, 0]);
  addMesh(root, new RoundedBoxGeometry(0.09, 0.1, 0.78, 2, 0.024), matGraphite, [-0.63, 0.28, 0]);
  addMesh(root, new RoundedBoxGeometry(0.05, 0.04, 0.52, 2, 0.012), matRubber, [-0.67, 0.275, 0]);
  addMesh(root, new RoundedBoxGeometry(0.07, 0.085, 0.3, 2, 0.016), matSensor, [0.6, 0.425, 0]);
  addMesh(root, new THREE.CylinderGeometry(0.026, 0.026, 0.03, 16), matDarkMetal, [0.635, 0.425, 0], [0, 0, Math.PI / 2]);

  // 4. Wrap-around fenders & 4 spinning wheels
  const wheelRadius = 0.195;
  const tireGeo = new THREE.CylinderGeometry(wheelRadius, wheelRadius, 0.175, 24);
  const innerRimGeo = new THREE.CylinderGeometry(0.124, 0.124, 0.182, 20);
  const outerRimGeo = new THREE.CylinderGeometry(0.112, 0.112, 0.028, 20);
  const hubGeo = new THREE.CylinderGeometry(0.046, 0.046, 0.04, 16);
  const spokeGeo = new THREE.BoxGeometry(0.2, 0.024, 0.018);
  const treadGeo = new RoundedBoxGeometry(0.036, 0.184, 0.026, 1, 0.008);
  const armGeo = new RoundedBoxGeometry(0.1, 0.055, 0.18, 1, 0.012);

  const fenderShape = new THREE.Shape();
  fenderShape.absarc(0, 0, 0.268, 0.16 * Math.PI, 0.84 * Math.PI, false);
  fenderShape.absarc(0, 0, 0.236, 0.84 * Math.PI, 0.16 * Math.PI, true);
  fenderShape.closePath();
  const fenderGeo = new THREE.ExtrudeGeometry(fenderShape, {
    depth: 0.22,
    bevelEnabled: true,
    bevelThickness: 0.01,
    bevelSize: 0.01,
    bevelSegments: 2,
    curveSegments: 16,
  });
  fenderGeo.center();

  const sideTrimGeo = new RoundedBoxGeometry(0.32, 0.036, 0.024, 1, 0.008);
  const headlightGeo = new RoundedBoxGeometry(0.032, 0.052, 0.145, 1, 0.01);
  const taillightGeo = new RoundedBoxGeometry(0.028, 0.044, 0.12, 1, 0.008);
  const wheels = [];

  for (const side of [-1, 1]) {
    addMesh(root, sideTrimGeo, matMetal, [0, 0.455, side * 0.372]);
    addMesh(root, headlightGeo, matHeadlight, [0.595, 0.445, side * 0.245]);
    addMesh(root, taillightGeo, matTaillight, [-0.625, 0.455, side * 0.24]);

    for (const wx of [-0.41, 0.41]) {
      addMesh(root, armGeo, matDarkMetal, [wx, 0.215, side * 0.34]);
      addMesh(root, fenderGeo, matGraphite, [wx, 0.365, side * 0.415]);

      const wheel = new THREE.Group();
      wheel.position.set(wx, wheelRadius, side * 0.435);
      root.add(wheel);
      wheels.push(wheel);

      addMesh(wheel, tireGeo, matRubber, [0, 0, 0], [Math.PI / 2, 0, 0]);
      addMesh(wheel, innerRimGeo, matDarkMetal, [0, 0, 0], [Math.PI / 2, 0, 0]);
      addMesh(wheel, outerRimGeo, matMetal, [0, 0, side * 0.084], [Math.PI / 2, 0, 0]);
      addMesh(wheel, hubGeo, matGraphite, [0, 0, side * 0.095], [Math.PI / 2, 0, 0]);

      for (let s = 0; s < 3; s++) {
        addMesh(wheel, spokeGeo, matGraphite, [0, 0, side * 0.095], [0, 0, (s * Math.PI) / 3], false);
      }
      for (let i = 0; i < 12; i++) {
        const ang = (i * Math.PI) / 6;
        const lug = new THREE.Mesh(treadGeo, matRubber);
        lug.position.set(Math.cos(ang) * (wheelRadius - 0.005), Math.sin(ang) * (wheelRadius - 0.005), 0);
        lug.rotation.set(Math.PI / 2, 0, ang, 'ZXY');
        lug.castShadow = true;
        wheel.add(lug);
      }
    }
  }

  // 5. Telescopic 3-stage mast
  const mastX = -0.14;
  addMesh(root, new RoundedBoxGeometry(0.3, 0.048, 0.3, 2, 0.016), matMetal, [mastX, 0.625, 0]);
  const boltGeo = new THREE.CylinderGeometry(0.014, 0.014, 0.02, 8);
  for (const bx of [-0.11, 0.11]) {
    for (const bz of [-0.11, 0.11]) {
      addMesh(root, boltGeo, matGraphite, [mastX + bx, 0.652, bz], [0, 0, 0], false);
    }
  }
  addMesh(root, new THREE.CylinderGeometry(0.084, 0.092, 0.17, 20), matGraphite, [mastX, 0.725, 0]);
  addMesh(root, new THREE.CylinderGeometry(0.095, 0.095, 0.032, 20), matDarkMetal, [mastX, 0.805, 0]);

  const midTube = addMesh(root, new THREE.CylinderGeometry(0.062, 0.064, 1.0, 20), matDarkMetal, [mastX, 0.76, 0]);
  const midCollar = addMesh(root, new THREE.CylinderGeometry(0.075, 0.075, 0.036, 20), matGraphite, [mastX, 0.8, 0]);
  const innerRod = addMesh(root, new THREE.CylinderGeometry(0.042, 0.042, 1.0, 18), matMetal, [mastX, 0.78, 0]);

  // 6. Industrial PTZ Gimbal
  const gimbalGroup = new THREE.Group();
  gimbalGroup.position.set(mastX, 0.8, 0);
  root.add(gimbalGroup);

  addMesh(gimbalGroup, new THREE.CylinderGeometry(0.078, 0.068, 0.046, 20), matGraphite, [0, 0.023, 0]);
  addMesh(gimbalGroup, new THREE.CylinderGeometry(0.082, 0.082, 0.012, 20), matMetal, [0, 0.046, 0]);
  addMesh(gimbalGroup, new RoundedBoxGeometry(0.16, 0.042, 0.29, 2, 0.014), matGraphite, [-0.01, 0.068, 0]);

  const armSideGeo = new RoundedBoxGeometry(0.11, 0.145, 0.036, 2, 0.012);
  const pivotCapGeo = new THREE.CylinderGeometry(0.034, 0.034, 0.022, 16);
  for (const s of [-1, 1]) {
    addMesh(gimbalGroup, armSideGeo, matGraphite, [-0.01, 0.145, s * 0.132]);
    addMesh(gimbalGroup, pivotCapGeo, matMetal, [-0.01, 0.175, s * 0.154], [Math.PI / 2, 0, 0]);
  }

  addMesh(gimbalGroup, new RoundedBoxGeometry(0.22, 0.155, 0.21, 2, 0.032), matBlue, [0.02, 0.175, 0]);
  addMesh(gimbalGroup, new RoundedBoxGeometry(0.15, 0.03, 0.17, 1, 0.01), matSlate, [0, 0.258, 0]);
  addMesh(gimbalGroup, new RoundedBoxGeometry(0.034, 0.118, 0.175, 2, 0.014), matSensor, [0.125, 0.175, 0]);
  addMesh(gimbalGroup, new THREE.CylinderGeometry(0.048, 0.052, 0.038, 20), matDarkMetal, [0.148, 0.175, -0.028], [0, 0, -Math.PI / 2]);
  addMesh(gimbalGroup, new THREE.CylinderGeometry(0.042, 0.042, 0.014, 20), matMetal, [0.168, 0.175, -0.028], [0, 0, -Math.PI / 2]);
  addMesh(gimbalGroup, new THREE.CylinderGeometry(0.032, 0.032, 0.012, 20), matHeadlight, [0.172, 0.175, -0.028], [0, 0, -Math.PI / 2]);
  addMesh(gimbalGroup, new THREE.CylinderGeometry(0.024, 0.024, 0.026, 16), matMetal, [0.145, 0.182, 0.048], [0, 0, -Math.PI / 2]);
  addMesh(gimbalGroup, new THREE.CylinderGeometry(0.016, 0.016, 0.012, 14), matSensor, [0.158, 0.182, 0.048], [0, 0, -Math.PI / 2]);
  addMesh(gimbalGroup, new THREE.SphereGeometry(0.01, 10, 10), matStatusGreen, [0.142, 0.135, 0.055], [0, 0, 0], false);

  // Onboard FPV camera mount
  const cameraMount = new THREE.Object3D();
  cameraMount.position.set(0.24, 0.18, 0);
  gimbalGroup.add(cameraMount);

  const fovCone = new THREE.Mesh(
    new THREE.ConeGeometry(0.24, 0.72, 20, 1, true),
    new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.1,
      side: THREE.DoubleSide,
      depthWrite: false,
    })
  );
  fovCone.rotation.z = Math.PI / 2;
  fovCone.position.set(0.535, 0.175, -0.028);
  gimbalGroup.add(fovCone);

  const tag = createStatusTag('ugv_01');
  root.add(tag.sprite);

  let wheelAngle = 0;

  const applyTelemetry = (t, dt = 0) => {
    applyPose(root, t.pose);
    const liftH = THREE.MathUtils.clamp(t.extra?.lift_height ?? 0.8, 0.8, 2.5);
    const ext = Math.max(0.02, liftH - 0.8);

    const midTop = 0.8 + ext * 0.52;
    const midLen = Math.max(0.08, midTop - 0.68);
    midTube.scale.y = midLen;
    midTube.position.y = 0.68 + midLen / 2;
    midCollar.position.y = midTop;

    const rodBase = Math.max(0.7, midTop - 0.14);
    const rodLen = Math.max(0.06, liftH - rodBase + 0.02);
    innerRod.scale.y = rodLen;
    innerRod.position.y = rodBase + rodLen / 2;

    gimbalGroup.position.y = liftH;
    gimbalGroup.rotation.y = -THREE.MathUtils.degToRad(t.extra?.gimbal_yaw ?? 0);

    // Spin wheels proportionally to linear speed
    const speed = t.speed_mps || 0;
    if (dt > 0 && Math.abs(speed) > 0.01) {
      wheelAngle -= (speed * dt) / wheelRadius;
      for (const w of wheels) {
        w.rotation.z = wheelAngle;
      }
    }

    tag.sprite.position.set(0, liftH + 0.62, 0);
    tag.update(t.terminal_id, t.task_state, t.battery_pct, '#1b75d0');
  };

  return { root, cameraMount, applyTelemetry };
}

export function createDogModel() {
  const root = new THREE.Group();
  root.rotation.order = 'YZX';

  // Soft ground contact shadow ring
  root.add(createContactShadow(0.62, 0.42, 0.32));

  const body = new THREE.Group();
  root.add(body);

  const matYellow = matStd(0xefa21e, 0.38, 0.2);
  const matGraphite = matStd(0x1f2832, 0.56, 0.26);
  const matCarbon = matStd(0x131a21, 0.74, 0.16);
  const matAlloy = matStd(0x8fa1b0, 0.34, 0.62);
  const matSensor = matStd(0x0b121a, 0.16, 0.45);
  const matVisor = matStd(0x67e8f9, 0.22, 0.18, { emissive: 0x06b6d4, emissiveIntensity: 0.75 });
  const matRearLed = matStd(0xf87171, 0.3, 0.1, { emissive: 0xdc2626, emissiveIntensity: 0.55 });

  // 1. Narrowed waist core + wider front/rear shoulder blocks
  addMesh(body, new RoundedBoxGeometry(0.84, 0.17, 0.29, 2, 0.04), matGraphite, [0, -0.015, 0]);
  const shoulderMountGeo = new RoundedBoxGeometry(0.24, 0.175, 0.39, 2, 0.042);
  addMesh(body, shoulderMountGeo, matGraphite, [0.3, -0.01, 0]);
  addMesh(body, shoulderMountGeo, matGraphite, [-0.3, -0.01, 0]);

  const shellGeo = extrudeProfile(
    [
      [-0.45, -0.04],
      [0.44, -0.04],
      [0.47, 0.03],
      [0.39, 0.1],
      [-0.39, 0.1],
      [-0.46, 0.04],
    ],
    0.34,
    0.02
  );
  addMesh(body, shellGeo, matYellow, [0, 0.068, 0]);

  const flareGeo = new RoundedBoxGeometry(0.25, 0.11, 0.41, 2, 0.034);
  addMesh(body, flareGeo, matYellow, [0.295, 0.068, 0]);
  addMesh(body, flareGeo, matYellow, [-0.295, 0.068, 0]);

  addMesh(body, new RoundedBoxGeometry(0.42, 0.026, 0.22, 2, 0.01), matGraphite, [-0.08, 0.168, 0]);
  const railGeo = new RoundedBoxGeometry(0.3, 0.028, 0.026, 1, 0.008);
  for (const s of [-1, 1]) {
    addMesh(body, railGeo, matCarbon, [0, 0.02, s * 0.162]);
  }

  const headGeo = extrudeProfile(
    [
      [-0.08, -0.075],
      [0.085, -0.065],
      [0.105, 0.025],
      [0.055, 0.075],
      [-0.08, 0.075],
    ],
    0.29,
    0.018
  );
  addMesh(body, headGeo, matCarbon, [0.47, 0.025, 0]);
  addMesh(body, new RoundedBoxGeometry(0.025, 0.075, 0.22, 1, 0.008), matSensor, [0.562, 0.02, 0]);
  addMesh(body, new RoundedBoxGeometry(0.022, 0.024, 0.18, 1, 0.007), matVisor, [0.57, 0.038, 0]);
  addMesh(body, new RoundedBoxGeometry(0.08, 0.11, 0.26, 2, 0.024), matCarbon, [-0.46, 0.025, 0]);
  addMesh(body, new RoundedBoxGeometry(0.02, 0.022, 0.16, 1, 0.006), matRearLed, [-0.502, 0.04, 0]);

  addMesh(body, new THREE.CylinderGeometry(0.076, 0.086, 0.03, 20), matGraphite, [0.22, 0.182, 0]);
  addMesh(body, new THREE.CylinderGeometry(0.068, 0.068, 0.052, 20), matSensor, [0.22, 0.222, 0]);
  addMesh(body, new THREE.CylinderGeometry(0.07, 0.07, 0.018, 20), matAlloy, [0.22, 0.254, 0]);

  // Onboard FPV camera mount
  const cameraMount = new THREE.Object3D();
  cameraMount.position.set(0.58, 0.14, 0);
  body.add(cameraMount);

  // 2. Four articulated legs
  const hipOffsetY = -0.045;
  const L1 = 0.245;
  const L2 = 0.245;
  const footR = 0.032;

  const hipMotorGeo = new THREE.CylinderGeometry(0.072, 0.072, 0.086, 20);
  const hipCapGeo = new THREE.CylinderGeometry(0.05, 0.05, 0.016, 18);
  const upperLegGeo = new RoundedBoxGeometry(0.092, L1, 0.076, 2, 0.024);
  const upperArmorGeo = new RoundedBoxGeometry(0.098, L1 * 0.72, 0.054, 2, 0.02);
  const kneeAxleGeo = new THREE.CylinderGeometry(0.042, 0.042, 0.084, 18);
  const kneeCapGeo = new THREE.CylinderGeometry(0.028, 0.028, 0.016, 16);
  const lowerLegGeo = new THREE.CylinderGeometry(0.029, 0.021, L2, 14);
  const footPadGeo = new THREE.SphereGeometry(footR, 14, 12);
  const ankleCollarGeo = new THREE.CylinderGeometry(0.026, 0.03, 0.03, 12);

  const legs = [];
  for (const side of [-1, 1]) {
    for (const end of [-1, 1]) {
      const hip = new THREE.Group();
      hip.position.set(end * 0.315, hipOffsetY, side * 0.232);
      body.add(hip);

      addMesh(hip, hipMotorGeo, matGraphite, [0, 0, side * 0.008], [Math.PI / 2, 0, 0]);
      addMesh(hip, hipCapGeo, matAlloy, [0, 0, side * 0.054], [Math.PI / 2, 0, 0]);
      addMesh(hip, upperLegGeo, matGraphite, [0, -L1 * 0.5, side * 0.024]);
      addMesh(hip, upperArmorGeo, matYellow, [0, -L1 * 0.48, side * 0.046]);

      const knee = new THREE.Group();
      knee.position.set(0, -L1, side * 0.024);
      hip.add(knee);

      addMesh(knee, kneeAxleGeo, matGraphite, [0, 0, 0], [Math.PI / 2, 0, 0]);
      addMesh(knee, kneeCapGeo, matAlloy, [0, 0, side * 0.044], [Math.PI / 2, 0, 0]);
      addMesh(knee, lowerLegGeo, matCarbon, [0, -L2 * 0.5, 0]);
      addMesh(knee, ankleCollarGeo, matAlloy, [0, -L2 + 0.018, 0]);

      const foot = addMesh(knee, footPadGeo, matCarbon, [0, -L2, 0]);
      foot.scale.set(1.25, 0.95, 1.05);

      legs.push({ hip, knee, end, side, phase: side === end ? 0 : Math.PI });
    }
  }

  const tag = createStatusTag('dog_01');
  tag.sprite.position.set(0, 1.3, 0);
  root.add(tag.sprite);

  let smoothPhase = 0;

  const applyTelemetry = (t, dt = 0) => {
    applyPose(root, t.pose);
    const posture = t.extra?.posture || 'STAND';
    const speed = t.speed_mps || 0;
    const crouching = posture === 'CROUCH';
    const climbing = posture === 'CLIMB_STAIRS';
    const walking = posture === 'WALK' || climbing || speed > 0.05;
    const tilting = posture === 'TILT_15';

    // Advance gait phase smoothly at 60 Hz when walking/climbing
    if (walking && dt > 0) {
      const rate = climbing ? 7.5 : 5.5 + speed * 4.5;
      smoothPhase = (smoothPhase + dt * rate) % (Math.PI * 2);
    } else if (!walking) {
      smoothPhase = t.extra?.gait_phase || 0;
    }

    const baseBend = crouching ? 1.04 : 0.34;
    const standBodyY = Math.abs(hipOffsetY) + (L1 + L2) * Math.cos(baseBend) + footR;

    if (tilting) {
      body.position.y = standBodyY - 0.055;
    } else if (walking) {
      body.position.y = standBodyY + Math.abs(Math.sin(smoothPhase)) * 0.022;
    } else {
      body.position.y = standBodyY;
    }

    for (const leg of legs) {
      const s = walking ? Math.sin(smoothPhase + leg.phase) : 0;
      const swingLift = walking ? Math.max(0, Math.cos(smoothPhase + leg.phase)) : 0;

      let bend = baseBend;
      if (tilting) {
        bend = leg.end > 0 ? 0.56 : 0.24;
      } else if (walking) {
        bend = baseBend + swingLift * (climbing ? 0.32 : 0.2);
      }

      const strideAngle = walking ? s * (climbing ? 0.38 : 0.3) : 0;
      leg.hip.rotation.z = -leg.end * bend + strideAngle;
      leg.knee.rotation.z = leg.end * 2 * bend - swingLift * (climbing ? 0.22 : 0.12) * leg.end;
    }

    tag.sprite.position.y = body.position.y + 0.74;
    tag.update(t.terminal_id, t.task_state, t.battery_pct, '#d97706');
  };

  return { root, cameraMount, applyTelemetry };
}
