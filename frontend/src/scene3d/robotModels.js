import { TERMINALS } from '../terminals';
import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';

let chassisAsset;

function loadChassis() {
  const folder = import.meta.env.PROD ? 'assets' : 'models';
  chassisAsset ??= new GLTFLoader().loadAsync(`${import.meta.env.BASE_URL}${folder}/umr_chassis.glb`)
    .then(({ scene }) => {
      scene.traverse((object) => {
        if (object.isMesh) object.castShadow = object.receiveShadow = true;
      });
      return scene;
    })
    .catch(() => {
      chassisAsset = undefined;
      return null;
    });
  return chassisAsset;
}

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

// Shared radial contact shadow texture for grounded architectural-model feel.
// P2-3：地面阴影加深——贴图中心灰度不变，网格透明度改到 0.49，使中心有效不透明度
// 约 0.49×0.72 ≈ 0.35（原来 0.34×0.72 ≈ 0.24，报告里说的“约 0.2”）；
// 渐变中段 0.58→0.70，阴影边缘更柔和。
let sharedShadowTex = null;
function createContactShadow(rx, rz, opacity = 0.49) {
  if (!sharedShadowTex) {
    const c = document.createElement('canvas');
    c.width = c.height = 128;
    const ctx = c.getContext('2d');
    const g = ctx.createRadialGradient(64, 64, 14, 64, 64, 62);
    g.addColorStop(0, 'rgba(15, 23, 42, 0.72)');
    g.addColorStop(0.7, 'rgba(15, 23, 42, 0.28)');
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

// P2-2：终端脚下深色圆盘（直径 1.2 m，rgba(15,23,42,0.18) 贴地）+ 一圈终端颜色描边
// （RingGeometry 0.56→0.6 m，约 4 px 宽），让白车在白地上有边界。
// 圆盘放在接触阴影平面（y=0.016）之下，阴影的柔和边缘仍盖在圆盘上面。
// 残留（审阅第六节问题 2）：2D 下终端图标放大到 28 px + 深色描边 2 px——
// 圆盘半径 0.6→0.64 m、终端色环 0.60→0.64 m，外面再加一圈深灰蓝描边环
// （RingGeometry 0.64→0.75 m，环宽 0.11 m ≈ 2 px，#334155，全站已有色），
// 图标总直径 1.5 m，在 2D 初始缩放（房间占宽 80%，约 19.8 px/m）下约 30 px。
// 3D/OBSERVE 下圆盘只大 7%，描边环是细描边，不改 P2-2 的深色圆盘口径量级。
// 残留2：白环（#ffffff）在 2D 浅色地面上对比度低，改深灰蓝 #334155——
// 浅色地面上深色环清晰，3D/OBSERVE 下深色地面/阴影上仍可见（需截图核对）。
function createGroundDisc(colorHex) {
  const group = new THREE.Group();
  group.userData.exportExclude = true;
  const disc = new THREE.Mesh(
    new THREE.CircleGeometry(0.64, 48),
    new THREE.MeshBasicMaterial({ color: 0x0f172a, transparent: true, opacity: 0.18, depthWrite: false })
  );
  disc.rotation.x = -Math.PI / 2;
  disc.position.y = 0.012;
  const ring = new THREE.Mesh(
    new THREE.RingGeometry(0.6, 0.64, 48),
    new THREE.MeshBasicMaterial({ color: colorHex, transparent: true, opacity: 0.9, side: THREE.DoubleSide, depthWrite: false })
  );
  ring.rotation.x = -Math.PI / 2;
  ring.position.y = 0.013;
  const whiteEdge = new THREE.Mesh(
    new THREE.RingGeometry(0.64, 0.75, 48),
    new THREE.MeshBasicMaterial({ color: 0x334155, transparent: true, opacity: 0.9, side: THREE.DoubleSide, depthWrite: false })
  );
  whiteEdge.rotation.x = -Math.PI / 2;
  whiteEdge.position.y = 0.014;
  group.add(disc, ring, whiteEdge);
  return group;
}

// P2-3：终端正上方暖色点光（#fff7ed，强度取天花板灯 11 的一半 5.5），让车顶有高光。
// 高度 3.0 m，始终高于杆顶（最高 2.5 m + 面板半高 0.18 m）；不投射阴影，不新增灯光面板。
function createTopWarmLight() {
  const light = new THREE.PointLight(0xfff7ed, 5.5, 6, 2);
  light.position.set(0, 3.0, 0);
  light.userData.exportExclude = true;
  return light;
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
  sprite.scale.set(1.45, 0.34, 1);

  let lastKey = '';
  const update = (id, state, batteryPct, accentColor) => {
    const batteryLabel = batteryPct == null ? "—" : `${Math.round(batteryPct)}%`;
    const key = `${id}|${state}|${batteryLabel}`;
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

    // P2-5：浮标画布字体按内容分——名字、状态用界面字体（Segoe UI），
    // 电量是数字用 Consolas；电量绿统一成 #16a34a（不用亮绿 #4ade80）。
    ctx.fillStyle = state === 'ERROR' ? '#fca5a5' : '#93c5fd';
    ctx.font = 'bold 17px "Segoe UI", "Microsoft YaHei", sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(state, 156, 33);

    ctx.fillStyle = batteryPct == null ? '#94a3b8' : batteryPct < 25 ? '#f87171' : '#16a34a';
    ctx.font = 'bold 17px Consolas, monospace';
    ctx.textAlign = 'right';
    ctx.fillText(batteryLabel, 262, 33);

    tex.needsUpdate = true;
  };

  // P2-5：蓝色全站只留一个 #1d6ce0，初始描边色不用 #3b82f6。
  update(initialTitle, 'IDLE', 100, '#1d6ce0');
  return { sprite, update };
}

// Shared procedural texture for phased-array microstrip antenna front face
let sharedArrayTex = null;
function getPhasedArrayTexture() {
  if (sharedArrayTex) return sharedArrayTex;
  const c = document.createElement('canvas');
  c.width = c.height = 256;
  const ctx = c.getContext('2d');

  // Deep navy-teal substrate (solar/phased-array aesthetic)
  ctx.fillStyle = '#0d2b45';
  ctx.fillRect(0, 0, 256, 256);

  // Subtle metallic grid lines
  ctx.strokeStyle = 'rgba(56, 189, 248, 0.28)';
  ctx.lineWidth = 2;
  const cols = 8;
  const rows = 6;
  const cellW = 232 / cols;
  const cellH = 232 / rows;

  for (let r = 0; r < rows; r++) {
    for (let col = 0; col < cols; col++) {
      const x = 12 + col * cellW;
      const y = 12 + r * cellH;
      ctx.fillStyle = '#14426b';
      ctx.fillRect(x + 3, y + 3, cellW - 6, cellH - 6);
      ctx.strokeRect(x + 3, y + 3, cellW - 6, cellH - 6);
      // Inner microstrip patch element
      ctx.fillStyle = '#1d5d8f';
      ctx.fillRect(x + 7, y + 7, cellW - 14, cellH - 14);
    }
  }

  // Outer perimeter frame accent
  ctx.strokeStyle = '#67e8f9';
  ctx.lineWidth = 4;
  ctx.strokeRect(6, 6, 244, 244);

  // Center luminous alignment reticle
  ctx.strokeStyle = 'rgba(103, 232, 249, 0.9)';
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.arc(128, 128, 16, 0, Math.PI * 2);
  ctx.moveTo(104, 128);
  ctx.lineTo(152, 128);
  ctx.moveTo(128, 104);
  ctx.lineTo(128, 152);
  ctx.stroke();

  sharedArrayTex = new THREE.CanvasTexture(c);
  sharedArrayTex.colorSpace = THREE.SRGBColorSpace;
  sharedArrayTex.anisotropy = 4;
  sharedArrayTex.userData.sceneShared = true;
  return sharedArrayTex;
}

function shortestAngleDiffDeg(a, b) {
  return ((((b - a) % 360) + 540) % 360) - 180;
}

// Both views resolve the same terminal identity, chassis, payload and colour.
export function terminalModel(id, role = id === 'ugv_01' ? 'tx' : 'rx') {
  const { isUgv, color } = TERMINALS[id];
  const model = isUgv ? createUgvModel(id, color) : createDogModel();
  model.root.name = id;
  model.root.userData.device = id;
  if (model.beamAnchor) model.beamAnchor.parent.userData.device = 'ant_' + role;
  if (isUgv) model.root.getObjectByName('USRP_B210').userData.device = role;
  return model;
}

export function createB210() {
  const root = new THREE.Group();
  const matUsrpBlue = matStd(0x1d4e89, 0.38, 0.32);
  const matAlum = matStd(0xc4cfd9, 0.3, 0.68);
  const matStatusGreen = matStd(0x16a34a, 0.25, 0.1, { emissive: 0x22c55e, emissiveIntensity: 0.8 });
  addMesh(root, new RoundedBoxGeometry(0.18, 0.048, 0.15, 2, 0.008), matUsrpBlue, [0, 0, 0]).name = 'USRP_B210';
  addMesh(root, new THREE.CylinderGeometry(0.006, 0.006, 0.02, 8), matAlum, [0.095, 0.002, -0.035], [0, 0, Math.PI / 2], false);
  addMesh(root, new THREE.CylinderGeometry(0.006, 0.006, 0.02, 8), matAlum, [0.095, 0.002, 0.03], [0, 0, Math.PI / 2], false);
  addMesh(root, new THREE.SphereGeometry(0.007, 8, 8), matStatusGreen, [0.092, 0.016, 0], [0, 0, 0], false);
  return root;
}

export function createDogRadioMount() {
  const root = new THREE.Group();
  root.name = 'RobotPayloadSaddle';
  const aluminum = matStd(0xc4cfd9, .3, .68);
  const frame = matStd(0x2d3744, .5, .38);
  addMesh(root, new RoundedBoxGeometry(.23, .022, .23, 2, .008), frame, [0, .013, 0]);
  addMesh(root, new THREE.CylinderGeometry(.04, .048, .02, 16), aluminum, [0, .032, 0]);
  const screw = new THREE.CylinderGeometry(.008, .008, .006, 8);
  for (const x of [-.083, .083]) {
    for (const z of [-.082, .082]) addMesh(root, screw, aluminum, [x, .025, z], [0, 0, 0], false);
  }
  return root;
}

export function createArrayPanel() {
  // Rectangular Phased-Array Panel: Width=0.46m (along Z), Height=0.36m (along Y), Thickness=0.035m (along X)
  const pitchGroup = new THREE.Group();
  const matAlum = matStd(0xc4cfd9, 0.3, 0.68);
  const matAlumDark = matStd(0x7c8a99, 0.38, 0.58);
  const matDarkFrame = matStd(0x2d3744, 0.5, 0.38);
  const matAmberLed = matStd(0xfbbf24, 0.22, 0.1, { emissive: 0xf59e0b, emissiveIntensity: 0.85 });
  const matArrayFront = new THREE.MeshStandardMaterial({
    map: getPhasedArrayTexture(),
    roughness: 0.26,
    metalness: 0.38,
    emissive: 0x0c4a6e,
    emissiveIntensity: 0.28,
  });
  const panelW = 0.46;
  const panelH = 0.36;
  const panelT = 0.035;
  addMesh(pitchGroup, new RoundedBoxGeometry(panelT, panelH, panelW, 2, 0.008), matAlum, [0, 0, 0]).name = 'PhasedArrayPanel';
  const frontFace = new THREE.Mesh(new THREE.PlaneGeometry(panelW - 0.024, panelH - 0.024), matArrayFront);
  frontFace.rotation.y = Math.PI / 2;
  frontFace.position.set(panelT / 2 + 0.002, 0, 0);
  pitchGroup.add(frontFace);
  addMesh(pitchGroup, new THREE.SphereGeometry(0.012, 10, 10), matAmberLed, [panelT / 2 + 0.005, 0, 0], [0, 0, 0], false);

  // Back structural face (-X): light silver-gray aluminum plate + reinforcing ribs + RF feed box
  addMesh(pitchGroup, new THREE.BoxGeometry(0.006, panelH - 0.024, panelW - 0.024), matAlum, [-panelT / 2 - 0.002, 0, 0]);
  addMesh(pitchGroup, new THREE.BoxGeometry(0.014, 0.022, panelW - 0.03), matAlumDark, [-panelT / 2 - 0.008, 0.09, 0]);
  addMesh(pitchGroup, new THREE.BoxGeometry(0.014, 0.022, panelW - 0.03), matAlumDark, [-panelT / 2 - 0.008, -0.09, 0]);
  addMesh(pitchGroup, new THREE.BoxGeometry(0.014, panelH - 0.03, 0.022), matAlumDark, [-panelT / 2 - 0.008, 0, 0.11]);
  addMesh(pitchGroup, new THREE.BoxGeometry(0.014, panelH - 0.03, 0.022), matAlumDark, [-panelT / 2 - 0.008, 0, -0.11]);
  addMesh(pitchGroup, new RoundedBoxGeometry(0.028, 0.11, 0.13, 2, 0.006), matDarkFrame, [-panelT / 2 - 0.016, 0, 0]);

  // Exact beam anchor at the center of the front radiating face
  const beamAnchor = new THREE.Object3D();
  beamAnchor.userData.exportExclude = true;
  beamAnchor.position.copy(frontFace.position);
  pitchGroup.add(beamAnchor);

  let marker;
  const setState = (state, phase) => {
    if (!Number.isInteger(state)) {
      if (marker) marker.visible = false;
      return;
    }
    if (!marker) {
      marker = new THREE.Group();
      marker.name = 'SimulatedActiveArrayElement';
      marker.userData.exportExclude = true;
      const geometry = new THREE.RingGeometry(0.013, 0.021, 20).rotateY(Math.PI / 2);
      const material = new THREE.MeshBasicMaterial({ side: THREE.DoubleSide, depthWrite: false });
      for (const x of [panelT / 2 + .004, -panelT / 2 - .038]) {
        const face = new THREE.Mesh(geometry, material);
        face.position.x = x;
        marker.add(face);
      }
      pitchGroup.add(marker);
    }
    const slot = ((state - 1) % 48 + 48) % 48;
    marker.position.set(0, 0.127 - Math.floor(slot / 8) * 0.051, -0.174 + (slot % 8) * 0.05);
    marker.children[0].material.color.setHex(phase === '稳定' ? 0x15e0b2 : 0xffb52b);
    marker.visible = true;
  };
  return { root: pitchGroup, beamAnchor, setState };
}

export function createUgvModel(terminalId, accentColor) {
  const root = new THREE.Group();
  root.name = terminalId;
  const accent = matStd(accentColor, 0.35, 0.25);
  root.rotation.order = 'YZX';

  // Soft ground contact shadow matching 1:1 AgileX UMR footprint (0.82 x 0.70m)
  // P2-3：接触阴影不透明度 0.34→0.49（中心有效约 0.35）。
  const shadow = createContactShadow(0.7, 0.54, 0.66); // 精修：接触阴影加重，车辆贴地感
  shadow.userData.exportExclude = true;
  root.add(shadow);

  // P2-2：脚下深色圆盘（ugv 蓝描边）+ P2-3：正上方暖色点光。
  root.add(createGroundDisc(accentColor));
  root.add(createTopWarmLight());

  const fallback = new THREE.Group();
  fallback.name = 'ProceduralChassis';
  root.add(fallback);
  const chassisReady = loadChassis().then((asset) => {
    if (!asset) return false;
    root.add(asset.clone());
    fallback.visible = false;
    return true;
  });

  // AgileX UMR industrial palette: crisp white shell, charcoal bumpers/skirt, matte aluminum rack, amber LEDs
  const matWhite = matStd(0xf2f5f8, 0.32, 0.14);
  const matCharcoal = matStd(0x1e252e, 0.62, 0.24);
  const matDarkFrame = matStd(0x2d3744, 0.5, 0.38);
  const matAlum = matStd(0xc4cfd9, 0.3, 0.68);
  const matAlumDark = matStd(0x7c8a99, 0.38, 0.58);
  const matCarbon = matStd(0x222933, 0.46, 0.32);
  const matRubber = matStd(0x151a20, 0.9, 0.05);
  const matAmberLed = matStd(0xfbbf24, 0.22, 0.1, { emissive: 0xf59e0b, emissiveIntensity: 0.85 });
  const matSensorDark = matStd(0x0b121a, 0.16, 0.48);
  // 残留：USRP 状态灯材质色统一成电量绿 #16a34a（原亮绿 0x4ade80），
  // 只改材质色，发光色/发光强度/其他参数不变。
  const matStatusGreen = matStd(0x16a34a, 0.25, 0.1, { emissive: 0x22c55e, emissiveIntensity: 0.8 });


  // =========================================================================
  // 1. 1:1 AgileX UMR Chassis (STEP B-rep: 0.822m x 0.520m x 0.466m, clearance=0.11m)
  // =========================================================================
  // Lower charcoal belly & protective skirt (y: 0.110 -> 0.200)
  addMesh(fallback, new RoundedBoxGeometry(0.68, 0.09, 0.36, 2, 0.014), matCharcoal, [0, 0.155, 0]);
  for (const side of [-1, 1]) {
    addMesh(fallback, new THREE.BoxGeometry(0.24, 0.022, 0.008), accent, [0.04, 0.305, side * 0.236]);
  }
  // Main crisp white body shell (y: 0.193 -> 0.431, L=0.792, W=0.468)
  const umrHullGeo = extrudeProfile(
    [
      [-0.382, -0.105],
      [0.362, -0.105],
      [0.382, -0.04],
      [0.372, 0.105],
      [-0.372, 0.105],
      [-0.382, 0.04],
    ],
    0.468,
    0.014
  );
  addMesh(fallback, umrHullGeo, matWhite, [0, 0.312, 0]);

  // Factory standard mounting top plate (STEP: 594 x 300 mm, top y=0.4315 m) & 466 mm rear interface cap
  addMesh(fallback, new THREE.BoxGeometry(0.594, 0.012, 0.3), matAlumDark, [0, 0.4255, 0]);
  addMesh(fallback, new RoundedBoxGeometry(0.05, 0.0345, 0.07, 1, 0.004), matCharcoal, [-0.24, 0.44875, 0]);

  // Front & rear charcoal wrap bumpers (total length = 0.822 m)
  addMesh(fallback, new RoundedBoxGeometry(0.052, 0.1, 0.508, 2, 0.014), matCharcoal, [0.385, 0.215, 0]);
  addMesh(fallback, new RoundedBoxGeometry(0.052, 0.1, 0.508, 2, 0.014), matCharcoal, [-0.385, 0.215, 0]);
  // Side charcoal rocker skirts (total width = 0.520 m)
  for (const s of [-1, 1]) {
    addMesh(fallback, new RoundedBoxGeometry(0.36, 0.068, 0.024, 2, 0.008), matCharcoal, [0, 0.205, s * 0.248]);
    // Amber LED strips front & rear
    addMesh(fallback, new RoundedBoxGeometry(0.016, 0.024, 0.13, 1, 0.005), matAmberLed, [0.4, 0.355, s * 0.145]);
    addMesh(fallback, new RoundedBoxGeometry(0.016, 0.024, 0.12, 1, 0.005), matAmberLed, [-0.4, 0.355, s * 0.145]);
  }

  // Front LiDAR puck + 4 corner surround sensors (STEP: +-306 mm, +-191 mm)
  addMesh(fallback, new RoundedBoxGeometry(0.034, 0.062, 0.15, 2, 0.008), matCharcoal, [0.366, 0.305, 0]);
  addMesh(fallback, new THREE.CylinderGeometry(0.034, 0.036, 0.06, 18), matSensorDark, [0.372, 0.35, 0]);
  addMesh(fallback, new THREE.CylinderGeometry(0.035, 0.035, 0.012, 18), matAlum, [0.372, 0.386, 0]);
  const cornerSensorGeo = new THREE.CylinderGeometry(0.024, 0.026, 0.042, 14);
  for (const sx of [-0.306, 0.306]) {
    for (const sz of [-0.191, 0.191]) {
      addMesh(fallback, cornerSensorGeo, matSensorDark, [sx, 0.402, sz]);
    }
  }

  // =========================================================================
  // 2. 4WD4S Independent Steering Wheels (STEP: D=0.20m -> R=0.10m, W=0.071m, minY=0)
  // =========================================================================
  const wheelRadius = 0.1;
  const wheelWidth = 0.071;
  const tireGeo = new THREE.CylinderGeometry(wheelRadius, wheelRadius, wheelWidth - 0.009, 48);
  const rimGeo = new THREE.CylinderGeometry(0.062, 0.062, wheelWidth + 0.004, 20);
  const hubGeo = new THREE.CylinderGeometry(0.028, 0.028, wheelWidth + 0.01, 16);
  const spokeGeo = new THREE.BoxGeometry(0.105, 0.014, 0.01);
  const treadGeo = new RoundedBoxGeometry(0.012, wheelWidth, 0.014, 1, 0.003);
  const knuckleGeo = new THREE.CylinderGeometry(0.022, 0.022, 0.075, 14);
  const archGeo = new RoundedBoxGeometry(0.22, 0.02, 0.088, 2, 0.006);

  const wheelUnits = [];
  for (const side of [-1, 1]) {
    for (const end of [-1, 1]) {
      const wx = end * 0.243;
      const wz = side * 0.1935;

      // Upper wheel arch flare on body (stays within W=0.520m)
      addMesh(fallback, archGeo, matCharcoal, [wx, 0.242, side * 0.206]);

      // Steering pivot group (rotates around Y for 4WS)
      const steerGroup = new THREE.Group();
      steerGroup.name = 'WheelPivot_' + (end > 0 ? 'Front' : 'Rear') + (side < 0 ? 'Left' : 'Right');
      steerGroup.position.set(wx, wheelRadius, wz);
      root.add(steerGroup);

      // Steering knuckle vertical post
      addMesh(steerGroup, knuckleGeo, matAlumDark, [0, 0.078, -side * 0.036]);

      // Rolling spin group (rotates around Z with linear velocity)
      const spinGroup = new THREE.Group();
      spinGroup.name = 'WheelRoll';
      steerGroup.add(spinGroup);

      // Keep a bottom vertex at grade as the tread and hub roll around the symmetric carcass.
      addMesh(steerGroup, tireGeo, matRubber, [0, 0, 0], [Math.PI / 2, 0, 0]);
      addMesh(spinGroup, rimGeo, matAlum, [0, 0, 0], [Math.PI / 2, 0, 0]);
      addMesh(spinGroup, hubGeo, matCharcoal, [0, 0, 0], [Math.PI / 2, 0, 0]);
      for (let s = 0; s < 3; s++) {
        addMesh(spinGroup, spokeGeo, matCharcoal, [0, 0, side * (wheelWidth * 0.5 + 0.003)], [0, 0, (s * Math.PI) / 3], false);
      }
      for (let i = 0; i < 12; i++) {
        const ang = (i * Math.PI) / 6;
        const lug = new THREE.Mesh(treadGeo, matRubber);
        lug.position.set(Math.cos(ang) * (wheelRadius - 0.0063), Math.sin(ang) * (wheelRadius - 0.0063), 0);
        lug.rotation.set(Math.PI / 2, 0, ang, 'ZXY');
        lug.castShadow = true;
        spinGroup.add(lug);
      }

      wheelUnits.push({ steerGroup, spinGroup, end, side });
    }
  }

  // =========================================================================
  // 3. Custom Expanded Aluminum Extrusion Top Deck (0.70m x 0.70m, mounted on M6 270mm rows)
  // =========================================================================
  const deck = new THREE.Group();
  deck.name = 'ExpansionDeck';
  root.add(deck);
  // 4 vertical aluminum riser posts from factory top plate (y=0.4315) to deck underside (y=0.524)
  const riserGeo = new THREE.BoxGeometry(0.036, 0.0925, 0.036);
  for (const rx of [-0.25, 0.25]) {
    for (const rz of [-0.135, 0.135]) {
      addMesh(deck, riserGeo, matAlumDark, [rx, 0.47775, rz]);
    }
  }
  // Support crossbars under the 0.70m x 0.70m deck
  for (const rx of [-0.25, 0.25]) {
    addMesh(deck, new THREE.BoxGeometry(0.032, 0.026, 0.66), matAlumDark, [rx, 0.512, 0]);
  }
  // Main aluminum extrusion deck plate (0.70m x 0.70m, y: 0.524 -> 0.548)
  addMesh(deck, new RoundedBoxGeometry(0.7, 0.024, 0.7, 2, 0.006), matAlum, [0, 0.536, 0]).name = 'DeckPlate_700mm';
  // Perimeter extrusion rail trim
  const railXGeo = new THREE.BoxGeometry(0.704, 0.03, 0.022);
  const railZGeo = new THREE.BoxGeometry(0.022, 0.03, 0.704);
  for (const s of [-1, 1]) {
    addMesh(deck, railXGeo, matAlumDark, [0, 0.538, s * 0.342]);
    addMesh(deck, railZGeo, matAlumDark, [s * 0.342, 0.538, 0]);
  }

  // Deck payloads: low-profile rear/side layout leaving front & center completely unobstructed
  // Industrial PC (rear-left, low finned aluminum heatsink top, max y <= 0.605m)
  addMesh(root, new RoundedBoxGeometry(0.19, 0.052, 0.16, 2, 0.008), matDarkFrame, [-0.21, 0.574, -0.2]).name = 'IndustrialPC';
  for (let i = -2; i <= 2; i++) {
    addMesh(root, new THREE.BoxGeometry(0.17, 0.008, 0.012), matAlum, [-0.21, 0.604, -0.2 + i * 0.026], [0, 0, 0], false);
  }
  // USRP RF Box (rear-right, blue chassis + dual SMA ports + green LED, max y <= 0.602m)
  const radio = createB210();
  radio.position.set(-0.21, 0.572, 0.2);
  root.add(radio);
  // Low-profile Battery Pack (rear center, max y <= 0.608m)
  addMesh(root, new RoundedBoxGeometry(0.14, 0.058, 0.22, 2, 0.012), matCharcoal, [-0.25, 0.577, 0]).name = 'BatteryPack';
  addMesh(root, new RoundedBoxGeometry(0.014, 0.014, 0.1, 1, 0.004), matStatusGreen, [-0.322, 0.585, 0], [0, 0, 0], false);

  // =========================================================================
  // 4. Clean 4-Level Mechanical Hierarchy (Zero Front Obstruction):
  //    Level 1: Multi-stage Carbon Telescopic Mast (strictly below turntable)
  //    Level 2: Circular Azimuth Turntable (360° Yaw rotary base w/ degree ring)
  //    Level 3: U-Shaped Dual-Axis Pitch Yoke (fixed on turntable)
  //    Level 4: Rectangular Phased-Array Panel (0.46 x 0.36 x 0.035m) + Beam Cone
  // =========================================================================
  const mastX = -0.04;
  const turntableOffsetBelowCenter = 0.255; // Panel center sits 0.255m above turntable base

  // Level 1: Base flange & fixed outer carbon barrel (y: 0.548 -> 0.625)
  addMesh(root, new THREE.CylinderGeometry(0.095, 0.105, 0.022, 24), matAlumDark, [mastX, 0.559, 0]);
  addMesh(root, new THREE.CylinderGeometry(0.056, 0.06, 0.078, 20), matCarbon, [mastX, 0.604, 0]).name = 'MastStage1';
  addMesh(root, new THREE.CylinderGeometry(0.064, 0.064, 0.02, 20), matAlumDark, [mastX, 0.64, 0]);

  // Nested telescoping sections (strictly terminate beneath turntable base)
  const stage2Tube = addMesh(root, new THREE.CylinderGeometry(0.045, 0.047, 1.0, 18), matCarbon, [mastX, 0.62, 0]);
  const stage2Collar = addMesh(root, new THREE.CylinderGeometry(0.053, 0.053, 0.022, 18), matAlumDark, [mastX, 0.64, 0]);
  const stage3Tube = addMesh(root, new THREE.CylinderGeometry(0.035, 0.037, 1.0, 18), matDarkFrame, [mastX, 0.62, 0]);
  const stage3Collar = addMesh(root, new THREE.CylinderGeometry(0.043, 0.043, 0.02, 18), matAlum, [mastX, 0.64, 0]);
  const stage4Rod = addMesh(root, new THREE.CylinderGeometry(0.027, 0.027, 1.0, 16), matAlum, [mastX, 0.62, 0]);

  stage2Tube.name = 'MastStage2';
  stage3Tube.name = 'MastStage3';
  stage4Rod.name = 'MastStage4';
  for (const part of [stage2Tube, stage2Collar, stage3Tube, stage3Collar]) {
    part.userData.exportWhenHidden = true;
  }

  // Level 2: Circular Azimuth Turntable (rotates 360° around Y with gimbal_yaw)
  const yawTurntable = new THREE.Group();
  yawTurntable.name = 'AzimuthTurntable';
  yawTurntable.position.set(mastX, 0.88 - turntableOffsetBelowCenter, 0);
  root.add(yawTurntable);

  // Turntable circular motor housing + silver degree ring + 4 cardinal tick pins
  addMesh(yawTurntable, new THREE.CylinderGeometry(0.096, 0.104, 0.048, 28), matCharcoal, [0, 0.024, 0]);
  addMesh(yawTurntable, new THREE.CylinderGeometry(0.106, 0.106, 0.014, 28), matAlum, [0, 0.052, 0]);
  const tickPinGeo = new THREE.BoxGeometry(0.024, 0.014, 0.012);
  for (let i = 0; i < 4; i++) {
    const a = (i * Math.PI) / 2;
    addMesh(yawTurntable, tickPinGeo, i === 0 ? matAmberLed : matCharcoal, [Math.cos(a) * 0.096, 0.06, Math.sin(a) * 0.096], [0, -a, 0], false);
  }

  // Level 3: U-Shaped Dual-Axis Pitch Yoke (fixed on top of azimuth turntable)
  addMesh(yawTurntable, new RoundedBoxGeometry(0.088, 0.034, 0.54, 2, 0.01), matCharcoal, [0, 0.076, 0]);
  const yokeArmGeo = new RoundedBoxGeometry(0.076, 0.215, 0.032, 2, 0.01);
  const pitchMotorGeo = new THREE.CylinderGeometry(0.036, 0.036, 0.046, 18);
  const pitchAxleCapGeo = new THREE.CylinderGeometry(0.022, 0.022, 0.054, 16);
  for (const s of [-1, 1]) {
    addMesh(yawTurntable, yokeArmGeo, matCharcoal, [0, 0.17, s * 0.258]);
    addMesh(yawTurntable, pitchMotorGeo, matDarkFrame, [0, turntableOffsetBelowCenter, s * 0.272], [Math.PI / 2, 0, 0]);
    addMesh(yawTurntable, pitchAxleCapGeo, matAlum, [0, turntableOffsetBelowCenter, s * 0.275], [Math.PI / 2, 0, 0]);
  }

  // Level 4: Pitch Group (sits at y = turntableOffsetBelowCenter -> world y == lift_height)
  const pitchGroup = new THREE.Group();
  pitchGroup.name = 'PitchYoke';
  pitchGroup.position.set(0, turntableOffsetBelowCenter, 0);
  yawTurntable.add(pitchGroup);

  const panel = createArrayPanel();
  pitchGroup.add(panel.root);
  const { beamAnchor } = panel;

  // Directional RF Beam Cone + Center Boresight Axis (for Scan -> Align -> Lock feedback)
  const beamConeLen = 1.85;
  const beamConeMat = new THREE.MeshBasicMaterial({
    color: 0xf59e0b,
    transparent: true,
    opacity: 0.22,
    side: THREE.DoubleSide,
    depthWrite: false,
  });
  const beamCone = new THREE.Mesh(new THREE.ConeGeometry(0.46, beamConeLen, 24, 1, true), beamConeMat);
  beamCone.rotation.z = Math.PI / 2;
  beamCone.position.set(beamConeLen / 2, 0, 0);
  beamAnchor.add(beamCone);

  const boresightMat = new THREE.LineBasicMaterial({
    color: 0xf59e0b,
    transparent: true,
    opacity: 0.85,
  });
  const boresightGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0, 0, 0),
    new THREE.Vector3(beamConeLen + 0.6, 0, 0),
  ]);
  const boresightLine = new THREE.Line(boresightGeo, boresightMat);
  beamAnchor.add(boresightLine);
  beamCone.visible = false;
  boresightLine.visible = false;

  const tag = createStatusTag(terminalId);
  root.add(tag.sprite);

  let wheelSpin = 0;
  let prevYawDeg = null;
  let smoothSteerFront = 0;
  let smoothSteerRear = 0;
  let smoothPanelPitch = 0.0;
  const tmpPanelWorld = new THREE.Vector3();

  const applyTelemetry = (t, dt = 0, trackTargetWorld = null, nowMs = 0) => {
    applyPose(root, t.pose);

    // Ensure turntable base always clears the top deck cleanly (min panel center 0.88m visually when at 0.80m)
    const rawLift = THREE.MathUtils.clamp(t.extra?.lift_height ?? 0.8, 0.8, 2.5);
    const panelCenterY = Math.max(0.89, rawLift);
    const turntableY = panelCenterY - turntableOffsetBelowCenter;
    const ext = Math.max(0.0, turntableY - 0.635);

    // 4-stage nested telescopic carbon mast (strictly below turntableY)
    const s2Top = 0.635 + ext * 0.34;
    const s2Len = Math.max(0.04, s2Top - 0.57);
    stage2Tube.scale.y = s2Len;
    stage2Tube.position.y = 0.57 + s2Len / 2;
    stage2Collar.position.y = s2Top;
    stage2Tube.visible = ext > 0.02;
    stage2Collar.visible = ext > 0.02;

    const s3Top = 0.635 + ext * 0.68;
    const s3Base = Math.max(0.58, s2Top - 0.08);
    const s3Len = Math.max(0.04, s3Top - s3Base);
    stage3Tube.scale.y = s3Len;
    stage3Tube.position.y = s3Base + s3Len / 2;
    stage3Collar.position.y = s3Top;
    stage3Tube.visible = ext > 0.04;
    stage3Collar.visible = ext > 0.04;

    const s4Top = turntableY;
    const s4Base = Math.max(0.59, s3Top - 0.08);
    const s4Len = Math.max(0.03, s4Top - s4Base);
    stage4Rod.scale.y = s4Len;
    stage4Rod.position.y = s4Base + s4Len / 2;

    // Level 2 & 4: Turntable Yaw + Panel Pitch (prefer backend rate-limited gimbal_pitch, fallback to 3D target)
    yawTurntable.position.y = turntableY;
    yawTurntable.rotation.y = -THREE.MathUtils.degToRad(t.extra?.gimbal_yaw ?? 0);

    if (typeof t.extra?.gimbal_pitch === 'number') {
      const targetPitchRad = THREE.MathUtils.degToRad(THREE.MathUtils.clamp(t.extra.gimbal_pitch, -35, 60));
      const pAlpha = dt > 0 ? 1 - Math.exp(-dt * 14) : 1;
      smoothPanelPitch += (targetPitchRad - smoothPanelPitch) * pAlpha;
    } else if (trackTargetWorld) {
      root.updateMatrixWorld(true);
      pitchGroup.getWorldPosition(tmpPanelWorld);
      const dx = trackTargetWorld.x - tmpPanelWorld.x;
      const dy = trackTargetWorld.y - tmpPanelWorld.y;
      const dz = trackTargetWorld.z - tmpPanelWorld.z;
      const horiz = Math.max(0.35, Math.hypot(dx, dz));
      const targetPitchRad = THREE.MathUtils.clamp(Math.atan2(dy, horiz), -0.6, 0.95);
      const pAlpha = dt > 0 ? 1 - Math.exp(-dt * 9) : 1;
      smoothPanelPitch += (targetPitchRad - smoothPanelPitch) * pAlpha;
    } else {
      const pAlpha = dt > 0 ? 1 - Math.exp(-dt * 9) : 1;
      smoothPanelPitch += (0 - smoothPanelPitch) * pAlpha;
    }
    pitchGroup.rotation.z = smoothPanelPitch;

    // Scan -> Align -> Lock visual beam feedback
    const alignState = t.extra?.pair_alignment_active
      ? 'IDLE'
      : (t.extra?.align_state || (trackTargetWorld ? 'LOCKED' : 'IDLE'));
    if (alignState === 'ALIGNING') {
      const pulse = 0.5 + 0.5 * Math.sin(nowMs * 0.012);
      beamCone.visible = true;
      boresightLine.visible = true;
      beamConeMat.color.setHex(0xf59e0b);
      beamConeMat.opacity = 0.14 + pulse * 0.18;
      boresightMat.color.setHex(0xf59e0b);
      boresightMat.opacity = 0.65 + pulse * 0.35;
    } else if (alignState === 'LOCKED') {
      beamCone.visible = true;
      boresightLine.visible = true;
      beamConeMat.color.setHex(0x10b981);
      beamConeMat.opacity = 0.24;
      boresightMat.color.setHex(0x06b6d4);
      boresightMat.opacity = 0.92;
    } else {
      beamCone.visible = false;
      boresightLine.visible = false;
    }

    // 4WD4S Wheel Rolling & Independent Steering Animation
    const speed = t.speed_mps || 0;
    const curYaw = t.pose.yaw || 0;
    let yawRateRad = 0;
    if (dt > 0.001 && prevYawDeg !== null) {
      const dyaw = shortestAngleDiffDeg(prevYawDeg, curYaw);
      yawRateRad = THREE.MathUtils.degToRad(dyaw) / dt;
    }
    prevYawDeg = curYaw;

    const steerAlpha = dt > 0 ? 1 - Math.exp(-dt * 10) : 1;
    if (Math.abs(yawRateRad) > 0.12 && Math.abs(speed) < 0.22) {
      const toe = Math.atan2(0.1935, 0.243);
      for (const u of wheelUnits) {
        const target = -u.end * u.side * toe;
        u.steerGroup.rotation.y += (target - u.steerGroup.rotation.y) * steerAlpha;
      }
    } else {
      const turnSteer = Math.abs(speed) > 0.05 ? THREE.MathUtils.clamp(yawRateRad * 0.42, -0.45, 0.45) : 0;
      smoothSteerFront += (turnSteer - smoothSteerFront) * steerAlpha;
      smoothSteerRear += (-turnSteer - smoothSteerRear) * steerAlpha;
      for (const u of wheelUnits) {
        const target = u.end > 0 ? smoothSteerFront : smoothSteerRear;
        u.steerGroup.rotation.y += (target - u.steerGroup.rotation.y) * steerAlpha;
      }
    }

    if (dt > 0 && Math.abs(speed) > 0.008) {
      wheelSpin -= (speed * dt) / wheelRadius;
      for (const u of wheelUnits) {
        u.spinGroup.rotation.z = wheelSpin;
      }
    }

    tag.sprite.position.set(0, panelCenterY + 0.56, 0);
    tag.update(t.terminal_id, t.task_state, t.battery_pct, accentColor);
  };

  return { root, beamAnchor, applyTelemetry, chassisReady, setArrayState: panel.setState };
}

export function createDogModel() {
  const root = new THREE.Group();
  root.rotation.order = 'YZX';

  // Soft ground contact shadow ring
  // P2-3：接触阴影不透明度 0.32→0.49（中心有效约 0.35）。
  root.add(createContactShadow(0.62, 0.42, 0.49));

  // P2-2：脚下深色圆盘（狗橙色描边 #ea580c，复用 :root --dog）+ P2-3：正上方暖色点光。
  root.add(createGroundDisc('#ea580c'));
  root.add(createTopWarmLight());

  const body = new THREE.Group();
  root.add(body);
  const payloadMount = new THREE.Object3D();
  payloadMount.position.set(-.11, .17, 0);
  body.add(payloadMount);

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

    const bodyY = tilting ? standBodyY - 0.055
      : walking ? standBodyY + Math.abs(Math.sin(smoothPhase)) * 0.022 : standBodyY;
    const blend = t.extra?.series_pose && dt > 0 ? 1 - Math.exp(-dt * 14) : 1;
    body.position.y = THREE.MathUtils.lerp(body.position.y, bodyY, blend);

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
      leg.hip.rotation.z = THREE.MathUtils.lerp(leg.hip.rotation.z, -leg.end * bend + strideAngle, blend);
      leg.knee.rotation.z = THREE.MathUtils.lerp(leg.knee.rotation.z,
        leg.end * 2 * bend - swingLift * (climbing ? 0.22 : 0.12) * leg.end, blend);
    }

    tag.sprite.position.y = body.position.y + 0.74;
    tag.update(t.terminal_id, t.task_state, t.battery_pct, '#d97706');
  };

  return { root, applyTelemetry, payloadMount };
}
