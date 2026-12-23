import * as THREE from 'three';
import { applyBoxFinish } from './sceneMaterials';
import { addCorridorDetails, isCorridorDetail } from './corridorArchitecture';
import { addSceneDetails, createSampleRack } from './sceneDetails';
import { createArrayPanel, createB210, createDogRadioMount } from './robotModels';
import { BENCH_WOOD, BENCH_FRAME, drawWorkbench } from './fixtureAssets';

const TERRAIN_COLORS_2D = {
  FLAT_ROAD: 0xe6e8e3,
  RAMP: 0x7ea5dc,
  STAIRS: 0xe6a23c,
  GRASS_GRAVEL: 0x80b97a,
  NARROW_PASS: 0xb799d4,
  CHARGING_ZONE: 0x62cb92,
  OBSTACLE: 0x94a3b8,
};

// Bright architectural sandbox palette (high contrast, clean for projection/screenshots)
const SURFACE_COLORS_3D = {
  FLAT_ROAD: 0xd8dde3, // 精修：地面冷灰，与暖色墙体拉开对比
  RAMP: 0x8da9c4,
  STAIRS: 0xd6b07c,
  GRASS_GRAVEL: 0x8db37e,
  NARROW_PASS: 0xb7a6c4,
  CHARGING_ZONE: 0x76c99d,
  OBSTACLE: 0x9aa4ae,
};

// Elevation bias by terrain priority to guarantee zero coplanar Z-fighting
const ZONE_Y_BIAS = {
  GRASS_GRAVEL: -0.014,
  FLAT_ROAD: 0.0,
  NARROW_PASS: 0.005,
  RAMP: 0.008,
  STAIRS: 0.008,
  CHARGING_ZONE: 0.012,
};

function mapColor(mesh, color) {
  mesh.userData.surfaceMaterial = mesh.material;
  mesh.userData.planMaterial = new THREE.MeshBasicMaterial({
    color, toneMapped: false, transparent: mesh.material.transparent, opacity: mesh.material.opacity,
  });
}

function resizeHeight(mesh, height, base) {
  const scale = height / mesh.geometry.parameters.height;
  mesh.scale.y = scale;
  mesh.position.y = base + height / 2;
  const meters = mesh.userData.tileMeters;
  if (!meters) return;
  // Only the four vertical faces change height. Keep their texture at the same physical scale.
  const uv = mesh.geometry.attributes.uv;
  for (const face of [0, 1, 4, 5]) {
    const first = face * 4;
    uv.setY(first, height / meters);
    uv.setY(first + 1, height / meters);
  }
  uv.needsUpdate = true;
}

function makeLabelSprite(text, bgColor = 'rgba(24, 38, 56, 0.86)', textColor = '#ffffff') {
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 64;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = bgColor;
  ctx.beginPath();
  ctx.roundRect(6, 8, 244, 48, 12);
  ctx.fill();
  ctx.fillStyle = textColor;
  ctx.font = 'bold 24px "Segoe UI", "Microsoft YaHei", sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, 128, 33);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  const mat = new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false });
  const sprite = new THREE.Sprite(mat);
  sprite.scale.set(2.4, 0.6, 1);
  return sprite;
}

function addBoxWithEdges(parent, w, h, d, color, opacity = 1.0, edgeColor = 0x7b8a99) {
  const geo = new THREE.BoxGeometry(w, h, d);
  const mat = new THREE.MeshStandardMaterial({
    color,
    roughness: 0.7,
    metalness: 0.06,
    transparent: opacity < 1.0,
    opacity,
  });
  const mesh = new THREE.Mesh(geo, mat);
  mesh.castShadow = opacity > 0.85;
  mesh.receiveShadow = true;

  const edges = new THREE.EdgesGeometry(geo);
  const line = new THREE.LineSegments(
    edges,
    new THREE.LineBasicMaterial({ color: edgeColor, transparent: true, opacity: opacity * 0.38 })
  );
  line.userData.planEdge = true;
  mesh.add(line);
  parent.add(mesh);
  return mesh;
}

function addGlassAssembly(parent, { x, y, z, w, d, height, cutHeight }, textures) {
  const alongX = w > d;
  const trim = Math.min(0.085, Math.max(w, d) / 5, cutHeight / 4);
  const glass = addBoxWithEdges(parent, w, height, d, 0x99c7da, 0.62, 0x297b9e);
  glass.name = 'GlassDoor';
  glass.material.dispose();
  glass.material = new THREE.MeshPhysicalMaterial({
    color: 0xa9d0de, metalness: 0.06, roughness: 0.2, clearcoat: 0.65,
    clearcoatRoughness: 0.2, transparent: true, opacity: 0.43, depthWrite: false,
  });
  glass.position.set(x, z + height / 2, y);
  glass.receiveShadow = false;
  applyBoxFinish(glass, textures.glass);
  mapColor(glass, 0x91c4dc);
  const jambs = [-1, 1].map((side) => {
    const offset = side * ((alongX ? w : d) - trim) / 2;
    const jamb = addBoxWithEdges(parent, alongX ? trim : w + 0.03, height, alongX ? d + 0.03 : trim, 0x60717c);
    jamb.position.set(x + (alongX ? offset : 0), z + height / 2, y + (alongX ? 0 : offset));
    jamb.material.metalness = 0.64;
    applyBoxFinish(jamb, textures.metal);
    jamb.userData.detail = true;
    return jamb;
  });
  const lintel = addBoxWithEdges(parent, w + 0.02, trim, d + 0.02, 0x61727c);
  lintel.position.set(x, z + height - trim / 2, y);
  lintel.material.metalness = 0.64;
  lintel.userData.detail = true;
  applyBoxFinish(lintel, textures.metal);
  return { glass, jambs, lintel, alongX, trim };
}

function addWallSurface(parent, w, height, d, finish) {
  const wall = addBoxWithEdges(parent, w, height, d, 0xe8e1d7, 1, 0x8897a3);
  applyBoxFinish(wall, finish);
  return wall;
}

export function createMaterialSamples(root, textures) {
  const length = 2.4, height = 2.6;
  const glass = new THREE.Group();
  glass.name = 'GlassTestPartition';
  // Use the same glazing and silver jambs as the existing scene glass doors.
  const glazing = addGlassAssembly(glass, { x: 0, y: 0, z: .07, w: .045, d: length,
    height: height - .07, cutHeight: height }, textures);
  glazing.glass.scale.x = .35;
  for (const z of [-1.04, 1.04]) {
    const foot = addBoxWithEdges(glass, .49, .065, .17, 0x515c61);
    foot.position.set(0, .033, z);
    applyBoxFinish(foot, textures.metal);
  }
  const brace = addBoxWithEdges(glass, .067, .063, length, 0x61727c);
  brace.position.y = .082;
  applyBoxFinish(brace, textures.metal);

  const concrete = new THREE.Group();
  concrete.name = 'ConcreteTestWall';
  const wall = addWallSurface(concrete, .15, height - .13, length, textures.concrete);
  wall.position.y = (height + .13) / 2;
  wall.material.color.setHex(0xc4c2b9);
  const plinth = addBoxWithEdges(concrete, .37, .13, length + .12, 0x515c61);
  plinth.position.y = .065;
  applyBoxFinish(plinth, textures.metal);

  const rack = createSampleRack(length, .44, height);
  rack.rotation.y = Math.PI / 2;
  for (const mesh of [glass, concrete, rack]) {
    mesh.position.set(7.5, 0, 5);
    mesh.visible = false;
    root.add(mesh);
  }
  const samples = [null, glass, concrete, rack];
  return {
    select(material) {
      for (const mesh of [glass, concrete, rack]) mesh.visible = mesh === samples[material];
    },
  };
}

export function waypointRingGeometry(scale = 1) {
  return new THREE.RingGeometry(.24 * scale, .4 * scale, 24);
}

function buildSlopedRamp(zone, parent, finish) {
  const { x, y, w, h, z_start = 0, z_end = 0, slope_axis } = zone;
  const color = SURFACE_COLORS_3D.RAMP;
  const cx = x + w / 2;
  const cy = y + h / 2;
  const dz = z_end - z_start;
  const avgZ = (z_start + z_end) / 2;
  const alongX = slope_axis === 'x' || slope_axis === '-x';

  let mesh;
  if (alongX) {
    const len = Math.hypot(w, dz);
    const angle = Math.atan2(dz, w) * (slope_axis === 'x' ? 1 : -1);
    mesh = addBoxWithEdges(parent, len, 0.16, h, color, 1, 0x5c7691);
    mesh.position.set(cx, avgZ - 0.072, cy);
    mesh.rotation.z = angle;
  } else {
    const len = Math.hypot(h, dz);
    const angle = Math.atan2(dz, h) * (slope_axis === 'y' ? -1 : 1);
    mesh = addBoxWithEdges(parent, w, 0.16, len, color, 1, 0x5c7691);
    mesh.position.set(cx, avgZ - 0.072, cy);
    mesh.rotation.x = angle;
  }

  applyBoxFinish(mesh, finish);
  mapColor(mesh, TERRAIN_COLORS_2D.RAMP);
  const { width, depth } = mesh.geometry.parameters;
  for (const side of [-1, 1]) {
    const strip = addBoxWithEdges(
      mesh, alongX ? width : 0.055, 0.01, alongX ? 0.055 : depth, 0xf8fafc, 1, 0xcbd5e1
    );
    strip.userData.detail = true;
    strip.position.set(
      alongX ? 0 : side * (width / 2 - 0.16), 0.085, alongX ? side * (depth / 2 - 0.16) : 0
    );
  }
}

function buildStairs(zone, parent, finish) {
  const { x, y, w, h, z_start = 0, z_end = 0, slope_axis, steps = 10 } = zone;
  const count = Math.max(2, steps);
  const dz = (z_end - z_start) / count;
  const stepColor = SURFACE_COLORS_3D.STAIRS;
  const alongX = slope_axis === 'x' || slope_axis === '-x';
  const sign = slope_axis.startsWith('-') ? -1 : 1;

  for (let i = 0; i < count; i++) {
    const zTop = z_start + dz * (i + 1);
    const stepThick = Math.max(0.16, Math.abs(dz) + 0.06);
    const width = alongX ? w / count : w;
    const depth = alongX ? h : h / count;
    const offset = sign * (i + 0.5 - count / 2);
    const mesh = addBoxWithEdges(parent, width, stepThick, depth, stepColor, 1, 0x9b7a52);
    mesh.position.set(
      x + w / 2 + (alongX ? offset * width : 0),
      zTop - stepThick / 2,
      y + h / 2 + (alongX ? 0 : offset * depth)
    );
    applyBoxFinish(mesh, finish);
    mapColor(mesh, TERRAIN_COLORS_2D.STAIRS);
    const lip = addBoxWithEdges(
      mesh, alongX ? 0.055 : width - 0.04, 0.012, alongX ? depth - 0.04 : 0.055, 0xf5c563, 1, 0xc89535
    );
    lip.userData.detail = true;
    const downhill = -sign * Math.sign(dz);
    lip.position.set(
      alongX ? downhill * (width / 2 - 0.032) : 0,
      stepThick / 2 + 0.006,
      alongX ? 0 : downhill * (depth / 2 - 0.032)
    );
  }
}

function addCeilingFixtures(zone, floor, floorHeight) {
  const group = new THREE.Group();
  group.userData.overheadRoof = true;
  const lightsGroup = new THREE.Group();
  lightsGroup.userData.detail = true;
  floor.add(group, lightsGroup);
  const top = (zone.z_start ?? 0) + floorHeight - 0.16;
  const ceiling = new THREE.Mesh(
    new THREE.PlaneGeometry(zone.w + 0.22, zone.h + 0.36),
    new THREE.MeshStandardMaterial({ color: 0xcec9bd, roughness: 0.86 })
  );
  ceiling.rotation.x = Math.PI / 2;
  ceiling.position.set(zone.x + zone.w / 2, top, zone.y + zone.h / 2);
  group.add(ceiling);

  const count = Math.ceil(zone.w / 6.5);
  const housing = new THREE.InstancedMesh(new THREE.BoxGeometry(1.24, 0.085, 0.32),
    new THREE.MeshStandardMaterial({ color: 0x56616a, metalness: 0.35 }), count);
  const panels = new THREE.InstancedMesh(new THREE.BoxGeometry(1.14, 0.025, 0.24),
    new THREE.MeshStandardMaterial({ color: 0xfff5dd, emissive: 0xffedc4, emissiveIntensity: 1.6 }), count);
  const matrix = new THREE.Matrix4();
  for (let i = 0; i < count; i++) {
    const x = zone.x + zone.w * (i + 0.5) / count;
    const y = zone.y + zone.h / 2;
    housing.setMatrixAt(i, matrix.makeTranslation(x, top - 0.04, y));
    panels.setMatrixAt(i, matrix.makeTranslation(x, top - 0.09, y));
    const light = new THREE.PointLight(0xffefd3, 11, 8);
    light.position.set(x, top - 0.19, y);
    lightsGroup.add(light);
  }
  group.add(housing, panels);
  return {
    group,
    kind: 'ceiling',
    floorIdx: zone.floor_idx ?? 0,
    floorY: zone.z_start ?? 0,
    ceilingY: top,
    rects: [{ minX: zone.x, maxX: zone.x + zone.w, minZ: zone.y, maxZ: zone.y + zone.h }],
    hideOnOverview: true,
  };
}

export function disposeGroup(group) {
  while (group.children.length > 0) {
    const child = group.children[0];
    group.remove(child);
    child.traverse((obj) => {
      if (obj.isInstancedMesh) obj.dispose();
      if (obj.geometry) obj.geometry.dispose();
      if (obj.material) {
        const mats = new Set([
          obj.material,
          obj.userData.surfaceMaterial,
          obj.userData.planMaterial,
          obj.userData.ghostMaterial,
        ].flat());
        for (const m of mats) {
          if (!m) continue;
          if (m.map && !m.map.userData.sceneShared) m.map.dispose();
          m.dispose();
        }
      }
    });
  }
}

function pointInRects(x, z, rects, pad = 0) {
  for (let i = 0; i < rects.length; i++) {
    const r = rects[i];
    if (x >= r.minX - pad && x <= r.maxX + pad && z >= r.minZ - pad && z <= r.maxZ + pad) {
      return true;
    }
  }
  return false;
}

function segmentCrossesRects(a, b, rects, planeY, pad = 0.25) {
  const dyA = a.y - planeY;
  const dyB = b.y - planeY;
  if (Math.abs(dyA) > 0.08 && Math.abs(dyB) > 0.08 && dyA * dyB > 0) {
    return false;
  }
  const denom = b.y - a.y;
  const t = Math.abs(denom) > 1e-5 ? Math.max(0, Math.min(1, (planeY - a.y) / denom)) : 0.5;
  const ix = a.x + (b.x - a.x) * t;
  const iz = a.z + (b.z - a.z) * t;
  return pointInRects(ix, iz, rects, pad);
}

function surveyBox(group, x, y, z, w, d, h, color) {
  const part = addBoxWithEdges(group, w, h, d, color);
  part.position.set(x, z + h / 2, y);
  return part;
}

// The station and the experiment layer use the same B210 and panel antenna.
export function createSurveyRadio({ text, role, stand = true, lab = true, labelSize = 1.42 }) {
  const root = new THREE.Group();
  const mast = new THREE.Group();
  const payload = new THREE.Group();
  root.add(mast, payload);
  if (stand) surveyBox(root, 0, 0, 0, .46, .42, .09, 0x263d50);
  surveyBox(mast, 0, 0, 0, stand ? .065 : .042, stand ? .065 : .042, 1, 0xa6b6bf);
  const saddle = stand ? null : createDogRadioMount();
  if (saddle) root.add(saddle);
  const tilt = new THREE.Group();
  payload.add(tilt);
  const surveyPanel = lab ? null : surveyBox(payload, 0, 0, -.22, .09, .38, .44, 0x117b83);
  const instrumentTray = new THREE.Group();
  payload.add(instrumentTray);
  let panel = null;
  let radio = null;
  let detailed = lab;
  function addInstruments() {
    if (panel) return;
    panel = createArrayPanel();
    tilt.add(panel.root);
    surveyBox(instrumentTray, 0, 0, -.28, .44, .39, .035, 0x344d5d);
    surveyBox(instrumentTray, 0, 0, -.23, .085, .085, .19, 0x687684);
    radio = createB210();
    radio.position.set(-.11, -.22, .09);
    instrumentTray.add(radio);
  }
  function setExperimentMode(enabled) {
    detailed = lab || enabled;
    if (detailed) addInstruments();
    tilt.visible = instrumentTray.visible = detailed;
    if (surveyPanel) surveyPanel.visible = !detailed;
  }
  const label = makeLabelSprite(text, 'rgba(8,91,102,.93)');
  label.scale.set(labelSize, labelSize / 4, 1);
  root.add(label);
  function setRole(next) {
    if (panel) panel.root.userData.device = next ? 'ant_' + next : undefined;
    if (radio) radio.userData.device = next;
  }
  function setPose(height, azimuth = 0, pitch = 0, mountHeight = 0) {
    mast.position.y = stand ? .09 : mountHeight;
    if (saddle) {
      saddle.position.y = mountHeight;
      height = Math.max(height, mountHeight + .29);
    }
    mast.scale.y = Math.max(.02, height - mast.position.y - (detailed ? .28 : 0));
    payload.position.y = height;
    payload.rotation.y = -azimuth;
    tilt.rotation.z = pitch;
    label.position.y = height + .52;
  }
  setExperimentMode(false);
  setRole(role);
  setPose(1.2);
  return {
    root, setPose, setRole, label, setExperimentMode,
    get beamAnchor() { return panel?.beamAnchor; },
    setArrayState(state, phase) { panel?.setState(state, phase); },
  };
}

function addSurveyEquipment(scene, floor) {
  const spec = scene.survey;
  if (!spec) return [];
  const lab = scene.scene_id === 'fluid_lab';
  const range = scene.scene_id === 'open_range';
  const box = surveyBox;
  function label(group, text, x, y, z, size) {
    const tag = makeLabelSprite(text, 'rgba(8,91,102,.93)');
    tag.scale.set(size, size / 4, 1);
    tag.position.set(x, z, y);
    group.add(tag);
  }
  const stations = [];
  for (const p of scene.waypoints.filter(w => spec.stations.includes(w.point_id))) {
    const g = floor(p.floor_idx ?? 0);
    const { x, y, z = 0 } = p;
    const station = createSurveyRadio({
      text: lab ? p.point_id + ' · B210' : '基站 ' + p.point_id,
      lab,
      labelSize: range ? 5 : 1.42,
    });
    station.root.position.set(x, z, y);
    g.add(station.root);
    stations.push(Object.assign(station, { point: [x, y, z] }));
  }
  const g = floor(0);
  for (const p of spec.samples || []) {
    box(g,p.x,p.y,p.z+.02,.26,.26,.015,0x087f85);
    label(g,p.point_id,p.x,p.y,p.z+.38,1);
  }
  if (range) {
    for (const y of [25,75,125]) {
      box(g,150,y,.008,290,6,.012,0x657888);
      for (const edge of [-2.85,2.85]) box(g,150,y+edge,.021,290,.12,.012,0xf7f8ec);
      for (let x=10; x<295; x+=10) box(g,x,y,.023,4,.14,.012,0xf9d384);
    }
    for (const p of scene.waypoints) {
      box(g,p.x,p.y,.04,.18,5,.018,0x72f2cc);
      if (p.point_id !== 'TX') label(g,p.point_id,p.x,p.y+4,1,4.2);
    }
  }
  if (lab) {
    box(g,7.5,5,.01,8.5,.14,.012,0x128c91);
    for (let x=4;x<12;x++) box(g,x,5,.026,.035,.35,.012,0x213f50);
    drawWorkbench((finish, x, y, z, w, h, d) => {
      const palette = finish === 'wood' ? BENCH_WOOD : BENCH_FRAME;
      const part = addBoxWithEdges(g, w, h, d, palette.color);
      part.position.set(x, y, z);
      part.material.roughness = palette.roughness;
    }, 7.5, 0, 9, 2.2, .75, .8);
    const monitor = box(g, 7.5, 9.16, 1.02, .91, .075, .54, 0x102c44);
    const display = box(g, 7.5, 9.115, 1.055, .81, .012, .46, 0x29999a);
    const bracket = box(g, 7.5, 9.16, .8, .20, .17, .22, 0x38454a);
    for (const part of [monitor, bracket]) part.material.metalness = .38;
    display.material.emissive.setHex(0x0c4250);
    box(g, 7.5, 8.83, .8, .53, .16, .03, 0x38454a);
    for (let row = 0; row < 3; row++) box(g, 7.5, 8.78 + row * .043, .83, .46, .024, .006, 0xb6bfc5);
    label(g,'控制台',7.5,9,1.8,1.5);
    box(g,13.2,8.5,.015,2.9,2.4,.012,0x7b908f);
    label(g,'屏蔽测试区',13.2,8.5,1.4,2);
  }
  return stations;
}

export function buildSceneGroup(sceneJson, textures) {
  const profiles = [];
  const roofVolumes = [];
  const isCampus = sceneJson.scene_id === 'campus_mixed';
  const isCorridor = sceneJson.scene_id === 'corridor_lab' && Boolean(sceneJson.architecture);
  const isStairwell = sceneJson.scene_id === 'stairwell_2f';
  const standardFloorH = isStairwell ? 3.6 : 3.0;
  const lightZoneIds = new Set(['main_corridor', 'f1_corridor', 'f2_corridor']);
  const root = new THREE.Group();
  root.name = 'SceneRoot';

  const floorGroups = {};
  const getFloorGroup = (idx) => {
    const key = idx ?? 0;
    if (!floorGroups[key]) {
      const g = new THREE.Group();
      g.userData.floorIdx = key;
      floorGroups[key] = g;
      root.add(g);
    }
    return floorGroups[key];
  };

  // Subtle architectural base grid (softened so it doesn't compete with floor tiles)
  // 残留（审阅第六节问题 3）：网格背景线加深到 #e2e8f0；不透明度 0.72→1.0，
  // 让渲染出的线色就是 #e2e8f0（原来 0.72 透明度下与浅底混合后比 #e2e8f0 更淡）。
  const maxDim = Math.max(sceneJson.width, sceneJson.height);
  const grid = new THREE.GridHelper(maxDim + 10, Math.ceil((maxDim + 10) / 2), 0xb8c5d1, 0xe2e8f0);
  grid.position.set(sceneJson.width / 2, -0.06, sceneJson.height / 2);
  grid.material.transparent = true;
  grid.material.opacity = 1.0;
  grid.userData.planEdge = true;
  root.add(grid);

  // Zones with explicit elevation layering to eliminate all Z-fighting
  for (const [index, zone] of (sceneJson.zones || []).entries()) {
    if (zone.render === false) continue;
    const fIdx = zone.floor_idx ?? 0;
    const fg = getFloorGroup(fIdx);
    const { x, y, w, h, z_start = 0, z_end = 0, slope_axis, steps = 0 } = zone;

    if (zone.terrain === 'STAIRS' && steps > 0 && slope_axis) {
      buildStairs(zone, fg, textures.concrete);
      continue;
    }
    if (slope_axis && Math.abs(z_end - z_start) > 0.05) {
      buildSlopedRamp(zone, fg, textures.concrete);
      continue;
    }

    const slabH = 0.16;
    const outdoor = isCampus || zone.id?.startsWith('outdoor_');
    const color = isCorridor && zone.terrain === 'OBSTACLE' ? 0xb9b5ac : zone.terrain === 'FLAT_ROAD'
      ? (outdoor ? 0xb9bec0 : 0xc6c7c4)
      : SURFACE_COLORS_3D[zone.terrain] ?? 0xc6c7c4;
    const yBias = (ZONE_Y_BIAS[zone.terrain] ?? 0) + index * 0.0006;
    const mesh = addBoxWithEdges(fg, w, slabH, h, color, 1, 0xa8b4bf);
    mesh.name = zone.id ?? zone.terrain;
    mesh.position.set(x + w / 2, z_start - slabH / 2 + yBias, y + h / 2);
    mesh.castShadow = false;
    const finish = zone.terrain === 'GRASS_GRAVEL' ? textures.grass
      : outdoor || zone.terrain === 'STAIRS' ? textures.concrete : textures.terrazzo;
    applyBoxFinish(mesh, finish, isCorridor ? zone : undefined);
    mesh.material.polygonOffset = true;
    mesh.material.polygonOffsetFactor = -1;
    mesh.material.polygonOffsetUnits = -(index + 1);
    mapColor(mesh, TERRAIN_COLORS_2D[zone.terrain] ?? 0xe6e8e3);
    if (fIdx > 0) {
      const ghostMat = mesh.material.clone();
      ghostMat.transparent = true;
      ghostMat.opacity = 0.22;
      ghostMat.depthWrite = false;
      mesh.userData.ghostMaterial = ghostMat;
      roofVolumes.push({
        mesh,
        kind: 'upper_slab',
        floorIdx: fIdx,
        floorY: 0,
        ceilingY: z_start,
        rects: [{ minX: x, maxX: x + w, minZ: y, maxZ: y + h }],
        hideOnOverview: true,
        hidden: false,
        clearTimer: 0,
      });
    }
    if (!isCorridor && lightZoneIds.has(zone.id)) {
      roofVolumes.push({ ...addCeilingFixtures(zone, fg, standardFloorH), hidden: false, clearTimer: 0 });
    }
  }

  for (const st of sceneJson.structures || []) {
    if (isCorridor && isCorridorDetail(st.type)) continue;
    const fIdx = st.floor_idx ?? 0;
    const fg = getFloorGroup(fIdx);
    const { x, y, w, h, z = 0, height_z = standardFloorH, type } = st;
    const cx = x + w / 2;
    const cy = y + h / 2;

    // Calibrate real architectural wall/pillar/door heights per scene
    let realH = height_z;
    if (type === 'wall' || type === 'pillar') {
      if (isStairwell) {
        realH = height_z >= 5.0 ? 7.2 : height_z >= 2.0 ? 3.6 : height_z;
      } else if (height_z >= 2.5 && height_z <= 3.8) {
        realH = 3.0;
      }
    } else if (type === 'glass_door') {
      realH = Math.min(2.45, standardFloorH - 0.5);
    }

    const cutHeight = Math.min(realH, type === 'building' ? 2.2 : 1.2);
    if (sceneJson.scene_id === 'occlusion_compare' && st.label?.startsWith('短遮挡箱')) {
      fg.add(buildObstacleMesh({ x: cx, y: cy, z, w, h, floor_idx: fIdx }, { height: realH, showLabel: false }));
      continue;
    }
    if (type === 'wall') {
      if (isCorridor && z >= 1.2) {
        const lintel = addBoxWithEdges(fg, w, realH, h, 0xe8e1d7);
        lintel.position.set(cx, z + realH / 2, cy);
        lintel.userData.fullHeight = true;
        applyBoxFinish(lintel, textures.paint);
        continue;
      }
      const baseH = Math.min(isCorridor ? 0.12 : 0.13, cutHeight * 0.15);
      const capH = Math.min(0.045, cutHeight * 0.12);
      const wall = addWallSurface(fg, w, realH, h, textures.paint);
      wall.userData.observeOccluder = true;
      const base = addBoxWithEdges(fg, w + 0.014, baseH, h + 0.014, 0x515c61);
      const cap = addBoxWithEdges(fg, w, capH, h, 0x74828d);
      wall.position.set(cx, z + realH / 2, cy);
      base.position.set(cx, z + baseH / 2, cy);
      cap.position.set(cx, z + cutHeight - capH / 2, cy);
      applyBoxFinish(base, textures.metal);
      mapColor(wall, 0xe7dfcf);
      cap.userData.detail = base.userData.detail = true;
      profiles.push((plan, cut) => {
        cap.visible = cut;
        const height = cut ? cutHeight - capH : realH;
        resizeHeight(wall, height - (plan ? 0 : baseH), z + (plan ? 0 : baseH));
      });
    } else if (type === 'glass_door') {
      const { glass, jambs, lintel, alongX, trim } = addGlassAssembly(
        fg, { x: cx, y: cy, z, w, d: h, height: realH, cutHeight }, textures);
      profiles.push((plan, cut) => {
        const height = cut ? cutHeight : realH;
        resizeHeight(glass, height, z);
        glass.scale[alongX ? 'z' : 'x'] = plan ? 1 : 0.24;
        for (const jamb of jambs) resizeHeight(jamb, height, z);
        lintel.position.y = z + height - trim / 2;
      });
    } else if (type === 'pillar' || type === 'building') {
      const building = type === 'building';
      const body = addBoxWithEdges(fg, w, realH, h, building ? 0xd5d9db : 0xd3d9d9);
      body.userData.observeOccluder = true;
      body.position.set(cx, z + realH / 2, cy);
      applyBoxFinish(body, building ? textures.concrete : textures.paint);
      mapColor(body, building ? 0xe4ebf3 : 0xd8dee6);
      const trimWidth = building ? 0.14 : 0.05;
      const trim = addBoxWithEdges(fg, w + trimWidth, 0.12, h + trimWidth, 0x667783);
      trim.userData.detail = true;
      trim.position.set(cx, z + 0.06, cy);
      applyBoxFinish(trim, textures.metal);
      profiles.push((plan, cut) => {
        const height = cut ? cutHeight : realH;
        resizeHeight(body, height, z);
        if (building) trim.position.y = z + height + 0.06;
      });
    } else if (type === 'curb' || type === 'railing') {
      const railing = type === 'railing';
      const height = railing ? Math.min(realH, 0.85) : realH;
      const mesh = addBoxWithEdges(fg, w, height, h, railing ? 0x64748b : 0xa8b3be, railing ? 0.45 : 1);
      mesh.position.set(cx, z + height / 2, cy);
      applyBoxFinish(mesh, railing ? textures.metal : textures.concrete);
    } else if (type === 'charging_pile') {
      // 1:1 AgileX UMR Charging Dock (STEP: 0.405 x 0.310 x 0.378 m body + 0.033 m contacts, 2.0 x 1.5 m clear pad)
      const pileL = 0.405;
      const pileW = 0.31;
      const pileH = 0.378;
      if (!isCorridor) {
        const pad = addBoxWithEdges(fg, 2.0, 0.012, 1.5, 0xdbe5de, 0.85, 0x64748b);
        pad.position.set(cx + 0.55, z + 0.006, cy);
        pad.castShadow = false;
      }

      const body = addBoxWithEdges(fg, pileL, pileH, pileW, 0x1e293b, 1.0, 0x0f172a);
      body.position.set(cx, z + pileH / 2, cy);
      body.name = 'ChargingDock';
      const frontPanel = addBoxWithEdges(fg, 0.024, pileH * 0.62, pileW * 0.72, 0x16a34a, 1.0, 0x15803d);
      frontPanel.position.set(cx + pileL / 2 + 0.008, z + pileH * 0.52, cy);
      for (const cz of [-0.065, 0.065]) {
        const probe = addBoxWithEdges(fg, 0.045, 0.036, 0.032, 0xcbd5e1, 1.0, 0x475569);
        probe.position.set(cx + pileL / 2 + 0.022, z + 0.175, cy + cz);
      }
      // 残留：充电桩信标灯材质色统一成电量绿 #16a34a（原亮绿 0x4ade80），
      // 只改材质色，发光色/发光强度/其他参数不变。
      const beacon = new THREE.Mesh(
        new THREE.BoxGeometry(pileL * 0.42, 0.026, pileW * 0.42),
        new THREE.MeshStandardMaterial({ color: 0x16a34a, emissive: 0x22c55e, emissiveIntensity: 0.75 })
      );
      beacon.position.set(cx, z + pileH + 0.014, cy);
      fg.add(beacon);
    }
  }

  if (isCorridor) {
    for (const rv of addCorridorDetails(sceneJson, getFloorGroup(0), addBoxWithEdges)) {
      roofVolumes.push({ ...rv, hidden: false, clearTimer: 0 });
    }
  } else {
    for (const rv of addSceneDetails(sceneJson, getFloorGroup)) {
      roofVolumes.push({ ...rv, hidden: false, clearTimer: 0 });
    }
  }

  const surveyStations = addSurveyEquipment(sceneJson, getFloorGroup);
  // Preset waypoints markers
  for (const wp of sceneJson.waypoints || []) {
    const fIdx = wp.floor_idx ?? 0;
    const fg = getFloorGroup(fIdx);
    const isDogOnly = ['STAIRS', 'GRASS_GRAVEL', 'NARROW_PASS'].includes(wp.terrain);
    const ringColor = isDogOnly ? 0xd97706 : 0x1d6ce0;

    const ring = new THREE.Mesh(
      waypointRingGeometry(),
      new THREE.MeshBasicMaterial({ color: ringColor, side: THREE.DoubleSide })
    );
    ring.rotation.x = -Math.PI / 2;
    ring.position.set(wp.x, (wp.z || 0) + 0.035, wp.y);
    ring.userData.mapOverlay = true;
    fg.add(ring);

    if (sceneJson.scene_id === 'open_range') continue;
    const lbl = makeLabelSprite(wp.point_id, isDogOnly ? 'rgba(180,83,9,0.88)' : 'rgba(29,108,224,0.85)');
    // 返工：航点标签和终端状态浮标是同一个毛病——固定世界尺寸 Sprite，
    // OBSERVE 相机离得近（约 3.5 m）时 1.45 m 宽的药丸约 300 px，横在画面中央挡天线和杆。
    // 3D/2D 下缩小到 0.7×0.18 m（只显示名字，验收文件建议值），OBSERVE 下在 setView 里直接隐藏，只留地面圆环。
    lbl.scale.set(0.7, 0.18, 1);
    lbl.position.set(wp.x, (wp.z || 0) + 0.58, wp.y);
    lbl.userData.mapOverlay = true;
    lbl.userData.waypointLabel = true;
    fg.add(lbl);
  }

  const planEdges = [];
  const details = [];
  const fullHeightObjs = [];
  const planOnlyObjs = [];
  const corridorMapSprites = [];
  const waypointLabels = [];
  const planMaterialMeshes = [];
  root.traverse((obj) => {
    if (obj.userData.planEdge) planEdges.push(obj);
    if (obj.userData.detail) details.push(obj);
    if (obj.userData.fullHeight) fullHeightObjs.push(obj);
    if (obj.userData.planOnly) planOnlyObjs.push(obj);
    if (isCorridor && obj.isSprite && obj.userData.mapOverlay) corridorMapSprites.push(obj);
    if (obj.isSprite && obj.userData.waypointLabel) waypointLabels.push(obj);
    if (obj.userData.planMaterial) planMaterialMeshes.push(obj);
  });

  function setView(mode, cutaway) {
    const plan = mode === '2D';
    const cut = !plan && Boolean(cutaway);
    for (const obj of planEdges) obj.visible = plan;
    for (const obj of details) obj.visible = !plan;
    for (const obj of fullHeightObjs) obj.visible = !plan && !cut;
    for (const obj of planOnlyObjs) obj.visible = plan;
    // 返工：OBSERVE 下隐藏航点标签（只留地面圆环），3D/2D 下保留缩小后的标签。
    // 残留（审阅第六节问题 2）：2D 下也隐藏 3D 药丸标签，改由 DOM 空心圆 + 数字
    // （SceneViewport.jsx 的 .waypoint-marker，位置与航点一致），只在 3D 下保留药丸。
    for (const obj of waypointLabels) obj.visible = mode === '3D';
    for (const obj of corridorMapSprites) obj.material.depthTest = !plan && !cut;
    for (const obj of planMaterialMeshes) {
      obj.material = plan ? obj.userData.planMaterial : obj.userData.surfaceMaterial;
    }
    for (const rv of roofVolumes) {
      if (rv.kind === 'ceiling' && rv.group) {
        rv.group.visible = !plan && !cut;
      } else if (rv.kind === 'upper_slab' && rv.mesh) {
        rv.mesh.material = plan
          ? rv.mesh.userData.planMaterial
          : cut
          ? rv.mesh.userData.ghostMaterial
          : rv.mesh.userData.surfaceMaterial;
      }
    }
    for (const profile of profiles) profile(plan, cut);
  }

  function updateRoofVisibility({ mode, cutaway, activeFloor, cameraPos, targetPos, focusTopPos = null, dt = 0.016 }) {
    const plan = mode === '2D';
    const cut = !plan && Boolean(cutaway);
    for (let i = 0; i < roofVolumes.length; i++) {
      const rv = roofVolumes[i];
      if (rv.kind === 'ceiling' && rv.group) {
        let shouldHide;
        if (plan || cut) {
          shouldHide = true;
          rv.hidden = true;
          rv.clearTimer = 0;
        } else if (mode === '3D') {
          const insideXZ = pointInRects(cameraPos.x, cameraPos.z, rv.rects, 0.8);
          const crosses = targetPos ? segmentCrossesRects(cameraPos, targetPos, rv.rects, rv.ceilingY, 0.25) : false;
          shouldHide =
            (rv.hideOnOverview && cameraPos.y > rv.ceilingY - 0.35) ||
            (insideXZ && cameraPos.y > rv.ceilingY - 0.45) ||
            crosses;
          rv.hidden = shouldHide;
          rv.clearTimer = 0;
        } else {
          const insideXZ = pointInRects(cameraPos.x, cameraPos.z, rv.rects, 0.8);
          const crossesCenter = targetPos ? segmentCrossesRects(cameraPos, targetPos, rv.rects, rv.ceilingY, 0.25) : false;
          const crossesTop = focusTopPos ? segmentCrossesRects(cameraPos, focusTopPos, rv.rects, rv.ceilingY, 0.25) : false;
          const blockedNow = (insideXZ && cameraPos.y >= rv.ceilingY - 0.32) || crossesCenter || crossesTop;
          if (blockedNow) {
            rv.hidden = true;
            rv.clearTimer = 0;
          } else if (rv.hidden) {
            rv.clearTimer += dt;
            if (rv.clearTimer >= 0.25) {
              rv.hidden = false;
              rv.clearTimer = 0;
            }
          }
          shouldHide = rv.hidden;
        }
        if (rv.group.visible === shouldHide) {
          rv.group.visible = !shouldHide;
        }
      } else if (rv.kind === 'upper_slab' && rv.mesh) {
        if (plan) {
          if (rv.mesh.material !== rv.mesh.userData.planMaterial) {
            rv.mesh.material = rv.mesh.userData.planMaterial;
          }
        } else if (cut) {
          if (rv.mesh.material !== rv.mesh.userData.ghostMaterial) {
            rv.mesh.material = rv.mesh.userData.ghostMaterial;
          }
        } else if (mode === '3D') {
          const crosses = targetPos ? segmentCrossesRects(cameraPos, targetPos, rv.rects, rv.ceilingY, 0.25) : false;
          const shouldGhost =
            activeFloor === 'ALL' &&
            cameraPos.y > rv.ceilingY - 0.2 &&
            ((targetPos && targetPos.y < rv.ceilingY - 0.5) || crosses);
          const nextMat = shouldGhost ? rv.mesh.userData.ghostMaterial : rv.mesh.userData.surfaceMaterial;
          if (rv.mesh.material !== nextMat) rv.mesh.material = nextMat;
        } else {
          const belowSlab = Boolean(targetPos && targetPos.y < rv.ceilingY - 0.4);
          const crosses =
            belowSlab &&
            ((targetPos && segmentCrossesRects(cameraPos, targetPos, rv.rects, rv.ceilingY, 0.25)) ||
              (focusTopPos && segmentCrossesRects(cameraPos, focusTopPos, rv.rects, rv.ceilingY, 0.25)));
          const blockedNow = belowSlab && (cameraPos.y > rv.ceilingY - 0.35 || crosses);
          if (blockedNow) {
            rv.hidden = true;
            rv.clearTimer = 0;
          } else if (rv.hidden) {
            rv.clearTimer += dt;
            if (rv.clearTimer >= 0.25) {
              rv.hidden = false;
              rv.clearTimer = 0;
            }
          }
          const nextMat = rv.hidden ? rv.mesh.userData.ghostMaterial : rv.mesh.userData.surfaceMaterial;
          if (rv.mesh.material !== nextMat) rv.mesh.material = nextMat;
        }
      }
    }
  }

  return { root, floorGroups, roofVolumes, surveyStations, setView, updateRoofVisibility };
}

export function buildObstacleMesh(obs, { height = 1.05, showLabel = true } = {}) {
  const group = new THREE.Group();
  group.userData.floorIdx = obs.floor_idx;
  const body = addBoxWithEdges(group, obs.w, height, obs.h, 0xf59e0b, 0.96, 0x1e293b);
  body.position.set(obs.x, (obs.z || 0) + height / 2, obs.y);
  body.userData.observeOccluder = !showLabel;

  const stripe = new THREE.Mesh(
    new THREE.BoxGeometry(obs.w * 0.85, 0.08, obs.h * 0.28),
    new THREE.MeshStandardMaterial({ color: 0xdc2626, roughness: 0.4 })
  );
  stripe.position.set(obs.x, (obs.z || 0) + height + 0.04, obs.y);
  group.add(stripe);

  if (!showLabel) return group;
  const lbl = makeLabelSprite('临时障碍', 'rgba(220,38,38,0.92)');
  lbl.scale.set(0.92, 0.22, 1);
  // 精修：箱体标签西移下沉，与射线交点标签（上方偏南）错开，不压射线/杆顶。
  lbl.position.set(obs.x - 1.0, (obs.z || 0) + height + 0.32, obs.y);
  // 标记：供 SceneViewport 在 OBSERVE 下与终端 statusTag 同开关隐藏。
  lbl.userData.obstacleLabel = true;
  lbl.material.depthTest = false;
  lbl.renderOrder = 21;
  group.add(lbl);

  group.userData.floorIdx = obs.floor_idx ?? 0;
  return group;
}
