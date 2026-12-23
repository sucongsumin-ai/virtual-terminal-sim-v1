import * as THREE from 'three';
import { BENCH_WOOD, BENCH_FRAME, drawWorkbench, drawStorageRack } from './fixtureAssets';

function makeCanvasSign(text, bg, fg = '#f8fafc', w = 256, h = 72) {
  const canvas = document.createElement('canvas');
  canvas.width = w;
  canvas.height = h;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = bg;
  ctx.fillRect(0, 0, w, h);
  ctx.strokeStyle = 'rgba(255,255,255,0.28)';
  ctx.lineWidth = 4;
  ctx.strokeRect(3, 3, w - 6, h - 6);
  ctx.fillStyle = fg;
  ctx.font = 'bold 30px "Microsoft YaHei", "Segoe UI", sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, w / 2, h / 2, w - 20);
  const map = new THREE.CanvasTexture(canvas);
  map.colorSpace = THREE.SRGBColorSpace;
  return new THREE.MeshBasicMaterial({ map, toneMapped: false });
}

function createBatcher(root) {
  const mats = {
    steel: new THREE.MeshStandardMaterial({ color: 0xb5bec4, roughness: 0.34, metalness: 0.76 }),
    darkSteel: new THREE.MeshStandardMaterial({ color: 0x3b4852, roughness: 0.48, metalness: 0.62 }),
    glass: new THREE.MeshPhysicalMaterial({
      color: 0xaed4e4, roughness: 0.16, metalness: 0.08, clearcoat: 0.65,
      transparent: true, opacity: 0.38, depthWrite: false,
    }),
    wood: new THREE.MeshStandardMaterial({ color: 0x9b866d, roughness: 0.74 }),
    benchWood: new THREE.MeshStandardMaterial(BENCH_WOOD),
    benchFrame: new THREE.MeshStandardMaterial(BENCH_FRAME),
    curb: new THREE.MeshStandardMaterial({ color: 0x8f9aa4, roughness: 0.85 }),
    stripe: new THREE.MeshStandardMaterial({ color: 0xe6edf3, roughness: 0.72 }),
    yellow: new THREE.MeshStandardMaterial({ color: 0xeab308, roughness: 0.56 }),
    canopy: new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.42, metalness: 0.5 }),
    bark: new THREE.MeshStandardMaterial({ color: 0x6b4f3a, roughness: 0.9 }),
    foliage: new THREE.MeshStandardMaterial({ color: 0x4f7d47, roughness: 0.85 }),
    shrub: new THREE.MeshStandardMaterial({ color: 0x5c8b51, roughness: 0.88 }),
    gravel: new THREE.MeshStandardMaterial({ color: 0xb7ab93, roughness: 0.94 }),
    lampGlow: new THREE.MeshStandardMaterial({ color: 0xfff5d6, emissive: 0xffebb8, emissiveIntensity: 1.4 }),
  };

  const buckets = new Map();
  function add(group, matKey, x, y, z, sx, sy, sz, rotX = 0, rotY = 0, rotZ = 0) {
    if (!buckets.has(group)) buckets.set(group, new Map());
    const gMap = buckets.get(group);
    if (!gMap.has(matKey)) gMap.set(matKey, []);
    gMap.get(matKey).push({ x, y, z, sx, sy, sz, rotX, rotY, rotZ });
  }

  function addSign(group, text, x, y, z, w, h, rotY, bg, fg = '#f8fafc') {
    const mesh = new THREE.Mesh(new THREE.PlaneGeometry(w, h), makeCanvasSign(text, bg, fg));
    mesh.position.set(x, y, z);
    mesh.rotation.y = rotY;
    group.add(mesh);
  }

  function flush() {
    const unitBox = new THREE.BoxGeometry(1, 1, 1);
    const dummy = new THREE.Object3D();
    for (const [group, gMap] of buckets.entries()) {
      for (const [matKey, items] of gMap.entries()) {
        if (!items.length) continue;
        const inst = new THREE.InstancedMesh(unitBox, mats[matKey], items.length);
        inst.castShadow = !group.userData.overheadRoof && matKey !== 'glass' && matKey !== 'stripe' && matKey !== 'gravel';
        inst.receiveShadow = true;
        items.forEach((it, idx) => {
          dummy.position.set(it.x, it.y, it.z);
          dummy.rotation.set(it.rotX, it.rotY, it.rotZ);
          dummy.scale.set(it.sx, it.sy, it.sz);
          dummy.updateMatrix();
          inst.setMatrixAt(idx, dummy.matrix);
        });
        inst.instanceMatrix.needsUpdate = true;
        group.add(inst);
      }
    }
  }

  return { add, addSign, flush };
}

function addStairRailRun(batch, group, x0, x1, y, z0, z1) {
  const dx = x1 - x0;
  const dz = z1 - z0;
  const len = Math.hypot(dx, dz);
  const angle = Math.atan2(dz, dx);
  const midX = (x0 + x1) / 2;
  const midZ = (z0 + z1) / 2 + 0.96;
  batch.add(group, 'steel', midX, midZ, y, len, 0.045, 0.045, 0, 0, angle);
  for (let i = 0; i <= 4; i++) {
    const t = i / 4;
    const px = x0 + dx * t;
    const pz = z0 + dz * t;
    batch.add(group, 'darkSteel', px, pz + 0.48, y, 0.04, 0.96, 0.04);
  }
}

function addDoorWithFrame(batch, detailGroup, fullGroup, cx, wallZ, groundY, w, h, rotY, label) {
  const alongX = Math.abs(Math.sin(rotY)) < 0.5;
  const fw = 0.05;
  if (alongX) {
    batch.add(detailGroup, 'darkSteel', cx - w / 2, groundY + h / 2, wallZ, fw, h, 0.14);
    batch.add(detailGroup, 'darkSteel', cx + w / 2, groundY + h / 2, wallZ, fw, h, 0.14);
    batch.add(fullGroup, 'darkSteel', cx, groundY + h - fw / 2, wallZ, w + fw, fw, 0.14);
    batch.add(detailGroup, 'wood', cx, groundY + h * 0.48, wallZ, w - fw * 2, h * 0.95, 0.05);
    batch.add(detailGroup, 'glass', cx + 0.18, groundY + 1.35, wallZ, 0.28, 0.56, 0.07);
    batch.addSign(fullGroup, label, cx, groundY + h + 0.2, wallZ + (rotY === 0 ? 0.1 : -0.1), 0.72, 0.18, rotY, '#1e3a5f');
  } else {
    batch.add(detailGroup, 'darkSteel', wallZ, groundY + h / 2, cx - w / 2, 0.14, h, fw);
    batch.add(detailGroup, 'darkSteel', wallZ, groundY + h / 2, cx + w / 2, 0.14, h, fw);
    batch.add(fullGroup, 'darkSteel', wallZ, groundY + h - fw / 2, cx, 0.14, fw, w + fw);
    batch.add(detailGroup, 'wood', wallZ, groundY + h * 0.48, cx, 0.05, h * 0.95, w - fw * 2);
  }
}

function addStairwellDetails(sceneJson, getFloorGroup) {
  const f1 = getFloorGroup(0);
  const f2 = getFloorGroup(1);
  const g1Detail = new THREE.Group();
  g1Detail.userData.detail = true;
  const g1Full = new THREE.Group();
  g1Full.userData.fullHeight = true;
  const g2Detail = new THREE.Group();
  g2Detail.userData.detail = true;
  const g2Full = new THREE.Group();
  g2Full.userData.fullHeight = true;
  f1.add(g1Detail, g1Full);
  f2.add(g2Detail, g2Full);

  const batch = createBatcher(new THREE.Group());

  // 1F & 2F corresponding doors, high windows, and floor/exit signage
  for (const [grpD, grpF, z0, floorTag] of [
    [g1Detail, g1Full, 0.0, '1F'],
    [g2Detail, g2Full, 3.6, '2F'],
  ]) {
    addDoorWithFrame(batch, grpD, grpF, 5.5, 2.86, z0, 1.5, 2.2, 0, `${floorTag}-101 门厅`);
    addDoorWithFrame(batch, grpD, grpF, 12.0, 2.86, z0, 1.5, 2.2, 0, `${floorTag}-102 机房`);
    addDoorWithFrame(batch, grpD, grpF, 12.0, 15.12, z0, 1.5, 2.2, Math.PI, `${floorTag}-103 实验室`);
    // High corridor windows along north & south walls
    for (const wx of [19.5, 20.5]) {
      batch.add(grpF, 'glass', wx, z0 + 1.75, 2.86, 1.8, 1.2, 0.06);
      batch.add(grpF, 'glass', wx, z0 + 1.75, 15.12, 1.8, 1.2, 0.06);
    }
    // Safety exit + floor badge near stair mouth
    batch.addSign(grpF, `${floorTag} 安全出口 EXIT`, 23.6, z0 + 2.45, 5.8, 0.92, 0.24, -Math.PI / 2, '#15803d');
    batch.addSign(grpD, floorTag, 23.95, z0 + 1.55, 8.85, 0.56, 0.36, -Math.PI / 2, '#0f172a', '#e2e8f0');
  }
  // 1.5F half-landing sign & handrail
  batch.addSign(g1Full, '1.5F 半层平台', 34.48, 3.25, 9.0, 1.1, 0.28, -Math.PI / 2, '#1e293b');
  batch.add(g1Detail, 'steel', 34.35, 2.76, 9.0, 0.045, 0.045, 9.4);
  for (let y = 4.5; y <= 13.5; y += 2.25) {
    batch.add(g1Detail, 'darkSteel', 34.35, 2.28, y, 0.04, 0.96, 0.04);
  }

  // Sloped stainless handrails along both stair flights
  addStairRailRun(batch, g1Detail, 24.0, 30.0, 4.08, 0.0, 1.8);
  addStairRailRun(batch, g1Detail, 24.0, 30.0, 7.42, 0.0, 1.8);
  addStairRailRun(batch, g2Detail, 30.0, 24.0, 10.58, 1.8, 3.6);
  addStairRailRun(batch, g2Detail, 30.0, 24.0, 13.92, 1.8, 3.6);

  // 1F charging bay border + UMR waiting bay marker before stairs
  batch.add(g1Detail, 'yellow', 20.6, 0.015, 5.8, 1.2, 0.01, 1.2);
  batch.add(g1Detail, 'curb', 2.6, 0.015, 13.0, 2.6, 0.01, 2.8);

  batch.flush();
  return [];
}

function addHybridBuildingDetails(sceneJson, getFloorGroup) {
  const f0 = getFloorGroup(0);
  const detail = new THREE.Group();
  detail.userData.detail = true;
  const full = new THREE.Group();
  full.userData.fullHeight = true;
  const overhead = new THREE.Group();
  overhead.userData.overheadRoof = true;
  f0.add(detail, full, overhead);

  const batch = createBatcher(new THREE.Group());

  // 1. Main entrance architectural canopy & glass facade mullions
  batch.add(overhead, 'canopy', 19.6, 4.4, 13.0, 4.2, 0.16, 21.0);
  for (const py of [2.55, 8.35, 15.65, 23.45]) {
    batch.add(detail, 'darkSteel', 21.6, 2.2, py, 0.16, 4.4, 0.16);
  }
  for (let wy = 9.0; wy <= 15.0; wy += 2.0) {
    batch.add(full, 'glass', 18.18, 2.8, wy, 0.08, 2.9, 1.85);
    batch.add(detail, 'steel', 18.18, 2.8, wy - 0.96, 0.14, 3.1, 0.06);
  }
  batch.addSign(overhead, '科研主楼 1F 主入口', 21.75, 4.38, 13.0, 3.2, 0.45, Math.PI / 2, '#0f172a');

  // 2. Threshold yellow-steel strips at ramp & stair entries
  batch.add(detail, 'yellow', 18.0, 1.21, 5.5, 0.24, 0.015, 4.6);
  batch.add(detail, 'yellow', 18.0, 1.21, 19.5, 0.24, 0.015, 6.6);
  batch.add(detail, 'yellow', 25.0, 0.015, 5.5, 0.24, 0.015, 4.8);
  batch.add(detail, 'yellow', 23.0, 0.015, 19.5, 0.24, 0.015, 6.8);

  // 3. Handrails on west ramp (dual) and east stairs (dog)
  addStairRailRun(batch, detail, 18.0, 25.0, 3.12, 1.2, 0.0);
  addStairRailRun(batch, detail, 18.0, 25.0, 7.88, 1.2, 0.0);
  addStairRailRun(batch, detail, 18.0, 23.0, 16.12, 1.2, 0.0);
  addStairRailRun(batch, detail, 18.0, 23.0, 22.88, 1.2, 0.0);

  // 4. Indoor hall ceiling light bays (hidden with roof/ceiling)
  for (const lx of [5.5, 12.5]) {
    for (const ly of [6.5, 13.0, 19.5]) {
      batch.add(overhead, 'lampGlow', lx, 4.65, ly, 1.4, 0.05, 0.4);
    }
  }

  // 5. Outdoor plaza central grass island curbs, shrubs & east flagpole landmark
  batch.add(detail, 'curb', 34.5, 0.09, 9.45, 7.2, 0.18, 0.18);
  batch.add(detail, 'curb', 34.5, 0.09, 16.55, 7.2, 0.18, 0.18);
  batch.add(detail, 'curb', 30.95, 0.09, 13.0, 0.18, 0.18, 7.2);
  batch.add(detail, 'curb', 38.05, 0.09, 13.0, 0.18, 0.18, 7.2);
  for (const [sx, sz] of [[32.5, 11.0], [36.5, 11.0], [32.5, 15.0], [36.5, 15.0]]) {
    batch.add(detail, 'shrub', sx, 0.36, sz, 0.9, 0.65, 0.9);
  }
  // Convergence marker + Flagpole landmark at P06 (40.5, 13.0)
  batch.add(detail, 'curb', 41.6, 0.15, 13.0, 1.2, 0.3, 2.4);
  batch.add(detail, 'steel', 41.6, 2.9, 13.0, 0.12, 5.5, 0.12);
  // Plaza directional paving joints
  for (let px = 26; px <= 40; px += 4) {
    batch.add(detail, 'stripe', px, 0.012, 13.0, 0.08, 0.01, 22.0);
  }
  // Entrance convergence circle around (27.5, 13.0)
  batch.add(detail, 'stripe', 27.5, 0.012, 13.0, 2.6, 0.01, 0.14);
  batch.add(detail, 'stripe', 27.5, 0.012, 13.0, 0.14, 0.01, 2.6);

  batch.flush();
  return [{
    group: overhead,
    kind: 'ceiling',
    floorIdx: 0,
    floorY: 1.2,
    ceilingY: 4.4,
    rects: [{ minX: 1.0, maxX: 21.8, minZ: 1.0, maxZ: 25.0 }],
    hideOnOverview: true,
  }];
}

function addCampusMixedDetails(sceneJson, getFloorGroup) {
  const f0 = getFloorGroup(0);
  const detail = new THREE.Group();
  detail.userData.detail = true;
  const full = new THREE.Group();
  full.userData.fullHeight = true;
  const overhead = new THREE.Group();
  overhead.userData.overheadRoof = true;
  f0.add(detail, full, overhead);

  const batch = createBatcher(new THREE.Group());

  // 1. Road lane dashes around the closed rectangular loop
  for (let x = 9.0; x <= 51.0; x += 3.2) {
    batch.add(detail, 'stripe', x, 0.014, 5.75, 1.5, 0.01, 0.12);
    batch.add(detail, 'stripe', x, 0.014, 34.25, 1.5, 0.01, 0.12);
  }
  for (let y = 9.0; y <= 31.0; y += 3.2) {
    batch.add(detail, 'stripe', 5.75, 0.014, y, 0.12, 0.01, 1.5);
    batch.add(detail, 'stripe', 54.25, 0.014, y, 0.12, 0.01, 1.5);
  }
  // North plaza entrance crosswalk bars
  for (let zx = 28.1; zx <= 31.9; zx += 0.9) {
    batch.add(detail, 'stripe', zx, 0.016, 13.6, 0.42, 0.01, 1.4);
  }

  // 2. Visible gravel stepping-stone shortcut for dog_01: west/south trail -> P07 -> P06
  const shortcutPts = [
    [9.2, 24.5], [11.5, 24.8], [13.8, 25.0], [16.0, 25.0], [18.8, 23.2], [21.2, 21.5],
    [39.0, 18.8], [41.5, 17.0], [43.4, 15.3], [45.0, 14.0], [47.4, 14.0], [49.8, 14.0],
  ];
  for (const [gx, gz] of shortcutPts) {
    batch.add(detail, 'gravel', gx, 0.018, gz, 1.15, 0.025, 1.15);
  }

  // 3. Building facade rhythm, canopies & roof parapets for 科研北楼 & 测试南楼
  for (const st of sceneJson.structures || []) {
    if (st.type !== 'building') continue;
    const cx = st.x + st.w / 2;
    const cy = st.y + st.h / 2;
    const floors = st.height_z > 6 ? 2 : 2;
    for (let fl = 0; fl < floors; fl++) {
      const wz = fl * 2.5 + 1.55;
      for (let wx = st.x + 1.4; wx <= st.x + st.w - 1.4; wx += 1.8) {
        batch.add(full, 'glass', wx, wz, st.y - 0.02, 1.1, 1.15, 0.08);
        batch.add(full, 'glass', wx, wz, st.y + st.h + 0.02, 1.1, 1.15, 0.08);
      }
    }
    // Entrance canopy facing road/plaza
    const facingSouth = st.y < 15;
    const canopyZ = facingSouth ? st.y + st.h + 0.65 : st.y - 0.65;
    batch.add(detail, 'canopy', cx, 2.55, canopyZ, 3.2, 0.14, 1.3);
    batch.add(detail, 'glass', cx, 1.25, facingSouth ? st.y + st.h + 0.03 : st.y - 0.03, 2.2, 2.4, 0.08);
    batch.addSign(detail, st.label || '科研楼', cx, 3.05, facingSouth ? st.y + st.h + 1.32 : st.y - 1.32,
      2.4, 0.42, facingSouth ? 0 : Math.PI, '#1e3a5f');
  }

  // 4. Recessed outdoor charging shed roof & steel columns around x=1.8..4.6, y=17.5..22.5
  for (const [px, pz] of [[1.9, 17.8], [1.9, 22.2], [4.2, 17.8], [4.2, 22.2]]) {
    batch.add(detail, 'darkSteel', px, 1.35, pz, 0.14, 2.7, 0.14);
  }
  batch.add(overhead, 'canopy', 3.05, 2.78, 20.0, 2.8, 0.14, 5.0);
  batch.addSign(overhead, 'UGV 室外充电棚', 4.46, 2.45, 20.0, 1.8, 0.34, Math.PI / 2, '#14532d');

  // 5. Perimeter trees & street lamps along loop road (strictly outside driving lanes)
  const treeCoords = [
    [1.6, 2.0], [16.0, 1.6], [30.0, 1.6], [44.0, 1.6], [58.4, 2.0],
    [1.6, 38.4], [18.0, 38.4], [32.0, 38.4], [46.0, 38.4], [58.4, 38.4],
    [11.5, 26.0], [20.0, 11.5], [40.0, 11.5], [48.5, 30.0],
  ];
  for (const [tx, tz] of treeCoords) {
    batch.add(detail, 'bark', tx, 1.15, tz, 0.24, 2.3, 0.24);
    batch.add(full, 'foliage', tx, 2.95, tz, 1.65, 1.75, 1.65);
  }
  const lampCoords = [
    [9.0, 9.0], [25.5, 9.0], [34.5, 9.0], [51.0, 9.0],
    [9.0, 31.0], [24.0, 31.0], [38.0, 31.0], [51.0, 31.0],
  ];
  for (const [lx, lz] of lampCoords) {
    batch.add(detail, 'darkSteel', lx, 1.9, lz, 0.12, 3.8, 0.12);
    batch.add(full, 'lampGlow', lx, 3.85, lz, 0.42, 0.12, 0.28);
  }

  batch.flush();
  return [{
    group: overhead,
    kind: 'ceiling',
    floorIdx: 0,
    floorY: 0,
    ceilingY: 2.78,
    rects: [{ minX: 1.4, maxX: 4.8, minZ: 17.2, maxZ: 22.8 }],
    hideOnOverview: false,
  }];
}

function addExperimentSceneDetails(scene, floor) {
  const group = new THREE.Group();
  group.name = 'SceneFittings';
  group.userData.detail = true;
  floor.add(group);
  const batch = createBatcher(group);
  const box = (finish, x, y, z, w, h, d) => batch.add(group, finish, x, y, z, w, h, d);
  const strip = (finish, x, z, w, d) => box(finish, x, .019, z, w, .008, d);

  if (scene.scene_id === 'fluid_lab') {
    for (const side of [-1, 1]) {
      // Benches against the perimeter, out of the radio and survey aisles.
      const x = 7.5 + 2.4 * side;
      drawWorkbench((finish, ...part) => box(finish === 'wood' ? 'benchWood' : 'benchFrame', ...part),
        x, 0, 9.28, 1.18, .52, .87);
      for (let i = 0; i < 3; i++) {
        box('darkSteel', x, .95 + i * .11, 9.25, .55, .09, .28);
        box('lampGlow', x + .19, .95 + i * .11, 9.103, .035, .02, .008);
      }
    }
    for (const part of scene.structures.filter(s => s.label?.startsWith('屏蔽区'))) {
      const alongX = part.w > part.h;
      for (let d = .18; d < Math.max(part.w, part.h); d += .41) {
        box('darkSteel', alongX ? part.x + d : part.x + part.w / 2, 1.12,
          alongX ? part.y + part.h / 2 : part.y + d,
          alongX ? .037 : part.w + .014, 2.22, alongX ? part.h + .014 : .037);
      }
    }
    for (let x = 11.7; x < 14.7; x += .25) strip('yellow', x, 7.32, .13, .12);
    for (const p of scene.waypoints.filter(p => p.point_id !== 'S1' && p.point_id !== 'S2')) {
      strip('stripe', p.x, p.y - .47, .8, .03);
      strip('stripe', p.x, p.y + .47, .8, .03);
      strip('stripe', p.x - .38, p.y, .03, .94);
      strip('stripe', p.x + .38, p.y, .03, .94);
    }
  } else if (scene.scene_id === 'warehouse_racks') {
    for (const row of scene.structures.filter(s => s.label?.startsWith('货架排'))) {
      drawRack(batch, group, row.x + row.w / 2, row.y + row.h / 2, row.w, row.h, row.height_z);
      for (const z of [row.y - .2, row.y + row.h + .2]) {
        strip('yellow', row.x + row.w / 2, z, row.w, .067);
      }
    }
  } else if (scene.scene_id === 'open_range') {
    for (const z of [25, 75, 125]) {
      for (const x of [20, 120, 200, 280]) {
        for (const side of [-1, 1]) {
          box('darkSteel', x, .31, z + side * 3.35, .10, .62, .10);
          box('yellow', x, .58, z + side * 3.35, .13, .12, .13);
        }
      }
    }
    for (let x = 12; x < 290; x += 9) {
      for (const z of [11, 139]) box('curb', x, .095, z, 2.4, .18, .21);
    }
  } else if (scene.scene_id === 'high_wall_partition') {
    const partition = scene.structures.find(s => s.label?.startsWith('高墙隔断'));
    for (const x of [partition.x, partition.x + partition.w]) {
      for (let z = partition.y + .55; z < partition.y + partition.h; z += 1.4) {
        box('steel', x, 1.87, z, .047, 3.74, .032);
      }
      box('yellow', x, .55, partition.y + partition.h - .05, .065, 1.1, .12);
    }
    for (const x of [13.9, 18.4]) for (let z = 13.05; z < 16.6; z += .34) strip('yellow', x, z, .09, .20);
  } else if (scene.scene_id === 'occlusion_compare') {
    for (const z of [4, 12.5]) {
      for (let x = 4; x <= 36; x += 1.72) {
        strip('stripe', x, z - 1.2, .9, .045);
        strip('stripe', x, z + 1.2, .9, .045);
      }
    }
  } else if (scene.scene_id === 'l_corridor') {
    strip('stripe', 13.45, 5.92, 22.5, .08);
    strip('stripe', 23.38, 13.2, .08, 14.5);
    for (const z of [7.25, 10.8, 14.4, 18.1]) {
      box('steel', 26.47, .92, z, .08, .075, 2.1);
      box('darkSteel', 26.43, .81, z, .12, .12, .085);
    }
    for (let x = 22.9; x < 26.1; x += .3) strip('yellow', x, 5.95, .17, .13);
  }
  batch.flush();
}

function drawRack(batch, group, x, z, length, depth, height) {
  const materials = { frame: 'darkSteel', guard: 'yellow', shelf: 'steel' };
  drawStorageRack((finish, px, py, pz, ...size) =>
    batch.add(group, materials[finish], x + px, py, z + pz, ...size), length, depth, height);
}

export function createSampleRack(length, depth, height) {
  const root = new THREE.Group();
  root.name = 'WarehouseRack';
  const batch = createBatcher(root);
  drawRack(batch, root, 0, 0, length, depth, height);
  batch.flush();
  return root;
}

export function addSceneDetails(sceneJson, getFloorGroup) {
  const id = sceneJson.scene_id;
  if (id === 'stairwell_2f') return addStairwellDetails(sceneJson, getFloorGroup);
  if (id === 'hybrid_building') return addHybridBuildingDetails(sceneJson, getFloorGroup);
  if (id === 'campus_mixed') return addCampusMixedDetails(sceneJson, getFloorGroup);
  if (['fluid_lab', 'open_range', 'warehouse_racks', 'high_wall_partition', 'occlusion_compare', 'l_corridor'].includes(id)) {
    addExperimentSceneDetails(sceneJson, getFloorGroup(0));
  }
  return [];
}
