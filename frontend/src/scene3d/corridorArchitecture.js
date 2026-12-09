import * as THREE from 'three';

const DETAILS = new Set([
  'lab_door', 'high_window', 'glass_partition', 'elevator_door', 'open_door',
  'fire_cabinet', 'electrical_cabinet', 'end_window', 'bench',
]);

export function isCorridorDetail(type) {
  return DETAILS.has(type);
}

export function addCorridorDetails(sceneData, floor, addPlanBox) {
  const design = sceneData.architecture;
  const interior = new THREE.Group();
  const overhead = new THREE.Group();
  const openings = new THREE.Group();
  openings.userData.fullHeight = true;
  interior.userData.detail = true;
  overhead.userData.overheadRoof = true;
  floor.add(interior, overhead, openings);
  const materials = {
    dark: new THREE.MeshStandardMaterial({ color: 0x38454a, roughness: 0.72 }),
    steel: new THREE.MeshStandardMaterial({ color: 0xb6bfc5, roughness: 0.35, metalness: 0.74 }),
    blue: new THREE.MeshStandardMaterial({ color: 0x7d969f, roughness: 0.55 }),
    wood: new THREE.MeshStandardMaterial({ color: 0xb3a38d, roughness: 0.72 }),
    cream: new THREE.MeshStandardMaterial({ color: 0xe5dfd4, roughness: 0.82 }),
    cover: new THREE.MeshStandardMaterial({ color: 0xb3b9b6, roughness: 0.58, metalness: 0.35 }),
    red: new THREE.MeshStandardMaterial({ color: 0xa83229, roughness: 0.53 }),
    yellow: new THREE.MeshStandardMaterial({ color: 0xeab82f, roughness: 0.66 }),
    glass: new THREE.MeshPhysicalMaterial({
      color: 0xb0d4e1, roughness: 0.18, metalness: 0.1, clearcoat: 0.6,
      transparent: true, opacity: 0.4, depthWrite: false, forceSinglePass: true,
    }),
    ceiling: new THREE.MeshStandardMaterial({ color: 0xe6e3dc, roughness: 0.86 }),
    light: new THREE.MeshStandardMaterial({ color: 0xfff8e9, emissive: 0xfff1d0, emissiveIntensity: 1.45 }),
  };
  const batches = new Map();
  const ceilingPieces = [];
  const ceilingRects = [];

  // Dimensions are world metres. Like the scene JSON, ground Y becomes Three.js Z.
  function box(group, material, x, y, z, width, depth, height) {
    if (!batches.has(group)) batches.set(group, new Map());
    const batch = batches.get(group);
    if (!batch.has(material)) batch.set(material, []);
    batch.get(material).push([x, z, y, width, height, depth]);
  }

  function sign(value, x, y, z, width, height, rotation, background, foreground = '#eef5f4', group = interior) {
    const canvas = document.createElement('canvas');
    canvas.width = 320;
    canvas.height = 76;
    const ctx = canvas.getContext('2d');
    ctx.fillStyle = background;
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = foreground;
    ctx.font = 'bold 34px "Microsoft YaHei", "Segoe UI", sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(value, 160, 40, 292);
    const map = new THREE.CanvasTexture(canvas);
    map.colorSpace = THREE.SRGBColorSpace;
    const plate = new THREE.Mesh(new THREE.PlaneGeometry(width, height),
      new THREE.MeshBasicMaterial({ map, toneMapped: false }));
    plate.position.set(x, z, y);
    plate.rotation.y = rotation;
    group.add(plate);
  }

  for (const item of sceneData.structures) {
    const { type, x, y, w, h, z, height_z: height, corridor_face: face, label } = item;
    const cx = x + w / 2;
    const cy = y + h / 2;
    if (type === 'wall' && face && z === 0 && height > 0.96) {
      box(interior, 'dark', cx, cy + face * (h / 2 + 0.003), 0.90, w, 0.008, 0.095);
    }
    if (!isCorridorDetail(type)) continue;
    if (type === 'bench') {
      box(interior, 'wood', cx, cy, height - 0.04, w, h, 0.08);
      for (const dx of [-1, 1]) {
        for (const dy of [-1, 1]) {
          box(interior, 'dark', cx + dx * (w / 2 - 0.08), cy + dy * (h / 2 - 0.07),
            (height - 0.08) / 2, 0.054, 0.054, height - 0.08);
        }
      }
      continue;
    }
    if (type !== 'open_door' && type !== 'fire_cabinet' && type !== 'electrical_cabinet') {
      const marker = addPlanBox(floor, w, 0.04, h,
        type === 'lab_door' || type === 'elevator_door' ? 0x718b98 : 0x9ccad6);
      marker.position.set(cx, 0.022, cy);
      marker.userData.planOnly = true;
      marker.castShadow = false;
    }

    const wallFace = cy + face * h / 2;
    const draft = wallFace - face * 0.115;
    const frameWidth = type === 'open_door' ? 0.023 : 0.04;
    const aperture = w - 2 * frameWidth;
    const openHeight = height - frameWidth;
    const rotation = face < 0 ? Math.PI : 0;
    if (type.endsWith('_cabinet')) {
      const fire = type === 'fire_cabinet';
      box(interior, 'dark', cx, draft, z + height / 2, w, 0.04, height);
      const frameY = wallFace - face * 0.026;
      box(interior, fire ? 'red' : 'cover', cx, frameY, z + height / 2, w - 0.025, 0.041, height - 0.025);
      box(interior, fire ? 'dark' : 'steel', cx + 0.22 * face, frameY + face * 0.022, z + height * 0.46,
        0.021, 0.013, 0.082);
      sign(label, cx, frameY + face * 0.023, z + height * 0.64, Math.min(0.35, w * 0.6), 0.08,
        rotation, fire ? '#a83229' : '#525c60');
      continue;
    }
    for (const side of [-1, 1]) {
      box(openings, 'steel', cx + side * (w - frameWidth) / 2, wallFace - face * 0.052,
        z + height / 2, frameWidth, 0.11, height);
    }
    box(openings, 'steel', cx, wallFace - face * 0.052, z + height - frameWidth / 2, w, 0.11, frameWidth);

    if (type === 'open_door') {
      sign(label, cx - 0.26 * face, wallFace + face * 0.006, z + height + 0.13, 0.54, 0.11, rotation, '#353f43', '#eef5f4', openings);
      continue;
    }
    if (type === 'lab_door' || type === 'elevator_door') {
      const lift = type === 'elevator_door';
      const mainWidth = aperture * (lift ? 0.5 : 0.66);
      const start = x + frameWidth;
      const leaves = [[start + mainWidth / 2, mainWidth], [start + (mainWidth + aperture) / 2, aperture - mainWidth]];
      for (const [center, span] of leaves) {
        const leafWidth = span - 0.009;
        if (lift) {
          box(openings, 'steel', center, draft, z + openHeight / 2, leafWidth, 0.045, openHeight);
        } else {
          const lower = 1.12, pane = 0.59;
          const opening = Math.min(0.29, leafWidth * 0.61);
          box(openings, 'blue', center, draft, z + lower / 2, leafWidth, 0.045, lower);
          box(openings, 'blue', center, draft, z + (openHeight + lower + pane) / 2,
            leafWidth, 0.045, openHeight - lower - pane);
          for (const side of [-1, 1]) {
            const stile = (leafWidth - opening) / 2;
            box(openings, 'blue', center + side * (opening + stile) / 2, draft, z + lower + pane / 2,
              stile, 0.045, pane);
          }
          box(openings, 'glass', center, draft, z + lower + pane / 2, opening, 0.012, pane);
          const handleX = center + Math.sign(cx - center) * (span / 2 - 0.10);
          box(openings, 'steel', handleX, draft + face * 0.061, z + 0.98, 0.045, 0.028, 0.17);
          box(openings, 'steel', handleX, draft + face * 0.028, z + 1.025, 0.035, 0.06, 0.035);
          box(openings, 'dark', center, draft + face * 0.03, z + openHeight - 0.1, 0.20, 0.025, 0.045);
        }
      }
      if (lift) {
        const panelX = cx + (w / 2 + 0.12) * face;
        box(openings, 'steel', panelX, wallFace + face * 0.006, 1.18, 0.10, 0.018, 0.26);
        box(openings, 'light', panelX, wallFace + face * 0.018, 1.21, 0.034, 0.008, 0.022);
        sign(label, cx, wallFace + face * 0.009, z + height + 0.135, 0.5, 0.11, rotation, '#3e494e', '#eef5f4', openings);
      } else {
        sign(label, cx, wallFace + face * 0.01, z + height + 0.155, 0.84, 0.128, rotation, '#36505a', '#eef5f4', openings);
      }
      continue;
    }

    const panes = type === 'glass_partition' || type === 'end_window' ? 3 : 2;
    for (let i = 0; i < panes; i++) {
      const paneWidth = aperture / panes;
      const paneX = x + frameWidth + (i + 0.5) * paneWidth;
      box(openings, 'glass', paneX, draft, z + height / 2, paneWidth - 0.021, 0.017, height - 2 * frameWidth);
      if (i > 0) box(openings, 'steel', paneX - paneWidth / 2, draft, z + height / 2, 0.029, 0.062, height);
    }
    box(openings, 'steel', cx, draft, z + frameWidth / 2, w, 0.146, frameWidth);
    if (type === 'high_window') box(openings, 'cover', cx, wallFace - face * 0.083, z - 0.013, w, 0.2, 0.026);
  }

  for (const zone of sceneData.zones) {
    const { id, x, y, w, h } = zone;
    if (id === 'charging_zone') {
      for (const side of [-1, 1]) {
        box(interior, 'yellow', x + w / 2, y + h / 2 + side * (h / 2 - 0.025), 0.022, w, 0.05, 0.003);
        box(interior, 'yellow', x + w / 2 + side * (w / 2 - 0.025), y + h / 2, 0.022, 0.05, h - 0.1, 0.003);
      }
      continue;
    }
    if (!design.ceiling_zones.includes(id)) continue;
    ceilingRects.push({ minX: x, maxX: x + w, minZ: y, maxZ: y + h });
    const cx = x + w / 2, cy = y + h / 2;
    const east = id === 'east_return';
    const span = east ? h : w;
    const across = east ? w : h;
    const opening = 0.66;
    const ceilingStrip = (along, offset, length, width) => {
      ceilingPieces.push(east
        ? [cx + offset, y + along, width, length]
        : [x + along, cy + offset, length, width]);
    };
    let lastOpening = 0;
    for (const side of [-1, 1]) {
      const px = cx + (east ? side * (w / 2 - 0.085) : 0);
      const py = cy + (east ? 0 : side * (h / 2 - 0.085));
      box(interior, 'dark', px, py, 0.009, east ? 0.155 : w, east ? h : 0.155, 0.003);
      box(overhead, 'cover', px, py, design.ceiling_z + 0.019,
        east ? 0.072 : w, east ? h : 0.072, 0.032);
      ceilingStrip(span / 2, side * (across + opening) / 4, span, (across - opening) / 2);
    }
    for (let offset = design.fixture_spacing / 2; offset < span - opening / 2; offset += design.fixture_spacing) {
      const lx = east ? cx : x + offset;
      const ly = east ? y + offset : cy;
      const start = offset - opening / 2;
      ceilingStrip((start + lastOpening) / 2, 0, start - lastOpening, opening);
      lastOpening = offset + opening / 2;
      box(overhead, 'cover', lx, ly, design.ceiling_z + 0.015, opening, opening, 0.022);
      box(overhead, 'light', lx, ly, design.ceiling_z + 0.002, 0.58, 0.58, 0.004);
      if (Math.round(offset / design.fixture_spacing - 0.5) % 3 === 0) {
        const light = new THREE.PointLight(0xfff2dc, 11, 9);
        light.position.set(lx, design.ceiling_z - 0.16, ly);
        interior.add(light);
      }
    }
    ceilingStrip((span + lastOpening) / 2, 0, span - lastOpening, opening);
  }
  for (const marker of design.exit_signs) {
    sign(`${marker.arrow} 安全出口`, marker.x, marker.y, 2.72, 0.65, 0.154,
      THREE.MathUtils.degToRad(marker.heading), '#14804d', '#f1fff6', openings);
  }

  const matrix = new THREE.Matrix4();
  const ceiling = new THREE.InstancedMesh(
    new THREE.PlaneGeometry().rotateX(Math.PI / 2), materials.ceiling, ceilingPieces.length
  );
  ceilingPieces.forEach(([x, y, w, h], i) => {
    matrix.makeScale(w, 1, h).setPosition(x, design.ceiling_z, y);
    ceiling.setMatrixAt(i, matrix);
  });
  overhead.add(ceiling);
  for (const [group, batch] of batches) {
    for (const [name, parts] of batch) {
      const mesh = new THREE.InstancedMesh(new THREE.BoxGeometry(), materials[name], parts.length);
      parts.forEach(([x, z, y, width, height, depth], index) => {
        matrix.makeScale(width, height, depth).setPosition(x, z, y);
        mesh.setMatrixAt(index, matrix);
      });
      mesh.receiveShadow = name !== 'glass';
      group.add(mesh);
    }
  }
  return ceilingRects.length
    ? [{
        group: overhead,
        kind: 'ceiling',
        floorIdx: 0,
        floorY: 0,
        ceilingY: design.ceiling_z,
        rects: ceilingRects,
        hideOnOverview: true,
      }]
    : [];
}
