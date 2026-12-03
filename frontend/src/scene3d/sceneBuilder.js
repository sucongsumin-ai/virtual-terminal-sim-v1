import * as THREE from 'three';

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
  FLAT_ROAD: 0xeae8e1,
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

// Global cache for procedural Canvas sources (prevents redundant canvas draws across scene switches)
const TILE_CANVAS_CACHE = new Map();

function getSurfaceCanvas(terrain) {
  if (TILE_CANVAS_CACHE.has(terrain)) {
    return TILE_CANVAS_CACHE.get(terrain);
  }
  const tile = document.createElement('canvas');
  tile.width = tile.height = 256;
  const ctx = tile.getContext('2d');
  ctx.fillStyle = '#f8f8f6';
  ctx.fillRect(0, 0, 256, 256);

  let seed = 6143 + terrain.length * 97;
  const next = () => {
    seed = (seed * 16807) % 2147483647;
    return seed / 2147483647;
  };

  if (terrain === 'GRASS_GRAVEL') {
    for (let i = 0; i < 2400; i++) {
      const light = next() > 0.56;
      ctx.fillStyle = light ? 'rgba(255,255,255,0.22)' : 'rgba(55,82,42,0.16)';
      ctx.fillRect(next() * 256, next() * 256, 2, 3 + next() * 3);
    }
  } else {
    for (let i = 0; i < 900; i++) {
      const light = next() > 0.55;
      ctx.fillStyle = light ? 'rgba(255,255,255,0.35)' : 'rgba(70,76,82,0.08)';
      ctx.fillRect(next() * 256, next() * 256, 2, 2);
    }
  }

  if (terrain === 'FLAT_ROAD') {
    // Crisp architectural warm-gray floor tile grid (2x2 tiles per repeat)
    ctx.strokeStyle = 'rgba(92, 102, 112, 0.22)';
    ctx.lineWidth = 2;
    ctx.strokeRect(1, 1, 254, 254);
    ctx.beginPath();
    ctx.moveTo(128, 0);
    ctx.lineTo(128, 256);
    ctx.moveTo(0, 128);
    ctx.lineTo(256, 128);
    ctx.stroke();
  } else if (terrain === 'CHARGING_ZONE') {
    ctx.strokeStyle = 'rgba(22, 101, 52, 0.35)';
    ctx.lineWidth = 6;
    ctx.strokeRect(8, 8, 240, 240);
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.55)';
    ctx.lineWidth = 3;
    ctx.setLineDash([14, 10]);
    ctx.strokeRect(20, 20, 216, 216);
    ctx.setLineDash([]);
  } else if (terrain === 'RAMP') {
    ctx.fillStyle = 'rgba(38, 56, 74, 0.24)';
    for (let y = 0; y < 256; y += 24) {
      ctx.fillRect(0, y, 256, 4);
    }
  } else if (terrain === 'NARROW_PASS') {
    ctx.strokeStyle = 'rgba(88, 54, 116, 0.22)';
    ctx.lineWidth = 8;
    for (let i = -256; i < 512; i += 44) {
      ctx.beginPath();
      ctx.moveTo(i, 0);
      ctx.lineTo(i + 256, 256);
      ctx.stroke();
    }
  }

  TILE_CANVAS_CACHE.set(terrain, tile);
  return tile;
}

function applySurface(mesh, terrain, offsetOrder = 0, customColor = null) {
  const { width, depth } = mesh.geometry.parameters;
  const canvas = getSurfaceCanvas(terrain);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  const tileMeters = terrain === 'FLAT_ROAD' ? 2.4 : 2.0;
  texture.repeat.set(Math.max(1, width / tileMeters), Math.max(1, depth / tileMeters));
  texture.anisotropy = 8;

  const baseMat = mesh.material;
  const topMat = baseMat.clone();
  topMat.color.setHex(customColor ?? SURFACE_COLORS_3D[terrain] ?? 0xeae8e1);
  topMat.map = texture;
  topMat.roughness = terrain === 'GRASS_GRAVEL' ? 0.92 : 0.72;
  topMat.metalness = 0.04;
  topMat.polygonOffset = true;
  topMat.polygonOffsetFactor = -1;
  topMat.polygonOffsetUnits = -offsetOrder;

  const sides = Array(6).fill(baseMat);
  sides[2] = topMat;
  mesh.material = sides;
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
  mesh.add(line);
  parent.add(mesh);
  return mesh;
}

function buildSlopedRamp(zone, parent, is2D) {
  const { x, y, w, h, z_start = 0, z_end = 0, slope_axis } = zone;
  const color = is2D ? TERRAIN_COLORS_2D.RAMP : SURFACE_COLORS_3D.RAMP;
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

  if (!is2D) {
    applySurface(mesh, 'RAMP', 4);
    const { width, depth } = mesh.geometry.parameters;
    for (const side of [-1, 1]) {
      const strip = addBoxWithEdges(
        mesh,
        alongX ? width : 0.055,
        0.01,
        alongX ? 0.055 : depth,
        0xf8fafc,
        1,
        0xcbd5e1
      );
      strip.position.set(
        alongX ? 0 : side * (width / 2 - 0.16),
        0.085,
        alongX ? side * (depth / 2 - 0.16) : 0
      );
    }
  }
}

function buildStairs(zone, parent, is2D) {
  const { x, y, w, h, z_start = 0, z_end = 0, slope_axis, steps = 10 } = zone;
  const count = Math.max(2, steps);
  const dz = (z_end - z_start) / count;
  const stepColor = is2D ? TERRAIN_COLORS_2D.STAIRS : SURFACE_COLORS_3D.STAIRS;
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
    if (!is2D) {
      applySurface(mesh, 'STAIRS', 3, stepColor);
      // High-visibility stair nosing strip on each tread edge
      const lip = addBoxWithEdges(
        mesh,
        alongX ? 0.055 : width - 0.04,
        0.012,
        alongX ? depth - 0.04 : 0.055,
        0xf5c563,
        1,
        0xc89535
      );
      const downhill = -sign * Math.sign(dz);
      lip.position.set(
        alongX ? downhill * (width / 2 - 0.032) : 0,
        stepThick / 2 + 0.006,
        alongX ? 0 : downhill * (depth / 2 - 0.032)
      );
    }
  }
}

export function disposeGroup(group) {
  while (group.children.length > 0) {
    const child = group.children[0];
    group.remove(child);
    child.traverse((obj) => {
      if (obj.geometry) obj.geometry.dispose();
      if (obj.material) {
        const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
        for (const m of mats) {
          if (m.map) m.map.dispose();
          m.dispose();
        }
      }
    });
  }
}

export function buildSceneGroup(sceneJson, options = {}) {
  const is2D = typeof options === 'boolean' ? options : Boolean(options.is2D);
  const cutaway = typeof options === 'boolean' ? false : options.cutaway !== false;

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
  const maxDim = Math.max(sceneJson.width, sceneJson.height);
  const grid = new THREE.GridHelper(maxDim + 10, Math.ceil((maxDim + 10) / 2), 0xb8c5d1, 0xdce4ec);
  grid.position.set(sceneJson.width / 2, -0.06, sceneJson.height / 2);
  grid.material.transparent = true;
  grid.material.opacity = is2D ? 0.72 : 0.34;
  grid.userData.mapOverlay = true;
  root.add(grid);

  // Zones with explicit elevation layering to eliminate all Z-fighting
  for (const [index, zone] of (sceneJson.zones || []).entries()) {
    const fIdx = zone.floor_idx ?? 0;
    const fg = getFloorGroup(fIdx);
    const { x, y, w, h, z_start = 0, z_end = 0, slope_axis, steps = 0 } = zone;

    if (zone.terrain === 'STAIRS' && steps > 0 && slope_axis) {
      buildStairs(zone, fg, is2D);
      continue;
    }
    if (slope_axis && Math.abs(z_end - z_start) > 0.05) {
      buildSlopedRamp(zone, fg, is2D);
      continue;
    }

    const isUpperFloor = fIdx > 0;
    const opacity = isUpperFloor && !is2D ? 0.88 : 1.0;
    const slabH = 0.16;
    const color = is2D
      ? TERRAIN_COLORS_2D[zone.terrain] || 0xe6e8e3
      : SURFACE_COLORS_3D[zone.terrain] || 0xeae8e1;
    const yBias = (ZONE_Y_BIAS[zone.terrain] ?? 0) + index * 0.0006;

    const mesh = addBoxWithEdges(fg, w, slabH, h, color, opacity, 0xa8b4bf);
    mesh.position.set(x + w / 2, z_start - slabH / 2 + yBias, y + h / 2);
    mesh.castShadow = false;

    if (!is2D) {
      const surfaceColor =
        zone.id === 'indoor_hall'
          ? 0xf0ede5
          : zone.id?.startsWith('road_')
          ? 0xcbd2d9
          : SURFACE_COLORS_3D[zone.terrain];
      applySurface(mesh, zone.terrain, index + 2, surfaceColor);
    }
  }

  // Architectural structures with calibrated real-scale heights (3.0m standard / 3.6m stairwell_2f)
  const isStairwell = sceneJson.scene_id === 'stairwell_2f';
  const standardFloorH = isStairwell ? 3.6 : 3.0;

  for (const st of sceneJson.structures || []) {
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

    const effH =
      !is2D && cutaway
        ? type === 'building'
          ? Math.min(realH, 2.2)
          : type === 'wall' || type === 'glass_door' || type === 'pillar'
          ? Math.min(realH, 1.2)
          : realH
        : realH;

    if (type === 'wall') {
      const baseH = is2D ? 0 : Math.min(0.14, effH * 0.15);
      const capH = is2D ? 0 : Math.min(0.08, effH * 0.12);
      const midH = Math.max(0.05, effH - baseH - capH);
      const wallBody = addBoxWithEdges(fg, w, midH, h, 0xf3f2ee, 1, 0xb0bac4);
      wallBody.position.set(cx, z + baseH + midH / 2, cy);
      if (baseH > 0) {
        addBoxWithEdges(fg, w + 0.02, baseH, h + 0.02, 0x7e8d9c, 1, 0x62707e).position.set(
          cx,
          z + baseH / 2,
          cy
        );
      }
      if (capH > 0) {
        // Distinct darker architectural section cap when cutaway is active
        const capColor = cutaway ? 0x64748b : 0xd5dce3;
        addBoxWithEdges(fg, w + 0.01, capH, h + 0.01, capColor, 1, 0x475569).position.set(
          cx,
          z + effH - capH / 2,
          cy
        );
      }
    } else if (type === 'glass_door') {
      const glass = addBoxWithEdges(fg, w, effH, h, 0x7dd3fc, 0.24, 0x0284c7);
      glass.position.set(cx, z + effH / 2, cy);
      if (!is2D) {
        const alongX = w > h;
        const trim = 0.08;
        for (const side of [-1, 1]) {
          const offset = (side * ((alongX ? w : h) - trim)) / 2;
          addBoxWithEdges(fg, alongX ? trim : w + 0.03, effH, alongX ? h + 0.03 : trim, 0x5c7082)
            .position.set(cx + (alongX ? offset : 0), z + effH / 2, cy + (alongX ? 0 : offset));
        }
        addBoxWithEdges(fg, w + 0.02, trim, h + 0.02, 0x5c7082).position.set(cx, z + effH - trim / 2, cy);
      }
    } else if (type === 'pillar') {
      const m = addBoxWithEdges(fg, w, effH, h, 0xd8dee6, 1.0, 0x64748b);
      m.position.set(cx, z + effH / 2, cy);
      if (!is2D) {
        addBoxWithEdges(fg, w + 0.05, 0.18, h + 0.05, 0x475569, 1.0, 0x334155).position.set(
          cx,
          z + 0.09,
          cy
        );
      }
    } else if (type === 'building') {
      const m = addBoxWithEdges(fg, w, effH, h, 0xe4ebf3, 0.96, 0x64748b);
      m.position.set(cx, z + effH / 2, cy);
      if (!is2D) {
        addBoxWithEdges(fg, w + 0.14, 0.12, h + 0.14, 0x7c8ea1, 1.0, 0x475569).position.set(
          cx,
          z + effH + 0.06,
          cy
        );
      }
    } else if (type === 'curb') {
      const m = addBoxWithEdges(fg, w, effH, h, 0xa8b3be, 1.0, 0x64748b);
      m.position.set(cx, z + effH / 2, cy);
    } else if (type === 'railing') {
      const m = addBoxWithEdges(fg, w, Math.min(effH, 0.85), h, 0x64748b, 0.45, 0x334155);
      m.position.set(cx, z + Math.min(effH, 0.85) / 2, cy);
    } else if (type === 'charging_pile') {
      const m = addBoxWithEdges(fg, w, height_z, h, 0x1e293b, 1.0, 0x0f172a);
      m.position.set(cx, z + height_z / 2, cy);
      const panel = addBoxWithEdges(fg, w + 0.04, height_z * 0.55, h * 0.72, 0x16a34a, 1.0, 0x15803d);
      panel.position.set(cx, z + height_z * 0.55, cy);
      const beacon = new THREE.Mesh(
        new THREE.BoxGeometry(w * 0.72, 0.14, h * 0.72),
        new THREE.MeshStandardMaterial({ color: 0x4ade80, emissive: 0x22c55e, emissiveIntensity: 0.75 })
      );
      beacon.position.set(cx, z + height_z + 0.08, cy);
      fg.add(beacon);
    }
  }

  // Preset waypoints markers
  for (const wp of sceneJson.waypoints || []) {
    const fIdx = wp.floor_idx ?? 0;
    const fg = getFloorGroup(fIdx);
    const isDogOnly = ['STAIRS', 'GRASS_GRAVEL', 'NARROW_PASS'].includes(wp.terrain);
    const ringColor = isDogOnly ? 0xd97706 : 0x1d6ce0;

    const ring = new THREE.Mesh(
      new THREE.RingGeometry(0.24, 0.4, 24),
      new THREE.MeshBasicMaterial({ color: ringColor, side: THREE.DoubleSide })
    );
    ring.rotation.x = -Math.PI / 2;
    ring.position.set(wp.x, (wp.z || 0) + 0.035, wp.y);
    ring.userData.mapOverlay = true;
    fg.add(ring);

    const lbl = makeLabelSprite(wp.point_id, isDogOnly ? 'rgba(180,83,9,0.88)' : 'rgba(29,108,224,0.85)');
    lbl.scale.set(1.45, 0.38, 1);
    lbl.position.set(wp.x, (wp.z || 0) + 0.58, wp.y);
    lbl.userData.mapOverlay = true;
    fg.add(lbl);
  }

  return { root, floorGroups };
}

export function buildObstacleMesh(obs) {
  const group = new THREE.Group();
  const h = 1.05;
  const body = addBoxWithEdges(group, obs.w, h, obs.h, 0xf59e0b, 0.96, 0x1e293b);
  body.position.set(obs.x, (obs.z || 0) + h / 2, obs.y);

  const stripe = new THREE.Mesh(
    new THREE.BoxGeometry(obs.w * 0.85, 0.08, obs.h * 0.28),
    new THREE.MeshStandardMaterial({ color: 0xdc2626, roughness: 0.4 })
  );
  stripe.position.set(obs.x, (obs.z || 0) + h + 0.04, obs.y);
  group.add(stripe);

  const lbl = makeLabelSprite('临时障碍', 'rgba(220,38,38,0.92)');
  lbl.scale.set(1.9, 0.46, 1);
  lbl.position.set(obs.x, (obs.z || 0) + h + 0.5, obs.y);
  group.add(lbl);

  group.userData.floorIdx = obs.floor_idx ?? 0;
  return group;
}
