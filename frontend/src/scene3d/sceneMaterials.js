import * as THREE from 'three';

const FINISHES = {
  terrazzo: { meters: 1.2, roughness: 0.39, grain: 12, bumpScale: 0.0035, tiled: true },
  paint: { meters: 0.75, roughness: 0.84, grain: 5, bumpScale: 0.0025 },
  metal: { meters: 0.6, roughness: 0.45, grain: 8, bumpScale: 0.001, brushed: true },
  concrete: { meters: 1.8, roughness: 0.8, grain: 15, bumpScale: 0.006 },
  grass: { meters: 1.6, roughness: 0.9, grain: 26, bumpScale: 0.012 },
  glass: { meters: 1.2, roughness: 0.18, grain: 3, bumpScale: 0.00025 },
};

// A tile is shared by every mesh with this finish. Geometry UVs carry the physical scale.
export function createSceneTextures() {
  const finishes = {};
  for (const [name, finish] of Object.entries(FINISHES)) {
    const size = name === 'terrazzo' || name === 'concrete' ? 256 : 128;
    const canvases = Array.from({ length: 3 }, () => {
      const canvas = document.createElement('canvas');
      canvas.width = canvas.height = size;
      return canvas;
    });
    const contexts = canvases.map((canvas) => canvas.getContext('2d'));
    const images = contexts.map((ctx) => ctx.createImageData(size, size));
    let seed = 4217;
    for (let y = 0; y < size; y++) {
      for (let x = 0; x < size; x++) {
        seed = (Math.imul(1664525, seed) + 1013904223) >>> 0;
        const noise = seed / 4294967296 - 0.5;
        const mottling = Math.sin((x + y * 3) * 2 * Math.PI / size) * Math.cos(y * 8 * Math.PI / size);
        const grain = finish.brushed ? Math.sin(y * Math.PI / 4) * 0.3 + noise * 0.3 : noise;
        // P2-2：地面瓷砖缝线加深一档。贴图是灰度图，缝线灰度 168→148（朝 #94a3b8 方向），
        // 只动颜色贴图（第 0 通道）这一格，凹凸/粗糙度贴图不动，墙体颜色不动。
        const grout = finish.tiled && (x % (size / 2) < 2 || y % (size / 2) < 2);
        const aggregate = finish.tiled && noise > 0.45 ? 30 : 0;
        const values = [
          grout ? 148 : 239 + grain * finish.grain * 2 + mottling * finish.grain / 3 - aggregate,
          grout ? 103 : 139 + grain * 43 + mottling * 14 - aggregate,
          grout ? 211 : finish.roughness * 255 + grain * 24 + mottling * 8,
        ];
        const index = (y * size + x) * 4;
        for (let channel = 0; channel < images.length; channel++) {
          images[channel].data.fill(values[channel], index, index + 3);
          images[channel].data[index + 3] = 255;
        }
      }
    }
    const [map, bumpMap, roughnessMap] = canvases.map((canvas, i) => {
      contexts[i].putImageData(images[i], 0, 0);
      const texture = new THREE.CanvasTexture(canvas);
      texture.colorSpace = i === 0 ? THREE.SRGBColorSpace : THREE.NoColorSpace;
      texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
      texture.anisotropy = i === 0 ? 2 : 1;
      texture.userData.sceneShared = true;
      return texture;
    });
    finishes[name] = { meters: finish.meters, maps: { map, bumpMap, roughnessMap, bumpScale: finish.bumpScale } };
  }
  return finishes;
}

export function disposeSceneTextures(textures) {
  for (const { maps } of Object.values(textures)) {
    maps.map.dispose();
    maps.bumpMap.dispose();
    maps.roughnessMap.dispose();
  }
}

export function applyBoxFinish(mesh, finish, floorOrigin) {
  const { width, height, depth } = mesh.geometry.parameters;
  const uv = mesh.geometry.attributes.uv;
  const faceSizes = [
    [depth, height], [depth, height], [width, depth],
    [width, depth], [width, height], [width, height],
  ];
  mesh.geometry.groups.forEach(({ materialIndex }, face) => {
    const [w, h] = faceSizes[materialIndex];
    const alignFloor = floorOrigin && materialIndex === 2;
    const uOffset = alignFloor ? floorOrigin.x / finish.meters : 0;
    const vOffset = alignFloor ? -(floorOrigin.y + depth) / finish.meters : 0;
    for (let i = face * 4; i < face * 4 + 4; i++) {
      uv.setXY(i, uv.getX(i) * w / finish.meters + uOffset, uv.getY(i) * h / finish.meters + vOffset);
    }
  });
  mesh.material.setValues({ ...finish.maps, roughness: 1 });
  mesh.userData.tileMeters = finish.meters;
}
