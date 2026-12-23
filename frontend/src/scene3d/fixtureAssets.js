export const BENCH_WOOD = { color: 0xb3a38d, roughness: 0.72 };
export const BENCH_FRAME = { color: 0x38454a, roughness: 0.72 };

// Same original four-legged bench, with scene-specific dimensions.
export function drawWorkbench(part, x, y, z, width, depth, height) {
  part('wood', x, y + height - .04, z, width, .08, depth);
  for (const side of [-1, 1]) {
    for (const end of [-1, 1]) {
      part('frame', x + side * (width / 2 - .08), y + (height - .08) / 2,
        z + end * (depth / 2 - .07), .054, height - .08, .054);
    }
  }
}

// Warehouse rack structure used for both the installed rows and the short RF sample.
export function drawStorageRack(part, length, depth, height) {
  const bays = Math.max(1, Math.round(length / 1.22));
  for (const face of [-1, 1]) {
    const z = face * (depth / 2 - .034);
    for (let i = 0; i <= bays; i++) {
      const x = -.5 * length + .04 + (length - .08) * i / bays;
      part('frame', x, height / 2, z, .07, height, .068);
      part('guard', x, .15, z, .08, .28, .071);
    }
    for (const fraction of [.20, .48, .77]) {
      part('shelf', 0, height * fraction, z, length, .064, .062);
    }
  }
  for (const fraction of [.20, .48, .77]) {
    part('shelf', 0, height * fraction - .045, 0, length - .08, .028, depth - .09);
  }
}
