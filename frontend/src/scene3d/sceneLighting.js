import * as THREE from 'three';

const INDOOR = {
  corridor_lab: { hemisphere: 0.36, sun: 1.22, fill: 0.18, exposure: 1.02, direction: [-0.42, 0.88, -0.41] },
  stairwell_2f: { hemisphere: 0.42, sun: 1.18, fill: 0.16, exposure: 1.04, direction: [-0.52, 0.9, 0.38] },
};
const OUTDOOR = {
  campus_mixed: { hemisphere: 0.64, sun: 1.55, fill: 0.12, exposure: 1.02, direction: [-0.54, 0.67, 0.44], fog: 0.016 },
  hybrid_building: { hemisphere: 0.54, sun: 1.38, fill: 0.16, exposure: 1.03, direction: [-0.50, 0.78, 0.46], fog: 0.014 },
};
const MAP_COLOR = new THREE.Color(0xf0f4f8);
const HORIZON = new THREE.Color(0xc4d4dc);
const ZENITH = new THREE.Color(0x668fbe);

export function createSceneLighting(scene) {
  const hemisphere = new THREE.HemisphereLight(0xfff8e9, 0x9cabc0);
  const sun = new THREE.DirectionalLight(0xfff2df);
  sun.castShadow = true;
  sun.shadow.bias = -0.00015;
  sun.shadow.normalBias = 0.018;
  const fill = new THREE.DirectionalLight(0xbfd4ef);
  fill.position.set(-22, 20, -18);
  const sky = new THREE.Mesh(new THREE.SphereGeometry(110, 24, 12), new THREE.ShaderMaterial({
    uniforms: {
      horizon: { value: HORIZON },
      zenith: { value: ZENITH },
      sunDirection: { value: new THREE.Vector3() },
    },
    vertexShader: `
      varying vec3 skyDirection;
      void main() {
        skyDirection = position;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
      }
    `,
    fragmentShader: `
      uniform vec3 horizon;
      uniform vec3 zenith;
      uniform vec3 sunDirection;
      varying vec3 skyDirection;
      void main() {
        vec3 ray = normalize(skyDirection);
        float elevation = max(ray.y, 0.0);
        float sun = max(dot(ray, sunDirection), 0.0);
        vec3 color = mix(horizon, zenith, pow(elevation, 0.56));
        color += vec3(1.0, 0.70, 0.40) * (0.13 * pow(sun, 14.0) + 1.2 * pow(sun, 420.0));
        gl_FragColor = vec4(color, 1.0);
        #include <tonemapping_fragment>
        #include <colorspace_fragment>
      }
    `,
    side: THREE.BackSide,
    depthWrite: false,
  }));
  sky.frustumCulled = false;
  sky.renderOrder = -10;
  sky.visible = false;
  const fog = new THREE.FogExp2(HORIZON, 0.02);
  scene.add(hemisphere, sun, sun.target, fill, sky);
  return { hemisphere, sun, fill, sky, fog };
}

export function fitSceneShadow(lighting, sceneData, minHeight, maxHeight) {
  const { sun, sky } = lighting;
  const { width, height, scene_id: sceneId } = sceneData;
  const profile = OUTDOOR[sceneId] ?? INDOOR[sceneId] ?? INDOOR.corridor_lab;
  const span = Math.hypot(width, height, maxHeight - minHeight);
  const direction = new THREE.Vector3(...profile.direction).normalize();
  sun.target.position.set(width / 2, (minHeight + maxHeight) / 2, height / 2);
  sun.position.copy(sun.target.position).addScaledVector(direction, span);
  sky.material.uniforms.sunDirection.value.copy(direction);

  const camera = sun.shadow.camera;
  camera.position.copy(sun.position);
  camera.lookAt(sun.target.position);
  camera.updateMatrixWorld();
  const bounds = new THREE.Box3();
  for (const x of [0, width]) {
    for (const y of [minHeight, maxHeight]) {
      for (const z of [0, height]) {
        bounds.expandByPoint(new THREE.Vector3(x, y, z).applyMatrix4(camera.matrixWorldInverse));
      }
    }
  }
  const margin = 0.8;
  camera.left = bounds.min.x - margin;
  camera.right = bounds.max.x + margin;
  camera.bottom = bounds.min.y - margin;
  camera.top = bounds.max.y + margin;
  camera.near = Math.max(0.1, -bounds.max.z - margin);
  camera.far = -bounds.min.z + margin;
  camera.updateProjectionMatrix();
}

export function applySceneLighting(scene, renderer, lighting, sceneId, mode) {
  const is2D = mode === '2D';
  const outdoor = OUTDOOR[sceneId];
  const profile = outdoor ?? INDOOR[sceneId] ?? INDOOR.corridor_lab;
  lighting.hemisphere.intensity = is2D ? 0.85 : profile.hemisphere;
  lighting.sun.intensity = is2D ? 0.8 : profile.sun;
  lighting.fill.intensity = is2D ? 0.26 : profile.fill;
  scene.environmentIntensity = is2D ? 0.6 : outdoor ? 0.65 : 0.54;
  renderer.toneMappingExposure = is2D ? 1.06 : profile.exposure;
  scene.background = MAP_COLOR;
  lighting.sky.visible = Boolean(outdoor) && !is2D;
  // Overview cameras sit much farther away than an observe camera close to the robot.
  lighting.fog.density = (outdoor?.fog ?? 0) * (mode === 'OBSERVE' ? 0.55 : 0.38);
  scene.fog = lighting.sky.visible ? lighting.fog : null;
  renderer.shadowMap.enabled = !is2D;
  renderer.shadowMap.needsUpdate = true;
}
