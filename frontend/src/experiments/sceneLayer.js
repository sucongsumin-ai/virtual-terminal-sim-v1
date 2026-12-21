import * as THREE from 'three';
import { createSurveyRadio, disposeGroup } from '../scene3d/sceneBuilder';

const roles = { a: 'tx', b: 'rx', r: 'relay' };
const colors = { a: 0x1d6ce0, b: 0xc2410c, r: 0x008870 };

function terminalId(key, frame) {
  const kind = frame[key]?.[4];
  if (kind === '狗') return 'dog_01';
  if (kind !== '车') return null;
  return key === 'b' && frame.a[4] === '车' ? 'ugv_02' : 'ugv_01';
}

function sameStagePoint(data, index, key, frame) {
  const other = data.frames[index];
  return other?.stage === frame.stage ? other[key] || frame[key] : frame[key];
}

export function experimentFrame(data, index, playing, liveTerminals) {
  const frame = data?.frames[index];
  if (!frame) return null;
  const terminals = {};
  const endpoints = [];
  for (const key of Object.keys(roles)) {
    const point = frame[key];
    if (!point) continue;
    const [x, y, z, height] = point;
    const peer = key === 'a' ? frame.r || frame.b : key === 'r' ? frame.b : frame.r || frame.a;
    const angle = Math.atan2(peer[1] - y, peer[0] - x);
    const steerEndpoint = data.id === 'S05-01' ? 'b' : 'a';
    const heading = angle + (key === steerEndpoint ? THREE.MathUtils.degToRad(frame.angle || 0) : 0);
    const pitch = Math.atan2(peer[2] + peer[3] - z - height, Math.hypot(peer[1] - y, peer[0] - x));
    const id = terminalId(key, frame);
    endpoints.push({ key, id, role: roles[key], point, heading });
    if (!id) continue;
    const before = sameStagePoint(data, index - 1, key, frame);
    const after = sameStagePoint(data, index + 1, key, frame);
    const dx = after[0] - before[0], dy = after[1] - before[1];
    const moving = Math.hypot(dx, dy, after[2] - before[2]) > 1e-6;
    const yaw = (moving ? THREE.MathUtils.radToDeg(Math.atan2(dy, dx)) : 0) + (key === 'a' ? frame.yaw || 0 : 0);
    const posture = frame.crouch ? 'CROUCH' : moving ? (data.id === 'S04-04' ? 'CLIMB_STAIRS' : 'WALK') :
      frame.tilt ? 'TILT_15' : 'STAND';
    const taskState = index === data.frames.length - 1 ? 'COMPLETED'
      : playing ? (moving ? 'MOVING' : 'DWELLING')
      : index === 0 ? 'IDLE' : 'PAUSED';
    terminals[id] = {
      terminal_id: id,
      scene_id: data.scene,
      pose: { x, y, z, yaw, roll: 0, pitch: id === 'dog_01' ? frame.tilt || 0 : 0 },
      task_state: taskState,
      speed_mps: taskState === 'MOVING' ? data.config.speed || 1 : 0,
      battery_pct: liveTerminals?.[id]?.battery_pct ?? null,
      extra: {
        lift_height: height, gimbal_yaw: THREE.MathUtils.radToDeg(heading) - yaw,
        gimbal_pitch: THREE.MathUtils.radToDeg(pitch), posture,
      },
    };
  }
  return { frame, index, endpoints, terminals };
}

export function createExperimentLayer(root, data) {
  const stations = new Map();
  for (const [key, role] of Object.entries(roles)) {
    const frame = data.frames.find(f => f[key]);
    if (!frame || frame[key][4] === '车') continue;
    const names = { a: '发射', b: '接收', r: '中继' };
    const station = createSurveyRadio({
      text: names[key] + ' · B210', role,
      stand: frame[key][4] !== '狗',
      labelSize: data.scene === 'open_range' ? 5 : 1.42,
    });
    station.root.visible = false;
    root.add(station.root);
    stations.set(key, station);
  }
  const beamGeo = new THREE.BufferGeometry();
  beamGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(9), 3));
  const beam = new THREE.Line(beamGeo, new THREE.LineBasicMaterial({ color: 0x009984, transparent: true, opacity: .88, depthTest: false }));
  beam.frustumCulled = false;
  beam.renderOrder = 8;
  root.add(beam);

  const trails = [];
  if (data.config.speed) {
    for (const key of ['a', 'b']) {
      const points = data.frames.map(f => new THREE.Vector3(f[key][0], f[key][2] + .08, f[key][1]));
      const material = new THREE.LineBasicMaterial({ color: colors[key], opacity: .65, transparent: true });
      const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), material);
      root.add(line);
      trails.push(line);
    }
  }
  const marks = data.frames.flatMap((f, i) => {
    if (!f.mark) return [];
    const color = f.values[1] >= data.config.threshold ? 0x00aa7b : 0xef533c;
    const mark = new THREE.Mesh(new THREE.CircleGeometry(Math.min(.7, data.config.spacing / 2), 16),
      new THREE.MeshBasicMaterial({ color }));
    mark.position.set(f.b[0], f.b[2] + .11, f.b[1]);
    mark.rotation.x = -Math.PI / 2;
    root.add(mark);
    return [{ mark, index: i, run: data.stages[f.stage].run }];
  });
  const panel = data.id === 'S02-04'
    ? new THREE.Mesh(new THREE.BoxGeometry(.15, 2.6, 2.4), new THREE.MeshStandardMaterial())
    : null;
  if (panel) {
    panel.position.set(7.5, 1.3, 5);
    root.add(panel);
  }
  const pos = new THREE.Vector3();
  let previousIndex = -1;
  return {
    update(view, models, observe) {
      root.visible = Boolean(view);
      if (!view) return;
      const { frame, endpoints, index } = view;
      for (const station of stations.values()) station.root.visible = false;
      const ordered = [endpoints[0], endpoints[2] || endpoints[1], endpoints[1]];
      ordered.forEach(({ key, id, point, heading }, i) => {
        const [x, y, z, height] = point;
        pos.set(x, z + height, y);
        const anchor = models[id]?.beamAnchor;
        if (anchor) anchor.getWorldPosition(pos);
        const radio = stations.get(key);
        if (radio) {
          radio.root.visible = true;
          radio.root.position.set(x, z, y);
          radio.setPose(height, heading);
          radio.label.visible = !observe;
        }
        beamGeo.attributes.position.setXYZ(i, pos.x, pos.y, pos.z);
      });
      beamGeo.attributes.position.needsUpdate = true;
      if (index === previousIndex) return;
      previousIndex = index;
      beam.material.color.setHex(frame.loss > 0 ? 0xe25028 : 0x009984);
      if (panel) {
        panel.visible = Boolean(frame.panel);
        panel.material.color.setHex([0, 0x77c9ea, 0x9c968d, 0xc79253][frame.panel || 0]);
      }
      const { start, run } = data.stages[frame.stage];
      trails.forEach(line => line.geometry.setDrawRange(start, index - start + 1));
      marks.forEach(({ mark, index: sampleIndex, run: sampleRun }) => {
        mark.visible = index >= sampleIndex && sampleRun === run;
      });
    },
    dispose() { disposeGroup(root); },
  };
}
