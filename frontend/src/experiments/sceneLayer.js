import * as THREE from 'three';
import { buildObstacleMesh, createMaterialSamples, createSurveyRadio, disposeGroup, waypointRingGeometry } from '../scene3d/sceneBuilder';
import { playbackTime, presentationSample } from './playback.js';

const roles = { a: 'tx', b: 'rx', r: 'relay' };
const colors = { a: 0x1d6ce0, b: 0xc2410c, r: 0x008870 };
const degrees = THREE.MathUtils.radToDeg;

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

export function experimentFrame(data, index, playing, liveTerminals, sample) {
  const frame = sample?.frame ?? data?.frames[index];
  if (!frame) return null;
  const terminals = {};
  const endpoints = [];
  for (const key of Object.keys(roles)) {
    const point = frame[key];
    if (!point) continue;
    const [x, y, z, height] = point;
    const peer = key === 'a' ? frame.r || frame.b : key === 'r' ? frame.b : frame.r || frame.a;
    const horizontal = Math.hypot(peer[1] - y, peer[0] - x);
    const angle = Math.atan2(peer[1] - y, peer[0] - x);
    const steerEndpoint = data.id === 'S05-01' ? 'b' : 'a';
    const heading = angle + (key === steerEndpoint ? THREE.MathUtils.degToRad(frame.angle || 0) : 0);
    const pitch = Math.atan2(peer[2] + peer[3] - z - height, horizontal) +
      (key === 'b' ? THREE.MathUtils.degToRad(frame.rx_pitch_error ?? 0) : 0);
    const id = terminalId(key, frame);
    endpoints.push({ key, id, role: roles[key], point, heading, pitch });
    if (!id) continue;
    const raw = data.frames[index];
    const before = sameStagePoint(data, index - 1, key, raw);
    const after = sameStagePoint(data, index + 1, key, raw);
    const dx = after[0] - before[0], dy = after[1] - before[1];
    const actor = frame.actors?.[key];
    const moving = (actor?.speed ?? Math.hypot(dx, dy, after[2] - before[2])) > 1e-6
      || Math.hypot(x - raw[key][0], y - raw[key][1]) > 0.001;
    const yaw = actor?.yaw ?? ((moving ? degrees(Math.atan2(dy || y - raw[key][1], dx || x - raw[key][0])) : 0)
      + (key === 'a' ? frame.yaw || 0 : 0));
    const climbing = actor?.climbing ?? (data.id === 'S04-04' && Math.abs(after[2] - before[2]) > 1e-5);
    const posture = frame.crouch ? 'CROUCH' : moving ? (climbing ? 'CLIMB_STAIRS' : 'WALK') :
      frame.tilt ? 'TILT_15' : 'STAND';
    const taskState = index === data.frames.length - 1 ? (frame.mission_outcome === 'FAILED' ? 'ERROR' : 'COMPLETED')
      : playing ? (moving ? 'MOVING' : 'DWELLING')
      : index === 0 ? 'IDLE' : 'PAUSED';
    terminals[id] = {
      terminal_id: id,
      scene_id: data.scene,
      floor_idx: actor?.floor,
      mission_target: actor?.target,
      pose: { x, y, z, yaw, roll: 0, pitch: actor?.pitch ?? (id === 'dog_01' ? -(frame.tilt || 0) : 0) },
      task_state: taskState,
      speed_mps: taskState === 'MOVING' ? actor?.speed ?? (data.config.speed || 1) : 0,
      battery_pct: actor?.battery ?? liveTerminals?.[id]?.battery_pct ?? null,
      extra: {
        lift_height: height, gimbal_yaw: degrees(heading) - yaw,
        gimbal_pitch: degrees(pitch) - (actor?.pitch ?? 0), posture, series_pose: true,
      },
    };
  }
  // Runs saved before topology was included still use the shared viewport beam.
  const links = frame.links ?? (frame.r
    ? [{ tx: 'a', rx: 'r' }, { tx: 'r', rx: 'b' }] : [{ tx: 'a', rx: 'b' }])
    .map(link => ({ ...link, los_status: frame.loss > 0 ? 'NLoS' : 'LoS', snr_db: frame.quality }));
  return { frame, index, endpoints, terminals, links,
    antennaPhase: sample?.phase, arrayState: sample?.arrayState ?? frame.state, relayHop: sample?.relayHop };
}

export function renderExperiment(clock, now, playing, liveTerminals) {
  if (!clock) return null;
  const { data, presentation } = clock;
  const sample = presentationSample(data, presentation, playbackTime(clock, now),
    clock.startedAt === null && !playing ? clock.index : null);
  return experimentFrame(data, sample.index, playing, liveTerminals, sample);
}

function createCoverageMarks(root, data) {
  const runs = new Map();
  data.frames.forEach((f, index) => {
    if (!f.mark) return;
    const { run } = data.stages[f.stage];
    if (!runs.has(run)) runs.set(run, []);
    runs.get(run).push({ f, index });
  });
  if (!runs.size) return [];
  const shape = waypointRingGeometry(Math.min(1.75, data.config.spacing / .8)).rotateX(-Math.PI / 2);
  const material = new THREE.MeshBasicMaterial({ side: THREE.DoubleSide });
  const transform = new THREE.Matrix4();
  return [...runs].map(([run, points]) => {
    const mesh = new THREE.InstancedMesh(shape, material, points.length);
    points.forEach(({ f }, i) => {
      mesh.setMatrixAt(i, transform.makeTranslation(f.b[0], f.b[2] + .11, f.b[1]));
      mesh.setColorAt(i, new THREE.Color(f.values[1] >= data.config.threshold ? 0x00aa7b : 0xef533c));
    });
    mesh.count = 0;
    mesh.frustumCulled = false;
    root.add(mesh);
    return { run, mesh, points, cursor: 0 };
  });
}

export function createExperimentLayer(root, data, { surveyStations, textures }) {
  const stations = new Map();
  const borrowed = new Map();
  for (const station of surveyStations) station.root.visible = false;
  for (const [key, role] of Object.entries(roles)) {
    const frame = data.frames.find(f => f[key]);
    if (!frame || frame[key][4] === '车') continue;
    const existing = frame[key][4] === '架' && surveyStations.find(station =>
      !borrowed.has(station)
      && station.point.every((value, i) => Math.abs(value - frame[key][i]) < .02));
    if (existing) {
      borrowed.set(existing, existing.root.parent);
      root.add(existing.root);
      existing.setExperimentMode(true);
      existing.setRole(role);
      stations.set(key, existing);
      continue;
    }
    const names = { a: '发射', b: '接收', r: '中继' };
    const station = createSurveyRadio({
      text: names[key] + ' · B210', role,
      stand: frame[key][4] !== '狗',
      labelSize: data.scene === 'open_range' ? 3.25 : 1.42,
    });
    station.root.visible = false;
    root.add(station.root);
    stations.set(key, station);
  }
  const trails = [];
  if (data.config.speed) {
    for (const key of ['a', 'b']) {
      const positions = new Float32Array(data.frames.length * 3);
      data.frames.forEach((frame, i) => {
        const [x, y, z] = frame[key];
        positions.set([x, z + .08, y], i * 3);
      });
      const material = new THREE.LineBasicMaterial({ color: colors[key], opacity: .65, transparent: true });
      const geometry = new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(positions, 3));
      const line = new THREE.Line(geometry, material);
      root.add(line);
      trails.push(line);
    }
  }
  const marks = createCoverageMarks(root, data);
  const samples = data.id === 'S02-04' ? createMaterialSamples(root, textures) : null;
  const missionObstacles = new Map();
  const trailStarts = data.mission_runs ? data.frames.reduce((starts, frame, i) => {
    const previous = data.frames[i - 1];
    const nextTrial = !previous || ['a', 'b'].some(key =>
      Math.hypot(...frame[key].slice(0, 3).map((value, axis) => value - previous[key][axis])) > .5)
      && previous.stage !== frame.stage;
    starts.push(nextTrial ? i : starts[i - 1]);
    return starts;
  }, []) : null;
  let previousIndex = -1, previousAntennaKey = null;
  const mount = new THREE.Vector3();
  return {
    anchor(endpoint, models) {
      return models[endpoint.id]?.beamAnchor ?? stations.get(endpoint.key)?.beamAnchor;
    },
    update(view, models, observe) {
      root.visible = Boolean(view);
      if (!view) return;
      const { frame, endpoints, index, antennaPhase, arrayState } = view;
      for (const { key, id, role, point, heading, pitch } of endpoints) {
        const station = stations.get(key);
        const model = models[id];
        if (station) {
          station.root.visible = true;
          if (model?.payloadMount) {
            model.payloadMount.getWorldPosition(mount);
            station.root.position.set(mount.x, point[2], mount.z);
            station.setPose(point[3], heading, pitch, mount.y - point[2]);
          } else {
            station.root.position.set(point[0], point[2], point[1]);
            station.setPose(point[3], heading, pitch);
          }
          station.label.visible = !observe && !id;
        }
        if (model?.beamAnchor) {
          model.beamAnchor.parent.userData.device = 'ant_' + role;
          model.root.getObjectByName('USRP_B210').userData.device = role;
        }
      }
      for (const [key, radio] of stations) if (!frame[key]) radio.root.visible = false;
      const stateKey = `${arrayState ?? ''}:${antennaPhase ?? ''}`;
      if (previousAntennaKey !== stateKey) {
        previousAntennaKey = stateKey;
        const model = models[endpoints.find(endpoint => endpoint.key === 'b')?.id];
        (model?.setArrayState ?? stations.get('b')?.setArrayState)?.(arrayState, antennaPhase);
      }
      if (index === previousIndex) return;
      previousIndex = index;
      samples?.select(frame.panel);
      const { start, run } = data.stages[frame.stage];
      const trailStart = trailStarts?.[index] ?? start;
      trails.forEach(line => line.geometry.setDrawRange(trailStart, index - trailStart + 1));
      const activeObstacles = new Set();
      for (const obstacle of frame.mission_obstacles ?? []) {
        activeObstacles.add(obstacle.id);
        if (!missionObstacles.has(obstacle.id)) {
          const asset = buildObstacleMesh(obstacle);
          missionObstacles.set(obstacle.id, asset);
          root.add(asset);
        }
      }
      for (const [id, asset] of missionObstacles) asset.visible = activeObstacles.has(id);
      for (const track of marks) {
        track.mesh.visible = track.run === run;
        if (!track.mesh.visible) continue;
        while (track.cursor > 0 && track.points[track.cursor - 1].index > index) track.cursor--;
        while (track.points[track.cursor]?.index <= index) track.cursor++;
        track.mesh.count = track.cursor;
      }
    },
    dispose(models) {
      for (const [id, model] of Object.entries(models)) {
        model.setArrayState?.(null);
        if (!model.beamAnchor) continue;
        const role = id === 'ugv_01' ? 'tx' : 'rx';
        model.beamAnchor.parent.userData.device = 'ant_' + role;
        model.root.getObjectByName('USRP_B210').userData.device = role;
      }
      for (const [station, parent] of borrowed) {
        const [x, y, z] = station.point;
        parent.add(station.root);
        station.root.position.set(x, z, y);
        station.setExperimentMode(false);
        station.setPose(1.2);
        station.setRole(undefined);
        station.setArrayState?.(null);
        station.label.visible = true;
      }
      for (const station of surveyStations) station.root.visible = true;
      disposeGroup(root);
    },
  };
}
