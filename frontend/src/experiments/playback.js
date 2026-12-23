const MOVING_BETWEEN_STAGES = new Set(['S02-01', 'S02-02', 'S02-03']);

export function createPresentation(data) {
  const { frames, id } = data;
  let offset = 0;
  const switchStarts = [];
  const scans = [];
  const stageStarts = [];
  let scan = null;
  const times = frames.map((frame, i) => {
    const previous = frames[i - 1];
    if (previous && frame.stage !== previous.stage) {
      offset += MOVING_BETWEEN_STAGES.has(id) ? 0.85 : 0.025;
      if (data.stages[previous.stage].name === '切换状态') offset += 0.85;
    }
    const time = frame.time + offset;
    stageStarts[frame.stage] ??= time;
    if (frame.stage !== previous?.stage) scan = null;
    if (frame.scan_states?.length && (!scan || time - scan.time >= 2)) {
      scan = { time, states: frame.scan_states };
    }
    scans.push(scan);
    switchStarts.push(Number.isInteger(frame.state) && previous?.state !== frame.state
      ? time : switchStarts[i - 1] ?? -Infinity);
    return time;
  });
  const end = times.at(-1) ?? 0;
  return { times, end, switchStarts, scans, stageStarts, rate: Math.max(1, end / 150) };
}

export function presentationIndex(times, time) {
  let lo = 0, hi = times.length - 1;
  while (lo < hi) {
    const mid = Math.ceil((lo + hi) / 2);
    if (times[mid] <= time) lo = mid;
    else hi = mid - 1;
  }
  return lo;
}

const mix = (a, b, t) => a + (b - a) * t;
const mixAngle = (a, b, t) => a + ((((b - a) % 360) + 540) % 360 - 180) * t;

export function presentationSample(data, presentation, time, seekIndex = null) {
  const { times, switchStarts, scans, rate } = presentation;
  const index = seekIndex ?? presentationIndex(times, time);
  const first = data.frames[index];
  const next = data.frames[index + 1];
  let frame = first;
  if (next && times[index + 1] > times[index]
      && (first.stage === next.stage || MOVING_BETWEEN_STAGES.has(data.id))) {
    let mixBy = Math.min(1, Math.max(0, (time - times[index]) / (times[index + 1] - times[index])));
    if (first.stage !== next.stage) mixBy *= mixBy * (3 - 2 * mixBy);
    const point = (key) => first[key] && next[key] && first[key][4] === next[key][4]
      ? [...first[key].slice(0, 4).map((v, i) => mix(v, next[key][i], mixBy)), first[key][4]]
      : first[key];
    const actors = first.actors && next.actors ? Object.fromEntries(Object.entries(first.actors).map(([key, actor]) => [
      key, { ...actor, yaw: mixAngle(actor.yaw, next.actors[key].yaw, mixBy),
        pitch: mix(actor.pitch ?? 0, next.actors[key].pitch ?? 0, mixBy),
        speed: mix(actor.speed, next.actors[key].speed, mixBy) },
    ])) : first.actors;
    frame = {
      ...first, a: point('a'), b: point('b'), r: point('r'), actors,
      angle: mixAngle(first.angle ?? 0, next.angle ?? 0, mixBy),
      yaw: mixAngle(first.yaw ?? 0, next.yaw ?? 0, mixBy),
      tilt: mix(first.tilt ?? 0, next.tilt ?? 0, mixBy),
      rx_pitch_error: mix(first.rx_pitch_error ?? 0, next.rx_pitch_error ?? 0, mixBy),
    };
  }
  const age = (time - switchStarts[index]) / rate;
  const timing = data.antenna_timing;
  const switchingMs = data.id === 'S01-03' ? first.values[0] : timing?.switch_ms;
  const settleMs = data.id === 'S01-03' ? first.values[1] : timing?.settle_ms;
  const change = Math.max(0.23, (switchingMs ?? 30) / 1000);
  const settle = Math.max(0.32, (settleMs ?? 15) / 1000);
  const phase = Number.isInteger(first.state)
    ? age < change ? '切换中' : age < change + settle ? '等待稳定' : '稳定'
    : null;
  const scan = scans[index];
  const progress = scan ? (time - scan.time) / (0.55 * rate) : 1;
  if (progress >= 0 && progress < 1) {
    return { index, frame, phase: '扫描候选', arrayState: scan.states[Math.floor(progress * scan.states.length)] };
  }
  const relayHop = first.r ? Math.floor(Math.max(0, time - presentation.stageStarts[first.stage]) / (0.85 * rate)) % 2 : null;
  return { index, frame, phase, arrayState: first.state, relayHop };
}

export function playbackTime(clock, now) {
  if (!clock) return 0;
  return Math.min(clock.presentation.end, clock.position + (clock.startedAt === null ? 0
    : Math.max(0, now - clock.startedAt) * clock.speed * clock.presentation.rate / 1000));
}
