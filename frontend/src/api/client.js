const API_BASE = '/api/v1';

// 第 7 步历史回放只读隔离：回放期间拦截一切控制命令（非 GET），
// 回放本身只读 GET，不改变实时仿真状态。
let replayReadonly = false;
// 控制请求需先收到有效遥测；断线/超时后只允许检查及读取历史。
let telemetryOnline = false;
export function setTelemetryOnline(value) { telemetryOnline = Boolean(value); }
export function setReplayReadonly(value) { replayReadonly = Boolean(value); }
export function isReplayReadonly() { return replayReadonly; }

async function request(path, { signal, timeoutMs = 10000, ...options } = {}) {
  if (replayReadonly && options.method && options.method !== 'GET') {
    throw new Error('历史回放中（只读）：不发控制命令，请先退出回放回到实时');
  }
  if (!telemetryOnline && options.method && options.method !== 'GET') {
    throw new Error('遥测未就绪，暂不发送控制命令');
  }
  const timeout = AbortSignal.timeout(timeoutMs);
  const requestSignal = signal ? AbortSignal.any([signal, timeout]) : timeout;
  let res, data;
  try {
    res = await fetch(`${API_BASE}${path}`, {
      headers: { 'Content-Type': 'application/json' },
      ...options,
      signal: requestSignal,
    });
    data = await res.json().catch(() => ({}));
    requestSignal.throwIfAborted();
  } catch (error) {
    if (timeout.aborted && !signal?.aborted) throw new Error('请求超时，请刷新状态后再操作');
    throw error;
  }
  if (!res.ok) {
    const detail = data.detail || data;
    const err = new Error(detail?.message || detail || `HTTP ${res.status}`);
    err.code = detail?.code || `HTTP_${res.status}`;
    err.detail = detail;
    err.status = res.status;
    throw err;
  }
  return data;
}

async function runExperiment(payload) {
  const timeoutMs = 35000;
  const signal = AbortSignal.timeout(timeoutMs);
  const accepted = await request('/experiment-runs', { method: 'POST', body: JSON.stringify(payload), signal });
  const url = '/experiment-runs/' + encodeURIComponent(accepted.task_id);
  while (!signal.aborted) {
    const run = await request(url, { signal });
    if (run.state === 'COMPLETED') return request(url + '/replay', { signal, timeoutMs });
    if (run.state === 'FAILED' || run.state === 'CANCELLED') {
      throw new Error(run.error || '通信实验未完成');
    }
    await new Promise((resolve) => setTimeout(resolve, 200));
  }
  throw new Error('实验查询超时');
}

export const api = {
  probe: (id,serial,channel)=>request('/lab/devices/'+id+'/probe',{method:'POST',body:JSON.stringify({serial,channel}),timeoutMs:20000}),
  devices: () => request('/lab/devices'),
  saveDevice: (id,values,revision) => request('/lab/devices/'+id,{method:'PUT',body:JSON.stringify({values,revision})}),
  runExperiment,
  latest: (id) => request('/lab/'+id+'/latest',{timeoutMs:1500}),
  survey: (id, data) => request(`/scenes/${id}/survey`, { method: 'POST', body: JSON.stringify(data) }),
  getScenes: () => request('/scenes'),
  getScene: (sceneId) => request(`/scenes/${sceneId}`),
  getState: () => request('/state'),
  startCollection: (payload) => request('/collection', { method: 'POST', body: JSON.stringify(payload) }),
  cancelCollection: (run_id) => request('/collection/cancel', { method: 'POST', body: JSON.stringify({ run_id }) }),
  startDualAlignDemo: (scene_id) => request('/demo/dual-align', { method: 'POST', body: JSON.stringify({ scene_id }) }),
  cancelDualAlignDemo: (demo_id) => request('/demo/dual-align/cancel', { method: 'POST', body: JSON.stringify({ demo_id }) }),
  startLinkCompare: () => request('/link-compare', { method: 'POST' }),
  cancelLinkCompare: () => request('/link-compare/cancel', { method: 'POST' }),
  // 覆盖热力图网格（后端逐格算 SNR，前端只着色，不重复链路公式）。
  getHeatmap: (stepM = 1.0, mastM = 2.2) =>
    request(`/link-heatmap?step_m=${stepM}&mast_m=${mastM}`, { timeoutMs: 30000 }),
  setAutoMastMode: (mode, config = undefined) =>
    request('/auto-mast/mode', {
      method: 'POST',
      body: JSON.stringify(config ? { mode, config } : { mode }),
    }),
  getRuns: (filters, signal) => request('/runs?' + new URLSearchParams(
    Object.entries(filters).filter(([, value]) => value !== '')
  ).toString(), { signal }),
  getRun: (id, signal) => request('/runs/' + encodeURIComponent(id), { signal }),
  getReplay: (id, signal) => request('/runs/' + encodeURIComponent(id) + '/replay', { signal, timeoutMs: 30000 }),
  buildExperiment: (payload) => request('/experiments/build', { method: 'POST', body: JSON.stringify(payload) }),
  startExperiment: (payload) => request('/experiments', { method: 'POST', body: JSON.stringify(payload) }),
  getExperiments: (signal) => request('/experiments', { signal }),
  resumeExperiment: (id) => request('/experiments/' + encodeURIComponent(id) + '/resume', { method: 'POST' }),
  cancelExperiment: () => request('/experiments/cancel', { method: 'POST' }),
  exportExperiment: (id, format) => API_BASE + '/experiments/' + encodeURIComponent(id) + '/export?format=' + format,
  exportRun: (id, format) => API_BASE + '/runs/' + encodeURIComponent(id) + '/export?format=' + format,
  setAlignment: (alignment_mode) =>
    request('/sim/alignment', { method: 'POST', body: JSON.stringify({ alignment_mode }) }),
  dispatchTask: (terminalId, payload) =>
    request(`/terminals/${terminalId}/tasks`, {
      method: 'POST',
      body: JSON.stringify(payload),
    }),
  sendCommand: (terminalId, command, sceneId = undefined) =>
    request(`/terminals/${terminalId}/command`, {
      method: 'POST',
      body: JSON.stringify(sceneId ? { command, scene_id: sceneId } : { command }),
    }),
  controlGimbal: (terminalId, payload) =>
    request(`/terminals/${terminalId}/gimbal`, {
      method: 'POST',
      body: JSON.stringify(payload),
    }),
  dispatchCoopTask: (payload) =>
    request('/coop/tasks', {
      method: 'POST',
      body: JSON.stringify(payload),
    }),
  sendCoopCommand: (command) =>
    request('/coop/command', {
      method: 'POST',
      body: JSON.stringify({ command }),
    }),
  setSpeed: (speedMultiplier) =>
    request('/sim/speed', {
      method: 'POST',
      body: JSON.stringify({ speed_multiplier: speedMultiplier }),
    }),
  // 电量档位切换（方案 §2.4）：demo=演示加速（默认），realistic=真实功率模型。
  setBatteryProfile: (batteryProfile) =>
    request('/sim/battery-profile', {
      method: 'POST',
      body: JSON.stringify({ battery_profile: batteryProfile }),
    }),
  resetSim: () => request('/sim/reset', { method: 'POST' }),
  injectObstacle: (payload) =>
    request('/sim/faults/obstacle', {
      method: 'POST',
      body: JSON.stringify(payload),
    }),
  injectLowBattery: (terminalId, batteryPct = 18.0) =>
    request('/sim/faults/low-battery', {
      method: 'POST',
      body: JSON.stringify({ terminal_id: terminalId, battery_pct: batteryPct }),
    }),
  injectLocLoss: (terminalId, message = '定位信号丢失（模拟故障）') =>
    request('/sim/faults/loc-loss', {
      method: 'POST',
      body: JSON.stringify({ terminal_id: terminalId, message }),
    }),
};

export function createTelemetrySocket(onMessage, onStatus) {
  let ws = null;
  let closed = false;
  let retryTimer = null;

  const connect = () => {
    if (closed) return;
    const proto = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
    const url = `${proto}//${window.location.host}/ws/telemetry`;
    ws = new WebSocket(url);
    ws.onopen = () => onStatus?.(true);
    ws.onmessage = (evt) => {
      try {
        onMessage(JSON.parse(evt.data));
      } catch {
        // ignore malformed packet
      }
    };
    ws.onclose = () => {
      onStatus?.(false);
      if (!closed) {
        retryTimer = setTimeout(connect, 1200);
      }
    };
    ws.onerror = () => ws?.close();
  };

  connect();
  return () => {
    closed = true;
    clearTimeout(retryTimer);
    ws?.close();
  };
}
