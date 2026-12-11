const API_BASE = '/api/v1';

async function request(path, { signal, ...options } = {}) {
  const timeout = AbortSignal.timeout(10000);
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

export const api = {
  getScenes: () => request('/scenes'),
  getScene: (sceneId) => request(`/scenes/${sceneId}`),
  getState: () => request('/state'),
  startCollection: (payload) => request('/collection', { method: 'POST', body: JSON.stringify(payload) }),
  cancelCollection: (run_id) => request('/collection/cancel', { method: 'POST', body: JSON.stringify({ run_id }) }),
  startDualAlignDemo: (scene_id) => request('/demo/dual-align', { method: 'POST', body: JSON.stringify({ scene_id }) }),
  cancelDualAlignDemo: (demo_id) => request('/demo/dual-align/cancel', { method: 'POST', body: JSON.stringify({ demo_id }) }),
  startLinkCompare: () => request('/link-compare', { method: 'POST' }),
  cancelLinkCompare: () => request('/link-compare/cancel', { method: 'POST' }),
  getRuns: (filters, signal) => request('/runs?' + new URLSearchParams(
    Object.entries(filters).filter(([, value]) => value !== '')
  ).toString(), { signal }),
  getRun: (id, signal) => request('/runs/' + encodeURIComponent(id), { signal }),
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
