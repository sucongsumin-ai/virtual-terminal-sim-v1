const API_BASE = '/api/v1';

async function request(path, options = {}) {
  const res = await fetch(`${API_BASE}${path}`, {
    headers: { 'Content-Type': 'application/json' },
    ...options,
  });
  const data = await res.json().catch(() => ({}));
  if (!res.ok) {
    const detail = data.detail || data;
    const err = new Error(detail?.message || detail || `HTTP ${res.status}`);
    err.code = detail?.code || `HTTP_${res.status}`;
    err.detail = detail;
    throw err;
  }
  return data;
}

export const api = {
  getScenes: () => request('/scenes'),
  getScene: (sceneId) => request(`/scenes/${sceneId}`),
  getState: () => request('/state'),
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
