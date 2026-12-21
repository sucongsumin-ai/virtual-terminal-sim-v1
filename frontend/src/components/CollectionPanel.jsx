import React, { useState } from 'react';
import { api } from '../api/client';

export const RUN_STATES = {
  AUTH_PENDING: '等待授权', REJECTED: '授权拒绝', RUNNING: '运行中', PLANNING: '规划中',
  LOWERING: '降杆中', MOVING: '移动中', ALIGNING: '对齐中', COLLECTING: '采集中', NEXT_POINT: '切换点位',
  COMPLETED: '已完成', CANCELLED: '已取消', FAILED: '失败', DECISION: '决策事件',
};
const cars = ['ugv_01', 'ugv_02'];
const emptyPair = () => ({ ugv_01: '', ugv_02: '' });

export function CollectionPanel({ readOnly, pairUnavailable, scene, collection, onUpdate, onResync }) {
  const [mode, setMode] = useState('stationary');
  const [scheme, setScheme] = useState('preset');
  const custom = scheme === 'custom';
  const [speed, setSpeed] = useState(1.5);
  const [points, setPoints] = useState([emptyPair(), emptyPair()]);
  const [settings, setSettings] = useState({ height1: 0.8, height2: 0.8, threshold: 2, dwell: 3, hz: 5 });
  const [pending, setPending] = useState(false);
  const [error, setError] = useState('');
  const active = collection && !['COMPLETED', 'CANCELLED', 'FAILED'].includes(collection.phase);
  const waypoints = scene?.waypoints || [];
  const run = async (action) => {
    setPending(true);
    setError('');
    try { onUpdate(await action()); }
    catch (err) {
      if (err.status === 409) {
        setError(`状态已过期：${err.message}`);
        try { await onResync(err.message); }
        catch (syncError) { setError(`状态已过期，刷新失败：${syncError.message}`); }
      } else {
        setError(err.message);
      }
    }
    finally { setPending(false); }
  };
  const submit = (event) => {
    event.preventDefault();
    if (readOnly || pending) return;
    if (event.nativeEvent.submitter?.name === 'cancel') {
      if (active) run(() => api.cancelCollection(collection.run_id));
      return;
    }
    if (active || pairUnavailable || !scene) return;
    const parallel = ['1', '2'].map(n => ({
      ugv_01: waypoints.find(w => w.point_id === 'A' + n),
      ugv_02: waypoints.find(w => w.point_id === 'B' + n),
    }));
    const route = scheme === 'parallel' ? parallel : custom ? points.map(pair => Object.fromEntries(cars.map(id => {
      const value = pair[id];
      return [id, value === 'spawn' ? scene.spawns[id] : value ? waypoints[Number(value) - 1] : null];
    }))) : undefined;
    run(() => api.startCollection({
      scene_id: scene.scene_id, mode, points: route, speed_limit_mps: Number(speed),
      heights: { ugv_01: Number(settings.height1), ugv_02: Number(settings.height2) },
      alignment_threshold_deg: Number(settings.threshold), dwell_s: Number(settings.dwell), sample_hz: Number(settings.hz),
    }));
  };
  return (
    <section className="step-block collection-panel" aria-label="双车数据采集">
      <div className="step-head">双车数据采集</div>
      <form id="collection-controls" onSubmit={submit}>
        <div className="collection-grid">
          <label>采集模式<select value={mode} disabled={readOnly || active || pending} onChange={e => setMode(e.target.value)}>
            <option value="stationary">定点驻留</option><option value="mobile">移动连续</option>
          </select></label>
          <label>点位方案<select value={scheme} disabled={readOnly || active || pending}
            onChange={e => { setScheme(e.target.value); if (e.target.value === 'parallel') setMode('mobile'); }}>
            <option value="preset">当前场景预设</option>
            {scene?.scene_id === 'open_range' && <option value="parallel">100 米平行车道</option>}<option value="custom">自定义点位对</option>
          </select></label>
        </div>
        {scene?.scene_id === 'open_range' && <label>起点后限速（m/s）
          <input type="number" min="0.5" max="1.5" step="0.1" required disabled={readOnly || active || pending}
            value={speed} onChange={e => setSpeed(e.target.value)} /></label>}
        {custom && <div className="collection-points">
          {points.map((pair, index) => <div className="collection-grid" key={index}>
            {cars.map(id => <label key={id}>{index + 1} · {id}
              <select disabled={readOnly || active || pending} value={pair[id]} onChange={e =>
                setPoints(points.map((item, i) => i === index ? { ...item, [id]: e.target.value } : item))}>
                <option value="">原地保持</option><option value="spawn">本车出生点</option>
                {waypoints.map((wp, i) => <option key={wp.point_id} value={i + 1}>{wp.name || wp.point_id}</option>)}
              </select></label>)}
          </div>)}
          <button type="button" disabled={readOnly || active || pending || points.length >= 64} onClick={() => setPoints([...points, emptyPair()])}>添加点位对</button>
          <button type="button" disabled={readOnly || active || pending || points.length <= 1} onClick={() => setPoints(points.slice(0, -1))}>删除末尾</button>
        </div>}
        <details>
          <summary>采集参数</summary>
          <div className="collection-grid">
            {[
              ['height1', 'ugv_01 杆高 (m)', 0.8, 2.5, 0.05],
              ['height2', 'ugv_02 杆高 (m)', 0.8, 2.5, 0.05],
              ['threshold', '对齐误差 (°)', 0.1, 15, 0.1],
              ['dwell', '驻留 (s)', 0.1, 120, 0.1],
              ['hz', '采样 (Hz)', 0.1, 20, 0.1],
            ].map(([key, label, min, max, step]) => <label key={key}>{label}
              <input type="number" required min={min} max={max} step={step} value={settings[key]}
                disabled={readOnly || active || pending || (key === 'dwell' && mode === 'mobile')}
                onChange={e => setSettings({ ...settings, [key]: e.target.value })} />
            </label>)}
          </div>
          {mode === 'mobile' && <small>行驶车辆的杆高上限为 0.9 m。固定车辆可升杆。</small>}
        </details>
        <button className="btn-primary action-button" disabled={readOnly || active || pending || pairUnavailable || !scene}>
          <strong>{mode === 'mobile' ? '双车移动采集' : '双车定点采集'}</strong>
          <small>{pairUnavailable && !active ? '需两车待命、无协同任务，升杆模式切至冻结脚本' : mode === 'mobile' ? '沿航点移动并连续采样' : '双车到位后驻留采样'}</small>
        </button>
        {active && <button type="submit" name="cancel" disabled={readOnly || pending}>取消采集</button>}
      </form>
      {collection && <p>{RUN_STATES[collection.phase]} · {collection.point_index}/{collection.point_count} 点位对 · {collection.sample_count} 样本</p>}
      {collection?.message && <small>{collection.message}</small>}
      {error && <p role="alert">{error}</p>}
    </section>
  );
}
