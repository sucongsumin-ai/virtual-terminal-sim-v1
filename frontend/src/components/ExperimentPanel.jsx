import React, { useEffect, useState } from 'react';
import { api } from '../api/client';

// 第 3 步自动实验模板单一入口：模板选择 → 参数配置 → 一键运行 →
// 进度 / 摘要曲线 / 导出下载。几何与统计全在后端，前端不重复公式；
// 实时 SNR 曲线与决策时间轴复用第 4 步组件（主界面）。
const TEMPLATES = [
  ['distance', '距离模板', 'campus_mixed 北主干道多间距定点', '5,10,15,20,30', '间距列表 (m)'],
  ['height', '高度模板', '短遮挡箱两侧 ugv_01 杆高扫描', '0.8,1.2,1.6,2.2,2.5', '杆高列表 (m)'],
  ['occlusion', '遮挡模板', '短箱/长墙多高度 + 长墙沿线多位置', '0.8,2.2', '杆高列表 (m)'],
  ['mobile', '移动模板', '连续轨迹采样 · 仅监测 vs 自动升杆对照', '', '策略对照'],
];
const PHASES = {
  DEPLOYING: '部署中', RUNNING: '运行中', SETTLING: '条件切换中',
  COMPLETED: '已完成', CANCELLED: '已取消（可续跑）', FAILED: '失败',
};

function SummaryCurve({ curve }) {
  const pts = (curve || []).filter((c) => c.avg_snr_db != null);
  if (pts.length < 2) return null;
  const ys = pts.map((c) => c.avg_snr_db);
  const lo = Math.min(...ys, 55) - 2;
  const hi = Math.max(...ys, 65) + 2;
  const W = 260; const H = 84; const pad = 8;
  const xy = pts.map((c, i) => [
    pad + (i * (W - 2 * pad)) / (pts.length - 1),
    H - pad - ((c.avg_snr_db - lo) / (hi - lo)) * (H - 2 * pad),
  ]);
  const thresholdY = H - pad - ((60 - lo) / (hi - lo)) * (H - 2 * pad);
  return (
    <svg className="experiment-curve" viewBox={`0 0 ${W} ${H}`} role="img"
      aria-label="实验摘要曲线：各条件平均 SNR">
      <line x1={pad} x2={W - pad} y1={thresholdY} y2={thresholdY}
        stroke="currentColor" strokeDasharray="3 3" opacity="0.45" />
      <text x={W - pad} y={thresholdY - 3} textAnchor="end" fontSize="8"
        fill="currentColor" opacity="0.7">触发门限 60 dB</text>
      <polyline fill="none" stroke="currentColor" strokeWidth="1.8"
        points={xy.map(([x, y]) => `${x},${y}`).join(' ')} />
      {xy.map(([x, y], i) => (
        <g key={pts[i].condition_id}>
          <circle cx={x} cy={y} r="2.6" fill="currentColor" />
          <text x={x} y={y - 6} textAnchor="middle" fontSize="8" fill="currentColor">
            {pts[i].avg_snr_db.toFixed(1)}
          </text>
        </g>
      ))}
    </svg>
  );
}

export default function ExperimentPanel({ experiment, ensureScene, readOnly, onUpdate }) {
  const [template, setTemplate] = useState('distance');
  const [values, setValues] = useState(TEMPLATES[0][3]);
  const [dwell, setDwell] = useState(3);
  const [hz, setHz] = useState(5);
  const [strategies, setStrategies] = useState(['monitor_only', 'auto_mast']);
  const [pending, setPending] = useState(false);
  const [error, setError] = useState('');
  const [history, setHistory] = useState(null);
  const [historyError, setHistoryError] = useState('');
  const [refresh, setRefresh] = useState(0);
  const active = experiment && ['DEPLOYING', 'RUNNING', 'SETTLING'].includes(experiment.phase);
  const meta = TEMPLATES.find(([id]) => id === template);

  useEffect(() => {
    const controller = new AbortController();
    const { signal } = controller;
    setHistory(null);
    setHistoryError('');
    api.getExperiments(signal).then(data => {
      if (!signal.aborted) setHistory(data.items || []);
    }).catch(err => {
      if (!signal.aborted) setHistoryError(err.message);
    });
    return () => controller.abort();
  }, [refresh, experiment?.phase, experiment?.experiment_id]);

  const run = async (action) => {
    if (readOnly || pending) return;
    setPending(true); setError('');
    try {
      const next = await action();
      if (next) onUpdate(next);
    } catch (err) { setError(err.message); }
    finally { setPending(false); }
  };

  const start = () => run(async () => {
    const config = await api.buildExperiment({
      template,
      values: template === 'mobile' ? undefined
        : values.split(/[,，\s]+/).filter(Boolean).map(Number),
      strategies: template === 'mobile' ? strategies : undefined,
      dwell_s: Number(dwell), sample_hz: Number(hz),
    });
    if (!await ensureScene(config.scene_id)) return;
    return api.startExperiment(config);
  });

  const summary = experiment?.summary;
  const compare = summary?.strategy_compare;
  return (
    <section className="step-block experiment-panel comm-controls" aria-label="自动实验模板">
      <div className="step-head">
        <span>自动实验模板</span>
        {experiment && <small role="status">{PHASES[experiment.phase] || experiment.phase} · {experiment.completed}/{experiment.total}</small>}
      </div>
      <div className="collection-grid">
        <label>实验模板
          <select value={template} disabled={readOnly || active || pending}
            onChange={(e) => {
              setTemplate(e.target.value);
              setValues(TEMPLATES.find(([id]) => id === e.target.value)[3]);
            }}>
            {TEMPLATES.map(([id, label]) => <option key={id} value={id}>{label}</option>)}
          </select>
        </label>
        {template !== 'mobile' ? (
          <label>{meta[4]}
            <input value={values} disabled={readOnly || active || pending}
              onChange={(e) => setValues(e.target.value)} />
          </label>
        ) : (
          <fieldset className="strategy-picker">
            <legend>策略对照</legend>
            <span className="experiment-strategies">
              {[['monitor_only', '仅监测'], ['auto_mast', '自动升杆']].map(([id, label]) => (
                <label key={id} className="experiment-check">
                  <input type="checkbox" disabled={readOnly || active || pending}
                    checked={strategies.includes(id)}
                    onChange={(e) => setStrategies(e.target.checked
                      ? [...strategies, id] : strategies.filter((s) => s !== id))} />
                  {label}
                </label>
              ))}
            </span>
          </fieldset>
        )}
        <label>驻留 (s)
          <input type="number" min="0.1" max="120" step="0.5" value={dwell}
            disabled={readOnly || active || pending} onChange={(e) => setDwell(e.target.value)} />
        </label>
        <label>采样 (Hz)
          <input type="number" min="0.1" max="20" step="0.5" value={hz}
            disabled={readOnly || active || pending} onChange={(e) => setHz(e.target.value)} />
        </label>
      </div>
      {!active && (
        <button className="btn-primary action-button" type="button"
          disabled={readOnly || pending || (template === 'mobile' && strategies.length === 0)}
          onClick={start}>
          <strong>{pending ? '正在准备实验…' : `运行${meta[1]}`}</strong>
        </button>
      )}
      {active && (
        <button type="button" disabled={readOnly || pending}
          onClick={() => run(() => api.cancelExperiment())}>
          取消实验并保留进度
        </button>
      )}
      {error && <p role="alert">{error}</p>}
      <details className="comm-help">
        <summary>实验说明与续跑</summary>
        <p>{meta[1]}：{meta[2]}。</p>
        <p>运行时自动切换到对应场景并逐项采集。中断后可从实验记录续跑，跳过已完成的条件。</p>
      </details>
      {experiment && (
        <div className="experiment-status">
          <p>
            <strong>
              结果归属：{TEMPLATES.find(([id]) => id === experiment.template)?.[1]
                || experiment.template}
              {' · 运行 '}{experiment.experiment_id}
              {experiment.scene_id ? ` · 场景 ${experiment.scene_id}` : ''}
            </strong>
          </p>
          {template !== experiment.template && (
            <small className="muted" style={{ display: 'block' }}>
              当前选择的{meta[1]}尚未运行，以下仍为上次结果。
            </small>
          )}
          {(experiment.current_condition_id || experiment.resumed) && <p>
            {experiment.resumed && '续跑 '}
            {experiment.current_condition_id && `当前条件 ${experiment.current_condition_id}`}
          </p>}
          <progress aria-label="实验进度" value={experiment.completed} max={experiment.total} />
          <small className="muted">{experiment.message}</small>
          <SummaryCurve curve={summary?.curve} />
          <div className="experiment-conditions">
            {experiment.conditions.map((c) => (
              <div key={c.condition_id} className="experiment-condition">
                <span>{c.label || c.condition_id}</span>
                <span>{c.status === 'COMPLETED'
                  ? `SNR ${c.avg_snr_db?.toFixed(1)} dB · LoS ${Math.round((c.los_ratio ?? 0) * 100)}%`
                  : c.status}</span>
              </div>
            ))}
          </div>
          {compare && (
            <small className="muted" style={{ display: 'block' }}>
              策略对照：低质量时长 仅监测 {compare.monitor_only.low_quality_s} s
              （{Math.round(compare.monitor_only.low_quality_ratio * 100)}%）/
              自动升杆 {compare.auto_mast.low_quality_s} s
              （{Math.round(compare.auto_mast.low_quality_ratio * 100)}%）；
              任务耗时差 {compare.extra_task_time_s} s（停车代价）；
              阴影段同位置平均改善 {compare.shadow_bins_mean_delta_db} dB。
              低质量指仿真 SNR &lt; 60 dB，非真实断链。
            </small>
          )}
          {experiment.completed > 0 && (
            <small className="muted" style={{ display: 'block' }}>
              导出：
              <a href={api.exportExperiment(experiment.experiment_id, 'csv')} download>条件摘要 CSV</a>
              {' · '}
              <a href={api.exportExperiment(experiment.experiment_id, 'json')} download>完整 JSON（含样本）</a>
            </small>
          )}
        </div>
      )}
      {historyError ? <div role="alert">
        实验记录加载失败：{historyError} <button type="button" onClick={() => setRefresh(n => n + 1)}>重试</button>
      </div> : history === null ? <small role="status">正在加载实验记录…</small>
        : history.length === 0 ? <small className="muted">暂无实验记录。</small> : (
        <details>
          <summary>实验记录（{history.length} 条）</summary>
          <div className="experiment-history">
          {history.map((h) => (
            <div key={h.experiment_id} className="experiment-condition">
              <span>{TEMPLATES.find(([id]) => id === h.template)?.[1] || h.template}
                {' · '}{h.experiment_id} · {h.completed} 条件 · {PHASES[h.phase] || h.phase}</span>
              {h.phase === 'COMPLETED' ? (
                <span className="experiment-exports">
                  <a href={api.exportExperiment(h.experiment_id, 'csv')} download>CSV</a>
                  <a href={api.exportExperiment(h.experiment_id, 'json')} download>JSON</a>
                </span>
              ) : (
                <button type="button" disabled={readOnly || active || pending}
                  onClick={() => run(async () => {
                    if (!await ensureScene(h.scene_id)) return;
                    return api.resumeExperiment(h.experiment_id);
                  })}>
                  续跑
                </button>
              )}
            </div>
          ))}
          </div>
        </details>
      )}
    </section>
  );
}
