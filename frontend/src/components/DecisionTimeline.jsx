import React, { useEffect, useMemo, useRef } from 'react';
import { recoverySummaryLabels } from './recoverySummary';

// 第 4 步决策事件时间轴：只收决策相关事件（质量翻转 + 自动升杆全过程），
// 不复制调试日志。时间统一仿真时间 sim_time_s，与 SNR 曲线竖线同 event_id 联动。
export const DECISION_META = {
  LINK_GRADE_CHANGED: { label: '链路质量变化', color: '#d97706', icon: '◐' },
  AUTO_MAST_TRIGGERED: { label: '质量下降 · 触发', color: '#dc2626', icon: '▼' },
  AUTO_MAST_STOPPED: { label: '自主停车复测', color: '#d97706', icon: '■' },
  AUTO_MAST_RAISING: { label: '自主升杆', color: '#1d6ce0', icon: '▲' },
  AUTO_MAST_RECOVERED: { label: '恢复确认 · 继续任务', color: '#16a34a', icon: '●' },
  AUTO_MAST_FAILED: { label: '恢复失败', color: '#dc2626', icon: '✕' },
  AUTO_MAST_POSITION_SELECTED: { label: '升杆无效 · 选点', color: '#7c3aed', icon: '◎' },
  AUTO_MAST_POSITION_MOVING: { label: '选点移动', color: '#1d6ce0', icon: '➜' },
  AUTO_MAST_POSITION_ARRIVED: { label: '到达选点 · 复测', color: '#d97706', icon: '◎' },
  AUTO_MAST_POSITION_RAISING: { label: '选点升杆复测', color: '#1d6ce0', icon: '▲' },
  AUTO_MAST_POSITION_RECOVERED: { label: '选点恢复 · 继续任务', color: '#16a34a', icon: '●' },
  AUTO_MAST_POSITION_NO_SOLUTION: { label: '选点无解', color: '#dc2626', icon: '✕' },
  AUTO_MAST_MANUAL_OVERRIDE: { label: '人工干预退出', color: '#7c3aed', icon: '✋' },
  AUTO_MAST_HOLD_TIMEOUT: { label: '仅记录超时', color: '#64748b', icon: '◷' },
  AUTO_MAST_MODE_CHANGED: { label: '模式切换', color: '#64748b', icon: '⇄' },
};

export function decisionMarkers(logs) {
  return (logs || [])
    .filter((e) => DECISION_META[e.event_type])
    .map((e) => ({
      event_id: e.event_id,
      sim_time_s: e.sim_time_s,
      color: DECISION_META[e.event_type].color,
      label: DECISION_META[e.event_type].label,
    }));
}

const PHASE_STEPS = [
  ['MONITORING', '监测'],
  ['DEGRADED_CONFIRMING', '质量确认'],
  ['STOPPING', '停车'],
  ['RECHECK', '复测'],
  ['RAISING', '升杆'],
  ['VERIFYING', '验证恢复'],
  ['POSITION_SELECTION', '选点'],
  ['MOVING_TO_CANDIDATE', '选点移动'],
  ['POSITION_VERIFYING', '选点复测'],
  ['COOLDOWN', '续行冷却'],
];

function phaseStepIndex(phase) {
  if (phase === 'TRIGGERED_HOLD') return 1;
  if (phase === 'FAILED_HOLD') return 8;
  if (phase === 'LOWERING_FOR_MOVE') return 6;
  const idx = PHASE_STEPS.findIndex(([p]) => p === phase);
  return idx;
}

export function RecoverySummary({ autoMast }) {
  const ep = autoMast?.latest_episode;
  if (!ep) return null;
  const done = ep.outcome && ep.outcome !== 'active';
  if (!done && ep.status === 'active') return null;
  const recovered = String(ep.outcome || '').includes('recovered');
  const failed = ep.failure_reason || String(ep.outcome || '').includes('fail');
  if (!recovered && !failed) return null;
  const duration = ep.recovered_sim_time_s != null && ep.trigger_sim_time_s != null
    ? ep.recovered_sim_time_s - ep.trigger_sim_time_s : null;
  // 文案按实际路径区分（原地升杆 / 选点移动 / 无解未移动），
  // 数值读 episode 实际运行值，不写死。
  const labels = recoverySummaryLabels(ep);
  const ps = ep.position_selection;
  return (
    <section className={`recovery-summary ${recovered ? 'ok' : 'fail'}`} aria-label="恢复结果">
      <div className="recovery-title">
        {labels.title}
        {duration != null && <span>用时 {duration.toFixed(1)} s（仿真）</span>}
      </div>
      <div className="recovery-grid">
        <div>
          <span>{labels.mastLabel}</span>
          <strong>
            {ep.mast_before_m?.toFixed(2) ?? '—'} → {ep.mast_after_m?.toFixed(2) ?? '—'} m
          </strong>
        </div>
        <div>
          <span>{labels.snrLabel}</span>
          <strong>
            {ep.snr_before_db?.toFixed(2) ?? '—'} → {ep.snr_after_db?.toFixed(2) ?? '—'} dB
          </strong>
        </div>
        <div>
          <span>{labels.improvementLabel}</span>
          <strong className={ep.improvement_db > 0 ? 'improve' : ''}>
            {ep.improvement_db == null ? '—' : `${ep.improvement_db >= 0 ? '+' : ''}${ep.improvement_db.toFixed(2)} dB`}
          </strong>
        </div>
      </div>
      <div className="recovery-note">{labels.note}</div>
      {ep.cause && <div className="recovery-note">原因：{ep.cause}</div>}
      {ps?.selected && (
        <div className="recovery-note">
          选点 ({Number(ps.selected.x).toFixed(2)}, {Number(ps.selected.y).toFixed(2)})
          {' '}预测 SNR {Number(ps.selected.predicted_snr_high_db).toFixed(2)} dB
          {ps.actual_move_distance_m != null
            ? ` · 实际移动 ${Number(ps.actual_move_distance_m).toFixed(2)} m` : ''}
          {ps.retest_snr_db != null
            ? ` · 复测 ${Number(ps.retest_snr_db).toFixed(2)} dB（杆高 ${Number(ps.retest_mast_m).toFixed(2)} m）` : ''}
        </div>
      )}
      {ep.position_selection?.status === 'no_solution' && (
        <div className="recovery-note fail" role="alert">
          通信感知选点无可达恢复点，保持停车报告失败（未移动）。
        </div>
      )}
      {failed && ep.failure_reason && (
        <div className="recovery-note fail" role="alert">失败原因：{ep.failure_reason}</div>
      )}
    </section>
  );
}

export default function DecisionTimeline({ logs, autoMast, selectedEventId, onSelectEvent }) {
  const listRef = useRef(null);
  const events = useMemo(
    () => (logs || [])
      .filter((e) => DECISION_META[e.event_type])
      .slice()
      .sort((a, b) => (a.sim_time_s ?? 0) - (b.sim_time_s ?? 0))
      .slice(-40),
    [logs],
  );
  const phase = autoMast?.phase || 'OFF';
  const stepIdx = phaseStepIndex(phase);
  const lastId = events.length ? events[events.length - 1].event_id : null;

  // 新事件到达时滚到最新一条（用户点选了旧事件时不抢滚动）。
  useEffect(() => {
    if (!selectedEventId && listRef.current) {
      listRef.current.scrollTop = listRef.current.scrollHeight;
    }
  }, [lastId, selectedEventId]);

  useEffect(() => {
    if (!selectedEventId || !listRef.current) return;
    const el = listRef.current.querySelector(`[data-event-id="${selectedEventId}"]`);
    el?.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
  }, [selectedEventId]);

  return (
    <section className="step-block decision-timeline" aria-label="决策事件时间轴">
      <div className="step-head">
        <span>决策事件</span>
        <span className={`phase-pill phase-${phase.toLowerCase()}`}>
          {autoMast?.phase_label || phase}
        </span>
      </div>

      {autoMast && autoMast.mode !== 'off' && (
        <ol className="phase-steps" aria-label="自动恢复阶段">
          {PHASE_STEPS.map(([key, label], i) => (
            <li key={key} className={i === stepIdx ? 'current' : i < stepIdx ? 'done' : ''}>
              {label}
            </li>
          ))}
        </ol>
      )}
      {autoMast?.message && phase !== 'OFF' && (
        <div className="decision-current" role="status">{autoMast.message}</div>
      )}

      <RecoverySummary autoMast={autoMast} />

      {events.length === 0 ? (
        <div className="timeline-empty">
          暂无决策事件。开启自动恢复并进入遮挡后，这里按仿真时间记录
          质量下降 → 停车 → 升杆 → 恢复确认 → 继续任务。
        </div>
      ) : (
        <ol className="timeline-list" ref={listRef}>
          {events.map((e, i) => {
            const meta = DECISION_META[e.event_type];
            const selected = e.event_id === selectedEventId;
            const isLast = i === events.length - 1;
            return (
              <li key={e.event_id}>
                <button
                  type="button"
                  data-event-id={e.event_id}
                  className={`timeline-item ${selected ? 'selected' : ''} ${isLast ? 'latest' : ''}`}
                  aria-pressed={selected}
                  onClick={() => onSelectEvent?.(selected ? null : e.event_id)}
                >
                  <span className="timeline-icon" style={{ background: meta.color }}>{meta.icon}</span>
                  <span className="timeline-body">
                    <span className="timeline-head">
                      <strong>{meta.label}</strong>
                      <span className="timeline-time">
                        仿真 {e.sim_time_s == null ? '—' : `${Number(e.sim_time_s).toFixed(1)}s`}
                      </span>
                    </span>
                    <span className="timeline-summary">{e.summary}</span>
                  </span>
                </button>
              </li>
            );
          })}
        </ol>
      )}
    </section>
  );
}
