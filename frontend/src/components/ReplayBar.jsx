import React from 'react';
import { DECISION_META } from './DecisionTimeline';

// 第 7 步历史回放控制条：播放/暂停、拖动、倍速、退出回实时。
// 回放为只读：不发控制命令（api 层同步拦截 POST），与实时明确区分。
export const REPLAY_SPEEDS = [0.5, 1, 2, 5, 10];

export function frameAtTime(frames, t) {
  if (!frames?.length) return null;
  if (t <= frames[0].sim_time_s) return { frame: frames[0], next: frames[1] || null, frac: 0 };
  for (let i = frames.length - 1; i >= 0; i -= 1) {
    if (frames[i].sim_time_s <= t) {
      const frame = frames[i];
      const next = frames[i + 1] || null;
      const span = next ? next.sim_time_s - frame.sim_time_s : 0;
      return { frame, next, frac: span > 0 ? Math.min(1, (t - frame.sim_time_s) / span) : 0 };
    }
  }
  return { frame: frames[0], next: frames[1] || null, frac: 0 };
}

const lerp = (a, b, f) => (a == null || b == null ? a : a + (b - a) * f);

// 采样帧间隔（0.2 s）内发生的决策事件已改变状态，但当前帧仍是事件前
// 状态（如 33.1 s 已恢复、33.0 s 帧仍 POSITION_VERIFYING）。回放右卡
// 以已发生的决策事件校正 phase/message，与回放条事件同步；SNR/车位
// 仍取采样帧原值，不伪造。仅映射事件后 phase 明确的事件类型。
const EVENT_PHASE = {
  AUTO_MAST_RAISING: 'RAISING',
  AUTO_MAST_POSITION_SELECTED: 'POSITION_SELECTION',
  AUTO_MAST_POSITION_MOVING: 'MOVING_TO_CANDIDATE',
  AUTO_MAST_POSITION_ARRIVED: 'POSITION_VERIFYING',
  AUTO_MAST_POSITION_RAISING: 'POSITION_VERIFYING',
  AUTO_MAST_POSITION_RECOVERED: 'COOLDOWN',
  AUTO_MAST_RECOVERED: 'COOLDOWN',
  AUTO_MAST_FAILED: 'FAILED_HOLD',
  AUTO_MAST_POSITION_NO_SOLUTION: 'FAILED_HOLD',
};

export function replayAutoMast(data, t, frame) {
  const base = frame?.auto_mast || null;
  if (!base) return null;
  const frameT = frame.sim_time_s ?? t;
  let latest = null;
  for (const e of data.decision_events || []) {
    if (e.sim_time_s == null || e.sim_time_s <= frameT || e.sim_time_s > t) continue;
    if (EVENT_PHASE[e.event_type]) latest = e;
  }
  if (!latest) return base;
  return { ...base, phase: EVENT_PHASE[latest.event_type], message: latest.message };
}

// 回放帧 → 与实时遥测同形的快照（沙盘/曲线/面板共用同一消费路径）。
// 车位/杆高在相邻帧间插值；SNR/LoS 取当前帧原值（不插值伪造链路量）。
export function replaySnapshot(data, t) {
  const found = frameAtTime(data.frames, t);
  if (!found) return null;
  const { frame, next, frac } = found;
  const terminals = {};
  for (const [tid, node] of Object.entries(frame.terminals || {})) {
    const nxt = next?.terminals?.[tid];
    const pose = node.pose || { x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0 };
    const npose = nxt?.pose || pose;
    terminals[tid] = {
      terminal_id: tid,
      terminal_type: tid === 'dog_01' ? 'QUADRUPED' : 'UGV',
      scene_id: data.scene,
      timestamp_ms: Date.now(),
      pose: {
        x: lerp(pose.x, npose.x, frac), y: lerp(pose.y, npose.y, frac),
        z: lerp(pose.z || 0, npose.z || 0, frac),
        roll: pose.roll || 0, pitch: pose.pitch || 0,
        yaw: lerp(pose.yaw || 0, npose.yaw || 0, frac),
      },
      floor_idx: node.floor_idx || 0,
      speed_mps: node.speed_mps || 0,
      battery_pct: node.battery_pct ?? 100,
      task_id: node.task_id || null,
      task_type: null,
      task_state: node.task_state || 'IDLE',
      progress_pct: 0, current_loop: 0, total_loops: 0,
      dwell_remaining_sec: 0,
      extra: {
        lift_height: lerp(node.lift_height ?? 0.8, nxt?.lift_height ?? node.lift_height ?? 0.8, frac),
        target_lift_height: node.target_lift_height ?? node.lift_height ?? 0.8,
        gimbal_yaw: lerp(node.gimbal_yaw || 0, nxt?.gimbal_yaw || 0, frac),
        gimbal_pitch: node.gimbal_pitch || 0,
        align_state: frame.link?.is_aligned ? 'LOCKED' : 'ALIGNING',
        floor: `F${(node.floor_idx || 0) + 1}`,
      },
      alert: null, planned_path: [], trail: [], target_waypoints: [],
    };
  }
  const link = frame.link ? {
    ...frame.link,
    sim_time_s: t,
    ugv_01_mast_m: terminals.ugv_01?.extra.lift_height,
    ugv_02_mast_m: terminals.ugv_02?.extra.lift_height,
  } : null;
  return {
    terminals, linkState: link, alignment: link,
    simTimeS: t, frame,
    autoMast: replayAutoMast(data, t, frame),
    serverMonoMs: performance.now(), receivedAt: performance.now(),
    replay: true,
  };
}

export default function ReplayBar({ data, t, playing, speed, onPlayPause, onSeek, onSpeed, onExit }) {
  const start = data.sim_start_s ?? 0;
  const end = data.sim_end_s ?? start;
  const snap = replaySnapshot(data, t);
  const link = snap?.frame?.link;
  const pastEvents = (data.decision_events || []).filter((e) => e.sim_time_s != null && e.sim_time_s <= t);
  const currentEvent = pastEvents[pastEvents.length - 1];
  return (
    <section className="replay-bar" aria-label="历史回放控制">
      <div className="replay-head">
        <span className="replay-badge">历史回放 · 只读</span>
        <span className="replay-meta">
          run {data.run_id} · {data.scene} · {data.task_type}
          {' '}· 记录版本 {data.recorded_code_version || data.code_version || '未知（旧记录）'}
          {data.current_code_version && data.current_code_version !== (data.recorded_code_version || data.code_version)
            ? `（当前版本 ${data.current_code_version}）` : ''}
          {' '}· 记录墙钟 {data.started_at || '—'}
          {' '}· 仿真 {Number(t).toFixed(1)} / {Number(end).toFixed(1)} s
          {link && ` · SNR ${link.snr_db?.toFixed(2)} dB · ${link.los_status} · 等级 ${link.link_grade || '—'}`}
          {snap?.terminals?.ugv_01 && ` · ugv_01 杆高 ${snap.terminals.ugv_01.extra.lift_height.toFixed(2)} m`}
        </span>
        <button type="button" onClick={onExit}>退出回放 · 回到实时</button>
      </div>
      <div className="replay-controls">
        <button type="button" onClick={onPlayPause} aria-label={playing ? '暂停回放' : '播放回放'}>
          {playing ? '暂停' : '播放'}
        </button>
        <input
          type="range" min={start} max={end} step={0.05} value={t}
          aria-label="回放进度（仿真时间）"
          onChange={(e) => onSeek(Number(e.target.value))}
        />
        <label>倍速
          <select value={speed} onChange={(e) => onSpeed(Number(e.target.value))} aria-label="回放倍速">
            {REPLAY_SPEEDS.map((s) => <option key={s} value={s}>{s}×</option>)}
          </select>
        </label>
      </div>
      {currentEvent && (
        <div className="replay-event" role="status">
          决策事件 · 仿真 {Number(currentEvent.sim_time_s).toFixed(1)}s ·{' '}
          {DECISION_META[currentEvent.event_type]?.label || currentEvent.event_type}
          {' '}· {currentEvent.message}
        </div>
      )}
      {(data.missing || []).map((m) => (
        <div key={m} className="replay-missing" role="note">数据缺失明示：{m}</div>
      ))}
    </section>
  );
}
