import React, { useEffect, useMemo, useRef, useState } from 'react';

// 第 4 步实时 SNR 曲线：数据只取后端 link_state（与自动升杆控制器同源，
// pair_metrics + link_metrics_for_pair），前端只缓冲/绘图，不重复公式。
// 接收与绘图刷新解耦：20 Hz 遥测全部入环形缓冲，绘图 rAF 节流到 ~12 fps。
const WINDOWS = [30, 60, 120, 300];
const BUFFER_KEEP_S = 360;
const DRAW_INTERVAL_MS = 80;

const GRADE_COLORS = { '优': '#16a34a', '中': '#d97706', '差': '#dc2626' };

export default function SnrChart({
  subscribeTelemetry,
  thresholds,
  markers,
  selectedEventId,
  onSelectEvent,
  sceneId,
  replayData = null,
  replayT = null,
}) {
  const canvasRef = useRef(null);
  const wrapRef = useRef(null);
  const bufferRef = useRef([]);
  const sceneRef = useRef(sceneId);
  // 精修：默认「当前任务」范围（按 ugv_01 任务起点过滤部署/准备阶段），
  // 30/60/120/300s 滚动窗口保留可切换。
  const [windowS, setWindowS] = useState('task');
  const taskStartRef = useRef(null);
  const taskIdRef = useRef(null);
  const [collapsed, setCollapsed] = useState(false);
  const [hover, setHover] = useState(null);
  const [current, setCurrent] = useState(null);
  const stateRef = useRef({ windowS, thresholds, markers, selectedEventId, hover });
  stateRef.current = { windowS, thresholds, markers, selectedEventId, hover };

  // 场景切换清空缓冲，不跨场景连线。
  useEffect(() => {
    if (sceneRef.current !== sceneId) {
      sceneRef.current = sceneId;
      bufferRef.current = [];
      setCurrent(null);
    }
  }, [sceneId]);

  // 历史回放：曲线数据源是该 run 的原始采样帧（≤ 当前回放时刻），
  // 拖动/倒退/前进都按帧重建，不只剩拖动后推送的单个快照点。
  useEffect(() => {
    if (!replayData) return;
    const pts = (replayData.frames || [])
      .filter((f) => f.sim_time_s != null && f.sim_time_s <= replayT && f.link?.snr_db != null)
      .map((f) => ({
        t: f.sim_time_s,
        snr: f.link.snr_db,
        los: f.link.los_status,
        walls: f.link.blocked_walls ?? 0,
        grade: f.link.link_grade,
        mast1: f.link.ugv_01_mast_m ?? f.terminals?.ugv_01?.lift_height,
        mast2: f.link.ugv_02_mast_m ?? f.terminals?.ugv_02?.lift_height,
      }));
    bufferRef.current = pts;
    taskStartRef.current = replayData.sim_start_s ?? (pts[0]?.t ?? null);
    taskIdRef.current = null;
    setCurrent(pts.length ? pts[pts.length - 1] : null);
    if (typeof window !== 'undefined') {
      window.__vtsChartStats = {
        points: pts.length,
        span_s: pts.length > 1 ? +(pts[pts.length - 1].t - pts[0].t).toFixed(2) : 0,
        latest_sim_time_s: pts.length ? pts[pts.length - 1].t : null,
        latest_snr_db: pts.length ? pts[pts.length - 1].snr : null,
        task_start_s: taskStartRef.current,
        task_id: null,
        replay: true,
      };
    }
  }, [replayData, replayT]);

  // 20 Hz 全量入缓冲（与 UI 节流无关）。
  useEffect(() => {
    if (!subscribeTelemetry) return undefined;
    return subscribeTelemetry((snap) => {
      if (snap?.replay) return; // 回放缓冲由原始帧重建，单快照不覆盖历史
      const tid = snap?.terminals?.ugv_01?.task_id || null;
      if (tid && tid !== taskIdRef.current && snap.simTimeS != null) {
        taskIdRef.current = tid;
        taskStartRef.current = snap.simTimeS;
      } else if (!tid && taskIdRef.current && snap.simTimeS != null) {
        // 任务结束：范围起点移到结束时刻，部署/准备段不再占曲线（历史看滚动窗口）。
        taskIdRef.current = null;
        taskStartRef.current = snap.simTimeS;
      }
      const link = snap?.linkState;
      if (!link || link.snr_db == null || snap.simTimeS == null) return;
      const buf = bufferRef.current;
      const t = snap.simTimeS;
      const last = buf[buf.length - 1];
      if (last && t < last.t - 1) { buf.length = 0; taskStartRef.current = null; taskIdRef.current = null; } // 仿真复位/时钟回退
      if (last && Math.abs(t - last.t) < 1e-9) return;
      buf.push({
        t,
        snr: link.snr_db,
        los: link.los_status,
        walls: link.blocked_walls ?? 0,
        grade: link.link_grade,
        mast1: link.ugv_01_mast_m,
        mast2: link.ugv_02_mast_m,
      });
      const cutoff = t - BUFFER_KEEP_S;
      while (buf.length && buf[0].t < cutoff) buf.shift();
      // 证据脚本可读的缓冲统计（实际保留点数/时长，不宣称丢包率）。
      if (typeof window !== 'undefined') {
        window.__vtsChartStats = {
          points: buf.length,
          span_s: buf.length > 1 ? +(buf[buf.length - 1].t - buf[0].t).toFixed(2) : 0,
          latest_sim_time_s: t,
          latest_snr_db: link.snr_db,
          task_start_s: taskStartRef.current,
          task_id: taskIdRef.current,
        };
      }
    });
  }, [subscribeTelemetry]);

  // 当前值读数 4 Hz 刷新即可（绘图另行节流）。
  useEffect(() => {
    const timer = setInterval(() => {
      const buf = bufferRef.current;
      setCurrent(buf.length ? buf[buf.length - 1] : null);
    }, 250);
    return () => clearInterval(timer);
  }, []);

  useEffect(() => {
    const canvas = canvasRef.current;
    const wrap = wrapRef.current;
    if (!canvas || !wrap || collapsed) return undefined;
    let raf = 0;
    let lastDraw = 0;
    const draw = (now) => {
      raf = requestAnimationFrame(draw);
      if (now - lastDraw < DRAW_INTERVAL_MS) return;
      lastDraw = now;
      const { windowS: win, thresholds: th, markers: marks, selectedEventId: selId, hover: hov } = stateRef.current;
      const buf = bufferRef.current;
      const w = wrap.clientWidth;
      const h = wrap.clientHeight;
      if (w < 60 || h < 40) return;
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
        canvas.width = Math.round(w * dpr);
        canvas.height = Math.round(h * dpr);
      }
      const ctx = canvas.getContext('2d');
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);

      const padL = 38; const padR = 52; const padT = 10; const padB = 20;
      const plotW = w - padL - padR;
      const plotH = h - padT - padB;
      const latestT = buf.length ? buf[buf.length - 1].t : 30;
      let tStart; let tEnd; let span;
      if (win === 'task' && taskStartRef.current != null) {
        tStart = taskStartRef.current;
        span = Math.min(360, Math.max(10, latestT - tStart + 1.5));
        tEnd = tStart + span;
      } else {
        span = win === 'task' ? 30 : win;
        tEnd = latestT;
        tStart = tEnd - span;
      }
      const winS = span;

      // 纵轴：固定下限附近 + 按数据扩展，避免跳动；分级阈值取后端下发值。
      const gradeGood = th?.gradeGood ?? 60;
      const gradeFair = th?.gradeFair ?? 40;
      let yMin = Math.min(30, gradeFair - 10);
      let yMax = Math.max(85, gradeGood + 15);
      for (const p of buf) {
        if (p.t < tStart) continue;
        yMin = Math.min(yMin, Math.floor((p.snr - 4) / 10) * 10);
        yMax = Math.max(yMax, Math.ceil((p.snr + 4) / 10) * 10);
      }
      const x = (t) => padL + ((t - tStart) / winS) * plotW;
      const y = (v) => padT + (1 - (v - yMin) / (yMax - yMin)) * plotH;

      // 质量分级色带（优/中/差，展示分级）。
      const hasGrades = Number.isFinite(th?.gradeGood) && Number.isFinite(th?.gradeFair);
      const bands = th?.historical && !hasGrades ? [] : [
        [gradeGood, yMax, 'rgba(22,163,74,0.07)', '优'],
        [gradeFair, gradeGood, 'rgba(217,119,6,0.08)', '中'],
        [yMin, gradeFair, 'rgba(220,38,38,0.06)', '差'],
      ];
      ctx.font = '10px "Segoe UI","Microsoft YaHei",sans-serif';
      for (const [lo, hi, color, label] of bands) {
        const y1 = y(Math.min(hi, yMax));
        const y2 = y(Math.max(lo, yMin));
        ctx.fillStyle = color;
        ctx.fillRect(padL, y1, plotW, Math.max(0, y2 - y1));
        ctx.fillStyle = 'rgba(90,109,133,0.9)';
        ctx.textAlign = 'left';
        ctx.fillText(label, padL + 5, y1 + 12);
      }

      // 网格 + 纵轴刻度
      ctx.strokeStyle = 'rgba(148,163,184,0.25)';
      ctx.fillStyle = '#64748b';
      ctx.textAlign = 'right';
      const step = (yMax - yMin) > 70 ? 20 : 10;
      for (let v = Math.ceil(yMin / step) * step; v <= yMax; v += step) {
        ctx.beginPath(); ctx.moveTo(padL, y(v)); ctx.lineTo(padL + plotW, y(v)); ctx.stroke();
        ctx.fillText(String(v), padL - 5, y(v) + 3);
      }
      ctx.textAlign = 'left';
      ctx.fillText('dB', 4, padT + 2);

      // 横轴仿真时间刻度
      ctx.textAlign = 'center';
      const tStep = winS <= 30 ? 5 : winS <= 60 ? 10 : winS <= 120 ? 20 : 60;
      for (let t = Math.ceil(tStart / tStep) * tStep; t <= tEnd; t += tStep) {
        ctx.fillText(`${Math.round(t)}s`, x(t), h - 6);
      }

      // 遮挡区间底纹（NLoS 时段）
      let spanStart = null;
      const flushSpan = (t1) => {
        if (spanStart == null) return;
        ctx.fillStyle = 'rgba(220,38,38,0.10)';
        const sx = Math.max(padL, x(spanStart));
        ctx.fillRect(sx, padT, Math.min(padL + plotW, x(t1)) - sx, plotH);
        ctx.fillStyle = 'rgba(185,28,28,0.9)';
        ctx.fillRect(sx, padT + plotH - 4, Math.min(padL + plotW, x(t1)) - sx, 4);
        spanStart = null;
      };
      // 追加修正：持续遮挡区间最多画到最新有效样本时刻；未来空白区
      // （当前任务范围的右端留白）与缺测区（样本间隔 >2 s）不填色。
      let spanLastT = null;
      let prevT = null;
      for (const p of buf) {
        if (p.t < tStart - 1) continue;
        if (spanStart != null && prevT != null && p.t - prevT > 2) {
          flushSpan(spanLastT);
        }
        if (p.los === 'NLoS') {
          if (spanStart == null) spanStart = p.t;
          spanLastT = p.t;
        } else if (spanStart != null) {
          flushSpan(spanLastT);
          spanLastT = null;
        }
        prevT = p.t;
      }
      if (spanStart != null) flushSpan(spanLastT);

      // 演示质量门限虚线（与分级色带分离标注，取后端下发值）
      const lines = [
        [th?.trigger, '#dc2626', `触发 ${th?.trigger ?? ''}`],
        [th?.recovery, '#0f766e', `恢复 ${th?.recovery ?? ''}`],
        [th?.target, '#64748b', `目标 ${th?.target ?? ''}`],
      ];
      ctx.textAlign = 'left';
      for (const [v, color, label] of lines) {
        if (v == null || v < yMin || v > yMax) continue;
        ctx.strokeStyle = color;
        ctx.setLineDash(v === th?.target ? [2, 4] : [6, 4]);
        ctx.beginPath(); ctx.moveTo(padL, y(v)); ctx.lineTo(padL + plotW, y(v)); ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = color;
        ctx.fillText(label, padL + plotW + 5, y(v) + 3);
      }

      // 决策事件竖线（与时间轴同 event_id）
      for (const m of marks || []) {
        if (m.sim_time_s == null || m.sim_time_s < tStart || m.sim_time_s > tEnd) continue;
        const mx = x(m.sim_time_s);
        const selected = m.event_id === selId;
        ctx.strokeStyle = selected ? '#1d6ce0' : m.color;
        ctx.lineWidth = selected ? 2.4 : 1.2;
        ctx.setLineDash(selected ? [] : [3, 3]);
        ctx.beginPath(); ctx.moveTo(mx, padT); ctx.lineTo(mx, padT + plotH); ctx.stroke();
        ctx.setLineDash([]);
        ctx.lineWidth = 1;
        ctx.fillStyle = selected ? '#1d6ce0' : m.color;
        ctx.beginPath(); ctx.arc(mx, padT + 5, selected ? 4 : 3, 0, Math.PI * 2); ctx.fill();
      }

      // SNR 曲线（按等级分段着色，遮挡段加粗）
      const pts = buf.filter((p) => p.t >= tStart - 0.2);
      for (let i = 1; i < pts.length; i += 1) {
        const a = pts[i - 1]; const b = pts[i];
        if (b.t - a.t > 2) continue; // 断点不连线
        ctx.strokeStyle = GRADE_COLORS[b.grade] || '#1d6ce0';
        ctx.lineWidth = b.los === 'NLoS' ? 2.6 : 2;
        ctx.beginPath();
        ctx.moveTo(x(Math.max(a.t, tStart)), y(a.snr));
        ctx.lineTo(x(b.t), y(b.snr));
        ctx.stroke();
      }
      ctx.lineWidth = 1;

      // 当前点
      if (pts.length) {
        const p = pts[pts.length - 1];
        ctx.fillStyle = GRADE_COLORS[p.grade] || '#1d6ce0';
        ctx.beginPath(); ctx.arc(x(p.t), y(p.snr), 4, 0, Math.PI * 2); ctx.fill();
        ctx.strokeStyle = '#fff'; ctx.stroke();
      }

      // 悬停十字线
      if (hov && hov.t >= tStart && hov.t <= tEnd) {
        ctx.strokeStyle = 'rgba(29,108,224,0.55)';
        ctx.beginPath(); ctx.moveTo(x(hov.t), padT); ctx.lineTo(x(hov.t), padT + plotH); ctx.stroke();
        ctx.fillStyle = '#1d6ce0';
        ctx.beginPath(); ctx.arc(x(hov.t), y(hov.snr), 3.5, 0, Math.PI * 2); ctx.fill();
      }
      canvas._plot = { padL, plotW, tStart, win: winS };
    };
    raf = requestAnimationFrame(draw);
    return () => cancelAnimationFrame(raf);
  }, [collapsed]);

  const pickPoint = (e) => {
    const canvas = canvasRef.current;
    const plot = canvas?._plot;
    if (!plot) return null;
    const rect = canvas.getBoundingClientRect();
    const px = e.clientX - rect.left;
    const t = plot.tStart + ((px - plot.padL) / plot.plotW) * plot.win;
    const buf = bufferRef.current;
    let best = null;
    for (const p of buf) {
      if (!best || Math.abs(p.t - t) < Math.abs(best.t - t)) best = p;
    }
    return best && Math.abs(best.t - t) <= Math.max(1, plot.win * 0.03) ? best : null;
  };

  const onClick = (e) => {
    const canvas = canvasRef.current;
    const plot = canvas?._plot;
    if (!plot || !onSelectEvent) return;
    const rect = canvas.getBoundingClientRect();
    const px = e.clientX - rect.left;
    let best = null;
    for (const m of markers || []) {
      if (m.sim_time_s == null) continue;
      const mx = plot.padL + ((m.sim_time_s - plot.tStart) / plot.win) * plot.plotW;
      const d = Math.abs(mx - px);
      if (d <= 8 && (!best || d < best.d)) best = { m, d };
    }
    if (best) onSelectEvent(best.m.event_id);
  };

  const gradeColor = current ? (GRADE_COLORS[current.grade] || '#64748b') : '#64748b';
  const header = useMemo(() => current, [current]);

  return (
    <section className={`snr-chart ${collapsed ? 'collapsed' : ''}`} aria-label={replayData ? '历史 SNR 曲线' : '实时 SNR 曲线'}>
      <header className="snr-chart-head">
        <div className="snr-chart-title">
          <strong>{replayData ? 'SNR 历史曲线（回放）' : 'SNR 实时曲线'}</strong>
          <span className="snr-chart-sub">仿真时间 · ugv_01 ↔ ugv_02{replayData ? ' · 历史回放范围' : windowS === 'task' ? ' · 当前任务范围' : ` · 最近 ${windowS}s`}</span>
        </div>
        <div className="snr-chart-now" role="status">
          {header ? (
            <>
              <span className="snr-now-value" style={{ color: gradeColor }}>
                {header.snr.toFixed(1)} dB
              </span>
              <span className={`grade-pill grade-${header.grade === '优' ? 'good' : header.grade === '中' ? 'mid' : 'poor'}`}>
                {header.grade}
              </span>
              <span className={header.los === 'NLoS' ? 'los-nlos' : 'los-los'}>
                {header.los}{header.los === 'NLoS' ? ` · 遮挡 ${header.walls} 堵` : ''}
              </span>
              <span className="snr-chart-sub">杆高 {header.mast1?.toFixed(2)} / {header.mast2?.toFixed(2)} m</span>
            </>
          ) : <span className="snr-chart-sub">等待遥测…</span>}
        </div>
        <div className="snr-chart-tools">
          <button type="button" className={windowS === 'task' ? 'active' : ''}
            aria-pressed={windowS === 'task'} onClick={() => setWindowS('task')}
            title="按当前任务起点显示，过滤部署/准备阶段">当前任务</button>
          {WINDOWS.map((w) => (
            <button key={w} type="button" className={windowS === w ? 'active' : ''}
              aria-pressed={windowS === w} onClick={() => setWindowS(w)}>
              {w}s
            </button>
          ))}
          <button type="button" aria-expanded={!collapsed} onClick={() => setCollapsed((v) => !v)}>
            {collapsed ? '展开曲线' : '收起'}
          </button>
        </div>
      </header>
      {!collapsed && (
        <div className="snr-chart-body" ref={wrapRef}>
          <canvas
            ref={canvasRef}
            className="snr-chart-canvas"
            onMouseMove={(e) => setHover(pickPoint(e))}
            onMouseLeave={() => setHover(null)}
            onClick={onClick}
          />
          {hover && (
            <div className="snr-chart-tip" role="status">
              仿真 {hover.t.toFixed(1)}s · SNR {hover.snr.toFixed(2)} dB · {hover.grade} · {hover.los}
              {hover.los === 'NLoS' ? ` · 遮挡 ${hover.walls} 堵` : ''}
              {` · 杆高 ${hover.mast1?.toFixed(2)}/${hover.mast2?.toFixed(2)} m`}
            </div>
          )}
        </div>
      )}
    </section>
  );
}
