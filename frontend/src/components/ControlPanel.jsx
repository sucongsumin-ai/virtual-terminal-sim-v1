import React, { useEffect, useRef, useState } from 'react';
import { api } from '../api/client';
import { sceneTasks } from '../panelState';
import { STATE_LABELS, TERMINALS } from '../terminals';
import { CollectionPanel, RUN_STATES } from './CollectionPanel';
import DecisionTimeline from './DecisionTimeline';
import SurveyPanel from './SurveyPanel';
import ExperimentPanel from './ExperimentPanel';

// 终端小卡片上的状态短标签（两行卡片第一行用，卡片窄，短字才放得下）。
const STATE_SHORT = {
  IDLE: '待命',
  MOVING: '移动',
  DWELLING: '停泊',
  PAUSED: '暂停',
  RETURNING: '返航',
  CHARGING: '充电',
  COMPLETED: '完成',
  ERROR: '异常',
};

const PANEL_TABS = [
  // P2-8：标签页改名，“采集”是内部说法，改成“双车通信”（另外两个保持不动）。
  ['collect', '双车通信'],
  ['survey', '场景测量'],
  ['demo', '演示与任务'],
  ['manual', '手动与测试'],
];

const COOP_PHASE_LABELS = {
  UGV_APPROACHING: '机器车前往交接点',
  UGV_LIFTING: '机器车升杆中继',
  DOG_PENETRATING: '机器狗深入盲区',
  DOG_RETURNING: '机器狗返航交接',
  ESCORTING: '定距跟随对准中',
  PAUSED: '协同已暂停',
  COMPLETED: '协同已完成',
  DEGRADED: '已安全降级',
};

const TERRAIN_LABELS = {
  FLAT_ROAD: '平地',
  RAMP: '坡道',
  STAIRS: '楼梯/台阶',
  GRASS_GRAVEL: '草坪/土路',
  NARROW_PASS: '窄道',
  CHARGING_ZONE: '充电区',
};

const AUTO_MAST_MODES = [
  ['off', '冻结脚本'],
  ['monitor', '仅监测'],
  ['auto', '自动恢复'],
];

// 链路预算只展示后端分解量，不在前端重复实现计算公式（第 8 步）。
const fmtDb = (v) => (v == null ? '—' : `${Number(v).toFixed(2)} dB`);
const fmtDbm = (v) => (v == null ? '—' : `${Number(v).toFixed(2)} dBm`);
const fmtMbps = (v) => (v == null ? '—' : `${Number(v).toFixed(1)} Mbps`);

const ALIGN_LABELS = {
  IDLE: '待命',
  ALIGNING: '正在对齐',
  LOCKED: '已锁定',
};

const UGV_TASKS = [
  { value: 'WAYPOINT_DWELL', label: '多点停泊升杆' },
  { value: 'ROUTE_PATROL', label: '路线循环巡检' },
  { value: 'AUTO_CHARGE', label: '自主返航充电' },
];

const DOG_TASKS = [
  { value: 'TERRAIN_REACH', label: '跨地形定点到达' },
  { value: 'AVOIDANCE_PATROL', label: '动态避障巡检' },
  { value: 'POSTURE_DEMO', label: '定点姿态演示' },
];

export default function ControlPanel({
  seriesPanel = null,
  onExitSeries,
  replayActive = false,
  readOnly = replayActive,
  ensureExperimentScene,
  sceneData,
  telemetry,
  liveTerminals,
  coopState,
  alignment,
  alignmentMode = 'off',
  logs = [],
  selectedEventId,
  onSelectEvent,
  onToggleAlignment,
  collection,
  dualAlignDemo,
  linkCompare,
  experiment,
  onExperimentUpdate,
  onLinkCompare,
  autoMast,
  linkParamsStatus,
  onAutoMastMode,
  heatmapVisible = false,
  heatmapData = null,
  heatmapLoading = false,
  onToggleHeatmap,
  onRefreshHeatmap,
  positionSelectionEnabled = true,
  onPositionSelectionEnabled,
  speedMultiplier = 1,
  onDualAlignDemo,
  onCollectionUpdate,
  onCollectionResync,
  onOpenHistory,
  obstacles,
  selectedTerminal,
  draftWaypoints,
  pickMode,
  onTogglePickMode,
  collapsed,
  onToggleCollapse,
  onFocusTerminal,
  onSelectTerminal,
  onAddWaypoint,
  onRemoveWaypoint,
  onClearWaypoints,
  onDispatchTask,
  onDispatchCoopTask,
  onCoopCommand,
  onControlGimbal,
  onRunTemplate,
  onSendCommand,
  onToggleObstacle,
  onClearObstacles,
  onInjectLowBattery,
  onInjectLocLoss,
}) {
  const isUgv = TERMINALS[selectedTerminal].isUgv;
  // alignment prop 现为 link_state（任何模式都有指标）；对齐开关状态看 alignmentMode。
  const margins = autoMast?.quality_margins;
  const config = autoMast?.config;
  const grid = heatmapVisible ? heatmapData : null;
  const selection = autoMast?.position_selection;
  const point = selection?.selected;
  const pairAuto = !replayActive && alignmentMode === 'ugv_pair_auto';
  const gimbalLocked = pairAuto || (autoMast && autoMast.mode !== 'off');
  const collecting = collection && !['COMPLETED', 'CANCELLED', 'FAILED'].includes(collection.phase);
  const demoActive = ['DEPLOYING', 'MOVING', 'HOLDING'].includes(dualAlignDemo?.phase);
  const compareActive = ['PREPARING', 'LOW_RUN', 'HIGH_RUN'].includes(linkCompare?.phase);
  const pairReserved = collecting || demoActive || compareActive;
  const gimbalTerminal = selectedTerminal;
  const gimbalTelemetry = telemetry?.[gimbalTerminal]?.extra;
  const taskOptions = isUgv ? UGV_TASKS : DOG_TASKS;

  const panelBodyRef = useRef(null);
  const compareSummaryRef = useRef(null);
  const [liveTab, setActiveTab] = useState('collect');
  const activeTab = seriesPanel ? 'demo' : liveTab;
  const [showTelemetryDetail, setShowTelemetryDetail] = useState(false);
  const [showAdvanced, setShowAdvanced] = useState(false);

  const [taskType, setTaskType] = useState(taskOptions[0].value);
  const [dwellSec, setDwellSec] = useState(4);
  const [loopCount, setLoopCount] = useState(2);
  const [liftHeight, setLiftHeight] = useState(2.2);
  const [gimbalYaw, setGimbalYaw] = useState(45);
  const [dogPosture, setDogPosture] = useState('TILT_15');
  const [presetWpId, setPresetWpId] = useState('');
  const [coopTargetDist, setCoopTargetDist] = useState(5.0);
  const [manualYaw, setManualYaw] = useState(0);
  const [manualPitch, setManualPitch] = useState(0);
  const [manualLift, setManualLift] = useState(0.8);
  const [alignmentPending, setAlignmentPending] = useState(false);
  const [templatePending, setTemplatePending] = useState(false);
  const [demoPending, setDemoPending] = useState(false);
  const [autoMastPending, setAutoMastPending] = useState(false);

  const runDemoAction = async (demoId) => {
    setDemoPending(true);
    try { await onDualAlignDemo(demoId); }
    finally { setDemoPending(false); }
  };

  useEffect(() => {
    setManualYaw(Math.round(gimbalTelemetry?.gimbal_yaw ?? 0));
    setManualPitch(Math.round(gimbalTelemetry?.gimbal_pitch ?? 0));
    setManualLift(gimbalTelemetry?.lift_height ?? 0.8);
  }, [gimbalTerminal, pairAuto]);

  useEffect(() => {
    setTaskType(TERMINALS[selectedTerminal].isUgv ? 'WAYPOINT_DWELL' : 'TERRAIN_REACH');
  }, [selectedTerminal]);

  useEffect(() => {
    if (sceneData?.waypoints?.length) {
      setPresetWpId(sceneData.waypoints[0].point_id);
    }
  }, [sceneData?.scene_id]);

  // 对比演示跑完、摘要区出现后，把它滚到面板可见位置，避免被压在折叠滚动线下方。
  useEffect(() => {
    if (linkCompare?.summary) {
      compareSummaryRef.current?.scrollIntoView({ behavior: 'smooth', block: 'nearest' });
    }
  }, [linkCompare?.summary]);

  const activeT = telemetry?.[selectedTerminal];
  const commandTerminal = [selectedTerminal, ...Object.keys(TERMINALS)].find((id) =>
    ['MOVING', 'DWELLING', 'PAUSED', 'RETURNING', 'CHARGING', 'ERROR'].includes(telemetry?.[id]?.task_state)
    && !(pairReserved && TERMINALS[id].isUgv)
    && !(coopState?.active && id !== 'ugv_02')
  );
  const commandState = telemetry?.[commandTerminal]?.task_state;
  const canChargeSelected = !pairReserved || !isUgv;

  const handleAddPreset = () => {
    const wp = (sceneData?.waypoints || []).find((w) => w.point_id === presetWpId);
    if (!wp) return;
    onAddWaypoint({
      point_id: wp.point_id,
      name: wp.name,
      x: wp.x,
      y: wp.y,
      z: wp.z || 0,
      yaw: wp.yaw || 0,
      floor_idx: wp.floor_idx ?? 0,
    });
  };

  const handleDispatch = () => {
    const payload = {
      scene_id: sceneData?.scene_id,
      task_type: taskType,
      loop_count: taskType === 'ROUTE_PATROL' ? Number(loopCount) : 1,
      return_to_base: taskType === 'POSTURE_DEMO',
      waypoints:
        taskType === 'AUTO_CHARGE'
          ? []
          : draftWaypoints.map((wp) => {
              const item = {
                point_id: wp.point_id,
                name: wp.name,
                x: wp.x,
                y: wp.y,
                z: wp.z || 0,
                yaw: wp.yaw || 0,
                floor_idx: wp.floor_idx ?? 0,
                dwell_sec: Number(dwellSec),
              };
              if (isUgv && taskType === 'WAYPOINT_DWELL') {
                item.action = { lift_height: Number(liftHeight), gimbal_yaw: Number(gimbalYaw) };
              } else if (!isUgv && taskType === 'POSTURE_DEMO') {
                item.action = { postures: ['STAND', 'CROUCH', 'TILT_15'], posture_hold_sec: 2.0 };
              } else if (!isUgv && taskType === 'TERRAIN_REACH') {
                item.action = { posture: dogPosture };
              }
              return item;
            }),
    };
    onDispatchTask(selectedTerminal, payload);
  };

  // Helper: trigger coop relay to best blind-zone point in current scene
  const runRelayDemo = () => {
    const sid = sceneData?.scene_id;
    const wps = sceneData?.waypoints || [];
    const targetWp =
      sid === 'stairwell_2f'
        ? wps.find((w) => w.point_id === 'P07') || wps.find((w) => (w.floor_idx || 0) > 0)
        : sid === 'hybrid_building'
        ? wps.find((w) => w.point_id === 'P07') || wps.find((w) => w.terrain === 'STAIRS')
        : wps.find((w) => ['STAIRS', 'GRASS_GRAVEL', 'NARROW_PASS'].includes(w.terrain)) || wps[wps.length - 1];
    if (!targetWp) return;
    onDispatchCoopTask?.({
      scene_id: sid,
      coop_type: 'RELAY_HANDOFF',
      dwell_sec: 3.0,
      waypoints: [
        {
          point_id: targetWp.point_id,
          name: targetWp.name,
          x: targetWp.x,
          y: targetWp.y,
          z: targetWp.z || 0,
          yaw: targetWp.yaw || 0,
          floor_idx: targetWp.floor_idx ?? 0,
        },
      ],
    });
  };

  // Helper: trigger coop escort along scene main route
  const runEscortDemo = () => {
    const sid = sceneData?.scene_id;
    const all = sceneData?.waypoints || [];
    let wps = [];
    if (sid === 'campus_mixed') {
      wps = all.filter((w) => ['P02', 'P03', 'P04'].includes(w.point_id));
    } else if (sid === 'corridor_lab') {
      wps = all.filter((w) => ['P02', 'P04', 'P06'].includes(w.point_id));
    } else {
      wps = all.filter((w) => w.terrain === 'FLAT_ROAD' && (w.floor_idx || 0) === 0).slice(1, 4);
    }
    if (!wps.length) return;
    onDispatchCoopTask?.({
      scene_id: sid,
      coop_type: 'ESCORT_TRACK',
      leader_id: 'dog_01',
      follower_id: 'ugv_01',
      target_distance_m: Number(coopTargetDist),
      loop_count: 1,
      waypoints: wps.map((w) => ({
        point_id: w.point_id,
        name: w.name,
        x: w.x,
        y: w.y,
        z: w.z || 0,
        yaw: w.yaw || 0,
        floor_idx: w.floor_idx ?? 0,
        dwell_sec: 1.0,
      })),
    });
  };

  // Helper: test UGV heterogeneous terrain rejection directly
  const runUgvRejectDemo = () => {
    const sid = sceneData?.scene_id;
    const wps = sceneData?.waypoints || [];
    const forbidden =
      sid === 'stairwell_2f'
        ? wps.find((w) => (w.floor_idx || 0) > 0)
        : wps.find((w) => ['STAIRS', 'GRASS_GRAVEL', 'NARROW_PASS'].includes(w.terrain));
    if (!forbidden) return;
    onSelectTerminal('ugv_01');
    onDispatchTask('ugv_01', {
      scene_id: sid,
      task_type: 'WAYPOINT_DWELL',
      waypoints: [
        {
          point_id: forbidden.point_id,
          name: forbidden.name,
          x: forbidden.x,
          y: forbidden.y,
          z: forbidden.z || 0,
          floor_idx: forbidden.floor_idx ?? 0,
          dwell_sec: 2,
        },
      ],
    });
  };

  const sid = sceneData?.scene_id;
  const cards = activeTab === 'demo' ? sceneTasks(sceneData) : [];
  const followAvailable = ['corridor_lab', 'campus_mixed'].includes(sid);
  const relay = { stairwell_2f: '跨楼接力', campus_mixed: '草坪接力', hybrid_building: '台阶接力' }[sid];
  const reject = { stairwell_2f: '楼层禁行', campus_mixed: '草坪禁行', corridor_lab: '窄道禁行' }[sid];
  const pairUnavailable = pairReserved || coopState?.active || (autoMast && autoMast.mode !== 'off')
    || ['ugv_01', 'ugv_02'].some(id => telemetry?.[id]?.task_state !== 'IDLE' || telemetry?.[id]?.task_id);
  const runTemplate = async (template) => {
    if (readOnly || templatePending) return;
    setTemplatePending(true);
    try { await onRunTemplate(template); }
    finally { setTemplatePending(false); }
  };
  const renderDemoCard = ({ key, title, desc, executor, group, disabled, onClick }) => {
    const terminal = TERMINALS[executor];
    const label = terminal?.label ?? (group === 'coop' ? '车狗协同' : group === 'pair' ? '双车' : null);
    const labelType = terminal ? (terminal.isUgv ? 'ugv' : 'dog') : 'joint';
    return (
      <button key={key} className="demo-card" disabled={readOnly || disabled} onClick={onClick}>
        <span className="demo-card-heading">
          <strong>{title}</strong>
          {label && <span className={`demo-executor ${labelType}`}>{label}</span>}
        </span>
        <small>{desc}</small>
      </button>
    );
  };

  // L 形走廊在默认出生点无法生成安全短路线，不把失败入口当成可用预设。
  const trackingDemo = sid && sid !== 'l_corridor' && (
    <>
      {renderDemoCard({
        key: 'dual-align', title: '双车动态对准演示', group: 'pair',
        desc: pairUnavailable ? '需两车待命、无协同任务，升杆模式切至冻结脚本' : '高低差部署，移动中跟踪双车天线',
        disabled: demoPending || pairUnavailable, onClick: () => runDemoAction(),
      })}
      {!demoActive && dualAlignDemo?.scene_id === sid && dualAlignDemo?.message && (
        <small className="muted" role="status">{dualAlignDemo.message}</small>
      )}
    </>
  );

  return (
    <div className="right-panel-wrap">
      <button
        className="panel-collapse-btn"
        aria-label={collapsed ? '展开操作面板' : '收起操作面板'}
        aria-controls="operations-panel" aria-expanded={!collapsed}
        title={collapsed ? '展开操作面板' : '收起操作面板（全屏看 3D）'}
        onClick={onToggleCollapse}
      >
        {collapsed ? '◀' : '▶'}
      </button>

      <aside id="operations-panel" hidden={collapsed} className={`right-panel ${collapsed ? 'collapsed' : ''}`}>
        <header className="panel-header-cards">
          <div className="panel-header-row">
            <strong>{seriesPanel && telemetry && !Object.keys(telemetry).length ? '固定站点实验' : '终端状态'}</strong>
            {readOnly && <span className="panel-readonly" role="status">{replayActive ? '历史回放 · 只读' : '遥测未就绪 · 只读'}</span>}
            <button type="button" onClick={onOpenHistory}>运行记录</button>
          </div>
          <div className="terminal-tabs" aria-label="终端切换">
            {Object.entries(TERMINALS).filter(([id]) => !seriesPanel || telemetry?.[id]).map(([id, { color }]) => {
              const terminal = telemetry?.[id];
              const state = terminal?.task_state;
              const stateLabel = STATE_LABELS[state] || state || '等待遥测';
              const batteryPct = Number.isFinite(terminal?.battery_pct) ? Math.round(terminal.battery_pct) : null;
              const battery = batteryPct == null ? '—' : `${batteryPct}%`;
              const live = liveTerminals?.[id];
              const liveState = live?.task_state;
              const liveStateLabel = STATE_LABELS[liveState] ?? liveState ?? '等待遥测';
              const liveBattery = Number.isFinite(live?.battery_pct) ? `${Math.round(live.battery_pct)}%` : '—';
              const cardLabel = seriesPanel
                ? `${id} 仿真${stateLabel}，仿真电量 ${battery}，实时${liveStateLabel}，实时电量 ${liveBattery}`
                : `${id} ${stateLabel} ${battery}`;
              return (
                <button key={id} type="button" className="terminal-card"
                  aria-pressed={selectedTerminal === id}
                  aria-label={cardLabel}
                  title={seriesPanel ? '实时状态来自自由仿真终端遥测' : stateLabel} style={{ '--terminal-color': color }}
                  onClick={() => { onSelectTerminal(id); onFocusTerminal?.(id); }}>
                  <span className="terminal-card-row">
                    <span className="terminal-dot" data-state={state} />
                    <strong>{id}</strong>
                    <span className={`state-pill ${state || ''}`}>{seriesPanel && '仿真 '}{STATE_SHORT[state] || '—'}</span>
                  </span>
                  <span className="terminal-card-row">
                    {seriesPanel && <span>仿真电量</span>}
                    <span className="terminal-battery">{battery}</span>
                    {(!seriesPanel || batteryPct != null) && (
                      <span className="terminal-battery-bar" aria-hidden="true">
                        <span style={{ width: `${batteryPct ?? 0}%` }} />
                      </span>
                    )}
                  </span>
                  {seriesPanel && (
                    <span className="terminal-card-row">
                      <span>实时</span>
                      <span>{STATE_SHORT[liveState] ?? liveStateLabel}</span>
                      <span className="terminal-battery">{liveBattery}</span>
                    </span>
                  )}
                </button>
              );
            })}
          </div>
        </header>

        <nav className="panel-tabs" aria-label="控制面板">
          {PANEL_TABS.map(([tab, title]) => (
            <button key={tab} className={`tab-btn ${activeTab === tab ? 'active' : ''}`}
              aria-pressed={activeTab === tab}
              onClick={() => {
                if (seriesPanel && tab !== 'demo') onExitSeries?.();
                setActiveTab(tab);
                if (panelBodyRef.current) panelBodyRef.current.scrollTop = 0;
              }}>
              {title}
            </button>
          ))}
        </nav>

        <div className="panel-scroll-body" ref={panelBodyRef}>
          {seriesPanel || <>
          {activeTab === 'survey' && sceneData && <SurveyPanel key={sceneData.scene_id} scene={sceneData} readOnly={readOnly} />}
          <div className="panel-stack" hidden={activeTab !== 'collect'}>
            <section className="step-block">
              <div className="step-head">
                <span>通信指标 · ugv_01 ↔ ugv_02</span>
                <button
                  role="switch"
                  aria-label="双车天线对齐"
                  aria-checked={pairAuto}
                  className={pairAuto ? 'active' : ''}
                  disabled={readOnly || alignmentPending || pairReserved || Boolean(coopState?.active)}
                  title={coopState?.active ? '请先结束车狗协同任务' : undefined}
                  onClick={async () => {
                    setAlignmentPending(true);
                    try { await onToggleAlignment(!pairAuto); }
                    finally { setAlignmentPending(false); }
                  }}
                >
                  {replayActive ? '回放只读' : pairAuto ? '天线自动对齐' : '天线手动'}
                </button>
              </div>
              {alignment && (
                <div className="link-hero">
                  <div className="link-hero-snr">
                    <span className="link-hero-value">{alignment.snr_db?.toFixed(2)}</span>
                    <span className="link-hero-unit">dB {replayActive ? '历史回放 SNR' : readOnly ? '最近一帧 SNR' : '实时 SNR'}</span>
                    <span className={`grade-pill grade-${alignment.link_grade === '优' ? 'good' : alignment.link_grade === '中' ? 'mid' : 'poor'}`}>{alignment.link_grade}</span>
                  </div>
                  <div className="link-hero-meta">
                    <span className={alignment.los_status === 'NLoS' ? 'los-nlos' : 'los-los'}>
                      {alignment.los_status === 'NLoS' ? `NLoS · 遮挡 ${alignment.blocked_walls} 堵` : 'LoS · 无遮挡'}
                    </span>
                    <span>杆高 {alignment.ugv_01_mast_m?.toFixed(2)} / {alignment.ugv_02_mast_m?.toFixed(2)} m</span>
                  </div>
                  {!alignment.is_aligned && (
                    <div className="link-hero-note">天线未对准，SNR 含对准损耗；开启自动对齐或自动恢复后再判定遮挡。</div>
                  )}
                  {alignment.blockers?.length > 0 && (
                    <ul className="blocker-list">
                      {alignment.blockers.map((b) => (
                        <li key={b.blocker_id}>
                          <i />{b.label} · 交点 ({b.x.toFixed(1)}, {b.y.toFixed(1)}, 高 {b.z.toFixed(2)} m) · 顶高 {b.top_z.toFixed(2)} m
                        </li>
                      ))}
                    </ul>
                  )}
                </div>
              )}
              {alignment && (
                <details className="link-details">
                  <summary>链路细节（距离 / 路损 / 角误差 / 速率）</summary>
                <div className="kv-grid">
                  <div className="kv-item"><span className="kv-label">板面距离</span><span className="kv-val">{Number.isFinite(alignment.distance_3d_m) ? `${alignment.distance_3d_m.toFixed(2)} m` : '—'}</span></div>
                  <div className="kv-item"><span className="kv-label">对齐 / 视距</span><span className={`state-pill ${alignment.los_status === 'NLoS' ? 'ERROR' : alignment.is_aligned ? 'CHARGING' : 'PAUSED'}`}>{alignment.is_aligned ? '已对齐' : '对齐中'} · {alignment.los_status}</span></div>
                  <div className="kv-item"><span className="kv-label">总路损</span><span className="kv-val">{alignment.path_loss_db == null ? '—' : `${alignment.path_loss_db.toFixed(1)} dB`}</span></div>
                  <div className="kv-item"><span className="kv-label">质量等级</span><span className={`state-pill grade-${alignment.link_grade === '优' ? 'good' : alignment.link_grade === '中' ? 'mid' : alignment.link_grade === '差' ? 'poor' : 'na'}`}>{alignment.link_grade || '—'}</span></div>
                  {['ugv_01','ugv_02'].map((id) => (
                    <div className="kv-item" key={id}>
                      <span className="kv-label">{id} 角误差</span>
                      <span className="kv-val">{alignment[`${id}_angle_error_deg`] == null ? '—' : `${alignment[`${id}_angle_error_deg`].toFixed(2)}°`}</span>
                    </div>
                  ))}
                </div>
                <small className="muted" style={{ display: 'block' }}>速率 {fmtMbps(alignment.rate_mbps)}（理论上限{alignment.rate_capped ? '，已撞模型封顶，看 SNR' : ''}）</small>
                </details>
              )}
              {alignment && alignment.path_loss_fs_db != null && (
                <details className="link-budget">
                  <summary>链路预算与参数（后端计算 · {alignment.parameter_source_label || '模型假设·未核实'}）</summary>
                  <div className="kv-grid">
                    <div className="kv-item"><span className="kv-label">发射功率</span><span className="kv-val">{fmtDbm(alignment.tx_power_dbm)}</span></div>
                    <div className="kv-item"><span className="kv-label">发射天线增益（模型假设）</span><span className="kv-val">{alignment.tx_gain_dbi == null ? '—' : `${alignment.tx_gain_dbi} dBi`}</span></div>
                    <div className="kv-item"><span className="kv-label">接收天线增益（模型假设）</span><span className="kv-val">{alignment.rx_gain_dbi == null ? '—' : `${alignment.rx_gain_dbi} dBi`}</span></div>
                    <div className="kv-item"><span className="kv-label">自由空间损耗</span><span className="kv-val">{fmtDb(alignment.path_loss_fs_db)}</span></div>
                    <div className="kv-item"><span className="kv-label">双侧对准损耗（ugv_01 / ugv_02）</span><span className="kv-val">{fmtDb(alignment.align_loss_a_db)} / {fmtDb(alignment.align_loss_b_db)}（合计 {fmtDb(alignment.align_loss_total_db)}）</span></div>
                    <div className="kv-item"><span className="kv-label">遮挡附加损耗</span><span className="kv-val">{fmtDb(alignment.nlos_loss_db)}</span></div>
                    <div className="kv-item"><span className="kv-label">总路损</span><span className="kv-val">{fmtDb(alignment.path_loss_db)}</span></div>
                    <div className="kv-item"><span className="kv-label">接收功率</span><span className="kv-val">{fmtDbm(alignment.rx_power_dbm)}</span></div>
                    <div className="kv-item"><span className="kv-label">噪声功率</span><span className="kv-val">{fmtDbm(alignment.noise_dbm)}</span></div>
                    <div className="kv-item"><span className="kv-label">SNR</span><span className="kv-val">{fmtDb(alignment.snr_db)}</span></div>
                    <div className="kv-item"><span className="kv-label">通信质量等级（展示分级）</span><span className="kv-val">{alignment.link_grade || '—'}（优 ≥{alignment.grade_snr_good_db} / 中 {alignment.grade_snr_fair_db}–{alignment.grade_snr_good_db} / 差 &lt;{alignment.grade_snr_fair_db} dB）</span></div>
                    <div className="kv-item"><span className="kv-label">到“优”下限裕量（等级裕量）</span><span className="kv-val">{fmtDb(alignment.link_margin_grade_db)}</span></div>
                    <div className="kv-item"><span className="kv-label">理论容量（香农未封顶）</span><span className="kv-val">{fmtMbps(alignment.theoretical_capacity_mbps)}</span></div>
                    <div className="kv-item"><span className="kv-label">封顶状态</span><span className="kv-val">{alignment.rate_capped ? `已封顶 ${fmtMbps(alignment.rate_cap_mbps)}（仅模型封顶）` : `未封顶（上限 ${fmtMbps(alignment.rate_cap_mbps)}）`}</span></div>
                  </div>
                  <small className="muted" style={{ display: 'block' }}>
                    分解恒等式：总路损 = 自由空间损耗 + 双侧对准损耗 + 遮挡附加损耗；接收功率与 SNR 由后端预算链输出。
                    天线增益与采集器射频增益（占位，不驱动链路模型）是不同参数。
                  </small>
                  {linkParamsStatus && (
                    <small className="muted" style={{ display: 'block' }}>
                      参数源：{linkParamsStatus.effective_source}；{linkParamsStatus.source_summary}
                      {linkParamsStatus.params_stale ? '；警告：参数文件已改但后端未重启（params_stale），当前计算仍用已加载参数' : ''}
                      {linkParamsStatus.has_parameter_drift ? `；参数漂移/同名标记 ${linkParamsStatus.drift_warning_count} 项（见运行记录参数快照）` : ''}
                    </small>
                  )}
                </details>
              )}
              {pairAuto && alignment && (
                <div className="align-duration" role="status">
                  {alignment.is_aligned && alignment.last_align_duration_s != null
                    ? `本次对准耗时 ${alignment.last_align_duration_s.toFixed(1)} s（${alignment.last_align_includes_mast ? '含升杆' : '纯转云台'}）`
                    : '天线对齐中…'}
                </div>
              )}
            </section>
            <DecisionTimeline
              logs={logs}
              autoMast={autoMast}
              selectedEventId={selectedEventId}
              onSelectEvent={onSelectEvent}
            />
            <section className="step-block comm-controls" aria-label="自主单端升杆恢复">
              <div className="step-head">
                <span>单端升杆恢复 · ugv_01</span>
                <small>目标裕量 {fmtDb(margins?.margin_to_target_db)}</small>
              </div>
              <div className="btn-grid" role="group" aria-label="自动升杆模式">
                {AUTO_MAST_MODES.map(([mode, label]) => (
                  <button key={mode} type="button"
                    className={autoMast?.mode === mode ? 'active' : ''}
                    aria-pressed={autoMast?.mode === mode}
                    disabled={readOnly || autoMastPending}
                    onClick={async () => {
                      setAutoMastPending(true);
                      try { await onAutoMastMode(mode); }
                      finally { setAutoMastPending(false); }
                    }}>
                    {label}
                  </button>
                ))}
              </div>
              <label className="toggle-row">
                <input type="checkbox" disabled={readOnly || autoMastPending} checked={positionSelectionEnabled}
                  onChange={async (e) => {
                    const enabled = e.target.checked;
                    onPositionSelectionEnabled?.(enabled);
                    if (autoMast && autoMast.mode !== 'off') {
                      setAutoMastPending(true);
                      try {
                        await onAutoMastMode(autoMast.mode, {
                          position_selection_enabled: enabled ? 1 : 0,
                        });
                      } finally { setAutoMastPending(false); }
                    }
                  }} />
                <span>升杆无效时自动选点移动</span>
              </label>
              <div className="comm-limits" aria-label="SNR 演示门限">
                <span>触发 <b>{margins?.trigger_snr_db == null ? '—' : `< ${margins.trigger_snr_db} dB`}</b></span>
                <span>恢复 <b>{margins?.recovery_snr_db == null ? '—' : `> ${margins.recovery_snr_db} dB`}</b></span>
                <span>目标 <b>{margins?.target_snr_db == null ? '—' : `${margins.target_snr_db} dB`}</b></span>
              </div>
              <small>演示门限不代表断链；{alignment?.rate_cap_mbps ?? '—'} Mbps 仅为模型上限。</small>
              <details className="comm-help">
                <summary>恢复流程与判定条件</summary>
                <p>仅监测模式不干预行驶。自动恢复时，SNR 低于触发门限持续 {margins?.trigger_hold_s ?? '—'} s 后停车复测，仍未恢复才升杆至 {config?.target_mast_m ?? '—'} m。</p>
                <p>两端对准误差均 ≤ {config?.align_threshold_deg ?? '—'}°，SNR 高于恢复门限持续 {margins?.recovery_hold_s ?? '—'} s 后确认恢复。目标裕量是当前 SNR 减目标值，不是通信等级裕量。</p>
                <p>若升杆未恢复且允许选点，控制器按附近候选点评分择点移动。人工暂停或取消优先，不自动续行。</p>
              </details>
            </section>
            <section className="step-block comm-controls" aria-label="通信感知选点与覆盖热力图">
              <div className="step-head">
                <span>通信感知选点 · 覆盖热力图</span>
                {grid && <small role="status">仿真 {grid.sim_time_s ?? '—'} s</small>}
              </div>
              <div className="btn-grid-2" role="group" aria-label="热力图开关">
                <button type="button" className={heatmapVisible ? 'active' : ''}
                  aria-pressed={heatmapVisible} disabled={readOnly || heatmapLoading}
                  onClick={() => onToggleHeatmap?.(!heatmapVisible)}>
                  {heatmapVisible ? '关闭热力图' : '打开热力图'}
                </button>
                <button type="button" disabled={readOnly || heatmapLoading || !heatmapVisible}
                  onClick={() => onRefreshHeatmap?.()}>
                  {heatmapLoading ? '计算中…' : '刷新热力图'}
                </button>
              </div>
              <small>网格预测 · 杆高 {grid ? grid.mast_m ?? '—' : 2.2} m · 双端理想对准</small>
              {heatmapVisible && !heatmapLoading && !grid && (
                <small role="status">暂无当前场景的预测数据，请刷新热力图。</small>
              )}
              <details className="comm-help">
                <summary>{grid ? '预测依据与图例' : '预测依据'}</summary>
                <p>后端固定参考端，逐格预测另一端的 SNR。网格反映计算时的场景，不随车辆实时更新。</p>
                {grid && (
                  <>
                    <p>{grid.scene_id ?? '—'} · 参考端 ({grid.reference_position?.x ?? '—'}, {grid.reference_position?.y ?? '—'})
                      {' · '}{grid.cells?.length ?? '—'} 格 · 步长 {grid.step_m ?? '—'} m</p>
                    <ul className="comm-legend" aria-label="预测 SNR 图例">
                      <li><i style={{ background: '#22c55e' }} />绿：高于恢复门限（{grid.recovery_snr_db ?? '—'} dB）</li>
                      <li><i style={{ background: '#a3e635' }} />黄绿：触发至恢复门限，含两端</li>
                      <li><i style={{ background: '#f59e0b' }} />琥珀：≥ 40 dB 且低于触发门限（{grid.trigger_snr_db ?? '—'} dB）</li>
                      <li><i style={{ background: '#ef4444' }} />红：低于 40 dB</li>
                    </ul>
                  </>
                )}
              </details>
              {point && (
                <>
                  <small role="status">
                    选中点 ({point.x ?? '—'}, {point.y ?? '—'})
                    {selection.actual_move_distance_m != null && ` · 实际移动 ${selection.actual_move_distance_m} m`}
                    <br />预测 SNR：高杆 {point.predicted_snr_high_db ?? '—'} / 低杆 {point.predicted_snr_low_db ?? '—'} dB
                    {selection.retest_snr_db != null && (
                      <><br />复测 SNR：{selection.retest_snr_db} dB（杆高 {selection.retest_mast_m ?? '—'} m）</>
                    )}
                  </small>
                  <details className="comm-help">
                    <summary>候选点与评分</summary>
                    <p>{point.los_status ?? '—'}
                      {' · '}路径 {point.path_length_m ?? '—'} m · 评分 {point.score ?? '—'}</p>
                    {(selection.top_candidates || []).slice(0, 5).map(c => (
                      <p key={`${c.rank}-${c.x}-${c.y}`}>
                        {c.rank}. ({c.x}, {c.y}) · {c.predicted_snr_high_db ?? '—'} dB
                        {' · '}{c.path_length_m ?? '—'} m · 评分 {c.score ?? '—'}
                      </p>
                    ))}
                    {selection.score_formula && <p>{selection.score_formula}</p>}
                  </details>
                </>
              )}
              {selection?.status === 'no_solution' && (
                <small role="alert" style={{ display: 'block' }}>
                  选点无解：附近无可达恢复点，保持停车报告失败（未移动）。
                </small>
              )}
            </section>
            <ExperimentPanel readOnly={readOnly} ensureScene={ensureExperimentScene} experiment={experiment}
              onUpdate={onExperimentUpdate} />
            <CollectionPanel readOnly={readOnly} pairUnavailable={pairUnavailable} key={sceneData?.scene_id} scene={sceneData} collection={collection}
              onUpdate={onCollectionUpdate} onResync={onCollectionResync} />
            {sid === 'corridor_lab' && <section className="step-block" aria-label="冻结双端升杆对比">
              <div className="step-head"><span>冻结双端升杆对比</span></div>
              <small className="muted">同一对点位，杆高 0.8 m vs 2.2 m 各跑一次定点采集（corridor_lab，遮挡：走廊南侧临时箱，顶高 1.05 m）。</small>
              <button className="btn-primary action-button" type="button"
                disabled={readOnly || (!compareActive && pairUnavailable)}
                onClick={onLinkCompare}>
                <strong>{compareActive ? '取消对比演示' : '开始链路对比演示'}</strong>
                <small>{compareActive ? '正在跑两段定点采集' : '低杆 NLoS → 升杆 → 高杆 LoS'}</small>
              </button>
              {linkCompare && linkCompare.phase !== 'DONE' && linkCompare.message && (
                <small role="status">{linkCompare.message}{compareActive ? ` · 已用 ${linkCompare.elapsed_s} s` : ''}</small>
              )}
              {linkCompare?.summary && (
                <div className="compare-summary" ref={compareSummaryRef}>
                  <div className="kv-grid">
                    <div className="kv-item"><span className="kv-label">低杆 0.8 m · LoS 占比</span><span className="kv-val">{linkCompare.summary.low.los_ratio == null ? '—' : `${Math.round(linkCompare.summary.low.los_ratio * 100)}%`}</span></div>
                    <div className="kv-item"><span className="kv-label">高杆 2.2 m · LoS 占比</span><span className="kv-val">{linkCompare.summary.high.los_ratio == null ? '—' : `${Math.round(linkCompare.summary.high.los_ratio * 100)}%`}</span></div>
                    <div className="kv-item"><span className="kv-label">低杆 · 平均路损</span><span className="kv-val">{linkCompare.summary.low.avg_path_loss_db == null ? '—' : `${linkCompare.summary.low.avg_path_loss_db.toFixed(1)} dB`}</span></div>
                    <div className="kv-item"><span className="kv-label">高杆 · 平均路损</span><span className="kv-val">{linkCompare.summary.high.avg_path_loss_db == null ? '—' : `${linkCompare.summary.high.avg_path_loss_db.toFixed(1)} dB`}</span></div>
                    <div className="kv-item"><span className="kv-label">低杆 · 平均 SNR</span><span className="kv-val">{linkCompare.summary.low.avg_snr_db == null ? '—' : `${linkCompare.summary.low.avg_snr_db.toFixed(1)} dB`}</span></div>
                    <div className="kv-item"><span className="kv-label">高杆 · 平均 SNR</span><span className="kv-val">{linkCompare.summary.high.avg_snr_db == null ? '—' : `${linkCompare.summary.high.avg_snr_db.toFixed(1)} dB`}</span></div>
                    <div className="kv-item"><span className="kv-label">低杆 · 平均速率</span><span className="kv-val">{linkCompare.summary.low.avg_rate_mbps == null ? '—' : `${linkCompare.summary.low.avg_rate_mbps.toFixed(0)} Mbps`}</span></div>
                    <div className="kv-item"><span className="kv-label">高杆 · 平均速率</span><span className="kv-val">{linkCompare.summary.high.avg_rate_mbps == null ? '—' : `${linkCompare.summary.high.avg_rate_mbps.toFixed(0)} Mbps`}</span></div>
                    <div className="kv-item"><span className="kv-label">低杆 · 平均穿墙数</span><span className="kv-val">{linkCompare.summary.low.avg_blocked_walls == null ? '—' : `${linkCompare.summary.low.avg_blocked_walls.toFixed(1)} 堵`}</span></div>
                    <div className="kv-item"><span className="kv-label">高杆 · 平均穿墙数</span><span className="kv-val">{linkCompare.summary.high.avg_blocked_walls == null ? '—' : `${linkCompare.summary.high.avg_blocked_walls.toFixed(1)} 堵`}</span></div>
                  </div>
                  <div className="align-duration" role="status">
                    {`Δ路损 ${linkCompare.summary.delta.path_loss_db == null ? '—' : `${linkCompare.summary.delta.path_loss_db.toFixed(1)} dB`} · ΔSNR ${linkCompare.summary.delta.snr_db == null ? '—' : `${linkCompare.summary.delta.snr_db.toFixed(1)} dB`} · Δ速率 ${linkCompare.summary.delta.rate_mbps == null ? '—' : `${linkCompare.summary.delta.rate_mbps.toFixed(0)} Mbps`}${linkCompare.summary.delta.shannon_uncapped_mbps == null ? '' : ` · Δ香农（未封顶）${linkCompare.summary.delta.shannon_uncapped_mbps.toFixed(0)} Mbps`}`}
                  </div>
                  <small className="muted">Δ速率 = 0 是预期：两次都撞 100 Mbps 模型封顶，升杆有效看 Δ路损 / ΔSNR。点位 ugv_01 (20.5, 8.9) / ugv_02 (25.0, 8.9)，各 {linkCompare.summary.low.sample_count} 个样本。</small>
                  {linkCompare.summary.low.avg_nlos_loss_db != null && (
                    <small className="muted" style={{ display: 'block' }}>
                      平均遮挡附加损耗：低杆 {fmtDb(linkCompare.summary.low.avg_nlos_loss_db)} → 高杆 {fmtDb(linkCompare.summary.high.avg_nlos_loss_db)}
                      （Δ {fmtDb(linkCompare.summary.delta.nlos_loss_db)}）；平均自由空间损耗低杆 {fmtDb(linkCompare.summary.low.avg_path_loss_fs_db)} / 高杆 {fmtDb(linkCompare.summary.high.avg_path_loss_fs_db)}。
                    </small>
                  )}
                  <small className="muted">
                    <a href={api.exportRun(linkCompare.summary.low.run_id, 'csv')} download>低杆 CSV</a>
                    {' · '}
                    <a href={api.exportRun(linkCompare.summary.high.run_id, 'csv')} download>高杆 CSV</a>
                  </small>
                </div>
              )}
            </section>}
            {trackingDemo && <section className="step-block" aria-label="动态对准">{trackingDemo}</section>}
          </div>

          {activeTab === 'demo' && (
            <fieldset disabled={readOnly} className="panel-stack">
              <section className="panel-stack">
                <h2 className="panel-group-title">场景任务 · {sceneData?.name}</h2>
                {!cards.length && <small className="muted">当前场景未配置任务模板，可在下方自定义任务。</small>}
                {cards.map(card => renderDemoCard({
                  ...card, disabled: card.disabled || templatePending,
                  onClick: () => runTemplate(card.template),
                }))}
                {trackingDemo}
                {reject && renderDemoCard({
                  key: 'reject', title: reject + '测试', executor: 'ugv_01',
                  desc: '下发禁行点，验证无人车拒绝该目标', onClick: runUgvRejectDemo,
                })}
              </section>

              {(followAvailable || relay) && <section className="panel-stack">
                <h2 className="panel-group-title">车狗协同</h2>
                {followAvailable && <div className="step-block">
                  <div className="form-row" style={{ marginBottom: 0 }}>
                  <label htmlFor="follow-distance">跟随目标间距</label>
                  <input
                    id="follow-distance"
                    type="range"
                    min="3.0"
                    max="12.0"
                    step="0.5"
                    value={coopTargetDist}
                    onChange={(e) => setCoopTargetDist(Number(e.target.value))}
                  />
                  <span style={{ fontSize: 12, fontWeight: 700, minWidth: 38, textAlign: 'right' }}>
                    {coopTargetDist.toFixed(1)}m
                  </span>
                </div>
                </div>}
                {followAvailable && renderDemoCard({
                  key: 'escort', title: '车狗定距跟随', group: 'coop',
                  desc: '机器狗领航，无人车定距跟随并对准', onClick: runEscortDemo,
                })}
                {relay && renderDemoCard({
                  key: 'relay', title: relay, group: 'coop',
                  desc: '无人车升杆中继，机器狗进入盲区', onClick: runRelayDemo,
                })}
              </section>}

              <section className="panel-stack">
                <h2 className="panel-group-title">自定义任务</h2>
                <div className="step-block">
                  <div className="step-head">
                    <span>
                      选择执行终端
                    </span>
                  </div>
                  <div className="btn-grid-2">
                    {Object.entries(TERMINALS).map(([id, { label }]) => (
                      <button key={id} aria-pressed={id === selectedTerminal} className={id === selectedTerminal ? 'active' : ''}
                        onClick={() => onSelectTerminal(id)}>
                        {label}
                      </button>
                    ))}
                  </div>
                </div>

                <div className="step-block">
                  <div className="step-head">
                    <span>
                      选择目标点 / 路线
                    </span>
                    {draftWaypoints.length > 0 && (
                      <button style={{ padding: '2px 6px', fontSize: 11 }} onClick={onClearWaypoints}>
                        清空
                      </button>
                    )}
                  </div>

                  <button
                    className={pickMode ? 'active' : ''}
                    style={{ width: '100%', marginBottom: 8, padding: '7px 10px' }}
                    onClick={onTogglePickMode}
                  >
                    {pickMode ? '✓ 地图选点已开启（点击画布加点 · Esc 退出）' : '＋ 开启地图选点模式'}
                  </button>

                  <div className="form-row">
                    <select aria-label="预设点" value={presetWpId} onChange={(e) => setPresetWpId(e.target.value)}>
                      {(sceneData?.waypoints || []).map((w) => (
                        <option key={w.point_id} value={w.point_id}>
                          {w.point_id} · {w.name} ({TERRAIN_LABELS[w.terrain] || w.terrain})
                        </option>
                      ))}
                    </select>
                    <button onClick={handleAddPreset}>添加预设点</button>
                  </div>

                  <div className="wp-list" style={{ marginBottom: 0 }}>
                    {draftWaypoints.length === 0 ? (
                      <div style={{ color: '#94a3b8', textAlign: 'center', padding: '8px 4px' }}>
                        尚未添加航点，可开启地图选点或选择预设点
                      </div>
                    ) : (
                      draftWaypoints.map((wp, idx) => (
                        <div key={`${wp.point_id}_${idx}`} className="wp-row">
                          <span>
                            #{idx + 1} <strong>{wp.name || wp.point_id}</strong> ({wp.x.toFixed(1)}, {wp.y.toFixed(1)}, F
                            {(wp.floor_idx ?? 0) + 1})
                          </span>
                          <button
                            style={{ padding: '1px 5px', fontSize: 10 }}
                            aria-label={`移除航点 ${idx + 1}`} onClick={() => onRemoveWaypoint(idx)}
                          >
                            ×
                          </button>
                        </div>
                      ))
                    )}
                  </div>
                </div>

                <div className="step-block">
                  <div className="step-head">
                    <span>
                      任务模式与下发
                    </span>
                  </div>

                  <div className="form-row">
                    <label>任务模式</label>
                    <select aria-label="任务模式" value={taskType} onChange={(e) => setTaskType(e.target.value)}>
                      {taskOptions.map((o) => (
                        <option key={o.value} value={o.value}>
                          {o.label}
                        </option>
                      ))}
                    </select>
                  </div>

                  {taskType !== 'AUTO_CHARGE' && (
                    <>
                      <button
                        className="details-toggle"
                        style={{ marginBottom: showAdvanced ? 6 : 8 }}
                        aria-expanded={showAdvanced} onClick={() => setShowAdvanced((v) => !v)}
                      >
                        {showAdvanced ? '▼ 收起高级参数' : '▶ 高级参数（停泊秒数 / 升杆 / 姿态，已设默认值）'}
                      </button>

                      {showAdvanced && (
                        <div style={{ marginBottom: 8 }}>
                          <div className="form-row">
                            <label>停泊秒数</label>
                            <input
                              type="number"
                              min="0"
                              max="30"
                              aria-label="停泊秒数" value={dwellSec}
                              onChange={(e) => setDwellSec(e.target.value)}
                            />
                            {taskType === 'ROUTE_PATROL' && (
                              <>
                                <label style={{ minWidth: 36 }}>圈数</label>
                                <input
                                  type="number"
                                  min="1"
                                  max="10"
                                  aria-label="圈数" value={loopCount}
                                  onChange={(e) => setLoopCount(e.target.value)}
                                />
                              </>
                            )}
                          </div>

                          {isUgv && taskType === 'WAYPOINT_DWELL' && (
                            <div className="form-row">
                              <label>升杆高度</label>
                              <input
                                type="number"
                                step="0.1"
                                min="0.8"
                                max="2.5"
                                aria-label="升杆高度" value={liftHeight}
                                onChange={(e) => setLiftHeight(e.target.value)}
                              />
                              <label style={{ minWidth: 42 }}>云台°</label>
                              <input
                                type="number"
                                step="15"
                                min="-180"
                                max="180"
                                aria-label="云台角度" value={gimbalYaw}
                                onChange={(e) => setGimbalYaw(e.target.value)}
                              />
                            </div>
                          )}

                          {!isUgv && taskType === 'TERRAIN_REACH' && (
                            <div className="form-row">
                              <label>到点姿态</label>
                              <select aria-label="到点姿态" value={dogPosture} onChange={(e) => setDogPosture(e.target.value)}>
                                <option value="STAND">站立待命</option>
                                <option value="CROUCH">匍匐下蹲</option>
                                <option value="TILT_15">前倾 15°</option>
                              </select>
                            </div>
                          )}
                        </div>
                      )}
                    </>
                  )}

                  <button
                    className="btn-primary action-button"
                    disabled={readOnly || (taskType !== 'AUTO_CHARGE' && draftWaypoints.length === 0)}
                    onClick={handleDispatch}
                  >
                    <strong>下发任务</strong>
                    <small>执行终端 {selectedTerminal}</small>
                  </button>
                </div>
              </section>
            </fieldset>
          )}

          {activeTab === 'manual' && (
            <div className="panel-stack">
              {isUgv && (
                <div className="step-block">
                  <div className="step-head" style={{ marginBottom: 6 }}>
                    <span>{gimbalTerminal} 升降杆与云台</span>
                    <span
                      className={`state-pill ${
                        gimbalTelemetry?.align_state === 'LOCKED'
                          ? 'CHARGING'
                          : gimbalTelemetry?.align_state === 'ALIGNING'
                          ? 'PAUSED'
                          : ''
                      }`}
                    >
                      {ALIGN_LABELS[gimbalTelemetry?.align_state || 'IDLE']}
                    </span>
                  </div>
                  <div style={{ display: 'flex', justifyContent: 'space-between', fontSize: 11.5, color: '#475569', marginBottom: 6 }}>
                    <span>
                      方位角： <strong>{Math.round(gimbalTelemetry?.gimbal_yaw ?? 0)}°</strong>
                    </span>
                    <span>
                      俯仰角： <strong>{Math.round(gimbalTelemetry?.gimbal_pitch ?? 0)}°</strong>
                    </span>
                  </div>
                  <div className="form-row" style={{ marginBottom: 5 }}>
                    <label style={{ minWidth: 50 }}>Yaw°</label>
                    <input
                      type="range"
                      min="-180"
                      max="180"
                      step="5"
                      value={manualYaw}
                      aria-label="云台方位角"
                      disabled={readOnly || gimbalLocked || pairReserved}
                      onChange={(e) => {
                        const val = Number(e.target.value);
                        setManualYaw(val);
                        onControlGimbal?.(gimbalTerminal, { yaw: val });
                      }}
                    />
                    <span style={{ fontSize: 11.5, fontWeight: 700, minWidth: 38, textAlign: 'right' }}>
                      {manualYaw}°
                    </span>
                  </div>
                  <div className="form-row" style={{ marginBottom: 7 }}>
                    <label style={{ minWidth: 50 }}>Pitch°</label>
                    <input
                      type="range"
                      min="-30"
                      max="55"
                      step="5"
                      value={manualPitch}
                      aria-label="云台俯仰角"
                      disabled={readOnly || gimbalLocked || pairReserved}
                      onChange={(e) => {
                        const val = Number(e.target.value);
                        setManualPitch(val);
                        onControlGimbal?.(gimbalTerminal, { pitch: val });
                      }}
                    />
                    <span style={{ fontSize: 11.5, fontWeight: 700, minWidth: 38, textAlign: 'right' }}>
                      {manualPitch}°
                    </span>
                  </div>
                  <div className="form-row" style={{ marginBottom: 7 }}>
                    <label htmlFor="manual-lift-height">杆高 m</label>
                    <input id="manual-lift-height" type="range" min="0.8" max="2.5" step="0.05"
                      disabled={readOnly || pairReserved || telemetry?.[gimbalTerminal]?.task_state !== 'IDLE'}
                      value={manualLift} onChange={(e) => setManualLift(Number(e.target.value))}
                      onPointerUp={(e) => onControlGimbal?.(gimbalTerminal, { lift_height: Number(e.currentTarget.value) })}
                      onKeyUp={(e) => {
                        if (/^(Arrow|Home|End|Page)/.test(e.key)) {
                          onControlGimbal?.(gimbalTerminal, { lift_height: Number(e.currentTarget.value) });
                        }
                      }}
                    />
                    <span>{manualLift.toFixed(2)} m</span>
                  </div>
                  <button className="demo-card" disabled={readOnly || gimbalLocked || pairReserved}
                    onClick={() => {
                      onFocusTerminal?.(gimbalTerminal);
                      onControlGimbal?.(gimbalTerminal, { demo_scan: true });
                    }}>
                    <strong>云台自检</strong>
                    <small>测试单车升降杆与云台预设角度到位</small>
                  </button>
                </div>
              )}
              <section className="step-block">
                <button
                  className="details-toggle"
                  aria-expanded={showTelemetryDetail}
                  onClick={() => setShowTelemetryDetail((v) => !v)}
                >
                  {showTelemetryDetail ? '▼ 收起精确坐标与遥测' : '▶ 查看当前终端精确坐标与速度'}
                </button>

                {showTelemetryDetail && activeT && (
                  <>
                    <div className="kv-grid" style={{ marginTop: 6 }}>
                      <div className="kv-item">
                        <span className="kv-label">坐标</span>
                        <span className="kv-val">
                          {activeT.pose.x.toFixed(1)}, {activeT.pose.y.toFixed(1)}, {activeT.pose.z.toFixed(1)}
                        </span>
                      </div>
                      <div className="kv-item">
                        <span className="kv-label">速度</span>
                        <span className="kv-val">{activeT.speed_mps.toFixed(2)} m/s</span>
                      </div>
                      <div className="kv-item">
                        <span className="kv-label">俯仰 / 航向</span>
                        <span className="kv-val">
                          {activeT.pose.pitch.toFixed(1)}° / {activeT.pose.yaw.toFixed(0)}°
                        </span>
                      </div>
                      <div className="kv-item">
                        <span className="kv-label">停泊 / 圈次</span>
                        <span className="kv-val">
                          {activeT.dwell_remaining_sec > 0
                            ? `${activeT.dwell_remaining_sec}s`
                            : activeT.total_loops > 1
                            ? `${activeT.current_loop}/${activeT.total_loops}`
                            : '-'}
                        </span>
                      </div>
                    </div>
                    {/* P2-7：返航充电收进选中终端的详情卡片（和坐标 / 速度 / 俯仰 kv-grid 放一起），
                        平时不显示在面板底部；双车任务进行中（且选中终端是车）时禁用。 */}
                    <button
                      className="btn-ok"
                      type="button"
                      style={{ width: '100%', marginTop: 8 }}
                      disabled={readOnly || !canChargeSelected}
                      title={!canChargeSelected ? '双车任务进行中，暂不能返航' : undefined}
                      onClick={() => onSendCommand(selectedTerminal, 'RETURN_CHARGE')}
                    >
                      返航充电
                    </button>
                  </>
                )}
              </section>
              <fieldset disabled={readOnly} className="panel-stack">
                <h2 className="panel-group-title">异常测试 · {selectedTerminal}</h2>
                <div className="fault-card">
                  <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
                    <strong style={{ fontSize: 13 }}>临时障碍物阻挡</strong>
                    <span style={{ fontSize: 11, color: '#64748b' }}>当前障碍：{obstacles?.length || 0} 个</span>
                  </div>
                  <div className="fault-desc">
                    在行进前方投放临时路障：通道可绕行时自动重规划绕开；完全堵死时安全停障，清除障碍后自动恢复原任务。
                  </div>
                  <div className="btn-grid-2">
                    <button className="btn-warn" onClick={() => onToggleObstacle(selectedTerminal)}>
                      投放临时障碍物
                    </button>
                    <button disabled={!obstacles?.length} onClick={onClearObstacles}>
                      清除全部障碍
                    </button>
                  </div>
                </div>

                <div className="fault-card">
                  <strong style={{ fontSize: 13 }}>低电量自动返航（18%）</strong>
                  <div className="fault-desc">
                    将当前终端电量骤降至 18%：立即中断当前任务并自主规划路径返回充电桩，充至 100% 后恢复待命。
                  </div>
                  <button className="btn-warn" onClick={() => onInjectLowBattery(selectedTerminal)}>
                    模拟低电量 18% 触发返航
                  </button>
                </div>

                <div className="fault-card">
                  <strong style={{ fontSize: 13 }}>定位丢失异常停机</strong>
                  <div className="fault-desc">
                    模拟传感器定位丢失：终端立即停车并进入“异常告警”状态，验证人工接管恢复或取消流程。
                  </div>
                  <button className="btn-danger" onClick={() => onInjectLocLoss(selectedTerminal)}>
                    模拟定位丢失报错
                  </button>
                </div>
              </fieldset>
            </div>
          )}
          </>}
        </div>

        {/* P2-7：面板底部不再常挂“返航充电”按钮（已收进手动页详情卡片）；
            平时无状态行时整条底部栏不渲染，只在有协同 / 演示 / 采集 / 任务命令行时出现。 */}
        {!seriesPanel && !replayActive && (coopState?.active || demoActive || collecting || commandTerminal) && (
        <fieldset disabled={readOnly} className="panel-footer-bar">
          {coopState?.active && (
            <div className={`coop-strip ${coopState.link_status === 'WARN' ? 'warn' : ''}`}>
              <div style={{ display: 'flex', justifyContent: 'space-between', fontWeight: 700 }}>
                <span>协同：{COOP_PHASE_LABELS[coopState.phase] || coopState.phase}</span>
                <span>{coopState.distance_m.toFixed(1)} m</span>
              </div>
              <div className="btn-grid-2">
                <button
                  onClick={() =>
                    onCoopCommand?.(coopState.phase === 'PAUSED' ? 'RESUME' : 'PAUSE')
                  }
                >
                  {coopState.phase === 'PAUSED' ? '继续协同' : '暂停协同'}
                </button>
                <button className="btn-danger" onClick={() => onCoopCommand?.('CANCEL')}>
                  中止协同
                </button>
              </div>
            </div>
          )}

          {demoActive && (
            <div className="panel-action-row">
              <span role="status">{dualAlignDemo.message}</span>
              <button type="button" disabled={demoPending}
                onClick={() => runDemoAction(dualAlignDemo.demo_id)}>取消演示</button>
            </div>
          )}

          {collecting && (
            <div className="panel-action-row">
              <span>双车通信 · {RUN_STATES[collection.phase]}</span>
              <button type="submit" name="cancel" form="collection-controls">取消采集</button>
            </div>
          )}

          {commandTerminal && (
            <div className="panel-action-row">
              <span>{commandTerminal} · {STATE_LABELS[commandState]}</span>
              {commandState === 'ERROR' && (
                <button className="btn-ok" onClick={() => onSendCommand(commandTerminal, 'RECOVER')}>恢复待命</button>
              )}
            </div>
          )}

          {commandTerminal && (
            <div className="btn-grid-2">
              <button onClick={() => onSendCommand(commandTerminal, commandState === 'PAUSED' ? 'RESUME' : 'PAUSE')}>
                {commandState === 'PAUSED' ? '继续' : '暂停'}
              </button>
              <button onClick={() => onSendCommand(commandTerminal, 'CANCEL')}>取消任务</button>
            </div>
          )}
        </fieldset>
        )}
      </aside>
    </div>
  );
}
