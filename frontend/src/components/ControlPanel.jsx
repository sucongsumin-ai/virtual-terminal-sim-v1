import React, { useEffect, useState } from 'react';
import { TERMINALS } from '../terminals';
import { CollectionPanel } from './CollectionPanel';

const STATE_LABELS = {
  IDLE: '待命中',
  MOVING: '移动中',
  DWELLING: '停泊作业',
  PAUSED: '已暂停',
  RETURNING: '返航中',
  CHARGING: '充电中',
  COMPLETED: '已完成',
  ERROR: '异常告警',
};

const POSTURE_LABELS = {
  STAND: '站立待命',
  WALK: '行走巡检',
  CROUCH: '匍匐下蹲',
  CLIMB_STAIRS: '爬楼中',
  TILT_15: '前倾 15°',
};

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
  sceneData,
  telemetry,
  coopState,
  alignment,
  onToggleAlignment,
  collection,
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
  const pairAuto = Boolean(alignment);
  const collecting = collection && !['COMPLETED', 'CANCELLED', 'FAILED'].includes(collection.phase);
  const gimbalTerminal = isUgv ? selectedTerminal : 'ugv_01';
  const gimbalTelemetry = telemetry?.[gimbalTerminal]?.extra;
  const taskOptions = isUgv ? UGV_TASKS : DOG_TASKS;

  const [activeTab, setActiveTab] = useState('demo'); // 'demo' | 'custom' | 'fault'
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

  const activeT = telemetry?.[selectedTerminal];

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

  // Build scene-specific 1-click boss-demo cards
  const getDemoCards = () => {
    const sid = sceneData?.scene_id;
    const tpls = sceneData?.templates || [];
    const findTpl = (id) => tpls.find((t) => t.template_id === id);

    if (sid === 'stairwell_2f') {
      return [
        {
          key: 'relay',
          title: '车狗跨楼层接力协同',
          tag: '车狗协同',
          tagCls: 'coop',
          desc: '机器车驶至 1F 楼梯口升杆 2.2m 中继，机器狗爬至 2F 打卡并返航，全程云台自动跟踪。',
          onClick: runRelayDemo,
        },
        {
          key: 'dog_climb',
          title: '机器狗独立跨楼爬梯巡检',
          tag: '机器狗',
          tagCls: 'dog',
          desc: '机器狗自主穿越折返楼梯直达 2F 观测点，实时展示高程抬升与机身俯仰变化。',
          onClick: () => findTpl('stair_dog_climb') && onRunTemplate(findTpl('stair_dog_climb')),
        },
        {
          key: 'ugv_1f',
          title: '机器车 1F 走廊驻守升杆',
          tag: '机器车',
          tagCls: 'ugv',
          desc: '机器车在 1F 走廊与楼梯口定点停泊，演示自动升杆侦察与云台旋转。',
          onClick: () => findTpl('stair_ugv_1f_guard') && onRunTemplate(findTpl('stair_ugv_1f_guard')),
        },
        {
          key: 'reject_2f',
          title: '测试机器车爬楼拒单',
          tag: '异构校验',
          tagCls: 'test',
          desc: '向机器车强行下发 2F 目标点，验证系统自动拒单并弹出地形禁行告警。',
          onClick: runUgvRejectDemo,
        },
      ];
    }

    if (sid === 'campus_mixed') {
      return [
        {
          key: 'escort',
          title: `${coopTargetDist.toFixed(1)}m 定距跟随 + 云台自动对准`,
          tag: '车狗协同',
          tagCls: 'coop',
          desc: '机器狗沿主干道领航，机器车动态调速保持期望间距，顶部云台全程锁定目标。',
          onClick: runEscortDemo,
        },
        {
          key: 'relay',
          title: '跨草坪接力探查盲区',
          tag: '车狗协同',
          tagCls: 'coop',
          desc: '机器车停靠硬化路边升杆中继，机器狗抄近路斜穿草坪抵达盲区并返航。',
          onClick: runRelayDemo,
        },
        {
          key: 'ugv_loop',
          title: '机器车硬化主干道循环巡检',
          tag: '机器车',
          tagCls: 'ugv',
          desc: '机器车沿园区硬化环道执行 2 轮长距巡检，自动绕开非硬化草坪。',
          onClick: () => findTpl('campus_ugv_loop') && onRunTemplate(findTpl('campus_ugv_loop')),
        },
        {
          key: 'reject_grass',
          title: '测试机器车进草坪拒单',
          tag: '异构校验',
          tagCls: 'test',
          desc: '向机器车下发草坪盲区点位，验证系统拦截并上报不可通行地形告警。',
          onClick: runUgvRejectDemo,
        },
      ];
    }

    if (sid === 'hybrid_building') {
      return [
        {
          key: 'relay',
          title: '大厅到广场跨台阶接力协同',
          tag: '车狗协同',
          tagCls: 'coop',
          desc: '机器车停靠大厅出口升杆中继，机器狗下门口台阶穿越中央绿化带打卡返航。',
          onClick: runRelayDemo,
        },
        {
          key: 'ugv_ramp',
          title: '机器车经无障碍坡道出楼升杆',
          tag: '机器车',
          tagCls: 'ugv',
          desc: '机器车自动选择左侧无障碍坡道进入室外广场，到点升杆侦察。',
          onClick: () => findTpl('hybrid_ugv_ramp') && onRunTemplate(findTpl('hybrid_ugv_ramp')),
        },
        {
          key: 'dog_stairs',
          title: '机器狗下台阶穿绿化带直达旗台',
          tag: '机器狗',
          tagCls: 'dog',
          desc: '同屏对比异构路径：机器狗直接走右侧门口台阶并横穿绿化带。',
          onClick: () => findTpl('hybrid_dog_stairs') && onRunTemplate(findTpl('hybrid_dog_stairs')),
        },
        {
          key: 'dog_posture',
          title: '机器狗广场姿态演示并返航',
          tag: '机器狗',
          tagCls: 'dog',
          desc: '到点依次演示站立、匍匐下蹲、前倾 15° 姿态后自动返回室内待命位。',
          onClick: () => findTpl('hybrid_dog_posture') && onRunTemplate(findTpl('hybrid_dog_posture')),
        },
      ];
    }

    // Default: corridor_lab
    return [
      {
        key: 'escort',
        title: `${coopTargetDist.toFixed(1)}m 定距跟随 + 云台自动对准`,
        tag: '车狗协同',
        tagCls: 'coop',
        desc: '机器狗沿科研走廊领航，机器车定距跟随并实时转动云台瞄准机器狗。',
        onClick: runEscortDemo,
      },
      {
        key: 'ugv_dwell',
        title: '机器车走廊多点升杆巡检',
        tag: '机器车',
        tagCls: 'ugv',
        desc: '依次驶向实验室门前与盲区，每点自动升杆至 2.4m 并旋转云台停泊作业。',
        onClick: () => findTpl('corridor_ugv_dwell') && onRunTemplate(findTpl('corridor_ugv_dwell')),
      },
      {
        key: 'dog_avoid',
        title: '机器狗绕障巡检 + 狭窄间探查',
        tag: '机器狗',
        tagCls: 'dog',
        desc: '沿走廊巡检并深入机器车无法进入的狭窄设备间，可配合投放障碍测试绕行。',
        onClick: () => findTpl('corridor_dog_avoid') && onRunTemplate(findTpl('corridor_dog_avoid')),
      },
      {
        key: 'reject_narrow',
        title: '测试机器车进窄间拒单',
        tag: '异构校验',
        tagCls: 'test',
        desc: '向机器车下发狭窄设备间点位，验证异构通行约束与即时告警提示。',
        onClick: runUgvRejectDemo,
      },
    ];
  };

  const renderTerminalCard = (tid, title, badgeColor) => {
    const t = telemetry?.[tid];
    const isSelected = selectedTerminal === tid;
    const bat = t?.battery_pct ?? 0;
    const prog = t?.progress_pct ?? 0;
    const batColor = bat < 25 ? '#dc2626' : bat < 50 ? '#d97706' : '#16a34a';
    const stateCode = t?.task_state || 'IDLE';
    const stateCn = STATE_LABELS[stateCode] || stateCode;

    const actionLine =
      TERMINALS[tid].isUgv
        ? `杆高 ${(t?.extra?.lift_height ?? 0.8).toFixed(1)}m · 云台 ${Math.round(t?.extra?.gimbal_yaw ?? 0)}°`
        : `${POSTURE_LABELS[t?.extra?.posture] || '站立待命'} · ${t?.extra?.floor || '1F'}`;

    return (
      <div
        key={tid}
        className={`terminal-card ${isSelected ? (TERMINALS[tid].isUgv ? 'selected-ugv' : 'selected-dog') : ''}`}
        style={{ borderColor: isSelected ? badgeColor : undefined }}
        onClick={() => onSelectTerminal(tid)}
      >
        <div className="term-header">
          <span style={{ color: badgeColor, fontSize: 12.5 }}>{title}</span>
          <span className={`state-pill ${stateCode}`}>{stateCn}</span>
        </div>

        <div style={{ display: 'flex', alignItems: 'center', gap: 6, fontSize: 11, color: '#5a6d85' }}>
          <span style={{ minWidth: 28 }}>电量</span>
          <div className="battery-bar" style={{ flex: 1, margin: 0 }}>
            <div className="battery-fill" style={{ width: `${bat}%`, background: batColor }} />
          </div>
          <span style={{ fontWeight: 700, minWidth: 32, textAlign: 'right' }}>{Math.round(bat)}%</span>
        </div>

        <div style={{ display: 'flex', alignItems: 'center', gap: 6, fontSize: 11, color: '#5a6d85', marginTop: 4 }}>
          <span style={{ minWidth: 28 }}>进度</span>
          <div className="battery-bar" style={{ flex: 1, margin: 0 }}>
            <div className="battery-fill" style={{ width: `${prog}%`, background: badgeColor }} />
          </div>
          <span style={{ fontWeight: 700, minWidth: 32, textAlign: 'right' }}>{prog}%</span>
        </div>

        <div
          style={{
            display: 'flex',
            justifyContent: 'space-between',
            alignItems: 'center',
            marginTop: 5,
            fontSize: 11,
            color: '#334155',
            fontWeight: 600,
          }}
        >
          <span style={{ overflow: 'hidden', textOverflow: 'ellipsis', whiteSpace: 'nowrap' }}>{actionLine}</span>
          <button
            className="mini-focus-btn"
            title="镜头平滑聚焦该终端"
            onClick={(e) => {
              e.stopPropagation();
              onFocusTerminal?.(tid);
            }}
          >
            聚焦
          </button>
        </div>
      </div>
    );
  };

  return (
    <div className="right-panel-wrap">
      <button
        className="panel-collapse-btn"
        title={collapsed ? '展开操作面板' : '收起操作面板（全屏看 3D）'}
        onClick={onToggleCollapse}
      >
        {collapsed ? '◀' : '▶'}
      </button>

      <aside className={`right-panel ${collapsed ? 'collapsed' : ''}`}>
        {/* 1. Compact Dual Terminal Cards (Always Visible) */}
        <div className="panel-header-cards">
          <div className="terminal-tabs" style={{ marginBottom: 0 }}>
            {Object.entries(TERMINALS).map(([id, { label, color }]) => renderTerminalCard(id, label, color))}
          </div>
          <CollectionPanel key={sceneData?.scene_id} scene={sceneData} collection={collection}
            onHistory={onOpenHistory} onUpdate={onCollectionUpdate} onResync={onCollectionResync} />

          <div className="step-block" style={{ marginTop: 8 }}>
            <div className="step-head">
              <span>双车天线对齐</span>
              <button
                role="switch"
                aria-label="双车天线对齐"
                aria-checked={pairAuto}
                className={pairAuto ? 'active' : ''}
                disabled={alignmentPending || collecting || Boolean(coopState?.active)}
                title={coopState?.active ? '请先结束车狗协同任务' : undefined}
                onClick={async () => {
                  setAlignmentPending(true);
                  try { await onToggleAlignment(!pairAuto); }
                  finally { setAlignmentPending(false); }
                }}
              >
                {pairAuto ? '自动' : '关闭'}
              </button>
            </div>
            {alignment && (
              <div className="kv-grid">
                <div className="kv-item"><span className="kv-label">板面距离</span><span className="kv-val">{alignment.distance_3d_m.toFixed(2)} m</span></div>
                <div className="kv-item"><span className="kv-label">对齐 / 视距</span><span className={`state-pill ${alignment.los_status === 'NLoS' ? 'ERROR' : alignment.is_aligned ? 'CHARGING' : 'PAUSED'}`}>{alignment.is_aligned ? '已对齐' : '对齐中'} · {alignment.los_status}</span></div>
                {['ugv_01','ugv_02'].map((id) => (
                  <div className="kv-item" key={id}>
                    <span className="kv-label">{id} 角误差</span>
                    <span className="kv-val">{alignment[`${id}_angle_error_deg`] == null ? '—' : `${alignment[`${id}_angle_error_deg`].toFixed(2)}°`}</span>
                  </div>
                ))}
              </div>
            )}
          </div>

          <button
            className="details-toggle"
            onClick={() => setShowTelemetryDetail((v) => !v)}
          >
            {showTelemetryDetail ? '▼ 收起精确坐标与遥测' : '▶ 查看当前终端精确坐标与速度'}
          </button>

          {showTelemetryDetail && activeT && (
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
          )}
        </div>

        {/* 2. Clear 3-Tab Navigation */}
        <div className="panel-tabs">
          <button
            className={`tab-btn ${activeTab === 'demo' ? 'active' : ''}`}
            onClick={() => setActiveTab('demo')}
          >
            一键演示
          </button>
          <button
            className={`tab-btn ${activeTab === 'custom' ? 'active' : ''}`}
            onClick={() => setActiveTab('custom')}
          >
            自定义任务
          </button>
          <button
            className={`tab-btn ${activeTab === 'fault' ? 'active' : ''}`}
            onClick={() => setActiveTab('fault')}
          >
            异常测试
          </button>
        </div>

        {/* 3. Tab Scrollable Content */}
        <div className="panel-scroll-body">
          {activeTab === 'demo' && (
            <>
              <div style={{ fontSize: 11.5, color: '#5a6d85', lineHeight: 1.4 }}>
                点击下方任意情景卡片即可直接运行，无需前置配置：
              </div>

              {getDemoCards().map((card) => (
                <button key={card.key} className="demo-card" onClick={card.onClick}>
                  <div className="demo-card-top">
                    <span>{card.title}</span>
                    <span className={`badge-tag ${card.tagCls}`}>{card.tag}</span>
                  </div>
                  <div className="demo-card-desc">{card.desc}</div>
                </button>
              ))}

              <div className="step-block" style={{ marginTop: 2 }}>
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
                    实时 Yaw: <strong>{Math.round(gimbalTelemetry?.gimbal_yaw ?? 0)}°</strong>
                  </span>
                  <span>
                    实时 Pitch: <strong>{Math.round(gimbalTelemetry?.gimbal_pitch ?? 0)}°</strong>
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
                    disabled={pairAuto}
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
                    disabled={pairAuto}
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
                    disabled={collecting || telemetry?.[gimbalTerminal]?.task_state !== 'IDLE'}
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
                <button
                  className="btn-primary"
                  style={{ width: '100%', padding: '6px 10px', fontSize: 12 }}
                  disabled={pairAuto}
                  onClick={() => {
                    onFocusTerminal?.(gimbalTerminal);
                    onControlGimbal?.(gimbalTerminal, { demo_scan: true });
                  }}
                >
                  一键旋转对齐演示（360° 扫描 + 俯仰锁定）
                </button>
              </div>

              <div className="step-block" style={{ marginTop: 2 }}>
                <div className="form-row" style={{ marginBottom: 0 }}>
                  <label style={{ minWidth: 82 }}>跟随目标间距</label>
                  <input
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
              </div>
            </>
          )}

          {activeTab === 'custom' && (
            <>
              {/* Step 1 */}
              <div className="step-block">
                <div className="step-head">
                  <span>
                    <i className="step-num">1</i>选择执行终端
                  </span>
                </div>
                <div className="btn-grid-2">
                  {Object.entries(TERMINALS).map(([id, { label }]) => (
                    <button key={id} className={id === selectedTerminal ? 'active' : ''}
                      onClick={() => onSelectTerminal(id)}>
                      {label}
                    </button>
                  ))}
                </div>
              </div>

              {/* Step 2 */}
              <div className="step-block">
                <div className="step-head">
                  <span>
                    <i className="step-num">2</i>选择目标点 / 路线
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
                  <select value={presetWpId} onChange={(e) => setPresetWpId(e.target.value)}>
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
                          onClick={() => onRemoveWaypoint(idx)}
                        >
                          ×
                        </button>
                      </div>
                    ))
                  )}
                </div>
              </div>

              {/* Step 3 */}
              <div className="step-block">
                <div className="step-head">
                  <span>
                    <i className="step-num">3</i>任务模式与下发
                  </span>
                </div>

                <div className="form-row">
                  <label>任务模式</label>
                  <select value={taskType} onChange={(e) => setTaskType(e.target.value)}>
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
                      onClick={() => setShowAdvanced((v) => !v)}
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
                            value={dwellSec}
                            onChange={(e) => setDwellSec(e.target.value)}
                          />
                          {taskType === 'ROUTE_PATROL' && (
                            <>
                              <label style={{ minWidth: 36 }}>圈数</label>
                              <input
                                type="number"
                                min="1"
                                max="10"
                                value={loopCount}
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
                              value={liftHeight}
                              onChange={(e) => setLiftHeight(e.target.value)}
                            />
                            <label style={{ minWidth: 42 }}>云台°</label>
                            <input
                              type="number"
                              step="15"
                              min="-180"
                              max="180"
                              value={gimbalYaw}
                              onChange={(e) => setGimbalYaw(e.target.value)}
                            />
                          </div>
                        )}

                        {!isUgv && taskType === 'TERRAIN_REACH' && (
                          <div className="form-row">
                            <label>到点姿态</label>
                            <select value={dogPosture} onChange={(e) => setDogPosture(e.target.value)}>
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
                  className="btn-primary"
                  style={{ width: '100%', padding: '8px 12px', fontSize: 13 }}
                  disabled={taskType !== 'AUTO_CHARGE' && draftWaypoints.length === 0}
                  onClick={handleDispatch}
                >
                  下发执行（{TERMINALS[selectedTerminal].label}）
                </button>
              </div>
            </>
          )}

          {activeTab === 'fault' && (
            <>
              <div style={{ fontSize: 11.5, color: '#5a6d85', lineHeight: 1.4 }}>
                当前测试对象：<strong>{TERMINALS[selectedTerminal].label}</strong>（点击上方状态卡可切换）
              </div>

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
            </>
          )}
        </div>

        {/* 4. Fixed Global Quick Control Bar (Always Accessible) */}
        <div className="panel-footer-bar">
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

          {activeT?.task_state === 'ERROR' && (
            <button
              className="btn-ok"
              style={{ width: '100%', padding: '7px' }}
              onClick={() => onSendCommand(selectedTerminal, 'RECOVER')}
            >
              人工接管 · 清除异常并恢复待命
            </button>
          )}

          <div className="btn-grid">
            <button
              onClick={() =>
                onSendCommand(selectedTerminal, activeT?.task_state === 'PAUSED' ? 'RESUME' : 'PAUSE')
              }
            >
              {activeT?.task_state === 'PAUSED' ? '继续' : '暂停'}
            </button>
            <button onClick={() => onSendCommand(selectedTerminal, 'CANCEL')}>取消任务</button>
            <button className="btn-ok" onClick={() => onSendCommand(selectedTerminal, 'RETURN_CHARGE')}>
              返航充电
            </button>
          </div>
        </div>
      </aside>
    </div>
  );
}
