import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { api, createTelemetrySocket, setReplayReadonly, setTelemetryOnline } from './api/client';
import { DeviceDialog } from './experiments/Devices';
import { SeriesDialogs, SeriesMenu, SeriesPanel, SeriesTimeline, useSeriesExperiment } from './experiments/SeriesExperiments';
import { experimentFrame } from './experiments/sceneLayer';
import { assertLiveSnapshot, sceneOverlays, recordedThresholds } from './replayIsolation';
import { hasActiveWork } from './panelState';
import TopBar from './components/TopBar';
import ControlPanel from './components/ControlPanel';
import LogDrawer from './components/LogDrawer';
import RunHistory from './components/RunHistory';
import SceneViewport from './scene3d/SceneViewport';
import SnrChart from './components/SnrChart';
import ReplayBar, { replaySnapshot } from './components/ReplayBar';
import { decisionMarkers } from './components/DecisionTimeline';

const MAX_LOGS = 200;
const UI_THROTTLE_MS = 180;

function getDiscreteKey(msg, obstacleKey) {
  const terms = msg.terminals || {};
  const termSig = Object.keys(terms)
    .sort()
    .map((id) => {
      const t = terms[id];
      return `${id}:${t?.task_state || ''}:${t?.task_id || ''}:${t?.alert?.code || ''}`;
    })
    .join('|');
  return [
    msg.scene_id || '',
    msg.speed_multiplier || 1,
    obstacleKey,
    termSig,
    msg.coop_state ? `${msg.coop_state.active}:${msg.coop_state.phase}` : '',
    msg.collection ? `${msg.collection.run_id}:${msg.collection.phase}` : '',
    msg.dual_align_demo ? `${msg.dual_align_demo.demo_id}:${msg.dual_align_demo.phase}` : '',
    msg.link_compare ? `${msg.link_compare.compare_id}:${msg.link_compare.phase}` : '',
    msg.experiment ? `${msg.experiment.experiment_id}:${msg.experiment.phase}:${msg.experiment.completed}` : '',
    msg.auto_mast ? `${msg.auto_mast.mode}:${msg.auto_mast.phase}:${msg.auto_mast.episode_count}:${msg.auto_mast.position_selection?.status || ''}:${msg.auto_mast.position_selection?.selected?.x ?? ''},${msg.auto_mast.position_selection?.selected?.y ?? ''}` : '',
    msg.alignment_mode || '',
  ].join('#');
}

export default function App() {
  const [scenes, setScenes] = useState([]);
  const [sceneData, setSceneData] = useState(null);
  const [telemetry, setTelemetry] = useState(null);
  const [coopState, setCoopState] = useState(null);
  const [alignment, setAlignment] = useState(null);
  // 第 4 步：link_state 为实时展示统一链路源（任何模式都有，与控制器同源）；
  // alignment 保留 pair_alignment 语义（仅双车对齐模式）。
  const [linkState, setLinkState] = useState(null);
  const [alignmentMode, setAlignmentMode] = useState('off');
  const [selectedEventId, setSelectedEventId] = useState(null);
  const [collection, setCollection] = useState(null);
  const [dualAlignDemo, setDualAlignDemo] = useState(null);
  const [linkCompare, setLinkCompare] = useState(null);
  const [experiment, setExperiment] = useState(null);
  const [autoMast, setAutoMast] = useState(null);
  // 第 5 步覆盖热力图（后端网格，前端只着色）+ 选点开关。
  const [heatmapVisible, setHeatmapVisible] = useState(false);
  const [heatmapData, setHeatmapData] = useState(null);
  const [heatmapLoading, setHeatmapLoading] = useState(false);
  const [positionSelectionEnabled, setPositionSelectionEnabled] = useState(true);
  const [linkParamsStatus, setLinkParamsStatus] = useState(null);
  const [historyOpen, setHistoryOpen] = useState(false);
  // 第 7 步历史回放：replay 非空即历史模式（只读），与实时明确区分；
  // 退出后恢复实时遥测与实时场景。回放不发控制命令（api 层拦截 POST）。
  const [replay, setReplay] = useState(null); // {data, t, playing, speed}
  const replayRef = useRef(null);
  // 注意：不能在 render 期无条件同步 replayRef——进入回放加载场景时
  // replay 状态尚为 null，会把隔离占位覆盖掉，实时帧随即切回实时场景。
  useEffect(() => { if (replay) replayRef.current = replay; }, [replay]);
  const replayTransition = useRef(false);
  const [obstacles, setObstacles] = useState([]);
  const [speedMultiplier, setSpeedMultiplier] = useState(1);
  const [wsConnected, setWsConnected] = useState(false);
  const [lastFrame, setLastFrame] = useState(null);
  const changeDialog = useRef(null);
  const resolveChange = useRef(null);
  const [changeLabel, setChangeLabel] = useState('');
  const busy = useRef(false);
  busy.current = hasActiveWork({ telemetry, coopState, collection, dualAlignDemo, linkCompare, experiment });
  const confirmChange = (label) => {
    if (!busy.current) return Promise.resolve(true);
    if (resolveChange.current) return Promise.resolve(false);
    setChangeLabel(label);
    const dialog = changeDialog.current;
    dialog.returnValue = 'cancel';
    dialog.showModal();
    return new Promise(resolve => { resolveChange.current = resolve; });
  };
  // 双时钟 + 电量档位（方案 §2.4）：遥测同时标仿真时间/墙钟时间与档位。
  const [simClock, setSimClock] = useState({ sim_time_s: 0, wall_time_s: 0, battery_profile: 'demo' });

  // 第 4 步默认通信观察视角：双车、天线、障碍物、射线同框，
  // 打开即可用于实验与演示；跟随/全景/2D 仍可切换。
  const [viewMode, setViewModeRaw] = useState('COMM');
  const setViewMode = useCallback((mode) => {
    const safeMode = ['2D', 'OBSERVE', 'COMM'].includes(mode) ? mode : '3D';
    setViewModeRaw(safeMode);
    return safeMode;
  }, []);
  const [activeFloor, setActiveFloor] = useState('ALL');
  const [selectedTerminal, setSelectedTerminal] = useState('ugv_01');
  const [draftWaypoints, setDraftWaypoints] = useState([]);
  const [pickMode, setPickMode] = useState(false);
  const [panelCollapsed, setPanelCollapsed] = useState(false);
  const [focusRequest, setFocusRequest] = useState(null);
  const [logs, setLogs] = useState([]);
  const [banner, setBanner] = useState(null);

  const seenEventIdsRef = useRef(new Set());
  const currentSceneIdRef = useRef(null);
  // currentSceneIdRef 可能还在请求地图；收到与已显示地图相符的帧后才允许写入。
  const displayedSceneId = useRef(null);
  useEffect(() => { displayedSceneId.current = sceneData?.scene_id; }, [sceneData]);
  const viewModeRef = useRef('COMM');
  const bannerTimerRef = useRef(null);
  const liveTelemetryRef = useRef({
    terminals: null,
    coopState: null,
    alignment: null,
    serverMonoMs: 0,
    receivedAt: 0,
  });
  const telemetryListenersRef = useRef(new Set());
  const lastUiFlushRef = useRef(0);
  const pendingUiMsgRef = useRef(null);
  const uiFlushTimerRef = useRef(null);
  const lastObstacleKeyRef = useRef('[]');
  const lastDiscreteKeyRef = useRef('');

  const subscribeTelemetry = useCallback((listener) => {
    telemetryListenersRef.current.add(listener);
    return () => {
      telemetryListenersRef.current.delete(listener);
    };
  }, []);

  const pushReplaySnapshot = useCallback((data, t) => {
    const snap = replaySnapshot(data, t);
    if (!snap) return;
    liveTelemetryRef.current = snap;
    for (const listener of telemetryListenersRef.current) listener(snap);
  }, []);

  const showBanner = useCallback((message, type = 'error') => {
    setBanner({ message, type });
    if (bannerTimerRef.current) clearTimeout(bannerTimerRef.current);
    bannerTimerRef.current = setTimeout(() => setBanner(null), 5500);
  }, []);

  const appendEvents = useCallback((incoming) => {
    if (!incoming || incoming.length === 0) return;
    const fresh = [];
    for (const evt of incoming) {
      if (!seenEventIdsRef.current.has(evt.event_id)) {
        seenEventIdsRef.current.add(evt.event_id);
        fresh.push(evt);
      }
    }
    if (fresh.length === 0) return;
    setLogs((prev) => {
      const merged = [...fresh.reverse(), ...prev];
      return merged.slice(0, MAX_LOGS);
    });
  }, []);

  const displayScene = useCallback((data) => {
    currentSceneIdRef.current = data.scene_id;
    setSceneData(data);
    setDraftWaypoints([]);
    if ((data.floors?.length || 1) > 1) {
      setActiveFloor(viewModeRef.current === '2D' ? 0 : 'ALL');
    } else {
      setActiveFloor(0);
    }
  }, []);

  const loadSceneJson = useCallback(async (sceneId) => {
    currentSceneIdRef.current = sceneId;
    const data = await api.getScene(sceneId);
    if (replayRef.current || currentSceneIdRef.current !== sceneId) return;
    displayScene(data);
  }, [displayScene]);

  const commitUiState = useCallback((msg, obstacleKey) => {
    lastUiFlushRef.current = performance.now();
    setTelemetry(msg.terminals);
    setLastFrame(new Date().toLocaleTimeString('zh-CN', { hour12: false }));
    setCoopState(msg.coop_state || null);
    setAlignment(msg.pair_alignment ?? null);
    setLinkState(msg.link_state ?? msg.pair_alignment ?? null);
    setAlignmentMode(msg.alignment_mode ?? 'off');
    setCollection(msg.collection ?? null);
    setDualAlignDemo(msg.dual_align_demo ?? null);
    setLinkCompare(msg.link_compare ?? null);
    setExperiment(msg.experiment ?? null);
    setAutoMast(msg.auto_mast ?? null);
    setLinkParamsStatus(msg.link_params_status ?? null);
    if (obstacleKey !== lastObstacleKeyRef.current) {
      lastObstacleKeyRef.current = obstacleKey;
      setObstacles(msg.obstacles || []);
    }
    setSpeedMultiplier(msg.speed_multiplier || 1);
    setSimClock({
      sim_time_s: msg.sim_time_s ?? 0,
      wall_time_s: msg.wall_time_s ?? 0,
      battery_profile: msg.battery_profile ?? 'demo',
    });
  }, []);

  // Initial load + WS subscription
  useEffect(() => {
    let mounted = true;
    let staleTimer;
    const markOffline = () => {
      clearTimeout(staleTimer);
      setTelemetryOnline(false);
      setWsConnected(false);
      setPickMode(false);
    };

    const pushLiveSnapshot = (msg) => {
      const snapshot = {
        sceneId: msg.scene_id,
        terminals: msg.terminals,
        coopState: msg.coop_state || null,
        alignment: msg.pair_alignment ?? null,
        linkState: msg.link_state ?? msg.pair_alignment ?? null,
        simTimeS: msg.sim_time_s ?? null,
        autoMast: msg.auto_mast ?? null,
        serverMonoMs: msg.server_mono_ms ?? null,
        receivedAt: performance.now(),
      };
      liveTelemetryRef.current = snapshot;
      for (const listener of telemetryListenersRef.current) {
        listener(snapshot);
      }
    };

    (async () => {
      try {
        const [sceneListRes, stateRes] = await Promise.all([api.getScenes(), api.getState()]);
        if (!mounted) return;
        setScenes(sceneListRes.scenes || []);
        if (currentSceneIdRef.current === null) {
          setSceneData(stateRes.scene);
          currentSceneIdRef.current = stateRes.scene_id;
          const obstacleKey = JSON.stringify(stateRes.obstacles || []);
          lastDiscreteKeyRef.current = getDiscreteKey(stateRes, obstacleKey);
          pushLiveSnapshot(stateRes);
          commitUiState(stateRes, obstacleKey);
        }
        appendEvents(stateRes.recent_events || []);
      } catch (err) {
        showBanner(`初始化加载失败: ${err.message}`);
      }
    })();

    const closeWs = createTelemetrySocket(
      (msg) => {
        if (!mounted) return;
        if (msg.type === 'telemetry' && msg.scene_id && msg.terminals) {
          if (replayRef.current) return; // 历史回放隔离：实时遥测不进沙盘/面板
          clearTimeout(staleTimer);
          staleTimer = setTimeout(markOffline, 3000);
          const ready = displayedSceneId.current === msg.scene_id
            && Boolean(msg.terminals.ugv_01 && msg.terminals.ugv_02 && msg.terminals.dog_01);
          setTelemetryOnline(ready);
          setWsConnected(ready);
          if (!ready) setPickMode(false);
          const hasEvents = Boolean(msg.events?.length);
          if (hasEvents) appendEvents(msg.events);
          if (msg.scene_id && msg.scene_id !== currentSceneIdRef.current) {
            loadSceneJson(msg.scene_id).catch(() => {
              if (currentSceneIdRef.current === msg.scene_id) currentSceneIdRef.current = null;
            });
          }

          if (!ready) return;
          pushLiveSnapshot(msg);
          const obstacleKey = JSON.stringify(msg.obstacles || []);
          const discreteKey = getDiscreteKey(msg, obstacleKey);
          const now = performance.now();
          const elapsed = now - lastUiFlushRef.current;

          if (hasEvents || discreteKey !== lastDiscreteKeyRef.current || elapsed >= UI_THROTTLE_MS) {
            lastDiscreteKeyRef.current = discreteKey;
            pendingUiMsgRef.current = null;
            if (uiFlushTimerRef.current) {
              clearTimeout(uiFlushTimerRef.current);
              uiFlushTimerRef.current = null;
            }
            commitUiState(msg, obstacleKey);
          } else {
            pendingUiMsgRef.current = { msg, obstacleKey, discreteKey };
            if (!uiFlushTimerRef.current) {
              uiFlushTimerRef.current = setTimeout(() => {
                uiFlushTimerRef.current = null;
                if (!mounted || !pendingUiMsgRef.current) return;
                const pending = pendingUiMsgRef.current;
                pendingUiMsgRef.current = null;
                lastDiscreteKeyRef.current = pending.discreteKey;
                commitUiState(pending.msg, pending.obstacleKey);
              }, Math.max(16, UI_THROTTLE_MS - elapsed));
            }
          }
        }
      },
      (connected) => {
        if (mounted && !connected) markOffline();
      }
    );

    return () => {
      mounted = false;
      clearTimeout(staleTimer);
      setTelemetryOnline(false);
      if (uiFlushTimerRef.current) {
        clearTimeout(uiFlushTimerRef.current);
        uiFlushTimerRef.current = null;
      }
      closeWs();
    };
  }, [appendEvents, loadSceneJson, showBanner, commitUiState]);

  // Press Esc to exit map pick mode cleanly
  useEffect(() => {
    const onKeyDown = (e) => {
      if (e.key === 'Escape') setPickMode(false);
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, []);

  const handleViewModeChange = useCallback((mode) => {
    const next = setViewMode(mode);
    viewModeRef.current = next;
    if ((sceneData?.floors?.length || 1) > 1) {
      // Lock 2D to a specific floor to prevent 1F/2F click overlap
      setActiveFloor(next === '2D' ? 0 : 'ALL');
    }
  }, [sceneData, setViewMode]);

  const handleSceneSwitch = useCallback(async (sceneId) => {
    try {
      await api.sendCommand('ugv_01', 'SWITCH_SCENE', sceneId);
    } catch (err) {
      showBanner(`切换场景失败: ${err.message}`);
    }
  }, [showBanner]);

  const ensureExperimentScene = async (sceneId) => {
    if (sceneId === displayedSceneId.current) return true;
    if (!await confirmChange('切换实验场景')) return false;
    await api.sendCommand('ugv_01', 'SWITCH_SCENE', sceneId);
    // 不能靠固定延时猜测后端和地图都切好了。
    for (let i = 0; i < 60; i += 1) {
      if (displayedSceneId.current === sceneId && liveTelemetryRef.current.sceneId === sceneId
          && !replayRef.current) return true;
      await new Promise(resolve => setTimeout(resolve, 100));
    }
    throw new Error('实验场景尚未同步，请检查连接后重试');
  };

  const handleSpeedChange = useCallback(async (sp) => {
    try {
      await api.setSpeed(sp);
      setSpeedMultiplier(sp);
    } catch (err) {
      showBanner(err.message);
    }
  }, [showBanner]);

  // 电量档位切换（方案 §2.4）：demo 与 realistic 两档都保留，不二选一。
  const handleBatteryProfileChange = useCallback(async (profile) => {
    try {
      await api.setBatteryProfile(profile);
      setSimClock((prev) => ({ ...prev, battery_profile: profile }));
    } catch (err) {
      showBanner(err.message);
    }
  }, [showBanner]);

  const handleReset = useCallback(async () => {
    try {
      await api.resetSim();
      setDraftWaypoints([]);
      setBanner(null);
    } catch (err) {
      showBanner(err.message);
    }
  }, [showBanner]);

  const handleMapClick = useCallback((pt) => {
    setDraftWaypoints((prev) => [
      ...prev,
      {
        point_id: `M${prev.length + 1}`,
        name: `地图点_${prev.length + 1}`,
        x: pt.x,
        y: pt.y,
        z: pt.z,
        yaw: 0,
        floor_idx: pt.floor_idx,
      },
    ]);
  }, []);

  const handleExitPickMode = useCallback(() => setPickMode(false), []);
  const handleClearLogs = useCallback(() => setLogs([]), []);

  const handleDispatchTask = async (terminalId, payload) => {
    try {
      await api.dispatchTask(terminalId, payload);
      setDraftWaypoints([]);
      setPickMode(false);
    } catch (err) {
      const prefix = err.code === 'UNREACHABLE_TERRAIN' ? '[地形禁行拒单] ' : '';
      showBanner(`${prefix}${err.message}`, 'error');
    }
  };

  const handleRunTemplate = async (tpl) => {
    setSelectedTerminal(tpl.terminal_id);
    try {
      await api.dispatchTask(tpl.terminal_id, {
        scene_id: sceneData?.scene_id,
        task_type: tpl.task_type,
        loop_count: tpl.loop_count || 1,
        return_to_base: Boolean(tpl.return_to_base),
        waypoints: tpl.waypoints,
      });
    } catch (err) {
      showBanner(`[模板下发失败] ${err.message}`, 'error');
    }
  };

  const handleSendCommand = async (terminalId, cmd) => {
    try {
      await api.sendCommand(terminalId, cmd);
    } catch (err) {
      showBanner(err.message);
    }
  };

  const handleDispatchCoopTask = async (payload) => {
    try {
      await api.dispatchCoopTask(payload);
      setDraftWaypoints([]);
    } catch (err) {
      showBanner(`[协同任务下发失败] ${err.message}`, 'error');
    }
  };

  const handleCoopCommand = async (cmd) => {
    try {
      await api.sendCoopCommand(cmd);
    } catch (err) {
      showBanner(err.message);
    }
  };

  const handleAlignmentToggle = async (enabled) => {
    try {
      const result = await api.setAlignment(enabled ? 'ugv_pair_auto' : 'off');
      setAlignment(result.pair_alignment);
      setAlignmentMode(result.alignment_mode);
      if (result.link_state) setLinkState(result.link_state);
    } catch (err) {
      showBanner(err.message, 'error');
    }
  };

  const handleDualAlignDemo = async (demoId) => {
    try {
      const result = demoId
        ? await api.cancelDualAlignDemo(demoId)
        : await api.startDualAlignDemo(sceneData.scene_id);
      if (result.scene_id === currentSceneIdRef.current) {
        setDualAlignDemo((current) =>
          current?.demo_id === result.demo_id && current.elapsed_s > result.elapsed_s ? current : result);
        if (!demoId) setFocusRequest({ terminalId: 'ugv_01', ts: Date.now() });
      }
    } catch (err) {
      showBanner(err.message);
    }
  };

  const handleLinkCompare = async () => {
    try {
      const result = linkCompare?.phase && ['PREPARING', 'LOW_RUN', 'HIGH_RUN'].includes(linkCompare.phase)
        ? await api.cancelLinkCompare()
        : await api.startLinkCompare();
      setLinkCompare(result);
    } catch (err) {
      showBanner(err.message);
    }
  };

  const handleAutoMastMode = async (mode, config = undefined) => {
    try {
      const result = await api.setAutoMastMode(mode, config ?? {
        position_selection_enabled: positionSelectionEnabled ? 1 : 0,
      });
      setAutoMast(result);
    } catch (err) {
      showBanner(err.message);
    }
  };

  const heatmapInFlightRef = useRef(false);
  const heatmapDataRef = useRef(null);
  heatmapDataRef.current = heatmapData;
  const refreshHeatmap = useCallback(async () => {
    if (replayRef.current || heatmapInFlightRef.current) return;
    heatmapInFlightRef.current = true;
    setHeatmapLoading(true);
    try {
      const grid = await api.getHeatmap(1.0, 2.2);
      if (!replayRef.current && grid.scene_id === currentSceneIdRef.current) setHeatmapData(grid);
    } catch (err) {
      // 已有旧网格时保留展示（面板标注其仿真时间），不弹横幅打断演示。
      if (!heatmapDataRef.current) showBanner(`热力图加载失败: ${err.message}`);
    } finally {
      heatmapInFlightRef.current = false;
      setHeatmapLoading(false);
    }
  }, [showBanner]);

  const handleToggleHeatmap = async (visible) => {
    if (replayRef.current) return;
    setHeatmapVisible(visible);
    if (visible) await refreshHeatmap();
  };

  // 选点联动：进入选点展示阶段时自动打开并刷新一次热力图（与候选同框；
  // 后续移动/复测阶段沿用同一网格，不重复请求）。
  const autoMastPhase = autoMast?.phase;
  const autoMastEpisode = autoMast?.episode_count;
  useEffect(() => {
    if (autoMastPhase === 'POSITION_SELECTION') {
      setHeatmapVisible(true);
      refreshHeatmap();
    }
  }, [autoMastPhase, autoMastEpisode, refreshHeatmap]);

  // 场景切换后旧热力图作废；开关开着则按新场景刷新。
  const heatmapSceneId = heatmapData?.scene_id;
  useEffect(() => {
    if (!replay && heatmapVisible && sceneData?.scene_id
      && heatmapSceneId !== sceneData.scene_id) {
      refreshHeatmap();
    }
  }, [replay, heatmapVisible, sceneData?.scene_id, heatmapSceneId, refreshHeatmap]);

  const handleControlGimbal = async (terminalId, payload) => {
    try {
      await api.controlGimbal(terminalId, payload);
    } catch (err) {
      showBanner(err.message);
    }
  };

  const handleToggleObstacle = async (terminalId) => {
    try {
      await api.injectObstacle({ action: 'add', terminal_id: terminalId });
      showBanner('已投放临时障碍物，正在检测终端路径并触发绕行/停障', 'warn');
    } catch (err) {
      showBanner(err.message);
    }
  };

  const handleClearObstacles = async () => {
    try {
      await api.injectObstacle({ action: 'clear' });
    } catch (err) {
      showBanner(err.message);
    }
  };

  const handleInjectLowBattery = async (terminalId) => {
    try {
      await api.injectLowBattery(terminalId, 18.0);
      showBanner(`${terminalId} 电量已模拟置为 18%，触发自动返航充电`, 'warn');
    } catch (err) {
      showBanner(err.message);
    }
  };

  const handleInjectLocLoss = async (terminalId) => {
    try {
      await api.injectLocLoss(terminalId);
      showBanner(`${terminalId} 触发定位丢失故障 (ERROR)，可在右侧点击恢复`, 'error');
    } catch (err) {
      showBanner(err.message);
    }
  };

  const startReplay = useCallback(async (runId) => {
    if (replayTransition.current) return;
    replayTransition.current = true;
    setReplayReadonly(true);
    try {
      const data = await api.getReplay(runId);
      if (!data.available) {
        return `该记录无法回放：${(data.missing || []).join('；') || '无回放数据'}`;
      }
      // 地图及首帧就绪后再统一切换；加载失败时保留原有实时或历史状态。
      const scene = await api.getScene(data.scene);
      const initial = { data, t: data.sim_start_s ?? 0, playing: false, speed: 1 };
      if (scene.scene_id !== data.scene || !data.frames?.length) throw new Error('场景或首帧不完整');
      pendingUiMsgRef.current = null;
      replayRef.current = initial;
      displayScene(scene);
      setHistoryOpen(false);
      setPickMode(false);
      setReplay(initial);
      pushReplaySnapshot(data, initial.t);
      showBanner(`历史回放（只读）：run ${String(runId).slice(0, 8)}…，不发控制命令`, 'warn');
    } catch (err) {
      return `回放加载失败: ${err.message}`;
    } finally {
      replayTransition.current = false;
      setReplayReadonly(Boolean(replayRef.current));
    }
  }, [displayScene, pushReplaySnapshot, showBanner]);

  const exitReplay = useCallback(async () => {
    if (replayTransition.current || !replayRef.current) return;
    replayTransition.current = true;
    try {
      const state = await api.getState();
      assertLiveSnapshot(state);
      displayScene(state.scene);
      liveTelemetryRef.current = {
        terminals: state.terminals, coopState: state.coop_state || null,
        alignment: state.pair_alignment ?? null,
        linkState: state.link_state ?? state.pair_alignment ?? null,
        simTimeS: state.sim_time_s ?? null, autoMast: state.auto_mast ?? null,
        serverMonoMs: performance.now(), receivedAt: performance.now(),
      };
      for (const listener of telemetryListenersRef.current) {
        listener(liveTelemetryRef.current);
      }
      commitUiState(state, JSON.stringify(state.obstacles || []));
      appendEvents(state.recent_events || []);
      setTelemetryOnline(false);
      setWsConnected(false);
      replayRef.current = null;
      setReplay(null);
      setReplayReadonly(false);
    } catch (err) {
      showBanner(`实时状态刷新失败，仍保持只读回放，请重试退出：${err.message}`);
    } finally {
      replayTransition.current = false;
    }
  }, [appendEvents, commitUiState, displayScene, showBanner]);

  // 回放播放时钟：按倍速推进仿真时间，帧快照同步沙盘/曲线/面板。
  useEffect(() => {
    if (!replay?.playing) return undefined;
    let raf = 0;
    let last = performance.now();
    const tick = (now) => {
      raf = requestAnimationFrame(tick);
      const dt = Math.max(0, Math.min(0.1, (now - last) / 1000)); // 切后台/卡顿不跳帧、不倒退
      last = now;
      const cur = replayRef.current;
      if (!cur?.playing) return;
      const end = cur.data.sim_end_s ?? cur.t;
      const nextT = Math.min(end, cur.t + dt * cur.speed);
      const next = { ...cur, t: nextT, playing: nextT < end };
      replayRef.current = next;
      setReplay(next);
      pushReplaySnapshot(cur.data, nextT);
    };
    raf = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(raf);
  }, [replay?.playing, pushReplaySnapshot]);

  useEffect(() => {
    if (replay?.data) pushReplaySnapshot(replay.data, replay.t);
    // 仅进入回放时补推首帧（曲线重挂载后需要起点）；播放/拖动另行推送。
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [replay?.data?.run_id]);

  const seekReplay = useCallback((t) => {
    const cur = replayRef.current;
    if (!cur) return;
    const next = { ...cur, t };
    replayRef.current = next;
    setReplay(next);
    pushReplaySnapshot(cur.data, t);
  }, [pushReplaySnapshot]);

  // 回放派生展示：车位/杆高/SNR/LoS/决策事件按仿真时间同步。
  const replaySnap = replay ? replaySnapshot(replay.data, replay.t) : null;
  const overlays = sceneOverlays(replay, sceneData?.scene_id, obstacles,
    heatmapData, autoMast?.position_selection, replaySnap?.frame);
  const replayLogs = replay
    ? (replay.data.decision_events || [])
      .filter((e) => e.sim_time_s != null && e.sim_time_s <= replay.t)
      .map((e) => ({ event_id: e.event_id, event_type: e.event_type,
        sim_time_s: e.sim_time_s, summary: e.message, category: 'REPLAY' }))
    : null;

  const markers = useMemo(
    () => decisionMarkers(replayLogs || logs),
    // eslint-disable-next-line react-hooks/exhaustive-deps
    [logs, replay?.t, replay?.data?.run_id]);
  const chartThresholds = useMemo(() => ({
    trigger: autoMast?.config?.trigger_snr_db,
    recovery: autoMast?.config?.recovery_snr_db,
    target: autoMast?.config?.target_snr_db,
    gradeGood: linkState?.grade_snr_good_db,
    gradeFair: linkState?.grade_snr_fair_db,
  }), [autoMast, linkState]);

  const readOnly = Boolean(replay) || !wsConnected || !sceneData;
  const [seriesSpeed, setSeriesSpeed] = useState(1);
  const lab = useSeriesExperiment(seriesSpeed, readOnly);
  const labActive = Boolean(lab.task);
  const visibleScene = lab.scene && lab.scene.scene_id !== sceneData?.scene_id
    ? lab.scene : sceneData;
  const labFrame = useMemo(() => experimentFrame(lab.data, lab.index, lab.playing),
    [lab.data, lab.index, lab.playing]);
  const initialLabTerminal = useMemo(() => {
    if (!lab.data) return null;
    const terminals = experimentFrame(lab.data, 0).terminals;
    return Object.keys(terminals)[0] ?? null;
  }, [lab.data]);
  useEffect(() => {
    if (initialLabTerminal) setSelectedTerminal(initialLabTerminal);
  }, [initialLabTerminal, lab.data]);
  useEffect(() => {
    if (lab.scene) {
      setActiveFloor(lab.scene.floors?.length > 1 && viewMode !== '2D' ? 'ALL' : 0);
    }
  }, [lab.scene, viewMode]);

  function exitSeries() {
    lab.exit();
    setActiveFloor(sceneData?.floors?.length > 1 && viewMode !== '2D' ? 'ALL' : 0);
  }

  async function handleDisplayedSceneSwitch(sceneId) {
    if (sceneId !== sceneData?.scene_id && !await confirmChange('切换场景')) return;
    if (labActive) exitSeries();
    if (sceneId !== sceneData?.scene_id) await handleSceneSwitch(sceneId);
  }

  const displayTerminal = labFrame && !labFrame.terminals[selectedTerminal]
    ? Object.keys(labFrame.terminals)[0] ?? selectedTerminal
    : selectedTerminal;
  return (
    <div className="app-shell">
      <DeviceDialog readOnly={readOnly} onOpen={labActive ? lab.pause : undefined}
        onSave={labActive ? lab.refreshParameters : undefined} />
      {labActive && <SeriesDialogs lab={lab} />}
      <dialog ref={changeDialog} className="change-dialog" aria-labelledby="change-title"
        onClose={() => {
          resolveChange.current?.(changeDialog.current.returnValue === 'confirm');
          resolveChange.current = null;
        }}>
        <h2 id="change-title">确认{changeLabel}</h2>
        <p>当前仍有任务，{changeLabel}会中断运行并清除现场状态。</p>
        <form method="dialog">
          <button value="cancel">保留当前任务</button>
          <button className="btn-danger" disabled={readOnly} value="confirm">确认{changeLabel}</button>
        </form>
      </dialog>
      <TopBar
        scenes={scenes}
        currentSceneId={visibleScene?.scene_id}
        seriesMenu={<SeriesMenu task={lab.task} onSelect={lab.choose} onExit={exitSeries} disabled={readOnly} />}
        seriesActive={labActive}
        viewMode={viewMode}
        speedMultiplier={labActive ? seriesSpeed : speedMultiplier}
        simClock={labActive ? { sim_time_s: lab.f?.time ?? 0 } : replay ? { sim_time_s: replay.t,
          wall_time_s: replaySnap?.frame?.wall_time_s, replay: true } : simClock}
        onBatteryProfileChange={handleBatteryProfileChange}
        wsConnected={wsConnected}
        lastFrame={lastFrame} readOnly={readOnly}
        onSceneSwitch={handleDisplayedSceneSwitch}
        onViewModeChange={handleViewModeChange}
        onSpeedChange={labActive ? setSeriesSpeed : handleSpeedChange}
        onReset={labActive ? () => lab.jump(0) : async () => { if (await confirmChange('全局复位')) handleReset(); }}
      />

      <div className="main-workspace">
        <div className="stage-column">
        {banner && (
          <div className={`alert-banner ${banner.type === 'warn' ? 'warn' : ''}`}>
            <span>{banner.message}</span>
            <button onClick={() => setBanner(null)}>关闭</button>
          </div>
        )}

        <SceneViewport
          sceneData={visibleScene}
          seriesActive={labActive}
          labData={lab.data}
          labFrame={labFrame}
          labClock={lab.clock}
          labPlaying={lab.playing}
          liveTelemetryRef={liveTelemetryRef}
          subscribeTelemetry={subscribeTelemetry}
          obstacles={labActive ? [] : overlays.obstacles}
          viewMode={viewMode}
          onViewModeChange={handleViewModeChange}
          activeFloor={activeFloor}
          selectedTerminal={displayTerminal}
          onSelectTerminal={setSelectedTerminal}
          draftWaypoints={labActive || replay ? [] : draftWaypoints}
          pickMode={!readOnly && !labActive && pickMode}
          onExitPickMode={handleExitPickMode}
          focusRequest={focusRequest}
          onMapClick={handleMapClick}
          onFloorChange={setActiveFloor}
          heatmapData={overlays.heatmap}
          heatmapVisible={!labActive && !replay && heatmapVisible}
          candidatePoints={labActive ? null : overlays.candidates}
          selectedCandidate={labActive ? null : overlays.selected}
        />
        {replay && (
          <ReplayBar
            data={replay.data} t={replay.t} playing={replay.playing}
            speed={replay.speed}
            onPlayPause={() => {
              // 同步更新 ref：播放 tick 读 ref，仅 setReplay 会与 tick 竞态。
              const cur = replayRef.current;
              if (!cur) return;
              const next = {
                ...cur,
                playing: !cur.playing,
                t: !cur.playing && cur.t >= (cur.data.sim_end_s ?? cur.t)
                  ? (cur.data.sim_start_s ?? 0) : cur.t,
              };
              replayRef.current = next;
              setReplay(next);
            }}
            onSeek={seekReplay}
            onSpeed={(speed) => {
              const cur = replayRef.current;
              if (!cur) return;
              const next = { ...cur, speed };
              replayRef.current = next;
              setReplay(next);
            }}
            onExit={exitReplay}
          />
        )}
        {labActive ? <SeriesTimeline lab={lab} /> : <SnrChart
          key={replay ? `replay-${replay.data.run_id}` : 'live'}
          subscribeTelemetry={subscribeTelemetry}
          disconnected={!wsConnected}
          thresholds={replay ? recordedThresholds(replaySnap?.frame) : chartThresholds}
          markers={markers}
          selectedEventId={selectedEventId}
          onSelectEvent={setSelectedEventId}
          sceneId={sceneData?.scene_id}
          replayData={replay?.data || null}
          replayT={replay?.t ?? null}
        />}
        </div>

        <ControlPanel
          sceneData={visibleScene}
          seriesPanel={labActive ? <SeriesPanel lab={lab} /> : null}
          onExitSeries={exitSeries}
          replayActive={Boolean(replay)} readOnly={readOnly} ensureExperimentScene={ensureExperimentScene}
          telemetry={labActive ? labFrame?.terminals : replaySnap ? replaySnap.terminals : telemetry}
          liveTerminals={labActive && wsConnected && !replay ? telemetry : undefined}
          coopState={replay ? null : coopState}
          alignment={replaySnap ? replaySnap.linkState : linkState}
          alignmentMode={alignmentMode}
          logs={replayLogs || logs}
          selectedEventId={selectedEventId}
          onSelectEvent={setSelectedEventId}
          onToggleAlignment={handleAlignmentToggle}
          collection={replay ? null : collection}
          dualAlignDemo={replay ? null : dualAlignDemo}
          linkCompare={replay ? null : linkCompare}
          experiment={replay ? null : experiment}
          onExperimentUpdate={setExperiment}
          onLinkCompare={handleLinkCompare}
          autoMast={replay ? replaySnap?.autoMast ?? null : autoMast}
          linkParamsStatus={replay ? null : linkParamsStatus}
          onAutoMastMode={handleAutoMastMode}
          heatmapVisible={!replay && heatmapVisible}
          heatmapData={overlays.heatmap}
          heatmapLoading={heatmapLoading}
          onToggleHeatmap={handleToggleHeatmap}
          onRefreshHeatmap={refreshHeatmap}
          positionSelectionEnabled={positionSelectionEnabled}
          onPositionSelectionEnabled={setPositionSelectionEnabled}
          speedMultiplier={speedMultiplier}
          onDualAlignDemo={handleDualAlignDemo}
          onCollectionUpdate={setCollection}
          onCollectionResync={async (reason) => {
            showBanner(`状态已过期：${reason}`, 'warn');
            const state = await api.getState();
            setCollection(state.collection ?? null);
            setLinkCompare(state.link_compare ?? null);
            setAutoMast(state.auto_mast ?? null);
            if (state.scene_id !== sceneData?.scene_id) await loadSceneJson(state.scene_id);
          }}
          onOpenHistory={labActive ? lab.records : () => setHistoryOpen(true)}
          obstacles={overlays.obstacles}
          selectedTerminal={displayTerminal}
          draftWaypoints={draftWaypoints}
          pickMode={pickMode}
          onTogglePickMode={() => setPickMode((v) => !v)}
          collapsed={panelCollapsed}
          onToggleCollapse={() => setPanelCollapsed((v) => !v)}
          onFocusTerminal={(tid) => setFocusRequest({ terminalId: tid, ts: Date.now() })}
          onSelectTerminal={setSelectedTerminal}
          onAddWaypoint={(wp) => setDraftWaypoints((prev) => [...prev, wp])}
          onRemoveWaypoint={(idx) =>
            setDraftWaypoints((prev) => prev.filter((_, i) => i !== idx))
          }
          onClearWaypoints={() => setDraftWaypoints([])}
          onDispatchTask={handleDispatchTask}
          onDispatchCoopTask={handleDispatchCoopTask}
          onCoopCommand={handleCoopCommand}
          onControlGimbal={handleControlGimbal}
          onRunTemplate={handleRunTemplate}
          onSendCommand={handleSendCommand}
          onToggleObstacle={handleToggleObstacle}
          onClearObstacles={handleClearObstacles}
          onInjectLowBattery={handleInjectLowBattery}
          onInjectLocLoss={handleInjectLocLoss}
        />
      </div>

      {!labActive && !replay && <LogDrawer logs={logs} onClear={handleClearLogs} />}
      {historyOpen && <RunHistory scenes={scenes} onClose={() => setHistoryOpen(false)} onReplay={startReplay} />}
    </div>
  );
}
