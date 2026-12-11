import React, { useCallback, useEffect, useRef, useState } from 'react';
import { api, createTelemetrySocket } from './api/client';
import TopBar from './components/TopBar';
import ControlPanel from './components/ControlPanel';
import LogDrawer from './components/LogDrawer';
import RunHistory from './components/RunHistory';
import SceneViewport from './scene3d/SceneViewport';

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
  ].join('#');
}

export default function App() {
  const [scenes, setScenes] = useState([]);
  const [sceneData, setSceneData] = useState(null);
  const [telemetry, setTelemetry] = useState(null);
  const [coopState, setCoopState] = useState(null);
  const [alignment, setAlignment] = useState(null);
  const [collection, setCollection] = useState(null);
  const [dualAlignDemo, setDualAlignDemo] = useState(null);
  const [linkCompare, setLinkCompare] = useState(null);
  const [historyOpen, setHistoryOpen] = useState(false);
  const [obstacles, setObstacles] = useState([]);
  const [speedMultiplier, setSpeedMultiplier] = useState(1);
  const [wsConnected, setWsConnected] = useState(false);
  // 双时钟 + 电量档位（方案 §2.4）：遥测同时标仿真时间/墙钟时间与档位。
  const [simClock, setSimClock] = useState({ sim_time_s: 0, wall_time_s: 0, battery_profile: 'demo' });

  // 默认视角 OBSERVE（跟随 ugv_01）：默认 3D 下终端太小看不清，
  // OBSERVE 已验证够大够清晰；只改默认值，不改视角逻辑。
  const [viewMode, setViewModeRaw] = useState('OBSERVE');
  const setViewMode = useCallback((mode) => {
    const safeMode = mode === '2D' || mode === 'OBSERVE' ? mode : '3D';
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
  const viewModeRef = useRef('OBSERVE');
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

  const loadSceneJson = useCallback(async (sceneId) => {
    currentSceneIdRef.current = sceneId;
    const data = await api.getScene(sceneId);
    if (currentSceneIdRef.current !== sceneId) return;
    setSceneData(data);
    setDraftWaypoints([]);
    if ((data.floors?.length || 1) > 1) {
      setActiveFloor(viewModeRef.current === '2D' ? 0 : 'ALL');
    } else {
      setActiveFloor(0);
    }
  }, []);

  // Initial load + WS subscription
  useEffect(() => {
    let mounted = true;
    const commitUiState = (msg, obstacleKey) => {
      lastUiFlushRef.current = performance.now();
      setTelemetry(msg.terminals);
      if (msg.coop_state) setCoopState(msg.coop_state);
      setAlignment(msg.pair_alignment ?? null);
      setCollection(msg.collection ?? null);
      setDualAlignDemo(msg.dual_align_demo ?? null);
      setLinkCompare(msg.link_compare ?? null);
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
    };

    const pushLiveSnapshot = (msg) => {
      const snapshot = {
        terminals: msg.terminals,
        coopState: msg.coop_state || null,
        alignment: msg.pair_alignment ?? null,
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
        if (msg.type === 'telemetry') {
          pushLiveSnapshot(msg);
          const hasEvents = Boolean(msg.events?.length);
          if (hasEvents) appendEvents(msg.events);
          if (msg.scene_id && msg.scene_id !== currentSceneIdRef.current) {
            loadSceneJson(msg.scene_id).catch(() => {
              if (currentSceneIdRef.current === msg.scene_id) currentSceneIdRef.current = null;
            });
          }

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
        if (mounted) setWsConnected(connected);
      }
    );

    return () => {
      mounted = false;
      if (uiFlushTimerRef.current) {
        clearTimeout(uiFlushTimerRef.current);
        uiFlushTimerRef.current = null;
      }
      closeWs();
    };
  }, [appendEvents, loadSceneJson, showBanner]);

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

  return (
    <div className="app-shell">
      <TopBar
        scenes={scenes}
        currentSceneId={sceneData?.scene_id}
        viewMode={viewMode}
        speedMultiplier={speedMultiplier}
        simClock={simClock}
        onBatteryProfileChange={handleBatteryProfileChange}
        wsConnected={wsConnected}
        onSceneSwitch={handleSceneSwitch}
        onViewModeChange={handleViewModeChange}
        onSpeedChange={handleSpeedChange}
        onReset={handleReset}
      />

      <div className="main-workspace">
        {banner && (
          <div className={`alert-banner ${banner.type === 'warn' ? 'warn' : ''}`}>
            <span>{banner.message}</span>
            <button onClick={() => setBanner(null)}>关闭</button>
          </div>
        )}

        <SceneViewport
          sceneData={sceneData}
          liveTelemetryRef={liveTelemetryRef}
          subscribeTelemetry={subscribeTelemetry}
          obstacles={obstacles}
          viewMode={viewMode}
          onViewModeChange={handleViewModeChange}
          activeFloor={activeFloor}
          selectedTerminal={selectedTerminal}
          onSelectTerminal={setSelectedTerminal}
          draftWaypoints={draftWaypoints}
          pickMode={pickMode}
          onExitPickMode={handleExitPickMode}
          focusRequest={focusRequest}
          onMapClick={handleMapClick}
          onFloorChange={setActiveFloor}
        />

        <ControlPanel
          sceneData={sceneData}
          telemetry={telemetry}
          coopState={coopState}
          alignment={alignment}
          onToggleAlignment={handleAlignmentToggle}
          collection={collection}
          dualAlignDemo={dualAlignDemo}
          linkCompare={linkCompare}
          onLinkCompare={handleLinkCompare}
          speedMultiplier={speedMultiplier}
          onDualAlignDemo={handleDualAlignDemo}
          onCollectionUpdate={setCollection}
          onCollectionResync={async (reason) => {
            showBanner(`状态已过期：${reason}`, 'warn');
            const state = await api.getState();
            setCollection(state.collection ?? null);
            setLinkCompare(state.link_compare ?? null);
            if (state.scene_id !== sceneData?.scene_id) await loadSceneJson(state.scene_id);
          }}
          onOpenHistory={() => setHistoryOpen(true)}
          obstacles={obstacles}
          selectedTerminal={selectedTerminal}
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

      <LogDrawer logs={logs} onClear={handleClearLogs} />
      {historyOpen && <RunHistory scenes={scenes} onClose={() => setHistoryOpen(false)} />}
    </div>
  );
}
