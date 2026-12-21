import { openDevice } from '../experiments/Devices';
import React, { useState } from 'react';

const TopBar = React.memo(function TopBar({
  scenes,
  seriesMenu,
  seriesActive = false,
  currentSceneId,
  viewMode,
  speedMultiplier,
  simClock,
  onBatteryProfileChange,
  wsConnected,
  readOnly,
  lastFrame,
  onSceneSwitch,
  onViewModeChange,
  onSpeedChange,
  onReset,
}) {
  // 倍速 2×/5× 不和 1× 并排：默认只留 1×，2×/5× 收到“更多倍速”里。
  // 时延演示必须在 1× 下做，点到 2×/5× 时顶栏出现黄色提示条。
  const [showMoreSpeed, setShowMoreSpeed] = useState(false);
  return (
    <>
    <header className="top-bar">
      <div className="brand">
        <span>三维无线通信仿真平台</span>
        <span className="brand-badge">V1</span>
        <button onClick={() => openDevice('ugv_01')}>设备参数</button>
        <span className={`connection-badge ${simClock?.replay ? 'historical' : wsConnected ? 'online' : 'offline'}`}
          role="status">
          {simClock?.replay ? '历史回放 · 只读' : wsConnected ? '遥测在线'
            : lastFrame ? '遥测中断 · 只读' : '等待遥测 · 只读'}
        </span>
      </div>

      <div className="top-controls">
        {seriesMenu}
        <div className="ctrl-group">
          <span className="ctrl-label">场景</span>
          <select
            aria-label="场景" disabled={readOnly}
            title={scenes?.find(s => s.scene_id === currentSceneId)?.name}
            value={currentSceneId || ''}
            onChange={(e) => onSceneSwitch(e.target.value)}
            className="scene-select"
          >
            {(scenes || []).map((s) => (
              <option key={s.scene_id} value={s.scene_id}>
                {s.name}
              </option>
            ))}
          </select>
        </div>

        <div className="ctrl-group">
          <span className="ctrl-label">视角</span>
          {/* P2-6：视角按钮文案统一——前两个是“怎么看”，第三个也是“怎么看”
              （第三人称跟随），不再是“看谁”。 */}
          <button aria-pressed={viewMode === 'COMM'} className={viewMode === 'COMM' ? 'active' : ''} onClick={() => onViewModeChange('COMM')} title="双车、天线、障碍物与通信射线同框">
            通信观察
          </button>
          <button aria-pressed={viewMode === '3D'} className={viewMode === '3D' ? 'active' : ''} onClick={() => onViewModeChange('3D')}>
            3D 全景
          </button>
          <button aria-pressed={viewMode === 'OBSERVE'} className={viewMode === 'OBSERVE' ? 'active' : ''} onClick={() => onViewModeChange('OBSERVE')} title="第三人称 · 跟随选中终端">
            跟随车辆
          </button>
          <button aria-pressed={viewMode === '2D'} className={viewMode === '2D' ? 'active' : ''} onClick={() => onViewModeChange('2D')}>
            2D 地图
          </button>
        </div>

        {!simClock?.replay && <fieldset disabled={readOnly && !seriesActive} className="ctrl-group" aria-label="仿真倍速">
          <span className="ctrl-label">倍速</span>
          <button
            aria-pressed={speedMultiplier === 1} className={speedMultiplier === 1 ? 'active' : ''}
            onClick={() => onSpeedChange(1)}
          >
            1×
          </button>
          <button
            aria-expanded={showMoreSpeed}
            title="更多倍速（时延演示请用 1×）"
            onClick={() => setShowMoreSpeed((v) => !v)}
          >
            {speedMultiplier === 1 ? '更多倍速' : `当前 ${speedMultiplier}×`} {showMoreSpeed ? '▴' : '▾'}
          </button>
          {showMoreSpeed && [2, 5].map((sp) => (
            <button
              key={sp}
              aria-pressed={speedMultiplier === sp} className={speedMultiplier === sp ? 'active' : ''}
              onClick={() => onSpeedChange(sp)}
            >
              {sp}×
            </button>
          ))}
        </fieldset>}

        {/* 双时钟 + 电量档位（方案 §2.4）：仿真时间/墙钟时间同时标，档位 demo=演示加速、realistic=真实功率模型。 */}
        <div className="ctrl-group">
          <span
            className="clock-label"
            title={seriesActive ? '当前任务的模型时间，播放进度受倍速控制' : simClock?.replay ? '历史记录时间' : `电量档位：${simClock?.battery_profile === 'realistic' ? '真实功率模型（48V/24Ah，充电 1.5h）' : '演示加速（充电 +3.0%/min）'}；仿真时间按倍速推进，墙钟时间按真实流逝`}
          >
            {!seriesActive && !simClock?.replay && lastFrame && `末帧 ${lastFrame} · `}
            {seriesActive ? '任务仿真 ' : '仿真 '}{(simClock?.sim_time_s ?? 0).toFixed(1)}s
            {!seriesActive && ` · 墙钟 ${Number.isFinite(simClock?.wall_time_s) ? `${simClock.wall_time_s.toFixed(1)}s` : '—'}`}
          </span>
          {!seriesActive && !simClock?.replay && <button disabled={readOnly}
            className={simClock?.battery_profile === 'realistic' ? 'active' : ''}
            title="切到真实功率档（续航测算用；日常演示请用演示档）"
            onClick={() => onBatteryProfileChange?.(simClock?.battery_profile === 'realistic' ? 'demo' : 'realistic')}
          >
            电量：{simClock?.battery_profile === 'realistic' ? '功率模型' : '演示档'}
          </button>}
        </div>

        {/* P2-4：窄屏下“全局复位”只留图标（.reset-btn .reset-text 隐藏）。 */}
        <button className="reset-btn" disabled={readOnly && !seriesActive}
          aria-label={seriesActive ? '实验复位' : '全局复位'}
          title={seriesActive ? '复位当前实验进度' : '全局复位'} onClick={onReset}>
          <span aria-hidden="true">↺ </span>
          <span className="reset-text">{seriesActive ? "实验复位" : "全局复位"}</span>
        </button>
      </div>
    </header>
    {!seriesActive && !simClock?.replay && speedMultiplier !== 1 && (
      <div className="speed-warning" role="alert">
        当前 {speedMultiplier}×，测量时延请切回 1×。
        <button type="button" disabled={readOnly} onClick={() => onSpeedChange(1)}>切回 1×</button>
      </div>
    )}
    </>
  );
});

export default TopBar;
