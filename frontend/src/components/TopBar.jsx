import React from 'react';

const TopBar = React.memo(function TopBar({
  scenes,
  currentSceneId,
  viewMode,
  speedMultiplier,
  wsConnected,
  onSceneSwitch,
  onViewModeChange,
  onSpeedChange,
  onReset,
}) {
  return (
    <header className="top-bar">
      <div className="brand">
        <span>虚拟多终端仿真系统</span>
        <span className="brand-badge">V1</span>
        <span
          style={{
            fontSize: 11,
            fontWeight: 600,
            color: wsConnected ? '#15803d' : '#b91c1c',
            background: wsConnected ? '#dcfce7' : '#fee2e2',
            padding: '2px 8px',
            borderRadius: 99,
          }}
        >
          {wsConnected ? '● 20Hz 实时连接' : '○ 连接断开'}
        </span>
      </div>

      <div className="top-controls">
        <div className="ctrl-group">
          <span className="ctrl-label">场景</span>
          <select
            value={currentSceneId || ''}
            onChange={(e) => onSceneSwitch(e.target.value)}
            style={{ minWidth: 185 }}
          >
            {(scenes || []).map((s) => (
              <option key={s.scene_id} value={s.scene_id}>
                {s.name} ({s.scene_id})
              </option>
            ))}
          </select>
        </div>

        <div className="ctrl-group">
          <span className="ctrl-label">视角</span>
          <button className={viewMode === '2D' ? 'active' : ''} onClick={() => onViewModeChange('2D')}>
            2D 地图
          </button>
          <button className={viewMode === '3D' ? 'active' : ''} onClick={() => onViewModeChange('3D')}>
            3D 自由视角
          </button>
          <button aria-pressed={viewMode === 'OBSERVE'} className={viewMode === 'OBSERVE' ? 'active' : ''} onClick={() => onViewModeChange('OBSERVE')}>
            观察终端
          </button>
        </div>

        <div className="ctrl-group">
          <span className="ctrl-label">倍速</span>
          {[1, 2, 5].map((sp) => (
            <button
              key={sp}
              className={speedMultiplier === sp ? 'active' : ''}
              onClick={() => onSpeedChange(sp)}
            >
              {sp}×
            </button>
          ))}
        </div>

        <button onClick={onReset}>全局复位</button>
      </div>
    </header>
  );
});

export default TopBar;
