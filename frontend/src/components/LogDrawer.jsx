import React, { useState } from 'react';

function fmtTime(ms) {
  const d = new Date(ms);
  return d.toTimeString().slice(0, 8);
}

// 日志里的 UUID 一律只留前 8 位，避免一行被 task_id 占满。
function shortenUuids(text) {
  return text.replace(/[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}/gi, (m) => m.slice(0, 8));
}

function LogLine({ item }) {
  // 日志 JSON 默认隐藏，只留一句话摘要，点一下才展开看详情。
  const [showPayload, setShowPayload] = useState(false);
  const hasPayload = item.payload && Object.keys(item.payload).length > 0;
  const payloadText = hasPayload ? shortenUuids(JSON.stringify(item.payload, null, 2)) : '';
  return (
    <div className="log-line">
      <span className="log-time" title={`墙钟 ${fmtTime(item.timestamp_ms)}`}>
        {item.sim_time_s == null ? fmtTime(item.timestamp_ms) : `仿真 ${Number(item.sim_time_s).toFixed(1)}s`}
      </span>
      <span className={`log-cat ${item.category}`}>{item.category}</span>
      <span className="log-summary">{item.summary}</span>
      {hasPayload && (
        <button
          type="button"
          className="log-payload-toggle"
          aria-expanded={showPayload}
          onClick={() => setShowPayload((v) => !v)}
        >
          {showPayload ? '收起详情 ▴' : '详情 ▾'}
        </button>
      )}
      {showPayload && hasPayload && (
        <pre className="log-payload-details">{payloadText}</pre>
      )}
    </div>
  );
}

const LogDrawer = React.memo(function LogDrawer({ logs, onClear }) {
  // 默认收起：日志是给调试看的，默认只留 34px 标题条，不挤占 3D 画面。
  const [expanded, setExpanded] = useState(false);
  const [filter, setFilter] = useState('ALL');

  const filtered = filter === 'ALL' ? logs : logs.filter((l) => l.category === filter);

  return (
    <section className={`log-drawer ${expanded ? 'expanded' : 'collapsed'}`}>
      <div className="log-header" onClick={() => setExpanded((v) => !v)}>
        <div style={{ display: 'flex', alignItems: 'center', gap: 10 }}>
          <strong>{expanded ? '▼' : '▲'} 调试日志</strong>
          <span style={{ color: '#94a3b8' }}>指令 / 状态机 / 告警（仿真时间，最多 200 条）</span>
        </div>
        <div className="log-header-actions" onClick={(e) => e.stopPropagation()}>
          {['ALL', 'API_IN', 'STATE_CHANGE', 'ALERT', 'SCENE'].map((cat) => (
            <button
              key={cat}
              className={filter === cat ? 'active' : ''}
              onClick={() => setFilter(cat)}
            >
              {cat === 'ALL' ? `全部(${logs.length})` : cat}
            </button>
          ))}
          <button onClick={onClear}>清空</button>
        </div>
      </div>

      {expanded && (
        <div className="log-body">
          {filtered.length === 0 ? (
            <div style={{ color: '#64748b', padding: '12px 0' }}>暂无日志记录...</div>
          ) : (
            filtered.map((item) => (
              <LogLine key={item.event_id} item={item} />
            ))
          )}
        </div>
      )}
    </section>
  );
});

export default LogDrawer;
