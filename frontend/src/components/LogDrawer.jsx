import React, { useState } from 'react';

function fmtTime(ms) {
  const d = new Date(ms);
  return d.toTimeString().slice(0, 8);
}

const LogDrawer = React.memo(function LogDrawer({ logs, onClear }) {
  const [expanded, setExpanded] = useState(true);
  const [filter, setFilter] = useState('ALL');

  const filtered = filter === 'ALL' ? logs : logs.filter((l) => l.category === filter);

  return (
    <section className={`log-drawer ${expanded ? 'expanded' : 'collapsed'}`}>
      <div className="log-header" onClick={() => setExpanded((v) => !v)}>
        <div style={{ display: 'flex', alignItems: 'center', gap: 10 }}>
          <strong>{expanded ? '▼' : '▲'} API 报文与离散事件日志</strong>
          <span style={{ color: '#94a3b8' }}>仅记录指令/状态机/告警/场景切换（最多保留 200 条）</span>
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
              <div key={item.event_id} className="log-line">
                <span className="log-time">{fmtTime(item.timestamp_ms)}</span>
                <span className={`log-cat ${item.category}`}>{item.category}</span>
                <span className="log-summary">{item.summary}</span>
                {item.payload && Object.keys(item.payload).length > 0 && (
                  <span className="log-payload">{JSON.stringify(item.payload)}</span>
                )}
              </div>
            ))
          )}
        </div>
      )}
    </section>
  );
});

export default LogDrawer;
