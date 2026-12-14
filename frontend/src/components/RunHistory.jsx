import React, { useEffect, useRef, useState } from 'react';
import { api } from '../api/client';
import { RUN_STATES } from './CollectionPanel';

const sources = { usrp_infra: '上位平台', vts_web: '仿真本地' };
const types = {
  dual_align_demo: '双车动态对准演示', dual_ugv_collect: '双车数据采集', 'navigation.goto': '上位导航', WAYPOINT_DWELL: '多点停泊',
  ROUTE_PATROL: '循环巡检', AVOIDANCE_PATROL: '避障巡检', TERRAIN_REACH: '复杂地形抵达',
  POSTURE_DEMO: '定点姿态', AUTO_CHARGE: '返航充电', ESCORT_TRACK: '定距跟随', RELAY_HANDOFF: '接力协同',
};
const time = (value) => value ? new Date(value).toLocaleString() : '—';
const percent = (value) => value == null ? '—' : (100 * value).toFixed(1) + '%';
const pageSize = 25;

export default function RunHistory({ scenes, onClose, onReplay }) {
  const dialog = useRef(null);
  const [filters, setFilters] = useState({ source: '', task_type: '', scene: '', status: '' });
  const [offset, setOffset] = useState(0);
  const [refresh, setRefresh] = useState(0);
  const [page, setPage] = useState(null);
  const [selected, setSelected] = useState('');
  const [record, setRecord] = useState(null);
  const [error, setError] = useState('');
  const [detailError, setDetailError] = useState('');
  const [replayError, setReplayError] = useState('');
  const [opening, setOpening] = useState(false);
  const openReplay = async id => {
    if (opening || !onReplay) return;
    setOpening(true);
    setReplayError('');
    try { setReplayError(await onReplay(id) || ''); }
    catch (err) { setReplayError(err.message); }
    finally { setOpening(false); }
  };
  useEffect(() => { dialog.current.showModal(); }, []);
  useEffect(() => {
    const controller = new AbortController();
    setError('');
    setPage(null);
    setReplayError('');
    api.getRuns({ ...filters, offset, limit: pageSize }, controller.signal).then(data => {
      if (!controller.signal.aborted) setPage(data);
    }).catch(err => { if (!controller.signal.aborted) setError(err.message); });
    return () => controller.abort();
  }, [filters, offset, refresh]);
  useEffect(() => {
    const controller = new AbortController();
    setRecord(null);
    setDetailError('');
    if (selected) api.getRun(selected, controller.signal)
      .then(data => { if (!controller.signal.aborted) setRecord(data); })
      .catch(err => { if (!controller.signal.aborted) setDetailError(err.message); });
    return () => controller.abort();
  }, [selected, refresh]);

  const loading = (!page && !error) || Boolean(selected && !record && !detailError);
  const retry = <button disabled={opening || loading} onClick={() => setRefresh(n => n + 1)}>重试</button>;
  const filter = (name, label, options) => <label>{label}
    <select value={filters[name]} onChange={event => {
      setFilters({ ...filters, [name]: event.target.value }); setOffset(0); setSelected('');
    }}>
      <option value="">全部</option>
      {Object.entries(options).map(([value, text]) => <option key={value} value={value}>{text}</option>)}
    </select>
  </label>;

  return <dialog ref={dialog} className="run-history" onClose={onClose} aria-labelledby="run-history-title">
    <header className="step-head">
      <h2 id="run-history-title">运行记录</h2>
      <div><button disabled={loading || opening} onClick={() => setRefresh(refresh + 1)}>刷新</button><button onClick={() => dialog.current.close()}>关闭</button></div>
    </header>
    <div className="history-filters">
      {filter('source', '来源', sources)}
      {filter('task_type', '类型', types)}
      {filter('scene', '场景', Object.fromEntries(scenes.map(s => [s.scene_id, s.name])))}
      {filter('status', '状态', RUN_STATES)}
    </div>
    {error && <p role="alert">运行记录加载失败：{error} {retry}</p>}
    {detailError && <p role="alert">详情加载失败：{detailError} {retry}</p>}
    {replayError && <p role="alert">{replayError}</p>}
    {opening && <p role="status">正在载入回放及场景…</p>}
    {loading && <p role="status">{page ? '正在加载详情…' : '正在加载运行记录…'}</p>}
    {page && <div className="history-table">
      <table><thead><tr><th>开始时间</th><th>来源</th><th>任务</th><th>场景</th><th>状态</th><th>操作</th></tr></thead>
        <tbody>{page.items.map(item => <tr key={item.run_id}>
          <td>{time(item.started_at)}</td><td>{sources[item.source]}</td><td>{types[item.task_type] || item.task_type}</td>
          <td>{scenes.find(s => s.scene_id === item.scene)?.name || item.scene}</td><td>{RUN_STATES[item.status]}</td>
          <td><button onClick={() => setSelected(item.run_id)}>查看详情</button>{' '}
            <button disabled={opening || !item.replay_available || !onReplay}
              title={item.replay_available ? '只读回放该运行（不发控制命令）' : '该记录无回放帧/采样，无法回放'}
              onClick={() => openReplay(item.run_id)}>回放</button></td>
        </tr>)}</tbody>
      </table>
      {!page.items.length && <p>没有符合条件的运行记录。</p>}
      <div className="step-head">
        <button disabled={offset === 0} onClick={() => { setSelected(''); setOffset(offset - pageSize); }}>上一页</button>
        <span>共 {page.total} 条</span>
        <button disabled={offset + pageSize >= page.total} onClick={() => { setSelected(''); setOffset(offset + pageSize); }}>下一页</button>
      </div>
    </div>}
    {record && <section className="step-block history-detail">
      <h3>{types[record.task_type] || record.task_type} · {RUN_STATES[record.status]}</h3>
      <p>{record.nodes.join(' / ')} · {record.external_task_id || record.run_id}</p>
      <p>{time(record.started_at)} 至 {time(record.ended_at)} · 耗时 {record.summary.duration_s ?? '—'} s</p>
      <p>采样 {record.summary.sample_count ?? record.sample_count} · LoS {percent(record.summary.los_ratio)}
        {' · 平均速率 '}{record.summary.avg_rate_mbps == null ? '—' : `${record.summary.avg_rate_mbps.toFixed(0)} Mbps（理论上限）`}
        {' · 平均路损 '}{record.summary.avg_path_loss_db == null ? '—' : `${record.summary.avg_path_loss_db.toFixed(1)} dB`}
        {' · 平均 SNR '}{record.summary.avg_snr_db == null ? '—' : `${record.summary.avg_snr_db.toFixed(1)} dB`}
        {' · 平均穿墙数 '}{record.summary.avg_blocked_walls == null ? '—' : `${record.summary.avg_blocked_walls.toFixed(1)} 堵`}
        {' · 平均角误差 '}{record.summary.mean_alignment_error_deg?.toFixed(2) ?? '—'}°</p>
      {record.parameter_snapshot && (
        <p>参数快照：{record.parameter_snapshot.effective_source || 'backend/link_config.json'}
          {' · 指纹 '}{(record.parameter_snapshot.sha256 || '').slice(0, 12)}
          {' · 注册表指纹 '}{(record.parameter_snapshot.registry_sha256 || '').slice(0, 12)}
          {record.parameter_snapshot.params_stale ? ' · params_stale（文件已改未重启）' : ''}
          {record.parameter_snapshot.has_parameter_drift ? ' · 有参数漂移/同名标记' : ''}
          {' · '}{record.parameter_snapshot.source_summary || '模型假设·未核实'}</p>
      )}
      <p>回放数据：{record.replay_available
        ? `可回放（回放帧 ${record.replay_frame_count ?? 0} · 采样 ${record.sample_count ?? 0}）`
        : '无回放帧/采样，无法回放（旧记录缺数据，不伪造）'}</p>
      <div className="history-exports">
        {record.replay_available && onReplay && (
          <button disabled={opening} onClick={() => openReplay(record.run_id)}>历史回放（只读）</button>)}
        <a href={api.exportRun(record.run_id, 'json')} download>导出 JSON</a>
        {record.sample_count > 0 && <a href={api.exportRun(record.run_id, 'csv')} download>导出 CSV</a>}
      </div>
      <h4>事件时间线</h4>
      <ol>{record.events.map((event, index) =>
        <li key={index}>{time(event.timestamp)}
          {event.sim_time_s != null ? ` · 仿真 ${Number(event.sim_time_s).toFixed(1)}s` : ''}
          {' · '}{RUN_STATES[event.status] || event.status}
          {event.event_type ? ` · ${event.event_type}` : ''} · {event.message}</li>)}</ol>
    </section>}
  </dialog>;
}
