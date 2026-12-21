import React, { useState } from 'react';
import { api } from '../api/client';

const vehicles = { ugv_01: '机器车 1', ugv_02: '机器车 2', dog_01: '机器狗' };
const materials = { '玻璃': 5, '木板': 8, '混凝土': 15, '金属': 25 };

function Layout({ scene, result }) {
  const { width, height } = scene;
  const scale = width / 310;
  return <svg viewBox={[-scale*5, -scale*5, width+10*scale, height+10*scale].join(' ')}
    style={{ width: '100%', background: '#f1f5f9', borderRadius: 6 }} aria-label="测量布置俯视图">
    {result.objects.map((s, i) => <rect key={i} x={s.x} y={s.y} width={s.w} height={s.h}
      fill={['partition','rack'].includes(s.type) ? '#d97706' : '#94a3b8'}><title>{s.label}</title></rect>)}
    <line x1={result.start[0]} y1={result.start[1]} x2={result.end[0]} y2={result.end[1]}
      stroke="#0369a1" strokeWidth={scale*2} strokeDasharray={result.link.nlos_loss_db ? '5 3' : undefined} />
    {[result.start,result.end].map(([x,y],i) => <circle key={i} cx={x} cy={y} r={scale*4}
      fill={i ? '#0d9488' : '#2563eb'} stroke="white" strokeWidth={scale} />)}
  </svg>;
}

export default function SurveyPanel({ scene, readOnly }) {
  const spec = scene.survey;
  const { kind } = spec;
  const [form, setForm] = useState({ tx: spec.tx, rx: spec.rx, tx_height: 1.2, rx_height: 1.2,
    angle: 0, loss: 15, panel: false, diffraction: true, position: 50, rows: 3, spacing: 4,
    height: ({ wall: 4.5, rack: 2.4, box: 1.05 })[kind] ?? 1.5, width: 1.2 });
  const [result, setResult] = useState(null);
  const [pending, setPending] = useState(false);
  const [error, setError] = useState('');
  const points = [...scene.waypoints, ...(spec.samples || [])];
  const update = patch => {
    setForm({ ...form, ...patch });
    setResult(null);
    setError('');
  };
  const field = (key, label, min, max, step = 'any') => <label>{label}
    <input type="number" min={min} max={max} step={step} required value={form[key]}
      onChange={e => update({ [key]: e.target.value })} /></label>;
  const endpoint = (key, label) => <label>{label}
    <select value={form[key]} onChange={e => {
      const value = e.target.value;
      const patch = { [key]: value };
      if (kind === 'box' && key === 'rx') {
        const long = ['P05','P06'].includes(value);
        Object.assign(patch, { height: long ? 3 : 1.05, width: long ? 16 : 1.2 });
      }
      update(patch);
    }}>
      {points.map(p => <option key={p.point_id} value={p.point_id}>
        {spec.stations.includes(p.point_id) ? '固定端 · ' : ''}{p.point_id} {p.name}
      </option>)}
      {Object.entries(vehicles).map(([id, name]) => <option key={id} value={id}>{name} · 当前位置</option>)}
    </select></label>;
  const submit = async e => {
    e.preventDefault();
    setPending(true);
    setError('');
    try { setResult(await api.survey(scene.scene_id, form)); }
    catch (err) { setResult(null); setError(err.message); }
    finally { setPending(false); }
  };
  const adjustable = ['wall','rack','box'].includes(kind) || form.panel;
  return <form className="panel-stack survey-panel" onSubmit={submit}>
    <section className="step-block">
      <div className="step-head">{scene.name}</div>
      <small>{spec.hint}</small>
      <fieldset disabled={pending || readOnly}>
        {endpoint('tx','发射端（蓝）')}{endpoint('rx','接收端（绿）')}
        <div className="collection-grid">
          {field('tx_height','发射高度 (m)',.2,3.5)}
          {field('rx_height','接收高度 (m)',.2,3.5)}
          {field('angle','发射偏角 (°)',-180,180)}
          {field('loss',kind === 'floor' ? '楼板损耗 (dB)' : '每处遮挡 (dB)',0,80)}
        </div>
        {kind !== 'floor' && <div className="survey-materials">
          {Object.entries(materials).map(([name,loss]) => <button type="button" key={name}
            onClick={() => update({loss})}>{name} {loss}</button>)}
        </div>}
        {kind === 'panel' && <label><input type="checkbox" checked={form.panel}
          onChange={e => update({panel:e.target.checked})} /> 加入可换遮挡板</label>}
        {kind === 'corner' && <label><input type="checkbox" checked={form.diffraction}
          onChange={e => update({diffraction:e.target.checked})} /> 内角采用单刃绕射近似</label>}
        {kind === 'box' && <small>接收端选 P05 或 P06 调长墙，其他点调短箱。</small>}
        <div className="collection-grid">
          {adjustable && field('height','遮挡高度 (m)',.1,6)}
          {(form.panel || kind === 'box') && <>{field('width','遮挡宽度 (m)',.2,20)}
            {field('position','沿测线位置 (%)',10,90)}</>}
          {kind === 'rack' && <>{field('rows','货架排数',0,3,1)}{field('spacing','排间距 (m)',2,4.5)}</>}
        </div>
        <button className="primary" type="submit" disabled={form.tx===form.rx}>
          {pending ? '计算中…' : '计算链路'}</button>
        {form.tx===form.rx && <small>请选择两个不同端点。</small>}
      </fieldset>
      <small>按所选高度和当前位置单次试算。材料损耗为示例值，布局调整仅作用于下方测量图。</small>
      {error && <div role="alert">{error}</div>}
    </section>
    {result && <section className="step-block">
      <div className="step-head">预测信噪比 {result.link.snr_db} dB</div>
      <Layout scene={scene} result={result} />
      <div className="kv-grid">
        <div>距离 {result.distance} m</div><div>路损 {result.link.path_loss_db} dB</div>
        <div>接收功率 {result.link.rx_power_dbm} dBm</div>
        <div>遮挡总损耗 {result.link.nlos_loss_db} dB</div>
      </div>
      {result.extra_db > 0 && <small>{kind === 'floor' ? '楼板' : '转角绕射'}损耗 {result.extra_db} dB</small>}
      <small>仿真 {result.sim_time_s} 秒 · {result.blockers.join('、') || '未穿过其他障碍物'}</small>
    </section>}
  </form>;
}
