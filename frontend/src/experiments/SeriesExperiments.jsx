import React, { useEffect, useMemo, useRef, useState } from 'react'
import { api } from '../api/client'
import originalTasks from './tasks.json'
import { fields, setup, validate, sceneFor, experimentRequest, missionTasks } from './model'
import { download, historyList, saveRun, getRun, deleteRun, summarize } from './records'
import { LiveMetrics } from './Devices'
import { createPresentation, playbackTime, presentationIndex, presentationSample } from './playback'
import './series.css'

const tasks = [...originalTasks, ...missionTasks]
const series = [...new Set(tasks.map((t) => t.series))]
const find = (id) => tasks.find((t) => t.id === id)
const fmt = (n) => (n == null ? '—' : Number(n.toFixed(3)).toString())
const summaryMetric = [1, 0, 2, 1, 0, 1, 1, 2, 0, 1, 1, 1, 1, 1, 1, 1, 2, 1, 2, 2]
const label = (task, i) => task.metrics[i][0].replace(/^信道响应$/, '信道响应（均方根幅度）')

export function SeriesMenu({ task, onSelect, onExit, disabled }) {
  const root = useRef(null)
  const [open, setOpen] = useState(false)
  const [expanded, setExpanded] = useState(null)
  useEffect(() => {
    if (!open) return
    const closeOutside = (event) => {
      if (!root.current?.contains(event.target)) setOpen(false)
    }
    const closeOnEscape = (event) => {
      if (event.key === 'Escape') {
        setOpen(false)
        root.current?.querySelector('button')?.focus()
      }
    }
    document.addEventListener('pointerdown', closeOutside)
    document.addEventListener('keydown', closeOnEscape)
    return () => {
      document.removeEventListener('pointerdown', closeOutside)
      document.removeEventListener('keydown', closeOnEscape)
    }
  }, [open])
  return (
    <div className="series-menu" ref={root}>
      <button
        type="button"
        disabled={disabled && !task}
        aria-expanded={open}
        aria-controls="series-task-list"
        title={task?.name || '选择系列任务'}
        onClick={() => {
          if (!open) setExpanded(task?.series ?? null)
          setOpen(!open)
        }}
      >
        {task?.id || '系列任务'} {open ? '▴' : '▾'}
      </button>
      {open && (!disabled || task) && (
        <div id="series-task-list" className="series-menu-popover">
          {series.map((name) => (
            <section key={name}>
              <button
                type="button"
                aria-expanded={expanded === name}
                onClick={() => setExpanded(expanded === name ? null : name)}
              >
                {expanded === name ? '▾' : '▸'} {name}
              </button>
              {expanded === name &&
                tasks
                  .filter((t) => t.series === name)
                  .map((t) => (
                    <button
                      type="button"
                      className="series-task-item"
                      disabled={disabled}
                      aria-current={task?.id === t.id || undefined}
                      key={t.id}
                      onClick={() => {
                        setOpen(false)
                        onSelect(t)
                      }}
                    >
                      {t.id} {t.name}
                    </button>
                  ))}
            </section>
          ))}
          {task && (
            <button
              type="button"
              className="series-menu-exit"
              onClick={() => {
                setOpen(false)
                onExit()
              }}
            >
              返回实时仿真
            </button>
          )}
        </div>
      )}
    </div>
  )
}

function Form({ task, config, selected, start, readOnly }) {
  const [c, set] = useState(config),
    [cols, pick] = useState(selected)
  const error = validate(task.id, c) || (!cols.length ? '请至少选择一个指标' : '')
  return (
    <form
      onSubmit={(e) => {
        e.preventDefault()
        if (!error && !readOnly) start(c, cols)
      }}
    >
      <div className="ec-grid">
        {Object.keys(c).map((k) => {
          const [name, def, min, max, step = 1] = fields[k]
          const change = (e) =>
            set({ ...c, [k]: typeof def === 'number' ? e.target.valueAsNumber : e.target.value })
          return (
            <label key={k}>
              {name}
              {Array.isArray(min) ? (
                <select value={c[k]} onChange={change}>
                  {min.map((x) => (
                    <option key={x}>{x}</option>
                  ))}
                </select>
              ) : typeof def === 'string' ? (
                <input value={c[k]} onChange={change} />
              ) : (
                <input
                  type="number"
                  min={min}
                  max={max}
                  step={step}
                  value={Number.isFinite(c[k]) ? c[k] : ''}
                  onChange={change}
                />
              )}
            </label>
          )
        })}
      </div>
      <h4>导出和对比指标（运行中显示全部）</h4>
      {task.metrics.map((m, i) => (
        <label className="ec-check" key={i} title={m[1]}>
          <input
            type="checkbox"
            checked={cols.includes(i)}
            onChange={(e) => pick(e.target.checked ? [...cols, i].sort() : cols.filter((j) => j !== i))}
          />
          {label(task, i)}
        </label>
      ))}
      {error && <p role="alert">{error}</p>}
      <footer>
        <button
          type="button"
          onClick={() => {
            set(setup(task.id).config)
            pick(task.metrics.map((_, i) => i))
          }}
        >
          恢复默认
        </button>
        <button disabled={!!error || readOnly} className="btn-primary">
          开始实验
        </button>
      </footer>
    </form>
  )
}
function Trend({ data, index, col }) {
  const values = data.frames.slice(Math.max(0, index - 79), index + 1).map((f) => f.values[col])
  const valid = values.filter(Number.isFinite)
  if (!valid.length) return <small>等待有效样本</small>
  const lo = Math.min(...valid),
    span = Math.max(...valid) - lo
  let pen = false
  const path = values
    .map((v, i) => {
      if (v == null) {
        pen = false
        return ''
      }
      const cmd = pen ? 'L' : 'M'
      pen = true
      return (
        cmd + (i * 100) / Math.max(1, values.length - 1) + ' ' + (span ? 19 - (18 * (v - lo)) / span : 10)
      )
    })
    .join(' ')
  return (
    <svg viewBox="0 0 100 20" preserveAspectRatio="none" width="100%" height="20">
      <path
        d={path}
        stroke="currentColor"
        fill="none"
        strokeWidth="1.5"
        vectorEffect="non-scaling-stroke"
      />
    </svg>
  )
}
function Chart({ data, index, col, task }) {
  const x = (i) => (1000 * i) / (data.frames.length - 1 || 1)
  const { path, min, max } = useMemo(() => {
    let min = Infinity, max = -Infinity
    for (const frame of data.frames) {
      const value = frame.values[col]
      if (!Number.isFinite(value)) continue
      min = Math.min(min, value)
      max = Math.max(max, value)
    }
    if (!Number.isFinite(min)) min = max = 0
    const step = Math.max(1, Math.ceil(data.frames.length / 1200))
    let pen = false
    const parts = []
    for (let i = 0; i < data.frames.length; i++) {
      const value = data.frames[i].values[col]
      if (!Number.isFinite(value)) {
        pen = false
        continue
      }
      if (i % step !== 0 && i !== data.frames.length - 1 && pen) continue
      parts.push((pen ? 'L' : 'M') + x(i) + ' ' + (96 - 92 * (value - min) / (max - min || 1)))
      pen = true
    }
    return { path: parts.join(' '), min, max }
  }, [data, col])
  const clip = React.useId()
  return (
    <div className="ec-chart" title={task.metrics[col][1]}>
      <div>
        <span>{fmt(max)}</span>
        <span>{fmt(min)}</span>
      </div>
      <svg viewBox="0 0 1000 100" preserveAspectRatio="none">
        <defs><clipPath id={clip}><rect width={x(index) + 1} height="100" /></clipPath></defs>
        {data.stages.map((s) => (
          <path key={s.start} d={'M' + x(s.start) + ' 0v100'} stroke="#b7c9df" strokeDasharray="5 4" />
        ))}
        <path d={path} clipPath={`url(#${clip})`} fill="none" vectorEffect="non-scaling-stroke" stroke="#136ad1" strokeWidth="2" />
        <path d={'M' + x(index) + ' 0v100'} stroke="#007b66" strokeWidth="3" />
      </svg>
    </div>
  )
}
function Results({ task, data, close }) {
  const rows = summarize(data),
    cols = data.selected
  const preferred = summaryMetric[tasks.indexOf(task)]
  const col = cols.includes(preferred) ? preferred : cols[0]
  const valid = rows.filter((s) => s.values[col] != null).sort((a, b) => a.values[col] - b.values[col])
  const first = valid[0],
    last = valid.at(-1)
  const recovered = rows.filter((s, i) => s.run !== rows[i + 1]?.run && s.values[1] === 100).length
  return (
    <div className="ec-modal">
      <article>
        <header>
          <h3>{task.id} · 结果对比</h3>
          <button onClick={close}>关闭</button>
        </header>
        <p>
          {data.source} · {data.frames.length} 个样本 · {data.config.repeats} 轮
        </p>
        {data.mission_runs ? (
          <p>{data.mission_runs.filter(run => run.status === 'COMPLETED').length} / {data.mission_runs.length} 组达到任务完成条件</p>
        ) : task.id === 'S05-01' ? (
          <b>
            达到阈值 {recovered} / {data.config.repeats} 轮，恢复率{' '}
            {fmt((100 * recovered) / data.config.repeats)}%
          </b>
        ) : (
          first && (
            <b>
              {label(task, col)}
              {first.values[col] === last.values[col]
                ? ' 各组相同，均为 ' + fmt(first.values[col])
                : ' 在「' +
                  first.name +
                  '」最低（' +
                  fmt(first.values[col]) +
                  '），在「' +
                  last.name +
                  '」最高（' +
                  fmt(last.values[col]) +
                  '），相差 ' +
                  fmt(last.values[col] - first.values[col]) +
                  '。'}
            </b>
          )
        )}
        <p>
          {data.mission_runs ? '按组列出任务结束时的累计指标。— 表示该组没有对应观测。'
            : '各条件取样本均值，累计量、标准差、覆盖率、地图误差和恢复情况取该段末值。— 表示暂时没有有效值。'}
        </p>
        <div className="ec-table">
          <table>
            <thead>
              <tr>
                <th>轮次 / 条件</th>
                {data.mission_runs && <th>完成判定</th>}
                {cols.map((i) => (
                  <th key={i}>{label(task, i)}</th>
                ))}
              </tr>
            </thead>
            <tbody>
              {rows.map((r, j) => (
                <tr key={j}>
                  <td>
                    {r.run} / {r.name}
                  </td>
                  {data.mission_runs && <td>{r.reason}</td>}
                  {cols.map((i) => (
                    <td key={i}>{fmt(r.values[i])}</td>
                  ))}
                </tr>
              ))}
            </tbody>
          </table>
        </div>
        <footer>
          导出{' '}
          {['csv', 'xml', 'json'].map((x) => (
            <button key={x} onClick={() => download(task, data, x)}>
              {x === 'xml' ? 'Excel (.xml)' : x.toUpperCase()}
            </button>
          ))}
        </footer>
      </article>
    </div>
  )
}
function template(task, data) {
  const json = {
    id: task.id,
    scene: data.scene,
    columns: task.metrics.map((m) => m[0]),
    time_s: data.frames.map((f) => f.time),
    samples: data.frames.map(() => task.metrics.map(() => null)),
  }
  const url = URL.createObjectURL(new Blob([JSON.stringify(json)], { type: 'application/json' }))
  const link = document.createElement('a')
  link.href = url
  link.download = task.id + '-template.json'
  link.click()
  setTimeout(() => URL.revokeObjectURL(url), 3000)
}
async function make(
  task,
  config = setup(task.id).config,
  selected = task.metrics.map((_, i) => i),
  source = '仿真演示',
) {
  return { ...(await api.runExperiment(experimentRequest(task.id, config))), selected, source }
}
export function useSeriesExperiment(speed, readOnly) {
  const [task, setTask] = useState(null),
    [scene, setScene] = useState(null),
    [data, setData] = useState(null)
  const [custom, edit] = useState(false)
  const [loading, setLoading] = useState(false)
  const [col, metric] = useState(0),
    [index, seek] = useState(0),
    [displayTime, setDisplayTime] = useState(0),
    [playing, play] = useState(false),
    [restart, resetClock] = useState(0)
  const [results, show] = useState(false),
    [history, list] = useState(null),
    [message, msg] = useState(''),
    [replay, setReplay] = useState(false)
  const request = useRef(0)
  const saved = useRef(false)
  const clock = useRef(null)
  const begin = (d, auto = false, readonly = false) => {
    clock.current = { data: d, presentation: createPresentation(d), position: 0, startedAt: null, index: 0, speed }
    saved.current = readonly
    setReplay(readonly)
    play(auto)
    seek(0)
    setDisplayTime(0)
    setData(d)
    metric(d.selected[0])
    show(false)
    msg('')
    edit(false)
    list(null)
  }
  async function choose(t, record, rerun = false) {
    const historyRecord = record && !rerun
    if (readOnly && !historyRecord) return
    const token = ++request.current
    setTask(t)
    setLoading(true)
    if (data?.id !== t.id) {
      setData(null)
      seek(0)
      edit(false)
    }
    play(false)
    list(null)
    msg('')
    show(false)
    try {
      const result = historyRecord
        ? record
        : await make(
            t,
            record?.config,
            record?.selected,
            rerun && !record?.defaults ? '自定义仿真' : '仿真演示',
          )
      if (token !== request.current) return
      const layout = scene?.scene_id === result.scene ? scene : await api.getScene(result.scene)
      if (token !== request.current) return
      setScene(layout)
      begin(result, !record?.preview, !!historyRecord)
    } catch (e) {
      if (token === request.current) {
        msg('加载失败，点击任务重试。' + e.message)
      }
    } finally {
      if (token === request.current) setLoading(false)
    }
  }
  function exit() {
    request.current++
    setTask(null)
    setData(null)
    clock.current = null
    setScene(null)
    setLoading(false)
    play(false)
    edit(false)
    list(null)
    show(false)
    msg('')
  }
  const end = data ? data.frames.length - 1 : 0
  useEffect(() => {
    const current = clock.current
    if (!playing || !data || loading || current?.data !== data) return
    current.speed = speed
    current.startedAt = performance.now()
    const timer = setInterval(() => {
      const time = playbackTime(current, performance.now())
      const i = presentationIndex(current.presentation.times, time)
      current.index = i
      seek(i)
      setDisplayTime(time)
      if (time >= current.presentation.end) {
        clearInterval(timer)
        play(false)
        show(true)
        if (!saved.current) {
          saved.current = true
          saveRun(data).catch(() => msg('浏览器无法保存记录，请直接导出结果。'))
        }
      }
    }, 100)
    return () => {
      clearInterval(timer)
      current.position = playbackTime(current, performance.now())
      current.startedAt = null
    }
  }, [playing, data, speed, restart, loading])
  const jump = (i) => {
    const current = clock.current
    if (current) {
      current.startedAt = null
      current.index = i
      current.position = current.presentation.times[i]
      setDisplayTime(current.position)
    }
    play(false)
    seek(i)
  }
  const f = data?.frames[index],
    s = data?.stages[f?.stage]
  function launch(config, selected) {
    if (!task) return
    const defaults = !config
    const target = defaults ? setup(task.id).scene : sceneFor(task.id, config)
    choose(task, { scene: target, config, selected, defaults }, true)
  }
  async function records() {
    play(false)
    try {
      list(await historyList())
    } catch {
      msg('当前浏览器无法访问本地实验记录。')
    }
  }
  async function importMeasurements(file) {
    if (!file || !data) return
    try {
      if (file.size > 20000000) throw Error('文件应小于 20 MB')
      const rows = JSON.parse(await file.text())
      if (
        rows.time_s &&
        (!Array.isArray(rows.time_s) || data.frames.some((f, i) => f.time !== rows.time_s[i]))
      )
        throw Error('时间轴不一致，请重新下载当前模板')
      if (
        rows.id !== task.id ||
        rows.scene !== data.scene ||
        !Array.isArray(rows.samples) ||
        rows.samples.length !== data.frames.length
      )
        throw Error('任务、场景和样本数必须与当前实验一致')
      const frames = data.frames.map((frame, i) => {
        const sample = rows.samples[i]
        if (
          !Array.isArray(sample) ||
          sample.length !== task.metrics.length ||
          sample.some((v) => v !== null && !Number.isFinite(v))
        )
          throw Error('第 ' + (i + 1) + ' 个样本格式错误')
        return { ...frame, values: sample }
      })
      if (!frames.some((f) => f.values.some(Number.isFinite))) throw Error('未填写任何指标')
      begin({ ...data, frames, source: '实测回放（用户导入，位置与时间按仿真模板）' }, true)
    } catch (e) {
      msg('导入失败。' + e.message)
    }
  }

  function togglePlayback() {
    if (loading || !data) return
    if (index === end) {
      jump(0)
      resetClock((n) => n + 1)
      play(true)
    } else {
      play(!playing)
    }
  }
  function showCustom() {
    play(false)
    edit((v) => !v)
  }
  function refreshParameters() {
    if (data && !loading && !replay && !data.source.includes('实测')) {
      choose(task, { ...data, preview: true, defaults: data.source === '仿真演示' }, true)
    }
  }
  return {
    task,
    readOnly,
    scene,
    data,
    loading,
    custom,
    col,
    metric,
    index,
    displayTime,
    end,
    f,
    s,
    replay,
    playing,
    clock,
    pause: () => play(false),
    togglePlayback,
    jump,
    choose,
    exit,
    launch,
    showCustom,
    refreshParameters,
    records,
    history,
    list,
    results,
    show,
    message,
    msg,
    importMeasurements,
  }
}

export function SeriesTimeline({ lab }) {
  const { task, data, col, index, end, f, s, playing, loading, jump, togglePlayback, show } = lab
  if (!data) return null
  const clock = lab.clock.current
  const sample = clock?.data === data
    ? presentationSample(data, clock.presentation, lab.displayTime, index)
    : null
  const stateText = Number.isInteger(f.state)
    ? `接收天线 · 状态 ${sample?.arrayState ?? f.state} · ${sample?.phase ?? '稳定'}`
    : null
  return (
    <section className="ec series-timeline" aria-label="实验播放进度">
      <header>
        <strong>{label(task, col)}</strong>
        <small>
          第 {s.run} 轮 · {f.stage + 1}/{data.stages.length} · {s.name}
        </small>
        {stateText && <small title="切换与稳定过程已放慢显示，结果仍使用模型毫秒值">{stateText}</small>}
        {sample?.relayHop != null && <small title="分时过程为示意，结果仍使用模型毫秒值">
          {sample.relayHop === 0 ? '第一跳 · 中继车接收' : '第二跳 · 中继车转发'}
        </small>}
      </header>
      <Chart task={task} data={data} index={index} col={col} />
      <div className="ec-progress">
        <small>模型时间 {f.time.toFixed(1)} s</small>
        <input
          type="range"
          aria-label="实验进度"
          min={0}
          max={end}
          value={index}
          disabled={loading}
          onChange={(e) => jump(Number(e.target.value))}
        />
      </div>
      <footer>
        <button disabled={loading || !f.stage} onClick={() => jump(data.stages[f.stage - 1].start)}>
          上一步
        </button>
        <button disabled={loading} className="btn-primary" onClick={togglePlayback}>
          {playing ? '暂停' : index === end ? '重播' : index ? '继续' : '播放'}
        </button>
        <button
          disabled={loading || index === end}
          onClick={() => jump(data.stages[f.stage + 1]?.start ?? end)}
        >
          下一步
        </button>
        <button disabled={loading || index !== end} onClick={() => show(true)}>
          结果对比
        </button>
      </footer>
    </section>
  )
}

export function SeriesPanel({ lab }) {
  const { task, data, loading, readOnly, message, replay, f, s, col, metric, index, custom, launch, showCustom } = lab
  const input = useRef(null)
  return (
    <div className="ec series-panel panel-stack">
      <section className="step-block">
        <header className="series-panel-heading">
          <strong>
            {task.id} {task.name}
          </strong>
          <small>
            {task.series} · {task.tag}
          </small>
        </header>
        {message && <p role="alert">{message}</p>}
        {loading && <p role="status">正在计算实验并加载场景…</p>}
        <div className="series-actions">
          <button className="btn-primary" disabled={loading || readOnly} onClick={() => launch()}>
            一键演示
          </button>
          <button className={custom ? 'active' : ''} disabled={loading} onClick={showCustom}>
            {custom ? '关闭设置' : '自定义实验'}
          </button>
        </div>
        {custom && (
          <Form
            key={task.id}
            task={task}
            config={data?.config ?? setup(task.id).config}
            selected={data?.selected ?? task.metrics.map((_, i) => i)}
            start={launch}
            readOnly={readOnly}
          />
        )}
        {data && (
          <>
            <div className="ec-note">
              <b>
                {replay ? '历史回放 · ' : ''}
                {data.source} · {s.name}
              </b>
              <div>{s.note}</div>
              {f.actors && (
                <>
                  <div><b>机器车</b> {f.actors.a.action}</div>
                  <div><b>机器狗</b> {f.actors.b.action}</div>
                  <div role="status">{f.mission_event}{f.mission_outcome && (
                    <> · {f.mission_outcome === 'COMPLETED' ? '已完成' : '未达到完成条件'}</>
                  )}</div>
                </>
              )}
              {f.state != null && !s.name.includes('状态 ') && <small>天线状态 {f.state}　</small>}
              {f.loss > 0 && <small>遮挡 {fmt(f.loss)} dB　</small>}
              {f.quality != null && <small>信噪比 {fmt(f.quality)} dB　</small>}
              {task.id === 'S05-02' && <small>绿点达标 / 红点偏弱</small>}
            </div>
            <div className="ec-values">
              {task.metrics.map((_, i) => (
                <button
                  type="button"
                  key={i}
                  title={task.metrics[i][1]}
                  aria-pressed={col === i}
                  className={col === i ? 'chosen' : ''}
                  onClick={() => metric(i)}
                >
                  {label(task, i)}
                  <strong>{fmt(f.values[i])}</strong>
                  <Trend data={data} index={index} col={i} />
                </button>
              ))}
            </div>
          </>
        )}
      </section>
      <section className="step-block">
        <details>
          <summary>任务说明与指标含义</summary>
          {task.car ? (
            <>
              <p><b>机器车</b> {task.car}</p>
              <p><b>机器狗</b> {task.dog}</p>
              <p><b>完成条件</b> {task.finish}</p>
            </>
          ) : <><p>{task.content}</p><p>{task.goal}</p></>}
          <p>{task.gear}</p>
          {task.metrics.map(([n, desc], i) => (
            <p key={n}>
              <b>{label(task, i)}</b>　{desc}
            </p>
          ))}
        </details>
        {data && (
          <details>
            <summary>本轮参数与数据来源</summary>
            {data.link && (
              <p>
                链路模型 · {data.link.frequency_ghz} GHz · {data.link.bandwidth_mhz} MHz ·{' '}
                {data.link.tx_power_dbm} dBm
              </p>
            )}
            {Object.entries(data.config).map(([k, v]) => (
              <div key={k}>
                {fields[k]?.[0] || k}　{v}
              </div>
            ))}
            {Object.entries(data.profile?.effective || {})
              .filter(([, values]) => Object.keys(values).length)
              .map(([device, values]) => (
                <p key={device}>
                  <b>{device}</b>　
                  {Object.entries(values)
                    .map(([field, value]) => field + '=' + value)
                    .join(' / ')}
                </p>
              ))}
            {data.notes?.map((n) => (
              <p key={n}>{n}</p>
            ))}
            <p>{task.car ? '任务状态、消息确认和无线指标均来自本次软件仿真。'
              : '仿真数据由 Python 模型计算。外部设备读数另行显示。'}</p>
          </details>
        )}
        {!task.car && <LiveMetrics key={task.id} task={task} Trend={Trend} />}
        {data && !task.car && (
          <details>
            <summary>导入实测指标</summary>
            <p>回放沿用仿真位置和时间。模板包含 {lab.end + 1} 行样本，缺失指标用 null。</p>
            <button onClick={() => template(task, data)}>下载模板</button>{' '}
            <button
              onClick={() => {
                lab.pause()
                input.current.click()
              }}
            >
              选择 JSON
            </button>
            <input
              type="file"
              hidden
              accept=".json"
              ref={input}
              onChange={(e) => {
                lab.importMeasurements(e.target.files[0])
                e.target.value = ''
              }}
            />
          </details>
        )}
      </section>
    </div>
  )
}

export function SeriesDialogs({ lab }) {
  const { results, data, task, show, history, list, choose, records, readOnly } = lab
  if (!results && !history) return null
  return (
    <div className="ec">
      {results && data && <Results data={data} task={task} close={() => show(false)} />}
      {history && (
        <div className="ec-modal">
          <article>
            <header>
              <h3>本机实验记录</h3>
              <button onClick={() => list(null)}>关闭</button>
            </header>
            {!history.length && <p>完整播放后自动保存到此浏览器。</p>}
            {history.map((r) => (
              <div className="ec-record" key={r.date}>
                <div>
                  {r.id} {find(r.id)?.name}
                  <br />
                  <small>
                    {new Date(r.date).toLocaleString()} · {r.source}
                  </small>
                </div>
                {['回放', '重新仿真'].map((n, j) => (
                  <button
                    key={n}
                    disabled={j === 1 && readOnly}
                    onClick={async () => {
                      const row = await getRun(r.date)
                      if (row && find(r.id)) choose(find(r.id), row.data, j === 1)
                    }}
                  >
                    {n}
                  </button>
                ))}
                <button
                  onClick={async () => {
                    if (confirm('删除这一条实验记录？')) {
                      await deleteRun(r.date)
                      records()
                    }
                  }}
                >
                  删除
                </button>
              </div>
            ))}
          </article>
        </div>
      )}
    </div>
  )
}
