import React, { useEffect, useMemo, useRef, useState } from 'react'
import { api } from '../api/client'
import tasks from './tasks.json'
import { fields, setup, validate, sceneFor } from './model'
import { download, historyList, saveRun, getRun, deleteRun, summarize } from './records'
import { DeviceDialog, openDevice, LiveMetrics } from './Devices'
import Stage from './Stage'
import './center.css'

const series = [...new Set(tasks.map((t) => t.series))]
const tags = [...new Set(tasks.map((t) => t.tag))]
const find = (id) => tasks.find((t) => t.id === id)
const fmt = (n) => (n == null ? '—' : Number(n.toFixed(3)).toString())
const summaryMetric = [1, 0, 2, 1, 0, 1, 1, 2, 0, 1, 1, 1, 1, 1, 1, 1, 2, 1, 2, 2]
const label = (task, i) => task.metrics[i][0].replace(/^信道响应$/, '信道响应（均方根幅度）')

function Tree({ task, choose }) {
  const [tag, setTag] = useState('')
  const [open, setOpen] = useState([task.series])
  useEffect(() => {
    setOpen((a) => [...new Set([...a, task.series])])
    setTag((t) => (t && t !== task.tag ? '' : t))
  }, [task])
  return (
    <aside className="ec-tree">
      <h3>
        任务目录 <small>5 系列 · 20 项</small>
      </h3>
      <select
        aria-label="参与设备"
        value={tag}
        onChange={(e) => {
          setTag(e.target.value)
          setOpen(series)
        }}
      >
        <option value="">全部设备组合</option>
        {tags.map((t) => (
          <option key={t}>{t}</option>
        ))}
      </select>
      {series.map((s, j) => {
        const group = tasks.filter((t) => t.series === s && (!tag || tag === t.tag))
        const expanded = open.includes(s)
        return (
          group.length > 0 && (
            <section key={s}>
              <button
                className="ec-group"
                aria-expanded={expanded}
                onClick={() => setOpen(expanded ? open.filter((x) => x !== s) : [...open, s])}
              >
                {expanded ? '▾' : '▸'} S0{j + 1} {s}
              </button>
              {expanded &&
                group.map((t) => (
                  <button
                    className={'ec-item ' + (t === task ? 'chosen' : '')}
                    key={t.id}
                    onClick={() => choose(t)}
                  >
                    <small>
                      {t.id}　<em>{t.tag}</em>
                    </small>
                    {t.name}
                  </button>
                ))}
            </section>
          )
        )
      })}
    </aside>
  )
}
function Form({ task, config, selected, start }) {
  const [c, set] = useState(config),
    [cols, pick] = useState(selected)
  const error = validate(task.id, c) || (!cols.length ? '请至少选择一个指标' : '')
  return (
    <form
      onSubmit={(e) => {
        e.preventDefault()
        if (!error) start(c, cols)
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
        <button disabled={!!error} className="btn-primary">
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
  const { points, min, max } = useMemo(() => {
    const v = data.frames
      .slice(0, index + 1)
      .map((f) => f.values[col])
      .filter(Number.isFinite)
    const min = v.length ? Math.min(...v) : 0,
      max = v.length ? Math.max(...v) : 0
    const step = Math.max(1, Math.floor(data.frames.length / 1200))
    const points = data.frames
      .slice(0, index + 1)
      .flatMap((f, i) =>
        i % step === 0 || i === index
          ? [{ i, y: f.values[col] == null ? null : 96 - (92 * (f.values[col] - min)) / (max - min || 1) }]
          : [],
      )
    return { points, min, max }
  }, [data, col, index])
  const x = (i) => (1000 * i) / (data.frames.length - 1 || 1)
  let pen = false
  const d = points
    .filter((p) => p.i <= index)
    .map((p) => {
      if (p.y == null) {
        pen = false
        return ''
      }
      const cmd = pen ? 'L' : 'M'
      pen = true
      return cmd + x(p.i) + ' ' + p.y
    })
    .join(' ')
  return (
    <div className="ec-chart" title={task.metrics[col][1]}>
      <div>
        <span>{fmt(max)}</span>
        <span>{fmt(min)}</span>
      </div>
      <svg viewBox="0 0 1000 100" preserveAspectRatio="none">
        {data.stages.map((s) => (
          <path key={s.start} d={'M' + x(s.start) + ' 0v100'} stroke="#b7c9df" strokeDasharray="5 4" />
        ))}
        <path d={d} fill="none" vectorEffect="non-scaling-stroke" stroke="#136ad1" strokeWidth="2" />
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
        {task.id === 'S05-01' ? (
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
          各条件取样本均值，累计量、标准差、覆盖率、地图误差和恢复情况取该段末值。— 表示暂时没有有效值。
        </p>
        <div className="ec-table">
          <table>
            <thead>
              <tr>
                <th>轮次 / 条件</th>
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
  return { ...(await api.labRun(task.id, config)), selected, source }
}
export default function Center({ exit }) {
  const [task, setTask] = useState(tasks[0]),
    [scene, setScene] = useState(null),
    [data, setData] = useState(null)
  const [left, L] = useState(true),
    [right, R] = useState(true),
    [custom, edit] = useState(false)
  const [col, metric] = useState(0),
    [index, seek] = useState(0),
    [playing, play] = useState(false),
    [speed, rate] = useState(1),
    [restart, resetClock] = useState(0)
  const [results, show] = useState(false),
    [history, list] = useState(null),
    [message, msg] = useState(''),
    [replay, setReplay] = useState(false)
  const root = useRef(),
    request = useRef(0),
    saved = useRef(false),
    input = useRef()
  const begin = (d, auto = false, readonly = false) => {
    saved.current = readonly
    setReplay(readonly)
    play(auto)
    seek(0)
    setData(d)
    metric(d.selected[0])
    show(false)
    msg('')
    edit(false)
    list(null)
  }
  async function choose(t, record, rerun = false) {
    const token = ++request.current
    setTask(t)
    setScene(null)
    setData(null)
    play(false)
    list(null)
    msg('')
    show(false)
    try {
      const historyRecord = record && !rerun
      const result = historyRecord
        ? record
        : await make(
            t,
            record?.config,
            record?.selected,
            rerun && !record?.defaults ? '自定义仿真' : '仿真演示',
          )
      if (token !== request.current) return
      const layout = await api.getScene(result.scene)
      if (token !== request.current) return
      setScene(layout)
      begin(result, !!record && !record.preview, !!historyRecord)
    } catch (e) {
      if (token === request.current) {
        msg('加载失败，点击任务重试。' + e.message)
        if (data && data.id === t.id && scene) {
          setData(data)
          setScene(scene)
        }
      }
    }
  }
  useEffect(() => {
    choose(tasks[0])
    return () => {
      request.current++
    }
  }, [])
  const end = data ? data.frames.length - 1 : 0
  const duration = data ? Math.min(180, Math.max(60, data.frames.at(-1).time)) : 60
  useEffect(() => {
    if (!playing || !data) return
    const t = performance.now(),
      start = index
    const timer = setInterval(() => {
      const i = Math.min(
        end,
        start + Math.floor(((performance.now() - t) * speed * end) / (duration * 1000)),
      )
      seek(i)
      if (i === end) {
        clearInterval(timer)
        play(false)
        show(true)
        if (!saved.current) {
          saved.current = true
          saveRun(data).catch(() => msg('浏览器无法保存记录，请直接导出结果。'))
        }
      }
    }, 50)
    return () => clearInterval(timer)
  }, [playing, data, speed, restart])
  const jump = (i) => {
    play(false)
    seek(i)
  }
  const f = data?.frames[index],
    s = data?.stages[f?.stage]
  function launch(config, selected) {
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
        return {
          stage: frame.stage,
          a: frame.a,
          b: frame.b,
          r: frame.r,
          time: frame.time,
          values: sample,
          mark: frame.mark,
        }
      })
      if (!frames.some((f) => f.values.some(Number.isFinite))) throw Error('未填写任何指标')
      begin({ ...data, frames, source: '实测回放（用户导入，位置与时间按仿真模板）' }, true)
    } catch (e) {
      msg('导入失败。' + e.message)
    }
  }
  return (
    <div className="ec" ref={root}>
      <DeviceDialog
        onOpen={() => play(false)}
        onSave={() => {
          if (data && !replay && !data.source.includes('实测'))
            choose(task, { ...data, preview: true, defaults: data.source === '仿真演示' }, true)
        }}
      />
      <header>
        <button onClick={exit}>← 自由仿真</button>
        <strong>通信实验中心</strong>
        <button className={left ? 'active' : ''} onClick={() => L(!left)}>
          目录
        </button>
        <button className={right ? 'active' : ''} onClick={() => R(!right)}>
          实验设置
        </button>
        <button onClick={() => openDevice('tx')}>设备参数</button>
        <button onClick={records}>实验记录</button>
        <button
          onClick={() =>
            document.fullscreenElement
              ? document.exitFullscreen()
              : root.current.requestFullscreen?.().catch(() => msg('当前浏览器不支持全屏'))
          }
        >
          全屏 / 退出
        </button>
      </header>
      {message && (
        <div role="alert">
          {message} <button onClick={() => msg('')}>关闭</button>
        </div>
      )}
      <main>
        {left && <Tree task={task} choose={(t) => choose(t)} />}
        {!data ? (
          <section className="ec-main">{message || '正在读取场景…'}</section>
        ) : (
          <>
            <section className="ec-main">
              <header>
                <div>
                  <small>
                    {task.id}　/　{scene.name}
                  </small>
                  <h3>{task.name}</h3>
                </div>
                <em>
                  {replay ? '历史 · ' : ''}
                  {data.source}
                </em>
              </header>
              <Stage scene={scene} data={data} index={index} />
              <div className="ec-note">
                <b>
                  {s.run} 轮 · {f.stage + 1}/{data.stages.length}　{s.name}
                </b>
                {'　'}
                {s.note}
                {f.state && !s.name.includes('状态 ') && '　状态 ' + f.state}
                {f.loss > 0 && '　遮挡 ' + fmt(f.loss) + ' dB'}
                {f.quality != null && '　信噪比 ' + fmt(f.quality) + ' dB'}
                {task.id === 'S05-02' && '　绿点达标 / 红点偏弱'}
              </div>
              <div className="ec-values">
                {task.metrics.map((_, i) => (
                  <button
                    key={i}
                    title={task.metrics[i][1]}
                    className={i === col ? 'chosen' : ''}
                    onClick={() => metric(i)}
                  >
                    {label(task, i)}
                    <strong>{fmt(f.values[i])}</strong>
                    <Trend data={data} index={index} col={i} />
                  </button>
                ))}
              </div>
              <Chart task={task} data={data} index={index} col={col} />
              <div className="ec-progress">
                <small>模型时间 {f.time.toFixed(1)} s</small>
                <input
                  type="range"
                  aria-label="实验进度"
                  min="0"
                  max={end}
                  value={index}
                  onChange={(e) => jump(+e.target.value)}
                />
                <small>
                  {index + 1} / {end + 1}
                </small>
              </div>
              <footer>
                <button disabled={!f.stage} onClick={() => jump(data.stages[f.stage - 1].start)}>
                  上一步
                </button>
                <button
                  className="btn-primary"
                  onClick={() => {
                    if (index === end) seek(0)
                    play(!playing)
                  }}
                >
                  {playing ? '暂停' : index === end ? '重播' : index ? '继续' : '播放'}
                </button>
                <button
                  disabled={index === end}
                  onClick={() => jump(data.stages[f.stage + 1]?.start ?? end)}
                >
                  下一步
                </button>
                <button
                  onClick={() => {
                    seek(0)
                    resetClock((v) => v + 1)
                    play(true)
                  }}
                >
                  从头开始
                </button>
                <button onClick={() => jump(0)}>停止</button>
                <select aria-label="播放速度" value={speed} onChange={(e) => rate(+e.target.value)}>
                  {[0.5, 1, 2, 5, 10].map((v) => (
                    <option value={v} key={v}>
                      {v}×
                    </option>
                  ))}
                </select>
                <button disabled={index !== end} onClick={() => show(true)}>
                  结果对比
                </button>
              </footer>
            </section>
            {right && (
              <aside className="ec-info">
                <header>
                  <button className="btn-primary" onClick={() => launch()}>
                    一键演示
                  </button>
                  <button
                    className={custom ? 'active' : ''}
                    onClick={() => {
                      play(false)
                      edit(!custom)
                    }}
                  >
                    {custom ? '任务说明' : '自定义实验'}
                  </button>
                </header>
                <div className="device-quick">
                  {[
                    ['ugv_01', '机器车'],
                    ['dog_01', '机器狗'],
                    ['rx', 'B210'],
                    ['ant_rx', '流态天线'],
                    ['env', '环境'],
                  ].map(([id, name]) => (
                    <button key={id} onClick={() => openDevice(id)}>
                      {name}
                    </button>
                  ))}
                </div>
                {data.link && !data.source.includes('实测') && (
                  <div className="profile-note">
                    Python 链路模型 · {data.link.frequency_ghz} GHz · {data.link.bandwidth_mhz} MHz ·{' '}
                    {data.link.tx_power_dbm} dBm
                    {data.notes?.map((n) => (
                      <div key={n}>{n}</div>
                    ))}
                    {Object.values(data.profile?.effective || {}).some(
                      (x) => Object.keys(x).length > 0,
                    ) && (
                      <details>
                        <summary>本轮设备参数快照</summary>
                        {Object.entries(data.profile.effective).map(
                          ([k, v]) =>
                            Object.keys(v).length > 0 && (
                              <div key={k}>
                                {k} ·{' '}
                                {Object.entries(v)
                                  .map(([name, x]) => name + '=' + x)
                                  .join(' / ')}
                              </div>
                            ),
                        )}
                      </details>
                    )}
                  </div>
                )}
                <LiveMetrics key={task.id} task={task} Trend={Trend} />
                {custom ? (
                  <Form task={task} config={data.config} selected={data.selected} start={launch} />
                ) : (
                  <>
                    <h4>任务内容</h4>
                    {task.content}
                    <h4>实验目标</h4>
                    {task.goal}
                    <h4>设备 · {task.tag}</h4>流态天线、{task.id === 'S04-03' ? '' : 'B210 两台、'}
                    {task.gear}
                    <h4>观察指标</h4>
                    {task.metrics.map(([n, d], i) => (
                      <p key={n}>
                        <b>{label(task, i)}</b>
                        <br />
                        {d}
                      </p>
                    ))}
                    <details>
                      <summary>当前实验参数</summary>
                      {Object.entries(data.config).map(([k, v]) => (
                        <div key={k}>
                          {fields[k][0]}　{v}
                        </div>
                      ))}
                    </details>
                  </>
                )}
                <details>
                  <summary>数据来源与限制</summary>
                  仿真使用场景几何、自由空间损耗、假设的遮挡损耗与方向图。天线状态、时延扩展、误包率和切换时间等均为教学估算。播放时长压缩或拉伸到
                  1–3 分钟。后端独立计算本轮轨迹，浏览器按时间播放。外部设备指标独立显示，不替代仿真结果。
                </details>
                <details>
                  <summary>导入实测指标</summary>
                  <p>
                    仅回放指标，位置和时间沿用当前仿真。JSON 填写
                    id、scene、samples。每行按任务指标顺序填写全部数值，共 {end + 1} 行。缺失用 null。
                  </p>
                  <button onClick={() => template(task, data)}>下载模板</button>{' '}
                  <button
                    onClick={() => {
                      play(false)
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
                      importMeasurements(e.target.files[0])
                      e.target.value = ''
                    }}
                  />
                </details>
              </aside>
            )}
          </>
        )}
      </main>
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
                  {r.id} {find(r.id).name}
                  <br />
                  <small>
                    {new Date(r.date).toLocaleString()} · {r.source}
                  </small>
                </div>
                {['回放', '重新仿真'].map((n, j) => (
                  <button
                    key={n}
                    onClick={async () => {
                      const row = await getRun(r.date)
                      if (row) choose(find(r.id), row.data, j === 1)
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
