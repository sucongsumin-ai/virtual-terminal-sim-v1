import React, { useState, useEffect, useRef } from 'react'
import { api } from '../api/client'
import './devices.css'

export const openDevice = (id) => window.dispatchEvent(new CustomEvent('vts-device', { detail: id }))
const asText = (v) => (Array.isArray(v) ? v.join(', ') : String(v ?? ''))
export function DeviceDialog({ readOnly, onOpen, onSave }) {
  const [id, select] = useState(null),
    [info, setInfo] = useState(null)
  const [values, set] = useState({}),
    [error, fail] = useState(''),
    [busy, lock] = useState(false)
  const fileInput = useRef(null)
  const revision = useRef(),
    opening = useRef(onOpen)
  opening.current = onOpen
  useEffect(() => {
    function open(e) {
      opening.current?.()
      select(e.detail)
      setInfo(null)
      fail('')
    }
    window.addEventListener('vts-device', open)
    return () => window.removeEventListener('vts-device', open)
  }, [])
  useEffect(() => {
    if (!id) return
    let done = false,
      first = true,
      timer
    const reload = async () => {
      try {
        const r = await api.devices()
        if (done) return
        if (first) {
          revision.current = r.revision
          set(r.manual[id])
          first = false
        }
        setInfo(r)
      } catch (e) {
        if (!done) fail(e.message)
      }
      if (!done) timer = setTimeout(reload, 2000)
    }
    reload()
    return () => {
      done = true
      clearTimeout(timer)
    }
  }, [id])
  if (!id) return null
  const spec = info?.schema[id],
    device = info?.devices[id]
  const manual = Object.keys(values).some((k) => values[k] !== '' && values[k] != null)
  function exportFields() {
    const entries = Object.entries(spec[1]).map(([key, [title]]) => {
      const value = values[key]
      const v = value == null || value === '' ? (device?.fresh ? device.values[key] : undefined) : value
      return [key, v ?? null]
    })
    const object = {
      device: id,
      values: Object.fromEntries(entries),
      fields: Object.fromEntries(Object.entries(spec[1]).map(([k, s]) => [k, s[0]])),
    }
    const url = URL.createObjectURL(
      new Blob([JSON.stringify(object, null, 2)], { type: 'application/json' }),
    )
    const link = document.createElement('a')
    link.href = url
    link.download = id + '-profile.json'
    link.click()
    setTimeout(() => URL.revokeObjectURL(url), 2000)
  }
  async function loadFields(file) {
    if (!file) return
    lock(true)
    try {
      if (file.size > 65536) throw Error('参数文件应小于 64 KB')
      const profile = JSON.parse(await file.text())
      if (profile.device && profile.device !== id) throw Error('设备与文件不一致，请先选择对应设备')
      const raw = profile.values ?? profile
      if (!raw || typeof raw !== 'object' || Array.isArray(raw)) throw Error('请使用设备参数 JSON 文件')
      const next = {}
      for (const [key, value] of Object.entries(raw)) {
        if (!Object.hasOwn(spec[1], key)) throw Error('未知参数 ' + key)
        if (value == null || value === '') continue
        const [, def, lo, hi] = spec[1][key]
        if (['timings', 'responses'].includes(key))
          next[key] = typeof value === 'string' ? value : JSON.stringify(value)
        else if (def === '') next[key] = asText(value)
        else {
          const n = Number(value)
          if (!Number.isFinite(n) || n < lo || n > hi) throw Error(spec[1][key][0] + ' 超出范围')
          next[key] = n
        }
      }
      if (!Object.keys(next).length) throw Error('文件中没有可导入的参数')
      set({ ...values, ...next })
      fail('已导入 ' + Object.keys(next).length + ' 项，核对后请保存。空白项保留原值。')
    } catch (e) {
      fail(e.message)
    } finally {
      lock(false)
    }
  }
  async function save(e) {
    e.preventDefault()
    if (readOnly) return
    lock(true)
    try {
      await api.saveDevice(id, values, revision.current)
      select(null)
      onSave?.()
    } catch (e) {
      fail(e.message)
    } finally {
      lock(false)
    }
  }
  async function probe() {
    if (readOnly) return
    fail('')
    lock(true)
    try {
      const reading = await api.probe(id, values.serial || '', Number(values.channel || 0))
      set({ ...values, ...reading })
      fail('已读回 UHD 当前设置，请核对后保存。')
    } catch (e) {
      fail(e.message)
    } finally {
      lock(false)
    }
  }
  return (
    <div className="dp-mask">
      <div className="dp-body" role="dialog" aria-label="设备参数">
        <div className="dp-head">
          <strong>设备参数 · {spec?.[0] || '读取中'}</strong>
          <button disabled={busy} onClick={() => select(null)}>
            关闭
          </button>
        </div>
        {info && (
          <div className="dp-tabs">
            {Object.entries(info.schema).map(([key, [name]]) => (
              <button
                type="button"
                key={key}
                className={id === key ? 'active' : ''}
                disabled={busy}
                onClick={() => {
                  if (key === id) return
                  if (
                    JSON.stringify(values) !== JSON.stringify(info.manual[id]) &&
                    !confirm('放弃当前设备尚未保存的修改？')
                  )
                    return
                  select(key)
                  setInfo(null)
                  fail('')
                }}
              >
                {info.devices[key]?.fresh ? '🟢 ' : ''}
                {name}
              </button>
            ))}
          </div>
        )}
        {info?.warning && <div role="alert">{info.warning}</div>}
        {error && <div role="alert">{error}</div>}
        {spec && (
          <form onSubmit={save}>
            <div className="dp-status">
              {id === 'env'
                ? '等效损耗模型'
                : device?.error ||
                  (!device
                    ? '未收到设备数据'
                    : (device.fresh ? '在线 · ' : '数据已过期 · ') +
                      device.source +
                      ' · ' +
                      new Date(device.time * 1000).toLocaleTimeString())}
              <div>
                手填值优先，其次用在线设备值。留空时采用任务设置或简化模型。标为“记录”的字段只用于存档。
              </div>
              {id.startsWith('ant_') && (
                <div>方向图按 10° 间隔输入相对损耗。选态与切换任务采用接收端天线的标定值。</div>
              )}
              {id === 'ant_rx' && (
                <div>
                  耗时示例 [[30,15],[35,18]]，每组为切换、稳定毫秒。信道示例
                  [[[1,0],[0,1]],[[1,0],[0,-1]]]，每个状态按频点填实部、虚部。
                </div>
              )}
              {id === 'relay' && <div>中继读取接收侧参数，转发功率需另行标定。</div>}
              {['tx', 'rx', 'relay'].includes(id) && (
                <div>仅在 B210 空闲时读取，多个设备请先填序列号。射频增益与输出功率需分别填写。</div>
              )}
            </div>
            <div className="dp-fields">
              {Object.entries(spec[1]).map(([key, [label, def, min, max]]) => {
                const v = values[key],
                  auto = device?.fresh ? device.values[key] : null
                const fallback =
                  def == null ? '任务 / 模型' : def === '' ? (min != null ? '简化模型' : '未填写') : def
                return (
                  <label
                    key={key}
                    className={['pattern', 'gains', 'timings', 'responses'].includes(key) ? 'wide' : ''}
                  >
                    {label}
                    <input
                      type={min != null && def !== '' ? 'number' : 'text'}
                      step="any"
                      min={min}
                      max={max}
                      maxLength={16000}
                      placeholder={asText(auto ?? fallback)}
                      value={asText(v)}
                      onChange={(e) => set({ ...values, [key]: e.target.value })}
                    />
                    <small>
                      {v != null && v !== ''
                        ? asText(info.manual[id]?.[key]) === asText(v)
                          ? '已保存'
                          : '待保存'
                        : auto != null
                          ? '设备读取'
                          : '默认'}{' '}
                      {min != null && ' · ' + min + ' 至 ' + max}
                      {auto != null && v != null && v !== '' && <span>　设备当前值 {asText(auto)}</span>}
                    </small>
                  </label>
                )
              })}
            </div>
            <div className="dp-actions">
              <button type="button" disabled={busy} onClick={exportFields}>
                导出参数模板
              </button>
              <button type="button" disabled={busy} onClick={() => fileInput.current.click()}>
                导入参数
              </button>
              <input
                ref={fileInput}
                hidden
                type="file"
                accept=".json"
                onChange={(e) => {
                  loadFields(e.target.files[0])
                  e.target.value = ''
                }}
              />
              {['tx', 'rx', 'relay'].includes(id) && (
                <button type="button" disabled={busy || readOnly} onClick={probe}>
                  读取 B210
                </button>
              )}
              {device?.values && (
                <button type="button" disabled={busy} onClick={() => set({ ...values, ...device.values })}>
                  复制{device.fresh ? '当前' : '上次'}读数
                </button>
              )}
              <button
                type="button"
                disabled={!manual || busy}
                onClick={() => {
                  set({})
                  fail('已清空手填值，保存后生效。')
                }}
              >
                清空手填
              </button>
              <button className="btn-primary" disabled={busy || readOnly}>
                {busy ? '处理中…' : '保存该设备'}
              </button>
            </div>
            <div className="dp-foot">
              参数保存在服务器，对同一平台的用户生效。保存会重置当前仿真演示，不会向硬件发送控制指令。
            </div>
          </form>
        )}
      </div>
    </div>
  )
}

export function LiveMetrics({ task, Trend }) {
  const [frames, series] = useState([])
  const [open, toggle] = useState(false),
    [row, set] = useState(null)
  useEffect(() => {
    if (!open) return
    let done = false,
      timer
    async function poll() {
      let value
      try {
        value = await api.latest(task.id)
      } catch {
        value = { status: 'offline' }
      }
      if (!done) {
        set(value)
        series((prev) => {
          if (value.status !== 'online') return []
          if (prev.at(-1)?.time === value.time) return prev
          if (prev.at(-1)?.source !== value.source) return [value]
          return [...prev.slice(-79), value]
        })
        timer = setTimeout(poll, 250)
      }
    }
    poll()
    return () => {
      done = true
      clearTimeout(timer)
    }
  }, [open, task.id])
  const labels = {
    waiting: '等待采集端上报',
    stale: '数据过期，已停止显示',
    invalid: '数据格式错误',
    offline: '后端连接断开',
  }
  return (
    <details
      className="dp-live"
      onToggle={(e) => {
        toggle(e.currentTarget.open)
        set(null)
      }}
    >
      <summary>外部实时指标 · {task.id}</summary>
      {row?.status === 'online' ? (
        <>
          <div>
            {row.source} · {new Date(row.time * 1000).toLocaleTimeString()}
          </div>
          {task.metrics.map(([name], i) => (
            <div key={name}>
              {name}　<b>{row.values[i] ?? '—'}</b>
              <Trend data={{ frames }} index={frames.length - 1} col={i} />
            </div>
          ))}
        </>
      ) : (
        <p>{labels[row?.status] || '正在连接采集端…'}</p>
      )}
      <small>独立显示采集端最新值，3 秒无更新则隐藏。仿真曲线和导出数据不混入此处读数。</small>
    </details>
  )
}
