import { fields } from './model.js'
import contract from '../../../backend/engine/lab_contract.json' with { type: 'json' }
const lastMetrics = contract.last_metrics
export function summarize(data) {
  if (data.mission_runs) return data.mission_runs.map((r) => ({ ...r, name: r.condition, values: r.metrics }))
  const { frames, stages, id } = data
  return stages.map((s, j) => {
    const rows = frames.slice(s.start, stages[j + 1]?.start)
    const values = rows[0].values.map((_, i) => {
      if (lastMetrics[id]?.includes(i)) return rows.at(-1).values[i]
      const a = rows.map((f) => f.values[i]).filter(Number.isFinite)
      return a.length ? a.reduce((x, y) => x + y, 0) / a.length : null
    })
    return { ...s, values }
  })
}
function database(mode, action) {
  return new Promise((resolve, reject) => {
    const req = indexedDB.open('vts-experiments', 1)
    req.onupgradeneeded = () => req.result.createObjectStore('history', { keyPath: 'date' })
    req.onerror = () => reject(req.error)
    req.onsuccess = () => {
      const db = req.result,
        tx = db.transaction('history', mode)
      const result = action(tx.objectStore('history'))
      tx.oncomplete = () => {
        db.close()
        resolve(result.result)
      }
      tx.onabort = () => {
        db.close()
        reject(tx.error)
      }
    }
  })
}
export async function historyList() {
  const rows = []
  await database('readonly', (s) => {
    const cursor = s.openCursor(null, 'prev')
    cursor.onsuccess = () => {
      if (!cursor.result) return
      const { date, data } = cursor.result.value
      rows.push({ date, id: data.id, source: data.source })
      cursor.result.continue()
    }
    return cursor
  })
  return rows
}
export const getRun = (date) => database('readonly', (s) => s.get(date))
export const deleteRun = (date) => database('readwrite', (s) => s.delete(date))
export const saveRun = (data) => database('readwrite', (s) => s.put({ date: Date.now(), data }))

const safe = (s) =>
  String(s ?? '')
    .replaceAll('&', '&amp;')
    .replaceAll('<', '&lt;')
    .replaceAll('>', '&gt;')
function worksheet(name, rows) {
  const cells = (row) =>
    '<Row>' +
    row
      .map(
        (x) =>
          '<Cell><Data ss:Type="' +
          (typeof x === 'number' ? 'Number' : 'String') +
          '">' +
          safe(x) +
          '</Data></Cell>',
      )
      .join('') +
    '</Row>'
  return '<Worksheet ss:Name="' + name + '"><Table>' + rows.map(cells).join('') + '</Table></Worksheet>'
}
export function download(task, data, type) {
  const names = data.selected.map((i) => task.metrics[i][0])
  const values = (f) => data.selected.map((i) => f.values[i])
  const rows = [
    [
      '任务',
      '来源',
      '轮次',
      '条件',
      '时间 s',
      '发射 X',
      'Y',
      'Z',
      '高度 m',
      '接收 X',
      'Y',
      'Z',
      '高度 m',
      '状态',
      ...(data.mission_runs ? ['车端动作', '狗端动作', '任务事件', '完成判定'] : []),
      ...names,
    ],
    ...data.frames.map((f) => {
      const s = data.stages[f.stage]
      return [
        task.id,
        data.source,
        s.run,
        s.name,
        f.time,
        ...f.a.slice(0, 4),
        ...f.b.slice(0, 4),
        f.state,
        ...(data.mission_runs ? [f.actors?.a.action, f.actors?.b.action, f.mission_event, f.mission_outcome] : []),
        ...values(f),
      ]
    }),
  ]
  const summary = [['轮次', '条件', ...names], ...summarize(data).map((s) => [s.run, s.name, ...values(s)])]
  const params = [
    ['任务', task.name],
    ['场景', data.scene],
    ['来源', data.source],
    ...Object.entries(data.link || {}).map(([k, v]) => ['模型生效值 ' + k, v]),
    ...Object.entries(data.profile?.effective || {}).flatMap(([device, vs]) =>
      Object.entries(vs).map(([k, v]) => [device + ' / ' + k, Array.isArray(v) ? v.join(',') : v]),
    ),
    ...Object.entries(data.config).map(([k, v]) => [fields[k][0], v]),
  ]
  let content
  if (type === 'json') content = JSON.stringify({ ...data, metrics: task.metrics, summary })
  if (type === 'csv')
    content = rows
      .map((row) => row.map((x) => '"' + String(x ?? '').replaceAll('"', '""') + '"').join(','))
      .join('\r\n')
  if (type === 'xml')
    content =
      '<?xml version="1.0"?><?mso-application progid="Excel.Sheet"?><Workbook xmlns="urn:schemas-microsoft-com:office:spreadsheet" xmlns:ss="urn:schemas-microsoft-com:office:spreadsheet">' +
      worksheet('条件', params) +
      worksheet('对比', summary) +
      worksheet('样本', rows) +
      '</Workbook>'
  const url = URL.createObjectURL(new Blob(['\ufeff', content], { type: 'application/octet-stream' }))
  const a = document.createElement('a')
  a.href = url
  a.download = task.id + '-' + Date.now() + '.' + type
  a.click()
  setTimeout(() => URL.revokeObjectURL(url), 3000)
}
