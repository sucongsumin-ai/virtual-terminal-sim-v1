// Browser support is limited to form validation. The Python server owns task physics.
import schema from '../../../backend/engine/lab_schema.json' with { type: 'json' }
import contract from '../../../backend/engine/lab_contract.json' with { type: 'json' }
import missions from '../../../backend/engine/mission_catalog.json' with { type: 'json' }
export const fields = { ...schema.fields, ...missions.fields }
export const missionTasks = Object.entries(missions.tasks).map(([id, task]) => ({
  id, ...task, tag: '车狗协同', content: task.car + task.dog, goal: task.finish,
  gear: '机器车、机器狗、B210、板状天线',
}))
export function setup(id) {
  const { scene, config } = schema.tasks[id] ?? missions.tasks[id]
  return { scene, config: { ...config } }
}
export const sceneFor = (id, c) =>
  [c.site, c.heightSite].includes('室外试验场') ? 'open_range' : setup(id).scene
const list = (s) => s.split(/[,，]/).map(Number)
export function experimentRequest(id, config) {
  const settings = {};
  for (const [name, key] of Object.entries({
    ...contract.settings, message_wait_s: 'messageWait', delivery_deadline_s: 'deliveryLimit',
  })) {
    if (!Object.hasOwn(config, key)) continue;
    const value = config[key];
    const choices = contract.choices[name];
    settings[name] = choices
      ? Object.keys(choices).find((option) => choices[option] === value)
      : key === 'base' ? String(value)
      : key === 'heights' || key === 'distances' ? list(value)
      : value;
  }
  return {
    operation: 'experiment.run',
    parameters: {
      task_code: id,
      execution_mode: 'software',
      scene: { scene_id: sceneFor(id, config) },
      capture: { rate_hz: config.rate },
      repeats: config.repeats,
      settings,
    },
  };
}
export function validate(id, c) {
  for (const k of Object.keys(setup(id).config)) {
    const [name, def, min, max, step = 1] = fields[k],
      v = c[k]
    if (Array.isArray(min)) {
      if (!min.includes(v)) return name + '选项无效'
    } else if (typeof def === 'string') {
      if (
        typeof v !== 'string' ||
        list(v).length > 12 ||
        new Set(list(v)).size !== list(v).length ||
        list(v).length < 2 ||
        list(v).some((x) => !(x >= min && x <= max))
      )
        return name + ' 请输入 2–12 个不同测点，用逗号分隔，范围 ' + min + '–' + max
    } else if (
      !Number.isFinite(v) ||
      v < min ||
      v > max ||
      Math.abs(Math.round(v / step) - v / step) > 1e-6
    )
      return name + ' 范围 ' + min + '–' + max + '，步长 ' + step
  }
  if (c.base > c.states) return '固定状态编号不能超过状态数量'
  if (c.lift < c.height) return '升杆目标不能低于初始高度'
}
