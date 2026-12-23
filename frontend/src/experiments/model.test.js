import { test } from 'node:test'
import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { setup, validate, sceneFor, experimentRequest, missionTasks } from './model.js'
import { createPresentation, presentationSample, playbackTime } from './playback.js'
const read = (path) => JSON.parse(readFileSync(new URL(path, import.meta.url), 'utf8'))
const tasks = read('./tasks.json')
test('browser defaults use the Python task catalog', () => {
  assert.equal(tasks.length, 20)
  assert.equal(new Set(tasks.map((t) => setup(t.id).scene)).size, 10)
  for (const t of tasks) assert.equal(validate(t.id, setup(t.id).config), undefined)
  assert.equal(sceneFor('S01-01', { site: '室外试验场' }), 'open_range')
})
test('all twenty cooperative missions use the existing experiment gateway and scenes', () => {
  assert.equal(missionTasks.length, 20)
  assert.equal(new Set(missionTasks.map(t => setup(t.id).scene)).size, 10)
  for (const task of missionTasks) {
    const { config, scene } = setup(task.id)
    assert.equal(validate(task.id, config), undefined)
    const request = experimentRequest(task.id, config)
    assert.equal(request.operation, 'experiment.run')
    assert.equal(request.parameters.task_code, task.id)
    assert.equal(request.parameters.scene.scene_id, scene)
    assert.equal(request.parameters.settings.delivery_deadline_s, config.deliveryLimit)
    assert.equal(request.parameters.settings.message_wait_s, config.messageWait)
  }
})
test('invalid range, list or state cannot run', () => {
  for (const [id, patch] of [
    ['S01-02', { base: 6 }],
    ['S02-02', { distances: '0,300' }],
    ['S02-01', { heights: '1,1' }],
    ['S03-01', { gap: NaN }],
    ['S05-01', { height: 2, lift: 1 }],
  ]) {
    assert.ok(validate(id, { ...setup(id).config, ...patch }))
  }
})

test('presentation interpolates motion and angles without changing measured values', () => {
  const data = {
    id: 'S03-01', stages: [{ name: '第一轮' }, { name: '第二轮' }],
    frames: [
      { time: 0, stage: 0, a: [2, 0, 0, 0.8, '车'], b: [0, 8, 0, 1.2, '车'], angle: 350, values: [12] },
      { time: 3, stage: 0, a: [8, 0, 0, 1.4, '车'], b: [6, 8, 0, 1.2, '车'], angle: 10, values: [20] },
      { time: 3, stage: 1, a: [2, 0, 0, 0.8, '车'], b: [0, 8, 0, 1.2, '车'], angle: 0, values: [15] },
    ],
  }
  const track = createPresentation(data)
  const mid = presentationSample(data, track, 1.5).frame
  assert.equal(mid.a[0], 5)
  assert.equal(mid.a[3], 1.1)
  assert.equal(mid.angle % 360, 0)
  assert.deepEqual(mid.values, [12])
  assert.equal(presentationSample(data, track, 3.01).frame.a[0], 8)
  assert.equal(presentationSample(data, track, track.end).frame.a[0], 2)
  assert.equal(playbackTime({ presentation: track, position: 1, speed: 2, startedAt: 1000 }, 1250), 1.5)
  assert.equal(playbackTime({ presentation: track, position: 1, speed: 2, startedAt: null }, 5000), 1)
})

test('antenna timing remains in the data while playback shows the switch and settle phases', () => {
  const data = {
    id: 'S01-03', stages: [{ name: '切至状态 2' }],
    frames: [
      { time: 0, stage: 0, state: 2, a: [1, 0, 0, 1, '架'], b: [4, 0, 0, 1, '架'], values: [30, 15] },
      { time: 1, stage: 0, state: 2, a: [1, 0, 0, 1, '架'], b: [4, 0, 0, 1, '架'], values: [30, 15] },
    ],
  }
  const track = createPresentation(data)
  assert.equal(presentationSample(data, track, .1).phase, '切换中')
  assert.equal(presentationSample(data, track, .4).phase, '等待稳定')
  assert.equal(presentationSample(data, track, .8).phase, '稳定')
  assert.deepEqual(data.frames[0].values, [30, 15])
})
