import { test } from 'node:test'
import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { setup, validate, sceneFor } from './model.js'
const read = (path) => JSON.parse(readFileSync(new URL(path, import.meta.url), 'utf8'))
const tasks = read('./tasks.json')
test('browser defaults use the Python task catalog', () => {
  assert.equal(tasks.length, 20)
  assert.equal(new Set(tasks.map((t) => setup(t.id).scene)).size, 10)
  for (const t of tasks) assert.equal(validate(t.id, setup(t.id).config), undefined)
  assert.equal(sceneFor('S01-01', { site: '室外试验场' }), 'open_range')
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
