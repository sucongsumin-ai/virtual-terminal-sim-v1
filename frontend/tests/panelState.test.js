import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync, readdirSync } from 'node:fs';
import { sceneTasks, hasActiveWork } from '../src/panelState.js';
import { chartWindow } from '../src/chartWindow.js';
import { api, setTelemetryOnline, setReplayReadonly } from '../src/api/client.js';

test('十套场景共 30 个普通模板，保留原任务、终端、航点和参数', () => {
  const dir = new URL('../../backend/scenes/', import.meta.url);
  const files = readdirSync(dir).filter(f => f.endsWith('.json'));
  assert.equal(files.length, 10);
  assert.ok(files.includes('fluid_lab.json') && files.includes('open_range.json'));
  let total = 0;
  for (const file of files) {
    const scene = JSON.parse(readFileSync(new URL(file, dir)));
    const cards = sceneTasks(scene);
    assert.deepEqual(cards.map(c => c.key), scene.templates.map(t => t.template_id));
    for (const [i, card] of cards.entries()) {
      assert.equal(card.disabled, false);
      assert.equal(card.executor, scene.templates[i].terminal_id);
      assert.equal(card.template, scene.templates[i]);
      total += 1;
    }
  }
  assert.equal(total, 30);
});

test('空场景不借用走廊卡片，未知终端、任务或缺航点不允许下发', () => {
  assert.deepEqual(sceneTasks({}), []);
  const t = { terminal_id: 'ugv_01', task_type: 'WAYPOINT_DWELL', waypoints: [{}] };
  const cards = sceneTasks({ templates: [{ ...t, terminal_id: 'other' },
    { ...t, task_type: 'unknown' }, { ...t, waypoints: [] }] });
  assert.ok(cards.every(c => c.disabled && c.desc.includes('不可下发')));
});

test('复位和切换场景只对活动任务要求确认', () => {
  assert.equal(hasActiveWork({ telemetry: { dog_01: { task_state: 'IDLE' } },
    experiment: { phase: 'COMPLETED' }, collection: { phase: 'CANCELLED' } }), false);
  for (const state of [{ telemetry: { dog_01: { task_state: 'PAUSED' } } },
    { coopState: { active: true } }, { experiment: { phase: 'SETTLING' } },
    { dualAlignDemo: { phase: 'HOLDING' } }, { collection: { phase: 'MOVING' } },
    { linkCompare: { phase: 'HIGH_RUN' } }]) assert.equal(hasActiveWork(state), true);
});

test('断线、回放两重写保护，不阻挡历史 GET', async t => {
  let calls = 0;
  t.mock.method(globalThis, 'fetch', async () => {
    calls += 1;
    return new Response('{}');
  });
  setTelemetryOnline(false);
  await assert.rejects(api.resetSim(), /遥测/);
  setReplayReadonly(true);
  setTelemetryOnline(true);
  await assert.rejects(api.setSpeed(2), /回放/);
  await api.getRuns({});
  setReplayReadonly(false);
  setTelemetryOnline(false);
  await assert.rejects(api.setAlignment('off'), /遥测/);
  setTelemetryOnline(true);
  await api.resetSim();
  assert.equal(calls, 2);
});

test('长任务与回放窗口始终包含最新点，不超过 360 秒', () => {
  for (const latest of [20, 385, 720, 1200]) {
    const range = chartWindow('task', 20, latest);
    assert.ok(range.tEnd >= latest && range.tStart <= latest && range.tStart >= 20);
    assert.ok(range.span <= 360);
  }
  assert.deepEqual(chartWindow(60, null, 780), { tStart: 720, tEnd: 780, span: 60 });
});
