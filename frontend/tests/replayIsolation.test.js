import { test } from 'node:test';
import assert from 'node:assert/strict';
import { assertLiveSnapshot, sceneOverlays, recordedThresholds } from '../src/replayIsolation.js';

const grid = {scene_id: 'A'};
const selection = {top_candidates: [1], selected: 1};
test('回放同一或不同场景都不能叠加实时图层', () => {
  for (const id of ['A', 'B']) {
    assert.deepEqual(sceneOverlays(true, id, [1], grid, selection),
      {obstacles: [], heatmap: null, candidates: null, selected: null});
  }
});
test('实时热力图只展示同场景的返回值', () => {
  assert.equal(sceneOverlays(false, 'B', [], grid).heatmap, null);
  assert.deepEqual(sceneOverlays(false, 'A', [1], grid, selection),
    {obstacles: [1], heatmap: grid, candidates: [1], selected: 1});
});
test('退出回放要求实时状态与地图匹配', () => {
  const live = {scene_id: 'A', scene: grid, terminals: {ugv_01: {}}};
  assert.doesNotThrow(() => assertLiveSnapshot(live));
  assert.throws(() => assertLiveSnapshot({...live, scene_id: 'B'}));
  assert.throws(() => assertLiveSnapshot({...live, terminals: null}));
});

test('只使用已录制的障碍和分级，不补造动作门限', () => {
  const frame = { obstacles: ['recorded'], link: { grade_snr_good_db: 62, grade_snr_fair_db: 38 } };
  assert.deepEqual(sceneOverlays(true, 'A', ['live'], grid, selection, frame).obstacles, frame.obstacles);
  assert.deepEqual(recordedThresholds(frame), {historical: true, gradeGood: 62, gradeFair: 38});
  assert.equal(recordedThresholds({}).gradeGood, undefined);
});
