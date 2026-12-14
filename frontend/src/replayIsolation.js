// 仅展示历史帧确实记录的图层；无历史数据时不使用当前实时状态替代。
export function sceneOverlays(replay, sceneId, obstacles, heatmap, selection, frame) {
  const live = !replay;
  return {
    obstacles: live ? obstacles : (frame?.obstacles ?? []),
    heatmap: live && sceneId && heatmap?.scene_id === sceneId ? heatmap : null,
    candidates: live ? selection?.top_candidates ?? null : null,
    selected: live ? selection?.selected ?? null : null,
  };
}

export function assertLiveSnapshot(state) {
  if (!state?.scene_id || state.scene?.scene_id !== state.scene_id || !state.terminals) {
    throw new Error('实时场景或终端状态不完整');
  }
}

export function recordedThresholds(frame) {
  return {
    historical: true,
    gradeGood: frame?.link?.grade_snr_good_db,
    gradeFair: frame?.link?.grade_snr_fair_db,
  };
}
