// 恢复结果卡文案口径：按实际恢复路径区分标注，避免把选点移动的
// 改善误归给同位置升杆。纯函数、无写死数值，距离/杆高读 episode
// 实际运行值（snr_before 为触发停车位置、snr_after 为恢复/判定位置）。
function fmt(value, digits = 2) {
  return value == null || Number.isNaN(Number(value))
    ? '—' : Number(value).toFixed(digits);
}

export function recoverySummaryLabels(ep) {
  const outcome = String(ep?.outcome || '');
  const ps = ep?.position_selection || null;
  const recovered = outcome.includes('recovered');
  const moveDistance = ps?.actual_move_distance_m ?? null;
  const hasMoved = moveDistance != null;
  const moveStarted = ps?.move_started_sim_time_s != null;
  const retestMast = ps?.retest_mast_m ?? ep?.mast_after_m ?? null;
  const liveNote = '上方大字为当前实时 SNR，位置变化会继续变化，两者勿混。';
  const liveNoteResumed = '上方大字为续行后当前实时 SNR，位置变化会继续变化，两者勿混。';

  // 选点移动恢复：改善含移动（及复测杆高变化），非同位置升杆。
  if (outcome === 'recovered_after_position_selection'
      || ps?.status === 'recovered') {
    const moveText = hasMoved
      ? `实际移动 ${fmt(moveDistance)} m` : '实际移动距离未记录';
    return {
      kind: 'position_recovered',
      title: '✓ 选点移动恢复完成（本次实际运行）',
      mastLabel: '杆高（触发→选点复测）',
      snrLabel: '触发→选点复测 SNR',
      improvementLabel: '改善（含选点移动）',
      note: `上为触发停车位置（杆高 ${fmt(ep.mast_before_m)} m）→选点复测位置`
        + `（${moveText}，复测杆高 ${fmt(retestMast)} m）的实际数据，`
        + `改善含选点移动、非同位置升杆；${liveNoteResumed}`,
    };
  }

  // 选点无解：从未移动，保持停车，不得冒称已移动。
  if (ps?.status === 'no_solution') {
    return {
      kind: 'no_solution',
      title: '✕ 选点无解 · 保持停车（本次实际运行）',
      mastLabel: '杆高（停车未移动）',
      snrLabel: '停车同位置升杆前后 SNR（未移动）',
      improvementLabel: '变化（未移动）',
      note: '选点无解，未移动、保持停车；上为停车同位置升杆前→失败判定时的'
        + `实际数据，非选点移动改善；${liveNote}`,
    };
  }

  // 已选点移动但复测/续行失败：如实标移动，保持停车。
  if (ps && (hasMoved || moveStarted) && !recovered) {
    const moveText = hasMoved ? ` ${fmt(moveDistance)} m` : '';
    return {
      kind: 'position_moved_failed',
      title: '✕ 选点移动后恢复未完成（本次实际运行）',
      mastLabel: '杆高（触发→选点判定）',
      snrLabel: '触发→选点判定 SNR',
      improvementLabel: '变化（含选点移动）',
      note: `已选点移动${moveText}但恢复未完成，现保持停车；`
        + `上为触发停车位置→选点判定位置（杆高 ${fmt(retestMast)} m）的`
        + `实际数据，非同位置升杆；${liveNote}`,
    };
  }

  // 原地升杆恢复：保留原口径。
  if (outcome === 'recovered_after_raise') {
    return {
      kind: 'raise_recovered',
      title: '✓ 原地升杆恢复完成（本次实际运行）',
      mastLabel: '杆高',
      snrLabel: '同位置升杆前后 SNR',
      improvementLabel: '改善',
      note: `上为停车同位置升杆前后的实际数据；${liveNoteResumed}`,
    };
  }

  // 停车复测自恢复：未升杆、未移动。
  if (outcome === 'recovered_without_raise') {
    return {
      kind: 'recheck_recovered',
      title: '✓ 同位置复测恢复完成（未升杆，本次实际运行）',
      mastLabel: '杆高（未升杆）',
      snrLabel: '同位置复测前后 SNR（未升杆）',
      improvementLabel: '改善（未升杆）',
      note: '上为停车同位置复测前后的实际数据（未升杆、未选点移动）；'
        + liveNoteResumed,
    };
  }

  // 仅监测/仅记录恢复：未停车、未升杆、未移动。
  if (outcome === 'monitor_recovered'
      || outcome === 'recorded_only_recovered') {
    return {
      kind: 'recorded_recovered',
      title: '✓ 恢复完成（仅记录，未停车未升杆）',
      mastLabel: '杆高（仅记录）',
      snrLabel: '触发→恢复判定 SNR（仅记录）',
      improvementLabel: '变化（仅记录）',
      note: '上为触发→恢复判定时的实际数据，期间未停车、未升杆、'
        + `未选点移动；${liveNote}`,
    };
  }

  // 其余失败：同位置升杆后仍未恢复（或未升杆即失败），保持停车。
  if ((ep?.mast_raise_count ?? 0) > 0) {
    return {
      kind: 'failed_same_position',
      title: '✕ 恢复未完成（本次实际运行）',
      mastLabel: '杆高',
      snrLabel: '同位置升杆前后 SNR',
      improvementLabel: '变化',
      note: `上为停车同位置升杆前后的实际数据，现保持停车；${liveNote}`,
    };
  }
  return {
    kind: 'failed_no_raise',
    title: '✕ 恢复未完成（本次实际运行）',
    mastLabel: '杆高（未升杆）',
    snrLabel: '停车复测前后 SNR（未升杆）',
    improvementLabel: '变化（未升杆）',
    note: `上为停车复测前后的实际数据（未升杆、未选点移动），现保持停车；${liveNote}`,
  };
}
