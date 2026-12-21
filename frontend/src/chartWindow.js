// 曲线只保留有限时长；长任务窗口随最新样本前移，不能把右边界锁在任务开头。
export const BUFFER_KEEP_S = 360;
export function chartWindow(mode, taskStart, latest) {
  if (mode === 'task' && taskStart != null) {
    const tEnd = Math.max(taskStart + 10, latest + 1.5);
    const tStart = Math.max(taskStart, tEnd - BUFFER_KEEP_S);
    return { tStart, tEnd, span: tEnd - tStart };
  }
  const span = mode === 'task' ? 30 : mode;
  return { tStart: latest - span, tEnd: latest, span };
}
