import { TERMINALS } from './terminals.js';

const TASKS = {
  WAYPOINT_DWELL: '多点停泊', ROUTE_PATROL: '循环巡检',
  AVOIDANCE_PATROL: '避障巡检', POSTURE_DEMO: '姿态演示', TERRAIN_REACH: '跨地形到达',
};

// 只使用当前场景给出的原始任务；未识别的终端或任务不猜映射。
export function sceneTasks(scene) {
  return (scene?.templates || []).map((template, index) => {
    const { template_id: id, terminal_id: executor, task_type: type, waypoints } = template;
    const name = template.name?.replace(/^机器[车狗]\d*：/, '');
    const reason = !Object.hasOwn(TERMINALS, executor) ? '未知终端'
      : !Object.hasOwn(TASKS, type) ? '未支持的任务类型'
      : !Array.isArray(waypoints) || !waypoints.length ? '缺少航点' : '';
    return {
      key: id || index, title: name || id || '未命名任务', executor,
      desc: reason ? `不可下发：${reason}` : `${TASKS[type]} · ${waypoints.length} 个航点${template.return_to_base ? ' · 结束后返航' : ''}`,
      template, disabled: Boolean(reason),
    };
  });
}

export function hasActiveWork({ telemetry, coopState, collection, dualAlignDemo, linkCompare, experiment }) {
  return Object.values(telemetry || {}).some(t => t?.task_id || ['MOVING', 'DWELLING', 'PAUSED', 'RETURNING', 'CHARGING'].includes(t?.task_state))
    || Boolean(coopState?.active)
    || Boolean(collection && !['COMPLETED', 'CANCELLED', 'FAILED'].includes(collection.phase))
    || ['DEPLOYING', 'MOVING', 'HOLDING'].includes(dualAlignDemo?.phase)
    || ['PREPARING', 'LOW_RUN', 'HIGH_RUN'].includes(linkCompare?.phase)
    || ['DEPLOYING', 'RUNNING', 'SETTLING'].includes(experiment?.phase);
}
