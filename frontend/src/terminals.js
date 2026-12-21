export const TERMINALS = {
  ugv_01: { label: '机器车 ugv_01', color: '#1d6ce0', isUgv: true },
  ugv_02: { label: '机器车 ugv_02', color: '#c2410c', isUgv: true },
  dog_01: { label: '机器狗 dog_01', color: '#ea580c', isUgv: false },
};

export const STATE_LABELS = {
  IDLE: '待命中',
  MOVING: '移动中',
  DWELLING: '停泊作业',
  PAUSED: '已暂停',
  RETURNING: '返航中',
  CHARGING: '充电中',
  COMPLETED: '已完成',
  ERROR: '异常告警',
};
