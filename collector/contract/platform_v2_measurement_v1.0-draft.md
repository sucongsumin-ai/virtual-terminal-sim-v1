# platform/v2 测量任务契约 v1.0-draft

- 状态：**先行冻结（2026-12-10）**。由我方（终端与采集侧）根据 `collector/` 真实入参定出；
  阶段 1/2 本地通过 CLI 或 Mock 指令独立驱动验收，不阻塞开发；随后拿这份草案与上位平台同门对齐，定稿正式 v1.0。
- 机器可读版：`platform_v2_measurement_v1.0-draft.json`（同目录）；本文档为说明。
- 仓库内另一份副本：`docs/platform_v2_measurement_v1.0-draft.md`（内容相同，以 `collector/contract/` 为准）。

## 1. Operation（2 个）

| Operation | 用途 |
|---|---|
| `measurement.multi_point_collect` | 单车多点定点采集（点位列表 + 循环 + 回充；单点即 `points` 只有 1 个元素的特例，不另设单点 Operation） |
| `measurement.dual_align_collect` | 双车协同对准采集（两车点位对 + 双侧杆高/云台） |

取消/暂停复用上位平台既有控制动作（现有 `action: cancel` / `pause` 语义），不新增取消类 Operation。
不新增 `navigation.goto` 以外的导航类 Operation；多点任务内部的逐点导航由采集程序拆成多次底盘 `goto`，不对上位暴露。

握手不改：现有 `register` 的 `operations` 仍只含 `navigation.goto`，`command` 经
`authorization_request → authorization_reply → execute`，`result` 带 SHA-256 `result_id`、2 s 重发。
待同门对齐定稿正式 v1.0 后，再把 2 个新 Operation 加入 `register` 宣告。

## 2. JSON 参数结构

见同目录 JSON 文件 `command_envelope` 与 `parameters_schema`（JSON Schema）。
要点：

- `gimbal.yaw_deg/pitch_deg = null` 表示自动对准（双车模式下由采集程序按对端位置算，不由上位手填）。
- `peer` 只在 `dual_align_collect` 时出现。
- `mode: stationary` 本期唯一验收值，`mobile` 预留不验收。
- 任务状态机与回执：已接收 / 执行中 / 停稳测量中 / 完成 / 失败 / 已取消，失败原因码枚举；
  “停稳”以 SETTLE 门限为准（连续 1.0 s：|Δpos|<5 cm、|Δyaw|<3°、|v|≤5 mm/s、|ω|≤0.01 rad/s、
  covariance_trace≤0.0025 m²），不写死会各说各话。

## 3. 上位暴露 vs 车载配置分界

**上位网页必须暴露（任务语义，操作员每轮会改）：** `scene_id`、`points`（x/y/yaw/杆高）、
`peer.points`、`rf.freq_hz/bandwidth_hz/tx_gain_db/rx_gain_db`、`dwell_s/sample_hz`、`loop_count`、
`charge.return_soc_pct/resume_soc_pct`、`max_retries_per_point`。

**留车载端配置（`collector/config.yaml`，不进上位表单）：** Broker 地址/账号、`navis_dialect.yaml`、
`odom` 缓冲大小、写盘路径与 `fsync` 策略、UHD 设备参数（`device_args`、时钟源 `clock_source`，
阶段 1/2 默认 `internal`）、`link_config.json` 链路假设参数、误差注入开关、各类超时默认值。
理由：上位只管“测什么”，车载端管“怎么测得稳”；把超时/缓冲/时钟源放上位表单只会让操作员误改。

## 4. 状态上报与 result.metadata

- 主题沿用 `platform/v2/nodes/{node_id}/status|measurement|result`。
- `status` 新增字段：`phase`（`NAVIGATE/SETTLE/ALIGN/CAPTURE/VERIFY/CHARGING/ABORTED`）、
  `point_index/point_count/point_id/attempt`。
- `measurement` 维持 1 Hz；采集窗口内链路 4 指标（`path_loss_db/snr_db/rate_mbps/link_grade_code`）
  沿用现有仅 `ugv_01` 节点、在对准快照存在时才发的规则，不提频、不发陈旧值。
- `result.metadata` 在现有字段上追加：`points_total/points_completed/points_skipped/points_aborted/
  retries_total/mean_path_loss_db/mean_snr_db/los_ratio/mean_align_error_deg/settle_p95_s/samples/
  battery_soc_pct/charge_cycles`，另须含已采合格点数、作废重采点数、耗时、数据落盘目录索引
  （`runs/<run_id>/`）。口径：`points_aborted` 为最终 ABORTED/SKIP 的点数（本阶段 SKIP 即 ABORTED 终态，
  与 `points_skipped` 同值）；`retries_total` 为失败 attempt 总数。
