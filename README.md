# 虚拟多终端仿真系统（VTS-V1）

轻量级 **Web 2D/3D 虚拟多终端仿真平台**：2 台虚拟机器车（`ugv_01`、`ugv_02`）与 1 台虚拟四足机器狗（`dog_01`），前端 React + Vite + Three.js，后端 Python FastAPI + WebSocket。双车之间是 3D 几何链路级仿真（距离、对准、遮挡 → 路损 / SNR / 理论速率），不是物理层基带仿真；全部链路参数为模型假设、未经实测校准。

## 本次新增（相对 `main`）

- **通信感知恢复**：SNR 低于演示触发门限时自动停车复测、原地升杆验证；升杆仍不达标时自动选点移动复测，无达标位置则保持停车并报告失败。覆盖热力图辅助看清哪里信号好。
- **统一沙盘**：单一主界面，中央 3D 沙盘（默认 `COMM` 通信观察视角）+ SNR 历史/实时曲线 + 决策事件时间轴 + 链路预算分解，同一仿真时间联动。
- **8 套场景**：原有走廊、楼梯间、园区、室内外 4 套，新增 L 型转角、高墙隔断、仓库货架、长短遮挡对照 4 套。
- **四类自动实验模板**：距离 / 高度 / 遮挡 / 移动，一键运行、摘要导出、中断续跑；另有无前端批量入口，支持固定种子、失败隔离与两次运行对比。
- **历史回放**：按 run ID 只读回放车位、杆高、SNR、LoS 与决策事件，播放 / 暂停 / 拖动 / 倍速，明确区分历史与实时。
- **采集追溯与断点续跑**：运行清单、测量日志单一真相、事件日志全程统计，中断后可恢复且不重不漏。
- **参数与链路预算可解释化**：参数注册表、预算分解（自由空间 / 对准 / 遮挡）、来源与核实状态标注、漂移检测。

## 演示路径（建议顺序）

1. **冻结走廊原地升杆**：`corridor_lab` 场景、1× 倍速，运行「冻结双端升杆对比」。开阔 LoS SNR **76.46 dB（优）** → 移到 1.05 m 临时箱后低杆 0.8 m NLoS **56.29 dB（中）** → 同位置升杆 2.2 m 恢复 LoS **71.29 dB（优）**。这是原地升杆效果，ΔSNR 约 +15.00 dB。
2. **高墙选点移动**：`high_wall_partition` 场景开启自动恢复。触发时 SNR 49.56 dB，升杆至 2.2 m 仍未达恢复门限，车辆自主移动 7.60 m 后以低杆 0.80 m 复测 SNR 67.74 dB，恢复视距并继续任务。**+18.18 dB 包含位置变化的影响，不能归给升杆**；与第 1 步的原地升杆效果分开看。
3. **热力图**：在「通信感知选点 · 覆盖热力图」打开热力图，后端逐格预测 SNR、前端只着色（假设杆高 2.2 m、双端理想对准）。
4. **自动实验**：在「自动实验模板」依次跑距离 / 高度 / 遮挡 / 移动模板，看条件摘要、策略对照与导出；移动模板对照仅监测与自动升杆，不宣称综合更优（自动升杆以停车和任务耗时换取同位置 SNR 改善）。
5. **历史回放**：在运行记录中对刚完成的 run 点「回放」，拖动进度核对 SNR 曲线、决策事件与沙盘状态同步，退出后回到实时。

## 快速启动

环境要求：Python 3.10+、Node.js 18+。前端构建产物 `frontend/dist/` 不随仓库分发，首次启动会自动构建。

### Windows 一键单端口启动（推荐）

```powershell
.\start.ps1
```

启动后访问：

- 仿真控制台：`http://localhost:8000`
- Swagger API 文档：`http://localhost:8000/docs`

可选参数：`-Port 8000`、`-RebuildFrontend`（强制重编前端）、`-CheckOnly`（只检查环境与构建产物）。

### 双平台联动启停（Windows，可选）

将便携版上位调度平台放在本仓库同级目录：

- 双击 `Start-Platforms.cmd`：启动上位平台（8791）、本地 MQTT（18883）和仿真平台（8000），等待三个虚拟终端在上位平台上线。
- 双击 `Stop-Platforms.cmd`：关闭联动实例，上位平台先收尾。
- 上位平台在其他位置时：`.\platforms.ps1 Start -UpperRoot "D:\你的上位平台目录"`，日志在 `runtime/linked-platforms/`。
- 从旧入口切换时先用原入口关闭已有进程；`desktop-control.ps1` 仍可独立启停仿真。

### 接入上位 `platform/v2` MQTT 平台（可选接口）

向平台部署方获取 MQTT Broker 地址与节点 ID 后：

```powershell
.\start.ps1 -PlatformBroker "192.168.x.x:1883" -PlatformNodeId "virtual-robot-node-01"
```

可选参数：`-PlatformUsername`、`-PlatformPassword`。连接状态查询：`GET http://localhost:8000/api/v1/platform-v2/status`。链路指标在 `ugv_01` 节点下每秒上报 4 个字段（`path_loss_db`、`snr_db`、`rate_mbps`、`link_grade_code`，优=2 / 中=1 / 差=0），仅当双车对准快照存在时发送。

### 前后端分离开发模式

```powershell
# 终端 1：后端
$env:PYTHONPATH = "$PWD;$PWD\.venv\Lib\site-packages"
python -m uvicorn backend.main:app --reload --port 8000

# 终端 2：前端（访问 http://localhost:5173）
cd frontend
npm install
npm run dev
```

## 功能说明

### 统一沙盘与视角

单一主界面，无单独的汇报/演示模式。中央 3D 沙盘默认 **`COMM` 通信观察视角**（双车、天线、障碍物与通信射线同框），可切换 `3D` 全景、`OBSERVE` 第三人称跟随、`2D` 俯视地图（`stairwell_2f` 按 1F/2F 分层选点）。右侧为控制与指标，SNR 曲线可折叠，决策事件时间轴与曲线、沙盘按同一仿真时间联动；链路预算与日志按需展开。顶栏倍速默认 1×，2×/5× 在「更多倍速」中，切到高速时顶栏提示时延数字不作数。

### 通信感知自动升杆与选点

模式三档：`off` 冻结脚本（默认）/ `monitor` 仅监测 / `auto` 自动恢复，界面切换或 `POST /api/v1/auto-mast/mode`。

演示质量门限（相对门限，非真实中断）：目标 SNR 70 dB、触发 SNR < 60 dB 持续 1 s、恢复 SNR > 65 dB 持续 1 s。自动恢复流程：暂停任务 → 停车复测 → 原地升杆至 2.2 m 验证 → 恢复则保持高杆续行（不重复已完成航点/采集）；仍不达标则综合可达性与链路质量选点，移动到候选位置复测；无达标位置保持停车并报告失败。人工暂停/取消优先于自动恢复。伸缩杆仿真参数：0.8–2.5 m、升降速度 0.2 m/s（假设值），0.8 → 2.2 m 约 7 s；移动互锁（行驶时杆 ≤ 0.9 m）。

效果口径分清两类：**原地升杆**（同位置杆高变化，如冻结走廊 56.29 → 71.29 dB）与**选点移动**（位置变化 + 复测，如高墙 49.56 → 67.74 dB，改善含移动）。结果卡按原地升杆 / 选点移动 / 无解分别标注。

覆盖热力图：`GET /api/v1/link-heatmap?step_m=1.0&mast_m=2.2`，后端逐格计算预测 SNR（假设自适应端位于格点、给定杆高、双端理想对准），前端只着色；颜色按恢复/触发门限分档。

### 8 套场景

| 场景 ID | 名称 | 说明 |
| :--- | :--- | :--- |
| `corridor_lab` | 科研楼标准走廊 | 40×15 m，冻结演示场景：1.05 m 临时箱遮挡、玻璃门、充电桩、仅机器狗可进的狭窄设备间 |
| `stairwell_2f` | 多层楼梯间与连廊 | 1F → 折返楼梯 → 2F，跨楼层与异构拒单 |
| `campus_mixed` | 室外园区混合地形 | 60×40 m 主干道环线、广场、草坪/土路；距离模板与开阔距离扫描复用此场景 |
| `hybrid_building` | 室内外一体化 | 大厅 → 坡道（双终端）/ 台阶（仅狗）→ 前广场 |
| `l_corridor` | L 型转角走廊 | 30×24 m 两臂 + 转角盲区 |
| `high_wall_partition` | 高墙隔断 | 32×18 m、4.5 m 高墙 + 北端门洞；单端升杆仍穿墙，选点移动可恢复 |
| `warehouse_racks` | 仓库货架多遮挡 | 36×22 m、3 排 2.4 m 货架；穿 3 排时遮挡附加封顶 30 dB |
| `occlusion_compare` | 长短遮挡对照 | 40×16 m：1.05 m 短箱（升杆可越）/ 16 m 长墙 3.0 m（持续遮挡）同场对照 |

场景尺寸与障碍高度均为仿真设计值，待实测核对。

### 任务与协同

- 单机任务：机器车 `WAYPOINT_DWELL`（多点停泊升杆）/ `ROUTE_PATROL`（循环巡检）/ `AUTO_CHARGE`（低电返航充电）；机器狗 `TERRAIN_REACH` / `AVOIDANCE_PATROL` / `POSTURE_DEMO`。
- 车狗协同：`RELAY_HANDOFF`（跨地形接力，升杆中继 + 狗爬楼打卡）、`ESCORT_TRACK`（定距跟随 + 云台自动对准）。
- 异常注入：临时障碍物投放/清除、低电量 18% 自动返航、定位丢失报错与人工恢复。

### 四类自动实验模板

界面「自动实验模板」单一入口：选模板 → 配置 → 一键运行 → 摘要与导出。接口：`POST /api/v1/experiments/build` 生成配置、`POST /api/v1/experiments` 启动、`GET /api/v1/experiments` 查看、`POST /api/v1/experiments/{experiment_id}/resume` 续跑、`GET /api/v1/experiments/{experiment_id}/export?format=json|csv` 导出摘要。

| 模板 | 场景 | 默认条件 |
| :--- | :--- | :--- |
| `distance` 距离 | `campus_mixed` | 间距 5 / 10 / 15 / 20 / 30 m 定点采集 |
| `height` 高度 | `occlusion_compare` | 短箱两侧定点，`ugv_01` 杆高 0.8 / 1.2 / 1.6 / 2.2 / 2.5 m 扫描 |
| `occlusion` 遮挡 | `occlusion_compare` | 短箱 / 长墙 × 杆高 0.8 / 2.2 m + 长墙沿线多位置 |
| `mobile` 移动 | `occlusion_compare` | 连续轨迹采样，仅监测 vs 自动升杆策略对照 |

每个条件复用双车采集编排，逐项记录状态、失败原因、样本数、平均/最小 SNR、LoS 占比、低质量时长与任务耗时。低质量 = SNR < 60 dB 演示触发门限。实验中断后已完成条件保留，可续跑且每条件只有一个最终结果。

### 无前端批量实验

在仓库根目录运行（需后端依赖已安装）：

```powershell
# 四模板批量，固定种子
python -m backend.batch_experiments --templates distance,height,occlusion,mobile --seed 42 --workdir runtime/batch-1

# 或用完整配置文件（含自定义 conditions）
python -m backend.batch_experiments --config batch.json --workdir runtime/batch-1

# 模拟强制中断（退出码 3）后同 workdir 续跑
python -m backend.batch_experiments --templates height --seed 42 --workdir runtime/batch-1 --interrupt-after-conditions 1
python -m backend.batch_experiments --workdir runtime/batch-1 --resume

# 同配置同种子两次独立运行对比（--compare 同样必须带 --workdir）
python -m backend.batch_experiments --workdir runtime/batch-b --compare runtime/batch-a runtime/batch-b
```

可选参数：`--dwell-s`（默认 3.0）、`--sample-hz`（默认 5.0）、`--interrupt-after-sim-s`（条件进行中中断）。每条件实际配置、场景、种子、代码版本与 run ID 落盘到 workdir，逐项状态与失败原因写入 `batch_summary.json` / `batch_summary.csv`；失败条件隔离、继续后续条件；续跑跳过已完成、中断条件重跑新 run，无重漏。对比报告 `compare.json` 列明轨迹/事件/关键指标最大误差与排除项（run ID、墙钟时间等）。当前四模板模型无随机项，种子已记录并播种，一致性来自确定性模型，不宣称随机复现。

### 历史回放

运行记录列表点「回放」，或 `GET /api/v1/runs/{run_id}/replay` 按 run ID 只读回放：播放 / 暂停、拖动进度、0.5–10× 倍速；沙盘车位、杆高、SNR、LoS 与决策事件按仿真时间同步，SNR 历史曲线按原始帧重建、右卡状态与已发生的决策事件同步。顶栏与回放条明确标识「历史回放 · 只读」与「实时」，回放期间拦截一切控制命令，退出恢复实时。旧记录缺回放帧时降级回放采样段并明示，无采样则明示无法回放，不伪造轨迹、时间或参数；记录版本未知时明示未知，不用当前版本顶替。

### 采集追溯与断点续跑

采集程序（`collector/`）落盘 `run_manifest.json`（代码版本、链路配置指纹、有序计划点）、`measurements.jsonl`（最终记录单一真相）、`checkpoint.json`（仅恢复索引）、`events.jsonl`（全程事件与统计）、`odom_50hz.csv` 与 SigMF 索引。中断后从测量日志重建状态续跑，每点只有一个最终结果；全程统计按事件日志去重重算，旧格式记录可读、统计不完整时明示。

### 链路模型、参数假设与封顶

- 生效参数唯一来源 `backend/link_config.json`，全部为**模型假设、未核实**：载频 5.8 GHz、带宽 20 MHz、发射功率 20 dBm、收发增益各 8 dBi、噪声系数 5 dB、波束 20°、对准损耗上限 20 dB/侧。
- 路损分解：总路损 = 自由空间损耗 + 双侧对准损耗 + 遮挡附加损耗；遮挡按穿墙数计，首堵 15 dB、每多一堵 +8 dB、上限 30 dB。接收功率、噪声、SNR、香农理论容量由后端预算链输出，前端只展示。
- **100 Mbps 仅模型封顶**（理论上限），不是实测吞吐；速率撞封顶时看 SNR。链路等级由 SNR 定：优 ≥ 60 dB、中 40–60 dB、差 < 40 dB。
- `backend/link_param_registry.json` 只登记参数元数据（单位、来源类别、核实状态），不驱动模型；参数快照含指纹与漂移检测，文件已改未重启时标记过期。
- 冻结走廊回归三数：开阔 LoS **76.46 dB**、低杆 NLoS **56.29 dB**、升杆 LoS **71.29 dB**。等级翻转以该冻结点位为准；距离过近时遮挡附加可能不够降档，属阈值特性，不要为凑演示改阈值。

## 运行自动化测试

```powershell
$env:PYTHONPATH = "$PWD;$PWD\.venv\Lib\site-packages"
python -m pytest backend/tests collector/tests
python backend\tests\test_platform_v2.py
```

当前集成版验证情况（Linux 环境）：全量 pytest **173 通过 / 6 失败**，6 项均为缺少仓库外的上位平台接口契约文件（`platform-v2-api/contracts/endpoint-v2.schema.json` 与 `endpoint-v2.examples.json`，应放在本仓库父目录、与本仓库同级），属既有基线；独立运行 `test_platform_v2.py` 时打印缺失清单并以 **SKIP** 退出，单列不计入通过数。契约文件归上位平台所有，不可伪造。前端构建通过，冻结三数 76.46 / 56.29 / 71.29 dB 不变。**最新集成版尚未在 Windows 上实测**，Windows 演示前请先 `.\start.ps1 -RebuildFrontend` 构建并核对界面。

## 目录结构

```text
virtual-terminal-sim-v1/
├── README.md
├── start.ps1                    # Windows 一键启动（装依赖、构建前端、单端口启动）
├── Start-Platforms.cmd          # 双平台联动启动
├── Stop-Platforms.cmd           # 双平台联动停止
├── platforms.ps1                # 联动启停实现
├── desktop-control.ps1          # 仿真独立启停
├── configure-lan.ps1            # 局域网配置（可选）
├── show-lan-address.ps1         # 显示局域网地址（可选）
├── backend/
│   ├── main.py                  # FastAPI 入口、REST 接口、WebSocket 推送、静态前端托管
│   ├── models.py                # 遥测、任务、控制指令与事件模型
│   ├── run_history.py           # 运行记录、回放帧/事件、采样存储与导出
│   ├── batch_experiments.py     # 无前端批量实验入口（种子/续跑/对比）
│   ├── version.py               # 代码版本标识（溯源用，读不到明示 unknown）
│   ├── link_config.json         # 链路模型生效参数（全部假设值）
│   ├── link_param_registry.json # 参数元数据注册表（不驱动模型）
│   ├── requirements.txt
│   ├── navis_server.py          # 导航替身服务
│   ├── adapter/                 # 上位平台适配：platform_adapter / platform_v2_mqtt / navis 替身
│   ├── engine/
│   │   ├── simulator.py         # 仿真引擎、场景切换、热力图、异常注入
│   │   ├── terminal.py          # 三终端状态机、运动学与电量模型
│   │   ├── coordinator.py       # 车狗协同协调器
│   │   ├── pathfinder.py        # 地形感知多层 A* 寻路
│   │   ├── scene_loader.py      # Scene JSON 加载与栅格化
│   │   ├── antenna_alignment.py # 天线对准、数墙与 LoS/NLoS 判断
│   │   ├── link_model.py        # 链路模型与预算分解（纯函数）
│   │   ├── link_params.py       # 参数快照、来源标注与漂移检测
│   │   ├── link_compare.py      # 冻结双端升杆对比编排
│   │   ├── auto_mast.py         # 通信感知自动升杆与选点恢复
│   │   ├── position_selection.py# 选点候选评分与覆盖热力图网格
│   │   ├── experiments.py       # 四类自动实验模板统一编排与续跑
│   │   ├── dual_collect.py      # 双车定点/移动采集
│   │   ├── dual_align_demo.py   # 双车动态对准演示
│   │   ├── battery_model.py     # 电量模型
│   │   ├── error_injector.py    # 误差注入
│   │   └── task_summary.py      # 任务摘要
│   ├── scenes/                  # 8 套 Scene JSON 场景
│   └── tests/                   # 后端测试（含自动升杆、选点、实验、回放批量、场景、预算）
├── collector/
│   ├── main.py                  # 采集程序入口（运行/恢复/校验）
│   ├── state_machine.py         # 采集状态机与全程统计
│   ├── traceability.py          # 追溯真相模型：清单/测量日志/事件/续跑重建
│   ├── writer.py                # 落盘写入
│   ├── config.yaml              # 采集配置
│   ├── contract/                # platform/v2 测量任务契约草案
│   ├── scenarios/               # 采集场景配置
│   └── tests/                   # 采集测试
├── frontend/
│   ├── package.json
│   ├── vite.config.js
│   ├── index.html
│   ├── public/models/           # UMR 底盘模型
│   └── src/
│       ├── App.jsx              # 主界面（默认 COMM 通信观察视角）
│       ├── api/client.js        # 接口客户端（回放期间拦截控制命令）
│       ├── components/          # TopBar / ControlPanel / ExperimentPanel / SnrChart /
│       │                        # DecisionTimeline / ReplayBar / RunHistory 等
│       └── scene3d/             # Three.js 沙盘：场景、机器人模型、视角、热力图层
├── docs/                        # 建模对照与契约草案文档
└── tools/                       # 模型导出与联动辅助工具
```

运行产物（`runs/`、`runtime/`、截图、CSV、前端 `dist/`）不随仓库分发。

## 8 场景与异常自测清单

| 序号 | 测试项 | 操作 | 预期 |
| :--- | :--- | :--- | :--- |
| 1 | 冻结走廊升杆对比 | `corridor_lab` 运行「冻结双端升杆对比」 | 76.46 / 56.29 / 71.29 dB，优/中/优 |
| 2 | 高墙选点恢复 | `high_wall_partition` 开启自动恢复并下发任务 | 升杆不达标后选点移动复测恢复，或无解保持停车报告 |
| 3 | 热力图 | 打开/刷新覆盖热力图 | 沙盘着色与门限分档一致，标注仿真时间与场景 |
| 4 | 四类实验模板 | 依次运行距离/高度/遮挡/移动模板并导出 | 逐条件摘要完整，移动对照含低质量与耗时 |
| 5 | 历史回放 | 对已完成 run 回放并拖动/倒退 | 曲线、事件、沙盘同步，退出回实时 |
| 6 | 异构拒单 | `corridor_lab` 测试机器车进窄间 | 返回 `422 UNREACHABLE_TERRAIN` 并记录日志 |
| 7 | 跨楼接力 | `stairwell_2f` 运行车狗跨楼层接力 | 车升杆中继，狗至 2F 打卡返航 |
| 8 | 园区与室内外 | `campus_mixed` / `hybrid_building` 运行巡检与坡道/台阶模板 | 车走硬化路/坡道，狗抄近路/走台阶 |
| 9 | 新增场景 | `l_corridor` / `warehouse_racks` / `occlusion_compare` 切换并观察链路 | 转角盲区、货架多遮挡、长短遮挡差异可见 |
| 10 | 异常注入 | 触发障碍 / 低电 / 定位丢失 | 绕行或停障恢复；低电返航；定位丢失报错可人工恢复 |
