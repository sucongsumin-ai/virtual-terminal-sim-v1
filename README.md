# 虚拟多终端仿真系统（VTS-V1）

轻量级 **Web 2D/3D 异构多终端仿真与协同调度平台**，包含 2 台虚拟巡检机器车（`ugv_01`、`ugv_02`，后者为正式虚拟终端，不对应新增真机采购）与 1 台虚拟四足机器狗（`dog_01`）。采用 **React + Vite + Three.js** 前端与 **Python FastAPI + WebSocket** 后端，内置 4 套真实感建筑/园区场景、多层地形感知 A* 寻路、6 类单机任务、2 类车狗协同模式、双车天线链路模型与符合 `platform/v2` 协议的 MQTT 上位平台适配层。

---

## 核心特性

### 1. 明亮建筑沙盘与工业样机 3D 模型
* **多视角一键切换**：支持 `2D 俯视调度视图`（`stairwell_2f` 自动按 1F/2F 分层防误触）、`3D 建筑沙盘视图`（1.2 m 剖切矮墙 / 全高墙切换、全景 / 聚焦 UGV / 聚焦 DOG）及默认的 `第三人称跟随 (OBSERVE)` 视角（跟随 `ugv_01`，终端状态浮标改由画面右上角固定芯片显示，不挡视线中央）。
* **双车天线链路（3D 几何链路级）**：`ugv_01 ↔ ugv_02` 平板相控阵链路随 20 Hz 步进更新——距离、对准角误差、LoS/NLoS → 路损、SNR、可达速率（理论上限）、链路等级（优/中/差）。参数集中在 `backend/link_config.json`，全部为假设值（载频 5.8 GHz、带宽 20 MHz、发射功率 20 dBm、增益各 8 dBi、噪声系数 5 dB，待课题组确认）；NLoS 附加按穿墙数计：首堵 15 dB、每多一堵 +8 dB、上限 30 dB（假设值）；速率 = 香农公式 + 100 Mbps 封顶。链路等级改由 SNR 定（2026-12-10）：优 SNR≥60 dB、中 40–60 dB、差 <40 dB，速率恒撞 100 Mbps 封顶不再用速率定等级。等级翻转只保证演示冻结点位（两车距 4.46 m，NLoS 时 SNR 56.29 dB→中）；距离过近时（如 2.46 m 挡 1 堵后 SNR 61.46 dB）15 dB 不够降档、仍为优，属阈值特性，不是 bug，不要为凑演示改阈值。右侧“双车对准”卡片主信号并排显示路损 / SNR / 穿墙数 / 等级色块，可达速率（理论上限）移到下面一行小字并写“速率已封顶，看 SNR”，另给香农理论值（未封顶）作对照，下方一行“本次对准耗时 X.X s（纯转云台 / 含升杆）”；3D 波束按等级变绿/黄/红，NLoS 变红色虚线并在中点写 SNR 和等级（如“NLoS · SNR 56 dB · 中”）；终端头顶 HUD 只在聚焦 / 跟随视角下显示一行小字“SNR XX dB · 等级 · 速率已封顶”；链路等级或 LoS 翻转时记一条日志事件，可见文案写路损 / SNR 的变化（例如“路损 77→92 dB · SNR 55→40 dB”）。双车采集（DualCollect）采样记录含穿墙数 / 路损 / SNR / 速率 / 香农理论值（未封顶）5 列，CSV 可导出，运行记录汇总含“平均路损 / 平均 SNR / 平均速率 / 平均穿墙数 / LoS 占比”。链路对比演示（`POST /api/v1/link-compare`，`corridor_lab`）：同一对点位（ugv_01 (20.5, 8.9) / ugv_02 (25.0, 8.9)，隔走廊南侧临时箱，顶高 1.05 m），杆高 0.8 m vs 2.2 m 各跑一次定点采集，摘要并排给 Δ路损 / ΔSNR（约 15 dB）；Δ速率 = 0 是预期（两次都撞 100 Mbps 封顶）。MQTT 桥接在 `ugv_01` 节点下 1 秒上报链路 4 指标（`path_loss_db`、`snr_db`、`rate_mbps`、`link_grade_code`，优=2/中=1/差=0），仅当双车对准快照存在时才发。
* **伸缩杆（仿真参数，按杨博目标值，厂家回复后再校准）**：四级套接伸缩杆（`0.8–2.5 m`），升降速度 `0.2 m/s`（河南杨博多螺杆伸缩杆目标区间 0.1–0.3 m/s 的中值，假设值）；`0.8→2.2 m` 约 7 秒。一次完整对准 + 升杆约 7–10 秒，只转云台不对杆的纯对准仍是 2–4 秒。移动互锁（车走时杆 ≤0.9 m）、软件限位 + 硬件限位、急停保留。
* **2 分钟演示（`corridor_lab`、1× 倍速）**：0:00–0:20 开阔处对准变绿满格 → 0:20–0:50 移到 1.05 m 走廊临时箱后变 NLoS、路损上升（穿墙 +15 dB，另有距离变化）、SNR 下降、等级由“优”变“中”，速率撞 100 Mbps 封顶不动（速率已封顶，看 SNR） → 0:50–1:20 杆从 0.8 m 升到 2.2 m（约 7 秒）、LoS 翻回、路损 / SNR 回升、等级回“优” → 1:20–2:00 跑一次定点采集，运行记录里出 LoS 占比、平均 SNR / 平均速率 / 香农理论值（未封顶）、CSV 可导出。演示结束采集完成后杆自动回落到 0.8 m（DualCollect 既有行为），画面回到低杆 NLoS，属正常收尾状态。
* **60 Hz 流畅渲染**：20 Hz WebSocket 遥测写入 ref，60 Hz 渲染循环内对位姿与最短角度差 `yaw` 平滑插值，配合固定容量轨迹缓冲、车轮自转、四足步态动画与柔和接触阴影。
* **工业级低模细节**：
  * `ugv_01`：低重心四轮底盘、斜切车头、包覆式轮罩、四级套接伸缩杆（`0.8–2.5 m`）与光电云台（`-180°~180°`）。
  * `ugv_02`：与 `ugv_01` 同款 UMR 底盘、四级套接伸缩杆（`0.8–2.5 m`）与光电云台（`-180°~180°`），正式虚拟终端（不对应新增真机采购），与 `ugv_01` 组成双车天线链路对端。
  * `dog_01`：收窄中段石墨骨架、暖黄斜面外壳、顶置雷达与 X 型四足折腿（支持 `STAND / WALK / CROUCH / CLIMB_STAIRS / TILT_15` 精确接地运动学）。

### 2. 四套可一键切换 Scene JSON 场景
| 场景 ID | 场景名称 | 地形与演示亮点 |
| :--- | :--- | :--- |
| `corridor_lab` | 科研楼标准走廊 | 40×15 m 走廊、玻璃门、立柱、充电桩与仅机器狗可进的狭窄设备间（`NARROW_PASS`） |
| `stairwell_2f` | 多层楼梯间与连廊 | 1F (`0.0m`) → 折返楼梯 + 半层平台 (`1.8m`) → 2F (`3.6m`)，展示跨楼层爬梯与异构拒单 |
| `campus_mixed` | 室外园区混合地形 | 60×40 m 硬化主干道环线、中心广场与草坪/土路（`GRASS_GRAVEL`），支持抄近路对比 |
| `hybrid_building` | 室内外一体化综合场景 | 1F 大厅 (`1.2m`) → 左侧无障碍坡道（双终端）+ 右侧台阶（仅狗）→ 室外前广场 (`0.0m`) |

### 3. 单机任务、车狗协同与异常注入
* **6 类单机任务**：
  * `ugv_01`：`WAYPOINT_DWELL`（多点停泊升杆）、`ROUTE_PATROL`（循环巡检）、`AUTO_CHARGE`（低电返航充电，双机并排独立停靠不重叠）。
  * `ugv_02`：与 `ugv_01` 同为机器车，单机任务相同（`WAYPOINT_DWELL` / `ROUTE_PATROL` / `AUTO_CHARGE`），并与 `ugv_01` 组成双车天线链路对比对端。
  * `dog_01`：`TERRAIN_REACH`（跨地形/跨楼层到达）、`AVOIDANCE_PATROL`（动态避障巡检）、`POSTURE_DEMO`（站立/匍匐/前倾 15° 演示返航）。
* **2 类车狗协同模式**：
  * `RELAY_HANDOFF`（跨地形接力协同）：`ugv_01` 驶至平地交接点升杆 2.2 m 中继 → 触发 `HANDOFF_READY` → `dog_01` 爬楼/越障打卡并返航，全程云台 20 Hz 跟踪对准，3D 画面显示动态虚线光束与实时距离浮标。
  * `ESCORT_TRACK`（动态定距跟随 + 云台自动对准）：`dog_01` 领航、`ugv_01` 动态调速保持期望间距（`3.0–12.0 m`），低于 `2.5 m` 自动停等防碰撞，云台全程实时瞄准。
* **3 项异常注入**：投放/清除临时障碍物（绕行或 `PATH_BLOCKED` 停障，移除后自动恢复）、模拟低电量 18% 自动返航充电、模拟定位丢失报错（`ERROR`）与人工恢复。
* **演示级交互面板**：全中文状态徽章、3 标签页分层（默认「双车通信」/「演示与任务」/「手动与测试」）、底部状态栏（仅协同 / 演示 / 采集 / 任务进行时出现；返航充电在「手动与测试」→ 终端详情卡片里）、右侧一键收起全屏 3D 及底部折叠式离散事件日志（默认收起，点标题条展开；上限 200 条防刷屏；日志 JSON 默认只留摘要，点“详情”才展开）。顶栏倍速默认只留 1×，2×/5× 收到“更多倍速”里；切到 2×/5× 时顶栏出现黄色提示“时延数字不作数”。

---

## 目录结构

```text
vts-v1/
├── start.ps1                          # Windows 一键启动脚本（自动建依赖、构建前端并单端口启动）
├── README.md
├── .gitignore
├── backend/
│   ├── link_config.json               # 链路模型参数（全部假设值，见第 1 节）
│   ├── requirements.txt               # fastapi, uvicorn[standard], pydantic, paho-mqtt
│   ├── main.py                        # FastAPI 入口、REST 接口、20 Hz WS 推送、静态前端托管
│   ├── models.py                      # 通用遥测、单机/协同任务、控制指令与事件模型
│   ├── run_history.py                 # 运行记录、采样存储、CSV 导出与采集汇总
│   ├── adapter/
│   │   ├── platform_adapter.py        # PlatformAdapter 抽象适配层与默认实现
│   │   └── platform_v2_mqtt.py        # platform/v2 MQTT 协议状态机与 Paho-MQTT 桥接器
│   ├── engine/
│   │   ├── antenna_alignment.py       # 双车天线几何对准、数墙（按足迹去重）与 LoS/NLoS 判断
│   │   ├── link_model.py              # 链路模型：路损 / SNR / 可达速率（理论上限）/ 等级，纯函数可单测
│   │   ├── link_compare.py            # 链路对比演示编排：同一对点位，杆高 0.8 m vs 2.2 m 各跑一次定点采集
│   │   ├── scene_loader.py            # Scene JSON 加载、多层语义栅格化与标高查询
│   │   ├── pathfinder.py              # 地形感知多层 A* 寻路与动态障碍阻塞检测
│   │   ├── terminal.py                # ugv_01 / ugv_02 / dog_01 状态机、运动学与电量模型
│   │   ├── coordinator.py             # 车狗协同协调器（RELAY_HANDOFF / ESCORT_TRACK）
│   │   ├── dual_collect.py            # 双车定点 / 移动采集（采样含路损 / SNR / 速率）
│   │   ├── dual_align_demo.py         # 双车动态对准演示（高低杆位 + 移动跟踪）
│   │   └── simulator.py               # 20 Hz 仿真引擎、倍速控制、场景切换与异常注入
│   ├── scenes/                        # 4 套独立 Scene JSON 场景描述文件
│   └── tests/
│       ├── test_simulation.py         # 核心仿真、4 场景、异构拒单、异常与协同回归测试、对准耗时 4 项 (22 项)
│       ├── test_collection_runs.py    # 双车采集、双车对准演示、链路对比演示、历史记录与 CSV 回归测试 (3 项 + 对比演示 1 项)
│       ├── test_link_model.py         # 链路模型单元测试：对准 10 m LoS / 遮挡 30 m NLoS / 对准误差 10° / 数墙 2 堵 23 dB / 4 堵封顶 30 dB (9 项)
│       ├── test_antenna_alignment.py  # 数墙单元测试：观测窗/玻璃隔断计 1 堵、两堵独立墙计 2 堵、动态障碍物、冻结点位、楼梯间回归 (7 项)
│       ├── test_mqtt_link_metrics.py  # MQTT 链路 4 指标测试：仅 ugv_01、有对准快照时 1 s 上报，关闭后停发 (3 项)
│       └── test_platform_v2.py        # platform/v2 官方 Schema 与生命周期离线测试 (6 项，只在联调环境跑)
└── frontend/
    ├── package.json
    ├── vite.config.js
    ├── index.html
    └── src/
        ├── App.jsx                    # 默认视角 OBSERVE（跟随 ugv_01）
        ├── styles.css
        ├── api/client.js
        ├── components/                # TopBar, ControlPanel, CollectionPanel, RunHistory, LogDrawer
        └── scene3d/                   # SceneViewport, sceneBuilder, robotModels, observeCamera
```

---

## 快速启动

### 双平台联动启停（Windows）

将便携版上位调度平台放在 `vts-v1` 的同级目录。

- 双击 `Start-Platforms.cmd`，启动上位平台（8791）、本地 MQTT（18883）和仿真平台（8000）。脚本等待三个虚拟终端在上位平台上线。
- 双击 `Stop-Platforms.cmd` 关闭联动实例。上位平台先收尾，仿真在此期间保持连接。
- 上位平台在其他位置时，可运行 `.\platforms.ps1 Start -UpperRoot "D:\你的上位平台目录"`。运行日志在 `runtime/linked-platforms/`。
- 从旧入口切换时，先用原入口关闭已有进程。`desktop-control.ps1` 仍可独立启停仿真。

### 方式 1：Windows 一键单端口启动（推荐）
环境要求：Python 3.10+、Node.js 18+。
```powershell
.\start.ps1
```
启动后访问：
* **3D 仿真控制台**：`http://localhost:8000`
* **Swagger API 文档**：`http://localhost:8000/docs`

### 方式 2：接入上位 `platform/v2` MQTT 平台启动
向平台部署方获取 MQTT Broker 地址与节点 ID 后：
```powershell
.\start.ps1 -PlatformBroker "192.168.x.x:1883" -PlatformNodeId "virtual-robot-node-01"
```
可选参数：`-PlatformUsername`、`-PlatformPassword`、`-RebuildFrontend`、`-Port 8000`。  
连接状态查询：`GET http://localhost:8000/api/v1/platform-v2/status`。

### 方式 3：前后端分离开发模式
```powershell
# 终端 1：后端
$env:PYTHONPATH = "$PWD;$PWD\.venv\Lib\site-packages"
python -m uvicorn backend.main:app --reload --port 8000

# 终端 2：前端（访问 http://localhost:5173）
cd frontend
npm install
npm run dev
```

---

## 运行自动化测试

```powershell
$env:PYTHONPATH = "$PWD;$PWD\.venv\Lib\site-packages"
python backend\tests\test_simulation.py
python backend\tests\test_collection_runs.py
python backend\tests\test_link_model.py
python backend\tests\test_antenna_alignment.py
python backend\tests\test_mqtt_link_metrics.py
python backend\tests\test_platform_v2.py
```

`test_platform_v2.py` 只在双平台联调环境跑：它校验报文是否符合上位平台的官方契约，需要仓库外的合同文件（`platform-v2-api/contracts/endpoint-v2.schema.json` 与 `endpoint-v2.examples.json`，放在本仓库的父目录，与 `virtual-terminal-sim-v1` 同级）。没有这两个文件时，它打印缺失清单并以 SKIP 退出，不伪造合同文件、不编假 schema。`jsonschema`（校验用）已装在 `.venv` 里。

---

## 4 场景与异常自测清单

| 序号 | 测试项 | 操作步骤 | 预期结果 |
| :--- | :--- | :--- | :--- |
| 1 | `corridor_lab` 定距跟随协同 | 切至「演示与任务」页，点击「5.0m 定距跟随 + 云台自动对准」 | `dog_01` 领航、`ugv_01` 定距跟进，3D 显示青蓝光束与距离浮标，云台实时对准 |
| 2 | `corridor_lab` 异构地形拒单 | 点击「测试机器车进窄间拒单」 | 返回 `422 UNREACHABLE_TERRAIN`，弹出红色横幅并写入日志 |
| 3 | `stairwell_2f` 跨楼接力协同 | 切至 `stairwell_2f`，点击「车狗跨楼层接力协同」 | `ugv_01` 至楼梯口升杆 `2.2 m` 上报 `HANDOFF_READY`，`dog_01` 爬至 2F (`3.6 m`) 打卡返航 |
| 4 | `stairwell_2f` 2D 分层选点 | 切至 `2D 俯视`，切换 `1F / 2F` 后开启地图选点 | 仅显示对应楼层，航点精准标注楼层不误触 |
| 5 | `campus_mixed` 混合地形 | 运行主干道巡检与跨草坪接力 | `ugv_01` 沿硬化路行驶，`dog_01` 斜穿草坪抄近路 |
| 6 | `hybrid_building` 坡道与台阶 | 同屏下发机器车坡道与机器狗台阶模板 | 车绕左侧无障碍坡道、狗下右侧台阶穿绿化带 |
| 7 | 异常注入：障碍 / 低电 / 定位丢失 | 切至「手动与测试」页，在「异常测试」分组分别触发 3 项故障 | 障碍绕行/停障移除自动恢复；低电 18% 并排返航充电不重叠；定位丢失进 `ERROR` 可人工恢复 |
