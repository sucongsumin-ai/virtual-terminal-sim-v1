# 虚拟多终端仿真系统（VTS-V1）

轻量级 **Web 2D/3D 异构多终端仿真与协同调度平台**，包含 1 台虚拟巡检机器车（`ugv_01`）与 1 台虚拟四足机器狗（`dog_01`）。采用 **React + Vite + Three.js** 前端与 **Python FastAPI + WebSocket** 后端，内置 4 套真实感建筑/园区场景、多层地形感知 A* 寻路、6 类单机任务、2 类车狗协同模式与符合 `platform/v2` 协议的 MQTT 上位平台适配层。

---

## 核心特性

### 1. 明亮建筑沙盘与工业样机 3D 模型
* **多视角一键切换**：支持 `2D 俯视调度视图`（`stairwell_2f` 自动按 1F/2F 分层防误触）、`3D 建筑沙盘视图`（1.2 m 剖切矮墙 / 全高墙切换、全景 / 聚焦 UGV / 聚焦 DOG / 柔和跟随）及 `第一视角 (FPV)`。
* **60 Hz 流畅渲染**：15 Hz WebSocket 遥测写入 ref，60 Hz 渲染循环内对位姿与最短角度差 `yaw` 平滑插值，配合固定容量轨迹缓冲、车轮自转、四足步态动画与柔和接触阴影。
* **工业级低模细节**：
  * `ugv_01`：低重心四轮底盘、斜切车头、包覆式轮罩、三级套接伸缩杆（`0.8–2.5 m`）与光电云台（`-180°~180°`）。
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
  * `dog_01`：`TERRAIN_REACH`（跨地形/跨楼层到达）、`AVOIDANCE_PATROL`（动态避障巡检）、`POSTURE_DEMO`（站立/匍匐/前倾 15° 演示返航）。
* **2 类车狗协同模式**：
  * `RELAY_HANDOFF`（跨地形接力协同）：`ugv_01` 驶至平地交接点升杆 2.2 m 中继 → 触发 `HANDOFF_READY` → `dog_01` 爬楼/越障打卡并返航，全程云台 20 Hz 跟踪对准，3D 画面显示动态虚线光束与实时距离浮标。
  * `ESCORT_TRACK`（动态定距跟随 + 云台自动对准）：`dog_01` 领航、`ugv_01` 动态调速保持期望间距（`3.0–12.0 m`），低于 `2.5 m` 自动停等防碰撞，云台全程实时瞄准。
* **3 项异常注入**：投放/清除临时障碍物（绕行或 `PATH_BLOCKED` 停障，移除后自动恢复）、模拟低电量 18% 自动返航充电、模拟定位丢失报错（`ERROR`）与人工恢复。
* **演示级交互面板**：全中文状态徽章、3 标签页分层（默认「一键演示」/ 三步向导「自定义任务」含地图选点开关 /「异常测试」）、底部固定快捷控制条、右侧一键收起全屏 3D 及底部折叠式离散事件日志（上限 200 条防刷屏）。

---

## 目录结构

```text
vts-v1/
├── start.ps1                          # Windows 一键启动脚本（自动建依赖、构建前端并单端口启动）
├── README.md
├── .gitignore
├── backend/
│   ├── requirements.txt               # fastapi, uvicorn[standard], pydantic, paho-mqtt
│   ├── main.py                        # FastAPI 入口、REST 接口、15 Hz WS 推送、静态前端托管
│   ├── models.py                      # 通用遥测、单机/协同任务、控制指令与事件模型
│   ├── adapter/
│   │   ├── platform_adapter.py        # PlatformAdapter 抽象适配层与默认实现
│   │   └── platform_v2_mqtt.py        # platform/v2 MQTT 协议状态机与 Paho-MQTT 桥接器
│   ├── engine/
│   │   ├── scene_loader.py            # Scene JSON 加载、多层语义栅格化与标高查询
│   │   ├── pathfinder.py              # 地形感知多层 A* 寻路与动态障碍阻塞检测
│   │   ├── terminal.py                # ugv_01 / dog_01 状态机、运动学与电量模型
│   │   ├── coordinator.py             # 车狗协同协调器（RELAY_HANDOFF / ESCORT_TRACK）
│   │   └── simulator.py               # 20 Hz 仿真引擎、倍速控制、场景切换与异常注入
│   ├── scenes/                        # 4 套独立 Scene JSON 场景描述文件
│   └── tests/
│       ├── test_simulation.py         # 核心仿真、4 场景、异构拒单、异常与协同回归测试 (8 套件)
│       └── test_platform_v2.py        # platform/v2 官方 Schema 与生命周期离线测试 (4 套件)
└── frontend/
    ├── package.json
    ├── vite.config.js
    ├── index.html
    └── src/
        ├── App.jsx
        ├── styles.css
        ├── api/client.js
        ├── components/                # TopBar, ControlPanel, LogDrawer
        └── scene3d/                   # SceneViewport, sceneBuilder, robotModels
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
python backend\tests\test_platform_v2.py
```

---

## 4 场景与异常自测清单

| 序号 | 测试项 | 操作步骤 | 预期结果 |
| :--- | :--- | :--- | :--- |
| 1 | `corridor_lab` 定距跟随协同 | 默认页点击「5.0m 定距跟随 + 云台自动对准」 | `dog_01` 领航、`ugv_01` 定距跟进，3D 显示青蓝光束与距离浮标，云台实时对准 |
| 2 | `corridor_lab` 异构地形拒单 | 点击「测试机器车进窄间拒单」 | 返回 `422 UNREACHABLE_TERRAIN`，弹出红色横幅并写入日志 |
| 3 | `stairwell_2f` 跨楼接力协同 | 切至 `stairwell_2f`，点击「车狗跨楼层接力协同」 | `ugv_01` 至楼梯口升杆 `2.2 m` 上报 `HANDOFF_READY`，`dog_01` 爬至 2F (`3.6 m`) 打卡返航 |
| 4 | `stairwell_2f` 2D 分层选点 | 切至 `2D 俯视`，切换 `1F / 2F` 后开启地图选点 | 仅显示对应楼层，航点精准标注楼层不误触 |
| 5 | `campus_mixed` 混合地形 | 运行主干道巡检与跨草坪接力 | `ugv_01` 沿硬化路行驶，`dog_01` 斜穿草坪抄近路 |
| 6 | `hybrid_building` 坡道与台阶 | 同屏下发机器车坡道与机器狗台阶模板 | 车绕左侧无障碍坡道、狗下右侧台阶穿绿化带 |
| 7 | 异常注入：障碍 / 低电 / 定位丢失 | 切至「异常测试」分别触发 3 项故障 | 障碍绕行/停障移除自动恢复；低电 18% 并排返航充电不重叠；定位丢失进 `ERROR` 可人工恢复 |
