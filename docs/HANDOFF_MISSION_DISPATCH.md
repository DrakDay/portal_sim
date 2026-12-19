# 交接：机器狗派出（mission dispatch）端到端跑通

状态：**未跑通**。2026-12-18 晚在 Isaac 实测，连续撞到 5 个失败点，前 3 个已修，**后 2 个未修，是设计冲突**。

本文件只讲派狗这一条路径。其余状态见 `docs/FUSION_STATE.md`。

---

## 一句话

机器狗从界面派出（`POST /api/control {"cmd":"mission"}`）这条路径，从 2026-12-17 写下到现在，
**从未端到端执行成功过**。所有单元测试绿（653 项通过、7 跳过，实测），因为这条路径上的每一行都只在真正派狗时才执行，
而派狗需要 Isaac + GPU。

---

## 已修（已验证，但只验证到"不再报这个错"）

修的是名字错误，不是逻辑。每个都要重启仿真器（约 2 分钟）才发现下一个。

| # | 错误 | 位置 | 修法 |
|---|---|---|---|
| 1 | `'Config' object has no attribute 'root'` | `sim/liveview/session.py` `ctx_for_robot` | `config.resources.repo` |
| 2 | 同上，第二处 | `sim/liveview/mission_phase.py:118` | 同上 |
| 3 | `'LiveSession' object has no attribute 'paths'` | `mission_phase.py:128` | `s.cap.paths.robot` |

为防止同类问题再溜过去，新增 `tests/unit/sim/liveview/`（9 项，全绿）：

* `test_robot_context_names.py` — 扫描 `sim/ tools/ backend/` 里所有 `<x>.config.<名字>`，
  对照真实 `Config` 的字段。不能导入这些模块（需要 Isaac），所以走 AST。
* `test_mission_session_names.py` — 把 `mission_phase.py` 向 session 要的每个名字，
  和 `LiveSession` 实际提供的（赋值 + 方法 + property）对照。

这两个测试**只能抓名字不存在**，抓不了类型错误。类型错误仍然只有真跑才知道。

---

## 未修 ①：方案 D 的设计冲突（核心问题）

**错误**：`RuntimeError: The physics dt cannot be set while the simulation is running/playing`
（`mission_phase.py:132` `SimulationManager.set_physics_dt(physics_dt)`）

**两个约束直接打架：**

1. **PhysicsScene 不能在采集时留在场上。** 有它在，PhysX 会在每次 `app.update()` 里走 8 个子步，
   把渲染延迟探针挤出整数 update 网格，于是**每一趟采集都失败**（2026-12-18 实测，
   `probe lags [0.25, 0.25] not on the update grid`）。这就是当初选**方案 D**（把建物理推迟到派狗时）的原因。
2. **但派狗发生在采集之后，这时时间轴不是 stop 而是 pause**（`session.py:616` `_write_pass` 只 pause）。
   PhysX 把 paused 也算作 "running/playing"，所以 `set_physics_dt` 被拒。

也就是说方案 D 把建物理挪到了一个**不允许设 dt** 的时刻。这是设计缺陷，不是笔误。

**还要注意**：`SimulationManager.set_physics_dt` 是在 `self.runner.spawn()` **之后**调的
（`mission_phase.py:131-132`）。改顺序之前先搞清楚 `spawn()` 是否依赖 dt 已设好。

**候选方向（都没验证过，别当结论）：**

* 派狗时先 `timeline.stop()` → 建物理 + 设 dt → `timeline.play()`。
  **风险**：`stop()` 会把时间轴归零，而 pass 的时间基准（`epoch_origin_ns`）建立在连续时间轴上；
  而且用户明确要求"机器狗走路时所有传感器都在工作"，打断时间轴可能破坏这一点。
* 不用 `SimulationManager.set_physics_dt`，只靠 USD 里的 `PhysxSceneAPI.timeStepsPerSecond`
  （`physics_stage.py:123` 已经写了）。**要先测**这样策略能不能正常走——
  12-17 的记录说策略控制器时钟必须和 PhysX 对齐，否则机器狗不走。
* 回到"物理一直在场上"，另想办法让渲染延迟探针容忍 PhysX 子步。
  12-18 测过"停用 PhysicsScene prim"——**会让物理张量视图失效**，此路不通。

**这一步需要和用户确认方向**，不要自己选。

---

## 未修 ②：派狗失败后 PhysicsScene 留在场上，污染后续采集

`MissionPhase.close()`（`mission_phase.py`）只注销物理回调、关闭 capture 和 runner，
**不拆 PhysicsScene，也不移除房间碰撞体**。

更糟的是：`start()` 抛异常时**根本不会调 `close()`**——异常直接传到控制命令处理那里。

**实测后果**（2026-12-18）：进程 `live_20261218_181054` 里，一次派狗在建完物理之后才失败
（物理张量那次），之后那个进程里**每一趟采集都废**：

```
pass_20261218_181145  →  render latency probe inconsistent;  scans kept {'lidar_left': 0, 'lidar_right': 0}
```

对照证据（5 个仿真器进程的日志）：

| 进程 | 派狗死在哪 | 建了物理？ | 探针故障次数 |
|---|---|---|---|
| 180036 | `config.root` | 否 | 0 |
| 180536 | `config.root` | 否 | 0 |
| 180901 | `s.paths` | 否 | 0 |
| **181054** | **物理张量未初始化（建完物理之后）** | **是** | **4** |
| 181413 | `physics dt` | 否（设 dt 在建之后） | 0 |

只有建了物理的那个进程坏掉。因果清楚。

**修的时候**：`start()` 要包 try/except，失败时拆掉已经建出来的东西；或者把建物理做成可回滚的。

---

## 未修 ③：从 idle 直接派狗必然失败

**错误**：`AssertionError: Instance's physics tensor entity is not valid. Play the simulation/timeline to re-initialize it`

时间轴从没播放过时，物理张量视图没初始化。必须**先跑过至少一趟采集**才能派狗。

前端的派狗按钮在 idle 状态下是可点的（`frontend/pages/robot_page.js`），所以用户点了就会撞上这个。
要么禁用按钮，要么在 `_start_mission` 里先把时间轴推起来。

---

## 本次已完成、已提交的部分（`cd599a4`）

这部分**代码写完了，测试绿，但同样没有 Isaac 实测**，因为派狗就没跑通过。

用户的要求原话：**"机器狗走路的时候，all the sensor need to working"**，以及录制位置 **"并进同一个 pass_ 目录"**。

* `_step_mission` 改用 `cap.timed_update(self.app.update)`，不再是裸 `app.update()`。
  之前采集挂在 `timed_update` 上，所以**整个任务期间九路仪器全是停的**，五个相机也在内。
* `_LiveCapture.mission_mode` 标志：任务没有 plan window（机器狗走到状态机结束，时长事先不知道），
  所以 `capturing` 期间每一圈扫描都算任务的。
* `MissionPhase` 每个 update 从**机器狗自己的关节体**（不是 truth）采 `(t, x, y, z, yaw)`，
  时间戳打在**采集时钟**（timeline 减 `cap.origin_ns`）上——不是 `sim_t`，两者零点差一个扫描周期。
* `body_pose_at(times)` 把样本插值到**每条射线自己的时刻**（航向先 unwrap）。
  一圈扫描的射线跨一个扫描周期，狗一直在走，用一个位姿会把回波抹成一条线。
  第一条样本之前返回**坞站位姿**（三角形采集时的那个），不是单位阵。
* `_mission_raycast()` 任务开始时重建求交器，狗的 13 个视觉网格当**带位姿的刚体**而不是静态几何。

**已验证的一点**（Isaac 日志，干净进程）：
```
3DGS returns re-cast against 343536 static + 12892 cart triangles (41 static prims, 13 of them the robot)
```
狗的 13 个网格确实进了雷达几何——但这是它**停在坞站**时的静态情形。
**走路时雷达能否打到它，完全没有实测。**

---

## 怎么复现

```powershell
$env:PORTAL_SIM_ENV = 'robot'          # 机器狗默认关闭，这个 overlay 打开它
& "$env:ISAAC_SIM_DIR\python.bat" -m backend --live --background pass_0004
```

然后（后端在 127.0.0.1:8780）：

```bash
curl -X POST http://127.0.0.1:8780/api/sim     -H 'Content-Type: application/json' -d '{"action":"start","options":{}}'
# 等 sim_connected: true，约 30 s
curl -X POST http://127.0.0.1:8780/api/control -H 'Content-Type: application/json' -d '{"cmd":"start","args":{"save":true}}'
# 等日志出现 "epoch 1: ... completed"，约 75 s
curl -X POST http://127.0.0.1:8780/api/control -H 'Content-Type: application/json' -d '{"cmd":"mission","args":{"save":true}}'
```

日志在 `runs/sim_live_logs/live_<时间戳>.log`，`/api/sim` 的返回里有路径。

**每改一次代码都要重启仿真器**（`{"action":"stop"}` 然后 `start`），约 2 分钟一轮。
这是这件事最大的时间成本——改之前尽量把能静态查的都查掉。

---

## 跑完要验证什么

派狗真正走通之后，**这两件事都还没有任何实测证据**：

1. 任务期间九路仪器是否真的在录 —— 查 `runs/<pass_id>/robot/mission_*/` 下的流，
   应该有 lidar_left、lidar_right、3 路 RGB、2 路热像。
2. 雷达回波是否真的落在**走动中**的机器狗身上 —— 查 truth 标签里命中机器狗 prim 的回波数。
   参考：12-18 早些时候狗**停在坞站**时测得 2 849 条回波 / 134 圈。

还有个未决项：热像目前全平 20.0 °C（`capture.pass.defects` 为空，没注入缺陷）。

---

## 测试

```powershell
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests          # 全套
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests/unit/sim -t .
```

本次相关：`tests/unit/sim/liveview/`（9）、`tests/unit/sim/acquisition/test_mission_pose_track.py`（9）、
`test_posed_body.py`（10）、`test_lidar_returns.py` 新增 3 项。

用户要求：**平时只跑相关模块的测试**，偶尔跑全套。
