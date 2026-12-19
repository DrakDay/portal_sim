# Fusion session log | Rail Cart Inspection Portal

Dated record of what each session did: commands, numbers, review rounds. Append only; newest entry first.
This is not the current status — read [FUSION_STATE.md](FUSION_STATE.md) for that. Every entry below describes the
state on the day it was written, and later work has superseded much of it.

The Revision 5 front matter of 2026-12-11 (a "start here" section, a migration checklist, a Viewer delivery table
and a handoff template) was removed on 2026-12-17: every item in it had been overtaken by the work recorded below,
and the routing it described now lives in [AGENTS.md](../AGENTS.md). Its two open backlog items moved to
FUSION_STATE "待办".

## Session log

### 2026-12-18（当日第四次）— R4 PTZ 载荷：拍照真的出图（本地 `main`，未提交）

机器狗的「拍照」此前只记位姿、不产生任何图像：配置里的 pan/tilt/zoom 一路流到 `mission.json`，
全项目没有消费方。现在两个巡检点各出一张 4K RGB + 一张 16 位 640×512 辐射热像。

- **新增** `sim/scene_builder/robot/payload.py`（云台相机的放置与瞄准）、
  `sim/scene_builder/robot/capture.py`（读帧与落盘）、`portal_core/robot/aiming.py`（**纯**，云台补偿）。
  热像走**现有** `synth/thermal.py`（用户 2026-12-18 选择）：与门架那两台 A70 同一套部件温度与发射率，
  热轴承对机器狗显热，是因为它对门架也显热，不是第二个模型说了算。温度仍是占位值，这条警告对两者都成立。
- **用户选择「只拍两张」而非连续出帧**（2026-12-18，理由「不然数据太大了」）：4K 每帧是每次任务几个 GB。
  为 VLM 留的是**相机每帧跟随机器狗**（位姿每次 observe 都更新），只有渲染按拍照点触发。

**四个缺陷，每个都只有实跑才暴露，没有一个是靠读代码发现的：**

1. **相机装在机器狗身体内部。** `mount_xyz_m` 我填的占位 `(0.25, 0, 0.17)` 落在躯干里（前缘在 +0.444，
   它在后面 0.19 m），近裁剪 0.01 m，于是渲染出的是外壳内表面——一片均匀浅色，看着像白墙。
   根因是我拿 `body_size_xyz_m: [1.10, 0.50, 0.70]` 推的安装点，而那是**净空检查的保守近似**。
   [MEASURED `wip/explore/measure_spot.py`] Spot 躯干实测只有 **0.873 × 0.244 × 0.200 m**
   （x −0.429…+0.444、y ±0.122、z −0.105…+0.095），体积是那个近似的四分之一不到。
   实测值写进 `robot.trunk_bounds_m`，并加校验：安装点落在躯干内直接拒绝。
2. **拍照把物理搞死。** 用了 `rep.orchestrator.step()`——它接管帧循环，与正在播放的时间轴冲突。
   症状极具迷惑性：`policy_failure` 为 None、未跌倒，但机器狗冻在 wp_1 原地，任务空转到超时，
   **16 570 次更新只有 2 960 个物理步**。全项目只有 `preview.py` 用这个函数，而那是静态场景、时间轴停着；
   九路仪器全部走 render product + annotator 由 `app.update()` 驱动。改成同样做法后物理步恢复 10 176 / 1 266（正确的 8:1）。
   与 R5「策略必须从物理回调推进」是同一类错误。
3. **位姿被应用了两次 / 又继承了过期位姿。** 云台先挂在 `/World/Robot/payload` 下又写世界变换，
   实测相机落在 (1.091, 2.764) 而非 (−0.942, 1.753)，差 **2.3 m**。改成「写机体系」后更糟——
   PhysX 在 GPU 管线把位姿写进 Fabric **不回写 USD xform**（2026-12-17 R5 已记录），
   所以 `/World/Robot` 永远停在生成位姿（dock），挂在它下面的东西被拖回 dock，拍出来是远处的门和墙。
   最终方案：云台是机器狗的**兄弟节点**（`/World/RobotPayload`），按实测位姿写世界变换。
4. **步态偏航误差吃掉整个视场。** 实测九次运行的偏航误差为
   +12.4 / +12.7 / +13.0 / +14.0 / +19.7 / +19.8 / +19.9 / +20.2 / +26.8 度——**不是固定偏置**（用户指出这点）。
   而 zoom 2.0 的半视场只有 17.2°，所以第一次能跑通的 R4 两张图偏轴 17.6° 与 23.3°，全部脱靶。
   放大视场要牺牲变焦且只能覆盖「迄今见过的」误差；改为**云台 pan 补偿**：拍照当下读机器狗自己的朝向，
   转过去。误差不固定正是它能工作的前提——不预测，只测量再补。
   补偿上限取 `arrive_yaw_tolerance_deg` = 20°（用户 2026-12-18 定），与到达判定一致：
   超出这个值任务本来就会判超时跳过该点。

**另外两件：**

- **小车根本没被摆到停车位。** 任务脚本从不设置小车 Xform 的 x，场景里它停在门架（x=0），
  而巡检点与 PTZ 角度全是按 `capture.pass.x_end = −0.8` 解出来的——相机对着离目标 0.8 m 的地方。
  机器狗是**过车之后**才派出的，所以现在按 `x_end` 停好。（途中还修了一个路径拼接错误：
  场景引用在 `/World/Scene` 下，其 `/World/Cart` 合成为 `/World/Scene/Cart`，不是两段直接相接。）
- **[USER] wp_2 必须一帧看到两个车轮。** 原机位距车 1.12 m，轮距 0.760 m 的四角最远偏轴 43°，
  zoom 2.0 半视场 17.2°，画面里只有车体和一个轮子；在那个距离全装下需要 hfov 96°（zoom 0.72），
  低于镜头 1× 基准，物理上做不到。在实测可站栅格上穷举「朝向在轨道轴 ±10° 内且两轮全进画面」的机位，
  最优解是**后退 0.3 m**：`(−2.675, −0.025)`、zoom **1.24**（hfov 55.6°、半视场 27.8° > 最远偏轴 24.8°）、
  GSD 0.38 mm/px。退得更远画质更好，但那些解都变成侧视（yaw ≈ −90°）、与 wp_1 重复，失去正视的意义。
  实跑确认：两个车轮、整根车轴、车体与门架立柱同框。

- **实跑结果**（仿真，RTX 5080）：两点全部拍到、未跌倒，位置误差 wp_1 **0.021 m**、wp_2 **0.054 m**，
  偏航 13.0° / 13.5°。产物 `wip/data/robot/captures_r4i/`。
- **测试**：相关模块 44 项通过（新增 aiming 7 项、payload 9 项）；全套 597 项通过、7 跳过。
- **仍未做**：热像目前全平 20.0 °C——`capture.pass.defects` 为空，没有热缺陷可看；
  要验证热像能看出过热轴承，须注入缺陷再跑。任务仍未接进 live epoch（R5 遗留）。


### 2026-12-18（当日第三次）— LiDAR 目标分割取代背景扣除，机器狗寻路（本地 `main`，未提交）

用户两项决定推动本次改动。实现者 Claude，无独立评审轮。

**一、[USER] "它不能把所有在 track 那个 axis 上的东西全当做小车吧？那个是 bug。"**

用户说对了。原判据是**空轨背景扣除**——空轨录制里那儿没东西、现在有，就算小车。这等于假设"会动的只有
小车"。用户进一步明确后面还会加东西（换机器狗、多台、无人机、不确定是什么），所以**不做"已知物体尺寸表"**
（每加一样加一条，正是要消除的维护负担），改为只判"是不是小车"：小车是唯一确知对象，其余一律作为
track 输出、不进小车管线。**加任何新东西都不用改配置。**

- **新增** `fusion/lidar/segmentation.py`：地面分割 → 体素连通聚类（并查集）→ 逐簇判别。
  `fusion/lidar/preprocessing.py` 重写，背景扣除**降级为加速器**（扣掉已知静态点再聚类），不再作判据。
  `process()` 现在返回小车簇，其余簇进 `last_tracks`，由 `online.py` 作为 `tracks` 字段输出；
  原有单目标字段（`bbox_portal`、`v_est`）不变，查看器与既有评估脚本不用改。
- **缺陷 1：地面切面必须取轨面，不是地板。** 实测 pass_0031：车体占 z 0.00…0.28，其下枕木道砟从 −0.34
  一直连到轨面**没有空隙**。按地板（−0.317）切，小车和道床连成一个 1.26 m 的簇，**永远找不到小车**——
  实测按地板切找到的"小车"是 z=1.01 处 100 点的传感器外壳。按轨面（0.0）切两者分开。
- **缺陷 2：只靠尺寸判别不可靠。** 注入一只站在走廊里的四足机器狗，单圈只看得到一个侧面，呈现
  **0.68 × 0.50 × 0.36，完全落在小车包络内**；当时仅靠"点数多者胜"侥幸没选中它——小车再远一点就会输。
  改为**跨圈跟踪 + 按运动判别**：实测小车轨迹 vx 中位 **−0.241 m/s**（真值 −0.250，误差 3.6%），
  机器狗 vx **0.0000 m/s**。机器狗在 68/134 圈被聚出并拒绝，理由是"不沿轨道运动"，不再是点数意外。
- **效果（实测 pass_0031 + 注入机器狗回波）**：

  | | 旧管线 | 新管线 |
  |---|---|---|
  | 干净过车车长 | 0.7564 m | 0.7552 m（差 1.2 mm） |
  | **走廊里站一只机器狗** | **3.2911 m**（狗被融进去） | **0.7555 m**（不受影响） |
  | 每圈耗时 | 13.8 ms | 25.7 ms（预算 100 ms） |

- **据此删除 `validation.py` 里"机器人必须站在融合走廊外"那条规则**——它存在的唯一理由就是这个缺陷，
  把融合的弱点写成了机器人的约束。另两条按实测收窄：`|y| >= 1.280` 与 `y > 0` 原先按 y 一刀切、
  隐含假设轨道铺满房间，现在只在轨道段（新增实测值 `lab_room.measured.track_bed_x: [-1.5, 1.5]`）旁生效。
- `tools/run_fusion.py` 与 `backend/__main__.py` 传给融合的 portal 子集加入 `length_x`（判小车要三维包络）。
  合成点体替身的测试用例显式关闭分割（`tests.fixtures.repository.without_segmentation`）——分割要整扫描，
  稀疏合成体要么聚不出来要么是一坨；这些用例测的是运动与累积，照旧。

**二、[USER] 用 `waypoint_picker.html` 在实测平面图上点选新位置，并问"机器狗没有自动寻路得功能么"**

没有。实测 `command_for` 就是 `dx = 目标 − 当前`，直奔目标，无避障。R5 当时三个点在同一片开阔地上够用。

- **新增** `portal_core/robot/navigation.py`（**纯**，无 Isaac/pxr）：占据栅格 + 圆形膨胀 + A*（八连通、
  octile 启发式、禁止对角穿缝）+ 路径简化。无路径时抛 `NoRouteError` 而不是返回近似直线——
  "走不过去"是调用方必须处理的事实，返回直线等于走进膨胀本要避开的障碍。**20 项单测**。
- **新增** `sim/scene_builder/robot/occupancy.py`（需 pxr）：从**同一份房间资产**（物理也用它）按机器狗
  身高带栅格化建图。**按三角形而非顶点**栅格化：地板 `Cube_001` 只有 8 顶点 6 面，按顶点只标 8 格、整张图是空的。
- **实测结果（膨胀 0.25 + 0.35 = 0.60 m，70% 格子被封）三段路线全部可达**：
  dock→wp_1 2.57 m（无绕行）、wp_1→wp_2 2.95 m（+6%）、wp_2→dock 5.65 m（+8%），共 11.17 m。
  **路线从轨道尽头 x ≈ −1.9 绕过去，根本不穿门架**——我上一轮让用户在"打开 allow_portal_transit"和
  "挪 dock"之间选，**两个都不对**，该做的是寻路。`allow_portal_transit` 那条规则现在只在
  `route_planning: false` 时检查（它判的是直线路径，开启寻路后路径由运行期地图决定）。
- `PhaseKind` 新增 `TRANSIT`：路径拐点，无 `waypoint_id`、不拍照，**到达只判位置不判朝向**
  （拐点是过路的，为一个马上要离开的朝向转身是白费）。
- **Isaac 实跑（GUI，用户可见）**：17 阶段、6 个路径拐点，走完整条任务未跌倒。**精度大幅改善**：

  | | 旧（直线 + 旧点） | 新（寻路 + 用户的点） |
  |---|---|---|
  | wp_1 位置误差 | 0.159 m | **0.021 m** |
  | wp_2 位置误差 | 0.291 m | **0.056 m** |
  | wp_2 偏航误差 | 26.8°（**超 20° 容差**） | **14.0°** |

  21.33 s 仿真 / 105.4 s 墙钟，RTF 0.202，10 240 物理步。记录 `wip/data/robot/mission_routed.json`。
- **配置**：`robot.yaml` 写入用户点选的 dock (1.378, 3.562) 与 wp_1 (−0.818, 2.223)、wp_2 (−2.367, −0.078)，
  PTZ 俯角按新距离重算（−6.4° / −9.1°，旧值 −15.9 是按 y=1.80 算的）。两点相距 **2.774 m**，
  终于大于步态误差 0.35——旧坐标相距 0.20 m，是同一机位拍两次。
- **wp_2 站在轨道中线上（y = −0.078）是对的**，用户说"就是要站在那里"。实测确认：轨道结构沿 x 只占
  −1.5…+1.5，wp_2 在 x = −2.367 已在尽头外的空地，机身覆盖范围内 **0 个障碍**、最近几何 0.972 m、
  地面从 y = −1.5 连到 +2.0 无断口。是我的规则过度一般化，不是用户的点有问题。
- **新增工具**：`wip/explore/export_layout.py`（导出实测平面图）+ `wip/explore/waypoint_picker.html`
  （点选页面：点放点、拖点移动、拖箭头尖端定朝向、可输入精确角度；按 `validation.py` 同一套规则实时校验）。

- **测试**：全套 **597 项通过、7 跳过**（上一条目后 577）。新增 navigation 20 项。
- **下一步**：R4 出图（PTZ 载荷：4K RGB + 640×512 热像 render product）。另：空轨背景基准仍是旧几何录的，
  且 dock 实体模型尚未建——两者都会影响融合，见 FUSION_STATE。

### 2026-12-18（当日第二次）— 统一 mesh 的 Isaac 实跑验证，并修掉资产自带灯光（本地 `main`，未提交）

用户批准跑 Isaac（"跑 Isaac 验证"），并要求带 GUI 一起看。实现者 Claude，无独立评审轮。
环境：Isaac Sim 6.2，`ISAAC_SIM_DIR=E:\App\Isaacsim`，RTX 5080，Warp 1.17.0 / CUDA 12.9。

**结果：迁移在 Isaac 里跑通，但实跑查出一个离线分析看不到的缺陷（资产自带灯光），已修并补测试。**

- **先修实跑入口**：`wip/explore/run_mission.py` 还在用迁移中删掉的三个 API
  （`paths.collision_room()`、`robot.physics.collision_mesh.output`、`paths.collision`），改为
  `room_unified.add_room_unified()` / `add_collision_apis()` 与 `paths.room_unified`，`Ctx` 补 `lab`。
  另把 `sim/scene.py` 顶部已过期的 prim 树注释（`/World/Ground`、`/World/Rails`、`/World/LidarProxy`）改正。
  全仓扫描确认 `sim/`、`portal_core/`、`fusion/`、`tools/` 无残留引用；`wip/explore/` 里另有 14 个一次性
  脚本仍指向已删除的生成器（`build_collision.py`、`voxel_sweep.py`、`standing_room.py` 等），**未改**——
  它们的生成器本身已不存在，属于探索期死工具。

- **1. 场景构建（Kit 内，`sim\scene.py`）**：成功。`[room] unified mesh: assets/lab/room_unified.usdc;
  groups rails 2, portal_frame 5`，相机隐藏 30 个 Gprim、2 盏灯 shadowLink 排除，净空表列出
  Cube_021/023/024/025/026，`envelope intrusions: none`、`sensor housing overlaps: none`。

- **2. 机器狗任务（`run_mission.py --gui --show-background`）**：**走完整条任务，未跌倒**。
  `finished=True`、`outcomes {wp_1: captured, wp_2: captured}`、`policy_failure=None`。
  10.57 s 仿真 / 50.9 s 墙钟，**RTF 0.207**，634 次更新、5 072 物理步。
  **PhysX 开销不但没涨，反而比 R5 基线快**（R5：RTF 0.159）——293 453 面（实际挂上
  `CollisionAPI` 的是 21 个网格共 **292 267** 面，差额是不带面的 Xform）并未成为瓶颈。
  这正是离线算不出、必须实测的那一项，结论与"面数涨 32 倍会拖慢物理"的预期**相反**。
  位置误差 wp_1 **0.159 m**、wp_2 **0.291 m**（容差 0.35）；偏航误差 19.7° / 26.8°（容差 20°，wp_2 超差）。

- **3. 空轨 LiDAR 录制（`sim\capture.py --empty --rgb off`，写 `wip/data/unified/pass_0032`）**：成功。
  `3DGS returns re-cast against 293537 static + 0 cart triangles (28 static prims)`；
  lidar_left 67 圈、115 386…115 592 点/圈，lidar_right 67 圈、111 508…111 830 点/圈，
  两侧 **monotonic True、empty outputs 0、rings without returns []**——即**没有一条线整圈无回波**。
  热像 201/201 帧无丢失。7.75 s 仿真 / 30.3 s 墙钟。

- **缺陷（实跑才暴露）：资产带着两盏自己的灯，污染了本项目标定好的光照。**
  用户在 GUI 里看出来的——"感觉好像是有 shadow"、"车行驶方向的反面感觉是黑黑的"。
  我先假设是没有天花板，**错了**；按实际 stage 查出真因：
  `room_unified.usdc` 内含 `room/Light/Light`（SphereLight，世界坐标 (4.07, 2.55, 5.59)、强度 318.3、
  radius 0.1 —— 高处点光源，投硬阴影）与 `room/env_light`（DomeLight，贴图
  `./textures/color_0C0C0C.exr`，**#0C0C0C 近黑**，把太阳照不到的面整体压暗）。两盏 `active=True`。
  - **为什么 `shadow_excluded_paths` 挡不住**：那条机制是把房间从**本项目灯光**的 `collection:shadowLink`
    里排除；这两盏是房间子树**自己的**灯，不在该机制的作用域内。
  - 我此前记录的"`env_light` 是被 scene.usda 关掉的 DomeLight"只对**源** `scene.usda` 成立；
    迁移只复制了几何 `.usdc`，没有任何东西再去关它。这是我的疏漏。
  - **修复**：`room_unified.deactivate_asset_lights()` 把房间子树内所有带 `UsdLux.LightAPI` 的 prim 置
    `active=False`，由 `add_room_unified()` 调用；`build.py` 打印
    `[room] asset lights switched off: 2 (Light, env_light)`。
    **置为 inactive 而不是删除**：资产是输入，由 stage 声明覆盖，不去改扫描交付的东西（源 `scene.usda`
    也是这么关 env_light 的）。
  - **验证**：重建场景后渲染预览并**逐张看图**——`presentation_overview`、`presentation_trackside`、
    `presentation_portal_closeup` 三张里，mesh 小车（灰车体、红车轮）两侧均匀受光，无暗面、无多余投影。
    重跑任务，stage 上四盏灯的状态逐条打印：本项目 dome 600 / sun 300 `ON`，
    `/World/Scene/RoomUnified` 与 `/World/RoomUnified` 两份副本的 Light / env_light 全部 `off`。
    物理**逐位相同**（位置 6 位小数一致、5 072 物理步一致），确认该修复只影响画面。

- **新增测试** `tests/unit/sim/scene_builder/test_room_unified.py` **5 项**（迁移时该模块一项测试都没有）：
  灯被关掉且能读回、本项目 `/World/Lights` 不受影响、`group_paths` 只返回 Mesh 不返回同名 Xform 包壳、
  组内成员缺失要报错；外加一项**直接打开真资产**断言"恰好 `['Light', 'env_light']` 两盏"——
  将来 Blender 重新导出若增删灯光，这里会失败，而不是等到有人奇怪渲染为什么变了。
  全套 **577 项通过、7 跳过**（迁移后为 572）。

- **另一个发现（既有，非本次引入）：两个巡检点实际是同一个机位。**
  `wp_1` x = −0.707、`wp_2` x = −0.507，相距 **0.20 m**，而步态落点误差约 0.35 m。
  实跑中狗到达 wp_1 于 (−0.759, 1.950)、到达 wp_2 于 (−0.748, 1.963)，**相距 0.017 m**——
  站着没动就同时满足了两点的到达判定，两点都记 `captured`，但等于同一机位拍了两次。
  这是 2026-12-17 调整坐标的后果，不是统一 mesh 带来的。已写入 FUSION_STATE"已知限制"，
  R4 出图前需用户决定：拉开间距，还是接受"一个机位两组 PTZ 参数"。

- **命令**：
  `& "$env:ISAAC_SIM_DIR\python.bat" sim\scene.py`（构建 + 预览渲染）；
  `& "$env:ISAAC_SIM_DIR\python.bat" wip\explore\run_mission.py --gui --show-background --seconds 2400 --out wip\data\robot\mission_unified.json`；
  `& "$env:ISAAC_SIM_DIR\python.bat" sim\capture.py --empty --rgb off --output-root wip/data/unified`。
  产物：`wip/data/robot/mission_unified{,2,3}.json`、`wip/data/unified/pass_0032/`、`preview/final_scene/*.png`。

- **旧资产已删除（同日，用户批准"删掉"）**：`assets/lab/room_lidar_proxy.usdc(.json)`、
  `room_collision.usdc(.json)` 四个文件，共约 6.2 MB。删除前全仓搜索确认无引用：两个 `.json` sidecar
  **在 git 里**（`git rm`），两个 `.usdc` 被 `.gitignore` 的 `assets/lab/*.usdc` 排除、**不在 git 历史里，
  删除不可恢复**——这正是它们由 `sim/scene.py` 从扫描重新生成的那一类文件，而生成它们的
  `lidar_proxy.py` / `collision_mesh.py` 本次迁移中已删除，所以这四个文件无法再被重建。
  因已有统一 mesh 顶替且实跑通过，用户批准删除。
  `tests/unit/sim/scene_builder/test_context.py` 里一处把 `room_lidar_proxy.usdc` 当作任意路径字符串
  （临时目录，不碰真文件）改成 `room_unified.usdc`，避免名字比资产活得久。
  **未动** `assets/source/projectroom/Projectroom_collision.usdc`（13 KB，`lab_room.collision_proxy`
  引用的同事碰撞代理，另一个文件）与 `assets/source/` 其余内容。
  删除后复验：全套 **577 项通过、7 跳过**，`sim\scene.py` 重新构建成功。
- **下一步**：巡检点间距待用户决定（见上）。

### 2026-12-18 — 房间几何迁移到统一 mesh（本地 `main`，未提交）

**用户决定**：改用同事在 Blender 里手工建的一份房间 mesh，**全面清除**原来的分层 prim 和 legacy 兼容表。

- **资产**：`assets/source/projectroom/Projectroom_collision_detailed.usdc`（16.4 MB）复制为
  `assets/lab/room_unified.usdc`，纹理复制到 `assets/lab/textures/color_0C0C0C.exr`（资产内写死 `./textures/`，
  目录名不能改）。`assets/source/` 未改动。21 个网格、293 453 三角面、唯一外部引用已解析，
  `tests/architecture/test_tracked_files.py` 4 项通过。
- **删除的无主文件**（上一轮废弃模块的残留，零引用）：`room_mesh.usdc` 58.7 MB、`room_collider.usdc` 757 KB、
  `test_bed.usdc` 8.1 KB、空目录 `room_mesh_textures/`。
- **迁移前实测**（都在 Isaac 外用 pxr + numpy 做，没跑 Kit）：
  - 机器狗通道（门架坐标 y 1.3…2.6，避开轨道结构）434 个探点，地面是**单一平面** z = −0.3101，
    峰峰起伏 **0.0 mm**；原碰撞 mesh 同样是平的（−0.3170）。与 `portal.ground_z = −0.317` 差 **6.9 mm**，
    用户接受不补偿。
  - 巡检点净空（判据 0.773 m）：dock 0.860、wp_1 **0.758**、wp_2 **0.760**；原碰撞 mesh 为 1.068 / 0.655 / 0.662。
    新资产在两个巡检点更宽松，但仍低于判据（判据按 20° 偏航全用满算，偏保守）。
  - **LiDAR 覆盖**：OS0 式 4096 条射线从门架横梁两个 LiDAR 位置打出，自写 Möller–Trumbore 求交
    （先用单位立方体校验过：中心出发 5 向全 1.0，x=5 反向 4.0，对角 3.4641）。
    统一 mesh 左 3393/4096 = **82.8 %**、右 3061/4096 = **74.7 %**；原 LiDAR 代理两边都是 **100 %**。
    漏失按仰角分布：≤ +13° **0 %**，+16° 开始出现，+33.4° 以上右侧 **100 %** 全漏；方位角上均匀。
    原因是**资产没有天花板**（用户故意删除），原代理靠 `shell_percentiles` 的六面兜底外壳接住这些射线。
    用户确认房顶不是观测对象，接受该损失。
  - `primvars:doNotCastShadows`（资产里 20/21 个网格带着）**对本项目无影响**：房间回波走
    `gs_returns: replace` 的 warp 重求交，`raycast.py collect()` 只看 USD visibility。实测 21/21 网格全部收集到，
    0 个被判为 invisible。scene.yaml 里那条 2026-12-12 的警告针对的是 RTX LiDAR 直接回波，不是这条路径。
- **网格分组**（用户在 Blender 里逐个指认，与 `measured` 实测值核对一致）：
  `Cube_016` y 中心 +0.402 宽 0.091（实测 rail_plus_y +0.404 / 0.079）、`Cube_017` −0.406 / 0.106（实测 −0.403 / 0.073）；
  `Cube_021` y +0.837…+0.892（实测 pillar_inner_y +0.833）、`Cube_023` −0.935…−0.881（实测 −0.883）；
  另由包围盒认出 `Cube_024` 横梁（z 1.066…1.116，实测 beam_underside_z 1.084 / beam_top_z 1.133）和
  `Cube_025` / `Cube_026` 两片斜撑，经用户确认一并归入门架组。
- **新机制 `suffixes`**：钢轨是裸钢（发射率 0.30）、门架涂装（0.90），合一后若不能区分，合成热像的物理就变了。
  `hit_classes.prefixed` 与 `temperatures.static_parts` 各加一个可选 `suffixes` 字段，按**整个路径分量**匹配
  （不是字符串前缀，所以 `Cube_01` 不会吃掉 `Cube_016` 的命中）。校验强制两条：带 `suffixes` 的规则必须排在
  同一 `scene_path` 的兜底规则之前（否则被静默吞掉），且只能指名 `room_unified.groups` 里声明过的网格。
- **改动**：配置 6 个（scene/lab_room/capture/hit_classes/temperatures/robot）、schema 5 个、validation、
  `truth.py`、`thermal_parts.py`、`model.py`；新增 `sim/scene_builder/environment/room_unified.py`；
  删除 `lidar_proxy.py`、`collision_mesh.py`、`track.py`、`portal/frame.py`、两个签名函数、
  `physics_stage.add_collision_apis`（移入 room_unified）、`tests/.../test_collision_mesh.py`。
  `scene.paths` 由 12 个键减到 10 个（去掉 ground / rails / portal_frame / lidar_proxy / collision，加 room_unified）。
- **legacy_scene_paths 已按用户要求删除**。后果：manifest 里没有 `resolved_config.scene.paths` 的录制
  （P2 之前，如共享 `runs/pass_0004`、`pass_0005`）做评估时会**抛 KeyError**，不再回退到旧前缀表。
  选择抛错而不是静默归为 other：静默会让 M1 报告看起来正常而数字全错。
- **验证（合成）**：全套 **572 项通过、7 跳过**（基线 567）。不启动 Kit 的场景构建成功
  （`wip/data/migration/portal_scene.usd`）：`[room] unified mesh ... groups rails 2, portal_frame 5`，
  净空表列出 5 个门架构件、`envelope intrusions: none`。对建好的场景逐项核对：求交根
  `[/World/RoomUnified, /World/Portal]` 收集到 30 个可见 gprim，分类为 room 14 / sensor housings 7 /
  portal frame 5 / rails 2 / LiDAR housings 2；热像规则 rails 0.30、portal 0.90、room 0.90、sensors 0.90 各自命中。
- **未验证**：Isaac 实跑（LiDAR 实际回波、机器狗在统一 mesh 上走完整任务、PhysX 对 293 453 面碰撞体的开销）。
  面数由原碰撞 mesh 的 9 105 升到 293 453，每步凸查询的代价必须实测，不能假设。
  带 Kit 的 `sim/scene.py`（预览渲染）、`sim/capture.py`、`sim/live.py` 均未跑。
- **下一步**：经用户批准跑一次 Isaac，对照 R5 基线（wp_1 0.177 m / wp_2 0.121 m、未跌倒、RTF 0.159）验证步态，
  并记录 LiDAR 每类回波数与 RTF。


- 2026-12-17（巡检机器狗 R5）— **任务驱动、速度控制器，以及步态在本项目场景的首次实跑**。本地 `main`，未推送。实现者 Claude，无独立评审轮。用户 2026-12-17 选择先做 R5 再做 R4（理由：步态若不稳，R4 拍出来的图位姿都不可信）。
  - **结果（仿真，RTX 5080，480 Hz）**：整条任务跑通——离开 dock → wp_1 拍照 → wp_2 拍照 → 回 dock。`finished=True`、未跌倒、策略无报错。位置误差 wp_1 **0.177 m** / wp_2 **0.121 m**（容差 0.35）；偏航误差均 **20.2°**（容差 20°，贴上限）。14.183 s 仿真 / 89.355 s 墙钟，RTF **0.159**，851 次时间轴更新、6 808 物理步。记录 `wip/data/robot/mission_final.json`，日志 `wip/data/robot/mission_final.log`。
  - **480 Hz 的 4% 偏差无害（FUSION_STATE blocker 4b 关闭）**：厂商自带平地、8 s、vx=1.0 对照——500 Hz 走 **7.935 m**，480 Hz 走 **7.916 m**，差 0.2%。
  - **新增** `portal_core/robot/command.py`（纯）：`command_for(phase, position, yaw) -> BaseCommand`，输出机体系 `[vx, vy, wz]`（`as_policy_command()` 把偏航率转成 rad/s，策略观测的就是 rad/s）。比例控制而非轨迹：步态落点误差约 0.6 m，更精细的控制执行器交付不了。朝向偏差 > 45° 先原地转（机身 0.5 m、轨道旁净空只有 0.1 m，边走边大角度转会扫出大圆弧）。线速度上限按策略训练区间 `lin_vel_x [-2, 3]`、`ang_vel_z [±2] rad/s`（从 `physx_env.yaml` 实测读出）。
  - **新增** `sim/scene_builder/robot/mission_driver.py`：纯状态机 + 纯控制器 + PhysX 的唯一结合层。物理回调每个 tick 推进策略；时间轴每次更新读位姿、推进任务、重算命令。喂给任务的位姿来自机器人自己的关节体（真机对应里程计），**不读 truth**。
  - **缺陷 1：策略必须从物理回调推进。** 我原先在时间轴循环里手动 `runner.step()`，它的控制时钟按物理 tick 计数，手动推进会与 PhysX 失步。症状极具迷惑性——**厂商自带平地 + 训练速率 500 Hz 也只走 1.6 m 就冻住**。正是这个对照把问题从「我们的场景或速率有问题」钉到「我的驱动方式错了」。改为 `SimulationManager.register_callback(driver.on_physics_step, IsaacEvents.POST_PHYSICS_STEP)` 后立刻走 7.9 m。回调内不得抛异常（会在物理步中途拆掉运行），所以策略失败只记录不抛。
  - **缺陷 2（最严重）：到达判定用了三维距离。** 巡检点 z 是地面，站立四足机身在其上方约 0.55 m，z 分量本身就超过 0.35 m 容差 → **任何巡检点都永远到不了**。实测对照：三维距离下 600 次更新 **0 次**满足到达；地面距离下 **290 次**满足。改为 `_ground_distance()`（只看 x/y）。R1 的 17 项单测没发现，因为替身把机身摆在巡检点的 z 上——已补 `GroundDistanceTests` 3 项，其中一项用 0.55 m 机身高复现原缺陷、一项用 5 m 荒谬高度确认高度永不影响到达、一项确认水平超差仍然拒绝到达（避免把到达判定改成无条件通过）。
  - **缺陷 3：机器人必须悬空生成。** 按机身贴地（dock z = 地面）生成时，腿插到地面以下，机器人站不起来——被命令 1 m/s 在 dock 上坐了 20 s 纹丝不动（位置变化 0.034 m）；改成地面以上 0.5 m 生成后，8 s 走 5.2 m。策略自己的 env config 就是 `init_state.pos.z = 0.5`。新增 `robot.dock.spawn_height_m`，消费方在 `physics_stage.add_robot()`。另注意：dock 位姿必须传给 `RobotPolicyRunner` 的**构造函数**，因为 `restart_from_default_state()` 会调 `reset_to_default_state()` 恢复生成期默认值，事后 `set_world_poses` 会被丢弃（实测机器人被瞬移回 `(0, 0, 0.5)`）。
  - **缺陷 4：腿式步态有最小有效速度。** 低于它策略只换重心不迈步。实测 600 次更新里 304 次命令 `0 < vx < 0.15 m/s`，合计只走 0.61 m，wp_1 因此在距目标 0.15 m 处超时。新增 `min_effective_mps: 0.25`，并保证不超过该阶段自己要求的速度（精调阶段是故意慢的，不能被下限抬上去）。
  - **两个读数陷阱（都曾导致误判，已写进代码注释）**：GPU 管线下 `get_world_poses()` 返回 **warp 数组**，不支持逐项索引（`_row()` 统一处理 numpy / torch / warp）；PhysX 在 GPU 管线把位姿写进 **Fabric 而不回写 USD xform**，所以用 `ComputeLocalToWorldTransform` 读刚体会看到它永远停在生成位姿——我因此一度误判碰撞 mesh 失效，改用物理视图读后，落体精确停在 z = **−0.217** = `ground_z` + 半个立方体边长，`approximation=none` 的 9 009 面碰撞 mesh 完全正常。
  - **架构规则**：`robot.dock.spawn_height_m` 加上后触发「schema 字段必须有消费方」，这次**给了真实消费方**（`physics_stage.add_robot()` 用它算生成高度并记进 sidecar），没有删字段也没有加豁免。
  - **测试**：全套 **567 项通过、7 跳过**（R3 后 529）。新增 `test_command.py` 20 项、`test_mission_driver.py` 12 项（含「回调抛异常只记录不上抛」「零 dt 回退到配置步长」）、`test_mission.py` 地面距离回归 3 项、`test_physics_stage.py` 生成高度 1 项。
  - **命令**：`& "$env:ISAAC_SIM_DIR\python.bat" wip\explore\run_mission.py --seconds 2400 --out wip\data\robot\mission_final.json` 跑整条任务；`wip\explore\probe_walk.py --ground {ours,grid} --hz {480,500} [--at-dock]` 是把上述缺陷逐个隔离出来的对照工具（保留）。
  - **R5 收尾（同日）**：补上告警触发与 `mission.json` 写入器（`portal_core/robot/trigger.py`，13 项单测）。`should_dispatch`：`on_alert` 下只有**带缺陷**的告警才派出（空缺陷告警什么也没标记）；`manual` 只从界面派、`off` 不派；`dispatch_reason()` 把"为什么派/为什么不派"写成一行进记录与日志。`mission.json` 定位为**观测**产物（位姿都来自机器人自己的关节体，真机对应里程计），写在 `runs/<pass_id>/robot/` 与仪器数据并列，**不走 truth 写入器**（单测断言不产生 `truth/`）；记录只**引用**告警身份（pass_id / cart_id / timestamp / 缺陷数）而不复制内容——告警由决策阶段写，复制会产生两份可能互相矛盾的记录；`validate_mission_record()` 在写盘前校验（含"拍照点必须在计划里"，避免出现无法解释的图像归属），格式不合法时不落盘。实跑验证：带缺陷告警 → 派出、两点都拍到、记录落盘；`--no-alert` → 留在 dock、记录写明 `"reason": "no alert"`。全套 **580 项通过、7 跳过**。
  - **GUI 实跑（用户 2026-12-17 要求"开个 Isaac Sim 让我看看实际效果"）**：`--gui --show-background` 加载 `assets/portal_scene.usd` 作为视觉背景（物理仍由碰撞 mesh 负责），窗口里可见完整流程：离开 dock → 走到第 1 轴转向 −90° → `settle` 站定 1.5 s → 拍照 → 第 2 轴 → 回 dock。结果与 headless 一致（RTF 0.153 vs 0.157，位姿误差相同）。注意 RTF 约 0.15，14 s 的任务要看约 90 s，画面是慢动作不是卡住。
  - **R5 仍未做**：任务**没接进 live epoch**——`sim/live.py` 里还没有机器狗任务这个 acquisition epoch，也没有从界面触发的 `mission` 控制命令。拍照仍只记录位姿、不出图（R4）。

- 2026-12-17（巡检机器狗 R3）— **PhysX 接线：物理场景、房间静态碰撞体、机器人关节体**。本地 `main`，未推送。实现者 Claude，无独立评审轮。
  - **物理速率实测与用户决定**：`assets/robot/spot_policies/physx_env.yaml` 实测 `sim.dt: 0.002`（500 Hz）、`sim.render_interval: 10`、顶层 `decimation: 10`，即策略评估 50 Hz。500 Hz 除不尽 60 Hz 时间轴（8.333 子步）。给了用户三条路（480 Hz 8 子步偏 4% / 机器狗任务独立 50 Hz epoch / 全局改 100 Hz），**用户选 480 Hz**。R0 填的 `substeps_per_update: 6`（360 Hz）是无依据的占位，已废。新增校验：速率须在策略训练值 ±10% 内（常量 `POLICY_TRAINED_HZ` 放 `schema/robot.py`，注明来源文件）。新增 `tests/unit/portal_core/config/test_robot_physics_rate.py` 5 项，直接读厂商 YAML 比对——换策略资产会失败而不是默默跑错速率；该 YAML 带 `!!python/tuple` 标签，`safe_load` 会拒绝，所以用窄正则只取两个标量，没有对第三方文件启用 unsafe 加载。
  - **新增** `sim/scene_builder/robot/physics_stage.py`（项目唯一物理）：`build_physics_scene` 建 `/World/PhysicsScene`（`timeStepsPerSecond` 480、重力 (0,0,-1)×9.81、CCD、TGS 求解器）；`add_collision_apis` 给房间碰撞 mesh 加 `CollisionAPI` + `MeshCollisionAPI(approximation=none)`，**不加刚体**（房间不动），实测 3 个 mesh 共 9 105 面；`add_robot` 在 dock 处引用资产，实测 16 关节、13 碰撞体（Capsule/Cube/Sphere）、关节体根存在，机器人根世界坐标 `(-2, 1.6, -0.317)` 与 dock 一致。新增 `scene.paths.physics_scene`、`prim_paths.robot_body()`。
  - **R2 遗留的 `colliders: 0` 查清了：碰撞体是完整的 13/13，是我的检查方式错了，连错三次。** (1) `stage.Traverse()` 默认遍历不进 `purpose=guide` → 0；(2) 看到 26 个原型都是 `SpecifierOver`，推断「引用 over 合成不出东西」→ **错**，prim stack 显示 `/spot/body/collisions` ← `Flattened_Prototype_12` 确实解析了，且 visuals 用同样方式引用、画面一直正常；(3) 真因是原型为 `over` 规格、其 `mesh_0` 没有定义性意见，于是 **USD 不枚举未定义子节点，但按路径仍能合成**——`GetChildren` / `GetAllChildren` / `GetFilteredChildren(AllPrims)` / `Usd.PrimRange(root, AllPrims)` 全为空，而 `/World/Robot/body/fl_foot/collisions/mesh_0` 是有效 Sphere 且带 `CollisionAPI`、`IsActive=True`。PhysX 按路径解析，所以官方例子能走完 538 点不下陷。
  - **另外排除了两个误判方向**：reference / payload / sublayer **三种合成弧全部**枚举不到碰撞体（不是「引用方式选错」）；资产**没有** `Physics` variant set（不是 Isaac `set_physics_variant()` 的功劳）。按路径查则三种情况都是 13/13。
  - **代码据此改为按路径查**：`robot_collider_paths()` 从资产 layer 跟随每个 `collisions` 的内部引用取原型子节点；`robot_colliders(stage, root, asset)` 按路径取并校验数量，不足即报错（列出缺失路径）。`add_robot` 的守卫从「有没有碰撞体」改成「合成出来的数量等不等于资产声明的数量」。
  - **把「枚举查不到」反向钉死**：`tests/unit/sim/scene_builder/test_physics_stage.py::ComposedRobotTests::test_enumeration_does_not_find_them` 断言枚举结果为空，并在断言消息里写明——哪天 USD 让枚举生效，该测试失败并提示复查 `physics_stage` 的文档，而不是让那段警告悄悄变成错的。
  - **测试工装** `tests/fixtures/usd.py` 新增 `load_physx_schema()`，踩了三个坑：`PhysxSchema` 不在 `omni.usd.libs` 而在独立扩展 `omni.usd.schema.physx`；`pxr` 是命名空间包、子模块搜索路径首次导入即缓存，后加的 `sys.path` 不生效，须显式 `pxr.__path__.append`；厂商 `plugInfo.json` 的 `LibraryPath` 是 Kit 布局下的 `../../libusd.dll`（extscache 里不存在，真库是 `bin/physxSchema.dll`），须改写该路径后注册、并**显式 `plugin.Load()`**（Kit 外不惰性加载）。另有顺序约束已写进 docstring 与测试模块顶部：**必须在进程内任何代码碰 `UsdPhysics` 之前调用**——否则 schema 注册表已被 UsdPhysics 初始化，再注册 PhysX schema 无效（单跑该测试类通过、与 `ComposedRobotTests` 同跑就失败，就是这个原因）。
  - **架构规则按原则处理**：`robot.physics.policy_decimation` 加上后触发「schema 字段必须有消费方」，**删掉**留到 R5 随策略 runner 一起加回，**没有加豁免**；它所承载的事实改由速率测试直接读厂商 YAML 守住。
  - **测试**：全套 **529 项通过、7 跳过**（R2 后 518）。
  - **命令**：`& "$env:ISAAC_SIM_DIR\python.bat" wip\explore\build_physics_stage.py` 离线（仅 pxr，不启 Kit）搭出物理舞台并自检，输出到 scratchpad。
  - **R3 没做的事（重要）**：**步态一次都没在本项目场景里实跑过。** 480 Hz 下是否稳定、13 个碰撞体与 9 105 面房间碰撞体的接触表现，都要等 R5 策略 runner 接上才能验证；在那之前「物理能用」只表示接线正确，不是结论。备选方案与触发条件见 FUSION_STATE 阻塞 4b。

- 2026-12-17（巡检机器狗 R0–R2）— **配置契约、任务状态机、物理碰撞 mesh**。直接在本地 `main` 上，提交 `4528df7`（R0+R1）与本次 R2；未推送。实现者 Claude，无独立评审轮（用户 2026-12-17「你都做吧」，并批准使用 Isaac）。
  - **用户决定**：4K RGB + 512 线热像（接受「这个量级没有 4K 热像传感器」）；**必须是会走路的狗、必须跑物理**（理由：后期要跑 headless、要把合成传感器换成真传感器，但狗一定要有物理）；物理要验证的是**路径可行性**与**图像位姿真实**，仿真要可配置以比较不同场景；确定性丢失可接受（巡检点本来就是大概位置）；狗对九路仪器**可见**，并要带 dock 重录 pass_0004 空轨基准、**存到 `runs/` 之外**；Spot 资产由 Claude 下载（与 NVIDIA 有 partnership，licence 由用户补写）；仿真要延长到巡检结束。碰撞 mesh 选 **「与 3DGS 同源不同参」**、**「四面墙也算障碍」**（2026-12-17 追问后确认）。
  - **R0 配置契约**：新增 `config/robot.yaml`、`portal_core/config/schema/robot.py`，`validation.py` 加 `_validate_robot`。`robot.enabled` 默认 false。10 条错误配置逐条被正确 key path 拦截。为保持「schema 字段必须有消费方」的架构规则，把尚无消费方的字段（`payload.*`、`physics.io_descriptors`、`physics.collision_mesh`、`physics.flatten_floor`、`scenario.heading_noise_deg`、`scene.paths.robot_dock`）**删掉**，留到各自阶段随消费方一起加回——**没有加任何豁免名单**。
  - **R1 任务状态机**：`portal_core/robot/mission.py`（`PhaseKind`/`Phase`/`MissionPlan`/`MissionState`）。设计要点写在模块注释里：小车是运动学的，可以预先算好位姿时刻表（`sim/acquisition/plan.py`）；狗跑的是动力学 RL 步态，落点有误差，**没有时刻表可排**——任务按**到达**推进（观测得到）、按**超时**放弃（有界）。17 项单测用 `Fake*` 替身，不依赖当前 YAML 取值。
  - **R1 测试中发现并修掉一个真缺陷**：APPROACH 阶段只按**距离**就交棒给 REFINE，而 REFINE 超时用 `outcomes.setdefault(...,'timeout')` 之后仍然落到 SETTLE/CAPTURE，`_record_capture` 又把结果覆盖成 `'captured'`——**朝向错 90° 的狗照样拍照**。改为 REFINE 超时直接 `_skip_waypoint()`：拍歪的图比没有图更糟。
  - **R2 碰撞 mesh**：新增 `sim/scene_builder/environment/collision_mesh.py`，与 `lidar_proxy.py` 同源（同一份清理后 3DGS、共用 `surface_nets`）但参数为**接触**优化：地面压平成一块平面、体素更粗、小连通块门槛更高、立柱/横梁/四面墙按实测几何重建。场景里挂 `/World/Collision`（`config/scene.yaml` `paths.collision`），对相机与 LiDAR 都隐藏（LiDAR 代理已代表同一几何，两层会让回波翻倍）。`SCENE_CONFIG_SECTIONS` 加入 `robot`，场景 sidecar 的 `config_sha16` 随之断代（与既有录制不同）。
  - **R2 实测：巡检点 y 是解出来的，不是估的**。轨道结构（轨道、枕木、道砟、旧传感器支架）在门架坐标下占 y ≈ −0.4 … +1.0、高到约 0.5 m。原先写的 y = 1.05 **狗站在轨道结构里**（最近几何 1.5 / 2.3 cm）。两个 x 都满足净空的最小值是 **y = 2.00**（净空 0.873 / 0.852 m，dock 1.068 m）。dock 一并从 `[-1.60, 1.20]` 挪到 `[-2.00, 1.60]`。
  - **R2 净空判据纠正过一次**：先用「半个机身**对角线** 0.604 + 步态误差 0.35」= 0.954 m，没有任何 y 能满足——该判据假设机身可任意朝向，而每个巡检点都朝 −Y。按朝 −Y、含 20° 偏航容差算，机身朝轨道方向的半宽 = 0.5·(0.50·cos20° + 1.10·sin20°) = 0.423 m，判据 **0.773 m**，y = 2.00 以 0.10 m 余量通过。该判据已写进 `validation.py`，原来的 y = 1.05 现在会在**配置加载时**被拒（`robot.waypoints.wp_1.position_xyz_m: |y| must be at least 1.280 m`）。
  - **R2 过程中一次读数错误（已纠正）**：先前用 `z > ground_z + 0.05` 过滤「机身高度的几何」，但重建地面是一层厚板（门架坐标 z ≈ −0.5 … −0.1，即高出 `ground_z` 约 0.2 m），于是**每个格子都算被占**，得出「房间处处是实心」的结论。按垂直剖面逐列检查（底部地面、顶部天花、中间为空）才定位到是过滤条件的问题，不是房间的问题。
  - **R2 降面数靠裁剪，不是加粗体素**：体素扫描 0.08→0.25 m，面数 103 916→11 512，但等值面向外溢出约半个体素，净空随之掉到 0.731（0.12 m）、0.598（0.16 m）、0.438（0.20 m）——**0.12 m 起可达的巡检点就会被误判成挡住**。改为按任务路线裁剪（±2.0 m、地面以上 1.2 m）：面数 **103 916 → 9 009**（总 9 105），三个位置净空**完全不变**。新增 `mission_area_margin_m`、`ceiling_above_floor_m` 两个字段，并加校验：裁剪余量必须大于步态误差、裁剪高度必须大于机身高。
  - **R2 修掉一个被 Spot 资产暴露的既有测试缺陷**：`tests/architecture/test_tracked_files.py` 按字节正则扫 `.usd`，而 `spot.usd` 是二进制 crate（`PXR-USDC`），打包浮点里误报 38 处「盘符路径」（上下文可打印比例 0.37–0.47，确认全是二进制噪声；该资产经 USD 读取的层引用全部落在仓库内）。改为 crate 文件跳过字节扫描、改走 USD 的 `GetCompositionAssetDependencies()` 核对（新测试 `test_binary_usd_asset_paths_are_relative`）。随后浮出 3 处**真实**绝对路径，都在 NVIDIA 策略 YAML 里（`/tmp/isaaclab/terrains` 的 terrain 缓存、`/tmp/isaaclab/logs` 的数据导出目录，均为训练期设置，加载 ONNX 推理不读），按「第三方按原样发布的记录，不是我们写的路径」排除，并加 `test_vendored_exclusion_stays_narrow` 钉死被排除的 4 个文件与允许出现的 2 个具体路径，防止例外悄悄扩大。
  - **测试**：全套 **518 项通过、7 跳过**（R0+R1 后为 506）。新增 `tests/unit/sim/scene_builder/test_collision_mesh.py` 10 项（盒子封闭性、地面平面落在 `ground_z`、墙可开关、立柱/横梁取自实测、裁剪只保留完全在内的三角形并重建索引、签名对每个会改变网格的输入都变）。`config/robot.yaml` 的 11 条错误配置逐条被正确 key path 拦截，启用后的出厂配置通过。
  - **命令**（PowerShell，仓库根）：`& "$env:ISAAC_SIM_DIR\python.bat" wip\explore\build_collision.py` 生成并自检碰撞 mesh（`assets/lab/room_collision.usdc` 被 `.gitignore` 的 `assets/lab/*.usdc` 排除，`room_collision.json` sidecar 入库，与 `room_lidar_proxy` 一致）；`wip\explore\solve_waypoints.py` 解巡检点 y 并同时报成像代价；`wip\explore\standing_room.py` 画可站位置图；`wip\explore\voxel_sweep.py`、`crop_extent.py` 为面数与净空的取舍依据；`wip\explore\check_collision_cfg.py` 校验规则自测。
  - **草图朝向已确认（用户 2026-12-17）**：草图里画在小车「下方」指的是**不靠墙**的那一侧。实测 −Y 侧离墙仅约 2 cm，+Y 侧才开阔，所以草图的「下方」= +Y——与已实现的一致，无需改动；`validation.py` 拒绝 −Y 的规则保留，注释补上这条确认。
  - **不确定/待确认**：Spot 资产离线检查 `colliders: 0`，是否在运行时从 `configuration/spot_robot_schema.usd` 合入碰撞体，留到 R3 实测。Isaac 日志里 `--engine physx` 仍加载 `newton._src.actuators.*`，已记录，不影响「它能走」。

- 2026-12-17（技术债收尾）— **用户点名的六项：Isaac 侧冒烟测试、配置注释、sidecar 路径与换行、`make_server` 拆分、重复合并、删除 `gateway/`**。直接在本地 `main` 上，提交 `528ee7a`、`08173df`、`bea9311`、`2e0be95`、`e2de559`、`aec39b9` 与文档若干；未推送。
  - **1 Isaac 侧冒烟测试**（`tests/architecture/test_module_imports.py`）：把 `isaacsim`/`omni`/`carb`/`pxr`/`warp` 替换成桩（任意属性返回下一级桩、可调用、可当基类——最后一条是必需的，有 4 个模块在模块级继承 `rep.Writer` 之类），在子进程里导入全部 23 个只能在 Isaac 内运行的模块；集合由"Isaac-free 清单的补集"推导，该清单移到 `tests/fixtures/source_tree.py` 供两个测试共用。另检查 10 个入口 `--help` 不启动 Isaac 就能应答，并把"局部变量遮蔽同名模块"的静态检查纳入测试（含"该检查确实能发现当天那个缺陷"的自测）。变异测试扩到 23 条，全部检出；其中"入口在 argparse 之前就坏掉"一条起初漏检，原因是变异被追加到 `if __name__` 之后根本执行不到，给变异工具加了前置插入后检出。**局限（已写进模块 docstring）**：桩只能证明我们自己的导入没断，证明不了 Isaac API 用得对；`tools/validate_cart.py` 在导入时就启动 Isaac，被排除在外。
  - **2 配置注释**：8 个文件 15 处旧路径改为现行路径（`sim/lidar_raycast.py` → `sim/acquisition/lidar/raycast.py`、`fusion/compute.py` → `fusion/compute/dispatch.py`、`portal_core/truth.py` → `portal_core/runs/truth.py`、`gateway/`/`viewer/` → `backend/`/`frontend/` 等）。只改注释，键、值、结构一字未动。用户同意哈希断代：`capture`、`fusion`、`hit_classes`、`lab_room`、`scene`、`sensors`、`temperatures`、`viewer` 八段的 `config_sha16` 与既有录制不同。
  - **3 sidecar 路径与换行**：`assets/portal_scene.json` 有 9 处 `preview\final_scene\*.png`、`room_lidar_proxy.json` 有 1 处 `assets\lab\...`；写入端还用平台默认换行。`preview.py` 与 `signatures.room_proxy_source` 改 `as_posix()`，三个写入端加 `newline='\n'`。`room_proxy_source` 一改，房间代理签名就变，场景构建因此重新生成了代理 mesh（6.1 MB）与 sidecar。两个 splat sidecar 只有换行问题，就地改成 LF（解析内容不变，git 里本来就存的 LF，只有工作区是 CRLF），不重跑 240 MB 的 splat 生成。`tests/unit/sim/scene_builder/test_signatures.py` 里两处 `PureWindowsPath` 变通和相应注释删除。
  - **4 `make_server` 拆分**：原本 150 行函数、处理器类闭包捕获网关 / 前端目录 / 浏览器配置 / keepalive。改为 `ViewerServer` 持有这四样，`ViewerHandler` 从 `self.server` 读取；`GET_ROUTES` / `POST_ROUTES` 把路径映射到方法（POST 直接映射到 `Gateway` 的方法名）。`make_server` 保持签名、剩 3 行；模块内最长函数 150 → 24 行。刻意保留应答顺序：未知 POST 路径先 404 再读 body，已知路径但本网关没有对应能力则读完 body 再 404。**验证**：与基线快照同端口对比，API 响应逐项相等，三页状态相等，控制台各 1 条（favicon）。
  - **5 重复合并**：新 `portal_core/provenance.py`（`data_sha256`、`file_sha256(text=)`、`stream_sha256`、`SHORT`）取代 `session.sha16`、`frozen_asset._sha16`、`gaussians.sha256`、`colour_accuracy.file_hash` 与 `Config.hashes`、`export.py` 的内联实现。顺带消除隐患：小车资产哈希此前采集侧按 LF 归一、导出侧按原始字节各算一次，而导出的颜色参考用原始字节与清单里的值比对——三者一致仅因为两代资产里都没有 CRLF 字节对（实测 0 对），现统一为原始字节。新 `portal_core/colour.py` 的 sRGB 曲线取代小车烘焙与颜色评估里的两份（两者差别是前者会 clip 输入，共享版保留 clip，对评估侧是空操作，其输入本就在 [0,1]）。**保值证明**：改完后计算出的小车签名与资产内记录的逐字段相同。
  - **6 删除 `gateway/`**：11 行兼容包、它的测试、架构测试的包清单、文档与 README 里的相应条目一并删除。保留：类 `Gateway`、配置键 `runtime.gateway`、profiler 进程名 `gateway`（已保存的记录按它索引）、日志目录 `wip/data/gateway_logs`、静态别名 `/viewer/`（浏览器书签）。
  - **小车重新冻结的两轮**：第 5 项动了签名文件 `refinement.py`，第 2 项虽未触及 `cart_model.yaml` 但改了场景记录的配置哈希，所以合并后统一用 `--rebuild-cart` 落地。第一次重建后有 1 个贴图（`bolster_web_0.png`）的 1 个像素 1 个通道差 1（212 → 213）：原因是共享的 `srgb_to_linear` 里 `np.asarray(rgb, float)` 把 USD 中 float32 的 SH 辐射升成了 float64，恰好把一个值推过舍入边界。改为保留输入 dtype（`np.clip` 决定类型，已写进 docstring）后重建，**28 个贴图与重构前的资产逐字节相同**，`appearance.json` 亦相同。期间还发现 `--no-preview` 会让 sidecar 少掉 `preview` 段，于是用默认（带预览）重跑了最后一次，9 个相机 `anomalies: []`。
  - **新发现并记入已知限制**：小车 `.usd` **不是逐字节可复现的**——输入相同、几何与 28 个贴图均相同的两次构建给出 `c8a74bb524561d29` 与 `74dee68fb50b6e86`。因此 `cart_asset_sha16` 标识文件，标识内容的是 `portal_sim:cart_sources`。
  - **收尾验证**：全套单测 **489 OK（7 跳过）**。行为快照与重组后基线对比，**唯一差异是 `hit_classes` 的配置哈希**（第 2 项接受的断代）；融合数组、`alert_accuracy`、`m1_lidar`、`motion_robustness`、`profile_report`、`pointcloud_view`、`check_render_latency`、浏览器配置 JSON 全部一致。`tools/audit_scene.py` 通过；`tools/validate_cart.py` 19 个视角 IoU 0.787–0.928。指标：超 80 行函数 21 → 18；无导入环、无跨层导入、无重复函数体、无未用导入、0 未定义名字、0 处遮蔽导入。8780 后端用收尾后的代码重启（PID 10800），各路由 200、未知路径 404。
  - **本地数据与分支**（用户批准）：删除 11 个残缺录制约 1.5 GB、浏览器缓存与分阶段检查数据共约 1.9 GB；删除已并入的 `feat/profiler`、`feat/m4-thermal-alerts`、`refactor/repo-restructure`（远端 `origin/feat/m4-thermal-alerts` 未动）。`docs/Inspection_Portal_Architecture_Generic.docx` 的引用按用户要求从 PROJECT_SPEC 删除（该文件从未纳入版本控制，工作区也没有）。

- 2026-12-17（重构收尾）— **重新冻结小车、合并、清理**。分支 `refactor/repo-restructure`，提交 `452fe18`（工具修复）、`2474dec`（资产）、文档若干；之后快进合并到本地 `main`，未推送。用户 2026-12-17 决定：重新冻结、合并、清理本地数据、删除 docx 引用、删除旧分支。
  - **重新冻结小车（用户批准的第二次 Isaac 运行）**：`sim\scene.py --rebuild-cart`，134 s。证据：把新旧 `rail_cart.usd` 用 `Sdf.Layer.ExportToString()` 导成文本比对，**前后都是 2767 行，唯一差别是 `portal_sim:cart_sources` 里三个生成文件的哈希**（`cart_refinement.py` 34294baa→f320906b、`scene/cart.py` 1f6a4964→2314a510、`usd_geom.py` 317042b4→171e7c15）；28 个贴图、`appearance.json` 逐字节相同。资产 sha256 `761ebe05…` → `c931418e…`。`assets/portal_scene.usd` 同样 516 行，内容改动只有 LiDAR 代理说明字符串（指向新模块路径），元数据里小车哈希、`portal_sim:cart` 与四个配置哈希更新；配置哈希之所以变，是因为跟踪的场景文件上次构建早于 2026-12-16 的配置改动，这次重建使其与 `config/` 重新一致（`portal_scene.json` 里 355 处差异绝大多数是当时还不存在的配置段，从 `None` 变成实际值）。
  - **验证**：`tools/audit_scene.py` → `passed: true`（61 网格、28 贴图绑定、standalone 资产可解析、无 `render_pass` 遗留、9 个传感器 frame 与配置一致）。`tools/validate_cart.py` → 19 个对照视角全部渲染，轮廓 IoU 0.787–0.928（前/后/左/右/顶/四个斜角/车轮/轴承/车架/四个演示预设/三台 RGB），均值约 0.88，与 PROJECT_SPEC 记录的历史值一致。`scene.py` 自带的七个相机预览 `anomalies: []`。不启动 Kit 的构建检查：`signature_drift: []`（此前为三项），与跟踪场景的差异行数 9 → 5（只剩构建输出深度带来的引用前缀）。全套单测 485 OK（7 跳过）。
  - **重构引入的缺陷（本次发现并修复）**：`tools/audit_scene.py` 第 75 行 `gaussians = lab['source']['gaussians']` 遮蔽了第 23 行导入的模块 `gaussians`——改名前模块叫 `gs_edit`，不冲突；改名后工具一启动就 `AttributeError: 'str' object has no attribute 'sha256'`。全套单测照常通过，因为 `tools/` 下除 `run_fusion.py`、`pointcloud_view.py` 外没有测试，且该工具需要 Isaac。修复：局部变量改名 `splat_file`。新增检查器 `wip/explore/refactor/shadowed_imports.py`：扫描所有跟踪文件里"局部变量遮蔽了同名导入且该名字被当对象用"的情况，当前树 0 问题，把缺陷放回去会报出该行；`np = self.np` 这类同名别名已排除。`undefined_names.py` 抓不到这类，因为局部赋值发生在读取之前。
  - **颜色 / 热像评估的后果**：`evaluation/colour_accuracy.py` 与 `thermal_accuracy.py` 要求导出的小车参考与录制的 `cart_asset_sha16` 同源。今天之前的录制（含 pass_0031）记录的是旧哈希，评估时参考需从 `git show 826a883:assets/cart/rail_cart.usd` 导出。两代资产几何逐行相同，拦住的只是哈希门；**未放宽该校验**。
  - **合并与分支**：`refactor/repo-restructure` 快进合并到本地 `main`（13 个提交），未推送；本地 `main` 现领先 `origin/main` 17 个提交。删除已并入的 `feat/profiler`（与合并前 `main` 同点）与 `feat/m4-thermal-alerts`。
  - **本地数据清理（用户批准）**：删除 11 个无内容的录制目录——`pass_0012`/`0013`/`0014`（写入时出错，0 圈）、`pass_0021`/`0022`/`0023`（连 manifest 都没有）、`pass_0016`/`0017`（19 圈，shutdown 中断）、`pass_0020`（7 圈，reset 中断）、`pass_0024`（17 圈）、`pass_0025`（16 圈），共约 1.5 GB；这些过车都没跑完，无法用于融合或评估。保留全部 17 个完整录制。另删除重构期间的临时目录（浏览器配置、Kit 日志等）。
  - **保留的完整录制**：参考用 `pass_0004`（空轨背景）、`0005`/`0006`/`0007`/`0008`/`0009`（历史对比与 M1/M2 参考）、`0010`（M3/M4 参考，沿 +X）、`0019`（沿 −X 参考）、`0031`（重组后冒烟）；另有 `0011`（hot_bearing 43 °C）、`0015`（**目前唯一的 hot_wheel 录制**，batch2 丢失后不可替代）、`0018`（健康，+X）、`0026`/`0027`（profiler P3 证据）、`0028`/`0029`（性能页历史记录 session `20261216_191316` 所用）、`0030`（健康，−X）。

- 2026-12-17（仓库重组）— **目录重组、内部重构、测试按模块重排、文档**。分支 `refactor/repo-restructure`（自 `main` `826a883`），未合并、未推送。实现者 Claude，无独立评审轮（用户要求独立完成、不派生子代理）。
  - **用户决定**：目录按领域细分（“看目录就知道模块职责”，不设 common / utils / misc）；`gateway/` → `backend/`、`viewer/` → `frontend/` 并保留兼容；入口脚本与包不同名（`scene_builder/`、`acquisition/`、`liveview/`）；后端不得依赖 `sim`；配置、数据契约、数值、时间与坐标约定不变；冻结资产不得覆盖，重新生成须单独确认；结束时批准一次 Isaac live 冒烟；新文档用英文；测试按模块重新设计并细分（2026-12-17）；顺带核查用例是否都需要（2026-12-17）。
  - **提交**（按阶段，每阶段全套单测 + 与基线对照）：`858abe5` 死代码与未用导入；`7f11f28` portal_core 子包；`3db4450` `portal_core/simulator_cli.py`；`75fc4e7` fusion 子包与无环核分派；`122e683` sim 三个包；`572ed0e` backend；`bb79064` frontend；`29d647b` tests；`a57b90c` 失效的路径导入回退与注释；`03e68a2` 文档；本条记录与 FUSION_STATE 另一个提交。
  - **方法**：移动用 `git mv` 并用 AST 改写导入（`wip/explore/refactor/migrate.py`、`split_module.py`）；测试按“类 / 方法 → 目标文件”的映射搬移，代码逐行照搬、只重写导入（`regroup_tests.py`，同时生成旧 ID → 新 ID 对照 `id_map.json`）；`app.js` 按分区机械拆分并校验每行恰好落在一处。工具与中间数据都在 `wip/explore/refactor/`、`wip/data/refactor_baseline/`、`wip/data/refactor_check/`、`wip/data/refactor_final/`（未跟踪）。
  - **基线（重构前）**：471 项单测 OK（7 跳过）；`tools/run_fusion.py` 对 pass_0019、pass_0010 连跑两次数组逐位一致；冻结小车 sha256 `761ebe05…f1c27`，签名无漂移；8790 回放网关的 API 响应与三页截图。
  - **冻结资产**：签名的键不变、判定逻辑不变。四个生成文件只移动、只改导入行：`cart_refinement.py` `34294baa…` → `f320906b…`、`scene/cart.py` `1f6a4964…` → `2314a510…`、`usd_geom.py` `317042b4…` → `171e7c15…`，`geometry.py` 字节不变。`prove_cart_sources.py`：去掉导入行后四个文件逐字节相同。构建时如实打印漂移告警，未用对照表或放宽比较去消除。`assets/` 47 个文件哈希 / 大小 / mtime 不变；`config/` 未改。
  - **测试重排**：38 个平铺文件 → 85 个测试模块（其中 2 个是新增的架构测试：层依赖与无环、测试布局）+ 15 个 fixtures 模块。移除的 7 个用例与理由：`ColourAccuracyTests.test_fusion_never_imports_evaluation_or_truth`、`ThermalBoundaries.test_contract_module_is_pure`、`DecisionTests.test_decision_reads_no_truth`（被递归的层依赖 / truth 规则覆盖）；`OnlineAlertTests.test_gateway_relays_fusion_alert_unchanged`（源码文本比对，换成行为测试 `AlertRelay.test_worker_relays_the_fusion_alert_unchanged`，已验证丢弃或复制告警都会使其失败）；`Boundaries.test_no_isaac_and_no_truth_outside_sim`（只扫 `<包>/*.py`，改写为两条递归规则）；`Major1…test_config_has_failure_limit`、`ConfigAndOnlineIntegrationTests.test_config_has_rgb_colour_block`（schema 已用 `PositiveInt` / `Literal` / `Positive` 约束）。一个四段式用例按模块拆成三个。完整对照：`wip/data/refactor_check/p7/test_id_comparison.md`。
  - **必要性核查的数据**：478 个用例中 52 个不执行产品代码行（源码扫描、Node、子进程、跳过）；216 个没有独有覆盖行，但逐对比较语句相似度只有 2 对相近（同一函数的不同错误分支、两个可选 ICP 运行器），即它们是同一段代码的不同输入而非重复，保留。始终跳过的 7 个只在装有 Warp/CUDA、可选 ICP 包或设置 `PORTAL_SIM_PERF_TESTS=1` 时运行。
  - **指标（重构前 → 后）**：跟踪文件 200 → 358；Python 文件 130 → 279，行数 31 562 → 33 055（测试 11 265 → 12 204）；Web 4 421 → 4 408 行；含 Python 的目录 9 → 58；单目录最多文件 23（`sim/`）→ 16（`portal_core/config/schema/`）；最大文件 1 485 行（`config_schema.py`）→ 1 350 行（`evaluation/icp_benchmark.py`，未动），其次 578 行；超过 80 行的函数 21 → 19；未用导入 26 → 0；函数内的项目内导入 86 → 62；重复函数体 1 → 0；导入环（含函数内）1 → 0；跨层导入 1 → 0。
  - **最终验证**：见 FUSION_STATE 2026-12-17 交接“结果”。冒烟命令：`POST /api/sim {action: start, options: {defects: [hot_bearing 1 left 40]}}` → `POST /api/control {cmd: start}` → `POST /api/sim {action: stop}`（`wip/explore/refactor/live_smoke.py`，记录 `wip/data/refactor_final/smoke/live_smoke.json`，仿真日志 `runs/sim_live_logs/live_20261217_005637.log`）。
  - **对运行环境的改动**：重构开始时结束了 8780 上的原网关（PID 24280，当时无仿真子进程）；结束时用新代码在 8780 重启（PID 36092）。新增录制 `runs/pass_0031`。未删除任何被忽略的本地数据。
  - **未做 / 遗留**：两处 LF 归一 sha16 辅助函数未合并（值写入清单与资产，且只在 Isaac 内运行）；sRGB 转换在小车生成文件与 `evaluation/colour_accuracy.py` 各有一份（前者字节计入签名）；`backend/api/server.py` `make_server` 仍是 150 行的闭包式处理器；`tools/validate_cart.py` 在导入时执行；profiler 与 Replicator 注册表的模块级状态保留（进程级单例，已核查）。
  - **新旧路径对照**（此前各条记录保留当时的路径）：

    | 旧路径 | 新路径 |
    |---|---|
    | `fusion/accumulation.py` | `fusion/lidar/accumulation.py` |
    | `fusion/background.py` | fusion/lidar/background.py, fusion/voxel_grid.py |
    | `fusion/compute.py` | `fusion/compute/dispatch.py` |
    | `fusion/compute_warp.py` | `fusion/compute/warp_kernels.py` |
    | `fusion/lidar_merge.py` | `fusion/lidar/merge.py` |
    | `fusion/motion.py` | fusion/lidar/motion.py, fusion/compute/numpy_kernels.py |
    | `fusion/preprocessing.py` | `fusion/lidar/preprocessing.py` |
    | `fusion/rgb_colour.py` | fusion/rgb/colouring.py, fusion/rgb/frames.py |
    | `fusion/thermal_map.py` | fusion/thermal/mapping.py, fusion/thermal/frames.py, fusion/thermal/hotspots.py |
    | `gateway/app.py` | `backend/app.py` |
    | `gateway/fusion_worker.py` | `backend/fusion_worker.py` |
    | `gateway/hub.py` | `backend/api/hub.py` |
    | `gateway/profile_history.py` | `backend/profile_history.py` |
    | `gateway/server.py` | `backend/api/server.py` |
    | `gateway/sim_launcher.py` | `backend/sim_launcher.py` |
    | `gateway/sources.py` | backend/sources/live.py, backend/sources/replay.py |
    | `gateway/state.py` | `backend/state.py` |
    | `portal_core/camera.py` | portal_core/calibration/pinhole.py, portal_core/calibration/presentation.py, portal_core/sensors/rgb.py, portal_core/sensors/instruments.py |
    | `portal_core/config.py` | portal_core/config/loader.py, portal_core/config/model.py, portal_core/config/conversion.py, portal_core/config/validation.py, portal_core/config/resources.py, portal_core/config/errors.py, portal_core/calibration/scene_baseline.py |
    | `portal_core/config_schema.py` | portal_core/config/schema/ (one module per config/*.yaml, field_types.py) |
    | `portal_core/image_stream.py` | `portal_core/sensors/image_stream.py` |
    | `portal_core/lidar.py` | `portal_core/sensors/lidar.py` |
    | `portal_core/live.py` | `portal_core/live/channel.py` |
    | `portal_core/live_control.py` | `portal_core/live/control.py` |
    | `portal_core/live_metrics.py` | `portal_core/live/metrics.py` |
    | `portal_core/profile_analysis.py` | `portal_core/profiling/analysis.py` |
    | `portal_core/profile_live.py` | `portal_core/profiling/live_stats.py` |
    | `portal_core/profiling.py` | `portal_core/profiling/recorder.py` |
    | `portal_core/run_io.py` | `portal_core/runs/reader.py` |
    | `portal_core/thermal.py` | `portal_core/sensors/thermal.py` |
    | `portal_core/truth.py` | `portal_core/runs/truth.py` |
    | `portal_core/writer.py` | `portal_core/runs/writer.py` |
    | `sim/asset_signatures.py` | `sim/scene_builder/environment/signatures.py` |
    | `sim/capture_plan.py` | `sim/acquisition/plan.py` |
    | `sim/capture_session.py` | `sim/acquisition/session.py` |
    | `sim/cart_refinement.py` | `sim/scene_builder/cart/refinement.py` |
    | `sim/geometry.py` | `sim/scene_builder/authoring/geometry.py` |
    | `sim/gs_edit.py` | `sim/scene_builder/environment/gaussians.py` |
    | `sim/lidar_raycast.py` | `sim/acquisition/lidar/raycast.py` |
    | `sim/lidar_returns.py` | `sim/acquisition/lidar/returns.py` |
    | `sim/lidar_settings.py` | `sim/acquisition/lidar/rtx_attributes.py` |
    | `sim/live_options.py` | portal_core/simulator_cli.py (with the option handling of sim/capture.py) |
    | `sim/live_session.py` | sim/liveview/session.py, sim/liveview/frame_encoder.py |
    | `sim/presentation.py` | `sim/scene_builder/presentation_camera.py` |
    | `sim/render_latency.py` | `sim/acquisition/render_latency.py` |
    | `sim/rgb_capture.py` | `sim/acquisition/rgb.py` |
    | `sim/room_proxy.py` | `sim/scene_builder/environment/lidar_proxy.py` |
    | `sim/scene/__init__.py` | `sim/scene_builder/__init__.py` |
    | `sim/scene/build.py` | `sim/scene_builder/build.py` |
    | `sim/scene/cart.py` | `sim/scene_builder/cart/build.py` |
    | `sim/scene/cart_sources.py` | `sim/scene_builder/cart/frozen_asset.py` |
    | `sim/scene/checks.py` | `sim/scene_builder/checks.py` |
    | `sim/scene/context.py` | `sim/scene_builder/context.py` |
    | `sim/scene/export.py` | `sim/scene_builder/export.py` |
    | `sim/scene/placement.py` | `sim/scene_builder/portal/placement.py` |
    | `sim/scene/rig.py` | sim/scene_builder/track.py, sim/scene_builder/visibility.py, sim/scene_builder/environment/stage.py, sim/scene_builder/portal/frame.py |
    | `sim/scene/sensors.py` | `sim/scene_builder/portal/instruments.py` |
    | `sim/scene_preview.py` | `sim/scene_builder/preview.py` |
    | `sim/thermal_capture.py` | `sim/acquisition/thermal.py` |
    | `sim/usd_geom.py` | `sim/scene_builder/authoring/usd_prims.py` |
    | `sim/usd_paths.py` | `sim/scene_builder/authoring/prim_paths.py` |
    | `synth/thermal_batch.py` | `synth/thermal_fault_batch.py` |
    | `tests/reference_fusion_loops.py` | tests/: fixtures/reference_fusion_loops.py |
    | `tests/test_boundaries.py` | tests/: fixtures/source_tree.py, architecture/test_usd_path_convention.py, architecture/test_truth_isolation.py, architecture/test_isaac_isolation.py, architecture/test_backend_frontend_roles.py |
    | `tests/test_capture_layer.py` | tests/: fixtures/lidar_returns.py, unit/portal_core/config/test_validation.py, unit/portal_core/runs/test_truth.py, unit/portal_core/test_simulator_cli.py, unit/sim/acquisition/test_plan.py, unit/sim/acquisition/test_lidar_returns.py, unit/evaluation/test_m1_lidar.py, regression/test_capture_equivalence.py |
    | `tests/test_colour_accuracy.py` | tests/: unit/portal_core/config/test_validation.py, unit/evaluation/test_colour_accuracy.py |
    | `tests/test_colour_quality.py` | tests/: unit/fusion/rgb/test_frames.py, unit/fusion/rgb/test_colouring_quality.py, unit/tools/test_run_fusion.py |
    | `tests/test_config_layer.py` | tests/: architecture/test_config_access.py, unit/portal_core/config/test_loader.py, unit/portal_core/sensors/test_lidar.py, unit/portal_core/live/test_channel.py, unit/sim/scene_builder/test_signatures.py, integration/test_recording_to_fusion.py |
    | `tests/test_evaluation_config.py` | tests/: unit/portal_core/config/test_validation.py, unit/evaluation/test_m1_lidar.py |
    | `tests/test_free_camera.py` | tests/: fixtures/free_camera.py, unit/portal_core/calibration/test_presentation.py, unit/portal_core/live/test_control.py, unit/backend/sources/test_replay.py, unit/backend/test_app.py, unit/backend/test_client_config.py |
    | `tests/test_fusion_components.py` | tests/: unit/fusion/lidar/test_preprocessing.py, unit/fusion/lidar/test_motion.py, unit/fusion/lidar/test_accumulation.py, unit/fusion/test_online.py, unit/tools/test_pointcloud_view.py |
    | `tests/test_fusion_compute.py` | tests/: fixtures/registration_inputs.py, unit/fusion/lidar/test_accumulation.py, unit/fusion/compute/test_dispatch.py, unit/fusion/compute/test_numpy_kernels.py, unit/fusion/compute/test_warp_kernels.py |
    | `tests/test_fusion_review_round1.py` | tests/: unit/fusion/rgb/test_colouring_deferral.py, unit/fusion/compute/test_dispatch.py, unit/fusion/compute/test_numpy_kernels.py, unit/backend/test_fusion_worker.py, regression/test_fusion_vectorised_equivalence.py |
    | `tests/test_fusion_vectorised.py` | tests/: fixtures/reference_fusion_loops.py, unit/fusion/lidar/test_motion.py, unit/fusion/compute/test_numpy_kernels.py, regression/test_fusion_vectorised_equivalence.py |
    | `tests/test_fusion_view.py` | tests/: unit/portal_core/config/test_validation.py, unit/portal_core/calibration/test_pinhole.py, unit/portal_core/calibration/test_presentation.py, unit/fusion/lidar/test_preprocessing.py, unit/fusion/lidar/test_accumulation.py, unit/fusion/test_online.py, unit/backend/api/test_hub.py, unit/backend/test_state.py, unit/backend/test_client_config.py, unit/backend/test_fusion_worker.py, unit/frontend/logic/test_projection.py, unit/frontend/logic/test_fusion_logic.py |
    | `tests/test_icp_benchmark.py` | tests/: unit/portal_core/config/test_loader.py, unit/evaluation/test_icp_benchmark.py |
    | `tests/test_live_viewer.py` | tests/: fixtures/live_session.py, unit/portal_core/config/test_validation.py, unit/portal_core/live/test_channel.py, unit/portal_core/live/test_control.py, unit/portal_core/live/test_metrics.py, unit/backend/api/test_server.py, unit/backend/sources/test_replay.py, unit/backend/test_app.py, unit/backend/test_state.py, unit/backend/test_fusion_worker.py, unit/sim/acquisition/test_plan.py, unit/frontend/logic/test_acquisition.py, integration/test_live_to_browser.py |
    | `tests/test_m1_lidar.py` | tests/: fixtures/lidar_recording.py, unit/portal_core/sensors/test_lidar.py, unit/portal_core/runs/test_reader_writer.py, unit/portal_core/live/test_channel.py, unit/fusion/test_online.py |
    | `tests/test_m2_rgb.py` | tests/: fixtures/rgb_recording.py, unit/portal_core/config/test_validation.py, unit/portal_core/calibration/test_pinhole.py, unit/portal_core/sensors/test_rgb.py, unit/portal_core/sensors/test_image_stream.py, unit/portal_core/runs/test_reader_writer.py, unit/backend/sources/test_replay.py, unit/sim/scene_builder/test_placement.py, integration/test_live_to_browser.py, integration/test_camera_placement_to_browser.py |
    | `tests/test_m3_eval.py` | tests/: unit/synth/test_thermal_fault_batch.py, unit/evaluation/test_thermal_accuracy.py |
    | `tests/test_m3_hotspot_rules.py` | tests/: unit/portal_core/sensors/test_thermal.py, unit/fusion/thermal/test_hotspots.py, unit/frontend/logic/test_fusion_logic.py |
    | `tests/test_m3_integration.py` | tests/: fixtures/thermal_stream.py, unit/portal_core/sensors/test_thermal.py, unit/backend/sources/test_replay.py, unit/backend/test_fusion_worker.py, unit/tools/test_run_fusion.py |
    | `tests/test_m3_review_fixes.py` | tests/: fixtures/thermal_stream.py, unit/portal_core/sensors/test_thermal.py, unit/portal_core/sensors/test_image_stream.py, unit/portal_core/runs/test_reader_writer.py, unit/fusion/thermal/test_mapping.py, unit/backend/test_state.py |
    | `tests/test_m3_thermal_contract.py` | tests/: architecture/test_truth_isolation.py, unit/portal_core/config/test_validation.py, unit/portal_core/calibration/test_pinhole.py, unit/portal_core/sensors/test_thermal.py, unit/portal_core/sensors/test_image_stream.py, unit/portal_core/runs/test_reader_writer.py, unit/synth/test_thermal_parts.py |
    | `tests/test_m3_thermal_synth.py` | tests/: unit/synth/test_thermal.py |
    | `tests/test_m3_thermal_viewer.py` | tests/: fixtures/thermal_stream.py, unit/backend/api/test_hub.py, unit/backend/test_client_config.py, unit/frontend/logic/test_projection.py, unit/frontend/logic/test_fusion_logic.py |
    | `tests/test_m4_alerts.py` | tests/: unit/fusion/test_decision.py, unit/fusion/test_online.py, unit/evaluation/test_alert_accuracy.py |
    | `tests/test_motion_robustness.py` | tests/: unit/evaluation/test_motion_robustness.py |
    | `tests/test_profile_panel.py` | tests/: unit/portal_core/config/test_validation.py, unit/portal_core/profiling/test_analysis.py, unit/portal_core/profiling/test_live_stats.py, unit/portal_core/test_simulator_cli.py, unit/backend/test_app_profiling.py, unit/backend/test_sim_launcher.py, unit/backend/test_profile_history.py, unit/frontend/logic/test_perf_logic.py, unit/frontend/test_page_wiring.py |
    | `tests/test_profiling.py` | tests/: fixtures/profile_sessions.py, unit/portal_core/config/test_loader.py, unit/portal_core/sensors/test_image_stream.py, unit/portal_core/profiling/test_recorder.py, unit/portal_core/profiling/test_analysis.py, unit/portal_core/test_simulator_cli.py, unit/backend/test_app_profiling.py, unit/sim/acquisition/test_plan.py |
    | `tests/test_render_latency.py` | tests/: unit/portal_core/test_simulator_cli.py, unit/sim/acquisition/test_plan.py, unit/sim/acquisition/test_render_latency.py, unit/evaluation/test_render_latency.py |
    | `tests/test_replay_seek.py` | tests/: unit/portal_core/live/test_control.py, unit/backend/sources/test_live.py, unit/backend/sources/test_replay.py |
    | `tests/test_rgb_colour.py` | tests/: fixtures/rgb_colouring.py, architecture/test_backend_frontend_roles.py, unit/portal_core/calibration/test_pinhole.py, unit/fusion/lidar/test_accumulation.py, unit/fusion/rgb/test_frames.py, unit/fusion/rgb/test_colouring.py, unit/fusion/rgb/test_colouring_deferral.py, unit/fusion/test_projection.py, unit/fusion/test_online.py, unit/backend/test_fusion_worker.py, unit/tools/test_run_fusion.py, unit/frontend/logic/test_fusion_logic.py |
    | `tests/test_rgb_colour_speed.py` | tests/: unit/fusion/rgb/test_frames.py, unit/fusion/rgb/test_colouring_deferral.py |
    | `tests/test_scene_layer.py` | tests/: fixtures/usd.py, architecture/test_tracked_files.py, unit/portal_core/config/test_validation.py, unit/sim/scene_builder/test_geometry.py, unit/sim/scene_builder/test_prim_paths.py, unit/sim/scene_builder/test_placement.py, unit/sim/scene_builder/test_frozen_asset.py, unit/sim/scene_builder/test_visibility.py, unit/sim/scene_builder/test_context.py |
    | `tests/test_sim_launcher.py` | tests/: unit/portal_core/test_simulator_cli.py, unit/backend/test_sim_launcher.py |
    | `tests/test_source_switch.py` | tests/: unit/backend/test_app.py |
    | `tests/test_thermal_fusion.py` | tests/: fixtures/thermal_mapping.py, unit/fusion/thermal/test_mapping.py, unit/fusion/thermal/test_hotspots.py, unit/fusion/test_online.py, regression/test_projection_equivalence.py |
    | `viewer/acquisition.js` | `frontend/logic/acquisition.js` |
    | `viewer/app.js` | frontend/app.js, frontend/shell/state.js, frontend/shell/navigation.js, frontend/shell/sim_launch.js, frontend/pages/fusion_page.js, frontend/pages/sensors_page.js, frontend/pages/perf_page.js, frontend/render/stage3d.js |
    | `viewer/fusion_logic.js` | `frontend/logic/fusion_logic.js` |
    | `viewer/index.html` | `frontend/index.html` |
    | `viewer/perf_logic.js` | `frontend/logic/perf_logic.js` |
    | `viewer/pointcloud.js` | `frontend/render/pointcloud_view.js` |
    | `viewer/projection.js` | `frontend/logic/projection.js` |
    | `viewer/style.css` | `frontend/style.css` |
    | `gateway/__main__.py (kept as the alias entry)` | backend/__main__.py, backend/client_config.py |
    | `gateway/__init__.py (kept)` | `backend/__init__.py` |

  - **上一版 FUSION_STATE“最近一次交接”原文存档**（2026-12-16，为保持状态页一页而移到这里，未改动）：

    > ## 最近一次交接（2026-12-16，分支 `feat/profiler`，自 `main` `535e210`；已提交并快进合并到本地 `main`，未推送）
    >
    > **「性能」页历史记录（B2，用户 2026-12-16：“更细”（拆分渲染与引擎 / Kit profiler）暂不做）**：网关 `gateway/profile_history.py` 只读 `wip/data/profiles`，新接口 `/api/profiles`（列表）、`/detail`、`/compare`、`/trace`；统计由 `profile_analysis.pass_detail` / `compare` / `windowed_trace` 计算。页面加「实时 / 历史记录」切换：左侧列出各次记录与各遍，右侧显示整遍逐次更新图（滚轮缩放、拖动平移、双击复位，点最慢的更新定位）、KPI、组成、最慢更新、延迟、线程表，可选另一遍对比（差异最大的 20 项，可展开），可下载该遍 trace。测试加到 `tests/test_profile_panel.py`（共 21 项），全套 467 OK（7 跳过）。**已验证（回放网关 + 已保存记录）**：用户那次运行的 session `20261216_191316`（pass_0028、pass_0029）在 8790 回放网关上可列出、打开、对比（截图 `wip/explore/perf_history.png`；pass_0029 RTF 0.130，每次更新 p50 121 / p95 223 ms，开头两次更新 930 / 681 ms）。端到端延迟改为分段显示（仿真内 / 传输 / 网关内 / 推送，网关逐条消息计时；旧记录按累计值相减估算并标“估算”），图表悬停提示不再被裁切，全套 471 OK。8780 网关已用新代码重启（普通模式，未开 profiler），历史记录可用；重启时用 `taskkill /T` 连带结束了由旧网关启动的空闲仿真（pass_0030 已写完，无数据丢失），需在界面重新启动仿真。
    >
    > **查看器「性能」页（F1–F3，用户 2026-12-16：单独一页、窗口 5 秒、浏览器端耗时 F5 与报告页 F4 暂不做）**：统计由仿真和网关算（`portal_core/profile_live.py` `LiveStats`，profiler 监听器），仿真把快照放进 status（`viewer.profile_panel.publish_hz`），网关从转发的 status 里取出并每秒推 `profile` 事件；查看器第三页「性能」（`viewer/perf_logic.js` 只做布局和阈值分类）显示 RTF、每次更新 p50/p95/最大、按组成堆叠的最近 5 秒逐次更新图（宽度 = 墙钟时长，悬停看明细）、组成占比与最慢一次、端到端延迟表、后台线程与网关 span 表、GPU 显存 / 占用。启动面板加「性能记录」开关（`sim/live_options` `profile`）：开 = 网关没在记录就临时开始记录（仿真退出后结束），仿真加入同一 session；关 = 仿真明确不记录。配置 `viewer.profile_panel`（窗口、频率、阈值、堆叠颜色；阈值为临时值）。新测试 `tests/test_profile_panel.py`（15 项，含 Node 下的 `perf_logic.js`），全套 461 OK（7 跳过）。**已验证（无 Isaac）**：用假仿真重放 `p3_live_check` 的真实事件，无头 Chrome 截图检查页面（`wip/explore/perf_page.png`）；用假 `python.bat` 验证「性能记录」开 / 关的环境变量与网关自动开始 / 结束记录。**未验证**：真 Isaac 实时运行时打开该页（需用户批准）。8780 网关已用新代码重启（未开 profiler）。
    >
    > **Profiler（P1 / P2 / P3 / P5，用户 2026-12-16：默认关、输出在 wip、先不做浏览器端 P4）**：`portal_core/profiling.py`（记录、分块写出、GPU / 进程采样）、`portal_core/profile_analysis.py`（汇总、pass 窗口、每步拆分、RTF、对比、Markdown）、`tools/profile_report.py`；配置 `runtime.profiling`（`ProfilingConfig`）；`--profile` 加在 `sim/capture.py`、`sim/live.py`、`python -m gateway`，网关会让它启动的仿真写进同一 session；打点在 `sim/capture_plan.py`、`sim/capture_session.py`、`sim/live_session.py`、`sim/rgb_capture.py`、`sim/thermal_capture.py`、`portal_core/image_stream.py`、`gateway/app.py`、`fusion_worker.py`、`hub.py`、`server.py`、`sources.py`、`sim_launcher.py`。顺带修正：运行时环境变量的布尔值原来用 `bool(字符串)` 转换（`'0'` 会变成 true），现在严格解析；可选字段也能从环境变量读取。新测试 `tests/test_profiling.py`（26 项），全套 446 OK（7 跳过）。**已验证**：回放（pass_0019 经带 profiler 的网关，`wip/data/profiles/p2_replay_check/`）；仿真（用户批准的 P3：live session `p3_live_check`，pass_0026 → reset → pass_0027，两遍都完成，探针 2 次更新、每台 LiDAR 67 圈，**reset 后多遍运行已验证**；经网关「停止」正常退出，退出码 0）。交叉核对 app_update：146.983 vs 147.011 ms、133.738 vs 133.766 ms（0.02 %）；每步未计入时间 0.19 ms；开销约每步 0.1 ms（≈ 0.06 %）。实测（桌面机，仅供参考）：pass_0026 RTF 0.107，step p50 128 ms / p95 313 ms；`lidar.returns` 每圈 p50 186 ms（worker 线程）；`thermal.synth` 每帧 p50 58 ms；扫描发布 → 融合结果 p50 67 ms / p95 200 ms；演示画面渲染 → SSE p50 22 ms；热像（合成完成）→ SSE p50 47 ms / p95 158 ms。详见 SENSOR_FUSION “Profiler” 与 FUSION_LOG 2026-12-16（profiler）。
    >
    > **行进方向改为 −X（已提交并快进合并到本地 `main`，未推送）**：用户确认真实小车沿 −X 行进。门架坐标系与所有测量几何不变，车体朝向不变（部件名、车轴编号、left/right 照旧），只把 `capture.pass` 改为 x_start 0.8 → x_end −0.8。`sim/capture_plan.py` 加 `direction` / `velocity_mps`，时长取绝对值，位置按方向推进（含 steps 运动）；`portal_core/config.py` 校验改为 x_start ≠ x_end；`evaluation/m1_lidar.py` 速度真值带符号；演示预设 `cart_follow` 沿 X 镜像，仍在车后方；查看器坐标轴标签改为“+X”（行进方向箭头本来就由融合 v_est 的符号决定）。新测试 `tests/test_capture_layer.py` `PassPlanDirection`。全套 419 OK（7 跳过）。**已验证（仿真 + 回放）**：用户批准后从网关启动 live，`hot_bearing:1:left:40`，pass_0019 x 0.8 → −0.8 完成，渲染延迟探针 2 / 1 / 2 次更新，每台 LiDAR 67 圈；`tools/run_fusion.py` 回放 v ≈ −0.25 m/s，告警 `bearing_overheat @ axle_1_left`（1.00，证据 lidar_left、thermal_left、thermal_right），TP 1 / FP 0 / FN 0，RGB 着色覆盖 87 %、热像覆盖 43 %。之后用户在同一 live 进程内继续跑到 epoch 7（pass_0023，shutdown ack），reset 后多遍可运行，各遍清单未逐一核对；该进程收到 shutdown 后 20 s 未退出，已强制结束，原因未查。另：3D 融合视图「斜视 / 俯视」预设改为与演示 overview 同向（`config/viewer.yaml`，测试 `OrbitPresetMatchesPresentation`，420 OK），画面未目视确认。详见 FUSION_LOG 2026-12-16。
    >
    > **上一批（已提交 `8563110`，未推送）**：实时仿真 reset 后，第二遍起所有 pass 都在预热阶段失败，探针看不到小车。原因是 RTX 相机包装器把 xform op 写到了根层，探针关闭后这些 op 残留下来，下一遍探针相机的位姿被叠加了两次。修复在 `sim/render_latency.py`：探针的全部 authoring 都放进 session layer，开始前检查有无残留，挂接后校验位姿。新增测试 `tests/test_render_latency.py` `ProbeCamerasAcrossPasses`，全套 408 OK（7 跳过）。用户从界面启动的仿真跑出了 pass_0011，这一遍完成，每台 LiDAR 67 圈，说明界面启动和第一遍实时采集可以工作（仿真）；修复后的多遍运行**未验证**：重启后的 pass_0015 完成，但 reset 之后的第二遍还没跑。同一批改动还包括：顶栏「■ 停止仿真」；仿真画面闪烁修复（只画已经解码好的帧）；自由视角命令 `camera`，在「仿真画面全屏」里用鼠标旋转、平移、缩放 Isaac 演示相机（`presentation.free_camera`，新测试 `tests/test_free_camera.py`）。全套 416 OK（7 跳过）。自由视角在 Isaac 中的交互**未验证**，需要重启网关和仿真。详见 FUSION_LOG 2026-12-15（续）。
    >
    > 以下为提交 `979824a`（已推送到 `origin/feat/m4-thermal-alerts`）的内容：
    >
    > - **做了什么**：M4 热像决策最小闭环；查看器重做（含界面内切换实时 / 回放、界面内配置并启动实时仿真、实时模式 3D 主视图 + 演示画面小窗、传感器全屏 + 属性面板、扫描点数滑块）；回放跳转与预取；1-DoF 运动鲁棒性评估；文档过期内容修正，本页瘦身（旧内容移至 FUSION_LOG.md）；清理已合并分支与 worktree（只剩 `main`）。
    > - **改动路径**：`fusion/decision.py`（新）、`fusion/online.py`（每圈结果加 `alert`、`alert_diagnostics`、`scan_accumulated`）、`gateway/fusion_worker.py`（转发 `alert`）、`gateway/sources.py`（`seek`、预取、`discover_runs`、实时链路可关闭）、`gateway/app.py`（`switch_source`、`list_runs`）、`gateway/server.py`（`/api/runs`、`/api/source`、`/api/sim`）、`gateway/sim_launcher.py`（新）、`sim/live_options.py`（新，启动选项契约）、`sim/live.py` / `sim/capture.py`（`--speed`，live 加 `--rgb`）、`gateway/__main__.py`（数据源工厂）、`portal_core/live_control.py`（回放专用命令 `seek`）、`portal_core/config_schema.py`、`config/fusion.yaml`（`decision`）、`config/evaluation.yaml`（`alert_accuracy`）、`config/viewer.yaml`（`replay`、`display.orbit_presets`）、`tools/run_fusion.py`（写 `alert.json`）、`evaluation/alert_accuracy.py`、`evaluation/motion_robustness.py`（新）、`viewer/index.html`、`viewer/app.js`、`viewer/style.css`（重写；`fusion_logic.js`、`projection.js`、`acquisition.js`、`pointcloud.js` 未改）、新测试 `tests/test_m4_alerts.py`、`tests/test_replay_seek.py`、`tests/test_motion_robustness.py`、`tests/test_source_switch.py`、`tests/test_sim_launcher.py`，`tests/test_live_viewer.py` 一处首页断言改为检查脚本标签（界面不再有英文“Overview”）。
    > - **结果**：单元测试 405 OK（7 跳过）。pass_0010 回放告警正确（见上表）。查看器在无头 Chrome 中对 pass_0010 网关回放截图检查：告警卡片、点击聚焦热点、温度着色、时间轴跳转、传感器九宫格（3 RGB 画面、2 LiDAR 点云、2 热像、2 声学“未采集”）均正常显示；界面内切到实时（无仿真时显示启动方法）再切回 pass_0009 / pass_0010 正常。实时模式（`sim/live.py`）连上仿真后的新查看器、以及从界面启动 Isaac 的整条路径**未验证**（需 Isaac；启动器只用假进程测过）。
    > - **下一步**：用 profiler 找实时卡顿的主要来源（`lidar.returns` 与 `thermal.synth` 在 worker 上、`app_update` 尖峰），按用户选择做优化并用 `tools/profile_report.py --compare` 对比；再经用户批准后重录 batch2（现在会是沿 −X）（`tools/thermal_batch.py`），对 22 遍跑 `tools/run_fusion.py` 与 `evaluation/alert_accuracy.py`，得到告警层的 P/R/F1 和健康遍虚警数。

- 2026-12-16（性能页历史）— **「性能」页历史记录（B2）**。分支 `feat/profiler`；profiler、性能页、历史记录与分段延迟一起提交并快进合并到本地 `main`（用户要求），未推送。
  - **来由**：用户在实时运行时用了「性能」页（pass_0028 / pass_0029，session `20261216_191316`），问能否更细、并说应该保存记录。记录本来已经写在 `wip/data/profiles/`，只是界面上看不到。给出方案后用户决定：“更细”（A1 拆自己的 span、A2 Kit 内部 profiler）不做；做 B2（页面里回看已保存记录）。
  - **代码**：`portal_core/profile_analysis.py`（`step_rows` 从 `step_breakdown` 拆出来复用、`step_series`、`pass_detail`、`windowed_trace`）；新文件 `gateway/profile_history.py`；`gateway/server.py`（`/api/profiles`、`/detail`、`/compare`、`/trace`，trace 带 `Content-Disposition`）；`gateway/__main__.py`、`gateway/app.py`（挂上 `profile_history`）；`viewer/perf_logic.js`（`stackBarsRange`、`zoomRange`、`panRange`、`ticks`；实时图也改用 `stackBarsRange`）；`viewer/index.html`、`app.js`（性能页代码整理为共用的图表和表格函数，新增历史视图与对比；补上 `frame.*.publish_to_gateway`、`fusion_cloud` 等延迟名的中文标签）、`style.css`。
  - **测试**：`tests/test_profile_panel.py` 新增 `HistoryAnalysis`、`History`（列表、详情、对比、trace、名称校验与目录限制、记录增长后缓存重载、HTTP 路由与错误码）、`ViewerHistoryLogic`（Node）。全套 467 OK（7 跳过）。
  - **目视检查**：8790 回放网关（`--replay pass_0019 --no-fusion`），`wip/explore/cdp_screenshot.py` 增加“加载后执行 JS”参数，自动切到历史记录、打开 pass_0029、对比 pass_0028、点最慢一次。截图 `wip/explore/perf_history.png`：列表显示 5 个 session；pass_0029 RTF 0.130、468 次更新、p50 121 / p95 223 ms、最慢 930 ms、GPU 显存峰值 7386 MiB；对比 pass_0028：RTF 0.095（墙钟含暂停与控制）、扫描 → 融合结果 p95 114.5 vs 79.8 ms。修了：「下载 trace」按钮样式、对比表默认只显示 20 项、线程表进程列换行。
  - **重启 8780（用户要求）**：先用 `--live --profile` 加 `PORTAL_SIM_PROFILING_SESSION=20261216_191316` 重启以续写同一 session，但结束旧网关用的是 `taskkill /T`，连带结束了它启动的仿真（PID 14052，当时空闲，pass_0030 已于 19:34:18 写完，manifest 在），新网关因此连不上。随后改为普通模式重启（无 profiler）；`/api/profiles` 列出该 session 的 pass_0028 / 0029 / 0030。教训：有由网关启动的仿真时，不要用 `/T` 结束网关。
  - **下一步**：用户在界面重新启动仿真（需要时打开「性能记录」），在「性能 → 历史记录」回看。
  - **UI 修复（用户截图）**：历史图表盖住下面的表格并撑出横向滚动条。原因：`#hist-chart` 没有 `#perf-chart` 那条 `position:absolute; width/height:100%` 规则，画布按像素尺寸显示；在缩放 1.27 的屏幕上像素尺寸 = 显示尺寸 × 1.27，每次重绘越来越大（之前截图用的缩放是 1，没发现）。修复：两个画布共用该规则，图表外框 `overflow:hidden`、相关网格列 `min-width:0`；`tests/test_profile_panel.py` 加 CSS 断言。`wip/explore/cdp_screenshot.py` 支持 `CDP_DPR`；按 1.27 截图确认画布显示 1667×260、页面无横向溢出（`wip/explore/perf_history_dpr.png`）。
  - **清理与列表显示（用户要求）**：删除测试 session `perf_page_check`、`20261216_190848`、`p2_replay_check`（均只有网关数据；p2 含当时的报告文件），保留用户的 `20261216_191316` 与真跑 Isaac 的 `p3_live_check`。列表标题改为记录里第一个事件的本地时间（MM-DD HH:MM），名字放第二行；没有仿真数据的记录变灰并注明“无仿真数据”。页面确认：“12-16 19:13 · 20261216_191316 · 网关 + 仿真”、“12-16 18:38 · p3_live_check · 网关 + 仿真”。之后用户要求也删除 `p3_live_check`（101 个文件 27.8 MB，含 report_pass_0026 / 0027）：上文 P3 验证与 0.02 % 交叉核对的原始 trace 已不在，数字只保留在本日志与 SENSOR_FUSION。现存记录只有 `20261216_191316`。
  - **端到端延迟分段显示（用户先看效果图 `wip/explore/latency_segments_mockup.png` 后确认）**：每条数据一行，分仿真内 / 传输 / 网关内 / 推送四段。网关对每条写给浏览器的消息按它带的时间戳记录 `seg.<path>.*`（`gateway/app.py` `message_origin` 改为字典并带全部时间戳，融合结果带上扫描的 `received_wall`；`gateway/hub.py` 记入队时间；`gateway/server.py` 写出时按 `profile_live.segment_samples` 记录各段）；`profile_live.latency_segments` 出表（旧记录按累计 p50 / p95 相减估算并标“估算”），实时 `profile` 事件与历史详情都带 `segments`；配置 `viewer.profile_panel.segment_colors`。页面：分段柱（按最长一行缩放）、每段数值、合计 p50 / p95、悬停显示“基于 N 条消息”，原始累计计时折叠在下面（列名改为“测量次数”，回答用户“n 是什么”）。表单独占一整行（四列网格里太窄，名字被挤成竖排）。同时修了图表悬停提示框被图表外框裁掉的问题（改为按窗口定位，靠边自动翻转）。测试：`tests/test_profiling.py` 网关两项改用新 origin 并断言分段之和 = 合计；`tests/test_profile_panel.py` 新增 `LatencySegments`（4 项）。全套 471 OK（7 跳过）。8780 网关（无仿真时）已重启；pass_0030 历史显示 7 行估算分段（演示画面 编码 15.5 / 传输 1.5 / 网关 + 推送 1.5 ms 等）。实测分段要等下一次开着「性能记录」的运行。

- 2026-12-16（性能页）— **查看器「性能」页 F1–F3**。分支 `feat/profiler`，未提交。
  - **用户决定**：先做 F1（仿真 / 网关算滚动统计、推 `profile` 事件）、F2（前端实时面板）、F3（界面开关）；单独一页；窗口 5 秒。F4（报告页）、F5（浏览器端耗时）暂不做。
  - **代码**：新文件 `portal_core/profile_live.py`（`LiveStats`、`step_stack`、`ThrottledSnapshot`、`attach`）、`viewer/perf_logic.js`、`tests/test_profile_panel.py`；`portal_core/profiling.py`（`add_listener`，监听器异常只计数）；`portal_core/config_schema.py`（`ViewerProfilePanel`）、`config/viewer.yaml`（`profile_panel`）、`portal_core/config.py`（`stack_colors` 必须正好是 `STACK_KEYS`）；`sim/live_session.py`（status 里带 `profile` 快照）；`gateway/app.py`（取出 status 中的 `profile`、`profile_payload`、`maybe_publish_profile`、`/api/sim` 带 `profiling` 状态）；`gateway/__main__.py`（`profile_panel` 进客户端配置；`sim_environment` / `sim_exited`：「性能记录」开时按需启动网关 session、仿真退出后关闭）；`gateway/sim_launcher.py`（`env_for`、`on_exit` 替代上一版的 `child_env`）；`sim/live_options.py`（选项 `profile`，默认 = `runtime.profiling.enabled`）；`viewer/index.html`、`app.js`、`style.css`（「性能」页、启动面板「性能记录」、键盘 3）。性能页沿用融合页的流订阅。
  - **测试**：`tests/test_profile_panel.py` 15 项（堆叠拆分、窗口与 RTF、序列截断、过期、监听器、节流、attach、颜色键校验、网关转发 / 去除 / 发布节流 / 过期丢弃 / 网关 session 统计、启动选项、启动器环境与退出回调、`perf_logic.js` 布局与分类（Node）、页面接线）。全套 461 OK（7 跳过）。
  - **目视检查（无 Isaac）**：`wip/explore/fake_sim_profile.py` 冒充仿真，在 8765 上发布 status，把 `p3_live_check` 录下的仿真事件按原节奏重放进 `LiveStats`（两遍之间的空档压缩到 0.25 s）；网关 `--live --profile --port 8790`。无头 Chrome 的 `--screenshot` / `--timeout` 用虚拟时间，截图时还没收到每秒一次的 `profile` 事件（第一次截图显示“未在记录”）；改用 `wip/explore/cdp_screenshot.py`（DevTools 协议，按真实时间等待）。截图 `wip/explore/perf_page.png`：RTF 0.117、每次更新 p50 124 / p95 308 ms（超过 250 ms 阈值高亮）、堆叠图、组成表（渲染与引擎 81 %、热像回调 11 %）、后台线程表（热像合成 p50 55 ms、LiDAR 回波处理 p50 178 ms）。修了两处：KPI 行在可滚动的竖向 flex 里被压成 0 高度（子元素 `flex-shrink: 0`）；纵轴 “ms” 与刻度重叠（单位移到标题）。融合页截图 `wip/explore/fusion_page.png`：启动面板有「性能记录」。期间用户的 8780 网关（实时模式）也连上了假仿真，结束后已关闭假仿真并用新代码重启 8780。
  - **F3 验证（无 Isaac）**：`wip/explore/fake_isaac/python.bat` 只打印参数与环境变量；网关 `--live --port 8791 --no-fusion`，`ISAAC_SIM_DIR` 指向它。开：启动前 `recording=False` → 启动后 `True`（session `20261216_190848`），子进程收到 `--profile`、`PORTAL_SIM_PROFILING_ENABLED=1` 与同一 session；子进程退出后 `recording=False`。关：子进程收到 `PORTAL_SIM_PROFILING_ENABLED=0`，网关不记录。
  - **未验证**：真 Isaac 实时运行时的性能页（需用户批准）；浏览器端解码与绘制耗时（F5）。
  - **下一步**：用户批准后在界面打开「性能记录」启动一遍，看性能页随过车更新。

- 2026-12-16（profiler）— **Profiler P1 / P2 / P3 / P5**。分支 `feat/profiler`（自 `main` `535e210`），未提交。实现者 Claude，无独立评审轮。
  - **用户决定**：做 P1（核心）、P2（网关）、P3（仿真）、P5（报告与文档），浏览器端 P4 暂不做；用途为实时卡顿和延迟（逐帧时间线、端到端延迟）与整体吞吐 / RTF（汇总对比）；默认关；输出放 `wip/`。
  - **与计划的偏离**：计划写的是“`loop_timing` 改为从 profiler 计算”；实际保留 `loop_timing` 原样，profiler 独立记录，报告工具做交叉核对。这样关闭时录制与 `loop_timing` 一定不变；manifest 只多 `resolved_config.runtime.profiling`。
  - **代码**：新文件 `portal_core/profiling.py`、`portal_core/profile_analysis.py`、`tools/profile_report.py`、`tests/test_profiling.py`；`portal_core/config_schema.py`（`ProfilingConfig`，`RuntimeConfig.profiling`）；`portal_core/config.py`（环境变量按 schema 类型解析：布尔严格解析，可选字段解包；原来 `type(default)(value)` 对布尔会把 `'0'` 读成 true，对默认 None 的字段会抛 TypeError）；打点见 SENSOR_FUSION “Profiler”；`gateway/hub.py` 新增 `get_entry()` 与 `sse_latency_name()`，`get()` 不变；`gateway/sim_launcher.py` 新增 `child_env`；`gateway/fusion_worker.py` 队列条目加提交时间（内部）；结果里的 `_origin_wall` 仅在开启时加入，并在 `Gateway._on_fusion` 中取出，不会发给浏览器。
  - **测试**：`tests/test_profiling.py` 26 项（关闭时无记录且载荷不变、嵌套与异常、环形缓冲溢出、trace 格式、分块写出、GPU 采样降级与解析、环境变量、网关路径与 SSE 写出、`drive_pass` 每步一个 step、图像流 span、`--profile` 映射、分析与报告）。全套 446 OK（7 跳过）。
  - **P2 回放验证**：`--replay pass_0019 --background pass_0004 --profile --port 8790`（不影响 8780），SSE 读取脚本模拟浏览器，速度 1.0。融合处理 134 圈；读取到 scan 134、frame 518、fusion 134、fusion_cloud 9。按 1.0 倍速回放时融合跟不上：`fusion.process` p50 65 ms / p95 275 ms，队列最多 415 条，扫描 → 融合结果 p50 3.9 s（与已知“回放约 0.36× 实时”一致）。span 开销实测 1.4 µs。报告 `wip/data/profiles/p2_replay_check/report/`。
  - **P3 仿真验证**（用户选择 P3 即批准该次运行）：8780 网关以 `--live --background pass_0004 --profile` 重启（session `p3_live_check`），`/api/sim` 启动 `--speed 0.25 --rgb on --defect hot_bearing:1:left:40`，日志 `runs/sim_live_logs/live_20261216_183811.log`。pass_0026 完成（67 / 67 圈，71.0 s 活跃墙钟）→ reset → pass_0027 完成（探针 2 / 1 / 2 次更新，67 / 67 圈，64.9 s）：**reset 后多遍已验证**。`/api/sim` stop 后退出码 0（30 s 内）。两个进程写入同一 session（gateway 49 块、sim 44 块，0 丢弃）。
  - **报告**（`tools/profile_report.py p3_live_check --pass pass_0026 --compare p3_live_check --compare-pass pass_0027`）：468 步，RTF 0.107（pass_0027：0.117），step p50 128 ms / p95 313 ms / 最大 1599 ms（第一次更新）；每步平均 app_update 147.0 ms、thermal.callback 14.9、capture_check 4.8、rgb.callback 4.2、pose 2.1、presentation.grab 1.3、lidar.callback 1.2，未计入 0.19 ms。worker：`lidar.returns` 每圈 p50 186 / p95 368 ms，`lidar.queue_wait` p95 313 ms，`thermal.synth` 每帧 p50 58 / p95 167 ms，`thermal.write` p50 45 ms，`rgb.jpeg_encode` p50 7.5 ms。端到端：scan.publish_to_gateway p50 11 / p95 42 ms，scan.publish_to_fusion_result p50 67 / p95 200 ms，frame.presentation.render_to_sse p50 22 / p95 44 ms，frame.rgb.render_to_sse p50 13 / p95 40 ms，frame.thermal.render_to_sse p50 47 / p95 158 ms（起点是合成完成）。GPU 显存峰值 6984 MiB，sim 进程 CPU 平均 413 %。交叉核对 app_update 146.983 vs 147.011 ms、133.738 vs 133.766 ms（0.02 %）。span 开销 2.6–3.0 µs，约每步 36 个事件 ≈ 0.1 ms（≈ 0.06 %）。当时有 3 个浏览器连接（用户标签页 + 读取脚本）；两遍墙钟差 6 s 不由 profiler 开销解释。
  - **未做 / 未验证**：浏览器端解码与绘制耗时（P4）；离线 `sim/capture.py --profile`（只测了纯 Python 的 `drive_pass` 打点，没跑 Isaac）；热像 `rendered_wall` 是合成完成时间（未改契约）。
  - **下一步**：用这些数据决定优化方向（例如 `lidar.returns` 与 `thermal.synth` 的 worker 耗时、`app_update` 尖峰），改完用 `--compare` 做同条件对比。

- 2026-12-16 — **小车行进方向改为 −X**。分支 `feat/m4-thermal-alerts`，基于 `8563110`（上一批改动已提交，未推送）；本次改动提交后快进合并到本地 `main`（用户要求），未推送。
  - **来由**：用户在回放查看器（pass_0010）里看后指出方向反了，并在选项中确认“实际行驶方向要反过来”（不是显示问题，也不是车头朝向问题）。`config/lab_room.yaml` 原注释写明 +X 是暂定方向，真实方向未知。
  - **决定**：门架坐标系（+X 沿轨道、+Y left）和所有测量几何不动，车体朝向不动（部件名、车轴编号、left/right 都按车体坐标，不受影响）。只改运动：`capture.pass.x_start` 0.8、`x_end` −0.8；`speed_mps` 仍是正的大小，方向 = sign(x_end − x_start)。
  - **代码**：`sim/capture_plan.py`（`direction`、`velocity_mps`，`duration_move` 取绝对值，`cart_x_array` 按方向推进，steps 截断用行程绝对值）；`portal_core/config.py`（`x_start < x_end` 改为 `x_start != x_end`，并放到 step_m 校验之前）；`evaluation/m1_lidar.py`（速度真值带符号，`truth_mps` 为负）；`config/presentation.yaml` `cart_follow` 的 eye/target 沿 X 镜像（eye [0.55, 1.25, 0.85]，target [−0.15, 0, 0.15]），仍在车后方；`viewer/app.js` 坐标轴标签“+X 行进方向”改为“+X”。注释更新：`config/portal.yaml`、`lab_room.yaml`、`presentation.yaml`、`viewer.yaml`、`sim/scene.py`、`viewer/pointcloud.js`、`portal_core/config_schema.py`；文档 PROJECT_SPEC“坐标系与单位”、SENSOR_FUSION §3。
  - **已核对，不用改**：融合的运动估计（`fusion/motion.py` 自相关滞后范围 ±max_lag，配准增量对称，累积冻结用 |v|）、运动补偿（`fusion/projection.py`、`rgb_colour.py`、`thermal_map.py` 都用带符号 v_est）、热点与部件关联（`centroid_rel` 相对车体中心，按车体坐标）、查看器跟踪框方向箭头（`b.v_est > 0 ? 1 : −1`）、渲染延迟探针（位置取 `plan.cart_x(0.0)`）、live 的 reset（回到 `cart_x(0.0)`）。
  - **测试**：`tests/test_capture_layer.py` 的 `PassPlanEquivalence` 改成带方向；新增 `PassPlanDirection`（反向与正向镜像、steps 反向落在网格上并停在终点、零行程被拒绝）；`tests/test_render_latency.py` `StepsMotion` 的单调性按方向判断；`tests/test_fusion_view.py` 假 manifest 补上 x_start/x_end。全套 419 OK（7 跳过）。
  - **旧仿真进程**：端口 8765/8766 被 15:54 从界面启动的 live 进程（PID 22900，旧配置，空闲在 pass_0018 completed）占着，新进程启动即退出（`runs/sim_live_logs/live_20261216_172856.log`，`OSError 10048`）。该进程日志 `live_20261216_155423.log` 显示 pass_0018 完成（探针 2 次更新，67 圈），以及大量 `camera` 命令 completed，即用户已在 Isaac 中使用自由视角（仿真）。用 control 端口的 `shutdown` 命令正常关闭（ack ok），再从网关 `/api/sim` 启动。
  - **沿 −X 过车（用户批准，仿真）**：`sim/live.py --speed 0.25 --rgb on --defect hot_bearing:1:left:40`，日志 `runs/sim_live_logs/live_20261216_173329.log`。pass_0019 manifest plan x 0.8 → −0.8、窗口 [1.0, 7.4] s；探针 writer 2 次更新（33.3 ms）、get_data 1 次、热像 multi-tick 2 次；每台 LiDAR 67 圈；sim 7.75 s 用 63.7 s 墙钟。
  - **回放融合**（`tools/run_fusion.py --replay pass_0019 --rate 0 --background pass_0004 --output-root wip/data/m4`，134 圈，25 s 墙钟，numpy 后端）：运动段 v ≈ −0.25 m/s（末尾停车降到 −0.007）；累积 20383 点；告警 `bearing_overheat @ axle_1_left` 分数 1.00，证据 lidar_left、thermal_left、thermal_right；热点 centroid_rel x −0.268、delta 43.8 °C、关联 bearing_1_left；RGB 着色覆盖 87.3 %，热像覆盖 43.5 %；14 个周期超 100 ms 预算（rate 0 快放，非实时）。`evaluation/alert_accuracy.py pass_0019`：TP 1 / FP 0 / FN 0。
  - **未验证**：同一 live 进程内 reset 后的第二遍。pass_0004 空轨背景对 −X 过车可用（本次即用它）。
  - **3D 融合视图方向**（用户截图：3D 融合视图与 Isaac 演示画面看的方向相反）：`viewer.display.orbit_presets` 的「斜视」yaw −135° / 仰角 28° 在 −X −Y 侧，演示 overview eye−target (2.15, 1.85, 1.2) 在 +X +Y 侧，对应 yaw 40.7°、仰角 22.9°。改为斜视 yaw 41 / 仰角 23，俯视 yaw −90 → 90（屏幕右 = −X，与 overview 中小车向右走一致）。新增 `tests/test_fusion_view.py` `OrbitPresetMatchesPresentation`（默认轨道视角与默认演示预设方向差 < 3°）。全套 420 OK（7 跳过）。网关以 `--live --background pass_0004` 重启，仿真进程 6620 保留并重连；`/api/config` 返回新预设。无头 Chrome 截图在实时页面上超时，**画面未目视确认**，需用户刷新页面看。注意：重启后的网关不拥有这个仿真进程，界面「停止仿真」对它无效，需用 control `shutdown`。
  - **多遍与关闭**：用户随后在同一进程内跑到 epoch 7（shutdown ack 报 pass_0023），pass_0020 曾暂停；各遍清单未逐一核对。用户反馈“出问题了”（未描述现象），要求关掉仿真并重启前端：control `shutdown` ack ok，但 kit 进程 20 s 未退出，`taskkill /T /F` 结束（PID 6620 → 21868 → 10584），原因未查。网关日志只有一条浏览器连接 `ConnectionResetError 10054`。网关以 `--live --background pass_0004` 重启，无仿真连接。
  - **下一步**：问清用户看到的问题；核对 pass_0020–0023 的 manifest（completed、扫描数、探针）；查 shutdown 后 kit 不退出的原因。

- 2026-12-15（续）— **修复：实时仿真 reset 后第二遍起无法运行**。分支 `feat/m4-thermal-alerts`，未提交。
  - **现象**（用户从新界面启动 `sim/live.py --speed 0.25 --rgb on --defect hot_bearing:1:left:43`，日志 `runs/sim_live_logs/live_20261215_103230.log`）：pass_0011 完成，探针实测渲染延迟 writer 路径 2 次更新、get_data 路径 1 次、热像 multi-tick 30 Hz 2 次；reset 之后 pass_0012、0013、0014 都在预热阶段报错 `render latency probe inconsistent (instrument path): 0 probe changes for 2 pose changes`，探针每帧的小车像素数都是 0。三遍都写了 completed=false 的清单，扫描数为 0。
  - **根因**：`RtxCamera(...)` 会调用 XformPrim 的 `reset_xform_op_properties`，把 translate/orient/scale 和 xformOpOrder 写到当前 edit target（根层）。探针的 `close()` 只从 session layer 删除 prim，根层留下了一个 over。下一遍 `Define` + `AddTransformOp` 时，matrix 被追加到残留的 op 后面，相机位姿被叠加了两次，因此看不到小车。离线 `sim/capture.py` 每个进程只跑一遍，所以以前没有暴露。纯 USD 复现脚本 `wip/explore/probe_stale_ops.py`：第 1 遍 (3, −2, 1.5)，close 后 prim 仍在，第 2 遍 (6, −4, 3)，op 顺序为 [translate, orient, scale, transform]。
  - **修复**：`sim/render_latency.py` 新增 `place_probe_cameras` / `remove_probe_cameras`。RtxCamera、CameraSensor、writer 和 annotator 的挂接都放在 session layer 的 EditContext 里完成；开始前如果探针 prim 已在舞台上就报错；挂接后校验本地变换是否等于放置位姿，偏差 > 1e-6 报错，失败时清理已建的相机；`close()` 释放 sensor 引用。SENSOR_FUSION “Time base” 一节补了多遍说明。
  - **测试**：`tests/test_render_latency.py` 新增 `ProbeCamerasAcrossPasses`，用 `_load_pxr` 纯 USD，覆盖 3 遍放置/删除后无残留且位姿正确、根层残留时报错、偏离位姿时报错并清理。全套 408 OK（7 跳过）。
  - **未验证**：修复后在 Isaac 中连续多遍运行（需要重启仿真进程让新代码生效；正在运行的进程仍是旧代码，根层残留也还在）。
  - **查看器**（用户反馈“哪来的停止”）：「■ 停止仿真」原来只在仿真面板里，仿真连上后面板默认收起，找不到。现在只要由查看器启动的进程处于启动中或运行中，顶栏就显示 `btn-sim-stop`；点击前先确认，停止后面板自动打开，可以重新启动。另外修了一处：页面以回放打开、再切到实时时，`/api/sim` 原来不轮询，现在只要数据源是实时就轮询。无头 Chrome 截图确认顶栏按钮显示；`tests.test_live_viewer`、`tests.test_sim_launcher` 共 45 OK。
  - **下一步**：在界面上停止并重新「启动」仿真，跑一遍 → 重置 → 再跑一遍，确认第二遍日志出现 `[capture] RTX render latency 2 updates`。
  - **用户随后重启仿真**（日志 `runs/sim_live_logs/live_20261215_155603.log`，已含探针修复）：pass_0015 完成，探针 2 / 1 / 2 次更新，每台 LiDAR 67 圈。截至本条，reset 后的第二遍还没跑。
  - **仿真画面闪烁**（用户反馈）：「仿真画面全屏」在画布上画 `<img>`，每帧换 `src` 后在解码完成前 `img.complete` 为 false，画布被清空并显示「尚未收到仿真演示画面」，每帧都闪一次。修复方法：在后台用 `new Image()` 解码，只画已经解码好的最新帧（`simFrameCache`）；叠加层使用这一帧自己的相机位姿。只改了查看器。
  - **自由视角**（用户要求“像 Isaac 视口一样操控”）：新增命令 `camera {eye, target, focal_mm, settle}`（`portal_core/live_control.py`：`COMMANDS` / `BROWSER_COMMANDS`、状态不变、`free_camera_limits`、`_parse_camera`），`config/presentation.yaml` 加 `free_camera`（焦距 4–100 mm、距离 0.15–20 m、包围盒、拖动时 `drag_still_updates` 2），schema `PresentationFreeCamera`。`portal_core/camera.py` 加 `free_presentation_camera_calibration` 和 `FREE_VIEW`；`sim/presentation.py` 加 `set_look_at`。`sim/live_session.py` 维护 `free_cam`：`view` 清除自由视角；帧和状态的 preset 报 `free`，`camera` 给出自由位姿；时间不推进时按 settle 渲染静帧；拖动产生的命令不写日志。网关 `Gateway(free_camera=…)` 校验后转发，客户端配置带上限值，回放拒绝 `camera`。查看器在全屏模式下：左键拖动旋转，右键、中键或 Shift 拖动平移，滚轮缩放，双击回到预设；同一时间只有一条命令在途，只发最新位姿。
  - **测试**：新增 `tests/test_free_camera.py`（8 项：合法与非法参数、状态、上限递增、标定投影、网关转发与拒绝、客户端配置、回放拒绝）。全套 416 OK（7 跳过）。
  - **过车信息「渲染延迟（实测）」在实时模式下一直显示“—”**：实时模式的 meta 在预热探针运行之前就发出了，值实际在 `status.render_latency` 里。现在优先读 meta（回放的清单），没有时读 status；对 pass_0015 显示 33.3 ms。无头 Chrome 也确认「仿真画面全屏」能稳定显示已解码的帧。pass_0015 注入 `hot_wheel:2:right:40`，告警为车轮过热、第 2 轴右侧，正确（仿真）。
  - **未验证**：自由视角在 Isaac 中的实际交互和响应速度。网关和仿真都需要重启才能加载新代码；重启网关会连同它启动的仿真一起停掉。
  - **画质排查**（用户反馈“3DGS 质量变差”）：
    - 资产没有变差：`projectroom_gs_cart_removed` 保留了 99% 的高斯点，3 阶 SH 完整（`sim/gs_edit.py` 过滤时保留每个点的全部数组）。原始模型 PSNR 22.3、SSIM 0.74。源资产的 README 说明 Isaac RTX 渲染与 gsplat/Spark 不同，且 Isaac 渲染没有验证过。
    - 原因是 Isaac 的 `apps/isaacsim.exp.base.kit` 设置了 `rtx.post.dlss.execMode = 0`（Performance），项目没有覆盖。
    - 网关在我重启后跑的是新代码；用户批准跑对比实验后，我通过 `/api/sim` 正常停掉了仿真（退出码 0）。
  - **渲染对比实验**（用户批准，仿真）：`wip/explore/render_quality_compare.py`，详细区域对比用 `wip/explore/rq_detail.py`。
    - 方法：静止场景，小车在门架下方，时间轴播放（Replicator 只在播放时采集；时间轴停止时 `get_data` 返回空数组），关闭主循环限速（开着时空跑一次更新约 15.6 ms，即 60 Hz 上限）；每种组合只建一个 render product，预热 30 次、计时 20 次。清晰度 = 中心 1:1 裁剪的拉普拉斯方差；与默认的平均差值底噪约 3.8（时间噪声），这个指标没有参考价值。
    - 第一次运行超过工具的 10 分钟上限被终止，结果没有写盘；改为每个相机写一次后在后台重跑。
    - 结果（`wip/data/render_quality/20261215_180639/results.json`；空场景每次更新 9.1 ms）：
      - 演示相机 720p：默认 682 / 19.3 ms，单独设 Performance 682 / 18.0，Balanced 804 / 18.8，Quality 906 / 24.2，原生 + TAA 686 / 20.6，原生不抗锯齿 687 / 21.8，rtxaa 1214 / 30.7，全局 Quality 903 / 23.3。
      - 演示相机 1080p：默认 556 / 29，Quality 686 / 33，rtxaa 866 / 50。
      - rgb_top live：153 / 19.0，Quality 179 / 21.6，rtxaa 195 / 30.0。
      - rgb_top dataset：79 / 39.3，Quality 94 / 53.8。
    - 结论：按 render product 设 `dlss:execMode` 有效（单独设 Quality 与全局 Quality 一致，单独设 Performance 与默认一致）；`aa:op` 设成 none 或 taa 没有效果。目视对比：演示相机用 rtxaa 时道砟、车轮、门架明显更清楚，Quality 次之；RGB 仪器差别很小，受 3DGS 本身限制。
    - 无效数据：反复创建、销毁 render product 导致显存一直增长，最后耗尽（`run.log` 中 `ERROR_OUT_OF_DEVICE_MEMORY`）。rgb_top_dataset 的 rtxaa（2056 ms）和全局 Quality（497 ms），以及 rgb_left_dataset 的全部组合（144–448 ms，其中 3 组没有出图）都不能用。
    - 这些耗时是单个 render product 在静止场景下测的，不等于实时过车时的整体负载。
  - **待用户决定**：演示相机采用哪种设置（建议 rtxaa 或 Quality，按 render product 设置，配置写在 `presentation.yaml`）；RGB 仪器是否改动（会影响录制数据，以前的录制不能直接对比）。

- 2026-12-15 — **M4 热像决策最小闭环、查看器重做、回放跳转与预取、运动鲁棒性评估、文档整理**。分支 `feat/m4-thermal-alerts`（自 `main` `4683033`），未提交。实现者 Claude（用户决定本次不安排独立评审）。
  - **仓库清理**：删除 37 个已合并的过期 worktree 与除 `main` 外的全部已合并本地分支（用户批准）。portal_sim-27 / 29 的未提交改动（M2 早期两版）存档在 `wip/archive/worktrees/`。**事故**：删除前只检查了未跟踪文件，没查被忽略的文件，某 worktree 的 `wip/m3eval/batch2`（22 遍 Isaac 录制与 `m3_t6_t7_report.md`）被删除且无法恢复。可用 `tools/thermal_batch.py` 按种子与配置原样重录（需 Isaac 与用户批准）。
  - **M4**：`fusion/decision.py`（热点 → Alert JSON，规则、弃权、去重、证据、分数定义见 SENSOR_FUSION “Thermal decision and Alert JSON”）；`config/fusion.yaml` `decision`；`OnlineLidarFusion` 每圈结果加 `alert`、`alert_diagnostics`、`scan_accumulated`；网关转发 `alert`；`tools/run_fusion.py` 写 `alert.json` / `alert_diagnostics.json`；`evaluation/alert_accuracy.py`（`config/evaluation.yaml` `alert_accuracy`）。pass_0010 CPU 回放（`--rate 0 --background pass_0004 --output-root wip/data/m4`，53 s 墙钟，0 圈超预算）：`bearing_overheat @ axle_1_left`，分数 1.00，证据 lidar_left、thermal_left、thermal_right；TP 1 / FP 0 / FN 0。
  - **回放**：`seek {t}`（回放专用，实时链路直接拒绝）；工作线程预取（`viewer.replay.prepare_threads` 6、`lookahead_items` 48）。逐项准备成本（pass_0010）：RGB 显示 JPEG 120 ms/帧（PNG 解码 102 ms）、热像预览 19 ms/帧、扫描 1 ms。整遍不限速回放约 60 s → 21 s（0.36× 实时），跳到 3 s 约 6 s。
  - **查看器重做**：`viewer/index.html`、`app.js`、`style.css` 重写（布局见 SENSOR_FUSION §7 “Viewer redesign”），新增 `viewer.display.orbit_presets`。无头 Chrome（CDP 截图）对 pass_0010 网关回放检查：开始、跳转、告警卡片聚焦热点、温度着色、传感器九宫格与热像读温均正常；首轮截图发现并修复：测温覆盖显示 0 %、分数条不显示、暂停时切到传感器页 RGB 无画面。实时模式未验证。
  - **数据源切换**（用户要求“UI 上应该可以选 live”）：网关运行中切换实时 / 任一录制（`POST /api/source`，`GET /api/runs` 只读观测清单键），旧数据源的迟到消息按令牌丢弃；实时模式主视图保持可旋转 3D，Isaac 演示画面为小窗；无仿真时显示 `sim/live.py` 启动命令（浏览器不能启动 Isaac）。`tests/test_source_switch.py`。无头 Chrome 验证：replay → live（未连接）→ pass_0009 → pass_0010。
  - **界面启动仿真、传感器页重做、扫描点数**（用户要求）：实时仿真面板选配置后点「启动」（`gateway/sim_launcher.py` 子进程，`sim/live_options.py` 校验，`viewer.sim_launch`）；传感器页网格 + 总览，点开全屏 + 属性面板；图层菜单当前扫描着色与每圈点数。边界测试 `test_fusion_and_gateway_never_read_generation_temperatures` 起初拦下网关读取温度表，选项契约因此放在 sim 侧。`tests/test_sim_launcher.py`（假进程）。Isaac 启动未实测。
  - **运动鲁棒性**（合成）：`evaluation/motion_robustness.py`，结果见 SENSOR_FUSION “Not implemented yet” 运动自由度一行；参与累积的扫描比例随夹具规模变化大（速度波动场景 0.50 ↔ 0.74），只报告不断言。
  - **文档**：FUSION_STATE 改为一页现状，原内容移入本文件；AGENTS.md 路由加 FUSION_LOG；PROJECT_STRUCTURE §2 与阶段表、ENGINEERING_STANDARDS §3/§4/§7、SENSOR_FUSION（第 9 阶段阈值、未实现表、M4、§7、§9、乱码标题）、PROJECT_SPEC GPU 后端说明按代码修正。
  - **测试**：全套 405 OK（7 跳过）；新增 `tests/test_m4_alerts.py`、`tests/test_replay_seek.py`、`tests/test_motion_robustness.py`；`tests/test_live_viewer.py` 首页断言由英文 “Overview” 改为检查脚本标签（有意的界面变化）。
  - **下一步**：用户批准后重录 batch2，计算告警层 P/R/F1。

- 2026-12-14 — **M3 热点规则（用户决定 2026-12-14；D2 仍为占位；不启动 M4）**。分支 `fix/m3-hotspot-rules`（自本地 `main` `8f78484`），仅本地提交，未推送、未合并。
  - **规则**（`fusion/thermal_map.py`、`portal_core/thermal.py`、`config/fusion.yaml`、契约文档、查看器仅显示）：
    - (1) `min_voxels` 3 → **12**：batch2 在 apparent_rise 12 下的泄漏碎片为 1–10 体素（最大 10），真实故障簇 ≥ 68；12 去除全部碎片并留 1 体素余量（8 余 2 个虚警、10 余 1 个）。
    - (2) 按表观温升判定：`delta_vs_median_c` 15 → `apparent_rise_c` **12.0 °C**（融合只知道表观温度）；由占位故障规格推出：min（部件发射率 × 最小真实温升）= 热车轮 0.85 × 15 = 12.75 °C，留 0.75 °C 给 NETD / 模糊；`tests/test_m3_hotspot_rules.py` 对照 `temperatures.yaml` 校验该关系。
    - (3) 部件关联：质心落在重叠的部件球内时取中心最近者（并列取小球，故轴承优先），其余包含部件作为 `part_candidates`（契约增量字段 `HOTSPOT_OPTIONAL_KEYS`，旧录制可缺）；查看器显示 “alt: …”。
  - **复评 batch2（CPU 回放，未重录）**：热轴承 10/10 → 10/10、定位 3.6/9.3 → 3.9/9.3 mm、虚警 0 → 0；热车轮 **9/10 → 10/10**、定位 31.8/**99.3 → 30.7/34.1** mm、虚警 **33 → 0**；无故障 0 → 0。热车轮每遍热点 0–14 → 1–5，均关联到故障车轮（环被 26 邻域间隙分割成多簇；同部件合并为可选后续，未做）。产物 `m3_t6_t7_report.md` 新增一节。
  - **测试**：全套 370 OK（7 跳过）；新增 `tests/test_m3_hotspot_rules.py`（温升关系、16.1 °C × 0.85 用例、min_voxels 边界、关联与候选、查看器标签）。
  - **下一步**：协调者核验合并；D2 温度确认后按测试中的关系重算 `apparent_rise_c`。
- 2026-12-14 — **M3 评审第 1 轮修复 + T6 热像精度评估 + T7 成本**。分支 `feat/m3-eval`（自本地 `main` `d5a3da6`），仅本地提交，未推送、未合并。
  - **评审修复（DeepSeek 第 1 轮，3 major + 4 minor，`109105a`，每项有确定性回归测试 `tests/test_m3_review_fixes.py` 等）**：
    - (M1) 热像时间对齐容差按实际投递速率缩放（meta `streams.<s>.preview_hz`，live / capture --live / 网关回放发布）；pass_0010 预览节拍下无热像帧的扫描 64/129、覆盖 32.4 % → 0/129、42.3 %（离线 42.5 %）。
    - (M2) `FrameSchedule` 槽 / 窗口容差 = 网格周期 × 1e-3；此前 1 ns 容差使每遍丢 1 帧 30 Hz 热像（same_slot，200/201，T2 曾误记为 multi-tick 抖动）；批量 22 遍全部 201/201，RGB 仍 154。
    - (M3) 网关热像健康按预览速率与 seq 步长计数（收到 10 → 缺失 0）。
    - 次要：PNG 写失败时回滚帧索引；`Run.load_rgb` / `frame_jpeg` 拒绝热像流；调色板单一配置来源 `sensors.thermal.palettes`，经 `/api/config` 下发查看器，JS 与 Python 逐值对比测试；墙钟预算测试改为 `PORTAL_SIM_PERF_TESTS=1` 才运行（默认套件保留确定性规模检查），`close()` 活性上限放宽；`tools/bench_fusion.py` 新增阶段 `9_thermal`。
    - 另：get_data（展示）延迟测量不一致时只记录（`get_data_error`），不再使录制失败（批量中曾出现 2/3 次更新）。
  - **T6**：`synth/thermal_batch.py` + `tools/thermal_batch.py`（D9 批量，种子记录，可续跑，输出在 `wip/m3eval/batch2`，不写共享 runs）、`evaluation/thermal_accuracy.py`（真值只在 evaluation/）。22 遍（热轴承 10、热车轮 10、无故障 2）：热轴承 **10/10** 检出、定位中位 3.6 / 最大 9.3 mm、0 虚警、故障体素融合 − 真值 −0.03 °C；热车轮 **9/10**（漏检 pass_0018：+16.1 °C × 发射率 0.85 ≈ 14 °C < 阈值 15 °C）、定位中位 31.8 / 最大 99.3 mm、**33 个虚警**（集中在车轮遍：3–10 体素的同温泄漏碎片，`min_voxels` 3 允许；轴承球位于轮毂内导致部件关联歧义）；无故障遍 0 虚警。表与图：产物 `m3_t6_t7_report.md`。阈值与部件关联为用户待定项（未改融合）。
  - **T7**：仿真成本（RTX 5080，按次实测）：数据集 LiDAR+3 RGB → +2 热像 RTF 0.114 → 0.103（每更新 145.5 → 160.9 ms），LiDAR → +热像 0.642 → 0.428，live 0.198 → 0.178；板卡显存（峰值 − 空闲）6.4 → 6.7 GB（数据集）、4.1 → 4.7 GB（live）；合成每帧 38–44 ms（每相机一工作线程，不占循环）。融合（numpy CPU，pass_0010）：`9_thermal` p50 3.5 / p95 4.3 ms，每周期 p50 34.6 / p95 40.3 / 最大 49.1 ms（预算 100 ms，0 超；无热像 24.2 / 34.4 / 44.2）。
  - **文档漂移修复**：删除对已移除 `tools/check_lidar_background.py` 的现行引用；`sim/capture.py`、`sim/scene.py`、`tools/audit_scene.py` 用法改为 `$env:ISAAC_SIM_DIR`；ENGINEERING_STANDARDS 测试数与确定性单测规则更新。
  - **测试**：全套 362 OK（7 跳过：6 个既有 + 1 个按需性能测试）。
  - **下一步**：用户决定热点阈值 / `min_voxels` / 部件关联后复跑 `evaluation/thermal_accuracy.py`（批量可复用）；协调者核验并合并。
- 2026-12-14 — **M3 集成：合并新 main（渲染状态时间）+ T4 + T5，热像同机制打标，T3 接线，验证遍**。分支 `feat/m3-thermal`，仅本地提交，未推送、未合并到 main。
  - **合并**：`main` 08a5299（冲突：配置/schema/采集会话均为双方新增，全部保留；`PassMotion` 字段顺序修正）、T4 `feat/m3-thermal-fusion-agy` 8261ee5（冲突：文档与配置消费清单，保留双方；SENSOR_FUSION 第 8 行取 T4 新版）、T5 `feat/m3-thermal-viewer` c841d53（无冲突）。RGB 着色在 pass_0009 回放上逐位一致（rows/rgb/count/coloured/range_m 与 cart_cloud）。
  - **热像渲染状态时间（实测，不假设）**：探针为每个多 tick 渲染频率增加一台同频探针相机；开/关两次位姿变化落在不同更新相位（`hold_updates` 9，奇数；配置校验 k=2），区间相交唯一。实测 30 Hz 多 tick 路径 **2 次更新（33.3 ms）**；`ThermalCapture` 按渲染状态时间门控与打标（`delivered_sim_t`、`render_latency_s`）。阶跃趟 `check_render_latency`：热像左右 `[−33, 0] ms`（含 0，OK），RGB `[−16, 0]`、LiDAR 含 0。
  - **T3 接线**：`portal_core.thermal.live_frame`（仿真与网关回放共用的 live 热像帧）；网关回放按录制预览档与预览频率发送热像帧；`tools/run_fusion.py` 回放以 30 Hz 全分辨率 °C 喂融合并输出热像图层/热点；网关融合工作线程按点云相同抽稀转发融合热像图层（仅转发）；`sim/capture.py`、`sim/live.py` 新增 `--defect TYPE:AXLE:SIDE:DELTA_C`。
  - **验证遍（共享 runs，新增，旧趟保留）**：`runs/pass_0010`（Basler 3 RGB + 2 热像 + LiDAR，`hot_bearing` 1 left +40 °C）：manifest 记录延迟（writer 2 / get_data 1 / multi-tick 30 Hz 2），LiDAR 67/67、RGB 154×3、热像 200/200（期望 201，multi-tick 一次 tick 抖动，如实记缺失，同 T2），无 INCOMPLETE；LiDAR 偏移 0 ms；RTF 0.103（75.3 s 墙钟，录制档 PNG）。离线回放热点：**1 个，bearing_1_left**（部件距离 0），峰值 70.7 °C，Δ +43.8 °C（参考 26.8 °C），83 体素；热像覆盖 42 %；0 周期超预算（p95 43.9 ms）。
  - **Live 浏览器检查**（`sim/live.py --defect` + `gateway --live --background pass_0004` + 查看器，仅本人进程，结束后全部停止）：融合视图温度着色、热点 #0 bearing_1_left 70.6 °C / Δ +43.7 °C / 60 体素、色标 20–71 °C；热像流 100 帧预览（15 Hz）；live 遍 LiDAR 偏移 0 ms，RTF 0.178。截图产物 `m3_live_fusion_thermal.png`。
  - **测试**：全套 350 OK（6 跳过）；新增 `tests/test_m3_integration.py`（live 帧契约、网关回放热像、回放喂热像、热像图层抽稀转发）与 multi-tick / 掩码 / `--defect` 用例。
  - **局限**：live 融合只得到 15 Hz 160×120 辐射网格（T0 契约 D6），覆盖率与体素数低于离线；温度全部为占位值（PLACEHOLDER）。
  - **下一步**：协调者核验并合并；之后 T6（评估）与 T7。
- 2026-12-14 — **RTX 渲染延迟：所有 RTX 样本改记“渲染状态时间”（用户决定 2026-12-14，方案 B）**。分支 `fix/rtx-render-latency`（自本地 `main` `a294fa1`），仅本地提交，未推送、未合并；`fusion/` 零改动。设计见 SENSOR_FUSION “Time base: render-state time”。
  - **机制（通用，热成像合并后直接复用）**：`sim/render_latency.py` 在每次运行（live 为每趟）预热期用临时探针相机（实例分割，复制 `capture.render_latency.probe_cameras` 首个已配置相机的光学参数，置于 `x_start` 上方）观察已知小车阶跃（`step_m` 0.05 m，第 6 次更新起保持 8 次），开/关两次事件须给出相同整数更新数，否则运行失败；窗口开始前未测得亦失败。测得值写入 `manifest.time_base.render_latency`（writer 路径与 get_data 路径的更新数/秒、方法、适用范围），live 的 `status.render_latency` 携带当趟值（meta 在预热前发出，二次 meta 会重置融合 epoch，故只注明来源与上一趟值）。
  - **打标**：RGB `sim_t` = 渲染状态时间（新增 `delivered_sim_t`、`render_latency_s`，`raw_sim_t`/`reference_time` 保留原值；节拍槽与窗口按渲染状态时间判定）；LiDAR `t_start/t_end` 与逐点 `t` = 设备时间 − writer 延迟（`ts_ns` 原值保留，窗口归属仍按原始设备时钟，扫描数不变）；Warp 3DGS 重投射按逐点渲染状态时间取小车位姿；展示帧（时间推进时）= 时间线时间 − get_data 延迟。真值仍为仿真时间（实际设置的位姿，含预热探针偏移）。空轨趟：探针测完后立即隐藏小车（窗口前）。
  - **工具**：`sim/capture.py --motion steps`（`pass.motion.profile: steps`，沿恒速路径按 `step_m` 离散跳变）、`--render-latency on|off`（A/B）、`--rgb on|off`；`tools/check_render_latency.py`（`evaluation/render_latency.py`，`evaluation.render_latency_check` 容差 8 ms）。
  - **Isaac 验证（RTX 5080，`wip/lat/`，仅本人进程）**：测得 writer 路径 **2 次更新（33.3 ms）**、get_data 路径 **1 次更新（16.7 ms）**，各次运行一致（capture 4 次、live 1 次）。阶跃趟可行偏移：修复前 RGB×3 `[17, 33] ms`、LiDAR×2 `[22, 78] ms`（FAIL）→ 修复后 RGB×3 `[−16, 0] ms`、LiDAR `[−10, 44]`/`[−12, 46] ms`（含 0，OK）。恒速趟 LiDAR 最紧致偏移：修复前 **34 ms** → 修复后 **0 ms**（双侧；live 趟同为 0 ms）。空轨趟：RGB 无变化、无小车点（OK，证实窗口前已隐藏）。各流计数不变（LiDAR 67/67、RGB 154×3，live 同）；RTF 恒速趟 0.111 → 0.108（app_update 148 → 144 ms/次，差异在运行间波动内；探针仅在预热期多一个渲染产品）。展示帧不录制，其偏移未经录制趟验证（仅 get_data 路径探针测值）。
  - **测试**：全套 303 OK（新增 `tests/test_render_latency.py` 10 项；`sim.render_latency` 加入纯模块边界检查）。
  - **新参考趟（共享 `E:/work/portal_sim/runs`，旧趟保留）**：`pass_0008`（LiDAR-only，对应 pass_0005；12.1 s 墙钟，测得 writer 2 / get_data **2** 次更新——无 RGB 渲染产品时 get_data 路径更深，说明必须每次运行实测）与 `pass_0009`（Basler 三 RGB，对应 pass_0007；writer 2 / get_data 1）。两趟 manifest 均记录延迟、计数 LiDAR 67/67、RGB 154×3、无 INCOMPLETE 标记；`check_render_latency` LiDAR 偏移 0 ms（pass_0007 为 34 ms）。
  - **重算基线（CPU，`--rate 0`，numpy；旧趟用同一代码重评）**，对照表见 SENSOR_FUSION “Time base: render-state time”：ours_numpy 末端漂移 pass_0005→0008 `+3.29 → −3.71 mm`、pass_0007→0009 `+3.02 → −5.17 mm`、同代码 A/B `+2.92 → −3.94 mm`（约 −7~−8 mm 的移动 = v·L 8.3 mm 伪差被消除，剩余 −4~−5 mm 为融合自身末端偏差，此前被延迟掩盖）；位移 RMSE `2.64 → 2.62`、`2.58 → 3.19`、A/B `2.71 → 2.56 mm`，速度 RMSE `0.0021 → 0.0019`、`0.0021 → 0.0030`、A/B `0.0030 → 0.0021 m/s`（运行间波动：同配置 pass_0009 与 A/B on 相差 0.6 mm / 0.0009 m/s，均在波动内）；外包、体素数、前景纯度不变（99.83 % / 99.81 %）。颜色：同代码 A/B RGB RMSE `58.24 → 57.22`、色度角 `4.46° → 4.11°`（不变）；pass_0007 的 47.03 不可比——其帧亮度（均值约 200）远高于本代码线所有录制（约 130–165，含 2026-12-14 Basler 验证趟），原因未查明（非本修复，需另行确认 pass_0007 录制设置）。输出均在 `wip/lat/eval/`。
  - **下一步**：协调者核验并快进本地 main；随后将新 main 合入 `feat/m3-thermal`，热成像采用同一渲染状态时间并重新录制、以 `check_render_latency` 验证偏移约 0。
- 2026-12-14 — **M3 热像 T2：采集集成（Isaac 验证）**。分支 `feat/m3-thermal`，仅本地提交；未改 `fusion/`、`viewer/`、`gateway/`。
  - **RTX 多 tick 验证（D7）通过**：`RtxCamera(tick_rate=30)` + `CameraSensor(instance_id_segmentation)` + writer，两台热像每第 2 次更新交付、帧时刻在 1/30 s 网格上，与逐更新渲染的保留帧逐像素相同（同一遍对比 mask 与拟合完全一致）；分割为 uint32 480 × 640 + `idToLabels`（ID → prim 路径）。采用 `rtx_multitick`。
  - **实现**：`sim/thermal_capture.py`（镜头 schema、writer 交付、`DeliveryGate` 2-D、每台相机单线程合成〔保序〕、PNG16 观测 + truth 掩码/实例表/事件、live 预览 iron JPEG + 辐射网格 15 Hz）；`capture.thermal_enabled`、`capture.thermal_io`；writer `write_thermal_frame/mask/instances/events`；`Run.thermal_streams`、`load_thermal_c`；`portal_core.thermal.colourise`（与查看器 IRON_STOPS 相同）。独立采集与 live 均接入（停止在 live 通道关闭前，失败标记 incomplete）。
  - **镜头渲染校正**：RTX 按 schema fx 渲染的有效焦距短约 5 %（静态拟合 fx 330–332 px vs 341.5）；新增 `sensors.thermal.render_fx_scale` 1.0544（实测），校正后静态 bearing 质心 vs 投影 1.35 / 4.25 px rms（右 / 左），运动遍 1.7 / 2.1 px rms。记录的内参不缩放。
  - **时间偏移（跨传感器问题，待排查）**：运动遍中渲染出的小车位姿比帧 reference time 晚约 42 ms（拟合 dx ≈ −10.5 mm @ 0.25 m/s，两台一致；静态 dx ≈ 0；与 multi-tick 无关）。同一 writer/reference-time 机制也用于 RGB（RTX LiDAR 共用位姿路径），可能影响 M1/M2 数据的时间对齐，需单独排查。
  - **实测（RTX 5080，被跟踪场景）**：故障遍（hot_bearing 1 left +40 °C）帧 200/201（multi-tick 一次 tick 抖动，如实记缺失；every_update 201/201）；左轴承 70.5 °C（表观 70.59）、健康右轴承 33.6 °C、背景约 20 °C。LiDAR + 热像（无 RGB）RTF 0.457（multi-tick）/ 0.421（逐更新），较无热像约 +9 / +12 ms/更新；完整 dataset 遍 RTF ≈ 0.105（与无热像 0.106 相当）。合成约 35 ms/帧（工作线程）。每台相机每遍热像 51 MB + truth 掩码 5.7 MB。整卡显存峰值 7.0 GB（LiDAR + 热像）/ 10.3 GB（完整）。
  - **验证**：全套 312 测试通过（新增 2-D DeliveryGate、iron 调色板、热像写读与 truth 隔离）。结束后无本会话 `kit.exe`。
  - **下一步**：T3 live 端到端需与 T5（`c841d53`）网关/查看器合并后验证；时间偏移排查待定。

- 2026-12-14 — **M3 热像 T4：融合侧温度映射与热点检测（纯 CPU、合成数据验证）**。分支 `feat/m3-thermal-fusion-agy`（自 `feat/m3-thermal` T0 提交 `2bc8623`），仅本地提交、未推送、未合并；未运行 Isaac Sim、未占用 GPU；严格限于 `fusion/`（未修改 `gateway/`、`viewer/`、`portal_core/`、`config/`）。
  - **改动**：
    - `fusion/projection.py`（新）：从 `fusion/rgb_colour.py` 抽离共享的相机标定校验、运动补偿、带畸变投影与按深度缩放的 z-buffer 遮挡，并加入严格逐位等价的深度裁剪、两段近/远遮挡早退、查询 ROI 裁剪与级联 radius-1 最小滤波，以及 NaN 安全的标量取样 `sample_scalar` 与多相机选择 `select_scalar`。`fusion/rgb_colour.py` 复用并重导出全部既有符号，RGB 输出逐位不变（由双测试证明，含 >2,000 遮挡点与畸变场景）。
    - `fusion/thermal_map.py`（新）：`ThermalFrameStore`（接受 `png16_kelvin` 0.01 K、`raw` uint16、`temp_c` 浮点数组或实时 `radiometric` 网格；`raw == 0` 视作 NaN 无数据；绝不从伪彩反推；损坏帧永久标错不重试）；`VoxelThermal`（有界 `accumulation_samples` float32 环形缓冲、有序键 `np.insert` 索引、惰性脏行 `median`/`p90`/`max`、精确观测计数、`observed = count >= min_observations`、逐体素证据流/帧号/时间窗）；`cluster_voxel_keys`（纯 NumPy `searchsorted` + 并查集 3D 连通分量，支持 `cluster_gap_voxels`）；`detect_hotspots`（`abs_threshold_c` 或 `t_reference_c + delta_vs_median_c` 双阈值、`min_voxels` 过滤、以阶段 6 稳健 X 外包中点换算 `centroid_rel_m` 并调用 `portal_core.thermal.associate_part`、`state="candidate"`）；`ThermalMapper` 输出严格符合 `THERMAL_LAYER_KEYS` 与 `HOTSPOT_KEYS` 契约。
    - `fusion/online.py`：集成 `ThermalMapper`（`thermal_cameras`、`add_thermal_frame`、`add_frame` 热像路由、每圈结果 `thermal`/`thermal_hotspots`、`thermal_cart_cloud`、`thermal_layer`），与 RGB 同等异常隔离（热像故障不影响几何点云、`v_est`、`bbox_portal`）。
    - `tests/test_thermal_fusion.py`（16 个确定性合成用例）、`tests/test_config_layer.py`（移除 T4 `fusion.thermal` / `hotspot` 待消费清单项）、`tests/test_boundaries.py`（`OBSERVATION_MODULES` 加入 `fusion.projection` 与 `fusion.thermal_map`）；`docs/SENSOR_FUSION.md`（阶段 9、计算后端、成本模型与 M3 契约状态）。
  - **合成计时（台式机 AMD64 CPU，无 GPU，非 Jetson Orin/Thor 指标）**：2,500 前景点、18,000 遮挡体素、2 台 FLIR A70 640×480（`k1 = −0.118725`）40 圈：`map_scan` p50 **2.72 ms** / p95 **3.05 ms** / max **3.24 ms**（满足 ≤ 3 ms/圈目标）；首次 `cloud_thermal`（含全量查表+聚类+base64 图层编码）6.93 ms；增量热态 `detect_cloud_hotspots` 1.21 ms。
  - **验证**：`& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → **320 OK**（6 个既有 Warp GPU / 可选 ICP venv 跳过；含 16 个新 T4 用例、67 个 RGB 用例、配置键消费检查、truth/temperatures/synth 边界检查）。
  - **未验证 / 下一步**：尚无实录热像数据，全部结果来自合成夹具；未接入 `gateway/`（留待 T4+T5 集成，通过 `OnlineLidarFusion.thermal_layer()` / `thermal_cart_cloud()` 与 `result['thermal_hotspots']` 接线）；待 T2 产出真实录制与 T6 `evaluation/thermal_accuracy.py` 在真实热像录制与 Jetson 上复测精度与耗时。

- 2026-12-14 — **M3 热像 T0：决定、配置与接口契约**。分支 `feat/m3-thermal`（自本地 `main` `a294fa1`），仅本地提交；未运行 Isaac，未改 `fusion/`、`viewer/`、`gateway/`。
  - **用户决定 D1–D9**（记录于 PROJECT_SPEC 热像一节）：A70 95°，规格视场 95° × 74° 用畸变系数实现；temperatures.yaml 全部为占位值待确认（D2）；16 位 PNG 0.01 K；采集时合成、掩码存 truth；不建模测辐射热计时间常数；live 15 Hz iron 固定范围；RTX 多 tick 30 Hz 先验证、失败回退；热点可用标称部件位置关联；hot_bearing / hot_wheel 每批 10 遍。
  - **配置**：新 `config/temperatures.yaml` + `TemperaturesConfig`；`sensors.thermal` 新增 `distortion`（k1 −0.118725，推出 fx 341.515 px、VFOV 74.000°，加载器校验 ±0.5° 与角点单调）、`recording`、`preview`、`synthesis`、`render_mode`；`capture.pass.defects`（manifest `plan.defects` 改为记录配置值）；`fusion.yaml thermal:`（映射、热点阈值占位、8 个标称部件位置）。
  - **契约**：SENSOR_FUSION「M3 thermal contract」+ 纯模块 `portal_core/thermal.py`（16 位 PNG 编解码、辐射网格、内参、帧条目 / 热像图层 / 热点校验与编解码、`associate_part`）；生成侧 `synth/thermal_parts.py`（部件温度、故障、宽带发射率表观温度）。边界测试：`fusion/`、`gateway/` 不读 `temperatures`、不导入 `synth`。
  - **验证**：`tests/test_m3_thermal_contract.py`（配置默认值与占位标记、规格视场经畸变投影到像边、13 个校验键路径、PNG16 往返 ±0.005 °C、辐射网格、帧条目、图层往返、热点、部件关联、合成部件与故障、边界）；全套测试见提交。T1/T2/T4/T6 的配置键暂列于 `test_schema_fields_are_read_or_recorded` 的待消费清单，随各里程碑落地移除。
  - **下一步**：T4（融合）与 T5（查看器）由其他工作者按此提交并行；本会话继续 T1（`synth/thermal.py`），T2/T3 的 Isaac / GPU 运行先征得同意。

- 2026-12-14 — **仿真速度（sim 侧，向实时推进）**。分支 `perf/sim-realtime`（自本地 `main` `01ecc81`），仅本地提交；未改动 `fusion/`、`viewer/`、`gateway/`。RTX 5080 桌面数值，仅为估计（Jetson Orin/Thor 未测）。
  - **先测量**：manifest 新增 `capture_diagnostics.loop_timing`（每次更新 ms：`app.update`、LiDAR 写回调、每圈回波处理、RGB 回调、位姿、演示帧抓取、其他），live 另记 `realtime_factor_step_wall`。基线（`main`）：dataset 0.097×（171 ms/更新：RTX 渲染+引擎约 82、LiDAR 写回调约 79〔objId 逐条 Python 解析约 40 ms/圈 + 回波处理含 Warp 重投射〕、RGB 回调 4–7）；live（含网关）0.158×（105 ms：渲染约 49、LiDAR 回调约 52、RGB 2.5、演示帧 0.6）。
  - **已实现（录制数据语义不变，确定性测试）**：(1) objId 解码：保留 64 位原始字，`StableIdTable` 以一次 searchsorted 对照已登记的稳定 ID（3DGS 命中为逐图元 ID，每圈约 10⁴ 个不同 ID），解析 40 → 0.3 ms/圈，与 `parse_object_ids` + `dict.get` 一致（含低位字冲突）；(2) LiDAR 回波处理 FIFO 工作线程（`capture.lidar.processing_queue`，默认 4），与内联处理逐位一致（测试），有界不丢，在 live 通道关闭和写盘前排空；(3) 每次更新的分项计时。
  - **结果**：dataset 0.097 → **0.106×**（GPU 受限：重投射与 RTX 争用 GPU），live 0.158 → 0.188（解码）→ **0.202×**（+工作线程；整步口径 0.198）。每台 RGB 154/154、每台 LiDAR 67/67，无丢失。整卡显存峰值 dataset 约 11.3–11.4 GiB、live 约 9.2–9.3 GiB（基线约 4.8–5.1 GiB，含其他应用）。部分测量期间有其他工作者的 CPU 作业（平均 CPU 28–44 %），一次与 GPU 基准重叠的测量已重做。
  - **试过并放弃**：用 `HydraTexture.set_updates_enabled` 做逐相机渲染节拍——三台相机 0/154 帧（writer 不触发），切换本身每次更新约 127 ms；已删除（调度逻辑本身测试正确）。
  - **成本模型**：2 台 LiDAR + 引擎约 25 ms/更新（无相机 RTF 0.62）；每台相机每次更新约 5.3 ms + 7.5 ms/MP；演示相机约 12 ms；预测 live 误差 < 3 %。加 2 台热像（640 × 480，RGB + 语义，逐更新渲染）约 +15 ms（语义注释器另计）→ dataset ≈ 0.098×、live ≈ 0.17×；声学不增加渲染产品（每次更新读声源位姿 < 0.1 ms，信号在循环外合成）。单 GPU 在此保真度下达不到实时，下限为每个 60 Hz 更新都要渲染的 RTX LiDAR。
  - **待用户决定**（见 SENSOR_FUSION「Simulation speed」表）：RTX 多 tick 相机（`RtxCamera(tick_rate=23)`，需把 RGB 迁到 `isaacsim.sensors.experimental.rtx`；估计 dataset ≈ 0.21×、live ≈ 0.30×，帧时刻由 RTX 调度决定需验证）；仅在查看器显示 Sim 视图时渲染演示相机（live 约 −12 ms，需改查看器/网关）；降低时间轴频率；live 渲染质量档；第二块 GPU 或离线预计算 3DGS 替换；降低 LiDAR 分辨率/频率。
  - **验证**：`& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` 全部通过（见提交）；同一代码两次 Isaac 运行的 LiDAR 点逐字节不同（RTX 输出），故处理一致性由单测证明，跨运行统计一致（67 圈、约 12.71 万点/圈、中位距离 2.462–2.463 m）。结束后无本会话的 `kit.exe`。
  - **下一步**：用户决定上表；若选多 tick 相机，先做帧时刻与帧数验证。

- 2026-12-14 — **KISS-ICP & small_gicp LiDAR 运动/尺寸离线对比基准（CPU only，仅本地评估）**。分支 `eval/icp-comparison`（基于本地 `main` `01ecc81`），仅本地提交，未推送、未合并；`fusion/` 零改动，真值（`truth/cart_trajectory.csv`、`clearance.cart_bbox`、真值命中表）仅在 `evaluation/` 中读取；未启动 Isaac Sim、未占用 GPU。
  - **改动**：`portal_core/config.py`（新增 `load_experiment_yaml()` 保持单一 YAML 加载器边界）、`experiments/icp_comparison.yaml`（15 个方法配置与 6 项压力用例）、`evaluation/icp_benchmark.py`（固定 LiDAR ↔ 运动虚拟传感器 `SE(3)` 对偶适配、SVD `SO(3)` 极分解防迭代漂移 `project_se3`、周期锚定 `SE(3)` 去畸变、KISS-ICP 与 `small_gicp` 延迟导入、真值对比与 matplotlib 出图）、`tests/test_icp_benchmark.py`（5 项无外依赖单测 + 2 项独立 venv 集成单测）。
  - **独立环境与输入**：`E:\work\venvs\portal_icp_bench`（Python 3.12.10：`numpy 2.3.5`、`pyyaml 6.0.5`、`kiss-icp 1.3.0`、`small-gicp 1.0.1`、`matplotlib 3.11.2`，不含 `open3d`；版本锁定于工作树 `wip/icp_bench_requirements.lock`）。共享录制只读输入：`E:\work\portal_sim\runs\pass_0005`（M1 过车，背景 `pass_0004`，前景纯度 `99.92%`）与 `pass_0007`（Basler RGB 参考，背景 `pass_0004`，前景纯度 `99.79%`，确认 A9 前空轨背景可用于 A9 后 `only_self` 录制）。派生报告写入 `wip/icp_eval/evaluation_icp/`，3 张对比图登记为会话产物（`01_icp_trajectory_velocity_drift.png`、`02_icp_dimensions_and_runtime.png`、`03_icp_stress_robustness.png`）。
  - **核心实测（台式机 AMD64 CPU，无 GPU；非 Jetson Orin/Thor 指标）**：
    - `pass_0005`：`ours_numpy` 位移 RMSE `2.64 mm` / 末端漂移 `+3.29 mm` / 速度 RMSE `[1.5,6.9]s` `0.0021 m/s` / 侧向 Y `0.00 mm` / 偏航 `0.000°` / 外包误差 `-11.1/-18.2/-24.8 mm` / 配准 p50 `3.00 ms`（每周期 p95 `26.27 ms`）；`small_gicp_map_4t` `4.50 mm`（去偏 `0.86 mm`）/ `-4.86 mm` / `0.0019 m/s` / Y `4.07 mm` / 偏航 `0.287°` / `-8.3/-18.0/-26.3 mm` / `5.89 ms`（周期 p95 `18.74 ms`）；`small_gicp_s2s_4t` `1.36 mm` / `+0.56 mm` / `0.0027 m/s` / Z `23.47 mm` / `3.36 ms`（周期 p95 `17.56 ms`）；`small_plane_icp_map_4t` `13.00 mm` / `-17.14 mm` / `0.0055 m/s`；`kiss_merged_v002_extdeskew` `16.89 mm` / `-17.30 mm` / `0.0071 m/s` / Y `5.13 mm` / 偏航 `0.335°` / `-14.9/-18.9/-16.1 mm` / `18.89 ms`（周期 p95 `43.32 ms`；`v=0.01` 超 100 ms 预算达 `103.1 ms`）。
    - `pass_0007`：`ours_numpy` `2.58 mm` / `+3.02 mm` / `0.0021 m/s`（周期 p95 `15.62 ms`）；`small_gicp_map_4t` `5.34 mm` / `-7.02 mm` / `0.0027 m/s`（`10.82 ms`）；`small_gicp_s2s_4t` `3.27 mm` / `-5.65 mm` / `0.0023 m/s`；`small_plane_icp_map_4t` `15.59 mm` / `0.0063 m/s`；`kiss_merged_v002_extdeskew` `21.87 mm` / `-25.70 mm` / `0.0074 m/s`（`32.19 ms`）。
    - 压力用例（`pass_0005`）：`sparse_32ch`、`dropout_50pct`、`blackout_left_1s`、`speed_2x_stride` 下 `ours_numpy` 保持 `2.75–4.29 mm` 位移 RMSE 与 `0.0016–0.0036 m/s` 速度 RMSE（其中 `blackout_left_1s` `0.0016 m/s` 优于所有 6-DoF 基线，而 KISS-ICP 在 `sparse_32ch` 退化至 `86.5 mm` / `-144.9 mm` 漂移）；但在严重稀疏场景下 `ours_numpy` 暴露明显弱点——`sparse_16ch` 退化至 `85.8 mm` / `0.212 m/s`，`dropout_75pct` 完全失锁（`FAILED`，因 1 cm 精确体素碰撞数低于 `register_min_hits=100`），而 `small_gicp_map_4t` 在全部 6 项压力用例中均稳健收敛（`sparse_16ch` `18.2 mm` / `0.0075 m/s`，`dropout_75pct` `5.31 mm` / `0.0059 m/s`）。
  - **结论（1-DoF vs 6-DoF）**：(1) 标称双 64 线及中等降级（32 线、50% 丢点、单侧 1 s 断流）下，现行 1-DoF 方案因严格利用钢轨约束实现零寄生侧向/垂向/偏航漂移、最低沿轨 RMSE（`2.6 mm`）、极低单次配准开销（`2–3 ms`）且无外部 C++ 依赖；(2) 已知局限：严重稀疏时（16 线速度 RMSE 约 `212 mm/s`、75% 丢点完全失锁、入场瞬态误差 `0.043` vs GICP `0.017–0.020 m/s`）因配准依赖 1 cm 精确体素命中数 `>= 100` 而退化或失锁；`small_gicp` GICP 在全部压力用例中稳健收敛；KISS-ICP 不适用于固定传感器+运动小车场景（平面滑动漂移 `-17..-26 mm`、单流偏航达 `3.8°–5.5°`、原生去畸变按单帧 min-max 归一化放大速度抖动）；(3) 各收敛合并方法的车体宽/高系统误差均集中在 W `-18..-20 mm`、H `-16..-26 mm`，证实该偏差源于传感几何与 `p0.5–p99.5`/钢轨扣除而非配准误差。
  - **用户决定（2026-12-14）**：保持现行 1-DoF 融合算法不变——当前不做稀疏鲁棒性改动、不引入 GICP 回退；卡尔曼滤波推迟至决策级告警需要速度不确定度时再评估；如后续改用更低线束 LiDAR 或出现严重丢点再重新评估。
  - **未验证**：Jetson Orin/Thor（ARM64）上 `kiss-icp` / `small-gicp` 的包可用性与实机耗时未验证。

- 2026-12-14 — **RGB→LiDAR 着色质量改进 1–3（离线无损源、双线性取样、稳健体素累积），以颜色精度评估量化**。分支 `feat/colour-quality`（自本地 `main` `01ecc81`），仅本地提交、未推送、未合并；纯 CPU 离线回放，未启动 Isaac Sim、无 GPU 计时。
  - **改动**：`fusion/rgb_colour.py`（`sample_colours(..., method)` nearest | bilinear；`FrameStore` 对 PNG 数组按 `lossless_sample_width_px` 缩小；`robust_colour` + `VoxelColours(accumulation, samples, trim_fraction)`：mean 保持精确滑动平均，median / trimmed_mean 每体素保留最近 K 个 uint8 观测环形缓冲，仅对变更体素重算；`counts()` 供 `stable_count` 不触发颜色计算；summary 报告 sampling/accumulation/宽度）；`config/fusion.yaml` + `portal_core/config_schema.py` 新键 `offline_source`、`lossless_sample_width_px`、`sampling`、`accumulation`、`accumulation_samples`、`trim_fraction`；`tools/run_fusion.py`（回放源由配置决定，`--rgb-source png|jpeg` 覆盖，`--rgb-lossless` 保留为别名，`--set` 覆盖融合配置；实时仍为 JPEG）；`tests/test_colour_quality.py` 19 个确定性用例；SENSOR_FUSION 阶段 8 与颜色评估小节。网关/前端未改。
  - **新基线**（`runs/pass_0007`，背景 `runs/pass_0004`，`--rate 0`，参考导出同 `761ebe05c40cb282`）：main 默认显示 JPEG 覆盖率 85.916 %（15,269/17,772，计分 15,263，未匹配 39）、sRGB RMSE 47.046、粗差 >60 15.187 %、色度角 5.052°、粗差角 6.054 %；main `--rgb-lossless` 46.981 / 15.128 % / 4.992° / 6.001 %。
  - **结果**（完整表见 SENSOR_FUSION 颜色评估小节）：项 1（PNG 宽 300/600/1224/2448）与项 2（双线性）均中性（≤ 0.3 RMSE、≤ 0.2 个百分点）；项 3 中位数（K 32）粗差 RGB 15.19 → 13.24 %、色度角 5.05 → 4.60°、粗差角 6.05 → 4.44 %，K 64 相同，trimmed 0.25 略逊。出厂离线默认（PNG 2448 + nearest + median）：RMSE 47.031、粗差 13.012 %、色度角 4.503°、粗差角 4.246 %，覆盖率不变；车轮踏面粗差角 8.8–16.0 % → 4.9–9.9 %。RMSE 几乎不变，主要来自光照外观与漫反射反照率参考的偏差（如 `bolster_web_0` RMSE ≈ 60、粗差角 0 %）。
  - **计时**（台式机，另一 worker 同时占用 GPU，噪声约 ±1.5 ms p50 / ±4 ms p95）：着色每圈 p50 5.9–9.0 ms、p95 11.5–23.6 ms，每周期 p95 30–52 ms、max ≤ 68 ms，所有运行 0 周期超 100 ms 预算；样本写入 +0.3 ms/圈，全量稳健查表 18k 体素 20 ms（增量 3 ms，不在每圈路径）。
  - **验证**：默认配置回放与 `--set` 组合变体逐体素一致；branch 的 PNG 600/mean 与 main `--rgb-lossless` 指标完全相同（默认路径未变）。全套 `& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → 283 OK（4 个 GPU 用例无 Warp 跳过）。工作数据在 `wip/data/colour_quality/`（忽略版本控制），脚本 `wip/explore/colour_sweep.ps1`、`colour_eval.py`、`bench_voxelcolours.py`。
  - **未验证 / 下一步**：实时（Isaac 负载下 1224 JPEG + median）着色耗时与网关点云发布耗时未复测；在下一次实时过车时复测 `colour_ms` 与 `fusion_cloud` 发布间隔，并在 Jetson 上复测稳健查表成本。

- 2026-12-14 — **perf/fusion-vectorise 评审第 1 轮修复（Codex，4 major + 2 minor）**。同分支本地提交，未推送。(1) 运行期 GPU 失败按调用回退 numpy（结果相同），累计 `compute.gpu_max_failures`（3）后本会话停用 GPU；(2) 延迟着色在无新扫描时也完成（`drain_colour()`、`coloured_cart_cloud()` 先非阻塞完成），网关空闲每 `rgb_colour.pending_poll_s` 发布同一采集的最终彩色点云，采集重置时丢弃并计数（`dropped_reset`），绝不归入下一采集；(3) 待着色圈上限 `rgb_colour.max_pending_scans`（8），超出丢弃最旧并计 `dropped_overflow`；已移出帧缓冲的帧不再解码或缓存（`evicted_frames`）；(4) 起步互相关对可能决定最大值的滞后按原 float32 归约重算，平局方向与旧实现一致，pass_0005 与 `3c30dca` 逐位一致；(5) 每趟 `per_camera`/`coloured_points` 含最终 flush，`run_fusion` 墙钟含 flush；(6) Y/Z 体素索引超出打包键 16 位字段时改用打包键查找。验证：`tests/test_fusion_review_round1.py` 11 个回归用例在 `3910f3f` 上全部失败、修复后通过；全套 250 OK（无 Warp 跳过 4 个 GPU 用例；加 Warp 路径 250 全部运行通过）；Basler 回放按仿真速率与同步解码结果逐体素一致（覆盖率 85.14 %，各相机累计一致）。
- 2026-12-14 — **融合性能预算与扩展计划（阶段 4/5 去 Python 循环、可配置计算后端、阶段 8 着色提速）**。分支 `perf/fusion-vectorise`（自本地 `main` `3c30dca`），仅本地提交 `c075aa0`、`968c1ba`、`be64d98`、`7668637` 及本文档提交；未推送、未合并；未启动 Isaac Sim（GPU 仅用于离线 Warp 计算）。
  - **改动**：`fusion/motion.py`（`registration_scores` 一次评估全部 δ，稠密占据网格查表；起步互相关改为精确整数重叠和）；`fusion/accumulation.py`（`CartAccumulator` 数组 + 有序键索引，维护配准占据网格）；`fusion/preprocessing.py`（按掩码取字段）；`fusion/compute.py` + `fusion/compute_warp.py`（`compute.backend: numpy | gpu`，Warp 不可用即回退 numpy 并在 summary `compute` 说明；仅阶段 4 配准有 GPU 核，与 numpy 逐位一致）；`fusion/rgb_colour.py`（`decode_policy: on_demand` 只解码被选中的最近帧、预取、解码未完成的圈排队后续着色、`flush_colour()`；`stable_count`（默认 0）；`jpeg_decoder: pil | opencv`）；`config/fusion.yaml` + `config_schema.py` 新键；`tools/bench_fusion.py`（分阶段计时，`--rate`、`--save`、`--set`）；`tools/run_fusion.py --compute-backend`；网关透传 `runtime.gpu_device`。
  - **等价性**：`pass_0005`（背景 `pass_0004`）与 Basler `portal_sim-30/wip/basler/output/pass_0004`（背景 `pass_0002`，只读）回放：体素集合、顺序、来源及逐圈前景/累积数完全相同；v_est 差 ≤ 1.8e-8 m/s、位移 ≤ 1.2e-7 m（仅来自起步互相关 float32→精确和）；M1 报告（pass_0005）不变：速度 RMSE 0.0021 m/s、外包 0.758 × 0.923 × 0.256 m。gpu 与 numpy 输出逐位一致。着色：on_demand（异步/按仿真速率）与同步解码参考完全一致（覆盖率 85.14 %）；旧 on_arrival 按仿真速率回放时跳过 3 帧，覆盖率 84.84 %、1150 体素颜色不同。
  - **计时（台式机 RTX 5080 估计值，不是 Orin/Thor 指标；每圈 p50/p95 ms）**：pass_0005 旧 17.35/21.70 → numpy 7.64/9.82 → gpu 5.88/6.94，每周期 p95 41.9 → 18.9 → 13.8；Basler（3 RGB）旧 22.08/26.72 → numpy 12.66/18.32 → gpu 10.87/19.78，每周期 p95 51.8 → 36.6 → 35.2，0 超 100 ms 预算。阶段 8：解码帧 462 → 324，解码 CPU 3.17 → 2.24 s/趟；代价为延迟到下一圈着色的圈（25–36/134）使着色 p95 7.1 → 约 13 ms。详表与取舍见 SENSOR_FUSION “Performance budget and scaling plan”。
  - **未采用（实测）**：Warp 投影/深度缓冲原型 0.95 vs 1.07 ms/相机（传输受限）；`stable_count` 3/5/10 仅省约 3 % 着色计算但颜色平均偏差 5.2/3.6/2.0；OpenCV 解码单帧快 17 %、整趟无收益，默认仍为 PIL。Isaac Python 内仅有 Warp 1.17（需 `PYTHONPATH` 指向 `omni.warp.core` 扩展目录），无 torch/cupy/nvJPEG/cv2.cuda。
  - **验证**：全套 `& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → 237/237 OK（无 Warp 时 2 个 GPU 用例跳过；加 Warp 路径后 237 全部运行通过）。
  - **下一步**：在 Jetson Orin/Thor 实机复测全部分阶段计时与 `gpu_min_points` 交叉点，确认 JetPack 上 Warp 可用性及 NVJPG 硬件解码路径；热像/声学实现时按 SENSOR_FUSION 成本模型先定预算。

### 2026-12-14 — Quantitative RGB-to-LiDAR colour baseline (local evaluation only)

- Added `evaluation/colour_accuracy.py`, `tools/export_colour_reference.py`, `tests/test_colour_accuracy.py`, typed `evaluation.colour_accuracy` settings in `portal_core/config_schema.py` / `config/evaluation.yaml`, and a separate evaluation subsection in `docs/SENSOR_FUSION.md`. No `fusion/` files changed. Work starts from local main `3c30dca` on `eval/colour-accuracy`; local commit only, no push or merge.
- CPU-only frozen-cart export: 12,892 triangles, 61 uniquely named mesh prims, 28 textures. Reference asset SHA256 starts `761ebe05c40cb282` and matches both recorded manifests. Evaluation alone reads `truth/cart_trajectory.csv`; the first accumulated track establishes the X origin, with no geometry/colour fitting. Exact nearest triangles, face material bindings and bilinear UV sampling supply diffuse albedo. No Isaac Sim process or GPU workload was launched.
- Recorded inputs (read-only): `C:/Users/zhili/.ao/data/worktrees/portal_sim/portal_sim-37/wip/live_recheck/sim_out/pass_0001` and `C:/Users/zhili/.ao/data/worktrees/portal_sim/portal_sim-34/wip/data/out/pass_0006`. Both are Basler simulation recordings, 134 LiDAR scans and 462 RGB frames. Replayed with `tools/run_fusion.py --replay <path> --background E:/work/portal_sim/runs/pass_0004 --rate 0 --rgb-lossless --quiet --output-root <isolated-output>`, unchanged fusion config. Scratch exports, caches and outputs are under `%TEMP%/colour-accuracy-39/`; shared recordings were not modified.

| Recording | Exported / coloured / scored voxels | Coverage | sRGB RMSE (0–255) | Gross raw >60 | Mean linear RGB angle | Gross angle >20° |
|---|---|---|---|---|---|---|
| worker37 pass_0001 | 18,079 / 15,460 / 15,457 | 85.5136% | 59.7032 | 32.7036% | 4.8866° | 4.5807% |
| worker34 pass_0006 | 18,002 / 15,453 / 15,453 | 85.8405% | 59.3812 | 32.1879% | 4.8520° | 4.6340% |

- Gate: ≤0.03 m nearest-surface distance; unmatched counts 3 / 0. Angular dark exclusions 1 / 2 (`linear RGB norm <0.01`). Camera selected-observation totals (top / left / right): 85,106 / 66,085 / 63,162 and 84,896 / 66,125 / 63,367. These are observation contributions, not per-voxel or per-part attribution. Every mesh part has coverage/error/support rows in the registered `colour-baseline.html` artifact, alongside comparison plots and input/config/code hashes.
- Validation: nine deterministic synthetic tests (known colours, gross thresholds, exposure scaling, black/uncoloured/unmatched/empty cases, exact triangle geometry versus exhaustive search, texture sampling, truth anchoring, saved-file integration/hash rejection, config validation, fusion truth-import isolation). Full `& "$env:ISAAC_SIM_DIR/python.bat" -m unittest discover -s tests`: 223 tests passed. Repeating the worker37 lossless replay produced identical `rows`, `rgb`, `count`, `coloured` and `range_m` arrays; repeated fixture evaluation is identical. Baseline plots inspected.
- Limits: reference is diffuse albedo with baked shading, not lit appearance; raw error includes illumination/tone mapping. Angular error removes scalar linear exposure only. Coverage measures exported voxels, not physical mesh surface area. Thresholds are provisional; association can be ambiguous at boundaries; per-run geometry defects are rejected. Next: compare future colouring changes against these same recordings, reference and thresholds, keeping scored counts and geometry exclusions visible; calibrated lit-appearance and per-part camera attribution remain future work.

- 2026-12-14 — **实机融合视图过车卡顿定位与低风险修复（仅显示/传输层，用户反馈）**。分支 `feat/uncoloured-style` 独立提交，仅本地提交、未推送、未合并；未改动 `fusion/`、`sim/`，融合输出不变。
  - **基线定位**（隔离无头 Chrome 1600×960，`wip/perf_bench/bench_live.py --label baseline`，实时过车 `pass_0006` 60.35 s，sim RTF `0.151×`）：与预期慢动作（LiDAR 融合位姿更新约 `2.2 Hz`）区分开，真实前端卡顿来自四处：(1) 98.1% SSE 流量浪费在已关闭/隐藏图层（`136.84 MB` / `2,321.9 KB/s`，含三路 RGB `88.8 MB`、演示帧 `17.9 MB`、原始扫描 `27.7 MB`）；(2) 浏览器解码了 `462` 张关闭图层的 1224×1024 RGB JPEG（累计 `5,597 ms`，p95 `30.4 ms`，max `60.7 ms`）；(3) 未合并重绘触发 `855` 次同步 `renderStage()`（`14.2/s`，累计 `8,405 ms`）与 `1,335` 次 `renderFusionChrome()`；(4) 2D Canvas 逐点 `fillRect` 单次 `renderStage()` p50/p95/max 达 `10.0 / 17.6 / 23.9 ms`。过车期间 `142.7 fps`（空闲 `158.7 fps`）、帧间隔 p95/max `12.4 / 118.8 ms`、`47` 帧 > 33.3 ms、`8` 帧 > 50 ms、`1` 帧 > 100 ms、`1` 次长任务（`52 ms`）。
  - **修复**：
    1. **按客户端 SSE 流订阅与延迟编码**（`gateway/hub.py`、`gateway/state.py`、`gateway/app.py`、`viewer/fusion_logic.js::computeStreamSubscriptions`、`viewer/app.js`）：为每个 SSE 客户端分配 `client_id` 并扩展 `POST /api/display` 校验 `subscriptions: {presentation, scans, rgb_streams}`；关闭图层的 RGB/演示/原始扫描既不经 SSE 下发也不在前端解码，开启时立即回填最新缓存帧；`Gateway.on_message` 显式按当前采集身份把全部扫描与仪器 RGB 帧继续送入 `FusionWorker` 与 `DeviceHealth`，绝不影响融合与健康统计。
    2. **可配置融合点云下发速率**（`config/viewer.yaml` `viewer.fusion.cloud_max_hz: 1.0`、`portal_core/config_schema.py::ViewerFusion`、`gateway/__main__.py`、`gateway/fusion_worker.py`）：按 `cloud_max_hz` 节流显示点云推送（每圈 `v_est`/`bbox_portal` 结果仍照常全量下发）。
    3. **单帧合并 `requestAnimationFrame` 调度**（`viewer/app.js::scheduleRender`）：SSE 突发事件、图片加载与鼠标拖拽合并为每屏幕帧最多一次重绘。
    4. **持久化 WebGL VBO 点云图层**（`viewer/app.js::GlPointCloudLayer`、`viewer/projection.js` 导出 `distortionIsZero`）：仅容量增长时扩容 GPU 顶点缓冲，仅云/着色模式/样式变化时 `bufferSubData` 上传，自动保留 2D Canvas 兜底路径。
  - **修复后对比**（同脚本 `wip/perf_bench/bench_live.py --label after`，实时过车 `pass_0007` 62.51 s，sim RTF `0.149×`，融合 `134` 圈 / `0` 积压 / `0` 错误，`17,994` 体素 / `85.6%` RGB 着色覆盖）：
    - 过车实测帧率 **`142.7 → 159.6 fps`**（追平空闲 `158.7 fps`）；帧间隔 p95 **`12.4 → 6.4 ms`**、max **`118.8 → 37.5 ms`**；>33.3 ms 帧 **`47 → 1`**、>50 ms 帧 **`8 → 0`**、>100 ms 帧 **`1 → 0`**；主线程长任务 **`1 → 0`**。
    - SSE 流量 **`136.84 MB (2,321.9 KB/s) → 5.74 MB (94.1 KB/s)`**（**-95.9%**）；关闭图层 RGB JPEG 解码 **`462 → 0`**（`5,597 → 0 ms`）。
    - `renderStage()` **`855` 次 (`8,405 ms`, p50/p95 `10.0/17.6 ms`) → `146` 次 (`626 ms`, p50/p95 `4.1/6.9 ms`)**（CPU **-92.6%**）；`renderFusionChrome()` **`1,335 → 611`** 次（`973 → 453 ms`）。
    - 实机视觉与交互核验（`wip/perf_bench/verify_after.py`）：`glCloudLayer.ready=true`（`17,994` 点 / `2,588` 未着色，WebGL 渲染与 3D 框完全对齐），勾选 `rgb_top` 图层后立即回填并解码该路纹理。
  - **测试与运行态**：`tests/test_fusion_view.py` 新增 4 项单测（`cloud_max_hz` 配置校验、`FusionWorker` 仅节流点云不丢融合结果、按客户端订阅校验/隔离/延迟编码/回填/融合不变性、JS `computeStreamSubscriptions`）；全套 `& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → **219/219 OK**（32.7 s）；已仅重启本会话网关（PID `35804`，`http://127.0.0.1:8780/`，`sim/live.py` PID `22260` 保持运行）。

- 2026-12-14 — **融合点云未着色体素深色半透明样式（仅显示，用户请求）**。分支 `feat/uncoloured-style`（自 `1c909db`），仅本地提交、未推送、未合并；未改动 `fusion/`、`sim/`。
  - **新增 / 修改**：`config/viewer.yaml` `display.uncoloured`（替换原 `display.colors.uncoloured` 浅灰 `#9ca3af`，按用户反馈调为 `color: '#64748b'`、`opacity: 0.65`、`point_size_px: 2.2`）+ `portal_core/config_schema.py::ViewerUncolouredStyle` + `gateway/__main__.py::build_client_config()` 强类型校验与透传；`viewer/fusion_logic.js`（校验 `display.uncoloured`、新增纯函数 `resolveFusedPointStyle()`）；`viewer/app.js` 在融合视图、画中画与图例中使用该深色半透明样式并明确标注“未着色 uncoloured（无相机可见 · 暗色半透明）”，使未着色几何清晰可见且与白色/银色车架区分。
  - **验证**：`tests/test_fusion_view.py` 增补配置默认值/强类型校验与 `resolveFusedPointStyle` 单测；全套 `& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → **215/215 OK**（33.7 s）；重启本会话网关（PID `36416`，`sim/live.py` PID `22260` 保持运行），在 `http://127.0.0.1:8780/` 暂停于入框时刻 `sim_t=1.733 s`（`pass_0004` Ep 6，`1,538 / 2,948` 着色）并实拍 `uncoloured_dark_t17.png`（已注册会话 artifact）。

- 2026-12-14 — **Web Viewer 3D 投影线框与传感器标注可配置拆分（仅显示，用户请求）**。分支 `feat/rgb-colour-fusion-fix` 独立提交，未推送、未合并；未改动 `fusion/`、`sim/`。
  - **新增 / 修改**：`config/viewer.yaml` `display.overlays` + `portal_core/config_schema.py::ViewerDisplayOverlays` + `gateway/__main__.py::build_client_config()` 强类型配置与透传（默认 `lidar_fov: false`、`rgb_frustum_outlines: false`、`coverage: false`、`sensor_markers: true`）；`viewer/fusion_logic.js`（校验 `display.overlays`、拆分为独立图层状态、提供 `applyDisplayOverlayDefaults`/`setLayerDeviceEnabled`/`isLayerDeviceVisible`/`shouldDrawRgbFrustumOutline`）；`viewer/index.html` + `viewer/app.js` 将原合并的 `sensor_fov` 拆分为 **传感器标记与标签**、**LiDAR 视场视锥**、**RGB 相机视锥线框**（独立于 RGB 纹理层；Fusion 视图下若对应纹理层开启则由纹理层绘制其轮廓）及 **覆盖与盲区标注** 四个独立开关、透明度滑块与组内按设备开关，Sim view 与 Fusion view 共享同一套开关。
  - **验证**：`tests/test_fusion_view.py` 增补配置默认值/强类型校验、`validateDisplayConfig`、组内按设备开关及 Sim/Fusion 行为单测；全套 `& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → **214/214 OK**（31.5 s，含分层边界测试）；仅重启本会话网关进程（新 PID `6652`，`sim/live.py` PID `22260` 保持运行），在 `http://127.0.0.1:8780/` 实拍 `wireframes_off.png` 与 `wireframes_on.png`（0 控制台报错，已注册会话 artifacts）。

- 2026-12-14 — **RGB→LiDAR 着色融合独立审查第 1 轮修复（4 项全修）**。分支 `feat/rgb-colour-fusion-fix`（自 `0259775`），仅本地提交、未推送、未合并；只读使用共享 `E:/work/portal_sim/assets`、`runs/` 与 `portal_sim-30/wip/basler/output`，输出与日志全部在本工作树 `wip/`。
  - **修复**：
    1. **按相机与深度换算的深度缓冲遮挡膨胀（MAJOR）**：`config/fusion.yaml` + `portal_core/config_schema.py::RgbColour` 将固定格数 `zbuffer_dilate_cells: 1` 替换为 `zbuffer_dilate_voxels: 0.75` 与 `zbuffer_max_dilate_cells: 12`；`fusion/rgb_colour.py` 新增 `dilate_cells_for_depth()` 与可分离 2D 最小值滤波 `_min_filter_2d()`，按各相机焦距与每个遮挡点深度投影 `accumulate_voxel_m` 足迹（侧面 `rgb_left` 0.227 m 处 3 格、顶部 `rgb_top` 0.669 m 处 1 格），消除侧面相机 1 cm 体素遮挡泄漏（实测基准 `0259775` 在 `rgb_left` 1 cm 平面后 5 cm 泄漏 87/204 点，修复后 `rgb_left`/`rgb_right`/`rgb_top` 规则与体素内随机抖动平面均为 0 泄漏）。残留局限：LiDAR 累积模型中未观测到的 RGB 可见遮挡物不进入深度缓冲，仍在 `SENSOR_FUSION.md` 说明。
    2. **非阻塞异步解码与着色异常隔离（MAJOR）**：`FrameStore.image()` / `nearest_ready()` 绝不在融合线程调用未完成 `Future.result()`（有更早的已解码帧且在 `max_frame_offset_s` 内则直接取用，否则跳过该相机并计入 `pending_skips`/`decode_pending_skips`）；损坏帧永久标记失败不重试（计入 `decode_errors`），相机标定设置时一次性校验；`OnlineLidarFusion.process()`、`coloured_cart_cloud()`、`add_frame()` 与 `gateway/fusion_worker.py` 隔离着色异常，故障时照常输出 `v_est`/尺寸/`bbox_portal`/几何点云并标记 `colour.available = false` 与原因，网关层仍零融合计算。
    3. **`tools/run_fusion.py --live` 喂入实时仪器 RGB 帧（MINOR）**：新增 `iter_live_scans_and_frames()` 读取 `LiveSource.iter_messages()` 并按当前采集身份透传 `instrument=True` RGB 帧（忽略演示帧），支持 `--no-rgb` 显式关闭着色并拒绝 `--live --rgb-lossless`，`summary.rgb_colour.source` 记为 `live_jpeg`。
    4. **解码计数线程安全（MINOR）**：`FrameStore` 以 `threading.Lock` 保护 `_decode_s`、`_decoded_count`、`_decode_errors` 及属性读取，避免解码线程池并发 `+=` 竞态漏计。
  - **验证**：
    - 确定性单测：`tests/test_rgb_colour.py` 新增 6 个回归测试（全部在 `0259775` 上确定性复现失败，修复后全部通过）；全套 `& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → **213/213 OK**（31.1 s）。
    - M1 `pass_0005`（背景 `pass_0004`，输出隔离 `wip/m1_check`）：速度误差 `-0.0001 / 0.0021 / 0.0056 m/s`、外包 `[0.758, 0.923, 0.256] m`（vs 真值 `[0.769, 0.941, 0.281] m`）、体素 `18,084` 与 `main`/`0259775` 逐项一致，每周期 p95/max `42.28 / 48.35 ms`（0 超预算）。
    - 离线 Basler 回放（`tools/run_fusion.py --replay pass_0004 --background pass_0002 --rate 0`，`portal_sim-30` 2448×2048，输出隔离 `wip/basler_check`）：覆盖率 **85.1 %（15,364 / 18,045）**（较 `0259775` 的 87.9 % 去除侧面遮挡泄漏），`decode_pending_skips=0`、`decode_errors=0`、`colour_errors=0`，着色每圈 p50/p95/max `6.26 / 9.74 / 11.74 ms`，每周期 p95/max `65.18 / 82.43 ms`（0 超预算）。
    - Isaac 6.2 实机 live 复验（RTX 5080，隔离端口 `8775/8776/8790`，背景 `pass_0004`，输出 `wip/live_recheck`）：`pass_0001` 覆盖率 **85.6 %（15,419 / 18,009）**，每周期 p50/p95/max **58.48 / 74.81 / 83.57 ms**（预算 100 ms，**0/67 超预算**），着色每圈 p50/p95/max `7.24 / 11.55 / 14.99 ms`，`decode_pending_skips=0`、`decode_errors=0`、`colour_errors=0`，`gateway.fusion.errors=0`，RTF **0.153×**（基线 `0.155×`），经控制通道 `shutdown` 正常退出。
    - 按指示已在 `http://127.0.0.1:8780/`（端口 `8765/8766/8780`，日志 `wip/live_user/`）保持 live 栈空闲待命供用户检视。
  - **局限 / 下一步**：(1) LiDAR 未覆盖的薄/擦边遮挡物仍不参与深度缓冲；(2) `tools/run_fusion.py --live` 经由本地 `LivePublisher` 合成流单测验证，未额外对实机 `sim/capture.py --live` 单独拉通；(3) 独立审查第 2 轮复查并由用户确认后决定合并。

- 2026-12-14 — **数据级 RGB→LiDAR 着色融合（用户决定 2026-12-14：融合视图默认显示彩色 3D 小车）**。分支 `feat/rgb-colour-fusion`（自本地 `main` `4528b98`），仅本地提交、未推送、未合并；只读使用共享 `E:/work/portal_sim/assets`、`runs/` 与 `portal_sim-30/wip/basler/output`，输出全部在本工作树 `wip/`。
  - **新增 / 修改**：`fusion/rgb_colour.py`（`RgbColouriser`：每圈取各 RGB 相机时间最近帧（`max_frame_offset_s` 0.05 s）→ 按 `v_est·(t_f−t_i)` 运动补偿 → 用帧自带的内参/外参/OpenCV 畸变投影 → 每相机深度缓冲遮挡（车体累积模型 + 本圈点，`zbuffer_width_cells` 128、膨胀 1 格、容差 0.03 m）→ 多相机规则 `nearest`（默认）/`centre`/`weighted`（1/深度²）→ 最近像素取色 → 按小车坐标系体素累积滑动平均与观测计数；无相机可见的点不着色并标记）；`portal_core/camera.py::project_points`（向量化投影，与 `project_point` 逐点一致）；`fusion/accumulation.py`（`positions()`、`cloud_keys()`，不改变 `cloud()` 输出）；`fusion/online.py`（`add_frame`、`coloured_cart_cloud`、每圈结果 `colour`、`close`）；`config/fusion.yaml` `rgb_colour` + `portal_core/config_schema.py::RgbColour`；`config/viewer.yaml` `colors.uncoloured`；`gateway/app.py`、`gateway/fusion_worker.py`（当前采集的仪器帧按到达顺序与扫描同队列交给融合；`fusion_cloud` 透传 `rgb_b64`/`coloured_b64`/`range_b64`/`colour`；网关内无投影/取色/统计）；`viewer/`（融合视图默认图层 = 彩色融合点云，未着色体素中性灰并标注数量与覆盖率；着色方式 RGB 颜色 / 按设备 / 按距离；当前扫描与各 RGB 视锥纹理图层保留但默认关闭）；`tools/run_fusion.py`（回放时按时间顺序喂 RGB 帧，`--no-rgb`、`--rgb-lossless`，输出 `cart_cloud_rgb.npz` 与 `summary.rgb_colour`）；测试 `tests/test_rgb_colour.py`（24 个：合成相机投影、时间偏移运动补偿、平面后点不着色、多相机三规则、未着色标记、体素滑动平均、JPEG 缩放解码、网关透传、分层边界、前端默认），`tests/test_fusion_view.py`（RGB 视锥默认关闭），`tests/test_boundaries.py`（观测侧模块列表加入 `fusion.rgb_colour`）。设计见 SENSOR_FUSION §5 "Data-level RGB-to-LiDAR colouring"。
  - **测试**：`& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → **207/207 OK**（原 183 + 新 24）。M1 `pass_0005`（背景 `pass_0004`，共享 runs 只读）与 `main` 导出版逐项对比：评估报告 789 项中仅新增配置键不同；速度误差 `-0.0001 / 0.0021 / 0.0056 m/s`、外包 `[0.758, 0.923, 0.256] m`、体素 18,084 不变；无 RGB 时着色路径每圈约 +1 ms（p50 15.8–16.2 vs 14.4–15.3 ms）。
  - **离线回放**（`tools/run_fusion.py --replay pass_0004 --background pass_0002 --rate 0`，`portal_sim-30` 录制 2448×2048）：融合体素着色覆盖率 **87.9 %（15,860 / 18,045）**；着色每圈 **4.4 / 5.2 / 7.0 ms**（p50/p95/max）；每扫描周期 p95 45.0 ms（无 RGB 39.5 ms），超预算 0。首版在融合线程解码 JPEG 为 35 ms/圈、19 个周期超预算，改为帧到达即后台解码 + DCT 1/4 缩放后解决。
  - **浏览器回放**（`python -m gateway --replay pass_0004 --background pass_0002`，≤1×）：默认打开彩色小车，RGB 视锥默认关闭；图例 "RGB 着色 87.9% · 15,796 / 17,972 体素"；RTF **0.112× vs `main` 0.114×**（瓶颈为回放源每帧 PNG 解码，非着色）；融合每圈 p50 21.4 vs 19.9 ms。
  - **Isaac 实机 live**（RTX 5080，Isaac 6.2，`sim/live.py --scene E:/work/portal_sim/assets/portal_scene.usd`，`python -m gateway --live --background pass_0002`，Orchestrator 浏览器面板驱动 `http://127.0.0.1:8780/`，不限速；live 1224×1024）：`pass_0006` 覆盖率 **88.3 %**，截图 7 张（默认、后侧、另一侧、按设备、rgb_left 视锥开启、回放 2 张）。同一仿真进程 A/B：本分支网关 RTF **0.155–0.158×**、`main` 网关 **0.155×**（不变）；每周期 p50/p95/max：`main` 43 / 57 / 64 ms，本分支首轮 55 / 81 / 121 ms（1/67 超预算），将点云刷新（每 10 圈）中的逐键 Python 查表向量化后两轮 61 / 77 / 85 ms 与 65 / 84 / 98 ms，**0 超预算**，覆盖率 91.3 % / 88.2 %；着色每圈 p50 5.3–5.6 ms、p95 11.5–12.2 ms。实验结束后经控制通道 `shutdown`，无残留 `kit`/python 进程。
  - **局限 / 待办**：(1) live 下每周期 p95 约 80 ms，距 100 ms 预算余量有限（Isaac 同机 CPU 竞争）；可调 `sample_width_px`、`zbuffer_width_cells`、`decode_threads` 或 `rgb_colour.enabled`；(2) 取色用显示 JPEG（live q80），无损 PNG 仅离线 `--rgb-lossless`；(3) 遮挡只用 LiDAR 已观测到的车体体素，LiDAR 未覆盖的遮挡面不参与；不估法线，未提供"最佳视角"规则；(4) 颜色为 sRGB 值滑动平均，未做曝光/白平衡标定（`exposure_s = 0` 理想仿真）；(5) 车顶中央一条带与少量边缘体素未着色（无相机可见），如实保持灰色；(6) 未做颜色精度的定量真值评估（需 M2 评估：渲染语义/材质真值对比）。
  - **下一步**：M2 颜色评估——按部件（车轮、侧架、面板）用材质真值或渲染语义统计着色误差与覆盖率，并在 `evaluation/` 中给出指标。

- 2026-12-14 — **两模式 Web Viewer 简化与融合视图 3D RGB 视锥图层（用户决定 2026-12-14）**。分支 `feat/two-mode-view`（自本地 `main` `4604294`），仅本地提交、未推送、未合并；未改动 `fusion/`、`sim/` 与共享 `assets/`、`runs/`。
  - **两模式切换**：移除原五选项底图选择器（`presentation`/`rgb_top`/`rgb_left`/`rgb_right`/`pure3d`）及未使用的 RGB 底图分支，收敛为严格两模式（`viewer/fusion_logic.js` `VIEW_MODES = ['sim', 'fusion']`）：(1) **Sim view（仿真视图 `sim`）**：Isaac Sim 演示渲染（明确标注非仪器数据）+ 既有标定叠加层、演示视角预设与画中画 3D 点云；(2) **Fusion view（融合视图 `fusion`）**：门架坐标系交互 3D 主舞台（画中画自动隐藏、演示预设禁用）。无演示帧的回放录制在收到 `meta` 后自动切换至 Fusion view 并显示明确提示；手动切回 Sim view 时展示诚实缺失卡且不填充静态图。保留 `#sensors` 页、健康条、时间对齐 HUD、点预算、覆盖盲区层与分层边界约束。
  - **每台 RGB 相机独立 3D 视锥图层（仅显示）**：`rgb_top`/`rgb_left`/`rgb_right` 不再作为底图，改为 Fusion view 左侧动态发现的独立开关 + 透明度滑块图层。新增 `config/viewer.yaml` `display.rgb_frustum`（`top_plane_depth_m: 0.28`、`side_plane_depth_m: 0.18`、`default_opacity: 0.85`、`grid_subdivisions: 6`）、`portal_core/config_schema.py::ViewerRgbFrustum`、`gateway/state.py` + `gateway/__main__.py` 标定透传（`intrinsics`/`pose`），及纯投影模块 `viewer/projection.js`（`undistortNormalized`、`pixelRay`、`cameraFromOriginRpy`、`cameraImagePlaneGrid`、`solveAffineTriangle`，与 `portal_core/camera.py` 畸变模型 `<1e-9` 一致）。3D 场景按画师序绘制带实时 RGB 帧纹理的相机视锥像平面；缺失、未采集或 Reset 跨 epoch 的帧绝不填充，诚实渲染为虚线 `MISSING 无帧` 视锥并标记状态芯片。
  - **验证**：
    - 确定性单测：`& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → **183/183 OK**（覆盖两模式状态机、回放默认切 Fusion view、RGB 图层状态与缺失/跨 epoch 处理、零/非零畸变 Python↔Node 射线往返、仿射纹理矩阵、`rgb_frustum` schema 校验及 `test_boundaries.py` 分层边界）。
    - 回放验证（只读 `portal_sim-30/wip/basler/output/pass_0004` + 背景 `pass_0002`，独立端口 `8785`，输出隔离 `wip/replay_out`）：确认无演示帧回放自动进 Fusion view 并提示、三台 Basler 2448×2048 像平面 3D 纹理与点云/融合框对齐（`v_est 0.251 m/s`、`0.740 × 0.922 × 0.257 m`）、切回 Sim view 显式提示 `NOT RECORDED`。
    - Live Isaac Sim 6.2 联调（只读 `E:/work/portal_sim/assets/portal_scene.usd` + 背景 `E:/work/portal_sim/runs/pass_0004`，输出隔离 `wip/live_out`，端口 `8765`/`8766`/`8780`）：浏览器驱动过车（`pass_0009`，`RTF 0.148–0.150×`，`v_est 0.254 m/s`，`0.739 × 0.923 × 0.258 m`，6 路活动流 0 丢帧），实测运行中 Sim↔Fusion 切换、暂停、Fusion 三路 RGB 像平面渲染、单路 `rgb_top` 开关（融合数值不变）、`#sensors` 页、浏览器刷新重连与 `Reset` 跨 `Ep 2` 清空（缺失帧诚实显示 `MISSING 无帧`），0 控制台错误。截图已注册会话 artifacts。
  - **后续待办（Follow-up）**：(1) **RGB 点云着色**：在 `fusion/`（`fusion/projection.py`）实现时间对齐的 LiDAR→RGB 投影采样与遮挡校验，由 `gateway/` 透传着色结果、前端仅绘制；(2) 当前 live 栈按指示保持 `idle` 运行于 `http://127.0.0.1:8780/` 待用户检视，确认后决定停止或合并。

- 2026-12-14 — **RGB 硬件建模：Basler ace 2 R a2A2448-23gcBAS（三台）**。分支 `feat/rgb-basler`（自本地 `main` `3dc748c`），仅本地提交；未改动 `fusion/`。
  - **配置**：`sensors.rgb.sensor`（IMX547 全局快门，2448 × 2048，像素 2.74 µm [ASSUMED, verify datasheet]，6.71 × 5.61 mm，max 23 fps，GigE）；`sensors.rgb.lens`（顶部 3.5 mm）与 `side_mount.lens`（侧面 4 mm），型号待定、像圈 ≥ 9 mm；FOV 由焦距与传感器尺寸推出（顶部 87.6° × 77.4°，侧面 80.0° × 70.1°），渲染相机用传感器宽度作孔径、镜头焦距作焦距。删除 HFOV、16:9、max_resolution 等旧字段。profiles：dataset 2448 × 2048 @ 23 Hz，live 2×2 合并 1224 × 1024 @ 23 Hz（同视场、1/4 像素）。校验：传感器尺寸与 分辨率 × 像素 一致（1 %）、像圈 ≥ 传感器对角线、分辨率与传感器宽高比一致且不超传感器、帧率 ≤ 23（带键路径）。`FrameSchedule` 新增 `step`：只计时间轴能渲染到的节拍槽（23 Hz 在 60 Hz 时间轴上最后一个不完整槽无渲染，记 `frames_not_renderable`，不算丢帧）。
  - **覆盖（无需改安装位置，待用户确认临时位置）**：顶部 0.669 m 处 1.282 × 1.073 m，需求 1.10 × 0.73 m，余量 +17 % / +47 %。侧面每帧：左侧侧架面 0.227 m 处 0.381 × 0.319 m（z −0.026…0.292，覆盖 0…0.266，上下各余 26 mm），车轮面 0.246 m 处 0.412 × 0.344 m（一个完整车轮 Ø 0.252 m 可在一帧内，轮缘 −0.012…0.240 覆盖）；右侧 0.277 / 0.296 m 余量更大；整侧在过车中扫描覆盖（最小余量：右侧车轮面结束端 12 mm）。无模糊曝光上限见 SENSOR_FUSION「RGB hardware model」；`exposure_s` 仍为 0。
  - **Isaac（重建后的被跟踪场景，默认入口，7.75 sim s）**：dataset `sim/capture.py` **0.100×**（77.4 s），每台 **154/154**（名义 155，1 个末槽不可渲染，缺 0），Isaac VRAM 峰值 8124 MiB（整卡 10224 / 基线 3400），过车目录 3213 MiB（PNG rgb_top 1093 / rgb_left 762 / rgb_right 905 MiB，每帧约 5–7 MiB），PNG 背压等待 5.5 s；live `sim/live.py` **0.171×**（45.3 s），每台 **154/154**，Isaac 6362 MiB（整卡 7962 / 基线 3552），过车目录 1178 MiB（PNG 291 / 198 / 236 MiB）。dataset 主耗时：`app.update()` 165 ms/更新（3 台 5 MP 渲染 + 回读）与 5 MP PNG 编码背压。回放叠加截图（dataset `pass_0004`，背景 `pass_0002`，sim_t 4.27 s）：三台底图 2448 × 2048，侧面一帧内含完整车轮与侧架，LiDAR 点与融合包围盒对齐；截图在会话 artifacts。
  - **验证**：`& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → **181/181 OK**（新增：FOV 来自焦距、23 fps 上限、传感器尺寸/像圈校验、2448 × 2048 内参、顶部覆盖与无模糊曝光、23 Hz/60 Hz 可渲染槽计数、侧面单帧覆盖车轮与侧架全高）。结束后 0 个残留 `kit.exe`、网关已停。
  - **未验证 / 待定**：像素尺寸待 Basler 数据手册核对；镜头型号与畸变；侧面临时安装位置待用户确认（复核结论无需改动）；dataset 满分辨率 RTF 0.100× 低于 1080p 时的 0.155×（若需提速：相机按 23 Hz 渲染的 render tick 积压项、PNG 压缩等级或 live 合并）。
  - **下一步**：用户确认侧面安装与 Basler 像素尺寸；审查后决定合入 `main`。

- 2026-12-14 — **M2 审查第 2 轮修复（N1、N2）**。分支 `feat/m2-rgb-v3`，仅本地提交；未改动 `fusion/`。
  - **N1 可移植资产**：上轮重建时源扫描根指向仓库外（另一盘），场景 JSON 与 USD 写入了本机绝对路径。现场景构建器（`sim/scene/context.py`）在场景文件位于仓库内时，源扫描与 lab 资产一律按仓库默认位置（`assets/source/…`、`assets/lab/…`）写相对引用，加载时相对场景文件解析；侧车 `resolved_config` 中资产根与 lab 路径按配置（仓库相对）记录，新增 `asset_references` 列出写入的全部引用。用标准构建器重建 `assets/portal_scene.usd` / `.json`（含新的 `capture.rgb_io` 键）。新增测试：被跟踪的 config/assets 文件不得含盘符、UNC 或常见 POSIX 绝对路径（在 `main` 上无误报，在上一提交上恰好命中 3 处）；构建器在根指向仓库外时仍写逻辑路径。
  - **N2**：`RunWriter.mark_incomplete()` 写 `INCOMPLETE.json`，独立采集（`CaptureSession.run`，自创建过车目录起）与 live 共用；`PngSink.take_failures()` / `log_unclaimed()`：`finish()` 未取走的 PNG 失败在 `close()` 时记录日志（含 before_close 已停止的情形）。
  - **复验（重建后的被跟踪场景，默认入口）**：`sim/capture.py` 0.157×、每台 201/201、Isaac 5957 MiB、过车目录 2179 MiB；`sim/live.py` 0.142×、每台 201/201、Isaac 8474 MiB、过车目录 2182 MiB。本工作区无 `assets/source`（建立指向主检出的目录联接被会话目录策略阻止，未绕过），因此 ReferenceCameras 引用在此不解析；它只用于离线验证渲染，采集与 live 不受影响；在有 `assets/source` 的检出中按相对路径解析。
  - **验证**：`& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → **178/178 OK**。结束后 0 个残留 `kit.exe`。
  - **未验证**：在含 `assets/source` 的检出中打开该场景时 ReferenceCameras 的实际解析（预期正常）；live 失败路径未在 Isaac 中注入故障。

- 2026-12-14 — **M2 审查第 1 轮修复（DeepSeek 7 项）**。分支 `feat/m2-rgb-v3`，仅本地提交，未推送、未合并；未改动 `fusion/`。
  - **#1 场景资产**：用标准构建器 `sim/scene.py` 重建并提交 `assets/portal_scene.usd` / `assets/portal_scene.json`（九台仪器；只把只读源扫描根指向主检出 `E:/work/portal_sim/assets/source`；预览 rgb_left/rgb_right 无异常；`assets/lab/*.json` 侧车只含本机重建签名，未提交）；`tests/test_config_layer.py` 恢复严格的键集合校验。默认 `sim/capture.py` 与 `sim/live.py` 均在该被跟踪资产上验证（不再用私有副本）。
  - **#2 帧交付**：每台 RGB 一个 Replicator writer（`RgbFrameWriter`，与 LiDAR `ScanWriter` 同机制），像素与 `reference_time` 来自同一 payload；纯函数 `portal_core.image_stream.DeliveryGate` 对每次交付计数（kept / 重复 reference time / 同一节拍槽 / 窗口外 / 过车外 / 无时间 / 空缓冲 / 形状不符 / PNG 写失败），连续 `capture.rgb_io.max_consecutive_bad_frames` 次形状不符则该过车失败。
  - **#3–#6**：live JPEG 每个过车一个发布器（计数 published / dropped / errors / pending_at_close，错误用 `logging`）；RGB 在时间轴停止后、live 通道关闭前停止（`drive_pass(before_close=…)`，PNG 排空、JPEG 冲刷）；`finish()` 在 `close()` 之前，清理时排空并记录未取回的 PNG 错误；PNG 写失败的帧从索引移除，过车以 `completed: false` + `rgb_errors` 写出（独立采集随后以错误退出）；live `_finish_pass` 不再抛出：失败时写 `INCOMPLETE.json` 并返回错误 ack，采集中异常结束本次过车并继续服务；没有 RGB 仪器时不构建 RgbCapture，JPEG 质量取自配置；异常跳过按原因计数并记录日志。#7 文档测试数已更新。
  - **Isaac 复验（被跟踪场景，1080p，3 RGB，7.75 sim s）**：dataset `sim/capture.py` **0.154×**（50.4 s），每台 **201/201**（每台 463 次交付 = 201 保留 + 201 同槽第二次渲染 + 61 窗口外，重复/空/不符 0），Isaac VRAM 峰值 5693 MiB（整卡 8230 / 基线 3602），过车目录 2178 MiB（PNG 601 / 547 / 577 MiB）；live `sim/live.py` **0.142×**（54.5 s），每台 **201/201**，live JPEG 603 发布 / 0 丢 / 0 错 / 0 未发，Isaac 8006 MiB（整卡 8842 / 基线 3581），过车目录 2181 MiB。上一条记录中的"RGB 帧交付非确定"已由 writer 回调解决。
  - **验证**：`& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → **173/173 OK**（新增 DeliveryGate 计数与形状不符、PNG 失败上报不吞、JPEG 丢弃/错误/未发计数、`before_close` 顺序、无 RGB 仪器不采集）。结束后 0 个残留 `kit.exe`。
  - **未验证**：live 失败路径（`INCOMPLETE.json`、错误 ack）只经代码审查，未在 Isaac 中注入故障；非零畸变渲染端；4K 实采；带网关订阅者的 live RTF。
  - **下一步**：DeepSeek 第 2 轮复查；无阻断项则由用户批准快进合并 `main`。

- 2026-12-14 — **M2 RGB 完成（rgb_top + rgb_left/rgb_right，九台仪器）与 RTF 分析**。分支 `feat/m2-rgb-v3`（自 `0a87e91`；`f21a334` 导入 `feat/m2-rgb-v2` 未提交改动），仅本地提交，未推送、未合并；未改动 `fusion/`、共享 `assets/` 与 `runs/`。Isaac 验证全部在 `wip/m2/`（私有场景副本 + 输出，未纳入版本库）。
  - **用户决定落实**：(A) `rgb.exposure_s = 0` 理想仿真（2026-12-13），录制 PNG 无损，live JPEG 质量可配置默认 80；(B) 侧面 RGB 按临时安装位置接受（Z 0.133、X +0.16、镜头 Y +0.684/−0.734、HFOV 136°，可配置，镜头待选型），文档与配置中九台仪器的枚举已更新；(C) `rgb.distortion` / `rgb.side_mount.distortion` 为 OpenCV pinhole 系数（k1,k2,p1,p2,k3），默认全零 = 理想针孔，`portal_core/camera.py` 与 `viewer/projection.js` 同一模型，零值逐位复现原投影，非零往返测试；非零时 RTX 相机加 `OmniLensDistortionOpenCvPinholeAPI`（**渲染端未验证**）；(D) live 与 dataset profile 均为 1920×1080 @ 30 Hz，4K 保留为文档参考；(E) 分辨率按 profile（`rgb.profiles`）和按相机（`rgb.camera_overrides`）配置，校验正偶数、16:9（`aspect_ratio`）、不超过 `max_resolution`，manifest `devices.<rgb>.effective` 记录生效值与来源，YAML 含 3840×2160 示例。
  - **RTF 根因与低风险优化（F）**：同步 PNG 编码（zlib 6，3 台 1080p）在循环上占 **158 ms/更新**，是 0.060× 的主因；且循环变慢时 RGB 帧被渲染管线跳过（见下）。已实现（不改变录制数据语义）：`capture.rgb_io` PNG 线程池（背压阻塞、绝不丢帧，manifest 写出前全部落盘）、live JPEG 后台线程（仅显示，满则丢最旧并计数）、非新节拍槽的更新跳过主机回读、RGBA 整块 memcpy 后在工作线程去 alpha（像素一致）。`png_threads: 0` / `live_jpeg_queue: 0` 可恢复同步做 A/B。`capture_diagnostics.loop_timing` 记录每更新 `app.update()` 与 RGB 耗时。
  - **实测（RTX 5080，1080p，3 RGB，7.75 sim s；Isaac VRAM = Windows GPU 进程专用显存峰值）**：
    - dataset（`sim/capture.py` 路径）：之前（`f21a334` 代码）**0.060×**（129.9 s 墙钟）、每台 **150/201** 帧、Isaac 7374 MiB（整卡峰值 9109 / 基线 4749）、过车目录 1741 MiB；之后 `pass_0008` **0.155×**（50.0 s）、每台 **200/201**（缺 seq 1）、Isaac 5402 MiB（整卡 9496 / 基线 4516）、过车目录 2170 MiB，PNG rgb_top 598 / rgb_left 545 / rgb_right 574 MiB（每帧约 2.7–3.0 MiB）。无 RGB 对照 0.252×（Isaac 3127 MiB）。
    - live（`sim/live.py`，含 720p@15 Hz 演示相机，无网关订阅者）：之前 **0.058×**（133.3 s）、每台 **147/201**、Isaac 8401 MiB；之后 `pass_0011` **0.140×**（55.2 s）、每台 **201/201**、Isaac 8227 MiB（整卡 9320 / 基线 4631）、过车目录 2182 MiB，PNG 602 / 549 / 579 MiB；live JPEG 603 帧、丢 0。
    - 隔离（dataset）：同步 PNG 0.064×（135/201）；只回读不写 PNG 0.161×（201/201）；PNG 等级 1 0.156×（201/201，PNG 增至 900/843/875 MiB，无收益，默认保持 6）；仅 rgb_top 0.223×。`app.update()` 无 RGB 65 ms → 3 台 RGB 约 94–100 ms：剩余主耗时是 3 个 RTX 渲染产品本身（约 10 ms/台），RGB 循环开销降至约 6 ms/更新。
    - 回放叠加截图（`pass_0011`，背景 `pass_0012` 空轨，sim_t 4.70 s）：rgb_top / rgb_left / rgb_right 三个底图上 LiDAR 点与融合包围盒（0.744 × 0.923 × 0.256 m，v_est 0.251 m/s）与车体、车轮对齐；截图在本会话 artifacts（不在仓库）。
  - **未解决 / 待用户决定（按收益与风险）**：(1) **RGB 帧交付非确定**：`ReferenceTime` 相对时间轴滞后 0–2 次更新且抖动，重复帧与跳 3 帧都会出现，30 Hz 槽两次渲染都被跳过时缺帧（快循环时 0–2/201，慢循环时 25%）。`/app/hydraEngine/waitIdle=true` 实测无效（199/201）。建议改为 Replicator writer 回调接收每一帧（与 LiDAR `ScanWriter` 同机制），中等风险，需用户批准；缺帧照实记为 missing，从不补帧。(2) 相机 render product 只在保留的 30 Hz 帧渲染（multi-tick 每传感器 tick rate），预计显著降低约 30 ms/更新的渲染开销，中等风险（改变交付时序）。(3) 回读前设备端拷贝（日志 `rendervar copy texture to host is counter-performant`），回读约 3–4 ms/更新，收益小、风险中等。(4) 降低 RGB RTX 渲染质量设置：收益可能大，但改变图像内容，需用户决定。(5) live 显示降频：JPEG 已离线程（0.02 ms/更新），收益可忽略。(6) render product 复用：三台相机位姿不同，不适用。
  - **验证**：`& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → **167/167 OK**（新增：两 profile 默认 1080p、仅改配置切 4K 时分辨率/内参/投影/manifest 一致缩放、按相机覆盖、分辨率校验键路径、畸变零值逐位一致与非零往返及 Python/Node 一致、异步 PNG 与同步逐字节一致且不丢帧、RGBA 去 alpha 一致、live JPEG 丢最旧计数、节拍 peek/commit）。结束后 0 个残留 `kit.exe`、网关已停。
  - **未验证**：非零畸变的 RTX 渲染端；4K 实际采集（只验证了配置/内参/投影一致）；带网关与浏览器订阅者时的 live RTF（本次 live 测量无订阅者）；真实镜头参数。
  - **下一步**：用户决定 (1)/(2)；之后进入 V2a 或 M3。

- 2026-12-13 — **过车结束阶段融合长度拉长与失锁拖影修复（纯 CPU，未启动 Isaac / GPU）**。分支 `fix/fusion-end-length`（基于本地 `main` `1db6e69`），仅本地提交，未合并、未推送；未改动 `sim/`、`gateway/`、`viewer/` 及共享 `runs/`。
  - **根因（跨 `runs/pass_0005`、`wip/pass_0009..0014` 实录与停驻/失锁压力测试证实）**：存在两条耦合的结束段拖影路径：(1) **未配准死推累积（`fusion/motion.py`）**：当 `_register()` 失锁返回 `None`（小车离开走廊或高速急停超 `register_search_m=0.05 m`）时，`MotionEstimator.estimate()` 仍返回未经配准的死推位移并被 `CartAccumulator` 写入小车模型，同时 `OnlineLidarFusion._update_window_displacement()` 继续按旧 `v_est` 外推，导致 `0.6 m/s` 急停后 `L_rob` 由 `0.752 m` 拖成 `2.500 m`（`7,474` 体素）；(2) **停驻尾段滞后速度累积（`t=7.4..7.7 s`）**：小车于 `7.40 s` 停驻后 5 圈中位 `v_est` 滞后衰减（`+0.251 → +0.004 m/s`）、配准跳变 `-31..-36 mm`，继续累积既把静止车身按错速剪切（每 pass 增 `+110..125` 拖影体素），又令静止泄漏钢轨点（`/World/Rails/rail_left`，未膨胀背景）反复落入同一小车体素跨过 `min_observations=2`（`wip/pass_0009` 原始长 `1.094 → 1.551 m`，V1 使用原始 `min/max` 时达 `2.45 m`；`pass_0005` 追加 `2.0 s` 停驻尾原始长 `1.799 → 2.896 m`）。
  - **修复（仅限 `fusion/` 与强类型配置，不伪造数据，保持分层边界）**：
    - `config/fusion.yaml` + `portal_core/config_schema.py`：`lidar_online` 新增 `min_accumulate_speed_mps: 0.05`（非负）与 `max_accumulate_register_delta_m: 0.02`（正数）。
    - `fusion/motion.py::MotionEstimator`：记录 `last_registered` / `last_delta`；`_register()` 返回 `None` 时返回 `(v_scan, None)` 绝不累积未配准点且不推进 `track`；配准成功时仍真实更新 `track` 与 `v_est`（减速追踪不变），但若 `|v_est| < min_accumulate_speed_mps`、`|v_scan| < min_accumulate_speed_mps` 或 `|delta| > max_accumulate_register_delta_m`，冻结向 `CartAccumulator` 写入（返回 `displacement=None`）。
    - `fusion/online.py::OnlineLidarFusion._update_window_displacement()`：失锁（`not registered`）时保持上次可靠窗口位移不再死推飘移；单圈速度低于停驻阈值时以 `v_proj=0` 避免停驻尾过冲。
  - **前后对照与 M1 验收（均基于修改后代码，只读共享 `runs/`，输出隔离至临时目录）**：
    - **M1 `pass_0005`（背景 `pass_0004`）**：`speed` 误差均值/RMSE/最大 **`-0.0001 / 0.0021 / 0.0056 m/s`**（与 `main` 逐项一致）；`extent_p0_5_p99_5_m` **`[0.758, 0.923, 0.256] m`** vs 真值 `[0.769, 0.941, 0.281] m`（与 `main` 一致）；体素 `18,198 → 18,084`（消除 `114` 个停驻尾拖影体素）；每周期 p95/max `41.13 / 47.98 ms`（预算 `100 ms`，超时 `0`）。
    - **实录与停驻/失锁对照**：`runs/pass_0005` 过车中段 `L=0.7478 m` → 结束 `0.7581 m`；`runs/pass_0005 + 2.0 s` 停驻尾体素严格冻结在 `18,084`（新增 `0`）、`L_rob=0.7581 m`、`L_raw` `2.896 → 1.799 m`、末尾位移稳于 `1.5838 m`；`wip/pass_0009` `L_rob=0.7581 m`（V1 为 `2.45 m`）、`L_raw` `1.551 → 1.226 m`、体素 `18,194 → 18,072`；`wip/pass_0010/0013/0014` 均稳于 `0.7580–0.7594 m`（中段 `0.7456–0.7467 m`）；`0.6 m/s` 急停 + `2.5 s` 尾 `L_rob` `2.500 → 0.752 m`。
  - **单测**：`tests/test_fusion_components.py` 新增 3 个确定性单测（未配准不累积不推进、停驻与大跳变冻结、急停/停驻尾及配置边界校验）；非 UTF-8 控制台（`chcp 1252` + `PYTHONUTF8=0`）运行 `& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → **146/146 OK**（22.8 s，含分层与配置消费边界测试）。0 个残留 `kit.exe`。

- 2026-12-12 — **统一融合视图 Fusion View 实现（替换 Overview 页，保留 Sensors 页）**。分支 `feat/fusion-view`（自本地 `main` `3d11afa` 建分支，并合入 `main` `d09dd1d` 明亮场景修复），仅本地提交，未合并、未推送；共享 `E:/work/portal_sim/assets/` 与 `runs/` 只读未改动。
  - **新增 / 修改**：
    - 配置与相机标定：`config/viewer.yaml` 新增 `display`（`alignment_warn_s`、`max_background_points`、`range_color_m`、色盲友好 `colors` 调色板），`portal_core/config_schema.py` + `portal_core/config.py` 新增强类型校验与 `#RRGGBB` 校验；新增纯函数模块 `portal_core/camera.py`（针孔内参、look-at 外参、按 `config/presentation.yaml` 生成演示相机标定、3D→2D 参考投影，无 Isaac / 无 truth 依赖）；`sim/live_session.py` 在 `meta.streams.presentation`（`camera`、`preset_cameras`）、每帧 `frame.camera` 及 `status.camera` 发布当前预设相机内参和门架系位姿。
    - 融合与网关：`fusion/preprocessing.py` + `fusion/online.py` 新增只读显示诊断接口 `removed_background()` 与 `track_t`（不改变融合算法输出）；`gateway/fusion_worker.py` 新增纯融合估计 `cart_bbox_portal()`（仅由累积体素范围 + 估计位移 `displacement` 派生，绝不读真值）、`removed_bg` 抽稀载荷与空 `alerts: []`；`gateway/state.py` 在 `scan_preview` 增加逐点 `range_b64`/`intensity_b64`，`_device_meta()` 暴露录制标定 `origin`/`rpy_deg`，`snapshot()` 保留 `removed_bg`；`gateway/__main__.py` 新增 `build_client_config()` 从配置与 `scene_calibration.json` 组装仪器规格/FOV/外参、门架线框几何、预设相机与显示令牌。
    - 前端（`viewer/`，零外部依赖）：新增纯逻辑模块 `viewer/projection.js` 与 `viewer/fusion_logic.js`（浏览器与 Node 单测共用）；替换 Overview 为统一融合视图并保留 `#sensors` 页与 `viewer/acquisition.js` 契约：底图切换（演示渲染明确标注非仪器 / 顶部 RGB 如实显示未采集 / 纯 3D）；REPLAY 无演示帧自动切至纯 3D 并提示；纯 3D 下画中画 3D 点云自动隐藏；6 路可用图层（LiDAR 当前扫描按设备/距离/强度、融合累积、融合追踪 3D 框、告警、传感器 FOV、已去除背景点）+ 热像 M3/声学 M4 默认折叠于“规划模态 Planned”且如实标为未采集；时间对齐 HUD（帧/扫描偏移与 stale/missing 不插值）；底部 8 设备健康条原地更新 DOM（修复 4 Hz 重绘丢焦点）并支持点击画面/健康条打开右侧设备检视器。
  - **单元测试**：新增 `tests/test_fusion_view.py`（9 个确定性单测：Python 与 Node 跨预设投影一致性 `<1e-9 px`、时间对齐/过期/缺失逻辑、REPLAY 自动切纯 3D 与 PiP 自动隐藏、图层状态与规划组折叠、纯融合 bbox、逐点 range/intensity、`viewer.display` schema 校验），更新 `tests/test_boundaries.py` 将 `portal_core.camera` 纳入纯模块与观测模块检查。全套运行 `& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → **128/128 OK**（20.4 s）。
  - **Isaac 6.2 实机联调与回放验证**（本机 RTX 5080，只读共享 `E:/work/portal_sim/assets/portal_scene.usd`（含 `d09dd1d` 明亮光照）与 `runs/`，输出隔离至工作树 `wip/data/out`；后台启动 `sim/live.py` 与 `python -m gateway --live --background pass_0004`，经 Orchestrator 浏览器面板驱动 `http://127.0.0.1:8780/`）：
    - **4 视角实时对齐验证**（`pass_0010`，`v_est` 0.250–0.252 m/s，融合尺寸 0.767–0.774 × 0.945–0.946 × 0.276 m，实测 RTF 0.229–0.233×，端到端 Δt +17–150 ms）：`overview`、`trackside`、`portal_closeup`、`cart_follow`（运动跟随相机）四个预设全部实拍检查，融合 3D 框、累积体素、双 LiDAR 回波与门架传感器标记均与明亮渲染小车与门架精确对齐。
    - **暂停 / 检视器 / 重连 / 重置 / Sensors**：暂停于 `sim_t=4.717 s` 后由 `cart_follow` 切至 `overview` 渲染静帧且 `sim_t` 严格不变（`sim_t_unchanged=True`），开启已去除背景点并打开 `lidar_left` 检视器（原始点数 127,122 / 显示 7,946、延迟 6.0 ms、外参完整）；继续运行中途浏览器断开 3 s 后重连，双侧 **67/67** 圈零缺失（`ll_miss=0, lr_miss=0, fusion_proc=134, backlog=0, rejected_obsolete=0`）；Reset 确认进入 `idle`（`Epoch 3`）并清空扫描/融合/PiP；`顶部 RGB` 底图如实显示未采集；`#sensors` 页正常工作。`shutdown` 后 0 个残留 `kit.exe`。
    - **离线回放验证**：`python -m gateway --replay pass_0005 --background pass_0004 --rate 1.0 --port 8781`（无 Isaac）实测 RTF 0.998×，浏览器自动切至纯 3D、显示无演示画面提示并自动隐藏 PiP。
  - **产物**：会话产物目录 `fusion_view_design.html`（设计稿）+ 7 张设计态截图 + 9 张实机/回放验证截图（`live_01_overview.png`、`live_02_trackside.png`、`live_03_portal_closeup.png`、`live_04_cart_follow.png`、`live_05_paused_inspector.png`、`live_06_reset_idle.png`、`live_07_rgb_not_captured_planned.png`、`live_08_sensors_page.png`、`live_09_replay_pure3d.png`）。
  - **未验证 / 遗留**：(1) `rgb_top`（M2）、`thermal_*`（M3）、`acoustic_*`（M4）尚无采集代码，仅验证了如实未采集状态与标定展示；(2) `alerts` 仅支持结构渲染，M4 缺陷检测接入前为空数组；(3) 回放仍无时间轴 seek / 单步（属 V2a）；(4) 演示帧仍仅在 live 发布、不写入 `runs/`（属 V2a）；(5) 过车结束后速度趋零导致融合外包长度拉长属既有多圈融合算法行为（**已于 2026-12-13 在 `fix/fusion-end-length` 修复，见上方记录**）。
  - **独立审查第 1 轮修复（DeepSeek，4 项全修，分支 `feat/fusion-view`）**：
    1. **回放底图切换延后至 meta 到达后**：`viewer/fusion_logic.js::resolveBaseMode()` 新增 `metaKnown` 条件，`viewer/app.js` 在 `S.meta !== null` 前不做自动切换；meta 已知且用户未手动选择时，含演示流用 `presentation`，不含演示流自动切 `pure3d` 并显示提示。
    2. **`removed_bg` 零重算、异常隔离、计时与按需发送**：`fusion/preprocessing.py::ScanPreprocessor.process()` 直接缓存单次背景查询命中的 `last_removed_bg`（移除重算路径）；`gateway/fusion_worker.py` 用 `try/except` 保护 `removed_bg` 序列化（异常记警告且照常发融合结果）、把同步额外耗时计入 `proc_ms`、移除重复 `4000` 默认值（缺 `max_background_points` 报错），并通过 `POST /api/display`（`{"removed_bg": bool}`）按需生成。
    3. **回放外参严格取自录制 manifest**：`portal_core/camera.py::rotmat_to_rpy_deg()` 从 `sensor_to_portal` 反算 `rpy_deg`；`gateway/state.py::_device_meta()` 与 `gateway/__main__.py::build_client_config(..., replay_manifest=...)` 在回放模式一律优先录制 manifest 标定，未录制仪器置 `origin=None, rpy_deg=None, calibration_source='not_recorded'`，绝不回退工作树 `scene_calibration.json`。
    4. **消除前端显示硬编码回退**：`config/viewer.yaml` 与 `portal_core/config_schema.py` 新增 `viewer.display.intensity_color_range`、`fusion_bbox_fill_alpha` 与 `sensor_fov`（深度与 FOV 上限）；`viewer/fusion_logic.js::validateDisplayConfig()` 作为唯一来源校验，配置缺失时在界面显式报错并禁用叠加层。
    - **验证**：`tests/test_fusion_view.py` 增补 7 个确定性单测，全套 `& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` 在非 UTF-8 控制台（`chcp 1252` + `PYTHONUTF8=0`）运行 **135/135 OK**（20.2 s）；后台 `python -m gateway --replay pass_0005 --background pass_0004 --rate 1.0 --port 8782` 冒烟确认 manifest 标定、按需 `POST /api/display`（开启后 `lidar_left` 1717 背景点）、浏览器零控制台报错与 Pure 3D 自动切换，结束后 0 个残留 `kit.exe`。
  - **独立审查第 2 轮与 Pure 3D 实机问题修复（分支 `feat/fusion-view`）**：
    1. **融合层单一来源（课程纠偏，消除网关/前端融合计算）**：将全部融合输出收归 `fusion/` 单一来源，移除 `gateway/fusion_worker.py` 中的 `cloud_dimensions`、`cart_bbox_portal`、`_display_displacement` 及单调钳制，网关仅做带采集身份的中继与显示抽稀，前端不做任何融合计算（`tests/test_boundaries.py` 新增分层断言）：
       - `config/fusion.yaml` 新增 `lidar_online.extent_percentiles: [0.5, 99.5]`（`portal_core/config_schema.py` 强类型递增区间校验）；`fusion/accumulation.py` 提供唯一共享的 `cloud_dimensions(cloud, percentiles)` 与 `cart_bbox_portal()`，由 `OnlineLidarFusion` 与 `evaluation/m1_lidar.py` 共同调用（M1 离线指标逐比特不变）。修复 `pass_0014` 中因 1 个静态钢轨噪声泄漏体素（1/18,152，`/World/Rails/rail_left [raycast]`，`bg_voxel=0.01, dilate=0`）将原 `min/max` 长度拉成 `1.868 m` 的问题（修复后 `L = 0.758 m`）。
       - `fusion/online.py::OnlineLidarFusion` 新增无单调钳制的公共窗口末时刻对齐 `_update_window_displacement()`（按扫描窗口 `t_end` 外推并合并双侧估计；实测 `pass_0005`/`pass_0013`/`pass_0014` 行进段 `0` 次回退，真值误差均值 `0.29–0.64 mm`、最大 `1.46–1.92 mm`，且真实反向运动可立即响应）；`gateway/hub.py::BrowserClient` 将 `fusion` 队列键改为全局 `'fusion'`（保持 `scan` 按流覆盖）。
    2. **Pure 3D 初始轨道视角与车轮“重影”核查**：`viewer/projection.js` 新增 `orbitFromPose(eye, target)`，`viewer/app.js` 改由当前演示预设（默认 `overview`）派生 Pure 3D 初始轨道相机（去除硬编码 `yaw=-2.38`；左右手系 `det=+1` 无镜像，用户手动拖拽后保留其视角）。核查截图 `5.png` 中的车轮“双轮廓”：`pass_0014` `cart_cloud()` 中前左/前右轮中心 X 仅差 `0.9 mm`、后左/后右轮仅差 `1.4 mm`，无沿 X 拖影，视觉上的双轮廓系斜视透射未遮挡 3D 点云同时看到小车近侧与远侧四只实车轮所致。
    3. **3D 视图中 LiDAR 周围空洞核查结论（非缺陷，物理几何表现）**：基于 `pass_0013`/`pass_0014` 原始扫描与真值命中路径量化验证：(a) OS0 ±44.5° 垂直视场盲锥在安装高度下方地面形成直径 `1.24 m`（左）/ `1.08 m`（右）的圆形盲区（`lidar_right` `d_xy < 0.39 m` 地面 0 回波）；(b) 传感器前方朝向轨道为 `0.40 m` 真实空气（`r < 0.35 m` 前方零点）；(c) 对侧 `lidar_left` 射向 `lidar_right` 下方地面的射线在 `y=-0.44 m` 处高度 `z=-0.044 m` 被右侧钢轨（过车时还被车体）遮挡，1:16 抽稀后仅余 ~6–12 个蓝点；(d) `only_self` 隐藏自身 `~8.7 cm` 外壳，`scan_preview` 1:16 抽稀对全部 128 线与距离段无偏（6.0–6.5%），无背景剔除或近距裁剪缺陷。
    4. **审查第 2 轮 2 项次要修复**：`gateway/__main__.py::build_client_config()` 回放模式 LiDAR 垂直 FOV 严格取自录制 manifest 仰角表，缺失时置 `None` 不再回退工作树 `sensors.yaml`；`gateway/app.py::set_display_options()` 对 `POST /api/display` 未知字段返回 HTTP `400`，并在 `docs/SENSOR_FUSION.md` 补全接口文档。
    5. **可调显示点预算与覆盖/盲区标注图层**：
       - `config/viewer.yaml` 与 `portal_core/config_schema.py`/`config.py` 新增 `viewer.browser.{min_points_per_scan, max_points_per_scan_cap, points_per_scan_step}` 强类型及交叉范围校验；`gateway/state.py::scan_preview()` 改为按 `ring` 稳定分组后等步长抽稀（保证 1:k 对所有线无偏、任意 2 的幂次步长不与线数混叠）并支持缓存最新原始扫描按新预算即时重抽稀；`POST /api/display` 接受 `max_points_per_scan` 并按硬上限校验（越界/非法类型/未知键返回 `400`）；前端 LiDAR 图层新增点预算滑块与实时抽稀读数（`1:N · shown/total`），纯显示不改融合输入。
       - 新增默认关闭的 **覆盖与盲区标注** 图层（`coverage`，含开关、透明度与图例区分观测点 / 垂直盲区 / 轨面参考网格 `z=0` 非观测地面）：`viewer/projection.js::lidarBlindZoneGeometry()` 严格由标定外参（回放取 manifest）、垂直 FOV 上下界 `vfov_bounds_deg` 与 `config/portal.yaml` `ground_z` 计算上下盲锥与地面足迹，绝不填充或伪造观测点。
  - **下一步**：提交上述修复后由用户于实时浏览器复验，随后决定是否合入 `main`；之后进入 V2a（采集录制演示帧 + 回放 seek/step）或 M2（顶部 RGB 采集与投影）。

- 2026-12-12 — **修复场景预览与实时演示画面过暗/近灰度问题**。分支 `fix/render-dark`（基于本地 `main` `3d11afa`），仅本地提交，未合并、未推送；共享 `assets/` 与 `runs/` 未改动。
  - **根因（Isaac Sim 6.2 + RTX 5080 A/B 实测证实）**：提交 `1adde9c` 未改动任何灯光（`DomeLight` 600 + `DistantLight` 300 均位于无穷远）或 3DGS，仅新增 `/World/LidarProxy/room/mesh`（735,568 三角形 + 封闭双面六面体兜底外壳 `[-3.427..3.648, -1.479..4.626, -0.371..2.5]`）并仅写入 `primvars:hideForCamera = true`。在 Isaac Sim 6.2 RTX 中：`primvars:hideForCamera` 仅隐藏主相机光线，封闭外壳仍对无穷远穹顶光与太阳光投射阴影，挡住全部光照，导致网格小车与 3DGS 同时变黑且近灰度（`presentation_overview` `mean_rgb=[11.99, 12.01, 12.02]`、`chroma=0.29`；`rgb_top` `[15.24, 15.18, 15.18]`、`chroma=0.27`）。对照组将 `/World/LidarProxy/room` 设为 `invisible` 后立即恢复 2026-12-11 22:15 亮度与色彩（`overview` `[166.46, 158.49, 150.23]`、`chroma=22.77`）。
  - **为何不采用网格侧 primvar**：(1) `primvars:doNotCastShadows = true` 虽然恢复画面，但在 RTX 6.2 中会把网格从 RTX LiDAR 移除——代理的直接 RTX 命中数从每侧 ~323 万 / ~286 万降为 **0**，强迫 15.88M 射线经 Warp 重投射（基线 7.00M），在 3DGS 孔洞处丢点（`lidar_left` 总点数 −215,131 / −2.53 %，`lidar_right` −91,723 / −1.09 %，小车点数偏移 +1.94 % / +2.47 %）；(2) `primvars:invisibleToSecondaryRays = true` 会覆盖 `hideForCamera`，使隐藏的灰白体素房间代理、钢轨与彩色传感器方盒重新对相机可见；(3) 灯光侧 `inputs:shadow:enable = false` 无效（画面仍为 `[11.94, 11.96, 11.97]`）。
  - **修复**：新增可配置字段 `scene.shadow_excluded_paths`（`config/scene.yaml`，默认值 `[/World/Rails, /World/Portal/frame, /World/Portal/sensors, /World/LidarProxy]`；类型与 `/World` 路径校验见 `portal_core/config_schema.py`、`portal_core/config.py`）。`sim/scene/rig.py:exclude_from_light_shadows()` 在 `/World/Lights/*` 的 `UsdLux.LightAPI` 上写入 USD `collection:shadowLink`（`includeRoot = true`，`excludes = shadow_excluded_paths`），由 `sim/scene/build.py` 写入生成的场景 USD，同时由 `sim/live_session.py:setup()` 在会话层应用（因此 `--scene` 打开修复前的共享 `portal_scene.usd` 时实时演示相机也立即恢复正常，不改动磁盘资产）。新增配置校验单测（`tests/test_scene_layer.py`、`tests/test_config_layer.py`）。
  - **渲染与 LiDAR 验收（临时目录重建场景，共享 `assets/` 与 `runs/` 只读未改）**：
    - 7 路标准预览（`sim/scene_preview.py` 方式，匹配位姿，修复前共享 USD vs 修复后重建 USD）：`presentation_overview` `mean_rgb` `[12.0, 12.0, 12.0]`（chroma `0.3`）→ `[171.9, 163.2, 154.7]`（chroma `24.0`）；`trackside` → `[163.3, 154.2, 146.7]`；`portal_closeup` → `[160.1, 151.0, 140.6]`；`cart_follow` → `[152.3, 139.3, 130.9]`；`rgb_top` `[15.2, 15.2, 15.2]` → 完整彩色，且原相机隐藏钢轨/门架代理投在 3DGS 上的假黑影一并消除；`thermal_left`/`thermal_right` 正常。所有代理网格对相机 100% 不可见。
    - 实时演示相机（`sim/live_session.py` 直接以只读打开修复前共享 `portal_scene.usd`，1280×720）：4 个预设全部恢复明亮全彩（`overview` `[175.5, 166.6, 157.4]`、`trackside` `[162.7, 154.2, 146.2]`、`portal_closeup` `[158.1, 150.1, 139.0]`、`cart_follow` `[152.4, 139.9, 130.7]`；修复前 `overview` `[11.3, 11.3, 11.3]`）。
    - 同 seed（42）双 LiDAR 对照（67 圈/侧，修复前基线 vs 修复后重建 USD）：`lidar_left` 总点数 `8,516,870 → 8,517,012`（`+0.002 %`），房间代理直接 RTX `3,232,390 → 3,233,176`（`+0.02 %`）、raycast `3,082,943 → 3,082,352`（`−0.02 %`），小车 `−0.00 %`、门架 `−0.00 %`、钢轨 `−0.00 %`、外壳 `−0.01 %`；`lidar_right` 总点数 `8,435,655 → 8,435,464`（`−0.002 %`），房间代理直接 RTX `2,856,014 → 2,856,058`（`+0.002 %`）、raycast `3,308,726 → 3,308,487`（`−0.007 %`），小车 `+0.00 %`、门架 `−0.00 %`、钢轨 `+0.02 %`、外壳 `−0.03 %`；`gs_returns` 替换 `6,995,476 → 6,994,406`，丢弃 `0`。全类别均在 RTX 运行间抖动内。
    - 对比产物：会话产物 `render_dark_comparison.html`（含 7 路标准预览、4 路实时预设、5 组 A/B 诊断及双 LiDAR 分类别对照表）。
    - 非 Isaac 单测：`& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → **118/118 OK**。结束后 0 个残留 `kit.exe`。
  - **审查修复与合入 `main`（Codex 审查 1 项次要，提交 `48d6313`；本地快进合入 `main`，未推送）**：`sim/scene/rig.py:exclude_from_light_shadows()` 原先在空列表时提前返回并使用 `AddTarget()`，导致会话层覆盖 `shadow_excluded_paths`（如 `[]` 或子集）无法清除根层已写入的阴影排除项 → 改为对所有灯光始终调用 `CreateExcludesRel().SetTargets(targets)` 显式覆写目标列表；新增无 Kit 分层 USD 回归测试 `tests/test_scene_layer.py::ShadowLinkTests`（在 `f15fc05` 上失败、修复后通过，全套单测 **119/119 OK**）。
  - **场景资产重生成（`E:/work/portal_sim` `main` 默认根目录运行 `& "$env:ISAAC_SIM_DIR\python.bat" sim\scene.py`）**：已重生成 `assets/portal_scene.usd`（SHA-256 `b820448755f5c038858d9556dc30da55ef41d6ac6a6c296b1f161580e741242a` → `59e31624c929bbfda6f3795d1157193da7ce9b9bb0e615bfa2dac68e4fd9099d`）与 `assets/portal_scene.json`（`d0176ac9eafe1294a9c0cec30350e56c562794bb6c970f9c0ec129d8da9de250` → `e4ebb99c1c01c58431b2c42818c3ee486417c4ed74b1e973577b4b6b53505f14`）；核对全部 4 条引用均为相对路径（无 `E:/` 绝对路径），`/World/LidarProxy/room/mesh` 有效且带 `hideForCamera=True`，`/World/Lights/{dome,sun}` 均带 `includeRoot=True` 与 4 条 `shadowLink` 排除项；`preview/final_scene/` 全部 7 张预览图已直接查看确认明亮全彩、无异常；`main` 上重跑全套非 Isaac 单测 **119/119 OK**，0 个残留 `kit.exe`。

- 2026-12-12 — **V1 live viewer（live 先行，用户决定）**。分支 `feat/v1-live-viewer`（基于本地 `main` `196dbfc`），提交 `bbe4426` 与审查第 1 轮修复，仅本地提交，未合并、未推送。
  - **新增 / 修改**：`sim/live.py`（入口，无导入副作用）、`sim/live_session.py`（一个 Isaac 进程、一次加载 stage，多次过车 = 同一连续时间轴上的采集 epoch；复用 `CaptureSession` 的传感器、3DGS 重投射与机身遮挡；演示相机独立 render product，每 `updates_hz / presentation.live.rate_hz` 次更新取一帧，后台线程 JPEG 编码后发到 live 通道；控制命令在两次更新之间执行，状态真正改变后才确认）；`sim/capture_plan.py`（`epoch_origin_ns`、`rebase_scan`）；`portal_core/live.py`（消息类型 meta / scan / frame / status，每个订阅者按类型分别限长，预览永不挤掉扫描，meta 不丢）；`portal_core/live_control.py`（状态机 idle → running ⇄ paused → completed，reset → idle 新 epoch，shutdown 仅运维；命令校验、回环控制通道、限速 Pacer）；`portal_core/live_metrics.py`（实测实时因子 = 仿真时间增量 / 墙钟增量、速率、缺口计数）；`gateway/`（`python -m gateway --live | --replay <pass>`，标准库 HTTP + SSE，只绑 127.0.0.1；网关内运行 `fusion/online.py`，扫描队列不限长；每个浏览器有界队列；设备健康；回放复用同一消息格式与状态机）；`viewer/`（Overview、Sensors，无外部依赖）；`config/viewer.yaml`（新配置节）、`config/presentation.yaml` `live`、`runtime.live.queue_frames / queue_status / control_port`、`runtime.gateway`（端口不得为 8226、互不相同，配置层强制）；测试 `tests/test_live_viewer.py`（31 个），`tests/test_boundaries.py`（网关 / 查看器边界：无真值路径、无 8226、无 Isaac 导入、无外部资源；纯模块与入口无副作用导入），`tests/test_config_layer.py`（schema 消费检查覆盖 `gateway/`）。
  - **单测**：`& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests` → `bbe4426` 时 **110/110 OK**（原 79 + 新 31，均不需 Isaac）；审查第 1 轮后 117/117。
  - **Isaac 实测**（本机 RTX 5080，Isaac Sim 6.2；场景以只读方式打开共享 `E:/work/portal_sim/assets/portal_scene.usd`（`--scene`），`PORTAL_SIM_LAB_ASSETS_ROOT` / `SOURCE_SCAN_ROOT` 指向共享资产，`PORTAL_SIM_RUNS_ROOT` = 共享 runs（只读，背景用空轨 `pass_0004`，A9 之前录制），`PORTAL_SIM_OUTPUT_ROOT` = 工作树 `wip/data/out`）。命令：`sim\live.py --scene <共享场景>`，`python -m gateway --live --background pass_0004`，浏览器（Orchestrator 浏览器面板）打开 `http://127.0.0.1:8780/` 驱动。
    - 探查（2026-12-12）：演示相机 annotator 与 LiDAR writer 共存，720p 每次更新约 14 ms；`timeline.pause()` 后 `app.update()` 能渲染新视角且不产生 LiDAR 扫描；空闲不更新时 LiDAR 时钟连续；关闭 render product 更新不可靠，未采用。
    - **pass_0009**（浏览器 start，完整过车，过车中途浏览器断开 6 s 后重连）：每侧 **67/67** 圈（与独立采集相同），时间单调；网关收到 134 圈、融合处理 134 圈、缺口 0、积压最大 0、各级丢弃 0（live 通道、编码队列、浏览器队列）；演示帧 117 渲染 / 117 编码 / 117 到达网关，序号缺口 0。浏览器连接 3 次、断开 2 次，采集与融合不受影响。
    - **pass_0010**（start → 运行中切换视角 → pause → 暂停时切换视角（渲染静帧，同一仿真时间 3.017 s）→ resume → speed ≤0.1× → 不限速 → 运行中 reset）：所有命令均在仿真确认后返回（view 84 ms、speed 292 ms、start 48 ms；reset 11.7 s，因为要先写出已采集的 64 + 64 圈全分辨率数据）；reset 写出部分 pass（`end_reason: reset`，每侧 64 圈，时间单调），新 epoch 清空界面与融合。
    - **实测**（监控 0.5 s 采样）：实时因子（不限速）中位 0.19–0.20×（单 pass 窗口值 0.09–0.28；manifest 中按有效墙钟 0.206 / 0.241）；请求 ≤0.1× 时实测 0.102×；演示帧墙钟 fps 中位 3.1–3.3（= 15 帧/仿真秒 × 实测实时因子，随机器而变，不写死）；端到端延迟（Isaac 渲染 → 浏览器显示）p50 13–15 ms、p95 35–63 ms；扫描 发布 → 网关 中位 6.5–8 ms、最大 19.5 ms；融合每圈 17–34 ms（预算 100 ms），发布 → 融合完成 ≤ 47 ms；JPEG 1280×720 q80 约 45–97 KB、编码 7–15 ms；显存（整机 nvidia-smi）启动前 2488 MiB，运行峰值 6105 MiB（≈ +3.6 GB）。融合速度 0.248–0.252 m/s（计划 0.25），过车中尺寸 0.75–0.77 × 0.946 × 0.27–0.28 m。
    - 无头复测（`wip/explore/drive_live.py`，修改 manifest 计数后）：pass_0011 完整 67/67，pass_0012 reset 3/3，每 pass 帧计数正确；`shutdown` 后进程退出，无残留 Isaac / kit 进程。共享 `runs/`、`assets/` 无任何文件改动（按修改时间核对 0 个）。
    - 回放：`python -m gateway --replay pass_0005 --background pass_0004 --rate 1.0` → 134/134 圈、融合 134、实测 0.997–0.998×，演示画面显示“本 pass 未录制”。
  - **截图**：会话产物目录 `screenshots/`（10 张：回放、运行、重连后、完成后融合点云、Sensors、轨旁运行、暂停、暂停切换视角、≤0.1×、reset 后空闲）。01 号截图拍于修复“画面已到但仍显示 no frame 遮罩”（CSS `[hidden]` 被 `display:flex` 覆盖）之前。
  - **未验证 / 遗留**：(1) 演示画面很暗且近乎灰度（与上方遗留问题“场景预览变暗”相同，2026-12-11 23:42 加入代理背板后出现，未查因），画面是真实渲染，未做处理；(2) 演示帧只在 live 中发布，不写入 runs（V2a 需要录制演示帧）；(3) 帧取自 annotator 在该次更新后的数据，帧与仿真时间的精确对应（是否滞后一帧）未验证；(4) 融合尺寸为累积体素外包范围，过车结束后速度估计趋零，长度被拉长（pass_0009 结束时 2.45 m），属融合算法行为，未改；(5) reset 的确认要等部分 pass 写完（约 12 s）；(6) 只在本机测量，其他机器的实时因子与 fps 会不同（界面显示实测值）；(7) RGB、热像、声学五路仪器无采集代码，界面显示 not captured；(8) 回放无 seek / step。
  - **下一步**：编排会话审查本分支后决定是否合并；之后 V2a 在采集中录制演示帧（`runs/<pass>/presentation/<preset>/`）并实现回放 seek / step。
  - **审查第 1 轮（Codex，4 项，已修）**：(1) reset 时仍在处理的 epoch-1 融合结果被标成 epoch 2 → 每个扫描、帧、融合结果携带采集身份（`generation` + `epoch`；generation 每个仿真 / 回放会话一个，仿真重启后 epoch 重复也能区分），网关在状态锁内拒绝过期数据并计数（`rejected_obsolete`）；(2) 回放在 reset / pause 已确认后仍可能投递旧扫描 → 回放的 meta、status、扫描都在回放锁内发出，命令只能在正在投递的扫描完成后确认，扫描带采集身份；(3) 浏览器重连时先登记队列后取快照，会重放快照前的 meta 清掉有效样本 → 网关所有状态修改与广播在同一把锁内，`Gateway.subscribe()` 在锁内原子地取快照并登记队列；另外浏览器队列改为按流“最新覆盖”（同一流的新样本替换排队中的旧样本，计入丢弃），一条忙的流不会挤掉另一条流唯一的待发样本；(4) Sensors 页 reset 后仍显示上一 epoch 的演示画面 → `viewer/acquisition.js`（纯函数，浏览器与 Node 共用）按采集身份同步 Overview / Sensors 图像，采集变化时清空并隐藏。每项都有强制交错（事件 / 屏障）的单测，在 `bbe4426` 的独立临时工作树上复跑确认按审查描述的原因失败（融合结果被标成 epoch 2；reset / pause 在扫描投递中被确认；重连后 `lidar_right` 丢失；旧图像未清除），修复后通过；连续 5 次运行稳定。
  - **冒烟发现并修复的新问题**：reset 之后再 start 的完整 pass 每侧只有 66 圈（pass_0014）。原因：epoch 原点向上取整到下一个扫描边界（时间轴 3.817 → 3.9 s），而更新次数仍从 start 时刻起算，pass 提前约 0.08 仿真秒结束，最后一圈未投递。新增 `sim/capture_plan.epoch_updates`，把原点前的更新次数加到计划次数上，并加单测；首个 pass（原点 0）不受影响。
  - **第 1 轮后单测**：**117/117 OK**（110 + 7）。浏览器驱动的 Isaac 冒烟（修复后）：pass_0015 start → pause → resume → 中途 reset（每侧 8 圈，部分写出），Sensors 选中演示画面，reset 后只显示新 epoch 的静帧；pass_0016（原点 1.9 s）start → 中途浏览器断开 6 s 重连 → pause → resume → 完成：每侧 **67/67**，网关收到 67 + 67、融合 134、缺口 0、过期数据拒绝 0、live 通道与浏览器队列丢弃 0；实时因子中位 0.20–0.22×；显存峰值 5792 MiB。截图：会话产物 `screenshots/review_round1/`。结束后无残留 Isaac 进程。
  - **审查第 2 轮（最终轮）**：前 4 项确认已修。新的次要问题：演示帧异步 JPEG 编码，reset 前采集的 epoch-1 帧可能在 epoch-2 meta 之后发出，被读取端标成 epoch 2 并计入新 epoch。修复：`LiveSource` 对帧使用帧条目中采集时记录的 generation + epoch，网关在状态锁内、缓存与健康计数改变前拒绝；测试 `LateEncodedFrameTests.test_late_frame_keeps_capture_identity_and_is_rejected`（在 `3380863` 上失败，修复后通过）。单测 118/118。按编排决定不再进行自动审查。


- 2026-12-12 — **重构合入 main，删除 P0 安全网**（用户批准，仅本地，未推送）。`main` 由 `69f8385` 快进到 `b3325b9`（`refactor/p0-safety-net`，无合并提交，工作树切到 `main`，文件不变）；其他分支与工作树未动。
  - **删除内容**（从未被跟踪，均在 `.git/info/exclude` 的 P0 段中，共 61 个文件、5 895 308 字节）：`tests/fixtures/`（`m1_small` 回放片段与 golden `expected.json`、`make_m1_fixture.py`，56 个文件）、`tests/baselines/`（`metrics_pre_refactor.json`、`scene_snapshot.json`）、`tests/test_m1_regression.py`、`tests/test_pure_functions.py`、`tools/scene_snapshot.py`，以及这两个测试模块的 `__pycache__` 编译缓存和 `.git/info/exclude` 中的 P0 段。没有被跟踪的代码依赖它们（`tests/test_config_layer.py` 的 `LEGACY_HARNESS` 只是跳过名单，文件不存在时无影响）。
  - **保留的回归保护**：跟踪的无 Kit 单测 **79/79 OK**（原 86 个中 7 个在被删的 P0 文件里：1 个 golden 回放、6 个纯函数测试）：分层 / 真值隔离 / `/World` 字面量 / 无副作用导入的边界检查，配置契约与 schema，融合组件，采集层（对照冻结的 P3 前 `finalize()`、类别表与真值文件名，A9 机身步骤），M1 评估，以及用合成录制跑 `run_fusion`、`m1_lidar`、`pointcloud_view` 的集成测试。不再有基于真实录制的 golden 回放、场景快照比对和人工指标基线；Isaac 侧行为靠经用户批准的采集 / 场景运行并在本文件记录证据。
  - **遗留（同日经用户批准处理完毕）**：`docs/ENGINEERING_STANDARDS.md` §6/§7 及角色表已改为以跟踪单测（79 个）作为回归保护，不再引用已删除的 golden 回放与场景快照；`wip/explore/p0_*`（5 个探查脚本与日志）已删除；编排会话 provision 目录中的 readiness 脚本与 `overlay.sha256` 已去掉 P0 检查与哈希项（保留 `.claude/agents` 覆盖），基线改为当前 `main` HEAD、期望 79 个测试。

- 2026-12-12 — **A9：每台 LiDAR 只看不见自己（用户批准，改变仿真结果）**。分支 `feature/a9-own-body-only`（基于 `d2f8a36`），提交 `395c755`，在 `refactor/p0-safety-net` 上 `--no-ff` 合并为 `4863c91`（无冲突）。合并后无 Kit 单测 **86/86 OK**（P3 后 76 + 新 10），M1 golden 不变，67/67 个受保护 P0 文件哈希一致，共享资产 15 个文件不变，派生资产 "up to date" 未重建。
  - **设计**：两台 LiDAR 在同一 stage 同时渲染，RTX 不能按 LiDAR 区分可见集合，所以 RTX 仍在会话层隐藏场景中装配的全部 LiDAR 外壳与 os0_mesh（与本次采集哪几侧无关）。新回波处理步骤 `lidar_bodies`（固定顺序 `gs_returns → lidar_bodies → range_noise`，配置层强制）对每台 LiDAR 的全部射线再与**其他** LiDAR 的外壳 + OS0 模型网格求交（warp，每侧单独 BVH），更近的命中替换回波；自身机身不在自身集合中。`config/capture.yaml`：`lidar_bodies: only_self`（默认），`all_lidar_bodies` = A9 之前的行为（可用 `sim/capture.py --lidar-bodies all_lidar_bodies` 覆盖）；`other_sensor_bodies: [rgb, thermal, acoustic]` 控制非 LiDAR 外壳（默认全部可见，同 A9 之前）；删除 `hide_own_housing` / `hide_own_model`（RTX 隐藏改为固定行为，测量依据保留在注释）。回波类别（`config/hit_classes.yaml`）：`LiDAR housings (placeholder boxes)`（外壳 body 是占位方盒 0.087 m，回波形状只是近似）与 `LiDAR OS0 model meshes`（OS0 资产模型网格），按录制标定 frame_id 解析 LiDAR id。manifest `capture_diagnostics.lidar_bodies` 记录模式、每侧回波数与遮挡 prim；M1 报告按模式如实说明。
  - **only_self vs all_lidar_bodies（同 seed，空轨 + 过车）**：对面机身回波每侧每圈约 49–50（占位外壳约 35 + OS0 模型约 14），左右对称，落在对面外壳朝向观察者的面（97–98 % 在外壳 ±5 mm 内）与 OS0 模型网格（其超出占位方盒约 2 cm）；自击 0（<0.15 m 的回波是各自安装立柱，两种模式相同，A9 之前即存在）。其他类别变化即被对面外壳挡住的门架 / 房间代理回波（离线方盒遮挡复核每侧约 2350，与外壳命中数一致）；cart、rails、其他传感器外壳在 P3 Stage A 运行间波动内。
  - **融合影响**：对面机身回波 0 个进入小车走廊（|y| ≤ 0.507 m，外壳在 |y| ≈ 0.75–0.84 m），99.5 % 被背景去除；速度、尺寸、前景纯度、小车点数在运行间波动内（第一轮 only_self 单圈速度最大误差 0.0137 m/s，修复后复跑 0.0075，判为 RTX 波动）。**live**：only_self 过车 + `run_fusion --live` 134/134 圈、0 丢失、0 超预算（p95 延迟 32.7 ms）。
  - **审查（Codex 一轮，CHANGES REQUESTED，3 中 + 1 低，已修）**：(1) `range_noise` 可排在 `lidar_bodies` 之前会让加噪后的前景被机身错误替换（1.5999 m vs 1.6 m 复现）→ 配置层与处理器强制顺序，单测复现（错误顺序下 200 个前景中 103 个被替换）；(2) 只处理参与采集的一侧 → 按装配实例管理 RTX 隐藏与求交集合，单侧采集两种模式均有单测；(3) 旧录制缺标定 frame_id 时评估 / 查看器报错 → 缺元数据时走通用类别，单测；(4) all_lidar_bodies 模式文案、OS0 网格被标成占位方盒 → 按模式与几何拆分类别与说明。修复后 Isaac 复跑 only_self 空轨 + 过车：对面机身回波 L 3303 / R 3355（上轮 3304 / 3352），自击 0，其他类别在波动内。
  - **遗留问题**：共享 `runs/pass_0002`–`pass_0006` 均为 A9 之前录制（无对面外壳回波）；新录制默认包含对面外壳回波，两者对比时需注意。`gs_returns.dropped_no_mesh_hit` 是中间计数：被机身补回的射线仍计入（小问题，未修）。上条 P3 遗留 (c) A9 已完成。

- 2026-12-12 — **重构 P3：采集层（A4、A5、B5、B6，仅结构，行为不变）**。分支 `refactor/p3-capture-layer`（基于 `bc61d53`），提交 `cb295a1`，在 `refactor/p0-safety-net` 上 `--no-ff` 合并为 `0798d25`（无冲突）。合并后无 Kit 单测 **76/76 OK**（原 60 + 新 16），M1 golden 不变，67/67 个受保护 P0 文件哈希一致，共享 `assets/lab`、`assets/source` 15 个文件 size/mtime/sha256 不变，派生资产均 "up to date" 未重建。
  - **A4**：`sim/capture.py` 改为无导入副作用的入口（`main()`）；新增 `sim/capture_session.py`（`CaptureSession` 持有舞台、传感器、回波处理器、live 发布端；`ScanWriter(session=..., side=...)`），取消模块级可变字典 `LIVE`；新增纯函数模块 `sim/capture_plan.py`（`PassPlan` 时间计划、`drive_pass` 时间轴循环）。
  - **A5**：新增纯函数模块 `sim/lidar_returns.py`：解码 → `capture.yaml lidar.return_processing` 配置的步骤链（`gs_returns`、`range_noise`）→ 转 `LIDAR_DTYPE` 并按时间排序；丢弃点保留到最后，随机数消耗与原 `finalize()` 相同。`capture.yaml` 新增 `return_processing: [gs_returns, range_noise]` 与 `validation_rays: 2000`（原代码常量）。**A9 未做**：所有 LiDAR 外壳与 os0_mesh 仍全部隐藏（`hide_own_housing` / `hide_own_model` 默认行为不变）；“只隐藏自身”以后可作为新的回波步骤或隐藏范围配置项加入。
  - **B5 / B6**：新增 `config/hit_classes.yaml`（按 `scene.paths` 键定义类别前缀、评估标签、查看器调色板，取值复现 P3 前两张表）与 `portal_core/truth.py`（`hits_name` 读写共用的真值文件名、`HitClasses`、按录制时路径约定解析）；`portal_core/writer.py` 新增 `write_lidar_hits` / `write_hit_prims` / `write_cart_trajectory`（延迟导入 truth，`import portal_core` 不加载真值模块）；`evaluation/m1_lidar.py`、`tools/pointcloud_view.py` 删除各自的 `/World` 前缀表与文件名拼接。`tests/test_boundaries.py`：`/World` 字面量检查扩展到全仓库（tests 与 `sim/usd_paths.py` 除外），新增真值隔离检查（fusion / 观测读取端导入不加载 `portal_core.truth`，导入白名单）。新增 `tests/test_capture_layer.py`（冻结的旧 `finalize()`、旧类别表、旧文件名逐位对照）。
  - **Stage A（旧代码，同 seed 运行间波动）**：RTX 输出不逐位重复：每侧 67 圈扫描数组 0/67 相同，每圈点数 ±~180，hit 表 122 vs 121 条，类别计数 ±10²，3DGS 替换数 ±~500，静态抖动随 empty 变化 ≤0.01 mm。逐位稳定的只有计划驱动字段：扫描数/丢弃数、t_start 与 ts_ns、轨迹、标定、plan、time_base、devices（ring_elevation 除外）、monotonic。
  - **Stage C（新代码）**：同一数据上新旧 M1 `report.md`、点云查看器 HTML/PNG 字节一致；新采集 empty / cart / live 的稳定字段全部一致（例外：一次 cart 采集第 13 圈两侧 `delivered_timeline_s` 早 1 个 update，live 与 empty 一致，判为渲染投递调度抖动，原因未证实）；同一 empty 下 5 个 cart 样本（3 旧 / 2 新）M1 指标偏差 ≤0.4 %，量级与旧代码运行间波动相同；live 134/134 圈、0 丢失、0 超预算；live 投递顺序（每周期右先于左）用旧代码复现，属既有行为。证据与对比表在会话产物 `p3_capture_layer_report.md`。
  - **独立审查（Codex，一轮，CHANGES REQUESTED，3 项中等，已修）**：(1) `return_processing` 省略 `gs_returns` 会让 manifest 诊断为 null、评估报错 → 配置层与处理器都要求包含 `gs_returns`；(2) 评估/查看器用工作树的场景路径约定解释旧录制（Cart 改名 Wagon 后共享 pass_0005 的小车 prim 从 95 降到 0）→ 改为按 manifest `resolved_config.scene.paths` 解析，未记录时用 `hit_classes.legacy_scene_paths`（复现：改名后仍为 95）；缺少 cart 类别在配置层报错；(3) 更新异常时时间轴不停、live 端口不关 → `drive_pass` 在 finally 中停止时间轴并关闭发布端，发布端创建即登记所有权（无 Isaac 单测模拟异常）。修复后一次 live 过车采集复核稳定字段无变化，134 圈、0 丢失。
  - **遗留问题**（在下方波次 2 清单基础上追加；原清单第 9 项中的 P3 已完成，第 1 项场景重生成见 `bc61d53`，其余未变）：
    - (a) 真值边界的直接读盘检查（`truth/`、`labels.json` 字面量）需覆盖将来的 `gateway/`。
    - (b) 文档需同步：`portal_core/truth.py` 是真值读取的允许例外（仅评估与登记的诊断工具使用；fusion / gateway / 观测读取端不得导入），ENGINEERING_STANDARDS §4/§7 与 PROJECT_STRUCTURE 需写明，并列出新模块与 `config/hit_classes.yaml`。
    - (c) ~~A9（只隐藏自身外壳）待用户批准~~ 已批准并实现（2026-12-12，见上方 A9 记录）。
    - (d) 审计路线图 P0–P5 已全部完成；V1（gateway + viewer）未开始；`refactor/p0-safety-net` 合并到 `main` 等用户决定。
    - 另：`portal_core/config.py` 中注明 P3 移除的 `portal.scene` 兼容视图仍在（`evaluation/m1_lidar.py` 读取场景输出路径）；`capture.yaml replace_static_roots` 仍是 `/World` 字面量（配置允许）；同一进程内连续两次采集未在 Isaac 中实测。

- 2026-12-12 — **重构波次 2 合并（P4、P5 收尾、P2）**。在 `E:/work/portal_sim` 的 `refactor/p0-safety-net` 上按序 `--no-ff` 合并：P4 `647980d` → `c441437`；P5 follow-up `d977332` → `c29b004`；P2 `409adc9` → `0af4fe7`。P2 合并只在 `portal_core/config.py` 的 schema 导入列表冲突，取并集：保留 P2 的 `portal.scene` 兼容视图与场景 schema，以及 P4 的 `evaluation` 配置节与校验。合并后无 Kit 单测 **60/60 OK**（P2 分支 50/50），M1 golden 不变，67/67 个受保护 P0 文件哈希一致。
  - P2 内容：`sim/scene.py` 改为无导入副作用的薄入口；新增 `sim/scene/` 包（context、placement、rig、sensors、cart、cart_sources、checks、export、build），以及 `sim/usd_geom.py`、`sim/usd_paths.py`（唯一的 `/World` 路径解析处，路径来自 `config/scene.yaml` 的 `paths`）、`sim/runtime.py`（共用 Isaac 启动）、`sim/geometry.py`；`config/scene.yaml` 由 `portal.yaml` 的 scene 段拆出；`sensors.yaml` 新增 `instances`（`rgb_top` 参数块改名 `rgb`，新增 `lidar.sim_config: OS0`），构建器按类型注册；删除 `room_box`、方块钢轨分支和 `tools/check_lidar_background.py`；运行时 assert 改为显式异常；新增 `tests/test_boundaries.py`、`tests/test_scene_layer.py`。
  - P2 的 Isaac 验证（P2 工作树，共享资产以只读覆盖 `PORTAL_SIM_LAB_ASSETS_ROOT` / `PORTAL_SIM_SOURCE_SCAN_ROOT` 指向 `E:/work/portal_sim/assets`；RTX 5080 峰值 6.9/16 GB）：`--rebuild-cart` 后 28 张纹理逐字节一致，`appearance.json` 内容不变（类别改为排序后可复现，相对 HEAD 只有一次性键序变化），`rail_cart.usd` 文本只有 `cart_sources` / `cart_component` 元数据变化；`scene_snapshot.py --check`（经只读包装器 `wip/explore/snapshot_check.py`，只把 `gs_edit.ensure_derived` 改为按共享根检查）8 处差异全部归类：新增 `config_sha256/scene`、`cart_asset_sha256` 和 3 个配置哈希，3 个跨盘引用变成 `E:/` 绝对路径属于环境差异，没有 prim、变换或属性差异；audit 通过（61 网格、28 纹理、7 frame）；validate_cart IoU 0.8873 / MAE 37.11 / PSNR 13.36 dB / SSIM 0.4168 / 轮廓 4.30 px，17 视角（基线 0.8878 / 37.15 / 13.34 / 0.4154 / 4.29；同场景重复渲染噪声 IoU 4e-4、轮廓 0.06 px）；采集验证：重构后有车无 live 的 pass 与重构前 pass 逐键对比，calibration / streams / time_base / plan 一致，融合回放 134 圈、0 超预算；P1 清单中的 live 模式 67/67 圈、0 丢失。共享 lab 资产 sha256 / mtime 前后一致。
  - 修复：P1 签名问题（共享资产根在仓库外时，派生资产签名把绝对路径算入哈希，会触发重建全部 4 个共享资产；改为按 YAML 原始路径计算，`Config.as_dict(resolve_paths=False)`）；`sim/capture.py` 原有的模块级变量 `runtime` 遮蔽了 `from sim import runtime`（首次重构后采集即暴露，改为别名 `sim_runtime`）；审查第 1 轮三项：传感器类型与安装方式组合在配置层校验（`SUPPORTED_MOUNTS`），`cart_component` 必须是 `cart` 的直接子 prim 且冻结资产记录组件路径，冻结小车源哈希新增 `cart_inputs`（小车颜色、由轨距派生的 wheel `center_y`、cart-only splat 选区）。
  - 遗留问题（原文，deferred_issues.md）：
  > Deferred issues after refactoring wave 2 (2026-12-12). Record in docs/FUSION_STATE.md as open items; do not fix now.
  >
  > 1. assets/portal_scene.usd and assets/portal_scene.json were NOT regenerated with the P1/P2 code in a committable layout (the P2 worktree on C: produced absolute E:/ reference paths). Regenerate in the original workspace E:/work/portal_sim with default roots: `& $env:ISAAC_SIM_DIR\python.bat sim\scene.py` (Isaac run; needs user approval), then `tools\scene_snapshot.py --check`, then commit the two files.
  > 2. Scene previews render dark/greyscale. Bright previews date from 2026-12-11 22:15; the LiDAR room proxy backstop shell was added 23:42 (commit 1adde9c). Pre-existing, not caused by P1/P2; root cause not investigated.
  > 3. Doc drift left for a docs pass: docs/PROJECT_STRUCTURE.md:~47 tool list still mentions the deleted tools/check_lidar_background.py; docs/PROJECT_SPEC.md:~134 camera-hidden paths now live in config/scene.yaml; docs/ENGINEERING_STANDARDS.md:~154 conditional rendering.yaml mention; ENGINEERING_STANDARDS.md wording nits at ~65 (P1 migration status) and ~71 (config-to-all-layers paraphrase).
  > 4. P4 renamed two evaluation report keys. For comparison with tests/baselines/metrics_pre_refactor.json: lines 158,164 share_over_5cm -> share_over_threshold; lines 109,150 cart_hits_lost_with_rev7_min_0p5_m -> cart_hits_below_comparison_min_range_share.
  > 5. Output isolation is by configuration, not enforced in code: the default layout keeps runs_root == output_root == runs/. Consider rejecting output_root == runs_root when runs_root points outside the repository.
  > 6. fusion Background.from_empty_run now requires resources or cache_dir (intentional tightening; document in the API).
  > 7. Local-only file .claude/agents/simulation-engineer.md:20 still references config/rendering.yaml (untracked; update when agent definitions are revised).
  > 8. Remaining low-severity review nits from P2/P4 reviews (wording, minor code tidiness) were not addressed under the simplified process.
  > 9. Not started / pending decisions: P3 capture layer (A4, A5, B5, B6; A9 own-body rule needs user approval); V1 gateway + viewer; merging refactor/p0-safety-net into main.

- 2026-12-12 — **P5 文档跟进（P1 + P5 合入后清理）**。分支 `docs/p5-followup`（基于 `refactor/p0-safety-net` @ `5048182e3610`），仅改文档、未提交。
  - **已合入基线**：P5 工程规范（`810012f`）与 `AGENTS.md` 协作审查规则（`025419a`）已与 P1 配置层（`b6db768`，合入 `eb5799b`）共同合入 `refactor/p0-safety-net`（合入提交 `5048182`）。独立审查结果：P1 经 Claude Opus 两轮审查通过（approve with nits），P5 经 Codex 审查通过（approve with nits）。
  - **本次文档清理**：
    - `docs/SENSOR_FUSION.md`：移除 § Implemented scene boundary 中已删除工作负载配置文件的过时描述，明确当前不存在场景基准或工作负载配置文件（待 M5/V4 定义）；同步 §9 实验契约路径（实验计划放在 `experiments/`，派生结果写入经校验的输出根）。
    - `docs/PROJECT_STRUCTURE.md`：移除配置列表中过时的工作负载配置引用，补充 P1 新增项（`config/runtime.yaml`、`config/scene_calibration.json`、`portal_core/config.py` + `config_schema.py`、`sim/asset_signatures.py`、`sim/lidar_settings.py`、`tests/test_config_layer.py`），说明 seed 与根目录默认值位于 `RuntimeConfig`（`config/runtime.yaml` 为空覆盖映射），并如实说明默认兼容布局（`runs_root` 与 `output_root` 均为仓库内 `runs/`）+ 通过配置覆盖实现派生输出隔离，共享录制按约定只读。
    - `docs/FUSION_STATE.md`：将现有工作表中的 `preview/scene/` 修正为实际的 `preview/final_scene/`，在 Start here 中补充指向 `docs/ENGINEERING_STANDARDS.md`（及 `docs/PROJECT_STRUCTURE.md`），并新增本条记录（未改动 `.claude/` 与 `docs/ENGINEERING_STANDARDS.md`）。
  - **验证**：改动前 readiness 门禁 `READINESS=PASS`（8 项全通过）；改动后在 Isaac Sim 自带 Python（`E:\App\isaacsim\python.bat`，未启动 Kit / Isaac Sim）下复跑全部非 Isaac 单元测试 `28/28 OK`，`git diff --check` 通过。
  - **未验证与下一步**：P1 在 Isaac Sim 运行时的行为（场景启动、USD 与七路标定校验、跨盘资产引用、GPU raycast、实时采集）仍**未验证**，将在 **P2** 中验证。下一步：合入本次文档清理后进入 P2。

- 2026-12-12 — **重构 P1：配置层**。分支 `refactor/p1-config-layer`，基线 `4b08d5f95a7c`。Readiness 八项通过，原有 13 个测试通过。工作树改动留待本地审查。
  - **C1、C3、C4、C5、D6**：新增 `portal_core/config.py`、`config_schema.py`、`config/runtime.yaml`。集中校验类型、范围、必填项、未知键和跨文件引用。配置优先级为 schema 默认值、仓库 YAML、`PORTAL_SIM_ENV` 选定的覆盖、运行时环境变量、CLI。迁移 `sim/` 与 `tools/` 的配置入口，Isaac 启动前校验。保留传感器分组，轮心从轨距派生，两项 RTX 近距覆盖从同一值派生，随机种子统一到运行时 schema。删除未使用的 `config/rendering.yaml`，更新相关注释并统一文本读取编码。
  - **C2、资源隔离**：`portal_core/lidar.py`、`fusion/{online,background}.py`、`tools/{run_fusion,pointcloud_view}.py`、`evaluation/m1_lidar.py` 逐路使用 manifest 设备参数。旧录制缺少字段时保留兼容回退及来源记录。`--use-current-lidar-config` 将覆盖值及其来源写入结果。采集 manifest 追加 `resolved_config`，推理仍通过原观察字段白名单访问数据。运行时区分录制输入、结果输出、实验室资产、源扫描四个根目录，支持各自的 `PORTAL_SIM_*_ROOT`。默认本地 `runs/` 布局兼容原入口。独立输出根承载融合、评估、点云和背景缓存。新采集为已有录制预留 pass ID。
  - **C6、B10、B11**：用户于 2026-12-12 批准将 `config/scene_calibration.json` 纳入版本库，并确认文件中七个传感器的 `frame_id`、`origin`、`rpy_deg` 与原 `preview/baseline/scene_metadata.json` 完全一致。本工作树已核对这七路字段也与 `assets/portal_scene.json` 完全一致。基线由配置加载器读取，缺失即失败，场景构建逐项匹配，将随 P1 改动一并提交。Raycast 设备由 `runtime.gpu_device` 配置。实时通道由 `portal_core/live.py` 使用可配置的轮询、连接和关闭时限，关闭时先等待队列发送和 `end`。
  - **独立审查修订**：`sim/asset_signatures.py` 统一 Gaussian 和房间代理的 sidecar 归一化，离线对照三个 Gaussian 签名及房间代理 tag `c3a72a893d3ff5397061cdd656ff7f20b912ac181b84d4b6b756521b9fd45936` 均匹配。已解析的仓库内根以相对路径记录，仓库外根保留绝对路径。`runtime.yaml` 仅存项目覆盖，所有默认值（含 seed）及保留端口只有一处定义。RTX 属性由 `sim/lidar_settings.py` 派生。采集每次更新前显式设置下一步车位姿。场景时间码由场景构建写入，采集脚本读取并记录，已修正两处 YAML 注释。已跟踪的 M1 测试通过 loader 读配置。背景、评估和查看器函数显式接收资源或设备参数。融合结果只存算法配置和所用几何，逐路设备参数及来源保留在摘要。
  - **验证**：各批完整测试均通过（27、28、28、28 个）。最终 `& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests -v` → `Ran 28 tests in 3.647s / OK`（13 原有、15 新增）。`test_replay_matches_golden` 匹配原 `expected.json`。合成录制覆盖融合、评估、查看器、配置覆盖和共享输入文件保护。错键演示为 `sensors.lidar.min_ragne_m: unknown key`。26 个变更中的 Python 文件通过 `-m py_compile`，`git diff --check` 通过，P0 overlay 67 个文件哈希匹配。
  - **下一步**：P2 在 Isaac 中验证场景启动、USD 及七路标定、跨盘资产引用、GPU raycast 和实时采集。P1 只完成离线验证及语法检查，Isaac 运行行为仍待验证。冻结车资产未重建，P2 核对配置和脚本变更引起的源哈希告警。P5 同步 `PROJECT_SPEC.md`、`PROJECT_STRUCTURE.md`、`SENSOR_FUSION.md` 中的配置、输出、manifest 和标定基线路由。审查第 6 项由 Team Lead 整合两分支后交给 P5，移除 `SENSOR_FUSION.md:296` 和 `PROJECT_STRUCTURE.md:36` 过时的 `rendering.yaml` 描述，并记录受保护的 `.claude/agents/simulation-engineer.md` 中的同类引用。当前无远端，堆叠 PR 待提交及推送授权，目标为 `refactor/p0-safety-net`。

- 2026-12-12 — **Refactoring P0: safety net** (architecture audit approved by the user, "从 P0 开始"; audit report: Claude Doc "portal_sim 架构审计报告"). Branch refactor/p0-safety-net from m1-dual-lidar, not committed (a first commit was undone at the user's request). No production code changed. **Local-only by the user's decision:** the refactoring safety net is not to be pushed and will be deleted after the refactoring. The files below are excluded in .git/info/exclude (not .gitignore) and exist only on this machine: tests/fixtures/, tests/baselines/, tests/test_m1_regression.py, tests/test_pure_functions.py, tools/scene_snapshot.py. Only the refreshed assets/portal_scene.{usd,json} and this entry are candidates for a commit.
  - New: tests/fixtures/make_m1_fixture.py → tests/fixtures/m1_small/ (5.3 MB: pass_0004/0005 scans 20–31 per LiDAR, device profile applied, cropped to the fusion corridor + 0.05 m; no truth). Cropping is exact: fusion on the fixture equals fusion on the uncropped source scans over the same window (all 24 per-scan results and the 7 115-point cart cloud identical; wip/explore/p0_fixture_equivalence.py). The fixture background uses those 12 empty scans only, so its numbers differ from the full-pass M1 results.
  - tests/test_m1_regression.py replays fusion on the fixture against tests/fixtures/m1_small/expected.json (per-scan v_est, displacement, foreground, accumulated counts; cart-cloud count, bbox, mean, per-source split; timing excluded; float tolerance 1e-9). Golden recorded with the 1adde9c code: v_est final 0.2443 m/s, 7 115 cart points. A 1.5× register_step_m perturbation makes it fail (wip/explore/p0_mutation_check.py). Re-record only for an intended change: `python tests/test_m1_regression.py --record`.
  - tests/test_pure_functions.py: surface_nets (sphere within half a voxel, closed manifold, valid indices; empty field), voxel_keys / Background.contains (floor across zero), LidarProfile.ring_lut vs kept_rings with a shuffled elevation table, non-uniform thinning rejected. sim/scene.py helpers (ear_clip, rotmat) are not covered: importing scene.py starts Isaac Sim (audit A1); covered after P2.
  - tools/scene_snapshot.py → tests/baselines/scene_snapshot.json (659 prims: type, authored attributes with array hashes, relationships, reference/payload arcs, world transforms, root-layer customLayerData). `--check` exits 1 with a path-level diff; verified on a mutated copy (moved sensor, deleted prim). Rebuilding the scene with the current code (`sim/scene.py --no-preview`) gives an identical snapshot. That rebuild also refreshed a stale value: assets/portal_scene.{usd,json} carried the sensors.yaml hash from before the last M1 sensors.yaml edit; only that hash changed (git diff: 1 line in the .json).
  - tests/baselines/metrics_pre_refactor.json: copies of the local evaluation_m1 report (pass_0005), fusion replay/live summaries (pass_0005/0006) and the latest tools/validate_cart.py comparison (preview/comparison/metrics.json, 2026-12-11 22:17: mean IoU 0.888, MAE 37.2, PSNR 13.34 dB, SSIM 0.415, contour 4.29 px, 17 views), with source paths and timestamps.
  - All tests: `& E:\App\isaacsim\python.bat -m unittest discover -s tests` → 13 passed (6 M1 + 1 regression + 6 pure). Scene check (needs Isaac): `& E:\App\isaacsim\python.bat tools\scene_snapshot.py --check` → identical. Pre-existing, not fixed in P0: the Live test leaves an unclosed socket (ResourceWarning).
  - Next: P1 config layer (typed loader with validation; reprocessing reads calibration and profile from the run manifest), each step checked with the commands above. A9 (opposite LiDAR visible) still needs a separate decision.

- 2026-12-11 — **M1 dual LiDAR complete** (branch m1-dual-lidar, committed at the user's request). Final additions: REV8 range noise in capture (sensors.yaml range_noise, seeded per LiDAR from capture.yaml seed); evaluation/m1_lidar.py writes runs/<pass>/evaluation_m1/report.{json,md}. Final runs (runs/ is local): pass_0004 empty, pass_0005 cart, pass_0006 live (capture --live + run_fusion --live concurrently). pass_0002/0003 are older REV7-era 0.3 m passes kept only for the REV7 comparison images.
  - M1 evidence (report for pass_0005 with background pass_0004): both LiDARs 67 scans, 11 warm-up/boundary scans dropped, monotonic float64 times, no empty outputs, ~126–127k points/scan, 128/128 native and 64/64 profile rings return. 6 994 322 3DGS returns re-cast, 0 dropped; re-cast vs RTX on mesh hits |dr| median 1.6 mm. Hit classes: room proxy 73–74 %, portal frame (post behind the sensor) 16.5–16.8 %, cart 4.2–5.0 %, rails 3.8–5.1 %, housings 0.6–0.9 %. Cart hits below 0.5 m (lost with REV7): 44.7 % left, 36.5 % right. Static jitter with noise: |dr| median 2.9 mm, p90 7.9–8.1 mm, >5 cm 0.6–1.1 %. Background removal keeps 92.4 % of cart points at −0.02..0.02 m and 100 % above; corridor foreground 99.84 % cart.
  - Online fusion: replay 1× and live both 134 scans, 0 periods over the 100 ms budget (per-period max 36 / 43 ms), latency p50 21.5 / 25.1 ms, p95 38 / 33 ms; speed error mean −0.0001 / −0.0002 m/s, RMSE 0.0021 m/s, max 0.006 m/s (truth 0.25); cart extent p0.5–p99.5 0.758 × 0.923 × 0.256 m vs bbox 0.769 × 0.941 × 0.281. Unit tests 6/6.
  - Limits: simulation only (OS0 REV7 128-ch RTX profile thinned to emulate REV8 64-ch / 0 m); range bias, intensity, dual returns and crosstalk not modelled; room proxy checked against the 3DGS only, not against the physical room; capture runs at ~0.28× real time with re-casting.
  - Next: V1 scene/point-cloud viewer with 3DGS and mesh layers (design agreed in chat, not started); then M2 (RGB + presentation in the same pass).

- 2026-12-11 — M1: LiDAR-only room proxy and 3DGS return replacement (user chose option 1). Branch m1-dual-lidar, not committed.
  - Findings that drove it: (1) background removal had deleted most of the cart — kept 0 % at 0–2 cm, 2 % at 2–6 cm, 29 % at 20–30 cm — because 3DGS returns in the empty pass land at random depths, including mid-air in the corridor, and filled the background voxels; the LiDAR (z 0.374 m) does see the wheel bottoms down to z ≈ 0. (2) A clear_glass non-visual material on the splat prim changes nothing (82 482 vs 82 454 3DGS returns) — no way to hide 3DGS from the LiDAR alone. (3) The "hide own model" fix had never worked: os0_mesh is a sibling of os0/sensor, not a child; capture now hides from the parent. Earlier REV8 passes contained ~15k self-hits per scan at 5 cm; they were deleted.
  - New: sim/room_proxy.py (cleaned 3DGS, opacity ≥ 0.2, scale ≤ 0.2 m, 3 cm voxels, σ 1 voxel, iso 0.15, floaters < 300 voxels removed, rail/portal boxes excluded, plus a backstop box shell at the 0.5/99.5 % splat extents) → assets/lab/room_lidar_proxy.usdc (735 568 triangles) + JSON sidecar; scene.py references it at /World/LidarProxy/room, hidden from cameras. sim/lidar_raycast.py (warp BVH: static meshes in the portal frame, cart in its own frame shifted by the planned x at each ray time). capture.py finalize(): replaces 3DGS returns, truth path suffix " [raycast]", records replaced / dropped counts and a re-cast check of RTX's own mesh hits. First proxy version (opacity ≥ 0.5, iso 0.3, no shell) left 78 % of 3DGS rays without a mesh hit.
  - fusion.yaml: background voxel 0.01 m, no dilation (was 0.03 m + 1).
  - Evidence (pass_0004 empty, pass_0005 cart, pass_0006 live): 7.0–7.2 M 3DGS returns replaced per pass, 0 dropped; re-cast vs RTX on the same prim |dr| median 1.5 mm (p95 5 cm, from the portal post 6 cm from the sensor — beam-origin offset). Static jitter of replaced returns: median 0.3 mm, p90 1.1 mm, >5 cm 0.1 % (3DGS: 3.3 cm / 54 cm / 44 %). Cart points kept after background removal: 97 % at 0–2 cm, 100 % above. Foreground 99.9 % cart (0–5 stray points per scan). Fused cart (replay 1×): speed 0.242–0.255 (median 0.250), extent p0.5–p99.5 0.759 m long (bbox 0.769), width 0.944, top 0.276, wheels down to z ≈ 0; 2 stray points remain. Live: 134/134 scans, 0 dropped, per-period max 42 ms, latency p50 26 / p95 32 ms. Capture wall time rose to ~27 s for 7.75 s simulated (raycast in the writer callback). Unit tests 6/6.
  - Not done: no range-noise model (REV8 1σ 0.25–1.5 cm); replaced-point intensity is a placeholder (0.5 × |cos|); room proxy accuracy against the real room not measured (front surface can sit ~1–2 cm off the splat centres); per-ring / hit-class report under evaluation/ still pending.
  - Next: add the REV8 noise model, write the M1 evaluation report, then commit M1 when asked.

- 2026-12-11 — M1 continued: REV8 at 0 m, live channel and real-time online fusion (user decisions: REV8 with minimum range 0.0 m; "real time" = option A, fusion keeps up per scan, simulation may be slower). Branch m1-dual-lidar, not committed.
  - sensors.yaml: hardware_revision REV8, min_range_m 0.0; simulated near range 0.02 m (nearRangeM and minDistBetweenEchosM). All 128 native rings now return (the 7 "dead" downward rings were the old 0.3 m near-range cut); ~124k returns per scan (94.5 % of 131k beams). Capture also hides the OS0 asset's own os0_mesh (14.8k self-hits per scan at 5 cm otherwise). Remaining near returns are real: portal post behind the sensor (0.05–0.11 m), neighbouring acoustic housing.
  - 3DGS realism finding: on a static scene, 3DGS returns jump between consecutive scans (|dr| median 3.3 cm, p90 54 cm, 44 % > 5 cm) while mesh proxies are stable (0.16 cm). Walls/ceiling therefore look like speckle, not OS0 scan lines. The particle-field schema has no "hide from LiDAR only" switch. Not yet addressed; options in the next action.
  - Viewer: no random thinning (it had shown ~11 % of the points and broken the ring pattern); int16-mm coordinates, frame stride, whole room by default; `--cart-cloud` shows the fused cart cloud.
  - Live channel: portal_core/live.py (localhost TCP, allowlisted meta, bounded per-subscriber queue with drop count); capture `--live`; RunWriter moved to portal_core/writer.py (only truth writer). Online fusion fusion/online.py + fusion/background.py + tools/run_fusion.py; config/fusion.yaml.
  - Speed estimation history: point-count X profile collapsed to ~0 m/s while the cart passed the LiDARs (density follows the sensor); binary X-Z occupancy still 0.15–0.20 m/s mid-pass (visible window fixed to the sensor); scan-to-model registration (per-LiDAR previous registration; left/right are ms apart) gives 0.243–0.254 m/s over the whole pass.
  - Evidence: runs pass_0004 (empty, REV8 settings) as background; pass_0005 replay at 1× pacing: per-period processing p95 24 ms / max 25 ms (budget 100 ms), latency p50 17 / p95 27 ms; fused cart cloud 12 203 points, length 0.785 m (bbox 0.769), width 0.943 (0.941), top 0.276 (0.276) after the ≥2-observation filter (without it 45 stray points up to 3 m away). Live end-to-end pass_0007 (capture --live + run_fusion --live concurrently): 134/134 scans, live_dropped 0, per-period max 34 ms, latency p50 22 / p95 24 ms, speed 0.244–0.258 (median 0.250, truth 0.25). Unit tests: tests/test_m1_lidar.py, 6 passed under Isaac's python (`-m unittest`).
  - Runs kept: pass_0002/0003 (REV7-era 0.3 m settings; REV7 vs native comparison), pass_0004 empty, pass_0005 cart, pass_0006 live with the superseded estimator, pass_0007 live final. pass_0001 deleted (cart frozen bug).
  - Next: decide how to make room returns realistic (LiDAR-only room proxy mesh + filtering 3DGS hits, or accept 3DGS speckle as background); per-ring and hit-class statistics report under evaluation/; commit M1 when asked.

- 2026-12-11 — M1 dual LiDAR, in progress on branch m1-dual-lidar (not committed).
  - Repo move: scripts/ → sim/ (scene, gs_edit, cart_refinement, presentation, scene_preview) and tools/ (validate_cart, audit_scene, check_lidar_background, open_scene); config/doc paths updated. Cart drift hash now ignores CRLF/LF (a git checkout had flipped line endings and triggered a false drift warning); cart re-frozen, 28 textures byte-identical. Build and audit pass after the move.
  - Datasheets provided by the user: OS0 REV7 v3.0 (min range fixed 0.5 m; 512/1024/2048 @ 10/20 Hz) and REV8 v4.0 (min range 0.0 m, 0.3 optional, 0.5 default). sensors.yaml: hardware_revision REV7 [ASK purchase], channels 64 (uniform thinning of the native 128), 1024 @ 10 Hz, min_range_m 0.5 applied at read time; sim records ≥ 0.3 m (sim_min_range_m); aux_output_level FULL. The scene check now reports both LiDAR origins closer than 0.5 m to the cart bbox (left 0.325 m, right 0.370 m).
  - Probe (wip/explore/lidar_probe.py): the placeholder LiDAR housing encloses the sensor and blocked ~2/3 of rays (cart hits 2939 vs 8162 with the own housing hidden) — capture hides each LiDAR's own body in the session layer. GMO per scan: ~88k points, ts = k × 100 ms, offsets 0–100 ms, spherical (az°, el°, m), channelId 0..127. **3DGS is visible to RTX LiDAR**: ~78k of ~88k returns per scan have object IDs that map to no prim (1–5 m: walls, floor, ceiling); proxy rails/portal/housings and cart map via StableIdMap.
  - New: config/capture.yaml (0.25 m/s, x −0.8 → +0.8, warm-up 1 s, tail 0.3 s); sim/capture.py; portal_core/ (run_io: LIDAR_DTYPE x,y,z,intensity f32, ring u16, t f64; Run with allowlisted manifest; lidar: profile ring thinning + min range); fusion/lidar_merge.py (portal-frame merge for a time window); tools/pointcloud_view.py (self-contained WebGL HTML with time slider and colour modes + top/side PNGs).
  - Runs (runs/, ignored): pass_0002 empty track, pass_0003 moving cart (pass_0001 deleted: the cart was frozen at x_start because USD time samples authored after stage load are not rendered; capture now sets the translate before each update). Both: 67 scans per LiDAR kept (10 warm-up/boundary dropped), t 1.0–7.7 s, monotonic times, no empty outputs, 7.75 s sim in 15–16 s wall (real-time factor ≈ 0.5). Cart-hit extents follow the truth trajectory (e.g. t 4.2 s: −0.35..+0.35 m, truth centre +0.013). Rings 120–124, 126, 127 (elevation −39.6° … −44.5°) return nothing on both sides — cause not yet checked.
  - Finding: with REV7 min range 0.5 m the side frame and body disappear while the cart passes the portal (only wheels remain); native 0.3 m shows the full truss and electronics box (runs/pass_0003/viewer_hw vs viewer_native side.png).
  - Open: user asked for real-time sensor fusion — meaning (fusion keeps up per scan vs 1:1 sim vs hardware live) to be confirmed; GS duplicate-return classification in the track corridor, per-ring statistics, background subtraction with pass_0002, tests (no pytest in Isaac python, no numpy in system python).

- 2026-12-11 — Frozen cart and repository structure plan (user request: "freeze the current cart; keep cart_refinement.py and cart_model.yaml for later edits; structure management for the implementation plans").
  - scene.py now references assets/cart/rail_cart.usd (portal.yaml cart.asset) under /World/Cart/test by default; `--rebuild-cart` regenerates from cart_model.yaml + cart_refinement.py, overwrites the asset and references it the same way. The asset stores input hashes (customLayerData portal_sim:cart_sources); a normal build prints a drift warning when they differ (tested by appending a comment to cart_model.yaml, then restored). Scene layer records portal_sim:cart mode and cart asset hash. audit_scene.py creates reports/ if missing.
  - Evidence: `--rebuild-cart` regenerated 28 textures byte-identical to the previous ones; frozen build left the asset hash unchanged; frozen vs previous comparison mean depth IoU 0.8877 → 0.8878, MAE 37.12 → 37.15, SSIM 0.4153 → 0.4154 (render noise); audit passed (61 meshes, 28 texture bindings); build checks clean. preview/ and preview/comparison/ refreshed from the frozen build.
  - New docs/PROJECT_STRUCTURE.md: layer/import rules (only sim/ and tools/ import Isaac; fusion and gateway never read truth), target layout (sim/, synth/, portal_core/, fusion/, evaluation/, gateway/, viewer/, tools/, experiments/, tests/), stage order M0 → M1 → V0/V1 → M2 → V2 → M3 → M4 → V3 → M5/V4, version-control policy. Routing added to AGENTS.md and PROJECT_SPEC; pointer in SENSOR_FUSION §6. Plan only: scripts/ is unchanged until the first M1 commit; config/temperatures.yaml is still missing.
  - Next: commit the staged work on branch cart-refinement when the user asks; first implementation step is M1 (repo move, capture.yaml, LiDAR-only capture, run I/O).

- 2026-12-11 — Cleanup and viewer (user request). scripts/open_scene.py now hides scene.camera_hidden_paths in the session layer only: Isaac Sim's interactive viewport ignores primvars:hideForCamera (all 14 proxy Gprims carry it in portal_scene.usd), offline RTX renders honour it. Toy test (wip/explore/hide_for_camera_test.py lidar invisible): visibility=invisible gives 0 OS0 LiDAR returns (hideForCamera: 16328), so the scene file keeps hideForCamera; user decided not to change it. Deleted at user request: assets/portal_scene_legacy.usd (display + test carts, render_pass variant), portal_scene_phase1.usd, portal_scene_iteration1.usd, preview/phase1/, preview/iteration1/, preview/iteration2/, their reports logs, scripts/reconstruct_cart.py (wrapper of scene.main), stray ucode.elf. preview/baseline/ is kept (scene.py reads scene_metadata.json) but its legacy comparison can no longer be regenerated; reports/cart_reconstruction.md updated accordingly. Then also removed scripts/summarize_scene.py (summarised the non-regenerable legacy baseline into reports/) and scripts/benchmark_scene.py (carried a dead --legacy-pass option; never re-run after the bake/lighting changes) — no scene benchmark currently exists; config/rendering.yaml kept for its workload targets. reports/ is now git-ignored (local evidence only); doc links into reports/ resolve only on this machine.

- 2026-12-11 — Step 3 (comparison masks) and scene lighting rebalance (user request). Changed scripts/validate_cart.py, config/cart_validation.yaml, config/portal.yaml, config/cart_model.yaml, docs/SENSOR_FUSION.md; regenerated cart textures, assets/cart/rail_cart.usd, assets/portal_scene.usd/.json, preview/final_scene/, preview/comparison/ (old comparison files removed first).
  - Reference debris: cart-only GS holds rusty rail remnants (all 104 splats below z 0 are orange, down to z −0.12, |y| 0.37–0.45, |x| up to 0.396). validate_cart.py now hides, by session-layer opacity override (source file untouched), splats below the flange bottom − 1 cm (72) and splats below bolster.web_z[0] − 1 cm outside the wheel solids + 2 cm (74): 146 of 12473. Rule uses the configured envelope only, not distance to the mesh.
  - Foreground masks: mask_source: depth (finite distance_to_image_plane; both GS particle field and mesh write depth, probed on top/frame). The old difference mask failed once the dome brightened: the comparison background equals the dome colour and matched the pale top plate (top IoU 0.78 → 0.69 under the new lights).
  - Lighting: GS radiance is view-independent soft indoor light. With dome 300 / sun 1200 the per-view GS/mesh linear-luminance ratio (wip/explore/light_calib.py) spread was log-std 0.30 (paint) / 0.48 (wheel), rear views 2× darker. Tried 600/300 (0.14 / 0.25) and 750/0 (0.11 / 0.26); kept 600/300 for some directional shading. Re-calibrated albedo by the median ratio: paint 0.86 → 0.78, cover 0.80 → 0.72, wheel R 0.20 → 0.167. After: paint ratio median 0.95, spread 0.107; wheel 1.01, spread 0.257.
  - Evidence (same depth masks applied to both render sets, wip/explore/remetric.py): mean MAE 40.04 → 37.12, mean SSIM 0.397 → 0.415, improved in 11 of 17 views (rear 51.2 → 39.4, rear_right 49.4 → 38.7); worse in left, right, top, wheel_low, bearing, frame (the old sun favoured them). Depth-mask IoU mean 0.888, worst top 0.832, best bearing 0.928 (geometry only, not comparable with earlier numbers). Build checks clean; audit passed (61 meshes, 28 texture bindings).
  - Limits/unverified: steel, nut, fastener, green and button albedos were not re-calibrated for the new lights. The lighting change affects all presentation and RGB/thermal-view renders; LiDAR is unaffected. config/portal.yaml line 74 states hidden prims are absent from semantic segmentation, which conflicts with the earlier session note that segmentation still labels rail/portal — not re-checked here. Wheel web baked texture has a hard-edged dark patch (bearing view), not yet fixed.
  - Next: fix the wheel-web hard edge in the bake; re-calibrate small-part albedos if close-ups matter; re-check semantic segmentation of camera-hidden prims.

- 2026-12-11 — Step 2 of the appearance follow-up: wheel colour and axle-end nut (user request). Changed config/cart_model.yaml, scripts/cart_refinement.py; regenerated cart textures, assets/cart/rail_cart.usd, assets/portal_scene.usd/.json, preview/final_scene/, preview/comparison/.
  - Measured first (wip/explore/wheel_color_stats.py on comparison renders, wip/explore/nut_splats.py, boss_grid.py, nut_pixels.py). Wheel: the mesh was not too dark; it rendered brighter and pinker than the GS in sun-facing views (median sRGB 120,30,31 vs 92,15,11). Axle end: splats beyond the bearing cap stay within r ≤ 0.017 (washer + hex nut size matches) and the cap layer reaches r ≈ 0.030 → nut, washer and cap geometry left unchanged; in the bearing view the mesh nut is darker than the GS (152 vs 179), so its colour was also left unchanged.
  - Changes: wheel albedo [0.24,0.025,0.024] → [0.20,0.006,0.005] (roughness 0.50 kept; 0.30 tried, no net gain). Bake gained reconstruction.appearance.bake.luminance_ratio_categories: [wheel] (one luminance ratio per texel; the per-channel ratio is unstable when the reference G/B ≈ 0). Luminance mode for the body was tried and rejected: it removed the GS warm tint and raised top/rgb_top MAE.
  - Evidence (17 views, vs the step-1 bake): mean MAE 38.59 → 38.66, mean SSIM 0.403 → 0.408, mean IoU 0.754 → 0.759; wheel-dominated views improved (bearing MAE 38.8 → 36.7, wheel_low 42.8 → 41.1); rendered wheel G/B 30 → 17–19 (GS 5–16). Albedo 0.14 matched sun-facing views exactly but made shadow-side wheels too dark (mean MAE 39.30). Build checks clean; audit passed (61 meshes, 28 texture bindings).
  - Limit found: the GS is view-independent soft-lit radiance, while the mesh is lit by the scene sun (portal.yaml sun 1200 vs dome 300). Shadow-side views still render wheels darker than the GS (median R 65 vs 112). No single albedo fixes both sides; balancing scene lighting (sun/dome ratio) is the remaining lever and would affect all presentation/sensor renders and the paint calibration.
  - Next: step 3 (mask GS floor debris out of the reference mask), then decide whether to rebalance scene sun/dome lighting.

- 2026-12-11 — 3DGS colour baked into cart textures (user request: step 1 of the appearance follow-up). Changed scripts/cart_refinement.py, config/cart_model.yaml; regenerated assets/cart/textures/ (28 PNG, ≤512×1024), assets/cart/appearance.json, assets/cart/rail_cart.usd, assets/portal_scene.usd/.json, preview/final_scene/, preview/comparison/.
  - Method: per-mesh box-projection UV atlas (faces grouped by dominant outward normal, connected charts, shelf-packed, 2 mm texel, face-varying st). Each texel samples the cart-only splats as opacity-weighted anisotropic Gaussians (scale + orientation, +3 mm blur, splats > 3 mm behind the outward surface ignored). Texture = photo-calibrated base albedo × (GS DC colour / category median), clipped to [0.35, 1.6], blended by coverage confidence; texels within 6 mm of modelled details (screws, nuts, button, axle) keep the base colour. Categories paint, cover, wheel, green; wheel tread subset now uses its wheel's baked material. All parameters under reconstruction.appearance.bake.
  - frame_fasteners moved to the GS dark clusters on the +Y outer face: x ±0.066 (was ±0.075), z 0.085/0.234 (was 0.083/0.225); the old top row produced grey halos in the bake.
  - Evidence (validate_cart.py, same 17 cameras, before → after): mean union MAE 39.33 → 38.59 (lower in 16 of 17 views; trackside 33.6 → 33.9), mean SSIM 0.393 → 0.403 (higher in 16 of 17; bearing unchanged), mean IoU 0.7606 → 0.7541. The IoU drop is concentrated in presentation_overview (0.765 → 0.667, ~6000 px): textured grey panel regions fall under the empty-render difference threshold; geometry otherwise unchanged. Build checks clean; audit passed with 61 meshes and 28 texture bindings.
  - Limits: DC radiance includes lab lighting/occlusion, so baked shading is partly double-counted (clipped). Coverage is 0.3–0.8 per part; unobserved faces (inner webs, wheel backs) stay at base colour. Wheels look blotchier than the glossy GS wheels. RGB sensor streams not captured.
  - Next: step 2 (wheel gloss/brightness, smaller axle-end nut) and step 3 (mask GS floor debris out of the reference mask so IoU reflects the cart only).

- 2026-12-11 — Photo-guided cart refinement and camera-hidden proxies (user request, one lab photo). Changed config/cart_model.yaml, config/portal.yaml, config/lab_room.yaml, scripts/cart_refinement.py, scripts/scene.py, docs/PROJECT_SPEC.md; regenerated assets/lab/projectroom_gs_cleaned.usdc, assets/portal_scene.usd/.json, assets/cart/rail_cart.usd, preview/final_scene/, preview/comparison/.
  - Cart: wheels fully dark-red incl. tread (GS wheel-top DC colour is red; grey-steel tread hypothesis dropped); crease-aware wheel normals remove the false dome look; axle-end washer + hex nut, axle collars; side-frame window narrowed to x ±0.05, z 0.10–0.18 from a 1 cm splat occupancy map; electronics board flush to 0.442; roof wing nuts at (±0.070, ±0.340), 13 mm tall, red e-stop at (-0.005, 0.119) from splat clusters; black knob at (0.004, -0.238) is photo-only, low confidence. Uniform PBR per category (aluminium, cover, red paint, steel, zinc, PCB); GS-derived textures disabled via appearance.textured_categories.
  - Evidence (validate_cart.py, same cameras): mean IoU 0.7606 vs 0.7518 before; union MAE lower in 14 of 17 views. Grey aluminium at 0.66 dropped the mask (body ≈ comparison background) — a metric artefact, avoided by the brighter finish matching the GS. Audit passed: 61 cart meshes, 0 texture bindings, 7 frames. Mesh bbox 0.769 × 0.941 × 0.276 m (nuts now protrude to |y| 0.4705, within splat extent 0.484).
  - Rendering: /World/Rails, /World/Portal/frame, /World/Portal/sensors Gprims (14) carry primvars:hideForCamera. Isaac Sim 6.2 toy test (wip/explore/hide_for_camera_test.py): hidden wall absent from RGB, OS0 RTX LiDAR still returned 16328 points from it. GS cleanup now removes only retired sensors (boxes trimmed inside pillar faces); rails and portal are shown by the GS. Semantic segmentation still labels hidden rail/portal prims.
  - Unverified: LiDAR duplicate returns from restored GS rails/portal (GS–LiDAR interaction still inconclusive); GS rail tops differ by ±0.7 cm from the mesh rail plane; bolster web opening seen as a dark triangle in GS, cables and handle not modelled; new sensors have no visible model in camera views.

- 2026-12-11 — V5 moved the V4 project brief into docs/PROJECT_SPEC.md and introduced one shared workflow in AGENTS.md with a Claude Code compatibility import. Updated references in both technical documents. Documentation only. M0 / V0 still pending.

- 2026-12-11 — Revision 4 supersedes the split acquisition plan. Updated CLAUDE.md, docs/SENSOR_FUSION.md and docs/FUSION_STATE.md for a 3DGS lab, one high-fidelity mesh cart and Single Pass. Viewer and Fusion Lab remain in scope. Next implementation checkpoint is M0 / V0.

- 2026-12-11 — Revision 3 added Web Viewer, Fusion Lab, eight workspaces, replay and live behavior, comparison rules and V0–V4 acceptance checks to CLAUDE.md and both docs. Documentation only. No UI, capture code or simulator run delivered.

- 2026-12-11 — Documentation aligned to the seven-instrument layout. No simulator execution or repository changes verified. Next checkpoint depends on the requested scope.

For each subsequent session record date, user scope, decisions, changed paths, commands, evidence, limitations and next action. Refresh current status and preserve unresolved issues until reproduced or closed with evidence.


## Scene implementation evidence ? 2026-12-11

Implemented and rendered the Single Pass stage, preserving the newly reorganized AGENTS/PROJECT_SPEC document routing and unrelated working-tree changes. No commit or publication was made.

- Production: one `/World/Cart/test` mesh subtree, no `display` cart, no render-pass variants, registered cleaned GS lab, mesh rig, seven unchanged mounting frames and an independent presentation camera. Build assertions compare frame IDs/positions/orientations to the legacy metadata.
- Reconstruction: open triangular side frames, shaped wheels with tread subsets, separate axles/bearings, reference-visible fasteners, planar GS-derived color maps and PBR. Width 0.914 m, frame 0.587 m, top 0.266 m. Overall 0.7691 m conflicts with requested 0.737 m; wheel/axle geometry was not distorted. Rail web/foot dimensions and incomplete tread geometry remain visual estimates.
- Evidence: 17 reference/baseline views, multiple rendered refinement iterations and final integrated PNGs inspected directly. The initial corrected baseline mean IoU was 0.7368, not the historical unrepeatable 0.88. Final numerical results are regenerated in reports/cart_metrics.md. The 0.95 target and photorealistic equivalence are not achieved.
- Scene workload: live and dataset benchmark manifests retain one traversal, float64 timestamps, speed 0.5 m/s, seed 42, no defects, stage hash, frame times, GPU memory samples and missing-channel declarations. See reports/scene_performance.md. These do not measure the full seven-instrument pipeline. LiDAR background probe results/logs are separate.
- Runtime: local E:/App/isaacsim, RTX 5080. ISAAC_SIM_DIR was absent in the shell. Restricted execution prevented renderer-cache writes and returned empty images; running with installation/user cache access produced valid images. Installed stage, replicator, material and experimental RTX APIs were inspected before use.
- Modified implementation/configuration and exact commands are listed in reports/cart_reconstruction.md. Generated assets include assets/cart/rail_cart.usd, textures, appearance.json, assets/lab/projectroom_gs_cleaned.usdc plus source-hash sidecar, and rebuilt portal_scene.usd/.json. Original source and cart-only assets remain intact.

Remaining: GS baked shadows/sparse residual fragments, cleaner-than-scan materials, unmeasured small mechanical dimensions, incompatible overall-length measurement, true occlusion-aware multi-view albedo/normal recovery, and full sensor capture/thermal/acoustic pipelines. Do not interpret a missing/failed LiDAR diagnostic as invisibility of GS. M0 scene composition and multi-view evidence exist; M1?M4 seven-stream acquisition/fusion and V0?V4 Viewer work are still pending. Next scene checkpoint: reconcile physical wheel/axle/overall-length measurements and obtain calibrated source photographs for appearance recovery; next sensing checkpoint: use the background diagnostic evidence to resolve near-field coverage before building acquisition.

Commands: see reports/cart_reconstruction.md. Reports and PNGs are local artifacts; static previews are not live streams. Sensor timestamps are benchmark/probe-specific, never a fabricated seven-stream pass.


LiDAR investigation outcome: reports/lidar_background.md documents three approaches. Writer-only update returned scans but did not prove GS streaming. Combined update produced stale timestamps/imagery. Orchestrator stepping rendered the GS but yielded zero GMO callbacks. The diagnostic now rejects empty/stale results. GS LiDAR interaction remains unverified, not invisible by assumption. MotionBVH warnings also remain for future moving scans. The final scene audit verifies explicit mesh-only cart Gprims, valid index topology, resolved texture assets, seven frame IDs and the original GS SHA256.

Compatibility follow-up: wheel profile parents were corrected to retain axle-center attachment transforms, and the final audit/benchmark asserts those origins. Legacy flange paths are attachment anchors with a portal_sim:geometry relationship to a profile face subset; no duplicate wheel geometry is introduced. Final reports are generated from the refreshed exact-stage manifests, not the intermediate runs.


Final exact-stage verification: scene SHA256 `e6194ebea3936bb529dbf9cbe9d53ae27d09e29cca37260a9e8fcbbfb7b174b9` matches the comparison, both benchmark manifests and scene_audit.json. Audit passed: 46 mesh Gprims, valid topology, resolved standalone/cart textures and seven sensor frames. Original GS SHA256 remains `224d1b42b6823ac68282914e66fbf6957a7c94d6c06be08d370e9ed88746b8fb`. Final mean IoU 0.7518 versus baseline 0.7368; union foreground MAE 41.95 versus 53.11 /255; final SSIM 0.3711. Live camera workload 5.54 FPS / RTF 0.183 / sampled board VRAM 7108 MiB; dataset 1.48 FPS / RTF 0.049 / 8318 MiB. Both recorded one monotonic 99-frame traversal, 0.033333?3.300000 s relative timestamps, no black camera frames. These are scene-only measurements, not achieved seven-stream acquisition rates. Reports contain all per-view scores and workload caveats. The LiDAR diagnostic failed its empty/stale-data validation and remains inconclusive.

## 2026-12-18 晚 — 机器狗派出在 Isaac 实测：5 个失败点，3 修 2 未修

**用户范围**：提交并跑一次 Isaac、开前端看 live。用户批准 `POST /api/sim` 由 agent 代为调用。

**先提交**（`cd599a4`，本地 `main`，未推送）：任务期间九路仪器录制 + 雷达把机器狗当带位姿刚体。
`_step_mission` 改用 `cap.timed_update(self.app.update)`（此前裸 `app.update()`，**整个任务期间九路仪器全停**，
五个相机也在内）；`_LiveCapture.mission_mode` 绕过 plan window；`MissionPhase` 每 update 从机器狗关节体采
`(t,x,y,z,yaw)`，打在采集时钟（timeline 减 `cap.origin_ns`）上；`body_pose_at` 按**每条射线自己的时刻**插值
（航向先 unwrap），第一条样本前返回坞站位姿；`_mission_raycast()` 把狗的 13 个视觉网格重建为带位姿刚体。
测试：新增 `test_mission_pose_track.py`（9）、`test_lidar_returns.py` +3；共享 helper 移入 `tests/fixtures/raycast_helpers.py`
（架构测试禁止测试模块互相 import，第一版违反）。

**Isaac 实测**（RTX 5080，后端 `--live --background pass_0004`，`PORTAL_SIM_ENV=robot`，5 个仿真器进程）：

采集本身正常，三趟各 7.75 s 仿真、两雷达各 67 圈：`pass_20261218_180139`、`180613`、`181459`。
干净进程日志确认 `3DGS returns re-cast against 343536 static + 12892 cart triangles (41 static prims, 13 of them the robot)`
——狗的 13 个网格进了雷达几何（**停在坞站**的静态情形）。

派狗连撞 5 个失败点，每个要重启仿真器（约 2 分钟）才发现下一个：

| # | 错误 | 性质 | 处理 |
|---|---|---|---|
| 1 | `'Config' object has no attribute 'root'`（`session.py` `ctx_for_robot`） | 名字 | 改 `config.resources.repo` |
| 2 | 同上第二处（`mission_phase.py:118`） | 名字 | 同上 |
| 3 | `'LiveSession' object has no attribute 'paths'`（`mission_phase.py:128`） | 名字 | 改 `s.cap.paths.robot` |
| 4 | `physics tensor entity is not valid`（从 idle 直接派狗） | 设计 | **未修** |
| 5 | `physics dt cannot be set while running/playing`（`mission_phase.py:132`） | 设计 | **未修** |

1–3 来自 `0021104`（12-17 从界面派出机器狗），写下后**从未被执行过**，653 项测试全绿。
新增 `tests/unit/sim/liveview/`（9 项）用 AST 钉死：`test_robot_context_names.py` 扫描 `sim/ tools/ backend/`
里所有 `<x>.config.<名字>` 对照真实 Config；`test_mission_session_names.py` 把 `mission_phase` 向 session 要的
名字对照 `LiveSession` 实际提供的。**只能抓名字不存在，抓不了类型错误。**

**#5 是方案 D 的设计冲突**：PhysicsScene 留在场上会让渲染延迟探针失败（故选方案 D 推迟建物理），
但派狗发生在采集之后、时间轴 paused 时（`session.py:616` `_write_pass` 只 pause 不 stop），
PhysX 把 paused 也算 playing，`SimulationManager.set_physics_dt` 被拒。两个约束直接打架。

**连带缺陷**：`MissionPhase.close()` 不拆 PhysicsScene，且 `start()` 抛异常时根本不会调 `close()`。
实测后果——进程 `181054` 里一次派狗在**建完物理之后**才失败，之后该进程每趟采集都废
（`pass_20261218_181145`：`probe lags [0.25, 0.25] not on the update grid`，`scans kept {left: 0, right: 0}`）。
5 个进程对照：180036 / 180536 / 180901 / 181413 派狗均死在建物理之前，探针故障 **0** 次；
181054 建了物理，探针故障 **4** 次。因果确立。

**仍无任何实测证据**：任务期间九路仪器是否真在录；雷达回波是否落在**走动中**的机器狗身上
（参考：狗**停在坞站**时 12-18 早些时候测得 2 849 条回波 / 134 圈）。

**改动路径**：`sim/liveview/session.py`（`robot_context` 抽为模块级工厂）、`sim/liveview/mission_phase.py`、
`tests/unit/sim/liveview/`（新）、`docs/HANDOFF_MISSION_DISPATCH.md`（新）、`docs/FUSION_STATE.md`。

**下一步**：方案 D 的方向需用户定。候选（均未验证）：派狗时 `timeline.stop()` 再 `play()`（风险：时间轴归零会破坏
pass 时间基准，且可能违背"走路时所有传感器都在工作"）；或改为只靠 USD 的 `PhysxSceneAPI.timeStepsPerSecond`
不调 `set_physics_dt`（须先测策略时钟是否仍对齐，12-17 记录说不对齐则机器狗不走）。
无论哪条，都要同时修 `close()` 的清理与 `start()` 的失败回滚。

## 2026-12-18（续）演示链路打通：过车 → 告警 → 自动派狗 → 巡检 → 回坞

用户确认的方向与决定全部记在 [DEMO_PLAN.md](DEMO_PLAN.md)（该文件是本轮的进度表，链路稳定后并入本页并删除）。
提交 `96722a3`。全套测试 **711 项通过、7 跳过**（改动前 677）。

### 方案 D 的冲突：解决了，根因和交接文档写的不一样

交接文档说问题是"时间轴 paused 时 `set_physics_dt` 被拒"。实测发现那只是表象，**真因在更下面**：

* `SimulationManager.set_physics_dt` 确实被拒（PhysX 把 paused 也算 playing），改用
  `setup_simulation(dt=...)`——它按**物理场景对象**设 dt，时间轴在跑也能设。
* **但创建物理张量视图的根本不是 `timeline.play()`**，是 `initialize_physics()`，
  而时间轴只在 `_warmup_needed` 为真时才调它。本会话在**过车开始时**播放过时间轴，
  那时还没有 PhysicsScene，预热被白白消耗——**所以不管跑过多少趟采集，派狗时视图都不存在**。
  这推翻了"先跑一趟采集就能派狗"的判断（我为此加的 `timeline_has_played` 检查必要但不充分）。
* 修法是两个方法 docstring 自己写明的手动初始化：
  `setup_simulation(dt=...)` → `invalidate_physics()`（重新武装预热）→ `initialize_physics()`（建视图）。
  `wip/explore/run_mission.py` 一直能走，是因为它**在第一次 play() 之前就建好了物理**。

**实测**：`steps_per_update` **8.0**（10064 步 / 1252 次更新），配置 8 substeps = 480 Hz 完全达成。
时间轴全程连续，不需要 `timeline.stop()`。

### 未修项 ②（拆除与回滚）：已修，并有对照证据

`close()` 现在拆 PhysicsScene 与房间碰撞体，`start()` 失败时回滚已建的东西。
实测：一趟里**派狗失败 10 次**，每次都建了物理又拆掉，而 `pass_20261218_185557` 全程正常录制
（7 路流齐全、每侧 32 圈、探针 0 故障）。对照 12-18 的 `live_20261218_181054`：
**一次**失败派狗就让之后每趟采集都废。

### 新发现的失败点（6–9）

| # | 现象 | 根因 | 修法 |
|---|---|---|---|
| 6 | `physics tensor entity is not valid`（跑过采集后仍然） | 预热被消耗，见上 | 手动 `initialize_physics` |
| 7 | `xformOp:transform already exists`，第一次之后每次重试都死 | 云台相机留在场上，`add_camera` 第二次授权 | 复用已有 transform op（3 项测试，去掉修复会红） |
| 8 | 任务期间的扫描被**静默丢弃**（每侧只留 33 圈，全是小车段） | `on_scan` 与 `_write_scans` 都直接问 `plan.in_window`，不知道 `mission_mode` | 抽出可覆盖的 `keeps_scan`，**判定盖戳在扫描上**（两个调用点问的时机不同，`_write_scans` 问时 `mission_mode` 已清回 False） |
| 9 | 任务期间拖动视角，机器狗**永久冻住**（`physics_steps` 停、`updates` 继续涨） | `_apply` 末尾对非 RUNNING 状态走 `_render_still`，它 `timeline.pause()`；MISSION 不是 RUNNING | `MISSION` 归入"时间在推进"的状态；`_render_still` 自己在有任务时直接返回 |

### 实测数字

| 项 | 数字 |
|---|---|
| 实时告警 | `bearing_overheat @ axle_1_left`，confidence 1.0，证据 `[lidar_left, thermal_left]` |
| 物理步率 | 8.0 步/更新（480 Hz），10064 步 / 1252 更新 |
| 到位误差 | wp_1 约 4 cm、回坞 9 cm；坞站**偏航差 18.5°**（已知步态限制） |
| 九路连续录制 | 每侧 **1270–1271 圈**（修复前 33 圈），7 路流进**同一个 pass、一份 manifest** |
| 云台热像读数 | **70.78 °C**，>50 °C 像素 3535 个；wp_2 处 33.73 °C / 0 个 |
| 相机视频（NVENC，1224×1024） | 五路各 **1327–1396 帧**覆盖全程（原 49/59 帧），共 **39 MB**（按 PNG 全程需约 87 GB） |
| 云台视频 | `robot/video/ptz_rgb.mp4` 解出 313 帧（旧的 15 Hz 设置；现已改 30 fps） |
| 编码实测（2448×2048） | PNG 10.17 MB/帧；libx264 32.9 ms / 37.8 kB；h264_nvenc 11.8 ms / 13.4 kB；1224×1024 时 3.6 ms / 5.3 kB |
| 收尾耗时 | 整块写出 **>5 分钟**（1270 圈/侧，会话无响应）→ 改增量落盘后与仿真同步；中途停掉仍保住 3540 个文件 |

**肉眼确认**（不只看元数据）：`robot/wp_1/wp_1_thermal.png` 整个转向架是环境温度的深灰，
**只有第 1 轴左侧轴承一个明亮白斑**，位置与注入完全对应；4K RGB 构图是干净的转向架侧视。

### 我自己代码里查出并修掉的缺陷（跑 Isaac 之前靠通读 diff）

1. 接线点选错：最初把"过车结束后判断派狗"写在仿真进程里；查证后发现 fusion 跑在 backend、
   alert 逐圈产生（不是过车结束才有），整段回退重做。这同时解决了连续录制的冲突。
2. 失败回滚会掐断还在录的 pass（`_start_mission` 异常分支无条件清 `capturing`）。
3. 连续模式漏了渲染延迟探针的 cart 偏移。
4. 一个旧断言把"配置里没有缺陷"当成热像默认值（`test_thermal.py`），改成断言注入值落在配置故障区间内。

### 一次我自己的误判，记下来免得重犯

两次把"看起来不对"当成缺陷去查，都查错了方向：

* 第 2 轮以为"实时检不出热点"是实时通路的缺陷——实际是 backend 进程跑的是改代码之前的旧代码，重启即好。
* 一度以为"录视频把无损热像帧挤掉了"（成功的两趟 `frames_kept` 只有 59/60、`missing 142`）——
  实际是 `outside_window: 1266`：相机在整个演示期间交付 1325 帧，只有 59 帧落在小车那 7.75 秒窗口内；
  `frames_expected: 201` 是按过车窗口算的。**这是正确行为，背压一帧没丢。**
* 还有一次把 `0.00 MB` 读成"热像视频没录上"，其实文件里一直有内容（262 KB）。
  教训：**查之前先把原始字节数打出来。**

### 仍未解决

1. **实时热点检测偶发漏检**（优先）：同配置、同注入，`pass_20261218_212710` 热像 PNG16 里实测
   **70.86 °C**、帧也到了 fusion（`frames_received 194 / frames_decoded 38 / 0 errors`），
   但 fusion 的 `range_c` 上限只有 **41.24 °C**、hotspots 0，机器狗**没被派出**；
   `scans_accounted` 仅 19（离线回放同类数据 77）。热像素没被投影到小车体素上。
   下一步查 `fusion/thermal/mapping.py` 的 `map_scan`：时间对齐还是投影。
   **M4 在实时下从未验证过**（此前证据全部来自回放）。
2. 云台**热像** MP4 未录上（次要，不影响数据：辐射温度在巡检点无损 PNG16 里）。
3. 坞站偏航差 18.5°（已知步态限制，位置准到 9 cm）。
4. 第 9 项「雷达回波打在**走动中**的机器狗身上」仍只有几何进场的证据
   （`49999 triangles over 13 prims`），**命中条数未统计**。

## 2026-12-19 — 静态预览里机器狗不可见：根因是预览推进了仿真时间

接手另一个 Agent 的修复收尾（它已定位根因并改好代码，额度用尽停在验证前）。**此前关于 MDL /
Fabric 材质的排查全部作废**，与本问题无关。

### 根因

场景在 dock 处保留 Spot 的刚体，但地板碰撞体与 PhysX 初始化推迟到 dispatch 阶段。
`rep.orchestrator.step()` 的 `delta_time` 默认是 `None`，按时间轴速率推进；没有 `PhysicsScene`
**并不等于**关掉 PhysX，于是静态预览的 warmup 一推进时间，Spot 就从没有地板的空中落下，
1 秒内掉到 **z = −5.16 m**，画面里自然看不见。

### 改动（9 个文件，本地 `main`，未提交）

* `sim/scene_builder/preview.py`：两处 `rep.orchestrator.step(..., delta_time=0.0)` 冻结时间轴
  （官方文档：`delta_time == 0.0` → timeline will not advance）；并把机器狗世界坐标传给
  `presentation_camera.set_pose(robot_xyz=...)`。
* `sim/scene_builder/robot/physics_stage.py`：新增 `DockedRobotHold`——用一张**可移除的匿名
  session 子层**同时关掉 `RigidBodyAPI.rigidBodyEnabled` 与 `Joint.jointEnabled`，
  几何、材质、碰撞 schema 原样保留（传感器照常看得见）。`release()` 移除整层，
  因此**不会把资产里原本就禁用的关节误开**。
* `sim/liveview/session.py` / `mission_phase.py`：开 stage 后 `hold()`；
  任务在**地板碰撞体建好之后、PhysX 解析之前** `release()`；拆除后重新 `hold()`。
* `sim/acquisition/session.py`：开 stage 后 `hold()` 并**全程保持**——采集 pass 根本不建机器狗物理，
  这里没有 `release()` 是刻意的，不是漏写（已核对 `sim/acquisition/session.py` 无任何 physics 构建）。
* `config/ui/presentation.yaml`：`overview` 改为瞄小车与坞站中点、8 mm 广角（原 12 mm 下坞站偏光轴
  90.3°，机器狗怎么都进不了画面）；`robot_follow` 的 +Y 偏移改 −Y（原来 y = 5.162 落到房间外，
  房间只到 4.84，画面是贴墙的一片白）。`config/ui/viewer.yaml` 的 `oblique` 跟随 overview 朝向。
* `README.md` / `docs/PROJECT_STRUCTURE.md`：Blender 工程不再跟踪的说明（与 LFS 实际内容对齐）。

### 验证（仿真，用户批准后实跑）

* `sim/scene.py` 重建 + 预览：10 个相机全部 `sim_time [0, 0]`（时间确实冻住了），
  `anomalies` 均为空，envelope / housing / LiDAR 最小距离三项检查均 none。
* **逐张看图**（语义分割**帮不上忙**：机器狗没有语义标签，`presentation_robot_follow` 的
  `UNLABELLED 1.0` 既可能是"狗占满画面"也可能是"一片空墙"，必须肉眼确认）：
  `presentation_overview` 里 Spot 四足**站在地板上**、高度正常；`presentation_robot_follow`
  正确框住 Spot 且在房间内；`trackside` / `cart_follow` / `rgb_left` 等其余视角无回归。
* 单元测试（Isaac 自带 Python）：`tests/unit` **661 项通过**（skipped 9），
  `tests/architecture` **35 项通过**。新增 `tests/unit/sim/scene_builder/test_docked_robot.py`
  2 项通过：hold/release **幂等**、还原后根层与既有 session 层**逐字节不变**、
  原本禁用的关节不被误开、保留 `RigidBodyAPI` 与可见性。

### 过程中查出的一件事

交接里给的现成预览图（`preview/final_scene/*.png`，00:36–00:37）**早于** session-layer hold 与
preview.py 最后一次改动（01:15）约 38 分钟，**不能作为当前代码的证据**，因此重新渲染后才下结论。
教训：拿到"已验证"的图先比 mtime。

### 未做 / 下一步

* `wip/explore/` 里上一轮 MDL/Fabric 排查的探针（`headless_*_probe.py`、`gui_capture_probe.py` 等）
  **保留未删**：`wip/` 已在 `.gitignore` 内，不进版本库，按约定中间产物就放在那里。
* 本次只验证了**静态预览**与单元测试。`release()` 在真实 mission 里的时序（地板建好后、PhysX 解析前）
  **尚未在 Isaac 实跑任务里复验**——下一步跑一次完整 mission，确认机器狗照常起身行走、不受 hold 影响。

### 2026-12-19（续）hold 对 articulation 用错开关：16 条 PhysX 报错，已修并实跑验证

上一条的修复在**实时 mission 实跑**中暴露出一个缺陷，纯 USD 单元测试全绿却没抓到。

#### 症状

停仿真时 live_20261219_013113 日志里 16 条：

```
[Error] [omni.physx.plugin] Setting rigidBodyEnabled to false is not supported
if the rigid body is part of an articulation. Body: /World/Robot/body/body
（以及 fl_/fr_/hl_/hr_ 的 hip/uleg/lleg/foot，共 16 个 link）
```

#### 根因

Spot 是一条 articulation（关节体）。`DockedRobotHold.hold()` 首版逐个 link 写
`rigidBodyEnabled=False`，而 PhysX 不允许单独禁用 articulation 内的某个 link——要禁只能禁整条。
于是 teardown 之后那次 `hold()` **完全没有生效**：本意「任务结束后重新按住机器狗，免得下一次
静态渲染它又掉下去」是空的，连跑第二趟仍可能穿地。

对**本项目当时那趟任务没有影响**（行走、拍照、480 Hz 步率都正常）：出问题的只有 teardown 那一次，
且发生在 PhysicsScene 已删之后。开 stage 后那两次 hold 是**安全的**——那时 PhysX 还没把机器狗
解析成 articulation，按 link 关是允许的，静态预览能修好正是靠它。

#### 修复

关闭整条 articulation。关键发现：**核心 `UsdPhysics.ArticulationRootAPI` 没有任何 enable 属性**
（`GetSchemaAttributeNames()` 返回 `[]`，实测），真正的开关在 PhysX 扩展 schema：
`PhysxSchema.PhysxArticulationAPI` 的 `physxArticulation:articulationEnabled`。
`PhysxSchema` 按本模块既有惯例在函数内 import（与 `configure_physics_scene` 一致），不进模块顶层。
无 articulation root 的资产仍走逐 body 开关并保留该分支（静态预览即此情形）。

另一处实测：Spot 的 `/World/Robot/body` **本身就带 `PhysxArticulationAPI`**
（`apiSchemas = [PhysicsArticulationRootAPI, PhysxArticulationAPI, IsaacRobotAPI]`，
`articulationEnabled` 未 authored，默认 True）。所以 `release()` 之后 `HasAPI` 仍为真是**正确**的，
要检查的是**值**回到 True 且会话层没留下 authored opinion——我第一版验证脚本的判据写错成查 HasAPI，
在真实资产上误报 FAIL，改判据后 PASS。

#### 验证

* **真实资产**（`assets/portal_scene.usd`，非合成舞台）：articulation 置 False、
  **17 个刚体一个都没被改动**、16/16 关节禁用；release 后刚体全部还原、`articulationEnabled` 回到
  True、authored opinion 残留 0、关节禁用数回到 0。
* **实时 mission 实跑**（headless，无浏览器）：`rigidBodyEnabled` 报错 **16 → 0**；
  派狗 → wp_1 / wp_2 `outcomes` 均 `captured` → `[live] presentation view -> overview (robot home)`
  自行回坞 → `state: completed`，`failure` 全程为空，`steps_per_update` 8.053，z ≈ 0.21 m。
* 单元测试 `tests/unit/sim` **137 项通过**；`test_docked_robot.py` 增补两项：
  articulation 必须整条关且 link 不被碰、无 articulation 的资产仍按 body 关。

#### 教训

**纯 USD（`Usd.Stage.CreateInMemory()`）的单元测试证明不了 PhysX 接受某个写法。** 首版那 2 个测试
只验证「属性写进去了」，而 PhysX 根本不在场。涉及 PhysX 语义的改动必须补一条真实资产或实跑检查。

#### 顺带确认（均为既有问题，非本次引入）

* **mission 期间演示相机画面不动**：设计如此。实时帧只在过车循环里产出
  （[session.py:769](../sim/liveview/session.py#L769)），mission 跑在另一个循环；且
  `_render_still()` 在 mission 期间直接 return，因为静态渲染要 pause 时间轴，而
  **pause 会停掉 PhysX、Spot 步态再也恢复不了**（2026-12-18 实测注释）。
  mission 期间要看机器狗请用「巡检机器狗」页。若要演示相机跟拍，需给 mission 循环加出帧
  （不可 pause 时间轴）——属新功能，未做。
* `ptz_thermal` MP4 仍被拒（`instance image must be (H, W), got ()`），即既有未解决项 2。
* 本轮两次 live 都**没配 `--background`**：本地 `runs/` 为空，没有 `pass_0004`。热像派狗通路不受影响，
  但 LiDAR 不去背景，小车分割会比平时差。
