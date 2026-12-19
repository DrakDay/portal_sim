# 项目状态与交接 | Rail Cart Inspection Portal

2026-12-18 · 当前状态一页。只写“现在是什么、证据在哪、下一步做什么”。逐次会话的详细记录（命令、数字、评审轮次）按日期追加在 [FUSION_LOG.md](FUSION_LOG.md)；本页过期内容直接改写，不保留历史。需求见 [PROJECT_SPEC.md](PROJECT_SPEC.md)，设计与验收见 [SENSOR_FUSION.md](SENSOR_FUSION.md)，目录与边界见 [PROJECT_STRUCTURE.md](PROJECT_STRUCTURE.md)。

证据类型标注：**合成** = 单元测试或合成数据；**回放** = 对录制 runs/ 的离线或网关回放；**仿真** = Isaac Sim 运行；**真机** = 尚无。

> ## 当前状态：演示链路已打通，一个阻塞项（2026-12-18）
>
> **过车 → 告警 → 自动派狗 → 两点巡检拍照 → 回坞 → 全程录进一个 pass，已在 Isaac 实测跑通**
> （`pass_20261218_192540` 起多趟，提交 `96722a3`）。派狗路径的 5 个失败点全部修复，实测中又查出
> 并修掉 4 个（见 FUSION_LOG）。物理步率实测 **8.0 步/更新**（480 Hz），九路仪器每侧 **1270 圈**
> 覆盖全程，机器狗云台热像独立确认了同一个热轴承（**70.78 °C**，有图为证）。
>
> **阻塞：实时热点检测偶发漏检。** 同配置、同注入缺陷，`pass_20261218_212710` 热像 PNG16 里实测
> **70.86 °C**、帧也送到了 fusion（194 收 / 38 解码 / 0 错误），但 fusion 的 `range_c` 上限只有
> **41.24 °C**、`hotspots` 为 0，机器狗**没被派出**；`scans_accounted` 仅 19（离线回放同类数据 77）。
> 热像素没被投影到小车体素上。**M4 在实时下从未被验证过**——此前 M4 的证据全部来自回放。
> 下一步查 `fusion/thermal/mapping.py` 的 `map_scan`（时间对齐还是投影）。
>
> 其余未决：云台**热像** MP4 未录上（不影响数据）；坞站偏航差 18.5°（已知步态限制，位置准到 9 cm）；
> 「雷达回波打在**走动中**的机器狗身上」仍只有几何进场的证据，命中条数未统计。
>
> 本轮的决定、实测数字与进度表见 **[DEMO_PLAN.md](DEMO_PLAN.md)**；相机数据的两条流规则与
> 真机（Orin 采集 / Thor 推理）链路见 **[PROJECT_SPEC.md](PROJECT_SPEC.md)**。

## 阶段状态

| 阶段 | 状态 | 证据与说明 |
|---|---|---|
| M0 场景审计 | 完成 2026-12-11 | 冻结小车 `assets/subjects/rail_cart/rail_cart.usd`。未决：GS 与 mesh 的 LiDAR 重复回波，相机隐藏代理的语义标签 |
| M1 双 LiDAR | 完成 2026-12-11，**2026-12-18 改为目标分割** | 在线融合（实时含义＝方案 A：每圈在一个扫描周期内出结果）。LiDAR 不用 3DGS 回波，改用房间 mesh 重投射。**判小车由"空轨背景扣除"改为地面分割 + 聚类 + 逐簇判别**（`fusion/lidar/segmentation.py`）：只判"是不是小车"，其余作为 `tracks` 输出，加新物体不需改配置。实测走廊里站一只机器狗时，旧管线把车长测成 3.291 m，新管线 0.755 m（干净跑 0.755 m）。每圈 13.8 → 25.7 ms（预算 100 ms）。仰角低于 −26° 的 11/64 线无回波，原因未明 |
| V1 实时查看器 | 完成，已在 `main` | 浏览器控制 Isaac 过车，实测 RTF、帧率、重连不丢扫描（仿真） |
| M2 三台 RGB | 完成 2026-12-14 | Basler a2A2448-23gcBAS ×3；RGB→LiDAR 体素着色，覆盖约 85–86 %（回放 pass_0004/0007，仿真 live） |
| 渲染状态时间 | 完成 2026-12-14 | RTX 样本按实际显示的场景时间打标；writer 路径实测 2 次更新（33.3 ms），每次运行实测；LiDAR 相对真值偏移从 34 ms 降到 0 ms（仿真 + 回放） |
| M3 热像 | 完成，温度为占位值 | FLIR A70 ×2 合成热像；热点规则 `apparent_rise_c` 12 °C、`min_voxels` 12。batch2（22 遍）评估：热轴承 10/10、热车轮 10/10、虚警 0（回放，2026-12-14）。**batch2 数据已丢失**，见“阻塞” |
| M4 九路融合 | **部分**：热像决策最小闭环 2026-12-15 | `fusion/decision.py` 热点→Alert JSON；网关转发；`evaluation/alert_accuracy.py` 计算 P/R/F1。pass_0010 回放：`bearing_overheat @ axle_1_left`，证据 lidar_left、thermal_left、thermal_right，TP 1 / FP 0 / FN 0（仅 1 遍，统计意义有限）。声学、几何部件分割、多模态冲突处理未开始 |
| V2a 回放 | **部分** 2026-12-15 | 新查看器支持拖动时间轴跳转（`seek`，从过车起点重算到目标时刻）与多线程预取；界面内切换实时 / 任一录制（`/api/runs`、`/api/source`）；界面内配置并启动 / 停止实时仿真（`/api/sim`）；单帧步进未做 |
| V2 Fusion Lab（A/B） | 未开始 | |
| V3 多模态分析工作区 | 未开始 | 查看器现有两页：融合视图（含告警）与传感器 |
| M5 / V4 鲁棒性与实验 | 未开始 | 1-DoF 运动模型的合成鲁棒性特性已量化，见“已知限制” |
| R 巡检机器狗（Spot） | **部分** 2026-12-17：R0–R3、R5 完成 | 告警后走到巡检点拍 4K RGB + 512 线热像再回 dock。**步态已在本项目场景实跑验证**（仿真）：480 Hz 下走完整条任务、两个巡检点全部拍到、未跌倒、自行回到 dock；wp_1 位置误差 0.177 m、wp_2 0.121 m，偏航误差均 20.2°（见“已知限制”）。R0 配置契约、R1 任务状态机、R2 碰撞 mesh、R3 PhysX 接线、R5 任务驱动与速度控制器 + 告警触发 + `runs/<pass>/robot/mission.json` 写入器已完成。`robot.enabled` 默认 **false**，九路仪器与既有录制不受影响。R6 带 dock 重录空轨基准、R7 查看器图层未开始；任务尚未接入 live epoch（现在由 `wip/explore/run_mission.py` 驱动）。**2026-12-18 统一 mesh 上已实跑复验**（仿真）：292 267 面碰撞体下走完整条任务、未跌倒、RTF 0.20（优于 R5 基线 0.159）。**同日新增寻路**（`portal_core/robot/navigation.py`，纯；地图由 `sim/scene_builder/robot/occupancy.py` 从同一份房间资产建）：按机身半宽 + 步态误差 0.60 m 膨胀后 A*，路径拐点作为 `TRANSIT` 阶段插入任务。用户在实测平面图上重选三点后实跑：17 阶段、6 个拐点，**位置误差 wp_1 0.021 m、wp_2 0.056 m，偏航 13.0° / 14.0°**（此前 0.159 / 0.291 m、26.8° 超差）。路线从轨道尽头绕行，不穿门架。**同日 R4 完成**：两点各出一张 4K RGB + 一张 16 位 640×512 辐射热像；云台 pan 补偿步态偏航误差；wp_2 按用户要求后退 0.3 m、zoom 解为 1.24，一帧内含**两个车轮**。热像目前全平 20.0 °C（未注入缺陷） |

## 参考录制（共享 `E:/work/portal_sim/runs`，只读）

| pass | 内容 | 用途 |
|---|---|---|
| pass_0004 | 空轨，双 LiDAR | 背景扣除基准 |
| pass_0005 / 0006 | 双 LiDAR，原始 RTX 时间戳（晚 33 ms） | 历史对比 |
| pass_0007 | 双 LiDAR + 3 RGB，原始时间戳 | 历史对比 |
| pass_0008 | 双 LiDAR，渲染状态时间 | M1 参考 |
| pass_0009 | 双 LiDAR + 3 RGB，渲染状态时间 | M2 参考 |
| pass_0010 | 双 LiDAR + 3 RGB + 2 热像，`hot_bearing` 第 1 轴左侧 +40 °C | M3/M4 参考（沿 +X） |
| pass_0019 | 同 pass_0010 配置（live 录制），**沿 −X** | 新方向参考 |
| pass_0031 | 同 pass_0019（live 录制，沿 −X），目录重组后的代码录制 | 重组后的仿真冒烟（2026-12-17） |

pass_0019 之前的录制（含 live 的 pass_0011–0018）小车都是**沿 +X** 行进（−0.8 → 0.8）。2026-12-16 起默认改为沿 −X（0.8 → −0.8），新录制与旧录制方向相反；融合按带符号速度处理，旧录制照常回放。空轨 pass_0004 没有小车，作为背景两种方向都可用。

## 阻塞与待用户决定

1. **batch2 丢失（2026-12-15）**：清理 37 个过期 worktree 时，某个 worktree 被忽略的 `wip/m3eval/batch2`（22 遍 Isaac 录制与 `m3_t6_t7_report.md`）被一并删除，不可恢复。批量由基础种子与配置完全决定，可用 `tools/thermal_batch.py` 原样重录（需 Isaac，约 30 分钟，需用户批准）。重录前 M4 的 P/R/F1 只有 pass_0010 一遍。
2. **D2 温度表**仍为占位值。确认后须按 `tests/unit/fusion/thermal/test_hotspots.py`（`ApparentRise`）中的关系重算 `fusion.thermal.hotspot.apparent_rise_c`，并复核 `fusion.decision.score.full_excess_c`。
3. RGB 镜头型号与畸变、声学相机型号与阵列几何、通过包络运动容差仍未定。
4. 时间线 60 Hz 与 RGB 23 Hz 不成整数倍（69 Hz 可整除，但会改变 LiDAR 步长），需用户决定。
5. **颜色 / 热像评估的参考资产分两代（2026-12-17 重新冻结小车之后）**：`evaluation/colour_accuracy.py` 与 `thermal_accuracy.py` 会核对导出的小车参考与录制的 `cart_asset_sha16` 是否同源。小车重新冻结后该哈希由 `761ebe05c40cb282` 变为 `74dee68fb50b6e86`，**2026-12-17 之前的所有录制（含 pass_0031）**要做颜色 / 热像评估时，参考必须从旧资产导出（`git show 826a883:assets/cart/rail_cart.usd`——当时的路径，2026-12-18 资产重构前）。两代资产的几何逐行相同、28 个贴图逐字节相同，拦住的只是哈希校验；校验未放宽。此后的新录制用当前资产导出的参考即可。

6. ~~统一 mesh 尚未在 Isaac 里实跑验证~~ **已验证（2026-12-18，用户批准）**：场景构建、机器狗任务、
   空轨 LiDAR 录制三项均在 Isaac Sim 6.2 / RTX 5080 跑通，见“已知限制”与 FUSION_LOG。
   实跑中查出并修掉一个**资产自带灯光**的缺陷（见下）。
7. **P2 之前的录制不再能分类（2026-12-18，用户决定删除 `legacy_scene_paths`）**：共享 `runs/pass_0004`、
   `pass_0005` 的 manifest 没有 `resolved_config.scene.paths`，对它们做 `evaluation/m1_lidar.py` 等评估会抛
   KeyError。`pass_0008` 起的录制自带 scene.paths，不受影响。空轨背景扣除**不读** hit classes，所以
   pass_0004 作为背景照常可用。

## 已知限制（如实对外说明）

- **房间 mesh 没有天花板（2026-12-18 实测，用户故意为之）**：OS0 式 4096 条射线中，仰角 +16° 以上的大量射线
  无回波——左侧 LiDAR 命中 82.8 %、右侧 74.7 %，而旧 LiDAR 代理因带六面兜底外壳是 100 %。漏失在方位角上均匀，
  ≤ +13° 的射线一条不漏。墙、地面、立柱、轨道结构的回波完整。房顶不是观测对象，用户确认接受；
  但对外报点云覆盖率时要说明这一条，不要把它当成传感器或融合的缺陷。
- **统一 mesh 地面与 `portal.ground_z` 差 6.9 mm**（资产 −0.3101，配置 −0.317；用户 2026-12-18 接受不补偿）：
  机器人记录的位姿因此带约 7 mm 的系统偏差，`spawn_height_m` 的有效值是 0.493 而不是 0.500。
- **资产自带两盏灯，已在场景构建时关闭（2026-12-18 实测修复）**：`room_unified.usdc` 里带着一盏
  SphereLight（房间坐标 (4.07, 2.55, 5.59)、强度 318，高处点光源 → 硬投影）和一盏贴着近黑
  `color_0C0C0C.exr` 的 DomeLight（#0C0C0C，把背光面压暗）。两盏都不属于本项目 2026-12-11 标定的
  dome 600 / sun 300。`scene.shadow_excluded_paths` **管不到**这种情况——那条机制是把房间从本项目灯光的
  shadowLink 里排除，而这两盏是房间子树**自己的**灯。现由 `room_unified.deactivate_asset_lights()`
  置 `active=False`（不删除：资产是输入，由 stage 声明覆盖）。
  `tests/unit/sim/scene_builder/test_room_unified.py` 直接读资产钉死「恰好这两盏」，重新导出时会失败。
- ~~两个巡检点相距仅 0.20 m~~ **已解决（2026-12-18）**：用户在实测平面图上重新点选，两点相距
  **2.774 m**，分别为侧视与正视。配合新增寻路，实跑位置误差降到 wp_1 **0.021 m** / wp_2 **0.056 m**。
- **空轨背景基准仍是旧房间几何录的（2026-12-18）**：`pass_0004` 在统一 mesh 迁移之前录制。
  目标分割之后背景扣除只是加速器、不再决定什么是小车，所以影响比以前小，但扣不干净的静态点仍会
  多出一些簇。R6「带 dock 重录空轨基准」仍待做。
- **充电桩没有实体模型（2026-12-18）**：`robot.dock` 只是一个坐标 + 朝向，地上什么都没有，
  机器狗在其上方 0.5 m 生成后落地。建模后它既是碰撞体也是 LiDAR 静态反射面，须一并进空轨基准
  （否则会被当成一个新目标），且要进 `replace_static_roots`。用户 2026-12-18 表示「到时候再说」。

- ~~静态预览里看不见机器狗~~ **已修（2026-12-19，仿真已验证）**：根因不是材质（此前 MDL / Fabric
  方向的排查全部作废），而是预览**推进了仿真时间**：`rep.orchestrator.step()` 的 `delta_time` 默认按
  时间轴速率走，而没有 `PhysicsScene` 并不等于关掉 PhysX，Spot 在还没有地板的空中 1 秒内掉到
  **z = −5.16 m**。改为 `delta_time=0.0` 冻结时间；另加 `DockedRobotHold`（可移除的 session 子层，
  同时禁用刚体与关节，任务在地板碰撞体建好后、PhysX 解析前 `release()`）。
  `overview` 与 `robot_follow` 机位同时修正（原 `robot_follow` 的 +Y 偏移把相机放到了房间外）。
  证据：10 个相机 `sim_time [0, 0]`、逐张看图确认 Spot 站在地板上、`tests/unit` 661 项 +
  `tests/architecture` 35 项通过。**注意：机器狗没有语义标签，分割结果无法判断它在不在画面里，必须看图。**
  **已在实时 mission 中复验（2026-12-19，仿真）**：派狗、两个巡检点各自拍到
  （`outcomes` 均为 `captured`）、自行回坞（`robot home`）、`steps_per_update` 8.05、
  全程 z ≈ 0.21 m、`failure` 为空。

- ~~`hold()` 对 articulation 用错了开关~~ **已修（2026-12-19，实时 PhysX 下已验证）**：
  首版 `DockedRobotHold.hold()` 逐个关节体（link）写 `rigidBodyEnabled=False`，PhysX 明确拒绝
  ——`Setting rigidBodyEnabled to false is not supported if the rigid body is part of an
  articulation`，Spot 的 16 个 link 全部报错（live_20261219_013113），导致 teardown 之后那次
  hold **实际没生效**（连跑第二趟时机器狗仍可能穿地）。改为关闭整条 articulation：
  PhysX 扩展属性 `physxArticulation:articulationEnabled`（**核心 `UsdPhysics.ArticulationRootAPI`
  没有任何 enable 属性，`GetSchemaAttributeNames()` 为空**，必须走 `PhysxSchema`）。无 articulation
  root 的资产仍走逐 body 开关（静态预览就是这个情形）。证据：真实 Spot 资产上 17 个刚体
  **一个都没被改**、16 个关节全禁用、release 后值回到 True 且无残留 authored opinion；
  实时 mission 日志 `rigidBodyEnabled` 报错 **16 → 0**。
  **教训：纯 USD 单元测试验不出 PhysX 是否接受某个写法**，首版 2 个测试全绿却漏了这个缺陷。

- **热像评估有循环成分**：合成热像与检测阈值都来自同一组占位温度与发射率，“10/10、0 虚警”只说明管线内部一致，不代表对真实热像有效。
- **运动模型只有沿轨 1 个自由度**（`evaluation/motion_robustness.py`，合成，2026-12-15，46 圈 × 3500 点）：匀速速度 RMSE 0.005 m/s；速度正弦波动 ±0.08 m/s 时 RMSE 0.043 m/s（中值窗口滞后）；横向晃动 ±20 mm 使融合宽度多出 +0.040 m、体素翻倍（Y 方向未估计）；偏航 ±1° 时速度 RMSE 0.016 m/s。真车若有明显横摆，须先扩展运动模型。
- **回放速度受 PNG 解码限制**：3 路 5 MP RGB 每帧解码加编码约 120 ms；6 线程预取后，pass_0010 整遍回放约 21 s（0.36× 实时，此前单线程约 0.1×）。跳转需从起点重算，跳到 3 s 约 6 s；快进期间融合每圈耗时会超过 100 ms 预算（非实时场景，仅显示）。
- 所有性能数字均在开发台式机（RTX 5080）上测得，不是 Jetson Orin/Thor 指标。
- **RTX 渲染默认使用 DLSS Performance 模式**（2026-12-15 发现，未改）：Isaac 的 `apps/isaacsim.exp.base.kit` 设置了 `rtx.post.dlss.execMode = 0`，项目没有覆盖。每个方向大约只按 50% 分辨率渲染再放大，演示画面（1280×720）和 3 台 5 MP RGB 仪器都受影响。所有 RGB 录制都是在这个设置下得到的。可以按 render product 单独设置（`OmniRtxSettingsRtAPI_1` 的 `omni:rtx:post:dlss:execMode`、`OmniRtxPostDebugSettingsAPI_1` 的 `omni:rtx:post:aa:op`），已用对比实验验证（2026-12-15，仿真，单个 render product、静止场景，结果在 `wip/data/render_quality/20261215_180639/`）：
  - 按 render product 设置 `dlss:execMode` **能生效**，与全局设置得到的清晰度一致。`aa:op` 设成 none 或 taa 与默认没有区别。
  - 演示相机 720p（清晰度指标 / 每次更新耗时）：默认 682 / 19 ms，Quality 906 / 24 ms，rtxaa 1214 / 31 ms。
  - rgb_top live：152 / 19 ms，Quality 179 / 22 ms，rtxaa 195 / 30 ms。rgb_top dataset：78 / 39 ms，Quality 94 / 54 ms。
  - RGB 仪器看起来提升不大，道砟等细节受限于 3DGS 模型本身。
  - 实验后段 GPU 显存耗尽：rgb_top_dataset 的 rtxaa 和全局 Quality 两组，以及 rgb_left_dataset 全部，**数据无效**。

仪器渲染设置要改的话需要用户决定。
- **机器狗拍照时的偏航误差贴着容差上限**（2026-12-17 实测）：两个巡检点的实际偏航误差都是 **20.2°**，而 `arrive_yaw_tolerance_deg` 是 20°——即机器人是在"刚好可接受"的位姿上拍照，不是舒适地落在容差内。原因是 RL 步态在原地转向时会过冲，精调阶段只能把误差压到容差边缘。每张图都记录了实际位姿，所以图像可解释；但若要更准的拍摄朝向，需要收紧容差并接受更长的精调时间，或给控制器加偏航死区。
- **机器狗仿真比实时慢约 6 倍**（2026-12-17 实测 RTF 0.159，RTX 5080）：480 Hz 物理 + 每步 `app.update()`。完整任务 14.2 s 仿真用了 89 s 墙钟。这是开发机数字，不是目标平台指标。
- `confidence`（分数）不是概率：为簇温度超出阈值的幅度除以 `decision.score.full_excess_c`，截断到 0–1。
- **小车资产不是逐字节可复现的**（2026-12-17 实测）：输入完全相同的两次 `--rebuild-cart`，几何、材质与 28 个贴图逐字节一致，但 `rail_cart.usd` 的二进制编码不同（`c8a74bb524561d29` 与 `74dee68fb50b6e86`）。所以 `cart_asset_sha16` 标识的是**某个文件**，标识**内容**的是资产内的漂移签名 `portal_sim:cart_sources`。比对两次构建是否产出同一辆车，要导出文本或比对贴图，不能只比文件哈希。

## 实施计划（2026-12-18 整理 · 这是唯一的待办清单，按依赖顺序）

此前待办散在「阶段状态」「阻塞」「已知限制」「待办」四处，没有优先级也没有依赖关系。这里汇成一张表。
**依赖**列写的是「做它之前必须先有什么」，不是建议顺序——没有依赖的项可以随时插队。

| # | 事项 | 为什么现在做 | 依赖 | 规模 |
|---|---|---|---|---|
| ~~1~~ | ~~**R4 PTZ 载荷**~~ **完成 2026-12-18** | 两个巡检点各出一张 4K RGB + 一张 16 位 640×512 辐射热像（仿真）。热像走现有 `synth/thermal.py`，与门架 A70 同一套物理。云台 pan 补偿步态偏航误差（实测 12.4–26.8°，不固定），上限取到达容差 20° | — | — |
| **2** | **建充电桩模型** | `robot.dock` 现在只是一个坐标，地上什么都没有。建出来后它既是碰撞体又是 LiDAR 静态反射面 | 无 | 小–中 |
| **3** | **R6 重录空轨基准（带 dock、用新房间几何）** | 现有 `pass_0004` 是**旧房间几何**录的，且没有 dock。目标分割之后背景扣除只是加速器，影响比以前小，但扣不干净会多出噪声簇 | **2**（dock 必须先存在，否则录完还要再录） | 小（约 30 min Isaac） |
| **4** | **重录 batch2（22 遍热像评估）** | 2026-12-15 清理 worktree 时误删，不可恢复。在此之前 M4 的 P/R/F1 只有 pass_0010 一遍，统计意义有限 | 无（`tools/thermal_batch.py` 可原样重录） | 小（约 30 min Isaac，需批准） |
| **5** | **机器狗任务接入 live epoch** | 现在只能由 `wip/explore/run_mission.py` 驱动。`sim/live.py` 里没有机器狗这个 acquisition epoch，界面也没有 `mission` 控制命令 | **1**（先能出图，epoch 才有东西可录） | 中 |
| **6** | **R7 查看器机器狗图层** | 查看器看不到机器狗的位置、路径或它拍的图 | **1**、**5** | 中 |
| **7** | **融合 `tracks` 在查看器里显示** | 目标分割已经输出每个非小车目标的 id / 包围盒 / 速度（2026-12-18），但没有任何界面读它。机器狗走进视野时应该能看见它被正确区分 | 无（数据已经有了） | 小 |
| **8** | **声学合成与波束形成** | M4 四个模态里唯一没开始的。两台被动声学相机已在配置里，但不产生数据 | 无 | 大 |
| **9** | **几何部件分割、多模态冲突处理** | M4 剩余部分 | **8** | 大 |
| **10** | **V2a 回放单帧步进** | 已有拖动跳转与多线程预取，缺单帧步进 | 无 | 小 |
| **11** | **V2 Fusion Lab（A/B 实验工作区）** | 未开始 | 无 | 大 |
| **12** | **V3 多模态分析工作区** | 未开始；查看器现在只有两页 | **8** | 大 |
| **13** | **M5 / V4 鲁棒性与实验** | 1-DoF 运动模型的合成鲁棒性已量化，真车若有明显横摆须先扩运动模型 | 无 | 大 |

**用户待决（不做决定就无法推进的）**：见下节「阻塞与待用户决定」——D2 温度表仍是占位值（影响 M3/M4 的
物理真实性）、RGB 镜头畸变与声学相机型号未定（影响 **8**）、时间线 60 Hz 与 RGB 23 Hz 不成整数倍。

### 其余已记录的待办（规模较小，未进上表）
- **按各 RGB 相机自身帧率渲染**（用户 2026-12-14 延后）：只在该相机到点的仿真步上渲染，而不是每个 60 Hz 步都渲染。三路 RGB 的 render product 每次 update 约占 30–40 ms（`app.update()` 无 RGB 65 ms，三路约 100–110 ms）。需要改渲染调度（per-render-product tick / multi-tick）；采用前须确认帧时刻、帧数与像素不变。
- **RGB 帧率与时间线帧率不成整数倍**（2026-12-14 记录，见“阻塞”第 4 条）：23 Hz 相机在 60 Hz 时间线上，每 1/23 s 槽取第一次渲染，帧时刻被量化到 1/60 s；一遍的最后一个不完整槽可能没有渲染（计为 `frames_not_renderable`）。

## 技术债（已知、可定位、暂不影响正确性）

| 项目 | 现状与影响 | 怎样解决 |
|---|---|---|
| **只在 Isaac 内运行的代码：已加冒烟测试，但仍无行为测试** | 2026-12-17 新增 `tests/architecture/test_module_imports.py`：把 `isaacsim`/`omni`/`carb`/`pxr`/`warp` 换成桩，在子进程里导入全部 23 个只能在 Isaac 内运行的模块；检查 10 个入口 `--help` 不启动 Isaac 就能应答；并把“局部变量遮蔽同名模块”的静态检查纳入测试（即当天那个 `audit_scene` 缺陷的类型）。23 条故意违规逐条被检出。**仍然没有的**：这些模块的行为测试——桩只能证明“我们自己的导入没断”，不能证明 Isaac API 用得对；`tools/validate_cart.py` 因为在导入时就启动 Isaac，被排除在冒烟测试之外。 | 把 `audit_scene` 的检查规则、`validate_cart` 的几何判定这类纯逻辑抽成函数做单测；`validate_cart.py` 顶层代码收进 `main()` 后即可纳入冒烟测试。真正的 Isaac 行为仍只能靠用户批准的实跑验证。 |
| **`tools/validate_cart.py` 在导入时执行** | 文件顶层直接解析参数并启动 Isaac，所以不能被导入做测试，架构测试与冒烟测试都对它单独开了例外。 | 把顶层代码收进 `main()`，两处例外随之删除，该脚本也就纳入冒烟测试。 |
| **profiler 与 Replicator 的模块级可变状态** | `portal_core/profiling/recorder.py` 的当前 profiler、`sim/acquisition/render_latency.py` 与 `rgb.py`/`thermal.py` 的注册表都是模块级全局。 | 已核查：都是"每进程一个"的单例，Replicator 的写入器注册表也要求全局唯一，属于合理用法。保留，此处记录以免被当成疏漏。 |

## 常用命令（PowerShell，仓库根目录）

```powershell
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests                     # 非 Isaac 单元测试（597 项，7 跳过）
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests/unit/fusion -t .    # 只跑一个目录（子目录需要 -t .）
& "$env:ISAAC_SIM_DIR\python.bat" -m backend --replay pass_0010 --background pass_0004  # 回放 + 查看器 http://127.0.0.1:8780/
& "$env:ISAAC_SIM_DIR\python.bat" tools\run_fusion.py --replay pass_0010 --rate 0 --background pass_0004 --output-root wip/data/m4
& "$env:ISAAC_SIM_DIR\python.bat" evaluation\alert_accuracy.py pass_0010 --output-root wip/data/m4
& "$env:ISAAC_SIM_DIR\python.bat" evaluation\motion_robustness.py --output-root wip/data/m4
& "$env:ISAAC_SIM_DIR\python.bat" -m backend --live --background pass_0004 --profile     # 带 profiler；从界面启动的仿真同 session
& "$env:ISAAC_SIM_DIR\python.bat" tools\profile_report.py <session> --pass <pass_id> [--compare <session> --compare-pass <pass_id>]

# 巡检点与充电桩：在实测平面图上点选（2026-12-18）。导出需要 Isaac（读房间 mesh），页面本身不需要。
& "$env:ISAAC_SIM_DIR\python.bat" tools\export_layout.py            # -> <output_root>/layout/layout.json
& "$env:ISAAC_SIM_DIR\python.bat" -m http.server 8800 --directory . # file:// 取不到 JSON，必须起服务
#   然后打开 http://127.0.0.1:8800/tools/waypoint_picker.html
#   点空白放点 · 拖点移动 · 拖箭头尖端定朝向 · 右键删除 · copy YAML 直接贴进 config/platforms/robot.yaml
```

运行 Isaac（`sim\scene.py`、`sim\capture.py`、`sim\live.py`、`tools\thermal_batch.py`）须用户事先批准。

## 最近一次交接（2026-12-18，本地 `main`，房间统一 mesh；未推送）

**房间几何从「两份生成的 mesh + 两棵实测子树」迁移到一份手工 mesh。** 用户 2026-12-18 决定全面清除旧 prim。

- **一份资产顶四个角色**：`assets/environments/projectroom/room_unified.usdc`（`/World/RoomUnified`；2026-12-18 用户换成 `collision/simple.usdc`，29 网格 / 1 092 面，此前是 `collision/detailed.usdc` 的 21 网格 / 293 453 面）
  同时是 LiDAR 反射面、机器狗碰撞体、门架净空几何。删除 `lidar_proxy.py`、`collision_mesh.py`、
  `track.py`、`portal/frame.py`；`scene.paths` 由 12 键减到 10。
- **迁移前逐项实测**（Isaac 外，pxr + numpy）：机器狗通道地面是**单一平面**（峰峰 0.0 mm，不必再压平）；
  巡检点净空 0.758 / 0.760 m（旧碰撞 mesh 0.655 / 0.662，新的更宽松）；
  **LiDAR 覆盖掉到 82.8 % / 74.7 %**（旧代理 100 %）——资产没有天花板，+16° 以上仰角的射线飞出去，
  用户故意删的，确认接受。地面与 `ground_z` 差 6.9 mm，用户接受不补偿。
- **`doNotCastShadows` 虚惊一场**：资产 20/21 网格带着这个 primvar，scene.yaml 有一条 2026-12-12 的警告说它
  会把网格从 RTX LiDAR 移除。实测无影响——本项目房间回波走 `gs_returns: replace` 的 warp 重求交，
  `collect()` 只看 USD visibility，21/21 全部收集到。那条警告针对的是另一条路径。
- **钢轨与门架靠新的 `suffixes` 机制保住**：合一后两者不再是独立子树，但钢轨裸钢 0.30、门架涂装 0.90，
  发射率不同，塌成一类会改变合成热像的物理。`hit_classes` 与 `temperatures.static_parts` 各加一个
  `suffixes` 字段按**路径分量**指名（`Cube_016/017` = 钢轨，`Cube_021/023/024/025/026` = 门架，
  用户在 Blender 里指认、与 `measured` 核对一致）。校验强制「带 suffixes 的规则排在兜底规则之前」。
- **`legacy_scene_paths` 已按用户要求删除**：P2 之前的录制（`pass_0004`、`pass_0005`）做评估会抛 KeyError，
  不再回退旧前缀表。选抛错而非静默归 other——静默会让 M1 报告看着正常但数字全错。
- **测试**：全套 **572 项通过、7 跳过**（R5 后 567）。不启动 Kit 的场景构建成功，净空表列出 5 个门架构件、
  无包络侵入；对建好的场景核对求交根收集 30 个 gprim、分类与热像发射率全部各归各位。
- **未验证（需用户批准跑 Isaac）**：LiDAR 实际回波、机器狗在统一 mesh 上走完整任务、**PhysX 对 293 453 面
  碰撞体的开销**（原碰撞 mesh 只有 9 105 面，每步凸查询代价必须实测）。

**下一步**：批准后跑一次 Isaac，对照 R5 基线（wp_1 0.177 m / wp_2 0.121 m、未跌倒、RTF 0.159）验证步态，
记录 LiDAR 每类回波数与 RTF。

## 上一次交接（2026-12-17，本地 `main`，R5；未推送）

**任务驱动与速度控制器：步态在本项目场景里跑通了。** 这是 R3 交接里点名"还没做"的那件事。

- **结果（仿真，RTX 5080）**：480 Hz 下走完整条任务——离开 dock、到 wp_1 拍照、到 wp_2 拍照、回到 dock。`finished=True`、**未跌倒**、策略无报错。位置误差 wp_1 **0.177 m** / wp_2 **0.121 m**（容差 0.35 m），偏航误差均 **20.2°**（容差 20°，贴着上限，见"已知限制"）。14.18 s 仿真 / 89.4 s 墙钟（RTF 0.159），851 次时间轴更新、6 808 个物理步。记录：`wip/data/robot/mission_final.json`。
- **480 Hz 的 4% 偏差无害，blocker 4b 关闭**：同一测试在厂商自带平地上，500 Hz 走 7.935 m、480 Hz 走 7.916 m（8 s、vx=1.0），差 0.2%。
- **新增** `portal_core/robot/command.py`（纯逻辑）：阶段 + 实测位姿 → 机体系速度 `[vx, vy, wz]`。比例控制而非轨迹——步态落点误差约 0.6 m，比"朝目标走、转到目标朝向、靠近减速"更精细的东西执行器交付不了。
- **新增** `sim/scene_builder/robot/mission_driver.py`：把纯状态机、纯控制器和 PhysX 接起来的唯一一层。

**三个实跑才暴露的缺陷（都已修，都有回归测试）**：

1. **策略必须从物理回调里推进**，不能在时间轴循环里手动 `runner.step()`——它的控制时钟按物理 tick 计数，手动推进会与 PhysX 失步。症状极具迷惑性：**连厂商自带平地、用训练速率 500 Hz 也只走 1.6 m 就冻住**。正是这个对照实验把问题从"我们的场景/速率有问题"钉到了"我的驱动方式错了"。
2. **到达判定必须用地面距离，不能用三维距离**。巡检点 z 是地面，而站立的四足机身在其上方约 0.55 m，于是 z 分量本身就超过 0.35 m 容差——**任何巡检点都永远到不了**。实测：三维距离下 600 次更新里 **0 次**满足到达，地面距离下 **290 次**满足。R1 的单测没发现，因为替身把机身摆在了巡检点的 z 上。
3. **机器人必须悬空生成再落地**，不能按机身贴地生成——否则腿插进地面以下，机器人永远站不起来（在 dock 上被命令 1 m/s 坐了 20 s 纹丝不动；改成地面以上 0.5 m 生成后，8 s 走了 5.2 m）。策略自己的 env config 就是 `init_state.pos.z = 0.5`。新增 `robot.dock.spawn_height_m`。
4. 另修一个控制器缺陷：**腿式步态有最小有效速度**，低于它策略只换重心不迈步。实测 600 次更新里有 304 次命令 0 < vx < 0.15 m/s，合计只走了 0.61 m，wp_1 因此在距目标 0.15 m 处超时。新增 `min_effective_mps`（0.25 m/s）。

- **测试**：全套 **567 项通过、7 跳过**（R3 后 529）。新增速度控制器 20 项、任务驱动 12 项、地面距离回归 3 项。
- **顺带**：`_row()` 处理位姿返回值——GPU 管线下 `get_world_poses()` 返回 warp 数组，不支持逐项索引；另外 PhysX 在 GPU 管线把位姿写进 Fabric 而**不回写 USD xform**，所以用 `ComputeLocalToWorldTransform` 读刚体会看到它永远停在生成位姿（这一条让我一度误判碰撞 mesh 有问题；用物理视图读，落体精确停在 z = −0.217 = `ground_z` + 半个立方体，碰撞 mesh 是好的）。

**下一步**：R4 PTZ 载荷（4K RGB + 640×512 热像 render product），把现在只有位姿记录的"拍照"变成真的出图。之后 R6、R7。

**R5 收尾（2026-12-17，同日补上）**：告警触发与 `mission.json` 写入器已完成，`portal_core/robot/trigger.py`。
- `should_dispatch(alert, trigger)`：`on_alert` 下，**带缺陷的告警**才派出机器狗（空缺陷的告警什么也没标记）；`manual` 只从界面派出，`off` 不派出。告警来自 `fusion/decision.py`，它本身只读融合自己的输出，所以派出与否不依赖标签或注入的缺陷参数。
- `runs/<pass_id>/robot/mission.json`：**观测产物**（每个位姿都是机器人自己的关节体位姿，真机对应里程计），所以与仪器数据并列，**不走 truth 写入器、不落在 `truth/` 下**。记录只**引用**告警身份（pass_id / cart_id / timestamp / 缺陷数），不复制告警内容——告警本身由决策阶段写，复制会产生两份可能互相矛盾的记录。
- 实跑验证（仿真，GUI 与 headless 结果一致）：带缺陷告警 → 派出、两点都拍到、记录落盘；无告警 → 留在 dock、记录写明 `"reason": "no alert"`。

**仍未做**：任务还**没接进 live epoch**——目前由 `wip/explore/run_mission.py` 驱动，`sim/live.py` 里还没有机器狗任务这一个 acquisition epoch，也没有从界面触发的 `mission` 控制命令。拍照仍只记录位姿、不出图（R4）。

## 上一次交接（2026-12-17，本地 `main`，R3；未推送）

**PhysX 接线：物理场景、房间静态碰撞体、机器人关节体。** 这是项目里唯一的物理——小车是运动学的，九路仪器只观测。

- **物理速率（需用户已决定）**：策略 env config 实测要求 `dt = 0.002`（**500 Hz**）、decimation 10（策略本身 50 Hz）。500 Hz **除不尽** 60 Hz 时间轴（需 8.333 子步）。用户 2026-12-17 选 **8 子步 = 480 Hz**：时间轴与九路仪器全不动，物理步长比训练时长 **4%**。该偏差由校验锁在 ±10% 内，并由 `tests/unit/portal_core/config/test_robot_physics_rate.py` 钉死（读取厂商 YAML，换策略资产即失败）。我 R0 填的 6 子步（360 Hz）是拍脑袋，已废。
- **新增** `sim/scene_builder/robot/physics_stage.py`：`/World/PhysicsScene`（480 Hz、重力 9.81、CCD、TGS）；房间碰撞 mesh 加静态碰撞 API（3 个 mesh、9 105 面、`approximation=none`、无刚体）；机器人在 dock 处引用资产，关节体 16 关节、13 碰撞体。
- **R2 遗留问题已查清：Spot 碰撞体是完整的，13/13。** 我之前报的 `colliders: 0` 是**检查方式错误**，连错三次才定位：
  - 用 `stage.Traverse()` 数 → 0（默认遍历不进 `purpose=guide`）；
  - 看到原型是 `SpecifierOver`，推断「引用 over 合成不出东西」→ **错**，prim stack 显示引用确实解析了，且 visuals 用同样方式引用、画面正常；
  - 真正原因：每个 `collisions` 作用域内部引用根级 `/Flattened_Prototype_N`，而原型是 `over` 规格，其 `mesh_0` **没有定义性意见**。后果是**按路径查得到、按子节点枚举查不到**——`GetChildren`、`GetAllChildren`、乃至 `Usd.PrimRange(root, Usd.PrimAllPrimsPredicate)` 全返回空，但 `/World/Robot/body/fl_foot/collisions/mesh_0` 是有效的 Sphere 且带 `CollisionAPI`。PhysX 按路径解析，所以官方例子能走。
  - 另外实测：reference / payload / sublayer **三种合成弧全都**枚举不到碰撞体，不是「引用方式选错了」。
  - 代码据此改成按路径查（`robot_collider_paths()` 从资产 layer 读），并把「枚举查不到」**反向钉死**成测试：哪天 USD 让枚举生效，该测试会失败并提示复查文档，而不是让警告悄悄过期。
- **测试**：全套 **529 项通过、7 跳过**（R2 后 518）。新增物理舞台 6 项、速率契约 5 项。
- **顺带修 `tests/fixtures/usd.py`**：新增 `load_physx_schema()`。`PhysxSchema` 不在 `omni.usd.libs` 里（单独扩展），且厂商 `plugInfo.json` 的 `LibraryPath` 写的是 Kit 布局下的 `../../libusd.dll`，在 extscache 里不存在——需要改写该路径后注册并**显式 `plugin.Load()`**（Kit 外不会惰性加载）。还有一条顺序约束已写进 docstring：**必须在进程内任何代码碰 `UsdPhysics` 之前调用**，否则 schema 注册表已由 UsdPhysics 初始化，再注册 PhysX schema 就无效。

**下一步**：R4 PTZ 载荷（4K RGB + 640×512 热像 render product，热像走现有 `synth/thermal.py`）。R5 任务 epoch 含策略 runner（`policy_decimation` 随它一起加回）、R6 带 dock 重录空轨基准、R7 查看器图层。

**R3 当时未做、已由 R5 补上**：步态在本项目场景的实跑验证。R3 交接时「物理能用」只表示接线正确；R5 实跑确认 480 Hz 下步态稳定、13 个碰撞体与 9 105 面房间碰撞体接触正常、整条任务可完成（见本页最近一次交接）。

## 上一次交接（2026-12-17，本地 `main`，R0–R2；未推送）

**巡检机器狗（Boston Dynamics Spot）：配置契约、任务状态机、物理碰撞 mesh。** 用户 2026-12-17 要求：告警后机器狗走到两个巡检点各拍一组 4K RGB + 512 线热像，再回充电桩；两个位置要可配置。用户明确必须跑物理（后期要换真传感器、要验证路径可行性与成像位姿），并选定碰撞 mesh「与 3DGS 同源不同参」、「四面墙也算障碍」。

- **R0 配置契约**：`config/platforms/robot.yaml` + `portal_core/config/schema/robot.py` + `validation.py` 跨文件规则。加巡检点只改 YAML。
- **R1 任务状态机**：`portal_core/robot/mission.py`。按**到达**推进（观测得到）、按**超时**放弃（有界），不是预先算好的轨迹——步态落点有误差，没有位姿时刻表可排。
- **R2 物理碰撞 mesh**：`sim/scene_builder/environment/collision_mesh.py`，与 `lidar_proxy.py` 同源（同一份清理后 3DGS）但参数为接触优化。场景里挂在 `/World/Collision`，对相机与 LiDAR 都隐藏。**（2026-12-18 已由统一 mesh 取代，该模块与路径都已删除。）**
- **测试**：全套 **518 项通过、7 跳过**（原 506）。新增 `tests/unit/sim/scene_builder/test_collision_mesh.py` 10 项；`config/platforms/robot.yaml` 的 11 条错误配置逐条被正确 key path 拦截。

**实测结论（设计依据，不要凭草图改回去）**：

- **巡检点 y 由实测可站空间解出，不是按草图估的**。轨道结构（轨道、枕木、道砟、旧传感器支架）在门架坐标下占 y ≈ −0.4 … +1.0、高到约 0.5 m。原先写的 y = 1.05 **狗站在轨道结构里**（最近几何仅 1.5 cm）。两个 x 都满足净空的最小值是 **y = 2.00**（净空 0.873 / 0.852 m，需要 0.773 m）。
- **净空判据改过一次**：先前用「半个机身对角线 + 步态误差」= 0.954 m 过严——它假设机身可以任意朝向，而每个巡检点都是朝 −Y 的。按朝 −Y、含 20° 偏航容差算，机身朝轨道方向的半宽是 0.423 m，判据为 **0.773 m**。
- **距离变远对成像影响很小**：y = 2.0 m 时到车侧斜距 1.59 m，2× 变焦 GSD 0.62 mm/px、画幅覆盖 1.52 m，装下整个轴还有余量（轴距 0.533 m）。
- **降面数靠裁剪，不是靠加粗体素**：体素加粗会让等值面向外溢出约半个体素，把狗要站的空隙吃掉（0.12 m 体素时净空掉到 0.73 m，低于 0.773 m，**可达的点会被误判成挡住**）。裁到任务路线 ±2.0 m、地面以上 1.2 m 后，面数 **103 916 → 9 009**，三个位置净空一点没变。
- **Spot 资产是二进制 crate（`PXR-USDC`）**：`tests/architecture/test_tracked_files.py` 原先按字节正则扫 `.usd`，在打包浮点里误报 38 处「盘符路径」（上下文可打印比例 0.37–0.47，全是二进制噪声）。已改为 crate 文件走 USD 接口核对资产引用（`test_binary_usd_asset_paths_are_relative`），并把 NVIDIA 策略 YAML 里真实存在的 `/tmp/isaaclab/...`（训练期 terrain 缓存与数据导出目录，推理不读）按**第三方按原样发布的记录**排除，同时加 `test_vendored_exclusion_stays_narrow` 钉死排除范围与允许的具体路径，防止例外悄悄扩大。

**下一步**：R3 PhysX 接入（子步率、`/World/Robot`、确认 Spot 资产的 collider 是否在运行时从 `configuration/spot_robot_schema.usd` 合入——离线检查是 `colliders: 0`）。R4 PTZ 载荷、R5 任务 epoch、R6 带 dock 重录空轨基准（存 `runs/` 之外）、R7 查看器图层。

## 上一次交接（2026-12-17，分支 `refactor/repo-restructure` 自 `main` `826a883`，已快进合并到本地 `main` 并在其上收尾；未推送）

**仓库重组与清理，以及用户点名的技术债（用户 2026-12-16 / 17 要求；目标是行为不变）。**

- **做了什么**：
  - 目录按领域重排：`sim/` 分成 `scene_builder/`（`authoring/`、`environment/`、`portal/`、`cart/`）、`acquisition/`（含 `lidar/`）、`liveview/`；`portal_core/` 分成 `config/`（含 `schema/`，每个 YAML 一个模块）、`runs/`、`sensors/`、`calibration/`、`live/`、`profiling/`；`fusion/` 分成 `lidar/`、`rgb/`、`thermal/`、`compute/`；`gateway/` 改名 `backend/`（`api/`、`sources/`），`viewer/` 改名 `frontend/`（`logic/`、`shell/`、`render/`、`pages/`）。三个仿真入口 `sim/scene.py`、`sim/capture.py`、`sim/live.py` 位置与参数不变。
  - 实质性重构：仿真启动参数契约移到 `portal_core/simulator_cli.py`（后端不再导入 `sim`；`--defect` 格式由三处合为一处）；`fusion` 的配准打分核移到 `fusion/compute/numpy_kernels.py`、体素键移到 `fusion/voxel_grid.py`，消除 motion ↔ compute 循环导入；`portal_core/config.py` 拆成加载、模型、转换、校验、资源根；`backend/__main__.py` 只留启动接线，浏览器配置组装在 `backend/client_config.py`；2 256 行的 `viewer/app.js` 按原有分区拆成 8 个脚本；删除死代码（26 个未用导入、未用函数与 CSS 规则、两个模块里已失效的路径导入回退分支）。
  - 测试按被测模块重排（用户 2026-12-17）：`tests/unit/` 镜像源码树，`tests/integration/`、`tests/regression/`、`tests/architecture/`、`tests/fixtures/`；混合多个模块的测试类拆到方法级。架构规则改为递归覆盖所有子包（层依赖、无循环导入、Isaac 仅在 `sim/` `tools/`、观测侧不触碰 truth、测试目录可被发现）。
  - 用例必要性核查（用户 2026-12-17）：逐用例行覆盖与语句相似度扫描，未发现复制粘贴式重复；去掉 7 个（3 个被递归架构规则取代的源码扫描、1 个源码文本比对改为行为测试、2 个只重复类型化 schema 约束的断言、1 个改写）。发现并修正：2 个扫描用的是不递归的 `glob('*.py')`，模块搬进子包后悄悄少扫了文件。
  - 文档：新增 `README.md`、`docs/DEVELOPER_GUIDE.md`（英文）；重写 `PROJECT_STRUCTURE.md`；`ENGINEERING_STANDARDS.md`、`SENSOR_FUSION.md`、`PROJECT_SPEC.md` 路径与过期表述更新。
- **改动路径**：新旧路径对照表见 FUSION_LOG 2026-12-17；现行布局见 [PROJECT_STRUCTURE.md §2](PROJECT_STRUCTURE.md#2-layout)。静态路径 `/viewer/` 保留为 `/frontend/` 的别名（浏览器书签）；`python -m gateway` 兼容入口在 2026-12-17 按用户要求删除，命令统一为 `python -m backend`。未改名：类 `Gateway`、配置键 `runtime.gateway`、`config/ui/viewer.yaml`、profiler 进程名 `gateway`、日志目录 `wip/data/gateway_logs`。`config/` 与 `assets/` 一个字节未改。
- **收尾的六项（用户 2026-12-17 逐条确认）**：
  1. **Isaac 侧冒烟测试**：新增 `tests/architecture/test_module_imports.py`，详见下文“技术债”表第一行。
  2. **配置注释里的旧路径**：8 个文件 15 处改为现行路径。用户同意由此产生的哈希断代：`capture`、`fusion`、`hit_classes`、`lab_room`、`scene`、`sensors`、`temperatures`、`viewer` 八段的 `config_sha16` 与既有录制不同，数值与结构一字未动。
  3. **跟踪 sidecar 的路径与换行**：`preview.py` 与 `signatures.room_proxy_source` 改用 `as_posix()`，三个 sidecar 写入端显式 `newline='\n'`；场景构建重新生成了 `portal_scene.json` 与房间代理（含 6 MB mesh）。测试里两处“复现 Windows 分隔符”的变通随之删除。
  4. **`make_server` 拆分**：`ViewerServer` 持有网关、前端目录、浏览器配置与 keepalive，`ViewerHandler` 从 `self.server` 取；一个路由一个方法，`GET_ROUTES` / `POST_ROUTES` 两张表。模块内最长函数 150 → 24 行，`make_server` 本身 3 行；应答顺序未变（未知 POST 路径先 404 再读 body）。
  5. **重复合并**：`portal_core/provenance.py`（`data_sha256` / `file_sha256(text=)` / `stream_sha256`）取代 5 处散落的哈希实现；`portal_core/colour.py` 的 sRGB 曲线取代小车烘焙与颜色评估里的两份。顺带消除一处隐患：小车资产哈希此前采集侧按 LF 归一、导出侧按原始字节各算一次，仅因资产里恰好没有 CRLF 字节对才一致，现在统一为原始字节。
  6. **删除 `gateway/` 兼容目录**：`python -m gateway` 不再存在，命令统一为 `python -m backend`；`/viewer/` 静态别名保留（浏览器书签）。
- **结果**：
  - **合成**：单元测试 **489 OK（7 跳过：4 个 Warp/CUDA、2 个可选 ICP 包、1 个计时预算）**；重组阶段为 485 OK——基线 471 个用例中 464 个保留（122 个换了类名或方法名），7 个带理由移除，新增 21 个，全套执行到的产品代码行重组前后均为 7 360 行。23 条故意违规逐条被架构与冒烟规则检出。
  - **回放**：`tools/run_fusion.py` 对 pass_0019、pass_0010 的输出数组与基线逐位一致（仅计时字段不同）；`alert_accuracy`、`m1_lidar`、`motion_robustness`、`profile_report`、`pointcloud_view`、`check_render_latency` 的输出和浏览器配置 JSON 与基线一致；8790 回放后端的 API 响应一致，三页无头 Chrome 截图差异 ≤ 0.024 %（均在实测速率与计数处），控制台只有 favicon 404。
  - **资产**：重组阶段 `assets/` 下 47 个文件的哈希、大小、修改时间与基线完全相同；收尾阶段按用户批准重新冻结小车并重新生成 sidecar 与房间代理（见下）。不启动 Kit 的场景构建（只用 pxr，输出到 `wip/`）成功。
  - **仿真（用户批准的一次）**：从 8780 后端经 `/api/sim` 启动 `sim\live.py --defect hot_bearing:1:left:40`，97 s 后就绪，`start` 得到确认，**pass_0031** 完成（x 0.8 → −0.8，实测 RTF 0.128），经后端停止，退出码 0。每台 LiDAR 67 圈、每台 RGB 154 帧、每台热像 201 帧；渲染延迟探针 2 / 1 / 2 次更新；配置哈希、小车资产哈希与 pass_0019 相同。回放融合：v ≈ −0.2495 m/s，告警 `bearing_overheat @ axle_1_left`（1.00，证据 lidar_left、thermal_left、thermal_right），TP 1 / FP 0 / FN 0，RGB 着色覆盖 87.0 %、热像覆盖 43.8 %（pass_0019：87.3 %、43.5 %）。
- **运行状态**：8780 后端已用收尾后的代码重启（`python -m backend --live --background pass_0004`，`kit.exe` PID 10800；日志 `wip/data/gateway_logs/gateway_20261217_024332.*.log`）；`/`、`/frontend/app.js`、`/viewer/app.js`、`/api/config`、`/api/snapshot`、`/api/runs`、`/api/profiles` 均 200，未知路径 404，仿真未运行。重构开始时停掉的是原 8780 网关（当时无仿真子进程）。
- **未验证**：带 Kit 的完整 `sim\scene.py`（预览渲染、派生 splat 重新生成）；离线单遍 `sim\capture.py`；Isaac 侧工具 `audit_scene`、`open_scene`、`validate_cart`、`thermal_batch`；GPU（Warp）融合核（4 个用例在本解释器跳过）；实时模式下的界面目视检查（冒烟只走了 API）。
- **用户决定（2026-12-17，重构结束后）**：重新冻结小车、合并到本地 `main`、清理本地被忽略数据、不再引用缺失的参考 docx、删除已合并的旧分支。均已执行。
- **重新冻结小车**：`sim\scene.py --rebuild-cart`（用户批准）。小车导出成文本后前后都是 2767 行，**唯一差别是三个生成文件的签名哈希**；几何、材质、UV 不变，28 个贴图与 `appearance.json` 逐字节相同；`assets/subjects/rail_cart/rail_cart.usd` 哈希 `761ebe05c40cb282` → `74dee68fb50b6e86`（收尾阶段合并 sRGB 后又重建过，见下）。场景构建不再告警漂移。`assets/portal_scene.usd` 516 行前后不变，内容只有 LiDAR 代理说明那一行改成了新模块名；另外四个配置哈希更新了——因为**跟踪的场景文件上次构建早于 2026-12-16 的配置改动**（行进方向、轨道预设、自由视角、热像与 profiler 设置），这次重建让场景与 `config/` 重新对齐。验证：`tools/audit_scene.py` 通过（61 网格、28 贴图绑定、无遗留 variant set）；`tools/validate_cart.py` 19 个对照视角轮廓 IoU 0.79–0.93（均值约 0.88，与 PROJECT_SPEC 记录一致）；九个场景相机预览 `anomalies: []`；全套单测通过。收尾阶段把 sRGB 曲线移入 `portal_core/colour.py` 后又重建了一次：首次尝试有 1 个贴图的 1 个像素 1 个通道差 1，原因是共享函数把 USD 里 float32 的 splat 辐射升成了 float64；改为保留输入 dtype 后重建，**28 个贴图与重构前逐字节相同**。
- **重构引入并已修复的缺陷**：`sim/gs_edit.py` 改名为 `sim/scene_builder/environment/gaussians.py` 后，`tools/audit_scene.py` 里的局部变量 `gaussians`（splat 文件名）遮蔽了同名模块，工具一运行就 `AttributeError`。单测全绿却没发现，因为 Isaac 侧工具没有任何测试——这正是“技术债”表里第一条所指的风险，已作为具体证据记入。修复：局部变量改名 `splat_file`；新增扫描器 `wip/explore/refactor/shadowed_imports.py`（当前树 0 问题，把缺陷放回去能检出）。
- **收尾阶段的验证**：行为快照与重组后基线逐项对比，**唯一差异是 `hit_classes` 的配置哈希**（即第 2 项接受的断代），融合数组、告警评估、M1 报告、运动鲁棒性、profiler 报告、点云、渲染延迟、浏览器配置全部一致；8790 回放后端的 API 响应与基线逐项相等（`/api/runs` 的录制数 24 → 17 是清理与新增录制所致，两边都有的 16 条逐字节相同）。指标：超 80 行的函数 21 → 18，后端最长函数 150 → 24 行；无导入环、无跨层导入、无重复函数体、无未用导入、0 个未定义名字、0 处遮蔽导入。
- **下一步**：回到 profiler 找出的实时卡顿来源（`lidar.returns`、`thermal.synth`、`app_update` 尖峰）；经用户批准后重录 batch2（现在会是沿 −X，且用新冻结的小车）。
