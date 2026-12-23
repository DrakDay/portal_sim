# 项目状态与交接 | Rail Cart Inspection Portal

2026-12-22 · 当前状态一页，只写现在是什么、证据在哪、下一步做什么，过期内容直接改写。逐次会话的命令和数字按日期追加在 [FUSION_LOG.md](FUSION_LOG.md)。需求见 [PROJECT_SPEC.md](PROJECT_SPEC.md)，设计与验收见 [SENSOR_FUSION.md](SENSOR_FUSION.md)，目录与边界见 [PROJECT_STRUCTURE.md](PROJECT_STRUCTURE.md)。

证据类型：**合成** = 单元测试或合成数据；**回放** = 对录制 `runs/` 的离线或网关回放；**仿真** = Isaac Sim 运行；**真机** = 尚无。

## 现在能做什么

一遍过车可以走完整条链路（仿真）：九路采集，融合出告警，决策席位决定是否派狗，机器狗到两个点拍照后回坞，写出巡检报告。

- **巡检编排。** 过车窗口封存、融合追到封存前最后一个完整扫描后，编排器（`orchestration/`）把视图交给决策席位（`decision/`：规则、操作员、Agent 或关闭），检查请求后派狗，回坞再问一轮，最后写 `runs/inspections/<insp_id>/report.json` 与 `decisions.jsonl`。同进程连续 2 次巡检均归档，每次 161–166 s 墙钟。默认席位是规则。Agent 席位（`robot.mission.trigger: agent`）两趟实时仿真归档。
- **过车途中派狗要排队。** [USER 2026-12-20] 小车跑完过车窗口才封存并放狗，用同一个 `pass_id`、时间轴和 manifest。封存后五台门架相机不再写视频，两台 LiDAR 不再写扫描，实时画面和点云照常。
- **复检点。** wp_1 (−0.65, 2.70) 拍两个左轴承，wp_2 (−2.50, −0.50) 拍两个右轴承，RGB 与热像都入画。换机位、zoom 或 `x_end` 后要重算 `robot.waypoints[].covers`。wp_1 若偏航反向约 +20°（34 次录制里 1 次），左前轴承会出热像画面。
- **晚到的热像不漏报。** 热像映射按相机排队等帧，巡检等排队的热像补完或 60 s 超时再判断，缺热像写成 `thermal_missing` 缺口。晚到 20–200 ms、乱序、停稳后才到，告警都正确（回放）。整台热像丢失检不出故障，报告会写明。
- **一个时钟。** 所有事件时刻读物理钟（`sim/runtime.py` `sim_now()`）。物理场景在 `play()` 前建一次（480 Hz），之后不改。仪器渲染延迟在这个时钟上为 0，没有补偿。Isaac 升级后用 `tools/check_render_latency.py` 复核。
- **保存是可选项。** 默认不写盘，勾选「保存本次」才录。录像用 Windows 自带的 H.264 编码器，不用装包，其他平台还没有编码器。`pass_20261221_165230` 起有 4 个录制没有视频，补不回来。
- **机器狗出动时画面不断。** 演示相机跟着狗走，机器狗页有云台实时画面（RGB 与热像，每仿真秒 10 帧）。
- **查看器是八个页面（2026-12-22 换成方案二）。** 过车、机器狗、结果、融合、传感器、历史巡检、性能、新建巡检，浅色和深色都有。**2026-12-23 起界面文字全部是英文**（Pass、Re-inspection、Result、Fusion、Sensors、History、Performance、New inspection）。从新建巡检启动仿真，过车、复检、出报告、看结果都在页面里完成（仿真，保存与不保存各一趟）。
- **回放能看到机器狗那段。** 保存的录制另存仿真画面、云台画面和机器狗位置（`runs/<pass>/view/`，约 62 MB）。2026-12-22 以前的录制没有这部分，页面写「没有录制」。

## 速度（仿真，RTX 5080）

| 场景 | 数值 | 来源 |
|---|---|---|
| 整遍过车 | RTF 0.110，步长 p50 164 ms、p95 216 ms | 2026-12-19，`wip/data/profiles/20261219_154525` |
| 机器狗任务，不保存 | 每仿真秒 6.6 s（`updates_hz: 60`）；5.1 s（`updates_hz: 30`） | 2026-12-22，各一趟 |
| 机器狗任务，保存并录视频 | 每仿真秒 8.16 s | 2026-12-22，一趟 |
| 一次完整巡检（过车 + 派狗），演示画面每仿真秒 60 帧 | 过车 RTF 0.23，步长 p50 62 ms、p95 110 ms，画面 13.8 fps；复检 RTF 0.14，步长 p50 110 ms、p95 167 ms，画面 8.5 fps | 2026-12-23，`wip/data/profiles/20261223_112618`。改前（15 帧，`20261223_110254`）：过车 RTF 0.21、3.1 fps，复检 0.14、2.1 fps，各一趟 |

- 过车时 `app_update`（渲染、PhysX、RTX LiDAR）占大部分墙钟。LiDAR 回波处理约 96 ms 一圈，而两台 LiDAR 每 50 ms 产出一圈，所以队列常满，会挡住仿真循环。加深队列没有用。加线程会改变随机数消耗顺序，单测不允许。
- 机器狗任务每次更新约 94 ms，关掉五台门架相机省约 25.5 ms，关掉云台相机省约 17.7 ms，步态策略约 2 ms（2026-12-22，一趟）。
- 这些数字只对这台桌面机有效，不代表 Jetson Orin/Thor。

## 阶段状态

| 阶段 | 状态 | 证据与说明 |
|---|---|---|
| M0 场景审计 | 完成 2026-12-11 | 冻结小车 `assets/subjects/rail_cart/rail_cart.usd`。未决：GS 与 mesh 的 LiDAR 重复回波，相机隐藏代理的语义标签 |
| M1 双 LiDAR | 完成 2026-12-11 | 在线融合，每圈 25.7 ms（预算 100 ms）。小车由地面分割、聚类和跨圈运动判别得出，其余目标作为 `tracks` 输出，空轨背景 `--background` 可选。走廊站着机器狗时车长 0.755 m。仰角 < −26° 的 11/64 线无回波，原因未明 |
| V1 实时查看器 | 完成 | 浏览器控制 Isaac 过车，重连不丢扫描（仿真）。含「融合视图」「传感器」「巡检机器狗」「性能」四页 |
| M2 三台 RGB | 完成 2026-12-14 | Basler a2A2448-23gcBAS ×3，20 Hz 多 tick，帧间隔恒为 0.0500 s。RGB 着色覆盖约 85 %（回放与仿真） |
| M3 热像 | 完成（温度占位） | FLIR A70 ×2 合成热像。规则 `apparent_rise_c` 12 °C、`min_voxels` 12。batch2（22 遍）：热轴承 10/10、热车轮 10/10、虚警 0（回放），数据已丢失，见「阻塞」 |
| M4 九路融合 | **部分** | 热点到 Alert JSON（`fusion/decision.py`），回放与实时均检出 `bearing_overheat @ axle_1_left`。异响两路阵列从合成到报告打通（2026-12-21，仿真 + 合成声音）。几何部件分割、多模态冲突处理未开始 |
| V2a 回放 | **部分** 2026-12-15 | 支持 `seek`、预取、界面切换实时与回放、界面启停仿真。缺单帧步进 |
| V2 / V3 / M5 / V4 | 未开始 | Fusion Lab A/B、多模态分析工作区、鲁棒性与实验扫参 |
| R 巡检机器狗（Spot） | **核心链路完成** 2026-12-18 | A* 寻路、PTZ RGB 1080p 与 640×512 辐射热像、连续录像、`robot/mission.json`。连续 3 遍派狗并回坞，回坞偏差 0.10 m，停坞时连杆位移 0.0 m。R7（查看器里的机器狗位置与路径）完成 2026-12-22 |

## 阻塞与待用户决定

1. **batch2 丢失（2026-12-15）。** 清理 worktree 时误删 `wip/m3eval/batch2`（22 遍热像录制）。可用 `tools/thermal_batch.py` 按原种子重录，约 30 min Isaac。重录前 M4 的 P/R/F1 只有单遍证据。
2. **D2 温度表**仍为占位值。确认后须按 `tests/unit/fusion/thermal/test_hotspots.py`（`ApparentRise`）的关系重算 `fusion.thermal.hotspot.apparent_rise_c`，并复核 `fusion.decision.score.full_excess_c`。
3. **未定硬件与参数。** RGB 镜头型号与畸变、声学相机型号与阵列几何、通过包络运动容差、DLSS 渲染设置是否改动。

其他待决定事项见 [IMPLEMENTATION_PLAN.md](IMPLEMENTATION_PLAN.md)「需要用户决定」。

## 已知限制（对外要说明）

- **热像评估有循环成分。** 合成热像与检测阈值来自同一套占位温度，10/10 只证明管线内部一致。`confidence` 是超阈幅度除以 `full_excess_c` 再截断到 [0, 1]，不是概率。
- **声音全部是合成的。** 自由场直达声，无反射、遮挡、指向性；声级与阵列几何为占位值。只能报到轴端，分不开轴承与车轮。比最响处低 15 dB 以上的第二个故障不报。机器狗没有传声器，只能复检外观和温度。
- **部件位置来自配置表 `fusion.thermal.nominal_parts`，只对现在这一种小车成立。** 过热点的位置是测出来的，名字查表；异响连位置也查表。换车型必须先改表，否则会叫错名字，系统不会提醒。[USER 2026-12-21] 现在只有一种车，先保留。
- **运动模型只有沿轨道一个自由度。** `evaluation/motion_robustness.py`（合成）：匀速 RMSE 0.005 m/s；±0.08 m/s 变速 0.043 m/s；±20 mm 横摆使融合宽度 +0.040 m、体素翻倍；±1° 偏航 0.016 m/s。
- **房间 mesh 没有天花板。** 仰角 +16° 以上的射线无回波（OS0 4096 线命中率左 82.8 %、右 74.7 %）。地面与 `portal.ground_z` 差 6.9 mm。两项用户都接受。
- **充电桩没有实体模型**，`robot.dock` 只有坐标与朝向。
- **机器狗。** 回坞偏航差约 18.5°。任务期间不能暂停时间轴，暂停会让 PhysX 停住。LiDAR 打在走动中的机器狗上的点数还没统计。
- **云台是瞬移。** [USER 2026-12-20] 本轮不修。pan、tilt、zoom 换值时视频里有一次硬切。修法是给 `payload.aim()` 加角速度上限，见 `wip/explore/FINDINGS_ptz_hardcuts.md`。
- **回放 3 路 5 MP RGB 受 PNG 解码限制**，6 线程约 0.36× 实时，`seek` 从头重算。
- **小车 `.usd` 不能逐字节复现。** 同输入两次 `--rebuild-cart`，几何与 28 张贴图逐字节相同，`.usd` 哈希不同。比对内容以 `portal_sim:cart_sources` 为准。

## 测试

非 Isaac 单测共 1455 项（2026-12-22）：8 项跳过，2 项报错，其余通过。两项报错是 `test_docked_robot` 与 `test_physics_stage`，Isaac 6.3 下 `physxSchema` 插件加载不了，未修。

Isaac 侧模块没有行为测试。`tests/architecture/test_module_imports.py` 用桩验证它们能导入、`--help` 能用，不能验证 Isaac 或 PhysX 的 API 语义，这类改动要用 `tools/sim_probe.py` 或实跑验证。

## 下一步

待办清单在 [IMPLEMENTATION_PLAN.md](IMPLEMENTATION_PLAN.md)，目标是 AMIP 第 17 节的 MVP 验收。P1 从复检热像读温度，P2 把读数写进巡检结论，这两项等用户确认恢复复检闭环。P4 和 P6 不依赖它们，可以先做。

`capture.timeline.updates_hz` 从 2026-12-22 起真正传给 Isaac，默认仍是 60。改成 30 时机器狗任务快约 23%，是否改默认值等用户决定。

## 常用命令（PowerShell，仓库根目录）

```powershell
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests                     # L0 全套非 Isaac 单测
& "$env:ISAAC_SIM_DIR\python.bat" tools\sim_probe.py --mode short-pass             # L1 Isaac 探针（1–3 min，写 wip/data/probes/，不写 runs/）
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests/unit/fusion -t .    # 单目录测试（子目录需 -t .）
& "$env:ISAAC_SIM_DIR\python.bat" -m backend --live --profile                       # 实时 + 查看器 http://127.0.0.1:8780/（可选 --background <empty_pass>）
& "$env:ISAAC_SIM_DIR\python.bat" -m backend --replay <pass_id>                     # 回放已有录制
& "$env:ISAAC_SIM_DIR\python.bat" tools\run_fusion.py --replay <pass_id> --rate 0 --output-root wip/data/m4
& "$env:ISAAC_SIM_DIR\python.bat" evaluation\alert_accuracy.py <pass_id> --output-root wip/data/m4
& "$env:ISAAC_SIM_DIR\python.bat" tools\profile_report.py <session> --pass <pass_id> [--compare <session> --compare-pass <pass_id>]

# 巡检点与充电桩平面图点选（export_layout 需 Isaac，页面本身不需要）
& "$env:ISAAC_SIM_DIR\python.bat" tools\export_layout.py
& "$env:ISAAC_SIM_DIR\python.bat" -m http.server 8800 --directory .   # 打开 http://127.0.0.1:8800/tools/waypoint_picker.html
```
