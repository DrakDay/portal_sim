# 实施计划 | Rail Cart Inspection Portal

2026-12-22 · 唯一待办清单。当前状态见 [FUSION_STATE.md](FUSION_STATE.md)，系统边界见 [AMIP_System_Design_v1.md](AMIP_System_Design_v1.md)。

**目标：完成 AMIP 第 17 节的 MVP 验收。** 现在一趟巡检能从过车走到归档报告，但机器狗拍回的照片没有进入判断，所以复检改变不了结论。P1 和 P2 先补这一处，其余各项补验证。

## 执行规则

- 每一项是一次独立改动，带自己的证据，对应一个或几个本地提交。不推送。
- 单测、实跑、性能三类框全部勾上，这一项才算完成。勾选时在框后写上证据路径。
- 性能基线在改动前先测。标“自选”的阈值没有外部依据，可以改，但要在测量之前改。
- Isaac 一次只跑一个进程。P6 录制期间不改 `sim/`、`synth/` 和 `config/`。
- 标“用户评审”的项，合入前等用户看过。

## 顺序与依赖

```mermaid
flowchart LR
    P1[P1 复检热像读数] --> P2[P2 复检结果进结论]
    P2 --> P3[P3 故障分级与覆盖清单]
    P4[P4 每趟可换故障] --> P5[P5 Reset 对照]
    P3 --> P7[P7 连续模式与事件入口]
    P5 --> P7
    P6[P6 重录热像批量] --> P8[P8 MVP 验收]
    P7 --> P8
```

| 项 | 规模 | 依赖 | 可改动的范围 | 用户评审 |
|---|---|---|---|---|
| P1 | 小 | 无 | `fusion/`、`config/fusion/` | |
| P2 | 中 | P1 | `portal_core/inspection/`、`orchestration/`、`decision/`、`backend/`、`tools/compare_seats.py` | 是 |
| P3 | 中 | P2 | 同 P2，加 `sim/liveview/session.py` | |
| P4 | 小 | 无 | `portal_core/live/`、`sim/liveview/` | |
| P5 | 中 | P4 | `evaluation/`、`experiments/` | |
| P6 | 小 | 无 | 不改代码 | |
| P7 | 大 | P3、P5 | `sim/`、`orchestration/`、`backend/`、`config/` | 是 |
| P8 | 中 | P6、P7 | `evaluation/`、`experiments/` | 是 |

P1、P4、P6 互不依赖，改动的文件不重叠。P2 和 P3 改同一批契约文件，必须先后做。

## P1 从复检热像读出目标部件的温度

**改动。** 新增 `fusion/recheck.py`，一个纯函数。输入是热像、随图保存的相机位姿、`fusion.thermal.nominal_parts` 和停车位。输出是每个部件的读数，状态为 `hot`、`not_hot` 或 `not_measured`，附原因。

**已由原型确定**（回放 `insp_20261222_010425` 的两张热像，脚本 `wip/explore/recheck_thermal_probe.py`，用完即弃）：

- 投影正确。左前热轴承读到 70.6 °C，同图正常轴承 33.6 °C。
- 只在轴承半径 4 cm 内取值不够。停车位差 5 cm，热轴承读成 33.9 或 57.8 °C。相机偏 2° 或停车位差 10 cm，读成约 27 °C，看起来像正常。
- 搜索半径放大到车轮半径 12.6 cm 后，停车位差 5 cm 或相机偏 2° 时仍读到 70.7 °C。几种误差叠加（最大 10 cm 加 3°）时仍会读成 27 °C，所以还要检查目标是否真的在搜索范围内。
- 停车位用配置的 `x_end`，不用融合的车体框。近期几趟回放里，框中心比真值 −0.800 m 偏 5 到 24 cm。
- 被挡住的部件也会读出“正常”温度，所以只读 `robot.waypoints[].covers.thermal` 列出的部件。

**编辑的文件。** `fusion/recheck.py`、`config/fusion/fusion.yaml`、`portal_core/config/schema/fusion.py`、`tests/unit/fusion/test_recheck.py`。

- [ ] 单测：热、正常、出画面、画面均匀（镜头被挡）、部件不在 `covers` 里，各得到正确状态。
- [ ] 单测：在原型的 105 种位置误差组合下，热轴承从不返回 `not_hot`。允许返回 `not_measured`。
- [ ] 实跑：右侧轴承过热跑一趟，wp_2 斜视图读出 `hot`。原型只验证过 wp_1 正视的热轴承。
- [ ] 性能：单张热像耗时。先测，超过 200 ms 不通过（自选）。

## P2 复检读数进入巡检结论

**改动。** 任务结束后，`backend/inspection_host.py` 读回热像并调用 P1，把读数交给编排器。视图和报告的 schema 版本各加一。报告的 `findings.initial` 保持门架的初判，`findings.final` 带上复检结果。

判断规则：

- 过热发现读到 `hot`，记为“复检再现”。阈值用这条发现自己的 `threshold`。
- 读到 `not_hot`，记为“复检未再现”，发现保留。温度会随时间变化，一次低读数不能撤销初判。
- `not_measured` 写明原因，发现仍未解决。
- 异响发现只附上候选部件的温度，不判定。机器狗没有传声器。
- 报告注明两次温度来自同一套合成模型，不能互相独立证明。

**编辑的文件。** `portal_core/inspection/contracts.py`、`orchestration/inspection.py`、`orchestration/view.py`、`decision/policy.py`、`decision/agent.py`、`backend/inspection_host.py`、`tools/compare_seats.py`、对应单测、SENSOR_FUSION 的巡检编排一节。

- [ ] 单测：上面五条规则各一例。读图失败时巡检仍能归档。
- [ ] 单测：删除“照片未经处理”的旧措辞，规则与 Agent 的提示同步。
- [ ] 场景对比：`tools/compare_seats.py` 新增再现、未再现、没测到三个场景。真模型各跑三遍，漏派 0，说错事实 0。
- [ ] 实跑：左前轴承过热加右后异响，规则席位和 Agent 席位各一趟，`initial` 与 `final` 不同，且读数与存盘热像一致。
- [ ] 实跑：用本机覆盖配置把云台转开，目标出画面，报告写 `not_measured`，第二次出动被拒。
- [ ] 性能：开窗到归档的墙钟。现有记录是规则 161 到 166 s、Agent 188 到 190 s。比改动前重测的基线多 5 s 以上不通过（自选）。

## P3 故障分级与九路覆盖清单

**改动。** 按 AMIP 第 14 节给每个缺口定级：Warning、Degraded 或 Critical。封存时的覆盖清单从两路 LiDAR 扩到九路，写明期望数、实到数和缺失区间。Critical 时不派狗，巡检以中止收尾。

**编辑的文件。** `sim/liveview/session.py`、`orchestration/view.py`、`orchestration/inspection.py`、`portal_core/inspection/contracts.py`、`decision/` 与对应单测。

- [ ] 单测：丢一帧 RGB 是 Warning，整台热像失效是 Degraded，时钟无法对齐是 Critical。
- [ ] 单测：任何一路缺失都不会得到“正常”的结论。
- [ ] 实跑：正常一趟，九路实到数与清单一致，没有缺口。
- [ ] 实跑：关掉一台热像，报告为 Degraded，温度写“未知”。
- [ ] 性能：仿真步长 p50 与 p95。比重测的基线高 5 % 以上不通过（自选）。

## P4 每一趟可以换故障场景

**改动。** 故障现在在仿真进程启动时写死，同一进程的每趟都一样。让 `start` 命令可以带 `defects` 和 `sound_defects`，不带时沿用启动配置。空列表表示无故障，命令行目前也做不到这一点。门架热像、机器狗热像、声学和 manifest 必须用同一份故障。

**编辑的文件。** `portal_core/live/control.py`、`sim/liveview/commands.py`、`sim/liveview/session.py`、`sim/liveview/mission_phase.py`、`sim/liveview/mission_coordinator.py`、对应单测。

- [ ] 单测：越界的故障参数被拒绝，原因写在回复里。
- [ ] 单测：命令里的故障不进入融合、决策视图和报告（真值隔离）。
- [ ] 实跑：同一进程先跑左前过热，再跑无故障。两份 manifest 的故障各自正确，第二趟无告警。
- [ ] 性能：`start` 到第一帧的时间。先测，比基线多 1 s 以上不通过（自选）。

## P5 Reset 对照验证

**改动。** 新增 `evaluation/reset_comparison.py`，比较两次录制的采样时间、帧数、发现和输出。场景 A 是左前轴承过热，场景 B 无故障。

**编辑的文件。** `evaluation/reset_comparison.py`、`experiments/reset_comparison.yaml`、`tests/unit/evaluation/test_reset_comparison.py`。

- [ ] 单测：人为混入一帧 A 的数据，比较程序能指出来。
- [ ] 实跑：独立进程跑两次 B，两者的差异就是容差，先写进实验配置再看下一步结果。
- [ ] 实跑：同一进程跑 A，Reset，再跑 B。与独立 B 的差异在容差内，没有 A 的热点、迟到帧或任务。
- [ ] 性能：同进程连续五趟的步长 p50 与显存。第五趟比第一趟高 5 % 以上不通过（自选）。

不通过时，AMIP 要求继续以独立进程为基线，并先查明差异，P7 随之等待。

## P6 重录热像评估批量

**改动。** 不改代码。用原种子重录 2026-12-15 误删的 22 遍，补回告警的精确率、召回率和 F1。

```powershell
& "$env:ISAAC_SIM_DIR\python.bat" tools\thermal_batch.py --output runs\batch_thermal
```

- [ ] 录制前核对磁盘空间。2026-12-22 时 E 盘剩 136 GB。
- [ ] 实跑：22 遍全部 `recorded`，约 30 分钟。
- [ ] 评估：先用 `tools/run_fusion.py` 逐遍回放，再用 `evaluation/alert_accuracy.py` 跑完全批，结果写入 FUSION_LOG。
- [ ] 性能：每圈融合耗时 p95 不超过 100 ms 的一圈预算。

合成温度与检测阈值同源，这一批只能证明管线自洽，不能当作真实检出率。

## P7 连续模式与事件入口

**改动。** 同一个 Episode 里连续做两次巡检。小车按场景返程，返程不算过车。除现有的实验入口外，增加过车事件入口，重复事件去重，复检期间来的过车记为“未受理”。

这一项的接口还没设计。先写一页设计给用户看，再写代码。

- [ ] 设计：返程怎样识别、窗口怎样切分、事件从哪里来。用户确认后再动手。
- [ ] 单测：重复事件只建一次巡检，返程不建巡检，复检中的过车不覆盖当前任务。
- [ ] 实跑：一个 Episode 两次巡检，两份报告的证据、任务和窗口互不混入，时钟连续。
- [ ] 实跑：事件入口触发一次完整巡检。
- [ ] 性能：第二次巡检的步长 p50 比第一次高 5 % 以上不通过（自选）。

## P8 MVP 验收

**改动。** 新增 `evaluation/inspection_outcome.py`，报告冻结后对照真值，统计复检纠正了多少判断、引入多少新错误、还剩多少未解决。

- [ ] 路径一：无故障，证据足够，不派狗。
- [ ] 路径二：过热，派狗，取得新证据，报告前后有差异。
- [ ] 路径三：缺载荷或到不了位，报告写明没解决的内容。
- [ ] 必测一：热点画面在停稳后才送达，派狗判断仍用上它。超时未到则写“温度未知”。
- [ ] 必测二：机器狗到位但镜头被挡，保留初判，写明复温未完成，不再派第二次。
- [ ] 每条路径都有可回放的初检记录和独立评估结果。
- [ ] 决策对照：同一组场景分别用不派、规则、Agent 三种席位，比较纠错数、新错误数和出动次数。
- [ ] 性能：报告过车结束到初判、到站到派遣、派遣到报告三段耗时，只记录，不设门槛。

## 需要用户决定

| 事项 | 影响 | 没有答复时 |
|---|---|---|
| 恢复复检闭环（2026-12-21 定为暂缓） | P1、P2 能否开始 | 只做 P4、P5、P6 |
| 复检 RGB 照片能否发给外部模型看 | 外观检查由谁做 | 不外发，报告写“外观未检查” |
| 正常与过热温度表（D2） | 温度阈值是否可信 | 沿用占位值，结果标明 |
| 本地 `main` 领先远端 34 个提交，何时推送 | 本机损坏会丢失这些工作 | 不推送 |
| 可换传感器（深度相机代替 LiDAR）的三件事：视野不重叠时用其他传感器测出的运动先放进去；深度图按原样录、用时再换算；`lidar` 相关命名改成通用名 | 能否开工 | 暂缓（[USER 2026-12-23] 先做 Agent 工作流） |

## MVP 之后

按价值排序，开工前再细化。

1. **部件缺失与变形。** PROJECT_SPEC 列出的三类缺陷里唯一没做的一类。用每趟的 USD override 注入，检测端与正常小车的点云对比。
2. **复检 RGB 外观检查。** 等上表第二项的决定。
3. **用真实录音和测温重标阈值。** 等声学相机型号和实测数据。
4. **几何部件分割、多模态冲突处理。** 等确定有第二种车。同一轴端的过热与异响目前是两条独立告警。
5. **Fusion Lab、多模态分析、鲁棒性扫参。**
6. **可换传感器：深度相机、LiDAR 任意组合。** [USER 2026-12-23] 设计已定稿，暂缓。设计、仿真探针结果和六步顺序见 SENSOR_FUSION「Pluggable geometry sensors」；动工前先等上表的三件事。

**小项**，可以随时插入：

- 停稳后融合的车体框不可靠。近期回放多数长约 0.30 m，实车含轮 0.737 m，原因未查。
- 右侧 LiDAR 时钟偏差 100 ms 时只融合 21/126 圈，原因未查。告警仍正确。
- `pass_20261219_205719` 融合不出小车，速度一直为 0，原因未查。
- 充电桩建模，同时作为碰撞体和 LiDAR 反射面。
- 回放单帧步进。
- 回放源目前不形成巡检，所以换决策规则后无法在旧录制上重跑整个流程。
- 云台转动加角速度上限，去掉视频里的硬切。
- 统计走动中的机器狗被 LiDAR 命中的点数。默认复检时不录门架 LiDAR，录这类数据时把 `capture.seal.keep_recording` 设为 `[lidar_left, lidar_right]`。
- 多平台（[USER 2026-12-22] 后期要支持）。录像已留好接口：给 Linux 或 Jetson 各写一个编码器文件，登记到 `portal_core/sensors/video_stream.py` 的 `PLATFORM_ENCODERS`，优先用系统自带的编码器，在真机上选定并验证。其他平台相关处（`python.bat`、PowerShell 命令）未盘点。
- 可选：充电桩建好后，按新房间几何重录空轨背景加速文件。
