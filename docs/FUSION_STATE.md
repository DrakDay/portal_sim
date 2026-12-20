# 项目状态与交接 | Rail Cart Inspection Portal

2026-12-19 · 当前状态一页。只写“现在是什么、证据在哪、下一步做什么”。逐次会话的详细记录（命令、数字、评审轮次）按日期追加在 [FUSION_LOG.md](FUSION_LOG.md)；本页过期内容直接改写，不保留历史。需求见 [PROJECT_SPEC.md](PROJECT_SPEC.md)，设计与验收见 [SENSOR_FUSION.md](SENSOR_FUSION.md)，目录与边界见 [PROJECT_STRUCTURE.md](PROJECT_STRUCTURE.md)。

证据类型标注：**合成** = 单元测试或合成数据；**回放** = 对录制 `runs/` 的离线或网关回放；**仿真** = Isaac Sim 运行；**真机** = 尚无。

> ## 当前状态：端到端演示链路已打通（2026-12-19）
>
> **过车 → 实时告警 → 自动派狗 → 两点巡检拍照 → 回坞，已在 Isaac 实测跑通**（提交 `96722a3` 及 12-19 修复）。录制落盘现为**可选项**（默认不写盘，勾选顶部「保存本次」才将全程录进一个时间戳 pass，含五路相机 NVENC 视频 + 扫描增量落盘）。
>
> - **核心指标（仿真，RTX 5080）**：整遍过车 **RTF 0.110**、步长 p50 **164 ms** / p95 **216 ms**（2026-12-19 实测，`wip/data/profiles/20261219_154525`；性能优化前为 0.080 / 187 / 283 ms）；物理步率 **8.0 步/更新**（480 Hz）；九路仪器连续覆盖全程（开启保存时 LiDAR 每侧 **1270 圈**，五路相机 NVENC 视频各 **1327–1396 帧**共 39 MB）；机器狗云台热像独立确认同一热轴承（**70.78 °C**，有图为证）。
> - **近期已解决的关键缺陷**：
>   - **Headless 默认 Viewport 已关闭（12-20，`disable_viewport_updates`）**：Headless 下 Kit 仍会建一个 1280×720 active viewport 并每次 update 渲一遍，而项目**无任何代码读它**（九路仪器与演示相机各持 Replicator render product）。空载实测渲染次数/更新 **2.000 → 0.975**（正好等于配置的 3 × 20/60），−8.3 ms/步。**但整遍过车换不到 RTF 且 p95 变差**：`render_and_engine` 106.26 → 100.86 ms/更新、步长 p50 162.35 → 154.76 ms 均如预期，而 **RTF 维持 0.111、步长 p95 由 213.82 升至 257.94 ms** —— 该遍瓶颈在 LiDAR 回波处理（`lidar.returns` ~122 ms p50 vs `app_update` ~145 ms）而非渲染，腾出的 GPU 时间用不上，反而让回波处理扎堆。两组各跑两遍、每行均不重叠，非噪声。无副作用（探针三路一致、九路仪器帧数齐、0 空输出、0 黑帧）；**机器狗 mission 亦已 live 实测补齐**（`pass_20261219_182725`，1095 s，wp_1/wp_2 均 `captured`、零报错，`get_data` 即演示相机路径仍稳定 1 次更新）。**[USER 2026-12-20] 明确接受 p95 代价后合入**：不该渲的东西不该渲，GUI 结构上不受影响，且 live 会话（由查看器定节拍）才是真正受益的渲染瓶颈场景。
>   - **渲染器多 tick gate 从未打开（12-19 已修，`32e68a5`）**：两个 gate 只写在 `apps/isaacsim.exp.base.kit`，而 `SimulationApp` 跑的 `apps/isaacsim.exp.base.python.kit` 不继承，因此热像配置的 30 Hz `rtx_multitick` 此前**每一遍都被忽略**（实测 120/120 帧 vs 开 gate 后的 60/120），多出的帧渲染回读后被 `DeliveryGate` 丢弃，−6.11 ms/步且不改变任何样本。
>   - **RGB 采集 23 → 20 Hz 多 tick（12-19 落地，`a43e62c`）**：[USER 2026-12-19] 选 20 Hz（≤ 23 fps 传感器上限，整除 60 Hz 时间线与 10 Hz LiDAR）。整遍实测 **RTF +37 %**、步长 p50 −12 % / p95 −24 %，`rgb.callback` 1395 → 465 次；画面与融合告警无变化，帧间隔由 0.0333–0.0500 s 抖动变为恒 0.0500 s。性能优化至此收尾（[USER 2026-12-19]：演示相机约 7 ms 与画质取舍项均不做）。
>   - **实时热点偶发漏检（12-18 已修）**：原 15 Hz 预览节拍截断了 fusion 输入；现拆分为 30 Hz 辐射网格（给 fusion）+ 15 Hz 调色板 JPEG（给浏览器），实测复验 `range_c` 上限 70.63 °C、1 个热点、告警 `bearing_overheat @ axle_1_left`（conf 1.0）、`scans_without_frame: 0`、自动派狗成功。
>   - **静态预览机器狗不可见 & PhysX articulation 报错（12-19 已修）**：`preview.py` 改为 `delta_time=0.0` 冻结时间；`DockedRobotHold` 改为通过 `PhysxSchema.PhysxArticulationAPI` 关闭整条 articulation，实跑 mission 日志 `rigidBodyEnabled` 报错 **16 → 0**，wp_1/wp_2 均 `captured` 并自行回坞。
> - **当前遗留小项（非阻塞）**：
>   1. 云台**热像** MP4 未录上（`instance image must be (H, W), got ()`；不影响测量数据，巡检点无损 PNG16 正常）。
>   2. 「雷达回波打在**走动中**的机器狗身上」已确认几何进场（`49999 triangles over 13 prims`），具体命中条数待统计。
>   3. 坞站回坞偏航差约 18.5°（已知步态限制，位置准到 9 cm）。

## 阶段状态

| 阶段 | 状态 | 证据与说明 |
|---|---|---|
| M0 场景审计 | 完成 2026-12-11 | 冻结小车 `assets/subjects/rail_cart/rail_cart.usd`。未决：GS 与 mesh 的 LiDAR 重复回波，相机隐藏代理的语义标签 |
| M1 双 LiDAR | 完成 2026-12-11，**2026-12-18 改为目标分割** | 在线融合（方案 A：每圈 ≤ 100 ms）。LiDAR 用统一房间 mesh 重投射。**判小车由背景扣除改为地面分割 + 聚类 + 跨圈运动判别**（`fusion/lidar/segmentation.py`），其余目标作为 `tracks` 输出，空轨背景（`--background`）已降级为可选加速器。实测走廊站机器狗时车长 0.755 m（旧管线 3.291 m），每圈 25.7 ms。仰角 < −26° 的 11/64 线无回波原因未明 |
| V1 实时查看器 | 完成 | 浏览器控制 Isaac 过车，实测 RTF、帧率、重连不丢扫描（仿真）；含「融合视图」「传感器」「性能（实时+历史）」三页 |
| M2 三台 RGB | 完成 2026-12-14，**2026-12-19 改为 20 Hz 多 tick** | Basler a2A2448-23gcBAS ×3；RGB→LiDAR 体素着色覆盖约 85–86 %（回放与仿真 live）。采集帧率 23 → **20 Hz**（[USER 2026-12-19]：低于 23 fps 传感器上限，且整除 60 Hz 时间线与 10 Hz LiDAR），`render_mode: rtx_multitick` 让三台相机只在自己的 tick 上渲染。实测整遍 **RTF 0.0804 → 0.1101（+37 %）**、步长 p50 187.16 → 164.41 ms、p95 282.94 → 215.78 ms；`rgb.callback` 1395 → 465 次，原先被 `DeliveryGate` 当 `same_slot` 丢掉的渲染（每相机 465 中的 248）不再渲染与回读。画面无损（抽样均值/标准差相差 < 1 %、0 空帧），着色覆盖 0.8558 → 0.8511，告警完全一致；时间戳反而更齐（dt 恒为 0.0500 s，23 Hz 时为 0.0333–0.0500 s） |
| 渲染状态时间 | 完成 2026-12-14 | RTX 样本按实际显示的场景时间打标；writer 路径实测 2 次更新（33.3 ms），LiDAR 相对真值偏移 34 → 0 ms（仿真 + 回放） |
| M3 热像 | 完成（温度占位） | FLIR A70 ×2 合成热像；规则 `apparent_rise_c` 12 °C、`min_voxels` 12。batch2（22 遍）评估：热轴承 10/10、热车轮 10/10、虚警 0（回放）。**batch2 数据已丢失**，见“阻塞” |
| M4 九路融合 | **部分**（热像闭环 2026-12-15，实时验证 2026-12-18） | `fusion/decision.py` 热点→Alert JSON；网关转发；`evaluation/alert_accuracy.py` 算 P/R/F1。回放与实时均检出 `bearing_overheat @ axle_1_left`。声学、几何部件分割、多模态冲突处理未开始 |
| V2a 回放 | **部分** 2026-12-15 | 支持时间轴 `seek`、多线程预取、界面切换实时/回放、界面配置并启停仿真；缺单帧步进 |
| V2 / V3 / M5 / V4 | 未开始 | Fusion Lab A/B、多模态分析工作区、鲁棒性与实验扫参未开始（1-DoF 合成鲁棒性已量化） |
| R 巡检机器狗（Spot） | **核心链路完成** 2026-12-18 | `robot.enabled` 默认 **true**，`capture.pass.defects` 默认注入 `hot_bearing:1:left:40`。R0–R5、A* 寻路、PTZ RGB（1080p，[USER 2026-12-20] 由 4K 下调）+ 640×512 辐射热像、live epoch 连续录制、自动派狗、统一 mesh（`simple.usdc`）与 `DockedRobotHold` 均已实跑通过。寻路后到位误差 wp_1 0.021 m / wp_2 0.056 m，偏航 13–14°。**2026-12-20 补齐**：PTZ 两路视频按 `ptz.video.rate_hz` 走 multi-tick，`pass_20261219_205719` 实测 607/607 帧零丢（20.233 s 视频 = 1214 更新 / 60 Hz，逐帧相等）；`robot/mission.json` 与 manifest `robot` 键落盘。R7（查看器机器狗图层）待做 |

## 阻塞与待用户决定

1. **batch2 丢失（2026-12-15）**：清理 worktree 时误删 `wip/m3eval/batch2`（22 遍热像录制）。可用 `tools/thermal_batch.py` 按原种子重录（约 30 min Isaac）。重录前 M4 的 P/R/F1 只有单遍证据。
2. **D2 温度表**仍为占位值。确认后须按 `tests/unit/fusion/thermal/test_hotspots.py`（`ApparentRise`）关系重算 `fusion.thermal.hotspot.apparent_rise_c`，并复核 `fusion.decision.score.full_excess_c`。
3. **未定硬件/参数**：RGB 镜头型号与畸变、声学相机型号与阵列几何、通过包络运动容差、DLSS 渲染设置是否改动。

## 已知限制（如实对外说明）

- **房间统一 mesh 无天花板（2026-12-18）**：`assets/environments/projectroom/room_unified.usdc`（当前为 `simple.usdc`，29 网格 / 1 092 面）故意删除天花板，+16° 以上仰角射线无回波（OS0 4096 线命中率左 82.8 % / 右 74.7 %，≤ +13° 无漏失）。地面与 `portal.ground_z` 差 6.9 mm（资产 −0.3101 vs 配置 −0.317），用户接受不补偿。资产自带的两盏灯已由 `room_unified.deactivate_asset_lights()` 关闭（测试钉死恰好两盏）。
- **充电桩无实体模型**：`robot.dock` 目前只有坐标与朝向；建模后需一并纳入碰撞体与 LiDAR 静态反射面。空轨背景扣除（`--background`）在目标分割上线后已为可选项，不再是运行前提。
- **热像评估有循环成分**：合成热像与检测阈值同源占位温度，10/10 仅证明管线内部一致。`confidence` 为超阈幅度除以 `full_excess_c` 截断到 [0, 1]，不是概率。
- **1-DoF 运动模型**：`evaluation/motion_robustness.py` 合成量化：匀速 RMSE 0.005 m/s；±0.08 m/s 变速 0.043 m/s；±20 mm 横摆使融合宽度 +0.040 m、体素翻倍；±1° 偏航 0.016 m/s。
- **性能与渲染**：所有耗时为桌面机（RTX 5080）数据，非 Jetson Orin/Thor 指标。**实时 RTF 的上限在 Isaac 自身（2026-12-19 实测）**：一遍 468 步里 `app_update`（渲染 + PhysX + RTX LiDAR）占 47.8 s / 约 51 s 墙钟（p50 94 ms/步），本仓库代码能动的部分只占其零头；`lidar.returns`（p50 96 ms）跑在 scan worker 线程上，不直接挡仿真循环，但两台 10 Hz LiDAR 每 50 ms 产出一圈而 worker 需约 96 ms，队列长期饱和，经 `lidar.queue_wait` 挡住循环（156 次提交里 67 次 > 50 ms，合计 5.7 s）。**加深队列无用**（吞吐赤字不是排队问题），**加线程不可行**：`ScanWorker` 单线程是为保证与 inline 处理逐位一致的随机数消耗顺序，单测钉死。要再提 RTF 只能从 Isaac 侧入手（DLSS、render product、LiDAR 线数/频率），属未决参数。回放 3 路 5 MP RGB 受 PNG 解码限制（6 线程约 0.36× 实时，`seek` 从头重算）。RTX 默认 `dlss.execMode = 0`（Performance）；实测按 render product 设 `Quality` 或 `rtxaa` 可提升清晰度，但会增加每帧耗时。
- **机器狗限制**：坞站偏航误差约 18.5°；仿真 RTF 约 0.16–0.20。mission 期间**不可暂停**时间轴（pause 会冻死 PhysX，请看「巡检机器狗」页）；演示相机则会自动切 `robot_follow` 跟拍、回坞后恢复操作员原视角（`sim/liveview/session.py:512`，2026-12-19 live 实测 `pass_20261219_182725` 确认）。
- **云台仍是瞬移（[USER 2026-12-20] 本轮不修）**：`ptz` 是当前 phase 的纯函数，`payload.aim()` 清空 xform op 后绝对写入，既无状态可插值也无角速度上限；wp_1 的 zoom 1.0→2.0（hfov 69.0→34.5°）在视频里就是一次硬切。丢帧已修完（见下），**视频时长现与 mission 仿真时长逐帧相等**，所以余下的硬切只剩云台这一项。修法是给 `aim()` 加 slew rate/插值，已记在 `wip/explore/FINDINGS_ptz_hardcuts.md`。
- **过车录制在派狗时封口（[USER 2026-12-20]）**：小车出窗或派出机器狗后，五台 portal 相机不再写视频、两台龙门 LiDAR 不再写扫描；**引擎内 LiDAR 回波仍照常计算并推给前端**，浏览器 3D 点云在整个任务期间照常看到机器狗走动。manifest 里 `gantry_sealed` 与 `gantry_sealed_scans_published_not_written` 如实记账。
- **小车 `.usd` 非逐字节可复现**：同输入两次 `--rebuild-cart` 几何与 28 张贴图逐字节相同，但二进制 `.usd` 哈希不同；比对内容以 `portal_sim:cart_sources` 为准。

## 实施计划（唯一待办清单，按依赖顺序）

| # | 事项 | 说明 | 依赖 | 规模 |
|---|---|---|---|---|
| **1** | **建充电桩模型** | `robot.dock` 实体化，同时作为碰撞体与 LiDAR 静态反射面 | 无 | 小–中 |
| **2** | **重录 batch2（22 遍热像评估）** | 恢复误删数据，补齐 M4 告警层 P/R/F1 | 无 | 小（~30 min Isaac） |
| **3** | **R7 查看器机器狗图层** | 查看器展示机器狗位置、路径与巡检图 | 无 | 中 |
| **4** | **融合 `tracks` 在查看器里显示** | 目标分割已输出非小车目标 id/bbox/速度，待接入前端 | 无 | 小 |
| **5** | **声学合成与波束形成** | M4 四个模态里唯一未开始部分 | 声学型号 | 大 |
| **6** | **几何部件分割、多模态冲突处理** | M4 剩余部分 | **5** | 大 |
| **7** | **V2a 回放单帧步进** | 已有 `seek` 与预取，缺单步 | 无 | 小 |
| **8** | **V2 Fusion Lab / V3 多模态分析 / M5 & V4 鲁棒性实验** | A/B 实验工作区与系统级扫参 | **5**（V3） | 大 |

*小规模积压项*：修复云台热像 MP4；统计走动中机器狗的 LiDAR 命中数；（可选）建好 dock 后重录一份新房间几何的空轨背景加速文件。

## 技术债

| 项目 | 现状与影响 | 解决方向 |
|---|---|---|
| **Isaac 侧模块无行为测试** | `tests/architecture/test_module_imports.py` 已通过桩验证 23 个模块的导入与 `--help`，但无法验证 Isaac / PhysX API 语义（12-19 articulation 报错即为一例） | 抽离纯逻辑单测；涉及 PhysX 语义的改动须补真实资产或实跑验证 |
| **`tools/validate_cart.py` 导入即执行** | 顶层直接解析参数并启动 Isaac，目前在架构与冒烟测试中开例外 | 顶层代码收进 `main()` 并移除例外 |
| **模块级单例状态** | `profiling/recorder.py`、`render_latency.py`、`rgb.py`/`thermal.py` 的全局注册表 | 已核查属合理的每进程单例，保留备忘 |

## 常用命令（PowerShell，仓库根目录）

```powershell
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests                     # 非 Isaac 单元测试（约 727 项，9 跳过）
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests/unit/fusion -t .    # 单目录测试（子目录需 -t .）
& "$env:ISAAC_SIM_DIR\python.bat" -m backend --live --profile                       # 实时 + 查看器 http://127.0.0.1:8780/（可选 --background <empty_pass>）
& "$env:ISAAC_SIM_DIR\python.bat" -m backend --replay <pass_id>                     # 回放已有录制
& "$env:ISAAC_SIM_DIR\python.bat" tools
un_fusion.py --replay <pass_id> --rate 0 --output-root wip/data/m4
& "$env:ISAAC_SIM_DIR\python.bat" evaluationlert_accuracy.py <pass_id> --output-root wip/data/m4
& "$env:ISAAC_SIM_DIR\python.bat" tools\profile_report.py <session> --pass <pass_id> [--compare <session> --compare-pass <pass_id>]

# 巡检点与充电桩平面图点选（export_layout 需 Isaac，页面本身不需要）
& "$env:ISAAC_SIM_DIR\python.bat" tools\export_layout.py
& "$env:ISAAC_SIM_DIR\python.bat" -m http.server 8800 --directory .   # 打开 http://127.0.0.1:8800/tools/waypoint_picker.html
```

