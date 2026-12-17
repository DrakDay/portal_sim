# 项目状态与交接 | Rail Cart Inspection Portal

2026-12-16 · 当前状态一页。只写“现在是什么、证据在哪、下一步做什么”。逐次会话的详细记录（命令、数字、评审轮次）按日期追加在 [FUSION_LOG.md](FUSION_LOG.md)；本页过期内容直接改写，不保留历史。需求见 [PROJECT_SPEC.md](PROJECT_SPEC.md)，设计与验收见 [SENSOR_FUSION.md](SENSOR_FUSION.md)，目录与边界见 [PROJECT_STRUCTURE.md](PROJECT_STRUCTURE.md)。

证据类型标注：**合成** = 单元测试或合成数据；**回放** = 对录制 runs/ 的离线或网关回放；**仿真** = Isaac Sim 运行；**真机** = 尚无。

## 阶段状态

| 阶段 | 状态 | 证据与说明 |
|---|---|---|
| M0 场景审计 | 完成 2026-12-11 | 冻结小车 `assets/cart/rail_cart.usd`。未决：GS 与 mesh 的 LiDAR 重复回波，相机隐藏代理的语义标签 |
| M1 双 LiDAR | 完成 2026-12-11 | 在线融合（实时含义＝方案 A：每圈在一个扫描周期内出结果）。LiDAR 不用 3DGS 回波，改用房间代理 mesh 重投射。仰角低于 −26° 的 11/64 线无回波，原因未明 |
| V1 实时查看器 | 完成，已在 `main` | 浏览器控制 Isaac 过车，实测 RTF、帧率、重连不丢扫描（仿真） |
| M2 三台 RGB | 完成 2026-12-14 | Basler a2A2448-23gcBAS ×3；RGB→LiDAR 体素着色，覆盖约 85–86 %（回放 pass_0004/0007，仿真 live） |
| 渲染状态时间 | 完成 2026-12-14 | RTX 样本按实际显示的场景时间打标；writer 路径实测 2 次更新（33.3 ms），每次运行实测；LiDAR 相对真值偏移从 34 ms 降到 0 ms（仿真 + 回放） |
| M3 热像 | 完成，温度为占位值 | FLIR A70 ×2 合成热像；热点规则 `apparent_rise_c` 12 °C、`min_voxels` 12。batch2（22 遍）评估：热轴承 10/10、热车轮 10/10、虚警 0（回放，2026-12-14）。**batch2 数据已丢失**，见“阻塞” |
| M4 九路融合 | **部分**：热像决策最小闭环 2026-12-15 | `fusion/decision.py` 热点→Alert JSON；网关转发；`evaluation/alert_accuracy.py` 计算 P/R/F1。pass_0010 回放：`bearing_overheat @ axle_1_left`，证据 lidar_left、thermal_left、thermal_right，TP 1 / FP 0 / FN 0（仅 1 遍，统计意义有限）。声学、几何部件分割、多模态冲突处理未开始 |
| V2a 回放 | **部分** 2026-12-15 | 新查看器支持拖动时间轴跳转（`seek`，从过车起点重算到目标时刻）与多线程预取；界面内切换实时 / 任一录制（`/api/runs`、`/api/source`）；界面内配置并启动 / 停止实时仿真（`/api/sim`）；单帧步进未做 |
| V2 Fusion Lab（A/B） | 未开始 | |
| V3 多模态分析工作区 | 未开始 | 查看器现有两页：融合视图（含告警）与传感器 |
| M5 / V4 鲁棒性与实验 | 未开始 | 1-DoF 运动模型的合成鲁棒性特性已量化，见“已知限制” |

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

pass_0019 之前的录制（含 live 的 pass_0011–0018）小车都是**沿 +X** 行进（−0.8 → 0.8）。2026-12-16 起默认改为沿 −X（0.8 → −0.8），新录制与旧录制方向相反；融合按带符号速度处理，旧录制照常回放。空轨 pass_0004 没有小车，作为背景两种方向都可用。

## 阻塞与待用户决定

1. **batch2 丢失（2026-12-15）**：清理 37 个过期 worktree 时，某个 worktree 被忽略的 `wip/m3eval/batch2`（22 遍 Isaac 录制与 `m3_t6_t7_report.md`）被一并删除，不可恢复。批量由基础种子与配置完全决定，可用 `tools/thermal_batch.py` 原样重录（需 Isaac，约 30 分钟，需用户批准）。重录前 M4 的 P/R/F1 只有 pass_0010 一遍。
2. **D2 温度表**仍为占位值。确认后须按 `tests/test_m3_hotspot_rules.py` 中的关系重算 `fusion.thermal.hotspot.apparent_rise_c`，并复核 `fusion.decision.score.full_excess_c`。
3. RGB 镜头型号与畸变、声学相机型号与阵列几何、通过包络运动容差仍未定。
4. 时间线 60 Hz 与 RGB 23 Hz 不成整数倍（69 Hz 可整除，但会改变 LiDAR 步长），需用户决定。

## 已知限制（如实对外说明）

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
- `confidence`（分数）不是概率：为簇温度超出阈值的幅度除以 `decision.score.full_excess_c`，截断到 0–1。

## 待办（未开始）

- 跟踪的 sidecar 文件里有 Windows 反斜杠路径（`assets/portal_scene.json`、`assets/lab/room_lidar_proxy.json`），应改为 POSIX 写法并重新生成。
- 按各 RGB 相机自身帧率渲染（每圈约可省 30–40 ms，需改渲染调度，用户已延后）。
- 回放单帧步进；Fusion Lab A/B；声学合成与波束形成（M4 剩余部分）。

## 常用命令（PowerShell，仓库根目录）

```powershell
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests                     # 非 Isaac 单元测试
& "$env:ISAAC_SIM_DIR\python.bat" -m gateway --replay pass_0010 --background pass_0004  # 回放 + 查看器 http://127.0.0.1:8780/
& "$env:ISAAC_SIM_DIR\python.bat" tools\run_fusion.py --replay pass_0010 --rate 0 --background pass_0004 --output-root wip/data/m4
& "$env:ISAAC_SIM_DIR\python.bat" evaluation\alert_accuracy.py pass_0010 --output-root wip/data/m4
& "$env:ISAAC_SIM_DIR\python.bat" evaluation\motion_robustness.py --output-root wip/data/m4
& "$env:ISAAC_SIM_DIR\python.bat" -m gateway --live --background pass_0004 --profile     # 带 profiler；从界面启动的仿真同 session
& "$env:ISAAC_SIM_DIR\python.bat" tools\profile_report.py <session> --pass <pass_id> [--compare <session> --compare-pass <pass_id>]
```

运行 Isaac（`sim\scene.py`、`sim\capture.py`、`sim\live.py`、`tools\thermal_batch.py`）须用户事先批准。

## 最近一次交接（2026-12-16，分支 `feat/profiler`，自 `main` `535e210`；已提交并快进合并到本地 `main`，未推送）

**「性能」页历史记录（B2，用户 2026-12-16：“更细”（拆分渲染与引擎 / Kit profiler）暂不做）**：网关 `gateway/profile_history.py` 只读 `wip/data/profiles`，新接口 `/api/profiles`（列表）、`/detail`、`/compare`、`/trace`；统计由 `profile_analysis.pass_detail` / `compare` / `windowed_trace` 计算。页面加「实时 / 历史记录」切换：左侧列出各次记录与各遍，右侧显示整遍逐次更新图（滚轮缩放、拖动平移、双击复位，点最慢的更新定位）、KPI、组成、最慢更新、延迟、线程表，可选另一遍对比（差异最大的 20 项，可展开），可下载该遍 trace。测试加到 `tests/test_profile_panel.py`（共 21 项），全套 467 OK（7 跳过）。**已验证（回放网关 + 已保存记录）**：用户那次运行的 session `20261216_191316`（pass_0028、pass_0029）在 8790 回放网关上可列出、打开、对比（截图 `wip/explore/perf_history.png`；pass_0029 RTF 0.130，每次更新 p50 121 / p95 223 ms，开头两次更新 930 / 681 ms）。端到端延迟改为分段显示（仿真内 / 传输 / 网关内 / 推送，网关逐条消息计时；旧记录按累计值相减估算并标“估算”），图表悬停提示不再被裁切，全套 471 OK。8780 网关已用新代码重启（普通模式，未开 profiler），历史记录可用；重启时用 `taskkill /T` 连带结束了由旧网关启动的空闲仿真（pass_0030 已写完，无数据丢失），需在界面重新启动仿真。

**查看器「性能」页（F1–F3，用户 2026-12-16：单独一页、窗口 5 秒、浏览器端耗时 F5 与报告页 F4 暂不做）**：统计由仿真和网关算（`portal_core/profile_live.py` `LiveStats`，profiler 监听器），仿真把快照放进 status（`viewer.profile_panel.publish_hz`），网关从转发的 status 里取出并每秒推 `profile` 事件；查看器第三页「性能」（`viewer/perf_logic.js` 只做布局和阈值分类）显示 RTF、每次更新 p50/p95/最大、按组成堆叠的最近 5 秒逐次更新图（宽度 = 墙钟时长，悬停看明细）、组成占比与最慢一次、端到端延迟表、后台线程与网关 span 表、GPU 显存 / 占用。启动面板加「性能记录」开关（`sim/live_options` `profile`）：开 = 网关没在记录就临时开始记录（仿真退出后结束），仿真加入同一 session；关 = 仿真明确不记录。配置 `viewer.profile_panel`（窗口、频率、阈值、堆叠颜色；阈值为临时值）。新测试 `tests/test_profile_panel.py`（15 项，含 Node 下的 `perf_logic.js`），全套 461 OK（7 跳过）。**已验证（无 Isaac）**：用假仿真重放 `p3_live_check` 的真实事件，无头 Chrome 截图检查页面（`wip/explore/perf_page.png`）；用假 `python.bat` 验证「性能记录」开 / 关的环境变量与网关自动开始 / 结束记录。**未验证**：真 Isaac 实时运行时打开该页（需用户批准）。8780 网关已用新代码重启（未开 profiler）。

**Profiler（P1 / P2 / P3 / P5，用户 2026-12-16：默认关、输出在 wip、先不做浏览器端 P4）**：`portal_core/profiling.py`（记录、分块写出、GPU / 进程采样）、`portal_core/profile_analysis.py`（汇总、pass 窗口、每步拆分、RTF、对比、Markdown）、`tools/profile_report.py`；配置 `runtime.profiling`（`ProfilingConfig`）；`--profile` 加在 `sim/capture.py`、`sim/live.py`、`python -m gateway`，网关会让它启动的仿真写进同一 session；打点在 `sim/capture_plan.py`、`sim/capture_session.py`、`sim/live_session.py`、`sim/rgb_capture.py`、`sim/thermal_capture.py`、`portal_core/image_stream.py`、`gateway/app.py`、`fusion_worker.py`、`hub.py`、`server.py`、`sources.py`、`sim_launcher.py`。顺带修正：运行时环境变量的布尔值原来用 `bool(字符串)` 转换（`'0'` 会变成 true），现在严格解析；可选字段也能从环境变量读取。新测试 `tests/test_profiling.py`（26 项），全套 446 OK（7 跳过）。**已验证**：回放（pass_0019 经带 profiler 的网关，`wip/data/profiles/p2_replay_check/`）；仿真（用户批准的 P3：live session `p3_live_check`，pass_0026 → reset → pass_0027，两遍都完成，探针 2 次更新、每台 LiDAR 67 圈，**reset 后多遍运行已验证**；经网关「停止」正常退出，退出码 0）。交叉核对 app_update：146.983 vs 147.011 ms、133.738 vs 133.766 ms（0.02 %）；每步未计入时间 0.19 ms；开销约每步 0.1 ms（≈ 0.06 %）。实测（桌面机，仅供参考）：pass_0026 RTF 0.107，step p50 128 ms / p95 313 ms；`lidar.returns` 每圈 p50 186 ms（worker 线程）；`thermal.synth` 每帧 p50 58 ms；扫描发布 → 融合结果 p50 67 ms / p95 200 ms；演示画面渲染 → SSE p50 22 ms；热像（合成完成）→ SSE p50 47 ms / p95 158 ms。详见 SENSOR_FUSION “Profiler” 与 FUSION_LOG 2026-12-16（profiler）。

**行进方向改为 −X（已提交并快进合并到本地 `main`，未推送）**：用户确认真实小车沿 −X 行进。门架坐标系与所有测量几何不变，车体朝向不变（部件名、车轴编号、left/right 照旧），只把 `capture.pass` 改为 x_start 0.8 → x_end −0.8。`sim/capture_plan.py` 加 `direction` / `velocity_mps`，时长取绝对值，位置按方向推进（含 steps 运动）；`portal_core/config.py` 校验改为 x_start ≠ x_end；`evaluation/m1_lidar.py` 速度真值带符号；演示预设 `cart_follow` 沿 X 镜像，仍在车后方；查看器坐标轴标签改为“+X”（行进方向箭头本来就由融合 v_est 的符号决定）。新测试 `tests/test_capture_layer.py` `PassPlanDirection`。全套 419 OK（7 跳过）。**已验证（仿真 + 回放）**：用户批准后从网关启动 live，`hot_bearing:1:left:40`，pass_0019 x 0.8 → −0.8 完成，渲染延迟探针 2 / 1 / 2 次更新，每台 LiDAR 67 圈；`tools/run_fusion.py` 回放 v ≈ −0.25 m/s，告警 `bearing_overheat @ axle_1_left`（1.00，证据 lidar_left、thermal_left、thermal_right），TP 1 / FP 0 / FN 0，RGB 着色覆盖 87 %、热像覆盖 43 %。之后用户在同一 live 进程内继续跑到 epoch 7（pass_0023，shutdown ack），reset 后多遍可运行，各遍清单未逐一核对；该进程收到 shutdown 后 20 s 未退出，已强制结束，原因未查。另：3D 融合视图「斜视 / 俯视」预设改为与演示 overview 同向（`config/viewer.yaml`，测试 `OrbitPresetMatchesPresentation`，420 OK），画面未目视确认。详见 FUSION_LOG 2026-12-16。

**上一批（已提交 `8563110`，未推送）**：实时仿真 reset 后，第二遍起所有 pass 都在预热阶段失败，探针看不到小车。原因是 RTX 相机包装器把 xform op 写到了根层，探针关闭后这些 op 残留下来，下一遍探针相机的位姿被叠加了两次。修复在 `sim/render_latency.py`：探针的全部 authoring 都放进 session layer，开始前检查有无残留，挂接后校验位姿。新增测试 `tests/test_render_latency.py` `ProbeCamerasAcrossPasses`，全套 408 OK（7 跳过）。用户从界面启动的仿真跑出了 pass_0011，这一遍完成，每台 LiDAR 67 圈，说明界面启动和第一遍实时采集可以工作（仿真）；修复后的多遍运行**未验证**：重启后的 pass_0015 完成，但 reset 之后的第二遍还没跑。同一批改动还包括：顶栏「■ 停止仿真」；仿真画面闪烁修复（只画已经解码好的帧）；自由视角命令 `camera`，在「仿真画面全屏」里用鼠标旋转、平移、缩放 Isaac 演示相机（`presentation.free_camera`，新测试 `tests/test_free_camera.py`）。全套 416 OK（7 跳过）。自由视角在 Isaac 中的交互**未验证**，需要重启网关和仿真。详见 FUSION_LOG 2026-12-15（续）。

以下为提交 `979824a`（已推送到 `origin/feat/m4-thermal-alerts`）的内容：

- **做了什么**：M4 热像决策最小闭环；查看器重做（含界面内切换实时 / 回放、界面内配置并启动实时仿真、实时模式 3D 主视图 + 演示画面小窗、传感器全屏 + 属性面板、扫描点数滑块）；回放跳转与预取；1-DoF 运动鲁棒性评估；文档过期内容修正，本页瘦身（旧内容移至 FUSION_LOG.md）；清理已合并分支与 worktree（只剩 `main`）。
- **改动路径**：`fusion/decision.py`（新）、`fusion/online.py`（每圈结果加 `alert`、`alert_diagnostics`、`scan_accumulated`）、`gateway/fusion_worker.py`（转发 `alert`）、`gateway/sources.py`（`seek`、预取、`discover_runs`、实时链路可关闭）、`gateway/app.py`（`switch_source`、`list_runs`）、`gateway/server.py`（`/api/runs`、`/api/source`、`/api/sim`）、`gateway/sim_launcher.py`（新）、`sim/live_options.py`（新，启动选项契约）、`sim/live.py` / `sim/capture.py`（`--speed`，live 加 `--rgb`）、`gateway/__main__.py`（数据源工厂）、`portal_core/live_control.py`（回放专用命令 `seek`）、`portal_core/config_schema.py`、`config/fusion.yaml`（`decision`）、`config/evaluation.yaml`（`alert_accuracy`）、`config/viewer.yaml`（`replay`、`display.orbit_presets`）、`tools/run_fusion.py`（写 `alert.json`）、`evaluation/alert_accuracy.py`、`evaluation/motion_robustness.py`（新）、`viewer/index.html`、`viewer/app.js`、`viewer/style.css`（重写；`fusion_logic.js`、`projection.js`、`acquisition.js`、`pointcloud.js` 未改）、新测试 `tests/test_m4_alerts.py`、`tests/test_replay_seek.py`、`tests/test_motion_robustness.py`、`tests/test_source_switch.py`、`tests/test_sim_launcher.py`，`tests/test_live_viewer.py` 一处首页断言改为检查脚本标签（界面不再有英文“Overview”）。
- **结果**：单元测试 405 OK（7 跳过）。pass_0010 回放告警正确（见上表）。查看器在无头 Chrome 中对 pass_0010 网关回放截图检查：告警卡片、点击聚焦热点、温度着色、时间轴跳转、传感器九宫格（3 RGB 画面、2 LiDAR 点云、2 热像、2 声学“未采集”）均正常显示；界面内切到实时（无仿真时显示启动方法）再切回 pass_0009 / pass_0010 正常。实时模式（`sim/live.py`）连上仿真后的新查看器、以及从界面启动 Isaac 的整条路径**未验证**（需 Isaac；启动器只用假进程测过）。
- **下一步**：用 profiler 找实时卡顿的主要来源（`lidar.returns` 与 `thermal.synth` 在 worker 上、`app_update` 尖峰），按用户选择做优化并用 `tools/profile_report.py --compare` 对比；再经用户批准后重录 batch2（现在会是沿 −X）（`tools/thermal_batch.py`），对 22 遍跑 `tools/run_fusion.py` 与 `evaluation/alert_accuracy.py`，得到告警层的 P/R/F1 和健康遍虚警数。
