# 项目状态与交接 | Rail Cart Inspection Portal

2026-12-15 · 当前状态一页。只写“现在是什么、证据在哪、下一步做什么”。逐次会话的详细记录（命令、数字、评审轮次）按日期追加在 [FUSION_LOG.md](FUSION_LOG.md)；本页过期内容直接改写，不保留历史。需求见 [PROJECT_SPEC.md](PROJECT_SPEC.md)，设计与验收见 [SENSOR_FUSION.md](SENSOR_FUSION.md)，目录与边界见 [PROJECT_STRUCTURE.md](PROJECT_STRUCTURE.md)。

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
| pass_0010 | 双 LiDAR + 3 RGB + 2 热像，`hot_bearing` 第 1 轴左侧 +40 °C | M3/M4 参考（唯一一遍热像录制） |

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
```

运行 Isaac（`sim\scene.py`、`sim\capture.py`、`sim\live.py`、`tools\thermal_batch.py`）须用户事先批准。

## 最近一次交接（2026-12-15，分支 `feat/m4-thermal-alerts`，未提交）

- **做了什么**：M4 热像决策最小闭环；查看器重做（含界面内切换实时 / 回放、界面内配置并启动实时仿真、实时模式 3D 主视图 + 演示画面小窗、传感器全屏 + 属性面板、扫描点数滑块）；回放跳转与预取；1-DoF 运动鲁棒性评估；文档过期内容修正，本页瘦身（旧内容移至 FUSION_LOG.md）；清理已合并分支与 worktree（只剩 `main`）。
- **改动路径**：`fusion/decision.py`（新）、`fusion/online.py`（每圈结果加 `alert`、`alert_diagnostics`、`scan_accumulated`）、`gateway/fusion_worker.py`（转发 `alert`）、`gateway/sources.py`（`seek`、预取、`discover_runs`、实时链路可关闭）、`gateway/app.py`（`switch_source`、`list_runs`）、`gateway/server.py`（`/api/runs`、`/api/source`、`/api/sim`）、`gateway/sim_launcher.py`（新）、`sim/live_options.py`（新，启动选项契约）、`sim/live.py` / `sim/capture.py`（`--speed`，live 加 `--rgb`）、`gateway/__main__.py`（数据源工厂）、`portal_core/live_control.py`（回放专用命令 `seek`）、`portal_core/config_schema.py`、`config/fusion.yaml`（`decision`）、`config/evaluation.yaml`（`alert_accuracy`）、`config/viewer.yaml`（`replay`、`display.orbit_presets`）、`tools/run_fusion.py`（写 `alert.json`）、`evaluation/alert_accuracy.py`、`evaluation/motion_robustness.py`（新）、`viewer/index.html`、`viewer/app.js`、`viewer/style.css`（重写；`fusion_logic.js`、`projection.js`、`acquisition.js`、`pointcloud.js` 未改）、新测试 `tests/test_m4_alerts.py`、`tests/test_replay_seek.py`、`tests/test_motion_robustness.py`、`tests/test_source_switch.py`、`tests/test_sim_launcher.py`，`tests/test_live_viewer.py` 一处首页断言改为检查脚本标签（界面不再有英文“Overview”）。
- **结果**：单元测试 405 OK（7 跳过）。pass_0010 回放告警正确（见上表）。查看器在无头 Chrome 中对 pass_0010 网关回放截图检查：告警卡片、点击聚焦热点、温度着色、时间轴跳转、传感器九宫格（3 RGB 画面、2 LiDAR 点云、2 热像、2 声学“未采集”）均正常显示；界面内切到实时（无仿真时显示启动方法）再切回 pass_0009 / pass_0010 正常。实时模式（`sim/live.py`）连上仿真后的新查看器、以及从界面启动 Isaac 的整条路径**未验证**（需 Isaac；启动器只用假进程测过）。
- **下一步**：经用户批准后重录 batch2（`tools/thermal_batch.py`），对 22 遍跑 `tools/run_fusion.py` 与 `evaluation/alert_accuracy.py`，得到告警层的 P/R/F1 和健康遍虚警数。
