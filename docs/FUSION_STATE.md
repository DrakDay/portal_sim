# 项目状态与交接 | Rail Cart Inspection Portal

2026-12-17 · 当前状态一页。只写“现在是什么、证据在哪、下一步做什么”。逐次会话的详细记录（命令、数字、评审轮次）按日期追加在 [FUSION_LOG.md](FUSION_LOG.md)；本页过期内容直接改写，不保留历史。需求见 [PROJECT_SPEC.md](PROJECT_SPEC.md)，设计与验收见 [SENSOR_FUSION.md](SENSOR_FUSION.md)，目录与边界见 [PROJECT_STRUCTURE.md](PROJECT_STRUCTURE.md)。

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
| pass_0031 | 同 pass_0019（live 录制，沿 −X），目录重组后的代码录制 | 重组后的仿真冒烟（2026-12-17） |

pass_0019 之前的录制（含 live 的 pass_0011–0018）小车都是**沿 +X** 行进（−0.8 → 0.8）。2026-12-16 起默认改为沿 −X（0.8 → −0.8），新录制与旧录制方向相反；融合按带符号速度处理，旧录制照常回放。空轨 pass_0004 没有小车，作为背景两种方向都可用。

## 阻塞与待用户决定

1. **batch2 丢失（2026-12-15）**：清理 37 个过期 worktree 时，某个 worktree 被忽略的 `wip/m3eval/batch2`（22 遍 Isaac 录制与 `m3_t6_t7_report.md`）被一并删除，不可恢复。批量由基础种子与配置完全决定，可用 `tools/thermal_batch.py` 原样重录（需 Isaac，约 30 分钟，需用户批准）。重录前 M4 的 P/R/F1 只有 pass_0010 一遍。
2. **D2 温度表**仍为占位值。确认后须按 `tests/unit/fusion/thermal/test_hotspots.py`（`ApparentRise`）中的关系重算 `fusion.thermal.hotspot.apparent_rise_c`，并复核 `fusion.decision.score.full_excess_c`。
3. RGB 镜头型号与畸变、声学相机型号与阵列几何、通过包络运动容差仍未定。
4. 时间线 60 Hz 与 RGB 23 Hz 不成整数倍（69 Hz 可整除，但会改变 LiDAR 步长），需用户决定。
5. **颜色 / 热像评估的参考资产分两代（2026-12-17 重新冻结小车之后）**：`evaluation/colour_accuracy.py` 与 `thermal_accuracy.py` 会核对导出的小车参考与录制的 `cart_asset_sha16` 是否同源。小车重新冻结后哈希由 `761ebe05c40cb282` 变为 `c931418ecdde1be1`，**今天之前的所有录制（含 pass_0031）**要做颜色 / 热像评估时，参考必须从旧资产导出（`git show 826a883:assets/cart/rail_cart.usd`）。两代资产的几何逐行相同，拦住的只是哈希校验；校验未放宽。此后的新录制用当前资产导出的参考即可。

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

## 待办（未开始的功能）

- 回放单帧步进；Fusion Lab A/B 实验工作区；声学合成与波束形成（M4 剩余部分）；V3 多模态分析工作区。
- 按各 RGB 相机自身帧率渲染（每圈约可省 30–40 ms，需改渲染调度，用户已延后）。

## 技术债（已知、可定位、暂不影响正确性）

| 项目 | 现状与影响 | 怎样解决 |
|---|---|---|
| **只在 Isaac 内运行的代码没有自动测试** | `sim/acquisition/session.py`、`rgb.py`、`thermal.py`、`lidar/raycast.py`、`sim/liveview/`、`sim/scene_builder/` 的大部分、以及 `tools/` 里除 `run_fusion.py`、`pointcloud_view.py` 之外的脚本，都只能在 Isaac 里跑，没有任何自动检查。**2026-12-17 已经因此漏过一个真实缺陷**：目录重组把 `sim/gs_edit.py` 改名为 `…/gaussians.py` 后，`tools/audit_scene.py` 里的局部变量 `gaussians` 遮蔽了同名模块，工具一运行就 `AttributeError`，而全套单测照常通过。 | 短期：把这类脚本的纯逻辑部分抽出来做单测（`audit_scene` 的检查规则、`validate_cart` 的几何判定）。中期：加一个只做导入和参数解析的冒烟测试（不启动 Kit），能挡住改名、拼写和签名不匹配这类错误。已有的 `wip/explore/refactor/shadowed_imports.py` 可以挡住"局部变量遮蔽模块"这一类，但它不在仓库里、不在 CI 里。 |
| **`config/*.yaml` 注释里 13 处旧路径** | 注释写的还是目录重组前的文件名。不影响运行（注释不参与解析），但新人按注释找文件会找不到。之所以没改：配置文件的**字节**会写进每个录制的清单哈希，改注释会让新录制的 `config_sha16` 与既有录制不同，无法再按哈希判断"同一套配置"。 | 下一次因为别的原因必须改这些 YAML 时，顺带把注释一起更正；或者在用户同意"接受哈希断代"后单独改一次。小车三个生成文件（`refinement.py` 等）里的注释同理，但它们的字节还参与小车签名，改动需要再次 `--rebuild-cart`。 |
| **跟踪的 sidecar 里有 Windows 反斜杠路径** | `assets/portal_scene.json`、`assets/lab/room_lidar_proxy.json` 里的路径写成 `assets\portal_scene.usd` 这类反斜杠形式，在非 Windows 机器上读起来不是合法路径。`sim/scene_builder/export.py` 写 sidecar 时还用了平台默认换行，所以 `assets/portal_scene.json` 在 Windows 上总是 CRLF，git 每次都提示要规范化。 | 写 sidecar 时统一 `as_posix()` 并显式 `newline='\n'`，然后重新生成这两个文件（需要一次场景构建）。 |
| **`backend/api/server.py` 的 `make_server` 是 150 行闭包** | 路由、静态文件、SSE 写出都在一个函数里用闭包共享状态，是目前最长的后端函数，加路由时容易碰到不相关的部分。行为本身有测试覆盖。 | 把每个路由拆成独立函数、用一个小的路由表代替 if/elif 链；`Gateway` 已经是现成的状态容器，不需要闭包。 |
| **两处 LF 归一 sha16、一处 sRGB 转换重复** | `sim/acquisition/session.py` 的 `sha16` 与 `sim/scene_builder/cart/frozen_asset.py` 的 `_sha16` 是同一个算法；sRGB 转换在小车生成文件和 `evaluation/colour_accuracy.py` 各有一份。 | 不能简单合并：这些函数算出的值已经写进录制清单和小车签名，移动文件会改变签名字节。要合并就得连同一次 `--rebuild-cart` 一起做。 |
| **`tools/validate_cart.py` 在导入时执行** | 文件顶层直接解析参数并启动 Isaac，所以不能被导入做测试，架构测试对它单独开了例外。 | 把顶层代码收进 `main()`，例外随之删除。 |
| **profiler 与 Replicator 的模块级可变状态** | `portal_core/profiling/recorder.py` 的当前 profiler、`sim/acquisition/render_latency.py` 与 `rgb.py`/`thermal.py` 的注册表都是模块级全局。 | 已核查：都是"每进程一个"的单例，Replicator 的写入器注册表也要求全局唯一，属于合理用法。保留，此处记录以免被当成疏漏。 |

## 常用命令（PowerShell，仓库根目录）

```powershell
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests                     # 非 Isaac 单元测试（485 项，7 跳过）
& "$env:ISAAC_SIM_DIR\python.bat" -m unittest discover -s tests/unit/fusion -t .    # 只跑一个目录（子目录需要 -t .）
& "$env:ISAAC_SIM_DIR\python.bat" -m backend --replay pass_0010 --background pass_0004  # 回放 + 查看器 http://127.0.0.1:8780/
& "$env:ISAAC_SIM_DIR\python.bat" tools\run_fusion.py --replay pass_0010 --rate 0 --background pass_0004 --output-root wip/data/m4
& "$env:ISAAC_SIM_DIR\python.bat" evaluation\alert_accuracy.py pass_0010 --output-root wip/data/m4
& "$env:ISAAC_SIM_DIR\python.bat" evaluation\motion_robustness.py --output-root wip/data/m4
& "$env:ISAAC_SIM_DIR\python.bat" -m backend --live --background pass_0004 --profile     # 带 profiler；从界面启动的仿真同 session
& "$env:ISAAC_SIM_DIR\python.bat" tools\profile_report.py <session> --pass <pass_id> [--compare <session> --compare-pass <pass_id>]
```

运行 Isaac（`sim\scene.py`、`sim\capture.py`、`sim\live.py`、`tools\thermal_batch.py`）须用户事先批准。

## 最近一次交接（2026-12-17，分支 `refactor/repo-restructure`，自 `main` `826a883`；未合并、未推送）

**仓库重组与清理（用户 2026-12-16 / 17 要求；目标是行为不变）。**

- **做了什么**：
  - 目录按领域重排：`sim/` 分成 `scene_builder/`（`authoring/`、`environment/`、`portal/`、`cart/`）、`acquisition/`（含 `lidar/`）、`liveview/`；`portal_core/` 分成 `config/`（含 `schema/`，每个 YAML 一个模块）、`runs/`、`sensors/`、`calibration/`、`live/`、`profiling/`；`fusion/` 分成 `lidar/`、`rgb/`、`thermal/`、`compute/`；`gateway/` 改名 `backend/`（`api/`、`sources/`），`viewer/` 改名 `frontend/`（`logic/`、`shell/`、`render/`、`pages/`）。三个仿真入口 `sim/scene.py`、`sim/capture.py`、`sim/live.py` 位置与参数不变。
  - 实质性重构：仿真启动参数契约移到 `portal_core/simulator_cli.py`（后端不再导入 `sim`；`--defect` 格式由三处合为一处）；`fusion` 的配准打分核移到 `fusion/compute/numpy_kernels.py`、体素键移到 `fusion/voxel_grid.py`，消除 motion ↔ compute 循环导入；`portal_core/config.py` 拆成加载、模型、转换、校验、资源根；`backend/__main__.py` 只留启动接线，浏览器配置组装在 `backend/client_config.py`；2 256 行的 `viewer/app.js` 按原有分区拆成 8 个脚本；删除死代码（26 个未用导入、未用函数与 CSS 规则、两个模块里已失效的路径导入回退分支）。
  - 测试按被测模块重排（用户 2026-12-17）：`tests/unit/` 镜像源码树，`tests/integration/`、`tests/regression/`、`tests/architecture/`、`tests/fixtures/`；混合多个模块的测试类拆到方法级。架构规则改为递归覆盖所有子包（层依赖、无循环导入、Isaac 仅在 `sim/` `tools/`、观测侧不触碰 truth、测试目录可被发现）。
  - 用例必要性核查（用户 2026-12-17）：逐用例行覆盖与语句相似度扫描，未发现复制粘贴式重复；去掉 7 个（3 个被递归架构规则取代的源码扫描、1 个源码文本比对改为行为测试、2 个只重复类型化 schema 约束的断言、1 个改写）。发现并修正：2 个扫描用的是不递归的 `glob('*.py')`，模块搬进子包后悄悄少扫了文件。
  - 文档：新增 `README.md`、`docs/DEVELOPER_GUIDE.md`（英文）；重写 `PROJECT_STRUCTURE.md`；`ENGINEERING_STANDARDS.md`、`SENSOR_FUSION.md`、`PROJECT_SPEC.md` 路径与过期表述更新。
- **改动路径**：新旧路径对照表见 FUSION_LOG 2026-12-17；现行布局见 [PROJECT_STRUCTURE.md §2](PROJECT_STRUCTURE.md#2-layout)。静态路径 `/viewer/` 保留为 `/frontend/` 的别名（浏览器书签）；`python -m gateway` 兼容入口在 2026-12-17 按用户要求删除，命令统一为 `python -m backend`。未改名：类 `Gateway`、配置键 `runtime.gateway`、`config/viewer.yaml`、profiler 进程名 `gateway`、日志目录 `wip/data/gateway_logs`。`config/` 与 `assets/` 一个字节未改。
- **结果**：
  - **合成**：单元测试 **485 OK（7 跳过：4 个 Warp/CUDA、2 个可选 ICP 包、1 个计时预算）**。基线 471 个用例中 464 个保留（122 个换了类名或方法名），7 个带理由移除，新增 21 个；全套执行到的产品代码行重组前后均为 7 360 行。18 条故意违规逐条被新架构规则检出。
  - **回放**：`tools/run_fusion.py` 对 pass_0019、pass_0010 的输出数组与基线逐位一致（仅计时字段不同）；`alert_accuracy`、`m1_lidar`、`motion_robustness`、`profile_report`、`pointcloud_view`、`check_render_latency` 的输出和浏览器配置 JSON 与基线一致；8790 回放后端的 API 响应一致，三页无头 Chrome 截图差异 ≤ 0.024 %（均在实测速率与计数处），控制台只有 favicon 404。
  - **资产**：`assets/` 下 47 个文件的哈希、大小、修改时间与基线相同；不启动 Kit 的场景构建（只用 pxr，输出到 `wip/`）成功，与跟踪的场景只差引用前缀和代理说明里的一处路径。
  - **仿真（用户批准的一次）**：从 8780 后端经 `/api/sim` 启动 `sim\live.py --defect hot_bearing:1:left:40`，97 s 后就绪，`start` 得到确认，**pass_0031** 完成（x 0.8 → −0.8，实测 RTF 0.128），经后端停止，退出码 0。每台 LiDAR 67 圈、每台 RGB 154 帧、每台热像 201 帧；渲染延迟探针 2 / 1 / 2 次更新；配置哈希、小车资产哈希与 pass_0019 相同。回放融合：v ≈ −0.2495 m/s，告警 `bearing_overheat @ axle_1_left`（1.00，证据 lidar_left、thermal_left、thermal_right），TP 1 / FP 0 / FN 0，RGB 着色覆盖 87.0 %、热像覆盖 43.8 %（pass_0019：87.3 %、43.5 %）。
- **运行状态**：8780 后端已用新代码重启（`python -m backend --live --background pass_0004`，`kit.exe` PID 36092；日志 `wip/data/gateway_logs/gateway_20261217_005530.*.log`），仿真未运行。重构开始时停掉的是原 8780 网关（当时无仿真子进程）。
- **未验证**：带 Kit 的完整 `sim\scene.py`（预览渲染、派生 splat 重新生成）；离线单遍 `sim\capture.py`；Isaac 侧工具 `audit_scene`、`open_scene`、`validate_cart`、`thermal_batch`；GPU（Warp）融合核（4 个用例在本解释器跳过）；实时模式下的界面目视检查（冒烟只走了 API）。
- **用户决定（2026-12-17，重构结束后）**：重新冻结小车、合并到本地 `main`、清理本地被忽略数据、不再引用缺失的参考 docx、删除已合并的旧分支。均已执行。
- **重新冻结小车**：`sim\scene.py --rebuild-cart`（用户批准）。小车导出成文本后前后都是 2767 行，**唯一差别是三个生成文件的签名哈希**；几何、材质、UV 不变，28 个贴图与 `appearance.json` 逐字节相同；`assets/cart/rail_cart.usd` 哈希 `761ebe05c40cb282` → `c931418ecdde1be1`。场景构建不再告警漂移。`assets/portal_scene.usd` 516 行前后不变，内容只有 LiDAR 代理说明那一行改成了新模块名；另外四个配置哈希更新了——因为**跟踪的场景文件上次构建早于 2026-12-16 的配置改动**（行进方向、轨道预设、自由视角、热像与 profiler 设置），这次重建让场景与 `config/` 重新对齐。验证：`tools/audit_scene.py` 通过（61 网格、28 贴图绑定、无遗留 variant set）；`tools/validate_cart.py` 19 个对照视角轮廓 IoU 0.79–0.93（均值约 0.88，与 PROJECT_SPEC 记录一致）；七个场景相机预览无异常；全套单测 485 OK。
- **重构引入并已修复的缺陷**：`sim/gs_edit.py` 改名为 `sim/scene_builder/environment/gaussians.py` 后，`tools/audit_scene.py` 里的局部变量 `gaussians`（splat 文件名）遮蔽了同名模块，工具一运行就 `AttributeError`。单测全绿却没发现，因为 Isaac 侧工具没有任何测试——这正是“技术债”表里第一条所指的风险，已作为具体证据记入。修复：局部变量改名 `splat_file`；新增扫描器 `wip/explore/refactor/shadowed_imports.py`（当前树 0 问题，把缺陷放回去能检出）。
- **下一步**：回到 profiler 找出的实时卡顿来源（`lidar.returns`、`thermal.synth`、`app_update` 尖峰）；经用户批准后重录 batch2（现在会是沿 −X，且用新冻结的小车）。
