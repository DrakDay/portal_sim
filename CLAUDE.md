# Rail Cart Inspection Portal — Multi-Sensor Fusion Simulation & Visualization Platform

## 项目目标

在 Isaac Sim 6.2 中复现实验室轨道小车检测门架。以 **Web Viewer** 为主要操作入口，以 **Fusion Lab** 为多传感器融合实验工作区。让使用者能跟随一次小车过门过程，查看原始观测、选择传感器组合、对比融合结果、定位异常部件并追溯告警证据。

固定实验台共有 **7 台传感器、4 种模态**，即 2 × LiDAR、2 × 热像、2 × 被动声学相机、1 × 顶部 RGB。演示相机独立，不计入七路。仿真先行，真机正在采购。未来真机沿用相同的配置结构、坐标约定、处理算法和可视化模块，按实物更新标定。

## 项目入口与记忆

开始涉及采集、融合、Viewer 或 Fusion Lab 的任务前，阅读以下文件。

- @docs/SENSOR_FUSION.md
- @docs/FUSION_STATE.md

本文件维护长期约束和项目目标。架构文档维护模块接口、数据流与验收方法。状态文件维护实际进度、验证证据和下一步。先检查仓库，再选择当前任务所需的最小改动。下列交付物是目标，完成情况看状态文件和实际运行证据。只要求改文档时不要启动仿真或重建资产。

## 最终产出

1. **可复现场景**。对齐实验室实测几何、采购型号与实际标定，提供可配置的速度、随机种子、安装姿态、采样率和缺陷场景。
2. **Interactive Web Viewer**。查看 Headless Isaac Sim 演示画面，切换总览、轨旁、门架近景和跟随小车视角。支持启动、暂停、继续、重置、调速、录制、按时间轴回放和逐帧检查。清晰区分 Live、Replay 与离线分析。
3. **Sensors**。查看七路原始输出、标定、FOV、型号、实际帧率、时间、数据吞吐、丢帧和异常。支持 RGB、交互点云、热图、温度读数、波形、频谱、声源图。
4. **Fusion Lab**。从配置发现七路输入，动态勾选传感器，分别设置算法和显示层。在同一过车、同一时刻做 A/B 对比，查看双 LiDAR、RGB 着色、温度映射、声源定位和部件级联合证据。保存、复现和导出实验配置与结果。
5. **3D Reconstruction 与 Tracking**。多帧运动补偿、三维点云累积、旋转缩放平移、尺寸测量、覆盖率、3D 框、俯视图、位置、速度、轨迹和部件定位。
6. **Calibration 与安装几何验证**。显示视场、重叠、遮挡、近场盲区、工作距离和通过包络，支持安装参数扫参与空间标定检查。
7. **同步测试**。注入时钟偏移、抖动和漂移，展示对齐前后误差及对融合的影响。与真机 PTP 或硬件触发实验复用分析方法。
8. **鲁棒性实验**。配置传感器失效、噪声、外参漂移、通信延迟、遮挡、光照变化和部件缺陷。保留无故障对照组。
9. **Defect Analysis**。定位异常部件，显示证据和置信度，输出标准 Alert JSON 供下游 Agent、工单与复检工作流使用。
10. **Experiments 与数据集**。录制带 sim time 的多模态数据及独立缺陷真值，复现算法对比，导出质量、时延、轨迹误差、重建误差、覆盖率及检测 Precision / Recall / F1 报告。

## Viewer 与 Fusion Lab 开发约束

- 八个工作区为 Overview、Sensors、Fusion Lab、3D Reconstruction、Tracking、Calibration、Defect Analysis、Experiments。共享过车选择、时钟、数据来源和健康状态。
- 仿真画面必须来自 Isaac Sim 实际渲染或其录制帧。浏览器可交互绘制真实数据派生的点云、曲线及标注。缺失、过期、合成和不可用数据必须标明。禁止用静态预览冒充实时流。
- 必须区分“选择计算输入”和“隐藏显示层”。更换输入时生成可复现的新实验结果；仅隐藏图层不得改变算法输出。缺少必需输入时说明原因。
- 仿真、采集、数据读取、融合、评估、Web 后端和前端分离。融合核心不依赖 Isaac Sim。按配置发现设备，不在 UI 和算法里写死传感器数量、型号或位姿。
- 真值只能用于生成模拟信号及独立评估。推理不得读取真实轨迹、语义标签、缺陷注入表或真值位姿。热像、声学必须标明合成方法与局限。
- 先支持录制回放及单遍实时观测。两遍未完成对时验证前，不宣称七路同步实时。完整方案与验收见架构文档。

## 几何依据

参考文档为 `docs/Inspection_Portal_Architecture_Generic.docx`（物理布局、几何、网络带宽、安装方案）。

**几何以实验室测试台实测为准（2026-12-11 决定）**。实验室轨道、拱形门架和转向架小车是真实模型。实测来自同事的 3DGS 重建 `assets/source/projectroom/`，尺度已用吊顶板校验，误差约 0.1%。房间坐标与配准见 `config/lab_room.yaml`，门架坐标见 `config/portal.yaml`。文档与实测冲突时用实测，在 YAML 注释里保留文档值。未实测的参数按文档或标记占位，仍有冲突时问用户。

## 环境

- Windows 11，RTX 5080（16 GB）
- Isaac Sim 6.2 Windows 版，安装在 `E:\App\isaacsim`，环境变量 `ISAAC_SIM_DIR`
- 项目目录 `E:\work\portal_sim`
- 暂时不使用 ROS 2，数据直接写文件。Viewer 可通过本地后端读取文件和预览流。未来可能经局域网接 Ubuntu 边缘机 ROS 2，frame 和话题名按 ROS 习惯命名。
- PowerShell 运行脚本用 `& "$env:ISAAC_SIM_DIR\python.bat" <script>`。Python 用 pathlib，不写死路径分隔符。
- 带实时控制启动 GUI 用 `& "$env:ISAAC_SIM_DIR\isaac-sim.bat" --enable isaacsim.code_editor.python_server`。

## 工作规矩（必须遵守）

1. 交互模式只用来探索。通过 python_server（127.0.0.1:8226）在 GUI 调好的内容必须固化成 scripts/ 下的 standalone 脚本或 assets/ 下的 USD。
2. 所有实验必须可一键复现。随机种子、车速、缺陷注入参数写入每次运行的 manifest.json。
3. 先查 API 再写代码。Isaac Sim 6.x 传感器优先核对 `isaacsim.sensors.experimental.rtx`，旧的 `isaacsim.sensors.rtx` 已弃用。不确定时先用 Isaac Sim skills 或对应版本文档核实，避免套用 4.x/5.x 示例。
4. 从 config/portal.yaml、config/sensors.yaml 及对应专项配置读取几何和传感器参数，脚本中不写魔法数字。
5. 每个脚本跑完打印各路传感器帧数、时间戳范围和异常（黑帧、空点云、全零温度图等）。未采集时明确标记。
6. 不要把 python_server 的 host 改成 0.0.0.0。浏览器不得直连代码执行服务。

## 坐标系与单位

世界坐标等于门架坐标。+X 沿轨道行进，Y 横跨轨道，Z 向上，单位米。原点在门架截面与轨道中心线交点，轨面 z = 0。left 在 +Y，right 在 −Y。时间统一用 sim time（秒，float64），每路均有时间戳。

- `portal/rgb_top`
- `portal/lidar_left`、`portal/lidar_right`
- `portal/thermal_left`、`portal/thermal_right`
- `portal/acoustic_left`、`portal/acoustic_right`

## 几何（实验室实测，来源见 config/portal.yaml）

- 地面 z = −0.317 m。开放式转向架小车有 4 个红轮。横向 0.914 m，侧架长 0.610 m（与文档一致；旧值 0.587 是碰撞代理侧板），含车轮 0.760 m（轴距 + 2 × 踏面半径推得，实测 p1–p99 为 0.737）。车顶离轨面 0.266 m，踏面直径约 0.228 m（代理 0.234），轴距约 0.532 m（代理 0.533）。数值以 config/portal.yaml 和 config/cart_model.yaml 为准。
- 两轨中心距 0.807 m。可用轨道 2.38 m，小车中心可行程约 1.6 m。
- 拱形门架立柱内侧 y = +0.833 / −0.883 m，中心偏 −Y 2.5 cm。内宽 1.716 m，横梁底离轨面 1.084 m。内角 R 0.505 m 圆弧板，离轨面 0.81 m 以上收窄。
- 侧柱到最近钢轨中心线 0.430 / 0.480 m，外缘 0.392 / 0.442 m（文档 0.40–0.50 m）。实际侧向工作距离从传感器到最近车体表面计算。
- 顶部 RGB 镜头到车顶 0.669 m（文档 1.0–1.5 m，实验室达不到）。参数应可扫参。

## 门架布局

顶梁中央 RGB 朝下。每侧从上到下依次为 LiDAR、热像仪、声学相机，按原设备位置替换（2026-12-11）。左右安装高度独立，splat 近景读数精度 ±2–3 cm，见 config/sensors.yaml。

| 设备 | 原安装位 | +Y / −Y 离轨面高度 |
|---|---|---|
| LiDAR | Intel RealSense | 0.338 / 0.298 m |
| 热像 | FLIR AX8 | 0.173 / 0.193 m |
| 声学，朝车轮 | miniDSP UMA-16 | 0.093 / 0.093 m |

A70 和 64 通道阵列较大，按原高度直接替换会重叠。两侧声学阵列采用外伸支架沿 −X 上游错开 0.16 m，保留 `acoustic.bracket_offset_xyz` 参数。

## 传感器规格与仿真映射

### 2 × Ouster OS0-64

- 项目规格为 64 线，垂直 90°（±45°），水平 360°，512/1024/2048 可选，10 或 20 Hz，最近约 0.3 m。默认试用 1024 @ 10 Hz。
- 检查 `Ouster/OS0/OS0.usd` 与 `SUPPORTED_LIDAR_CONFIGS`。若只有 128 线，则隔行取 ring 到 64 线并记入 manifest。尝试 `aux_output_level="BASIC"`，核验逐点时间戳和 ring。
- 重点检查近场 0.3 m 以内车体丢点。两台面对面安装，结果注明仿真无法真实复现 crosstalk。

### 2 × FLIR A70 Image Streaming，95° 镜头

- 640×480，95°×74°，30 Hz，长波红外 7.5–14 µm，NETD < 60 mK，IFOV 2.9 mrad，16-bit 输出。
- 项目用普通相机的 semantic segmentation 和 config/temperatures.yaml 部件温度表生成伪热像。加入高斯模糊、基于 NETD 假设的高斯噪声和 16-bit 量化，记录模型参数。保存 float32 °C 矩阵 .npy 和伪彩色 PNG。
- 先用无畸变模型，真机标定后补广角畸变。检查近距离覆盖与对焦（项目参考最近对焦约 0.1 m）。

### 2 × 被动式声学相机，型号待定

- 预算每侧 64 麦克风，200 kHz，32-bit。被动接收并波束成形，禁止按主动超声测距建模。config/sensors.yaml 内阵列几何先用规则网格。
- 在仿真外合成。声源绑定车轮/轴承 prim，每帧读世界坐标，计算到每个麦克风的传播延迟和衰减，叠加正常或异常信号及背景噪声。
- 保存 64 通道波形和起始 sim time。用 delay-and-sum 生成近场声源定位图，验证异常车轮、反射与运动声源跟踪。未模拟反射时注明限制。

### 1 × 顶部 RGB

- 文档预算约 8 MP @ 30 FPS，Bayer8。仿真默认 3840×2160 @ 30 fps。C 口直接装在横梁底中央，镜头离轨面 0.935 m，到车顶 0.669 m。
- 车顶覆盖目标 ≥ 1.10 m（横跨）× 0.73 m（沿轨），已含 20% 余量。项目参考最小 FOV 78.9° × 57.2°。16:9 长边横跨轨道，受垂直约束，HFOV ≥ 88.3°。仿真先用 90°（VFOV 约 58.7°），真机标定后补畸变。
- 覆盖脚本按 `body_length_sweep` 0.149 / 0.10 / 0 m（对应工作距离 0.669 / 0.718 / 0.818 m）输出所需最小 FOV。

## 场景与资产

- **显示层**。从房间 3DGS 提取的小车 Gaussian 在 `assets/lab/projectroom_gs_cart_only.usdc`，挂在小车 Xform 下，仅用于外观显示，semantic 为 `display_cart`。挖空原车的房间为 `projectroom_gs_cart_removed.usdc`。
- **测试层**。没有 CAD，按 splat 拟合的网格参数在 config/cart_model.yaml。弓形侧架、中央横梁、含轮缘车轮、轴、轴承座、电子盒用于 LiDAR、语义和实例真值、伪热像、声源、缺陷和包络。与 splat 轮廓 IoU 平均 0.88。真实侧架为开口三角桁架，网格为实心板。splat 车轮底部部分深色踏面留在房间中。
- 每次过车用同一 sim time 计划跑两遍。显示遍输出 RGB，测试遍输出其他观测。当前 RGB 不随网格变形。未来可删除对应 Gaussian 模拟缺失。网格 semantic 为 body、wheel、axle、bearing、rail。
- 小车用 kinematic 匀速穿过，初始 0.5 m/s，不做动力学仿真。建模门架、侧柱与顶梁以检查遮挡和包络。
- 用 `& "$env:ISAAC_SIM_DIR\python.bat" scripts\scene.py` 生成 assets/portal_scene.usd。加 --rebuild-gs 强制重新生成 splat，加 --no-preview 跳过预览。assets/portal_scene.json 记录配置哈希、版本、间隙报告和预览检查。
- scripts/gs_edit.py 输出至 assets/lab/，不改源文件。旁边 JSON 记录源 sha256 和选择参数，配置变化自动重新生成。
- `/World/Environment` 依据 config/lab_room.yaml 的 registration 平移房间 splat，包含 ReferenceCameras。`/World/Cart` 改 translate x 移动，子节点 test 和 display。
- `/World/Portal/sensors/<name>` 属性 `portal_sim:frame_id` 记录 frame。body 为外壳占位，rgb_top 与 thermal 另有朝 body +X 的 camera。
- `/World` 的 render_pass 变体包括 display（房间 splat + splat 车）、test（网格门架、轨道、地面、外壳、网格车和简化房间）、overlay（全部显示，仅 GUI 配准检查）。
- `/World/Room` 使用 portal.yaml 的 room_box，含四墙、天花板和顶灯，为测试遍提供背景。display 遍隐藏。
- `/World/Presentation/camera` 为演示相机，预设来自 config/presentation.yaml，位姿逻辑见 scripts/presentation.py。preview/scene/ 保存各遍 rgb_top、热像和演示预览，检查黑帧和缺失类别。

## 安装几何验证

计算外轮廓加可配置运动容差的 swept envelope。检查所有传感器和支架包围盒，逐个输出最小间隙和到车体最近表面的实际工作距离。外壳占位、运动容差未定时标记初步结果。

## 数据格式

每次过车一个文件夹。以下为既有数据约定，Viewer 扩展见架构文档。

```text
runs/pass_XXXX/
  manifest.json
  rgb/
  lidar_left/       lidar_right/
  thermal_left/     thermal_right/
  acoustic_left/    acoustic_right/
  labels.json
  truth/
```

- manifest.json 保存车速、随机种子、缺陷注入、传感器和几何参数、Isaac Sim 版本。RGB PNG 用 sim time 命名。LiDAR .npy 含 x, y, z, intensity, ring, t。热像 .npy 温度矩阵和伪彩 PNG。
- 声学 waveform.npy 为通道 × 采样、float32 Pa。meta.json 保存起始时间、采样率、麦克风坐标。labels.json 记录缺陷类型、部件、位置、时间。truth/ 内 cart_trajectory.csv（t, cart_x）、sound_sources.npz（各声源逐帧世界坐标）。

## Isaac Sim 6.2 既往经验

2026-12-11 曾按要求仅保留 scene.py 相关内容，旧采集、实时仿真和查看工具已删除。新版 Viewer 和 Fusion Lab 已纳入目标，需按阶段重新实现。以下是项目既往观察，需在实际环境复验。

- USD 需要 startTimeCode < endTimeCode，否则时间轴单帧循环，LiDAR 不出数据。scene.py 已设置。
- RTX LiDAR 用 Writer 收 GenericModelOutput，使用 simulation_app.update() 推进。rep.orchestrator.step(delta_time=dt) 下 writer 曾无输出，之后每次 update() 曾推进 2 个 dt。
- 无 writer 的进程中，相机 annotator 曾只在 orchestrator.step 下出数据。挂 LiDAR writer 后 update() 也可取相机数据。
- LiDAR 时钟不随时间轴复位。多次运行不回绕，保存每次起点并减去。Viewer 的 Reset 应创建新运行上下文。
- OS0 资产 nearRangeM 默认 0.5，minDistBetweenEchosM 默认 0.4，后者也会截断近距离点。项目在 sensors.yaml 的 sim_attribute_overrides 中均改为 0.3。
- 仰角低于 −26° 的 11/64 条激光线没有回波，原因未明。
- 同一进程逐帧切换 display/test 曾每帧约 0.7 s，splat 加载不及且 LiDAR 扫到 splat 房间。应分两次扫描或独立进程。切换遍或视角后先预热几十次渲染，等 display_cart 出现再取图。

## 同步测试与缺陷注入

每路注入固定偏移、随机抖动和慢漂移。报告注入误差与校正残差曲线，后续同图对比真机 PTP / 触发。批量随机化缺陷类型、左右侧、位置、车速和光照。

| 缺陷 | 生成方法 |
|---|---|
| 轴承过热 | 提升 bearing 温度 |
| 部件缺失或变形 | 修改网格影响 LiDAR，RGB 需另改 splat 或外观 |
| 车轮或轴承异响 | 指定声源切换异常信号 |

## 告警输出（下游 Agent 的输入）

```json
{
  "pass_id": "pass_0001",
  "cart_id": "SIM-0001",
  "timestamp": 1.245,
  "defects": [
    {"type": "bearing_overheat", "component": "bearing", "location": "axle_1_left",
     "confidence": 0.91, "evidence": ["thermal_left", "lidar_left"]}
  ]
}
```

仅为接口示例。证据列出实际参与判断的设备，正常过车的 defects 为空数组。

## 待定事项

- [x] 轨距 0.807 m、车高 0.266 m
- [x] 旧设备位安装高度与声学阵列 −X 偏移 0.16 m
- [ ] RGB 镜头型号与畸变参数
- [ ] 声学相机型号与阵列几何
- [ ] OS0 10 或 20 Hz 及水平分辨率
- [ ] 正常与过热温度表
- [ ] 通过包络运动容差

## Project Memory

每次开发结束更新 docs/FUSION_STATE.md，记录已完成内容、决策依据、修改路径、实际命令与结果、未验证项、风险和下一步。架构发生变化时同步更新 docs/SENSOR_FUSION.md。分别标注样例、回放、仿真和实机验证。不要把规划或静态界面写成已验证能力。
