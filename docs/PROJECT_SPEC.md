# Rail Cart Inspection Portal — Multi-Sensor Fusion Simulation & Visualization Platform

## 项目目标

在 Isaac Sim 6.2 中复现实验室轨道小车检测门架。以 **Web Viewer** 为主要操作入口，以 **Fusion Lab** 为多传感器融合实验工作区。让使用者能跟随一次小车过门过程，查看原始观测、选择传感器组合、对比融合结果、定位异常部件并追溯告警证据。

固定实验台共有 **9 台传感器、4 种模态**，即 2 × LiDAR、2 × 热像、2 × 被动声学相机、3 × RGB（顶部、左侧、右侧）。演示相机独立，不计入九路。仿真先行，真机正在采购。未来真机沿用相同的配置结构、坐标约定、处理算法和可视化模块，按实物更新标定。

## 当前架构决定（V4 · 2026-12-11）

**Single Pass = 一次过车、一个 Isaac Sim 进程、一个 USD Stage、一条连续时间轴。** 实验室背景保留挖空原车的 3DGS，唯一运动主体是高保真、可分件的 Mesh 小车。RGB、演示相机、双 LiDAR、热像生成和声源轨迹共享这一辆车。不同相机和扫描器仍可有独立 render product 和采样频率。禁止为补齐传感器重复跑车、逐帧切换场景或拼接不同运行冒充同步数据。

目标是在常用演示视角和顶部 RGB 下尽量匹配原车外观，保留真实几何和可编辑部件。逐像素一致不作为承诺。先完成环境清理和车体几何，再做材质与多视角验收。当前为设计决定，具体进度见状态文件。

本文保留决策及测量依据；实际运行参数由仓库 YAML 提供。发现配置和记录不一致时先核对来源。更新硬件参数时同步相关配置和依据；进度变化只记录在 [FUSION_STATE.md](FUSION_STATE.md)。各文档分工见 [AGENTS.md](../AGENTS.md)。

## 最终产出

1. **可复现场景**。对齐实验室实测几何、采购型号与实际标定，提供可配置的速度、随机种子、安装姿态、采样率和缺陷场景。
2. **Interactive Web Viewer**。查看 Headless Isaac Sim 演示画面，切换总览、轨旁、门架近景和跟随小车视角。支持启动、暂停、继续、重置、调速、录制、按时间轴回放和逐帧检查。清晰区分 Live、Replay 与离线分析。
3. **Sensors**。查看九路原始输出、标定、FOV、型号、实际帧率、时间、数据吞吐、丢帧和异常。支持 RGB、交互点云、热图、温度读数、波形、频谱、声源图。
4. **Fusion Lab**。从配置发现九路输入，动态勾选传感器，分别设置算法和显示层。在同一过车、同一时刻做 A/B 对比，查看双 LiDAR、RGB 着色、温度映射、声源定位和部件级联合证据。保存、复现和导出实验配置与结果。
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
- Viewer 的 Live 与 Replay 共用单次采集数据契约。切换视角只改演示相机。Fusion Lab 切换算法时复用原始记录，不重跑场景。异步生成的热像和声音要标明采集时间与就绪状态。显存紧张时先降预览负载，报告实际性能，不自动切回双遍。

## 几何依据

**几何以实验室测试台实测为准（2026-12-11 决定）**。实验室轨道、拱形门架和转向架小车是真实模型。实测来自同事的 3DGS 重建 `assets/environments/projectroom/scan/`，尺度已用吊顶板校验，误差约 0.1%。房间坐标与配准见 `config/scene/lab_room.yaml`，门架坐标见 `config/scene/portal.yaml`。原始参考文档（物理布局、网络带宽、安装方案）从未纳入版本控制，2026-12-17 用户确认不再引用；一切几何以实测与 YAML 中的注释来源为准。未实测的参数标记占位，有冲突时问用户。

## 环境

- Windows 11，RTX 5080（16 GB）。后期要支持多平台（用户 2026-12-22）：平台相关的代码集中在一处，配置里不写平台专有参数；依赖不靠每台电脑手工安装
- Isaac Sim 6.2 Windows 版，安装在 `E:\App\isaacsim`，环境变量 `ISAAC_SIM_DIR`
- 项目目录 `E:\work\portal_sim`
- 暂时不使用 ROS 2，数据直接写文件。Viewer 可通过本地后端读取文件和预览流。未来可能经局域网接 Ubuntu 边缘机 ROS 2，frame 和话题名按 ROS 习惯命名。
- PowerShell 运行脚本用 `& "$env:ISAAC_SIM_DIR\python.bat" <script>`。Python 用 pathlib，不写死路径分隔符。
- 带实时控制启动 GUI 用 `& "$env:ISAAC_SIM_DIR\isaac-sim.bat" --enable isaacsim.code_editor.python_server`。

### 目标部署计算平台（用户决定 2026-12-14）

- 融合部署目标为 **NVIDIA Jetson AGX Orin** 和 **NVIDIA Jetson Thor**。目前尚无实物。
- 当前性能数字（每圈处理时间、时延、RTF 等）均在开发台式机 GPU（RTX 5080）上测得，只作为估计，不得当作目标平台指标呈现。实物到货后须在真实 Orin/Thor 上重新测量。两款平台的核心数、算力、频率等规格未在本项目中核实，文档不引用。
- 由此产生的约束：
  1. **ARM CPU，单核性能低于台式机**（具体差距未验证）。逐点、逐体素的融合阶段（预处理、背景扣除、配准、累积、投影着色）须能在 GPU 上运行。
  2. **CPU/GPU 共享内存**。设计数据流时以减少不必要的拷贝和常驻副本为目标，并按共享内存预算评估显存/内存占用。
  3. **Orin 与 Thor 的 JetPack/CUDA 版本不同**。计算后端（CPU NumPy 或 GPU）须由配置选择，同一份融合代码在两种后端下运行，结果一致性由测试保证。当前融合代码默认全部为 CPU NumPy；`config/fusion/fusion.yaml` `compute.backend: gpu` 时仅第 4 阶段配准有 NVIDIA Warp GPU 核，结果与 NumPy 逐位一致，其余阶段仍在 CPU（见 SENSOR_FUSION.md “Compute backend per stage”，2026-12-14）。

## 工作规矩（必须遵守）

1. 交互模式只用来探索。通过 python_server（127.0.0.1:8226）在 GUI 调好的内容必须固化成 sim/、tools/ 等目录下的 standalone 脚本（见 PROJECT_STRUCTURE.md）或 assets/ 下的 USD。
2. 所有实验必须可一键复现。随机种子、车速、缺陷注入参数写入每次运行的 manifest.json。
3. 先查 API 再写代码。Isaac Sim 6.x 传感器优先核对 `isaacsim.sensors.experimental.rtx`，旧的 `isaacsim.sensors.rtx` 已弃用。不确定时先用 Isaac Sim skills 或对应版本文档核实，避免套用 4.x/5.x 示例。
4. 从 config/scene/portal.yaml、config/sensors/sensors.yaml 及对应专项配置读取几何和传感器参数，脚本中不写魔法数字。
5. 每个脚本跑完打印各路传感器帧数、时间戳范围和异常（黑帧、空点云、全零温度图等）。未采集时明确标记。
6. 不要把 python_server 的 host 改成 0.0.0.0。浏览器不得直连代码执行服务。

## 坐标系与单位

世界坐标等于门架坐标。+X 沿轨道，Y 横跨轨道，Z 向上，单位米。小车沿 −X 行进（2026-12-16 用户确认真实行进方向；`capture.pass` x_start 0.8 → x_end −0.8，车体朝向不变）；此前的录制为沿 +X。原点在门架截面与轨道中心线交点，轨面 z = 0。left 在 +Y，right 在 −Y。时间统一用 sim time（秒，float64），每路均有时间戳。

- `portal/rgb_top`、`portal/rgb_left`、`portal/rgb_right`
- `portal/lidar_left`、`portal/lidar_right`
- `portal/thermal_left`、`portal/thermal_right`
- `portal/acoustic_left`、`portal/acoustic_right`

## 几何（实验室实测，来源见 config/scene/portal.yaml）

- 地面 z = −0.317 m。开放式转向架小车有 4 个红轮。横向 0.914 m，车架长 0.587 m（文档 0.610），含车轮 0.737 m。车顶离轨面 0.266 m，轮径约 0.234 m，轴距约 0.533 m。
- 两轨中心距 0.807 m。可用轨道 2.38 m，小车中心可行程约 1.6 m。
- 拱形门架立柱内侧 y = +0.833 / −0.883 m，中心偏 −Y 2.5 cm。内宽 1.716 m，横梁底离轨面 1.084 m。内角 R 0.505 m 圆弧板，离轨面 0.81 m 以上收窄。
- 侧柱到最近钢轨中心线 0.430 / 0.480 m，外缘 0.392 / 0.442 m（文档 0.40–0.50 m）。实际侧向工作距离从传感器到最近车体表面计算。
- 顶部 RGB 镜头到车顶 0.669 m（文档 1.0–1.5 m，实验室达不到）。参数应可扫参。

## 门架布局

顶梁中央 RGB 朝下。每侧从上到下依次为 LiDAR、热像仪、声学相机，按原设备位置替换（2026-12-11）。左右安装高度独立，splat 近景读数精度 ±2–3 cm，见 config/sensors/sensors.yaml。

| 设备 | 原安装位 | +Y / −Y 离轨面高度 |
|---|---|---|
| LiDAR | Intel RealSense | 0.338 / 0.298 m |
| 热像 | FLIR AX8 | 0.173 / 0.193 m |
| 声学，朝车轮 | miniDSP UMA-16 | 0.093 / 0.093 m |

A70 和 64 通道阵列较大，按原高度直接替换会重叠。两侧声学阵列采用外伸支架沿 −X 上游错开 0.16 m，保留 `acoustic.bracket_offset_xyz` 参数。

## 传感器规格与仿真映射

### 2 × Ouster OS0-64

- **2026-12-11 用户决定：采购 REV8，最近距离配置为 0.0 m**（规格表 REV8 v4.0：0.0 / 0.3 可选，出厂默认 0.5，须改配置）。REV7（v3.0）最近距离固定 0.5 m：仿真中车过门架时侧架与车身落入盲区，只剩车轮，因此不采用。
- 项目规格为 64 线，垂直 90°（±45°），水平 360°。采用 1024 @ 10 Hz（REV8 另有 512/2048/4096 与 5–40 Hz）。REV8 测距精度 1σ 0.25–1.5 cm、准确度 ±1.25 cm（Lambertian，>1 m）。
- 检查 `Ouster/OS0/OS0.usd` 与 `SUPPORTED_LIDAR_CONFIGS`。若只有 128 线，则隔行取 ring 到 64 线并记入 manifest。尝试 `aux_output_level="BASIC"`，核验逐点时间戳和 ring。
- 重点检查近场 0.3 m 以内车体丢点。两台面对面安装，结果注明仿真无法真实复现 crosstalk。

### 2 × FLIR A70 Image Streaming，95° 镜头

- 640×480，95°×74°，30 Hz，长波红外 7.5–14 µm，NETD < 60 mK，IFOV 2.9 mrad，16-bit 输出。
- 项目用普通相机的 semantic segmentation 和 config/sensors/temperatures.yaml 部件温度表生成伪热像。加入高斯模糊、基于 NETD 假设的高斯噪声和 16-bit 量化，记录模型参数。保存 float32 °C 矩阵 .npy 和伪彩色 PNG。
- 先用无畸变模型，真机标定后补广角畸变。检查近距离覆盖与对焦（项目参考最近对焦约 0.1 m）。
- **M3 用户决定（2026-12-14）**：
  - D1 型号定为 FLIR A70 95° 镜头；视场按规格 95° × 74°，用 OpenCV pinhole 畸变系数实现（非纯针孔；k1 由规格视场推出，fx 341.5 px），真机标定后替换。
  - D2 新建 config/sensors/temperatures.yaml，环境 20 °C；部件正常温度、发射率、过热温差全部为 **占位值 [PLACEHOLDER, to be confirmed by user]**，待用户确认。
  - D3 录制为 16 位 PNG，0.01 K/LSB（无损）。
  - D4 采集时合成；instance 掩码存入 truth/，可用新温度表离线重新合成。
  - D5 暂不模拟测辐射热计时间常数。
  - D6 live 预览 15 Hz、iron 调色板、固定温度范围（配置）。
  - D7 用 RTX 多 tick（30 Hz）实现，先做 0.5 天验证；失败则回退到每次更新渲染；RGB 迁移以后再评估。
  - D8 热点到部件的关联可使用配置中的标称部件位置（来自小车设计值，非真值）。
  - D9 故障场景 hot_bearing、hot_wheel，左右与轴随机，每批 10 遍。另加 2 遍无故障（虚警基线，协调者 2026-12-14，T6）；每遍独立运行期种子并记录。

### 2 × 被动式声学相机，型号待定

- 预算每侧 64 麦克风，200 kHz，32-bit。被动接收并波束成形，禁止按主动超声测距建模。config/sensors/sensors.yaml 内阵列几何先用规则网格。
- 转换器 200 kHz，设备端 4 倍抽取，交付与录制 50 kHz（[CHOICE 2026-12-21]，`acoustic.yaml decimation`；阵元间距 0.02 m 的可用频段约到 8.6 kHz）。型号确定后按实际交付采样率改。
- 在渲染外合成（`synth/acoustic.py`）。声源位于小车模型的车轮/轴承处，按本遍的计划运动求世界坐标，计算到每个麦克风的传播延迟和衰减，叠加正常或异常信号及背景噪声。当前为自由场直达声，无反射、遮挡和指向性；声级是占位值（`config/sensors/sounds.yaml`）。
- 保存 64 通道波形和起始 sim time。用 delay-and-sum 生成近场声源定位图，验证异常车轮、反射与运动声源跟踪。未模拟反射时注明限制。

### 3 × RGB（顶部、左侧、右侧）

- **相机（硬件决定：用户 2026-12-14 选定，三台相同）**：Basler ace 2 R a2A2448-23gcBAS，Sony IMX547 全局快门，1/1.8 英寸，2448 × 2048（5 MP，约 1.2:1），满分辨率最高 23 fps，GigE。像素 2.74 µm 为 IMX547 公开规格，尚未与 Basler 数据手册核对（配置标注 [ASSUMED, verify datasheet]）；传感器约 6.71 × 5.61 mm。
- **镜头（用户 2026-12-14：推荐焦距，型号待定）**：C 口、适配 ≥ 1/1.8 英寸（像圈 ≥ 9 mm，无暗角）；顶部约 3.5 mm，侧面 4 mm。FOV 由焦距与传感器尺寸推出（顶部 87.6° × 77.4°，侧面 80.0° × 70.1°）。畸变按 OpenCV pinhole 系数（k1, k2, p1, p2, k3）配置，默认全零 = 理想针孔，镜头选型标定后填写。
- 采集：dataset 为满分辨率 2448 × 2048 @ **20 Hz**；live 为 2×2 合并 1224 × 1024 @ **20 Hz**（同一视场、1/4 像素量，减轻查看器与仿真负担）。**帧率 20 Hz（[USER 2026-12-19]，此前 23 Hz）**：23 fps 只是传感器硬件上限，20 Hz 既在上限之内，又整除 60 Hz 时间线与 10 Hz LiDAR，符合真机外触发习惯，并让三台相机可以走 RTX 多 tick（`sensors.rgb.render_mode: rtx_multitick`，整遍实测 RTF +37 %、画面与融合告警无变化）。分辨率与帧率按 profile、按相机在 config/sensors/sensors.yaml 配置，校验与传感器宽高比一致、不超过传感器分辨率与 23 fps；多 tick 模式下还校验帧率整除 `capture.timeline.updates_hz`。C 口直接装在横梁底中央，镜头离轨面 0.935 m，到车顶 0.669 m。
- 车顶覆盖目标 ≥ 1.10 m（横跨）× 0.73 m（沿轨），已含 20% 余量。3.5 mm 镜头在 0.669 m 处覆盖 1.282 × 1.073 m（长边横跨轨道），余量 +0.18 m（+17 %）/ +0.34 m（+47 %）。
- 覆盖脚本按 `body_length_sweep` 0.149 / 0.10 / 0 m（对应工作距离 0.669 / 0.718 / 0.818 m）输出所需最小 FOV。

## 相机数据的两条流（用户决定 2026-12-18）

> 系统采集与主存储流用**高码率 Video**（或 RTSP 视频流），但**触发缺陷抓拍（Trigger）以及送入
> 训练/归档的样本必须用无损或近无损 Picture（PNG / 高质量 JPG）**。

适用于五台portal相机（3 RGB + 2 热像）与机器狗云台。两类数据各司其职，互不替代：

| | 用途 | 格式 | 覆盖范围 |
|---|---|---|---|
| **主存储流** | 连续记录现场发生了什么；给人看、可回放 | 高码率 H.264 MP4 | **全程**：过车 + 机器狗任务直到结束 |
| **抓拍样本** | 缺陷触发时的证据、送训练与归档 | 无损 PNG / PNG16 / 高质量 JPG | 触发时刻与过车窗口 |

约束，不得违反：

- **热像的 16 位辐射数据永远是 PNG16**（0.01 K/LSB，见上 D3）。H.264 是 8 位的，编成视频就不再是
  测量数据。热像可以**另出**一份调色板 MP4 供观看，那是预览，不是数据。
- **颜色 / 热像精度评估与 RGB→LiDAR 着色只读无损图**，不读视频帧；有损压缩会污染这些指标。
- 机器狗在巡检点拍的 RGB（1080p，[USER 2026-12-20] 由 4K 下调，4K 云台按 30 Hz tick 渲染使 live mission
  过慢）与辐射热像本身就是触发抓拍，保持无损。
- 编码在工作线程上做（实测 2448×2048 每帧约 30 ms、47.6 kB），不得阻塞采集循环。
  实测对照：同一帧 PNG 10.17 MB、MP4 47.6 kB，整段任务 3 路 RGB 由 87 GB 降到 0.41 GB。

### 目标真机链路（用户 2026-12-18）

硬件到货后的部署形态：**Jetson Orin 做采集，Jetson Thor 做推理**。

```
真机：  5 路相机 ──► Orin（采集 / 硬件编码 / 打时间戳）──网络──► Thor（推理）
仿真：  Isaac RTX ──► 本项目的采集链路 ───────────────────────► fusion/
```

**仿真器扮演的是 Orin 的角色，不是 Thor 的角色**：它产出相机数据供下游推理，所以它的输出格式、
时间戳与每帧元数据要向 Orin 将来的输出看齐（用户决定 2026-12-18）。这样 Thor 上的推理代码可以先用
仿真数据开发与验证，真机到货后换数据源即可，而不必重录一批数据。

**DeepStream：真机链路上很可能要用，仿真器现在不用。** 理由记在这里，免得反复讨论：

- DeepStream 的核心价值是 nvinfer（TensorRT 推理）、多路批处理与帧不出显存的零拷贝管线，
  这些属于 **Thor** 那一端。
- 仿真器这一端只需要**编码出口**，已经由系统自带的 H.264 编码器覆盖（Windows，走显卡，实测 1224×1024 每帧 2.7 ms）；
  入口没有解码这一步——帧来自 RTX 渲染，本来就在 GPU 上。
- 本项目的检测跑在 **LiDAR 体素与热像辐射数据**上，不在 RGB 视频帧上；视频按上面的规则是主存储流，
  不进融合。所以 DeepStream 最值钱的那部分在仿真器里用不上。
- 性能瓶颈是 RTX 渲染与物理仿真，不是编码（实测 RTF 约 0.2，编码每墙钟秒仅需 0.05 s）。

**什么时候重新评估**：要在 RGB 视频上跑实时目标检测（例如训练好的 YOLO 上线推理）、
要接多路真实相机的 RTSP 流、或要把推理部署到 Jetson 上时。

## 场景与资产

### 场景组合

- **保留静态实验室**。从 `assets/environments/projectroom/derived/gs_cart_removed.usdc` 派生可复现背景。检查原停车位置残留的深色踏面、阴影和漂浮点。房间几何和传感器外壳只用于 LiDAR、物理碰撞和间隙检查，对相机隐藏（`primvars:hideForCamera`，列表在 scene.yaml `camera_hidden_paths`）；画面中的钢轨和门架由 GS 显示。背景只清理旧传感器 Gaussian（2026-12-11 用户决定）。**LiDAR 不使用 GS 回波**（2026-12-11 用户选方案 1）：GS 对 RTX LiDAR 可见，但同一光束逐圈深度随机跳动（静止场景 |dr| 中位 3.3 cm、p90 54 cm），且无法只对 LiDAR 隐藏。采集时把打在 GS 上的回波沿原光线对房间 mesh、外壳和小车重新求交。保留原始采集和选择参数。
- **房间统一 mesh**（[USER 2026-12-18]）。房间以**一份**提交的 mesh 进入场景：`assets/environments/projectroom/room_unified.usdc`（`/World/RoomUnified`，lab_room.yaml `room_unified`），同时承担 LiDAR 反射面、机器狗碰撞体与门架间隙几何三个角色。此前是两份按不同参数从清理后 GS 程序化生成的 mesh（LiDAR 代理 + 碰撞 mesh），钢轨与门架另有各自的实测子树；现在钢轨与门架是这一份资产里的具名网格，凡需区分之处（LiDAR 命中分类、热像发射率、净空表）都通过 `room_unified.groups` 指名。实测特性：机器狗通道地面为单一平面（峰峰 0.0 mm），巡检点净空 0.758 / 0.760 m（旧碰撞 mesh 为 0.655 / 0.662 m）。**资产没有天花板**（用户故意删除），因此仰角约 +16° 以上的射线无回波（OS0 4096 线实测命中率 82.8 % / 74.7 %，旧代理因有兜底外壳为 100 %）；房顶不是观测对象，用户确认接受。`portal.ground_z = -0.317` 与资产地面 -0.3101 相差 6.9 mm，用户接受不作补偿。
- **唯一小车**。2026-12-11 定型并冻结为 `assets/subjects/rail_cart/rail_cart.usd`（portal.yaml `cart.asset`），场景直接引用、构建时不再生成。改车时编辑 config/subjects/cart_model.yaml 或 sim/scene_builder/cart/ 下的生成模块（2026-12-20 起为 geometry_refine / materials / splat_baker / uv_atlas，refinement.py 仅做再导出）后运行 `scene.py --rebuild-cart` 覆盖该资产；缺陷用每次运行的 USD override 叠加，不改冻结资产。以 config/subjects/cart_model.yaml 和既有网格为起点，使用 body、wheel、axle、bearing 标签，轨道为 rail。生成外观、检测、伪热像、声源、部件真值和包络时共用同一组变换及部件 ID。原车 `assets/environments/projectroom/derived/gs_cart_only.usdc` 仅供离线参考，禁止挂入正式采集场景。
- **外观复刻**。历史平均轮廓 IoU 约 0.88，不能代表材质相似度。优先把实心侧架改成开口三角桁架，补齐轮缘、深色踏面、车轴、轴承座、横梁和电子盒。保持实测轮径、轴距、车宽和车高。采用多视角参考投影、UV 贴图和 PBR 材质，还原红色轮漆、金属、橡胶与磨损，避免把固定阴影、高光或背景烘焙进基础色。
- **外观验收**。固定内外参、车位、曝光、裁剪范围，比较顶部、左右、斜前后和近景。保留未参与贴图的验证视角。输出参考、渲染、轮廓差异、颜色误差和遮挡说明。缺失的踏面用实物照片或测量补充。原 3DGS 缺口不应复制到结构件。细则见架构文档第 3 节。

### 运行与资源
- 小车用 kinematic 匀速穿过，初始 0.5 m/s，不做动力学仿真。建模门架、侧柱与顶梁以检查遮挡和包络。
- 用 `& "$env:ISAAC_SIM_DIR\python.bat" sim\scene.py` 生成 assets/portal_scene.usd。加 --rebuild-gs 强制重新生成 splat，加 --rebuild-cart 按 cart_model.yaml 重新生成并覆盖冻结小车，加 --no-preview 跳过预览。assets/portal_scene.json 记录配置哈希、版本、间隙报告和预览检查。
- sim/scene_builder/environment/gaussians.py 输出至 assets/environments/，不改源文件。旁边 JSON 记录源 sha256 和选择参数，配置变化自动重新生成。
- `/World/Environment` 按 config/scene/lab_room.yaml 的 registration 放置静态房间并保留 ReferenceCameras。`/World/Cart` 改 translate x 移动。优先复用原 test 网格子树，旧 display 小车不激活。保留旧路径映射，避免破坏部件绑定。
- `/World/Portal/sensors/<name>` 属性 `portal_sim:frame_id` 记录 frame。body 为外壳占位，RGB 与 thermal 另有朝 body +X 的 camera。
- 旧 render_pass 仅用于历史资产兼容。构建时一次选定混合场景，不使用 overlay 采集。原 `/World/Room` 的 room_box 可用于离线对照或必要的局部补洞，避免与 3DGS 整屋叠放。不得假定 3DGS 对 LiDAR 不可见。
- `/World/Presentation/camera` 读取 config/ui/presentation.yaml 和 sim/scene_builder/presentation_camera.py。preview/final_scene/ 输出同一场景的 RGB、热像检查及演示预览。检查黑帧、类别、背景残影和两侧点云。

## 安装几何验证

计算外轮廓加可配置运动容差的 swept envelope。检查所有传感器和支架包围盒，逐个输出最小间隙和到车体最近表面的实际工作距离。外壳占位、运动容差未定时标记初步结果。

## 数据格式

每次过车一个文件夹。以下为既有数据约定，Viewer 扩展见架构文档。

```text
runs/pass_XXXX/
  manifest.json
  rgb_top/         rgb_left/         rgb_right/
  lidar_left/       lidar_right/
  thermal_left/     thermal_right/
  acoustic_left/    acoustic_right/
  labels.json
  truth/
```

- manifest.json 保存车速、随机种子、缺陷注入、传感器和几何参数、Isaac Sim 版本。RGB PNG 用 sim time 命名。LiDAR .npy 含 x, y, z, intensity, ring, t。热像 .npy 温度矩阵和伪彩 PNG。
- 声学 waveform.npy 为通道 × 采样、float32 Pa，每侧每遍约 82 MB。meta.json 保存采样率、麦克风坐标和每个 0.1 s 块的起止时间。labels.json 记录缺陷类型、部件、位置、时间。truth/ 内 cart_trajectory.csv（t, cart_x）、sound_sources.npz（各声源逐帧世界坐标）、注入的异响清单。

## Isaac Sim 6.2 既往经验

2026-12-11 曾按要求仅保留 scene.py 相关内容，旧采集、实时仿真和查看工具已删除。此后采集（M1–M3）、实时仿真和查看器（V1）已按阶段重新实现，现状见 [FUSION_STATE.md](FUSION_STATE.md)。以下是项目既往观察，需在实际环境复验。

- USD 需要 startTimeCode < endTimeCode，否则时间轴单帧循环，LiDAR 不出数据。scene.py 已设置。
- RTX LiDAR 用 Writer 收 GenericModelOutput，使用 simulation_app.update() 推进。rep.orchestrator.step(delta_time=dt) 下 writer 曾无输出，之后每次 update() 曾推进 2 个 dt。
- 无 writer 的进程中，相机 annotator 曾只在 orchestrator.step 下出数据。挂 LiDAR writer 后 update() 也可取相机数据。
- LiDAR 时钟不随时间轴复位。多次运行不回绕，保存每次起点并减去。Viewer 的 Reset 应创建新运行上下文。
- OS0 资产 nearRangeM 默认 0.5，minDistBetweenEchosM 默认 0.4，后者也会截断近距离点。项目在 sensors.yaml 的 sim_attribute_overrides 中均改为 0.3。
- 仰角低于 −26° 的 11/64 条激光线没有回波，原因未明。
- 旧版逐帧切换曾耗时约 0.7 s/帧并引入背景回波。新版固定场景，在采集前检查静态背景加载稳定、相机有效、网格部件和 LiDAR writer 正常。不可再等待旧的 display_cart 标签。用空轨与移动小车检查近场遮挡，必要时修正背景裁剪并重验。

## 同步测试与缺陷注入

每路注入固定偏移、随机抖动和慢漂移。报告注入误差与校正残差曲线，后续同图对比真机 PTP / 触发。批量随机化缺陷类型、左右侧、位置、车速和光照。

| 缺陷 | 生成方法 |
|---|---|
| 轴承过热 | 提升 bearing 温度 |
| 部件缺失或变形 | 修改唯一 Mesh 部件，核对 RGB、LiDAR 与语义的一致变化。同步更新附着声源和温度映射，按可见性判定证据 |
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
- [x] RGB 相机：Basler ace 2 R a2A2448-23gcBAS（2026-12-14，像素尺寸待数据手册核对）
- [ ] RGB 镜头型号与畸变参数（焦距已定：顶部 3.5 mm、侧面 4 mm）
- [ ] 声学相机型号与阵列几何
- [x] OS0：REV8，1024 @ 10 Hz，最近距离 0.0 m（2026-12-11）
- [x] 实时含义：融合须跟上数据，每圈在一个扫描周期内出结果；仿真可慢于实时（方案 A，2026-12-11）
- [ ] 正常与过热温度表（config/sensors/temperatures.yaml 已建，数值均为占位值，待用户确认）
- [ ] 通过包络运动容差

### 侧面 RGB 扩展（用户决定 2026-12-14）

左右立柱内侧新增 rgb_left / rgb_right，朝向车轮与侧架，共九台仪器。与 rgb_top 共用 RGB 类型参数、曝光和采集 profiles；侧面通过 `rgb.side_mount` 配置独立左右高度和 X 偏移。X = +0.16 m、Z = 0.133 m；镜头 Y = +0.684 / −0.734 m，朝 −Y / +Y，均可配置。用户 2026-12-14 接受该临时安装位置；不能作为已确认硬件尺寸。声学阵列仍沿 −X 偏移 0.16 m。

侧面由单帧 136° 改为 4 mm 镜头扫描通过的小车（用户 2026-12-14）：每帧覆盖车轮与侧架全高，整侧在过车中覆盖。2026-12-14 复核临时安装位置（无需改动，待用户确认）：左侧侧架面 0.227 m 处每帧 0.381 m（沿轨）× 0.319 m（高），z −0.026…0.292 m，覆盖轨面到车顶 0…0.266 m，上下各余 26 mm；车轮外侧面 0.246 m 处 0.412 × 0.344 m，覆盖轮缘 −0.012…0.240 m，一个完整车轮（Ø 0.252 m）可在一帧内；右侧距离 0.277 / 0.296 m，余量更大。两轴距 0.532 m 大于单帧沿轨覆盖，故按扫描覆盖；过车起止处车头/车尾完全在视场外（最小余量：右侧车轮面结束端 12 mm）。实物畸变、遮挡与对焦仍需标定。

三台 RGB 的 Dataset profile 为 2448 × 2048、Live 为 1224 × 1024（2×2 合并），均 **20 Hz**（分辨率为 Basler 选型，用户 2026-12-14；帧率 23 → 20 Hz 为 [USER 2026-12-19]，见上文采集说明；此前 1080p/30 Hz 与 4K 参考作废）。分辨率按 profile、按相机在 config/sensors/sensors.yaml 配置（宽高为正偶数、与传感器宽高比一致、不超过传感器分辨率，帧率不超过 23 fps），内参由焦距、传感器尺寸与分辨率推出，生效值写入 manifest。

无模糊曝光上限（1 px 运动，车速 0.25 m/s）：顶部（车顶 0.669 m）满分辨率 2.09 ms / 合并 4.19 ms；左侧侧架面 0.62 / 1.24 ms、车轮面 0.67 / 1.35 ms；右侧侧架面 0.76 / 1.52 ms、车轮面 0.81 / 1.62 ms。`exposure_s` 默认仍为 0（用户决定）。畸变系数默认全零（理想针孔），投影与查看器使用同一模型。录制采用无损 PNG；实时 JPEG 质量可配置，默认 80。`exposure_s = 0` 是用户 2026-12-13 的理想仿真选择，真实相机确定后更新。
