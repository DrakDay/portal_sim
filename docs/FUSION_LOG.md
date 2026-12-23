# Fusion session log | Rail Cart Inspection Portal

Dated record of what each session did: commands, numbers, review rounds. Append only; newest entry first.
This is not the current status — read [FUSION_STATE.md](FUSION_STATE.md) for that. Every entry below describes the
state on the day it was written, and later work has superseded much of it.

The Revision 5 front matter of 2026-12-11 (a "start here" section, a migration checklist, a Viewer delivery table
and a handoff template) was removed on 2026-12-17: every item in it had been overtaken by the work recorded below,
and the routing it described now lives in [AGENTS.md](../AGENTS.md). Its two open backlog items moved to
FUSION_STATE "待办".

## Session log

- 2026-12-23（续三）— **查看器界面改成英文**。[USER 2026-12-23] 直接替换，不做中英切换。
  - **改动**：`frontend/` 全部界面文字（约 500 行，`index.html`、`logic/labels.js`、`timeline.js`、各页面和渲染文件）、`config/ui/presentation.yaml` 与 `viewer.yaml` 的视角名、`config/sensors/{acoustic,lidar,thermal}.yaml` 显示用的 `model` / `purpose`。`<html lang>` 改为 `en`。报告的长句在界面上仍按开头匹配成短句（`Labels.limitLabel`、`endReasonLabel`），现在是英文短句。性能页一处按中文名比较进程的逻辑改为比较 `PROC_NAME.sim`。英文较长，改了三处版式：结果页异常标签超长省略、按钮换行、缩略图空白提示缩小字号，数据面板图表标题缩短并允许换行。巡检报告、决策记录、Agent 的输入输出本来就是英文，没动。
  - **影响**：`config/sensors/*.yaml` 与 `config/ui/*.yaml` 变了，此后录制的 `config_sha16` 与场景侧记的 `config_sha256` 会和旧值不同；没有代码比对这两个值，仿真照常启动。
  - **核对**：`tests/unit/frontend`（60，标签与时间线断言改成英文）、`tests/architecture`、`tests/unit/backend`、`tests/unit/portal_core/config` 全过。浏览器逐页看过：历史、结果、新建巡检、传感器、性能，以及回放 `17:57` 那一遍的过车、融合、复检页，控制台无错误。实时仿真下的页面没有重新跑。
  - **下一步**：下次实时巡检时看一眼过车和复检页的实时文字。

- 2026-12-23（续二）— **深度相机能否代替 LiDAR 做几何：仿真探针**。只做验证，没改项目代码。
  - **做法**：`wip/explore/depth_probe.py` 录一遍健康过车（LiDAR 开，RGB、热像、声学关，`runs/pass_20261223_114854`），同时在两侧 LiDAR 的安装点（即原 RealSense 位置，左 y +0.789 z 0.338，右 y −0.840 z 0.298）各放两台理想深度相机：水平朝轨道（level）和下俯 38°（down），848×480、水平视场 87°、30 Hz，共 932 帧（`wip/data/depth_probe/20261223_114841`，727 MB）。`wip/explore/depth_probe_eval.py` 离线按型号加最近距离、最远距离和噪声（RealSense D400 规格书 2026-03，表 4-12、4-15），抽 1/4 像素，送进与 `OnlineLidarFusion.process` 同序的几何阶段；这个复制在同一遍 LiDAR 上与生产代码逐扫描一致（134 圈，速度、位移、体素数全同）。
  - **结果**（仿真；位移为各路配准点对真值去偏后的 RMSE；轴承为外侧半球内的体素数，1L/1R/2L/2R）：

    | 几何来源 | 速度 RMSE | 位移 RMSE | 长×宽×高 (m) | 轴承体素 | 每帧耗时 |
    |---|---|---|---|---|---|
    | LiDAR ×2 | 2.4 mm/s | 2.0 mm | 0.762×0.923×0.244 | 91/92/101/101 | 15.8 ms |
    | D435 下俯 | 4.6 | 2.7 | 0.757×0.919×0.241 | 73/83/78/77 | 7.0 |
    | D455 下俯 | 4.6 | 2.3 | 0.767×0.920×0.240 | 73/83/75/77 | 6.5 |
    | D435 下俯，噪声按规格上限 2 % | 32.3 | 15.8 | 0.745×0.949×0.240 | 172/183/174/165 | 7.1 |
    | D435 水平 | 3.7 | 2.4 | 0.754×0.914×0.244 | 0/77/0/75 | 9.4 |
    | D405 下俯（最远 0.5 m） | 7.7 | 3.7 | 0.759×0.212×0.241 | 92/0/84/0 | 7.6 |

  - **结论**：下俯的 D435/D455 在仿真里几何与 LiDAR 相当，四个轴承都看得到。水平安装看不到近侧轴承（在视场下沿以外 34°）。D405 两侧视野不重叠，右侧 0/233 帧配准成功：融合只有一个共享小车模型，与模型不重叠的那一路永远加不进来，这是融合的结构限制，不是相机的问题。
  - **没建模、没验证**：立体匹配的空洞（深色、反光的轴承盖）、边缘飞点、两台相机投射器互相干扰；深度帧的时间偏移按 2 次更新假设（背景 3DGS 每帧约 9 % 像素变化超过 2 cm，测不准起步时刻）。另修正了评估脚本的一个错误：只有一路报到的窗口位移带着上一窗口的值，曾使 LiDAR 显得有 12.6 mm 误差。
  - **下一步**：按“几何传感器接口”方案（B）改融合入口，并让不重叠的视野也能各自配准；用这次录制做测试数据。

- 2026-12-23（续）— **演示画面改成每次更新一帧（每仿真秒 60 帧）**。
  - **用户决定**：`presentation.live.rate_hz` 15 → 60。理由：演示相机每次更新都在渲染，15 时只是每 4 帧读 1 帧；多读只多取帧和 JPEG。
  - **改前依据**（`wip/data/profiles/20261223_110254`）：取帧与不取帧的更新 `app_update` 相同（过车 62.8 / 65.4 ms，复检 93.3 / 103.4 ms），取一帧 2–3 ms，JPEG 约 7 ms 在工作线程上。
  - **实测**（仿真，RTX 5080，`wip/explore/inspection_e2e.py --profile`，规则席位，不保存，各一趟；对比脚本 `wip/explore/presentation_rate_compare.py`）：

    | | 15 帧（改前） | 60 帧（改后） |
    |---|---|---|
    | 过车 RTF / 画面 | 0.208 / 3.1 fps | 0.229 / 13.8 fps |
    | 过车步长 p50 / p95 | 66.7 / 110.5 ms | 62.3 / 110.1 ms |
    | 复检 RTF / 画面 | 0.143 / 2.1 fps | 0.141 / 8.5 fps |
    | 复检步长 p50 / p95 | 107.9 / 166.2 ms | 109.6 / 166.7 ms |
    | 仿真进程 CPU（巡检内中位数） | 过车 522 %，复检 472 % | 过车 513 %，复检 475 % |

    差别在一趟与一趟之间的波动内（过车反而快了，不是因为改动）。JPEG 编码 p50 7.9 ms，跟得上。巡检归档墙钟 191 s（另一趟未开性能记录的 186 s）。
  - **同时核对了上一项**：派狗期间实时性能页显示“复检中，仿真速度是实时的 0.14 倍”和浅色底（仿真）。
  - **发现**：`inspection_e2e.py` 启动仿真不带 `profile` 选项时，仿真进程不记录性能，只有网关记录；已给脚本加 `--profile`。
  - **下一步**：观察浏览器端在 14 fps 时是否卡顿或积压（端到端延迟 p95 71 ms，还没看浏览器解码）。

- 2026-12-23 — **性能页能看机器狗复检那一段了**。
  - **原因**：复检时仿真每次更新记成 `mission_step`，性能页和报告只认 `step`，所以派狗期间图是空的，实时速度也停在过车时。数据一直有：`20261223_110254` 里过车 468 步，复检 1280 步（第 42 到 191 秒）。
  - **改动**：复检的每次更新也记成 `step`，带 `phase: mission` 和 `sim_t`（`sim/liveview/mission_coordinator.py`）。读取端按阶段分开（`portal_core/profiling/analysis.py`、`live_stats.py`）：过车统计 `summary.sim` 不变，复检另给 `summary.mission`；过车后派的狗算这次过车的，窗口延伸到最后一次复检更新；实时速度只算当前阶段。旧录制里的 `mission_step` 照样读，只是没有复检速度。页面（`frontend/pages/perf_page.js`、`render/stack_chart.js`）：复检段画在浅色底上，标题给两个阶段的速度，指标多两项复检步长。`tools/profile_report.py` 多一节复检。另把 `docs/learning/` 加进 `.gitignore`（用户要求）。
  - **核对**：`tests/unit/portal_core/profiling`（35）、`tests/unit/frontend`（60）、`tests/architecture`（42）、`backend` 性能历史与接口、`sim/liveview` 两个复检测试（31）全过。用今天上午的录制在页面上看：列表里这次巡检从 38 s 变成 191 s，过车 RTF 0.21，复检步长 p50 108 ms、p95 166 ms；复检速度显示“未记录”，因为旧录制没有 `sim_t`。新代码的实际 Isaac 运行没有做。
  - **下一步**：下次带派狗的实时巡检打开性能页，确认复检段实时出现、标题显示复检速度。

- 2026-12-22（续七）— **复检期间门架仪器默认都不录，要录的逐台选**。
  - **原因**：派狗晚于过车写完时，门架仪器在复检期间另录一份，约 2.1 GB（`pass_20261222_215638` 共 3.6 GB，另一趟 1.4 GB）。用户决定默认全部不录，保留可以打开并选择仪器的设置。
  - **改动**：`capture.seal.enabled` 换成名单 `capture.seal.keep_recording`，默认空。`sealed` 从开关改为数据流名的集合（`sim/liveview/recording.py`、`session.py`、`sim/acquisition/rgb.py`、`thermal.py`）。晚派狗也保持封口（`mission_coordinator.py`）。名单里写了不存在的仪器、声学阵列、重复项，或相机与 `pause_camera_rendering` 同时使用，加载配置时报错。
  - **仿真核对**（`tools/sim_probe.py --mode mission-short --after-pass`，`fast_smoke`，各一趟，都是 16/16）：默认时 7 路都不落盘，5 路相机画面与 LiDAR 照常推流；`--keep-recording lidar_left rgb_top` 只存下左侧 LiDAR 44 圈和顶部相机视频 88 帧。用默认时长、保存录制的完整巡检没有重跑。
  - **测试**：1455 项，8 项跳过，2 项报错是原有的，其余通过。
  - **下一步**：等用户决定默认更新率是否改为 30，以及 P1 和 P2 是否开始。

- 2026-12-22（续六）— **查看器换成方案二，八个页面**。分支 `feat/viewer-redesign`，全部页面验证后一次并入本地 `main`，未推送。
  - **用户决定**：补齐三个后端缺口（结果和历史接口、录下仿真画面、机器狗那段也能回放）；保存录制默认关；做完一次替换；仿真随时可以跑。
  - **后端**：`backend/inspection_history.py`（`/api/inspections`、`detail`、`photo`、`gantry`）；`portal_core/runs/view_recording.py` 与 `backend/sources/replay.py`（录制和回放查看器看到的画面，一趟 62 MB）；`backend/profile_history.py` 的列表按记录缓存一行，第二次读从约 15 s 降到 0.23 s，第一次仍约 14 s。
  - **前端**：`frontend/` 重写。旧的两种视图模式、没人用的图层函数、`display.alignment_warn_s` 与 `display.thermal.preview_in_sim_default` 删除。`test_page_wiring.py` 新增三项检查：页面登记的三处一致、脚本查找的元素都存在、按钮写的动作都有定义。
  - **修正采集时间**：过车写完之后才派狗时，扫描和图像的时间从 0 重新计，却仍属于同一次巡检，所以查看器的曲线和告警标记会错位。`sim/liveview/mission_coordinator.py` 改为沿用这次过车的零点。实跑核对：机器狗在 1 号点时融合时间 12.10 s，仿真时间 12.16 s；改前是 13.2 s 对 21.2 s。
  - **实跑**（`wip/explore/live1.json`、`live2.json`，从页面启动）：`pass_20261222_215638` 保存，注入轴承过热 1 左与轴承异响 2 右，两处都报告，两个点都拍到。第二趟不保存，注入轴承过热 1 左。暂停、换视角、再过一次车、中途停止都试过。
  - **回放检查**：八个页面在 1366×768、1440×900、1920×1080，浅色与深色，截图 `wip/explore/shots/`，没有脚本错误。
  - **中断的巡检**：中途停止仿真后，报告没有异常，但小车没有检查完。左栏、历史和结果页现在写「中断」或「没有检查完」，不写「没有异常」。
  - **测试**：完整测试 1452 项，8 项跳过，2 项报错是原有的（`test_docked_robot`、`test_physics_stage`），其余通过。
  - **暂停时少一路画面**：每个浏览器的图像队列总共只留 2 张，回放停下时几路画面同时到，云台相机那张被挤掉，格子一直空着。改为每路各留最新一张（`portal_core/live/channel.py`、`backend/api/hub.py`），配置项 `browser.queues` 删除。改后在 3、13、2、9、20.6、13、5、13 秒之间拖动，机器狗出动的五次两路云台画面都在。
  - **没有检查**：用鼠标点选车轮、热像的光标读数。
  - **发现，未改**：派狗晚于过车写完时，门架仪器在复检期间另录一份，保存的录制从 1.4 GB 变成 3.6 GB。记入计划的小项。
  - **下一步**：等用户决定默认更新率是否改为 30，以及 P1 和 P2 是否开始。

- 2026-12-22（续五）— **更新率设置真正生效；修复录像编码器卡死；界面方案 D、E、F**。
  - **更新率**：`capture.timeline.updates_hz` 由 `sim/runtime.set_update_rate` 传给 Kit 主循环并读回核对，两个会话和 `tools/sim_probe.py` 都在建 PhysicsScene 前调用。物理频率改为独立设置 `robot.physics.rate_hz`（480），取代 `substeps_per_update`，所以改更新率不改变步态。
  - **加载时的规则**：不低于 30 Hz（PhysX 每次更新最多推进 1/30 s，20 Hz 时实测只推进 0.0333 s）；`rate_hz` 是它的整数倍；云台录像帧率能整除它。**RGB 帧率不再要求整除它**（用户指出）：帧落在两次更新之间时，渲染器按时间戳插值小车位置，实测画面位移 37%，按时间戳算应为 37.5%，没有重影。热像只测过 30 Hz，每帧都落在更新上。
  - **任务用时**（不保存，各一趟，两个点都拍到）：每仿真秒 60 Hz 6.63 s，30 Hz 5.10 s，30 Hz 且门架相机不渲染 3.28 s（最后一项只是实验，没有改）。
  - **用正式设置实跑**（注入轴承过热 1 左，dataset 配置）：`updates_hz` 60 与 30 各录一趟，更新数 465 与 234，每路帧数相同（RGB 134、热像 201、LiDAR 68），小车都停在 -0.800 m，告警都是 TP 1、FP 0、FN 0。录制用时 56.1 s 与 54.4 s，当时机器上还有别的程序在跑，不作速度依据。没有注入异响。
  - **30 Hz 派狗**：`sim_probe --mode mission-short --after-pass --updates 1100`，15/16 通过，两个点都是 captured。没过的一项要求只跑一个点（`fast_smoke`），与本改动无关。
  - **编码器卡死**：第一次录制停在打开编码器，整个进程不再推进。原因是几个线程同时打开显卡编码器。单独复现时 25 轮有 3 轮出错，改为逐个打开后 100 轮都正常（`ab52570`）。
  - **界面**：D 地图、E 时间轨道、F 逐条复核，稿子 `wip/explore/ui/v3/mockups_v3.html`。只是设计稿，正式界面没有改。
  - **数据**：`wip/data/rate_check/`、`wip/data/multitick_div/`。
  - **下一步**：等用户选界面方案，以及决定默认更新率是否改为 30。

- 2026-12-22（续四）— **清理注释和文档的措辞**（用户要求；只改文字，不改行为）。
  - **注释**：八个提交 `ef18ca1` `95f8526` `bc95597` `5f4ffa9` `7a15de2` `176dedc` `c4d801b` `2f701fb`，覆盖 portal_core、sim、fusion、backend、decision、orchestration、frontend、evaluation、tools、experiments、config、tests。`synth/` 看过，没有要改的。
  - **文档**：AGENTS、README、ENGINEERING_STANDARDS、PROJECT_STRUCTURE、DEVELOPER_GUIDE、PROJECT_SPEC、SENSOR_FUSION 逐段改写有问题的段落。FUSION_STATE 整页重写，从 27 KB 减到 11 KB，去掉已经记在本日志里的重构经过和修复经过。IMPLEMENTATION_PLAN 看过，没有要改的。
  - **顺带改正的过期内容**：Isaac Sim 版本 6.2 改为 6.3；RGB、LiDAR、声学参数的配置文件名；`lidar_proxy.py` 改为 `room_unified.py`；指向已不存在的「阻塞 5」的引用。
  - **没动**：本日志已有条目、`docs/archive/`、`AMIP_System_Design_v1.md`、`docs/learning/`。
  - **检查**：注释改完后全套 1405 项，7 项跳过，只有已知的 2 项报错（`test_docked_robot`、`test_physics_stage`）。文档改完后，本地链接、锚点和代码路径用脚本核对过，没有测试读取这些文档的内容，所以没有重跑测试。
  - **下一步**：让 `capture.timeline.updates_hz` 真正传给 Isaac，先看 60、30、20 Hz 的实测结果。

- 2026-12-22（续三）— **录像改用系统自带编码器**（用户要求：不能让每台电脑都手工装 `imageio_ffmpeg`；后期要支持多平台）。
  - **不能用的**：Isaac 的 OpenCV 编译时去掉了视频编码；`omni.videoencoding` 是全局单例，一次只能录一个文件，而一趟同时录 7 路。
  - **改动**：新增 `portal_core/sensors/media_foundation.py`（用 `ctypes` 调 Windows Media Foundation）；`video_stream.py` 按平台选编码器，显卡打不开时改用 CPU；`sensors.video_encoding` 改为 `hardware`、`quality`（0–100）、`max_queue`，删去 `codec`、`fallback_codec`、`nvenc_params`；三处采集代码随之简化。
  - **画质**（浏览器解码，与无损帧比，1224×1024，各取 4 帧）：旧 `h264_nvenc` cq 26 约 37.1 dB、18.7 kB/帧；新 quality 70 约 36.6 dB、20.3 kB/帧。
  - **速度**：单路每帧 2.7 ms；7 路同时录时，1224×1024 每帧显卡 4.0 ms、CPU 9.5 ms。
  - **实跑** `pass_20261222_172636`（保存，派狗）：12 个视频，都走显卡；过车段 RGB 各 154 帧、热像各 231 帧；云台两路各 635/636 帧，少的 1 帧是渲染器给了空缓冲。在浏览器里看过其中 5 个，画面正常。云台录像与实时画面同时开也正常（212 帧）。
  - **代价**：任务段每仿真秒 8.16 s，没有录像时 5.86 s。主要是仿真线程上复制云台画面和合成热像，离线实测约 47 ms/帧，每仿真秒 30 帧。
  - **未验证**：没有 NVIDIA 显卡的机器、非 Windows 平台、显卡编码路数用尽时的回退（只有单元测试）。
  - **下一步**：确定第一个要支持的非 Windows 平台，在那台机器上选编码器。

- 2026-12-22（续二）— **机器狗出动时的仿真画面、跟拍机位、云台实时画面**（用户要求；Isaac 仿真，左 1 轴承 +40 °C、右 2 异响 80 dB，每次一趟）。
  - **仿真画面中断**：`mission_coordinator.step` 从来没有取过演示相机的帧。改为按原节拍取帧，不暂停时间轴。
  - **跟拍穿墙、不跟狗**：小车停稳后相机位姿不再更新。改为每次更新重放机位；`robot_follow` 增加 `stand_toward_m`，相机站在狗朝房间内的一侧。提交 `4395fc2`。
  - **云台实时画面**：新增 `sim/liveview/payload_view.py`，流名 `ptz_rgb_live`、`ptz_thermal_live`，与航点照片分开。改动另涉及 `payload_streams.py`、`capture.py`（取图与热像上色合并为一处）、`frame_encoder.py`、`mission_phase.py`、网关注册与 `/api/config`、机器狗页。
  - **速度**（任务段每仿真秒墙钟，`wip/explore/robot_view/`）：改前 6.37 s；仿真画面修好后 6.41 s；云台画面初版 6.84 s；热像合成移到工作线程、缩图改用 cv2（1080p 单帧 50 ms 降到 0.7 ms）后 6.57 s。保存时 5.86 s，没有改前的保存数据可比。各一趟，未测波动。
  - **帧数**：任务 21.45 仿真秒内，仿真画面 320 帧，云台两路各 213 帧，wp_1、wp_2 四张照片均在。看过抽样帧和 1920×1080 的机器狗页。
  - **测试**：backend 178、frontend 47、portal_core 338、architecture 42 通过；sim 383 项中 2 项报错（`test_docked_robot`、`test_physics_stage`，`physxSchema` 插件加载失败），撤掉本次改动后同样报错。
  - **发现**：保存的录制没有视频，见 FUSION_STATE「阻塞」第 4 条，因此「云台录像与实时画面同时开」没有验证。机器狗页在 1440 宽及以下横向溢出，改动前就有，未修。
  - **留下的数据**：`runs/pass_20261222_153807`（1.4 GB），`runs/inspections/` 下当天 14:43 起 7 个目录。
  - **下一步**：用户决定是否装回 `imageio_ffmpeg`，然后保存一趟，核对云台 MP4 与实时画面并存时的帧数和速度。

- 2026-12-22（续）— **重写实施计划，离线验证复检热像读数**（只读存盘照片和旧回放，没有跑 Isaac，没有改产品代码）。
  - **计划**：待办从 FUSION_STATE 移到 `docs/IMPLEMENTATION_PLAN.md`，分 P1 到 P8，目标是 AMIP 第 17 节的 MVP 验收。
  - **原型**（`wip/explore/recheck_thermal_probe.py`，两张热像，`insp_20261222_010425`）：按部件表和 `x_end` 投影，左前热轴承 p90 70.61 °C，左后 33.63 °C。轴承半径 4 cm 的取值窗在停车位差 5 cm 时降到 57.8 或 33.9 °C，相机偏 2° 时降到 26.9 °C。放大到 12.6 cm 后，这些单项误差下都是 70.71 °C，叠加误差（最大 10 cm 加 3°）下最低 26.99 °C。
  - **停车位**（`wip/explore/parked_centre_probe.py`）：近期完整过车的回放里，融合车体框中心在 −0.846 到 −1.039 m，真值 −0.800 m，多数框长约 0.30 m。原因未查。
  - **未验证**：wp_2 斜视的热轴承、镜头被挡、真实停车误差。只有一趟的两张图。
  - **下一步**：用户确认是否恢复复检闭环，然后做 P1。

- 2026-12-22 — **复检照片总是保留，第二次 Agent 实时巡检**（Isaac 仿真，合成声音，整趟不保存；模型 2 次提问）。
  - **改动**：`sim/liveview/mission_phase.py` `_stills_dir`：整趟保存时照片在 `runs/<pass>/robot/`，否则在 `runs/inspections/<id>/images/`；每点 RGB、16 位热像、热像预览、说明 JSON（位姿、视场、温度范围）。报告的 mission 增加 `images` 路径；视图只给 `images_kept`，不给路径。相机报错的一路不再算作拍到。
  - **运行**：同一两处故障，`insp_20261222_010425`，墙钟 190 s，去 wp_1、wp_2，两点四张均在，共约 6.1 MB，未建整趟目录。发现 75.5 dB、70.56 °C。结论如实写明照片已保留、未经查看。无拒绝、无退回规则。
  - **看图发现**：热像预览按每张自己的最高温拉伸，wp_2 最高 33.6 °C 的轴端与 70.6 °C 的一样白。已改为 `sensors.ptz.thermal.preview` 的固定范围与色板（查看器的预览同改）。用这趟已存的原始热像离线重画确认；**改后未再跑仿真**。
  - 顺带：驱动脚本 `live_agent_pass.py` 从快照取不到巡检状态，等满时限才退出，不影响结果。
  - **下一步**：复检照片由程序分析（AMIP 复检闭环，用户此前暂缓）。

- 2026-12-21（续十四）— **Agent 席位开关与第一次实时巡检**（Isaac 仿真，合成声音，不保存；模型经本机 Claude 登录，2 次提问）。
  - **开关**：`robot.mission.trigger: agent`，`inspection.agent_model`（空 = 命令自带默认）、`inspection.agent_timeout_s: 60`（须小于 `decision_timeout_s`，配置校验）。默认仍为 `on_alert`。本机覆盖文件 `config/env/local_*.yaml` 不入库；网关与仿真器都用 `PORTAL_SIM_ENV=local_agent` 启动。
  - **运行**：`sim/live.py --rgb on --defect hot_bearing:1:left:40 --sound-defect noisy_bearing:2:right:80`，`pass_20261221_185013`，记录在 `runs/inspections/insp_20261221_185013/`。发现 2 右异响 75.5 dB、1 左过热 70.58 °C，无缺口。第一问 8.6 s，派往 wp_1 与 wp_2；两点均拍到 RGB 与热像，回站；第二问 4.9 s 后结束。开始到归档 188 s（墙钟），无拒绝，未退回规则。报告写明 2 右车轮无拍照点覆盖。
  - **发现的错误**：这趟不保存，照片拍完即弃，视图却写“已记录”，模型因此在报告里请人查看照片。已改：视图写明未保留，报告由代码加一行，提示加一条。单测通过，**改后未再问模型**。
  - **下一步**：由用户决定复检照片是否在不保存时也单独保留。

- 2026-12-21（续十三）— **Agent 席位 18 个场景各跑三遍**（真模型，本机 Claude 登录，102 次提问，中位 5.0 s，最长 10.2 s；场景全部编造）。
  - 每遍 20–21 点次，漏 0，多余 0，看不到的部件全部写明，无拒绝，无退回规则。同样 18 个场景规则为 24 点次，多余 8，未写明 3。
  - 17 个场景三遍选择相同。唯一不同是“感知没有输出”：两遍去两个点，一遍只去 wp_1，理由是“只剩一次任务”，误以为一次只能去一个点。提示已补充说明，**改后未再问**。
  - 上次的错误（没拍到却说拍到）在 9 次相关回答中未再出现。计分标出的 2 次是误判（原文 “returned no captures”），计分用语已补。全部答案经人工读过。
  - 新场景还发现：机器狗拒绝出发时，视图缺 `evidence_obtained`，已补。
  - **下一步**：配置开关与实时接入，默认仍为规则。

- 2026-12-21（续十二）— **Agent 席位首次用真模型**（用户同意用本机 Claude 登录，十个编造场景各一遍，18 次提问，每次 3.0–8.5 s；另有 2 次试通）。
  - 结果：去 9 点次，漏 0，多余 0，看不到的部件全部写明，无拒绝、无退回规则。左热像失效时主动去 wp_1 补看，规则不会去。
  - **错误**：“机器狗没拍到照片”场景里，模型写成已拍到。当时的计分没有抓到，人工读答案发现。主因是视图自相矛盾：照片清单为空，却同时写 `captured` 与 “images are recorded”。
  - 修正：没有照片的点记为 `capture_failed`，说明改为 “no image was obtained”；提示写明如何看照片清单；报告由代码列出没拍到的点；计分新增 `misstated`，用旧答案核对能抓到。修正后**没有**再问真模型。
  - 只跑一遍，场景为编造，不能说明稳定性。
  - **下一步**：重跑十个场景，并多跑几遍。

- 2026-12-21（续十一）— **Agent 席位，不联网部分**（用户选方案 A：一问一答）。
  - `decision/agent.py`：模型只做判断，决定文档由代码拼装，发现与缺口一律列为未解决。模型报错、超时、答案不可用，或两次请求被拒，该轮由规则回答，理由以 “answered by the rule, not the agent” 开头。
  - 编排器新增两项检查，对所有席位生效：目标必须是视图里的发现，同一复检点不能重复。
  - `tools/compare_seats.py` 十个编造场景（合成，不启动 Isaac）：规则共去 14 点次，漏 0，多余 6，未说明看不到的部件 2；假模型（按 `covers` 写死的代码）7 / 0 / 0 / 0，只证明席位和对比工具可用，不代表真模型的判断力。
  - 没有模型客户端，也没有配置开关，运行行为不变。
  - **下一步**：用户确认文字可外发并设好 key 后，接真模型跑同一组场景。

- 2026-12-21（续十）— **带故障的九路录制 `runs/pass_20261221_165818`**（Isaac 仿真，声音为合成，3.1 GB），与健康基线 `pass_20261221_165230` 对照。
  - 命令：`sim/capture.py --rgb on --defect hot_bearing:1:left:40 --sound-defect noisy_bearing:2:right:80`。九路缺失均为 0。
  - 查看器回放：两处故障都报出（70.6 °C；75.5 dB），无其它告警，着色覆盖 88.8%。它取代故障相同但无 RGB 的 `pass_20261221_160457`，后者经用户确认已永久删除。t=6.05 s 与结束时各看一次，异响标记都在第 2 轴右侧轴端上。
  - 1× 回放实测约 0.38 倍速；途中有一圈处理用时显示 117 ms，超过 100 ms 预算，未查。
  - **下一步**：接第一个 AgentPolicy。

- 2026-12-21（续九）— **健康基线录制 `runs/pass_20261221_165230`**（Isaac 仿真，声音为合成，3.1 GB）。
  - 九路全开，无过热、无异响。LiDAR 各 67 圈，RGB 各 134 帧，热像各 201 帧，声学各 67 块，缺失均为 0。仿真 7.75 s 用时 53.5 s。
  - RGB 与声学一起存盘再回放，首次验证：`tools/run_fusion.py --rate 0` 无超预算周期（每圈 p95 40 ms）；查看器回放 9/9 路有数据，无告警，着色覆盖 87.9%，四个轴端都听到。
  - 默认配置注入热轴承，且命令行不能清空，录制用 `wip/explore/record_healthy.py` 仅对本次覆盖。
  - 经用户确认，永久删除 9 份旧录制，约 28.7 GB：`pass_20261219_` 013135、014838、154146、162002、162202、162356、200305、213713、214143。
  - **下一步**：接第一个 AgentPolicy。

- 2026-12-21（续八）— **点云里标出异响的轴端**（用户要求）。
  - 融合的每个轴端声级带 `nominal_cart_m`、`radius_m`（部件表位置 + 融合的小车中心），查看器在告警的轴端画虚线圈和声级，随车移动；图层菜单可关。点告警转视角，点圈的下沿看声源图。
  - 用户决定：现在只有一种车，保留部件表；点云找车轮、声音测位置推迟到有第二种车。限制写入 FUSION_STATE。
  - 验证：回放 `runs/pass_20261221_160457`，浏览器看图。没有重跑 Isaac。
  - **下一步**：接第一个 AgentPolicy。

- 2026-12-21（续七）— **两台声学相机接入全链路**（用户要求；提交 `524287d`、`84e1502` 及本条所在提交）。
  - **做了什么**：`synth/acoustic.py` 合成（自由场直达声）、`sim/acquisition/acoustic.py` 工作线程采集、录制/回放/实时通道的 `audio` 消息、`fusion/acoustic/` 波束形成与四声源联合求解、决策规则 `abnormal_sound`、巡检等待与 `acoustic_missing` 缺口、查看器声源图/频谱/告警/异响注入表单。命令行 `--sound-defect noisy_bearing:1:left:80`，默认不注入。
  - **接口变化**：巡检视图与报告升到 `/2`，发现改为 `value`、`threshold`、`unit`，不再是 `value_c`、`threshold_c`。
  - **录制 + 回放（仿真，合成声音，`runs/pass_20261221_160457`，无 RGB，687 MB，其中声学 164 MB）**：注入轴承异响 2 右 80 dB、轴承过热 1 左；两条都报出，无误报。异响读数 75.5 dB，比注入低 4.5 dB；去掉调制重算为 78.4 dB，差值主要来自车轮相位，不是定位误差（小车位置误差 ≤ 5 mm）。
  - **实时（仿真，合成声音，不保存）**：过热 1 左、轴承异响 1 左 80 dB、车轮异响 2 右 75 dB 三条都报出（异响 78.8、71.4 dB），两侧各 67 块无丢失；派狗、拍照、结论照常。健康车 4 遍无告警，四端 51.7–52.0 dB；随机种子相同，读数逐遍一致，只算一个独立样本。
  - **成本**：健康过车墙钟，开声学 33.1/31.5/31.0 s，关声学 31.3/30.4/29.8 s（各 3 遍，轮询误差约 0.5 s），约多 1 s；RTF 均约 0.26。合成约 22 ms/块（`wip/explore/acoustic_cost.py`，仿真外，5 个声源）；改写前没有在同一条件下测过，不给倍数。
  - **关声学时**：结论写“声音未知，不能说健康”，按设计工作。
  - **测试**：触及的目录 backend 172、portal_core 334、sim 386、fusion 251、frontend 46、evaluation 50、tools 16、integration 6、orchestration 17、decision 9、architecture 42 均通过。未跑全套。
  - **未验证**：右侧轴承与左侧车轮等其余组合只在合成扫描里跑过；仿真里只有一个随机种子；无任何真实声音。
  - **附带发现**：`pass_20261219_205719` 融合速度一直为 0，关掉声学也一样，未查原因。
  - **下一步**：接第一个 AgentPolicy，视图里已同时有温度与声音的发现和缺口。

- 2026-12-21（续六）— **wp_1 拉近、`covers` 写入配置、修复检照片读到旧画面**（前两项为用户要求；第三项在验证时发现）。
  - **wp_1**：(−0.80, 2.70) zoom 1.1 → (−0.65, 2.70)、tilt −8.0、zoom 1.5。狗停下时偏航几乎总偏 −12…−16°（wp_1 录制 34 次里 33 次），镜头随之往 −X 移约 0.12 m，站位往 +X 预补。几何（`wip/explore/waypoint_search.py --zoom`）：热像里左轴承约 650 → 1250 px；偏航 −12…−20°、位置 ±0.10 m 内两个左轴承都不出画；偏航 +20° 时左前轴承出热像画面。
  - **`covers`**：`portal_core/config/schema/robot.py` `Covers{rgb, thermal}`，写法 `<component>@<location>`；加载时按 `fusion.thermal.nominal_parts` 校验拼写；`backend/inspection_host.py` 放进席位视图。规则席位不读它，仍跑全部点。`fast_smoke` 停车位不同，故不写。
  - **旧画面缺陷**：`PayloadCapture.settle` 固定等 3 次更新。实测（`wip/explore/settle_latency.py`）新画面最早在第 3 次更新到，30 Hz 出图即每 2 次更新一帧，相位错开就读到转动前的图。`waypoints_v3` 两张都偏了狗的偏航误差（12.3°/13.8°）。改为 `settle_updates(updates_hz, tick_hz)` = 延迟 3 + 两个出图间隔（30 Hz 时为 7 次更新）。
  - **实跑（仿真，默认配置、两个点、只存照片）**：`waypoints_v4a`（自然相位）与 `waypoints_v4b`（拍照前多走一次更新，相位相反）共 4 张热像，轴承像素列与按机位推算的相差 ≤ 5 px（修前差约 120–260 px）。左前轴承 70.8 °C。各 15/16 项通过，未过的一项检查“只有一个巡检点”。
  - **清理**：按用户要求删除 `wip/data/probes/waypoints_v2` 的传感器录制（2.1 GB），保留四张照片、`mission.json`、`probe.json`。
  - **测试**：tests/unit/sim 379、portal_core 332、architecture 42、巡检相关 80，均通过。未跑全套。
  - **未验证**：右侧轴承过热没有实跑；不保存的派狗（相机每次更新都出图）没有单独测延迟。
  - **下一步**：接第一个 AgentPolicy，按 `covers` 选点。

- 2026-12-21（续五）— **调整 wp_1、wp_2，四个轴承都能复检**（用户要求）。
  - **起因**：旧机位只有 `axle_1_left` 轴承同时有 RGB 和热像；`axle_2_left` 无热像，两个右轴承基本看不到。wp_2 当初按 RGB 视场（69°）定 zoom，热像视场只有 45°，左前轮不在热像里。
  - **改动**：只改 `config/platforms/robot.yaml`（及 `config/env/fast_smoke.yaml` 里的 wp_1 副本）。wp_1 → (−0.80, 2.70)、yaw −90、tilt −7.8、zoom 1.1；wp_2 → (−2.50, −0.50)、yaw −60、pan 83、tilt −8.8、zoom 1.25。
  - **计算（几何，`wip/explore/waypoint_search.py`，`--pose` 复核现配置）**：射线求可见比例，房间 mesh 也算遮挡，偏航 0/−13/±20°、位置 ±0.15 m 取最差。两个左轴承最差 98 %；右前轴承 99 %；右后轴承典型 75 %、最差 60 %。路线 2.34 + 3.70 + 5.97 = 12.01 m，均可达。
  - **实跑（仿真，`tools/sim_probe.py --mode mission-short --after-pass --updates 5000 --keep-going`，默认配置）**：两点均 captured，实测偏航误差 12.2°/11.9°，位置误差 0.040/0.165 m；逐张看图，四个轴承在 RGB 与热像里都可辨，机身未入画。过热的左前轴承 wp_1 热像最高 70.8 °C，与旧机位相同。15/16 项通过，未过的一项检查的是“只有一个巡检点”，本次有意跑两个。
  - **代价**：wp_1 站得更远、zoom 更低，左前轴承的热像像素约从 4050 降到 650。
  - **测试**：portal_core 331、architecture 42、orchestration 17、decision 7、payload/host/commands 55，均通过。
  - **未验证**：右侧轴承过热没有实跑过；只跑了一次。
  - **下一步**：把各点 RGB/热像能看到的部件写成 `covers`，供 Agent 选点。

- 2026-12-21（续四）— **晚到的热像能赶上判断；缺热像写成“温度未知”**。用户选定方案：按相机统计缺帧 + 每台热像各自排队。提交 `fd18790`（缺口）、`33454b6`（排队），以及本条所在提交（判断前等待）。
  - **改动**：`fusion/thermal/mapping.py`（`_WaitingScan` 队列、`drain`、`alignment`）、`fusion/thermal/frames.py`（乱序帧按时间插入）、`fusion/online.py`（`drain_thermal`、`late_update`、`evidence_t`）、`backend/fusion_worker.py`（空闲时补算并重发最后结果）、`backend/inspection_host.py`（追上 = 雷达到封存且无圈等热像；按 `evidence_t` 选结果）、`orchestration/view.py` 与 `decision/policy.py`（`thermal_missing`）。新配置 `inspection.max_thermal_missing_share` 0.3、`thermal.pending_poll_s` 0.05，均为自选值。
  - **扰动测试（回放，同一录制，`--variant current`，输出 `wip/data/timing_robustness_waiting/`）**：基线不变（73 体素、覆盖 0.459、43.8 °C）；晚到 20–200 ms、乱序 50/100 ms 均正确，73 体素、覆盖 0.450–0.453；停稳后才到正确，74 体素、覆盖 0.436、拒收 0；realistic 31 → 74 体素。热像时钟偏差 200 ms 仍报错部件，整台热像丢失仍漏报。
  - **网关链路（回放，`wip/explore/late_thermal_inspection.py`，真实 FusionWorker + InspectionHost，等待上限设 15 s）**：按时、晚 100 ms、封存后才到均得 `bearing_overheat @ axle_1_left` 70.56 °C、无缺口；热像全丢等满 15 s 后报两条 `thermal_missing`。
  - **实跑（仿真，`wip/explore/inspection_e2e.py --passes 1`，不保存）**：`insp_20261221_142750` archived，165 s；70.57 °C、无缺口、wp_1/wp_2 均拍到；开窗到首次判断 31.5 s（此前三次 29.2–31.1 s）。
  - **融合耗时（回放，各一次）**：每圈 p50 26.8 ms / p95 33.3 ms（此前 25.6 / 29.3），每周期最大 66 ms，预算 100 ms 内；单次测量，差异未判定是否为噪声。
  - **未验证**：只有一遍录制、一个强故障；实跑中热像按时到达，晚到只在回放里验证过；画面被挡住但有帧时不会报缺口。整台热像坏掉时，结论要等满 60 s。
  - **下一步**：查右雷达偏差 100 ms 只融合 21 圈的原因，或由用户给出复检点覆盖部件（`covers`）后接第一个 Agent。

- 2026-12-21（续三）— **离线时间扰动测试：热像晚到 35 ms 即漏报，且报告不提示**。新增 `evaluation/timing_robustness.py`、`experiments/timing_robustness.yaml`、`tests/unit/evaluation/test_timing_robustness.py`；融合与现有流程未改。
  - **命令**：`python evaluation/timing_robustness.py wip/data/clock_migration/after_delete/pass_20261221_042817 --output-root wip/data/timing_robustness`；41 种情形 × 2 组设置，共 154 次回放。基线与正式回放一致（73 体素、覆盖 0.459、温升 43.8 °C）。
  - **结果（回放，单遍仿真录制）**：时间戳抖动 1σ ≤ 10 ms、热像时钟偏差 ≤ 100 ms、热像随机丢帧 ≤ 60 % 告警均正确；热像偏差 200 ms 报错部件；热像送达晚 30 ms 仍正确、晚 35 ms 起漏报；停稳后才送达（AMIP §17）漏报，402 帧中 384 帧被拒收。右雷达偏差 100 ms 时 126 圈只融合 21 圈，原因未查。
  - **原因**：每圈雷达到达即映射，只用当时已缓冲的热像，之后不补算。让雷达圈同样晚 100/200 ms 再融合，结果与基线完全一致。热像容差放宽到 34 ms 只把临界点推到 60–80 ms 之间。
  - **静默**：热像全部缺失时 `orchestration.view.gaps()` 返回空，报告不提示缺温度数据。
  - **未验证**：只有一遍录制、一个强故障（+40 °C），弱故障会更早失效；RGB 未纳入；真实设备的延迟与抖动未知，扫描点均为自选。
  - **下一步**：融合让雷达圈等到对应热像到达或超时再映射；热像缺失写进视图的 `gaps`。

- 2026-12-21（续二）— **AMIP 第二步：巡检编排与可替换的决策席位**。提交 `e1f690b`（AMIP 文档入库、修正 6.3 与时钟根因两处、AGENTS 路由）、`7102578`（编排）、`a2a99be`（过车后派狗修复）。
  - **用户决定**：AMIP 为上位设计，代码逐步演进、不重写；平台主要服务复检 Agent 工作流（决策是 Agent 可坐的席位，编排保持确定性）；复检图进感知（闭环）暂不做；不强制保存（怕硬盘满）；Agent 接入方式按“编排调用席位”。
  - **新增**：`portal_core/inspection/`（view / decision / report 契约与严格校验）、`decision/`（Policy、RulePolicy、OperatorPolicy、OffPolicy、operator_dispatch）、`orchestration/`（纯状态机 Inspection、view 构建）、`backend/inspection_host.py`（宿主）、`config/inspection/inspection.yaml`（max_missions 1、max_policy_calls 4、perception_catchup_timeout_s 60、decision_timeout_s 300、output_dir inspections）。仿真状态新增 `lifecycle` 电平（停稳、窗口关闭与覆盖、任务回坞计数与摘要）；`mission` 命令可带有序 `waypoints`（`select_waypoints`）。
  - **删除**：`backend/robot_dispatch.py`、`dispatch_once`/`should_dispatch`/`dispatch_reason` 及其测试；派狗按钮改经编排。架构测试纳入两个新包（层依赖、Isaac 隔离、真值隔离、配置访问）。
  - **端到端第 1 轮**（`wip/explore/inspection_e2e.py`，`python -m backend --live`，默认配置，2 遍不保存）：两次均 archived，但 (1) 融合只到 7.7 s、封存 7.77 s，每次等满 60 s 超时；(2) wp_1/wp_2 全部 timeout、0 张图。
  - **根因 1**：封存时在途那圈扫描 7.8 s 才结束，过车已停，永不到达。改为追到每台 LiDAR 封存前最后一个完整扫描（`nominal_period_s`），单测补齐。
  - **根因 2**（第 2 轮修 `is_playing()` 判断后仍复现，遂用探针取证）：新增 `sim_probe --mode mission-short --after-pass` 与机器狗位姿轨迹。修前：sim 时间停在 2.21 s 400 次更新、机器狗在坞站不动、`playing=False`。`_finish_pass` 的 pause 下一次更新才生效，派狗时 `is_playing()` 仍为真而跳过 play。改为无过车在录时一律 play，回坞并保持后再 pause；顺带：过车后派狗的摘要不再并入下一遍 manifest。修后探针 15/15，轨迹与过车中派狗逐点相同（t+1 s 均为 (0.876, 3.311)）。
  - **端到端第 3 轮（最终）**：`insp_20261221_071840`、`_072126` 均 archived，166/161 s 墙钟；停稳 7.404/7.412 s、封存 7.771/7.779 s、判断至 7.7 s 且感知已追上；发现 `bearing_overheat @ axle_1_left` 70.56 °C；各派狗 1 次，wp_1/wp_2 均 captured（RGB+热像）；结束后派狗按钮 409。数据 `wip/data/inspection_e2e/20261221_071819/`、报告 `runs/inspections/`。
  - **单测**：1289 通过、12 跳过（临时目录需在仓库外，否则 `test_builder_writes_logical_paths_when_roots_point_elsewhere` 误报）。
  - **未验证**：manual 席位与超时只有单测；回放源不形成巡检；派狗录像只在保存时落盘（本轮均未保存）。
  - **下一步**：用户提供每个复检点能覆盖的部件（`covers`），之后可接第一个 AgentPolicy。
  - **独立审查（Codex，`device-codex`，ao standalone-2）后修复，`c42d541`**：(1) 过车后派狗且保存时写 manifest 报 `TypeError: dict() got multiple values for keyword argument 'pass_id'`（探针 15/15 但 kit.log 有错，探针此前不检查），删重复参数，探针新增「保存的任务录制无错」检查，`mission_after_pass3` 实测落盘；(2) 派狗按钮只答操作员席位；(3) 派狗线程发送前复查巡检仍有效，仿真断连即中止巡检；(4) 等待精确的最后扫描边界，判断从全部结果中按封存时刻事后选取；(5) 席位拿视图副本；报告原子写入后才标记已巡检；任务结果区分回坞与 `evidence_obtained`/`recording_errors`。单测 1294 通过、12 跳过。未采纳或仅记录：任务本身无墙钟上限（依赖仿真侧 mission_wall_timeout_s 与断连中止）；与旧「首个告警即派」不再等价（现判封存时的最终告警，这是 AMIP 的本意）；AMIP §17 两个必测场景（热图晚到、复检无有效图）未做。

### 2026-12-21（续）删除渲染延迟机制；修机器狗 PTZ 热像存图

**改动**（本地 `main`）：`cb00203` 删除 `sim/acquisition/render_latency.py`、`capture.render_latency`、`--render-latency`、`probe_event_updates` 及所有过车循环中的探针钩子与延迟扣减（41 文件，+95/−996）；新录制不再写 `render_latency_s` / `delivered_sim_t` / `time_base.render_latency`；演示相机偏移移至 `presentation.live.frame_lag_updates: 2`；保留离线检查 `tools/check_render_latency.py`（`_stamp_shift` 对无 `delivered_sim_t` 的录制返回 0）。`69a8f0c` PTZ 热像航点 PNG 改用 `portal_core.sensors.thermal.encode_png16`：Pillow 13.0.0（Isaac 6.3 自带）对 uint16 + `mode='I;16'` 报 "Invalid mode for data type"，此前每个航点的辐射 PNG 都未落盘而任务仍报 captured。

**依据**：物理钟上仪器 writer 路径实测 0 个 update（12-21 上一条）；用户决定删除整套机制。

**实测（仿真）**：L0 1281 OK / 12 skipped；short-pass 11/11、mission-short 13/13（`wip/data/clock_migration/probe_*.log`）；热像修复后 mission-short 16/16，`wp_1_thermal.png` I;16 640×512、原始值 29286–29342。完整过车 `pass_20261221_042817` 与删除前 `pass_20261221_040451` 的 rgb_top 134 帧 `sim_t` 逐帧相同；融合：告警同为 `bearing_overheat @ axle_1_left` conf 1.0，热点 70.68 °C / 73 体素，RGB 覆盖 0.8770（前 0.8790），热像 0.4586（前 0.4628），累积点 19036（前 18824；时间戳相同，差异来自两次运行的 LiDAR 每圈点数 116811–117297 vs 116807–117286，推断为 RTX 回波的运行间差异）。旧录制 `pass_20261221_031259` 回放结果与原 fusion.log 逐项相同；`check_render_latency` 两遍 LiDAR 偏移均为 [0, 0] ms。

**未验证**：演示相机帧时间戳未读回核对。

**下一步**：无阻塞项；下次 Isaac 升级时用 `sim/capture.py --motion steps` + `tools/check_render_latency.py` 复核时间戳。

### 2026-12-21 仿真改为单一时钟（物理钟）+ 会话级唯一物理场景 + 配置化渲染延迟

**改动**（本地 `main`，未推送）：`41c2d26` 事件时刻改读物理钟（`sim/runtime.py` `sim_now()`；`drive_pass` 注入时钟；`delivered_timeline_s` → `delivered_sim_s`；manifest `time_base.clock = physics`）；`5992d47` `capture.render_latency.mode: apply|measure` + `writer_updates: 0` / `get_data_updates: 2`，每遍过车不再跑探针；`c954e28` 两条会话在首次 `play()` 前建唯一 `/World/PhysicsScene`（480 Hz），派狗/回坞只增删碰撞体、放开/停住机器狗并 `invalidate_physics` + `initialize_physics`，删除 `remove_physics_scene` / `physics_scene_removed`；`DockedRobotHold` 增加 `kinematicEnabled`。38 个文件，+707/−515。

**依据**：
- Isaac 6.3 重跑 `wip/explore/z_phase_origin.py`（0/60/120/240/480 Hz）：`play()` 后首次 update 多 2 个物理步，与 6.2 逐项一致（6.2 结果存 `wip/explore/z_phase_origin_6.2/`）；源码 `simulation_manager.py:834/866` 两次 `simulate()`。
- 原型（`wip/explore/candidate_z_validate.py`，可逆 monkeypatch）：生产停坞方式在场景常驻时下坠 25.12 m、派狗报 `Pattern '/World/Robot/body' did not match`；kinematic 停坞 + 派狗重解析后 3/3 任务成功但回坞再停住下坠 5.86 m；回坞后也重解析 → 3 遍 0.0 m。记录见 `wip/explore/RUN_physics_clock.md`。

**实测（仿真，RTX 5080）**：
- L0 全套 1302 OK / 12 skipped（`wip/data/clock_migration/l0_final.log`）；`tools/sim_probe.py` short-pass 13/13、mission-short 16/16。
- 同进程 3 遍、每遍派狗回坞（`wip/explore/clock_u3_three_passes.py` → `wip/data/clock_migration/u3_three_passes/report.json`）：场景始终 1 个 480 Hz；物理 480.0 步/s；停坞/回坞后连杆位移 0.0 m；回坞偏差 0.102–0.104 m；RGB 19.98 Hz、热像 29.93–30.07 Hz；每遍落盘 RGB 22、热像 33 帧；派狗重解析后闸门 anomalies 0；派狗 93.0–94.5 ms/update（基线 mission-short 822.6）；每次重解析物理钟 +0.004166667 s。
- 告警对比（`sim/capture.py` 完整过车 + `tools/run_fusion.py --replay --rate 0`）：基线 `pass_20261221_031259`（HEAD `9e52c30`）vs 改后 `pass_20261221_040451`：告警均为 `bearing_overheat @ axle_1_left` conf 1.0、证据 lidar_left/thermal_left/thermal_right；热点 70.68 → 70.69 °C、温升 43.83 → 43.85 °C、体素 78 → 73、质心差约 2 mm；RGB 着色覆盖 0.8729 → 0.8790；热像覆盖 0.4421 → 0.4628；累积点 19436 → 18824（−3.1 %，未单独解释）。

**未解决**：measure 模式在 480 Hz 场景下多 tick 路径失败（`wip/data/clock_migration/u3_short_pass_measure/probe.json`："4 probe changes for 3 pose changes"；多 tick 帧显示插值位置）；writer 路径测得 0。L0 中 2 个错误源于 `%TEMP%\portal_sim_physx_schema` 旧缓存指向 6.2 路径（`tests/fixtures/usd.py` 只在缺失时写），清缓存后通过。

**下一步**：让 measure 模式的探针按秒判定并接受插值帧（`wip/explore/fractional_latency.py`），使"单独复核延迟"在 480 Hz 下对所有路径有效。

### 2026-12-20 L2 端到端验收暴露的四个缺陷（A/B/C 与过车窗派狗时机）

- **背景**：六阶段重构收官后按出厂默认配置跑完整 L2（`pass_20261220_132624`，33 分钟墙钟）。核心链路全通——自动派狗、`wp_1`/`wp_2` 均 `captured`、自主回坞、模拟器 exit 0、7 路 MP4 容器字节全中（`ptz_rgb` 1920×1080、`ptz_thermal` 640×512、门架 RGB 1224×1024、热像 640×480）、离线回放 `v_est_final -0.2515 m/s` 与 `bearing_overheat @ axle_1_left` 复现、切源后不误派狗。验收过程本身查出四个真缺陷。
- **提交 `9bf3da2`（A/B/C）**：
  - **A 可观测性**：`RobotDispatcher.stats()` 写了但全仓零调用，`FusionWorker.previews_dropped` 也没有任何 HTTP 端点暴露，验收第 2、4 项的 `previews_dropped > 0` 与 `refused_not_live > 0` 只能靠单测佐证。`Gateway.stats()` 现带 `robot` 与 `fusion.previews_dropped`（进 `/api/snapshot` 的 `gateway` 块与 `health` 事件）。`previews_dropped` 用 `getattr` 读：fusion 槽位是鸭子类型，`test_hub.py` 的 `RecordingFusion` 替身只实现 `stats()` 用到的接口，直接取属性会让全套 L0 报 2 errors（已实际踩到）。
  - **B 主入口 `kit.log`**：只有 `tools/sim_probe.py` 传了 `kit_log_path`，`sim/live.py` 与 `sim/capture.py` 都没有，所以最该留证据的 L2 运行把 Kit 的错误、3DGS splat 数与 PhysX 警告丢在用户 profile 里，`~/.nvidia-omniverse/logs/Kit/Isaac-Sim Full/6.2/` 当天一份都没有。两个入口现按墙钟命名写到 `runs/sim_live_logs/kit_*.log`，退出时打印 `scan_kit_log()` 摘要（必须在 `finally` 里：`run_and_close` 关 Kit 时结束进程）。实跑验证：`kit.log: 8823 lines, Info 5404, Warning 45`、**0 Error**、`3DGS loaded: /World/Environment/room/Splats count=994957`。
  - **C `loop_timing` 负值**：manifest 报 `other_ms_per_update: -742.37`。根因不是分母错配——两个 `updates` 各自正确（`capture_diagnostics.updates` 465 只数过车窗内的步，`loop_timing.updates` 1348 数每次 `cap.timed_update`）——而是**两个时钟量的不是同一批步**：`mission_coordinator.step()` 每步都 `cap.timed_update`，但跑在 pass 循环外，`p['wall_step']` 完全不动，于是 1348 次更新在内部测得 1018 s 而外部墙钟只有 17.54 s。MISSION 分支现与 RUNNING 分支同样计时；新增 `unmeasured_split()`（`sim/liveview/manifest.py`，无 Isaac 依赖故 L0 可测）在两者仍不匹配时返回 `None` 加说明而非发布负时长。实跑 `pass_20261220_143132`：`other_ms_per_update 1.408`，`measured + other` 与 `wall_ms_per_update` 113.894 完全对上。
  - **验证**：L0 1258 → **1270 passed / 7 skipped / 0 failures**。每个守卫都做了变异验证：种回旧减法精确复现 `-742.374` 并挂掉 3 个测试；删掉任一 stats 键挂掉 4 个；把 `previews_dropped` 写死 0 报 `0 != 2`。验证用的 `pass_20261220_143132`（1.2 GB）与其 kit.log 已删除。
- **提交 `aecaae7`（过车窗内派狗改排队，[USER 2026-12-20] 方案 A）**：
  - **现象**：告警落在 `t=2.17 s`，而过车窗是 `1.0 → 7.4 s`（+`tail_s` 到 7.7）。原行为当场放狗，两件事同时发生：`mission_coordinator.py` 提前封口；中途建 `PhysicsScene`（8 substeps/update）打乱 multi-tick 渲染节拍。
  - **实测损失**（逐帧核对 `frames.json`，非推断）：`rgb_top` 在 `t=2.267` 之前是**干净的 0.050 s 节拍、零丢帧**，其后塌到 **0.25–0.30 s** 并持续到过车窗结束，134 帧只留 46；`thermal_*` 201 留 59；`lidar_*` 只写 12 圈并停在 `t=2.067`。注意相机并未停录（时间戳一直到 7.667），是节拍被物理拖垮，与"提前截断"不同。
  - **改法**：`RUNNING` 且 `p['updates'] < p['n_updates']` 时收到 `mission` → 记 `pending_mission`、ack `ok: true, queued: true`（幂等，带 `already_queued` 与 `updates_remaining`），**状态保持 `running`**（`CommandDispatcher.apply` 在 `applied['queued']` 时不推进状态）；窗口关闭那一步在 pass 被写出之前 `_dispatch_pending_mission()`：先封口（理由改为"the cart finished its window"）再放狗，失败则记日志、清空排队、让 pass 正常写完。`reset`/`shutdown` 取消排队，`_start_pass` 清空排队。窗口已关或无 pass 时行为完全不变。`mission_coordinator.start_capture` 不再自行封口（`_seal_recording` 本就幂等）。网关侧只改日志措辞（排队仍算一次 dispatch，`dispatched_pass` 的占用仍成立）。
  - **L1 实测**（`fast_smoke`，经 `CommandDispatcher` 驱动真实 `LiveSession`——注意 `sim_probe.py` 的 `mission-short` 直接调 `session._start_mission()`，**绕过命令路径因而测不到排队**）：update 72/129（`sim_t=1.200 s`）派狗 → ack `queued: true, updates_remaining: 57`、`state=running`、`sealed=False`；窗口关闭 → `sealed=True`、`state=mission`；`wp_1` 拍照成功、mission 288 步结束。manifest：五路门架 **`frames_missing` 全为 0**（22/22、22/22、22/22、33/33、33/33），`rgb_top` 21 个间隔**全部恰为 0.050 s**，封口理由 `the cart finished its window`，`loop_timing` 无负值。
  - **一处如实说明**：该验证脚本在 mission 结束后又手动调了一次 `_finish_pass`，而生产代码此时已经写完 pass，于是 `writer.finish()` 的 `open('x')` 抛 `FileExistsError` 并留下 `INCOMPLETE.json`，kit.log 里那 1 条 Error 就是它。`manifest.json` 本身完整（`completed: true`），上述数字都取自它。这是验证脚本的缺陷，不是产品代码的。
  - **测试**：L0 1270 → **1299 passed / 7 skipped / 0 failures**（+29）。`test_recording_seal.py` 里钉死旧决定的 `test_dispatching_seals_even_mid_window` 被改写为 `test_a_dispatch_no_longer_seals_at_the_alert` 并补了两条顺序守卫，而不是删掉。变异验证：去掉状态守卫 → `'mission' != 'running'`；整段去掉排队（即旧行为）→ 7 个测试红。
  - **产物**：`wip/data/plan_a/`（197 MB，未跟踪），`wip/explore/verify_plan_a.py`。

### 2026-12-20 全仓六阶段重构（Phase 1–6，23 个本地提交，未推送）

按 `wip/REFACTORING_PLAN.md` 逐 Commit 执行，每个 Phase 结束后汇报并等用户确认再继续。实现者 Claude，
用户逐阶段评审（Phase 1 两轮、2–6 各一轮）。**红线**：不 push / merge / rebase / reset；不动
`assets/environments/projectroom/scan/` 与冻结小车 `assets/subjects/rail_cart/rail_cart.usd`；保持
`Config.as_dict()`、`manifest.json`（含旧录制回放）、`/api/config`、`/api/events`、`/api/control` 向后兼容。

**验证分层**（本次确立并写进 ENGINEERING_STANDARDS §4）：L0 全套非 Isaac 单测每个 Commit 必跑；
L1 `tools/sim_probe.py`（1–3 min）用于 `sim/` 与渲染改动；L2 完整演示只在里程碑验收跑一次。
以下数字凡标 L1 者均为探针实测，**不是**完整演示。

#### 各阶段提交与内容

| Phase | 提交 | 内容 |
|---|---|---|
| 1 | `32cc6cf` `4c2f3d8` | `config/sensors/sensors.yaml` 按设备拆成 rgb/thermal/lidar/acoustic/ptz；`SECTION_DIRS` 与 `section_path()` 删除，改为 `discover()` 遍历 `config/`；分片文件进 manifest 哈希 |
| 2 | `9edea54` `56c3c8c` `f53ffca` `1218ffd` `c6e006d` | 新增 L1 探针套件与 `config/env/fast_smoke.yaml`；抽出 `camera_common`/`LidarCapture`/`PoseTrack`/payload 计账；龙门录制封口；拆 `LiveSession` 与 `MissionPhase` |
| 3 | `1ead88d` `f442f52` | 融合层去重：投影、帧存、体素环存、3D 连通域各只剩一份；`VoxelModalityStage` 可插拔注册表 + `StageObserver` + 模态无关 `Decision` |
| 4 | `04190ae` | 后端按页精确订阅、机器狗 PTZ 订阅、live-only 自动派狗；网关解耦为 `subscriptions`/`robot_dispatch`/`calibration_meta`/`sources.protocol` |
| 5 | `8f67862` `9bf7843` | 前端：先修真实 bug 与清死代码，再拆 11 个模块、断两处跨页调用 |
| 6 | `bd67eff` | `evaluation/icp_benchmark.py`(1340) → `evaluation/icp/` 六模块；小车 `refinement.py` → 四模块；离线回放改库函数；`--output-root` 统一 |

#### 等价性证明（"搬家"的代码必须逐字节一致）

- **AST 逐定义比对**（`wip/explore/prove_carve.py`）：把拆分前的文件从 `git HEAD` 取出，按顶层定义逐个与拆分后比对。
  `icp_benchmark.py` 的 26 个定义、`colour_accuracy.py` 的 8 个、`refinement.py` 的 6 个，**除有意重写的
  `main`/`run_pass_suite` 外全部逐字节相同**。这个检查当场抓到两处真缺陷：`truth_alignment` 被切掉了最后两行
  （返回值丢了，导入正常、语法正常，只有跑到尾部的测试才会发现），以及 `score()` 尾部多了一行不可达代码。
- **数值等价**（`wip/explore/prove_icp_split.py`）：拆分前后的 SE(3) 代数在 500 组随机位姿 + 200 组随机真值序列上
  对拍，`project_se3`/`invert_se3`/`se3_log`/`se3_exp`/`deskew`/`pose_to_cart_state`/`truth_at`
  **最大绝对差 0.000e+00**。
- **前端加载模拟**（`wip/explore/check_browser_load.js`）：在 DOM 桩沙箱里按 `index.html` 的顺序加载全部 25 个脚本，
  25/25 成功、0 个渲染函数缺失。
- **相机约定对拍**：`pointcloud_view.js` 改用 `Projection.makeOrbitCamera` 前，先用 400 组随机相机 × 40 个点验证，
  15 297 次投影最大差 **2.547e-10 px**、相机后方判定零分歧。（第一次对拍报 14 492/14 492 全不一致、最差 7.5e+4 px，
  查下去是我自己猜错了约定——两边本就一致。记下来是因为"先对拍再相信"正是它的价值。）

#### 本次查出并修复的真实缺陷

1. `frontend/render/stage3d.js` 比较 `inst.mount === 'beam_center'`，而 schema 里是 `'beam_underside'`，
   `beam_center` 这个名字项目里从未存在 —— 该分支**永远为假**，唯一装在横梁下的 `rgb_top` 一直按侧面相机的平面深度画。
2. 回放路径上机器狗帧同时带 `robot` 与 `instrument`，而前端先匹配 `instrument`，于是机器狗帧被当成仪器帧处理。
3. `frontend/pages/robot_page.js` 读 `got.entry.waypoint_id`，但 `backend/state.py::_build_frame_payload`
   早已把 entry 摊平，`payload.entry` 根本不存在 —— 航点号与保存状态一直是空的。
4. `evaluation/motion_robustness.py` 手搓 portal 映射时漏了 `length_x`，正是 `portal_core/config/views.py`
   存在的原因（它记录的 `KeyError: portal.cart is missing ['length_x']`）；该文件今天不炸只因为自己把分割关掉了。
5. **两个守卫测试早已失效**：`test_views.py` 的调用者清单写死四个路径，其中 `evaluation/icp_benchmark.py`
   在拆分后已不含该调用，守卫对着一个没有该调用的文件"通过"；`test_module_imports.py` 的入口脚本 `--help`
   测试以仓库根为 cwd，所以 `sys.path` 本来就有仓库根。两者都改成从源码派生清单 / 从别处 cwd 运行。
   第 4 条就是前者改完后查出来的。
6. PTZ 视频参数回退到另一台设备：云台继承龙门相机码率、热像头继承 RGB 分辨率；关掉龙门 RGB 视频会把全部关掉。
7. 配置分片后 `Config.hashes()` 只返回父文件，编辑 `lidar.yaml`/`ptz.yaml` 不改变 manifest 的 `config_sha16` ——
   记录"哪份配置产出了这遍录制"的哈希会完全漏掉该次编辑。
8. `truth_alignment` 被切掉返回语句、`score()` 尾部多一行不可达代码（上面 AST 比对抓到的）。
9. 我自己在 Phase 6 中途写坏过 `sim/capture.py` / `sim/live.py`：把 `portal_core` 的导入放到了 `sys.path`
   守卫之前，从非仓库根目录启动即 `ModuleNotFoundError`。加固后的入口脚本测试抓到了它（**用"种回缺陷"验证过**：
   删掉路径守卫，测试带完整 traceback 报错）。最终解法是把守卫与导入都收进 `parse_args()` ——
   因为 `tests/architecture/test_isaac_isolation.py` 还要求这两个场景层入口脚本的模块顶层无副作用，
   两个约束同时满足。

#### 新增的守卫测试（防止回退）

- `tests/unit/frontend/test_page_wiring.py::ModuleBoundaries`：页面之间不互相调用；`render/`、`logic/` 不向上够页面；
  `logic/` 只依赖 `logic/`；拆开的文件没合回去；没有文件重新长成大杂烩（500 行上限）；viewer 不加载任何外部资源。
  **用"种缺陷"验证非空洞**：往 `stage_overlays.js` 里植入 `if (false) renderFocus();`，测试准确报出
  `render/stage_overlays.js uses renderFocus from pages/sensors_page.js`。
- `tests/unit/portal_core/config/test_cli.py`（10 项）：`--output-root` 只有一处声明、一处构造；
  清单从源码派生（AST 找 `add_argument('--output-root')`，因此 `tools/thermal_batch.py` 在命令行里**传递**该参数
  不会被误判为声明）。
- `tests/unit/sim/scene_builder/test_frozen_asset.py`：`sim/scene_builder/cart/` 下每个生成模块都必须在
  `CART_SOURCE_FILES` 里 —— 否则改轮廓或外观烘焙将不再把冻结小车标记为过期。
- `tests/unit/evaluation/test_surface_match.py`(6)、`tests/unit/sim/scene_builder/test_uv_atlas.py`(9)、
  `tests/unit/portal_core/runs/test_replay.py`(10)、`tests/unit/fusion/test_replay.py`(5)。
  `build_atlas` 在拆分前**根本无法被单测触及**（它在一个 import pxr 的模块里）；拆出 `uv_atlas.py` 并加入
  `PURE_SIM_MODULES` 后才有了这 9 项。

#### 架构变化

- `portal_core/runs/replay.py`（合并与定速）+ `fusion/replay.py`（跑融合并落盘）。
  `evaluation/thermal_accuracy.py` 原先 `subprocess.run([sys.executable, 'tools/run_fusion.py', ...])`：
  无法被测试驱动，失败只表现为 `CalledProcessError`（真 traceback 埋在被捕获的 stderr 里），还让
  `evaluation/` 依赖入口层 `tools/`。拆成两个文件是因为层规则：`portal_core` 不得 import `fusion`，
  这一点由 `tests/architecture/test_layer_dependencies.py` 当场拦下（我第一版写在一个文件里，被它驳回）。
- `Run.iter_scans` 与 `tools/run_fusion.py` 的 `iter_scans_and_frames` 原是两份几乎相同的时间合并迭代器，
  现在共用 `iter_replay`。
- `evaluation/surface_match.py`：`thermal_accuracy.py` 原先用函数内 `from evaluation.colour_accuracy import ...`
  借用另一个评估脚本的几何匹配。
- `portal_core/config/cli.py`：八个入口各自声明 `--output-root` 并手搓同一个 override，边界行为还不一致
  （四处 `if a.output_root`，于是 `--output-root ''` 被当成"没给"而静默回退；两处 `is not None`；两处 required）。

#### 规模（重构前 `8f67862~21` → 后 `bd67eff`）

跟踪文件 429 → 540；Python 321 → 415（生产 166 → 228、测试 155 → 187）；生产 26 061 → 31 146 行，
测试 16 056 → 22 447 行；前端 JS 14 → 25 个文件、4 095 → 4 560 行。
**最大单文件 1 350 行 → 944 行**（且 944 行的 `tools/sim_probe.py` 是本次新增的 L1 探针工具，不是遗留大文件）；
原前三大 `icp_benchmark.py`(1350) / `sim/liveview/session.py`(1028) / `fusion_logic.js`(811)
现为 入口 97 行 + 6 模块 / 722 行 / 466 行。

**刻意不拆**：`sim/acquisition/session.py`(608)、`sim/liveview/session.py`(722)、`fusion_logic.js`(466)、
`projection.js`(416) 各自只讲一件事，按用户 Phase 2 对 `session.py` 的裁定不为凑行数硬拆；
前端 500 行上限测试里写明了这条理由。

#### 验证结果

- **L0 全套**：重构前 1185 passed / 7 skipped；**最终 1243 passed / 7 skipped / 0 failures（148–162 s）**。
  每个 Commit 提交前均跑过一次全套。
- **L1 探针**：Phase 2 期间用 `--mode mission-short`、`short-pass`、`ptz-video` 验证；用户亲自复核
  `probe.json`、`ptz_rgb.png`(1920×1080)、`ptz_thermal.png`(640×512)、3DGS 994 957 splats 与小车渲染正常。
- **冻结资产未动**：`assets/subjects/rail_cart/rail_cart.usd` md5 `46d75d430cd9035253d60ae0ce28cae1`，
  `git status assets/` 全程为空。顺带查明：该资产记录的签名**在本次重构开始前就已对 3/5 个生成文件过期**
  （`cart_model.yaml`、`cart_refinement.py`、`scene/cart.py`），是早先几个阶段编辑留下的；
  `cart_source_hashes` 只**告警**、从不重建，所以这不是本次引入的，也不影响使用。
- **未验证**：L2 完整演示本轮未跑（用户未要求）；重构后未重新冻结小车。

#### 下一步

用户确认本次重构收口后，若要让冻结小车的签名重新一致，需批准跑一次 `sim\scene.py --rebuild-cart`
（约 134 s Isaac），并按 2026-12-17 的做法用 `Sdf.Layer.ExportToString()` 文本比对确认只有哈希字段变化。
在那之前，`portal_sim:cart_sources` 的告警属已知且无害。


### 2026-12-20（续）PTZ 丢帧修复后的五项收尾：热像量程、1080p 云台、过车封口、mission.json

全程在 `main` 上本地提交，未 push。承接 `0f2aa84`（PTZ 视频走 multi-tick）。按 [USER 2026-12-20] 的五项清单一次做完，
最后用一次 1080p 完整 live mission 统一验证。

#### 1. 热像预览量程 15→85 °C（`ba68671`）

`config/sensors/sensors.yaml` `sensors.thermal.preview.range_c` 由 `[15.0, 80.0]` 改为 `[15.0, 85.0]`。
**只影响伪彩预览/视频**：PNG16 辐射数据、fusion 的温度、热点阈值读的都是实测温度，不读这个量程。

按要求审计了三条 NVENC 编码路径，**全部已从配置读 `range_c` 与 `palette`，没有任何一条硬编码自己的量程**，
因此只改了配置值：

| 视频 | 读取处 |
|---|---|
| `thermal_left.mp4` / `thermal_right.mp4` | `sim/acquisition/thermal.py:308`（`_submit_video` → `colourise(observed_c, pv['range_c'], …)`） |
| `ptz_thermal.mp4` | `sim/liveview/mission_phase.py:233` 组装 → `sim/scene_builder/robot/capture.py:308` |

#### 2. 云台 RGB 降到 1080p，仍 30 Hz（`4d81c24`）

`config/platforms/robot.yaml` `3840×2160 → 1920×1080`，`ptz.video.rate_hz` 保持 30 Hz；
`portal_core/config/schema/robot.py` 的 schema 默认同步跟下来，免得默认构造又回到 4K。
原因是 4K 头单独按 30 Hz multi-tick 渲染让 live mission 慢到没法等（`pass_20261219_200305` 即为此中止）。
`tests/unit/sim/scene_builder/test_instruments.py:31,34` 里剩下的两处 `3840, 2160` 是 `add_camera` 幂等性检查的
任意入参，与这个头无关，未动。

#### 3. 过车结束/派狗即封口龙门录制（`36fe14b`）

**问题**：`pass_20261219_182725` 里小车停稳后，五台 portal 相机与两台龙门 LiDAR 还在录整场任务 ——
龙门视频尾巴拖了几十秒静止画面（按播放速率看就是快进），每侧 LiDAR 写了 1274 帧站着不动的扫描，
**离线融合回放因此判定根本没有车经过**（`v_est_final: -0.002 m/s`，`defects: []`）。

**改法**：小车出窗或派出机器狗（以先到者为准）即封口，之后龙门不再写视频、不再写扫描，由机器狗的
`ptz_*.mp4` 接棒。

**前端实时显示按要求保留**：封口只停写盘。`CaptureSession` 新增 `processes_scan()` 与 `keeps_scan()` 并列 ——
离线两者同义，live 会话把它们拆开：封口后的扫描**照常算回波、照常 publish**，
浏览器 3D 点云在整个任务期间仍实时看到机器狗走动，只有落盘停了。
manifest 记 `gantry_sealed` 与 `gantry_sealed_scans_published_not_written`，使“封口”与“坏掉”读起来不一样。

PROJECT_SPEC「相机数据的两条流」不受影响：封口缩短的是视频，无损抓拍该怎么门控还怎么门控。

#### 4. 两个小缺口

- **`robot/mission.json` 缺失（`83ca0b8`）**：`portal_core.robot.trigger.write_mission` 写好了、测过了、
  `mission_phase.py` 与 `session.py` 的注释都写明会写它 —— **但没有任何生产代码调用过它**。没报错，因为没人问。
  现由 `MissionPhase.close()` 在释放 driver 之前写出。`trigger.alert` 取 `None` 是如实记账：live 派狗走的是
  `mission` 命令，不带 alert（按下按钮的那条 alert 在网关手里），在这里编一个就是伪造证据。
- **`rgb_top` seq 0–14 的 `render_latency_s = 0.0`（无需修复）**：这是预期的预热行为，不是漏打戳。
  探针解析前该字段就是 0（`session.py:515-537` 在 `probe.ready()` 后才写入），而探针最后一个互质事件是第 29 次更新。
  决定性证据：**被保留的帧（`frames.json`）里五台相机零个零延迟帧**，保留窗口都从 `sim_t ≥ 1.000`（即 `warmup_s`）起，
  而所有零延迟帧都在 `sim_t ≤ 0.833`。它们只存在于视频索引里 —— 视频有意从第一次更新就开始录。

#### 5. 验证中发现并修掉的两处（`1a3aecb`）

第一次 1080p 实跑（`pass_20261219_203305`）暴露出两件事，都已修并补测：

- **`ptz_thermal` 视频 607/607 帧全部 rejected**，报 `instance image must be (H, W), got ()`。分割标注器返回的是
  `{'data': ids, 'info': {...}}`，对这个 dict 直接 `np.asarray` 得到 0 维 object 数组，`.size` 为 1，
  于是躲过空缓冲检查、改在合成器里炸。按 `read()` 一直以来的拆法拆开即可。**这是 `0f2aa84` 自身的回归**
  （把该路径改走标注器时没跟上 `read()` 的处理方式），航点静态图始终不受影响。
  `video_id_to_path` 同样是空的、从未被填过 —— 即便 id 形状对了，合成器也认不出哪个实例是热轴承，现从同一份载荷里取。
- **manifest 没有 `robot` 键**：整场派狗的 pass，清单里只字不提机器狗。现在把任务摘要跨 teardown 留存并写入，
  附指向 `robot/mission.json` 的指针。写之前先验证可序列化：manifest 没有兜底编码器，
  一个上报字段不该有本事让整遍 pass 的清单写不出来。

#### 6. 统一验证：`pass_20261219_205719`（1080p 完整 live mission）

| 检查项 | 结果 |
|---|---|
| PTZ 视频丢帧 | **`ptz_rgb` 607/607、`ptz_thermal` 607/607，零丢帧**（`empty_buffer`/`not_renderable`/`rejected` 全 0） |
| 视频时长 vs mission 仿真时长 | **逐帧相等**：1214 更新 / 60 Hz = 20.233 s；607 帧 / 30 Hz = 20.233 s |
| 龙门视频尾巴 | 三路 RGB 各 **131 帧 @ 20 fps = 6.6 s**，拖尾消失 |
| 龙门 LiDAR | 每侧 **kept 56**（原 1274）；`gantry_sealed_scans_published_not_written: 2438` —— 这 2438 帧照常推给了前端 |
| 离线融合回放 | **检出 `bearing_overheat @ axle_1_left`，confidence 1.0**；`v_est_final −0.251 m/s`、`accumulated_points 10840`、`scans_mapped 41`（原 `[]` / `−0.002` / `1596` / `1`） |
| 热点可见性 | 热像视频肉眼可见亮橙热斑且有内部结构、未顶到调色板上限（`thermal_left` 峰值亮度 163、顶端像素占 0.004 %）；`ptz_thermal` 607 帧中 **124 帧含热斑**，峰值 156（航点特写帧，见下） |
| `robot/mission.json` | **落盘**，`outcomes {wp_1: captured, wp_2: captured}`、`finished true`、physics 8.04 步/更新 |
| manifest `robot` 键 | **有**，含 `payload_video_delivery`、`captures`、`mission_record` 指针 |
| 九路传感器 | 未受影响：三路 RGB 各 117 帧、两路热像各 174 帧、两侧 LiDAR 0 写错误 |

热点峰值 70.7 °C、`delta_c` 46.3 °C，匹配到 `bearing_1_left`（`part_distance_m` 0.0）。

**一处自我更正**：中途我依据两张抽样帧（第 80、420 帧）判断 `ptz_thermal` 视频“整体发平、没有热斑”，
是错的 —— 逐帧扫描全部 607 帧后，124 帧含热斑、峰值 156。那两帧只是机器狗行进途中对着空地的冷画面。
单测与逐帧扫描脚本（`wip/explore/_scanvid.py`）保留。

#### 7. 测试

新增 `tests/unit/sim/liveview/test_recording_seal.py`（25 条）与 `test_mission_record_written.py`（13 条），
`test_payload_video.py` 补 4 条（`SegmentationPayload`）。封口的扫描判定不是抄写注释，而是把
`_LiveCapture.keeps_scan` / `processes_scan` 的真实源码从语法树里取出来执行。
**反向验证**：把 `processes_scan` 门控、派狗封口、dict 拆包、`mission.json` 调用分别改回旧样子，
对应用例确实失败。全套非 Isaac 单测 **784 通过 / 9 跳过**（本轮前 742）。

#### 8. 未做（用户已明确本轮不强加）

云台 slew 平滑。丢帧既然修净、视频时长又与 mission 逐帧相等，**余下的硬切只剩云台瞬移这一项**，
修法记在 `wip/explore/FINDINGS_ptz_hardcuts.md`。


### 2026-12-20 关闭 Headless 默认 Viewport：渲染确实省下，但整遍过车无 RTF 收益且 p95 变差

分支 `perf/disable-default-viewport`（从 `main` 切出，全程本地，未 push）。

#### 1. 前提成立：默认 Viewport 在白渲

Headless 下 Kit 仍创建一个 1280×720 的 active viewport，并每次 app update 把舞台渲一遍，叠在配置好的传感器之上。
项目里**没有任何代码读它**：九路仪器与演示相机各自持有 Replicator render product（`sim/liveview/session.py:200`），
全仓无 `get_active_viewport` 调用（grep `sim/`、`portal_core/`、`tools/`）。
这也解释了 12-19 `multitick_cadence.py` 里那多出来的约 1 次/更新渲染。

关闭方式用 Isaac 自带的 `disable_viewport_updates`（`DEFAULT_LAUNCHER_CONFIG` 键，`SimulationApp` 内部置
`updates_enabled = False`），**且其本身就按 `headless` 自我门控**（`simulation_app.py:350`），GUI 模式从结构上
不可能受影响。它是 launcher 键，因此与 `MULTITICK_ARGS` 不同——放 `launch_config`，不走命令行。

#### 2. 空载探针（`wip/explore/viewport_cost.py`，真实舞台、3 路 RGB 20 Hz tick、挂 writer、播放时间线、120 步）

| viewport | 渲染次数/更新 | 每相机 | 目标 20/60 | 步均 |
|---|---|---|---|---|
| on | 2.000 | 0.6667 | 0.3333 | 32.95 ms |
| off | 0.975 | **0.3250** | 0.3333 | **24.63 ms** |

关掉后渲染器**正好只做配置要求的工作量，一次不多**，孤立看是干净的 −8.3 ms/步。

#### 3. 整遍过车：开销确实省下，但 RTF 不动、p95 变差（各两遍，同机连续）

| 指标 | viewport ON | viewport OFF | Δ |
|---|---|---|---|
| `render_and_engine_ms_per_update` | 106.98, 105.55 | 101.05, 100.68 | **−5.40** |
| 步长 p50 | 164.41, 160.29 | 154.27, 155.26 | **−7.59** |
| 步长 p95 | 215.78, 211.87 | 264.32, 251.56 | **+44.12** |
| **RTF** | 0.1101, 0.1116 | 0.1103, 0.1111 | **−0.000** |
| wall ms/更新 | 150.14, 148.02 | 149.87, 148.75 | +0.23 |

两组在**每一行上都不重叠**，因此均非运行间噪声（空载噪声约 1.6 %）。

**原因**：这一遍不是渲染瓶颈。`lidar.returns` 单项 ~122 ms p50，而 `app_update` 约 145 ms。省掉 1280×720 的渲染
等于把 GPU 时间还给一个用不上它的流程，步骤只是重排；腾出的 GPU 让回波处理更容易扎堆，p95 恶化正源于此
（`returns.gs_returns` p95 +21 ms、`raycast.static` +14 ms、`lidar.returns` +21 ms，方向一致）。

#### 4. 无副作用（两遍均验证）

`render_latency` 三路一致：writer 2 次、**get_data 1 次**（该路径即演示相机路径）、多 tick 20 Hz 2 次、30 Hz 2 次。
3 路 RGB 各 134/134、0 缺、0 `same_slot`、0 空 buffer，dt 恒 0.050000 s；2 路热像各 201/201；
2 路 LiDAR 各 67 圈、**0 空输出**、时间单调、无无回波环；`gs_returns` 替换约 635 万点、`same_prim` 比例一致。
图像 0 黑帧、抽样全部互异、均值与标准差相差 < 0.3 %。单测 **730 通过、9 跳过**（新增 3 条钉住
`disable_viewport_updates`、`extra_args` 与 `headless` 透传）。

机器狗 mission 当时未验证（只在 live 会话里跑，headless 过车走不到），**已于同日 live 实测补齐**，见下节
「关闭默认 Viewport 的 live 会话实测」。演示相机已由探针 get_data 路径覆盖。

#### 5. 结论

[USER 2026-12-20] 在知悉 p95 代价后决定**合入**：不该渲的东西不该渲，GUI 结构上不受影响，
且 live 会话（由查看器而非 LiDAR 定节拍）正是真正会受益的渲染瓶颈场景。p95 代价已写入
`docs/SENSOR_FUSION.md`、本页与 `sim/runtime.py` 的注释，`tests/unit/sim/test_runtime.py` 钉住开关，
以免日后仅凭过车数字又把它去掉。详细记录见 `wip/explore/FINDINGS_default_viewport.md`。


### 2026-12-19（续 5）关闭默认 Viewport 的 live 会话实测：机器狗 mission 验证补齐

[USER 2026-12-20] 要求补上上节列为「未验证」的机器狗 mission。`pass_20261219_182725`，1095 s，`save=true`，
提交 `4550555` 的代码（默认 Viewport 已关），本地未 push。

#### 1. 不需要浏览器

控制通道（`127.0.0.1:8766`，`portal_core/live/control.py`）按行收 JSON 命令，`mission` 是其中之一，
gateway 只是中继。整套演示可由脚本驱动：`start(save=true)` → 45 s 后**过车中途** `mission(save=true)`
→ 等回坞 → `shutdown`。脚本 `wip/explore/drive_mission.py`（驱动）与 `watch_mission.py`（重连已在进行中的
会话并等待结束，不会误发 start/dispatch）。此后复现该演示无需人工点击。

#### 2. 启动即确认两项改动生效

```
[57.307s] Viewport updates disabled
[capture] RTX render latency 2 updates (33.3 ms) writer path, 1 updates get_data path,
          2 updates multi-tick 20 Hz, 2 updates multi-tick 30 Hz
```

第二行补齐了上节最后一块拼图：**`get_data` 路径即演示相机路径**，在关掉默认 Viewport 的 live 会话中
仍稳定 1 次更新。

#### 3. mission 全链路走通

```
[live] mission: payload video ['ptz_rgb','ptz_thermal'] at 30.0 Hz
[live] presentation view -> robot_follow (following the robot)
[live] mission: LiDAR re-cast with the robot as a posed body (49999 triangles over 13 prims)
[live] mission over: {'wp_1': 'captured', 'wp_2': 'captured'}
```

状态机 `MISSION → COMPLETED` 正常，机器狗自行回坞，**全程 1095 s 零 Traceback、零 Error**，`shutdown` 后干净退出。

航点出图逐张目视确认，非黑帧、非同一机位重复：wp_1 为转向架特写（轮对、轴箱、悬挂摆臂，背景 3DGS 实景与枕木），
wp_2 为整根车轴侧视（背后可见实验室门、管路、设备）；两张均 3840×2160，RGB 标准差 77.7 / 63.2，245+ 个不同取值。

云台热像独立复现故障判别（16 bit 辐射 PNG，640×512）：

| 航点 | 背景 | 峰值 | 判读 |
|---|---|---|---|
| wp_1 | 29289 | **34393** | 约 5100 counts 热斑 = 过热轴承 |
| wp_2 | 29289 | 30680 | 正常轴，无故障 |

两航点查两个不同目标，只有一个是热的。

#### 4. 各路数据流（manifest）

3 路 RGB `fps=20.0`、1224×1024、时间戳严格 0.05 s 步进；2 路热像 `fps=30.0`、640×480；
2 路 LiDAR 各 1274 圈、**`empty_outputs: 0`**、`times_monotonic: true`、`stream_write_errors: 0`；
演示相机 1280×720 JPEG q80 并按 `robot_follow` 跟拍；5 个 mp4 与 `robot/video/ptz_rgb.mp4`（10.5 MB）全部写出。
单测 **730 通过、9 跳过**。

#### 5. 两项如实说明：均非 Viewport 回归

- **RGB `frames_missing: 19`、热像 `30`**：跳帧原因**全部是 `outside_window`**，而
  `frames_not_renderable` / `empty_buffer` / `shape_mismatch` / `same_slot` / `write_failed` **全为 0** ——
  帧渲染正常，只是落在过车窗口之外。五台相机丢的是**同一段尾部约 0.65 s**（RGB 保 5.75 s / 6.4 s，热像 5.70 s），
  成因是本次在过车进行到 45 s 时中途派狗，`robot_follow` 切视角与 LiDAR 重建耗掉了剩余窗口。
  无 mission 的 headless 过车为 134/134、201/201。**这是驱动方式所致，不是缺陷。**
- **fusion replay 数字退化**（`accumulated_points: 1596`、`scans_mapped: 1`、`defects: []`）：
  2548 圈里绝大多数来自机器狗走动的约 10 分钟，其间车是停着的（`v_est_final: -0.002 m/s`），
  车辆跟踪器判定无车通过，故不累积点云、不跑缺陷检测。错误计数全 0（`colour_errors` / `decode_errors` /
  `thermal_errors` 均 0，`periods_over_budget: 0`）。**含 mission 的 pass 不是 fusion replay 的合适输入**；
  本 pass 的故障证据在机器狗航点热像（上表），整遍过车的融合指标见「续 3」。

#### 6. 结论

关闭默认 Viewport 在 live + mission 路径上**无任何副作用**。上节的「未验证」项就此撤销；
本轮性能优化正式收尾。


### 2026-12-19（续 3）渲染器 gate 修复；RGB 采集改 20 Hz 多 tick，整遍 RTF +37 %

分支 `perf/rgb-multitick`（从 `main` 切出，全程本地，未 push）。承接“续 2”里“RGB 多 tick 无收益”的错误结论。
两个提交：`32e68a5`（渲染器 gate，热像 30 Hz 从此真正生效）与 `a43e62c`（RGB 20 Hz 多 tick）。
[USER 2026-12-19] 性能优化到此收尾（演示相机约 7 ms 与画质取舍项均不做），已 fast-forward 合并进本地 `main`。

#### 1. 两个渲染器 gate 从未打开（生产缺陷，提交 `32e68a5`）

`/rtx/hydra/supportMultiTickRate` 与 `/rtx/rendering/perSensorTickTlas` 只写在 `apps/isaacsim.exp.base.kit`，
而 `SimulationApp` 跑的是 `apps/isaacsim.exp.base.python.kit`，**不继承**。因此此前每一遍过车都把多 tick 关着跑，
热像配置的 30 Hz `rtx_multitick` 被直接忽略：真实舞台上两台热像相机在 120 次更新里交付 **120/120** 帧（关 gate）
对 **60/120** 帧（开 gate，正好等于配置速率），**−6.11 ms/步**。多出来的帧渲染完、回读完再被 `DeliveryGate` 丢弃，
所以没有任何样本改变。两个 gate 经 `SimulationApp` 的 `extra_args` 传入（`launch_config` 只收
`DEFAULT_LAUNCHER_CONFIG` 的已知键，不收裸设置路径），运行时已确认读回 `True`；`tests/unit/sim/test_runtime.py` 钉住。
另一前提：多 tick 调度器从 `/ExternalSimulationTime` Fabric prim 读仿真时间，只有物理回调会推进它，
**所以只有时间线在播放时 tick 才生效** —— 这正是“续 2”测量无效的原因之一（另一个是没挂 writer，像素从未回读）。

#### 2. 纠正前一轮两处错误结论

- “RGB 多 tick 无收益”作废：两次 A/B 都在拿同一种配置跟自己比。挂上 Replicator Writer、播放时间线后，tick 被
  **精确**执行：每 120 次更新 46 帧 = 23/60，`reference_time` 只有一个 1/23 s 的增量，每帧都有真实像素。
  `CameraSensor.get_data('rgb')` 返回 `None` 与生产路径无关——生产从不调用它。
- Tracy 的“每次 App Update 0.65 次渲染”是启动期伪像（那次采集跨了 app init）。关 gate 的稳态真值是 **1.000**。
  由此得出的“多 tick 已在生效并跳过约 35 %”一并撤回。
- 首次 Writer 测得的 −39.36 ms 被我自己的探针放大了（`write()` 里对每帧 5 MB 做了 `std()`+`sum()`，生产不做）。
  改成只做 `np.array(copy=True)`（同 `rgb.py:220`）后的诚实数字是 **−15.58 ms**（58.31 → 42.73）。
  一次误重跑顺带标定了运行间噪声约 **1.6 %**（42.73 vs 43.44）。

#### 3. 每步开销清单（稳态，开 gate，生产级每帧工作量，各 120 步）

| # | 开销项 | ms/步 | 占比 | 优化类别 |
|---|---|---|---|---|
| 1 | 3× RGB 渲染+回读 @60 Hz | 39.04 | 43.8 % | 可无损优化（多 tick 省 19.79 ms） |
| 2 | `base`：stage、viewport、Kit 事件分发、PhysX | 22.70 | 25.4 % | 多数为引擎硬下限 |
| 3 | 2× 热像渲染+回读 @60 Hz | 17.27 | 19.4 % | 可无损优化（6.11 ms，已落地） |
| 4 | 演示相机 | 7.28 | 8.2 % | 可无损优化（约 7 ms，[USER] 暂缓） |
| 5 | 交互/残差 | 2.93 | 3.3 % | 引擎硬下限 |

各项相加与实测 `all = 89.22 ms` 相差 2.93 ms（3.3 %）。注意：`base` 的 p95 77.45 远高于 p50 18.46（stage 仍在流式加载），
**p95 不可用**；每行只有一次运行；时间线播放但空载（无 mission、机器狗、LiDAR）。

#### 4. 23 Hz 卡在 `render_latency`，[USER 2026-12-19] 选择改 20 Hz

`wip/explore/latency_23hz_check.py` 用真实函数回放：60 Hz 通过（延迟 2）、30 Hz 通过（2）、
**23 Hz 抛 `ValueError: probe lags [3.043, 3.870] not on the update grid`**，`_finish()` 将其转成 `RuntimeError` 并**让整遍失败**。
用户选 20 Hz（低于 23 fps 传感器上限，整除 60 Hz 时间线与 10 Hz LiDAR，且不必放宽探针），而非教探针认非整除速率。

#### 5. 探针从“两次位姿变化”推广到“每相位一次”

周期 1、2 时两次变化够用（`hold_updates` 9 为奇数即可分相位）。**从周期 3 起两次变化根本测不出延迟**：
一次变化只把延迟框在 [m−k+1, m]，两个 lag 最多差 1，交集要么为空要么不唯一（`hold_updates` 8/9/10/11 全部验证过）。
规则放在 `portal_core/sensors/image_stream.py::probe_event_updates`（放 `portal_core` 是为了让配置校验能据此核算
预热预算而不必 import `sim/`；`portal_core` 不依赖任何内部包）。

**第一次 20 Hz 实跑揪出的真缺陷**：步长只按 `max_period` 选是不够的。间隔 10 在 mod 3 上走遍了相位，
却让每个事件都落在**奇数**更新上 —— 同一批事件去测热像 30 Hz（周期 2）就只有一个相位，
整遍死在 `lags [3, 3, 3, 3] ... no unique latency`。一套事件必须同时钉住本遍**所有** tick 速率（探针每个速率一台相机）。
改为：间隔取 ≥ `hold_updates` 且与 **lcm(1..k) 互质**的第一个值，事件 k 个。60 Hz 更新 + 20 Hz RGB + 30 Hz 热像
得到更新 **7、18、29**（远在 60 次更新的预热窗内）；k = 3..8、延迟 0..5 全部验证通过。

#### 6. 实跑闭环验证（两遍整车过车，同一台机器，连续运行）

基线 `32e68a5`（RGB 23 Hz 每次更新渲染）`pass_20261219_154733` /
本轮（RGB 20 Hz 多 tick）`pass_20261219_154528`：

| 指标 | 基线 23 Hz | 本轮 20 Hz | Δ |
|---|---|---|---|
| RTF（wall） | 0.0804 | **0.1101** | **+37 %** |
| 步长 p50 | 187.16 ms | **164.41 ms** | −12 % |
| 步长 p95 | 282.94 ms | **215.78 ms** | −24 % |
| `rgb.callback` 次数 | 1395 | **465** | 3 相机 × 465 → 3 × 155 |
| 每相机交付 / 丢弃 `same_slot` | 465 / **248** | 155 / **0** | 不再渲染与回读 |
| 每相机留存帧 | 154/154，0 缺 | 134/134，0 缺 | 20 Hz 应有数 |
| 帧间隔 dt | 0.0333–0.0500 s | **恒 0.0500 s** | 反而更齐 |
| GPU0 峰值显存 | 10886 MiB | 10912 MiB | +26 MiB |

`render_latency` 探针三条路径全部一致通过：writer 路径 2 次更新（33.3 ms）、**多 tick 20 Hz 2 次更新**、
**多 tick 30 Hz 2 次更新**。热像不受影响（201/201，两遍相同）。

画面与融合无损（`wip/explore/_imgcheck.py` 每 7 帧抽样 + `tools/run_fusion.py --replay --rate 0` 两遍对比）：

| | 基线 23 Hz | 本轮 20 Hz |
|---|---|---|
| 抽样 std / mean（top / left / right） | 53.31/136.47、71.72/143.74、58.96/120.11 | 53.76/137.45、71.53/144.46、59.01/121.27 |
| 空帧 / 重复帧 | 0 / 0 | 0 / 0 |
| RGB 着色覆盖 | 0.8558（78 936 点） | 0.8511（78 813 点） |
| 热像覆盖 | 0.4246 | 0.4286 |
| 告警 | `bearing_overheat @ axle_1_left`，conf 1.0 | **完全一致** |
| `colour_errors` / `decode_errors` | 0 / 0 | 0 / 0 |

#### 7. 改动路径与测试

`config/sensors/sensors.yaml`（fps 23 → 20、新增 `render_mode: rtx_multitick`）、
`portal_core/config/schema/sensors.py`（`Rgb.render_mode`）、
`portal_core/config/validation.py`（多 tick 下 fps 必须整除 `capture.timeline.updates_hz`；周期 ≥ 3 时复核预热预算）、
`portal_core/sensors/image_stream.py`（`probe_event_updates`）、
`sim/acquisition/render_latency.py`（事件表推广、`offset()` 按相位奇偶、`_finish()` 按事件数）、
`sim/acquisition/rgb.py`（`RtxCamera` + `CameraSensor` + writer 挂 render product **路径**、`tick_rates`、拆除逻辑）、
`sim/acquisition/session.py`（把 RGB 速率并入探针、`rgb_latency_s`）。
全套单测 **727 项通过，9 跳过**（含架构 35 项）。

下一步：演示相机按需渲染那约 7 ms（[USER 2026-12-19] 暂缓，等本轮实测结果）。


### 2026-12-19（续 2）性能记录默认开启；实测定位瓶颈在 Isaac `app_update`，顶栏换行修复

分支 `perf/default-profile-optimize`（用户 2026-12-19 批准本轮直接启动 Isaac 实测）。

#### 1. 性能记录默认开

`ProfilingConfig.enabled` 默认 `True`。查看器「性能记录」开关本就由 `launch_schema` 从该字段取默认值
（`portal_core/simulator_cli.py` → `frontend/shell/sim_launch.js`），所以**改一个字段同时满足前端与后端**，无需改 JS。
保留三个关闭途径：`python -m backend --no-profile`（新增）、查看器开关、`PORTAL_SIM_PROFILING_ENABLED=0`。
实跑确认：不带 `--profile` 启动网关即自动开始记录（session `20261219_023535`）。

常开开销复核：`capacity_events` 本就是有界 `deque`（溢出计数不泄漏）；关闭时为共享 no-op 单例；
实测每 span 1633 ns（网关）/ 2789 ns（sim），两进程 dropped 均为 0。未发现需要修的病理。

#### 2. 瓶颈定位（三遍 Isaac 实测，逐级加 span）

优化前基线 session `20261219_021139` / `pass_20261219_021227`：RTF 0.1492，步 p50 97.4 ms / p95 147.8 ms。

把 `lidar.returns` 的 104 ms 拆开后发现 **GPU 求交根本不是瓶颈**：`raycast.launch` 422 次合计仅 101 ms
（均值 0.24 ms），而 `raycast.upload` 1084 ms、`raycast.download` 3264 ms——成本在主机侧分配与 dtype 转换。
据此让 `_Mesh` 复用 device buffer（按最大射线数增长）、用 `np.copyto` 写进常驻 float32 暂存区、
并在 **device 侧**切片再 `.numpy()`（`.numpy()` 会整块回传，切片放在它之后会让 2 k 射线的 cast 付 128 k 的代价）。

结果（session `20261219_023535` / `pass_20261219_023612`）：`raycast.upload` 1084 → **480 ms**（−56 %），
`lidar.returns` 合计 14031 → **13075 ms**（−7 %），RTF 0.1492 → **0.153**，步 p95 147.8 → **139.8 ms**。
`raycast.download` 没降（3264 → 3551 ms）。原因已查明且**否定了继续在这条路上优化**：
2024 射线的一次 download 花 40.78 ms，而 127657 射线的只花 3.73 ms——耗时与数据量无关，
这个 span 吃的是 GPU 同步与和 Isaac 渲染抢设备的等待，不是传输，削拷贝无用。

**最终结论**：一遍 468 步里 `app_update` 占 47.8 s / 约 51 s 墙钟（p50 94 ms/步），即 Isaac 自身
（渲染 + PhysX + RTX LiDAR）就是上限。`lidar.queue_wait` 虽经优化从 p95 117 → 103.9 ms，但 156 次提交里
67 次 > 50 ms（合计 5.7 s）仍在挡循环；**加深队列无用**（worker 约 96 ms/圈 vs 每 50 ms 一圈，是吞吐赤字），
**加线程不可行**（`ScanWorker` 单线程是为与 inline 逐位一致的随机数消耗顺序，单测钉死）。
为约 2 % 的 RTF 去动确定性不划算，故在此收手，未改 `processing_queue`。

#### 3. 顶栏换行与重叠

`.clock`、`.conn` 只有 `min-width` 没有 `flex`，仍可被压缩导致文字折行，已改 `flex: none`，补齐上一条对
brand/tabs 的修复。但全部固定后整行需 1313 px，而渲染器默认视口 1280，故加 `max-width: 1365px` 媒体查询，
隐藏两处别处已有的文字（pass id 在时钟区、「保存本次」文字在 tooltip 里）并收紧 gap：窄屏 1233 px（1280 下余 47 px）。
**证据等级**：用 `wip/explore/topbar_check.py` 按样式表核算各子项固有最小宽度，并确认运行中的网关已提供新规则；
**没有做像素级渲染验证**（本环境无浏览器）。

#### 验证

`tests/unit` 665 通过（9 skipped）、`tests/architecture` 35 通过。Isaac 实跑两遍均正常完成并写入 runs/，无报错。

#### 下一步

要再提 RTF 只能从 Isaac 侧入手（DLSS execMode、render product 设置、LiDAR 线数/频率），这些都属 FUSION_STATE
「未定硬件/参数」，需用户决定；本仓库代码侧已无明确收益可取。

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

### 2026-12-18（续二）— 实时热点检测偶发漏检已修复（合并自原 `DEMO_PLAN.md`）

- **根因**：`sim/acquisition/thermal.py` 按 `preview_every = fps / preview.rate_hz = 30 / 15 = 2` 发布，使实时 fusion 只收到一半热像帧（194 vs 离线 402），导致同一 70.9 °C 热轴承有时检不出（`pass_20261218_212710` 实时 `range_c` 上限 41.24 °C、0 热点、未派狗）。
- **修复**：用户决定拆为双通道——每帧（30 Hz）都发辐射网格给 fusion（0.97 ms / 50 KB），仅预览帧（15 Hz）额外附带调色板 JPEG 给浏览器（17.68 ms）。网关不再要求热像帧必须含 JPEG，无 JPEG 帧不广播给浏览器也不计入显示帧率。`fusion/thermal/mapping.py` 摘要新增 `scans_without_frame`、`last_frame_offset_s`、`last_mapped_points`。
- **代价（双相机 15→30 Hz）**：CPU +29 ms/仿真秒（RTF≈0.2 时 +5.8 ms/墙钟秒 ≈ 0.6% 单核），回环流量 +0.29 MB/墙钟秒。
- **验证（仿真，`pass_20261218_214651`）**：`range_c` 上限 **70.63 °C**、**hotspots 1**、`scans_without_frame: 0`、告警 `bearing_overheat @ axle_1_left` conf 1.0、自动派狗成功。原 `DEMO_PLAN.md` 其余内容已并入本日志与 [FUSION_STATE.md](FUSION_STATE.md)，该临时文件可删除。

## 2026-12-18（续）演示链路打通：过车 → 告警 → 自动派狗 → 巡检 → 回坞

用户确认的方向与决定已并入 [PROJECT_SPEC.md](PROJECT_SPEC.md) 与 [FUSION_STATE.md](FUSION_STATE.md)（原 `DEMO_PLAN.md` 已归并）。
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

1. ~~**实时热点检测偶发漏检**~~（已于同日修复，见上方「2026-12-18（续二）」）：同配置、同注入，`pass_20261218_212710` 热像 PNG16 里实测
   **70.86 °C**、帧也到了 fusion（`frames_received 194 / frames_decoded 38 / 0 errors`），
   但 fusion 的 `range_c` 上限只有 **41.24 °C**、hotspots 0，机器狗**没被派出**；
   `scans_accounted` 仅 19（离线回放同类数据 77）。热像素没被投影到小车体素上。
   下一步查 `fusion/thermal/mapping.py` 的 `map_scan`：时间对齐还是投影。
   **M4 在实时下从未验证过**（此前证据全部来自回放）。
2. 云台**热像** MP4 未录上（次要，不影响数据：辐射温度在巡检点无损 PNG16 里）。
3. 坞站偏航差 18.5°（已知步态限制，位置准到 9 cm）。
4. 第 9 项「雷达回波打在**走动中**的机器狗身上」仍只有几何进场的证据
   （`49999 triangles over 13 prims`），**命中条数未统计**。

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
  - **新旧路径对照表**：已归档至 [archive/RESTRUCTURE_PATH_MAP_2026_12_17.md](archive/RESTRUCTURE_PATH_MAP_2026_12_17.md)。
  - **2026-12-11 至 2026-12-16 完整会话记录与旧版交接存档**：已归档至 [archive/FUSION_LOG_2026_12_11_16.md](archive/FUSION_LOG_2026_12_11_16.md)（含 M0 场景审计、M1 双 LiDAR、V1 查看器、M2 RGB 与 Basler 选型、渲染状态时间、M3 热像 T0–T7 与热点规则、ICP 基准、M4 闭环、Profiler 与性能页）。
