# FR5 + ZED X 验证数据集录制（holdout1）

> 用 FAIRINO FR5 机械臂带着 ZED X 走事先定好的多段路径，录双目图像、机身 IMU 和机械臂状态，离线算出逐帧的相机位姿真值，作为 [kalman-fusion-lab](https://github.com/SaxonShang/kalman-fusion-lab) 的留出评测数据。录制方案是该仓库 `实验记录.md` 的 13.11 节。
>
> 现状（2026-11-09）：脚本完成，离线检查通过，**还没有上机，没有录制数据**。
> 实验过程、工程细节和**全部操作命令**见 [实验记录.md](实验记录.md)。

## 1. 目标

用同一批录像回答三个问题：横滚能否跨方向复现；平移运动上的位置与旋转代价是否复现；退化是否随场景几何和纹理改变。评测端在模型冻结后才运行这批数据。

**要录的内容**

| 用途 | 优先版 | 完整版 |
|---|---:|---:|
| 加计辨识，两种动作各 2 条 | 4 | 4 |
| 带板核验，每种正式轨迹 2 条 | 6 | 8 |
| 正式录像，每个“轨迹 × 场景”条件 3 条 | 15 | 18 |
| **合计** | **25** | **30** |

另有开工核对 2 条，不进入评测，并预留 3–5 条重录。

**路径**（时长是按速度标定的估算，含首尾静止和同步摆动）

| 录制名 | 内容 | 段数 | 时长 |
|---|---|---:|---:|
| `roll_bidir` | 绕左目光心横滚：中立 → +50° → −50° → 中立，50 °/s，两端各停 4 s | 3 | 37 s |
| `trans_level_first`、`trans_tilt_first` | 同一段平移走两种姿态：上移、返回、前移、返回，每段 0.40 m、0.5 m/s；水平一组，俯仰 +25° 一组，两种先后顺序 | 10 | 63 s |
| `s_path` | S 形折线，法兰 0.30 m/s，每段转动不超过 50 °/s，每点停 1 s | 12 | 50 s |
| `eight` | 空间 8 字 3 圈，法兰 0.25 m/s，每段转动不超过 50 °/s，每点停 1 s（仅完整版） | 24 | 70 s |
| `accel_static_a`、`accel_static_b` | 10 个姿态每个停 7 s，20 °/s，b 的访问顺序相反 | 9 | 117 s |
| `accel_rate_slow_first`、`accel_rate_fast_first` | 俯仰、横滚、斜向的同一序列，15 °/s 和 35 °/s 各走一遍，交换快慢顺序 | 18 | 87 s |

**正式录像的条件**

| 条件名 | 路径 | 场景 |
|---|---|---|
| `roll_bidir` | `roll_bidir` | A |
| `trans_two_attitude` | 依次 `trans_level_first`、`trans_tilt_first`、`trans_level_first` | A |
| `s_path_A`、`s_path_B`、`s_path_C` | `s_path`（`--tag sceneA/B/C`） | A / B / C |
| `eight` | `eight`（仅完整版） | A |

路径表的数值来自 13.11，整体绕基座 z 轴转 176°，朝向机械臂 2026-11-09 停放时的方向（相机朝向基坐标 175.5°）。这批录制不考虑玻璃。

场景 A 是实验室的近远层次场景；B 是约 3 m × 2 m 的非重复高纹理硬板，距 S 点光心约 1.0 m；C 位置和尺寸同 B，换成周期约 3 cm 的二维重复图案。

## 2. 硬件、网络与软件版本

| 项目 | 值 |
|---|---|
| 机械臂 | FAIRINO FR5，型号 `FR5-V1-002(V6.0)`；WebApp `v3.9.1`；控制器软件 `V3.9.5-QX`；WebApp 自动模式速度百分比 60%。底座在 2026-10-16 之后搬到了实验室的另一位置 |
| 相机 | ZED X（S/N 49953548），ZED SDK 5.1.2，HD1080，30 fps，全局快门；手动曝光 2.5 ms，模拟增益 13 dB；录校正后的左右目 JPEG，关闭自标定 |
| 相机录制程序 | `zed_record`（本仓库的补丁）：可设曝光、增益和帧率，3 个线程并行存图 |
| 手眼外参 | `handeye_s003_result.json`，法兰到左目，sha256 以 `a8212d48` 开头；相机没有拆过，由带板验收确认仍然有效 |
| 计算单元 | ZED Box Mini（Jetson，L4T R36.4.4，Ubuntu 22.04，Python 3.10），自带显示器和鼠标 |
| 网络 | Box 有线 `192.168.58.11/24` 直连 FR5 控制器 `192.168.58.2`；Box WiFi `10.255.250.132`（DHCP，可能会变），笔记本通过它 SSH |
| 控制器端口 | 20003 XML-RPC 指令；20004 实时状态推送（同一时间只服务一个连接）；80 / 9999 WebApp |
| FAIRINO Python SDK | V2.2.1：官方仓库 `FAIR-INNOVATION/fairino-python-sdk` 提交 `060c68bb85f05d0097cc5efa360ddc61d6bb72e0` 的 `linux/fairino/Robot.py` |
| 笔记本 | 带板检查和图像检查用标定仓库 `D:\天府绛溪实验室\calibration` 的 `.venv`（OpenCV 带 aruco）；Box 上的 Python 导入不了 OpenCV |

## 3. 算法

### 3.1 相机真值

每张图像在曝光中心时刻插值法兰位姿，再乘手眼外参：`base_T_camera(t) = base_T_flange(t) · flange_T_left_camera`，得到左目相机在 FR5 基坐标系下的位姿。2.5 ms 曝光下取真值的时刻再晚 3.75 ms，带板验收的时间残差检验这个值。

### 3.2 路径点修正

机械臂报告的位姿在不同路径点上有几毫米、零点几度的偏差，而且和路径有关。标定板固定时，不加修正的真值乘 PnP 得到的 `B_k` 在每个路径点上应该相同，所以路径点 k 的修正是 `ΔT_k = B_0 B_k⁻¹`（基坐标系左乘，`ΔT_0 = I`）。第 k 段内按进度 s 插值：

```text
exp(s · log(ΔT_{k+1} ΔT_k⁻¹)) · ΔT_k
```

MoveL 和组合段的 s 取法兰在弦上的投影，MoveC 取绕转轴转过的比例。每次到访单独一个 ΔT，往返经过同一位置也按来向分开。修正由第一条带板录像拟合，第二条独立验收，写在 `waypoint_corrections.json`。加计路径不做这项修正。

### 3.3 时间同步

- **控制器时钟到 Box 时间**：按延迟最小的状态包拟合直线。
- **Δt**：陀螺仪和法兰角速度互相关，只用开头和结尾两段同步摆动，主体转动会把结果带偏。两段各估一次，核对漂移。
- **曝光中心**：由 `image_sync_trigger` 估计。
- **图像错位检查**：`frame_lag_check.py` 对比图像和陀螺仪的时序，整帧错位的录像要重录。默认用光流；重复纹理的场景 C 用帧差法（`--method framediff`），它的正常结果约 −7～−2 ms，晚一帧约 +29 ms。

录制期间关闭 Box 的自动对时。1 ms 的时间误差在 0.5 m/s 时约 0.5 mm，在 50 °/s 时约 0.05°。

### 3.4 运动

每条录制的结构：移到起点（不录）→ 静止 5 s → 同步摆动 → 静止 3 s → 主体路径 → 静止 3 s → 同步摆动 → 静止 5 s。多姿态停驻的主体前后各静止 7 s。

- **同步摆动**：10°、20 °/s、来回 2 次，只往一侧摆。绕相机竖直轴，横滚绕光轴。哪一侧由 `plan` 选。
- **段**：每段是一条 MoveL 或 MoveC，`blendR=0`，到位后停住，最短停 1 s。
- **组合段速度**：同时平移和转动的段，用时 `T = max(L/v, θ/ω)`，ω = 50 °/s，速度百分比 `p = max(L/(5.96·T), θ/(2.152·T))`。L 是法兰行程（mm），θ 是转角（°）。短段不追目标线速度。
- **路径检查**：`plan` 用控制器逆解沿路径采样，只报通过或不通过：有解、关节在范围内、关节速度 ≤ 150 °/s、离奇异 ≥ 5°、构型不变。多段路径不自动收缩，不通过就人工改路径表。
- **运动中保护**：超速（组合段线速度 1.5 倍 + 5 mm/s，角速度 2 倍 + 2 °/s）、MoveC 光心偏离、状态中断、停顿时发 StopMotion；Ctrl+C 或 SSH 断开时先停机械臂再停相机。

### 3.5 精度

**数据录完后在这里写实测结果。** 每种正式轨迹的第二条带板录像必须满足下面的门槛，否则不进入正式录制：

| 项目 | 门槛 |
|---|---|
| 路径点静止帧的标定板位置差（相对第 0 组） | ≤ 1.0 mm、≤ 0.10° |
| 运动帧的标定板偏离 | RMS ≤ 2.5 mm，最大 ≤ 5.0 mm |
| 运动帧的姿态偏离 RMS | ≤ 0.20° |
| 时间残差 | ≤ 1.5 ms |

离线检查（解析逆解，实际值以上机 `plan` 为准）：

| 路径 | 关节最快 °/s |
|---|---:|
| `roll_bidir` | 51 |
| `trans_level_first`、`trans_tilt_first` | 116 |
| `s_path` | 63 |
| `eight` | 82 |
| `accel_static_a`、`accel_static_b` | 44 |
| `accel_rate_slow_first`、`accel_rate_fast_first` | 77 |

## 4. 脚本与参数

### 4.1 文件

| 文件 | 说明 |
|---|---|
| `scripts/holdout1_paths.py` | 路径表：录制方向、参考位置、路径点、段的速度和停留。**改路径只改这里** |
| `scripts/run_session.py` | 总控，其他可改参数都在文件开头。子命令 `plan`、`speed-test`、`record`、`warmup`；选项 `--scale`、`--yes`、`--tag` |
| `scripts/fr5_motion.py` | 运动规划、逆解检查、速度换算和逐段执行 |
| `scripts/fr5_limits.py` | 由拖动标记定 `speed-test` 的上下路径和 `right`、`roll_right`（这批录制不用后两条） |
| `scripts/fr5_record.py`、`scripts/zed_capture.py` | 机械臂状态录制（独占 20004）、`zed_record` 子进程管理 |
| `scripts/fr5_groundtruth.py` | 离线真值，包括路径点修正 |
| `scripts/end_pose_fit.py` | 由带板录像拟合路径点修正，留一检验，`--write` 写修正表（笔记本） |
| `scripts/gt_board_check.py` | 带板验证，多段路径打印验收结果（笔记本） |
| `scripts/frame_lag_check.py` | 图像和时间戳是否错位，光流法或帧差法（笔记本） |
| `scripts/startup_checks.py` | 开工清单的数值检查：相机连续录制、重力方向、到位稳定、每段实测 |
| `scripts/make_conditions.py` | 生成交付用的 `conditions.yaml` |
| `scripts/make_scene_patterns.py` | 生成场景 B、C 的打印图案 |
| `scripts/handeye_poses.py`、`scripts/handeye_capture.py` | 开工核对不通过、紧固支架后重标手眼时用 |
| `scripts/zed_imu_extrinsic.py` | 读 ZED 出厂的左目–IMU 外参和 IMU 噪声参数 |
| `scripts/fr5_kin.py` | FR5 解析运动学，只用于离线测试 |
| `scripts/test_*.py` | 离线测试（不连机械臂）；要 OpenCV 的只在笔记本运行，要 FAIRINO SDK 的只在 Box 运行，缺了自动跳过 |
| `scripts/handeye_s003_result.json`、`camera_s003_refit.yaml`、`camera_imu.yaml` | 手眼外参、校正后左目 HD1080 内参、左目–IMU 外参 |
| `scripts/start_pose.json` | `fr5_limits.py` 用的参考起点 |
| `scripts/waypoint_corrections.json` | 路径点修正表，`end_pose_fit.py --write` 生成 |
| `zed_record/` | Box 上 `zed_record.cpp` 的当前版本和补丁 |
| `deploy_to_box.ps1`、`sync_from_box.ps1` | 把脚本部署到 Box 的 `~/ROBOT/fr5_verify`；把现场改过的脚本拉回来 |
| `data/` | 录制数据（不进 git） |

### 4.2 可调参数（`run_session.py` 开头）

| 参数 | 值 | 说明 |
|---|---|---|
| `HOLDOUT_WINDOW` | `regions` 为空 | 玻璃窗检查，这批录制不考虑玻璃 |
| `CAMERA_FPS`、`EXPOSURE_US`、`ANALOG_GAIN_MDB` | 30、2500、13000 | 相机设置 |
| `WIGGLE_DEG`、`WIGGLE_DEG_S`、`WIGGLE_CYCLES` | 10、20、2 | 同步摆动 |
| `HOLD_START_S`、`HOLD_MID_S`、`HOLD_END_S` | 5、3、5 | 首尾和中间的静止 |
| `WEBAPP_SPEED_PCT` | 60 | WebApp 速度百分比，改了要重跑 `speed-test` |
| `SINGULAR_MARGIN_DEG`、`MAX_JOINT_SPEED_DEG_S` | 5、150 | 离奇异位形、关节速度的限制 |
| `DEV_JOINT_MIN_DEG`、`DEV_JOINT_MAX_DEG` | 见文件 | 开发录制走过的关节范围，超出时只提示 |
| `PATH_SET`、`SPEED_MPS`、`ROT_DEG_S`、`GLASS_REGIONS`、`LIMIT_*` | fast2 的值 | `fr5_limits.py` 路径的参数，不要改 |

录制方向 `FRAME_YAW_DEG` 在 `holdout1_paths.py`，值是 176°。

## 5. 使用流程

每一步的完整命令和通过标准在 [实验记录.md 的“运行手册”](实验记录.md#运行手册)。

1. **部署**：`deploy_to_box.ps1` 把脚本放到 Box 的 `~/ROBOT/fr5_verify`，录制数据写在 `~/ROBOT/sessions_verify`。
2. **开工核对**：确认时钟、速度标定和相机连续录制；重力方向和到位稳定时间用第一组带板录制检查。
3. **新路径准备**：`plan` 空跑，0.2、0.5、1.0 倍速演练（同时确认周边和线缆），试录场景 B、C。
4. **带板核验**：每种轨迹录 2 条，第一条拟合修正，第二条验收，手眼外参也由这一步确认。
5. **正式录制**：移走标定板，按路径录。S 形按轮次录，轮内场景顺序依次为 ABC、BCA、CAB。
6. **录完检查和交付**：每条都查整帧错位，生成 `conditions.yaml`。

**同一天的规则**

- 开录前机械臂运转 30–60 分钟（`warmup`）。
- 同一路径的带板和正式录像在同一天完成，带板到正式录制不超过约 2 小时。
- 当天结束再录一条带板看漂移；换天先补 2 条带板并重新验收。
- 从带板到正式录完，标记、速度标定、WebApp 百分比和 `run_session.py` 参数都不能动。

**注意事项**

- 在 Box 自己的终端里运行，手边有急停。每次运动前脚本列出计划，输入 `yes` 才会动。
- 录制期间关闭 Box 自动对时。关着对时的时候重启，系统时间会回到 1970，要先打开对时，等 synchronized 后再关。
- 20004 只能有一个连接，相机同一时间只能被一个程序打开。
- 大批数据用 USB SSD 拷，WiFi 拷 40 GB 要 6–7 小时。

### 同场景的 S 形无人／有人配对录制

按上面的开工和带板核验流程准备。两条都沿用 `s_path` 路径和相机设置，背景摆设和光照保持一致。先确认一条始终位于机械臂运动范围之外的行走路线，标记起止位置和方向。参与者从画面外起步，沿约定路线走过一次并退出画面。两次同步摆动期间都留在画面外。

如用 Windows 笔记本放提示音，在仓库根目录启动监听器（Box 地址变化时指定 `--host`）：

```powershell
python scripts/cue_listener.py
```

在 Box 本机终端试听，再录制。`cue-test` 只发三次测试提示。两条用相同的 `--scene`，目录后缀分别是 `-static` 和 `-people`。有人录制要求当场确认。

```bash
cd ~/ROBOT/fr5_verify
python3 run_session.py cue-test
python3 run_session.py record s_path --scene sceneNew
python3 run_session.py record s_path --scene sceneNew --cue
```

| 提示 | 触发时刻 | 参与者动作 |
|---|---|---|
| 准备（一短声） | 前同步摆动结束，进入 `hold_before` | 留在画面外准备 |
| 经过（三声高音） | S 形第 4 段 `leg_4` 即将开始 | 沿约定路线走过画面 |
| 离场（两声低音） | 第 9 段 `leg_9` 即将开始 | 若仍在画面内，沿约定路线退出，此后留在画面外 |

把这对录制单独存放，例如 `data/recordings_dynamic_pair/`。`save_data/motion_log.json` 记录 `scene`、`people_expected`，有人录制还会写 `cue_events`，包含 `event`、`segment`、`box_realtime_ns`（Unix 纳秒）和 `message`。把提示时刻除以 `1e6`，在 `img_timeline.csv` 的 `zed_timestamp_ms` 附近找候选帧，再看左目图像标注实际入画和出画帧。日志记的是 Box 发出提示的时间，播放、SSH 传输和人员反应都会延后实际动作。录后照常检查图像错位和 IMU 间隔。

### 前进、倒车与扫视配对 `forward_scan`

沿用 S 形起始位姿。光心沿起点光轴移动，前进三次、倒车三次，中间停在距 S 点 100 mm 的位置扫视一次，最后回到 S 点。表中的正值朝 S 点正前方，负值在 S 点后方。纵向范围 600 mm，累计行程 2480 mm。主运动设计用时约 31.2 s，前进和倒车巡航分别为 100 和 90 mm/s，换向前平滑减速。偏航在向右 20° 到向左 18° 之间，前后仍有静止段和向右的同步摆动。

| 阶段 | 纵向位置 | 镜头动作 |
|---|---|---|
| 第一次前进 | `0 → +420 mm` | 右看、左看、回正 |
| 第一次倒车 | `+420 → −180 mm` | 左看后转向右侧 |
| 第二次前进 | `−180 → +380 mm` | 从右扫到左再回正，安排人经过 |
| 第二次倒车 | `+380 → +100 mm` | 观察右侧 |
| 停车观察 | `+100 mm` | 原地从右扫到左 |
| 第三次前进 | `+100 → +360 mm` | 从左扫到右再回正 |
| 第三次倒车 | `+360 → 0 mm` | 左看后回正，回到 S 点 |

```bash
cd ~/ROBOT/fr5_verify
python3 -B run_session.py plan forward_scan
python3 -B run_session.py record forward_scan --scale 0.2 --tag rehearsal
python3 -B run_session.py record forward_scan --tag board-check
python3 -B run_session.py record forward_scan --scene scanPair
python3 -B run_session.py record forward_scan --scene scanPair --cue
```

重新搭景后先低速演练，核对最远伸出位置和 S 点后方的退让空间，再以录制速度带板验收。预热可使用 `warmup s_path`。真值沿用手眼外参和两段同步摆动得到的时间偏移。无人版和有人版采用同一场景名、布景、光照和路线。有人版在前同步结束时发准备提示，第二次前进经过 `−60 mm` 时发经过提示，经过 `+330 mm` 时发离场提示。参与者沿机械臂扫掠范围之外的路线经过。

`motion_log.json` 中 `leg_1` 是整个主运动。`forward_scan.phases` 保存每段的设计时间和位姿，`milestones` 保存实际经过指定位置的方向与 Box Unix 纳秒，`servoj` 保存实际发令时长和光心偏离。比较配准时可按 `moving_box_ns` 到 `arrived_box_ns` 取主运动。有人版将 `cue_events` 对照 `img_timeline.csv` 定位候选帧，再用图像标注实际可见区间。

`servoj` 同时记录最大发令间隔、迟到次数和实际发送点数，即使录制中止也会保留统计。如果 Box 开机后日期回到 1970 年，先启用网络对时（`sudo timedatectl set-ntp true`），用 `timedatectl status` 核对本地日期后再录制。

### 50 mm/s 直线与进出停驻 `linear_50`

沿用 `scanPair` 布景和 S 形的 S 点。主运动沿左目初始光轴直行 400 mm，姿态固定，MoveL 巡航目标 50 mm/s。进入主运动前和到位后各静止 5 s，前后另外保留对时同步摆动和首尾静止。两条均保持原板位。有人版在主运动开始时提示经过，停车后提示离场，行走路线位于机械臂扫掠体积之外。

录这两条前，将机械臂 WebApp 自动模式的全局速度调到 **10%**。脚本使用独立保存的 `speed_calibration_10.json`，得到主段 MoveL 指令约 49.97%。正式录制用默认 `--scale 1.0`。此前的 S 形、扫视和高速标定仍使用各自原来的设置。

```bash
cd ~/ROBOT/fr5_verify
python3 -B run_session.py plan linear_50
python3 -B run_session.py record linear_50 --scene scanPair
python3 -B run_session.py record linear_50 --scene scanPair --cue
```

在 `motion_log.json` 中用 `hold_before`、`leg_1`、`hold_after` 定位停驻、平移和停驻。巡航速度见 `leg_1.measured.linear_mm_s`。需要取稳态帧时，可用机械臂实测进度筛选中间 20%–80%（80–320 mm）再核对实际速度。动态可见窗口以原始图像标注为准。

## 6. 输出数据

每条录制一个目录（Box 上）：

```text
~/ROBOT/sessions_verify/YYYYmmdd_HHMMSS_<名称>[_<tag>]/
├─ zed_record.log            zed_record 的输出
├─ run_session.log           仅在 SSH 断开或被终止时才有
└─ save_data/
   ├─ left/  right/          <ZED 时间戳 ms>.jpg（校正后）
   ├─ img_timeline.csv       每帧的图像时间戳、IMU 时间戳、文件名
   ├─ zed_imu.csv            机身 IMU 全部样本（约 200 Hz），含 image_sync_trigger
   ├─ time_meta.txt          相机设置和读回的实际曝光、增益
   ├─ fr5_state.csv          机械臂状态（约 100 Hz）
   ├─ fr5_meta.json          丢包、断线、时钟跳变
   ├─ motion_log.json        参数、路径表记录、每段指令和实测
   ├─ groundtruth_tum.txt    每张图一行：timestamp tx ty tz qx qy qz qw（Unix 秒、米），左目在基坐标系下，已修正
   ├─ groundtruth_tum_uncorrected.txt  同上，不加修正
   ├─ groundtruth_arm_rate_tum.txt     机械臂每个状态包一行，已修正
   ├─ groundtruth_images.csv 每张图的真值和标记
   ├─ groundtruth_report.json 时钟拟合、Δt、曝光中心、路径点修正、警告
   └─ frame_lag_report.json  图像错位检查（笔记本上生成）
```

**交付给评测端**

| 项目 | 位置 |
|---|---|
| 正式录像 | 笔记本 `data/recordings_holdout1/`，评测机 `data/recordings/recordings_holdout1/`，含 `calib/` 和 `conditions.yaml` |
| 带板和加计录像 | `data/board_check/`，不放进批次目录 |
| `calib/` | `camera_s003_refit.yaml`、`camera_imu.yaml`、`SN49953548.conf` |
| 硬性检查 | `frame_lag_report.json` 中 `ok=true`、`frames_late=0`、`at_scan_edge=false`；场景 C 多一个 `method: framediff`；IMU 间隔 ≤ 10 ms |
