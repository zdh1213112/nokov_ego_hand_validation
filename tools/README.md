# Tools

本目录包含 Linux XINGYING/NOKOV 实时采集、NOKOV 导出检查、EGO 输出检查和 session 完整性检查。
所有默认路径均相对于项目根目录计算，移动整个项目后仍可运行。

本目录是兼容命令面，功能按“采集 → 预检 → 同步 → 标定 → 融合 → 诊断 → 验收”理解。
完整的职责、命名和数据归属见 [`docs/project_structure_zh.md`](../docs/project_structure_zh.md)。
当前坐标链诊断优先使用统一入口：

```bash
./tools/run_coordinate_diagnostics.sh \
  --session-dir sessions/session_head_sync_004 \
  --camera camera2 \
  --calibration-frame-index 152 \
  --preview-count 8 \
  --render-videos
```

统一回归测试使用：

```bash
./tools/run_regression_tests.sh
```

## Commands

### UMI2 双爪相机坐标精度验证

[标定、对时及验收说明](../docs/umi2_nokov_validation_zh.md)。使用 `tools/compare_umi2_nokov.py` 一次跑完标定、SDK 与固定标记点对照、IMU 复核和多段报告。已有冻结标定时，用 `tools/evaluate_umi2_nokov.py` 验证单段。两者都在 `cam_0` 中比较左右参考码中心。

### 闭合夹爪 TCP 实测标定

复用 PICO validation sidecar 和 Nokov 采集，通过起止事件提取稳定姿态，完成安装标定、定点位置、可选方向、独立检查和 CAD 比较：

```bash
python3 tools/calibrate_tcp_tip.py --init-config /tmp/my_tcp_config.json
# 填写物理 TCP 定义和左右身份，按操作说明采集后运行：
python3 tools/calibrate_tcp_tip.py --session-dir sessions/SESSION_NAME --config /tmp/my_tcp_config.json
```

详细两端启动命令、采样标签和输出说明见 [TCP 标定操作说明](../docs/tcp_tip_calibration_runbook_zh.md)。Nokov shell 入口现支持 `--interactive-events`。只有方向基准数据齐备时才输出完整实测矩阵，候选参数不会自动写入运行配置。

### NOKOV Tracker 刚体单独位移输出

如果只需要查看 NOKOV 中左右 Tracker 刚体的位移，不需要启动
`lerobot-teleoperate`，也不需要 PICO 数据、时间同步、轴向映射或安装外参。
录制完成后，直接读取 session 中的
`nokov/nokov_rigid_bodies.csv`：

```bash
cd /home/zdh/nokov_ego_hand_validation

python3 tools/evaluate_nokov_tracker_displacement.py \
  --session-dir sessions/SESSION_NAME
```

例如：

```bash
python3 tools/evaluate_nokov_tracker_displacement.py \
  --session-dir sessions/session_pico_cal_20260918_002
```

输出目录为：
`sessions/SESSION_NAME/evaluation/nokov_tracker_displacement/`，其中：

- `nokov_tracker_world_displacements.csv`：逐帧 NOKOV 世界坐标、XYZ 位移、位移模长和相邻帧位移；
- `summary.json`：左右 Tracker 的首帧/末帧位置、净位移、最大位移和轨迹长度；
- `nokov_tracker_world_displacement.png`：位移曲线图；
- `report.md`：计算定义和汇总表。

每个刚体以自己的首个有效帧为零点。`net_displacement` 是首帧到末帧的净位移，
`path_length_mm` 是所有相邻帧位移的累加；位置和位移单位均为毫米。

### PICO、NOKOV Tracker 与头显首末位移模长对比

如果录制动作在开头和结尾均包含静止段，可以对共同主机时钟区间的首末稳定窗口取中位数，
比较左右 Tracker 和头显的位移模长：

```bash
python3 tools/evaluate_pico_nokov_endpoint_displacement.py \
  --session-dir sessions/SESSION_NAME \
  --pair left,LEFT_SERIAL,pico_tracker_left \
  --pair right,RIGHT_SERIAL,pico_tracker_right \
  --head-rigid pico_hmd \
  --window-s 0.5
```

结果写入 `sessions/SESSION_NAME/evaluation/pico_nokov_endpoint_displacement/`：

- `summary.json`：完整计算参数、首末位置、位移模长、旋转量和异常跳变；
- `displacement_comparison.csv`：左右 Tracker 与头显的汇总表；
- `result_table.txt`：与终端默认输出相同的精简六列表格；
- `head_motion_increment_table.txt`：头显首末平移模长和旋转角增量差值；
- `report.md`：可直接查看的中文报告。

终端默认只显示精简表格；需要打印完整 JSON 时在命令末尾增加 `--print-json`。

这个命令使用同一台电脑的 `perf_counter` 接收时钟和首末静止平台，适合直线位移的快速诊断，
不替代正式设备时间同步。位移模长不需要世界轴向映射；但如果设备发生明显旋转，PICO设备
中心与NOKOV刚体中心不重合会产生杠杆臂位移，尤其不能把头显结果直接表述为设备中心的
绝对位置精度。程序会同时输出NOKOV旋转量和PICO最大单帧跳变量作为判断依据。

### 右 Tracker 中间干净运动段：同步后的逐帧轨迹对比

已有 `calibrate_pico_tracker_nokov_fresh_raw.py` 的 `result.json` 和
`native_reconstructions.npz` 时，使用训练块冻结的时钟、残余时延、世界对齐和安装外参，
比较同一个 Tracker 定位原点的完整三维轨迹：

```bash
python3 tools/evaluate_pico_nokov_clean_trajectory.py \
  --calibration-dir artifacts/pico_mount_calibration_20261103 \
  --output-dir artifacts/pico_clean_trajectory_20261103
```

输出 `index.html`、各组离线交互轨迹图、`overview.png`、逐帧 CSV、`summary.json`
和中文 `report.md`。共同区间首尾默认各去掉 0.5 秒；运动支持由 NOKOV 自身确定，
异常状态和 Marker 不可信段保留为空缺，不根据两系统误差大小筛选、不平滑误差曲线。
统计分别列出全部干净运动帧和未参与拟合的奇数 8 秒块留出帧。输出采用完整采样率，
因此不同于原标定报告约 10 Hz 的稀疏留出统计。时间配准沿用训练段的联合拟合，
不代表单独通过独立同步验收。可以重复 `--session-dir` 选择部分原标定录制。

七点等新布局可先用 `calibrate_pico_tracker_nokov_raw_layout.py` 重建统一刚体坐标，
通过重复 `--session-dir` 选择录制，并指定 `--rigid-body`、`--marker-count` 和
`--output-dir`。轨迹评估的 `--calibration-dir` 应指向对应布局的输出目录。

进一步生成误差分析、干净片段动画和完整时间播放：

```bash
python3 tools/analyze_pico_clean_trajectory_errors.py \
  --calibration-dir artifacts/MOUNT_CALIBRATION \
  --trajectory-dir artifacts/TRAJECTORY_EVALUATION
python3 tools/render_pico_clean_trajectory_animation.py \
  --trajectory-dir artifacts/TRAJECTORY_EVALUATION
python3 tools/render_pico_full_trajectory_animation.py \
  --calibration-dir artifacts/MOUNT_CALIBRATION \
  --trajectory-dir artifacts/TRAJECTORY_EVALUATION
```

完整时间播放保留低质量区间，可信段使用原 Marker 重建位姿，其他有数值区间用同一
参考坐标下的原始 NOKOV SDK 位姿供诊断，缺测时继续计时并明确显示。该视图不改变
原干净段误差统计；原始诊断差不能混入可信真值误差。

Python 依赖见 `requirements-calibration.txt`。动画另需系统安装 `ffmpeg`；中文标题
需要可用的 CJK 字体（默认使用 Noto Sans CJK JP）。`artifacts/`、采集 session 和
外部 `taccap/` CAD 资源保留在本地，不随源码提交。

### 头显混合运动：跨数据集安装外参校正（探索性）

头显同时平移、旋转时，先用一条标定数据估计 NOKOV 头显刚体到 PICO 头显定位中心的固定
`T_B_H`，再冻结外参评价另一条数据。以下命令用 `006` 标定、`007` 验证；两条数据都要先
分别完成纯 NOKOV Marker 刚体位姿清洗：

```bash
python3 tools/clean_nokov_rigid_body_poses.py \
  --session-dir sessions/session_pico_nokov_20260918_006 \
  --rigid-body pico_hmd --no-plot
python3 tools/clean_nokov_rigid_body_poses.py \
  --session-dir sessions/session_pico_nokov_20260918_007 \
  --rigid-body pico_hmd --no-plot
python3 tools/evaluate_pico_head_mount_cross_session.py \
  --calibration-session sessions/session_pico_nokov_20260918_006 \
  --evaluation-session sessions/session_pico_nokov_20260918_007 \
  --head-rigid pico_hmd --calibration-end-s 16 --endpoint-window-s 0.5
```

查看 `007/evaluation/pico_head_mount_cross_session/` 下的 `report.md`、`summary.json` 和
`frame_metrics.csv`。程序按设备时间到同一主机单调时钟的拟合做时间先验；只有角速度运动块
质量足够才微调时间偏移。对头显混合运动，NOKOV 刚体轨迹先乘固定 `T_B_H` 变为头显
中心轨迹；逐帧平移/旋转误差比较的是两套轨迹各自相对初始头显局部坐标系的增量，
不在评价集拟合世界对齐。首末位移模长仅作辅助，须检查首末窗口的运动散布。

`T_B_H` 是用被测 PICO 位姿拟合的，不是独立机械测量；若标定前后段外参不一致，或评价
数据同步质量未通过，应把结果标为探索性，不能据此宣称毫米级绝对精度。

如果只想比较两套系统**各自坐标系内的运动增量模长**，可单独运行（不使用安装外参）：

```bash
python3 tools/evaluate_pico_head_native_increments.py \
  --session-dir sessions/session_pico_nokov_20260918_007 \
  --head-rigid pico_hmd --endpoint-window-s 0.5
```

结果在 `evaluation/pico_head_native_increments/`。两套轨迹先按时间同步，只保留共同录制
区间；每条轨迹分别以自己的首个同步帧为基准。逐帧平移指标为
`abs(||p_P(t)-p_P(0)|| - ||p_N(t)-p_N(0)||)`，旋转指标为各自相对首帧的旋转角
模长之差。该结果没有 XYZ 轴向误差和完整旋转误差；头显混合旋转时，不同物理原点的
杠杆臂运动仍包含在平移模长差里，不能将其直接称作 PICO 定位中心的真值误差。

### PICO Motion Tracker—NOKOV 6DoF 真值路线

这条路线使用独立的 `pico/`、`synchronization/`、`calibration/` 和
`evaluation/pico_tracker/`，不会读取或改写原有 Hand(24)/WiLoR 评价结果。完整坐标定义、
标定算法、动作要求和验收门限见
[`docs/pico_tracker_nokov_ground_truth_development_zh.md`](../docs/pico_tracker_nokov_ground_truth_development_zh.md)。
现场从 serial 查询到最终结果的逐条命令见
[`docs/pico_tracker_nokov_operator_runbook_zh.md`](../docs/pico_tracker_nokov_operator_runbook_zh.md)。

同步或评价前先用独立采集的刚体 marker 几何清洗 NOKOV 姿态：

```bash
python3 tools/clean_nokov_rigid_body_poses.py --session-dir sessions/SESSION_NAME
```

原始采集保持不变。`nokov_cleaned/nokov_rigid_bodies_cleaned.csv` 包含可信 SDK 姿态和
marker 重解算姿态；`nokov_rigid_bodies_filled.csv` 额外补齐不超过 50 ms 的短缺口并保留
来源标签。同步和定量评价使用 cleaned CSV；需要连续显示时才使用 filled CSV。清洗过程
不读取 PICO，避免被测设备参与修复 NOKOV 真值。

PICO 侧正式入口是 `xense-taccap-lerobot` 的 `lerobot-teleoperate`。默认关闭的 validation
sidecar 直接挂在真实 `Pico4TrackerReader` 轮询上，保存 device timestamp、raw/FLU/TCP
pose、serial 和 duplicate/stale/missing 统计。它覆盖本次需要的 Tracker 轨迹、平移和旋转
精度，不需要 `lerobot-record`；数据集落盘/编码不在本次测试范围。

NOKOV 终端一次记录头显和左右 Tracker 三个刚体：

```bash
./tools/capture_nokov_linux.sh \
  --session session_pico_cal_001 \
  --mode multi-rigid \
  --rigid-body pico_hmd \
  --rigid-body pico_tracker_left \
  --rigid-body pico_tracker_right \
  --duration 0
```

PICO 终端用实际 teleoperate 记录头显和左右 Tracker；关闭无关硬件不会影响 Tracker：

```bash
cd /home/zdh/xense-taccap-lerobot

lerobot-teleoperate \
  --robot.type=bi_taccap_gripper \
  --robot.id=0 \
  --robot.enable_tracker=true \
  --robot.enable_head_camera=false \
  --robot.enable_tactile=false \
  --robot.left_enable_gripper=false \
  --robot.right_enable_gripper=false \
  --robot.left_enable_wrist_camera=false \
  --robot.right_enable_wrist_camera=false \
  --robot.left_tracker_serial=LEFT_SERIAL \
  --robot.right_tracker_serial=RIGHT_SERIAL \
  --robot.tracker_validation_output_dir=/home/zdh/nokov_ego_hand_validation/sessions/session_pico_cal_001/pico \
  --fps=30 \
  --display_data=true
```

`--robot.enable_tracker=true` 明确开启 Tracker（当前默认值本来就是 `true`）；真正开启 CSV
旁路录制的是 `--robot.tracker_validation_output_dir=...`。若启动日志中该项显示为 `None`，
即使终端持续显示 `left_tracker.*`/`right_tracker.*`，也不会生成真值测试 CSV。

`capture_pico_tracking.sh --list-only` 仍可用于启动前查询 serial；其持续采集模式只用于独立
SDK 诊断，不能与上述 teleoperate 同时运行。

采集后先检查数据。标定和正式评价必须使用不同 session：

```bash
cd /home/zdh/nokov_ego_hand_validation

python3 tools/check_pico_tracker_session.py \
  --session-dir sessions/session_pico_cal_001 \
  --tracker LEFT_SERIAL --tracker RIGHT_SERIAL \
  --rigid-body pico_hmd \
  --rigid-body pico_tracker_left \
  --rigid-body pico_tracker_right

./tools/run_pico_tracker_validation.sh \
  --calibration-session session_pico_cal_001 \
  --evaluation-session session_pico_eval_001 \
  --head-rigid pico_hmd \
  --left-serial LEFT_SERIAL --left-rigid pico_tracker_left \
  --right-serial RIGHT_SERIAL --right-rigid pico_tracker_right
```

评价完成后生成随时间推进的 3D 轨迹对比视频：

```bash
python tools/render_pico_tracker_evaluation_video.py \
  --metrics sessions/SESSION/evaluation/pico_tracker/pico_tracker_frame_metrics.csv \
  --output sessions/SESSION/evaluation/pico_tracker/pico_tracker_world_trajectories.mp4 \
  --fps 20 --playback-speed 2 --trail-seconds 5
```

如果标定已完成、后来只新增评价 session，先为新 session 单独运行
`synchronize_pico_nokov_tracker_rotation.py`，再运行 `evaluate_pico_tracker_nokov.py` 并指向旧标定 JSON；
不要用新评价数据重新拟合外参。完整三步命令见
[`docs/pico_tracker_nokov_operator_runbook_zh.md`](../docs/pico_tracker_nokov_operator_runbook_zh.md#71-标定已经完成后来新增一个评价-session)。

要评价 TacCap/UMI 实际输出的 TCP，而不只是 Tracker 原点，在评价命令中为左右侧传入
`--tcp-transform NAME,TX,TY,TZ,QW,QX,QY,QZ`。参数必须与被测
`xense-taccap-lerobot` 启动日志中的 `tracker→TCP` 完全一致。建议写入独立目录
`evaluation/taccap_umi/`，避免覆盖 Tracker 原点报告。该模式还会生成
`taccap_tcp_errors.png` 和 `taccap_tcp_world_trajectories.png`。这里两端共享同一个 CAD
变换，所以能验证运行时 TCP 轨迹，但不能独立验证 CAD 偏移本身。

联合外参完成后，可把三组 NOKOV 刚体/PICO 设备坐标系两两画出，并可选生成旋转视角视频：

```bash
python tools/visualize_pico_nokov_extrinsics.py \
  --calibration-json sessions/CALIBRATION_SESSION/calibration/pico_nokov_mount_extrinsics.json \
  --output sessions/CALIBRATION_SESSION/calibration/pico_nokov_mount_extrinsics_frames.png \
  --video sessions/CALIBRATION_SESSION/calibration/pico_nokov_mount_extrinsics_frames.mp4
```

红、绿、蓝分别为 X/Y/Z；NOKOV 刚体系用实线，变换后的 PICO 设备系用虚线，点线连接
两个坐标原点。图中的旋转角表示两套坐标轴定义的固定夹角，不是标定误差。

上面的默认图是成对外参图，每个子图都以对应刚体系为原点，因此刚体系画成单位姿态。
若要在同一个 NOKOV 世界中查看 CSV 某一真实帧的位置和四元数，增加评价 session 和帧索引：

```bash
python tools/visualize_pico_nokov_extrinsics.py \
  --calibration-json sessions/CALIBRATION_SESSION/calibration/pico_nokov_mount_extrinsics.json \
  --session-dir sessions/EVALUATION_SESSION \
  --nokov-frame-index 0 \
  --axis-length-mm 45 \
  --output sessions/EVALUATION_SESSION/evaluation/coordinate_frames/nokov_world_real_rigid_frames.png \
  --video sessions/EVALUATION_SESSION/evaluation/coordinate_frames/nokov_world_real_rigid_frames.mp4
```

世界快照图中的 NOKOV 刚体实线轴直接读取 `nokov_rigid_bodies.csv` 的实际位置和四元数；
虚线 PICO 设备轴是“实际刚体 pose × 安装外参”的推算结果，并非该时刻的 PICO 实测 pose。

另有一条与安装外参评价并行、互不覆盖的“初始帧增量”路线。先用标定 session 的
PICO 头显/NOKOV 头显刚体相对旋转求世界轴向 `Q_N<-P`，再分别把左右 Tracker 轨迹
首帧归零后评价。该路线不读取世界原点平移、`T_Bs_Ts`、`T_BH_H` 或 TCP 外参：

```bash
python tools/calibrate_pico_nokov_world_axes.py \
  --session-dir sessions/CALIBRATION_SESSION \
  --pico-tracker-serial LEFT_SERIAL \
  --validation-session-dir sessions/EVALUATION_SESSION

python tools/evaluate_pico_tracker_incremental_nokov.py \
  --session-dir sessions/EVALUATION_SESSION \
  --axis-mapping-json sessions/CALIBRATION_SESSION/calibration/pico_nokov_world_axis_mapping.json \
  --pair left,LEFT_SERIAL,pico_tracker_left \
  --pair right,RIGHT_SERIAL,pico_tracker_right
```

如果不需要逐轴方向，只比较两套系统各自相对初始局部坐标系的运动模长，可使用第三条
完全独立的标量评价路线。它不读取 Q、世界变换、安装外参或 TCP 外参：

```bash
python tools/evaluate_pico_tracker_motion_magnitude_nokov.py \
  --session-dir sessions/EVALUATION_SESSION \
  --sync-json sessions/EVALUATION_SESSION/synchronization/pico_nokov_sync.json \
  --pair left,LEFT_SERIAL,pico_tracker_left \
  --pair right,RIGHT_SERIAL,pico_tracker_right \
  --window-s 0.1 --window-s 1 --window-s 5
```

主指标为从初始帧开始的位移模长差和旋转角差，并附带固定时间窗口 RPE 模长。该指标
不检查方向；混合旋转时，位置模长仍与 PICO Tracker 原点和 NOKOV 刚体原点的选择有关。

同样的方法可直接评价 PICO 头显与其 NOKOV 头显刚体。两套头显轨迹分别以自己的首帧
归零，结果写入独立的 `evaluation/pico_head_motion_magnitude/`：

```bash
python tools/evaluate_pico_head_motion_magnitude_nokov.py \
  --session-dir sessions/EVALUATION_SESSION \
  --sync-json sessions/EVALUATION_SESSION/synchronization/pico_nokov_sync.json \
  --nokov-head-rigid-body pico_hmd \
  --nokov-rigid-body-csv sessions/EVALUATION_SESSION/nokov_cleaned/nokov_rigid_bodies_cleaned.csv \
  --allow-needs-review-sync
```

旋转角增量不受固定安装朝向影响；平移增量仍会受到 PICO 头显原点与 NOKOV 刚体中心
不重合产生的旋转杠杆臂影响，不能替代完成头显安装外参后的绝对位置 ATE。

生成该标量路线的动态曲线视频：

```bash
python tools/render_pico_tracker_motion_magnitude_video.py \
  --metrics sessions/EVALUATION_SESSION/evaluation/pico_tracker_motion_magnitude/initial_frame_magnitude_metrics.csv \
  --output sessions/EVALUATION_SESSION/evaluation/pico_tracker_motion_magnitude/local_motion_magnitude_trajectories.mp4 \
  --fps 30 --playback-speed 2
```

不使用 Q 强行叠加，但在四个独立初始局部三维空间中显示左右 PICO/NOKOV 轨迹和当前
姿态轴：

```bash
python tools/render_pico_tracker_local_3d_video.py \
  --session-dir sessions/EVALUATION_SESSION \
  --sync-json sessions/EVALUATION_SESSION/synchronization/pico_nokov_sync.json \
  --pair left,LEFT_SERIAL,pico_tracker_left \
  --pair right,RIGHT_SERIAL,pico_tracker_right \
  --output sessions/EVALUATION_SESSION/evaluation/pico_tracker_motion_magnitude/initial_local_3d_trajectories.mp4 \
  --fps 30 --playback-speed 2 --trail-seconds 5
```

生成可离线打开、支持鼠标拖动旋转和滚轮缩放的同步三维 HTML：

```bash
python tools/render_pico_tracker_local_3d_interactive.py \
  --session-dir sessions/EVALUATION_SESSION \
  --sync-json sessions/EVALUATION_SESSION/synchronization/pico_nokov_sync.json \
  --pair left,LEFT_SERIAL,pico_tracker_left \
  --pair right,RIGHT_SERIAL,pico_tracker_right \
  --output sessions/EVALUATION_SESSION/evaluation/pico_tracker_motion_magnitude/initial_local_3d_interactive.html \
  --sample-hz 20
```

页面包含同步播放/暂停、时间滑块、轨迹尾长、完整轨迹开关和统一视角控制；四个面板
仍是各自独立的初始局部坐标系，不使用 Q 或安装外参叠加。

安装外参方案完成后，把 PICO 和 NOKOV 的 Tracker 设备位姿真正转换到同一个 NOKOV
世界坐标系，并生成单窗口可拖动的完整 6DoF 叠加页面：

```bash
python tools/render_pico_tracker_world_3d_interactive.py \
  --session-dir sessions/EVALUATION_SESSION \
  --calibration-json sessions/CALIBRATION_SESSION/calibration/pico_nokov_mount_extrinsics.json \
  --sync-json sessions/EVALUATION_SESSION/synchronization/pico_nokov_sync.json \
  --nokov-rigid-body-csv sessions/EVALUATION_SESSION/nokov_cleaned/nokov_rigid_bodies_cleaned.csv \
  --output sessions/EVALUATION_SESSION/evaluation/pico_tracker/pico_tracker_world_trajectories_interactive.html \
  --sample-hz 20
```

该页面显示当前 PICO/NOKOV 世界 XYZ、完整三维位置误差和完整 SO(3) 姿态误差，并支持
左右侧切换、系统显示开关、播放、时间轴、轨迹尾迹、视角旋转/平移/缩放和正交观察预设。

输出写入 `evaluation/pico_tracker_incremental/`，不会覆盖原来的
`evaluation/pico_tracker/` 或 `evaluation/taccap_umi/`。若用同一个 session 求 `Q` 并评价，
程序会标记为 `needs_review`；正式结果应固定标定 session 的 `Q` 后评价另一个 session。

增量 CSV 可以使用同一个视频工具动态显示：

```bash
python tools/render_pico_tracker_evaluation_video.py \
  --metrics sessions/SESSION/evaluation/pico_tracker_incremental/incremental_frame_metrics.csv \
  --output sessions/SESSION/evaluation/pico_tracker_incremental/incremental_trajectories.mp4 \
  --pose-kind incremental --fps 20 --playback-speed 2 --trail-seconds 5
```

若 `device_timestamp_raw` 不是毫秒，给最后一个命令传正确的
`--nokov-time-scale`；当前现场数据每帧约增加 11，默认值 `0.001 s/unit` 正确。

项目自检：

```bash
cd /home/zdh/nokov_ego_hand_validation
./tools/check_project.sh
```

Linux 首次安装：

```bash
./tools/setup_nokov_linux.sh
conda activate nokov-ego-validation
```

启动 XINGYING：

```bash
./tools/launch_xingying_linux.sh
```

列出现场 MarkerSet 和刚体：

```bash
./tools/list_nokov_assets_linux.sh 10.1.1.198
```

若能读取资产描述但实时帧始终为 `0`，先在 XINGYING 的“数据广播”中：

1. 暂停 Live/Play；
2. 将网卡地址选为有线 NOKOV 网卡（本机现场为 `10.1.1.198`）；
3. 选择“组播”并勾选“使用 SDK”；
4. 重新启动 Live/Play，再运行环境检查。

若 XINGYING 与 Python SDK 客户端都运行在同一台 Linux 主机，并且组播模式仍然只
能读取资产描述而没有实时帧：暂停 Play，关闭“启用 SDK”，把“模式”从“组播”改为
“单播”，重新开启 SDK，再恢复 Play。同机采集优先使用单播，避免厂商服务关闭组播
回环时数据无法返回本机客户端。

Linux SDK 必须在 `Initialize()` 前注册回调，本项目入口已经按此顺序处理。若 UFW
的入站策略为 `DROP`，只允许专用相机网卡接收 NOKOV 子网流量（同时覆盖相机响应、
广播发现和 SDK 默认组播 `239.239.239.52`）：

```bash
sudo ufw allow in on enp8s0 from 10.1.1.0/24
```

本机厂商桌面入口 `/usr/share/applications/XINGYING.desktop` 使用 `sudo` 启动；当前
Linux 构建需要管理员权限才能正常连接镜头。因此应关闭已有实例后统一使用
`./tools/launch_xingying_linux.sh`，脚本默认采用与桌面入口相同的 `sudo` 模式。
只有确认另一套 XINGYING 构建不需要管理员权限时，才使用
`XINGYING_USE_SUDO=0 ./tools/launch_xingying_linux.sh`。

只采集头环刚体，不采 Hand(24)：

```bash
./tools/capture_nokov_linux.sh \
  --session session_head_sync_001 \
  --mode rigid \
  --duration 0
```

使用 EGO IMU 和 NOKOV 头环刚体角速度估计时间偏移：

```bash
./tools/run_nokov_python.sh tools/synchronize_ego_imu_nokov.py \
  --ego-mcap sessions/session_head_sync_001/ego/recording.mcap \
  --nokov-csv sessions/session_head_sync_001/nokov/nokov_rigid_bodies.csv \
  --rigid-body head_rigidbody \
  --output-dir sessions/session_head_sync_001/synchronization \
  --nokov-time-field device_timestamp_raw \
  --nokov-time-scale 0.001
```

完整现场步骤见 `docs/head_rigidbody_imu_time_sync_zh.md`。

时间同步和 VIO 空间手眼标定统一入口：

```bash
./tools/run_nokov_python.sh tools/run_ego_nokov_alignment.py \
  --session-dir sessions/session_head_sync_001 \
  --rigid-body head_rigidbody \
  --max-offset-s 30 \
  --fine-time-correction-s 0.01
```

新 session 不应直接复制示例的 `0.01 s`，省略该参数或使用该 session 自己确认的细化量。
统一结果写入：

```text
sessions/SESSION_NAME/calibration/ego_nokov_alignment_summary.json
```

PICO Tracker 与 NOKOV 在同一台电脑采集时，默认使用“主机单调时间先验＋左右 Tracker
自身旋转微调＋分块独立验证”：

```bash
python3 tools/synchronize_pico_nokov_tracker_rotation.py \
  --session-dir sessions/SESSION_NAME \
  --pair left,LEFT_SERIAL,pico_tracker_left \
  --pair right,RIGHT_SERIAL,pico_tracker_right \
  --output-dir sessions/SESSION_NAME/synchronization \
  --nokov-time-scale 0.001 \
  --smooth-ms 200 \
  --block-s 8
```

主机接收时间不是设备测量时间；该模式用主机时间拟合 `a` 和粗偏移，固定 `a` 后只用
Tracker 旋转角速度估计 `b`。异常旋转区间会被屏蔽，偶数 8 秒块拟合，奇数块独立验证。

候选的第二层同步验证会在奇数验证块中检测运动开始/停止边界，不参与默认硬门槛：

```bash
python3 tools/validate_pico_nokov_motion_events.py \
  --sync-json sessions/SESSION_NAME/synchronization/pico_nokov_sync.json
```

输出事件时间残差、状态一致率、运动区间 IoU 和可视化。阈值只从偶数训练块估计，事件指标只在
奇数验证块统计，避免用同步拟合动作验证自身。录制没有明确、持续停顿时会返回
`insufficient_events`，此时不能据此判定同步好坏。

把 PICO 和 NOKOV 的初始帧归一化轨迹叠加到一个可拖动三维视口：

```bash
python3 tools/render_pico_tracker_overlay_3d_interactive.py \
  --session-dir sessions/SESSION_NAME \
  --sync-json sessions/SESSION_NAME/synchronization/pico_nokov_sync.json \
  --nokov-rigid-body-csv sessions/SESSION_NAME/nokov_cleaned/nokov_rigid_bodies_cleaned.csv \
  --pair left,LEFT_SERIAL,pico_tracker_left \
  --pair right,RIGHT_SERIAL,pico_tracker_right \
  --output sessions/SESSION_NAME/evaluation/pico_tracker_motion_magnitude/initial_local_3d_overlay_interactive.html
```

页面支持左右侧切换、轨道旋转、平移、缩放、时间轴、播放、尾迹、视角预设和系统显隐。
方向叠加只有在 NOKOV 刚体局部轴与 Tracker 局部轴代表相同物理方向时才可解释；报告中的
位移模长与旋转角误差不依赖该固定轴向关系。

采集双手 30 秒：

```bash
./tools/capture_nokov_linux.sh \
  --session session_bimanual_001 \
  --mode bimanual \
  --left-hand Body1_Left \
  --right-hand Body1_Right \
  --duration 30
```

持续采集双手直到按 `Ctrl+C`：

```bash
./tools/capture_nokov_linux.sh \
  --session session_bimanual_002 \
  --mode bimanual \
  --duration 0
```

检查新采集：

```bash
./tools/check_capture.sh ./sessions/session_001
```

检查已完成映射与外参的 session：

```bash
./tools/check_calibrated_session.sh ./sessions/session_001
```

对已经完成同步、相机外参和严格六目融合的 session，运行完整 21 点位置与 15 个手指弯曲角评价：

```bash
conda run --no-capture-output -n ego-hand \
  python tools/analyze_wilor_nokov_full_hand.py \
  --session-dir sessions/SESSION_NAME \
  --dataset sessions/SESSION_NAME/evaluation/FUSION_RUN/normalized_multiview \
  --camera camera2 \
  --calibration-json sessions/SESSION_NAME/visualization/camera2_multiframe_groundtruth/T_camera_head_rigidbody_multiframe.json \
  --fusion sessions/SESSION_NAME/evaluation/FUSION_RUN/fusion_multiview_full/accepted.jsonl \
  --output-dir sessions/SESSION_NAME/evaluation/wilor_nokov_full_21_joint_angle_v1
```

该命令不会覆盖原有整手平移和五指尖结果。位置报告包含全 21 点的局部偏差消除 ATE，
以及 33 ms、100 ms、500 ms、1 s 的三维位移向量 RPE；角度报告同时保留原始绝对误差、
每个角度固定偏差消除后的误差和角度变化 RPE。15 个角度是由三个连续物理 Marker/关节点
直接形成的几何弯曲角，不应写成完整 MANO 21-DOF 解剖学角度。

单独检查 NOKOV TRC：

```bash
./tools/run_nokov_python.sh tools/inspect_nokov_hand_export.py \
  sessions/session_001/nokov/hand24.trc \
  --expected-markers 24
```

单独检查 SDK CSV：

```bash
./tools/run_nokov_python.sh tools/inspect_nokov_hand_export.py \
  sessions/session_001/nokov/nokov_markers.csv \
  --markerset "Right Hand(24)" \
  --expected-markers 24
```

C3D 检查需要可选依赖：

```bash
python3 -m pip install -r tools/requirements-validation.txt
```

Windows 兼容入口（不再是主流程）：

```text
list_nokov_assets.cmd
capture_nokov_30s.cmd
```

## Files

```text
launch_xingying_linux.sh
    按本机厂商桌面入口的 sudo 模式启动 XINGYING，并检查网卡、UFW、重复实例和残留采集进程。

setup_nokov_linux.sh
    使用 environment.yml 创建统一的 Conda 采集和后处理环境。

run_nokov_python.sh
    优先使用 nokov-ego-validation Conda 环境；采集时允许退回系统 Python。

list_nokov_assets_linux.sh
    连接现场 SDK Server 并保存实时资产描述。

capture_nokov_linux.sh
    创建 session 并包装刚体/双手两种 Linux 采集模式。

check_nokov_linux_environment.py
    检查 Linux、XINGYING、NOKOV SDK、实时刚体和 Hand(24) 资产。

capture_nokov_hand24.py
    通过 NOKOV SDK 记录 MarkerSet、刚体、刚体 marker、骨骼和时间戳。

synchronize_ego_imu_nokov.py
    通过 EGO IMU 与 NOKOV 头环刚体角速度模长估计第一阶段时间偏移，
    并将90 Hz NOKOV位置/姿态插值到每条真实200 Hz EGO IMU时间戳。

export_ego_vio_pose.py
    从 DAS-Ego VIO MCAP 的 /robot0/vio/eef_pose 导出 TUM 位姿文本。

calibrate_ego_vio_nokov.py
    使用同步后的 NOKOV 刚体与 Ego/VIO 位姿求解 AX=XB、T_B_E 和世界变换。

calibrate_pico_nokov_world_axes.py
    使用 PICO 头显/NOKOV 头显刚体的空间旋转增量估计 Q_N<-P，保存轴向转换、稳定性诊断
    和坐标轴可视化；不使用左右 Tracker 位姿值求 Q。

evaluate_pico_tracker_incremental_nokov.py
    将 PICO/NOKOV 左右轨迹分别按第一帧归零，只用 Q 统一世界轴向，输出并行的逐帧
    位置/旋转增量误差、CSV、图表和中文报告，不覆盖安装外参评价。

evaluate_pico_head_motion_magnitude_nokov.py
    使用现有 PICO—NOKOV 时间同步，分别将 PICO 头显和 NOKOV 头显刚体以各自首帧归零，
    输出相对首帧及0.1/1/5秒窗口的平移模长和旋转角增量误差。

run_ego_nokov_alignment.py
    一次执行时间同步、VIO 位姿导出、空间标定并生成统一 JSON 报告。

render_nokov_wilor_camera_alignment.py
    把时间同步后的NOKOV左右手24点和EGO/WiLoR左右手21点投到同一GEN原始相机画面，
    输出视频、预览图、逐帧CSV和空间投影诊断报告。

analyze_wilor_nokov_motion.py
    使用严格多视角融合结果统计五个指尖的二维/三维误差和整手质心平移误差，
    输出NOKOV/WiLoR同步双画面视频、指尖轨迹、整手轨迹、图表和CSV/JSON。

analyze_wilor_nokov_full_hand.py
    延续相同同步、左右身份和24→21物理Marker映射，评价左右手全部21个位置点和15个
    三点几何弯曲角，输出逐样本CSV、逐关节/逐角度汇总JSON、中文报告及误差热力图。

diagnose_nokov_coordinate_chain.py
    逐层检查NOKOV世界、头环刚体、VIO body、GEN base、相机光学系和Double-Sphere投影，
    对比漏变换/矩阵正逆/轴重标定候选并输出四宫格、曲线、逐帧CSV与诊断JSON；
    使用--render-videos时还会输出轴修正版、拟合修正版和三联前后对比视频。

refine_nokov_marker_camera_alignment.py
    旧的单帧图像辅助诊断器。它会用一帧亮斑做局部 SE(3) 修正，不应用作最终外参，
    也不应用它输出的、只统计近邻命中点的误差判断整段投影质量。

calibrate_nokov_camera_multiframe.py
    推荐的相机投影标定器。直接使用多帧 RGB 反光球与同步 NOKOV Hand(24) 建立
    3D--2D 对应，按“空间拟合/时间选择/最终留出”三组帧求固定
    T_camera_head_rigidbody；报告全部留出对应点误差和检测/关联覆盖率，并可输出完整视频。

evaluate_wilor_against_nokov.py
    使用同步 NOKOV 物理球参考评价 WiLoR 的 camera2 2D 预测和可选的六目 3D 融合，
    输出逐帧、逐关节、手指弯曲角误差及评价视频。正式 3D 评价直接使用融合文件报告的
    `side`，不会借助 NOKOV 纠正左右身份；`--fusion-identity-mode oracle` 只用于诊断。

六目 detector 左右分类在反光手套上失效时，融合器可使用
`--detector-handedness repair`：左右手分别选择跨相机锚点，用多视角几何关联检测框，
再按 GEN raw IMU `+X` 指向佩戴者左侧的约定和腕点时序连续性确定物理身份。原始
`detector_is_right` 会保留为审计字段，不参与硬过滤。

run_coordinate_diagnostics.sh
    统一串联坐标链候选诊断和反光球图像辅助 SE(3) 修正，自动使用 session 的标准路径。

run_regression_tests.sh
    统一运行 Python 编译检查、采集/同步/空间/相机核心测试、Double-Sphere 测试和 Git 空白检查。

inspect_nokov_hand_export.py
    检查 TRC、C3D 或 SDK CSV 的点名、数量、帧率和缺失率。

inspect_ego_output.py
    检查 accepted.jsonl 的 21×3 结构、左右手数量、时间戳和无效关节。

check_session.py
    检查一次 session 的采集数据、点名、同步、头部刚体、外参和映射。

check_project.sh
    使用随附参考数据检查项目结构和解析器。

check_capture.sh
    检查现场采集阶段所需文件并生成 evaluation 报告。

check_calibrated_session.sh
    对映射、同步和外参完成后的 session 执行严格检查。

test_capture_core.py
    回归检查 NOKOV 9999999.0 缺失哨兵的有效性判断。

test_camera_alignment_core.py
    回归检查Double-Sphere投影、90/30 Hz Marker插值和无序双手中心关联。
```

对反光球清晰可见的 session，推荐直接做多帧标定和留出帧验证：

```bash
conda run --no-capture-output -n ego-hand env \
  PYTHONPATH="$PWD/tools:$PWD/ego_wilor/scripts" \
  python tools/calibrate_nokov_camera_multiframe.py \
  --session-dir sessions/SESSION_NAME \
  --dataset sessions/SESSION_NAME/visualization/normalized_multiview_300 \
  --hand-eye-json sessions/SESSION_NAME/calibration/T_nokov_ego_vio_provisional.json \
  --camera camera2 \
  --output-dir sessions/SESSION_NAME/visualization/camera2_multiframe_groundtruth \
  --render-video
```

`T_camera_head_rigidbody_multiframe.json` 保存 camera2 外参、可供其他 GEN 相机复用的
`T_raw_imu_head_rigidbody`、时间微调、留出帧误差及关联覆盖率。两段视频分别是最终叠加和
物理初值/多帧结果的左右对比。

以下旧单帧命令仅保留给诊断和历史结果复现，不作为最终投影：

```bash
python3 tools/refine_nokov_marker_camera_alignment.py \
  --session-dir sessions/session_head_sync_004 \
  --dataset sessions/session_head_sync_004/visualization/normalized_multiview_300 \
  --fusion sessions/session_head_sync_004/visualization/fusion_multiview_300_ignore_handedness \
  --diagnostic-summary sessions/session_head_sync_004/visualization/coordinate_chain_diagnostic/summary.json \
  --camera camera2 \
  --output-dir sessions/session_head_sync_004/visualization/marker_ball_refinement \
  --calibration-frame-index 152 \
  --preview-count 8 \
  --render-videos
```

输出目录中的 `calibration_marker_ball_observations.jpg` 用白色亮斑标出自动匹配的
实际球心；`camera2_marker_skeleton_refined_alignment.mp4` 同时显示三种点位；
`camera2_before_after_marker_refinement.mp4` 用左右两列对比图像辅助修正前后结果。
静态预览包含 `--preview-count` 个时间采样，另加校准帧（若校准帧不在采样中）。
该旧方法依赖单帧对应，可能把检测或关联误差吸收到外参中；不要把它生成的视频当作真值。

Hand(24) 到 WiLoR 21 点的同步投影、严格六目融合、整手/指尖序列指标、全21点位置与
15个几何弯曲角评价均已实现。完整 MANO 21-DOF 中的拇指对掌和各 MCP 外展角需要先固定
掌局部坐标与解剖轴定义，不能由当前表面 Marker 三点夹角报告替代。
