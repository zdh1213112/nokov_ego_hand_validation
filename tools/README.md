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

run_ego_nokov_alignment.py
    一次执行时间同步、VIO 位姿导出、空间标定并生成统一 JSON 报告。

render_nokov_wilor_camera_alignment.py
    把时间同步后的NOKOV左右手24点和EGO/WiLoR左右手21点投到同一GEN原始相机画面，
    输出视频、预览图、逐帧CSV和空间投影诊断报告。

analyze_wilor_nokov_motion.py
    使用严格多视角融合结果统计五个指尖的二维/三维误差和整手质心平移误差，
    输出NOKOV/WiLoR同步双画面视频、指尖轨迹、整手轨迹、图表和CSV/JSON。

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

后续 Hand(24) 真值评价仍待实现：

```text
convert_nokov_24_to_ego21.py
evaluate_wilor_against_nokov.py
render_nokov_wilor_comparison.py
```
