# PICO Tracker—NOKOV 真值测试现场操作清单

本文是现场执行版清单。坐标系、联合外参算法和误差定义见
[PICO Motion Tracker—NOKOV 6DoF 真值系统开发与测试手册](pico_tracker_nokov_ground_truth_development_zh.md)。

本次被测入口是 `xense-taccap-lerobot` 的 `lerobot-teleoperate` 和它实际使用的
`Pico4TrackerReader`。不启动 `lerobot-record`，不生成 LeRobot 数据集。

## 1. 先填写现场参数

全文使用以下占位符，执行前必须替换成真实值：

```text
LEFT_SERIAL   = 左 Tracker 完整序列号
RIGHT_SERIAL  = 右 Tracker 完整序列号

头显 NOKOV 刚体       = pico_hmd
左 Tracker NOKOV 刚体 = pico_tracker_left
右 Tracker NOKOV 刚体 = pico_tracker_right
NOKOV Server           = 10.1.1.198
```

当前现场已通过“只移动一个物理 Tracker”确认，实际映射为：

```text
LEFT_SERIAL  = PC2310MLL6151677G
RIGHT_SERIAL = PC2310MLL6151686G
```

这组实测物理映射优先于序列号奇偶规则。命令中显式传入
`--robot.left_tracker_serial`/`--robot.right_tracker_serial` 会绕过自动奇偶分配。头显/Tracker
支架或左右安装发生变化时，必须重新做单设备移动确认，不能照抄旧映射。

推荐的三个 session：

```text
session_pico_smoke_20260908_001   30 秒冒烟检查
session_pico_cal_20260908_001     60～90 秒安装外参标定
session_pico_eval_20260908_001    不参与标定的正式评价
```

每次重新采集都必须换新 session 名。Unity VR Client 重启或 recenter 后也必须换新 session。

## 2. 启动设备和服务

1. 在 XINGYING 中加载本次 NOKOV 相机标定和三个刚体。
2. 开启 SDK/Data Adapter，确认三个刚体均能稳定显示。
3. 开启并配对左右 PICO Tracker。
4. 在头显中启动 Unity VR Client。
5. 启用 Head Tracking 和 Motion/Tracker Independent Tracking。
6. 此后不要重启 Unity，不要 recenter。

启动 XenseVR PC Service：

```bash
/opt/apps/roboticsservice/runService.sh
```

另一个终端确认服务存在：

```bash
pgrep -af RoboticsServiceProcess
```

确认当前 `lerobot-teleoperate` 已识别 validation 参数：

```bash
cd /home/zdh/xense-taccap-lerobot
conda activate xense-taccap

lerobot-teleoperate --robot.type=bi_taccap_gripper --help | \
  grep tracker_validation
```

必须看到：

```text
--robot.tracker_validation_output_dir
--robot.tracker_validation_overwrite
```

## 3. 查询 serial 和 NOKOV 刚体

只能在 teleoperate 尚未运行时执行 PICO `--list-only`：

```bash
cd /home/zdh/nokov_ego_hand_validation

./tools/list_nokov_assets_linux.sh 10.1.1.198

./tools/capture_pico_tracking.sh \
  --session pico_discovery_20260908 \
  --list-only
```

记录完整的 `LEFT_SERIAL` 和 `RIGHT_SERIAL`。移动单个 Tracker，核对其物理左右身份；不要
只根据返回数组下标猜左右。当前现场最终确认 `...1677G` 是物理左侧，`...1686G` 是物理
右侧，与“左奇数、右偶数”规则一致。

## 4. 第一次：30 秒冒烟采集

### 4.1 终端 A：NOKOV

```bash
cd /home/zdh/nokov_ego_hand_validation
conda activate nokov-ego-validation

./tools/capture_nokov_linux.sh \
  --session session_pico_smoke_20260908_001 \
  --mode multi-rigid \
  --server 10.1.1.198 \
  --rigid-body pico_hmd \
  --rigid-body pico_tracker_left \
  --rigid-body pico_tracker_right \
  --duration 0
```

### 4.2 终端 B：PICO/teleoperate

```bash
cd /home/zdh/xense-taccap-lerobot
conda activate xense-taccap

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
  --robot.tracker_validation_output_dir=/home/zdh/nokov_ego_hand_validation/sessions/session_pico_smoke_20260908_001/pico \
  --fps=30 \
  --display_data=true
```

动作顺序：

1. 全部静止 5 秒；
2. 只移动左 Tracker；
3. 只移动右 Tracker；
4. Tracker 尽量保持不动，只移动头显；
5. 左右 Tracker 分别做少量平移和三轴旋转；
6. 最后全部静止 5 秒。

约 30 秒后，先在终端 B 按 `Ctrl+C`，等待 teleoperate 完成断开和 metadata 写入；再在
终端 A 按 `Ctrl+C`。最后停止 XINGYING CAP 原始录制。

### 4.3 检查冒烟数据

```bash
cd /home/zdh/nokov_ego_hand_validation
conda activate nokov-ego-validation

python3 tools/check_pico_tracker_session.py \
  --session-dir sessions/session_pico_smoke_20260908_001 \
  --tracker LEFT_SERIAL \
  --tracker RIGHT_SERIAL \
  --rigid-body pico_hmd \
  --rigid-body pico_tracker_left \
  --rigid-body pico_tracker_right
```

只有结尾出现下面这行，才进入正式标定：

```text
PICO/NOKOV raw session: OK
```

如果失败，不要继续。先检查输出中的具体失败项、左右 serial、刚体名、时间戳倒退、PICO
missing 计数和 NOKOV `queue_dropped_frames`，修好后使用新的 smoke session 重录。

## 5. 第二次：正式安装外参标定采集

保持 Marker 支架、Tracker 安装和 XINGYING 刚体定义不变。重新执行两个采集命令，只把
session 改为 `session_pico_cal_20260908_001`。

### 5.1 终端 A：NOKOV

```bash
cd /home/zdh/nokov_ego_hand_validation
conda activate nokov-ego-validation

./tools/capture_nokov_linux.sh \
  --session session_pico_cal_20261102_001 \
  --mode multi-rigid \
  --server 10.1.1.198 \
  --rigid-body pico_hmd \
  --rigid-body pico_tracker_left \
  --rigid-body pico_tracker_right \
  --duration 0
```

### 5.2 终端 B：PICO/teleoperate

```bash
cd /home/zdh/xense-taccap-lerobot
conda activate xense-taccap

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
  --robot.tracker_validation_output_dir=/home/zdh/nokov_ego_hand_validation/sessions/session_pico_cal_20260908_001/pico \
  --fps=30 \
  --display_data=true
```
```bash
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
  --robot.left_tracker_serial=PC2310MLL6151677G \
  --robot.right_tracker_serial=PC2310MLL6151686G \
  --robot.tracker_validation_output_dir=/home/zdh/nokov_ego_hand_validation/sessions/session_pico_cal_20261102_001/pico \
  --fps=30 \
  --display_data=true
```

标定动作持续 60～90 秒：

1. 开始静止 5 秒；
2. 左 Tracker 快速转一次并停顿；
3. 右 Tracker 快速转两次，使用不同停顿间隔；
4. 分别做 X/Y/Z 三方向平移；
5. 分别做 yaw/pitch/roll，旋转轴不能只有一个；
6. 头显和两个 Tracker 做非周期复合运动；
7. 覆盖工作空间中心和边缘；
8. 结束静止 5 秒。

停止顺序仍是 teleoperate → NOKOV CSV → XINGYING CAP。然后把上一节的检查命令中的
session 改成 `session_pico_cal_20260908_001` 再运行一次，必须为 `OK`。

## 6. 第三次：独立评价采集

评价数据绝对不能复用标定录制。再次执行两个采集命令，把 session 改为
`session_pico_eval_20260908_001`，但不得重新粘 Marker、移动支架或修改 NOKOV 刚体定义。

评价动作建议持续 90～180 秒：

1. 开始静止 5 秒，用于本 session 的固定世界对齐；
2. 头显不动，左右 Tracker 分别运动；
3. Tracker 放在桌面不动，只移动头显；
4. 慢速走直线、圆和 8 字；
5. 做已知方向的 X/Y/Z 平移；
6. 做 yaw/pitch/roll 旋转；
7. 头显和 Tracker 同时移动；
8. 结束静止 5 秒。

PICO 终端输出目录必须是：

```text
/home/zdh/nokov_ego_hand_validation/sessions/session_pico_eval_20260908_001/pico
```

采集完成后，把检查命令中的 session 改为 `session_pico_eval_20260908_001`，再次确认
`PICO/NOKOV raw session: OK`。

## 7. 数据全部采完后的统一处理命令

标定 session 和评价 session 都通过原始数据检查后，运行：

```bash
cd /home/zdh/nokov_ego_hand_validation
conda activate nokov-ego-validation

./tools/run_pico_tracker_validation.sh \
  --calibration-session session_pico_cal_20260908_001 \
  --evaluation-session session_pico_eval_20260908_001 \
  --head-rigid pico_hmd \
  --left-serial LEFT_SERIAL \
  --left-rigid pico_tracker_left \
  --right-serial RIGHT_SERIAL \
  --right-rigid pico_tracker_right \
  --nokov-time-scale 0.001
```

该命令依次执行：

```text
标定 session 时间同步
评价 session 时间同步
使用标定 session 求 T_BH_H、T_BL_TL、T_BR_TR
使用独立评价 session 计算位置和旋转误差
```

任一步返回 `needs_review` 或 `fail` 时会停止。不要用允许跳过质量门的诊断参数生成正式结论。

### 7.1 标定已经完成，后来新增一个评价 session

如果标定 session 已经生成 `calibration/pico_nokov_mount_extrinsics.json`，后来又录制了一个
新 session，则不要重新标定。目录名中的 `cal`/`eval` 不决定用途；只要新数据没有参与
外参求解，就可以把它作为独立评价数据。按以下三步执行。

第一步，先清洗 NOKOV 刚体姿态，再生成新评价 session 自己的时间同步结果。清洗根据
NOKOV 自己记录的刚体 marker 几何识别错误解算，能重解算则替换，否则剔除；不读取
PICO 数据。原始 CSV 不会被覆盖：

```bash
python tools/clean_nokov_rigid_body_poses.py \
  --session-dir sessions/EVALUATION_SESSION
```

定量分析使用 `nokov_cleaned/nokov_rigid_bodies_cleaned.csv`；带来源标签的短缺口补齐结果
`nokov_rigid_bodies_filled.csv` 只用于连续可视化。随后使用左右 Tracker 自身旋转运行默认同步：

```bash
python tools/synchronize_pico_nokov_tracker_rotation.py \
  --session-dir sessions/EVALUATION_SESSION \
  --nokov-rigid-body-csv sessions/EVALUATION_SESSION/nokov_cleaned/nokov_rigid_bodies_cleaned.csv \
  --pair left,LEFT_SERIAL,pico_tracker_left \
  --pair right,RIGHT_SERIAL,pico_tracker_right \
  --output-dir sessions/EVALUATION_SESSION/synchronization \
  --nokov-time-scale 0.001 \
  --smooth-ms 200 \
  --block-s 8
```

这是当前默认策略：先把 PICO 和 NOKOV 的设备时间分别拟合到本机
`time.perf_counter_ns()` 单调时钟，得到时钟比例 `a` 和粗偏移；固定 `a`，再在粗偏移附近
`+-100 ms` 内用左右 Tracker 自身的旋转角速度模长共同精修 `b`。两路数据虽由同一台电脑采集，但
`host_receive_perf_ns` 记录的是 SDK 数据到达回调的时刻，不是传感器曝光/测量时刻，
因此不能简单令两路主机接收时间完全相等。

程序屏蔽超过 `10 deg/step`、`15 rad/s` 或 `50 ms` 的异常步骤及其前后 `150 ms`，重采样到
100 Hz 后使用 200 ms 居中平滑。每 8 秒分段，偶数段只用于拟合，奇数段只用于验证；左右侧
和各有效分块等权。导出偏移不读取验证段，运动数据也不会重新拟合 `a`。

先查看 `sessions/EVALUATION_SESSION/synchronization/pico_nokov_sync.json` 和同步图。
只有报告状态为 `ok` 才能进入正式标定/评价。主要门槛为：每侧至少两个有效训练块和验证块、
各侧训练/验证相关性不低于 0.90、左右独立偏移差不超过 10 ms、验证块偏移残差 P95 不超过
10 ms，且相关峰不落在搜索边界。脚本退出码 0 表示通过，1 表示已生成但需复核，2 表示无法
完成。不能为让状态变绿而降低门槛，也不能把 1 ms 搜索步长解释成绝对同步精度。

可选地检查留出块中的旋转启停边界：

```bash
python tools/validate_pico_nokov_motion_events.py \
  --sync-json sessions/EVALUATION_SESSION/synchronization/pico_nokov_sync.json
```

只有专门录制了多次“静止 2–3 秒 → 运动 2–3 秒 → 静止 2–3 秒”的数据，该诊断才有足够事件。
`insufficient_events` 表示采集协议不适合计算启停残差，不能解释为同步通过或失败。该项目前不
参与默认硬门槛；详见时间同步文档第 11 节。

完整算法、`_005` 示例和结论边界见
[`pico_tracker_nokov_time_synchronization_zh.md`](pico_tracker_nokov_time_synchronization_zh.md)。
旧 `synchronize_pico_nokov.py` 和历史 `synchronization_host_hybrid/` 结果只保留作兼容与诊断，
新 session 不再默认使用。

第二步，加载旧标定外参、评价新 session。该命令不会重新拟合安装外参：

```bash
python tools/evaluate_pico_tracker_nokov.py \
  --session-dir sessions/EVALUATION_SESSION \
  --calibration-json sessions/CALIBRATION_SESSION/calibration/pico_nokov_mount_extrinsics.json
```

第三步，查看报告：

```bash
python3 -m json.tool \
  sessions/EVALUATION_SESSION/evaluation/pico_tracker/summary.json
```

下面是 2026-09-08 `_005` 标定、`_006` 独立评价的旧方法历史命令，仅用于复现既有结果，
新 session 不应照抄：

```bash
cd /home/zdh/nokov_ego_hand_validation
conda activate nokov-ego-validation

python tools/synchronize_pico_nokov.py \
  --session-dir sessions/session_pico_cal_20260908_006 \
  --pico-tracker-serial PC2310MLL6151686G \
  --nokov-head-rigid-body pico_hmd \
  --nokov-tracker-rigid-body pico_tracker_right \
  --smooth-ms 200 \
  --min-correlation 0.80

python tools/evaluate_pico_tracker_nokov.py \
  --session-dir sessions/session_pico_cal_20260908_006 \
  --calibration-json sessions/session_pico_cal_20260908_005/calibration/pico_nokov_mount_extrinsics.json

python3 -m json.tool \
  sessions/session_pico_cal_20260908_006/evaluation/pico_tracker/summary.json
```

### 7.2 并行路线：初始帧归零的轨迹增量误差

这条路线不替代也不覆盖上一节的安装外参评价。它只使用世界轴向旋转 `Q_N<-P`，不读取
世界原点平移、`T_BH_H`、`T_Bs_Ts` 或 Tracker→TCP 外参。

先用标定 session 的头显运动估计轴向 Q：

> 只有两个录制共享同一次 Unity/PICO 世界初始化，且中间没有重启、recenter 或重新建图，
> 才能把一个 session 的 Q 固定给另一个 session。若 PICO 世界重新初始化，世界原点平移
> 虽然仍会被首帧归零消掉，但世界轴朝向可能改变，必须为新 session 重新求 Q。

```bash
python tools/calibrate_pico_nokov_world_axes.py \
  --session-dir sessions/CALIBRATION_SESSION \
  --pico-tracker-serial LEFT_SERIAL \
  --nokov-head-rigid-body pico_hmd \
  --nokov-reference-rigid-body pico_tracker_left \
  --validation-session-dir sessions/EVALUATION_SESSION
```

然后固定这个 Q，评价另一个 session：

```bash
python tools/evaluate_pico_tracker_incremental_nokov.py \
  --session-dir sessions/EVALUATION_SESSION \
  --axis-mapping-json sessions/CALIBRATION_SESSION/calibration/pico_nokov_world_axis_mapping.json \
  --pair left,LEFT_SERIAL,pico_tracker_left \
  --pair right,RIGHT_SERIAL,pico_tracker_right
```

该程序计算：

```text
delta_p(t) = p(t) - p(t0)
delta_R(t) = R(t) R(t0)^T
delta_p_P_in_N = Q delta_p_P
delta_R_P_in_N = Q delta_R_P Q^T
```

输出目录固定为：

```text
evaluation/pico_tracker_incremental/
├── summary.json
├── incremental_frame_metrics.csv
├── incremental_ground_truth_report_zh.md
├── incremental_trajectories.png
├── incremental_position_errors.png
└── incremental_rotation_errors.png
```

如果用同一个 session 同时求 Q 和评价，程序会明确标记 `needs_review`，只作为诊断；正式
结果必须使用另一个 session 固定 Q 后评价。同步或 Q 报告不是 `ok` 时，程序默认拒绝继续，
`--allow-needs-review-*` 只用于人工复核后的诊断结果。

如果每次录制都会重启 PICO 应用，推荐在一次连续 PICO 世界会话中划分两个互不重叠的
动作段：开头的头显丰富旋转段只用于求 Q，后面的 Tracker 测试段只用于误差评价。这样
既保留同一世界轴朝向，也避免在完全相同的数据段上拟合并评价 Q。

当前 `_005` 同 session 诊断实际使用：

```bash
python tools/calibrate_pico_nokov_world_axes.py \
  --session-dir sessions/session_pico_cal_20260908_005 \
  --pico-tracker-serial PC2310MLL6151677G \
  --nokov-head-rigid-body pico_hmd \
  --nokov-reference-rigid-body pico_tracker_left \
  --validation-session-dir sessions/session_pico_cal_20260908_006 \
  --allow-needs-review-sync

python tools/evaluate_pico_tracker_incremental_nokov.py \
  --session-dir sessions/session_pico_cal_20260908_005 \
  --axis-mapping-json sessions/session_pico_cal_20260908_005/calibration/pico_nokov_world_axis_mapping.json \
  --pair left,PC2310MLL6151677G,pico_tracker_left \
  --pair right,PC2310MLL6151686G,pico_tracker_right \
  --allow-needs-review-sync \
  --allow-needs-review-axis-mapping
```

这些允许选项是因为 `_005` 同步报告仍为 `needs_review`，并且同一数据被用于 Q 求解与
Tracker 评价；不能把这条命令生成的状态改写成正式独立 `pass`。

生成增量轨迹视频：

```bash
python tools/render_pico_tracker_evaluation_video.py \
  --metrics sessions/SESSION/evaluation/pico_tracker_incremental/incremental_frame_metrics.csv \
  --output sessions/SESSION/evaluation/pico_tracker_incremental/incremental_trajectories.mp4 \
  --pose-kind incremental \
  --fps 20 --playback-speed 2 --trail-seconds 5
```

### 7.3 并行路线：各自初始局部坐标系的运动模长

不比较 XYZ 方向、也不使用 Q 或任何安装外参时，运行：

```bash
python tools/evaluate_pico_tracker_motion_magnitude_nokov.py \
  --session-dir sessions/EVALUATION_SESSION \
  --sync-json sessions/EVALUATION_SESSION/synchronization/pico_nokov_sync.json \
  --pair left,LEFT_SERIAL,pico_tracker_left \
  --pair right,RIGHT_SERIAL,pico_tracker_right \
  --window-s 0.1 --window-s 1 --window-s 5
```

程序分别计算 `inverse(T(0)) T(t)`，只比较平移部分的模长和旋转部分的角度，同时输出
固定窗口的局部运动模长误差。该结果是坐标无关的标量一致性，不是逐轴或完整 6DoF 误差。

## 8. 查看最终结果

```bash
cd /home/zdh/nokov_ego_hand_validation

python3 -m json.tool \
  sessions/session_pico_eval_20260908_001/evaluation/pico_tracker/summary.json
```

主要文件：

```text
sessions/session_pico_cal_20260908_001/
├── synchronization/pico_nokov_sync.json
└── calibration/pico_nokov_mount_extrinsics.json

sessions/session_pico_eval_20260908_001/
├── synchronization/pico_nokov_sync.json
└── evaluation/pico_tracker/
    ├── summary.json
    ├── pico_tracker_frame_metrics.csv
    ├── pico_tracker_world_trajectories.png
    └── pico_tracker_errors.png
```

需要动态查看轨迹时：

```bash
python tools/render_pico_tracker_evaluation_video.py \
  --metrics sessions/EVALUATION_SESSION/evaluation/pico_tracker/pico_tracker_frame_metrics.csv \
  --output sessions/EVALUATION_SESSION/evaluation/pico_tracker/pico_tracker_world_trajectories.mp4 \
  --fps 20 --playback-speed 2 --trail-seconds 5
```

先检查：

1. 两个同步 JSON 的 `status` 是否为 `ok`；
2. 标定 JSON 的 `status` 是否为 `ok`；
3. `summary.json` 总体和左右侧的 `status` 是否为 `pass`；
4. `relative_to_head`：排除头显移动后的 Tracker 相对精度；
5. `world`：每次 Unity 启动后的固定 PICO 世界轨迹精度；
6. 误差曲线中是否存在明显跳变、遮挡丢失或左右身份交换。

## 9. 第一轮通过后做什么

第一轮通过后，固定同一套安装外参，按主手册 S0～S9 测试矩阵采集至少 3 组独立评价
session。每次 Unity 重启都建立新 session 和新的世界对齐，但只要 Marker 支架、设备安装和
NOKOV 刚体定义未改变，就不要重新优化 `T_BH_H/T_BL_TL/T_BR_TR`。

如果 Marker 支架、Tracker 安装位置或 NOKOV 刚体定义发生变化，旧安装外参立即失效，必须
重新采集 calibration session。只有需要另外验证 LeRobot 数据集写盘/编码时才启动
`lerobot-record`；它不属于本文的 Tracker 轨迹、平移和旋转精度测试。

```bash
python3 tools/evaluate_pico_nokov_endpoint_displacement.py \
  --session-dir sessions/session_pico_nokov_20260918_002 \
  --pair left,PC2310MLL6151677G,pico_tracker_left \
  --pair right,PC2310MLL6151686G,pico_tracker_right \
  --head-rigid pico_hmd \
  --window-s 0.5
```

## 10. 头显旋转和平移混合运动的跨数据集评价

首末位移模长比较没有校正头显刚体与 PICO 头显定位中心之间的杠杆臂。对混合运动，先清洗
`006`、`007` 的 NOKOV 头显刚体数据，再用 `006` 标定固定安装外参，用 `007` 验证：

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

结果在 `sessions/session_pico_nokov_20260918_007/evaluation/pico_head_mount_cross_session/`。
先读 `report.md` 的质量限制，再看 `summary.json` 的首末位移、逐帧初始相对 6DoF 误差、
时间偏移敏感性和前后段外参稳定性。若同步未通过或外参不稳定，结果只能作为探索性诊断，
不可写成独立的头显毫米级绝对精度。算法及输出说明见 `tools/README.md` 的对应章节。

若只比较两套系统各自相对初始同步帧的位移/旋转**模长**，不求安装外参：

```bash
python3 tools/evaluate_pico_head_native_increments.py \
  --session-dir sessions/session_pico_nokov_20260918_007 \
  --head-rigid pico_hmd --endpoint-window-s 0.5
```

输出 `evaluation/pico_head_native_increments/report.md`、`summary.json` 和逐帧 CSV。
混合旋转时，平移模长差含有头显刚体原点与定位中心的杠杆臂效应；这一路线只用于运动量
对比，不能直接表述为同一物理点的定位误差。
