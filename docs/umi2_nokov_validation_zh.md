# UMI2 双爪相机坐标精度验证

在本仓库根目录运行。AprilTag 识别项目只需导出左右爪轨迹。验证工具独立读取 EGO 头部 IMU、Nokov 原始刚体和标记点，不调用识别项目的 Python 模块，不需要房间地图。

## 数据与坐标约定

每段分别准备三个目录。

- `TRACKING` 下应有 `left/global_poses.npz` 和 `right/global_poses.npz`。标定另需对应的 `global_poses.csv`。两侧使用同一组相机时间戳。12 月 8 日的套件使用 32 mm 标签，左爪参考码 2，右爪参考码 3。
- `EGO` 是含 `*calibration_imu.yaml` 和 MCAP 的同段 EGOViewer 目录。对时只使用头部角速度。可用 `--clock 同段/head_clock.json` 替代 `--ego`，复用该次录制的对时。不要跨录像复用时差。
- `NOKOV` 下应有 `nokov_rigid_bodies.csv`、`nokov_rigid_body_markers.csv`。刚体名分别为 `orbbec_ego4`、`left_umi2_tag` 和 `right_umi2_tag`，SDK 时间戳为毫秒，位置为毫米。

优先使用轨迹自带的 `exposure_timestamp_us`。缺少时，必须提供已标定的 `--exposure-offset-us`。示例的 −9982 µs 来自指定设备和曝光配置，不应套用到其他配置。已有曝光时刻时，传入相同偏移不会二次扣减，偏移冲突会报错。

## 一条命令完成标定和多段对照

在仓库根目录运行。首次使用先执行 `python3 -m pip install -r tools/requirements-umi2.txt`。将下方目录变量设为实际路径。标定段和每个测试段各填三个目录，顺序为双爪轨迹、EGO 录像、Nokov 原始 CSV。

```bash
python3 tools/compare_umi2_nokov.py \
  --calibrate "$CAL_TRACKING" "$CAL_EGO" "$CAL_NOKOV" \
  --test "$TEST_TRACKING" "$TEST_EGO" "$TEST_NOKOV" \
  --output output/umi2/compare_01
```

可重复添加 `--test`。各段相机时间范围不能重叠，输出请选择新目录或空目录。默认使用原始轨迹标定，冻结参数后只用测试段滤波轨迹评分。标定只在本次对照开始时执行。后续新录像可直接使用任一方案的 `calibration/calibration.json` 单段验收。

- `sdk` 使用 SDK 头部姿态。默认联合标定头部和双爪，已有头部外参时可用 `--sdk-head-mount head_mount.json` 固定基线头部外参。
- `stable_clock` 使用独立的联合标定、固定头部标记点和 IMU 三轴角增量复核。
- `--ablation` 额外输出仅固定标记点的 `stable`。提供了基线头部外参时，还会输出 SDK 联合标定的 `joint`，用于分辨每一步的影响。

先看 `report.md` 和 `comparison.json`。报告按单爪时间戳、状态和曝光时刻逐项核对，只比较各方案共同有效的位姿。所有方案都按 SDK 的速度划分高速样本。JSON 另存标定文件 SHA-256、各方案参考无效数和单爪统计。各方案自己的 `test_01/summary.json` 使用自身参考计算速度和有效性，因此可能与对照汇总不同。旋转复核统一使用基线对时和外参，单独检查标记点数量变化时的陀螺仪一致性。

### 复现 12 月 8 日的历史对照

下面的路径用于本机存档。旧版原始标定和最终滤波轨迹分别保存在 NPZ 和 CSV 中。用 `--filtered-csv` 时，工具按 `side` 与 `timestamp_us` 一一匹配，读取测试段的 `status`、`tx_m,ty_m,tz_m` 与 `qx,qy,qz,qw`。只从 NPZ 继承时间和参考码，忽略 CSV 中的历史误差、速度和真值。仅在确认导出轨迹与 NPZ 的相机系和参考码一致时使用。正常新录像直接使用上方命令。

```bash
T=../apriltag/outputs/position_3mm_1210/final
E=../apriltag/recordings/20261208/ego_umi2_20261208
N=../apriltag/recordings/20261208/session_umi2_20261208
/usr/bin/python3 tools/compare_umi2_nokov.py \
  --calibrate "$T/200116" "$E"/*_200116 "$N"/*_200119_*/nokov \
  --test "$T/200425" "$E"/*_200425 "$N"/*_200428_*/nokov \
  --test "$T/200531" "$E"/*_200531 "$N"/*_200534_*/nokov \
  --sdk-head-mount output/umi2_1216/head_mount.json --ablation \
  --filtered-csv ../apriltag/outputs/fusion_1216/poses.csv \
  --output output/umi2_compare_1216_replay
```

20:01:16 用于标定。20:04:25 和 20:05:31 用于开发复测，共 5169 个有效单爪位姿，SDK 基线与固定点加对时复核的平均位置差分别为 7.940 mm 和 5.814 mm。这个差值衡量参考方法的影响，不能当作识别精度提升。新数据应在采集前确定验收方法。

## 为什么两条坐标转换路径相等

![左爪标签到头部刚体的两条坐标转换路径](umi2_extrinsics.svg)

设标签系中任意一个点的齐次列向量为 `p`。沿蓝线，先用视觉测量 C 转到相机系，再用相机安装外参 X 转到头部刚体系，得到 `X C p`。沿绿线，先用标签安装外参 Y 转到夹爪刚体系，再用 B 转到 Nokov 世界系。头部位姿 A 的方向是头部到世界，因此回到头部要用 A 的逆，得到 `A⁻¹ B Y p`。

同一时刻，两条路径对每个点都应给出相同的头部坐标，所以理想情况下 `X C = A⁻¹ B Y`。实际观测有噪声，程序用多帧数据让两条路径的旋转和平移差异尽量小。验收时再左乘 `X⁻¹`，将动捕参考换到相机系，与 C 比较。

## 一次标定

如只需单独标定一种方案，使用下面的命令。

```bash
python3 tools/evaluate_umi2_nokov.py \
  --tracking "$CAL_TRACKING" --ego "$CAL_EGO" --nokov "$CAL_NOKOV" \
  --fit-mounts --exposure-offset-us -9982 \
  --output output/umi2/calibration
```

仅使用原始多码观测，至少三目、两个标签，重投影 RMS 小于 1.5 px。每三个合格样本取一个，每侧至少 30 个，标定时应绕多个轴转动。联合求解头部和双爪安装变换，再用原始位姿稳健估计各爪固定安装变换。已有头部外参时可用 `--head-mount head_mount.json` 替换 `--fit-mounts`。JSON 中 `head_from_cam` 是从 cam_0 到头部刚体的 4×4 刚体矩阵，平移单位为米。

## 可选对照实验

默认沿用 Nokov SDK 的头部位姿。可在单独的目录标定固定标记点方案，用头部陀螺仪复核时差。对照时两套方案使用相同的原始标定轨迹和测试轨迹。

```bash
python3 tools/evaluate_umi2_nokov.py \
  --tracking "$CAL_TRACKING" --ego "$CAL_EGO" --nokov "$CAL_NOKOV" \
  --fit-mounts --head-reference stable --vector-clock --exposure-offset-us -9982 \
  --output output/umi2/stable_calibration

python3 tools/evaluate_umi2_nokov.py \
  --tracking "$TEST_TRACKING" --ego "$TEST_EGO" --nokov "$TEST_NOKOV" \
  --calibration output/umi2/stable_calibration/calibration.json \
  --exposure-offset-us -9982 --output output/umi2/stable_test_01
```

- `--head-reference stable` 在每段合格的头部动捕帧中取始终可见且属于标定模板的标记 ID 交集，用同一组点逐帧做刚体配准。模板坐标和安装外参在标定后冻结。共同点少于三个、重复编号或点集过于接近直线时停止。单帧配准 RMS 超过 2 mm 时舍弃该参考帧。检查 `head_fit` 中的点号、接受帧数和残差。该方法需要整段动捕数据。
- `--vector-clock` 先按 SDK 头部角速率估计时差，再用三个轴的角增量复核。用相距十个动捕帧的窗口，在原时差附近 ±40 ms 内搜索。只有整段与前后半段修正量的极差不超过 1 ms、各自绝对值至少 1 ms 且代价均下降时才采用整段修正。运动不足或复核不一致时保留原时差。检查 `head_clock.json` 的 `vector_check`。对时不使用夹爪误差。
- 两个开关可以分别使用，只在标定时指定。验收时自动读取 `calibration.json` 的 `policy`，旧标定文件沿用 SDK。若复用 `--clock`，须来自同一段录像和相同的对时策略。

对照时核对每个单爪的时间戳、状态和动捕有效性。不同参考可能改变速度分组，比较高速误差时应按基线的时间戳和左右爪固定样本。两个参考的差异反映验证链路的不确定性。更换验收标准前应另取未参与开发的新录像复核。

## 冻结标定后逐段验收

```bash
python3 tools/evaluate_umi2_nokov.py \
  --tracking "$TEST_TRACKING" --ego "$TEST_EGO" --nokov "$TEST_NOKOV" \
  --calibration output/umi2/calibration/calibration.json \
  --exposure-offset-us -9982 --output output/umi2/test_01
```

默认验证 `T_cam0_global_filtered`，加 `--stream raw` 验证原始轨迹。每段指定独立输出目录。对双爪和使用 SDK 位姿的头部，工具按标记 ID 对齐不同录制的 SDK 刚体坐标定义，检验至少四个共同标记和不超过 1 mm 的配准 RMS。仅在对应标记的直接 RMS 位移超过 2 mm 时转换坐标。此过程不使用测试段视觉轨迹拟合外参。安装位置、参考码或标记布局变化后需重新标定。

约定 `T_A_B` 将 B 系坐标映射到 A 系。统一 SDK 坐标定义后，每帧的参考位姿为

```text
T_cam0_tag = inverse(T_world_head @ T_head_cam0) @ T_world_hand @ T_hand_tag
```

同一曝光时刻比较标签中心三维欧氏距离及相对旋转角。动捕参考要求至少三个可用标记、标记 RMS 不超过 2 mm、前后 SDK 帧号相邻且间隔不超过 18 ms。无可靠真值时不计入误差。

- `head_clock.json` 记录头部对时结果。检查两半录像的时差、相关性和备选相关峰。头部运动不足或时差不稳定会影响结论。
- `summary.json` 分左右和合计给出均值、P95、有效数量、缺失数量及真值不可用数量。高速按相机系下真值中心速度大于 0.5 m/s 分组。整体统计含视觉恢复和插值，另外单列视觉及插值。合计按可评分单爪位姿加权。
- `per_pose.csv` 保留逐帧状态、参考有效性、速度和误差。缺失与无真值可能重叠。跨段汇总应合并逐帧记录再求分位数。
- `overlaps_training` 表示时间范围是否与标定段重叠。验收需排除重叠段，还需另行确认测试数据未用于调参。结果包含头部与夹爪安装外参、对时和动捕本身的不确定性。

## 可选复核双爪 TCP 与头部旋转波动

使用同一段的 `stable_clock` 对时结果和冻结的标定。将 `EXTRINSICS` 指向按当前 TacCap 2 URDF 导出的 `extrinsics.json`，其中 `hands[side].tags[参考码 ID].tag_from_tcp` 是以米为单位的 4×4 刚体变换。确认实物版本、左右爪和参考码对应。此项同时需要原始 EGO 录像和对时文件，输出选择空目录。

```bash
python3 tools/compare_umi2_tcp_imu.py \
  --tracking "$TEST_TRACKING" --ego "$TEST_EGO" --nokov "$TEST_NOKOV" \
  --extrinsics "$EXTRINSICS" \
  --calibration output/umi2/compare_01/stable_clock/calibration/calibration.json \
  --clock output/umi2/compare_01/stable_clock/test_01/head_clock.json \
  --output output/umi2/tcp_01
```

缺少曝光时刻时另传对应的 `--exposure-offset-us`。工具保留原始光学参考，另用头部陀螺仪积分和光学姿态约束旋转漂移。漂移采用双向高斯加权，标准差 100 ms，单侧窗口 300 ms，供离线分析。头部平移、双爪动捕、视觉轨迹与对时均不变。

- `tcp_poses.npz` 中每个夹爪的 `fused_body`、`fused_tag`、`fused` 为融合参考在 cam_0 下的 SDK 刚体、参考码和名义 TCP 位姿。`optical` 对应纯光学头部姿态。`visual_tag` 和 `visual` 分别为滤波视觉码和名义 TCP。键名带 `left_` 或 `right_` 前缀。
- `comparison.csv` 和 `summary.json` 对比相同样本。`midpoint_mm` 为动捕 TCP 中间帧偏离前后两帧匀速预测的距离，包含真实加速度。若视觉侧也使用头部 IMU，融合结果不能用作独立真值。
- 两侧都用 `T_cam0_tcp = T_cam0_tag @ T_tag_tcp`。同一名义外参会掩盖共同建模偏差。测量实物指尖绝对精度需另用独立接触点或指尖跟踪基准，并记录夹爪开合状态。
