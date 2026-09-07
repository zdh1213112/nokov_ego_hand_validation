# PICO Motion Tracker—NOKOV 6DoF 真值系统开发与测试手册

## 0. 文档目的

本文给出一条从现有代码出发、可以逐步实施的 PICO Motion Tracker 轨迹与旋转
真值测试路线。被测系统位于：

```text
/home/zdh/xense-taccap-lerobot
```

NOKOV 真值系统位于：

```text
/home/zdh/nokov_ego_hand_validation
```

测试目标分为三层：

1. 评价 PICO Tracker 原点的 6DoF 跟踪精度；
2. 评价头显运动时，Tracker 相对头显的跟踪精度；
3. 评价当前项目实际输出的夹爪 TCP/EE 轨迹精度。

本文先说明坐标链和标定原理，再给出必须开发的代码、推荐的数据格式、现场采集步骤、
评测指标和验收顺序。标有“待开发”的命令在相应代码完成前不能直接运行。

---

## 1. 先明确当前代码实际输出什么

### 1.1 PICO 原始坐标系

`xense-taccap-lerobot` 中的 XenseVR 服务提供：

```python
xrt.get_headset_pose()
xrt.get_motion_tracker_pose()
xrt.get_motion_tracker_serial_numbers()
xrt.get_motion_tracker_velocity()
xrt.get_motion_tracker_acceleration()
xrt.get_time_stamp_ns()
xrt.get_motion_timestamp_ns()
```

原始 Tracker pose 顺序为：

```text
[x, y, z, qx, qy, qz, qw]
```

原始 PICO/xrt 坐标系约定为：

| 轴 | 正方向 |
|---|---|
| `+X` | 右 |
| `+Y` | 上 |
| `+Z` | 朝向使用者/后 |

它是右手坐标系。原点在 Unity VR Client 启动时建立，代码将其描述为“应用启动时的
头显位置”。头显随后移动时，原点不应跟着头显平移；重启 Unity Client 会建立新的原点。

因此当前 PICO 输出应理解为：

```text
T_P0_H(t)   头显 H 在 PICO 原始世界 P0 中的位姿
T_P0_T(t)   Tracker T 在 PICO 原始世界 P0 中的位姿
```

这里和全文都采用：

```text
T_A_B 将 B 坐标中的点变换到 A 坐标
```

### 1.2 项目中的 FLU world

`tracker.py` 默认执行固定轴重排：

```text
world_x = -pico_z
world_y = -pico_x
world_z =  pico_y
```

对应矩阵：

```text
    [ 0  0 -1 ]
G = [-1  0  0 ]
    [ 0  1  0 ]
```

位姿不是只改位置，而是完整共轭变换：

```text
T_P_T = G · T_P0_T · G^-1
T_P_H = G · T_P0_H · G^-1
```

变换后的 `P` 坐标系为：

```text
+X 前，+Y 左，+Z 上（FLU）
```

Rerun 图中的大坐标轴就是这个固定 PICO tracking world 的 FLU 表达，不是随当前头显
一起运动的局部坐标轴。

### 1.3 Tracker 与 TCP/EE 不是同一个 frame

当前代码继续右乘固定安装变换：

```text
T_P_E = T_P_T · T_T_E
```

其中 `T_T_E` 是 Tracker 到夹爪末端 TCP/EE 的 CAD 变换。左右侧分别定义在：

```text
/home/zdh/xense-taccap-lerobot/
  src/lerobot/robots/taccap_gripper/ee_transform.py
```

当前平移模长约为 `194～195 mm`。因此：

```text
raw tracker pose  ≠ world tracker pose ≠ tcp pose
```

真值系统必须同时保留这三层，不能只保存 `tcp.*`。

### 1.4 当前代码已经有的数据与缺口

| 项目 | 当前状态 | 真值测试要求 |
|---|---|---|
| 原始 Tracker pose | `get_pose_raw()` 可以读取 | 必须写入验证文件 |
| FLU Tracker pose | 内部已计算 | 必须写入验证文件 |
| TCP pose | 已进入 LeRobot observation/action | 保留 |
| 头显 pose | `get_headset_pose()` 已有；启用头部相机时写 `head_camera.*` | 与相机开关解耦，始终可记录 |
| PICO Motion 时间戳 | binding 已提供 | 当前 `tracker.py` 未保存，必须补齐 |
| Tracker 有效/陈旧状态 | 当前超时后仍返回最后一帧 | 必须显式记录 valid、duplicate、age |
| NOKOV 多刚体 | SDK 帧中有全部刚体 | 当前采集器只筛选一个，必须改为多刚体 |

结论：现有数据读取能力够用，但当前普通 LeRobot 数据集不能直接当作高精度真值测试输入。

---

## 2. 真值系统的硬件结构

### 2.1 单 Tracker 最小配置

NOKOV 中创建两个刚体：

```text
pico_hmd
pico_tracker_01
```

### 2.2 双夹爪推荐配置

NOKOV 中创建三个刚体：

```text
pico_hmd
pico_tracker_left
pico_tracker_right
```

建议每个刚体使用至少 4 个不对称分布的反光 Marker：

- 三个点可以解算刚体，但四个以上能提供遮挡冗余；
- Marker 支架必须与设备刚性连接；
- 不要遮挡 PICO 头显或 Tracker 自身用于跟踪的传感器；
- 左右支架使用不同几何形状，避免 XINGYING 误认；
- 完成刚体创建后，不得重新粘贴 Marker 或移动支架；
- 记录刚体名称、Marker ID、支架版本和安装照片。

### 2.3 NOKOV frame 定义

NOKOV 输出：

```text
T_N_BH(t)  头显 Marker 刚体 BH 在 NOKOV 世界 N 中的位姿
T_N_BL(t)  左 Tracker Marker 刚体 BL 在 NOKOV 世界 N 中的位姿
T_N_BR(t)  右 Tracker Marker 刚体 BR 在 NOKOV 世界 N 中的位姿
```

NOKOV 原始位置单位是毫米，进入矩阵计算前必须乘 `0.001` 变成米。四元数顺序是
`qx,qy,qz,qw`。

---

## 3. 最终要标定哪些固定变换

每个 Marker 刚体的原点和轴向由 XINGYING 建立，不会天然等于 PICO 的设备 frame。
需要求：

```text
X_H = T_BH_H   PICO头显 frame H → NOKOV头显刚体 BH
X_L = T_BL_TL  PICO左Tracker frame TL → NOKOV左刚体 BL
X_R = T_BR_TR  PICO右Tracker frame TR → NOKOV右刚体 BR
```

这些是机械安装外参。只有在 Marker 支架、Tracker/头显安装和 XINGYING 刚体定义完全
没有变化时才能复用。

每次 Unity Client 启动还需要一个新的世界对齐：

```text
Y = T_N_P   PICO FLU world P → NOKOV world N
```

`X_H/X_L/X_R` 与硬件安装绑定；`Y` 与本次 Unity 启动建立的 PICO 世界原点绑定。两者
不能混为一个矩阵。

---

## 4. 第一阶段开发：可靠记录 PICO 原始数据

### 4.1 不直接使用普通 LeRobot episode 做第一版标定

当前 `Pico4TrackerReader` 后台约 90 Hz 轮询并缓存最新位姿，LeRobot 录制循环只取得
缓存的最新值。当前 `_latest_ts` 是读取完成时的 `time.monotonic()`，而不是
`get_motion_timestamp_ns()` 返回的 PICO 设备时间。

这会产生三个问题：

1. 不能准确把 PICO 位姿和 NOKOV 位姿配到同一时刻；
2. 重复读取同一 Tracker 帧时无法识别 duplicate；
3. Tracker 丢失后继续返回最后一帧，数据表面上仍像有效位姿。

第一版应该新增独立验证记录器，不改变训练数据 schema。

### 4.2 修改 C++ binding：提供原子快照

修改：

```text
/home/zdh/xense-taccap-lerobot/
  src/lerobot/teleoperators/pico4/
  xensevr-pc-service-pybind/bindings/py_bindings.cpp
```

新增接口建议命名：

```python
get_motion_tracker_snapshot()
get_headset_snapshot()
```

`get_motion_tracker_snapshot()` 应在同一把 `motionMutex` 下复制：

```text
motion_timestamp_ns
tracker_count
tracker serial numbers
tracker poses
tracker velocities
tracker accelerations
```

`get_headset_snapshot()` 应在同一个状态结构中原子返回：

```text
head_timestamp_ns
head pose
head tracking status/confidence（上游数据存在时）
```

不能依次调用三个独立 getter 后假设它们来自同一 SDK 数据包。回调应先把 JSON 解析到
局部变量，再在一次加锁中发布完整快照。

### 4.3 修改 `Pico4TrackerReader`

修改：

```text
/home/zdh/xense-taccap-lerobot/
  src/lerobot/teleoperators/pico4/tracker.py
```

缓存中新增：

```text
_latest_device_timestamp_ns
_latest_host_receive_perf_ns
_latest_host_receive_unix_ns
_latest_motion_sequence
_latest_valid
_latest_duplicate
```

新增只供验证使用的访问器，例如：

```python
get_validation_sample()
```

返回至少包含：

```text
serial
pico_timestamp_ns
host_receive_perf_ns
host_receive_unix_ns
raw_pose_xyzw
raw_pose_wxyz
world_pose_wxyz
tcp_pose_wxyz
velocity
acceleration
valid
duplicate
age_s
```

不要改变已有 `get_action()` 的 9维 `tcp.*` 对外合同。

### 4.4 新增 PICO 验证记录器

建议新增：

```text
/home/zdh/xense-taccap-lerobot/
  src/lerobot/teleoperators/pico4/record_tracking_validation.py
```

建议输出两个长表，而不是把多个 Tracker 强行塞进一行：

#### `pico_head_poses.csv`

```text
head_timestamp_ns
host_receive_perf_ns
host_receive_unix_ns
valid
x_m,y_m,z_m
qx,qy,qz,qw
```

#### `pico_tracker_poses.csv`

```text
motion_timestamp_ns
host_receive_perf_ns
host_receive_unix_ns
serial
valid
duplicate
x_m,y_m,z_m
qx,qy,qz,qw
vx,vy,vz
wx,wy,wz
```

CSV 中优先保存 PICO 原始 `P0` 坐标和原始 `xyzw` 四元数。FLU、TCP 和 6D rotation
都可以离线确定性重建。为了审计方便，也可以额外保存它们，但原始列不能被覆盖。

记录器必须：

- 通过现有 `xrt_session` 管理 SDK 生命周期，不能自行直接调用 `xrt.init()/close()`；
- 根据 serial 固定左右 Tracker 身份，不能依赖返回数组的瞬时下标；
- 只在 `motion_timestamp_ns` 更新时写一组新 Tracker 行；
- 对头显和 Motion 使用各自设备时间戳；
- 同时记录 host monotonic/unix 接收时间，用于网络延迟诊断但不作为主时间轴；
- 收到全零 pose、非有限数、异常四元数或设备消失时写 `valid=0`，不能伪装成正常零位姿；
- 在 metadata JSON 中记录 Unity 启动、连接、停止、序列号和坐标约定。

待开发的目标命令可以设计为：

```bash
cd /home/zdh/xense-taccap-lerobot

python -m lerobot.teleoperators.pico4.record_tracking_validation \
  --output /home/zdh/nokov_ego_hand_validation/sessions/SESSION/pico \
  --tracker PC...LEFT \
  --tracker PC...RIGHT \
  --duration 0
```

`--duration 0` 表示按 `Ctrl+C` 停止。

---

## 5. 第二阶段开发：NOKOV 同时记录三个刚体

当前：

```text
tools/capture_nokov_hand24.py
```

虽然 SDK 回调包含全部刚体，但程序通过单个 `--head-rigidbody` 只保留一个 ID。需要保持
兼容的同时新增可重复参数：

```bash
--rigid-body pico_hmd
--rigid-body pico_tracker_left
--rigid-body pico_tracker_right
```

建议修改内容：

1. `--rigid-body` 使用 `action="append"`；
2. `--head-rigidbody` 保留为兼容别名；
3. 初始化时验证所有指定名字都存在；
4. 回调中保留所选 ID 集合，而不是单个 `selected_head_ids`；
5. `capture_metadata.json` 保存 `selected_rigid_bodies`；
6. 每个刚体分别保存 Marker ID 和定义；
7. `check_capture.sh` 检查每个刚体的有效率、帧率、最长丢失段和平均残差。

同步采集必须由一个 SDK 客户端完成。不要开三个终端分别录三个刚体，因为独立进程会
引入额外接收差异，也可能受到 SDK Server 客户端限制。

待开发的目标命令：

```bash
cd /home/zdh/nokov_ego_hand_validation

./tools/capture_nokov_linux.sh \
  --session session_pico_calibration_001 \
  --mode multi-rigid \
  --server 10.1.1.198 \
  --rigid-body pico_hmd \
  --rigid-body pico_tracker_left \
  --rigid-body pico_tracker_right \
  --duration 0 \
  --start-delay 5
```

---

## 6. 第三阶段开发：PICO—NOKOV 时间同步

### 6.1 不能按帧号配对

PICO Tracker 约 90 Hz，NOKOV 当前现场也约 90 Hz，但两者：

- 开始时间不同；
- 时钟原点不同；
- 网络接收延迟不同；
- 可能丢帧或重复帧；
- 长录制可能有时钟比例误差。

因此不能使用“PICO 第 N 帧对应 NOKOV 第 N 帧”。

### 6.2 时间映射

需要估计：

```text
t_nokov_relative = a · t_pico_relative + b
```

其中：

- `b` 是启动时间偏移；
- `a` 是时钟比例，短录制第一轮可固定为 `1`；
- 长录制再估计 `a`，检查漂移。

### 6.3 推荐同步信号

头显会移动，所以推荐先构造相对位姿：

```text
Q_s(t) = inverse(T_P_H(t)) · T_P_Ts(t)
C_s(t) = inverse(T_N_BH(t)) · T_N_Bs(t)
```

从相邻四元数计算角速度模长：

```text
omega_pico(t)  = relative angular speed of Q_s
omega_nokov(t) = relative angular speed of C_s
```

角速度模长不依赖两个刚体局部轴的固定旋转，因此可以在安装外参未知时用于时间同步。

标定录制开始时做一组不对称动作：

1. 静止 3 秒；
2. 左 Tracker 快速转一次，停顿；
3. 右 Tracker 快速转两次，停顿时间不同；
4. 同时做几个不等间隔的复合旋转；
5. 再静止 3 秒。

避免连续匀速画圆或完全周期性摆动，否则互相关可能出现多个相似峰。

### 6.4 同步程序输出

新增：

```text
tools/synchronize_pico_nokov.py
```

输入：

```text
pico/pico_head_poses.csv
pico/pico_tracker_poses.csv
nokov/nokov_rigid_bodies.csv
```

输出：

```text
synchronization/pico_nokov_sync.json
synchronization/pico_nokov_aligned_signals.csv
synchronization/pico_nokov_sync.png
synchronization/nokov_poses_at_pico_timestamps.csv
synchronization/interpolation_validation.json
```

插值规则：

- NOKOV 位置：线性插值；
- NOKOV 姿态：最短路径四元数 SLERP；
- 头显和 Tracker 必须插值到同一个 PICO 目标时刻；
- 默认不得跨越超过 `50 ms` 的 NOKOV 数据空洞；
- PICO 头显 pose 与 Motion pose 时间不完全相同时，也要插值或选择有明确误差上限的近邻；
- 所有输出保留 `valid_interpolation` 和左右括号帧。

初始质量建议：

```text
角速度相关系数 >= 0.90
安全插值覆盖率 >= 95%
NOKOV queue_dropped_frames = 0
```

相关性不足时应重录同步动作，不应手工拖动曲线直到“看起来对齐”。

---

## 7. 第四阶段开发：联合安装外参标定

### 7.1 为什么必须联合标定

直接计算：

```text
inverse(T_N_BH) · T_N_BL
```

得到的是“左 Marker 刚体相对头显 Marker 刚体”，而 PICO 提供的是“PICO Tracker
frame 相对 PICO 头显 frame”。两个刚体的原点和轴都不相同，不能直接相减。

### 7.2 单侧方程

同步后，对左侧定义：

```text
C_L(t) = inverse(T_N_BH(t)) · T_N_BL(t)
Q_L(t) = inverse(T_P_H(t))  · T_P_TL(t)
```

未知安装外参满足：

```text
C_L(t) · X_L = X_H · Q_L(t)
```

右侧同理：

```text
C_R(t) · X_R = X_H · Q_R(t)
```

左右两侧共享同一个 `X_H`。现有 `calibrate_ego_vio_nokov.py` 已经实现相同形式的
`M_i X = Y E_i` 求解，可以抽取其旋转、平移和稳健残差部分。

### 7.3 推荐求解方式

新增：

```text
tools/calibrate_pico_tracker_nokov.py
```

实施顺序：

1. 用现有单侧 `M X = Y E` 分别得到左、右初值；
2. 检查两个单侧解出的 `X_H` 是否接近；
3. 在 `SE(3)` 上联合优化 `X_H/X_L/X_R`；
4. 使用 Huber 或 `soft_l1` loss 降低偶发丢点影响；
5. 标定帧和验证帧分开；
6. 输出每一项变换的方向、单位、四元数顺序和矩阵。

优化残差同时包含：

```text
rotation residual: Log(R_left · R_right^-1)
translation residual: p_left - p_right
```

旋转残差用弧度进入优化，报告时转换成度；位置以米优化，报告时转换成毫米。

### 7.4 标定动作

标定约 `60～90 s`。头显正常佩戴，左右夹爪分别完成：

1. 前、后、左、右、上、下位置；
2. 每个位置静止约 1 秒；
3. 分别做 yaw、pitch、roll；
4. 做同时含平移和旋转的 8 字运动；
5. 左右夹爪交叉运动；
6. 头显也做少量三轴转动和位置变化；
7. 最后回到几个起始姿态。

退化动作包括：

- 只做平移；
- 只绕单一轴旋转；
- Tracker 始终与头显保持固定关系；
- 全程动作很小；
- 大量周期性重复动作。

这些情况会导致外参平移或旋转不可观测。

### 7.5 标定输出

```text
calibration/pico_nokov_mount_extrinsics.json
```

必须包含：

```text
T_BH_H
T_BL_TL
T_BR_TR
transform_convention
source_session
PICO/NOKOV coordinate conventions
calibration frame count
held-out residual statistics
first-half/second-half stability
status: provisional 或 final
```

只有使用独立数据验证后才能把状态改为 `final`。

---

## 8. 每次 Unity 启动后的世界对齐

安装外参标定完成后，每个新的 PICO 运行 session 仍要建立：

```text
Y = T_N_P
```

在测试开始的 `3～5 s` 静止区间，对每帧计算：

```text
Y_i = T_N_BH(i) · X_H · inverse(T_P_H(i))
```

平移取稳健中位数，旋转取四元数/Rotation mean，得到固定的 `Y`。之后整段世界轨迹
评价中冻结 `Y`。

禁止用每帧 `Y_i` 动态修正 Tracker 世界轨迹后再声称是“绝对世界精度”，因为这样会把
PICO 头显 SLAM 漂移和重定位误差消掉。

每次发生以下任一事件，都要重新建立 `Y`：

- Unity Client 重启；
- PICO recenter/reset tracking；
- tracking origin 模式改变；
- PICO 世界发生明显跳变；
- 开始新的独立测试 session。

---

## 9. 第五阶段开发：三层评价

新增：

```text
tools/evaluate_pico_tracker_nokov.py
```

### 9.1 第一层：Tracker 相对头显

PICO：

```text
Q_s^pico(t) = inverse(T_P_H(t)) · T_P_Ts(t)
```

NOKOV 真值：

```text
Q_s^gt(t) =
  inverse(T_N_BH(t) · X_H) · (T_N_Bs(t) · X_s)
```

比较 `Q_s^pico` 和 `Q_s^gt`。这个结果主要反映 Tracker 相对头显的误差，PICO 世界
整体漂移在相对变换中大部分抵消。

### 9.2 第二层：固定 PICO 世界中的端到端误差

使用初始静止区间得到并冻结的 `Y`：

```text
T_N_Ts^pico(t) = Y · T_P_Ts(t)
T_N_Ts^gt(t)   = T_N_Bs(t) · X_s
```

这一层包含：

- 头显 SLAM 世界漂移；
- 世界重定位跳变；
- Tracker 自身误差；
- 时间同步残差；
- PICO/PC Service 链路影响。

这是当前 `tracker.py` 输出世界轨迹的主要端到端评价。

### 9.3 第三层：TCP/EE 误差

当前项目输出：

```text
T_N_Es^pico = Y · T_P_Ts · T_Ts_Es
```

有两种真值定义：

#### 方案 A：沿用同一个 Tracker→EE CAD 变换

```text
T_N_Es^gt = T_N_Bs · X_s · T_Ts_Es
```

它适合检查坐标链实现，但两边共享同一个 CAD 变换，不能独立证明 CAD 偏移本身正确。

#### 方案 B：独立建立 NOKOV 刚体→TCP 变换

通过 CAD、探针 pivot 标定或在 TCP 上安装可观测标定点，独立得到：

```text
Z_s = T_Bs_Es
T_N_Es^gt = T_N_Bs · Z_s
```

方案 B 才能完整评价当前 `ee_transform.py` 中约 195 mm 的偏移是否正确。正式 TCP
验收推荐采用方案 B。

---

## 10. 误差指标与计算方法

### 10.1 每帧位置误差

```text
e_p(t) = ||p_pico(t) - p_gt(t)||₂
```

报告单位为毫米，至少给出：

```text
median、mean、RMSE、P90、P95、P99、max
```

### 10.2 每帧旋转误差

```text
R_err(t) = R_gt(t)^-1 · R_pico(t)
e_R(t)   = rotation_angle(R_err(t))
```

报告单位为度。不要直接对四元数四个分量做欧氏距离，也不要把 `r1...r6` 当角度。

### 10.3 静态抖动

设备静止时报告：

```text
位置标准差 XYZ/3D
旋转标准差
峰峰值
P95误差
```

### 10.4 相对位姿误差 RPE

对 `0.1 s、1 s、10 s` 窗口计算：

```text
ΔT_pico = inverse(T_pico(t)) · T_pico(t+Δt)
ΔT_gt   = inverse(T_gt(t))   · T_gt(t+Δt)
```

比较两者的位置和旋转，用于区分固定偏置与短时漂移。

### 10.5 延迟

用高角速度或高加速度事件寻找 PICO 相对 NOKOV 的最佳时间移位，报告：

```text
估计延迟 median
不同片段延迟变化
host receive latency
设备时间戳到主机时间的波动
```

延迟必须作为结果报告，不能把每段数据单独平移到最佳位置后只报告“校正后精度”。

### 10.6 丢失和恢复

报告：

```text
有效帧率
重复帧率
stale帧率
最长连续丢失时间
遮挡后的恢复时间
恢复时是否发生位置/姿态跳变
```

当前 `tracker.py` 会在丢失时继续返回最后一帧，因此评测必须依靠设备时间戳是否更新和
显式 valid/stale 字段判断，不能仅凭 pose 非空判断有效。

---

## 11. 推荐的现场测试矩阵

外参标定和正式评价必须使用不同录制。每项建议至少重复 3 次。

| 编号 | 动作 | 主要目的 |
|---|---|---|
| S0 | 全部静止 60 s | 静态偏差与抖动 |
| S1 | 夹爪放桌上不动，只移动头显 | 头显运动引入的 PICO 世界漂移 |
| S2 | 头显尽量不动，只移动一个 Tracker | Tracker 动态精度 |
| S3 | 头显与左右 Tracker 同时移动 | 真实使用场景 |
| S4 | 慢速直线、圆、8字 | 轨迹尺度和方向一致性 |
| S5 | 快速平移、yaw/pitch/roll | 动态误差和延迟 |
| S6 | 左右 Tracker 交叉、靠近 | 身份保持和串扰 |
| S7 | 短时遮挡后恢复 | 丢失率和重捕获 |
| S8 | 工作空间中心与边缘 | 空间位置对精度的影响 |
| S9 | 长时 10～30 min | 时钟漂移和世界漂移 |

其中 S1 最关键：NOKOV 显示夹爪完全静止时，如果 PICO `world tracker` 随头显运动，
就能直接量化头显 tracking world 对 Tracker 世界轨迹的影响。

---

## 12. 完整现场操作顺序

### 12.1 采集前一天

1. 完成 NOKOV 当前相机组的现场标定；
2. 制作并固定头显、左 Tracker、右 Tracker Marker 支架；
3. 在 XINGYING 中建立三个刚体并保存场景；
4. 确认每个刚体至少三个 Marker 在全部工作空间持续可见；
5. 完成 PICO 原子快照和验证记录器开发；
6. 完成 NOKOV 多刚体采集开发；
7. 用模拟数据跑过同步、外参和评价单元测试；
8. 准备唯一 session 名称和实验记录表。

### 12.2 启动

1. 启动 XINGYING，加载本次相机标定和三个刚体；
2. 开启 SDK/Data Adapter；
3. 启动 PICO Unity VR Client；
4. 等待头显和两个 Tracker 跟踪稳定；
5. 记录 Unity 启动时间和 Tracker serial；
6. 此后不重启 Unity、不 recenter；
7. 运行 NOKOV 资产列表，核对三个名字；
8. 创建新的 session。

### 12.3 开始录制

推荐顺序：

1. XINGYING 开始保存原始 CAP；
2. 启动 NOKOV 多刚体 CSV；
3. 启动 PICO 原始验证记录器；
4. 全部静止 5 秒，供世界初始对齐；
5. 做非周期同步动作；
6. 做本次标定或测试动作；
7. 结束前再次静止 5 秒；
8. 停止 PICO 记录器；
9. 停止 NOKOV CSV；
10. 最后停止 XINGYING CAP。

### 12.4 采集后立即检查

1. PICO 两个 CSV 非空；
2. PICO timestamp 严格递增，duplicate 单独标记；
3. serial 始终对应正确左右侧；
4. NOKOV 三个刚体都有大量有效帧；
5. `queue_dropped_frames=0`；
6. PICO 与 NOKOV 录制时段有充分重叠；
7. CAP 已保存到 `nokov/raw_capture/`；
8. metadata 中没有 Unity 重启/recenter；
9. 运行时间同步并检查曲线峰唯一；
10. 当天完成备份，不能等到第二天再判断是否需要重录。

---

## 13. Session 目录约定

```text
sessions/session_pico_<purpose>_<yyyymmdd>_<seq>/
├── pico/
│   ├── pico_head_poses.csv
│   ├── pico_tracker_poses.csv
│   ├── capture_metadata.json
│   └── events.csv
├── nokov/
│   ├── nokov_frames.csv
│   ├── nokov_rigid_bodies.csv
│   ├── nokov_rigid_body_markers.csv
│   ├── capture_metadata.json
│   ├── events.csv
│   └── raw_capture/
├── synchronization/
│   ├── pico_nokov_sync.json
│   ├── pico_nokov_sync.png
│   └── nokov_poses_at_pico_timestamps.csv
├── calibration/
│   ├── pico_nokov_mount_extrinsics.json
│   └── pico_world_alignment.json
├── evaluation/
│   ├── per_frame_errors.csv
│   ├── relative_head_tracker_metrics.json
│   ├── world_tracker_metrics.json
│   ├── tcp_metrics.json
│   ├── trajectory_comparison.png
│   └── error_timeseries.png
└── config/
    └── pico_tracker_validation.yaml
```

每个 session 只对应一次连续 PICO/NOKOV 录制。Unity 重启后必须建立新 session。

---

## 14. 配置文件建议

`config/pico_tracker_validation.yaml` 建议至少记录：

```yaml
schema: pico_tracker_nokov_validation_v1

frames:
  pico_raw: P0
  pico_flu_world: P
  nokov_world: N

pico:
  headset_model: PICO 4 Ultra
  unity_origin_rule: app_launch_head_pose
  axis_remap: "[x,y,z] -> [-z,-x,y]"
  quaternion_input: xyzw
  position_unit: m
  left_tracker_serial: PC...
  right_tracker_serial: PC...

nokov:
  server: 10.1.1.198
  position_unit: mm
  quaternion_order: xyzw
  head_rigid_body: pico_hmd
  left_rigid_body: pico_tracker_left
  right_rigid_body: pico_tracker_right

evaluation:
  max_interpolation_gap_s: 0.05
  initial_alignment_duration_s: 5.0
  rpe_windows_s: [0.1, 1.0, 10.0]
```

不要把 serial、刚体名和单位硬编码散落在多个脚本中。

---

## 15. 初始工程验收门限

以下只作为第一轮工程建议，不是 PICO 厂商承诺，也不是最终产品规范：

### 数据质量

```text
NOKOV queue drop             = 0
PICO timestamp 非单调       = 0
时间同步相关系数             >= 0.90
安全插值覆盖率               >= 95%
标定/评价数据严格分离        是
```

### 跟踪结果参考门限

```text
位置误差 median              < 20 mm
位置误差 P95                 < 50 mm
旋转误差 median              < 2 deg
旋转误差 P95                 < 5 deg
有效跟踪率                   > 99%
```

应先根据机器人任务容许误差确定最终门限。例如夹爪精细操作可能要求比上述建议严格得多。

---

## 16. 推荐开发顺序与完成定义

### 里程碑 M1：原始数据可审计

- PICO 原子快照接口完成；
- 保存 head/tracker 原始 pose 和设备 timestamp；
- 标记 duplicate/stale/invalid；
- NOKOV 一次保存三个刚体；
- 两端 metadata 完整。

完成定义：静止录制 30 秒后，可以明确回答每一条 pose 来自哪个设备、哪个 serial、哪个
设备时间戳，且不会把最后有效帧误当成新帧。

### 里程碑 M2：时间同步可验证

- 自动估计 `a,b`；
- 输出同步曲线和唯一相关峰；
- NOKOV 插值到 PICO timestamp；
- 输出覆盖率和最大插值间隔。

完成定义：独立动作片段仍保持高相关，不依赖人工调 offset。

### 里程碑 M3：安装外参可复现

- 求得 `X_H/X_L/X_R`；
- 左右侧共享头显外参联合优化；
- 前后半段结果稳定；
- 独立保留段残差通过。

完成定义：重新运行同一输入得到一致 JSON；重新采一段标定数据时，外参差异在既定门限内。

### 里程碑 M4：三层评价完成

- Tracker 相对头显；
- 固定 PICO 世界端到端；
- TCP/EE；
- 位置、转、延迟、丢失、恢复指标和图表。

完成定义：S0～S9 测试都有机器可读 JSON、逐帧 CSV 和轨迹/误差图。

### 里程碑 M5：独立验收

- 使用未参与标定的新 session；
- Unity 重启后重新建立 `Y`；
- 不重新优化 `X_H/X_L/X_R`；
- 按预先确定的门限自动给出 pass/fail。

---

## 17. 最容易犯的错误

1. 把 Rerun 大坐标系当成随头显移动的局部 frame；
2. 只给 Tracker 贴 Marker，不记录头显 NOKOV 刚体；
3. 直接比较 NOKOV Marker 刚体原点和 PICO Tracker 原点；
4. 用第 N 帧对第 N 帧；
5. 用 `time.monotonic()` 替代 PICO Motion 设备时间戳；
6. 把 stale 的最后一帧当成持续有效跟踪；
7. 只保存 `tcp.*`，无法区分 Tracker 与 CAD 偏移误差；
8. 用完整测试轨迹做一次最佳 SE(3) 对齐后报告精度；
9. 每帧利用 NOKOV 头显动态修正 PICO 世界，却把结果称作绝对世界精度；
10. Unity 重启或 recenter 后继续写入同一 session；
11. 标定时只做平移或单轴旋转；
12. Marker 支架移动后继续复用旧外参。

---

## 18. 第一轮最小可行路线

如果希望尽快得到第一个可信结果，按以下顺序实施：

1. 在 PICO binding 中加入原子 Motion/head snapshot；
2. 写 `record_tracking_validation.py`，保存原始时间戳与三个 pose；
3. 把 NOKOV 采集器改为支持三个刚体；
4. 做一次 30 秒静止数据检查，不急着标定；
5. 开发相对角速度时间同步；
6. 采集一段 90 秒丰富运动，联合求 `X_H/X_L/X_R`；
7. 另采一段“夹爪不动、只动头显”的 S1 数据；
8. 先生成 Tracker 相对头显和固定世界两份误差；
9. 原始 Tracker 结果可信后，再加入 TCP/EE 独立真值；
10. 最后接入普通 LeRobot episode，验证训练数据中的 `tcp.*` 与原始验证链一致。

这条路线把最容易污染结果的时间戳、stale 帧和多刚体问题放在最前面处理，第一份报告
就能区分“Tracker 本身误差”和“头显 tracking world 误差”。

