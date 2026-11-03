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

本文先说明坐标链和标定原理，再给出已经实现的遥操作旁路、独立诊断工具、现场采集步骤、
评测指标和验收顺序。PICO 采集旁路位于 `xense-taccap-lerobot`，离线真值工具位于
`nokov_ego_hand_validation/tools/`。旁路默认关闭，不修改现有 observation/action schema，
也不改写原有 Hand(24)/WiLoR 真值结果。

当前软件状态：实际 `Pico4TrackerReader` 的双 Tracker/头显旁路采集、NOKOV 三刚体采集、
短时钟偏移同步、共享头显外参联合标定、相对头显/固定世界评测和沿用 CAD 的 TCP 评测均
已实现，并有无硬件单元测试和端到端合成测试。原生 head 原子快照、长时间时钟漂移 `a`
的估计、遮挡恢复/延迟专项统计，以及独立 TCP 探针标定仍属于增强项；在完成这些增强前，
不应把第一轮结果描述成产品级完整认证。

### 0.1 测试边界：是否在测试 `xense-taccap-lerobot`

要把“测试 xense 项目”拆成四层，否则容易把结论说大：

| 层级 | 实际经过的代码/数据 | 是否需要 `lerobot-record` | 当前状态 |
|---|---|---:|---|
| A. 原始跟踪层 | PICO Unity Client → XenseVR PC Service → `xrt_session.py`/原生 binding | 否 | 已实现 |
| B. Tracker 运行时层 | `lerobot-teleoperate` 使用的真实 `Pico4TrackerReader`、左右 serial 分配、约 90 Hz 轮询、stale/duplicate 统计 | 否 | 已接入可选 sidecar |
| C. 坐标与 TCP 层 | 同一轮询样本的 raw pose → `G·T·G^-1` → `T_Tracker_TCP`，同时保存 raw/world/TCP | 否 | 已实现 |
| D. 数据集层 | `lerobot-record` 的 episode 配对、编码和数据集字段 | 是 | 本次 Tracker 精度测试不包含 |

因此，本手册的正式测试入口是 **`lerobot-teleoperate` + validation sidecar**。它测试的是
`xense-taccap-lerobot` 实际使用的 Tracker 读取、左右身份、轨迹、平移、旋转、坐标转换和
TCP 变换；不启动 `lerobot-record`，因为本次目标不是验证数据集写盘/编码。sidecar 直接挂
在真实 Tracker 后台轮询线程上，约 90 Hz 保存设备帧；teleoperate 的 30 Hz 显示循环照常
读取同一个缓存。不开启 sidecar 参数时，普通遥操作行为与 schema 均保持不变。

### 0.2 第一次现场最短操作路径

如果需要逐条照抄命令，请直接使用
[PICO Tracker—NOKOV 真值测试现场操作清单](pico_tracker_nokov_operator_runbook_zh.md)。该清单
完整覆盖 serial 查询、30 秒冒烟、正式标定、独立评价、统一处理和结果检查。

先在 XINGYING 建好并确认三个名字：`pico_hmd`、`pico_tracker_left`、
`pico_tracker_right`。开启并配对左右 Tracker，在头显中启动 Unity VR Client，同时启用
Head 和 Motion/Tracker Independent Tracking；然后在电脑启动 XenseVR PC Service：

```bash
/opt/apps/roboticsservice/runService.sh
pgrep -af RoboticsServiceProcess
```

接着查询两个 PICO serial；这里只使用独立工具的 `--list-only` 做发现，不启动第二个持续
采集进程。左右身份必须通过“只移动一个物理 Tracker”确认；序列号奇偶只用于自动发现，
现场实测结果具有最高优先级：

```bash
cd /home/zdh/nokov_ego_hand_validation
./tools/list_nokov_assets_linux.sh 10.1.1.198
./tools/capture_pico_tracking.sh --session pico_discovery --list-only
```

采集标定段时打开两个终端。终端 A：

```bash
./tools/capture_nokov_linux.sh \
  --session session_pico_cal_001 --mode multi-rigid \
  --rigid-body pico_hmd \
  --rigid-body pico_tracker_left \
  --rigid-body pico_tracker_right --duration 0
```

终端 B（唯一的 PICO 持续采集进程）：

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

两端开始后静止 5 秒，再做非周期同步动作和 60～90 秒三轴丰富标定动作；结束时分别按
`Ctrl+C`。teleoperate 正常退出时会关闭旁路文件并生成 `capture_metadata.json`。然后用完全
相同的两条命令，把 session 名改为 `session_pico_eval_001`，另录一段从未参与标定的测试
动作。全程不需要 `lerobot-record`。最后运行：

```bash
./tools/run_pico_tracker_validation.sh \
  --calibration-session session_pico_cal_001 \
  --evaluation-session session_pico_eval_001 \
  --head-rigid pico_hmd \
  --left-serial LEFT_SERIAL --left-rigid pico_tracker_left \
  --right-serial RIGHT_SERIAL --right-rigid pico_tracker_right
```

最终先看 `sessions/session_pico_eval_001/evaluation/pico_tracker/summary.json`，再看两张误差/
轨迹图。下面各节解释这些命令为什么这样做，以及每个矩阵到底是什么。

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
xrt.get_motion_tracker_snapshot()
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
| 原始 Tracker pose | `get_pose_raw()` 可以读取 | sidecar 已写入 `x_m...qw` |
| FLU Tracker pose | `tracker.py` 同轮询内计算 | sidecar 已写入 `world_*` |
| TCP pose | 已进入 LeRobot observation/action | sidecar 已写入 `tcp_*`，不需要数据集 |
| 头显 pose | `get_headset_pose()` 已有；启用头部相机时写 `head_camera.*` | sidecar 与相机开关解耦，始终记录 |
| PICO Motion 时间戳 | binding 已提供 | sidecar 已在真实 Tracker 轮询中保存 |
| Tracker 有效/陈旧状态 | 普通遥操作超时后仍返回最后一帧 | sidecar 只写新 timestamp，并在 metadata 记录缺失/重复/stale |
| NOKOV 多刚体 | SDK 帧中有全部刚体 | 已支持可重复 `--rigid-body`，旧单头显参数仍兼容 |

结论：当前 `lerobot-teleoperate` 旁路数据已经能作为 Tracker 高精度真值测试输入；普通
LeRobot 数据集不是本次测试输入，也不需要启动 `lerobot-record`。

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

### 4.1 使用 teleoperate，但不使用普通 LeRobot episode

当前 `Pico4TrackerReader` 后台约 90 Hz 轮询并缓存最新位姿，LeRobot 录制循环只取得
缓存的最新值。当前 `_latest_ts` 是读取完成时的 `time.monotonic()`，而不是
`get_motion_timestamp_ns()` 返回的 PICO 设备时间。

这会产生三个问题：

1. 不能准确把 PICO 位姿和 NOKOV 位姿配到同一时刻；
2. 重复读取同一 Tracker 帧时无法识别 duplicate；
3. Tracker 丢失后继续返回最后一帧，数据表面上仍像有效位姿。

因此让实际 `Pico4TrackerReader` 在设备帧到达时调用默认关闭的旁路记录器，而不是从
30 Hz observation 或 dataset 反推原始数据。这样既经过被测项目的真实读取/变换代码，
又不改变训练数据 schema。

### 4.2 当前实现的快照一致性

当前 C++ binding 新增了 `get_motion_tracker_snapshot()`。它在同一把 `motionMutex` 下原子复制：

```text
motion_timestamp_ns
tracker_count
tracker serial numbers
tracker poses
tracker velocities
tracker accelerations
timestamp_source
```

因此同一行的 pose、serial、速度、加速度和时间戳一定来自同一份 Motion 状态，不会跨包
混合。sidecar 只在每个 Tracker 的 timestamp 改变时写新行，重复轮询只计入 metadata，
不伪造成新设备帧。raw、world Tracker 和 TCP 也都由该原子快照计算。

现场运行时发现 PICO 返回的 `Motion.timeStampNs` 恒为 `0`，虽然 pose 和 serial 正常更新。
因此 Motion 回调按以下优先级发布时间戳：

1. `Motion.timeStampNs > 0` 时使用它；
2. 否则使用承载该 Motion 数据的同一个 PICO 状态包的 `timeStampNs`。

第二项仍是设备状态包时间，不是电脑接收时间；`capture_metadata.json` 的
`motion_timestamp_source` 会记录该规则。若运行的是尚未重新编译的旧 binding，Python
代码才会退回旧的 timestamp 双读兼容路径。

头显 pose 和公共 timestamp 在当前 binding 中仍使用两把锁，所以当前实现采用 timestamp
双读和 `timestamp-triggered best-effort` 配对，并在 metadata 明确声明这一限制。若第一轮
结果表明头显配对误差成为主要误差源，再新增 `get_headset_snapshot()`，在同一个状态结构中
原子返回：

```text
head_timestamp_ns
head pose
head tracking status/confidence（上游数据存在时）
```

该后续增强不应改变已有 getter，只新增验证接口，避免影响遥操作路线。

### 4.3 `Pico4TrackerReader` 的正常合同保持不变

当前实现修改了以下文件：

```text
/home/zdh/xense-taccap-lerobot/
├── src/lerobot/teleoperators/pico4/tracker.py
├── src/lerobot/teleoperators/pico4/validation_sidecar.py
├── src/lerobot/robots/bi_taccap_gripper/config_bi_taccap_gripper.py
└── src/lerobot/robots/bi_taccap_gripper/bi_taccap_gripper.py
```

修改只新增两个默认参数 `validation_callback=None`、`validation_side=None` 和两个 robot CLI
配置项。不开启 `--robot.tracker_validation_output_dir` 时，已有 `get_action()` 的 9 维
`tcp.*` 合同、轮询频率和训练数据 schema 不变；开启时，同一轮询额外保存审计数据。

sidecar 共用 tracker 已持有的 `xrt_session`，不再启动第二个持续读取 PICO 的进程。头显
记录线程也从该进程的现有 SDK session 读取，所以不会与 teleoperate 争用 SDK 生命周期。
硬件无关测试已经验证开启 sidecar 前后 observation/action schema 完全相同。

### 4.4 PICO 主记录方式和独立诊断方式

正式主记录方式是：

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
  --robot.tracker_validation_output_dir=/home/zdh/nokov_ego_hand_validation/sessions/SESSION/pico \
  --fps=30 \
  --display_data=true
```

这条命令的验证旁路只采头显 pose、左右 Tracker，并保留轨迹显示；关闭夹爪、触觉和腕部
相机是为了让精度试验减少无关硬件。`--fps=30` 是 teleoperate 显示/调用频率，旁路仍按 Tracker 原生
轮询约 90 Hz 写新设备帧。按 `Ctrl+C` 后正常收尾。若输出目录已有非空结果，默认拒绝覆盖；
只有明确要丢弃失败试录时才使用 `--robot.tracker_validation_overwrite=true`。

以下独立工具仍保留，但只用于启动前 `--list-only`、SDK 故障定位或与 teleoperate 旁路做
交叉检查，不能与 teleoperate 同时持续采集：

```text
/home/zdh/nokov_ego_hand_validation/tools/capture_pico_tracking.py
/home/zdh/nokov_ego_hand_validation/tools/capture_pico_tracking.sh
```

建议输出两个长表，而不是把多个 Tracker 强行塞进一行：

#### `pico_head_poses.csv`

```text
head_timestamp_ns
host_receive_perf_ns
host_receive_unix_ns
valid_numeric
x_m,y_m,z_m
qx,qy,qz,qw
```

#### `pico_tracker_poses.csv`

```text
motion_timestamp_ns
host_receive_perf_ns
host_receive_unix_ns
tracker_serial
tracker_side
selected
valid_numeric
duplicate,age_s,stale
x_m,y_m,z_m
qx,qy,qz,qw
world_x_m,world_y_m,world_z_m
world_qx,world_qy,world_qz,world_qw
tcp_x_m,tcp_y_m,tcp_z_m
tcp_qx,tcp_qy,tcp_qz,tcp_qw
vx_m_s,vy_m_s,vz_m_s
wx_rad_s,wy_rad_s,wz_rad_s
```

无前缀的 `x_m...qw` 是 PICO 原始 `P0` 坐标和原始 `xyzw` 四元数，是同步/标定工具实际
读取的列。`world_*` 是同一帧经过 `G·T·G^-1` 后的 FLU Tracker 位姿，`tcp_*` 是继续右乘
当前 tracker-to-TCP 安装变换后的位姿。这三套数据并存，便于判断误差来自原始跟踪还是
坐标/TCP 变换。

记录器必须：

- 通过现有 `xrt_session` 管理 SDK 生命周期，不能自行直接调用 `xrt.init()/close()`；
- 根据 serial 固定左右 Tracker 身份，不能依赖返回数组的瞬时下标；
- 只在 `motion_timestamp_ns` 更新时写一组新 Tracker 行；
- 对头显和 Motion 使用各自设备时间戳；
- 同时记录 host monotonic/unix 接收时间，用于网络延迟诊断但不作为主时间轴；
- 收到全零 pose、非有限数或异常四元数时写 `valid_numeric=0`；设备消失时不重复写最后一帧，
  而是在 metadata 增加 missing 计数；
- 在 metadata JSON 中记录采集起止、序列号、坐标约定和 Unity 原点规则；Unity 实际重启/
  recenter 仍需操作者写入实验记录并立即换新 session。

独立诊断命令：

```bash
cd /home/zdh/nokov_ego_hand_validation

./tools/capture_pico_tracking.sh \
  --session SESSION \
  --tracker LEFT_SERIAL \
  --tracker RIGHT_SERIAL \
  --duration 0
```

`--duration 0` 表示按 `Ctrl+C` 停止。

---

## 5. 第二阶段开发：NOKOV 同时记录三个刚体

原采集器：

```text
tools/capture_nokov_hand24.py
```

现在已保持旧参数兼容，并新增可重复参数：

```bash
--rigid-body pico_hmd
--rigid-body pico_tracker_left
--rigid-body pico_tracker_right
```

已实现内容：

1. `--rigid-body` 使用 `action="append"`；
2. `--head-rigidbody` 保留为兼容别名；
3. 初始化时验证所有指定名字都存在；
4. 回调中保留所选 ID 集合，而不是单个 `selected_head_ids`；
5. `capture_metadata.json` 保存 `selected_rigid_bodies`；
6. 每个刚体分别保存 Marker ID 和定义；
7. `check_pico_tracker_session.py` 检查三个刚体和两个 PICO serial 是否都有有效数据。

同步采集必须由一个 SDK 客户端完成。不要开三个终端分别录三个刚体，因为独立进程会
引入额外接收差异，也可能受到 SDK Server 客户端限制。

实际命令：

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

默认直接使用左右 Tracker 在各自系统中的世界姿态。对相邻两帧计算旋转增量和角速度模长：

```text
omega_pico(t)  = angle(inverse(R_P_Ts(t)) · R_P_Ts(t+dt)) / dt
omega_nokov(t) = angle(inverse(R_N_Bs(t)) · R_N_Bs(t+dt)) / dt
```

旋转角速度模长不依赖世界坐标轴的固定旋转，也不依赖 Tracker 与反光刚体的固定安装朝向，
因此同步时不需要世界轴向 `Q`、安装外参或 TCP 变换。头显是否移动也不影响 Tracker 自身旋转
在两套系统中的时间对应关系。

旧的头显相对 Tracker 信号会同时叠加 PICO/NOKOV 两套头显和 Tracker 姿态噪声，保留为历史
兼容诊断，不再作为新 session 的默认同步信号。

标定录制开始时做一组不对称动作：

1. 静止 3 秒；
2. 左 Tracker 快速转一次，停顿；
3. 右 Tracker 快速转两次，停顿时间不同；
4. 同时做几个不等间隔的复合旋转；
5. 再静止 3 秒。

避免连续匀速画圆或完全周期性摆动，否则互相关可能出现多个相似峰。

### 6.4 同步程序输出

已经新增：

```text
tools/synchronize_pico_nokov_tracker_rotation.py
```

输入：

```text
pico/pico_tracker_poses.csv
nokov/nokov_rigid_bodies.csv
```

输出：

```text
synchronization/pico_nokov_sync.json
synchronization/left_aligned_signals.csv
synchronization/right_aligned_signals.csv
synchronization/offset_candidates.csv
synchronization/pico_nokov_sync.png
```

同步拟合规则：

- `a` 只由两端设备时间到同一电脑单调时钟的稳健拟合获得，运动数据不重新拟合 `a`；
- `b` 在主机先验附近 `+-100 ms` 内用 Tracker 旋转角速度相关性搜索；
- 屏蔽超过 `10 deg/step`、`15 rad/s` 或 `50 ms` 的步骤及其前后 `150 ms`；
- 重采样到 100 Hz，使用 200 ms 居中平滑且不跨无效区间；
- 每 8 秒分块，偶数块拟合、奇数块独立验证；左右侧和有效分块等权；
- 后续标定/评价把 NOKOV 位置线性插值、姿态用最短路径四元数 SLERP 插值到 PICO 时间。

初始质量建议：

```text
每侧训练/验证角速度相关系数 >= 0.90
左右独立偏移差 <= 10 ms
验证块偏移残差 P95 <= 10 ms
每侧有效训练块和验证块均 >= 2
安全插值覆盖率 >= 95%
NOKOV queue_dropped_frames = 0
```

相关性不足时应重录同步动作，不应手工拖动曲线直到“看起来对齐”。

实际命令如下；左右 Tracker 共同拟合一份时钟映射：

```bash
python3 tools/synchronize_pico_nokov_tracker_rotation.py \
  --session-dir sessions/session_pico_cal_001 \
  --nokov-rigid-body-csv sessions/session_pico_cal_001/nokov_cleaned/nokov_rigid_bodies_cleaned.csv \
  --pair left,LEFT_SERIAL,pico_tracker_left \
  --pair right,RIGHT_SERIAL,pico_tracker_right \
  --output-dir sessions/session_pico_cal_001/synchronization \
  --nokov-time-scale 0.001 \
  --smooth-ms 200 \
  --block-s 8
```

当前现场 NOKOV `device_timestamp_raw` 相邻 90 Hz 帧约增加 11，因此单位为毫秒，比例
`0.001 s/unit`。若以后 SDK 配置改变，必须根据实际时间戳步长重新确认，不能照抄。

同步器使用同一台采集电脑的单调时钟建立设备时钟的仿射先验，再在
`+-100 ms` 窗口内做 Tracker 运动相关精修。主机接收时间包含 PICO 网络/SDK 和 NOKOV SDK
各自不同的缓存、调度及传输延迟，因此它是强先验和审计依据，而不是可直接相减的
硬件测量时间。同步 JSON 会保存主机拟合、左右独立偏移、训练/验证相关性、异常屏蔽区间、
验证偏移残差和最终映射。完整说明见
[`pico_tracker_nokov_time_synchronization_zh.md`](pico_tracker_nokov_time_synchronization_zh.md)。

---

## 7. 第四阶段开发：联合安装外参标定

### 7.1 为什么必须联合标定

直接计算：

```text
inverse(T_N_BH) · T_N_BL
```

得到的是“左 Marker 刚体相对头显 Marker 刚体”，而 PICO 提供的是“PICO Tracker
frame 相对 PICO 头显 frame”。两个刚体的原点和轴都不相同，不能直接相减。

### 7.2 这里的“外参”具体是什么

头显上存在两个不同的 frame：

```text
H   PICO SDK定义的头显pose frame，例如内部定义的头显/眼中心参考
BH  XINGYING根据头显反光球建立的NOKOV刚体frame
```

Tracker 上同样存在两个不同的 frame：

```text
TL/ TR  PICO SDK定义的左/右Tracker pose frame
BL/ BR  XINGYING根据左/右反光球建立的NOKOV刚体frame
```

即使两个系统都完全没有测量误差，它们报告的位置和旋转仍然不同。例如 `BH` 原点可能
在头显上方的 Marker 支架中心，而 `H` 在头显内部；`BL` 的 X 轴由建立 NOKOV 刚体时
选择的 Marker 几何决定，而 `TL` 的轴由 PICO 固件定义。

需要标定的就是这些固定差异：

```text
X_H = T_BH_H   将PICO头显frame H表达的点变换到NOKOV头显刚体frame BH
X_L = T_BL_TL  将PICO左Tracker frame TL变换到NOKOV左刚体frame BL
X_R = T_BR_TR  将PICO右Tracker frame TR变换到NOKOV右刚体frame BR
```

每个 `X` 都包含：

```text
3维平移：两个frame原点相差多少米
3维旋转：两个frame轴向相差多少
```

它们不包含本次 PICO tracking world 在房间里的原点。PICO world 到 NOKOV world 的
`Y=T_N_P` 是另一项每次 Unity 启动都要重建的 session 变换。

“联合”有两层含义：

1. 一个 Tracker 的 `X_s` 和头显的 `X_H` 必须从同一组相对运动中同时求解；
2. 双 Tracker 时，左右两套方程共享唯一的 `X_H`，最终同时优化 `X_H/X_L/X_R`。

这不是把头显和左右 Tracker 创建成一个 NOKOV 刚体。NOKOV 中仍然是三个能够独立
运动的刚体。

### 7.3 单侧绝对方程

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

这个方程两边的结果都把左 Tracker 的点变换到了 `BH`：

```text
C_L · X_L  : TL → BL → BH
X_H · Q_L  : TL → H  → BH
```

因此矩阵乘法方向是自洽的。不能任意交换 `X_L` 和 `C_L` 的顺序。

### 7.4 从绝对方程化成 AX=XB

以单个 Tracker 为例，简写为：

```text
C_i · X_T = X_H · Q_i
C_j · X_T = X_H · Q_j
```

选择两个不同的同步时刻 `i,j`，消去未知的 `X_H`：

```text
A_ij = inverse(C_i) · C_j
B_ij = inverse(Q_i) · Q_j
```

得到标准手眼标定方程：

```text
A_ij · X_T = X_T · B_ij
```

这个步骤先求出 Tracker Marker 刚体到 PICO Tracker frame 的 `X_T`。然后对每个绝对
时刻恢复一份头显外参：

```text
X_H_i = C_i · X_T · inverse(Q_i)
```

理论上所有 `X_H_i` 相同。实际数据有噪声，因此平移取稳健中心、旋转取 Rotation mean，
得到 `X_H`，再进行联合非线性优化。

世界变换 `Y=T_N_P` 在构造 `C_i/Q_i` 时已经分别被相对变换消掉，所以安装外参标定
不要求预先知道 PICO world 和 NOKOV world 的关系。这正适合“采集过程中头显也移动”
的情况。

### 7.5 AX=XB 的旋转和平移求解

把：

```text
A = [R_A, t_A]
B = [R_B, t_B]
X = [R_X, t_X]
```

代入 `A·X=X·B`。

#### 旋转部分

```text
R_A · R_X = R_X · R_B
```

使用旋转向量参数化 `R_X`，最小化所有运动对的闭环旋转残差：

```text
r_R,ij = Log(R_A,ij · R_X · R_B,ij^-1 · R_X^-1)
```

`Log()` 将 SO(3) 旋转映射为 3维旋转向量。实现上可使用
`scipy.spatial.transform.Rotation` 和 `scipy.optimize.least_squares`，采用
`soft_l1` 或 Huber loss。

#### 平移部分

旋转 `R_X` 求出后：

```text
(R_A - I) · t_X = R_X · t_B - t_A
```

将全部运动对纵向堆叠，用最小二乘求 `t_X`。矩阵的奇异值必须写入报告；如果最小奇异
值很小，说明运动轴不丰富，平移外参不可稳定观测，需要重新采集，而不是继续调参数。

#### 运动对选择

不能只使用相邻帧，因为相邻 90 Hz 帧运动太小，噪声占比高。建议组合多个时间跨度：

```text
约0.1 s、0.3 s、0.7 s、1.5 s、3 s
```

并过滤相对旋转小于约 `3 deg` 的运动对。阈值最终应通过真实数据调整并写入输出 JSON。

### 7.6 双 Tracker 联合非线性优化

单独对左、右求解后得到初值：

```text
X_H_left_init,  X_L_init
X_H_right_init, X_R_init
```

先检查两份 `X_H`：如果差异很大，通常说明时间同步、左右身份、坐标轴或某个 Marker
支架有问题，不应直接平均掩盖问题。

初值通过后，用 18 个参数联合表示三个 SE(3) 变换：

```text
X_H:  rotation vector 3 + translation 3
X_L:  rotation vector 3 + translation 3
X_R:  rotation vector 3 + translation 3
```

每个有效时刻构造闭环误差：

```text
E_L,i = inverse(C_L,i · X_L) · (X_H · Q_L,i)
E_R,i = inverse(C_R,i · X_R) · (X_H · Q_R,i)
```

理想情况下 `E=I`。优化残差为：

```text
r_L,i = [translation(E_L,i) / sigma_p,
         Log(rotation(E_L,i)) / sigma_R]

r_R,i = [translation(E_R,i) / sigma_p,
         Log(rotation(E_R,i)) / sigma_R]
```

`sigma_p` 和 `sigma_R` 用于平衡米与弧度，例如第一轮可从 `0.01 m` 和 `1 deg` 开始，
但最终值要根据 NOKOV 重建噪声和应用要求确定。总目标：

```text
min Σ robust_loss(r_L,i) + Σ robust_loss(r_R,i)
```

共享 `X_H` 能利用左右两侧运动共同约束头显安装外参，同时输出独立的 `X_L/X_R`。

### 7.7 完整算法步骤

已经新增：

```text
tools/calibrate_pico_tracker_nokov.py
```

程序应严格按以下顺序执行：

1. 读取 PICO head、left/right Tracker 原始 pose 和设备时间戳；
2. 将 PICO 原始 pose 用同一个 `G·T·G^-1` 转为当前项目的 FLU frame；
3. 读取 NOKOV 三个刚体，位置从毫米转换成米，四元数归一化；
4. 应用已经验收的时间映射 `a,b`；
5. 把 NOKOV 三个刚体插值到 PICO Motion 的精确时间戳；
6. 将 PICO head pose 插值到同一组 Motion 时间戳；
7. 过滤 PICO invalid/duplicate/stale 和 NOKOV 不安全插值帧；
8. 构造左右 `C_s(t)` 和 `Q_s(t)`；
9. 选择多个跨度、充分旋转的 `i,j` 运动对；
10. 分别用 `AX=XB` 求 `X_L/X_R` 初值；
11. 分别恢复 `X_H_left_init/X_H_right_init` 并检查一致性；
12. 联合优化 `X_H/X_L/X_R`；
13. 用未参与优化的保留帧计算闭环误差；
14. 做前半段/后半段、左侧/右侧稳定性检查；
15. 输出矩阵、残差、奇异值、输入哈希、参数和状态。

训练/标定划分不能随机逐帧打散。相邻帧高度相关，随机划分会让训练和验证看到近乎相同
的动作。应该按连续时间段划分，最好直接使用独立录制的验证 session。

### 7.8 推荐求解和验收检查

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

除总体 residual 外，至少检查：

```text
X_H_left 与 X_H_right 的平移/旋转差异
运动对旋转轴是否覆盖三个方向
平移线性系统奇异值
标定前半段与后半段外参差异
独立验证段闭环位置/旋转误差
时间偏移小范围扰动时外参是否剧烈变化
```

若最佳时间偏移改变几毫秒就使外参平移明显改变，说明动态数据的时间同步还不稳定。

### 7.9 标定动作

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

### 7.10 标定输出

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
status: ok 或 needs_review
```

`ok` 只表示本次标定保留段闭环达到工程门限；只有另一个独立 session 的评价也通过后，
才能在实验记录中将这套安装外参认定为 `final`。程序不会静默改写标定 JSON 的状态。

左右联合标定命令：

```bash
python3 tools/calibrate_pico_tracker_nokov.py \
  --session-dir sessions/session_pico_cal_001 \
  --nokov-head-rigid-body pico_hmd \
  --pair left,LEFT_SERIAL,pico_tracker_left \
  --pair right,RIGHT_SERIAL,pico_tracker_right
```

输出键 `T_BH_H`、每侧的 `T_Bs_Ts` 都严格遵守 `T_A_B` 约定。程序按时间连续切分
70% 标定段和 30% 保留段，并额外报告左右单侧恢复的头显外参一致性、标定段前后半稳定性、
运动对数量、平移线性系统奇异值和输入文件 SHA-256。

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

已经新增：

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

这一层是对当前 `tracker.py` 世界轨迹公式的离线重建评价，包含 PICO/PC Service 数据链；
因为没有实际执行 `Pico4TrackerReader/get_observation()`，它不包含 LeRobot 运行时缓存、
30 Hz 取样和数据集写入误差。完整项目端到端评价属于前述 C 层。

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

独立评价 session 必须先生成它自己的同步 JSON，再加载标定 session 的固定外参。以下两条
命令中的 session 必须不同：

```bash
python3 tools/synchronize_pico_nokov_tracker_rotation.py \
  --session-dir sessions/session_pico_eval_001 \
  --pair left,LEFT_SERIAL,pico_tracker_left \
  --pair right,RIGHT_SERIAL,pico_tracker_right \
  --output-dir sessions/session_pico_eval_001/synchronization \
  --smooth-ms 200 --block-s 8

python3 tools/evaluate_pico_tracker_nokov.py \
  --session-dir sessions/session_pico_eval_001 \
  --calibration-json sessions/session_pico_cal_001/calibration/pico_nokov_mount_extrinsics.json

python3 -m json.tool \
  sessions/session_pico_eval_001/evaluation/pico_tracker/summary.json
```

这里 `synchronize_pico_nokov_tracker_rotation.py` 负责时间同步，`evaluate_pico_tracker_nokov.py` 才负责加载
固定外参并计算误差；二者不能互相替代。若默认同步质量门未通过，先检查同步图和左右
Tracker 独立估计的偏移一致性，不得直接跳过质量门。

如需方案 A 的 TCP 输出，再从 `ee_transform.py` 原样抄录 `T_Tracker_TCP`。参数顺序是
`NAME,TX,TY,TZ,QW,QX,QY,QZ`，其中 `NAME` 必须与标定时 `--pair` 的 `left/right`
一致。程序不会自行猜测或重复硬编码 CAD 值。

### 9.4 并行评价：仅统一世界轴向的初始帧增量轨迹

为保留原安装外参评价，同时支持不使用刚体—设备外参的相对轨迹指标，新增：

```text
tools/calibrate_pico_nokov_world_axes.py
tools/evaluate_pico_tracker_incremental_nokov.py
```

第一步使用同步后的 PICO 头显和 NOKOV `pico_hmd` 空间旋转增量，通过
`R_N Q = Q R_P` 求 `Q_N<-P`。头显刚体的固定安装旋转在空间增量中消掉；左右 Tracker
位姿值不参与 Q 求解。第二步对左右数据分别计算：

```text
delta_p_P(t) = p_P(t) - p_P(t0)
delta_p_N(t) = p_N(t) - p_N(t0)
delta_R_P(t) = R_P(t) R_P(t0)^T
delta_R_N(t) = R_N(t) R_N(t0)^T

delta_p_P_in_N = Q delta_p_P
delta_R_P_in_N = Q delta_R_P Q^T
```

然后比较位置增量向量和相对旋转。该定义不使用世界原点平移、`T_BH_H`、`T_Bs_Ts`
或 TCP 外参，输出目录为 `evaluation/pico_tracker_incremental/`，不会覆盖现有结果。

这一路线报告的是“两套系统各自首帧归零后的轨迹增量一致性”，不是绝对设备中心位置；
Q 的拟合残差、前后分段稳定性和独立 session 验证必须随结果一起保存。标定 Q 和正式评价
必须使用独立数据段；同一数据段运行只允许作为诊断并标记 `needs_review`。

这里的“独立”还必须满足世界坐标连续性：若两个 session 之间没有重启/recenter Unity，
可用前一 session 的 Q 评价后一 session；若 PICO 世界重新初始化，则轴向映射 Q 也可能改变，
不能沿用旧 Q。此时应在同一次新世界会话中先采集一段专用于 Q 的头显旋转，再采集一段
不参与 Q 拟合的 Tracker 评价动作。首帧归零只消除世界原点平移，不能消除世界轴朝向变化。

### 9.5 并行评价：局部运动模长

`evaluate_pico_tracker_motion_magnitude_nokov.py` 分别在 PICO Tracker 和 NOKOV 刚体的
初始局部坐标系中计算 `inverse(T(0)) T(t)`，比较平移模长与旋转角两个标量。该方法不需要
PICO—NOKOV 世界变换、Q、刚体—设备安装外参或 TCP 外参，并额外报告 `0.1/1/5 s`
窗口 RPE 模长。它会丢失方向信息，且混合旋转中的平移模长仍依赖各系统选择的测量原点。

`evaluate_pico_head_motion_magnitude_nokov.py` 对 PICO 头显与 `pico_hmd` NOKOV 刚体执行
同样的首帧归零和窗口增量评价，输出到 `evaluation/pico_head_motion_magnitude/`。该结果适合
验证头显旋转增量及运动幅度一致性；未标定头显设备中心到刚体中心时，平移指标仍包含旋转
杠杆臂误差，不能写成绝对位置 ATE。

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
5. 确认 `lerobot-teleoperate` validation sidecar 可用，并记录 head best-effort 快照限制；
6. 完成 NOKOV 多刚体采集开发；
7. 用模拟数据跑过同步、外参和评价单元测试；
8. 准备唯一 session 名称和实验记录表。

### 12.2 启动

1. 启动 XINGYING，加载本次相机标定和三个刚体；
2. 开启 SDK/Data Adapter；
3. 启动 PICO Unity VR Client；
4. 在 Unity 控制面板启用 Head 和 Motion/Tracker Independent Tracking；
5. 在电脑运行 `/opt/apps/roboticsservice/runService.sh`；
6. 用 `pgrep -af RoboticsServiceProcess` 确认 PC Service 正在运行；
7. 等待头显和两个 Tracker 跟踪稳定；
8. 记录 Unity 启动时间和 Tracker serial；
9. 此后不重启 Unity、不 recenter；
10. 运行 NOKOV 资产列表，核对三个名字；
11. 创建新的 session。

### 12.3 开始录制

推荐顺序：

1. XINGYING 开始保存原始 CAP；
2. 启动 NOKOV 多刚体 CSV；
3. 启动带 `--robot.tracker_validation_output_dir=.../SESSION/pico` 的
   `lerobot-teleoperate`；
4. 全部静止 5 秒，供世界初始对齐；
5. 做非周期同步动作；
6. 做本次标定或测试动作；
7. 结束前再次静止 5 秒；
8. 按 `Ctrl+C` 停止 teleoperate，让 sidecar 正常写完 metadata；
9. 停止 NOKOV CSV；
10. 最后停止 XINGYING CAP。

### 12.4 采集后立即检查

1. PICO 两个 CSV 非空；
2. 写入的 PICO timestamp 严格递增，重复轮询只出现在 metadata 计数中；
3. serial 始终对应正确左右侧；
4. NOKOV 三个刚体都有大量有效帧；
5. `queue_dropped_frames=0`；
6. PICO 与 NOKOV 录制时段有充分重叠；
7. CAP 已保存到 `nokov/raw_capture/`；
8. 实验记录确认本 session 中没有 Unity 重启/recenter；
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
│   ├── pico_nokov_aligned_signals.csv
│   ├── pico_nokov_offset_candidates.csv
│   ├── pico_nokov_sync.png
│   └── ...
├── calibration/
│   └── pico_nokov_mount_extrinsics.json
├── evaluation/
│   └── pico_tracker/
│       ├── summary.json
│       ├── pico_tracker_frame_metrics.csv
│       ├── pico_tracker_world_trajectories.png
│       └── pico_tracker_errors.png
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

- PICO Motion 稳定双读快照完成；head 使用带明确 metadata 的 best-effort 双读；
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

1. 用带 validation sidecar 的 `lerobot-teleoperate` 保存 PICO 原始时间戳、头显、左右
   Tracker raw/world/TCP pose；
2. 用 `capture_nokov_linux.sh --mode multi-rigid` 一次保存三个 NOKOV 刚体；
3. 用 `check_pico_tracker_session.py` 做一次 30 秒静止数据检查，不急着标定；
4. 用 `synchronize_pico_nokov_tracker_rotation.py` 验收非周期 Tracker 旋转的时间偏移、
   左右一致性和独立验证块；
5. 采集一段 60～90 秒丰富运动，用 `calibrate_pico_tracker_nokov.py` 联合求
   `X_H/X_L/X_R`；
6. 另采一段独立的 `session_pico_eval_*`，不要复用标定 session；
7. 用 `evaluate_pico_tracker_nokov.py` 生成 Tracker 相对头显和固定世界两份误差；
8. 原始 Tracker 结果可信后，再加入 TCP/EE 独立真值；
9. 本轮到此完成；只有将来要验证数据集编码/落盘时，才另开 `lerobot-record` 专项，不要把
   它混入 Tracker 精度结论。

这条路线把最容易污染结果的时间戳、stale 帧和多刚体问题放在最前面处理，第一份报告
就能区分“Tracker 本身误差”和“头显 tracking world 误差”。

第一次先查询 Tracker serial：

```bash
./tools/capture_pico_tracking.sh --session pico_discovery --list-only
```

完成一段标定 session 和另一段评价 session 后，可用统一入口执行两次时间同步、一次联合
标定和一次独立评测：

```bash
./tools/run_pico_tracker_validation.sh \
  --calibration-session session_pico_cal_001 \
  --evaluation-session session_pico_eval_001 \
  --head-rigid pico_hmd \
  --left-serial LEFT_SERIAL --left-rigid pico_tracker_left \
  --right-serial RIGHT_SERIAL --right-rigid pico_tracker_right
```

任一阶段返回 `needs_review/fail` 时统一入口会停止；应先检查对应 JSON 和同步图，而不是
跳过质量门继续生成一个看似完整的最终数字。

```bash
python3 tools/evaluate_pico_nokov_endpoint_displacement.py \
  --session-dir sessions/session_pico_nokov_20260924_001 \
  --pair left,PC2310MLL6151677G,pico_tracker_left \
  --pair right,PC2310MLL6151686G,pico_tracker_right \
  --head-rigid pico_hmd \
  --window-s 0.5
```