# 闭合夹爪 TCP 标定：采集与求解操作

程序入口为 `tools/calibrate_tcp_tip.py`。复用现有两端采集，新增原始 CSV 处理、安装外参求解、定点求解、方向求解和独立检查。支持只测位置或完整位姿。

## 1. 准备配置和实物基准

在项目根目录运行：

```bash
python3 tools/calibrate_tcp_tip.py --init-config /tmp/my_tcp_config.json
```

也可以复制 `tools/tcp_tip_config.example.json`。编辑配置：

- `tcp_definition`：填写闭合状态下同一个物理尖端参考点的定义。整个定点采集及其验证使用同一个固定定位窝。
- `axis_definition`：完整朝向需要填写治具与 TCP 正轴的对应关系，例如“导轨 A 对准 CAD +X，导轨 B 对准 CAD +Y”。只测位置可以留空。
- `pairs`：核对序列号和 Nokov 刚体名。先测一侧时，删除另一侧条目。
- `cad_same_tcp_definition`：只有确认实测点和 CAD EE 原点一致时才设为 `true`；否则程序仍标定，但跳过 CAD 差值。
- `cad_source_python`：默认是实际运行的 `_zdh` checkout 中的 `ee_transform.py`。程序通过 AST 读取常量，不导入设备库。也可在每侧填写 `cad_T_tracker_tcp` 的 4×4 矩阵，使用米和运行时 Tracker 坐标约定。
- `same_host_clock`：此流程要求两端采集和标记在同一台电脑上。该字段声明采集方式，程序无法仅凭 CSV 证明来自同一物理主机。

夹爪闭合、Tracker/Marker 刚性安装及刚体定义应贯穿标定和验证。Nokov 数据是 mm/xyzw；程序转为 m，PICO 原始位姿经 `G*T*G^-1` 转换，输出四元数为 wxyz。闭合后的开度变化和结构挠曲不属于固定外参模型。

## 2. 两个终端同时采集

每次使用新的 session 名，以下示例两端都为 `session_tcp_tip_001`。

终端 A：Nokov，在当前项目根目录启动：

```bash
./tools/capture_nokov_linux.sh \
  --session session_tcp_tip_001 \
  --mode multi-rigid \
  --server 10.1.1.198 \
  --rigid-body pico_tracker_left \
  --rigid-body pico_tracker_right \
  --duration 0 \
  --interactive-events
```

终端 B：PICO，使用当前已安装的实际运行版本：

```bash
cd /home/zdh/xense-taccap-lerobot_zdh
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
  --robot.left_tracker_serial=PC2310MLL6151677G \
  --robot.right_tracker_serial=PC2310MLL6151686G \
  --robot.tracker_validation_output_dir=/home/zdh/nokov_ego_hand_validation/sessions/session_tcp_tip_001/pico \
  --fps=30 \
  --display_data=true
```

关闭夹爪驱动后，闭合状态需机械保持。本流程的安装标定不以头显作为空间中介；PICO 旁路仍可照常保存头显数据。若另有项目用途，也可在 Nokov 命令中加头显刚体。

## 3. 在 Nokov 终端输入采样标签

每条标签输入后按回车。静止段先停稳再输入 start，保持约 2～3 秒，输入 end 后再移动。程序默认在两端各裁掉 0.25 秒。

| 内容 | 一段的起止标签示例 | 建议数量 |
| --- | --- | --- |
| 安装标定：尖端可以在任意位置，多轴换姿态并停稳 | `left_mount_pose001_start` / `left_mount_pose001_end` | 8～15 个，至少 6 个；覆盖非平行旋转轴 |
| 安装独立检查：换一组位置和姿态 | `left_mount_check001_start` / `left_mount_check001_end` | 至少 3 个 |
| 定点标定：同一尖端接触同一定位窝并停稳 | `left_pivot_pose001_start` / `left_pivot_pose001_end` | 推荐 20～30 个；默认至少 6 个 |
| 定点独立检查：仍接触原定位窝，换一组姿态 | `left_pivot_check001_start` / `left_pivot_check001_end` | 至少 3 个，建议 5 个以上 |
| TCP +X 方向标定：固定姿态，沿导向单向平移 | `left_axis_x_run001_start` / `left_axis_x_run001_end` | 1 段 |
| TCP +Y 方向标定 | `left_axis_y_run001_start` / `left_axis_y_run001_end` | 1 段 |
| +X、+Y 方向独立检查 | `left_axis_x_check001_start/end`，`left_axis_y_check001_start/end` | 每轴至少 1 段 |

表中 `start/end` 简写表示分别输入完整 `_start` 和 `_end` 标签。右侧把 `left` 改为 `right`；每个编号只使用一次。

方向段是在运动中记录；先输入 start，保持夹爪姿态不变沿正轴平移，完成后输入 end。裁边后净位移默认至少 50 mm，建议实际行程 100～150 mm。往返分段，两条方向应对应两个正交 TCP 正轴。也支持 +X/+Z 或 +Y/+Z；每个轴只用一条 run 拟合，重复采集用 check 标签。

只测位置时，省略全部 axis 标签。程序将明确输出 `position_only`，不生成实测四元数或完整 TCP 矩阵。`pose/run` 只参与拟合，`check` 只参与独立检查，不自动把检查片段分回训练。

不要在同一侧重叠标记不同任务。程序拒绝未闭合、重复、拼错或不匹配的 TCP 标签。可在普通事件注释中记录定位窝、开度和安装说明。

## 4. 停止并求解

Nokov 终端输入 `q` 回车；PICO 终端 Ctrl+C 正常结束。回到本项目：

```bash
python3 tools/calibrate_tcp_tip.py \
  --session-dir sessions/session_tcp_tip_001 \
  --config /tmp/my_tcp_config.json
```

默认输出 `sessions/session_tcp_tip_001/calibration/tcp_tip/`，已有目录不会覆盖。需要重新计算时指定新目录，例如 `--output-dir /tmp/tcp_tip_recheck_001`。

| 输出 | 内容 |
| --- | --- |
| `report.md` | 中文结果、4×4 矩阵、CAD 差值及需要检查的项目 |
| `result.json` | X、实测 Z、最终 F、四元数、拟合/检查指标和输入哈希 |
| `summary.csv` | 每侧 x/y/z、可用时的 qw/qx/qy/qz、CAD 差值 |
| `validation.csv` | 每段训练/检查残差，以及独立接触姿态上的新参数/CAD 位置和朝向误差 |
| `intervals.csv` | 每段接受/拒绝状态与原因 |
| `frame_quality.csv` | 原始帧的状态、时序、跳变和 Marker 几何筛选 |
| `marker_templates.json` | 冻结 Marker 模板及来源 |
| `candidate_overrides.json` | 对应运行时配置名的候选参数；位置模式只含平移 |
| `resolved_config.json` | 本次输入配置 |
| `failure.json` | 若流程无法求解，记录原因；此前已完成的审计文件保留 |

退出码：0 为流程完整；3 为结果可计算但缺检查、存在被拒绝的标签段或超过用户配置的检查门限；2 为无法求解。`complete` 表示规定的数据环节齐全，不表示达到了某个绝对精度。

默认 `validation_limits` 为空，只报告数值。需要过程门限时，可填写 `pivot_check_max_mm`、`axis_check_max_deg`、`mount_check_max_mm`、`mount_check_max_deg`，超过任一独立检查值会标为 needs_review。它们是本次工作门限，需按实际需求设置。

程序不修改 CAD 或运行配置。完整测量保存 `Z=T(刚体←TCP)` 和 `F=T(Tracker←TCP)`；Nokov 参考使用 Z，PICO 侧分别使用 F 和 CAD 参数。

## 5. 质量规则与旧外参

每个标签段在裁边后必须满足样本数、时长、采集覆盖及原生帧间隔要求。遇到坏帧时拒绝整段并记录原因，不从中挑选小片段，也不补帧。PICO 要求已知原始状态 1，避开非 1 状态附近 1 秒；Nokov 检查完整 Marker 数量、SDK 与点云、点间距及刚体重解的一致性。Marker 模板默认仅用标记为训练的 mount/pivot 段建立；可在每侧提供 `marker_template_body_mm` 冻结模板。

这些检查证明的是记录内部一致性，不等于逐点物理可见性或全局绝对准确性。静止平台使用同一主机的接收时间配对，裁边与停稳检查降低延迟影响；若残余延迟使两端对应不同平台，需检查时间关系和采集停留时长。动态轨迹验证仍需设备时钟同步。

若复用旧安装 X，在配置中设置 `mount_json`，并确认安装、刚体定义和 FLU Tracker 轴约定一致后设 `mount_installation_confirmed=true`。支持旧 `pairs.left/right.T_Bs_Ts.matrix` 和本程序结果。X 保持原值；当前 session 的世界变换只由本次 `mount_pose` 段重新估计，不复用旧世界变换。仍需当前 `mount_check`；没有本次安装/世界检查时输出 needs_review。

## 6. 独立动态评价

现有 `evaluate_pico_tracker_nokov.py` 新增 `--tcp-reference-json`，读取本程序的完整实测 Z 作为参考。原有安装标定、同步和异 session 检查继续生效：

```bash
python3 tools/evaluate_pico_tracker_nokov.py \
  --session-dir sessions/INDEPENDENT_EVAL_SESSION \
  --calibration-json sessions/MOUNT_SESSION/calibration/pico_nokov_mount_extrinsics.json \
  --tcp-reference-json sessions/session_tcp_tip_001/calibration/tcp_tip/result.json \
  --output-dir /tmp/tcp_dynamic_new
```

默认预测侧使用实测 F。可另一次指定 `--tcp-transform 'left,TX,TY,TZ,QW,QX,QY,QZ'` 等参数评价旧 CAD，参考侧仍保持独立 Z。位置模式没有独立朝向，不能作为此 6DoF 入口的完整参考。

这个动态入口仍使用原有含头显安装标定格式；新 TCP 工具输出的无头显 X/Y 结果不是该 `--calibration-json` 的替代格式。

## 7. 无硬件检查

```bash
python3 tools/make_tcp_calibration_example.py --output-dir /tmp/tcp_synthetic_example
python3 tools/calibrate_tcp_tip.py \
  --session-dir /tmp/tcp_synthetic_example \
  --config /tmp/tcp_synthetic_example/tcp_config.json
python3 -m unittest discover -s tools -p 'test_tcp_*.py'
```

示例是明确标记的合成原始 CSV。其参数不能用于实际硬件。位置示例可给生成器加 `--position-only`。
