# 闭合夹爪 TCP 实测标定：项目可行性核对

核对日期：2026-10-29。范围为当前工作区、相邻两份 LeRobot 项目、现有采集 CSV 和 2026-10-25 审计结果。本次未启动硬件、未采新数据、未替换运行参数。

后续实现更新：原始 CSV 串联入口、无头显安装求解、独立检查与配置导出已补至 `tools/calibrate_tcp_tip.py`，核心已收进当前仓库。以下保留实现前的可行性审计结论，当前操作以 [TCP 标定操作说明](tcp_tip_calibration_runbook_zh.md) 为准；真实采集与精度验证仍待进行。

## 结论

现有项目具备实现基础。两端采集、坐标转换、刚体与 Tracker 的安装标定、TCP 数值求解及配置覆盖入口均已存在。当前适合进入一次有标记的小规模试采；尚未形成从原始采集到独立验证的完整工具。

- 尖端位置：只要闭合状态固定、同一个物理参考点能重复定位、旋转覆盖充分，就可以用现有 Nokov 刚体位姿做 pivot。
- 完整朝向：需要实际对应 TCP 轴定义的方向治具。数值代码不能替代这个机械基准。
- 与 CAD 比较：可以计算差值，但必须先确认测量点和 CAD 的 EE 原点是同一个定义，并评估安装外参的不确定性。
- 毫米级可信度：现有记录不足以承诺。旧安装模型的重复性、时钟状态和真实定位重复性都需要检验。

## 1. 文件实际分布与运行版本

| 内容 | 核对到的位置与状态 |
| --- | --- |
| 当前离线工具与数据 | `/home/zdh/nokov_ego_hand_validation` |
| 当前 `xense-taccap` 环境导入的 `lerobot` | `/home/zdh/xense-taccap-lerobot_zdh/src/lerobot/__init__.py` |
| 含置信度、raw/world/TCP 记录的采集旁路 | `_zdh/src/lerobot/teleoperators/pico4/validation_sidecar.py` |
| 前述 TCP 求解核心及操作文档 | `/home/zdh/xense-taccap-lerobot/artifacts/tcp_pivot_calibration/` |

两份 LeRobot checkout 的功能不同；无后缀版本的同路径下未找到 `validation_sidecar.py`。以后修改采集或运行配置时，应对准实际导入的 `_zdh` 版本。TCP 核心可以作为离线模块使用，不要求切换当前运行项目。

## 2. 哪些能力可以直接复用

### PICO 采集

实际运行版本的 validation sidecar 已保存：

- Tracker serial 和左右身份；
- 原始位姿 `x_m...qw`、转换后的 `world_*`、当前外参计算的 `tcp_*`；
- 设备时间戳和主机接收时间；
- 原始置信度及其时间戳、重复、过期和数值有效标志。

2026-10-23 原始 CSV 已有这些字段。建议本次继续使用 `lerobot-teleoperate + validation sidecar`。当前仓库的独立 `capture_pico_tracking.py` 也能记录原始位姿，但字段没有同等的置信度和 world/TCP 诊断信息。

### Nokov 采集与接触标记

[`capture_nokov_hand24.py`](../tools/capture_nokov_hand24.py) 已支持多个刚体、逐刚体 Marker 坐标、设备/主机时间和 `--interactive-events`。输入文本按回车后，原样写入 `events.csv` 的 `note`。

因此可以复用 `left_pivot_pose001_start/end` 等标签。采集器不会理解标签含义，也不会判断尖端是否真的接触。现有 shell 外壳没有转发这个交互参数，操作文档直接通过 `run_nokov_python.sh` 启动 Python 采集器的路线可用。

### 安装关系和参数接入

[`calibrate_pico_tracker_nokov.py`](../tools/calibrate_pico_tracker_nokov.py) 已能求 `X = T(B←Tracker)`；现有审计中另有直接求 `N_i X = Y P_i`、不以头显作为空间中介的实现：[`headfree_mount_audit.py`](../output/pico_stable_comparison_audit_20261025/tools/headfree_mount_audit.py)。后者是针对历史数据的诊断脚本，源目录和分组写在代码中，还需要整理才能作为新 session 的通用入口。

实际运行配置已有 `left/right_tracker_to_ee_pos` 和 `left/right_tracker_to_ee_quat` 覆盖项，数值分别为米和 `wxyz`。测量通过验证后，可以通过配置试用新值。

## 3. 位置求解与完整变换的可行性

对每个确认接触且停稳的姿态，Nokov 给出 `T(N←B) = [R_i, t_i]`。求解：

```text
R_i u_B + t_i = c_N
```

`u_B` 是尖端在反光刚体中的固定位置，`c_N` 是未知的定位点世界位置。该约束不需要尖端 Marker，也不需要事先测量定位点的世界坐标。方法与 [scikit-surgery 的 pivot 文档](https://scikit-surgerycalibration.readthedocs.io/en/latest/sksurgerycalibration.algorithms.pivot.html)一致，项目实现另加三维残差稳健权重和条件数检查。

已有 `tcp_pivot_core.py` 包含稳定姿态聚合、pivot 最小二乘、退化检查、方向拟合、矩阵组合、四元数输出和 CAD 差值计算。但 `calibrate()` 接收的是已经准备好的矩阵列表：它不会读取原始 CSV、自动解析事件或自动调用稳定段聚合；也不会自动计算新的安装外参。

位置/方向几何测量主要使用 Nokov；PICO 用于关联 Tracker 内部坐标、安装标定及运行验证。定点方程本身不要求两端逐帧同步。运动安装标定和动态验证仍需可靠的时间配对；接触事件使用主机时间，不能直接与设备时间数值比较。

如果另测得 `R(B←TCP)`，可组成：

```text
Z = T(B←TCP) = [R(B←TCP), u_B]
F = T(Tracker←TCP) = inverse(X) @ Z
```

`F` 就是程序称作 Tracker→TCP 的配置矩阵，它把 TCP 坐标表达转换到 Tracker 坐标表达。应同时保存 X、Z、F 及其来源。

## 4. 完整朝向的机械条件

现有核心具体实现的是沿 TCP **+X、+Y** 的两段有向直线运动，不是任意两条非平行轨迹：

- 每段夹爪姿态保持不变；两段之间允许改变姿态。
- 默认端到端位移至少 50 mm，最大偏离拟合直线 1 mm，姿态相对平均值变化不超过 0.5°。
- 两条实测局部方向必须接近正交，默认容差为 5°。
- 代码按起点到终点决定正向；有效段应是一趟单向运动，往返应分段。

这些默认值是数据质量检查条件，不是标定精度保证。程序无法识别导轨是否真的对准 CAD 的 +X/+Y，也不能识别整体反装或夹具系统偏角。若实际便于建立的是其他轴，应明确轴名并扩展输入映射。

TCP 原点也需核对：当前 CAD 代码描述的是两指中点。只有这个点确实对应所选闭合尖端定位点，位置差才可解释为同一个 TCP 的外参差。若中点在空隙中或尖端是一块面，需先用治具建立相同的中心基准。

## 5. 现有数据揭示的限制

### 旧安装模型不宜直接作为毫米级测量依据

本次重算 `headfree_mount_audit/mount_003.json` 与 `mount_005.json` 中的安装矩阵差异：

| 侧别 | 安装平移向量差的模长 | 安装旋转差 |
| --- | --- | --- |
| 左 | 3.37 mm | 0.64° |
| 右 | 8.56 mm | 1.04° |

这两个历史估计之间的差异不是外参真实误差，也不能据此认定硬件移动。它说明最终结果对安装模型存在值得检验的敏感性。相同安装下的新采集应检查重复标定和独立姿态的表现。

现有 CAD 的 Tracker 到 TCP 距离约 194～195 mm。仅作误差传播估计，垂直于这段偏移的 1° 旋转误差可引起约 3.4 mm 尖端位置误差。因此位置比较中也不能忽略安装旋转误差。

### 旧轨迹不能替代接触标定

本次扫描当前 `sessions/*/nokov/events.csv` 共 114 份，未找到 TCP 定点/方向标签。[2026-10-25 审计](../output/pico_stable_comparison_audit_20261025/index.md)还指出：六组数据在其严格质量与静止门限下没有合格的 1 秒静止窗。现有记录没有证明满足本次定点约束，不能直接当作尖端标定数据。

该审计的严格同步状态仍为 `needs_review`；状态 1 中也发现过恢复邻域跳变。基础 CSV loader 主要筛数值有效，不能代替审计中的时序、状态保护和 Marker 几何检查。标定流程需要显式接入这些质量判断。

### 现有 TCP 评价需要接入独立 Z

[`evaluate_pico_tracker_nokov.py`](../tools/evaluate_pico_tracker_nokov.py:305) 给预测 Tracker 和 Nokov 推导 Tracker 同时右乘同一个 TCP 矩阵。这适合检查共享参数下的轨迹链，不能独立验证该 TCP 参数。

新验证应保留实测 `Z`，使 Nokov 参考使用 `T(N←B) @ Z`；PICO 分别使用旧 CAD F 和新测量 F，在相同独立数据上比较。定点结果还应使用没有参与拟合的接触姿态，方向结果应使用独立导向段。拟合残差、重复标定差异和动态运行误差应分别报告。

## 6. 建议实施顺序

1. 先核对一侧：闭合状态、TCP 物理参考点、CAD 原点与三轴定义、Tracker/Marker 刚性安装。确定定位治具能在多朝向下触达同一点。
2. 复用当前两端采集，在新 session 中记录安装标定所需的丰富多轴动作，并标记各类片段。安装估计采用独立验证，避免直接指定历史模型为真值。
3. 对这一侧采 20～30 个接触且停稳姿态；另留一组接触姿态验证。独立重复一轮，检查位置结果是否稳定。
4. 治具具备后，采 +X/+Y 方向和独立验证段，完成旋转求解；再对另一侧重复。
5. 补齐原始 CSV→事件解析→质量筛选→稳定姿态聚合→数值求解→独立验证→配置导出的离线入口。

当前最值得先做的是一侧位置试采与重复性检查。通过后再投入方向治具；完整矩阵最终仍需方向采集和验证。

## 本次数值检查

- 复跑 TCP 核心的 10 项合成单元测试，全部通过，包括多轴位置恢复、单轴退化拒绝、异常接触稳健性、方向恢复和矩阵组合。
- 复跑现有空间手眼核心测试，通过。
- 单独执行 `tools/test_pico_tracker_validation_core.py`，原始快照、坐标重排、插值和手眼合成断言通过。

这些检查支持数值实现可复用，不代表实际夹爪已完成标定，也不证明已达到某个毫米或角度精度。
