# PICO Tracker—NOKOV 时间同步说明

本文记录 PICO Tracker 与 NOKOV 刚体轨迹的时间同步方法，重点说明
`synchronize_pico_nokov_tracker_rotation.py` 使用的“主机时钟先验＋Tracker 旋转运动相关微调”
方案，以及它在 `session_pico_cal_20260909_005` 上的实际结果。

自 2026-09-09 起，该方案是 PICO Tracker 真值测试的默认时间同步路线。统一入口把结果写入
session 的 `synchronization/` 目录；旧的头显相对 Tracker 同步器仅保留用于历史复现和诊断。

这份文档需要区分两个结论：

1. **是否应用了时间映射**：评价和视频程序确实按照同步 JSON 对齐时间并插值 NOKOV 位姿。
2. **同步质量是否通过验收**：`_005` 的同步状态是 `needs_review`，所以不能宣称已经达到
   10 ms 以内或其他绝对同步精度。

## 1. 输入时间戳

PICO 和 NOKOV CSV 都同时记录设备时间与同一台电脑的接收时间：

| 系统 | 设备时间 | 电脑接收时间 |
|---|---|---|
| PICO | `motion_timestamp_ns` | `host_receive_perf_ns` |
| NOKOV | `device_timestamp_raw` | `receive_perf_ns` |

电脑接收时间来自同一个 `time.perf_counter_ns()` 单调时钟。当前 NOKOV
`device_timestamp_raw` 按毫秒解释，即乘以 `0.001` 转为秒。

接收时间不等于传感器曝光或测量时间。PICO 网络/SDK 与 NOKOV SDK 可能具有不同且有抖动的
传输延迟，因此不能只把两行相同或最接近的电脑接收时间直接配对。电脑时间在本方案中用于
获得时钟速率和粗偏移，运动信号用于小范围微调固定偏移。

## 2. 时间映射定义

同步结果采用仿射时间映射：

\[
t_N=a\,t_P+b
\]

其中：

- \(t_P\) 是从同步 JSON 所记录 PICO 原点开始计算的相对时间；
- \(t_N\) 是从同步 JSON 所记录 NOKOV 原点开始计算的目标相对时间；
- \(a\) 表示两套设备时钟的相对速率；
- \(b\) 表示两套相对时间原点和固定传输延迟共同形成的偏移。

因此，`b` 的绝对值不能直接解释为通信延迟。例如 `b=-2 s` 通常主要说明两套录制选择的
首帧原点相差约 2 秒。

## 3. 第一步：用主机单调时钟得到先验

程序分别稳健拟合设备相对时间到电脑单调时间：

\[
t_H=s_Pt_P+c_P
\]

\[
t_H=s_Nt_N+c_N
\]

令两式中的电脑时间相同，可以得到：

\[
a_{host}=\frac{s_P}{s_N},\qquad
b_{host}=\frac{c_P-c_N}{s_N}
\]

线性拟合最多迭代 6 次。每轮根据残差的中位数和 MAD 删除超过
`5 × 1.4826 × MAD` 的异常接收时间，降低调度或网络偶发抖动的影响。左右 Tracker 分别拟合，
转换到共同首帧原点后取中位数，形成全局 `a_host` 和 `b_host`。

后续运动微调只调整 `b`，不会利用运动数据重新拟合 `a`，避免把轨迹差异错误吸收到时钟漂移中。

## 4. 第二步：构造 Tracker 旋转同步信号

PICO 和 NOKOV 分别使用 Tracker/刚体自身的世界姿态。对相邻两帧旋转 \(R_k,R_{k+1}\)：

\[
\Delta R_k=R_k^{-1}R_{k+1}
\]

旋转角速度模长定义为：

\[
\omega_k=\frac{\operatorname{angle}(\Delta R_k)}{t_{k+1}-t_k}
\]

固定世界坐标系换轴或固定安装旋转不会改变旋转角度模长，所以该同步阶段不需要：

- PICO 世界到 NOKOV 世界的轴向映射 `Q`；
- NOKOV 刚体到 PICO Tracker 的安装外参；
- Tracker 到 TCP 的变换。

同步信号只描述“什么时候发生了多大的旋转”，不用于评价三维旋转方向是否正确。

## 5. 异常屏蔽、重采样和平滑

下列相邻帧步骤会被标为异常：

- `dt <= 0`；
- `dt > 50 ms`；
- 单帧旋转增量超过 `10°`；
- 旋转角速度超过 `15 rad/s`。

异常步骤前后各屏蔽 `150 ms`。之后将两套角速度信号重采样到 `100 Hz`，再进行约
`200 ms` 居中均值平滑。在 100 Hz 下实现为 21 点奇数窗口。平滑窗口要求所有样本有效，
不会跨越无效区间填补数据。

## 6. 时间偏移搜索

固定 \(a=a_{host}\)，在主机先验偏移附近搜索：

```text
b = b_host ± 100 ms
搜索步长 = 1 ms
```

对每个候选偏移 \(b_i\)，把 NOKOV 角速度插值到 \(a t_P+b_i\)，并计算：

\[
\rho(b_i)=\operatorname{corr}
\left(\omega_P(t_P),\omega_N(a t_P+b_i)\right)
\]

相关系数最大的候选为离散峰值。若峰值不在搜索边界，程序使用相邻三个候选点做抛物线插值，
得到更细的峰值数值。这个插值数值不能解释成亚毫秒绝对同步精度；实际可信度由独立验证段决定。

所有候选偏移使用相同的公共有效样本，防止某个候选仅因有效样本不同而获得虚高相关性。

## 7. 分块拟合与独立验证

记录从 PICO 相对时间 0 开始按 8 秒分块：

```text
偶数块：训练，只用于求最终 b
奇数块：验证，不参与求最终 b
```

每个分块两端各留出 `0.5 s` 隔离带。满足以下条件的分块才是有效信息块：

- 公共有效支持不少于 150 个 100 Hz 样本，约等于 1.5 秒；
- PICO 和 NOKOV 任一角速度信号的标准差都不低于 `0.15 rad/s`。

拟合时每一侧等权，每侧内部的有效训练块等权。程序还分别计算左右独立最佳偏移，用于检查
同一个全局时钟映射是否能够同时解释两侧数据。

当前内部诊断门槛为：

- 每侧至少两个有效训练块和两个有效验证块；
- 每侧训练、验证平均相关系数均不低于 `0.90`；
- 左右独立偏移差不超过 `10 ms`；
- 验证块局部最佳偏移相对导出偏移的绝对残差 P95 不超过 `10 ms`；
- 最佳偏移不落在搜索边界。

任一条件不满足，仍会写出同步 JSON 和诊断图，但状态为 `needs_review`，脚本退出码为 1。

## 8. `_005` 实际同步结果

对应文件：

- [`pico_nokov_sync.json`](../sessions/session_pico_cal_20260909_005/synchronization_tracker_rotation/pico_nokov_sync.json)
- [`pico_nokov_sync.png`](../sessions/session_pico_cal_20260909_005/synchronization_tracker_rotation/pico_nokov_sync.png)

最终映射为：

```text
nokov_relative_s = 0.9998756147991363 × pico_relative_s - 2.061341582162791
```

主要数值：

| 项目 | `_005` 结果 |
|---|---:|
| 主机先验 `b_host` | -2.071551231 s |
| 运动微调后的 `b` | -2.061341582 s |
| 相对主机先验的修正量 | +10.210 ms |
| 左侧独立训练偏移 | -2.062083 s |
| 右侧独立训练偏移 | -2.060412 s |
| 左右偏移差 | 1.671 ms |
| 训练块平均相关系数 | 0.5310 |
| 验证块平均相关系数 | 0.6900 |
| 验证块偏移残差 P95 | 22.235 ms |
| 最终状态 | `needs_review` |

左右独立偏移比较接近，但训练/验证相关性低于 0.90，验证块偏移残差 P95 也超过 10 ms。
所以该结果说明算法找到了一个可用的候选时间映射，却没有证明它达到正式同步验收标准。

## 9. 评价和视频如何应用同步

评价及三维视频调用 `build_aligned_pair()`，按照以下步骤处理每个 PICO Tracker 样本：

```text
PICO设备时间戳
  -> 计算PICO相对时间 tP
  -> 计算NOKOV目标时间 tN = a*tP+b
  -> 在tN前后寻找NOKOV原始样本
  -> 位置线性插值
  -> 四元数SLERP插值
  -> 与当前PICO样本组成同一对齐样本
```

如果 NOKOV 前后插值样本间隔超过 `50 ms`，该样本会被拒绝。PICO 头显需要时也会插值到
PICO Tracker 自身的时间戳，而不是按 CSV 行号硬配对。

`initial_local_3d_trajectories.mp4` 中每个视频时刻已经应用上述时间映射。但是四个面板分别使用
PICO 左、NOKOV 左、PICO 右、NOKOV 右各自的初始局部坐标系；它们不是统一 XYZ 空间中的
叠加轨迹。

## 10. 复现命令

新 session 的默认命令为：

```bash
python tools/synchronize_pico_nokov_tracker_rotation.py \
  --session-dir sessions/SESSION_NAME \
  --nokov-rigid-body-csv sessions/SESSION_NAME/nokov_cleaned/nokov_rigid_bodies_cleaned.csv \
  --pair left,PC2310MLL6151677G,pico_tracker_left \
  --pair right,PC2310MLL6151686G,pico_tracker_right \
  --output-dir sessions/SESSION_NAME/synchronization \
  --nokov-time-scale 0.001 \
  --smooth-ms 200 \
  --block-s 8
```

下面的命令用于复现 `_005` 已有的历史独立输出目录：

```bash
cd /home/zdh/nokov_ego_hand_validation
conda activate nokov-ego-validation

python tools/synchronize_pico_nokov_tracker_rotation.py \
  --session-dir sessions/session_pico_cal_20260909_005 \
  --pair left,PC2310MLL6151677G,pico_tracker_left \
  --pair right,PC2310MLL6151686G,pico_tracker_right \
  --output-dir sessions/session_pico_cal_20260909_005/synchronization_tracker_rotation \
  --smooth-ms 200 \
  --block-s 8
```

查看同步报告：

```bash
python3 -m json.tool \
  sessions/session_pico_cal_20260909_005/synchronization_tracker_rotation/pico_nokov_sync.json
```

查看同步诊断图：

```bash
xdg-open \
  sessions/session_pico_cal_20260909_005/synchronization_tracker_rotation/pico_nokov_sync.png
```

脚本退出码含义：

- `0`：生成结果，且所有内部质量检查通过；
- `1`：生成结果，但至少一个质量检查未通过；
- `2`：输入或计算错误，无法完成同步。

## 11. 候选的启停边界独立验证

可以在完成 Tracker 旋转同步后，再检查两套轨迹的“持续静止 → 持续旋转”和
“持续旋转 → 持续静止”边界是否对齐：

```bash
python tools/validate_pico_nokov_motion_events.py \
  --sync-json sessions/SESSION_NAME/synchronization/pico_nokov_sync.json
```

该诊断遵守训练/验证隔离：运动和静止阈值只从偶数训练块估计，事件时间残差只在奇数留出块
统计。默认要求运动持续不少于 `0.25 s`、静止持续不少于 `0.50 s`，并只匹配相差不超过
`300 ms` 的同类边界。事件残差定义为：

\[
e_t=t_{N,\mathrm{boundary\ on\ PICO\ axis}}-t_{P,\mathrm{boundary}}
\]

输出包括匹配事件数、事件残差的中位数/P95/最大值、运动状态一致率、运动区间 IoU、未匹配
事件和诊断图。它验证的是端到端运动状态边界，数值同时包含剩余时钟错位、两设备滤波延迟、
采样量化和自动阈值检测误差，不是纯硬件时钟误差。

### `_006` 实测结论

在 `session_pico_cal_20260908_006` 上，奇数留出数据只有 `24.5–31.5 s` 一个有效区间；该区间
是连续自由旋转，没有成对的明确静止/启动动作。左右两侧匹配事件数均为 `0`，因此结果为
`insufficient_events`，不能根据状态一致率或 IoU 判断同步优劣。诊断文件位于：

```text
sessions/session_pico_cal_20260908_006/synchronization_tracker_rotation/
  motion_event_validation/motion_event_alignment.json
  motion_event_validation/motion_event_alignment.png
  motion_event_validation/motion_event_alignment_report_zh.md
```

现有另外两条新版同步记录 `session_pico_cal_20260909_005` 和 `_006` 也没有得到可匹配的留出
启停边界。这说明现有自由运动记录不适合验证该指标，不说明它们一定没有同步，也不能通过放宽
匹配窗口或降低持续时间门槛强行得到事件。

因此截至 2026-09-09，该项已经加入为**可选诊断工具**，但尚未加入默认同步硬门槛。要验证并
确定正式阈值，应新录制至少 60 秒的专用动作：每只 Tracker 分别重复 5 次以上“完全静止
2–3 秒 → 明显非周期旋转/平移 2–3 秒 → 完全静止 2–3 秒”，并确保偶数和奇数 8 秒块中都
有多个完整边界。需要先达到每侧至少 4 个留出匹配边界，再讨论事件残差 P95 的验收阈值。

当前工具使用同步器已经导出的 Tracker 旋转角速度信号，所以纯平移而不旋转不会被识别为
运动事件。正式采集时应在每次启动动作中包含清晰旋转；若以后需要覆盖纯平移，应单独加入
长窗口平移活动检测并重新验证噪声门槛。

## 12. 结论边界

本方法可以估计两个设备时间轴之间的候选仿射关系，并使用未参与拟合的时间块检查稳定性。
但没有 LED、TTL、电触发或其他两系统共同硬件事件时，它只能证明运动信号的一致性，不能给出
绝对硬件时间同步真值。

对于 `_005`，正确表述是：

> 轨迹评价和视频已经应用时间映射，但同步报告仍为 `needs_review`；快速运动处可能保留十几至
> 二十几毫秒量级的时间错位，不能据此宣称达到 10 ms 以内的绝对同步精度。

实现代码：

- [`synchronize_pico_nokov_tracker_rotation.py`](../tools/synchronize_pico_nokov_tracker_rotation.py)
- [`validate_pico_nokov_motion_events.py`](../tools/validate_pico_nokov_motion_events.py)
- [`pico_tracker_validation_core.py`](../tools/pico_tracker_validation_core.py)
- [`render_pico_tracker_local_3d_video.py`](../tools/render_pico_tracker_local_3d_video.py)
