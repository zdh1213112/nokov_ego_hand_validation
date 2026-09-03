# 项目结构与标准工作流

本项目同时包含 NOKOV 采集、DAS-Ego 时间同步、VIO 手眼标定、GEN/WiLoR
多目融合、坐标链诊断和实验报告。为避免“每个脚本都像入口”，约定下面的
阶段顺序和数据归属。

## 集成功能

- 采集数据：采集并保存 NOKOV 原始数据。
- 预检：检查设备、文件、点数和时间戳是否完整。
- 时间同步：对齐 EGO 与 NOKOV 的时间轴。
- 空间标定：求解两套系统之间的空间外参。
- 融合：生成统一坐标系下的多目 WiLoR 结果。
- 诊断：检查坐标链和图像投影误差。
- 验收：用独立序列检查最终精度是否达标。

## 1. 唯一推荐的数据流

```text
采集
  -> session 预检
  -> EGO/NOKOV 时间同步
  -> VIO/NOKOV 空间标定
  -> GEN 多目归一化与 WiLoR 融合
  -> NOKOV/WiLoR 坐标链诊断
  -> 反光球图像辅助 SE(3) 诊断
  -> 独立序列验收
```

常规时间同步和 VIO 空间标定使用统一入口：

```bash
./tools/run_nokov_python.sh tools/run_ego_nokov_alignment.py \
  --session-dir sessions/SESSION_NAME \
  --rigid-body head_rigidbody
```

当前坐标链问题的两步诊断使用统一包装器：

```bash
./tools/run_coordinate_diagnostics.sh \
  --session-dir sessions/session_head_sync_004 \
  --camera camera2 \
  --calibration-frame-index 152 \
  --preview-count 8 \
  --render-videos
```

它依次调用坐标链诊断和反光球 SE(3) 修正。需要单独调试参数时，仍可以直接
运行底层 Python 脚本。

回归测试统一使用：

```bash
./tools/run_regression_tests.sh
```

## 2. 目录职责

```text
.
├── README.md                         # 项目入口和原则
├── docs/                             # 稳定说明、操作手册、实验报告
├── tools/                            # 兼容命令面；按阶段理解，不按文件名猜流程
├── ego_wilor/                        # EGO/WiLoR 独立子系统及其测试
├── sessions/                         # 每次真实实验，原始数据和生成结果
├── assets/                           # 现场相机/刚体标定等受控资产
├── reference_data/                   # 本地参考输出和小型解析数据
├── vendor/                           # 厂商 SDK、安装包和第三方依赖
└── environment.yml                   # 根级 Linux Python 环境定义
```

`tools/` 目前保持扁平是为了兼容既有命令和文档；它的逻辑分组如下：

| 阶段 | 主要入口 | 主要输出 |
|---|---|---|
| 采集 | `capture_nokov_linux.sh`、`capture_nokov_hand24.py` | `session/nokov/` |
| 环境/预检 | `check_nokov_*`、`check_capture.sh`、`check_session.py` | `session/evaluation/` |
| 时间同步 | `synchronize_ego_imu_nokov.py`、`run_linux_sync.sh` | `session/synchronization/` |
| VIO 空间标定 | `run_ego_nokov_alignment.py`、`calibrate_ego_vio_nokov.py` | `session/calibration/` |
| EGO/WiLoR | `ego_wilor/scripts/` | `session/visualization/` 或子系统输出目录 |
| 坐标链诊断 | `diagnose_nokov_coordinate_chain.py` | `visualization/coordinate_chain_diagnostic/` |
| 反光球 SE(3) 诊断 | `refine_nokov_marker_camera_alignment.py` | `visualization/marker_ball_refinement/` |
| 回归测试 | `run_regression_tests.sh`、`test_*_core.py` | 无业务输出 |

Windows `.cmd` 脚本、`setup_linux_sync.sh` 等保留入口属于兼容层；新流程优先
使用 Linux 主入口和统一包装器。

## 3. Session 内的单一事实来源

每个 session 只能对应一次录制、一次设备佩戴和一套现场相机标定。

```text
session/
├── ego/
│   ├── recording.mcap                  # 原始 EGO 录制
│   ├── *_ego_vio.mcap                  # VIO 后处理结果
│   └── pose.txt                        # 从 VIO 导出的中间位姿
├── nokov/
│   ├── nokov_rigid_bodies.csv          # 头部刚体时序
│   ├── nokov_markers.csv               # Hand(24) 物理反光球
│   ├── nokov_skeleton_segments.csv     # NOKOV 识别骨架
│   └── raw_capture/                    # CAP/TRC/C3D 等追溯资料
├── synchronization/
│   └── imu_nokov_sync.json             # 时间映射的唯一来源
├── calibration/
│   ├── T_nokov_ego_vio_provisional.json # AX=XB 中间结果
│   └── ego_nokov_alignment_summary.json
├── config/                             # marker 语义映射和 session 配置
├── evaluation/                         # 预检和验收报告
└── visualization/
    ├── normalized_*/                   # GEN 相机原始帧和相机标定
    ├── wilor_*/                        # 单相机 WiLoR 结果
    ├── fusion_*/                       # `accepted.jsonl` 等融合结果
    ├── coordinate_chain_diagnostic/    # 坐标链候选比较
    └── marker_ball_refinement/         # 图像辅助 SE(3) 诊断
```

约定：

- 时间只从 `synchronization/imu_nokov_sync.json` 读取，不在可视化脚本里重新猜偏移；
- 相机内外参只从当前 `normalized_* /calibration/camera*.json` 读取；
- `T_nokov_ego_vio_provisional.json` 明确是 provisional，不能当正式 GEN 外参；
- `fusion_*/accepted.jsonl` 是该次融合运行的结果，目录名必须反映关键选项；
- 所有视频、图片、CSV、JSON 报告都放在 `visualization/<stage>/`，不放在代码目录。

## 4. 命名和状态标签

Session 推荐格式：

```text
session_<purpose>_<yyyymmdd>_<sequence>
```

结果目录推荐格式：

```text
<stage>_<dataset_or_option>
```

状态词含义固定为：

| 标签 | 含义 |
|---|---|
| `raw` | 原始采集，未经算法修改 |
| `normalized` | 已统一时间戳、分辨率或相机格式 |
| `accepted` | 通过当前融合质量门限的结果 |
| `provisional` | 可用于诊断，尚未独立验证 |
| `diagnostic` | 用于定位问题，不作为正式标签 |
| `refined` | 经额外优化的结果，必须记录优化数据和参数 |
| `final` | 只有通过独立保留序列验收后才允许使用 |

当前 `marker_ball_refinement` 属于 `diagnostic_image_assisted`，不能覆盖
正式标定 JSON。

## 5. 代码边界

- `tools/` 负责采集、session 编排、同步、跨系统诊断和轻量检查；
- `ego_wilor/` 负责 EGO 数据读取、相机模型、WiLoR/MANO 推理和多目融合；
- 坐标变换的矩阵方向、单位和 frame 名必须写在函数 docstring 或输出 JSON 中；
- 新增功能先加入对应阶段的独立入口，再由统一包装器编排，不把不同阶段逻辑复制到多个脚本；
- 任何需要修改正式标定文件的操作必须显式、独立、可回滚，诊断脚本默认只写自己的输出目录。

后续如果需要物理迁移目录，可以把 `tools/` 拆到 `src/` 和 `cli/`，但必须先保留
上述包装器作为兼容入口，并批量更新文档、CI 和测试。
