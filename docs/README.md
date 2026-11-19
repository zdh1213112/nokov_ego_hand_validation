# 项目文档导航

先看：[项目结构与标准工作流](project_structure_zh.md)。

## 使用入口

- [项目结构与标准工作流](project_structure_zh.md)：目录职责、数据流、命名和唯一推荐入口。
- [工具目录说明](../tools/README.md)：采集、同步、标定、诊断和测试命令。
- [Session 模板](../sessions/README.md)：一次实验的数据目录约定。
- [外部资产和下载清单](required_assets_and_downloads_zh.md)：SDK、模型、现场标定和许可证边界。

## 采集与时间/空间标定

- [头环刚体—IMU 时间同步](head_rigidbody_imu_time_sync_zh.md)
- [PICO Tracker—NOKOV 时间同步说明](pico_tracker_nokov_time_synchronization_zh.md)：主机时钟先验、Tracker 旋转微调、分块验证及 `_005` 实际结果。
- [PICO Tracker—NOKOV 现场操作清单](pico_tracker_nokov_operator_runbook_zh.md)：从冒烟采集到最终结果的逐条命令。
- [PICO Motion Tracker—NOKOV 6DoF 真值系统开发与测试手册](pico_tracker_nokov_ground_truth_development_zh.md)
- [2026-08-27 数据结果](head_sync_dataset_results_20260827.md)
- [NOKOV 文件分析报告](nokov_file_analysis_report_zh.md)
- [DAS-Ego IMU 坐标系](das_ego_imu_coordinate_system_zh.md)

## 坐标链与视觉验证

- [EGO-4B AprilTag 跟踪](https://github.com/XenseRobotics-AI/ego-apriltag/blob/main/README_EGO_4B.md#2-运行完整处理命令) 提供 30 mm 标签的 CUDA 跟踪命令。和 NOKOV 做逐帧对照时，使用 `--no-filter` 并读取 `global_poses.csv` 中的 `raw_t_m_*` 和 `raw_q_*`。
- [坐标链逐层诊断](coordinate_chain_diagnosis_zh.md)
- [NOKOV/WiLoR 相机投影可视化](nokov_wilor_camera_overlay_zh.md)
- [NOKOV 24 点到 EGO/WiLoR 21 点方案](nokov24_to_ego21_validation_plan_zh.md)
- [NOKOV 24 点真值标签说明](nokov_optical_mocap_to_wilor_labels.md)

## EGO/WiLoR 子系统

- [六目 WiLoR 融合](gen_six_camera_wilor_fusion.md)
- [六目标签导出指南](gen_six_camera_wilor_label_export_guide.md)
- [实时 EGO 处理](ego_realtime.md)
- [MANO 21 自由度仪表板](mano_21dof_dashboard_20260804.md)

## 部署与历史记录

- [Windows 兼容部署](github_and_nokov_windows_deployment_zh.md)：仅保留兼容工作流，不是当前 Linux 主流程。
- [项目资产清单](external_assets_manifest.json)：机器可读版本。

带日期的报告记录某次实验或某个版本的结果，不应替代标准工作流文档。
