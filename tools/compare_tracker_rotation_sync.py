#!/usr/bin/env python3
"""Compare existing head-relative and held-out Tracker-only sync artifacts."""
import argparse
import json
from pathlib import Path


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--session-dir',type=Path,action='append',required=True)
    ap.add_argument('--output-dir',type=Path,required=True)
    args=ap.parse_args()
    output=args.output_dir.resolve();output.mkdir(parents=True,exist_ok=True)
    results=[]
    for session in args.session_dir:
        session=session.resolve()
        read=lambda p: json.loads((session/p).read_text())
        old=read('synchronization_host_hybrid/pico_nokov_sync.json')
        other=read('synchronization_host_hybrid_right_diagnostic/pico_nokov_sync.json')
        new=read('synchronization_tracker_rotation/pico_nokov_sync.json')
        old_eval=read('evaluation/pico_tracker_motion_magnitude/summary.json')
        new_eval=read('evaluation/pico_tracker_motion_magnitude_tracker_rotation_sync/summary.json')
        metrics=[]
        for side in ['left','right']:
            for interval in ['from_initial_frame','0.1','1','5']:
                def values(report):
                    pair=report['pairs'][side]
                    return pair[interval] if interval=='from_initial_frame' else pair['windowed_rpe'][interval]
                a,b=values(old_eval),values(new_eval)
                metrics.append({'side':side,'interval':interval,
                    **{name:{'old':a[key]['mean'],'new':b[key]['mean']} for name,key in
                       [('position_mm','displacement_magnitude_absolute_error_mm'),('rotation_deg','rotation_angle_absolute_error_deg')]}})
        results.append({'session':str(session),'old_b_s':old['time_mapping']['b_s'],
                        'new_b_s':new['time_mapping']['b_s'],
                        'old_whole_recording_side_spread_ms':abs(old['time_mapping']['b_s']-other['time_mapping']['b_s'])*1000,
                        'new_quality':new['quality'],'new_status':new['status'],'metrics':metrics})
    report={'decision':'do_not_replace_default','reason':'No consistent improvement on held-out motion or downstream magnitude metrics',
            'limitations':['No hardware event ground truth: no absolute timing accuracy claim',
                'Old offsets fitted on full recordings, including current validation blocks; comparison is against existing fixed baseline, not a leakage-free old-vs-new algorithm benchmark',
                'Side consistency compares old full-recording fits with new training-only fits; not an isolated causal effect',
                'Downstream metrics include all original anomalous poses and may use slightly different valid samples/baselines',
                'Current blocked validation protocol and thresholds were not tuned on the validation results'],
            'sessions':results}
    (output/'comparison.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    lines=['# 005、006 新旧时间同步复算对比','',
        '**结论：新版改善了左右偏移一致性，但未证明时间同步精度提高；本次不替换默认同步方法。**',
        '原有同步、评价结果与视频保留，新版产物在各 session 的独立目录中。两种方法在这两段记录上均需复核。','',
        '## 固定复算方案','',
        '- 主信号改为各系统 Tracker 自身的相邻姿态旋转角速度模长，不依赖头部姿态。',
        '- 超过10°/步、15 rad/s或50 ms采样间隔的片段，屏蔽前后各150 ms；无效数值造成的长间隔也被屏蔽。',
        '- 重采样100 Hz；沿用200 ms平滑设置（实现为21点居中均值）。插值及平滑不跨无效区间。',
        '- 主机时钟先验固定时钟速率，偏移在±100 ms内以1 ms步长搜索，再作峰值插值。',
        '- 从PICO相对时间0开始划分8秒片段，两端各留0.5秒隔离带；偶数片段拟合，奇数片段仅验证。',
        '- 有效公共支持不足1.5秒、任一系统角速度标准差不足0.15 rad/s的片段不参与估计。所有候选偏移及旧映射使用相同有效样本。',
        '- 每侧内片段等权、两侧等权拟合唯一偏移；导出的映射只使用拟合段，未用验证段重新拟合。',
        '- 新版检查门槛：每侧至少两个拟合段及两个验证段，各自相关性≥0.90，左右偏移差≤10 ms，验证段局部偏移残差P95≤10 ms，峰值不落搜索边界。它们是诊断门槛，不是已验证的硬件精度标准。','',
        '## 同一验证信号上的比较','',
        '下面给旧映射和新映射输入同一套屏蔽后的Tracker自身角速度，逐验证段计算后取算术均值。不要把这些数值与旧报告的头部相对信号整段相关系数直接比较。','',
        '| session | 验证段数 | 旧相关性 | 新相关性 | 旧角速度RMSE（rad/s） | 新角速度RMSE（rad/s） |',
        '|---|---:|---:|---:|---:|---:|']
    for r in results:
        v=r['new_quality']['folds']['validation']
        lines.append(f"| {Path(r['session']).name[-3:]} | {v['blocks']} | {v['old_correlation']:.4f} | {v['new_correlation']:.4f} | {v['old_speed_rmse_rad_s']:.4f} | {v['new_speed_rmse_rad_s']:.4f} |")
    lines+=['','两个 session 的验证相关性均略降、角速度RMSE均略增，没有看到一致收益。差异很小，也不能据此宣称统计显著变差。','',
        '| session | 旧左右偏移差（ms，全段拟合） | 新左右偏移差（ms，仅拟合段） | 新验证段偏移残差P95（ms） |','|---|---:|---:|---:|']
    for r in results:
        q=r['new_quality']
        lines.append(f"| {Path(r['session']).name[-3:]} | {r['old_whole_recording_side_spread_ms']:.2f} | {q['side_offset_spread_ms']:.2f} | {q['validation_offset_residual_p95_ms']:.2f} |")
    lines+=['','左右偏移更接近不等于绝对时间更准确；验证片段对最终偏移仍有约22–24 ms的P95差异。该数值衡量局部估计一致性，不是同步真值误差或置信区间。006左侧只有一个达到运动条件的验证片段，验证证据尤其有限。','',
        '## 下游运动幅度误差','',
        '单位分别为mm和度，均为平均绝对误差。完整主评价保留所有原始异常姿态，仅同步估计屏蔽异常；这张表不是清洗后精度。','',
        '| session | 侧 | 区间 | 旧位移 | 新位移 | 旧旋转 | 新旋转 |','|---|---|---|---:|---:|---:|---:|']
    for r in results:
        for m in r['metrics']:
            p,d=m['position_mm'],m['rotation_deg'];interval='首帧' if m['interval']=='from_initial_frame' else m['interval']+'s'
            lines.append(f"| {Path(r['session']).name[-3:]} | {m['side']} | {interval} | {p['old']:.3f} | {p['new']:.3f} | {d['old']:.3f} | {d['new']:.3f} |")
    lines+=['','位移误差均未改善，旋转指标也未出现一致改善。006左首帧旋转均值单项降低，不能覆盖其余指标及验证证据。','',
        '## 限制与下一步','',
        '旧映射在原流程中用过整段数据，包含本次验证片段；它在此作为既有固定结果对照。因此这里能判断“新版没有证明优于当前结果”，不能当作两种算法都严格留出验证的最终排名。',
        '曲线显示PICO接近静止时，NOKOV差分角速度仍明显非零。相邻帧求导再取模会放大姿态抖动，模长中的正偏置不会被普通均值平滑完全消除；这可能是剩余不一致的一部分，不能仅靠姿态CSV确定各设备滤波或测量误差的贡献。',
        '本次不继续根据已看过的验证结果调参，以免把验证集变成训练集。若继续研究，可测试跨50–100 ms姿态增量或旋转轨迹稳健拟合，并用新采集的独立同步动作验证。',
        '没有硬件共同事件真值，本次不能宣称达到几毫秒绝对同步精度。默认流程保持原状；新增脚本保留为实验诊断工具。','',
        '## 产物','']
    for r in results:
        s=Path(r['session']);name=s.name[-3:]
        lines += [f"- {name}：[新版同步报告]({s}/synchronization_tracker_rotation/pico_nokov_sync.json)、[同步及分段图]({s}/synchronization_tracker_rotation/pico_nokov_sync.png)、[新版评价]({s}/evaluation/pico_tracker_motion_magnitude_tracker_rotation_sync/local_motion_magnitude_report_zh.md)"]
    (output/'comparison_zh.md').write_text('\n'.join(lines)+'\n')
    print(output/'comparison_zh.md')


if __name__=='__main__': main()
