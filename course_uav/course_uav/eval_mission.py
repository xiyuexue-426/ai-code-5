#!/usr/bin/env python3
"""统计 drone_mission 的试验结果，输出 Markdown 表格（可直接放进报告）。

用法:
  ros2 run course_uav eval_mission
  ros2 run course_uav eval_mission --input results/missions.csv --output results/summary.md
"""
import argparse
import csv
import math
import os
import statistics


def num(v):
    """CSV 里的空值或 'nan' 转成 nan。"""
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def stats(values):
    vals = [v for v in values if not math.isnan(v)]
    if not vals:
        return None
    return statistics.mean(vals), statistics.median(vals), max(vals)


def fmt3(s):
    return '—' if s is None else f'{s[0]:.3f} / {s[1]:.3f} / {s[2]:.3f}'


def pct(k, n):
    return f'{100.0 * k / n:.1f}% ({k}/{n})' if n else '—'


def main():
    # 与 drone_mission 的 result_file 参数默认值保持一致
    default_input = os.path.expanduser('~/homework4/drone_ws/results/missions.csv')
    ap = argparse.ArgumentParser(description='统计无人机试验指标')
    ap.add_argument('--input', default=default_input)
    ap.add_argument('--output', default='', help='同时写入该 Markdown 文件')
    args = ap.parse_args()

    path = os.path.expanduser(args.input)
    if not os.path.exists(path):
        print(f'还没有结果文件: {path}\n先运行几次 drone_mission 再来统计。')
        return 1
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        print(f'{path} 是空的')
        return 1

    n = len(rows)
    found = sum(int(r['found']) for r in rows)
    landed = sum(int(r['landed']) for r in rows)
    success = sum(int(r['success']) for r in rows)
    land_err = stats([num(r['land_err_m']) for r in rows])
    est_err = stats([num(r['est_err_m']) for r in rows])
    search_t = stats([num(r['search_time_s']) for r in rows])
    total_t = stats([num(r['total_time_s']) for r in rows])
    wp_err = stats([num(r['wp_err_mean_m']) for r in rows])

    lines = [
        '# 无人机目标搜索与降落 试验统计',
        '',
        f'- 数据文件：`{os.path.relpath(path)}`',
        f'- 试验次数：{n}',
        '',
        '| 指标 | 平均 / 中位 / 最大 |',
        '|---|---|',
        f'| 识别成功率（发现目标） | {pct(found, n)} |',
        f'| 任务成功率（发现并落在目标附近） | {pct(success, n)} |',
        f'| 降落完成率（成功切 AUTO.LAND 并上锁） | {pct(landed, n)} |',
        f'| 降落误差 (m) | {fmt3(land_err)} |',
        f'| 目标定位误差 (m) | {fmt3(est_err)} |',
        f'| 搜索耗时 (s) | {fmt3(search_t)} |',
        f'| 航点平均误差 (m) | {fmt3(wp_err)} |',
        f'| 任务总耗时 (s) | {fmt3(total_t)} |',
        '',
        '## 逐次结果',
        '',
        '| # | 时间 | 发现 | 成功 | 搜索(s) | 降落误差(m) | 说明 |',
        '|---|---|---|---|---|---|---|',
    ]
    for i, r in enumerate(rows, 1):
        st = num(r['search_time_s'])
        le = num(r['land_err_m'])
        lines.append(
            f"| {i} | {r.get('time', '')} | {r['found']} | {r['success']} | "
            f"{'—' if math.isnan(st) else f'{st:.1f}'} | "
            f"{'—' if math.isnan(le) else f'{le:.3f}'} | {r.get('land_reason', '')} |")

    fails = [r for r in rows if r['success'] != '1']
    if fails:
        lines += ['', '## 未成功的试验', '']
        for r in fails:
            lines.append(f"- {r.get('time', '')}：发现={r['found']}，"
                         f"降落={r['landed']}，原因：{r.get('land_reason', '')}")

    text = '\n'.join(lines) + '\n'
    print(text)
    if args.output:
        out = os.path.expanduser(args.output)
        os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
        with open(out, 'w') as f:
            f.write(text)
        print(f'已写入 {out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
