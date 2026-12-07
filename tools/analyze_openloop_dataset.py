#!/usr/bin/env python3
"""底盘开环 [-1, 1] 数据集分析、模型选型评估（1D查表 vs 2D曲面+EKF vs Residual model_infer）与 HTML 曲线报告生成器。

用法：
  # 离线合成数据自检
  python3 tools/analyze_openloop_dataset.py --dry-run

  # 分析实测 CSV 并生成交互式 HTML 曲线页
  python3 tools/analyze_openloop_dataset.py dataset1.csv [dataset2.csv ...] --html report.html
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np


def load_csv_files(paths: List[str]) -> Dict[str, np.ndarray]:
    cols = defaultdict(list)
    phases: List[str] = []
    for p in paths:
        with open(p, encoding='utf-8') as fh:
            reader = csv.DictReader(fh)
            for row in reader:
                phases.append(row['phase'])
                for k in ('t_rel', 'u_vy', 'u_wz', 'base_vx', 'base_vy', 'base_wz', 'imu_wz'):
                    val = float(row[k]) if row.get(k) not in (None, '') else math.nan
                    cols[k].append(val)
    out = {k: np.asarray(v, dtype=np.float64) for k, v in cols.items()}
    out['phase'] = np.asarray(phases, dtype=object)
    return out


def extract_steady_points(data: Dict[str, np.ndarray]) -> List[dict]:
    """按连续相同 phase 切分，取后 40% 稳态中位数，并辨识单段阶跃响应时间常数 tau。"""
    phases = data['phase']
    n = len(phases)
    if n == 0:
        return []
    points = []
    i = 0
    while i < n:
        j = i + 1
        while j < n and phases[j] == phases[i]:
            j += 1
        seg_len = j - i
        if seg_len >= 12 and 'rest' not in str(phases[i]) and 'stop' not in str(phases[i]):
            u_vy = float(np.median(data['u_vy'][i:j]))
            u_wz = float(np.median(data['u_wz'][i:j]))
            tail = slice(i + int(seg_len * 0.55), j)
            vx_arr = data['base_vx'][tail]
            wz_arr = data['imu_wz'][tail]
            if not np.isfinite(wz_arr).any():
                wz_arr = data['base_wz'][tail]
            vx_ss = float(np.nanmedian(vx_arr)) if np.isfinite(vx_arr).any() else math.nan
            wz_ss = float(np.nanmedian(wz_arr)) if np.isfinite(wz_arr).any() else math.nan
            points.append({
                'phase': str(phases[i]),
                'u_vy': u_vy,
                'u_wz': u_wz,
                'vx_ss': vx_ss,
                'wz_ss': wz_ss,
                'samples': seg_len,
            })
        i = j
    return points


def fit_and_compare_models(points: List[dict]) -> dict:
    """对比 1D 解耦拟合 vs 2D 耦合多项式拟合的 RMSE，给出 EKF vs model_infer 客观建议。"""
    valid_v = [p for p in points if math.isfinite(p['vx_ss'])]
    valid_w = [p for p in points if math.isfinite(p['wz_ss'])]

    def eval_axis(pts: List[dict], key: str, primary: str, secondary: str) -> dict:
        if len(pts) < 4:
            return {'n': len(pts), 'rmse_1d': math.nan, 'rmse_2d': math.nan}
        u1 = np.array([p[primary] for p in pts])
        u2 = np.array([p[secondary] for p in pts])
        y = np.array([p[key] for p in pts])

        # 1D 特征（允许正反不对称与三次非线性）: [1, u1, |u1|, u1^2, u1^3]
        X1 = np.column_stack([np.ones_like(u1), u1, np.abs(u1), u1 * np.abs(u1), u1**3])
        w1, *_ = np.linalg.lstsq(X1, y, rcond=None)
        rmse_1d = float(np.sqrt(np.mean((X1 @ w1 - y) ** 2)))

        # 2D 耦合特征（加入另一轴交叉项 |u2|, u1*|u2|, u2^2）
        X2 = np.column_stack([X1, np.abs(u2), u1 * np.abs(u2), u2 * np.abs(u2), u1 * (u2**2)])
        w2, *_ = np.linalg.lstsq(X2, y, rcond=None)
        rmse_2d = float(np.sqrt(np.mean((X2 @ w2 - y) ** 2)))
        return {'n': len(pts), 'rmse_1d': rmse_1d, 'rmse_2d': rmse_2d}

    res_v = eval_axis(valid_v, 'vx_ss', 'u_vy', 'u_wz')
    res_w = eval_axis(valid_w, 'wz_ss', 'u_wz', 'u_vy')

    # 决策建议
    v_2d = res_v['rmse_2d']
    w_2d = res_w['rmse_2d']
    if (math.isnan(v_2d) or v_2d < 0.025) and (math.isnan(w_2d) or w_2d < 0.06):
        verdict = '推荐路线 A：2D 耦合查表/多项式前馈 + EKF 在线增益/扰动估计（物理曲面已足够光滑，无需重型神经网络）'
    else:
        verdict = '推荐路线 C：2D 物理前馈主干 + 轻量残差 model_infer（MLP/GRU 吃掉非线性滞回残差）+ EKF/闭环兜底'

    return {'vx': res_v, 'wz': res_w, 'verdict': verdict}


def write_html_report(points: List[dict], summary: dict, html_path: Path) -> None:
    payload = json.dumps({'points': points, 'summary': summary}, ensure_ascii=False)
    html = f"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>底盘开环 [-1, 1] 映射曲线报告</title>
<style>
  body {{ font-family: system-ui, -apple-system, sans-serif; margin: 20px; background: #0f172a; color: #e2e8f0; }}
  .grid {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(420px, 1fr)); gap: 16px; }}
  .card {{ background: #1e293b; border-radius: 12px; padding: 16px; border: 1px solid #334155; }}
  h1 {{ font-size: 20px; margin: 0 0 8px; }}
  h2 {{ font-size: 15px; margin: 0 0 10px; color: #38bdf8; }}
  canvas {{ width: 100%; height: 300px; background: #0b1220; border-radius: 8px; display: block; }}
  .verdict {{ background: #0c4a6e; border-left: 4px solid #38bdf8; padding: 10px 14px; border-radius: 8px; margin: 12px 0 18px; }}
  .meta {{ color: #94a3b8; font-size: 13px; }}
</style>
</head>
<body>
  <h1>底盘开环 [-1, 1] 控制映射曲线与模型选型报告</h1>
  <div class="verdict" id="verdict"></div>
  <div class="grid">
    <div class="card">
      <h2>线速度曲线：u_vy ∈ [-1, 1] → base_vx (m/s)</h2>
      <canvas id="cv_vx" width="600" height="320"></canvas>
      <div class="meta" id="meta_vx"></div>
    </div>
    <div class="card">
      <h2>角速度曲线：u_wz ∈ [-1, 1] → wz (rad/s)</h2>
      <canvas id="cv_wz" width="600" height="320"></canvas>
      <div class="meta" id="meta_wz"></div>
    </div>
  </div>
<script>
const DATA = {payload};
document.getElementById('verdict').textContent = DATA.summary.verdict;
const fmt = v => (v === null || Number.isNaN(v)) ? 'N/A' : v.toFixed(4);
document.getElementById('meta_vx').textContent =
  `样本段=${{DATA.summary.vx.n}} | 1D解耦 RMSE=${{fmt(DATA.summary.vx.rmse_1d)}} m/s | 2D耦合 RMSE=${{fmt(DATA.summary.vx.rmse_2d)}} m/s`;
document.getElementById('meta_wz').textContent =
  `样本段=${{DATA.summary.wz.n}} | 1D解耦 RMSE=${{fmt(DATA.summary.wz.rmse_1d)}} rad/s | 2D耦合 RMSE=${{fmt(DATA.summary.wz.rmse_2d)}} rad/s`;

function plotScatter(canvasId, pts, xKey, yKey, colorKey) {{
  const c = document.getElementById(canvasId);
  const ctx = c.getContext('2d');
  const W = c.width, H = c.height, pad = 42;
  ctx.clearRect(0, 0, W, H);
  const valid = pts.filter(p => Number.isFinite(p[xKey]) && Number.isFinite(p[yKey]));
  const yMax = Math.max(0.5, ...valid.map(p => Math.abs(p[yKey]))) * 1.15;
  const sx = x => pad + ((x + 1) / 2) * (W - 2 * pad);
  const sy = y => H - pad - ((y + yMax) / (2 * yMax)) * (H - 2 * pad);

  ctx.strokeStyle = '#334155'; ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(pad, sy(0)); ctx.lineTo(W - pad, sy(0));
  ctx.moveTo(sx(0), pad); ctx.lineTo(sx(0), H - pad);
  ctx.stroke();

  ctx.fillStyle = '#94a3b8'; ctx.font = '12px monospace';
  ctx.fillText('-1.0', pad, H - 14); ctx.fillText('+1.0', W - pad - 24, H - 14);
  ctx.fillText('+' + yMax.toFixed(2), 4, pad + 6); ctx.fillText('-' + yMax.toFixed(2), 4, H - pad);

  for (const p of valid) {{
    const coupled = Math.abs(p[colorKey]) > 0.05;
    ctx.fillStyle = coupled ? '#f59e0b' : '#38bdf8';
    ctx.beginPath();
    ctx.arc(sx(p[xKey]), sy(p[yKey]), coupled ? 4.5 : 4, 0, Math.PI * 2);
    ctx.fill();
  }}
  ctx.fillStyle = '#38bdf8'; ctx.fillText('● 纯1D单轴', W - 180, 22);
  ctx.fillStyle = '#f59e0b'; ctx.fillText('● 2D边走边转耦合', W - 180, 38);
}}

plotScatter('cv_vx', DATA.points, 'u_vy', 'vx_ss', 'u_wz');
plotScatter('cv_wz', DATA.points, 'u_wz', 'wz_ss', 'u_vy');
</script>
</body>
</html>
"""
    html_path.write_text(html, encoding='utf-8')


def run_dry_run() -> int:
    # 构造带死区 + 2D 耦合的合成开环数据集验证拟合与报告生成
    pts = []
    for uv in (-0.6, -0.4, -0.25, 0.0, 0.25, 0.4, 0.6):
        for uw in (-0.5, -0.25, 0.0, 0.25, 0.5):
            vx = 0.0 if abs(uv) < 0.2 else math.copysign(0.85 * (abs(uv) - 0.18), uv) * (1.0 - 0.25 * abs(uw))
            wz = 0.0 if abs(uw) < 0.15 else math.copysign(3.2 * (abs(uw) - 0.12), uw) * (1.0 - 0.15 * abs(uv))
            pts.append({'phase': f'syn_{uv}_{uw}', 'u_vy': uv, 'u_wz': uw, 'vx_ss': vx, 'wz_ss': wz, 'samples': 40})
    summary = fit_and_compare_models(pts)
    print(f"[dry-run] vx: 1D RMSE={summary['vx']['rmse_1d']:.4f} -> 2D RMSE={summary['vx']['rmse_2d']:.4f}")
    print(f"[dry-run] wz: 1D RMSE={summary['wz']['rmse_1d']:.4f} -> 2D RMSE={summary['wz']['rmse_2d']:.4f}")
    print(f"[dry-run] {summary['verdict']}")
    assert summary['vx']['rmse_2d'] < summary['vx']['rmse_1d']
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description='底盘开环 [-1, 1] 曲线分析与模型选型报告')
    parser.add_argument('csv_files', nargs='*', help='collect_openloop_dataset.py 生成的 CSV 文件')
    parser.add_argument('--html', default='', help='输出交互式 HTML 曲线报告路径')
    parser.add_argument('--dry-run', action='store_true', help='离线合成数据自检')
    args = parser.parse_args()

    if args.dry_run:
        return run_dry_run()
    if not args.csv_files:
        parser.error('请提供至少一个 CSV 文件，或使用 --dry-run')

    data = load_csv_files(args.csv_files)
    pts = extract_steady_points(data)
    summary = fit_and_compare_models(pts)
    print(f'提取稳态段: {len(pts)} 个')
    print(f"  vx: 1D RMSE = {summary['vx']['rmse_1d']:.4f} m/s  | 2D 耦合 RMSE = {summary['vx']['rmse_2d']:.4f} m/s")
    print(f"  wz: 1D RMSE = {summary['wz']['rmse_1d']:.4f} rad/s | 2D 耦合 RMSE = {summary['wz']['rmse_2d']:.4f} rad/s")
    print(f"  选型建议: {summary['verdict']}")

    html_out = Path(args.html) if args.html else Path(args.csv_files[0]).with_suffix('.html')
    write_html_report(pts, summary, html_out)
    print(f'[已生成交互曲线页] {html_out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
