#!/usr/bin/env python3
"""Phase C §2.1: 車速依存の車輪 SF 非線形性で日効果が説明できるかを検証する。

日内で中心化した x_hat_regress_arc を v_mean に回帰し、その傾きに日ごとの
平均速度差を掛けて日効果の説明率を出す。走行データの追加は不要で、
Phase A / Phase B の成果物 (*.passes.csv) だけで完結する。

  python3 phase_c_speed_dependency.py
"""
import csv
import glob
import json
import os
from collections import defaultdict

import numpy as np

# (群, glob, 日付を run_id から取れない場合の固定値)
SOURCES = [
    ("SW", "results/runs/runs_sw53_pa/*.passes.csv", "2026-07-23"),
    ("NE", "results/runs/runs_ne53_pa/*.passes.csv", "2026-07-23"),
    ("SW", "results/runs/runs_sw53_pb/*.passes.csv", None),
    ("NE", "results/runs/runs_ne53_pb/*.passes.csv", None),
]


def load():
    rows = defaultdict(list)
    for grp, pat, fixed_day in SOURCES:
        for path in sorted(glob.glob(pat)):
            rid = os.path.basename(path).split(".")[0]
            run_json = path.replace(".passes.csv", ".run.json")
            if os.path.exists(run_json):
                # P2 棄却の走行は成果物が残っているので明示的に外す
                if not json.load(open(run_json)).get("p2_verdict", True):
                    continue
            day = fixed_day or ("2026-07-" + rid[2:4])
            for r in csv.DictReader(open(path)):
                if r["found"] != "True" or not r.get("x_hat_regress_arc"):
                    continue
                rows[(grp, r["section_id"])].append(
                    (day, float(r["v_mean"]), float(r["x_hat_regress_arc"]))
                )
    return rows


def within_day_slope(days, v, x):
    """日内で中心化した x を v に回帰した傾き [1/(m/s)] と相関。"""
    vc, xc = v.copy(), x.copy()
    for d in sorted(set(days)):
        m = days == d
        if m.sum() >= 2:
            vc[m] -= v[m].mean()
            xc[m] -= x[m].mean()
    return np.polyfit(vc, xc, 1)[0], np.corrcoef(vc, xc)[0, 1]


def main():
    rows = load()
    print(f"{'grp/sec':16s} {'N':>3s} | {'日内 r(x,v)':>11s} {'傾き %/(m/s)':>13s} | 日ごとの v̄ [m/s]")
    slopes = {}
    for key in sorted(rows):
        days = np.array([a[0] for a in rows[key]])
        v = np.array([a[1] for a in rows[key]])
        x = np.array([a[2] for a in rows[key]])
        slope, corr = within_day_slope(days, v, x)
        slopes[key] = (slope, days, v, x)
        vbar = " ".join(f"{d[-5:]}:{v[days == d].mean():.2f}" for d in sorted(set(days)))
        print(f"{key[0] + '/' + key[1]:16s} {len(v):3d} | {corr:+11.3f} "
              f"{slope / x.mean() * 100:+13.4f} | {vbar}")

    base, last = "2026-07-23", max(d for _, days, _, _ in slopes.values() for d in days)
    print(f"\n=== 日ごとの平均速度差で日効果を説明できるか（{base[-5:]} → {last[-5:]}）===")
    for key, (slope, days, v, x) in sorted(slopes.items()):
        if last not in set(days) or base not in set(days):
            continue
        dv = v[days == last].mean() - v[days == base].mean()
        dx = (x[days == last].mean() / x[days == base].mean() - 1) * 100
        pred = slope * dv / x[days == base].mean() * 100
        print(f"{key[0] + '/' + key[1]:16s} Δv̄ {dv:+.3f} m/s   予測 Δx {pred:+.4f}%   "
              f"実測 Δx {dx:+.4f}%   説明率 {pred / dx * 100:6.1f}%")


if __name__ == "__main__":
    main()
