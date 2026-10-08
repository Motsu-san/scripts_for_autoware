#!/usr/bin/env python3
"""Phase C 実施記録 §4.2 の表（日別 r(x̂, lat_med)）を再現し、乾いた走行だけで引き直す（C-ex §9-3 / §13）。

入力は `runs_{sw,ne}53_{pa,pb}/` の passes.csv だけ。区間ごとに `found == True` の全通過を使う
（P2 の採否は見ない。元の §4.2 の表がそうだったので合わせる）。

出すもの（3 区間 × 5 日）:
  - 全走行（雨中・P2 不採用込み）の日別 r  … `--runs-suffix .bak-delta-endpoint` で §4.2 の元の表を 3 桁まで再現
  - 乾いた走行だけの日別 r
  - 乾いた走行のプール勾配 / 日固定効果つき勾配 [%/m]
  - 07-28 の 1 本ごとの内訳（* が雨中）

雨中は 07-28 の毎時降水（計画 §2.3、`phase_c_weather_join.py` の判定）で 15〜17 時に走った 6 本。
SW `0728_153028` は P2 不採用だが found なので、元の表と同じく集計に入り、雨中として除く。

使い方:  python3 phase_c_lat_corr_by_day.py [--runs-suffix SFX]
"""
import csv, glob, os, sys
import numpy as np

WET = {"0728_150842", "0728_154506", "0728_162208",      # NE 雨中 3 本
       "0728_150229", "0728_153028", "0728_161354"}      # SW 雨中 3 本
OUTLIER = "0721_151355"
DAYS = ["0721", "0723", "0727", "0728", "0730"]
SECS = [("ne", "sf_101"), ("sw", "sf_044"), ("sw", "sf_102")]


def load(grp, sec, suffix):
    rows = []
    for tag in ("pa", "pb"):
        for f in sorted(glob.glob(f"{'results/_backup' if suffix else 'results/runs'}/runs_{grp}53_{tag}{suffix}/*.passes.csv")):
            rid = os.path.basename(f).split(".")[0]
            if tag == "pa":
                rid = "0723_" + rid
            for r in csv.DictReader(open(f)):
                if r["section_id"] != sec or r["found"] != "True":
                    continue
                rows.append(dict(run=rid, day=rid[:4], wet=rid in WET, lat=float(r["lat_off_med_m"]),
                                 x=float(r["x_hat_regress_arc"]), model=r.get("delta_model_applied", "endpoint(旧)")))
    return rows


def ols(l, x):
    A = np.c_[l, np.ones_like(l)]
    beta, *_ = np.linalg.lstsq(A, x, rcond=None)
    resid = x - A @ beta
    s2 = (resid @ resid) / (len(l) - 2)
    return beta[0], np.sqrt(s2 / np.sum((l - l.mean()) ** 2)), np.corrcoef(l, x)[0, 1]


def ols_fe(rows):
    days = sorted({r["day"] for r in rows})
    l = np.array([r["lat"] for r in rows]); x = np.array([r["x"] for r in rows])
    A = np.c_[l, np.array([[1.0 if r["day"] == d else 0.0 for d in days] for r in rows])]
    beta, *_ = np.linalg.lstsq(A, x, rcond=None)
    resid = x - A @ beta; n, p = A.shape
    cov = (resid @ resid) / (n - p) * np.linalg.inv(A.T @ A)
    return beta[0], np.sqrt(cov[0, 0])


def rtab(rows, label):
    print(f"  {label}")
    print("   区間        " + " | ".join("%-14s" % d for d in DAYS))
    for grp, sec in SECS:
        cells = []
        for d in DAYS:
            gd = [r for r in rows[(grp, sec)] if r["day"] == d]
            l = np.array([r["lat"] for r in gd]); x = np.array([r["x"] for r in gd])
            rr = np.corrcoef(l, x)[0, 1] if len(gd) >= 3 else float("nan")
            cells.append("%+.3f (N=%d)  " % (rr, len(gd)))
        print("   %s %s: " % (grp.upper(), sec) + " | ".join(cells))


def main():
    os.chdir(os.path.dirname(os.path.abspath(__file__)))
    suffix = sys.argv[sys.argv.index("--runs-suffix") + 1] if "--runs-suffix" in sys.argv else ""
    rows = {k: load(*k, suffix) for k in SECS}
    models = sorted({r["model"] for v in rows.values() for r in v})
    print(f"runs: runs_{{sw,ne}}53_{{pa,pb}}{suffix}/  delta_model_applied={models}")
    rtab(rows, "=== 全走行（雨中込み・P2 不採用込み）— 実施記録 §4.2 の元の表と同じ切り方")
    dry = {k: [r for r in v if not r["wet"]] for k, v in rows.items()}
    rtab(dry, "=== 乾いた走行のみ")
    print("  === 乾いた走行のみ: プール勾配 / 日固定効果つき（日内）勾配 [%/m]")
    for grp, sec in SECS:
        variants = [("全部", dry[(grp, sec)])]
        if grp == "ne":
            variants.append(("151355 除く", [r for r in dry[(grp, sec)] if r["run"] != OUTLIER]))
        for lab, g in variants:
            l = np.array([r["lat"] for r in g]); x = np.array([r["x"] for r in g])
            b, se, rr = ols(l, x); bf, sef = ols_fe(g)
            print("   %s %s (%s) N=%d: プール %+.4f ± %.4f (%+.1fσ, r=%+.2f) / 日内 %+.4f ± %.4f (%+.1fσ)" % (
                grp.upper(), sec, lab, len(g), b * 100, se * 100, b / se, rr, bf * 100, sef * 100, bf / sef))
    print("  === 07-28 の内訳（横位置順、* = 雨中）")
    for grp, sec in SECS:
        g = sorted([r for r in rows[(grp, sec)] if r["day"] == "0728"], key=lambda r: r["lat"])
        print("   %s %s: " % (grp.upper(), sec) + "  ".join(
            "%s%s(%+.2f m: %.5f)" % (r["run"][5:], "*" if r["wet"] else "", r["lat"], r["x"]) for r in g))


if __name__ == "__main__":
    main()
