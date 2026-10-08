#!/usr/bin/env python3
"""Phase C-ex §9-6 / §9-7: δ 補正式の修正（§10）と横位置補正列（§12）を当てた値で、
07-21 と 07-23 を再比較し、$N_{base}$ を上げてよいか・`0721_151355` を判定群に残してよいかの材料を出す。

入力は `runs_{sw,ne}53_{pa,pb}/*.run.json`（P2 合格のみ。`sf_sigma_run.py` と同じ判定群）と、
気温補正のために各走行の passes.csv（走行中央時刻）と気象庁 CSV（`phase_c_weather_join.py` と同じ）。
bag は読まない。ベースライン json は書かない（合流の試算は数値だけ）。

出す表:
  A  07-21 対 07-23 の日平均差 — 群 × 列 (x_hat_run / x_hat_run_latcorr) × {151355 込み, 除く} × {生値, 30℃ 補正}
     差・SE・σ 換算、日内分散の比 F(07-21 / 07-23) と臨界値
  B  合流の試算 — 07-21 を 07-23 に足して N_base 7 → 15 にしたときの x̂_base / s_base / c(∞) / c(N) /
     残る判定群 (07-27/28/30) とのプール σ̂ と F、完了条件 4 項目。ベースライン json は書かない
  C  日内の leave-one-out z — 各走行を「同日の他の走行」の平均・sd で測る。|z| ≥ 2 を列挙し、
     `151355` が「他日にもある大きさ」か「群を抜いている」かを見る（§9-7 の「2.6σ の run は他日にもある」の検証）

使い方:  python3 phase_c_nbase_recheck.py [--csv ~/Downloads/data.csv] [--wet-policy default|strict]
"""
import argparse
import csv
import datetime as dt
import glob
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sfagg import stats as sfst                                   # noqa: E402
import phase_c_weather_join as wj                                # noqa: E402

JST = dt.timezone(dt.timedelta(hours=9))
OUTLIER = "0721_151355"
TARGET = 2e-4          # σ_eff の目標 0.02%
CI = 0.90
F_LEVEL = 0.95
COLUMNS = {"sw": ("x_hat_run",), "ne": ("x_hat_run", "x_hat_run_latcorr")}


def load_group(grp):
    """[(run_id, day, mid, {col: x})]。P2 合格のみ。pa は 07-23。"""
    rows = []
    for tag in ("pa", "pb"):
        for path in sorted(glob.glob(f"results/runs/runs_{grp}53_{tag}/*.run.json")):
            run = json.load(open(path))
            if not run.get("p2_verdict"):
                continue
            rid = os.path.basename(path).split(".")[0]
            if tag == "pa":
                rid = "0723_" + rid
            stamps = []
            for r in csv.DictReader(open(path.replace(".run.json", ".passes.csv"))):
                if r["found"] == "True":
                    stamps += [int(r["t_entry_ns"]), int(r["t_exit_ns"])]
            mid = dt.datetime.fromtimestamp((min(stamps) + max(stamps)) / 2e9, tz=JST).replace(tzinfo=None)
            xs = {c: run.get(c) for c in COLUMNS[grp]}
            rows.append(dict(run=rid, day=rid[:4], mid=mid, x=xs))
    return rows


def attach_weather(rows, weather, dry_set):
    for r in rows:
        r["temp"] = wj.temp_at(weather, r["mid"])
        r24, r48 = (wj.rain_before(weather, r["mid"], h) for h in (24, 48))
        since = wj.hours_since_rain(weather, r["mid"])
        r["verdict"], _ = wj.wet_verdict(since, r24, r48)
        r["dry"] = r["verdict"] in dry_set


def temp_coef(rows, col):
    """乾いた走行の run 単位の気温係数 [1/℃]（phase_c_weather_join と同じ式、x を平均で正規化）。"""
    sub = [r for r in rows if r["dry"]]
    t = np.array([r["temp"] for r in sub]); x = np.array([r["x"][col] for r in sub])
    y = (x / x.mean() - 1) * 100
    slope, _ = np.polyfit(t, y, 1)
    return slope / 100.0            # 相対量/℃


def pct(a, b):
    return (a / b - 1) * 100


def se_pct(x):
    return np.std(x, ddof=1) / np.sqrt(len(x)) / np.mean(x) * 100


def table_a(grp, rows):
    print(f"\n=== A. {grp.upper()} 07-21 対 07-23 の日平均差（乾いた走行、P2 合格のみ）")
    print("列               151355  補正    N21 N23   x̄21       x̄23       差 [%]    SE [%]   σ    sd21 [%] sd23 [%]  F=s21²/s23² (臨界)")
    for col in COLUMNS[grp]:
        coef = temp_coef(rows, col)
        for excl in ((False, True) if grp == "ne" else (False,)):
            g21 = [r for r in rows if r["day"] == "0721" and r["dry"] and not (excl and r["run"] == OUTLIER)]
            g23 = [r for r in rows if r["day"] == "0723" and r["dry"]]
            for tcorr in (False, True):
                def val(r):
                    x = r["x"][col]
                    return x * (1 - coef * (r["temp"] - 30)) if tcorr else x
                x21 = np.array([val(r) for r in g21]); x23 = np.array([val(r) for r in g23])
                d = pct(x21.mean(), x23.mean())
                se = math.hypot(se_pct(x21), se_pct(x23))
                f = np.var(x21, ddof=1) / np.var(x23, ddof=1)
                fc = sfst.f_ppf(F_LEVEL, len(x21) - 1, len(x23) - 1)
                sd21 = np.std(x21, ddof=1) / x21.mean() * 100; sd23 = np.std(x23, ddof=1) / x23.mean() * 100
                print(f"{col:16s} {'除く' if excl else '込み':6s} {'30℃' if tcorr else '生値':6s} "
                      f"{len(x21):3d} {len(x23):3d}   {x21.mean():.6f}  {x23.mean():.6f}  {d:+.4f}   {se:.4f}  {d / se:+.1f}σ  "
                      f"{sd21:.4f}   {sd23:.4f}   {f:.2f} ({fc:.2f}){'  ← 分散が違う' if f > fc else ''}")
        if grp == "ne":
            print(f"   （{col} の気温係数 {coef * 1000:+.3f} %/10℃、乾き {sum(r['dry'] for r in rows)} 本）")
        else:
            print(f"   （気温係数 {coef * 1000:+.3f} %/10℃、乾き {sum(r['dry'] for r in rows)} 本）")


def table_b(grp, rows):
    print(f"\n=== B. {grp.upper()} 合流の試算 — 07-21 を 07-23 に足して N_base を上げたとき（生値、雨中込み = sf_sigma_run.py と同じ土俵）")
    for col in COLUMNS[grp]:
        base7 = [r["x"][col] for r in rows if r["day"] == "0723"]
        b21 = [r["x"][col] for r in rows if r["day"] == "0721"]
        cur_all = [r["x"][col] for r in rows if r["day"] not in ("0723",)]
        cur_rest = [r["x"][col] for r in rows if r["day"] not in ("0723", "0721")]
        for label, xb, xc in ((f"現行 N_base=7 / 判定群 {len(cur_all)}", base7, cur_all),
                              (f"合流 N_base={len(base7) + len(b21)} / 判定群 {len(cur_rest)}（07-27/28/30）", base7 + b21, cur_rest)):
            sb = sfst.sigma_run(xb, ci_level=CI); sc = sfst.sigma_run(xc, ci_level=CI)
            sp = sfst.sigma_run_pooled(xb, xc, ci_level=CI, f_level=F_LEVEL)
            nb, n = len(xb), len(xc)
            cn = sfst.c_n(TARGET, n, nb); cinf = sfst.c_inf(TARGET, nb)
            sig = sp.sigma_run_raw
            need = sfst.runs_needed_ci(sig, TARGET, nb, df_extra=max(nb - 1, 0), ci_level=CI)
            print(f"  [{col}] {label}")
            print(f"      x̂_base {sb.x_bar:.6f}  s_base {100 * sb.sigma_run_raw:.4f}%  |  x̄_cur {sc.x_bar:.6f}  s_cur {100 * sc.sigma_run_raw:.4f}%"
                  f"  Δ {100 * (sc.x_bar - sb.x_bar):+.4f}%")
            print(f"      プール σ̂ {100 * sig:.4f}% CI [{100 * sp.ci_lo:.4f}, {100 * sp.ci_hi:.4f}]  F {sp.f_ratio:.2f} (臨界 {sp.f_crit:.2f}) "
                  f"{'OK' if sp.f_ok else '破れ'}  |  c(N) {100 * cn:.4f}%  c(∞) {100 * cinf:.4f}%  "
                  f"必要 N(プール CI) {need if need is not None else '到達限界の外'}")
            ok = (sig <= cn, sp.ci_hi <= cn, sc.ci_hi <= cn, bool(sp.f_ok))
            print("      完了条件 点推定 %s / プール CI %s / 非プール CI %s / 等分散 %s" % tuple("✅" if o else "❌" for o in ok))


def table_c(grp, rows):
    print(f"\n=== C. {grp.upper()} 日内 leave-one-out z（各走行を同日の他の走行の平均・sd で測る。P2 合格のみ、雨中込み）")
    for col in COLUMNS[grp]:
        print(f"  [{col}]  |z| ≥ 2 の走行:")
        zs = []
        for r in rows:
            others = [o["x"][col] for o in rows if o["day"] == r["day"] and o["run"] != r["run"]]
            if len(others) < 3:
                continue
            m, s = np.mean(others), np.std(others, ddof=1)
            z = (r["x"][col] - m) / s
            zs.append((r["run"], z, pct(r["x"][col], m), len(others), r["verdict"]))
        zs.sort(key=lambda t: -abs(t[1]))
        for run, z, d, n, v in zs:
            if abs(z) >= 2:
                print(f"      {run}  z {z:+.1f}  同日他 {n} 本比 {d:+.4f}%  {v}")
        big = [t for t in zs if abs(t[1]) >= 2]
        print(f"      → {len(zs)} 本中 {len(big)} 本。|z| の上位 3: " + ", ".join(f"{t[0]} {t[1]:+.1f}" for t in zs[:3]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default=os.path.expanduser("~/Downloads/data.csv"))
    ap.add_argument("--wet-policy", choices=("default", "strict"), default="default")
    args = ap.parse_args()
    os.chdir(os.path.dirname(os.path.abspath(__file__)))
    weather = wj.load_weather(args.csv)
    dry_set = ("乾",) if args.wet_policy == "strict" else ("乾", "要注意")
    for grp in ("sw", "ne"):
        rows = load_group(grp)
        attach_weather(rows, weather, dry_set)
        wet = [r["run"] for r in rows if not r["dry"]]
        print(f"\n##### {grp.upper()}: P2 合格 {len(rows)} 本、雨中 {len(wet)} 本 {wet}")
        table_a(grp, rows)
        table_b(grp, rows)
        table_c(grp, rows)


if __name__ == "__main__":
    main()
