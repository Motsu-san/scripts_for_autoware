#!/usr/bin/env python3
"""取得日 1 日ぶんの run.json を Phase C 計画 §4 の QC 観点で一覧する。

  python3 phase_c_day_qc.py 0721          # MMDD
  python3 phase_c_day_qc.py 0721 --tag pb # runs_sw53_<tag> / runs_ne53_<tag>

出すもの: P2 の採否と落ちたゲート、config_fingerprint の一致、δ 検算、
regress_gap の帯内外、pose 間隔、群ごとの平均と SE。
"""
import argparse
import csv
import glob
import json
import os
import statistics as st

BASE = os.path.dirname(os.path.abspath(__file__))

# P2 のゲート（sfagg/aggregate.py と sfagg/pathqc.py に合わせる）。
GATES = [("coverage", "ge", 0.98), ("v_min", "ge", 6.0), ("wz_abs_max", "le", 0.05),
         ("lat_range_m", "le", 3.0), ("lat_off_med_m", "abs", 1.75),
         ("pose_gap_max_s", "le", 0.5), ("vel_gap_max_s", "le", 0.2),
         ("imu_gap_max_s", "le", 0.2)]


def failed_gates(passes_csv):
    """落ちた区間とゲートを (section_id, [gate=value, ...]) で返す。"""
    out = []
    if not os.path.exists(passes_csv):
        return out
    for row in csv.DictReader(open(passes_csv)):
        bad = []
        for name, op, thr in GATES:
            raw = row.get(name)
            if raw in (None, ""):
                continue
            try:
                v = float(raw)
            except ValueError:
                continue
            if (op == "ge" and v < thr) or (op == "le" and v > thr) or (op == "abs" and abs(v) > thr):
                bad.append("%s=%+.3f" % (name, v))
        if bad:
            out.append((row["section_id"], bad))
    return out


def fmt(v, spec, alt="-"):
    return alt if v is None else format(v, spec)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("day", help="MMDD（例 0721）")
    ap.add_argument("--tag", default="pb", help="runs_sw53_<tag> の tag（既定 pb）")
    a = ap.parse_args()

    base = {}
    for g in ("sw", "ne"):
        p = os.path.join(BASE, "results", "baseline", "baseline_%s.json" % g)
        if os.path.exists(p):
            base[g] = json.load(open(p))

    rows = []
    for g in ("sw", "ne"):
        pat = os.path.join(BASE, "results", "runs", "runs_%s53_%s" % (g, a.tag), a.day + "_*.run.json")
        for f in sorted(glob.glob(pat)):
            d = json.load(open(f))
            b = base.get(g, {})
            xb = b.get("x_hat_base")
            x = d["x_hat_run"]
            rows.append(dict(
                g=g.upper(), rid=d["run_id"], p2=d["p2_verdict"], np=d.get("n_passes"),
                cov=d.get("coverage_min"), x=x,
                dpct=((x / xb - 1) * 100 if xb else None),
                gap=d.get("regress_gap"),
                inband=d.get("regress_gap_band", {}).get("inside"),
                fpok=(d.get("config_fingerprint") == b.get("config_fingerprint")),
                repro=d.get("delta_qc", {}).get("reproduces_x_hat_run"),
                posegap=d.get("pose_gap_max_over_sections"),
                vmin=d.get("v_min_over_sections"),
                fails=failed_gates(f.replace(".run.json", ".passes.csv")),
            ))

    if not rows:
        print("(%s の run.json はまだありません)" % a.day)
        return

    hdr = ("群  run_id        P2   pass cov    x̂_run      Δvs base    "
           "regress_gap  帯内 fp     δ検算 pose_gap v_min")
    print(hdr)
    print("-" * 104)
    for r in rows:
        print("%-4s%-14s%-5s%-5s%-7s%-11s%-12s%-13s%-5s%-7s%-6s%-9s%s" % (
            r["g"], r["rid"], "OK" if r["p2"] else "NG", str(r["np"]),
            fmt(r["cov"], ".3f"), format(r["x"], ".6f"),
            fmt(r["dpct"], "+.4f") + ("%" if r["dpct"] is not None else ""),
            fmt(r["gap"], "+.4f") + ("%" if r["gap"] is not None else ""),
            "内" if r["inband"] else ("外" if r["inband"] is not None else "-"),
            "一致" if r["fpok"] else "不一致",
            "OK" if r["repro"] else ("NG" if r["repro"] is not None else "-"),
            fmt(r["posegap"], ".3f"), fmt(r["vmin"], ".2f")))

    rej = [r for r in rows if not r["p2"]]
    if rej:
        print("\n=== P2 棄却の内訳 ===")
        for r in rej:
            detail = " | ".join("%s: %s" % (s, ", ".join(v)) for s, v in r["fails"]) or "(passes.csv なし)"
            print("  %-4s %-14s %s" % (r["g"], r["rid"], detail))

    print()
    for g in ("SW", "NE"):
        xs = [r["x"] for r in rows if r["g"] == g and r["p2"]]
        n_all = sum(1 for r in rows if r["g"] == g)
        if not xs:
            print("%s  P2合格 0/%d" % (g, n_all))
            continue
        m = sum(xs) / len(xs)
        if len(xs) > 1:
            sd = st.stdev(xs) * 100
            print("%s  P2合格 %d/%d  平均 x̂=%.6f  sd=%.4f%%  SE=%.4f%%"
                  % (g, len(xs), n_all, m, sd, sd / len(xs) ** 0.5))
        else:
            print("%s  P2合格 1/%d  x̂=%.6f" % (g, n_all, m))


if __name__ == "__main__":
    main()
