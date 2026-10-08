#!/usr/bin/env python3
"""C-ex §14.4 (c) / §16: sf_101 の横位置依存 (+0.116 %/m) は区間固有か、NE 側の地図全体か。

入力は `runs_ne53_latscan_{pa,pb}/*.passes.csv`（`phase_c_latscan_sections_ne.yaml` を
`sf_extract_run.py` に通したもの。本番の `runs_ne53_{pa,pb}/` は触らない）と、表 E のために
`runs_sw53_{pa,pb}/*.passes.csv`。区間ごとに、乾いた走行で P2 相当のゲート（coverage ≥ 0.98、
v_min ≥ 6、wz ≤ 0.05、lat_range ≤ 3 m、|lat_med| ≤ 2.5 m）を通る通過だけを使う。

  表 A  x̂ (x_hat_regress_arc) の横位置 (lat_off_med_m) への回帰: プール OLS と日固定効果つき OLS、
        sf_101 との横位置・日内残差の相関
  表 B  走行レベルの混同の検査: 他区間の x̂ を sf_101 の横位置で説明できるか、
        自区間の横位置と sf_101 の横位置を同時に入れた回帰
  表 C  日別 r(x̂, lat)
  表 D  07-28 雨中 3 本 − 乾き（区間ごと。車輪側なら全区間で同じ）
  表 E  区間ごとの日効果（乾き・07-23 比）を NE 他区間・SW 2 区間と並べる

使い方:  python3 phase_c_lat_slope_by_section.py [--json OUT] [--fig OUT.png]
"""
import csv, glob, json, os, sys
import numpy as np

WET_NE = {"0728_150842", "0728_154506", "0728_162208"}
WET_SW = {"0728_150229", "0728_153028", "0728_161354"}
OUTLIER = "0721_151355"
DAYS = ["0721", "0723", "0727", "0728", "0730"]
GATES = dict(min_coverage=0.98, min_speed=6.0, max_wz=0.05, max_lat_range_m=3.0, max_lat_offset_m=2.5)
REF = "sf_101"
# ルート順（0723_114350 の t_entry 順）。*_slow は v_min < 6 で表に出ない
ROUTE_ORDER = ["ne_l83_slow", "ne_l87", "ne_l95", "ne_l42", "ne_l45x155", "sf_101", "ne_l52", "ne_l1508",
               "ne_l1523_slow", "ne_l175965_slow"]
INDEPENDENT = ["ne_l87", "ne_l95", "ne_l42", "ne_l52", "ne_l1508"]   # sf_101 と重ならない NE 区間


def fl(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return float("nan")


def gate_ok(r):
    return (r["cov"] >= GATES["min_coverage"] and r["vmin"] >= GATES["min_speed"]
            and r["wz"] <= GATES["max_wz"] and r["latrng"] <= GATES["max_lat_range_m"]
            and abs(r["lat"]) <= GATES["max_lat_offset_m"])


def load(prefix, wet):
    """{section: {run: row}}。found == True の pass_idx 0（1 走行 1 通過のルート）。"""
    out, meta = {}, {}
    for tag in ("pa", "pb"):
        for f in sorted(glob.glob(f"{prefix}_{tag}/*.passes.csv")):
            rid = os.path.basename(f).split(".")[0]
            if tag == "pa":
                rid = "0723_" + rid
            for r in csv.DictReader(open(f)):
                if r["found"] != "True" or r["pass_idx"] != "0":
                    continue
                sec = r["section_id"]
                meta.setdefault(sec, dict(length_m=fl(r["length_m"])))
                out.setdefault(sec, {})[rid] = dict(
                    run=rid, day=rid[:4], wet=rid in wet,
                    lat=fl(r["lat_off_med_m"]), x=fl(r["x_hat_regress_arc"]),
                    cov=fl(r["coverage"]), vmin=fl(r["v_min"]), wz=fl(r["wz_abs_max"]),
                    latrng=fl(r["lat_range_m"]))
    return out, meta


def ols(l, x):
    l = np.asarray(l); x = np.asarray(x)
    A = np.c_[l, np.ones_like(l)]
    beta, *_ = np.linalg.lstsq(A, x, rcond=None)
    resid = x - A @ beta
    dof = len(l) - 2
    if dof <= 0 or np.sum((l - l.mean()) ** 2) == 0:
        return float("nan"), float("nan"), float("nan")
    se = np.sqrt((resid @ resid) / dof / np.sum((l - l.mean()) ** 2))
    return float(beta[0]), float(se), float(np.corrcoef(l, x)[0, 1])


def ols_fe(rows, keys=("lat",), y="x"):
    """日固定効果つき OLS。戻り: [(slope, se)] (keys 順), 残差 dict, 日内 sd raw, 日内 sd 残差。"""
    days = sorted({r["day"] for r in rows})
    Y = np.array([r[y] for r in rows])
    X = np.array([[r[k] for k in keys] for r in rows])
    D = np.array([[1.0 if r["day"] == d else 0.0 for d in days] for r in rows])
    A = np.c_[X, D]
    beta, *_ = np.linalg.lstsq(A, Y, rcond=None)
    resid = Y - A @ beta
    n, p = A.shape
    if n - p <= 0:
        return [(float("nan"), float("nan"))] * len(keys), {}, float("nan"), float("nan")
    cov = (resid @ resid) / (n - p) * np.linalg.pinv(A.T @ A)
    yr = Y - D @ np.linalg.lstsq(D, Y, rcond=None)[0]
    sd_raw = float(np.sqrt((yr @ yr) / (n - len(days))))
    sd_res = float(np.sqrt((resid @ resid) / (n - p)))
    return [(float(beta[i]), float(np.sqrt(cov[i, i]))) for i in range(len(keys))], \
        {r["run"]: float(e) for r, e in zip(rows, resid)}, sd_raw, sd_res


def within_day_resid(rows, key):
    days = sorted({r["day"] for r in rows})
    v = np.array([r[key] for r in rows])
    D = np.array([[1.0 if r["day"] == d else 0.0 for d in days] for r in rows])
    return {r["run"]: float(e) for r, e in zip(rows, v - D @ np.linalg.lstsq(D, v, rcond=None)[0])}


def corr_dict(a, b):
    ks = sorted(set(a) & set(b))
    if len(ks) < 4:
        return float("nan"), len(ks)
    return float(np.corrcoef([a[k] for k in ks], [b[k] for k in ks])[0, 1]), len(ks)


def day_effects(runs, ref_day="0723"):
    """{day: (mean − mean_ref [%], se [%], n)}。runs は {run: x}。"""
    b = [v for k, v in runs.items() if k.startswith(ref_day)]
    out = {}
    for d in DAYS:
        if d == ref_day:
            continue
        g = [v for k, v in runs.items() if k.startswith(d)]
        if len(g) >= 2 and len(b) >= 2:
            se = np.hypot(np.std(g, ddof=1) / np.sqrt(len(g)), np.std(b, ddof=1) / np.sqrt(len(b)))
            out[d] = ((np.mean(g) - np.mean(b)) * 100, se * 100, len(g))
    return out


def weighted(effs, names):
    """区間ごとの日効果を 1/SE² で加重平均。戻り {day: (mean, se, chi2/dof, k)}。"""
    out = {}
    for d in DAYS:
        v = [(effs[n][d][0], effs[n][d][1]) for n in names if d in effs.get(n, {})]
        if len(v) < 2:
            continue
        w = np.array([1 / s ** 2 for _, s in v]); m = np.array([x for x, _ in v])
        mu = float(np.sum(w * m) / w.sum())
        out[d] = (mu, float(1 / np.sqrt(w.sum())), float(np.sum(w * (m - mu) ** 2) / (len(v) - 1)), len(v))
    return out


def main():
    os.chdir(os.path.dirname(os.path.abspath(__file__)))
    data, meta = load("results/runs/runs_ne53_latscan", WET_NE)
    secs = [s for s in ROUTE_ORDER if s in data] + [s for s in data if s not in ROUTE_ORDER]
    dry = {s: {k: r for k, r in v.items() if not r["wet"] and gate_ok(r)} for s, v in data.items()}
    dry_x = {s: {k: r for k, r in v.items() if k != OUTLIER} for s, v in dry.items()}   # 151355 除く
    ref_rows = list(dry_x[REF].values())
    ref_lat = {k: r["lat"] for k, r in data[REF].items()}
    ref_x_resid = within_day_resid(ref_rows, "x")
    ref_lat_resid = within_day_resid(ref_rows, "lat")

    print(f"runs: {sum(len(v) for v in data.values())} passes / {len(data)} sections   gates {GATES}")
    print("乾いた走行・P2 相当ゲート通過・0721_151355 除く（'+o' は 151355 込み）\n")
    out = dict(gates=GATES, wet_ne=sorted(WET_NE), wet_sw=sorted(WET_SW), outlier=OUTLIER, route_order=secs, sections={})

    # ---- 表 A -----------------------------------------------------------
    print("=== 表 A: 区間ごとの x̂ 対 横位置の勾配 [%/m]（ルート順） ===")
    print("%-16s %4s %3s %-15s %8s %7s | %-24s %-24s | %-9s %-9s | %-22s | %-13s %-16s"
          % ("section", "L", "N", "N/day(21,23,27,28,30)", "lat_mean", "lat_sd", "pool slope (σ)", "day-FE slope (σ)",
             "sd_w raw", "sd_w res", "day-FE slope +o (σ)", "r(lat,lat101)", "r(x̂res,x̂res101)"))
    for sec in secs:
        rows_all = list(dry[sec].values()); rows = list(dry_x[sec].values())
        nday = [sum(1 for r in rows if r["day"] == d) for d in DAYS]
        rej = sorted(k for k, r in data[sec].items() if not r["wet"] and not gate_ok(r))
        if len(rows) < 6:
            print("%-16s %4.0f %3d %-15s  (通過が足りない。乾きでゲート不通過 %d 本)" % (sec, meta[sec]["length_m"], len(rows), str(nday), len(rej)))
            out["sections"][sec] = dict(length_m=meta[sec]["length_m"], n=len(rows), rejected_dry=rej)
            continue
        l = [r["lat"] for r in rows]; x = [r["x"] for r in rows]
        ps, pse, pr = ols(l, x)
        [(fs, fse)], resid, sdw_raw, sdw_res = ols_fe(rows)
        [(fso, fseo)], *_ = ols_fe(rows_all) if len(rows_all) > len(rows) else ([(fs, fse)], None, None, None)
        r_lat, n1 = corr_dict(within_day_resid(rows, "lat"), ref_lat_resid)
        r_x, n2 = corr_dict(within_day_resid(rows, "x"), ref_x_resid)
        print("%-16s %4.0f %3d %-15s %+8.3f %7.3f | %+7.4f ± %.4f (%+4.1f) | %+7.4f ± %.4f (%+4.1f) | %8.4f%% %8.4f%% | %+7.4f ± %.4f (%+4.1f) | %+6.2f (%2d)   %+6.2f (%2d)"
              % (sec, meta[sec]["length_m"], len(rows), str(nday), np.mean(l), np.std(l, ddof=1),
                 ps * 100, pse * 100, ps / pse, fs * 100, fse * 100, fs / fse, sdw_raw * 100, sdw_res * 100,
                 fso * 100, fseo * 100, fso / fseo, r_lat, n1, r_x, n2))
        # 日抜き・高レバレッジ抜き
        lodo = {}
        for d in sorted({r["day"] for r in rows}):
            sub = [r for r in rows if r["day"] != d]
            [(s_, se_)], *_ = ols_fe(sub); lodo[d] = (s_ * 100, se_ * 100)
        dm = {d: np.mean([r["lat"] for r in rows if r["day"] == d]) for d in {r["day"] for r in rows}}
        lev = sorted(rows, key=lambda r: -abs(r["lat"] - dm[r["day"]]))
        [(hs, hse)], *_ = ols_fe(lev[3:])
        by_day = {}
        for d in DAYS:
            g = [r for r in rows if r["day"] == d]
            if len(g) >= 3:
                s_, se_, r_ = ols([r["lat"] for r in g], [r["x"] for r in g])
                by_day[d] = dict(n=len(g), r=r_, slope_pct_per_m=s_ * 100, se=se_ * 100,
                                 lat_mean=float(np.mean([r["lat"] for r in g])), x_mean=float(np.mean([r["x"] for r in g])))
        out["sections"][sec] = dict(
            length_m=meta[sec]["length_m"], n=len(rows), n_by_day=dict(zip(DAYS, nday)), rejected_dry=rej,
            lat_mean=float(np.mean(l)), lat_sd=float(np.std(l, ddof=1)),
            pooled=dict(slope_pct_per_m=ps * 100, se=pse * 100, r=pr),
            day_fe=dict(slope_pct_per_m=fs * 100, se=fse * 100, sd_within_raw_pct=sdw_raw * 100, sd_within_resid_pct=sdw_res * 100),
            day_fe_with_outlier=dict(slope_pct_per_m=fso * 100, se=fseo * 100, n=len(rows_all)),
            leave_one_day_out={d: dict(slope_pct_per_m=v[0], se=v[1]) for d, v in lodo.items()},
            drop_3_high_leverage=dict(slope_pct_per_m=hs * 100, se=hse * 100, dropped=[r["run"] for r in lev[:3]]),
            r_lat_within_day_vs_sf101=dict(r=r_lat, n=n1), r_xresid_within_day_vs_sf101=dict(r=r_x, n=n2),
            by_day=by_day,
            runs={r["run"]: dict(lat=r["lat"], x=r["x"], vmin=r["vmin"]) for r in rows_all})

    good = [s for s in secs if "day_fe" in out["sections"][s]]
    print("\n  日抜き (leave-one-day-out) の day-FE 勾配 [%/m] と、日平均から遠い 3 本を抜いた勾配:")
    for sec in good:
        v = out["sections"][sec]
        print("  %-16s " % sec + " ".join("-%s %+.3f±%.3f" % (d[2:], w["slope_pct_per_m"], w["se"]) for d, w in v["leave_one_day_out"].items())
              + "   drop3 %+.3f±%.3f" % (v["drop_3_high_leverage"]["slope_pct_per_m"], v["drop_3_high_leverage"]["se"]))

    # ---- 表 B -----------------------------------------------------------
    print("\n=== 表 B: 走行レベルの混同の検査（日固定効果つき） [%/m] ===")
    print("  (1) 他区間の x̂ ~ lat_101      (2) 自区間 x̂ ~ lat_自区間 + lat_101")
    for sec in good:
        rows = [dict(r, lat101=ref_lat[r["run"]]) for r in dry_x[sec].values() if r["run"] in ref_lat]
        [(c1, c1se)], *_ = ols_fe(rows, keys=("lat101",))
        [(a, ase), (b, bse)], *_ = ols_fe(rows, keys=("lat", "lat101"))
        out["sections"][sec]["x_on_lat101_day_fe"] = dict(slope_pct_per_m=c1 * 100, se=c1se * 100)
        out["sections"][sec]["x_on_lat_and_lat101_day_fe"] = dict(own=dict(slope_pct_per_m=a * 100, se=ase * 100),
                                                                lat101=dict(slope_pct_per_m=b * 100, se=bse * 100))
        print("  %-16s (1) %+7.4f ± %.4f (%+4.1fσ)   (2) own %+7.4f ± %.4f (%+4.1fσ)  lat101 %+7.4f ± %.4f (%+4.1fσ)"
              % (sec, c1 * 100, c1se * 100, c1 / c1se, a * 100, ase * 100, a / ase, b * 100, bse * 100, b / bse))

    # ---- 表 C -----------------------------------------------------------
    print("\n=== 表 C: 日別 r(x̂, lat)（N ≥ 3 の日） ===")
    for sec in good:
        print("  %-16s " % sec + " | ".join("%s %+.2f (N=%d, lat %+.2f)" % (d, b["r"], b["n"], b["lat_mean"]) for d, b in out["sections"][sec]["by_day"].items()))

    # ---- 表 D -----------------------------------------------------------
    print("\n=== 表 D: 07-28 雨中 3 本 − 07-28 乾き（区間ごと、ゲート通過のみ） [%] ===")
    out["wet_shift"] = {}
    for sec in good:
        p = {k: r for k, r in data[sec].items() if gate_ok(r)}
        wet = [r["x"] for k, r in p.items() if r["wet"]]
        d28 = [r["x"] for k, r in p.items() if k.startswith("0728") and not r["wet"]]
        if len(wet) >= 2 and len(d28) >= 2:
            dlt = (np.mean(wet) - np.mean(d28)) * 100
            se = np.hypot(np.std(wet, ddof=1) / np.sqrt(len(wet)), np.std(d28, ddof=1) / np.sqrt(len(d28))) * 100
            out["wet_shift"][sec] = dict(delta_pct=dlt, se=se, n_wet=len(wet), n_dry=len(d28))
            print("  %-16s wet %d / dry %d   Δ %+.3f%% ± %.3f" % (sec, len(wet), len(d28), dlt, se))
        else:
            print("  %-16s wet %d / dry %d   (足りない)" % (sec, len(wet), len(d28)))

    # ---- 表 E -----------------------------------------------------------
    print("\n=== 表 E: 区間ごとの日効果（乾き・07-23 比・NE は 151355 除く） [%] ===")
    effs = {sec: day_effects({k: r["x"] for k, r in dry_x[sec].items()}) for sec in good}
    sw_data, _ = load("results/runs/runs_sw53", WET_SW)
    for sec in ("sf_044", "sf_102"):
        if sec in sw_data:
            effs["SW " + sec] = day_effects({k: r["x"] for k, r in sw_data[sec].items() if not r["wet"] and gate_ok(r)})
    days4 = [d for d in DAYS if d != "0723"]
    for name, e in effs.items():
        print("  %-12s " % name + " | ".join("%s %+.3f±%.3f(%d)" % (d, *e[d]) if d in e else "%s      -     " % d for d in days4))
    agg = {"NE 他 5 区間": weighted(effs, INDEPENDENT),
           "NE 他 4 区間 (l52 除く)": weighted(effs, [s for s in INDEPENDENT if s != "ne_l52"]),
           "SW 2 区間": weighted(effs, ["SW sf_044", "SW sf_102"])}
    print("  加重平均 (1/SE²):")
    for name, e in agg.items():
        print("  %-24s " % name + " | ".join("%s %+.3f±%.3f (χ²/dof %.1f, k=%d)" % (d, *e[d]) for d in days4 if d in e))
    out["day_effects"] = {n: {d: dict(delta_pct=v[0], se=v[1], n=v[2]) for d, v in e.items()} for n, e in effs.items()}
    out["day_effects_weighted"] = {n: {d: dict(delta_pct=v[0], se=v[1], chi2_dof=v[2], k=v[3]) for d, v in e.items()} for n, e in agg.items()}

    if "--json" in sys.argv:
        p = sys.argv[sys.argv.index("--json") + 1]
        json.dump(out, open(p, "w"), indent=1, ensure_ascii=False)
        print(f"\nwrote {p}")
    if "--fig" in sys.argv:
        make_fig(out, dry_x, effs, agg, good, sys.argv[sys.argv.index("--fig") + 1])


def make_fig(out, dry_x, effs, agg, good, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    avail = {f.name for f in font_manager.fontManager.ttflist}
    for cand in ("Noto Sans CJK JP", "IPAexGothic", "IPAGothic", "Droid Sans Fallback"):
        if cand in avail:
            plt.rcParams["font.family"] = cand; break
    good = [s for s in good if out["sections"][s]["n"] >= 15]   # *_slow (N ≤ 8) は図に載せない
    C = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100"]    # 07-21 / 07-27 / 07-28 / 07-30
    INK, MUTED, GRID = "#1f1f1f", "#6b6b6b", "#e6e6e6"
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.6), gridspec_kw=dict(width_ratios=[1.15, 1, 1.15]))
    for ax in axes:
        ax.spines[["top", "right"]].set_visible(False)
        ax.spines[["left", "bottom"]].set_color(MUTED); ax.tick_params(colors=MUTED, labelsize=8.5)
        ax.yaxis.grid(True, color=GRID, lw=0.6); ax.set_axisbelow(True)
    # (a) slope per section along the route
    ax = axes[0]
    xs = np.arange(len(good))
    sl = [out["sections"][s]["day_fe"]["slope_pct_per_m"] for s in good]
    se = [out["sections"][s]["day_fe"]["se"] for s in good]
    ax.axhline(0, color=MUTED, lw=0.8)
    ax.errorbar(xs, sl, yerr=se, fmt="o", ms=6, color=C[0], ecolor=C[0], elinewidth=1.4, capsize=3)
    i101 = good.index("sf_101")
    ax.plot([xs[i101]], [sl[i101]], "o", ms=11, mfc="none", mec=INK, mew=1.2)
    for x_, s_, e_, name in zip(xs, sl, se, good):
        ax.annotate("%+.3f" % s_, (x_, s_ + e_), textcoords="offset points", xytext=(0, 5), ha="center", fontsize=7.5, color=INK)
    ax.set_xticks(xs); ax.set_xticklabels([s.replace("ne_", "") for s in good], rotation=30, ha="right")
    ax.set_ylabel(r"$\hat{x}$ の横位置勾配 [%/m]（日固定効果つき OLS ± SE）", fontsize=8.5, color=INK)
    ax.set_title("(a) 区間ごとの横位置勾配（ルート順、乾き、151355 除く）", fontsize=9.5, color=INK, loc="left")
    # (b) within-day residual scatter for sf_101 and ne_l52
    ax = axes[1]
    for sec, col, mk in (("sf_101", C[0], "o"), ("ne_l52", C[1], "s")):
        rows = list(dry_x[sec].values())
        lr = within_day_resid(rows, "lat"); xr = within_day_resid(rows, "x")
        ks = sorted(lr)
        L = np.array([lr[k] for k in ks]); X = np.array([xr[k] for k in ks]) * 100
        ax.scatter(L, X, s=28, color=col, marker=mk, alpha=0.85, edgecolors="white", linewidths=0.6,
                   label="%s（%+.3f %%/m）" % (sec.replace("ne_", ""), out["sections"][sec]["day_fe"]["slope_pct_per_m"]))
        b = out["sections"][sec]["day_fe"]["slope_pct_per_m"]
        g = np.linspace(L.min(), L.max(), 2); ax.plot(g, b * g, color=col, lw=1.6)
    ax.axhline(0, color=MUTED, lw=0.8); ax.axvline(0, color=MUTED, lw=0.8)
    ax.set_xlabel("横位置の日内偏差 [m]（左が正）", fontsize=8.5, color=INK)
    ax.set_ylabel(r"$\hat{x}$ の日内偏差 [%]", fontsize=8.5, color=INK)
    ax.legend(fontsize=8, frameon=False, loc="upper right")
    ax.set_title("(b) 隣り合う 2 区間で符号が逆", fontsize=9.5, color=INK, loc="left")
    # (c) day effects per section
    ax = axes[2]
    names = good + ["SW sf_044", "SW sf_102"]
    xs = np.arange(len(names))
    for j, (d, mk) in enumerate(zip(["0721", "0727", "0728", "0730"], ["o", "^", "s", "D"])):
        y = [effs[n][d][0] if d in effs.get(n, {}) else np.nan for n in names]
        e = [effs[n][d][1] if d in effs.get(n, {}) else np.nan for n in names]
        ax.errorbar(xs + (j - 1.5) * 0.14, y, yerr=e, fmt=mk, ms=5, color=C[j], ecolor=C[j], elinewidth=1, capsize=2,
                    label="%s-%s" % (d[:2], d[2:]))
    ax.axhline(0, color=MUTED, lw=0.8)
    ax.axvline(len(good) - 0.5, color=GRID, lw=1)
    ax.set_xticks(xs); ax.set_xticklabels([n.replace("ne_", "") for n in names], rotation=30, ha="right")
    ax.set_ylabel("日平均 − 07-23 [%]（乾き）", fontsize=8.5, color=INK)
    ax.legend(fontsize=8, frameon=False, ncol=4, loc="lower left")
    ax.set_title("(c) 区間ごとの日効果 — sf_101 だけ 07-28 / 07-30 が下がらない", fontsize=9.5, color=INK, loc="left")
    fig.suptitle("NE ルート上の別区間で見た横位置勾配と日効果（Stage 1 再抽出、乾き、P2 相当ゲート）", fontsize=10.5, color=INK, x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(path, dpi=140)
    print(f"wrote {path}")


if __name__ == "__main__":
    main()
