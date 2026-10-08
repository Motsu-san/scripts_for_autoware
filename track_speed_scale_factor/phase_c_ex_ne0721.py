#!/usr/bin/env python3
"""Phase C-ex: 07-21 NE の再調査（実施記録 §10.1 の 1・2 を見送った理由づくり）。

入力は `runs_ne53_pa/` (07-23 ベースライン) と `runs_ne53_pb/` (判定群) の
passes.csv / trace.csv.gz / ticks.csv.gz。bag は読まない。

出す表:
  A  07-21 NE 8 本の個別値
  B  横位置 (lat_off_med_m) と x̂ の関係 — 乾いた走行のみ、日ごと / プール / 日固定効果
  C  δ 補正の 2 流儀の差 — 端点式 x/(1+δ·Δv/D) と、車輪系列を δ だけ時間シフトして回帰
  D  0721_151355 の超過分の分解
  E  区間値と全走行比 (accepted tick の v_pose/v_wheel) の対応
  F  run.json の併記列 x_hat_run_latcorr (sections.yaml の凍結勾配) での日間差と 151355 の分解 (§12)
図:  ../docs/localization/figures/phase_c_ex_fig{1,2}.png

使い方:  python3 phase_c_ex_ne0721.py [--no-fig] [--runs-suffix SFX]
  --runs-suffix  読む runs ディレクトリの接尾辞。本稿 §2〜§6 の表は δ 補正が端点式だった時点の出力
                 (`runs_ne53_{pa,pb}.bak-delta-endpoint/`) から作ったので、再現するには
                 `--runs-suffix .bak-delta-endpoint` を付ける。省略時は現行の `runs_ne53_{pa,pb}/`
"""
import csv, glob, gzip, json, os, sys
import numpy as np

DELTA_S = 0.0459                       # sections.yaml の δ (凍結値)
WET_NE = {"0728_150842", "0728_154506", "0728_162208"}   # 計画 §2.3/§2.4 の降雨中 3 本
OUTLIER = "0721_151355"
FIGDIR = os.path.join(os.path.dirname(__file__), "..", "docs", "localization", "figures")


def run_id_of(path):
    rid = os.path.basename(path).split(".")[0]
    return ("0723_" + rid) if "/runs_ne53_pa" in path or path.startswith("runs_ne53_pa") else rid


RUNS_SUFFIX = ""
RUNS_DIR = "results/runs"     # .bak-* を読むときは results/_backup


def load_passes():
    rows = []
    for f in (sorted(glob.glob(f"{RUNS_DIR}/runs_ne53_pa{RUNS_SUFFIX}/*.passes.csv"))
              + sorted(glob.glob(f"{RUNS_DIR}/runs_ne53_pb{RUNS_SUFFIX}/*.passes.csv"))):
        for r in csv.DictReader(open(f)):
            if r["section_id"] != "sf_101" or r["found"] != "True":
                continue
            rid = run_id_of(f)
            rows.append(dict(run=rid, day=rid[:4], wet=rid in WET_NE, trace=f.replace(".passes.csv", ".trace.csv.gz"),
                             ticks=f.replace(".passes.csv", ".ticks.csv.gz"),
                             x=float(r["x_hat_regress_arc"]), x_raw=float(r["x_hat_regress_arc_raw"]),
                             x_arc=float(r["x_hat_arc"]), x_chord=float(r["x_hat_chord"]),
                             d_arc=float(r["d_arc_m"]), d_wheel=float(r["d_wheel_m"]),
                             lat=float(r["lat_off_med_m"]), latr=float(r["lat_range_m"]),
                             v_min=float(r["v_min"]), v_entry=float(r["v_entry"]), v_exit=float(r["v_exit"]),
                             dvD=float(r["dv_over_D"]), a_long=float(r["a_long_p90"]),
                             gap=float(r["regress_gap_pct"]), icpt=float(r["regress_intercept_m"]),
                             rms=float(r["regress_resid_rms_m"]), ndt_long=float(r["ndt_long_mean"])))
    return rows


def load_trace(path):
    P, V = [], []
    with gzip.open(path, "rt") as f:
        for r in csv.DictReader(f):
            if r["section_id"] != "sf_101":
                continue
            t = int(r["t_ns"])
            if r["src"] == "pose":
                P.append((t, float(r["x"]), float(r["y"]), float(r["s_along"]), float(r["lat_offset_signed"])))
            elif r["src"] == "vel":
                V.append((t, float(r["v_wheel"])))
    P = np.array(sorted(P)); V = np.array(sorted(V))
    t0 = P[0, 0]
    P[:, 0] = (P[:, 0] - t0) * 1e-9; V[:, 0] = (V[:, 0] - t0) * 1e-9
    return P, V


def regress_with_shift(P, V, delta):
    """車輪系列を δ だけ時間シフト (W_i = ∫v までの t_i+δ) してから OLS。

    pose の物理時刻は stamp−L_pose、それに対応する車輪 stamp は t_pose+δ (δ=L_wheel−L_pose)。
    trace は窓の前後 30 ms しか車輪速を持たないので、被覆外に出る pose は落とす。
    """
    t, arc = P[:, 0], np.concatenate([[0], np.cumsum(np.hypot(np.diff(P[:, 1]), np.diff(P[:, 2])))])
    tv, vw = V[:, 0], V[:, 1]
    cum = np.concatenate([[0], np.cumsum(0.5 * (vw[1:] + vw[:-1]) * np.diff(tv))])
    ok = (t + delta >= tv[0]) & (t + delta <= tv[-1])
    W = np.interp(t[ok] + delta, tv, cum); W -= W[0]
    A = np.column_stack([W, np.ones_like(W)])
    c = np.linalg.lstsq(A, arc[ok] - arc[ok][0], rcond=None)[0]
    Wr = np.interp(t, tv, cum); vi = np.interp(t, tv, vw)
    vslope = np.polyfit(Wr, vi, 1)[0]          # v を W で回帰した勾配 (OLS に整合する Δv/D)
    return float(c[0]), int(ok.sum()), len(t), float(vslope)


def ols(l, x):
    A = np.column_stack([l, np.ones_like(l)])
    c = np.linalg.lstsq(A, x, rcond=None)[0]
    resid = x - A @ c
    se = np.sqrt(np.sum(resid ** 2) / (len(x) - 2) / np.sum((l - l.mean()) ** 2))
    return c[0], c[1], se, np.corrcoef(l, x)[0, 1]


def ols_day_fe(rows):
    days = sorted(set(r["day"] for r in rows))
    x = np.array([r["x"] for r in rows]); l = np.array([r["lat"] for r in rows])
    D = np.array([[1.0 if r["day"] == d else 0.0 for d in days] for r in rows])
    A = np.column_stack([l, D])
    c = np.linalg.lstsq(A, x, rcond=None)[0]
    resid = x - A @ c
    lp = l - D @ np.linalg.lstsq(D, l, rcond=None)[0]
    se = np.sqrt(np.sum(resid ** 2) / (len(x) - A.shape[1]) / np.sum(lp ** 2))
    return c[0], se


def whole_run_ratio(ticks_path):
    R = []
    with gzip.open(ticks_path, "rt") as f:
        for r in csv.DictReader(f):
            if r["accepted"] == "True" and r["v_pose"] and r["v_wheel_win"] and float(r["v_wheel_win"]) > 5:
                R.append(float(r["v_pose"]) / float(r["v_wheel_win"]))
    R = np.array(R)
    return len(R), float(np.median(R)), float(R.mean()), float(R.std() / np.sqrt(len(R)))


def pct(a, b):
    return (a / b - 1) * 100


def main():
    global RUNS_SUFFIX, RUNS_DIR
    os.chdir(os.path.dirname(os.path.abspath(__file__)))   # results/runs/runs_ne53_* は相対パスで読む
    if "--runs-suffix" in sys.argv:
        RUNS_SUFFIX = sys.argv[sys.argv.index("--runs-suffix") + 1]
        if RUNS_SUFFIX:
            RUNS_DIR = "results/_backup"
    print(f"runs: {RUNS_DIR}/runs_ne53_{{pa,pb}}{RUNS_SUFFIX}/")
    rows = load_passes()
    by = {r["run"]: r for r in rows}
    dry = [r for r in rows if not r["wet"]]
    days = ["0721", "0723", "0727", "0728", "0730"]

    print("=== A. 07-21 NE 8 本 (raw, 気温補正なし)")
    print("run          x_reg_arc  x_arc     x_chord   lat_med  lat_rng v_min v_in  v_out dv/D*1e3 a_long gap%   icpt   rms")
    for r in [r for r in rows if r["day"] == "0721"]:
        print("%s  %.6f  %.6f  %.6f  %+.3f  %.3f  %5.2f %5.2f %5.2f %+7.2f  %.3f  %+.4f %+.3f %.3f" % (
            r["run"], r["x"], r["x_arc"], r["x_chord"], r["lat"], r["latr"], r["v_min"], r["v_entry"], r["v_exit"],
            r["dvD"] * 1e3, r["a_long"], r["gap"], r["icpt"], r["rms"]))
    g7 = [r for r in rows if r["day"] == "0721" and r["run"] != OUTLIER]
    m7 = np.mean([r["x"] for r in g7]); sd7 = np.std([r["x"] for r in g7], ddof=1)
    oth = [r for r in dry if r["day"] != "0721"]
    print("07-21 の 151355 以外 7 本: 平均 %.6f, 日内 sd %.4f%%" % (m7, sd7 / m7 * 100))
    print("他 4 日の乾き %d 本の最大 %.6f (%s); 07-21 でそれを超える本: %s" % (
        len(oth), max(r["x"] for r in oth), max(oth, key=lambda r: r["x"])["run"],
        ", ".join(r["run"][5:] for r in rows if r["day"] == "0721" and r["x"] > max(o["x"] for o in oth))))

    print("\n=== B. 横位置 (lat_off_med_m, 左が正) と x̂ — 乾いた走行のみ")
    for d in days:
        g = sorted([r for r in dry if r["day"] == d], key=lambda r: r["lat"])
        l = np.array([r["lat"] for r in g]); x = np.array([r["x"] for r in g])
        print(" %s N=%d r=%+.2f  " % (d, len(g), np.corrcoef(l, x)[0, 1]) +
              "  ".join("%s(%+.2f m: %.5f)" % (r["run"][5:], r["lat"], r["x"]) for r in g))
    dry_ex = [r for r in dry if r["run"] != OUTLIER]
    for label, g in [("乾き全部", dry), ("乾き・151355 除く", dry_ex)]:
        b, a, se, rr = ols(np.array([r["lat"] for r in g]), np.array([r["x"] for r in g]))
        bf, sef = ols_day_fe(g)
        print(" %s: N=%d プール勾配 %+.4f %%/m (SE %.4f, %.1fσ, r=%+.2f) / 日固定効果つき勾配 %+.4f %%/m (SE %.4f, %.1fσ)" % (
            label, len(g), b * 100, se * 100, b / se, rr, bf * 100, sef * 100, bf / sef))
    b_ex = ols(np.array([r["lat"] for r in dry_ex]), np.array([r["x"] for r in dry_ex]))[0]
    print(" 日平均 (乾き・151355 除く), 07-23 比。横位置補正は勾配 %.4f %%/m で lat=0 に引き戻す:" % (b_ex * 100))
    g23 = [r for r in dry_ex if r["day"] == "0723"]
    x23 = np.mean([r["x"] for r in g23]); a23 = np.mean([r["x"] - b_ex * r["lat"] for r in g23])
    sd_within = np.sqrt(np.mean([np.var([r["x"] for r in dry_ex if r["day"] == d], ddof=1) for d in days]))
    print("  日内 sd (5 日プール) %.4f%%" % (sd_within / x23 * 100))
    print("  日    N  lat 平均   raw 07-23 比   横位置補正後 07-23 比   SE")
    for d in days:
        g = [r for r in dry_ex if r["day"] == d]
        xm = np.mean([r["x"] for r in g]); am = np.mean([r["x"] - b_ex * r["lat"] for r in g])
        se = sd_within / x23 * 100 * np.sqrt(1 / len(g) + 1 / len(g23))
        print("  %s  %d  %+.3f m   %+.4f%%       %+.4f%%              ±%.4f%%" % (d, len(g), np.mean([r["lat"] for r in g]), pct(xm, x23), pct(am, a23), se))
    spread_raw = [pct(np.mean([r["x"] for r in dry_ex if r["day"] == d]), x23) for d in days]
    spread_adj = [pct(np.mean([r["x"] - b_ex * r["lat"] for r in dry_ex if r["day"] == d]), a23) for d in days]
    print("  5 日の幅: raw %.4f%% → 補正後 %.4f%%" % (max(spread_raw) - min(spread_raw), max(spread_adj) - min(spread_adj)))

    print("\n=== C. δ 補正の 2 流儀 — passes.csv の x_reg (delta_model_applied の式) vs 車輪系列の時間シフト (δ=%.1f ms)" % (DELTA_S * 1e3))
    print("run          passes x_reg シフト x_reg  差%      使用 pose  v-vs-W 勾配*1e3  端点 Δv/D*1e3")
    shift = {}
    for r in rows:
        P, V = load_trace(r["trace"])
        xs, n_ok, n, vslope = regress_with_shift(P, V, DELTA_S)
        shift[r["run"]] = xs
        flag = "  <== 差 0.02% 超" if abs(pct(xs, r["x"])) > 0.02 else ""
        print("%s  %.6f  %.6f  %+.4f  %2d/%2d  %+7.3f  %+7.3f%s" % (r["run"], r["x"], xs, pct(xs, r["x"]), n_ok, n, vslope * 1e3, r["dvD"] * 1e3, flag))
    diffs = np.array([pct(shift[r["run"]], r["x"]) for r in rows if r["run"] != OUTLIER])
    print("151355 以外 %d 本の差: 平均 %+.4f%%, sd %.4f%%, |最大| %.4f%%" % (len(diffs), diffs.mean(), diffs.std(ddof=1), np.abs(diffs).max()))

    print("\n=== D. 0721_151355 の超過分の分解 (基準 = 07-21 の他 7 本)")
    o = by[OUTLIER]
    lat7 = np.mean([r["lat"] for r in g7])
    step0 = pct(o["x"], m7)
    step1 = pct(shift[OUTLIER], m7)
    lat_adj = b_ex * (o["lat"] - lat7)
    step2 = pct(shift[OUTLIER] - lat_adj, m7)
    sd_pct = sd7 / m7 * 100
    print(" 現行値               %.6f  超過 %+.4f%%  (%.1fσ, σ=日内 sd %.4f%%)" % (o["x"], step0, step0 / sd_pct, sd_pct))
    print(" δ を時間シフトで当てる   %.6f  超過 %+.4f%%  (%.1fσ)   [−%.4f%%]" % (shift[OUTLIER], step1, step1 / sd_pct, step0 - step1))
    print(" さらに横位置を 7 本平均 (%+.3f m) に揃える (%+.3f m × %.4f %%/m)" % (lat7, o["lat"] - lat7, b_ex * 100))
    print("                       %.6f  超過 %+.4f%%  (%.1fσ)   [−%.4f%%]" % (shift[OUTLIER] - lat_adj, step2, step2 / sd_pct, step1 - step2))
    print(" 参考: 140054 (v_min 8.64, lat %+.3f) の現行 %.6f → シフト %.6f, 7 本平均比 %+.4f%%" % (
        by["0721_140054"]["lat"], by["0721_140054"]["x"], shift["0721_140054"], pct(by["0721_140054"]["x"], m7)))

    print("\n=== E. 区間値 x̂ と全走行比 (accepted tick の v_pose / v_wheel_win) — NE")
    W = {}
    for r in rows:
        W[r["run"]] = whole_run_ratio(r["ticks"])
    print(" 日    N  x̂(sf_101) 平均  全走行比 中央値平均  平均値平均")
    for d in days:
        g = [r for r in rows if r["day"] == d]
        print(" %s  %d  %.6f         %.6f         %.6f" % (d, len(g), np.mean([r["x"] for r in g]), np.mean([W[r["run"]][1] for r in g]), np.mean([W[r["run"]][2] for r in g])))
    x = np.array([r["x"] for r in rows]); w = np.array([W[r["run"]][2] for r in rows])
    m = np.array([r["run"] != OUTLIER for r in rows])
    print(" run 単位の相関 r(x̂, 全走行比平均): 全 %d 本 %+.2f / 151355 除く %+.2f。151355 の全走行比: 中央値 %.5f, 平均 %.5f (n=%d, SE %.4f)" % (
        len(x), np.corrcoef(x, w)[0, 1], np.corrcoef(x[m], w[m])[0, 1], W[OUTLIER][1], W[OUTLIER][2], W[OUTLIER][0], W[OUTLIER][3]))

    print("\n=== F. run.json の併記列 x_hat_run_latcorr (sections.yaml の凍結勾配、§12) — 乾き・151355 除く、07-23 比")
    lc = {}
    for f in (sorted(glob.glob(f"{RUNS_DIR}/runs_ne53_pa{RUNS_SUFFIX}/*.run.json")) + sorted(glob.glob(f"{RUNS_DIR}/runs_ne53_pb{RUNS_SUFFIX}/*.run.json"))):
        j = json.load(open(f))
        lc[run_id_of(f)] = (j.get("x_hat_run_latcorr"), (j.get("lateral_correction") or {}).get("spec"))
    if not lc or any(v[0] is None for v in lc.values()):
        print(" run.json に x_hat_run_latcorr が無い (2026-09-16 より前の Stage 2)。sf_aggregate_run.py で再集計すること")
    else:
        spec = next(iter(lc.values()))[1] or {}
        print(" 補正定義:", ", ".join("%s slope %+.4f %%/m ref %+.2f m" % (k, v["slope_per_m"] * 100, v["lat_ref_m"]) for k, v in spec.items()))
        x23l = np.mean([lc[r["run"]][0] for r in g23])
        sd_within_l = np.sqrt(np.mean([np.var([lc[r["run"]][0] for r in dry_ex if r["day"] == d], ddof=1) for d in days]))
        print("  日内 sd (5 日プール): raw %.4f%% → latcorr %.4f%%" % (sd_within / x23 * 100, sd_within_l / x23l * 100))
        print("  日    N  lat 平均   raw 07-23 比   latcorr 07-23 比   日内 sd raw → latcorr")
        sp_raw, sp_lc = [], []
        for d in days:
            g = [r for r in dry_ex if r["day"] == d]
            xm = np.mean([r["x"] for r in g]); lm = np.mean([lc[r["run"]][0] for r in g])
            sp_raw.append(pct(xm, x23)); sp_lc.append(pct(lm, x23l))
            print("  %s  %d  %+.3f m   %+.4f%%       %+.4f%%          %.4f%% → %.4f%%" % (
                d, len(g), np.mean([r["lat"] for r in g]), sp_raw[-1], sp_lc[-1],
                np.std([r["x"] for r in g], ddof=1) / xm * 100, np.std([lc[r["run"]][0] for r in g], ddof=1) / lm * 100))
        print("  5 日の幅: raw %.4f%% → latcorr %.4f%%" % (max(sp_raw) - min(sp_raw), max(sp_lc) - min(sp_lc)))
        m7l = np.mean([lc[r["run"]][0] for r in g7]); sd7l = np.std([lc[r["run"]][0] for r in g7], ddof=1)
        print("  151355: raw %.6f (7 本平均比 %+.4f%%, %.1fσ) → latcorr %.6f (7 本平均比 %+.4f%%, %.1fσ; 7 本の sd %.4f%%)" % (
            o["x"], pct(o["x"], m7), pct(o["x"], m7) / (sd7 / m7 * 100), lc[OUTLIER][0], pct(lc[OUTLIER][0], m7l),
            pct(lc[OUTLIER][0], m7l) / (sd7l / m7l * 100), sd7l / m7l * 100))
        allx = [r["x"] for r in dry_ex]; alll = [lc[r["run"]][0] for r in dry_ex]
        print("  乾き %d 本の全体 sd: raw %.4f%% → latcorr %.4f%%" % (len(dry_ex), np.std(allx, ddof=1) / np.mean(allx) * 100, np.std(alll, ddof=1) / np.mean(alll) * 100))

    if "--no-fig" in sys.argv:
        return
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    os.makedirs(FIGDIR, exist_ok=True)
    # fig1: x̂ vs lat, dry NE, by day
    fig, ax = plt.subplots(figsize=(7.5, 4.8))
    colors = {"0721": "C3", "0723": "C0", "0727": "C2", "0728": "C1", "0730": "C4"}
    for d in days:
        g = [r for r in dry if r["day"] == d]
        ax.scatter([r["lat"] for r in g], [r["x"] for r in g], color=colors[d], label="07-%s (N=%d)" % (d[2:], len(g)), s=40, zorder=3)
    ax.annotate("0721_151355", (o["lat"], o["x"]), textcoords="offset points", xytext=(8, -4), fontsize=8)
    ax.annotate("0721_140054", (by["0721_140054"]["lat"], by["0721_140054"]["x"]), textcoords="offset points", xytext=(8, -4), fontsize=8)
    ll = np.linspace(-0.35, 0.45, 2)
    b, a, se, _ = ols(np.array([r["lat"] for r in dry_ex]), np.array([r["x"] for r in dry_ex]))
    ax.plot(ll, a + b * ll, "k--", lw=1, label="pooled OLS excl. 151355: %+.3f %%/m" % (b * 100))
    ax.set_xlabel("lat_off_med_m in sf_101 (left +)"); ax.set_ylabel("x̂_run (regress_arc, δ-corrected)")
    ax.set_title("NE sf_101, dry runs: x̂ vs lateral position"); ax.grid(alpha=0.3); ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(FIGDIR, "phase_c_ex_fig1_lat_vs_xhat.png"), dpi=130)
    # fig2: profiles of 104752 / 140054 / 151355
    fig, axes = plt.subplots(3, 1, figsize=(7.5, 7.2), sharex=True)
    for rid, c in [("0721_104752", "C0"), ("0721_140054", "C2"), ("0721_151355", "C3")]:
        P, V = load_trace(by[rid]["trace"])
        t, s, lat = P[:, 0], P[:, 3], P[:, 4]
        vw = np.interp(t, V[:, 0], V[:, 1])
        arc = np.concatenate([[0], np.cumsum(np.hypot(np.diff(P[:, 1]), np.diff(P[:, 2])))])
        cum = np.concatenate([[0], np.cumsum(0.5 * (V[1:, 1] + V[:-1, 1]) * np.diff(V[:, 0]))])
        Wd = np.interp(t + DELTA_S, V[:, 0], cum); Wd -= Wd[0]
        resid = arc - m7 * Wd            # 7 本平均のスケールで車輪距離を伸ばした残差
        axes[0].plot(s, vw, color=c, label=rid); axes[1].plot(s, lat, color=c); axes[2].plot(s, resid * 100, color=c)
    axes[0].set_ylabel("wheel speed [m/s]"); axes[1].set_ylabel("lat offset [m] (left +)")
    axes[2].set_ylabel("arc − x̄₇·W(t+δ) [cm]"); axes[2].set_xlabel("s_along in sf_101 [m]")
    axes[0].legend(fontsize=8); [a.grid(alpha=0.3) for a in axes]
    axes[0].set_title("07-21 NE: in-section profiles (x̄₇ = mean of the other 7 runs)")
    fig.tight_layout(); fig.savefig(os.path.join(FIGDIR, "phase_c_ex_fig2_profiles.png"), dpi=130)
    print("\n図: %s" % FIGDIR)


if __name__ == "__main__":
    main()
