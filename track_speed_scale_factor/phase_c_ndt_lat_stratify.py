#!/usr/bin/env python3
"""Phase C-ex §9-4: NE `sf_101` 通過時の NDT 診断値を横位置で層別する。

問い: `sf_101` の x̂ が横位置に依存する（C-ex §5、+0.12 %/m）のは、NDT の登録が横位置で変わるからか。
      そうなら通過時の transform_probability / NVTL / 反復回数 / initial_to_result 距離 / 振動数が横位置で動くはず。

入力: `runs_ne53_{pa,pb}/` の meta.json（2 段目 bag のパス）・passes.csv（区間の時刻窓・横位置・x̂）・trace.csv.gz（pose ごとの NDT 補正量）。
      NDT の診断値は 2 段目 bag の `/diagnostics`（`ndt_scan_matcher: scan_matching_status`）から、
      `topic_time_stamp` が区間 [t_entry, t_exit] に入るものを取る（1 本あたり 70〜80 サンプル）。
      1 段目 bag は点群しか持たないので、NDT の診断は 1 段目 bag を再生した 2 段目 bag にしか無い。

出すもの:
  1. run ごとの表（横位置順）と CSV
  2. 乾いた走行の横位置 3 層（右 lat ≤ −0.05 / 中央 / 左 lat ≥ +0.20）ごとの平均 ± SE
  3. 各診断値の横位置との相関（プール r と日固定効果つき勾配）、および x̂ との相関（横位置を除いた偏相関）
  4. 図 phase_c_ex_fig3_ndt_vs_lat.png（6 面: 診断値 対 横位置、日別色、雨中は白抜き）

使い方:  python3 phase_c_ndt_lat_stratify.py [--no-fig] [--csv OUT.csv]
"""
import csv, glob, gzip, json, os, sys
import numpy as np

WET_NE = {"0728_150842", "0728_154506", "0728_162208"}
OUTLIER = "0721_151355"
DAYS = ["0721", "0723", "0727", "0728", "0730"]
SEC = "sf_101"
FIGDIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "docs", "localization", "figures")
STATUS = "ndt_scan_matcher: scan_matching_status"
KEYS = ["transform_probability", "nearest_voxel_transformation_likelihood", "iteration_num",
        "distance_initial_to_result", "local_optimal_solution_oscillation_num", "execution_time",
        "sensor_points_max_distance", "sensor_points_delay_time_sec"]


def run_list():
    out = []
    for tag in ("pa", "pb"):
        for meta in sorted(glob.glob(f"results/runs/runs_ne53_{tag}/*.meta.json")):
            rid = os.path.basename(meta).split(".")[0]
            rid = ("0723_" + rid) if tag == "pa" else rid
            out.append((rid, meta))
    return out


def load_pass(meta_path):
    for r in csv.DictReader(open(meta_path.replace(".meta.json", ".passes.csv"))):
        if r["section_id"] == SEC and r["found"] == "True":
            return r
    return None


def load_trace_ndt(meta_path):
    """区間内の (s_along, ndt_long, ndt_lat, lat_offset) を pose 時刻で結合して返す。"""
    pose, ndt = {}, {}
    with gzip.open(meta_path.replace(".meta.json", ".trace.csv.gz"), "rt") as f:
        for r in csv.DictReader(f):
            if r["section_id"] != SEC:
                continue
            if r["src"] == "pose" and r["s_along"]:
                pose[r["t_ns"]] = (float(r["s_along"]), float(r["lat_offset_signed"]))
            elif r["src"] == "ndt" and r["ndt_long"]:
                ndt[r["t_ns"]] = (float(r["ndt_long"]), float(r["ndt_lat"]))
    rows = [(pose[t][0], ndt[t][0], ndt[t][1], pose[t][1]) for t in pose if t in ndt]
    return np.array(sorted(rows)) if rows else np.zeros((0, 4))


def read_diag(bag_path, t0, t1):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from diagnostic_msgs.msg import DiagnosticArray
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    rd.set_filter(rosbag2_py.StorageFilter(topics=["/diagnostics"]))
    out = {k: [] for k in KEYS}
    while rd.has_next():
        _, data, t = rd.read_next()
        if t < t0 - 1_000_000_000 or t > t1 + 2_000_000_000:   # 受信は stamp より ~0.2 s 遅れる
            continue
        msg = deserialize_message(data, DiagnosticArray)
        for s in msg.status:
            if s.name != STATUS:
                continue
            kv = {v.key: v.value for v in s.values}
            ts = int(kv.get("topic_time_stamp", "0"))
            if not (t0 <= ts <= t1):
                continue
            for k in KEYS:
                if k in kv:
                    out[k].append(float(kv[k]))
    return {k: np.array(v) for k, v in out.items()}


def ols(l, x):
    A = np.c_[l, np.ones_like(l)]
    beta, *_ = np.linalg.lstsq(A, x, rcond=None)
    resid = x - A @ beta
    se = np.sqrt((resid @ resid) / (len(l) - 2) / np.sum((l - l.mean()) ** 2))
    return beta[0], se, np.corrcoef(l, x)[0, 1]


def ols_fe(l, x, day):
    days = sorted(set(day))
    A = np.c_[l, np.array([[1.0 if d == dd else 0.0 for dd in days] for d in day])]
    beta, *_ = np.linalg.lstsq(A, x, rcond=None)
    resid = x - A @ beta; n, p = A.shape
    cov = (resid @ resid) / (n - p) * np.linalg.inv(A.T @ A)
    return beta[0], np.sqrt(cov[0, 0])


def partial_t(y, x, z):
    """y を z で説明した残差と x を z で説明した残差の相関（偏相関）と t 値。"""
    Z = np.c_[z, np.ones_like(z)]
    ry = y - Z @ np.linalg.lstsq(Z, y, rcond=None)[0]
    rx = x - Z @ np.linalg.lstsq(Z, x, rcond=None)[0]
    r = np.corrcoef(rx, ry)[0, 1]
    n = len(y) - 3
    return r, r * np.sqrt(n / (1 - r * r))


def main():
    os.chdir(os.path.dirname(os.path.abspath(__file__)))
    csv_out = sys.argv[sys.argv.index("--csv") + 1] if "--csv" in sys.argv else "results/analysis/phase_c/phase_c_ndt_lat_ne_20260916.csv"
    rows = []
    for rid, meta in run_list():
        p = load_pass(meta)
        if p is None:
            print("skip (sf_101 not found):", rid); continue
        m = json.load(open(meta))
        bag = m["bags"]["bags"][0]["path"]
        t0, t1 = int(p["t_entry_ns"]), int(p["t_exit_ns"])
        d = read_diag(bag, t0, t1)
        tr = load_trace_ndt(meta)
        n_tr = len(tr)
        slope_long = np.polyfit(tr[:, 0], tr[:, 1], 1)[0] if n_tr >= 3 else np.nan
        row = dict(run=rid, day=rid[:4], wet=rid in WET_NE, lat=float(p["lat_off_med_m"]), lat_range=float(p["lat_range_m"]),
                   x=float(p["x_hat_regress_arc"]), v_min=float(p["v_min"]), n_diag=len(d["transform_probability"]),
                   tp_med=np.median(d["transform_probability"]), tp_min=d["transform_probability"].min(),
                   nvtl_med=np.median(d["nearest_voxel_transformation_likelihood"]), nvtl_min=d["nearest_voxel_transformation_likelihood"].min(),
                   iter_med=np.median(d["iteration_num"]), iter_max=d["iteration_num"].max(),
                   d_i2r_med=np.median(d["distance_initial_to_result"]), d_i2r_max=d["distance_initial_to_result"].max(),
                   osc_sum=int(d["local_optimal_solution_oscillation_num"].sum()),
                   exec_med=np.median(d["execution_time"]), exec_max=d["execution_time"].max(),
                   pts_maxdist_med=np.median(d["sensor_points_max_distance"]),
                   delay_med=np.median(d["sensor_points_delay_time_sec"]),
                   n_trace=n_tr, ndt_long_mean=tr[:, 1].mean() if n_tr else np.nan, ndt_long_sum=tr[:, 1].sum() if n_tr else np.nan,
                   ndt_long_slope_mm_per_m=slope_long * 1e3, ndt_lat_mean=tr[:, 2].mean() if n_tr else np.nan,
                   ndt_step_resid_std_mm=float(p["ndt_step_resid_std_mm"]))
        rows.append(row)
    rows.sort(key=lambda r: r["lat"])
    with open(csv_out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    print(f"wrote {csv_out} ({len(rows)} runs)")

    print("\n=== 1. run ごと（横位置順、* = 雨中、! = 151355）  区間 [t_entry, t_exit] の scan_matching_status")
    print("run           lat_med   x̂        n  TP med (min)  NVTL med (min)  iter med/max  d_i2r med/max [m]  osc  exec med/max [ms]  ndt_long mean [m] slope [mm/m]  ndt_lat mean [m]")
    for r in rows:
        print("%s%s %+.3f  %.6f  %2d  %.3f (%.3f)  %.3f (%.3f)   %3.0f / %2.0f      %.3f / %.3f      %3d   %5.1f / %5.1f     %+.3f  %+7.2f       %+.3f" % (
            r["run"], "*" if r["wet"] else ("!" if r["run"] == OUTLIER else " "), r["lat"], r["x"], r["n_diag"],
            r["tp_med"], r["tp_min"], r["nvtl_med"], r["nvtl_min"], r["iter_med"], r["iter_max"], r["d_i2r_med"], r["d_i2r_max"],
            r["osc_sum"], r["exec_med"], r["exec_max"], r["ndt_long_mean"], r["ndt_long_slope_mm_per_m"], r["ndt_lat_mean"]))

    dry = [r for r in rows if not r["wet"]]
    metrics = [("tp_med", "TP 中央値"), ("nvtl_med", "NVTL 中央値"), ("iter_med", "反復回数 中央値"), ("d_i2r_med", "initial_to_result 距離 中央値 [m]"),
               ("osc_sum", "振動回数 合計"), ("exec_med", "実行時間 中央値 [ms]"), ("ndt_long_mean", "NDT 縦補正 平均 [m]"),
               ("ndt_long_slope_mm_per_m", "NDT 縦補正の区間内勾配 [mm/m]"), ("ndt_lat_mean", "NDT 横補正 平均 [m]"),
               ("ndt_step_resid_std_mm", "NDT 段差残差 std [mm]"), ("x", "x̂ (regress_arc)")]

    print("\n=== 2. 乾いた走行 %d 本の横位置 3 層（右 lat ≤ −0.05 / 中央 / 左 lat ≥ +0.20）: 平均 ± SE" % len(dry))
    bins = [("右", lambda l: l <= -0.05), ("中央", lambda l: -0.05 < l < 0.20), ("左", lambda l: l >= 0.20)]
    groups = {name: [r for r in dry if f(r["lat"])] for name, f in bins}
    print("  N: " + ", ".join("%s %d (%s)" % (k, len(v), " ".join(r["run"][5:] if r["day"] != "0723" else "23/" + r["run"][5:] for r in v)) for k, v in groups.items()))
    print("  %-34s %-18s %-18s %-18s  左−右 (σ)" % ("指標", "右", "中央", "左"))
    for key, label in metrics:
        cells, stats = [], {}
        for name, g in groups.items():
            v = np.array([r[key] for r in g], float)
            m, se = v.mean(), v.std(ddof=1) / np.sqrt(len(v))
            stats[name] = (m, se)
            fmt = "%.4f ± %.4f" if key in ("x",) else "%.3f ± %.3f"
            cells.append(fmt % (m, se))
        dlr = stats["左"][0] - stats["右"][0]; sed = np.hypot(stats["左"][1], stats["右"][1])
        print("  %-34s %-18s %-18s %-18s  %+.4f (%+.1fσ)" % (label, *cells, dlr, dlr / sed))

    print("\n=== 3. 乾いた走行: 各指標と横位置の関係（プール OLS の r・勾配/m、日固定効果つき勾配/m）、x̂ との偏相関（横位置を除く）")
    l = np.array([r["lat"] for r in dry]); x = np.array([r["x"] for r in dry]); day = [r["day"] for r in dry]
    print("  %-34s  r(lat)   勾配/m ± SE            日内勾配/m ± SE (σ)      偏相関 r(x̂|lat)  t" % "指標")
    for key, label in metrics[:-1]:
        y = np.array([r[key] for r in dry], float)
        b, se, rr = ols(l, y); bf, sef = ols_fe(l, y, day); pr, pt = partial_t(x, y, l)
        print("  %-34s  %+.2f   %+.4f ± %.4f     %+.4f ± %.4f (%+.1fσ)     %+.2f            %+.1f" % (label, rr, b, se, bf, sef, bf / sef, pr, pt))
    dry_ex = [r for r in dry if r["run"] != OUTLIER]
    l2 = np.array([r["lat"] for r in dry_ex]); x2 = np.array([r["x"] for r in dry_ex])
    print("  （参考）x̂ 対 lat、151355 除く %d 本: 勾配 %+.4f ± %.4f %%/m" % (len(dry_ex), *[v * 100 for v in ols(l2, x2)[:2]]))

    print("\n=== 4. 雨中 3 本 対 07-28 乾き 5 本（診断値は路面で動くか）")
    g_w = [r for r in rows if r["wet"]]; g_d = [r for r in rows if r["day"] == "0728" and not r["wet"]]
    for key, label in metrics:
        vw = np.array([r[key] for r in g_w], float); vd = np.array([r[key] for r in g_d], float)
        print("  %-34s 雨中 %.4f   乾き %.4f   差 %+.4f" % (label, vw.mean(), vd.mean(), vw.mean() - vd.mean()))

    if "--no-fig" not in sys.argv:
        import matplotlib; matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib import font_manager
        avail = {f.name for f in font_manager.fontManager.ttflist}
        for cand in ("Noto Sans CJK JP", "Noto Sans CJK TC", "IPAexGothic", "IPAGothic", "TakaoGothic"):
            if cand in avail:
                plt.rcParams["font.family"] = cand; break
        colors = dict(zip(DAYS, ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4"]))
        markers = dict(zip(DAYS, ["o", "s", "D", "^", "v"]))
        panels = [("tp_med", "transform_probability（区間中央値）"), ("nvtl_med", "NVTL（区間中央値）"), ("iter_med", "反復回数（区間中央値）"),
                  ("d_i2r_med", "initial_to_result 距離 [m]（区間中央値）"), ("ndt_long_mean", "NDT 縦補正 initial→result x [m]（区間平均）"),
                  ("x", "x_hat regress_arc")]
        fig, axes = plt.subplots(2, 3, figsize=(15, 8.5))
        for ax, (key, title) in zip(axes.ravel(), panels):
            for d in DAYS:
                g = [r for r in rows if r["day"] == d]
                ax.scatter([r["lat"] for r in g if not r["wet"]], [r[key] for r in g if not r["wet"]], s=42, marker=markers[d],
                           color=colors[d], edgecolor="white", linewidth=0.8, label="07-" + d[2:], zorder=3)
                gw = [r for r in g if r["wet"]]
                if gw:
                    ax.scatter([r["lat"] for r in gw], [r[key] for r in gw], s=42, marker=markers[d], facecolor="none",
                               edgecolor=colors[d], linewidth=1.5, label="07-28 雨中" if d == "0728" else None, zorder=3)
            o = next(r for r in rows if r["run"] == OUTLIER)
            ax.annotate("151355", (o["lat"], o[key]), textcoords="offset points", xytext=(6, 4), fontsize=8, color="#52514e")
            ld = np.array([r["lat"] for r in dry]); yd = np.array([r[key] for r in dry], float)
            b, se, rr = ols(ld, yd)
            xx = np.linspace(ld.min(), ld.max(), 2)
            ax.plot(xx, b * xx + (yd.mean() - b * ld.mean()), color="#52514e", linewidth=1.2, linestyle="--", zorder=2)
            ax.set_title(f"{title}   乾き r = {rr:+.2f}", fontsize=10)
            ax.set_xlabel("横位置 lat_off_med [m]（左が正）", fontsize=9)
            ax.grid(color="#e6e5e1", linewidth=0.6); ax.set_axisbelow(True)
            for s in ("top", "right"):
                ax.spines[s].set_visible(False)
        axes[0, 0].legend(fontsize=8, frameon=False, loc="lower left")
        fig.suptitle("NE sf_101 通過時の NDT 診断値 対 横位置（34 本、2 段目 bag の /diagnostics）", fontsize=11)
        fig.tight_layout()
        os.makedirs(FIGDIR, exist_ok=True)
        out = os.path.join(FIGDIR, "phase_c_ex_fig3_ndt_vs_lat.png")
        fig.savefig(out, dpi=130); print("\nfig:", os.path.relpath(out))


if __name__ == "__main__":
    main()
