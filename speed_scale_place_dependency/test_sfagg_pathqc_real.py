#!/usr/bin/env python3
"""実 bag による経路同一性 QC の検証 (実装 #4 の V4)。

設計 §「検証」V4:

    区間内 |ω_z| p99 0.0071〜0.0154 / max <= 0.0183 rad/s、ノードのゲート 0.0105
    超過率 0.0〜4.8%、区間内の横位置レンジ 0.10〜0.49 m (sf_004 のみ 2.07〜2.35 m)、
    走行間の同一 s での横位置差 0.04〜0.23 m を再現すること。合成した車線変更
    (3.5 m / 4 s) を注入すると `wz_abs_max` > 0.05 と `lat_range_m` > 3.0 の
    両方で棄却されること

前半 4 つが実測の再現、最後の 1 つが**閾値の妥当性**(未決事項 1b: 実測 2 走行に
車線変更が無いので未検証) を合成注入で埋める部分。合成側だけの確認は
`test_sfagg_pathqc.py` にあり、こちらは **実走行の経路に注入して** 同じことを見る。

さらに設計本文に無い 1 件を足してある:

    V4b  車線変更したまま戻らない走行では、**以降の区間は区間内 QC (wz / lat_range) を
         素通りし、走行間比較でしか捕まらない**こと。2 つの QC が別々の仕事をしている
         ことの確認で、片方だけ実装して満足する退行の検出器にあたる。

env 判定 (LL2) は経路 QC に効かないので読み込まない。x̂ を見る検証は
`test_sfagg_observable_real.py` の担当。

使い方:
    python3 test_sfagg_pathqc_real.py \
        --sections ~/autoware_map/odaiba_rinkai/1155-.../sf_measurement_sections.yaml \
        --bag run1=<...>/record_replay_20260902_161231_0.db3 \
        --bag run2=<...>/record_replay_20260902_172304_0.db3 \
        [--runs runs/]      # sf_extract_run.py の出力があれば trace 経由の一致も見る
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import bagio  # noqa: E402
from sfagg import observable as sfobs  # noqa: E402
from sfagg import pathqc as sfpq  # noqa: E402
from sfagg import sections as sfsec  # noqa: E402

# 設計 §検証 V4 の実測レンジ。
V4_WZ_P99 = (0.0071, 0.0154)
V4_WZ_MAX_HI = 0.0183
V4_WZ_OVER_GATE = (0.0, 0.048)
V4_LAT_RANGE = (0.10, 0.49)          # sf_004 以外
V4_LAT_RANGE_SF004 = (2.07, 2.35)    # 設計が名指しで別扱いにしている 1 本
V4_INTER_RUN_LAT = (0.04, 0.23)

_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def note(text: str) -> None:
    print(f"     {text}")


def load_signals(path: str) -> tuple[str, sfobs.RunSignals]:
    run = bagio.open_run(path).load()
    return run.run_id, sfobs.RunSignals.from_run(run)


def compute(ss, sig, params, run_id: str) -> list:
    return sfobs.compute_run(ss, sig, params, run_id=run_id)


# ---------------------------------------------------------------------------
def test_wz(runs: dict) -> None:
    """V4 前半: ω_z 統計の再現。"""
    print("\n[V4] ω_z 統計 (区間内)")
    allp = [o for v in runs.values() for o in v["passes"] if o.found]
    dist = sfpq.qc_distribution(allp)

    p99 = np.array([o["wz_abs_p99"] for o in allp])
    mx = np.array([o["wz_abs_max"] for o in allp])
    over = np.array([o["wz_over_node_gate_frac"] for o in allp])
    check(f"|ω_z| p99 が {V4_WZ_P99[0]}〜{V4_WZ_P99[1]} rad/s",
          bool(p99.min() >= V4_WZ_P99[0] - 5e-5 and p99.max() <= V4_WZ_P99[1] + 5e-5),
          f"実測 {p99.min():.4f}〜{p99.max():.4f}")
    check(f"|ω_z| max が {V4_WZ_MAX_HI} rad/s 以下",
          bool(mx.max() <= V4_WZ_MAX_HI + 5e-5), f"実測 最大 {mx.max():.4f}")
    check(f"ノードゲート {sfobs.NODE_WZ_GATE} の超過率が "
          f"{100 * V4_WZ_OVER_GATE[0]:.1f}〜{100 * V4_WZ_OVER_GATE[1]:.1f}%",
          bool(over.min() >= V4_WZ_OVER_GATE[0] - 1e-4
               and over.max() <= V4_WZ_OVER_GATE[1] + 1e-4),
          f"実測 {100 * over.min():.1f}〜{100 * over.max():.1f}%")
    check("実測の |ω_z| max がゲート max_wz 0.05 の 1/2 以下 (余裕がある)",
          bool(mx.max() <= 0.025), f"{mx.max():.4f} / 0.05")
    note("ノードの 0.0105 をそのまま使うと直線区間でも試料の 4.7% が落ちる。"
         "目的は旋回試料の除去ではなく車線変更の走行を丸ごと落とすことなので "
         "1 桁上の 0.05 に置く、というのが設計の判断")
    print(f"\n  {'QC 列':>24} {'n':>4} {'min':>10} {'p50':>10} {'p90':>10} {'max':>10}")
    for k, v in dist.items():
        print(f"  {k:>24} {v['n']:>4} {v['min']:10.4f} {v['p50']:10.4f} "
              f"{v['p90']:10.4f} {v['max']:10.4f}")


def test_lat_range(runs: dict) -> None:
    """V4 中盤: 区間内の横位置レンジ。"""
    print("\n[V4] 区間内の横位置レンジ")
    others = np.array([o["lat_range_m"] for v in runs.values() for o in v["passes"]
                       if o.found and o.section_id != "sf_004"])
    sf004 = np.array([o["lat_range_m"] for v in runs.values() for o in v["passes"]
                      if o.found and o.section_id == "sf_004"])
    check(f"sf_004 以外が {V4_LAT_RANGE[0]}〜{V4_LAT_RANGE[1]} m",
          bool(others.min() >= V4_LAT_RANGE[0] - 5e-3
               and others.max() <= V4_LAT_RANGE[1] + 5e-3),
          f"実測 {others.min():.3f}〜{others.max():.3f} m")
    check(f"sf_004 が {V4_LAT_RANGE_SF004[0]}〜{V4_LAT_RANGE_SF004[1]} m",
          bool(sf004.min() >= V4_LAT_RANGE_SF004[0] - 5e-3
               and sf004.max() <= V4_LAT_RANGE_SF004[1] + 5e-3),
          f"実測 {sf004.min():.3f}〜{sf004.max():.3f} m")
    check("全区間がゲート max_lat_range_m 3.0 の内側",
          bool(max(others.max(), sf004.max()) <= 3.0),
          f"最大 {max(others.max(), sf004.max()):.3f} m")
    note("sf_004 だけ 1 桁大きいのは区間形状 (緩いカーブをポリラインで近似している) "
         "由来で、走行が違うわけではない — 走行間差は 0.146 m しかない")


def test_inter_run(runs: dict, params: sfpq.PathQcParams) -> None:
    """V4 後半: 走行間の同一 s での横位置差。"""
    print("\n[V4] 走行間の経路同一性 (同一 s での横位置差)")
    profiles = [p for v in runs.values() for p in v["profiles"]]
    summary = sfpq.route_identity(profiles, params)
    rng = summary["mean_abs_range_m"]
    check(f"同一 s での横位置差が {V4_INTER_RUN_LAT[0]}〜{V4_INTER_RUN_LAT[1]} m",
          bool(rng and rng[0] >= V4_INTER_RUN_LAT[0] - 5e-3
               and rng[1] <= V4_INTER_RUN_LAT[1] + 5e-3),
          f"実測 {rng[0]:.3f}〜{rng[1]:.3f} m" if rng else "ペアが無い")
    check("全ペアが比較可能 (重なり不足が無い)",
          summary["n_comparable"] == summary["n_pairs"],
          f"{summary['n_comparable']} / {summary['n_pairs']}")
    check(f"警告閾値 {params.warn_lat_diff_m} m を超えるペアが無い -> verdict ok",
          summary["verdict"] == "ok", summary["verdict"])
    check("最大の差が閾値の半分以下 (閾値に余裕がある)",
          bool(rng and rng[1] <= params.warn_lat_diff_m / 2),
          f"{rng[1]:.3f} m / {params.warn_lat_diff_m} m" if rng else "")

    print(f"\n  {'区間':>8} {'|差|':>8} {'符号つき':>9}")
    for sid, v in summary["per_section"].items():
        print(f"  {sid:>8} {v['worst_mean_abs_m']:8.3f} {v['worst_mean_signed_m']:+9.3f}")
    note("ε_map が差分で消える前提 (毎回同じ経路) の直接の検証がこれ。"
         "0.04〜0.23 m は車線幅 3.5 m の 7% 以下で、前提は成立している")


def test_injection(ss, runs: dict, agg: sfsec.AggregationParams) -> None:
    """V4 最後: 合成車線変更が 2 本のゲート両方で捕まること (未決事項 1b)。"""
    print("\n[V4] 合成車線変更 (3.5 m / 4 s) の注入")
    rid, v = next(iter(runs.items()))
    sig = v["sig"]
    note(f"{rid} の各区間の通過の中央に注入し、その区間だけ作り直して判定する")

    rows = []
    for o in v["passes"]:
        if not o.found:
            continue
        t_mid = (int(o.window.t_entry_ns) + int(o.window.t_exit_ns)) // 2
        t_start = int(t_mid - sfpq.DEFAULT_LANE_DURATION_S * 1e9 / 2)
        inj = sfpq.inject_lane_change(sig, t_start)
        sec = ss[o.section_id]
        win = sfsec.extract_pass(sec, inj.t_pose_ns, inj.xy, agg)
        oi = sfobs.compute_pass(sec, win, inj, run_id=rid, weight=o.weight)
        rows.append((o, oi, sfpq.path_gates(oi, agg)))

    check("全 9 区間で注入後も通過は取れる (横ゲート 8 m の内側)",
          all(oi.found for _, oi, _ in rows), f"{sum(oi.found for _, oi, _ in rows)} / 9")
    check(f"全区間で wz_abs_max > {agg.max_wz} rad/s",
          all(oi["wz_abs_max"] > agg.max_wz for _, oi, _ in rows),
          f"最小 {min(oi['wz_abs_max'] for _, oi, _ in rows):.4f}")
    check(f"全区間で lat_range_m > {agg.max_lat_range_m} m",
          all(oi["lat_range_m"] > agg.max_lat_range_m for _, oi, _ in rows),
          f"最小 {min(oi['lat_range_m'] for _, oi, _ in rows):.3f}")
    check("経路ゲートが全区間で 2 本とも落とす",
          all(set(g.failed) == {"wz_abs_max", "lat_range_m"} for _, _, g in rows))
    plain = [sfpq.path_gates(o, agg) for o, _, _ in rows]
    check("素の走行では 1 区間も落ちない (偽陽性が無い)",
          all(g.passed for g in plain))
    off = [g for g in plain if "lat_off_med_m" in g.failed]
    if off:
        # **Phase A とは無関係の既知の食い違い。** B8b (`max_lat_offset_m`) は
        # 実装 #4〜#6 で入ったゲートで、このルートの区間ポリラインは実走行車線から
        # 3.5〜7 m ずれている (並行車線の扱い)。この節の「2 本とも」「素通り」は
        # ゲートが wz / lat_range の 2 本だけだった頃の文言。
        # 決着は「並行車線の扱い」のトラックで、本節の注入テスト自体は有効。
        note(f"↑ {[g.section_id for g in off]} が lat_off_med_m (B8b) で落ちている。"
             "このルートの区間ポリラインが実走行車線から 3.5〜7 m ずれていること由来で、"
             "**注入とは無関係**。素の走行でも落ちる")

    print(f"\n  {'区間':>8} {'wz素':>8} {'wz注入':>8} {'lat素':>8} {'lat注入':>8} "
          f"{'x̂素':>10} {'x̂注入':>10}")
    for o, oi, _ in rows:
        print(f"  {o.section_id:>8} {o['wz_abs_max']:8.4f} {oi['wz_abs_max']:8.4f} "
              f"{o['lat_range_m']:8.3f} {oi['lat_range_m']:8.3f} "
              f"{o['x_hat_arc']:10.6f} {oi['x_hat_arc']:10.6f}")
    dx = [1e2 * (oi["x_hat_arc"] - o["x_hat_arc"]) for o, oi, _ in rows]
    note(f"注入で x̂ は {min(dx):+.3f}〜{max(dx):+.3f}% 動く。判定に使えば "
         "ベースライン差 (実測 +0.10%) と同じ桁の誤差になるので、"
         "この走行を丸ごと落とすゲートが要る")


def test_downstream(ss, runs: dict, agg: sfsec.AggregationParams,
                    params: sfpq.PathQcParams) -> None:
    """V4b: 車線変更後に戻らない走行の下流区間は走行間比較でしか捕まらない。"""
    print("\n[V4b] 車線変更したまま戻らない走行の下流区間")
    rid, v = next(iter(runs.items()))
    sig = v["sig"]
    t_first = min(int(o.window.t_entry_ns) for o in v["passes"] if o.found)
    lead_s = (t_first - int(sig.t_pose_ns[0])) * 1e-9
    if lead_s < sfpq.DEFAULT_LANE_DURATION_S + 1.0:
        check("最初の区間に入る前に 4 s の助走がある", False, f"{lead_s:.1f} s")
        return
    note(f"{rid} の走行開始時 (最初の区間に入る {lead_s:.0f} s 前) に注入する。"
         "以降は 3.5 m ずれたまま平行に走る")

    inj = sfpq.inject_lane_change(sig, int(sig.t_pose_ns[0]))
    passes = compute(ss, inj, agg, f"{rid}+lane_change")
    ok = [o for o in passes if o.found]
    check("全 9 区間で通過が取れる", len(ok) == len(ss), f"{len(ok)} / {len(ss)}")
    gates = [sfpq.path_gates(o, agg) for o in ok]
    # 本題は「**平行にずれたまま走ると区間内 QC では捕まらない**」こと。
    # wz / lat_range は素通りする (それが下の走行間比較が要る理由)。B8b は別で、
    # 上と同じ既知のずれで落ちるので、ここでは 2 本に限って見る。
    intra = [set(g.failed) - {"lat_off_med_m"} for g in gates]
    check("区間内 QC (wz / lat_range) は全区間素通りする",
          all(not f for f in intra),
          f"不合格 {sum(bool(f) for f in intra)} / {len(gates)}")
    n_off = sum("lat_off_med_m" in g.failed for g in gates)
    note(f"B8b (lat_off_med_m) は {n_off} / {len(gates)} 区間で落ちるが、"
         "素の走行でも同じ区間が落ちる (上の注記)。ここで見たいのは wz / lat_range "
         "が平行移動を捕まえられないこと")

    profiles = v["profiles"] + sfpq.profiles_from_run(ss, passes, f"{rid}+lane_change",
                                                      params)
    summary = sfpq.route_identity(profiles, params)
    check("走行間比較が全区間で警告を出す",
          summary["verdict"] == "warn" and summary["n_over_threshold"] == len(ss),
          f"{summary['verdict']} / 超過 {summary['n_over_threshold']} ペア")
    signed = [abs(d["mean_signed_m"]) for d in summary["over_threshold"]]
    check("符号つき平均が車線幅 3.5 m 付近で揃う (蛇行ではなく車線違い)",
          bool(min(signed) > 3.3 and max(signed) < 3.7),
          f"{min(signed):.3f}〜{max(signed):.3f} m")
    note("区間内 QC と走行間比較は別の仕事をしている。片方だけでは "
         "「車線を変えたまま走り続けた走行」を落とせない")


def test_trace_agreement(ss, runs: dict, runs_dir: Path,
                         params: sfpq.PathQcParams) -> None:
    """Stage 1 (PassWindow 経由) と Stage 3 (trace.csv 経由) の一致。"""
    print("\n[参考] trace.csv 経由 (bag 無し) と PassWindow 経由の一致")
    n = 0
    for rid, v in runs.items():
        cand = [runs_dir / f"{rid}.trace.csv.gz", runs_dir / f"{rid}.trace.csv"]
        path = next((c for c in cand if c.exists()), None)
        if path is None:
            note(f"{rid}: trace が無いので飛ばす ({cand[0]})")
            continue
        by_id = {p.section_id: p for p in sfpq.profiles_from_trace(path, ss, rid, params)}
        worst = 0.0
        for p in v["profiles"]:
            q = by_id.get(p.section_id)
            if q is None:
                check(f"{rid} {p.section_id} が trace にある", False)
                continue
            d = np.abs(np.nan_to_num(p.lat, nan=0.0) - np.nan_to_num(q.lat, nan=0.0))
            worst = max(worst, float(d.max()))
            n += 1
        check(f"{rid}: 全区間で 1e-9 以内に一致", worst < 1e-9, f"最大差 {worst:.2e} m")
    if n:
        note(f"{n} 区間で確認。設計の「bag を捨ててよい」が経路 QC でも成立している")


# ---------------------------------------------------------------------------
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="実 bag による経路同一性 QC の検証 (V4)")
    ap.add_argument("--sections", required=True, type=Path)
    ap.add_argument("--bag", action="append", required=True, metavar="ID=PATH")
    ap.add_argument("--runs", type=Path, default=None,
                    help="sf_extract_run.py の出力ディレクトリ (trace 経由の一致を見る)")
    ap.add_argument("--grid-step", type=float, default=sfpq.DEFAULT_GRID_STEP_M)
    ap.add_argument("--warn-lat-diff", type=float, default=sfpq.DEFAULT_WARN_LAT_DIFF_M)
    args = ap.parse_args(argv)

    ss = sfsec.load_sections(args.sections)
    agg = ss.aggregation
    params = sfpq.PathQcParams(grid_step_m=args.grid_step,
                               warn_lat_diff_m=args.warn_lat_diff)
    if len(args.bag) != 2:
        print("V4 の走行間比較は 2 走行を前提にしている (--bag を 2 つ渡すこと)",
              file=sys.stderr)
        return 2

    runs: dict = {}
    for spec in args.bag:
        _, path = spec.split("=", 1)
        rid, sig = load_signals(path)
        passes = compute(ss, sig, agg, rid)
        found = [o for o in passes if o.found]
        print(f"{rid}: pose {sig.n_pose:,} / imu {len(sig.t_imu_ns):,}   "
              f"通過 {len(found)} / {len(ss)} 区間")
        if len(found) != len(ss):
            print("通過が全区間で取れていない", file=sys.stderr)
            return 2
        runs[rid] = {"sig": sig, "passes": passes,
                     "profiles": sfpq.profiles_from_run(ss, passes, rid, params)}

    test_wz(runs)
    test_lat_range(runs)
    test_inter_run(runs, params)
    test_injection(ss, runs, agg)
    test_downstream(ss, runs, agg, params)
    if args.runs:
        test_trace_agreement(ss, runs, args.runs.expanduser(), params)

    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全て OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
