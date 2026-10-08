#!/usr/bin/env python3
"""sfagg.pathqc の自己テスト。合成 pose / 車輪速 / IMU で回す (ROS も実 bag も不要)。

実データでは踏めない / 踏んでも気づけない経路をここで押さえる:

    - 弧長グリッドが **区間幾何だけ** から決まること (走行に依存すると走行間比較が
      「別の格子どうしの補間の差」を見ることになる)
    - 外挿しないこと。通過が途中までしかない走行を「経路が同じ」に見せないため
    - 既知の横オフセットを入れた 2 走行から `mean_abs_m` / `mean_signed_m` が
      解析的に回収できること。蛇行 (符号が混ざる) と車線違い (符号が揃う) が
      符号つき平均で分かれること
    - 合成車線変更 (3.5 m / 4 s) が `wz_abs_max` > 0.05 と `lat_range_m` > 3.0 の
      **両方** で捕まること (V4 の合成側。実 bag 側は test_sfagg_pathqc_real.py)
    - **車線変更したまま戻らない走行では、以降の区間が区間内 QC では捕まらず
      走行間比較でしか出ないこと** — 2 つの QC が別々の仕事をしていることの確認
    - trace.csv 経由 (Stage 3) と PassWindow 経由 (Stage 1) が同じ値を出すこと

    python3 test_sfagg_pathqc.py
"""

from __future__ import annotations

import csv
import math
import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import observable as sfobs  # noqa: E402
from sfagg import pathqc as sfpq  # noqa: E402
from sfagg import sections as sfsec  # noqa: E402
from test_sfagg_observable import straight_section, straight_signals  # noqa: E402

_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def one(sec, sig, params=None) -> sfobs.PassObservable:
    params = params or sfsec.AggregationParams()
    w = sfsec.extract_pass(sec, sig.t_pose_ns, sig.xy, params)
    return sfobs.compute_pass(sec, w, sig, run_id="synth", weight=1.0)


# ---------------------------------------------------------------------------
# 1. グリッド
# ---------------------------------------------------------------------------
def test_grid() -> None:
    print("[1] 弧長グリッド")
    g = sfpq.section_grid(200.0)
    check("既定の刻みは pose 間隔と同じ 1 m", sfpq.DEFAULT_GRID_STEP_M == 1.0,
          f"{sfpq.DEFAULT_GRID_STEP_M} m")
    check("200 m / 1 m 刻み -> 201 点 (0 と 200 を含む)",
          g.size == 201 and g[0] == 0.0 and g[-1] == 200.0, f"{g.size} 点")
    check("刻みが一定", bool(np.allclose(np.diff(g), 1.0)))
    p5 = sfpq.PathQcParams(grid_step_m=5.0)
    g2 = sfpq.section_grid(202.4, p5)
    check("端数は切り捨て (202.4 m / 5 m -> 0〜200 の 41 点)",
          g2.size == 41 and g2[-1] == 200.0, f"{g2.size} 点 / 末尾 {g2[-1]}")
    check("同じ区間長・同じ刻みなら同じ格子 (走行に依存しない)",
          bool(np.array_equal(sfpq.section_grid(202.4, p5), g2)))
    check("刻みを変えれば点数が変わる",
          sfpq.section_grid(200.0, sfpq.PathQcParams(grid_step_m=2.0)).size == 101)
    for bad in (0.0, -1.0, 300.0):
        try:
            sfpq.section_grid(200.0, sfpq.PathQcParams(grid_step_m=bad))
            check(f"grid_step_m={bad} を弾く", False)
        except sfpq.PathQcError:
            check(f"grid_step_m={bad} を弾く", True)


# ---------------------------------------------------------------------------
# 2. プロファイル (再サンプル)
# ---------------------------------------------------------------------------
def test_profile_resample() -> None:
    print("\n[2] 横位置プロファイルの再サンプル")
    # s は 1 m 刻み 20〜180 m、横位置は s の 1 次関数 -> 補間は厳密に一致するはず。
    s = np.arange(20.0, 180.5, 1.0)
    lat = 0.01 * s - 1.0
    p = sfpq.profile_from_samples("r1", "sf_001", 0, 200.0, s, lat)
    g, want = p.s, 0.01 * p.s - 1.0
    inside = (g >= 20.0) & (g <= 180.0)
    check("試料の範囲内は 1 次関数を厳密に再現",
          bool(np.allclose(p.lat[inside], want[inside], atol=1e-12)),
          f"最大誤差 {np.nanmax(np.abs(p.lat[inside] - want[inside])):.2e}")
    check("試料の外は nan (外挿しない)", bool(np.isnan(p.lat[~inside]).all()),
          f"外側 {int((~inside).sum())} 点")
    check("n_valid が範囲内の格子点数", p.n_valid == int(inside.sum()),
          f"{p.n_valid} / {int(inside.sum())}")
    check("s_min / s_max が試料のレンジ", (p.s_min, p.s_max) == (20.0, 180.0))
    check("range_m が横位置レンジ", abs(p.range_m() - (0.01 * 160.0)) < 1e-12,
          f"{p.range_m():.6f}")

    # 順不同 / 重複した s でも決定論的に同じ結果になること。
    rs = np.random.RandomState(4)
    order = rs.permutation(s.size)
    p2 = sfpq.profile_from_samples("r1", "sf_001", 0, 200.0, s[order], lat[order])
    same = np.array_equal(np.nan_to_num(p.lat, nan=-9), np.nan_to_num(p2.lat, nan=-9))
    check("入力順に依存しない", bool(same))
    s3 = np.r_[s, s[:10]]
    lat3 = np.r_[lat, lat[:10] + 0.4]          # 同じ s に 0.4 m ずれた試料を足す
    p3 = sfpq.profile_from_samples("r1", "sf_001", 0, 200.0, s3, lat3)
    at25 = p3.lat[p3.s == 25.0][0]
    check("同一 s の重複試料は平均される", abs(at25 - (0.01 * 25 - 1.0 + 0.2)) < 1e-12,
          f"s=25 で {at25:.6f} (期待 {0.01 * 25 - 1.0 + 0.2:.6f})")

    p4 = sfpq.profile_from_samples("r1", "sf_001", 0, 200.0, [10.0], [0.0])
    check("試料 1 点では全 nan", p4.n_valid == 0 and p4.n_samples == 1)


# ---------------------------------------------------------------------------
# 3. 走行間比較
# ---------------------------------------------------------------------------
def _prof(run_id: str, lat_fn, s0: float = 20.0, s1: float = 180.0) -> sfpq.LateralProfile:
    s = np.arange(s0, s1 + 0.5, 1.0)
    return sfpq.profile_from_samples(run_id, "sf_001", 0, 200.0, s, lat_fn(s))


def test_compare() -> None:
    print("\n[3] 走行間比較")
    a = _prof("r1", lambda s: np.zeros_like(s))
    b = _prof("r2", lambda s: np.full_like(s, 0.30))
    d = sfpq.compare_profiles(a, b)
    check("一定オフセット 0.30 m -> mean_abs 0.30", abs(d.mean_abs_m - 0.30) < 1e-12,
          f"{d.mean_abs_m:.6f}")
    check("符号つき平均が −0.30 (a が右、b が左)", abs(d.mean_signed_m + 0.30) < 1e-12,
          f"{d.mean_signed_m:+.6f}")
    check("重なりは全格子点", d.comparable and d.n_overlap == a.n_valid,
          f"{d.n_overlap} / {a.n_valid}")
    check("既定閾値 0.5 m は超えない", not d.over_threshold)

    # 蛇行 (符号が混ざる): |差| の平均は大きいが符号つきはほぼ 0。
    c = _prof("r3", lambda s: 0.60 * np.sin(2 * np.pi * s / 40.0))
    d2 = sfpq.compare_profiles(a, c)
    check("蛇行は mean_abs が大きく mean_signed がほぼ 0",
          d2.mean_abs_m > 0.3 and abs(d2.mean_signed_m) < 0.02,
          f"|差| {d2.mean_abs_m:.3f} m / 符号つき {d2.mean_signed_m:+.4f} m")
    # 車線違い (符号が揃う): 両者が一致する。
    e = _prof("r4", lambda s: np.full_like(s, 3.5))
    d3 = sfpq.compare_profiles(a, e)
    check("車線違いは mean_abs と |mean_signed| が一致し閾値を超える",
          abs(d3.mean_abs_m - abs(d3.mean_signed_m)) < 1e-12 and d3.over_threshold,
          f"|差| {d3.mean_abs_m:.3f} m")

    # 重なり不足: 通過が途中までしかない走行を「経路が同じ」に見せない。
    f = _prof("r5", lambda s: np.zeros_like(s), s0=20.0, s1=80.0)
    d4 = sfpq.compare_profiles(a, f)
    check("重なりが min_overlap_frac 未満なら comparable=False",
          not d4.comparable and not d4.over_threshold, d4.reason)
    d5 = sfpq.compare_profiles(a, f, sfpq.PathQcParams(min_overlap_frac=0.2))
    check("min_overlap_frac を下げれば比較する", d5.comparable and d5.mean_abs_m == 0.0,
          f"{d5.n_overlap} 点")

    # 格子が違うペアは落とす (補間で合わせにいかない)。
    g = sfpq.profile_from_samples("r6", "sf_001", 0, 200.0, np.arange(20.0, 180.5),
                                  np.zeros(161), sfpq.PathQcParams(grid_step_m=2.0))
    try:
        sfpq.compare_profiles(a, g)
        check("格子が違うペアは PathQcError", False)
    except sfpq.PathQcError:
        check("格子が違うペアは PathQcError", True)
    try:
        sfpq.compare_profiles(a, sfpq.profile_from_samples(
            "r7", "sf_002", 0, 200.0, np.arange(20.0, 180.5), np.zeros(161)))
        check("区間が違うペアは PathQcError", False)
    except sfpq.PathQcError:
        check("区間が違うペアは PathQcError", True)


def test_pairwise() -> None:
    print("\n[4] 総当たりと判定")
    profs = [_prof(f"r{i}", lambda s, i=i: np.full_like(s, 0.1 * i)) for i in range(4)]
    diffs = sfpq.pairwise_diffs(profs)
    check("4 走行 -> 6 ペア", len(diffs) == 6, f"{len(diffs)}")
    check("自分自身とは比べない", all(d.run_a != d.run_b for d in diffs))
    check("ペアの順序が決定論的 (走行 ID の辞書順)",
          [(d.run_a, d.run_b) for d in diffs][0] == ("r0", "r1"))

    s = sfpq.route_identity(profs)
    check("全ペアが閾値内 -> verdict ok",
          s["verdict"] == "ok" and s["n_over_threshold"] == 0, s["verdict"])
    check("最悪ペアは r0 vs r3 の 0.30 m",
          abs(s["worst"]["mean_abs_m"] - 0.30) < 1e-9 and s["worst"]["run_b"] == "r3",
          f"{s['worst']['run_a']} vs {s['worst']['run_b']} "
          f"{s['worst']['mean_abs_m']:.6f} m")

    profs.append(_prof("r9", lambda s: np.full_like(s, 3.5)))
    s2 = sfpq.route_identity(profs)
    check("車線が違う走行を混ぜると verdict warn",
          s2["verdict"] == "warn" and s2["n_over_threshold"] == 4,
          f"{s2['verdict']} / 超過 {s2['n_over_threshold']} ペア")
    check("超過ペアが全て r9 を含む",
          all("r9" in (d["run_a"], d["run_b"]) for d in s2["over_threshold"]))
    check("ペアが無ければ no_pairs",
          sfpq.route_identity(profs[:1])["verdict"] == "no_pairs")

    # 区間が複数あっても区間ごとに閉じて総当たりすること。
    two = profs[:3] + [sfpq.profile_from_samples(p.run_id, "sf_002", 0, 200.0,
                                                 np.arange(20.0, 180.5), np.zeros(161))
                       for p in profs[:3]]
    s3 = sfpq.route_identity(two)
    check("2 区間 × 3 走行 -> 6 ペア / 区間ごとに 3",
          s3["n_pairs"] == 6 and all(v["n_pairs"] == 3 for v in s3["per_section"].values()),
          f"{s3['n_pairs']}")


# ---------------------------------------------------------------------------
# 5. ω_z / ゲート
# ---------------------------------------------------------------------------
class _Fake:
    def __init__(self, found=True, **vals):
        self.found = found
        self.run_id = "synth"
        self.section_id = vals.pop("section_id", "sf_001")
        self._v = vals

    def get(self, k, default=None):
        return self._v.get(k, default)


def test_distribution_and_gates() -> None:
    print("\n[5] ω_z 統計と経路ゲート")
    passes = [_Fake(wz_abs_max=0.01, lat_range_m=0.2),
              _Fake(wz_abs_max=0.02, lat_range_m=0.4),
              _Fake(wz_abs_max=0.03, lat_range_m=0.6),
              _Fake(found=False, wz_abs_max=0.0, lat_range_m=0.0),
              _Fake(wz_abs_max=float("nan"), lat_range_m=float("nan"))]
    d = sfpq.qc_distribution(passes, ("wz_abs_max", "lat_range_m"))
    check("found=False と nan は分布に入らない", d["wz_abs_max"]["n"] == 3,
          f"n={d['wz_abs_max']['n']}")
    check("min / max が正しい",
          d["wz_abs_max"]["min"] == 0.01 and d["wz_abs_max"]["max"] == 0.03)
    check("列が無ければ n=0", sfpq.qc_distribution(passes, ("nonexistent",))["nonexistent"]
          ["n"] == 0)

    p = sfsec.AggregationParams()
    g = sfpq.path_gates(_Fake(wz_abs_max=0.01, lat_range_m=0.2, lat_off_med_m=-0.2), p)
    check("閾値内なら合格", g.passed and not g.failed)
    g = sfpq.path_gates(_Fake(wz_abs_max=0.13, lat_range_m=3.5, lat_off_med_m=0.2), p)
    check("車線変更相当は 2 本とも落ちる",
          not g.passed and set(g.failed) == {"wz_abs_max", "lat_range_m"}, str(g.failed))
    g = sfpq.path_gates(_Fake(wz_abs_max=float("nan"), lat_range_m=0.2,
                              lat_off_med_m=0.2), p)
    check("ω_z が nan (IMU 欠落) は合格にしない",
          not g.passed and g.failed == ("wz_abs_max_missing",), str(g.failed))
    g = sfpq.path_gates(_Fake(found=False), p)
    check("通過が無い区間は no_pass", not g.passed and g.failed == ("no_pass",))
    check("閾値ちょうどは通す (> で判定)",
          sfpq.path_gates(_Fake(wz_abs_max=p.max_wz, lat_range_m=p.max_lat_range_m,
                                lat_off_med_m=p.max_lat_offset_m), p).passed)

    # B8b: レンジは正常なまま隣車線を一貫して走った形。B8 だけでは通ってしまう。
    for off, label in ((3.5, "並行車線 (レンジ正常・オフセット大) は B8b で落ちる"),
                       (-3.5, "負側も絶対値で見る")):
        g = sfpq.path_gates(_Fake(wz_abs_max=0.01, lat_range_m=0.8,
                                  lat_off_med_m=off), p)
        check(label, not g.passed and g.failed == ("lat_off_med_m",), str(g.failed))
    g = sfpq.path_gates(_Fake(wz_abs_max=0.01, lat_range_m=0.8,
                              lat_off_med_m=float("nan")), p)
    check("横オフセットが nan は合格にしない",
          not g.passed and g.failed == ("lat_off_missing",), str(g.failed))


# ---------------------------------------------------------------------------
# 6. 合成車線変更 (V4 の合成側)
# ---------------------------------------------------------------------------
def test_lane_change_shape() -> None:
    print("\n[6] 合成車線変更の形")
    t = (np.arange(0, 8001) * 1_000_000).astype(np.int64)     # 8 s を 1 ms 刻み
    d, dd, ddd = sfpq.lane_change_offset(t, int(2e9), 3.5, 4.0)
    ts = t * 1e-9
    check("開始前は 0", float(np.abs(d[ts < 2.0]).max()) == 0.0)
    check("終了後は 3.5 m のまま (戻らない)",
          bool(np.allclose(d[ts > 6.0], 3.5)), f"{d[-1]:.6f}")
    check("ḋ が d の数値微分と一致 (< 1e-3)",
          float(np.abs(np.gradient(d, ts) - dd).max()) < 1e-3,
          f"{float(np.abs(np.gradient(d, ts) - dd).max()):.2e}")
    check("d̈ が ḋ の数値微分と一致 (< 1e-2)",
          float(np.abs(np.gradient(dd, ts) - ddd).max()) < 1e-2,
          f"{float(np.abs(np.gradient(dd, ts) - ddd).max()):.2e}")
    # 5 次 smoothstep は両端で 1 階も 2 階も 0。3 次だと d̈ が u=0 で最大値から
    # 0 に飛び、まだ直進している時刻に最大の ω_z が立つ (それを避けている)。
    check("両端で ḋ も d̈ も 0 (ω_z が階段にならない)",
          max(abs(float(dd[ts <= 2.0].max())), abs(float(ddd[ts <= 2.0].max())),
              abs(float(dd[ts >= 6.0].max())), abs(float(ddd[ts >= 6.0].max()))) < 1e-9)
    want_v = sfpq.MAX_SPEED_COEF * 3.5 / 4.0
    want_a = sfpq.MAX_ACCEL_COEF * 3.5 / 4.0 ** 2
    check(f"ḋ の最大が 1.875·W/T = {want_v:.4f} m/s", abs(float(dd.max()) - want_v) < 1e-3,
          f"{dd.max():.4f}")
    check(f"d̈ の最大が (10/√3)·W/T² = {want_a:.4f} m/s²",
          abs(float(ddd.max()) - want_a) < 1e-3, f"{ddd.max():.4f}")

    d2, _, ddd2 = sfpq.lane_change_offset(t, int(2e9), 3.5, 4.0, return_to_lane=True)
    check("回避挙動は元の車線に戻る", abs(float(d2[-1])) < 1e-12, f"{d2[-1]:.2e}")
    check("回避挙動の最大変位は 3.5 m", abs(float(d2.max()) - 3.5) < 1e-9,
          f"{d2.max():.4f}")
    check("回避挙動は d̈ が 4 倍 (半分の時間で出る)",
          abs(float(ddd2.max()) / float(ddd.max()) - 4.0) < 0.05,
          f"{ddd2.max() / ddd.max():.2f} 倍")


def test_lane_change_detection() -> None:
    print("\n[7] 合成車線変更が経路ゲートで捕まること (V4 の合成側)")
    sec = straight_section(length=200.0)
    sig = straight_signals()
    params = sfsec.AggregationParams()
    base = one(sec, sig, params)
    g0 = sfpq.path_gates(base, params)
    check("素の直線走行は経路ゲートを通る", g0.passed,
          f"wz_abs_max {base['wz_abs_max']:.4f} / lat_range {base['lat_range_m']:.3f} m")

    t_mid = (base.window.t_entry_ns + base.window.t_exit_ns) // 2
    inj = sfpq.inject_lane_change(sig, int(t_mid - 2e9), 3.5, 4.0)
    o = one(sec, inj, params)
    check("注入しても通過は取れる (横ゲート 8 m の内側)", o.found, o.reason)
    g = sfpq.path_gates(o, params)
    check("wz_abs_max が 0.05 rad/s を超える", o["wz_abs_max"] > params.max_wz,
          f"{o['wz_abs_max']:.4f} rad/s (閾値 {params.max_wz})")
    check("lat_range_m が 3.0 m を超える", o["lat_range_m"] > params.max_lat_range_m,
          f"{o['lat_range_m']:.3f} m (閾値 {params.max_lat_range_m})")
    check("経路ゲートが 2 本とも落とす",
          not g.passed and set(g.failed) == {"wz_abs_max", "lat_range_m"}, str(g.failed))

    # ψ̇ の最大は解析的に 6·W/T²/v_ref (ḋ=0 の端で最大)。実装が別の式に化けたら落ちる。
    v_ref = float(inj.v_wheel.mean())
    want = sfpq.MAX_ACCEL_COEF * 3.5 / 4.0 ** 2 / v_ref
    check("ω_z の最大が解析値 (10/√3)·W/T²/v_ref と一致",
          abs(o["wz_abs_max"] - want) / want < 0.02,
          f"実測 {o['wz_abs_max']:.4f} / 解析 {want:.4f} rad/s")

    # 回避挙動 (戻る) も落ちること。
    o2 = one(sec, sfpq.inject_lane_change(sig, int(t_mid - 2e9), 3.5, 4.0,
                                          return_to_lane=True), params)
    g2 = sfpq.path_gates(o2, params)
    check("回避挙動 (3.5 m 出て戻る) も 2 本とも落ちる",
          not g2.passed and set(g2.failed) == {"wz_abs_max", "lat_range_m"},
          f"wz {o2['wz_abs_max']:.4f} / lat {o2['lat_range_m']:.3f}")

    # x̂ は上がる (経路が伸びる) が、この走行は P2 で落ちるので使われない。
    check("弧長が伸びて x̂ が上がる", o["x_hat_arc"] > base["x_hat_arc"],
          f"{base['x_hat_arc']:.6f} -> {o['x_hat_arc']:.6f} "
          f"({1e2 * (o['x_hat_arc'] - base['x_hat_arc']):+.3f}%)")


def test_lane_change_downstream() -> None:
    print("\n[8] 車線変更したまま戻らない走行の下流区間")
    # 車線変更を **区間の手前** で終わらせる。区間内では横位置が 3.5 m ずれたまま
    # 平坦なので、**wz / lat_range では捕まらない** (それがこのテストの元の主旨)。
    # 助走を 60 m (6 s) 取り、車線変更 (4 s) を区間に入る前に終わらせる。
    sec = straight_section(length=200.0)
    clean = straight_signals(x0=-60.0)
    inj = sfpq.inject_lane_change(clean, int(clean.t_pose_ns[0]), 3.5, 4.0)
    params = sfsec.AggregationParams()
    o = one(sec, inj, params)
    g = sfpq.path_gates(o, params)
    check("wz と lat_range は閾値内のまま (レンジでは捕まらない)",
          o["wz_abs_max"] <= params.max_wz and o["lat_range_m"] <= params.max_lat_range_m,
          f"wz_abs_max {o['wz_abs_max']:.4f} / lat_range {o['lat_range_m']:.3f} m")
    # **B8b (#3 後半) がこれを直接捕まえる。** 並行車線の重複排除のために入れた
    # ゲートだが、機構は同じ「区間の車線を走っていない」なので下流区間にも効く。
    # 以前はここが `g.passed` で、走行間比較でしか検出できないと記録していた。
    check("B8b が下流区間を落とす (これは #3 後半で増えた能力)",
          not g.passed and g.failed == ("lat_off_med_m",),
          f"lat_off_med {o['lat_off_med_m']:+.3f} m / 閾値 {params.max_lat_offset_m} m "
          f"/ failed {g.failed}")
    check("横オフセットが車線幅 3.5 m に等しい",
          abs(abs(o["lat_off_med_m"]) - 3.5) < 0.05, f"{o['lat_off_med_m']:+.3f} m")

    pa = sfpq.profile_from_window(sec, one(sec, clean, params).window, "clean")
    pb = sfpq.profile_from_window(sec, o.window, "lane_changed")
    d = sfpq.compare_profiles(pa, pb)
    check("走行間比較でだけ捕まる (|差| > 0.5 m)", d.over_threshold,
          f"|差| {d.mean_abs_m:.3f} m / 符号つき {d.mean_signed_m:+.3f} m")
    check("符号つき平均が車線幅 3.5 m に等しい", abs(abs(d.mean_signed_m) - 3.5) < 0.05,
          f"{d.mean_signed_m:+.3f} m")
    check("route_identity が warn を出す",
          sfpq.route_identity([pa, pb])["verdict"] == "warn")


# ---------------------------------------------------------------------------
# 9. trace.csv 経由 (Stage 3) と PassWindow 経由 (Stage 1) の一致
# ---------------------------------------------------------------------------
def test_trace_roundtrip() -> None:
    print("\n[9] trace.csv 経由と PassWindow 経由の一致")
    sec = straight_section(length=200.0)
    sig = straight_signals(lat=0.4)
    params = sfsec.AggregationParams()
    o = one(sec, sig, params)
    p_win = sfpq.profile_from_window(sec, o.window, "synth")

    ss = sfsec.SectionSet(sections=[sec], doc={"meta": {}})
    tmp = Path(tempfile.mkdtemp(prefix="sfpq_"))
    try:
        path = tmp / "synth.trace.csv"
        with path.open("w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(sfobs.TRACE_COLUMNS))
            w.writeheader()
            for r in sfobs.trace_rows(sec, o.window, sig):
                w.writerow({k: r.get(k, "") for k in sfobs.TRACE_COLUMNS})
        got = sfpq.profiles_from_trace(path, ss)
        check("trace から 1 区間ぶん読める", len(got) == 1, f"{len(got)} 本")
        p_tr = got[0]
        check("run_id をファイル名から取る", p_tr.run_id == "synth", p_tr.run_id)
        same = np.allclose(np.nan_to_num(p_win.lat, nan=-9),
                           np.nan_to_num(p_tr.lat, nan=-9), atol=1e-9)
        check("Stage 1 経由と Stage 3 経由が一致 (1e-9)", bool(same))
        check("試料数も一致", p_win.n_samples == p_tr.n_samples,
              f"{p_win.n_samples} vs {p_tr.n_samples}")
        d = sfpq.compare_profiles(p_win, p_tr)
        check("差が厳密に 0", d.comparable and d.max_abs_m < 1e-9, f"{d.max_abs_m:.2e}")

        # qc_only=False はクランプ試料も入れる -> 横位置レンジが化ける (V5 と同じ落とし穴)
        loose = sfpq.profiles_from_trace(path, ss, qc_only=False)[0]
        check("qc_only=False では試料が増える", loose.n_samples > p_tr.n_samples,
              f"{p_tr.n_samples} -> {loose.n_samples}")

        ss2 = sfsec.SectionSet(sections=[straight_section(sid="sf_999")], doc={"meta": {}})
        try:
            sfpq.profiles_from_trace(path, ss2)
            check("sections.yaml に無い区間は PathQcError", False)
        except sfpq.PathQcError:
            check("sections.yaml に無い区間は PathQcError", True)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_profiles_from_run() -> None:
    print("\n[10] compute_run の戻りからまとめて作る")
    secs = [straight_section(sid="sf_001", length=200.0),
            straight_section(sid="sf_002", length=200.0, heading=math.pi / 2)]
    ss = sfsec.SectionSet(sections=secs, doc={"meta": {}})
    sig = straight_signals()
    obs = sfobs.compute_run(ss, sig, sfsec.AggregationParams(), run_id="synth")
    profs = sfpq.profiles_from_run(ss, obs, "synth")
    check("通過が取れた区間だけプロファイルになる", len(profs) == 1,
          f"{len(profs)} 本 (通過 {sum(1 for o in obs if o.found)} / {len(obs)})")
    check("落ちた区間で例外にならない", profs[0].section_id == "sf_001")


# ---------------------------------------------------------------------------
def main() -> int:
    test_grid()
    test_profile_resample()
    test_compare()
    test_pairwise()
    test_distribution_and_gates()
    test_lane_change_shape()
    test_lane_change_detection()
    test_lane_change_downstream()
    test_trace_roundtrip()
    test_profiles_from_run()

    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全て OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
