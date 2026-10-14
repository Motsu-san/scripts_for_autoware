#!/usr/bin/env python3
"""sfagg.observable の自己テスト。合成 pose / 車輪速 / IMU で回す (ROS も実 bag も不要)。

実データでは踏めない / 踏んでも気づけない経路をここで押さえる:

    - 既知の SF を注入した合成走行から x̂ が **解析的に** 回収できること
    - D_wheel が台形則であること。`/vehicle/status/velocity_status` の
      「≒51 Hz × 2 通」(実装 #1 の申し送り) を再現し、**2 通にしても D_wheel が動かない**
      ことを確認する。点サンプリングや「サンプル数で割る」実装に変わると 2 倍ずれる
    - 窓を系列が跨いでいないときに外挿せず None を返すこと
    - a_long の 2 段集計。量子化 0.0102 m/s を入れると tick p90 が膨らみ、
      弧長ビン平均でそれが落ちること (2 段目を省いた実装の検出器)
    - V5: 横位置レンジが qc 基準と block 基準で桁で変わること
    - 通過が取れない区間も found=False の行として返ること (V7 の前提)
    - passes.csv / trace.csv の列が row() / trace_rows() と食い違わないこと

    python3 test_sfagg_observable.py
"""

from __future__ import annotations

import math
import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import observable as sfobs  # noqa: E402
from sfagg import sections as sfsec  # noqa: E402

_FAILED: list[str] = []
T0 = 1_700_000_000_000_000_000


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


# ---------------------------------------------------------------------------
# 合成データ
# ---------------------------------------------------------------------------
def straight_section(sid: str = "sf_001", length: float = 200.0, step: float = 5.0,
                     heading: float = 0.0) -> sfsec.Section:
    n = int(round(length / step)) + 1
    P = np.array([[step * i * math.cos(heading), step * i * math.sin(heading), 4.0]
                  for i in range(n)])
    return sfsec.Section(section_id=sid, lanelet_ids=["1"], heading_rad=heading,
                         length_m=length, polyline=P, arc=sfsec.polyline_arc(P))


def straight_signals(sf: float = 0.9959749935162547, v_pose: float = 10.0,
                     pose_hz: float = 10.0, vel_hz: float = 100.0, imu_hz: float = 200.0,
                     x0: float = -30.0, x1: float = 230.0, lat: float = 0.0,
                     duplicate_velocity: bool = False, quantize: float = 0.0,
                     wz: float = 0.0, env: int = 0) -> sfobs.RunSignals:
    """等速直線。pose は v_pose、車輪速は v_pose/sf で回す -> x̂ は厳密に sf になる。"""
    dur = (x1 - x0) / v_pose
    n_p = int(round(dur * pose_hz)) + 1
    tp = T0 + (np.arange(n_p) * (1e9 / pose_hz)).astype(np.int64)
    xs = x0 + v_pose * np.arange(n_p) / pose_hz
    xy = np.column_stack([xs, np.full(n_p, lat)])

    n_v = int(round(dur * vel_hz)) + 1
    tv = T0 + (np.arange(n_v) * (1e9 / vel_hz)).astype(np.int64)
    vv = np.full(n_v, v_pose / sf)
    if quantize > 0:
        # 量子化は **速度が動いているとき** にしか階段を作らない。実走行の巡航と同じく
        # ゆっくりした揺れ (±0.02 m/s / 周期 30 s、真の |a| <= 0.0042 m/s^2) と
        # 量子化より小さい微細な揺らぎを入れて、量子化レベルを頻繁に跨がせる。
        # 揺らぎを入れないと 0.3 s 差分がほぼ全部ちょうど 0 になり、tick の p90 が
        # 0 に落ちてしまう (実走行では起きない状態)。
        rs = np.random.RandomState(20260904)
        vv = (vv + 0.02 * np.sin(2 * np.pi * np.arange(n_v) / vel_hz / 30.0)
              + rs.normal(0.0, 0.004, n_v))
        vv = np.round(vv / quantize) * quantize
    if duplicate_velocity:
        # 実 bag と同じ「0.5 ms 後ろに同じ値をもう 1 通」。台形則なら面積は動かない。
        tv = np.repeat(tv, 2); tv[1::2] += 500_000
        vv = np.repeat(vv, 2)

    n_i = int(round(dur * imu_hz)) + 1
    ti = T0 + (np.arange(n_i) * (1e9 / imu_hz)).astype(np.int64)
    return sfobs.RunSignals(
        t_pose_ns=tp, xy=xy, z=np.full(n_p, 4.0), yaw=np.zeros(n_p), pitch=np.zeros(n_p),
        t_vel_ns=tv, v_wheel=vv,
        t_imu_ns=ti, wz=np.full(n_i, wz),
        t_ndt_ns=tp, ndt_long=np.full(n_p, 0.05), ndt_lat=np.full(n_p, -0.02),
        env_id=np.full(n_p, env, np.int32))


def one(sec, sig, params=None, obs=None) -> sfobs.PassObservable:
    # `params` は **窓の確定と δ の両方**に要る (Phase A で δ が観測量に入った)。
    params = params or sfsec.AggregationParams()
    w = sfsec.extract_pass(sec, sig.t_pose_ns, sig.xy, params)
    return sfobs.compute_pass(sec, w, sig, obs, run_id="synth", weight=1.0,
                              params=params)


# ---------------------------------------------------------------------------
# 1. D_wheel (台形則)
# ---------------------------------------------------------------------------
def test_integrate_velocity() -> None:
    print("[1] integrate_velocity")
    t = T0 + (np.arange(101) * 10_000_000).astype(np.int64)   # 100 Hz, 1.0 s
    v = np.full(101, 8.0)
    d = sfobs.integrate_velocity(t, v, T0 + 100_000_000, T0 + 900_000_000)
    check("等速 8 m/s × 0.8 s = 6.4 m", abs(d - 6.4) < 1e-9, f"{d:.12f}")

    # 線形ランプ: v = 5 + 2*(t-t0)。[0.2, 0.8] の積分は 5*0.6 + 2*(0.8²-0.2²)/2 = 3.6
    ts = (t - T0) * 1e-9
    vr = 5.0 + 2.0 * ts
    d = sfobs.integrate_velocity(t, vr, T0 + 200_000_000, T0 + 800_000_000)
    check("線形ランプの解析値 3.6 m", abs(d - 3.6) < 1e-6, f"{d:.9f}")

    check("窓が系列より前 -> None (外挿しない)",
          sfobs.integrate_velocity(t, v, T0 - 10**9, T0 + 10**8) is None)
    check("窓が系列より後 -> None",
          sfobs.integrate_velocity(t, v, T0 + 9 * 10**8, T0 + 2 * 10**9) is None)
    check("窓の幅が 0 -> None",
          sfobs.integrate_velocity(t, v, T0 + 5 * 10**8, T0 + 5 * 10**8) is None)

    # stamp が完全に重複していても 0 除算で nan を出さない
    t2 = np.repeat(t, 2)
    v2 = np.repeat(v, 2)
    d = sfobs.integrate_velocity(t2, v2, T0 + 100_000_000, T0 + 900_000_000)
    check("stamp 完全重複でも nan にならない", d is not None and abs(d - 6.4) < 1e-9,
          f"{d}")


# ---------------------------------------------------------------------------
# 2. 既知 SF の回収
# ---------------------------------------------------------------------------
def test_known_sf() -> None:
    print("\n[2] 既知 SF の回収")
    sf = 0.9959749935162547
    sec = straight_section()
    sig = straight_signals(sf=sf)
    o = one(sec, sig)
    # 回収誤差の下限は窓端の時刻量子化で決まる。sfagg.sections の cross() が
    # 補間時刻を float64 の絶対 ns で返すので、1.7e18 ns では分解能が 256 ns に落ちる
    # (実装 #1 が bagio で潰したのと同じ事象が、窓の端だけに残っている)。
    # 19.9 s の窓では 256/19.9e9 = 1.3e-8 の相対誤差にあたる。**0.02% 目標の 4 桁下**
    # なので実害は無いが、隠さずここで境界として押さえる (下記「実装 #3 の残件」)。
    quant = 256e-9 / o["duration_s"]
    check("x̂ (端点) が注入した SF を 1e-7 で回収", abs(o["x_hat_arc"] - sf) < 1e-7,
          f"{o['x_hat_arc']:.12f} vs {sf:.12f}")
    check("回収誤差が窓端の 256 ns 量子化で説明できる", abs(o["x_hat_arc"] - sf) <= 2 * quant,
          f"誤差 {abs(o['x_hat_arc'] - sf):.2e} / 量子化由来 {quant:.2e}")
    # **主の観測量 (Phase A)。許容差は端点とは別の誤差モデルで決まる。**
    # 回帰は境界補間した端点を使わず、pose の生 stamp (int64) と台形則だけで決まるので、
    # 上の 256 ns 量子化は効かない。残るのは lstsq を通る float64 の丸めだけで、
    # 条件数 (切片つき・スパン 199 m) を掛けても 1e-13 の水準。**旧 1e-7 は流用しない。**
    check("x̂ (回帰) が注入した SF を 1e-13 で回収 —— 端点より 5 桁良い",
          abs(o["x_hat_regress_arc"] - sf) < 1e-13,
          f"{o['x_hat_regress_arc']:.15f} (誤差 {abs(o['x_hat_regress_arc'] - sf):.1e} "
          f"vs 端点 {abs(o['x_hat_arc'] - sf):.1e})")
    check("回帰は端点補間を使わないので 256 ns 量子化が効かない",
          abs(o["x_hat_regress_arc"] - sf) < quant / 100.0,
          f"誤差 {abs(o['x_hat_regress_arc'] - sf):.1e} << 量子化 {quant:.1e}")
    check("直線なので投影分子でも同じ値",
          abs(o["x_hat_regress"] - o["x_hat_regress_arc"]) < 1e-13
          and abs(o["regress_gap_pct"]) < 1e-11, f"{o['regress_gap_pct']:+.3e}%")
    check("回帰に入った pose 本数 = 窓内 pose 本数",
          o["regress_n_poses"] == o["n_poses"], f"{o['regress_n_poses']} / {o['n_poses']}")
    check("等速直線なら切片も残差もほぼ 0",
          abs(o["regress_intercept_m"]) < 1e-9 and o["regress_resid_rms_m"] < 1e-9,
          f"切片 {o['regress_intercept_m']:.2e} m / 残差 {o['regress_resid_rms_m']:.2e} m")
    check("窓長が理論値 19.9 s から 512 ns 以内",
          abs(o["duration_s"] - 19.9) < 512e-9, f"ずれ {o['duration_s'] - 19.9:.3e} s")
    check("直線なので弧長 = 弦長", abs(o["arc_chord_pct"]) < 1e-9,
          f"{o['arc_chord_pct']:.3e}%")
    check("D_arc = L - 2*eps = 199.0", abs(o["d_arc_m"] - 199.0) < 1e-9,
          f"{o['d_arc_m']:.9f}")
    check("窓長 = 199 / 10 = 19.9 s", abs(o["duration_s"] - 19.9) < 1e-6,
          f"{o['duration_s']:.6f}")
    check("被覆 1.000", abs(o["coverage"] - 1.0) < 1e-9, f"{o['coverage']:.6f}")
    check("env_all_zero", o["env_all_zero"] is True)
    check("v_mean が車輪速に一致", abs(o["v_mean"] - 10.0 / sf) < 1e-6, f"{o['v_mean']:.6f}")

    o2 = one(sec, straight_signals(sf=sf, env=1))
    check("env が 1 なら env_all_zero=False", o2["env_all_zero"] is False, o2["env_hist"])


# ---------------------------------------------------------------------------
# 2b. 回帰推定量そのもの (Phase A)
# ---------------------------------------------------------------------------
def test_regress_estimator() -> None:
    """**なぜ端点から乗り換えたのか**が本題 (doc §16 / §18.1)。

    端点推定量は窓内に pose が何本あっても両端 2 本でしか決まっていないので、
    窓端の縦オフセット差 Δe が丸ごと x̂ に乗る (σ ~ k_end/(D√S))。窓内の全 pose で
    回帰すると k_end が 3.55〜3.75 cm -> 2.30〜2.70 cm に下がる。
    **1.5 倍で頭打ち**なのは自己相関ではなく共線性 —— e(s) のうち s に線形な成分は
    「x が違う」ことと区別できずフィットに吸収される。だから GLS も頑健回帰も勝たない。
    """
    print("\n[2b] 回帰推定量 (Phase A の利得そのもの)")
    sf = 0.9959749935162547
    sec = straight_section()

    # (a) pose ノイズを入れて散らばりを比べる。**これが乗り換えの理由**。
    rs = np.random.RandomState(20260911)
    ea, er = [], []
    for _ in range(80):
        sig = straight_signals(sf=sf)
        sig.xy[:, 0] += rs.normal(0.0, 0.03, len(sig.xy))   # 縦 3 cm
        sig.xy[:, 1] += rs.normal(0.0, 0.03, len(sig.xy))   # 横 3 cm
        o = one(sec, sig)
        ea.append(o["x_hat_arc"]); er.append(o["x_hat_regress_arc"])
    ea, er = np.array(ea), np.array(er)
    sa, sr = float(ea.std(ddof=1)), float(er.std(ddof=1))
    check("回帰のほうが散らばりが小さい", sr < sa,
          f"端点 {100 * sa:.4f}% -> 回帰 {100 * sr:.4f}%")
    # 実測の k_end 比 (3.55〜3.75 -> 2.30〜2.70 cm) は 1.3〜1.6 倍。合成でも同じ幅に
    # 入ること。**2 倍を超えたら疑う** —— 共線性の頭打ちを超えており、合成データの
    # ほうが実走行より素直すぎる (= この検出器が実態を測っていない) 印。
    check("改善は 1.3〜1.6 倍 (共線性で頭打ち。doc §18.3)",
          1.3 <= sa / sr <= 1.6, f"{sa / sr:.2f} 倍")
    # 弧長膨張は**分子の流儀**の話で、推定量の話ではない。両方に同じだけ乗る。
    check("弧長膨張のバイアスは両方に同じだけ乗る (推定量では消えない)",
          abs((ea.mean() - er.mean()) / sf) < 0.1 * abs((ea.mean() - sf) / sf)
          and ea.mean() > sf,
          f"端点 {100 * (ea.mean() - sf) / sf:+.4f}% / "
          f"回帰 {100 * (er.mean() - sf) / sf:+.4f}%")

    # (b) pose が足りない窓では推定しない (nan を出す。found は落とさない)
    sparse = straight_signals(sf=sf, pose_hz=0.4)          # 19.9 s に 8 本
    # 0.4 Hz は実装 #14 の `max_block_gap_s` (0.5 s) より粗いので、そのままだと
    # pose 1 本ごとに塊が切れて窓が立たない。ここで見たいのは回帰の min_poses
    # ガードであって塊の切り方ではないので、この fixture に限り時間分割を切る
    # (実 pose は 10 Hz。0.5 s は 5 周期ぶんで、実データが掛かることはない)。
    o = one(sec, sparse, sfsec.AggregationParams(max_block_gap_s=0.0))
    check("窓内 pose が min_poses (10) 未満なら回帰は nan",
          o["regress_n_poses"] == 0 and math.isnan(o["x_hat_regress_arc"]),
          f"n_poses={o['n_poses']} regress_n_poses={o['regress_n_poses']}")
    check("端点推定量のほうは出る (2 本あれば決まるので)",
          math.isfinite(o["x_hat_arc"]), f"{o['x_hat_arc']:.6f}")
    # Stage 2 の `x_hat_finite` がこれを拾って区間を落とす。ここでは列の性質だけ見る。
    check("min_poses は定数として公開されている",
          sfobs.DEFAULT_MIN_REGRESS_POSES == 10)

    # (c) 車輪速の 2 通重複 (実質 50 Hz) でも動かない —— 回帰は pose ごとに
    #     `integrate_velocity` を呼ぶので、**台形則の重複 stamp 耐性**がそのまま要る
    #     (計画書 §2.7-4)。
    a = one(sec, straight_signals(sf=sf))
    b = one(sec, straight_signals(sf=sf, duplicate_velocity=True))
    check("2 通重複でも回帰の x̂ が 1e-12 以内で一致",
          abs(a["x_hat_regress_arc"] - b["x_hat_regress_arc"]) < 1e-12,
          f"{a['x_hat_regress_arc']:.12f} vs {b['x_hat_regress_arc']:.12f}")

    # (d) 分子の流儀の差 `regress` − `regress_arc` が **構成ドリフトの検出器** として
    #     使えること (計画書 §2.3 / §7-4)。投影分子は横方向の動きを落とすので、
    #     経路が横に動いた量に応じて必ず小さく出る。
    #
    #     **どちらの分子が物理的に正しいかは、この合成データでは判定できない。**
    #     ここの車輪速は直線経路から作っていて「蛇行したぶん車輪が余計に回る」を
    #     再現していないので、真値に近いのは構造的に投影分子のほうになる。
    #     arc を採る根拠 (車輪は実経路を回す) は物理の議論で、実測のバイアスは
    #     doc §18.2 (arc +0.017% / proj −0.026%)。ここで見るのは**検出器としての
    #     応答**だけ —— 素通しで出てくること、振幅に単調に効くこと。
    def swerve_gap(amp: float) -> float:
        sig = straight_signals(sf=sf)
        n = len(sig.xy)
        sig.xy[:, 1] += amp * np.sin(2 * np.pi * np.arange(n) / 12.0)
        return one(sec, sig)["regress_gap_pct"]

    g0, g1, g2 = swerve_gap(0.0), swerve_gap(0.25), swerve_gap(0.50)
    check("直線なら検出器はゼロ", abs(g0) < 1e-11, f"{g0:+.3e}%")
    check("横に動くと投影分子が小さく出る (gap < 0)", g1 < 0 and g2 < 0,
          f"±25 cm {g1:+.4f}% / ±50 cm {g2:+.4f}%")
    check("振幅を倍にすると gap は単調に大きくなる (検出器として使える)",
          g2 < g1, f"{g1:+.4f}% -> {g2:+.4f}%")


# ---------------------------------------------------------------------------
# 3. 車輪速の 2 通重複 (実装 #1 の申し送り)
# ---------------------------------------------------------------------------
def test_duplicate_velocity() -> None:
    print("\n[3] 車輪速の 2 通重複でも D_wheel が動かない")
    sec = straight_section()
    a = one(sec, straight_signals())
    b = one(sec, straight_signals(duplicate_velocity=True))
    check("D_wheel が 1e-6 m 以内で一致", abs(a["d_wheel_m"] - b["d_wheel_m"]) < 1e-6,
          f"{a['d_wheel_m']:.9f} vs {b['d_wheel_m']:.9f}")
    check("メッセージ数はほぼ 2 倍になる", b["n_vel_samples"] >= 1.9 * a["n_vel_samples"],
          f"{a['n_vel_samples']} -> {b['n_vel_samples']}")
    naive = b["n_vel_samples"] / a["n_vel_samples"]
    check("「サンプル数で割る」実装なら 2 倍ずれると分かる形になっている", naive > 1.9,
          f"比 {naive:.2f} (n_vel_samples は有効サンプル数ではない)")


# ---------------------------------------------------------------------------
# 4. a_long の 2 段集計
# ---------------------------------------------------------------------------
def test_a_long() -> None:
    print("\n[4] a_long の 2 段集計 (量子化の吸収)")
    sec = straight_section()
    o = one(sec, straight_signals(quantize=0.0102))
    # 注入した揺れの真の加速度は |a| <= 0.0042 m/s^2。ビン平均を通した p90 はこの水準に
    # 収まり、tick のままだと量子化 0.0102/0.3 = 0.034 m/s^2 の見かけの加速度が乗る。
    check("ビン平均の p90 が量子化由来 0.034 m/s^2 より十分小さい", o["a_long_p90"] < 0.02,
          f"{o['a_long_p90']:.4f} m/s^2 (真の |a| <= 0.0042)")
    check("2 段目を省いた tick p90 は量子化で膨らむ",
          o["a_long_p90_tick"] > 3.0 * o["a_long_p90"],
          f"tick {o['a_long_p90_tick']:.4f} vs bins {o['a_long_p90']:.4f} "
          f"({o['a_long_p90_tick'] / o['a_long_p90']:.2f} 倍)")
    o0 = one(sec, straight_signals())
    check("量子化なしなら両方ほぼ 0", o0["a_long_p90_tick"] < 1e-6 and o0["a_long_p90"] < 1e-6,
          f"tick {o0['a_long_p90_tick']:.2e} / bins {o0['a_long_p90']:.2e}")


# ---------------------------------------------------------------------------
# 5. V5: クランプ試料の除去
# ---------------------------------------------------------------------------
def test_v5_clamp() -> None:
    print("\n[5] V5 クランプ試料の除去 (実装忘れの検出器)")
    # 隣の車線から合流してくる走行。合流部の pose は横 8 m ゲートを通るので block に入るが、
    # 区間ポリラインへの投影は s=0 にクランプされる。
    sig = straight_signals(x0=-30.0)
    n_merge = 30
    sig.xy[:n_merge, 1] = np.linspace(7.5, 0.0, n_merge)
    sec = straight_section()
    o = one(sec, sig)
    check("qc 基準の横位置レンジはほぼ 0", o["lat_range_m"] < 0.01,
          f"{o['lat_range_m']:.3f} m")
    check("block 基準では合流部が入って桁で変わる", o["lat_range_block_m"] > 5.0,
          f"{o['lat_range_block_m']:.3f} m")
    check("x̂ (端点) は合流部に汚されない (窓の外なので)",
          abs(o["x_hat_arc"] - 0.9959749935162547) < 1e-7, f"{o['x_hat_arc']:.9f}")
    # 回帰は窓内の pose だけを使うので、合流部が窓の外なら**同じく効かない**。
    # ここが動いたら「回帰が窓の外の pose を拾っている」= 窓の切り方を壊した印。
    check("x̂ (回帰) も合流部に汚されない",
          abs(o["x_hat_regress_arc"] - 0.9959749935162547) < 1e-13,
          f"{o['x_hat_regress_arc']:.12f}")


# ---------------------------------------------------------------------------
# 6. 通過が取れないとき
# ---------------------------------------------------------------------------
def test_not_found() -> None:
    print("\n[6] 通過が取れない / 車輪速が窓を覆わない")
    sec = straight_section()
    # 区間から 20 m 横にずれた走行 -> 横ゲート 8 m に入らない
    o = one(sec, straight_signals(lat=20.0))
    check("横に外れた走行は found=False", not o.found, o.reason)
    check("found=False でも row() が全列を持つ",
          set(o.row()) == set(sfobs.PASSES_COLUMNS))
    check("found=False でも weight / length は入る", o.row()["weight"] == 1.0)

    # 車輪速が窓の後半にしか無い -> 外挿せず棄却
    sig = straight_signals()
    keep = sig.t_vel_ns > T0 + 15 * 10**9
    sig.t_vel_ns, sig.v_wheel = sig.t_vel_ns[keep], sig.v_wheel[keep]
    o = one(sec, sig)
    check("車輪速が窓を覆わなければ velocity_window_not_covered",
          not o.found and o.reason == "velocity_window_not_covered", o.reason)

    # SectionSet 経由でも「取れなかった区間」が行として返る (V7 の前提)
    ss = _synth_sectionset()
    out = sfobs.compute_run(ss, straight_signals(lat=20.0), run_id="synth")
    check("compute_run は取れなかった区間も行を返す", len(out) == len(ss),
          f"{len(out)} 行 / {len(ss)} 区間")


def _synth_sectionset() -> sfsec.SectionSet:
    secs = [straight_section("sf_001", 200.0), straight_section("sf_002", 100.0)]
    doc = {"meta": {"aggregation": sfsec.DEFAULT_AGGREGATION}, "sections": []}
    return sfsec.SectionSet(sections=secs, doc=doc)


# ---------------------------------------------------------------------------
# 7. 曲線での弧長 vs 弦長
# ---------------------------------------------------------------------------
def test_arc_vs_chord() -> None:
    print("\n[7] 曲線での弧長 vs 弦長")
    # 半径 R の円弧を通る。弧長 s に対し弦長は 2R sin(s/2R)。
    R, span = 500.0, 100.0
    th = np.linspace(0.0, span / R, 21)
    P = np.column_stack([R * np.sin(th), R * (1 - np.cos(th)), np.full(len(th), 4.0)])
    sec = sfsec.Section(section_id="curve", lanelet_ids=[], heading_rad=0.0,
                        length_m=span, polyline=P, arc=sfsec.polyline_arc(P))
    v = 10.0
    n = 200
    s = np.linspace(-20.0, span + 20.0, n)
    a = s / R
    xy = np.column_stack([R * np.sin(a), R * (1 - np.cos(a))])
    tp = T0 + (np.arange(n) * ((s[1] - s[0]) / v * 1e9)).astype(np.int64)
    dur = (s[-1] - s[0]) / v
    n_v = int(dur * 100) + 1
    tv = T0 + (np.arange(n_v) * 1e7).astype(np.int64)
    sig = sfobs.RunSignals(t_pose_ns=tp, xy=xy, z=np.full(n, 4.0), yaw=a, pitch=np.zeros(n),
                           t_vel_ns=tv, v_wheel=np.full(n_v, v))
    o = one(sec, sig, sfsec.AggregationParams(max_dheading_deg=60.0))
    L = o["d_arc_m"]
    want = 100.0 * (L / 2 / R) / math.sin(L / 2 / R) - 100.0
    check("arc − chord が円弧の解析値に一致 (0.1% 相対)",
          abs(o["arc_chord_pct"] - want) < 0.1 * abs(want),
          f"{o['arc_chord_pct']:.4f}% vs 解析 {want:.4f}%")
    check("弧長 > 弦長", o["d_arc_m"] > o["d_chord_m"])


# ---------------------------------------------------------------------------
# 8. QC 指標と trace
# ---------------------------------------------------------------------------
def test_qc_and_trace() -> None:
    print("\n[8] QC 指標と trace")
    sec = straight_section()
    sig = straight_signals(wz=0.02)
    o = one(sec, sig)
    check("wz_abs_max が注入値", abs(o["wz_abs_max"] - 0.02) < 1e-12, f"{o['wz_abs_max']}")
    check("ノードのゲート 0.0105 の超過率が 100%",
          abs(o["wz_over_node_gate_frac"] - 1.0) < 1e-12)
    check("ndt_long_mean / absmax", abs(o["ndt_long_mean"] - 0.05) < 1e-12
          and abs(o["ndt_lat_absmax"] - 0.02) < 1e-12)
    check("ndt_present", o["ndt_present"] is True)
    check("等速なので step 残差 ~ 0", o["ndt_step_resid_std_mm"] < 1e-6,
          f"{o['ndt_step_resid_std_mm']:.3e} mm")
    check("row() の列が PASSES_COLUMNS と一致", set(o.row()) == set(sfobs.PASSES_COLUMNS))
    check("row() に None の取りこぼしが無い",
          all(o.row()[c] is not None for c in sfobs.PASSES_COLUMNS))

    rows = sfobs.trace_rows(sec, o.window, sig)
    srcs = {r["src"] for r in rows}
    check("trace に 4 系列が出る", srcs == {"pose", "vel", "imu", "ndt"}, str(sorted(srcs)))
    check("trace の列が TRACE_COLUMNS に収まる",
          all(set(r) <= set(sfobs.TRACE_COLUMNS) for r in rows))
    check("trace は時刻昇順", all(a["t_ns"] <= b["t_ns"] for a, b in zip(rows, rows[1:])))
    n_pose = sum(1 for r in rows if r["src"] == "pose")
    check("trace の pose 行数 = n_poses", n_pose == o["n_poses"], f"{n_pose}")
    check("pose 行に投影と env が入る",
          all(r.get("s_along") is not None and r.get("environment_id") == 0
              for r in rows if r["src"] == "pose"))


# ---------------------------------------------------------------------------
# 9. quaternion
# ---------------------------------------------------------------------------
def test_quat() -> None:
    print("\n[9] quat_to_yaw_pitch")
    y, p = sfobs.quat_to_yaw_pitch([0.0], [0.0], [0.0], [1.0])
    check("単位 quaternion -> yaw 0 / pitch 0", abs(y[0]) < 1e-12 and abs(p[0]) < 1e-12)
    a = math.radians(30.0)
    y, p = sfobs.quat_to_yaw_pitch([0.0], [0.0], [math.sin(a / 2)], [math.cos(a / 2)])
    check("z 軸 30 deg -> yaw 30 deg", abs(math.degrees(y[0]) - 30.0) < 1e-9)
    b = math.radians(-5.0)
    y, p = sfobs.quat_to_yaw_pitch([0.0], [math.sin(b / 2)], [0.0], [math.cos(b / 2)])
    check("y 軸 -5 deg -> pitch -5 deg", abs(math.degrees(p[0]) + 5.0) < 1e-9)


# ---------------------------------------------------------------------------
# 10. 加重統計
# ---------------------------------------------------------------------------
def test_stats() -> None:
    print("\n[10] 加重統計")
    w = np.array([0.5, 0.3, 0.2])
    x = np.array([1.0, 2.0, 3.0])
    check("加重平均", abs(sfobs.weighted_mean(x, w) - 1.7) < 1e-12)
    check("実効独立本数 (等重み 9 本) = 9",
          abs(sfobs.n_eff_weights(np.full(9, 1 / 9)) - 9.0) < 1e-9)
    check("実効独立本数 (偏った重み) < 本数", sfobs.n_eff_weights(w) < 3.0,
          f"{sfobs.n_eff_weights(w):.2f}")
    check("SE は n<2 で nan", math.isnan(sfobs.weighted_se([1.0], [1.0])))


# ---------------------------------------------------------------------------
# 11. bagio.RunData からの橋渡し (合成 .db3)
# ---------------------------------------------------------------------------
def test_from_run(tmp: Path) -> None:
    print("\n[11] RunSignals.from_run (合成 .db3)")
    import test_sfagg_bagio as tb  # noqa: PLC0415  合成 bag の書き出しを流用

    from sfagg import bagio  # noqa: PLC0415

    d = tb.full_bag(tmp / "run_synth", n=50)
    run = bagio.open_run(str(d)).load()
    sig = sfobs.RunSignals.from_run(run, env_id=np.zeros(len(run.pose), np.int32))
    check("pose 件数", sig.n_pose == 50)
    check("xy が pose と一致", sig.xy[7, 0] == 7.0 and sig.xy[7, 1] == 14.0)
    check("車輪速が velocity と一致", abs(sig.v_wheel[3] - 10.03) < 1e-5, f"{sig.v_wheel[3]}")
    check("IMU wz", abs(sig.wz[4] - 0.004) < 1e-9)
    check("ndt が読める", sig.has_ndt and abs(sig.ndt_long[5] - 0.05) < 1e-9)

    d2 = tb.full_bag(tmp / "run_no_ndt", n=50, with_ndt=False)
    run2 = bagio.open_run(str(d2)).load()
    sig2 = sfobs.RunSignals.from_run(run2)
    check("ndt が欠けても例外にならない (P2 の判断は Stage 2)", not sig2.has_ndt)
    check("env_id 未指定なら env_all_zero は立たない", sig2.env_id is None)


def ramp_signals(sf: float, v0: float = 12.0, a: float = 0.1, delta_s: float = 0.0,
                 pose_hz: float = 10.0, vel_hz: float = 100.0,
                 x0: float = -30.0, x1: float = 230.0) -> sfobs.RunSignals:
    """等加速直線 + **車輪速だけ δ 秒遅れて stamp される** 合成走行 (実装 #4)。

    pose は真の運動 x(t) = x0 + v0 t + a t²/2。車輪速は `v_true(t - δ) / sf` を時刻 t の
    値として報告する。v が時間の 1 次式なので

        ∫ v_true(t-δ) dt = D_arc - δ·Δv        (厳密)

    となり、x̂ = D_arc/D_wheel = sf / (1 - δ·Δv/D_arc)。δ > 0 かつ減速 (Δv < 0) なら
    x̂ は sf より小さく出る。これが doc §7 の系統誤差そのもの。
    """
    dur_max = 60.0
    n_p = int(dur_max * pose_hz)
    tp_s = np.arange(n_p) / pose_hz
    xs = x0 + v0 * tp_s + 0.5 * a * tp_s ** 2
    keep = xs <= x1 + 20.0
    tp_s, xs = tp_s[keep], xs[keep]
    n_p = len(tp_s)
    tp = T0 + (tp_s * 1e9).astype(np.int64)
    xy = np.column_stack([xs, np.zeros(n_p)])

    n_v = int(tp_s[-1] * vel_hz) + 1
    tv_s = np.arange(n_v) / vel_hz
    tv = T0 + (tv_s * 1e9).astype(np.int64)
    vv = (v0 + a * (tv_s - delta_s)) / sf

    n_i = int(tp_s[-1] * 200.0) + 1
    ti = T0 + (np.arange(n_i) / 200.0 * 1e9).astype(np.int64)
    return sfobs.RunSignals(
        t_pose_ns=tp, xy=xy, z=np.full(n_p, 4.0), yaw=np.zeros(n_p),
        pitch=np.zeros(n_p), t_vel_ns=tv, v_wheel=vv,
        t_imu_ns=ti, wz=np.zeros(n_i),
        t_ndt_ns=tp, ndt_long=np.full(n_p, 0.05), ndt_lat=np.full(n_p, -0.02),
        env_id=np.zeros(n_p, np.int32))


# ---------------------------------------------------------------------------
# 12. Δv/D と δ 補正 — **Phase A で観測量に昇格した**
# ---------------------------------------------------------------------------
def test_delta_columns() -> None:
    """実装 #4 では「δ は QC であって観測量ではない」ことを固定していた節。

    Phase A で反転した (計画書 §2.1 / doc §17): δ は `AggregationParams.delta_ms` に
    なり、Stage 1 が `x_hat_regress_arc` / `x_hat_regress` に**当てて書く**。
    ここで押さえるのは 4 つ —— (1) δ を構成に置くと回帰列が動く、(2) 端点列は動かない、
    (3) 未補正の値が `*_raw` に残る、(4) 当てた δ が `delta_ms_applied` に残る。
    """
    print("\n[12] Δv/D と δ 補正 (Phase A で観測量に昇格)")
    sf = 0.9959749935162547
    sec = straight_section()

    # (a) 等速なら Δv = 0。Δv/D 列が存在し、巡航区間では効かないこと
    o = one(sec, straight_signals(sf=sf))
    check("v_entry / v_exit / dv / dv_over_D が passes.csv の列にある",
          all(c in sfobs.PASSES_COLUMNS
              for c in ("v_entry", "v_exit", "dv", "dv_over_D")))
    check("Phase A の列が passes.csv にある",
          all(c in sfobs.PASSES_COLUMNS
              for c in ("x_hat_regress_arc", "x_hat_regress", "x_hat_regress_arc_raw",
                        "x_hat_regress_raw", "regress_gap_pct", "delta_ms_applied")))
    check("等速では dv ~= 0", abs(o["dv"]) < 1e-9, f"{o['dv']:.3e}")
    check("等速では δ 補正が恒等写像",
          abs(sfobs.delta_correct(o["x_hat_arc"], o["dv_over_D"], 0.0459)
              - o["x_hat_arc"]) < 1e-12)
    check("δ を構成に置いていなければ補正後 = 補正前",
          o["x_hat_regress_arc"] == o["x_hat_regress_arc_raw"]
          and math.isnan(o["delta_ms_applied"]))

    # (b) 減速 + δ 遅れ。x̂ がずれ、補正で真の sf に戻ること
    delta = 0.5      # 実測の 46 ms より大きくして、丸めではなく機構であることを見せる
    sig = ramp_signals(sf=sf, v0=14.0, a=-0.12, delta_s=delta)
    o = one(sec, sig)
    dv_true = o["v_exit"] - o["v_entry"]
    check("dv = v_exit - v_entry", abs(o["dv"] - dv_true) < 1e-12)
    check("dv_over_D の分母は車輪速積分 (公称長ではない)",
          abs(o["dv_over_D"] - o["dv"] / o["d_wheel_m"]) < 1e-15)
    check("減速 (Δv < 0)", o["dv"] < -1.0, f"Δv = {o['dv']:.3f} m/s")

    raw_err = abs(o["x_hat_arc"] - sf)
    corr = sfobs.delta_correct(o["x_hat_arc"], o["dv_over_D"], delta)
    corr_err = abs(corr - sf)
    check("δ 遅れで x̂ が sf からずれる", raw_err > 1e-3,
          f"x̂ {o['x_hat_arc']:.6f} vs sf {sf:.6f} (差 {100 * raw_err:.4f}%)")
    check("δ 補正で真の sf に戻る", corr_err < 1e-4 and corr_err < raw_err / 20,
          f"補正後 {corr:.6f} (残差 {100 * corr_err:.5f}%)")
    check("符号: δ>0 かつ減速なら x̂ は sf より小さく出る", o["x_hat_arc"] < sf)

    # (b2) **昇格そのもの** — 同じ信号を δ 入りの構成で通すと観測量が動く
    params = sfsec.AggregationParams(delta_ms=delta * 1e3)
    od = one(sec, sig, params=params)
    check("**反転**: δ を構成に置くと回帰列が動く",
          od["x_hat_regress_arc"] != od["x_hat_regress_arc_raw"],
          f"{od['x_hat_regress_arc_raw']:.9f} -> {od['x_hat_regress_arc']:.9f}")
    check("補正後は真の sf に寄る",
          abs(od["x_hat_regress_arc"] - sf) < abs(od["x_hat_regress_arc_raw"] - sf) / 20,
          f"残差 {100 * abs(od['x_hat_regress_arc'] - sf) / sf:.5f}%")
    check("**据え置き**: 端点列 (`x_hat_arc` / `x_hat_chord`) には当たらない",
          od["x_hat_arc"] == o["x_hat_arc"] and od["x_hat_chord"] == o["x_hat_chord"])
    check("未補正の値が `*_raw` に残る (δ を後から検算できる)",
          od["x_hat_regress_arc_raw"] == o["x_hat_regress_arc"]
          and od["x_hat_regress_raw"] == o["x_hat_regress"])
    check("当てた δ が `delta_ms_applied` に残る",
          od["delta_ms_applied"] == delta * 1e3, f"{od['delta_ms_applied']} ms")
    # Phase C-ex: 回帰列に当たる Δv/D は **回帰勾配** (`dv_over_D_reg`)。等加速なら端点式と近い
    check("Phase C-ex の列がある (`dv_over_D_reg` / `delta_model_applied`)",
          all(c in sfobs.PASSES_COLUMNS for c in ("dv_over_D_reg", "delta_model_applied"))
          and od["delta_model_applied"] == "regress_slope")
    check("等加速では回帰勾配 ≈ 端点 Δv/D (相対差 < 2%)",
          abs(od["dv_over_D_reg"] - od["dv_over_D"]) < 0.02 * abs(od["dv_over_D"]),
          f"reg {od['dv_over_D_reg']:+.6f} vs endpoint {od['dv_over_D']:+.6f}")
    check("`*_raw` + δ で補正後を再現できる (`dv_over_D_reg` で)",
          abs(sfobs.delta_correct(od["x_hat_regress_arc_raw"], od["dv_over_D_reg"], delta)
              - od["x_hat_regress_arc"]) < 1e-15)
    check("投影分子にも同じ δ が当たる",
          abs(sfobs.delta_correct(od["x_hat_regress_raw"], od["dv_over_D_reg"], delta)
              - od["x_hat_regress"]) < 1e-15)
    oe = one(sec, sig, params=sfsec.AggregationParams(delta_ms=delta * 1e3,
                                                        delta_model="endpoint"))
    check("`delta_model: endpoint` なら旧流儀 (端点 Δv/D) で当たる",
          abs(sfobs.delta_correct(oe["x_hat_regress_arc_raw"], oe["dv_over_D"], delta)
              - oe["x_hat_regress_arc"]) < 1e-15 and oe["delta_model_applied"] == "endpoint")
    # δ は **推定量に依らず後段で当たる** (計画書 §2.6)。同じ Δv/D なので、
    # 2 つの回帰列の相対差 (= 構成ドリフトの検出器) は δ で動かない。
    check("δ は検出器 `regress_gap_pct` を動かさない (後段で当たるため)",
          abs(od["regress_gap_pct"] - o["regress_gap_pct"]) < 1e-9,
          f"{o['regress_gap_pct']:+.6f}% -> {od['regress_gap_pct']:+.6f}%")

    # (c) 感度は δ 1 ms あたりの [%]
    s1ms = sfobs.delta_sensitivity_pct_per_ms(o["dv_over_D"])
    check("感度 × δ[ms] = バイアス [%]",
          abs(s1ms * (delta * 1e3)
              - 100.0 * sfobs.delta_bias_frac(o["dv_over_D"], delta)) < 1e-12,
          f"{s1ms:+.5f} %/ms")

    # (d) velocity_at は積分の窓端内挿と同じ流儀であること
    t = T0 + (np.arange(101) * 10_000_000).astype(np.int64)
    v = 5.0 + 2.0 * (t - T0) * 1e-9
    check("velocity_at が線形内挿",
          abs(sfobs.velocity_at(t, v, T0 + 155_000_000) - (5.0 + 2.0 * 0.155)) < 1e-12)
    check("velocity_at は範囲外で nan (外挿しない)",
          math.isnan(sfobs.velocity_at(t, v, T0 - 10 ** 9)))


def vshape_signals(sf: float, v0: float = 10.0, v_min: float = 8.5, v1: float = 11.0,
                   t_min: float = 8.0, t_end: float = 26.0, delta_s: float = 0.0,
                   pose_hz: float = 10.0, vel_hz: float = 100.0,
                   x0: float = -30.0) -> sfobs.RunSignals:
    """0721_151355 型: 短い減速 → 長い加速 (V 字、最小が窓の前寄り)。車輪速だけ δ 遅れて stamp。

    v_true(t) は t_min で折り返す区分線形。端点の Δv は (v1 − v0) だが、v を W で回帰した
    勾配はそれより大きい。端点式の δ 補正はここで過小補正になる (Phase C-ex §3.2)。
    """
    def v_true(t):
        t = np.asarray(t, float)
        return np.where(t < t_min, v0 + (v_min - v0) * t / t_min,
                        v_min + (v1 - v_min) * (t - t_min) / (t_end - t_min))
    tp_s = np.arange(int(t_end * pose_hz) + 1) / pose_hz
    # x(t) = x0 + ∫ v_true (台形則、pose 時刻は細かい格子で積分)
    fine = np.arange(0.0, t_end + 1e-9, 1e-3)
    xf = x0 + np.concatenate([[0.0], np.cumsum(0.5 * (v_true(fine[1:]) + v_true(fine[:-1])) * np.diff(fine))])
    xs = np.interp(tp_s, fine, xf)
    n_p = len(tp_s)
    tp = T0 + (tp_s * 1e9).astype(np.int64)
    xy = np.column_stack([xs, np.zeros(n_p)])
    tv_s = np.arange(int(t_end * vel_hz) + 1) / vel_hz
    tv = T0 + (tv_s * 1e9).astype(np.int64)
    vv = v_true(tv_s - delta_s) / sf
    n_i = int(t_end * 200.0) + 1
    ti = T0 + (np.arange(n_i) / 200.0 * 1e9).astype(np.int64)
    return sfobs.RunSignals(
        t_pose_ns=tp, xy=xy, z=np.full(n_p, 4.0), yaw=np.zeros(n_p),
        pitch=np.zeros(n_p), t_vel_ns=tv, v_wheel=vv,
        t_imu_ns=ti, wz=np.zeros(n_i),
        t_ndt_ns=tp, ndt_long=np.full(n_p, 0.05), ndt_lat=np.full(n_p, -0.02),
        env_id=np.zeros(n_p, np.int32))


def test_delta_vshape() -> None:
    """Phase C-ex §3.2: 速度が窓内で折り返すと端点式の δ 補正は過小補正になり、回帰勾配なら戻る。"""
    print("\n[13] δ 補正の当て方 — V 字プロファイル (Phase C-ex)")
    sf = 0.9959749935162547
    sec = straight_section()
    delta = 0.1
    sig = vshape_signals(sf=sf, delta_s=delta)
    o_raw = one(sec, sig)
    o_reg = one(sec, sig, params=sfsec.AggregationParams(delta_ms=delta * 1e3))
    o_end = one(sec, sig, params=sfsec.AggregationParams(delta_ms=delta * 1e3,
                                                          delta_model="endpoint"))
    check("V 字では回帰勾配が端点 Δv/D より大きい (同符号)",
          o_reg["dv_over_D_reg"] > 1.5 * o_reg["dv_over_D"] > 0,
          f"reg {o_reg['dv_over_D_reg']:+.5f} vs endpoint {o_reg['dv_over_D']:+.5f} /s")
    e_raw = abs(o_raw["x_hat_regress_arc_raw"] - sf) / sf
    e_reg = abs(o_reg["x_hat_regress_arc"] - sf) / sf
    e_end = abs(o_end["x_hat_regress_arc"] - sf) / sf
    check("δ 遅れで raw がずれる (> 0.05%)", e_raw > 5e-4, f"{100 * e_raw:.4f}%")
    check("端点式は過小補正 (残差が回帰勾配式の 3 倍以上)", e_end > 3 * e_reg,
          f"endpoint {100 * e_end:.4f}% vs regress_slope {100 * e_reg:.4f}%")
    check("回帰勾配式で真の sf に戻る (残差 < 0.03%)", e_reg < 3e-4, f"{100 * e_reg:.4f}%")
    check("端点列 (`x_hat_arc`) はどちらの当て方でも動かない",
          o_reg["x_hat_arc"] == o_raw["x_hat_arc"] == o_end["x_hat_arc"])


def main() -> int:
    tmp = Path(tempfile.mkdtemp(prefix="sfagg_observable_"))
    try:
        test_integrate_velocity()
        test_known_sf()
        test_regress_estimator()
        test_duplicate_velocity()
        test_a_long()
        test_v5_clamp()
        test_not_found()
        test_arc_vs_chord()
        test_qc_and_trace()
        test_quat()
        test_stats()
        test_from_run(tmp)
        test_delta_columns()
        test_delta_vshape()
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全て OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
