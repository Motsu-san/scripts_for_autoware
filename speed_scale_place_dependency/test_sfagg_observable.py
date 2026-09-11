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
    params = params or sfsec.AggregationParams()
    w = sfsec.extract_pass(sec, sig.t_pose_ns, sig.xy, params)
    return sfobs.compute_pass(sec, w, sig, obs, run_id="synth", weight=1.0)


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
    check("x̂ が注入した SF を 1e-7 で回収", abs(o["x_hat_arc"] - sf) < 1e-7,
          f"{o['x_hat_arc']:.12f} vs {sf:.12f}")
    check("回収誤差が窓端の 256 ns 量子化で説明できる", abs(o["x_hat_arc"] - sf) <= 2 * quant,
          f"誤差 {abs(o['x_hat_arc'] - sf):.2e} / 量子化由来 {quant:.2e}")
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
    check("x̂ は合流部に汚されない (窓の外なので)",
          abs(o["x_hat_arc"] - 0.9959749935162547) < 1e-7, f"{o['x_hat_arc']:.9f}")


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
# 12. Δv/D と δ 補正 (実装 #2 の passes.csv 移植 / 実装 #4)
# ---------------------------------------------------------------------------
def test_delta_columns() -> None:
    print("\n[12] Δv/D と δ 補正")
    sf = 0.9959749935162547
    sec = straight_section()

    # (a) 等速なら Δv = 0。Δv/D 列が存在し、巡航区間では効かないこと
    o = one(sec, straight_signals(sf=sf))
    check("v_entry / v_exit / dv / dv_over_D が passes.csv の列にある",
          all(c in sfobs.PASSES_COLUMNS
              for c in ("v_entry", "v_exit", "dv", "dv_over_D")))
    check("等速では dv ~= 0", abs(o["dv"]) < 1e-9, f"{o['dv']:.3e}")
    check("等速では δ 補正が恒等写像",
          abs(sfobs.delta_correct(o["x_hat_arc"], o["dv_over_D"], 0.0459)
              - o["x_hat_arc"]) < 1e-12)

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


def main() -> int:
    tmp = Path(tempfile.mkdtemp(prefix="sfagg_observable_"))
    try:
        test_integrate_velocity()
        test_known_sf()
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
