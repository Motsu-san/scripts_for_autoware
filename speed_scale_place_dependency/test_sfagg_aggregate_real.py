#!/usr/bin/env python3
"""実 bag 由来の passes.csv による Stage 2 の検証 (実装 #6 の V1 / V2 / V7)。

Stage 2 は ROS 非依存なので、**bag ではなく Stage 1 の出力**を入力に取る。

    sf_extract_run.py --bag <run1> --run-id 20260902_161231 --sections $S -o runs/
    sf_extract_run.py --bag <run2> --run-id 20260902_172304 --sections $S -o runs/
    python3 test_sfagg_aggregate_real.py --sections $S --runs runs/

見るもの:

    V1  x̂_run が設計 §検証の実測値 (run1 0.997044 / run2 0.996818) と 1e-6 で一致
        すること。区間別 x̂ と走行間差 (下表) も一致すること
    V1b 走行間差 std 0.0236% / ルート平均の加重SE 0.0072% / 実効独立本数 8.4 の再現
        — 実装 #0 が区間採点側で再現した 3 つの数字が、**走行代表値の層でも**
        同じ値になること
    V2  弧長 vs 弦長: 加重SE の差 < 0.002% (実測 0.0072% vs 0.0080%)、
        `arc − chord` の走行間の動きが 0.01% 未満 (pose ノイズ水準の変化の監視)
    P2  実 2 走行がどちらも採用され、各ゲートにどれだけ余裕があるか
    V7  使用区間集合の対称差が空。実 passes.csv から 1 区間削ると
        **読み込みの時点で拒否される**こと (合成でなく実データでの確認)
"""

from __future__ import annotations

import argparse
import json
import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sf_aggregate_run as s2  # noqa: E402
from sfagg import aggregate as sfagg2  # noqa: E402
from sfagg import observable as sfobs  # noqa: E402
from sfagg import sections as sfsec  # noqa: E402

# 設計 §検証 V1 の実測値 (弧長比・境界補間版 = **端点推定量**)。6 桁丸めなので突合は 1e-6。
#
# **Phase A で主の観測量が回帰 (`regress_arc`) に替わったが、この表は据え置く。**
# 端点推定量 `x_hat_arc` は値を変えずに残してあるので、`estimator="arc"` で引けば
# ここは通り続ける。**通り続けること自体が「窓の切り方を壊していない」ことの担保**
# (計画書 §2.4)。新観測量の golden は下の PA_* に別途置く。
V1_X_HAT_RUN = {"20260902_161231": 0.997044, "20260902_172304": 0.996818}
V1_BY_SECTION = {
    # section_id: (run1, run2, 差 [%])
    "sf_001": (0.997420, 0.997149, +0.0271),
    "sf_003": (0.997304, 0.997171, +0.0133),
    "sf_004": (0.997679, 0.997238, +0.0440),
    "sf_006": (0.996267, 0.996301, -0.0033),
    "sf_008": (0.996626, 0.996030, +0.0596),
    "sf_009": (0.997047, 0.997019, +0.0028),
    "sf_010": (0.997623, 0.997170, +0.0453),
    "sf_011": (0.996872, 0.996909, -0.0037),
    "sf_012": (0.995812, 0.995748, +0.0064),
}
V1_DIFF_STD_PCT = (0.0209, 0.0236)    # 設計 §検証 V1 の「走行間差 std」
V1_WEIGHTED_SE_PCT = (0.0072, 0.0080)  # 同「加重SE」(弧長側 / 弦長側)
V1_N_EFF = 8.4
V2_SE_GAP_PCT = 0.002                  # 弧長と弦長の SE 差の上限
V2_ARC_CHORD_DRIFT_PCT = 0.01          # `arc − chord` の走行間の動きの警告閾値

# --- Phase A の観測量 (`regress_arc` + δ) の実測値 ---------------------------
# 2026-09-11 に odaiba_rinkai の同じ 2 走行から取り直したもの。
# **この構成 (rinkai) には δ を入れていない** —— 45.9 ms は odaiba_shinagawa /
# 2026-07-23 / 別車両の値で、rinkai は別車両 UUID・別日なので測り直しが要る
# (計画書 §7-5。Phase A のスコープ外)。したがって以下は δ 無しの回帰の値。
PA_X_HAT_RUN = {"20260902_161231": 0.997224, "20260902_172304": 0.997061}
PA_BY_SECTION = {
    # section_id: (run1, run2)
    "sf_001": (0.997219, 0.997174),
    "sf_003": (0.997389, 0.997009),
    "sf_004": (0.998146, 0.997357),
    "sf_006": (0.996731, 0.996725),
    "sf_008": (0.997128, 0.997104),
    "sf_009": (0.997162, 0.997188),
    "sf_010": (0.997877, 0.997211),
    "sf_011": (0.996296, 0.996905),
    "sf_012": (0.996417, 0.996685),
}
# 端点からの動き [%]。**推定量を替えたことによる動き**で、δ は含まない。
PA_ENDPOINT_GAP_PCT = {"20260902_161231": +0.0180, "20260902_172304": +0.0244}
# **構成ドリフトの検出器**のベースライン (計画書 §7-4)。ルート固有の値なので、
# ここから外れたら「NDT ノイズが変わった / pose レートが変わった / 走り方が変わった」
# の印。doc §18.2 の odaiba_rinkai −0.028% と同じ量。
PA_REGRESS_GAP_PCT = -0.0256
PA_REGRESS_GAP_TOL = 0.005

_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def note(text: str) -> None:
    print(f"     {text}")


# ---------------------------------------------------------------------------
def load_runs(runs_dir: Path, ss: sfsec.SectionSet) -> dict:
    out = {}
    for p in sorted(runs_dir.glob("*.passes.csv")):
        tbl = sfagg2.load_passes(p)
        out[tbl.run_id] = tbl
    if not out:
        raise SystemExit(f"{runs_dir} に *.passes.csv が無い。先に sf_extract_run.py "
                         "を回すこと")
    for tbl in out.values():
        sfagg2.check_against_sections(tbl, ss)
    return out


# ---------------------------------------------------------------------------
def test_v1(tbls: dict, ss: sfsec.SectionSet) -> dict:
    """V1: x̂_run と区間別 x̂ の再現。"""
    print("\n[V1] 走行代表値 x̂_run と区間別 x̂ (**端点推定量**。窓を壊していないことの担保)")
    # **`estimator="arc"` を明示する。** 既定は Phase A で `regress_arc` になったが、
    # V1 の golden は端点の値なので、ここは端点で引く (上の V1_X_HAT_RUN の注記)。
    rv = {rid: sfagg2.run_value(t, ss, "arc") for rid, t in tbls.items()}

    for rid, r in rv.items():
        want = V1_X_HAT_RUN.get(rid)
        if want is None:
            note(f"{rid}: x̂_run {r.x_hat_run:.9f} (設計に実測値が無いので突合しない)")
            continue
        check(f"{rid}: x̂_run = {want} (1e-6)",
              abs(r.x_hat_run - want) < 1e-6, f"{r.x_hat_run:.9f}")

    if set(V1_X_HAT_RUN) <= set(rv):
        r1, r2 = rv["20260902_161231"], rv["20260902_172304"]
        print(f"\n  {'区間':>8} {'L':>6} {'w':>7} {'run1':>10} {'run2':>10} "
              f"{'差[%]':>8}  {'設計の差[%]':>10}")
        ok_sec, ok_diff = True, True
        for sid in ss.ids:
            a, b = r1.x_hat_by_section[sid], r2.x_hat_by_section[sid]
            d = (a - b) * 100.0
            wa, wb, wd = V1_BY_SECTION[sid]
            ok_sec &= abs(a - wa) < 1e-6 and abs(b - wb) < 1e-6
            ok_diff &= abs(d - wd) < 1e-4
            print(f"  {sid:>8} {ss[sid].length_m:6.0f} {r1.weights[sid]:7.4f} "
                  f"{a:10.6f} {b:10.6f} {d:+8.4f}  {wd:+10.4f}")
        check("区間別 x̂ が設計 V1 の表と 1e-6 で一致 (2 走行 x 9 区間)", ok_sec)
        check("区間別の走行間差が設計 V1 の表と 1e-4% で一致", ok_diff)
    return rv


def test_phase_a(tbls: dict, ss: sfsec.SectionSet) -> None:
    """Phase A: 主の観測量 (`regress_arc`) の実データ golden と 2 つの gap。

    V1 (端点) が通ることが「窓を壊していない」担保、ここが通ることが
    「新しい観測量が想定どおりの値を出している」担保。**役が違うので両方要る。**
    """
    print("\n[PA] Phase A の観測量 (regress_arc)")
    rv = {rid: sfagg2.run_value(t, ss) for rid, t in tbls.items()}
    check("既定の推定量が regress_arc",
          all(r.estimator == "regress_arc" for r in rv.values()))

    for rid, r in rv.items():
        want = PA_X_HAT_RUN.get(rid)
        if want is None:
            note(f"{rid}: x̂_run {r.x_hat_run:.9f} (golden が無いので突合しない)")
            continue
        check(f"{rid}: x̂_run (regress_arc) = {want} (1e-6)",
              abs(r.x_hat_run - want) < 1e-6, f"{r.x_hat_run:.9f}")

    if set(PA_X_HAT_RUN) <= set(rv):
        r1, r2 = rv["20260902_161231"], rv["20260902_172304"]
        ok = True
        print(f"\n  {'区間':>8} {'run1':>10} {'run2':>10} {'端点run1':>10} {'差[%]':>8}")
        for sid in ss.ids:
            a, b = r1.x_hat_by_section[sid], r2.x_hat_by_section[sid]
            wa, wb = PA_BY_SECTION[sid]
            ok &= abs(a - wa) < 1e-6 and abs(b - wb) < 1e-6
            e1 = float(tbls["20260902_161231"][sid].get("x_hat_arc"))
            print(f"  {sid:>8} {a:10.6f} {b:10.6f} {e1:10.6f} "
                  f"{100.0 * (a - e1) / e1:+8.4f}")
        check("区間別 x̂ (regress_arc) が golden と 1e-6 で一致 (2 走行 x 9 区間)", ok)

    # --- 端点からの動き。**δ を含まない** (δ 未補正どうしの比較) -------------
    for rid, r in rv.items():
        want = PA_ENDPOINT_GAP_PCT.get(rid)
        if want is None:
            continue
        check(f"{rid}: endpoint_gap = {want:+.4f}% (±0.002)",
              abs(r.endpoint_gap - want) < 0.002, f"{r.endpoint_gap:+.4f}%")

    # --- 構成ドリフトの検出器のベースライン (計画書 §7-4) ---------------------
    gaps = [r.regress_gap for r in rv.values()]
    check(f"regress_gap がベースライン {PA_REGRESS_GAP_PCT:+.4f}% の "
          f"±{PA_REGRESS_GAP_TOL} 以内 (ルート固有)",
          all(abs(g - PA_REGRESS_GAP_PCT) < PA_REGRESS_GAP_TOL for g in gaps),
          " / ".join(f"{g:+.4f}%" for g in gaps))
    note("ここから外れたら NDT ノイズ / pose レート / 走り方のどれかが変わった印。"
         "d_arc のバイアスは構成が変われば差分で相殺しないので、**これが唯一の歯止め**")

    # --- δ。この構成 (rinkai) には入れていない -------------------------------
    check("rinkai の構成には δ が入っていない (別車両・別日。測り直しが要る)",
          ss.aggregation.delta_ms is None)
    for rid, t in tbls.items():
        raw = [float(t[sid].get("x_hat_regress_arc_raw")) for sid in ss.ids]
        cor = [float(t[sid].get("x_hat_regress_arc")) for sid in ss.ids]
        check(f"{rid}: δ 未設定なので補正後 = 補正前", raw == cor)


def test_v1b(rv: dict, ss: sfsec.SectionSet) -> None:
    """V1b: 走行間差の統計 (std / 加重SE / 実効独立本数)。"""
    print("\n[V1b] 走行間差の統計")
    ids = list(ss.ids)
    w = np.array([rv[list(rv)[0]].weights[i] for i in ids])
    check(f"実効独立本数 (Σw)²/Σw² = {V1_N_EFF}",
          abs(sfobs.n_eff_weights(w) - V1_N_EFF) < 0.05,
          f"{sfobs.n_eff_weights(w):.2f}")

    if not set(V1_X_HAT_RUN) <= set(rv):
        note("2 走行そろっていないので走行間差は見ない")
        return
    r1, r2 = rv["20260902_161231"], rv["20260902_172304"]
    d = np.array([r1.x_hat_by_section[i] - r2.x_hat_by_section[i] for i in ids])
    std = float(d.std(ddof=1)) * 100.0
    se = sfobs.weighted_se(d, w) * 100.0
    lo, hi = V1_DIFF_STD_PCT
    check(f"走行間差 std が {lo}〜{hi}% に入る", lo <= std <= hi, f"{std:.4f}%")
    lo, hi = V1_WEIGHTED_SE_PCT
    check(f"走行間差の加重SE が {lo}〜{hi}% に入る", lo <= se <= hi, f"{se:.4f}%")
    dr = (r1.x_hat_run - r2.x_hat_run) * 100.0
    note(f"ルート平均の走行間差 {dr:+.4f}%  (加重SE {se:.4f}% の {abs(dr) / se:.1f} 倍)")
    note("この 2 走行の差が有意かどうかは Stage 3 の判定 (N=2 では σ_run を推定しない)")


def test_v2(tbls: dict, ss: sfsec.SectionSet) -> None:
    """V2: 弧長 vs 弦長。"""
    print("\n[V2] 弧長 vs 弦長")
    ids = list(ss.ids)
    arc = {rid: sfagg2.run_value(t, ss, "arc") for rid, t in tbls.items()}
    chord = {rid: sfagg2.run_value(t, ss, "chord") for rid, t in tbls.items()}

    for rid in tbls:
        a, c = arc[rid], chord[rid]
        note(f"{rid}: 弧長 {a.x_hat_run:.9f} / 弦長 {c.x_hat_run:.9f}  "
             f"arc-chord {a.arc_chord_gap:+.4f}%")

    if set(V1_X_HAT_RUN) <= set(tbls):
        w = np.array([arc[list(arc)[0]].weights[i] for i in ids])
        r1, r2 = "20260902_161231", "20260902_172304"
        se = {}
        for name, src in (("arc", arc), ("chord", chord)):
            d = np.array([src[r1].x_hat_by_section[i] - src[r2].x_hat_by_section[i]
                          for i in ids])
            se[name] = sfobs.weighted_se(d, w) * 100.0
        gap = abs(se["arc"] - se["chord"])
        check(f"弧長と弦長の加重SE の差 < {V2_SE_GAP_PCT}%", gap < V2_SE_GAP_PCT,
              f"{se['arc']:.4f}% vs {se['chord']:.4f}% (差 {gap:.4f}%)")

        drift = abs(arc[r1].arc_chord_gap - arc[r2].arc_chord_gap)
        check(f"`arc − chord` の走行間の動きが {V2_ARC_CHORD_DRIFT_PCT}% 未満",
              drift < V2_ARC_CHORD_DRIFT_PCT,
              f"{arc[r1].arc_chord_gap:+.4f}% -> {arc[r2].arc_chord_gap:+.4f}% "
              f"(動き {drift:.4f}%)")
        note("これが動いたら pose ノイズ水準が変わった合図 (弧長の上振れが差分で消えない)")


def test_p2(tbls: dict, ss: sfsec.SectionSet) -> dict:
    """P2: 実 2 走行の採否と各ゲートの余裕。"""
    print("\n[P2] 走行採否とゲートの余裕")
    params = ss.aggregation
    res = {rid: sfagg2.p2_verdict(t, params) for rid, t in tbls.items()}
    fell_on_lat_off = False
    for rid, p2 in res.items():
        check(f"{rid} は P2 合格", p2.verdict,
              "" if p2.verdict else f"落ちた区間 {p2.failed_sections} "
                                    f"{p2.gate_histogram()}")
        fell_on_lat_off |= (not p2.verdict
                            and "lat_off_med_m" in p2.gate_histogram())
    if fell_on_lat_off:
        # **Phase A とは無関係の既知の食い違い。** P2 のゲートは推定量に依らないので、
        # 観測量を端点に戻しても同じく落ちる。原因は 2 つが重なったこと:
        #   1. `max_lat_offset_m` (既定 1.75 m) と `lat_off_med_m` 列は実装 #4〜#6 で
        #      入った。このルートの passes.csv (旧 runs/) は**それより前**に作られて
        #      いて列が無く、ゲートが不活性だった
        #   2. odaiba_rinkai の区間ポリラインは実走行車線から 3.5〜7 m ずれている
        #      (並行車線の扱い。sf_003 +3.46 / sf_004 −3.72 / sf_009 −3.48 /
        #      sf_010 −7.07 m)
        # 決着は「並行車線の扱い」のトラック (区間定義を引き直すか、このルートだけ
        # `max_lat_offset_m` を構成で上げるか) で、**Phase A のスコープ外**。
        note("↑ lat_off_med_m はこのルートの区間ポリラインが実走行車線から "
             "3.5〜7 m ずれていること由来 (並行車線の扱い)。ゲート自体は実装 #4〜#6 で "
             "入ったもので、**Phase A とは無関係** (P2 は推定量に依らない)")
        for rid, t in tbls.items():
            bad = {sid: round(float(t[sid].get("lat_off_med_m")), 2) for sid in ss.ids
                   if abs(float(t[sid].get("lat_off_med_m"))) > params.max_lat_offset_m}
            note(f"  {rid}: |lat_off_med| > {params.max_lat_offset_m} m の区間 {bad}")

    # 走行をまたいだ最悪値と閾値の比。「際どくない」ことを数字で残す。
    print(f"\n  {'ゲート':>16} {'最悪値':>10} {'閾値':>8} {'比':>7}")
    worst = [
        ("coverage", "min", params.min_coverage, "以上"),
        ("v_min", "min", params.min_speed, "以上"),
        ("wz_abs_max", "max", params.max_wz, "以下"),
        ("lat_range_m", "max", params.max_lat_range_m, "以下"),
        ("pose_gap_max_s", "max", params.max_pose_gap_s, "以下"),
        ("vel_gap_max_s", "max", params.max_vel_gap_s, "以下"),
        ("imu_gap_max_s", "max", params.max_imu_gap_s, "以下"),
    ]
    out = {}
    for key, mode, thr, side in worst:
        vals = [p2.extreme(key, mode) for p2 in res.values()]
        v = min(vals) if mode == "min" else max(vals)
        out[key] = v
        ratio = v / thr if thr else float("nan")
        print(f"  {key:>16} {v:10.4f} {thr:8.3f} {ratio:6.2f}x  ({side})")
    check("ω_z ゲートは実測が閾値の半分以下 (偽陽性の余裕がある)",
          out["wz_abs_max"] <= params.max_wz / 2,
          f"{out['wz_abs_max']:.4f} / {params.max_wz}")

    # **横位置レンジの余裕は sf_004 だけで決まっている。** 設計 §未決事項 1b は
    # 「実測は閾値の 1/2 以下 (wz 0.0183 / 0.05、lat 2.35 / 3.0)」と書いているが、
    # 2.35 / 3.0 = 0.78 で 1/2 ではない。sf_004 を除けば 0.49 / 3.0 = 0.16 に落ちる。
    # つまり lat ゲートの余裕は 1.28 倍しか無く、効いているのは sf_004 1 本だけ。
    lat_by_sec = {sid: max(v.values.get("lat_range_m", 0.0) or 0.0
                           for v in [x for p2 in res.values() for x in p2.sections
                                     if x.section_id == sid])
                  for sid in ss.ids}
    worst_sid = max(lat_by_sec, key=lambda k: lat_by_sec[k])
    others = max(v for k, v in lat_by_sec.items() if k != worst_sid)
    check("横位置レンジは全区間が閾値を下回る",
          out["lat_range_m"] <= params.max_lat_range_m,
          f"{out['lat_range_m']:.3f} / {params.max_lat_range_m} "
          f"({out['lat_range_m'] / params.max_lat_range_m:.2f}x)")
    check(f"横位置レンジの余裕は {worst_sid} 1 本で決まっている "
          "(他は閾値の 1/2 以下)",
          others <= params.max_lat_range_m / 2,
          f"{worst_sid} {lat_by_sec[worst_sid]:.3f} / 他の最大 {others:.3f}")
    note(f"{worst_sid} は設計が名指しで別扱いにしている区間 (実測 2.07〜2.35 m)。"
         f"lat ゲートの余裕は {params.max_lat_range_m / lat_by_sec[worst_sid]:.2f} 倍"
         "しか無く、この 1 本の経路が少し暴れると走行が丸ごと落ちる")

    check("欠測ゲートは実測が閾値の 1/4 以下",
          out["pose_gap_max_s"] <= params.max_pose_gap_s / 4
          and out["vel_gap_max_s"] <= params.max_vel_gap_s / 4
          and out["imu_gap_max_s"] <= params.max_imu_gap_s / 4)
    note("欠測ゲートの既定 (pose 0.5 / vel 0.2 / imu 0.2 s) はこの実測から決めた。"
         "N が増えたら引き直す")
    return res


def test_v7(tbls: dict, ss: sfsec.SectionSet, tmp: Path) -> None:
    """V7: 使用区間集合の対称差と、区間を削った passes.csv の拒否。"""
    print("\n[V7] カバレッジ由来項が構造的にゼロ")
    rv = {rid: sfagg2.run_value(t, ss) for rid, t in tbls.items()}
    for rid, r in rv.items():
        check(f"{rid} は 9 区間すべてを使っている",
              len(r.sections_used) == len(ss) and not r.sections_missing)
    diff = sfagg2.symmetric_difference([r.sections_used for r in rv.values()])
    check("全走行の使用区間集合の対称差が空", diff == [], str(diff))

    # 実 passes.csv から 1 区間削ったものは読み込みの時点で落ちる。
    src = list(tbls.values())[0].path
    lines = src.read_text(encoding="utf-8").splitlines()
    hdr, body = lines[0], [ln for ln in lines[1:] if not ln.startswith("sf_")]
    body = [ln for ln in lines[1:] if ",sf_011," not in ln and
            ln.split(",")[1] != "sf_011"]
    cut = tmp / "cut.passes.csv"
    cut.write_text("\n".join([hdr] + body) + "\n", encoding="utf-8")
    try:
        sfagg2.check_against_sections(sfagg2.load_passes(cut), ss)
        check("実 passes.csv から 1 区間削ると拒否される", False, "拒否されなかった")
    except sfagg2.AggregateError as e:
        check("実 passes.csv から 1 区間削ると拒否される", "V7" in str(e))
        note(str(e).splitlines()[0])


def test_cli(tbls: dict, sections_path: Path, runs_dir: Path, tmp: Path) -> None:
    """CLI 経由でも同じ値が出て、run.json が JSON として健全なこと。"""
    print("\n[CLI] sf_aggregate_run.py")
    rc = s2.main(["--sections", str(sections_path),
                  "--passes", str(runs_dir / "*.passes.csv"),
                  "-o", str(tmp), "-q"])
    check("実 2 走行はどちらも採用され exit 0", rc == 0, f"rc={rc}")
    if rc != 0:
        note("↑ 落ちる原因は P2 の lat_off_med_m (下記 [P2] の注記)。"
             "**Phase A とは無関係**で、観測量を端点に戻しても同じく落ちる")
    for rid in tbls:
        out = json.loads((tmp / f"{rid}.run.json").read_text(encoding="utf-8"))
        # CLI の既定は Phase A で `regress_arc` になったので、`x_hat_run` は
        # PA の golden と突き合わせる。V1 (端点) は併記の `x_hat_run_arc` に残る
        # ——「どれを選んでも 4 つとも出る」が守られていることの確認も兼ねる。
        want = PA_X_HAT_RUN.get(rid)
        if want is not None:
            check(f"{rid}.run.json の x̂_run が PA golden と一致 (既定 regress_arc)",
                  out["estimator"] == "regress_arc"
                  and abs(out["x_hat_run"] - want) < 1e-6, f"{out['x_hat_run']:.9f}")
        want_arc = V1_X_HAT_RUN.get(rid)
        if want_arc is not None:
            check(f"{rid}.run.json の x̂_run_arc が V1 golden と一致 (端点は据え置き)",
                  abs(out["x_hat_run_arc"] - want_arc) < 1e-6,
                  f"{out['x_hat_run_arc']:.9f}")
        try:
            json.dumps(out, allow_nan=False)
            ok = True
        except ValueError:
            ok = False
        check(f"{rid}.run.json に NaN / Infinity が無い", ok)
        check(f"{rid}.run.json に警告が無い", out["warnings"] == [],
              str(out["warnings"]))
        check(f"{rid}.run.json が sections/map の sha256 を持つ",
              len(out["sections_yaml_sha256"]) == 64
              and len(out["map_sha256"] or "") == 64)


# ---------------------------------------------------------------------------
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--sections", required=True, type=Path,
                    help="sf_measurement_sections.yaml")
    ap.add_argument("--runs", type=Path, default=Path("runs"),
                    help="sf_extract_run.py の出力ディレクトリ")
    args = ap.parse_args(argv)

    ss = sfsec.load_sections(args.sections)
    print(f"sections {args.sections}  ({len(ss)} 区間 / {ss.total_length_m:.0f} m)")
    tbls = load_runs(args.runs, ss)
    print(f"runs     {args.runs}  ({', '.join(tbls)})")

    tmp = Path(tempfile.mkdtemp(prefix="sfagg_aggregate_real_"))
    try:
        rv = test_v1(tbls, ss)
        test_v1b(rv, ss)
        test_phase_a(tbls, ss)
        test_v2(tbls, ss)
        test_p2(tbls, ss)
        test_v7(tbls, ss, tmp)
        test_cli(tbls, args.sections, args.runs, tmp)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全項目 OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
