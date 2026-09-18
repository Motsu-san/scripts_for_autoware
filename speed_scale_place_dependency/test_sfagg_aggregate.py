#!/usr/bin/env python3
"""sfagg.aggregate / sf_aggregate_run.py の自己テスト (実装 #6)。

合成 passes.csv で回す。**ROS も実 bag も要らない** (Stage 2 は ROS 非依存)。
実 bag での V1 再現は `test_sfagg_aggregate_real.py` の担当。

実データでは踏めない / 踏んでも気づけない経路をここで押さえる:

    - **V7 (カバレッジ由来項が構造的にゼロ)** — 区間集合が sections.yaml と違う
      passes.csv が読み込みの時点で拒否されること、1 区間でも観測量が欠けたら
      `x_hat_run` が `None` になり **部分集合の平均を返さない**こと、
      `--allow-partial` に相当する引数が存在しないこと
    - **P2 の 12 ゲートを 1 本ずつ**落として、落ちたゲートが名前で出ること。
      nan (測れなかった) が合格に丸められないこと。閾値ちょうどは合格側
    - **重みが sections.yaml 由来**であること — passes.csv のサンプル数を桁で
      変えても x̂_run が 1 ビットも動かないこと (サンプル数重みへの退行の検出器)
    - 棄却が **エラーではなく正常な結果** (exit 1 / run.json に理由) であること (V8①)
    - `debug_info` 由来の情報に判定が依存しないこと (V8④)

    python3 test_sfagg_aggregate.py
"""

from __future__ import annotations

import copy
import inspect
import json
import math
import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sf_aggregate_run as s2  # noqa: E402
import sf_extract_run as s1  # noqa: E402
from sfagg import aggregate as sfagg2  # noqa: E402
from sfagg import config as sfcfg  # noqa: E402
from sfagg import observable as sfobs  # noqa: E402
from sfagg import sections as sfsec  # noqa: E402

_FAILED: list[str] = []

# 確定 9 区間の id と長さ (実 sections.yaml と同じ。重みの数値を実測と揃えるため)。
SECTION_LENGTHS: dict[str, float] = {
    "sf_001": 215.0, "sf_003": 210.0, "sf_004": 185.0, "sf_006": 140.0,
    "sf_008": 135.0, "sf_009": 115.0, "sf_010": 115.0, "sf_011": 110.0,
    "sf_012": 110.0,
}
# V1 の実測 (run1)。合成でも同じ数値を使って x̂_run 0.997044 を再現させる。
X_HAT_RUN1: dict[str, float] = {
    "sf_001": 0.997420, "sf_003": 0.997304, "sf_004": 0.997679, "sf_006": 0.996267,
    "sf_008": 0.996626, "sf_009": 0.997047, "sf_010": 0.997623, "sf_011": 0.996872,
    "sf_012": 0.995812,
}


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def raises(name: str, fn, needle: str = "") -> None:
    try:
        fn()
    except sfagg2.AggregateError as e:
        ok = needle in str(e)
        check(name, ok, "" if ok else f"文言に {needle!r} が無い: {e}")
        return
    except Exception as e:  # noqa: BLE001
        check(name, False, f"AggregateError 以外が飛んだ: {type(e).__name__}: {e}")
        return
    check(name, False, "例外が飛ばなかった")


# ---------------------------------------------------------------------------
# 合成データ
# ---------------------------------------------------------------------------
def synth_sectionset(lengths: dict = None,
                     delta_ms: float = None) -> sfsec.SectionSet:
    """9 区間の SectionSet。幾何は使わないので直線ポリラインで足りる。

    `delta_ms` を渡すと `meta.aggregation.delta_ms` に書く (= Phase A で観測量の
    定義に入り、`config_fingerprint` の fatal 材料にもなる値)。
    """
    lengths = lengths or SECTION_LENGTHS
    secs = []
    for sid, L in lengths.items():
        P = np.array([[0.0, 0.0, 0.0], [L, 0.0, 0.0]])
        secs.append(sfsec.Section(section_id=sid, lanelet_ids=["1"], heading_rad=0.0,
                                  length_m=L, polyline=P, arc=sfsec.polyline_arc(P)))
    agg = dict(sfsec.DEFAULT_AGGREGATION)
    if delta_ms is not None:
        agg["delta_ms"] = delta_ms
    doc = {"meta": {"aggregation": agg, "map_sha256": "0" * 64}, "sections": []}
    ss = sfsec.SectionSet(sections=secs, doc=doc, file_sha256="a" * 64)
    return ss


# 分子の流儀の差 (`regress` − `regress_arc`)。実測は odaiba_shinagawa で
# −0.040 〜 −0.043%。合成では固定値を置いて「検出器が素通しで出てくる」ことだけ見る。
REGRESS_GAP_FRAC: float = -4.0e-4


def synth_rows(ss: sfsec.SectionSet, run_id: str = "synth",
               x_hat: dict = None, dv_over_D: dict = None,
               delta_ms: float = None) -> list[dict]:
    """全区間が P2 を余裕で通る passes.csv 行。閾値との差が読めるようにしてある。

    `x_hat` は **主の観測量** (`x_hat_regress_arc`) の区間値。端点 (`x_hat_arc`) にも
    同じ値を置く —— 合成データで 2 つを食い違わせる意味が無く、同値にしておけば
    「推定量を差し替えても x̂_run が動かない」という退行検出器がタダで手に入る。

    `dv_over_D` / `delta_ms` を渡すと **Stage 1 と同じ順序** (区間ごとに δ を当てる) で
    補正後の列を作る。`x_hat` は補正前 (`*_raw`) の値として扱う。
    """
    x_hat = x_hat or X_HAT_RUN1
    w = ss.weights()
    delta_s = None if delta_ms is None else delta_ms * 1e-3
    rows = []
    for i, sid in enumerate(ss.ids):
        L = ss[sid].length_m
        x = x_hat[sid]
        d_wheel = L / x
        dvd = float("nan") if dv_over_D is None else dv_over_D[sid]
        x_reg_arc_raw = x
        x_reg_raw = x * (1.0 + REGRESS_GAP_FRAC)
        if delta_s is None:
            x_reg_arc, x_reg = x_reg_arc_raw, x_reg_raw
        else:
            x_reg_arc = sfobs.delta_correct(x_reg_arc_raw, dvd, delta_s)
            x_reg = sfobs.delta_correct(x_reg_raw, dvd, delta_s)
        rows.append({
            "run_id": run_id, "section_id": sid, "length_m": L, "weight": w[sid],
            "pass_idx": 0, "found": True, "reason": "",
            "t_entry_ns": 1700000000000000000 + i * 10**10,
            "t_exit_ns": 1700000000000000000 + i * 10**10 + int(L / 9.5 * 1e9),
            "duration_s": L / 9.5, "n_poses": int(L / 0.95), "n_vel_samples": int(L),
            "n_imu_samples": int(L * 2), "n_ndt_samples": int(L / 0.95),
            "s_entry_m": 0.0, "s_exit_m": L, "span_m": L,
            "d_arc_m": L, "d_chord_m": L * 0.9999, "d_wheel_m": d_wheel,
            "x_hat_arc": x, "x_hat_chord": x * 0.9999,
            "arc_chord_pct": 100.0 * (1.0 / 0.9999 - 1.0),
            "x_hat_regress_arc": x_reg_arc, "x_hat_regress": x_reg,
            "x_hat_regress_arc_raw": x_reg_arc_raw, "x_hat_regress_raw": x_reg_raw,
            "regress_gap_pct": 100.0 * REGRESS_GAP_FRAC,
            "regress_n_poses": int(L / 0.95), "regress_intercept_m": 0.0,
            "regress_resid_rms_m": 0.012,
            "delta_ms_applied": float("nan") if delta_ms is None else float(delta_ms),
            "v_entry": 10.0, "v_exit": 10.0, "dv": 0.0, "dv_over_D": dvd,
            # Phase C-ex: 合成では単調とみなし、回帰勾配 = 端点式。当て方は既定 (regress_slope)
            "dv_over_D_reg": dvd, "delta_model_applied": "regress_slope",
            "coverage": 1.0, "contiguous": True, "env_all_zero": True, "v_min": 9.5,
            "wz_abs_p99": 0.012, "wz_abs_max": 0.018, "wz_over_node_gate_frac": 0.02,
            "lat_range_m": 0.3, "lat_off_med_m": -0.15, "lat_off_mean_m": -0.14,
            "dheading_p95": 0.01,
            "ndt_present": True, "ndt_long_mean": -0.02, "ndt_long_absmax": 0.13,
            "ndt_lat_absmax": 0.08,
            "ndt_step_resid_std_mm": 35.0, "ndt_step_resid_p95_mm": 60.0,
            "v_max": 11.0, "v_mean": 10.2, "a_long_p90": 0.09, "a_long_p90_tick": 0.15,
            "pose_gap_max_s": 0.1, "vel_gap_max_s": 0.02, "imu_gap_max_s": 0.015,
            "lat_range_core_m": 0.31, "lat_range_block_m": 1.2,
            "gap_samples_max": 1, "n_env_samples": int(L / 0.95), "env_hist": "0:100",
        })
    return rows


def write_passes(tmp: Path, rows: list[dict], run_id: str = "synth") -> Path:
    """**Stage 1 と同じシリアライザで書く** (往復の一致もここで確かめられる)。"""
    p = tmp / f"{run_id}.passes.csv"
    s1.write_passes_csv(p, rows)
    return p


def synth_meta(rows: list[dict], ss: sfsec.SectionSet, passes_path: Path,
               with_debug: bool = True) -> dict:
    """Stage 1 の meta.json の、Stage 2 が見る部分だけを持つ最小形。"""
    import hashlib
    meta = {
        "schema_version": 1, "run_id": rows[0]["run_id"],
        "tool_version": {"source_sha256": "b" * 64},
        "sections_yaml_sha256": ss.file_sha256,
        "map_sha256": ss.meta.get("map_sha256"),
        "aggregation": ss.aggregation.as_meta(),
        "aggregation_overrides": [],
        "missing_required": [],
        "bags": [{"path": "synth.db3"}],
        "outputs": {"passes_csv": passes_path.name,
                    "passes_csv_sha256":
                        hashlib.sha256(passes_path.read_bytes()).hexdigest()},
    }
    if with_debug:
        # V8④ の対象。Stage 2 はここを 1 つも判定に使ってはいけない。
        meta.update({"reason_histogram": {"Accepted": 1973}, "accept_rate": 0.2597,
                     "observed_gates": {"min_speed": 6.0},
                     "debug_info": {"n_ticks": 7597}})
    return meta


def mutate(tmp: Path, ss: sfsec.SectionSet, sid: str, **cells) -> sfagg2.PassTable:
    """1 区間のセルを書き換えた passes.csv を作って読み込む。"""
    rows = synth_rows(ss)
    for r in rows:
        if r["section_id"] == sid:
            r.update(cells)
    return sfagg2.load_passes(write_passes(tmp, rows))


# ---------------------------------------------------------------------------
# 1. passes.csv の読み込み
# ---------------------------------------------------------------------------
def test_load(tmp: Path) -> None:
    print("[1] passes.csv の読み込みと型付け")
    ss = synth_sectionset()
    rows = synth_rows(ss)
    p = write_passes(tmp, rows)
    tbl = sfagg2.load_passes(p)

    check("列は Stage 1 の PASSES_COLUMNS と同一",
          tbl.columns == sfobs.PASSES_COLUMNS)
    check("9 区間ぶん読める", len(tbl) == 9 and tbl.ids == list(ss.ids))
    check("run_id は列から取れる", tbl.run_id == "synth", tbl.run_id)
    check("file_sha256 が実ファイルと一致",
          tbl.file_sha256 == __import__("hashlib").sha256(p.read_bytes()).hexdigest())

    r = tbl["sf_008"]
    check("bool 列は bool", isinstance(r.values["found"], bool)
          and isinstance(r.values["contiguous"], bool))
    check("int 列は int", isinstance(r.values["n_poses"], int)
          and isinstance(r.values["t_entry_ns"], int))
    check("t_entry_ns が float を経由せず戻る (ns の桁落ちが無い)",
          r.values["t_entry_ns"] == rows[4]["t_entry_ns"],
          f"{r.values['t_entry_ns']}")
    check("float 列は float", isinstance(r.values["x_hat_arc"], float))
    check("x̂ が 12 桁丸めの範囲で往復する",
          abs(r.values["x_hat_arc"] - X_HAT_RUN1["sf_008"]) < 1e-12)
    check("str 列は str", isinstance(r.values["reason"], str)
          and isinstance(r.values["env_hist"], str))

    # 空セルの扱い。float は nan、bool / int は None。
    tbl2 = mutate(tmp, ss, "sf_008", v_min=None, contiguous=None, n_poses=None)
    r2 = tbl2["sf_008"]
    check("空の float 列は nan", math.isnan(r2.values["v_min"]))
    check("空の bool 列は None (False に丸めない)", r2.values["contiguous"] is None)
    check("空の int 列は None", r2.values["n_poses"] is None)

    raises("必須列が無い passes.csv は拒否",
           lambda: sfagg2.load_passes(_drop_column(tmp, rows, "imu_gap_max_s")),
           "必須列が無い")
    raises("データ行が無い passes.csv は拒否",
           lambda: sfagg2.load_passes(write_passes(tmp, [], "empty")),
           "データ行が無い")

    mixed = synth_rows(ss)
    mixed[3]["run_id"] = "other"
    raises("run_id が混ざった passes.csv は拒否",
           lambda: sfagg2.load_passes(write_passes(tmp, mixed, "mixed")),
           "複数の run_id")

    # 同一区間の複数パス (--all-passes) は pass_idx 最小を代表にする。
    multi = synth_rows(ss)
    dup = dict(multi[0]); dup["pass_idx"] = 1; dup["x_hat_arc"] = 0.5
    tbl3 = sfagg2.load_passes(write_passes(tmp, [dup] + multi, "multi"))
    check("同一区間の複数パスは pass_idx 最小を代表にする",
          tbl3["sf_001"].values["pass_idx"] == 0
          and abs(tbl3["sf_001"].values["x_hat_arc"] - X_HAT_RUN1["sf_001"]) < 1e-12)


def _drop_column(tmp: Path, rows: list[dict], col: str) -> Path:
    p = write_passes(tmp, rows, "dropped")
    lines = p.read_text(encoding="utf-8").splitlines()
    idx = lines[0].split(",").index(col)
    out = [",".join(c for i, c in enumerate(ln.split(",")) if i != idx) for ln in lines]
    p.write_text("\n".join(out) + "\n", encoding="utf-8")
    return p


# ---------------------------------------------------------------------------
# 2. 区間集合・重みの照合 (V7 の入口)
# ---------------------------------------------------------------------------
def test_check_against_sections(tmp: Path) -> None:
    print("\n[2] 区間集合・重みの照合 (V7 の入口)")
    ss = synth_sectionset()
    rows = synth_rows(ss)
    sfagg2.check_against_sections(sfagg2.load_passes(write_passes(tmp, rows)), ss)
    check("素の passes.csv は照合を通る", True)

    short = [r for r in rows if r["section_id"] != "sf_011"]
    raises("区間が 1 本足りない passes.csv は拒否 (V7)",
           lambda: sfagg2.check_against_sections(
               sfagg2.load_passes(write_passes(tmp, short, "short")), ss),
           "V7")

    extra = rows + [dict(rows[0], section_id="sf_999")]
    raises("知らない区間が入った passes.csv は拒否",
           lambda: sfagg2.check_against_sections(
               sfagg2.load_passes(write_passes(tmp, extra, "extra")), ss),
           "一致しない")

    raises("weight 列が長さ重みと違えば拒否",
           lambda: sfagg2.check_against_sections(
               mutate(tmp, ss, "sf_004", weight=0.5), ss),
           "weight 列")
    raises("length_m 列が sections.yaml と違えば拒否",
           lambda: sfagg2.check_against_sections(
               mutate(tmp, ss, "sf_004", length_m=999.0), ss),
           "length_m 列")

    # 「取れた区間だけ入った passes.csv を黙って集計する」経路が無いこと。
    raises("部分集合の passes.csv では aggregate_run 自体が走らない",
           lambda: sfagg2.aggregate_run(
               sfagg2.load_passes(write_passes(tmp, short, "short")), ss),
           "V7")

    w = ss.weights()
    check("重みは長さ比で総和 1", abs(sum(w.values()) - 1.0) < 1e-15
          and abs(w["sf_001"] - 215.0 / 1335.0) < 1e-15,
          f"sf_001 {w['sf_001']:.6f}")
    check("weights_sha256 は同じ sections.yaml で決定論的",
          sfagg2.weights_sha256(ss) == sfagg2.weights_sha256(synth_sectionset()))


# ---------------------------------------------------------------------------
# 3. P2 のゲート
# ---------------------------------------------------------------------------
def test_p2_gates(tmp: Path) -> None:
    print("\n[3] P2 のゲートを 1 本ずつ落とす")
    ss = synth_sectionset()
    params = ss.aggregation
    base = sfagg2.load_passes(write_passes(tmp, synth_rows(ss)))
    p2 = sfagg2.p2_verdict(base, params)
    check("素の走行は P2 合格", p2.verdict and not p2.failed_sections)
    check("落ちたゲートのヒストグラムは空", p2.gate_histogram() == {})
    check("n_passes = 9", p2.n_passes == 9)

    # ゲート名 -> (書き換えるセル, 期待する failed の要素)
    cases = [
        ("被覆不足", {"coverage": 0.97}, "coverage"),
        ("被覆が空 (nan)", {"coverage": None}, "coverage_missing"),
        ("塊が割れた", {"contiguous": False}, "contiguous"),
        ("contiguous が空", {"contiguous": None}, "contiguous_missing"),
        ("degenerate area を通った", {"env_all_zero": False}, "env_all_zero"),
        ("env が空", {"env_all_zero": None}, "env_all_zero_missing"),
        ("ndt トピックが無い (V8③)", {"ndt_present": False}, "ndt_present"),
        ("低速すぎる", {"v_min": 5.9}, "v_min"),
        ("v_min が空", {"v_min": None}, "v_min_missing"),
        ("車線変更 (ω_z)", {"wz_abs_max": 0.06}, "wz_abs_max"),
        ("IMU が無い (ω_z が空)", {"wz_abs_max": None}, "wz_abs_max_missing"),
        ("車線変更 (横位置レンジ)", {"lat_range_m": 3.1}, "lat_range_m"),
        ("横位置レンジが空", {"lat_range_m": None}, "lat_range_missing"),
        # B8b: レンジは正常なまま隣車線を走った形。B8 では原理的に検出できない。
        ("並行車線 (横オフセット)", {"lat_off_med_m": 3.4}, "lat_off_med_m"),
        ("負側も絶対値で見る", {"lat_off_med_m": -3.4}, "lat_off_med_m"),
        ("横オフセットが空", {"lat_off_med_m": None}, "lat_off_missing"),
        ("pose 欠測 (V8①)", {"pose_gap_max_s": 0.6}, "pose_gap_max_s"),
        ("車輪速 欠測", {"vel_gap_max_s": 0.3}, "vel_gap_max_s"),
        ("IMU 欠測 (V8②)", {"imu_gap_max_s": 0.3}, "imu_gap_max_s"),
        ("IMU が丸ごと無い (V8②)", {"imu_gap_max_s": None}, "imu_gap_max_s_missing"),
        # 観測量のゲートは 2 つに分けてある。**どちらが欠けたかがヒストグラムで分かる**
        # ことが目的（回帰だけ nan = 窓内 pose 不足 / 端点も nan = 車輪積分が壊れている）。
        ("端点の観測量が nan", {"x_hat_arc": None}, "x_hat_finite"),
        ("回帰の観測量が nan", {"x_hat_regress_arc": None}, "x_hat_regress_finite"),
        ("通過が取れていない", {"found": False, "reason": "no_contiguous_block"},
         "found"),
    ]
    for label, cells, gate in cases:
        tbl = mutate(tmp, ss, "sf_006", **cells)
        r = sfagg2.p2_verdict(tbl, params)
        ok = (not r.verdict and r.failed_sections == ["sf_006"]
              and gate in r.gate_histogram())
        check(f"{label} -> {gate}", ok,
              "" if ok else f"failed={r.failed_sections} hist={r.gate_histogram()}")

    check("落ちた区間が 1 本でも走行は不合格 (--allow-partial は無い)",
          not sfagg2.p2_verdict(mutate(tmp, ss, "sf_006", coverage=0.5),
                                params).verdict)

    # 閾値ちょうどは合格側。片側だけずらして境界の向きを確かめる。
    edge = [
        ({"coverage": params.min_coverage}, True, "被覆 = min_coverage"),
        ({"coverage": params.min_coverage - 1e-12}, False, "被覆 < min_coverage"),
        ({"v_min": params.min_speed}, True, "v_min = min_speed"),
        ({"v_min": params.min_speed - 1e-9}, False, "v_min < min_speed"),
        ({"wz_abs_max": params.max_wz}, True, "wz = max_wz"),
        ({"wz_abs_max": params.max_wz + 1e-12}, False, "wz > max_wz"),
        ({"lat_range_m": params.max_lat_range_m}, True, "lat = max_lat_range_m"),
        ({"lat_off_med_m": params.max_lat_offset_m}, True, "lat_off = max_lat_offset_m"),
        ({"lat_off_med_m": -params.max_lat_offset_m}, True, "lat_off = -max_lat_offset_m"),
        ({"imu_gap_max_s": params.max_imu_gap_s}, True, "imu_gap = max_imu_gap_s"),
    ]
    for cells, want, label in edge:
        got = sfagg2.p2_verdict(mutate(tmp, ss, "sf_006", **cells), params).verdict
        check(f"境界: {label} -> {'合格' if want else '不合格'}", got == want)

    # 複数のゲートが同時に落ちたら全部名前で出る (落ちた理由を絞らない)。
    tbl = mutate(tmp, ss, "sf_006", coverage=0.5, v_min=1.0, contiguous=False)
    v = sfagg2.p2_verdict(tbl, params).sections
    got = [x.failed for x in v if x.section_id == "sf_006"][0]
    check("同時に落ちたゲートは全部出る",
          set(got) == {"coverage", "v_min", "contiguous"}, str(got))
    check("failed の順序は P2_GATES の順",
          list(got) == ["contiguous", "v_min", "coverage"][::-1][::-1]
          or list(got) == [g for g in sfagg2.P2_GATES if g in got], str(got))

    # **観測量のゲートは推定量に依らない。** P2 は estimator を知らない（知ると採否が
    # 推定量依存になる）ので、どの推定量を選んでも `run_value` が全区間を使えるように
    # 「全部の観測量が有限」を求めている。これが無いと、端点で P2 を通した走行で
    # 回帰が nan の区間が `sections_used` から外れ、`assert_full_coverage` が V7 違反で
    # 例外になる。**その退行の検出器がこれ。**
    only_reg_nan = mutate(tmp, ss, "sf_011", x_hat_regress_arc=None)
    v = sfagg2.p2_verdict(only_reg_nan, ss.aggregation)
    check("回帰だけ nan でも P2 は落ちる (V7 を守るため)",
          not v.verdict and v.gate_histogram().get("x_hat_regress_finite") == 1,
          str(v.gate_histogram()))
    for est in sfagg2.ESTIMATORS:
        rvx = sfagg2.run_value(only_reg_nan, ss, estimator=est)
        check(f"estimator={est}: P2 が落ちる以上 V7 の例外経路には入らない",
              not (v.verdict and rvx.sections_missing))

    # 閾値の上書きが効くこと (CLI 上書きの経路)。
    strict = sfsec.AggregationParams.from_meta(ss.meta, min_speed=12.0)
    check("min_speed を上書きすると全区間が落ちる",
          len(sfagg2.p2_verdict(base, strict).failed_sections) == 9)


# ---------------------------------------------------------------------------
# 4. 走行代表値
# ---------------------------------------------------------------------------
def test_run_value(tmp: Path) -> None:
    print("\n[4] 走行代表値 x̂_run")
    ss = synth_sectionset()
    tbl = sfagg2.load_passes(write_passes(tmp, synth_rows(ss)))
    rv = sfagg2.run_value(tbl, ss)

    w = ss.weights()
    want = sum(w[s] * X_HAT_RUN1[s] for s in ss.ids)
    check("x̂_run = Σ w_s x̂_s を 1e-15 で回収",
          abs(rv.x_hat_run - want) < 1e-15, f"{rv.x_hat_run:.12f} vs {want:.12f}")
    check("V1 のルート平均 0.997044 と 1e-6 で一致",
          abs(rv.x_hat_run - 0.997044) < 1e-6, f"{rv.x_hat_run:.6f}")
    check("full_coverage", rv.full_coverage and len(rv.sections_used) == 9)
    check("実効独立本数は 8.4 (長さだけで決まる)",
          abs(rv.n_eff_sections - 8.4) < 0.05, f"{rv.n_eff_sections:.2f}")

    const = sfagg2.load_passes(write_passes(
        tmp, synth_rows(ss, x_hat={s: 0.99 for s in ss.ids}), "const"))
    rvc = sfagg2.run_value(const, ss)
    check("全区間が同じ x̂ なら x̂_run はその値 (丸め誤差 1e-15 以内)",
          abs(rvc.x_hat_run - 0.99) < 1e-15, repr(rvc.x_hat_run))
    check("全区間が同じ x̂ なら区間間 SE は 0",
          abs(rvc.x_hat_run_se_sections) < 1e-15)

    # **サンプル数重みへの退行の検出器**: 区間ごとのサンプル数を桁で変えても
    # x̂_run は 1 ビットも動かないこと (重みは sections.yaml 由来)。
    rows = synth_rows(ss)
    for i, r in enumerate(rows):
        r["n_poses"] = 10 ** (i + 1)
        r["n_vel_samples"] = 10 ** (i + 1)
        r["duration_s"] = 1.0 + i
    skew = sfagg2.load_passes(write_passes(tmp, rows, "skew"))
    check("サンプル数を桁で変えても x̂_run は同一 (長さ重み)",
          sfagg2.run_value(skew, ss).x_hat_run == rv.x_hat_run)

    # --- 推定量の選択 (Phase A で 2 -> 4) --------------------------------
    check("既定は Phase A の主の観測量 (回帰 + δ)",
          rv.estimator == sfagg2.DEFAULT_ESTIMATOR == "regress_arc", rv.estimator)
    rvc2 = sfagg2.run_value(tbl, ss, estimator="chord")
    check("--estimator chord は弦長側を主にする",
          abs(rvc2.x_hat_run - rv.x_hat_run_chord) < 1e-15
          and rvc2.x_hat_run_arc == rv.x_hat_run_arc)
    check("4 つの推定量が必ず全部出る (どれを選んでも)",
          all(getattr(rvc2, a) is not None for a in
              ("x_hat_run_arc", "x_hat_run_chord",
               "x_hat_run_regress_arc", "x_hat_run_regress")))
    for est in sfagg2.ESTIMATORS:
        r = sfagg2.run_value(tbl, ss, estimator=est)
        col = {"regress_arc": "x_hat_run_regress_arc", "arc": "x_hat_run_arc",
               "chord": "x_hat_run_chord", "regress": "x_hat_run_regress"}[est]
        check(f"estimator={est} は {col} を主にする",
              r.x_hat_run == getattr(r, col))
        check(f"estimator={est} でも併記は同じ値", r.x_hat_run_arc == rv.x_hat_run_arc)
    check("arc_chord_gap は (弧長 − 弦長)/弦長 [%]",
          abs(rv.arc_chord_gap - 100.0 * (rv.x_hat_run_arc - rv.x_hat_run_chord)
              / rv.x_hat_run_chord) < 1e-12, f"{rv.arc_chord_gap:+.4f}%")
    # **構成ドリフトの検出器** (計画書 §2.3 / §7-4)。分子の流儀の差なので、
    # ここが素通しで出てくること自体が仕様 —— ベースラインで記録して比べる量。
    check("regress_gap は (投影分子 − 弧長分子)/弧長分子 [%]",
          abs(rv.regress_gap - 100.0 * REGRESS_GAP_FRAC) < 1e-9,
          f"{rv.regress_gap:+.4f}%")
    # 合成では端点と回帰に同じ値を置いてあるので、動きはゼロ。**実データでは
    # SW +0.012% / NE −0.007%** (計画書 §1 到達目標 #4) が想定。
    check("endpoint_gap は回帰が端点からどれだけ動いたか [%]",
          abs(rv.endpoint_gap) < 1e-12, f"{rv.endpoint_gap:+.6f}%")
    raises("未知の estimator は拒否",
           lambda: sfagg2.run_value(tbl, ss, estimator="regression"), "未知")

    # --- 横位置補正の併記列 (Phase C-ex §9-2) --------------------------------
    check("補正の無い区間集合では x̂_latcorr == x̂_run で applied=False",
          rv.x_hat_run_latcorr == rv.x_hat_run and rv.lateral_correction["applied"] is False
          and rv.lateral_correction["spec"] == {}
          and rv.lateral_correction["by_section"][ss.ids[0]]["lat_off_med_m"] == -0.15)
    ss_lc = synth_sectionset()
    sid0, sid1 = ss_lc.ids[0], ss_lc.ids[1]
    lc0 = sfsec.LateralCorrection(slope_per_m=0.001155, lat_ref_m=0.0, source="test")
    ss_lc.sections[0] = sfsec.replace(ss_lc.sections[0], lateral_correction=lc0)
    rv_lc = sfagg2.run_value(tbl, ss_lc)
    want_s0 = X_HAT_RUN1[sid0] - 0.001155 * (-0.15 - 0.0)
    want_run = rv.x_hat_run + w[sid0] * (want_s0 - X_HAT_RUN1[sid0])
    check("x̂_run は補正を足しても 1 ビットも動かない", rv_lc.x_hat_run == rv.x_hat_run)
    check("補正のある区間だけ x̂_s − slope·(lat − ref) になる",
          abs(rv_lc.x_hat_by_section_latcorr[sid0] - want_s0) < 1e-15
          and rv_lc.x_hat_by_section_latcorr[sid1] == rv.x_hat_by_section[sid1])
    check("x̂_latcorr = Σ w_s x̂_s,latcorr (同じ長さ重み)",
          abs(rv_lc.x_hat_run_latcorr - want_run) < 1e-14,
          f"{rv_lc.x_hat_run_latcorr:.12f} vs {want_run:.12f}")
    check("右寄り (lat<0) なら x̂ は上がる (勾配が正、左が正)",
          rv_lc.x_hat_run_latcorr > rv_lc.x_hat_run)
    lb = rv_lc.lateral_correction
    check("記録: applied / spec / 区間別の shift",
          lb["applied"] is True and list(lb["spec"]) == [sid0]
          and abs(lb["by_section"][sid0]["shift"] - (want_s0 - X_HAT_RUN1[sid0])) < 1e-15
          and lb["by_section"][sid1]["slope_per_m"] is None and lb["by_section"][sid1]["shift"] == 0.0
          and abs(lb["shift_pct"] - 100.0 * (want_run - rv.x_hat_run) / rv.x_hat_run) < 1e-9)
    # lat_ref を動かすと定数シフトだけ (Δ・σ_run が基準に依らないことの単体版)
    ss_ref = synth_sectionset()
    ss_ref.sections[0] = sfsec.replace(ss_ref.sections[0],
                                       lateral_correction=sfsec.replace(lc0, lat_ref_m=0.2))
    rv_ref = sfagg2.run_value(tbl, ss_ref)
    check("lat_ref を 0.2 m 動かすと x̂_latcorr は w_s·slope·0.2 だけ動く",
          abs((rv_ref.x_hat_run_latcorr - rv_lc.x_hat_run_latcorr) - w[sid0] * 0.001155 * 0.2) < 1e-15)
    # 補正のある区間の lat_off_med_m が欠けたら latcorr 列は出さない (部分集合を作らない)
    nolat = mutate(tmp, ss_lc, sid0, lat_off_med_m=float("nan"))
    rv_nl = sfagg2.run_value(nolat, ss_lc)
    check("補正区間の lat_off_med_m が nan なら x̂_latcorr は None (x̂_run は出る)",
          rv_nl.x_hat_run_latcorr is None and rv_nl.x_hat_run is not None
          and rv_nl.lateral_correction["by_section"][sid0]["shift"] is None)
    nolat1 = mutate(tmp, ss_lc, sid1, lat_off_med_m=float("nan"))
    check("補正の無い区間の lat が nan でも x̂_latcorr は出る",
          sfagg2.run_value(nolat1, ss_lc).x_hat_run_latcorr is not None)
    check("run.json にも載る (x_hat_run_latcorr / x_hat_by_section_latcorr / lateral_correction)",
          all(k in sfagg2.aggregate_run(tbl, ss_lc) for k in
              ("x_hat_run_latcorr", "x_hat_by_section_latcorr", "lateral_correction")))
    check("`regression` ではなく `regress_arc` が正しい名前",
          "regress_arc" in sfagg2.ESTIMATORS and "regression" not in sfagg2.ESTIMATORS)


# ---------------------------------------------------------------------------
# 5. V7 — カバレッジ由来項が構造的にゼロ
# ---------------------------------------------------------------------------
def test_v7(tmp: Path) -> None:
    print("\n[5] V7 (カバレッジ由来項が構造的にゼロ)")
    ss = synth_sectionset()

    # 1 区間だけ観測量が nan -> 部分集合の平均を返さない。
    tbl = mutate(tmp, ss, "sf_011", found=False, x_hat_arc=None, x_hat_chord=None,
                 reason="no_contiguous_block")
    rv = sfagg2.run_value(tbl, ss)
    check("1 区間欠けたら x_hat_run は None", rv.x_hat_run is None)
    check("弧長・弦長とも None (どちらも部分平均を返さない)",
          rv.x_hat_run_arc is None and rv.x_hat_run_chord is None)
    check("欠けた区間が名前で出る", rv.sections_missing == ("sf_011",))
    check("full_coverage は False", not rv.full_coverage)
    check("欠けた走行は P2 でも不合格",
          not sfagg2.p2_verdict(tbl, ss.aggregation).verdict)

    raises("assert_full_coverage は対称差があれば落ちる",
           lambda: sfagg2.assert_full_coverage(rv.sections_used, ss), "V7 違反")
    sfagg2.assert_full_coverage(list(ss.ids), ss)
    check("全区間そろっていれば assert_full_coverage は通る", True)

    check("symmetric_difference: 同じ集合なら空",
          sfagg2.symmetric_difference([ss.ids, ss.ids]) == [])
    check("symmetric_difference: 片方に欠けがあれば名前が出る",
          sfagg2.symmetric_difference(
              [ss.ids, [i for i in ss.ids if i != "sf_009"]]) == ["sf_009"])
    check("symmetric_difference: 空入力は空", sfagg2.symmetric_difference([]) == [])

    # P2 合格の走行は必ず全区間を使っている (aggregate_run 内のアサートが通る)。
    good = sfagg2.load_passes(write_passes(tmp, synth_rows(ss)))
    payload = sfagg2.aggregate_run(good, ss)
    check("P2 合格の run.json は run_local_full_coverage",
          payload["v7"]["run_local_full_coverage"]
          and payload["v7"]["symmetric_difference_vs_sections_yaml"] == [])

    # **`--allow-partial` に相当する引数を作らない** (設計の禁止事項)。
    opts = [o for a in s2.build_parser()._actions for o in a.option_strings]
    bad = [o for o in opts if "partial" in o or "subset" in o or "skip" in o]
    check("CLI に部分採用の引数が無い", not bad, str(bad))
    src = (Path(__file__).parent / "sfagg" / "aggregate.py").read_text(encoding="utf-8")
    # docstring では「作らない」と書いてあるので、識別子としての出現だけを見る。
    check("aggregate.py に allow_partial という識別子が無い",
          "allow_partial" not in src)
    import inspect
    check("p2_verdict に部分採用の引数が無い",
          set(inspect.signature(sfagg2.p2_verdict).parameters) == {"tbl", "params"})


# ---------------------------------------------------------------------------
# 6. run.json
# ---------------------------------------------------------------------------
DESIGN_RUN_JSON_KEYS = ("p2_verdict", "p2_failed_sections", "x_hat_run",
                        "x_hat_run_chord", "arc_chord_gap", "coverage_min",
                        "n_passes", "wz_abs_max_over_sections",
                        "lat_range_max_over_sections", "sections_yaml_sha256",
                        "map_sha256", "config_fingerprint")


def test_run_json(tmp: Path) -> None:
    print("\n[6] run.json")
    ss = synth_sectionset()
    rows = synth_rows(ss)
    p = write_passes(tmp, rows)
    tbl = sfagg2.load_passes(p)
    meta = synth_meta(rows, ss, p)
    payload = sfagg2.aggregate_run(tbl, ss, meta=meta, meta_path=tmp / "synth.meta.json")

    missing = [k for k in DESIGN_RUN_JSON_KEYS if k not in payload]
    check("設計 §出力 の 12 キーが全部ある", not missing, str(missing))
    check("config_fingerprint が埋まっている (実装 #7)",
          isinstance(payload["config_fingerprint"], str)
          and len(payload["config_fingerprint"]) == 64)
    check("config ブロックの digest が材料と整合している",
          sfcfg.verify_payload(payload["config"]) == [],
          str(sfcfg.verify_payload(payload["config"])))
    check("警告が無い (素の合成走行)", payload["warnings"] == [], str(payload["warnings"]))
    check("coverage_min / n_passes",
          payload["coverage_min"] == 1.0 and payload["n_passes"] == 9)
    check("wz / lat の走行内最大が出る",
          abs(payload["wz_abs_max_over_sections"] - 0.018) < 1e-12
          and abs(payload["lat_range_max_over_sections"] - 0.3) < 1e-12)
    check("P2 の閾値が run.json に残る",
          payload["p2_thresholds"]["min_speed"] == 6.0
          and payload["p2_thresholds"]["max_imu_gap_s"] == 0.2)
    check("aggregation に欠測ゲート 3 本が入る (既定と同じなので凍結ブロックには出ない)",
          "max_imu_gap_s" not in payload["aggregation"]
          and payload["aggregation"]["min_coverage"] == 0.98)

    # NaN / Infinity を JSON に漏らさない (読み手が JSON パーサで死ぬのを防ぐ)。
    try:
        json.dumps(payload, allow_nan=False)
        check("run.json に NaN / Infinity が入らない", True)
    except ValueError as e:
        check("run.json に NaN / Infinity が入らない", False, str(e))

    # 棄却された走行も理由つきで書かれる (V8①: エラーではなく正常な棄却)。
    bad = mutate(tmp, ss, "sf_006", coverage=0.5, v_min=1.0)
    rej = sfagg2.aggregate_run(bad, ss)
    check("棄却走行の p2_verdict は False", rej["p2_verdict"] is False)
    check("棄却走行でも落ちた区間とゲートが残る",
          rej["p2_failed_sections"] == ["sf_006"]
          and set(rej["p2_gate_histogram"]) == {"coverage", "v_min"})
    check("棄却走行でも 9 区間そろっていれば x̂_run は出る (レポートに載せるため)",
          rej["x_hat_run"] is not None)
    check("区間別の x̂ が残る", len(rej["x_hat_by_section"]) == 9)
    check("区間別の判定内訳が残る", len(rej["p2_sections"]) == 9
          and rej["p2_sections"][3]["section_id"] == "sf_006")


# ---------------------------------------------------------------------------
# 7. Stage 1 との突合と劣化経路 (V8)
# ---------------------------------------------------------------------------
def test_stage1_consistency(tmp: Path) -> None:
    print("\n[7] Stage 1 との突合と劣化経路 (V8)")
    ss = synth_sectionset()
    rows = synth_rows(ss)
    p = write_passes(tmp, rows)
    tbl = sfagg2.load_passes(p)
    meta = synth_meta(rows, ss, p)

    def warns(m, s=ss, params=None):
        w, _ = sfagg2.stage1_consistency(tbl, s, params or s.aggregation, m)
        return w

    check("素の meta.json では警告 0", warns(meta) == [])
    check("meta.json が無ければ集計は続き、警告が残る",
          any("meta.json が無い" in w for w in warns(None)))

    m = copy.deepcopy(meta); m["outputs"]["passes_csv_sha256"] = "c" * 64
    check("passes.csv の sha256 不一致を警告 (手編集の検出)",
          any("手で編集" in w for w in warns(m)))

    m = copy.deepcopy(meta); m["sections_yaml_sha256"] = "d" * 64
    check("違う sections.yaml で作られた passes.csv を警告",
          any("sections_yaml_sha256" in w for w in warns(m)))
    m = copy.deepcopy(meta); m["map_sha256"] = "e" * 64
    check("違う地図で作られた passes.csv を警告",
          any("map_sha256" in w for w in warns(m)))

    # 窓の定義の食い違いは「再抽出」、ゲートの食い違いは閾値の話。区別できること。
    m = copy.deepcopy(meta); m["aggregation"]["boundary_eps_m"] = 5.0
    w = warns(m)
    check("窓の定義が違えば『再抽出』と言う",
          any("再抽出" in x and "boundary_eps_m" in x for x in w), str(w))
    m = copy.deepcopy(meta); m["aggregation"]["min_speed"] = 8.0
    w = warns(m)
    check("ゲートの違いは『P2 の閾値』として警告 (再抽出は要らない)",
          any("P2 の閾値" in x for x in w) and not any("再抽出" in x for x in w), str(w))

    m = copy.deepcopy(meta)
    m["aggregation_overrides"] = [{"key": "boundary_eps_m", "yaml": 0.5, "used": 5.0}]
    check("Stage 1 が CLI 上書きで作られていれば警告",
          any("CLI 上書き" in x for x in warns(m)))

    # V8③: initial_to_result_relative_pose が欠けた bag
    m = copy.deepcopy(meta); m["missing_required"] = ["ndt"]
    rows_no_ndt = synth_rows(ss)
    for r in rows_no_ndt:
        r.update(ndt_present=False, ndt_long_mean=None, ndt_long_absmax=None,
                 ndt_lat_absmax=None)
    t2 = sfagg2.load_passes(write_passes(tmp, rows_no_ndt, "no_ndt"))
    pay = sfagg2.aggregate_run(t2, ss, meta=m)
    check("V8③ ndt が欠けた走行は P2 で棄却される", pay["p2_verdict"] is False)
    check("V8③ 棄却理由が ndt_present として名指しされる",
          pay["p2_gate_histogram"].get("ndt_present") == 9)
    check("V8③ 必須トピックの欠落が warnings にも残る",
          any("必須トピック" in x and "ndt" in x for x in pay["warnings"]),
          str(pay["warnings"]))

    # V8④: debug_info を落とした bag でも x̂ と P2 が変わらない
    #
    # 実装 #6 はここを「run.json が 1 バイトも変わらない」で押さえていたが、
    # **実装 #7 で `config.warn` が `topic_presence` / `observed_gates` /
    # `reason_templates_sha256` を記録するようになった**ので、その 1 ブロックは
    # 意図して変わる (未決事項 1d「トピックの有無を config_fingerprint に含める」)。
    # 守らなければいけないのは設計 V8④ の文言そのまま = **x̂ と P2 判定**、そして
    # **fatal digest** (これが動くと debug_info の有無で走行が別グループになり、
    # Stage 3 が両者を平均できなくなる)。
    a = sfagg2.aggregate_run(tbl, ss, meta=synth_meta(rows, ss, p, with_debug=True))
    b = sfagg2.aggregate_run(tbl, ss, meta=synth_meta(rows, ss, p, with_debug=False))
    keys = [k for k in a if k not in ("inputs", "config")]
    check("V8④ debug_info の有無で x̂ と P2 が 1 ビットも変わらない",
          all(a[k] == b[k] for k in keys),
          str([k for k in keys if a[k] != b[k]]))
    check("V8④ config_fingerprint (fatal digest) も変わらない",
          a["config_fingerprint"] == b["config_fingerprint"])
    check("V8④ fatal 材料そのものが一致する",
          a["config"]["fatal"] == b["config"]["fatal"])
    check("V8④ 差は warn バケツだけに出る",
          a["config"]["warn_digest"] != b["config"]["warn_digest"])
    # 構造的な担保: fatal 材料を作る関数は meta を受け取らない = bag 由来の何かで
    # digest が動く経路が存在しない (`--allow-partial` が無いことを固定したのと同じ流儀)。
    check("V8④ fatal_materials() は meta を引数に取らない",
          "meta" not in inspect.signature(sfcfg.fatal_materials).parameters)
    src = (Path(__file__).parent / "sfagg" / "aggregate.py").read_text(encoding="utf-8")
    for token in ("reason_histogram", "accept_rate", "observed_gates", "ticks"):
        check(f"V8④ aggregate.py は {token} を読まない", token not in src)

    # V8⑤: environment_adaptor 無しでも判定できる (Stage 2 は passes.csv の
    #       env_all_zero だけを見る。トピックの有無は Stage 1 の話)
    m = copy.deepcopy(meta); m.pop("aggregation_overrides")
    check("V8⑤ meta.json のキーが欠けても落ちない",
          isinstance(warns(m), list))
    # 列として読んでいないことを見る (「窓内の environment_id」のような散文は許す)。
    for token in ("environment_id", "v5b_environment_id", "topic_presence"):
        check(f"V8⑤ aggregate.py は {token} を列/キーとして読まない",
              f'"{token}"' not in src)


# ---------------------------------------------------------------------------
# 8. CLI
# ---------------------------------------------------------------------------
def test_cli(tmp: Path) -> None:
    print("\n[8] CLI と終了コード")
    ss = synth_sectionset()
    d = tmp / "cli"; d.mkdir(exist_ok=True)
    yaml_path = d / "sections.yaml"
    _dump_sections_yaml(yaml_path, ss)
    # sections.yaml を書き出した時点で file_sha256 が変わるので読み直す。
    ss_disk = sfsec.load_sections(yaml_path)

    rows = synth_rows(ss_disk, run_id="runA")
    p = write_passes(d, rows, "runA")
    (d / "runA.meta.json").write_text(
        json.dumps(synth_meta(rows, ss_disk, p), ensure_ascii=False), encoding="utf-8")

    rc = s2.main(["--sections", str(yaml_path), "--passes", str(p), "-o", str(d), "-q"])
    check("P2 合格なら exit 0", rc == 0, f"rc={rc}")
    out = json.loads((d / "runA.run.json").read_text(encoding="utf-8"))
    check("run.json は <run_id>.run.json に書かれる",
          out["run_id"] == "runA" and out["p2_verdict"])
    check("V1 の x̂_run を CLI 経由でも回収",
          abs(out["x_hat_run"] - 0.997044) < 1e-6, f"{out['x_hat_run']:.6f}")
    check("tool_version が入る", "source_sha256" in out["tool_version"])
    check("meta.json を隣から拾い、警告 0 になる",
          out["warnings"] == [], str(out["warnings"]))
    check("入力の出所が残る",
          out["inputs"]["passes_csv"] == "runA.passes.csv"
          and out["inputs"]["meta_json"] == "runA.meta.json"
          and out["inputs"]["stage1_tool_version"]["source_sha256"] == "b" * 64)

    rows_bad = synth_rows(ss_disk, run_id="runB")
    for r in rows_bad:
        if r["section_id"] == "sf_010":
            r["lat_range_m"] = 4.2
    pb = write_passes(d, rows_bad, "runB")
    rc = s2.main(["--sections", str(yaml_path), "--passes", str(pb), "-o", str(d), "-q"])
    check("P2 棄却は exit 1 (エラーではなく正常な棄却)", rc == 1, f"rc={rc}")
    outb = json.loads((d / "runB.run.json").read_text(encoding="utf-8"))
    check("棄却理由が run.json に残る",
          outb["p2_failed_sections"] == ["sf_010"]
          and "lat_range_m" in outb["p2_gate_histogram"])

    # 区間集合が違う passes.csv は別ディレクトリに置く (glob 検査を汚さないため)。
    d2 = tmp / "cli_bad"; d2.mkdir(exist_ok=True)
    short = [r for r in synth_rows(ss_disk, run_id="runC")
             if r["section_id"] != "sf_012"]
    ps = write_passes(d2, short, "runC")
    rc = s2.main(["--sections", str(yaml_path), "--passes", str(ps), "-o", str(d2), "-q"])
    check("区間集合が違う passes.csv は exit 2 (構成の食い違い)", rc == 2, f"rc={rc}")
    check("exit 2 のときは run.json を書かない",
          not (d2 / "runC.run.json").exists())

    rc = s2.main(["--sections", str(yaml_path), "--passes", str(d / "*.passes.csv"),
                  "-o", str(d), "-q"])
    check("glob で複数走行を回せる (runB が棄却なので exit 1)", rc == 1, f"rc={rc}")

    rc = s2.main(["--sections", str(yaml_path), "--passes", str(d / "nope.csv"),
                  "-o", str(d), "-q"])
    check("passes.csv が無ければ exit 2", rc == 2, f"rc={rc}")
    rc = s2.main(["--sections", str(yaml_path), "--passes", str(d / "*.passes.csv"),
                  "-o", str(d), "-q", "--run-id", "x"])
    check("--run-id は複数走行と併用できない (exit 2)", rc == 2, f"rc={rc}")

    # CLI 上書きは run.json に残る (設計の「記録を残したうえでのみ許す」)。
    rc = s2.main(["--sections", str(yaml_path), "--passes", str(p), "-o", str(d), "-q",
                  "--min-speed", "12.0"])
    out = json.loads((d / "runA.run.json").read_text(encoding="utf-8"))
    check("--min-speed の上書きで棄却され、上書きが記録される",
          rc == 1 and out["aggregation_overrides"] == [
              {"key": "min_speed", "yaml": 6.0, "used": 12.0}],
          str(out["aggregation_overrides"]))
    check("上書きした閾値が aggregation にも反映される",
          out["aggregation"]["min_speed"] == 12.0)
    check("上書きは Stage 1 との差として warnings にも出る",
          any("P2 の閾値" in w for w in out["warnings"]), str(out["warnings"]))

    rc = s2.main(["--sections", str(yaml_path), "--passes", str(p), "-o", str(d), "-q",
                  "--estimator", "chord"])
    out = json.loads((d / "runA.run.json").read_text(encoding="utf-8"))
    check("--estimator chord が run.json に残る",
          out["estimator"] == "chord"
          and abs(out["x_hat_run"] - out["x_hat_run_chord"]) < 1e-15)

    rc = s2.main(["--sections", str(yaml_path), "--passes", str(p), "-o", str(d), "-q",
                  "--no-meta"])
    out = json.loads((d / "runA.run.json").read_text(encoding="utf-8"))
    check("--no-meta でも集計は通り、meta.json が無い旨が残る",
          rc == 0 and any("meta.json が無い" in w for w in out["warnings"]))

    # Stage 2 が ROS 非依存であること。このテスト自体は sf_extract_run を import
    # しているので、**別プロセスで Stage 2 だけ**を import して確かめる。
    import subprocess
    code = ("import sys, sf_aggregate_run\n"
            "bad = [m for m in ('rosbag2_py', 'rclpy', 'rosidl_runtime_py')\n"
            "       if m in sys.modules]\n"
            "print(','.join(bad))")
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True,
                       cwd=str(Path(__file__).resolve().parent))
    check("Stage 2 だけを import すると ROS が入らない",
          r.returncode == 0 and r.stdout.strip() == "",
          r.stdout.strip() or r.stderr.strip()[-200:])


def _dump_sections_yaml(path: Path, ss: sfsec.SectionSet) -> None:
    import yaml
    doc = {"meta": {"aggregation": dict(sfsec.DEFAULT_AGGREGATION),
                    "map_sha256": "0" * 64,
                    "n_sections": len(ss),
                    "total_length_m": ss.total_length_m},
           "sections": [{"section_id": s.section_id, "lanelet_ids": ["1"],
                         "length_m": s.length_m, "heading_rad": 0.0,
                         "polyline": [[float(x), float(y), float(z)]
                                      for x, y, z in s.polyline]}
                        for s in ss]}
    path.write_text(yaml.safe_dump(doc, sort_keys=False, allow_unicode=True),
                    encoding="utf-8")


# ---------------------------------------------------------------------------
# 9. δ 補正 — **Phase A で QC から観測量に昇格した**
# ---------------------------------------------------------------------------
def test_delta_qc(tmp: Path) -> None:
    """**反転した不変条件**が本題。

    実装 #4 の時点では「δ を併記しても x̂_run も p2_verdict も config_fingerprint も
    1 ビットも動かない」ことを固定していた。Phase A でその 3 つのうち 2 つを意図的に
    反転させた (doc §18.5 / phase_A 計画書 §2.1):

      * `x_hat_regress_arc` / `x_hat_regress` に **当てる** (Stage 1 の仕事)
      * `config_fingerprint` の fatal 材料に **入れる** (`AggregationParams.delta_ms`)
      * ただし **P2 の採否には効かせない** — ここだけは据え置き

    残っていた制約理由は「δ の正体が未確定」だったこと (doc §17 で車両側の CAN 到着
    時刻 stamp と確定)。Stage 2 のこの QC は **検算と感度**に役が変わった。
    """
    print("\n[9] δ 補正 (Phase A で観測量に昇格)")
    ss = synth_sectionset()
    ids = list(ss.ids)
    delta_ms, delta = 45.9, 0.0459

    # (a) 古い passes.csv (dv_over_D 列が空) では静かに諦める
    tbl0 = sfagg2.load_passes(write_passes(tmp, synth_rows(ss), run_id="nodv"),
                              run_id="nodv")
    rv0 = sfagg2.run_value(tbl0, ss)
    qc0 = sfagg2.delta_qc(tbl0, ss, rv0, delta)
    check("dv_over_D 列が無い passes.csv では available=False",
          qc0["available"] is False)
    check("必須列には足していない (旧 passes.csv が読める)",
          "dv_over_D" not in sfagg2.REQUIRED_COLUMNS)
    check("**据え置き**: P2 のゲートには入っていない", "dv_over_D" not in sfagg2.P2_GATES)

    # (b) Δv/D を入れる。1 区間だけ大きく減速したことにする
    dvd = {sid: 0.0 for sid in ids}
    dvd[ids[0]] = -2.0 / (ss[ids[0]].length_m / X_HAT_RUN1[ids[0]])

    rows_raw = synth_rows(ss, run_id="dv", dv_over_D=dvd)          # δ 未適用
    path_raw = write_passes(tmp, rows_raw, "dv")
    tbl_raw = sfagg2.load_passes(path_raw, run_id="dv")
    rv_raw = sfagg2.run_value(tbl_raw, ss)

    qc = sfagg2.delta_qc(tbl_raw, ss, rv_raw, None)
    check("δ 未指定でも感度は出る",
          qc["available"] and qc["delta_s"] is None
          and math.isfinite(qc["sensitivity_pct_per_ms"]),
          f"{qc['sensitivity_pct_per_ms']:+.6f} %/ms")

    sid = ids[0]
    qc = sfagg2.delta_qc(tbl_raw, ss, rv_raw, delta)
    want = 100.0 * delta * tbl_raw[sid].get("dv_over_D")
    check("バイアス [%] = 100·δ·Δv/D",
          abs(qc["bias_pct_by_section"][sid] - want) < 1e-15,
          f"{qc['bias_pct_by_section'][sid]:+.6f}%")
    check("Δv=0 の区間は補正で動かない",
          abs(qc["x_hat_corrected_by_section"][ids[1]]
              - tbl_raw[ids[1]].get("x_hat_regress_arc_raw")) < 1e-15)
    check("減速区間だけ補正が効く (δ·Δv<0 なので x̂ は上がる)",
          qc["x_hat_corrected_by_section"][sid]
          > tbl_raw[sid].get("x_hat_regress_arc_raw"))
    check("δ が構成に無ければ観測量には当たっていない (what-if のまま)",
          qc["delta_applied_in_observable"] is False
          and qc["reproduces_x_hat_run"] is None)

    # (c) **反転 1** — δ を構成に書くと観測量が動く
    ss_d = synth_sectionset(delta_ms=delta_ms)
    rows_d = synth_rows(ss_d, run_id="dvd", dv_over_D=dvd, delta_ms=delta_ms)
    path_d = write_passes(tmp, rows_d, "dvd")
    tbl_d = sfagg2.load_passes(path_d, run_id="dvd")
    rv_d = sfagg2.run_value(tbl_d, ss_d)
    check("**反転**: δ を入れると x̂_run が動く",
          rv_d.x_hat_run != rv_raw.x_hat_run,
          f"{rv_raw.x_hat_run:.9f} -> {rv_d.x_hat_run:.9f}")
    w = ss.weights()
    # x̂/(1+δ·Δv/D) なので **向きは逆**。一次で −100·δ·Σw·Δv/D、二次の残りが 5e-6 %。
    shift = 100.0 * (rv_d.x_hat_run - rv_raw.x_hat_run) / rv_raw.x_hat_run
    check("動く向きと大きさは −100·δ·Δv/D の加重平均 (一次)",
          abs(shift + sum(w[s] * 100.0 * delta * dvd[s] for s in ids)) < 2e-5,
          f"{shift:+.6f}%")
    check("端点推定量には当たらない (旧観測量との対比が保たれる)",
          all(tbl_d[s].get("x_hat_arc") == tbl_raw[s].get("x_hat_arc") for s in ids))
    # `endpoint_gap` は **推定量を替えたことによる動き**。端点列に δ が当たっていない
    # 以上、補正後の回帰と突き合わせたら δ のぶんが混ざる。**δ 未補正どうしで比べる**
    # ので、δ を入れても動かないのが正しい (δ の動きは delta_qc 側が持つ)。
    check("endpoint_gap は δ で動かない (δ 未補正どうしの比較)",
          abs(rv_d.endpoint_gap - rv_raw.endpoint_gap) < 1e-12,
          f"{rv_raw.endpoint_gap:+.6f}% -> {rv_d.endpoint_gap:+.6f}%")
    check("regress_gap も δ で動かない (δ は両方に同じ係数で当たる)",
          abs(rv_d.regress_gap - rv_raw.regress_gap) < 1e-9,
          f"{rv_raw.regress_gap:+.6f}% -> {rv_d.regress_gap:+.6f}%")
    check("δ 未補正の走行代表値も併記される (検算の材料)",
          abs(rv_d.x_hat_run_regress_arc_raw - rv_raw.x_hat_run) < 1e-12)

    # (d) **検算** — `*_raw` + δ から Stage 1 の値を再現できる
    qc_d = sfagg2.delta_qc(tbl_d, ss_d, rv_d, delta)
    check("delta_applied_in_observable", qc_d["delta_applied_in_observable"] is True)
    check("`*_raw` 列を見ている (二重補正しない)",
          qc_d["raw_column"] == "x_hat_regress_arc_raw")
    check("**検算**: raw + δ が x̂_run を再現する", qc_d["reproduces_x_hat_run"] is True)
    check("補正で動いた量 [%] は raw 基準",
          abs(qc_d["x_hat_run_shift_pct"] - shift) < 1e-6,
          f"{qc_d['x_hat_run_shift_pct']:+.6f}%")

    # 順序の退行検出器: **区間ごとに当ててから加重平均** (逆順だと Δv/D の違いが潰れる)。
    x_raw_run = sum(w[s] * tbl_d[s].get("x_hat_regress_arc_raw") for s in ids)
    dvd_w = sum(w[s] * dvd[s] for s in ids)
    check("平均してから補正した値とは一致しない (順序が効いている)",
          abs(sfobs.delta_correct(x_raw_run, dvd_w, delta) - rv_d.x_hat_run) > 1e-12,
          f"{sfobs.delta_correct(x_raw_run, dvd_w, delta):.12f} vs {rv_d.x_hat_run:.12f}")

    # (e) **反転 2** — δ は fingerprint を割る
    meta_raw = synth_meta(rows_raw, ss, path_raw)
    meta_d = synth_meta(rows_d, ss_d, path_d)
    a = sfagg2.aggregate_run(tbl_raw, ss, meta=meta_raw)
    b = sfagg2.aggregate_run(tbl_d, ss_d, meta=meta_d)
    check("**反転**: δ が違えば config_fingerprint が割れる",
          a["config_fingerprint"] != b["config_fingerprint"],
          f"{a['config_fingerprint'][:12]} != {b['config_fingerprint'][:12]}")
    check("割れているので Stage 3 は混ぜない", sfcfg.mixed_config([a, b]))
    check("**据え置き**: P2 の採否は δ で動かない",
          a["p2_verdict"] == b["p2_verdict"] is True)

    # (f) **passes.csv 自身と構成を突き合わせる**（fingerprint は構成しか見ていない）
    #     ここが抜けると「δ 補正済みの passes.csv を δ 無しの構成で集計」が静かに通り、
    #     補正後の x̂_run が「δ 無し」の digest で記録されて未補正の走行と平均される。
    check("delta_ms_in_passes は passes.csv の記録を返す",
          sfagg2.delta_ms_in_passes(tbl_d) == delta_ms
          and sfagg2.delta_ms_in_passes(tbl_raw) is None)
    raises("δ 補正済みの passes.csv を δ 無しの構成で集計したら止まる",
           lambda: sfagg2.aggregate_run(tbl_d, ss, meta=meta_raw), "δ の食い違い")
    raises("構成に δ を足して再抽出していない passes.csv も止まる",
           lambda: sfagg2.aggregate_run(tbl_raw, ss_d, meta=meta_d), "δ の食い違い")
    ss_d2 = synth_sectionset(delta_ms=40.0)
    raises("δ の値が違うだけでも止まる",
           lambda: sfagg2.aggregate_run(tbl_d, ss_d2, meta=meta_d), "δ の食い違い")
    check("一致していれば通る（偽陽性が無い）",
          sfagg2.aggregate_run(tbl_d, ss_d, meta=meta_d)["p2_verdict"] is True)
    # 1 走行の中で δ が混在していたら Stage 1 の壊れ方
    mixed = [dict(r) for r in rows_d]
    mixed[0]["delta_ms_applied"] = 30.0
    tbl_mixed = sfagg2.load_passes(write_passes(tmp, mixed, "dvmix"), run_id="dvmix")
    raises("1 走行の中で δ が混在していたら止まる",
           lambda: sfagg2.delta_ms_in_passes(tbl_mixed), "揃っていない")

    # (g) 二重補正の事故を構造的に止める
    raises("構成と違う δ で検算しようとしたら止まる",
           lambda: sfagg2.aggregate_run(tbl_d, ss_d, meta=meta_d, delta_s=0.030),
           "δ の食い違い")
    check("δ を省略すると構成から取る",
          abs(sfagg2.aggregate_run(tbl_d, ss_d, meta=meta_d)["delta_qc"]["delta_s"]
              - delta) < 1e-15)
    # 構成に δ を足したのに **再抽出していない** passes.csv は検算で落ちる
    # (`delta_ms_applied` が空のまま = Stage 1 が当てていない)。
    qc_stale = sfagg2.delta_qc(tbl_raw, ss_d, sfagg2.run_value(tbl_raw, ss_d), delta)
    check("構成だけ δ を足して再抽出していない passes.csv は当たっていない扱い",
          qc_stale["delta_applied_in_observable"] is False)



# ---------------------------------------------------------------------------
# [10] Phase B — `regress_gap` の帯 (meta.qc.regress_gap_band)。warn であって fatal ではない
# ---------------------------------------------------------------------------
def test_regress_gap_band(tmp: Path) -> None:
    print("\n[10] Phase B: regress_gap の帯 (構成ドリフトの検出器)")
    ss0 = synth_sectionset()
    tbl = sfagg2.load_passes(write_passes(tmp, synth_rows(ss0, run_id="band"), "band"))
    pay0 = sfagg2.aggregate_run(tbl, ss0)
    g = pay0["regress_gap"]

    def band_warns(pay: dict) -> list[str]:
        # meta.json 無しで回しているので「meta.json が無い」の warn は常に 1 本出る。帯の warn だけを見る
        return [w for w in pay["warnings"] if "regress_gap" in w]

    check("帯が無ければ run.json の regress_gap_band は None、帯の警告も無い",
          pay0["regress_gap_band"] is None and band_warns(pay0) == [], str(pay0["warnings"]))
    check("合成の regress_gap は −0.04% (REGRESS_GAP_FRAC)", abs(g - 100 * REGRESS_GAP_FRAC) < 1e-9,
          f"{g:+.4f}%")

    def with_band(lo, hi, **extra):
        ss = synth_sectionset()
        ss.doc["meta"]["qc"] = {"regress_gap_band": {"lo_pct": lo, "hi_pct": hi, **extra}}
        return ss

    ss_in = with_band(-0.05, -0.03, baseline_pct=-0.04, source="synthetic")
    pay_in = sfagg2.aggregate_run(tbl, ss_in)
    check("帯の内側: 警告なし、記録に inside=True と帯の値が残る",
          band_warns(pay_in) == [] and pay_in["regress_gap_band"]["inside"] is True
          and pay_in["regress_gap_band"]["lo_pct"] == -0.05
          and pay_in["regress_gap_band"]["source"] == "synthetic"
          and abs(pay_in["regress_gap_band"]["value_pct"] - g) < 1e-12,
          str(pay_in["regress_gap_band"]))
    ss_out = with_band(-0.03, -0.02)
    pay_out = sfagg2.aggregate_run(tbl, ss_out)
    check("帯の外側: warnings に名指しで出る (構成ドリフトの疑い)",
          any("regress_gap" in w and "帯" in w and "構成ドリフト" in w for w in pay_out["warnings"])
          and pay_out["regress_gap_band"]["inside"] is False, str(pay_out["warnings"]))
    check("帯の外側でも P2 も x̂_run も動かない (warn であって gate ではない)",
          pay_out["p2_verdict"] is True and pay_out["x_hat_run"] == pay0["x_hat_run"])
    check("帯の境界は内側 (ベースライン 7 走行の min/max がそのまま通る)",
          band_warns(sfagg2.aggregate_run(tbl, with_band(g, g))) == [])

    # **fingerprint は動かない。** meta.qc を fatal に入れると帯を引き直すたびに
    # ベースラインが使えなくなる。ここが Phase B の成立条件 (計画書 §4.1)。
    check("meta.qc は config_fingerprint を動かさない (fatal 材料に入らない)",
          pay_in["config_fingerprint"] == pay0["config_fingerprint"] == pay_out["config_fingerprint"]
          and sfcfg.fatal_materials(ss_in) == sfcfg.fatal_materials(ss0),
          pay0["config_fingerprint"][:16])
    check("meta.qc は geometry_sha256 も動かさない", ss_in.geometry_sha256 == ss0.geometry_sha256)

    # 壊れた帯は集計の前に止める (黙って素通りさせない)
    raises("lo/hi が無い帯は AggregateError", lambda: sfagg2.aggregate_run(tbl, with_band(None, -0.02)),
           "lo_pct / hi_pct")
    raises("lo > hi の帯は AggregateError", lambda: sfagg2.aggregate_run(tbl, with_band(-0.02, -0.05)),
           "不正")


# ---------------------------------------------------------------------------
def main() -> int:
    tmp = Path(tempfile.mkdtemp(prefix="sfagg_aggregate_"))
    try:
        test_load(tmp)
        test_check_against_sections(tmp)
        test_p2_gates(tmp)
        test_run_value(tmp)
        test_v7(tmp)
        test_run_json(tmp)
        test_stage1_consistency(tmp)
        test_cli(tmp)
        test_delta_qc(tmp)
        test_regress_gap_band(tmp)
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
