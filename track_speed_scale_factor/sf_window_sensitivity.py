#!/usr/bin/env python3
"""窓依存性の感度解析 — `trace.csv.gz` から窓を切り直して x̂ / σ_run の窓依存を出す。

doc §15.8 の項目 A。§15.3 で「同一車線の入れ子の窓（sf_057 [10,145] ⊃ sf_101 [40,120]）
だけで平均 x̂ が 0.120% 動く」ことが分かったが、**2 点しか無いので窓の何が効いたのか
（長さか位置か端点か）が切り分けられていない。** ここでは trace を使って窓を連続的に
振り、x̂ と σ_run を窓の関数として出す。

**bag は要らない。** `sf_extract_run.py` が窓の中の pose / vel / imu / ndt を
`trace.csv.gz` に落としているので、その中の**部分窓**は再計算できる。

窓の確定は `sfagg.sections._window_from_block` の手順（s=s_lo / s=s_hi を横切る時刻・
位置を pose 列の線形補間で求める）をそのまま再実装し、観測量は `sfagg.observable` の
関数（`arc_length` / `integrate_velocity` / `velocity_at`）を **import して共有**する。
分母の流儀を書き写すと気づけないズレが入るため。

## 再現できない 1 点（設計上の限界）

trace は**窓の中だけ**を持つ（`observable.trace_rows` の docstring）。元の窓
[0.5, L-0.5] の端点補間は s<0.5 / s>L-0.5 の pose を anchor に使っており、
**その 2 本は trace に無い。** よって

- 部分窓（内側に 1 pose 間隔 ≒ 0.8 m 以上詰めたもの）: **手順まで同一**
- 元の窓そのもの: 端点補間ができず `--trim 0` は「内側 pose をそのまま端点にした窓」

になる。`--selfcheck` がこの差を実測で出す（x̂ で 0.00x% オーダー）。感度解析の
グリッドは既定で trim ≥ 1 m から始めるので、比較される窓はすべて同一手順で作られる。

## モード

    profile   区間を幅 W の連続ビンに割って**局所 x̂ のプロファイル**を出す。
              任意の窓の x̂ はビン値の長さ加重平均なので、窓依存の機構そのもの。
    trim      両端 / 上流端のみ / 下流端のみ を c [m] 詰める掃引（**詰め掃引**）。
    slide     長さ W の窓を stride ずつ滑らせる（長さ効果と位置効果の分離）。
    pair      2 つの窓（--pair-a / --pair-b）を直接比較する。§15.3 の 0.120% の追試用。

いずれも走行ごとに x̂_run（区間が複数なら長さ加重）を作り、`sfagg.stats.sigma_run`
で σ_run を出す。**σ_run の定義（区間集合と重みを固定して走行間 sd を取る）は動かさない。**
"""
from __future__ import annotations

import argparse
import csv
import glob
import gzip
import math
import os
import sys
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Iterable, Optional, Sequence

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import stats as sfstats  # noqa: E402
from sfagg.observable import (  # noqa: E402
    arc_length,
    delta_correct,
    integrate_velocity,
    velocity_at,
)

MIN_BLOCK = 3


# ---------------------------------------------------------------------------
# trace の読み込み
# ---------------------------------------------------------------------------
@dataclass
class PassTrace:
    """1 走行 × 1 区間 × 1 パス分の trace。窓を切り直すのに必要な列だけ持つ。"""

    run_id: str
    section_id: str
    pass_idx: int
    pose_t: np.ndarray          # int64 [ns]
    pose_xy: np.ndarray         # (N,2)
    pose_s: np.ndarray          # 区間ポリラインへの弧長投影 [m]
    pose_lat: np.ndarray        # 符号つき横オフセット [m]
    vel_t: np.ndarray           # int64 [ns]
    vel_v: np.ndarray           # [m/s]

    @property
    def s_range(self) -> tuple[float, float]:
        return float(self.pose_s.min()), float(self.pose_s.max())


def _f(v: str) -> float:
    return float(v) if v not in ("", None) else float("nan")


def load_traces(path: Path, run_id: Optional[str] = None) -> dict[tuple[str, int], PassTrace]:
    """`*.trace.csv.gz` を (section_id, pass_idx) -> PassTrace に読む。"""
    rid = run_id or path.name.split(".")[0]
    pose: dict[tuple[str, int], list] = {}
    vel: dict[tuple[str, int], list] = {}
    with gzip.open(path, "rt", newline="") as fh:
        for r in csv.DictReader(fh):
            key = (r["section_id"], int(r["pass_idx"]))
            src = r["src"]
            if src == "pose":
                pose.setdefault(key, []).append(
                    (int(r["t_ns"]), _f(r["x"]), _f(r["y"]),
                     _f(r["s_along"]), _f(r["lat_offset_signed"])))
            elif src == "vel":
                vel.setdefault(key, []).append((int(r["t_ns"]), _f(r["v_wheel"])))

    out: dict[tuple[str, int], PassTrace] = {}
    for key, rows in pose.items():
        rows.sort(key=lambda a: a[0])
        p = np.asarray(rows, dtype=float)
        vrows = sorted(vel.get(key, []), key=lambda a: a[0])
        if len(vrows) < 2:
            continue
        v = np.asarray(vrows, dtype=float)
        out[key] = PassTrace(
            run_id=rid, section_id=key[0], pass_idx=key[1],
            pose_t=np.asarray([r[0] for r in rows], dtype=np.int64),
            pose_xy=p[:, 1:3].copy(), pose_s=p[:, 3].copy(), pose_lat=p[:, 4].copy(),
            vel_t=np.asarray([r[0] for r in vrows], dtype=np.int64),
            vel_v=v[:, 1].copy())
    return out


def load_passes(path: Path) -> dict[tuple[str, int], dict]:
    """`*.passes.csv` の found 行を (section_id, pass_idx) -> row に読む（照合用）。"""
    out = {}
    with open(path, newline="") as fh:
        for r in csv.DictReader(fh):
            if r.get("found") == "True":
                out[(r["section_id"], int(r["pass_idx"]))] = r
    return out


# ---------------------------------------------------------------------------
# 窓の切り直し
# ---------------------------------------------------------------------------
@dataclass
class Recut:
    """部分窓 1 つ分の観測量。`compute_pass` の x̂ 系の列と同じ定義。"""

    ok: bool
    reason: str = ""
    s_lo: float = float("nan")
    s_hi: float = float("nan")
    s_entry: float = float("nan")
    s_exit: float = float("nan")
    span_m: float = float("nan")
    n_poses: int = 0
    t_entry_ns: int = 0
    t_exit_ns: int = 0
    duration_s: float = float("nan")
    d_arc_m: float = float("nan")
    d_chord_m: float = float("nan")
    d_wheel_m: float = float("nan")
    x_hat_arc: float = float("nan")
    x_hat_chord: float = float("nan")
    arc_chord_pct: float = float("nan")
    v_entry: float = float("nan")
    v_exit: float = float("nan")
    dv: float = float("nan")
    dv_over_D: float = float("nan")
    v_min: float = float("nan")
    v_mean: float = float("nan")
    lat_off_med_m: float = float("nan")


def recut(tr: PassTrace, s_lo: float, s_hi: float) -> Recut:
    """`sfagg.sections._window_from_block` と同じ手順で [s_lo, s_hi] の窓を作る。

    pose 列 (`tr.pose_*`) は元の窓の `core` そのもので、弧長方向に連続した 1 塊。
    そのため塊の選び直し（`gated_blocks`）は不要で、境界の内挿だけを再現する。
    """
    if not (s_hi > s_lo):
        return Recut(False, "empty_window", s_lo, s_hi)
    s, t, xy = tr.pose_s, tr.pose_t, tr.pose_xy
    inside = np.where((s > s_lo) & (s < s_hi))[0]
    if len(inside) < MIN_BLOCK:
        return Recut(False, "no_pose_inside_boundary", s_lo, s_hi)
    ka, kb = int(inside[0]), int(inside[-1])

    def cross(k_in: int, k_out: int, target: float):
        s_in, s_out = s[k_in], s[k_out]
        if s_in == s_out:
            return float(t[k_in]), xy[k_in]
        w = (target - s_out) / (s_in - s_out)
        if not (0.0 <= w <= 1.0):
            return float(t[k_in]), xy[k_in]
        return (float(t[k_out] + w * (t[k_in] - t[k_out])),
                xy[k_out] + w * (xy[k_in] - xy[k_out]))

    if ka > 0:
        t_entry, p_entry = cross(ka, ka - 1, s_lo)
        s_entry = s_lo
    else:
        t_entry, p_entry, s_entry = float(t[ka]), xy[ka], float(s[ka])
    if kb < len(s) - 1:
        t_exit, p_exit = cross(kb, kb + 1, s_hi)
        s_exit = s_hi
    else:
        t_exit, p_exit, s_exit = float(t[kb]), xy[kb], float(s[kb])

    t0, t1 = int(round(t_entry)), int(round(t_exit))
    core = np.arange(ka, kb + 1)
    pts = np.vstack([np.asarray(p_entry, float), xy[core], np.asarray(p_exit, float)])
    d_arc = arc_length(pts)
    d_chord = float(np.linalg.norm(np.asarray(p_exit, float) - np.asarray(p_entry, float)))
    d_wheel = integrate_velocity(tr.vel_t, tr.vel_v, t0, t1)
    if d_wheel is None or d_wheel <= 0:
        return Recut(False, "velocity_window_not_covered", s_lo, s_hi)

    vm = (tr.vel_t >= t0) & (tr.vel_t <= t1)
    vv = tr.vel_v[vm]
    v_entry = velocity_at(tr.vel_t, tr.vel_v, t0)
    v_exit = velocity_at(tr.vel_t, tr.vel_v, t1)
    dur = (t1 - t0) * 1e-9
    return Recut(
        True, "", s_lo, s_hi, s_entry, s_exit, s_exit - s_entry, int(core.size), t0, t1, dur,
        d_arc, d_chord, d_wheel, d_arc / d_wheel, d_chord / d_wheel,
        100.0 * (d_arc - d_chord) / d_chord if d_chord > 0 else float("nan"),
        v_entry, v_exit, v_exit - v_entry, (v_exit - v_entry) / d_wheel,
        float(vv.min()) if vv.size else float("nan"),
        d_wheel / max(dur, 1e-9),
        float(np.median(tr.pose_lat[core])) if core.size else float("nan"))


# ---------------------------------------------------------------------------
# 走行をまたいだ集計
# ---------------------------------------------------------------------------
@dataclass
class RunSet:
    """1 方向グループの走行集合。run_id -> {section_id: PassTrace}。"""

    label: str
    traces: dict[str, dict[str, PassTrace]]
    passes: dict[str, dict[str, dict]]
    lengths: dict[str, float]

    @property
    def run_ids(self) -> list[str]:
        return sorted(self.traces)

    @property
    def section_ids(self) -> list[str]:
        return sorted(self.lengths)


def load_runset(run_dir: Path, label: str, sections: Optional[Sequence[str]] = None,
                pass_idx: int = 0) -> RunSet:
    traces: dict[str, dict[str, PassTrace]] = {}
    passes: dict[str, dict[str, dict]] = {}
    lengths: dict[str, float] = {}
    for tp in sorted(run_dir.glob("*.trace.csv.gz")):
        rid = tp.name.split(".")[0]
        tmap = load_traces(tp, rid)
        pp = run_dir / f"{rid}.passes.csv"
        prow = load_passes(pp) if pp.exists() else {}
        for (sid, pidx), tr in sorted(tmap.items()):
            if pidx != pass_idx:
                continue
            if sections and sid not in sections:
                continue
            traces.setdefault(rid, {})[sid] = tr
            if (sid, pidx) in prow:
                passes.setdefault(rid, {})[sid] = prow[(sid, pidx)]
                lengths[sid] = float(prow[(sid, pidx)]["length_m"])
            else:
                lengths.setdefault(sid, float("nan"))
    return RunSet(label, traces, passes, lengths)


@dataclass
class WindowResult:
    """1 つの窓定義に対する群レベルの結果。"""

    name: str
    spans: dict[str, float]                  # section_id -> 窓長 [m]
    x_hat_run: dict[str, float]              # run_id -> 長さ加重 x̂
    per_section: dict[str, dict[str, float]]  # section_id -> run_id -> x̂
    dv_over_D_run: dict[str, float]
    v_min_run: dict[str, float]
    arc_chord_run: dict[str, float]
    sigma: sfstats.SigmaRun
    n_dropped: int
    reasons: dict[str, int]

    @property
    def total_span(self) -> float:
        return float(sum(v for v in self.spans.values() if np.isfinite(v)))

    @property
    def x_bar(self) -> float:
        return self.sigma.x_bar


def evaluate_window(rs: RunSet, wins: dict[str, tuple[float, float]],
                    name: str, *, delta_ms: Optional[float] = None,
                    estimator: str = "endpoint",
                    est_kw: Optional[dict] = None) -> WindowResult:
    """区間ごとの [s_lo, s_hi] を全走行に当てて x̂_run と σ_run を出す。

    ある走行でどれか 1 区間が切り出せなかったら、その走行は落とす（P2 の区間 AND と
    同じ扱い。窓を変えたら採択走行も変わる、というのは実際にそうなので隠さない）。
    重みは**その窓の実測 span の長さ比**（`weights: length` の定義をそのまま部分窓へ）。

    `estimator` に `endpoint` 以外を渡すと x̂ をその推定量で置き換える（§17.11）。
    **δ 補正は推定量に依らず後段で当たる** — `dv_over_D` は窓端の速度差 / 車輪距離で、
    推定量の選び方と独立だから。だから 2 つは合成できる。
    """
    per_section: dict[str, dict[str, float]] = {sid: {} for sid in wins}
    x_run: dict[str, float] = {}
    dvd_run: dict[str, float] = {}
    vmin_run: dict[str, float] = {}
    ac_run: dict[str, float] = {}
    spans: dict[str, list[float]] = {sid: [] for sid in wins}
    reasons: dict[str, int] = {}
    dropped = 0

    for rid in rs.run_ids:
        cuts: dict[str, Recut] = {}
        bad = False
        for sid, (lo, hi) in wins.items():
            tr = rs.traces.get(rid, {}).get(sid)
            if tr is None:
                reasons["no_trace"] = reasons.get("no_trace", 0) + 1
                bad = True
                break
            c = recut(tr, lo, hi)
            if not c.ok:
                reasons[c.reason] = reasons.get(c.reason, 0) + 1
                bad = True
                break
            if estimator != "endpoint":
                xa = estimate_x(tr, lo, hi, estimator, **(est_kw or {}))
                if xa is None or not np.isfinite(xa):
                    reasons[f"{estimator}_failed"] = reasons.get(f"{estimator}_failed", 0) + 1
                    bad = True
                    break
                c = replace(c, x_hat_arc=xa)
            cuts[sid] = c
        if bad:
            dropped += 1
            continue
        w = np.asarray([cuts[sid].span_m for sid in wins], float)
        x = np.asarray([cuts[sid].x_hat_arc for sid in wins], float)
        if delta_ms is not None:
            x = np.asarray([delta_correct(cuts[sid].x_hat_arc, cuts[sid].dv_over_D,
                                          delta_ms * 1e-3) for sid in wins], float)
        w = w / w.sum()
        x_run[rid] = float(np.dot(w, x))
        dvd_run[rid] = float(np.dot(w, [cuts[sid].dv_over_D for sid in wins]))
        vmin_run[rid] = float(min(cuts[sid].v_min for sid in wins))
        ac_run[rid] = float(np.dot(w, [cuts[sid].arc_chord_pct for sid in wins]))
        for i, sid in enumerate(wins):
            per_section[sid][rid] = float(x[i])
            spans[sid].append(cuts[sid].span_m)

    sig = sfstats.sigma_run([x_run[r] for r in sorted(x_run)])
    span_mean = {sid: (float(np.mean(v)) if v else float("nan")) for sid, v in spans.items()}
    return WindowResult(name, span_mean, x_run, per_section, dvd_run, vmin_run,
                        ac_run, sig, dropped, reasons)


def pct(x: float) -> float:
    """相対量 [%]。σ_run / sd はすべてこの単位で扱う（設計と同じ）。"""
    return 100.0 * x


def sd_pct(vals: Iterable[float]) -> float:
    a = np.asarray(list(vals), float)
    return float(a.std(ddof=1) / a.mean() * 100.0) if a.size > 1 else float("nan")


# ---------------------------------------------------------------------------
# モード
# ---------------------------------------------------------------------------
def mode_selfcheck(rs: RunSet) -> None:
    """再構成の忠実度。元の窓を trace から切り直して passes.csv と比べる。

    trace には境界内挿の anchor（窓の外側の pose）が無いので、**一致しないのが正しい。**
    ここで出るのは「再構成の床」で、感度解析で読む差はこれより大きくないと意味が無い。
    """
    print("=== 再構成の忠実度（元の窓 vs trace 再構成。差は境界 anchor 欠落ぶん） ===")
    print(f"{'run':>8} {'section':>8} {'x̂ pipeline':>12} {'x̂ recut':>12} "
          f"{'Δ [%]':>9} {'span pipe':>10} {'span recut':>11}")
    dif = []
    for rid in rs.run_ids:
        for sid in rs.section_ids:
            tr = rs.traces.get(rid, {}).get(sid)
            row = rs.passes.get(rid, {}).get(sid)
            if tr is None or row is None:
                continue
            lo, hi = tr.pose_s.min() - 1e-9, tr.pose_s.max() + 1e-9
            c = recut(tr, lo, hi)
            if not c.ok:
                print(f"{rid:>8} {sid:>8}  recut 失敗: {c.reason}")
                continue
            xp = float(row["x_hat_arc"])
            d = pct(c.x_hat_arc / xp - 1.0)
            dif.append(d)
            print(f"{rid:>8} {sid:>8} {xp:12.6f} {c.x_hat_arc:12.6f} {d:+9.4f} "
                  f"{float(row['span_m']):10.3f} {c.span_m:11.3f}")
    if dif:
        a = np.asarray(dif)
        print(f"\n  |Δ| 中央値 {np.median(np.abs(a)):.4f}% / 最大 {np.abs(a).max():.4f}%"
              f" / 平均 {a.mean():+.4f}%")
        print("  → 感度解析のグリッドは既定で両端 1 m 以上詰めた窓だけを比べるので、"
              "比較対象はすべて同一手順で作られる")


def _fmt_win(w: WindowResult, extra: str = "") -> str:
    s = w.sigma
    return (f"{w.name:>22} {w.total_span:7.1f} {s.n:3d} {w.x_bar:11.6f} "
            f"{pct(w.x_bar - 1):+8.4f} {s.sigma_run_raw * 100:8.4f} "
            f"{s.ci_lo * 100:7.4f} {s.ci_hi * 100:7.4f} {extra}")


def _header() -> None:
    print(f"{'窓':>22} {'ΣD[m]':>7} {'N':>3} {'x̂':>11} {'x̂-1[%]':>8} "
          f"{'σ_run[%]':>8} {'CI_lo':>7} {'CI_hi':>7}")


def mode_trim(rs: RunSet, trims: Sequence[float], side: str,
              delta_ms: Optional[float], margin: float = 1.5) -> list[WindowResult]:
    """両端 / 片端を c [m] 詰める掃引。"""
    out = []
    _header()
    for c in trims:
        wins = {}
        skip = False
        for sid in rs.section_ids:
            lo0, hi0 = _base_range(rs, sid, margin)
            lo = lo0 + c if side in ("both", "head") else lo0
            hi = hi0 - c if side in ("both", "tail") else hi0
            if hi - lo < 20.0:
                skip = True
            wins[sid] = (lo, hi)
        if skip:
            continue
        r = evaluate_window(rs, wins, f"{side} trim {c:g} m", delta_ms=delta_ms)
        out.append(r)
        drop = f"drop {r.n_dropped}" if r.n_dropped else ""
        print(_fmt_win(r, drop))
    return out


def _base_range(rs: RunSet, sid: str, margin: float = 0.0) -> tuple[float, float]:
    """全走行に共通して pose がある s の範囲（窓の共通土台）。

    `margin` は土台の内側に置く逃げ幅。**これが 0 だと土台の端の窓だけ境界内挿の
    anchor（窓の外の pose）が無くなり、他の窓と手順が変わる**（`--mode selfcheck`
    が出す 0.02〜0.04% の差がそれ）。pose 間隔は 10 Hz × 10 m/s で 1.0 m なので
    既定 1.5 m で全走行の anchor が入る。
    """
    los, his = [], []
    for rid in rs.run_ids:
        tr = rs.traces.get(rid, {}).get(sid)
        if tr is not None:
            los.append(tr.pose_s.min())
            his.append(tr.pose_s.max())
    if not los:
        return (float("nan"), float("nan"))
    return (float(max(los)) + margin, float(min(his)) - margin)


def mode_slide(rs: RunSet, width: float, stride: float,
               delta_ms: Optional[float], margin: float = 1.5) -> list[WindowResult]:
    """長さ `width` の窓を `stride` ずつ滑らせる。長さを固定して位置だけ振る。"""
    out = []
    _header()
    sid_list = rs.section_ids
    if len(sid_list) != 1:
        print("  ※ slide は 1 区間のときだけ意味が明確なので、区間ごとに回す")
    for sid in sid_list:
        lo0, hi0 = _base_range(rs, sid, margin)
        if not np.isfinite(lo0) or hi0 - lo0 < width:
            print(f"  {sid}: 窓長 {width} m が土台 {hi0 - lo0:.1f} m を超える")
            continue
        s = lo0
        while s + width <= hi0 + 1e-6:
            r = evaluate_window(rs, {sid: (s, s + width)},
                                f"{sid} [{s:.0f},{s + width:.0f}]", delta_ms=delta_ms)
            out.append(r)
            print(_fmt_win(r, f"drop {r.n_dropped}" if r.n_dropped else ""))
            s += stride
    return out


def mode_profile(rs: RunSet, bin_m: float, delta_ms: Optional[float],
                 margin: float = 1.5) -> None:
    """区間を幅 `bin_m` の連続ビンに割り、局所 x̂ のプロファイルを出す。

    任意の窓の x̂ は（分母加重の）ビン値の平均なので、これが窓依存の機構そのもの。
    """
    for sid in rs.section_ids:
        lo0, hi0 = _base_range(rs, sid, margin)
        n = int(math.floor((hi0 - lo0) / bin_m))
        if n < 2:
            continue
        print(f"\n=== 局所 x̂ プロファイル {rs.label} / {sid}  "
              f"土台 s∈[{lo0:.1f},{hi0:.1f}]  ビン {bin_m:g} m × {n} ===")
        print(f"{'s 区間':>16} {'N':>3} {'x̂_bin':>11} {'x̂-1[%]':>8} {'走行間sd[%]':>11} "
              f"{'mean Δv/D':>10} {'v_min':>6} {'arc-chord[%]':>12}")
        rows = []
        for i in range(n):
            lo, hi = lo0 + i * bin_m, lo0 + (i + 1) * bin_m
            r = evaluate_window(rs, {sid: (lo, hi)}, f"[{lo:.0f},{hi:.0f}]",
                                delta_ms=delta_ms)
            if r.sigma.n == 0:
                print(f"{'[%.0f,%.0f]' % (lo, hi):>16}   —  切り出せず {r.reasons}")
                continue
            sd = sd_pct(r.x_hat_run.values())
            dvd = float(np.mean(list(r.dv_over_D_run.values())))
            vmn = float(np.min(list(r.v_min_run.values())))
            ac = float(np.mean(list(r.arc_chord_run.values())))
            rows.append((lo, hi, r, sd, dvd, vmn, ac))
            print(f"{'[%.0f,%.0f]' % (lo, hi):>16} {r.sigma.n:3d} {r.x_bar:11.6f} "
                  f"{pct(r.x_bar - 1):+8.4f} {sd:11.4f} {dvd:+10.5f} {vmn:6.2f} {ac:12.4f}")
        if len(rows) > 1:
            xs = np.asarray([r[2].x_bar for r in rows])
            mid = np.asarray([(r[0] + r[1]) / 2 for r in rows])
            rng = pct(xs.max() / xs.min() - 1.0)
            sl = np.polyfit(mid, pct(xs - 1), 1)[0]
            print(f"\n  ビン間レンジ {rng:.4f}%  /  s に対する傾き {sl:+.5f} %/m"
                  f"  ({sl * (hi0 - lo0):+.4f}% / 区間長)")
            print(f"  ビン平均の走行間 sd {np.mean([r[3] for r in rows]):.4f}%"
                  f"  /  ビン間の空間ばらつき {xs.std(ddof=1) / xs.mean() * 100:.4f}%")


def mode_pair(rs: RunSet, a: tuple[float, float], b: tuple[float, float],
              delta_ms: Optional[float]) -> None:
    """2 つの窓を直接比較する（§15.3 の 0.120% の追試）。"""
    sid = rs.section_ids[0]
    _header()
    ra = evaluate_window(rs, {sid: a}, f"A [{a[0]:.1f},{a[1]:.1f}]", delta_ms=delta_ms)
    rb = evaluate_window(rs, {sid: b}, f"B [{b[0]:.1f},{b[1]:.1f}]", delta_ms=delta_ms)
    print(_fmt_win(ra))
    print(_fmt_win(rb))
    print(f"\n  Δx̂ (B−A) = {pct(rb.x_bar / ra.x_bar - 1):+.4f} %")
    print(f"  走行別 Δ:  " + "  ".join(
        f"{r}:{pct(rb.x_hat_run[r] / ra.x_hat_run[r] - 1):+.4f}"
        for r in sorted(set(ra.x_hat_run) & set(rb.x_hat_run))))
    print(f"  σ_run  A {ra.sigma.sigma_run_raw * 100:.4f}%  →  "
          f"B {rb.sigma.sigma_run_raw * 100:.4f}%")


# ---------------------------------------------------------------------------
# 端点モデル: x̂ = x_true * (1 + Δe / D)
# ---------------------------------------------------------------------------
# `d_arc` は窓を s の交差で切っているので **公称スパンにほぼ等しい**
# (実測: span 119.001 m に対し d_arc 119.078 m。差は横揺れぶん)。一方
# `d_wheel` は「pose が s_lo / s_hi を横切った時刻」の間の車輪積分なので、
# pose の縦方向オフセット e(s) の分だけ窓の物理長がずれる:
#
#   s(t) = sigma(t) + e(sigma(t))            e: 場所固定の縦オフセット
#   d_arc   ~= s_hi - s_lo = D
#   d_wheel ~= (D - (e(s_hi) - e(s_lo))) / x_true
#   => x_hat ~= x_true * (1 + Delta_e / D),   Delta_e = e(s_hi) - e(s_lo)
#
# 効きが 1/D で、e が場所固定なら **走行を積んでも消えない**。σ_run には
# ほとんど乗らないので σ_run を見ているだけでは気づけない量である。
def offset_profile(tr: PassTrace, grid: np.ndarray,
                   detrend: bool = True) -> tuple[np.ndarray, float]:
    """1 パスから縦オフセット残差 e(s) を復元する。

    `(s - s0) - x_bar * (車輪積分距離)` を s の関数として見たもの。線形成分は
    SF そのものなので既定で落とす (`detrend`)。**窓どうしの差を予測するぶんには
    線形成分は全窓に同じだけ乗るので落として構わない。**
    戻りは (grid 上に内挿した残差 [m], 走行内 LSQ の x_bar)。
    """
    s, t = tr.pose_s, tr.pose_t
    k0 = int(np.searchsorted(t, tr.vel_t[0], side="right"))
    s, t = s[k0:], t[k0:]
    if s.size < MIN_BLOCK:
        return np.full(grid.shape, np.nan), float("nan")
    t0 = int(t[0])
    wd = np.asarray([integrate_velocity(tr.vel_t, tr.vel_v, t0, int(ti)) if ti > t0 else 0.0
                     for ti in t], float)
    m = np.isfinite(wd)
    s, wd = s[m], wd[m]
    ds = s - s[0]
    x_bar = float(np.dot(ds, wd) / np.dot(wd, wd))
    r = ds - x_bar * wd
    if detrend:
        r = r - np.polyval(np.polyfit(s, r, 1), s)
    return np.interp(grid, s, r), x_bar


def mode_offset(rs: RunSet, step: float, margin: float) -> None:
    """e(s) を全走行で復元し、**場所固定かどうか**を走行間相関で検定する。

    場所固定なら窓依存は走行を積んでも消えないバイアス、非再現なら σ_run に
    乗るノイズ。**どちらなのかで対策が正反対になる**ので、ここを分ける。
    """
    for sid in rs.section_ids:
        lo0, hi0 = _base_range(rs, sid, margin)
        grid = np.arange(lo0 + step, hi0 - step + 1e-9, step)
        if grid.size < 5:
            continue
        print(f"\n=== 縦オフセット e(s) の復元 {rs.label} / {sid}  "
              f"s∈[{grid[0]:.1f},{grid[-1]:.1f}] / {step:g} m 刻み ===")
        print(f"{'run':>8} {'x̄_lsq':>10} {'残差rms[m]':>11} {'p2p[m]':>8}")
        rows = {}
        for rid in rs.run_ids:
            tr = rs.traces.get(rid, {}).get(sid)
            if tr is None:
                continue
            e, xb = offset_profile(tr, grid)
            if not np.isfinite(e).all():
                continue
            rows[rid] = e
            print(f"{rid:>8} {xb:10.6f} {e.std():11.4f} {e.max() - e.min():8.4f}")
        if len(rows) < 3:
            print("  走行が足りない")
            continue
        M = np.asarray([rows[r] for r in sorted(rows)])
        mean = M.mean(0)
        C = np.corrcoef(M)
        iu = np.triu_indices(len(M), 1)
        rep = mean.std()
        nonrep = float(np.mean([(M[i] - mean).std() for i in range(len(M))]))
        print(f"\n  ペア相関 中央値 {np.median(C[iu]):.3f} / "
              f"レンジ [{C[iu].min():.3f}, {C[iu].max():.3f}] ({len(iu[0])} ペア)")
        print("  各走行 vs 他 N-1 本平均: " + " ".join(
            f"{r}={np.corrcoef(M[i], np.delete(M, i, 0).mean(0))[0, 1]:.3f}"
            for i, r in enumerate(sorted(rows))))
        print(f"  **再現成分** rms {rep * 100:.2f} cm / p2p {(mean.max() - mean.min()) * 100:.2f} cm")
        print(f"  非再現成分  rms {nonrep * 100:.2f} cm  → 分散比 {rep**2 / nonrep**2:.2f}")
        sd_de = float(np.std(np.diff(mean, n=1), ddof=1))
        print(f"\n  窓 1 つの x̂ に乗るバイアス: sd(Δe)/D ≒ "
              f"{rep * math.sqrt(2) * 100:.2f} cm / D")
        for D in (80.0, 135.0, 195.0, 500.0):
            print(f"    D={D:5.0f} m → {pct(rep * math.sqrt(2) / D):.4f} %", end="")
            print("   ← デッドバンド 0.02% 未満" if pct(rep * math.sqrt(2) / D) < 0.02 else "")
        need = rep * math.sqrt(2) / 2e-4
        print(f"  0.02% に収める窓長  D ≧ **{need:.0f} m**（1 区間だけで済ませる場合）")
        print(f"  e(s) 再現プロファイル [cm]:")
        for i in range(0, len(grid), max(1, len(grid) // 12)):
            print(f"    s={grid[i]:6.1f}  {mean[i] * 100:+7.2f}")


def mode_width(rs: RunSet, widths: Sequence[float], stride: float,
               margin: float, delta_ms: Optional[float]) -> None:
    """窓長 W ごとに窓を滑らせ、**位置による x̂ のばらつき**と σ_run を出す。

    端点モデルが正しければ `W * sd_pos` は W に依らない定数 (= √2·rms(e))。
    σ_run 側は `sd^2 = sigma_inf^2 + (k/W)^2` で分解する。
    """
    for sid in rs.section_ids:
        lo0, hi0 = _base_range(rs, sid, margin)
        print(f"\n=== 窓長 W の掃引 {rs.label} / {sid}  土台 {hi0 - lo0:.1f} m ===")
        print(f"{'W[m]':>6} {'窓数':>5} {'mean x̂':>10} {'sd_pos[%]':>10} "
              f"{'W·sd_pos':>9} {'sd_run[%]':>10} {'W·sd_run':>9}")
        acc = []
        for W in widths:
            if hi0 - lo0 < W:
                continue
            xs, sdr = [], []
            s = lo0
            while s + W <= hi0 + 1e-6:
                r = evaluate_window(rs, {sid: (s, s + W)}, "", delta_ms=delta_ms)
                if r.sigma.n == len(rs.run_ids):
                    xs.append(r.x_bar)
                    sdr.append(sd_pct(r.x_hat_run.values()))
                s += stride
            if len(xs) < 2:
                continue
            xs = np.asarray(xs)
            sp = xs.std(ddof=1) / xs.mean() * 100
            sr = float(np.mean(sdr))
            acc.append((W, sp, sr, len(xs)))
            print(f"{W:6.0f} {len(xs):5d} {xs.mean():10.6f} {sp:10.4f} "
                  f"{W * sp:9.3f} {sr:10.4f} {W * sr:9.3f}")
        if len(acc) >= 3:
            a = np.asarray(acc, float)
            k = a[:, 0] * a[:, 1]
            print(f"\n  W·sd_pos: 平均 {k.mean():.2f} / sd {k.std(ddof=1):.2f} "
                  f"({k.std(ddof=1) / k.mean() * 100:.0f}% ばらつき)"
                  f"  → 1/D スケーリングと整合" if k.std(ddof=1) / k.mean() < 0.35
                  else f"\n  W·sd_pos が W に依存している (1/D では説明しきれない)")
            print(f"  Δe の実効振幅 = W·sd_pos/100 = {k.mean() / 100 * 100:.2f} cm")
            # sd_run(W) = sqrt(sigma_inf^2 + (k/W)^2) の分解。
            # **相対残差**で合わせる — 二乗の絶対残差で解くと W が小さい側
            # (sd が 5 倍大きい) だけで決まってしまい、sigma_inf が過大に出る。
            WW, yy = a[:, 0], a[:, 2]

            def rel_rms(sinf: float) -> tuple[float, float]:
                """sigma_inf を固定したときの最良 k と相対残差 rms [%]。"""
                lo, hi = 0.0, 100.0
                for _ in range(80):
                    m1, m2 = lo + (hi - lo) / 3, hi - (hi - lo) / 3
                    f = lambda k: np.sqrt(np.mean(
                        ((np.sqrt(sinf ** 2 + (k / WW) ** 2) - yy) / yy) ** 2))
                    lo, hi = (lo, m2) if f(m1) < f(m2) else (m1, hi)
                k = (lo + hi) / 2
                return k, 100 * float(np.sqrt(np.mean(
                    ((np.sqrt(sinf ** 2 + (k / WW) ** 2) - yy) / yy) ** 2)))

            k0, r0 = rel_rms(0.0)
            print(f"  sd_run 分解: **純 1/D** (σ_∞ = 0) で端点 {k0:.2f} cm/D、"
                  f"相対残差 rms {r0:.1f} %")
            # sigma_inf を上げていって、当てはまりが 1.5 倍悪化する手前を上限とする
            ub = None
            for sinf in np.arange(0.002, 0.121, 0.002):
                _, rr = rel_rms(sinf)
                if rr > max(r0 * 1.5, r0 + 2.0):
                    ub = sinf
                    break
            if ub is not None:
                print(f"  D に依らない成分 σ_∞ の上限 ≒ **{ub:.3f} %** "
                      f"(これを超えると当てはまりが 1.5 倍悪化)")
                print(f"  → この窓長レンジで観測される σ_run は **ほぼ全部が端点ノイズ**で、"
                      f"走行間の真の SF ばらつきはこの上限より下")


# ---------------------------------------------------------------------------
# 推定量の比較 — 現行は実質「両端 2 点」の推定量である
# ---------------------------------------------------------------------------
# x_hat = d_arc / d_wheel は、分子が窓の公称スパンにほぼ等しい (§16.4) ため
# **窓の両端 2 点の pose 誤差だけで揺れる**。窓の中の pose は 100 本以上あるのに
# 使われていない。全 pose を使う推定量に替えると端点ノイズは平均化されるはずで、
# どれだけ効くかを同一の窓で比べる。
#
#   (a) endpoint : 現行。x_hat = d_arc / d_wheel
#   (b) regress  : 窓内の全 pose で s_pose = x * (車輪積分距離) + c を OLS
#   (c) endavg   : 両端 `--end-avg` m ぶんの pose を平均して端点を作る
#
# **(b)(c) は観測量の定義変更なので `config_fingerprint` が割れる。**
# ここは「どれだけ改善しうるか」を測るだけで、置き換えの提案ではない。
# 推定量の一覧。すべて「窓内の pose の弧長 s_i と、窓頭からの車輪積分距離 W_i」から
# 傾き x を作る。endpoint だけは recut の観測量そのものなので別扱い。
#
#   endpoint     現行。x̂ = d_arc / d_wheel。**両端 2 点でしか決まらない**
#   regress      全 pose の OLS（切片あり）
#   nointercept  全 pose の OLS（切片なし = 窓頭の 1 点に原点を固定）
#   endavg       両端 `--end-avg` m の pose を平均して端点を作る
#   gls          e(s) の指数相関を共分散に入れた GLS（§17.12）
#   theilsen     Theil-Sen（中央値傾き）。外れ pose に対する頑健性の確認用
#
# **どれも endpoint 以外は観測量の定義変更なので `config_fingerprint` が割れる。**
# 分子（従属変数）の流儀が 2 つあり、**これは分散ではなくバイアスの話**である。
#
#   proj  s_along  = 区間ポリラインへの弧長投影。横方向の pose ノイズが射影で落ちるが、
#                    **実際の蛇行も一緒に落ちる**（実測 -0.026%）
#   arc   Σ‖Δp‖   = 現行 d_arc と同じ流儀。蛇行を拾うが、
#                    **pose ノイズで弧長が膨らむ**（E[‖Δp‖] ≈ d + σ_perp²/(2d)、実測 +0.017%）
#
# 車輪は実経路（蛇行込み）を回すので、**分子として正しいのは arc のほう**。
# `_arc` 付きの推定量は「現行と同じ分子のまま、全 pose 平均化だけ入れる」もので、
# 絶対値をほとんど動かさずに分散だけ取りに行ける。
ESTIMATOR_NAMES = ("endpoint", "regress", "nointercept", "endavg", "gls", "theilsen",
                   "regress_arc", "nointercept_arc", "endavg_arc", "gls_arc")


def pose_wheel(tr: PassTrace, s_lo: float, s_hi: float,
               min_poses: int = 10, depvar: str = "proj"
               ) -> Optional[tuple[np.ndarray, np.ndarray]]:
    """窓内の (pose 側の進行距離 s_i, 窓頭からの車輪積分距離 W_i)。両方 0 起点。

    `depvar="proj"` は `s_along`（ポリライン投影）、`"arc"` は現行 `d_arc` と同じ
    Σ‖Δp‖ の累積。**どちらを使うかはバイアスの選択**（ESTIMATOR_NAMES の注記）。
    """
    s, t = tr.pose_s, tr.pose_t
    m = (s > s_lo) & (s < s_hi)
    if int(m.sum()) < min_poses:
        return None
    sm, tm = s[m], t[m]
    if depvar == "arc":
        xy = tr.pose_xy[m]
        sm = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(xy[:, 0]),
                                                       np.diff(xy[:, 1])))])
    elif depvar != "proj":
        raise ValueError(depvar)
    t0 = int(tm[0])
    wd = np.asarray([integrate_velocity(tr.vel_t, tr.vel_v, t0, int(ti)) if ti > t0 else 0.0
                     for ti in tm], float)
    ok = np.isfinite(wd)
    sm, wd = sm[ok], wd[ok]
    if len(sm) < min_poses:
        return None
    return sm - sm[0], wd


def _exp_cov(s: np.ndarray, lam: float, nugget: float) -> np.ndarray:
    """Σ = (1-nugget)·exp(-|Δs|/λ) + nugget·I。

    nugget は「スキャンごとに独立な成分」、指数部は「弧長方向に相関する成分」。
    **λ→0 で OLS に一致する。** 一方 endpoint 推定量が最適になるのは e(s) が
    ランダムウォーク（分散が s に比例して増える非定常）のときで、§16 の実測は
    rms 3.5 cm の**定常**過程だった。**現行推定量が最適でない理由がこれである。**
    """
    d = np.abs(s[:, None] - s[None, :])
    return (1.0 - nugget) * np.exp(-d / max(lam, 1e-9)) + nugget * np.eye(len(s))


def _gls_slope(sm: np.ndarray, wd: np.ndarray, lam: float, nugget: float) -> float:
    A = np.column_stack([wd, np.ones_like(wd)])
    C = _exp_cov(sm, lam, nugget)
    try:
        Ci_A = np.linalg.solve(C, A)
        Ci_y = np.linalg.solve(C, sm)
    except np.linalg.LinAlgError:
        return float("nan")
    coef = np.linalg.solve(A.T @ Ci_A, A.T @ Ci_y)
    return float(coef[0])


def _theilsen_slope(sm: np.ndarray, wd: np.ndarray, max_pairs: int = 20000) -> float:
    n = len(sm)
    i, j = np.triu_indices(n, k=1)
    dw = wd[j] - wd[i]
    ok = dw > 1.0                     # 1 m 未満の対は傾きが暴れるので落とす
    i, j, dw = i[ok], j[ok], dw[ok]
    if len(i) == 0:
        return float("nan")
    if len(i) > max_pairs:
        sel = np.linspace(0, len(i) - 1, max_pairs).astype(int)
        i, j, dw = i[sel], j[sel], dw[sel]
    return float(np.median((sm[j] - sm[i]) / dw))


def estimate_x(tr: PassTrace, s_lo: float, s_hi: float, name: str, *,
               end_avg: float = 10.0, gls_lambda: float = 20.0,
               gls_nugget: float = 0.05) -> Optional[float]:
    """窓 [s_lo, s_hi] に推定量 `name` を当てて x̂ を返す。"""
    if name == "endpoint":
        c = recut(tr, s_lo, s_hi)
        return float(c.x_hat_arc) if c.ok else None
    depvar = "proj"
    if name.endswith("_arc"):
        name, depvar = name[:-4], "arc"
    pw = pose_wheel(tr, s_lo, s_hi, depvar=depvar)
    if pw is None:
        return None
    sm, wd = pw
    if name == "regress":
        A = np.column_stack([wd, np.ones_like(wd)])
        return float(np.linalg.lstsq(A, sm, rcond=None)[0][0])
    if name == "nointercept":
        den = float(wd @ wd)
        return float((wd @ sm) / den) if den > 0 else None
    if name == "endavg":
        hi_m, lo_m = sm >= sm[-1] - end_avg, sm <= sm[0] + end_avg
        den = wd[hi_m].mean() - wd[lo_m].mean()
        return float((sm[hi_m].mean() - sm[lo_m].mean()) / den) if den > 0 else None
    if name == "gls":
        return _gls_slope(sm, wd, gls_lambda, gls_nugget)
    if name == "theilsen":
        return _theilsen_slope(sm, wd)
    raise ValueError(f"unknown estimator: {name}")


def estimator_set(tr: PassTrace, s_lo: float, s_hi: float,
                  end_avg: float = 10.0) -> Optional[tuple[float, float, float]]:
    """§16 当時の 3 推定量 (endpoint, regress, endavg)。`--mode estimator` 用。"""
    c = recut(tr, s_lo, s_hi)
    if not c.ok:
        return None
    pw = pose_wheel(tr, s_lo, s_hi)
    if pw is None:
        return None
    sm, wd = pw
    A = np.column_stack([wd, np.ones_like(wd)])
    reg = float(np.linalg.lstsq(A, sm, rcond=None)[0][0])
    hi_m, lo_m = sm >= sm[-1] - end_avg, sm <= sm[0] + end_avg
    den = wd[hi_m].mean() - wd[lo_m].mean()
    avg = float((sm[hi_m].mean() - sm[lo_m].mean()) / den) if den > 0 else float("nan")
    return c.x_hat_arc, reg, avg


def mode_estimator(rs: RunSet, widths: Sequence[float], stride: float,
                   margin: float, end_avg: float) -> None:
    """窓長ごとに窓を滑らせ、3 推定量の `sd_run` と「窓くじ」`sd_pos` を比べる。

    **窓 1 つで比べてはいけない** — σ_run は窓位置で 3.5 倍振れる (§16.5) ので、
    位置を振って平均しないと推定量の差か窓の当たり外れか分からない。
    """
    for sid in rs.section_ids:
        lo0, hi0 = _base_range(rs, sid, margin)
        print(f"\n=== 推定量の比較 {rs.label} / {sid}  土台 {hi0 - lo0:.1f} m "
              f"(端平均 {end_avg:g} m) ===")
        print(f"{'W[m]':>6} {'窓数':>5} | {'(a)端点2点[現行]':>21} | "
              f"{'(b)全pose回帰':>21} | {'(c)両端平均':>21}")
        print(f"{'':>6} {'':>5} | {'sd_run%':>9} {'窓くじ%':>11} | "
              f"{'sd_run%':>9} {'窓くじ%':>11} | {'sd_run%':>9} {'窓くじ%':>11}")
        for W in widths:
            if hi0 - lo0 < W:
                continue
            means = [[], [], []]
            sds = [[], [], []]
            s = lo0
            while s + W <= hi0 + 1e-6:
                vals = [estimator_set(rs.traces[r][sid], s, s + W, end_avg)
                        for r in rs.run_ids if sid in rs.traces.get(r, {})]
                vals = [v for v in vals if v is not None]
                if len(vals) == len(rs.run_ids):
                    a = np.asarray(vals)
                    for j in range(3):
                        means[j].append(a[:, j].mean())
                        sds[j].append(a[:, j].std(ddof=1) / a[:, j].mean() * 100)
                s += stride
            if len(means[0]) < 2:
                continue
            row = f"{W:6.0f} {len(means[0]):5d} |"
            for j in range(3):
                mj = np.asarray(means[j])
                row += (f" {np.mean(sds[j]):9.4f} "
                        f"{mj.std(ddof=1) / mj.mean() * 100:11.4f} |")
            print(row)


# ---------------------------------------------------------------------------
# 群レベルの推定量 × δ 比較 — 判定に使う数字そのものを出す
# ---------------------------------------------------------------------------
# `--mode estimator` は**区間ごとの** sd_run しか出さない。しかし判定に効くのは
# 「長さ加重した走行代表値 x̂_run の σ_run」と、そこから出る `runs_needed` である。
# しかも δ 補正と推定量は別々の成分に効く（doc §4.3 読みどころ 3）のに、
# **両方同時に当てた σ_run は誰も計算していなかった**（`--mode estimator` は
# `--delta-ms` を受け取らない唯一のモードだった）。ここを埋める。
#
# 窓 1 つで比べてはいけないので、**群まるごとの窓を同じ量だけ平行移動**して掃引する
# （doc の用語では **窓位置掃引**。窓の長さを変える「窓長掃引」= `--mode width`、
#  両端を詰める「詰め掃引」= `--mode trim` とは別物）。
# 詰め掃引だと窓が入れ子になって相関するので、位置を振るほうを既定にした。
def mode_groupest(rs: RunSet, estimators: Sequence[str], deltas: Sequence[Optional[float]],
                  group_trim: float, stride: float, margin: float,
                  nbase: Optional[int], target: float, est_kw: dict,
                  min_n: int = 3) -> None:
    """群の窓を平行移動しながら、推定量 × δ の σ_run と `runs_needed` を出す。"""
    bases = {sid: _base_range(rs, sid, margin) for sid in rs.section_ids}
    lens = {sid: (hi - lo) - 2.0 * group_trim for sid, (lo, hi) in bases.items()}
    if any(not np.isfinite(v) or v < 20.0 for v in lens.values()):
        print("土台が足りない区間がある:", {k: round(v, 1) for k, v in lens.items()})
        return
    offsets = np.arange(0.0, 2.0 * group_trim + 1e-9, stride)
    print(f"=== 群レベル 推定量 × δ  {rs.label}  区間 {rs.section_ids}  N={len(rs.run_ids)}")
    print(f"    窓長 {{{', '.join(f'{k}:{v:.1f}m' for k, v in lens.items())}}}  "
          f"(土台から両端 {group_trim:g} m 詰め) を {stride:g} m 刻みで "
          f"{len(offsets)} 位置に平行移動")
    if min_n <= 2:
        print("    ※ min_n=2 なので σ_run は df=1（= |x̂₁-x̂₂|/√2）。"
              "単独の値としては読めないが、**同一窓での推定量の対比**には使える")
    # doc（ロードマップ §1.2）の用語。**「崖」と呼んでいたものを 2 つに書き分けた**:
    #   許容上限 c(N) = 目標/√(1/N + 1/N_base)  … その N で目標を満たせる σ_run の上限。
    #                                              越えても **走行を足せば届く**
    #   到達限界 c(∞) = 目標·√N_base            … N をいくら積んでも届かない境界
    #                                              (runs_needed が None を返す)
    c_n = target * 100 / math.sqrt(1.0 / len(rs.run_ids) + 1.0 / (nbase or 10 ** 9))
    c_inf = target * 100 * math.sqrt(nbase) if nbase else float("inf")
    print(f"    判定: N_base={nbase} / 目標 {target * 100:.3f}% / "
          f"許容上限 c(N={len(rs.run_ids)})={c_n:.4f}% "
          f"(走行を足せば越えられる) / 到達限界 c(inf)={c_inf:.4f}% "
          f"(走行では越えられない)")
    print()
    # 「位置数」= 評価した窓位置の数（窓の本数ではない。窓位置掃引の n）。
    hdr = (f"{'推定量':>12} {'δ[ms]':>7} {'位置数':>4} | {'σ_run%':>18} | "
           f"{'runs_needed':>22} | {'x̄':>10} {'窓くじ%':>8}")
    print(hdr)
    print("-" * (len(hdr) + 6))
    for est in estimators:
        for dms in deltas:
            sig, xb = [], []
            for o in offsets:
                wins = {sid: (bases[sid][0] + o, bases[sid][0] + o + lens[sid])
                        for sid in rs.section_ids}
                r = evaluate_window(rs, wins, "", delta_ms=dms,
                                    estimator=est, est_kw=est_kw)
                if r.sigma.n < min_n:
                    continue
                sig.append(r.sigma.sigma_run_raw * 100.0)
                xb.append(r.x_bar)
            if len(sig) < 2:
                print(f"{est:>12} {('-' if dms is None else f'{dms:g}'):>7} "
                      f"{len(sig):4d} |  窓が足りない")
                continue
            a = np.asarray(sig)
            xa = np.asarray(xb)
            rn = [sfstats.runs_needed(v / 100.0, target, nbase) for v in a]
            fin = [v for v in rn if v is not None]
            med = float(np.median(a))
            rn_med = sfstats.runs_needed(med / 100.0, target, nbase)
            print(f"{est:>12} {('-' if dms is None else f'{dms:g}'):>7} {len(a):4d} | "
                  f"med {med:6.4f} [{a.min():6.4f},{a.max():6.4f}] | "
                  f"med σ→{str(rn_med):>4}  有限 {len(fin):2d}/{len(rn):2d}"
                  f"{('  中央 ' + str(int(np.median(fin)))) if fin else '':>10} | "
                  f"{xa.mean():10.6f} {xa.std(ddof=1) / xa.mean() * 100:8.4f}")
    print()
    print("  読み: 「med σ→」は σ_run の中央値から出した runs_needed、「有限 k/n」は")
    print("        窓位置ごとに出した runs_needed のうち有限だった数（到達限界 c(inf) の効き）。")
    print("        窓くじ% は x̄ の窓位置ばらつき = 絶対 SF の不確かさ（N では下がらない）。")


def write_csv(path: Path, results: Sequence[WindowResult], label: str,
              nbase: Optional[int] = sfstats.DEFAULT_N_BASE,
              target: float = 2e-4) -> None:
    # N_base は直書きしない (Phase B で 6 → 7 に変わった)。列名に値を入れて、
    # 後から読む人がどの N_base で出した σ_eff か分かるようにする。
    tag = f"nbase{nbase}" if nbase else "nbase_none"
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["group", "window", "total_span_m", "n_runs", "n_dropped",
                    "x_bar", "x_bar_minus1_pct", "sigma_run_pct",
                    "sigma_run_ci_lo_pct", "sigma_run_ci_hi_pct",
                    f"sigma_eff_pct_{tag}", f"runs_needed_{int(round(target * 1e4)):03d}",
                    "mean_dv_over_D", "min_v_min", "mean_arc_chord_pct"])
        for r in results:
            se = sfstats.sigma_eff(r.sigma.sigma_run_raw, r.sigma.n, nbase)
            rn = sfstats.runs_needed(r.sigma.sigma_run_raw, target, nbase)
            w.writerow([label, r.name, f"{r.total_span:.3f}", r.sigma.n, r.n_dropped,
                        f"{r.x_bar:.8f}", f"{pct(r.x_bar - 1):.5f}",
                        f"{r.sigma.sigma_run_raw * 100:.5f}",
                        f"{r.sigma.ci_lo * 100:.5f}", f"{r.sigma.ci_hi * 100:.5f}",
                        f"{se * 100:.5f}", "" if rn is None else rn,
                        f"{np.mean(list(r.dv_over_D_run.values())):.6f}" if r.dv_over_D_run else "",
                        f"{np.min(list(r.v_min_run.values())):.3f}" if r.v_min_run else "",
                        f"{np.mean(list(r.arc_chord_run.values())):.5f}" if r.arc_chord_run else ""])
    print(f"\n-> {path}")


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir", type=Path, help="sf_extract_run.py の出力ディレクトリ")
    ap.add_argument("--label", default="", help="表示用の群名（既定はディレクトリ名）")
    ap.add_argument("--mode", default="profile",
                    choices=["selfcheck", "profile", "trim", "slide", "pair",
                             "width", "offset", "estimator", "groupest"])
    ap.add_argument("--sections", default="", help="対象区間をカンマ区切りで限定")
    ap.add_argument("--bin", type=float, default=20.0, help="profile のビン幅 [m]")
    ap.add_argument("--trims", default="1,3,5,10,15,20,25,30",
                    help="trim の詰め幅 [m] をカンマ区切り")
    ap.add_argument("--side", default="both", choices=["both", "head", "tail"])
    ap.add_argument("--width", type=float, default=40.0, help="slide の窓長 [m]")
    ap.add_argument("--stride", type=float, default=10.0, help="slide の刻み [m]")
    ap.add_argument("--widths", default="20,30,40,50,60,80,100",
                    help="width モードの窓長 [m] をカンマ区切り")
    ap.add_argument("--end-avg", type=float, default=10.0,
                    help="estimator モード (c) の両端平均の幅 [m]")
    ap.add_argument("--step", type=float, default=2.0,
                    help="offset モードの e(s) 復元グリッド刻み [m]")
    ap.add_argument("--pair-a", default="", help="pair の窓 A を lo,hi で")
    ap.add_argument("--pair-b", default="", help="pair の窓 B を lo,hi で")
    ap.add_argument("--margin", type=float, default=1.5,
                    help="土台の内側に置く逃げ幅 [m]。境界内挿の anchor を確保する")
    ap.add_argument("--delta-ms", type=float, default=None,
                    help="δ 補正を x̂ に当てる [ms]（QC 用。既定は当てない）")
    ap.add_argument("--estimators", default="endpoint,regress,endavg",
                    help=f"groupest で比べる推定量。選べるのは {','.join(ESTIMATOR_NAMES)}")
    ap.add_argument("--deltas-ms", default="",
                    help="groupest で当てる δ をカンマ区切り [ms]。空なら --delta-ms と "
                         "補正なしの 2 通り")
    ap.add_argument("--group-trim", type=float, default=10.0,
                    help="groupest の窓を土台から両端いくら詰めるか [m]。"
                         "この 2 倍が平行移動の掃引幅になる")
    ap.add_argument("--gls-lambda", type=float, default=20.0,
                    help="gls 推定量の e(s) 相関長 [m]")
    ap.add_argument("--gls-nugget", type=float, default=0.05,
                    help="gls 推定量の白色成分の分散比 [0,1]")
    ap.add_argument("--min-n", type=int, default=3,
                    help="groupest で σ_run を出す最小走行数。N=2 のデータでは 2 にする"
                         "（df=1 になるので単独の値としては読めない）")
    ap.add_argument("--n-base", type=int, default=sfstats.DEFAULT_N_BASE,
                    help="runs_needed の N_base（0 で None 扱い。既定は sfagg.stats.DEFAULT_N_BASE = "
                         "Phase B で確定した 7）")
    ap.add_argument("--target", type=float, default=2e-4,
                    help="runs_needed の目標デッドバンド（相対量。既定 0.02%%）")
    ap.add_argument("-o", "--out-csv", type=Path, default=None)
    a = ap.parse_args(argv)

    secs = [s for s in a.sections.split(",") if s] or None
    rs = load_runset(a.run_dir, a.label or a.run_dir.name, secs)
    if not rs.traces:
        print(f"trace が無い: {a.run_dir}", file=sys.stderr)
        return 2
    print(f"# {rs.label}: {len(rs.run_ids)} 走行 × {len(rs.section_ids)} 区間"
          f"  ({', '.join(rs.section_ids)})")
    for sid in rs.section_ids:
        lo, hi = _base_range(rs, sid, a.margin)
        print(f"#   {sid}: 公称長 {rs.lengths.get(sid, float('nan')):.1f} m / "
              f"逃げ幅 {a.margin:g} m 後の土台 s∈[{lo:.2f}, {hi:.2f}] ({hi - lo:.2f} m)")
    if a.delta_ms is not None:
        print(f"# δ 補正 ON: {a.delta_ms} ms（x̂ に当てている。判定用の値ではない）")
    print()

    results: list[WindowResult] = []
    if a.mode == "selfcheck":
        mode_selfcheck(rs)
    elif a.mode == "profile":
        mode_profile(rs, a.bin, a.delta_ms, a.margin)
    elif a.mode == "trim":
        trims = [float(x) for x in a.trims.split(",") if x]
        results = mode_trim(rs, trims, a.side, a.delta_ms, a.margin)
    elif a.mode == "slide":
        results = mode_slide(rs, a.width, a.stride, a.delta_ms, a.margin)
    elif a.mode == "width":
        mode_width(rs, [float(x) for x in a.widths.split(",") if x], a.stride,
                   a.margin, a.delta_ms)
    elif a.mode == "estimator":
        mode_estimator(rs, [float(x) for x in a.widths.split(",") if x], a.stride,
                       a.margin, a.end_avg)
    elif a.mode == "groupest":
        ests = [x for x in a.estimators.split(",") if x]
        bad = [e for e in ests if e not in ESTIMATOR_NAMES]
        if bad:
            print(f"未知の推定量: {bad}。選べるのは {ESTIMATOR_NAMES}", file=sys.stderr)
            return 2
        if a.deltas_ms:
            ds: list[Optional[float]] = [None if x in ("-", "none") else float(x)
                                         for x in a.deltas_ms.split(",") if x]
        else:
            ds = [None] + ([a.delta_ms] if a.delta_ms is not None else [])
        mode_groupest(rs, ests, ds, a.group_trim, a.stride, a.margin,
                      a.n_base or None, a.target,
                      dict(end_avg=a.end_avg, gls_lambda=a.gls_lambda,
                           gls_nugget=a.gls_nugget), a.min_n)
    elif a.mode == "offset":
        mode_offset(rs, a.step, a.margin)
    elif a.mode == "pair":
        pa = tuple(float(x) for x in a.pair_a.split(","))
        pb = tuple(float(x) for x in a.pair_b.split(","))
        mode_pair(rs, pa, pb, a.delta_ms)

    if a.out_csv and results:
        write_csv(a.out_csv, results, rs.label, a.n_base or None, a.target)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
