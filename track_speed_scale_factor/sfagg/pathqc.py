#!/usr/bin/env python3
"""sfagg.pathqc — 経路同一性の QC (実装 #4)。

設計: speed_scale_estimator_offline_aggregation.md
      §「IMU が要る理由」1 / §「走行間の経路同一性 (Stage 3 で評価)」/ 検証 V4

差分で系統項 (ε_map) が消えるという本ツールの前提は **毎回同じ経路を通ること**。
車線変更・回避挙動が入った走行は違う ε_map を通るので、丸ごと棄却しなければならない。
このモジュールはその判定材料を 3 段で作る:

    ① ω_z 統計      走行内の各区間の |ω_z| p99 / max / ノードゲート超過率の分布
                    (`observable` が passes.csv に出した列を、閾値調整のために束ねる)
    ② 横位置プロファイル
                    区間の弧長 s に固定したグリッド上の横位置。**グリッドは区間幾何から
                    決まる**ので、走行が違っても同じ格子で比べられる
    ③ 走行間比較     同じ区間・同じ s での横位置差。全走行の総当たりで取り、
                    0.5 m を超えるペアがあれば「経路が違う走行が混ざっている」と警告

**ここでは棄却しない。** ①〜③ は値と判定材料を作るだけで、走行採否 (P2) は Stage 2、
走行間の警告は Stage 3 の仕事。`path_gates()` は P2 のうち経路同一性に関わる 2 本
(`max_wz` / `max_lat_range_m`) を切り出したもので、#6 がそのまま使う。

閾値の出どころ (設計 §「着手前に決めたい未決事項」):
    1b  max_wz 0.05 rad/s / max_lat_range_m 3.0 m — 実測 2 走行に車線変更が無いので
        妥当性は未検証。**合成注入 (`inject_lane_change`) で検出できることを確認**した
        うえで暫定採用する、というのが設計の決め。その注入器がこのファイルにある
    1c  走行間の横位置差 0.5 m — 実測 2 走行では 0.04〜0.23 m。N が増えたら引き直す

CLI (疎通確認用):
    python3 -m sfagg.pathqc <sections.yaml> --trace runs/a.trace.csv.gz \
                                            --trace runs/b.trace.csv.gz
    python3 test_sfagg_pathqc.py             # 自己テスト (ROS も実 bag も不要)
    python3 test_sfagg_pathqc_real.py ...    # V4 (実 bag 2 走行 + 合成注入)
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import gzip
import itertools
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Optional, Sequence

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from sfagg import sections as sfsec  # noqa: E402


class PathQcError(RuntimeError):
    """経路 QC が作れない (グリッドが立たない / 区間が食い違う など)。"""


# 横位置プロファイルの再サンプル間隔 [m]。**pose の間隔 (10 Hz × 9.5 m/s ≒ 0.95 m) に
# 合わせてある。** 実 bag 2 走行で刻みを振ると、走行間の |横位置差| の最大 (sf_011) は
#
#   0.10 m  0.25 m  0.50 m  1.0 m | 1.5 m   2.0 m   5.0 m   10 m    20 m
#   0.2335  0.2335  0.2333  0.2331| 0.2338  0.2324  0.2351  0.2398  0.2424
#
# で、**0.1〜1.0 m が平坦**。それより細かくしても pose 間の補間が増えるだけで情報は
# 増えず、粗くすると平均が「格子がどこに当たるか」に左右されて 1.0 m 比で +4% 動く。
# 設計 V4 の実測値 0.04〜0.23 m はこの平坦な帯の値。
DEFAULT_GRID_STEP_M = 1.0

# 走行間の同一 s での横位置差の警告閾値 [m] (未決事項 1c)。実測 0.04〜0.23 m。
DEFAULT_WARN_LAT_DIFF_M = 0.5

# 比較に要る格子点の重なり (区間の有効格子点数に対する割合)。
# これを下回るペアは「比較していない」として扱う — 少ない重なりの平均を
# 0.5 m と比べると、通過の端だけが重なった走行を「経路が同じ」と誤判定する。
DEFAULT_MIN_OVERLAP_FRAC = 0.5

# 合成車線変更の既定 (設計 V4 の「3.5 m / 4 s」)。
DEFAULT_LANE_WIDTH_M = 3.5
DEFAULT_LANE_DURATION_S = 4.0

# 分布を出す passes.csv の列。閾値調整で見るのはこの 5 つ (設計 §P2 判定の但し書き)。
PATH_QC_KEYS: tuple[str, ...] = (
    "wz_abs_p99", "wz_abs_max", "wz_over_node_gate_frac", "lat_range_m",
    "lat_off_med_m", "dheading_p95",
)


@dataclass(frozen=True)
class PathQcParams:
    """経路 QC の定数。**x̂ には影響しない**ので `meta.aggregation` の凍結ブロックには入れない。

    `AggregationParams` と分けてあるのは `ObservableParams` と同じ理由 —
    ここを動かしても観測量は 1 ビットも変わらないので、`config_fingerprint` が
    QC の都合で動くのを避ける。
    """

    grid_step_m: float = DEFAULT_GRID_STEP_M
    warn_lat_diff_m: float = DEFAULT_WARN_LAT_DIFF_M
    min_overlap_frac: float = DEFAULT_MIN_OVERLAP_FRAC

    def as_meta(self) -> dict:
        return {"grid_step_m": self.grid_step_m,
                "warn_lat_diff_m": self.warn_lat_diff_m,
                "min_overlap_frac": self.min_overlap_frac}


# ---------------------------------------------------------------------------
# ① ω_z / 横位置レンジの分布
# ---------------------------------------------------------------------------
def qc_distribution(passes: Iterable, keys: Sequence[str] = PATH_QC_KEYS) -> dict:
    """`PassObservable` 列から QC 列の分布を作る。

    設計が「`wz_abs_p99` と `lat_range_m` はレポートに出して分布を見ながら
    運用開始後に調整する」と書いている、その分布。**判定はしない。**

    `found=False` の行と nan は数に入れない (落ちた区間の nan を 0 として混ぜると
    分布が閾値側に寄り、閾値を緩める方向の誤った根拠になる)。
    """
    out: dict = {}
    ok = [o for o in passes if getattr(o, "found", False)]
    for k in keys:
        v = np.asarray([o.get(k, float("nan")) for o in ok], dtype=float)
        v = v[np.isfinite(v)]
        if v.size == 0:
            out[k] = {"n": 0, "min": None, "p50": None, "p90": None, "max": None}
            continue
        out[k] = {
            "n": int(v.size),
            "min": float(v.min()),
            "p50": float(np.percentile(v, 50)),
            "p90": float(np.percentile(v, 90)),
            "max": float(v.max()),
        }
    return out


@dataclass(frozen=True)
class GateResult:
    """P2 のうち **経路同一性に関わる 2 本** の判定 (設計 §P2 判定)。

    P2 の残り (coverage / contiguous / env / ndt / v_min) は Stage 2 (#6) が持つ。
    ここに切り出したのは、閾値 `max_wz` / `max_lat_range_m` の根拠 (合成注入で
    検出できること = V4) がこのモジュールにあるため。
    """

    run_id: str
    section_id: str
    passed: bool
    failed: tuple[str, ...] = ()
    wz_abs_max: float = float("nan")
    lat_range_m: float = float("nan")
    lat_off_med_m: float = float("nan")
    max_wz: float = float("nan")
    max_lat_range_m: float = float("nan")
    max_lat_offset_m: float = float("nan")

    def __bool__(self) -> bool:
        return self.passed


def path_gates(o, params: Optional[sfsec.AggregationParams] = None) -> GateResult:
    """1 パスに対する経路同一性ゲート。

    `wz_abs_max` が nan (IMU が無い) のときは **通さない** — 「測れなかった」を
    「合格」に丸めると、IMU を落とした bag が黙って採用される。
    """
    params = params or sfsec.AggregationParams()
    common = dict(run_id=getattr(o, "run_id", ""), section_id=o.section_id,
                  max_wz=params.max_wz, max_lat_range_m=params.max_lat_range_m,
                  max_lat_offset_m=params.max_lat_offset_m)
    if not getattr(o, "found", False):
        return GateResult(passed=False, failed=("no_pass",), **common)

    wz = float(o.get("wz_abs_max", float("nan")))
    lat = float(o.get("lat_range_m", float("nan")))
    failed = []
    if not np.isfinite(wz):
        failed.append("wz_abs_max_missing")
    elif wz > params.max_wz:
        failed.append("wz_abs_max")
    if not np.isfinite(lat):
        failed.append("lat_range_missing")
    elif lat > params.max_lat_range_m:
        failed.append("lat_range_m")
    # B8b。区間採点 (rescore の B8b) と閾値を揃える — ここが食い違うと
    # 「採点を通った区間で走行が落ち続ける」(このモジュール冒頭の但し書き)。
    off = float(o.get("lat_off_med_m", float("nan")))
    if not np.isfinite(off):
        failed.append("lat_off_missing")
    elif abs(off) > params.max_lat_offset_m:
        failed.append("lat_off_med_m")
    return GateResult(passed=not failed, failed=tuple(failed),
                      wz_abs_max=wz, lat_range_m=lat, lat_off_med_m=off, **common)


def path_gates_run(passes: Iterable,
                   params: Optional[sfsec.AggregationParams] = None) -> list[GateResult]:
    return [path_gates(o, params) for o in passes]


# ---------------------------------------------------------------------------
# ② 横位置プロファイル
# ---------------------------------------------------------------------------
def section_grid(total_m: float, params: Optional[PathQcParams] = None) -> np.ndarray:
    """区間幾何だけから決まる弧長グリッド [m]。

    **走行に依存させないこと**が要点 — 走行ごとに格子を切ると、走行間比較が
    「別の格子どうしの補間の差」を見ることになり、経路の差と区別できなくなる。
    """
    params = params or PathQcParams()
    step = float(params.grid_step_m)
    if step <= 0 or total_m <= step:
        raise PathQcError(f"grid_step_m {step} が区間長 {total_m:.1f} m に対して不正")
    n = int(np.floor(total_m / step)) + 1
    return np.arange(n, dtype=float) * step


@dataclass(frozen=True)
class LateralProfile:
    """区間 1 本 × 通過 1 回の横位置プロファイル。設計 §レポート 4 の図の素。

    `lat` は `s` と同じ長さで、**試料が無い格子点は nan**。外挿はしない
    (端を外挿すると、通過が途中で切れた走行が「経路が同じ」に見えてしまう)。
    """

    run_id: str
    section_id: str
    pass_idx: int
    s: np.ndarray
    lat: np.ndarray
    n_samples: int = 0            # 元にした pose 数 (クランプ試料を外した後)
    s_min: float = float("nan")   # 実試料の弧長レンジ
    s_max: float = float("nan")

    @property
    def valid(self) -> np.ndarray:
        return np.isfinite(self.lat)

    @property
    def n_valid(self) -> int:
        return int(self.valid.sum())

    def range_m(self) -> float:
        """格子上の横位置レンジ。passes.csv の `lat_range_m` (生試料) の再サンプル版。"""
        v = self.lat[self.valid]
        return float(v.max() - v.min()) if v.size else float("nan")


def _dedupe_sorted(s: np.ndarray, lat: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """s 昇順・重複なしに整える。同じ s の試料は平均する。

    `np.interp` は xp が単調増加であることを要求する。区間内の s は普通は単調だが、
    停止・微小な蛇行で同値や逆転が出うるので、ここで決定論的に潰しておく。
    """
    order = np.argsort(s, kind="stable")
    s, lat = s[order], lat[order]
    uniq, inv = np.unique(s, return_inverse=True)
    if uniq.size == s.size:
        return s, lat
    acc = np.bincount(inv, weights=lat, minlength=uniq.size)
    cnt = np.bincount(inv, minlength=uniq.size)
    return uniq, acc / cnt


def profile_from_samples(run_id: str, section_id: str, pass_idx: int, total_m: float,
                         s: np.ndarray, lat: np.ndarray,
                         params: Optional[PathQcParams] = None) -> LateralProfile:
    """弧長 / 横位置の生試料をグリッドに載せる。"""
    params = params or PathQcParams()
    grid = section_grid(total_m, params)
    s = np.asarray(s, float)
    lat = np.asarray(lat, float)
    good = np.isfinite(s) & np.isfinite(lat)
    s, lat = s[good], lat[good]
    if s.size < 2:
        return LateralProfile(run_id=run_id, section_id=section_id, pass_idx=pass_idx,
                              s=grid, lat=np.full(grid.size, np.nan), n_samples=int(s.size))
    sd, ld = _dedupe_sorted(s, lat)
    out = np.interp(grid, sd, ld)
    out[(grid < sd[0]) | (grid > sd[-1])] = np.nan     # 外挿しない
    return LateralProfile(run_id=run_id, section_id=section_id, pass_idx=pass_idx,
                          s=grid, lat=out, n_samples=int(s.size),
                          s_min=float(sd[0]), s_max=float(sd[-1]))


def profile_from_window(sec: sfsec.Section, win: sfsec.PassWindow, run_id: str = "",
                        params: Optional[PathQcParams] = None) -> Optional[LateralProfile]:
    """`PassWindow` から作る (Stage 1 の経路。bag を読んだその場で使える)。

    使うのは `win.qc` — **クランプ試料を外した部分**。外し忘れると端の投影が
    s=0 / s=L に張り付いて横位置が化ける (V5 が見ているのと同じ落とし穴)。
    """
    if not win.found:
        return None
    idx = win.qc if len(win.qc) else win.core
    return profile_from_samples(run_id, sec.section_id, win.pass_idx, sec.total_m,
                                win.s_along[idx], win.lat_signed[idx], params)


def profiles_from_run(ss: sfsec.SectionSet, passes: Iterable, run_id: str = "",
                      params: Optional[PathQcParams] = None) -> list[LateralProfile]:
    """`observable.compute_run()` の戻りから全区間ぶん作る。"""
    out = []
    for o in passes:
        win = getattr(o, "window", None)
        if win is None or not win.found:
            continue
        p = profile_from_window(ss[o.section_id], win, run_id or getattr(o, "run_id", ""),
                                params)
        if p is not None:
            out.append(p)
    return out


def profiles_from_trace(path, ss: sfsec.SectionSet, run_id: Optional[str] = None,
                        params: Optional[PathQcParams] = None,
                        qc_only: bool = True) -> list[LateralProfile]:
    """`<run_id>.trace.csv[.gz]` から作る (Stage 3 の経路。**bag は要らない**)。

    設計が「bag を捨ててよい」と言えるのは、走行間の経路比較がここだけで完結するため。
    `qc_only` は trace の `qc` 列 (クランプ試料を外したか) で絞る指定で、
    既定 True が `profile_from_window` と同じ試料集合になる。
    """
    path = Path(path).expanduser()
    if run_id is None:
        name = path.name
        for suf in (".trace.csv.gz", ".trace.csv"):
            if name.endswith(suf):
                name = name[: -len(suf)]
                break
        run_id = name

    opener = gzip.open if path.suffix == ".gz" else open
    buckets: dict[tuple[str, int], list[tuple[float, float]]] = {}
    with opener(path, "rt", encoding="utf-8", newline="") as f:
        for row in csv.DictReader(f):
            if row.get("src") != "pose":
                continue
            if qc_only and str(row.get("qc", "1")) not in ("1", "True", "true"):
                continue
            s, lat = row.get("s_along", ""), row.get("lat_offset_signed", "")
            if s == "" or lat == "":
                continue
            key = (row["section_id"], int(row.get("pass_idx") or 0))
            buckets.setdefault(key, []).append((float(s), float(lat)))

    out = []
    for (sid, pidx), vals in sorted(buckets.items()):
        if sid not in ss.ids:
            raise PathQcError(f"{path.name}: 区間 {sid} が sections.yaml に無い")
        a = np.asarray(vals, float)
        out.append(profile_from_samples(run_id, sid, pidx, ss[sid].total_m,
                                        a[:, 0], a[:, 1], params))
    return out


# ---------------------------------------------------------------------------
# ③ 走行間比較
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class ProfileDiff:
    """2 走行の同一区間・同一 s における横位置差。

    `mean_abs_m` が設計の「走行間の同一 s での横位置差 0.04〜0.23 m」にあたる主指標。
    `mean_signed_m` を併記するのは、**符号つきの平均が「別の車線を走った」の直接の
    指標**だから — 蛇行 (符号が混ざる) と車線違い (符号が揃う) を分けて読める。
    """

    section_id: str
    run_a: str
    run_b: str
    comparable: bool
    reason: str = ""
    n_overlap: int = 0
    overlap_frac: float = float("nan")
    s_lo: float = float("nan")
    s_hi: float = float("nan")
    mean_abs_m: float = float("nan")
    max_abs_m: float = float("nan")
    rms_m: float = float("nan")
    mean_signed_m: float = float("nan")
    warn_lat_diff_m: float = DEFAULT_WARN_LAT_DIFF_M

    @property
    def over_threshold(self) -> bool:
        """閾値超過。比較できなかったペアは超過扱いにしない (別の警告で出す)。"""
        return bool(self.comparable and self.mean_abs_m > self.warn_lat_diff_m)


def compare_profiles(a: LateralProfile, b: LateralProfile,
                     params: Optional[PathQcParams] = None) -> ProfileDiff:
    """同一区間の 2 プロファイルを比べる。格子が同じであることを前提にする。"""
    params = params or PathQcParams()
    if a.section_id != b.section_id:
        raise PathQcError(f"区間が違う: {a.section_id} vs {b.section_id}")
    if a.s.shape != b.s.shape or not np.array_equal(a.s, b.s):
        # 格子が違うのは grid_step_m か区間幾何が食い違っている場合だけ。
        # 補間で合わせにいくと差の由来が分からなくなるので、ここは落とす。
        raise PathQcError(f"{a.section_id}: 格子が違う "
                          f"({a.s.size} 点 vs {b.s.size} 点)")
    common = dict(section_id=a.section_id, run_a=a.run_id, run_b=b.run_id,
                  warn_lat_diff_m=params.warn_lat_diff_m)

    m = a.valid & b.valid
    n_grid = int(max(a.n_valid, b.n_valid))
    n = int(m.sum())
    frac = n / n_grid if n_grid else 0.0
    if n < 2 or frac < params.min_overlap_frac:
        return ProfileDiff(comparable=False,
                           reason=f"overlap {n}/{n_grid} 点 ({frac:.2f}) が不足",
                           n_overlap=n, overlap_frac=frac, **common)
    d = a.lat[m] - b.lat[m]
    return ProfileDiff(
        comparable=True, n_overlap=n, overlap_frac=frac,
        s_lo=float(a.s[m].min()), s_hi=float(a.s[m].max()),
        mean_abs_m=float(np.abs(d).mean()), max_abs_m=float(np.abs(d).max()),
        rms_m=float(np.sqrt(np.mean(d ** 2))), mean_signed_m=float(d.mean()), **common)


def pairwise_diffs(profiles: Iterable[LateralProfile],
                   params: Optional[PathQcParams] = None) -> list[ProfileDiff]:
    """全走行の総当たり (設計「Stage 3 はこれを全採用走行の総当たりで計算し」)。

    区間ごとに走行を集め、走行 ID の辞書順で組を作る。同じ走行に複数通過がある
    (周回走行) 場合は `pass_idx` の小さい順に並べ、**同じ走行どうしは比べない**。
    """
    params = params or PathQcParams()
    by_sec: dict[str, list[LateralProfile]] = {}
    for p in profiles:
        by_sec.setdefault(p.section_id, []).append(p)
    out: list[ProfileDiff] = []
    for sid in sorted(by_sec):
        items = sorted(by_sec[sid], key=lambda p: (p.run_id, p.pass_idx))
        for a, b in itertools.combinations(items, 2):
            if a.run_id == b.run_id:
                continue
            out.append(compare_profiles(a, b, params))
    return out


def route_identity(profiles: Iterable[LateralProfile],
                   params: Optional[PathQcParams] = None) -> dict:
    """走行間の経路同一性のまとめ。Stage 3 のレポートと台帳に入る形。

    verdict は `ok` / `warn` / `no_pairs` の 3 値。**棄却はしない** — 経路が違う
    走行が混ざっていることを人に知らせるのが目的で、どれを外すかは人の判断
    (設計 §レポート「人間が判断するのは 4 つ」の 4 番目)。
    """
    params = params or PathQcParams()
    profiles = list(profiles)
    diffs = pairwise_diffs(profiles, params)
    runs = sorted({p.run_id for p in profiles})
    comparable = [d for d in diffs if d.comparable]
    over = [d for d in diffs if d.over_threshold]

    per_section: dict[str, dict] = {}
    for sid in sorted({d.section_id for d in diffs}):
        c = [d for d in comparable if d.section_id == sid]
        if not c:
            per_section[sid] = {"n_pairs": 0, "worst_mean_abs_m": None, "worst_pair": None}
            continue
        w = max(c, key=lambda d: d.mean_abs_m)
        per_section[sid] = {
            "n_pairs": len(c),
            "worst_mean_abs_m": w.mean_abs_m,
            "worst_pair": [w.run_a, w.run_b],
            "min_mean_abs_m": min(d.mean_abs_m for d in c),
            "worst_mean_signed_m": max(c, key=lambda d: abs(d.mean_signed_m)).mean_signed_m,
        }

    worst = max(comparable, key=lambda d: d.mean_abs_m) if comparable else None
    return {
        "params": params.as_meta(),
        "runs": runs,
        "n_profiles": len(profiles),
        "n_pairs": len(diffs),
        "n_comparable": len(comparable),
        "n_over_threshold": len(over),
        "over_threshold": [{"section_id": d.section_id, "run_a": d.run_a, "run_b": d.run_b,
                            "mean_abs_m": d.mean_abs_m, "mean_signed_m": d.mean_signed_m}
                           for d in over],
        "not_comparable": [{"section_id": d.section_id, "run_a": d.run_a, "run_b": d.run_b,
                            "reason": d.reason} for d in diffs if not d.comparable],
        "worst": None if worst is None else {
            "section_id": worst.section_id, "run_a": worst.run_a, "run_b": worst.run_b,
            "mean_abs_m": worst.mean_abs_m, "max_abs_m": worst.max_abs_m,
            "mean_signed_m": worst.mean_signed_m},
        "mean_abs_range_m": ([min(d.mean_abs_m for d in comparable),
                              max(d.mean_abs_m for d in comparable)] if comparable else None),
        "per_section": per_section,
        "verdict": ("no_pairs" if not diffs else ("warn" if over else "ok")),
    }


# ---------------------------------------------------------------------------
# 合成車線変更の注入 (V4 / 未決事項 1b)
# ---------------------------------------------------------------------------
def _transition(t_s: np.ndarray, t0: float, T: float, amp: float
                ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """[t0, t0+T] で 0 -> amp に滑らかに移る smoothstep と、その 1 階 / 2 階微分。

    **5 次** (6u⁵−15u⁴+10u³) を使う。3 次の 3u²−2u³ だと 2 階微分が両端で
    6·amp/T² から 0 に飛ぶので、注入した ω_z が**車線変更の開始した瞬間に階段になり、
    しかもそこが最大値になる** — まだ直進している時刻に最大の角速度が立つ、という
    物理的にありえない波形で検出器を試すことになる。5 次なら両端で 1 階も 2 階も 0。

    区間の外では値はクランプ、微分は 0。極値は解析的に決まる:
        max|ḋ| = 1.875·amp/T           (u = 1/2)
        max|d̈| = (10/√3)·amp/T²        (u = (1 ± 1/√3)/2 ≒ 0.211 / 0.789)
    """
    u = np.clip((t_s - t0) / T, 0.0, 1.0)
    inside = (t_s > t0) & (t_s < t0 + T)
    d = amp * (6.0 * u ** 5 - 15.0 * u ** 4 + 10.0 * u ** 3)
    dd = np.where(inside, amp * (30.0 * u ** 4 - 60.0 * u ** 3 + 30.0 * u ** 2) / T, 0.0)
    ddd = np.where(inside,
                   amp * (120.0 * u ** 3 - 180.0 * u ** 2 + 60.0 * u) / T ** 2, 0.0)
    return d, dd, ddd


# max|d̈| = MAX_ACCEL_COEF·amp/T²。注入した ω_z の最大は d̈ が最大の点で立つので、
# `wz_abs_max ≒ MAX_ACCEL_COEF·W/T²/v_ref` が検出器側の期待値になる。
MAX_ACCEL_COEF = 10.0 / math.sqrt(3.0)
MAX_SPEED_COEF = 1.875


def lane_change_offset(t_ns: np.ndarray, t_start_ns: int,
                       width_m: float = DEFAULT_LANE_WIDTH_M,
                       duration_s: float = DEFAULT_LANE_DURATION_S,
                       return_to_lane: bool = False
                       ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """車線変更の横変位 d(t) と ḋ / d̈。

    `return_to_lane=False` (既定) は **車線変更** — `duration_s` かけて隣の車線に移り、
    そのまま戻らない。実際の車線変更がそうであり、しかも「戻らない」ほうが厳しい
    条件になる: 以降の区間は横位置レンジが小さいまま 3.5 m ずれるので、
    **区間内 QC (`lat_range_m`) では捕まらず、走行間比較でしか出ない**。
    2 つの QC が別々の仕事をしていることの確認に使う。

    `return_to_lane=True` は **回避挙動** — 半分の時間で出て半分で戻る。
    """
    t = (np.asarray(t_ns, np.int64) - np.int64(t_start_ns)).astype(np.float64) * 1e-9
    if return_to_lane:
        d1, v1, a1 = _transition(t, 0.0, duration_s / 2.0, width_m)
        d2, v2, a2 = _transition(t, duration_s / 2.0, duration_s / 2.0, -width_m)
        return d1 + d2, v1 + v2, a1 + a2
    return _transition(t, 0.0, duration_s, width_m)


def inject_lane_change(sig, t_start_ns: int, width_m: float = DEFAULT_LANE_WIDTH_M,
                       duration_s: float = DEFAULT_LANE_DURATION_S,
                       return_to_lane: bool = False, v_ref: Optional[float] = None):
    """`RunSignals` に合成の車線変更を入れた **新しい** `RunSignals` を返す。

    設計 V4 の「合成した車線変更 (3.5 m / 4 s) を注入すると `wz_abs_max` > 0.05 と
    `lat_range_m` > 3.0 の両方で棄却されること」を確認するための注入器。
    未決事項 1b (実測 2 走行に車線変更が無いので閾値の妥当性が未検証) を、
    「検出できることを確認したうえで暫定採用」に持っていくのがこれの役割。

    やっていること:
        xy   += d(t) · n̂        n̂ = (−sin yaw, cos yaw)   進行方向の左向き法線
        yaw  += ψ(t)            ψ = arctan2(ḋ, v_ref)
        ω_z  += ψ̇(t)            ψ̇ = d̈ · v_ref / (v_ref² + ḋ²)

    ψ / ψ̇ を **参照速度 v_ref の解析式** で作るのは意図的。実測の車輪速を微分して
    作ると、量子化 0.0102 m/s が 200 Hz の差分で 0.026 rad/s の見かけの ω_z になり、
    閾値 0.05 rad/s の半分を占めてしまう — 検出器の試験にノイズを持ち込まないため、
    ここは解析値で入れる。v_ref 既定は変位が起きている窓の平均車輪速。

    弧長が伸びるので x̂ もわずかに上がる (合成直線で 3.5 m / 4 s を入れて +0.11%) が、
    この走行は P2 で丸ごと落ちるので x̂ には使われない。
    """
    t_end_ns = int(t_start_ns + duration_s * 1e9)
    if v_ref is None:
        m = (sig.t_vel_ns >= t_start_ns) & (sig.t_vel_ns <= t_end_ns)
        if not m.any():
            m = np.ones(len(sig.t_vel_ns), bool)
        if not len(sig.v_wheel):
            raise PathQcError("v_ref を決める車輪速が無い")
        v_ref = float(np.mean(sig.v_wheel[m]))
    if v_ref <= 0:
        raise PathQcError(f"v_ref が正でない: {v_ref}")

    d_p, dd_p, _ = lane_change_offset(sig.t_pose_ns, t_start_ns, width_m, duration_s,
                                      return_to_lane)
    n_hat = np.column_stack([-np.sin(sig.yaw), np.cos(sig.yaw)])
    xy = sig.xy + d_p[:, None] * n_hat
    yaw = sig.yaw + np.arctan2(dd_p, v_ref)

    if len(sig.t_imu_ns):
        _, dd_i, ddd_i = lane_change_offset(sig.t_imu_ns, t_start_ns, width_m, duration_s,
                                            return_to_lane)
        wz = sig.wz + ddd_i * v_ref / (v_ref ** 2 + dd_i ** 2)
    else:
        wz = sig.wz
    return dataclasses.replace(sig, xy=xy, yaw=yaw, wz=wz)


# ---------------------------------------------------------------------------
# CLI (疎通確認用。本番の出力は sf_decide.py / #9)
# ---------------------------------------------------------------------------
def _print_distribution(dist: dict) -> None:
    print(f"\n{'QC 列':>24} {'n':>4} {'min':>10} {'p50':>10} {'p90':>10} {'max':>10}")
    for k, v in dist.items():
        if not v["n"]:
            print(f"{k:>24} {0:>4} {'-':>10} {'-':>10} {'-':>10} {'-':>10}")
            continue
        print(f"{k:>24} {v['n']:>4} {v['min']:10.4f} {v['p50']:10.4f} "
              f"{v['p90']:10.4f} {v['max']:10.4f}")


def _print_route_identity(summary: dict) -> None:
    print(f"\n走行 {len(summary['runs'])} 本 / プロファイル {summary['n_profiles']} 本 / "
          f"ペア {summary['n_comparable']}/{summary['n_pairs']}   "
          f"判定 {summary['verdict']}")
    print(f"\n{'区間':>8} {'ペア':>4} {'最小|差|':>9} {'最大|差|':>9} {'符号つき':>9}   最悪ペア")
    for sid, v in summary["per_section"].items():
        if not v["n_pairs"]:
            print(f"{sid:>8} {0:>4} {'-':>9} {'-':>9} {'-':>9}")
            continue
        print(f"{sid:>8} {v['n_pairs']:>4} {v['min_mean_abs_m']:9.3f} "
              f"{v['worst_mean_abs_m']:9.3f} {v['worst_mean_signed_m']:+9.3f}   "
              + " vs ".join(v["worst_pair"]))
    rng = summary["mean_abs_range_m"]
    if rng:
        print(f"\n走行間の同一 s での横位置差 {rng[0]:.3f}〜{rng[1]:.3f} m "
              f"(警告閾値 {summary['params']['warn_lat_diff_m']} m)")
    for d in summary["over_threshold"]:
        print(f"! 経路が違う: {d['section_id']} {d['run_a']} vs {d['run_b']}  "
              f"|差| {d['mean_abs_m']:.3f} m (符号つき {d['mean_signed_m']:+.3f} m)")
    for d in summary["not_comparable"]:
        print(f"! 比較できない: {d['section_id']} {d['run_a']} vs {d['run_b']}  {d['reason']}")


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="経路同一性 QC (sfagg.pathqc) を trace.csv から確認する",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("sections", type=Path, help="sf_measurement_sections.yaml")
    ap.add_argument("--trace", action="append", required=True, metavar="PATH",
                    help="runs/<run_id>.trace.csv[.gz] (2 つ以上で総当たり比較)")
    ap.add_argument("--passes", action="append", default=[], metavar="PATH",
                    help="runs/<run_id>.passes.csv (ω_z 分布とゲート判定に使う)")
    ap.add_argument("--grid-step", type=float, default=DEFAULT_GRID_STEP_M)
    ap.add_argument("--warn-lat-diff", type=float, default=DEFAULT_WARN_LAT_DIFF_M)
    args = ap.parse_args(argv)

    ss = sfsec.load_sections(args.sections)
    params = PathQcParams(grid_step_m=args.grid_step, warn_lat_diff_m=args.warn_lat_diff)

    profiles: list[LateralProfile] = []
    for p in args.trace:
        got = profiles_from_trace(p, ss, params=params)
        print(f"{Path(p).name}: プロファイル {len(got)} 区間")
        profiles.extend(got)

    if args.passes:
        rows = []
        for p in args.passes:
            with Path(p).expanduser().open(newline="", encoding="utf-8") as f:
                rows.extend(_PassRow(r) for r in csv.DictReader(f))
        _print_distribution(qc_distribution(rows))
        bad = [g for g in path_gates_run(rows) if not g.passed]
        print(f"\n経路ゲート (max_wz / max_lat_range_m) 不合格 {len(bad)} / {len(rows)}")
        for g in bad:
            print(f"! {g.run_id} {g.section_id}: {', '.join(g.failed)}  "
                  f"wz_abs_max {g.wz_abs_max:.4f} / lat_range {g.lat_range_m:.3f}")

    _print_route_identity(route_identity(profiles, params))
    return 0


class _PassRow:
    """passes.csv の 1 行を `PassObservable` のように読ませる薄いラッパ (CLI 専用)。"""

    def __init__(self, row: dict) -> None:
        self._r = row
        self.run_id = row.get("run_id", "")
        self.section_id = row.get("section_id", "")
        self.found = str(row.get("found", "")).lower() == "true"

    def get(self, key: str, default=None):
        v = self._r.get(key, "")
        if v == "" or v is None:
            return default
        try:
            return float(v)
        except ValueError:
            return v


if __name__ == "__main__":
    raise SystemExit(main())
