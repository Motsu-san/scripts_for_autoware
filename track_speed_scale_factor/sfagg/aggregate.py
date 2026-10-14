"""sfagg.aggregate — Stage 2 の中身: P2 (走行採否) と走行代表値 (実装 #6)。

設計: speed_scale_estimator_offline_aggregation.md §「Stage 2 — 集計」

    runs/<run_id>.passes.csv  ──S2──▶  runs/<run_id>.run.json
                                        p2_verdict + x̂_run

ROS 依存は無い (`sfagg.bagio` を import しない)。numpy + PyYAML だけで動く。

## この層の約束

1. **区間集合は固定。** `passes.csv` の区間 id 集合が `sections.yaml` と一致しない
   passes.csv は **読み込みの時点で拒否する**。「取れた区間だけ使う」への退行を
   Stage 2 の入口で止めるのが V7 の run 側の担保。
2. **重みは `sections.yaml` から取る。** passes.csv の `weight` 列は照合にだけ使い、
   食い違えば fatal (別の sections.yaml で作られた passes.csv だという意味)。
3. **`x̂_run` は部分集合から作らない。** 1 区間でも観測量が nan なら `x_hat_run` は
   `None` を返す。P2 のゲート落ちとは別条件 (`full_coverage`) にしてあるので、
   「ゲートは落ちたが 9 区間そろっている走行」の代表値はレポートに出せる。
4. **`--allow-partial` に相当する引数を作らない。** 設計の禁止事項。

## API

```python
from sfagg import aggregate as sfagg2

tbl = sfagg2.load_passes("runs/<id>.passes.csv")      # -> PassTable
tbl.run_id, tbl.ids, tbl["sf_008"], len(tbl)

sfagg2.check_against_sections(tbl, ss)                # 区間集合・重み・長さの照合 (fatal)
p2 = sfagg2.p2_verdict(tbl, params)                   # -> P2Result
rv = sfagg2.run_value(tbl, ss, estimator="arc")       # -> RunValue
sfagg2.assert_full_coverage(rv.sections_used, ss)     # V7 (run 内)
sfagg2.symmetric_difference([rv1.sections_used, ...]) # V7 (走行間。Stage 3 が使う)
```
"""

from __future__ import annotations

import csv
import hashlib
import json
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Mapping, Optional, Sequence

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from sfagg import config as sfcfg  # noqa: E402
from sfagg import observable as sfobs  # noqa: E402
from sfagg import pathqc as sfpq  # noqa: E402
from sfagg import sections as sfsec  # noqa: E402


class AggregateError(RuntimeError):
    """集計を続けても意味が無い構成の食い違い (区間集合・重み・列の欠落)。"""


# ---------------------------------------------------------------------------
# passes.csv の型付け
# ---------------------------------------------------------------------------
# `sf_extract_run.py::_fmt_cell` の逆変換。None / nan は "" で書かれている。
PASSES_BOOL_COLUMNS: tuple[str, ...] = (
    "found", "contiguous", "env_all_zero", "ndt_present")
PASSES_INT_COLUMNS: tuple[str, ...] = (
    "pass_idx", "t_entry_ns", "t_exit_ns", "n_poses", "n_vel_samples",
    "n_imu_samples", "n_ndt_samples", "gap_samples_max", "n_env_samples",
    # Phase A。回帰に実際に入った pose 本数 (`min_poses` を下回ると推定不能)。
    "regress_n_poses")
PASSES_STR_COLUMNS: tuple[str, ...] = ("run_id", "section_id", "reason", "env_hist",
                                        "delta_model_applied")

# passes.csv がこれを 1 つでも欠いていたら P2 は判定できない。
REQUIRED_COLUMNS: tuple[str, ...] = (
    "run_id", "section_id", "length_m", "weight", "found",
    "d_arc_m", "d_chord_m", "d_wheel_m", "x_hat_arc", "x_hat_chord",
    # Phase A の主の観測量。**旧 passes.csv (Phase A 前) はここで弾かれる** —
    # 観測量が違うものを混ぜないための構造的な歯止め。再抽出すること。
    "x_hat_regress_arc",
    "coverage", "contiguous", "env_all_zero", "ndt_present", "v_min",
    "wz_abs_max", "lat_range_m", "lat_off_med_m",
    "pose_gap_max_s", "vel_gap_max_s", "imu_gap_max_s")


def _cell(col: str, raw: str):
    """CSV セル 1 個を型付けする。"""
    if col in PASSES_STR_COLUMNS:
        return raw
    if raw == "":
        return None if col in PASSES_BOOL_COLUMNS or col in PASSES_INT_COLUMNS \
            else float("nan")
    if col in PASSES_BOOL_COLUMNS:
        return raw.strip().lower() in ("true", "1", "yes")
    if col in PASSES_INT_COLUMNS:
        try:
            return int(raw)
        except ValueError:
            return int(float(raw))
    try:
        return float(raw)
    except ValueError:
        return raw


@dataclass(frozen=True)
class PassRow:
    """passes.csv の 1 行。`PassObservable` と同じ読み方 (`.get` / `.found`) をさせる。

    `sfagg.pathqc.path_gates()` はこの duck type を受け取るので、経路ゲートの
    実装が Stage 1 と Stage 2 で 1 本にまとまる (閾値の食い違いが起きない)。
    """

    run_id: str
    section_id: str
    found: bool
    values: dict = field(default_factory=dict)

    def __bool__(self) -> bool:
        return self.found

    def __getitem__(self, key: str):
        return self.values[key]

    def get(self, key: str, default=None):
        v = self.values.get(key, default)
        return default if v is None else v

    @property
    def reason(self) -> str:
        return str(self.values.get("reason") or "")

    @property
    def weight(self) -> float:
        return float(self.values.get("weight", float("nan")))

    @property
    def length_m(self) -> float:
        return float(self.values.get("length_m", float("nan")))


@dataclass(frozen=True)
class PassTable:
    """1 走行分の passes.csv。区間 id で引ける。

    同じ区間に複数パスがある (`--all-passes` の周回走行) 場合は `pass_idx` が
    最小のものを代表にする。**選び方を「観測量が良いほう」にしてはいけない** —
    走行ごとに選択規則が動くと重みが動き、カバレッジバイアスの縮小版が復活する。
    """

    run_id: str
    rows: tuple[PassRow, ...]
    path: Optional[Path] = None
    file_sha256: str = ""
    columns: tuple[str, ...] = ()
    n_rows_raw: int = 0

    def __len__(self) -> int:
        return len(self.rows)

    def __iter__(self):
        return iter(self.rows)

    def __getitem__(self, key) -> PassRow:
        if isinstance(key, int):
            return self.rows[key]
        for r in self.rows:
            if r.section_id == key:
                return r
        raise KeyError(key)

    @property
    def ids(self) -> list[str]:
        return [r.section_id for r in self.rows]

    def get(self, section_id: str) -> Optional[PassRow]:
        for r in self.rows:
            if r.section_id == section_id:
                return r
        return None


def load_passes(path, run_id: str = "") -> PassTable:
    """passes.csv を読む。**ゲートしない。** 型付けと代表パスの選択だけ。"""
    p = Path(path).expanduser()
    raw = p.read_bytes()
    with p.open("r", newline="", encoding="utf-8") as f:
        rd = csv.DictReader(f)
        cols = tuple(rd.fieldnames or ())
        records = list(rd)

    missing = [c for c in REQUIRED_COLUMNS if c not in cols]
    if missing:
        raise AggregateError(
            f"{p}: passes.csv に必須列が無い: {', '.join(missing)}\n"
            "  古い版の sf_extract_run.py で作った可能性がある (再抽出すること)")
    if not records:
        raise AggregateError(f"{p}: passes.csv にデータ行が無い")

    by_id: dict[str, PassRow] = {}
    for rec in records:
        vals = {c: _cell(c, rec.get(c, "") or "") for c in cols}
        row = PassRow(run_id=str(vals.get("run_id") or ""),
                      section_id=str(vals.get("section_id") or ""),
                      found=bool(vals.get("found")), values=vals)
        prev = by_id.get(row.section_id)
        if prev is None or (row.values.get("pass_idx") or 0) < (
                prev.values.get("pass_idx") or 0):
            by_id[row.section_id] = row

    run_ids = {r.run_id for r in by_id.values() if r.run_id}
    if len(run_ids) > 1:
        raise AggregateError(
            f"{p}: 1 つの passes.csv に複数の run_id が混ざっている: "
            f"{sorted(run_ids)}。走行ごとに 1 ファイルにすること")
    rid = run_id or (run_ids.pop() if run_ids else p.name.split(".")[0])

    return PassTable(run_id=rid,
                     rows=tuple(by_id[k] for k in sorted(by_id)),
                     path=p, file_sha256=hashlib.sha256(raw).hexdigest(),
                     columns=cols, n_rows_raw=len(records))


# ---------------------------------------------------------------------------
# 区間集合・重みの照合 (V7 の入口)
# ---------------------------------------------------------------------------
# 重み・長さの照合許容。sections.yaml から決まる決定論的な量なので、
# 丸め (`_fmt_cell` の 12 桁) 以上の差は「別の sections.yaml」を意味する。
WEIGHT_TOLERANCE = 1e-9
LENGTH_TOLERANCE_M = 1e-6


def check_against_sections(tbl: PassTable, ss: sfsec.SectionSet) -> None:
    """passes.csv が `sections.yaml` と同じ区間集合・同じ重みで作られたかを確かめる。

    ここで落とすのは **V7 (カバレッジ由来項が構造的にゼロ) の run 側の担保**。
    「取れた区間だけ入った passes.csv」を黙って集計する経路を作らない。
    """
    want, got = list(ss.ids), tbl.ids
    if set(want) != set(got):
        only_yaml = sorted(set(want) - set(got))
        only_csv = sorted(set(got) - set(want))
        raise AggregateError(
            "passes.csv の区間集合が sections.yaml と一致しない (V7)\n"
            f"  sections.yaml のみ: {only_yaml or '-'}\n"
            f"  passes.csv のみ  : {only_csv or '-'}\n"
            "  同じ sections.yaml で再抽出すること。"
            "部分集合での集計は設計上禁止 (カバレッジバイアスが復活する)")

    w = ss.weights()
    bad_w = [(i, tbl[i].weight, w[i]) for i in want
             if not (abs(tbl[i].weight - w[i]) <= WEIGHT_TOLERANCE)]
    if bad_w:
        raise AggregateError(
            "passes.csv の weight 列が sections.yaml の長さ重みと一致しない\n"
            + "\n".join(f"  {i}: csv {a!r} != yaml {b!r}" for i, a, b in bad_w))
    bad_l = [(i, tbl[i].length_m, ss[i].length_m) for i in want
             if not (abs(tbl[i].length_m - ss[i].length_m) <= LENGTH_TOLERANCE_M)]
    if bad_l:
        raise AggregateError(
            "passes.csv の length_m 列が sections.yaml と一致しない\n"
            + "\n".join(f"  {i}: csv {a!r} != yaml {b!r}" for i, a, b in bad_l))


def weights_sha256(ss: sfsec.SectionSet) -> str:
    """長さ重みの hash。`config_fingerprint` の fatal 材料 (実装 #7)。

    実体は `SectionSet.weights_sha256` に移した (`sfagg.config` も使うので、
    `AggregationParams` と同じ層に置いたほうが依存が素直になる)。名前は
    Stage 2 の呼び出し側と run.json のキーに残っているので別名で維持する。
    """
    return ss.weights_sha256


# ---------------------------------------------------------------------------
# P2 判定 (走行採否)
# ---------------------------------------------------------------------------
# 設計 §「P2 判定」の 7 本 + #6 で足した 4 本。**順序は報告の順序**なので固定する。
#
#   found          通過が切り出せたか (これが無いと以下が全部 nan になる)
#   coverage       coverage >= min_coverage
#   contiguous     ゲートで落ちた pose を跨いだ塊が割れていないか
#   env_all_zero   窓内の environment_id が全部 0 (LL2 判定)
#   ndt_present    initial_to_result_relative_pose が記録されているか (必須トピック)
#   v_min          v_min >= min_speed
#   wz_abs_max     車線変更・回避挙動の検知 (pathqc.path_gates と同一実装)
#   lat_off_med_m  区間中心線からの横オフセット。並行車線を走った走行を落とす (B8b)。
#                  判定は pathqc.path_gates に委ねている (閾値を 1 箇所に置くため)
#   lat_range_m    同上
#   pose_gap_max_s ┐ 時間領域の欠測。`contiguous` では検出できない (実装 #2)。
#   vel_gap_max_s  │ V8① (区間を途中で外れた) / V8② (IMU が欠けた) はここで落ちる
#   imu_gap_max_s  ┘
#   x_hat_finite   観測量が有限か (d_wheel = 0 などの病的な窓)
P2_GATES: tuple[str, ...] = (
    "found", "coverage", "contiguous", "env_all_zero", "ndt_present", "v_min",
    "wz_abs_max", "lat_range_m", "lat_off_med_m",
    "pose_gap_max_s", "vel_gap_max_s", "imu_gap_max_s",
    # 観測量が有限か。**2 つに分けてある** (`section_verdict` の注記)。
    "x_hat_finite", "x_hat_regress_finite",
)

# 数値ゲートの向きと閾値の取り出し方。`(比較, AggregationParams の属性名)`。
_NUMERIC_GATES: dict[str, tuple[str, str]] = {
    "coverage": ("ge", "min_coverage"),
    "v_min": ("ge", "min_speed"),
    "wz_abs_max": ("le", "max_wz"),
    "lat_range_m": ("le", "max_lat_range_m"),
    "pose_gap_max_s": ("le", "max_pose_gap_s"),
    "vel_gap_max_s": ("le", "max_vel_gap_s"),
    "imu_gap_max_s": ("le", "max_imu_gap_s"),
}
_BOOL_GATES: tuple[str, ...] = ("contiguous", "env_all_zero", "ndt_present")


@dataclass(frozen=True)
class SectionVerdict:
    """区間 1 本の P2 判定。"""

    run_id: str
    section_id: str
    passed: bool
    failed: tuple[str, ...] = ()
    reason: str = ""
    values: dict = field(default_factory=dict)
    thresholds: dict = field(default_factory=dict)

    def __bool__(self) -> bool:
        return self.passed

    def as_dict(self) -> dict:
        return {"section_id": self.section_id, "passed": self.passed,
                "failed": list(self.failed), "reason": self.reason,
                "values": {k: _jsonable(v) for k, v in self.values.items()}}


def section_verdict(row: PassRow,
                    params: Optional[sfsec.AggregationParams] = None) -> SectionVerdict:
    """区間 1 本に P2 のゲートを当てる。

    **nan は不合格。** 「測れなかった」を「合格」に丸めると、IMU や NDT を落とした
    bag が黙って採用される (`pathqc.path_gates` と同じ方針)。落ちたゲートは
    閾値超過なら `<name>`、値が無いなら `<name>_missing` として返す。
    """
    params = params or sfsec.AggregationParams()
    thresholds = {name: getattr(params, attr)
                  for name, (_, attr) in _NUMERIC_GATES.items()}
    common = dict(run_id=row.run_id, section_id=row.section_id, reason=row.reason,
                  thresholds=thresholds)

    if not row.found:
        return SectionVerdict(passed=False, failed=("found",),
                              values={"found": False}, **common)

    values: dict = {"found": True}
    failed: list[str] = []

    for name in _BOOL_GATES:
        v = row.values.get(name)
        values[name] = v
        if v is None:
            failed.append(f"{name}_missing")
        elif not v:
            failed.append(name)

    for name, (op, attr) in _NUMERIC_GATES.items():
        # 経路の 2 本は pathqc に判定させる (閾値と根拠を 1 箇所に置くため)。
        if name in ("wz_abs_max", "lat_range_m"):
            continue
        v = float(row.get(name, float("nan")))
        values[name] = v
        thr = getattr(params, attr)
        if not np.isfinite(v):
            failed.append(f"{name}_missing")
        elif (v < thr) if op == "ge" else (v > thr):
            failed.append(name)

    gate = sfpq.path_gates(row, params)
    values["wz_abs_max"] = gate.wz_abs_max
    values["lat_range_m"] = gate.lat_range_m
    failed.extend(f for f in gate.failed if f != "no_pass")

    x_arc = float(row.get("x_hat_arc", float("nan")))
    x_chord = float(row.get("x_hat_chord", float("nan")))
    x_reg = float(row.get("x_hat_regress_arc", float("nan")))
    values["x_hat_arc"] = x_arc
    values["x_hat_chord"] = x_chord
    values["x_hat_regress_arc"] = x_reg
    # **端点と回帰の両方を求める。理由は推定量の選択と独立に V7 を守るため。**
    # P2 は `estimator` を知らない (知ると採否が推定量依存になり、「P2 は推定量に
    # 依らない」という不変条件が壊れる)。一方 `run_value` は選んだ推定量が nan の区間を
    # `sections_used` から外すので、P2 が通ったのに区間が欠ける状態は
    # `assert_full_coverage` が V7 違反として例外にする。**どちらの推定量を選んでも
    # そこに落ちないためには、P2 の側で全部の観測量が有限であることを求めるしかない。**
    #
    # ゲート名は 2 つに分けてある。落ちたときに「回帰だけが取れなかった」
    # (窓内 pose が `DEFAULT_MIN_REGRESS_POSES` 未満) のか「端点も取れなかった」
    # (車輪積分が壊れている) のかが、ヒストグラムだけで分かるようにするため。
    # 実データでの余裕は 7 倍以上 (最小 73 pose / 閾値 10) なので、
    # **これが出たら区間設計か pose レートのほうを疑う。**
    if not np.isfinite(x_arc):
        failed.append("x_hat_finite")
    if not np.isfinite(x_reg):
        failed.append("x_hat_regress_finite")

    # 判定には使わないが、落ちた理由を読むときに要る値。
    for k in ("d_arc_m", "d_chord_m", "d_wheel_m", "arc_chord_pct", "weight",
              "length_m", "wz_abs_p99", "duration_s", "n_poses", "n_imu_samples",
              "ndt_long_absmax", "ndt_step_resid_std_mm"):
        values.setdefault(k, row.values.get(k))

    # `failed` は P2_GATES の順に並べる (報告の順序を固定する)。
    order = {g: i for i, g in enumerate(P2_GATES)}
    failed.sort(key=lambda f: order.get(f.removesuffix("_missing"), len(order)))
    return SectionVerdict(passed=not failed, failed=tuple(failed), values=values,
                          **common)


@dataclass(frozen=True)
class P2Result:
    """1 走行の P2 判定。"""

    run_id: str
    verdict: bool
    sections: tuple[SectionVerdict, ...]
    params: sfsec.AggregationParams = field(
        default_factory=sfsec.AggregationParams)

    def __bool__(self) -> bool:
        return self.verdict

    @property
    def failed_sections(self) -> list[str]:
        return [v.section_id for v in self.sections if not v.passed]

    @property
    def n_passes(self) -> int:
        """観測量が取れた区間の本数 (`found=True`)。P2 の合否とは別。"""
        return sum(1 for v in self.sections if v.values.get("found"))

    def gate_histogram(self) -> dict:
        """落ちたゲート別の区間数。`P2_GATES` の順 (0 件は出さない)。"""
        hist: dict[str, int] = {}
        for v in self.sections:
            for f in v.failed:
                hist[f] = hist.get(f, 0) + 1
        order = {g: i for i, g in enumerate(P2_GATES)}
        return dict(sorted(hist.items(),
                           key=lambda kv: (order.get(kv[0].removesuffix("_missing"),
                                                     len(order)), kv[0])))

    def extreme(self, key: str, mode: str = "max") -> float:
        """全区間にわたる最大 / 最小。run.json の `*_over_sections`。"""
        vals = [float(v.values.get(key, float("nan"))) for v in self.sections]
        vals = [v for v in vals if np.isfinite(v)]
        if not vals:
            return float("nan")
        return float(max(vals) if mode == "max" else min(vals))


def p2_verdict(tbl: PassTable,
               params: Optional[sfsec.AggregationParams] = None) -> P2Result:
    """走行採否。**1 区間でも落ちたら走行を丸ごと捨てる。**

    設計: 「`--allow-partial` のようなフラグは作らない (作れば必ず使われ、
    カバレッジバイアスが復活する)」。したがってこの関数に部分採用の引数は無い。
    """
    params = params or sfsec.AggregationParams()
    verdicts = tuple(section_verdict(r, params) for r in tbl)
    return P2Result(run_id=tbl.run_id, verdict=all(v.passed for v in verdicts),
                    sections=verdicts, params=params)


# ---------------------------------------------------------------------------
# δ の突き合わせ (Phase A)
# ---------------------------------------------------------------------------
def delta_ms_in_passes(tbl: PassTable) -> Optional[float]:
    """Stage 1 が実際に当てた δ [ms]。当てていなければ `None`。

    **推測しない。** `passes.csv` の `delta_ms_applied` 列 —— Stage 1 が「自分が何を
    当てたか」を書いた記録 —— だけを見る。構成 (`sections.yaml` の `delta_ms`) から
    推測すると、**構成に δ を足したが再抽出していない `passes.csv`** を当たっている
    ものとして扱ってしまう。

    `found=False` の行は全列が nan なので除く。1 走行の中で値が混在していたら
    例外にする (Stage 1 は 1 走行を 1 つの構成で処理するので、混在は壊れ方である)。
    """
    vals = set()
    for sid in tbl.ids:
        v = tbl[sid].get("delta_ms_applied", float("nan"))
        if v is not None and np.isfinite(float(v)):
            vals.add(round(float(v), 9))
    if not vals:
        return None
    if len(vals) > 1:
        raise AggregateError(
            "passes.csv の中で δ が揃っていない: "
            f"{sorted(vals)} ms\n"
            "  1 走行は 1 つの構成で抽出されるはずなので、これは Stage 1 の壊れ方。"
            "再抽出すること")
    return vals.pop()


def delta_model_in_passes(tbl: PassTable) -> str:
    """Stage 1 が δ をどの式で当てたか (`delta_model_applied` 列)。

    列が無い / 空 (Phase C-ex より前の `sf_extract_run.py`) は **`endpoint`** として扱う。
    当時はそれしか無かったので、これは推測ではなく事実の復元。1 走行の中で混在していたら
    例外 (`delta_ms_in_passes` と同じ理由)。
    """
    vals = set()
    for sid in tbl.ids:
        v = tbl[sid].get("delta_model_applied")
        if isinstance(v, str) and v.strip():
            vals.add(v.strip())
    if not vals:
        return "endpoint"
    if len(vals) > 1:
        raise AggregateError(
            f"passes.csv の中で delta_model が揃っていない: {sorted(vals)}。再抽出すること")
    return vals.pop()


def check_delta_against_config(tbl: PassTable,
                               params: sfsec.AggregationParams) -> None:
    """`passes.csv` に当たっている δ と、構成の `delta_ms` が一致することを確かめる。

    **`config_fingerprint` は「構成が何を指示したか」しか見ていない。** 観測量に実際に
    何が当たったかは `passes.csv` にしか書いていないので、ここで突き合わせないと

      * δ 補正済みの `passes.csv` を δ 無しの構成で集計 -> 補正後の x̂_run が
        「δ 無し」の digest で記録され、**未補正の走行と同じ母集団として平均される**
      * 構成に δ を足したが再抽出していない -> 未補正の x̂_run が「δ あり」の digest で記録される

    がどちらも静かに通る。`meta.json` があれば `stage1_consistency` が窓の食い違いとして
    拾うが、**`--no-meta` や meta.json を伴わずに `passes.csv` を運んだ場合は warn に
    落ちる**ので、データ自身を正とするこの検査が要る。
    """
    # **1 区間も通っていない走行には、確かめる材料が無い。**
    # `delta_ms_applied` は `found=True` の行にしか入らないので、通過ゼロの走行は
    # 「δ 無し」と読まれ、δ を設定した構成と必ず食い違う。そういう走行は x̂ に
    # 1 g も寄与しない (Stage 2 が P2 で落とす) ので、ここで止める理由が無い。
    # 双方向のルートでは逆方向の走行が必ずこれに当たるため、止めると
    # **群ごとの集計そのものが動かなくなる** (2026-10-08 の実走で踏んだ)。
    # 「構成に δ を足したが再抽出していない」走行は通過を持つので、従来どおり捕まる。
    if not any(r.found for r in tbl):
        return

    applied = delta_ms_in_passes(tbl)
    want = None if params.delta_ms is None else float(params.delta_ms)
    if applied is None and want is None:
        return
    if applied is not None and want is not None and abs(applied - want) <= 1e-9:
        # δ の値が揃っていても **当て方** が違えば別の観測量 (Phase C-ex)。
        model = delta_model_in_passes(tbl)
        if model != params.delta_model:
            raise AggregateError(
                "δ の当て方の食い違い: passes.csv と構成 "
                "(sections.yaml の meta.aggregation.delta_model) が違う\n"
                f"  passes.csv (delta_model_applied): {model}\n"
                f"  構成 (meta.aggregation.delta_model): {params.delta_model}\n"
                "  当て方は観測量の一部 (config_fingerprint の材料) なので、"
                "**同じ sections.yaml で再抽出すること**")
        return
    fmt = lambda v: "無し" if v is None else f"{v:g} ms"  # noqa: E731
    raise AggregateError(
        "δ の食い違い: passes.csv に当たっている δ と構成 "
        "(sections.yaml の meta.aggregation.delta_ms) が違う\n"
        f"  passes.csv (delta_ms_applied): {fmt(applied)}\n"
        f"  構成 (meta.aggregation.delta_ms): {fmt(want)}\n"
        "  δ は観測量の一部なので、この 2 つが違う passes.csv は"
        "その構成の母集団に入れられない。**同じ sections.yaml で再抽出すること**")


# ---------------------------------------------------------------------------
# 走行代表値
# ---------------------------------------------------------------------------
# Phase A で `regress_arc` を既定にした (doc §18.5 (1))。3 群 × 2 指標 (σ_run 中央値・
# 窓くじ) のすべてで端点より良いので、ルートごとに切り替えず一律で使う。
# `arc` (端点) と `regress` (投影分子) は **QC 併記用に残す** — 前者は旧観測量との対比、
# 後者は `regress_gap` (構成ドリフトの検出器) の材料。
#
# **`estimator` は `config_fingerprint` に入れない。** Stage 1 が 4 列すべてを計算する
# ので、入れると Stage 1 と Stage 2 の digest が原理的に一致しなくなる (`sfagg.config`
# の「fatal に入れなかったもの」)。Stage 3 は `(config_fingerprint, estimator)` の組で
# グループ分けすること。**観測量の定義変更で fingerprint を割る役は `delta_ms` が担う。**
ESTIMATORS: tuple[str, ...] = ("regress_arc", "arc", "chord", "regress")
_ESTIMATOR_COLUMN = {"regress_arc": "x_hat_regress_arc", "arc": "x_hat_arc",
                     "chord": "x_hat_chord", "regress": "x_hat_regress"}
DEFAULT_ESTIMATOR: str = "regress_arc"


@dataclass(frozen=True)
class RunValue:
    """走行代表値 x̂_run と、その場で出せる診断量。

    `x_hat_run` が `None` なのは「9 区間そろっていない」を意味する。
    **部分集合の平均を返さない** — それが V7 の run 側の中身。
    """

    run_id: str
    estimator: str
    full_coverage: bool
    x_hat_run: Optional[float]
    x_hat_run_arc: Optional[float]
    x_hat_run_chord: Optional[float]
    # Phase A の併記 (どれを選んでも 4 つとも出す)
    x_hat_run_regress_arc: Optional[float] = None
    x_hat_run_regress: Optional[float] = None
    # δ 未補正の回帰 (`*_raw` 列の加重平均)。δ の検算と、端点との同条件比較に使う。
    x_hat_run_regress_arc_raw: Optional[float] = None
    x_hat_run_regress_raw: Optional[float] = None
    arc_chord_gap: Optional[float] = None    # [%] (x̂_arc − x̂_chord)/x̂_chord
    regress_gap: Optional[float] = None      # [%] (x̂_regress − x̂_regress_arc)/x̂_regress_arc
    endpoint_gap: Optional[float] = None     # [%] (x̂_regress_arc − x̂_arc)/x̂_arc
    # 区間間ばらつきから作った加重SE [-]。**x̂_run の精度ではない** — 区間固有の
    # 場所効果 b_s (ε_map・弧長ノイズ上振れ) を含むので過大で、その b_s は
    # 走行差では消える (§4.1 補足④)。σ_run の一次推定は Stage 3 の走行間 std。
    # ここに置く理由は設計 §σ_run の「(a) N が小さく σ_run が推定できないときの
    # 代用 SE」と「(b) 診断用」の材料。
    x_hat_run_se_sections: Optional[float] = None
    n_eff_sections: float = float("nan")
    sections_used: tuple[str, ...] = ()
    sections_missing: tuple[str, ...] = ()
    weights: dict = field(default_factory=dict)
    x_hat_by_section: dict = field(default_factory=dict)
    # Phase C-ex §9-2: 横位置補正つきの併記列。`x_hat_run` は動かさない。
    # 補正のある区間が 1 つも無ければ `x_hat_run_latcorr == x_hat_run` で applied=False。
    x_hat_run_latcorr: Optional[float] = None
    x_hat_by_section_latcorr: dict = field(default_factory=dict)
    lateral_correction: dict = field(default_factory=dict)

    def as_dict(self) -> dict:
        return {
            "estimator": self.estimator,
            "full_coverage": self.full_coverage,
            "x_hat_run": _jsonable(self.x_hat_run),
            "x_hat_run_arc": _jsonable(self.x_hat_run_arc),
            "x_hat_run_chord": _jsonable(self.x_hat_run_chord),
            "x_hat_run_regress_arc": _jsonable(self.x_hat_run_regress_arc),
            "x_hat_run_regress": _jsonable(self.x_hat_run_regress),
            "x_hat_run_regress_arc_raw": _jsonable(self.x_hat_run_regress_arc_raw),
            "x_hat_run_regress_raw": _jsonable(self.x_hat_run_regress_raw),
            "arc_chord_gap": _jsonable(self.arc_chord_gap),
            "regress_gap": _jsonable(self.regress_gap),
            "endpoint_gap": _jsonable(self.endpoint_gap),
            "x_hat_run_se_sections": _jsonable(self.x_hat_run_se_sections),
            "n_eff_sections": _jsonable(self.n_eff_sections),
            "sections_used": list(self.sections_used),
            "sections_missing": list(self.sections_missing),
            "x_hat_run_latcorr": _jsonable(self.x_hat_run_latcorr),
        }


def run_value(tbl: PassTable, ss: sfsec.SectionSet,
              estimator: str = DEFAULT_ESTIMATOR) -> RunValue:
    """`x̂_run = Σ w_s x̂_s`。重みは **sections.yaml の長さ重み** (走行に依らない)。

    設計: 「重みを走行ごとのサンプル数にしてはいけない」。`w_s` は `ss.weights()`
    そのままで、passes.csv の値は `check_against_sections()` で照合済み。
    """
    if estimator not in ESTIMATORS:
        raise AggregateError(f"未知の estimator: {estimator!r} "
                             f"(使えるのは {'/'.join(ESTIMATORS)})")
    w = ss.weights()
    ids = list(ss.ids)

    def col(name: str) -> dict:
        return {i: float(tbl[i].get(name, float("nan"))) for i in ids}

    cols = {name: col(c) for name, c in _ESTIMATOR_COLUMN.items()}
    # δ 未補正の回帰。**端点との対比を同条件にする**ためだけに要る (下の endpoint_gap)。
    cols_raw = {name: col(c) for name, c in _ESTIMATOR_RAW_COLUMN.items()}
    arc, chord, sel = cols["arc"], cols["chord"], cols[estimator]
    # 採用条件に「選んだ推定量が有限であること」を足す。arc / chord を選んだときは
    # 従来どおり (no-op)。`regress_arc` が nan になるのは窓内 pose が 10 本未満のとき。
    used = tuple(i for i in ids if np.isfinite(arc[i]) and np.isfinite(chord[i])
                 and np.isfinite(sel[i]))
    missing = tuple(i for i in ids if i not in used)
    full = len(used) == len(ids)

    def agg(vals: dict) -> Optional[float]:
        """9 区間そろっていて、かつ全て有限なときだけ返す。

        併記用の列 (選んでいない推定量) は欠けうる — 旧 passes.csv には
        `x_hat_regress_*` が無い — ので、そこで nan を撒かないための有限判定。
        """
        if not full:
            return None
        v = [vals[i] for i in ids]
        if not all(np.isfinite(x) for x in v):
            return None
        return sfobs.weighted_mean(v, [w[i] for i in ids])

    x = {name: agg(vals) for name, vals in cols.items()}
    x_raw = {name: agg(vals) for name, vals in cols_raw.items()}
    prim = x[estimator]
    x_arc, x_chord = x["arc"], x["chord"]

    def _gap(a: Optional[float], b: Optional[float]) -> Optional[float]:
        """(a − b)/b [%]。どちらか欠けていれば None。"""
        return 100.0 * (a - b) / b if a is not None and b not in (None, 0.0) else None

    se = (sfobs.weighted_se([sel[i] for i in ids], [w[i] for i in ids])
          if full else None)

    # 横位置補正 (Phase C-ex §9-2)。区間エントリの `lateral_correction` がある区間だけ
    # x̂_s − b_s·(lat_s − ref_s) に置き換え、同じ長さ重みで足す。**x_hat_run は動かさない。**
    # 補正のある区間の lat_off_med_m が欠けていれば latcorr 列は None (部分集合を作らない)。
    lc = ss.lateral_corrections()
    lat = col("lat_off_med_m")
    sel_lc, by_lc = {}, {}
    for i in ids:
        c = lc.get(i)
        if c is None:
            sel_lc[i] = sel[i]
            by_lc[i] = {"slope_per_m": None, "lat_ref_m": None,
                        "lat_off_med_m": _jsonable(lat[i]), "shift": 0.0}
            continue
        v = c.apply(sel[i], lat[i]) if np.isfinite(lat[i]) and np.isfinite(sel[i]) else float("nan")
        sel_lc[i] = v
        by_lc[i] = {"slope_per_m": c.slope_per_m, "lat_ref_m": c.lat_ref_m,
                    "lat_off_med_m": _jsonable(lat[i]),
                    "shift": _jsonable(v - sel[i]) if np.isfinite(v) else None}
    x_lc = agg(sel_lc)
    lat_block = {
        "applied": any(lc.get(i) is not None for i in ids),
        "spec": ss.lateral_correction_spec(),
        "by_section": by_lc,
        "shift_pct": (_jsonable(100.0 * (x_lc - prim) / prim)
                      if x_lc is not None and prim not in (None, 0.0) else None),
        "note": ("x̂_latcorr = x̂ − slope·(lat_off_med_m − lat_ref_m)。併記列で x_hat_run は動かさない。"
                 "Stage 3 で使うときは spec の一致を走行間・ベースラインで要求する "
                 "(sf_sigma_run.py --lat-corrected)"),
    }

    return RunValue(
        run_id=tbl.run_id, estimator=estimator, full_coverage=full,
        x_hat_run=prim, x_hat_run_arc=x_arc, x_hat_run_chord=x_chord,
        x_hat_run_regress_arc=x["regress_arc"], x_hat_run_regress=x["regress"],
        x_hat_run_regress_arc_raw=x_raw["regress_arc"],
        x_hat_run_regress_raw=x_raw["regress"],
        arc_chord_gap=_gap(x_arc, x_chord),
        # 分子の流儀の差 (構成ドリフトの検出器)。ルート固有の値になるので、
        # **ベースラインで記録しておけば構成変化の検出に使える** (doc §18.2)。
        regress_gap=_gap(x["regress"], x["regress_arc"]),
        # 端点からの動き = **推定量を替えたことによる動き**。Phase A の想定は
        # SW +0.012% / NE −0.007% (doc §18.2)。
        # **δ 未補正どうしで比べる。** 端点列には δ が当たっていないので、補正後の
        # 回帰と突き合わせると δ のぶん (SW で +0.018%) が混ざり、推定量の効果を
        # 測れなくなる。δ 自体の動きは `delta_qc.x_hat_run_shift_pct` が持っている。
        endpoint_gap=_gap(x_raw["regress_arc"], x_arc),
        x_hat_run_se_sections=se,
        n_eff_sections=sfobs.n_eff_weights([w[i] for i in ids]),
        sections_used=used, sections_missing=missing,
        weights={i: w[i] for i in ids},
        x_hat_by_section={i: sel[i] for i in ids},
        x_hat_run_latcorr=x_lc,
        x_hat_by_section_latcorr={i: sel_lc[i] for i in ids},
        lateral_correction=lat_block)


# ---------------------------------------------------------------------------
# δ 補正の QC (実装 #4 -> Phase A で役が変わった)
# ---------------------------------------------------------------------------
# **Phase A より前**: δ は QC でしかなく、この関数は「δ を入れたらどれだけ動くか」を
# 併記するだけだった (`x_hat_run` も採否も fingerprint も動かさない)。
#
# **Phase A 以降**: δ は Stage 1 で観測量そのものに当たっている
# (`x_hat_regress_arc` / `x_hat_regress`。`sfagg.observable` の「δ 補正」節)。
# したがってこの QC の役は 2 つに変わった:
#
#   1. **検算** — 未補正の `*_raw` 列に δ を当て直し、Stage 1 が書いた補正後の値を
#      再現できることを確かめる (`reproduces_x_hat_run`)。δ の値と適用順序
#      (区間ごとに当ててから長さ加重平均) を後から機械的に確認できる
#   2. **感度** — δ 1 ms あたり x̂ が何 % 動くか。δ の相対確度がそのまま採用区間数に
#      効く (§12.4: ±10% で実効長 135 -> 250 m、±40% で SW 全滅) ので、
#      「この走行はどれだけ δ に敏感か」は引き続き読めたほうがよい
#
# **`x_hat_run` を上書きしない / P2 のゲートに `dv_over_D` を足さない**のは変わらない。
# 観測量への適用は Stage 1 の仕事で、Stage 2 のこの関数は読むだけ。一方
# **`config_fingerprint` は動く** — δ は `AggregationParams.delta_ms` になったので
# fatal 材料に入った。δ が違う走行は自動的に別グループになる (それが正しい挙動)。
#
# 端点推定量 (`arc` / `chord`) を選んだときは δ が当たっていないので、従来どおり
# 「当てたらどうなるか」の what-if になる (`delta_applied_in_observable: false`)。
DELTA_QC_NOTE = ("Stage 2 は読むだけ。δ の観測量への適用は Stage 1 "
                 "(`x_hat_regress_*`)。ここは検算 (`reproduces_x_hat_run`) と "
                 "感度の併記で、x_hat_run も P2 の採否も動かさない。"
                 "ただし δ は config_fingerprint の fatal 材料に入る")

# 推定量ごとの「δ 未補正」列。端点 (`arc` / `chord`) には δ を当てていないので、
# 補正前 = その列自身。回帰は Stage 1 で補正済みなので `*_raw` を見る。
_ESTIMATOR_RAW_COLUMN = {"regress_arc": "x_hat_regress_arc_raw", "arc": "x_hat_arc",
                         "chord": "x_hat_chord", "regress": "x_hat_regress_raw"}
_DELTA_APPLIED_ESTIMATORS = ("regress_arc", "regress")


def delta_qc(tbl: PassTable, ss: sfsec.SectionSet, rv: RunValue,
             delta_s: Optional[float] = None) -> dict:
    """走行の δ バイアス QC。`delta_s` [s] が None なら感度だけ出す。

    Δv/D は `sfagg.observable` が passes.csv に書く列 (実装 #2 の Stage B 側にしか
    無かったものを #4 の前提として通した)。**古い passes.csv には列が無い** ので、
    その場合は `available: false` を返して静かに何もしない (`REQUIRED_COLUMNS` には
    足さない — 足すと旧ファイルが読めなくなる)。
    """
    w = ss.weights()
    ids = list(ss.ids)
    dvd_end = {i: float(tbl[i].get("dv_over_D", float("nan"))) if tbl.get(i) else float("nan")
               for i in ids}
    dvd_reg = {i: float(tbl[i].get("dv_over_D_reg", float("nan"))) if tbl.get(i) else float("nan")
               for i in ids}
    # Phase C-ex: 回帰推定量に当たっている Δv/D は passes.csv の記録 (`delta_model_applied`)
    # に従って選ぶ。端点推定量の what-if は端点式のまま。
    model = delta_model_in_passes(tbl)
    use_reg = rv.estimator in _DELTA_APPLIED_ESTIMATORS and model == "regress_slope"
    dvd = dvd_reg if use_reg else dvd_end
    dvd_column = "dv_over_D_reg" if use_reg else "dv_over_D"
    have = [i for i in ids if np.isfinite(dvd[i])]
    if not have:
        return {"note": DELTA_QC_NOTE, "available": False,
                "reason": (f"passes.csv に {dvd_column} 列が無い (古い "
                           "sf_extract_run.py で作られた)。再抽出すれば出る")}

    # **補正前の列**から出発する (Phase A)。回帰推定量は Stage 1 で既に δ が
    # 当たっているので、補正後の列を使うと δ が二重に乗る。
    raw_col = _ESTIMATOR_RAW_COLUMN[rv.estimator]
    x = {i: float(tbl[i].get(raw_col, float("nan"))) for i in ids}
    # Stage 1 が実際に δ を当てたかは **passes.csv 自身に書いてある** (`delta_ms_applied`)。
    # 構成 (`delta_ms`) から推測しない —— 推測すると「構成に δ を足したが再抽出して
    # いない passes.csv」を当たっているものとして扱ってしまい、検算が素通りする。
    applied_ms = [float(tbl[i].get("delta_ms_applied", float("nan"))) for i in ids]
    applied = (rv.estimator in _DELTA_APPLIED_ESTIMATORS
               and all(np.isfinite(x[i]) for i in ids)
               and all(np.isfinite(m) for m in applied_ms))
    dvd_w = sfobs.weighted_mean([dvd[i] for i in have], [w[i] for i in have])
    out = {
        "note": DELTA_QC_NOTE,
        "available": True,
        "estimator": rv.estimator,
        # Stage 1 で観測量に δ が当たっているか。True なら以下は **検算**、
        # False なら「当てたらどうなるか」の what-if。
        "delta_applied_in_observable": applied,
        "raw_column": raw_col,
        # passes.csv に記録された δ [ms]。構成の delta_ms と食い違っていたら
        # 「再抽出していない passes.csv」なので、検算は失敗する側に倒れる。
        "delta_ms_in_passes": _jsonable(applied_ms[0] if applied else None),
        # Phase C-ex: どの式で当てたか / 検算に使った列。`dv_over_D_*` は使った列の値。
        # 端点式の値は `dv_over_D_endpoint_by_section` に併記する (両流儀の差を後から読める)。
        "delta_model": model,
        "dv_over_D_column": dvd_column,
        "dv_over_D_endpoint_by_section": _jsonable({i: dvd_end[i] for i in ids}),
        "dv_over_D_reg_by_section": _jsonable({i: dvd_reg[i] for i in ids}),
        "n_sections_with_dv": len(have),
        "dv_over_D_by_section": _jsonable({i: dvd[i] for i in ids}),
        "dv_over_D_weighted_mean": _jsonable(dvd_w),
        "dv_over_D_absmax": _jsonable(max(abs(dvd[i]) for i in have)),
        # δ を決めていなくても読める量。x̂ [%] / δ [ms]。
        "sensitivity_pct_per_ms": _jsonable(sfobs.delta_sensitivity_pct_per_ms(dvd_w)),
        "sensitivity_pct_per_ms_by_section": _jsonable(
            {i: sfobs.delta_sensitivity_pct_per_ms(dvd[i]) for i in have}),
        "delta_s": None,
        "delta_note": sfobs.DELTA_UNKNOWN_NOTE,
    }
    if delta_s is None:
        return out

    # **区間ごとに当ててから長さ加重平均**する (逆順だと区間ごとの Δv/D の違いが
    # 潰れる)。Stage 1 の `compute_pass` と同じ順序なので、`applied` のときは
    # `x_hat_run_corrected` が `x_hat_run` を再現する。
    corr = {i: sfobs.delta_correct(x[i], dvd[i], delta_s) for i in have}
    full = all(np.isfinite(corr.get(i, float("nan"))) for i in ids)
    x_raw = (sfobs.weighted_mean([x[i] for i in ids], [w[i] for i in ids])
             if all(np.isfinite(x[i]) for i in ids) else None)
    x_corr = (sfobs.weighted_mean([corr[i] for i in ids], [w[i] for i in ids])
              if full else None)
    # 検算の許容差。passes.csv は 12 桁丸めで書かれるので、そこから読み戻した値で
    # 組み立て直した平均は Stage 1 の値と厳密一致しない。x̂ ~ 1 なので 1e-11 で足りる。
    repro = (x_corr is not None and rv.x_hat_run is not None
             and abs(x_corr - rv.x_hat_run) < 1e-11) if applied else None
    out.update({
        "delta_s": float(delta_s),
        "delta_note": sfobs.DELTA_UNKNOWN_NOTE,
        "bias_pct_by_section": _jsonable(
            {i: 100.0 * sfobs.delta_bias_frac(dvd[i], delta_s) for i in have}),
        "x_hat_corrected_by_section": _jsonable(corr),
        "x_hat_run_raw": _jsonable(x_raw),
        "x_hat_run_corrected": _jsonable(x_corr),
        # **検算**: Stage 1 が書いた x_hat_run を `*_raw` + δ から再現できるか。
        # `delta_applied_in_observable` が False のときは None (再現する相手が無い)。
        "reproduces_x_hat_run": repro,
        # 補正で x̂_run がどちらへどれだけ動くか [%]。デッドバンド (0.02%) と比べる量。
        # **補正前からの動き**なので、`applied` でもゼロにならない。
        "x_hat_run_shift_pct": _jsonable(
            100.0 * (x_corr - x_raw) / x_raw
            if x_corr is not None and x_raw else None),
    })
    return out


# ---------------------------------------------------------------------------
# V7 — カバレッジ由来項が構造的にゼロ
# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
# `regress_gap` の帯 (Phase B §2.6)。構成ドリフトの検出器 —— **warn であって fatal ではない**
# ---------------------------------------------------------------------------
# `regress_gap` = (x̂_regress − x̂_regress_arc)/x̂_regress_arc [%]。分子の流儀の差
# (投影 s_along − 弧長 Σ‖Δp‖) で、**ルート固有の定数**。弧長膨張バイアス σ_perp²/(2d) は
# localization 構成 (NDT ノイズ・pose レート) が変われば動き、差分判定で相殺しないので、
# ベースライン取得時の帯からの逸脱が「構成が動いた」唯一の印になる (ロードマップ §7-1)。
#
# 帯は sections.yaml の `meta.qc.regress_gap_band` に置く。**`meta.qc` は fingerprint の
# 材料に入れない**: fatal に入れると帯を引き直すたびに fingerprint が割れてベースラインが
# 使えなくなる。帯自体は 07-23 の 7 走行の観測範囲で切ってあり、日をまたぐと正常でも
# 少し広がりうるので、外れたら「足す前に原因を見る」止まり (ハードゲートにしない)。
def regress_gap_band(ss: sfsec.SectionSet) -> Optional[dict]:
    """`meta.qc.regress_gap_band` を `{lo_pct, hi_pct, baseline_pct?, source?}` で返す。無ければ None。"""
    qc = ss.meta.get("qc") or {}
    band = qc.get("regress_gap_band") if isinstance(qc, dict) else None
    if not isinstance(band, dict):
        return None
    try:
        lo, hi = float(band["lo_pct"]), float(band["hi_pct"])
    except (KeyError, TypeError, ValueError) as e:
        raise AggregateError(
            f"sections.yaml の meta.qc.regress_gap_band に lo_pct / hi_pct が無い: {band!r}") from e
    if not (math.isfinite(lo) and math.isfinite(hi)) or lo > hi:
        raise AggregateError(f"meta.qc.regress_gap_band の帯が不正: lo_pct={lo} hi_pct={hi}")
    out = {"lo_pct": lo, "hi_pct": hi}
    if band.get("baseline_pct") is not None:
        out["baseline_pct"] = float(band["baseline_pct"])
    if band.get("source") is not None:
        out["source"] = str(band["source"])
    return out


def check_regress_gap_band(rv: RunValue, ss: sfsec.SectionSet
                           ) -> tuple[Optional[str], Optional[dict]]:
    """走行の `regress_gap` が帯の内側か。`(警告文 or None, run.json に残す記録 or None)`。"""
    band = regress_gap_band(ss)
    if band is None:
        return None, None
    g = rv.regress_gap
    rec = dict(band)
    rec["value_pct"] = _jsonable(g)
    if g is None or not math.isfinite(g):
        rec["inside"] = None
        return None, rec
    inside = band["lo_pct"] <= g <= band["hi_pct"]
    rec["inside"] = bool(inside)
    if inside:
        return None, rec
    return (f"regress_gap {g:+.4f}% がベースラインの帯 "
            f"[{band['lo_pct']:+.4f}, {band['hi_pct']:+.4f}]% の外。"
            "構成ドリフト (NDT ノイズ / pose レート / 走り方) の疑い。"
            "判定群に足す前に原因を見ること (Phase B §2.6)"), rec


def assert_full_coverage(sections_used: Sequence[str], ss: sfsec.SectionSet) -> None:
    """採用する走行は必ず全区間を使っていることのアサート (V7 の run 内)。

    P2 が all-or-nothing なので、通常ここは通る。**通らなくなったときが退行**
    (どこかに部分採用の経路が入った) なので、例外にして気づけるようにしている。
    """
    diff = set(sections_used) ^ set(ss.ids)
    if diff:
        raise AggregateError(
            "V7 違反: P2 合格の走行が全区間を使っていない\n"
            f"  対称差: {sorted(diff)}\n"
            "  「取れた区間だけ使う」経路が入っている (カバレッジバイアスが復活する)")


def symmetric_difference(section_sets: Iterable[Sequence[str]]) -> list[str]:
    """走行間の使用区間集合の対称差 (V7。Stage 3 が毎回これを空だとアサートする)。

    空でなければ「走行ごとに違う区間集合で平均している」という意味で、
    それは差分集計の前提 (固定区間) が壊れている状態。
    """
    sets = [set(s) for s in section_sets]
    if not sets:
        return []
    union, inter = set().union(*sets), set(sets[0]).intersection(*sets)
    return sorted(union - inter)


# ---------------------------------------------------------------------------
# run.json
# ---------------------------------------------------------------------------
SCHEMA_VERSION = 1

# `meta.aggregation` のうち **Stage 1 が窓を切るのに使った** キー。
# ここが meta.json と sections.yaml で食い違っていたら、passes.csv の観測量は
# sections.yaml の凍結条件で作られていない (= 他の走行と混ぜられない)。
# 実体は `sfagg.sections` に移した (実装 #7 の `sfagg.config` も同じ分割を使う)。
WINDOW_KEYS: tuple[str, ...] = sfsec.WINDOW_KEYS
GATE_KEYS: tuple[str, ...] = sfsec.GATE_KEYS


def _jsonable(v):
    if v is None:
        return None
    if isinstance(v, (bool, str, int)):
        return v
    if isinstance(v, float):
        return None if math.isnan(v) or math.isinf(v) else v
    if isinstance(v, (np.bool_,)):
        return bool(v)
    if isinstance(v, np.integer):
        return int(v)
    if isinstance(v, np.floating):
        return _jsonable(float(v))
    if isinstance(v, Mapping):
        return {str(k): _jsonable(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_jsonable(x) for x in v]
    return str(v)


def load_meta(path) -> Optional[dict]:
    """Stage 1 の `<run_id>.meta.json`。無ければ `None` (集計は続く)。"""
    p = Path(path).expanduser()
    if not p.exists():
        return None
    return json.loads(p.read_text(encoding="utf-8"))


def stage1_consistency(tbl: PassTable, ss: sfsec.SectionSet,
                       params: sfsec.AggregationParams,
                       meta: Optional[dict]) -> tuple[list[str], dict]:
    """Stage 1 の meta.json と、いま使っている構成の突合。

    戻り値は `(警告文のリスト, run.json に残す差分の記録)`。**ここでは落とさない。**

    fatal / warn の区分は実装 #7 で `sfagg.config.verify_stage_consistency()` に
    入った (区間定義・地図・env 定義・窓の定義の食い違いは fatal、P2 の閾値の
    上書きは warn)。この関数は差分の**記録**を run.json に残す役で、判定は
    `payload["config"]["issues"]` 側を見ること。両方あるのは冗長ではなく、
    `config` ブロックが読めない古い run.json でも差分が読めるようにするため。
    """
    warns: list[str] = []
    rec: dict = {"meta_json_present": meta is not None}
    if meta is None:
        warns.append(f"{tbl.path.name if tbl.path else 'passes.csv'} の meta.json が無い。"
                     "sections/map の sha256 と Stage 1 の版が run.json に残らない")
        return warns, rec

    # ① passes.csv が Stage 1 の出力そのままか
    want = ((meta.get("outputs") or {}).get("passes_csv_sha256"))
    rec["passes_csv_sha256_matches_meta"] = (
        None if not want else want == tbl.file_sha256)
    if want and want != tbl.file_sha256:
        warns.append("passes.csv の sha256 が meta.json の記録と違う "
                     f"({tbl.file_sha256[:16]}... != {want[:16]}...)。"
                     "手で編集された可能性がある")

    # ② 同じ sections.yaml / 地図か
    geom_same = (meta.get("sections_geometry_sha256")
                 and meta.get("sections_geometry_sha256") == ss.geometry_sha256)
    for key, mine in (("sections_yaml_sha256", ss.file_sha256),
                      ("map_sha256", ss.meta.get("map_sha256"))):
        theirs = meta.get(key)
        rec[key] = {"stage1": theirs, "stage2": mine}
        if theirs and mine and theirs != mine:
            if key == "sections_yaml_sha256" and geom_same:
                # 幾何は同じでファイルだけ違う = meta の注記や区間エントリの補正定義が
                # 増えた (Phase C-ex §9-2 の lateral_correction など)。観測量は同一。
                warns.append("sections_yaml_sha256 が Stage 1 と違うが幾何 (geometry_sha256) は同一 "
                             f"({str(theirs)[:16]}... -> {str(mine)[:16]}...)。"
                             "yaml の注記・補正定義だけの差")
                continue
            warns.append(f"{key} が Stage 1 と違う "
                         f"({str(theirs)[:16]}... != {str(mine)[:16]}...)。"
                         "違う区間定義／地図で作られた passes.csv")

    # ③ 集計条件の食い違い。窓側とゲート側で意味が違う
    m_agg = meta.get("aggregation") or {}
    diff = {k: {"stage1": m_agg.get(k), "stage2": getattr(params, k)}
            for k in WINDOW_KEYS + GATE_KEYS
            if k in m_agg and m_agg.get(k) != getattr(params, k)}
    rec["aggregation_diff"] = diff
    win = sorted(k for k in diff if k in WINDOW_KEYS)
    gate = sorted(k for k in diff if k in GATE_KEYS)
    if win:
        warns.append("窓の定義が Stage 1 と違う: " + ", ".join(
            f"{k} {diff[k]['stage1']} -> {diff[k]['stage2']}" for k in win)
            + "。**観測量が凍結条件で作られていない** (再抽出すること)")
    if gate:
        warns.append("P2 の閾値が Stage 1 の記録と違う: " + ", ".join(
            f"{k} {diff[k]['stage1']} -> {diff[k]['stage2']}" for k in gate))

    # ④ Stage 1 が CLI 上書きで作られていないか
    ov = meta.get("aggregation_overrides") or []
    rec["stage1_aggregation_overrides"] = ov
    if ov:
        warns.append("Stage 1 が CLI 上書きで作られている: " + ", ".join(
            f"{o.get('key')} {o.get('yaml')} -> {o.get('used')}" for o in ov))

    # ⑤ 必須トピックの欠落 (V8②③)。P2 のゲートが落とすが、理由の名指しはここから
    rec["missing_required"] = meta.get("missing_required") or []
    if rec["missing_required"]:
        warns.append("Stage 1 で必須トピックが欠けている: "
                     + ", ".join(rec["missing_required"])
                     + " (この走行は P2 で棄却される)")
    return warns, rec


def aggregate_run(tbl: PassTable, ss: sfsec.SectionSet,
                  params: Optional[sfsec.AggregationParams] = None,
                  estimator: str = DEFAULT_ESTIMATOR,
                  meta: Optional[dict] = None,
                  meta_path=None,
                  overrides: Optional[Sequence[tuple]] = None,
                  delta_s: Optional[float] = None) -> dict:
    """1 走行を集計して run.json の中身を返す。

    例外を投げるのは「構成が食い違っていて集計に意味が無い」場合だけ
    (`check_against_sections`)。**P2 の棄却は例外ではない** — 正常な結果として
    `p2_verdict: false` を返す (設計 V8①: 「エラーではなく正常な棄却」)。

    `delta_s` [s] は QC の検算用。**省略すれば構成 (`params.delta_ms`) から取る** —
    Phase A で δ は構成の属性になったので、これが唯一の正しい出どころ。明示的に
    渡した値が構成と食い違っていたら例外にする (検算が検算にならないため)。
    """
    params = params or ss.aggregation
    check_against_sections(tbl, ss)
    # **passes.csv 自身と突き合わせる。** fingerprint は構成しか見ていないので、
    # 「δ 補正済みの passes.csv を δ 無しの構成で集計する」事故はここでしか止まらない。
    check_delta_against_config(tbl, params)

    cfg_delta_s = None if params.delta_ms is None else float(params.delta_ms) * 1e-3
    if delta_s is None:
        delta_s = cfg_delta_s
    elif cfg_delta_s is not None and abs(delta_s - cfg_delta_s) > 1e-12:
        raise AggregateError(
            "δ の食い違い: 引数と構成 (sections.yaml の meta.aggregation.delta_ms) が違う\n"
            f"  引数: {delta_s * 1e3:.4f} ms / 構成: {cfg_delta_s * 1e3:.4f} ms\n"
            "  δ は Stage 1 で観測量に当たっている。別の値で検算しても意味が無い")

    p2 = p2_verdict(tbl, params)
    rv = run_value(tbl, ss, estimator=estimator)
    if p2.verdict:
        # V7 (run 内)。P2 が all-or-nothing である限り必ず通る。
        assert_full_coverage(rv.sections_used, ss)

    warns, stage1 = stage1_consistency(tbl, ss, params, meta)
    # Phase B: 構成ドリフトの検出器。warn バケツ (fingerprint は動かさない)。
    band_warn, band_rec = check_regress_gap_band(rv, ss)
    if band_warn:
        warns.append(band_warn)

    # 実装 #7。fatal バケツは sections.yaml + 使った閾値から Stage 2 が自分で
    # 作り直すので、`--no-meta` でも Stage 1 と同じ digest が出る。
    # issue は `payload["config"]["issues"]` に入れるだけにして `warnings` には
    # 混ぜない。`stage1_consistency()` の警告文と材料が重なっており、両方出すと
    # 同じ 1 件の食い違いが 2 行になる (役が違うので**どちらも残す**: warnings は
    # 記録、config.issues は fatal / warn の判定)。
    fp = sfcfg.build_stage2(ss, params, meta=meta)

    return {
        "schema_version": SCHEMA_VERSION,
        "run_id": tbl.run_id,
        "tool": "sf_aggregate_run.py",
        # --- 判定 ---
        "p2_verdict": p2.verdict,
        "p2_failed_sections": p2.failed_sections,
        "p2_gate_histogram": p2.gate_histogram(),
        # 判定に使った閾値。キーは `AggregationParams` の属性名 (min_coverage など)。
        "p2_thresholds": {attr: getattr(params, attr)
                          for _, attr in _NUMERIC_GATES.values()},
        "p2_sections": [v.as_dict() for v in p2.sections],
        # --- 走行代表値 ---
        **rv.as_dict(),
        "x_hat_by_section": _jsonable(rv.x_hat_by_section),
        # Phase C-ex §9-2: 横位置補正の併記列 (x_hat_run とは別。fingerprint にも入れない)
        "x_hat_by_section_latcorr": _jsonable(rv.x_hat_by_section_latcorr),
        "lateral_correction": _jsonable(rv.lateral_correction),
        # Phase B: `regress_gap` の帯チェック (sections.yaml `meta.qc.regress_gap_band`)。帯が無ければ None
        "regress_gap_band": band_rec,
        "coverage_min": _jsonable(p2.extreme("coverage", "min")),
        "n_passes": p2.n_passes,
        "n_sections": len(ss),
        "v_min_over_sections": _jsonable(p2.extreme("v_min", "min")),
        "wz_abs_max_over_sections": _jsonable(p2.extreme("wz_abs_max")),
        "lat_range_max_over_sections": _jsonable(p2.extreme("lat_range_m")),
        "pose_gap_max_over_sections": _jsonable(p2.extreme("pose_gap_max_s")),
        "vel_gap_max_over_sections": _jsonable(p2.extreme("vel_gap_max_s")),
        "imu_gap_max_over_sections": _jsonable(p2.extreme("imu_gap_max_s")),
        "arc_chord_pct_max_over_sections": _jsonable(
            p2.extreme("arc_chord_pct")),
        # 実装 #4 -> Phase A。**Stage 2 は読むだけ。** δ の観測量への適用は Stage 1 で、
        # ここは検算と感度の併記 (`delta_qc` の節)。x_hat_run も p2_verdict も
        # ここでは動かない。一方 config_fingerprint は `delta_ms` 経由で動く。
        "delta_qc": delta_qc(tbl, ss, rv, delta_s),
        # --- 構成の同一性 (#7 が fingerprint にする材料) ---
        "sections_all": list(ss.ids),
        "weights": _jsonable(rv.weights),
        "weights_sha256": weights_sha256(ss),
        "sections_yaml_sha256": ss.file_sha256,
        "sections_geometry_sha256": ss.geometry_sha256,
        "map_sha256": ss.meta.get("map_sha256"),
        "total_length_m": round(ss.total_length_m, 3),
        "aggregation": params.as_meta(),
        "aggregation_overrides": [
            {"key": k, "yaml": b, "used": a} for k, a, b in (overrides or [])],
        "config_fingerprint": fp.digest,   # 実装 #7。fatal 材料だけの digest
        "config": fp.as_dict(),            # 材料・issue の全体
        # --- 入力とその出所 ---
        "inputs": {
            "passes_csv": tbl.path.name if tbl.path else None,
            "passes_csv_sha256": tbl.file_sha256,
            "n_rows": tbl.n_rows_raw,
            "meta_json": Path(meta_path).name if meta_path else None,
            "stage1_tool_version": (meta or {}).get("tool_version"),
            "stage1_bags": (meta or {}).get("bags"),
            "stage1": stage1,
        },
        "v7": {
            "run_local_full_coverage": rv.full_coverage,
            "sections_used": list(rv.sections_used),
            "sections_missing": list(rv.sections_missing),
            "symmetric_difference_vs_sections_yaml": symmetric_difference(
                [rv.sections_used, ss.ids]),
        },
        "warnings": warns,
    }


def load_run_json(path) -> dict:
    """run.json を読む (Stage 3 用の薄いヘルパ)。"""
    return json.loads(Path(path).expanduser().read_text(encoding="utf-8"))
