#!/usr/bin/env python3
"""sfagg.debug_info — `debug_info` パーサ (実装 #5)。

設計: speed_scale_estimator_offline_aggregation.md
      §「Stage 1 — 出力 3: `<run_id>.ticks.csv.gz`」/ §「構成の同一性チェック」/ 検証 V6

**計測には使わない。** 本ツールの観測量 (区間弧長比) はノードのゲートに依存しないので、
このモジュールが出す数字が x̂ や P2 判定を動かすことは無い。用途は 3 つだけ:

    ① 異常検知の記録 (§7.4 B-2/B-3) — 棄却理由ヒストグラムと KF トレンドの推移
    ② 観測量のクロスチェック (V6) — ティック単位の v_pose / v_wheel を窓ごとに拾える
    ③ ゲート閾値の実測抽出 — ノード側の構成変化の検知材料 (`observed_gates`)

`debug_info` は **任意トピック**。欠けても x̂ と P2 判定は変わらない (V8④)。

読む文字列の出どころは `speed_scale_estimator_processor.cpp`
(`src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/src/`) の
`failure_reason_to_string()`(:70-124) と `make_debug_info()`(:155-180)。
成功時 10 行 / 失敗時 2 行の fmt::format 出力そのまま。

読むときに必ず知っておくべき 3 点
--------------------------------

**1. ティックの stamp はタイマ時刻で、pose 時刻ではない。**
`node.cpp:99` が `now()` を stamp にして毎ティック publish している。位置貼り付けには
使えない (place_dependency §2.1: タイマ位相は bag から復元できない)。区間との突合は
「窓 `[t_entry, t_exit]` に入るティック」という粗い対応でしかできない —
それで足りるのが V6 が「一致は要求しない」と書いてある理由。

**2. 棄却理由は「最初に落ちたゲート」で、ゲートごとの独立な棄却率ではない。**
`speed_scale_estimator.cpp::update()` はゲートを `GATE_ORDER` の順に評価して即 return
するので、前のゲートで落ちた分だけ後ろのゲートの数字は小さく出る。ヒストグラムを
「原因の内訳」と読んではいけない。

**3. `TimeDifferenceTooLarge` は他の棄却の二次的な結果でしかない (実測 100%)。**
`previous_pose_` が更新されるのは **採択時と TimeDifferenceTooLarge 時だけ**
(`speed_scale_estimator.cpp:164,341`)。だから 1 回でも他の理由で棄却されると、次の
ティックでは pose 間隔が update_interval 分だけ伸びて `max_pose_lag` 0.5 を超え、
`TimeDifferenceTooLarge` になる。実 bag 2 走行で **TDL 2,647 / 2,943 件の 100.0% が
「直前のティックが非採択」** だった。TDL は全ティックの 35% / 34% を占めるので、
これを独立な原因と読むと「pose が 0.6 秒も飛んでいる」という誤診に直結する
(実際の pose は健全な 10 Hz)。そのため `cascaded` 列を常設し、summary にも出す。

**4. 棄却文字列の数値は `{:.3f}` で丸まっている。**
`max_angular_velocity` の実測は `0.011` だが、yaml の値は **0.0105**。
`observed_gates` を yaml と比べるときは `compare_gates()` を使うこと
(丸め幅 5e-4 を織り込んである)。素で `!=` すると毎回「構成が変わった」と誤報する。

CLI (疎通確認用):
    python3 -m sfagg.debug_info --bag <bag>                      # 要約
    python3 -m sfagg.debug_info --bag <bag> -o runs/             # ticks.csv.gz を書く
    python3 -m sfagg.debug_info --ticks runs/<id>.ticks.csv.gz   # bag なしで読み直す
    python3 -m sfagg.debug_info --bag <bag> --node-params <speed_scale_estimator.yaml>
    python3 test_sfagg_debug_info.py         # 自己テスト (ROS も実 bag も不要)
    python3 test_sfagg_debug_info_real.py    # 実 bag 2 走行での実測確認
"""

from __future__ import annotations

import argparse
import csv
import gzip
import json
import math
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Optional, Sequence

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


class DebugInfoError(RuntimeError):
    """ticks.csv が読めない / 列が足りない など。bag 側の欠落は例外にしない。"""


# ---------------------------------------------------------------------------
# 棄却理由
# ---------------------------------------------------------------------------
REASON_ACCEPTED = "Accepted"
# 文字列が `REASON_PREFIXES` のどれにも当たらなかった = **こちらが知らない文言**。
# ノードの文言が変わった / 別トピックを読んだ、のどちらか。
REASON_UNKNOWN = "Unknown"

# ノードの `UpdateFailureReason` (structs.hpp:46-62) と同名・同順。この順序が
# `update()` のゲート評価順そのもので、ヒストグラムの読み方を決める (上記注意 2)。
NODE_REASONS: tuple[str, ...] = (
    "PoseEmpty",
    "ImuEmpty",
    "VelocityReportEmpty",
    "WaitingForNextPose",
    "TimeDifferenceTooLarge",
    "VelocityReportTimestampMismatch",
    "ImuTimestampMismatch",
    "AngularVelocityTooHigh",
    "VelocityTooHigh",
    "VelocityTooLow",
    "VelocityReportTooSmall",
    "NdtStabilityUnavailable",
    "NdtCorrectionTooLarge",
    "EnvironmentIdUnavailable",
    "DegenerateEnvironment",
)

# ヒストグラムの表示順。採択を先頭に、以降はゲート評価順。
GATE_ORDER: tuple[str, ...] = (REASON_ACCEPTED,) + NODE_REASONS + (
    "UnknownFailureReason", REASON_UNKNOWN)

_NUM = r"[-+]?(?:inf|nan|\d+(?:\.\d*)?|\.\d+)"
_NUM_RE = re.compile(_NUM)

# 文言の先頭 -> 理由名 と、context を取り出す正規表現。
#
# `VelocityReportTimestampMismatch` だけ 2 通り持たせてある。現行のノードは
# 「Velocity report does not cover the pose interval」だが、旧版
# (`autoware_universe` 81294f7089 以前) は「Velocity report timestamp mismatch」で、
# 過去 bag にはそちらが入っている。どちらを見たかは `reason_templates` に残るので、
# ノードの版の判別材料になる。
_REASON_SPECS: tuple[tuple[str, str, Optional[str]], ...] = (
    ("Pose is empty", "PoseEmpty", None),
    ("IMU is empty", "ImuEmpty", None),
    ("Velocity report is empty", "VelocityReportEmpty", None),
    ("Waiting for next pose", "WaitingForNextPose", None),
    ("Time difference is too large", "TimeDifferenceTooLarge",
     rf"time_diff: (?P<ctx_time_diff>{_NUM}), threshold: (?P<ctx_time_diff_threshold>{_NUM})"),
    ("Velocity report does not cover", "VelocityReportTimestampMismatch",
     rf"stamp_diff: (?P<ctx_stamp_diff>{_NUM}), threshold: (?P<ctx_stamp_diff_threshold>{_NUM})"),
    ("Velocity report timestamp mismatch", "VelocityReportTimestampMismatch",
     rf"stamp_diff: (?P<ctx_stamp_diff>{_NUM}), threshold: (?P<ctx_stamp_diff_threshold>{_NUM})"),
    ("IMU timestamp mismatch", "ImuTimestampMismatch",
     rf"stamp_diff: (?P<ctx_stamp_diff>{_NUM}), threshold: (?P<ctx_stamp_diff_threshold>{_NUM})"),
    ("Angular velocity is too high", "AngularVelocityTooHigh",
     rf"angular velocity: (?P<ctx_angular_velocity>{_NUM}), "
     rf"max angular velocity: (?P<ctx_max_angular_velocity>{_NUM})"),
    ("Pose velocity is too high", "VelocityTooHigh",
     rf"velocity: (?P<ctx_velocity>{_NUM}), max velocity: (?P<ctx_velocity_threshold>{_NUM})"),
    ("Pose velocity is too low", "VelocityTooLow",
     rf"velocity: (?P<ctx_velocity>{_NUM}), min velocity: (?P<ctx_velocity_threshold>{_NUM})"),
    ("Wheel velocity is too small", "VelocityReportTooSmall",
     rf"too small: (?P<ctx_velocity>{_NUM})"),
    ("NDT correction does not cover", "NdtStabilityUnavailable",
     rf"stamp_diff: (?P<ctx_stamp_diff>{_NUM}), threshold: (?P<ctx_stamp_diff_threshold>{_NUM})"),
    ("NDT correction is too large", "NdtCorrectionTooLarge",
     rf"longitudinal: (?P<ctx_ndt_long>{_NUM}) \(threshold: (?P<ctx_ndt_long_threshold>{_NUM})\), "
     rf"lateral: (?P<ctx_ndt_lat>{_NUM}) \(threshold: (?P<ctx_ndt_lat_threshold>{_NUM})\)"),
    ("Environment id is unavailable", "EnvironmentIdUnavailable",
     rf"stamp_diff: (?P<ctx_stamp_diff>{_NUM}), threshold: (?P<ctx_stamp_diff_threshold>{_NUM})"),
    ("Degenerate environment", "DegenerateEnvironment",
     r"environment_id: (?P<ctx_environment_id>-?\d+)"),
    # ノード自身が理由を判別できなかった場合 (`failure_reason_to_string` の default)。
    # 「こちらが読めなかった」(`REASON_UNKNOWN`) とは別物なので分けて数える。
    ("Unknown failure reason", "UnknownFailureReason", None),
)

_REASON_MATCHERS: tuple[tuple[str, str, Optional[re.Pattern]], ...] = tuple(
    (prefix, name, re.compile(pat) if pat else None) for prefix, name, pat in _REASON_SPECS)

# int で持つ context (CSV に 1.0 と書かないため)。
_INT_KEYS: frozenset[str] = frozenset({"ctx_environment_id", "environment_id"})

# `make_debug_info` の Updated 側の行キー -> 列名。行単位で突合するので、上流が
# 行を足しても既知の行だけ拾って壊れない。
_UPDATED_KEYS: dict[str, str] = {
    "Estimated speed scale factor": "kf_sf",
    "Std. dev.": "kf_std",
    "Velocity from pose": "v_pose",
    "Velocity from wheel": "v_wheel_win",
    "Velocity from wheel (point sample)": "v_wheel_point",
    "Longitudinal acceleration": "a_long",
    "Kalman gain": "kalman_gain",
    "Environment id": "environment_id",
}
# 「NDT correction (longitudinal, lateral): (a, b)」だけ 1 行に 2 値。
_NDT_PAIR_KEY = "NDT correction (longitudinal, lateral)"
_NDT_PAIR_RE = re.compile(rf"\(\s*(?P<ndt_long>{_NUM})\s*,\s*(?P<ndt_lat>{_NUM})\s*\)")

_LAST_SF_PREFIX = "Estimated speed scale factor: "


# ---------------------------------------------------------------------------
# ゲート閾値の実測抽出
# ---------------------------------------------------------------------------
# 棄却理由 -> (ノードのパラメータ名, その値が入っている context キー)。
# パラメータ名は `structs.hpp::SpeedScaleEstimatorParameters` に合わせてある
# (`config/speed_scale_estimator.yaml` と直接突合できるようにするため)。
#
# `max_stamp_lag` は 4 つの理由から観測できる (`speed_scale_estimator.cpp:193,221,274,311`
# がすべて同じパラメータを使う)。食い違ったら運行中にパラメータが書き換わった
# ということなので `gate_conflicts` に残す。
GATE_SOURCES: dict[str, tuple[tuple[str, str], ...]] = {
    "TimeDifferenceTooLarge": (("max_pose_lag", "ctx_time_diff_threshold"),),
    "VelocityReportTimestampMismatch": (("max_stamp_lag", "ctx_stamp_diff_threshold"),),
    "ImuTimestampMismatch": (("max_stamp_lag", "ctx_stamp_diff_threshold"),),
    "NdtStabilityUnavailable": (("max_stamp_lag", "ctx_stamp_diff_threshold"),),
    "EnvironmentIdUnavailable": (("max_stamp_lag", "ctx_stamp_diff_threshold"),),
    "AngularVelocityTooHigh": (("max_angular_velocity", "ctx_max_angular_velocity"),),
    "VelocityTooHigh": (("max_speed", "ctx_velocity_threshold"),),
    "VelocityTooLow": (("min_speed", "ctx_velocity_threshold"),),
    "NdtCorrectionTooLarge": (("max_ndt_longitudinal_correction", "ctx_ndt_long_threshold"),
                              ("max_ndt_lateral_correction", "ctx_ndt_lat_threshold")),
}

# 観測できる可能性のあるパラメータ (未観測は `None` で出す。設計 §出力 4)。
GATE_PARAMS: tuple[str, ...] = (
    "max_pose_lag", "max_stamp_lag", "max_angular_velocity", "max_speed", "min_speed",
    "max_ndt_longitudinal_correction", "max_ndt_lateral_correction",
)

# 棄却文字列の数値は `{:.3f}`。0.0105 が 0.011 と出るので、丸め幅の半分を許容する。
GATE_ROUND_TOL = 5e-4


# ---------------------------------------------------------------------------
# ticks.csv
# ---------------------------------------------------------------------------
# 設計 §「出力 3」の列に 3 列足してある:
#   run_id    Stage 3 が複数走行の ticks を連結する (passes.csv と同じ理由)
#   t_recv_ns 記録側の詰まりの診断。stamp はノードの `now()` なので、記録時刻との
#             差が開いたら「ノードは回っていたが記録が落ちていた」と分かる
#   cascaded  上記注意 3。無いと読む側が毎回導出し直すことになる
TICKS_COLUMNS: tuple[str, ...] = (
    # 識別
    "run_id", "tick_idx", "t_tick_ns", "t_recv_ns", "accepted", "reason", "cascaded",
    # Updated 由来 (fmt の `{}` = 丸めなし)
    "kf_sf", "kf_std", "kalman_gain", "v_pose", "v_wheel_win", "v_wheel_point", "a_long",
    "ndt_long", "ndt_lat", "environment_id",
    # Not updated 由来
    "last_sf",
    # 棄却文字列の context (すべて `{:.3f}` 丸め。Updated 側の列と混ぜないこと)
    "ctx_time_diff", "ctx_time_diff_threshold",
    "ctx_stamp_diff", "ctx_stamp_diff_threshold",
    "ctx_angular_velocity", "ctx_max_angular_velocity",
    "ctx_velocity", "ctx_velocity_threshold",
    "ctx_ndt_long", "ctx_ndt_long_threshold", "ctx_ndt_lat", "ctx_ndt_lat_threshold",
    "ctx_environment_id",
)

_IDENTITY_COLUMNS = ("run_id", "tick_idx", "t_tick_ns", "t_recv_ns", "accepted",
                     "reason", "cascaded")
_BOOL_COLUMNS = ("accepted", "cascaded")


# ---------------------------------------------------------------------------
# 1 メッセージのパース
# ---------------------------------------------------------------------------
def parse_debug_info(text: str) -> dict:
    """`debug_info` の 1 メッセージを理由名と数値に分解する。

    戻り値は `{"reason": ..., "accepted": bool, ...}`。取れなかった値は **入れない**
    (呼び出し側が `None` と「0 だった」を区別できるように)。
    """
    if not isinstance(text, str) or not text:
        return {"reason": REASON_UNKNOWN, "accepted": False}

    if text.startswith("Updated:"):
        out: dict = {"reason": REASON_ACCEPTED, "accepted": True}
        for line in text.splitlines()[1:]:
            key, sep, val = line.partition(": ")
            if not sep:
                continue
            if key == _NDT_PAIR_KEY:
                m = _NDT_PAIR_RE.search(val)
                if m:
                    out.update(_coerce(m.groupdict()))
                continue
            col = _UPDATED_KEYS.get(key)
            if col is not None:
                v = _to_number(val, col)
                if v is not None:
                    out[col] = v
        return out

    first, _, rest = text.partition("\n")
    body = first[len("Not updated: "):] if first.startswith("Not updated: ") else first
    out = {"reason": REASON_UNKNOWN, "accepted": False}
    for prefix, name, rx in _REASON_MATCHERS:
        if body.startswith(prefix):
            out["reason"] = name
            if rx is not None:
                m = rx.search(body)
                if m:
                    out.update(_coerce(m.groupdict()))
            break
    # 「Not updated:」の 2 行目は必ず最後の推定値。採択されなかったティックでも
    # KF の値が追えるので、B-2 のトレンドはここから作れる。
    for line in rest.splitlines():
        if line.startswith(_LAST_SF_PREFIX):
            v = _to_number(line[len(_LAST_SF_PREFIX):], "last_sf")
            if v is not None:
                out["last_sf"] = v
            break
    return out


def _to_number(text: str, key: str):
    try:
        return int(text) if key in _INT_KEYS else float(text)
    except ValueError:
        return None


def _coerce(groups: dict) -> dict:
    out = {}
    for k, v in groups.items():
        if v is None:
            continue
        n = _to_number(v, k)
        if n is not None:
            out[k] = n
    return out


def reason_template(text: str) -> str:
    """棄却文字列から数値を抜いた雛形。

    走行が違っても同じ文字列になるので、**ノードの文言が変わったことの検知**に使える
    (実測値が混ざる生の文言は毎走行変わるので fingerprint には使えない)。
    """
    if not isinstance(text, str) or not text:
        return ""
    if text.startswith("Updated:"):
        return "Updated:"
    first = text.partition("\n")[0]
    body = first[len("Not updated: "):] if first.startswith("Not updated: ") else first
    return _NUM_RE.sub("{}", body)


# ---------------------------------------------------------------------------
# ティック 1 本
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Tick:
    """`debug_info` 1 メッセージ = ノードが 1 回タイマを回した記録。

    `t_tick_ns` は **タイマ時刻**。pose 時刻ではない (モジュール docstring 注意 1)。
    """

    run_id: str
    tick_idx: int
    t_tick_ns: int
    t_recv_ns: int
    reason: str
    accepted: bool
    cascaded: bool = False
    values: dict = field(default_factory=dict)

    def __getitem__(self, key: str):
        return self.values[key]

    def get(self, key: str, default=None):
        return self.values.get(key, default)

    def row(self) -> dict:
        """ticks.csv の 1 行 (`TICKS_COLUMNS` の順)。"""
        base = {
            "run_id": self.run_id,
            "tick_idx": self.tick_idx,
            "t_tick_ns": self.t_tick_ns,
            "t_recv_ns": self.t_recv_ns,
            "accepted": self.accepted,
            "reason": self.reason,
            "cascaded": self.cascaded,
        }
        base.update({k: v for k, v in self.values.items() if k not in _IDENTITY_COLUMNS})
        return {k: base.get(k) for k in TICKS_COLUMNS}

    @property
    def sf(self) -> Optional[float]:
        """そのティック時点の SF 推定値。採択なら更新後の値、棄却なら直前の値。"""
        v = self.values.get("kf_sf")
        return v if v is not None else self.values.get("last_sf")


# ---------------------------------------------------------------------------
# 1 走行分
# ---------------------------------------------------------------------------
@dataclass
class TickStream:
    """1 走行分のティック列と、そこから作れる診断量。

    **何もゲートしない。** 走行採否 (P2) は Stage 2、構成変化の fatal/warn の区分は
    #7 (`sfagg/config.py`) の判断で、ここは値と材料を作るだけ。
    """

    run_id: str = ""
    topic: str = ""
    ticks: list[Tick] = field(default_factory=list)
    # 読めなかった文言。ノードの版が変わったときの一次情報なので捨てない。
    unknown_texts: dict[str, int] = field(default_factory=dict)
    # 理由名 -> 文言の雛形 (数値を抜いたもの)。
    reason_templates: dict[str, str] = field(default_factory=dict)
    warnings: list[str] = field(default_factory=list)

    def __len__(self) -> int:
        return len(self.ticks)

    def __bool__(self) -> bool:
        return bool(self.ticks)

    def __iter__(self):
        return iter(self.ticks)

    def __getitem__(self, idx):
        return self.ticks[idx]

    def rows(self) -> list[dict]:
        return [t.row() for t in self.ticks]

    # --- 基本量 ---------------------------------------------------------
    @property
    def n_accepted(self) -> int:
        return sum(1 for t in self.ticks if t.accepted)

    @property
    def accept_rate(self) -> Optional[float]:
        return (self.n_accepted / len(self.ticks)) if self.ticks else None

    def reason_histogram(self) -> dict[str, int]:
        """理由名 -> 件数。**最初に落ちたゲートの内訳**であって独立な棄却率ではない
        (モジュール docstring 注意 2)。観測された理由だけを `GATE_ORDER` 順で返す。"""
        hist: dict[str, int] = {}
        for t in self.ticks:
            hist[t.reason] = hist.get(t.reason, 0) + 1
        known = {r: hist[r] for r in GATE_ORDER if r in hist}
        known.update({r: n for r, n in hist.items() if r not in known})   # 未知の理由名も落とさない
        return known

    def in_window(self, t0_ns: int, t1_ns: int) -> list[Tick]:
        """`[t0_ns, t1_ns]` (両端含む) のティック。V6 のクロスチェックの素。

        窓は区間通過の `[t_entry, t_exit]` を渡す使い方を想定しているが、ティックの
        stamp はタイマ時刻なので **窓の端で半ティック分ずれる**。V6 が「一致は要求
        しない」のはこのため。
        """
        return [t for t in self.ticks if t0_ns <= t.t_tick_ns <= t1_ns]

    # --- ゲート閾値 -----------------------------------------------------
    def observed_gates(self) -> dict[str, Optional[float]]:
        """棄却文字列から実測抽出したノードのゲート閾値。未観測は `None`。

        値は `{:.3f}` 丸め。yaml と比べるときは `compare_gates()` を使うこと。
        """
        seen, _ = self._gate_observations()
        return {p: (sorted(seen[p])[0] if seen.get(p) else None) for p in GATE_PARAMS}

    def gate_conflicts(self) -> list[dict]:
        """同じパラメータに複数の値が観測された件。運行中の書き換えを疑う材料。"""
        seen, reasons = self._gate_observations()
        return [{"param": p, "values": sorted(vals), "reasons": sorted(reasons[p])}
                for p, vals in sorted(seen.items()) if len(vals) > 1]

    def _gate_observations(self) -> tuple[dict[str, set], dict[str, set]]:
        """パラメータ -> 観測された値の集合 と、観測元の理由名の集合。"""
        seen: dict[str, set] = {}
        reasons: dict[str, set] = {}
        for t in self.ticks:
            for param, key in GATE_SOURCES.get(t.reason, ()):
                v = t.values.get(key)
                if v is None:
                    continue
                # `NdtStabilityUnavailable` は「窓に NDT 補正が 1 件も無い」ときも
                # 出るが、そのとき context は既定値のままなので stamp_diff も
                # threshold も 0.000 になる (speed_scale_estimator.cpp:270)。
                # これを閾値の実測値として拾うと `max_stamp_lag = 0` と誤報する。
                if (t.reason == "NdtStabilityUnavailable"
                        and v == 0.0 and t.values.get("ctx_stamp_diff") == 0.0):
                    continue
                seen.setdefault(param, set()).add(v)
                reasons.setdefault(param, set()).add(t.reason)
        return seen, reasons

    # --- 診断量 ---------------------------------------------------------
    def tick_timing(self) -> dict:
        """タイマの回り方。`update_interval` の実測と、ティック落ちの検出。"""
        if len(self.ticks) < 2:
            return {"n": len(self.ticks), "dt_median_s": None, "dt_min_s": None,
                    "dt_max_s": None, "n_dt_over_1_5x": None, "span_s": None,
                    "recv_lag_max_ms": None}
        t = [x.t_tick_ns for x in self.ticks]
        dt = sorted(b - a for a, b in zip(t, t[1:]))
        med = dt[len(dt) // 2]
        lag = [x.t_recv_ns - x.t_tick_ns for x in self.ticks if x.t_recv_ns]
        return {
            "n": len(self.ticks),
            # 中央値がそのまま `update_interval` の実測 (実 bag で 0.300000 / 0.299998)。
            "dt_median_s": round(med * 1e-9, 9),
            "dt_min_s": round(dt[0] * 1e-9, 9),
            "dt_max_s": round(dt[-1] * 1e-9, 9),
            # 中央値の 1.5 倍を超えた間隔 = ティックが落ちた回数。
            "n_dt_over_1_5x": sum(1 for d in dt if d > 1.5 * med),
            "span_s": round((t[-1] - t[0]) * 1e-9, 6),
            "recv_lag_max_ms": round(max(lag) * 1e-6, 3) if lag else None,
        }

    def cascade(self) -> dict:
        """`TimeDifferenceTooLarge` のうち直前が非採択だった割合 (docstring 注意 3)。

        実 bag 2 走行では 100.0%。1.0 から離れるようなら「本当に pose が飛んでいる」
        走行なので、`pose_gap_max_s` (passes.csv) と突き合わせる。
        """
        n_tdl = sum(1 for t in self.ticks if t.reason == "TimeDifferenceTooLarge")
        n_casc = sum(1 for t in self.ticks if t.cascaded)
        return {"n_time_diff_too_large": n_tdl, "n_cascaded": n_casc,
                "frac": (n_casc / n_tdl) if n_tdl else None}

    def environment_ids(self) -> dict:
        """採択された env_id と、`DegenerateEnvironment` で棄却された env_id。

        `allowed_environment_ids` の実効値をノード側から見た形。sections.yaml の
        `meta.environment` と食い違えば、オフライン判定が実機と乖離している
        (設計 §構成の同一性チェックが `meta.environment` を fatal にしている理由)。
        """
        acc = {int(t["environment_id"]) for t in self.ticks
               if t.accepted and t.get("environment_id") is not None}
        rej = {int(t["ctx_environment_id"]) for t in self.ticks
               if t.reason == "DegenerateEnvironment"
               and t.get("ctx_environment_id") is not None}
        return {"accepted": sorted(acc), "rejected": sorted(rej)}

    def flags_implied(self) -> dict:
        """ノードの 2 つの有効化フラグを、出力から推定できる範囲で。

        `enable_ndt_stability_check: false` だと NDT 補正が **常に厳密に 0.0** で
        publish される (`speed_scale_estimator.cpp:259-260` の初期値がそのまま出る)。
        実データの補正が厳密に 0 になることは無いので、これは確実に判別できる。

        `enable_degenerate_environment_check` は false でも env_id が 0 で出るだけで、
        「常に通常環境を走った」場合と区別できない。証拠があるときだけ True を返し、
        無ければ `None` (不明) にする — **false と断定しない**。
        """
        acc = [t for t in self.ticks if t.accepted]
        hist = self.reason_histogram()

        ndt_reasons = hist.get("NdtCorrectionTooLarge", 0) + hist.get(
            "NdtStabilityUnavailable", 0)
        ndt_nonzero = any(t.get("ndt_long") or t.get("ndt_lat") for t in acc)
        if ndt_reasons or ndt_nonzero:
            ndt_flag: Optional[bool] = True
        elif acc:
            ndt_flag = False
        else:
            ndt_flag = None

        env_evidence = (hist.get("DegenerateEnvironment", 0)
                        + hist.get("EnvironmentIdUnavailable", 0)
                        or any(t.get("environment_id") for t in acc))
        return {"enable_ndt_stability_check": ndt_flag,
                "enable_degenerate_environment_check": True if env_evidence else None}

    def kf_trend(self) -> dict:
        """KF の推移 (§7.4 B-2)。棄却ティックの `last_sf` も含めた通し。"""
        sf = [t.sf for t in self.ticks if t.sf is not None]
        std = [t["kf_std"] for t in self.ticks if t.get("kf_std") is not None]
        if not sf:
            return {"n": 0, "sf_first": None, "sf_last": None, "sf_min": None,
                    "sf_max": None, "std_last": None}
        return {"n": len(sf), "sf_first": sf[0], "sf_last": sf[-1],
                "sf_min": min(sf), "sf_max": max(sf),
                "std_last": std[-1] if std else None}

    def ndt_stability_no_sample(self) -> int:
        """`NdtStabilityUnavailable` のうち context が空 = 窓に NDT 補正が 1 件も
        無かった件数。「あるが遠い」とは原因が別 (記録の欠落 vs 時刻ずれ)。"""
        return sum(1 for t in self.ticks
                   if t.reason == "NdtStabilityUnavailable"
                   and t.get("ctx_stamp_diff") == 0.0
                   and t.get("ctx_stamp_diff_threshold") == 0.0)

    # --- meta.json 用 ---------------------------------------------------
    def summary(self) -> dict:
        """meta.json に入れる形。設計 §出力 4 の
        `reason_histogram` / `accept_rate` / `observed_gates` はここから取る。"""
        return {
            "topic": self.topic,
            "n_ticks": len(self.ticks),
            "n_accepted": self.n_accepted,
            "accept_rate": (round(self.accept_rate, 6)
                            if self.accept_rate is not None else None),
            "reason_histogram": self.reason_histogram(),
            "reason_histogram_note": (
                "最初に落ちたゲートの内訳。ゲートは GATE_ORDER 順に評価して即 return "
                "するので、ゲートごとの独立な棄却率ではない"),
            "observed_gates": self.observed_gates(),
            "observed_gates_note": (
                "棄却文字列から {:.3f} で実測抽出。未観測は null。yaml と比べるときは"
                f"丸め幅 {GATE_ROUND_TOL} を許容すること (0.0105 は 0.011 と出る)"),
            "gate_conflicts": self.gate_conflicts(),
            "reason_templates": dict(sorted(self.reason_templates.items())),
            "unknown": {"n": sum(self.unknown_texts.values()),
                        "samples": sorted(self.unknown_texts)[:5]},
            "tick_timing": self.tick_timing(),
            "cascade": self.cascade(),
            "environment_ids": self.environment_ids(),
            "flags_implied": self.flags_implied(),
            "kf_trend": self.kf_trend(),
            "ndt_stability_no_sample": self.ndt_stability_no_sample(),
            "warnings": list(self.warnings),
        }


# ---------------------------------------------------------------------------
# 組み立て
# ---------------------------------------------------------------------------
def parse_stream(channel, run_id: str = "") -> TickStream:
    """`bagio.Channel` (debug_info) -> `TickStream`。

    `channel` は `data` フィールドを持つ Channel か、`(t_ns, text)` の列でもよい
    (合成データで自己テストするため)。
    """
    topic = getattr(channel, "topic", "")
    texts, t_ns, t_recv = _as_sequences(channel)

    st = TickStream(run_id=run_id, topic=topic)
    prev_accepted = True          # 先頭ティックの直前は「非採択」ではないとみなす
    for i, text in enumerate(texts):
        parsed = parse_debug_info(text)
        reason = parsed.pop("reason")
        accepted = bool(parsed.pop("accepted", False))
        if reason == REASON_UNKNOWN:
            key = (text or "")[:200]
            st.unknown_texts[key] = st.unknown_texts.get(key, 0) + 1
        else:
            st.reason_templates.setdefault(reason, reason_template(text))
        st.ticks.append(Tick(
            run_id=run_id, tick_idx=i,
            t_tick_ns=int(t_ns[i]), t_recv_ns=int(t_recv[i]),
            reason=reason, accepted=accepted,
            # 直前が非採択なら `previous_pose_` が据え置かれているので、この TDL は
            # 二次的な結果 (docstring 注意 3)。
            cascaded=(reason == "TimeDifferenceTooLarge" and not prev_accepted),
            values=parsed))
        prev_accepted = accepted

    if st.unknown_texts:
        st.warnings.append(
            f"読めなかった debug_info が {sum(st.unknown_texts.values())} 件"
            f" ({len(st.unknown_texts)} 種)。ノードの文言が変わった可能性がある")
    conflicts = st.gate_conflicts()
    if conflicts:
        st.warnings.append(
            "同じゲートに複数の閾値が観測された (運行中の書き換えを疑う): "
            + ", ".join(f"{c['param']}={c['values']}" for c in conflicts))
    return st


def _as_sequences(channel):
    """Channel / (t_ns, text) の列 のどちらでも受ける。"""
    fields = getattr(channel, "fields", None)
    if fields is not None and "data" in fields:
        return list(fields["data"]), list(channel.t_ns), list(channel.t_recv_ns)
    pairs = list(channel)
    if pairs and isinstance(pairs[0], (tuple, list)):
        t = [int(p[0]) for p in pairs]
        return [p[1] for p in pairs], t, t
    # 文字列だけの列。時刻は 0 になるので tick_timing は使えない。
    return [str(p) for p in pairs], [0] * len(pairs), [0] * len(pairs)


def from_run(run, run_id: str = "") -> Optional[TickStream]:
    """`bagio.RunData` から。`debug_info` が無ければ `None`。

    **`None` を「異常」として扱わないこと** — `debug_info` は任意トピックで、
    欠けても x̂ と P2 判定は変わらない (V8④)。
    """
    ch = run.get("debug_info") if hasattr(run, "get") else None
    if not ch:
        return None
    return parse_stream(ch, run_id=run_id or getattr(run, "run_id", ""))


# ---------------------------------------------------------------------------
# 閾値の突合
# ---------------------------------------------------------------------------
def compare_gates(observed: dict, expected: dict,
                  tol: float = GATE_ROUND_TOL) -> dict:
    """実測抽出したゲート閾値と yaml の値を突き合わせる。

    観測値は `{:.3f}` 丸めなので、**丸めの幅を織り込んで比べる**。
    `max_angular_velocity` は yaml 0.0105 / 観測 0.011 で、素の `!=` では毎回
    「構成が変わった」と誤報する。

    戻り値の `status` は `ok` / `mismatch` / `unobserved` / `unexpected` の 4 値。
    どれを fatal にするかは #7 (`sfagg/config.py`) の判断で、ここでは判定しない。
    """
    out: dict = {"n_ok": 0, "n_mismatch": 0, "n_unobserved": 0, "params": {}}
    for p in sorted(set(GATE_PARAMS) | set(expected) | set(observed)):
        obs = observed.get(p)
        exp = expected.get(p)
        if obs is None:
            status = "unobserved" if p in expected or p in GATE_PARAMS else "unexpected"
            diff = None
        elif exp is None:
            status, diff = "unexpected", None
        else:
            # 観測値は exp を {:.3f} に丸めたものと一致していなければならない。
            diff = abs(obs - exp)
            status = "ok" if diff <= tol + 1e-12 else "mismatch"
        out["params"][p] = {"observed": obs, "expected": exp, "status": status,
                            "abs_diff": None if diff is None else round(diff, 12)}
        if status in ("ok", "mismatch"):
            out["n_" + status] += 1
        elif status == "unobserved":
            out["n_unobserved"] += 1
    out["ok"] = out["n_mismatch"] == 0
    return out


def node_params_from_yaml(path) -> dict:
    """`speed_scale_estimator.yaml` から `GATE_PARAMS` の値だけ読む。

    ROS 不要 (PyYAML だけ)。`/**: ros__parameters:` 形式にも素の dict にも対応する。
    """
    import yaml  # noqa: PLC0415  Stage 2/3 の依存は numpy + pandas + PyYAML のみ

    doc = yaml.safe_load(Path(path).expanduser().read_text(encoding="utf-8")) or {}
    node = doc
    for key in ("/**", "**"):
        if isinstance(node, dict) and key in node:
            node = node[key]
            break
    if isinstance(node, dict) and "ros__parameters" in node:
        node = node["ros__parameters"]
    if not isinstance(node, dict):
        raise DebugInfoError(f"パラメータ yaml の形が読めない: {path}")
    return {p: float(node[p]) for p in GATE_PARAMS if p in node}


# ---------------------------------------------------------------------------
# CSV
# ---------------------------------------------------------------------------
def _fmt_cell(v) -> str:
    """CSV セル。

    passes.csv / trace.csv の `sf_extract_run.py::_fmt_cell` は 12 桁に丸めて
    `1e-17` のゴミを消しているが、**ここは丸めない**。ticks.csv の数値は
    こちらが計算したものではなく `debug_info` の文字列から読んだ値そのままで、
    丸めるべき float 演算の残差が存在しない。そして ticks.csv は一次資料として
    無期限保持し bag は捨てる (設計 §保持ポリシー) ので、ここで桁を落とすと
    ノードの KF 軌跡を後から再現できなくなる。`repr` は最短往復表現なので
    書き -> 読みでビット一致する。
    """
    if v is None:
        return ""
    if isinstance(v, bool):
        return "True" if v else "False"
    if isinstance(v, float):
        return "" if math.isnan(v) else repr(v)
    return str(v)


def write_ticks_csv(path, ticks: Iterable, gzip_out: Optional[bool] = None) -> int:
    """ticks.csv(.gz) を書く。`ticks` は `Tick` の列でも行 dict の列でもよい。"""
    path = Path(path)
    if gzip_out is None:
        gzip_out = path.suffix == ".gz"
    rows = [t.row() if isinstance(t, Tick) else t for t in ticks]
    opener = (lambda: gzip.open(path, "wt", newline="", encoding="utf-8", compresslevel=6)) \
        if gzip_out else (lambda: path.open("w", newline="", encoding="utf-8"))
    with opener() as f:
        w = csv.writer(f)
        w.writerow(TICKS_COLUMNS)
        for r in rows:
            w.writerow([_fmt_cell(r.get(c)) for c in TICKS_COLUMNS])
    return len(rows)


def read_ticks_csv(path, run_id: Optional[str] = None) -> TickStream:
    """ticks.csv(.gz) を読み直して `TickStream` に戻す。

    **bag を捨てても診断量が作り直せる**ようにするためのもの (設計 §保持ポリシー:
    ticks.csv は一次資料で無期限保持、bag は 30 日ローテーション)。
    `reason_templates` は CSV に持たせていないので空になる。
    """
    path = Path(path)
    opener = (lambda: gzip.open(path, "rt", newline="", encoding="utf-8")) \
        if path.suffix == ".gz" else (lambda: path.open("r", newline="", encoding="utf-8"))
    with opener() as f:
        rd = csv.DictReader(f)
        missing = [c for c in _IDENTITY_COLUMNS if c not in (rd.fieldnames or [])]
        if missing:
            raise DebugInfoError(f"ticks.csv に必須列が無い: {missing}  ({path})")
        st = TickStream(run_id=run_id or "", topic="")
        for i, r in enumerate(rd):
            vals = {}
            for c in TICKS_COLUMNS:
                if c in _IDENTITY_COLUMNS:
                    continue
                raw = (r.get(c) or "").strip()
                if not raw:
                    continue
                vals[c] = int(raw) if c in _INT_KEYS else float(raw)
            rid = r.get("run_id") or st.run_id
            if not st.run_id:
                st.run_id = rid
            st.ticks.append(Tick(
                run_id=rid, tick_idx=int(r["tick_idx"]),
                t_tick_ns=int(r["t_tick_ns"]), t_recv_ns=int(r["t_recv_ns"] or 0),
                reason=r["reason"], accepted=_as_bool(r["accepted"]),
                cascaded=_as_bool(r["cascaded"]), values=vals))
            if r["reason"] == REASON_UNKNOWN:
                st.unknown_texts[f"(ticks.csv 行 {i})"] = 1
    return st


def _as_bool(text: str) -> bool:
    return str(text).strip().lower() in ("true", "1")


# ---------------------------------------------------------------------------
# CLI (疎通確認用)
# ---------------------------------------------------------------------------
def _print_summary(st: TickStream, s: dict) -> None:
    print(f"{st.run_id or '(run_id なし)'}: ticks {s['n_ticks']:,} / "
          f"採択 {s['n_accepted']:,} "
          f"({(s['accept_rate'] or 0) * 100:.2f}%)   {st.topic}")

    print("\n棄却理由 (最初に落ちたゲート。独立な棄却率ではない)")
    for reason, n in s["reason_histogram"].items():
        frac = n / s["n_ticks"] * 100 if s["n_ticks"] else 0.0
        print(f"  {reason:<32} {n:>7,}  {frac:5.2f}%")

    c = s["cascade"]
    if c["n_time_diff_too_large"]:
        print(f"\nTimeDifferenceTooLarge {c['n_time_diff_too_large']:,} 件のうち "
              f"{c['n_cascaded']:,} 件 ({(c['frac'] or 0) * 100:.1f}%) は直前の棄却の"
              "二次的な結果")

    print("\n実測抽出したゲート閾値 ({:.3f} 丸め。未観測は -)")
    for p, v in s["observed_gates"].items():
        print(f"  {p:<34} {'-' if v is None else format(v, '.3f')}")
    for cf in s["gate_conflicts"]:
        print(f"  ! {cf['param']} に複数の値: {cf['values']}  ({cf['reasons']})")

    t = s["tick_timing"]
    if t["dt_median_s"] is not None:
        print(f"\nタイマ: 間隔 中央値 {t['dt_median_s']:.6f} s "
              f"(min {t['dt_min_s']:.6f} / max {t['dt_max_s']:.6f}) "
              f"落ち {t['n_dt_over_1_5x']} 回 / 全長 {t['span_s']:.1f} s")
        if t["recv_lag_max_ms"] is not None:
            print(f"        記録遅れ max {t['recv_lag_max_ms']:.1f} ms")

    k = s["kf_trend"]
    if k["n"]:
        print(f"KF: sf {k['sf_first']:.9f} -> {k['sf_last']:.9f} "
              f"(min {k['sf_min']:.9f} / max {k['sf_max']:.9f})"
              + (f"  std {k['std_last']:.6f}" if k["std_last"] is not None else ""))

    e = s["environment_ids"]
    print(f"environment_id: 採択 {e['accepted']} / 棄却 {e['rejected']}   "
          f"フラグ推定 {s['flags_implied']}")
    if s["ndt_stability_no_sample"]:
        print(f"! 窓に NDT 補正が 1 件も無かったティック {s['ndt_stability_no_sample']:,} 件")
    for w in s["warnings"]:
        print(f"! {w}", file=sys.stderr)
    for u in s["unknown"]["samples"]:
        print(f"  読めなかった文言: {u!r}", file=sys.stderr)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="debug_info パーサの疎通確認 (ticks.csv 出力・ゲート閾値の実測抽出)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--bag", help="bag ディレクトリ / .db3 (要 ROS 不要の cdr 読み)")
    src.add_argument("--ticks", type=Path, help="既存の ticks.csv(.gz) を読み直す")
    ap.add_argument("--run-id", default="")
    ap.add_argument("-o", "--output", type=Path, default=None,
                    help="ticks.csv.gz を書く出力ディレクトリ")
    ap.add_argument("--no-gzip", dest="gzip", action="store_false", help="gzip しない")
    ap.add_argument("--node-params", type=Path, default=None,
                    help="speed_scale_estimator.yaml と実測閾値を突合する")
    ap.add_argument("--json", action="store_true", help="summary を JSON で出す")
    ap.add_argument("--topic-debug-info", default=None, help="トピック名を差し替える")
    args = ap.parse_args(argv)

    if args.ticks:
        st = read_ticks_csv(args.ticks, run_id=args.run_id or None)
    else:
        from sfagg import bagio  # noqa: PLC0415  ROS 依存を CLI のときだけ引き込む

        bag = bagio.open_run(args.bag)
        topic = args.topic_debug_info or bagio.DEFAULT_TOPICS["debug_info"]
        if not bag.has(topic):
            print(f"! {topic} が bag に無い (debug_info は任意トピックなので"
                  "これ自体は異常ではない)", file=sys.stderr)
            return 1
        st = parse_stream(bag.read(topic, "debug_info"),
                          run_id=args.run_id or bagio.default_run_id(bag.paths))

    s = st.summary()
    if args.node_params:
        s["gate_comparison"] = compare_gates(
            s["observed_gates"], node_params_from_yaml(args.node_params))

    if args.json:
        print(json.dumps(s, ensure_ascii=False, indent=2))
    else:
        _print_summary(st, s)
        if "gate_comparison" in s:
            print(f"\nyaml との突合 ({args.node_params})")
            for p, r in s["gate_comparison"]["params"].items():
                mark = {"ok": "  ", "mismatch": "! ", "unobserved": "  ",
                        "unexpected": "! "}[r["status"]]
                print(f"  {mark}{p:<34} 実測 {r['observed']} / yaml {r['expected']}"
                      f"  {r['status']}")

    if args.output:
        args.output.mkdir(parents=True, exist_ok=True)
        name = f"{st.run_id or 'ticks'}.ticks.csv" + (".gz" if args.gzip else "")
        path = args.output / name
        n = write_ticks_csv(path, st.ticks, gzip_out=args.gzip)
        print(f"\n  {path}  ({n:,} 行, {path.stat().st_size / 1e6:.2f} MB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
