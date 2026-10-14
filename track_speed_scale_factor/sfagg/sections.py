#!/usr/bin/env python3
"""sfagg.sections — 測定区間の定義・幾何・通過切り出し (実装 #2)。

設計: speed_scale_estimator_offline_aggregation.md §「区間通過の切り出し」

このモジュールの責務は **区間の幾何と窓の確定まで**。
観測量 (D_arc / D_wheel / x̂) と QC 指標は observable.py (#3)、走行採否は Stage 2 の仕事で、
ここには置かない。ここが出すのは「どの pose がどの区間のどの通過に属し、
窓の両端がいつ・どこか」だけ。

3 つの由来を 1 つにまとめたもの:

    score_sf_measurement_sections.py::load_sections / assign_cells   (Stage B 旧・セル採点)
    rescore_sf_sections_arc.py::load_sections / project_to_polyline
                              / extract_pass の窓確定部                (実装 #0)

同じ幾何が 3 か所にあると、窓の定義が実装ごとに揺れて区間別内訳の読みが壊れる
(設計が「境界の定義を凍結して sections.yaml の meta に記録」としている理由)。
`score_sf_measurement_sections.py` が本モジュールに載せ替えても標準出力が
**バイト一致**することを `test_score_sections_regression.py` で確認している。

窓とクランプ除去は別物であることに注意 (実装 #0 で 1 個のパラメータから分離した):

    boundary_eps_m : 観測量の窓を s=0 / s=L で切るときの逃げ幅。ポリライン端では投影が
                     クランプされて s が 0 / total に張り付く平坦域ができるため、
                     ちょうど 0 では横切り時刻が一意に決まらない。実質 s=0/L の補間。
                     1.0 m にすると窓が短くなり加重SE が 0.0072% -> 0.0081% に悪化する。
    clamp_trim_m   : 横位置・ヘディングの **QC から** クランプ試料を外す幅。こちらを省くと
                     横位置レンジが 0.3 m -> 7.7 m に化ける (V5 はこの実装忘れの検出器)。

CLI:
    python3 -m sfagg.sections <sections.yaml>              # 区間一覧・重み・fingerprint
    python3 -m sfagg.sections <sections.yaml> --meta       # aggregation / environment 凍結ブロック
    python3 -m sfagg.sections <sections.yaml> --bag <bag>  # 実 bag で通過を切り出して確認
    python3 test_sfagg_sections.py                         # 自己テスト (ROS も実 bag も不要)
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Mapping, Optional, Sequence

import numpy as np


class SectionError(RuntimeError):
    """区間定義が壊れている / 前提を満たしていない。"""


# ---------------------------------------------------------------------------
# 集計条件 (sections.yaml meta.aggregation の凍結ブロック)
# ---------------------------------------------------------------------------
# 設計 §「走行代表値」の meta.aggregation。キー順もそのまま出力に使う。
DEFAULT_AGGREGATION: dict = {
    "observable": "arc_length_ratio",
    "boundary": "interpolated_at_s0_and_sL",
    "lateral_gate_m": 8.0,
    "max_dheading_deg": 60.0,
    "boundary_eps_m": 0.5,
    "clamp_trim_m": 1.0,
    "min_coverage": 0.98,
    "min_speed": 6.0,
    "max_wz": 0.05,
    "max_lat_range_m": 3.0,
    # B8b (#3 後半)。区間中心線からの横オフセット中央値の絶対値の上限。
    # 車線幅 3.5 m の半分。実測の谷は在レーン <= 1.03 m / 隣車線 >= 2.37 m。
    # B8 (レンジ) は「区間内でまっすぐ走ったか」しか見ないので、隣車線を一貫して
    # 3 m ずれて走った走行が通ってしまう。B8b はそれを止める。
    "max_lat_offset_m": 1.75,
    "weights": "length",
}

# ゲートで落ちた pose をどこまで跨いで 1 通過とみなすか [pose 配列のインデックス差]。
# 実装 #0 の `np.diff(idx) > 3` と同じ値で、**落ちた pose 2 個までは繋ぐ**
# (インデックス差 3 = 間に 2 個)。10 Hz なので 0.2 s 相当。
#
# ここが見ているのは「ゲートで落ちた pose」であって「publish されなかった pose」ではない。
# 欠測は配列にインデックスの穴を作らないので、この値では検出できない。
# 欠測は時間領域の `PassWindow.pose_gap_max_s` (= 設計 passes.csv の `pose_gap_max_s`) 側で見る。
DEFAULT_MAX_GAP_SAMPLES = 3

# P2 (走行採否) の欠測ゲート [s]。**時間領域**の欠測を見る。
#
# 設計 §「P2 判定」は `coverage` / `contiguous` / `env` / `ndt` / `v_min` の 5 本と
# 経路の 2 本しか列挙していないが、V8① / V8② はどちらも時間領域の欠測の話で、
# `contiguous` (pose 配列のインデックス差) では検出できない (実装 #2 の
# 「`contiguous` は欠測を検出しない」)。そのため #6 でチャンネルごとの上限を足した。
#
# 値は実測に対する余裕から決めた (実 bag 2 走行 18 パス):
#   pose  実測 0.1000 s (10 Hz の公称ちょうど。落ちが 1 つも無い) → 0.5 s = 5 周期。
#         ノードの `max_pose_lag` 実測値 0.500 と同じ値でもある
#   vel   実測 0.0198〜0.0262 s → 0.2 s (実測最大の約 8 倍)
#   imu   実測 0.0150〜0.0250 s → 0.2 s (同)
#
# チャンネルが丸ごと無い / 1 サンプルしかない場合、Stage 1 の `_gap_max_s` は nan を返す。
# **nan は不合格**として扱う (「測れなかった」を「合格」に丸めない。`pathqc.path_gates`
# が `wz_abs_max` の nan を通さないのと同じ理由)。
DEFAULT_MAX_POSE_GAP_S = 0.5
DEFAULT_MAX_VEL_GAP_S = 0.2
DEFAULT_MAX_IMU_GAP_S = 0.2

# 1 通過の塊の中に許す **時間** の空き [s] (実装 #14)。
#
# `max_gap_samples` は pose 配列の **インデックス差**しか見ないので、
# 「publish されなかった (= 配列に行が無い)」欠測を跨いでも塊が切れない。
# 分割 bag を飛び飛びに結合した走行では、**2 回の通過がインデックス上は隣り合い、
# 1 本の塊に化ける** —— 入口が 1 回目・出口が 2 回目の偽窓ができ、
# coverage は 1.0 近くになる。`max_pose_gap_s` が P2 で弾くので誤った x̂ が
# 台帳に載ることは無いが、**本物の通過が偽窓に置き換わって消える**
# (`sfagg.campaign.session_requests` の注記。bbox で分割を間引くと常態化する)。
#
# 値は `DEFAULT_MAX_POSE_GAP_S` と同じにしてある。塊の中に P2 が許さない欠測を
# 入れない、という対応関係にしておくと「塊が切れたのに P2 で落ちる」も
# 「塊が繋がったのに P2 で落ちる」も起きない。10 Hz なので 5 周期ぶん。
# 0 以下にすると無効 (実装 #0 の挙動に戻る)。
DEFAULT_MAX_BLOCK_GAP_S = 0.5


@dataclass(frozen=True)
class AggregationParams:
    """`meta.aggregation` の型つき表現。

    CLI から上書きできるが、上書きしたら記録を残すのが設計の約束
    (「CLI 上書きは記録を残したうえでのみ許す」)。`diff()` がその材料。
    """

    observable: str = DEFAULT_AGGREGATION["observable"]
    boundary: str = DEFAULT_AGGREGATION["boundary"]
    lateral_gate_m: float = DEFAULT_AGGREGATION["lateral_gate_m"]
    max_dheading_deg: float = DEFAULT_AGGREGATION["max_dheading_deg"]
    boundary_eps_m: float = DEFAULT_AGGREGATION["boundary_eps_m"]
    clamp_trim_m: float = DEFAULT_AGGREGATION["clamp_trim_m"]
    min_coverage: float = DEFAULT_AGGREGATION["min_coverage"]
    min_speed: float = DEFAULT_AGGREGATION["min_speed"]
    max_wz: float = DEFAULT_AGGREGATION["max_wz"]
    max_lat_range_m: float = DEFAULT_AGGREGATION["max_lat_range_m"]
    max_lat_offset_m: float = DEFAULT_AGGREGATION["max_lat_offset_m"]
    weights: str = DEFAULT_AGGREGATION["weights"]
    max_gap_samples: int = DEFAULT_MAX_GAP_SAMPLES
    # 実装 #14: 塊の中に許す時間の空き [s]。`max_gap_samples` と対で、こちらが
    # 「配列に行が無い」欠測を見る。**窓の切り方を変えるので WINDOW_KEYS (= fatal)**。
    max_block_gap_s: float = DEFAULT_MAX_BLOCK_GAP_S
    max_pose_gap_s: float = DEFAULT_MAX_POSE_GAP_S
    max_vel_gap_s: float = DEFAULT_MAX_VEL_GAP_S
    max_imu_gap_s: float = DEFAULT_MAX_IMU_GAP_S

    # δ [ms]: pose に対する `velocity_status` の stamp オフセット (Phase A)。
    # **観測量に当たるので WINDOW_KEYS に入れてある** = fatal。構成 (車両 + センサ) ごとの
    # 定数で、走行ごとには決まらない。**既定値は置かない** — 測ってから sections.yaml に
    # 書くこと (`sf_delta_identity.py lag`)。None なら補正しない (恒等写像)。
    # 背景と適用範囲は `sfagg.observable` の「δ 補正」節。
    delta_ms: Optional[float] = None

    # δ の当て方 (Phase C-ex §3.2 / §9-1)。回帰推定量 `x_hat_regress_*` の傾きに δ が与える
    # バイアスは δ × 「車輪速 v を車輪距離 W で回帰した勾配」(`dv_over_D_reg`)。
    #   regress_slope  その勾配を使う (既定)。速度が区間内で折り返す窓でも正しい
    #   endpoint       区間端 2 点の速度差 Δv/D を使う (Phase A 〜 2026-09-16 の流儀)。
    #                  速度が単調に変わる窓では regress_slope とほぼ一致するが、V 字では
    #                  過小補正になる (0721_151355 で −0.059%)。旧 passes.csv の再現用
    # 観測量の値そのものを動かすので WINDOW_KEYS (= fatal)。
    delta_model: str = "regress_slope"

    def __post_init__(self) -> None:
        if self.delta_model not in DELTA_MODELS:
            raise ValueError(f"delta_model は {DELTA_MODELS} のどれか: {self.delta_model!r}")

    @property
    def max_dheading_rad(self) -> float:
        return math.radians(self.max_dheading_deg)

    @classmethod
    def from_meta(cls, meta: Mapping, **overrides) -> "AggregationParams":
        """`sections.yaml` の meta 全体 (または meta.aggregation) から作る。

        `aggregation` が無い古い yaml は既定値で作る。**警告は呼び出し側の責務**
        (bagio が policy を持たないのと同じ理由: 「無ければ棄却」は Stage 2 の判断)。
        """
        block = meta.get("aggregation", meta) if isinstance(meta, Mapping) else {}
        if not isinstance(block, Mapping):
            block = {}
        known = {f for f in cls.__dataclass_fields__}
        kw = {k: v for k, v in block.items() if k in known}
        kw.update({k: v for k, v in overrides.items() if v is not None})
        return cls(**kw)

    def as_meta(self) -> dict:
        """`meta.aggregation` に書き戻す形。設計のキー順を保つ。

        `max_gap_samples` と欠測ゲート 3 本は設計の凍結ブロックに無いキーなので、
        既定から動いたときだけ出す (既存 yaml と差分が出ないようにするため)。
        """
        out = {k: getattr(self, k) for k in DEFAULT_AGGREGATION}
        for k, default in _EXTRA_KEY_DEFAULTS.items():
            if getattr(self, k) != default:
                out[k] = getattr(self, k)
        return out

    def diff(self, other: "AggregationParams") -> list[tuple[str, object, object]]:
        """食い違ったキーを返す。空でなければ fingerprint の材料 (設計 §構成の同一性チェック)。"""
        out = []
        for k in self.__dataclass_fields__:
            a, b = getattr(self, k), getattr(other, k)
            if a != b:
                out.append((k, a, b))
        return out


# `as_meta()` が「既定から動いたときだけ」出すキー (設計の凍結ブロックに無いもの)。
_EXTRA_KEY_DEFAULTS: dict = {
    "max_gap_samples": DEFAULT_MAX_GAP_SAMPLES,
    "max_block_gap_s": DEFAULT_MAX_BLOCK_GAP_S,
    "max_pose_gap_s": DEFAULT_MAX_POSE_GAP_S,
    "max_vel_gap_s": DEFAULT_MAX_VEL_GAP_S,
    "max_imu_gap_s": DEFAULT_MAX_IMU_GAP_S,
    # δ は未設定 (None) なら書かない。設定した構成の yaml にだけ現れる。
    "delta_ms": None,
    # δ の当て方。既定 (regress_slope) なら書かない。
    "delta_model": "regress_slope",
}

# `AggregationParams.delta_model` の取りうる値。先頭が既定。
DELTA_MODELS: tuple[str, ...] = ("regress_slope", "endpoint")

# `AggregationParams` の 19 キーを 2 群に分ける。**意味が違う**ので、Stage 1 の記録と
# 食い違ったときの重さも違う (実装 #7 の `sfagg.config` がこの分割で fatal / warn を決める)。
# `max_lat_offset_m` (B8b) は長くどちらにも入っておらず、`sfagg.config` の突合で
# 「窓の定義の差 = fatal」に落ちていた。Stage 1 は `path_gates` の結果を meta.json に
# 記録するだけで passes.csv は変わらないので、`max_lat_range_m` と同じ GATE 側
# (2026-09-17、Phase C 実施記録 §13: 1.75 → 2.5 m に変えたときに判明)。
#
#   WINDOW_KEYS  観測量そのものの定義。Stage 1 が passes.csv を作るときに使う。
#                食い違ったら **観測量が凍結条件で作られていない** = 再抽出しかない
#   GATE_KEYS    Stage 2 が走行採否に使う閾値。Stage 1 の出力には影響しないので、
#                sections.yaml (と CLI 上書き) を正として judge し直せる
#
# 実装 #6 まで `sfagg.aggregate` に置いていたが、`sfagg.config` も同じ分割を使うので
# `AggregationParams` の隣に移した (`aggregate` 側は別名で残してある)。
WINDOW_KEYS: tuple[str, ...] = (
    "observable", "boundary", "lateral_gate_m", "max_dheading_deg",
    "boundary_eps_m", "clamp_trim_m", "max_gap_samples", "weights",
    # 実装 #14: 塊の切り方を変える = 窓が変わる。
    "max_block_gap_s",
    # Phase A: δ は x̂ の値そのものを動かすので窓側 (食い違ったら再抽出)。
    "delta_ms",
    # Phase C-ex: δ の当て方も観測量の値を動かす (同上)。
    "delta_model")
GATE_KEYS: tuple[str, ...] = (
    "min_coverage", "min_speed", "max_wz", "max_lat_range_m", "max_lat_offset_m",
    "max_pose_gap_s", "max_vel_gap_s", "max_imu_gap_s")


# ---------------------------------------------------------------------------
# ポリライン幾何
# ---------------------------------------------------------------------------
def polyline_arc(P: np.ndarray) -> np.ndarray:
    """先頭からの累積弧長 (xy 平面)。`P` は (N,2) でも (N,3) でもよい。"""
    xy = np.asarray(P, dtype=float)[:, :2]
    if len(xy) < 2:
        return np.zeros(len(xy))
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]


def project_to_polyline(xy: np.ndarray, P: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """全点をポリラインに最近傍投影して (弧長 s, 符号つき横距離) を返す。

    `score_sf_measurement_sections.py:127 assign_cells()` と同じ幾何。
    符号は進行方向に対して **左が正** (法線 (-dy, dx))。区間の同一性検証
    (走行間の横位置差) に符号が要るのでここで付ける。

    長さ 0 のセグメントは距離 inf として除外する。旧 assign_cells が
    `L2 < 1e-9` で skip していたのと同じ扱いで、これが無いと 0 除算で
    nan が出て `argmin` がその nan を掴む。
    """
    xy = np.asarray(xy, dtype=float)
    P = np.asarray(P, dtype=float)[:, :2]
    if P.shape[0] < 2:
        raise SectionError(f"polyline の頂点が {P.shape[0]} 個しかない")
    if xy.size == 0:
        return np.empty(0), np.empty(0)

    seg = P[1:] - P[:-1]
    sl = np.linalg.norm(seg, axis=1)
    ok = sl > 1e-9
    if not ok.any():
        raise SectionError("polyline の全セグメントが長さ 0")
    sl_safe = np.where(ok, sl, 1.0)
    cum = np.r_[0.0, np.cumsum(sl)]

    t = np.clip(((xy[:, None, :] - P[None, :-1, :]) * seg[None]).sum(-1) / (sl_safe**2)[None],
                0.0, 1.0)
    proj = P[None, :-1, :] + t[..., None] * seg[None]
    dist = np.linalg.norm(xy[:, None, :] - proj, axis=-1)
    dist[:, ~ok] = np.inf
    k = np.argmin(dist, axis=1)
    i = np.arange(len(xy))
    nrm = np.stack([-seg[:, 1], seg[:, 0]], axis=1) / sl_safe[:, None]
    sgn = np.sign(((xy - proj[i, k]) * nrm[k]).sum(1))
    sgn[sgn == 0] = 1.0
    return cum[k] + t[i, k] * sl[k], dist[i, k] * sgn


def heading_of_track(xy: np.ndarray) -> np.ndarray:
    """点列の進行方向 [rad]。`np.gradient` の中心差分 (両端は片側差分)。

    実装 #0 と同じ作り方。pose 10 Hz の差分なので旋回の細かい構造は出ないが、
    ここでの用途は「区間の向きと合っているか」の粗いゲートだけ
    (ノードのゲート再現に要る細かい ω_z は IMU 側)。
    """
    xy = np.asarray(xy, dtype=float)
    if len(xy) < 2:
        return np.zeros(len(xy))
    d = np.gradient(xy, axis=0)
    return np.arctan2(d[:, 1], d[:, 0])


def wrap_to_pi(a: np.ndarray | float) -> np.ndarray | float:
    """(-pi, pi] に畳む。"""
    return np.arctan2(np.sin(a), np.cos(a))


# ---------------------------------------------------------------------------
# 区間ごとの横位置補正 (Phase C-ex §5 / §9-2、2026-09-16)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class LateralCorrection:
    """区間 x̂ の横位置依存を run 単位で引き戻す一次式。

        x̂_latcorr = x̂ − slope_per_m · (lat_off_med_m − lat_ref_m)

    NE `sf_101` で乾いた走行 30 本に日固定効果つき OLS を当てると +0.116 %/m (3.6σ) の
    正の勾配が 5 日すべてで出る (C-ex §5 / §10.4)。区間固有 (SW の 2 区間には無い) なので
    **区間エントリ** に置く。値は当てはめで決めた **凍結値** で、走行ごとに再推定しない。

    `x_hat_run` は動かさない —— 別列 `x_hat_run_latcorr` として併記する (C-ex §9-2
    「列を追加し σ_run と日間差を再計算する」)。したがって `config_fingerprint` の材料には
    入れず、Stage 3 が latcorr 列を使うときに `SectionSet.lateral_correction_spec()` の
    一致を **別途** 要求する (`sf_sigma_run.py --lat-corrected`)。

    `lat_ref_m` の既定 0 は区間ポリライン (lanelet 中心線) 上。Δ = x̄_cur − x̂_base も
    σ_run も基準の取り方に依らない (定数シフト) ので、ベースライン群の構成に依存しない
    0 を採る。絶対値は slope · lat̄ だけ動く (07-23 群で −0.009%)。
    """

    slope_per_m: float                  # [1/m]。+0.116 %/m なら 0.00116
    lat_ref_m: float = 0.0              # [m]。左が正 (`project_to_polyline` の符号)
    source: str = ""                    # どの走行群から当てはめたか (記録のみ)

    def __post_init__(self) -> None:
        if not (math.isfinite(self.slope_per_m) and math.isfinite(self.lat_ref_m)):
            raise ValueError(f"lateral_correction の値が有限でない: {self!r}")

    def apply(self, x_hat: float, lat_off_med_m: float) -> float:
        return float(x_hat) - self.slope_per_m * (float(lat_off_med_m) - self.lat_ref_m)

    def as_meta(self) -> dict:
        out = {"slope_per_m": self.slope_per_m, "lat_ref_m": self.lat_ref_m}
        if self.source:
            out["source"] = self.source
        return out

    @classmethod
    def from_entry(cls, v) -> Optional["LateralCorrection"]:
        if v is None:
            return None
        if not isinstance(v, Mapping) or "slope_per_m" not in v:
            raise SectionError(f"lateral_correction は {{slope_per_m, lat_ref_m?, source?}} の辞書: {v!r}")
        try:
            return cls(slope_per_m=float(v["slope_per_m"]),
                       lat_ref_m=float(v.get("lat_ref_m", 0.0)),
                       source=str(v.get("source") or ""))
        except (TypeError, ValueError) as e:
            raise SectionError(f"lateral_correction が不正: {v!r} ({e})") from e


# ---------------------------------------------------------------------------
# 区間
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Section:
    """1 測定区間。`sections.yaml` の 1 エントリに対応する。"""

    section_id: str
    lanelet_ids: list[str]
    heading_rad: float
    length_m: float                  # yaml の宣言長 (重みはこれで決まる)
    polyline: np.ndarray             # (N,3) 想定。frame は local (PCD / sf_map.csv と同一系)
    arc: np.ndarray                  # (N,) 先頭からの累積弧長
    stage_a: dict = field(default_factory=dict)
    stage_b: dict = field(default_factory=dict)
    paired_with: Optional[str] = None
    # 横位置補正 (Phase C-ex §9-2)。無い区間は None = 補正しない。**幾何ではない**ので
    # `geometry_key()` には入れない (fingerprint を割らない。Stage 3 が spec の一致を別途見る)。
    lateral_correction: Optional[LateralCorrection] = None
    entry: dict = field(default_factory=dict)   # 元の yaml エントリ (書き戻し用)

    # -- 旧実装との名前互換 (score_sf_... は .length / .heading を使っていた) --
    @property
    def length(self) -> float:
        return self.length_m

    @property
    def heading(self) -> float:
        return self.heading_rad

    @property
    def xy(self) -> np.ndarray:
        return self.polyline[:, :2]

    @property
    def total_m(self) -> float:
        """ポリラインの実弧長。`length_m` (宣言長) とは別物。

        窓の切り出しは総じてこちらを使う。sample_step 5 m の再サンプルなので
        両者は普通ほぼ一致するが、一致を仮定しない。
        """
        return float(self.arc[-1]) if len(self.arc) else 0.0

    @property
    def n_vertices(self) -> int:
        return int(len(self.polyline))

    def project(self, xy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        return project_to_polyline(xy, self.polyline)

    def geometry_key(self) -> str:
        """幾何の正規形。`SectionSet.geometry_sha256` の材料。

        座標は yaml の書式 (小数第 3 位) を超えない精度に丸めてから文字列化する。
        float の repr をそのまま混ぜると読み書きの往復で値が動きうるため。
        """
        pts = ";".join(",".join(f"{v:.6f}" for v in row) for row in self.polyline)
        return f"{self.section_id}|{self.length_m:.6f}|{self.heading_rad:.6f}|{pts}"


def _as_optional_str(v) -> Optional[str]:
    """yaml の `null` が文字列 "null" で入っている古い書式を吸収する。"""
    if v is None or v == "null" or v == "":
        return None
    return str(v)


def parse_section(entry: Mapping) -> Section:
    P = np.asarray(entry["polyline"], dtype=float)
    if P.ndim != 2 or P.shape[0] < 2 or P.shape[1] < 2:
        raise SectionError(f"{entry.get('section_id')}: polyline の形が (N>=2, >=2) でない: {P.shape}")
    return Section(
        section_id=str(entry["section_id"]),
        lanelet_ids=[str(x) for x in entry.get("lanelet_ids") or []],
        heading_rad=float(entry["heading_rad"]),
        length_m=float(entry["length_m"]),
        polyline=P,
        arc=polyline_arc(P),
        stage_a=dict(entry.get("stage_a") or {}),
        stage_b=dict(entry.get("stage_b") or entry.get("stage_b_arc") or {}),
        paired_with=_as_optional_str(entry.get("paired_with")),
        lateral_correction=LateralCorrection.from_entry(entry.get("lateral_correction")),
        entry=dict(entry),
    )


@dataclass
class SectionSet:
    """`sections.yaml` 1 本分。区間の集合そのものが集計の単位になる。"""

    sections: list[Section]
    doc: dict
    path: Optional[Path] = None
    file_sha256: str = ""

    # -- 集合としての振る舞い ------------------------------------------
    def __len__(self) -> int:
        return len(self.sections)

    def __iter__(self):
        return iter(self.sections)

    def __getitem__(self, key) -> Section:
        if isinstance(key, str):
            for s in self.sections:
                if s.section_id == key:
                    return s
            raise KeyError(key)
        return self.sections[key]

    @property
    def meta(self) -> dict:
        return self.doc.get("meta") or {}

    @property
    def ids(self) -> list[str]:
        return [s.section_id for s in self.sections]

    @property
    def total_length_m(self) -> float:
        return float(sum(s.length_m for s in self.sections))

    @property
    def aggregation(self) -> AggregationParams:
        return AggregationParams.from_meta(self.meta)

    @property
    def environment_meta(self) -> dict:
        """`meta.environment`。`sfenv.EnvParam.from_sections_meta()` に渡す。"""
        return dict(self.meta.get("environment") or {})

    def weights(self) -> dict[str, float]:
        """`w_s = L_s / ΣL`。**走行に依らない固定重み**。

        設計 §「走行代表値」: 重みを走行ごとのサンプル数にすると、区間集合が固定でも
        重みが動いてカバレッジバイアスの縮小版が復活する。
        """
        total = self.total_length_m
        if total <= 0:
            raise SectionError("区間の総長が 0")
        return {s.section_id: s.length_m / total for s in self.sections}

    def lateral_corrections(self) -> dict[str, Optional[LateralCorrection]]:
        """区間 id → 横位置補正 (無い区間は None)。"""
        return {s.section_id: s.lateral_correction for s in self.sections}

    def lateral_correction_spec(self) -> dict:
        """補正の定義を run.json / baseline.json に残す形 (**補正のある区間だけ**)。

        空の辞書 = この区間集合に横位置補正は無い。Stage 3 は latcorr 列を足し合わせる前に
        この辞書が走行間・ベースラインと一致していることを要求する。
        """
        return {s.section_id: s.lateral_correction.as_meta()
                for s in self.sections if s.lateral_correction is not None}

    # -- 同一性 --------------------------------------------------------
    @property
    def weights_sha256(self) -> str:
        """長さ重みの hash。`config_fingerprint` の fatal 材料 (実装 #7)。

        `geometry_sha256` があれば重みは決まるので情報としては冗長だが、
        **重みの取り違えは x̂_run を静かに壊す**ので独立した検出器を置いておく
        (サンプル数重みへの退行は `geometry_sha256` では見えない)。
        12 桁丸めは `_fmt_cell` と同じ流儀 (1e-17 のゴミで hash が動かないように)。
        """
        w = {k: round(v, 12) for k, v in self.weights().items()}
        return hashlib.sha256(
            json.dumps(w, sort_keys=True, separators=(",", ":")).encode()).hexdigest()

    @property
    def geometry_sha256(self) -> str:
        """**幾何だけ** のハッシュ。meta の注記を足しても動かない。

        設計の `sections_sha256` はファイル全体の sha256 (= `file_sha256`) で、
        これは fingerprint の fatal 材料だが「meta にコメントを 1 行足した」でも動く。
        両方を持つことで #7 が「幾何が変わった (fatal)」と「注記が増えた (非 fatal)」を
        区別できる。区間の並び順には依存させない (id でソートしてから連結する)。
        """
        keys = sorted(s.geometry_key() for s in self.sections)
        return hashlib.sha256("\n".join(keys).encode("utf-8")).hexdigest()

    def describe(self) -> dict:
        """meta.json / config_fingerprint の材料。"""
        return {
            "path": str(self.path) if self.path else None,
            "file_sha256": self.file_sha256,
            "geometry_sha256": self.geometry_sha256,
            "n_sections": len(self.sections),
            "total_length_m": round(self.total_length_m, 3),
            "section_ids": self.ids,
            "map_file": self.meta.get("map_file"),
            "map_sha256": self.meta.get("map_sha256"),
            "stage": self.meta.get("stage"),
            "sections_schema_version": self.meta.get("sections_schema_version"),
            "aggregation": self.aggregation.as_meta(),
            "lateral_correction": self.lateral_correction_spec(),
            "environment": self.environment_meta,
        }


def load_sections(path, aggregation: Optional[AggregationParams] = None) -> SectionSet:
    """`sections.yaml` を読む。

    戻り値は `SectionSet`。旧 2 実装が返していた `(list, meta)` / `(list, doc)` は
    `ss.sections` / `ss.meta` / `ss.doc` で取れる。
    """
    import yaml  # noqa: PLC0415  Stage 2/3 でも使うので必須依存だが、import は遅らせる

    p = Path(path)
    raw = p.read_bytes()
    doc = yaml.safe_load(raw.decode("utf-8"))
    if not isinstance(doc, Mapping):
        raise SectionError(f"{p}: yaml のトップレベルが辞書でない")
    entries = doc.get("sections") or []
    sections = [parse_section(e) for e in entries]

    seen = {}
    for s in sections:
        if s.section_id in seen:
            raise SectionError(f"{p}: section_id が重複している: {s.section_id}")
        seen[s.section_id] = s

    ss = SectionSet(sections=sections, doc=dict(doc), path=p,
                    file_sha256=hashlib.sha256(raw).hexdigest())
    if aggregation is not None:
        ss.doc.setdefault("meta", {})["aggregation"] = aggregation.as_meta()
    return ss


# ---------------------------------------------------------------------------
# 通過の切り出し
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class PassWindow:
    """区間 1 本 × 通過 1 回。**窓の定義まで** で、観測量はまだ持たない。

    `core` / `qc` は呼び出し側が渡した pose 配列へのインデックス。`s_along` / `lat_signed`
    / `dheading` は **全 pose 分** を持つ (trace.csv.gz が区間内の全 pose を出すため、
    窓の外も含めて後から切り直せるようにしておく)。
    """

    section_id: str
    found: bool
    reason: str = ""
    pass_idx: int = 0

    # 窓
    t_entry_ns: int = 0
    t_exit_ns: int = 0
    p_entry: np.ndarray = field(default_factory=lambda: np.zeros(2))
    p_exit: np.ndarray = field(default_factory=lambda: np.zeros(2))
    s_entry: float = float("nan")
    s_exit: float = float("nan")
    span_m: float = float("nan")
    coverage: float = 0.0
    contiguous: bool = False
    gap_samples_max: int = 0
    pose_gap_max_s: float = float("nan")

    # インデックス。block ⊇ core ⊇ qc
    #   block: 横方向・進行方向ゲートを通った連続塊 (窓を切る前)
    #   core : 窓 [s_lo, s_hi] の中にある pose。観測量 D_arc はこれ + 補間端点で作る
    #   qc   : core から端のクランプ試料を外したもの。横位置・ヘディング QC はこれで取る
    block: np.ndarray = field(default_factory=lambda: np.empty(0, dtype=int))
    core: np.ndarray = field(default_factory=lambda: np.empty(0, dtype=int))
    qc: np.ndarray = field(default_factory=lambda: np.empty(0, dtype=int))

    # 全 pose 分の投影
    s_along: np.ndarray = field(default_factory=lambda: np.empty(0))
    lat_signed: np.ndarray = field(default_factory=lambda: np.empty(0))
    dheading: np.ndarray = field(default_factory=lambda: np.empty(0))

    def __bool__(self) -> bool:
        return self.found

    @property
    def n_poses(self) -> int:
        return int(len(self.core))

    @property
    def duration_s(self) -> float:
        return (self.t_exit_ns - self.t_entry_ns) * 1e-9

    @property
    def n_qc_poses(self) -> int:
        return int(len(self.qc))

    def lat_range_m(self, idx: Optional[np.ndarray] = None) -> float:
        """横位置レンジ。既定は `qc` (= クランプ試料を外した部分)。B8 / P2 の入力。

        `idx=self.block` を渡すと「クランプ除去を忘れた場合」が取れる。
        V5 (実装忘れの検出器) はこの 2 つが桁で変わることを見る。
        """
        i = self.qc if idx is None else idx
        if len(i) == 0:
            return float("nan")
        v = self.lat_signed[i]
        return float(v.max() - v.min())

    def dheading_p95(self) -> float:
        if len(self.qc) == 0:
            return float("nan")
        return float(np.percentile(self.dheading[self.qc], 95))

    def summary(self) -> dict:
        """passes.csv の「窓」列。観測量列は observable.py (#3) が足す。"""
        return {
            "section_id": self.section_id,
            "pass_idx": self.pass_idx,
            "found": self.found,
            "reason": self.reason,
            "t_entry_ns": self.t_entry_ns,
            "t_exit_ns": self.t_exit_ns,
            "duration_s": self.duration_s,
            "n_poses": self.n_poses,
            "s_entry_m": self.s_entry,
            "s_exit_m": self.s_exit,
            "span_m": self.span_m,
            "coverage": self.coverage,
            "contiguous": self.contiguous,
            "gap_samples_max": self.gap_samples_max,
            "pose_gap_max_s": self.pose_gap_max_s,
            "lat_range_m": self.lat_range_m(),
            "dheading_p95": self.dheading_p95(),
        }


def _not_found(sec: Section, reason: str, s_along, lat_signed, dh) -> PassWindow:
    return PassWindow(section_id=sec.section_id, found=False, reason=reason,
                      s_along=s_along, lat_signed=lat_signed, dheading=dh)


def gated_blocks(gate: np.ndarray, max_gap_samples: int = DEFAULT_MAX_GAP_SAMPLES,
                 t_ns: Optional[np.ndarray] = None,
                 max_block_gap_s: float = DEFAULT_MAX_BLOCK_GAP_S) -> list[np.ndarray]:
    """ゲートを通った index を、`max_gap_samples` 以下の欠けは繋いで塊に分ける。

    塊は時刻昇順で返る。実装 #0 は最長の 1 塊だけを使っていたが、
    passes.csv が `pass_idx` を持つ以上、複数通過を返せる形にしておく。

    **実装 #14**: `t_ns` を渡すと、インデックスが隣り合っていても **時間が
    `max_block_gap_s` を超えて空いていれば塊を切る**。インデックス差だけでは
    「publish されなかった pose」(= 配列に行が無い欠測) を跨げてしまい、
    飛び飛びに結合した分割 bag で 2 通過が 1 本の偽窓に化ける
    (`DEFAULT_MAX_BLOCK_GAP_S` の注記)。`t_ns` を渡さなければ実装 #0 と同じ。
    """
    idx = np.where(np.asarray(gate))[0]
    if len(idx) == 0:
        return []
    cut = np.where(np.diff(idx) > max_gap_samples)[0] + 1
    if t_ns is not None and max_block_gap_s and max_block_gap_s > 0:
        t = np.asarray(t_ns, dtype=np.int64)[idx]
        # `>` にしてある。ちょうど `max_block_gap_s` の空きは P2 の
        # `max_pose_gap_s` 側も `<=` で通すので、両者の境界を揃える。
        gap = np.where(np.diff(t) > int(round(max_block_gap_s * 1e9)))[0] + 1
        cut = np.union1d(cut, gap).astype(np.int64)
    return [b for b in np.split(idx, cut) if len(b)]


def find_passes(sec: Section, t_ns: np.ndarray, xy: np.ndarray,
                params: Optional[AggregationParams] = None,
                min_block: int = 3) -> list[PassWindow]:
    """区間 `sec` の通過を **すべて** 切り出す。時刻昇順。

    `t_ns` は int64 の stamp (bagio.Channel.t_ns)、`xy` は (N,2)。
    通過が 1 つも成立しない場合は `found=False` の 1 件を返す
    (「切り出せなかった」も P2 の入力なので、空リストにはしない)。
    """
    params = params or AggregationParams()
    t_ns = np.asarray(t_ns)
    xy = np.asarray(xy, dtype=float)
    if len(xy) != len(t_ns):
        raise SectionError(f"t_ns ({len(t_ns)}) と xy ({len(xy)}) の長さが違う")

    s_along, lat_signed = project_to_polyline(xy, sec.polyline)
    dh = np.abs(wrap_to_pi(heading_of_track(xy) - sec.heading_rad))

    if len(xy) < min_block:
        return [_not_found(sec, "too_few_poses", s_along, lat_signed, dh)]

    gate = (np.abs(lat_signed) <= params.lateral_gate_m) & (dh <= params.max_dheading_rad)
    blocks = [g for g in gated_blocks(gate, params.max_gap_samples, t_ns,
                                      params.max_block_gap_s) if len(g) >= min_block]
    if not blocks:
        return [_not_found(sec, "no_gated_pose", s_along, lat_signed, dh)]

    out: list[PassWindow] = []
    for g in blocks:
        w = _window_from_block(sec, g, t_ns, xy, s_along, lat_signed, dh, params, min_block)
        if w.found:
            out.append(w)
    if not out:
        # 塊はあったが窓が確定しなかった。理由は最長の塊のものを代表として返す。
        g = max(blocks, key=len)
        return [_window_from_block(sec, g, t_ns, xy, s_along, lat_signed, dh, params, min_block)]

    out.sort(key=lambda w: w.t_entry_ns)
    return [replace(w, pass_idx=i) for i, w in enumerate(out)]


def extract_pass(sec: Section, t_ns: np.ndarray, xy: np.ndarray,
                 params: Optional[AggregationParams] = None,
                 min_block: int = 3) -> PassWindow:
    """区間 `sec` の通過を **最長の 1 本** だけ切り出す。

    実装 #0 (`rescore_sf_sections_arc.py::extract_pass` の窓確定部) と同じ挙動。
    V1 の実測値 (run1 0.997044 / run2 0.996818) はこの経路で出ている。
    """
    params = params or AggregationParams()
    t_ns = np.asarray(t_ns)
    xy = np.asarray(xy, dtype=float)
    if len(xy) != len(t_ns):
        raise SectionError(f"t_ns ({len(t_ns)}) と xy ({len(xy)}) の長さが違う")

    s_along, lat_signed = project_to_polyline(xy, sec.polyline)
    dh = np.abs(wrap_to_pi(heading_of_track(xy) - sec.heading_rad))

    gate = (np.abs(lat_signed) <= params.lateral_gate_m) & (dh <= params.max_dheading_rad)
    if int(gate.sum()) < min_block:
        return _not_found(sec, "no_gated_pose", s_along, lat_signed, dh)
    blocks = gated_blocks(gate, params.max_gap_samples, t_ns, params.max_block_gap_s)
    g = max(blocks, key=len)
    if len(g) < min_block:
        return _not_found(sec, "pass_too_short", s_along, lat_signed, dh)
    return _window_from_block(sec, g, t_ns, xy, s_along, lat_signed, dh, params, min_block)


def _window_from_block(sec: Section, g: np.ndarray, t_ns: np.ndarray, xy: np.ndarray,
                       s_along: np.ndarray, lat_signed: np.ndarray, dh: np.ndarray,
                       params: AggregationParams, min_block: int) -> PassWindow:
    """1 塊から窓 `[t_entry, t_exit]` を確定する (設計 §「区間通過の切り出し」手順 3)。

    ポリライン端は投影がクランプされて s が 0 / total に張り付くので、
    s = eps と s = total - eps を横切る時刻・位置を pose 列の線形補間で求める。
    """
    eps = params.boundary_eps_m
    s_lo, s_hi = eps, sec.total_m - eps
    if s_hi <= s_lo:
        raise SectionError(f"{sec.section_id}: boundary_eps_m {eps} が区間長 "
                           f"{sec.total_m:.1f} m に対して大きすぎる")
    sg = s_along[g]

    inside = np.where((sg > s_lo) & (sg < s_hi))[0]
    if len(inside) < min_block:
        return _not_found(sec, "no_pose_inside_boundary", s_along, lat_signed, dh)
    ka, kb = int(inside[0]), int(inside[-1])

    def cross(k_in: int, k_out: int, target: float):
        """g[k_out] -> g[k_in] の間で s=target を横切る時刻・位置を線形補間する。

        補間の重みが [0,1] を外れるのは s が単調でない (蛇行・停止) ときで、
        そのときは内挿せず内側の pose をそのまま端点にする。
        """
        i_in, i_out = int(g[k_in]), int(g[k_out])
        s_in, s_out = s_along[i_in], s_along[i_out]
        if s_in == s_out:
            return float(t_ns[i_in]), xy[i_in]
        w = (target - s_out) / (s_in - s_out)
        if not (0.0 <= w <= 1.0):
            return float(t_ns[i_in]), xy[i_in]
        return (float(t_ns[i_out] + w * (t_ns[i_in] - t_ns[i_out])),
                xy[i_out] + w * (xy[i_in] - xy[i_out]))

    if ka > 0:
        t_entry, p_entry = cross(ka, ka - 1, s_lo)
        s_entry = s_lo
    else:
        t_entry, p_entry = float(t_ns[int(g[ka])]), xy[int(g[ka])]
        s_entry = float(sg[ka])
    if kb < len(g) - 1:
        t_exit, p_exit = cross(kb, kb + 1, s_hi)
        s_exit = s_hi
    else:
        t_exit, p_exit = float(t_ns[int(g[kb])]), xy[int(g[kb])]
        s_exit = float(sg[kb])

    span_m = s_exit - s_entry
    coverage = span_m / max(sec.total_m - 2 * eps, 1e-9)
    core = g[ka:kb + 1].astype(int)

    # 横位置・ヘディングの QC はクランプ試料を外した部分だけで取る。
    # 外し忘れると横位置レンジが 0.3 m -> 7.7 m に化ける (V5 がこれの検出器)。
    ct = params.clamp_trim_m
    if ct > 0:
        qc = core[(s_along[core] > ct) & (s_along[core] < sec.total_m - ct)]
        if len(qc) < min_block:
            qc = core
    else:
        qc = core

    d = np.diff(core)
    gap_max = int(d.max()) if len(d) else 0
    tc = np.asarray(t_ns)[core]
    pose_gap = float(np.max(np.diff(tc)) * 1e-9) if len(tc) > 1 else float("nan")
    return PassWindow(
        section_id=sec.section_id,
        found=True,
        t_entry_ns=int(round(t_entry)),
        t_exit_ns=int(round(t_exit)),
        p_entry=np.asarray(p_entry, dtype=float),
        p_exit=np.asarray(p_exit, dtype=float),
        s_entry=float(s_entry),
        s_exit=float(s_exit),
        span_m=float(span_m),
        coverage=float(coverage),
        contiguous=bool(gap_max <= params.max_gap_samples) if len(d) else False,
        gap_samples_max=gap_max,
        pose_gap_max_s=pose_gap,
        block=np.asarray(g, dtype=int),
        core=core,
        qc=qc,
        s_along=s_along,
        lat_signed=lat_signed,
        dheading=dh,
    )


def pose_xy(channel) -> np.ndarray:
    """`bagio.Channel` (pose) から (N,2) の xy を作る小さな橋渡し。

    sections.py は bagio を import しない (幾何だけの層に保つ) ので、
    duck typing で `["x"]` / `["y"]` を引くだけにしてある。
    """
    return np.column_stack([np.asarray(channel["x"], dtype=float),
                            np.asarray(channel["y"], dtype=float)])


def extract_all(ss: SectionSet, t_ns: np.ndarray, xy: np.ndarray,
                params: Optional[AggregationParams] = None,
                all_passes: bool = False) -> dict[str, list[PassWindow]]:
    """全区間について通過を切り出す。既定は区間あたり最長 1 本 (実装 #0 と同じ)。"""
    params = params or ss.aggregation
    out: dict[str, list[PassWindow]] = {}
    for sec in ss:
        if all_passes:
            out[sec.section_id] = find_passes(sec, t_ns, xy, params)
        else:
            out[sec.section_id] = [extract_pass(sec, t_ns, xy, params)]
    return out


# ---------------------------------------------------------------------------
# 旧 score_sf_measurement_sections.py との互換 (セル採点用)
# ---------------------------------------------------------------------------
def assign_points(sec: Section, xy: np.ndarray, heading: np.ndarray,
                  lateral: float, max_dheading: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """横方向ゲート + 進行方向一致で点を区間に割り当てる。

    旧 `score_sf_measurement_sections.py::assign_cells()` の幾何そのもの。
    セル (sf_map.csv) にも pose にも使えるよう、DataFrame ではなく配列で受ける。

    戻り値は (採択マスク, 弧長 s, 符号なし横距離)。旧実装は符号を持っていなかったので、
    `out["lat"]` に入るのは絶対値のまま (バイト一致の回帰テストのため)。
    """
    s_along, lat_signed = project_to_polyline(xy, sec.polyline)
    dh = np.abs(wrap_to_pi(np.asarray(heading, dtype=float) - sec.heading_rad))
    lat_abs = np.abs(lat_signed)
    sel = (lat_abs <= lateral) & (dh <= max_dheading)
    return sel, s_along, lat_abs


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def _print_sections(ss: SectionSet) -> None:
    w = ss.weights()
    print(f"{len(ss)} 区間 / 合計 {ss.total_length_m:,.0f} m   "
          f"{ss.path.name if ss.path else ''}")
    print(f"  stage {ss.meta.get('stage')}  schema v{ss.meta.get('sections_schema_version')}  "
          f"map {ss.meta.get('map_file')} ({str(ss.meta.get('map_sha256'))[:16]}...)")
    print(f"  file_sha256     {ss.file_sha256}")
    print(f"  geometry_sha256 {ss.geometry_sha256}")
    print(f"\n{'id':>8} {'宣言長m':>8} {'polyline長m':>11} {'頂点':>5} {'重み':>7} "
          f"{'heading':>8} {'対':>8}  lanelets")
    for s in ss:
        print(f"{s.section_id:>8} {s.length_m:8.1f} {s.total_m:11.2f} {s.n_vertices:5d} "
              f"{w[s.section_id]:7.4f} {s.heading_rad:8.4f} "
              f"{(s.paired_with or '-'):>8}  {','.join(s.lanelet_ids[:3])}")


def _cmd_bag(ss: SectionSet, bag_arg: str, params: AggregationParams, all_passes: bool) -> int:
    from sfagg import bagio  # noqa: PLC0415  実 bag を触るときだけ ROS 系に触れる

    bag = bagio.open_run(bag_arg)
    run = bag.load()
    if not run.present("pose"):
        print("pose トピックが無いので通過を切り出せない (この走行は P2 で棄却される)")
        return 1
    ch = run.pose
    xy = pose_xy(ch)
    print(f"pose {len(ch):,} 件 / {ch.hz:.1f} Hz / gap_max {ch.gap_max_s:.3f} s\n")
    print(f"{'id':>8} {'pass':>4} {'poses':>6} {'秒':>7} {'span_m':>8} {'被覆':>6} "
          f"{'連続':>4} {'lat幅m':>8} {'dh95deg':>8}  理由")
    n_ok = 0
    for sec in ss:
        wins = find_passes(sec, ch.t_ns, xy, params) if all_passes \
            else [extract_pass(sec, ch.t_ns, xy, params)]
        for w in wins:
            if not w.found:
                print(f"{sec.section_id:>8} {'-':>4} {'-':>6} {'-':>7} {'-':>8} {'-':>6} "
                      f"{'-':>4} {'-':>8} {'-':>8}  {w.reason}")
                continue
            n_ok += 1
            print(f"{sec.section_id:>8} {w.pass_idx:4d} {w.n_poses:6d} {w.duration_s:7.2f} "
                  f"{w.span_m:8.2f} {w.coverage:6.3f} {str(w.contiguous):>4} "
                  f"{w.lat_range_m():8.3f} {math.degrees(w.dheading_p95()):8.2f}")
    print(f"\n通過が取れた区間 {n_ok} / {len(ss)}")
    return 0 if n_ok == len(ss) else 1


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="測定区間の定義・幾何・通過切り出し (sfagg.sections)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("sections", type=Path, help="sf_measurement_sections.yaml")
    ap.add_argument("--meta", action="store_true",
                    help="meta.json / config_fingerprint 用の describe() を JSON で出す")
    ap.add_argument("--bag", default=None, metavar="PATH",
                    help="実 bag で通過を切り出して確認する")
    ap.add_argument("--all-passes", action="store_true",
                    help="--bag のとき、最長 1 本ではなく全通過を出す")
    ap.add_argument("--boundary-eps", type=float, default=None,
                    help="meta.aggregation.boundary_eps_m の上書き [m]")
    ap.add_argument("--clamp-trim", type=float, default=None,
                    help="meta.aggregation.clamp_trim_m の上書き [m]")
    args = ap.parse_args(argv)

    ss = load_sections(args.sections)
    params = AggregationParams.from_meta(
        ss.meta, boundary_eps_m=args.boundary_eps, clamp_trim_m=args.clamp_trim)
    override = params.diff(ss.aggregation)
    if override:
        print("! meta.aggregation を CLI で上書きした (記録が要る): "
              + ", ".join(f"{k}: {b} -> {a}" for k, a, b in override), file=sys.stderr)

    if args.meta:
        print(json.dumps(ss.describe(), ensure_ascii=False, indent=2))
        return 0
    if args.bag:
        _print_sections(ss)
        print()
        return _cmd_bag(ss, args.bag, params, args.all_passes)
    _print_sections(ss)
    return 0


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    raise SystemExit(main())
