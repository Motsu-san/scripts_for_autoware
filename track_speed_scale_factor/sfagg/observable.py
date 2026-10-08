#!/usr/bin/env python3
"""sfagg.observable — 区間弧長比の観測量と QC 指標 (実装 #3)。

設計: speed_scale_estimator_offline_aggregation.md §「観測量の計算」

    x_hat_s = D_arc(区間 s の通過) / ∫ v_wheel dt        (同一の時間窓 [t_entry, t_exit])

    D_arc   = Σ |Δp|   境界補間した端点を含む pose 列の弧長     ← 端点推定量
    D_chord = |p_exit − p_entry|                                ← 副 (一致性チェック / V2)
    D_wheel = ∫ v_wheel dt   台形則 + 両端の線形内挿

**主の観測量は Phase A で回帰推定量に替わった** (doc §18.5 (1)):

    x_hat_s = OLS(切片あり) で Σ|Δp| の累積を車輪積分距離に回帰した傾き / δ 補正済み
            = 列 `x_hat_regress_arc`

端点推定量 (`x_hat_arc`) は**値を変えずに残してある** —— 旧観測量との対比と、
「窓の切り方を壊していない」ことの担保 (実 bag の V1 期待値がそのまま通ること) に使う。
背景と根拠は「回帰推定量」節と「δ 補正」節のコメントに書いた。

窓の確定 (ゲート -> 連続塊 -> s=eps / s=L-eps の線形補間) は `sfagg.sections` の仕事で、
このモジュールは **確定した窓に対して量を作るだけ**。走行採否 (P2) は Stage 2 の仕事なので
ここではゲートしない — 落とす判断をここに置くと、観測量が「落ちなかったもの」の統計に
なってしまい、棄却率そのものが監視できなくなる。

素形は `rescore_sf_sections_arc.py::extract_pass` の観測量部 (実装 #0)。V1 の実測値
(run1 0.997044 / run2 0.996818) はその経路で出ているので、**ここが素形と一致することが
V1 の合格条件**。`test_sfagg_observable_real.py` が実 bag で毎回確認する。

台形則は守ること (実装 #1 の申し送り):
    `/vehicle/status/velocity_status` の実体は ≒51 Hz × 2 通で、隣接 0.5 ms の重複ペアが
    全体の 50% を占める。台形則なら重複ペアは面積をほとんど足さないので無害だが、
    点サンプリングや「サンプル数で割る」形の推定量に変えると **2 倍ずれる**。
    `n_vel_samples` も「有効サンプル数」ではなくメッセージ数である点に注意。

CLI:
    python3 -m sfagg.observable <sections.yaml> --bag <bag> [--map <lanelet2_map.osm>]
    python3 test_sfagg_observable.py             # 自己テスト (ROS も実 bag も不要)
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional, Sequence

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from sfagg import sections as sfsec  # noqa: E402


class ObservableError(RuntimeError):
    """観測量が作れない (入力系列の形が違う など)。"""


# `speed_scale_estimator` の `AngularVelocityTooHigh` 閾値 [rad/s]。
# **ゲートには使わない** (直線区間でも 0〜4.8% のサンプルが超える)。超過率を QC として
# 記録するためだけの定数で、走行採否は 1 桁上の `AggregationParams.max_wz` (0.05) で見る。
NODE_WZ_GATE = 0.0105

# B3 の a_long を平均する弧長ビン幅 [m]。sf_map.csv のセルと同じ幅。
# 2 段集計 (0.3 s 差分 -> 弧長ビン平均 -> p90) の 2 段目で、これを省くと車輪速の
# 量子化 0.0102 m/s が 0.0102/0.3 = 0.034 m/s² の見かけの加速度として残り p90 が 1.8 倍に膨らむ。
DEFAULT_CELL_M = 24.8

# a_long の差分幅 [s]。ノードのティック窓と同じ。
DEFAULT_A_LONG_DT_S = 0.3


@dataclass(frozen=True)
class ObservableParams:
    """観測量まわりの定数。`meta.aggregation` の凍結ブロックには入らない診断用の値。

    窓とゲートの定義 (`AggregationParams`) と分けてあるのは、こちらを動かしても
    x̂ が変わらないため — 混ぜると `config_fingerprint` が QC の都合で動く。
    """

    cell_m: float = DEFAULT_CELL_M
    a_long_dt_s: float = DEFAULT_A_LONG_DT_S
    node_wz_gate: float = NODE_WZ_GATE

    def as_meta(self) -> dict:
        return {"cell_m": self.cell_m, "a_long_dt_s": self.a_long_dt_s,
                "node_wz_gate": self.node_wz_gate}


# ---------------------------------------------------------------------------
# 走行の生系列
# ---------------------------------------------------------------------------
@dataclass
class RunSignals:
    """観測量の計算に要る 4 系列 + env。`bagio.RunData` から作るが bagio には依存しない。

    `sfagg.sections` が幾何だけの層であるのと同じ理由で、ここも配列だけを見る層にしてある
    (合成データで自己テストを書けるようにするため)。時刻は全て int64 ns の **stamp**。
    """

    t_pose_ns: np.ndarray
    xy: np.ndarray                      # (N,2)
    z: np.ndarray
    yaw: np.ndarray                     # pose の quaternion 由来 (走行軌跡の差分ではない)
    pitch: np.ndarray
    t_vel_ns: np.ndarray
    v_wheel: np.ndarray
    t_imu_ns: np.ndarray = field(default_factory=lambda: np.empty(0, np.int64))
    wz: np.ndarray = field(default_factory=lambda: np.empty(0))
    t_ndt_ns: np.ndarray = field(default_factory=lambda: np.empty(0, np.int64))
    ndt_long: np.ndarray = field(default_factory=lambda: np.empty(0))
    ndt_lat: np.ndarray = field(default_factory=lambda: np.empty(0))
    env_id: Optional[np.ndarray] = None       # pose と同じ長さ。LL2 判定の結果
    allowed_environment_ids: tuple[int, ...] = (0,)

    def __post_init__(self) -> None:
        n = len(self.t_pose_ns)
        for name in ("xy", "z", "yaw", "pitch"):
            if len(getattr(self, name)) != n:
                raise ObservableError(f"{name} の長さが pose ({n}) と違う")
        if self.env_id is not None and len(self.env_id) != n:
            raise ObservableError(f"env_id の長さが pose ({n}) と違う")
        if len(self.t_vel_ns) != len(self.v_wheel):
            raise ObservableError("velocity の時刻と値の長さが違う")

    @property
    def n_pose(self) -> int:
        return int(len(self.t_pose_ns))

    @property
    def has_ndt(self) -> bool:
        return bool(len(self.t_ndt_ns))

    @property
    def has_imu(self) -> bool:
        return bool(len(self.t_imu_ns))

    @classmethod
    def from_run(cls, run, env_id: Optional[np.ndarray] = None,
                 allowed_environment_ids: Sequence[int] = (0,)) -> "RunSignals":
        """`bagio.RunData` (duck typing) から作る。欠けたチャンネルは空で通す。

        欠けても例外にしないのは bagio と同じ流儀 — 「必須トピックが欠けた走行は
        P2 で理由つき棄却」(V8③) が設計なので、判定は Stage 2 に残す。
        """
        pose = run.channels["pose"]
        vel = run.channels.get("velocity")
        imu = run.channels.get("imu")
        ndt = run.channels.get("ndt")
        yaw, pitch = quat_to_yaw_pitch(pose["qx"], pose["qy"], pose["qz"], pose["qw"])
        return cls(
            t_pose_ns=np.asarray(pose.t_ns, np.int64),
            xy=np.column_stack([np.asarray(pose["x"], float), np.asarray(pose["y"], float)]),
            z=np.asarray(pose["z"], float),
            yaw=yaw, pitch=pitch,
            t_vel_ns=np.asarray(vel.t_ns, np.int64) if vel is not None and len(vel)
            else np.empty(0, np.int64),
            v_wheel=np.asarray(vel["longitudinal_velocity"], float)
            if vel is not None and len(vel) else np.empty(0),
            t_imu_ns=np.asarray(imu.t_ns, np.int64) if imu is not None and len(imu)
            else np.empty(0, np.int64),
            wz=np.asarray(imu["wz"], float) if imu is not None and len(imu) else np.empty(0),
            t_ndt_ns=np.asarray(ndt.t_ns, np.int64) if ndt is not None and len(ndt)
            else np.empty(0, np.int64),
            ndt_long=np.asarray(ndt["x"], float) if ndt is not None and len(ndt)
            else np.empty(0),
            ndt_lat=np.asarray(ndt["y"], float) if ndt is not None and len(ndt)
            else np.empty(0),
            env_id=None if env_id is None else np.asarray(env_id, np.int32),
            allowed_environment_ids=tuple(int(v) for v in allowed_environment_ids),
        )


def quat_to_yaw_pitch(qx, qy, qz, qw) -> tuple[np.ndarray, np.ndarray]:
    """quaternion -> (yaw, pitch) [rad]。trace.csv の `heading_rad` / `pitch_rad`。

    pitch を出しておくのは、勾配起因の方向差 (A10 双方向対の 0.13〜0.17%) を
    後から bag なしで追えるようにするため。
    """
    qx = np.asarray(qx, float); qy = np.asarray(qy, float)
    qz = np.asarray(qz, float); qw = np.asarray(qw, float)
    yaw = np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    pitch = np.arcsin(np.clip(2.0 * (qw * qy - qz * qx), -1.0, 1.0))
    return yaw, pitch


# ---------------------------------------------------------------------------
# 観測量の素
# ---------------------------------------------------------------------------
def integrate_velocity(t_ns: np.ndarray, v: np.ndarray,
                       t0_ns: int, t1_ns: int) -> Optional[float]:
    """`[t0, t1]` の車輪速積分 [m]。台形則 + 両端の線形内挿。

    ノードの `calc_mean_velocity_report` と同じ流儀 (窓端を内挿してから平均) で、
    実装 #0 の `rescore_sf_sections_arc.py::integrate_velocity` と同じ式。
    窓を系列が跨いでいない (端で外挿になる) 場合は **None** を返す — 外挿した値で
    x̂ を作ると、記録の切れ目が観測量に化けて気づけなくなる。

    実装 #0 との差は時刻の扱いだけ: あちらは絶対 ns を float64 に入れていたので
    分解能が 256 ns に落ちていた。ここでは t0 を原点に引いてから秒に直す
    (x̂ への影響は 1e-7 未満で V1 の 6 桁は動かない)。
    """
    t = np.asarray(t_ns)
    v = np.asarray(v, dtype=float)
    if t.size < 2 or t.size != v.size:
        return None
    i0 = int(np.searchsorted(t, t0_ns))
    i1 = int(np.searchsorted(t, t1_ns))
    if i0 == 0 or i1 >= t.size or i1 <= i0:
        return None

    org = int(t0_ns)
    ts = np.r_[0.0, (t[i0:i1] - org).astype(np.float64), float(int(t1_ns) - org)] * 1e-9
    vs = np.r_[velocity_at(t, v, int(t0_ns)), v[i0:i1], velocity_at(t, v, int(t1_ns))]
    return float(np.trapz(vs, ts))


def velocity_at(t_ns: np.ndarray, v: np.ndarray, tq_ns: int) -> float:
    """時刻 `tq` の車輪速。**`integrate_velocity` の窓端内挿と同じ流儀** (実装 #2)。

    Δv は「窓端の正味の速度差」なので、積分に使ったのと同じ内挿で端を取らないと
    観測量と整合しない (最近傍サンプルで代用すると 100 Hz でも 0.05 m/s ずれる)。
    そのため両者で 1 つの関数を共有する。窓を跨いでいない場合の判定は
    `integrate_velocity` 側が済ませているので、ここは範囲外で nan を返すだけ。
    """
    t = np.asarray(t_ns)
    v = np.asarray(v, dtype=float)
    j = int(np.searchsorted(t, tq_ns))
    if j <= 0 or j >= t.size:
        return float("nan")
    a, b = j - 1, j
    if t[b] == t[a]:
        # stamp が同一の重複メッセージ。内挿できないので手前の値をそのまま使う。
        return float(v[a])
    return float(v[a] + (tq_ns - t[a]) / (t[b] - t[a]) * (v[b] - v[a]))


def arc_length(pts: np.ndarray) -> float:
    """点列の弧長 (xy 平面)。`D_arc` の定義そのもの。"""
    p = np.asarray(pts, float)
    if len(p) < 2:
        return 0.0
    return float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)))


# ---------------------------------------------------------------------------
# 回帰推定量 (Phase A で観測量に昇格)
# ---------------------------------------------------------------------------
# 端点推定量 x̂ = d_arc / d_wheel は、窓内に pose が 100 本以上あっても **両端 2 本でしか
# 決まっていない**。窓端の縦オフセット差 Δe が丸ごと x̂ に乗るので、
#
#     x̂ = x_true · (1 + Δe/D),   σ(x̂) ≃ k_end/(D√S),  k_end = √2·σ_e
#
# という 1/D のノイズ（と、場所固定なら「窓くじ」というバイアス）になる (doc §16)。
# 窓内の全 pose で回帰すると k_end が 3.55〜3.75 cm -> 2.30〜2.70 cm に下がり、
# 群レベルの σ_run は SW 0.0526 -> 0.0292% / NE 0.0638 -> 0.0325%、窓位置掃引の 11 窓位置で
# `runs_needed` が有限になる割合が 3/11 -> **11/11** になる (doc §18.1)。
#
# **1.5 倍が頭打ち**である理由は自己相関ではなく共線性 — e(s) のうち s に線形な成分は
# 「x が違う」ことと区別できず、フィットに吸収されて残差に出ない。だから GLS も頑健回帰も
# OLS に勝たない (λ 1〜300 m × nugget 0.02〜0.5 の掃引で一度も勝たなかった。doc §18.3)。
# **切片ありの OLS で確定**。切片なしは明確に悪化する。
#
# 分子の流儀が 2 つあり、**これは分散ではなくバイアスの話**である:
#
#   arc   Σ‖Δp‖   現行 d_arc と同じ。蛇行を拾うが pose ノイズで弧長が膨らむ (+0.017%)。
#                  膨らみ方は σ_perp と pose 間隔に依る = **localization 構成依存**
#   proj  s_along  区間ポリラインへの弧長投影。横ノイズが落ちるが**実際の蛇行も落ちる**
#                  (-0.026%)。走者・ルート依存で場所固定寄り = 同一ルートの差分では相殺する
#
# **車輪は実経路（蛇行込み）を回すので、分子として正しいのは arc。** proj のほうは
# `x_hat_regress` として併記し、**2 つの差 (`regress_gap_pct`) を構成ドリフトの検出器**に
# 使う — ルート固有の値 (odaiba_shinagawa -0.040/-0.043%、odaiba_rinkai -0.028%) なので、
# ベースラインで記録しておけば「NDT ノイズが変わった / pose レートが変わった」の印になる。
# arc 側のバイアスは構成が変われば差分で相殺しないので、**この検出器が唯一の歯止め**。
DEFAULT_MIN_REGRESS_POSES = 10


def pose_wheel(sig: "RunSignals", idx: np.ndarray, *, depvar: str = "arc",
               s_along: Optional[np.ndarray] = None,
               min_poses: int = DEFAULT_MIN_REGRESS_POSES
               ) -> Optional[tuple[np.ndarray, np.ndarray]]:
    """窓内の (pose 側の進行距離 s_i, 窓頭からの車輪積分距離 W_i)。両方 0 起点。

    `idx` は窓内 pose のインデックス (`PassWindow.core`)。`depvar="arc"` は Σ‖Δp‖ の累積、
    `"proj"` は `s_along`（ポリライン投影）。**境界補間した端点は使わない** —— 回帰は
    窓内の点だけで決まり、端点の取り方に依存しないことが利得の源だから。

    `integrate_velocity` を pose ごとに呼ぶ (台形則を保つため)。窓を跨げない点は
    nan になるので落とす。素形は `sf_window_sensitivity.py::pose_wheel`。
    """
    idx = np.asarray(idx, int)
    if idx.size < min_poses:
        return None
    t = sig.t_pose_ns[idx]
    if depvar == "arc":
        xy = sig.xy[idx]
        sm = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(xy[:, 0]),
                                                       np.diff(xy[:, 1])))])
    elif depvar == "proj":
        if s_along is None:
            return None
        sm = np.asarray(s_along, float)[idx]
    else:
        raise ValueError(depvar)
    t0 = int(t[0])
    wd = np.asarray([integrate_velocity(sig.t_vel_ns, sig.v_wheel, t0, int(ti))
                     if ti > t0 else 0.0 for ti in t], float)
    ok = np.isfinite(wd) & np.isfinite(sm)
    sm, wd = sm[ok], wd[ok]
    if len(sm) < min_poses:
        return None
    return sm - sm[0], wd


def regress_x_hat(sig: "RunSignals", idx: np.ndarray, *, depvar: str = "arc",
                  s_along: Optional[np.ndarray] = None,
                  min_poses: int = DEFAULT_MIN_REGRESS_POSES) -> dict:
    """窓内の全 pose で `s = x·W + c` を OLS (切片あり) し、傾きを x̂ として返す。

    戻りは常に同じキーを持つ dict (推定できなければ全て nan / 0)。
    """
    out = {"x_hat": float("nan"), "intercept_m": float("nan"),
           "resid_rms_m": float("nan"), "n_poses": 0}
    pw = pose_wheel(sig, idx, depvar=depvar, s_along=s_along, min_poses=min_poses)
    if pw is None:
        return out
    sm, wd = pw
    A = np.column_stack([wd, np.ones_like(wd)])
    try:
        coef = np.linalg.lstsq(A, sm, rcond=None)[0]
    except np.linalg.LinAlgError:
        return out
    resid = sm - A @ coef
    out.update(x_hat=float(coef[0]), intercept_m=float(coef[1]),
               resid_rms_m=float(np.sqrt(np.mean(resid ** 2))), n_poses=int(len(sm)))
    return out


def regress_dv_over_D(sig: "RunSignals", idx: np.ndarray,
                      min_poses: int = DEFAULT_MIN_REGRESS_POSES) -> float:
    """回帰推定量に整合する Δv/D [1/s] — 窓内の pose 時刻の車輪速 v_i を車輪距離 W_i で OLS した勾配。

    車輪系列が pose に対して δ 遅れているとき、正しい回帰は W_i の代わりに W(t_i+δ) ≈ W_i + δ·v_i
    を使うことに相当する。v_i = b·W_i + c + e と分解すると W(t_i+δ) ≈ (1+δb)·W_i + const + δe で、
    OLS の傾きは x̂_raw / (1+δb) になる。この b がここで返す量で、`delta_correct(x_raw, b, δ)`
    にそのまま入る (端点式の Δv/D と同じ単位・同じ符号)。

    速度が窓内で単調に変わるなら b ≈ Δv/D で端点式と一致する。**折り返す (V 字) と一致しない**
    (Phase C-ex §3.2: 0721_151355 で b = 25e-3 に対し Δv/D = 10e-3、端点式は 0.059% 過小補正)。
    `pose_wheel` と同じ pose (`idx`) と同じ W を使う。推定できなければ nan。
    """
    idx = np.asarray(idx, int)
    if idx.size < min_poses:
        return float("nan")
    t = sig.t_pose_ns[idx]
    t0 = int(t[0])
    wd = np.asarray([integrate_velocity(sig.t_vel_ns, sig.v_wheel, t0, int(ti))
                     if ti > t0 else 0.0 for ti in t], float)
    vi = np.asarray([velocity_at(sig.t_vel_ns, sig.v_wheel, int(ti)) for ti in t], float)
    ok = np.isfinite(wd) & np.isfinite(vi)
    if ok.sum() < min_poses:
        return float("nan")
    wd, vi = wd[ok], vi[ok]
    var = float(np.sum((wd - wd.mean()) ** 2))
    if var <= 0:
        return float("nan")
    return float(np.sum((wd - wd.mean()) * (vi - vi.mean())) / var)


def _p95_abs(a: np.ndarray) -> float:
    a = np.asarray(a, float)
    return float(np.percentile(np.abs(a), 95)) if a.size else float("nan")


def _mask(t: np.ndarray, t0: int, t1: int) -> np.ndarray:
    if t.size == 0:
        return np.zeros(0, bool)
    return (t >= t0) & (t <= t1)


def _gap_max_s(t: np.ndarray) -> float:
    return float(np.max(np.diff(t)) * 1e-9) if t.size > 1 else float("nan")


# ---------------------------------------------------------------------------
# 1 パスの観測量
# ---------------------------------------------------------------------------
# passes.csv の列順 (設計 §「出力 1」の分類順)。Stage 2 はこの順に依存しない
# (ヘッダ名で引く) が、人が diff を読むので順序は固定する。
PASSES_COLUMNS: tuple[str, ...] = (
    # 識別
    "run_id", "section_id", "length_m", "weight", "pass_idx", "found", "reason",
    # 窓
    "t_entry_ns", "t_exit_ns", "duration_s", "n_poses", "n_vel_samples", "n_imu_samples",
    "n_ndt_samples", "s_entry_m", "s_exit_m", "span_m",
    # 観測量 (端点。Phase A 以降は QC / 旧観測量との対比用)
    "d_arc_m", "d_chord_m", "d_wheel_m", "x_hat_arc", "x_hat_chord", "arc_chord_pct",
    # 観測量 (回帰。Phase A で昇格。**主は `x_hat_regress_arc`** = δ 補正済み)
    "x_hat_regress_arc", "x_hat_regress", "x_hat_regress_arc_raw", "x_hat_regress_raw",
    "regress_gap_pct", "regress_n_poses", "regress_intercept_m", "regress_resid_rms_m",
    "delta_ms_applied",
    # δ バイアスの材料 (実装 #2 / #4)。**ゲートしない** (`P2_GATES` に入れない)
    "v_entry", "v_exit", "dv", "dv_over_D",
    # Phase C-ex: 回帰推定量に整合する Δv/D (v を W で回帰した勾配 [1/s]) と、
    # Stage 1 が実際に δ をどの式で当てたか (`AggregationParams.delta_model`)
    "dv_over_D_reg", "delta_model_applied",
    # QC (ハードゲート)
    "coverage", "contiguous", "env_all_zero", "v_min",
    # QC (yaw / 区間同一性)
    "wz_abs_p99", "wz_abs_max", "wz_over_node_gate_frac", "lat_range_m",
    "lat_off_med_m", "lat_off_mean_m", "dheading_p95",
    # QC (NDT、必須)
    "ndt_present", "ndt_long_mean", "ndt_long_absmax", "ndt_lat_absmax",
    # QC (NDT、冗長系)
    "ndt_step_resid_std_mm", "ndt_step_resid_p95_mm",
    # QC (その他)
    "v_max", "v_mean", "a_long_p90", "a_long_p90_tick",
    "pose_gap_max_s", "vel_gap_max_s", "imu_gap_max_s",
    # V5 (クランプ除去の実装忘れ検出器)。設計の passes.csv には無い 2 列
    "lat_range_core_m", "lat_range_block_m",
    # 補助
    "gap_samples_max", "n_env_samples", "env_hist",
)


@dataclass(frozen=True)
class PassObservable:
    """区間 1 本 × 通過 1 回の観測量と QC。passes.csv の 1 行に対応する。

    **ゲートしない。** どの条件で落とすかは Stage 2 (P2) と Stage B (区間採点) の仕事で、
    ここは値を作るだけ。`found=False` は「観測量が作れなかった」だけを意味する。
    """

    run_id: str
    section_id: str
    pass_idx: int
    found: bool
    reason: str = ""
    length_m: float = float("nan")
    weight: float = float("nan")
    window: Optional[sfsec.PassWindow] = None
    values: dict = field(default_factory=dict)

    def __bool__(self) -> bool:
        return self.found

    def __getitem__(self, key: str):
        return self.values[key]

    def get(self, key: str, default=None):
        return self.values.get(key, default)

    def row(self) -> dict:
        """passes.csv の 1 行 (`PASSES_COLUMNS` の順)。"""
        base = {
            "run_id": self.run_id,
            "section_id": self.section_id,
            "length_m": self.length_m,
            "weight": self.weight,
            "pass_idx": self.pass_idx,
            "found": self.found,
            "reason": self.reason,
        }
        base.update({k: v for k, v in self.values.items() if k not in _IDENTITY_COLUMNS})
        return {k: base.get(k) for k in PASSES_COLUMNS}


# `PassObservable.row()` が `values` で上書きしてはいけない列。
# 識別子と重みは found=False でも埋まっていなければならない — P2 は「落ちた区間」も
# 重み込みで数える (V7: 使用区間集合の対称差が空であることのアサート) ので、
# ここを nan で潰すと落ちた区間が集計から消える。
_IDENTITY_COLUMNS = ("run_id", "section_id", "length_m", "weight", "pass_idx",
                     "found", "reason")


def _empty_values() -> dict:
    return {k: float("nan") for k in PASSES_COLUMNS
            if k not in _IDENTITY_COLUMNS
            and k not in ("contiguous", "env_all_zero", "ndt_present", "env_hist")}


def compute_pass(sec: sfsec.Section, win: sfsec.PassWindow, sig: RunSignals,
                 obs: Optional[ObservableParams] = None,
                 run_id: str = "", weight: float = float("nan"),
                 params: Optional[sfsec.AggregationParams] = None) -> PassObservable:
    """確定した窓 1 つ分の観測量と QC を作る。

    `win` は `sfagg.sections.extract_pass()` / `find_passes()` の戻り値。
    `params` は δ (`delta_ms`) を読むためだけに要る —— 窓の確定は `sections` 側で
    済んでいるので、ここで使うのは `delta_ms` の 1 フィールドだけ。
    """
    obs = obs or ObservableParams()
    params = params or sfsec.AggregationParams()
    common = dict(run_id=run_id, section_id=sec.section_id, pass_idx=win.pass_idx,
                  length_m=sec.length_m, weight=weight)

    if not win.found:
        v = _empty_values()
        v.update(contiguous=False, env_all_zero=False, ndt_present=sig.has_ndt,
                 env_hist="", n_env_samples=0)
        return PassObservable(found=False, reason=win.reason or "no_pass",
                              window=win, values=v, **common)

    t0, t1 = int(win.t_entry_ns), int(win.t_exit_ns)
    core, qc = win.core, win.qc
    xy = sig.xy

    # --- 観測量 --------------------------------------------------------
    pts = np.vstack([win.p_entry, xy[core], win.p_exit])
    d_arc = arc_length(pts)
    d_chord = float(np.linalg.norm(win.p_exit - win.p_entry))
    d_wheel = integrate_velocity(sig.t_vel_ns, sig.v_wheel, t0, t1)
    if d_wheel is None or d_wheel <= 0:
        v = _empty_values()
        v.update(contiguous=bool(win.contiguous), env_all_zero=False,
                 ndt_present=sig.has_ndt, env_hist="", n_env_samples=0,
                 t_entry_ns=t0, t_exit_ns=t1, duration_s=win.duration_s,
                 n_poses=win.n_poses, span_m=win.span_m, coverage=win.coverage,
                 s_entry_m=win.s_entry, s_exit_m=win.s_exit,
                 d_arc_m=d_arc, d_chord_m=d_chord)
        return PassObservable(found=False, reason="velocity_window_not_covered",
                              window=win, values=v, **common)

    # --- 窓内の各系列 --------------------------------------------------
    vm = _mask(sig.t_vel_ns, t0, t1)
    t_vw, vv = sig.t_vel_ns[vm], sig.v_wheel[vm]
    im = _mask(sig.t_imu_ns, t0, t1)
    t_iw, wz = sig.t_imu_ns[im], np.abs(sig.wz[im])
    nm = _mask(sig.t_ndt_ns, t0, t1)
    ndt_long, ndt_lat = sig.ndt_long[nm], sig.ndt_lat[nm]

    # --- a_long: 2 段集計 (0.3 s 差分 -> 弧長ビン平均 -> p90) -----------
    a_tick, a_bins = _a_long(sec, win, sig, t0, t_vw, vv, obs)

    # --- env: LL2 判定 (トピックではない) -------------------------------
    if sig.env_id is None:
        env_all_zero, n_env, env_hist = False, 0, ""
    else:
        e = sig.env_id[core]
        allowed = np.asarray(sig.allowed_environment_ids)
        env_all_zero = bool(e.size and np.isin(e, allowed).all())
        n_env = int(e.size)
        env_hist = ";".join(f"{int(k)}:{int(c)}"
                            for k, c in zip(*np.unique(e, return_counts=True)))

    # --- NDT ステップ残差 (冗長系。ndt トピックが無い環境での代替) -------
    resid = _step_residual(sig, core)

    lat_qc = win.lat_signed[qc]
    # --- Δv/D (実装 #2 の移植。記録のみでゲートしない) -------------------
    #   x_hat ~= x_hat_true * (1 + delta * Delta_v / D),  Delta_v = v_exit - v_entry
    # velocity_status が pose に対して delta だけ遅れていると、同じ窓で積分した
    # 分母が delta*Delta_v だけずれる (窓の両端の速度差だけで決まる)。
    # B3 (|a_long| p90) は区間内の局所的な荒さを見ており、効くのは両端の正味差なので
    # 別の統計量 (プール回帰 n=49 の R^2 は Δv/D 0.563 に対し |a|p90 0.027)。
    # D は区間の公称長ではなく **分母そのもの** (車輪速積分)。
    # Stage B (`rescore_sf_sections_arc.py`) は既に同じ量を出しているが、
    # `P2` 側 (passes.csv) には列が無く「Stage B で緩くスクリーニング、P2 で
    # パスごとに判定 / 補正」が実行できなかった (doc §14.13)。その穴を塞ぐ列。
    v_entry = velocity_at(sig.t_vel_ns, sig.v_wheel, t0)
    v_exit = velocity_at(sig.t_vel_ns, sig.v_wheel, t1)
    dv = v_exit - v_entry
    dv_over_d = dv / d_wheel

    # --- 回帰推定量 (Phase A) ------------------------------------------
    # 端点推定量 (`x_hat_arc`) は **一切触らない** —— 旧観測量との対比と、
    # 「窓を壊していない」ことの担保 (実 bag の V1 期待値がそのまま通ること) に使う。
    reg_arc = regress_x_hat(sig, core, depvar="arc")
    reg_proj = regress_x_hat(sig, core, depvar="proj", s_along=win.s_along)

    # δ は **推定量の後段で当たる** (doc §18 / `sf_window_sensitivity.py` の注記):
    # dv_over_D は窓端の速度差 / 車輪距離で推定量の選び方と独立なので、両者は合成できる。
    # 区間ごとに当ててから長さ加重平均する順序を守ること (逆順だと区間ごとの Δv/D の
    # 違いが潰れる)。δ が未設定なら恒等写像で、raw 列と一致する。
    # Phase C-ex (§3.2 / §9-1): 回帰推定量に当てる Δv/D は **回帰に整合する勾配**
    # (`regress_dv_over_D`) を既定にした。端点式 (`dv_over_D`) は速度が単調な窓でしか
    # 正しくない。どちらを当てたかは `delta_model_applied` 列に残す (Stage 2 が検算に使う)。
    delta_s = None if params.delta_ms is None else float(params.delta_ms) * 1e-3
    dv_over_d_reg = regress_dv_over_D(sig, core)
    dv_for_reg = dv_over_d_reg if params.delta_model == "regress_slope" else dv_over_d
    x_reg_arc_raw, x_reg_proj_raw = reg_arc["x_hat"], reg_proj["x_hat"]
    if delta_s is None:
        x_reg_arc, x_reg_proj = x_reg_arc_raw, x_reg_proj_raw
    else:
        x_reg_arc = delta_correct(x_reg_arc_raw, dv_for_reg, delta_s)
        x_reg_proj = delta_correct(x_reg_proj_raw, dv_for_reg, delta_s)

    values = {
        "t_entry_ns": t0, "t_exit_ns": t1, "duration_s": win.duration_s,
        "n_poses": win.n_poses, "n_vel_samples": int(vm.sum()),
        "n_imu_samples": int(im.sum()), "n_ndt_samples": int(nm.sum()),
        "s_entry_m": win.s_entry, "s_exit_m": win.s_exit, "span_m": win.span_m,
        "d_arc_m": d_arc, "d_chord_m": d_chord, "d_wheel_m": d_wheel,
        "x_hat_arc": d_arc / d_wheel, "x_hat_chord": d_chord / d_wheel,
        "arc_chord_pct": 100.0 * (d_arc - d_chord) / d_chord if d_chord > 0 else float("nan"),
        "x_hat_regress_arc": x_reg_arc, "x_hat_regress": x_reg_proj,
        "x_hat_regress_arc_raw": x_reg_arc_raw, "x_hat_regress_raw": x_reg_proj_raw,
        # 分子の流儀の差。δ は両者に同じ係数で当たるので raw / 補正後で同じ値になる。
        "regress_gap_pct": 100.0 * (x_reg_proj - x_reg_arc) / x_reg_arc
        if np.isfinite(x_reg_arc) and x_reg_arc != 0 else float("nan"),
        "regress_n_poses": reg_arc["n_poses"],
        "regress_intercept_m": reg_arc["intercept_m"],
        "regress_resid_rms_m": reg_arc["resid_rms_m"],
        "delta_ms_applied": float("nan") if params.delta_ms is None else float(params.delta_ms),
        "v_entry": v_entry, "v_exit": v_exit, "dv": dv, "dv_over_D": dv_over_d,
        "dv_over_D_reg": dv_over_d_reg, "delta_model_applied": params.delta_model,
        "coverage": win.coverage, "contiguous": bool(win.contiguous),
        "env_all_zero": env_all_zero,
        "v_min": float(vv.min()) if vv.size else float("nan"),
        "v_max": float(vv.max()) if vv.size else float("nan"),
        "v_mean": d_wheel / max(win.duration_s, 1e-9),
        "wz_abs_p99": float(np.percentile(wz, 99)) if wz.size else float("nan"),
        "wz_abs_max": float(wz.max()) if wz.size else float("nan"),
        "wz_over_node_gate_frac": float(np.mean(wz > obs.node_wz_gate))
        if wz.size else float("nan"),
        "lat_range_m": float(lat_qc.max() - lat_qc.min()) if lat_qc.size else float("nan"),
        # B8b (#3 後半)。**中央値** — 車線変更が入ると平均が 2 車線の中間に落ちて
        # 「在レーン」に見える。車線変更そのものは B7 / B8 が見る。平均も出すのは
        # doc §6.4 / §12.5 の表 (平均で出している) と突き合わせるため。
        "lat_off_med_m": float(np.median(lat_qc)) if lat_qc.size else float("nan"),
        "lat_off_mean_m": float(lat_qc.mean()) if lat_qc.size else float("nan"),
        "dheading_p95": win.dheading_p95(),
        "ndt_present": sig.has_ndt,
        "ndt_long_mean": float(ndt_long.mean()) if ndt_long.size else float("nan"),
        "ndt_long_absmax": float(np.abs(ndt_long).max()) if ndt_long.size else float("nan"),
        "ndt_lat_absmax": float(np.abs(ndt_lat).max()) if ndt_lat.size else float("nan"),
        "ndt_step_resid_std_mm": float(resid.std(ddof=1) * 1000)
        if resid.size > 1 else float("nan"),
        "ndt_step_resid_p95_mm": _p95_abs(resid) * 1000 if resid.size else float("nan"),
        "a_long_p90": float(np.percentile(np.abs(a_bins), 90)) if a_bins.size else float("nan"),
        "a_long_p90_tick": float(np.percentile(np.abs(a_tick), 90))
        if a_tick.size else float("nan"),
        "pose_gap_max_s": win.pose_gap_max_s,
        "vel_gap_max_s": _gap_max_s(t_vw),
        "imu_gap_max_s": _gap_max_s(t_iw),
        # V5: クランプ試料を外したか否かで横位置レンジが桁で変わることの常設検出器。
        "lat_range_core_m": win.lat_range_m(win.core),
        "lat_range_block_m": win.lat_range_m(win.block),
        "gap_samples_max": win.gap_samples_max,
        "n_env_samples": n_env, "env_hist": env_hist,
    }
    return PassObservable(found=True, reason="", window=win, values=values, **common)


def _a_long(sec: sfsec.Section, win: sfsec.PassWindow, sig: RunSignals, t0: int,
            t_vw: np.ndarray, vv: np.ndarray,
            obs: ObservableParams) -> tuple[np.ndarray, np.ndarray]:
    """B3 の `|a_long| p90` の素。実装 #0 と同じ 2 段集計。

    ① 車輪速の 0.3 s 差分を pose 時刻 (= ノードのティック相当、10 Hz) で評価する。
       IMU の `linear_acceleration.x` は g·sin(pitch) を含むので使わない
       (`plot_speed_scale_factor_map.py:633` と同じ判断)。
    ② それを弧長 24.8 m ビン (sf_map.csv のセルと同じ幅) で平均してから p90 を取る。

    ② を省くと車輪速の量子化 0.0102 m/s が 0.034 m/s² の見かけの加速度として残り、
    p90 が 1.8 倍に膨らんで閾値 0.2 の意味が変わる。両方返すのはその比較のため。
    """
    core = win.core
    if t_vw.size <= 5 or len(core) < 2:
        return np.empty(0), np.empty(0)
    half = obs.a_long_dt_s / 2.0
    vt = (t_vw - t0).astype(np.float64) * 1e-9
    pt = (sig.t_pose_ns[core] - t0).astype(np.float64) * 1e-9
    a_tick = (np.interp(pt + half, vt, vv) - np.interp(pt - half, vt, vv)) / obs.a_long_dt_s
    edge = np.arange(0.0, sec.total_m + obs.cell_m, obs.cell_m)
    b = np.clip(np.searchsorted(edge, win.s_along[core], side="right") - 1, 0, len(edge) - 2)
    a_bins = np.array([a_tick[b == j].mean() for j in np.unique(b)])
    return a_tick, a_bins


def _step_residual(sig: RunSignals, core: np.ndarray) -> np.ndarray:
    """pose の 10 Hz ステップ長 − 同区間の車輪速積分 [m]。

    `initial_to_result_relative_pose` が無い環境での NDT 補正「大きさ」の冗長系
    (V5c: `ndt_long_absmax` と corr 0.774。ただし **符号つき成分は代替できない**)。
    """
    if len(core) < 2:
        return np.empty(0)
    out = []
    for a, b in zip(core[:-1], core[1:]):
        dw = integrate_velocity(sig.t_vel_ns, sig.v_wheel,
                                int(sig.t_pose_ns[a]), int(sig.t_pose_ns[b]))
        if dw is not None:
            out.append(float(np.linalg.norm(sig.xy[b] - sig.xy[a])) - dw)
    return np.asarray(out)


def compute_run(ss: sfsec.SectionSet, sig: RunSignals,
                params: Optional[sfsec.AggregationParams] = None,
                obs: Optional[ObservableParams] = None,
                run_id: str = "", all_passes: bool = False) -> list[PassObservable]:
    """全区間ぶんの観測量。区間あたり既定は最長 1 通過 (実装 #0 と同じ)。

    通過が取れなかった区間も `found=False` の行として返す — **落ちた区間を出さないと
    P2 が「取れた区間だけ使う」に退行する** (V7 が構造的に禁じているもの)。
    """
    params = params or ss.aggregation
    obs = obs or ObservableParams()
    w = ss.weights()
    out: list[PassObservable] = []
    for sec in ss:
        wins = (sfsec.find_passes(sec, sig.t_pose_ns, sig.xy, params) if all_passes
                else [sfsec.extract_pass(sec, sig.t_pose_ns, sig.xy, params)])
        for win in wins:
            out.append(compute_pass(sec, win, sig, obs, run_id=run_id,
                                    weight=w[sec.section_id], params=params))
    return out


# ---------------------------------------------------------------------------
# δ 補正 (実装 #4 で QC として導入 -> **Phase A で観測量に昇格**)
# ---------------------------------------------------------------------------
# `pose` に対して `velocity_status` が δ ~= 46 ms 遅れているという実測 (doc §7) から
#
#     x_hat ~= x_hat_true * (1 + delta * Delta_v / D)
#
# 独立な 4 経路 (45.7 / 45.9 / 44.9 / 52.0 ms) が一致している。
#
# **2026-09-11 (Phase A) に 3 つの制約を外した。** 実装 #4 の時点では
#
#   * `x_hat_arc` / `x_hat_chord` を上書きしない
#   * 採否 (P2 / Stage B) に一切効かせない
#   * `config_fingerprint` の材料に入れない
#
# を守っていた。**理由は「δ の正体が未確定」だったこと**だが、doc §17 で δ は
# **車両側の CAN 到着時刻 stamp** に由来すると確定した (`velocity_status` の stamp は
# SocketCAN を読んだ時刻で、測定時刻はチェーンのどこにも無い。δ の 63〜100% が車両側)。
# 車輪速は本当に 32〜50 ms 古い時刻の量なので、**補正は物理的に正当**である。
# 残っていた唯一の理由は版管理 —— 観測量を変えると走行間の比較可能性が壊れる —— で、
# これは **δ を構成の属性 (`AggregationParams.delta_ms`) にして
# `config_fingerprint` の fatal 材料に入れる**ことで引き受けた。δ が変われば
# fingerprint が割れ、混ぜられなくなる。それが正しい挙動 (δ は構成の定数)。
#
# **δ の当て方 (Phase C-ex 2026-09-16、`AggregationParams.delta_model`):**
#   上の式の Δv/D は端点推定量 d_arc/d_wheel には厳密だが、回帰推定量の傾きには
#   「v を W で回帰した勾配」が入る (`regress_dv_over_D`)。速度が単調な窓では両者は
#   ほぼ一致するが、区間内で折り返す窓では端点式が過小補正になる (0721_151355 −0.059%)。
#   既定 `regress_slope` は勾配を使う。`endpoint` は旧流儀の再現用。どちらを使ったかは
#   passes.csv の `delta_model_applied` に残り、`config_fingerprint` の材料にも入る。
#
# 現在の適用範囲:
#   * `x_hat_regress_arc` / `x_hat_regress` に**当てる** (主の観測量)
#   * `x_hat_arc` / `x_hat_chord` (端点) には**当てない** —— 旧観測量との対比用に残す
#   * 未補正の値は `*_raw` 列に併記する (δ の値を後から検算できるように)
#
# 上流の直し方は 2 つあり、**どちらも車両インタフェース側**である (localization 側は
# 既に時刻整合が取れている): (a) VCU が測定時刻を CAN に載せる (本筋)、
# (b) `j6_interface` に latency パラメータを持たせて `header.stamp -= latency`。
DELTA_UNKNOWN_NOTE = ("δ は構成ごとの定数で、走行ごとには決まらない "
                      "(14 走行平均 45.9 ms / 個々の 95% CI はゼロを跨ぐ)。"
                      "既定値は置かない — 値は測ってから sections.yaml に書くこと "
                      "(`sf_delta_identity.py lag`)")


def delta_bias_frac(dv_over_D: float, delta_s: float) -> float:
    """δ·Δv/D — x̂ に乗る相対バイアス [-]。100 倍すれば [%]。"""
    return float(delta_s) * float(dv_over_D)


def delta_correct(x_hat: float, dv_over_D: float, delta_s: float) -> float:
    """x̂_true = x̂ / (1 + δ·Δv/D) (doc §7.4)。

    `dv_over_D` には端点式の Δv/D か、回帰に整合する勾配 (`regress_dv_over_D`) のどちらかを
    入れる。どちらを入れるかは `AggregationParams.delta_model`。

    Δv ~= 0 の区間では恒等写像になる (副作用が無いことの確認は §7.4 の実測: 巡航区間の
    std は 0.9〜1.0 倍で動かず、Δv が大きい区間だけ 1.2〜2.0 倍に縮んだ)。
    """
    den = 1.0 + delta_bias_frac(dv_over_D, delta_s)
    return float(x_hat) / den if den != 0 else float("nan")


def delta_sensitivity_pct_per_ms(dv_over_D: float) -> float:
    """δ 1 ms あたりの x̂ のずれ [%]。**δ を決めていない段階でも読める量。**

    δ の確度がそのまま採用区間数に効く (doc §12.4: ±10% なら sf_072 が復活し実効長
    135 -> 250 m、±40% なら SW 全滅) ので、感度を先に出しておく意味がある。
    """
    return 100.0 * 1e-3 * float(dv_over_D)


# ---------------------------------------------------------------------------
# 走行代表値 (Stage 2 の素。ここでは P2 を通した集合を受け取るだけ)
# ---------------------------------------------------------------------------
def weighted_mean(x: Sequence[float], w: Sequence[float]) -> float:
    """長さ加重平均。重みは正規化してから掛ける。"""
    x = np.asarray(x, float); w = np.asarray(w, float)
    if x.size == 0 or w.sum() <= 0:
        return float("nan")
    return float((w * x).sum() / w.sum())


def weighted_se(x: Sequence[float], w: Sequence[float]) -> float:
    """長さ加重平均の標準誤差。extraction doc の「SE (長さ加重版)」と同一式。

    重みは正規化済み (Σw = 1) を前提にする。V1 / V2 / V3 が見ているのはこの値。
    """
    x = np.asarray(x, float); w = np.asarray(w, float)
    n = x.size
    if n < 2:
        return float("nan")
    m = float((w * x).sum())
    return float(math.sqrt(float((w ** 2 * (x - m) ** 2).sum()) * n / (n - 1)))


def n_eff_weights(w: Sequence[float]) -> float:
    """実効独立本数 (Σw)²/Σw²。区間の長さだけから決まる (実測 8.4)。"""
    w = np.asarray(w, float)
    return float(w.sum() ** 2 / (w ** 2).sum()) if w.size else float("nan")


# ---------------------------------------------------------------------------
# trace.csv.gz
# ---------------------------------------------------------------------------
# 設計 §「出力 2」の列 + `pass_idx` と `qc`。
#   pass_idx : 区間を 2 回通る周回走行で行が混ざらないようにするため
#   qc       : クランプ試料を外した部分かどうか。これが無いと trace から横位置 QC を
#              作り直すたびに clamp_trim を推測することになる (V5 の再現性が落ちる)
TRACE_COLUMNS: tuple[str, ...] = (
    "section_id", "pass_idx", "t_ns", "src", "x", "y", "z", "heading_rad", "pitch_rad",
    "s_along", "lat_offset_signed", "qc", "v_wheel", "wz", "ndt_long", "ndt_lat",
    "environment_id",
)


def trace_rows(sec: sfsec.Section, win: sfsec.PassWindow, sig: RunSignals) -> list[dict]:
    """1 パス分の trace 行。pose / vel / imu / ndt を時刻順に混ぜて返す。

    **bag を捨てても窓を切り直せる**ようにするのが目的なので、窓の中だけを出す。
    pose 行には投影 (`s_along` / `lat_offset_signed`) と LL2 の `environment_id` が付く。
    """
    if not win.found:
        return []
    t0, t1 = int(win.t_entry_ns), int(win.t_exit_ns)
    sid, pidx = sec.section_id, win.pass_idx
    qc_set = set(int(i) for i in win.qc)
    rows: list[dict] = []

    for i in win.core:
        i = int(i)
        rows.append({
            "section_id": sid, "pass_idx": pidx, "t_ns": int(sig.t_pose_ns[i]), "src": "pose",
            "x": sig.xy[i, 0], "y": sig.xy[i, 1], "z": sig.z[i],
            "heading_rad": sig.yaw[i], "pitch_rad": sig.pitch[i],
            "s_along": win.s_along[i], "lat_offset_signed": win.lat_signed[i],
            "qc": int(i in qc_set),
            "environment_id": None if sig.env_id is None else int(sig.env_id[i]),
        })
    vm = _mask(sig.t_vel_ns, t0, t1)
    for t, v in zip(sig.t_vel_ns[vm], sig.v_wheel[vm]):
        rows.append({"section_id": sid, "pass_idx": pidx, "t_ns": int(t), "src": "vel",
                     "v_wheel": float(v)})
    im = _mask(sig.t_imu_ns, t0, t1)
    for t, v in zip(sig.t_imu_ns[im], sig.wz[im]):
        rows.append({"section_id": sid, "pass_idx": pidx, "t_ns": int(t), "src": "imu",
                     "wz": float(v)})
    nm = _mask(sig.t_ndt_ns, t0, t1)
    for t, a, b in zip(sig.t_ndt_ns[nm], sig.ndt_long[nm], sig.ndt_lat[nm]):
        rows.append({"section_id": sid, "pass_idx": pidx, "t_ns": int(t), "src": "ndt",
                     "ndt_long": float(a), "ndt_lat": float(b)})

    rows.sort(key=lambda r: (r["t_ns"], r["src"]))
    return rows


# ---------------------------------------------------------------------------
# CLI (疎通確認用。本番の出力は sf_extract_run.py)
# ---------------------------------------------------------------------------
def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="区間弧長比の観測量 (sfagg.observable) を実 bag で確認する",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("sections", type=Path, help="sf_measurement_sections.yaml")
    ap.add_argument("--bag", required=True, help="bag ディレクトリ / .db3")
    ap.add_argument("--map", type=Path, default=None,
                    help="lanelet2_map.osm (env 判定。省略時は sections の隣を探す)")
    ap.add_argument("--all-passes", action="store_true")
    ap.add_argument("--boundary-eps", type=float, default=None)
    ap.add_argument("--clamp-trim", type=float, default=None)
    args = ap.parse_args(argv)

    from sfagg import bagio  # noqa: PLC0415  実 bag のときだけ

    ss = sfsec.load_sections(args.sections)
    params = sfsec.AggregationParams.from_meta(
        ss.meta, boundary_eps_m=args.boundary_eps, clamp_trim_m=args.clamp_trim)
    run = bagio.open_run(args.bag).load()
    env_id = None
    map_path = args.map or _guess_map(args.sections, ss)
    if map_path and Path(map_path).exists():
        from sfagg import environment as sfenv  # noqa: PLC0415
        envmap = sfenv.load_environment_map(map_path,
                                            sfenv.EnvParam.from_sections_meta(ss.meta))
        env_id = envmap.classify(run.pose["x"], run.pose["y"])
    else:
        print(f"! 地図が見つからないので env_all_zero は False 固定: {map_path}",
              file=sys.stderr)

    sig = RunSignals.from_run(run, env_id)
    obs_list = compute_run(ss, sig, params, run_id=run.run_id, all_passes=args.all_passes)

    print(f"{run.run_id}: pose {sig.n_pose:,} / vel {len(sig.t_vel_ns):,} / "
          f"imu {len(sig.t_imu_ns):,} / ndt {len(sig.t_ndt_ns):,}")
    print(f"\n{'id':>8} {'w':>6} {'D_arc':>9} {'D_wheel':>9} {'x_hat':>10} {'arc-chord%':>10} "
          f"{'被覆':>6} {'env0':>5} {'v_min':>6} {'wz_max':>7} {'lat幅':>6} {'resid_mm':>8}")
    for o in obs_list:
        if not o.found:
            print(f"{o.section_id:>8} {o.weight:6.4f} {'-':>9} {'-':>9} {'-':>10} "
                  f"{'-':>10} {'-':>6} {'-':>5} {'-':>6} {'-':>7} {'-':>6} {'-':>8}  {o.reason}")
            continue
        print(f"{o.section_id:>8} {o.weight:6.4f} {o['d_arc_m']:9.3f} {o['d_wheel_m']:9.3f} "
              f"{o['x_hat_arc']:10.6f} {o['arc_chord_pct']:10.4f} {o['coverage']:6.3f} "
              f"{str(o['env_all_zero']):>5} {o['v_min']:6.2f} {o['wz_abs_max']:7.4f} "
              f"{o['lat_range_m']:6.3f} {o['ndt_step_resid_std_mm']:8.1f}")

    ok = [o for o in obs_list if o.found]
    if ok:
        x = [o["x_hat_arc"] for o in ok]
        w = [o.weight for o in ok]
        # ここの SE は **1 走行の区間ばらつき** で、V1 / V2 / V3 が見ている
        # 「走行間差の加重SE」(2 走行が要る、実測 0.0072%) とは別の量。
        print(f"\nルート平均 (長さ加重) {weighted_mean(x, w):.6f}   "
              f"区間ばらつきの加重SE {100 * weighted_se(x, np.asarray(w) / np.sum(w)):.4f}% "
              f"(走行内。走行間差の SE ではない)   実効独立本数 {n_eff_weights(w):.1f}")
    print(f"通過が取れた区間 {len(ok)} / {len(obs_list)}")
    return 0 if len(ok) == len(obs_list) else 1


def _guess_map(sections_path: Path, ss: sfsec.SectionSet) -> Optional[Path]:
    name = ss.meta.get("map_file") or "lanelet2_map.osm"
    cand = Path(sections_path).expanduser().parent / name
    return cand if cand.exists() else None


if __name__ == "__main__":
    raise SystemExit(main())
