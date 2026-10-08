#!/usr/bin/env python3
"""推定車速スケールファクタ (SF) の場所依存性を XY 地図上で可視化し、走行間再現性で定量化する。

`autoware_speed_scale_estimator` の実走で「地図上の場所によって推定 SF が系統的に変動し、
その変動が別時期の走行でも再現する」という観測が得られている。仮説は点群地図の局所スケール歪み
(eps_map) だが、「同じ場所なら同程度」という事実は**誤差が場所の関数であることしか示さず**、
タイヤ温度ドリフト・勾配スリップ・速度依存・NDT pitch バイアスといった対立仮説を棄却しない。

本スクリプトの目的は絵を描くことではなく、次の 4 点を데ータから決めることにある。

  1. 場所固定性は実在するか  … 2 走行のセル平均の一致度から、ノイズ床 B と場所効果 C を分離し
                                ICC = C^2/(C^2+B^2) と循環シフト置換検定の p 値を出す。
  2. それは交絡因子で説明できるか … v_wheel / 縦加速度 / pitch / 経過時間 / |w_z| /
                                     NDT 縦補正(符号つき) で回帰し、残差に対して ICC を再計算する。
  3. 場所効果の空間相関長 L_corr … 走行間クロス共分散 C(h) は 2 走行のノイズが独立なので
                                    全ラグでノイズフリー。減衰長がそのまま L_corr。
  4. そもそもノード実装のアーティファクトではないか
        v_pose は窓 [t_prev, t_curr] の平均だが v_wheel は t_curr の点サンプルなので、
        加減速中は  ratio ~= 1 - a*dt/(2*v_wheel)  のバイアスが乗る。
        a=0.5 m/s^2, v=16 m/s で -0.47 % ＝ 追っている 0.1〜0.3 % より大きい。
        固定ルートでは毎回同じ場所で加減速するので、これは**場所固定かつ再現性あり**に見える。
        そこで v_wheel も同じ窓で平均した ratio_matched を併記する。
        **ratio_matched で場所構造が消えるなら、地図歪みではなくノードの実装問題。**

ノード実装の要点 (ソース検証済み):
  * previous_pose_ はラッチで、更新成功時と TimeDifferenceTooLarge 時のみ前進する。
    したがって採択サンプルは**重複しない** 0.3 s 窓・最大 3.33 Hz。スライディング窓ではない。
    1 回の棄却は 2 ティック分の損失になる (次ティックは dt~0.6 > max_pose_lag 0.5 でラッチリセット)。
  * find_worst_ndt_correction は窓内 max に加え、窓外でも両端に最も近いサンプルを無条件に折り込む。
  * scale_factor / debug_info の stamp はタイマ時刻であって pose 時刻ではない。位置貼り付けには使えない。

使い方:

    python3 plot_speed_scale_factor_map.py --run bag_day1 --run bag_day2 -o sf_map.html

  --run は 1 走行。1 走行が複数 bag に分かれている場合は --run a,b,c とカンマ区切りにする
  ("N bag = N 走行" と取り違えないための明示指定)。bag なしで全パイプラインを検証するには
  --synthetic を使う (既知の場所効果・相関長・ノイズを注入して回収できるか確認する)。

出力:
  * 自己完結インタラクティブ HTML レポート (plotly を inline 同梱、CDN 参照なし)
  * セル単位 CSV (追加の回帰を bag 再パースなしでやるため)
  * 標準出力の統計レポート (HTML にも同じものが埋め込まれる)

関連: docs/localization/report/investigations/speed_scale_estimator_realtime_sf_feasibility.md
"""

from __future__ import annotations

import argparse
import html as html_lib
import json
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np
import pandas as pd

try:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    ROS_IMPORT_ERROR: Optional[Exception] = None
except ImportError as exc:  # ROS 2 を source していない場合。--synthetic なら不要。
    ROS_IMPORT_ERROR = exc

try:
    import plotly.graph_objects as go
    import plotly.io as pio
    from plotly.subplots import make_subplots

    PLOTLY_IMPORT_ERROR: Optional[Exception] = None
except ImportError as exc:
    PLOTLY_IMPORT_ERROR = exc


# --------------------------------------------------------------------------------------
# 定数
# --------------------------------------------------------------------------------------

DEFAULT_TOPICS: Dict[str, str] = {
    "pose": "/localization/pose_estimator/pose",
    "velocity": "/vehicle/status/velocity_status",
    "imu": "/sensing/imu/imu_data",
    "ndt": "/localization/pose_estimator/initial_to_result_relative_pose",
    "environment_id": "/localization/environment_adaptor/debug/environment_id",
    "scale_factor": "/sensing/speed_scale_estimator/scale_factor",
    "debug_info": "/sensing/speed_scale_estimator/debug_info",
}

# 棄却理由。ノードの UpdateFailureReason と同名にしてある。
REASON_ACCEPTED = "Accepted"

# debug_info の文言 → 上記の理由名。speed_scale_estimator_processor.cpp:70-128 と対応。
DEBUG_REASON_PREFIXES: Tuple[Tuple[str, str], ...] = (
    ("Pose is empty", "PoseEmpty"),
    ("IMU is empty", "ImuEmpty"),
    ("Velocity report is empty", "VelocityReportEmpty"),
    ("Waiting for next pose", "WaitingForNextPose"),
    ("Time difference is too large", "TimeDifferenceTooLarge"),
    ("Velocity report timestamp mismatch", "VelocityReportTimestampMismatch"),
    ("IMU timestamp mismatch", "ImuTimestampMismatch"),
    ("Angular velocity is too high", "AngularVelocityTooHigh"),
    ("Pose velocity is too high", "VelocityTooHigh"),
    ("Pose velocity is too low", "VelocityTooLow"),
    ("Wheel velocity is too small", "VelocityReportTooSmall"),
    ("NDT correction does not cover", "NdtStabilityUnavailable"),
    ("NDT correction is too large", "NdtCorrectionTooLarge"),
    ("Environment id is unavailable", "EnvironmentIdUnavailable"),
    ("Degenerate environment", "DegenerateEnvironment"),
)


def parse_debug_info(text: str) -> dict:
    """debug_info の 1 メッセージを理由名と数値に分解する。

    書式は speed_scale_estimator_processor.cpp:158-182 の fmt::format 出力そのまま。
    成功時は 8 行、失敗時は 2 行。
    """
    if text.startswith("Updated:"):
        out = {"reason": REASON_ACCEPTED}
        for line in text.splitlines()[1:]:
            key, _, val = line.partition(": ")
            try:
                if key == "Estimated speed scale factor":
                    out["scale_factor"] = float(val)
                elif key == "Velocity from pose":
                    out["v_pose"] = float(val)
                elif key == "Velocity from wheel":
                    out["v_wheel"] = float(val)
            except ValueError:
                pass
        return out
    body = text.split("\n", 1)[0].replace("Not updated: ", "")
    for prefix, name in DEBUG_REASON_PREFIXES:
        if body.startswith(prefix):
            return {"reason": name}
    return {"reason": "Unknown"}

# 配色は dataviz スキルの検証済みパレット。
# 系列色は all-pairs 検証を通る先頭 3 スロットのみ使う (blue / orange / aqua)。
# 発散スケールは blue <-> red、中点はニュートラルグレー。
THEMES: Dict[str, Dict[str, object]] = {
    "light": {
        "surface": "#fcfcfb",
        "page": "#f9f9f7",
        "text": "#0b0b0b",
        "text2": "#52514e",
        "muted": "#898781",
        "grid": "#e1e0d9",
        "axis": "#c3c2b7",
        "border": "rgba(11,11,11,0.10)",
        "traj": "#dcdbd4",
        "series": ["#2a78d6", "#eb6834", "#1baf7a"],
        "diverging": [
            [0.0, "#0d366b"],
            [0.25, "#2a78d6"],
            [0.5, "#f0efec"],
            [0.75, "#e34948"],
            [1.0, "#7a1f1e"],
        ],
    },
    "dark": {
        "surface": "#1a1a19",
        "page": "#0d0d0d",
        "text": "#ffffff",
        "text2": "#c3c2b7",
        "muted": "#898781",
        "grid": "#2c2c2a",
        "axis": "#383835",
        "border": "rgba(255,255,255,0.10)",
        "traj": "#33332f",
        "series": ["#3987e5", "#d95926", "#199e70"],
        "diverging": [
            [0.0, "#184f95"],
            [0.25, "#3987e5"],
            [0.5, "#383835"],
            [0.75, "#e66767"],
            [1.0, "#a83a3a"],
        ],
    },
}


# --------------------------------------------------------------------------------------
# パラメータ
# --------------------------------------------------------------------------------------


@dataclass
class GateParams:
    """ノードのゲート設定。既定値は config/speed_scale_estimator.yaml に一致させてある。"""

    update_interval: float = 0.3
    max_pose_lag: float = 0.5
    max_stamp_lag: float = 0.2
    sensor_buffer_duration: float = 1.0
    max_angular_velocity: float = 0.0105
    max_speed: float = 17.0
    min_speed: float = 6.0
    enable_ndt_stability_check: bool = True
    max_ndt_longitudinal_correction: float = 0.15
    max_ndt_lateral_correction: float = 0.15
    enable_degenerate_environment_check: bool = True
    allowed_environment_ids: Tuple[int, ...] = (0,)
    # ノードには存在しない、本スクリプト独自の追加ゲート (既定は無効)。
    max_accel: Optional[float] = None

    # KF (オフライン再現用)
    initial_speed_scale_factor: float = 1.0
    initial_speed_scale_factor_covariance: float = 0.05
    process_noise_covariance: float = 1.0e-6
    measurement_noise_covariance: float = 20.0


# --------------------------------------------------------------------------------------
# 幾何ユーティリティ
# --------------------------------------------------------------------------------------


def body_x_axis(q: Sequence[float]) -> Tuple[float, float, float]:
    """姿勢の body x 軸。ノードの utils.cpp body_x_axis() と同一。q は (x, y, z, w)。"""
    x, y, z, w = q
    return (
        1.0 - 2.0 * (y * y + z * z),
        2.0 * (x * y + w * z),
        2.0 * (x * z - w * y),
    )


def averaged_axis(qa: Sequence[float], qb: Sequence[float]) -> Optional[Tuple[float, float, float]]:
    """2 姿勢の body x 軸の正規化平均。ノードの calc_pose_velocity() と同一。"""
    ax, ay, az = body_x_axis(qa)
    bx, by, bz = body_x_axis(qb)
    ux, uy, uz = ax + bx, ay + by, az + bz
    norm = math.sqrt(ux * ux + uy * uy + uz * uz)
    if norm < 1e-12:
        return None  # 縮退: 2 つの方位が正反対
    return (ux / norm, uy / norm, uz / norm)


def yaw_pitch_to_quat(yaw: float, pitch: float) -> Tuple[float, float, float, float]:
    """ZYX オイラー角 (roll=0) から (x, y, z, w) クォータニオン。合成データ生成用。"""
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    return (-sy * sp, cy * sp, sy * cp, cy * cp)


# --------------------------------------------------------------------------------------
# bag 読み出し
# --------------------------------------------------------------------------------------


@dataclass
class RunStreams:
    """1 走行分の入力ストリーム。時刻は header stamp [s]、recv は bag 受信時刻 [s]。"""

    name: str
    pose_recv: np.ndarray = field(default_factory=lambda: np.empty(0))
    pose_t: np.ndarray = field(default_factory=lambda: np.empty(0))
    pose_p: np.ndarray = field(default_factory=lambda: np.empty((0, 3)))
    pose_q: np.ndarray = field(default_factory=lambda: np.empty((0, 4)))
    vel_recv: np.ndarray = field(default_factory=lambda: np.empty(0))
    vel_t: np.ndarray = field(default_factory=lambda: np.empty(0))
    vel_v: np.ndarray = field(default_factory=lambda: np.empty(0))
    imu_recv: np.ndarray = field(default_factory=lambda: np.empty(0))
    imu_t: np.ndarray = field(default_factory=lambda: np.empty(0))
    imu_wz: np.ndarray = field(default_factory=lambda: np.empty(0))
    ndt_recv: np.ndarray = field(default_factory=lambda: np.empty(0))
    ndt_t: np.ndarray = field(default_factory=lambda: np.empty(0))
    ndt_x: np.ndarray = field(default_factory=lambda: np.empty(0))
    ndt_y: np.ndarray = field(default_factory=lambda: np.empty(0))
    env_recv: np.ndarray = field(default_factory=lambda: np.empty(0))
    env_t: np.ndarray = field(default_factory=lambda: np.empty(0))
    env_id: np.ndarray = field(default_factory=lambda: np.empty(0, dtype=int))
    sf_v: np.ndarray = field(default_factory=lambda: np.empty(0))
    # debug_info は毎ティック publish されるので、その stamp が「ノードが実際に回したティック」。
    debug_t: np.ndarray = field(default_factory=lambda: np.empty(0))
    debug_rows: List[dict] = field(default_factory=list)
    available: Dict[str, bool] = field(default_factory=dict)


def _stamp_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def read_run(name: str, paths: Sequence[Path], topics: Dict[str, str], storage_id: str) -> RunStreams:
    """1 走行分の bag (複数可) を 1 パスで読み、必要トピックだけ取り出す。"""
    if ROS_IMPORT_ERROR is not None:
        sys.exit(
            f"error: ROS 2 環境が source されていません ({ROS_IMPORT_ERROR})。\n"
            "  source /opt/ros/humble/setup.bash && source <ws>/install/setup.bash を実行するか、"
            "--synthetic で合成データモードを使ってください。"
        )

    wanted = {v: k for k, v in topics.items()}
    buckets: Dict[str, list] = {k: [] for k in topics}
    seen_topics: set = set()

    for path in paths:
        if not path.exists():
            sys.exit(f"error: {path} が存在しません")
        storage_options = rosbag2_py.StorageOptions(uri=str(path))
        if storage_id:
            storage_options.storage_id = storage_id
        converter_options = rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        )
        reader = rosbag2_py.SequentialReader()
        reader.open(storage_options, converter_options)

        type_map = {t.name: t.type for t in reader.get_all_topics_and_types()}
        seen_topics |= set(type_map)
        present = [t for t in wanted if t in type_map]
        if topics["pose"] not in type_map:
            available = "\n  ".join(sorted(type_map))
            sys.exit(
                f"error: pose トピック {topics['pose']} が {path} にありません。"
                f"bag 内のトピック:\n  {available}"
            )
        msg_types = {t: get_message(type_map[t]) for t in present}
        reader.set_filter(rosbag2_py.StorageFilter(topics=present))

        while reader.has_next():
            topic, data, recv_ns = reader.read_next()
            key = wanted[topic]
            msg = deserialize_message(data, msg_types[topic])
            buckets[key].append((recv_ns * 1e-9, msg))

    run = RunStreams(name=name)
    run.available = {k: bool(buckets[k]) for k in topics}
    if not buckets["pose"]:
        sys.exit(f"error: {name}: pose メッセージが 0 件です")

    def recv_and_stamps(key: str, stamp_attr: str = "header"):
        rows = buckets[key]
        recv = np.array([r for r, _ in rows], dtype=float)
        if stamp_attr == "header":
            t = np.array([_stamp_sec(m.header.stamp) for _, m in rows], dtype=float)
        else:
            t = np.array([_stamp_sec(m.stamp) for _, m in rows], dtype=float)
        return recv, t, [m for _, m in rows]

    run.pose_recv, run.pose_t, poses = recv_and_stamps("pose")
    run.pose_p = np.array(
        [[m.pose.position.x, m.pose.position.y, m.pose.position.z] for m in poses], dtype=float
    )
    run.pose_q = np.array(
        [
            [m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w]
            for m in poses
        ],
        dtype=float,
    )

    if buckets["velocity"]:
        run.vel_recv, run.vel_t, msgs = recv_and_stamps("velocity")
        run.vel_v = np.array([m.longitudinal_velocity for m in msgs], dtype=float)
    if buckets["imu"]:
        run.imu_recv, run.imu_t, msgs = recv_and_stamps("imu")
        run.imu_wz = np.array([m.angular_velocity.z for m in msgs], dtype=float)
    if buckets["ndt"]:
        run.ndt_recv, run.ndt_t, msgs = recv_and_stamps("ndt")
        run.ndt_x = np.array([m.pose.position.x for m in msgs], dtype=float)
        run.ndt_y = np.array([m.pose.position.y for m in msgs], dtype=float)
    if buckets["environment_id"]:
        run.env_recv, run.env_t, msgs = recv_and_stamps("environment_id", stamp_attr="stamp")
        run.env_id = np.array([m.data for m in msgs], dtype=int)
    if buckets["scale_factor"]:
        run.sf_v = np.array([m.data for _, m in buckets["scale_factor"]], dtype=float)
    if buckets["debug_info"]:
        dt_ = np.array([_stamp_sec(m.stamp) for _, m in buckets["debug_info"]], dtype=float)
        rows_ = [parse_debug_info(m.data) for _, m in buckets["debug_info"]]
        # ティック格子と 1:1 で突き合わせるため stamp 昇順に揃えておく。
        order_ = np.argsort(dt_, kind="stable")
        run.debug_t = dt_[order_]
        run.debug_rows = [rows_[i] for i in order_]

    return run


# --------------------------------------------------------------------------------------
# ティック忠実エミュレータ
# --------------------------------------------------------------------------------------


class _Buffer:
    """ノードの deque バッファ相当。

    * header stamp が末尾より古いメッセージは破棄する (逆順ドロップ)
    * (末尾 - 先頭) が sensor_buffer_duration を超える間、先頭を捨てる
    """

    def __init__(self, duration: float) -> None:
        self.duration = duration
        self.t: List[float] = []
        self.payload: List[tuple] = []

    def push(self, t: float, payload: tuple) -> None:
        if self.t and t < self.t[-1]:
            return
        self.t.append(t)
        self.payload.append(payload)

    def trim(self) -> None:
        while self.t and (self.t[-1] - self.t[0]) > self.duration:
            self.t.pop(0)
            self.payload.pop(0)

    def nearest(self, target: float) -> Optional[Tuple[float, tuple]]:
        """絶対時刻差が最小の要素。ノードの find_nearest_*() と同じく線形走査・先頭優先。"""
        if not self.t:
            return None
        arr = np.asarray(self.t)
        idx = int(np.argmin(np.abs(arr - target)))
        return abs(arr[idx] - target), self.payload[idx]

    def worst_ndt(self, begin: float, end: float) -> Optional[Tuple[float, float, float, float]]:
        """utils.cpp find_worst_ndt_correction() と同一。

        窓内の max|x| / max|y| に加え、**窓外であっても**両端に最も近い 1 件ずつを無条件に折り込む。
        戻り値は (longitudinal, lateral, begin_stamp_diff, end_stamp_diff)。
        """
        if not self.t:
            return None
        arr = np.asarray(self.t)
        xs = np.array([p[0] for p in self.payload])
        ys = np.array([p[1] for p in self.payload])

        ib = int(np.argmin(np.abs(arr - begin)))
        ie = int(np.argmin(np.abs(arr - end)))
        inside = (arr >= begin) & (arr <= end)
        worst_long = float(np.max(np.abs(xs[inside]))) if inside.any() else 0.0
        worst_lat = float(np.max(np.abs(ys[inside]))) if inside.any() else 0.0
        worst_long = max(worst_long, abs(xs[ib]), abs(xs[ie]))
        worst_lat = max(worst_lat, abs(ys[ib]), abs(ys[ie]))
        return worst_long, worst_lat, abs(arr[ib] - begin), abs(arr[ie] - end)


def _local_interp(t: np.ndarray, v: np.ndarray, x: float) -> float:
    """t 上での v の線形内挿。全長走査を避けるため searchsorted で近傍だけを見る。"""
    if t.size == 0:
        return float("nan")
    i = int(np.searchsorted(t, x))
    lo, hi = max(0, i - 1), min(t.size, i + 2)
    return float(np.interp(x, t[lo:hi], v[lo:hi]))


def _window_mean(t: np.ndarray, v: np.ndarray, ta: float, tb: float) -> float:
    """[ta, tb] における v の時間平均 (端点は線形内挿、内部は台形則)。"""
    if t.size == 0 or tb <= ta:
        return float("nan")
    ia = int(np.searchsorted(t, ta, side="right"))
    ib = int(np.searchsorted(t, tb, side="left"))
    ts = np.concatenate(([ta], t[ia:ib], [tb]))
    vs = np.concatenate(([_local_interp(t, v, ta)], v[ia:ib], [_local_interp(t, v, tb)]))
    return float(np.trapz(vs, ts) / (tb - ta))


def make_tick_grid(run: RunStreams, gp: GateParams, source: str) -> Tuple[np.ndarray, str]:
    """ティック時刻の列を作る。

    `debug_info` は毎ティック publish される ([node.cpp:99](node.cpp)) ので、その stamp が
    そのまま「ノードが実際に回したティック」になる。これを使うとタイマの**位相**が厳密に一致する。
    位相が違うと各ティックで `poses.back()` に入る pose が変わり、ラッチ経由で棄却理由の配分が
    数 % ずれる (ゲートのバグではなく位相のずれ)。

    debug_info が無い bag では、全トピックの受信時刻の最小値から update_interval 刻みで並べる。
    この場合は位相が任意なので、記録値との件数照合は数 % ずれる前提で読むこと。
    """
    if source != "uniform" and run.debug_t.size > 1:
        return np.sort(run.debug_t), "debug_info"
    recv_pools = [run.pose_recv]
    for arr in (run.vel_recv, run.imu_recv, run.ndt_recv, run.env_recv):
        if arr.size:
            recv_pools.append(arr)
    t_start = float(min(a.min() for a in recv_pools))
    t_end = float(max(a.max() for a in recv_pools))
    return (
        np.arange(t_start + gp.update_interval, t_end + gp.update_interval, gp.update_interval),
        "uniform",
    )


def emulate_ticks(run: RunStreams, gp: GateParams, ticks: np.ndarray) -> pd.DataFrame:
    """ノードのタイマループを再現し、全ティックを 1 行として返す (棄却理由つき)。"""

    imu_buf = _Buffer(gp.sensor_buffer_duration)
    vel_buf = _Buffer(gp.sensor_buffer_duration)
    ndt_buf = _Buffer(gp.sensor_buffer_duration)
    env_buf = _Buffer(gp.sensor_buffer_duration)

    cur = {"pose": 0, "vel": 0, "imu": 0, "ndt": 0, "env": 0}
    prev_pose: Optional[int] = None
    rows: List[dict] = []

    def take(key: str, recv: np.ndarray, tick: float) -> Tuple[int, int]:
        lo = cur[key]
        hi = int(np.searchsorted(recv, tick, side="right"))
        cur[key] = hi
        return lo, hi

    for tick in ticks:
        lo, hi = take("pose", run.pose_recv, tick)
        for i in range(*take("imu", run.imu_recv, tick)):
            imu_buf.push(run.imu_t[i], (run.imu_wz[i],))
        for i in range(*take("vel", run.vel_recv, tick)):
            vel_buf.push(run.vel_t[i], (run.vel_v[i],))
        if gp.enable_ndt_stability_check:
            for i in range(*take("ndt", run.ndt_recv, tick)):
                ndt_buf.push(run.ndt_t[i], (run.ndt_x[i], run.ndt_y[i]))
        if gp.enable_degenerate_environment_check:
            for i in range(*take("env", run.env_recv, tick)):
                env_buf.push(run.env_t[i], (run.env_id[i],))
        imu_buf.trim()
        vel_buf.trim()
        ndt_buf.trim()
        env_buf.trim()

        def emit(reason: str, **extra) -> None:
            rows.append({"tick": tick, "accepted": reason == REASON_ACCEPTED, "reason": reason, **extra})

        if hi == lo:
            emit("PoseEmpty")
            continue
        if not imu_buf.t:
            emit("ImuEmpty")
            continue
        if not vel_buf.t:
            emit("VelocityReportEmpty")
            continue

        idx_curr = hi - 1
        if prev_pose is None:
            prev_pose = idx_curr
            emit("WaitingForNextPose")
            continue

        t_prev = run.pose_t[prev_pose]
        t_curr = run.pose_t[idx_curr]
        time_diff = t_curr - t_prev
        if time_diff > gp.max_pose_lag:
            prev_pose = idx_curr
            emit("TimeDifferenceTooLarge")
            continue

        axis = averaged_axis(run.pose_q[prev_pose], run.pose_q[idx_curr])
        if axis is None or abs(time_diff) < 1e-12:
            emit("DegenerateGeometry")
            continue
        d = run.pose_p[idx_curr] - run.pose_p[prev_pose]
        v_pose = float(np.dot(d, axis)) / time_diff

        near_vel = vel_buf.nearest(t_curr)
        if near_vel is None:
            emit("VelocityReportEmpty")
            continue
        if near_vel[0] > gp.max_stamp_lag:
            emit("VelocityReportTimestampMismatch")
            continue
        v_wheel = float(near_vel[1][0])

        near_imu = imu_buf.nearest(t_curr)
        if near_imu is None:
            emit("ImuEmpty")
            continue
        if near_imu[0] > gp.max_stamp_lag:
            emit("ImuTimestampMismatch")
            continue
        wz = float(near_imu[1][0])

        # 位置は棄却行にも付けておく (採択率マップに必要)。窓の代表点は中点。
        mid = 0.5 * (run.pose_p[prev_pose] + run.pose_p[idx_curr])
        geo = {
            "x": mid[0],
            "y": mid[1],
            "z": mid[2],
            "heading": math.atan2(axis[1], axis[0]),
            "pitch": math.asin(max(-1.0, min(1.0, -axis[2]))),
            "t": t_curr,
            "dt": time_diff,
            "v_pose": v_pose,
            "v_wheel": v_wheel,
            "yaw_rate": wz,
        }

        if abs(wz) > gp.max_angular_velocity:
            emit("AngularVelocityTooHigh", **geo)
            continue
        if v_pose > gp.max_speed:
            emit("VelocityTooHigh", **geo)
            continue
        if v_pose < gp.min_speed:
            emit("VelocityTooLow", **geo)
            continue
        if abs(v_wheel) < 1e-6:
            emit("VelocityReportTooSmall", **geo)
            continue

        ndt_long = ndt_lat = 0.0
        if gp.enable_ndt_stability_check:
            worst = ndt_buf.worst_ndt(t_prev, t_curr)
            if worst is None:
                emit("NdtStabilityUnavailable", **geo)
                continue
            ndt_long, ndt_lat, db, de = worst
            if db > gp.max_stamp_lag or de > gp.max_stamp_lag:
                emit("NdtStabilityUnavailable", **geo)
                continue
            if ndt_long > gp.max_ndt_longitudinal_correction or ndt_lat > gp.max_ndt_lateral_correction:
                emit("NdtCorrectionTooLarge", **geo)
                continue

        env_id = 0
        if gp.enable_degenerate_environment_check:
            near_env = env_buf.nearest(t_curr)
            if near_env is None or near_env[0] > gp.max_stamp_lag:
                emit("EnvironmentIdUnavailable", **geo)
                continue
            env_id = int(near_env[1][0])
            if env_id not in gp.allowed_environment_ids:
                emit("DegenerateEnvironment", **geo, environment_id=env_id)
                continue

        # ---- ここから先はノードが採択したサンプル。診断量を追加で計算する ----
        # v_wheel を v_pose と同じ窓で時間平均したもの。これが不偏なペア。
        v_wheel_win = _window_mean(run.vel_t, run.vel_v, t_prev, t_curr)
        # 縦加速度は車輪速の差分から。IMU の linear_acceleration.x は g*sin(pitch) を含むので使わない。
        a_long = (
            _local_interp(run.vel_t, run.vel_v, t_curr)
            - _local_interp(run.vel_t, run.vel_v, t_prev)
        ) / time_diff
        # NDT 縦補正の符号つき平均。ゲートは絶対値なので「小さいが片側に偏った補正」は通過する。
        if run.ndt_t.size:
            ia = int(np.searchsorted(run.ndt_t, t_prev, side="left"))
            ib = int(np.searchsorted(run.ndt_t, t_curr, side="right"))
            ndt_long_signed = (
                float(run.ndt_x[ia:ib].mean())
                if ib > ia
                else _local_interp(run.ndt_t, run.ndt_x, t_curr)
            )
        else:
            ndt_long_signed = float("nan")

        if gp.max_accel is not None and abs(a_long) > gp.max_accel:
            emit("AccelTooHigh", **geo)
            continue

        emit(
            REASON_ACCEPTED,
            **geo,
            v_wheel_win=v_wheel_win,
            a_long=a_long,
            # 予測されるサンプリング不整合アーティファクト [%]
            accel_bias_pred=-100.0 * a_long * time_diff / (2.0 * v_wheel) if v_wheel else float("nan"),
            ndt_long=ndt_long,
            ndt_lat=ndt_lat,
            ndt_long_signed=ndt_long_signed,
            environment_id=env_id,
        )
        prev_pose = idx_curr

    df = pd.DataFrame(rows)
    df["run"] = run.name
    if "t" in df:
        t0 = df["t"].min()
        df["t_since_start"] = df["t"] - t0
    acc = df[df["accepted"]].copy()
    if not acc.empty:
        acc["ratio_node"] = acc["v_pose"] / acc["v_wheel"]
        acc["ratio_matched"] = acc["v_pose"] / acc["v_wheel_win"]
        df.loc[acc.index, "ratio_node"] = acc["ratio_node"]
        df.loc[acc.index, "ratio_matched"] = acc["ratio_matched"]
    return df


# --------------------------------------------------------------------------------------
# 合成データ (自己テスト用)
# --------------------------------------------------------------------------------------


def make_synthetic_run(
    name: str,
    sf_vehicle: float,
    seed: int,
    *,
    patch_amplitude: float = 0.003,
    patch_length: float = 250.0,
    laps: float = 2.0,
    pose_noise: float = 0.02,
) -> Tuple[RunStreams, float]:
    """既知の場所効果を注入した合成走行を生成する。

    経路は角丸長方形 (直線とカーブが混在するのでゲートも一緒に検証できる)。
    * 場所効果  eps_map(s): 弧長 patch_length ごとの矩形パッチ ±patch_amplitude
    * 速度      v(s) は弧長の関数なので、加減速も**場所固定**になる
                → サンプリング不整合アーティファクトを意図的に再現する
    * v_wheel = v_true / sf_vehicle なので真の ratio は sf_vehicle * (1 + eps_map(s))

    戻り値は (ストリーム, 注入した場所効果の標準偏差 [%])。
    """
    rng = np.random.default_rng(seed)
    straight, radius = 600.0, 60.0
    arc_len = 0.5 * math.pi * radius

    # 角丸長方形を「直線 → 左 90° 弧」×4 として、始点・始方位つきの区間表に展開しておく。
    segments: List[dict] = []
    x, y, psi, s0 = 0.0, 0.0, 0.0, 0.0
    for leg in (straight, straight * 0.5, straight, straight * 0.5):
        segments.append({"kind": "line", "s0": s0, "len": leg, "x": x, "y": y, "psi": psi})
        x += leg * math.cos(psi)
        y += leg * math.sin(psi)
        s0 += leg
        segments.append({"kind": "arc", "s0": s0, "len": arc_len, "x": x, "y": y, "psi": psi})
        cx, cy = x - radius * math.sin(psi), y + radius * math.cos(psi)
        psi += math.pi / 2
        x, y = cx + radius * math.sin(psi), cy - radius * math.cos(psi)
        s0 += arc_len
    perimeter = s0
    seg_starts = np.array([sg["s0"] for sg in segments])

    def route(s: float) -> Tuple[float, float, float]:
        """周長 perimeter の角丸長方形上の点と接線方位。"""
        u = s % perimeter
        i = int(np.searchsorted(seg_starts, u, side="right")) - 1
        sg = segments[i]
        d = u - sg["s0"]
        if sg["kind"] == "line":
            return sg["x"] + d * math.cos(sg["psi"]), sg["y"] + d * math.sin(sg["psi"]), sg["psi"]
        cx = sg["x"] - radius * math.sin(sg["psi"])
        cy = sg["y"] + radius * math.cos(sg["psi"])
        p = sg["psi"] + d / radius
        return cx + radius * math.sin(p), cy - radius * math.cos(p), p

    def eps_map(s: float) -> float:
        """矩形パッチ状の地図歪み。相関長 = patch_length。"""
        return patch_amplitude * (1.0 if int((s % perimeter) // patch_length) % 2 == 0 else -1.0)

    def speed(s: float) -> float:
        return 11.5 + 4.0 * math.sin(2.0 * math.pi * (s % perimeter) / 700.0)

    def pitch_of(s: float) -> float:
        return 0.03 * math.sin(2.0 * math.pi * (s % perimeter) / 1100.0)

    dt = 0.1
    n = int(laps * perimeter / 11.5 / dt)
    s_true = 0.0
    s_map = 0.0
    z = 0.0
    t0 = 1.7e9 + seed * 1e4
    pose_t, pose_p, pose_q = [], [], []
    vel_t, vel_v = [], []
    imu_t, imu_wz = [], []
    ndt_t, ndt_x, ndt_y = [], [], []
    env_t, env_id = [], []
    eps_seen: List[float] = []

    prev_psi = 0.0
    for k in range(n):
        t = t0 + k * dt
        v = speed(s_true)
        e = eps_map(s_true)
        eps_seen.append(e)
        x, y, psi = route(s_map)
        pit = pitch_of(s_true)
        pose_t.append(t)
        pose_p.append(
            [x + rng.normal(0.0, pose_noise), y + rng.normal(0.0, pose_noise), z + rng.normal(0.0, pose_noise)]
        )
        pose_q.append(yaw_pitch_to_quat(psi, pit))
        # 車輪速は真の車速をスケールしたもの。SF_true = v_pose/v_wheel = sf_vehicle*(1+eps)
        vel_t.append(t)
        vel_v.append(v / sf_vehicle)
        imu_t.append(t)
        dpsi = ((psi - prev_psi + math.pi) % (2.0 * math.pi)) - math.pi if k else 0.0
        imu_wz.append(dpsi / dt)
        ndt_t.append(t)
        ndt_x.append(0.02 * math.sin(2.0 * math.pi * s_true / 400.0) + rng.normal(0.0, 0.01))
        ndt_y.append(rng.normal(0.0, 0.01))
        env_t.append(t)
        env_id.append(0)

        prev_psi = psi
        # 地図上の進み方は (1+eps) 倍。これが v_pose に効く。
        s_true += v * dt
        s_map += v * dt * (1.0 + e)
        z += v * dt * math.sin(pit)

    run = RunStreams(name=name)
    run.pose_t = np.array(pose_t)
    run.pose_recv = run.pose_t.copy()
    run.pose_p = np.array(pose_p)
    run.pose_q = np.array(pose_q)
    run.vel_t = np.array(vel_t)
    run.vel_recv = run.vel_t.copy()
    run.vel_v = np.array(vel_v)
    run.imu_t = np.array(imu_t)
    run.imu_recv = run.imu_t.copy()
    run.imu_wz = np.array(imu_wz)
    run.ndt_t = np.array(ndt_t)
    run.ndt_recv = run.ndt_t.copy()
    run.ndt_x = np.array(ndt_x)
    run.ndt_y = np.array(ndt_y)
    run.env_t = np.array(env_t)
    run.env_recv = run.env_t.copy()
    run.env_id = np.array(env_id, dtype=int)
    run.available = {k: True for k in DEFAULT_TOPICS}
    run.available["scale_factor"] = False
    run.available["debug_info"] = False
    return run, float(np.std(eps_seen) * 100.0)


# --------------------------------------------------------------------------------------
# 空間ビニング
# --------------------------------------------------------------------------------------


def assign_cells(
    df: pd.DataFrame, cell_xy: float, cell_z: float, split_direction: bool
) -> pd.DataFrame:
    """全走行共通の固定原点でセルを割り当てる。

    原点を走行ごとの min から取ると格子がずれて差分マップが壊れるので、必ず全走行の min を使う。
    方向分割はセル内の最初のサンプルの方位を基準に sign(dot) で 2 分割する
    (固定方位セクタは継ぎ目が恣意的になるので使わない)。

    地図スケール歪みは進行方向の反転に対して対称だが、勾配スリップと NDT pitch バイアスは
    符号が反転し、タイヤ温度は時間の関数で方向に依らない。逆走はこれらの識別子なので、
    素の 2D 格子が往復を 1 セルに潰すとその情報が失われる。
    """
    ox = math.floor(df["x"].min() / cell_xy) * cell_xy
    oy = math.floor(df["y"].min() / cell_xy) * cell_xy
    oz = math.floor(df["z"].min() / cell_z) * cell_z
    out = df.sort_values(["run", "t"], kind="stable").copy()
    out["ix"] = np.floor((out["x"] - ox) / cell_xy).astype(int)
    out["iy"] = np.floor((out["y"] - oy) / cell_xy).astype(int)
    out["iz"] = np.floor((out["z"] - oz) / cell_z).astype(int)

    out["hx"] = np.cos(out["heading"])
    out["hy"] = np.sin(out["heading"])
    if split_direction:
        # 基準方位は全走行を通した最初のサンプル (走行順・時刻順で決定論的)。
        base = out.groupby(["ix", "iy", "iz"], sort=False)[["hx", "hy"]].transform("first")
        dot = out["hx"] * base["hx"] + out["hy"] * base["hy"]
        out["dir"] = np.where(dot >= 0.0, 0, 1)
    else:
        out["dir"] = 0
    out["cell"] = (
        out["ix"].astype(str)
        + "_"
        + out["iy"].astype(str)
        + "_"
        + out["iz"].astype(str)
        + "_"
        + out["dir"].astype(str)
    )
    return out


PASS_MEAN_COLS = [
    "x", "y", "z", "hx", "hy", "v_wheel", "a_long", "accel_bias_pred", "pitch",
    "ndt_long_signed", "t_since_start",
]
CELL_MEAN_COLS = PASS_MEAN_COLS + ["ratio_node", "ratio_matched", "yaw_rate"]


def aggregate_cells(
    df: pd.DataFrame, min_passes: int, min_samples_per_pass: int, pass_gap: float
) -> Tuple[pd.DataFrame, pd.DataFrame]:
    """パス単位に集約してからセル平均を取る。

    独立の単位はサンプルではなく**パス**である。25 m セルは 3.33 Hz で約 5 サンプルだが、
    それらは 1 回・1.6 s の通過に由来する 1 つの物理観測で、NDT 誤差の相関時間はそれより
    ずっと長い。したがって n_eff は 5 ではなく 1。件数ベースの標準誤差は意味を持たない。

    セル代表値は平均比ではなく sum(v_pose*v_wheel)/sum(v_wheel^2) を使う。
    KF の観測モデル v_pose = x*v_wheel + N(0,R) (R 一定) の ML 推定量であり、KF が収束する先と一致する。
    """
    d = df.sort_values(["run", "cell", "t"], kind="stable").copy()
    key_change = (d["run"] != d["run"].shift()) | (d["cell"] != d["cell"].shift())
    gap = d["t"].diff() > pass_gap
    d["pass_id"] = (key_change | gap).cumsum()

    d["pw_node"] = d["v_pose"] * d["v_wheel"]
    d["ww_node"] = d["v_wheel"] ** 2
    d["pw_matched"] = d["v_pose"] * d["v_wheel_win"]
    d["ww_matched"] = d["v_wheel_win"] ** 2
    d["abs_yaw_rate"] = d["yaw_rate"].abs()

    agg = {c: (c, "mean") for c in PASS_MEAN_COLS}
    agg.update(
        run=("run", "first"),
        cell=("cell", "first"),
        ix=("ix", "first"),
        iy=("iy", "first"),
        iz=("iz", "first"),
        dir=("dir", "first"),
        n=("t", "size"),
        z_max=("z", "max"),
        z_min=("z", "min"),
        yaw_rate=("abs_yaw_rate", "mean"),
        pw_node=("pw_node", "sum"),
        ww_node=("ww_node", "sum"),
        pw_matched=("pw_matched", "sum"),
        ww_matched=("ww_matched", "sum"),
    )
    per_pass = d.groupby("pass_id", sort=False).agg(**agg)
    per_pass = per_pass[per_pass["n"] >= min_samples_per_pass]
    if per_pass.empty:
        return per_pass, per_pass
    per_pass["ratio_node"] = per_pass["pw_node"] / per_pass["ww_node"].replace(0.0, np.nan)
    per_pass["ratio_matched"] = per_pass["pw_matched"] / per_pass["ww_matched"].replace(0.0, np.nan)
    per_pass["z_range"] = per_pass["z_max"] - per_pass["z_min"]

    grouped = per_pass.groupby(["run", "cell"], sort=False)
    cells = grouped[CELL_MEAN_COLS].mean()
    cells["n_passes"] = grouped.size()
    cells["n_samples"] = grouped["n"].sum()
    cells["z_range"] = grouped["z_range"].max()
    # パス数 1 のセルでは SE は未定義になる。それが正しい (だから走行間推定量が要る)。
    cells["se_node"] = grouped["ratio_node"].std(ddof=1) / np.sqrt(grouped.size())
    cells = cells.join(grouped[["ix", "iy", "iz", "dir"]].first()).reset_index()
    # 方位はベクトル平均から復元する (角度の算術平均は ±pi をまたぐと壊れる)。
    cells["heading"] = np.arctan2(cells["hy"], cells["hx"])
    cells["pitch_deg"] = np.degrees(cells["pitch"])
    return cells[cells["n_passes"] >= min_passes].copy(), per_pass


def split_half_cells(per_pass: pd.DataFrame, value: str = "ratio_node") -> Optional[pd.DataFrame]:
    """走行が 1 本しかないときの代替。各セルのパスを奇数/偶数に分けて 2 系列を作る。

    これはノイズ床の**下界**でしかない。同一走行内の分割なので、パス間・日間に効く誤差
    (タイヤ温度、気圧、地図の別セッション境界) を丸ごと取りこぼす。
    """
    pp = per_pass.copy()
    pp["half"] = pp.groupby(["run", "cell"], sort=False).cumcount() % 2
    wide = pp.pivot_table(index="cell", columns="half", values=value, aggfunc="mean")
    if 0 not in wide or 1 not in wide:
        return None
    wide = wide[[0, 1]].dropna()
    if len(wide) < 8:
        return None
    return wide - wide.median()


# --------------------------------------------------------------------------------------
# 弧長投影
# --------------------------------------------------------------------------------------


def build_reference(x: np.ndarray, y: np.ndarray, step: float) -> pd.DataFrame:
    """基準ポリライン。step ごとに間引き、累積弧長と接線方位を持たせる。"""
    keep = [0]
    acc = 0.0
    for i in range(1, len(x)):
        acc += math.hypot(x[i] - x[i - 1], y[i] - y[i - 1])
        if acc >= step:
            keep.append(i)
            acc = 0.0
    rx, ry = x[keep], y[keep]
    ds = np.concatenate(([0.0], np.hypot(np.diff(rx), np.diff(ry))))
    psi = np.arctan2(np.gradient(ry), np.gradient(rx))
    return pd.DataFrame({"x": rx, "y": ry, "s": np.cumsum(ds), "psi": psi})


def project_arclength(
    df: pd.DataFrame, ref: pd.DataFrame, lateral_gate: float, k: int = 12
) -> Tuple[np.ndarray, float]:
    """サンプルを基準ポリラインに投影して弧長 s を与える。

    素朴な最近傍だと自己交差・再訪でブランチ間を勝手に飛ぶので、
    (a) 横方向ゲート、(b) 方位一致ゲート、(c) 走行内での s の連続性制約 を掛ける。
    基準ポリラインの刻みを細かく (既定 2 m) 取ってあるので、頂点距離をそのまま横距離として使う。

    連続性制約は「走行ごとに、通過時刻順」で掛ける。**セル集約後ではなくサンプルに対して**
    掛けること。集約後の代表時刻で歩かせると、周回コースで走行ごとに別の周に着地して
    同じセルに違う s が付き、重ね書きもバリオグラムも壊れる。

    戻り値は (s, 棄却率)。棄却された行は NaN。
    """
    from scipy.spatial import cKDTree

    tree = cKDTree(np.column_stack([ref["x"], ref["y"]]))
    pts = np.column_stack([df["x"].to_numpy(), df["y"].to_numpy()])
    kk = min(k, len(ref))
    dist, idx = tree.query(pts, k=kk)
    if kk == 1:
        dist, idx = dist[:, None], idx[:, None]

    ref_s = ref["s"].to_numpy()
    ref_psi = ref["psi"].to_numpy()
    head = df["heading"].to_numpy()
    runs = df["run"].to_numpy()
    order_key = df["t" if "t" in df else "t_since_start"].to_numpy()

    s_out = np.full(len(df), np.nan)
    pos = np.arange(len(df))
    for run in pd.unique(runs):
        sel = pos[runs == run]
        sel = sel[np.argsort(order_key[sel], kind="stable")]
        s_prev: Optional[float] = None
        for j in sel:
            cand_i, cand_d = idx[j], dist[j]
            ok = cand_d <= lateral_gate
            dpsi = np.abs(((ref_psi[cand_i] - head[j]) + math.pi) % (2 * math.pi) - math.pi)
            ok &= dpsi < math.pi / 2
            if not ok.any():
                continue
            cs = ref_s[cand_i][ok]
            pick = cs[np.argmin(cand_d[ok]) if s_prev is None else np.argmin(np.abs(cs - s_prev))]
            s_out[j] = pick
            s_prev = float(pick)
    return s_out, float(np.mean(np.isnan(s_out)))


# --------------------------------------------------------------------------------------
# 統計
# --------------------------------------------------------------------------------------


@dataclass
class ReproStats:
    n_cells: int
    a_spread: float
    b_noise: float
    c_place: float
    snr: float
    icc: float
    pearson_r: float
    tls_slope: float
    p_value: Optional[float] = None
    null_r95: Optional[float] = None
    resolved: bool = True
    label: str = ""


def reproducibility_stats(m1: np.ndarray, m2: np.ndarray, label: str = "") -> ReproStats:
    """2 系列のセル平均から、場所効果 C とノイズ床 B を分離する。

    m_c^(r) = mu + b_r + p_c + e_c^(r) とモデル化すると、差 d_c = m2 - m1 で場所効果 p_c は
    厳密に消える。したがって**サンプル内相関について何も仮定せずに**ノイズ床が推定できる
    (サンプル相関・NDT 誤差相関・量子化をすべて吸収する)。

        A   = std_c(mean_c)             観測された走行間セル間ばらつき
        B   = sqrt(var_c(d_c)/2)        1 走行あたりのセル平均ノイズ床
        C   = sqrt(max(0, A^2 - B^2/2)) 再現する場所効果
        ICC = C^2/(C^2+B^2)             減衰補正した期待 Pearson r

    一元配置分散分析は使わない。固定ルートでは時間と場所が交絡しているので、
    緩やかにドリフトする信号 (＝棄却したいタイヤ温度仮説そのもの) でも有意になってしまう。
    """
    mean_c = 0.5 * (m1 + m2)
    d = m2 - m1
    a = float(np.std(mean_c, ddof=1))
    b = float(math.sqrt(max(0.0, np.var(d, ddof=1) / 2.0)))
    c2 = a * a - b * b / 2.0
    c = float(math.sqrt(max(0.0, c2)))
    snr = c / b if b > 0 else float("inf")
    icc = c * c / (c * c + b * b) if (c * c + b * b) > 0 else float("nan")
    r = float(np.corrcoef(m1, m2)[0, 1]) if len(m1) > 2 else float("nan")

    # 両軸に同程度のノイズがあるので OLS 傾きはゼロ方向に減衰する。主軸 (Deming/TLS) を使う。
    sxx = float(np.var(m1, ddof=1))
    syy = float(np.var(m2, ddof=1))
    sxy = float(np.cov(m1, m2, ddof=1)[0, 1])
    tls = (
        (syy - sxx + math.sqrt((syy - sxx) ** 2 + 4.0 * sxy * sxy)) / (2.0 * sxy)
        if abs(sxy) > 1e-15
        else float("nan")
    )
    return ReproStats(
        n_cells=len(m1),
        a_spread=a,
        b_noise=b,
        c_place=c,
        snr=snr,
        icc=icc,
        pearson_r=r,
        tls_slope=tls,
        resolved=c2 > 0.0,
        label=label,
    )


def circular_shift_test(m1: np.ndarray, m2: np.ndarray, n_perm: int, seed: int = 0) -> Tuple[float, float]:
    """弧長順に並べたセル系列を巡回シフトして帰無分布を作る。

    セルは空間自己相関しているので n_cells に基づく Fisher-z は大幅な過大評価になる。
    巡回シフトは各走行の自己相関を保ったまま**場所の対応だけ**を壊すので、これが正しい帰無仮説。
    戻り値は (p 値, 帰無 r の 95 パーセンタイル)。
    """
    n = len(m1)
    if n < 8:
        return float("nan"), float("nan")
    rng = np.random.default_rng(seed)
    obs = float(np.corrcoef(m1, m2)[0, 1])
    shifts = rng.integers(1, n, size=n_perm)
    null = np.array([np.corrcoef(m1, np.roll(m2, int(s)))[0, 1] for s in shifts])
    p = float((np.sum(null >= obs) + 1) / (n_perm + 1))
    return p, float(np.percentile(null, 95))


def cross_variogram(
    s_bins: np.ndarray, p1: np.ndarray, p2: np.ndarray, bin_width: float, max_lag_bins: int
) -> Tuple[np.ndarray, np.ndarray]:
    """走行間クロス共分散 C(h)。2 走行のノイズは独立なので h=0 を含む全ラグでノイズフリー。

    C(h)/C(0) の減衰長が場所効果の空間相関長 L_corr。
    短い (数十 m のパッチ状) ならリアルタイム SF はルート平均より悪化し、
    長い (km スケール) なら外挿がそこそこ当たる。
    """
    mu1, mu2 = np.nanmean(p1), np.nanmean(p2)
    a, b = p1 - mu1, p2 - mu2
    lags, cov = [], []
    for h in range(max_lag_bins + 1):
        if h == 0:
            v = a * b
        else:
            v = np.concatenate([a[:-h] * b[h:], a[h:] * b[:-h]])
        m = np.isfinite(v)
        if m.sum() < 5:
            break
        lags.append(h * bin_width)
        cov.append(float(v[m].mean()))
    return np.array(lags), np.array(cov)


def ols_with_ci(
    y: np.ndarray, x: np.ndarray, names: Sequence[str]
) -> Tuple[pd.DataFrame, float, np.ndarray]:
    """標準化済み予測子に対する OLS。係数を「%/1 sigma」で 95% CI つきに返す。"""
    n, k = x.shape
    xd = np.column_stack([np.ones(n), x])
    beta, *_ = np.linalg.lstsq(xd, y, rcond=None)
    resid = y - xd @ beta
    dof = max(1, n - k - 1)
    s2 = float(resid @ resid) / dof
    xtx_inv = np.linalg.pinv(xd.T @ xd)
    se = np.sqrt(np.maximum(0.0, np.diag(xtx_inv) * s2))
    ss_tot = float(np.sum((y - y.mean()) ** 2))
    r2 = 1.0 - float(resid @ resid) / ss_tot if ss_tot > 0 else float("nan")
    return (
        pd.DataFrame(
            {
                "name": list(names),
                "coef": beta[1:],
                "lo": beta[1:] - 1.96 * se[1:],
                "hi": beta[1:] + 1.96 * se[1:],
            }
        ),
        r2,
        resid,
    )


def newey_west_neff(resid: np.ndarray, max_lag: int = 10) -> float:
    """Newey-West による経験的な有効標本数。素朴な SE がどれだけ楽観的かを示すために出す。"""
    n = len(resid)
    if n < max_lag + 2:
        return float(n)
    r = resid - resid.mean()
    var = float(r @ r) / n
    if var <= 0:
        return float(n)
    factor = 1.0
    for k in range(1, max_lag + 1):
        rho = float(r[:-k] @ r[k:]) / (n * var)
        factor += 2.0 * (1.0 - k / (max_lag + 1)) * rho
    return float(n / max(1e-6, factor))


def replay_kf(accepted: pd.DataFrame, gp: GateParams, q: Optional[float] = None) -> np.ndarray:
    """ノードの KF をオフライン再現する。P=P+Q; H=v_wheel; S=H^2P+R; K=PH/S; x+=K(z-Hx); P=(1-KH)P"""
    q_val = gp.process_noise_covariance if q is None else q
    x = gp.initial_speed_scale_factor
    p = gp.initial_speed_scale_factor_covariance
    out = np.empty(len(accepted))
    for i, (z, h) in enumerate(zip(accepted["v_pose"].to_numpy(), accepted["v_wheel"].to_numpy())):
        p = p + q_val
        s = h * h * p + gp.measurement_noise_covariance
        k = p * h / s
        x = x + k * (z - h * x)
        p = (1.0 - k * h) * p
        out[i] = x
    return out


# --------------------------------------------------------------------------------------
# 作図
# --------------------------------------------------------------------------------------


def _axis_style(theme: Dict[str, object], title: str = "", zeroline: bool = True) -> dict:
    return dict(
        title=dict(text=title, font=dict(size=12, color=theme["text2"])),
        gridcolor=theme["grid"],
        griddash="solid",
        zeroline=zeroline,
        zerolinewidth=1,
        zerolinecolor=theme["axis"],
        linecolor=theme["axis"],
        tickfont=dict(size=11, color=theme["muted"]),
        ticks="outside",
        ticklen=4,
        tickcolor=theme["axis"],
    )


def _origin_label(axis: str, origin: float) -> str:
    """地図座標は 5〜6 桁なので原点を引いて描く。原点の符号を吸収してラベルにする。"""
    return f"{axis} {'+' if origin < 0 else '−'} {abs(origin):.0f} [m]"


def _base_layout(theme: Dict[str, object], title: str, height: int) -> dict:
    return dict(
        title=dict(text=title, font=dict(size=15, color=theme["text"]), x=0.0, xanchor="left"),
        paper_bgcolor=theme["surface"],
        plot_bgcolor=theme["surface"],
        font=dict(family='system-ui, -apple-system, "Segoe UI", sans-serif', color=theme["text2"]),
        height=height,
        margin=dict(l=64, r=24, t=64, b=56),
        legend=dict(
            font=dict(size=11, color=theme["text2"]),
            bgcolor="rgba(0,0,0,0)",
            orientation="h",
            yanchor="bottom",
            y=1.02,
            xanchor="right",
            x=1.0,
        ),
        hoverlabel=dict(font=dict(family='system-ui, -apple-system, "Segoe UI", sans-serif', size=11)),
    )


CELL_HOVER = (
    "<b>%{customdata[0]}</b><br>"
    "偏差: %{marker.color:+.3f} %<br>"
    "パス数: %{customdata[1]} / サンプル: %{customdata[2]}<br>"
    "SE: %{customdata[3]:.3f} %<br>"
    "v_wheel: %{customdata[4]:.2f} m/s   a: %{customdata[5]:+.3f} m/s²<br>"
    "予測 a アーティファクト: %{customdata[6]:+.3f} %<br>"
    "pitch: %{customdata[7]:+.2f}°   NDT 縦(符号): %{customdata[8]:+.3f} m<br>"
    "採択率: %{customdata[9]:.0%}   弧長: %{customdata[10]:.0f} m"
    "<extra></extra>"
)


def _cell_customdata(cells: pd.DataFrame) -> np.ndarray:
    return np.column_stack(
        [
            cells["run"].to_numpy(),
            cells["n_passes"].to_numpy(),
            cells["n_samples"].to_numpy(),
            np.nan_to_num(cells["se_node"].to_numpy() * 100.0, nan=0.0),
            cells["v_wheel"].to_numpy(),
            cells["a_long"].to_numpy(),
            cells["accel_bias_pred"].to_numpy(),
            np.degrees(cells["pitch"].to_numpy()),
            cells["ndt_long_signed"].to_numpy(),
            cells["accept_rate"].to_numpy(),
            cells["s"].to_numpy(),
        ]
    )


def _ratio_panel_title(col: str, run: str) -> str:
    kind = "ratio_node (ノード実装)" if col == "anom_node" else "ratio_matched (窓を揃えた比)"
    return f"{run} — {kind}"


def _coloraxis_layout(theme: Dict[str, object], clim: float, title: str = "偏差 [%]") -> dict:
    return dict(
        colorscale=theme["diverging"],
        cmin=-clim,
        cmax=clim,
        colorbar=dict(
            title=dict(text=title, side="right", font=dict(size=11, color=theme["text2"])),
            tickfont=dict(size=10, color=theme["muted"]),
            thickness=12,
            len=0.8,
            outlinewidth=0,
        ),
    )


def figure_xy_map(
    cells: pd.DataFrame,
    traj: Dict[str, Tuple[np.ndarray, np.ndarray]],
    runs: List[str],
    ratio_cols: List[str],
    origin: Tuple[float, float],
    theme: Dict[str, object],
    clim: float,
    marker_size: float,
    center_desc: str,
) -> "go.Figure":
    """メイン図。行 = ratio 種別、列 = 走行。共有カラースケール・等アスペクト・連動ズーム。"""
    ncol, nrow = len(runs), len(ratio_cols)
    titles = [_ratio_panel_title(c, r) for c in ratio_cols for r in runs]
    fig = make_subplots(
        rows=nrow, cols=ncol, subplot_titles=titles, horizontal_spacing=0.05, vertical_spacing=0.09
    )
    ox, oy = origin

    for ri, col in enumerate(ratio_cols, start=1):
        for ci, run in enumerate(runs, start=1):
            tx, ty = traj[run]
            fig.add_trace(
                go.Scattergl(
                    x=tx - ox,
                    y=ty - oy,
                    mode="lines",
                    line=dict(color=theme["traj"], width=1),
                    hoverinfo="skip",
                    showlegend=False,
                    meta={"theme_role": "traj"},
                ),
                row=ri,
                col=ci,
            )
            sub = cells[cells["run"] == run]
            if sub.empty:
                continue
            fig.add_trace(
                go.Scattergl(
                    x=sub["x"] - ox,
                    y=sub["y"] - oy,
                    mode="markers",
                    marker=dict(
                        symbol="square",
                        size=marker_size,
                        color=sub[col] * 100.0,
                        coloraxis="coloraxis",
                        line=dict(width=0),
                    ),
                    customdata=_cell_customdata(sub),
                    hovertemplate=CELL_HOVER,
                    showlegend=False,
                ),
                row=ri,
                col=ci,
            )

    layout = _base_layout(
        theme,
        f"SF の場所依存性マップ（{center_desc}からの偏差）",
        height=340 * nrow + 120,
    )
    layout["coloraxis"] = _coloraxis_layout(theme, clim)
    fig.update_layout(**layout)

    for i in range(1, nrow * ncol + 1):
        xa = "xaxis" if i == 1 else f"xaxis{i}"
        ya = "yaxis" if i == 1 else f"yaxis{i}"
        last_row = i > (nrow - 1) * ncol
        first_col = (i - 1) % ncol == 0
        fig.layout[xa].update(
            _axis_style(theme, _origin_label("easting", ox) if last_row else "", zeroline=False),
            constrain="domain",
        )
        fig.layout[ya].update(
            _axis_style(theme, _origin_label("northing", oy) if first_col else "", zeroline=False),
            # 等アスペクト。constrain="domain" にすると、レンジを広げるのではなく
            # 描画領域のほうを縮めて比を合わせるので、余白が出ない。
            scaleanchor=xa.replace("axis", ""),
            scaleratio=1.0,
            constrain="domain",
        )
        # 全パネルの x を連動させる (y は scaleanchor 経由で追随するので連動ズームになる)。
        if i > 1:
            fig.layout[xa].update(matches="x")
    for ann in fig.layout.annotations:
        ann.font.size = 12
        ann.font.color = theme["text2"]
    return fig


def _scene_axis(theme: Dict[str, object], title: str) -> dict:
    return dict(
        title=dict(text=title, font=dict(size=11, color=theme["text2"])),
        backgroundcolor=theme["surface"],
        gridcolor=theme["grid"],
        showbackground=True,
        zerolinecolor=theme["axis"],
        tickfont=dict(size=10, color=theme["muted"]),
        showspikes=False,
    )


def _polyline_xyz(
    sub: pd.DataFrame,
    value_col: str,
    ox: float,
    oy: float,
    jump_m: float,
    *,
    z_fn: Optional[Callable[[float], float]] = None,
    order_by: str = "s",
    group_col: Optional[str] = "dir",
) -> Tuple[List[Optional[float]], List[Optional[float]], List[Optional[float]]]:
    """折れ線 XYZ。大きな XY 跳びで NaN を入れて線を切る。

    order_by='s' なら弧長順（必要なら group_col で分割）。
    order_by='t' なら時刻順（フィルタ後 SF の連続性を保つ）。
    z_fn 既定は値×100（偏差→[%]）。
    """
    xs: List[Optional[float]] = []
    ys: List[Optional[float]] = []
    zs: List[Optional[float]] = []
    if sub.empty or value_col not in sub.columns:
        return xs, ys, zs
    transform = z_fn if z_fn is not None else (lambda v: float(v) * 100.0)

    if order_by == "t" and "t" in sub.columns:
        groups: List[Tuple[object, pd.DataFrame]] = [("all", sub.sort_values("t"))]
    elif group_col and group_col in sub.columns:
        groups = [(d, g) for d, g in sub.groupby(group_col, sort=True)]
    else:
        groups = [("all", sub)]

    for gi, (_key, g) in enumerate(groups):
        if order_by == "s" and "s" in g.columns:
            ordered = g.dropna(subset=["s"]).sort_values("s")
            if ordered.empty:
                ordered = g
        elif order_by == "t" and "t" in g.columns:
            ordered = g.sort_values("t")
        else:
            ordered = g
        if gi > 0 and xs:
            xs.append(None)
            ys.append(None)
            zs.append(None)
        prev: Optional[Tuple[float, float]] = None
        prev_t: Optional[float] = None
        for row in ordered.itertuples():
            x = float(row.x) - ox
            y = float(row.y) - oy
            z = transform(float(getattr(row, value_col)))
            if not math.isfinite(z):
                continue
            t = float(getattr(row, "t", float("nan"))) if order_by == "t" else float("nan")
            jump = prev is not None and math.hypot(x - prev[0], y - prev[1]) > jump_m
            # 時刻順でも長時間停車・欠測のあとで線を切る（5 s）。
            time_gap = (
                order_by == "t"
                and prev_t is not None
                and math.isfinite(t)
                and (t - prev_t) > 5.0
            )
            if jump or time_gap:
                xs.append(None)
                ys.append(None)
                zs.append(None)
            xs.append(x)
            ys.append(y)
            zs.append(z)
            prev = (x, y)
            if math.isfinite(t):
                prev_t = t
    return xs, ys, zs


def figure_xy_map_3d(
    cells: pd.DataFrame,
    traj: Dict[str, Tuple[np.ndarray, np.ndarray]],
    runs: List[str],
    ratio_cols: List[str],
    origin: Tuple[float, float],
    theme: Dict[str, object],
    clim: float,
    center_desc: str,
    z_aspect: float,
    cell_size: float,
) -> "go.Figure":
    """XY 地図 + Z=偏差 [%] の 3D 折れ線。同パネルに全走行を重ね、色で走行を区別する。"""
    titles = [
        "ratio_node (ノード実装) 偏差" if c == "anom_node" else "ratio_matched (窓を揃えた比) 偏差"
        for c in ratio_cols
    ]
    return figure_runs_overlay_3d(
        cells,
        traj,
        runs,
        list(zip(ratio_cols, titles)),
        origin,
        theme,
        z_aspect=z_aspect,
        cell_size=cell_size,
        title=f"SF の場所依存性マップ 3D（{center_desc}からの偏差、Z = 偏差 [%]）",
        z_label="偏差 [%]",
        z_ref=0.0,
        z_range=(-clim, clim),
        z_fn=lambda v: float(v) * 100.0,
        order_by="s",
        group_col="dir",
        hover_z_label="偏差 [%]",
        hover_z_fmt="+.3f",
    )


def figure_runs_overlay_3d(
    data: pd.DataFrame,
    traj: Dict[str, Tuple[np.ndarray, np.ndarray]],
    runs: List[str],
    panels: Sequence[Tuple[str, str]],
    origin: Tuple[float, float],
    theme: Dict[str, object],
    *,
    z_aspect: float,
    cell_size: float,
    title: str,
    z_label: str,
    z_ref: float,
    z_range: Tuple[float, float],
    z_fn: Callable[[float], float],
    order_by: str,
    group_col: Optional[str],
    hover_z_label: str,
    hover_z_fmt: str,
) -> "go.Figure":
    """同パネルに全走行を重ねた 3D 折れ線。色＝走行、Z＝指定量。"""
    nrow = len(panels)
    fig = make_subplots(
        rows=nrow,
        cols=1,
        specs=[[{"type": "scene"}] for _ in range(nrow)],
        subplot_titles=[t for _, t in panels],
        vertical_spacing=0.06,
    )
    ox, oy = origin
    series = theme["series"]
    jump_m = max(3.0 * cell_size, 75.0)

    if runs and runs[0] in traj:
        tx, ty = traj[runs[0]]
        for ri in range(1, nrow + 1):
            fig.add_trace(
                go.Scatter3d(
                    x=tx - ox,
                    y=ty - oy,
                    z=np.full(len(tx), z_ref),
                    mode="lines",
                    line=dict(color=theme["traj"], width=2),
                    hoverinfo="skip",
                    name=f"軌跡 (Z={z_ref:g})",
                    showlegend=(ri == 1),
                    legendgroup="traj",
                    meta={"theme_role": "traj"},
                ),
                row=ri,
                col=1,
            )

    for ri, (col, _title) in enumerate(panels, start=1):
        for si, run in enumerate(runs):
            sub = data[data["run"] == run]
            if sub.empty:
                continue
            xs, ys, zs = _polyline_xyz(
                sub,
                col,
                ox,
                oy,
                jump_m,
                z_fn=z_fn,
                order_by=order_by,
                group_col=group_col,
            )
            if not xs:
                continue
            color = series[si % len(series)]
            fig.add_trace(
                go.Scatter3d(
                    x=xs,
                    y=ys,
                    z=zs,
                    mode="lines",
                    line=dict(color=color, width=5),
                    name=run,
                    legendgroup=run,
                    showlegend=(ri == 1),
                    hovertemplate=(
                        f"<b>{run}</b><br>"
                        f"{hover_z_label}: %{{z:{hover_z_fmt}}}<br>"
                        "easting: %{x:.1f} m<br>"
                        "northing: %{y:.1f} m"
                        "<extra></extra>"
                    ),
                    meta={"theme_role": "series", "slot": si},
                ),
                row=ri,
                col=1,
            )

    layout = _base_layout(theme, title, height=520 * nrow + 100)
    layout["margin"] = dict(l=24, r=24, t=72, b=24)
    layout["legend"] = dict(
        font=dict(size=11, color=theme["text2"]),
        bgcolor="rgba(0,0,0,0)",
        orientation="h",
        yanchor="bottom",
        y=1.02,
        xanchor="right",
        x=1.0,
    )
    fig.update_layout(**layout)

    scene_common = dict(
        bgcolor=theme["surface"],
        xaxis=_scene_axis(theme, _origin_label("easting", ox)),
        yaxis=_scene_axis(theme, _origin_label("northing", oy)),
        zaxis=_scene_axis(theme, z_label),
        aspectmode="manual",
        aspectratio=dict(x=1.0, y=1.0, z=float(z_aspect)),
        camera=dict(eye=dict(x=1.45, y=1.45, z=0.85), up=dict(x=0, y=0, z=1)),
    )
    z0, z1 = z_range
    for i in range(1, nrow + 1):
        key = "scene" if i == 1 else f"scene{i}"
        fig.layout[key].update(**scene_common)
        fig.layout[key].zaxis.update(range=[z0, z1])
    for ann in fig.layout.annotations:
        ann.font.size = 12
        ann.font.color = theme["text2"]
    return fig


def figure_noise_map(
    diff: pd.DataFrame, origin: Tuple[float, float], theme: Dict[str, object], clim: float, marker_size: float
) -> "go.Figure":
    """run2 − run1 のセル差。これは信号ではなく**ノイズ床のマップ**である。

    (差を取ると場所効果は厳密に消えるので、ここに残るのは推定誤差だけ。
     「どこで推定が信用できないか」の図として読む。)
    """
    ox, oy = origin
    fig = go.Figure(
        go.Scattergl(
            x=diff["x"] - ox,
            y=diff["y"] - oy,
            mode="markers",
            marker=dict(
                symbol="square",
                size=marker_size,
                color=diff["d"] * 100.0,
                coloraxis="coloraxis",
                line=dict(width=0),
            ),
            customdata=np.column_stack([diff["d"] * 100.0, diff["s"]]),
            hovertemplate="差: %{customdata[0]:+.3f} %<br>弧長: %{customdata[1]:.0f} m<extra></extra>",
        )
    )
    layout = _base_layout(theme, "ノイズ床マップ（run2 − run1、場所効果は相殺済み）", height=520)
    layout["coloraxis"] = _coloraxis_layout(theme, clim, title="差 [%]")
    fig.update_layout(**layout)
    fig.layout.xaxis.update(
        _axis_style(theme, _origin_label("easting", ox), zeroline=False), constrain="domain"
    )
    fig.layout.yaxis.update(
        _axis_style(theme, _origin_label("northing", oy), zeroline=False),
        scaleanchor="x",
        scaleratio=1.0,
        constrain="domain",
    )
    return fig


ARC_PANELS = [
    ("anom_node", "ratio_node 偏差 [%]"),
    ("anom_matched", "ratio_matched 偏差 [%]"),
    ("accel_bias_pred", "予測 a アーティファクト [%]"),
    ("v_wheel", "v_wheel [m/s]"),
    ("a_long", "縦加速度 [m/s²]"),
    ("pitch_deg", "pitch [deg]"),
    ("ndt_long_signed", "NDT 縦補正 符号つき [m]"),
    ("accept_rate", "採択率"),
]


def figure_arclength(
    cells: pd.DataFrame, runs: List[str], theme: Dict[str, object]
) -> "go.Figure":
    """弧長軸で ratio と交絡因子候補を積み上げる。x 軸共有なので位置合わせで読める。"""
    fig = make_subplots(
        rows=len(ARC_PANELS),
        cols=1,
        shared_xaxes=True,
        vertical_spacing=0.022,
        subplot_titles=[t for _, t in ARC_PANELS],
    )
    series = theme["series"]
    for pi, (col, _label) in enumerate(ARC_PANELS, start=1):
        for si, run in enumerate(runs):
            sub = cells[(cells["run"] == run) & cells["s"].notna()].sort_values("s")
            if sub.empty or col not in sub:
                continue
            y = sub[col].to_numpy()
            if col in ("anom_node", "anom_matched"):
                y = y * 100.0
            color = series[si % len(series)]
            if col == "anom_node":
                se = np.nan_to_num(sub["se_node"].to_numpy() * 100.0, nan=0.0)
                fig.add_trace(
                    go.Scattergl(
                        x=np.concatenate([sub["s"], sub["s"][::-1]]),
                        y=np.concatenate([y + se, (y - se)[::-1]]),
                        fill="toself",
                        fillcolor=color,
                        opacity=0.13,
                        line=dict(width=0),
                        hoverinfo="skip",
                        showlegend=False,
                        meta={"theme_role": "series", "slot": si % len(series)},
                    ),
                    row=pi,
                    col=1,
                )
            fig.add_trace(
                go.Scattergl(
                    x=sub["s"],
                    y=y,
                    mode="lines",
                    line=dict(color=color, width=2),
                    name=run,
                    legendgroup=run,
                    showlegend=(pi == 1),
                    hovertemplate="s=%{x:.0f} m<br>%{y:.3f}<extra>" + run + "</extra>",
                    meta={"theme_role": "series", "slot": si % len(series)},
                ),
                row=pi,
                col=1,
            )

    fig.update_layout(
        **_base_layout(theme, "弧長軸での重ね書き（ratio と交絡因子候補）", height=180 * len(ARC_PANELS) + 90)
    )
    for i in range(1, len(ARC_PANELS) + 1):
        xa = "xaxis" if i == 1 else f"xaxis{i}"
        ya = "yaxis" if i == 1 else f"yaxis{i}"
        fig.layout[xa].update(_axis_style(theme, "弧長 s [m]" if i == len(ARC_PANELS) else ""))
        fig.layout[ya].update(_axis_style(theme))
    for ann in fig.layout.annotations:
        ann.font.size = 11
        ann.font.color = theme["text2"]
        ann.x = 0.0
        ann.xanchor = "left"
    return fig


def figure_scatter(
    m1: np.ndarray, m2: np.ndarray, st: ReproStats, runs: List[str], theme: Dict[str, object]
) -> "go.Figure":
    lim = float(np.nanmax(np.abs(np.concatenate([m1, m2])))) * 1.15
    fig = go.Figure()
    fig.add_trace(
        go.Scattergl(
            x=m1 * 100.0,
            y=m2 * 100.0,
            mode="markers",
            marker=dict(size=7, color=theme["series"][0], line=dict(width=0)),
            name="セル平均",
            hovertemplate="run1 %{x:+.3f} %<br>run2 %{y:+.3f} %<extra></extra>",
            meta={"theme_role": "series", "slot": 0},
        )
    )
    fig.add_trace(
        go.Scatter(
            x=[-lim * 100, lim * 100],
            y=[-lim * 100, lim * 100],
            mode="lines",
            line=dict(color=theme["axis"], width=1),
            name="1:1",
            hoverinfo="skip",
        )
    )
    if math.isfinite(st.tls_slope):
        fig.add_trace(
            go.Scatter(
                x=[-lim * 100, lim * 100],
                y=[-lim * 100 * st.tls_slope, lim * 100 * st.tls_slope],
                mode="lines",
                line=dict(color=theme["series"][1], width=2, dash="dot"),
                name=f"TLS 傾き {st.tls_slope:.2f}",
                hoverinfo="skip",
                meta={"theme_role": "series", "slot": 1},
            )
        )
    ptxt = "n/a" if st.p_value is None or not math.isfinite(st.p_value) else f"{st.p_value:.4f}"
    fig.update_layout(
        **_base_layout(
            theme,
            f"走行間再現性　r = {st.pearson_r:.3f}　ICC = {st.icc:.3f}　置換 p = {ptxt}　(n={st.n_cells} セル)",
            height=560,
        )
    )
    fig.layout.xaxis.update(
        _axis_style(theme, f"{runs[0]} セル平均偏差 [%]"),
        range=[-lim * 100, lim * 100],
        constrain="domain",
    )
    fig.layout.yaxis.update(
        _axis_style(theme, f"{runs[1]} セル平均偏差 [%]"),
        range=[-lim * 100, lim * 100],
        scaleanchor="x",
        scaleratio=1.0,
        constrain="domain",
    )
    return fig


def figure_variogram(
    lags: np.ndarray, cov: np.ndarray, theme: Dict[str, object], l_corr: Optional[float]
) -> "go.Figure":
    norm = cov / cov[0] if len(cov) and cov[0] != 0 else cov
    fig = go.Figure(
        go.Scatter(
            x=lags,
            y=norm,
            mode="lines+markers",
            line=dict(color=theme["series"][0], width=2),
            marker=dict(size=8, line=dict(width=0)),
            name="C(h)/C(0)",
            hovertemplate="ラグ %{x:.0f} m<br>C/C0 = %{y:.3f}<extra></extra>",
            meta={"theme_role": "series", "slot": 0},
        )
    )
    fig.add_hline(y=0.0, line=dict(color=theme["axis"], width=1))
    fig.add_hline(y=1.0 / math.e, line=dict(color=theme["muted"], width=1, dash="dot"))
    title = "場所効果の空間相関（走行間クロス共分散：全ラグでノイズフリー）"
    if l_corr is not None:
        title += f"　L_corr ≈ {l_corr:.0f} m"
    fig.update_layout(**_base_layout(theme, title, height=430))
    fig.layout.xaxis.update(_axis_style(theme, "弧長ラグ h [m]"))
    fig.layout.yaxis.update(_axis_style(theme, "C(h) / C(0)"))
    return fig


def figure_regression(coefs: pd.DataFrame, r2: float, theme: Dict[str, object]) -> "go.Figure":
    fig = go.Figure(
        go.Bar(
            x=coefs["coef"] * 100.0,
            y=coefs["name"],
            orientation="h",
            marker=dict(color=theme["series"][0], line=dict(width=0)),
            error_x=dict(
                type="data",
                symmetric=False,
                array=(coefs["hi"] - coefs["coef"]) * 100.0,
                arrayminus=(coefs["coef"] - coefs["lo"]) * 100.0,
                color=theme["muted"],
                thickness=1.5,
                width=4,
            ),
            hovertemplate="%{y}: %{x:+.4f} %/1σ<extra></extra>",
            meta={"theme_role": "series", "slot": 0},
        )
    )
    fig.add_vline(x=0.0, line=dict(color=theme["axis"], width=1))
    fig.update_layout(**_base_layout(theme, f"交絡因子回帰（標準化係数、R² = {r2:.3f}）", height=400))
    fig.layout.xaxis.update(_axis_style(theme, "係数 [% / 1σ]"))
    fig.layout.yaxis.update(_axis_style(theme))
    return fig


def figure_kf(series_map: Dict[str, np.ndarray], theme: Dict[str, object]) -> "go.Figure":
    fig = go.Figure()
    for i, (label, arr) in enumerate(series_map.items()):
        fig.add_trace(
            go.Scattergl(
                x=np.arange(len(arr)),
                y=arr,
                mode="lines",
                line=dict(color=theme["series"][i % len(theme["series"])], width=2),
                name=label,
                hovertemplate="更新 #%{x}<br>SF %{y:.5f}<extra>" + label + "</extra>",
                meta={"theme_role": "series", "slot": i % len(theme["series"])},
            )
        )
    fig.update_layout(**_base_layout(theme, "KF オフライン再現（横軸は n 番目の更新）", height=440))
    fig.layout.xaxis.update(_axis_style(theme, "採択サンプル通番"))
    fig.layout.yaxis.update(_axis_style(theme, "推定 SF"))
    return fig


# --------------------------------------------------------------------------------------
# HTML 組み立て
# --------------------------------------------------------------------------------------

PAGE_CSS = """
:root { color-scheme: light; }
:root[data-theme="dark"] { color-scheme: dark; }
body { margin: 0; background: var(--page); color: var(--text);
       font-family: system-ui, -apple-system, "Segoe UI", sans-serif; }
.wrap { max-width: 1400px; margin: 0 auto; padding: 32px 24px 96px; }
h1 { font-size: 22px; font-weight: 600; margin: 0 0 4px; }
.sub { color: var(--text2); font-size: 13px; margin: 0 0 28px; }
.card { background: var(--surface); border: 1px solid var(--border); border-radius: 10px;
        padding: 8px 8px 4px; margin: 0 0 24px; overflow-x: auto; }
pre.report { background: var(--surface); border: 1px solid var(--border); border-radius: 10px;
             padding: 20px 22px; font-size: 12.5px; line-height: 1.55; overflow-x: auto;
             font-variant-numeric: tabular-nums; color: var(--text); }
.note { color: var(--text2); font-size: 12.5px; line-height: 1.6; margin: 0 0 20px; }
.toggle { position: fixed; top: 16px; right: 20px; z-index: 50; font: inherit; font-size: 12px;
          padding: 6px 12px; border-radius: 999px; cursor: pointer;
          background: var(--surface); color: var(--text2); border: 1px solid var(--border); }
"""


def theme_css_vars(name: str) -> str:
    t = THEMES[name]
    return (
        f"--surface:{t['surface']};--page:{t['page']};--text:{t['text']};"
        f"--text2:{t['text2']};--border:{t['border']};"
    )


THEME_JS = """
const THEMES = __THEMES__;
function axisKeys(layout){ return Object.keys(layout).filter(k => /^[xy]axis/.test(k)); }
function sceneKeys(layout){ return Object.keys(layout).filter(k => /^scene\\d*$/.test(k)); }
function applyTheme(mode){
  const T = THEMES[mode];
  document.documentElement.setAttribute('data-theme', mode);
  document.documentElement.style.cssText = T.cssvars;
  const btn = document.getElementById('theme-toggle');
  if (btn) btn.textContent = (mode === 'dark' ? '☀ ライト' : '☾ ダーク');
  document.querySelectorAll('.js-plotly-plot').forEach(gd => {
    const patch = {
      'paper_bgcolor': T.surface, 'plot_bgcolor': T.surface,
      'font.color': T.text2, 'title.font.color': T.text,
      'legend.font.color': T.text2
    };
    axisKeys(gd.layout).forEach(k => {
      patch[k + '.gridcolor'] = T.grid;
      patch[k + '.linecolor'] = T.axis;
      patch[k + '.zerolinecolor'] = T.axis;
      patch[k + '.tickcolor'] = T.axis;
      patch[k + '.tickfont.color'] = T.muted;
      patch[k + '.title.font.color'] = T.text2;
    });
    sceneKeys(gd.layout).forEach(k => {
      patch[k + '.bgcolor'] = T.surface;
      ['xaxis', 'yaxis', 'zaxis'].forEach(ax => {
        patch[k + '.' + ax + '.backgroundcolor'] = T.surface;
        patch[k + '.' + ax + '.gridcolor'] = T.grid;
        patch[k + '.' + ax + '.zerolinecolor'] = T.axis;
        patch[k + '.' + ax + '.tickfont.color'] = T.muted;
        patch[k + '.' + ax + '.title.font.color'] = T.text2;
      });
    });
    if (gd.layout.coloraxis) patch['coloraxis.colorscale'] = T.diverging;
    (gd.layout.annotations || []).forEach((a, i) => { patch['annotations[' + i + '].font.color'] = T.text2; });
    Plotly.relayout(gd, patch);
    gd.data.forEach((tr, i) => {
      const role = tr.meta && tr.meta.theme_role;
      if (role === 'traj') Plotly.restyle(gd, {'line.color': T.traj}, [i]);
      else if (role === 'series') {
        const c = T.series[tr.meta.slot % T.series.length];
        const up = {};
        if (tr.line) up['line.color'] = c;
        if (tr.fill && tr.fill !== 'none') up['fillcolor'] = c;
        if (tr.marker && tr.marker.color && !tr.marker.coloraxis) up['marker.color'] = c;
        if (Object.keys(up).length) Plotly.restyle(gd, up, [i]);
      }
    });
  });
}
document.addEventListener('DOMContentLoaded', () => {
  const forced = document.body.dataset.forceTheme;
  const initial = forced || (window.matchMedia('(prefers-color-scheme: dark)').matches ? 'dark' : 'light');
  const btn = document.getElementById('theme-toggle');
  if (btn) btn.addEventListener('click', () => {
    applyTheme(document.documentElement.getAttribute('data-theme') === 'dark' ? 'light' : 'dark');
  });
  if (initial !== 'light') applyTheme(initial); else applyTheme('light');
});
"""


def build_html(title: str, subtitle: str, report: str, figures: List[Tuple[str, "go.Figure"]], forced: Optional[str]) -> str:
    js_themes = {
        name: {**{k: v for k, v in t.items()}, "cssvars": theme_css_vars(name)}
        for name, t in THEMES.items()
    }
    parts: List[str] = []
    for i, (note, fig) in enumerate(figures):
        div = pio.to_html(
            fig,
            full_html=False,
            include_plotlyjs=("inline" if i == 0 else False),
            config={"displaylogo": False, "responsive": True, "scrollZoom": True},
        )
        if note:
            parts.append(f'<p class="note">{note}</p>')
        parts.append(f'<div class="card">{div}</div>')

    body_attr = f' data-force-theme="{forced}"' if forced else ""
    return (
        "<!doctype html><html lang='ja'><head><meta charset='utf-8'>"
        "<meta name='viewport' content='width=device-width, initial-scale=1'>"
        f"<title>{html_lib.escape(title)}</title>"
        f"<style>:root{{{theme_css_vars('light')}}}{PAGE_CSS}</style>"
        f"</head><body{body_attr}>"
        "<button id='theme-toggle' class='toggle'>☾ ダーク</button>"
        f"<div class='wrap'><h1>{html_lib.escape(title)}</h1>"
        f"<p class='sub'>{html_lib.escape(subtitle)}</p>"
        f"<pre class='report'>{html_lib.escape(report)}</pre>"
        + "".join(parts)
        + "</div>"
        f"<script>{THEME_JS.replace('__THEMES__', json.dumps(js_themes))}</script>"
        "</body></html>"
    )


# --------------------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------------------


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="推定 SF の場所依存性を XY 地図上で可視化し、走行間再現性で定量化する。",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument(
        "--run",
        action="append",
        default=None,
        metavar="BAG[,BAG...]",
        help="1 走行分の rosbag2。1 走行が複数 bag に分かれている場合はカンマ区切り。複数回指定で複数走行",
    )
    p.add_argument("--synthetic", action="store_true", help="bag の代わりに既知の場所効果を持つ合成走行 2 本を使う")
    p.add_argument("-o", "--output", type=Path, default=Path("sf_place_dependency.html"), help="出力 HTML")
    p.add_argument("--storage-id", default="", help="rosbag2 の storage plugin (mcap / sqlite3)。空なら自動判定")

    g = p.add_argument_group("トピック")
    for key, default in DEFAULT_TOPICS.items():
        g.add_argument(f"--topic-{key.replace('_', '-')}", default=default, dest=f"topic_{key}")

    g = p.add_argument_group("ノードのゲート設定 (既定は speed_scale_estimator.yaml と同じ)")
    g.add_argument("--update-interval", type=float, default=0.3)
    g.add_argument("--max-pose-lag", type=float, default=0.5)
    g.add_argument("--max-stamp-lag", type=float, default=0.2)
    g.add_argument("--sensor-buffer-duration", type=float, default=1.0)
    g.add_argument("--max-angular-velocity", type=float, default=0.0105)
    g.add_argument("--min-speed", type=float, default=6.0)
    g.add_argument("--max-speed", type=float, default=17.0)
    g.add_argument("--max-ndt-longitudinal-correction", type=float, default=0.15)
    g.add_argument("--max-ndt-lateral-correction", type=float, default=0.15)
    g.add_argument("--allowed-environment-ids", default="0", help="カンマ区切り")
    g.add_argument("--no-ndt-gate", action="store_true", help="NDT 安定性ゲートを無効化")
    g.add_argument("--no-env-gate", action="store_true", help="degenerate 環境ゲートを無効化")
    g.add_argument(
        "--tick-source",
        choices=["auto", "debug_info", "uniform"],
        default="auto",
        help="オフライン再現のティック時刻。auto/debug_info は debug_info stamp を優先、無ければ uniform",
    )
    g.add_argument(
        "--max-accel",
        type=float,
        default=None,
        help="ノードには無い追加ゲート。|縦加速度| がこれを超えるサンプルを棄却 (例 0.2)",
    )

    g = p.add_argument_group("空間ビニング")
    g.add_argument("--cell", type=float, default=25.0, help="XY セルサイズ [m]")
    g.add_argument("--cell-z", type=float, default=20.0, help="高さ方向のセルサイズ [m]。高架/トンネルの分離用")
    g.add_argument("--no-split-direction", action="store_true", help="往復を同一セルに混ぜる (既定は方向で分割)")
    g.add_argument("--min-passes", type=int, default=1, help="セルを採用する最小パス数")
    g.add_argument("--min-samples-per-pass", type=int, default=3, help="パスを採用する最小サンプル数")
    g.add_argument("--pass-gap", type=float, default=5.0, help="これ以上時間が空いたら別パスとみなす [s]")

    g = p.add_argument_group("弧長・統計")
    g.add_argument("--ref-step", type=float, default=2.0, help="基準ポリラインの刻み [m]")
    g.add_argument("--lateral-gate", type=float, default=5.0, help="弧長投影の横方向ゲート [m]")
    g.add_argument("--n-perm", type=int, default=1000, help="巡回シフト置換検定の回数")
    g.add_argument("--variogram-bin", type=float, default=25.0, help="バリオグラムの弧長ビン幅 [m]")
    g.add_argument("--variogram-max-lag", type=float, default=1500.0, help="バリオグラムの最大ラグ [m]")

    g = p.add_argument_group("表示")
    g.add_argument("--center", default="run-median", help="'run-median' / 'global-median' / 数値")
    g.add_argument("--clim", type=float, default=None, help="カラースケール上限 [%%]。既定は偏差の 98 パーセンタイル")
    g.add_argument("--marker-size", type=float, default=None, help="セルマーカーの大きさ [px]")
    g.add_argument(
        "--z-aspect",
        type=float,
        default=0.45,
        help="3D マップの Z 軸相対長（XY=1）。偏差は %% なので既定 0.45 で視覚的に強調",
    )
    g.add_argument("--no-3d", action="store_true", help="3D マップを出力しない")
    g.add_argument("--theme", choices=["auto", "light", "dark"], default="auto")
    g.add_argument("--replay-kf", action="store_true", help="KF オフライン再現と Q スイープを追加")
    return p.parse_args()


def gate_params_from_args(a: argparse.Namespace) -> GateParams:
    return GateParams(
        update_interval=a.update_interval,
        max_pose_lag=a.max_pose_lag,
        max_stamp_lag=a.max_stamp_lag,
        sensor_buffer_duration=a.sensor_buffer_duration,
        max_angular_velocity=a.max_angular_velocity,
        max_speed=a.max_speed,
        min_speed=a.min_speed,
        enable_ndt_stability_check=not a.no_ndt_gate,
        max_ndt_longitudinal_correction=a.max_ndt_longitudinal_correction,
        max_ndt_lateral_correction=a.max_ndt_lateral_correction,
        enable_degenerate_environment_check=not a.no_env_gate,
        allowed_environment_ids=tuple(int(v) for v in a.allowed_environment_ids.split(",") if v != ""),
        max_accel=a.max_accel,
    )


# --------------------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------------------


def main() -> None:
    args = parse_args()
    if PLOTLY_IMPORT_ERROR is not None:
        sys.exit(f"error: plotly が必要です ({PLOTLY_IMPORT_ERROR})。`pip install plotly` を実行してください")
    if not args.synthetic and not args.run:
        sys.exit("error: --run <bag> を 1 つ以上指定するか、--synthetic を指定してください")

    gp = gate_params_from_args(args)
    lines: List[str] = []

    def say(s: str = "") -> None:
        print(s)
        lines.append(s)

    # ---- 入力 ----
    runs: List[RunStreams] = []
    injected: Optional[float] = None
    if args.synthetic:
        say("入力: 合成データ (--synthetic)")
        r1, injected = make_synthetic_run("synth_run1", sf_vehicle=1.0100, seed=1)
        r2, _ = make_synthetic_run("synth_run2", sf_vehicle=1.0135, seed=2)
        runs = [r1, r2]
        say(f"  注入した場所効果の標準偏差 : {injected:.4f} %  (矩形パッチ、相関長 250 m)")
        say("  車両 SF は run1=1.0100 / run2=1.0135 (走行間オフセット＝タイヤ温度仮説の模擬)")
    else:
        topics = {k: getattr(args, f"topic_{k}") for k in DEFAULT_TOPICS}
        for spec in args.run:
            paths = [Path(s).expanduser() for s in spec.split(",")]
            name = paths[0].name
            runs.append(read_run(name, paths, topics, args.storage_id))

    say()
    say("=" * 92)
    say("入力ストリームとゲート設定")
    say("=" * 92)
    for r in runs:
        got = ", ".join(k for k, v in r.available.items() if v) or "(なし)"
        missing = ", ".join(k for k, v in r.available.items() if not v) or "(なし)"
        say(f"[{r.name}] pose {len(r.pose_t)} 件 / 取得: {got}")
        say(f"{'':>{len(r.name) + 3}}欠落: {missing}")
    say(
        f"ゲート: NDT安定性={'ON' if gp.enable_ndt_stability_check else 'OFF'}  "
        f"degenerate環境={'ON' if gp.enable_degenerate_environment_check else 'OFF'} "
        f"(allowed={list(gp.allowed_environment_ids)})  "
        f"速度帯=[{gp.min_speed}, {gp.max_speed}] m/s  |w_z|<={gp.max_angular_velocity} rad/s"
        + (f"  |a|<={gp.max_accel} m/s²" if gp.max_accel is not None else "")
    )
    for r in runs:
        if gp.enable_degenerate_environment_check and not r.available.get("environment_id", False):
            say(
                f"!! 警告 [{r.name}]: environment_id が bag にありません。yaml は "
                "enable_degenerate_environment_check: true なので、実車のノードはこの走行で "
                "**一度も更新していない**はずです。以下のマップはオフライン再計算値であって、"
                "ノードが出力した SF ではありません。--no-env-gate で明示的にゲートを外せます。"
            )

    # ---- ティックエミュレーション ----
    frames, tick_sources = [], []
    for r in runs:
        ticks, src = make_tick_grid(r, gp, args.tick_source)
        tick_sources.append(src)
        frames.append(emulate_ticks(r, gp, ticks))
    all_ticks = pd.concat(frames, ignore_index=True)
    acc = all_ticks[all_ticks["accepted"]].copy()
    if acc.empty:
        sys.exit("error: 採択サンプルが 0 件です。--no-env-gate / --no-ndt-gate や速度帯を確認してください")

    say()
    say("=" * 92)
    say("ティック再現（ノードのラッチ挙動を再現。採択サンプルは重複しない 0.3 s 窓）")
    say("=" * 92)
    for r, f, src in zip(runs, frames, tick_sources):
        n_acc = int(f["accepted"].sum())
        say(f"[{r.name}] ティック {len(f)} / 採択 {n_acc} ({n_acc / max(1, len(f)):.1%})"
            f"  [ティック格子: {src}]")
        top = f["reason"].value_counts()
        if not r.debug_rows:
            for reason, cnt in top.drop(REASON_ACCEPTED, errors="ignore").head(6).items():
                say(f"    {reason:<34} {cnt:>7}  ({cnt / max(1, len(f)):.1%})")
            if src == "uniform":
                say("    debug_info が無いのでタイマ位相を合わせられません。記録値との照合も不可。")
            continue

        # 記録された debug_info との理由別照合。ここが合って初めて他の数字を信用してよい。
        rec = pd.Series([d["reason"] for d in r.debug_rows]).value_counts()
        keys = sorted(set(top.index) | set(rec.index), key=lambda k: -int(rec.get(k, 0)))
        say(f"    {'理由':<34} {'記録':>7} {'再現':>7} {'差':>7}")
        n_mismatch = 0
        for k in keys:
            a, b = int(rec.get(k, 0)), int(top.get(k, 0))
            n_mismatch += abs(a - b)
            say(f"    {k:<34} {a:>7} {b:>7} {a - b:>+7}")
        total = max(1, len(r.debug_rows))
        say(f"    ティック数 記録 {len(r.debug_rows)} / 再現 {len(f)}、"
            f"理由の総食い違い {n_mismatch} ({n_mismatch / total:.2%})")
        if n_mismatch / total > 0.01:
            say("    !! 1 % を超えています。ゲート閾値・トピック・use_sim_time を確認してください。")

        # ティック格子が debug_info 由来なら記録と 1 対 1 なので、同一ティック同士で直接比べる。
        # (採択数が食い違うと「n 番目の更新」同士の比較は途中からずれて無意味になる)
        if src == "debug_info" and len(r.debug_rows) == len(f):
            rec_reason = np.array([d["reason"] for d in r.debug_rows])
            same = rec_reason == f["reason"].to_numpy()
            both = same & f["accepted"].to_numpy()
            say(f"    ティック単位の理由一致率: {same.mean():.2%}"
                f"  (両者とも採択 {int(both.sum())} ティック)")
            if both.any():
                rv_p = np.array([d.get("v_pose", np.nan) for d in r.debug_rows])[both]
                rv_w = np.array([d.get("v_wheel", np.nan) for d in r.debug_rows])[both]
                dvp = np.abs(rv_p - f["v_pose"].to_numpy()[both])
                dvw = np.abs(rv_w - f["v_wheel"].to_numpy()[both])
                # 最大値だけ見ると外れ値 1 件で判断を誤るので分位点を出す。
                for lbl, dv in (("Δv_pose", dvp), ("Δv_wheel", dvw)):
                    q = np.nanpercentile(dv, [50, 99])
                    say(f"    同一ティック |{lbl}|: 中央 {q[0]:.2e}  p99 {q[1]:.2e}  "
                        f"max {np.nanmax(dv):.2e} m/s  (<1e-6 の割合 {np.nanmean(dv < 1e-6):.2%})")
                say("      中央値が 0 なら pose ペア選択・ラッチ・最近傍 join は正しく、")
                say("      残差は take_data() と publish stamp の間のミリ秒差(bag から復元不能)。")
            # どの理由がどれと入れ替わっているか（上位のみ）
            swap = pd.Series(
                [f"{a} → {b}" for a, b in zip(rec_reason[~same], f["reason"].to_numpy()[~same])]
            ).value_counts().head(4)
            for k, v in swap.items():
                say(f"      入替 記録 {k:<52} {v:>6}")

    # v_wheel の量子化ステップ。16 m/s で 0.01 m/s 刻みなら 0.06 %/サンプル ＝ 信号と同オーダー。
    for r in runs:
        if r.vel_v.size > 10:
            # 量子化ステップは「隣接サンプルの差のうち 0 でないものの中央値」で測る。
            # unique 値の最小差だと float32 の丸め (1e-9 オーダー) を拾ってしまい意味が無い。
            dv = np.abs(np.diff(r.vel_v))
            nz = dv[dv > 1e-7]
            if nz.size:
                q = float(np.median(nz))
                hold = float(np.mean(dv <= 1e-7))
                vtyp = float(np.median(np.abs(r.vel_v[np.abs(r.vel_v) > 1.0]))) if (
                    np.abs(r.vel_v) > 1.0
                ).any() else 16.0
                say(f"[{r.name}] v_wheel 量子化ステップ ≈ {q:.4f} m/s "
                    f"(隣接サンプルが同値の割合 {hold:.0%})")
                say(f"    → 巡航 {vtyp:.1f} m/s で {q / vtyp * 100:.3f} %/サンプル。"
                    "信号は 0.1〜0.3 % オーダーなので同程度。")
                say("    量子化誤差はパス内で相関する (値が保持される) ため、"
                    "セル平均でも平均化されずノイズ床 B に効く。")

    # ---- 加減速アーティファクト ----
    say()
    say("=" * 92)
    say("サンプリング不整合アーティファクト（v_pose は窓平均 / v_wheel は t_curr の点サンプル）")
    say("=" * 92)
    dn = (acc["ratio_node"] - acc["ratio_matched"]) * 100.0
    say(f"ratio_node − ratio_matched : 平均 {dn.mean():+.4f} %  標準偏差 {dn.std():.4f} %  "
        f"|最大| {dn.abs().max():.4f} %")
    say(f"予測値 −a·dt/(2·v_wheel)    : 平均 {acc['accel_bias_pred'].mean():+.4f} %  "
        f"標準偏差 {acc['accel_bias_pred'].std():.4f} %")
    corr = float(np.corrcoef(dn, acc["accel_bias_pred"])[0, 1])
    say(f"両者の相関                  : r = {corr:.4f}  (1 に近いほど、差は加減速で完全に説明できる)")
    say(f"|a_long| 分布               : 中央値 {acc['a_long'].abs().median():.3f}  "
        f"95% {acc['a_long'].abs().quantile(0.95):.3f} m/s²")

    # ---- ビニング ----
    # 採択行と棄却行で別々にセルを割り当てると方向分割の基準がずれてキーが一致しなくなるので、
    # 位置を持つ全ティックに対して 1 回だけ割り当て、そこから採択行を切り出す。
    geo_ticks = all_ticks[all_ticks["x"].notna()].copy()
    geo_binned = assign_cells(geo_ticks, args.cell, args.cell_z, not args.no_split_direction)
    binned = geo_binned[geo_binned["accepted"]].copy()
    cells, per_pass = aggregate_cells(
        binned, args.min_passes, args.min_samples_per_pass, args.pass_gap
    )
    if cells.empty:
        sys.exit("error: 条件を満たすセルがありません。--cell を大きくするか --min-samples-per-pass を下げてください")

    rate = geo_binned.groupby(["run", "cell"])["accepted"].mean().rename("accept_rate")
    cells = cells.merge(rate, on=["run", "cell"], how="left")
    cells["accept_rate"] = cells["accept_rate"].fillna(1.0)

    run_names = [r.name for r in runs]
    n_split = int((cells["dir"] == 1).sum())
    z_warn = int((cells["z_range"] > 5.0).sum())
    say()
    say("=" * 92)
    say("空間ビニング（独立の単位はサンプルではなくパス）")
    say("=" * 92)
    say(f"セルサイズ {args.cell:.0f} m (z {args.cell_z:.0f} m) / 方向分割 "
        f"{'ON' if not args.no_split_direction else 'OFF'} → 逆方向セル {n_split} 個")
    say(f"採用セル {len(cells)} 個  (min_passes={args.min_passes}, "
        f"min_samples_per_pass={args.min_samples_per_pass})")
    for run in run_names:
        sub = cells[cells["run"] == run]
        say(f"  [{run}] {len(sub)} セル / 中央パス数 {sub['n_passes'].median():.0f} / "
            f"中央サンプル数 {sub['n_samples'].median():.0f}")
    if z_warn:
        say(f"!! 高さレンジが 5 m を超えるセルが {z_warn} 個。高架/トンネルが混ざっている可能性 → --cell-z を下げる")

    # ---- 中心化 ----
    medians = cells.groupby("run")["ratio_node"].median()
    if args.center == "run-median":
        base = cells["run"].map(medians)
        base_m = cells["run"].map(cells.groupby("run")["ratio_matched"].median())
        center_desc = "各走行の中央値"
    elif args.center == "global-median":
        base = float(cells["ratio_node"].median())
        base_m = float(cells["ratio_matched"].median())
        center_desc = f"全走行共通の中央値 {base:.5f}"
    else:
        base = base_m = float(args.center)
        center_desc = f"固定値 {base:.5f}"
    cells["anom_node"] = cells["ratio_node"] - base
    cells["anom_matched"] = cells["ratio_matched"] - base_m
    say()
    say(f"中心化: {center_desc}")
    for run in run_names:
        say(f"  [{run}] ratio_node 中央値 = {medians[run]:.5f}")
    if len(run_names) >= 2:
        say(f"  走行間オフセット = {(medians[run_names[1]] - medians[run_names[0]]) * 100:+.4f} % "
            "(車両 SF の日差＝タイヤ空気圧・温度。場所効果とは別物なので中心化で除く)")

    # ---- 弧長 ----
    # 基準ポリラインは「採択サンプル」ではなく 1 走行目の**全 pose 軌跡**から作る。
    # 採択分だけで作ると、ゲートで抜けた区間 (カーブなど) の分だけ弧長軸が縮み、
    # バリオグラムのラグ距離が実距離とずれる。
    ref = build_reference(runs[0].pose_p[:, 0], runs[0].pose_p[:, 1], args.ref_step)
    s_sample, dropped = project_arclength(binned, ref, args.lateral_gate)
    # 周回コースでは同じセルを何周も通るので、セルの弧長は「最初に到達した周」の値に揃える。
    # こうすると全走行で同一セル = 同一 s になり、重ね書きとバリオグラムの軸が一致する。
    s_by_cell = binned.assign(_s=s_sample).groupby("cell")["_s"].min()
    cells["s"] = cells["cell"].map(s_by_cell)
    say()
    say(f"弧長投影: 基準ポリライン {len(ref)} 頂点 (刻み {args.ref_step:.1f} m, 全長 {ref['s'].iloc[-1]:.0f} m)、"
        f"横方向ゲート {args.lateral_gate:.1f} m → 棄却 {dropped:.1%}")

    # ---- 走行間再現性 ----
    say()
    say("=" * 92)
    say("走行間再現性（場所固定性の定量化）")
    say("=" * 92)
    stats: Dict[str, ReproStats] = {}
    m1 = m2 = None
    if len(run_names) >= 2:
        piv = cells.pivot_table(index="cell", columns="run", values=["anom_node", "anom_matched"])
        for col in ("anom_node", "anom_matched"):
            sub = piv[col][[run_names[0], run_names[1]]].dropna()
            if len(sub) < 8:
                say(f"[{col}] 共通セルが {len(sub)} 個しかなく検定できません")
                continue
            a1 = sub[run_names[0]].to_numpy()
            a2 = sub[run_names[1]].to_numpy()
            st = reproducibility_stats(a1, a2, label=col)
            # 巡回シフトは弧長順に並べてから。
            order_s = cells.drop_duplicates("cell").set_index("cell").loc[sub.index, "s"]
            order = np.argsort(np.nan_to_num(order_s.to_numpy(), nan=np.inf))
            st.p_value, st.null_r95 = circular_shift_test(a1[order], a2[order], args.n_perm)
            stats[col] = st
            if col == "anom_node":
                m1, m2 = a1, a2
                cells_common = sub.index
    else:
        half = split_half_cells(per_pass)
        if half is None:
            say("走行が 1 本、かつ 2 パス以上あるセルが足りないため、ノイズ床を推定できません。")
            say("場所固定性の判定には 2 走行目、または同一ルートの周回が必要です。")
        else:
            say("走行が 1 本だけなので、各セルの奇数/偶数パス分割で代用します。")
            say("!! これはノイズ床の**下界**です。同一走行内の分割なので、パス間・日間に効く誤差")
            say("   (タイヤ温度・気圧・地図の別セッション境界) を丸ごと取りこぼします。")
            st = reproducibility_stats(
                half[0].to_numpy(), half[1].to_numpy(), label="odd/even passes"
            )
            st.p_value, st.null_r95 = circular_shift_test(
                half[0].to_numpy(), half[1].to_numpy(), args.n_perm
            )
            stats["odd/even passes"] = st

    for col, st in stats.items():
        say()
        say(f"[{col}]  共通セル {st.n_cells} 個")
        say(f"  A  観測セル間ばらつき      : {st.a_spread * 100:.4f} %")
        say(f"  B  セル平均ノイズ床        : {st.b_noise * 100:.4f} %   (走行間差分から。仮定なしで推定できる)")
        if st.resolved:
            say(f"  C  再現する場所効果        : {st.c_place * 100:.4f} %")
            say(f"  SNR = C/B                  : {st.snr:.3f}")
            say(f"  ICC = C²/(C²+B²)           : {st.icc:.4f}   (「場所固定性は実在するか」の答え)")
        else:
            say("  C  再現する場所効果        : 未解像 (A < B/√2)。ノイズと区別できません。")
        say(f"  Pearson r                  : {st.pearson_r:.4f}   TLS 傾き {st.tls_slope:.3f}")
        if st.p_value is not None and math.isfinite(st.p_value):
            say(f"  巡回シフト置換検定          : p = {st.p_value:.4f}   帰無 r の 95% 点 = {st.null_r95:.3f}")

    if injected is not None and "anom_matched" in stats:
        say()
        say(f"  [自己テスト] 注入した場所効果 = {injected:.4f} %")
        for col in ("anom_matched", "anom_node"):
            if col in stats:
                c = stats[col].c_place * 100
                say(f"    {col:<14} 回収 C = {c:.4f} % ({c / injected:.0%})")
        say("    ratio_matched がほぼ 100 % なら弧長・ビニング・統計の全経路が正しい。")
        say("    ratio_node が過大なのは仕様どおり — 合成データは速度を弧長の関数にしてあるので、")
        say("    加減速アーティファクトも場所固定になり、場所効果に上乗せされて見える。")

    # ---- バリオグラム ----
    lags = cov = np.empty(0)
    l_corr: Optional[float] = None
    if len(run_names) >= 2 and cells["s"].notna().any():
        sb = args.variogram_bin
        prof = cells[cells["s"].notna()].copy()
        prof["sbin"] = np.floor(prof["s"] / sb).astype(int)
        pv = prof.pivot_table(index="sbin", columns="run", values="anom_node", aggfunc="mean")
        pv = pv.reindex(range(int(pv.index.min()), int(pv.index.max()) + 1))
        if run_names[0] in pv and run_names[1] in pv:
            lags, cov = cross_variogram(
                pv.index.to_numpy(),
                pv[run_names[0]].to_numpy(),
                pv[run_names[1]].to_numpy(),
                sb,
                int(args.variogram_max_lag / sb),
            )
            if len(cov) > 1 and cov[0] > 0:
                below = np.where(cov / cov[0] < 1.0 / math.e)[0]
                if below.size:
                    l_corr = float(lags[below[0]])
            say()
            say("=" * 92)
            say("場所効果の空間相関長 L_corr（走行間クロス共分散。全ラグでノイズフリー）")
            say("=" * 92)
            if l_corr is not None:
                say(f"C(h)/C(0) が 1/e を切るラグ : L_corr ≈ {l_corr:.0f} m")
                if l_corr < 200.0:
                    say("  → パッチ状。feasibility ドキュメント §2.3 の「継ぎ目状・パッチ状」に該当し、")
                    say("     リアルタイム SF フィードバックはルート平均を使うより**悪化**する側。")
                else:
                    say("  → 長波長寄り。§2.3 の「長波長」に該当し、外挿はそこそこ当たる側。")
                say(f"  セルサイズは L_corr より十分小さくすべき → 現在 {args.cell:.0f} m / L_corr {l_corr:.0f} m")
            else:
                say(f"最大ラグ {lags[-1]:.0f} m まで 1/e を下回りませんでした。相関長はそれ以上（長波長）。")

    # ---- 交絡因子回帰 ----
    coefs = None
    r2 = float("nan")
    resid_stats: Optional[ReproStats] = None
    pred_names = ["v_wheel", "a_long", "pitch", "t_since_start", "yaw_rate", "ndt_long_signed"]
    usable = [c for c in pred_names if cells[c].notna().all() and cells[c].std() > 0]
    if usable:
        d = cells.dropna(subset=usable + ["anom_node"])
        xz = (d[usable] - d[usable].mean()) / d[usable].std()
        coefs, r2, resid = ols_with_ci(d["anom_node"].to_numpy(), xz.to_numpy(), usable)
        say()
        say("=" * 92)
        say("交絡因子の切り分け（セル異常値を標準化予測子に回帰）")
        say("=" * 92)
        say(f"モデル R² = {r2:.4f}   （高いほど、場所効果はこれらで説明できてしまう）")
        for _, row in coefs.iterrows():
            sig = "*" if row["lo"] * row["hi"] > 0 else " "
            say(f"  {row['name']:<18} {row['coef'] * 100:+.4f} %/1σ  "
                f"[{row['lo'] * 100:+.4f}, {row['hi'] * 100:+.4f}] {sig}")
        neff_raw = newey_west_neff(resid)
        neff = min(neff_raw, float(len(d)))
        if neff_raw >= len(d):
            say(f"  Newey-West 有効標本数 n_eff = {len(d)} / n = {len(d)}  "
                "(残差は正の自己相関を持たないので、素朴な SE は楽観的ではない)")
        else:
            say(f"  Newey-West 有効標本数 n_eff = {neff:.0f} / n = {len(d)}  "
                f"(素朴な SE は {math.sqrt(len(d) / max(1e-9, neff)):.1f} 倍楽観的)")

        # 残差 ICC: 交絡因子を抜いても場所固定性が生き残るか。
        if len(run_names) >= 2:
            d = d.copy()
            d["resid"] = resid
            rp = d.pivot_table(index="cell", columns="run", values="resid")
            if run_names[0] in rp and run_names[1] in rp:
                rs = rp[[run_names[0], run_names[1]]].dropna()
                if len(rs) >= 8:
                    resid_stats = reproducibility_stats(
                        rs[run_names[0]].to_numpy(), rs[run_names[1]].to_numpy(), label="residual"
                    )
                    say()
                    say(f"  残差 ICC = {resid_stats.icc:.4f} (C = {resid_stats.c_place * 100:.4f} %, "
                        f"r = {resid_stats.pearson_r:.4f}, n = {resid_stats.n_cells})")
                    say("  → 速度・加速度・pitch・経過時間・曲率・NDT 補正を抜いた後も再現するなら、")
                    say("     場所効果はそれらのどれでもない。これが §7 の切り分けの結論。")

    # ---- KF 再現 ----
    # フィルタ後 SF の 3D 図用に常に計算する。--replay-kf の通番プロット用にも流用。
    kf_series: Dict[str, np.ndarray] = {}
    sf_parts: List[pd.DataFrame] = []
    for r, f in zip(runs, frames):
        a = f[f["accepted"]].copy()
        if a.empty:
            continue
        base = replay_kf(a, gp)
        a["sf_filt"] = base
        sf_parts.append(a)
        if args.replay_kf:
            kf_series[f"{r.name} Q=1e-6"] = base
            kf_series[f"{r.name} Q=1e-10"] = replay_kf(a, gp, q=1e-10)
    sample_sf = pd.concat(sf_parts, ignore_index=True) if sf_parts else acc.iloc[0:0].copy()
    if args.replay_kf:
        say()
        say("=" * 92)
        say("KF オフライン再現（§8 の Q スイープ）")
        say("=" * 92)
        for r in runs:
            base = kf_series.get(f"{r.name} Q=1e-6")
            q10 = kf_series.get(f"{r.name} Q=1e-10")
            if base is None or q10 is None:
                continue
            say(f"[{r.name}] 採択 {len(base)} 件  最終 SF: Q=1e-6 → {base[-1]:.5f} / "
                f"Q=1e-10 → {q10[-1]:.5f}")
            if r.sf_v.size:
                n = min(len(base), len(r.sf_v))
                rms = float(np.sqrt(np.mean((base[:n] - r.sf_v[:n]) ** 2)))
                say(f"    記録 scale_factor {len(r.sf_v)} 件との照合 (n 番目の更新同士): "
                    f"RMS |再現 − 記録| = {rms:.3e}")
                if rms > 1e-4:
                    say("    !! 一致していません。ここが合わないうちは他のどの数字も信用できません。")

    # ---- 出力 ----
    anom = pd.concat([cells["anom_node"], cells["anom_matched"]]).abs() * 100.0
    clim = args.clim if args.clim is not None else float(np.nanpercentile(anom, 98))
    clim = max(clim, 1e-3)
    ox = math.floor(cells["x"].min() / 100.0) * 100.0
    oy = math.floor(cells["y"].min() / 100.0) * 100.0
    span = max(cells["x"].max() - cells["x"].min(), cells["y"].max() - cells["y"].min())
    # マーカーはピクセル固定 (plotly の scatter に data 単位のサイズ指定は無い) なので、
    # 初期表示でセルがほぼ隙間なく並ぶ大きさを見積もる。ズームすると個々のセルが分離する。
    panel_px = 1150.0 / max(1, len(run_names))
    marker = args.marker_size if args.marker_size is not None else float(
        np.clip(panel_px * args.cell / max(span, 1.0), 2.0, 18.0)
    )
    theme_name = "light" if args.theme == "auto" else args.theme
    theme = THEMES[theme_name]
    traj = {r.name: (r.pose_p[:, 0], r.pose_p[:, 1]) for r in runs}

    figures: List[Tuple[str, "go.Figure"]] = []
    figures.append(
        (
            f"各セルの色は{center_desc}からの偏差。<b>上段 ratio_node</b> はノードが実際に使う比、"
            "<b>下段 ratio_matched</b> は v_wheel も同じ窓で平均した比。"
            "下段で場所構造が消えるなら、地図歪みではなく v_wheel サンプリングのアーティファクト。"
            "マーカーはピクセル固定なので、ズームすると個々のセルが分離して見える。",
            figure_xy_map(
                cells,
                traj,
                run_names,
                ["anom_node", "anom_matched"],
                (ox, oy),
                theme,
                clim,
                marker,
                center_desc,
            ),
        )
    )
    if not args.no_3d:
        figures.append(
            (
                "同じパネルに全走行を重ねた 3D 折れ線。<b>色は走行の区別</b>、"
                "<b>Z = 偏差 [%]</b> で凹凸を読む。"
                f"XY は km・Z は ±数 % なので Z 軸を相対長 {args.z_aspect:.2f} に強調"
                "（`--z-aspect` / `--no-3d`）。"
                "弧長順に結び、方向切替や大きな XY 跳びでは線を切る。"
                "薄い線は Z=0 の軌跡（空間の手がかり）。",
                figure_xy_map_3d(
                    cells,
                    traj,
                    run_names,
                    ["anom_node", "anom_matched"],
                    (ox, oy),
                    theme,
                    clim,
                    center_desc,
                    args.z_aspect,
                    args.cell,
                ),
            )
        )
        if not sample_sf.empty and sample_sf["sf_filt"].notna().any():
            z_vals = pd.concat([sample_sf["ratio_node"], sample_sf["sf_filt"]]).dropna()
            z_lo = float(np.nanpercentile(z_vals, 1))
            z_hi = float(np.nanpercentile(z_vals, 99))
            pad = max(0.002, 0.05 * (z_hi - z_lo))
            figures.append(
                (
                    "§9 アクション 1 向けの追加 3D。<b>上段</b>は生の観測比 "
                    "<code>v_pose / v_wheel</code>（ノード実装 = ratio_node）、"
                    "<b>下段</b>は同じ採択サンプル列に対する <b>フィルタ後 SF</b>（Q=1e-6 のオフライン再現）。"
                    "色は走行、線は時刻順（フィルタの連続性を保つ）。"
                    "薄い線は Z=1 の軌跡。偏差マップとは別物で、絶対値のまま重ね書きする。",
                    figure_runs_overlay_3d(
                        sample_sf,
                        traj,
                        run_names,
                        [
                            ("ratio_node", "生の比 v_pose / v_wheel（ratio_node）"),
                            ("sf_filt", "フィルタ後 SF（KF, Q=1e-6）"),
                        ],
                        (ox, oy),
                        theme,
                        z_aspect=args.z_aspect,
                        cell_size=args.cell,
                        title="生の比とフィルタ後 SF の 3D 重ね書き（絶対値）",
                        z_label="SF / ratio [-]",
                        z_ref=1.0,
                        z_range=(z_lo - pad, z_hi + pad),
                        z_fn=lambda v: float(v),
                        order_by="t",
                        group_col=None,
                        hover_z_label="値",
                        hover_z_fmt=".5f",
                    ),
                )
            )

    if len(run_names) >= 2 and m1 is not None:
        dsub = cells[cells["run"] == run_names[0]].set_index("cell").loc[cells_common]
        diff = pd.DataFrame(
            {"x": dsub["x"], "y": dsub["y"], "s": dsub["s"], "d": m2 - m1}
        ).reset_index()
        figures.append(
            (
                "走行間の差を取ると場所効果は厳密に相殺されるので、ここに残るのは推定誤差だけ。"
                "「信号のマップ」ではなく<b>「どこで推定が信用できないか」のマップ</b>として読む。",
                figure_noise_map(diff, (ox, oy), theme, clim, marker),
            )
        )
        figures.append(
            (
                "両軸に同程度のノイズが乗るため OLS の傾きはゼロ方向に減衰する。主軸 (TLS) を併記した。"
                "p 値はセルの空間自己相関を保つ巡回シフト置換検定によるもので、"
                "n_cells に基づく Fisher-z ではない。",
                figure_scatter(m1, m2, stats["anom_node"], run_names, theme),
            )
        )

    if cells["s"].notna().any():
        figures.append(
            (
                "上 2 段が ratio、以下が交絡因子候補。同じ弧長軸に揃えてあるので、"
                "ratio の凹凸が v_wheel・加速度・pitch のどれと位相が合っているかを目で追える。",
                figure_arclength(cells, run_names, theme),
            )
        )

    if len(lags) > 1:
        figures.append(
            (
                "2 走行のノイズは独立なので、クロス共分散は h=0 を含む全ラグでノイズフリー。"
                "1/e を切る位置が場所効果の空間相関長 L_corr で、"
                "これが feasibility ドキュメント §2.3 の未決問題（長波長かパッチ状か）を決める。",
                figure_variogram(lags, cov, theme, l_corr),
            )
        )

    if coefs is not None:
        figures.append(
            (
                "係数は「予測子が 1σ 動いたとき ratio が何 % 動くか」。区間が 0 を跨がないものが有意。",
                figure_regression(coefs, r2, theme),
            )
        )

    if kf_series:
        figures.append(
            (
                "横軸は時刻ではなく<b>採択サンプルの通番</b>。出力トピックの stamp はタイマ時刻なので、"
                "通番で照合すれば stamp のずれを完全に回避できる。"
                "この図はフィルタ後 SF であり空間解像度が時定数で潰れているため、場所マップとは別物。",
                figure_kf(kf_series, theme),
            )
        )

    csv_path = args.output.with_suffix(".csv")
    csv_cols = [
        "run", "ix", "iy", "iz", "dir", "x", "y", "z", "s", "n_samples", "n_passes",
        "ratio_node", "ratio_matched", "anom_node", "anom_matched", "se_node",
        "v_wheel", "a_long", "accel_bias_pred", "pitch", "yaw_rate", "ndt_long_signed",
        "t_since_start", "accept_rate", "z_range",
    ]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    cells[[c for c in csv_cols if c in cells]].to_csv(csv_path, index=False)

    subtitle = (
        f"走行: {', '.join(run_names)}　/　セル {args.cell:.0f} m　/　"
        f"採用セル {len(cells)}　/　中心化: {center_desc}"
    )
    report = "\n".join(lines)
    html_doc = build_html(
        "推定 SF の場所依存性",
        subtitle,
        report,
        figures,
        forced=None if args.theme == "auto" else args.theme,
    )
    args.output.write_text(html_doc, encoding="utf-8")

    say()
    say(f"HTML レポート : {args.output}")
    say(f"セル単位 CSV  : {csv_path}")


if __name__ == "__main__":
    main()
