#!/usr/bin/env python3
"""sfagg.bagio — bag 読み出し。ROS 依存はこのファイルだけ (実装 #1)。

設計: speed_scale_estimator_offline_aggregation.md §「ROS 依存の閉じ込め」

このモジュールの責務は **読むことだけ**。窓の切り出し・幾何・QC・採否判定は
sections.py / observable.py / Stage 2 の仕事で、ここには置かない。
「どのトピックが必須か」も policy なので、欠けていても例外にはせず
`RunData.missing_required()` で呼び出し側に返す (V8③: 必須トピックが欠けた bag は
クラッシュではなく P2 で理由つき棄却される、という要求のため)。

バックエンドが 3 つある:

    cdr  : .db3 の CDR blob を sqlite3 + struct で直接デコードする。ROS 不要・高速。
           `rescore_sf_sections_arc.py` の読み出し部が素形。.db3 の既定。
    mcap : .mcap を `mcap` ライブラリで開き、CDR blob を cdr と同じ struct で読む。
           ROS 不要。.mcap の既定 (生 bag / `pull-filtered-rosbag` の出力)。
    ros  : rosbag2_py + deserialize_message。ストレージ差分への保険で、
           `--reader ros` のときだけ使う。ROS の source が要る。

3 つとも **同じフィールド名・同じ列順** を返す (`_Decoder.names` を共有)。
`python3 -m sfagg.bagio <bag> --verify-decoders N` で cdr/mcap と ros の一致を実測できる。

## 生 bag では ndt を再構成する

必須の `ndt` (`initial_to_result_relative_pose`) は車両の生 bag には記録されていない。
同じ NDT が出す `initial_pose_with_covariance` (補間済みの初期値) と
`pose_with_covariance` (結果) は記録されていて stamp が 1:1 なので、ノードと同じ
`inverse_transform_pose(result, initial)` (結果を初期値の座標系で見た相対姿勢。
ndt_scan_matcher_core.cpp) で作り直す。**記録されていればそちらを使い、
再構成はしない。** どちらで得たかは `RunData.meta["ndt_source"]` に残る
(`recorded` / `reconstructed` / `absent`)。Phase D 実施記録 §10.1。

CLI:
    python3 -m sfagg.bagio <bag>[,<bag2>...]              # トピック一覧と要約
    python3 -m sfagg.bagio <bag> --summary                # 必須トピックの疎通・欠測ギャップ
    python3 -m sfagg.bagio <bag> --verify-decoders 2000   # cdr と ros の一致確認
    python3 -m sfagg.bagio <bag> --meta                   # meta.json の bags/topic_counts 部分
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import sqlite3
import struct
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Iterable, Optional, Sequence

import numpy as np

try:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    ROS_IMPORT_ERROR: Optional[Exception] = None
except ImportError as exc:  # ROS 2 を source していない場合。cdr バックエンドなら不要。
    ROS_IMPORT_ERROR = exc


# ---------------------------------------------------------------------------
# トピック定義
# ---------------------------------------------------------------------------
# 設計 §「記録トピック」。キーは sfagg 内部での呼び名で、実トピック名は CLI で差し替え可能。
DEFAULT_TOPICS: dict[str, str] = {
    "pose": "/localization/pose_estimator/pose",
    "velocity": "/vehicle/status/velocity_status",
    "imu": "/sensing/imu/imu_data",
    "ndt": "/localization/pose_estimator/initial_to_result_relative_pose",
    "debug_info": "/sensing/speed_scale_estimator/debug_info",
    "environment_id": "/localization/environment_adaptor/debug/environment_id",
}

# 必須 4 本。`ndt` は AWF 上流では debug 出力だが pilot.auto 側で必須扱いとする方針
# (設計 §「debug 出力への依存をどこまで外せるか」未決事項 1d)。
REQUIRED_TOPIC_KEYS: tuple[str, ...] = ("pose", "velocity", "imu", "ndt")

# `debug_info` は異常検知記録・クロスチェック専用で、欠けても x̂ と P2 判定は変わらない (V8④)。
# `environment_id` は env 判定を LL2 に移したので記録不要 (設計 §「記録トピック」)。
# V5b (トピックとの 100% 一致確認) と過去 bag の再解析のために読めるようにしてある。
OPTIONAL_TOPIC_KEYS: tuple[str, ...] = ("debug_info", "environment_id")

# `ndt` が記録されていないときに再構成の材料にする 2 本 (生 bag 用)。
# `DEFAULT_TOPICS` に入れないのは、入れると replay の走行でも毎回読まれて
# `topic_map` / `topic_presence` (warn 材料) が既存の 70 本と変わるため。
NDT_RECON_TOPICS: dict[str, str] = {
    "ndt_result": "/localization/pose_estimator/pose_with_covariance",
    "ndt_initial": "/localization/pose_estimator/initial_pose_with_covariance",
}

# **記録用**のトピック。観測量には使わず、走行の付帯情報として残すだけ
# (設計書 §3.10 宿題 #1 / #4)。`DEFAULT_TOPICS` に入れないのは `NDT_RECON_TOPICS` と
# 同じ理由 —— 入れると `topic_map` / `topic_presence` (WARN 材料) が既存の走行と変わる。
# **`FATAL_KEYS` にも入れない。** 観測量ではないので digest を動かしてはいけない。
RECORD_TOPICS: dict[str, str] = {
    "odometer": "/j6/can/status/t2_status",
    "vehicle_twist": "/sensing/vehicle_velocity_converter/twist_with_covariance",
}

# トピックキー -> 期待するメッセージ型。実型が違えば読まずに警告する
# (remap 名の変化や別トピックの取り違えを黙って通さないため)。
EXPECTED_TYPES: dict[str, tuple[str, ...]] = {
    "pose": ("geometry_msgs/msg/PoseStamped",),
    "velocity": ("autoware_vehicle_msgs/msg/VelocityReport",),
    "imu": ("sensor_msgs/msg/Imu",),
    "ndt": ("geometry_msgs/msg/PoseStamped",),
    "ndt_result": ("geometry_msgs/msg/PoseWithCovarianceStamped",),
    "ndt_initial": ("geometry_msgs/msg/PoseWithCovarianceStamped",),
    "debug_info": (
        "autoware_internal_debug_msgs/msg/StringStamped",
        "tier4_debug_msgs/msg/StringStamped",
    ),
    "environment_id": (
        "autoware_internal_debug_msgs/msg/Int32Stamped",
        "tier4_debug_msgs/msg/Int32Stamped",
    ),
    "odometer": ("j6_interface_msgs/msg/T2Status",),
    "vehicle_twist": ("geometry_msgs/msg/TwistWithCovarianceStamped",),
}


class BagError(RuntimeError):
    """bag を開けない・読めない (ファイル不在、未対応ストレージ、CDR 破損など)。"""


# ---------------------------------------------------------------------------
# CDR デコーダ
# ---------------------------------------------------------------------------
# CDR は先頭 4 バイトが encapsulation header で、以降のアラインメントは
# その 4 バイトを原点として数える。ROS 2 は x86 では常に little-endian (0x0001)。
_CDR_LE = 1


def _payload_origin(buf: bytes) -> int:
    """encapsulation を検証し、アラインメントの原点 (= 4) を返す。"""
    if len(buf) < 4:
        raise BagError("CDR メッセージが 4 バイト未満")
    if buf[1] != _CDR_LE:
        raise BagError(
            f"little-endian CDR ではない (encapsulation=0x{buf[0]:02x}{buf[1]:02x})。"
            " --reader ros を使うこと"
        )
    return 4


def _align(off: int, align: int) -> int:
    """原点 4 を基準に `align` バイト境界へ切り上げる。"""
    return 4 + ((off - 4 + align - 1) // align) * align


def _read_time(buf: bytes, off: int) -> tuple[int, int]:
    """builtin_interfaces/Time を読み、(ns, 次オフセット) を返す。"""
    sec, nsec = struct.unpack_from("<iI", buf, off)
    return sec * 10**9 + nsec, off + 8


def _read_string(buf: bytes, off: int) -> tuple[str, int]:
    (n,) = struct.unpack_from("<I", buf, off)
    off += 4
    s = buf[off : off + n - 1].decode("utf-8", "replace") if n else ""
    return s, off + n


def _std_header(buf: bytes, align: int) -> tuple[int, str, int]:
    """std_msgs/Header を読み、(stamp_ns, frame_id, 本体先頭オフセット) を返す。"""
    off = _payload_origin(buf)
    t_ns, off = _read_time(buf, off)
    frame_id, off = _read_string(buf, off)
    return t_ns, frame_id, _align(off, align)


def _stamp_header(buf: bytes, align: int) -> tuple[int, str, int]:
    """frame_id を持たない (builtin_interfaces/Time stamp のみの) メッセージ用。"""
    off = _payload_origin(buf)
    t_ns, off = _read_time(buf, off)
    return t_ns, "", _align(off, align)


@dataclass(frozen=True)
class _Decoder:
    """1 メッセージ型の読み方。cdr / ros 両バックエンドで `names` を共有する。"""

    names: tuple[str, ...]          # 取り出すフィールド名 (= Channel.fields のキー)
    align: int                      # 本体先頭のアラインメント
    has_frame_id: bool              # std_msgs/Header か、stamp のみか
    from_cdr: Callable[[bytes, int], tuple]   # (buf, body_off) -> 値
    from_msg: Callable[[object], tuple]       # deserialize 済みメッセージ -> 値
    dtype: object = np.float64      # 値の dtype。文字列なら object

    def header(self, buf: bytes) -> tuple[int, str, int]:
        return (_std_header if self.has_frame_id else _stamp_header)(buf, self.align)


_POSE_7D = struct.Struct("<7d")
_VEL_3F = struct.Struct("<3f")
_IMU_WXYZ = struct.Struct("<3d")     # angular_velocity  (orientation 4 + cov 9 の後ろ)
_IMU_AXYZ = struct.Struct("<3d")     # linear_acceleration (さらに cov 9 の後ろ)


def _imu_from_cdr(buf: bytes, off: int) -> tuple:
    w = _IMU_WXYZ.unpack_from(buf, off + 13 * 8)     # idx 13-15
    a = _IMU_AXYZ.unpack_from(buf, off + 25 * 8)     # idx 25-27
    return w + a


DECODERS: dict[str, _Decoder] = {
    "geometry_msgs/msg/PoseStamped": _Decoder(
        names=("x", "y", "z", "qx", "qy", "qz", "qw"),
        align=8,
        has_frame_id=True,
        from_cdr=lambda b, o: _POSE_7D.unpack_from(b, o),
        from_msg=lambda m: (
            m.pose.position.x, m.pose.position.y, m.pose.position.z,
            m.pose.orientation.x, m.pose.orientation.y,
            m.pose.orientation.z, m.pose.orientation.w,
        ),
    ),
    "geometry_msgs/msg/PoseWithCovarianceStamped": _Decoder(
        # pose (7 double) が covariance (36 double) より前にあるので、
        # 先頭は PoseStamped と同じ読み方で取れる。covariance は使わない。
        names=("x", "y", "z", "qx", "qy", "qz", "qw"),
        align=8,
        has_frame_id=True,
        from_cdr=lambda b, o: _POSE_7D.unpack_from(b, o),
        from_msg=lambda m: (
            m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z,
            m.pose.pose.orientation.x, m.pose.pose.orientation.y,
            m.pose.pose.orientation.z, m.pose.pose.orientation.w,
        ),
    ),
    "autoware_vehicle_msgs/msg/VelocityReport": _Decoder(
        # 分母 D_wheel は longitudinal_velocity。lateral / heading_rate は
        # 同じ 1 回の unpack で取れるので QC 用に持っておく。
        names=("longitudinal_velocity", "lateral_velocity", "heading_rate"),
        align=4,
        has_frame_id=True,
        from_cdr=lambda b, o: _VEL_3F.unpack_from(b, o),
        from_msg=lambda m: (m.longitudinal_velocity, m.lateral_velocity, m.heading_rate),
    ),
    "sensor_msgs/msg/Imu": _Decoder(
        # 使うのは wz だけだが、143 MB のトピックを読み直さずに済むよう
        # 角速度 3 軸と加速度 3 軸をまとめて取る (440k msg で +21 MB)。
        names=("wx", "wy", "wz", "ax", "ay", "az"),
        align=8,
        has_frame_id=True,
        from_cdr=_imu_from_cdr,
        from_msg=lambda m: (
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z,
        ),
    ),
    "autoware_internal_debug_msgs/msg/Int32Stamped": _Decoder(
        names=("data",),
        align=4,
        has_frame_id=False,
        from_cdr=lambda b, o: struct.unpack_from("<i", b, o),
        from_msg=lambda m: (m.data,),
    ),
    "autoware_internal_debug_msgs/msg/StringStamped": _Decoder(
        names=("data",),
        align=4,
        has_frame_id=False,
        from_cdr=lambda b, o: (_read_string(b, o)[0],),
        from_msg=lambda m: (m.data,),
        dtype=object,
    ),
}
DECODERS["j6_interface_msgs/msg/T2Status"] = _Decoder(
    # **std_msgs/Header ではない。** `builtin_interfaces/Time stamp` だけで frame_id が無い
    # ので `_stamp_header` 側。本体は boolean (1) + padding (3) + float32 x 3。
    # `total_distance` は **km・0.1 km 分解能・1 Hz**（摩耗追従の x 軸）。
    names=("total_distance",),
    align=1,
    has_frame_id=False,
    from_cdr=lambda b, o: (struct.unpack_from("<f", b, o + 4)[0],),
    from_msg=lambda m: (m.total_distance,),
)

DECODERS["geometry_msgs/msg/TwistWithCovarianceStamped"] = _Decoder(
    # Header の後ろは Twist (linear 3 + angular 3 の double) → covariance 36。
    # `velocity_status` との比が **適用中の SF**（Phase D §7.4、実測 1.000380）。
    names=("vx", "vy", "vz", "wx", "wy", "wz"),
    align=8,
    has_frame_id=True,
    from_cdr=lambda b, o: struct.unpack_from("<6d", b, o),
    from_msg=lambda m: (
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z,
        m.twist.twist.angular.x, m.twist.twist.angular.y, m.twist.twist.angular.z,
    ),
)

# tier4_debug_msgs は autoware_internal_debug_msgs と同一レイアウト (旧 bag 用)。
DECODERS["tier4_debug_msgs/msg/Int32Stamped"] = DECODERS[
    "autoware_internal_debug_msgs/msg/Int32Stamped"
]
DECODERS["tier4_debug_msgs/msg/StringStamped"] = DECODERS[
    "autoware_internal_debug_msgs/msg/StringStamped"
]


# ---------------------------------------------------------------------------
# 読み出し結果の入れ物
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class TopicInfo:
    name: str
    msg_type: str
    count: int


@dataclass(frozen=True)
class Channel:
    """1 トピック分の時系列。

    `t_ns` は **メッセージヘッダの stamp**。ノードのゲート
    (`TimeDifferenceTooLarge` など) が見ているのも stamp なので、こちらを一次時刻とする。
    bag の記録時刻は `t_recv_ns` に別途持つ (記録側の詰まりを診断するため)。
    """

    key: str
    topic: str
    msg_type: str
    t_ns: np.ndarray                     # int64, 昇順
    t_recv_ns: np.ndarray                # int64
    fields: dict[str, np.ndarray]
    frame_id: str = ""
    n_reordered: int = 0                 # stamp 順に並べ直した件数 (0 が正常)

    def __len__(self) -> int:
        return int(self.t_ns.size)

    def __bool__(self) -> bool:
        return self.t_ns.size > 0

    def __getitem__(self, name: str) -> np.ndarray:
        return self.fields[name]

    @property
    def t_s(self) -> np.ndarray:
        """秒。float64 では ns 精度が落ちるので、先頭からの相対で返す。"""
        if not len(self):
            return np.empty(0)
        return (self.t_ns - self.t_ns[0]).astype(np.float64) * 1e-9

    @property
    def hz(self) -> float:
        if len(self) < 2:
            return float("nan")
        span = (self.t_ns[-1] - self.t_ns[0]) * 1e-9
        return (len(self) - 1) / span if span > 0 else float("nan")

    @property
    def gap_max_s(self) -> float:
        """最大サンプル間隔 [s]。欠測検知 (`*_gap_max_s`) の素。"""
        if len(self) < 2:
            return float("nan")
        return float(np.max(np.diff(self.t_ns)) * 1e-9)

    def window(self, t0_ns: int, t1_ns: int) -> "Channel":
        """`[t0_ns, t1_ns]` (両端含む) に入るサンプルだけの Channel を返す。"""
        i0 = int(np.searchsorted(self.t_ns, t0_ns, "left"))
        i1 = int(np.searchsorted(self.t_ns, t1_ns, "right"))
        return Channel(
            key=self.key,
            topic=self.topic,
            msg_type=self.msg_type,
            t_ns=self.t_ns[i0:i1],
            t_recv_ns=self.t_recv_ns[i0:i1],
            fields={k: v[i0:i1] for k, v in self.fields.items()},
            frame_id=self.frame_id,
            n_reordered=self.n_reordered,
        )


def empty_channel(key: str, topic: str, msg_type: str = "") -> Channel:
    dec = DECODERS.get(msg_type)
    names = dec.names if dec else ()
    dtype = dec.dtype if dec else np.float64
    return Channel(
        key=key,
        topic=topic,
        msg_type=msg_type,
        t_ns=np.empty(0, np.int64),
        t_recv_ns=np.empty(0, np.int64),
        fields={n: np.empty(0, dtype) for n in names},
    )


@dataclass
class RunData:
    """1 走行分の全チャンネル。欠けたトピックは空の Channel として入る。"""

    run_id: str
    channels: dict[str, Channel]
    topic_map: dict[str, str]
    meta: dict = field(default_factory=dict)
    warnings: list[str] = field(default_factory=list)

    def __getitem__(self, key: str) -> Channel:
        return self.channels[key]

    def get(self, key: str) -> Optional[Channel]:
        ch = self.channels.get(key)
        return ch if ch else None

    @property
    def pose(self) -> Channel:
        return self.channels["pose"]

    @property
    def velocity(self) -> Channel:
        return self.channels["velocity"]

    @property
    def imu(self) -> Channel:
        return self.channels["imu"]

    @property
    def ndt(self) -> Channel:
        return self.channels["ndt"]

    def present(self, key: str) -> bool:
        return bool(self.channels.get(key))

    def missing_required(self) -> list[str]:
        """必須 4 本のうち 1 件も読めなかったキー。P2 の棄却理由になる (V8③)。"""
        return [k for k in REQUIRED_TOPIC_KEYS if not self.present(k)]

    def pose_source(self) -> tuple[str, str]:
        """`(pose_source, 根拠)`。→ `infer_pose_source()`。"""
        return infer_pose_source(self)

    def topic_presence(self) -> dict[str, bool]:
        """`config_fingerprint` に入れる「そのトピックが存在したか」。"""
        return {k: self.present(k) for k in self.channels}


# ---------------------------------------------------------------------------
# pose の出どころ
# ---------------------------------------------------------------------------
# Phase D 実施記録 §10.2/§10.3。同じ走行でも生 bag の pose と replay の pose は
# 80 m 窓の弧長比で sd 0.11% 違う (σ_run の 2.5 倍) ので、**混ぜてはいけない**。
# `sfagg.config` の fatal 材料に入れてグループを分ける。
POSE_SOURCE_REPLAY = "replay"
POSE_SOURCE_VEHICLE_RAW = "vehicle_raw"


def infer_pose_source(run: "RunData") -> tuple[str, str]:
    """`(pose_source, 根拠)`。**推定であって宣言ではない。**

    材料は `ndt_source` 一本 —— 車両の生 bag には `initial_to_result_relative_pose`
    が無く (記録しているノードが pilot.auto 側の debug 出力なので)、リプレイには
    ある。手元の 70 本と 07-30 の生 bag ではこれで分かれる。

    **この対応は録り方の現状であって、原理ではない。** リプレイ側で
    `pose_with_covariance` だけを録れば誤判定する。確信が要る場面では
    `sf_extract_run.py --pose-source` で明示すること (指定が常に優先される)。
    """
    src = run.meta.get("ndt_source")
    if src == "reconstructed":
        return POSE_SOURCE_VEHICLE_RAW, (
            "ndt を再構成した = 生 bag (initial_to_result_relative_pose はリプレイでしか出ない)")
    if src == "recorded":
        return POSE_SOURCE_REPLAY, "ndt が記録されている = リプレイで作った bag"
    return POSE_SOURCE_REPLAY, f"ndt_source={src!r} から決められないので既定"


# ---------------------------------------------------------------------------
# bag の場所解決
# ---------------------------------------------------------------------------
_STORAGE_SUFFIX = {".db3": "sqlite3", ".mcap": "mcap"}


def _natural_key(p: Path):
    """`..._0.db3`, `..._10.db3` を数値順に並べる。"""
    return [int(t) if t.isdigit() else t.lower() for t in re.split(r"(\d+)", p.name)]


def _files_in_bag_dir(d: Path) -> list[Path]:
    """bag ディレクトリの中身を metadata.yaml の順、無ければ自然順で返す。"""
    meta = d / "metadata.yaml"
    if meta.is_file():
        # metadata.yaml は QoS プロファイルが巨大なので、必要な 1 キーだけ拾う。
        rel: list[str] = []
        in_block = False
        for line in meta.read_text(errors="replace").splitlines():
            if re.match(r"^\s*relative_file_paths:\s*$", line):
                in_block = True
                continue
            if in_block:
                m = re.match(r"^\s*-\s*(.+?)\s*$", line)
                if not m:
                    break
                rel.append(m.group(1).strip("'\""))
        files = [d / r for r in rel if (d / r).is_file()]
        if files:
            return files
    files = [p for p in d.iterdir() if p.suffix in _STORAGE_SUFFIX]
    return sorted(files, key=_natural_key)


def resolve_bag_paths(args: Sequence[str] | str) -> list[Path]:
    """`--bag` の値 (ディレクトリ / ファイル / カンマ区切り) をファイル列に展開する。"""
    if isinstance(args, str):
        args = [args]
    out: list[Path] = []
    for arg in args:
        for token in str(arg).split(","):
            token = token.strip()
            if not token:
                continue
            p = Path(token).expanduser()
            if p.is_dir():
                files = _files_in_bag_dir(p)
                if not files:
                    raise BagError(f"bag ディレクトリに .db3/.mcap が無い: {p}")
                out.extend(files)
            elif p.is_file():
                if p.suffix not in _STORAGE_SUFFIX:
                    raise BagError(f"未対応の拡張子: {p}")
                out.append(p)
            else:
                raise BagError(f"bag が見つからない: {p}")
    if not out:
        raise BagError("--bag が空")
    return out


# ---------------------------------------------------------------------------
# バックエンド: cdr (sqlite3 + struct、ROS 不要)
# ---------------------------------------------------------------------------
def _sqlite_topics(path: Path) -> dict[str, TopicInfo]:
    con = sqlite3.connect(f"file:{path}?mode=ro", uri=True)
    try:
        rows = con.execute(
            "select t.name, t.type, count(m.id) from topics t"
            " left join messages m on m.topic_id = t.id group by t.id"
        ).fetchall()
    except sqlite3.DatabaseError as exc:
        raise BagError(f"{path}: sqlite3 として読めない ({exc})") from exc
    finally:
        con.close()
    return {n: TopicInfo(n, ty, int(c)) for n, ty, c in rows}


def _read_cdr_file(path: Path, topic: str, dec: _Decoder, batch: int = 20000,
                   limit: Optional[int] = None):
    """1 ファイル 1 トピックを読む。IMU 440k msg を想定して事前確保 + fetchmany。"""
    con = sqlite3.connect(f"file:{path}?mode=ro", uri=True)
    try:
        hit = con.execute("select id from topics where name=?", (topic,)).fetchone()
        if hit is None:
            return None
        topic_id = hit[0]
        (n,) = con.execute(
            "select count(*) from messages where topic_id=?", (topic_id,)
        ).fetchone()
        if limit is not None:
            n = min(n, limit)
        if n == 0:
            return None
        stamps: list[int] = [0] * n
        recvs: list[int] = [0] * n
        vals: list[tuple] = [()] * n
        frame_id = ""
        sql = "select timestamp, data from messages where topic_id=? order by timestamp"
        params: tuple = (topic_id,)
        if limit is not None:
            sql += " limit ?"
            params = (topic_id, limit)
        cur = con.execute(sql, params)
        i = 0
        header = dec.header
        from_cdr = dec.from_cdr
        while True:
            rows = cur.fetchmany(batch)
            if not rows:
                break
            for t_recv, blob in rows:
                t_ns, fid, off = header(blob)
                if fid and not frame_id:
                    frame_id = fid
                stamps[i] = t_ns
                recvs[i] = t_recv
                vals[i] = from_cdr(blob, off)
                i += 1
        if i != n:  # 読みながら書き換わった等。想定外なので詰める。
            stamps, recvs, vals = stamps[:i], recvs[:i], vals[:i]
    except (struct.error, IndexError) as exc:
        raise BagError(f"{path}: {topic} の CDR デコードに失敗 ({exc})") from exc
    finally:
        con.close()
    return (
        np.fromiter(stamps, np.int64, len(stamps)),
        np.fromiter(recvs, np.int64, len(recvs)),
        np.array(vals, dtype=dec.dtype).reshape(len(vals), len(dec.names)),
        frame_id,
    )


# ---------------------------------------------------------------------------
# バックエンド: ros (rosbag2_py。mcap や CDR 差分への保険)
# ---------------------------------------------------------------------------
def _require_ros() -> None:
    if ROS_IMPORT_ERROR is not None:
        raise BagError(
            "ros バックエンドには ROS 2 環境が要る "
            "(source /opt/ros/$ROS_DISTRO/setup.bash)。"
            f" import エラー: {ROS_IMPORT_ERROR}"
        )


def _ros_uri(path: Path) -> tuple[str, bool]:
    """(rosbag2 に渡す uri, それがディレクトリ全体か) を返す。"""
    if (path.parent / "metadata.yaml").is_file():
        return str(path.parent), True
    return str(path), False


def _ros_reader(uri: str, storage_id: str):
    _require_ros()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=uri, storage_id=storage_id),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )
    return reader


def _ros_topics(uri: str, storage_id: str) -> dict[str, TopicInfo]:
    reader = _ros_reader(uri, storage_id)
    meta = reader.get_metadata()
    return {
        t.topic_metadata.name: TopicInfo(
            t.topic_metadata.name, t.topic_metadata.type, int(t.message_count)
        )
        for t in meta.topics_with_message_count
    }


def _read_ros(uri: str, storage_id: str, topic: str, msg_type: str, dec: _Decoder,
              limit: Optional[int] = None):
    reader = _ros_reader(uri, storage_id)
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    cls = get_message(msg_type)
    stamps: list[int] = []
    recvs: list[int] = []
    vals: list[tuple] = []
    frame_id = ""
    while reader.has_next():
        _, blob, t_recv = reader.read_next()
        msg = deserialize_message(blob, cls)
        stamp = msg.header.stamp if dec.has_frame_id else msg.stamp
        if dec.has_frame_id and not frame_id:
            frame_id = msg.header.frame_id
        stamps.append(stamp.sec * 10**9 + stamp.nanosec)
        recvs.append(int(t_recv))
        vals.append(dec.from_msg(msg))
        if limit is not None and len(vals) >= limit:
            break
    if not vals:
        return None
    return (
        np.fromiter(stamps, np.int64, len(stamps)),
        np.fromiter(recvs, np.int64, len(recvs)),
        np.array(vals, dtype=dec.dtype).reshape(len(vals), len(dec.names)),
        frame_id,
    )


# ---------------------------------------------------------------------------
# バックエンド: mcap (`mcap` ライブラリ + struct、ROS 不要)
# ---------------------------------------------------------------------------
def _require_mcap():
    try:
        from mcap.reader import make_reader  # noqa: PLC0415
    except ImportError as exc:
        raise BagError(f"mcap バックエンドには `pip install mcap` が要る ({exc})") from exc
    return make_reader


def _mcap_summary(path: Path):
    make_reader = _require_mcap()
    with path.open("rb") as f:
        summary = make_reader(f).get_summary()
    if summary is None:
        raise BagError(f"{path}: mcap の summary が無い (書きかけ / 壊れている)")
    return summary


def _mcap_topics(path: Path) -> dict[str, TopicInfo]:
    s = _mcap_summary(path)
    counts = s.statistics.channel_message_counts if s.statistics else {}
    out: dict[str, TopicInfo] = {}
    for cid, ch in s.channels.items():
        sch = s.schemas.get(ch.schema_id)
        prev = out.get(ch.topic)
        out[ch.topic] = TopicInfo(ch.topic, sch.name if sch else "",
                                  int(counts.get(cid, 0)) + (prev.count if prev else 0))
    return out


def _mcap_time_span(path: Path) -> dict:
    st = _mcap_summary(path).statistics
    if st is None or not st.message_count:
        return {}
    lo, hi = int(st.message_start_time), int(st.message_end_time)
    return {"start_ns": lo, "end_ns": hi, "duration_s": (hi - lo) * 1e-9}


def _read_mcap_file(path: Path, topic: str, dec: _Decoder, limit: Optional[int] = None):
    """1 ファイル 1 トピックを読む。CDR の読み方は cdr バックエンドと同じ。"""
    make_reader = _require_mcap()
    stamps: list[int] = []
    recvs: list[int] = []
    vals: list[tuple] = []
    frame_id = ""
    header = dec.header
    from_cdr = dec.from_cdr
    try:
        with path.open("rb") as f:
            for _, _, msg in make_reader(f).iter_messages(topics=[topic],
                                                          log_time_order=True):
                t_ns, fid, off = header(msg.data)
                if fid and not frame_id:
                    frame_id = fid
                stamps.append(t_ns)
                recvs.append(int(msg.log_time))
                vals.append(from_cdr(msg.data, off))
                if limit is not None and len(vals) >= limit:
                    break
    except (struct.error, IndexError) as exc:
        raise BagError(f"{path}: {topic} の CDR デコードに失敗 ({exc})") from exc
    if not vals:
        return None
    return (
        np.fromiter(stamps, np.int64, len(stamps)),
        np.fromiter(recvs, np.int64, len(recvs)),
        np.array(vals, dtype=dec.dtype).reshape(len(vals), len(dec.names)),
        frame_id,
    )


# ---------------------------------------------------------------------------
# ndt の再構成 (生 bag 用)
# ---------------------------------------------------------------------------
def _quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """(N,4) xyzw 同士の積 a*b。"""
    ax, ay, az, aw = a.T
    bx, by, bz, bw = b.T
    return np.stack([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ], axis=1)


def _quat_rotate_inv(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """(N,4) xyzw の回転の逆 R(q)^T を (N,3) に掛ける。q は正規化してから使う。"""
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    qc = q * np.array([-1.0, -1.0, -1.0, 1.0])
    vq = np.concatenate([v, np.zeros((len(v), 1))], axis=1)
    return _quat_mul(_quat_mul(qc, vq), q)[:, :3]


def relative_pose(result: np.ndarray, initial: np.ndarray) -> np.ndarray:
    """`inverse_transform_pose(result, initial)` (autoware_utils) と同じ計算。

    入出力は (N,7) の x,y,z,qx,qy,qz,qw。結果の姿勢を初期値の座標系で表す:
    位置 R(q_i)^T (p_r - p_i)、回転 q_i^{-1} q_r。x が進行方向、y が横方向の補正量。
    """
    qi = initial[:, 3:7] / np.linalg.norm(initial[:, 3:7], axis=1, keepdims=True)
    qr = result[:, 3:7] / np.linalg.norm(result[:, 3:7], axis=1, keepdims=True)
    pos = _quat_rotate_inv(qi, result[:, :3] - initial[:, :3])
    rot = _quat_mul(qi * np.array([-1.0, -1.0, -1.0, 1.0]), qr)
    return np.concatenate([pos, rot], axis=1)


def reconstruct_ndt(result: Channel, initial: Channel, key: str = "ndt",
                    topic: str = "") -> tuple[Channel, dict]:
    """`pose_with_covariance` と `initial_pose_with_covariance` から ndt を作る。

    2 本は stamp が 1:1 (同じ align ステップの出力)。**stamp が完全一致した組だけ**を
    使い、合わなかった件数は情報として返す (補間はしない — 補間すると
    ノードが出したことのない値が入る)。
    """
    _, ir, ii = np.intersect1d(result.t_ns, initial.t_ns, assume_unique=False,
                               return_indices=True)
    cols = ("x", "y", "z", "qx", "qy", "qz", "qw")
    r = np.stack([result[c][ir] for c in cols], axis=1)
    i = np.stack([initial[c][ii] for c in cols], axis=1)
    rel = relative_pose(r, i) if len(ir) else np.empty((0, 7))
    ch = Channel(
        key=key,
        topic=topic or result.topic,
        msg_type="geometry_msgs/msg/PoseStamped",
        t_ns=result.t_ns[ir],
        t_recv_ns=result.t_recv_ns[ir],
        fields={c: rel[:, k] for k, c in enumerate(cols)},
        frame_id=result.frame_id,
    )
    info = {
        "ndt_source": "reconstructed",
        "ndt_reconstruction": {
            "result_topic": result.topic, "initial_topic": initial.topic,
            "n_result": len(result), "n_initial": len(initial), "n_matched": int(len(ir)),
            "method": "inverse_transform_pose(result, initial), stamp 完全一致の組のみ",
        },
    }
    return ch, info


# ---------------------------------------------------------------------------
# RunBag — 1 走行 (1 個以上の bag ファイル)
# ---------------------------------------------------------------------------
def _merge(parts: list[tuple], key: str, topic: str, msg_type: str,
           dec: _Decoder) -> Channel:
    """複数ファイル分を連結し、stamp 昇順を保証した Channel にする。"""
    t_ns = np.concatenate([p[0] for p in parts])
    t_recv = np.concatenate([p[1] for p in parts])
    cols = np.concatenate([p[2] for p in parts])
    frame_id = next((p[3] for p in parts if p[3]), "")

    n_reordered = int(np.count_nonzero(np.diff(t_ns) < 0))
    if n_reordered:
        # stamp が前後する記録は QoS の詰まりで実際に起きる。安定ソートで整えたうえで
        # 件数を残し、Stage 1 の meta.json で見えるようにする。
        order = np.argsort(t_ns, kind="stable")
        t_ns, t_recv, cols = t_ns[order], t_recv[order], cols[order]

    return Channel(
        key=key,
        topic=topic,
        msg_type=msg_type,
        t_ns=t_ns,
        t_recv_ns=t_recv,
        fields={n: cols[:, i] for i, n in enumerate(dec.names)},
        frame_id=frame_id,
        n_reordered=n_reordered,
    )


@dataclass
class RunBag:
    """1 走行分の bag。トピック一覧の照会と読み出しを担う。"""

    paths: list[Path]
    storage_id: str
    reader: str                      # "cdr" | "mcap" | "ros"
    _topics: Optional[dict[str, TopicInfo]] = None

    # -- 情報 ------------------------------------------------------------
    def topics(self) -> dict[str, TopicInfo]:
        if self._topics is None:
            merged: dict[str, TopicInfo] = {}
            for path in self.paths:
                if self.reader == "cdr":
                    per_file = _sqlite_topics(path)
                elif self.reader == "mcap":
                    per_file = _mcap_topics(path)
                else:
                    uri, _ = _ros_uri(path)
                    per_file = _ros_topics(uri, self.storage_id)
                for name, info in per_file.items():
                    prev = merged.get(name)
                    merged[name] = TopicInfo(
                        name, info.msg_type, info.count + (prev.count if prev else 0)
                    )
                if self.reader == "ros" and _ros_uri(path)[1]:
                    break  # ディレクトリ uri なら全チャンクが 1 回で見えている
            self._topics = merged
        return self._topics

    def has(self, topic: str) -> bool:
        return topic in self.topics()

    # -- 読み出し --------------------------------------------------------
    def read(self, topic: str, key: str = "", limit: Optional[int] = None) -> Channel:
        """1 トピックを Channel として読む。無ければ空 Channel。"""
        key = key or topic
        info = self.topics().get(topic)
        if info is None or info.count == 0:
            return empty_channel(key, topic)
        dec = DECODERS.get(info.msg_type)
        if dec is None:
            raise BagError(
                f"{topic}: 未対応のメッセージ型 {info.msg_type}。"
                " DECODERS に追加すること"
            )
        parts = []
        for path in self.paths:
            if self.reader == "cdr":
                got = _read_cdr_file(path, topic, dec, limit=limit)
            elif self.reader == "mcap":
                got = _read_mcap_file(path, topic, dec, limit=limit)
            else:
                uri, whole = _ros_uri(path)
                got = _read_ros(uri, self.storage_id, topic, info.msg_type, dec, limit)
            if got is not None:
                parts.append(got)
            if self.reader == "ros" and _ros_uri(path)[1]:
                break
            if limit is not None and sum(len(p[0]) for p in parts) >= limit:
                break
        if not parts:
            return empty_channel(key, topic, info.msg_type)
        ch = _merge(parts, key, topic, info.msg_type, dec)
        if limit is not None and len(ch) > limit:
            ch = Channel(
                key=ch.key, topic=ch.topic, msg_type=ch.msg_type,
                t_ns=ch.t_ns[:limit], t_recv_ns=ch.t_recv_ns[:limit],
                fields={k: v[:limit] for k, v in ch.fields.items()},
                frame_id=ch.frame_id, n_reordered=ch.n_reordered,
            )
        return ch

    def load(self, topic_map: Optional[dict[str, str]] = None,
             keys: Optional[Iterable[str]] = None, run_id: str = "") -> RunData:
        """必要なトピックをまとめて読む。

        欠けていても例外にはしない — 「必須トピックが欠けた走行は P2 で理由つき棄却」
        (V8③) が設計なので、判定は呼び出し側 (Stage 1/2) に残す。
        """
        topic_map = dict(topic_map or DEFAULT_TOPICS)
        keys = list(keys) if keys is not None else list(topic_map)
        available = self.topics()
        channels: dict[str, Channel] = {}
        warnings: list[str] = []
        for key in keys:
            topic = topic_map[key]
            info = available.get(topic)
            expected = EXPECTED_TYPES.get(key)
            if info is not None and expected and info.msg_type not in expected:
                warnings.append(
                    f"{key}: {topic} の型が {info.msg_type} で期待 {expected} と違う。読まない"
                )
                channels[key] = empty_channel(key, topic, "")
                continue
            ch = self.read(topic, key=key)
            if not ch:
                warnings.append(
                    f"{key}: {topic} が bag に無い"
                    + ("（必須）" if key in REQUIRED_TOPIC_KEYS else "（任意）")
                )
            channels[key] = ch
        meta = self.describe(sha256=False)
        if "ndt" in keys:
            meta["ndt_source"] = "recorded" if channels["ndt"] else "absent"
            if not channels["ndt"]:
                self._reconstruct_ndt(channels, topic_map, meta, warnings)
        return RunData(
            run_id=run_id or default_run_id(self.paths),
            channels=channels,
            topic_map={k: topic_map[k] for k in keys},
            meta=meta,
            warnings=warnings,
        )

    def read_record(self, topic_map: Optional[dict[str, str]] = None,
                    *, v_min: float = 1.0) -> dict:
        """**記録用**の付帯情報を読む（設計書 §3.10 宿題 #1 / #4）。

            odometer_km_start / _end / _delta   車両オドメーター（摩耗追従の x 軸）
            applied_global_sf                    適用中の SF = twist ÷ velocity_status

        **観測量ではない。** `RunData` にも `topic_map` にも入れないので、
        既存の `config_fingerprint` は 1 つも動かない。

        適用 SF は **stamp が完全一致した組だけ**で取る（補間しない）。停止中は
        0/0 になるので `v_min` 以上の組に絞る。実測では `vehicle_velocity_converter`
        が定数倍しているだけなので比はばらつかない（sd = 0 が正常）。
        """
        tm = dict(topic_map or RECORD_TOPICS)
        available = self.topics()
        out: dict = {}
        info = available.get(tm.get("odometer", ""))
        if info is not None and info.msg_type in EXPECTED_TYPES["odometer"]:
            ch = self.read(tm["odometer"], key="odometer")
            if ch:
                km = ch["total_distance"]
                out.update(odometer_km_start=float(km[0]), odometer_km_end=float(km[-1]),
                           odometer_km_delta=float(km[-1] - km[0]),
                           odometer_n=int(km.size))
        vi = available.get(tm.get("vehicle_twist", ""))
        wi = available.get(DEFAULT_TOPICS["velocity"])
        if (vi is not None and vi.msg_type in EXPECTED_TYPES["vehicle_twist"]
                and wi is not None):
            tw = self.read(tm["vehicle_twist"], key="vehicle_twist")
            vel = self.read(DEFAULT_TOPICS["velocity"], key="velocity")
            if tw and vel:
                common, i_tw, i_vel = np.intersect1d(
                    tw.t_ns, vel.t_ns, assume_unique=False, return_indices=True)
                num = tw["vx"][i_tw]
                den = vel["longitudinal_velocity"][i_vel]
                keep = np.abs(den) >= v_min
                if int(keep.sum()):
                    r = num[keep] / den[keep]
                    out.update(applied_global_sf=float(np.mean(r)),
                               applied_global_sf_sd=float(np.std(r)),
                               applied_global_sf_n=int(keep.sum()))
        return out

    def _reconstruct_ndt(self, channels: dict, topic_map: dict, meta: dict,
                         warnings: list[str]) -> None:
        """`ndt` が無いとき、生 bag の 2 本から作り直す (無ければ何もしない)。"""
        recon_map = {k: topic_map.get(k, v) for k, v in NDT_RECON_TOPICS.items()}
        available = self.topics()
        parts: dict[str, Channel] = {}
        for key, topic in recon_map.items():
            info = available.get(topic)
            if info is None or info.msg_type not in EXPECTED_TYPES[key]:
                return
            parts[key] = self.read(topic, key=key)
            if not parts[key]:
                return
        ch, info = reconstruct_ndt(parts["ndt_result"], parts["ndt_initial"],
                                   topic=topic_map["ndt"])
        if not ch:
            warnings.append("ndt: 再構成の 2 本で stamp が 1 件も一致しない。再構成しない")
            return
        channels["ndt"] = ch
        meta.update(info)
        # 「無い」という警告は再構成で解消したので、理由つきに差し替える。
        warnings[:] = [w for w in warnings if not w.startswith("ndt: ")]
        r = info["ndt_reconstruction"]
        warnings.append(
            f"ndt: {topic_map['ndt']} が無いので {r['result_topic']} と "
            f"{r['initial_topic']} から再構成した (一致 {r['n_matched']:,} / "
            f"結果 {r['n_result']:,} / 初期値 {r['n_initial']:,})")

    # -- meta.json 用 ----------------------------------------------------
    def describe(self, sha256: bool = True) -> dict:
        """meta.json の `bags` / `topic_counts` / `storage` 部分を作る。"""
        bags = []
        for path in self.paths:
            entry: dict = {
                "path": str(path),
                "bytes": path.stat().st_size,
            }
            if sha256:
                entry["sha256"] = file_sha256(path)
            if self.reader == "cdr":
                entry.update(_sqlite_time_span(path))
            elif self.reader == "mcap":
                entry.update(_mcap_time_span(path))
            bags.append(entry)
        starts = [b["start_ns"] for b in bags if b.get("start_ns")]
        ends = [b["end_ns"] for b in bags if b.get("end_ns")]
        out = {
            "bags": bags,
            "storage_id": self.storage_id,
            "reader": self.reader,
            "topic_counts": {n: i.count for n, i in sorted(self.topics().items())},
        }
        if starts and ends:
            out["start_ns"] = min(starts)
            out["duration_s"] = (max(ends) - min(starts)) * 1e-9
        return out


def _sqlite_time_span(path: Path) -> dict:
    con = sqlite3.connect(f"file:{path}?mode=ro", uri=True)
    try:
        lo, hi = con.execute("select min(timestamp), max(timestamp) from messages").fetchone()
    finally:
        con.close()
    if lo is None:
        return {}
    return {"start_ns": int(lo), "end_ns": int(hi), "duration_s": (hi - lo) * 1e-9}


def file_sha256(path: Path, chunk: int = 8 << 20) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(chunk), b""):
            h.update(block)
    return h.hexdigest()


def default_run_id(paths: Sequence[Path]) -> str:
    """`--run-id` 省略時の走行 ID。bag ディレクトリ名 (無ければファイル名 stem)。"""
    p = Path(paths[0])
    if (p.parent / "metadata.yaml").is_file():
        return p.parent.name
    return re.sub(r"_\d+$", "", p.stem)


def open_run(bag: Sequence[str] | str, storage_id: str = "",
             reader: str = "auto") -> RunBag:
    """`--bag` の指定から RunBag を作る。

    reader="auto" は .db3 なら cdr、.mcap なら mcap (`mcap` ライブラリが無ければ ros)。
    """
    paths = resolve_bag_paths(bag)
    suffixes = {p.suffix for p in paths}
    if not storage_id:
        if len(suffixes) > 1:
            raise BagError(f"ストレージ形式が混在している: {sorted(suffixes)}")
        storage_id = _STORAGE_SUFFIX[next(iter(suffixes))]
    if reader == "auto":
        if storage_id == "sqlite3":
            reader = "cdr"
        else:
            try:
                _require_mcap()
                reader = "mcap"
            except BagError:
                reader = "ros"
    if reader not in ("cdr", "mcap", "ros"):
        raise BagError(f"未知の reader: {reader}")
    if reader == "cdr" and storage_id != "sqlite3":
        raise BagError(f"cdr バックエンドは sqlite3 専用 (storage_id={storage_id})")
    if reader == "mcap":
        if storage_id != "mcap":
            raise BagError(f"mcap バックエンドは mcap 専用 (storage_id={storage_id})")
        _require_mcap()
    if reader == "ros":
        _require_ros()
    return RunBag(paths=paths, storage_id=storage_id, reader=reader)


def add_topic_arguments(parser: argparse.ArgumentParser) -> None:
    """Stage 1 の CLI と共通のトピック上書きオプション。"""
    for key, default in DEFAULT_TOPICS.items():
        parser.add_argument(
            f"--topic-{key.replace('_', '-')}", default=default, metavar="TOPIC",
            help=f"{key} のトピック名 (既定: {default})",
        )
    parser.add_argument("--storage-id", default="", help="sqlite3 / mcap (既定: 拡張子から判定)")
    parser.add_argument("--reader", default="auto", choices=("auto", "cdr", "mcap", "ros"),
                        help="読み出しバックエンド (既定: auto)")


def topics_from_args(args: argparse.Namespace) -> dict[str, str]:
    return {k: getattr(args, f"topic_{k}") for k in DEFAULT_TOPICS}


# ---------------------------------------------------------------------------
# CLI (疎通確認・バックエンド一致確認)
# ---------------------------------------------------------------------------
def _cmd_topics(bag: RunBag, topic_map: dict[str, str]) -> None:
    by_name = {v: k for k, v in topic_map.items()}
    print(f"paths      : {len(bag.paths)} file(s), storage={bag.storage_id}, reader={bag.reader}")
    for p in bag.paths:
        print(f"             {p}  ({p.stat().st_size / 2**20:.0f} MiB)")
    print(f"{'count':>9}  {'key':<15} topic  [type]")
    for name, info in sorted(bag.topics().items(), key=lambda kv: -kv[1].count):
        key = by_name.get(name, "")
        mark = "*" if key in REQUIRED_TOPIC_KEYS else ("+" if key else " ")
        print(f"{info.count:>9}  {mark}{key:<14} {name}  [{info.msg_type}]")
    print("  * = 必須トピック / + = 任意トピック")


def _cmd_summary(bag: RunBag, topic_map: dict[str, str], run_id: str) -> int:
    run = bag.load(topic_map, run_id=run_id)
    print(f"run_id     : {run.run_id}")
    span = run.meta.get("duration_s")
    if span:
        print(f"duration   : {span:.1f} s")
    print()
    print(f"{'key':<15}{'req':<5}{'n':>9}{'Hz':>8}{'gap_max':>10}{'reord':>7}  frame_id")
    for key, ch in run.channels.items():
        req = "必須" if key in REQUIRED_TOPIC_KEYS else "任意"
        if not ch:
            print(f"{key:<15}{req:<5}{'—':>9}{'':>8}{'':>10}{'':>7}  (無し)")
            continue
        print(f"{key:<15}{req:<5}{len(ch):>9}{ch.hz:>8.1f}"
              f"{ch.gap_max_s:>10.3f}{ch.n_reordered:>7}  {ch.frame_id}")
    if run.warnings:
        print("\n警告:")
        for w in run.warnings:
            print(f"  - {w}")
    missing = run.missing_required()
    print()
    if missing:
        print(f"必須トピック欠落: {', '.join(missing)}  → この走行は P2 で棄却される")
        return 1
    print("必須 4 本すべて存在。集計可能。")
    return 0


def _cmd_verify(bag: RunBag, topic_map: dict[str, str], n: int) -> int:
    """cdr (mcap なら mcap) と ros のデコード結果が完全一致することを確認する。"""
    _require_ros()
    cdr_bag = RunBag(paths=bag.paths, storage_id=bag.storage_id,
                     reader="cdr" if bag.storage_id == "sqlite3" else "mcap")
    ros_bag = RunBag(paths=bag.paths, storage_id=bag.storage_id, reader="ros")
    ng = 0
    for key, topic in {**topic_map, **NDT_RECON_TOPICS}.items():
        if not cdr_bag.has(topic):
            print(f"{key:<15} skip (トピック無し)")
            continue
        a = cdr_bag.read(topic, key=key, limit=n)
        b = ros_bag.read(topic, key=key, limit=n)
        m = min(len(a), len(b))
        ok = m > 0 and np.array_equal(a.t_ns[:m], b.t_ns[:m])
        for name in a.fields:
            va, vb = a[name][:m], b[name][:m]
            if va.dtype == object:
                ok &= bool(np.all(va == vb))
            else:
                # float32 フィールド (VelocityReport) も含め、ビット一致を要求する。
                ok &= bool(np.array_equal(va, vb, equal_nan=True))
        print(f"{key:<15}{'OK ' if ok else 'NG '} n={m:<7} fields={','.join(a.fields)}")
        if not ok:
            ng += 1
    print()
    print("一致" if ng == 0 else f"{ng} トピックで不一致")
    return 0 if ng == 0 else 1


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="sfagg.bagio の疎通確認 CLI (bag のトピック一覧・要約・バックエンド一致確認)"
    )
    ap.add_argument("bag", nargs="+", help="bag ディレクトリ / .db3 / カンマ区切り")
    ap.add_argument("--run-id", default="", help="走行 ID (既定: bag ディレクトリ名)")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--summary", action="store_true", help="必須トピックの疎通と欠測ギャップ")
    g.add_argument("--meta", action="store_true", help="meta.json の bags/topic_counts 部分を出す")
    g.add_argument("--verify-decoders", type=int, metavar="N",
                   help="先頭 N メッセージで cdr と ros のデコード一致を確認する")
    ap.add_argument("--no-sha256", action="store_true", help="--meta で sha256 を計算しない")
    add_topic_arguments(ap)
    args = ap.parse_args(argv)

    try:
        bag = open_run(args.bag, storage_id=args.storage_id, reader=args.reader)
        topic_map = topics_from_args(args)
        if args.verify_decoders:
            return _cmd_verify(bag, topic_map, args.verify_decoders)
        if args.meta:
            meta = bag.describe(sha256=not args.no_sha256)
            meta["run_id"] = args.run_id or default_run_id(bag.paths)
            json.dump(meta, sys.stdout, indent=2, ensure_ascii=False)
            print()
            return 0
        if args.summary:
            return _cmd_summary(bag, topic_map, args.run_id)
        _cmd_topics(bag, topic_map)
        return 0
    except BagError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
