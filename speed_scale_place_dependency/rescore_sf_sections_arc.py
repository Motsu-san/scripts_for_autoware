#!/usr/bin/env python3
"""Stage B を新観測量 (区間弧長比) で再採点する。

なぜ再採点が必要か:
    確定 9 区間 (sf_measurement_sections.yaml) の Stage B 採点は
    `score_sf_measurement_sections.py` が sf_map.csv のセル/ティック統計で行ったもので、
    ①集計単位がセル ②ノードのゲート (しかも max_ndt_lateral_correction が
    誤った既定値 0.15) を通した採択サンプルだけ、という 2 つの依存を持っている。
    オフライン集計ツール (speed_scale_estimator_offline_aggregation.md) の観測量は

        x_hat_s = D_arc(区間 s の通過) / ∫ v_wheel dt        (同一の時間窓)

    でノードから完全に独立なので、選定基準もこの観測量で引き直さないと
    「採点した量」と「運用で使う量」が食い違う。実装 #0 がこれ。

    Stage A (地図基準) は観測量に依らないので引き直さない。したがって入力は
    Stage A のルート限定候補 (12 区間) で、出力は「新観測量で B ゲートを通る区間集合」。

採点項目 (旧 B1〜B6 の読み替え。旧との対応を各行に記す):
    B1 カバレッジ    区間を連続で通過できた弧長の割合。区間単位にしたことで実質バイナリ。
                     旧: 採択セルが取れた弧長の割合 >= 0.8 / 新: >= 0.98
    B2 通過の健全性  env_all_zero かつ 停止・欠測なし かつ v_min >= min_speed。
                     旧 B2 (accept_rate) はノードのゲート依存なので観測量が変わった時点で
                     意味を失う。同じ役割 (「その区間で計測が成立するか」) をノード非依存な
                     ハードゲートに置き換えた。
    B3 |a_long| p90  車輪速の 0.3 s 差分。地図クリアランス条件が効いているかの確認。
                     ★実測の結果ハードゲートから QC に降格した (--b3-mode の既定 qc)。理由:
                       (1) B3 が防ごうとしていた窓ズレアーティファクトは、新観測量が
                           区間全体を 1 窓にしたことで消えている (分子と分母が同一窓なので
                           始点・終点の速度差だけで決まり、巡航区間ではほぼゼロ)。
                           根拠が消えた閾値だけが残っている状態だった
                       (2) 残る誤差機構はタイムスタンプ相対オフセット delta による
                           x_hat ~= x_hat_true * (1 + delta * Delta_v / D) で、効くのは
                           両端の**正味の**速度差 Delta_v。B3 は区間内の局所的な荒さ (p90) を
                           見ており、別の統計量。プール回帰 (n=49) の R^2 は
                           Delta_v/D 0.563 に対し |a|p90 0.027。B3 が効いて見えるのは
                           corr(|a|p90, |Delta_v|) = +0.840 の**代理としてのみ**
                       (3) 片側量なので符号が無い。「毎回減速する場所」(構造バイアス、
                           N で消えない) と「たまに強くブレーキする場所」(分散、N で減衰) が
                           同じ値になる。Delta_v/D は符号があるので分離できる
                       (4) x_hat に線形に入らないので補正できない。交通依存がそのまま
                           サンプル損失になる。しかも AND ロールアップと組むと
                           「走行を足すほど区間集合が痩せる」= sigma_run の N を増やす操作が
                           測定定義を劣化させる
                     --b3-mode gate で旧挙動に戻せる。降格しても |a_long| p90 は
                     表・yaml・--pass-report に出続ける (捨てるのは判定だけ)。
                     置き換えの Delta_v/D は実装 #2 で記録のみ (ゲートにはしない)。
    B4 ndt_long 偏差 区間の initial_to_result_relative_pose.x 平均の、ルート全体平均からの偏差。
                     地図歪みの代理。旧はセル平均、新は区間パス平均。閾値は据え置き。
                     ★実測の結果ハードゲートから QC に降格した (--b4-mode の既定 qc)。理由:
                       ① corr(|ndt_long_dev|, |Δx_hat|) = -0.44 で符号が逆。新観測量の
                          走行間再現性を予測しない (旧はセル単位で「<0.03 に絞ると
                          ばらつき 0.196%->0.138%」が根拠だった)
                       ② 基準線の定義が変わると閾値 0.03 の 24% (0.0071 m) 動くので、
                          0.03 付近の区間の採否が定義で反転する
                       ③ ゲートにすると sf_011 が落ちるが加重SE は 0.0072% -> 0.0074% で
                          改善しない。区間を 1 本失うとルート平均が最大 0.024% 動く
                          (extraction doc の部分カバレッジ表) ので割に合わない
                       ④ そもそも B4 の目的 (地図歪み ε_map の大きい場所を避ける) は、
                          差分集計で ε_map が時間不変項として消えることで既に満たされている。
                          x_hat_base をキャリブレーション走行から取る限り B4 は冗長
    B5 走行間再現性  |Δx_hat| (走行間差)。順位付けのみでゲートしない。旧と同じ役割。
    B6 サンプル数    1 パスあたり pose 数。旧のセルサンプル数の読み替え。
    B7 |wz| max      車線変更・回避挙動の検知 (IMU)。新規。P2 の条件を区間採点にも入れる。
    B8 lat_range     区間内の横位置レンジ。新規。同上。
    B8b lat_offset   区間中心線からの横オフセット (中央値の絶対値)。**#3 後半で追加。**
                       B8 のレンジは「区間内でまっすぐ走ったか」しか見ないので、隣車線を
                       一貫して 3 m ずれて走った走行が完璧なデータに見える (レンジ
                       0.75-0.86 m で通過した実測がある)。B8b は「そもそもこの区間の
                       車線を走ったか」を見る。実測の谷は在レーン <= 1.03 m /
                       隣車線 >= 2.37 m で、既定 1.75 m = 車線幅の半分はその中間。
    A8dup 等価クラス  Stage A の `parallel_group` 内で採用が 2 本以上残ったときの重複排除。
                       ゲート落ちではないので `rejected_by` には `A8dup` と別名で入れる。
                       B8b の閾値を車線幅の半分に置く限り 1 グループから 2 本通ることは
                       幾何的に稀だが、地図に重複 lanelet がある場所では起こる
                       (実測 sf_098 / sf_099 は 1.62 m しか離れていない)。

使い方:
    python3 rescore_sf_sections_arc.py candidates.yaml \
        --bag run1=/path/to/a_0.db3 --bag run2=/path/to/b_0.db3 \
        --compare ~/autoware_map/.../sf_measurement_sections.yaml \
        -o sf_measurement_sections_v2.yaml \
        --pass-report passes.csv        # (区間 x 走行) の合否。棄却区間の内訳が残る

実装 #1 (走行別の合否と合格率):
    採否のロールアップは全走行の NG 理由の和集合なので、集約値だけでは
    「0/7 で慢性的に測れない区間」と「6/7 で 1 本だけ不運だった区間」が
    同じ NG:B2 になる。**採否は変えずに**、和集合を取る前の情報を残す:
      表      -> `合格` 列 (合格/通過) と `=== 区間ごとの走行別合否 ===`
      yaml    -> stage_b_arc.{n_runs, n_found, n_pass, pass_rate, per_run}
      CSV     -> --pass-report (yaml が捨てる棄却区間ぶんもここに出る)
    fatal 材料 (geometry_sha256 / weights_sha256 / aggregation) は動かないので
    config_fingerprint は割れない。動くのは warn 側の file hash だけ。

実装 #2 (Delta_v / D の記録):
    x_hat ~= x_hat_true * (1 + delta * Delta_v / D) の Delta_v/D を**記録だけ**する。
    Delta_v = v_exit - v_entry (窓端を積分と同じ流儀で内挿)、D = 車輪速積分 (分母そのもの)。
      表      -> `Dv/D` 列 (パス平均) と走行別合否ブロックの `dv_over_D` 行
      yaml    -> stage_b_arc.{dv_over_D_mean, dv_over_D_sd} と per_run.dv_over_D
      CSV     -> --pass-report の v_entry / v_exit / dv / dv_over_D 列
    **ゲートにはしない。** Delta_v/D も交通依存なので Stage B の区間選定ゲートに
    1:1 で置くと B3 と同じ病理 (N 本の交通から区間の恒久的性質を推定し、AND で痩せる) を
    引き継ぐ。正しい置き場所はパス単位の P2 か x_hat の補正項で、そちらは別実装。
    区間平均 (= 構造バイアス、N で消えない) と散らばり (= 交通分散、N で減衰し補正も効く) を
    分けて出すのはこの判断のための材料。

実装 #3c (走行の交通依存指標):
    Step 0-d の入力レポートに、群レベルの構造比 : 交通比と、走行レベルの停止超過秒 /
    遅延率 / 交通低速% を出す (`sfagg.traffic`)。**足切りには使わない。**
    sigma_run doc §13.3 で「交通による走行の事前選別は不要」が実測で結論されている
    (走行効果は v_min 分散の 70% を占めるのに、どの事前指標も |r| <= 0.33 でそれを
    予測できない)。用途は sigma_run の解釈への注記ひとつ:
      表   -> `=== 走行の交通依存指標 ===`
      yaml -> meta.traffic_context (走行ごとの値と群の分散分解)
    --map があれば A4 対象地物 (stop_line / traffic_light / crosswalk_polygon) からの
    距離を使う。無い場合は地物依存の列 (地物近傍の停止時間 / 交通低速%) が出ない。
    --no-traffic-report で丸ごと止められる (地物距離の総当たりが重い地図のため)。

実装 #5 (ロールアップを AND から合格率へ / --rollup):
    AND ロールアップ (全走行の NG 理由の和集合) は「6/7 で合格する区間」と
    「0/7 の区間」を同じ不採用にする。ただしこの保守性は恣意的ではなく、
    **P2 が区間について AND だから逆算された要請**である
    (`sfagg/aggregate.py` の p2_verdict: 「1 区間でも落ちたら走行を丸ごと捨てる」。
    部分採用のフラグは「作れば必ず使われ、カバレッジバイアスが復活する」ので禁止)。
    合格率で緩めれば区間は増えるが、その区間で落ちる走行が丸ごと消える。
    **得と損が同じ天秤に乗るので、固定閾値 tau には根拠が置けない。**

    そこで走行 1 本あたりの期待測定長 E(S) = P(全区間を通せる) * sum L_s を
    最大化する部分集合を選ぶ。区間 s を足す条件は p_s > sum L / (sum L + L_s)
    (長さがそろえば約 S/(S+1)) で、**S が大きいほど AND に一致する。**
    目標の 9 区間ルートなら閾値 0.90 ＝ 走行 7 本では 6/7 = 0.857 が既に不合格で、
    実質 AND のまま。緩むのは集合が小さいときだけである。

    対象は **P2 と閾値を共有するゲートだけ** (P2_SHARED_GATES = B1/B2/B7/B8/B8b)。
    B3 / B4 / B6 は `P2_GATES` に無いので「先に落とす」論理が成り立たず、
    AND のまま残す (B3 はそもそも --b3-mode で QC に降格済み)。

    **既定は and で、採否は 1 区間も変わらない。** ただし `and` のままでも
    「rate ならどうなったか」を反実仮想として毎回出す (ゲートを外したら影響を出す、
    の裏返し)。出力:
      表   -> `=== ロールアップの天秤 ===` (p_hat / 足す条件 / E の AND 対 合格率)
      yaml -> meta.stage_b_rollup (applied フラグ付き) と
              stage_b_arc.{rollup, n_pass_p2, p2_pass_rate, p2_rejected_by}
      CSV  -> --pass-report の section_n_pass_p2 / section_n_runs
    fatal 材料 (geometry_sha256 / weights_sha256 / map / environment) は
    --rollup rate で区間集合が動いたときだけ変わる。and のままなら不変。

    **この天秤に乗っていないコスト**: P2 で落ちる走行は渋滞に当たった走行に偏るので、
    合格率で緩めるほど残る走行が「空いている側」に寄る。走行の代表性は E では
    測れない (sigma_run doc §13 の交通依存指標で別途見ること)。

実装 #4 (delta 補正の QC 併記):
    --delta-ms を渡すと x_hat_true = x_hat / (1 + delta * Delta_v/D) を **QC として**
    併記する。**観測量そのものは変えない** (yaml の x_hat_* も採否も不変) ので
    config_fingerprint は割れない。delta を渡さなくても「delta 1 ms あたりの x_hat の
    ずれ」(= 感度) は出るので、delta の値を決めていない段階でも読める。
"""

from __future__ import annotations

import argparse
import hashlib
import math
import sqlite3
import struct
import sys
from pathlib import Path
from typing import Optional

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import environment as sfenv  # noqa: E402  実装 #1b
from sfagg import observable as sfobs  # noqa: E402  実装 #4
from sfagg import sections as sfsec  # noqa: E402  実装 #2
from sfagg import traffic as sftraffic  # noqa: E402  実装 #3c

# 新 Stage B の既定閾値。B1/B2 は offline_aggregation.md の P2 と同じ値に合わせてある
# (区間採点と走行採否で条件が食い違うと、採点を通った区間で走行が落ち続ける)。
DEFAULTS = dict(
    min_coverage=0.98,        # B1
    min_speed=6.0,            # B2  ノードの min_velocity と同じ
    max_a_long_p90=0.2,       # B3  旧 Stage B と同一
    max_ndt_long_dev=0.03,    # B4  旧 Stage B と同一
    min_poses_per_pass=30,    # B6
    max_wz=0.05,              # B7  ノードの 0.0105 ではない (下記)
    max_lat_range_m=3.0,      # B8
    max_lat_offset_m=1.75,    # B8b  車線幅 3.5 m の半分。実測の谷 1.03/2.37 m の中間
)

# 実装 #5。**P2 (走行採否) と閾値を共有しているゲート**だけを合格率ロールアップの
# 対象にする。根拠は sigma_run doc §14.13: 「毎回棄却される区間を採用すると走行を
# 失い続けるので Stage B で先に落とす」という AND ロールアップの設計理由は、
# `sfagg.aggregate.P2_GATES` に同じ量があるゲートにしか成り立たない。
#   共有する   B1 coverage / B2 (contiguous, env_all_zero, v_min) / B7 wz /
#              B8 lat_range / B8b lat_off_med   -> `sfagg.aggregate.P2_GATES` に同名がある
#   共有しない B3 |a|p90 (P2_GATES に無い。だから §14.3 で QC に降格できた) /
#              B4 ndt_long 偏差 (区間の集約量。そもそも走行に帰属できない) /
#              B6 n_poses (sfagg 側に min_poses ゲートは無い)
# 共有しないゲートを AND で積むのは「P2 で失う走行」と交換になっていない純粋な
# サンプル損失なので、緩める緩めないの議論の対象外。ここでは AND のまま残す。
P2_SHARED_GATES: tuple[str, ...] = ("B1", "B2", "B7", "B8", "B8b")

TOPICS = dict(
    pose="/localization/pose_estimator/pose",
    velocity="/vehicle/status/velocity_status",
    imu="/sensing/imu/imu_data",
    ndt="/localization/pose_estimator/initial_to_result_relative_pose",
    environment_id="/localization/environment_adaptor/debug/environment_id",
)


# ---------------------------------------------------------------------------
# bag 読み出し (CDR を直接デコードする。rclpy / rosbag2_py を要求しない)
# ---------------------------------------------------------------------------
def _rows(db: Path, topic: str):
    con = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
    try:
        hit = con.execute("select id from topics where name=?", (topic,)).fetchone()
        if hit is None:
            return []
        return list(con.execute(
            "select data from messages where topic_id=? order by timestamp", (hit[0],)))
    finally:
        con.close()


def _header(d: bytes, align: int) -> tuple[int, int]:
    """CDR の std_msgs/Header を読み、(stamp_ns, header 直後のオフセット) を返す。"""
    sec, nsec = struct.unpack_from("<iI", d, 4)
    off = 12
    (n,) = struct.unpack_from("<I", d, off)
    off += 4 + n
    off = 4 + ((off - 4 + align - 1) // align) * align
    return sec * 10**9 + nsec, off


def read_pose(db: Path, topic: str) -> np.ndarray:
    """-> (t_ns, x, y, z, qx, qy, qz, qw)"""
    out = []
    for (d,) in _rows(db, topic):
        t, off = _header(d, 8)
        out.append((t,) + struct.unpack_from("<7d", d, off))
    return np.asarray(out, dtype=float)


def read_velocity(db: Path, topic: str) -> np.ndarray:
    """-> (t_ns, longitudinal_velocity)"""
    out = []
    for (d,) in _rows(db, topic):
        t, off = _header(d, 4)
        (lon,) = struct.unpack_from("<f", d, off)
        out.append((t, lon))
    return np.asarray(out, dtype=float)


def read_imu_wz(db: Path, topic: str) -> np.ndarray:
    """-> (t_ns, angular_velocity.z)。orientation 4d + covariance 9d の後ろ。"""
    out = []
    for (d,) in _rows(db, topic):
        t, off = _header(d, 8)
        (wz,) = struct.unpack_from("<d", d, off + 15 * 8)
        out.append((t, wz))
    return np.asarray(out, dtype=float)


def read_ndt(db: Path, topic: str) -> np.ndarray:
    """-> (t_ns, position.x, position.y) = NDT 補正の縦 / 横"""
    out = []
    for (d,) in _rows(db, topic):
        t, off = _header(d, 8)
        v = struct.unpack_from("<7d", d, off)
        out.append((t, v[0], v[1]))
    return np.asarray(out, dtype=float)


def read_int32(db: Path, topic: str) -> np.ndarray:
    """-> (t_ns, data)。tier4_debug_msgs/Int32Stamped。"""
    out = []
    for (d,) in _rows(db, topic):
        sec, nsec = struct.unpack_from("<iI", d, 4)
        (v,) = struct.unpack_from("<i", d, 12)
        out.append((sec * 10**9 + nsec, v))
    return np.asarray(out, dtype=float)


# ---------------------------------------------------------------------------
# 区間の幾何
# ---------------------------------------------------------------------------
# `Section` / `load_sections` / `project_to_polyline` / 窓の確定は sfagg.sections
# (実装 #2) に移した。ここに素形として書いていたものがそのまま向こうの中身で、
# 窓 10 項目がビット一致することは test_sfagg_sections.py [7] が凍結コピーで確認している。


def integrate_velocity(V: np.ndarray, t0: int, t1: int) -> Optional[float]:
    """[t0, t1] の車輪速積分。台形則 + 両端の線形内挿。

    ノードの calc_mean_velocity_report と同じ流儀 (窓端を内挿してから平均) にしてある。
    """
    t = V[:, 0]
    v = V[:, 1]
    i0 = int(np.searchsorted(t, t0))
    i1 = int(np.searchsorted(t, t1))
    if i0 == 0 or i1 >= len(t) or i1 <= i0:
        return None

    def at(tq: float) -> float:
        j = int(np.searchsorted(t, tq))
        a, b = j - 1, j
        return float(v[a] + (tq - t[a]) / (t[b] - t[a]) * (v[b] - v[a]))

    ts = np.r_[float(t0), t[i0:i1], float(t1)]
    vs = np.r_[at(t0), v[i0:i1], at(t1)]
    return float(np.trapz(vs, ts * 1e-9))


def velocity_at(V: np.ndarray, tq: int) -> Optional[float]:
    """時刻 tq [ns] の車輪速。`integrate_velocity` の窓端内挿と同じ流儀 (実装 #2)。

    Delta_v は「窓端の正味の速度差」なので、積分に使ったのと同じ内挿で端を取らないと
    観測量と整合しない (最近傍サンプルで代用すると 100 Hz でも 0.05 m/s ずれる)。
    """
    t, v = V[:, 0], V[:, 1]
    j = int(np.searchsorted(t, tq))
    if j <= 0 or j >= len(t):
        return None
    a, b = j - 1, j
    return float(v[a] + (tq - t[a]) / (t[b] - t[a]) * (v[b] - v[a]))


# ---------------------------------------------------------------------------
# 1 区間 1 走行 = 1 パスの切り出しと観測量
# ---------------------------------------------------------------------------
def extract_pass(sec: "sfsec.Section", run: dict, cfg: dict) -> dict:
    V = run["vel"]
    Iw = run["imu"]
    N = run["ndt"]
    E = run["env"]
    P = run["pose"]
    xy = P[:, 1:3]
    t_pose = P[:, 0]

    # 窓の確定 (ゲート -> 最長の連続塊 -> s=eps / s=L-eps の線形補間) は sfagg.sections。
    params = sfsec.AggregationParams(
        lateral_gate_m=cfg["lateral_gate"],
        max_dheading_deg=cfg["max_dheading_deg"],
        boundary_eps_m=cfg["boundary_eps"],
        clamp_trim_m=cfg["clamp_trim"])
    w = sfsec.extract_pass(sec, t_pose, xy, params)
    if not w.found:
        return dict(found=False, reason=w.reason)
    s_along, lat_signed, dh = w.s_along, w.lat_signed, w.dheading
    p_entry, p_exit = w.p_entry, w.p_exit
    core, qc = w.core, w.qc

    span_m = w.span_m
    coverage = w.coverage

    pts = np.vstack([p_entry, xy[core], p_exit])
    d_arc = float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))
    d_chord = float(np.linalg.norm(p_exit - p_entry))
    t0, t1 = w.t_entry_ns, w.t_exit_ns
    d_wheel = integrate_velocity(V, t0, t1)
    if d_wheel is None or d_wheel <= 0:
        return dict(found=False, reason="velocity_window_not_covered")

    # Delta_v / D (実装 #2、記録のみでゲートしない)。
    #   x_hat ~= x_hat_true * (1 + delta * Delta_v / D),  Delta_v = v_exit - v_entry
    # velocity_status が pose に対して delta だけ遅れていると、同じ窓で積分した
    # 分母が delta*Delta_v だけずれる (窓の両端の速度差だけで決まる)。
    # B3 (|a_long| p90) は区間内の局所的な荒さを見ており、効くのは両端の正味差なので
    # 別の統計量。D は区間の公称長ではなく分母そのもの (車輪速積分) を使う。
    v_entry = velocity_at(V, t0)
    v_exit = velocity_at(V, t1)
    dv = (v_exit - v_entry) if (v_entry is not None and v_exit is not None) else float("nan")
    dv_over_D = dv / d_wheel

    # --- 窓内の QC -----------------------------------------------------
    vm = (V[:, 0] >= t0) & (V[:, 0] <= t1)
    v_win = V[vm]
    vt = v_win[:, 0] * 1e-9
    vv = v_win[:, 1]
    # a_long は旧 Stage B と同じ統計量になるよう 2 段で作る。
    #   ① 車輪速の 0.3 s 差分 を pose 時刻 (= ノードのティック相当, 10 Hz) で評価
    #      (plot_speed_scale_factor_map.py:633 と同じ。IMU の linear_acceleration.x は
    #       g*sin(pitch) を含むので使わない)
    #   ② それを弧長 24.8 m ビン (sf_map.csv のセルと同じ幅) で平均してから p90
    # ②を省くと車輪速の量子化 0.0102 m/s が 0.0102/0.3 = 0.034 m/s^2 の見かけの
    # 加速度として残り、p90 が 1.8 倍に膨らんで閾値 0.2 の意味が変わる (実測)。
    a_long_tick = np.array([])
    a_long_bins = np.array([])
    if len(vt) > 5 and len(core) > 1:
        pt = t_pose[core] * 1e-9
        a_long_tick = (np.interp(pt + 0.15, vt, vv) - np.interp(pt - 0.15, vt, vv)) / 0.3
        edge = np.arange(0.0, sec.total_m + cfg["cell_m"], cfg["cell_m"])
        b = np.clip(np.searchsorted(edge, s_along[core], side="right") - 1, 0, len(edge) - 2)
        a_long_bins = np.array([a_long_tick[b == j].mean()
                                for j in np.unique(b) if (b == j).sum() > 0])

    im = (Iw[:, 0] >= t0) & (Iw[:, 0] <= t1)
    wz = np.abs(Iw[im, 1])
    nm = (N[:, 0] >= t0) & (N[:, 0] <= t1)
    em = (E[:, 0] >= t0) & (E[:, 0] <= t1) if len(E) else np.zeros(0, dtype=bool)

    # 横位置・ヘディングの QC はクランプ試料を外した部分 (w.qc) だけで取る。
    lat_core = lat_signed[qc]
    pose_gap = float(np.max(np.diff(t_pose[core]) * 1e-9)) if len(core) > 1 else float("nan")
    vel_gap = float(np.max(np.diff(v_win[:, 0]) * 1e-9)) if len(v_win) > 1 else float("nan")
    imu_gap = float(np.max(np.diff(Iw[im, 0]) * 1e-9)) if im.sum() > 1 else float("nan")

    # ndt_step_resid: pose の 10 Hz ステップ長 - 同区間の車輪速積分。
    # initial_to_result_relative_pose (debug 出力) が無い環境での冗長系。
    resid = []
    for a, b in zip(core[:-1], core[1:]):
        dw = integrate_velocity(V, int(t_pose[a]), int(t_pose[b]))
        if dw is not None:
            resid.append(float(np.linalg.norm(xy[b] - xy[a])) - dw)
    resid = np.asarray(resid)

    return dict(
        found=True,
        n_poses=int(len(core)),
        n_vel=int(len(v_win)),
        n_imu=int(im.sum()),
        t_entry_ns=t0, t_exit_ns=t1,
        duration_s=(t1 - t0) * 1e-9,
        span_m=span_m,
        coverage=float(coverage),
        d_arc_m=d_arc, d_chord_m=d_chord, d_wheel_m=d_wheel,
        v_entry=v_entry if v_entry is not None else float("nan"),
        v_exit=v_exit if v_exit is not None else float("nan"),
        dv=dv, dv_over_D=dv_over_D,
        x_hat_arc=d_arc / d_wheel,
        x_hat_chord=d_chord / d_wheel,
        arc_chord_pct=100.0 * (d_arc - d_chord) / d_chord,
        contiguous=w.contiguous,
        env_all_zero=bool((E[em, 1] == 0).all()) if em.any() else False,
        n_env=int(em.sum()),
        v_min=float(vv.min()), v_max=float(vv.max()),
        v_mean=d_wheel / max((t1 - t0) * 1e-9, 1e-9),
        a_long_p90=float(np.percentile(np.abs(a_long_bins), 90))
        if len(a_long_bins) else float("nan"),
        a_long_p90_tick=float(np.percentile(np.abs(a_long_tick), 90))
        if len(a_long_tick) else float("nan"),
        wz_abs_p99=float(np.percentile(wz, 99)) if len(wz) else float("nan"),
        wz_abs_max=float(wz.max()) if len(wz) else float("nan"),
        wz_over_node_gate_frac=float(np.mean(wz > 0.0105)) if len(wz) else float("nan"),
        lat_range_m=float(lat_core.max() - lat_core.min()),
        # B8b。**中央値を使う** — 車線変更が入った走行では平均が 2 車線の中間に落ちて
        # 「在レーン」に見えてしまう。車線変更そのものは B7 / B8 が見る。平均も記録するのは
        # §6.4 / §12.5 の表 (平均で出している) と突き合わせるため。
        lat_off_med_m=float(np.median(lat_core)),
        lat_off_mean_m=float(lat_core.mean()),
        lat_profile=(np.asarray(s_along[qc]), np.asarray(lat_core)),
        dheading_p95=float(np.percentile(dh[qc], 95)),
        ndt_long_mean=float(N[nm, 1].mean()) if nm.any() else float("nan"),
        ndt_long_absmax=float(np.abs(N[nm, 1]).max()) if nm.any() else float("nan"),
        ndt_lat_absmax=float(np.abs(N[nm, 2]).max()) if nm.any() else float("nan"),
        ndt_step_resid_std_mm=float(resid.std(ddof=1) * 1000) if len(resid) > 1 else float("nan"),
        pose_gap_max_s=pose_gap, vel_gap_max_s=vel_gap, imu_gap_max_s=imu_gap,
    )


def gate_pass(p: dict, cfg: dict) -> list[str]:
    """1 パスが落ちた項目を返す。B5 はゲートしないので出てこない。"""
    if not p.get("found"):
        return ["B1"]
    bad = []
    if p["coverage"] < cfg["min_coverage"]:
        bad.append("B1")
    if not (p["contiguous"] and p["env_all_zero"] and p["v_min"] >= cfg["min_speed"]):
        bad.append("B2")
    # B3 は既定で QC に降格した (--b3-mode)。理由は本ファイル冒頭の docstring 参照。
    if (cfg.get("b3_mode", "qc") == "gate"
            and not (p["a_long_p90"] <= cfg["max_a_long_p90"])):
        bad.append("B3")
    if p["n_poses"] < cfg["min_poses_per_pass"]:
        bad.append("B6")
    if not (p["wz_abs_max"] <= cfg["max_wz"]):
        bad.append("B7")
    if not (p["lat_range_m"] <= cfg["max_lat_range_m"]):
        bad.append("B8")
    if not (abs(p["lat_off_med_m"]) <= cfg["max_lat_offset_m"]):
        bad.append("B8b")
    return bad


def resolve_parallel_groups(ok: list, cfg: dict, apply: bool = True) -> list[dict]:
    """A8 の等価クラスごとに採用を 1 本に絞る (#3 後半)。

    Stage A は pose を持たないので「この N 本は同じ場所の候補」までしか言えない。
    どの車線を実際に走ったかを決められるのはここだけである。

    **重みを触らないのが要点。** 代表を選んで残りを採用集合から外せば、出力 yaml には
    1 グループ 1 区間しか入らないので、`sfagg` の長さ重み `w_s = L_s / ΣL` は
    そのままでグループ単位の重みになる。重みの式を変えると `weights_sha256` の
    意味が変わり、サンプル数重みへの退行を検出する仕掛け (実装 #7) が鈍る。

    選択基準は走行平均の |横オフセット中央値|。B8b を車線幅の半分に置く限り
    1 グループから 2 本残るのは幾何的に稀なので、ここは主に安全網である。

    `apply=False` は判定を書き込まずにログだけ返す。実装 #5 が `--rollup and` の
    ままで「rate ならどうなったか」を出すのに使う (採否に触れずに反実仮想を出す)。
    """
    by_group: dict = {}
    for r in ok:
        gid = r.get("group")
        if gid:
            by_group.setdefault(gid, []).append(r)
    log = []
    for gid, members in sorted(by_group.items()):
        if len(members) < 2:
            continue
        def score(r):
            v = [abs(q["lat_off_med_m"]) for q in r["got"]]
            return float(np.mean(v)) if v else float("inf")
        ranked = sorted(members, key=lambda r: (score(r), r["sec"].section_id))
        win, rest = ranked[0], ranked[1:]
        for r in rest:
            if apply:
                r["bad"] = sorted(set(r["bad"]) | {"A8dup"})
                r["dup_of"] = win["sec"].section_id
        gap = score(rest[0]) - score(win)
        log.append(dict(group=gid, winner=win["sec"].section_id,
                        dropped=[r["sec"].section_id for r in rest],
                        scores={r["sec"].section_id: round(score(r), 3) for r in ranked},
                        gap=gap,
                        # 車線どうしなら差は車線幅ぶん (約 3.5 m) 出る。0.5 m 未満なら
                        # 「隣車線かどうか」ではない別の理由で並んでいる (地図の重複
                        # lanelet など)。自動で選ばず人に見せる。
                        ambiguous=bool(gap < 0.5)))
    return log


def select_by_expected_yield(cands: list, rids: list[str],
                             exact_max: int = 16) -> dict:
    """P2 の all-or-nothing を前提に、期待収量が最大の区間集合を選ぶ (実装 #5)。

    **なぜ AND を単純に合格率へ緩められないか。** P2 は区間について AND で
    (`sfagg/aggregate.py` の `p2_verdict`: 「1 区間でも落ちたら走行を丸ごと捨てる」)、
    部分採用のフラグは設計で禁止されている (作れば必ず使われ、カバレッジバイアスが
    復活する)。したがって合格率 p_s の区間を採用集合に足すと、その区間ぶんの長さが
    増える代わりに **採択される走行が p_s 倍に減る**。得と損が同じ天秤に乗るので、
    「合格率 tau 以上なら採る」という固定閾値には根拠が置けない。

    代わりに走行 1 本 (の試行) あたりに期待できる測定長

        E(S) = P(S の全区間を 1 走行で通せる) * sum_{s in S} L_s

    を最大化する。長さがそろっていれば区間 s を足す条件は

        p_s > sum L / (sum L + L_s)     (S 本そろった集合では約 S/(S+1))

    で、**S が大きいほど 1 に漸近する = AND に一致する。** つまりこの規則は AND を
    捨てるものではなく、「AND が過保護になるのは集合が小さいときだけ」という
    境界を引くものである。目標の 9 区間ルートなら閾値は 0.90 で、走行 7 本の
    標本では 6/7 = 0.857 が既に不合格 ＝ 実質 AND のままになる。

    同時通過は積 (独立仮定) ではなく **実データの走行集合の積集合**で数える。
    交通で落ちる走行は区間をまたいで相関するので独立仮定は当てにならない
    (実測: p^2 = 0.51 に対し実際は 4/7 = 0.57)。

    候補が `exact_max` 本以下なら全部分集合を総当たりする。貪欲法は
    「単独では損だが組めば得」な組を取り逃すので、取り逃したかどうかを
    自分で判定できない。本数が増えたときだけ貪欲に落とし、どちらで解いたかを
    出力に残す。
    """
    n_runs = len(rids)
    items = sorted(((r["sec"].section_id, float(r["sec"].length_m),
                     frozenset(r["p2_ok"])) for r in cands),
                   key=lambda t: t[0])
    allruns = frozenset(rids)

    def ev(idx) -> tuple[float, int, float]:
        """(期待収量 [m/走行], 同時通過した走行数, 総延長 [m])。"""
        if not idx:
            return 0.0, n_runs, 0.0
        acc = allruns
        tot = 0.0
        for i in idx:
            acc &= items[i][2]
            tot += items[i][1]
        return len(acc) / n_runs * tot, len(acc), tot

    trace = []
    if len(items) <= exact_max:
        method = "exact"
        best: tuple[int, ...] = ()
        best_e = 0.0
        best_key = None
        for mask in range(1, 1 << len(items)):
            idx = tuple(i for i in range(len(items)) if mask >> i & 1)
            e, _, _ = ev(idx)
            if e <= 0.0:
                # 収量ゼロの集合を「選んだ」ことにしない。1 走行も通していない
                # 区間しか無い場合は空集合が答え (呼び出し側で除いているはずだが、
                # この関数単体でも正しくしておく)。
                continue
            # 同点は「区間数が多いほう」を優先し、それも同じなら id 順。
            # 区間数が多いほうが場所間ばらつき sigma_b の材料が増えるので情報量が多い。
            # 決定性のためにここまで書き下す (集合の列挙順に依存させない)。
            key = (e, len(idx), tuple(-i for i in idx))
            if best_key is None or key > best_key:
                best, best_e, best_key = idx, e, key
    else:
        method = "greedy"
        best, best_e = (), 0.0
        while True:
            cand = None
            for i in range(len(items)):
                if i in best:
                    continue
                e, _, _ = ev(best + (i,))
                if cand is None or e > cand[0] + 1e-12:
                    cand = (e, i)
            if cand is None or cand[0] <= best_e + 1e-12:
                break
            best = tuple(sorted(best + (cand[1],)))
            best_e = cand[0]
            trace.append((items[cand[1]][0], cand[0]))

    e_rate, keep_rate, len_rate = ev(best)
    and_idx = tuple(i for i, it in enumerate(items) if len(it[2]) == n_runs)
    e_and, keep_and, len_and = ev(and_idx)
    return dict(
        method=method, n_runs=n_runs,
        items=[dict(section_id=sid, length_m=L, n_pass_p2=len(m))
               for sid, L, m in items],
        selected=[items[i][0] for i in best],
        selected_yield=e_rate, selected_runs=keep_rate, selected_len=len_rate,
        and_selected=[items[i][0] for i in and_idx],
        and_yield=e_and, and_runs=keep_and, and_len=len_and,
        greedy_trace=trace,
    )


def weighted_se(d: np.ndarray, w: np.ndarray) -> float:
    """長さ加重平均の標準誤差。extraction doc の「SE (長さ加重版)」と同一式。"""
    n = len(d)
    if n < 2:
        return float("nan")
    m = float((w * d).sum())
    return float(math.sqrt(float((w**2 * (d - m) ** 2).sum()) * n / (n - 1)))


def _per_run_entry(p: dict, bad: list[str]) -> dict:
    """yaml に残す 1 走行ぶんの合否と主要な素の値 (実装 #1)。

    区間の集約値 (min / max) は「どの走行で落ちたか」を消してしまう。
    後から Stage B を回し直さずに合格率や走行別の内訳を数えられるように、
    ゲートに使った量だけを走行ごとに素で残す。
    """
    if not p.get("found"):
        return dict(found=False, reason=p.get("reason"), rejected_by=["B1"])
    return dict(
        found=True,
        rejected_by=list(bad) or None,
        coverage=round(float(p["coverage"]), 4),
        n_poses=int(p["n_poses"]),
        v_min=round(float(p["v_min"]), 3),
        a_long_p90=round(float(p["a_long_p90"]), 4),
        wz_abs_max=round(float(p["wz_abs_max"]), 5),
        lat_range_m=round(float(p["lat_range_m"]), 3),
        lat_off_med_m=round(float(p["lat_off_med_m"]), 3),
        lat_off_mean_m=round(float(p["lat_off_mean_m"]), 3),
        # 実装 #2: 記録のみ。ゲートには使っていない
        v_entry=round(float(p["v_entry"]), 3),
        v_exit=round(float(p["v_exit"]), 3),
        dv=round(float(p["dv"]), 3),
        dv_over_D=round(float(p["dv_over_D"]), 6),
        x_hat_arc=round(float(p["x_hat_arc"]), 6),
    )


def main() -> None:
    ap = argparse.ArgumentParser(
        description="Stage B を新観測量 (区間弧長比) で再採点する (実装 #0)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("candidates", type=Path, help="Stage A のルート限定候補 yaml")
    ap.add_argument("--bag", action="append", required=True, metavar="ID=PATH",
                    help="走行 ID と .db3 のパス。複数指定可")
    ap.add_argument("--b3-mode", choices=("qc", "gate"), default="qc",
                    help="B3 (|a_long| p90) をハードゲートにするか QC 記録に留めるか。"
                         "既定 qc = 記録のみ。理由は本ファイル冒頭の docstring 参照")
    ap.add_argument("--b4-mode", choices=("qc", "gate"), default="qc",
                    help="B4 (ndt_long 偏差) をハードゲートにするか QC 記録に留めるか。"
                         "既定 qc = 記録のみ。理由は本ファイル冒頭の docstring 参照")
    ap.add_argument("--rollup", choices=("and", "rate"), default="and",
                    help="区間の採否を全走行の NG 理由の和集合 (and、既定) で決めるか、"
                         "P2 共有ゲートの合格率と期待収量 (rate) で決めるか。実装 #5。"
                         "rate でも B3 / B4 / B6 は AND のまま (P2 と閾値を共有しない)")
    ap.add_argument("--compare", type=Path, default=None,
                    help="現行の確定区間 yaml。区間集合が変わったかを判定する")
    ap.add_argument("--map", type=Path, default=None,
                    help="lanelet2_map.osm。省略時は候補 yaml の meta.map_file を "
                         "候補 yaml と同じディレクトリから探す")
    ap.add_argument("--env-source", choices=("ll2", "topic"), default="ll2",
                    help="B2 の env_all_zero を LL2 の degenerate_area 判定で作るか "
                         "(実装 #1b、既定)、記録トピックから取るか (実装 #0 の挙動)")
    ap.add_argument("-o", "--output", type=Path, default=None, help="再採点済み yaml (v2)")
    ap.add_argument("--no-traffic-report", action="store_true",
                    help="走行の交通依存指標 (実装 #3c) を出さない。"
                         "採点結果は変わらない (元から判定に使っていない)")
    ap.add_argument("--delta-ms", type=float, default=None,
                    help="[ms] velocity_status の pose に対する相対オフセット δ。"
                         "渡すと採用区間の x_hat に δ 補正を掛けた値を **QC として"
                         "併記** する (実装 #4)。採否も出力 yaml の x_hat も変えない")
    ap.add_argument("--pass-report", type=Path, default=None,
                    help="(区間 x 走行) の合否 CSV。-o の yaml は採用区間しか残さないので、"
                         "棄却区間の内訳を後から数えたいときはこちら (実装 #1)")
    ap.add_argument("--lateral-gate", type=float, default=8.0)
    ap.add_argument("--max-dheading-deg", type=float, default=60.0)
    ap.add_argument("--boundary-eps", type=float, default=0.5,
                    help="観測量の窓を s=0 / s=L で切るときの逃げ幅 [m]")
    ap.add_argument("--clamp-trim", type=float, default=1.0,
                    help="横位置 QC からクランプ試料を外す幅 [m]")
    ap.add_argument("--cell", type=float, default=24.8,
                    help="B3 の a_long を平均する弧長ビン幅 [m]。sf_map.csv のセルと同じ幅")
    for k, v in DEFAULTS.items():
        ap.add_argument(f"--{k.replace('_', '-')}", type=type(v), default=v)
    args = ap.parse_args()

    cfg = {k: getattr(args, k) for k in DEFAULTS}
    cfg.update(b3_mode=args.b3_mode,
               lateral_gate=args.lateral_gate,
               max_dheading_deg=args.max_dheading_deg,
               boundary_eps=args.boundary_eps,
               clamp_trim=args.clamp_trim,
               cell_m=args.cell)

    _ss = sfsec.load_sections(args.candidates)
    sections, doc = _ss.sections, _ss.doc

    # env 判定に使う地図。候補 yaml は meta.map_file / meta.map_sha256 を持っている
    # (extract_sf_measurement_sections.py が書く) ので、既定はそこから引く。
    # 地図パス。env 判定 (ll2) と実装 #3c の A4 対象地物の両方が使う。
    map_path = Path(args.map).expanduser() if args.map else None
    envmap = None
    if args.env_source == "ll2":
        cmeta = (doc.get("meta") or {})
        name = cmeta.get("map_file", "lanelet2_map.osm")
        if args.map:
            map_path = Path(args.map).expanduser()
        else:
            # 候補 yaml は map_file をファイル名だけで持つので、置かれ得る場所を順に見る。
            # 確定区間 yaml (--compare) は地図と同じディレクトリに置く運用。
            cands = [args.candidates.parent / name]
            if args.compare:
                cands.append(args.compare.expanduser().parent / name)
            map_path = next((c for c in cands if c.exists()), cands[0])
        if not map_path.exists():
            sys.exit(f"地図が無い: {map_path}  (--map で指定するか --env-source topic)")
        envmap = sfenv.load_environment_map(map_path)
        want = cmeta.get("map_sha256")
        if want and want != envmap.map_sha256:
            sys.exit(f"地図が候補 yaml と違う: {map_path}\n"
                     f"  meta.map_sha256 {want[:16]}... != {envmap.map_sha256[:16]}...")
        print(f"env 判定: {map_path.name} の {envmap.param.area_type} "
              f"{len(envmap)} 領域 (" + ", ".join(
                  f"way {a.way_id} {a.subtype} -> env {a.environment_id}"
                  for a in envmap.areas) + ")")
        for w in envmap.warnings:
            print(f"  ! {w}")

    v5b: list[tuple[str, int, int]] = []
    runs = {}
    for spec in args.bag:
        if "=" not in spec:
            sys.exit(f"--bag は ID=PATH 形式: {spec}")
        rid, path = spec.split("=", 1)
        db = Path(path).expanduser()
        if not db.exists():
            sys.exit(f"bag が無い: {db}")
        pose = read_pose(db, TOPICS["pose"])
        env_topic = read_int32(db, TOPICS["environment_id"])
        if args.env_source == "ll2":
            # 実装 #1b。LL2 の degenerate_area 点-多角形判定で env_id を作り直す。
            # トピック (debug 出力) への依存を切るのが目的で、値そのものは変わらない
            # ことを V5b で毎回確認する。
            env_used = np.column_stack(
                [pose[:, 0], envmap.classify(pose[:, 1], pose[:, 2]).astype(float)])
        else:
            env_used = env_topic
        runs[rid] = dict(
            path=db,
            pose=pose,
            vel=read_velocity(db, TOPICS["velocity"]),
            imu=read_imu_wz(db, TOPICS["imu"]),
            ndt=read_ndt(db, TOPICS["ndt"]),
            env=env_used,
            env_topic=env_topic,
        )
        r = runs[rid]
        print(f"{rid}: pose {len(r['pose']):,} / vel {len(r['vel']):,} / imu {len(r['imu']):,} "
              f"/ ndt {len(r['ndt']):,} / env {len(r['env']):,} ({args.env_source})")
        if args.env_source == "ll2" and len(env_topic):
            # V5b をここでも回す。不一致が出たら座標系か subtype マップが動いている。
            t_env = env_topic[:, 0].astype(np.int64)
            j = np.searchsorted(pose[:, 0].astype(np.int64), t_env)
            ok = (j < len(pose)) & (
                pose[np.clip(j, 0, len(pose) - 1), 0].astype(np.int64) == t_env)
            bad = int((env_topic[ok, 1] != env_used[j[ok], 1]).sum())
            n_cmp = int(ok.sum())
            print(f"      V5b: 記録トピックと {n_cmp:,} サンプル比較 / 不一致 {bad}"
                  + ("  (100.000% 一致)" if bad == 0 else "  ★要調査"))
            v5b.append((rid, n_cmp, bad))
        elif args.env_source == "ll2":
            print(f"      V5b: {TOPICS['environment_id']} が無いので比較しない "
                  "(LL2 判定だけで採点する)")
        if len(r["ndt"]) == 0:
            sys.exit(f"{rid}: {TOPICS['ndt']} が無い。B4 が採点できないので中断")

    rids = list(runs)
    print(f"候補 {len(sections)} 区間 / 走行 {len(rids)} 本")

    # --- 走行の交通依存指標 (実装 #3c) ----------------------------------
    # **足切りではない。** doc §13.3 で事前選別は無効と実測されているので、ここは
    # σ_run の解釈に添える注記を作るだけ。判定に使わないことを担保するため、
    # この結果は `scored` にも `bad` にも一切入れない (出力は表と meta のみ)。
    traffic_ctx = None
    if not args.no_traffic_report:
        try:
            feat = (sftraffic.load_stop_features(map_path)
                    if map_path is not None else None)
            traffic_ctx = sftraffic.analyze(
                [sftraffic.make_track(rid, runs[rid]["pose"], runs[rid]["vel"])
                 for rid in rids],
                feat=feat, map_file=(map_path.name if map_path else None))
            print()
            print(sftraffic.report(traffic_ctx))
        except sftraffic.TrafficError as e:
            print(f"\n! 交通依存指標を出せない: {e} (採点は続ける)")

    # B4 の基準線: ルート全体の ndt_long 平均。旧 Stage B が sf_map.csv の全セル平均を
    # 使っていたのと同じ役割。速度で下切りするのはノードの min_velocity ゲートを通った
    # セルだけが sf_map に載っていたことに合わせるため。
    # 距離加重にするのは、旧 Stage B の基準線が sf_map.csv の「セル平均」= 空間平均
    # だったのに対し、素の時間平均は低速部を過大に重み付けしてしまうため。
    # v で下切りするのは巡航中の共通オフセットを見たいから (ノードの min_velocity と同値)。
    base = []
    for rid in rids:
        N, V = runs[rid]["ndt"], runs[rid]["vel"]
        v_at = np.interp(N[:, 0], V[:, 0], V[:, 1])
        m = v_at >= cfg["min_speed"]
        w = np.clip(v_at * np.gradient(N[:, 0]) * 1e-9, 0.0, None)[m]
        base.append(float(np.average(N[m, 1], weights=w)))
    ndt_baseline = float(np.mean(base))
    print(f"B4 の基準線 (ルート全体・v>={cfg['min_speed']} m/s・距離加重の ndt_long 平均): "
          f"{ndt_baseline:+.4f} m  " + " / ".join(f"{rid} {b:+.4f}" for rid, b in zip(rids, base)))
    print("  ※ 旧 Stage B の基準線は sf_map.csv の全セル平均 -0.0244 m だった。"
          "差 {:+.4f} m はノードのゲートを通った採択サンプルだけを平均していたことによる"
          .format(ndt_baseline - (-0.0244)))
    print("     この差は B4 の閾値 0.03 m の {:.0f}% に相当するので、"
          "0.03 付近の区間の採否は基準線の定義で反転する".format(
              100 * abs(ndt_baseline - (-0.0244)) / cfg["max_ndt_long_dev"]))

    passes = {s.section_id: {rid: extract_pass(s, runs[rid], cfg) for rid in rids}
              for s in sections}

    # --- 採点 ----------------------------------------------------------
    scored = []
    for s in sections:
        pr = passes[s.section_id]
        # 走行ごとの合否をまず持つ (実装 #1)。採否はこれまでどおり全走行の NG 理由の
        # 和集合 (AND ロールアップ) で決める = 判断は変えない。変えるのは、和集合を
        # 取る前の情報を捨てないこと。0/7 で慢性的に測れない区間と 6/7 で 1 本だけ
        # 不運だった区間は同じ "NG:B2" になり、集約値からは区別できない。
        per_run = {rid: gate_pass(pr[rid], cfg) for rid in rids}
        bad = sorted({b for rid in rids for b in per_run[rid]})
        # 実装 #5: NG 理由を「P2 と閾値を共有するか」で二分する。共有するものだけが
        # 「採用すると走行を失い続ける」= AND ロールアップの設計理由 (§14.13) の対象。
        # p2_ok は共有ゲートを 1 つも落とさなかった走行。**通過しなかった走行は
        # 含めない** — `found` も P2_GATES の 1 つなので、通れなかった走行は
        # P2 でもその区間で落ちる。
        shared_bad = sorted(b for b in bad if b in P2_SHARED_GATES)
        other_bad = sorted(b for b in bad if b not in P2_SHARED_GATES)
        p2_ok = tuple(rid for rid in rids
                      if not set(per_run[rid]) & set(P2_SHARED_GATES))
        got = [pr[rid] for rid in rids if pr[rid].get("found")]
        ndt_dev = (float(np.mean([p["ndt_long_mean"] for p in got])) - ndt_baseline
                   if got else float("nan"))
        if (args.b4_mode == "gate" and not math.isnan(ndt_dev)
                and abs(ndt_dev) > cfg["max_ndt_long_dev"]):
            bad.append("B4")
            other_bad.append("B4")   # 区間の集約量なので走行に帰属できない = AND のまま
        # 実装 #2: 平均 = 構造バイアス (N で消えない) / 散らばり = 交通分散 (N で減衰)。
        # この 2 つを分けないと「毎回同じ信号に突っ込む区間」と
        # 「たまに詰まる区間」が同じ顔になる (B3 の欠陥 (3) と同じ話)。
        dvd = [p["dv_over_D"] for p in got if np.isfinite(p["dv_over_D"])]
        dvd_mean = float(np.mean(dvd)) if dvd else float("nan")
        dvd_sd = float(np.std(dvd, ddof=1)) if len(dvd) > 1 else float("nan")
        xs = [p["x_hat_arc"] for p in got]
        dsf = float(abs(xs[0] - xs[1])) if len(xs) == 2 else float("nan")
        if len(xs) > 2:
            dsf = float(np.std(xs, ddof=1))
        # 走行間の同一 s における横位置差。ε_map が差分で消える前提の直接指標。
        sep = float("nan")
        if len(got) >= 2 and all(p.get("lat_profile") is not None for p in got[:2]):
            (s1, l1), (s2, l2) = got[0]["lat_profile"], got[1]["lat_profile"]
            o1, o2 = np.argsort(s1), np.argsort(s2)
            lo = max(s1[o1][0], s2[o2][0])
            hi = min(s1[o1][-1], s2[o2][-1])
            if hi > lo:
                q = np.linspace(lo, hi, 50)
                sep = float(np.mean(np.abs(np.interp(q, s1[o1], l1[o1])
                                           - np.interp(q, s2[o2], l2[o2]))))
        # B4 は区間の集約量 (走行平均の偏差) なので走行に帰属できない。
        # したがって per_run / n_pass には入れない。B4 でだけ落ちた区間は
        # 「合格 7/7 なのに NG:B4」として表に出る。
        n_found = sum(1 for rid in rids if pr[rid].get("found"))
        n_pass = sum(1 for rid in rids if not per_run[rid])
        # 実装 #5: rate では共有ゲートを採否から外し、後段の期待収量選択に委ねる。
        # ただし 1 走行も通していない区間 (p2_ok が空) はここで落とす。収量 0 なので
        # 選択でも必ず外れるが、`rejected_by` が "P2yield" になって元の NG 理由
        # (このデータでは B8b = 並行車線の投影) が読めなくなるのを避ける。
        if args.rollup == "rate":
            bad = list(other_bad) + (list(shared_bad) if not p2_ok else [])
        scored.append(dict(sec=s, passes=pr, got=got, bad=sorted(set(bad)),
                           group=(s.entry or {}).get("parallel_group"),
                           per_run=per_run, n_found=n_found, n_pass=n_pass,
                           shared_bad=shared_bad, other_bad=sorted(set(other_bad)),
                           p2_ok=p2_ok, n_pass_p2=len(p2_ok),
                           dv_over_D_mean=dvd_mean, dv_over_D_sd=dvd_sd,
                           ndt_dev=ndt_dev, inter_run_dsf=dsf, inter_run_lat_sep=sep))

    # --- A8: 等価クラスごとに代表 1 本へ (#3 後半) ----------------------
    # ゲート判定より後、表より前。落ちたものは `bad` に A8dup が入るので、下の表の
    # 判定列・出力 yaml の `rejected_by`・`--pass-report` にそのまま理由として出る。
    dup_log = resolve_parallel_groups([r for r in scored if not r["bad"]], cfg)

    # --- 実装 #5: 合格率ロールアップ (期待収量による部分集合選択) ------
    # A8 の解決より **後**。同じ場所の並行車線を 2 本とも天秤に載せると、
    # 「片方を足すと走行が減る」を等価クラス内で数えることになって意味が無い。
    # **--rollup and のままでも計算して出す。** ゲートを外した影響を必ず出す
    # (B3 の降格で決めた運用) の裏返しで、外していないときも「外したらどうなるか」を
    # 出しておかないと、既定を選び続ける根拠が毎回 ad-hoc 集計になる。
    if args.rollup == "rate":
        cands = [r for r in scored if not r["bad"]]
    else:
        elig = [r for r in scored if not r["other_bad"] and r["p2_ok"]]
        dropped_a8 = {sid for d in resolve_parallel_groups(elig, cfg, apply=False)
                      for sid in d["dropped"]}
        cands = [r for r in elig if r["sec"].section_id not in dropped_a8]
    sel_log = select_by_expected_yield(cands, rids) if cands else None
    if sel_log is not None:
        keep = set(sel_log["selected"])
        # **P2 を生き残る走行だけで走行間Δ を数え直す。** 合格率で採ると、
        # 採用区間の x_hat には「P2 で丸ごと捨てられる走行」のぶんが混ざったままになる。
        # B5 はゲートではないが、そのまま読むと運用時のばらつきを取り違える。
        # 既存キー inter_run_dsf は触らず、別名で併記する (AND では両者が一致する)。
        kept_runs = set(rids)
        for r in cands:
            if r["sec"].section_id in keep:
                kept_runs &= set(r["p2_ok"])
        sel_log["kept_runs"] = sorted(kept_runs)
        for r in cands:
            xs = [r["passes"][rid]["x_hat_arc"] for rid in sorted(kept_runs)
                  if r["passes"][rid].get("found")]
            r["dsf_p2"] = (float(np.std(xs, ddof=1)) if len(xs) > 1 else float("nan"))
    if sel_log is not None and args.rollup == "rate":
        for r in cands:
            if r["sec"].section_id not in keep:
                # 落ちた理由は「ゲート」ではなく「足すと走行を失うほうが大きい」。
                # 元の NG 理由も併記しないと、なぜ天秤に負けたかが読めない。
                r["bad"] = sorted(set(r["bad"]) | set(r["shared_bad"]) | {"P2yield"})

    # --- 表 ------------------------------------------------------------
    b3_tag = "|a|p90" if cfg["b3_mode"] == "gate" else "|a|p90*"
    print(f"\n{'id':>8} {'長さm':>6} {'合格':>6} {'被覆':>6} {'pose':>5} {'v_min':>6} {b3_tag:>7} "
          f"{'(生)':>7} {'Δv/D':>8} {'±sd':>7} {'ndt偏差m':>9} {'wzmax':>7} {'lat域':>6} {'lat偏差':>7} "
          f"{'横差m':>6} {'走行間Δ%':>9}  判定")
    if cfg["b3_mode"] != "gate":
        print("  * B3 (|a|p90) は QC。判定には使っていない (--b3-mode gate で戻る)。"
              "Δv/D は実装 #2 の記録のみでゲートしない")

    def cell(got, key, fmt, agg):
        """パスが取れていない区間は数値の代わりに '--' を出す。"""
        return format(agg(p[key] for p in got), fmt) if got else "  --"

    for r in scored:
        s, got = r["sec"], r["got"]

        def f(k, fmt, got=got):
            return cell(got, k, fmt, min)

        def g(k, fmt, got=got):
            return cell(got, k, fmt, max)

        def ga(k, fmt, got=got):
            """絶対値の最大。B8b は符号付きの量を |·| で判定するため。"""
            return format(max(abs(p[k]) for p in got), fmt) if got else "  --"

        rate = "{}/{}".format(r["n_pass"], r["n_found"]) if r["n_found"] else "  --"
        print(f"{s.section_id:>8} {s.length_m:6.0f} {rate:>6} {f('coverage', '6.3f')} "
              f"{min((p['n_poses'] for p in got), default=0):5d} {f('v_min', '6.2f')} "
              f"{g('a_long_p90', '7.3f')} {g('a_long_p90_tick', '7.3f')} "
              f"{r['dv_over_D_mean']:8.4f} {r['dv_over_D_sd']:7.4f} "
              f"{r['ndt_dev']:9.4f} {g('wz_abs_max', '7.4f')} "
              f"{g('lat_range_m', '6.2f')} {ga('lat_off_med_m', '7.2f')} "
              f"{r['inter_run_lat_sep']:6.2f} "
              f"{100 * r['inter_run_dsf']:9.4f}  "
              f"{'OK' if not r['bad'] else 'NG:' + ','.join(r['bad'])}")

    # --- 区間ごとの走行別合否 (実装 #1) --------------------------------
    # 上の表は全走行の min / max しか出さないので「何本中何本で落ちたか」が消える。
    # 採否 (AND ロールアップ) は変えないが、合格率は捨てずに出す。
    # 使いどころ: 0/7 は場所の恒常的な性質、6/7 は 1 本の不運。前者はゲート閾値や
    # Stage A の見直しに、後者は走行の追加に効く。区別できないと打ち手を選べない。
    shown = [r for r in scored if r["n_found"]]
    if shown:
        print(f"\n=== 区間ごとの走行別合否 (通過があった {len(shown)} 区間 / 走行 {len(rids)} 本) ===")
        print("  合格率の分母は通過本数。B4 は区間の集約量なので走行に帰属できず、"
              "ここには出ない (表の判定にだけ出る)")
        w = max(len(rid) for rid in rids)
        print(f"  {'id':>8} {'合格':>7} {'率':>6}  " + " ".join(f"{rid:>{w}}" for rid in rids))
        for r in shown:
            def mark(rid, r=r):
                if not r["passes"][rid].get("found"):
                    return "--"
                return ",".join(r["per_run"][rid]) or "OK"
            pct = 100.0 * r["n_pass"] / r["n_found"]
            print(f"  {r['sec'].section_id:>8} {r['n_pass']:3d}/{r['n_found']:<3d} {pct:5.0f}%  "
                  + " ".join(f"{mark(rid):>{w}}" for rid in rids))
            for key, fmt in (("v_min", "6.2f"), ("a_long_p90", "6.3f"),
                             ("dv_over_D", "7.4f")):
                vals = " ".join(
                    f"{format(r['passes'][rid][key], fmt).strip():>{w}}"
                    if r["passes"][rid].get("found") else f"{'--':>{w}}"
                    for rid in rids)
                print(f"  {'':>8} {key:>13}  {vals}")

    # --- 実装 #5: ロールアップの天秤を出す ------------------------------
    if sel_log is not None:
        applied = args.rollup == "rate"
        head = ("採用に使った" if applied
                else "**採否には使っていない反実仮想** (--rollup rate で採用に切り替わる)")
        print(f"\n=== ロールアップの天秤 (実装 #5) — {head} ===")
        print("  対象は P2 と閾値を共有するゲートだけ ("
              + " / ".join(P2_SHARED_GATES) + ")。B3 / B4 / B6 は AND のまま")
        print(f"  期待収量 E = P(1 走行で集合の全区間を通せる) x 総延長 "
              f"[m/走行]。走行 {sel_log['n_runs']} 本の実測で数える (独立仮定は置かない)")
        print(f"  {'id':>8} {'長さm':>6} {'P2合格':>8} {'p_hat':>6}  足す条件 p >")
        tot_sel = sel_log["selected_len"] or sum(i["length_m"] for i in sel_log["items"])
        for it in sel_log["items"]:
            L, n = it["length_m"], it["n_pass_p2"]
            base = tot_sel - (L if it["section_id"] in sel_log["selected"] else 0.0)
            need = base / (base + L) if base + L > 0 else 0.0
            mark = " *採用" if it["section_id"] in sel_log["selected"] else ""
            print(f"  {it['section_id']:>8} {L:6.0f} {n:5d}/{sel_log['n_runs']:<2d} "
                  f"{n / sel_log['n_runs']:6.3f}  {need:11.3f}{mark}")
        for tag, key in (("AND (既定)", "and"), ("合格率", "selected")):
            ids = sel_log[f"{key}_selected"] if key == "and" else sel_log["selected"]
            print(f"  {tag:<10}: {len(ids):2d} 区間 / {sel_log[key + '_len']:5.0f} m / "
                  f"P2 を通る走行 {sel_log[key + '_runs']}/{sel_log['n_runs']} / "
                  f"E = {sel_log[key + '_yield']:6.1f} m/走行"
                  + (f"  [{', '.join(ids)}]" if ids else "  [なし]"))
        d = sel_log["selected_yield"] - sel_log["and_yield"]
        if abs(d) < 1e-9:
            print("  → 差は無い。この設定では AND と合格率が同じ集合を選ぶ")
        else:
            print(f"  → 合格率のほうが期待収量 {d:+.1f} m/走行"
                  f" ({'採用区間が増える' if d > 0 else 'AND のほうが良い'})")
        kept = sel_log.get("kept_runs") or []
        if len(kept) < sel_log["n_runs"]:
            print(f"  P2 を生き残る走行 {len(kept)}/{sel_log['n_runs']} 本: "
                  + " ".join(kept))
            print(f"  {'id':>8}  走行間Δ% (全走行)  走行間Δ% (P2 生存のみ)")
            for r in cands:
                if r["sec"].section_id in sel_log["selected"]:
                    print(f"  {r['sec'].section_id:>8}  {100 * r['inter_run_dsf']:16.4f}"
                          f"  {100 * r['dsf_p2']:20.4f}")
            print("    ※ 上の表と yaml の inter_run_dsf は全走行の値 (定義を変えていない)。"
                  "運用で見えるのは右の列のほう")
        print(f"  解法: {sel_log['method']}"
              + ("（全部分集合を総当たり）" if sel_log["method"] == "exact"
                 else "（貪欲。単独では損だが組めば得な組を取り逃す可能性がある）"))
        if sel_log["greedy_trace"]:
            print("    追加順: " + " -> ".join(
                f"{sid} (E={e:.1f})" for sid, e in sel_log["greedy_trace"]))
        print("  ※ 走行が減る側のコストはここに出ていない: P2 で落ちるのは"
              "渋滞に当たった走行に偏るので、残る走行は空いている側に寄る"
              "（sigma_run doc §13 の交通依存指標で確認すること）")

    # --- ゲートが新観測量でも仕事をしているかの確認 --------------------
    # 旧 B3/B4 の閾値はセル/ティック統計で「走行間再現性と相関する」ことを根拠に
    # 決めた。観測量を変えたら根拠も引き直さないと、閾値だけが残って意味を失う。
    diag = [(r["sec"].length_m, r["ndt_dev"], r["inter_run_dsf"],
             max((q["a_long_p90"] for q in r["got"]), default=float("nan")),
             r["inter_run_lat_sep"])
            for r in scored if r["got"] and np.isfinite(r["inter_run_dsf"])]
    if len(diag) >= 4:
        A = np.array(diag, dtype=float)
        print(f"\n=== 選定基準が新観測量 |Δx_hat| をどれだけ説明するか (n={len(A)}) ===")
        for name, col in (("|ndt_long_dev|", np.abs(A[:, 1])), ("|a_long| p90", A[:, 3]),
                          ("区間長", A[:, 0]), ("走行間 横位置差", A[:, 4])):
            good = np.isfinite(col)
            c = (float(np.corrcoef(col[good], A[good, 2])[0, 1])
                 if good.sum() >= 4 else float("nan"))
            print(f"  corr({name}, |Δx_hat|) = {c:+.3f}")
        print("  ※ n が小さいので符号の向きを見る程度。閾値の再校正には走行本数が要る")

    # --- B4 の基準線依存性 ---------------------------------------------
    print(f"\n=== B4 の採否が基準線の定義で反転する区間 (閾値 {cfg['max_ndt_long_dev']} m) ===")
    flip = []
    for r in scored:
        if not r["got"]:
            continue
        dev_new = r["ndt_dev"]
        dev_old = dev_new + (ndt_baseline - (-0.0244))
        if (abs(dev_new) > cfg["max_ndt_long_dev"]) != (abs(dev_old) > cfg["max_ndt_long_dev"]):
            flip.append((r["sec"].section_id, dev_new, dev_old))
    for sid, dn, do in flip:
        print(f"  {sid}: 新基準線 {dn:+.4f} m ({'NG' if abs(dn) > cfg['max_ndt_long_dev'] else 'OK'})"
              f" / 旧基準線 {do:+.4f} m ({'NG' if abs(do) > cfg['max_ndt_long_dev'] else 'OK'})")
    if not flip:
        print("  なし (基準線の定義に依らず採否は同じ)")

    ok = [r for r in scored if not r["bad"]]
    ok.sort(key=lambda r: (np.inf if not np.isfinite(r["inter_run_dsf"])
                           else r["inter_run_dsf"]))
    total = sum(r["sec"].length_m for r in ok)
    print(f"\n=== 新観測量で採用 {len(ok)} 区間 / 合計 {total:,.0f} m "
          f"(B5 昇順) ===")
    for r in ok:
        print(f"  {r['sec'].section_id} {r['sec'].length_m:6.0f} m  "
              f"走行間Δ {100 * r['inter_run_dsf']:.4f}%  "
              f"Δv/D {r['dv_over_D_mean']:+.4f}±{r['dv_over_D_sd']:.4f}  "
              f"x_hat " + " / ".join(f"{p['x_hat_arc']:.6f}" for p in r["got"]))

    # --- δ 補正の QC 併記 (実装 #4) --------------------------------------
    # **観測量は変えない。** 下の出力 yaml の x_hat_arc も採否もこのブロックの影響を
    # 受けない (doc §10.3 #4: config_fingerprint を割らないため)。ここで出すのは
    # 「δ を入れたら走行間ばらつきとバイアスがどう動くか」だけ。
    if args.delta_ms is not None and ok:
        delta_s = args.delta_ms * 1e-3
        print(f"\n=== δ 補正の QC (δ = {args.delta_ms:.1f} ms、観測量・採否は変えない) ===")
        print(f"  {'区間':>8} {'D m':>6} {'Δv/D':>9} {'バイアス%':>9} "
              f"{'走行間Δ%':>9} {'補正後%':>9} {'縮小':>6}")
        for r in ok:
            got = r["got"]
            xs = np.array([q["x_hat_arc"] for q in got], float)
            dd = np.array([q["dv_over_D"] for q in got], float)
            xc = np.array([sfobs.delta_correct(x, d, delta_s) for x, d in zip(xs, dd)])
            raw = float(np.std(xs, ddof=1)) if len(xs) > 1 else float("nan")
            cor = float(np.std(xc, ddof=1)) if len(xc) > 1 else float("nan")
            bias = 100.0 * sfobs.delta_bias_frac(float(np.mean(dd)), delta_s)
            ratio = raw / cor if np.isfinite(cor) and cor > 0 else float("nan")
            print(f"  {r['sec'].section_id:>8} {r['sec'].length_m:6.0f} "
                  f"{np.mean(dd):+9.5f} {bias:+9.4f} "
                  f"{100 * raw:9.4f} {100 * cor:9.4f} "
                  + (f"{ratio:5.1f}x" if np.isfinite(ratio) else "   --"))
        print("  ※ バイアス = δ·mean(Δv/D) で N を増やしても消えない成分。"
              "走行間Δ の縮小は δ が当たっているかの傍証にしかならない")
        print("  ※ δ の正体 (stamp のずれか pose パイプラインの実効遅れか) は未確定。"
              "補正値を x_hat として下流に流さないこと")

    # --- A8 等価クラスの解決 (#3 後半) ----------------------------------
    # 「何本のうち何本が同じ場所だったか」を出さないと、採用区間数が減った理由が
    # 「測定に失敗した」と区別できない。減った分は情報の損失ではなく水増しの解消である。
    groups: dict = {}
    for r in scored:
        if r.get("group"):
            groups.setdefault(r["group"], []).append(r)
    # **通過があったグループだけ出す。** 通過ゼロ (B1) のグループを混ぜると、
    # このデータでは 27 組中 24 組が "-- B1" の行で埋まって肝心の解決が読めない。
    # 通過ゼロの内訳は上の走行別合否と --pass-report にある。
    multi = {g: m for g, m in groups.items()
             if len(m) > 1 and any(r["n_found"] for r in m)}
    n_all = sum(1 for m in groups.values() if len(m) > 1)
    if multi:
        print(f"\n=== A8 等価クラスの解決 (通過があった 2 本以上のグループ {len(multi)} 組 "
              f"/ 全 {n_all} 組 / B8b 閾値 |横オフセット中央値| <= "
              f"{cfg['max_lat_offset_m']} m) ===")
        print(f"  {'グループ':>8} {'区間':>8} {'長さm':>6} {'lat偏差m':>9} {'判定':>6}  内訳")
        for gid in sorted(multi):
            for r in sorted(multi[gid], key=lambda r: -r["sec"].length_m):
                got = r["got"]
                off = (f"{max(abs(q['lat_off_med_m']) for q in got):9.2f}"
                       if got else "       --")
                mark = "採用" if not r["bad"] else "  --"
                why = "OK" if not r["bad"] else ",".join(r["bad"])
                if r.get("dup_of"):
                    why += f" (代表 {r['dup_of']})"
                print(f"  {gid:>8} {r['sec'].section_id:>8} {r['sec'].length_m:6.0f} "
                      f"{off} {mark:>6}  {why}")
        n_dup = sum(len(d["dropped"]) for d in dup_log)
        if n_dup:
            print(f"\n  重複排除で {n_dup} 区間を外した "
                  f"(B8b を通ったのに同じグループに 2 本以上残った分):")
            for d in dup_log:
                flag = "  !! 差が小さい。人が確認すること" if d["ambiguous"] else ""
                print(f"    {d['group']}: 代表 {d['winner']} / 外した "
                      f"{','.join(d['dropped'])} — lat偏差 {d['scores']} "
                      f"(差 {d['gap']:.2f} m){flag}")
        else:
            print("\n  重複排除の発動は無し。B8b だけで各グループが 1 本以下に絞れている")

    # --- B3 を降格した影響 (実装 #2 / B3 の QC 降格) ---------------------
    # ゲートを外したら「外したことで何が入ったか」を必ず出す。出さないと降格が
    # 黙って採用区間を増やし、後から追えなくなる。
    if cfg["b3_mode"] != "gate" and ok:
        hit = [r for r in ok
               if any(not (q["a_long_p90"] <= cfg["max_a_long_p90"]) for q in r["got"])]
        print(f"\n=== B3 を QC に降格した影響 (旧 B3: |a_long| p90 <= "
              f"{cfg['max_a_long_p90']}) ===")
        if not hit:
            print("  採用区間はすべて旧 B3 も通っている。降格による採用区間の増加は無い")
        else:
            print(f"  採用 {len(ok)} 区間のうち {len(hit)} 区間は旧 B3 では落ちていた。"
                  "Δv/D で汚染の実体を見ること (|a|p90 は代理でしかない)")
            for r in hit:
                n_ng = sum(1 for q in r["got"]
                           if not (q["a_long_p90"] <= cfg["max_a_long_p90"]))
                print(f"    {r['sec'].section_id} |a|p90 max "
                      f"{max(q['a_long_p90'] for q in r['got']):.3f} "
                      f"({n_ng}/{len(r['got'])} 走行で超過)  "
                      f"Δv/D {r['dv_over_D_mean']:+.4f}±{r['dv_over_D_sd']:.4f} /s"
                      f"  → 平均が構造バイアス、sd が交通分散")

    # --- ルート代表値と到達精度 ----------------------------------------
    if len(ok) >= 2 and len(rids) == 2:
        L = np.array([r["sec"].length_m for r in ok])
        w = L / L.sum()
        for est, key in (("arc", "x_hat_arc"), ("chord", "x_hat_chord")):
            d = np.array([r["got"][0][key] - r["got"][1][key] for r in ok]) * 100
            xr = [float((w * np.array([r["got"][i][key] for r in ok])).sum()) for i in (0, 1)]
            print(f"\n[{est}] {rids[0]} ルート平均 {xr[0]:.6f} / {rids[1]} {xr[1]:.6f}")
            print(f"       走行間差 加重平均 {float((w * d).sum()):+.4f}%  "
                  f"std {float(np.std(d, ddof=1)):.4f}%  加重SE {weighted_se(d, w):.4f}%")
        print(f"\n  実効独立本数 (Σw)²/Σw² = {1.0 / float((w**2).sum()):.1f} 本 / {len(ok)} 区間")

    # --- 区間集合が変わったか ------------------------------------------
    # **突合は幾何で行う。section_id ではない。** ラベルは並び替えの約束で決まる任意の名前で、
    # 同長の区間で入れ替わりうる (実装 #1b で実際に誤報した)。「同じ道を測っているか」を
    # 見たいのだから、鍵は polyline そのものにする。
    changed = None
    if args.compare:
        ref = sfsec.load_sections(args.compare)
        cur = {s.geometry_key().split("|", 1)[1]: s.section_id for s in ref}
        new = {r["sec"].geometry_key().split("|", 1)[1]: r["sec"].section_id for r in ok}
        added = sorted(new[k] for k in new.keys() - cur.keys())
        dropped = sorted(cur[k] for k in cur.keys() - new.keys())
        relabeled = sorted((cur[k], new[k]) for k in cur.keys() & new.keys()
                           if cur[k] != new[k])
        changed = bool(added or dropped)
        print(f"\n=== 現行の確定区間との比較 ({args.compare.name}) ===")
        print(f"  現行 {len(cur)} 区間 / 新採点 {len(new)} 区間  (突合は polyline の幾何)")
        print(f"  追加: {added or 'なし'}")
        print(f"  脱落: {dropped or 'なし'}")
        print(f"  → 区間集合は{'変わった。v2 の発行が必要' if changed else '変わらない。v2 の発行は不要'}")
        if relabeled:
            print(f"  ! 同じ幾何に別の section_id が付いている {len(relabeled)} 件: "
                  + ", ".join(f"{a}->{b}" for a, b in relabeled))
            print("    候補 yaml を作り直したなら "
                  "`extract_sf_measurement_sections.py --stable-ids <確定 yaml>` で作り直すこと。"
                  "ラベルはレポート・台帳から参照されているので付け替えてはいけない")
        for sid in dropped:
            r = next((x for x in scored if x["sec"].section_id == sid), None)
            if r is not None:
                print(f"    {sid} の脱落理由: {','.join(r['bad'])}")

    # --- (区間 x 走行) の合否 CSV (実装 #1) -----------------------------
    # yaml は採用区間しか残さないので、棄却区間の走行別内訳はここにしか残らない。
    # 「なぜ 0 区間になったか」を後から数えられるようにするための出力。
    if args.pass_report:
        cols = ["section_id", "length_m", "run_id", "found", "reason", "rejected_by",
                "passed", "coverage", "n_poses", "v_min", "a_long_p90", "a_long_p90_tick",
                "wz_abs_max", "lat_range_m", "lat_off_med_m", "lat_off_mean_m",
                "v_entry", "v_exit", "dv", "dv_over_D",
                "x_hat_arc", "section_n_found", "section_n_pass", "section_rejected_by",
                # 実装 #5: n_pass は全ゲート、n_pass_p2 は P2 共有ゲートだけの合格本数。
                # 分母は n_found ではなく走行本数 (found も P2_GATES の 1 つ)。
                "section_n_pass_p2", "section_n_runs", "parallel_group"]
        lines = [",".join(cols)]
        for r in scored:
            s = r["sec"]
            for rid in rids:
                q, bad = r["passes"][rid], r["per_run"][rid]
                if q.get("found"):
                    vals = [f"{q['coverage']:.4f}", str(int(q["n_poses"])),
                            f"{q['v_min']:.3f}", f"{q['a_long_p90']:.4f}",
                            f"{q['a_long_p90_tick']:.4f}", f"{q['wz_abs_max']:.5f}",
                            f"{q['lat_range_m']:.3f}",
                            f"{q['lat_off_med_m']:.3f}", f"{q['lat_off_mean_m']:.3f}",
                            f"{q['v_entry']:.3f}",
                            f"{q['v_exit']:.3f}", f"{q['dv']:.3f}",
                            f"{q['dv_over_D']:.6f}", f"{q['x_hat_arc']:.6f}"]
                else:
                    vals = [""] * 14
                lines.append(",".join([
                    s.section_id, f"{s.length_m:.1f}", rid,
                    "1" if q.get("found") else "0",
                    "" if q.get("found") else str(q.get("reason", "")),
                    "|".join(bad), "1" if not bad else "0", *vals,
                    str(r["n_found"]), str(r["n_pass"]), "|".join(r["bad"]),
                    str(r["n_pass_p2"]), str(len(rids)),
                    r.get("group") or ""]))
        args.pass_report.write_text("\n".join(lines) + "\n", encoding="utf-8")
        print(f"\n合否 CSV: {args.pass_report} "
              f"({len(sections)} 区間 x {len(rids)} 走行 = {len(lines) - 1} 行)")

    # --- 出力 ----------------------------------------------------------
    if args.output:
        out = yaml.safe_load(args.candidates.read_text(encoding="utf-8"))
        legacy_scores = {}
        if args.compare:
            for s in (yaml.safe_load(args.compare.read_text(encoding="utf-8"))["sections"]
                      or []):
                if "stage_b" in s:
                    legacy_scores[s["section_id"]] = s["stage_b"]
        by_id = {r["sec"].section_id: r for r in scored}
        keep_ids = {r["sec"].section_id for r in ok}
        keep = []
        for entry in out["sections"]:
            r = by_id[entry["section_id"]]
            got = r["got"]
            # 旧 (セル/ティック統計) の採点は消さずに履歴として残す。
            # 「どの観測量で選ばれた区間か」が後から辿れないと再現性が失われる。
            legacy = entry.pop("stage_b", None) or legacy_scores.get(entry["section_id"])
            if legacy:
                entry["stage_b_cell_legacy"] = legacy
            entry["stage_b_arc"] = {
                "observable": "arc_length_ratio",
                # 実装 #1: 集約値だけでは 0/7 と 6/7 が同じ "rejected_by: [B2]" になる。
                # 採否は変えずに、和集合を取る前の走行別の合否を残す。
                "n_runs": len(rids),
                "n_found": r["n_found"],
                "n_pass": r["n_pass"],
                "pass_rate": (round(r["n_pass"] / r["n_found"], 4)
                              if r["n_found"] else None),
                # 実装 #5: P2 (走行採否) と閾値を共有するゲートだけで数えた合格。
                # **分母は n_found ではなく n_runs** — `found` も P2_GATES の 1 つ
                # なので、通れなかった走行も P2 ではその区間で落ちる。
                # `rollup: and` のときも記録する (どちらで採ったかを台帳に残すため)。
                "rollup": args.rollup,
                "n_pass_p2": r["n_pass_p2"],
                "p2_pass_rate": round(r["n_pass_p2"] / len(rids), 4),
                "p2_rejected_by": r["shared_bad"] or None,
                "per_run": {rid: _per_run_entry(r["passes"][rid], r["per_run"][rid])
                            for rid in rids},
                "coverage_min": round(min((p["coverage"] for p in got), default=0.0), 4),
                "n_poses_min": min((p["n_poses"] for p in got), default=0),
                "v_min": round(min((p["v_min"] for p in got), default=float("nan")), 3),
                "a_long_p90_max": round(max((p["a_long_p90"] for p in got),
                                            default=float("nan")), 4),
                "a_long_p90_tick_max": round(max((p["a_long_p90_tick"] for p in got),
                                                 default=float("nan")), 4),
                # 実装 #2: 平均 = 構造バイアス (N で消えない) /
                #          散らばり = 交通分散 (N で減衰し delta 補正も効く)。記録のみ
                "dv_over_D_mean": (round(r["dv_over_D_mean"], 6)
                                   if np.isfinite(r["dv_over_D_mean"]) else None),
                "dv_over_D_sd": (round(r["dv_over_D_sd"], 6)
                                 if np.isfinite(r["dv_over_D_sd"]) else None),
                "ndt_long_dev": round(r["ndt_dev"], 5) if np.isfinite(r["ndt_dev"]) else None,
                "ndt_step_resid_std_mm_max": round(
                    max((p["ndt_step_resid_std_mm"] for p in got), default=float("nan")), 1),
                "wz_abs_max": round(max((p["wz_abs_max"] for p in got),
                                        default=float("nan")), 5),
                "lat_range_m_max": round(max((p["lat_range_m"] for p in got),
                                             default=float("nan")), 3),
                # B8b (#3 後半)。グループの代表選択にも使った量
                "lat_off_med_absmax": round(max((abs(p["lat_off_med_m"]) for p in got),
                                                default=float("nan")), 3),
                "parallel_group": r.get("group"),
                "parallel_dup_of": r.get("dup_of"),
                "inter_run_lat_sep_m": round(r["inter_run_lat_sep"], 3)
                if np.isfinite(r["inter_run_lat_sep"]) else None,
                "inter_run_dsf": round(r["inter_run_dsf"], 6)
                if np.isfinite(r["inter_run_dsf"]) else None,
                # 実装 #5: P2 を生き残る走行だけで数えた走行間Δ。AND では上と一致する。
                "inter_run_dsf_p2": (round(r["dsf_p2"], 6)
                                     if np.isfinite(r.get("dsf_p2", float("nan")))
                                     else None),
                "x_hat_arc": [round(p["x_hat_arc"], 6) for p in got],
                "x_hat_chord": [round(p["x_hat_chord"], 6) for p in got],
                "arc_chord_pct": [round(p["arc_chord_pct"], 4) for p in got],
                "rejected_by": r["bad"] or None,
            }
            if entry["section_id"] in keep_ids:
                keep.append(entry)
        # Stage B で落ちた相手を指したままの paired_with は外す
        # (残すと下流の双方向平均が存在しない区間を参照する)。
        for e in keep:
            pw = e.get("paired_with")
            if pw in (None, "null") or pw not in keep_ids:
                e["paired_with"] = None
        out["sections"] = keep
        m = out.setdefault("meta", {})
        m["stage"] = "A+B(arc)"
        m["sections_schema_version"] = 2
        m["scored_with_runs"] = [str(runs[r]["path"].name) for r in rids]
        # キー順は実装 #0 が書いた既存 yaml と揃える (max_dheading_deg は末尾)。
        m["stage_b_criteria"] = dict(
            {k: v for k, v in cfg.items() if k != "max_dheading_deg"},
            max_dheading_deg=cfg["max_dheading_deg"],
            b3_mode=args.b3_mode, b4_mode=args.b4_mode, rollup=args.rollup)
        # 実装 #5: ロールアップの天秤そのものを残す。`--rollup and` のときも
        # `applied: false` で入れる (「合格率にしても同じだった」を後から数え直さずに
        # 読めるようにするため)。fatal 材料ではないので config_fingerprint は割れない。
        if sel_log is not None:
            m["stage_b_rollup"] = {
                "mode": args.rollup,
                "applied": args.rollup == "rate",
                "p2_shared_gates": list(P2_SHARED_GATES),
                "method": sel_log["method"],
                "n_runs": sel_log["n_runs"],
                "candidates": sel_log["items"],
                "and": {"sections": sel_log["and_selected"],
                        "total_length_m": round(sel_log["and_len"], 1),
                        "runs_passing_p2": sel_log["and_runs"],
                        "expected_yield_m_per_run": round(sel_log["and_yield"], 2)},
                "runs_kept_by_p2": sel_log.get("kept_runs"),
                "rate": {"sections": sel_log["selected"],
                         "total_length_m": round(sel_log["selected_len"], 1),
                         "runs_passing_p2": sel_log["selected_runs"],
                         "expected_yield_m_per_run": round(sel_log["selected_yield"], 2)},
            }
        m["stage_b_observable"] = "arc_length_ratio"
        # 「どちらで採点したか」は fingerprint の材料なので残す (実装 #1b で ll2 が既定)。
        if envmap is not None:
            m["stage_b_env_source"] = (
                f"lanelet2:{envmap.map_file.name}"
                f"#{envmap.param.area_type}@{envmap.map_sha256[:16]}")
            m["environment"] = envmap.param.as_meta()
            m["stage_b_env_areas"] = [a.describe() for a in envmap.areas]
            if v5b:
                n = sum(c for _, c, _ in v5b)
                b = sum(x for _, _, x in v5b)
                m["stage_b_env_v5b"] = dict(n_compared=n, n_mismatch=b,
                                            match_pct=round(100.0 * (n - b) / n, 6))
        else:
            m["stage_b_env_source"] = "topic:" + TOPICS["environment_id"]
        m["stage_b_ndt_baseline_m"] = round(ndt_baseline, 5)
        # 実装 #3c。**σ_run への注記であって採否の材料ではない。** fatal 材料
        # (geometry / weights / aggregation) ではないので config_fingerprint は割れない。
        if traffic_ctx is not None:
            m["traffic_context"] = traffic_ctx.as_dict()
        m["n_sections"] = len(keep)
        m["total_length_m"] = round(total, 1)
        m["n_bidirectional_pairs"] = sum(1 for e in keep if e.get("paired_with")) // 2
        # 下流 (sf_extract_run / sf_aggregate_run) が読む集計条件の凍結。
        m["aggregation"] = dict(
            observable="arc_length_ratio",
            boundary="interpolated_at_s0_and_sL",
            lateral_gate_m=args.lateral_gate,
            max_dheading_deg=args.max_dheading_deg,
            boundary_eps_m=args.boundary_eps,
            clamp_trim_m=args.clamp_trim,
            min_coverage=cfg["min_coverage"],
            min_speed=cfg["min_speed"],
            max_wz=cfg["max_wz"],
            max_lat_range_m=cfg["max_lat_range_m"],
            max_lat_offset_m=cfg["max_lat_offset_m"],
            weights="length",
        )
        # env 判定の定義。--env-source topic のときは実装 #1b の既定値を書いておく
        # (下流の Stage 1 は必ず LL2 で判定するので、定義そのものは同じ)。
        m.setdefault("environment", sfenv.EnvParam().as_meta())
        args.output.write_text(
            yaml.safe_dump(out, allow_unicode=True, sort_keys=False), encoding="utf-8")
        sha = hashlib.sha256(args.output.read_bytes()).hexdigest()
        print(f"\n出力: {args.output} (採用 {len(keep)} 区間)  sha256 {sha[:16]}...")


if __name__ == "__main__":
    main()
