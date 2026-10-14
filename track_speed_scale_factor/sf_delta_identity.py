#!/usr/bin/env python3
"""delta (pose と velocity_status のタイムスタンプ相対オフセット) の正体を切り分ける。

sigma_run doc §15.8 の項目 B。§7 が測った delta ~= 46 ms が
  (H1) 車両側の stamp のずれ        — velocity_status が「CAN を読んだ時刻」で stamp される
  (H2) pose パイプラインの実効リード — LiDAR の 100 ms スキャン窓を stamp に揃えきれていない
のどちらなのかを決める。補正式はどちらでも同じだが、上流の直し方が変わる (§7.6)。

用語
----
信号 X が header stamp t で報告する値が物理的には時刻 t - L_X のものであるとき、
L_X を「未計上の遅れ」と呼ぶ。L>0 = 報告が古い。§7 の delta はこの言葉で

    v_pose(t) = x_hat * v_wheel(t) + delta * a(t)   =>   delta = L_wheel - L_pose

  H1: L_wheel ~ +46 ms, L_pose ~   0
  H2: L_wheel ~    0,   L_pose ~ -46 ms

pose stamp は LiDAR のスキャン開始時刻なので **L_pose <= 0** (幾何は stamp 以降の時刻の
ものしか含まない)。到着時刻で stamp される信号は **L >= 0**。この 2 つの構造的制約が
収支を閉じる。

モード
------
  stamp     stamp の付け方を監査する。原本 bag の t_recv - t_stamp、PandarScan の
            パケット時刻構造、velocity_status のバースト構造、GNSS のエポック位相
  lag       IMU を第 3 の時計として L_pose - L_imu と L_pose - L_wheel を測る
  gnss      NDT pose と GNSS pose の縦方向差を速度に回帰して L_pose - L_gnss を測る
  accuracy  delta を eps だけ間違えたときに sigma_run が到達限界 c(inf) (0.049%) を
            越えないための delta の許容範囲

使い方
------
  python3 sf_delta_identity.py stamp    --run 113252
  python3 sf_delta_identity.py lag      --runs all
  python3 sf_delta_identity.py lag      --runs 113252,114350 --shift-pose-ms 30   # 符号の検証
  python3 sf_delta_identity.py gnss     --vmin 4 --cell 10
  python3 sf_delta_identity.py accuracy
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import glob
import json
import math
import sqlite3
import struct
import sys
from pathlib import Path

import numpy as np

TOOL = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOL))
from sfagg import bagio  # noqa: E402

BASE = Path.home() / ("rosbag_replay/x2_dev_e14508f0-5cc8-410c-886b-23aea4a8d5d8"
                      "_20260723_090000")
SW = ["113252", "120221", "123714", "140755", "143704", "150721", "162105"]
NE = ["114350", "121127", "124436", "141716", "144447", "152009", "163000"]

VEL = "/vehicle/status/velocity_status"
STEER = "/vehicle/status/steering_status"
IMU_RAW = "/sensing/imu/tamagawa/imu_raw"
IMU = "/sensing/imu/imu_data"
POSE = "/localization/pose_estimator/pose"
GNSS_FIX = "/sensing/gnss/septentrio/nav_sat_fix"
GNSS_POSE = "/sensing/gnss/pose_with_covariance"
LIDARS = [f"/sensing/lidar/{n}/pandar_packets" for n in
          ("front_lower", "front_upper", "left_lower", "left_upper",
           "rear_lower", "rear_upper", "right_lower", "right_upper")]

# 到達限界 c(inf) = 0.02% * sqrt(N_base=6)。**走行を何本積んでも目標に届かなくなる境界**で、
# runs_needed が None を返すのはここ。N 依存の「許容上限 c(N)」(N=7 で 0.0359%) とは別物
# (doc: ロードマップ §1.2 の用語表)。旧称はどちらも「崖」だった。
CLIFF_PCT = 0.049      # sigma_eff の下限が 0.02% を切る sigma_run の上限 (§15.5)


# ---------------------------------------------------------------------------
# bag 読み出し。CDR を直接デコードする (rescore_sf_sections_arc.py と同じ流儀)
# ---------------------------------------------------------------------------
def _hdr(d: bytes, align: int) -> tuple[int, int]:
    """CDR の std_msgs/Header を読み、(stamp_ns, header 直後のオフセット) を返す。"""
    sec, nsec = struct.unpack_from("<iI", d, 4)
    off = 12
    (n,) = struct.unpack_from("<I", d, off)
    off += 4 + n
    off = 4 + ((off - 4 + align - 1) // align) * align
    return sec * 10**9 + nsec, off


def _rows(db: Path, topic: str, with_recv: bool = False):
    con = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
    try:
        hit = con.execute("select id from topics where name=?", (topic,)).fetchone()
        if hit is None:
            return []
        col = "timestamp, data" if with_recv else "data"
        return list(con.execute(
            f"select {col} from messages where topic_id=? order by timestamp", (hit[0],)))
    finally:
        con.close()


def db_topics(db: Path) -> list[str]:
    con = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
    try:
        return [r[0] for r in con.execute("select name from topics order by name")]
    finally:
        con.close()


def find_replay_db(rid: str) -> Path:
    """Stage 2 (localization 出力) の db3。入れ子の中で最大のものを取る。

    07-23 は `<run>/record_replay_*/record_replay_*/`、07-27 以降 (Phase B) は
    `<run>/final_merged/record_replay_*/record_replay_*/` と 1 段深いので両方を見る。"""
    pats = [str(BASE / f"x2_dev_*_{rid}" / "record_replay_*" / "record_replay_*" / "*_0.db3"),
            str(BASE / f"x2_dev_*_{rid}" / "final_merged" / "record_replay_*" / "record_replay_*" / "*_0.db3")]
    hits = sorted((h for pat in pats for h in glob.glob(pat)), key=lambda p: -Path(p).stat().st_size)
    if not hits:
        raise FileNotFoundError(" | ".join(pats))
    return Path(hits[0])


def find_stage1_db(rid: str) -> Path:
    """Stage 1 (concatenated/pointcloud を含む) の db3。"""
    pat = str(BASE / f"x2_dev_*_{rid}" / "record_replay_*" / "*_0.db3")
    for p in sorted(glob.glob(pat), key=lambda q: -Path(q).stat().st_size):
        if "/sensing/lidar/concatenated/pointcloud" in db_topics(Path(p)):
            return Path(p)
    raise FileNotFoundError(pat)


def find_original_mcap(rid: str) -> Path:
    pat = str(BASE / f"x2_dev_*_{rid}" / "final_merged" / "*.mcap")
    return Path(sorted(glob.glob(pat))[0])


def read_pose(db: Path) -> np.ndarray:
    """-> (t_s, x, y, yaw_unwrapped)"""
    out = []
    for (d,) in _rows(db, POSE):
        t, off = _hdr(d, 8)
        x, y, _z, qx, qy, qz, qw = struct.unpack_from("<7d", d, off)
        out.append((t * 1e-9, x, y,
                    math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))))
    a = np.asarray(out, dtype=float)
    a[:, 3] = np.unwrap(a[:, 3])
    return a


def read_vel(db: Path) -> np.ndarray:
    """-> (t_s, longitudinal_velocity, heading_rate)"""
    out = []
    for (d,) in _rows(db, VEL):
        t, off = _hdr(d, 4)
        lon, _lat, hr = struct.unpack_from("<3f", d, off)
        out.append((t * 1e-9, lon, hr))
    return np.asarray(out, dtype=float)


def read_imu(db: Path) -> np.ndarray:
    """-> (t_s, angular_velocity.z, linear_acceleration.x)"""
    out = []
    for (d,) in _rows(db, IMU):
        t, off = _hdr(d, 8)
        (wz,) = struct.unpack_from("<d", d, off + 15 * 8)
        (ax,) = struct.unpack_from("<d", d, off + 25 * 8)
        out.append((t * 1e-9, wz, ax))
    return np.asarray(out, dtype=float)


# ---------------------------------------------------------------------------
# lag モードの読み出しは `sfagg.bagio` に寄せた (2026-10-08)
# ---------------------------------------------------------------------------
# `read_pose` / `read_vel` / `read_imu` は **sqlite3 直読みなので db3 しか読めない**。
# キャンペーンの入力は `pull-filtered-rosbag` が返す **mcap** なので、そのままでは
# δ を実走データで測れなかった (計画書 P7)。`rescore_sf_sections_arc.py` に P4 で
# やったのと同じ載せ替えをここにも入れる。推定の中身 (`lag_fit` / `block_est` /
# `_prep`) には一切触っていない。
#
# 得たもの: mcap が読める / 分割 bag をまとめて 1 走行として読める / 型の取り違えを
# 読む前に弾ける。**挙動が 1 点変わる**: `_rows` は bag の**記録時刻順**に返すが、
# `bagio` は**メッセージの stamp 順**に並べ直す。`_prep` は `np.diff` で隣接差を
# 取るので昇順が前提であり、記録順と stamp 順が食い違う bag では以前のほうが誤っていた。
#
# `read_*` 3 本は `stamp` / `gnss` モードがまだ使うので残してある。
def _f(v) -> float | None:
    """JSON に出す float。NaN / inf は `null` にする (読み手が見落とさないように)。"""
    v = float(v)
    return v if math.isfinite(v) else None


class LagSignalError(RuntimeError):
    pass


def _abs_s(ch) -> np.ndarray:
    """stamp を**絶対秒**にする。`Channel.t_s` は先頭からの相対なので使わない。"""
    return ch.t_ns.astype(np.float64) * 1e-9


def load_lag_signals(spec) -> tuple[np.ndarray, np.ndarray, np.ndarray, object]:
    """`lag` に要る 3 系列を読む。db3 / mcap / 分割のカンマ区切りのどれでもよい。

    返りは `read_pose` / `read_vel` / `read_imu` と**同じ形**:
      P (t_s, x, y, yaw_unwrapped) / V (t_s, v_long, heading_rate) / I (t_s, wz, ax)
    4 つめは `bagio.RunData` (警告を取るため)、5 つめは pose の出どころ。

    `keys` を 3 本に絞ってあるので **ndt の再構成は走らない** (δ に ndt は要らない)。
    """
    rb = bagio.open_run(str(spec))
    run = rb.load(topic_map={"pose": POSE, "velocity": VEL, "imu": IMU},
                  keys=("pose", "velocity", "imu"))
    ch = {}
    for key in ("pose", "velocity", "imu"):
        c = run.channels.get(key)
        if c is None or len(c.t_ns) < 2:
            raise LagSignalError(
                f"{spec}: {key} ({run.topic_map.get(key)}) が無い、または 2 件未満")
        ch[key] = c
    q = ch["pose"]
    yaw = np.unwrap(np.arctan2(2.0 * (q["qw"] * q["qz"] + q["qx"] * q["qy"]),
                               1.0 - 2.0 * (q["qy"] ** 2 + q["qz"] ** 2)))
    P = np.column_stack([_abs_s(q), q["x"], q["y"], yaw])
    v = ch["velocity"]
    V = np.column_stack([_abs_s(v), v["longitudinal_velocity"], v["heading_rate"]])
    i = ch["imu"]
    I = np.column_stack([_abs_s(i), i["wz"], i["ax"]])
    return P, V, I, run, pose_source_of(rb)


def pose_source_of(rb) -> str:
    """pose の出どころを **トピックの有無だけ** で判定する。

    `bagio.infer_pose_source()` は `meta["ndt_source"]` を見るが、それは ndt を
    実際に読んだ (= 再構成した) 後にしか入らない。δ に ndt は要らないので読んで
    いない —— そのまま呼ぶと「決められないので既定」で **replay と誤って出る**。
    判定の材料 (生 bag に `initial_to_result_relative_pose` が無い) は同じなので、
    索引だけで同じ結論を出す。索引はもう読んであるので費用はゼロ。
    """
    if rb.has(bagio.DEFAULT_TOPICS["ndt"]):
        return bagio.POSE_SOURCE_REPLAY
    if all(rb.has(t) for t in bagio.NDT_RECON_TOPICS.values()):
        return bagio.POSE_SOURCE_VEHICLE_RAW
    return "unknown"


def read_gnss_pose(db: Path) -> np.ndarray:
    """-> (t_s, x, y, cov_xx, cov_yy)"""
    out = []
    for (d,) in _rows(db, GNSS_POSE):
        t, off = _hdr(d, 8)
        x, y = struct.unpack_from("<2d", d, off)
        cov = struct.unpack_from("<36d", d, off + 56)
        out.append((t * 1e-9, x, y, cov[0], cov[7]))
    return np.asarray(out, dtype=float)


# ---------------------------------------------------------------------------
# ラグ推定 — 低レートの区間積分を高レート信号の累積積分に突き合わせる
# ---------------------------------------------------------------------------
def cumtrapz(t: np.ndarray, y: np.ndarray) -> np.ndarray:
    return np.concatenate([[0.0], np.cumsum(np.diff(t) * 0.5 * (y[1:] + y[:-1]))])


def lag_fit(e_lo, e_hi, y, t_hi, v_hi, taus):
    """区間 [e_lo[k], e_hi[k]] の積分量 y_k を v_hi の累積積分にラグ tau で合わせる。

        y_k ~= g * [Phi(e_hi[k]-tau) - Phi(e_lo[k]-tau)] + c * dt_k

    を各 tau で線形最小二乗し、SSE(tau) の最小点を放物線内挿で返す。
    **窓積分どうしを比べる**ので、低レート側が箱平均であることによるフィルタ不整合が
    出ない (点ごとの回帰だとここでバイアスが乗る)。

    戻り値 (tau* = L_low - L_high [s], SSE 列, 最小点の gain, 残差 rms)。
    """
    Phi = cumtrapz(t_hi, v_hi)
    dt = e_hi - e_lo
    sse = np.empty(len(taus))
    gains = np.empty(len(taus))
    for i, tau in enumerate(taus):
        dphi = (np.interp(e_hi - tau, t_hi, Phi, left=np.nan, right=np.nan)
                - np.interp(e_lo - tau, t_hi, Phi, left=np.nan, right=np.nan))
        m = np.isfinite(dphi)
        A = np.column_stack([dphi[m], dt[m]])
        coef, *_ = np.linalg.lstsq(A, y[m], rcond=None)
        r = y[m] - A @ coef
        sse[i] = float(r @ r)
        gains[i] = coef[0]
    k = int(np.argmin(sse))
    tau_hat = taus[k]
    if 0 < k < len(taus) - 1:
        den = sse[k - 1] - 2 * sse[k] + sse[k + 1]
        if den != 0:
            tau_hat += 0.5 * (sse[k - 1] - sse[k + 1]) / den * (taus[1] - taus[0])
    return tau_hat, sse, gains[k], math.sqrt(sse[k] / max(1, len(y)))


def block_est(e_lo, e_hi, y, t_hi, v_hi, taus, nblock=8):
    """ブロックに割って tau* の散らばりを見る (残差の自己相関に耐える SE)。"""
    est = []
    for ii in np.array_split(np.arange(len(y)), nblock):
        if len(ii) < 20:
            continue
        est.append(lag_fit(e_lo[ii], e_hi[ii], y[ii], t_hi, v_hi, taus)[0])
    return np.asarray(est)


# ---------------------------------------------------------------------------
# mode: stamp
# ---------------------------------------------------------------------------
def mode_stamp(a) -> None:
    from mcap.reader import make_reader   # 原本 bag だけ mcap

    rid = a.run
    print(f"===== stamp の付け方の監査  run {rid}")
    print()
    print("--- (a) 原本 bag (実車記録・実時計)。t_recv は recorder の受信時刻")
    mc = find_original_mcap(rid)
    f = open(mc, "rb")
    r = make_reader(f)
    s = r.get_summary()
    t0 = s.statistics.message_start_time
    st = t0 + int(a.t0 * 1e9)
    en = (t0 + int((a.t0 + a.dur) * 1e9) if a.dur > 0
          else s.statistics.message_end_time + 1)
    want = [VEL, STEER, IMU_RAW, GNSS_FIX] + LIDARS
    acc: dict[str, list] = {w: [] for w in want}
    for _sch, ch, m in r.iter_messages(topics=want, start_time=st, end_time=en):
        d = m.data
        if ch.topic == STEER:
            sec, nsec = struct.unpack_from("<iI", d, 4)
            (ang,) = struct.unpack_from("<f", d, 12)
            acc[STEER].append((sec * 10**9 + nsec, m.log_time, ang, 0.0, 0.0))
        elif ch.topic == VEL:
            ts, off = _hdr(d, 4)
            lon, _la, hr = struct.unpack_from("<3f", d, off)
            acc[VEL].append((ts, m.log_time, lon, hr, 0.0))
        elif ch.topic == IMU_RAW:
            ts, off = _hdr(d, 8)
            (wz,) = struct.unpack_from("<d", d, off + 15 * 8)
            acc[IMU_RAW].append((ts, m.log_time, wz, 0.0, 0.0))
        elif ch.topic == GNSS_FIX:
            ts, _off = _hdr(d, 8)
            acc[GNSS_FIX].append((ts, m.log_time, 0.0, 0.0, 0.0))
        else:
            ts, off = _hdr(d, 8)
            (npk,) = struct.unpack_from("<I", d, off)
            o = off + 4
            first = last = 0
            if npk:                        # PandarPacket = Time(8) + uint32 + uint8[1500]
                sec, nsec = struct.unpack_from("<iI", d, o)
                first = sec * 10**9 + nsec
                sec, nsec = struct.unpack_from("<iI", d, o + (npk - 1) * 1512)
                last = sec * 10**9 + nsec
            acc[ch.topic].append((ts, m.log_time, npk, first, last))
    f.close()

    for topic in want:
        v = acc[topic]
        if not v:
            continue
        z = np.asarray(v, dtype=float)
        lat = (z[:, 1] - z[:, 0]) * 1e-6
        extra = ""
        if topic in LIDARS:
            extra = (f"  pkt0-stamp {np.median((z[:, 3] - z[:, 0]) * 1e-6):6.2f}"
                     f"  pkt span {np.median((z[:, 4] - z[:, 3]) * 1e-6):6.2f}")
        print(f"  {topic:44s} n={len(z):6d}  log-stamp[ms] med {np.median(lat):7.2f}"
              f"  p5 {np.percentile(lat, 5):6.2f} p95 {np.percentile(lat, 95):6.2f}{extra}")
    print("  読み: log-stamp ~ 0 = publish/到着時刻で stamp されている (= 遅れが未計上)。")
    print("        PandarScan は pkt0-stamp = 0 かつ log-stamp ~ span+数 ms なので")
    print("        『LiDAR 自身の時計によるスキャン開始時刻』。ホスト時計とのずれは")
    print("        log-stamp - span <= 数 ms。")
    print()

    print("--- (b) LiDAR 8 台の位相と、同一サイクル内の広がり")
    L = {t: np.asarray(acc[t], dtype=float)[:, 0] * 1e-9 for t in LIDARS if acc[t]}
    NPK = {t: float(np.median(np.asarray(acc[t], dtype=float)[:, 2])) for t in L}
    ref = L[LIDARS[0]]
    for t, v in L.items():
        d = np.array([(v[np.argmin(np.abs(v - x))] - x) * 1e3 for x in ref])
        print(f"  {t.split('/')[3]:14s} 位相 {np.median(d):+7.2f} ms  周期 "
              f"{np.median(np.diff(v)) * 1e3:7.3f} ms  パケット {NPK[t]:5.0f}")
    spread = np.array([max((v[np.argmin(np.abs(v - x))] for v in L.values()))
                       - min((v[np.argmin(np.abs(v - x))] for v in L.values()))
                       for x in ref]) * 1e3
    print(f"  同一サイクルの最古→最新の幅: med {np.median(spread):.2f} ms  "
          f"p90 {np.percentile(spread, 90):.2f}")
    print()

    print("--- (c) concat 雲の stamp と、点数重み付き平均スキャン時刻")
    cl = np.asarray([_hdr(d, 8)[0] * 1e-9 for (d,) in
                     _rows(find_stage1_db(rid), "/sensing/lidar/concatenated/pointcloud")])
    lo, hi = min(v.min() for v in L.values()), max(v.max() for v in L.values())
    sel = cl[(cl >= lo) & (cl <= hi)]
    dmin, wmean = [], []
    for c in sel:
        grp = {}
        for t, v in L.items():
            j = int(np.argmin(np.abs(v - c)))
            if abs(v[j] - c) < 0.06:
                grp[t] = v[j]
        if len(grp) < len(L):
            continue
        o = min(grp.values())
        dmin.append((o - c) * 1e3)
        w = np.array([NPK[t] for t in grp])
        off = np.array([(grp[t] - o) * 1e3 for t in grp])
        wmean.append(float((w * off).sum() / w.sum()))
    if dmin:
        print(f"  min(8 台のパケット0時刻) - concat stamp: med {np.median(dmin):7.2f} ms")
        print(f"  点数重み付き平均スキャン開始 - 最古     : med {np.median(wmean):7.2f} ms")
        print(f"  → 台間補正・歪み補正が **全く効かない** 場合の pose の実効リードは")
        print(f"     およそ {-(np.median(wmean) + 49.8):.0f} ms (スキャン内平均 ~50 ms を含む)。")
        print("     concat stamp はパケット0時刻ではなく『復号後の雲』の最古 stamp なので")
        print("     この差分は基準の違いであり、それ自体はリードを作らない。")
    print()

    print("--- (d) velocity_status のバースト構造")
    z = np.asarray(acc[VEL], dtype=float)
    dt = np.diff(z[:, 0]) * 1e-6
    pair = dt < 1.0
    print(f"  Δt[ms]: バースト内 med {np.median(dt[pair]):.3f} / バースト間 med "
          f"{np.median(dt[~pair]):.3f}  (バースト内の件数 {pair.sum()}/{len(dt)})")
    print(f"  バースト内で longitudinal_velocity が完全一致する割合: "
          f"{(np.diff(z[:, 2])[pair] == 0).mean():.3f}")
    print(f"  → longitudinal_velocity の実質更新周期は "
          f"{np.median(dt[~pair]):.0f} ms (= 50 Hz)。100 Hz は同値の 2 重 publish。")
    print("     heading_rate はもう一方の CAN 起点で更新される (j6_interface の onM2Status)。")
    print()

    print("--- (e) GNSS の絶対エポック位相 (0.2 s 格子)。ホスト時計が GNSS 同期なら")
    print("        これが nav_sat_fix の未計上の遅れ L_gnss そのもの")
    g = np.asarray(acc[GNSS_FIX], dtype=float)[:, 0] * 1e-9
    frac = g % 0.2
    ang = frac / 0.2 * 2 * np.pi
    mu = math.atan2(float(np.sin(ang).mean()), float(np.cos(ang).mean()))
    if mu < 0:
        mu += 2 * np.pi
    center = mu / (2 * np.pi) * 0.2
    dev = (frac - center + 0.1) % 0.2 - 0.1
    print(f"  L_gnss = {center * 1e3:.2f} ms   位相のばらつき sd {dev.std() * 1e3:.2f} ms  "
          f"n={len(g)}")


# ---------------------------------------------------------------------------
# mode: lag
# ---------------------------------------------------------------------------
def _prep(sig: tuple, vmin: float, shift_pose_ms: float):
    """`load_lag_signals()` の (P, V, I) から窓を作る。**中身は改修前のまま。**"""
    P, V, I = sig[0], sig[1], sig[2]
    if shift_pose_ms:
        P = P.copy()
        P[:, 0] += shift_pose_ms * 1e-3
    e_lo, e_hi = P[:-1, 0], P[1:, 0]
    dt = e_hi - e_lo
    v_at = np.interp(0.5 * (e_lo + e_hi), V[:, 0], V[:, 1])
    ok = (dt > 0.05) & (dt < 0.25) & (v_at >= vmin)
    pose = dict(e_lo=e_lo[ok], e_hi=e_hi[ok],
                dyaw=np.diff(P[:, 3])[ok],
                darc=np.hypot(np.diff(P[:, 1]), np.diff(P[:, 2]))[ok])
    # 車両側 (heading_rate)。pose と同じ 0.1 s 窓に揃える
    step = 10
    vi = np.arange(0, len(V) - step, step)
    Psi = cumtrapz(V[:, 0], V[:, 2])
    vl, vh = V[vi, 0], V[vi + step, 0]
    vv = np.interp(0.5 * (vl + vh), V[:, 0], V[:, 1])
    ok2 = (vh - vl > 0.05) & (vh - vl < 0.25) & (vv >= vmin)
    veh = dict(e_lo=vl[ok2], e_hi=vh[ok2], dpsi=(Psi[vi + step] - Psi[vi])[ok2])
    return pose, veh, V, I


def _lag_sources(a) -> list[tuple[str, object]]:
    """`(run_id, bag の指定)` の列を作る。`--bag` と `--base/--runs` は排他。

    `--bag rid=path[,path]` が実データ (生 bag / mcap / 分割) の経路。
    `--base` + `--runs` は replay の db3 を glob で探す従来の経路で、
    過去の結果を再現するために残してある。
    """
    global BASE
    if a.bag:
        if a.runs not in ("", "all"):
            raise SystemExit("--bag と --runs は同時に使えない")
        out = []
        for spec in a.bag:
            rid, _, paths = spec.partition("=")
            if not paths:
                raise SystemExit(f"--bag は rid=path の形で渡す: {spec!r}")
            out.append((rid, paths))
        return out
    if getattr(a, "base", None):
        BASE = Path(a.base).expanduser()   # Phase B: 07-27 以降の取得日フォルダ
    rids = SW + NE if a.runs in ("", "all") else (
        SW if a.runs == "sw" else NE if a.runs == "ne" else a.runs.split(","))
    return [(rid, find_replay_db(rid)) for rid in rids]


def mode_lag(a) -> None:
    lo, hi, st = (float(x) for x in a.tau_ms.split(","))
    taus = np.arange(lo, hi + 0.5 * st, st) * 1e-3
    sources = _lag_sources(a)

    print(f"tau 格子 {lo}..{hi} ms / step {st} / vmin {a.vmin} m/s"
          + (f" / pose を人工的に {a.shift_pose_ms:+.0f} ms ずらす (符号の検証)"
             if a.shift_pose_ms else ""))
    print()
    hdr = (f"{'run':>8s} {'grp':>3s} | {'(1) L_pose-L_imu':>19s} {'gain':>6s} "
           f"| {'(2) L_veh-L_imu':>18s} {'gain':>6s} "
           f"| {'(3) L_pose-L_wheel':>20s} {'gain':>8s}")
    print(hdr)
    print("-" * len(hdr))
    rows = []
    per_run: list[dict] = []
    pose_sources: set[str] = set()
    skipped: list[tuple[str, str]] = []
    for rid, src in sources:
        try:
            sig = load_lag_signals(src)
        except (LagSignalError, bagio.BagError) as e:
            # **測れない走行は飛ばして続ける。** 1 本の欠落で初日の δ が
            # 丸ごと測れなくなるほうが害が大きい (件数は JSON に残す)。
            skipped.append((rid, str(e)))
            print(f"{rid:>8s}  -- 読めないので飛ばす: {e}")
            continue
        pose_sources.add(sig[4])
        pose, veh, V, I = _prep(sig, a.vmin, a.shift_pose_ms)
        res = {}
        for key, e, y, th, vh in (
                ("pose_imu", pose, pose["dyaw"], I[:, 0], I[:, 1]),
                ("veh_imu", veh, veh["dpsi"], I[:, 0], I[:, 1]),
                ("pose_wheel", pose, pose["darc"], V[:, 0], V[:, 1])):
            t, _, g, rms = lag_fit(e["e_lo"], e["e_hi"], y, th, vh, taus)
            b = block_est(e["e_lo"], e["e_hi"], y, th, vh, taus, a.nblock)
            se = b.std(ddof=1) / math.sqrt(len(b)) if len(b) > 1 else float("nan")
            res[key] = (t, g, se, rms, len(b))
        grp = "SW" if rid in SW else "NE" if rid in NE else "?"
        p, v, w = res["pose_imu"], res["veh_imu"], res["pose_wheel"]
        print(f"{rid:>8s} {grp:>3s} | {p[0] * 1e3:12.1f} ±{p[2] * 1e3:5.1f} {p[1]:6.3f} "
              f"| {v[0] * 1e3:11.1f} ±{v[2] * 1e3:5.1f} {v[1]:6.3f} "
              f"| {w[0] * 1e3:13.1f} ±{w[2] * 1e3:5.1f} {w[1]:8.5f}")
        rows.append((rid, grp, p[0], v[0], w[0]))
        per_run.append({
            "run_id": rid, "group": grp, "bag": str(src),
            "delta_ms": _f(-w[0] * 1e3), "tau_pose_wheel_ms": _f(w[0] * 1e3),
            "se_ms": _f(w[2] * 1e3), "gain": _f(w[1]), "resid_rms": _f(w[3]),
            "n_block": int(w[4]),
            "tau_pose_imu_ms": _f(p[0] * 1e3), "tau_veh_imu_ms": _f(v[0] * 1e3),
            "n_window_pose": int(len(pose["e_lo"])),
        })

    if not rows:
        raise SystemExit("δ を測れる走行が 1 本も無い")
    A = np.array([[r[2], r[3], r[4]] for r in rows]) * 1e3
    print()
    for j, name in enumerate(("(1) L_pose - L_imu", "(2) L_veh  - L_imu",
                              "(3) L_pose - L_wheel")):
        c = A[:, j]
        # 走行 1 本だと `std(ddof=1)` が NaN + 警告を出す。「散らばりは測れていない」
        # を NaN として印字すると読み手が 0 と取り違えるので、文言で出す。
        if len(c) > 1:
            sd = float(c.std(ddof=1))
            spread = f"sd {sd:5.1f}  SE {sd / math.sqrt(len(c)):4.1f}"
        else:
            spread = "sd/SE なし (1 本)"
        print(f"  {name:22s} mean {c.mean():7.1f} ms  {spread}  "
              f"range [{c.min():.1f}, {c.max():.1f}]")
    sw = np.array([r[2] for r in rows if r[1] == "SW"]) * 1e3
    ne = np.array([r[2] for r in rows if r[1] == "NE"]) * 1e3
    if len(sw) > 1 and len(ne) > 1:
        se = math.sqrt(sw.var(ddof=1) / len(sw) + ne.var(ddof=1) / len(ne))
        print(f"  (1) の方向差: SW {sw.mean():.1f} vs NE {ne.mean():.1f}  "
              f"差 {sw.mean() - ne.mean():+.1f} ± {se:.1f} ms  t={(sw.mean() - ne.mean()) / se:+.2f}")
    d = -A[:, 2]
    # **n=1 でも落ちないようにする。** `np.std(ddof=1)` は 1 本だと NaN を返すので、
    # 「散らばりは測れていない」を NaN ではなく None として出す (JSON 側も null)。
    d_sd = float(d.std(ddof=1)) if len(d) > 1 else float("nan")
    d_se = d_sd / math.sqrt(len(d)) if len(d) > 1 else float("nan")
    print()
    print(f"  delta = L_wheel - L_pose = {d.mean():.1f} ms "
          + (f"(sd {d_sd:.1f}, SE {d_se:.1f})" if len(d) > 1 else "(走行 1 本。sd/SE は出ない)")
          + "   [§7.3 の 45.9 ms と対応]")
    lpi = A[:, 0].mean()

    if a.json:
        doc = {
            "schema_version": 1,
            "delta_ms": _f(d.mean()),
            "sd_ms": _f(d_sd), "se_ms": _f(d_se),
            "n_runs": len(rows), "n_skipped": len(skipped),
            "measured_at": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
            "pose_source": sorted(pose_sources),
            "vmin": a.vmin, "tau_grid_ms": a.tau_ms, "nblock": a.nblock,
            "shift_pose_ms": a.shift_pose_ms,
            "tau_pose_imu_mean_ms": _f(lpi),
            "runs": per_run,
            "skipped": [{"run_id": r, "why": w} for r, w in skipped],
        }
        out = Path(a.json).expanduser()
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(doc, ensure_ascii=False, indent=1) + "\n",
                       encoding="utf-8")
        print(f"  -> {out}")

    if a.shift_pose_ms:
        print("  (pose を人工的にずらしているので収支は出さない。"
              "(1) と (3) が同じだけ動けば符号規約は正しい)")
        return
    print(f"  収支: L_pose = {lpi:.1f} + L_imu、L_imu >= 0 かつ L_pose <= 0 なので")
    print(f"        L_imu  in [0, {-lpi:.1f}] ms / L_pose in [{lpi:.1f}, 0] ms / "
          f"L_wheel in [{d.mean() + lpi:.1f}, {d.mean():.1f}] ms")
    print(f"        → delta の車両側の取り分は {100 * (d.mean() + lpi) / d.mean():.0f}% 〜 100%")
    print()
    print("  注: (2) は gain が 1.08〜1.10 で使えない。heading_rate は j6_interface が")
    print("      v*tan(steer)/4.76 で作る運動学推定なので、車体のヨー応答に対して先行する。")


# ---------------------------------------------------------------------------
# mode: gnss
# ---------------------------------------------------------------------------
def _fit_lin(x, y, extra=None):
    A = np.column_stack([x, np.ones_like(x)] + (list(extra) if extra else []))
    coef, *_ = np.linalg.lstsq(A, y, rcond=None)
    r = y - A @ coef
    dof = max(1, len(y) - A.shape[1])
    s2 = float(r @ r) / dof
    return coef, np.sqrt(np.diag(s2 * np.linalg.pinv(A.T @ A))), math.sqrt(s2)


def mode_gnss(a) -> None:
    print("NDT pose と GNSS pose の縦方向差を速度に回帰する。")
    print("  同じ stamp で p_gnss - p_ndt = v * (L_pose - L_gnss) + (一定オフセット)")
    print("  横方向差の傾きは 0 になるべき対照。0 から離れている分が系統誤差の床。")
    print()
    runs = []
    for rid in SW + NE:
        db = find_replay_db(rid)
        P, G, V = read_pose(db), read_gnss_pose(db), read_vel(db)
        if len(G) == 0:
            continue
        x = np.interp(G[:, 0], P[:, 0], P[:, 1])
        y = np.interp(G[:, 0], P[:, 0], P[:, 2])
        k = 5                                    # ±0.5 s の平滑差分で進行方向を作る。
        tm = 0.5 * (P[:-k, 0] + P[k:, 0])        # 単発差分だと低速で向きが雑音まみれになり、
        ux = np.interp(G[:, 0], tm, P[k:, 1] - P[:-k, 1])   # 一定オフセットが縦横に混ざって
        uy = np.interp(G[:, 0], tm, P[k:, 2] - P[:-k, 2])   # 偽の速度傾きを作る
        n = np.hypot(ux, uy)
        with np.errstate(invalid="ignore", divide="ignore"):
            ux, uy = ux / n, uy / n
        dx, dy = G[:, 1] - x, G[:, 2] - y
        d_long, d_lat = dx * ux + dy * uy, -dx * uy + dy * ux
        v = np.interp(G[:, 0], V[:, 0], V[:, 1])
        m = ((v >= a.vmin) & (G[:, 3] < a.maxcov) & (G[:, 4] < a.maxcov)
             & np.isfinite(d_long) & (n > 0) & (np.abs(d_long) < 5.0))
        runs.append(dict(rid=rid, v=v[m], dl=d_long[m], dt=d_lat[m], x=x[m], y=y[m]))

    v = np.concatenate([r["v"] for r in runs])
    dl = np.concatenate([r["dl"] for r in runs])
    dt = np.concatenate([r["dt"] for r in runs])
    xs = np.concatenate([r["x"] for r in runs])
    ys = np.concatenate([r["y"] for r in runs])
    grp = np.concatenate([np.full(len(r["v"]), 0 if r["rid"] in SW else 1) for r in runs])
    c, se, rms = _fit_lin(v, dl)
    print(f"  素の回帰            : L_pose - L_gnss = {c[0] * 1e3:7.1f} ± {se[0] * 1e3:4.1f} ms"
          f"  残差 rms {rms:.3f} m  n={len(v)}")
    # 場所 x 方向 の固定効果を除く。同じセルを SW と NE が逆向きに通るので方向を混ぜられない
    key = (np.floor(xs / a.cell).astype(np.int64) * 100003
           + np.floor(ys / a.cell).astype(np.int64) * 7 + grp.astype(np.int64) * 1000003)
    uniq, inv = np.unique(key, return_inverse=True)
    cnt = np.bincount(inv)
    keep = cnt[inv] >= 3

    def demean(z):
        return (z - (np.bincount(inv, weights=z) / cnt)[inv])[keep]

    vw = demean(v)
    for tag, z in (("縦", dl), ("横 [対照]", dt)):
        c, se, rms = _fit_lin(vw, demean(z))
        print(f"  場所x方向を除去 {tag:9s}: 傾き            {c[0] * 1e3:7.1f} ± "
              f"{se[0] * 1e3:4.1f} ms  残差 rms {rms:.3f} m  n={keep.sum()}  "
              f"セル数 {len(uniq)}")
    print()
    print("  読み: 横の対照が 0 でない分だけ縦にも系統誤差が乗る。この床 (~±25 ms) の下では")
    print("        L_pose - L_gnss は 0 付近で、H2 が要求する -61 ms は入らない。")


# ---------------------------------------------------------------------------
# mode: accuracy
# ---------------------------------------------------------------------------
def _runs_needed(sd_pct, target=0.02, nbase=6, nmax=200):
    for n in range(1, nmax + 1):
        if sd_pct * math.sqrt(1.0 / n + 1.0 / nbase) <= target:
            return n
    return None


def mode_accuracy(a) -> None:
    print("delta を間違えたときに sigma_run が到達限界 c(inf) "
          f"({CLIFF_PCT}% = sigma_eff の下限が 0.02% を切る上限) を越えない範囲")
    print()
    for grp, (dirname, rids) in (("SW", ("runs_sw53", SW)), ("NE", ("runs_ne53", NE))):
        rows = []
        for rid in rids:
            p = TOOL / "results" / "runs" / dirname / f"{rid}.passes.csv"
            with open(p) as f:
                for r in csv.DictReader(f):
                    if r["found"] not in ("True", "true", "1"):
                        continue
                    rows.append(dict(rid=rid, sec=r["section_id"], L=float(r["length_m"]),
                                     w=float(r["weight"]), x=float(r["x_hat_arc"]),
                                     dvD=float(r["dv_over_D"])))

        def repr_sd(delta_s):
            xs = []
            for rid in rids:
                rr = [r for r in rows if r["rid"] == rid]
                if not rr:
                    continue
                xs.append(sum(r["w"] * (r["x"] / (1 + delta_s * r["dvD"])) for r in rr)
                          / sum(r["w"] for r in rr))
            xs = np.asarray(xs)
            return xs.std(ddof=1) / xs.mean() * 100.0

        print(f"=== {grp}")
        for s in sorted({r["sec"] for r in rows}):
            dv = np.array([r["dvD"] for r in rows if r["sec"] == s])
            L = next(r["L"] for r in rows if r["sec"] == s)
            print(f"    {s}  D={L:5.0f} m  N={len(dv)}  mean dv/D {dv.mean():+.5f}  "
                  f"sd_run(dv/D) {dv.std(ddof=1):.5f}")
        print(f"    {'delta [ms]':>11s} {'sigma_run [%]':>14s} {'runs_needed(0.02%)':>19s}")
        for dms in (0, 20, 30, 40, 45.9, 50, 55, 60, 70, 80):
            sd = repr_sd(dms * 1e-3)
            note = "   <- §7.3 の値" if abs(dms - 45.9) < 1e-9 else ""
            print(f"    {dms:11.1f} {sd:14.4f} {str(_runs_needed(sd)):>19s}{note}")
        gridd = np.arange(0, 200.01, 0.5)
        sds = np.array([repr_sd(d * 1e-3) for d in gridd])
        ok = gridd[sds <= CLIFF_PCT]
        print(f"    最小 sigma_run {sds.min():.4f}% @ delta {gridd[int(np.argmin(sds))]:.1f} ms")
        if len(ok):
            print(f"    sigma_run <= {CLIFF_PCT}% を満たす delta: [{ok.min():.1f}, {ok.max():.1f}] ms"
                  f"  (45.9 ms に対し {100 * (ok.min() - 45.9) / 45.9:+.0f}% / "
                  f"{100 * (ok.max() - 45.9) / 45.9:+.0f}%)")
        else:
            print(f"    どの delta でも sigma_run <= {CLIFF_PCT}% にならない")
        print()


# ---------------------------------------------------------------------------
def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="mode", required=True)

    p = sub.add_parser("stamp", help="stamp の付け方の監査")
    p.add_argument("--run", default="113252")
    p.add_argument("--t0", type=float, default=100.0, help="原本 bag の先頭からの開始 [s]")
    p.add_argument("--dur", type=float, default=60.0,
                   help="窓長 [s]。0 以下で bag の最後まで (原本 26 GB を読むので 1 分ほど)")
    p.set_defaults(func=mode_stamp)

    p = sub.add_parser("lag", help="IMU を第 3 の時計にしたラグ推定")
    p.add_argument("--runs", default="", help="all | sw | ne | カンマ区切りの rid (replay 経路)")
    p.add_argument("--base", default="",
                   help="取得日フォルダ (既定: 07-23)。Phase B の δ QC は取得日ごとにここを差し替える")
    p.add_argument("--bag", action="append", default=[], metavar="RID=PATH[,PATH]",
                   help="走行ごとの bag。db3 / mcap / 分割のカンマ区切り。"
                        "キャンペーンの経路 (--runs とは排他)")
    p.add_argument("--json", default="", metavar="PATH",
                   help="結果を JSON で書く (δ を sections.yaml に流すための機械可読出力)")
    p.add_argument("--vmin", type=float, default=3.0)
    p.add_argument("--tau-ms", default="-200,200,2", help="lo,hi,step [ms]")
    p.add_argument("--nblock", type=int, default=8)
    p.add_argument("--shift-pose-ms", type=float, default=0.0,
                   help="pose 時刻を人工的にずらして符号規約を検証する")
    p.set_defaults(func=mode_lag)

    p = sub.add_parser("gnss", help="NDT pose と GNSS pose の縦方向差")
    p.add_argument("--vmin", type=float, default=4.0)
    p.add_argument("--maxcov", type=float, default=1.0)
    p.add_argument("--cell", type=float, default=10.0)
    p.set_defaults(func=mode_gnss)

    p = sub.add_parser("accuracy", help="delta の確度要件")
    p.set_defaults(func=mode_accuracy)

    a = ap.parse_args()
    a.func(a)


if __name__ == "__main__":
    main()
