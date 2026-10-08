#!/usr/bin/env python3
"""sfagg.traffic — 走行データの交通依存指標 (実装 #3c)。

設計:
    docs/localization/sigma_run/verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md
    §13.1 (指標の定義) / §13.2 (この指標では測定の汚染を確認できない) /
    §13.3 (事前選別には使わない) / §10.3 #3c

**足切りには使わない。** §13.3 で「交通による走行の事前選別は不要」が実測で結論
されている (走行効果は v_min 分散の 70% を占めるのに、どの事前指標も相関 |r| <= 0.33
でそれを予測できない)。ここで出す量の用途は **σ_run の解釈への注記** ひとつだけで、

    「この 7 本は同一日・構造比 88% : 交通比 12%・遅延率 -17〜+23%・滞留の外れ値 1 本」

という記録を σ_run と一緒に残すためにある。**このモジュールは何も棄却しない**
(ゲート関数を持たない) のは、そこに閾値を置いた瞬間に §13.3 で否定された事前選別が
復活するため。

3 系統ある (§13.1)。いずれも pose / velocity / 地図しか要らず、Stage B が既に
読んでいるものだけで計算できる。

  (a) **群レベル — 速度プロファイルの分散分解。** 参照経路に投影して 25 m ビンで
      v(s) を作り、分散を「場所間 (構造)」と「同一場所の走行間 (交通)」に分ける。
      SW 88% : 12% / NE 86% : 14% のように出て、「SW が混んでいて NE が空いていた」
      のではないことが 1 つの数値で出る。**原理的に 1 本では計算できない**
      (同一場所の走行間分散なので)。群としての適性判断にだけ使う

  (b) **走行レベル — 時間ベース。** 停止超過秒 = 各停止点で「同一点 (20 m 以内) に
      止まった他走行の中央値」を超えた分の合計。同群 N 本が要る。
      **空間ベース (LOO 速度プロファイル偏差) にしてはいけない** — §13.1(d) の実測で、
      空間ビンの平均速度は停止時間に鈍感 (20 s 停止も 152 s 停止もビン平均 ~= 0) で、
      最も滞留していた走行が最も良く見えてしまう

  (c) **走行レベル — 地図だけ。** 交通低速% = 「v < min_speed かつ A4 対象地物から
      50 m 超」の走行距離 / 全走行経路長。分母は測定区間ではなく全軌跡。
      この系統の原理的な限界は §13.1(c): 停止時間はほぼ全部が地物の近傍 (<=20 m) に
      落ちるので、**渋滞の本体「同じ停止線でより長く待つ」は長い赤信号と地図上では
      区別できない。** 1 本のデータと地図だけでは渋滞は判定できない

読むときの注意 (§13.2):
    **「交通低速% が 0 だからこの測定はクリーン」とは言えない。** B2 合格・
    区間内低速ゼロ・交通低速% 0.0% のまま δ·Δv/D バイアスがデッドバンドの 4 倍
    乗るパスが実在する。汚染されていないことを確認する量は **パスごとの Δv/D**
    (`sfagg.observable` の `dv_over_D`) と v_min の余裕と被覆 / 横オフセットで、
    ここの量ではない。スコープも別で、ここは**全軌跡**、汚染判定は**区間内**。

A4 対象地物は stop_line / traffic_light / crosswalk_polygon の 3 種だけ
(`extract_sf_measurement_sections.py` の `STOP_FEATURE_TYPES` と同一。増やしてはいけない)。

CLI:
    python3 -m sfagg.traffic --help
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional, Sequence

import numpy as np

# A4 が見る停止性地物。`extract_sf_measurement_sections.py:124` と同じ 3 種。
# README「A4 の対象地物は 3 種だけ — 増やしてはいけない」。
STOP_FEATURE_TYPES: tuple[str, ...] = ("stop_line", "traffic_light", "crosswalk_polygon")


class TrafficError(RuntimeError):
    """交通指標が計算できない入力 (走行 0 本、pose が空、など)。"""


# ---------------------------------------------------------------------------
# パラメータ
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class TrafficParams:
    """§13.1 の各指標の定義値。**ゲート閾値ではない** (何も落とさない)。"""

    stop_speed: float = 0.3          # [m/s] これ未満を「停止中」とする (§12.1)
    stop_min_s: float = 1.0          # [s] 停止とみなす最短時間 (§12.1)
    excess_min_stop_s: float = 5.0   # [s] 停止超過の対象にする最短停止時間 (§13.1(b))
    head_skip_m: float = 60.0        # [m] 走行開始直後の停止は「走行中の停止」に数えない
    peer_radius_m: float = 20.0      # [m] 「同一の停止点」とみなす半径 (同上)
    feature_radius_m: float = 20.0   # [m] 停止点が地物近傍か (§13.1(b) の表)
    slow_speed: float = 6.0          # [m/s] 低速の定義。P2 の min_speed と同値
    slow_feature_clearance_m: float = 50.0   # [m] 交通低速% の地物クリアランス (§13.1(c))
    bin_m: float = 25.0              # [m] 速度プロファイルのビン幅 (§13.1(a))
    thin_step_m: float = 5.0         # [m] 参照経路の間引き幅 (§13.6(a))
    lateral_gate_m: float = 25.0     # [m] 参照経路から離れた点は投影しない

    def as_dict(self) -> dict:
        return {k: getattr(self, k) for k in self.__dataclass_fields__}


# ---------------------------------------------------------------------------
# 地図 — A4 対象地物の点群
# ---------------------------------------------------------------------------
def load_stop_features(map_file, types: Sequence[str] = STOP_FEATURE_TYPES) -> np.ndarray:
    """LL2 から A4 対象地物の頂点を (M, 2) で返す。座標は node の local_x / local_y。

    `sfagg.environment.load_environment_map()` と同じ流儀 (ROS も lanelet2 の python
    バインディングも使わない)。頂点をそのまま点群にするのは
    `extract_sf_measurement_sections.py::collect_points()` と同じで、A4 の
    `stop_feature_clearance_m` と同一の距離が出るようにするため。
    """
    path = Path(map_file).expanduser()
    if not path.exists():
        raise TrafficError(f"地図が無い: {path}")
    want = set(types)
    root = ET.parse(str(path)).getroot()

    nodes: dict[str, tuple[float, float]] = {}
    for n in root.findall("node"):
        t = {e.get("k"): e.get("v") for e in n.findall("tag")}
        if "local_x" in t and "local_y" in t:
            nodes[n.get("id")] = (float(t["local_x"]), float(t["local_y"]))

    out: list[tuple[float, float]] = []
    for w in root.findall("way"):
        tags = {e.get("k"): e.get("v") for e in w.findall("tag")}
        if tags.get("type") not in want:
            continue
        out.extend(nodes[nd.get("ref")] for nd in w.findall("nd")
                   if nd.get("ref") in nodes)
    return np.asarray(out, np.float64).reshape(-1, 2)


def _dist_to_features(xy: np.ndarray, feat: Optional[np.ndarray]) -> np.ndarray:
    """各点から最寄り地物までの距離。地物が無ければ +inf (= 「地物から遠い」)。

    総当たり。地物は数百〜千点、pose は数千点なので numpy の 1 回のブロードキャストで
    足りる (scipy を要求しない)。
    """
    xy = np.asarray(xy, float).reshape(-1, 2)
    if feat is None or len(feat) == 0:
        return np.full(len(xy), np.inf)
    d = np.full(len(xy), np.inf)
    # メモリを O(n*m) にしないためのブロック分割。
    blk = max(1, int(2_000_000 // max(len(feat), 1)))
    for i in range(0, len(xy), blk):
        chunk = xy[i:i + blk]
        dd = np.hypot(chunk[:, None, 0] - feat[None, :, 0],
                      chunk[:, None, 1] - feat[None, :, 1])
        d[i:i + blk] = dd.min(axis=1)
    return d


# ---------------------------------------------------------------------------
# 1 走行の軌跡
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class RunTrack:
    """pose 時刻に揃えた 1 走行の軌跡。交通指標はすべてこれから作る。

    速度は **車輪速 (`velocity_status`) を pose 時刻に内挿した値**。pose の差分から
    作らないのは、§7 の δ ~= 46 ms オフセットの影響を交通指標に持ち込まないため
    (ここで欲しいのは「止まっていたか」であって SF ではない)。
    """

    run_id: str
    t: np.ndarray        # [s] pose 時刻 (先頭を 0 にはしない。生の秒)
    s: np.ndarray        # [m] pose の累積弧長
    v: np.ndarray        # [m/s] 車輪速を pose 時刻に内挿
    xy: np.ndarray       # (N, 2)

    @property
    def duration_s(self) -> float:
        return float(self.t[-1] - self.t[0]) if self.t.size > 1 else float("nan")

    @property
    def path_m(self) -> float:
        return float(self.s[-1]) if self.s.size else float("nan")


def make_track(run_id: str, pose: np.ndarray, vel: np.ndarray) -> RunTrack:
    """`(t_ns, x, y, ...)` の pose と `(t_ns, v)` の車輪速から `RunTrack` を作る。

    `rescore_sf_sections_arc.py::read_pose/read_velocity` と
    `sfagg.bagio` の両方の配列をそのまま受けられる形にしてある。
    """
    P = np.asarray(pose, float)
    V = np.asarray(vel, float)
    if P.ndim != 2 or P.shape[0] < 2 or P.shape[1] < 3:
        raise TrafficError(f"{run_id}: pose が (N>=2, >=3) でない")
    t = P[:, 0] * 1e-9
    xy = P[:, 1:3]
    d = np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))
    s = np.r_[0.0, np.cumsum(d)]
    if V.ndim == 2 and V.shape[0] >= 2:
        v = np.interp(t, V[:, 0] * 1e-9, V[:, 1])
    else:
        # 車輪速が無い bag では pose 差分で代用する。停止判定にしか使わないので
        # δ オフセットは効かないが、代用したことは呼び出し側に見えるようにしたい
        # ので値だけ返して警告は出さない (入力健全性は V8 の仕事)。
        v = np.r_[0.0, d / np.maximum(np.diff(t), 1e-9)]
    return RunTrack(run_id=run_id, t=t, s=s, v=v, xy=xy)


# ---------------------------------------------------------------------------
# 停止
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Stop:
    """1 回の停止。`s` は停止に入った時点の累積弧長。"""

    s_m: float
    duration_s: float
    x: float
    y: float
    feature_dist_m: float = float("inf")


def find_stops(tr: RunTrack, p: TrafficParams,
               feat: Optional[np.ndarray] = None) -> list[Stop]:
    """`v < stop_speed` が `stop_min_s` 以上続いた区間を停止として拾う (§12.1)。"""
    below = tr.v < p.stop_speed
    out: list[Stop] = []
    i = 0
    n = len(below)
    while i < n:
        if not below[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and below[j + 1]:
            j += 1
        dur = float(tr.t[j] - tr.t[i])
        if dur >= p.stop_min_s:
            x, y = float(tr.xy[i, 0]), float(tr.xy[i, 1])
            fd = float(_dist_to_features(np.array([[x, y]]), feat)[0])
            out.append(Stop(s_m=float(tr.s[i]), duration_s=dur, x=x, y=y,
                            feature_dist_m=fd))
        i = j + 1
    return out


def merge_stops(stops: Sequence[Stop], radius_m: float) -> list[Stop]:
    """`radius_m` 以内の停止を 1 回の「待ち」にまとめる (継続時間は和)。

    信号での stop&creep&stop は 1 回の待ちなので、比較の単位を揃えないと
    「刻んで止まった走行」が不利になる。**目標側と比較相手側の両方に同じ処理を
    掛ける**ことが要点で、片側だけに掛けると超過秒の符号が偏る。
    """
    out: list[Stop] = []
    for st in sorted(stops, key=lambda s: s.s_m):
        if out and np.hypot(out[-1].x - st.x, out[-1].y - st.y) <= radius_m:
            prev = out[-1]
            out[-1] = Stop(s_m=prev.s_m, duration_s=prev.duration_s + st.duration_s,
                           x=prev.x, y=prev.y,
                           feature_dist_m=min(prev.feature_dist_m, st.feature_dist_m))
        else:
            out.append(st)
    return out


def stop_excess_s(target: Sequence[Stop], peers: Sequence[Sequence[Stop]],
                  p: TrafficParams) -> tuple[float, int]:
    """停止超過秒 (§13.1(b))。戻り値は `(超過秒, 相手のいなかった停止の数)`。

    各停止点で「同一点 (`peer_radius_m` 以内) に止まった他走行の**中央値**」を
    超えた分だけを足す。**平均ではなく中央値**にするのは、比較相手の側に外れ値が
    あると基準が動いてしまうため。

    相手が 1 本も無い停止 (その走行だけが止まった場所) は 0 として数えない。
    「他走行が通過した場所で止まった」は滞留の証拠になり得るが、**基準が無いので
    超過秒という量では表現できない** — 件数だけ返して解釈は人に渡す。
    """
    tgt = merge_stops(target, p.peer_radius_m)
    peer_merged = [merge_stops(o, p.peer_radius_m) for o in peers]
    total = 0.0
    lonely = 0
    for st in tgt:
        if st.duration_s < p.excess_min_stop_s or st.s_m < p.head_skip_m:
            continue
        peer_dur = []
        for other in peer_merged:
            near = [o.duration_s for o in other
                    if np.hypot(o.x - st.x, o.y - st.y) <= p.peer_radius_m]
            if near:
                peer_dur.append(float(np.max(near)))
        if not peer_dur:
            lonely += 1
            continue
        total += max(0.0, st.duration_s - float(np.median(peer_dur)))
    return total, lonely


# ---------------------------------------------------------------------------
# 走行レベルの指標
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class RunTraffic:
    """1 走行の交通依存指標 (§13.1(b)(c))。**採否には使わない。**"""

    run_id: str
    duration_s: float
    path_m: float
    mean_speed: float
    delay_ratio: float               # 群の所要時間中央値からの比 (+0.23 = 23% 遅い)
    n_stops: int                     # 走行中の停止のみ (s >= head_skip_m)
    stop_time_s: float
    stop_time_near_feature_s: float  # 地物 <= feature_radius_m
    stop_time_far_feature_s: float   # 地物 >  feature_radius_m
    head_idle_s: float               # 発進前の待機 (s < head_skip_m)。交通ではない
    stop_excess_s: float
    n_stops_without_peer: int
    traffic_slow_pct: float          # v<slow かつ 地物から slow_feature_clearance_m 超

    def as_dict(self) -> dict:
        return {k: (round(v, 4) if isinstance(v, float) and np.isfinite(v)
                    else (None if isinstance(v, float) else v))
                for k, v in ((f, getattr(self, f)) for f in self.__dataclass_fields__)}


def traffic_slow_pct(tr: RunTrack, p: TrafficParams,
                     feat: Optional[np.ndarray]) -> float:
    """§13.1(c)。分母は**全走行経路長**で、測定区間ではない。

    地物が 1 つも無い地図では全区間が「地物から遠い」になるので、低速走行距離の
    割合そのものになる。odaiba_shinagawa のように stop_line 734 / traffic_light 949 が
    ある地図では、低速は地物の近くに集中する (リフト < 1) ので値は小さくなる。
    """
    if tr.s.size < 2 or tr.path_m <= 0:
        return float("nan")
    seg = np.diff(tr.s)
    vmid = 0.5 * (tr.v[1:] + tr.v[:-1])
    mid = 0.5 * (tr.xy[1:] + tr.xy[:-1])
    far = _dist_to_features(mid, feat) > p.slow_feature_clearance_m
    return float(100.0 * seg[(vmid < p.slow_speed) & far].sum() / tr.path_m)


# ---------------------------------------------------------------------------
# 群レベル — 速度プロファイルの分散分解
# ---------------------------------------------------------------------------
def thin(xy: np.ndarray, step: float) -> np.ndarray:
    """参照経路の間引き (§13.6(a))。

    **停止中の重複点を落とさないと投影で 0 除算になる。** 停止中は同じ座標の pose が
    数百点並ぶので、そのまま参照ポリラインにすると長さ 0 のセグメントができる。
    """
    xy = np.asarray(xy, float).reshape(-1, 2)
    if len(xy) == 0:
        return xy
    out = [xy[0]]
    for q in xy[1:]:
        if np.hypot(q[0] - out[-1][0], q[1] - out[-1][1]) >= step:
            out.append(q)
    return np.asarray(out)


def project_arc(xy: np.ndarray, ref: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """点列を参照ポリラインに投影して `(弧長 s, 横距離 |lat|)` を返す。"""
    xy = np.asarray(xy, float).reshape(-1, 2)
    a, b = ref[:-1], ref[1:]
    d = b - a
    L2 = np.maximum((d ** 2).sum(1), 1e-12)
    arc = np.r_[0.0, np.cumsum(np.hypot(d[:, 0], d[:, 1]))]
    s_out = np.empty(len(xy))
    lat_out = np.empty(len(xy))
    for i, q in enumerate(xy):
        w = q - a
        u = np.clip((w * d).sum(1) / L2, 0.0, 1.0)
        proj = a + u[:, None] * d
        dist = np.hypot(proj[:, 0] - q[0], proj[:, 1] - q[1])
        k = int(np.argmin(dist))
        s_out[i] = arc[k] + u[k] * np.hypot(d[k, 0], d[k, 1])
        lat_out[i] = dist[k]
    return s_out, lat_out


@dataclass(frozen=True)
class GroupTraffic:
    """群レベルの分散分解 (§13.1(a)) と、走行レベルの指標の束。

    `structure_frac` / `traffic_frac` は「場所間分散」と「同一場所の走行間分散」の比。
    SW 88% : 12% / NE 86% : 14% のようにほぼ同じなら、**方向で交通状況が違ったのでは
    ない** ことが 1 つの数値で言える (§12.1 の切り分けの定量版)。
    """

    n_runs: int
    reference_run: str
    n_bins_comparable: int
    span_m: float
    var_between: float               # 場所間 = 構造
    var_within: float                # 同一場所の走行間 = 交通
    structure_frac: float
    traffic_frac: float
    sd_between_runs_median: float    # [m/s] ビンごとの走行間 sd
    sd_between_runs_p90: float
    runs: tuple[RunTraffic, ...] = field(default_factory=tuple)
    params: TrafficParams = field(default_factory=TrafficParams)
    map_file: Optional[str] = None
    n_stop_features: int = 0

    def as_dict(self) -> dict:
        return {
            "note": ("σ_run の解釈への注記。走行の足切りには使わない "
                     "(§13.3: 事前指標は v_min の走行効果を予測できない)"),
            "n_runs": self.n_runs,
            "reference_run": self.reference_run,
            "n_bins_comparable": self.n_bins_comparable,
            "span_m": round(self.span_m, 1),
            "var_between": round(self.var_between, 4),
            "var_within": round(self.var_within, 4),
            "structure_frac": round(self.structure_frac, 4),
            "traffic_frac": round(self.traffic_frac, 4),
            "sd_between_runs_median": round(self.sd_between_runs_median, 3),
            "sd_between_runs_p90": round(self.sd_between_runs_p90, 3),
            "map_file": self.map_file,
            "n_stop_features": self.n_stop_features,
            "params": self.params.as_dict(),
            "runs": {r.run_id: r.as_dict() for r in self.runs},
        }


def _decompose(A: np.ndarray) -> tuple[float, float, float, float]:
    """(走行 × ビン) 行列の分散分解。戻り値 `(between, within, sd_med, sd_p90)`。"""
    if A.shape[0] < 2 or A.shape[1] < 2:
        return (float("nan"),) * 4
    between = float(np.var(A.mean(0)))
    within = float(np.mean(np.var(A, axis=0, ddof=1)))
    sd = np.std(A, axis=0, ddof=1)
    return between, within, float(np.median(sd)), float(np.percentile(sd, 90))


def analyze(tracks: Sequence[RunTrack], p: Optional[TrafficParams] = None,
            feat: Optional[np.ndarray] = None,
            map_file: Optional[str] = None) -> GroupTraffic:
    """同一方向群の走行から交通依存指標を作る (§13.1 の (a)(b)(c) すべて)。

    **同一方向の走行だけを渡すこと。** 往路と復路は同じ道の逆走ではない (§5.1) ので、
    2 方向を混ぜて参照経路に投影すると分散分解が意味を失う。Stage B は方向ごとに
    別に回す運用なので、呼び出し側で分ける必要は通常無い。

    走行 1 本でも落ちない (群レベルの量が nan になるだけ) — §13.1(a) の
    「原理的に 1 本では計算できない」をエラーではなく nan で表現する。
    """
    p = p or TrafficParams()
    tracks = list(tracks)
    if not tracks:
        raise TrafficError("走行が 0 本")

    stops = {t.run_id: find_stops(t, p, feat) for t in tracks}
    durs = np.array([t.duration_s for t in tracks], float)
    med_dur = float(np.median(durs)) if np.isfinite(durs).any() else float("nan")

    runs: list[RunTraffic] = []
    for tr in tracks:
        st = stops[tr.run_id]
        peers = [stops[o.run_id] for o in tracks if o.run_id != tr.run_id]
        exc, lonely = stop_excess_s(st, peers, p)
        # **発進前の待機を停止時間に混ぜない。** リプレイ出力は記録開始から発進までの
        # 数十〜120 秒を含んでおり、そこは地物から 150 m 離れた場所なので、混ぜると
        # 「地物から遠い停止」が 0 s から 120 s に化けて交通起因の停止に見える。
        # ここを分けないと §13.1(b) の表 (地物 >20 m が 0〜22 s) が再現しない。
        head = [s for s in st if s.s_m < p.head_skip_m]
        moving = [s for s in st if s.s_m >= p.head_skip_m]
        near = sum(s.duration_s for s in moving
                   if s.feature_dist_m <= p.feature_radius_m)
        far = sum(s.duration_s for s in moving
                  if s.feature_dist_m > p.feature_radius_m)
        runs.append(RunTraffic(
            run_id=tr.run_id,
            duration_s=tr.duration_s,
            path_m=tr.path_m,
            mean_speed=tr.path_m / tr.duration_s if tr.duration_s > 0 else float("nan"),
            delay_ratio=(tr.duration_s / med_dur - 1.0) if med_dur > 0 else float("nan"),
            n_stops=len(moving),
            stop_time_s=float(sum(s.duration_s for s in moving)),
            stop_time_near_feature_s=float(near),
            stop_time_far_feature_s=float(far),
            head_idle_s=float(sum(s.duration_s for s in head)),
            stop_excess_s=exc,
            n_stops_without_peer=lonely,
            traffic_slow_pct=traffic_slow_pct(tr, p, feat)))

    # --- (a) 群レベル ---------------------------------------------------
    ref_track = tracks[0]
    ref = thin(ref_track.xy, p.thin_step_m)
    between = within = sd_med = sd_p90 = float("nan")
    n_bins = 0
    span = float("nan")
    if len(tracks) >= 2 and len(ref) >= 2:
        total = float(np.hypot(*np.diff(ref, axis=0).T).sum())
        edges = np.arange(0.0, total + p.bin_m, p.bin_m)
        nb = max(len(edges) - 1, 0)
        A = np.full((len(tracks), nb), np.nan)
        for i, tr in enumerate(tracks):
            s, lat = project_arc(tr.xy, ref)
            m = lat <= p.lateral_gate_m
            if not m.any():
                continue
            idx = np.clip(np.digitize(s[m], edges) - 1, 0, nb - 1)
            vv = tr.v[m]
            for b in range(nb):
                sel = idx == b
                if sel.any():
                    A[i, b] = float(vv[sel].mean())
        good = np.isfinite(A).all(axis=0)
        n_bins = int(good.sum())
        span = n_bins * p.bin_m
        if n_bins >= 2:
            between, within, sd_med, sd_p90 = _decompose(A[:, good])

    tot = between + within
    return GroupTraffic(
        n_runs=len(tracks), reference_run=ref_track.run_id,
        n_bins_comparable=n_bins, span_m=span,
        var_between=between, var_within=within,
        structure_frac=between / tot if tot and np.isfinite(tot) else float("nan"),
        traffic_frac=within / tot if tot and np.isfinite(tot) else float("nan"),
        sd_between_runs_median=sd_med, sd_between_runs_p90=sd_p90,
        runs=tuple(runs), params=p, map_file=map_file,
        n_stop_features=0 if feat is None else int(len(feat)))


# ---------------------------------------------------------------------------
# 表示
# ---------------------------------------------------------------------------
def _f(v: float, fmt: str, width: int) -> str:
    return format(v, fmt).rjust(width) if np.isfinite(v) else "--".rjust(width)


def report(g: GroupTraffic) -> str:
    """人が読む注記ブロック。Stage B の入力レポートと σ_run の記録に貼る用。"""
    L: list[str] = []
    L.append("=== 走行の交通依存指標 (σ_run への注記。**足切りには使わない** §13.3) ===")
    if g.n_runs >= 2 and np.isfinite(g.structure_frac):
        L.append(f"  群レベル: 比較可能ビン {g.n_bins_comparable} 個 / {g.span_m:,.0f} m "
                 f"(参照 {g.reference_run})   "
                 f"構造分散 {g.var_between:.3f} : 交通分散 {g.var_within:.3f} = "
                 f"{100 * g.structure_frac:.0f}% : {100 * g.traffic_frac:.0f}%")
        L.append(f"            ビンごとの走行間 sd  中央値 {g.sd_between_runs_median:.2f} "
                 f"/ p90 {g.sd_between_runs_p90:.2f} m/s")
    else:
        L.append("  群レベル: 走行 2 本未満なので分散分解は出せない "
                 "(同一場所の走行間分散なので原理的に 1 本では計算できない)")
    if g.n_stop_features == 0:
        L.append("  ! A4 対象地物が 0 個 (--map 未指定か地図に stop_line 等が無い)。"
                 "地物依存の列は出ない")
    L.append(f"  {'走行':>10} {'所要s':>7} {'遅延率':>7} {'停止超過s':>9} {'停止s':>7} "
             f"{'地物<=20m':>9} {'>20m':>7} {'交通低速%':>9} {'平均速度':>8} {'発進前s':>7}")
    for r in g.runs:
        L.append(f"  {r.run_id:>10} {_f(r.duration_s, '.0f', 7)} "
                 f"{_f(100 * r.delay_ratio, '+.0f', 6)}% "
                 f"{_f(r.stop_excess_s, '.0f', 9)} {_f(r.stop_time_s, '.0f', 7)} "
                 f"{_f(r.stop_time_near_feature_s, '.0f', 9)} "
                 f"{_f(r.stop_time_far_feature_s, '.0f', 7)} "
                 f"{_f(r.traffic_slow_pct, '.1f', 8)}% "
                 f"{_f(r.mean_speed, '.2f', 8)} {_f(r.head_idle_s, '.0f', 7)}")
    lonely = sum(r.n_stops_without_peer for r in g.runs)
    if lonely:
        L.append(f"  ※ 他走行に相手の無い停止 {lonely} 件は停止超過に数えていない "
                 "(基準が作れないため。件数だけ残す)")
    L.append("  ※ 停止s は走行中の停止のみ。発進前の待機 (s < "
             f"{g.params.head_skip_m:.0f} m) は交通ではないので別列にしてある")
    L.append("  ※ 交通低速% が 0 でも測定が汚染されていないことにはならない (§13.2)。"
             "汚染は区間内の Δv/D と v_min の余裕で見る")
    return "\n".join(L)


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def main(argv: Optional[Sequence[str]] = None) -> int:
    import argparse  # noqa: PLC0415  CLI のときだけ要る

    ap = argparse.ArgumentParser(
        description="走行の交通依存指標 (実装 #3c)。足切りには使わない。")
    ap.add_argument("--map", type=Path, default=None,
                    help="lanelet2_map.osm (A4 対象地物の距離に使う)")
    ap.add_argument("--features-only", action="store_true",
                    help="地図の A4 対象地物の数だけ出して終わる")
    args = ap.parse_args(list(argv) if argv is not None else None)

    if args.map is None:
        ap.error("--map が要る (bag からの指標は rescore_sf_sections_arc.py が出す)")
    feat = load_stop_features(args.map)
    print(f"{args.map}: A4 対象地物 {len(feat):,} 点 "
          f"({'/'.join(STOP_FEATURE_TYPES)})")
    if not args.features_only:
        print("走行ごとの指標は rescore_sf_sections_arc.py が Stage B の入力レポートで出す "
              "(pose / velocity が要るため)")
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
