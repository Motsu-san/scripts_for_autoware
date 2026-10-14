#!/usr/bin/env python3
"""Lanelet2 地図から、車速スケールファクタ (SF) の測定に適した区間を自動抽出する (Stage A)。

背景:
    SF 推定のオフライン集計では、走行ごとに集計に使うセル集合が食い違うだけで
    ルート平均比に系統オフセットが乗る (カバレッジバイアス)。これは統計ノイズではなく
    サンプリング設計の欠陥なので、走行数を増やしても 1/sqrt(N) で落ちない。
    唯一の対処が「毎回まったく同じ区間だけを使う」＝測定区間の固定である。

    本スクリプトはその区間を LL2 地図から機械的に決めるためのもので、
    人が地図を眺めて選ぶ工程 (再現不能・根拠が残らない) を置き換える。

判断指標 (すべて実測で裏付けを取った。詳細は README の該当節):
    A1  subtype == road
    A2  |縦断勾配| <= max_grade            地図 ele が実測 pitch を corr -0.83 で予測する
    A3  曲率半径 >= min_radius             ノードの |w_z| <= 0.0105 rad/s ゲートに掛からない幾何
    A4  停止を強いる地物からの距離 >= min_clearance
          対象は stop_line / traffic_light / crosswalk_polygon の 3 種のみ。
          intersection_area は A5 と二重で長さを半減させるだけ、pedestrian_marking は
          路面ペイント全般で減速要因ではない (どちらも実測で効果ゼロを確認済み)。
    A5  単路である (turn_direction 無し・intersection_area 無し・分岐合流なし)
    A6  degenerate_area の外かつ min_deg_clearance 以上離れている
          ノードは allowed_environment_ids でここを弾くので、地図上は良い直線でも
          サンプルが 1 個も取れない (お台場トンネルの 1,170 m がまさにこれ)
    A7  speed_limit >= min_speed_limit     ノードの min_speed 6.0 m/s を安定して上回る
    A8  並行する隣接車線を等価クラス (`parallel_group`) として宣言する
          **「隣接車線を弾く」ではない。** Stage A は pose を持たないので車両がどの車線を
          走るか知らない。3 車線並ぶ場所では 3 本すべてが A1-A7 を通り、どれを残しても
          外す可能性がある。そこで Stage A は「この N 本は同じ場所の候補である」という
          等価クラスだけを宣言し、代表の選択 (実際に走った車線はどれか) は pose を持つ
          Stage B に委ねる。この宣言が無いと、同じ場所の 3 本が独立な 3 区間として
          集計に入り、区間数・総延長・実効独立本数がそのぶん水増しされる
          (odaiba_shinagawa NE の採用 3 区間 405 m は実効 1 区間 135 m だった)。
          判定は幾何のみ: 方位差 <= parallel_max_dheading、横距離の中央値 <=
          parallel_max_lat、弧長方向の重なり率 >= parallel_min_overlap。実測 (2231 地図・
          候補 99 本) では真の隣接車線の横距離が 2.97-4.30 m、次の帯が 6.47 m からで
          5.0 m で分離できる。2 車線離れ (7.0 m) は推移閉包で同じグループに入る。
          境界 way の共有による**トポロジ判定は QC として併記するだけで判定に使わない**。
          区間は複数 lanelet にまたがるので、端の lanelet が相手の別の端と隣接するだけで
          「隣接」になり、実測では横 108 m 離れた対まで結んで 8 本のグループを作った。
    A9  連続長 >= min_length               最も効く条件。端のサンプルの出入りによる
          区間平均の摂動が 2*sigma/n = 5.57/L [%] なので、区間は長いほどよい。
          端を切り落としても境界が移動するだけなのでガードバンドは置かない。
    A10 進行方向ごとに別区間として扱い、逆方向の対を検出する (勾配起因の差が相殺できる)

Lanelet2 の python バインディングは使わない:
    * MGRSProjector が入っておらず local frame の座標が出せない
    * lanelet2.io.load は例外を投げ loadRobust が必須で、未サポートの road_marking
      regulatory element 74 個とそれを参照する lanelet が連鎖脱落する (527 エラー)
    node の local_x / local_y / ele タグを直接読めば PCD・sf_map.csv と同じ座標系になる。

**ルート限定はしない (2026-09-08 に廃止)。** 「実際に走った道だけ残す」のは Stage B
(`rescore_sf_sections_arc.py` の B1「通過パスが取れない」と coverage >= 0.98) の仕事で、
そちらは実走行の pose から判定するので厳密。Stage A 側でセル位置のマスクをかけても
最終的な区間集合は変わらず、**むしろ害があった** (詳細は下の「ルート限定を廃止した理由」)。

使い方:
    python3 extract_sf_measurement_sections.py <lanelet2_map.osm> -o sections.yaml
    python3 extract_sf_measurement_sections.py <map.osm> --sweep          # 閾値スイープ表
    python3 extract_sf_measurement_sections.py <map.osm> --validate route_cells.csv

## ルート限定を廃止した理由 (旧 `--route-from-cells` / `--route-radius`)

旧実装は `sf_map.csv` のセル位置から 15 m 以内だけを候補に残していた。実測 (Odaiba、
既存 2 走行) で確かめたところ:

| Stage A の入力 | 候補 | Stage B 後 | 加重SE |
|---|---|---|---|
| `--route-from-cells sf_map.csv` (旧既定) | 12 / 1,855 m | 9 / 1,335 m | 0.0072% |
| ルート限定なし (現在) | 51 / 8,045 m | **8 / 1,515 m** | **0.0056%** |

下段は生 pose 由来のルートセルで限定した場合と**区間の幾何ハッシュまで一致**する。
つまりルート限定は結果に効いていない。効いていたのは以下の悪影響だけ:

1. マスクは A9 (連続する ok の並びを区間にする) の **前**に AND されるので、
   マスクの縁が**区間を途中で切る**。単なる後段フィルタではない。
2. `sf_map.csv` は「ルートの地図」ではなく「SF の地図」で、`debug_info` ティック
   (3.3 Hz / セルあたり中央値 7 サンプル) 由来。ノードが推定を試みなかった場所は
   まるごと欠ける。実測で **v>=6 m/s で走った経路の 32.7% が sf_map.csv のセルから
   15 m 超、15.1% は 100 m 超**（最大 574 m）。

この 2 つが重なって区間が短く切られ、確定集合が 8 区間 / 1,515 m ではなく
9 区間 / 1,335 m になっていた。加重SE 0.0072% vs 0.0056% の差はこれが原因。

関連: docs/localization/report/オンライン車速SF推定_報告資料_本編_新構成.md §6 TODO#2
"""

from __future__ import annotations

import argparse
import hashlib
import math
import sys
import warnings
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

warnings.filterwarnings("ignore", message=".*NumPy version.*")

# ---------------------------------------------------------------------------
# 既定値。実測の裏付けは README / プランの §D・§F を参照。
# ---------------------------------------------------------------------------
DEFAULTS = dict(
    max_grade=0.005,          # A2  0.5 %
    min_radius=500.0,         # A3  [m]
    min_clearance=30.0,       # A4  [m]  A9 と併用すれば 30 m で飽和する
    min_deg_clearance=50.0,   # A6  [m]
    min_speed_limit=40.0,     # A7  [km/h]
    min_length=100.0,         # A9  [m]
    sample_step=5.0,          # 判定のサンプリング間隔 [m]
    grade_window=20.0,        # 勾配を測る窓長 [m]
    curv_span=10.0,           # 曲率を測る 3 点間隔 [m]
    parallel_max_lat=5.0,     # A8  [m]  直接隣接とみなす横距離。実測の谷は 4.30/6.47 m
    parallel_min_overlap=0.10,  # A8  [-]  弧長方向の重なり率 (両向きの min)
    parallel_max_dheading=15.0,  # A8  [deg] 実測の最大は 5.04 度、30-150 度は 1 対も無い
)

# A4 の対象。ここに地物を足すときは必ず「長さの代償に見合う改善があるか」を
# --sweep で確認すること。安易に増やすと長さだけ削れて効果が出ない。
STOP_FEATURE_TYPES = ("stop_line", "traffic_light", "crosswalk_polygon")
DEGENERATE_TYPE = "degenerate_area"


# ---------------------------------------------------------------------------
# 近傍探索。scipy があれば cKDTree、無ければ numpy の総当たり。
# ---------------------------------------------------------------------------
class _NN:
    def __init__(self, pts: np.ndarray) -> None:
        self.pts = np.asarray(pts, dtype=float).reshape(-1, 2)
        self._tree = None
        if len(self.pts):
            try:
                from scipy.spatial import cKDTree  # noqa: PLC0415

                self._tree = cKDTree(self.pts)
            except Exception:  # pragma: no cover - scipy が無い環境
                self._tree = None

    def dist(self, q: np.ndarray) -> np.ndarray:
        q = np.asarray(q, dtype=float).reshape(-1, 2)
        if not len(self.pts):
            return np.full(len(q), np.inf)
        if self._tree is not None:
            d, _ = self._tree.query(q)
            return d
        out = np.empty(len(q))
        for i in range(0, len(q), 2048):
            blk = q[i : i + 2048]
            out[i : i + 2048] = np.min(
                np.hypot(blk[:, 0, None] - self.pts[None, :, 0],
                         blk[:, 1, None] - self.pts[None, :, 1]),
                axis=1,
            )
        return out


def _point_in_poly(pts: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """レイキャスティング。matplotlib に依存しないための自前実装。"""
    x, y = pts[:, 0], pts[:, 1]
    inside = np.zeros(len(pts), dtype=bool)
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        cross = ((yi > y) != (yj > y)) & (
            x < (xj - xi) * (y - yi) / np.where(yj - yi == 0, 1e-12, yj - yi) + xi
        )
        inside ^= cross
        j = i
    return inside


# ---------------------------------------------------------------------------
# OSM パース
# ---------------------------------------------------------------------------
@dataclass
class Lanelet:
    lid: str
    tags: Dict[str, str]
    left_nodes: List[str]
    right_nodes: List[str]
    left_way: str = ""       # A8 のトポロジ QC 用。横隣接は境界 linestring の共有で決まる
    right_way: str = ""
    center: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    arc: np.ndarray = field(default_factory=lambda: np.zeros(0))
    length: float = 0.0
    succ: List[str] = field(default_factory=list)
    pred: List[str] = field(default_factory=list)

    @property
    def subtype(self) -> str:
        return self.tags.get("subtype", "")

    @property
    def speed_limit(self) -> Optional[float]:
        try:
            return float(self.tags["speed_limit"])
        except (KeyError, ValueError):
            return None


@dataclass
class MapData:
    nodes: Dict[str, Tuple[float, float, float]]
    # node の緯度経度 (WGS84)。osm に **属性として入っている** ものをそのまま持つ。
    # MGRS の変換ライブラリは要らない (lanelet2 の MGRSProjector は python に無い)。
    nodes_ll: Dict[str, Tuple[float, float]]
    ways: Dict[str, List[str]]
    way_tags: Dict[str, Dict[str, str]]
    lanelets: Dict[str, Lanelet]
    map_version: str
    n_relations: int


def parse_osm(path: Path) -> MapData:
    root = ET.parse(str(path)).getroot()

    nodes: Dict[str, Tuple[float, float, float]] = {}
    nodes_ll: Dict[str, Tuple[float, float]] = {}
    for n in root.findall("node"):
        t = {x.get("k"): x.get("v") for x in n.findall("tag")}
        if "local_x" not in t or "local_y" not in t:
            continue
        nid = n.get("id")
        nodes[nid] = (
            float(t["local_x"]),
            float(t["local_y"]),
            float(t.get("ele", 0.0)),
        )
        if n.get("lat") is not None and n.get("lon") is not None:
            nodes_ll[nid] = (float(n.get("lat")), float(n.get("lon")))

    ways: Dict[str, List[str]] = {}
    way_tags: Dict[str, Dict[str, str]] = {}
    for w in root.findall("way"):
        wid = w.get("id")
        ways[wid] = [nd.get("ref") for nd in w.findall("nd")]
        way_tags[wid] = {x.get("k"): x.get("v") for x in w.findall("tag")}

    lanelets: Dict[str, Lanelet] = {}
    n_rel = 0
    for r in root.findall("relation"):
        n_rel += 1
        t = {x.get("k"): x.get("v") for x in r.findall("tag")}
        if t.get("type") != "lanelet":
            continue
        mem: Dict[str, List[str]] = {}
        for m in r.findall("member"):
            mem.setdefault(m.get("role"), []).append(m.get("ref"))
        if "left" not in mem or "right" not in mem:
            continue
        lw, rw = mem["left"][0], mem["right"][0]
        if lw not in ways or rw not in ways:
            continue
        lanelets[r.get("id")] = Lanelet(r.get("id"), t, list(ways[lw]), list(ways[rw]),
                                        left_way=lw, right_way=rw)

    meta = root.find("MetaInfo")
    ver = meta.get("map_version") if meta is not None else "unknown"
    return MapData(nodes, nodes_ll, ways, way_tags, lanelets, ver or "unknown", n_rel)


# ---------------------------------------------------------------------------
# local (MGRS 平面) -> WGS84
# ---------------------------------------------------------------------------
def local_to_wgs84(md: MapData):
    """`(x, y) -> (lat, lon)` の写像と、その当てはめ残差 [m] を返す。

    **投影の定義を一切使わない。** osm の node は `local_x` / `local_y` タグと
    `lat` / `lon` 属性を**両方**持っているので、その対応に 1 次式を当てるだけで
    済む。MGRS のグリッド (`54SUE`) やゾーンのオフセットを手で導く必要がなく、
    投影定義を取り違える経路が原理的に無い。

    1 次で足りるのは、用途が**ダウンロードの絞り込み用 bbox** だから。
    実測 (odaiba_shinagawa、5.3 x 4.6 km、node 198,688 点) で全域 1 次の残差は
    最大 0.39 m / rms 0.14 m で、`sections_bbox()` の余白 0.0005 度 (約 55 m) に
    対して 2 桁小さい。残差は meta に書き出して、地図が変わったときに気づけるようにする。

    node に lat/lon が無い古い osm では `(None, nan)` を返す (bbox を出さない)。
    """
    import numpy as np  # noqa: PLC0415

    ids = [i for i in md.nodes if i in md.nodes_ll]
    if len(ids) < 3:
        return None, float("nan")
    X = np.array([md.nodes[i][0] for i in ids])
    Y = np.array([md.nodes[i][1] for i in ids])
    A = np.column_stack([X, Y, np.ones_like(X)])
    lat = np.array([md.nodes_ll[i][0] for i in ids])
    lon = np.array([md.nodes_ll[i][1] for i in ids])
    c_lat, *_ = np.linalg.lstsq(A, lat, rcond=None)
    c_lon, *_ = np.linalg.lstsq(A, lon, rcond=None)
    m_lat = 111320.0
    m_lon = 111320.0 * math.cos(math.radians(float(lat.mean())))
    resid = max(float(np.abs(lat - A @ c_lat).max() * m_lat),
                float(np.abs(lon - A @ c_lon).max() * m_lon))

    def to_ll(x, y):
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        return (c_lat[0] * x + c_lat[1] * y + c_lat[2],
                c_lon[0] * x + c_lon[1] * y + c_lon[2])

    return to_ll, resid


def geo_bbox_of(polyline, to_ll) -> Optional[Tuple[float, float, float, float]]:
    """区間の polyline -> `[left, bottom, right, top]` (GeoJSON bbox の順)。

    順序と単位は `webauto data log-file search --geo-bbox` に合わせてある
    (`<left>,<bottom>,<right>,<top>` = lon_min, lat_min, lon_max, lat_max [度])。
    """
    if to_ll is None or len(polyline) == 0:
        return None
    lat, lon = to_ll(polyline[:, 0], polyline[:, 1])
    return (float(lon.min()), float(lat.min()), float(lon.max()), float(lat.max()))


# ---------------------------------------------------------------------------
# 幾何
# ---------------------------------------------------------------------------
def _polyline(nodes: Dict[str, Tuple[float, float, float]], refs: Sequence[str]) -> np.ndarray:
    pts = [nodes[i] for i in refs if i in nodes]
    return np.asarray(pts, dtype=float) if pts else np.zeros((0, 3))


def _resample(P: np.ndarray, k: int) -> np.ndarray:
    """3D ポリラインを水平弧長で等間隔 k 点に張り直す。"""
    if len(P) < 2:
        return np.repeat(P[:1], k, axis=0) if len(P) else np.zeros((k, 3))
    d = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1))]
    if d[-1] < 1e-9:
        return np.repeat(P[:1], k, axis=0)
    s = np.linspace(0.0, d[-1], k)
    return np.column_stack([np.interp(s, d, P[:, i]) for i in range(3)])


def build_centerlines(md: MapData, resample_n: int = 64) -> None:
    """left/right 境界の平均でセンターラインを作る。

    明示 centerline role はこの地図に 3 本しか無いので自前生成が必須。
    right 境界は left と逆順に定義されていることがあるので向きを揃える。
    """
    for ll in md.lanelets.values():
        L = _polyline(md.nodes, ll.left_nodes)
        R = _polyline(md.nodes, ll.right_nodes)
        if len(L) < 2 or len(R) < 2:
            continue
        if np.linalg.norm(L[0, :2] - R[0, :2]) > np.linalg.norm(L[0, :2] - R[-1, :2]):
            R = R[::-1]
            ll.right_nodes = ll.right_nodes[::-1]
        C = (_resample(L, resample_n) + _resample(R, resample_n)) / 2.0
        seg = np.linalg.norm(np.diff(C[:, :2], axis=0), axis=1)
        ll.center = C
        ll.arc = np.r_[0.0, np.cumsum(seg)]
        ll.length = float(ll.arc[-1])


def build_topology(md: MapData) -> None:
    """境界 way の端点ノードの共有で後続/先行を決める (RoutingGraph 不要)。"""
    front: Dict[Tuple[str, str], List[str]] = {}
    for lid, ll in md.lanelets.items():
        if not ll.left_nodes or not ll.right_nodes:
            continue
        front.setdefault((ll.left_nodes[0], ll.right_nodes[0]), []).append(lid)
    for lid, ll in md.lanelets.items():
        if not ll.left_nodes or not ll.right_nodes:
            continue
        key = (ll.left_nodes[-1], ll.right_nodes[-1])
        for nxt in front.get(key, []):
            if nxt == lid:
                continue
            ll.succ.append(nxt)
            md.lanelets[nxt].pred.append(lid)


def lateral_adjacency(md: MapData) -> Dict[str, set]:
    """境界 linestring の共有で lanelet の横隣接を求める (build_topology の横版)。

    **A8 の判定には使わない。** 区間は複数 lanelet にまたがるので、端の lanelet が
    相手の別の端と隣接するだけで区間対が「隣接」になってしまう (実測で横 108 m 離れた
    対まで結んだ)。ここが出すのは幾何判定を照合するための QC で、幾何が隣接と言った
    のにトポロジが言わない対は地図側の異常 (重複 lanelet など) の候補になる。

    3 つの共有パターンをすべて受ける。地図の left/right の向きが一貫していないため:

        A.left == B.right   同方向の横隣接。実測 2,562 対
        A.right == B.right  同上。実測 71 対 (中点距離 2-4 m・長さほぼ同一)
        A.left == B.left    同上。実測 2 対

    対向車線も中央線 way を共有する (左側通行なので互いの right)。実測ではこれが
    same_r の 162 対で、方位差で振り分けないと対向車線が同一グループになる。
    方位差の分布に 30-150 度の中間帯が 1 対も無いので、この振り分けは曖昧さがない。
    """
    as_left: Dict[str, List[str]] = {}
    as_right: Dict[str, List[str]] = {}
    for lid, ll in md.lanelets.items():
        if not ll.left_way or not ll.right_way:
            continue
        as_left.setdefault(ll.left_way, []).append(lid)
        as_right.setdefault(ll.right_way, []).append(lid)

    def hdg(lid: str) -> Optional[float]:
        C = md.lanelets[lid].center
        if len(C) < 2:
            return None
        d = C[-1, :2] - C[0, :2]
        return float(math.atan2(d[1], d[0]))

    adj: Dict[str, set] = {}
    for wid in dict.fromkeys(list(as_left) + list(as_right)):
        cand: List[Tuple[str, str]] = []
        for a in as_left.get(wid, []):
            cand += [(a, b) for b in as_right.get(wid, [])]
        for grp in (as_left.get(wid, []), as_right.get(wid, [])):
            cand += [(grp[i], grp[j]) for i in range(len(grp)) for j in range(i + 1, len(grp))]
        for a, b in cand:
            if a == b:
                continue
            ha, hb = hdg(a), hdg(b)
            if ha is None or hb is None:
                continue
            if abs(((ha - hb + math.pi) % (2 * math.pi)) - math.pi) >= math.radians(30.0):
                continue        # 対向車線。中間帯は実測 0 対なので 30 度で十分
            adj.setdefault(a, set()).add(b)
            adj.setdefault(b, set()).add(a)
    return adj


# ---------------------------------------------------------------------------
# 判定量の算出
# ---------------------------------------------------------------------------
def collect_points(md: MapData, types: Iterable[str]) -> np.ndarray:
    types = set(types)
    out = []
    for wid, t in md.way_tags.items():
        if t.get("type") in types:
            P = _polyline(md.nodes, md.ways[wid])
            if len(P):
                out.append(P[:, :2])
    return np.vstack(out) if out else np.zeros((0, 2))


def collect_polygons(md: MapData, wtype: str) -> List[np.ndarray]:
    out = []
    for wid, t in md.way_tags.items():
        if t.get("type") == wtype:
            P = _polyline(md.nodes, md.ways[wid])
            if len(P) >= 3:
                out.append(P[:, :2])
    return out


def local_grade(C: np.ndarray, arc: np.ndarray, window: float) -> np.ndarray:
    """各点まわり ±window/2 の ele を弧長で線形回帰した傾き。"""
    n = len(arc)
    g = np.zeros(n)
    half = window / 2.0
    for i in range(n):
        m = np.abs(arc - arc[i]) <= half
        if m.sum() < 2:
            g[i] = 0.0
            continue
        s, e = arc[m], C[m, 2]
        s = s - s.mean()
        den = float((s * s).sum())
        g[i] = float((s * (e - e.mean())).sum() / den) if den > 1e-9 else 0.0
    return g


def local_radius(C: np.ndarray, arc: np.ndarray, span: float) -> np.ndarray:
    """3 点外接円半径。span [m] 離した前後点を使う (隣接点だと量子化ノイズを拾う)。"""
    n = len(arc)
    R = np.full(n, np.inf)
    for i in range(n):
        ia = int(np.searchsorted(arc, arc[i] - span))
        ib = int(np.searchsorted(arc, arc[i] + span)) - 1
        ia, ib = max(ia, 0), min(ib, n - 1)
        if ib - ia < 2 or ia == i or ib == i:
            continue
        a, b, c = C[ia, :2], C[i, :2], C[ib, :2]
        ab, bc, ca = (np.linalg.norm(b - a), np.linalg.norm(c - b), np.linalg.norm(c - a))
        area = abs(float(np.cross(b - a, c - a))) / 2.0
        R[i] = np.inf if area < 1e-9 else (ab * bc * ca) / (4.0 * area)
    return R


# ---------------------------------------------------------------------------
# 区間抽出
# ---------------------------------------------------------------------------
@dataclass
class Chain:
    lanelet_ids: List[str]
    C: np.ndarray          # (N,3) センターライン
    arc: np.ndarray        # (N,)  チェーン始点からの弧長
    ll_of_pt: List[str]    # 各点が属する lanelet


def build_chains(md: MapData, allowed: Iterable[str], step: float) -> List[Chain]:
    """A5 (分岐合流なし) を満たす向きで lanelet を数珠つなぎにし、step [m] で再サンプルする。

    出力は決定的でなければならない (`sections_sha256` が config_fingerprint の fatal 材料)。
    そのため **集合を反復しない**: 順序は呼び出し側が渡した allowed の順 (= osm の
    lanelet 出現順) で固定し、set は membership にしか使わない。
    ここを `for lid in set(...)` にすると str のハッシュ順、すなわち PYTHONHASHSEED に
    依存してチェーンの並びが変わり、同じ地図から実行ごとに違う section_id が出る。
    """
    order = list(dict.fromkeys(allowed))     # 重複を落として順序は保つ
    allowed_set = set(order)
    starts = [
        lid
        for lid in order
        if len(md.lanelets[lid].pred) != 1
        or md.lanelets[lid].pred[0] not in allowed_set
        or len(md.lanelets[md.lanelets[lid].pred[0]].succ) != 1
    ]
    seen: set = set()
    chains: List[Chain] = []
    for s in starts + order:  # 環状路も拾えるよう残りを掃く
        if s in seen:
            continue
        seq = []
        cur = s
        while cur in allowed_set and cur not in seen:
            seen.add(cur)
            seq.append(cur)
            nxt = md.lanelets[cur].succ
            if len(nxt) != 1 or nxt[0] not in allowed_set:
                break
            if len(md.lanelets[nxt[0]].pred) != 1:
                break
            cur = nxt[0]
        if not seq:
            continue
        pts, owner = [], []
        for lid in seq:
            C = md.lanelets[lid].center
            if len(C) < 2:
                continue
            take = C[1:] if pts else C
            pts.append(take)
            owner.extend([lid] * len(take))
        if not pts:
            continue
        P = np.vstack(pts)
        seg = np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1)
        arc = np.r_[0.0, np.cumsum(seg)]
        if arc[-1] < step:
            continue
        s_new = np.arange(0.0, arc[-1] + 1e-9, step)
        C_new = np.column_stack([np.interp(s_new, arc, P[:, i]) for i in range(3)])
        idx = np.clip(np.searchsorted(arc, s_new), 0, len(owner) - 1)
        chains.append(Chain(seq, C_new, s_new, [owner[i] for i in idx]))
    return chains


@dataclass
class Section:
    section_id: str
    chain_index: int
    lanelet_ids: List[str]
    s_start: float
    s_end: float
    length: float
    polyline: np.ndarray
    heading: float
    grade: float
    radius_min: float
    clearance: float
    deg_clearance: float
    speed_limit: Optional[float]
    paired_with: Optional[str] = None
    parallel_group: Optional[str] = None    # A8: 同じ場所の等価クラス
    parallel_members: List[str] = field(default_factory=list)


def extract_sections(md: MapData, cfg: dict) -> Tuple[List[Section], dict]:
    stats: dict = {}

    # --- A1 / A5 / A7: lanelet 単位で先に落とす -----------------------------
    allowed = []
    for lid, ll in md.lanelets.items():
        if ll.subtype != "road" or ll.length <= 0.0:
            continue
        if ll.tags.get("turn_direction") is not None:
            continue
        if ll.tags.get("intersection_area") is not None:
            continue
        sl = ll.speed_limit
        if sl is None or sl < cfg["min_speed_limit"]:
            continue
        allowed.append(lid)
    stats["lanelets_after_a1a5a7"] = len(allowed)

    # 分岐合流のある lanelet はチェーンの切れ目になるだけなので除外はしない
    chains = build_chains(md, allowed, cfg["sample_step"])
    stats["chains"] = len(chains)

    stop_nn = _NN(collect_points(md, cfg["stop_feature_types"]))
    deg_polys = collect_polygons(md, DEGENERATE_TYPE)
    deg_nn = _NN(np.vstack(deg_polys) if deg_polys else np.zeros((0, 2)))

    sections: List[Section] = []
    total_admissible = 0.0
    for ci, ch in enumerate(chains):
        n = len(ch.arc)
        if n < 2:
            continue
        grade = local_grade(ch.C, ch.arc, cfg["grade_window"])
        radius = local_radius(ch.C, ch.arc, cfg["curv_span"])
        clear = stop_nn.dist(ch.C[:, :2])
        dclr = deg_nn.dist(ch.C[:, :2])
        inside = np.zeros(n, dtype=bool)
        if cfg["use_a6"]:
            for poly in deg_polys:
                inside |= _point_in_poly(ch.C[:, :2], poly)

        ok = (
            (np.abs(grade) <= cfg["max_grade"])          # A2
            & (radius >= cfg["min_radius"])              # A3
            & (clear >= cfg["min_clearance"])            # A4
        )
        if cfg["use_a6"]:
            ok &= ~inside                                 # A6 ポリゴン内部
            ok &= dclr >= cfg["min_deg_clearance"]        # A6 離隔
        # ルート限定 (走った場所だけに絞るマスク) はここに入っていたが廃止した。
        # A9 のグルーピングの前に AND されるとマスクの縁が区間を切ってしまい、
        # 「走った道だけ残す」は Stage B のほうが厳密にやる。冒頭の docstring 参照。

        total_admissible += float(ok.sum()) * cfg["sample_step"]

        # A9: 連続する ok の並びを区間にする
        i = 0
        while i < n:
            if not ok[i]:
                i += 1
                continue
            j = i
            while j + 1 < n and ok[j + 1]:
                j += 1
            length = float(ch.arc[j] - ch.arc[i])
            if length >= cfg["min_length"]:
                sl = ch.C[i : j + 1]
                d = sl[-1, :2] - sl[0, :2]
                lids = sorted(set(ch.ll_of_pt[i : j + 1]), key=ch.ll_of_pt.index)
                sections.append(
                    Section(
                        section_id="",
                        chain_index=ci,
                        lanelet_ids=lids,
                        s_start=float(ch.arc[i]),
                        s_end=float(ch.arc[j]),
                        length=length,
                        polyline=sl,
                        heading=float(math.atan2(d[1], d[0])),
                        grade=float(np.mean(grade[i : j + 1])),
                        radius_min=float(np.min(radius[i : j + 1])),
                        clearance=float(np.min(clear[i : j + 1])),
                        deg_clearance=float(np.min(dclr[i : j + 1])),
                        speed_limit=md.lanelets[lids[0]].speed_limit if lids else None,
                    )
                )
            i = j + 1

    # 長さ降順。**同長のタイブレークを必ず置く** — 置かないと 215 m の 2 本、135 m の 2 本、
    # 115 m の 2 本のように長さの等しい組でラベルが入れ替わり、幾何が同じでも
    # section_id と sections_sha256 が実行ごとに変わる (実装 #1b で実際に踏んだ)。
    # タイブレークはチェーンの並びに依存させず、区間そのものから決まる量にする。
    sections.sort(key=lambda s: (-s.length, s.lanelet_ids[0] if s.lanelet_ids else "",
                                 round(s.s_start, 6), round(s.heading, 9)))
    for k, s in enumerate(sections, 1):
        s.section_id = f"sf_{k:03d}"
    stats["admissible_length_before_a9"] = total_admissible
    stats["sections"] = len(sections)
    stats["total_length"] = sum(s.length for s in sections)
    return sections, stats


def _polyline_key(poly) -> str:
    """幾何の正規形。yaml の書式 (小数第 3 位) に合わせて丸めてから並べる。

    yaml から読んだ区間と、いま計算した区間を突き合わせるための鍵。
    書式を超える桁を鍵に入れると、書いて読み直すだけで不一致になる。
    """
    return ";".join(f"{float(x):.3f},{float(y):.3f}" for x, y, *_ in poly)


def apply_stable_ids(sections: List[Section], reference: Path) -> dict:
    """既存 yaml と幾何が一致する区間には、その `section_id` を引き継がせる。

    区間の並び順を決定的にしても、同長の組のラベルは「どちらを先にするか」という
    任意の約束で決まる。確定済みの `sf_measurement_sections.yaml` のラベルは
    レポート本文・台帳・`sections_sha256` から参照されているので、候補を作り直すたびに
    付け替わっては困る。幾何で突き合わせて引き継ぐのが唯一の安全な方法。

    参照に無い区間 (Stage B で棄却されたものを含む) には、空いている最小の番号を
    長さ降順で振る。戻り値は表示用の内訳。
    """
    import yaml  # noqa: PLC0415

    doc = yaml.safe_load(reference.read_text(encoding="utf-8")) or {}
    ref = {}
    for e in doc.get("sections") or []:
        ref[_polyline_key(e["polyline"])] = str(e["section_id"])

    taken = set()
    carried, fresh = [], []
    for s in sections:
        sid = ref.get(_polyline_key(s.polyline))
        if sid is not None and sid not in taken:
            s.section_id = sid
            taken.add(sid)
            carried.append(sid)
        else:
            s.section_id = ""
    n = 1
    for s in sections:
        if s.section_id:
            continue
        while f"sf_{n:03d}" in taken:
            n += 1
        s.section_id = f"sf_{n:03d}"
        taken.add(s.section_id)
        fresh.append(s.section_id)
    return dict(reference=str(reference), n_reference=len(ref),
                carried=carried, fresh=fresh)


def project_onto(P: np.ndarray, Q: np.ndarray) -> Tuple[np.ndarray, np.ndarray, float]:
    """Q の各点を折れ線 P に投影し (弧長 s, 符号付き横距離, P の全長) を返す。

    `sfagg.sections` の窓確定と同じ投影だが、あちらは pose 列を扱うので端の
    クランプ処理まで持っている。ここは区間ポリラインどうしを比べるだけなので
    最近傍セグメントを取る簡易版で足りる (5 m 刻みの頂点しか無い)。
    """
    A, B = P[:-1, :2], P[1:, :2]
    d = B - A
    seg2 = np.maximum(np.einsum("ij,ij->i", d, d), 1e-12)
    cum = np.r_[0.0, np.cumsum(np.sqrt(seg2))]
    rel = Q[:, None, :2] - A[None, :, :]
    t = np.clip(np.einsum("kij,ij->ki", rel, d) / seg2, 0.0, 1.0)
    foot = A[None, :, :] + t[:, :, None] * d[None, :, :]
    dist = np.linalg.norm(Q[:, None, :2] - foot, axis=2)
    k = np.argmin(dist, axis=1)
    r = np.arange(len(Q))
    cross = d[k, 0] * rel[r, k, 1] - d[k, 1] * rel[r, k, 0]
    return (cum[k] + t[r, k] * np.sqrt(seg2[k]),
            np.copysign(dist[r, k], cross),
            float(cum[-1]))


def _sym_overlap(a: "Section", b: "Section", cfg: dict) -> float:
    """2 区間の弧長方向の重なり率。**両向きの min を取る** のが要点。

    片方向だと「長い区間の中に短い区間が丸ごと入っている」を 1.000 と答えてしまい、
    同じ隣接車線に縦に並んだ 2 区間を同じ場所として繋いでしまう (pg_003 で実際に踏んだ)。
    """
    s_ab, _, len_a = project_onto(a.polyline, b.polyline)
    s_ba, _, len_b = project_onto(b.polyline, a.polyline)
    eps = cfg["sample_step"] * 0.1
    return min(float(np.mean((s_ab > eps) & (s_ab < len_a - eps))),
               float(np.mean((s_ba > eps) & (s_ba < len_b - eps))))


@dataclass
class ParallelPair:
    """A8 の区間対 1 組。`--report-parallel` の表と QC 照合に使う。"""
    a: str
    b: str
    dheading_deg: float
    overlap: float          # 両向きの重なり率の min
    lat_m: float            # 横距離の中央値 (絶対値)
    adjacent: bool          # 幾何判定 (これが A8 の判定)
    topo: bool              # 境界 way の共有 (QC。判定には使わない)


def group_parallel(sections: List[Section], cfg: dict,
                   adj: Optional[Dict[str, set]] = None
                   ) -> Tuple[List[ParallelPair], List[List[int]], List[str]]:
    """A8: 同じ場所の並行車線を等価クラスにまとめ、`parallel_group` を付ける。

    直接隣接 (横距離が車線幅 1 本ぶん) の対だけを検出し、2 車線離れは推移閉包に
    任せる。閾値を 2 車線ぶんまで広げると、実測では 15/39/61/108 m 離れた対まで
    拾ってグループが崩れた。

    グループ id は決定的でなければならない (`file_sha256` の材料)。`sections` は
    呼び出し前に長さ降順・タイブレーク付きで並んでいるので、**グループ内の最小
    インデックス順**に採番すれば並びだけから決まる。set を反復しない。

    戻り値は (対の一覧, グループ(インデックス列)の一覧, 警告).
    """
    n = len(sections)
    max_dh = math.radians(cfg["parallel_max_dheading"])
    pairs: List[ParallelPair] = []
    linked: List[Tuple[int, int]] = []
    for i in range(n):
        for j in range(i + 1, n):
            a, b = sections[i], sections[j]
            dh = abs(((a.heading - b.heading + math.pi) % (2 * math.pi)) - math.pi)
            topo = bool(adj) and any(
                y in adj.get(x, ()) for x in a.lanelet_ids for y in b.lanelet_ids)
            if dh >= max_dh and not topo:
                continue
            _, l_ab, _ = project_onto(a.polyline, b.polyline)
            ov = _sym_overlap(a, b, cfg)
            lat = float(np.median(np.abs(l_ab)))
            hit = (dh < max_dh and ov >= cfg["parallel_min_overlap"]
                   and lat <= cfg["parallel_max_lat"])
            if hit or topo:
                pairs.append(ParallelPair(a.section_id, b.section_id, math.degrees(dh),
                                          ov, lat, hit, topo))
            if hit:
                linked.append((i, j))

    parent = list(range(n))

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for i, j in linked:
        ri, rj = find(i), find(j)
        if ri != rj:
            parent[max(ri, rj)] = min(ri, rj)

    members: Dict[int, List[int]] = {}
    for i in range(n):
        members.setdefault(find(i), []).append(i)
    groups = [members[k] for k in sorted(members)]

    warns: List[str] = []
    for gi, g in enumerate(groups, 1):
        gid = f"pg_{gi:03d}"
        ids = [sections[i].section_id for i in g]
        for i in g:
            sections[i].parallel_group = gid
            sections[i].parallel_members = list(ids)
        if len(g) < 3:
            continue
        # 推移閉包は鎖状に伸びうる。**代表との重なりを見るだけでは足りない**:
        # 長い区間 1 本の中に、隣接車線側の別々の区間が縦に 2 つ入ると、両方とも
        # 代表と (片方向では) 完全に重なるので素通りする。実測 pg_003 の
        # sf_011 / sf_058 がこれで、どちらも代表 sf_003 から横 -3.6 m、つまり
        # 同じ隣接車線の別の縦位置にある。グループ内の**全対**を対称な重なり率で
        # 見ないと検出できない。
        for x in range(len(g)):
            for y in range(x + 1, len(g)):
                i, j = g[x], g[y]
                ov = _sym_overlap(sections[i], sections[j], cfg)
                if ov < cfg["parallel_min_overlap"]:
                    warns.append(
                        f"{gid}: {sections[i].section_id} と {sections[j].section_id} は "
                        f"重なり {ov:.3f} (< {cfg['parallel_min_overlap']:.2f}) しかない。"
                        f"別の場所が鎖状に繋がった疑い — グループを人が確認すること")
    return pairs, groups, warns


def pair_opposite(sections: List[Section], lateral: float = 25.0) -> None:
    """A10: 中心が近く進行方向が反対の区間を双方向の対として結ぶ。"""
    mids = np.array([s.polyline[len(s.polyline) // 2, :2] for s in sections]) if sections else np.zeros((0, 2))
    for i, a in enumerate(sections):
        if a.paired_with is not None:
            continue
        best, bestd = None, lateral
        for j, b in enumerate(sections):
            if i == j or b.paired_with is not None:
                continue
            dh = abs(((a.heading - b.heading + math.pi) % (2 * math.pi)) - math.pi)
            if dh < math.pi * 5 / 6:  # 150 deg 以上開いていれば逆向きとみなす
                continue
            d = float(np.linalg.norm(mids[i] - mids[j]))
            if d < bestd:
                best, bestd = j, d
        if best is not None:
            a.paired_with = sections[best].section_id
            sections[best].paired_with = a.section_id


# ---------------------------------------------------------------------------
# 出力
# ---------------------------------------------------------------------------
def write_yaml(path: Path, md: MapData, cfg: dict, sections: List[Section],
               map_path: Path, stats: dict) -> None:
    sha = hashlib.sha256(map_path.read_bytes()).hexdigest()
    L = [
        "# 車速 SF 測定区間の定義 (Stage A: LL2 のみで決まる必要条件)",
        "# Stage B (走行ログによる採点) は score_sf_measurement_sections.py で付与する。",
        "meta:",
        f"  map_file: {map_path.name}",
        f"  map_version: '{md.map_version}'",
        f"  map_sha256: {sha}",
        "  frame: local  # node の local_x/local_y/ele。PCD・sf_map.csv と同一座標系",
        "  stage: A",
    ]
    # 区間ごとの緯度経度 bbox。`pull-filtered-rosbag` の絞り込み (--geo-bbox) 用で、
    # **観測量には一切使わない**。`Section.geometry_key()` の材料は
    # section_id / length_m / heading_rad / polyline だけなので、ここを足しても
    # `sections_geometry_sha256` (fatal) は動かない。
    to_ll, resid = local_to_wgs84(md)
    if to_ll is not None:
        L += [
            "  geo_frame: WGS84  # 区間ごとの geo_bbox の座標系 (ダウンロードの絞り込み用)",
            f"  geo_fit_residual_m: {resid:.3f}  # local -> WGS84 の 1 次当てはめ残差",
        ]
    L += ["  criteria:"]
    for k, v in sorted(cfg.items()):
        if isinstance(v, bool):
            v = str(v).lower()
        elif isinstance(v, (tuple, list)):
            v = "[" + ", ".join(str(x) for x in v) + "]"
        L.append(f"    {k}: {v}")
    L += [
        f"  n_sections: {len(sections)}",
        f"  total_length_m: {stats['total_length']:.1f}",
        f"  admissible_length_before_min_length_m: {stats['admissible_length_before_a9']:.1f}",
        "sections:",
    ]
    for s in sections:
        L += [
            f"  - section_id: {s.section_id}",
            f"    lanelet_ids: [{', '.join(s.lanelet_ids)}]",
            f"    heading_rad: {s.heading:.4f}",
            f"    s_start_m: {s.s_start:.1f}",
            f"    s_end_m: {s.s_end:.1f}",
            f"    length_m: {s.length:.1f}",
            "    stage_a:",
            f"      grade: {s.grade:.5f}",
            f"      curvature_radius_min_m: {s.radius_min:.1f}",
            f"      stop_feature_clearance_m: {s.clearance:.1f}",
            f"      degenerate_area_clearance_m: {s.deg_clearance:.1f}",
            f"      speed_limit_kmh: {s.speed_limit if s.speed_limit is not None else 'null'}",
            f"    paired_with: {s.paired_with or 'null'}",
            f"    parallel_group: {s.parallel_group or 'null'}",
            "    parallel_members: [" + ", ".join(s.parallel_members) + "]",
        ]
        bbox = geo_bbox_of(s.polyline, to_ll)
        if bbox is not None:
            L.append("    geo_bbox: ["
                     + ", ".join(f"{v:.7f}" for v in bbox)
                     + "]  # left, bottom, right, top (lon/lat)")
        L += ["    polyline:"]
        L += [f"      - [{p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}]" for p in s.polyline]
    path.write_text("\n".join(L) + "\n", encoding="utf-8")


def write_csv(path: Path, sections: List[Section]) -> None:
    rows = ["section_id,lanelet_ids,heading_rad,s_start_m,s_end_m,length_m,"
            "grade,curvature_radius_min_m,stop_clearance_m,degenerate_clearance_m,"
            "speed_limit_kmh,x_start,y_start,x_end,y_end,paired_with,"
            "parallel_group,parallel_members"]
    for s in sections:
        rows.append(
            f"{s.section_id},{'|'.join(s.lanelet_ids)},{s.heading:.4f},{s.s_start:.1f},"
            f"{s.s_end:.1f},{s.length:.1f},{s.grade:.5f},{s.radius_min:.1f},"
            f"{s.clearance:.1f},{s.deg_clearance:.1f},"
            f"{s.speed_limit if s.speed_limit is not None else ''},"
            f"{s.polyline[0,0]:.3f},{s.polyline[0,1]:.3f},"
            f"{s.polyline[-1,0]:.3f},{s.polyline[-1,1]:.3f},{s.paired_with or ''},"
            f"{s.parallel_group or ''},{'|'.join(s.parallel_members)}"
        )
    path.write_text("\n".join(rows) + "\n", encoding="utf-8")


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def validate_against_cells(md: MapData, csv_path: Path) -> None:
    """地図の勾配が実測 pitch を予測できているかで、座標系と勾配計算を検算する。

    物理的には pitch = -atan(grade) + (IMU 取付けバイアス) なので、
    回帰の傾きが -1 付近に出れば座標系・勾配計算・セル紐付けがすべて正しい。
    切片はそのまま IMU の取付けピッチバイアスになる。
    """
    import csv as _csv

    rows = list(_csv.DictReader(csv_path.open(encoding="utf-8")))
    Q = np.array([[float(r["x"]), float(r["y"])] for r in rows])
    pitch = np.array([float(r["pitch"]) for r in rows])

    roads = [ll for ll in md.lanelets.values() if ll.subtype == "road" and len(ll.center) >= 2]
    A = np.array([ll.center[0, :2] for ll in roads])
    B = np.array([ll.center[-1, :2] for ll in roads])
    grade = np.array([(ll.center[-1, 2] - ll.center[0, 2]) / max(ll.length, 1e-9) for ll in roads])
    best = np.full(len(Q), -1)
    bestd = np.full(len(Q), np.inf)
    for j in range(len(roads)):
        a = A[j]
        d = B[j] - a
        L2 = float(d @ d)
        if L2 < 1e-9:
            continue
        t = np.clip(((Q - a) @ d) / L2, 0.0, 1.0)
        proj = a + t[:, None] * d
        dist = np.hypot(*(Q - proj).T)
        m = dist < bestd
        bestd[m], best[m] = dist[m], j
    g = grade[best]
    slope, intercept = np.polyfit(g, pitch, 1)
    resid = pitch - (slope * g + intercept)
    print("\n=== 検算: 地図勾配 vs 実測 pitch ===")
    print(f"  セル {len(Q)} 個を最寄り road lanelet に紐付け (中央値 {np.median(bestd):.1f} m)")
    print(f"  corr(grade, pitch) = {np.corrcoef(g, pitch)[0,1]:+.3f}   (期待: -0.83 付近)")
    print(f"  pitch = {slope:.3f} * grade + {intercept:+.5f} rad   "
          f"(傾きは物理的に -1 付近、切片 {math.degrees(intercept):+.2f} deg が IMU 取付けバイアス)")
    print(f"  残差 std {resid.std():.4f} rad")
    if abs(slope + 1.0) > 0.25 or np.corrcoef(g, pitch)[0, 1] > -0.6:
        print("  !! 期待から外れています。座標系か勾配計算を疑ってください")


def main() -> None:
    p = argparse.ArgumentParser(
        description="LL2 地図から車速 SF 測定区間を抽出する (Stage A)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("map", type=Path, help="lanelet2_map.osm")
    p.add_argument("-o", "--output", type=Path, default=Path("sf_measurement_sections.yaml"))
    p.add_argument("--max-grade", type=float, default=DEFAULTS["max_grade"], help="A2 [-]")
    p.add_argument("--min-radius", type=float, default=DEFAULTS["min_radius"], help="A3 [m]")
    p.add_argument("--min-clearance", type=float, default=DEFAULTS["min_clearance"], help="A4 [m]")
    p.add_argument("--min-deg-clearance", type=float, default=DEFAULTS["min_deg_clearance"], help="A6 [m]")
    p.add_argument("--min-speed-limit", type=float, default=DEFAULTS["min_speed_limit"], help="A7 [km/h]")
    p.add_argument("--min-length", type=float, default=DEFAULTS["min_length"], help="A9 [m]")
    p.add_argument("--sample-step", type=float, default=DEFAULTS["sample_step"], help="判定の刻み [m]")
    p.add_argument("--grade-window", type=float, default=DEFAULTS["grade_window"], help="勾配の窓長 [m]")
    p.add_argument("--curv-span", type=float, default=DEFAULTS["curv_span"], help="曲率の 3 点間隔 [m]")
    p.add_argument("--stop-feature-types", default=",".join(STOP_FEATURE_TYPES),
                   help="A4 の対象 way type。地物を足すときは必ず --sweep で "
                        "『長さの代償に見合う改善があるか』を確認すること "
                        "(intersection_area / pedestrian_marking は効果ゼロで長さだけ削れる)")
    p.add_argument("--no-a6", action="store_true", help="A6 (degenerate_area 除外) を無効化。検証用")
    p.add_argument("--stable-ids", type=Path, default=None, metavar="YAML",
                   help="既存の sections.yaml と幾何が一致する区間の section_id を引き継ぐ。"
                        "確定区間のラベルを固定したまま候補を作り直すときに使う")
    p.add_argument("--parallel-max-lat", type=float, default=DEFAULTS["parallel_max_lat"],
                   help="A8 直接隣接とみなす横距離 [m]")
    p.add_argument("--parallel-min-overlap", type=float,
                   default=DEFAULTS["parallel_min_overlap"], help="A8 弧長方向の重なり率 [-]")
    p.add_argument("--parallel-max-dheading", type=float,
                   default=DEFAULTS["parallel_max_dheading"], help="A8 方位差 [deg]")
    p.add_argument("--report-parallel", action="store_true",
                   help="A8 の区間対と等価クラスの内訳を表で出す。トポロジ判定 "
                        "(境界 way の共有) との食い違いもここに出る")
    p.add_argument("--sweep", action="store_true", help="閾値スイープ表だけ出して終了")
    p.add_argument("--validate", type=Path, default=None,
                   help="x, y, pitch を持つセル CSV (sf_route_cells.py の出力、または "
                        "sf_map.csv)。地図勾配と実測 pitch の回帰で座標系と勾配計算を "
                        "検算する。**新しい地図では必ず回すこと**")
    args = p.parse_args()

    if not args.map.exists():
        sys.exit(f"error: 地図が見つかりません: {args.map}")

    print(f"地図を読み込み中: {args.map}")
    md = parse_osm(args.map)
    build_centerlines(md)
    build_topology(md)

    road = [ll for ll in md.lanelets.values() if ll.subtype == "road"]
    print(f"  node {len(md.nodes):,} / way {len(md.ways):,} / relation {md.n_relations:,} "
          f"/ lanelet {len(md.lanelets):,}")
    print(f"  road lanelet {len(road):,} 本 / 総延長 {sum(l.length for l in road):,.0f} m "
          f"/ 長さ中央値 {np.median([l.length for l in road]):.1f} m")
    print(f"  map_version {md.map_version}")

    if args.validate is not None:
        validate_against_cells(md, args.validate)

    def cfg_of(**over) -> dict:
        c = dict(
            max_grade=args.max_grade,
            min_radius=args.min_radius,
            min_clearance=args.min_clearance,
            min_deg_clearance=args.min_deg_clearance,
            use_a6=not args.no_a6,
            min_speed_limit=args.min_speed_limit,
            min_length=args.min_length,
            sample_step=args.sample_step,
            grade_window=args.grade_window,
            curv_span=args.curv_span,
            stop_feature_types=tuple(args.stop_feature_types.split(",")),
            parallel_max_lat=args.parallel_max_lat,
            parallel_min_overlap=args.parallel_min_overlap,
            parallel_max_dheading=args.parallel_max_dheading,
        )
        c.update(over)
        return c

    if args.sweep:
        print("\n=== 閾値スイープ (A4 クリアランス × A9 最小区間長 × A2 勾配) ===")
        print(f"{'勾配':>6} {'クリアランス':>12} {'最小長':>8} {'区間数':>6} {'合計長m':>9} "
              f"{'最長m':>8} {'A9前m':>9}")
        for g in (0.005, 0.010):
            for cl in (0.0, 30.0, 50.0, 80.0):
                for ml in (0.0, 100.0):
                    secs, st = extract_sections(
                        md, cfg_of(max_grade=g, min_clearance=cl, min_length=ml)
                    )
                    longest = max((s.length for s in secs), default=0.0)
                    print(f"{g*100:5.1f}% {cl:11.0f}m {ml:7.0f}m {len(secs):6d} "
                          f"{st['total_length']:9.0f} {longest:8.0f} "
                          f"{st['admissible_length_before_a9']:9.0f}")
        return

    cfg = cfg_of()
    sections, stats = extract_sections(md, cfg)
    if args.stable_ids is not None:
        if not args.stable_ids.exists():
            sys.exit(f"error: --stable-ids のファイルが見つかりません: {args.stable_ids}")
        info = apply_stable_ids(sections, args.stable_ids)
        print(f"  section_id を引き継ぎ: {args.stable_ids.name} の {info['n_reference']} 区間中 "
              f"{len(info['carried'])} 件が一致 -> {','.join(sorted(info['carried']))}")
        if info["fresh"]:
            print(f"    参照に無い区間に新規採番: {','.join(info['fresh'])}")
    # A8 は section_id が確定してから (parallel_members が id を持つため)。
    # A10 (pair_opposite) より前に置く: 並行車線がある場所では対向のどの車線と
    # 組むかが任意になるので、将来ペアリングをグループ単位に直すときの足場になる。
    adj = lateral_adjacency(md)
    par_pairs, par_groups, par_warns = group_parallel(sections, cfg, adj)
    pair_opposite(sections)

    print(f"\n=== 抽出結果 ===")
    print(f"  A1/A5/A7 通過 lanelet     : {stats['lanelets_after_a1a5a7']:,} 本")
    print(f"  チェーン                  : {stats['chains']:,} 本")
    print(f"  A2-A6 通過 (A9 適用前)    : {stats['admissible_length_before_a9']:,.0f} m")
    print(f"  A9 (>= {cfg['min_length']:.0f} m) 適用後  : {stats['sections']} 区間 / "
          f"{stats['total_length']:,.0f} m")
    n_paired = sum(1 for s in sections if s.paired_with)
    print(f"  双方向の対                : {n_paired // 2} 組")
    multi = [g for g in par_groups if len(g) > 1]
    hi = sum(max(sections[i].length for i in g) for g in par_groups)
    lo = sum(min(sections[i].length for i in g) for g in par_groups)
    tot = stats["total_length"]
    print(f"  A8 等価クラス             : {len(par_groups)} グループ "
          f"(2 本以上 {len(multi)} 組 / 最大 {max((len(g) for g in par_groups), default=0)} 本)")
    # グループ内でも被覆は部分的なので、1 グループ 1 区間に潰したときの長さは
    # 一意に決まらない。どの車線を走ったかは Stage B が決めるので、Stage A では
    # 上限 (最長メンバ) と下限 (最短メンバ) の幅として出す。片方だけ出すと
    # §6.4 が指摘した「総延長の水増し」を別の形で繰り返す。
    print(f"    1 グループ 1 区間の長さ : {lo:,.0f} - {hi:,.0f} m "
          f"(区間の総延長 {tot:,.0f} m の "
          f"{100 * lo / tot if tot else 0:.0f}-{100 * hi / tot if tot else 0:.0f}%)。"
          f"実際の値は走った車線で決まるので Stage B が確定させる")
    disagree = [q for q in par_pairs if q.adjacent != q.topo]
    print(f"    幾何とトポロジの不一致  : {len(disagree)} 対"
          f"{' (--report-parallel で内訳)' if disagree and not args.report_parallel else ''}")
    for w in par_warns:
        print(f"    !! {w}")

    if args.report_parallel:
        print(f"\n=== A8 区間対 (幾何: 方位差 < {cfg['parallel_max_dheading']:.0f} 度 かつ "
              f"重なり >= {cfg['parallel_min_overlap']:.2f} かつ "
              f"横 <= {cfg['parallel_max_lat']:.1f} m) ===")
        print("  トポロジ列は境界 way の共有。判定には使わない (区間が複数 lanelet に "
              "またがるため遠い対まで結ぶ)")
        print(f"\n{'A':>8} {'B':>8} {'方位差°':>8} {'重なり':>7} {'横m':>7}  幾何 トポロジ")
        for q in sorted(par_pairs, key=lambda q: (-q.overlap, q.lat_m)):
            print(f"{q.a:>8} {q.b:>8} {q.dheading_deg:8.2f} {q.overlap:7.3f} {q.lat_m:7.2f}  "
                  f"{'  ○' if q.adjacent else '  ×'}   {'  ○' if q.topo else '  ×'}")
        print(f"\n=== A8 等価クラス (2 本以上) ===")
        for g in sorted(multi, key=len, reverse=True):
            gid = sections[g[0]].parallel_group
            print(f"  {gid}: " + " ".join(
                f"{sections[i].section_id}({sections[i].length:.0f}m)" for i in g))
    if sections:
        print(f"\n{'id':>8} {'長さm':>7} {'勾配%':>7} {'Rmin m':>9} {'停止地物m':>10} "
              f"{'縮退域m':>9} {'制限':>5} {'対':>8}  lanelets")
        for s in sections[:25]:
            print(f"{s.section_id:>8} {s.length:7.0f} {s.grade*100:7.3f} "
                  f"{min(s.radius_min, 99999):9.0f} {s.clearance:10.0f} "
                  f"{min(s.deg_clearance, 99999):9.0f} "
                  f"{(s.speed_limit or 0):5.0f} {s.paired_with or '-':>8}  "
                  f"{','.join(s.lanelet_ids[:4])}{'...' if len(s.lanelet_ids) > 4 else ''}")
        if len(sections) > 25:
            print(f"  ... 他 {len(sections)-25} 区間")

    write_yaml(args.output, md, cfg, sections, args.map, stats)
    csv_path = args.output.with_suffix(".csv")
    write_csv(csv_path, sections)
    print(f"\n出力: {args.output}\n      {csv_path}")


if __name__ == "__main__":
    main()
