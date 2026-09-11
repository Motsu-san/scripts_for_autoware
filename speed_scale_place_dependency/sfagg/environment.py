#!/usr/bin/env python3
"""sfagg.environment — LL2 の degenerate_area から environment_id を判定する (実装 #1b)。

設計: speed_scale_estimator_offline_aggregation.md
      §「debug 出力への依存をどこまで外せるか」 / V5b

`/localization/environment_adaptor/debug/environment_id` は debug 出力なので恒久的な
依存にしない。ノード側の判定は

    EnvironmentClassifier::classify()
    (autoware_universe/localization/autoware_environment_adaptor/src/environment_classifier.cpp:68-100)

が `degenerate_area` ポリゴンに対して `boost::geometry::within` を掛けるだけの
**2D 点-多角形判定** で、ヒステリシスもバッファも状態も持たない。したがって
LL2 と pose だけでオフラインに完全再現できる。副次効果として
`environment_adaptor` が起動していない bag でも env 判定が働く (V8⑤)。

ノードの実装に合わせてある点 (ここがズレると V5b が落ちる):

  * `polygonLayer` に載るのは **`area=yes` の way だけ**。`type=degenerate_area` でも
    `area=yes` が無ければ LineString になり、判定に一切効かない
    (lanelet2_io/src/OsmHandlerLoad.cpp:114-119)
  * 座標は node の **`local_x` / `local_y`**。map_loader が LOCAL 投影のとき
    pointLayer の x/y をこのタグで上書きする
    (autoware_map_loader/src/lanelet2_map_loader/lanelet2_map_loader_node.cpp:183-190)。
    `extract_sf_measurement_sections.py` / `sf_map.csv` / PCD と同じ座標系
  * `boost::geometry::within` は **開集合**。境界上の点は「内側ではない」ので
    `default_environment_id` に落ちる。ここは crossing number の前に明示的に判定する
  * 最初に当たったポリゴンで打ち切り。`subtype` -> `environment_id` は
    `environment_adaptor.param.yaml` の `area_subtype_<subtype>.environment_id`
  * 領域の `longitudinal_scale_factor` タグが無ければ `default_longitudinal_scale_factor`

`area_type` (`"degenerate_area"`) だけは ROS パラメータではなく C++ の定数
(`environment_classifier.cpp:36` の `kAreaType`)。param.yaml からは読めない。

CLI:
    python3 -m sfagg.environment <map.osm>                     # 領域一覧
    python3 -m sfagg.environment <map.osm> --classify X Y      # 1 点を判定
    python3 -m sfagg.environment <map.osm> --verify <bag>      # V5b: 記録トピックとの一致
    python3 -m sfagg.environment <map.osm> --param-yaml <environment_adaptor.param.yaml>
    python3 -m sfagg.environment <map.osm> --sections <sf_measurement_sections.yaml>
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Mapping, Optional, Sequence

import numpy as np

# ---------------------------------------------------------------------------
# 既定値
# ---------------------------------------------------------------------------
# environment_classifier.cpp:36 の kAreaType。ROS パラメータではない。
DEFAULT_AREA_TYPE = "degenerate_area"

# environment_adaptor.param.yaml の area_subtype_* と同じ値。
# 食い違うとオフライン判定が実機と乖離するので config.py が両者を突合する
# (設計 §「構成の同一性チェック」: meta.environment は fatal 材料)。
DEFAULT_SUBTYPE_TO_ENVIRONMENT_ID: dict[str, int] = {
    "uniform_road": 1,
    "feature_poor_road": 2,
}

# lanelet2 の Attribute::asBool が真と見なす綴り。
_TRUE_WORDS = frozenset({"yes", "true", "1"})


class EnvironmentError_(RuntimeError):
    """LL2 の読み出し・env 判定の失敗。"""


# ---------------------------------------------------------------------------
# パラメータ
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class EnvParam:
    """`EnvironmentClassifier::Param` のオフライン版 + 集計側のゲート定義。

    `allowed_environment_ids` だけはノードの classifier ではなく
    speed_scale_estimator 側のゲート (`DegenerateEnvironment`) の材料で、
    sections.yaml の `meta.environment` から来る。
    """

    area_type: str = DEFAULT_AREA_TYPE
    default_environment_id: int = 0
    default_longitudinal_scale_factor: float = 1.0
    map_longitudinal_scale_factor_attribute: str = "longitudinal_scale_factor"
    subtype_to_environment_id: Mapping[str, int] = field(
        default_factory=lambda: dict(DEFAULT_SUBTYPE_TO_ENVIRONMENT_ID))
    allowed_environment_ids: tuple[int, ...] = (0,)

    def environment_id_for(self, subtype: str) -> int:
        """`get_environment_id_for_subtype()` と同じ。未知の subtype は既定 id。"""
        return int(self.subtype_to_environment_id.get(subtype, self.default_environment_id))

    # -- 入出力 -------------------------------------------------------------
    @classmethod
    def from_ros_param_yaml(cls, path: Path, **overrides) -> "EnvParam":
        """`environment_adaptor.param.yaml` から読む。

        ノードは `list_parameters` を舐めて `area_subtype_<name>.environment_id` を
        拾う (`environment_adaptor.cpp:84-99`) ので、同じ形だけを拾う。
        `area_type` は ROS パラメータに無いので既定のまま。
        """
        import yaml  # 遅延 import: 判定そのものには要らない

        doc = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
        params: dict = {}
        for node_name, body in doc.items():
            if isinstance(body, dict) and isinstance(body.get("ros__parameters"), dict):
                params.update(body["ros__parameters"])
        if not params:
            raise EnvironmentError_(f"ros__parameters が無い: {path}")

        sub: dict[str, int] = {}
        for key, val in params.items():
            if not key.startswith("area_subtype_"):
                continue
            # ノードは PARAMETER_INTEGER の `<name>.environment_id` だけを採る。
            if isinstance(val, dict) and isinstance(val.get("environment_id"), int):
                sub[key[len("area_subtype_"):]] = int(val["environment_id"])

        kw = dict(
            default_environment_id=int(params.get("default_environment_id", 0)),
            default_longitudinal_scale_factor=float(
                params.get("default_longitudinal_scale_factor", 1.0)),
            map_longitudinal_scale_factor_attribute=str(
                params.get("map_longitudinal_scale_factor_attribute",
                           "longitudinal_scale_factor")),
            subtype_to_environment_id=sub or dict(DEFAULT_SUBTYPE_TO_ENVIRONMENT_ID),
        )
        kw.update(overrides)
        return cls(**kw)

    @classmethod
    def from_sections_meta(cls, meta: Mapping) -> "EnvParam":
        """sections.yaml の `meta.environment` から読む。"""
        env = dict((meta or {}).get("environment") or {})
        if env.get("source") not in (None, "lanelet2"):
            raise EnvironmentError_(
                f"meta.environment.source が lanelet2 でない: {env.get('source')!r}")
        return cls(
            area_type=str(env.get("area_type", DEFAULT_AREA_TYPE)),
            default_environment_id=int(env.get("default_environment_id", 0)),
            default_longitudinal_scale_factor=float(
                env.get("default_longitudinal_scale_factor", 1.0)),
            map_longitudinal_scale_factor_attribute=str(
                env.get("map_longitudinal_scale_factor_attribute",
                        "longitudinal_scale_factor")),
            subtype_to_environment_id=dict(
                env.get("subtype_to_environment_id")
                or DEFAULT_SUBTYPE_TO_ENVIRONMENT_ID),
            allowed_environment_ids=tuple(
                int(v) for v in (env.get("allowed_environment_ids") or (0,))),
        )

    def as_meta(self) -> dict:
        """sections.yaml `meta.environment` / `config_fingerprint` に入れる形。"""
        return dict(
            source="lanelet2",
            area_type=self.area_type,
            default_environment_id=self.default_environment_id,
            default_longitudinal_scale_factor=self.default_longitudinal_scale_factor,
            map_longitudinal_scale_factor_attribute=(
                self.map_longitudinal_scale_factor_attribute),
            subtype_to_environment_id=dict(sorted(self.subtype_to_environment_id.items())),
            allowed_environment_ids=list(self.allowed_environment_ids),
        )

    def diff(self, other: "EnvParam", ignore: Sequence[str] = ("allowed_environment_ids",)
             ) -> list[str]:
        """実機の param.yaml と sections.yaml の突合。空でなければ fatal。

        `allowed_environment_ids` は集計側だけの概念で環境判定パラメータには無いので
        既定で比較から外す。
        """
        out = []
        for k in ("area_type", "default_environment_id",
                  "default_longitudinal_scale_factor",
                  "map_longitudinal_scale_factor_attribute",
                  "subtype_to_environment_id", "allowed_environment_ids"):
            if k in ignore:
                continue
            a, b = getattr(self, k), getattr(other, k)
            if k == "subtype_to_environment_id":
                a, b = dict(a), dict(b)
            if a != b:
                out.append(f"{k}: {a!r} != {b!r}")
        return out


# ---------------------------------------------------------------------------
# 領域
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class EnvironmentArea:
    """`EnvironmentClassifier::EnvironmentArea` のオフライン版。"""

    way_id: str
    subtype: str
    environment_id: int
    longitudinal_scale_factor: float
    has_scale_factor_attribute: bool
    ring: np.ndarray                       # (M, 2) float64。末尾 == 先頭 の閉リング
    tags: dict[str, str] = field(default_factory=dict)

    @property
    def n_vertices(self) -> int:
        """閉じるための重複点を除いた頂点数。"""
        return int(len(self.ring) - 1)

    @property
    def bbox(self) -> tuple[float, float, float, float]:
        return (float(self.ring[:, 0].min()), float(self.ring[:, 1].min()),
                float(self.ring[:, 0].max()), float(self.ring[:, 1].max()))

    @property
    def area_m2(self) -> float:
        """符号なし面積 (shoelace)。向きに依らない。判定には使わず診断用。"""
        x, y = self.ring[:, 0], self.ring[:, 1]
        return float(abs(np.dot(x[:-1], y[1:]) - np.dot(x[1:], y[:-1])) / 2.0)

    @property
    def ring_sha256(self) -> str:
        """リング座標のハッシュ。config_fingerprint 用 (地図差し替えの検出)。"""
        return hashlib.sha256(np.ascontiguousarray(self.ring, np.float64).tobytes()
                              ).hexdigest()

    def contains(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """`boost::geometry::within` と同じ **開集合** の点-多角形判定。"""
        return _within_ring(self.ring, x, y)

    def describe(self) -> dict:
        x0, y0, x1, y1 = self.bbox
        return dict(
            way_id=self.way_id,
            subtype=self.subtype,
            environment_id=self.environment_id,
            longitudinal_scale_factor=self.longitudinal_scale_factor,
            from_map_attribute=self.has_scale_factor_attribute,
            n_vertices=self.n_vertices,
            area_m2=round(self.area_m2, 1),
            bbox=[round(v, 3) for v in (x0, y0, x1, y1)],
            ring_sha256=self.ring_sha256[:16],
        )


# ---------------------------------------------------------------------------
# 点-多角形判定
# ---------------------------------------------------------------------------
def _on_boundary(ring: np.ndarray, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """閉リングの辺上 (端点含む) にあるか。境界は within = false なので先に落とす。

    boost は double の厳密演算で判定するので、こちらも許容誤差を置かない
    (置くと「境界から 1 mm 内側」がノードと食い違う)。
    """
    p0, p1 = ring[:-1], ring[1:]
    dx = p1[:, 0] - p0[:, 0]
    dy = p1[:, 1] - p0[:, 1]
    # (M,) の辺 × (N,) の点 -> (N, M)
    cross = (dx[None, :] * (y[:, None] - p0[None, :, 1])
             - dy[None, :] * (x[:, None] - p0[None, :, 0]))
    lo_x = np.minimum(p0[:, 0], p1[:, 0])[None, :]
    hi_x = np.maximum(p0[:, 0], p1[:, 0])[None, :]
    lo_y = np.minimum(p0[:, 1], p1[:, 1])[None, :]
    hi_y = np.maximum(p0[:, 1], p1[:, 1])[None, :]
    on = ((cross == 0.0)
          & (x[:, None] >= lo_x) & (x[:, None] <= hi_x)
          & (y[:, None] >= lo_y) & (y[:, None] <= hi_y))
    return on.any(axis=1)


def _crossing_number(ring: np.ndarray, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """半開区間ルールの crossing number。向きに依らないので correct() は要らない。"""
    p0, p1 = ring[:-1], ring[1:]
    y0 = p0[None, :, 1]
    y1 = p1[None, :, 1]
    yy = y[:, None]
    straddle = (y0 > yy) != (y1 > yy)          # 水平辺・ゼロ長辺はここで落ちる
    dy = y1 - y0
    with np.errstate(divide="ignore", invalid="ignore"):
        t = np.where(straddle, (yy - y0) / dy, 0.0)
    x_int = p0[None, :, 0] + t * (p1[None, :, 0] - p0[None, :, 0])
    return (straddle & (x[:, None] < x_int)).sum(axis=1) % 2 == 1


def _within_ring(ring: np.ndarray, x: np.ndarray, y: np.ndarray,
                 chunk: int = 4096) -> np.ndarray:
    """`boost::geometry::within(point, polygon)`: 開集合の内外判定。

    点数 × 辺数の行列を作るので、点はチャンクに切って回す
    (実 bag 1 走行 25k 点 × 599 辺 でも数十 MB に収まる)。
    """
    x = np.ascontiguousarray(x, np.float64).ravel()
    y = np.ascontiguousarray(y, np.float64).ravel()
    out = np.zeros(x.size, bool)
    if x.size == 0 or len(ring) < 4:
        return out

    # bbox 前置き。外側は必ず within=false なので辺との突き合わせを省ける。
    x0, y0 = ring[:, 0].min(), ring[:, 1].min()
    x1, y1 = ring[:, 0].max(), ring[:, 1].max()
    cand = np.where((x >= x0) & (x <= x1) & (y >= y0) & (y <= y1))[0]
    for i in range(0, cand.size, chunk):
        k = cand[i:i + chunk]
        inside = _crossing_number(ring, x[k], y[k])
        if inside.any():
            # 境界上の点は開集合なので除く。内側と出た点だけ調べれば足りる。
            hit = np.where(inside)[0]
            inside[hit[_on_boundary(ring, x[k][hit], y[k][hit])]] = False
        out[k] = inside
    return out


# ---------------------------------------------------------------------------
# 地図
# ---------------------------------------------------------------------------
@dataclass
class EnvironmentMap:
    """LL2 の degenerate_area 群。`classify()` がノードの `classify()` と等価。"""

    areas: list[EnvironmentArea]
    param: EnvParam
    map_file: Path
    map_version: str = "unknown"
    map_sha256: str = ""
    warnings: list[str] = field(default_factory=list)

    def __len__(self) -> int:
        return len(self.areas)

    # -- 判定 ---------------------------------------------------------------
    def classify(self, x, y) -> np.ndarray:
        """(N,) の environment_id (int32)。ノードと同じく先に当たった領域が勝つ。"""
        x = np.asarray(x, np.float64).ravel()
        y = np.asarray(y, np.float64).ravel()
        env = np.full(x.size, self.param.default_environment_id, np.int32)
        if x.size == 0:
            return env
        taken = np.zeros(x.size, bool)
        for area in self.areas:
            free = ~taken
            if not free.any():
                break
            idx = np.where(free)[0]
            hit = idx[area.contains(x[idx], y[idx])]
            env[hit] = area.environment_id
            taken[hit] = True
        return env

    def scale_factor(self, x, y) -> np.ndarray:
        """(N,) の longitudinal_scale_factor。適用チェーンの検証・診断用。"""
        x = np.asarray(x, np.float64).ravel()
        y = np.asarray(y, np.float64).ravel()
        lsf = np.full(x.size, self.param.default_longitudinal_scale_factor, np.float64)
        if x.size == 0:
            return lsf
        taken = np.zeros(x.size, bool)
        for area in self.areas:
            idx = np.where(~taken)[0]
            if idx.size == 0:
                break
            hit = idx[area.contains(x[idx], y[idx])]
            lsf[hit] = area.longitudinal_scale_factor
            taken[hit] = True
        return lsf

    def classify_point(self, x: float, y: float) -> int:
        return int(self.classify(np.array([x]), np.array([y]))[0])

    def all_allowed(self, x, y) -> bool:
        """区間パスの `env_all_zero` ゲート。全サンプルが許容 id なら True。"""
        env = self.classify(x, y)
        if env.size == 0:
            return False
        return bool(np.isin(env, np.asarray(self.param.allowed_environment_ids)).all())

    def overlapping_area_ids(self, x, y) -> list[tuple[str, str]]:
        """2 つ以上の領域に同時に入る点があれば、その領域 id の組を返す。

        ノードは `polygonLayer` (unordered_map) の走査順で先勝ちするので、
        領域が重なっていると **順序が未定義** になる。実地図では重なりが無いことを
        確認したうえで使う。空リストなら順序依存は無い。
        """
        x = np.asarray(x, np.float64).ravel()
        y = np.asarray(y, np.float64).ravel()
        masks = [a.contains(x, y) for a in self.areas]
        pairs = []
        for i in range(len(masks)):
            for j in range(i + 1, len(masks)):
                if (masks[i] & masks[j]).any():
                    pairs.append((self.areas[i].way_id, self.areas[j].way_id))
        return pairs

    # -- 記述 ---------------------------------------------------------------
    def describe(self) -> dict:
        return dict(
            source="lanelet2",
            map_file=self.map_file.name,
            map_version=self.map_version,
            map_sha256=self.map_sha256,
            frame="local",
            param=self.param.as_meta(),
            n_areas=len(self.areas),
            areas=[a.describe() for a in self.areas],
            warnings=list(self.warnings),
        )


def _as_bool(v: Optional[str]) -> bool:
    return v is not None and v.strip().lower() in _TRUE_WORDS


def load_environment_map(map_file, param: Optional[EnvParam] = None,
                         sha256: bool = True) -> EnvironmentMap:
    """lanelet2_map.osm から degenerate_area ポリゴンを読む。

    `polygonLayer` に載る条件 (`area=yes`) と座標系 (`local_x`/`local_y`) は
    本モジュール冒頭のとおり。ノードは LaneletMapBin 経由で同じものを見ている。
    """
    param = param or EnvParam()
    path = Path(map_file).expanduser()
    if not path.exists():
        raise EnvironmentError_(f"地図が無い: {path}")

    root = ET.parse(str(path)).getroot()
    meta = root.find("MetaInfo")
    map_version = (meta.get("map_version") if meta is not None else None) or "unknown"

    nodes: dict[str, tuple[float, float]] = {}
    for n in root.findall("node"):
        t = {e.get("k"): e.get("v") for e in n.findall("tag")}
        if "local_x" in t and "local_y" in t:
            nodes[n.get("id")] = (float(t["local_x"]), float(t["local_y"]))

    warnings: list[str] = []
    areas: list[EnvironmentArea] = []
    for w in root.findall("way"):
        tags = {e.get("k"): e.get("v") for e in w.findall("tag")}
        if tags.get("type") != param.area_type:
            continue
        wid = w.get("id")
        if not _as_bool(tags.get("area")):
            # polygonLayer に載らない = ノードは見ていない。数を合わせないと V5b が falsify する。
            warnings.append(f"way {wid}: type={param.area_type} だが area=yes が無い "
                            "-> lanelet2 では LineString になり判定に効かないので除外")
            continue

        refs = [nd.get("ref") for nd in w.findall("nd")]
        missing = [r for r in refs if r not in nodes]
        if missing:
            warnings.append(f"way {wid}: local_x/local_y の無い node {len(missing)} 件を無視")
        pts = [nodes[r] for r in refs if r in nodes]
        if len(pts) < 3:
            warnings.append(f"way {wid}: 頂点 {len(pts)} 点では多角形にならないので除外")
            continue
        ring = np.asarray(pts, np.float64)
        if not np.array_equal(ring[0], ring[-1]):
            ring = np.vstack([ring, ring[:1]])   # C++ 側の outer().push_back(front) と同じ

        subtype = tags.get("subtype", "none")
        raw = tags.get(param.map_longitudinal_scale_factor_attribute, "")
        has_attr = False
        lsf = param.default_longitudinal_scale_factor
        if raw:
            try:
                lsf = float(raw)
                has_attr = True
            except ValueError:
                # C++ も std::stod の例外を握り潰して既定値に落とす。
                warnings.append(f"way {wid}: "
                                f"{param.map_longitudinal_scale_factor_attribute}="
                                f"{raw!r} を数値にできないので既定値を使う")
        if subtype not in param.subtype_to_environment_id:
            warnings.append(f"way {wid}: subtype={subtype!r} は "
                            "subtype_to_environment_id に無いので "
                            f"default_environment_id={param.default_environment_id} 扱い")

        areas.append(EnvironmentArea(
            way_id=wid,
            subtype=subtype,
            environment_id=param.environment_id_for(subtype),
            longitudinal_scale_factor=lsf,
            has_scale_factor_attribute=has_attr,
            ring=ring,
            tags=tags,
        ))

    if not areas:
        warnings.append(f"{param.area_type} のポリゴンが 1 つも無い "
                        "-> 全区間 environment_id=" f"{param.default_environment_id}")

    digest = ""
    if sha256:
        h = hashlib.sha256()
        with path.open("rb") as f:
            for blk in iter(lambda: f.read(8 << 20), b""):
                h.update(blk)
        digest = h.hexdigest()

    return EnvironmentMap(areas=areas, param=param, map_file=path,
                          map_version=map_version, map_sha256=digest, warnings=warnings)


# ---------------------------------------------------------------------------
# V5b — 記録トピックとの一致確認
# ---------------------------------------------------------------------------
def verify_against_topic(envmap: EnvironmentMap, run) -> dict:
    """記録された `environment_id` と LL2 判定の一致率を出す (V5b)。

    `run` は `sfagg.bagio.RunData`。env_id は pose と同じ stamp で publish される
    (実 bag で件数一致) ので stamp の完全一致で突き合わせる。
    合格条件は **不一致 0 件**。1 件でも出たら座標系か subtype マップの誤り。
    """
    pose, env = run.channels.get("pose"), run.channels.get("environment_id")
    if not pose:
        return dict(ok=False, reason="pose が無い")
    if not env:
        return dict(ok=False, reason="environment_id トピックが無い (この bag では V5b 不可)")

    # env の stamp を pose の stamp に突き合わせる。stamp が一致しない env は捨てる
    # (補間で誤魔化すと「一致」の意味が薄れる)。
    idx = np.searchsorted(pose.t_ns, env.t_ns)
    ok = (idx < len(pose)) & (pose.t_ns[np.clip(idx, 0, len(pose) - 1)] == env.t_ns)
    n_unmatched = int((~ok).sum())
    idx = idx[ok]
    recorded = np.asarray(env["data"], np.int32)[ok]
    x = np.asarray(pose["x"], np.float64)[idx]
    y = np.asarray(pose["y"], np.float64)[idx]
    computed = envmap.classify(x, y)

    bad = np.where(recorded != computed)[0]
    n = int(recorded.size)
    res = dict(
        ok=bool(bad.size == 0) and n > 0,
        n_compared=n,
        n_mismatch=int(bad.size),
        match_pct=(100.0 * (n - bad.size) / n) if n else float("nan"),
        n_env_unmatched_stamp=n_unmatched,
        n_pose=len(pose), n_env=len(env),
        recorded_hist={int(k): int(v) for k, v in
                       zip(*np.unique(recorded, return_counts=True))},
        computed_hist={int(k): int(v) for k, v in
                       zip(*np.unique(computed, return_counts=True))},
        overlaps=envmap.overlapping_area_ids(x, y),
    )
    if bad.size:
        # 最初の数件を、境界からの距離つきで出す (座標系ズレか境界ぎわかの切り分け)。
        res["examples"] = [
            dict(t_ns=int(pose.t_ns[idx[i]]), x=float(x[i]), y=float(y[i]),
                 recorded=int(recorded[i]), computed=int(computed[i]),
                 dist_to_boundary_m=round(_dist_to_areas(envmap, x[i], y[i]), 4))
            for i in bad[:10]
        ]
    return res


def _dist_to_areas(envmap: EnvironmentMap, x: float, y: float) -> float:
    """最寄りの領域境界までの距離 [m]。不一致の原因切り分け用。"""
    best = float("inf")
    p = np.array([x, y], float)
    for a in envmap.areas:
        p0, p1 = a.ring[:-1], a.ring[1:]
        d = p1 - p0
        L2 = (d ** 2).sum(axis=1)
        t = np.where(L2 > 0, ((p - p0) * d).sum(axis=1) / np.where(L2 > 0, L2, 1.0), 0.0)
        proj = p0 + np.clip(t, 0.0, 1.0)[:, None] * d
        best = min(best, float(np.linalg.norm(proj - p, axis=1).min()))
    return best


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def _print_areas(envmap: EnvironmentMap) -> None:
    print(f"地図: {envmap.map_file}")
    print(f"  map_version {envmap.map_version}  sha256 {envmap.map_sha256[:16]}"
          f"{'...' if envmap.map_sha256 else ''}  frame=local (local_x/local_y)")
    print(f"  area_type={envmap.param.area_type}  "
          f"default_environment_id={envmap.param.default_environment_id}  "
          f"subtype_to_environment_id={dict(envmap.param.subtype_to_environment_id)}")
    print(f"\n{len(envmap)} 領域:")
    hdr = f"  {'way':>10} {'subtype':<18} {'env':>3} {'lsf':>16} {'頂点':>5} " \
          f"{'面積[m^2]':>10}  bbox"
    print(hdr)
    for a in envmap.areas:
        x0, y0, x1, y1 = a.bbox
        src = "" if a.has_scale_factor_attribute else " (既定)"
        print(f"  {a.way_id:>10} {a.subtype:<18} {a.environment_id:>3} "
              f"{a.longitudinal_scale_factor:>16.12g}{src:<5} {a.n_vertices:>5} "
              f"{a.area_m2:>10.0f}  ({x0:.1f},{y0:.1f})-({x1:.1f},{y1:.1f})")
    for w in envmap.warnings:
        print(f"  ! {w}")


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="LL2 の degenerate_area から environment_id を判定する (実装 #1b)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("map", type=Path, help="lanelet2_map.osm")
    ap.add_argument("--param-yaml", type=Path, default=None,
                    help="environment_adaptor.param.yaml。subtype マップをここから読む")
    ap.add_argument("--sections", type=Path, default=None,
                    help="sf_measurement_sections.yaml。meta.environment と突合する")
    ap.add_argument("--classify", nargs=2, type=float, metavar=("X", "Y"), default=None,
                    help="1 点の environment_id と longitudinal_scale_factor を出す")
    ap.add_argument("--verify", action="append", default=None, metavar="[ID=]BAG",
                    help="V5b: 記録トピックとの一致を確認する。複数指定可")
    ap.add_argument("--json", action="store_true", help="describe() を JSON で出す")
    args = ap.parse_args(argv)

    param = (EnvParam.from_ros_param_yaml(args.param_yaml) if args.param_yaml
             else EnvParam())
    envmap = load_environment_map(args.map, param)

    if args.json:
        print(json.dumps(envmap.describe(), ensure_ascii=False, indent=2))
    else:
        _print_areas(envmap)

    rc = 0
    if args.sections:
        import yaml
        doc = yaml.safe_load(Path(args.sections).read_text(encoding="utf-8")) or {}
        want = EnvParam.from_sections_meta(doc.get("meta") or {})
        d = param.diff(want)
        print(f"\n--- sections.yaml との突合 ({args.sections.name}) ---")
        if d:
            print("  ✗ 食い違い (config_fingerprint では fatal):")
            for line in d:
                print(f"      {line}")
            rc = 1
        else:
            print("  ✓ meta.environment と一致")

    if args.classify:
        x, y = args.classify
        print(f"\n({x}, {y}) -> environment_id={envmap.classify_point(x, y)}  "
              f"longitudinal_scale_factor="
              f"{float(envmap.scale_factor(np.array([x]), np.array([y]))[0]):.12g}  "
              f"境界まで {_dist_to_areas(envmap, x, y):.3f} m")

    if args.verify:
        from sfagg import bagio  # ROS 依存はこちらだけ

        print("\n--- V5b: environment_id のオフライン再現 ---")
        total = mism = 0
        for spec in args.verify:
            rid, _, path = spec.partition("=") if "=" in spec else ("", "", spec)
            bag = bagio.open_run(path)
            run = bag.load(keys=("pose", "environment_id"))
            name = rid or run.run_id
            r = verify_against_topic(envmap, run)
            if not r.get("n_compared"):
                print(f"  {name}: 判定不可 ({r.get('reason', '比較対象なし')})")
                rc = 1
                continue
            total += r["n_compared"]
            mism += r["n_mismatch"]
            print(f"  {name}: {r['n_compared']:,} サンプル  "
                  f"不一致 {r['n_mismatch']}  一致率 {r['match_pct']:.3f}%  "
                  f"記録 {r['recorded_hist']} / LL2 {r['computed_hist']}")
            if r["n_env_unmatched_stamp"]:
                print(f"      ! stamp が pose と一致しない env {r['n_env_unmatched_stamp']} 件を除外")
            if r["overlaps"]:
                print(f"      ! 領域が重なっている (先勝ちの順序が未定義): {r['overlaps']}")
            for e in r.get("examples", []):
                print(f"      不一致例 t={e['t_ns']} ({e['x']:.3f}, {e['y']:.3f}) "
                      f"記録={e['recorded']} LL2={e['computed']} "
                      f"境界まで {e['dist_to_boundary_m']} m")
        if total:
            pct = 100.0 * (total - mism) / total
            print(f"  合計: {total:,} サンプル  不一致 {mism}  一致率 {pct:.3f}%  "
                  + ("✓ V5b 合格" if mism == 0 else "✗ V5b 不合格 (座標系か subtype マップの誤り)"))
            rc = rc or (0 if mism == 0 else 1)
    return rc


if __name__ == "__main__":
    sys.exit(main())
