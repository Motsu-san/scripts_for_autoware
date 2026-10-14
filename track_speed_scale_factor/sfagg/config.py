"""sfagg.config — 構成フィンガープリント (実装 #7)。

設計: speed_scale_estimator_offline_aggregation.md §「構成の同一性チェック」

    config_fingerprint = sha256(canonical_json(fatal 材料))

これが答える問いはひとつだけ: **この走行と、あの走行を、同じ母集団として
平均してよいか。** Stage 3 の判定式 `N = 採用走行数 (P2 合格 かつ
config_fingerprint 一致)` の後半がここで決まる。

ROS 依存は無い (`sfagg.bagio` を import しない)。numpy も要らない (PyYAML だけ)。

## 3 つのバケツに分ける

設計 §構成の同一性チェックの表は「不一致時」の欄が **fatal / warn / 台帳に区切り** の
3 値になっている。そのまま 1 個の hash にまとめると、warn 材料が動いただけで
Stage 3 が走行を混ぜなくなる (= warn が実質 fatal になる) ので、**バケツごとに
hash を出し、`config_fingerprint` は fatal バケツだけ**にした。

| バケツ | 何が入るか | 動いたときの意味 | digest |
|---|---|---|---|
| `fatal` | 区間の幾何・地図・重み・窓とゲートの定義・env 判定の定義 | **平均してはいけない** | `config_fingerprint` |
| `warn` | QC の定数・トピック構成・ノードのゲート実測値・文言の雛形 | x̂ は変わらない。記録して読む | `warn_fingerprint` |
| `baseline` | 適用中の SF (グローバル / per-area) のスナップショット | **台帳に区切りを入れる** (新しい `x̂_base` 区間の開始) | `baseline_fingerprint` |

### fatal に入れたもの

`sections_geometry_sha256` / `map_sha256` / `weights_sha256` / `section_ids` /
`total_length_m` / `aggregation` (15 キー全部) / `environment` / `pose_source`。

- **設計の `sections_sha256` (ファイル全体の hash) は fatal から外し、`warn` に置いた。**
  代わりに `sections_geometry_sha256` を fatal にしている。実装 #2 の残件 3 の
  「幾何が変わった = fatal / file だけ変わった = 警告 が自然」を採った。理由は実測: 実装 #0 で
  **区間 9 本と polyline が完全に同一なのに meta の注記だけで file hash が変わった**。
  file hash を fatal にすると、注記を 1 行足すたびに台帳が切れて `x̂_base` を
  取り直すことになる。物理が変わっていないのに区切るのは損しかない。
- `aggregation` は `AggregationParams` の **15 キー全部**を入れる。`as_meta()` は
  欠測ゲート 3 本 (`max_pose_gap_s` / `max_vel_gap_s` / `max_imu_gap_s`) と
  `max_gap_samples` を「既定から動いたときだけ」出す疎な形なので、そのまま入れると
  **既定値で走った走行と、既定値を明記した走行の digest が別になる**。実装 #6 の
  残件 2「#7 は欠測ゲート 3 本も材料に入れること」はこの完全形で満たしている。
- `environment` は sections.yaml の `meta.environment` を `EnvParam.as_meta()` で
  正規化してから入れる。yaml に書いていない任意キーが既定で埋まるので、
  「書いた/書いていない」で digest が動かない。
- **`pose_source` は既定値 (`"replay"`) のときキーごと省く** (`fatal_materials()`)。
  Phase D 実施記録 §10.2 の実測 —— 同じ走行の生 bag pose と replay pose は
  80 m 窓の弧長比で sd 0.11% 違う (σ_run 0.044% の 2.5 倍) ので**混ぜてはいけない**。
  §10.3 の「fingerprint は pose の出どころを見ていない」穴がこれで塞がる。
  既定値でキーを省くのは、**既にある 70 本の run.json の digest を動かさない**ため
  (材料に `"pose_source": "replay"` を足すと、同じ物理条件の走行なのに digest が
  変わり、Phase B/C/D のベースラインが全部割れて取り直しになる)。

### fatal に**入れなかった**もの

| 材料 | なぜ | どこへ |
|---|---|---|
| `estimator` (arc / chord) | Stage 1 は両方を計算するので、ここに入れると **Stage 1 と Stage 2 の digest が原理的に一致しなくなる**。x̂_run の値は estimator で変わるので、Stage 3 は `(config_fingerprint, estimator)` の組でグループ分けすること | run.json の `estimator` 列 |
| `observable_params` (cell_m / a_long_dt_s / node_wz_gate) | 動かしても x̂ が 1 ビットも変わらない (`ObservableParams` の docstring が明言している) | `warn` |
| `path_qc_params` (grid_step_m ほか) | 同じ。ただし `grid_step_m` は走行間の横位置比較の値を動かすので記録は要る (実装 #4 残件 5) | `warn` |
| `observed_gates` | 設計が明示的に warn。ノードのゲートに依存しない観測量なので x̂ に効かない | `warn` |
| `tool_version` | 全ファイルの内容 hash なので、コメントを直すだけで動く。版の追跡は `tool_version` 列そのもので足りる | どちらにも入れない |
| パス (`sections_path` / `map_file` / yaml のパス) | ワークスペースを移すだけで digest が動く | `sources` |

## 「不一致」は 2 通りある

digest の比較 (`compare`) と、単体で分かる異常 (`issues`) は別物:

- `compare(a, b)` — 2 走行が混ぜられるか。fatal バケツに差があれば混ぜない
- `issues` — その走行 1 本を見ただけで分かる構成の破れ。`map_sha256` が
  sections.yaml に無い、実機の `environment_adaptor.param.yaml` と食い違っている、
  Stage 1 の記録と Stage 2 の窓の定義が違う、など

`ok` は「fatal な issue が無い」。**digest が一致していても ok が偽なら混ぜてはいけない**
(同じ壊れ方をした走行同士は digest も一致するので、digest だけでは守れない)。

## API

```python
from sfagg import config as sfcfg

fp = sfcfg.build_stage1(ss, params, meta=meta,        # Stage 1 (bag を読んだ直後)
                        env_param=..., node_param=..., vehicle_param=...)
fp = sfcfg.build_stage2(ss, params, meta=meta)        # Stage 2 (warn/baseline は meta から)
fp.digest, fp.short, fp.warn_digest, fp.baseline_digest, fp.ok
fp.as_dict()                                          # meta.json / run.json の `config` ブロック

fp2 = sfcfg.from_payload(run_json["config"])          # 書かれたブロックから復元 (Stage 3)
d = fp.compare(fp2)                                   # -> ConfigDiff (fatal/warn/baseline)
sfcfg.group_runs([run1, run2, ...])                   # -> {digest: [run_id, ...]}

sfcfg.canonical_json(obj), sfcfg.digest(obj)
```

CLI:
```bash
python3 sfagg/config.py --sections <sections.yaml> \
    [--map <lanelet2_map.osm>] [--env-param <environment_adaptor.param.yaml>] \
    [--node-param <speed_scale_estimator.yaml>] \
    [--vehicle-param <vehicle_velocity_converter.param.yaml>]
python3 sfagg/config.py --run-json 'runs/*.run.json'   # 走行間の突合とグループ分け
```
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Mapping, NamedTuple, Optional, Sequence

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from sfagg import debug_info as sfdbg  # noqa: E402
from sfagg import environment as sfenv  # noqa: E402
from sfagg import sections as sfsec  # noqa: E402

SCHEMA_VERSION = 1


class ConfigError(RuntimeError):
    """fingerprint の材料が作れない (NaN が混ざる / sections.yaml が読めない)。"""


# ---------------------------------------------------------------------------
# canonical json
# ---------------------------------------------------------------------------
# 12 桁丸めは `sf_extract_run.py::_fmt_cell` と同じ流儀。1e-17 のゴミで digest が
# 動くと「構成が変わった」と誤報し、台帳が切れる。
_ROUND_DIGITS = 12
_ROUND_LIMIT = 1e15
_INT_SAFE = float(2 ** 53)


def _canonical(v):
    """digest に入れる前の正規化。

    float の扱いに 2 つ仕掛けがある:

    1. **12 桁で丸める** — 上記の理由
    2. **整数値の float は int に寄せる** — yaml の `min_speed: 6` と `6.0` は
       同じ設定なのに、素の json では `6` と `6.0` で digest が変わる。
       数値が違うものを同一視することは無い (等しいときだけ寄せる)
    """
    if v is None or isinstance(v, (bool, str)):
        return v
    if isinstance(v, int):
        return v
    if hasattr(v, "item") and not isinstance(v, (Mapping, list, tuple)):
        # numpy スカラ。numpy を import せずに素の python 型へ落とす。
        try:
            v = v.item()
        except Exception:  # noqa: BLE001  numpy 以外の item() 持ちは str に落とす
            return str(v)
        return _canonical(v)
    if isinstance(v, float):
        if math.isnan(v) or math.isinf(v):
            raise ConfigError(
                f"fingerprint の材料に NaN / Inf が入っている: {v!r}")
        r = round(v, _ROUND_DIGITS) if abs(v) < _ROUND_LIMIT else v
        return int(r) if abs(r) < _INT_SAFE and r == int(r) else r
    if isinstance(v, Mapping):
        return {str(k): _canonical(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_canonical(x) for x in v]
    return str(v)


def canonical_json(obj) -> str:
    """digest の入力になる文字列。キー順は sha を安定させるために必ずソートする。"""
    return json.dumps(_canonical(obj), sort_keys=True, separators=(",", ":"),
                      ensure_ascii=False, allow_nan=False)


def digest(obj) -> str:
    """`sha256(canonical_json(obj))`。"""
    return hashlib.sha256(canonical_json(obj).encode("utf-8")).hexdigest()


def short(d: Optional[str], n: int = 16) -> str:
    """表示用の短縮。`None` は `"-"`。"""
    return "-" if not d else str(d)[:n]


def file_sha256(path, chunk: int = 8 << 20) -> str:
    """ファイルの sha256。`sfagg.bagio` に同じものがあるが、**あちらを import すると
    ROS 系の import が走る**ので、Stage 2/3 側の層では持たない (この層の約束)。
    """
    h = hashlib.sha256()
    with Path(path).expanduser().open("rb") as f:
        for block in iter(lambda: f.read(chunk), b""):
            h.update(block)
    return h.hexdigest()


# ---------------------------------------------------------------------------
# バケツの定義
# ---------------------------------------------------------------------------
# キー順は表示とレビューのため。digest は canonical_json がソートするので順不同。
FATAL_KEYS: tuple[str, ...] = (
    "sections_geometry_sha256", "map_sha256", "weights_sha256",
    "section_ids", "total_length_m", "aggregation", "environment", "pose_source")

# pose の出どころ。`POSE_SOURCE_DEFAULT` のときだけ fatal 材料からキーごと省く
# (上の docstring 「fatal に入れたもの」の最後の項)。
POSE_SOURCE_DEFAULT = "replay"        # 手元のリプレイが出した NDT pose (Phase A-D)
POSE_SOURCE_VEHICLE_RAW = "vehicle_raw"   # 車両が録った生 bag の本番 NDT pose

WARN_KEYS: tuple[str, ...] = (
    "sections_file_sha256", "observable_params", "path_qc_params",
    "topic_map", "topic_presence", "observed_gates", "gates_unobserved",
    "reason_templates_sha256", "node_flags_implied",
    # 実機 yaml のスナップショット (`--env-param` / `--node-param` を渡したときだけ)。
    "node_env_param", "node_allowed_environment_ids", "node_gate_params",
    "node_flags")

BASELINE_KEYS: tuple[str, ...] = ("applied_global_sf", "applied_per_area_sf")

# `--apply` が書き換える先のキー (設計 §書き換え提案 / policy.yaml `global.key`)。
DEFAULT_GLOBAL_SF_KEY = "speed_scale_factor"

# ノードの有効化フラグ。`speed_scale_estimator.yaml` から読み、debug_info の
# `flags_implied` と突き合わせる (実装 #5 の 4)。
NODE_FLAG_PARAMS: tuple[str, ...] = (
    "enable_ndt_stability_check", "enable_degenerate_environment_check")


# ---------------------------------------------------------------------------
# issue
# ---------------------------------------------------------------------------
FATAL = "fatal"
WARN = "warn"


@dataclass(frozen=True)
class Issue:
    """構成の破れ 1 件。`code` で機械判定し、`message` を人が読む。"""

    severity: str
    code: str
    message: str

    def as_dict(self) -> dict:
        return {"severity": self.severity, "code": self.code, "message": self.message}

    def __str__(self) -> str:
        return f"[{self.severity}] {self.code}: {self.message}"


def _fatal(code: str, message: str) -> Issue:
    return Issue(FATAL, code, message)


def _warn(code: str, message: str) -> Issue:
    return Issue(WARN, code, message)


# ---------------------------------------------------------------------------
# 差分
# ---------------------------------------------------------------------------
def diff_materials(a: Optional[Mapping], b: Optional[Mapping],
                   prefix: str = "") -> list[tuple[str, object, object]]:
    """材料の辞書を再帰的に比べ、`(ドット区切りキー, a 側, b 側)` を返す。

    `aggregation` / `environment` が入れ子なので、平坦に比べると
    「aggregation が違う」しか言えない。**どのキーが動いたかを名指しする**のが
    レポート (#11) と台帳 (#9) の要件。
    """
    if a is None and b is None:
        return []
    if not isinstance(a, Mapping) or not isinstance(b, Mapping):
        return [] if a == b else [(prefix.rstrip("."), a, b)]
    out: list[tuple[str, object, object]] = []
    for k in sorted(set(a) | set(b)):
        pa, pb = a.get(k), b.get(k)
        key = f"{prefix}{k}"
        if isinstance(pa, Mapping) and isinstance(pb, Mapping):
            out.extend(diff_materials(pa, pb, prefix=key + "."))
        elif _canonical(pa) != _canonical(pb):
            out.append((key, pa, pb))
    return out


@dataclass(frozen=True)
class ConfigDiff:
    """2 走行の構成差。`severity` が `fatal` なら平均してはいけない。"""

    fatal: list[tuple[str, object, object]] = field(default_factory=list)
    warn: list[tuple[str, object, object]] = field(default_factory=list)
    baseline: list[tuple[str, object, object]] = field(default_factory=list)

    @property
    def same(self) -> bool:
        return not (self.fatal or self.warn or self.baseline)

    @property
    def severity(self) -> str:
        """`same` / `warn` / `baseline` / `fatal`。**fatal が最優先**。"""
        if self.fatal:
            return FATAL
        if self.baseline:
            return "baseline"
        if self.warn:
            return WARN
        return "same"

    def describe(self) -> list[str]:
        """人が読む 1 行ずつ。"""
        out = []
        for bucket, rows in (("fatal", self.fatal), ("baseline", self.baseline),
                             ("warn", self.warn)):
            for k, a, b in rows:
                out.append(f"[{bucket}] {k}: {a!r} != {b!r}")
        return out

    def as_dict(self) -> dict:
        return {
            "severity": self.severity,
            "same": self.same,
            "fatal": [{"key": k, "a": _canonical(a), "b": _canonical(b)}
                      for k, a, b in self.fatal],
            "baseline": [{"key": k, "a": _canonical(a), "b": _canonical(b)}
                         for k, a, b in self.baseline],
            "warn": [{"key": k, "a": _canonical(a), "b": _canonical(b)}
                     for k, a, b in self.warn],
        }


# ---------------------------------------------------------------------------
# fingerprint
# ---------------------------------------------------------------------------
_NOTE = ("digest は fatal 材料だけの sha256。Stage 3 はこれで走行をグループ分けする "
         "(estimator は fingerprint に入らないので、(digest, estimator) の組で見ること)")


@dataclass(frozen=True)
class ConfigFingerprint:
    """3 バケツ + issue。`meta.json` / `run.json` の `config` ブロックの型付き表現。"""

    fatal: dict
    warn: dict = field(default_factory=dict)
    baseline: dict = field(default_factory=dict)
    issues: tuple[Issue, ...] = ()
    sources: dict = field(default_factory=dict)
    stage: str = ""

    # -- digest --------------------------------------------------------
    @property
    def digest(self) -> str:
        """`config_fingerprint`。設計 §構成の同一性チェックの本体。"""
        return digest(self.fatal)

    @property
    def short(self) -> str:
        return self.digest[:16]

    @property
    def warn_digest(self) -> Optional[str]:
        """warn バケツの hash。材料が 1 つも無ければ `None` (Stage 2 の `--no-meta`)。"""
        return None if not _any_value(self.warn) else digest(self.warn)

    @property
    def baseline_digest(self) -> Optional[str]:
        """適用中 SF のスナップショットの hash。取っていなければ `None`。"""
        return None if not _any_value(self.baseline) else digest(self.baseline)

    # -- issue ---------------------------------------------------------
    @property
    def fatal_issues(self) -> list[Issue]:
        return [i for i in self.issues if i.severity == FATAL]

    @property
    def warn_issues(self) -> list[Issue]:
        return [i for i in self.issues if i.severity == WARN]

    @property
    def ok(self) -> bool:
        """fatal な issue が 1 件も無い。**digest 一致とは独立の条件**。"""
        return not self.fatal_issues

    def with_issues(self, issues: Iterable[Issue]) -> "ConfigFingerprint":
        """issue を足した複製 (呼び出し側が後から検証を足せるように)。"""
        return ConfigFingerprint(
            fatal=self.fatal, warn=self.warn, baseline=self.baseline,
            issues=tuple(self.issues) + tuple(issues), sources=self.sources,
            stage=self.stage)

    # -- 比較 ----------------------------------------------------------
    def compare(self, other: "ConfigFingerprint") -> ConfigDiff:
        return ConfigDiff(
            fatal=diff_materials(self.fatal, other.fatal),
            warn=diff_materials(self.warn, other.warn),
            baseline=diff_materials(self.baseline, other.baseline))

    # -- 入出力 --------------------------------------------------------
    def as_dict(self) -> dict:
        return {
            "schema_version": SCHEMA_VERSION,
            "stage": self.stage or None,
            "digest": self.digest,
            "short": self.short,
            "warn_digest": self.warn_digest,
            "baseline_digest": self.baseline_digest,
            "ok": self.ok,
            "n_fatal": len(self.fatal_issues),
            "n_warn": len(self.warn_issues),
            "issues": [i.as_dict() for i in self.issues],
            "fatal": _ordered(self.fatal, FATAL_KEYS),
            "warn": _ordered(self.warn, WARN_KEYS),
            "baseline": _ordered(self.baseline, BASELINE_KEYS),
            "sources": _canonical(self.sources),
            "note": _NOTE,
        }


def _ordered(d: Mapping, order: Sequence[str]) -> dict:
    """既知キーを `order` の順に並べ、**知らないキーも必ず後ろに残す**。

    落とすと `as_dict()` -> `from_payload()` で digest が変わる。実際に踏んだ:
    `--node-param` が足した材料が `WARN_KEYS` に無くて `as_dict()` で消え、
    Stage 1 の `warn_fingerprint` を Stage 2 が再現できなくなった。
    往復の一致はテストで固定してある。
    """
    keys = [k for k in order if k in d] + [k for k in d if k not in order]
    return {k: _canonical(d[k]) for k in keys}


def _any_value(d: Optional[Mapping]) -> bool:
    """材料が 1 つでも `None` 以外か。全部 `None` のバケツは「取っていない」扱い。"""
    return bool(d) and any(v is not None for v in d.values())


def from_payload(block: Optional[Mapping]) -> Optional[ConfigFingerprint]:
    """書かれた `config` ブロックから復元する (Stage 3 / テスト用)。

    `digest` は材料から再計算されるので、**ブロックの `digest` 欄と一致しなければ
    ブロックが手で編集されている**。`verify_payload()` がそれを見る。
    """
    if not isinstance(block, Mapping) or not isinstance(block.get("fatal"), Mapping):
        return None
    return ConfigFingerprint(
        fatal=dict(block["fatal"]),
        warn=dict(block.get("warn") or {}),
        baseline=dict(block.get("baseline") or {}),
        issues=tuple(Issue(str(i.get("severity", WARN)), str(i.get("code", "")),
                           str(i.get("message", "")))
                     for i in (block.get("issues") or [])
                     if isinstance(i, Mapping)),
        sources=dict(block.get("sources") or {}),
        stage=str(block.get("stage") or ""))


def verify_payload(block: Mapping) -> list[Issue]:
    """`config` ブロックの `digest` 欄が材料と整合しているか。"""
    fp = from_payload(block)
    if fp is None:
        return [_fatal("config_block_unreadable", "config ブロックが読めない")]
    want = block.get("digest")
    if want and want != fp.digest:
        return [_fatal("config_digest_mismatch",
                       f"config ブロックの digest が材料と合わない "
                       f"({short(want)}... != {fp.short}...)。手で編集された可能性がある")]
    return []


# ---------------------------------------------------------------------------
# fatal バケツ
# ---------------------------------------------------------------------------
def fatal_materials(ss: sfsec.SectionSet,
                    params: Optional[sfsec.AggregationParams] = None,
                    pose_source: Optional[str] = None) -> dict:
    """sections.yaml と集計条件 (と pose の出どころ) から作る。

    **Stage 1 / Stage 2 の両方で同じ値**であることが、`config_fingerprint` を
    グループ分けの鍵として使える前提そのもの。sections 由来の材料は bag も trace も
    見ていないので、Stage 2 が `--no-meta` でも Stage 1 と同じ digest を出せる。

    `pose_source` だけは bag を読まないと分からない唯一の材料なので、Stage 2 は
    Stage 1 の記録から引き継ぐ (`build_stage2()`)。**既定値 `"replay"` / `None` の
    ときはキーごと省く** —— 既存 70 本の run.json の digest を動かさないため。
    """
    p = params or ss.aggregation
    out = {
        "sections_geometry_sha256": ss.geometry_sha256,
        "map_sha256": ss.meta.get("map_sha256"),
        "weights_sha256": ss.weights_sha256,
        "section_ids": list(ss.ids),
        "total_length_m": round(ss.total_length_m, 6),
        # `as_meta()` の疎な形ではなく全キー (実装 #6 残件 2。Phase A の δ、Phase C-ex の delta_model も含む)。
        "aggregation": {k: getattr(p, k)
                        for k in sorted(sfsec.AggregationParams.__dataclass_fields__)},
        "environment": sfenv.EnvParam.from_sections_meta(ss.meta).as_meta(),
    }
    if pose_source and pose_source != POSE_SOURCE_DEFAULT:
        out["pose_source"] = str(pose_source)
    return out


# ---------------------------------------------------------------------------
# warn バケツ
# ---------------------------------------------------------------------------
def warn_materials(meta: Optional[Mapping] = None,
                   ss: Optional[sfsec.SectionSet] = None) -> dict:
    """Stage 1 の meta.json から warn 材料を取る。

    meta.json が無い / 項目が無いときは `None` を入れる。**キーを落とさない**のは、
    「取れなかった」と「取ったら空だった」を後から区別するため (実装 #5 残件 4 の
    `ctx_*` 空列を残した判断と同じ)。
    """
    m = dict(meta or {})
    dbg = dict(m.get("debug_info") or {})
    observed = m.get("observed_gates")
    templates = dbg.get("reason_templates")
    return {
        "sections_file_sha256": m.get("sections_yaml_sha256") or (
            ss.file_sha256 if ss is not None else None),
        "observable_params": m.get("observable_params"),
        "path_qc_params": (m.get("path_qc") or {}).get("params"),
        "topic_map": m.get("topic_map"),
        "topic_presence": m.get("topic_presence"),
        "observed_gates": observed,
        # 実装 #5 残件 1: **未観測が続く項目は永久に検知できない**。それを
        # 「観測できなかったゲートの一覧」として毎走行明示的に残す。
        "gates_unobserved": (
            None if observed is None
            else sorted(k for k in sfdbg.GATE_PARAMS if observed.get(k) is None)),
        # 生の文言は実測値が混ざって毎走行変わるが、雛形は変わらない (実装 #5 の 3)。
        "reason_templates_sha256": None if not templates else digest(templates),
        "node_flags_implied": dbg.get("flags_implied"),
    }


# ---------------------------------------------------------------------------
# baseline バケツ
# ---------------------------------------------------------------------------
def read_ros_params(path) -> dict:
    """ROS パラメータ yaml の `ros__parameters` を平らにして返す。

    `sfagg.debug_info.node_params_from_yaml()` は `GATE_PARAMS` だけを float で
    返す専用版なので、任意のキーを引くこちらを別に置く (向こうを一般化すると
    実装 #5 の検証済みの型付けが緩む)。
    """
    import yaml  # noqa: PLC0415  Stage 2/3 の依存は numpy + pandas + PyYAML のみ

    p = Path(path).expanduser()
    doc = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
    if not isinstance(doc, Mapping):
        raise ConfigError(f"パラメータ yaml の形が読めない: {p}")
    out: dict = {}
    for body in doc.values():
        if isinstance(body, Mapping) and isinstance(body.get("ros__parameters"), Mapping):
            out.update(body["ros__parameters"])
    if not out and isinstance(doc.get("ros__parameters"), Mapping):
        out.update(doc["ros__parameters"])
    if not out:
        raise ConfigError(f"ros__parameters が無い: {p}")
    return out


def read_applied_global_sf(path, key: str = DEFAULT_GLOBAL_SF_KEY) -> float:
    """`vehicle_velocity_converter.param.yaml` の適用中グローバル SF。

    設計 §書き換え提案の `G_old`。`--apply` が書き換えるのと**同じファイルの
    同じキー**を読むこと (別の場所を読むと「適用したのに変わらない」事故になる)。
    """
    params = read_ros_params(path)
    if key not in params:
        raise ConfigError(f"{key} が無い: {path}")
    return float(params[key])


def applied_per_area_sf(env: Optional[Mapping] = None) -> Optional[dict]:
    """per-area SF のスナップショット。`meta.environment` (= `EnvironmentMap.describe()`)
    の `areas` から取る。

    設計 §書き換え提案の `A`。**参照のみ** (`write_target` は global 固定で、
    per-area は同時に動かさない = 二重補正ガード) だが、実効スケール
    `G × A` の併記に要るのでスナップショットは残す。
    """
    areas = (env or {}).get("areas")
    if not isinstance(areas, (list, tuple)):
        return None
    out: dict = {}
    for a in areas:
        if not isinstance(a, Mapping):
            continue
        way = a.get("way_id")
        if way is None:
            continue
        out[str(way)] = a.get("longitudinal_scale_factor")
    return out or None


def baseline_materials(applied_global_sf: Optional[float] = None,
                       applied_per_area_sf_map: Optional[Mapping] = None) -> dict:
    """適用中 SF のスナップショット。

    **これは「変化の検出器」であって適用値の正本ではない。** `as_dict()` を通ると
    `_canonical` の 12 桁丸めがかかるので、実ファイルの
    `0.9959749935162547` は台帳には `0.995974993516` として残る。SF は 1.0 前後で
    意味のある分解能が 1e-4 なので、12 桁は「変わったかどうか」には十分すぎる。

    正本は常に `param_file` の側で、`--apply` (#10) は適用の直前に yaml を
    読み直して行単位で置換すること。**このスナップショットを G_old として
    そのまま書き戻してはいけない** (末尾の桁が落ちる)。
    """
    return {
        "applied_global_sf": applied_global_sf,
        "applied_per_area_sf": dict(applied_per_area_sf_map)
        if applied_per_area_sf_map else None,
    }


# ---------------------------------------------------------------------------
# 単体で分かる検証
# ---------------------------------------------------------------------------
def verify_map(ss: sfsec.SectionSet, map_sha256: Optional[str] = None) -> list[Issue]:
    """`map_sha256` を sections.yaml と実地図の**両方**から取る (設計の表)。

    `map_sha256` が sections.yaml に無いと「地図を差し替えたのに気づかない」穴が
    開く。Stage 1 は自前で実地図と突合して exit 2 しているので、ここで拾うのは
    その手前 (地図を渡していない / yaml に記録が無い) のケース。
    """
    want = ss.meta.get("map_sha256")
    if not want:
        return [_fatal("map_sha256_missing",
                       "sections.yaml に meta.map_sha256 が無い。地図を差し替えても "
                       "fingerprint が動かないので、区間定義を作り直して記録すること")]
    if map_sha256 and map_sha256 != want:
        return [_fatal("map_sha256_mismatch",
                       f"実地図の sha256 が sections.yaml と違う "
                       f"({short(map_sha256)}... != {short(want)}...)")]
    if not map_sha256:
        return [_warn("map_not_verified",
                      "実地図と突合していない (sections.yaml の記録だけを信じている)")]
    return []


def verify_env_param(ss: sfsec.SectionSet, path) -> tuple[Optional[dict], list[Issue]]:
    """sections.yaml の `meta.environment` と実機の `environment_adaptor.param.yaml`。

    設計の表が **fatal**「食い違うとオフライン判定が実機と乖離する」と書いている
    突合。オフラインの `env_all_zero` ハードゲートは LL2 から自分で判定するので、
    subtype → environment_id の対応が実機と違えば **同じ pose を別の環境と読む**。
    """
    p = Path(path).expanduser()
    if not p.exists():
        return None, [_warn("env_param_absent",
                            f"environment_adaptor.param.yaml が無いので突合していない: {p}")]
    try:
        node = sfenv.EnvParam.from_ros_param_yaml(p)
    except (sfenv.EnvironmentError_, ConfigError, OSError) as e:
        return None, [_warn("env_param_unreadable", f"{p}: {e}")]
    mine = sfenv.EnvParam.from_sections_meta(ss.meta)
    # `allowed_environment_ids` は集計側だけの概念なので `EnvParam.diff` の既定どおり外す。
    bad = mine.diff(node)
    issues = [_fatal("env_param_mismatch",
                     "sections.yaml の meta.environment が実機の "
                     f"environment_adaptor.param.yaml と食い違う: {'; '.join(bad)}")] \
        if bad else []
    return node.as_meta(), issues


def verify_node_param(ss: sfsec.SectionSet, path,
                      observed_gates: Optional[Mapping] = None,
                      flags_implied: Optional[Mapping] = None
                      ) -> tuple[Optional[dict], list[Issue]]:
    """`speed_scale_estimator.yaml` との突合。

    3 つ見る:

    1. `allowed_environment_ids` — sections.yaml と食い違えば **fatal**。
       オフラインの `env_all_zero` ゲートの定義そのもの
    2. ゲート閾値 — `debug_info` の実測抽出値と比べる。丸め幅は
       `sfagg.debug_info.compare_gates()` が織り込む。食い違いは **warn**
       (本設計の観測量はノードのゲートに依存しないため)
    3. 有効化フラグ — `flags_implied` (実装 #5 の 4) と比べる。`None` は不明なので
       比較しない (`False` と断定するとノードの申し送りが誤る)

    戻り値の第 1 要素は **warn バケツにそのまま merge できる形** (`node_*` の
    3 キー)。比較の結果は issue 側にしか出さない。
    """
    p = Path(path).expanduser()
    if not p.exists():
        return None, [_warn("node_param_absent",
                            f"speed_scale_estimator.yaml が無いので突合していない: {p}")]
    try:
        params = read_ros_params(p)
    except (ConfigError, OSError) as e:
        return None, [_warn("node_param_unreadable", f"{p}: {e}")]

    issues: list[Issue] = []
    # **パスも比較結果も入れない。** パスはワークスペースを移すだけで digest を
    # 動かす (`sources` 側に入る)。比較結果は `observed_gates` と下の材料から
    # 導出できるので、持つと同じ事実が 2 箇所に出る。読む側が要るのは issue のほう。
    rec: dict = {}

    # ① allowed_environment_ids
    mine = tuple(sfenv.EnvParam.from_sections_meta(ss.meta).allowed_environment_ids)
    theirs_raw = params.get("allowed_environment_ids")
    theirs = tuple(int(v) for v in theirs_raw) if isinstance(theirs_raw, (list, tuple)) \
        else None
    rec["node_allowed_environment_ids"] = list(theirs) if theirs is not None else None
    if theirs is None:
        issues.append(_warn("allowed_env_ids_absent",
                            f"{p} に allowed_environment_ids が無い"))
    elif theirs != mine:
        issues.append(_fatal(
            "allowed_env_ids_mismatch",
            f"allowed_environment_ids が実機と違う: sections.yaml {list(mine)} != "
            f"ノード {list(theirs)}。env_all_zero ゲートの定義が実機と乖離する"))

    # ② ゲート閾値
    expected = {k: float(params[k]) for k in sfdbg.GATE_PARAMS if k in params}
    rec["node_gate_params"] = expected
    if observed_gates is None:
        issues.append(_warn("gates_unobservable",
                            "debug_info が無いのでノードのゲート閾値を突合できない"))
    else:
        cmp = sfdbg.compare_gates(dict(observed_gates), expected)
        bad = [f"{k}: 実測 {v['observed']} != yaml {v['expected']}"
               for k, v in cmp["params"].items() if v["status"] == "mismatch"]
        if bad:
            issues.append(_warn(
                "gate_mismatch",
                "ノードのゲート閾値が yaml と違う: " + "; ".join(bad)
                + " (観測量には影響しないが、ノードの棄却記録の読みが変わる)"))
        never = [k for k, v in cmp["params"].items() if v["status"] == "unobserved"]
        if never:
            # 実装 #5 残件 1。**「一致」ではなく「未検証」**であることを明示する。
            issues.append(_warn(
                "gates_unobserved",
                "その棄却が 1 度も起きていないので閾値を検証できないゲート: "
                + ", ".join(sorted(never))
                + "。構成変化の検知は reason_templates と併用すること"))

    # ③ 有効化フラグ
    flags = {k: params.get(k) for k in NODE_FLAG_PARAMS if k in params}
    rec["node_flags"] = flags
    for k, want in flags.items():
        got = (flags_implied or {}).get(k)
        if got is None or not isinstance(want, bool):
            continue          # 不明。`False` と断定しない (実装 #5 の 4)
        if bool(got) != bool(want):
            issues.append(_warn(
                "node_flag_mismatch",
                f"{k}: yaml {want} だが bag の debug_info からは {got} と読める"))
    return rec, issues


def verify_stage_consistency(fatal_here: Mapping,
                             meta: Optional[Mapping]) -> list[Issue]:
    """Stage 1 の記録と、いま Stage 2 が使っている構成の突合。

    実装 #6 は「fatal / warn の区分は #7 の判断」として差分を run.json に残すだけに
    していた (残件 3)。ここで区分を入れる:

    | 差分 | 区分 | なぜ |
    |---|---|---|
    | `sections_geometry_sha256` / `map_sha256` / `weights_sha256` / `section_ids` / `environment` | **fatal** | passes.csv が別の区間定義・別の地図・別の env 定義で作られている。観測量そのものが別物 |
    | `aggregation` の `WINDOW_KEYS` | **fatal** | 観測量が凍結条件で作られていない。**再抽出しかない** |
    | `aggregation` の `GATE_KEYS` | warn | Stage 1 の出力には影響しない。judge し直しは正当な操作で、run.json に記録が残る |

    `config_fingerprint` そのものは **Stage 2 が再計算した値**を採る。fingerprint は
    「この数字がどの条件で出たか」を表すものなので、CLI で閾値を上書きしたなら
    digest も動くのが正しい (その走行は別条件の走行として台帳に載る)。
    """
    if meta is None:
        return [_warn("meta_json_absent",
                      "Stage 1 の meta.json が無い。warn / baseline 材料が残らず、"
                      "Stage 1 との突合もできない")]

    issues: list[Issue] = []
    block = meta.get("config")
    stage1 = from_payload(block)
    if stage1 is not None:
        issues.extend(verify_payload(block))
        for key, a, b in diff_materials(fatal_here, stage1.fatal):
            root = key.split(".", 1)[0]
            sub = key.split(".", 1)[1] if "." in key else ""
            if root == "aggregation" and sub in sfsec.GATE_KEYS:
                issues.append(_warn(
                    "stage1_gate_diff",
                    f"P2 の閾値が Stage 1 の記録と違う: {sub} {b!r} -> {a!r}"))
            elif root == "aggregation":
                issues.append(_fatal(
                    "stage1_window_diff",
                    f"窓の定義が Stage 1 と違う: {sub or key} {b!r} -> {a!r}。"
                    "**観測量が凍結条件で作られていない** (再抽出すること)"))
            else:
                issues.append(_fatal(
                    "stage1_config_diff",
                    f"{key} が Stage 1 と違う: {b!r} -> {a!r}。"
                    "別の区間定義／地図／env 定義で作られた passes.csv"))
        return issues

    # 実装 #6 以前の meta.json (config ブロックが無い)。設計の表の 2 本だけ見る。
    issues.append(_warn("config_block_absent",
                        "meta.json に config ブロックが無い (実装 #7 より前の Stage 1)。"
                        "sections / map の sha256 だけを突合する"))
    for key, mine in (("sections_geometry_sha256",
                       fatal_here.get("sections_geometry_sha256")),
                      ("map_sha256", fatal_here.get("map_sha256"))):
        theirs = meta.get(key)
        if theirs and mine and theirs != mine:
            issues.append(_fatal(
                "stage1_config_diff",
                f"{key} が Stage 1 と違う ({short(theirs)}... != {short(mine)}...)。"
                "別の区間定義／地図で作られた passes.csv"))
    return issues


# ---------------------------------------------------------------------------
# 組み立て
# ---------------------------------------------------------------------------
def build_stage1(ss: sfsec.SectionSet,
                 params: Optional[sfsec.AggregationParams] = None,
                 meta: Optional[Mapping] = None,
                 *,
                 map_sha256: Optional[str] = None,
                 env_param=None, node_param=None, vehicle_param=None,
                 global_sf_key: str = DEFAULT_GLOBAL_SF_KEY,
                 pose_source: Optional[str] = None,
                 ) -> ConfigFingerprint:
    """Stage 1 の fingerprint。`meta` は書きかけの meta.json (warn 材料の出所)。

    実機側の 3 つの yaml は任意。渡さなければ突合が warn として残るだけで、
    fatal バケツ (= digest) は動かない。

    `pose_source` は bag を読んだ Stage 1 だけが知っている材料で、**ここでしか
    fatal バケツに入らない** (Stage 2 は Stage 1 の記録を引き継ぐ)。
    """
    fatal = fatal_materials(ss, params, pose_source=pose_source)
    warn = warn_materials(meta, ss=ss)
    m = dict(meta or {})
    issues: list[Issue] = []
    sources: dict = {
        "sections": str(ss.path) if ss.path else None,
        "map": m.get("map_file"),
    }

    issues.extend(verify_map(ss, map_sha256 or m.get("map_sha256")))
    if "aggregation" not in ss.meta:
        issues.append(_warn(
            "aggregation_absent",
            "sections.yaml に meta.aggregation が無いので既定値を使った。"
            "凍結条件が yaml に記録されていないと、他の走行と同じ条件だと保証できない"))

    if env_param:
        sources["env_param"] = str(Path(env_param).expanduser())
        node_env, iss = verify_env_param(ss, env_param)
        warn["node_env_param"] = node_env
        issues.extend(iss)

    if node_param:
        sources["node_param"] = str(Path(node_param).expanduser())
        rec, iss = verify_node_param(
            ss, node_param, observed_gates=m.get("observed_gates"),
            flags_implied=(m.get("debug_info") or {}).get("flags_implied"))
        warn.update(rec or {})
        issues.extend(iss)

    # baseline (適用中 SF のスナップショット)。
    g_sf = None
    if vehicle_param:
        sources["vehicle_param"] = str(Path(vehicle_param).expanduser())
        try:
            g_sf = read_applied_global_sf(vehicle_param, key=global_sf_key)
        except (ConfigError, OSError, ValueError) as e:
            issues.append(_warn("applied_global_sf_unreadable", str(e)))
    per_area = applied_per_area_sf(m.get("environment"))
    baseline = baseline_materials(g_sf, per_area)
    if not _any_value(baseline):
        issues.append(_warn(
            "baseline_unknown",
            "適用中 SF のスナップショットを取っていない (--vehicle-param 未指定)。"
            "台帳の x̂_base 区間の区切りを機械的に入れられない (未決事項 2)"))
    elif g_sf is None:
        issues.append(_warn(
            "applied_global_sf_unknown",
            "適用中のグローバル SF が分からない (--vehicle-param 未指定)。"
            "per-area だけでは実効スケール G x A を併記できない"))

    return ConfigFingerprint(fatal=fatal, warn=warn, baseline=baseline,
                             issues=tuple(issues), sources=sources, stage="stage1")


def build_stage2(ss: sfsec.SectionSet,
                 params: Optional[sfsec.AggregationParams] = None,
                 meta: Optional[Mapping] = None) -> ConfigFingerprint:
    """Stage 2 の fingerprint。

    fatal バケツは **自分で再計算する** (sections.yaml + 使った閾値から作れる)。
    warn / baseline は bag しか知らない材料なので **Stage 1 の記録を引き継ぐ**。
    `--no-meta` なら両方 `None` になり、その旨が warn issue に残る。

    **`pose_source` だけは fatal なのに再計算できない** (bag を読まないと分からない)
    ので、Stage 1 の fatal バケツから引き継ぐ。`--no-meta` では引き継げず、既定の
    `"replay"` 扱い (= キー無し) になる —— 生 bag の走行を `--no-meta` で judge し直すと
    digest が replay 側に化けるので、その場合は warn issue を残す。
    """
    stage1 = from_payload((meta or {}).get("config"))
    fatal = fatal_materials(
        ss, params,
        pose_source=(stage1.fatal.get("pose_source") if stage1 else None))
    if stage1 is not None:
        warn = dict(stage1.warn)
    elif meta is not None:
        # 実装 #7 より前の meta.json。材料は生のキーとして入っている。
        warn = warn_materials(meta, ss=ss)
    else:
        # `--no-meta`。**`ss.file_sha256` だけで warn バケツを作ってはいけない** —
        # 「トピック構成もノードのゲートも分かっていない」のに warn_fingerprint が
        # 出てしまい、Stage 1 の値と食い違って「構成が変わった」と誤読される。
        warn = warn_materials(None)
    baseline = dict(stage1.baseline) if stage1 else baseline_materials()

    # **Stage 1 の issue を必ず引き継ぐ。** Stage 3 が読むのは run.json だけなので、
    # 引き継がないと「実機の environment_adaptor.param.yaml と食い違っている」
    # のような Stage 1 でしか分からない fatal が判定に届かない。出所が分かるように
    # 文言だけ前置きする (`code` は機械突合に使うので触らない)。
    issues: list[Issue] = [Issue(i.severity, i.code, f"(Stage 1) {i.message}")
                           for i in (stage1.issues if stage1 else ())]
    issues.extend(verify_stage_consistency(fatal, meta))
    if meta is None:
        issues.append(_warn(
            "pose_source_unknown",
            "Stage 1 の meta.json が無いので pose の出どころを引き継げず、"
            f"既定の {POSE_SOURCE_DEFAULT!r} として digest を作った。"
            "生 bag の走行なら config_fingerprint が Stage 1 と食い違う "
            "(--no-meta で judge し直さないこと)"))
    # sections.yaml だけで分かる破れは Stage 2 でも見る。ただし `map_not_verified`
    # は落とす — **Stage 2 は設計上 bag も地図も見ない層**なので、毎走行出しても
    # 打つ手が無い (実地図との突合は Stage 1 の責務で、そちらに記録が残る)。
    issues.extend(i for i in verify_map(ss) if i.code != "map_not_verified")
    if "aggregation" not in ss.meta:
        issues.append(_warn(
            "aggregation_absent",
            "sections.yaml に meta.aggregation が無いので既定値で判定した"))
    if not _any_value(warn):
        issues.append(_warn("config_warn_unknown",
                            "warn 材料 (トピック構成・ノードのゲート実測値) が無い。"
                            "Stage 1 の meta.json を渡すこと"))
    sources = dict(stage1.sources) if stage1 else {}
    sources["sections"] = str(ss.path) if ss.path else None
    return ConfigFingerprint(fatal=fatal, warn=warn, baseline=baseline,
                             issues=tuple(issues), sources=sources, stage="stage2")


# ---------------------------------------------------------------------------
# Stage 3 のためのグループ分け
# ---------------------------------------------------------------------------
def fingerprint_of(run: Mapping) -> Optional[str]:
    """run.json / meta.json から `config_fingerprint` を取る。"""
    d = run.get("config_fingerprint")
    if isinstance(d, str) and d:
        return d
    fp = from_payload(run.get("config"))
    return fp.digest if fp else None


UNKNOWN = "(unknown)"
# 「この軸は効かせない」を表す値。鍵の要素を増やしても**既存の群が割れない**ように、
# 注入が無ければ全要素がこれになる (= 2 要素時代と同じ分かれ方)。
NA = "-"

# 走行 dict に後から差す鍵の材料。run.json には無い値なので、Stage 3 が解決して注入する
# (`sfagg.decide.annotate_runs`)。`_date` と同じ流儀で、保存される run.json は汚さない。
PCD_DIGEST_KEY = "_pcd_digest"
EPOCH_ID_KEY = "_epoch_id"


class GroupKey(NamedTuple):
    """Stage 3 の母集団の鍵。**この 4 つが揃って初めて「同じ条件」**。

    | 要素 | 何を押さえるか | どこから |
    |---|---|---|
    | `fingerprint` | 区間幾何・LL2・重み・δ・環境・pose の出どころ | run.json |
    | `estimator` | 観測量そのもの (arc / regress_arc …) | run.json |
    | `pcd_digest` | **車両が使った PCD 点群地図の内容** | `map_digests.yaml` |
    | `epoch_id` | 宣言された測定エポック (整備・キャリブ・NDT) | `policy.yaml` |

    後ろ 2 つは 2026-10-14 に足した (設計書 §6.4 / 実装計画 §S3)。
    **`config_fingerprint` には入れていない。** 入れると既存 1,230 走行の digest が
    全部動いてベースラインを凍結し直すことになるのに対し、鍵に足すだけなら
    レジストリや宣言を後から直しても **Stage 3 を回すだけ**で済む
    (車両の bag は後日消えるので、再ダウンロードを前提にできない)。
    """

    fingerprint: str
    estimator: str
    pcd_digest: str = NA
    epoch_id: str = NA

    def __str__(self) -> str:
        return format_group_key(self)


def group_key(r: Mapping) -> GroupKey:
    """走行 1 本の鍵。

    `estimator` を混ぜる理由 —— `sfagg.aggregate` の `ESTIMATORS` の注記のとおり、
    **`estimator` は意図的に `config_fingerprint` の材料に入れていない**
    (Stage 1 が全推定量を計算するので、入れると Stage 1 と Stage 2 の digest が
    原理的に一致しなくなる)。その代わりに「Stage 3 は `(config_fingerprint,
    estimator)` の組でグループ分けすること」が設計の約束で、**この関数がその約束**。

    digest だけで束ねると、同じ `runs/` に貯まった `--estimator arc` の run.json と
    既定 (`regress_arc`) の run.json が 1 グループになり、**観測量が違う x̂_run
    (端点比で 0.01〜0.02% 違う) が黙って一緒に平均される。**

    `pcd_digest` / `epoch_id` は注入されていなければ `NA` になり、鍵の分かれ方は
    2 要素時代と一致する。
    """
    return GroupKey(fingerprint_of(r) or UNKNOWN,
                    str(r.get("estimator") or UNKNOWN),
                    str(r.get(PCD_DIGEST_KEY) or NA),
                    str(r.get(EPOCH_ID_KEY) or NA))


def format_group_key(key, *, full: bool = True) -> str:
    """鍵の文字列化。

    `full=False` は**旧形式（2 要素）**。`baseline.json` の `group_key` はこちらで書く
    —— 後ろ 2 軸は `pcd_digest` / `epoch_id` として別キーに持たせてあり、
    1 つの文字列に 4 つ詰めると**既存の凍結出力とバイト一致しなくなる**（R0 の回帰）。
    """
    k = as_group_key(key)
    if not full:
        return f"{k.fingerprint}@{k.estimator}"
    return "@".join((k.fingerprint, k.estimator, k.pcd_digest, k.epoch_id))


def as_group_key(key) -> GroupKey:
    """`GroupKey` / 文字列のどちらでも `GroupKey` にする。

    **旧形式 (2 要素 `"<digest>@<estimator>"`) を受ける。** 2026-10-14 より前に
    凍結した baseline.json がその形なので、読めなくなると全ベースラインが無効になる。
    足りない要素は `NA` (= その軸では比較しない) として埋める。
    """
    if isinstance(key, GroupKey):
        return key
    parts = str(key).split("@")
    if len(parts) == 2:
        return GroupKey(parts[0] or UNKNOWN, parts[1] or UNKNOWN)
    if len(parts) == 4:
        return GroupKey(*(p or NA for p in parts))
    return GroupKey(str(key), UNKNOWN)


def same_group_key(a, b) -> bool:
    """2 つの鍵が同じ母集団を指すか。**旧形式との比較は共通する軸だけで行う。**

    旧形式のベースラインは `pcd_digest` / `epoch_id` を知らない。それを不一致として
    扱うと、改修した瞬間に既存のベースラインが全部弾かれる。知らない軸は `NA` で
    入っているので、**どちらかが `NA` の軸は比較しない**。
    """
    ka, kb = as_group_key(a), as_group_key(b)
    for x, y in zip(ka, kb):
        if x == NA or y == NA:
            continue
        if x != y:
            return False
    return True


def describe_group_key(key, n: int = 16) -> str:
    """表示用。`"d76a3af379dbc358... / regress_arc / map 48d1bf4b / E2"`。"""
    k = as_group_key(key)
    out = f"{short(k.fingerprint, n)}... / {k.estimator}"
    if k.pcd_digest != NA:
        out += f" / map {short(k.pcd_digest, 8)}"
    if k.epoch_id != NA:
        out += f" / {k.epoch_id}"
    return out


def group_runs(runs: Iterable[Mapping]) -> dict[GroupKey, list[str]]:
    """`{group_key: [run_id, ...]}`。**鍵が 2 つ以上あれば混ぜてはいけない。**

    設計 §構成の同一性チェック: 「Stage 3 は `config_fingerprint` の異なる走行を
    黙って混ぜない。混ぜるには `--allow-mixed-config` を明示し、その事実が
    レポートと台帳の両方に残る」。この関数はその判断材料だけを作る。
    """
    out: dict[GroupKey, list[str]] = {}
    for r in runs:
        out.setdefault(group_key(r), []).append(str(r.get("run_id") or ""))
    return out


def group_clusters(runs: Iterable[Mapping]) -> list[tuple[GroupKey, list[str]]]:
    """`group_runs()` を**両方が値を持つ軸だけ**で束ね直したもの。

    鍵の軸を増やしたとき、古い資産 (2026-10-14 より前に凍結した baseline.json など) は
    `pcd_digest` / `epoch_id` を知らず `NA` で入ってくる。それを exact 一致で割ると
    **「ベースラインと判定群が別母集団」になって全部止まる**ので、知らない軸は比較しない
    (`same_group_key`)。両方が値を持つ軸で食い違ったときだけ別クラスタになる。

    `NA` はワイルドカードなので厳密には推移律が成り立たない。先に来たクラスタに
    吸収させる貪欲法で、**実際に混ざるのは「古い資産 1 つ＋現行の鍵 1 つ」**という形だけ。
    """
    clusters: list[tuple[GroupKey, list[str]]] = []
    for key, ids in group_runs(runs).items():
        for i, (rep, members) in enumerate(clusters):
            if same_group_key(rep, key):
                # 情報量の多い方 (NA が少ない方) を代表にする。
                better = key if sum(x == NA for x in key) < sum(x == NA for x in rep) else rep
                clusters[i] = (better, members + ids)
                break
        else:
            clusters.append((key, list(ids)))
    return clusters


def mixed_config(runs: Sequence[Mapping]) -> bool:
    return len(group_clusters(runs)) > 1


def explain_groups(runs: Sequence[Mapping]) -> list[str]:
    """グループが割れた理由を、先頭のグループを基準に名指しする。

    束ね方は `group_clusters()` と揃える。**`group_runs()` の生の鍵で基準を選ぶと
    `NA` の多い鍵 (古い baseline.json 由来) が基準になり**、「`-` から `E2` に変わった」
    という読めない差分説明になる。
    """
    clusters = group_clusters(runs)
    if len(clusters) <= 1:
        return []
    by_key: dict[GroupKey, ConfigFingerprint] = {}
    for r in runs:
        fp = from_payload(r.get("config"))
        if fp is not None:
            by_key.setdefault(group_key(r), fp)
    keys = [k for k, _ in clusters]
    base_key = keys[0]
    base = by_key.get(base_key)
    out = []
    for k in keys[1:]:
        label = describe_group_key(k)
        # **推定量・地図・エポックだけで割れている場合は digest の比較が空になる。**
        # それを「差分を説明できない」と報告すると原因を見失うので、先に名指しする。
        same_fp = (k.fingerprint == base_key.fingerprint)
        if k.estimator != base_key.estimator:
            out.append(f"{label}: 観測量 (estimator) が違う: "
                       f"{base_key.estimator} -> {k.estimator}。"
                       f"x̂_run は推定量ごとに別の量なので、同じ母集団として平均できない")
        if k.pcd_digest != base_key.pcd_digest:
            out.append(f"{label}: **車両が使った PCD 点群地図の内容が違う**: "
                       f"{short(base_key.pcd_digest, 8)} -> {short(k.pcd_digest, 8)}。"
                       f"ε_map が変わるので x̂ の系統差が摩耗と区別できない "
                       f"(未登録の版は 'unknown'。sf_map_digest.py で登録する)")
        if k.epoch_id != base_key.epoch_id:
            out.append(f"{label}: 測定エポックが違う: "
                       f"{base_key.epoch_id} -> {k.epoch_id} (policy.yaml の epochs: の宣言)")
        if same_fp:
            continue
        fp = by_key.get(k)
        if base is None or fp is None:
            out.append(f"{label}: 材料が無いので差分を説明できない")
            continue
        out.extend(f"{label} {line}" for line in base.compare(fp).describe())
    return out


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def _print_fingerprint(fp: ConfigFingerprint) -> None:
    print(f"config_fingerprint  {fp.digest}")
    print(f"  warn_fingerprint     {short(fp.warn_digest, 64)}")
    print(f"  baseline_fingerprint {short(fp.baseline_digest, 64)}")
    print(f"  ok = {fp.ok}   (fatal {len(fp.fatal_issues)} / warn {len(fp.warn_issues)})")

    print("\n[fatal 材料] — この digest が違う走行は平均してはいけない")
    for k in FATAL_KEYS:
        v = fp.fatal.get(k)
        if isinstance(v, Mapping):
            print(f"  {k}:")
            for kk, vv in sorted(v.items()):
                print(f"      {kk:<42} {vv!r}")
        elif isinstance(v, list) and len(v) > 4:
            print(f"  {k:<26} [{len(v)}] {', '.join(map(str, v))}")
        else:
            print(f"  {k:<26} {v!r}")

    print("\n[warn 材料] — x̂ は変わらない。記録して読む")
    for k in WARN_KEYS:
        v = fp.warn.get(k)
        print(f"  {k:<26} {'-' if v is None else canonical_json(v)[:110]}")

    print("\n[baseline 材料] — 変わったら台帳に区切りを入れる")
    for k in BASELINE_KEYS:
        print(f"  {k:<26} {fp.baseline.get(k)!r}")

    if fp.issues:
        print()
        for i in fp.issues:
            out = sys.stderr if i.severity == FATAL else sys.stdout
            print(f"{'!!' if i.severity == FATAL else '!'} {i.code}: {i.message}",
                  file=out)


def _cmd_run_json(specs: Sequence[str]) -> int:
    paths: list[Path] = []
    for spec in specs:
        p = Path(spec).expanduser()
        paths.extend(sorted(p.parent.glob(p.name)) if any(c in p.name for c in "*?[")
                     else [p])
    absent = [str(p) for p in paths if not p.exists()]
    if absent:
        print("エラー: run.json が無い: " + ", ".join(absent), file=sys.stderr)
        return 2
    runs = [json.loads(p.read_text(encoding="utf-8")) for p in paths]
    for r, p in zip(runs, paths):
        fp = from_payload(r.get("config"))
        print(f"{str(r.get('run_id') or p.name):<20} "
              f"{short(fingerprint_of(r))}...  "
              f"warn {short((fp.warn_digest if fp else None), 8)}  "
              f"baseline {short((fp.baseline_digest if fp else None), 8)}  "
              f"P2 {r.get('p2_verdict')}  estimator {r.get('estimator')}")
        for i in (fp.fatal_issues if fp else []):
            print(f"  !! {i.code}: {i.message}", file=sys.stderr)

    groups = group_runs(runs)
    print(f"\nグループ {len(groups)} 個 / {len(runs)} 走行")
    for d, ids in groups.items():
        print(f"  {short(d)}...  {len(ids)} 走行: {', '.join(ids)}")
    if len(groups) > 1:
        print("! 構成が割れている。--allow-mixed-config なしに平均してはいけない",
              file=sys.stderr)
        for line in explain_groups(runs):
            print(f"  {line}", file=sys.stderr)
        return 1
    # estimator は fingerprint に入らないので別に見る (この層の約束)。
    est = sorted({str(r.get("estimator")) for r in runs if r.get("estimator")})
    if len(est) > 1:
        print(f"! estimator が混ざっている: {est}。fingerprint には入らないので "
              "Stage 3 は (digest, estimator) の組で見ること", file=sys.stderr)
        return 1
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="構成フィンガープリント (実装 #7)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("--sections", type=Path, default=None,
                    help="sf_measurement_sections.yaml")
    ap.add_argument("--map", type=Path, default=None,
                    help="lanelet2_map.osm (実 hash を sections.yaml と突合)")
    ap.add_argument("--meta", type=Path, default=None,
                    help="Stage 1 の meta.json (warn / baseline 材料の出所)")
    ap.add_argument("--env-param", type=Path, default=None,
                    help="environment_adaptor.param.yaml (fatal 突合)")
    ap.add_argument("--node-param", type=Path, default=None,
                    help="speed_scale_estimator.yaml (ゲートとフラグの突合)")
    ap.add_argument("--vehicle-param", type=Path, default=None,
                    help="vehicle_velocity_converter.param.yaml (適用中 SF)")
    ap.add_argument("--run-json", nargs="+", default=None,
                    help="run.json を突合してグループ分けする (glob 可)")
    args = ap.parse_args(argv)

    if args.run_json:
        return _cmd_run_json(args.run_json)
    if not args.sections:
        ap.error("--sections か --run-json のどちらかが必要")

    try:
        ss = sfsec.load_sections(args.sections)
        meta = json.loads(Path(args.meta).expanduser().read_text(encoding="utf-8")) \
            if args.meta else None
        map_sha = file_sha256(args.map) if args.map else None
        fp = build_stage1(ss, meta=meta, map_sha256=map_sha,
                          env_param=args.env_param, node_param=args.node_param,
                          vehicle_param=args.vehicle_param)
    except (sfsec.SectionError, sfenv.EnvironmentError_, ConfigError, OSError) as e:
        print(f"エラー: {e}", file=sys.stderr)
        return 2
    _print_fingerprint(fp)
    return 0 if fp.ok else 2


if __name__ == "__main__":
    raise SystemExit(main())
