"""sfagg.mapdigest — 車両が使った PCD 点群地図の「内容ダイジェスト」。

資料: docs/localization/design/measurement_epoch_implementation_plan.md §S1

`config_fingerprint` が見ている `map_sha256` は**手元の LL2 ファイル**のハッシュで、
**車両が NDT で実際に使った PCD 点群地図**は見ていない。ここはその穴を埋める。

車両は `map_path:=/opt/autoware/maps` / `pointcloud_map_file:=pcd` で起動し
(`pilot-auto.x2/ansible/playbooks/roles/x2_autoware/files/run.sh`)、その地図は
**FMS (Web.Auto) からダウンロードして配置される**。つまり走行ごとに記録されている
`area_map_version_id` から `webauto map area-map pull` で**同じ内容が取り直せる**。

## ダイジェストの定義

1 タイルを 1 行 `"<名前> <非圧縮長> <CRC-32 を小文字 8 桁>"` に正規化し、
**バイト順にソートして改行で連結、末尾にも改行**を付けた blob の sha256。

    sha256("\\n".join(sorted(lines)) + "\\n")

**CRC-32 を使うのは zip の central directory から解凍せずに取れるから**で、
358 MB・12,193 タイルを展開せずに読める。展開済みディレクトリからは `zlib.crc32` で
同じ値を作るので、**zip でも展開済みでも同じダイジェストになる**。

この定義は結果評価 §B の実査（手作業）と**バイト一致**する。§B の一言だけ残っていた
手順を復元したもので、等価なシェル版は:

    unzip -v pcd.zip | tail -n +4 | head -n -2 | awk '{print $8,$1,$7}' \\
        | LC_ALL=C sort | sha256sum
    # -> 3deda972f8fe61bfe5b036d14483de9bbb717c986b36ceec3ed72a7d3ed6481b (2231 の 3 版とも)

## 全体版と局所版

| 名前 | 範囲 | 用途 |
|---|---|---|
| `pcd_all_sha256` | 全タイル | 調査・§B との突合 |
| `pcd_local_sha256` | **測定区間 ±margin のタイルだけ** | **判定（グループ鍵）** |

判定に局所版を使うのは、$\\varepsilon_{map}$ が効くのは測定区間だけだからで、
`SectionSet.geometry_sha256` が「自分の区間の幾何だけ」を fatal にしているのと同じ流儀。
**遠方のタイルが更新されただけで母集団が割れるのは損しかない。**

局所版は**どの区間集合で切ったか**に依存するので、レジストリでは
`sections_geometry_sha256` ごとに持つ（区間を切り直したら算出し直し）。

**タイル割り（`pointcloud_map_metadata.yaml`）が変われば局所タイル集合の意味が変わる**ので、
`metadata_sha256` も併せて記録し、突合時は一致を要求する。

CLI:
    python3 -m sfagg.mapdigest <map_dir_or_zip>                     # 全体版だけ
    python3 -m sfagg.mapdigest <map_dir> --sections <sections.yaml> # 局所版も
"""

from __future__ import annotations

import argparse
import glob
import hashlib
import os
import sys
import zipfile
import zlib
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Mapping, Optional, Sequence

# 局所タイルの既定マージン [m]。区間の bbox をこれだけ膨らませる。
DEFAULT_MARGIN_M = 150.0

# 読み込みブロック（CRC を回すとき）
_CHUNK = 8 << 20


class MapDigestError(RuntimeError):
    """地図の形が想定と違う / 必要なファイルが無い。"""


# ---------------------------------------------------------------------------
# タイル 1 枚の正規形
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Tile:
    """1 タイル。`name` は**パス無しのファイル名**（zip でも展開済みでも揃うように）。"""

    name: str
    size: int          # 非圧縮長
    crc: int           # CRC-32

    def line(self) -> str:
        return f"{self.name} {self.size} {self.crc:08x}"


def digest_of_tiles(tiles: Iterable[Tile], names: Optional[Sequence[str]] = None
                    ) -> tuple[str, int]:
    """タイル集合のダイジェストと枚数。`names` を与えるとその集合だけに絞る。

    **絞り込みは呼ぶ側の責任で「全部あること」を確かめること**（`missing_tiles()`）。
    無いタイルを黙って飛ばすと、欠けた地図と完全な地図が同じ値にならないかわりに、
    「どちらが欠けているか」が分からなくなる。
    """
    want = None if names is None else set(names)
    lines = sorted(t.line() for t in tiles if want is None or t.name in want)
    blob = ("\n".join(lines) + "\n").encode("utf-8")
    return hashlib.sha256(blob).hexdigest(), len(lines)


# ---------------------------------------------------------------------------
# 読み込み — zip / 展開済みディレクトリのどちらでも同じ Tile になる
# ---------------------------------------------------------------------------
def tiles_from_zip(path) -> list[Tile]:
    """`pcd.zip` の central directory だけを読む（**展開しない**）。"""
    p = Path(path)
    with zipfile.ZipFile(p) as zf:
        out = []
        for info in zf.infolist():
            if info.is_dir():
                continue
            out.append(Tile(name=Path(info.filename).name,
                            size=int(info.file_size), crc=int(info.CRC)))
    if not out:
        raise MapDigestError(f"{p}: zip にファイルが 1 つも無い")
    return out


def tiles_from_dir(path, pattern: str = "*.pcd") -> list[Tile]:
    """展開済みのタイルディレクトリ（車両の `/opt/autoware/maps/pcd` と同じ形）。"""
    p = Path(path)
    out = []
    for f in sorted(p.glob(pattern)):
        if not f.is_file():
            continue
        crc = 0
        with open(f, "rb") as fh:
            for block in iter(lambda: fh.read(_CHUNK), b""):   # noqa: B023
                crc = zlib.crc32(block, crc)
        out.append(Tile(name=f.name, size=f.stat().st_size, crc=crc & 0xFFFFFFFF))
    if not out:
        raise MapDigestError(f"{p}: {pattern} に一致するタイルが無い")
    return out


def load_tiles(source) -> list[Tile]:
    """zip でも展開済みディレクトリでも受ける。"""
    p = Path(source)
    if p.is_file() and p.suffix.lower() == ".zip":
        return tiles_from_zip(p)
    if p.is_dir():
        return tiles_from_dir(p)
    raise MapDigestError(f"{p}: zip でもディレクトリでもない")


# ---------------------------------------------------------------------------
# タイル割り (pointcloud_map_metadata.yaml)
# ---------------------------------------------------------------------------
def load_tile_index(path) -> tuple[dict[str, tuple[float, float]], tuple[float, float], str]:
    """`pointcloud_map_metadata.yaml` を読む。

    書式:

        x_resolution: 20
        y_resolution: 20
        <tile>.pcd: [x, y]        # -> x < X < x+20, y < Y < y+20

    戻り値は `({tile_name: (x, y)}, (res_x, res_y), metadata_sha256)`。
    座標系は **local (MGRS)** で、sections.yaml の `polyline` と同じ系
    （`extract_sf_measurement_sections.py` の `frame: local` の注記）。
    """
    import yaml  # noqa: PLC0415

    p = Path(path)
    raw = p.read_bytes()
    doc = yaml.safe_load(raw.decode("utf-8"))
    if not isinstance(doc, Mapping):
        raise MapDigestError(f"{p}: yaml のトップレベルが辞書でない")
    try:
        res = (float(doc["x_resolution"]), float(doc["y_resolution"]))
    except (KeyError, TypeError, ValueError) as e:
        raise MapDigestError(f"{p}: x_resolution / y_resolution が読めない: {e}") from e
    index: dict[str, tuple[float, float]] = {}
    for k, v in doc.items():
        if k in ("x_resolution", "y_resolution"):
            continue
        if not (isinstance(v, Sequence) and not isinstance(v, str) and len(v) >= 2):
            continue
        index[str(k)] = (float(v[0]), float(v[1]))
    if not index:
        raise MapDigestError(f"{p}: タイルの行が 1 つも無い")
    return index, res, hashlib.sha256(raw).hexdigest()


def local_tiles(sections, index: Mapping[str, tuple[float, float]],
                res: tuple[float, float], margin_m: float = DEFAULT_MARGIN_M) -> list[str]:
    """**測定区間の周辺**のタイル名（昇順・重複なし）。

    区間ごとに bbox を取って `margin_m` 膨らませ、タイルの占有矩形
    `[x, x+res_x) × [y, y+res_y)` と交わるものを拾う。**区間ごとに取るのが要点**で、
    全区間を 1 つの bbox に合併すると、離れた区間の「あいだ」の無関係なタイルまで入る
    （`sf_044` と `sf_102` は route 上の別の場所にある）。
    """
    rx, ry = float(res[0]), float(res[1])
    want: set[str] = set()
    for s in sections:
        xy = s.polyline[:, :2] if hasattr(s, "polyline") else s
        x0 = float(min(p[0] for p in xy)) - margin_m
        x1 = float(max(p[0] for p in xy)) + margin_m
        y0 = float(min(p[1] for p in xy)) - margin_m
        y1 = float(max(p[1] for p in xy)) + margin_m
        for name, (tx, ty) in index.items():
            if tx < x1 and tx + rx > x0 and ty < y1 and ty + ry > y0:
                want.add(name)
    return sorted(want)


def missing_tiles(tiles: Iterable[Tile], names: Iterable[str]) -> list[str]:
    """`names` のうち実体が無いもの。地図が欠けていたら黙って進まないための検出器。"""
    have = {t.name for t in tiles}
    return sorted(n for n in names if n not in have)


# ---------------------------------------------------------------------------
# 地図 1 版ぶんのダイジェスト
# ---------------------------------------------------------------------------
def find_map_parts(root) -> tuple[Path, Path]:
    """地図 1 版のディレクトリから `(タイルの実体, メタデータ yaml)` を解決する。

    次の 3 つの形を受ける:

        <root>/pcd.zip            + <root>/pointcloud_map_metadata.yaml   Web コンソール DL
        <root>/pcd/               + <root>/pointcloud_map_metadata.yaml   車両・webauto pull
        <root>/pcd (1).zip        + <root>/pointcloud_map_metadata (1).yaml  ブラウザの重複名

    **`pointcloud_map.pcd`（1 枚にマージ済み）は受けない。** あれは
    `sh/merge_pcd_maps.sh` が作る派生物で、タイル単位の CRC が取れない。
    """
    p = Path(root).expanduser()
    if p.is_file():
        raise MapDigestError(f"{p}: 地図 1 版のディレクトリを渡すこと")
    metas = sorted(p.glob("pointcloud_map_metadata*.yaml"))
    if not metas:
        raise MapDigestError(f"{p}: pointcloud_map_metadata*.yaml が無い")
    tiles_dir = p / "pcd"
    if tiles_dir.is_dir():
        return tiles_dir, metas[0]
    zips = sorted(p.glob("pcd*.zip"))
    if zips:
        return zips[0], metas[0]
    if (p / "pointcloud_map.pcd").exists():
        raise MapDigestError(
            f"{p}: pointcloud_map.pcd しかない（マージ済みの派生物）。"
            "タイル単位の pcd/ か pcd.zip が要る")
    raise MapDigestError(f"{p}: pcd/ も pcd*.zip も無い")


def digest_of_map(root, sections=None, margin_m: float = DEFAULT_MARGIN_M) -> dict:
    """地図 1 版ぶんのダイジェスト一式。

    `sections` に `SectionSet`（または Section の列）を渡すと局所版も出す。
    """
    src, meta_path = find_map_parts(root)
    tiles = load_tiles(src)
    index, res, meta_sha = load_tile_index(meta_path)
    all_sha, n_all = digest_of_tiles(tiles)
    out = {
        "pcd_all_sha256": all_sha,
        "metadata_sha256": meta_sha,
        "n_tiles_all": n_all,
        "tile_resolution_m": [res[0], res[1]],
        "source_path": str(src),
    }
    if sections is not None:
        names = local_tiles(sections, index, res, margin_m)
        miss = missing_tiles(tiles, names)
        if miss:
            raise MapDigestError(
                f"{root}: 測定区間の周辺タイルが {len(miss)} 枚欠けている "
                f"(例 {miss[:3]})。地図が不完全なのでダイジェストを出さない")
        local_sha, n_local = digest_of_tiles(tiles, names)
        out["pcd_local_sha256"] = local_sha
        out["n_tiles_local"] = n_local
        out["margin_m"] = float(margin_m)
    return out


# ---------------------------------------------------------------------------
# レジストリ (map_digests.yaml)
# ---------------------------------------------------------------------------
# `area_map_version_id -> ダイジェスト` の表。route に依らないので
# ツールのルート直下に 1 本だけ置き、**バージョン管理下に入れる**。
DEFAULT_REGISTRY = Path(__file__).resolve().parent.parent / "map_digests.yaml"
REGISTRY_SCHEMA_VERSION = 1

# `source` の値域。どこから取った版かを残す（§B のような手作業と pull を区別する）。
SOURCES: tuple[str, ...] = ("webauto-pull", "local-zip", "local-dir")

UNKNOWN_DIGEST = "unknown"      # レジストリに無い版
IGNORED_DIGEST = "-"            # policy が `pcd_digest: ignore` のとき


def load_registry(path=None) -> dict:
    """`map_digests.yaml` を読む。無ければ空の表を返す。"""
    import yaml  # noqa: PLC0415

    p = Path(path or DEFAULT_REGISTRY)
    if not p.exists():
        return {"schema_version": REGISTRY_SCHEMA_VERSION, "versions": {}}
    doc = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
    if not isinstance(doc, Mapping):
        raise MapDigestError(f"{p}: yaml のトップレベルが辞書でない")
    doc = dict(doc)
    doc.setdefault("schema_version", REGISTRY_SCHEMA_VERSION)
    if not isinstance(doc.get("versions"), Mapping):
        doc["versions"] = {}
    return doc


def save_registry(reg: Mapping, path=None) -> Path:
    """`map_digests.yaml` を書く。キー順は安定（版 ID の昇順）。"""
    import yaml  # noqa: PLC0415

    p = Path(path or DEFAULT_REGISTRY)
    out = {"schema_version": int(reg.get("schema_version") or REGISTRY_SCHEMA_VERSION),
           "versions": {k: reg["versions"][k] for k in sorted(reg.get("versions") or {})}}
    head = ("# 車両が使った PCD 点群地図の内容ダイジェスト。**手で編集しない**\n"
            "# （`sf_map_digest.py` が追記する）。定義は sfagg/mapdigest.py の docstring。\n")
    p.write_text(head + yaml.safe_dump(out, allow_unicode=True, sort_keys=False),
                 encoding="utf-8")
    return p


def registry_get(reg: Mapping, version_id: str, geometry_sha256: Optional[str] = None
                 ) -> Optional[str]:
    """判定に使うダイジェスト。未登録なら None。

    `geometry_sha256` を与えれば**その区間集合で切った局所版**、省けば全体版を返す。
    局所版は区間の切り方に依存するので、**区間を切り直したら登録し直しになる**
    （そのときは `config_fingerprint` も動くので、どのみち母集団は別になる）。
    """
    ent = (reg.get("versions") or {}).get(str(version_id))
    if not isinstance(ent, Mapping):
        return None
    if geometry_sha256 is None:
        return ent.get("pcd_all_sha256")
    loc = (ent.get("local") or {}).get(str(geometry_sha256))
    return loc.get("pcd_local_sha256") if isinstance(loc, Mapping) else None


def registry_put(reg: dict, version_id: str, digest: Mapping, *,
                 geometry_sha256: Optional[str] = None, source: str = "local-dir",
                 note: str = "", computed_at: Optional[str] = None) -> dict:
    """1 版ぶんを登録（既存があれば局所版だけ足す）。

    **全体版が食い違ったら上書きせずに例外。** 同じ版 ID で中身が変わるのは
    ありえない事態なので、黙って直さない。
    """
    import datetime as _dt  # noqa: PLC0415

    if source not in SOURCES:
        raise MapDigestError(f"source は {SOURCES} のどれか: {source!r}")
    versions = reg.setdefault("versions", {})
    vid = str(version_id)
    ent = versions.get(vid)
    if ent is None:
        ent = versions[vid] = {}
    for k in ("pcd_all_sha256", "metadata_sha256"):
        old, new = ent.get(k), digest.get(k)
        if old is not None and new is not None and old != new:
            raise MapDigestError(
                f"{vid}: 登録済みの {k} と食い違う（登録 {old[:16]}… / 今回 {new[:16]}…）。"
                "同じ版 ID で中身が変わっている。上書きせずに止める")
        if new is not None:
            ent[k] = new
    if digest.get("n_tiles_all") is not None:
        ent["n_tiles_all"] = int(digest["n_tiles_all"])
    ent["source"] = source
    ent["computed_at"] = computed_at or _dt.datetime.now().astimezone().isoformat(
        timespec="seconds")
    if note:
        ent["note"] = note
    if geometry_sha256 and digest.get("pcd_local_sha256"):
        ent.setdefault("local", {})[str(geometry_sha256)] = {
            "pcd_local_sha256": digest["pcd_local_sha256"],
            "n_tiles": int(digest.get("n_tiles_local") or 0),
            "margin_m": float(digest.get("margin_m") or DEFAULT_MARGIN_M)}
    return reg


def resolve_digest(version_id: Optional[str], geometry_sha256: Optional[str],
                   reg: Optional[Mapping] = None) -> str:
    """走行 1 本ぶんの判定用ダイジェスト。未登録・版不明なら `"unknown"`。

    **`unknown` どうしは同じ群になる。** 過去の走行（レジストリを始める前のもの）を
    1 つの群に残したまま、新しい走行だけ内容で割る、という運用がこれで成り立つ。
    """
    if not version_id:
        return UNKNOWN_DIGEST
    r = load_registry() if reg is None else reg
    return registry_get(r, version_id, geometry_sha256) or UNKNOWN_DIGEST


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="PCD 点群地図の内容ダイジェスト")
    ap.add_argument("root", help="地図 1 版のディレクトリ（pcd.zip / pcd/ を含む）")
    ap.add_argument("--sections", nargs="*", default=None,
                    help="sections.yaml。与えると局所版も出す")
    ap.add_argument("--margin", type=float, default=DEFAULT_MARGIN_M,
                    help=f"局所版のマージン [m]（既定 {DEFAULT_MARGIN_M}）")
    a = ap.parse_args(argv)

    secs = None
    if a.sections:
        from sfagg.sections import load_sections  # noqa: PLC0415
        secs = []
        for s in a.sections:
            secs.extend(load_sections(s).sections)
    try:
        d = digest_of_map(a.root, secs, a.margin)
    except MapDigestError as e:
        print(f"エラー: {e}", file=sys.stderr)
        return 2
    for k, v in d.items():
        print(f"{k:20s} {v}")
    return 0


if __name__ == "__main__":
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    raise SystemExit(main())
