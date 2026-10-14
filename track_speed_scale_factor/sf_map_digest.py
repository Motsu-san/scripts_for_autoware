#!/usr/bin/env python3
"""sf_map_digest.py — 車両が使った PCD 点群地図のダイジェストを登録・照合する。

資料: docs/localization/design/measurement_epoch_implementation_plan.md §S1

判定の母集団は `(config_fingerprint, estimator, pcd_digest, epoch_id)` で分かれる。
その `pcd_digest` の正本が `map_digests.yaml` で、本スクリプトだけが追記する。

    # 既に手元にある版から登録（ダウンロード不要）
    python3 sf_map_digest.py --from-dir ~/Downloads/maps_2231/0331 \\
        --version-id 2231-20260331... --sections <campaign>/sections/sections_g*.yaml

    # Web.Auto から取って登録（358 MB/版。実績で 3〜4 週に 1 版）
    python3 sf_map_digest.py --pull 2231-20260915... --project-id x2_dev \\
        --sections <campaign>/sections/sections_g*.yaml

    # キャンペーンに出てくる全版の登録状況
    python3 sf_map_digest.py --check results/campaigns/odaiba_halfyear_j6_15

    python3 sf_map_digest.py --list

**日次処理は自動で `pull` しない。** 未登録の版は `sf_campaign.py` が
`map_version_unregistered` として報告し、判定側（`sf_decide.py`）が
`pcd_digest_unknown` で止める。登録は人が明示的にやる。

ダイジェストの定義（タイル 1 枚 = `"<名前> <非圧縮長> <CRC-32>"`、ソートして連結）は
`sfagg/mapdigest.py` の docstring にある。結果評価 §B の手作業と**バイト一致**する。
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Optional, Sequence

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from sfagg import mapdigest as md  # noqa: E402
from sfagg import runmeta  # noqa: E402
from sfagg.sections import load_sections  # noqa: E402


def area_map_id_of(version_id: str) -> int:
    """`2231-20260708102310245150` -> `2231`。`webauto` が両方を要求するため。"""
    head = str(version_id).split("-", 1)[0]
    if not head.isdigit():
        raise SystemExit(f"エラー: 版 ID から area_map_id を取れない: {version_id!r}")
    return int(head)


def pull_map(version_id: str, project_id: str, dest: Path) -> Path:
    """`webauto map area-map pull` で 1 版を落とし、地図ディレクトリを返す。

    pull の展開レイアウトは版・CLI 版で変わりうるので、**`pointcloud_map_metadata*.yaml`
    を再帰で探してその親**を地図ディレクトリとする（決め打ちしない）。
    """
    argv = ["webauto", "map", "area-map", "pull",
            "--project-id", project_id,
            "--area-map-id", str(area_map_id_of(version_id)),
            "--area-map-version-id", str(version_id),
            "--asset-dir", str(dest)]
    print("$ " + " ".join(argv))
    r = subprocess.run(argv, check=False)
    if r.returncode != 0:
        raise SystemExit(f"エラー: webauto pull が失敗した (exit {r.returncode})")
    metas = sorted(dest.rglob("pointcloud_map_metadata*.yaml"))
    if not metas:
        raise SystemExit(f"エラー: pull したが pointcloud_map_metadata*.yaml が無い: {dest}")
    return metas[0].parent


def load_section_groups(paths: Sequence[str]) -> dict[str, list]:
    """sections.yaml 群 -> `{geometry_sha256: [Section, ...]}`。

    **群ごとに 1 エントリ**にする（`sections_g1` / `sections_g2` は別の区間集合で、
    判定も別のベースラインで走る）。局所ダイジェストは「その群の区間の周辺」なので、
    鍵は `SectionSet.geometry_sha256` そのもの —— `run.json` の
    `sections_geometry_sha256` と同じ値で、判定側はそれで引ける。
    """
    out: dict[str, list] = {}
    for p in paths:
        ss = load_sections(p)
        if not ss.sections:
            raise SystemExit(f"エラー: {p} から区間が 1 つも読めなかった")
        out[ss.geometry_sha256] = list(ss.sections)
    return out


def cmd_register(a: argparse.Namespace) -> int:
    groups = load_section_groups(a.sections) if a.sections else {}
    tmp: Optional[tempfile.TemporaryDirectory] = None
    try:
        if a.pull:
            tmp = tempfile.TemporaryDirectory(prefix="sf_map_pull_")
            root = pull_map(a.pull, a.project_id, Path(tmp.name))
            version_id, source = a.pull, "webauto-pull"
        else:
            root = Path(a.from_dir).expanduser()
            version_id = a.version_id
            if not version_id:
                raise SystemExit("エラー: --from-dir には --version-id が要る")
            source = "local-dir"

        reg = md.load_registry(a.registry)
        try:
            # 区間集合ごとに局所版を出す。**全体版は 1 回で足りる**ので、区間が無ければ
            # 1 回だけ回す（zip は central directory しか読まないので繰り返しても軽い）。
            for geom, secs in (groups.items() or [(None, None)]):
                dig = md.digest_of_map(root, secs, a.margin)
                if str(dig.get("source_path", "")).endswith(".zip"):
                    source = "webauto-pull" if a.pull else "local-zip"
                md.registry_put(reg, version_id, dig, geometry_sha256=geom,
                                source=source, note=a.note)
                for k in ("pcd_all_sha256", "metadata_sha256", "n_tiles_all",
                          "pcd_local_sha256", "n_tiles_local"):
                    if k in dig:
                        print(f"  {k:18s} {dig[k]}")
                if geom:
                    print(f"  区間鍵             {geom}")
        except md.MapDigestError as e:
            print(f"エラー: {e}", file=sys.stderr)
            return 2
        if a.dry_run:
            print("（--dry-run。レジストリは書かない）")
            return 0
        p = md.save_registry(reg, a.registry)
        print(f"登録: {version_id} -> {p}")
        if not groups:
            print("  **--sections を渡していないので全体版だけ**。判定には局所版が要る")
        return 0
    finally:
        if tmp is not None:
            shutil.rmtree(tmp.name, ignore_errors=True)


def cmd_check(a: argparse.Namespace) -> int:
    """キャンペーンに出てくる全版の登録状況。判定を回す前の点検に使う。"""
    ws = Path(a.check).expanduser()
    meta = runmeta.load_campaign(ws)
    if not meta:
        print(f"エラー: {ws} に bags/*/*/run_meta.json が無い", file=sys.stderr)
        return 2
    paths = ([Path(p) for p in a.sections] if a.sections
             else sorted((ws / "sections").glob("sections_g*.yaml")))
    groups = load_section_groups([str(p) for p in paths]) if paths else {}
    if paths:
        print(f"区間: {', '.join(p.name for p in paths)}")
    reg = md.load_registry(a.registry)

    counts: dict[str, int] = {}
    days: dict[str, set] = {}
    for m in meta.values():
        v = m.get("area_map_version_id") or "(不明)"
        counts[v] = counts.get(v, 0) + 1
        days.setdefault(v, set()).add(m.get("day"))

    geoms = list(groups) or [None]
    n_unreg = 0
    print(f"\n{'area_map_version_id':34s} {'走行':>5} {'測定日':>6}  判定用ダイジェスト（区間集合ごと）")
    for v in sorted(counts):
        ds = [md.registry_get(reg, v, g) for g in geoms] if v != "(不明)" else [None]
        if any(d is None for d in ds):
            n_unreg += 1
        shown = " ".join((d[:12] + "…") if d else "**未登録**" for d in ds)
        print(f"{v:34s} {counts[v]:5d} {len(days[v]):6d}  {shown}")
    per_geom = {g: {md.registry_get(reg, v, g) for v in counts if v != "(不明)"} - {None}
                for g in geoms}
    print(f"\n版 {len(counts)} 種 / 未登録 {n_unreg} 種")
    for g, ds in per_geom.items():
        print(f"  区間鍵 {(g or '(全体版)')[:16]}… の内容は {len(ds)} 種")
    if n_unreg == 0 and all(len(ds) == 1 for ds in per_geom.values()):
        print("**全版が同じ内容**＝この母集団は地図では割れない")
    return 0


def cmd_list(a: argparse.Namespace) -> int:
    reg = md.load_registry(a.registry)
    versions = reg.get("versions") or {}
    if not versions:
        print("（レジストリは空）")
        return 0
    for vid in sorted(versions):
        e = versions[vid]
        print(f"{vid}")
        print(f"  all   {e.get('pcd_all_sha256')}  tiles={e.get('n_tiles_all')}")
        print(f"  meta  {e.get('metadata_sha256')}")
        print(f"  src   {e.get('source')}  {e.get('computed_at')}"
              + (f"  {e['note']}" if e.get("note") else ""))
        for geom, loc in sorted((e.get("local") or {}).items()):
            print(f"  local {loc.get('pcd_local_sha256')}  tiles={loc.get('n_tiles')} "
                  f"margin={loc.get('margin_m')}  区間鍵 {geom[:16]}…")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="PCD 点群地図ダイジェストの登録・照合")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--pull", metavar="VERSION_ID",
                   help="webauto map area-map pull して登録する")
    g.add_argument("--from-dir", metavar="DIR",
                   help="手元の地図ディレクトリ（pcd.zip / pcd/ を含む）から登録する")
    g.add_argument("--check", metavar="CAMPAIGN", help="キャンペーンの登録状況を見る")
    g.add_argument("--list", action="store_true", help="レジストリを一覧する")
    ap.add_argument("--version-id", default=None, help="--from-dir のときの area_map_version_id")
    ap.add_argument("--project-id", default="x2_dev", help="--pull のときの project_id")
    ap.add_argument("--sections", nargs="*", default=None,
                    help="sections.yaml（群ごと）。**判定用の局所版にはこれが要る**")
    ap.add_argument("--margin", type=float, default=md.DEFAULT_MARGIN_M,
                    help=f"局所版のマージン [m]（既定 {md.DEFAULT_MARGIN_M}）")
    ap.add_argument("--registry", type=Path, default=None,
                    help=f"レジストリのパス（既定 {md.DEFAULT_REGISTRY}）")
    ap.add_argument("--note", default="", help="レジストリに残す注記")
    ap.add_argument("--dry-run", action="store_true", help="算出だけして書かない")
    a = ap.parse_args(argv)

    if a.list:
        return cmd_list(a)
    if a.check:
        return cmd_check(a)
    return cmd_register(a)


if __name__ == "__main__":
    raise SystemExit(main())
