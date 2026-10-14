"""sfagg.runmeta — 走行ごとの車両側メタ（車両 ID・地図版・Autoware 版・FW 版）。

資料: docs/localization/design/measurement_epoch_implementation_plan.md §S2

出どころは `webauto data log-file search` のレスポンスで、`sf_campaign.py` が
走行ごとに `bags/<day>/<run_id>/run_meta.json` に書く。

**`logs/<day>/day_meta.json` を使ってはいけない。** あれは「その日の log-file 検索が
見た版」で、**実際に使った版ではない**（結果評価 §B。09-24 がこれで 2 版に見えていた）。

**bag を消しても残る。** `step_cleanup` が消すのは `*.mcap` / `*.db3` だけなので、
`run_meta.json` は保持期間を過ぎた後もローカルに残り続ける。エポックを後から
引き直せるのはこれが残っているからで、**車両側の bag が消えても再集計はできる**。

読む順番は `run.json` の `vehicle_meta` ブロック（Stage 2 が書く。新しい走行）→
無ければ `bags/*/*/run_meta.json`（既存の走行）。既存 1,230 走行の `run.json` には
`vehicle_meta` が無いので、後者のフォールバックは当分外せない。
"""

from __future__ import annotations

import glob
import json
from pathlib import Path
from typing import Mapping, Optional

# `run.json` に書くブロック名と、拾うキー。
VEHICLE_META_KEY = "vehicle_meta"
META_KEYS: tuple[str, ...] = ("area_map_version_id", "vehicle_id",
                              "autoware_version", "firmware_release_id")


def _first(v):
    """`run_meta.json` は値を**リスト**で持つ（1 走行に複数版が見えることがあるため）。"""
    if isinstance(v, (list, tuple)):
        return v[0] if v else None
    return v


def from_run_meta_doc(doc: Mapping) -> dict:
    """`run_meta.json` の中身 -> `vehicle_meta` ブロック。"""
    return {k: (str(x) if (x := _first(doc.get(k))) is not None else None) for k in META_KEYS}


def read_run_meta(path) -> Optional[dict]:
    """1 本の `run_meta.json` を読む。壊れていたら None。"""
    try:
        doc = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None
    if not isinstance(doc, Mapping):
        return None
    out = from_run_meta_doc(doc)
    out["day"] = doc.get("day")
    return out


def load_campaign(campaign) -> dict[str, dict]:
    """キャンペーン全体の `run_id -> vehicle_meta`（`bags/*/*/run_meta.json`）。"""
    out: dict[str, dict] = {}
    for p in sorted(glob.glob(str(Path(campaign) / "bags" / "*" / "*" / "run_meta.json"))):
        try:
            doc = json.loads(Path(p).read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        rid = doc.get("run_id")
        if not rid:
            continue
        one = from_run_meta_doc(doc)
        one["day"] = doc.get("day")
        out[str(rid)] = one
    return out


def of_run(run: Mapping, campaign_meta: Optional[Mapping[str, dict]] = None) -> dict:
    """1 走行の `vehicle_meta`。`run.json` を先に見て、無ければキャンペーン側で補う。"""
    vm = run.get(VEHICLE_META_KEY)
    if isinstance(vm, Mapping) and any(vm.get(k) for k in META_KEYS):
        return {k: (str(vm[k]) if vm.get(k) is not None else None) for k in META_KEYS}
    if campaign_meta:
        rid = str(run.get("run_id") or "")
        got = campaign_meta.get(rid)
        if got:
            return {k: got.get(k) for k in META_KEYS}
    return {k: None for k in META_KEYS}


def campaign_of_run_json(path) -> Optional[Path]:
    """`<ws>/runs/<g>/<run_id>.run.json` から `<ws>` を推す。

    `sf_decide.py` は policy の glob で `run.json` を受けるだけでキャンペーンを知らないので、
    **置き場の規約から辿る**。規約どおりでなければ None（そのときは `vehicle_meta` 頼み）。
    """
    p = Path(path).resolve()
    if p.parent.parent.name != "runs":
        return None
    ws = p.parent.parent.parent
    return ws if (ws / "bags").is_dir() else None


def load_for_runs(run_json_paths) -> dict[str, dict]:
    """`run.json` のパス列から、関係するキャンペーンの `run_id -> vehicle_meta` を集める。"""
    out: dict[str, dict] = {}
    seen: set[Path] = set()
    for p in run_json_paths:
        ws = campaign_of_run_json(p)
        if ws is None or ws in seen:
            continue
        seen.add(ws)
        out.update(load_campaign(ws))
    return out
