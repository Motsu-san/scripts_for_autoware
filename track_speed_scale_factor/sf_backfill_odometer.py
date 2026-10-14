#!/usr/bin/env python3
"""sf_backfill_odometer.py — 済んだキャンペーンにオドメーターと適用中 SF を後付けする。

資料: docs/localization/campaign/campaign_result_evaluation.md 作業 2
      docs/localization/design/技術レビュー用設計書_3_システム構成.md §3.10 宿題 #1 / #4

`keep_bags: false` で bag を消したキャンペーンでも、`bags/<day>/<run>/run_meta.json` に
**要求した log-file ID がそのまま残っている**ので、検索をやり直さずに再要求できる。
取るのは記録用の 3 トピックだけなので 1 走行あたり数百 KB・サーバ処理 1 分で済む
（SF 本番の 9 トピックは 6.8 MB/分）。

    python3 sf_backfill_odometer.py --campaign results/campaigns/odaiba_halfyear_j6_15

**`run.json` は書き換えない。** 台帳 `sf_ledger.csv` が `run_json_sha256` を持っているので、
後から中身を足すとその行が検証できなくなる。代わりにサイドカーに出す:

    <campaign>/record/<day>/<run_id>/record.json   走行ごとの全項目
    <campaign>/odometer.csv                        day,odometer_km（`sf_wear_trend.py --odometer`）

新しいキャンペーンでは Stage 1 が `bagio.read_record()` を直接呼べばよく、本スクリプトは
**済んだキャンペーンを救う**ためだけのもの。
"""

from __future__ import annotations

import argparse
import concurrent.futures as cf
import csv
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Optional, Sequence

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from sfagg import bagio  # noqa: E402
from sfagg import campaign as camp  # noqa: E402

RECORD_TOPICS = tuple(bagio.RECORD_TOPICS.values()) + (
    bagio.DEFAULT_TOPICS["velocity"],)        # 適用 SF は velocity_status との比


def plan_runs(campaign: Path, days: Optional[Sequence[str]] = None,
              splits: str = "middle") -> list[dict]:
    """`run_meta.json` から「どの log-file を取り直すか」を決める。

    既定は**真ん中の分割 1 本**。オドメーターは 1 Hz・0.1 km 分解能なので、
    走行あたり 1 本あれば摩耗の x 軸には足りる。`--splits all` で全分割。
    """
    out: list[dict] = []
    for p in sorted(campaign.glob("bags/*/*/run_meta.json")):
        try:
            d = json.loads(p.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        if not d.get("download_ok"):
            continue
        if days and d.get("day") not in set(days):
            continue
        ids = [i for r in (d.get("requests") or []) for i in r]
        if not ids:
            continue
        pick = ids if splits == "all" else [ids[len(ids) // 2]]
        out.append({"day": d["day"], "run_id": d["run_id"], "log_file_ids": pick,
                    "n_splits": len(ids), "vehicle": (d.get("vehicle_id") or [None])[0]})
    return out


def pull(project_id: str, log_file_ids: Sequence[str], target: Path) -> tuple[int, str]:
    argv = ["webauto", "data", "log-file", "pull-filtered-rosbag",
            "--project-id", project_id, "--log-file-ids", ",".join(log_file_ids),
            "--topics", ",".join(RECORD_TOPICS), "--target-dir", str(target)]
    r = subprocess.run(argv, capture_output=True, text=True)
    return r.returncode, (r.stderr or r.stdout)[-400:]


def one(job: dict, campaign: Path, project_id: str, keep: bool,
        dry_run: bool) -> dict:
    """1 走行ぶん取って `record.json` を書く。既にあれば何もしない（冪等）。"""
    dest = campaign / "record" / job["day"] / job["run_id"]
    out = dest / "record.json"
    if out.exists():
        return {**job, "status": "skip", **json.loads(out.read_text(encoding="utf-8"))}
    if dry_run:
        return {**job, "status": "dry-run"}
    dest.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix="sfodo_", dir=str(dest)))
    try:
        rc, msg = pull(project_id, job["log_file_ids"], work)
        if rc != 0:
            return {**job, "status": "download_fail", "detail": msg}
        # `pull-filtered-rosbag` の出力は $target/$filtered_rosbag_id/{file_name}。
        # **収録形式がそのまま出る。** 半年キャンペーンの実測では 2026-07-06 を境に
        # .db3 -> .mcap に変わっている（07-07 だけ .db3 に戻る混在、07-08 以降は全部 .mcap）。
        # 片方しか読まないと 6 月以前が黙って全滅するので両方を拾う。
        files = sorted(str(p) for p in work.glob("*/*")
                       if p.suffix in (".mcap", ".db3"))
        if not files:
            return {**job, "status": "no_bag", "detail": msg}
        rec = bagio.open_run(files).read_record()
        if not rec:
            return {**job, "status": "no_record"}
        out.write_text(json.dumps({**rec, "day": job["day"], "run_id": job["run_id"],
                                   "vehicle": job["vehicle"]},
                                  ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
        return {**job, "status": "ok", **rec}
    finally:
        if not keep:
            shutil.rmtree(work, ignore_errors=True)


def write_odometer_csv(campaign: Path) -> Path:
    """`day,odometer_km`（その日の最小値 = その日の最初の走行の開始値）。

    **今回の実行分ではなく `record/` 全体から作る。** `--limit` や `--days` で
    部分的に回したときに、以前のぶんを取りこぼして CSV を痩せさせないため。
    """
    by_day: dict[str, float] = {}
    for p in sorted(campaign.glob("record/*/*/record.json")):
        try:
            r = json.loads(p.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        km = r.get("odometer_km_start")
        if km is None or not r.get("day"):
            continue
        by_day[r["day"]] = min(by_day.get(r["day"], float("inf")), float(km))
    p = campaign / "odometer.csv"
    with open(p, "w", newline="", encoding="utf-8") as fh:
        fh.write("# sf_backfill_odometer.py が書いた。t2_status.total_distance "
                 "（km・0.1 km 分解能・1 Hz）。\n"
                 "# 値はその日の最初の走行の開始オドメーター。\n")
        w = csv.writer(fh)
        w.writerow(["day", "odometer_km"])
        for day in sorted(by_day):
            w.writerow([day, f"{by_day[day]:.1f}"])
    return p


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--campaign", type=Path, required=True)
    ap.add_argument("--config", type=Path, default=None,
                    help="campaign yaml（project_id の出どころ）。省略時は "
                         "<campaign>/../../../campaign_<name>.yaml を探す")
    ap.add_argument("--project-id", default=None, help="yaml より優先")
    ap.add_argument("--days", nargs="*", default=None)
    ap.add_argument("--splits", choices=("middle", "all"), default="middle")
    ap.add_argument("--parallel", type=int, default=8)
    ap.add_argument("--limit", type=int, default=None, help="先頭 N 走行だけ（試走用）")
    ap.add_argument("--keep-bags", action="store_true", help="落とした bag を消さない")
    ap.add_argument("--dry-run", action="store_true")
    return ap


def main(argv: Optional[Sequence[str]] = None) -> int:
    a = build_parser().parse_args(argv)
    campaign = a.campaign.resolve()
    if not campaign.is_dir():
        print(f"エラー: {campaign} が無い", file=sys.stderr)
        return 2
    project_id = a.project_id
    if not project_id:
        cands = [a.config] if a.config else sorted(
            HERE.glob(f"campaign_*{campaign.name.split('_')[1]}*.yaml"))
        for c in cands:
            if c and Path(c).exists():
                try:
                    project_id = camp.CampaignConfig.load(Path(c)).project_id
                    break
                except Exception:  # noqa: BLE001
                    continue
    if not project_id:
        print("エラー: project_id が決まらない（--project-id か --config を渡す）",
              file=sys.stderr)
        return 2

    jobs = plan_runs(campaign, a.days, a.splits)
    if a.limit:
        jobs = jobs[:a.limit]
    print(f"対象 {len(jobs)} 走行 / project {project_id} / 並列 {a.parallel}"
          f"{' / dry-run' if a.dry_run else ''}")
    rows: list[dict] = []
    done = 0
    with cf.ThreadPoolExecutor(max_workers=max(1, a.parallel)) as ex:
        futs = {ex.submit(one, j, campaign, project_id, a.keep_bags, a.dry_run): j
                for j in jobs}
        for f in cf.as_completed(futs):
            r = f.result()
            rows.append(r)
            done += 1
            if r["status"] not in ("ok", "skip", "dry-run"):
                print(f"  ! {r['day']}/{r['run_id']}: {r['status']} "
                      f"{str(r.get('detail', ''))[:160]}")
            elif done % 25 == 0:
                print(f"  {done}/{len(jobs)} …")
    stat: dict[str, int] = {}
    for r in rows:
        stat[r["status"]] = stat.get(r["status"], 0) + 1
    print("内訳: " + ", ".join(f"{k} {v}" for k, v in sorted(stat.items())))
    got = [r for r in rows if r.get("odometer_km_start") is not None]
    if got:
        p = write_odometer_csv(campaign)
        kms = sorted(float(r["odometer_km_start"]) for r in got)
        print(f"オドメーター {len(got)} 走行 / {kms[0]:,.1f} → {kms[-1]:,.1f} km "
              f"（{kms[-1] - kms[0]:,.0f} km）→ {p}")
        sfs = {round(float(r["applied_global_sf"]), 9)
               for r in got if r.get("applied_global_sf") is not None}
        if sfs:
            print(f"適用中 SF: {sorted(sfs)}"
                  + ("  ← 1 つだけ＝期間中ずっと同じ値" if len(sfs) == 1
                     else "  ← **複数ある。段差の原因を疑うこと**"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
