#!/usr/bin/env python3
"""sfagg.ledger の自己テスト（Phase D #9 の **V9**: 台帳の append-only 性と冪等性）。

    python3 test_sfagg_ledger.py

設計: docs/localization/sigma_run/speed_scale_estimator_offline_aggregation.md §台帳
      docs/localization/phase_D/phase_d_execution_plan.md §4（V9）

見るもの:

    V9a 同じ入力で 2 回流しても `run` 行が重複しない（鍵 = run_id + passes_csv_sha256）
    V9b 同じ `run_id` でも `passes_csv_sha256` が違えば別の行として残る
        （再処理した走行は別の記録。前の記録を消さない）
    V9c **append-only**: 追記しても既存のバイト列が 1 バイトも動かない
    V9d ヘッダは run / decision の列の和集合。関係ない列は空で書く
    V9e `action` が不正な `decision` 行は書けない
    V9f `applied_ts` が埋まった最後の `decision` 行が次の x̂_base の出どころ（計画 §2.1 経路 ①）
"""

from __future__ import annotations

import csv
import shutil
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import ledger as sfled  # noqa: E402

_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def mkrun(rid: str, x: float, sha: str) -> dict:
    return {"run_id": rid, "x_hat_run": x, "p2_verdict": True, "coverage_min": 1.0,
            "n_passes": 2, "n_sections": 2, "estimator": "regress_arc",
            "config_fingerprint": "2" * 64, "map_sha256": "6" * 64,
            "sections_geometry_sha256": "9" * 64, "x_hat_run_chord": x - 1e-4,
            "regress_gap": -0.0455, "_date": "2026-07-23", "_sha256": "a" * 64,
            "tool_version": {"source_sha256": "c" * 64},
            "inputs": {"passes_csv_sha256": sha}}


def main() -> int:
    tmp = Path(tempfile.mkdtemp(prefix="sfled_"))
    try:
        path = tmp / "ledger" / "sf_ledger.csv"
        led = sfled.Ledger(path)
        runs = [mkrun("113252", 0.9971188, "s1"), mkrun("120221", 0.9978802, "s2")]
        road = {"runs": {"113252": {"verdict": "乾"}, "120221": {"verdict": "要注意"}}}

        n, skipped = led.append_runs(runs, label="sw", road=road)
        check("V9 初回は 2 本書く", n == 2 and not skipped, f"n={n}")

        n2, skipped2 = led.append_runs(runs, label="sw", road=road)
        check("V9a 2 回目は 0 本（冪等）", n2 == 0 and sorted(skipped2) == ["113252", "120221"],
              f"n={n2} skipped={skipped2}")

        before = path.read_bytes()
        n3, _ = led.append_runs([mkrun("113252", 0.9971190, "s1-reprocessed")], label="sw")
        after = path.read_bytes()
        check("V9b passes_csv_sha256 が違えば別行として残る", n3 == 1)
        check("V9c append-only（既存のバイト列が動かない）", after.startswith(before),
              f"{len(before)} -> {len(after)}")

        with path.open(newline="", encoding="utf-8") as f:
            rd = csv.DictReader(f)
            header = list(rd.fieldnames or [])
            rows = list(rd)
        check("V9d ヘッダは run / decision の和集合", header == list(sfled.COLUMNS),
              f"{len(header)} 列")
        check("V9d run 行は decision 固有の列が空",
              all(r["action"] == "" and r["delta"] == "" for r in rows))
        check("V9d 路面判定が run 行に残る",
              [r["road_verdict"] for r in rows if r["run_id"] == "120221"][0] == "要注意")
        check("V9d p2_verdict は true/false",
              {r["p2_verdict"] for r in rows} == {"true"})
        check("V9d x̂ は丸めずに書く",
              any(r["x_hat_run"] == repr(0.9971188) for r in rows),
              f"{[r['x_hat_run'] for r in rows][:1]}")

        try:
            led.append_decision({"label": "sw", "action": "yolo"})
            check("V9e action が不正なら書けない", False, "例外が飛ばなかった")
        except ValueError as e:
            check("V9e action が不正なら書けない", "action" in str(e))

        led.append_decision({"label": "sw", "action": "none", "n_runs": 22,
                             "delta": -4.59e-4, "x_bar": 0.997202})
        led.append_decision({"label": "sw", "action": "applied", "n_runs": 22,
                             "x_bar": 0.997202, "applied_ts": "2026-09-18T10:00:00+09:00",
                             "applied_by": "motsu"})
        led.append_decision({"label": "ne", "action": "none", "n_runs": 24})
        cur = led.current_baseline("sw")
        check("V9f applied が埋まった最後の decision を返す",
              cur is not None and cur["applied_by"] == "motsu"
              and cur["x_bar"] == repr(0.997202), f"{cur and cur.get('action')}")
        check("V9f 群が違えば返さない", led.current_baseline("ne") is None)
        check("V9f decision は追記のみ（run 行は消えない）",
              len([r for r in led.rows() if r["record_type"] == "run"]) == 3)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全項目 OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
