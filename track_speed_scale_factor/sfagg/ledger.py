"""sfagg.ledger — 判定の台帳 `ledger/sf_ledger.csv`（append-only、実装 #9）。

設計: docs/localization/sigma_run/speed_scale_estimator_offline_aggregation.md §台帳
      docs/localization/phase_D/phase_d_execution_plan.md §1 / §4（V9）

**1 ファイル 2 レコード型。** `record_type` が `run` か `decision` かで意味の変わる列を持つ
（設計の表がそうなっている）。両者の列の**和集合**をヘッダにし、関係ない列は空で書く。

    run       走行 1 本の記録。Stage 2 の run.json から作る。**同じ走行を 2 回書かない**
              （鍵 = `run_id` + `passes_csv_sha256`。V9）
    decision  判定 1 回の記録。σ̂ / c(N) / σ_eff / Δ / action と、提案・適用の結果

**append-only。** 既存の行は読むだけで、書き換えも削除もしない。`--apply` が埋めるのは
`applied_ts` / `applied_by` だが、これも**行の書き換えではなく `decision` 行の追記**で行う
（`action=applied`、`parent_ts` で元の提案行を指す）。理由: 台帳は σ_run の実測値がそのまま
読める場所（TODO#1 / S2-1）で、後から値が変わる列があると「いつ何を見て決めたか」が消える。

`applied_ts` が埋まった `decision` 行の `x_bar` が次の $\\hat{x}_{base}$ になる
（計画 §2.1 の更新経路 ①）。
"""

from __future__ import annotations

import csv
import hashlib
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Iterable, Mapping, Optional, Sequence

LEDGER_SCHEMA_VERSION = 1
JST = timezone(timedelta(hours=9))

COMMON_COLUMNS: tuple[str, ...] = ("schema_version", "record_type", "ts", "label")

RUN_COLUMNS: tuple[str, ...] = (
    "run_id", "run_date", "p2_verdict", "x_hat_run", "x_hat_run_latcorr", "x_hat_run_chord",
    "regress_gap_pct", "road_verdict", "coverage_min", "n_passes", "n_sections",
    "sections_sha256", "map_sha256", "config_fingerprint", "estimator",
    "tool_version", "passes_csv_sha256", "run_json_sha256",
)

DECISION_COLUMNS: tuple[str, ...] = (
    "n_runs", "n_days", "run_ids", "n_base", "x_hat_base", "x_bar",
    "sigma_run", "sigma_run_source", "sigma_run_df", "sigma_run_ci_lo", "sigma_run_ci_hi",
    "c_n", "sigma_eff", "sigma_eff_ci_hi", "delta", "k", "dead_band", "significant",
    "action", "reason", "write_target", "old_value", "new_value", "patch_sha256",
    "applied_ts", "applied_by", "parent_ts", "policy_sha256", "config_fingerprint",
    "estimator", "tool_version",
)

# 和集合（順序は COMMON → run 固有 → decision 固有。重複は 1 回だけ）
COLUMNS: tuple[str, ...] = COMMON_COLUMNS + RUN_COLUMNS + tuple(
    c for c in DECISION_COLUMNS if c not in RUN_COLUMNS)

# `action` の値（計画 §2.4）
ACTIONS: tuple[str, ...] = ("none", "proposed", "blocked", "escalated", "applied")


def now_ts() -> str:
    return datetime.now(tz=JST).isoformat(timespec="seconds")


def _fmt(v) -> str:
    if v is None:
        return ""
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, float):
        # x̂ は 1e-6 で突き合わせる約束（設計「6 桁に丸めた値」）なので、台帳は丸めずに
        # repr 相当で書く。丸めるのは表示側（report / print）の仕事。
        return repr(v)
    if isinstance(v, (list, tuple)):
        return " ".join(str(x) for x in v)
    return str(v)


class Ledger:
    """append-only な CSV 台帳。

        led = Ledger(Path("ledger/sf_ledger.csv"))
        added, skipped = led.append_runs(runs, label="sw", road=road)
        led.append_decision({...})
    """

    def __init__(self, path: Path) -> None:
        self.path = Path(path)

    # -- 読み ---------------------------------------------------------------
    def exists(self) -> bool:
        return self.path.exists()

    def rows(self) -> list[dict]:
        if not self.path.exists():
            return []
        with self.path.open(newline="", encoding="utf-8") as f:
            return list(csv.DictReader(f))

    def run_keys(self) -> set[tuple[str, str]]:
        """既に書いてある走行の鍵 `(run_id, passes_csv_sha256)`（V9 の冪等性）。"""
        return {(r.get("run_id") or "", r.get("passes_csv_sha256") or "")
                for r in self.rows() if r.get("record_type") == "run"}

    def decisions(self, label: Optional[str] = None) -> list[dict]:
        return [r for r in self.rows() if r.get("record_type") == "decision"
                and (label is None or r.get("label") == label)]

    def current_baseline(self, label: str) -> Optional[dict]:
        """`applied_ts` が埋まった最後の `decision` 行（= 次の $\\hat{x}_{base}$ の出どころ）。"""
        applied = [r for r in self.decisions(label) if r.get("applied_ts")]
        return applied[-1] if applied else None

    # -- 書き ---------------------------------------------------------------
    def _append(self, records: Sequence[Mapping]) -> int:
        if not records:
            return 0
        self.path.parent.mkdir(parents=True, exist_ok=True)
        new = not self.path.exists()
        with self.path.open("a", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(COLUMNS), extrasaction="ignore")
            if new:
                w.writeheader()
            for rec in records:
                w.writerow({k: _fmt(rec.get(k)) for k in COLUMNS})
        return len(records)

    def append_runs(self, runs: Iterable[Mapping], *, label: str = "",
                    road: Optional[Mapping] = None, ts: Optional[str] = None
                    ) -> tuple[int, list[str]]:
        """走行を `run` 行として追記する。既にある走行（同じ `passes_csv_sha256`）は書かない。"""
        seen = self.run_keys()
        stamp = ts or now_ts()
        recs, skipped = [], []
        for r in runs:
            rid = str(r.get("run_id") or "")
            inputs = r.get("inputs") or {}
            sha = str(inputs.get("passes_csv_sha256") or "")
            if (rid, sha) in seen:
                skipped.append(rid)
                continue
            seen.add((rid, sha))
            verdict = ((road or {}).get("runs") or {}).get(rid, {}).get("verdict") if road else None
            recs.append({
                "schema_version": LEDGER_SCHEMA_VERSION, "record_type": "run", "ts": stamp,
                "label": label, "run_id": rid, "run_date": r.get("_date") or r.get("run_date"),
                "p2_verdict": bool(r.get("p2_verdict")),
                "x_hat_run": r.get("x_hat_run"), "x_hat_run_latcorr": r.get("x_hat_run_latcorr"),
                "x_hat_run_chord": r.get("x_hat_run_chord"),
                "regress_gap_pct": r.get("regress_gap"), "road_verdict": verdict,
                "coverage_min": r.get("coverage_min"), "n_passes": r.get("n_passes"),
                "n_sections": r.get("n_sections"),
                "sections_sha256": r.get("sections_geometry_sha256"),
                "map_sha256": r.get("map_sha256"),
                "config_fingerprint": r.get("config_fingerprint"),
                "estimator": r.get("estimator"),
                "tool_version": (r.get("tool_version") or {}).get("source_sha256"),
                "passes_csv_sha256": sha, "run_json_sha256": r.get("_sha256"),
            })
        return self._append(recs), skipped

    def append_decision(self, dec: Mapping, *, ts: Optional[str] = None) -> dict:
        rec = dict(dec)
        rec.setdefault("schema_version", LEDGER_SCHEMA_VERSION)
        rec["record_type"] = "decision"
        rec.setdefault("ts", ts or now_ts())
        if rec.get("action") not in ACTIONS:
            raise ValueError(f"action が不正: {rec.get('action')!r} (許すのは {ACTIONS})")
        self._append([rec])
        return rec


def sha256_of(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()
