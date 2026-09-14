#!/usr/bin/env python3
"""Phase B — ベースライン群と判定群から σ̂_run (プール) と完了条件を出す (Stage 3 の統計部分だけ)。

設計: docs/localization/phase_B/phase_b_execution_plan.md §2.2 / §3 / §4.1 Step 0-4
      docs/localization/sigma_run/speed_scale_estimator_offline_aggregation.md §判定式 (2026-09-14 改訂)

    runs_sw53_pa/*.run.json  ──▶ baseline_sw.json          (--write-baseline。1 回だけ)
    baseline_sw.json + runs_sw53_pb/*.run.json ──▶ σ̂_pooled / CI / c(N) / 合否 / F 比 / 日ごとの群平均

**ROS 不要。** 入力は Stage 2 の `run.json` だけ。手順書 §3 Step 6 の Python 断片を CLI にしたもの。

やること (統計):
  1. 両群とも P2 合格・`(config_fingerprint, estimator)` 単一グループ・`sections_used` 一致を確認
     (食い違えば exit 2。**同じ母集団でなければ足せない**)
  2. σ̂_run = ベースライン群と判定群の分散をプール (df = N_base + N − 2)。等分散は F 比で検査
  3. 完了条件「σ̂ の 90% CI 上限 ≤ 許容上限 c(N) = 目標/√(1/N + 1/N_base)」の合否
     (非プール版 = 判定群だけの std も併記)
  4. 必要 N (点推定 / 非プール CI / プール CI)、進捗の物差し σ̂_pass(N)
  5. 判定群の日ごとの群平均 (Phase C の材料)、`regress_gap` の帯チェック

やらないこと: Δ の有意性判定・提案 patch・台帳。それは Phase D #9 (`sf_decide.py`)。
Δ = x̄_cur − x̂_base は **参考値として出すだけ**。

使い方:
    # ベースラインを固定する (既存 7 本から。手で書かない)
    sf_sigma_run.py --write-baseline baseline_sw.json --baseline-runs 'runs_sw53_pa/*.run.json' --label sw
    # 判定群を足して評価する (--runs は 0 本でもよい = 現状値)
    sf_sigma_run.py --baseline baseline_sw.json --runs 'runs_sw53_pb/*.run.json' \\
        --sections sf_measurement_sections_sw_a4_53_a9_53.yaml [--json report_sw.json]

exit 0 = 完了条件を満たした / 1 = まだ (走行が足りない・等分散が破れている等) / 2 = 入力が同じ母集団でない
"""

from __future__ import annotations

import argparse
import glob
import hashlib
import json
import math
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Optional, Sequence

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import aggregate as sfagg2  # noqa: E402
from sfagg import config as sfcfg  # noqa: E402
from sfagg import sections as sfsec  # noqa: E402
from sfagg import stats as sfst  # noqa: E402

BASELINE_SCHEMA_VERSION = 1
JST = timezone(timedelta(hours=9))


# ---------------------------------------------------------------------------
# 入力
# ---------------------------------------------------------------------------
def expand(specs: Sequence[str]) -> list[Path]:
    out: list[Path] = []
    for spec in specs or ():
        p = Path(spec).expanduser()
        if any(c in str(p) for c in "*?["):
            out.extend(sorted(Path(x) for x in glob.glob(str(p))))
        else:
            out.append(p)
    return out


def load_runs(paths: Sequence[Path]) -> list[dict]:
    runs = []
    for p in paths:
        if not p.exists():
            raise SystemExit(f"エラー: run.json が無い: {p}")
        r = sfagg2.load_run_json(p)
        r["_path"] = str(p)
        r["_sha256"] = hashlib.sha256(p.read_bytes()).hexdigest()
        runs.append(r)
    return runs


def split_accept(runs: Sequence[dict]) -> tuple[list[dict], list[tuple[str, str]]]:
    """P2 合格かつ x̂_run が有限な走行だけを通す。落ちた走行は理由つきで返す (手順書 §5 最終行)。"""
    ok, rejected = [], []
    for r in runs:
        rid = str(r.get("run_id") or Path(r["_path"]).name)
        if not r.get("p2_verdict"):
            failed = r.get("p2_failed_sections") or []
            hist = r.get("p2_gate_histogram") or {}
            rejected.append((rid, f"P2 棄却: 区間 {failed} / ゲート {hist}"))
            continue
        x = r.get("x_hat_run")
        if x is None or not math.isfinite(float(x)):
            rejected.append((rid, "x̂_run が無い (sections_used が揃っていない)"))
            continue
        ok.append(r)
    return ok, rejected


def run_date(r: dict) -> Optional[str]:
    """bag の開始時刻 (JST) から日付。`inputs.stage1_bags.start_ns` に無ければ None。"""
    if r.get("_date"):
        return str(r["_date"])            # baseline.json から復元した走行
    bags = ((r.get("inputs") or {}).get("stage1_bags")) or {}
    ns = bags.get("start_ns")
    if ns is None:
        for b in bags.get("bags") or []:
            if b.get("start_ns") is not None:
                ns = b["start_ns"]
                break
    if ns is None:
        return None
    return datetime.fromtimestamp(int(ns) / 1e9, tz=JST).strftime("%Y-%m-%d")


def population_issues(base: Sequence[dict], cur: Sequence[dict],
                      baseline_doc: Optional[dict]) -> list[str]:
    """同じ母集団として足してよいかの検査。**1 件でもあれば exit 2。**"""
    issues: list[str] = []
    allruns = list(base) + list(cur)
    if not allruns:
        return ["走行が 1 本も無い"]
    groups = sfcfg.group_runs(allruns)
    if len(groups) > 1:
        issues.append(f"(config_fingerprint, estimator) が {len(groups)} グループに割れている: "
                      + " / ".join(f"{sfcfg.describe_group_key(k)} × {len(v)}"
                                   for k, v in groups.items()))
        issues.extend("  " + line for line in sfcfg.explain_groups(allruns))
    sets = {tuple(r.get("sections_used") or ()) for r in allruns}
    if len(sets) > 1:
        issues.append(f"sections_used が走行間で違う: {sorted(sets)} (V7)")
    if baseline_doc is not None and allruns:
        key = sfcfg.group_key(allruns[0])
        if baseline_doc.get("group_key") and baseline_doc["group_key"] != key:
            issues.append("baseline.json の group_key と走行の組が違う: "
                          f"{sfcfg.describe_group_key(baseline_doc['group_key'])} vs "
                          f"{sfcfg.describe_group_key(key)}")
        bsec = tuple(baseline_doc.get("sections_used") or ())
        if bsec and sets and bsec not in sets:
            issues.append(f"baseline.json の sections_used {list(bsec)} と走行の区間集合が違う")
    return issues


# ---------------------------------------------------------------------------
# ベースライン (台帳 #9 ができるまでの置き場)
# ---------------------------------------------------------------------------
def build_baseline(base: Sequence[dict], label: str, note: str = "") -> dict:
    xs = [float(r["x_hat_run"]) for r in base]
    sr = sfst.sigma_run(xs)
    gaps = [float(r["regress_gap"]) for r in base
            if r.get("regress_gap") is not None and math.isfinite(float(r["regress_gap"]))]
    agg = base[0].get("aggregation") or {}
    dates = sorted({d for d in (run_date(r) for r in base) if d})
    return {
        "schema_version": BASELINE_SCHEMA_VERSION,
        "kind": "sf_baseline",
        "label": label,
        "created_at": datetime.now(tz=JST).isoformat(timespec="seconds"),
        "note": note or ("Phase B §2.1: 既存走行を x̂_base のベースライン群として凍結。"
                         "台帳 (Phase D #9 ledger.py) ができたら decision 行に移す"),
        "n_base": sr.n,
        "x_hat_base": sr.x_bar,
        "s_base": sr.sigma_run_raw,                # std(ddof=1)。σ_eff の 1/N_base 項の出どころ
        "s_base_ci": [sr.ci_lo, sr.ci_hi],
        "ci_level": sr.ci_level,
        "x_hat_runs": {str(r["run_id"]): float(r["x_hat_run"]) for r in base},
        "run_ids": [str(r["run_id"]) for r in base],
        "dates": dates,
        "run_dates": {str(r["run_id"]): run_date(r) for r in base},
        "estimator": base[0].get("estimator"),
        "config_fingerprint": sfcfg.fingerprint_of(base[0]),
        "group_key": sfcfg.group_key(base[0]),
        "sections_used": list(base[0].get("sections_used") or []),
        "weights": base[0].get("weights"),
        "delta_ms": agg.get("delta_ms"),
        "map_sha256": base[0].get("map_sha256"),
        "sections_geometry_sha256": base[0].get("sections_geometry_sha256"),
        # 構成ドリフトの検出器の観測範囲 (sections.yaml の meta.qc.regress_gap_band の出どころ)
        "regress_gap_pct": ({"mean": float(np.mean(gaps)), "min": float(min(gaps)),
                             "max": float(max(gaps)), "n": len(gaps)} if gaps else None),
        "sources": [{"run_json": Path(r["_path"]).name, "sha256": r["_sha256"],
                     "stage1_tool_version": ((r.get("inputs") or {}).get("stage1_tool_version") or {}
                                             ).get("source_sha256")} for r in base],
    }


def load_baseline(path: Path) -> dict:
    d = json.loads(path.read_text(encoding="utf-8"))
    if d.get("kind") != "sf_baseline" or not d.get("x_hat_runs"):
        raise SystemExit(f"エラー: {path} は sf_sigma_run.py --write-baseline の出力ではない")
    return d


# ---------------------------------------------------------------------------
# 評価
# ---------------------------------------------------------------------------
def evaluate(xb: Sequence[float], xc: Sequence[float], *, target: float, ci_level: float,
             min_runs: int, f_level: float, k: float) -> dict:
    nb, n = len(xb), len(xc)
    sr_base = sfst.sigma_run(xb, min_runs=min_runs, ci_level=ci_level)
    sr_cur = sfst.sigma_run(xc, min_runs=min_runs, ci_level=ci_level)
    srp = sfst.sigma_run_pooled(xb, xc, min_runs=min_runs, ci_level=ci_level, f_level=f_level)
    cn = sfst.c_n(target, n, nb) if n >= 1 else float("nan")
    cinf = sfst.c_inf(target, nb)
    # 判定側が無いときの「現状値」の読み (Phase A 実施記録 §2.3 と同じ土俵): ベースライン群自身を
    # N=N_base の判定群と見なしたときの c(N_base; N_base) に対して CI 上限がどこにいるか
    c_ref = sfst.c_n(target, nb, nb) if nb >= 1 else float("nan")
    # 判定に使う σ̂: プールが使えればプール、まだ判定群が無ければベースライン単群 (現状値)
    sig = srp.sigma_run_raw if math.isfinite(srp.sigma_run_raw) else sr_base.sigma_run_raw
    out = {
        "n_base": nb, "n": n, "target": target, "ci_level": ci_level, "f_level": f_level,
        "sigma_base": sr_base.as_dict(), "sigma_cur": sr_cur.as_dict(), "sigma_pooled": srp.as_dict(),
        "c_n": cn, "c_inf": cinf,
        "c_ref": c_ref,
        "ref_point_ok": bool(math.isfinite(sig) and sig <= c_ref),
        "ref_ci_ok": bool(math.isfinite(sr_base.ci_hi) and sr_base.ci_hi <= c_ref),
        "f_up_pooled": sfst.f_up(srp.df, ci_level) if srp.df >= 1 else float("nan"),
        "point_ok": bool(n >= 1 and math.isfinite(sig) and sig <= cn),
        "pooled_ok": bool(srp.estimable and srp.ci_hi <= cn),
        "nonpooled_ok": bool(sr_cur.estimable and sr_cur.ci_hi <= cn),
        "f_ok": srp.f_ok,
        "sigma_eff_pooled": sfst.sigma_eff(sig, n, nb) if n >= 1 else float("nan"),
        "dead_band": sfst.dead_band(sfst.sigma_eff(sig, n, nb), k) if n >= 1 else float("nan"),
        "delta": (srp.x_bar - srp.x_bar_base) if n >= 1 else float("nan"),
        "k": k,
        "runs_needed_point": sfst.runs_needed(sig, target, nb),
        "runs_needed_ci_nonpooled": sfst.runs_needed_ci(sig, target, nb, ci_level=ci_level),
        "runs_needed_ci_pooled": sfst.runs_needed_ci(sig, target, nb, df_extra=max(nb - 1, 0),
                                                     ci_level=ci_level),
        # 進捗の物差し: 判定側 N 本目で合格するために必要な σ̂ の上限 (計画書 §3.2)
        "sigma_pass": {m: sfst.c_n(target, m, nb) / sfst.f_up(nb + m - 2, ci_level)
                       for m in (3, 5, 7, 9, 12, 15, 20) if nb + m - 2 >= 1},
    }
    return out


def day_groups(cur: Sequence[dict]) -> dict:
    by: dict[str, list[float]] = {}
    for r in cur:
        by.setdefault(run_date(r) or "(日付不明)", []).append(float(r["x_hat_run"]))
    rows = {d: {"n": len(v), "mean": float(np.mean(v)),
                "std": float(np.std(v, ddof=1)) if len(v) >= 2 else None}
            for d, v in sorted(by.items())}
    means = [v["mean"] for v in rows.values()]
    within = [(v["n"] - 1) * v["std"] ** 2 for v in rows.values() if v["std"] is not None]
    dfw = sum(v["n"] - 1 for v in rows.values() if v["std"] is not None)
    return {
        "days": rows, "n_days": len(rows),
        "between_day_std": float(np.std(means, ddof=1)) if len(means) >= 2 else None,
        "within_day_std": float(math.sqrt(sum(within) / dfw)) if dfw >= 1 else None,
    }


def band_check(cur: Sequence[dict], band: Optional[dict]) -> list[dict]:
    rows = []
    for r in cur:
        g = r.get("regress_gap")
        g = None if g is None or not math.isfinite(float(g)) else float(g)
        inside = None if (band is None or g is None) else bool(band["lo_pct"] <= g <= band["hi_pct"])
        rows.append({"run_id": str(r.get("run_id")), "regress_gap_pct": g, "inside": inside,
                     "date": run_date(r),
                     # Stage 2 が既に見ていればその記録も残す (帯が yaml に入った後の走行)
                     "stage2_inside": (r.get("regress_gap_band") or {}).get("inside")})
    return rows


# ---------------------------------------------------------------------------
# 表示
# ---------------------------------------------------------------------------
def pct(v: Optional[float], nd: int = 4) -> str:
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "-"
    return f"{100.0 * v:.{nd}f}%"


def mark(ok: Optional[bool]) -> str:
    return "✅" if ok else ("❌" if ok is False else "—")


def print_report(label: str, base: Sequence[dict], cur: Sequence[dict], rejected: Sequence[tuple],
                 ev: dict, days: dict, bands: Sequence[dict], band: Optional[dict],
                 baseline_doc: Optional[dict]) -> None:
    nb, n = ev["n_base"], ev["n"]
    sp, sb, sc = ev["sigma_pooled"], ev["sigma_base"], ev["sigma_cur"]
    print(f"=== σ_run (Phase B)  {label}  N_base={nb} / 判定側 N={n}  "
          f"目標 {pct(ev['target'], 3)}  CI {int(ev['ci_level'] * 100)}% ===")
    if base:
        print(f"  グループ {sfcfg.describe_group_key(sfcfg.group_key(base[0]))}  "
              f"区間 {list(base[0].get('sections_used') or [])}")
    if baseline_doc:
        print(f"  ベースライン {baseline_doc.get('label')}  作成 {baseline_doc.get('created_at')}  "
              f"取得日 {baseline_doc.get('dates')}  δ={baseline_doc.get('delta_ms')} ms")
    print(f"\n[1] ベースライン群  N_base={nb}  x̂_base={sb['x_bar']:.6f}  s_base={pct(sb['sigma_run_raw'])}"
          f"  CI [{pct(sb['sigma_run_ci_lo'])}, {pct(sb['sigma_run_ci_hi'])}]")
    for r in base:
        print(f"      {str(r['run_id']):>12s}  {float(r['x_hat_run']):.6f}  {run_date(r) or ''}")
    print(f"\n[2] 判定群  N={n}" + (f"  x̄_cur={sc['x_bar']:.6f}  s_cur={pct(sc['sigma_run_raw'])}"
                                  if n >= 1 else "  (まだ無い → 現状値)"))
    for r, b in zip(cur, bands):
        flag = "" if b["inside"] is None else ("" if b["inside"] else "  ! regress_gap 帯外")
        print(f"      {str(r['run_id']):>12s}  {float(r['x_hat_run']):.6f}  {b['date'] or '':10s}  "
              f"regress_gap {b['regress_gap_pct']:+.4f}%{flag}" if b["regress_gap_pct"] is not None
              else f"      {str(r['run_id']):>12s}  {float(r['x_hat_run']):.6f}  {b['date'] or ''}")
    for rid, why in rejected:
        print(f"      {rid:>12s}  棄却: {why}")

    print(f"\n[3] プール σ̂_run  (df = N_base + N − 2 = {sp['df']})")
    print(f"      σ̂ = {pct(sp['sigma_run_raw'])}   CI [{pct(sp['sigma_run_ci_lo'])}, "
          f"{pct(sp['sigma_run_ci_hi'])}]   f_up={ev['f_up_pooled']:.3f}"
          + ("" if sp["estimable"] else f"   (推定不能: {sp['reason']})"))
    if sp.get("f_ratio") is not None:
        print(f"      F = s_cur²/s_base² = {sp['f_ratio']:.2f}  vs  F_{ev['f_level']:.2f}"
              f"({n - 1},{nb - 1}) = {sp['f_crit']:.2f}  → {'等分散 OK' if sp['f_ok'] else '**破れている** (日間変動の疑い。プールせず [2] の s_cur で読む)'}")
    if n >= 1:
        print(f"      非プール (判定群のみ, df={sc['df']}): σ̂ {pct(sc['sigma_run_raw'])}  "
              f"CI 上限 {pct(sc['sigma_run_ci_hi'])}")

    if n == 0:
        print(f"\n[4] 完了条件 — 判定側 N=0 なので c(N) は未定義。**現状値の読み** "
              f"(ベースライン群を N={nb} の判定群と見なす。Phase A 実施記録 §2.3 と同じ土俵):")
        print(f"      c(N={nb}; N_base={nb}) = {pct(ev['c_ref'])}   到達限界 c(∞) = {pct(ev['c_inf'])}")
        print(f"      {mark(ev['ref_point_ok'])} σ̂ ≤ c(N_base)          (点推定)")
        print(f"      {mark(ev['ref_ci_ok'])} CI 上限 ≤ c(N_base)     (df={sb['df']}。Phase B はここを判定群で埋める)")
    else:
        print(f"\n[4] 完了条件  許容上限 c(N={n}; N_base={nb}) = {pct(ev['c_n'])}   "
              f"到達限界 c(∞) = {pct(ev['c_inf'])}")
        print(f"      {mark(ev['point_ok'])} σ̂ ≤ c(N)              (点推定)")
        print(f"      {mark(ev['pooled_ok'])} CI 上限 ≤ c(N)         (プール。**Phase B の到達点**)"
              + ("" if sp["estimable"] else "   ← 判定側 N が min_runs 未満"))
        print(f"      {mark(ev['nonpooled_ok'])} CI 上限 ≤ c(N)         (非プール。F が破れたときの読み)")
        print(f"      {mark(ev['f_ok'])} 等分散 (F ≤ F_crit)")
    if n >= 1:
        print(f"      σ_eff = σ̂·√(1/N+1/N_base) = {pct(ev['sigma_eff_pooled'])}   "
              f"k·σ_eff = {pct(ev['dead_band'])} (k={ev['k']:g})   "
              f"Δ = x̄_cur − x̂_base = {100 * ev['delta']:+.4f}%   ← 参考値。有意性判定は sf_decide.py (#9)")
    rn = (ev["runs_needed_point"], ev["runs_needed_ci_nonpooled"], ev["runs_needed_ci_pooled"])
    print(f"      必要 N (判定側): 点推定 {rn[0]} / 非プール CI {rn[1]} / プール CI {rn[2]}"
          + (f"   → プールであと {max(rn[2] - n, 0)} 本" if rn[2] is not None else "   → 到達限界の外"))
    print("      進捗の物差し σ̂_pass(N) = c(N)/f_up(N_base+N−2): "
          + "  ".join(f"N={m}:{pct(v)}" for m, v in ev["sigma_pass"].items()))

    print(f"\n[5] 日ごとの群平均 (Phase C の材料)  日数 {days['n_days']}")
    for d, v in days["days"].items():
        print(f"      {d}  N={v['n']}  x̄={v['mean']:.6f}  "
              + (f"日内 std {pct(v['std'])}" if v["std"] is not None else "日内 std -"))
    if days["between_day_std"] is not None:
        print(f"      日間 std (群平均の std) {pct(days['between_day_std'])}   "
              f"日内 std (プール) {pct(days['within_day_std'])}")
    elif n:
        print("      ! 1 日ぶんしか無い。手順書 §5「N に別日の走行が含まれている」は未達")

    print("\n[6] regress_gap の帯 (構成ドリフトの検出器)")
    if band is None:
        print("      帯が無い (--sections の meta.qc.regress_gap_band か baseline.json の regress_gap_pct)")
    else:
        outside = [b["run_id"] for b in bands if b["inside"] is False]
        print(f"      帯 [{band['lo_pct']:+.4f}, {band['hi_pct']:+.4f}]%"
              + (f"  ベースライン {band['baseline_pct']:+.4f}%" if band.get("baseline_pct") is not None else "")
              + f"  → 帯外 {len(outside)}/{len(bands)}" + (f": {outside}" if outside else ""))


# ---------------------------------------------------------------------------
def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--baseline", type=Path, default=None,
                    help="--write-baseline で作った baseline_<dir>.json")
    ap.add_argument("--baseline-runs", nargs="*", default=None,
                    help="ベースライン群の run.json (glob 可)。--baseline の代わりに直接渡す")
    ap.add_argument("--runs", nargs="*", default=[],
                    help="判定群の run.json (glob 可)。0 本でもよい (= 現状値)")
    ap.add_argument("--sections", type=Path, default=None,
                    help="sections.yaml。meta.qc.regress_gap_band を帯に使う (無ければ baseline の観測範囲)")
    ap.add_argument("--write-baseline", type=Path, default=None,
                    help="--baseline-runs からベースライン json を書いて終わる")
    ap.add_argument("--label", default="", help="ベースライン / レポートのラベル (sw / ne など)")
    ap.add_argument("--note", default="", help="baseline.json の note")
    ap.add_argument("--target", type=float, default=2e-4, help="σ_eff の目標 (相対量。既定 0.02%%)")
    ap.add_argument("--ci", type=float, default=sfst.DEFAULT_CI_LEVEL, help="σ̂ の CI 水準 (既定 0.90)")
    ap.add_argument("--min-runs", type=int, default=sfst.DEFAULT_MIN_RUNS,
                    help="判定側 N の最小 (既定 3。未満なら値は出すが判定しない)")
    ap.add_argument("--f-level", type=float, default=sfst.DEFAULT_F_LEVEL, help="等分散検定の水準 (既定 0.95)")
    ap.add_argument("--k", type=float, default=sfst.DEFAULT_K, help="デッドバンド係数 (参考表示のみ)")
    ap.add_argument("--json", type=Path, default=None, help="結果を JSON に書く")
    return ap


def main(argv: Optional[Sequence[str]] = None) -> int:
    a = build_parser().parse_args(argv)
    if a.baseline is None and not a.baseline_runs:
        print("エラー: --baseline か --baseline-runs のどちらかが要る", file=sys.stderr)
        return 2

    baseline_doc: Optional[dict] = None
    if a.baseline is not None:
        if a.baseline_runs:
            print("エラー: --baseline と --baseline-runs は同時に渡せない", file=sys.stderr)
            return 2
        baseline_doc = load_baseline(a.baseline)
        # baseline.json から「走行」を復元する (x̂ と鍵だけの薄い run 相当)
        base_runs = [{"run_id": rid, "x_hat_run": x, "p2_verdict": True,
                      "estimator": baseline_doc.get("estimator"),
                      "config_fingerprint": baseline_doc.get("config_fingerprint"),
                      "sections_used": baseline_doc.get("sections_used"),
                      "aggregation": {"delta_ms": baseline_doc.get("delta_ms")},
                      "regress_gap": None, "_path": str(a.baseline), "_sha256": "",
                      "_date": (baseline_doc.get("run_dates") or {}).get(rid)}
                     for rid, x in baseline_doc["x_hat_runs"].items()]
        base_rej: list = []
    else:
        base_runs, base_rej = split_accept(load_runs(expand(a.baseline_runs)))
        if base_rej:
            for rid, why in base_rej:
                print(f"! ベースライン候補 {rid} を除外: {why}", file=sys.stderr)
        if not base_runs:
            print("エラー: ベースライン群に採用できる走行が無い", file=sys.stderr)
            return 2

    if a.write_baseline is not None:
        issues = population_issues(base_runs, [], None)
        if issues:
            print("エラー: ベースライン群が同じ母集団でない:\n  " + "\n  ".join(issues), file=sys.stderr)
            return 2
        doc = build_baseline(base_runs, a.label or a.write_baseline.stem, a.note)
        a.write_baseline.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        print(f"baseline を書いた: {a.write_baseline}  N_base={doc['n_base']}  "
              f"x̂_base={doc['x_hat_base']:.6f}  s_base={pct(doc['s_base'])}  "
              f"fingerprint {sfcfg.short(doc['config_fingerprint'])}...  取得日 {doc['dates']}")
        if doc["regress_gap_pct"]:
            g = doc["regress_gap_pct"]
            print(f"  regress_gap 観測範囲 [{g['min']:+.4f}, {g['max']:+.4f}]%  平均 {g['mean']:+.4f}%"
                  "  → sections.yaml の meta.qc.regress_gap_band に写す (外側に丸める)")
        return 0

    cur_runs, cur_rej = split_accept(load_runs(expand(a.runs))) if a.runs else ([], [])
    issues = population_issues(base_runs, cur_runs, baseline_doc)
    if issues:
        print("エラー: 同じ母集団として足せない走行がある (Phase B 計画書 §0「変わらないもの」):\n  "
              + "\n  ".join(issues), file=sys.stderr)
        return 2

    band = None
    ss = None
    if a.sections is not None:
        ss = sfsec.load_sections(a.sections)
        band = sfagg2.regress_gap_band(ss)
        # 区間定義の同一性も見る (ベースラインが指す幾何と同じ yaml か)
        fp0 = base_runs[0].get("sections_geometry_sha256") or (baseline_doc or {}).get("sections_geometry_sha256")
        if fp0 and fp0 != ss.geometry_sha256:
            print(f"エラー: --sections の geometry_sha256 がベースラインと違う "
                  f"({ss.geometry_sha256[:16]}... != {str(fp0)[:16]}...)", file=sys.stderr)
            return 2
    if band is None and baseline_doc and baseline_doc.get("regress_gap_pct"):
        g = baseline_doc["regress_gap_pct"]
        band = {"lo_pct": g["min"], "hi_pct": g["max"], "baseline_pct": g["mean"],
                "source": f"baseline.json の観測範囲 (n={g['n']})"}

    xb = [float(r["x_hat_run"]) for r in base_runs]
    xc = [float(r["x_hat_run"]) for r in cur_runs]
    ev = evaluate(xb, xc, target=a.target, ci_level=a.ci, min_runs=a.min_runs, f_level=a.f_level, k=a.k)
    days = day_groups(cur_runs)
    bands = band_check(cur_runs, band)
    label = a.label or (baseline_doc or {}).get("label") or ""
    print_report(label, base_runs, cur_runs, cur_rej, ev, days, bands, band, baseline_doc)

    if a.json is not None:
        out = {"tool": "sf_sigma_run.py", "label": label,
               "generated_at": datetime.now(tz=JST).isoformat(timespec="seconds"),
               "baseline": (a.baseline and str(a.baseline)) or None,
               "baseline_run_ids": [str(r["run_id"]) for r in base_runs],
               "run_ids": [str(r["run_id"]) for r in cur_runs],
               "rejected": [{"run_id": rid, "reason": why} for rid, why in cur_rej],
               "group_key": sfcfg.group_key(base_runs[0]),
               "evaluation": ev, "days": days, "regress_gap_band": band, "regress_gap_check": bands}
        a.json.write_text(json.dumps(sfagg2._jsonable(out), ensure_ascii=False, indent=2) + "\n",
                          encoding="utf-8")
        print(f"\n  {a.json}")
    return 0 if ev["pooled_ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
