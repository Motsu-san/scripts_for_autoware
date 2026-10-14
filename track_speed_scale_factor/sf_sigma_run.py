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
  3. 完了条件の合否。**2026-09-17 改訂 (Phase C 実施記録 §14 / ロードマップ §6)**:
       完了条件 = 「σ̂_run の点推定 ≤ 許容上限 c(N) = 目標/√(1/N + 1/N_base)」かつ「N に別日を含む」。
       σ̂ は F が通ればプール、破れたら判定群だけの std (非プール。設計書 §判定式の読み方どおり)。
       旧条件「90% CI 上限 ≤ c(N)」は**併記** (到達状況表に σ_eff の CI 上限として載せる。合否には使わない)。
       F は診断で、合否条件ではない (ベースラインは 1 日、判定群は複数日なので日効果を分散として
       受け入れる限り破れうる)。
  4. 必要 N (点推定 / 非プール CI / プール CI)、進捗の物差し σ̂_pass(N)
  5. 判定群の日ごとの群平均 (Phase C の材料)、`regress_gap` の帯チェック
  6. `--road-state` (phase_c_weather_join.py --write-road-state の JSON) を渡すと、計画 §2.4 の
     路面ルールで 雨中 / ウェット (strict なら 要注意 も) の走行を判定群から外し、棄却として列挙する。
     完了条件の評価にはこれが要る (雨中込みでは σ̂ が 0.053% で点推定でも通らない)。

やらないこと: Δ の有意性判定・提案 patch・台帳。それは Phase D #9 (`sf_decide.py`)。
Δ = x̄_cur − x̂_base は **参考値として出すだけ**。

使い方:
    # ベースラインを固定する (既存 7 本から。手で書かない)
    sf_sigma_run.py --write-baseline baseline_sw.json --baseline-runs 'runs_sw53_pa/*.run.json' --label sw
    # 判定群を足して評価する (--runs は 0 本でもよい = 現状値)
    sf_sigma_run.py --baseline baseline_sw.json --runs 'runs_sw53_pb/*.run.json' \\
        --sections sf_measurement_sections_sw_a4_53_a9_53.yaml [--json report_sw.json]

    # Phase C-ex §9-2: 横位置補正つきの併記列 (run.json の x_hat_run_latcorr) で同じ評価をする。
    # ベースラインも同じ列で読む (baseline.json は両列を持つ)。補正の定義 (sections.yaml の
    # 区間エントリ lateral_correction) が走行間・ベースラインで一致していなければ exit 2
    sf_sigma_run.py --baseline baseline_ne.json --runs 'runs_ne53_pb/*.run.json' --lat-corrected

    # 路面ルール (計画 §2.4) で雨中・ウェットを外して評価する (完了条件の評価はこの形で行う)
    phase_c_weather_join.py --write-road-state road_state.json
    sf_sigma_run.py --baseline baseline_sw.json --runs 'runs_sw53_pb/*.run.json' --road-state road_state.json
exit 0 = 完了条件 (点推定 ≤ c(N) かつ別日を含む) を満たした / 1 = まだ / 2 = 入力が同じ母集団でない
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path
from typing import Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import aggregate as sfagg2  # noqa: E402
from sfagg import config as sfcfg  # noqa: E402
from sfagg import runmeta as sfrm  # noqa: E402
from sfagg import sections as sfsec  # noqa: E402
from sfagg import stats as sfst  # noqa: E402

# 母集団づくりと判定統計は sfagg.decide に置いてある (Phase D Step 0 で移設。計画 §2.2)。
# ここは CLI と表示だけ。**同じ σ̂ を sf_decide.py (#9) も使う。**
from sfagg.decide import (  # noqa: E402
    JST, PCD_DIGEST_MODES, annotate_runs, apply_road_state, apply_temp_correction, band_check,
    build_baseline, day_groups, evaluate, expand, lateral_spec_of, load_baseline, load_runs,
    mark, normalize_epochs, normalize_temp_spec,
    pct, population_issues, run_date, split_accept, temp_spec_of, x_of,
)


def _policy_keys(path) -> tuple[list, str]:
    """`policy.yaml` から母集団の鍵の材料を読む。`--policy` 無しなら既定。

    **ベースラインは判定と同じ条件で凍結しないといけない**ので、正本は policy 側。
    ここが `sf_decide.py` の `load_policy()` と同じ値を見ていることが前提
    (食い違えば `population_issues` が exit 2 で止める)。
    """
    if not path:
        return [], "require"
    import yaml  # noqa: PLC0415

    doc = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    mode = str((doc.get("population") or {}).get("pcd_digest", "require"))
    if mode not in PCD_DIGEST_MODES:
        raise SystemExit(f"エラー: population.pcd_digest は {PCD_DIGEST_MODES} のどれか: {mode!r}")
    return normalize_epochs(doc.get("epochs")), mode



def print_report(label: str, base: Sequence[dict], cur: Sequence[dict], rejected: Sequence[tuple],
                 ev: dict, days: dict, bands: Sequence[dict], band: Optional[dict],
                 baseline_doc: Optional[dict], column: str = "x_hat_run") -> None:
    nb, n = ev["n_base"], ev["n"]
    sp, sb, sc = ev["sigma_pooled"], ev["sigma_base"], ev["sigma_cur"]
    print(f"=== σ_run (Phase B)  {label}  N_base={nb} / 判定側 N={n}  "
          f"目標 {pct(ev['target'], 3)}  CI {int(ev['ci_level'] * 100)}% ===")
    if column != "x_hat_run":
        spec = lateral_spec_of(base[0]) if base else None
        print(f"  **評価列 {column}** (横位置補正つきの併記列。x_hat_run は動かしていない)  "
              + ("補正: " + ", ".join(f"{k} {v['slope_per_m'] * 100:+.4f} %/m (ref {v['lat_ref_m']:+.2f} m)"
                                     for k, v in (spec or {}).items()) if spec else "補正定義なし"))
    if base:
        print(f"  グループ {sfcfg.describe_group_key(sfcfg.group_key(base[0]))}  "
              f"区間 {list(base[0].get('sections_used') or [])}")
    if baseline_doc:
        print(f"  ベースライン {baseline_doc.get('label')}  作成 {baseline_doc.get('created_at')}  "
              f"取得日 {baseline_doc.get('dates')}  δ={baseline_doc.get('delta_ms')} ms")
    print(f"\n[1] ベースライン群  N_base={nb}  x̂_base={sb['x_bar']:.6f}  s_base={pct(sb['sigma_run_raw'])}"
          f"  CI [{pct(sb['sigma_run_ci_lo'])}, {pct(sb['sigma_run_ci_hi'])}]")
    for r in base:
        print(f"      {str(r['run_id']):>12s}  {x_of(r, column):.6f}  {run_date(r) or ''}"
              + (f"  (x̂_run {float(r['x_hat_run']):.6f})" if column != "x_hat_run" else ""))
    print(f"\n[2] 判定群  N={n}" + (f"  x̄_cur={sc['x_bar']:.6f}  s_cur={pct(sc['sigma_run_raw'])}"
                                  if n >= 1 else "  (まだ無い → 現状値)"))
    for r, b in zip(cur, bands):
        flag = "" if b["inside"] is None else ("" if b["inside"] else "  ! regress_gap 帯外")
        extra = f"  (x̂_run {float(r['x_hat_run']):.6f})" if column != "x_hat_run" else ""
        print(f"      {str(r['run_id']):>12s}  {x_of(r, column):.6f}  {b['date'] or '':10s}  "
              f"regress_gap {b['regress_gap_pct']:+.4f}%{flag}{extra}" if b["regress_gap_pct"] is not None
              else f"      {str(r['run_id']):>12s}  {x_of(r, column):.6f}  {b['date'] or ''}{extra}")
    for rid, why in rejected:
        print(f"      {rid:>12s}  棄却: {why}")

    print(f"\n[3] プール σ̂_run  (df = N_base + N − 2 = {sp['df']})")
    print(f"      σ̂ = {pct(sp['sigma_run_raw'])}   CI [{pct(sp['sigma_run_ci_lo'])}, "
          f"{pct(sp['sigma_run_ci_hi'])}]   f_up={ev['f_up_pooled']:.3f}"
          + ("" if sp["estimable"] else f"   (推定不能: {sp['reason']})"))
    if sp.get("f_ratio") is not None:
        print(f"      F = s_cur²/s_base² = {sp['f_ratio']:.2f}  vs  F_{ev['f_level']:.2f}"
              f"({n - 1},{nb - 1}) = {sp['f_crit']:.2f}  → {'等分散 OK (σ̂ はプール)' if sp['f_ok'] else '**破れている** → σ̂ は判定群だけの std (非プール) で読む (診断。合否条件ではない)'}")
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
        src = {"pooled": "プール", "nonpooled": "非プール (F 破れ)", "baseline": "ベースライン単群"}[ev["sigma_used_source"]]
        print(f"\n[4] 完了条件 (2026-09-17 改訂: 点推定)  許容上限 c(N={n}; N_base={nb}) = {pct(ev['c_n'])}   "
              f"到達限界 c(∞) = {pct(ev['c_inf'])}   σ̂ = {pct(ev['sigma_used'])} ({src}, df={ev['sigma_used_df']})")
        print(f"      {mark(ev['point_ok'])} σ̂ ≤ c(N)              (点推定。**完了条件**)"
              + (f"   [プールなら {mark(ev['point_ok_pooled'])} / 非プールなら {mark(ev['point_ok_nonpooled'])}]"))
        print(f"      {mark(ev['multi_day'])} N に別日の走行を含む     (日数 {ev['n_days']}。**完了条件**)")
        print(f"      {mark(ev['ci_ok'])} CI 上限 ≤ c(N)         (旧条件。併記のみ、合否に使わない。CI 上限 {pct(ev['sigma_used_ci_hi'])})")
        print(f"      {mark(ev['f_ok'])} 等分散 (F ≤ F_crit)   (診断。破れたら σ̂ を非プールで読む)")
        print(f"      → 完了条件 {'**満たした**' if ev['complete_ok'] else '未達'}")
    if n >= 1:
        print(f"      σ_eff = σ̂·√(1/N+1/N_base) = {pct(ev['sigma_eff_pooled'])}  (CI 上限で {pct(ev['sigma_eff_ci_hi'])})   "
              f"k·σ_eff = {pct(ev['dead_band'])} (k={ev['k']:g}; CI 上限で {pct(ev['dead_band_ci_hi'])})   "
              f"Δ = x̄_cur − x̂_base = {100 * ev['delta']:+.4f}%   ← 参考値。有意性判定は sf_decide.py (#9)")
    rn = (ev["runs_needed_point"], ev["runs_needed_ci_nonpooled"], ev["runs_needed_ci_pooled"])
    print(f"      必要 N (判定側): 点推定 {rn[0]} (非プールなら {ev['runs_needed_point_nonpooled']}) / "
          f"非プール CI {rn[1]} / プール CI {rn[2]}"
          + (f"   → 点推定であと {max(rn[0] - n, 0)} 本" if rn[0] is not None else "   → 到達限界の外"))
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
    ap.add_argument("--policy", type=Path, default=None,
                    help="policy.yaml。**--write-baseline のときは渡すこと** —— epochs: と "
                         "population.pcd_digest を読んで母集団の鍵をベースラインに凍結する。"
                         "渡さないと pcd_digest / epoch_id が '-' (比較しない) で固まる")
    ap.add_argument("--note", default="", help="baseline.json の note")
    ap.add_argument("--target", type=float, default=2e-4, help="σ_eff の目標 (相対量。既定 0.02%%)")
    ap.add_argument("--ci", type=float, default=sfst.DEFAULT_CI_LEVEL, help="σ̂ の CI 水準 (既定 0.90)")
    ap.add_argument("--keep-baseline-runs", action="store_true",
                    help="ベースラインに使った走行を判定群に残す。既定は外す "
                         "(Phase B 実行計画 §7-2: 同じ走行を両側に使うと Δ が縮み "
                         "df を二重に数える)")
    ap.add_argument("--min-runs", type=int, default=sfst.DEFAULT_MIN_RUNS,
                    help="判定側 N の最小 (既定 3。未満なら値は出すが判定しない)")
    ap.add_argument("--f-level", type=float, default=sfst.DEFAULT_F_LEVEL, help="等分散検定の水準 (既定 0.95)")
    ap.add_argument("--k", type=float, default=sfst.DEFAULT_K,
                    help="デッドバンド係数 (参考表示のみ。既定 2.5 = 点推定の完了条件に合わせた値、2026-09-17)")
    ap.add_argument("--json", type=Path, default=None, help="結果を JSON に書く")
    ap.add_argument("--road-state", type=Path, default=None,
                    help="phase_c_weather_join.py --write-road-state の JSON。計画 §2.4 の路面ルールで "
                         "雨中 / ウェット (strict なら 要注意 も) の走行を判定群から外す (2026-09-17)")
    ap.add_argument("--wet-policy", choices=("default", "strict"), default="default",
                    help="default: 雨中・ウェットを除外 / strict: 要注意も除外 (計画 §2.4)")
    ap.add_argument("--lat-corrected", action="store_true",
                    help="評価列を x_hat_run_latcorr (横位置補正つきの併記列、Phase C-ex §9-2) にする。"
                         "ベースラインも同じ列で読み、補正定義の一致を要求する")
    ap.add_argument("--temp-beta-per-k", type=float, default=None,
                    help="気温補正の係数 βT [1/K]。渡すと評価列を x_hat_run_tcorr にする "
                         "(例: 9.0e-5 = +0.090 %%/10K)。**--road-state が要る** "
                         "(気温は road_state.json にしか無い)")
    ap.add_argument("--temp-ref-c", type=float, default=0.0,
                    help="気温補正の基準温度 [℃]（既定 0）。Δ も σ̂ も基準の取り方に依らない "
                         "(全走行に同じ倍率が掛かるだけ) ので、効くのは絶対値の表示だけ")
    return ap


def main(argv: Optional[Sequence[str]] = None) -> int:
    a = build_parser().parse_args(argv)
    if a.lat_corrected and a.temp_beta_per_k is not None:
        print("エラー: --lat-corrected と --temp-beta-per-k は同時に渡せない "
              "(評価列は 1 本。両方を当てた列は作っていない)", file=sys.stderr)
        return 2
    temp_spec = normalize_temp_spec(
        None if a.temp_beta_per_k is None
        else {"beta_t_per_k": a.temp_beta_per_k, "t_ref_c": a.temp_ref_c,
              "source": "sf_sigma_run.py --temp-beta-per-k"})
    if temp_spec is not None and a.road_state is None:
        print("エラー: --temp-beta-per-k には --road-state が要る (気温の出どころ)", file=sys.stderr)
        return 2
    column = ("x_hat_run_latcorr" if a.lat_corrected
              else "x_hat_run_tcorr" if temp_spec is not None else "x_hat_run")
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
        lat_base = baseline_doc.get("x_hat_runs_latcorr")
        if column == "x_hat_run_latcorr" and not lat_base:
            print(f"エラー: {a.baseline} に x_hat_runs_latcorr が無い (2026-09-16 より前のベースライン)。"
                  "--write-baseline で作り直すこと", file=sys.stderr)
            return 2
        tc_base = baseline_doc.get("x_hat_runs_tcorr")
        if column == "x_hat_run_tcorr" and not tc_base:
            print(f"エラー: {a.baseline} に x_hat_runs_tcorr が無い (2026-10-13 より前のベースライン)。"
                  "--write-baseline で作り直すこと", file=sys.stderr)
            return 2
        base_runs = [{"run_id": rid, "x_hat_run": x, "p2_verdict": True,
                      "x_hat_run_latcorr": (lat_base or {}).get(rid),
                      "x_hat_run_tcorr": (tc_base or {}).get(rid),
                      "temperature_correction": baseline_doc.get("temperature_correction"),
                      "lateral_correction": baseline_doc.get("lateral_correction"),
                      "estimator": baseline_doc.get("estimator"),
                      "config_fingerprint": baseline_doc.get("config_fingerprint"),
                      "sections_used": baseline_doc.get("sections_used"),
                      "aggregation": {"delta_ms": baseline_doc.get("delta_ms")},
                      "regress_gap": None, "_path": str(a.baseline), "_sha256": "",
                      "_date": (baseline_doc.get("run_dates") or {}).get(rid)}
                     for rid, x in baseline_doc["x_hat_runs"].items()]
        base_rej: list = []
    else:
        # **採否は主列で決める。** `x_hat_run_tcorr` は run.json に無く、この後 `apply_temp_correction`
        # が注入する列なので `split_accept` には渡せない。
        base_runs, base_rej = split_accept(load_runs(expand(a.baseline_runs)),
                                           "x_hat_run" if column == "x_hat_run_tcorr" else column)
        if base_rej:
            for rid, why in base_rej:
                print(f"! ベースライン候補 {rid} を除外: {why}", file=sys.stderr)
        if not base_runs:
            print("エラー: ベースライン群に採用できる走行が無い", file=sys.stderr)
            return 2

    if a.write_baseline is not None:
        # **凍結時の気温で `x_hat_runs_tcorr` を作る。** `--road-state` が無ければ主列と同値に
        # 縮退させる (スキーマを分岐させない。判定時に補正を使おうとすれば population_issues が
        # 「作り直すこと」と言う)。
        road_b = json.loads(a.road_state.read_text(encoding="utf-8")) if a.road_state else None
        base_runs, miss_b = apply_temp_correction(base_runs, road_b, temp_spec)
        if temp_spec is not None and miss_b:
            print(f"エラー: ベースライン群の {len(miss_b)} 本に気温が無い: {miss_b}", file=sys.stderr)
            return 2
        # **母集団の鍵の後ろ 2 軸を、凍結する前に差す。** これを忘れると
        # `pcd_digest` / `epoch_id` が `"-"`（＝どの軸でも比較しない）で固まり、
        # **古いベースラインを新エポックの走行に使う事故**を構造的に防げなくなる
        # (設計書 §6.4.4)。注入の材料は policy.yaml にしか無いので `--policy` 任せ。
        epochs, pcd_mode = _policy_keys(a.policy)
        annotate_runs(base_runs, epochs=epochs, pcd_mode=pcd_mode,
                      vehicle_meta=sfrm.load_for_runs(expand(a.baseline_runs or [])))
        issues = population_issues(base_runs, [], None, column)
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

    cur_runs, cur_rej = (split_accept(load_runs(expand(a.runs)),
                                      "x_hat_run" if column == "x_hat_run_tcorr" else column)
                         if a.runs else ([], []))

    # **ベースラインに使った走行は判定群から外す** (Phase B 実行計画 §7-2)。
    # 同じ走行を両側に使うと Δ が縮み、プールの df = N_base + N − 2 を二重に
    # 数え、F = s_cur²/s_base² が 1 に寄る。`sf_decide.py` と同じ規則にして
    # おかないと、σ̂ と Δ が違う母集団の値になってレポートが噛み合わない。
    if not a.keep_baseline_runs and base_runs and cur_runs:
        base_ids = {r["run_id"] for r in base_runs}
        dup = [r for r in cur_runs if r.get("run_id") in base_ids]
        if dup:
            cur_runs = [r for r in cur_runs if r.get("run_id") not in base_ids]
            cur_rej.extend((str(r.get("run_id")),
                             "ベースラインに使った走行なので判定群から外す "
                             "(Phase B 実行計画 §7-2)") for r in dup)
            print(f"! ベースラインと重なる {len(dup)} 本を判定群から外した: "
                  f"{sorted(r.get('run_id') for r in dup)}", file=sys.stderr)
    road = None
    if a.road_state is not None:
        road = json.loads(a.road_state.read_text(encoding="utf-8"))
        cur_runs, road_rej, missing, wet_base = apply_road_state(
            cur_runs, base_runs, road, a.wet_policy)
        cur_rej.extend(road_rej)
        if missing:
            print(f"! --road-state に無い走行 {len(missing)} 本は路面判定なしで残した: {missing}", file=sys.stderr)
        if wet_base:
            print(f"エラー: ベースライン群に路面ルールで外れる走行がある: {wet_base}", file=sys.stderr)
            return 2
    if column == "x_hat_run_tcorr":
        # **判定群にだけ当てる。** ベースラインは凍結時の `x_hat_runs_tcorr` が正本
        # (別キャンペーン由来だと road_state に run_id が無い)。
        cur_runs, miss_t = apply_temp_correction(cur_runs, road, temp_spec)
        if miss_t:
            cur_runs = [r for r in cur_runs if str(r.get("run_id")) not in set(miss_t)]
            cur_rej.extend({"run_id": rid, "reason": "--road-state に気温 (temp_c) が無いので "
                                                     "気温補正が当てられない"} for rid in miss_t)
            print(f"! 気温が無い {len(miss_t)} 本を判定群から外した: {miss_t}", file=sys.stderr)
    issues = population_issues(base_runs, cur_runs, baseline_doc, column)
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

    xb = [x_of(r, column) for r in base_runs]
    xc = [x_of(r, column) for r in cur_runs]
    days = day_groups(cur_runs, column)
    ev = evaluate(xb, xc, target=a.target, ci_level=a.ci, min_runs=a.min_runs, f_level=a.f_level, k=a.k,
                  n_days=days["n_days"])
    bands = band_check(cur_runs, band)
    label = a.label or (baseline_doc or {}).get("label") or ""
    print_report(label, base_runs, cur_runs, cur_rej, ev, days, bands, band, baseline_doc, column)

    if a.json is not None:
        out = {"tool": "sf_sigma_run.py", "label": label,
               "x_column": column,
               "lateral_correction": (lateral_spec_of(base_runs[0]) if column == "x_hat_run_latcorr" else None),
               "temperature_correction": (temp_spec_of(base_runs[0]) if column == "x_hat_run_tcorr" else None),
               "generated_at": datetime.now(tz=JST).isoformat(timespec="seconds"),
               "baseline": (a.baseline and str(a.baseline)) or None,
               "baseline_run_ids": [str(r["run_id"]) for r in base_runs],
               "run_ids": [str(r["run_id"]) for r in cur_runs],
               "rejected": [{"run_id": rid, "reason": why} for rid, why in cur_rej],
               "road_state": (str(a.road_state) if a.road_state else None), "wet_policy": (a.wet_policy if a.road_state else None),
               "group_key": sfcfg.format_group_key(sfcfg.group_key(base_runs[0]), full=False),
               "evaluation": ev, "days": days, "regress_gap_band": band, "regress_gap_check": bands}
        a.json.write_text(json.dumps(sfagg2._jsonable(out), ensure_ascii=False, indent=2) + "\n",
                          encoding="utf-8")
        print(f"\n  {a.json}")
    return 0 if ev["complete_ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
