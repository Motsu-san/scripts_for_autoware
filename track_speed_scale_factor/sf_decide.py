#!/usr/bin/env python3
"""Stage 3 — 判定 (Phase D #9)。走行群とベースラインから Δ の有意性を判定し、台帳に残す。

設計: docs/localization/sigma_run/speed_scale_estimator_offline_aggregation.md §Stage 3
      docs/localization/phase_D/phase_d_execution_plan.md §2 / §3 Step 1

    runs/*.run.json + baseline_<g>.json ──▶ 群ごとの σ̂ / c(N) / σ_eff / Δ / action
                                       ──▶ 合流 (計画 §2.6) ──▶ ledger/sf_ledger.csv

**ROS 不要。** 入力は Stage 2 の `run.json` と `baseline_<dir>.json` と `policy.yaml` だけ。
統計は `sfagg.decide`（`sf_sigma_run.py` と同じ層。計画 §2.2）。

判定（#9）に加えて、**提案 patch の生成と適用**（#10）まで行う。
`--emit-proposal` なしの `--apply` は拒否する（設計 §書き換え提案）。

`action`（計画 §2.4 / §2.6）:

    none       差は検出限界以下（|Δ| ≤ k·σ_eff）。書き換えない
    proposed   有意。提案 patch を出すべき（生成は #10）
    blocked    **この判定群では判定できない**（N 不足 / 単日 / σ̂ > c(N)）。「差が無い」ではない
    escalated  |Δ| > max_step、または群間の Δ が説明できない（場所・当日条件側の疑い）

使い方:
    sf_decide.py --policy policy.yaml --ledger ledger/sf_ledger.csv
    sf_decide.py --policy policy.yaml --no-ledger                    # 台帳に書かずに見るだけ
    sf_decide.py --policy policy.yaml --ledger L.csv --emit-proposal            # patch を書く
    sf_decide.py --policy policy.yaml --ledger L.csv --emit-proposal --apply    # レビュー後に適用
    sf_decide.py --policy policy.yaml --ledger L.csv --report reports/          # #11 のレポート

exit 0 = none（書き換え不要） / 1 = proposed / 2 = 入力が同じ母集団でない・設定が不正
     3 = escalated / 4 = blocked
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
from datetime import datetime
from pathlib import Path
from typing import Optional, Sequence

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import aggregate as sfagg2  # noqa: E402
from sfagg import config as sfcfg  # noqa: E402
from sfagg import environment as sfenv  # noqa: E402
from sfagg import ledger as sfled  # noqa: E402
from sfagg import proposal as sfprop  # noqa: E402
from sfagg import report as sfrep  # noqa: E402
from sfagg import runmeta as sfrm  # noqa: E402
from sfagg import sections as sfsec  # noqa: E402
from sfagg import stats as sfst  # noqa: E402
from sfagg.decide import (  # noqa: E402
    JST, apply_road_state, apply_temp_correction, band_check, bias_note, day_groups, evaluate,
    PCD_DIGEST_MODES, annotate_runs, epoch_by_id, expand, group_action, load_baseline,
    load_runs, mark, merge_groups, normalize_epochs, normalize_temp_spec,
    pct, population_issues, split_accept, x_of,
)

EXIT = {"none": 0, "proposed": 1, "escalated": 3, "blocked": 4}

POLICY_DEFAULTS: dict = {
    "population": {"wet_policy": "default", "min_days": 2,
                   "require_same_config": True, "require_same_map": True,
                   # ベースラインに使った走行を判定群から外す (Phase B 実行計画 §7-2)
                   "exclude_baseline_runs": True,
                   # 気温補正 (2026-10-13)。`None` なら主列で判定する = 従来どおり。
                   # 書くと評価列が x_hat_run_tcorr になる。`beta_t_per_k` [1/K] と `t_ref_c` [℃]。
                   "temperature_correction": None,
                   # 車両が使った PCD 点群地図を母集団の鍵に入れるか (2026-10-14)。
                   # require = 全走行が登録済みの版であることを要求 / ignore = 地図の軸を使わない
                   "pcd_digest": "require"},
    "decision": {"k": sfst.DEFAULT_K, "min_runs": sfst.DEFAULT_MIN_RUNS,
                 "require_sigma_le_c_n": True, "max_step": 0.005,
                 "target": 2e-4, "ci_level": sfst.DEFAULT_CI_LEVEL,
                 "f_level": sfst.DEFAULT_F_LEVEL,
                 "sigma_run_floor": sfst.DEFAULT_SIGMA_RUN_FLOOR,
                 "x_hat_base_bias_note_pct": None},
    "merge": {"mode": "difference_test"},
    "write_target": "global",
}


# ---------------------------------------------------------------------------
def load_policy(path: Path) -> dict:
    doc = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    out = json.loads(json.dumps(POLICY_DEFAULTS))          # deep copy
    for k, v in doc.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k].update(v)
        else:
            out[k] = v
    if not out.get("groups"):
        raise SystemExit(f"エラー: {path} に groups: が無い（群ごとの baseline / runs / sections）")
    if out.get("write_target") != "global":
        raise SystemExit("エラー: write_target は global のみ（per_area は同時に動かさない＝二重補正ガード）")
    # **未知キーは素通しする実装**なので、使うキーはここで明示的に検証する
    # (書き間違いが黙って無視されると「補正したつもりで補正していない」が起こる)。
    out["population"]["temperature_correction"] = normalize_temp_spec(
        out["population"].get("temperature_correction"))
    # 測定エポックの宣言 (設計書 §6.4)。**policy_sha256 は decision 行に既にある**ので、
    # ここに書けば宣言がバージョン管理と台帳の両方に残る。
    out["epochs"] = normalize_epochs(out.get("epochs"))
    mode = str(out["population"].get("pcd_digest", "require"))
    if mode not in PCD_DIGEST_MODES:
        raise SystemExit(f"エラー: population.pcd_digest は {PCD_DIGEST_MODES} のどれか: {mode!r}")
    out["population"]["pcd_digest"] = mode
    return out


def resolve(base: Path, spec) -> Path:
    p = Path(str(spec)).expanduser()
    return p if p.is_absolute() else (base / p)


def apply_runs_override(groups: dict, specs: Sequence[str]) -> dict:
    """`--runs GROUP=SPEC` で policy の `groups.<g>.runs` を差し替える。

    policy の `runs:` は glob なので**実行時に存在する走行を全部拾う**。
    日次キャンペーンのように「その日までの走行」で判定したい呼び出し側が、
    自分で母集団を決められるようにするための口（`sf_campaign.py` の `step_decide()`）。
    同じ群を複数回指定したら足し合わせる。**知らない群名は黙って捨てずに落とす**
    —— 綴り間違いが「policy の glob のまま判定された」に化けるのが一番まずい。
    """
    out = {label: dict(g) for label, g in groups.items()}
    seen: set[str] = set()
    for spec in specs:
        label, sep, value = str(spec).partition("=")
        label, value = label.strip(), value.strip()
        if not sep or not label:
            raise SystemExit(f"エラー: --runs は GROUP=SPEC の形で渡す（受け取った: {spec!r}）")
        if label not in out:
            raise SystemExit(f"エラー: --runs の群 {label!r} は policy に無い"
                             f"（ある群: {', '.join(sorted(out)) or 'なし'}）")
        if label not in seen:
            out[label]["runs"] = []        # **policy の glob には戻さない**
            seen.add(label)
        if value:
            out[label]["runs"].append(value)
    return out


def load_group(label: str, g: dict, root: Path, pol: dict, road: Optional[dict],
               vehicle_meta: Optional[dict] = None) -> dict:
    """1 群ぶんの母集団を作る。同じ母集団として足せなければ SystemExit(2)。"""
    # 判定は主列で行う（計画 §2.8、申し送り 8）。**横位置補正は併記のままで、ここは変えない。**
    # 気温補正だけは policy で切り替える（2026-10-13）—— 区間共通の乗算変化なので
    # 走行代表値に当てても区間ごとに当てても等価で、Δ に乗る気温バイアスを消せる。
    temp_spec = pol["population"].get("temperature_correction")
    column = "x_hat_run_tcorr" if temp_spec is not None else "x_hat_run"
    baseline_doc = load_baseline(resolve(root, g["baseline"]))
    if column == "x_hat_run_tcorr" and not baseline_doc.get("x_hat_runs_tcorr"):
        raise SystemExit(f"エラー: [{label}] {g['baseline']} に x_hat_runs_tcorr が無い "
                         "(2026-10-13 より前のベースライン)。ベースラインを凍結し直すこと "
                         "(sf_campaign.py --redo baseline)")
    base_runs = [{"run_id": rid, "x_hat_run": x, "p2_verdict": True,
                  "x_hat_run_latcorr": (baseline_doc.get("x_hat_runs_latcorr") or {}).get(rid),
                  "x_hat_run_tcorr": (baseline_doc.get("x_hat_runs_tcorr") or {}).get(rid),
                  "temperature_correction": baseline_doc.get("temperature_correction"),
                  "lateral_correction": baseline_doc.get("lateral_correction"),
                  "estimator": baseline_doc.get("estimator"),
                  "config_fingerprint": baseline_doc.get("config_fingerprint"),
                  "sections_used": baseline_doc.get("sections_used"),
                  "sections_geometry_sha256": baseline_doc.get("sections_geometry_sha256"),
                  "aggregation": {"delta_ms": baseline_doc.get("delta_ms")},
                  "regress_gap": None, "_path": str(g["baseline"]), "_sha256": "",
                  "_date": (baseline_doc.get("run_dates") or {}).get(rid)}
                 for rid, x in baseline_doc["x_hat_runs"].items()]

    specs = g["runs"] if isinstance(g["runs"], list) else [g["runs"]]
    # `--runs g1=` で空にした群は走行 0 本。`load_runs([])` は空を返すので、
    # そのまま N=0 として `blocked`（N 不足）になる —— これが正しい挙動。
    # **採否は主列で決める。** `x_hat_run_tcorr` は run.json に無く、この後 `apply_temp_correction`
    # が注入する列なので `split_accept` には渡せない。
    cur_runs, rejected = split_accept(load_runs(expand([str(resolve(root, s)) for s in specs])),
                                      "x_hat_run" if column == "x_hat_run_tcorr" else column)
    pp = pol["population"]

    # **ベースラインに使った走行は判定群から外す**（Phase B 実行計画 §7-2）。
    # 同じ走行を両側に使うと
    #   (a) Δ = x̄_cur − x̄_base の x̄_cur に x̄_base 自身が混ざって **Δ が縮む**
    #       （重複が判定群の半分なら Δ はちょうど半分になる。摩耗を見逃す向き）、
    #   (b) プールの df = N_base + N − 2 が独立標本を前提にしているので
    #       **df を二重に数え**、σ̂ の CI と c(N) が実際より甘くなる、
    #   (c) F = s_cur²/s_base² が相関して 1 に寄り、日間変動の警報が鈍る。
    # 既存の Phase B-D は run を別ディレクトリに置いて重複ゼロで運用していたので、
    # ここを入れても過去の判定は動かない（2026-10-08 に全群で確認）。
    if pp.get("exclude_baseline_runs", True):
        base_ids = {r["run_id"] for r in base_runs}
        dup = [r for r in cur_runs if r.get("run_id") in base_ids]
        if dup:
            cur_runs = [r for r in cur_runs if r.get("run_id") not in base_ids]
            rejected.extend((str(r.get("run_id")),
                             "ベースラインに使った走行なので判定群から外す "
                             "(Phase B 実行計画 §7-2)") for r in dup)
            print(f"! [{label}] ベースラインと重なる {len(dup)} 本を判定群から外した: "
                  f"{sorted(r.get('run_id') for r in dup)}", file=sys.stderr)
    if road is not None:
        cur_runs, road_rej, missing, wet_base = apply_road_state(
            cur_runs, base_runs, road, pp.get("wet_policy", "default"))
        rejected.extend(road_rej)
        if missing:
            print(f"! [{label}] --road-state に無い走行 {len(missing)} 本は路面判定なしで残した: "
                  f"{missing}", file=sys.stderr)
        if wet_base:
            raise SystemExit(f"エラー: [{label}] ベースライン群に路面ルールで外れる走行がある: "
                             f"{wet_base}（ベースラインを取り直す話であって黙って外す話ではない）")

    if column == "x_hat_run_tcorr":
        # **判定群にだけ当てる。** ベースラインは凍結時の `x_hat_runs_tcorr` が正本。
        cur_runs, miss_t = apply_temp_correction(cur_runs, road, temp_spec)
        if miss_t:
            cur_runs = [r for r in cur_runs if str(r.get("run_id")) not in set(miss_t)]
            rejected.extend((rid, "--road-state に気温 (temp_c) が無いので気温補正が当てられない")
                            for rid in miss_t)
            print(f"! [{label}] 気温が無い {len(miss_t)} 本を判定群から外した: {miss_t}",
                  file=sys.stderr)

    # 母集団の鍵の後ろ 2 軸を差す（実装計画 §S3〜S5）。**run.json は書き換えない。**
    epochs = pol.get("epochs") or []
    annotate_runs(cur_runs, epochs=epochs, pcd_mode=pp.get("pcd_digest", "require"),
                  vehicle_meta=vehicle_meta)
    # ベースライン側は走行の実体が無いので、凍結時の値を戻す。**2026-10-14 より前の
    # baseline.json には無い**ので、その場合は `NA` = その軸では比較しない。
    for r in base_runs:
        r[sfcfg.PCD_DIGEST_KEY] = baseline_doc.get("pcd_digest") or sfcfg.NA
        r[sfcfg.EPOCH_ID_KEY] = baseline_doc.get("epoch_id") or sfcfg.NA

    issues = population_issues(base_runs, cur_runs, baseline_doc, column)
    if issues:
        raise SystemExit(f"エラー: [{label}] 同じ母集団として足せない走行がある:\n  "
                         + "\n  ".join(issues))

    band = None
    if g.get("sections"):
        ss = sfsec.load_sections(resolve(root, g["sections"]))
        band = sfagg2.regress_gap_band(ss)
        fp0 = baseline_doc.get("sections_geometry_sha256")
        if fp0 and fp0 != ss.geometry_sha256 and pol["population"].get("require_same_map", True):
            raise SystemExit(f"エラー: [{label}] sections の geometry_sha256 がベースラインと違う "
                             f"({ss.geometry_sha256[:16]}... != {str(fp0)[:16]}...)")
    if band is None and baseline_doc.get("regress_gap_pct"):
        gp = baseline_doc["regress_gap_pct"]
        band = {"lo_pct": gp["min"], "hi_pct": gp["max"], "baseline_pct": gp["mean"],
                "source": f"baseline.json の観測範囲 (n={gp['n']})"}

    dd = pol["decision"]
    days = day_groups(cur_runs, column)
    ev = evaluate([x_of(r, column) for r in base_runs], [x_of(r, column) for r in cur_runs],
                  target=dd["target"], ci_level=dd["ci_level"], min_runs=dd["min_runs"],
                  f_level=dd["f_level"], k=dd["k"], n_days=days["n_days"])
    # 判定群のエポック（N 不足の理由に「宣言したから取り直し中」と書けるように）。
    epoch_id = (cur_runs[0].get(sfcfg.EPOCH_ID_KEY) if cur_runs
                else baseline_doc.get("epoch_id"))
    epoch = epoch_by_id(epochs, str(epoch_id)) if epoch_id else None
    act = group_action(ev, min_runs=dd["min_runs"], min_days=pp.get("min_days", 2),
                       require_sigma_le_c_n=bool(dd.get("require_sigma_le_c_n", True)),
                       max_step=dd.get("max_step"), epoch=epoch)
    return {"label": label, "baseline_doc": baseline_doc, "base_runs": base_runs,
            "cur_runs": cur_runs, "rejected": rejected, "band": band,
            "bands": band_check(cur_runs, band), "days": days, "ev": ev, "action": act,
            "epoch_id": str(epoch_id or sfcfg.NA), "epoch": epoch,
            "group_key": sfcfg.format_group_key(
                sfcfg.group_key(cur_runs[0] if cur_runs else base_runs[0]))}


# ---------------------------------------------------------------------------
def print_group(gr: dict, pol: dict) -> None:
    ev, act = gr["ev"], gr["action"]
    bd = gr["baseline_doc"]
    print(f"\n=== [{gr['label']}] N_base={ev['n_base']} / 判定 N={ev['n']}（{ev['n_days']} 日） "
          f"グループ {sfcfg.describe_group_key(bd.get('group_key') or '')} ===")
    print(f"  ベースライン {bd.get('label')}  取得日 {bd.get('dates')}  "
          f"x̂_base={bd.get('x_hat_base'):.6f}  δ={bd.get('delta_ms')} ms")
    for r, b in zip(gr["cur_runs"], gr["bands"]):
        flag = "" if b["inside"] is not False else "  ! regress_gap 帯外"
        print(f"      {str(r['run_id']):>12s}  {float(r['x_hat_run']):.6f}  {b['date'] or '':10s}"
              f"{flag}")
    for rid, why in gr["rejected"]:
        print(f"      {rid:>12s}  棄却: {why}")
    src = {"pooled": "プール", "nonpooled": "非プール(F 破れ)", "baseline": "ベースライン単群"}[
        ev["sigma_used_source"]]
    print(f"  σ̂ = {pct(ev['sigma_used'])} ({src}, df={ev['sigma_used_df']})  "
          f"CI 上限 {pct(ev['sigma_used_ci_hi'])}   c(N) = {pct(ev['c_n'])}  "
          f"{mark(ev['point_ok'])} 点推定 ≤ c(N)   {mark(ev['f_ok'])} 等分散(F)")
    print(f"  σ_eff = {pct(ev['sigma_eff_pooled'])} (CI 上限 {pct(ev['sigma_eff_ci_hi'])})   "
          f"k·σ_eff = {pct(ev['dead_band'])} (k={ev['k']:g})")
    for line in bias_note(ev["delta"], pol["decision"].get("x_hat_base_bias_note_pct")) \
            or [f"Δ = {100 * ev['delta']:+.4f}%"]:
        print("  " + line)
    print(f"  → action = **{act[0]}**  {act[1]}")


def print_merged(mg: dict, pol: dict) -> None:
    print("\n=== 合流（計画 §2.6: 差の検定で門番して逆分散加重）===")
    for p in mg["pairs"]:
        print(f"  門番 {p['a']}−{p['b']}: Δ の差 {100 * p['diff']:+.4f}%  vs  判定幅 "
              f"{100 * p['limit']:.4f}%  {mark(p['ok'])}")
    if mg["blocked_groups"]:
        print(f"  合流しない（blocked: {mg['blocked_groups']}）")
    else:
        w = "  ".join(f"{g} {100 * v:.1f}%" for g, v in mg["weights"].items())
        print(f"  重み {w}")
        for line in bias_note(mg["delta"], pol["decision"].get("x_hat_base_bias_note_pct")) \
                or [f"Δ̄ = {100 * mg['delta']:+.4f}%"]:
            print("  " + line)
        print(f"  σ_eff = {pct(mg['sigma_eff'])}   k·σ_eff = {pct(mg['dead_band'])}   "
              f"significant = {mark(mg['significant'])}")
        if mg["sign_mismatch"]:
            print("  ! 群間で Δ の符号が食い違っている（合流はしたが、車両側の量としては読みにくい）")
    print(f"  → action = **{mg['action']}**  {mg['reason']}")


# ---------------------------------------------------------------------------
def decision_row(label: str, ev: dict, action: tuple[str, str], gr: Optional[dict],
                 pol: dict, policy_sha: str, old_value: Optional[float]) -> dict:
    bd = (gr or {}).get("baseline_doc") or {}
    return {
        "label": label, "n_runs": ev["n"], "n_days": ev["n_days"],
        "run_ids": [str(r["run_id"]) for r in (gr or {}).get("cur_runs", [])],
        "n_base": ev["n_base"], "x_hat_base": bd.get("x_hat_base"),
        "x_bar": ev["sigma_cur"]["x_bar"], "sigma_run": ev["sigma_used"],
        "sigma_run_source": ev["sigma_used_source"], "sigma_run_df": ev["sigma_used_df"],
        "sigma_run_ci_lo": ev["sigma_pooled"]["sigma_run_ci_lo"],
        "sigma_run_ci_hi": ev["sigma_used_ci_hi"], "c_n": ev["c_n"],
        "sigma_eff": ev["sigma_eff_pooled"], "sigma_eff_ci_hi": ev["sigma_eff_ci_hi"],
        "delta": ev["delta"], "k": ev["k"], "dead_band": ev["dead_band"],
        "significant": bool(abs(ev["delta"]) > ev["dead_band"]),
        "action": action[0], "reason": action[1],
        "write_target": pol.get("write_target"), "old_value": old_value,
        "policy_sha256": policy_sha, "config_fingerprint": bd.get("config_fingerprint"),
        "estimator": bd.get("estimator"),
        # 母集団の鍵の後ろ 2 軸。`config_fingerprint` だけでは**どの地図・どのエポックで
        # 出した判定か**が台帳から読めない (2026-10-14)。
        "epoch_id": (gr or {}).get("epoch_id"),
        "pcd_digest": ((gr or {}).get("cur_runs") or [{}])[0].get(sfcfg.PCD_DIGEST_KEY),
    }


def merged_ev(evals: dict, merged: dict) -> dict:
    """合流ぶんを `decision_row` が読める形にする（群固有の統計は持たない）。"""
    return {"n": sum(evals[g]["n"] for g in evals),
            "n_days": max(evals[g]["n_days"] for g in evals),
            "n_base": sum(evals[g]["n_base"] for g in evals),
            "sigma_cur": {"x_bar": None}, "sigma_pooled": {"sigma_run_ci_lo": None},
            "sigma_used": None, "sigma_used_source": "merged", "sigma_used_df": None,
            "sigma_used_ci_hi": None, "c_n": None,
            "sigma_eff_pooled": merged["sigma_eff"], "sigma_eff_ci_hi": None,
            "delta": merged["delta"], "k": merged["k"], "dead_band": merged["dead_band"]}


def _f_or_none(v) -> Optional[float]:
    """`None` と NaN をそのまま通す（判定群が空の群で `float(None)` にしない）。"""
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x


def group_detail(gr: dict) -> dict:
    """rationale に載せる 1 群ぶんの材料。

    **判定群が空（N=0）でも落ちないこと。** 日次キャンペーンは走行が 1 本も無い日にも
    判定を回すので、`x_bar` や `sigma_*` が `None` のまま来る。以前はここで
    `float(None)` にして例外になり、**`sf_decide.py` が exit 1 で終わる**ため、
    呼び出し側（`sf_campaign.py`）が rc=1 を `proposed` と読み違えていた。
    """
    ev, bd = gr["ev"], gr["baseline_doc"]
    secs: dict = {}
    for r in gr["cur_runs"]:
        for sid, v in (r.get("x_hat_by_section") or {}).items():
            secs.setdefault(sid, []).append(float(v))
    return {
        "n": ev["n"], "n_days": ev["n_days"], "n_base": ev["n_base"],
        "x_hat_base": _f_or_none(bd.get("x_hat_base")),
        "x_bar": _f_or_none((ev.get("sigma_cur") or {}).get("x_bar")),
        "sigma_run": ev["sigma_used"], "sigma_run_source": ev["sigma_used_source"],
        "sigma_run_df": ev["sigma_used_df"], "c_n": ev["c_n"], "c_inf": ev["c_inf"],
        "sigma_run_ci": [ev["sigma_pooled"]["sigma_run_ci_lo"], ev["sigma_used_ci_hi"]],
        "sigma_eff": ev["sigma_eff_pooled"], "dead_band": ev["dead_band"],
        "delta": ev["delta"], "action": gr["action"][0],
        "runs": [{"run_id": str(r["run_id"]), "x_hat_run": float(r["x_hat_run"]),
                  "date": b["date"], "regress_gap_pct": b["regress_gap_pct"],
                  "inside": b["inside"]}
                 for r, b in zip(gr["cur_runs"], gr["bands"])],
        "rejected": list(gr["rejected"]),
        "x_hat_by_section": {k: sum(v) / len(v) for k, v in sorted(secs.items())},
        "config_fingerprint": bd.get("config_fingerprint"), "estimator": bd.get("estimator"),
        "delta_ms": bd.get("delta_ms"),
    }


def read_per_area(pol: dict, root: Path) -> Optional[dict]:
    """policy の per_area から実効スケールの併記に使う A を読む（**参照のみ**）。"""
    pa = pol.get("per_area") or {}
    if not pa.get("map_file"):
        return None
    try:
        m = sfenv.load_environment_map(resolve(root, pa["map_file"]))
    except Exception as e:  # noqa: BLE001
        print(f"! per_area の map_file を読めなかった: {e}", file=sys.stderr)
        return None
    want = pa.get("way_id")
    return {str(ar.way_id): ar.longitudinal_scale_factor for ar in m.areas
            if want is None or str(ar.way_id) == str(want)} or None


def build_proposal(groups: dict, merged: dict, pol: dict, root: Path,
                   g_old: Optional[float], a) -> Optional[dict]:
    """G_new と patch 本文を作る。**ファイルは書かない**（書くのは `write_proposal`）。"""
    gcfg = pol.get("global") or {}
    if not gcfg.get("param_file"):
        print("! policy に global.param_file が無いので提案を作れない", file=sys.stderr)
        return None
    if g_old is None:
        print("! 現在値（G_old）が読めないので提案を作れない。policy の param_file を確認すること",
              file=sys.stderr)
        return None
    param_file = resolve(root, gcfg["param_file"])
    key = gcfg.get("key", sfprop.DEFAULT_KEY)
    details = {label: group_detail(gr) for label, gr in groups.items()}
    ratio = sfprop.merged_ratio(details)
    g_new = sfprop.proposed_global_sf(g_old, ratio["ratio"])
    old_text = param_file.read_text(encoding="utf-8")
    try:
        new_text, old_line, new_line = sfprop.replace_sf_line(old_text, g_new, key)
    except sfprop.ProposalError as e:
        print(f"エラー: {param_file}: {e}", file=sys.stderr)
        return None
    patch = sfprop.make_patch(param_file, old_text, new_text)
    return {"param_file": param_file, "key": key, "g_old": g_old, "g_new": g_new,
            "ratio": ratio, "details": details, "merged": merged, "pol": pol,
            "per_area": read_per_area(pol, root), "old_text": old_text, "new_text": new_text,
            "old_line": old_line, "new_line": new_line, "patch": patch,
            "policy": a.policy, "policy_sha": sfled.sha256_of(a.policy)}


def print_proposal(prop: dict) -> None:
    g_old, g_new = prop["g_old"], prop["g_new"]
    print("\n=== 提案（#10）===")
    print(f"  G_new = G_old × (x̄_cur / x̂_base) = {g_old!r} × {prop['ratio']['ratio']:.9f}")
    print(f"        = {g_new!r}   （{100 * (g_new / g_old - 1):+.4f}%）")
    print(f"  {prop['old_line'].strip()}  →  {prop['new_line'].strip()}")
    for line in sfprop.tunnel_note(g_old, g_new, prop["per_area"]):
        print("  " + line)


def write_proposal(prop: dict, out: Path) -> dict:
    out.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(tz=JST).strftime("%Y%m%d_%H%M%S")
    patch_path = out / f"{stamp}.patch"
    rat_path = out / f"{stamp}.rationale.md"
    patch_path.write_text(prop["patch"], encoding="utf-8")
    pol = prop["pol"]
    bias = bias_note(prop["merged"]["delta"],
                     pol["decision"].get("x_hat_base_bias_note_pct"))
    rat_path.write_text(sfprop.rationale_md(
        title=f"車速 SF 書き換え提案 {stamp}",
        ts=datetime.now(tz=JST).isoformat(timespec="seconds"),
        policy=prop["policy"], policy_sha=prop["policy_sha"],
        groups=prop["details"], merged=prop["merged"], ratio=prop["ratio"],
        g_old=prop["g_old"], g_new=prop["g_new"], param_file=prop["param_file"],
        key=prop["key"], per_area=prop["per_area"], bias_lines=bias,
        old_line=prop["old_line"], new_line=prop["new_line"],
        patch_name=patch_path.name), encoding="utf-8")
    return {"patch": patch_path, "rationale": rat_path,
            "patch_sha256": hashlib.sha256(patch_path.read_bytes()).hexdigest()}


def do_apply(prop: dict) -> tuple[Path, str]:
    """適用の直前に読み直してから行単位で置換する（設計 §--apply の挙動）。"""
    param_file = prop["param_file"]
    fresh = param_file.read_text(encoding="utf-8")
    if fresh != prop["old_text"]:
        raise SystemExit(f"エラー: {param_file} が提案を作ってから変わっている。"
                         "判定からやり直すこと")
    new_text, _old, _new = sfprop.replace_sf_line(fresh, prop["g_new"], prop["key"])
    bak, _ = sfprop.apply_patch(param_file, new_text)
    return bak, sfprop.make_patch(param_file, fresh, new_text)


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--policy", type=Path, required=True, help="policy.yaml（バージョン管理下に置く）")
    ap.add_argument("--ledger", type=Path, default=None, help="ledger/sf_ledger.csv（append-only）")
    ap.add_argument("--no-ledger", action="store_true", help="台帳に書かずに見るだけ")
    ap.add_argument("--json", type=Path, default=None, help="結果を JSON に書く")
    ap.add_argument("--k", type=float, default=None, help="デッドバンドの k（policy を上書き）")
    ap.add_argument("--min-runs", type=int, default=None, help="判定側 N の下限（policy を上書き）")
    ap.add_argument("--runs", action="append", default=None, metavar="GROUP=SPEC",
                    help="判定群の run.json を群ごとに上書きする（glob 可・複数指定可。"
                         "例: --runs g1='runs/g1/0406_*.run.json'）。"
                         "**その日までの走行だけで判定したいとき**に使う —— policy の "
                         "runs: は glob なので、実行時に存在する走行を全部拾ってしまう。"
                         "同じ群を複数回指定すると足し合わせる。"
                         "SPEC を空（`--runs g1=`）にすると**その群は走行 0 本**"
                         "（policy の glob には戻らない）")
    ap.add_argument("--allow-mixed-config", action="store_true",
                    help="config_fingerprint が割れた走行を混ぜる（事実はレポートと台帳に残る）")
    ap.add_argument("--emit-proposal", action="store_true",
                    help="提案 patch と rationale を書く（既定 off = dry-run）")
    ap.add_argument("--apply", action="store_true",
                    help="★明示時のみ書き換える。--emit-proposal と併用必須（.bak を自動生成）")
    ap.add_argument("-o", "--out", type=Path, default=Path("proposals"),
                    help="提案 patch / rationale の出力先（既定 proposals/）")
    ap.add_argument("--applied-by", default=None, help="--apply したときに台帳へ残す名前")
    ap.add_argument("--report", type=Path, default=None,
                    help="判定レポート（Markdown + HTML + 4 図）の出力先ディレクトリ（#11）")
    ap.add_argument("--migrate-ledger", action="store_true",
                    help="台帳の列定義が増えたとき、既存ファイルを新しいヘッダで書き直す"
                         "（1 度だけ。行は 1 行も捨てない。元ファイルは .bak.<ts> に退避）")
    return ap


def main(argv: Optional[Sequence[str]] = None) -> int:
    a = build_parser().parse_args(argv)
    if a.apply and not a.emit_proposal:
        print("エラー: --emit-proposal なしの --apply は拒否する（設計 §書き換え提案）。"
              "提案を出して人がレビューしてから適用すること", file=sys.stderr)
        return 2
    if a.migrate_ledger:
        if a.ledger is None:
            print("エラー: --migrate-ledger には --ledger が要る", file=sys.stderr)
            return 2
        bak = sfled.Ledger(a.ledger).migrate_header()
        print(f"[台帳] 列定義に合わせて書き直した（退避 {bak}）" if bak
              else "[台帳] ヘッダは既に今の列定義と同じ（何もしない）")
        return 0
    pol = load_policy(a.policy)
    root = a.policy.resolve().parent
    if a.k is not None:
        pol["decision"]["k"] = a.k
    if a.min_runs is not None:
        pol["decision"]["min_runs"] = a.min_runs
    if a.runs:
        pol["groups"] = apply_runs_override(pol["groups"], a.runs)
    policy_sha = sfled.sha256_of(a.policy)

    road = None
    rs = pol["population"].get("road_state")
    if rs:
        road = json.loads(resolve(root, rs).read_text(encoding="utf-8"))

    # 走行ごとの車両メタ (地図版)。`run.json` に `vehicle_meta` があればそちらが優先で、
    # 無い走行 (2026-10-14 より前の Stage 2) のためにキャンペーンの `run_meta.json` を拾う。
    vehicle_meta = None
    if pol["population"].get("pcd_digest", "require") != "ignore":
        specs: list[str] = []
        for g in pol["groups"].values():
            rr = g["runs"] if isinstance(g["runs"], list) else [g["runs"]]
            specs += [str(resolve(root, s)) for s in rr]
        vehicle_meta = sfrm.load_for_runs(expand(specs))

    groups = {label: load_group(label, g, root, pol, road, vehicle_meta)
              for label, g in pol["groups"].items()}
    evals = {g: groups[g]["ev"] for g in groups}
    actions = {g: groups[g]["action"] for g in groups}
    merged = merge_groups(evals, actions, k=pol["decision"]["k"])

    old_value = None
    pf = (pol.get("global") or {}).get("param_file")
    if pf:
        try:
            old_value = sfcfg.read_applied_global_sf(
                resolve(root, pf), key=(pol.get("global") or {}).get("key", "speed_scale_factor"))
        except Exception as e:  # noqa: BLE001
            print(f"! policy の param_file を読めなかった（old_value は空）: {e}", file=sys.stderr)

    for label in groups:
        print_group(groups[label], pol)
    print_merged(merged, pol)

    print(f"\n[入力条件] 路面 {'除外あり: ' + str(rs) if rs else 'なし'}"
          f"（--wet-policy {pol['population'].get('wet_policy')}）  "
          f"min_days={pol['population'].get('min_days')}  "
          f"min_runs={pol['decision']['min_runs']}  k={pol['decision']['k']:g}  "
          f"require σ̂ ≤ c(N): {pol['decision'].get('require_sigma_le_c_n')}")
    print(f"[書き換え対象] {pol.get('write_target')}  {pf or '(policy に param_file が無い)'}  "
          f"現在値 {old_value if old_value is not None else '-'}")
    if merged["action"] == "proposed":
        print("  ※ 提案を出すには --emit-proposal（適用は --emit-proposal --apply）")

    # --- 提案（#10） ---------------------------------------------------------
    prop = build_proposal(groups, merged, pol, root, old_value, a) \
        if merged["action"] == "proposed" else None
    if prop:
        print_proposal(prop)
    elif a.emit_proposal:
        print(f"! action が {merged['action']} なので提案は出さない"
              f"（提案を出すのは proposed のときだけ）", file=sys.stderr)

    written: dict = {}
    if prop and a.emit_proposal:
        written = write_proposal(prop, a.out)
        print(f"[提案] {written['patch']}")
        print(f"[提案] {written['rationale']}")

    rows = []
    ts = sfled.now_ts()
    led = sfled.Ledger(a.ledger) if (a.ledger is not None and not a.no_ledger) else None
    if led is not None:
        # **宣言を台帳に残す**（設計書 §6.4.4 の 2）。冪等なので毎日呼んでよい。
        for e in pol.get("epochs") or []:
            if led.append_epoch(e, ts=ts) is not None:
                print(f"[台帳] epoch 行を追記: {e['id']} "
                      f"({e['started']:%Y-%m-%d} / {e['reason']} / {e['declared_by']})")
        for label, gr in groups.items():
            n, skipped = led.append_runs(gr["cur_runs"], label=label, road=road, ts=ts)
            print(f"[台帳] {label}: run 行 {n} 本追記"
                  + (f"（既出 {len(skipped)} 本は書かない）" if skipped else ""))
            rows.append(led.append_decision(
                decision_row(label, gr["ev"], gr["action"], gr, pol, policy_sha, old_value),
                ts=ts))
        mrow = decision_row("merged", merged_ev(evals, merged),
                            (merged["action"], merged["reason"]), None, pol, policy_sha, old_value)
        if prop:
            mrow.update({"new_value": prop["g_new"],
                         "patch_sha256": written.get("patch_sha256")})
        rows.append(led.append_decision(mrow, ts=ts))
        print(f"[台帳] decision 行 {len(rows)} 本追記 → {a.ledger}")

    # --- 適用（#10。--emit-proposal 必須） -----------------------------------
    if a.apply:
        if not prop:
            print(f"エラー: action が {merged['action']} なので適用しない", file=sys.stderr)
            return 2
        bak, diff = do_apply(prop)
        print(f"\n[適用] {prop['param_file']}")
        print(f"[適用] バックアップ {bak}")
        print(diff or "（差分なし）")
        if led is not None:
            led.append_decision({**rows[-1], "action": "applied", "parent_ts": ts,
                                 "applied_ts": sfled.now_ts(),
                                 "applied_by": a.applied_by or os.environ.get("USER", "unknown"),
                                 "new_value": prop["g_new"],
                                 "patch_sha256": written.get("patch_sha256")})
            print("[台帳] action=applied の行を追記した（親 ts "
                  f"{ts}）。この行の x_bar が次の x̂_base になる")

    if a.report is not None:
        details = (prop or {}).get("details") or {g: group_detail(gr) for g, gr in groups.items()}
        r = sfrep.write(a.report,
                        title=f"車速 SF 判定レポート {ts}",
                        ts=ts, details=details, merged=merged,
                        policy=a.policy, policy_sha=policy_sha, old_value=old_value,
                        bias_lines=bias_note(merged["delta"],
                                             pol["decision"].get("x_hat_base_bias_note_pct")),
                        bias_pct=pol["decision"].get("x_hat_base_bias_note_pct"),
                        proposal=prop)
        print(f"[レポート] {r['markdown']}")
        print(f"[レポート] {r['html']}（図 {len(r['figures'])} 枚を埋め込み済）")

    if a.json is not None:
        a.json.write_text(json.dumps({
            "tool": "sf_decide.py",
            "generated_at": datetime.now(tz=JST).isoformat(timespec="seconds"),
            "policy": str(a.policy), "policy_sha256": policy_sha,
            # **何の列で判定したか**を残す。気温補正は fingerprint に入れていない
            # (x_hat_run を動かさない) ので、後から追えるのはここだけ。
            "x_column": ("x_hat_run_tcorr"
                         if pol["population"].get("temperature_correction") else "x_hat_run"),
            "temperature_correction": pol["population"].get("temperature_correction"),
            "groups": {g: {"evaluation": groups[g]["ev"],
                           "action": groups[g]["action"][0], "reason": groups[g]["action"][1],
                           "run_ids": [str(r["run_id"]) for r in groups[g]["cur_runs"]],
                           "rejected": [{"run_id": rid, "reason": why}
                                        for rid, why in groups[g]["rejected"]],
                           "days": groups[g]["days"]} for g in groups},
            "merged": merged, "old_value": old_value,
        }, ensure_ascii=False, indent=2, default=str) + "\n", encoding="utf-8")

    return EXIT[merged["action"]]


def _main() -> int:
    """台帳の未移行だけは**トレースバックではなく入力不正 (exit 2)** として出す。

    `sf_campaign.py` は本スクリプトを子プロセスで呼ぶので、ここで握らないと
    日次のログに Python のスタックが出るだけになり、何をすればよいか読めない。
    """
    try:
        return main()
    except sfled.LedgerSchemaError as e:
        print(f"エラー: {e}", file=sys.stderr)
        return 2
    except SystemExit as e:
        # **`raise SystemExit("エラー: …")` は Python では exit 1 になる。**
        # だがこのスクリプトの 1 は `proposed`（提案あり）で、意味が正反対になる
        # —— 母集団が割れて止まったのに「書き換えを提案した」と読まれる。
        # 冒頭の docstring が約束している「2 = 入力が同じ母集団でない・設定が不正」に揃える。
        # argparse の SystemExit は int（--help が 0、引数不正が 2）なのでそのまま通す。
        if isinstance(e.code, str):
            print(e.code, file=sys.stderr)
            return 2
        raise


if __name__ == "__main__":
    raise SystemExit(_main())
