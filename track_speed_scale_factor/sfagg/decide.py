"""sfagg.decide — Stage 3 の母集団づくりと判定統計 (CLI から独立した層)。

設計: docs/localization/sigma_run/speed_scale_estimator_offline_aggregation.md §Stage 3
      docs/localization/phase_D/phase_d_execution_plan.md §2.2 (Step 0: 統計層の一本化)

**Phase D Step 0 で `sf_sigma_run.py` から移した。** 移設前は σ̂ を出す経路が
`sf_sigma_run.py` にしか無く、#9 の `sf_decide.py` が同じ式を再実装すると
「完了条件の合否」と「Δ の判定」が別々の σ̂ を見ることになる (Phase B 計画書 §7.3 の重複)。
**関数の中身は 1 文字も変えていない** — 移設後に既存の出力 JSON と数値がビット一致することを
`test_sfagg_decide.py` で確認している。

この層が持つもの:
  入力     `expand` / `load_runs` / `load_baseline` / `build_baseline`
  母集団   `split_accept` (P2)・`apply_road_state` (計画 §2.4 の路面ルール)・`population_issues`
           (fingerprint / estimator / sections_used / 横位置補正の定義が揃っているか)
  統計     `evaluate` (σ̂ プール/非プール・c(N)・σ_eff・デッドバンド・必要 N)・`day_groups`
  QC       `band_check` (regress_gap の帯)
  書式     `pct` / `mark`

ROS 不要。入力は Stage 2 の `run.json` と `baseline_<dir>.json` だけ。
"""

from __future__ import annotations

import glob
import hashlib
import json
import math
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Mapping, Optional, Sequence

import numpy as np

from . import aggregate as sfagg2
from . import config as sfcfg
from . import stats as sfst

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


# 評価に使う列 (Phase C-ex §9-2)。`x_hat_run` が主。`x_hat_run_latcorr` は横位置補正つきの
# 併記列で、`--lat-corrected` のときだけ使う。**列を替えても x_hat_run 自体は触らない。**
X_COLUMNS: tuple[str, ...] = ("x_hat_run", "x_hat_run_latcorr")


def x_of(r: dict, column: str = "x_hat_run") -> Optional[float]:
    v = r.get(column)
    return None if v is None or not math.isfinite(float(v)) else float(v)


def split_accept(runs: Sequence[dict], column: str = "x_hat_run"
                 ) -> tuple[list[dict], list[tuple[str, str]]]:
    """P2 合格かつ x̂_run が有限な走行だけを通す。落ちた走行は理由つきで返す (手順書 §5 最終行)。

    `column` が `x_hat_run_latcorr` のときは、その列が無い run.json (2026-09-16 より前の
    Stage 2) を **棄却ではなくエラー** にする — 列が無いのは「補正できなかった」ではなく
    「古い Stage 2 で集計した」なので、再集計 (`sf_aggregate_run.py`) が正しい対処。
    """
    ok, rejected = [], []
    for r in runs:
        rid = str(r.get("run_id") or Path(r["_path"]).name)
        if not r.get("p2_verdict"):
            failed = r.get("p2_failed_sections") or []
            hist = r.get("p2_gate_histogram") or {}
            rejected.append((rid, f"P2 棄却: 区間 {failed} / ゲート {hist}"))
            continue
        if column != "x_hat_run" and column not in r:
            raise SystemExit(f"エラー: {rid} の run.json に {column} が無い (古い Stage 2 の出力)。"
                             f"sf_aggregate_run.py で再集計すること: {r.get('_path')}")
        x = x_of(r, column)
        if x is None:
            rejected.append((rid, f"{column} が無い (sections_used が揃っていない"
                             + (" か lat_off_med_m が欠けている)" if column != "x_hat_run" else ")")))
            continue
        ok.append(r)
    return ok, rejected


def lateral_spec_of(r: dict) -> Optional[dict]:
    """run.json / baseline.json の横位置補正の定義 (無ければ None)。"""
    lc = r.get("lateral_correction")
    if isinstance(lc, dict) and "spec" in lc:
        return dict(lc.get("spec") or {})
    if isinstance(lc, dict) and "applied" not in lc:
        return dict(lc)                    # baseline.json は spec を直接持つ
    return None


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


DRY_VERDICTS: dict[str, tuple[str, ...]] = {
    # Phase C 計画 §2.4 の路面ルール。`default` は「要注意」(48 h 積算 15 mm 以上かつ 24 h 未満) を
    # 判定群に入れる、`strict` は乾いた走行だけ。**雨中・ウェットはどちらでも外す**
    # (実施記録 §14.1: 雨中込みでは点推定でも完了条件を通らない)。
    "default": ("乾", "要注意"),
    "strict": ("乾",),
}


def apply_road_state(cur: Sequence[dict], base: Sequence[dict], road: Optional[dict],
                     wet_policy: str = "default"
                     ) -> tuple[list[dict], list[tuple[str, str]], list[str], list[str]]:
    """路面ルール (計画 §2.4) で判定群を絞る。Stage 3 の**入力条件**。

    `road` は `phase_c_weather_join.py --write-road-state` の JSON。返すのは
    `(残した判定群, 追加の棄却理由, 路面判定が無かった run_id, ベースラインで外れる run_id)`。
    **ベースライン群は絞らない** — そこに濡れた走行が混ざっていたら、それは黙って外す話ではなく
    ベースラインを取り直す話なので、呼び出し側がエラーにできるよう `wet_base` で返すだけにする。
    """
    if road is None:
        return list(cur), [], [], []
    dry_set = DRY_VERDICTS[wet_policy]
    kept: list[dict] = []
    rejected: list[tuple[str, str]] = []
    missing: list[str] = []
    for r in cur:
        rid = str(r.get("run_id"))
        v = (road.get("runs") or {}).get(rid)
        if v is None:
            missing.append(rid)
            kept.append(r)
            continue
        if v["verdict"] not in dry_set:
            rejected.append((rid, f"路面 {v['verdict']} (計画 §2.4、--wet-policy {wet_policy}"
                                  + (f"、最終降雨から {v['hours_since_rain']} h"
                                     if (v.get("hours_since_rain") is not None
                                         and v["hours_since_rain"] >= 0) else "") + ")"))
        else:
            kept.append(r)
    wet_base = [str(r.get("run_id")) for r in base
                if ((road.get("runs") or {}).get(str(r.get("run_id"))) or {}
                    ).get("verdict", "乾") not in dry_set]
    return kept, rejected, missing, wet_base


def population_issues(base: Sequence[dict], cur: Sequence[dict],
                      baseline_doc: Optional[dict], column: str = "x_hat_run") -> list[str]:
    """同じ母集団として足してよいかの検査。**1 件でもあれば exit 2。**

    `column == "x_hat_run_latcorr"` のときは、横位置補正の定義 (区間ごとの slope / ref) が
    走行間とベースラインで一致していることも要求する。補正定義は fingerprint に入れていない
    (x_hat_run を動かさないため) ので、ここが唯一の検査点。
    """
    issues: list[str] = []
    allruns = list(base) + list(cur)
    if not allruns:
        return ["走行が 1 本も無い"]
    if column == "x_hat_run_latcorr":
        specs = {json.dumps(lateral_spec_of(r), sort_keys=True) for r in allruns}
        if len(specs) > 1:
            issues.append(f"横位置補正の定義 (lateral_correction) が走行間で違う: {sorted(specs)}")
        if baseline_doc is not None and baseline_doc.get("lateral_correction") is not None:
            bs = json.dumps(baseline_doc.get("lateral_correction") or {}, sort_keys=True)
            if bs not in specs:
                issues.append(f"baseline.json の lateral_correction {bs} と走行の定義 {sorted(specs)} が違う")
        if not any(lateral_spec_of(r) for r in allruns):
            issues.append("--lat-corrected だが、どの走行にも横位置補正の定義が無い "
                          "(sections.yaml の区間エントリに lateral_correction が無い)")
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
        # Phase C-ex §9-2: 横位置補正つきの併記列と、その定義。**x_hat_base は x_hat_run のまま**。
        # `--lat-corrected` のときはこちらの列でベースライン群を復元する。
        "x_hat_runs_latcorr": {str(r["run_id"]): x_of(r, "x_hat_run_latcorr") for r in base},
        "x_hat_base_latcorr": (float(np.mean([x_of(r, "x_hat_run_latcorr") for r in base]))
                               if all(x_of(r, "x_hat_run_latcorr") is not None for r in base) else None),
        "lateral_correction": lateral_spec_of(base[0]) if lateral_spec_of(base[0]) is not None else {},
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
             min_runs: int, f_level: float, k: float, n_days: int = 0) -> dict:
    nb, n = len(xb), len(xc)
    sr_base = sfst.sigma_run(xb, min_runs=min_runs, ci_level=ci_level)
    sr_cur = sfst.sigma_run(xc, min_runs=min_runs, ci_level=ci_level)
    srp = sfst.sigma_run_pooled(xb, xc, min_runs=min_runs, ci_level=ci_level, f_level=f_level)
    cn = sfst.c_n(target, n, nb) if n >= 1 else float("nan")
    cinf = sfst.c_inf(target, nb)
    # 判定側が無いときの「現状値」の読み (Phase A 実施記録 §2.3 と同じ土俵): ベースライン群自身を
    # N=N_base の判定群と見なしたときの c(N_base; N_base) に対して CI 上限がどこにいるか
    c_ref = sfst.c_n(target, nb, nb) if nb >= 1 else float("nan")
    # 判定に使う σ̂ (2026-09-17): F が通ればプール、破れたら判定群だけの std (設計書 §判定式)。
    # まだ判定群が無ければベースライン単群 (現状値)
    if not math.isfinite(srp.sigma_run_raw):
        sig, sig_src, sig_df, sig_ci_hi = sr_base.sigma_run_raw, "baseline", sr_base.df, sr_base.ci_hi
    elif srp.f_ok is False and sr_cur.estimable:
        sig, sig_src, sig_df, sig_ci_hi = sr_cur.sigma_run_raw, "nonpooled", sr_cur.df, sr_cur.ci_hi
    else:
        sig, sig_src, sig_df, sig_ci_hi = srp.sigma_run_raw, "pooled", srp.df, srp.ci_hi
    sig_pooled = srp.sigma_run_raw
    out = {
        "n_base": nb, "n": n, "target": target, "ci_level": ci_level, "f_level": f_level,
        "sigma_base": sr_base.as_dict(), "sigma_cur": sr_cur.as_dict(), "sigma_pooled": srp.as_dict(),
        "c_n": cn, "c_inf": cinf,
        "c_ref": c_ref,
        "ref_point_ok": bool(math.isfinite(sig) and sig <= c_ref),
        "ref_ci_ok": bool(math.isfinite(sr_base.ci_hi) and sr_base.ci_hi <= c_ref),
        "f_up_pooled": sfst.f_up(srp.df, ci_level) if srp.df >= 1 else float("nan"),
        # --- 完了条件 (2026-09-17 改訂): 点推定 ≤ c(N)。σ̂ は F で選ぶ (sigma_used_source) ---
        "sigma_used": sig, "sigma_used_source": sig_src, "sigma_used_df": sig_df, "sigma_used_ci_hi": sig_ci_hi,
        "point_ok": bool(n >= 1 and math.isfinite(sig) and sig <= cn),
        "point_ok_pooled": bool(n >= 1 and math.isfinite(sig_pooled) and sig_pooled <= cn),
        "point_ok_nonpooled": bool(sr_cur.estimable and sr_cur.sigma_run_raw <= cn),
        # --- 併記 (旧完了条件。到達状況表に載せる) ---
        "ci_ok": bool(n >= 1 and math.isfinite(sig_ci_hi) and sig_ci_hi <= cn),
        "pooled_ok": bool(srp.estimable and srp.ci_hi <= cn),
        "nonpooled_ok": bool(sr_cur.estimable and sr_cur.ci_hi <= cn),
        "f_ok": srp.f_ok,
        "sigma_eff_pooled": sfst.sigma_eff(sig, n, nb) if n >= 1 else float("nan"),
        "sigma_eff_ci_hi": sfst.sigma_eff(sig_ci_hi, n, nb) if n >= 1 and math.isfinite(sig_ci_hi) else float("nan"),
        "dead_band": sfst.dead_band(sfst.sigma_eff(sig, n, nb), k) if n >= 1 else float("nan"),
        "dead_band_ci_hi": (sfst.dead_band(sfst.sigma_eff(sig_ci_hi, n, nb), k)
                            if n >= 1 and math.isfinite(sig_ci_hi) else float("nan")),
        # 点推定で必要な N (σ̂ を非プールで読んだ場合も併記)
        "runs_needed_point_nonpooled": (sfst.runs_needed(sr_cur.sigma_run_raw, target, nb)
                                        if sr_cur.estimable else None),
        "delta": (srp.x_bar - srp.x_bar_base) if n >= 1 else float("nan"),
        "k": k,
        "runs_needed_point": sfst.runs_needed(sig, target, nb),
        "runs_needed_ci_nonpooled": sfst.runs_needed_ci(sig, target, nb, ci_level=ci_level),
        "runs_needed_ci_pooled": sfst.runs_needed_ci(sig, target, nb, df_extra=max(nb - 1, 0),
                                                     ci_level=ci_level),
        # 進捗の物差し: 判定側 N 本目で合格するために必要な σ̂ の上限 (計画書 §3.2)
        "sigma_pass": {m: sfst.c_n(target, m, nb) / sfst.f_up(nb + m - 2, ci_level)
                       for m in (3, 5, 7, 9, 12, 15, 20) if nb + m - 2 >= 1},
        "n_days": n_days,
        "multi_day": bool(n_days >= 2),
    }
    out["complete_ok"] = bool(out["point_ok"] and out["multi_day"])
    return out


def day_groups(cur: Sequence[dict], column: str = "x_hat_run") -> dict:
    by: dict[str, list[float]] = {}
    for r in cur:
        by.setdefault(run_date(r) or "(日付不明)", []).append(float(x_of(r, column)))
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


# ---------------------------------------------------------------------------
# 判定 (Phase D #9)。`evaluate` が出した統計を action に落とす層。
# 設計: docs/localization/phase_D/phase_d_execution_plan.md §2.4 / §2.6
# ---------------------------------------------------------------------------
ACTION_NONE = "none"
ACTION_PROPOSED = "proposed"
ACTION_BLOCKED = "blocked"
ACTION_ESCALATED = "escalated"


def group_action(ev: dict, *, min_runs: int = sfst.DEFAULT_MIN_RUNS,
                 min_days: int = 2, require_sigma_le_c_n: bool = True,
                 max_step: Optional[float] = None) -> tuple[str, str]:
    """1 群の `action` と理由 (計画 §2.4)。

    **`blocked` は「差が無い」ではなく「この判定群では判定できない」。** `none` と混ぜない:
    σ̂ が許容上限 c(N) を超えている判定群は σ_eff が目標 0.02% を満たしておらず、設計より
    広いデッドバンドの上で「有意でない」と言うことになる (申し送り 1: NE の F は境界で、
    日を足して破れれば σ̂ は非プールになり c(N) を 2〜3% 超える)。
    """
    n = int(ev.get("n") or 0)
    if n < min_runs:
        return ACTION_BLOCKED, f"判定側 N={n} < min_runs={min_runs} (σ̂ が推定できない)"
    if int(ev.get("n_days") or 0) < min_days:
        return ACTION_BLOCKED, (f"判定群が {ev.get('n_days')} 日ぶんしかない "
                                f"(min_days={min_days}。完了条件『N に別日を含む』)")
    if require_sigma_le_c_n and not ev.get("point_ok"):
        need = ev.get("runs_needed_point")
        return ACTION_BLOCKED, (
            f"σ̂ {100 * ev['sigma_used']:.4f}% > c(N) {100 * ev['c_n']:.4f}% "
            f"({ev.get('sigma_used_source')}, df={ev.get('sigma_used_df')})。"
            + (f"点推定で判定するには N={need} 本 (あと {max(need - n, 0)} 本)"
               if need else "到達限界 c(∞) の外 — 走行では解決しない (D√S 再選定の再発動条件)"))
    delta = float(ev.get("delta"))
    if max_step is not None and abs(delta) > max_step:
        return ACTION_ESCALATED, (f"|Δ| {100 * abs(delta):.4f}% > max_step "
                                  f"{100 * max_step:.4f}% — 提案を出さずエスカレーション")
    if abs(delta) > float(ev["dead_band"]):
        return ACTION_PROPOSED, (f"|Δ| {100 * abs(delta):.4f}% > k·σ_eff "
                                 f"{100 * ev['dead_band']:.4f}% (k={ev['k']:g})")
    return ACTION_NONE, (f"|Δ| {100 * abs(delta):.4f}% ≤ k·σ_eff {100 * ev['dead_band']:.4f}% "
                         f"(k={ev['k']:g}、比 {abs(delta) / ev['dead_band']:.2f})")


def merge_groups(evals: Mapping[str, dict], actions: Mapping[str, tuple[str, str]],
                 *, k: float = sfst.DEFAULT_K) -> dict:
    """方向群 (SW / NE) を 1 つの書き換えにまとめる (計画 §2.6、2026-09-17 決定)。

        門番:  |Δ_i − Δ_j|  ≤  k·√(σ_eff,i² + σ_eff,j²)   ← 全ペアで満たすこと
        合流:  Δ̄ = Σ(Δ_g/σ_eff,g²) / Σ(1/σ_eff,g²),  σ_eff = 1/√Σ(1/σ_eff,g²)
        判定:  significant = |Δ̄| > k·σ_eff

    **門番の意味**: 車両側の SF ドリフトは両方向に同符号・同程度で出るはずなので、片群だけの
    Δ は場所・当日条件側の量である (Phase C が SW だけに見た −0.094% のステップ)。外れたら
    合流せず `escalated` にして人に見せる —— 黙って半分に薄めて提案しない。
    **符号一致は要件にしない** (片群が Δ≃0 だと永久に提案が出なくなる)。符号が食い違った
    ことは `sign_mismatch` に残す。
    """
    labels = [g for g in evals]
    blocked = [g for g in labels if actions[g][0] == ACTION_BLOCKED]
    out: dict = {"labels": labels, "k": k,
                 "delta_by_group": {g: float(evals[g]["delta"]) for g in labels},
                 "sigma_eff_by_group": {g: float(evals[g]["sigma_eff_pooled"]) for g in labels},
                 "blocked_groups": blocked, "pairs": [], "gate_ok": None,
                 "sign_mismatch": False, "delta": float("nan"),
                 "sigma_eff": float("nan"), "dead_band": float("nan"),
                 "significant": None, "action": ACTION_BLOCKED, "reason": ""}
    if blocked:
        out["reason"] = ("群 " + " / ".join(blocked) + " が blocked なので合流しない "
                         "(" + "; ".join(actions[g][1] for g in blocked) + ")")
        return out

    deltas = out["delta_by_group"]
    sigmas = out["sigma_eff_by_group"]
    gate_ok = True
    for i, gi in enumerate(labels):
        for gj in labels[i + 1:]:
            diff = deltas[gi] - deltas[gj]
            lim = k * math.sqrt(sigmas[gi] ** 2 + sigmas[gj] ** 2)
            ok = abs(diff) <= lim
            gate_ok = gate_ok and ok
            out["pairs"].append({"a": gi, "b": gj, "diff": diff, "limit": lim, "ok": bool(ok)})
    out["gate_ok"] = bool(gate_ok)
    out["sign_mismatch"] = bool(len({(d > 0) - (d < 0) for d in deltas.values() if d}) > 1)

    w = {g: 1.0 / (sigmas[g] ** 2) for g in labels}
    sw = sum(w.values())
    out["weights"] = {g: w[g] / sw for g in labels}
    out["delta"] = sum(deltas[g] * w[g] for g in labels) / sw
    out["sigma_eff"] = 1.0 / math.sqrt(sw)
    out["dead_band"] = k * out["sigma_eff"]
    out["significant"] = bool(abs(out["delta"]) > out["dead_band"])

    if not gate_ok:
        bad = [p for p in out["pairs"] if not p["ok"]]
        out["action"] = ACTION_ESCALATED
        out["reason"] = ("群間の Δ が説明できない: "
                         + "; ".join(f"{p['a']}−{p['b']} = {100 * p['diff']:+.4f}% > 判定幅 "
                                     f"{100 * p['limit']:.4f}%" for p in bad)
                         + " — 場所・当日条件側の疑い (Phase C の SW ステップ −0.094% と同じ性格)")
    elif any(actions[g][0] == ACTION_ESCALATED for g in labels):
        out["action"] = ACTION_ESCALATED
        out["reason"] = "; ".join(actions[g][1] for g in labels
                                  if actions[g][0] == ACTION_ESCALATED)
    elif out["significant"]:
        out["action"] = ACTION_PROPOSED
        out["reason"] = (f"合流 Δ {100 * out['delta']:+.4f}% > k·σ_eff "
                         f"{100 * out['dead_band']:.4f}% (k={k:g})")
    else:
        out["action"] = ACTION_NONE
        out["reason"] = (f"合流 Δ {100 * out['delta']:+.4f}% ≤ k·σ_eff "
                         f"{100 * out['dead_band']:.4f}% "
                         f"(比 {abs(out['delta']) / out['dead_band']:.2f})")
    return out


def bias_note(delta: float, bias_pct: Optional[Sequence[float]] = None) -> list[str]:
    """Δ に残るベースライン由来の偏りの注記 (計画 §2.5、申し送り 2)。

    $\\hat{x}_{base}$ は 07-23（高い側の日）1 日で決まっているので、判定群が複数日の平均に
    近づくと Δ に −0.02〜−0.03% の偏りが残る。**rationale の必須項目**。
    """
    if not bias_pct:
        return []
    lo, hi = (min(bias_pct) / 100.0, max(bias_pct) / 100.0)
    eff = sorted((delta - lo, delta - hi))
    return [f"Δ = {100 * delta:+.4f}%",
            f"  うち x̂_base が単日であることによる偏り: {100 * lo:+.3f} 〜 {100 * hi:+.3f}% "
            "(Phase C 実施記録 §13.4)",
            f"  偏りを引いた実効 Δ: {100 * eff[0]:+.4f} 〜 {100 * eff[1]:+.4f}%"]
