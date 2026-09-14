#!/usr/bin/env python3
"""実走行の `run.json` に統計層を当てる検証 (実装 #8)。

Stage 3 の統計は ROS も bag も要らない。入力は **Stage 2 の出力** だけ。

    python3 test_sfagg_stats_real.py --runs runs/

見るもの:

    ① `run.json` から成分分解までが素通しで組めること (#9 が読む経路そのもの)
    ② N=2 が **推定不能** として正しく止まること (設計 `--min-runs 3`)
    ③ 実測 b_s から測った ρ̂₁ が、バイアスを戻すと extraction doc の 0.320 と
       整合すること —— 「S=9 では測れないが、測った値は診断として意味がある」
    ④ 既定 policy (`sigma_run_floor` 0.0005 / N_base 6) では目標 0.02% に
       **到達不能**であることを実データの σ で確認する (実装 #8 の残件 1)

`--runs` に 5 走行以上あれば ②③ の代わりに σ_run と成分分解の実値を出す。
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import stats as sfst  # noqa: E402

_FAILED: list[str] = []

TARGET_SIGMA_EFF = 2.0e-4        # 目標 0.02%
DEFAULT_FLOOR = sfst.DEFAULT_SIGMA_RUN_FLOOR
DEFAULT_N_BASE = sfst.DEFAULT_N_BASE   # Phase B で 7 に確定 (既存 7 本がベースライン)
OLD_N_BASE = 6                          # 未決事項 2 の旧既定。④ の歴史的な検算に使う


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def load_runs(d: Path) -> list[dict]:
    out = []
    for p in sorted(d.glob("*.run.json")):
        r = json.loads(p.read_text(encoding="utf-8"))
        if r.get("p2_verdict") and r.get("x_hat_run") is not None:
            out.append(r)
        else:
            print(f"  -- {p.name} は P2 棄却 / x̂_run 無しなので除外")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", default="runs", help="run.json の置き場")
    ap.add_argument("--k", type=float, default=sfst.DEFAULT_K)
    a = ap.parse_args(argv)

    runs = load_runs(Path(a.runs))
    if not runs:
        print(f"NG {a.runs} に採用できる run.json が無い")
        return 2

    ids = list(runs[0]["weights"])
    w = np.array([runs[0]["weights"][i] for i in ids], float)
    xs = [r["x_hat_run"] for r in runs]
    n = len(runs)
    print(f"\n[1] 入力 {n} 走行 / {len(ids)} 区間 / 合計 "
          f"{runs[0].get('total_length_m', float('nan')):.0f} m")
    for r in runs:
        print(f"      {r['run_id']}  x̂_run = {r['x_hat_run']:.9f}  "
              f"fingerprint {str(r.get('config_fingerprint'))[:8]}")

    fps = {r.get("config_fingerprint") for r in runs}
    check("全走行の config_fingerprint が一致 (平均してよい集合)", len(fps) == 1,
          f"{len(fps)} 種類: {sorted(str(f)[:8] for f in fps)}")

    # ① run.json → 成分分解が素通しで組める。**S ≥ 3 のときだけ** (成分分解と ρ₁ は区間の列が
    # 要る。odaiba_shinagawa の SW=2 区間 / NE=1 区間では意味が無いので、Phase B ではスキップして
    # [3] σ_run と [7] プール推定だけを見る)
    few_sections = len(ids) < 3
    if few_sections:
        print(f"\n[2] 成分分解 — スキップ (S={len(ids)} < 3。成分分解・ρ₁・S_eff は 9 区間向け)")
        vc = se = None
    else:
        vc, se = _sections_block(runs, ids, w, n)

    # ② σ_run
    print("\n[3] σ_run")
    sr = sfst.sigma_run(xs)
    print(f"      σ̂ (生値) = {100*sr.sigma_run_raw:.4f}%   "
          f"90%CI [{100*sr.ci_lo:.4f}%, {100*sr.ci_hi:.4f}%]   df={sr.df}")
    if n < sfst.DEFAULT_MIN_RUNS:
        check("② N<3 は推定不能として止まる", not sr.estimable, sr.reason)
    else:
        check("② N≥3 なので推定可能", sr.estimable, sr.reason or "-")
        check("floor の張り付き状況が明示される", isinstance(sr.floored, bool),
              "floor に張り付いている (σ̂ < 0.05%)" if sr.floored else "生値が通っている")

    _phase_b_block(xs, sr, n)
    if not few_sections:
        _tail_block(runs, ids, w, n, vc, se)

    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全項目 OK")
    return 0


def _sections_block(runs, ids, w, n):
    print("\n[2] 成分分解")
    mat, rids, sids = sfst.matrix_from_runs(
        [r["x_hat_by_section"] for r in runs], ids, [r["run_id"] for r in runs])
    vc = sfst.variance_components(mat, rids, sids)
    check("① run.json から行列 → 成分分解が組める",
          mat.shape == (n, len(ids)) and np.isfinite(vc.ms_resid),
          f"shape {mat.shape}  MS_resid {vc.ms_resid:.3e}")
    print(f"      σ̂_e = {100*vc.sigma_e:.4f}%   σ̂_a² = {vc.sigma_a2:+.3e}"
          f"   σ̂_b = {100*vc.sigma_b:.4f}%")
    print(f"      estimable = {vc.estimable}"
          + (f"  ({vc.reason})" if vc.reason else ""))
    print("      場所効果 b_s [%]: "
          + "  ".join(f"{s}:{100*vc.b_s[s]:+.4f}" for s in sids))

    # ③ ρ̂₁ とバイアス
    print("\n[4] 空間自己相関")
    se = sfst.s_eff(w, section_series=vc.section_series())
    bias = sfst.rho1_bias(len(ids))
    implied = se.rho1_measured - bias
    print(f"      実測 ρ̂₁ = {se.rho1_measured:+.3f}   "
          f"バイアス {bias:+.3f}   バイアス補正後 ≈ {implied:+.3f}")
    check("③ バイアスを戻した ρ₁ が extraction doc の 0.320 と同じ符号・桁",
          implied > 0.1, f"{implied:+.3f} vs 0.320")
    check("③ S=9 なので ρ₁ は測らず既定を使う (保守側)",
          se.source == "geometric", se.note)
    print(f"      S_eff  独立 {se.independent:.1f} / 重み {se.weighted:.3f} / "
          f"相関のみ {se.rho_only:.3f} / 相関込み {se.correlated:.3f} "
          f"→ 保守 {se.conservative:.3f}")
    check("重み補正 S_eff が 8.4 (設計の実測値)", abs(se.weighted - 8.4) < 0.05,
          f"{se.weighted:.3f}")
    return vc, se


def _phase_b_block(xs, sr, n):
    # ④ 目標 0.02% への到達性
    print("\n[5] 目標 0.02% への到達性")
    print("      sigma_run        N_base   sigma_eff 下限   0.02% に届く N")
    hit_unreachable = False
    for label, sig in ((f"measured {100*sr.sigma_run_raw:.4f}%", sr.sigma_run_raw),
                       (f"floor    {100*DEFAULT_FLOOR:.4f}%", DEFAULT_FLOOR),
                       ("old floor 0.0500%", 5e-4),
                       ("design   0.0370%", 3.7e-4)):
        for nb in (OLD_N_BASE, DEFAULT_N_BASE, 30, None):
            need = sfst.runs_needed(sig, TARGET_SIGMA_EFF, nb)
            lim = 100 * sig / math.sqrt(nb) if nb else 0.0
            print(f"      {label:16s} {str(nb):>6s}   {lim:9.4f}%       "
                  f"{'届かない' if need is None else f'N={need}'}")
            if need is None and nb == OLD_N_BASE and sig == 5e-4:
                hit_unreachable = True
    check("④ 旧既定 floor 0.05% + N_base 6 なら目標 0.02% に到達不能だった",
          hit_unreachable,
          f"σ_eff の下限 {100*5e-4/math.sqrt(OLD_N_BASE):.4f}% "
          f"> 目標 {100*TARGET_SIGMA_EFF:.4f}%")
    check("④ 現在の既定 floor では実測 σ̂ が floor に張り付かない",
          sr.sigma_run_raw > DEFAULT_FLOOR,
          f"σ̂ {100*sr.sigma_run_raw:.4f}% > floor {100*DEFAULT_FLOOR:.4f}%")


    # ⑤ Phase B: プール推定と完了条件 (V-B2 / V-B3)
    print("\n[7] Phase B — プール σ̂ と完了条件 (N_base = 走行数、判定側 N = 0 の現状値)")
    srp0 = sfst.sigma_run_pooled(xs, [])
    check("⑤ 判定側 0 本のプール σ̂ はベースライン単群の std に一致 (V-B2)",
          abs(srp0.sigma_run_raw - sr.sigma_run_raw) < 1e-15 and srp0.df == sr.df
          and not srp0.estimable and srp0.n_base == n,
          f"σ̂ {100*srp0.sigma_run_raw:.4f}%  df={srp0.df}  {srp0.reason}")
    cn = sfst.c_n(TARGET_SIGMA_EFF, n, n)
    print(f"      c(N={n}; N_base={n}) = {100*cn:.4f}%   c(inf) = "
          f"{100*sfst.c_inf(TARGET_SIGMA_EFF, n):.4f}%   "
          f"CI 上限 {100*srp0.ci_hi:.4f}% → {'合格' if srp0.ci_hi <= cn else '未達'}")
    need_pt = sfst.runs_needed(sr.sigma_run_raw, TARGET_SIGMA_EFF, n)
    need_np = sfst.runs_needed_ci(sr.sigma_run_raw, TARGET_SIGMA_EFF, n)
    need_pl = sfst.runs_needed_ci(sr.sigma_run_raw, TARGET_SIGMA_EFF, n, df_extra=n - 1)
    print(f"      必要 N: 点推定 {need_pt} / 非プール CI {need_np} / プール CI {need_pl}")
    check("⑤ CI 版の必要 N は点推定より大きく、プールは非プールより小さい",
          need_pt is not None and need_np is not None and need_pl is not None
          and need_pt <= need_pl <= need_np)
    if n >= 7:
        k = n - 3
        srp = sfst.sigma_run_pooled(xs[:k], xs[k:])
        check(f"⑤ 同一日の {k}+3 分割は等分散 (F ≤ F_crit) で df={n - 2} (V-B3)",
              srp.estimable and srp.df == n - 2 and srp.f_ok is True and srp.n == 3,
              f"F={srp.f_ratio:.2f} ≤ {srp.f_crit:.2f}  σ̂_pooled {100*srp.sigma_run_raw:.4f}%")


def _tail_block(runs, ids, w, n, vc, se):
    # 代用 SE と律速
    fb = sfst.fallback_sigma_run(
        [runs[0]["x_hat_by_section"][i] for i in ids], w, se.conservative)
    print(f"\n[6] N<5 の代用 SE = {100*fb:.4f}% "
          f"(走行 {runs[0]['run_id']} の区間間ばらつき / √{se.conservative:.2f})")
    if n >= 2:
        d = [runs[0]["x_hat_by_section"][i] - runs[1]["x_hat_by_section"][i]
             for i in ids]
        sed = sfst.weighted_se(d, w)
        check("代用 SE は走行間差の加重SE より過大 (時間不変な b_s を含むため)",
              fb > sed, f"{100*fb:.4f}% vs {100*sed:.4f}% ({fb/sed:.1f} 倍)")
    print(f"      律速: {sfst.bottleneck(vc.sigma_a, vc.sigma_e, se.conservative)}"
          + ("  (σ̂_a² < 0 = 走行効果は検出限界以下)"
             if vc.run_effect_below_detection else ""))



if __name__ == "__main__":
    raise SystemExit(main())
