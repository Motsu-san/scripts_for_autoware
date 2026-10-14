#!/usr/bin/env python3
"""sfagg.stats の自己テスト + **V0** (実装 #8)。

    python3 test_sfagg_stats.py

V0 (設計 §検証): 合成データ (既知 SF・既知の場所効果を注入した pose + velocity) で
S1→S3 を通す。合格基準は「既知 SF を 1e-5 で回収 / 既知 σ_a・σ_e を成分分解が
±30% で回収 (N=10, S=9)」。

Stage 3 の CLI (`sf_decide.py`) は #9 なのでまだ無い。ここでの「S3」は
**#8 が担当する統計の中身** (σ̂_run / CI / σ_eff / 成分分解 / S_eff) で、
台帳と提案 patch は #9 の担当。チェーンは

    合成 RunSignals ──S1── sfobs.compute_run ─▶ passes.csv
                     ──S2── sfagg2.load_passes / run_value ─▶ x̂_run
                     ──S3── sfst.sigma_run / variance_components / s_eff

と実物の関数だけを通す (合成 bag を書かないぶんだけ手前で入る。bag の読みは
`test_sfagg_bagio.py` の担当)。

ROS は要らない。scipy も要らない (**使わないことがテスト項目**)。
"""

from __future__ import annotations

import ast
import math
import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sf_extract_run as s1  # noqa: E402
from sfagg import aggregate as sfagg2  # noqa: E402
from sfagg import observable as sfobs  # noqa: E402
from sfagg import sections as sfsec  # noqa: E402
from sfagg import stats as sfst  # noqa: E402

_FAILED: list[str] = []

T0 = 1_700_000_000_000_000_000

# 確定 9 区間 (実 sections.yaml と同じ長さ。重み 8.4 を実測と揃えるため)。
SECTION_LENGTHS: dict[str, float] = {
    "sf_001": 215.0, "sf_003": 210.0, "sf_004": 185.0, "sf_006": 140.0,
    "sf_008": 135.0, "sf_009": 115.0, "sf_010": 115.0, "sf_011": 110.0,
    "sf_012": 110.0,
}

# χ² の真値 (Abramowitz & Stegun / R qchisq)。Wilson-Hilferty の誤差を測る基準。
CHI2_TABLE: dict[tuple[int, float], float] = {
    (1, 0.05): 0.0039321400, (1, 0.95): 3.8414588207,
    (2, 0.05): 0.1025865888, (2, 0.95): 5.9914645471,
    (4, 0.025): 0.4844185571, (4, 0.975): 11.1432867819,
    (6, 0.05): 1.6353828943, (6, 0.95): 12.5915872437,
    (7, 0.05): 2.1673499093, (7, 0.95): 14.0671404493,
    (9, 0.05): 3.3251128431, (9, 0.95): 16.9189776046,
    (72, 0.05): 53.4623329633, (72, 0.95): 92.8082703831,
}


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def raises(name: str, fn, needle: str = "") -> None:
    try:
        fn()
    except sfst.StatsError as e:
        ok = needle in str(e)
        check(name, ok, "" if ok else f"文言に {needle!r} が無い: {e}")
        return
    except Exception as e:  # noqa: BLE001
        check(name, False, f"StatsError 以外が飛んだ: {type(e).__name__}: {e}")
        return
    check(name, False, "例外が飛ばなかった")


# ---------------------------------------------------------------------------
# 1. 分位関数 (scipy 不使用)
# ---------------------------------------------------------------------------
def test_quantiles() -> None:
    print("\n[1] 分位関数 (scipy 不使用)")

    # 標準正規: 教科書値
    for p, z in ((0.5, 0.0), (0.975, 1.9599639845), (0.95, 1.6448536270),
                 (0.005, -2.5758293035), (1e-6, -4.7534243088)):
        check(f"norm_ppf({p})", abs(sfst.norm_ppf(p) - z) < 2e-9,
              f"{sfst.norm_ppf(p):.10f} vs {z}")
    raises("norm_ppf(0) は例外", lambda: sfst.norm_ppf(0.0), "開区間")

    # χ² CDF: 自前の正則化不完全ガンマを **閉形式** と突合する (表とは独立)
    #   df=1: P = erf(√(x/2))   df=2: P = 1 − e^(−x/2)   df=4: P = 1 − e^(−x/2)(1+x/2)
    worst_cf = 0.0
    for x in (0.1, 0.5, 1.0, 3.0, 8.0, 20.0):
        worst_cf = max(
            worst_cf,
            abs(sfst.chi2_cdf(x, 1) - math.erf(math.sqrt(x / 2))),
            abs(sfst.chi2_cdf(x, 2) - (1 - math.exp(-x / 2))),
            abs(sfst.chi2_cdf(x, 4) - (1 - math.exp(-x / 2) * (1 + x / 2))))
    check("chi2_cdf が閉形式 (df=1/2/4) と一致", worst_cf < 1e-15, f"最悪 {worst_cf:.2e}")

    # 公表表との突合 (df=1/2/6/7/9 は教科書値そのもの)
    for (df, p), x in CHI2_TABLE.items():
        got = sfst.chi2_cdf(x, df)
        check(f"chi2_cdf(df={df}, x={x:.4f})", abs(got - p) < 1e-9, f"{got:.10f}")

    # Wilson-Hilferty 単体の誤差 (設計が指定した式) と、補正後の誤差
    print("      df    p        真値       WH        誤差      補正後      誤差")
    wh_worst, ref_worst = 0.0, 0.0
    for (df, p), x in sorted(CHI2_TABLE.items()):
        wh = sfst.chi2_ppf_wh(p, df)
        rf = sfst.chi2_ppf(p, df)
        e_wh, e_rf = abs(wh / x - 1.0), abs(rf / x - 1.0)
        wh_worst, ref_worst = max(wh_worst, e_wh), max(ref_worst, e_rf)
        print(f"      {df:3d}  {p:.3f}  {x:9.5f}  {wh:9.5f}  {100*e_wh:+7.2f}%  "
              f"{rf:9.5f}  {100*e_rf:+9.5f}%")
    check("WH 単体は小さい df の下側で外す (補正が要る根拠)", wh_worst > 0.05,
          f"最悪 {100*wh_worst:.1f}%")
    check("補正後は表と 1e-4 相対で一致", ref_worst < 1e-4, f"最悪 {100*ref_worst:.5f}%")

    # 単調性と CDF との往復
    xs = [sfst.chi2_ppf(p, 6) for p in (0.01, 0.05, 0.5, 0.95, 0.99)]
    check("chi2_ppf は p について単調増加", all(a < b for a, b in zip(xs, xs[1:])))
    # 往復を裾まで含めて総当たりする。WH は df=5 / p=1e-6 で 0 に潰れ、素の Newton
    # だとそこから 7.5e12 まで発散した (安全化した括り + 二分フォールバックの根拠)。
    worst_rt = max(
        abs(sfst.chi2_cdf(sfst.chi2_ppf(p, df), df) - p) / p
        for df in (1, 2, 3, 5, 8, 13, 21, 50, 100, 500, 2000)
        for p in (1e-9, 1e-6, 1e-4, 0.001, 0.01, 0.1, 0.5, 0.9, 0.99, 0.999,
                  1 - 1e-4, 1 - 1e-6, 1 - 1e-9))
    check("chi2_ppf → chi2_cdf の往復 (143 通り、裾まで)", worst_rt < 1e-9,
          f"最悪相対 {worst_rt:.2e}")
    check("裾で WH が 0 に潰れても発散しない (df=5, p=1e-6)",
          0.0 < sfst.chi2_ppf(1e-6, 5) < 1.0
          and sfst.chi2_ppf_wh(1e-6, 5) == 0.0,
          f"WH {sfst.chi2_ppf_wh(1e-6, 5):.3e} → 補正後 {sfst.chi2_ppf(1e-6, 5):.3e}")

    # scipy を import していないこと (設計の指示。環境の scipy 1.8.0 が numpy と非互換)
    src = Path("sfagg/stats.py").read_text(encoding="utf-8")
    check("stats.py は scipy を import しない", "scipy" not in src.split('"""')[2])
    check("scipy が sys.modules に入らない", "scipy" not in sys.modules)


# ---------------------------------------------------------------------------
# 2. σ_run の一次推定
# ---------------------------------------------------------------------------
def test_sigma_run() -> None:
    print("\n[2] σ_run の一次推定")

    x = [0.997044, 0.996818, 0.997150, 0.996930, 0.997061,
         0.996877, 0.997002]                                    # N=7
    sr = sfst.sigma_run(x)
    raw = float(np.std(x, ddof=1))
    check("σ̂ は std(ddof=1)", abs(sr.sigma_run_raw - raw) < 1e-15, f"{raw:.3e}")
    check("N / df", sr.n == 7 and sr.df == 6)
    check("estimable", sr.estimable and sr.source == "runs")
    check("x̄", abs(sr.x_bar - float(np.mean(x))) < 1e-15)
    # floor は実測レンジ (σ̂ 0.011%) より十分下 (0.001%) に置いてあるので効かない。
    check("既定 floor 0.001% は実測レンジで効かない (データの値がそのまま通る)",
          not sr.floored and sr.sigma_run == raw,
          f"σ̂ {100*raw:.4f}% > floor {100*sfst.DEFAULT_SIGMA_RUN_FLOOR:.4f}%")
    check("既定 floor は実測レンジより 1 桁以上小さい",
          sfst.DEFAULT_SIGMA_RUN_FLOOR < raw / 10,
          f"floor {100*sfst.DEFAULT_SIGMA_RUN_FLOOR:.4f}% vs σ̂ {100*raw:.4f}%")
    # ⚠️ 旧既定 0.05% への差し戻しの検出器。あれだと σ_run が常に張り付いた。
    check("旧既定 0.05% なら実測レンジでも張り付いていた (差し戻しの検出器)",
          sfst.sigma_run(x, floor=5e-4).floored,
          f"σ̂ {100*raw:.4f}% < 0.0500% → σ_run が 0.0500% に固定される")

    lo, hi = sr.ci
    check("CI が σ̂ を挟む", lo < raw < hi, f"[{lo:.3e}, {hi:.3e}]")
    check("CI は非対称 (上側が長い)", (hi - raw) > (raw - lo),
          f"-{100*(1-lo/raw):.0f}% / +{100*(hi/raw-1):.0f}%")
    # df=6 の理論値と突合
    exp_lo = raw * math.sqrt(6 / sfst.chi2_ppf(0.95, 6))
    exp_hi = raw * math.sqrt(6 / sfst.chi2_ppf(0.05, 6))
    check("CI が χ² の式どおり", abs(lo - exp_lo) < 1e-15 and abs(hi - exp_hi) < 1e-15,
          f"N=7 90%CI = [{100*lo:.4f}%, {100*hi:.4f}%] "
          f"(-{100*(1-lo/raw):.0f}% / +{100*(hi/raw-1):.0f}%)")

    # 推定不能の 3 段
    for n, needle in ((0, "最低 2 走行"), (1, "最低 2 走行"), (2, "min_runs")):
        sr_n = sfst.sigma_run(x[:n])
        check(f"N={n} は推定不能", not sr_n.estimable and needle in sr_n.reason,
              sr_n.reason)
    sr2 = sfst.sigma_run(x[:2])
    check("N=2 でも σ̂ の生値と CI は出す (レポート用)",
          np.isfinite(sr2.sigma_run_raw) and np.isfinite(sr2.ci_lo))
    check("N=2 の sigma_run は nan (判定に使わせない)", math.isnan(sr2.sigma_run))
    check("N=2 の相対誤差 76% が理由に出る (設計の数字)", "76%" in sr2.reason, sr2.reason)
    check("std の相対誤差は c4 の厳密式", all(
        abs(sfst.std_relative_error(df) - v) < 5e-4
        for df, v in ((1, 0.7555), (6, 0.2941), (9, 0.2388))),
        f"df=1 {sfst.std_relative_error(1):.4f} / df=6 "
        f"{sfst.std_relative_error(6):.4f} / df=9 {sfst.std_relative_error(9):.4f}")

    # floor
    tight = [0.997000, 0.997001, 0.997002, 0.997001, 0.997000]
    srf = sfst.sigma_run(tight)
    check("floor より小さい σ̂ には floor が効く",
          srf.floored
          and abs(srf.sigma_run - sfst.DEFAULT_SIGMA_RUN_FLOOR) < 1e-18,
          f"raw {srf.sigma_run_raw:.2e} → {srf.sigma_run:.2e}")
    check("floor 適用は reason に出る", "floor" in srf.reason)
    check("生値は floor で潰されない", srf.sigma_run_raw < 1e-5)

    # fallback
    srb = sfst.sigma_run(x[:2], fallback=1.2e-4)
    check("fallback を渡すと値は入る", abs(srb.sigma_run - 1.2e-4) < 1e-18)
    check("fallback でも estimable は偽のまま", not srb.estimable
          and srb.source == "fallback_sections")

    # nan / None を落とす
    check("nan / None は本数に数えない",
          sfst.sigma_run([0.997, None, float("nan"), 0.9971, 0.9972]).n == 3)

    # as_dict は JSON に載る形
    d = sr.as_dict()
    check("as_dict に nan が残らない", all(
        not (isinstance(v, float) and not np.isfinite(v)) for v in d.values()))
    check("as_dict のキー",
          {"sigma_run", "sigma_run_ci_lo", "sigma_run_ci_hi",
           "estimable", "floored", "df"} <= set(d))


def test_sigma_eff() -> None:
    print("\n[3] σ_eff / デッドバンド")
    s = 3.7e-4
    check("σ_eff = σ̂·√(1/N + 1/N_base)",
          abs(sfst.sigma_eff(s, 7, 6) - s * math.sqrt(1 / 7 + 1 / 6)) < 1e-18)
    check("N_base=None なら 1/N だけ",
          abs(sfst.sigma_eff(s, 7, None) - s / math.sqrt(7)) < 1e-18)
    check("N_base があるほうが σ_eff は大きい",
          sfst.sigma_eff(s, 7, 6) > sfst.sigma_eff(s, 7, None))
    check("N が増えると σ_eff は減る",
          sfst.sigma_eff(s, 20, 6) < sfst.sigma_eff(s, 7, 6))
    check("σ̂ が nan なら nan", math.isnan(sfst.sigma_eff(float("nan"), 7, 6)))
    check("N<1 は nan", math.isnan(sfst.sigma_eff(s, 0, 6)))
    check("k·σ_eff", abs(sfst.dead_band(1.5e-4, 2.0) - 3.0e-4) < 1e-18)

    # 目標 0.02% に届く走行数 (#11 の収束曲線の素)
    check("σ_run 0.037% / N_base 6 なら N=8 で σ_eff ≤ 0.02%",
          sfst.runs_needed(3.7e-4, 2.0e-4, 6) == 8,
          f"{sfst.runs_needed(3.7e-4, 2.0e-4, 6)}")
    check("N_base 無しなら N=4 で足りる", sfst.runs_needed(3.7e-4, 2.0e-4, None) == 4)
    # ⚠️ 既定 floor では目標に永久に届かない
    floor_limit = 5e-4 / math.sqrt(6)
    check("既定 floor 0.05% + N_base 6 では σ_eff の下限が 0.0204% で目標 0.02% に届かない",
          sfst.runs_needed(5e-4, 2.0e-4, 6) is None and floor_limit > 2.0e-4,
          f"下限 {100*floor_limit:.4f}% > 目標 0.0200%")
    check("floor を 0.02% に下げれば N=2 で届く",
          sfst.runs_needed(2e-4, 2.0e-4, 6) == 2,
          f"{sfst.runs_needed(2e-4, 2.0e-4, 6)}")
    check("N_base を 30 まで増やせば既定 floor でも N=8 で届く",
          sfst.runs_needed(5e-4, 2.0e-4, 30) == 8,
          f"{sfst.runs_needed(5e-4, 2.0e-4, 30)}")

    # 設計 §レポート例 (Δ=+0.043% / k·σ_eff=0.028% / k=2, N=7, σ_run=0.037%) の再現。
    # 既定 k は 2026-09-17 に 2.5 になった (Phase C 実施記録 §14) ので、例の再現は k=2.0 を明示する。
    check("既定 k は 2.5 (2026-09-17)", sfst.DEFAULT_K == 2.5, f"{sfst.DEFAULT_K}")
    # 0.028% は N_base を数えていない側 (σ̂/√7) で出る。ベースラインを本ツールの
    # N_base=6 走行から取ると 0.041% に広がる —— **判定が通りにくくなる** ので、
    # #9 が σ_eff を出すときは N_base の有無を必ずレポートに書く必要がある。
    se_no_base = sfst.sigma_eff(3.7e-4, 7, None)
    check("設計のレポート例 k·σ_eff = 0.028% を再現 (N_base 無し)",
          abs(100 * sfst.dead_band(se_no_base, k=2.0) - 0.028) < 0.0005,
          f"{100*sfst.dead_band(se_no_base, k=2.0):.4f}%")
    se_base = sfst.sigma_eff(3.7e-4, 7, 6)
    check("N_base=6 を数えると 0.041% に広がる",
          abs(100 * sfst.dead_band(se_base, k=2.0) - 0.041) < 0.001,
          f"{100*sfst.dead_band(se_base, k=2.0):.4f}%")


# ---------------------------------------------------------------------------
# 3b. Phase B — プール σ̂ / F 分位 / c(N) / CI 版の必要 N
# ---------------------------------------------------------------------------
def test_phase_b() -> None:
    print("\n[3b] Phase B: プール σ̂ と完了条件")

    # F 分位 (R qf の値)。scipy 不使用の不完全ベータで出す
    for (d1, d2), want in (((4, 6), 4.5337), ((6, 6), 4.2839), ((2, 6), 5.1433),
                           ((1, 1), 161.4476), ((10, 20), 2.3479)):
        got = sfst.f_ppf(0.95, d1, d2)
        check(f"F_0.95({d1},{d2}) = {want}", abs(got - want) < 2e-4 * want, f"{got:.4f}")
    check("F の CDF と分位が往復する", abs(sfst.f_cdf(sfst.f_ppf(0.9, 5, 7), 5, 7) - 0.9) < 1e-9)
    check("不完全ベータの端点", sfst.betainc(2.0, 3.0, 0.0) == 0.0 and sfst.betainc(2.0, 3.0, 1.0) == 1.0)
    check("I_x(1,1) = x", abs(sfst.betainc(1.0, 1.0, 0.37) - 0.37) < 1e-12)

    # 既定 N_base は Phase B で 7
    check("DEFAULT_N_BASE = 7 (Phase B の確定値)", sfst.DEFAULT_N_BASE == 7)

    # c(N) / c(∞)
    check("c(7; 6) = 0.0359%", abs(100 * sfst.c_n(2e-4, 7, 6) - 0.0359) < 5e-5,
          f"{100*sfst.c_n(2e-4, 7, 6):.4f}%")
    check("c(7; 7) = 0.0374%", abs(100 * sfst.c_n(2e-4, 7, 7) - 0.0374) < 5e-5,
          f"{100*sfst.c_n(2e-4, 7, 7):.4f}%")
    check("c(∞; 7) = 0.0529%", abs(100 * sfst.c_inf(2e-4, 7) - 0.0529) < 5e-5)
    check("c(∞; None) は無限", math.isinf(sfst.c_inf(2e-4, None)))

    # ★★ N_base の導出 (bootstrap.n_base: auto)。
    #     σ_eff は (1/N + 1/N_base) にしか依存しない = N と N_base は対称なので、
    #     σ̂ と target だけでは配分が決まらない。決定原理は**総走行数の最小化**
    #     (phase_b_execution_plan.md §3.3) で、対称性から N = N_base、
    #     N_base = ⌈2(σ̂/target)²⌉。
    for sig, want in ((4.40e-4, 10), (4.14e-4, 9), (4.66e-4, 11), (4.34e-4, 10)):
        check(f"n_base_for_target({100*sig:.4f}%) = {want}",
              sfst.n_base_for_target(sig, 2e-4) == want,
              str(sfst.n_base_for_target(sig, 2e-4)))
    # 総当たりで「総走行数が最小」を検算する。最適は平らなので N_base そのものは
    # 一致しなくてよいが、**総本数は一致しなければならない**。
    for sig in (4.40e-4, 4.14e-4, 4.66e-4, 4.34e-4, 3.0e-4, 6.0e-4):
        nb = sfst.n_base_for_target(sig, 2e-4)
        tot = nb + sfst.runs_needed(sig, 2e-4, nb)
        best = min(b + sfst.runs_needed(sig, 2e-4, b)
                   for b in range(1, 600) if sfst.runs_needed(sig, 2e-4, b))
        check(f"総走行数が最小 (σ̂ {100*sig:.4f}%)", tot == best, f"{tot} vs {best}")
        # c(∞) の下限を自動的に満たす = 届かない N_base を返さない。
        check(f"c(∞) の下限を満たす (σ̂ {100*sig:.4f}%)",
              sig < sfst.c_inf(2e-4, nb)
              and sfst.runs_needed(sig, 2e-4, nb) is not None)
    check("σ̂ が 0 や NaN なら None",
          sfst.n_base_for_target(0.0, 2e-4) is None
          and sfst.n_base_for_target(float("nan"), 2e-4) is None
          and sfst.n_base_for_target(4e-4, 0.0) is None)
    check("f_up(6) = 1.915 (sigma_ci の hi/s と同じ)",
          abs(sfst.f_up(6) - 1.915) < 1e-3
          and abs(sfst.f_up(6) - sfst.sigma_ci(1.0, 6)[1]) < 1e-15, f"{sfst.f_up(6):.4f}")

    # プール σ̂: 等分散の合成。平均差があっても σ̂ は汚れない
    rng = np.random.default_rng(20260914)

    def draw(mean: float, sd: float, n: int) -> np.ndarray:
        # 標本 std を **ちょうど sd** に揃える (N=7 の乱数だと分散比が偶然 10 倍を超えることがあり、
        # 「等分散なのに f_ok=False」の偽陽性で検定の spec が読めなくなる)。
        z = rng.normal(0.0, 1.0, n)
        return mean + sd * (z - z.mean()) / z.std(ddof=1)

    base = draw(0.9977, 2.6e-4, 7)
    cur = draw(0.9967, 2.6e-4, 9)                       # Δ = −0.1% (摩耗ドリフト相当)
    srp = sfst.sigma_run_pooled(base, cur)
    sb, sc = float(np.std(base, ddof=1)), float(np.std(cur, ddof=1))
    want = math.sqrt((6 * sb * sb + 8 * sc * sc) / 14)
    check("σ̂² = [(N_base−1)s_b² + (N−1)s_c²]/(N_base+N−2)",
          abs(srp.sigma_run_raw - want) < 1e-15, f"{100*want:.4f}%")
    check("df = N_base + N − 2 = 14", srp.df == 14)
    check("n は判定側 N (=9)、n_base は 7", srp.n == 9 and srp.n_base == 7)
    check("平均差 Δ は σ̂ に入らない (x̄ は群ごとに出る)",
          abs(srp.x_bar - float(cur.mean())) < 1e-15
          and abs(srp.x_bar_base - float(base.mean())) < 1e-15
          and abs(srp.x_bar - srp.x_bar_base + 1e-3) < 5e-4)
    check("estimable / source=pooled", srp.estimable and srp.pooled)
    check("F 比 = s_c²/s_b²、F_crit = F_0.95(8, 6)",
          abs(srp.f_ratio - (sc * sc) / (sb * sb)) < 1e-12
          and abs(srp.f_crit - sfst.f_ppf(0.95, 8, 6)) < 1e-12)
    check("等分散 (F=1) なら f_ok=True", srp.f_ok is True and abs(srp.f_ratio - 1.0) < 1e-9,
          f"F={srp.f_ratio:.2f} ≤ {srp.f_crit:.2f}")
    check("CI が χ² の式どおり (df=14)",
          abs(srp.ci_hi - srp.sigma_run_raw * sfst.f_up(14)) < 1e-15)
    check("全体を 1 群にした std とは違う (平均差が入るぶん大きい)",
          float(np.std(np.concatenate([base, cur]), ddof=1)) > srp.sigma_run_raw)
    d = srp.as_dict()
    check("as_dict にプールのキーが出る", {"n_base", "s_base", "s_cur", "f_ratio", "f_crit", "f_ok"} <= set(d))
    check("非プールの as_dict にはプールのキーが出ない",
          "f_ratio" not in sfst.sigma_run(cur).as_dict())

    # 等分散が破れる (判定群の分散が 4 倍) → f_ok=False、reason に出る。値は出す
    cur_wide = draw(0.9977, 2.6e-4 * 2.5, 9)
    srw = sfst.sigma_run_pooled(base, cur_wide)
    check("分散比 6.25 倍なら f_ok=False (日間変動の印)", srw.f_ok is False and "F=" in srw.reason,
          f"F={srw.f_ratio:.2f} > {srw.f_crit:.2f}")
    check("それでも σ̂ と CI は出す (判断はしない)", srw.estimable and np.isfinite(srw.ci_hi))

    # 判定側が足りないとき
    sr0 = sfst.sigma_run_pooled(base, [])
    check("判定側 0 本: ベースライン単群の std と一致、df=6、estimable=False",
          abs(sr0.sigma_run_raw - sb) < 1e-15 and sr0.df == 6 and not sr0.estimable
          and "N=0" in sr0.reason and math.isnan(sr0.sigma_run))
    sr1 = sfst.sigma_run_pooled(base, cur[:1])
    check("判定側 1 本: 分散に寄与しない (df=6)", sr1.df == 6 and not sr1.estimable)
    sr2 = sfst.sigma_run_pooled(base, cur[:2])
    check("判定側 2 本: df=7 だが min_runs 未満で estimable=False",
          sr2.df == 7 and not sr2.estimable and math.isnan(sr2.f_ratio) is False)
    check("両群とも 1 本以下なら df=0 で nan", sfst.sigma_run_pooled([1.0], [1.0]).df == 0)
    check("nan / None は本数に数えない",
          sfst.sigma_run_pooled(list(base) + [None, float("nan")], cur).n_base == 7)

    # CI 版の必要 N — 計画書 §3.1 の表を再現する
    tbl = ((2.66e-4, 3, 12, 9), (2.41e-4, 2, 10, 7), (3.0e-4, 4, 16, 12),
           (3.5e-4, 6, 24, 21), (4.0e-4, 10, 43, 39))
    for sig, pt, nonpool, pool in tbl:
        got = (sfst.runs_needed(sig, 2e-4, 7), sfst.runs_needed_ci(sig, 2e-4, 7),
               sfst.runs_needed_ci(sig, 2e-4, 7, df_extra=6))
        check(f"σ̂ {100*sig:.4f}%: 点推定 {pt} / 非プール {nonpool} / プール {pool}",
              got == (pt, nonpool, pool), str(got))
    check("N_base=6 非プールなら SW 13 / NE 11 (ロードマップ §5.2 の 17/23 は Phase A 前の σ̂)",
          (sfst.runs_needed_ci(2.66e-4, 2e-4, 6), sfst.runs_needed_ci(2.41e-4, 2e-4, 6)) == (13, 11))
    check("σ̂ ≥ c(∞) なら CI 版も None",
          sfst.runs_needed_ci(sfst.c_inf(2e-4, 7), 2e-4, 7) is None
          and sfst.runs_needed_ci(6e-4, 2e-4, 7, df_extra=6) is None)
    # N_base=None: σ̂·f_up(N−1) ≤ 0.02%·√N。N=6 は 2.089·0.0266=0.0556 > 0.0490、N=7 は 1.915·0.0266=0.0509 ≤ 0.0529
    check("N_base=None なら N=7 で届く", sfst.runs_needed_ci(2.66e-4, 2e-4, None) == 7,
          str(sfst.runs_needed_ci(2.66e-4, 2e-4, None)))
    # 進捗の物差し (計画書 §3.2): N=5 で σ̂_pass = 0.0214%、N=9 で 0.0272%
    for n_new, want in ((5, 0.0214), (7, 0.0247), (9, 0.0272), (12, 0.0300)):
        got = 100 * sfst.c_n(2e-4, n_new, 7) / sfst.f_up(n_new + 5)
        check(f"σ̂_pass(N={n_new}) = {want}%", abs(got - want) < 5e-5, f"{got:.4f}%")


# ---------------------------------------------------------------------------
# 4. 成分分解
# ---------------------------------------------------------------------------
def test_variance_components() -> None:
    print("\n[4] 成分分解 (二元配置・繰り返しなし)")

    # 加法モデルちょうど (e=0) → 残差 0、σ̂_e²=0、σ̂_a² = (MS_run)/S
    a = np.array([1.0, -2.0, 3.0, -1.0, -1.0])
    b = np.array([0.5, -0.5, 2.0, -1.0, -1.0, 1.0, 0.0, -0.5, -0.5])
    mu0 = 100.0
    x = mu0 + a[:, None] + b[None, :]
    vc = sfst.variance_components(x)
    check("μ", abs(vc.mu - mu0) < 1e-12, f"{vc.mu}")
    check("a_r を回収", np.allclose(list(vc.a_r.values()), a, atol=1e-12))
    check("b_s を回収", np.allclose(list(vc.b_s.values()), b, atol=1e-12))
    check("加法モデルちょうどなら残差 0", float(np.abs(vc.resid).max()) < 1e-12)
    check("σ̂_e² = 0", abs(vc.sigma_e2) < 1e-20)
    check("df", (vc.df_run, vc.df_section, vc.df_resid) == (4, 8, 32))
    check("σ̂_a² = MS_run/S (残差 0 のとき)",
          abs(vc.sigma_a2 - vc.ms_run / 9) < 1e-12)
    check("σ̂_a² の解析値", abs(vc.sigma_a2 - 9 * (a ** 2).sum() / 4 / 9) < 1e-12)

    # 平方和の分解が閉じていること
    tot = float(((x - x.mean()) ** 2).sum())
    ss = vc.ms_run * vc.df_run + vc.ms_section * vc.df_section + vc.ms_resid * vc.df_resid
    check("SS_total = SS_run + SS_sec + SS_resid", abs(ss - tot) < 1e-9 * max(tot, 1.0))

    # σ̂_a² < 0 をクリップしない
    rs = np.random.RandomState(20260908)
    x2 = 1.0 + rs.normal(0.0, 1.0, (6, 9))          # 走行効果ゼロ
    found_neg = False
    for seed in range(60):
        m = 1.0 + np.random.RandomState(seed).normal(0.0, 1.0, (6, 9))
        v = sfst.variance_components(m)
        if v.sigma_a2 < 0:
            found_neg = True
            check("σ̂_a² < 0 を 0 にクリップしない", v.sigma_a2 < 0, f"{v.sigma_a2:+.4f}")
            check("σ_a は nan (負の分散に std は無い)", math.isnan(v.sigma_a))
            check("run_effect_below_detection が立つ", v.run_effect_below_detection)
            check("as_dict は σ_a を None にする", v.as_dict()["sigma_a"] is None
                  and v.as_dict()["sigma_a2"] < 0)
            break
    check("走行効果ゼロなら σ̂_a² が負になる seed がある", found_neg)
    check("σ̂_e² は常に非負", sfst.variance_components(x2).sigma_e2 >= 0)

    # N<5 は estimable=False (出しはする)
    check("N=4 は estimable=False", not sfst.variance_components(x[:4]).estimable)
    check("N=5 は estimable=True", sfst.variance_components(x).estimable)

    # 入力チェック
    vc1 = sfst.variance_components(x[:1])
    check("1 走行は estimable=False + reason", not vc1.estimable
          and "2 走行 × 2 区間" in vc1.reason, vc1.reason)
    raises("nan は拒否", lambda: sfst.variance_components(
        np.where(np.arange(45).reshape(5, 9) == 3, np.nan, 1.0)), "nan")
    raises("1 次元は拒否", lambda: sfst.variance_components(np.zeros(9)), "2 次元")
    raises("ラベル数の不一致は拒否",
           lambda: sfst.variance_components(x, run_ids=["a"]), "ラベルの数")

    # matrix_from_runs (V7 がここでも効く)
    sids = list(SECTION_LENGTHS)
    good = [{s: 0.997 for s in sids} for _ in range(5)]
    m, rid, sid = sfst.matrix_from_runs(good, sids, [f"r{i}" for i in range(5)])
    check("matrix_from_runs の形", m.shape == (5, 9) and sid == tuple(sids))
    bad = [dict(good[0]) for _ in range(5)]
    bad[2].pop("sf_008")
    raises("1 走行でも区間が欠けたら拒否 (V7)",
           lambda: sfst.matrix_from_runs(bad, sids), "sf_008")
    bad2 = [dict(good[0]) for _ in range(5)]
    bad2[1]["sf_999"] = 0.99
    raises("余分な区間も拒否", lambda: sfst.matrix_from_runs(bad2, sids), "sf_999")
    bad3 = [dict(good[0]) for _ in range(5)]
    bad3[0]["sf_004"] = float("nan")
    raises("nan の区間も「欠け」として拒否",
           lambda: sfst.matrix_from_runs(bad3, sids), "sf_004")


def test_bottleneck() -> None:
    print("\n[5] 律速要因の判定")
    check("σ_a ≫ σ_e/√S_eff → runs",
          sfst.bottleneck(1e-3, 1e-4, 5.1) == "runs")
    check("σ_a ≪ σ_e/√S_eff → sections",
          sfst.bottleneck(1e-5, 1e-3, 5.1) == "sections")
    check("同オーダーなら balanced",
          sfst.bottleneck(1e-4 / math.sqrt(5.1), 1e-4, 5.1) == "balanced")
    check("σ_a が nan (σ̂_a²<0) は sections",
          sfst.bottleneck(float("nan"), 1e-4, 5.1) == "sections")
    check("S_eff が無ければ unknown", sfst.bottleneck(1e-4, 1e-4, 0.0) == "unknown")


# ---------------------------------------------------------------------------
# 6. 実効独立本数
# ---------------------------------------------------------------------------
def test_s_eff() -> None:
    print("\n[6] 実効独立本数 S_eff")

    w = np.array(list(SECTION_LENGTHS.values()), float)
    w = w / w.sum()
    se = sfst.s_eff(w)
    check("独立 = 区間数", abs(se.independent - 9.0) < 1e-12)
    check("重み補正 = 8.4 (設計の実測値)", abs(se.weighted - 8.4) < 0.05,
          f"{se.weighted:.3f}")
    check("等重みなら重み補正 = S",
          abs(sfst.s_eff(np.full(9, 1 / 9)).weighted - 9.0) < 1e-9)
    check("相関込み < 重み補正 < 独立",
          se.correlated < se.weighted < se.independent,
          f"{se.correlated:.2f} < {se.weighted:.2f} < {se.independent:.2f}")
    check("保守側 = min", abs(se.conservative - min(
        se.independent, se.weighted, se.rho_only, se.correlated)) < 1e-12)
    check("ρ₁ 既定は実測 0.320", abs(se.rho[0] - 0.320) < 1e-12)
    check("ρ_k = ρ₁ᵏ の幾何既定", se.source == "geometric"
          and abs(se.rho[1] - 0.320 ** 2) < 1e-15)

    # ρ=0 なら相関の補正は入らない
    se0 = sfst.s_eff(w, rho1=0.0)
    check("ρ=0 なら S_eff,ρ = S", abs(se0.rho_only - 9.0) < 1e-9)
    check("ρ=0 なら相関込み = 重み補正", abs(se0.correlated - se0.weighted) < 1e-9)
    # 正の相関は S_eff を下げる / 負の相関は上げる
    check("ρ>0 は S_eff を下げる", sfst.s_eff(w, rho1=0.6).rho_only < se.rho_only)
    check("ρ<0 は S_eff を上げる", sfst.s_eff(w, rho1=-0.3).rho_only > 9.0)

    # s_eff_rho の式そのもの
    rho = sfst.geometric_rho(0.320, 9)
    k = np.arange(1, 9)
    expect = 9.0 / (1.0 + 2.0 * float(((1 - k / 9) * rho).sum()))
    check("S_eff,ρ の式", abs(sfst.s_eff_rho(9, rho) - expect) < 1e-12,
          f"{expect:.3f} (= 9/{9/expect:.3f})")

    # 自己相関
    a = np.array([1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0])
    check("autocorr: 単調増加列の ρ₁ は正", sfst.autocorr(a)[0] > 0.5)
    alt = np.array([1.0, -1.0] * 6)
    check("autocorr: 交互列の ρ₁ は −1 近傍", abs(sfst.autocorr(alt)[0] + 1) < 0.1)
    check("autocorr: 3 点未満は空", sfst.autocorr([1.0, 2.0]).size == 0)

    # Newey-West が元実装と 1 ビットも違わないこと
    orig = _load_original_newey_west()
    rs = np.random.RandomState(4242)
    same = all(
        (lambda r: sfst.newey_west_neff(r, lag) == orig(r, lag))(
            rs.normal(0, 1, n) + 0.4 * np.arange(n))
        for n in (5, 12, 30, 100) for lag in (3, 10))
    check("newey_west_neff が plot_speed_scale_factor_map.py の実装と一致", same)
    check("Newey-West: 短い列はそのまま n", sfst.newey_west_neff(np.zeros(5), 10) == 5.0)

    # 区間レベルの系列を渡すと ρ_k が実測に差し替わる
    series = rs.normal(0, 1, 9)
    sem = sfst.s_eff(w, section_series=series)
    check("S=9 の系列では ρ₁ を測らない (バイアスが値と同じ大きさ)",
          sem.source == "geometric" and "S=9 < 20" in sem.note, sem.note)
    check("実測 ρ̂₁ は診断として残る", np.isfinite(sem.rho1_measured),
          f"{sem.rho1_measured:+.3f}")
    long_series = rs.normal(0, 1, 24)
    w24 = np.full(24, 1 / 24)
    check("S=24 なら実測に切り替わる",
          sfst.s_eff(w24, section_series=long_series).source == "measured")
    check("min_series_len を下げれば S=9 でも実測できる (明示的な選択)",
          sfst.s_eff(w, section_series=series, min_series_len=5).source == "measured")
    check("S=9 では Newey-West (max_lag 10) は縮退して S を返す",
          sem.newey_west == 9.0, f"{sem.newey_west:.1f}")
    check("ρ̂₁ のバイアス式 −(1+4ρ)/n", abs(sfst.rho1_bias(9) + (1 + 4 * 0.32) / 9) < 1e-15,
          f"n=9 で {sfst.rho1_bias(9):+.3f}")
    raises("長さが区間数と違う系列は拒否 (二元配置の残差 R·S を渡す事故を止める)",
           lambda: sfst.s_eff(w, section_series=rs.normal(0, 1, 90)),
           "区間レベルの系列")

    # バイアスが実在することを Monte Carlo で押さえる (「測れない」の根拠)
    hits = []
    for seed in range(500):
        r = np.random.RandomState(seed)
        a, prev = [], 0.0
        for _ in range(9):
            prev = 0.32 * prev + math.sqrt(1 - 0.32 ** 2) * r.normal()
            a.append(prev)
        hits.append(float(sfst.autocorr(np.array(a) - np.mean(a))[0]))
    med = float(np.median(hits))
    check("ρ=0.32 の AR(1) を 9 点で測ると中央値が 0.1 未満に潰れる", med < 0.10,
          f"中央値 {med:+.3f} (理論 0.320{sfst.rho1_bias(9):+.3f} = "
          f"{0.320+sfst.rho1_bias(9):+.3f}), 正に出る割合 "
          f"{100*np.mean([h > 0 for h in hits]):.0f}%")

    # フォールバック SE
    xs = np.array([0.997420, 0.997304, 0.997679, 0.996267, 0.996626,
                   0.997047, 0.997623, 0.996872, 0.995812])       # V1 run1 の区間別
    fb = sfst.fallback_sigma_run(xs, w, se.conservative)
    check("フォールバック SE は 0.02〜0.1% のオーダー", 2e-4 < fb < 1e-3,
          f"{100*fb:.4f}%")
    check("S_eff が大きいほど小さい",
          sfst.fallback_sigma_run(xs, w, 9.0) < fb)
    check("1 区間では nan", math.isnan(sfst.fallback_sigma_run([1.0], [1.0], 5.0)))


def _load_original_newey_west():
    """`plot_speed_scale_factor_map.py` から関数定義だけ抜いて exec する。

    モジュール全体を import すると plotly / ROS が要るので、AST で 1 関数だけ取る。
    """
    src = (Path(__file__).resolve().parent.parent / "analyze_speed_scale_place_dependency"
           / "plot_speed_scale_factor_map.py").read_text(encoding="utf-8")
    tree = ast.parse(src)
    fn = next(n for n in tree.body
              if isinstance(n, ast.FunctionDef) and n.name == "newey_west_neff")
    ns: dict = {"np": np}
    exec(compile(ast.Module(body=[fn], type_ignores=[]), "<orig>", "exec"), ns)
    return ns["newey_west_neff"]


# ---------------------------------------------------------------------------
# V0 — 合成データで S1 → S2 → S3
# ---------------------------------------------------------------------------
V0_X_TRUE = 0.9970000
V0_SIGMA_A = 3.0e-4          # 走行オフセット (0.030%)
V0_SIGMA_E = 1.5e-4          # 測定ノイズ    (0.015%)
V0_B_SCALE = 5.0e-4          # 場所効果の大きさ (0.050%)


def v0_sectionset() -> sfsec.SectionSet:
    """確定 9 区間と同じ長さの区間を x 軸上に 60 m の隙間を空けて一列に並べる。

    投影は最近傍なので、区間から外れた pose は横距離が大きくなり横ゲート 8 m で
    落ちる → 隣の区間に混ざらない。頂点は 5 m 刻み (実 sections.yaml と同程度)。
    """
    secs, x0 = [], 0.0
    for sid, L in SECTION_LENGTHS.items():
        n = int(round(L / 5.0)) + 1
        P = np.array([[x0 + 5.0 * i, 0.0, 4.0] for i in range(n)])
        secs.append(sfsec.Section(section_id=sid, lanelet_ids=["1"], heading_rad=0.0,
                                  length_m=L, polyline=P, arc=sfsec.polyline_arc(P)))
        x0 += L + 60.0
    doc = {"meta": {"aggregation": dict(sfsec.DEFAULT_AGGREGATION),
                    "map_sha256": "0" * 64, "n_sections": len(secs)},
           "sections": []}
    return sfsec.SectionSet(sections=secs, doc=doc)


def v0_signals(ss: sfsec.SectionSet, ratios: dict[str, float],
               v_pose: float = 10.0, pose_hz: float = 10.0,
               vel_hz: float = 100.0, imu_hz: float = 200.0) -> sfobs.RunSignals:
    """既知の区間別 SF を注入した pose + velocity。

    pose は x 軸上を等速 `v_pose` で走る。車輪速は区間 s の中では
    `v_pose / ratios[s]` に固定するので、その区間の観測量 x̂ = D_pose/∫v dt は
    **厳密に `ratios[s]`** になる。車輪速の段差は区間の外 (隙間の中央) に置くので
    台形則の平滑化が窓の中に入らない。
    """
    spans = {s.section_id: (float(s.polyline[0, 0]), float(s.polyline[-1, 0]))
             for s in ss}
    x_end = max(b for _, b in spans.values())
    x_start, x_stop = -60.0, x_end + 60.0
    dur = (x_stop - x_start) / v_pose

    n_p = int(round(dur * pose_hz)) + 1
    tp = T0 + (np.arange(n_p) * (1e9 / pose_hz)).astype(np.int64)
    xs = x_start + v_pose * np.arange(n_p) / pose_hz
    xy = np.column_stack([xs, np.zeros(n_p)])

    n_v = int(round(dur * vel_hz)) + 1
    tv = T0 + (np.arange(n_v) * (1e9 / vel_hz)).astype(np.int64)
    xv = x_start + v_pose * np.arange(n_v) / vel_hz
    # 隙間の中央 (区間端から 30 m) で段差を作る。窓 [eps, L−eps] には掛からない。
    ratio_at = np.full(n_v, V0_X_TRUE)
    for sid, (a, b) in spans.items():
        ratio_at[(xv >= a - 30.0) & (xv <= b + 30.0)] = ratios[sid]
    vv = v_pose / ratio_at

    n_i = int(round(dur * imu_hz)) + 1
    ti = T0 + (np.arange(n_i) * (1e9 / imu_hz)).astype(np.int64)
    return sfobs.RunSignals(
        t_pose_ns=tp, xy=xy, z=np.full(n_p, 4.0), yaw=np.zeros(n_p),
        pitch=np.zeros(n_p), t_vel_ns=tv, v_wheel=vv,
        t_imu_ns=ti, wz=np.zeros(n_i),
        t_ndt_ns=tp, ndt_long=np.full(n_p, 0.05), ndt_lat=np.full(n_p, -0.02),
        env_id=np.zeros(n_p, np.int32))


def v0_place_effect(ss: sfsec.SectionSet) -> dict[str, float]:
    """時間不変な場所効果 b_s。**長さ重みで中心化** してある。

    中心化しないと Σw_s b_s が x̂_run にオフセットとして残り、「既知 SF を回収」が
    ε_map 込みの回収になってしまう (設計 §4.1 補足④が「差分で消える」と言っている
    のはまさにこの項)。V0 は測定チェーンの検証なので、ここでは 0 にしておく。
    """
    w = ss.weights()
    ids = list(ss.ids)
    # ε_map は空間的に滑らかな場なので、b_s も **正の自己相関** を持つ AR(1)
    # (ρ=0.32、実測の空間自己相関と同じ) で作る。振動する系列にすると ρ₁ が負に
    # なり、S_eff,ρ が S を超えて S_eff の検証が意味を失う。
    rs = np.random.RandomState(31337)
    raw, prev = {}, 0.0
    for sid in ids:
        prev = 0.32 * prev + math.sqrt(1 - 0.32 ** 2) * rs.normal()
        raw[sid] = V0_B_SCALE * prev
    off = sum(w[s] * raw[s] for s in ids)
    return {s: raw[s] - off for s in ids}


def v0_run(tmp: Path, ss: sfsec.SectionSet, run_id: str,
           ratios: dict[str, float]) -> tuple[Path, dict]:
    """S1: 合成 RunSignals → 実物の `compute_run` → passes.csv。"""
    sig = v0_signals(ss, ratios)
    obs = sfobs.compute_run(ss, sig, run_id=run_id)
    path = tmp / f"{run_id}.passes.csv"
    s1.write_passes_csv(path, [o.row() for o in obs])
    return path, {o.section_id: o for o in obs}


def test_v0(tmp: Path) -> None:
    print("\n[V0] 合成データで S1 → S2 → S3 (N=10, S=9)")
    ss = v0_sectionset()
    w = ss.weights()
    ids = list(ss.ids)
    b = v0_place_effect(ss)
    check("場所効果は長さ重みで中心化されている",
          abs(sum(w[s] * b[s] for s in ids)) < 1e-18)

    rs = np.random.RandomState(20260908)
    n_runs = 10
    a_true = rs.normal(0.0, V0_SIGMA_A, n_runs)
    e_true = rs.normal(0.0, V0_SIGMA_E, (n_runs, 9))

    injected, x_hat_by_run, run_ids = [], [], []
    worst_recovery = 0.0
    for r in range(n_runs):
        ratios = {s: V0_X_TRUE + b[s] + a_true[r] + e_true[r, j]
                  for j, s in enumerate(ids)}
        rid = f"v0_{r:02d}"
        path, _ = v0_run(tmp, ss, rid, ratios)

        # S2 — 実物の Stage 2 を通す
        tbl = sfagg2.load_passes(path, run_id=rid)
        sfagg2.check_against_sections(tbl, ss)
        p2 = sfagg2.p2_verdict(tbl, ss.aggregation)
        if r == 0:
            check("P2 に全区間が通る (合成が現実的な範囲にある)", bool(p2),
                  "" if p2 else f"落ちた: {p2.gate_histogram()}")
        rv = sfagg2.run_value(tbl, ss)
        sfagg2.assert_full_coverage(rv.sections_used, ss)

        # V0 ①: 注入した区間別 SF を 1e-5 で回収しているか
        for s in ids:
            worst_recovery = max(worst_recovery,
                                 abs(rv.x_hat_by_section[s] - ratios[s]))
        injected.append(ratios)
        x_hat_by_run.append(rv.x_hat_by_section)
        run_ids.append(rid)

    check("① 区間別 x̂ が注入値を 1e-5 で回収 (S1→S2 の測定チェーン)",
          worst_recovery < 1e-5, f"最悪 {worst_recovery:.2e}")

    # V0 ①b: ノイズを切ると x̂_run が既知 SF そのもの
    ratios0 = {s: V0_X_TRUE + b[s] for s in ids}
    p0, _ = v0_run(tmp, ss, "v0_noiseless", ratios0)
    rv0 = sfagg2.run_value(sfagg2.load_passes(p0, run_id="v0_noiseless"), ss)
    check("①b ノイズ 0 なら x̂_run = 既知 SF (場所効果は重み平均で消える)",
          abs(rv0.x_hat_run - V0_X_TRUE) < 1e-5,
          f"{rv0.x_hat_run:.9f} vs {V0_X_TRUE} (差 {rv0.x_hat_run - V0_X_TRUE:+.2e})")

    # S3 — 統計
    mat, rids, sids = sfst.matrix_from_runs(x_hat_by_run, ids, run_ids)
    vc = sfst.variance_components(mat, rids, sids)
    check("V7: 全走行が同じ 9 区間", sfagg2.symmetric_difference(
        [list(d) for d in x_hat_by_run]) == [])

    ra = 100.0 * (vc.sigma_a / V0_SIGMA_A - 1.0)
    re = 100.0 * (vc.sigma_e / V0_SIGMA_E - 1.0)
    check("② σ_a を ±30% で回収", abs(ra) <= 30.0,
          f"真値 {100*V0_SIGMA_A:.4f}% → 推定 {100*vc.sigma_a:.4f}% ({ra:+.1f}%)")
    check("② σ_e を ±30% で回収", abs(re) <= 30.0,
          f"真値 {100*V0_SIGMA_E:.4f}% → 推定 {100*vc.sigma_e:.4f}% ({re:+.1f}%)")

    # 場所効果 b_s も回収できる (診断としての価値がここにある)
    b_err = max(abs(vc.b_s[s] - b[s]) for s in ids)
    check("③ 場所効果 b_s を σ_e 相当の精度で回収", b_err < 2.0 * V0_SIGMA_E,
          f"最大誤差 {100*b_err:.4f}% (σ_e = {100*V0_SIGMA_E:.4f}%)")
    a_err = max(abs(vc.a_r[r] - (a_true[i] - a_true.mean()))
                for i, r in enumerate(rids))
    check("③ 走行オフセット a_r を回収 (中心化された形で)", a_err < 2.0 * V0_SIGMA_E,
          f"最大誤差 {100*a_err:.4f}%")

    # σ_run の一次推定: 理論値 √(σ_a² + σ_e²·Σw²) と CI で整合するか
    xr = [sfst.weighted_mean([d[s] for s in ids], [w[s] for s in ids])
          for d in x_hat_by_run]
    sr = sfst.sigma_run(xr)
    sw2 = float(sum(w[s] ** 2 for s in ids))
    theory = math.sqrt(V0_SIGMA_A ** 2 + V0_SIGMA_E ** 2 * sw2)
    check("④ σ̂_run の 90% CI が理論値 √(σ_a²+σ_e²Σw²) を含む",
          sr.ci_lo <= theory <= sr.ci_hi,
          f"理論 {100*theory:.4f}%  σ̂ {100*sr.sigma_run_raw:.4f}% "
          f"CI [{100*sr.ci_lo:.4f}%, {100*sr.ci_hi:.4f}%]")
    check("④ 走行数 10 なので推定可能", sr.estimable and sr.n == 10)
    check("④b 既定 floor 0.001% は σ_a 0.030% の合成でも効かない",
          not sr.floored and sr.sigma_run == sr.sigma_run_raw,
          f"σ̂ {100*sr.sigma_run_raw:.4f}% がそのまま通る")
    check("④b 旧既定 0.05% ならここでも張り付いていた",
          sfst.sigma_run(xr, floor=5e-4).floored,
          f"σ̂ {100*sr.sigma_run_raw:.4f}% → 0.0500%")

    # x̄ の回収 (これは σ_a/√N の精度でしか合わない — 1e-5 を要求しない)
    dx = sr.x_bar - V0_X_TRUE
    check("⑤ x̄ の既知 SF からのずれが σ_a/√N の 2 倍以内",
          abs(dx) < 2.0 * V0_SIGMA_A / math.sqrt(10),
          f"{dx:+.2e} (σ_a/√N = {V0_SIGMA_A/math.sqrt(10):.2e})")

    # S_eff と律速判定
    se = sfst.s_eff([w[s] for s in ids], section_series=vc.section_series())
    check("⑥a S=9 では ρ₁ を測らず既定 0.320 を使う", se.source == "geometric"
          and abs(se.rho[0] - 0.320) < 1e-12, se.note)
    check("⑥a 実測 ρ̂₁ は診断として併記される", np.isfinite(se.rho1_measured),
          f"実測 ρ̂₁ = {se.rho1_measured:+.3f} / 注入 +0.320 / "
          f"理論バイアス {sfst.rho1_bias(9):+.3f} → 期待値 "
          f"{0.320 + sfst.rho1_bias(9):+.3f}")
    check("⑥b 相関込み < 重み補正 (正の空間相関は S_eff を下げる)",
          se.correlated < se.weighted, f"{se.correlated:.2f} < {se.weighted:.2f}")
    check("⑥ S_eff: 独立 9.0 / 重み補正 8.4 / 相関込みを並記できる",
          abs(se.independent - 9.0) < 1e-9 and abs(se.weighted - 8.4) < 0.05,
          f"独立 {se.independent:.1f} / 重み {se.weighted:.2f} / "
          f"相関込み {se.correlated:.2f} / NW {se.newey_west:.2f} "
          f"→ 保守 {se.conservative:.2f}")
    bn = sfst.bottleneck(vc.sigma_a, vc.sigma_e, se.conservative)
    check("⑦ 律速は runs (σ_a 0.030% ≫ σ_e/√S_eff)", bn == "runs",
          f"{bn}: σ_a {100*vc.sigma_a:.4f}% vs "
          f"σ_e/√S_eff {100*vc.sigma_e/math.sqrt(se.conservative):.4f}%")

    # 逆向き: 測定ノイズを大きくすると sections 律速に振れること
    vc2 = sfst.variance_components(
        V0_X_TRUE + np.array([b[s] for s in ids])[None, :]
        + np.random.RandomState(7).normal(0, 2e-3, (10, 9)))
    bn2 = sfst.bottleneck(vc2.sigma_a, vc2.sigma_e, se.conservative)
    check("⑦b 走行オフセットを消すと sections 律速に振れる", bn2 == "sections", bn2)


def test_v0_seed_robustness() -> None:
    """V0 ② が seed 選びに依存していないことを Monte Carlo で示す。

    測定チェーン (S1→S2) は seed に依らず厳密 (V0 ① が 1e-5) なので、ここは
    成分分解の統計性能だけをモデルから直接引いて見る。
    """
    print("\n[V0b] 成分分解の回収率 (400 seed の Monte Carlo)")
    n_runs, n_sec, trials = 10, 9, 400
    ok_a = ok_e = 0
    ra_list, re_list = [], []
    for seed in range(trials):
        rs = np.random.RandomState(1000 + seed)
        a = rs.normal(0, V0_SIGMA_A, n_runs)
        e = rs.normal(0, V0_SIGMA_E, (n_runs, n_sec))
        m = V0_X_TRUE + a[:, None] + e
        vc = sfst.variance_components(m)
        ra_list.append(vc.sigma_a / V0_SIGMA_A - 1.0)
        re_list.append(vc.sigma_e / V0_SIGMA_E - 1.0)
        ok_a += abs(ra_list[-1]) <= 0.30
        ok_e += abs(re_list[-1]) <= 0.30
    pa, pe = 100.0 * ok_a / trials, 100.0 * ok_e / trials

    # ±30% を 90% 以上の確率で満たすのに要る走行数
    need = None
    for n in (10, 12, 14, 16, 18, 20, 24, 30):
        hit = 0
        for seed in range(trials):
            r = np.random.RandomState(50_000 + 100 * n + seed)
            m = (V0_X_TRUE + r.normal(0, V0_SIGMA_A, n)[:, None]
                 + r.normal(0, V0_SIGMA_E, (n, n_sec)))
            v = sfst.variance_components(m)
            hit += abs(v.sigma_a / V0_SIGMA_A - 1.0) <= 0.30
        rate = 100.0 * hit / trials
        print(f"      N={n:3d} → σ_a を ±30% で回収できた割合 {rate:5.1f}%")
        if need is None and rate >= 90.0:
            need = n
    check("N を増やせば ±30% の回収率が 90% に届く", need is not None,
          f"N≥{need}" if need else "N=30 でも届かない")
    check("σ_e の ±30% 回収率が 100%", pe >= 99.9,
          f"{pe:.1f}%  (中央値の偏り {100*float(np.median(re_list)):+.1f}%)")
    check("σ_a の ±30% 回収率が 70% 以上 (N=10 の自由度 9 の限界)", pa >= 70.0,
          f"{pa:.1f}%  (中央値の偏り {100*float(np.median(ra_list)):+.1f}%)")
    print(f"      → σ_a を ±30% で回収するのに N=10 では {pa:.0f}% しか届かない。"
          f"運用で N が増えれば締まる")


# ---------------------------------------------------------------------------
# 7. 実測値との突合 (V1 の 2 走行)
# ---------------------------------------------------------------------------
def test_real_two_runs() -> None:
    print("\n[7] 実測 2 走行 (V1) との突合")
    ids = list(SECTION_LENGTHS)
    w = np.array([SECTION_LENGTHS[s] for s in ids], float)
    w = w / w.sum()
    run1 = {"sf_001": 0.997420, "sf_003": 0.997304, "sf_004": 0.997679,
            "sf_006": 0.996267, "sf_008": 0.996626, "sf_009": 0.997047,
            "sf_010": 0.997623, "sf_011": 0.996872, "sf_012": 0.995812}
    run2 = {"sf_001": 0.997149, "sf_003": 0.997171, "sf_004": 0.997238,
            "sf_006": 0.996301, "sf_008": 0.996030, "sf_009": 0.997019,
            "sf_010": 0.997170, "sf_011": 0.996910, "sf_012": 0.995748}

    x1 = sfst.weighted_mean([run1[s] for s in ids], w)
    x2 = sfst.weighted_mean([run2[s] for s in ids], w)
    check("x̂_run が V1 の実測と一致 (run1 0.997044 / run2 0.996818)",
          abs(x1 - 0.997044) < 1e-6 and abs(x2 - 0.996818) < 1e-6,
          f"{x1:.6f} / {x2:.6f}")

    sr = sfst.sigma_run([x1, x2])
    check("N=2 は推定不能 (設計どおり判定しない)", not sr.estimable)
    check("走行間差 std は 0.016% (=0.0226%/√2)",
          abs(100 * sr.sigma_run_raw - 0.0160) < 0.001,
          f"{100*sr.sigma_run_raw:.4f}%")

    # 走行内の区間間 SE 0.0197% / 0.0176% (実装 #6 の結果 ②)
    se1 = sfst.weighted_se([run1[s] for s in ids], w)
    se2 = sfst.weighted_se([run2[s] for s in ids], w)
    check("走行内の区間間 加重SE が実装 #6 の実測と一致",
          abs(100 * se1 - 0.0197) < 0.0005 and abs(100 * se2 - 0.0176) < 0.0005,
          f"{100*se1:.4f}% / {100*se2:.4f}%")

    # 走行間差 Δx̂_s の加重SE 0.0072%
    d = [run1[s] - run2[s] for s in ids]
    sed = sfst.weighted_se(d, w)
    check("走行間差 Δx̂_s の加重SE が 0.0072%", abs(100 * sed - 0.0072) < 0.0005,
          f"{100*sed:.4f}%")
    check("走行内ばらつきは走行間差の 2.5 倍以上 (時間不変な b_s の証拠)",
          se1 / sed > 2.5, f"{se1/sed:.1f} 倍")

    # N=2 のフォールバック
    se = sfst.s_eff(w)
    fb = sfst.fallback_sigma_run([run1[s] for s in ids], w, se.conservative)
    srb = sfst.sigma_run([x1, x2], fallback=fb)
    check("N=2 でフォールバック SE を渡しても estimable は偽",
          not srb.estimable and abs(srb.sigma_run - fb) < 1e-18,
          f"代用 SE {100*fb:.4f}%")
    check("代用 SE は走行間差の SE より大きい (過大側に外す)", fb > sed,
          f"{100*fb:.4f}% > {100*sed:.4f}%")

    # 2 走行でも成分分解の形は出る (estimable=False)
    mat, rids, sids = sfst.matrix_from_runs([run1, run2], ids, ["run1", "run2"])
    vc = sfst.variance_components(mat, rids, sids)
    check("N=2 の成分分解は estimable=False", not vc.estimable and "N=2" in vc.reason,
          vc.reason)
    check("N=2 でも b_s は出る (場所効果の目視用)", len(vc.b_s) == 9)
    check("b_s の広がりが 0.05% 台 (実測の区間間ばらつき)",
          0.0002 < float(np.std(list(vc.b_s.values()))) < 0.0010,
          f"{100*float(np.std(list(vc.b_s.values()))):.4f}%")


# ---------------------------------------------------------------------------
def main() -> int:
    tmp = Path(tempfile.mkdtemp(prefix="sfagg_stats_"))
    try:
        test_quantiles()
        test_sigma_run()
        test_sigma_eff()
        test_phase_b()
        test_variance_components()
        test_bottleneck()
        test_s_eff()
        test_v0(tmp)
        test_v0_seed_robustness()
        test_real_two_runs()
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
