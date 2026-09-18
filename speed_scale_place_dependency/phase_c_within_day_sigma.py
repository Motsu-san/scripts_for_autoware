#!/usr/bin/env python3
"""Phase C 実施記録 §10.3-7: 日内 σ_run の想定（計画 0.040%）を 5 日の実測で見直し、必要 N を引き直す。

計画 §0.6 / Phase B §7 の「日内 σ_run ≈ 0.040%（SW 0.0395 / NE 0.0410%）」は 3 日（07-23 / 27 / 28）の
一元配置の残差で、雨中 5 本を含む。5 日（07-21 / 23 / 27 / 28 / 30）・δ 修正後（C-ex §10）の値で、
  A  日ごとの n / x̄ / 日内 sd と 90% CI、07-23 との分散比 F（臨界 95%）
  B  日内 σ_w（一元配置の残差。日効果を除いた走行間ばらつき）— 5 日 / 判定 4 日、90% CI、
     Bartlett の等分散検定（「1 つの日内 σ_run」と呼べるか）、最悪日の sd
  C  必要 N の再試算 — 計画 §0.6 と同じ表（N_base 7 / 10 / 14 / 21 × σ̂ の候補）。
     σ̂ の候補は 旧前提 0.040% / σ_w 点推定 / σ_w の CI 上限 / 最悪日 sd。N は runs_needed_ci(プール、df_extra=N_base−1)
  D  同一日で判定を完結させる設計の成立条件 — 1 日に取れる合格本数 N ごとに、点推定で通る σ̂ の上限 c(N) と
     CI で通る上限 σ_pass(N) = c(N)/f_up(N_base+N−2)。実測 σ_w との比（何倍縮めれば通るか）。
     N_base → ∞ でも通るかも併記（N_base のレバーの上限）
を、群 × 列（SW: x_hat_run / NE: x_hat_run, x_hat_run_latcorr）× 部分集合（全走行 = sf_sigma_run.py の土俵 /
乾のみ = 計画 §2.4 の既定方針）で出す。

入力は `runs_{sw,ne}53_{pa,pb}/*.run.json`（P2 合格のみ）と passes.csv（走行中央時刻）、気象庁 CSV。
bag は読まない。ベースライン json も run.json も書かない。判定群を書き換える提案はしない（N_base は 7 が現行。
表 C の他の N_base は計画 §0.6 と同じ感度の試算）。

使い方:  python3 phase_c_within_day_sigma.py [--csv ~/Downloads/data.csv] [--wet-policy default|strict]
                                            [--json phase_c_within_day_sigma_YYYYMMDD.json]
"""
import argparse
import datetime as dt
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sfagg import stats as sfst                                   # noqa: E402
import phase_c_nbase_recheck as nbr                              # noqa: E402
import phase_c_weather_join as wj                                # noqa: E402

TARGET = 2e-4          # σ_eff の目標 0.02%
CI = 0.90
F_LEVEL = 0.95
N_BASE_CUR = 7
N_BASE_GRID = (7, 10, 14, 21)
N_PER_DAY_GRID = (5, 7, 8, 10, 12, 15, 20, 30)
PLAN_SIGMA = {"sw": 0.0395e-2, "ne": 0.0410e-2}      # 計画 §0.6 の前提（Phase B §7）
BASE_DAY = "0723"
COLUMNS = nbr.COLUMNS
DAY_LABEL = {"0721": "07-21", "0723": "07-23", "0727": "07-27", "0728": "07-28", "0730": "07-30"}


def pct(v, nd=4):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "—"
    return f"{v * 100:.{nd}f}%"


def fnum(v, nd=2):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "—"
    return f"{v:.{nd}f}"


def j(v):
    """JSON 用: nan/inf は None。"""
    if isinstance(v, float) and not math.isfinite(v):
        return None
    return v


# ---------------------------------------------------------------------------
# 表 A / B: 日内 sd と一元配置の残差
# ---------------------------------------------------------------------------
def by_day(rows, col):
    out = {}
    for r in rows:
        x = r["x"].get(col)
        if x is None or not math.isfinite(float(x)):
            continue
        out.setdefault(r["day"], []).append(float(x))
    return {d: np.array(v) for d, v in sorted(out.items())}


def within_day_sigma(groups):
    """一元配置の残差 σ_w = √(Σ(n_i−1)s_i² / Σ(n_i−1))。n_i ≥ 2 の日だけ。"""
    ss = sum((len(v) - 1) * v.var(ddof=1) for v in groups.values() if len(v) >= 2)
    df = sum(len(v) - 1 for v in groups.values() if len(v) >= 2)
    if df < 1:
        return float("nan"), 0, (float("nan"), float("nan"))
    s = math.sqrt(ss / df)
    return s, df, sfst.sigma_ci(s, df, CI)


def bartlett(groups):
    """Bartlett の等分散検定。戻り: (T, df, p)。n_i ≥ 2 の日だけ使う。"""
    vs = [v for v in groups.values() if len(v) >= 2]
    k = len(vs)
    if k < 2:
        return float("nan"), 0, float("nan")
    n = sum(len(v) for v in vs)
    sp2 = sum((len(v) - 1) * v.var(ddof=1) for v in vs) / (n - k)
    num = (n - k) * math.log(sp2) - sum((len(v) - 1) * math.log(v.var(ddof=1)) for v in vs)
    den = 1.0 + (sum(1.0 / (len(v) - 1) for v in vs) - 1.0 / (n - k)) / (3.0 * (k - 1))
    t = num / den
    return t, k - 1, 1.0 - sfst.chi2_cdf(t, k - 1)


def anova_between(groups):
    """一元配置: 日平均の sd と F（日間 / 日内）。"""
    vs = [v for v in groups.values() if len(v) >= 2]
    k = len(vs)
    n = sum(len(v) for v in vs)
    grand = np.concatenate(vs).mean()
    ms_b = sum(len(v) * (v.mean() - grand) ** 2 for v in vs) / (k - 1)
    ms_w = sum((len(v) - 1) * v.var(ddof=1) for v in vs) / (n - k)
    return math.sqrt(ms_b / (n / k)) if ms_b > 0 else 0.0, ms_b / ms_w, k - 1, n - k


def table_ab(tag, groups):
    base = groups.get(BASE_DAY)
    s_base2 = base.var(ddof=1) if base is not None and len(base) >= 2 else float("nan")
    print(f"\n### 表 A — {tag}: 日ごとの日内 sd（90% CI）と 07-23 との分散比")
    print("| 日 | n | x̄ | 日内 sd | sd 90% CI | F = sd²/sd²(07-23)（臨界） |")
    print("|---|---|---|---|---|---|")
    rows = {}
    for d, v in groups.items():
        n = len(v)
        sd = float(v.std(ddof=1)) if n >= 2 else float("nan")
        lo, hi = sfst.sigma_ci(sd, n - 1, CI) if n >= 2 else (float("nan"), float("nan"))
        f = sd ** 2 / s_base2 if (n >= 2 and math.isfinite(s_base2)) else float("nan")
        fc = sfst.f_ppf(F_LEVEL, n - 1, len(base) - 1) if (n >= 2 and base is not None) else float("nan")
        flag = " 破れ" if (math.isfinite(f) and f > fc) else ""
        print(f"| {DAY_LABEL.get(d, d)} | {n} | {v.mean():.6f} | **{pct(sd)}** | [{pct(lo)}, {pct(hi)}] | "
              f"{fnum(f)}（{fnum(fc)}）{flag} |")
        rows[d] = dict(n=n, mean=float(v.mean()), sd=j(sd), sd_ci=[j(lo), j(hi)], f_vs_base=j(f), f_crit=j(fc))

    sw5, df5, ci5 = within_day_sigma(groups)
    judged = {d: v for d, v in groups.items() if d != BASE_DAY}
    sw4, df4, ci4 = within_day_sigma(judged)
    t, dfb, p = bartlett(groups)
    sd_between, f_anova, df1, df2 = anova_between(groups)
    f_anova_crit = sfst.f_ppf(F_LEVEL, df1, df2)
    worst_day = max((d for d in groups if len(groups[d]) >= 3), key=lambda d: groups[d].std(ddof=1))
    worst = float(groups[worst_day].std(ddof=1))
    pooled_judged = np.concatenate(list(judged.values()))
    s_judged = float(pooled_judged.std(ddof=1))         # 日効果込み（sf_sigma_run.py の s_cur に相当）
    f_judged = s_judged ** 2 / s_base2 if math.isfinite(s_base2) else float("nan")
    f_judged_crit = sfst.f_ppf(F_LEVEL, len(pooled_judged) - 1, len(base) - 1) if base is not None else float("nan")
    print(f"\n### 表 B — {tag}: 日内 σ_w（一元配置の残差）")
    print("| 量 | 値 |")
    print("|---|---|")
    print(f"| σ_w 5 日（df {df5}） | **{pct(sw5)}** [{pct(ci5[0])}, {pct(ci5[1])}] |")
    print(f"| σ_w 判定 4 日（07-23 除く、df {df4}。`sf_sigma_run.py` の within_day_std） | {pct(sw4)} [{pct(ci4[0])}, {pct(ci4[1])}] |")
    print(f"| 最悪日の sd（n ≥ 3） | {DAY_LABEL.get(worst_day)} {pct(worst)} |")
    print(f"| 判定 4 日を 1 群にした sd（日効果込み。`sf_sigma_run.py` の s_cur） / F 対 07-23（臨界） | "
          f"{pct(s_judged)}（N {len(pooled_judged)}） / {fnum(f_judged)}（{fnum(f_judged_crit)}）"
          f"{' 破れ' if f_judged > f_judged_crit else ''} |")
    print(f"| Bartlett（日内分散は 5 日で等しいか） | T {fnum(t)} / df {dfb} / p **{fnum(p, 3)}** |")
    print(f"| 日平均の sd（一元配置） / F 日間/日内（臨界） | {pct(sd_between)} / {fnum(f_anova)}（{fnum(f_anova_crit)}） |")
    print(f"| 計画 §0.6 の前提 | {pct(PLAN_SIGMA[tag.split()[0].lower()])} |")
    return dict(days=rows,
                sigma_w_5days=dict(value=j(sw5), df=df5, ci=[j(ci5[0]), j(ci5[1])]),
                sigma_w_judged4=dict(value=j(sw4), df=df4, ci=[j(ci4[0]), j(ci4[1])]),
                worst_day=dict(day=worst_day, sd=j(worst)),
                judged_single_group=dict(n=int(len(pooled_judged)), sd=j(s_judged), f_vs_base=j(f_judged), f_crit=j(f_judged_crit)),
                bartlett=dict(T=j(t), df=dfb, p=j(p)),
                between_day_sd=j(sd_between), anova_f=j(f_anova), anova_f_crit=j(f_anova_crit))


# ---------------------------------------------------------------------------
# 表 C: 必要 N（計画 §0.6 と同じ表）
# ---------------------------------------------------------------------------
def table_c(tag, grp, b):
    cands = [("旧前提", PLAN_SIGMA[grp]),
             ("σ_w 5 日", b["sigma_w_5days"]["value"]),
             ("σ_w CI 上限", b["sigma_w_5days"]["ci"][1]),
             ("最悪日 sd", b["worst_day"]["sd"])]
    print(f"\n### 表 C — {tag}: 必要 N（日内 σ_run で同一日に判定を完結させる設計、プール CI。計画 §0.6 と同じ式）")
    print("| N_base | c(∞) | " + " | ".join(f"{name} {pct(s)}" for name, s in cands) + " |")
    print("|---|---|" + "---|" * len(cands))
    out = {}
    for nb in N_BASE_GRID:
        cells, rec = [], {}
        for name, s in cands:
            if s is None or not math.isfinite(s):
                cells.append("—"); rec[name] = None; continue
            n_pt = sfst.runs_needed(s, TARGET, nb)
            n_ci = sfst.runs_needed_ci(s, TARGET, nb, df_extra=nb - 1, ci_level=CI)
            n_np = sfst.runs_needed_ci(s, TARGET, nb, ci_level=CI)
            out_of = "到達限界の外"
            cells.append(f"**{n_ci if n_ci is not None else out_of}** / {n_np if n_np is not None else out_of}"
                         f"（点 {n_pt if n_pt is not None else '—'}）")
            rec[name] = dict(sigma=s, runs_needed_ci_pooled=n_ci, runs_needed_ci_nonpooled=n_np, runs_needed_point=n_pt)
        mark = "（現行）" if nb == N_BASE_CUR else ""
        print(f"| **{nb}{mark}** | {pct(sfst.c_inf(TARGET, nb))} | " + " | ".join(cells) + " |")
        out[nb] = dict(c_inf=sfst.c_inf(TARGET, nb), **rec)
    print("（各セル: **プール CI**（df = N_base+N−2。完了条件の式、Phase B §7 の 36 / 45 と同じ）/ 非プール CI（df = N−1。計画 §0.6 の 40 / 49 と同じ）"
          "（点推定で通る最小 N）。「到達限界の外」は σ̂ ≥ c(∞) で N をいくら積んでも届かない）")
    return out


# ---------------------------------------------------------------------------
# 表 D: 同一日で判定を完結させる設計の成立条件
# ---------------------------------------------------------------------------
def table_d(tag, b, days_actual):
    sw = b["sigma_w_5days"]["value"]
    print(f"\n### 表 D — {tag}: 1 日に N 本取れたとき、通るために要る σ̂_run（N_base = {N_BASE_CUR}）")
    print("| N / 日 | c(N)（点推定で通る上限） | σ_pass(N) = c(N)/f_up（CI で通る上限） | σ_w との比 c(N)/σ_w | σ_pass/σ_w | N_base→∞ の σ_pass |")
    print("|---|---|---|---|---|---|")
    out = {}
    for n in N_PER_DAY_GRID:
        cn = sfst.c_n(TARGET, n, N_BASE_CUR)
        sp = cn / sfst.f_up(N_BASE_CUR + n - 2, CI)
        cn_inf = TARGET * math.sqrt(n)                      # N_base → ∞ での c(N)
        sp_inf = cn_inf / sfst.f_up(n - 1, CI)              # ベースライン側の df は持ち込めない（非プール）
        print(f"| {n} | {pct(cn)} | **{pct(sp)}** | {fnum(cn / sw)} | **{fnum(sp / sw)}** | {pct(sp_inf)} |")
        out[n] = dict(c_n=cn, sigma_pass=sp, ratio_point=cn / sw, ratio_ci=sp / sw, sigma_pass_nbase_inf=sp_inf)
    print("（比 < 1 なら実測の日内 σ_w で通る。N_base→∞ の列はベースライン誤差ゼロ・判定群だけの CI（df N−1）で、N_base を上げる手の上限）")

    print(f"\n各取得日の実測（n = その日の合格本数、sd = その日の日内 sd）を同じ物差しに当てる:")
    print("| 日 | n | 日内 sd | c(n) | σ_pass(n) | 点推定 | CI |")
    print("|---|---|---|---|---|---|---|")
    per_day = {}
    for d, rec in days_actual.items():
        n, sd = rec["n"], rec["sd"]
        if n < 2 or sd is None:
            continue
        cn = sfst.c_n(TARGET, n, N_BASE_CUR)
        sp = cn / sfst.f_up(N_BASE_CUR + n - 2, CI)
        print(f"| {DAY_LABEL.get(d, d)} | {n} | {pct(sd)} | {pct(cn)} | {pct(sp)} | {'✅' if sd <= cn else '❌'} | {'✅' if sd <= sp else '❌'} |")
        per_day[d] = dict(n=n, sd=sd, c_n=cn, sigma_pass=sp, point_ok=bool(sd <= cn), ci_ok=bool(sd <= sp))
    return dict(grid=out, per_day=per_day)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--csv", default=os.path.expanduser("~/Downloads/data.csv"))
    ap.add_argument("--wet-policy", choices=("default", "strict"), default="default")
    ap.add_argument("--json", default=None, help="結果を JSON に書く")
    args = ap.parse_args()
    os.chdir(os.path.dirname(os.path.abspath(__file__)))
    weather = wj.load_weather(args.csv)
    dry_set = ("乾",) if args.wet_policy == "strict" else ("乾", "要注意")

    result = dict(tool="phase_c_within_day_sigma.py", generated_at=dt.datetime.now().astimezone().isoformat(timespec="seconds"),
                  target=TARGET, ci_level=CI, f_level=F_LEVEL, n_base_current=N_BASE_CUR, wet_policy=args.wet_policy,
                  plan_sigma=PLAN_SIGMA, groups={})
    print(f"# 日内 σ_run の見直しと必要 N の再試算（目標 {pct(TARGET, 2)}、CI {int(CI * 100)}%、"
          f"雨中判定 --wet-policy {args.wet_policy}）")
    for grp in ("sw", "ne"):
        rows = nbr.load_group(grp)
        nbr.attach_weather(rows, weather, dry_set)
        wet = sorted(r["run"] for r in rows if not r["dry"])
        print(f"\n\n## {grp.upper()}: P2 合格 {len(rows)} 本（07-23 の 7 本を含む）、雨中・ウェット {len(wet)} 本 {wet}")
        result["groups"][grp] = dict(n_accepted=len(rows), wet_runs=wet, cases={})
        for col in COLUMNS[grp]:
            for subset, sel in (("全走行", rows), ("乾のみ", [r for r in rows if r["dry"]])):
                tag = f"{grp.upper()} {col} {subset}"
                groups = by_day(sel, col)
                b = table_ab(tag, groups)
                c = table_c(tag, grp, b)
                d = table_d(tag, b, b["days"])
                result["groups"][grp]["cases"][f"{col}/{subset}"] = dict(column=col, subset=subset, **b, runs_needed=c, single_day=d)
    if args.json:
        with open(args.json, "w") as f:
            json.dump(result, f, ensure_ascii=False, indent=1, default=j)
        print(f"\nJSON → {args.json}")


if __name__ == "__main__":
    main()
