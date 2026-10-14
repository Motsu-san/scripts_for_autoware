"""sfagg.stats — σ_run の統計処理 (実装 #8)。

設計: speed_scale_estimator_offline_aggregation.md §「σ_run の統計処理」

Stage 3 (`sf_decide.py`, #9) が判定に使う数値を **判定ロジックから切り離して**
置く層。台帳も policy も読まない — 入るのは `x̂_run` の配列と `x̂_{r,s}` の行列、
出るのは σ̂_run / CI / σ_eff / 成分分解 / S_eff だけ。

ROS も pandas も scipy も import しない。**scipy を使わない**のは設計の指示で、
理由はこの環境の scipy 1.8.0 が numpy 1.26.4 と非互換警告を出すため。χ² の分位は
Wilson–Hilferty で初期値を作り、正則化不完全ガンマ関数で Newton 補正して出す
(WH 単体だと N=3 = df 2 の下側で 23% ずれる。下記 `chi2_ppf` の docstring)。

## この層の約束

1. **σ̂_run の一次推定は走行間 std だけ。** 区間間ばらつき・空間自己相関・S_eff は
   一次推定に混ぜない (設計「区間集合も重みも固定なので x̂_run は走行あたり
   1 個のスカラー」)。S_eff が出てくるのは **診断** と **N<5 のフォールバック**
   の 2 箇所だけで、どちらも `SigmaRun.estimable=False` の側にしか効かない。
2. **N < min_runs は「推定不能」を返す。** 0 でも nan でもなく `estimable=False` と
   `reason`。自由度 1 の std を判定に使わせないための型。
3. **CI は必ず一緒に出す。** `SigmaRun` は σ̂ 単体を取り出せる形にしていない
   (`.sigma_run` と `.ci` が同じ dataclass に入る) ので、レポートが CI を
   落とすには意図的に落とす必要がある。
4. **σ̂_a² < 0 をクリップしない。** 「走行効果は検出限界以下」という情報なので、
   0 に丸めると σ_a ≪ σ_e/√S_eff の判断 (= 区間を増やすべき) が消える。

## API

```python
from sfagg import stats as sfst

sr = sfst.sigma_run([0.997044, 0.996818, ...], floor=0.0005, min_runs=3)
sr.estimable, sr.sigma_run, sr.ci, sr.floored

se = sfst.sigma_eff(sr.sigma_run, n=7, n_base=7)      # σ̂_run·sqrt(1/N + 1/N_base)
srp = sfst.sigma_run_pooled(x_base, x_cur)          # Phase B: ベースライン群とプール (df=N_base+N−2)
srp.ci_hi <= sfst.c_n(2e-4, srp.n, srp.n_base)     # 完了条件「CI 上限 ≤ 許容上限 c(N)」
sfst.runs_needed_ci(srp.sigma_run, 2e-4, srp.n_base, df_extra=srp.n_base - 1)
vc = sfst.variance_components(mat, run_ids, section_ids)   # σ̂_a / σ̂_e / b_s / a_r
sf = sfst.s_eff(weights, resid_by_section=vc.resid_section_order())
sfst.bottleneck(vc.sigma_a, vc.sigma_e, sf.conservative)
```
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Mapping, Optional, Sequence

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from sfagg import observable as sfobs  # noqa: E402

# 加重統計は `sfagg.observable` に既にある。**再実装しない** — 式が 2 箇所に
# あると Stage 1 の passes.csv と Stage 3 のレポートで数字が割れる。
weighted_mean = sfobs.weighted_mean
weighted_se = sfobs.weighted_se
n_eff_weights = sfobs.n_eff_weights


class StatsError(RuntimeError):
    """統計として意味を成さない入力 (行列の形・区間集合の食い違い)。"""


# 設計 §Stage 3 `policy.yaml` の既定。sf_decide.py (#9) が policy で上書きする。
DEFAULT_MIN_RUNS = 3
# σ_run の過小推定への保険。**実測レンジより小さく置いてある** ので通常は効かない。
#   実測 (2 走行の走行間差 std)  0.0160%
#   旧既定                       0.0500%  ← 実測の 3 倍あり、σ_run が常に張り付いていた
#   現在                         0.0010%  ← 実測の 1/16。データの値がそのまま通る
# 設計 §Stage 3 の policy.yaml は 0.0005 (0.05%) だったが、それだと σ_eff の下限が
# 0.0204% (N_base=6) となり目標 0.02% に **N をいくら積んでも届かない**。詳細は
# 「実装 #8 の結果」①。過小推定に対する本来の歯止めは χ² の CI と `--min-runs` で、
# floor はその粗い代用でしかないので、実測より十分下に置いて無効化してある。
DEFAULT_SIGMA_RUN_FLOOR = 1e-5       # 0.001%
DEFAULT_CI_LEVEL = 0.90
# 2026-09-17 (Phase C 実施記録 §14): 完了条件を σ̂ の点推定で判定することにしたため、真の σ_run が
# 点推定の 1.28 倍 (df≈30 の 90% CI 上限) でも両側の誤警報率が 5% に収まる k=2.5 を既定にした。
# k=2.0 は σ̂ を CI 上限で確保できる設計 (旧完了条件) の値。設計書 §判定式 / ロードマップ §6。
DEFAULT_K = 2.5
# ベースライン走行数 N_base の既定。**Phase B (2026-09-14) で 7 に確定**:
# odaiba_shinagawa / 2026-07-23 の既存 7 本 (Phase A 構成で再抽出済) を群ごとに
# ベースラインとし、新規走行は全部判定側 N に回す。設計の未決事項 2 の「N≥6」は
# 既定値であって最適値ではなく、N_base を上げる効きは N_base ≃ N で飽和する
# (ロードマップ §5.3)。実体は `baseline_<dir>.json` の `n_base` で、ここは
# それが無いときのフォールバックと、表の計算 (sf_window_sensitivity) の既定。
DEFAULT_N_BASE = 7
# プール分散の等分散検定 (F 比) の水準。片側 95%。
DEFAULT_F_LEVEL = 0.95


# ---------------------------------------------------------------------------
# 正規分布・χ² の分位 (scipy 不使用)
# ---------------------------------------------------------------------------
def norm_cdf(x: float) -> float:
    """標準正規の CDF。`math.erfc` があるので近似は要らない。"""
    return 0.5 * math.erfc(-x / math.sqrt(2.0))


def norm_ppf(p: float) -> float:
    """標準正規の分位。Acklam の有理近似 + Halley 1 段で機械精度まで詰める。

    Acklam 単体は相対誤差 1.15e-9 で、χ² の分位の初期値には十分だが、
    レポートに出す z 値としては最下位桁が揺れる。`math.erfc` があるので
    補正は 3 行で済む (scipy 不要のまま)。
    """
    if not 0.0 < p < 1.0:
        raise StatsError(f"norm_ppf: p は開区間 (0,1) でなければならない: {p}")
    a = (-3.969683028665376e+01, 2.209460984245205e+02, -2.759285104469687e+02,
         1.383577518672690e+02, -3.066479806614716e+01, 2.506628277459239e+00)
    b = (-5.447609879822406e+01, 1.615858368580409e+02, -1.556989798598866e+02,
         6.680131188771972e+01, -1.328068155288572e+01)
    c = (-7.784894002430293e-03, -3.223964580411365e-01, -2.400758277161838e+00,
         -2.549732539343734e+00, 4.374664141464968e+00, 2.938163982698783e+00)
    d = (7.784695709041462e-03, 3.224671290700398e-01, 2.445134137142996e+00,
         3.754408661907416e+00)
    plow, phigh = 0.02425, 1.0 - 0.02425
    if p < plow:
        q = math.sqrt(-2.0 * math.log(p))
        x = (((((c[0] * q + c[1]) * q + c[2]) * q + c[3]) * q + c[4]) * q + c[5]) / \
            ((((d[0] * q + d[1]) * q + d[2]) * q + d[3]) * q + 1.0)
    elif p <= phigh:
        q = p - 0.5
        r = q * q
        x = (((((a[0] * r + a[1]) * r + a[2]) * r + a[3]) * r + a[4]) * r + a[5]) * q / \
            (((((b[0] * r + b[1]) * r + b[2]) * r + b[3]) * r + b[4]) * r + 1.0)
    else:
        q = math.sqrt(-2.0 * math.log(1.0 - p))
        x = -(((((c[0] * q + c[1]) * q + c[2]) * q + c[3]) * q + c[4]) * q + c[5]) / \
            ((((d[0] * q + d[1]) * q + d[2]) * q + d[3]) * q + 1.0)
    # Halley 1 段。e = Φ(x) − p, u = e/φ(x) として x ← x − u/(1 + x·u/2)
    e = norm_cdf(x) - p
    pdf = math.exp(-0.5 * x * x) / math.sqrt(2.0 * math.pi)
    if pdf > 0.0:
        u = e / pdf
        x -= u / (1.0 + 0.5 * x * u)
    return float(x)


def _gammap(a: float, x: float) -> float:
    """正則化不完全ガンマ関数 P(a, x)。級数 + 連分数 (Numerical Recipes 6.2)。"""
    if x < 0.0 or a <= 0.0:
        raise StatsError(f"gammap: 定義域の外 (a={a}, x={x})")
    if x == 0.0:
        return 0.0
    gln = math.lgamma(a)
    if x < a + 1.0:                                   # 級数展開
        ap, s, term = a, 1.0 / a, 1.0 / a
        for _ in range(1000):
            ap += 1.0
            term *= x / ap
            s += term
            if abs(term) < abs(s) * 1e-16:
                break
        return float(s * math.exp(-x + a * math.log(x) - gln))
    # 連分数 (修正 Lentz)
    tiny = 1e-300
    b, c, d = x + 1.0 - a, 1.0 / tiny, 1.0 / (x + 1.0 - a)
    h = d
    for i in range(1, 1000):
        an = -i * (i - a)
        b += 2.0
        d = an * d + b
        if abs(d) < tiny:
            d = tiny
        c = b + an / c
        if abs(c) < tiny:
            c = tiny
        d = 1.0 / d
        delta = d * c
        h *= delta
        if abs(delta - 1.0) < 1e-16:
            break
    return float(1.0 - math.exp(-x + a * math.log(x) - gln) * h)


def chi2_cdf(x: float, df: float) -> float:
    """χ²(df) の CDF。`chi2_ppf` の Newton 補正と、その自己テストに使う。"""
    if df <= 0:
        raise StatsError(f"chi2_cdf: df は正でなければならない: {df}")
    return 0.0 if x <= 0.0 else _gammap(0.5 * df, 0.5 * x)


def chi2_ppf_wh(p: float, df: float) -> float:
    """Wilson–Hilferty 近似。χ²_p(df) ≈ df·(1 − 2/(9df) + z_p·√(2/(9df)))³

    設計が指定しているのはこの式。**単体では小さい df の下側で外す** ので
    `chi2_ppf` の初期値としてだけ使い、そのまま返さない。
    """
    if df <= 0:
        raise StatsError(f"chi2_ppf_wh: df は正でなければならない: {df}")
    t = 2.0 / (9.0 * df)
    v = 1.0 - t + norm_ppf(p) * math.sqrt(t)
    return float(df * max(v, 0.0) ** 3)


def chi2_ppf(p: float, df: float, *, refine: bool = True) -> float:
    """χ²(df) の分位。Wilson–Hilferty を初期値に CDF で Newton 補正する。

    **設計からの逸脱を 1 点だけ入れている。** 設計は「Wilson–Hilferty 近似で実装」
    としているが、WH 単体は df が小さい下側で外す:

        df=2 (= N 3, `--min-runs` の下限) の 5% 点  WH 0.0790 / 真値 0.1026  −23%
        df=6 (= N 7)                の 5% 点        WH 1.6206 / 真値 1.6354  −0.9%

    df=2 の 23% は σ_run の CI 上端に sqrt(0.1026/0.0790)=1.14 倍として出るので、
    **運用の入口 (N=3) でいちばん効く**。scipy を使わない縛りは守ったまま
    (正則化不完全ガンマは `_gammap` で自前実装) 誤差だけ消せるので補正する。
    `refine=False` で設計どおりの WH 単体に戻せる (自己テストが両方を見ている)。
    """
    x = chi2_ppf_wh(p, df)
    if not refine:
        return x
    if not 0.0 < p < 1.0:
        raise StatsError(f"chi2_ppf: p は開区間 (0,1) でなければならない: {p}")

    # WH は裾で 0 に潰れたり大きく外したりする (df=5 / p=1e-6 で v<0 → x=0)。
    # 素の Newton だとそこから発散するので、まず括ってから安全化 Newton で詰める。
    x = min(max(x, 1e-12), 1e12)
    lo, hi = x, x
    for _ in range(200):
        if chi2_cdf(lo, df) <= p:
            break
        lo *= 0.5
    else:
        lo = 0.0
    for _ in range(200):
        if chi2_cdf(hi, df) >= p:
            break
        hi *= 2.0
    if not (lo <= x <= hi):
        x = 0.5 * (lo + hi)

    for _ in range(200):
        f = chi2_cdf(x, df) - p
        if f > 0.0:
            hi = x
        else:
            lo = x
        # pdf(x) = x^(df/2-1) e^(-x/2) / (2^(df/2) Γ(df/2))
        pdf = 0.0
        if x > 0.0:
            log_pdf = ((0.5 * df - 1.0) * math.log(x) - 0.5 * x
                       - 0.5 * df * math.log(2.0) - math.lgamma(0.5 * df))
            if log_pdf > -700.0:
                pdf = math.exp(log_pdf)
        x_new = x - f / pdf if pdf > 0.0 else float("nan")
        if not (math.isfinite(x_new) and lo < x_new < hi):
            x_new = 0.5 * (lo + hi)          # Newton が括りを出たら二分
        if abs(x_new - x) <= 1e-14 * max(x, 1e-300) or hi - lo <= 1e-14 * max(hi, 1e-300):
            x = x_new
            break
        x = x_new
    return float(x)


def std_relative_error(df: int) -> float:
    """標本標準偏差の相対誤差 SD(s)/E(s)。設計の「自由度 1 では相対誤差 76%」の出どころ。

        c4 = √(2/df)·Γ((df+1)/2)/Γ(df/2)      E[s] = c4·σ
        SD(s)/E(s) = √(1 − c4²)/c4

    漸近形 1/√(2df) は df=1 で 71% にしかならず設計の 76% と合わない。
    小さい df でこそ使う数字なので厳密式で出す。
    """
    if df < 1:
        return float("nan")
    log_c4 = 0.5 * math.log(2.0 / df) + math.lgamma(0.5 * (df + 1)) - math.lgamma(0.5 * df)
    c4 = math.exp(log_c4)
    return float(math.sqrt(max(1.0 - c4 * c4, 0.0)) / c4)


def sigma_ci(s: float, df: int, level: float = DEFAULT_CI_LEVEL) -> tuple[float, float]:
    """標準偏差 s (自由度 df) の両側信頼区間。

        lo = s·√(df / χ²_{1−α/2}(df))    hi = s·√(df / χ²_{α/2}(df))

    **非対称**である (上側のほうが長い) ことがレポートの読み方に効くので、
    「±xx%」ではなく区間そのものを返す。
    """
    if df < 1 or not np.isfinite(s) or s < 0:
        return (float("nan"), float("nan"))
    alpha = 1.0 - level
    hi_q = chi2_ppf(1.0 - alpha / 2.0, df)
    lo_q = chi2_ppf(alpha / 2.0, df)
    return (float(s * math.sqrt(df / hi_q)), float(s * math.sqrt(df / lo_q)))


def f_up(df: int, ci_level: float = DEFAULT_CI_LEVEL) -> float:
    """σ̂ の両側 CI の上側係数 f_up(df) = √(df / χ²_{α/2}(df))。`sigma_ci` の hi/s。

    df=6 で 1.915、df=12 で 1.515、df=20 で 1.358。Phase B の判定条件
    「σ̂·f_up(df) ≤ c(N)」の左辺の係数 (ロードマップ §5.2)。
    """
    if df < 1:
        return float("nan")
    return float(math.sqrt(df / chi2_ppf((1.0 - ci_level) / 2.0, df)))


# ---------------------------------------------------------------------------
# F 分布の分位 (scipy 不使用)。プール分散の等分散検定に使う
# ---------------------------------------------------------------------------
def _betacf(a: float, b: float, x: float) -> float:
    """正則化不完全ベータの連分数 (Numerical Recipes `betacf`)。"""
    tiny = 1e-300
    qab, qap, qam = a + b, a + 1.0, a - 1.0
    c, d = 1.0, 1.0 - qab * x / qap
    d = 1.0 / (d if abs(d) > tiny else tiny)
    h = d
    for m in range(1, 400):
        m2 = 2 * m
        aa = m * (b - m) * x / ((qam + m2) * (a + m2))
        d = 1.0 + aa * d
        d = 1.0 / (d if abs(d) > tiny else tiny)
        c = 1.0 + aa / (c if abs(c) > tiny else tiny)
        h *= d * c
        aa = -(a + m) * (qab + m) * x / ((a + m2) * (qap + m2))
        d = 1.0 + aa * d
        d = 1.0 / (d if abs(d) > tiny else tiny)
        c = 1.0 + aa / (c if abs(c) > tiny else tiny)
        delta = d * c
        h *= delta
        if abs(delta - 1.0) < 1e-15:
            break
    return h


def betainc(a: float, b: float, x: float) -> float:
    """正則化不完全ベータ I_x(a, b)。x<(a+1)/(a+b+2) で直接、それ以外は対称性で。"""
    if a <= 0 or b <= 0:
        raise StatsError(f"betainc: a, b は正でなければならない: {a}, {b}")
    if x <= 0.0:
        return 0.0
    if x >= 1.0:
        return 1.0
    lbeta = math.lgamma(a + b) - math.lgamma(a) - math.lgamma(b)
    front = math.exp(lbeta + a * math.log(x) + b * math.log(1.0 - x))
    if x < (a + 1.0) / (a + b + 2.0):
        return float(front * _betacf(a, b, x) / a)
    return float(1.0 - front * _betacf(b, a, 1.0 - x) / b)


def f_cdf(x: float, df1: int, df2: int) -> float:
    """F(df1, df2) の CDF = I_{df1·x/(df1·x+df2)}(df1/2, df2/2)。"""
    if df1 < 1 or df2 < 1:
        raise StatsError(f"f_cdf: 自由度は正でなければならない: {df1}, {df2}")
    if x <= 0.0:
        return 0.0
    return betainc(0.5 * df1, 0.5 * df2, df1 * x / (df1 * x + df2))


def f_ppf(p: float, df1: int, df2: int) -> float:
    """F(df1, df2) の分位。二分法 (単調なので確実。呼ばれるのは走行ごと 1 回)。

    検算値 (R `qf`): F_{0.95}(4, 6) = 4.5337、F_{0.95}(6, 6) = 4.2839、
    F_{0.95}(2, 6) = 5.1433。`test_sfagg_stats.py` が固定している。
    """
    if not 0.0 < p < 1.0:
        raise StatsError(f"f_ppf: p は開区間 (0,1) でなければならない: {p}")
    lo, hi = 0.0, 1.0
    while f_cdf(hi, df1, df2) < p:
        hi *= 2.0
        if hi > 1e12:
            return float("inf")
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if f_cdf(mid, df1, df2) < p:
            lo = mid
        else:
            hi = mid
        if hi - lo <= 1e-12 * max(1.0, hi):
            break
    return float(0.5 * (lo + hi))


# ---------------------------------------------------------------------------
# σ_run の一次推定
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class SigmaRun:
    """走行間ばらつきの推定。σ̂ と CI と「推定不能」を 1 つの型にまとめてある。

    `estimable=False` のとき `sigma_run` には **フォールバック値か nan** が入る。
    判定に使ってよいのは `estimable=True` のときだけ (#9 がここを見る)。
    """

    n: int
    x_bar: float
    sigma_run: float                      # 判定に使う値 (floor 適用後)
    sigma_run_raw: float                  # std(ddof=1) そのもの
    ci_lo: float
    ci_hi: float
    ci_level: float
    df: int
    floored: bool                         # floor に持ち上げられたか
    estimable: bool
    source: str                           # "runs" / "fallback_sections" / "none" / "pooled"
    reason: str = ""
    # --- プール推定 (`sigma_run_pooled`, Phase B) のときだけ意味を持つ ---
    # `n` は **判定側 N** (c(N) と σ_eff に入る本数)。df はプールの自由度
    # N_base + N − 2 で、`n − 1` ではない。
    n_base: int = 0
    x_bar_base: float = float("nan")
    s_base: float = float("nan")          # ベースライン群の std(ddof=1)
    s_cur: float = float("nan")           # 判定群の std(ddof=1)
    f_ratio: float = float("nan")         # s_cur² / s_base²
    f_crit: float = float("nan")          # F_{f_level}(N−1, N_base−1)
    f_level: float = float("nan")
    f_ok: Optional[bool] = None           # F ≤ F_crit (等分散が破れていない)

    @property
    def ci(self) -> tuple[float, float]:
        return (self.ci_lo, self.ci_hi)

    @property
    def pooled(self) -> bool:
        return self.source == "pooled"

    def as_dict(self) -> dict:
        def j(v):
            return None if isinstance(v, float) and not np.isfinite(v) else v
        out = {"n": self.n, "x_bar": j(self.x_bar),
               "sigma_run": j(self.sigma_run), "sigma_run_raw": j(self.sigma_run_raw),
               "sigma_run_ci_lo": j(self.ci_lo), "sigma_run_ci_hi": j(self.ci_hi),
               "ci_level": self.ci_level, "df": self.df, "floored": self.floored,
               "estimable": self.estimable, "source": self.source,
               "reason": self.reason}
        if self.pooled:
            out.update({"n_base": self.n_base, "x_bar_base": j(self.x_bar_base),
                        "s_base": j(self.s_base), "s_cur": j(self.s_cur),
                        "f_ratio": j(self.f_ratio), "f_crit": j(self.f_crit),
                        "f_level": j(self.f_level), "f_ok": self.f_ok})
        return out


def sigma_run(x_hat_runs: Sequence[float],
              *,
              floor: float = DEFAULT_SIGMA_RUN_FLOOR,
              min_runs: int = DEFAULT_MIN_RUNS,
              ci_level: float = DEFAULT_CI_LEVEL,
              fallback: Optional[float] = None) -> SigmaRun:
    """σ̂_run = std(x̂_run, ddof=1)。仮定を置かない一次推定。

    設計 §σ_run:
      - 区間集合も重みも固定なので x̂_run は走行あたり 1 スカラー。そのばらつきを
        直接測れば空間自己相関も実効独立本数も **一次推定には効かない**
      - `--min-runs` 未満 (特に N=2) は **推定不能と出力し判定を行わない**
        (自由度 1 では相対誤差 76%)
      - `sigma_run_floor` は σ_run の過小推定への保険。**下限であって推定値ではない**
        ので、適用したことを `floored` で明示する

    `fallback` に N<5 の代用 SE (`fallback_sigma_run()` の戻り) を渡すと、
    推定不能のときにそれを `sigma_run` に入れて返す。**`estimable` は偽のまま** —
    代用値で判定してよいかは #9 / policy の判断であって、この層では決めない。
    """
    x = np.asarray([v for v in x_hat_runs if v is not None], float)
    x = x[np.isfinite(x)]
    n = int(x.size)
    x_bar = float(x.mean()) if n else float("nan")
    nan = float("nan")

    if n < 2:
        return SigmaRun(n=n, x_bar=x_bar, sigma_run=(fallback if fallback is not None
                                                     else nan),
                        sigma_run_raw=nan, ci_lo=nan, ci_hi=nan, ci_level=ci_level,
                        df=max(n - 1, 0), floored=False, estimable=False,
                        source="fallback_sections" if fallback is not None else "none",
                        reason=f"N={n} では走行間ばらつきを作れない (最低 2 走行)")

    raw = float(x.std(ddof=1))
    df = n - 1
    lo, hi = sigma_ci(raw, df, ci_level)

    if n < min_runs:
        return SigmaRun(n=n, x_bar=x_bar,
                        sigma_run=(fallback if fallback is not None else nan),
                        sigma_run_raw=raw, ci_lo=lo, ci_hi=hi, ci_level=ci_level,
                        df=df, floored=False, estimable=False,
                        source="fallback_sections" if fallback is not None else "none",
                        reason=(f"N={n} < min_runs={min_runs}: σ_run は推定不能 "
                                f"(自由度 {df} の相対誤差は "
                                f"{100.0 * std_relative_error(df):.0f}%)"))

    floored = raw < floor
    return SigmaRun(n=n, x_bar=x_bar, sigma_run=max(raw, floor), sigma_run_raw=raw,
                    ci_lo=lo, ci_hi=hi, ci_level=ci_level, df=df, floored=floored,
                    estimable=True, source="runs",
                    reason=(f"σ̂ {raw:.3e} が floor {floor:.3e} を下回ったので floor を採用"
                            if floored else ""))


def sigma_eff(sigma_run_value: float, n: int, n_base: Optional[int] = None) -> float:
    """σ_eff = σ̂_run·√(1/N + 1/N_base)。

    設計の判定式そのまま。`n_base` が `None` のときは「ベースラインが本ツール由来
    ではない = 誤差ゼロの定数」とみなして 1/N_base 項を落とす。**その場合の Δ には
    ε_map が丸ごと乗る** (実測 +0.10%) ので、#9 はこの経路を使ったことを警告する。
    """
    if not np.isfinite(sigma_run_value) or n < 1:
        return float("nan")
    var = 1.0 / n + (1.0 / n_base if n_base else 0.0)
    return float(sigma_run_value * math.sqrt(var))


def dead_band(sigma_eff_value: float, k: float = DEFAULT_K) -> float:
    """判定のデッドバンド半幅 k·σ_eff。|Δ| がこれを超えたら significant。"""
    return float(k * sigma_eff_value)


def runs_needed(sigma_run_value: float, target: float,
                n_base: Optional[int] = None, n_max: int = 1000) -> Optional[int]:
    """σ_eff ≤ target になる最小の N。設計 §レポート図 3「あと何走行で書き換え可能か」。

    **届かないことがある。** σ_eff は N→∞ でも σ̂_run/√N_base までしか下がらない
    ので、`sigma_run_value/√N_base > target` なら `None` を返す。既定の
    旧既定の `sigma_run_floor` 0.05% と `N_base` 6 の組み合わせがまさにこれで、
    σ_eff の下限が 0.0204% となり目標 0.02% に **N をいくら積んでも届かなかった**
    (「実装 #8 の結果」①)。現在の既定 0.001% ではこの問題は起きない。
    """
    if not np.isfinite(sigma_run_value) or sigma_run_value <= 0 or target <= 0:
        return None
    if n_base and sigma_run_value / math.sqrt(n_base) >= target:
        return None
    for n in range(1, n_max + 1):
        if sigma_eff(sigma_run_value, n, n_base) <= target:
            return n
    return None


def _finite(xs: Sequence[float]) -> np.ndarray:
    x = np.asarray([v for v in xs if v is not None], float)
    return x[np.isfinite(x)]


def sigma_run_pooled(x_base: Sequence[float], x_cur: Sequence[float],
                     *,
                     floor: float = DEFAULT_SIGMA_RUN_FLOOR,
                     min_runs: int = DEFAULT_MIN_RUNS,
                     ci_level: float = DEFAULT_CI_LEVEL,
                     f_level: float = DEFAULT_F_LEVEL) -> SigmaRun:
    """ベースライン群と判定群の分散をプールした σ̂_run (Phase B §2.2)。

        σ̂² = [ (N_base−1)·s_base² + (N−1)·s_cur² ] / (N_base + N − 2)
        df  = N_base + N − 2

    二標本 t の標準形。**平均は違ってよい** (Δ が本物でも σ̂ は汚れない) が
    **分散は同じ**と仮定する。その仮定の検査が F = s_cur²/s_base² で、
    F > F_{f_level}(N−1, N_base−1) なら判定群のほうがばらついている
    (= 日間変動が入った印)。`f_ok=False` のときはプールせず判定群だけの
    `sigma_run(x_cur)` で読み、Phase C の判定材料にすること —— この関数は
    **判断せず値を出すだけ** (`sigma_run()` と同じ層の約束)。

    `n` は判定側 N。`estimable` は **N ≥ min_runs** を要求する (プールの df が
    足りていても、s_cur 自体が意味を持たない本数では判定に使わない)。
    N=0 / 1 でもベースライン群だけの σ̂ と CI は出す (df = N_base−1): Phase B
    着手前の「現状値」がこの形で出る (V-B2)。
    """
    xb, xc = _finite(x_base), _finite(x_cur)
    nb, nc = int(xb.size), int(xc.size)
    nan = float("nan")
    x_bar_base = float(xb.mean()) if nb else nan
    x_bar = float(xc.mean()) if nc else nan
    s_b = float(xb.std(ddof=1)) if nb >= 2 else nan
    s_c = float(xc.std(ddof=1)) if nc >= 2 else nan

    num, df = 0.0, 0
    if nb >= 2:
        num += (nb - 1) * s_b * s_b
        df += nb - 1
    if nc >= 2:
        num += (nc - 1) * s_c * s_c
        df += nc - 1
    if df < 1:
        return SigmaRun(n=nc, x_bar=x_bar, sigma_run=nan, sigma_run_raw=nan,
                        ci_lo=nan, ci_hi=nan, ci_level=ci_level, df=0,
                        floored=False, estimable=False, source="pooled",
                        reason=f"N_base={nb} / N={nc} では分散を 1 つも作れない",
                        n_base=nb, x_bar_base=x_bar_base, s_base=s_b, s_cur=s_c,
                        f_level=f_level)
    raw = float(math.sqrt(num / df))
    lo, hi = sigma_ci(raw, df, ci_level)

    f_ratio, f_crit, f_ok = nan, nan, None
    if nb >= 2 and nc >= 2 and s_b > 0:
        f_ratio = float((s_c * s_c) / (s_b * s_b))
        f_crit = f_ppf(f_level, nc - 1, nb - 1)
        f_ok = bool(f_ratio <= f_crit)

    if nc < min_runs:
        return SigmaRun(n=nc, x_bar=x_bar, sigma_run=nan, sigma_run_raw=raw,
                        ci_lo=lo, ci_hi=hi, ci_level=ci_level, df=df,
                        floored=False, estimable=False, source="pooled",
                        reason=(f"判定側 N={nc} < min_runs={min_runs}: σ̂ と CI は出すが "
                                f"判定には使わない (df={df} はベースライン由来)"),
                        n_base=nb, x_bar_base=x_bar_base, s_base=s_b, s_cur=s_c,
                        f_ratio=f_ratio, f_crit=f_crit, f_level=f_level, f_ok=f_ok)

    floored = raw < floor
    reason = f"σ̂ {raw:.3e} が floor {floor:.3e} を下回ったので floor を採用" if floored else ""
    if f_ok is False:
        reason = (reason + "; " if reason else "") + (
            f"F={f_ratio:.2f} > F_crit={f_crit:.2f}: 判定群の分散がベースラインより大きい "
            "(等分散が破れている。プールせず判定群のみで読むこと)")
    return SigmaRun(n=nc, x_bar=x_bar, sigma_run=max(raw, floor), sigma_run_raw=raw,
                    ci_lo=lo, ci_hi=hi, ci_level=ci_level, df=df, floored=floored,
                    estimable=True, source="pooled", reason=reason,
                    n_base=nb, x_bar_base=x_bar_base, s_base=s_b, s_cur=s_c,
                    f_ratio=f_ratio, f_crit=f_crit, f_level=f_level, f_ok=f_ok)


def c_n(target: float, n: int, n_base: Optional[int] = None) -> float:
    """許容上限 c(N) = target / √(1/N + 1/N_base)。その N で σ_eff ≤ target を満たせる σ_run の上限。

    N_base=None は「ベースラインが誤差ゼロの定数」= 1/N_base 項を落とす。
    """
    if n < 1 or target <= 0:
        return float("nan")
    return float(target / math.sqrt(1.0 / n + (1.0 / n_base if n_base else 0.0)))


def c_inf(target: float, n_base: Optional[int] = None) -> float:
    """到達限界 c(∞) = target·√N_base。N をいくら積んでも σ_eff ≤ target に届かなくなる境界。"""
    if target <= 0:
        return float("nan")
    return float(target * math.sqrt(n_base)) if n_base else float("inf")


def n_base_for_target(sigma_run_value: float, target: float) -> Optional[int]:
    """総走行数 N + N_base を最小にする N_base = ⌈2(σ̂_run/target)²⌉。

    導出:

        σ_eff = σ̂·√(1/N + 1/N_base) ≤ target

    σ_eff は **(1/N + 1/N_base) にしか依存しない** = N と N_base は対称なので、
    σ̂ と target だけでは配分が決まらない。文書が実際に使った決定原理は
    **総走行数 N + N_base の最小化** (phase_b_execution_plan.md §3.3) で、
    対称性と凸性から最適は N = N_base。そこに代入して

        σ̂·√(2/N_base) ≤ target  →  N_base ≥ 2(σ̂/target)²

    `c(∞)` の下限 ⌈(σ̂/target)²⌉ は 2 倍してあるので**自動的に満たす**
    (届かない N_base を返すことはない)。

    **距離からは決められない。** σ_run ≈ k_end/(D√S) という式はあるが
    (S = 区間数、D = 代表区間長)、k_end が地図固有で 3.79〜6.42 cm の 3 倍幅、
    窓くじで同じ長さでも σ_run が 3.5 倍振れ、交通項の床は D で落ちない。
    実測した σ̂ を入れること。
    """
    if (not np.isfinite(sigma_run_value) or sigma_run_value <= 0
            or not np.isfinite(target) or target <= 0):
        return None
    return int(math.ceil(2.0 * (sigma_run_value / target) ** 2))


def runs_needed_ci(sigma_run_value: float, target: float,
                   n_base: Optional[int] = None, *,
                   df_extra: int = 0, ci_level: float = DEFAULT_CI_LEVEL,
                   n_max: int = 1000) -> Optional[int]:
    """σ̂ の CI 上限でも σ_eff ≤ target になる最小の N (Phase B の完了条件)。

        σ̂ · f_up(N − 1 + df_extra) ≤ c(N)

    `runs_needed()` は点推定 (σ̂ そのもの) で、これはその CI 版。**4〜5 倍違う**
    (ロードマップ §5.2)。`df_extra` はプール推定でベースライン群から持ち込む自由度
    (= N_base − 1)。非プールなら 0。

    σ̂ ≥ c(∞) なら f_up > 1 なので何本積んでも届かない → None。
    """
    if not np.isfinite(sigma_run_value) or sigma_run_value <= 0 or target <= 0:
        return None
    if n_base and sigma_run_value >= c_inf(target, n_base):
        return None
    for n in range(1, n_max + 1):
        df = n - 1 + df_extra
        if df < 1:
            continue
        if sigma_run_value * f_up(df, ci_level) <= c_n(target, n, n_base):
            return n
    return None


# ---------------------------------------------------------------------------
# 成分分解 (二元配置・繰り返しなし)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class VarianceComponents:
    """x̂_{r,s} = μ + a_r + b_s + e_{r,s} の分解 (診断用、N≥5)。

        b_s      区間固有の場所効果 (ε_map・弧長ノイズ上振れ)。時間不変 → 差分で消える
        a_r      走行オフセット (積載・気温・タイヤ) → 走行数 N のみで 1/√N
        e_{r,s}  測定ノイズ

    `sigma_a2` が負なら「走行効果は検出限界以下」。**0 にクリップしない** ので
    `sigma_a` は nan になる (負の分散に std は無い)。判定に使う値ではないので
    nan のまま報告してよい。
    """

    run_ids: tuple[str, ...]
    section_ids: tuple[str, ...]
    mu: float
    ms_run: float
    ms_section: float
    ms_resid: float
    df_run: int
    df_section: int
    df_resid: int
    sigma_a2: float
    sigma_b2: float
    sigma_e2: float
    a_r: dict = field(default_factory=dict)
    b_s: dict = field(default_factory=dict)
    resid: Optional[np.ndarray] = None       # (R, S)
    estimable: bool = True
    reason: str = ""

    @property
    def sigma_a(self) -> float:
        return math.sqrt(self.sigma_a2) if self.sigma_a2 > 0 else float("nan")

    @property
    def sigma_b(self) -> float:
        return math.sqrt(self.sigma_b2) if self.sigma_b2 > 0 else float("nan")

    @property
    def sigma_e(self) -> float:
        return math.sqrt(self.sigma_e2) if self.sigma_e2 > 0 else float("nan")

    @property
    def run_effect_below_detection(self) -> bool:
        return self.sigma_a2 < 0.0

    def section_series(self) -> np.ndarray:
        """場所効果 b_s を **区間の経路順** に並べた長さ S の列。

        **S_eff,ρ の ρ_k を実測するときはこれを使う。**
        設計は「残差 ê_{r,s} を区間の経路順に並べ `newey_west_neff` で実測」と
        書いているが、二元配置の残差は行・列とも中心化されている (各走行の
        残差和が 0) ので **構造的に負の自己相関を持つ**。それで ρ を測ると
        S_eff が S を超え (実測 9 区間 × 10 走行で 21.0)、保守側に取るという
        設計意図と逆を向く。空間自己相関 ρ₁ = +0.320 は区間レベルの量なので、
        区間レベルの系列 (= b_s) で測るのが筋。詳細は「実装 #8 の結果」。
        """
        return np.asarray([self.b_s[s] for s in self.section_ids], float)

    def resid_section_order(self) -> np.ndarray:
        """残差 (R, S) を区間順に連結した長さ R·S の列。

        設計本文の字面どおりの並べ方。**ρ の実測には使わない** (上記
        `section_series` の理由) が、残差の構造を見る図には要るので残してある。
        """
        if self.resid is None:
            return np.empty(0)
        return np.asarray(self.resid, float).reshape(-1)

    def as_dict(self) -> dict:
        def j(v):
            return None if isinstance(v, float) and not np.isfinite(v) else v
        return {"n_runs": len(self.run_ids), "n_sections": len(self.section_ids),
                "mu": j(self.mu),
                "ms_run": j(self.ms_run), "ms_section": j(self.ms_section),
                "ms_resid": j(self.ms_resid),
                "df_run": self.df_run, "df_section": self.df_section,
                "df_resid": self.df_resid,
                "sigma_a2": j(self.sigma_a2), "sigma_b2": j(self.sigma_b2),
                "sigma_e2": j(self.sigma_e2),
                "sigma_a": j(self.sigma_a), "sigma_b": j(self.sigma_b),
                "sigma_e": j(self.sigma_e),
                "run_effect_below_detection": self.run_effect_below_detection,
                "a_r": {k: j(v) for k, v in self.a_r.items()},
                "b_s": {k: j(v) for k, v in self.b_s.items()},
                "estimable": self.estimable, "reason": self.reason}


VC_MIN_RUNS = 5      # 設計 §成分分解「診断用、N≥5」


def matrix_from_runs(x_hat_by_section: Sequence[Mapping[str, float]],
                     section_ids: Sequence[str],
                     run_ids: Optional[Sequence[str]] = None
                     ) -> tuple[np.ndarray, tuple[str, ...], tuple[str, ...]]:
    """`run.json` の `x_hat_by_section` を並べて (R, S) 行列にする。

    **区間集合が 1 走行でも違ったら例外。** V7 (固定区間) がここでも効く —
    欠けた区間を nan で埋めて先に進むと、成分分解が「取れた区間だけ」の
    分解になり、b_s の意味が走行ごとに変わる。
    """
    sids = tuple(section_ids)
    rids = tuple(run_ids) if run_ids is not None else tuple(
        f"run{i}" for i in range(len(x_hat_by_section)))
    if len(rids) != len(x_hat_by_section):
        raise StatsError("run_ids と x_hat_by_section の本数が違う")
    rows = []
    for rid, d in zip(rids, x_hat_by_section):
        missing = [s for s in sids if s not in d or d[s] is None
                   or not np.isfinite(float(d[s]))]
        if missing:
            raise StatsError(
                f"走行 {rid} に区間 {missing} の x̂ が無い。"
                "成分分解は固定区間の全数がそろっている走行だけで組む (V7)")
        extra = sorted(set(d) - set(sids))
        if extra:
            raise StatsError(f"走行 {rid} に余分な区間 {extra} がある")
        rows.append([float(d[s]) for s in sids])
    return np.asarray(rows, float), rids, sids


def variance_components(matrix: np.ndarray,
                        run_ids: Optional[Sequence[str]] = None,
                        section_ids: Optional[Sequence[str]] = None,
                        *,
                        min_runs: int = VC_MIN_RUNS) -> VarianceComponents:
    """二元配置 (繰り返しなし) の分散成分。

        σ̂_e² = MS_resid
        σ̂_a² = (MS_run     − MS_resid) / S      走行効果
        σ̂_b² = (MS_section − MS_resid) / R      場所効果 (診断の副産物)

    交互作用は残差と交絡する (繰り返しが無いため) ので、σ̂_e² は
    「測定ノイズ + 走行×区間の交互作用」である。設計が e_{r,s} を
    「測定ノイズ」と呼んでいるのは交互作用が無い前提を置いているという意味。
    """
    x = np.asarray(matrix, float)
    if x.ndim != 2:
        raise StatsError(f"行列は (走行, 区間) の 2 次元でなければならない: shape={x.shape}")
    r, s = x.shape
    rids = tuple(run_ids) if run_ids is not None else tuple(f"run{i}" for i in range(r))
    sids = tuple(section_ids) if section_ids is not None else tuple(
        f"sec{i}" for i in range(s))
    if len(rids) != r or len(sids) != s:
        raise StatsError(f"ラベルの数が行列の形と違う ({len(rids)}x{len(sids)} vs {r}x{s})")
    if not np.isfinite(x).all():
        raise StatsError("成分分解に nan / inf を渡せない (欠けた区間は V7 で拒否する)")

    nan = float("nan")
    if r < 2 or s < 2:
        return VarianceComponents(
            run_ids=rids, section_ids=sids, mu=float(x.mean()) if x.size else nan,
            ms_run=nan, ms_section=nan, ms_resid=nan,
            df_run=max(r - 1, 0), df_section=max(s - 1, 0),
            df_resid=max((r - 1) * (s - 1), 0),
            sigma_a2=nan, sigma_b2=nan, sigma_e2=nan, resid=None,
            estimable=False,
            reason=f"分解には 2 走行 × 2 区間が要る (いまは {r}×{s})")

    mu = float(x.mean())
    row_mean = x.mean(axis=1)                       # x̄_r.
    col_mean = x.mean(axis=0)                       # x̄_.s
    a = row_mean - mu
    b = col_mean - mu
    resid = x - row_mean[:, None] - col_mean[None, :] + mu

    df_run, df_sec, df_res = r - 1, s - 1, (r - 1) * (s - 1)
    ms_run = float(s * (a ** 2).sum() / df_run)
    ms_sec = float(r * (b ** 2).sum() / df_sec)
    ms_res = float((resid ** 2).sum() / df_res)

    return VarianceComponents(
        run_ids=rids, section_ids=sids, mu=mu,
        ms_run=ms_run, ms_section=ms_sec, ms_resid=ms_res,
        df_run=df_run, df_section=df_sec, df_resid=df_res,
        sigma_a2=float((ms_run - ms_res) / s),
        sigma_b2=float((ms_sec - ms_res) / r),
        sigma_e2=ms_res,
        a_r={k: float(v) for k, v in zip(rids, a)},
        b_s={k: float(v) for k, v in zip(sids, b)},
        resid=resid,
        estimable=r >= min_runs,
        reason=("" if r >= min_runs
                else f"N={r} < {min_runs}: 分解は出すが診断として読まないこと "
                     f"(MS_run の自由度 {df_run})"))


def bottleneck(sigma_a_value: float, sigma_e_value: float, s_eff_value: float,
               *, ratio: float = 2.0) -> str:
    """「次に何をすべきか」。設計 §成分分解の使い道をそのまま関数にしたもの。

        σ_a ≫ σ_e/√S_eff → "runs"      物理ばらつき律速。走行数を積むしかない
        σ_a ≪ σ_e/√S_eff → "sections"  測定ノイズ律速。区間を増やす／長くするが効く
    """
    if not np.isfinite(sigma_e_value) or not np.isfinite(s_eff_value) or s_eff_value <= 0:
        return "unknown"
    meas = sigma_e_value / math.sqrt(s_eff_value)
    if not np.isfinite(sigma_a_value):
        # σ̂_a² < 0 = 走行効果が検出限界以下 → 測定ノイズ律速と読む。
        return "sections"
    if sigma_a_value > ratio * meas:
        return "runs"
    if sigma_a_value * ratio < meas:
        return "sections"
    return "balanced"


# ---------------------------------------------------------------------------
# 実効独立本数 S_eff
# ---------------------------------------------------------------------------
def autocorr(x: Sequence[float], max_lag: Optional[int] = None) -> np.ndarray:
    """ρ_1 … ρ_max_lag。平均を引いてから、分母は常に n·var (標本自己相関)。"""
    a = np.asarray(x, float)
    a = a[np.isfinite(a)]
    n = a.size
    if n < 3:
        return np.empty(0)
    max_lag = min(max_lag if max_lag is not None else n - 1, n - 1)
    r = a - a.mean()
    var = float(r @ r) / n
    if var <= 0:
        return np.zeros(max_lag)
    return np.asarray([float(r[:-k] @ r[k:]) / (n * var)
                       for k in range(1, max_lag + 1)])


def s_eff_rho(n: int, rho: Sequence[float]) -> float:
    """S_eff,ρ = S / (1 + 2·Σ_{k=1}^{S−1} (1 − k/S)·ρ_k)  (Bartlett の重み付き)。

    `rho` は **各ラグの自己相関の実測列**。ρ₁ しか無いときは
    `geometric_rho(rho1, n)` で ρ_k = ρ₁ᵏ を作って渡す。
    設計本文が「ρ₁=0.320 → 9/1.64 = 5.5」と書いている 1.64 は幾何減衰では出ない
    (幾何なら 1.787 で 5.04)。実測 ρ_k 列を渡す前提の式である。
    """
    if n < 2:
        return float(max(n, 0))
    k = np.arange(1, min(len(rho), n - 1) + 1)
    factor = 1.0 + 2.0 * float(((1.0 - k / n) * np.asarray(rho, float)[:k.size]).sum())
    return float(n / max(factor, 1e-6))


def geometric_rho(rho1: float, n: int) -> np.ndarray:
    """ρ_k = ρ₁ᵏ (AR(1) の当てはめ)。ρ₁ しか手元に無いときの保守既定。"""
    return np.asarray([rho1 ** k for k in range(1, max(n - 1, 0) + 1)], float)


def newey_west_neff(resid: np.ndarray, max_lag: int = 10) -> float:
    """Newey-West による経験的な有効標本数。

    `plot_speed_scale_factor_map.py:1160` からの移設 (**式は 1 文字も変えていない**)。
    元関数はグラフ用スクリプトの中にあり Stage 3 から import できないので写した。
    差分が出ないことは `test_sfagg_stats.py` が両者を突き合わせて固定している。
    """
    n = len(resid)
    if n < max_lag + 2:
        return float(n)
    r = resid - resid.mean()
    var = float(r @ r) / n
    if var <= 0:
        return float(n)
    factor = 1.0
    for k in range(1, max_lag + 1):
        rho = float(r[:-k] @ r[k:]) / (n * var)
        factor += 2.0 * (1.0 - k / (max_lag + 1)) * rho
    return float(n / max(1e-6, factor))


@dataclass(frozen=True)
class SEff:
    """実効独立本数の 3 通り。設計 §S_eff「レポートには 3 通りを並記」。

    確定 9 区間での想定値: independent 9.0 / weighted 8.4 / correlated 5.1。
    """

    n_sections: int
    independent: float                # S           (9.0)
    weighted: float                   # (Σw)²/Σw²   (8.4)
    rho_only: float                   # S / (1+2Σ(1−k/S)ρ_k)
    correlated: float                 # weighted·rho_only/S  = 「相関込み」(5.1)
    newey_west: float                 # 区間系列からの実測 (S が足りれば)
    conservative: float               # 判定に使う値 = min
    rho: tuple[float, ...] = ()       # 実際に S_eff,ρ に使った ρ_k
    source: str = "geometric"         # "measured" / "geometric"
    rho1_measured: float = float("nan")   # 区間系列から測った ρ₁ (診断のみ)
    note: str = ""

    def as_dict(self) -> dict:
        def j(v):
            return None if isinstance(v, float) and not np.isfinite(v) else v
        return {"n_sections": self.n_sections, "independent": j(self.independent),
                "weighted": j(self.weighted), "rho_only": j(self.rho_only),
                "correlated": j(self.correlated), "newey_west": j(self.newey_west),
                "conservative": j(self.conservative),
                "rho": [j(v) for v in self.rho], "source": self.source,
                "rho1_measured": j(self.rho1_measured), "note": self.note}


DEFAULT_RHO1 = 0.320      # 実測 (extraction doc の区間間の空間自己相関)

# ρ₁ を系列から測ってよい最短の長さ。標本自己相関は平均を引いた時点で
#   bias(ρ̂₁) ≈ −(1 + 4ρ)/n
# のバイアスを持つ。n=9 では ρ=0.32 に対して −0.25 —— **値と同じ大きさ**なので
# 測っても意味が無い (V0 ⑥ で実演)。確定区間は S=9 しか無いので、既定では
# ρ₁ は extraction doc の実測 0.320 を使い、系列からの実測は診断として併記する。
RHO_MIN_SERIES_LEN = 20


def rho1_bias(n: int, rho: float = DEFAULT_RHO1) -> float:
    """平均を引いた長さ n の系列の標本 ρ̂₁ のバイアス ≈ −(1 + 4ρ)/n。

    「S=9 では ρ₁ を測れない」の根拠。`s_eff` の `RHO_MIN_SERIES_LEN` はここから。
    """
    return float("nan") if n < 2 else float(-(1.0 + 4.0 * rho) / n)


def s_eff(weights: Sequence[float],
          *,
          section_series: Optional[Sequence[float]] = None,
          rho1: float = DEFAULT_RHO1,
          nw_max_lag: int = 10,
          min_series_len: int = RHO_MIN_SERIES_LEN) -> SEff:
    """S_eff を 3 通り + Newey-West で出し、**保守側 (min) を `conservative` に置く**。

    設計「ドリフトを見逃す方が、誤って走行前パラメータを動かすより安全」。

    `section_series` は **区間の経路順に並べた長さ S の列** (推奨は成分分解の
    `VarianceComponents.section_series()` = b_s)。**二元配置の残差 (長さ R·S) を
    渡してはいけない** —— 中心化で負の相関が入り S_eff が S を超える。

    系列が `min_series_len` (既定 20) に満たないときは ρ₁ を **測らない**。
    標本 ρ̂₁ のバイアス −(1+4ρ)/n が S=9 では −0.25 と値そのものと同じ大きさで、
    実測 0.320 を入れても ρ̂₁ が負に出る (V0 ⑥ で実演)。そのときは
    ρ_k = ρ₁ᵏ の保守既定を使い、測った ρ̂₁ は `rho1_measured` に併記する。

    `correlated` は「重み補正と相関の両方を掛けた」値 S_eff,w·S_eff,ρ/S。
    設計本文の「相関込み 5.1」(= 8.4 × 5.5 / 9) がこの式。
    """
    w = np.asarray(weights, float)
    s = int(w.size)
    if s == 0:
        nan = float("nan")
        return SEff(0, nan, nan, nan, nan, nan, nan, (), "geometric")

    series, rho1_meas, note = None, float("nan"), ""
    if section_series is not None and len(section_series) >= 3:
        series = np.asarray(section_series, float)
        if series.size != s:
            raise StatsError(
                f"section_series の長さ {series.size} が区間数 {s} と違う。"
                "ρ_k は区間レベルの系列 (b_s) で測る "
                "(二元配置の残差 R·S 本を渡してはいけない)")
        rho1_meas = float(autocorr(series, max_lag=1)[0])

    if series is not None and series.size >= min_series_len:
        rho = autocorr(series, max_lag=max(s - 1, 1))
        source = "measured"
    else:
        rho = geometric_rho(rho1, s)
        source = "geometric"
        if series is not None:
            note = (f"S={s} < {min_series_len} なので ρ₁ は測らず既定 {rho1} を使った "
                    f"(実測 ρ̂₁ = {rho1_meas:+.3f}、"
                    f"この長さのバイアスは {rho1_bias(s, rho1):+.3f})")

    ind = float(s)
    wgt = n_eff_weights(w)
    rho_only = s_eff_rho(s, rho)
    corr = float(wgt * rho_only / s) if s else float("nan")
    # S=9 では nw_max_lag=10 に届かないので NW は S をそのまま返す (縮退した正直な答え)。
    nw = newey_west_neff(series, nw_max_lag) if series is not None else float("nan")

    cand = [v for v in (ind, wgt, rho_only, corr, nw) if np.isfinite(v) and v > 0]
    return SEff(n_sections=s, independent=ind, weighted=wgt, rho_only=rho_only,
                correlated=corr, newey_west=nw,
                conservative=float(min(cand)) if cand else float("nan"),
                rho=tuple(float(v) for v in rho), source=source,
                rho1_measured=rho1_meas, note=note)


def fallback_sigma_run(x_by_section: Sequence[float], weights: Sequence[float],
                       s_eff_value: float) -> float:
    """N<5 の代用 SE。走行内の区間間ばらつきを √S_eff で割る。

    **過大な代用値である。** 区間間ばらつきには時間不変な場所効果 b_s
    (ε_map・弧長ノイズ上振れ) が含まれ、それは走行差では消える。実測でも
    「走行内の区間間 SE 0.0197% vs 走行間差の SE 0.0072%」で 2.7 倍あった
    (実装 #6 の結果 ②)。判定を **通りにくく** する側に外すので保険としては使える
    が、`SigmaRun.estimable` は偽のままにしてある。
    """
    x = np.asarray(x_by_section, float)
    w = np.asarray(weights, float)
    if x.size < 2 or not np.isfinite(s_eff_value) or s_eff_value <= 0:
        return float("nan")
    m = float((w * x).sum() / w.sum())
    var = float((w * (x - m) ** 2).sum() / w.sum()) * x.size / (x.size - 1)
    return float(math.sqrt(var / s_eff_value))
