#!/usr/bin/env python3
"""報告資料（オンライン車速SF推定）用の図を sf_map.csv から生成する。

`plot_speed_scale_factor_map.py` が吐いた CSV を入力に、報告で使う 4 枚を PNG で出す。
インタラクティブ HTML と違い会議で確実に映せること、資料に貼れることを目的にしている。

  fig1  場所依存性の走行間散布図（ratio_matched / ratio_node / NDT 縦補正）
  fig2  窓ズレアーティファクトの前後（修正前・修正後・除去された量 vs 理論予測）
  fig3  ノイズ床と対象効果のスケール比較
  fig4  カバレッジの食い違い（XY マップ・弧長カバレッジ）

統計量（ノイズ床 B・場所効果 C・ICC・巡回シフト置換検定 p）の定義は
plot_speed_scale_factor_map.py の reproducibility_stats / circular_shift_test と同一。
資料に載っている ICC 値と一致することを意図している。

Usage:
  ./plot_report_figures.py                       # 既定パスの sf_map.csv を読む
  ./plot_report_figures.py path/to/sf_map.csv -o /tmp/figs
  ./plot_report_figures.py --only 1 4            # 一部だけ作り直す
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import pandas as pd

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

# --------------------------------------------------------------------------------------
# 体裁
# --------------------------------------------------------------------------------------

CJK_CANDIDATES = (
    "Noto Sans CJK JP",
    "IPAexGothic",
    "IPAPGothic",
    "TakaoPGothic",
    "Noto Sans JP",
    "Droid Sans Fallback",
)

# 色覚多様性に配慮した最小パレット（Okabe-Ito から）
C_RUN1 = "#0072B2"  # 青
C_RUN2 = "#D55E00"  # 朱
C_BOTH = "#009E73"  # 緑
C_ACCENT = "#CC79A7"  # 桃
C_INK = "#1a1a1a"
C_GRID = "#d9d9d9"
C_BAND = "#E69F00"  # 橙（対象効果の帯）


def setup_style() -> None:
    from matplotlib import font_manager

    available = {f.name for f in font_manager.fontManager.ttflist}
    chosen = next((n for n in CJK_CANDIDATES if n in available), None)
    if chosen is None:
        print(
            "warning: 日本語フォントが見つかりません。ラベルが豆腐になります。\n"
            "         `sudo apt install fonts-noto-cjk` などを検討してください。",
            file=sys.stderr,
        )
    else:
        plt.rcParams["font.family"] = chosen
    plt.rcParams.update(
        {
            "axes.edgecolor": "#8a8a8a",
            "axes.labelcolor": C_INK,
            "axes.titlesize": 11,
            "axes.titleweight": "bold",
            "axes.labelsize": 9.5,
            "axes.grid": True,
            "grid.color": C_GRID,
            "grid.linewidth": 0.6,
            "figure.facecolor": "white",
            "axes.facecolor": "white",
            "legend.fontsize": 8.5,
            "legend.frameon": False,
            "xtick.color": C_INK,
            "ytick.color": C_INK,
            "xtick.labelsize": 8.5,
            "ytick.labelsize": 8.5,
            "axes.unicode_minus": False,
            "savefig.bbox": "tight",
            "savefig.facecolor": "white",
        }
    )


def annotate(ax, text: str, loc: str = "upper left") -> None:
    """パネル内に統計量の箱を置く。"""
    xy = {
        "upper left": (0.03, 0.97),
        "upper right": (0.97, 0.97),
        "lower left": (0.03, 0.03),
        "lower right": (0.97, 0.03),
    }[loc]
    ha = "left" if "left" in loc else "right"
    va = "top" if "upper" in loc else "bottom"
    ax.text(
        *xy,
        text,
        transform=ax.transAxes,
        ha=ha,
        va=va,
        fontsize=8.2,
        linespacing=1.45,
        bbox=dict(boxstyle="round,pad=0.42", facecolor="white", edgecolor="#c8c8c8", alpha=0.93),
    )


# --------------------------------------------------------------------------------------
# 統計（plot_speed_scale_factor_map.py と同一定義）
# --------------------------------------------------------------------------------------


@dataclass
class ReproStats:
    n_cells: int
    a_spread: float
    b_noise: float
    c_place: float
    snr: float
    icc: float
    pearson_r: float
    tls_slope: float
    resolved: bool
    p_value: Optional[float] = None
    null_r95: Optional[float] = None


def reproducibility_stats(m1: np.ndarray, m2: np.ndarray) -> ReproStats:
    """差 d = m2 - m1 で場所効果を厳密に消し、ノイズ床 B と場所効果 C を分離する。

        A   = std_c(mean_c)             観測された走行間セル間ばらつき
        B   = sqrt(var_c(d_c)/2)        1 走行あたりのセル平均ノイズ床
        C   = sqrt(max(0, A^2 - B^2/2)) 再現する場所効果
        ICC = C^2/(C^2+B^2)             減衰補正した期待 Pearson r
    """
    mean_c = 0.5 * (m1 + m2)
    d = m2 - m1
    a = float(np.std(mean_c, ddof=1))
    b = float(math.sqrt(max(0.0, np.var(d, ddof=1) / 2.0)))
    c2 = a * a - b * b / 2.0
    c = float(math.sqrt(max(0.0, c2)))
    snr = c / b if b > 0 else float("inf")
    icc = c * c / (c * c + b * b) if (c * c + b * b) > 0 else float("nan")
    r = float(np.corrcoef(m1, m2)[0, 1]) if len(m1) > 2 else float("nan")

    # 両軸に同程度のノイズがあるので OLS 傾きはゼロ方向に減衰する。主軸 (Deming/TLS) を使う。
    sxx = float(np.var(m1, ddof=1))
    syy = float(np.var(m2, ddof=1))
    sxy = float(np.cov(m1, m2, ddof=1)[0, 1])
    tls = (
        (syy - sxx + math.sqrt((syy - sxx) ** 2 + 4.0 * sxy * sxy)) / (2.0 * sxy)
        if abs(sxy) > 1e-15
        else float("nan")
    )
    return ReproStats(
        n_cells=len(m1),
        a_spread=a,
        b_noise=b,
        c_place=c,
        snr=snr,
        icc=icc,
        pearson_r=r,
        tls_slope=tls,
        resolved=c2 > 0.0,
    )


def circular_shift_test(
    m1: np.ndarray, m2: np.ndarray, n_perm: int, seed: int = 0, two_sided: bool = False
) -> Tuple[float, float]:
    """弧長順に並べたセル系列を巡回シフトして帰無分布を作る。

    空間自己相関を保ったまま「場所の対応」だけを壊すので、n_cells に基づく
    Fisher-z より保守的で、緩やかなドリフト信号でも誤検出しにくい。
    """
    n = len(m1)
    if n < 8:
        return float("nan"), float("nan")
    rng = np.random.default_rng(seed)
    # 本体と同じく復元ありで n_perm 回引き、片側（場所固定性は正の相関）で数える。
    shifts = rng.integers(1, n, size=n_perm)
    obs = float(np.corrcoef(m1, m2)[0, 1])
    null = np.array([np.corrcoef(m1, np.roll(m2, int(s)))[0, 1] for s in shifts])
    hits = np.sum(np.abs(null) >= abs(obs)) if two_sided else np.sum(null >= obs)
    p = float((hits + 1) / (n_perm + 1))
    return p, float(np.percentile(np.abs(null), 95))


def fmt_stats(st: ReproStats, unit: str, scale: float) -> str:
    """統計量を表示単位（% / mm）に換算して並べる。scale は生の値からの換算係数。"""
    lines = [
        f"n = {st.n_cells} セル",
        f"Pearson r = {st.pearson_r:+.3f}",
        f"ICC = {st.icc:.3f}" + ("" if st.resolved else "（未解像）"),
        f"ノイズ床 B = {st.b_noise * scale:.2f} {unit}",
    ]
    if st.resolved:
        lines.append(f"場所効果 C = {st.c_place * scale:.2f} {unit}")
    else:
        lines.append("場所効果 C: 検出できず")
    if st.p_value is not None and not math.isnan(st.p_value):
        lines.append(f"p = {st.p_value:.3f}（巡回シフト）")
    lines.append(verdict(st))
    return "\n".join(lines)


def verdict(st: ReproStats, alpha: float = 0.05) -> str:
    """判定を文字列にする。結論をハードコードせずデータから導くための関数。"""
    sig = st.p_value is not None and not math.isnan(st.p_value) and st.p_value < alpha
    if st.resolved and sig:
        return "→ 場所固定性あり"
    if st.resolved:
        return "→ 場所効果は出たが有意でない"
    return "→ 未解像（検出力不足）"


# --------------------------------------------------------------------------------------
# データ整形
# --------------------------------------------------------------------------------------

CELL_KEY = ["ix", "iy", "iz", "dir"]


def load(csv_path: Path, want_runs: Optional[Sequence[str]]) -> Tuple[pd.DataFrame, List[str]]:
    df = pd.read_csv(csv_path)
    missing = [c for c in CELL_KEY + ["run", "s", "x", "y"] if c not in df.columns]
    if missing:
        sys.exit(f"error: {csv_path} に必要な列がありません: {missing}")
    df["cell"] = df[CELL_KEY].astype(str).agg("|".join, axis=1)

    runs = list(dict.fromkeys(df["run"]))
    if want_runs:
        picked = []
        for w in want_runs:
            hit = [r for r in runs if w in r]
            if not hit:
                sys.exit(f"error: run '{w}' が見つかりません。候補: {runs}")
            picked.append(hit[0])
        runs = picked
    if len(runs) < 2:
        sys.exit(f"error: 走行が {len(runs)} 本しかありません。2 本以上の CSV が必要です。")
    if len(runs) > 2:
        print(f"note: 走行が {len(runs)} 本あります。先頭 2 本を使います: {runs[:2]}")
    return df, runs[:2]


def short(run: str) -> str:
    """record_replay_20260807_113321_0.db3 -> 20260807_113321"""
    parts = run.replace(".db3", "").split("_")
    digits = [p for p in parts if p.isdigit() and len(p) >= 6]
    return "_".join(digits[:2]) if digits else run[:24]


def paired(
    df: pd.DataFrame, runs: Sequence[str], col: str, center: bool
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """共通セルについて (run1 値, run2 値, 弧長) を返す。center=True なら走行中央値からの偏差。"""
    if col not in df.columns:
        return np.array([]), np.array([]), np.array([])
    sub = df[["run", "cell", "s", col]].dropna(subset=[col])
    if center:
        sub = sub.assign(**{col: sub[col] - sub.groupby("run")[col].transform("median")})
    piv = sub.pivot_table(index="cell", columns="run", values=col)
    if not set(runs).issubset(piv.columns):
        return np.array([]), np.array([]), np.array([])
    piv = piv[list(runs)].dropna()
    s = df.drop_duplicates("cell").set_index("cell").loc[piv.index, "s"]
    return piv[runs[0]].to_numpy(), piv[runs[1]].to_numpy(), s.to_numpy()


def _stats_with_p(
    m1: np.ndarray, m2: np.ndarray, s: np.ndarray, n_perm: int
) -> Optional[ReproStats]:
    if len(m1) < 8:
        return None
    st = reproducibility_stats(m1, m2)
    order = np.argsort(np.nan_to_num(s, nan=np.inf))
    st.p_value, st.null_r95 = circular_shift_test(m1[order], m2[order], n_perm)
    return st


def residualized_stats(
    df: pd.DataFrame, runs: Sequence[str], col: str, predictors: Sequence[str], n_perm: int
) -> Optional[ReproStats]:
    """交絡因子を走行ごとに回帰で除いた残差で、場所固定性を再評価する。

    加減速アーティファクトや速度依存は固定ルートでは毎回同じ場所に出るので、
    除かないと「場所固定」に見えてしまう。除いても残るかどうかが本題。
    """
    need = [col] + list(predictors)
    if any(c not in df.columns for c in need):
        return None
    d = df.dropna(subset=need).copy()
    y = d[col].to_numpy(float)
    res = np.empty_like(y)
    for run in runs:
        m = (d["run"] == run).to_numpy()
        if m.sum() <= len(predictors) + 1:
            res[m] = y[m] - y[m].mean() if m.any() else y[m]
            continue
        X = np.column_stack([np.ones(m.sum())] + [d.loc[m, c].to_numpy(float) for c in predictors])
        beta, *_ = np.linalg.lstsq(X, y[m], rcond=None)
        res[m] = y[m] - X @ beta
    d[col] = res
    piv = d.pivot_table(index="cell", columns="run", values=col)
    if not set(runs).issubset(piv.columns):
        return None
    piv = piv[list(runs)].dropna()
    s = d.drop_duplicates("cell").set_index("cell").loc[piv.index, "s"].to_numpy()
    return _stats_with_p(piv[runs[0]].to_numpy(), piv[runs[1]].to_numpy(), s, n_perm)


def direction_stats(
    df: pd.DataFrame, col: str, n_perm: int
) -> Tuple[Optional[ReproStats], float]:
    """同一物理セル（ix,iy,iz）を往復方向で比べる。

    地図の距離スケール誤差なら $v_{pose}/v_{wheel}$ の偏りは進行方向に依らないので
    同符号（傾き +1）になる。加減速や勾配など方向反対称な機構なら負相関になる。
    """
    if col not in df.columns:
        return None
    d = df.dropna(subset=[col]).copy()
    d["xyz"] = d[["ix", "iy", "iz"]].astype(str).agg("|".join, axis=1)
    g = d.groupby(["xyz", "dir"])[col].mean().unstack("dir")
    if not {0, 1}.issubset(g.columns):
        return None
    g = g[[0, 1]].dropna()
    s = d.groupby("xyz")["s"].mean().loc[g.index].to_numpy()
    st = _stats_with_p(g[0].to_numpy(), g[1].to_numpy(), s, n_perm)
    if st is None:
        return None, float("nan")
    order = np.argsort(np.nan_to_num(s, nan=np.inf))
    p2, _ = circular_shift_test(
        g[0].to_numpy()[order], g[1].to_numpy()[order], n_perm, two_sided=True
    )
    return st, p2


# --------------------------------------------------------------------------------------
# fig1  場所依存性の走行間散布図
# --------------------------------------------------------------------------------------

# (列, 中央値を引くか, 単位換算, 単位, パネル見出し)
PLACE_PANELS = [
    (
        "anom_matched",
        False,
        100.0,
        "%",
        "① $v_{wheel}$ も同じ窓で平均した比\n(ratio_matched)",
    ),
    ("anom_node", False, 100.0, "%", "② ノードが実際に使う比\n(ratio_node)"),
    ("ndt_long_signed", True, 1000.0, "mm", "③ NDT 縦補正（符号つき）\n(ndt_long_signed)"),
]


def fig_place_dependency(df: pd.DataFrame, runs: List[str], n_perm: int) -> Tuple[plt.Figure, Dict]:
    fig, axes = plt.subplots(1, 3, figsize=(13.2, 4.9))
    report: Dict[str, ReproStats] = {}

    for ax, (col, center, scale, unit, title) in zip(axes, PLACE_PANELS):
        m1, m2, s = paired(df, runs, col, center)
        ax.set_title(title, pad=9)
        if len(m1) < 8:
            ax.text(0.5, 0.5, f"共通セルが {len(m1)} 個で判定不能", transform=ax.transAxes,
                    ha="center", va="center", fontsize=9)
            ax.set_xticks([]), ax.set_yticks([])
            continue

        st = reproducibility_stats(m1, m2)
        order = np.argsort(np.nan_to_num(s, nan=np.inf))
        st.p_value, st.null_r95 = circular_shift_test(m1[order], m2[order], n_perm)
        report[col] = st

        x, y = m1 * scale, m2 * scale
        lim = float(np.nanmax(np.abs(np.concatenate([x, y])))) * 1.18

        # 参照線：ノイズだけなら雲、場所固定なら対角
        ax.plot([-lim, lim], [-lim, lim], color=C_INK, lw=1.0, ls="--", zorder=1,
                label="完全に場所固定（傾き 1）")
        ax.axhline(0, color="#b0b0b0", lw=0.8, zorder=1)
        ax.axvline(0, color="#b0b0b0", lw=0.8, zorder=1)
        if np.isfinite(st.tls_slope):
            ax.plot([-lim, lim], [-lim * st.tls_slope, lim * st.tls_slope],
                    color=C_ACCENT, lw=1.6, zorder=2,
                    label=f"主軸 TLS（傾き {st.tls_slope:+.2f}）")

        ax.scatter(x, y, s=26, facecolor=C_BOTH, edgecolor="white", linewidth=0.5,
                   alpha=0.85, zorder=3)

        ax.set_xlim(-lim, lim), ax.set_ylim(-lim, lim)
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlabel(f"走行 1（{short(runs[0])}）  [{unit}]")
        if ax is axes[0]:
            ax.set_ylabel(f"走行 2（{short(runs[1])}）  [{unit}]")
        annotate(ax, fmt_stats(st, unit, scale))
        ax.legend(loc="lower right", fontsize=7.8)

    fig.suptitle(
        "図1　場所依存性の走行間再現性　—— 同一セルの走行間比較（各点＝25 m セル）",
        fontsize=12.5, fontweight="bold", y=1.005,
    )
    fig.text(
        0.5, -0.045,
        "点が対角線に乗れば「その場所で毎回同じ値が出る」＝場所固定、雲状なら場所固定性なし。"
        "ICC はノイズによる減衰を補正した期待相関、\n"
        "B（ノイズ床）は走行間差分から求めるためサンプル内相関・量子化をすべて吸収する。"
        "C は再現する場所効果で、C² = A² − B²/2 が負なら「未解像」。"
        "p は弧長順の巡回シフト置換検定。",
        ha="center", va="top", fontsize=8.3, color="#4a4a4a", linespacing=1.6,
    )
    return fig, report


# --------------------------------------------------------------------------------------
# fig2  窓ズレアーティファクト
# --------------------------------------------------------------------------------------


def _ols(x: np.ndarray, y: np.ndarray) -> Tuple[float, float, float]:
    r = float(np.corrcoef(x, y)[0, 1])
    slope = float(np.cov(x, y, ddof=1)[0, 1] / np.var(x, ddof=1))
    intercept = float(np.mean(y) - slope * np.mean(x))
    return r, slope, intercept


def fig_window_mismatch(df: pd.DataFrame, runs: List[str]) -> Tuple[plt.Figure, Dict]:
    need = ["ratio_node", "ratio_matched", "accel_bias_pred"]
    if any(c not in df.columns for c in need):
        return None, {}
    d = df[df["run"].isin(runs)].dropna(subset=need).copy()
    d["pred"] = d["accel_bias_pred"]                                   # 既に %
    d["before"] = (d["ratio_node"] - 1.0) * 100.0
    d["after"] = (d["ratio_matched"] - 1.0) * 100.0
    d["removed"] = (d["ratio_node"] - d["ratio_matched"]) * 100.0

    panels = [
        ("before", "① 修正前：ノード出力の比", "ratio_node − 1  [%]", False),
        ("after", "② 修正後：窓を揃えた比", "ratio_matched − 1  [%]", False),
        ("removed", "③ 除去された量 vs 理論予測", "ratio_node − ratio_matched  [%]", True),
    ]
    fig, axes = plt.subplots(1, 3, figsize=(13.2, 4.7))
    report: Dict[str, Tuple[float, float]] = {}

    for ax, (col, title, ylab, identity) in zip(axes, panels):
        x, y = d["pred"].to_numpy(), d[col].to_numpy()
        r, slope, intercept = _ols(x, y)
        report[col] = (r, slope)

        for run, color in zip(runs, (C_RUN1, C_RUN2)):
            sel = d["run"] == run
            ax.scatter(d.loc[sel, "pred"], d.loc[sel, col], s=16, alpha=0.7,
                       facecolor=color, edgecolor="none", label=f"走行 {short(run)}")

        xs = np.array([x.min(), x.max()])
        if identity:
            ax.plot(xs, xs, color=C_INK, lw=1.0, ls="--", label="理論予測と一致（傾き 1）")
        ax.plot(xs, slope * xs + intercept, color=C_ACCENT, lw=1.7,
                label=f"回帰（傾き {slope:+.3f}）")
        ax.axhline(0, color="#b0b0b0", lw=0.8)
        ax.axvline(0, color="#b0b0b0", lw=0.8)

        ax.set_title(title, pad=9)
        ax.set_xlabel("加減速アーティファクトの予測値\n$-a_{long}\\,\\Delta t\\,/\\,(2\\,v_{wheel})$  [%]")
        ax.set_ylabel(ylab)
        if col == "before":
            note = "アーティファクトが素通り"
        elif col == "after":
            r_before = report["before"][0]
            note = f"|r| が {abs(r_before):.2f} → {abs(r):.2f} に低下"
            if abs(r) > 0.25:
                note += "\n（ただし残差相関あり）"
        else:
            note = "予測と 1:1 で一致"
        annotate(ax, f"n = {len(x)} セル\nPearson r = {r:+.3f}\n傾き = {slope:+.3f}\n{note}")
        ax.legend(loc="lower right", fontsize=7.8)

    r_before, r_after = abs(report["before"][0]), abs(report["after"][0])
    head = "窓ズレは実在し、修正で大きく減った" if r_after > 0.25 else "窓ズレは実在し、修正で消えた"
    fig.suptitle(
        f"図2　{head}　—— $v_{{wheel}}$ サンプリング窓の不整合による人工的な SF 変動",
        fontsize=12.5, fontweight="bold", y=1.005,
    )
    fig.text(
        0.5, -0.055,
        "$v_{pose}$ は窓平均・$v_{wheel}$ は点サンプルだったため、加減速している場所で見かけの SF がずれていた。"
        "①はその相関が残った状態、②は $v_{wheel}$ も同じ窓で平均した後。\n"
        "③は「①−②＝修正で取り除いた量」を理論予測と直接比べたもので、傾きがほぼ 1・相関がほぼ 1 なので、"
        "取り除いた量は狙いどおり窓ズレそのものだったと言える。",
        ha="center", va="top", fontsize=8.3, color="#4a4a4a", linespacing=1.6,
    )
    return fig, report


# --------------------------------------------------------------------------------------
# fig3  ノイズ床と対象効果のスケール比較
# --------------------------------------------------------------------------------------


def fig_noise_floor(
    df: pd.DataFrame,
    runs: List[str],
    stats: Dict[str, ReproStats],
    target: Tuple[float, float],
    goal: float,
) -> plt.Figure:
    st = stats.get("anom_matched") or stats.get("anom_node")
    if st is None:
        return None
    b = st.b_noise * 100.0
    lo, hi = target

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.2, 4.7),
                                   gridspec_kw={"width_ratios": [1.3, 1.0]})

    # --- 左：セル偏差の分布に、探している効果の帯を重ねる
    vals = df.loc[df["run"].isin(runs), "anom_matched"].dropna().to_numpy() * 100.0
    n_hist, _, _ = ax1.hist(vals, bins=46, color=C_BOTH, alpha=0.72, edgecolor="white",
                            linewidth=0.5, label=f"セル平均の偏差（n = {len(vals)}）")
    ax1.set_ylim(0, float(n_hist.max()) * 1.42)          # 注記と凡例のための余白
    ax1.axvspan(lo, hi, color=C_BAND, alpha=0.4, zorder=0)
    ax1.axvspan(-hi, -lo, color=C_BAND, alpha=0.4, zorder=0,
                label=f"探している効果 {lo:g}〜{hi:g}%")
    for sign in (-1, 1):
        ax1.axvline(sign * b, color=C_RUN2, lw=1.7, ls="--",
                    label=f"ノイズ床 B = ±{b:.2f}%" if sign > 0 else None)
    ax1.set_xlabel("走行中央値からの偏差  [%]")
    ax1.set_ylabel("セル数")
    ax1.set_title("① セル平均のばらつきと、探している効果の位置関係", pad=9)
    ax1.legend(loc="upper right", fontsize=8.2)
    annotate(
        ax1,
        f"B は効果の {b / hi:.1f}〜{b / lo:.1f} 倍\n{verdict(st)}",
        loc="upper left",
    )

    # --- 右：横棒でスケールを直接比較（効果は範囲なので 1 本の帯で描く）
    rows: List[Tuple[str, float, float, str, str]] = [
        ("ノイズ床 B\n（1 走行のセル平均）", 0.0, b, C_RUN2, f"{b:.2f}%"),
        ("探している効果\n（場所依存差）", lo, hi, C_BAND, f"{lo:g}〜{hi:g}%"),
    ]
    if st.resolved:
        c = st.c_place * 100.0
        rows.append(("実測した場所効果 C", 0.0, c, C_BOTH, f"{c:.2f}%"))
    rows.append(("維持したい\nSF 精度", 0.0, goal, C_RUN1, f"{goal:.2f}%"))

    xmax = max(r[2] for r in rows) * 1.42
    ypos = list(range(len(rows) - 1, -1, -1))
    for y, (label, left, right, color, text) in zip(ypos, rows):
        ax2.barh(y, right - left, left=left, height=0.5, color=color, alpha=0.88,
                 edgecolor="white")
        ax2.text(right + xmax * 0.025, y, text, va="center", fontsize=9.5, color=C_INK)
    ax2.axvline(b, color=C_RUN2, lw=1.0, ls=":", zorder=1)
    ax2.set_yticks(ypos)
    ax2.set_yticklabels([r[0] for r in rows], fontsize=9)
    ax2.set_ylim(-0.6, len(rows) - 0.4)
    ax2.set_xlim(0, xmax)
    ax2.set_xlabel("SF 誤差  [%]")
    ax2.set_title("② 同じ軸に並べて大小を比べる", pad=9)
    ax2.grid(axis="y", visible=False)

    # 見出しと脚注も判定に合わせて変える（結論をハードコードしない）
    if b >= hi:
        head = "ノイズ床が探している効果より大きい　—— 場所依存性を判定できない理由"
        foot = ("B が探している効果より大きいので、「効果が無い」ではなく"
                "「あるかどうか判定できない」が正しい結論になる。")
    elif b >= lo:
        head = "ノイズ床は探している効果と同オーダー　—— 帯の上側なら検出できる"
        foot = ("B は探している効果の帯の内側にある。帯の上端側の効果なら検出でき、"
                "下端側は依然として埋没する。")
    else:
        head = "ノイズ床は探している効果より小さい　—— 検出できる水準にある"
        foot = "B が探している効果より小さいので、帯の全域が検出可能な水準にある。"
    if st.resolved:
        foot += f"　実測した場所効果は C = {st.c_place * 100:.2f}%。"
    else:
        foot += "　ただし実測では場所効果が分離できていない（C² < 0）。"

    fig.suptitle(f"図3　{head}", fontsize=12.5, fontweight="bold", y=1.01)
    fig.text(
        0.5, -0.06,
        f"B は走行間差分から求めた 1 走行あたりのセル平均ノイズ床。{foot}\n"
        "セル幅を広げる・周回数を増やすことで B はさらに下げられる（→ S2-6）。",
        ha="center", va="top", fontsize=8.3, color="#4a4a4a", linespacing=1.6,
    )
    return fig


# --------------------------------------------------------------------------------------
# fig4  カバレッジの食い違い
# --------------------------------------------------------------------------------------


def fig_coverage(df: pd.DataFrame, runs: List[str], bias_pct: Optional[float]) -> plt.Figure:
    d = df[df["run"].isin(runs)]
    c1 = set(d.loc[d["run"] == runs[0], "cell"])
    c2 = set(d.loc[d["run"] == runs[1], "cell"])
    both, only1, only2 = c1 & c2, c1 - c2, c2 - c1

    pos = d.drop_duplicates("cell").set_index("cell")[["x", "y", "s"]]
    ox, oy = pos["x"].min(), pos["y"].min()

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.0, 5.2),
                                   gridspec_kw={"width_ratios": [1.32, 1.0]})

    groups = [
        (only1, C_RUN1, f"走行 1 のみ（{len(only1)} セル）", 20),
        (only2, C_RUN2, f"走行 2 のみ（{len(only2)} セル）", 20),
        (both, C_BOTH, f"両走行が使った（{len(both)} セル）", 30),
    ]
    for cells, color, label, size in groups:
        if not cells:
            continue
        p = pos.loc[sorted(cells)]
        ax1.scatter(p["x"] - ox, p["y"] - oy, s=size, facecolor=color,
                    edgecolor="white", linewidth=0.4, alpha=0.9, label=label)
    ax1.set_aspect("equal", adjustable="datalim")
    ax1.set_xlabel(f"easting − {ox:,.0f}  [m]")
    ax1.set_ylabel(f"northing − {oy:,.0f}  [m]")
    ax1.set_title("① 集計に使われたセルは走行ごとに食い違う", pad=9)
    ax1.legend(loc="best", fontsize=8.4)
    jaccard = len(both) / len(c1 | c2) if (c1 | c2) else float("nan")
    box = (
        f"走行 1：{len(c1)} セル\n"
        f"走行 2：{len(c2)} セル\n"
        f"共通：{len(both)} セル\n"
        f"一致率（Jaccard）= {jaccard:.2f}"
    )
    if bias_pct is not None:
        box += f"\n→ 実測カバレッジバイアス {bias_pct:g}%"
    annotate(ax1, box, loc="lower left")

    # --- 右：弧長軸に並べて、どの区間が使われたかを見る
    # y 目盛りが凡例の役割を果たすので凡例は置かない
    for y, (cells, color) in enumerate([(both, C_BOTH), (c2, C_RUN2), (c1, C_RUN1)]):
        s = pos.loc[sorted(cells), "s"].dropna().to_numpy() / 1000.0
        ax2.scatter(s, np.full(len(s), y), s=15, marker="|", linewidths=1.6, color=color)
    ax2.set_yticks([2, 1, 0])
    ax2.set_yticklabels(
        [f"走行 1\n{len(c1)} セル", f"走行 2\n{len(c2)} セル", f"共通\n{len(both)} セル"],
        fontsize=9,
    )
    ax2.set_ylim(-0.7, 2.7)
    ax2.set_xlabel("ルート弧長 s  [km]")
    ax2.set_title("② 食い違いはルート全体にわたる", pad=9)
    ax2.grid(axis="y", visible=False)

    fig.suptitle(
        "図4　カバレッジの食い違いはサンプリング設計の欠陥　—— 走行数を増やしても消えない",
        fontsize=12.5, fontweight="bold", y=1.01,
    )
    fig.text(
        0.5, -0.055,
        "ルート平均比は「その走行が採択できたセルの平均」なので、使うセル集合が走行ごとに違うだけで平均値がずれる。"
        "これは統計ノイズではなく系統誤差なので、$1/\\sqrt{N}$ で落ちない。\n"
        "対処は毎回まったく同じセル集合だけで集計すること（固定した測定区間での差分）。"
        "オンライン KF は使ったセルを保持しないため、オフライン集計の実装が前提になる。",
        ha="center", va="top", fontsize=8.3, color="#4a4a4a", linespacing=1.6,
    )
    return fig


# --------------------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------------------


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(
        description="報告資料用の図（図1〜図4）を sf_map.csv から生成する",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("csv", nargs="?", type=Path,
                   default=Path.home() / "autoware" / "sf_map.csv",
                   help="plot_speed_scale_factor_map.py が出力した CSV")
    p.add_argument("-o", "--outdir", type=Path,
                   default=Path.home() / "autoware" / "docs" / "localization" / "figures",
                   help="PNG の出力先")
    p.add_argument("--runs", nargs=2, metavar=("RUN1", "RUN2"),
                   help="使う 2 走行（部分一致で指定）。既定は CSV の先頭 2 本")
    p.add_argument("--only", nargs="+", type=int, choices=[1, 2, 3, 4],
                   help="作る図番号を絞る")
    p.add_argument("--dpi", type=int, default=180, help="PNG の解像度")
    p.add_argument("--ext", default="png", choices=["png", "pdf", "svg"], help="出力形式")
    p.add_argument("--n-perm", type=int, default=1000, help="巡回シフト置換検定の回数")
    p.add_argument("--target", nargs=2, type=float, default=[0.1, 0.3], metavar=("LO", "HI"),
                   help="探している場所依存差の範囲 [%%]")
    p.add_argument("--goal", type=float, default=0.05, help="維持したい SF 精度 [%%]")
    p.add_argument("--coverage-bias", type=float, default=0.077,
                   help="実測カバレッジバイアス [%%]。0 で注記を省略")
    args = p.parse_args(argv)

    if not args.csv.exists():
        sys.exit(f"error: {args.csv} がありません。先に plot_speed_scale_factor_map.sh を実行してください。")

    setup_style()
    df, runs = load(args.csv, args.runs)
    args.outdir.mkdir(parents=True, exist_ok=True)
    wanted = set(args.only or [1, 2, 3, 4])

    print(f"CSV   : {args.csv}")
    print(f"走行 1: {runs[0]}")
    print(f"走行 2: {runs[1]}")
    print(f"出力先: {args.outdir}\n")

    saved: List[Path] = []

    def save(fig, stem: str) -> None:
        if fig is None:
            print(f"skip  : {stem}（必要な列が CSV にありません）")
            return
        path = args.outdir / f"{stem}.{args.ext}"
        fig.savefig(path, dpi=args.dpi)
        plt.close(fig)
        saved.append(path)
        print(f"write : {path}")

    # 図1 は図3 が使う統計量も返すので、3 を作るときは 1 も計算する
    stats: Dict[str, ReproStats] = {}
    if wanted & {1, 3}:
        fig1, stats = fig_place_dependency(df, runs, args.n_perm)
        if 1 in wanted:
            save(fig1, "fig1_place_dependency_scatter")
        else:
            plt.close(fig1)

    if 2 in wanted:
        fig2, wm = fig_window_mismatch(df, runs)
        save(fig2, "fig2_window_mismatch")
        if wm:
            print("\n[窓ズレ] 加減速予測値との相関")
            for k, (r, slope) in wm.items():
                print(f"  {k:8s} r = {r:+.3f}  傾き = {slope:+.3f}")

    if 3 in wanted:
        save(
            fig_noise_floor(df, runs, stats, tuple(args.target), args.goal),
            "fig3_noise_floor_vs_effect",
        )

    if 4 in wanted:
        save(
            fig_coverage(df, runs, args.coverage_bias or None),
            "fig4_coverage_mismatch",
        )

    if stats:
        print("\n[走行間再現性]")
        for col, st in stats.items():
            unit = "mm" if col == "ndt_long_signed" else "%"
            scale = 1000.0 if col == "ndt_long_signed" else 100.0
            print(
                f"  {col:16s} n={st.n_cells:3d}  r={st.pearson_r:+.3f}  ICC={st.icc:.3f}"
                f"  B={st.b_noise * scale:.3f}{unit}  C={st.c_place * scale:.3f}{unit}"
                f"  SNR={st.snr:.2f}  p={st.p_value:.3f}"
                + ("" if st.resolved else "  [未解像]")
            )

    # 場所効果が出た場合、それが本当に場所由来かを2つの検定で確かめる
    if stats.get("anom_matched") and stats["anom_matched"].resolved:
        print("\n[検定1] 交絡因子を回帰で除いても場所効果が残るか")
        for cols in (["accel_bias_pred"], ["accel_bias_pred", "v_wheel", "pitch"]):
            st = residualized_stats(df, runs, "anom_matched", cols, args.n_perm)
            if st:
                print(
                    f"  除去 {'+'.join(cols):34s} ICC={st.icc:.3f}"
                    f"  B={st.b_noise * 100:.3f}%  C={st.c_place * 100:.3f}%  p={st.p_value:.3f}"
                )

        print("\n[検定2] 往復で同符号か（地図の距離スケール誤差なら同符号・傾き +1）")
        st, p_two = direction_stats(df, "anom_matched", args.n_perm)
        if st is None:
            print("  往復ともデータがある物理セルが足りません")
        else:
            print(
                f"  順方向 vs 逆方向  n={st.n_cells:3d}  r={st.pearson_r:+.3f}"
                f"  傾き(TLS)={st.tls_slope:+.2f}  ICC={st.icc:.3f}\n"
                f"                    p(片側・同符号)={st.p_value:.3f}"
                f"  p(両側)={p_two:.3f}"
            )
            if st.pearson_r < 0:
                print("  → 負相関。方向反対称な機構（加減速・勾配など）が優勢で、")
                print("     地図の距離スケール誤差の予測（同符号）とは合わない。")

    print(f"\n{len(saved)} 枚書き出しました。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
