#!/usr/bin/env python3
"""sf_wear_trend.py — キャンペーンの経時トレンドを読む（段差・摩耗・日内ドリフト）。

資料: docs/localization/campaign/campaign_result_evaluation.md

`sf_decide.py` が **1 回の判定**（ベースライン対判定群）を出すのに対し、本スクリプトは
**半年の並び**を出す。`sfagg/report.py` の 4 図はすべて「1 回の判定」のための図で、
経時トレンドを見る図が無かった。

**bag は要らない。** 入力は `results/campaigns/<name>/` 一式だけ。

    python3 sf_wear_trend.py --campaign results/campaigns/odaiba_halfyear_j6_15 \
        --odometer results/campaigns/odaiba_halfyear_j6_15/odometer.csv \
        --event 2026-08-04

出す 8 図:

    ① 日平均 x̄ の時系列（区間別）+ イベント線 + 期間別の回帰直線
    ② x̄ 対 **累積走行距離** + 公称摩耗 −0.05 %/1,000 km の参照線   ← 摩耗の主張そのもの
    ③ 日次 σ̂ と累積 σ̂ + c(N)                                       ← 窓依存（累積は日内の約 3 倍）
    ④ 日内偏差 (x̂ − 日平均) 対 経過時間                            ← 暖機ドリフト
    ⑤ Δ の時系列とデッドバンド                                      ← 母集団バグの検出も兼ねる
    ⑥ 段差を「%」と「絶対量」の 2 軸で                              ← 原因の型の識別子
    ⑦ NDT 品質の時系列                                              ← 環境要因の独立な証人
    ⑧ 路面判定の内訳と走行数

**摩耗を語るなら横軸は暦日ではなく走行距離。** `--odometer` が無いときは暦日で描き、
図にその旨を明記する（`run.json` に `odometer_km_start` があればそちらを自動で使う）。

**季節気温を暦日と同居させない**（結果評価 §G）。日付・地図エポックと交絡していて摩耗の
傾きを食う。**ただし前後で符号が反転する 2 区間をまたぐ共通係数なら分離できる**
（2026-10-13 改訂、`wear_slope_temperature_confound.md`）。βT ≈ +0.09 %/10K は実在し車輪側。
"""

from __future__ import annotations

import argparse
import csv
import datetime as _dt
import sys
from pathlib import Path
from typing import Optional, Sequence

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from sfagg import report as sfrep  # noqa: E402
from sfagg import wear as sfw  # noqa: E402

INK, ACCENT, WARN, BAND = sfrep.INK, sfrep.ACCENT, sfrep.WARN, sfrep.BAND
SECTION_COLORS = ("#1f77b4", "#d62728", "#2ca02c", "#9467bd", "#ff7f0e")
NOMINAL_WEAR_PCT_PER_MM = -0.05      # 公称摩耗 [%/1,000 km]（wear_sf_validation.md）


# ---------------------------------------------------------------------------
# 図
# ---------------------------------------------------------------------------
def _mark_events(ax, events: Sequence[str], swaps: Sequence[str], as_date=True) -> None:
    for i, e in enumerate(events):
        x = _dt.date.fromisoformat(e) if as_date else e
        ax.axvline(x, color=WARN, lw=1.4, ls="-",
                   label="整備イベント" if i == 0 else None)
    for i, e in enumerate(swaps):
        x = _dt.date.fromisoformat(e) if as_date else e
        ax.axvline(x, color="#888888", lw=1.0, ls=":",
                   label="vehicle_id 変更" if i == 0 else None)


def fig_trend(sections, passes, events, swaps, segments):
    """① 日平均 x̄ の時系列。区間ごとに色を分け、期間別の回帰直線を重ねる。"""
    fig, ax = plt.subplots(figsize=(10.0, 4.6))
    for c, sec in zip(SECTION_COLORS, sections):
        dm = sfw.daily_means(passes, section=sec)
        if not dm:
            continue
        ax.plot([d for d, _, _ in dm], [m for _, m, _ in dm], "o-", color=c, ms=3.5,
                lw=0.8, alpha=0.85, label=f"{sec}（{len(dm)} 日）")
        for (lo, hi) in segments:
            pts = [(d, m) for d, m, _ in dm if lo <= d.isoformat() <= hi]
            if len(pts) < 3:
                continue
            x0 = _dt.date.fromisoformat(lo)
            f = sfw.ols([(d - x0).days for d, _ in pts], [m for _, m in pts])
            if not f:
                continue
            mx = sum((d - x0).days for d, _ in pts) / len(pts)
            my = sum(m for _, m in pts) / len(pts)
            ends = [pts[0][0], pts[-1][0]]
            ax.plot(ends, [my + f.slope * ((e - x0).days - mx) for e in ends],
                    color=c, lw=2.0, ls="--", alpha=0.65)
    _mark_events(ax, events, swaps)
    ax.set_ylabel(r"日平均 $\bar{x}$", color=INK)
    ax.set_title("① 日平均 $\\bar{x}$ の時系列（破線 = 区間ごと・期間ごとの回帰）",
                 fontsize=11, color=INK, loc="left")
    ax.grid(color="#eeeeee")
    ax.set_axisbelow(True)
    ax.legend(fontsize=8, frameon=False, ncol=3)
    fig.autofmt_xdate()
    fig.tight_layout()
    return fig


def _daily_with_temp(passes, section):
    """区間ごとの (日, 日平均 x̂, 日平均気温)。気温の無い通過は落とす。"""
    acc: dict = {}
    for p in passes:
        if p.section_id != section or p.temp_c is None:
            continue
        acc.setdefault(p.day, []).append(p)
    out = []
    for day, v in sorted(acc.items()):
        out.append((_dt.date.fromisoformat(day),
                    sum(q.x_hat for q in v) / len(v),
                    sum(q.temp_c for q in v) / len(v)))
    return out


def _frozen_beta_t(campaign):
    """`policy.yaml` の `population.temperature_correction`（無ければ None）。"""
    import yaml                                         # noqa: PLC0415

    p = Path(campaign) / "policy.yaml"
    if not p.exists():
        return None
    try:
        doc = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
    except (OSError, yaml.YAMLError):
        return None
    tc = (doc.get("population") or {}).get("temperature_correction")
    return tc if isinstance(tc, dict) and tc.get("beta_t_per_k") is not None else None


def _draw_distance(ax, sections, passes, odo, events, segments, *, legend=True):
    """② の 1 パネルぶん。生と補正後で同じ描き方をするために切り出してある。"""
    nominal = NOMINAL_WEAR_PCT_PER_MM / 100.0 / 1000.0      # [1/km]
    drew_nominal = False
    for c, sec in zip(SECTION_COLORS, sections):
        dm = sfw.daily_means(passes, section=sec)
        if not dm:
            continue
        ax.plot([odo.km(d) for d, _, _ in dm], [m for _, m, _ in dm], "o", color=c,
                ms=3.5, alpha=0.85, label=sec)
        for (lo, hi) in segments:
            pts = [(odo.km(d), m) for d, m, _ in dm if lo <= d.isoformat() <= hi]
            if len(pts) < 3:
                continue
            f = sfw.ols([x for x, _ in pts], [y for _, y in pts])
            if not f:
                continue
            mx = sum(x for x, _ in pts) / len(pts)
            my = sum(y for _, y in pts) / len(pts)
            xs = [min(x for x, _ in pts), max(x for x, _ in pts)]
            fit = [my + f.slope * (x - mx) for x in xs]
            ax.plot(xs, fit, color=c, lw=2.0, ls="--")
            # **公称摩耗は実測の回帰と同じ始点から引く。** 浮かせた 1 本だと
            # 始点が恣意的なうえ、比べたい相手と起点が揃わないので傾きを目で比較できない。
            ax.plot(xs, [fit[0], fit[0] + nominal * (xs[1] - xs[0])], color=c, lw=1.3,
                    ls=":", alpha=0.75,
                    label=(f"同じ始点からの公称摩耗 {NOMINAL_WEAR_PCT_PER_MM:+.2f} %/1,000 km"
                           if not drew_nominal else None))
            drew_nominal = True
    for i, e in enumerate(events):
        ax.axvline(odo.km(_dt.date.fromisoformat(e)), color=WARN, lw=1.4,
                   label="整備イベント" if i == 0 else None)
    ax.set_xlabel("累積走行距離 [km]（t2_status.total_distance）", color=INK)
    ax.set_ylabel(r"日平均 $\bar{x}$", color=INK)
    ax.grid(color="#eeeeee")
    ax.set_axisbelow(True)
    if legend:
        # 参照線が図の下部を横切るので、凡例は軸の外に出す。
        ax.legend(fontsize=8, frameon=False, ncol=5, loc="upper center",
                  bbox_to_anchor=(0.5, -0.16))


def _no_odometer(ax):
    ax.text(0.5, 0.5, "オドメーターが無いので描けない\n（--odometer を渡すか、"
                      "run.json に odometer_km_start を入れる）",
            ha="center", va="center", transform=ax.transAxes, color=WARN)
    ax.set_axis_off()


def fig_distance(sections, passes, odo, events, segments):
    """② x̄ 対 累積走行距離。公称摩耗の傾きを参照線として重ねる。"""
    fig, ax = plt.subplots(figsize=(10.0, 4.6))
    if odo is None:
        _no_odometer(ax)
        return fig
    _draw_distance(ax, sections, passes, odo, events, segments)
    ax.set_title("② $\\bar{x}$ 対 累積走行距離 — 摩耗はここで見る", fontsize=11,
                 color=INK, loc="left")
    fig.tight_layout()
    return fig


def fig_distance_tcorr(sections, passes, odo, events, segments, tc):
    """②b 気温補正の前後。**摩耗の傾きはここでしか読めない。**

    生のままだと季節昇温 15.4 K × βT が摩耗と同じ大きさで逆符号に乗るので、前半の
    傾きが公称摩耗と逆向きに出る（`wear_slope_temperature_confound.md` §4）。
    上下で同じ描き方・同じ軸にして、**補正が何を動かしたか**だけが見えるようにする。
    """
    fig, axes = plt.subplots(2, 1, figsize=(10.0, 8.4), sharex=True)
    if odo is None:
        for ax in axes:
            _no_odometer(ax)
        return fig
    _draw_distance(axes[0], sections, passes, odo, events, segments, legend=False)
    axes[0].set_title("②b-1 生（気温補正なし）— 前半が公称摩耗と逆向きに出る",
                      fontsize=11, color=INK, loc="left")
    axes[0].set_xlabel("")
    _draw_distance(axes[1], sections, tc["passes"], odo, events, segments)
    axes[1].set_title(f"②b-2 気温補正後 — βT {tc['beta_t_pct_10k']:+.4f} %/10K"
                      f"（{tc['label']}）, $T_{{ref}}$ {tc['t_ref_c']:.1f} ℃",
                      fontsize=11, color=INK, loc="left")
    fig.tight_layout()
    return fig


def fig_sigma(sigma, events, swaps):
    """③ 日次 σ̂ と累積 σ̂ と c(N)。**どちらの窓かを取り違えないための図。**"""
    groups = sorted(set(sigma["cumulative"]) | set(sigma["daily"]))
    fig, axes = plt.subplots(len(groups) or 1, 1, figsize=(10.0, 3.1 * (len(groups) or 1)),
                             squeeze=False)
    for ax, g in zip(axes[:, 0], groups):
        cum = sorted(sigma["cumulative"].get(g, {}).items())
        day = sorted(sigma["daily"].get(g, {}).items())
        f = lambda rows, k: ([_dt.date.fromisoformat(d) for d, _ in rows],      # noqa: E731
                             [v[k] * 100 for _, v in rows if v[k] is not None])
        if cum:
            x, y = f(cum, "sigma")
            ax.plot(x, y, "-", color=ACCENT, lw=1.4, label=r"累積 $\hat{\sigma}$（その日まで）")
            x, y = f(cum, "c_n")
            ax.plot(x, y, color=INK, lw=1.0, ls="--", label="$c(N)$")
        if day:
            x, y = f(day, "sigma")
            ax.plot(x, y, "o", color=WARN, ms=3.0, label=r"日次 $\hat{\sigma}$（その日だけ）")
        _mark_events(ax, events, swaps)
        ax.set_ylabel(r"$\hat{\sigma}$ [%]", color=INK)
        ax.set_title(f"③ {g}: 累積 $\\hat{{\\sigma}}$ と日次 $\\hat{{\\sigma}}$"
                     f"（累積には日間変動と摩耗ドリフトが乗る）",
                     fontsize=10, color=INK, loc="left")
        ax.grid(color="#eeeeee")
        ax.set_axisbelow(True)
        ax.legend(fontsize=8, frameon=False, ncol=4)
    fig.autofmt_xdate()
    fig.tight_layout()
    return fig


def fig_within_day(passes):
    """④ 日内偏差 (x̂ − 日平均) 対 経過時間。色は日内の気温偏差。"""
    by: dict[tuple[str, str, str], list] = {}
    for p in passes:
        if p.mid is not None:
            by.setdefault((p.group, p.day, p.section_id), []).append(p)
    xs, ys, cs = [], [], []
    for v in by.values():
        if len(v) < 3:
            continue
        v = sorted(v, key=lambda r: r.mid)
        t0 = v[0].mid
        mins = [(r.mid - t0).total_seconds() / 60.0 for r in v]
        mx = sum(r.x_hat for r in v) / len(v)
        mm = sum(mins) / len(mins)
        temps = [r.temp_c for r in v]
        mt = (sum(t for t in temps if t is not None)
              / max(1, sum(1 for t in temps if t is not None)))
        for m, r, t in zip(mins, v, temps):
            xs.append(m - mm)
            ys.append((r.x_hat - mx) * 100)
            cs.append((t - mt) if t is not None else 0.0)
    fig, ax = plt.subplots(figsize=(10.0, 4.0))
    if xs:
        sc = ax.scatter(xs, ys, c=cs, cmap="coolwarm", s=14, alpha=0.8)
        fig.colorbar(sc, ax=ax, label="日内の気温偏差 [K]")
        f = sfw.ols(xs, ys)
        if f:
            lo, hi = min(xs), max(xs)
            my = sum(ys) / len(ys)
            mxx = sum(xs) / len(xs)
            ax.plot([lo, hi], [my + f.slope * (lo - mxx), my + f.slope * (hi - mxx)],
                    color=INK, lw=1.8,
                    label=f"{f.slope * 60:+.4f} %/h（t={f.t:+.1f}、n={f.n}）")
            ax.legend(fontsize=9, frameon=False)
    ax.axhline(0, color="#cccccc", lw=0.8)
    ax.set_xlabel("その日の中央時刻からの経過 [分]", color=INK)
    ax.set_ylabel(r"$\hat{x}$ − 日平均 [%]", color=INK)
    ax.set_title("④ 日内偏差 — 暖機ドリフト（日平均を引くので季節・地図・摩耗は落ちる）",
                 fontsize=11, color=INK, loc="left")
    ax.grid(color="#eeeeee")
    ax.set_axisbelow(True)
    fig.tight_layout()
    return fig


def fig_delta(delta, frozen, events, swaps):
    """⑤ Δ の時系列とデッドバンド。**全日同値なら母集団バグ**（§H）。"""
    groups = sorted(delta)
    fig, axes = plt.subplots(len(groups) or 1, 1, figsize=(10.0, 3.1 * (len(groups) or 1)),
                             squeeze=False)
    for ax, g in zip(axes[:, 0], groups):
        rows = sorted(delta[g].items())
        x = [_dt.date.fromisoformat(d) for d, _ in rows]
        y = [v["delta"] * 100 for _, v in rows]
        band = [(v["dead_band"] or 0) * 100 for _, v in rows]
        ax.fill_between(x, [-b for b in band], band, color=BAND, alpha=0.35,
                        label=r"デッドバンド $\pm k\sigma_{eff}$")
        ax.plot(x, y, "-", color=ACCENT, lw=1.4, label=r"$\Delta$")
        ax.axhline(0, color="#cccccc", lw=0.8)
        _mark_events(ax, events, swaps)
        fz = (frozen.get(g) or {}).get("frozen")
        note = "  ← 全日同値（母集団バグの疑い）" if fz else ""
        ax.set_ylabel(r"$\Delta$ [%]", color=INK)
        ax.set_title(f"⑤ {g}: $\\Delta$ の時系列{note}", fontsize=10,
                     color=WARN if fz else INK, loc="left")
        ax.grid(color="#eeeeee")
        ax.set_axisbelow(True)
        ax.legend(fontsize=8, frameon=False, ncol=4)
    fig.autofmt_xdate()
    fig.tight_layout()
    return fig


def fig_step_identity(steps, lengths, identity):
    """⑥ 段差を「%」と「絶対量」の 2 軸で並べる。**原因の型の識別子**（§C）。"""
    secs = [s for s in steps if steps[s] is not None and s in lengths]
    fig, axes = plt.subplots(1, 2, figsize=(10.0, 3.6))
    for ax, (vals, unit, title) in zip(axes, (
            ([steps[s].delta * 100 for s in secs], "%", "段差（%）"),
            ([steps[s].delta * lengths[s] * 1000 for s in secs], "mm", "段差（絶対量）"))):
        bars = ax.bar([f"{s}\n{lengths[s]:.0f} m" for s in secs], vals,
                      color=[c for c, _ in zip(SECTION_COLORS, secs)], alpha=0.85)
        for b, v in zip(bars, vals):
            ax.annotate(f"{v:+.3f}{unit}" if unit == "%" else f"{v:+.0f} {unit}",
                        (b.get_x() + b.get_width() / 2, v), ha="center",
                        va="top" if v < 0 else "bottom", fontsize=9, color=INK,
                        textcoords="offset points", xytext=(0, -4 if v < 0 else 4))
        ax.axhline(0, color="#cccccc", lw=0.8)
        ax.margins(y=0.18)
        ax.set_title(title, fontsize=10, color=INK, loc="left")
        ax.grid(axis="y", color="#eeeeee")
        ax.set_axisbelow(True)
    fig.suptitle(f"⑥ 揃うのはどちらか → {identity.get('verdict')}"
                 f"（{identity.get('reason', '')}）", fontsize=11, color=INK, x=0.01,
                 ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    return fig


def fig_qc(passes, events, swaps):
    """⑦ NDT 品質の時系列。環境要因（遮蔽・工事）の独立な証人。"""
    keys = (("ndt_step_resid_std_mm", "NDT step 残差 sd [mm]", 1.0),
            ("ndt_long_mean", "NDT 縦補正の平均 [mm]", 1000.0),
            ("regress_resid_rms_m", "回帰残差 RMS [mm]", 1000.0))
    fig, axes = plt.subplots(len(keys), 1, figsize=(10.0, 2.7 * len(keys)), squeeze=False)
    sections = sorted({p.section_id for p in passes})
    for ax, (key, label, scale) in zip(axes[:, 0], keys):
        for c, sec in zip(SECTION_COLORS, sections):
            acc: dict[str, list[float]] = {}
            for p in passes:
                if p.section_id == sec and p.qc.get(key) is not None:
                    acc.setdefault(p.day, []).append(p.qc[key] * scale)
            rows = sorted((d, sum(v) / len(v)) for d, v in acc.items())
            if rows:
                ax.plot([_dt.date.fromisoformat(d) for d, _ in rows],
                        [v for _, v in rows], "o-", color=c, ms=3.0, lw=0.8,
                        alpha=0.85, label=sec)
        _mark_events(ax, events, swaps)
        ax.set_ylabel(label, fontsize=9, color=INK)
        ax.grid(color="#eeeeee")
        ax.set_axisbelow(True)
        ax.legend(fontsize=8, frameon=False, ncol=4)
    axes[0, 0].set_title("⑦ NDT 品質 — 段差と同じ日に跳ねていなければ環境要因ではない",
                         fontsize=11, color=INK, loc="left")
    fig.autofmt_xdate()
    fig.tight_layout()
    return fig


def fig_population(passes, events, swaps):
    """⑧ 路面判定の内訳と、日ごとの走行数。母集団の歩留まりと季節の偏り。"""
    by_day: dict[str, dict[str, int]] = {}
    runs_by_day: dict[str, set] = {}
    for p in passes:
        by_day.setdefault(p.day, {}).setdefault(p.verdict or "不明", 0)
        by_day[p.day][p.verdict or "不明"] += 1
        runs_by_day.setdefault(p.day, set()).add(p.run_id)
    days = sorted(by_day)
    kinds = sorted({k for v in by_day.values() for k in v})
    fig, axes = plt.subplots(2, 1, figsize=(10.0, 5.4), sharex=True)
    xs = [_dt.date.fromisoformat(d) for d in days]
    bottom = [0.0] * len(days)
    for c, k in zip(SECTION_COLORS, kinds):
        vals = [by_day[d].get(k, 0) for d in days]
        axes[0].bar(xs, vals, bottom=bottom, color=c, alpha=0.85, label=k, width=2.0)
        bottom = [b + v for b, v in zip(bottom, vals)]
    axes[0].set_ylabel("通過数", color=INK)
    axes[0].legend(fontsize=8, frameon=False, ncol=4)
    axes[0].set_title("⑧ 路面判定の内訳（上）と走行数（下）", fontsize=11, color=INK,
                      loc="left")
    axes[1].bar(xs, [len(runs_by_day[d]) for d in days], color=ACCENT, alpha=0.85,
                width=2.0)
    axes[1].set_ylabel("走行数", color=INK)
    for ax in axes:
        _mark_events(ax, events, swaps)
        ax.grid(axis="y", color="#eeeeee")
        ax.set_axisbelow(True)
    fig.autofmt_xdate()
    fig.tight_layout()
    return fig


# ---------------------------------------------------------------------------
# 本体
# ---------------------------------------------------------------------------
def segments_from_events(days: Sequence[str], events: Sequence[str],
                         skip: int = 1) -> list[tuple[str, str]]:
    """イベントで期間を割る。**イベント当日から `skip` 測定日を捨てる** ——
    整備当日はどちらの regime にも属さないし、地図版が混在することも多い
    （08-04 が実際にそうだった）。既定の 1 は当日だけを捨てる。"""
    days = sorted(days)
    bounds = [0] + [next((i for i, d in enumerate(days) if d >= e), len(days))
                    for e in sorted(events)] + [len(days)]
    out = []
    for lo, hi in zip(bounds, bounds[1:]):
        lo2, hi2 = (lo + skip if lo else lo), hi
        if hi2 - lo2 >= 3:
            out.append((days[lo2], days[hi2 - 1]))
    return out


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--campaign", type=Path, required=True,
                    help="results/campaigns/<name>")
    ap.add_argument("--odometer", type=Path, default=None,
                    help="day,odometer_km の CSV。省略時は run.json の "
                         "odometer_km_start、それも無ければ暦日軸で描く")
    ap.add_argument("--event", action="append", default=None, metavar="YYYY-MM-DD",
                    help="整備イベントの日（複数可）。期間はここで割る")
    ap.add_argument("--column", default="x_hat_regress_arc",
                    help="passes.csv の列（既定 = 判定に使う主列）")
    ap.add_argument("--no-p2", action="store_true",
                    help="P2 不合格の走行も含める（既定は Stage 3 と同じく除く）")
    ap.add_argument("--road-policy", choices=sfw.ROAD_POLICIES, default="default",
                    help="路面方針。default = 乾・要注意（雨中とウェットを落とす、"
                         "判定系 sfagg.decide と同じ）/ strict = 乾のみ / all = 全部。"
                         "**除外した日も「路面別の日平均」に比較用として載る**")
    ap.add_argument("-o", "--out", type=Path, default=None,
                    help="出力先（既定 <campaign>/reports/wear）")
    ap.add_argument("--step-window", type=int, default=24,
                    help="段差検定の前後の窓 [日]（既定 24）")
    ap.add_argument("--temp-correct", nargs="?", const="policy", default="policy",
                    choices=("policy", "pairs", "joint", "off"),
                    help="気温補正を**通過ごとに**当てた系列も出す（傾きの表と図②b）。"
                         "**既定は policy**（policy.yaml の凍結値 = 判定側と同じ係数。"
                         "集計と判断で別の数字を使わないため）。"
                         "pairs = 近傍日ペア（季節トレンドを使わないので**循環しない**。"
                         "補正の妥当性を独立に見るとき）/ joint = 前後 2 区間の同時推定 / "
                         "off = 補正しない。**気温は road_state.json から引く**"
                         "（無ければ警告して補正なしで続行）")
    ap.add_argument("--temp-ref-c", type=float, default=None,
                    help="補正の基準温度 [℃]。既定は policy.yaml の t_ref_c、"
                         "無ければ最初の期間の平均気温。**傾きには効かない**（定数シフト）")
    return ap


def _resolve_beta_t(source, beta, a, passes):
    """`--temp-correct` の指定から `(beta_t_per_k, t_ref_c, 説明)` を決める。

    **既定が `pairs` なのは循環を避けるため。** 同じデータで引いた βT で同じデータを
    補正すると見た目は必ず良くなるので、季節トレンドを使わない近傍日ペアで引く
    （`wear_slope_temperature_confound.md` §4.1）。
    """
    if source == "policy":
        fz = beta.get("frozen")
        if not fz:
            return None, None, "policy.yaml に population.temperature_correction が無い"
        per_k, label = float(fz["beta_t_per_k"]), "policy.yaml の凍結値"
    else:
        est = beta.get(source)
        if est is None:
            return None, None, f"βT を {source} で推定できなかった（--odometer と期間が要る）"
        per_k, label = est.per_k, est.source
    t_ref = a.temp_ref_c
    if t_ref is None:
        fz = beta.get("frozen") or {}
        t_ref = fz.get("t_ref_c")
    if t_ref is None:
        temps = [p.temp_c for p in passes if p.temp_c is not None]
        t_ref = sum(temps) / len(temps) if temps else 0.0
    return per_k, float(t_ref), label


def main(argv: Optional[Sequence[str]] = None) -> int:
    a = build_parser().parse_args(argv)
    camp = a.campaign
    if not camp.is_dir():
        print(f"エラー: キャンペーンのディレクトリが無い: {camp}", file=sys.stderr)
        return 2
    # **読み込みは 1 回、絞りは分析層で。** 主集計（段差・傾き・日内・識別）は路面方針を
    # 当てた母集団で行い、除外された日も「路面別の日平均」に比較用として載せるため、
    # 路面で落とす前の全件を手元に残しておく必要がある。
    all_passes = sfw.load_passes(camp, column=a.column, require_p2=not a.no_p2,
                                 keep_verdicts=None)
    if not all_passes:
        print("エラー: 通過が 1 件も読めなかった（--column を確認）", file=sys.stderr)
        return 2
    passes = sfw.filter_road(all_passes, a.road_policy)
    if not passes:
        print(f"エラー: 路面方針 {a.road_policy} で通過が全部落ちた", file=sys.stderr)
        return 2
    lengths = sfw.section_lengths(camp)
    sections = sorted({p.section_id for p in passes})
    sections_all = sorted({p.section_id for p in all_passes})
    days = sorted({p.day for p in passes})
    days_all = sorted({p.day for p in all_passes})
    events = sorted(a.event or [])
    swaps = [d for d, _, _ in sfw.transitions(passes, "vehicle")]

    odo = None
    if a.odometer:
        odo = sfw.Odometer.from_csv(a.odometer)
    else:
        odo = sfw.Odometer.from_runs(camp)

    segs = segments_from_events(days, events)
    sigma = sfw.load_sigma_series(camp)
    delta = sfw.load_delta_series(camp)
    frozen = sfw.delta_is_frozen(delta)

    # --- 段差（イベントごと）---
    steps_by_event: dict[str, dict] = {}
    for e in events:
        lo = (_dt.date.fromisoformat(e) - _dt.timedelta(days=a.step_window)).isoformat()
        hi = (_dt.date.fromisoformat(e) + _dt.timedelta(days=a.step_window)).isoformat()
        st = {}
        for s in sections:
            sp = [p for p in passes if p.section_id == s]
            before = [p.x_hat for p in sfw.in_window(sp, lo, e) if p.day < e]
            after = [p.x_hat for p in sfw.in_window(sp, e, hi) if p.day > e]
            st[s] = sfw.welch(before, after)
        steps_by_event[e] = {"steps": st,
                             "identity": sfw.step_identity(st, lengths)}

    # --- 傾き（期間ごと × 区間ごと）---
    def _slopes(src: Sequence) -> list[dict]:
        out: list[dict] = []
        for lo, hi in segs:
            for s in sections:
                dm = [(d, m) for d, m, _ in sfw.daily_means(src, section=s)
                      if lo <= d.isoformat() <= hi]
                if len(dm) < 3:
                    continue
                d0 = _dt.date.fromisoformat(lo)
                by_day = sfw.ols([(d - d0).days for d, _ in dm], [m for _, m in dm])
                by_km = sfw.ols([odo.km(d) for d, _ in dm], [m for _, m in dm]) if odo else None
                out.append({"from": lo, "to": hi, "section": s, "n_days": len(dm),
                            "per_day_pct": by_day.slope * 100 if by_day else None,
                            "per_day_se": by_day.se * 100 if by_day else None,
                            "per_1000km_pct": by_km.slope * 100 * 1000 if by_km else None,
                            "per_1000km_se": by_km.se * 100 * 1000 if by_km else None,
                            "km": (odo.km(dm[-1][0]) - odo.km(dm[0][0])) if odo else None})
        return out

    slopes = _slopes(passes)

    # --- 気温係数 βT（判定側の凍結値を検算する）---
    series: dict[str, list] = {}
    for s in sections:
        series[s] = [(d.isoformat(), odo.km(d) if odo else float("nan"), m, t)
                     for d, m, t in _daily_with_temp(passes, s)]
    beta = {"joint": sfw.beta_t_joint(series, segs) if odo and len(segs) >= 2 else None,
            "pairs": sfw.beta_t_pairs(series, 80.0, events) if odo else None,
            "frozen": _frozen_beta_t(camp)}

    # --- 気温補正（`--temp-correct`）。**摩耗の傾きを読むにはこれが要る** ---
    tc: Optional[dict] = None
    tc_skip: Optional[str] = None
    if a.temp_correct != "off":
        # **既定で有効なので、材料が無いキャンペーンで落ちてはいけない。**
        # 補正できない理由を記録して補正なしで続け、レポートの傾きの節に明記する
        # （黙って生の傾きを出すと「補正済み」と読まれる。それが 10-14 に起きた）。
        per_k, t_ref, label = _resolve_beta_t(a.temp_correct, beta, a, passes)
        if per_k is None:
            tc_skip = label
        else:
            tc_passes, miss = sfw.apply_temp_correction(passes, per_k, t_ref)
            if not tc_passes:
                tc_skip = ("気温が引ける通過が 1 件も無い"
                           "（road_state.json のあるキャンペーンが要る）")
        if tc_skip:
            print(f"! 気温補正を当てられないので補正なしで続ける —— {tc_skip}", file=sys.stderr)
        else:
            tc = {"source": a.temp_correct, "label": label, "beta_t_per_k": per_k,
                  "beta_t_pct_10k": per_k * 1000, "t_ref_c": t_ref,
                  "passes": tc_passes, "n_passes": len(tc_passes),
                  "n_dropped_runs": len(miss),
                  "slopes": _slopes(tc_passes)}

    wd = {g: sfw.within_day(passes, group=g) for g in sorted({p.group for p in passes})}

    out_dir = a.out or (camp / "reports" / "wear")
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = _dt.datetime.now(tz=sfrep.JST).strftime("%Y%m%d_%H%M%S")
    sfrep._use_cjk_font()

    figs = [("fig1_trend", fig_trend(sections, passes, events, swaps, segs)),
            ("fig2_distance", fig_distance(sections, passes, odo, events, segs)),
            ("fig3_sigma", fig_sigma(sigma, events, swaps)),
            ("fig4_within_day", fig_within_day(passes)),
            ("fig5_delta", fig_delta(delta, frozen, events, swaps)),
            ("fig7_qc", fig_qc(passes, events, swaps)),
            ("fig8_population", fig_population(passes, events, swaps))]
    def _insert_after(name: str, item) -> None:
        """**位置は名前で決める。** 添字だと、別の図を足したとたんに順番が崩れる。"""
        i = next((k for k, (n, _) in enumerate(figs) if n == name), len(figs) - 1)
        figs.insert(i + 1, item)

    if tc is not None:
        _insert_after("fig2_distance",
                      ("fig2b_distance_tcorr",
                       fig_distance_tcorr(sections, passes, odo, events, segs, tc)))
    if events:
        e0 = events[0]
        _insert_after("fig5_delta",
                      ("fig6_step_identity",
                       fig_step_identity(steps_by_event[e0]["steps"], lengths,
                                         steps_by_event[e0]["identity"])))
    names = []
    for name, fig in figs:
        fn = f"{stamp}_{name}.png"
        (out_dir / fn).write_bytes(sfrep._fig_to(fig, "png"))
        names.append(fn)

    # --- 日次 CSV ---
    csv_path = out_dir / f"{stamp}_daily.csv"
    with open(csv_path, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        # **主集計に入らなかった日も書く**（`in_main` で区別する）。比較のための素材を
        # レポート本文とそろえておかないと、除外が効いたのか母集団が無いのか読めない。
        w.writerow(["day", "section", "n_passes", "x_bar", "odometer_km",
                    "vehicle", "map_version", "road", "in_main"])
        main_days = {p.day for p in passes}
        for s in sections_all:
            for d, m, n in sfw.daily_means(all_passes, section=s):
                sample = next(p for p in all_passes
                              if p.section_id == s and p.day == d.isoformat())
                w.writerow([d.isoformat(), s, n, f"{m:.8f}",
                            f"{odo.km(d):.1f}" if odo else "",
                            sample.vehicle or "", sample.map_version or "",
                            sample.verdict or "",
                            "1" if d.isoformat() in main_days else "0"])

    md = _markdown(stamp, camp, passes, sections, lengths, days, events, swaps,
                   steps_by_event, slopes, wd, frozen, odo, names, a,
                   all_passes, sections_all, days_all, beta, tc, tc_skip)
    (out_dir / f"{stamp}.md").write_text(md, encoding="utf-8")
    pngs = {n: (out_dir / n).read_bytes() for n in names}
    (out_dir / f"{stamp}.html").write_text(
        sfrep.html(md, pngs, title=f"経時トレンド {camp.name}"), encoding="utf-8")

    print(f"通過 {len(passes)} 件 / 区間 {len(sections)} / 測定日 {len(days)}")
    for e, v in steps_by_event.items():
        print(f"  段差 {e}: " + "  ".join(
            f"{s} {v['steps'][s].delta * 100:+.4f}% (t={v['steps'][s].t:+.1f})"
            for s in sections if v["steps"][s]))
        print(f"    識別: {v['identity'].get('verdict')}（{v['identity'].get('reason')}）")
    for r in slopes:
        km = f"  {r['per_1000km_pct']:+.4f} ±{r['per_1000km_se']:.4f} %/1,000km" \
            if r["per_1000km_pct"] is not None else ""
        print(f"  傾き {r['from']}..{r['to']} {r['section']:8s} "
              f"{r['per_day_pct']:+.5f} ±{r['per_day_se']:.5f} %/日{km}")
    if tc is not None:
        print(f"  気温補正 {tc['label']}: βT {tc['beta_t_pct_10k']:+.4f} %/10K, "
              f"T_ref {tc['t_ref_c']:.1f} ℃"
              + (f"（気温が引けない走行 {tc['n_dropped_runs']} 本を落とした）"
                 if tc["n_dropped_runs"] else ""))
        for r in tc["slopes"]:
            if r["per_1000km_pct"] is not None:
                print(f"  傾き(補正後) {r['from']}..{r['to']} {r['section']:8s} "
                      f"{r['per_1000km_pct']:+.4f} ±{r['per_1000km_se']:.4f} %/1,000km")
    for g, f in frozen.items():
        if f["frozen"]:
            print(f"  ! {g}: Δ が全 {f['n_days']} 日で同値 —— 母集団バグ（結果評価 §H）")
    print(f"書いた: {out_dir}/{stamp}.{{md,html}} ＋ 図 {len(names)} 枚 ＋ {csv_path.name}")
    return 0


def _pm(v, se, nd=4, unit=""):
    if v is None:
        return "—"
    return f"{v:+.{nd}f} ±{se:.{nd}f}{unit}"


def _beta_t_md(beta: dict) -> list[str]:
    """気温係数 βT の実測と、判定側の凍結値との突き合わせ。

    **凍結値は `policy.yaml` が正本**で、ここは検算にすぎない（`n_base: auto` が
    `n_base_auto.json` に根拠を残すのと同じ役）。判定に使う値をここで書き換えてはいけない。
    """
    rows = [(k, beta[k]) for k in ("joint", "pairs") if beta.get(k)]
    if not rows:
        return []
    L = ["## 気温係数 βT", "",
         "| 経路 | 実測 [%/10K] | n |", "|---|---|---|"]
    for k, b in rows:
        L.append(f"| {b.source} | **{b.beta_t:+.4f} ±{b.se:.4f}** | {b.n} |")
    fz = beta.get("frozen")
    if not fz:
        L += ["", "**判定側は補正していない**（`policy.yaml` に "
              "`population.temperature_correction` が無い）。", ""]
        return L
    frozen_pct = float(fz["beta_t_per_k"]) * 1000
    L += ["", f"判定側の凍結値は **{frozen_pct:+.4f} %/10K**"
              f"（`policy.yaml` の `beta_t_per_k: {fz['beta_t_per_k']:g}`、"
              f"`t_ref_c: {fz.get('t_ref_c', 0.0):g}` ℃）。", ""]
    off = [(k, b, abs(b.beta_t - frozen_pct) / b.se) for k, b in rows if b.se > 0]
    bad = [(k, b, z) for k, b, z in off if z > 2.0]
    if bad:
        L += ["**⚠ 凍結値が実測から離れている。**", ""]
        for k, b, z in bad:
            L.append(f"- {k}: 実測 {b.beta_t:+.4f} ±{b.se:.4f} と凍結値 {frozen_pct:+.4f} が "
                     f"**{z:.1f}σ** 離れている")
        L += ["", "係数を変えるなら **`policy.yaml` を直してベースラインを凍結し直すこと**"
              "（`sf_campaign.py --redo baseline`）。走行を足しただけで自動では変えない。", ""]
    else:
        L += [f"実測と凍結値のずれは最大 {max((z for _, _, z in off), default=0.0):.1f}σ。", ""]
    return L


def _road_compare_md(all_passes, passes, sections_all, days_all, days, a) -> list:
    """「路面別の日平均（比較用）」。

    **主集計から外した日を黙って消さない。** 外した日にも日平均は出せるので、
    除外が効いたのか、そもそも母集団が無かったのかを読めるようにしておく。
    表は 3 つ:

      A 路面の内訳（どの verdict が何本・何日あるか、主集計に入るか）
      B 主集計から**丸ごと**外れた日の日平均（全走行で計算した値）
      C 一部だけ外れた日の「全走行 対 主集計のみ」の差 —— 濡れた走行が
        日平均をどちらへどれだけ動かすかの実測
    """
    keep = sfw.keep_verdicts_for(a.road_policy)
    main_days = set(days)
    L = ["## 路面別の日平均（比較用）", "",
         f"主集計の路面方針は **{sfw.road_label(a.road_policy)}**。", ""]

    # --- A 内訳 ---
    by_v: dict = {}
    for p_ in all_passes:
        v = p_.verdict or "（判定なし）"
        e = by_v.setdefault(v, {"n": 0, "days": set()})
        e["n"] += 1
        e["days"].add(p_.day)
    L += ["| 路面 | 通過 | 測定日 | 主集計 |", "|---|---|---|---|"]
    for v in sorted(by_v, key=lambda k: -by_v[k]["n"]):
        e = by_v[v]
        inc = sfw.in_road_policy(None if v == "（判定なし）" else v, keep)
        L.append(f"| {v} | {e['n']} | {len(e['days'])} | {'○' if inc else '✗'} |")
    L.append("")

    def day_means(src, day):
        out = {}
        for sec in sections_all:
            rows = [m for d, m, _ in sfw.daily_means(src, section=sec)
                    if d.isoformat() == day]
            out[sec] = rows[0] if rows else None
        return out

    def fmt(v):
        return f"{v:.6f}" if v is not None else "—"

    # --- B 丸ごと外れた日 ---
    dropped = [d for d in days_all if d not in main_days]
    if dropped:
        L += [f"### 主集計から外れた測定日（{len(dropped)} 日）", "",
              "全走行で計算した日平均。**主集計の段差検定・回帰には入っていない。**", "",
              "| 日 | 路面 | " + " | ".join(f"`{s}`" for s in sections_all) + " |",
              "|---|---|" + "---|" * len(sections_all)]
        for d in dropped:
            vs = sorted({p_.verdict or "（判定なし）" for p_ in all_passes if p_.day == d})
            mm = day_means(all_passes, d)
            L.append(f"| {d} | {'・'.join(vs)} | "
                     + " | ".join(fmt(mm[s]) for s in sections_all) + " |")
        L.append("")

    # --- C 一部だけ外れた日 ---
    partial = []
    for d in days_all:
        if d not in main_days:
            continue
        n_all = sum(1 for p_ in all_passes if p_.day == d)
        n_main = sum(1 for p_ in passes if p_.day == d)
        if n_main < n_all:
            partial.append((d, n_all, n_main))
    if partial:
        L += [f"### 一部の走行だけ外れた測定日（{len(partial)} 日）", "",
              "日平均が「全走行」と「主集計のみ」でどれだけ違うか。"
              "**濡れた走行が日平均を動かす量の実測**（差は主集計を基準にした %）。", "",
              "| 日 | 通過 全/主 | " + " | ".join(f"`{s}` 差" for s in sections_all) + " |",
              "|---|---|" + "---|" * len(sections_all)]
        for d, n_all, n_main in partial:
            ma, mm = day_means(all_passes, d), day_means(passes, d)
            cells = []
            for sec in sections_all:
                if ma[sec] is None or mm[sec] is None:
                    cells.append("—")
                else:
                    cells.append(f"{(ma[sec] - mm[sec]) / mm[sec] * 100:+.4f}%")
            L.append(f"| {d} | {n_all}/{n_main} | " + " | ".join(cells) + " |")
        L.append("")
    if not dropped and not partial:
        L += ["主集計から外れた走行は無い。", ""]
    return L


def _markdown(stamp, camp, passes, sections, lengths, days, events, swaps,
              steps_by_event, slopes, wd, frozen, odo, names, a,
              all_passes, sections_all, days_all, beta, tc, tc_skip) -> str:
    L = [f"# 経時トレンド — {camp.name}", "",
         f"> {stamp} 生成。通過 {len(passes)} 件 / 区間 {len(sections)} / "
         f"測定日 {len(days)}（{days[0]} 〜 {days[-1]}）。"
         f"列 `{a.column}`、P2 {'込み' if a.no_p2 else '合格のみ'}、"
         f"路面 {sfw.road_label(a.road_policy)}。", ""]
    dropped = sorted(set(days_all) - set(days))
    if dropped:
        L += [f"> 路面方針で主集計から外した測定日 **{len(dropped)} 日**"
              f"（{len(days_all)} → {len(days)}）。日平均は「路面別の日平均（比較用）」に載せている。", ""]
    if odo:
        L += [f"オドメーター: {odo.points[0][1]:,.1f} → {odo.points[-1][1]:,.1f} km "
              f"（{odo.span_km:,.0f} km / {odo.span_days} 日 = "
              f"{odo.span_km / max(1, odo.span_days):.1f} km/日、標本 {len(odo.points)} 日）", ""]
    else:
        L += ["**オドメーターが無いので横軸は暦日。** 摩耗を語るなら距離軸が要る。", ""]
    for e, v in steps_by_event.items():
        L += [f"## 段差 {e}", "",
              "| 区間 | 長さ | 段差（%） | 段差（絶対） | t | n 前/後 |", "|---|---|---|---|---|---|"]
        for s in sections:
            st = v["steps"][s]
            if not st:
                continue
            L.append(f"| `{s}` | {lengths.get(s, float('nan')):.0f} m | "
                     f"**{st.delta * 100:+.4f}%** | {st.delta * lengths.get(s, 0) * 1000:+.0f} mm | "
                     f"{st.t:+.1f} | {st.n_before}/{st.n_after} |")
        idt = v["identity"]
        L += ["", f"**識別: {idt.get('verdict')}** —— {idt.get('reason')}", "",
              "「% が揃えば車輪側（タイヤ実効半径・適用 SF）、絶対量が揃えば場所固定"
              "（環境・地図・δ）」。区間長が違うほど鋭い。", ""]
    if slopes:
        L += ["## 傾き", "",
              "| 期間 | 区間 | 測定日 | %/日 | 走行距離 | **%/1,000 km** |",
              "|---|---|---|---|---|---|"]
        for r in slopes:
            km = f"{r['km']:,.0f} km" if r["km"] is not None else "—"
            L.append(f"| {r['from']}〜{r['to']} | `{r['section']}` | {r['n_days']} | "
                     f"{_pm(r['per_day_pct'], r['per_day_se'], 5)} | {km} | "
                     f"**{_pm(r['per_1000km_pct'], r['per_1000km_se'], 4)}** |")
        L += ["", f"公称摩耗は **{NOMINAL_WEAR_PCT_PER_MM:+.2f} %/1,000 km**"
                  "（`docs/localization/report/investigations/wear_sf_validation.md`）。"
                  "出力先が動くので相対リンクにはしない。", ""]
        if tc is None:
            why = (f"**当てられなかった**（{tc_skip}）" if tc_skip
                   else "`--temp-correct off` で明示的に切ってある")
            L += [f"> **この傾きは気温補正を当てていない** —— {why}。"
                  "季節昇温が摩耗と同じ大きさで逆符号に乗るので、"
                  "前半は公称摩耗と逆向きに出る"
                  "（`wear_slope_temperature_confound.md` §4）。"
                  "**このままでは摩耗の傾きとして読めない。**", ""]
        else:
            by_key = {(r["from"], r["to"], r["section"]): r for r in tc["slopes"]}
            L += [f"### 気温補正後（βT {tc['beta_t_pct_10k']:+.4f} %/10K、"
                  f"{tc['label']}、$T_{{ref}}$ {tc['t_ref_c']:.1f} ℃）", "",
                  "**摩耗はこちらで読む。** 生の傾きには季節昇温 × βT が乗っている。", "",
                  "| 期間 | 区間 | 生 [%/1,000 km] | **補正後 [%/1,000 km]** | 差 |",
                  "|---|---|---|---|---|"]
            for r in slopes:
                t = by_key.get((r["from"], r["to"], r["section"]))
                if t is None or r["per_1000km_pct"] is None or t["per_1000km_pct"] is None:
                    continue
                L.append(f"| {r['from']}〜{r['to']} | `{r['section']}` | "
                         f"{_pm(r['per_1000km_pct'], r['per_1000km_se'], 4)} | "
                         f"**{_pm(t['per_1000km_pct'], t['per_1000km_se'], 4)}** | "
                         f"{t['per_1000km_pct'] - r['per_1000km_pct']:+.4f} |")
            L += ["", f"補正に使った通過 {tc['n_passes']} 件"
                      + (f"（気温が引けない走行 {tc['n_dropped_runs']} 本を落とした）"
                         if tc["n_dropped_runs"] else "（落とした走行なし）") + "。", ""]
            if tc["source"] == "pairs":
                L += ["> **循環していない。** 補正に使った βT は近傍日ペア"
                      "（$|\\Delta km| \\le 80$ の隣接測定日の気温差だけ）から引いており、"
                      "**季節トレンドを一切使っていない**。同じデータで引いた係数で"
                      "同じデータを補正すると見た目は必ず良くなるので、そこを避けてある。", ""]
            else:
                L += [f"> βT の出どころは `{tc['source']}`。**季節トレンドを使う推定なので、"
                      "補正後の傾きが公称に寄ること自体は検証にならない**"
                      "（循環を避けるなら `--temp-correct pairs`）。", ""]
    L += ["## 日内ドリフト", "",
          "日平均を引いた偏差で見る（季節・地図・車両・摩耗がすべて落ちる）。", "",
          "| 群 | n | 経過時間 [%/h] | 日内 ΔT [%/10K] | 残差 sd [%] |", "|---|---|---|---|---|"]
    for g, m in wd.items():
        if not m or not m["both"]:
            L.append(f"| {g} | — | — | — | — |")
            continue
        b = m["both"]
        L.append(f"| {g} | {m['n']} | "
                 f"{_pm(b['elapsed'].slope * 60 * 100, b['elapsed'].se * 60 * 100, 4)} | "
                 f"{_pm(b['temp'].slope * 10 * 100, b['temp'].se * 10 * 100, 4)} | "
                 f"{b['resid_sd'] * 100:.4f} |")
    L += ["", "**季節気温を暦日と同居させない。** 日付・地図エポックと交絡していて摩耗の傾きを食う。",
          "前後で符号が反転する 2 区間をまたぐ共通係数なら分離できる"
          "（`wear_slope_temperature_confound.md`）。", ""]
    L += _beta_t_md(beta)
    bad = [g for g, f in frozen.items() if f["frozen"]]
    if bad:
        L += ["## ⚠ 判定の母集団バグ", "",
              f"**{', '.join(bad)} の $\\Delta$ が全日で同値。** `policy.yaml` の `runs:` は "
              "glob なので、`sf_decide.py` に `--runs <g>=<path>` で絞って渡さないと"
              "全日が同じ母集団で判定される。", ""]
    L += _road_compare_md(all_passes, passes, sections_all, days_all, days, a)
    if swaps:
        L += ["## 構成の変化", "",
              f"`vehicle_id` が変わった測定日: {', '.join(swaps)}", ""]
    L += ["## 図", ""] + [f"![{n}]({n})" for n in names] + [""]
    return "\n".join(L)


if __name__ == "__main__":
    raise SystemExit(main())
