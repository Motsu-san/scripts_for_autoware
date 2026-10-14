"""sfagg.report — 判定レポート（Markdown + HTML 4 図）。実装 #11。

設計: docs/localization/sigma_run/speed_scale_estimator_offline_aggregation.md §Stage 3
      docs/localization/phase_D/phase_d_execution_plan.md §3 Step 3

    reports/<date>.md     人が読む本文（図は PNG を参照）
    reports/<date>.html   単体で開ける版（**SVG を埋め込む**。外部参照なし）
    reports/<date>_figN.png

4 図（計画 §3 Step 3）:

    ① 走行別 x̂ の時系列と x̂_base 帯    どの日が浮いているか
    ② 区間別 x̂                          どの区間が効いているか
    ③ σ̂ の CI と c(N) / c(∞)            判定に耐える σ̂ か（**CI は必ず併記**）
    ④ Δ とデッドバンド                   有意性そのもの。群ごと + 合流

**レポートの先頭に「判定の鋭さは上がっていない」を出す**（Phase C 申し送り 3）。
デッドバンド k·σ_eff は 0.047〜0.048%（CI 上限で 0.060〜0.062%）で、誤差予算の旧 0.064% と
同じ水準にある。読み手が「判定できる = 精度が上がった」と取り違えないための注記。

matplotlib は Agg で使う（表示しない）。日本語フォントは環境にあるものを拾い、無ければ
そのまま描く（文字化けしても図の情報は壊れない）。
"""

from __future__ import annotations

import base64
import io
import math
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Mapping, Optional, Sequence

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

JST = timezone(timedelta(hours=9))
INK = "#222222"
ACCENT = "#1f77b4"
WARN = "#d62728"
BAND = "#9ecae1"


def _use_cjk_font() -> None:
    from matplotlib import font_manager
    avail = {f.name for f in font_manager.fontManager.ttflist}
    for cand in ("Noto Sans CJK JP", "IPAexGothic", "IPAGothic", "Droid Sans Fallback"):
        if cand in avail:
            plt.rcParams["font.family"] = cand
            return


def _pct(v: Optional[float], nd: int = 4) -> str:
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "—"
    return f"{100.0 * v:.{nd}f}%"


def _fig_to(fig, fmt: str) -> bytes:
    buf = io.BytesIO()
    fig.savefig(buf, format=fmt, bbox_inches="tight", dpi=150)
    plt.close(fig)
    return buf.getvalue()


# ---------------------------------------------------------------------------
# 図
# ---------------------------------------------------------------------------
def fig_runs(details: Mapping[str, Mapping]):
    """① 走行別 x̂ の時系列と x̂_base 帯。日ごとに区切って並べる。"""
    n = len(details)
    fig, axes = plt.subplots(n, 1, figsize=(9.0, 2.9 * n), squeeze=False)
    for ax, (label, d) in zip(axes[:, 0], details.items()):
        runs = list(d.get("runs") or ())
        # **判定群が空の群でも落ちないこと。** 日次キャンペーンは走行が 1 本も無い日にも
        # 判定を回すので、`x_bar` / `dead_band` / `delta` が `None` のまま来る。
        if not runs or d.get("x_bar") is None or d.get("dead_band") is None:
            ax.text(0.5, 0.5, f"① {label}: 判定群が空（N={d.get('n', 0)}）",
                    ha="center", va="center", transform=ax.transAxes, color=INK,
                    fontsize=10)
            ax.set_axis_off()
            continue
        xs = list(range(len(runs)))
        ys = [r["x_hat_run"] for r in runs]
        xb = d["x_hat_base"]
        band = d["dead_band"]
        ax.axhspan(xb - band, xb + band, color=BAND, alpha=0.35,
                   label=f"$\\hat{{x}}_{{base}} \\pm k\\sigma_{{eff}}$ ({_pct(band)})")
        ax.axhline(xb, color=INK, lw=1.0, label=f"$\\hat{{x}}_{{base}}$ = {xb:.6f}")
        ax.axhline(d["x_bar"], color=ACCENT, lw=1.2, ls="--",
                   label=f"$\\bar{{x}}_{{cur}}$ = {d['x_bar']:.6f}  ($\\Delta$ {100 * d['delta']:+.4f}%)")
        # 日の境目
        seen, edges = None, []
        for i, r in enumerate(runs):
            if r.get("date") != seen:
                if seen is not None:
                    edges.append(i - 0.5)
                seen = r.get("date")
        for e in edges:
            ax.axvline(e, color="#cccccc", lw=0.8)
        ax.plot(xs, ys, "o", color=ACCENT, ms=4.5)
        for i, r in enumerate(runs):
            if r.get("inside") is False:
                ax.plot([i], [r["x_hat_run"]], "o", mfc="none", mec=WARN, ms=9, mew=1.4)
        ax.set_xticks(xs)
        ax.set_xticklabels([f"{r['run_id']}" for r in runs], rotation=90, fontsize=6)
        ax.set_ylabel(r"$\hat{x}_{run}$", fontsize=9, color=INK)
        ax.set_title(f"① {label}: 走行別 $\\hat{{x}}$ と $\\hat{{x}}_{{base}}$ 帯"
                     f"（N={d['n']} / {d['n_days']} 日、赤丸 = regress_gap 帯外）",
                     fontsize=10, color=INK, loc="left")
        lo, hi = ax.get_ylim()
        ax.set_ylim(lo, hi + 0.30 * (hi - lo))          # 凡例のぶんの余白
        ax.legend(fontsize=7.5, frameon=False, loc="upper left", ncol=3)
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#eeeeee")
    fig.tight_layout()
    return fig


def fig_sections(details: Mapping[str, Mapping]):
    """② 区間別 x̂（判定群の平均）。どの区間が Δ を作っているか。単位は %。"""
    fig, ax = plt.subplots(figsize=(9.0, 3.4))
    off, ticks, labels = 0, [], []
    for label, d in details.items():
        secs = d.get("x_hat_by_section") or {}
        if not secs:
            continue
        xs = [off + i for i in range(len(secs))]
        ax.bar(xs, [100 * (v - d["x_hat_base"]) for v in secs.values()], width=0.55,
               color=ACCENT, alpha=0.85)
        # 群の Δ は**その群の区間の上だけ**に引く（群をまたいで引かない）
        ax.plot([xs[0] - 0.45, xs[-1] + 0.45], [100 * d["delta"]] * 2, ":", color=WARN, lw=1.2)
        ax.annotate(f"{label}: Δ {100 * d['delta']:+.4f}%",
                    ((xs[0] + xs[-1]) / 2, 100 * d["delta"]),
                    textcoords="offset points", xytext=(0, 5), ha="center",
                    fontsize=8, color=WARN)
        ticks += xs
        labels += list(secs)
        off += len(secs) + 1
    ax.axhline(0.0, color=INK, lw=1.0)
    ax.set_xticks(ticks)
    ax.set_xticklabels(labels, rotation=0, fontsize=8)
    ax.set_xlim(-0.8, off - 0.2)
    ax.set_ylabel(r"区間の $\hat{x}$ − その群の $\hat{x}_{base}$ [%]", fontsize=9, color=INK)
    ax.set_title(r"② 区間別 $\hat{x}$（判定群の平均、ベースラインからの差）"
                 "。点線 = その群の $\\Delta$", fontsize=10, color=INK, loc="left")
    ax.set_axisbelow(True)
    ax.grid(axis="y", color="#eeeeee")
    fig.tight_layout()
    return fig


def fig_sigma(details: Mapping[str, Mapping]):
    """③ σ̂ の点推定と CI、許容上限 c(N)、到達限界 c(∞)。**CI は必ず併記**（設計）。"""
    fig, ax = plt.subplots(figsize=(7.4, 3.2))
    labels = list(details)
    xs = list(range(len(labels)))
    for i, label in enumerate(labels):
        d = details[label]
        lo, hi = (d.get("sigma_run_ci") or (None, None))
        s = d["sigma_run"]
        ax.plot([i], [100 * s], "o", color=ACCENT, ms=7,
                label=r"$\hat{\sigma}$（点推定）" if i == 0 else None)
        if lo is not None and hi is not None and math.isfinite(hi):
            ax.vlines(i, 100 * lo, 100 * hi, color=ACCENT, lw=2, alpha=0.6)
            ax.plot([i], [100 * hi], "_", color=ACCENT, ms=14)
        ax.plot([i - 0.28, i + 0.28], [100 * d["c_n"]] * 2, "-", color=INK, lw=1.6,
                label="許容上限 c(N)" if i == 0 else None)
        if d.get("c_inf"):
            ax.plot([i - 0.28, i + 0.28], [100 * d["c_inf"]] * 2, "--", color=WARN, lw=1.2,
                    label="到達限界 c(∞)" if i == 0 else None)
        ax.annotate(f"{100 * s:.4f}%\n{d['sigma_run_source']} df={d['sigma_run_df']}",
                    (i, 100 * s), textcoords="offset points", xytext=(12, -4),
                    fontsize=7.5, color=INK)
    ax.set_xticks(xs)
    ax.set_xticklabels([f"{g}（N={details[g]['n']}）" for g in labels], fontsize=9)
    ax.set_ylabel(r"$\hat{\sigma}_{run}$ [%]", fontsize=9, color=INK)
    ax.set_title(r"③ $\hat{\sigma}$ の点推定と 90% CI、許容上限 c(N)"
                 "（完了条件は点推定 ≤ c(N)。CI 上限は併記）",
                 fontsize=10, color=INK, loc="left")
    lo, hi = ax.get_ylim()
    ax.set_ylim(lo, hi + 0.22 * (hi - lo))
    ax.legend(fontsize=8, frameon=False, loc="upper left")
    ax.set_axisbelow(True)
    ax.grid(axis="y", color="#eeeeee")
    fig.tight_layout()
    return fig


def fig_delta(details: Mapping[str, Mapping], merged: Mapping,
              bias_pct: Optional[Sequence[float]] = None):
    """④ Δ とデッドバンド。群ごと + 合流。偏りの幅も帯で出す（申し送り 2）。"""
    fig, ax = plt.subplots(figsize=(7.4, 3.2))
    rows = [(g, d["delta"], d["dead_band"]) for g, d in details.items()]
    if merged.get("delta") is not None and math.isfinite(float(merged.get("delta", float("nan")))):
        rows.append(("合流", float(merged["delta"]), float(merged["dead_band"])))
    for i, (label, delta, band) in enumerate(rows):
        ax.barh(i, 2 * 100 * band, left=-100 * band, height=0.5, color=BAND, alpha=0.55,
                label=r"デッドバンド $\pm k\sigma_{eff}$" if i == 0 else None)
        ax.plot([100 * delta], [i], "o", color=(WARN if abs(delta) > band else ACCENT), ms=8,
                label=r"$\Delta$" if i == 0 else None)
        ax.annotate(f"{100 * delta:+.4f}%  （帯の {abs(delta) / band:.2f} 倍）",
                    (100 * delta, i), textcoords="offset points", xytext=(10, 6),
                    fontsize=8, color=INK)
        if bias_pct:
            lo, hi = min(bias_pct) / 100.0, max(bias_pct) / 100.0
            ax.plot([100 * (delta - lo), 100 * (delta - hi)], [i - 0.22] * 2, "-",
                    color="#666666", lw=2,
                    label=r"偏りを引いた実効 $\Delta$ の幅" if i == 0 else None)
    ax.axvline(0.0, color=INK, lw=1.0)
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels([r[0] for r in rows], fontsize=9)
    ax.set_xlabel(r"$\Delta = \bar{x}_{cur} - \hat{x}_{base}$ [%]", fontsize=9, color=INK)
    ax.set_title(r"④ $\Delta$ とデッドバンド（赤 = 有意）", fontsize=10, color=INK, loc="left")
    lo, hi = ax.get_xlim()
    ax.set_xlim(lo, hi + 0.42 * (hi - lo))              # 凡例のぶんの余白
    ax.set_ylim(-0.7, len(rows) - 0.3)
    ax.legend(fontsize=8, frameon=False, loc="center right")
    ax.set_axisbelow(True)
    ax.grid(axis="x", color="#eeeeee")
    fig.tight_layout()
    return fig


def build_figures(details: Mapping[str, Mapping], merged: Mapping,
                  bias_pct: Optional[Sequence[float]] = None) -> list[tuple[str, object]]:
    _use_cjk_font()
    return [("fig1_runs", fig_runs(details)),
            ("fig2_sections", fig_sections(details)),
            ("fig3_sigma", fig_sigma(details)),
            ("fig4_delta", fig_delta(details, merged, bias_pct))]


# ---------------------------------------------------------------------------
# 本文
# ---------------------------------------------------------------------------
SHARPNESS_NOTE = (
    "**判定できるようになったが、判定の鋭さは上がっていない。** デッドバンド $k\\sigma_{eff}$ は "
    "0.047〜0.048%（σ_eff の CI 上限で読むと 0.060〜0.062%）で、報告資料 §4.1 の誤差予算が"
    "置いていた旧 0.064% と同じ水準にある。Phase C で緩めたのは完了条件であって測定ではない"
    "（Phase C 実施記録 §14.3、申し送り 3）。")


def markdown(*, title: str, ts: str, details: Mapping[str, Mapping], merged: Mapping,
             policy: Path, policy_sha: str, old_value: Optional[float],
             bias_lines: Sequence[str], figures: Sequence[str],
             proposal: Optional[Mapping] = None) -> str:
    L = [f"# {title}", "",
         f"> **生成**: {ts}",
         f"> **policy**: `{policy}`（sha256 `{policy_sha[:16]}…`）",
         f"> **判定**: **`{merged['action']}`** — {merged['reason']}", "",
         SHARPNESS_NOTE, "", "---", "", "## 1. 判定", "",
         "| 群 | N（日数） | $\\hat\\sigma$（出どころ, df） | CI 上限 | $c(N)$ | 点推定 | "
         "$\\sigma_{eff}$ | $k\\sigma_{eff}$ | $\\Delta$ | action |",
         "|---|---|---|---|---|---|---|---|---|---|"]
    for g, d in details.items():
        hi = (d.get("sigma_run_ci") or (None, None))[1]
        L.append(f"| **{g}** | {d['n']}（{d['n_days']}） | {_pct(d['sigma_run'])}"
                 f"（{d['sigma_run_source']}, {d['sigma_run_df']}） | {_pct(hi)} | "
                 f"{_pct(d['c_n'])} | {'✅' if d['sigma_run'] <= d['c_n'] else '❌'} | "
                 f"{_pct(d['sigma_eff'])} | {_pct(d['dead_band'])} | "
                 f"{100 * d['delta']:+.4f}% | `{d['action']}` |")
    L.append(f"| **合流** | — | — | — | — | — | {_pct(merged.get('sigma_eff'))} | "
             f"{_pct(merged.get('dead_band'))} | "
             + (f"**{100 * merged['delta']:+.4f}%**"
                if merged.get("delta") is not None
                and math.isfinite(float(merged["delta"])) else "—")
             + f" | `{merged['action']}` |")
    L += ["", "**群間の門番**（計画 §2.6）:", ""]
    for p in merged.get("pairs") or ():
        L.append(f"- {p['a']} − {p['b']}: $\\Delta$ の差 {100 * p['diff']:+.4f}% vs 判定幅 "
                 f"{100 * p['limit']:.4f}% → {'通る' if p['ok'] else '**外れる**'}")
    if not (merged.get("pairs") or ()):
        L.append("- 群が 1 つなので門番は自明に通る")
    if bias_lines:
        L += ["", "### $\\Delta$ に残る偏り（必ず読むこと）", "", "```"] + list(bias_lines) + ["```"]
    L += ["", "## 2. 図", ""]
    for i, name in enumerate(figures, 1):
        L += [f"### {i}. {name}", "", f"![{name}]({name})", ""]
    L += ["## 3. 採用した走行", ""]
    for g, d in details.items():
        L += [f"### {g}", "", "| run_id | 日 | $\\hat{x}_{run}$ | regress_gap |", "|---|---|---|---|"]
        for r in d.get("runs") or ():
            gap = r.get("regress_gap_pct")
            L.append(f"| `{r['run_id']}` | {r.get('date') or ''} | {r['x_hat_run']:.6f} | "
                     + (f"{gap:+.4f}%" + ("  ! 帯外" if r.get("inside") is False else "")
                        if gap is not None else "—") + " |")
        L.append("")
        if d.get("rejected"):
            L += ["**棄却**:", ""] + [f"- `{rid}` — {why}" for rid, why in d["rejected"]] + [""]
        L += [f"**構成**: fingerprint `{str(d.get('config_fingerprint'))[:16]}…` / "
              f"estimator `{d.get('estimator')}` / δ {d.get('delta_ms')} ms / "
              f"$N_{{base}}$ {d['n_base']}", ""]
    L += ["## 4. 書き換え", ""]
    if proposal:
        L += [f"- 現在値 G_old = `{proposal['g_old']!r}`",
              f"- 提案値 G_new = `{proposal['g_new']!r}`"
              f"（{100 * (proposal['g_new'] / proposal['g_old'] - 1):+.4f}%）",
              f"- 適用先 `{proposal['param_file']}`", ""]
    else:
        L += [f"- 現在値 G_old = `{old_value!r}`",
              f"- `action` が `{merged['action']}` なので提案は出していない", ""]
    return "\n".join(L) + "\n"


HTML_CSS = """
:root { color-scheme: light dark; }
body { margin: 0 auto; max-width: 1000px; padding: 24px 16px;
       font: 14px/1.7 system-ui, -apple-system, "Noto Sans JP", sans-serif; color: #222; }
h1 { font-size: 22px; border-bottom: 2px solid #222; padding-bottom: 6px; }
h2 { font-size: 17px; margin-top: 28px; border-left: 4px solid #1f77b4; padding-left: 8px; }
h3 { font-size: 14px; margin-top: 18px; }
table { border-collapse: collapse; width: 100%; font-size: 13px; margin: 10px 0; }
th, td { border: 1px solid #ddd; padding: 4px 8px; text-align: right; }
th { background: #f4f6f8; text-align: center; }
td:first-child, th:first-child { text-align: left; }
code { background: #f4f6f8; padding: 1px 4px; border-radius: 3px; font-size: 12px; }
pre { background: #f4f6f8; padding: 10px; overflow-x: auto; font-size: 12px; }
.note { background: #fff8e1; border-left: 4px solid #f0ad4e; padding: 10px 12px; margin: 14px 0; }
.meta { color: #666; font-size: 12px; }
.fig { margin: 18px 0; }
.fig img { max-width: 100%; height: auto; }
.verdict { font-size: 16px; font-weight: 700; }
.none { color: #2a7; } .proposed { color: #d62728; }
.blocked { color: #b58900; } .escalated { color: #d62728; } .applied { color: #1f77b4; }
@media (prefers-color-scheme: dark) {
  body { color: #ddd; background: #1b1b1b; }
  th { background: #2a2a2a; } th, td { border-color: #444; }
  code, pre { background: #262626; } .note { background: #2b2519; }
  .fig img { background: #fff; }
}
"""


def _md_table_to_html(lines: Sequence[str]) -> str:
    out = ["<table>"]
    for i, ln in enumerate(lines):
        cells = [c.strip() for c in ln.strip().strip("|").split("|")]
        if set("".join(cells)) <= set("-: "):
            continue
        tag = "th" if i == 0 else "td"
        out.append("<tr>" + "".join(f"<{tag}>{_inline(c)}</{tag}>" for c in cells) + "</tr>")
    return "\n".join(out) + "\n</table>"


# Markdown 側は LaTeX で書く（VSCode のプレビューが KaTeX で描く）。HTML は自前の変換なので
# 数式エンジンが無い —— よく出るトークンだけ Unicode に戻す。ブラウザは結合文字を正しく合成する。
MATH_TO_TEXT: dict[str, str] = {
    r"\hat\sigma": "σ̂", r"\hat{\sigma}": "σ̂",
    r"\hat{x}_{run}": "x̂_run", r"\hat{x}_{base}": "x̂_base", r"\hat{x}": "x̂",
    r"\bar{x}_{cur}": "x̄_cur", r"\bar{x}": "x̄",
    r"\sigma_{eff}": "σ_eff", r"k\sigma_{eff}": "k·σ_eff",
    r"\Delta": "Δ", r"c(N)": "c(N)", r"N_{base}": "N_base",
}


def _demath(s: str) -> str:
    import re

    def one(m):
        body = m.group(1).strip()
        return MATH_TO_TEXT.get(body, body)
    return re.sub(r"\$([^$]+)\$", one, s)


def _inline(s: str) -> str:
    import re
    s = _demath(s)
    s = (s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;"))
    s = re.sub(r"`([^`]+)`", r"<code>\1</code>", s)
    s = re.sub(r"\*\*([^*]+)\*\*", r"<strong>\1</strong>", s)
    return s


def html(md: str, figures: Mapping[str, bytes], *, title: str) -> str:
    """Markdown 本文を最小限の HTML にし、図は **PNG を data URI で埋め込む**（単体で開ける）。"""
    body: list[str] = []
    buf_table: list[str] = []
    in_pre = False
    for ln in md.splitlines():
        if ln.startswith("```"):
            body.append("<pre>" if not in_pre else "</pre>")
            in_pre = not in_pre
            continue
        if in_pre:
            body.append(_inline(ln))
            continue
        if ln.startswith("|"):
            buf_table.append(ln)
            continue
        if buf_table:
            body.append(_md_table_to_html(buf_table))
            buf_table = []
        if ln.startswith("!["):
            name = ln[ln.find("(") + 1:ln.rfind(")")]
            png = figures.get(name)
            if png:
                b64 = base64.b64encode(png).decode()
                body.append(f'<div class="fig"><img alt="{name}" '
                            f'src="data:image/png;base64,{b64}"></div>')
            continue
        if ln.startswith("### "):
            body.append(f"<h3>{_inline(ln[4:])}</h3>")
        elif ln.startswith("## "):
            body.append(f"<h2>{_inline(ln[3:])}</h2>")
        elif ln.startswith("# "):
            body.append(f"<h1>{_inline(ln[2:])}</h1>")
        elif ln.startswith("> "):
            body.append(f'<div class="meta">{_inline(ln[2:])}</div>')
        elif ln.startswith("- "):
            body.append(f"<li>{_inline(ln[2:])}</li>")
        elif ln.strip() == "---":
            body.append("<hr>")
        elif ln.strip():
            cls = ' class="note"' if ln.startswith("**判定できるように") else ""
            body.append(f"<p{cls}>{_inline(ln)}</p>")
    if buf_table:
        body.append(_md_table_to_html(buf_table))
    return ("<!doctype html>\n<html lang=\"ja\"><head><meta charset=\"utf-8\">\n"
            f"<title>{title}</title>\n<style>{HTML_CSS}</style></head><body>\n"
            + "\n".join(body) + "\n</body></html>\n")


def write(out_dir: Path, *, stamp: Optional[str] = None, **kw) -> dict:
    """`reports/<stamp>.md` / `.html` / `_figN.png` を書く。戻り値は書いたパス。"""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = stamp or datetime.now(tz=JST).strftime("%Y%m%d_%H%M%S")
    figs = build_figures(kw["details"], kw["merged"], kw.get("bias_pct"))
    pngs: dict[str, bytes] = {}
    names: list[str] = []
    for name, fig in figs:
        fn = f"{stamp}_{name}.png"
        png = _fig_to(fig, "png")
        (out_dir / fn).write_bytes(png)
        pngs[fn] = png
        names.append(fn)
    md = markdown(title=kw["title"], ts=kw["ts"], details=kw["details"], merged=kw["merged"],
                  policy=kw["policy"], policy_sha=kw["policy_sha"],
                  old_value=kw.get("old_value"), bias_lines=kw.get("bias_lines") or (),
                  figures=names, proposal=kw.get("proposal"))
    md_path = out_dir / f"{stamp}.md"
    html_path = out_dir / f"{stamp}.html"
    md_path.write_text(md, encoding="utf-8")
    html_path.write_text(html(md, pngs, title=kw["title"]), encoding="utf-8")
    return {"markdown": md_path, "html": html_path,
            "figures": [out_dir / n for n in names], "stamp": stamp}
