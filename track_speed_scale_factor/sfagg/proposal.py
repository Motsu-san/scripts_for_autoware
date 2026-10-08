"""sfagg.proposal — 書き換え提案の生成と適用（実装 #10）。

設計: docs/localization/sigma_run/speed_scale_estimator_offline_aggregation.md §書き換え提案
      docs/localization/phase_D/phase_d_execution_plan.md §2.7 / §3 Step 2 / §4（V10）

    G_new = G_old × (x̄_cur / x̂_base)

出すもの:

    proposals/<date>.patch        unified diff（`speed_scale_factor` の**行だけ**）
    proposals/<date>.rationale.md Δ / σ_eff / N / 採用走行 / 棄却理由 / fingerprint / 偏りの注記

**YAML 全体の再シリアライズはしない。** コメント・書式・キー順を壊さないため、値のトークンだけを
置き換える（`ruamel` も `yaml.dump` も使わない）。`--apply` は適用の直前にファイルを読み直す
（`config.baseline_materials` のスナップショットは 12 桁に丸まっているので書き戻してはいけない）。

**二重補正ガード**: `write_target` は global のみ。per-area 値 A は現行グローバル値に対する
絶対値としてチューニングされているので、提案には必ずトンネル内実効スケール G×A の変化量を
併記し、「適用後は per-area の再検証が要る」と出す（設計 §書き換え提案の「必ず併記する警告」）。
"""

from __future__ import annotations

import difflib
import re
import shutil
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Mapping, Optional, Sequence

JST = timezone(timedelta(hours=9))
DEFAULT_KEY = "speed_scale_factor"


class ProposalError(RuntimeError):
    pass


# ---------------------------------------------------------------------------
# 行単位の置換
# ---------------------------------------------------------------------------
def _key_re(key: str) -> re.Pattern:
    return re.compile(r"^(\s*" + re.escape(key) + r"\s*:\s*)([^\s#]+)(.*)$")


def find_sf_line(text: str, key: str = DEFAULT_KEY) -> tuple[int, str, str]:
    """`key` の行を 1 本だけ見つけて `(行番号 0 起点, 現在値の文字列, 行全体)` を返す。

    **2 本以上あれば拒否する。** どれを書き換えるかを推測してはいけない（別ノード用の
    同名キーが同じファイルに並ぶ形もありうる）。
    """
    pat = _key_re(key)
    hits = [(i, m) for i, ln in enumerate(text.splitlines())
            for m in (pat.match(ln),) if m]
    if not hits:
        raise ProposalError(f"{key} の行が無い")
    if len(hits) > 1:
        raise ProposalError(f"{key} の行が {len(hits)} 本ある（行 "
                            + ", ".join(str(i + 1) for i, _ in hits)
                            + "）。どれを書き換えるか決められない")
    i, m = hits[0]
    return i, m.group(2), text.splitlines()[i]


def replace_sf_line(text: str, new_value: float, key: str = DEFAULT_KEY) -> tuple[str, str, str]:
    """`key` の**値のトークンだけ**を置き換える。`(新しい本文, 旧行, 新行)`。

    インデント・末尾コメント・改行コードはそのまま。値は `repr()` で書く
    （丸めない。設計「12 桁に丸まったスナップショットを書き戻してはいけない」）。
    """
    i, _old_tok, old_line = find_sf_line(text, key)
    m = _key_re(key).match(old_line)
    assert m is not None
    new_line = f"{m.group(1)}{repr(float(new_value))}{m.group(3)}"
    lines = text.splitlines(keepends=True)
    eol = "\n" if lines[i].endswith("\n") else ""
    lines[i] = new_line + eol
    return "".join(lines), old_line, new_line


def make_patch(path: Path, old_text: str, new_text: str, *, context: int = 3) -> str:
    """unified diff。`a/<basename>` `b/<basename>` で作り、適用先は前置きのコメントに書く。

    `param_file` はワークスペース外（車載の config）を指すので、**絶対パスをヘッダに書くと
    `patch` も `git apply` も「危険なファイル名」として拒否する**（実測）。そこで basename で
    差分を作り、どのディレクトリに当てるかを前置き行に残す:

        patch -p1 -d <param_file の親> -i <date>.patch

    前置き行（`#` で始まる）は `patch` も `git apply` も読み飛ばす。
    """
    path = Path(path)
    stamp = datetime.now(tz=JST).isoformat(timespec="seconds")
    head = [f"# 適用先: {path}\n",
            f"# 生成:   {stamp}\n",
            f"# 当て方: patch -p1 -d {path.parent} -i <このファイル>\n",
            "#         （確認だけなら --dry-run を付ける）\n"]
    diff = difflib.unified_diff(old_text.splitlines(keepends=True),
                                new_text.splitlines(keepends=True),
                                fromfile=f"a/{path.name}", tofile=f"b/{path.name}",
                                fromfiledate=stamp, tofiledate=stamp, n=context)
    return "".join(head) + "".join(diff)


def apply_patch(path: Path, new_text: str, *, backup_suffix: Optional[str] = None
                ) -> tuple[Path, str]:
    """`.bak_sf_<YYYYmmdd_HHMMSS>` を作ってから本文を書き換える。`(バックアップ先, 書いた本文)`。

    **バックアップを作ってから書く**（順序が逆だと失敗時に戻せない）。既にある名前は上書きしない。
    """
    path = Path(path)
    suffix = backup_suffix or datetime.now(tz=JST).strftime(".bak_sf_%Y%m%d_%H%M%S")
    bak = path.with_name(path.name + suffix)
    if bak.exists():
        raise ProposalError(f"バックアップ先が既にある: {bak}")
    shutil.copy2(path, bak)
    path.write_text(new_text, encoding="utf-8")
    return bak, new_text


# ---------------------------------------------------------------------------
# 提案値
# ---------------------------------------------------------------------------
def proposed_global_sf(g_old: float, ratio: float) -> float:
    """G_new = G_old × (x̄_cur / x̂_base)。"""
    return float(g_old) * float(ratio)


def merged_ratio(groups: Mapping[str, Mapping]) -> dict:
    """群ごとの倍率 r_g = x̄_cur,g / x̂_base,g を逆分散加重して 1 つにする。

    `merge_groups()` は Δ を**絶対量**で合流する（x̂ は 1 前後の無次元量なので、判定の土俵では
    相対量と同じに扱える）。書き換えは倍率なので、ここだけは r_g = x̄/x̂_base で計算し直し、
    絶対 Δ から引いた値との差（1e-6 未満）を `agrees_with_delta` に残す。
    """
    r, w = {}, {}
    for g, d in groups.items():
        xb, xc, se = float(d["x_hat_base"]), float(d["x_bar"]), float(d["sigma_eff"])
        r[g] = xc / xb
        w[g] = 1.0 / (se / xb) ** 2
    sw = sum(w.values())
    ratio = sum(r[g] * w[g] for g in r) / sw
    return {"ratio_by_group": r, "weights": {g: w[g] / sw for g in w},
            "ratio": ratio, "rel_sigma_eff": 1.0 / sw ** 0.5}


def tunnel_note(g_old: float, g_new: float, per_area: Optional[Mapping]) -> list[str]:
    """設計 §書き換え提案の「必ず併記する警告」。per-area 値ごとに実効スケールの変化量を出す。"""
    if not per_area:
        return ["per-area 値 A が読めなかった（policy の per_area.map_file を確認すること）。",
                "**per-area を併記できていないので、この提案は per-area の再検証の要否を判断できない。**"]
    out = ["per-area を併記した実効スケール（global × per-area）:", ""]
    for way, a in per_area.items():
        if a is None:
            continue
        a = float(a)
        eff_old, eff_new = g_old * a, g_new * a
        out.append(f"    way {way}:  G_old × A = {g_old!r} × {a!r} = {eff_old:.10f}")
        out.append(f"              G_new × A = {g_new!r} × {a!r} = {eff_new:.10f}"
                   f"   （変化量 {100 * (eff_new / eff_old - 1):+.4f}%）")
    out += ["",
            "per-area 値 A は**現行グローバル値に対する絶対値として**チューニングされているため、",
            "本適用後は per-area の再検証（トンネル出口残差の再測定）が必要。",
            "`write_target` は global 固定で、per-area は同時に動かさない（二重補正ガード）。"]
    return out


# ---------------------------------------------------------------------------
# rationale
# ---------------------------------------------------------------------------
def rationale_md(*, title: str, ts: str, policy: Path, policy_sha: str,
                 groups: Mapping[str, Mapping], merged: Mapping, ratio: Mapping,
                 g_old: float, g_new: float, param_file: Path, key: str,
                 per_area: Optional[Mapping], bias_lines: Sequence[str],
                 old_line: str, new_line: str, patch_name: str) -> str:
    """提案の根拠。**人がレビューするための文書**なので、判定に使った材料を全部並べる。"""
    L: list[str] = [f"# {title}", "",
                    f"> **生成**: {ts}",
                    f"> **policy**: `{policy}`（sha256 `{policy_sha[:16]}…`）",
                    f"> **patch**: `{patch_name}`",
                    f"> **適用先**: `{param_file}` の `{key}`", "",
                    "---", "", "## 1. 提案", "",
                    "```",
                    f"G_new = G_old × (x̄_cur / x̂_base) = {g_old!r} × {ratio['ratio']!r}",
                    f"      = {g_new!r}    （{100 * (g_new / g_old - 1):+.4f}%）",
                    "```", "",
                    f"- 旧行: `{old_line.strip()}`",
                    f"- 新行: `{new_line.strip()}`", "",
                    "## 2. 判定", ""]
    L += ["| 群 | N（日数） | σ̂（出どころ, df） | c(N) | σ_eff | k·σ_eff | Δ | action |",
          "|---|---|---|---|---|---|---|---|"]
    for g, d in groups.items():
        L.append(f"| {g} | {d['n']}（{d['n_days']}） | {100 * d['sigma_run']:.4f}%"
                 f"（{d['sigma_run_source']}, {d['sigma_run_df']}） | {100 * d['c_n']:.4f}% | "
                 f"{100 * d['sigma_eff']:.4f}% | {100 * d['dead_band']:.4f}% | "
                 f"{100 * d['delta']:+.4f}% | `{d['action']}` |")
    L += [f"| **合流** | — | — | — | {100 * merged['sigma_eff']:.4f}% | "
          f"{100 * merged['dead_band']:.4f}% | **{100 * merged['delta']:+.4f}%** | "
          f"`{merged['action']}` |", ""]
    L += ["**群間の門番**（計画 §2.6: 差の検定）:", ""]
    for p in merged.get("pairs") or ():
        L.append(f"- {p['a']} − {p['b']}: Δ の差 {100 * p['diff']:+.4f}%  vs  判定幅 "
                 f"{100 * p['limit']:.4f}%  → {'通る' if p['ok'] else '**外れる**'}")
    if merged.get("sign_mismatch"):
        L.append("- ⚠ 群間で Δ の符号が食い違っている（車両側の量としては読みにくい）")
    L += ["", f"合流の倍率 r = {ratio['ratio']!r}（群ごと: "
          + "、".join(f"{g} {v!r}" for g, v in ratio["ratio_by_group"].items()) + "）", ""]

    if bias_lines:
        L += ["## 3. Δ に残る偏り（**必ず読むこと**）", ""]
        L += ["```"] + list(bias_lines) + ["```", "",
              "$\\hat{x}_{base}$ は 07-23（高い側の日）1 日で決まっている。判定群が複数日の平均に",
              "近づくと Δ にこのぶんが偏りとして残る（Phase C 実施記録 §13.4、申し送り 2）。", ""]

    L += ["## 4. per-area との二重補正について", "", "```"] + tunnel_note(g_old, g_new, per_area) \
        + ["```", "", "## 5. 採用した走行", ""]
    for g, d in groups.items():
        L += [f"### {g}（N={d['n']}、$\\hat{{x}}_{{base}}$ = {d['x_hat_base']:.6f}、"
              f"$N_{{base}}$ = {d['n_base']}、x̄_cur = {d['x_bar']:.6f}）", "",
              "| run_id | 日 | x̂_run | regress_gap |", "|---|---|---|---|"]
        for row in d.get("runs") or ():
            gap = row.get("regress_gap_pct")
            L.append(f"| `{row['run_id']}` | {row.get('date') or ''} | {row['x_hat_run']:.6f} | "
                     + (f"{gap:+.4f}%" + ("  ! 帯外" if row.get("inside") is False else "")
                        if gap is not None else "—") + " |")
        L.append("")
        if d.get("rejected"):
            L += ["**棄却**:", ""] + [f"- `{rid}` — {why}" for rid, why in d["rejected"]] + [""]
        if d.get("x_hat_by_section"):
            L += ["**区間別 x̂（判定群の平均）**:", "", "| 区間 | x̂ |", "|---|---|"]
            L += [f"| `{s}` | {v:.6f} |" for s, v in d["x_hat_by_section"].items()] + [""]
        L += [f"**構成**: fingerprint `{str(d.get('config_fingerprint'))[:16]}…` / "
              f"estimator `{d.get('estimator')}` / δ {d.get('delta_ms')} ms", ""]

    L += ["## 6. 適用の手順", "",
          "```bash",
          f"# 1) patch を確認する（{patch_name}）",
          f"patch --dry-run -p1 -d {Path(param_file).parent} -i {patch_name}",
          "# 2) レビューが通ったら適用（.bak_sf_<日時> が自動で作られる）",
          "sf_decide.py --policy <policy.yaml> --ledger <ledger.csv> --emit-proposal --apply",
          "```", "",
          "適用後は台帳に `action=applied` の行が追記され（`parent_ts` が本提案を指す）、",
          "その行の `x_bar` が次の $\\hat{x}_{base}$ になる（計画 §2.1 の更新経路 ①）。", ""]
    return "\n".join(L) + "\n"
