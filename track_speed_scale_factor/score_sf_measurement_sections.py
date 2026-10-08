#!/usr/bin/env python3
"""Stage A が出した測定区間候補を、実走ログ由来の sf_map.csv で採点する (Stage B)。

なぜ地図だけで決められないか:
    窓ズレを修正した比 (ratio_matched) のセル異常値を最もよく説明するのは
    ndt_long_signed (NDT 縦補正の符号つき平均) で corr +0.52。これは
    「その場所で車輪オドメトリと点群地図が系統的に食い違っている量」＝地図歪みの代理指標で、
    LL2 の属性には情報が一切ない。地図で落とせるのは幾何と規制だけなので、
    最後は実走ログで採点するしかない。

    ただし ndt_long_signed は v_pose と機械的に結合している可能性がある
    (v_pose は NDT pose 差分から作られる)。「NDT 残差の大きい場所を避ける」という
    選定基準としては使えるが、因果の主張には使えない。

採点項目:
    B1 カバレッジ完全性  全走行で採択サンプルが取れた弧長の割合。最重要。
                         地図上は良くてもサンプルが取れない区間を落とす
                         (カバレッジバイアスの発生源そのもの)
    B2 accept_rate       採択率。走行間再現性と corr -0.27
    B3 |a_long| p90      地図クリアランス条件が実際に効いているかの確認
    B4 ndt_long_signed の偏差  地図歪みの代理。
                         絶対値ではなく**ルート全体の平均からの偏差**で見る。
                         この量はルート全体で -0.024 m 程度の共通オフセットを持っており
                         (センサ構成・NDT 設定に由来)、絶対値でゲートすると
                         場所ごとの歪みではなくその共通オフセットを弾いてしまう。
    B5 走行間再現性      区間平均比の走行間差。最終的な良し悪しの直接指標
    B6 1パスあたりサンプル数

使い方:
    python3 score_sf_measurement_sections.py sections.yaml sf_map.csv -o scored.yaml
    python3 score_sf_measurement_sections.py sections.yaml sf_map.csv --coverage-bias
"""

from __future__ import annotations

import argparse
import math
import sys
import warnings
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg.sections import Section, assign_points, load_sections  # noqa: E402  実装 #2

warnings.filterwarnings("ignore", message=".*NumPy version.*")

# 実測値。sf_map.csv の走行間差の分散を 1/n_eff に回帰して得た。
SIGMA_PER_SAMPLE = 0.78e-2      # 1 サンプルあたりの比のばらつき [-]
SAMPLES_PER_METRE = 0.28        # 良好セルでの採択サンプル密度 [1/m]

DEFAULTS = dict(
    min_coverage=0.8,       # B1
    min_accept_rate=0.90,   # B2
    max_a_long_p90=0.2,     # B3 [m/s^2]
    max_ndt_long=0.03,      # B4 [m]
    min_samples_per_pass=30,  # B6
)


# ---------------------------------------------------------------------------
# Stage A の YAML 読み込み・区間の幾何
# ---------------------------------------------------------------------------
# `Section` / `load_sections` / 区間への割り当て幾何は sfagg.sections (実装 #2) に移した。
# オフライン集計ツール (sf_extract_run.py) と同じ幾何・同じ境界定義を使うため。
# 載せ替えで標準出力が変わらないことは test_score_sections_regression.py で確認している。


# ---------------------------------------------------------------------------
# セル側の準備
# ---------------------------------------------------------------------------
def load_cells(path: Path) -> pd.DataFrame:
    """sf_map.csv を (run, cell, dir) 単位で読み、進行方向ヘディングを付ける。

    sf_map.csv にヘディング列は無いが、弧長 s は走行時刻と単調に対応しているので
    (実測 corr(s, t_since_start) = +0.99)、dir ごとに s 順に並べて微分すれば復元できる。
    """
    df = pd.read_csv(path)
    df = df.sort_values(["run", "dir", "s"]).reset_index(drop=True)
    hx = np.zeros(len(df))
    hy = np.zeros(len(df))
    for _, sub in df.groupby(["run", "dir"]):
        i = sub.index.values
        if len(i) < 2:
            hx[i], hy[i] = 1.0, 0.0
            continue
        dx = np.gradient(sub["x"].values)
        dy = np.gradient(sub["y"].values)
        n = np.hypot(dx, dy)
        n[n < 1e-9] = 1.0
        hx[i], hy[i] = dx / n, dy / n
    df["hx"], df["hy"] = hx, hy
    return df


def assign_cells(sec: Section, df: pd.DataFrame, lateral: float, max_dheading: float):
    """区間ポリラインへの最近傍投影＋横方向ゲート＋進行方向一致でセルを割り当てる。

    幾何は sfagg.sections.assign_points()。`lat` は旧実装のまま符号なし
    (符号つきが要る区間同一性 QC はオフライン集計ツール側の仕事)。
    """
    sel, s_along, lat_abs = assign_points(
        sec, df[["x", "y"]].to_numpy(),
        np.arctan2(df["hy"], df["hx"]).to_numpy(), lateral, max_dheading)
    out = df[sel].copy()
    out["t_along"] = s_along[sel]
    out["lat"] = lat_abs[sel]
    return out


def score_section(sec: Section, df: pd.DataFrame, cell: float,
                  lateral: float, max_dheading: float,
                  ndt_baseline: float = 0.0) -> dict:
    cells = assign_cells(sec, df, lateral, max_dheading)
    runs = sorted(df["run"].unique())
    nbin = max(1, int(round(sec.length / cell)))
    cov = {}
    means = {}
    for r in runs:
        sub = cells[cells["run"] == r]
        if len(sub) == 0:
            cov[r] = 0.0
            continue
        b = np.clip((sub["t_along"].to_numpy() / sec.length * nbin).astype(int), 0, nbin - 1)
        cov[r] = len(set(b.tolist())) / nbin
        w = sub["n_samples"].to_numpy(dtype=float)
        means[r] = dict(
            ratio_node=float(np.average(sub["ratio_node"], weights=w)),
            ratio_matched=float(np.average(sub["ratio_matched"], weights=w)),
            n_samples=int(w.sum()),
        )
    d = np.nan
    if len(means) >= 2:
        v = [means[r]["ratio_node"] for r in sorted(means)]
        d = float(abs(v[0] - v[1]))
    a = cells["a_long"].abs()
    return dict(
        n_cells=int(len(cells)),
        coverage_min=float(min(cov.values())) if cov else 0.0,
        coverage=cov,
        accept_rate=float(cells["accept_rate"].mean()) if len(cells) else 0.0,
        a_long_p90=float(a.quantile(0.9)) if len(cells) else float("nan"),
        ndt_long_signed=float(cells["ndt_long_signed"].mean()) if len(cells) else float("nan"),
        ndt_long_dev=float(cells["ndt_long_signed"].mean() - ndt_baseline)
        if len(cells) else float("nan"),
        samples_per_pass=float(cells["n_samples"].sum() / max(len(means), 1)) if len(cells) else 0.0,
        inter_run_dsf=d,
        per_run=means,
    )


def passes_gate(sc: dict, cfg: dict) -> list[str]:
    bad = []
    if sc["coverage_min"] < cfg["min_coverage"]:
        bad.append("B1")
    if sc["accept_rate"] < cfg["min_accept_rate"]:
        bad.append("B2")
    if not (sc["a_long_p90"] <= cfg["max_a_long_p90"]):
        bad.append("B3")
    if not (abs(sc["ndt_long_dev"]) <= cfg["max_ndt_long"]):
        bad.append("B4")
    if sc["samples_per_pass"] < cfg["min_samples_per_pass"]:
        bad.append("B6")
    return bad


# ---------------------------------------------------------------------------
# 検証: カバレッジバイアスが区間固定で消えるか
# ---------------------------------------------------------------------------
def coverage_bias_report(df: pd.DataFrame, chosen_cells: pd.DataFrame) -> None:
    runs = sorted(df["run"].unique())
    if len(runs) != 2:
        print("  (カバレッジバイアスの検証には走行 2 本が必要)")
        return
    key = ["ix", "iy", "iz", "dir"]
    print(f"{'対象':<28} {'量':<15} {'全セル差':>10} {'共通セル差':>12} {'カバレッジ由来':>14}")
    for label, d in (("全セル (現行)", df), ("確定区間のみ", chosen_cells)):
        if len(d) == 0:
            print(f"{label:<28} (該当セルなし)")
            continue
        a = d[d["run"] == runs[0]].set_index(key)
        b = d[d["run"] == runs[1]].set_index(key)
        common = a.index.intersection(b.index)
        for col in ("ratio_node", "ratio_matched"):
            if len(a) == 0 or len(b) == 0:
                continue
            dall = a[col].mean() - b[col].mean()
            dcom = (a.loc[common, col].mean() - b.loc[common, col].mean()) if len(common) else np.nan
            print(f"{label:<28} {col:<15} {100*dall:9.4f}% {100*dcom:11.4f}% "
                  f"{100*abs(dall-dcom):13.4f}%")
        print(f"{'':<28} {'セル数':<15} {len(a):9d}  {len(b):10d}  共通 {len(common):d} "
              f"(Jaccard {len(common)/max(1,len(a)+len(b)-len(common)):.2f})")


def main() -> None:
    p = argparse.ArgumentParser(
        description="Stage A の測定区間候補を sf_map.csv で採点する (Stage B)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("sections", type=Path, help="Stage A が出した sections.yaml")
    p.add_argument("sf_map", type=Path, help="plot_speed_scale_factor_map.py が出した sf_map.csv")
    p.add_argument("-o", "--output", type=Path, default=None, help="採点済み YAML")
    p.add_argument("--cell", type=float, default=25.0, help="sf_map のセルサイズ [m]")
    p.add_argument("--lateral-gate", type=float, default=8.0, help="セル割当の横方向ゲート [m]")
    p.add_argument("--max-dheading", type=float, default=60.0, help="進行方向の許容差 [deg]")
    p.add_argument("--min-coverage", type=float, default=DEFAULTS["min_coverage"])
    p.add_argument("--min-accept-rate", type=float, default=DEFAULTS["min_accept_rate"])
    p.add_argument("--max-a-long-p90", type=float, default=DEFAULTS["max_a_long_p90"])
    p.add_argument("--max-ndt-long", type=float, default=DEFAULTS["max_ndt_long"],
                   help="B4: ルート平均からの ndt_long_signed 偏差の上限 [m]")
    p.add_argument("--min-samples-per-pass", type=int, default=DEFAULTS["min_samples_per_pass"])
    p.add_argument("--target-precision", type=float, default=0.02,
                   help="1 走行で狙う精度 [%%]。必要な累積距離と周回数を算出する")
    p.add_argument("--coverage-bias", action="store_true",
                   help="区間固定でカバレッジバイアスが消えるかを検証して表示")
    args = p.parse_args()

    cfg = dict(
        min_coverage=args.min_coverage,
        min_accept_rate=args.min_accept_rate,
        max_a_long_p90=args.max_a_long_p90,
        max_ndt_long=args.max_ndt_long,
        min_samples_per_pass=args.min_samples_per_pass,
    )

    sections = load_sections(args.sections).sections
    df = load_cells(args.sf_map)
    runs = sorted(df["run"].unique())
    print(f"区間 {len(sections)} 本 / セル {len(df):,} 行 / 走行 {len(runs)} 本")
    for r in runs:
        print(f"  {r}: {(df['run']==r).sum()} セル")

    ndt_baseline = float(df["ndt_long_signed"].mean())
    print(f"  ndt_long_signed のルート全体平均 (B4 の基準線): {ndt_baseline:+.4f} m")

    rows = []
    kept_cells = []
    for s in sections:
        sc = score_section(s, df, args.cell, args.lateral_gate,
                           math.radians(args.max_dheading), ndt_baseline)
        bad = passes_gate(sc, cfg)
        rows.append((s, sc, bad))
        if not bad:
            kept_cells.append(assign_cells(s, df, args.lateral_gate,
                                           math.radians(args.max_dheading)))

    print(f"\n{'id':>8} {'長さm':>6} {'セル':>4} {'被覆':>6} {'採択':>6} {'|a|p90':>7} "
          f"{'ndt偏差m':>9} {'/pass':>6} {'走行間Δ%':>9}  判定")
    for s, sc, bad in rows:
        print(f"{s.section_id:>8} {s.length:6.0f} {sc['n_cells']:4d} "
              f"{sc['coverage_min']:6.2f} {sc['accept_rate']:6.2f} "
              f"{sc['a_long_p90']:7.3f} {sc['ndt_long_dev']:9.4f} "
              f"{sc['samples_per_pass']:6.0f} "
              f"{100*sc['inter_run_dsf'] if np.isfinite(sc['inter_run_dsf']) else float('nan'):9.4f}  "
              f"{'OK' if not bad else 'NG:'+','.join(bad)}")

    ok = [(s, sc) for s, sc, bad in rows if not bad]
    ok.sort(key=lambda x: (np.inf if not np.isfinite(x[1]["inter_run_dsf"])
                           else x[1]["inter_run_dsf"]))
    total = sum(s.length for s, _ in ok)
    print(f"\n=== 採用 {len(ok)} 区間 / 合計 {total:,.0f} m ===")
    for s, sc in ok:
        print(f"  {s.section_id} {s.length:6.0f} m  走行間Δ {100*sc['inter_run_dsf']:.4f}%  "
              f"lanelets {','.join(s.lanelet_ids[:3])}")

    # --- 目標精度に必要な周回数 (検証7) ---------------------------------
    tgt = args.target_precision / 100.0
    need_n = (SIGMA_PER_SAMPLE / tgt) ** 2
    need_m = need_n / SAMPLES_PER_METRE
    print(f"\n=== 目標精度 {args.target_precision}% に必要な蓄積 ===")
    print(f"  1 サンプル σ = {SIGMA_PER_SAMPLE*100:.2f}% (実測) → 必要サンプル {need_n:,.0f} 個 "
          f"= 累積 {need_m:,.0f} m")
    if total > 0:
        print(f"  確定区間 {total:,.0f} m → 必要パス数 {need_m/total:.1f} 回")
        print(f"  ※ これはランダム成分のみ。走行間再現性 σ_run は別物で、"
              f"本ツールでは測れない (TODO#1 / S2-1 の対象)")
    else:
        print("  確定区間が 0 m のため算出不可")

    # --- カバレッジバイアスの消失確認 (検証6) ---------------------------
    if args.coverage_bias:
        print(f"\n=== 検証: 区間固定でカバレッジ由来項が落ちるか ===")
        chosen = (pd.concat(kept_cells).drop_duplicates(subset=["run", "ix", "iy", "iz", "dir"])
                  if kept_cells else df.iloc[0:0])
        coverage_bias_report(df, chosen)

    if args.output:
        import yaml  # noqa: PLC0415

        doc = yaml.safe_load(args.sections.read_text(encoding="utf-8"))
        doc["meta"]["stage"] = "A+B"
        doc["meta"]["scored_with_runs"] = runs
        doc["meta"]["stage_b_criteria"] = cfg
        by_id = {s.section_id: sc for s, sc, _ in rows}
        bad_by_id = {s.section_id: bad for s, _, bad in rows}
        keep = []
        for entry in doc["sections"]:
            sc = by_id[entry["section_id"]]
            entry["stage_b"] = {
                "coverage_min": round(sc["coverage_min"], 3),
                "accept_rate": round(sc["accept_rate"], 3),
                "a_long_p90": round(sc["a_long_p90"], 4) if np.isfinite(sc["a_long_p90"]) else None,
                "ndt_long_signed": round(sc["ndt_long_signed"], 5)
                if np.isfinite(sc["ndt_long_signed"]) else None,
                "ndt_long_dev": round(sc["ndt_long_dev"], 5)
                if np.isfinite(sc["ndt_long_dev"]) else None,
                "samples_per_pass": round(sc["samples_per_pass"], 1),
                "inter_run_dsf": round(sc["inter_run_dsf"], 6)
                if np.isfinite(sc["inter_run_dsf"]) else None,
                "rejected_by": bad_by_id[entry["section_id"]] or None,
            }
            if not bad_by_id[entry["section_id"]]:
                keep.append(entry)
        # Stage B で落ちた相手を指したままの paired_with は外す。
        # 残すと下流の双方向平均が存在しない区間を参照してしまう。
        kept_ids = {e["section_id"] for e in keep}
        dropped_pairs = []
        for e in keep:
            pw = e.get("paired_with")
            if pw and pw != "null" and pw not in kept_ids:
                dropped_pairs.append((e["section_id"], pw))
                e["paired_with"] = None
            elif pw == "null":
                e["paired_with"] = None
        if dropped_pairs:
            print("  双方向の対が片側だけ残ったため paired_with を外した区間:")
            for a, b in dropped_pairs:
                print(f"    {a} (対 {b} は Stage B で棄却)")
        doc["sections"] = keep
        doc["meta"]["n_sections"] = len(keep)
        doc["meta"]["n_bidirectional_pairs"] = sum(
            1 for e in keep if e.get("paired_with")) // 2
        doc["meta"]["total_length_m"] = round(total, 1)
        args.output.write_text(yaml.safe_dump(doc, allow_unicode=True, sort_keys=False),
                               encoding="utf-8")
        print(f"\n出力: {args.output} (採用 {len(keep)} 区間)")


if __name__ == "__main__":
    main()
