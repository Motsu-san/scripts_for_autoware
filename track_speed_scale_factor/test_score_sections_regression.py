#!/usr/bin/env python3
"""score_sf_measurement_sections.py を sfagg.sections に載せ替えても結果が変わらないことの回帰テスト。

設計 (offline_aggregation.md §実装順序 #2 / §既存ファイルへの変更):

    `load_sections`/幾何を `sfagg.sections` から import に置換
    (回帰テストで標準出力バイト一致を確認、一致しなければ import を諦めて重複を許容)

やり方: **載せ替え前の実装をこのファイルに凍結して持ち**、score モジュールの
`Section` / `load_sections` / `assign_cells` を差し替えた状態と差し替えない状態で
同じ入力を流し、標準出力と出力 YAML をバイト比較する。

  ┌─ FROZEN_* (下記)  = 2026-09-04 の載せ替え直前のコード。**編集しないこと**
  └─ sfagg.sections   = 載せ替え後

`speed_scale_place_dependency` は git 管理外なので「以前の版」を VCS から引けない。
凍結コピーを持つのが再現可能な唯一の形。凍結側を直したくなったら、それは
「幾何を変えた」ということなので、テストを直すのではなく設計に戻る。

合成データだけで完結するので実地図も実 bag も要らない。実ファイルがあれば追加で回す:

    python3 test_score_sections_regression.py
    python3 test_score_sections_regression.py \
        --sections ~/autoware_map/odaiba_rinkai/1155-.../sf_measurement_sections.yaml \
        --sf-map ~/autoware/sf_map.csv
"""

from __future__ import annotations

import argparse
import io
import math
import shutil
import sys
import tempfile
from contextlib import redirect_stdout
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))

_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


# ===========================================================================
# 載せ替え前の実装 (2026-09-04 凍結。編集しないこと)
# ===========================================================================
@dataclass
class FrozenSection:
    section_id: str
    lanelet_ids: List[str]
    heading: float
    length: float
    polyline: np.ndarray
    stage_a: dict
    paired_with: Optional[str]
    arc: np.ndarray


def frozen_load_sections(path: Path) -> tuple[List[FrozenSection], dict]:
    import yaml

    doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    out = []
    for s in doc.get("sections") or []:
        P = np.asarray(s["polyline"], dtype=float)
        arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1))]
        out.append(
            FrozenSection(
                section_id=s["section_id"],
                lanelet_ids=[str(x) for x in s["lanelet_ids"]],
                heading=float(s["heading_rad"]),
                length=float(s["length_m"]),
                polyline=P,
                stage_a=s.get("stage_a", {}),
                paired_with=s.get("paired_with") if s.get("paired_with") != "null" else None,
                arc=arc,
            )
        )
    return out, doc.get("meta", {})


def frozen_assign_cells(sec, df: pd.DataFrame, lateral: float, max_dheading: float):
    P = sec.polyline[:, :2]
    Q = df[["x", "y"]].to_numpy()
    best_t = np.full(len(Q), np.nan)
    best_d = np.full(len(Q), np.inf)
    for k in range(len(P) - 1):
        a, b = P[k], P[k + 1]
        d = b - a
        L2 = float(d @ d)
        if L2 < 1e-9:
            continue
        t = np.clip(((Q - a) @ d) / L2, 0.0, 1.0)
        proj = a + t[:, None] * d
        dist = np.hypot(*(Q - proj).T)
        m = dist < best_d
        best_d[m] = dist[m]
        best_t[m] = sec.arc[k] + t[m] * math.sqrt(L2)
    dh = np.abs(((np.arctan2(df["hy"], df["hx"]).to_numpy() - sec.heading + math.pi)
                 % (2 * math.pi)) - math.pi)
    sel = (best_d <= lateral) & (dh <= max_dheading)
    out = df[sel].copy()
    out["t_along"] = best_t[sel]
    out["lat"] = best_d[sel]
    return out


# ===========================================================================
# 合成データ
# ===========================================================================
def synth_sections(path: Path) -> Path:
    """3 区間。直線・折れ曲がり・折り返し (s が単調でない投影を作る) を混ぜる。"""
    import yaml

    def poly(pts):
        return [[float(x), float(y), 4.0] for x, y in pts]

    straight = [(0.0 + 5 * i, 0.0) for i in range(41)]            # 200 m 直線 (東向き)
    bend = [(0.0 + 5 * i, 0.0) for i in range(21)] + \
           [(100.0 + 5 * i * math.cos(0.4), 5 * i * math.sin(0.4)) for i in range(1, 21)]
    hook = [(0.0, 100.0 + 5 * i) for i in range(21)] + \
           [(5 * i, 200.0) for i in range(1, 21)]

    def sec(sid, pts, heading, paired=None):
        P = np.asarray(poly(pts), dtype=float)
        L = float(np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1).sum())
        return {
            "section_id": sid,
            "lanelet_ids": [f"{int(sid[-1]) * 100 + 1}", f"{int(sid[-1]) * 100 + 2}"],
            "heading_rad": round(heading, 4),
            "s_start_m": 0.0,
            "s_end_m": round(L, 1),
            "length_m": round(L, 1),
            "stage_a": {"grade": 0.001, "curvature_radius_min_m": 3000.0,
                        "stop_feature_clearance_m": 120.0,
                        "degenerate_area_clearance_m": 600.0, "speed_limit_kmh": 40.0},
            "paired_with": paired,
            "polyline": P.tolist(),
        }

    doc = {
        "meta": {
            "map_file": "synthetic.osm",
            "map_version": "0",
            "map_sha256": "0" * 64,
            "frame": "local",
            "stage": "A",
            "criteria": {"sample_step": 5.0, "min_length": 100.0},
            "n_sections": 3,
            "total_length_m": 600.0,
        },
        "sections": [sec("sf_001", straight, 0.0),
                     sec("sf_002", bend, 0.2),
                     sec("sf_003", hook, math.pi / 2)],
    }
    path.write_text(yaml.safe_dump(doc, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return path


SF_MAP_COLUMNS = ["run", "ix", "iy", "iz", "dir", "x", "y", "z", "s", "n_samples", "n_passes",
                  "ratio_node", "ratio_matched", "anom_node", "anom_matched", "se_node",
                  "v_wheel", "a_long", "accel_bias_pred", "pitch", "yaw_rate",
                  "ndt_long_signed", "t_since_start", "accept_rate", "z_range"]


def synth_sf_map(path: Path, n_runs: int = 2, seed: int = 7) -> Path:
    """3 区間に沿ったセルを 2 走行分。横方向ゲート・進行方向ゲートの境界も踏ませる。"""
    rng = np.random.default_rng(seed)
    rows = []
    tracks = [
        # (始点, 方向, 本数, 横オフセット) — 3 本目は逆向きなので進行方向ゲートで落ちるはず
        ((0.0, 0.0), 0.0, 45, 0.0),
        ((0.0, 0.0), 0.4, 45, 0.0),
        ((220.0, 0.0), math.pi, 45, 0.0),
        ((0.0, 100.0), math.pi / 2, 45, 0.0),
        ((0.0, 12.0), 0.0, 45, 0.0),      # 横 12 m。lateral_gate 8.0 の外
        ((0.0, 6.0), 0.0, 45, 0.0),       # 横 6 m。ゲート内
    ]
    for r in range(n_runs):
        run = f"synthetic_run{r + 1}.db3"
        t = 0.0
        for ti, (p0, hd, n, _off) in enumerate(tracks):
            for i in range(n):
                s = 5.0 * i
                x = p0[0] + s * math.cos(hd)
                y = p0[1] + s * math.sin(hd)
                t += 2.0
                rows.append({
                    "run": run,
                    "ix": int(round(x / 24.8)), "iy": int(round(y / 24.8)), "iz": ti,
                    "dir": ti % 2,
                    "x": x + rng.normal(0, 0.02), "y": y + rng.normal(0, 0.02), "z": 4.0,
                    "s": t * 5.0,
                    "n_samples": int(rng.integers(4, 12)),
                    "n_passes": 1,
                    "ratio_node": 0.9970 + rng.normal(0, 3e-4) + 2e-4 * r,
                    "ratio_matched": 0.9968 + rng.normal(0, 3e-4) + 2e-4 * r,
                    "anom_node": rng.normal(0, 5e-4), "anom_matched": rng.normal(0, 5e-4),
                    "se_node": 3e-4,
                    "v_wheel": 9.0 + rng.normal(0, 0.3),
                    "a_long": rng.normal(0, 0.08),
                    "accel_bias_pred": 0.1, "pitch": 0.003,
                    "yaw_rate": rng.normal(0, 0.004),
                    "ndt_long_signed": -0.024 + rng.normal(0, 0.02),
                    "t_since_start": t,
                    "accept_rate": float(rng.uniform(0.9, 1.0)),
                    "z_range": 0.16,
                })
    pd.DataFrame(rows)[SF_MAP_COLUMNS].to_csv(path, index=False)
    return path


# ===========================================================================
# 比較
# ===========================================================================
def run_score(sections: Path, sf_map: Path, out_yaml: Path, frozen: bool) -> str:
    """score_sf_measurement_sections.main() を捕まえて標準出力を返す。

    `frozen=True` のときだけ `Section` / `load_sections` / `assign_cells` を
    凍結コピーに差し替える。それ以外は同じコードが走る。
    """
    import score_sf_measurement_sections as score

    saved = (score.load_sections, score.assign_cells)
    if frozen:
        score.load_sections = lambda p: _FrozenSet(frozen_load_sections(p)[0])
        score.assign_cells = frozen_assign_cells
    argv = sys.argv
    sys.argv = ["score_sf_measurement_sections.py", str(sections), str(sf_map),
                "-o", str(out_yaml), "--coverage-bias"]
    buf = io.StringIO()
    try:
        with redirect_stdout(buf):
            score.main()
    finally:
        sys.argv = argv
        score.load_sections, score.assign_cells = saved
    # 出力パスだけはテスト側で変えるので、比較から外すために伏せ字にする。
    return buf.getvalue().replace(str(out_yaml), "<OUT>")


class _FrozenSet:
    """凍結側の `load_sections` を新 API (`.sections`) に合わせる薄いラッパ。"""

    def __init__(self, sections):
        self.sections = sections


def compare(label: str, sections: Path, sf_map: Path, tmp: Path) -> None:
    a_yaml, b_yaml = tmp / f"{label}_frozen.yaml", tmp / f"{label}_sfagg.yaml"
    a = run_score(sections, sf_map, a_yaml, frozen=True)
    b = run_score(sections, sf_map, b_yaml, frozen=False)
    if a != b:
        import difflib
        print("".join(difflib.unified_diff(a.splitlines(True), b.splitlines(True),
                                           "frozen", "sfagg"))[:2000])
    check(f"{label}: 標準出力がバイト一致", a == b, f"{len(a):,} bytes")
    ya, yb = a_yaml.read_bytes(), b_yaml.read_bytes()
    check(f"{label}: 出力 YAML がバイト一致", ya == yb, f"{len(ya):,} bytes")


def compare_geometry(label: str, sections: Path, sf_map: Path) -> None:
    """幾何そのものを配列レベルで突き合わせる (標準出力の丸めで隠れる差を拾う)。"""
    import score_sf_measurement_sections as score
    from sfagg import sections as sfsec

    frozen, _ = frozen_load_sections(sections)
    new = sfsec.load_sections(sections).sections
    check(f"{label}: 区間数が一致", len(frozen) == len(new), f"{len(frozen)}")

    df = score.load_cells(sf_map)
    worst_s = worst_lat = 0.0
    same_sel = True
    same_meta = True
    for fs, ns in zip(frozen, new):
        same_meta &= (fs.section_id == ns.section_id and fs.lanelet_ids == ns.lanelet_ids
                      and fs.heading == ns.heading_rad and fs.length == ns.length_m
                      and np.array_equal(fs.polyline, ns.polyline)
                      and np.allclose(fs.arc, ns.arc, rtol=0, atol=0))
        for lateral, dh_deg in ((8.0, 60.0), (2.0, 15.0), (50.0, 179.0)):
            dh = math.radians(dh_deg)
            fa = frozen_assign_cells(fs, df, lateral, dh)
            sel, s_along, lat_abs = sfsec.assign_points(
                ns, df[["x", "y"]].to_numpy(),
                np.arctan2(df["hy"], df["hx"]).to_numpy(), lateral, dh)
            same_sel &= (len(fa) == int(sel.sum())
                         and np.array_equal(fa.index.to_numpy(), np.where(sel)[0]))
            if len(fa):
                worst_s = max(worst_s, float(np.abs(fa["t_along"].to_numpy()
                                                    - s_along[sel]).max()))
                worst_lat = max(worst_lat, float(np.abs(fa["lat"].to_numpy()
                                                        - lat_abs[sel]).max()))
    check(f"{label}: Section のフィールドが一致", same_meta)
    check(f"{label}: 採択セルの集合が一致 (3 通りのゲート)", same_sel)
    # 幾何は同じだが式の形が違う (旧: セグメントを 1 本ずつ走査 + np.hypot /
    # 新: ベクトル化 + np.linalg.norm) ので、最下位ビットまでは一致しない。
    # 実測 1e-14 m ＝ 弧長 200 m に対し 1e-16 の相対差で、gate も表示桁も動かない。
    check(f"{label}: 弧長 s が 1e-9 m 以内で一致", worst_s < 1e-9, f"max |Δs| = {worst_s:.3e} m")
    check(f"{label}: 横距離が 1e-9 m 以内で一致", worst_lat < 1e-9,
          f"max |Δlat| = {worst_lat:.3e} m")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sections", type=Path, default=None, help="実データの sections.yaml")
    ap.add_argument("--sf-map", type=Path, default=None, help="実データの sf_map.csv")
    ap.add_argument("--keep", action="store_true", help="一時ディレクトリを残す")
    args = ap.parse_args()

    tmp = Path(tempfile.mkdtemp(prefix="sfagg_score_regr_"))
    try:
        print("[1] 合成データ")
        s = synth_sections(tmp / "sections.yaml")
        m = synth_sf_map(tmp / "sf_map.csv")
        compare_geometry("合成", s, m)
        compare("合成", s, m, tmp)

        if args.sections and args.sf_map:
            print("\n[2] 実データ")
            if not args.sections.exists() or not args.sf_map.exists():
                check("実データが存在する", False, f"{args.sections} / {args.sf_map}")
            else:
                compare_geometry("実データ", args.sections, args.sf_map)
                compare("実データ", args.sections, args.sf_map, tmp)
        else:
            print("\n[2] 実データ  (--sections / --sf-map の指定が無いので省略)")
    finally:
        if args.keep:
            print(f"\n一時ディレクトリ: {tmp}")
        else:
            shutil.rmtree(tmp, ignore_errors=True)

    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全て一致。sfagg.sections への載せ替えで結果は変わらない。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
