#!/usr/bin/env python3
"""bag の pose から「走ったルート」のセル CSV を作る。

用途は `extract_sf_measurement_sections.py --validate <csv>` の 1 つだけ:

    地図の勾配が実測 pitch を予測できているかの回帰で、**座標系と勾配計算を検算する**。
    物理的に pitch = -atan(grade) + (IMU 取付けバイアス) なので、傾きが -1 付近・
    corr が -0.83 付近に出れば座標系・勾配計算・セル紐付けがすべて正しい。
    **新しい地図では必ず回すこと。**

これに必要な列 (x, y, pitch) を持つ CSV は、これまで `plot_speed_scale_factor_map.py`
(2,725 行・ROS 依存・15 図表) の `sf_map.csv` しか無かった。新しい地図のためにあれを
回すのは重いので、bag の pose から直接作る。

> **ルート限定 (旧 `--route-from-cells`) 用ではない。** 2026-09-08 に廃止した。
> 「実際に走った道だけ残す」のは Stage B (`rescore_sf_sections_arc.py` の B1 と
> coverage >= 0.98) の仕事で、Stage A 側でマスクをかけると A9 のグルーピング前に
> AND されて区間を途中で切ってしまう。理由は
> `extract_sf_measurement_sections.py` 冒頭の「ルート限定を廃止した理由」。

出力は `sf_map.csv` のサブセット (同名の列を同じ意味で持つ):

    ix, iy, iz, dir, x, y, z, pitch, yaw, v_mean, v_min, n_samples, runs

`dir` は `plot_speed_scale_factor_map.py:849` と同じ定義 (セル内の最初のサンプルの
方位との内積の符号)。**往復走行がどのセルで重なっているかがこれで分かる**ので、
往と復を別系列として扱うときの材料になる (設計 §未決事項 4)。

使い方:
    sf_route_cells.py --bag <bag1> --bag <bag2> ... -o route_cells.csv
    python3 extract_sf_measurement_sections.py <new_map.osm> \\
        --validate route_cells.csv -o candidates.yaml
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path
from typing import Optional, Sequence

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import bagio  # noqa: E402
from sfagg import observable as sfobs  # noqa: E402

# `plot_speed_scale_factor_map.py` の既定と揃える（--cell 24.8 / --cell-z 20.0）。
DEFAULT_CELL_XY_M = 24.8
DEFAULT_CELL_Z_M = 20.0
# 測定区間は `min_speed` 6.0 m/s を要求するので、それ未満の場所に区間は置けない。
# pitch も停車・低速で荒れるため、既定でここで切る（検算の精度にも効く）。
DEFAULT_MIN_SPEED = 6.0

COLUMNS = ("ix", "iy", "iz", "dir", "x", "y", "z", "pitch", "yaw",
           "v_mean", "v_min", "n_samples", "runs")


def sample_run(path: str, run_id: str, min_speed: float,
               storage_id: Optional[str] = None,
               reader: str = "auto") -> dict:
    """1 走行分の pose を (x, y, z, pitch, yaw, v) に落とす。

    車輪速は pose の時刻に線形内挿する（`sfagg.observable.integrate_velocity` と
    同じ扱い。外挿はしない）。
    """
    run = bagio.open_run(path, storage_id=storage_id, reader=reader).load(
        keys=("pose", "velocity"), run_id=run_id)
    if not len(run.pose):
        raise SystemExit(f"{path}: pose が無い")
    p = run.pose
    yaw, pitch = sfobs.quat_to_yaw_pitch(p["qx"], p["qy"], p["qz"], p["qw"])

    v = np.full(len(p), np.nan)
    if len(run.velocity):
        tv = run.velocity.t_ns.astype(np.float64)
        # pose が車輪速の記録範囲の外に出ている区間は nan のまま（外挿しない）。
        inside = (p.t_ns >= run.velocity.t_ns[0]) & (p.t_ns <= run.velocity.t_ns[-1])
        v[inside] = np.interp(p.t_ns[inside].astype(np.float64), tv,
                              run.velocity["longitudinal_velocity"])

    keep = np.isfinite(v) & (v >= min_speed) if min_speed > 0 else np.isfinite(v)
    return {"run_id": run.run_id, "n_pose": len(p), "n_keep": int(keep.sum()),
            "x": p["x"][keep], "y": p["y"][keep], "z": p["z"][keep],
            "pitch": pitch[keep], "yaw": yaw[keep], "v": v[keep],
            "t_ns": p.t_ns[keep]}


def build_cells(runs: Sequence[dict], cell_xy: float, cell_z: float,
                split_direction: bool = True) -> list[dict]:
    """セルに落として集約する。`plot_speed_scale_factor_map.py::assign_cells` と同じ格子。"""
    x = np.concatenate([r["x"] for r in runs])
    y = np.concatenate([r["y"] for r in runs])
    z = np.concatenate([r["z"] for r in runs])
    pitch = np.concatenate([r["pitch"] for r in runs])
    yaw = np.concatenate([r["yaw"] for r in runs])
    v = np.concatenate([r["v"] for r in runs])
    rid = np.concatenate([np.full(len(r["x"]), i) for i, r in enumerate(runs)])
    # 走行順・時刻順（`dir` の基準方位を決定論的にするため）。
    order = np.lexsort((np.concatenate([r["t_ns"] for r in runs]), rid))
    x, y, z, pitch, yaw, v, rid = (a[order] for a in (x, y, z, pitch, yaw, v, rid))

    ox = math.floor(x.min() / cell_xy) * cell_xy
    oy = math.floor(y.min() / cell_xy) * cell_xy
    oz = math.floor(z.min() / cell_z) * cell_z
    ix = np.floor((x - ox) / cell_xy).astype(int)
    iy = np.floor((y - oy) / cell_xy).astype(int)
    iz = np.floor((z - oz) / cell_z).astype(int)

    hx, hy = np.cos(yaw), np.sin(yaw)
    out: dict[tuple, dict] = {}
    base: dict[tuple, tuple] = {}
    for i in range(len(x)):
        geo = (ix[i], iy[i], iz[i])
        if geo not in base:
            base[geo] = (hx[i], hy[i])
        if split_direction:
            bx, by = base[geo]
            d = 0 if hx[i] * bx + hy[i] * by >= 0.0 else 1
        else:
            d = 0
        key = geo + (d,)
        c = out.setdefault(key, {"x": [], "y": [], "z": [], "pitch": [], "yaw": [],
                                 "v": [], "runs": set()})
        c["x"].append(x[i]); c["y"].append(y[i]); c["z"].append(z[i])
        c["pitch"].append(pitch[i]); c["yaw"].append(yaw[i]); c["v"].append(v[i])
        c["runs"].add(int(rid[i]))

    rows = []
    for (cix, ciy, ciz, d), c in sorted(out.items()):
        rows.append({
            "ix": cix, "iy": ciy, "iz": ciz, "dir": d,
            "x": float(np.mean(c["x"])), "y": float(np.mean(c["y"])),
            "z": float(np.mean(c["z"])),
            "pitch": float(np.mean(c["pitch"])),
            # 方位は円周量なので単純平均しない。
            "yaw": float(math.atan2(float(np.mean(np.sin(c["yaw"]))),
                                    float(np.mean(np.cos(c["yaw"]))))),
            "v_mean": float(np.mean(c["v"])), "v_min": float(np.min(c["v"])),
            "n_samples": len(c["x"]), "runs": len(c["runs"]),
        })
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description="bag の pose から Stage A 用のルートセル CSV を作る",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("--bag", action="append", required=True,
                    help="bag ディレクトリ / .db3 / .mcap。複数指定可 "
                         "(ID=PATH の形も受ける)")
    ap.add_argument("-o", "--output", type=Path, default=Path("route_cells.csv"))
    ap.add_argument("--cell", type=float, default=DEFAULT_CELL_XY_M,
                    help="水平セルサイズ [m]")
    ap.add_argument("--cell-z", type=float, default=DEFAULT_CELL_Z_M,
                    help="高さ方向のセルサイズ [m] (高架/トンネルの分離用)")
    ap.add_argument("--min-speed", type=float, default=DEFAULT_MIN_SPEED,
                    help="この速度未満のサンプルを捨てる [m/s]。"
                         "0 にするとルート全体が入る (pitch の検算精度は落ちる)")
    ap.add_argument("--no-split-direction", action="store_true",
                    help="dir を常に 0 にする (往復を分けない)")
    ap.add_argument("--storage-id", default=None)
    ap.add_argument("--reader", choices=("auto", "cdr", "ros"), default="auto")
    args = ap.parse_args(argv)

    runs = []
    for spec in args.bag:
        rid, _, path = spec.partition("=")
        if not path:
            rid, path = "", rid
        r = sample_run(path, rid, args.min_speed, args.storage_id, args.reader)
        runs.append(r)
        print(f"  {r['run_id']}: pose {r['n_pose']:,} / "
              f"v>={args.min_speed:g} m/s の採用 {r['n_keep']:,}")

    rows = build_cells(runs, args.cell, args.cell_z,
                       split_direction=not args.no_split_direction)
    with args.output.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS)
        w.writeheader()
        w.writerows(rows)

    n_rev = sum(1 for r in rows if r["dir"] == 1)
    geo = {(r["ix"], r["iy"], r["iz"]) for r in rows}
    print(f"\n  セル {len(rows)} 個 (幾何セル {len(geo)} 個 / "
          f"うち逆向き dir=1 が {n_rev} 個)")
    if n_rev:
        both = len(rows) - len(geo)
        print(f"  ★ 往復で重なっている幾何セルが {both} 個ある。"
              "**往と復は別系列として集計すること** "
              "(勾配起因の方向差 0.13〜0.17% が x̂ に乗る)")
    print(f"  z レンジ {min(r['z'] for r in rows):.1f}〜"
          f"{max(r['z'] for r in rows):.1f} m")
    print(f"  {args.output}")
    print("\n次の手順:")
    print("  python3 extract_sf_measurement_sections.py <new_map.osm> \\")
    print(f"      --validate {args.output} --sweep   # まず何区間 / 何 m 取れるか見る")
    print("  (ルート限定は不要。走った道だけ残すのは Stage B の仕事)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
