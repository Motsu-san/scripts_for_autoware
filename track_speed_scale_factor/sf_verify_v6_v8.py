#!/usr/bin/env python3
"""V6 / V8 の検証（実装 #12）。

設計: docs/localization/sigma_run/speed_scale_estimator_offline_aggregation.md §検証
      docs/localization/phase_D/phase_d_execution_plan.md §4

    V6  ティック集計とのクロスチェック。`ticks.csv` から従来方式（ノードと同じ流儀）で
        区間集計し、区間弧長比との**差が説明できること**。一致は要求しない
    V8  欠損への頑健性。① 区間を途中で外れた走行 ② IMU 欠落 ③ ndt 欠落
        ④ debug_info を落としても x̂ と P2 が変わらない ⑤ environment_adaptor 無し

使い方:
    # V6（bag は要らない。Stage 1 の出力だけ）
    sf_verify_v6_v8.py v6 --runs runs_sw53_pa

    # V8（bag を db3 ごと写して topic を落とす。1 本あたり 170 MB 程度の一時ファイル）
    sf_verify_v6_v8.py v8 --bag <bag dir> --sections sf_measurement_sections_sw_...yaml \\
        --run-id 113252 [--work /tmp/v8] [--keep]

exit 0 = 全項目 OK / 1 = NG あり
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import shutil
import sqlite3
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Optional, Sequence

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import bagio as sfbag  # noqa: E402
from sfagg import debug_info as sfdi  # noqa: E402

HERE = Path(__file__).resolve().parent
_FAILED: list[str] = []
TICK_DT_S = 0.3           # 実測のティック間隔（median 0.30001 s）


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def _g(t, k):
    try:
        return t[k]
    except KeyError:
        return None


# ---------------------------------------------------------------------------
# V6
# ---------------------------------------------------------------------------
def tick_ratio(ticks: Sequence, key: str = "v_wheel_win") -> Optional[float]:
    """ノードと同じ流儀: 窓内の採択ティックで Σv_pose / Σv_wheel。"""
    num = [_g(t, "v_pose") for t in ticks]
    den = [_g(t, key) for t in ticks]
    ok = [(a, b) for a, b in zip(num, den) if a is not None and b is not None and b > 0]
    if not ok:
        return None
    return sum(a for a, _ in ok) / sum(b for _, b in ok)


def v6_section(st, row: dict) -> Optional[dict]:
    """1 パスぶんの内訳。差 D を 射影 / 窓ズレ / 量子化 / ティック雑音 に分ける。"""
    t0, t1 = int(row["t_entry_ns"]), int(row["t_exit_ns"])
    w = [t for t in st.in_window(t0, t1) if t.accepted]
    if len(w) < 3:
        return None
    x_arc, x_chord = float(row["x_hat_arc"]), float(row["x_hat_chord"])
    R = tick_ratio(w)
    if R is None:
        return None
    d_total = R / x_arc - 1.0

    # ① 射影（弧長 vs 弦長）。v_pose は姿勢の直線変位/Δt なので弦長側に寄る
    d_proj = x_chord / x_arc - 1.0

    # ② 窓ズレ（半ティック ±0.15 s）。窓の端をまたぐティックを按分していないぶん
    half = int(TICK_DT_S / 2 * 1e9)
    shifted = []
    for a, b in ((+half, -half), (-half, +half), (+half, +half), (-half, -half)):
        ws = [t for t in st.in_window(t0 + a, t1 + b) if t.accepted]
        r = tick_ratio(ws) if len(ws) >= 3 else None
        if r is not None:
            shifted.append(r / x_arc - 1.0)
    d_win = (max(shifted) - min(shifted)) / 2 if shifted else float("nan")

    # ③ 量子化（車輪速の分解能）。v_wheel_point の最小差から一様分布の 1σ
    vw = np.array([_g(t, "v_wheel_point") for t in w
                   if _g(t, "v_wheel_point") is not None], float)
    q = float(np.diff(np.unique(np.round(vw, 12))).min()) if vw.size > 2 else float("nan")
    d_quant = (q / math.sqrt(12) / float(np.mean(vw)) / math.sqrt(len(w))
               if vw.size > 2 else float("nan"))

    # ④ ティック雑音。ティックごとの比のばらつきから SE
    r_i = np.array([_g(t, "v_pose") / _g(t, "v_wheel_win") for t in w
                    if _g(t, "v_pose") is not None and _g(t, "v_wheel_win")], float)
    se = float(np.std(r_i, ddof=1) / math.sqrt(r_i.size)) if r_i.size > 2 else float("nan")

    resid = d_total - d_proj
    return {"section_id": row["section_id"], "n_ticks": len(w),
            "duration_s": float(row["duration_s"]),
            "coverage": len(w) * TICK_DT_S / float(row["duration_s"]),
            "x_hat_arc": x_arc, "R": R, "d_total": d_total, "d_proj": d_proj,
            "d_win": d_win, "d_quant": d_quant, "tick_sd": float(np.std(r_i, ddof=1)),
            "se": se, "resid": resid, "resid_over_se": resid / se if se else float("nan")}


def run_v6(runs_dir: Path, k_sigma: float = 3.0) -> None:
    print(f"=== V6 ティック集計 vs 区間弧長比（{runs_dir}）===")
    print("  差 D = ティック集計 / 区間弧長比 − 1 を、射影・窓ズレ・量子化・ティック雑音に分ける")
    print("  **一致は要求しない**（設計）。見るのは「残差がティック雑音の SE で説明できるか」")
    rows: list[dict] = []
    for ticks_path in sorted(runs_dir.glob("*.ticks.csv.gz")):
        rid = ticks_path.name.split(".")[0]
        passes = runs_dir / f"{rid}.passes.csv"
        if not passes.exists():
            continue
        st = sfdi.read_ticks_csv(ticks_path)
        print(f"\n  {rid}")
        print(f"    {'区間':>8} {'ticks':>5} {'被覆':>6} {'D':>9} {'射影':>9} "
              f"{'窓ズレ':>8} {'量子化':>9} {'tick sd':>8} {'SE':>8} {'残差/SE':>8}")
        for row in csv.DictReader(passes.open()):
            if row["found"] != "True":
                continue
            d = v6_section(st, row)
            if d is None:
                print(f"    {row['section_id']:>8}  採択ティックが 3 本未満")
                continue
            rows.append(d)
            print(f"    {d['section_id']:>8} {d['n_ticks']:5d} {100 * d['coverage']:5.0f}% "
                  f"{100 * d['d_total']:+8.4f}% {100 * d['d_proj']:+8.4f}% "
                  f"{100 * d['d_win']:7.4f}% {100 * d['d_quant']:8.5f}% "
                  f"{100 * d['tick_sd']:7.3f}% {100 * d['se']:7.4f}% "
                  f"{d['resid_over_se']:+8.2f}")
    if not rows:
        check("V6 材料がある", False, f"{runs_dir} に ticks.csv.gz / passes.csv が無い")
        return

    worst = max(abs(r["resid_over_se"]) for r in rows)
    check(f"V6 残差はティック雑音の {k_sigma:g}σ 以内（= 差が説明できる）",
          worst <= k_sigma, f"最大 {worst:.2f}σ / {len(rows)} パス")
    se_med = float(np.median([r["se"] for r in rows]))
    check("V6 ティック集計は区間弧長比より 1 桁以上粗い（一致を要求しない根拠）",
          se_med > 10 * 7.2e-5, f"ティック SE 中央値 {100 * se_med:.4f}% vs 加重SE 0.0072%")
    q_med = float(np.median([r["d_quant"] for r in rows if math.isfinite(r["d_quant"])]))
    check("V6 量子化は効かない（< 0.001%）", q_med < 1e-5, f"中央値 {100 * q_med:.6f}%")
    win_med = float(np.median([r["d_win"] for r in rows if math.isfinite(r["d_win"])]))
    print(f"\n  内訳の中央値: 射影 {100 * np.median([r['d_proj'] for r in rows]):+.4f}%  "
          f"窓ズレ {100 * win_med:.4f}%  量子化 {100 * q_med:.6f}%  "
          f"ティック SE {100 * se_med:.4f}%  被覆 "
          f"{100 * np.median([r['coverage'] for r in rows]):.0f}%")
    print("  → 差の主項は**ティックごとの比のばらつき**（sd "
          f"{100 * float(np.median([r['tick_sd'] for r in rows])):.2f}%/tick）。"
          "窓ズレ・量子化・射影はいずれも 1 桁以上小さい")


# ---------------------------------------------------------------------------
# V8
# ---------------------------------------------------------------------------
def copy_bag(src_dir: Path, dst_dir: Path) -> Path:
    """bag ディレクトリを写す（db3 + metadata.yaml）。"""
    dst_dir.mkdir(parents=True, exist_ok=True)
    for p in sorted(src_dir.iterdir()):
        if p.is_file():
            shutil.copy2(p, dst_dir / p.name)
    return dst_dir


def drop_topic(bag_dir: Path, topic: str) -> int:
    """db3 から 1 トピックのメッセージを消す（トピック定義も消す）。消した件数を返す。"""
    n = 0
    for db in sorted(bag_dir.glob("*.db3")):
        con = sqlite3.connect(db)
        cur = con.cursor()
        cur.execute("SELECT id FROM topics WHERE name = ?", (topic,))
        ids = [r[0] for r in cur.fetchall()]
        for tid in ids:
            cur.execute("DELETE FROM messages WHERE topic_id = ?", (tid,))
            n += cur.rowcount
            cur.execute("DELETE FROM topics WHERE id = ?", (tid,))
        con.commit()
        con.close()
    return n


def truncate_bag(bag_dir: Path, cut_ns: int) -> int:
    """`cut_ns` より後の記録を落とす。**区間の途中**で切ると V8① になる。"""
    n = 0
    for db in sorted(bag_dir.glob("*.db3")):
        con = sqlite3.connect(db)
        cur = con.cursor()
        cur.execute("DELETE FROM messages WHERE timestamp > ?", (int(cut_ns),))
        n += cur.rowcount
        con.commit()
        con.close()
    return n


def mid_section_cut(passes_csv: Path) -> Optional[tuple[int, str]]:
    """最初に通過した区間の**真ん中**の時刻。ここで切れば「区間を途中で外れた走行」になる。"""
    for row in csv.DictReader(passes_csv.open()):
        if row["found"] == "True":
            t0, t1 = int(row["t_entry_ns"]), int(row["t_exit_ns"])
            return (t0 + t1) // 2, row["section_id"]
    return None


def stage1(bag_dir: Path, sections: Path, out: Path, run_id: str,
           map_file: Optional[Path] = None) -> tuple[int, str]:
    cmd = [sys.executable, str(HERE / "sf_extract_run.py"), "--bag", str(bag_dir),
           "--sections", str(sections), "-o", str(out), "--run-id", run_id,
           "--no-trace", "--no-ticks"]
    if map_file:
        cmd += ["--map", str(map_file)]
    r = subprocess.run(cmd, capture_output=True, text=True)
    return r.returncode, (r.stdout + r.stderr)


def stage2(runs: Path, sections: Path, run_id: str) -> tuple[int, str]:
    cmd = [sys.executable, str(HERE / "sf_aggregate_run.py"),
           "--passes", str(runs / f"{run_id}.passes.csv"),
           "--sections", str(sections), "-o", str(runs)]
    r = subprocess.run(cmd, capture_output=True, text=True)
    return r.returncode, (r.stdout + r.stderr)


def run_v8(bag: Path, sections: Path, run_id: str, work: Path, keep: bool,
           map_file: Optional[Path] = None) -> None:
    print(f"=== V8 欠損への頑健性（{bag.name}）===")
    work.mkdir(parents=True, exist_ok=True)
    cases = [
        ("V8① 区間を途中で外れた走行", "truncate", None),
        ("V8② IMU が欠けた bag", "drop", "imu"),
        ("V8③ ndt が欠けた bag", "drop", "ndt"),
        ("V8④ debug_info を落とした bag", "drop", "debug_info"),
        ("V8⑤ environment_adaptor 無しの bag", "drop", "environment_id"),
    ]
    # 基準（無傷）
    base_dir = work / "base"
    if not (base_dir / f"{run_id}.run.json").exists():
        base_dir.mkdir(parents=True, exist_ok=True)
        rc, log = stage1(bag, sections, base_dir, run_id, map_file)
        print(f"  基準 Stage 1 exit={rc}")
        rc2, _ = stage2(base_dir, sections, run_id)
        print(f"  基準 Stage 2 exit={rc2}")
    base = json.loads((base_dir / f"{run_id}.run.json").read_text(encoding="utf-8"))
    print(f"  基準: p2_verdict={base['p2_verdict']}  x̂_run={base['x_hat_run']:.9f}")

    for title, kind, key in cases:
        d = work / (key or kind)
        bag_copy = d / "bag"
        if not (d / f"{run_id}.run.json").exists():
            copy_bag(bag, bag_copy)
            if kind == "truncate":
                cut = mid_section_cut(base_dir / f"{run_id}.passes.csv")
                if cut is None:
                    print("  ! 基準に通過区間が無いので V8① は回せない")
                    continue
                n = truncate_bag(bag_copy, cut[0])
                what = (f"区間 {cut[1]} の**途中**で記録を止めた"
                        f"（{n} メッセージを削除。区間を途中で外れた走行に相当）")
            else:
                n = drop_topic(bag_copy, sfbag.DEFAULT_TOPICS[key])
                what = f"{sfbag.DEFAULT_TOPICS[key]} を {n} 件削除"
            rc1, log1 = stage1(bag_copy, sections, d, run_id, map_file)
            rc2, log2 = stage2(d, sections, run_id) if (d / f"{run_id}.passes.csv").exists() \
                else (None, "")
            (d / "log.txt").write_text(f"{what}\n--- stage1 (exit {rc1}) ---\n{log1}"
                                       f"\n--- stage2 (exit {rc2}) ---\n{log2}", encoding="utf-8")
        log = (d / "log.txt").read_text(encoding="utf-8")
        rj = d / f"{run_id}.run.json"
        run = json.loads(rj.read_text(encoding="utf-8")) if rj.exists() else None
        print(f"\n  {title}")
        print(f"    {log.splitlines()[0]}")
        if run is None:
            print("    run.json が出ていない（Stage 2 まで到達しなかった）")
        else:
            print(f"    p2_verdict={run['p2_verdict']}  "
                  f"x̂_run={run.get('x_hat_run')}  "
                  f"ゲート {run.get('p2_gate_histogram')}")
        if kind == "truncate":
            check(f"{title}: **エラーではなく**正常に棄却される",
                  run is not None and run["p2_verdict"] is False,
                  "run.json が出ていない" if run is None else "")
            if run is not None:
                hist = run.get("p2_gate_histogram") or {}
                check(f"{title}: 棄却理由が被覆・連続性・欠測で説明される",
                      any(k.startswith(p) for k in hist
                          for p in ("coverage", "contiguous", "pose_gap", "not_found",
                                    "no_gated_pose", "missing")), f"{hist}")
        elif key in ("imu", "ndt"):
            check(f"{title}: 棄却され、理由が明示される",
                  run is not None and run["p2_verdict"] is False,
                  "run.json が出ていない（Stage 1 が落ちた可能性）" if run is None else "")
            if run is not None:
                hist = json.dumps(run.get("p2_gate_histogram") or {}, ensure_ascii=False)
                want = "imu_gap" if key == "imu" else "ndt"
                check(f"{title}: ゲート名に {want} が出る", want in hist, hist)
        elif key == "debug_info":
            check("V8④ debug_info を落としても P2 判定が変わらない",
                  run is not None and run["p2_verdict"] == base["p2_verdict"])
            check("V8④ debug_info を落としても x̂_run が 1 ビットも変わらない",
                  run is not None and run.get("x_hat_run") == base.get("x_hat_run"),
                  f"{run and run.get('x_hat_run')} vs {base.get('x_hat_run')}")
        elif key == "environment_id":
            check("V8⑤ environment_adaptor 無しでも env 判定が働く（LL2 側で判定）",
                  run is not None and run["p2_verdict"] == base["p2_verdict"]
                  and run.get("x_hat_run") == base.get("x_hat_run"),
                  f"{run and run.get('x_hat_run')} vs {base.get('x_hat_run')}")
        if not keep and (d / "bag").exists():
            shutil.rmtree(d / "bag", ignore_errors=True)


# ---------------------------------------------------------------------------
def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    a6 = sub.add_parser("v6", help="ティック集計とのクロスチェック")
    a6.add_argument("--runs", type=Path, required=True, help="Stage 1 の出力ディレクトリ")
    a6.add_argument("--k-sigma", type=float, default=3.0, help="残差の許容（既定 3σ）")
    a8 = sub.add_parser("v8", help="欠損への頑健性")
    a8.add_argument("--bag", type=Path, required=True, help="bag ディレクトリ（db3 を含む）")
    a8.add_argument("--sections", type=Path, required=True)
    a8.add_argument("--run-id", required=True)
    a8.add_argument("--work", type=Path, default=None, help="作業ディレクトリ（既定は一時）")
    a8.add_argument("--keep", action="store_true", help="写した bag を消さない")
    a8.add_argument("--map", type=Path, default=None,
                    help="lanelet2_map.osm（env_all_zero の判定に要る。実処理と同じものを渡すこと）")
    a = ap.parse_args(argv)

    if a.cmd == "v6":
        run_v6(a.runs, a.k_sigma)
    else:
        work = a.work or Path(tempfile.mkdtemp(prefix="sfv8_"))
        try:
            run_v8(a.bag, a.sections, a.run_id, work, a.keep, a.map)
        finally:
            if a.work is None and not a.keep:
                shutil.rmtree(work, ignore_errors=True)
    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全項目 OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
