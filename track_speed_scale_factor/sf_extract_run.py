#!/usr/bin/env python3
"""Stage 1 — bag から 1 走行分の区間パスを抽出する (実装 #3)。

設計: speed_scale_estimator_offline_aggregation.md §「Stage 1 — 抽出」

    bag(pose, velocity_status, imu, ndt[, debug_info])
        │
      ──S1──▶  runs/<run_id>.passes.csv       (9 行)   ← 完成した観測量
               runs/<run_id>.trace.csv.gz     (~44k 行) ← 区間内の生系列。窓を切り直せる
               runs/<run_id>.ticks.csv.gz     (~7.6k 行) ← debug_info 由来。異常検知の記録
               runs/<run_id>.meta.json
        │  ← ここで bag を捨ててよい

**このツールは何も棄却しない。** 走行採否 (P2) は Stage 2 の仕事で、ここは
「観測量と QC を全部出す」だけ。必須トピックが欠けていても meta.json と passes.csv は
書く (V8③ が「P2 で棄却され、その理由が明示されること」を求めているので、
Stage 1 が落ちると理由を残す場所が無くなる)。

env 判定は **LL2 の degenerate_area から** 行う (実装 #1b)。`environment_id` トピックは
記録不要で、あれば V5b (記録との一致確認) を回すだけ。`environment_adaptor` が
起動していない bag でも集計できる (V8⑤)。

使い方:
    sf_extract_run.py --bag <bag ディレクトリ | .db3> --sections <sections.yaml> -o runs/
    sf_extract_run.py --bag a.db3,b.db3 --run-id 20260902_161231 -o runs/ --sections ...

    # 窓の定義を変えて試す (記録が残る。既定は sections.yaml の meta.aggregation)
    sf_extract_run.py ... --boundary-eps 5.0
"""

from __future__ import annotations

import argparse
import csv
import gzip
import hashlib
import json
import math
import sys
import time
from pathlib import Path
from typing import Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import bagio  # noqa: E402
from sfagg import config as sfcfg  # noqa: E402
from sfagg import debug_info as sfdbg  # noqa: E402
from sfagg import environment as sfenv  # noqa: E402
from sfagg import observable as sfobs  # noqa: E402
from sfagg import pathqc as sfpq  # noqa: E402
from sfagg import sections as sfsec  # noqa: E402

SCHEMA_VERSION = 1


# ---------------------------------------------------------------------------
# tool_version
# ---------------------------------------------------------------------------
_TOOL_FILES = ("sf_extract_run.py", "sfagg/__init__.py", "sfagg/bagio.py",
               "sfagg/environment.py", "sfagg/sections.py", "sfagg/observable.py",
               "sfagg/pathqc.py", "sfagg/debug_info.py", "sfagg/config.py")


def tool_version() -> dict:
    """ツールの版。設計は git sha としているが、この配下は git 管理外なので

    **ソースの内容ハッシュ**を一次の版とする (git 管理下に入ったら sha も併記される)。
    目的は「どの版で出した数字か」を後から特定できることなので、内容ハッシュで足りる。
    """
    root = Path(__file__).resolve().parent
    h = hashlib.sha256()
    files = {}
    for rel in _TOOL_FILES:
        p = root / rel
        b = p.read_bytes() if p.exists() else b""
        files[rel] = hashlib.sha256(b).hexdigest()[:16]
        h.update(rel.encode()); h.update(b)
    out = {"source_sha256": h.hexdigest(), "files": files, "git_sha": None}
    try:
        import subprocess  # noqa: PLC0415
        r = subprocess.run(["git", "-C", str(root), "log", "-1", "--format=%H", "--",
                            "sf_extract_run.py"], capture_output=True, text=True, timeout=5)
        if r.returncode == 0 and r.stdout.strip():
            out["git_sha"] = r.stdout.strip()
    except Exception:  # noqa: BLE001  版の付記が失敗しても抽出は続ける
        pass
    return out


# ---------------------------------------------------------------------------
# 出力
# ---------------------------------------------------------------------------
def _fmt_cell(v) -> str:
    """CSV セル。float は有効数字を落とさず、かつ 1e-17 のゴミを出さない形にする。"""
    if v is None:
        return ""
    if isinstance(v, bool):
        return "True" if v else "False"
    if isinstance(v, float):
        if math.isnan(v):
            return ""
        return repr(round(v, 12)) if abs(v) < 1e15 else repr(v)
    return str(v)


def write_passes_csv(path: Path, rows: Sequence[dict]) -> None:
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(sfobs.PASSES_COLUMNS)
        for r in rows:
            w.writerow([_fmt_cell(r.get(c)) for c in sfobs.PASSES_COLUMNS])


def write_trace_csv(path: Path, rows: Sequence[dict], gzip_out: bool = True) -> int:
    opener = (lambda: gzip.open(path, "wt", newline="", encoding="utf-8", compresslevel=6)) \
        if gzip_out else (lambda: path.open("w", newline="", encoding="utf-8"))
    with opener() as f:
        w = csv.writer(f)
        w.writerow(sfobs.TRACE_COLUMNS)
        for r in rows:
            w.writerow([_fmt_cell(r.get(c)) for c in sfobs.TRACE_COLUMNS])
    return len(rows)


# ---------------------------------------------------------------------------
# 地図の解決
# ---------------------------------------------------------------------------
def resolve_map(sections_path: Path, ss: sfsec.SectionSet,
                explicit: Optional[Path]) -> Optional[Path]:
    """env 判定に使う lanelet2_map.osm を決める。

    sections.yaml は `meta.map_file` をファイル名だけで持つ運用なので、
    既定は sections.yaml と同じディレクトリ (地図と同居させる運用) を見る。
    """
    if explicit:
        return Path(explicit).expanduser()
    name = ss.meta.get("map_file") or "lanelet2_map.osm"
    cand = Path(sections_path).expanduser().resolve().parent / name
    return cand if cand.exists() else None


# ---------------------------------------------------------------------------
# 本体
# ---------------------------------------------------------------------------
def extract(args) -> int:
    t_start = time.time()
    out_dir = Path(args.output).expanduser()
    out_dir.mkdir(parents=True, exist_ok=True)

    ss = sfsec.load_sections(args.sections)
    params = sfsec.AggregationParams.from_meta(
        ss.meta,
        lateral_gate_m=args.lateral_gate,
        max_dheading_deg=args.max_dheading_deg,
        boundary_eps_m=args.boundary_eps,
        clamp_trim_m=args.clamp_trim,
    )
    override = params.diff(ss.aggregation)
    if override:
        # 設計の「CLI 上書きは記録を残したうえでのみ許す」。meta.json に必ず残る。
        print("! meta.aggregation を CLI で上書きした: "
              + ", ".join(f"{k}: {b} -> {a}" for k, a, b in override), file=sys.stderr)
    if "aggregation" not in ss.meta:
        print("! sections.yaml に meta.aggregation が無い。既定値で集計する "
              "(この走行は config_fingerprint が合わない可能性がある)", file=sys.stderr)

    bag = bagio.open_run(args.bag, storage_id=args.storage_id, reader=args.reader)
    run = bag.load(topic_map=bagio.topics_from_args(args), run_id=args.run_id or "")
    run_id = run.run_id
    missing = run.missing_required()
    for w in run.warnings:
        print(f"! {w}", file=sys.stderr)

    print(f"{run_id}: pose {len(run.pose):,} / vel {len(run.velocity):,} / "
          f"imu {len(run.imu):,} / ndt {len(run.ndt):,}"
          + (f"   必須欠落 {missing}" if missing else ""))

    # --- pose の出どころ (実装 #13。Phase D 実施記録 §10.2/§10.3) -------
    # 生 bag の pose と replay の pose は混ぜられないので、fatal 材料に入れて
    # グループを分ける。`--pose-source auto` は bag の中身からの**推定**で、
    # 明示指定が常に優先される。
    inferred, why = run.pose_source()
    if args.pose_source == "auto":
        pose_source, pose_source_origin = inferred, f"推定: {why}"
    else:
        pose_source = args.pose_source
        pose_source_origin = "--pose-source で明示"
        if pose_source != inferred:
            print(f"! pose_source: 指定 {pose_source!r} が bag からの推定 {inferred!r} "
                  f"と違う ({why})。指定を使う", file=sys.stderr)
    ndt_source = run.meta.get("ndt_source", "absent")
    print(f"  pose_source {pose_source}  ({pose_source_origin})"
          + (f" / ndt {ndt_source}" if ndt_source != "recorded" else ""))

    # --- env 判定 (LL2)。トピックがあれば V5b も回す --------------------
    map_path = resolve_map(args.sections, ss, args.map)
    envmap = None
    env_id = None
    v5b: dict = {"run": False, "reason": "地図が無いので env 判定をしていない"}
    env_note = None
    if map_path and Path(map_path).exists():
        envmap = sfenv.load_environment_map(
            map_path, sfenv.EnvParam.from_sections_meta(ss.meta))
        want = ss.meta.get("map_sha256")
        if want and want != envmap.map_sha256:
            # fatal。違う地図で env を判定すると x̂ は変わらないが env_all_zero が化ける。
            print(f"地図が sections.yaml と違う: {map_path}\n"
                  f"  meta.map_sha256 {str(want)[:16]}... != {envmap.map_sha256[:16]}...",
                  file=sys.stderr)
            return 2
        if len(run.pose):
            env_id = envmap.classify(run.pose["x"], run.pose["y"])
        if run.present("environment_id"):
            v5b = sfenv.verify_against_topic(envmap, run)
            v5b["run"] = True
            print(f"  V5b: 記録トピックと {v5b.get('n_compared', 0):,} サンプル比較 / "
                  f"不一致 {v5b.get('n_mismatch', 0)}"
                  + ("  (100.000% 一致)" if v5b.get("ok") else "  ★要調査"))
        else:
            v5b = {"run": False,
                   "reason": "environment_id トピックが無い (LL2 判定だけで進む)"}
            print("  V5b: environment_id トピックが無いので比較しない (LL2 判定だけで進む)")
    else:
        env_note = (f"地図が見つからないので env_all_zero を判定できない: {map_path}。"
                    " --map で指定すること")
        print(f"! {env_note}", file=sys.stderr)

    if not len(run.pose):
        # pose が無ければ窓が 1 つも切れない。passes.csv は「全区間 found=False」で書く。
        print("! pose が無いので通過を切り出せない (この走行は P2 で棄却される)",
              file=sys.stderr)

    # --- 観測量 ---------------------------------------------------------
    sig = sfobs.RunSignals.from_run(
        run, env_id,
        allowed_environment_ids=sfenv.EnvParam.from_sections_meta(
            ss.meta).allowed_environment_ids)
    obs_params = sfobs.ObservableParams(cell_m=args.cell, a_long_dt_s=args.a_long_dt)
    if sig.n_pose:
        obs_list = sfobs.compute_run(ss, sig, params, obs_params, run_id=run_id,
                                     all_passes=args.all_passes)
    else:
        obs_list = [sfobs.PassObservable(
            run_id=run_id, section_id=s.section_id, pass_idx=0, found=False,
            reason="no_pose", length_m=s.length_m, weight=ss.weights()[s.section_id],
            values={}) for s in ss]

    rows = [o.row() for o in obs_list]
    passes_path = out_dir / f"{run_id}.passes.csv"
    write_passes_csv(passes_path, rows)

    # --- 経路同一性 QC (実装 #4) ----------------------------------------
    # ここでも棄却はしない (Stage 1 の約束)。走行内で閉じる 2 本のゲートの判定と
    # ω_z / 横位置の分布を meta.json に残すだけで、走行間比較は Stage 3 が
    # trace.csv から行う。
    pq_params = sfpq.PathQcParams(grid_step_m=args.profile_step)
    gates = sfpq.path_gates_run(obs_list, params)
    gate_failed = [g for g in gates if not g.passed]
    meta_path_qc = {
        "params": pq_params.as_meta(),
        "gates": {"max_wz": params.max_wz, "max_lat_range_m": params.max_lat_range_m},
        "distribution": sfpq.qc_distribution(obs_list),
        "n_gate_failed": len(gate_failed),
        "gate_failed": [{"section_id": g.section_id, "failed": list(g.failed),
                         "wz_abs_max": g.wz_abs_max, "lat_range_m": g.lat_range_m}
                        for g in gate_failed],
    }
    for g in gate_failed:
        if g.failed != ("no_pass",):
            print(f"! 経路ゲート {g.section_id}: {', '.join(g.failed)}  "
                  f"wz_abs_max {g.wz_abs_max:.4f} / lat_range {g.lat_range_m:.3f} "
                  "(車線変更・回避挙動の疑い。P2 で棄却される)", file=sys.stderr)

    # --- trace ----------------------------------------------------------
    trace_path = out_dir / (f"{run_id}.trace.csv.gz" if args.gzip else f"{run_id}.trace.csv")
    n_trace = 0
    if args.trace:
        trace: list[dict] = []
        for o in obs_list:
            if o.window is not None and o.window.found:
                trace.extend(sfobs.trace_rows(ss[o.section_id], o.window, sig))
        n_trace = write_trace_csv(trace_path, trace, gzip_out=args.gzip)
    else:
        trace_path = None

    # --- ticks (debug_info 由来。実装 #5) --------------------------------
    # **計測には使わない。** 異常検知の記録 (§7.4 B-2/B-3) とクロスチェック (V6) 用。
    # `debug_info` は任意トピックなので、無ければ ticks 一式が null になるだけで
    # x̂ も P2 判定も変わらない (V8④)。
    ticks_path = out_dir / (f"{run_id}.ticks.csv.gz" if args.gzip else f"{run_id}.ticks.csv")
    tick_stream = sfdbg.from_run(run, run_id=run_id)
    n_ticks = 0
    dbg_summary = None
    if tick_stream is None:
        ticks_path = None
        print("  debug_info が無いので ticks.csv は書かない "
              "(任意トピック。x̂ と P2 判定は変わらない)")
    else:
        dbg_summary = tick_stream.summary()
        for w in tick_stream.warnings:
            print(f"! {w}", file=sys.stderr)
        if args.ticks:
            n_ticks = sfdbg.write_ticks_csv(ticks_path, tick_stream.ticks,
                                            gzip_out=args.gzip)
        else:
            ticks_path = None
        _print_ticks(dbg_summary)

    # --- meta.json -------------------------------------------------------
    found = [o for o in obs_list if o.found]
    meta = {
        "schema_version": SCHEMA_VERSION,
        "run_id": run_id,
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "tool": "sf_extract_run.py",
        "tool_version": tool_version(),
        "elapsed_s": None,                       # 末尾で埋める
        "bags": bag.describe(sha256=not args.no_sha256),
        "topic_map": run.topic_map,
        "topic_presence": run.topic_presence(),
        # pose / ndt の出どころ。`pose_source` は fatal 材料でもある (混ぜない鍵)。
        # `ndt_source` は `recorded` / `reconstructed` / `absent` で、warn 相当の記録。
        "pose_source": pose_source,
        "pose_source_origin": pose_source_origin,
        "ndt_source": run.meta.get("ndt_source"),
        "ndt_reconstruction": run.meta.get("ndt_reconstruction"),
        "missing_required": missing,
        "bag_warnings": run.warnings,
        "channels": {
            k: {"n": len(ch), "hz": None if math.isnan(ch.hz) else round(ch.hz, 3),
                "gap_max_s": None if math.isnan(ch.gap_max_s) else round(ch.gap_max_s, 6),
                "n_reordered": ch.n_reordered, "frame_id": ch.frame_id,
                "msg_type": ch.msg_type}
            for k, ch in run.channels.items()
        },
        "sections": ss.describe(),
        "sections_yaml_sha256": ss.file_sha256,
        "sections_geometry_sha256": ss.geometry_sha256,
        "map_sha256": envmap.map_sha256 if envmap else None,
        "map_file": str(map_path) if map_path else None,
        "boundary_definition": params.boundary,
        "aggregation": params.as_meta(),
        "aggregation_overrides": [
            {"key": k, "yaml": b, "used": a} for k, a, b in override],
        "observable_params": obs_params.as_meta(),
        "path_qc": meta_path_qc,
        "environment": (envmap.describe() if envmap
                        else {"source": "lanelet2", "error": env_note}),
        "v5b_environment_id": v5b,
        "n_sections": len(ss),
        "n_passes_found": len(found),
        "not_found": [{"section_id": o.section_id, "reason": o.reason}
                      for o in obs_list if not o.found],
        # debug_info 由来 (実装 #5)。トピックが無ければすべて null。
        "reason_histogram": dbg_summary["reason_histogram"] if dbg_summary else None,
        "accept_rate": dbg_summary["accept_rate"] if dbg_summary else None,
        "observed_gates": dbg_summary["observed_gates"] if dbg_summary else None,
        "ticks_csv": ticks_path.name if ticks_path else None,
        # 設計 §出力 4 の 4 項目に収まらない診断量 (ゲートの食い違い・文言の雛形・
        # タイマの回り方・cascade・env の実効値・フラグ推定・KF トレンド)。
        # #7 の config_fingerprint と #11 のレポートがここから取る。
        "debug_info": dbg_summary,
        # 実装 #7。`config_fingerprint` は fatal 材料だけの digest で、材料と
        # issue の全体は `config` ブロックに入る (下で埋める。ここでは場所だけ確保)。
        "config_fingerprint": None,
        "config": None,
        "outputs": {
            "passes_csv": passes_path.name,
            "passes_csv_sha256": hashlib.sha256(passes_path.read_bytes()).hexdigest(),
            "trace_csv": trace_path.name if trace_path else None,
            "trace_rows": n_trace,
            "ticks_csv": ticks_path.name if ticks_path else None,
            "ticks_rows": n_ticks,
        },
    }
    # --- config_fingerprint (実装 #7) ------------------------------------
    # meta の材料が揃ってから作る。実機側の 3 yaml は任意で、渡さなければ
    # 突合が warn として残るだけ (fatal バケツ = digest は動かない)。
    fp = sfcfg.build_stage1(
        ss, params, meta=meta,
        map_sha256=envmap.map_sha256 if envmap else None,
        env_param=args.env_param, node_param=args.node_param,
        vehicle_param=args.vehicle_param, pose_source=pose_source)
    meta["config_fingerprint"] = fp.digest
    meta["config"] = fp.as_dict()

    meta["elapsed_s"] = round(time.time() - t_start, 3)
    meta_path = out_dir / f"{run_id}.meta.json"
    meta_path.write_text(json.dumps(meta, ensure_ascii=False, indent=2) + "\n",
                         encoding="utf-8")

    # --- 標準出力 --------------------------------------------------------
    _print_config(fp)
    _print_table(obs_list)
    print(f"\n通過 {len(found)} / {len(obs_list)} 区間")
    print(f"  {passes_path}")
    if trace_path:
        print(f"  {trace_path}  ({n_trace:,} 行, "
              f"{trace_path.stat().st_size / 1e6:.2f} MB)")
    if ticks_path:
        print(f"  {ticks_path}  ({n_ticks:,} 行, "
              f"{ticks_path.stat().st_size / 1e6:.2f} MB)")
    print(f"  {meta_path}")
    print(f"  {meta['elapsed_s']:.1f} 秒")

    # 終了コードは「抽出できたか」だけを表す。走行採否 (P2) は Stage 2。
    if missing or not len(run.pose):
        return 1
    return 0 if len(found) == len(obs_list) else 1


def _print_table(obs_list) -> None:
    # `x_hat` は **主の観測量** (`x_hat_regress_arc`。Phase A で回帰 + δ に昇格)。
    # 端点推定量は `x_end` として隣に出す —— 2 つの差が Phase A の利得そのもので、
    # 眺めているだけで「回帰が効いているか」「δ が当たっているか」が読める。
    print(f"\n{'id':>8} {'w':>6} {'D_arc':>9} {'D_wheel':>9} {'x_hat':>10} {'x_end':>10} "
          f"{'np':>4} {'a-c%':>7} "
          f"{'被覆':>6} {'env0':>5} {'v_min':>6} {'wzmax':>7} {'lat幅':>6} {'ndt|max|':>8} "
          f"{'resid_mm':>8}")
    for o in obs_list:
        if not o.found:
            print(f"{o.section_id:>8} {o.weight:6.4f}  {'-':>8} {'-':>9} {'-':>10} "
                  f"{'-':>10} {'-':>4} {'-':>7} "
                  f"{'-':>6} {'-':>5} {'-':>6} {'-':>7} {'-':>6} {'-':>8} {'-':>8}  {o.reason}")
            continue
        def g(k, fmt):  # noqa: ANN001
            v = o.get(k)
            return "-".rjust(len(format(0.0, fmt))) if v is None or (
                isinstance(v, float) and math.isnan(v)) else format(v, fmt)
        np_ = o.get("regress_n_poses")
        print(f"{o.section_id:>8} {o.weight:6.4f} {g('d_arc_m', '9.3f')} "
              f"{g('d_wheel_m', '9.3f')} {g('x_hat_regress_arc', '10.6f')} "
              f"{g('x_hat_arc', '10.6f')} "
              f"{'-' if np_ is None else int(np_):>4} "
              f"{g('arc_chord_pct', '7.4f')} {g('coverage', '6.3f')} "
              f"{str(o.get('env_all_zero')):>5} {g('v_min', '6.2f')} "
              f"{g('wz_abs_max', '7.4f')} {g('lat_range_m', '6.3f')} "
              f"{g('ndt_long_absmax', '8.3f')} {g('ndt_step_resid_std_mm', '8.1f')}")


def _print_config(fp) -> None:
    """構成フィンガープリント (実装 #7)。**fatal は必ず stderr に出す。**

    Stage 1 は何も棄却しない層なので、ここで exit コードは変えない。fatal な
    食い違いを止めるのは Stage 2 (exit 2) と Stage 3 (`--allow-mixed-config`)。
    """
    print(f"\n  config_fingerprint {fp.short}...   "
          f"warn {sfcfg.short(fp.warn_digest, 8)}  "
          f"baseline {sfcfg.short(fp.baseline_digest, 8)}"
          + ("" if fp.ok else "   ★fatal あり"))
    for i in fp.issues:
        out = sys.stderr if i.severity == sfcfg.FATAL else sys.stdout
        print(f"    {'!!' if i.severity == sfcfg.FATAL else '!'} {i.code}: {i.message}",
              file=out)


def _print_ticks(s: dict) -> None:
    """debug_info の要約を 3 行で。判定材料ではないので簡潔に出す。"""
    hist = s["reason_histogram"]
    top = ", ".join(f"{r} {n:,}" for r, n in list(hist.items())[:5])
    print(f"  debug_info: ticks {s['n_ticks']:,} / 採択 {s['n_accepted']:,} "
          f"({(s['accept_rate'] or 0) * 100:.2f}%)   {top}")
    c = s["cascade"]
    if c["n_time_diff_too_large"]:
        # ここを書かないと「pose が 0.6 秒飛んでいる」という誤診に直結する。
        print(f"    TimeDifferenceTooLarge {c['n_time_diff_too_large']:,} 件のうち "
              f"{(c['frac'] or 0) * 100:.1f}% は直前の棄却の二次的な結果")
    gates = ", ".join(f"{k}={v:g}" for k, v in s["observed_gates"].items()
                      if v is not None)
    print(f"    実測ゲート: {gates or '(未観測)'}")
    for cf in s["gate_conflicts"]:
        print(f"    ! {cf['param']} に複数の閾値: {cf['values']}", file=sys.stderr)


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="Stage 1: bag から区間パスの観測量と QC を抽出する",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("--bag", required=True,
                    help="bag ディレクトリ / .db3 / カンマ区切りの複数チャンク")
    ap.add_argument("--sections", required=True, type=Path,
                    help="sf_measurement_sections.yaml")
    ap.add_argument("-o", "--output", type=Path, default=Path("runs"),
                    help="出力ディレクトリ")
    ap.add_argument("--run-id", default="", help="省略時は bag ディレクトリ名")
    ap.add_argument("--map", type=Path, default=None,
                    help="lanelet2_map.osm (env 判定)。省略時は sections.yaml の隣")
    ap.add_argument("--pose-source", default="auto",
                    choices=("auto", bagio.POSE_SOURCE_REPLAY,
                             bagio.POSE_SOURCE_VEHICLE_RAW),
                    help="pose の出どころ。**fatal 材料** (生 bag と replay の走行は "
                         "混ぜられない: Phase D 実施記録 §10.2)。auto は bag の中身から"
                         "推定する (ndt が再構成なら vehicle_raw)")

    g = ap.add_argument_group("窓とゲート (既定は sections.yaml の meta.aggregation)")
    g.add_argument("--lateral-gate", type=float, default=None, help="横方向ゲート [m]")
    g.add_argument("--max-dheading-deg", type=float, default=None, help="進行方向一致 [deg]")
    g.add_argument("--boundary-eps", type=float, default=None,
                   help="窓を s=0 / s=L で切るときの逃げ幅 [m]")
    g.add_argument("--clamp-trim", type=float, default=None,
                   help="横位置 QC からクランプ試料を外す幅 [m]")
    g.add_argument("--all-passes", action="store_true",
                   help="区間あたり最長 1 通過ではなく全通過を出す (周回走行用)")

    g2 = ap.add_argument_group("QC の定数 (x̂ には影響しない)")
    g2.add_argument("--cell", type=float, default=sfobs.DEFAULT_CELL_M,
                    help="a_long を平均する弧長ビン幅 [m]")
    g2.add_argument("--a-long-dt", type=float, default=sfobs.DEFAULT_A_LONG_DT_S,
                    help="a_long の差分幅 [s]")
    g2.add_argument("--profile-step", type=float, default=sfpq.DEFAULT_GRID_STEP_M,
                    help="横位置プロファイルの弧長グリッド刻み [m] (走行間比較の格子)")

    g4 = ap.add_argument_group(
        "実機構成との突合 (任意。渡さなくても config_fingerprint の digest は変わらない)")
    g4.add_argument("--env-param", type=Path, default=None,
                    help="environment_adaptor.param.yaml (subtype -> env_id の突合。"
                         "食い違いは fatal)")
    g4.add_argument("--node-param", type=Path, default=None,
                    help="speed_scale_estimator.yaml (ゲート閾値・フラグ・"
                         "allowed_environment_ids の突合)")
    g4.add_argument("--vehicle-param", type=Path, default=None,
                    help="vehicle_velocity_converter.param.yaml "
                         "(適用中グローバル SF のスナップショット)")

    g3 = ap.add_argument_group("出力")
    g3.add_argument("--no-trace", dest="trace", action="store_false",
                    help="trace.csv を書かない")
    g3.add_argument("--no-ticks", dest="ticks", action="store_false",
                    help="ticks.csv を書かない (meta.json の集計は残る)")
    g3.add_argument("--no-gzip", dest="gzip", action="store_false", help="trace を gzip しない")
    g3.add_argument("--no-sha256", action="store_true",
                    help="bag の sha256 を取らない (大きい bag で速くなる)")

    bagio.add_topic_arguments(ap)
    return ap


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return extract(args)
    except (bagio.BagError, sfsec.SectionError, sfenv.EnvironmentError_) as e:
        print(f"エラー: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
