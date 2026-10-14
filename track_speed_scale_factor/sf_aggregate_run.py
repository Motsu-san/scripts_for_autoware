#!/usr/bin/env python3
"""Stage 2 — 1 走行分の passes.csv を集計して採否と代表値を出す (実装 #6)。

設計: speed_scale_estimator_offline_aggregation.md §「Stage 2 — 集計」

    runs/<run_id>.passes.csv  ──S2──▶  runs/<run_id>.run.json
                                        p2_verdict + x̂_run

**ROS 不要。** numpy + PyYAML だけで動く (`sfagg.bagio` を import しない) ので、
bag を捨てたあとでも、車載 PC 以外でも回せる。

やることは 2 つだけ:

1. **P2 判定 (走行採否)** — 固定 9 区間の全部がゲートを通ったかどうか。
   **1 本でも落ちたら走行を丸ごと捨てる。** `--allow-partial` に相当する引数は
   意図的に無い (設計: 「作れば必ず使われ、カバレッジバイアスが復活する」)。
2. **走行代表値** — `x̂_run = Σ w_s x̂_s`。`w_s` は sections.yaml の長さ重みで、
   走行に依らない。サンプル数重みにしてはいけない。

P2 の棄却は **エラーではなく正常な結果** (設計 V8①)。exit 1 で返し、理由は
標準出力と run.json の両方に必ず残る。exit 2 は「構成が食い違っていて集計に
意味が無い」場合だけ (区間集合・重みが sections.yaml と違う等)。

使い方:
    sf_aggregate_run.py --sections <sections.yaml> --passes runs/<id>.passes.csv -o runs/
    sf_aggregate_run.py --sections <sections.yaml> --passes runs/*.passes.csv -o runs/
    sf_aggregate_run.py ... --estimator chord        # 副計測器 (弦長比) を主にする
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
import time
from pathlib import Path
from typing import Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import aggregate as sfagg2  # noqa: E402
from sfagg import config as sfcfg  # noqa: E402
from sfagg import runmeta as sfrm  # noqa: E402
from sfagg import sections as sfsec  # noqa: E402

# 走行採否そのものは `sfagg.aggregate` にある。ここは CLI と表示だけ。
_TOOL_FILES = ("sf_aggregate_run.py", "sfagg/__init__.py", "sfagg/sections.py",
               "sfagg/observable.py", "sfagg/pathqc.py", "sfagg/aggregate.py",
               "sfagg/config.py", "sfagg/environment.py", "sfagg/debug_info.py")


def tool_version() -> dict:
    """`sf_extract_run.py::tool_version()` と同じ流儀 (内容ハッシュを一次の版とする)。"""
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
                            "sf_aggregate_run.py"], capture_output=True, text=True,
                           timeout=5)
        if r.returncode == 0 and r.stdout.strip():
            out["git_sha"] = r.stdout.strip()
    except Exception:  # noqa: BLE001  版の付記が失敗しても集計は続ける
        pass
    return out


# ---------------------------------------------------------------------------
# 表示
# ---------------------------------------------------------------------------
def _f(v, fmt: str, width: Optional[int] = None) -> str:
    w = width if width is not None else len(format(0.0, fmt))
    if v is None or (isinstance(v, float) and (math.isnan(v) or math.isinf(v))):
        return "-".rjust(w)
    return format(v, fmt)


def print_sections(p2: sfagg2.P2Result) -> None:
    """区間別の P2。**落ちた区間と落ちたゲートを必ず名前で出す** (設計 §レポート 2)。"""
    t = p2.params
    print(f"\n{'id':>8} {'w':>6} {'x_hat':>10} {'被覆':>6} {'cont':>5} {'env0':>5} "
          f"{'ndt':>5} {'v_min':>6} {'wzmax':>7} {'lat幅':>6} "
          f"{'gap_p':>6} {'gap_v':>6} {'gap_i':>6}  P2")
    for v in p2.sections:
        g = v.values
        mark = "OK " if v.passed else "NG "
        detail = "" if v.passed else "  " + ", ".join(v.failed) + (
            f" ({v.reason})" if v.reason else "")
        print(f"{v.section_id:>8} {_f(g.get('weight'), '6.4f')} "
              f"{_f(g.get('x_hat_arc'), '10.6f')} {_f(g.get('coverage'), '6.3f')} "
              f"{str(g.get('contiguous')):>5} {str(g.get('env_all_zero')):>5} "
              f"{str(g.get('ndt_present')):>5} {_f(g.get('v_min'), '6.2f')} "
              f"{_f(g.get('wz_abs_max'), '7.4f')} {_f(g.get('lat_range_m'), '6.3f')} "
              f"{_f(g.get('pose_gap_max_s'), '6.3f')} "
              f"{_f(g.get('vel_gap_max_s'), '6.3f')} "
              f"{_f(g.get('imu_gap_max_s'), '6.3f')}  {mark}{detail}")
    print(f"{'':>8} {'閾値':>6} {'':>10} {t.min_coverage:6.3f} {'True':>5} {'True':>5} "
          f"{'True':>5} {t.min_speed:6.2f} {t.max_wz:7.4f} {t.max_lat_range_m:6.3f} "
          f"{t.max_pose_gap_s:6.3f} {t.max_vel_gap_s:6.3f} {t.max_imu_gap_s:6.3f}")


def print_config(block: dict) -> bool:
    """構成フィンガープリント (実装 #7)。**fatal が 1 件でもあれば偽を返す。**

    偽なら呼び出し側が exit 2 にする (実装 #6 残件 3: 「Stage 1 との食い違いは
    warn で止めている。#7 でここを fatal に上げる」)。`--allow-mixed-config` を
    明示したときだけ続ける。
    """
    print(f"\n構成: config_fingerprint {block['short']}...   "
          f"warn {sfcfg.short(block.get('warn_digest'), 8)}  "
          f"baseline {sfcfg.short(block.get('baseline_digest'), 8)}")
    for i in block.get("issues") or []:
        fatal = i.get("severity") == sfcfg.FATAL
        print(f"  {'!!' if fatal else '!'} {i['code']}: {i['message']}",
              file=sys.stderr if fatal else sys.stdout)
    return bool(block.get("ok"))


def print_verdict(p2: sfagg2.P2Result, rv: sfagg2.RunValue) -> None:
    v = "合格 (採用)" if p2.verdict else "不合格 (この走行は捨てる)"
    print(f"\nP2: {v}   通過 {p2.n_passes} / {len(p2.sections)} 区間")
    if not p2.verdict:
        print(f"  落ちた区間: {', '.join(p2.failed_sections)}")
        hist = p2.gate_histogram()
        print("  落ちたゲート: " + ", ".join(f"{k} x{n}" for k, n in hist.items()))
    if rv.x_hat_run is None:
        print(f"  x̂_run: 算出しない (9 区間そろっていない。欠け: "
              f"{', '.join(rv.sections_missing)})")
        print("         **部分集合の平均は出さない** — カバレッジバイアスが復活する (V7)")
        return
    print(f"  x̂_run ({rv.estimator}) = {rv.x_hat_run:.9f}   "
          f"({(rv.x_hat_run - 1.0) * 100:+.4f}% vs 1.0)")
    print(f"    弧長 {rv.x_hat_run_arc:.9f} / 弦長 {rv.x_hat_run_chord:.9f}   "
          f"arc-chord {rv.arc_chord_gap:+.4f}%")
    print(f"    区間間ばらつきの加重SE {rv.x_hat_run_se_sections * 100:.4f}%   "
          f"実効独立本数 {rv.n_eff_sections:.1f} / {len(rv.sections_used)}")
    print("      ↑ 場所効果 b_s を含むので x̂_run の精度としては過大 "
          "(b_s は走行差で消える)。σ_run の一次推定は Stage 3")
    lc = rv.lateral_correction or {}
    if lc.get("applied"):
        # Phase C-ex §9-2。併記列。x̂_run そのものは上の値のまま。
        secs = ", ".join(f"{k} lat {v['lat_off_med_m']:+.3f} m × {v['slope_per_m'] * 100:+.3f} %/m"
                         for k, v in lc.get("by_section", {}).items() if v.get("slope_per_m") is not None)
        if rv.x_hat_run_latcorr is not None:
            print(f"    横位置補正つき (併記) x̂_latcorr = {rv.x_hat_run_latcorr:.9f}   "
                  f"({lc.get('shift_pct') or 0.0:+.4f}% vs x̂_run)   [{secs}]")
        else:
            print(f"    横位置補正つき (併記): 算出しない (lat_off_med_m が欠けている)   [{secs}]")


def print_delta_qc(qc: dict) -> None:
    """Phase A: δ は Stage 1 で**観測量に当たっている**。ここは検算と感度の併記。

    `delta_applied_in_observable` が True なら上の x̂_run は補正後の値で、この節は
    「`*_raw` + δ でそれを再現できるか」を見せる。False なら従来どおりの what-if。
    """
    if not qc:
        return
    if not qc.get("available"):
        print(f"\n[δ QC] 出せない: {qc.get('reason')}")
        return
    print(f"\n[δ QC] Δv/D 加重平均 {qc['dv_over_D_weighted_mean']:+.5f} /s   "
          f"|Δv/D| 最大 {qc['dv_over_D_absmax']:.5f} /s   "
          f"感度 {qc['sensitivity_pct_per_ms']:+.5f} % / δ 1 ms   "
          f"[{qc.get('delta_model', 'endpoint')}: {qc.get('dv_over_D_column', 'dv_over_D')}]")
    applied = bool(qc.get("delta_applied_in_observable"))
    if qc.get("delta_s") is None:
        # **構成が δ 未設定でも、passes.csv には δ が当たっていることがある。**
        # そのとき「δ を書けば観測量に当たる」と案内すると、**すでに当たっている δ を
        # もう一度足せ**と言うことになる。実態 (`delta_ms_applied`) を先に出す。
        # この状態は `aggregate_run` の `check_delta_against_config` が例外にするので
        # 通常は到達しないが、`delta_qc` を単独で呼ぶ経路のために残しておく。
        if applied:
            print(f"       **構成は δ 未設定なのに passes.csv には "
                  f"{qc.get('delta_ms_in_passes')} ms が当たっている。**"
                  " 上の x̂_run は補正後の値。")
            print("       sections.yaml の meta.aggregation.delta_ms に同じ値を書くか、"
                  "δ 無しで再抽出すること")
            return
        print(f"       δ 未設定なので補正値は出さない。{qc['delta_note']}")
        print("       (sections.yaml の meta.aggregation.delta_ms に書くと"
              " 観測量に当たる。CLI からは渡せない)")
        return
    shift = qc.get("x_hat_run_shift_pct")
    corr = qc.get("x_hat_run_corrected")
    raw = qc.get("x_hat_run_raw")
    print(f"       δ = {qc['delta_s'] * 1e3:.1f} ms   "
          + (f"x̂_run {raw:.9f} (補正前) -> {corr:.9f} ({shift:+.4f}%)"
             if corr is not None and raw is not None
             else "x̂_run 補正後: 算出しない (区間が欠けている)"))
    worst = sorted(qc.get("bias_pct_by_section", {}).items(),
                   key=lambda kv: -abs(kv[1]))[:3]
    if worst:
        print("       区間別バイアス (大きい順): "
              + " / ".join(f"{k} {v:+.4f}%" for k, v in worst))
    if applied:
        repro = qc.get("reproduces_x_hat_run")
        print(f"       ※ δ は観測量 ({qc['estimator']}) に当たっている。"
              f"検算: {'再現 OK' if repro else '**再現しない**'} "
              f"({qc['raw_column']} + δ -> 上の x̂_run)")
        if not repro:
            print("         → passes.csv の δ と構成の δ が食い違っている可能性。"
                  "再抽出すること")
        print("       ※ config_fingerprint は δ ごとに割れる。P2 の採否には効かせない")
    else:
        print(f"       ※ 推定量 {qc['estimator']} には δ が当たっていないので、"
              "上は「当てたらどうなるか」。x̂_run も採否も動いていない")


# ---------------------------------------------------------------------------
# 本体
# ---------------------------------------------------------------------------
def _vehicle_meta(args, run_id: str) -> Optional[dict]:
    """`--run-meta-dir` (= キャンペーンの `bags`) から 1 走行ぶんの車両メタを引く。

    走行ごとに別ファイルなので、`--passes` に複数渡される CLI では**ディレクトリで受ける**。
    規約は `bags/<day>/<run_id>/run_meta.json`。
    """
    if not getattr(args, "run_meta_dir", None):
        return None
    hits = sorted(Path(args.run_meta_dir).expanduser().glob(f"*/{run_id}/run_meta.json"))
    if not hits:
        return None
    return sfrm.read_run_meta(hits[0])


def aggregate_one(passes_path: Path, ss: sfsec.SectionSet,
                  params: sfsec.AggregationParams,
                  overrides: Sequence[tuple], args) -> tuple:
    t0 = time.time()
    tbl = sfagg2.load_passes(passes_path, run_id=args.run_id or "")

    meta_path = Path(args.meta).expanduser() if args.meta else \
        passes_path.parent / f"{tbl.run_id}.meta.json"
    meta = None if args.no_meta else sfagg2.load_meta(meta_path)
    if meta is None:
        meta_path = None

    payload = sfagg2.aggregate_run(tbl, ss, params=params, estimator=args.estimator,
                                   meta=meta, meta_path=meta_path,
                                   overrides=overrides,
                                   # δ は構成 (sections.yaml) 由来。CLI からは渡せない。
                                   delta_s=(None if params.delta_ms is None
                                            else params.delta_ms * 1e-3))
    payload["generated_at"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
    payload["tool_version"] = tool_version()
    payload["elapsed_s"] = round(time.time() - t0, 4)

    # 車両側メタ (車両 ID・地図版・Autoware 版・FW 版)。**fatal 材料には入れない** ——
    # 入れると既存 run.json の config_fingerprint が全部動く。Stage 3 が
    # グループ鍵の材料として読むだけで、observable は 1 ビットも変わらない。
    vm = _vehicle_meta(args, tbl.run_id)
    if vm:
        payload[sfrm.VEHICLE_META_KEY] = vm

    out_dir = Path(args.output).expanduser()
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / f"{tbl.run_id}.run.json"
    out_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
                        encoding="utf-8")
    # 表示用に判定と代表値も返す (run.json から読み直すより素直)。
    return payload, out_path, sfagg2.p2_verdict(tbl, params), \
        sfagg2.run_value(tbl, ss, estimator=args.estimator)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)

    if args.delta_ms is not None:
        # Phase A: δ は観測量の一部になったので、CLI から走行ごとに渡せてはいけない。
        # 黙って無視すると「渡したつもり」で二重補正や未補正に気づけないので止める。
        print("エラー: --delta-ms は廃止した (Phase A)。δ は観測量に昇格したので、"
              "sections.yaml の meta.aggregation.delta_ms に書くこと。\n"
              "       そこに書いた値は config_fingerprint の fatal 材料に入るので、"
              "δ が違う走行は自動的に別グループになる。\n"
              "       δ を振って感度を見るなら sf_window_sensitivity.py --deltas-ms。",
              file=sys.stderr)
        return 2

    paths: list[Path] = []
    for spec in args.passes:
        p = Path(spec).expanduser()
        paths.extend(sorted(p.parent.glob(p.name)) if any(c in p.name for c in "*?[")
                     else [p])
    absent = [str(p) for p in paths if not p.exists()]
    if absent:
        print("エラー: passes.csv が無い: " + ", ".join(absent), file=sys.stderr)
        return 2
    if not paths:
        print(f"エラー: passes.csv が見つからない: {args.passes}", file=sys.stderr)
        return 2
    if args.run_id and len(paths) > 1:
        print("エラー: --run-id は passes.csv 1 本のときだけ指定できる", file=sys.stderr)
        return 2

    try:
        ss = sfsec.load_sections(args.sections)
    except sfsec.SectionError as e:
        print(f"エラー: {e}", file=sys.stderr)
        return 2

    params = sfsec.AggregationParams.from_meta(
        ss.meta,
        min_coverage=args.min_coverage, min_speed=args.min_speed,
        max_wz=args.max_wz, max_lat_range_m=args.max_lat_range,
        max_pose_gap_s=args.max_pose_gap, max_vel_gap_s=args.max_vel_gap,
        max_imu_gap_s=args.max_imu_gap)
    overrides = params.diff(ss.aggregation)
    if overrides:
        # 設計の「CLI 上書きは記録を残したうえでのみ許す」。run.json に必ず残る。
        print("! P2 の閾値を CLI で上書きした: "
              + ", ".join(f"{k}: {b} -> {a}" for k, a, b in overrides), file=sys.stderr)
    if "aggregation" not in ss.meta:
        print("! sections.yaml に meta.aggregation が無い。既定値で判定する",
              file=sys.stderr)

    results: list[tuple[dict, Path]] = []
    for p in paths:
        try:
            payload, out_path, p2, rv = aggregate_one(p, ss, params, overrides, args)
        except sfagg2.AggregateError as e:
            print(f"エラー: {p}: {e}", file=sys.stderr)
            return 2
        results.append((payload, out_path))

        print(f"\n=== {payload['run_id']}  ({p}) ===")
        for w in payload["warnings"]:
            print(f"! {w}", file=sys.stderr)
        if not print_config(payload["config"]) and not args.allow_mixed_config:
            print("エラー: 構成が食い違っている。この passes.csv は他の走行と "
                  "同じ母集団として平均できない (続けるには --allow-mixed-config)",
                  file=sys.stderr)
            return 2
        if not args.quiet:
            print_sections(p2)
        print_verdict(p2, rv)
        print_delta_qc(payload.get("delta_qc") or {})
        print(f"  {out_path}")

    # 構成のグループ分け。正式には Stage 3 の担当だが、複数渡されたならここでも見る。
    if len(results) > 1:
        groups = sfcfg.group_runs([r for r, _ in results])
        print(f"\n[構成] グループ {len(groups)} 個 / {len(results)} 走行")
        for d, ids in groups.items():
            # 鍵は (config_fingerprint, estimator) の組なので両方出す。
            print(f"  {sfcfg.describe_group_key(d)}  {len(ids)} 走行: {', '.join(ids)}")
        if len(groups) > 1:
            for line in sfcfg.explain_groups([r for r, _ in results]):
                print(f"  ! {line}", file=sys.stderr)
            if not args.allow_mixed_config:
                print("エラー: config_fingerprint か estimator が違う走行が"
                      "混ざっている (続けるには --allow-mixed-config)", file=sys.stderr)
                return 2

    # V7 (走行間)。正式には Stage 3 の担当だが、複数渡されたならここでも見る。
    if len(results) > 1:
        sets = [tuple(r["v7"]["sections_used"]) for r, _ in results
                if r["p2_verdict"]]
        diff = sfagg2.symmetric_difference(sets) if sets else []
        accepted = sum(1 for r, _ in results if r["p2_verdict"])
        print(f"\n[V7] 採用 {accepted} / {len(results)} 走行   "
              f"使用区間集合の対称差: {diff or '空 (合格)'}")
        if diff:
            print("! V7 違反: 走行ごとに違う区間集合で平均している", file=sys.stderr)
            return 2
        xs = [r["x_hat_run"] for r, _ in results
              if r["p2_verdict"] and r["x_hat_run"] is not None]
        if len(xs) > 1:
            import statistics  # noqa: PLC0415
            print(f"     x̂_run: {' / '.join(f'{x:.6f}' for x in xs)}   "
                  f"走行間 std {statistics.stdev(xs) * 100:.4f}% (参考)  "
                  f"(N={len(xs)}。σ_run の推定と判定は Stage 3 / --min-runs 3 以上)")

    rejected = [r["run_id"] for r, _ in results if not r["p2_verdict"]]
    if rejected:
        # 「捨てた走行を必ず表示する」(設計 §レポート 2)。exit 1 は正常な棄却。
        print(f"\n棄却 {len(rejected)} / {len(results)} 走行: {', '.join(rejected)}")
        return 1
    return 0


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="Stage 2: passes.csv から P2 判定と走行代表値 x̂_run を出す",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("--sections", required=True, type=Path,
                    help="sf_measurement_sections.yaml")
    ap.add_argument("--passes", required=True, nargs="+",
                    help="runs/<run_id>.passes.csv (複数可 / glob 可)")
    ap.add_argument("-o", "--output", type=Path, default=Path("runs"),
                    help="出力ディレクトリ")
    ap.add_argument("--run-meta-dir", type=Path, default=None,
                    help="キャンペーンの bags ディレクトリ。走行ごとの車両メタ "
                         "(地図版・車両 ID・Autoware 版) を run.json に載せる。"
                         "**config_fingerprint は動かない**")
    ap.add_argument("--estimator", choices=sfagg2.ESTIMATORS,
                    default=sfagg2.DEFAULT_ESTIMATOR,
                    help="x̂_run の主推定量 (どれを選んでも 4 つとも run.json に残る)。"
                         "既定は Phase A で `arc` (端点) から `regress_arc` に変えた")
    ap.add_argument("--run-id", default="",
                    help="省略時は passes.csv の run_id 列")
    ap.add_argument("--meta", type=Path, default=None,
                    help="Stage 1 の meta.json。省略時は passes.csv の隣を見る")
    ap.add_argument("--no-meta", action="store_true",
                    help="meta.json を読まない (sha256 / 版の突合をしない)")
    ap.add_argument("-q", "--quiet", action="store_true", help="区間別の表を出さない")
    ap.add_argument("--allow-mixed-config", action="store_true",
                    help="構成が食い違っていても続ける (設計 §構成の同一性チェック。"
                         "その事実は run.json の config.issues に残る)")
    # `--delta-ms` は **Phase A で廃止した。** δ は観測量に昇格し、
    # `sections.yaml` の `meta.aggregation.delta_ms` (= config_fingerprint の fatal 材料)
    # から読む。CLI から走行ごとに渡せる状態のままだと **二重に当たる**ので受け付けない。
    # δ を振って感度を見る用途は `sf_window_sensitivity.py --deltas-ms` が担う。
    ap.add_argument("--delta-ms", type=float, default=None,
                    help="**廃止 (Phase A)。** δ は sections.yaml の "
                         "meta.aggregation.delta_ms に書くこと "
                         "(観測量に昇格したので CLI から渡すと二重に当たる)。"
                         "感度解析は sf_window_sensitivity.py --deltas-ms へ")

    g = ap.add_argument_group(
        "P2 の閾値 (既定は sections.yaml の meta.aggregation。上書きは run.json に残る)")
    g.add_argument("--min-coverage", type=float, default=None)
    g.add_argument("--min-speed", type=float, default=None, help="[m/s]")
    g.add_argument("--max-wz", type=float, default=None, help="[rad/s] 車線変更の検知")
    g.add_argument("--max-lat-range", type=float, default=None, help="[m] 同上")
    g.add_argument("--max-pose-gap", type=float, default=None, help="[s]")
    g.add_argument("--max-vel-gap", type=float, default=None, help="[s]")
    g.add_argument("--max-imu-gap", type=float, default=None, help="[s]")
    return ap


if __name__ == "__main__":
    raise SystemExit(main())
