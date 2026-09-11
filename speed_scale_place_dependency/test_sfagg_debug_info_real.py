#!/usr/bin/env python3
"""実 bag による debug_info パーサの検証 (実装 #5)。

設計 §「検証」には debug_info 単独の項目が無い (V6 は #12、V8④ も #12) ので、
ここで見るのは **パーサが実データを取りこぼしていないこと** と、
**#12 が V6 / V8④ を回すのに足る材料が出ていること** の 2 つ:

    R1  実 bag の debug_info が 1 件も `Unknown` にならないこと。
        文言は test_sfagg_debug_info.py に凍結してあるが、凍結が実物と合っている
        かは実 bag でしか分からない
    R2  ティック数がトピックのメッセージ数と厳密に一致すること (取りこぼしなし)
    R3  実測抽出したゲート閾値が node の yaml と `compare_gates` で 0 mismatch
        (`--node-params` を渡したときのみ)
    R4  `TimeDifferenceTooLarge` の 100% が直前の棄却の二次的な結果であること。
        これが崩れる走行は「本当に pose が飛んでいる」ので扱いが変わる
    R5  タイマ間隔の中央値が `update_interval` 0.3 s と 1e-4 以内で一致し、
        ティック落ちが 0 であること
    R6  ticks.csv の書き -> 読みで summary が完全一致すること
        (設計 §保持ポリシー「bag は捨てて ticks.csv を無期限保持」の前提)
    R7  ノードが棄却した env_id が、オフライン側の `allowed_environment_ids` と
        矛盾しないこと (`--sections` を渡したときのみ)
    R8  **V6 の下見** — 区間の窓に入る採択ティックから従来方式で x̂ を作り、
        区間弧長比とどれだけ違うかを実測する。**一致は要求しない**
        (`--runs` に sf_extract_run.py の出力があるときのみ)

使い方:
    python3 test_sfagg_debug_info_real.py \
        --bag run1=<...>/record_replay_20260902_161231_0.db3 \
        --bag run2=<...>/record_replay_20260902_172304_0.db3 \
        [--node-params ~/autoware/src/universe/autoware_universe/sensing/\
autoware_speed_scale_estimator/config/speed_scale_estimator.yaml] \
        [--sections ~/autoware_map/odaiba_rinkai/1155-.../sf_measurement_sections.yaml] \
        [--runs runs/]
"""

from __future__ import annotations

import argparse
import csv
import shutil
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import bagio  # noqa: E402
from sfagg import debug_info as sfdbg  # noqa: E402

_FAILED: list[str] = []

# ノードの既定 (`config/speed_scale_estimator.yaml`)。yaml を渡さなかったときの
# タイマ間隔の期待値にだけ使う。
UPDATE_INTERVAL_S = 0.3


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def note(text: str) -> None:
    print(f"     {text}")


# ---------------------------------------------------------------------------
def load(path: str, run_id: str, topic: str) -> tuple[sfdbg.TickStream, int]:
    bag = bagio.open_run(path)
    info = bag.topics().get(topic)
    if info is None:
        raise SystemExit(f"{run_id}: {topic} が bag に無い")
    return sfdbg.parse_stream(bag.read(topic, "debug_info"), run_id=run_id), info.count


# ---------------------------------------------------------------------------
def test_coverage(runs: dict) -> None:
    """R1 / R2: 文言の取りこぼしとティック数。"""
    print("\n[R1/R2] 文言の網羅とティック数")
    for rid, r in runs.items():
        st, n_msg = r["stream"], r["n_msg"]
        s = st.summary()
        check(f"{rid}: Unknown が 0 件", s["unknown"]["n"] == 0,
              f"{s['unknown']['n']} 件  {s['unknown']['samples']}")
        check(f"{rid}: ティック数 = トピックのメッセージ数", len(st) == n_msg,
              f"{len(st):,} / {n_msg:,}")
        check(f"{rid}: 採択 + 棄却 = 全ティック",
              sum(s["reason_histogram"].values()) == len(st))
        note(f"{rid}: 採択 {s['n_accepted']:,} / {len(st):,} "
             f"({s['accept_rate'] * 100:.2f}%)   理由 {len(s['reason_histogram'])} 種")
        for reason, n in s["reason_histogram"].items():
            note(f"    {reason:<30} {n:>7,}  {n / len(st) * 100:5.2f}%")


def test_gates(runs: dict, node_params: dict, yaml_path) -> None:
    """R3: 実測抽出した閾値と yaml の突合。"""
    print("\n[R3] ゲート閾値の実測抽出と yaml の突合")
    if not node_params:
        note("--node-params が無いので突合しない (実測値だけ出す)")
    for rid, r in runs.items():
        g = r["stream"].observed_gates()
        note(f"{rid}: " + ", ".join(
            f"{k}={'-' if v is None else format(v, '.3f')}" for k, v in g.items()))
        check(f"{rid}: 閾値の食い違いなし", r["stream"].gate_conflicts() == [],
              str(r["stream"].gate_conflicts()))
        if not node_params:
            continue
        # `update_interval` は棄却文字列に出ないので突合の対象から外す
        # (R5 のタイマ間隔の期待値としてだけ使う)。
        cmp_ = sfdbg.compare_gates(
            g, {k: v for k, v in node_params.items() if k != "update_interval"})
        bad = {p: v for p, v in cmp_["params"].items() if v["status"] == "mismatch"}
        check(f"{rid}: yaml と mismatch 0 件", not bad, str(bad))
        # 0.0105 -> 観測 0.011 が ok になっていることの実データでの確認。
        mav = cmp_["params"]["max_angular_velocity"]
        check(f"{rid}: max_angular_velocity は {{:.3f}} 丸めを織り込んで ok",
              mav["status"] == "ok",
              f"実測 {mav['observed']} / yaml {mav['expected']}")
        unobs = [p for p, v in cmp_["params"].items() if v["status"] == "unobserved"]
        note(f"{rid}: 未観測 {unobs} — その棄却が 1 度も起きなかっただけで異常ではない")
    if node_params:
        note(f"yaml: {yaml_path}")


def test_cascade(runs: dict) -> None:
    """R4: TimeDifferenceTooLarge が二次的な結果であること。"""
    print("\n[R4] TimeDifferenceTooLarge の cascade")
    for rid, r in runs.items():
        c = r["stream"].cascade()
        check(f"{rid}: TDL の 100% が直前の棄却由来", c["frac"] == 1.0,
              f"{c['n_cascaded']:,} / {c['n_time_diff_too_large']:,} "
              f"= {(c['frac'] or 0) * 100:.1f}%")
        note(f"{rid}: TDL は全ティックの "
             f"{c['n_time_diff_too_large'] / len(r['stream']) * 100:.1f}%。"
             "独立な原因として読むと「pose が 0.6 秒飛んでいる」と誤診する")


def test_timing(runs: dict, node_params: dict) -> None:
    """R5: タイマの回り方。"""
    print("\n[R5] タイマ間隔")
    want = node_params.get("update_interval", UPDATE_INTERVAL_S)
    for rid, r in runs.items():
        t = r["stream"].tick_timing()
        check(f"{rid}: 間隔の中央値が update_interval {want} s と 1e-4 以内",
              abs(t["dt_median_s"] - want) < 1e-4, f"{t['dt_median_s']:.9f} s")
        check(f"{rid}: ティック落ち 0", t["n_dt_over_1_5x"] == 0,
              f"{t['n_dt_over_1_5x']} 回")
        note(f"{rid}: 間隔 min {t['dt_min_s']:.6f} / max {t['dt_max_s']:.6f} s、"
             f"全長 {t['span_s']:.1f} s、記録遅れ max {t['recv_lag_max_ms']:.1f} ms")
        k = r["stream"].kf_trend()
        note(f"{rid}: KF sf {k['sf_first']:.9f} -> {k['sf_last']:.9f} "
             f"(min {k['sf_min']:.9f} / max {k['sf_max']:.9f}) std {k['std_last']:.6f}")


def test_csv_roundtrip(runs: dict) -> None:
    """R6: ticks.csv を経由しても summary が変わらないこと。"""
    print("\n[R6] ticks.csv の往復 (bag を捨ててよいことの前提)")
    tmp = Path(tempfile.mkdtemp(prefix="sfdbg_real_"))
    try:
        for rid, r in runs.items():
            st = r["stream"]
            path = tmp / f"{rid}.ticks.csv.gz"
            n = sfdbg.write_ticks_csv(path, st.ticks)
            back = sfdbg.read_ticks_csv(path)
            check(f"{rid}: 行数", n == len(st) == len(back), f"{n:,}")
            check(f"{rid}: 全列が往復", st.rows() == back.rows())
            # `topic` / `reason_templates` は CSV に持たせていないので比べない。
            keys = ("n_ticks", "n_accepted", "accept_rate", "reason_histogram",
                    "observed_gates", "gate_conflicts", "tick_timing", "cascade",
                    "environment_ids", "flags_implied", "kf_trend",
                    "ndt_stability_no_sample")
            a, b = st.summary(), back.summary()
            diff = [k for k in keys if a[k] != b[k]]
            check(f"{rid}: summary の {len(keys)} 項目が一致", not diff, str(diff))
            note(f"{rid}: {path.stat().st_size / 1e6:.2f} MB "
                 f"({path.stat().st_size / n:.0f} B/行)")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_environment(runs: dict, allowed: tuple) -> None:
    """R7: ノードが棄却した env_id とオフラインの許可集合が矛盾しないこと。"""
    print("\n[R7] environment_id の実効値")
    for rid, r in runs.items():
        e = r["stream"].environment_ids()
        note(f"{rid}: 採択 {e['accepted']} / 棄却 {e['rejected']}   "
             f"フラグ推定 {r['stream'].flags_implied()}")
        if allowed is None:
            continue
        # ノードが棄却した id がオフラインの許可集合に入っていたら、
        # オフライン判定が実機と乖離している (設計が meta.environment を fatal に
        # している理由そのもの)。
        bad = set(e["rejected"]) & set(allowed)
        check(f"{rid}: ノードが棄却した env_id が許可集合に入っていない", not bad,
              f"許可 {list(allowed)} / 棄却 {e['rejected']}")
        out = set(e["accepted"]) - set(allowed)
        check(f"{rid}: ノードが採択した env_id は許可集合の中", not out, str(sorted(out)))


def test_v6_preview(runs: dict, runs_dir: Path) -> None:
    """R8: V6 の下見。ティック集計と区間弧長比の差を実測する (一致は要求しない)。"""
    print("\n[R8] V6 の下見 — ティック集計 vs 区間弧長比 (一致は要求しない)")
    for rid, r in runs.items():
        st = r["stream"]
        cand = sorted(runs_dir.glob("*.passes.csv"))
        path = next((c for c in cand if r["bag_run_id"] in c.name), None)
        if path is None:
            note(f"{rid}: passes.csv が {runs_dir} に無いので飛ばす")
            continue
        print(f"  {rid}  ({path.name})")
        print(f"    {'id':>8} {'x_hat_arc':>10} {'ticks':>6} {'採択':>5} "
              f"{'v_pose/v_wheel':>15} {'差%':>8}")
        worst = 0.0
        for row in csv.DictReader(path.open()):
            if row["found"] != "True":
                continue
            w = st.in_window(int(row["t_entry_ns"]), int(row["t_exit_ns"]))
            acc = [t for t in w if t.accepted]
            if not acc:
                print(f"    {row['section_id']:>8}  窓に採択ティックが無い")
                continue
            # ノードと同じ流儀: 窓平均車輪速で割った比を、ティックをまたいで足す。
            ratio = (sum(t["v_pose"] for t in acc)
                     / sum(t["v_wheel_win"] for t in acc))
            x = float(row["x_hat_arc"])
            d = (ratio / x - 1.0) * 100.0
            worst = max(worst, abs(d))
            print(f"    {row['section_id']:>8} {x:10.6f} {len(w):6d} {len(acc):5d} "
                  f"{ratio:15.6f} {d:+8.4f}")
        # 0.5% は「配線を間違えた」を捕まえるだけの緩い上限。V6 の合格基準ではない。
        check(f"{rid}: 差は 0.5% 以内 (配線ミスの検出器)", worst < 0.5,
              f"最大 {worst:.4f}%")
        note(f"{rid}: 区間弧長比の加重SE は 0.0072% なので、ティック集計は "
             f"1〜2 桁粗い。V6 が「一致は要求しない」のはこのため")


# ---------------------------------------------------------------------------
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description="実 bag による debug_info パーサの検証 (実装 #5)")
    ap.add_argument("--bag", action="append", required=True, metavar="ID=PATH")
    ap.add_argument("--node-params", type=Path, default=None,
                    help="speed_scale_estimator.yaml (実測閾値との突合)")
    ap.add_argument("--sections", type=Path, default=None,
                    help="sf_measurement_sections.yaml (env の許可集合の突合)")
    ap.add_argument("--runs", type=Path, default=None,
                    help="sf_extract_run.py の出力ディレクトリ (V6 の下見)")
    ap.add_argument("--topic-debug-info", default=bagio.DEFAULT_TOPICS["debug_info"])
    args = ap.parse_args(argv)

    node_params: dict = {}
    if args.node_params:
        node_params = sfdbg.node_params_from_yaml(args.node_params)
        # update_interval は GATE_PARAMS に無いので個別に読む (R5 の期待値)。
        import yaml  # noqa: PLC0415

        doc = yaml.safe_load(args.node_params.expanduser().read_text(encoding="utf-8"))
        ros = (doc.get("/**") or {}).get("ros__parameters", {}) if isinstance(doc, dict) else {}
        if "update_interval" in ros:
            node_params["update_interval"] = float(ros["update_interval"])

    allowed = None
    if args.sections:
        from sfagg import environment as sfenv  # noqa: PLC0415
        from sfagg import sections as sfsec  # noqa: PLC0415

        ss = sfsec.load_sections(args.sections)
        allowed = sfenv.EnvParam.from_sections_meta(ss.meta).allowed_environment_ids

    runs: dict = {}
    for spec in args.bag:
        rid, path = spec.split("=", 1)
        st, n_msg = load(path, rid, args.topic_debug_info)
        runs[rid] = {"stream": st, "n_msg": n_msg,
                     "bag_run_id": bagio.default_run_id(bagio.resolve_bag_paths(path))}
        print(f"{rid}: {runs[rid]['bag_run_id']}  debug_info {n_msg:,} 件")

    test_coverage(runs)
    test_gates(runs, node_params, args.node_params)
    test_cascade(runs)
    test_timing(runs, node_params)
    test_csv_roundtrip(runs)
    test_environment(runs, allowed)
    if args.runs:
        test_v6_preview(runs, args.runs.expanduser())

    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全て OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
