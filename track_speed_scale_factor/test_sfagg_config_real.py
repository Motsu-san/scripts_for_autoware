#!/usr/bin/env python3
"""実データによる構成フィンガープリントの検証 (実装 #7)。

前提は `test_sfagg_aggregate_real.py` と同じ — Stage 1 / Stage 2 を回した出力を見る:

    S=~/autoware_map/odaiba_rinkai/1155-20240731082427587906/sf_measurement_sections.yaml
    A=~/autoware/src
    sf_extract_run.py --bag <run1> --run-id 20260902_161231 --sections $S -o runs/ \\
        --env-param $A/launcher/autoware_launch/autoware_launch/config/localization/environment_adaptor.param.yaml \\
        --node-param $A/universe/autoware_universe/sensing/autoware_speed_scale_estimator/config/speed_scale_estimator.yaml \\
        --vehicle-param $A/launcher/autoware_launch/sensor_kit/sample_sensor_kit_launch/sample_sensor_kit_description/config/vehicle_velocity_converter.param.yaml
    sf_extract_run.py --bag <run2> --run-id 20260902_172304 ... (同じ引数)
    sf_aggregate_run.py --sections $S --passes 'runs/*.passes.csv' -o runs/
    python3 test_sfagg_config_real.py --sections $S --runs runs/ [--src $A]

見るもの:

    ① **確定 9 区間の digest が固定値で再現すること。** ここが動いたら区間定義か
       集計条件のどちらかが変わっている (どちらでも `x̂_base` は取り直し)
    ② **Stage 1 と Stage 2、run1 と run2 で 3 digest が全部一致すること。**
       これが成り立たないと Stage 3 の N が静かに減る
    ③ **実機 3 yaml との突合に fatal が 1 件も出ないこと。** とくに
       `max_angular_velocity` の 0.0105 / 0.011 が誤報にならないこと
    ④ 適用中 SF のスナップショットが実ファイルの値と一致すること
       (グローバル 0.9959749935162547 / per-area 2017675 = 0.993876913529)
    ⑤ 書かれたブロックからの往復
"""

from __future__ import annotations

import argparse
import copy
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import config as sfcfg  # noqa: E402
from sfagg import environment as sfenv  # noqa: E402
from sfagg import sections as sfsec  # noqa: E402

# 確定 9 区間 / 1,335 m + `DEFAULT_AGGREGATION` での digest。
#
# **この値が動いたら、動かした理由を必ず書き残すこと。** 台帳 (#9) の
# `x̂_base` 区間はこの digest ごとに切れるので、黙って動かすと過去の走行と
# 平均できなくなる。
#
# 履歴:
#   2026-09-08  64d7906266daad8b...  実装 #7 の初回実測
#   2026-09-11  7d6efbad6de21f47...  **Phase A。意図的に割った。**
#       `AggregationParams` に `delta_ms` を足したため。`fatal_materials()` は
#       dataclass の全フィールドを材料にするので、値が None のままでもキーが
#       増えた時点で digest が動く。δ を観測量に昇格させる以上、δ が違う走行を
#       同じ母集団として平均できてはいけない —— これは**そのための break**。
#       計画書 `docs/localization/phase_A/phase_a_observable_promotion_plan.md` §2.5。
#       この digest より前の passes.csv は `x_hat_regress_arc` 列が無いので、
#       `REQUIRED_COLUMNS` 側でも弾かれる (二重の歯止め)。
#   2026-10-07  d9a7c1eb96ae9064...  **Phase C-ex §10 (09-16) で割れていたのに、
#       期待値の更新が漏れていた分の追認。** `AggregationParams` に `delta_model` を
#       足した (δ を「端点式」から「v を W で回帰した勾配」に改めた) ので、
#       `delta_ms` のとき (上の 09-11) とまったく同じ理由で digest が動いている:
#       値が既定の `regress_slope` のままでも、**キーが増えた時点で**材料が変わる。
#       差はこの 1 キーだけで、区間の幾何 / 地図 / 重みはどれも動いていない
#       (`geometry_sha256` / `map_sha256` / `weights_sha256` は 09-08 の値のまま)。
#       δ の当て方が違う走行を同じ母集団として平均できてはいけないので、
#       これも**意図された break**。Phase C-ex §10 は 70 本を再処理して
#       ベースラインを作り直している (`reprocess_delta_model.sh`)。
#       記録に残っていなかったのは期待値の更新だけで、実データ側は追従済み。
#   2026-10-08  aa73de1af49ec541...  **実装 #14。意図的に割った。**
#       `AggregationParams` に `max_block_gap_s` (塊の中に許す時間の空き [s]) を
#       足したため。理由の形は 09-11 / 09-16 と同じ —— `fatal_materials()` は
#       dataclass の全フィールドを材料にするので、既定値のままでもキーが増えれば動く。
#       差はこの 1 キーだけで、区間の幾何 / 地図 / 重みはどれも動いていない
#       (`geometry_sha256` / `map_sha256` / `weights_sha256` は 09-08 の値のまま)。
#
#       **何を直したか**: `gated_blocks()` は pose 配列の **インデックス差**しか
#       見ていなかったので、「publish されなかった (= 配列に行が無い)」欠測を
#       跨いで塊が繋がっていた。飛び飛びに結合した分割 bag では 2 通過が
#       1 本の塊に化け、入口が 1 回目・出口が 2 回目の **偽窓** ができる
#       (coverage は 1.0 近くになる)。`max_pose_gap_s` が P2 で弾くので誤った x̂ が
#       台帳に載ることは無いが、**本物の通過が偽窓に置き換わって消える**。
#       キャンペーンの bbox 絞り込みでこれが常態化するので、その前に塞いだ。
#
#       **既存の走行に対しては無害。** 手元の passes.csv 241 ファイル・
#       found=True の 568 通過すべてで `pose_gap_max_s <= 0.3 s` (最大 0.3000 s、
#       `0728_162208` / `ne_l1523_slow`) であり、既定の 0.5 s は 1 つも窓を割らない。
#       窓が変わらない以上 x̂ も動かないが、**digest は割れる**ので過去の走行と
#       同じ母集団としては平均されない。これは設計どおりの歯止め。
EXPECTED_FATAL_DIGEST = \
    "aa73de1af49ec541ac0479c04d2f367a6c231fed5f5a960ebe0742ba0873a0d5"
EXPECTED_GEOMETRY_SHA = \
    "e5065566a5773a5468010c1f9230ae0bb48427dcd9f8dd6a59eea9a4f9f5602d"
EXPECTED_WEIGHTS_SHA = \
    "b3b5517e649fb1ed2f5cae78a54a2d17b173fb587fc78a636b55302fb7fde4a1"
EXPECTED_MAP_SHA = \
    "7f4a0685908fe9a114ad7aeb0422eab8fa78a254037d299a6f6b25bcb6e08dc2"

# 実機の値 (2026-09-08 時点)。
APPLIED_GLOBAL_SF = 0.9959749935162547
APPLIED_PER_AREA_SF = {"2017674": 1.0, "2017675": 0.993876913529}
# 実 bag 2 走行でその棄却が 1 度も起きていないゲート (実装 #5 残件 1)。
NEVER_OBSERVED_GATES = ["max_speed", "max_stamp_lag"]

# `--src` からの相対パス。
ENV_PARAM_REL = ("launcher/autoware_launch/autoware_launch/config/localization/"
                 "environment_adaptor.param.yaml")
NODE_PARAM_REL = ("universe/autoware_universe/sensing/autoware_speed_scale_estimator/"
                  "config/speed_scale_estimator.yaml")
VEHICLE_PARAM_REL = ("launcher/autoware_launch/sensor_kit/sample_sensor_kit_launch/"
                     "sample_sensor_kit_description/config/"
                     "vehicle_velocity_converter.param.yaml")

_FAILED: list[str] = []
_SKIPPED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def skip(name: str, why: str) -> None:
    print(f"  --  {name}  ({why})")
    _SKIPPED.append(name)


# ---------------------------------------------------------------------------
# ① 確定 9 区間の digest
# ---------------------------------------------------------------------------
def test_digest(ss: sfsec.SectionSet, map_path: Path | None) -> None:
    print("\n[1] 確定 9 区間の fatal digest")
    mat = sfcfg.fatal_materials(ss)
    check("区間数と総長", len(ss) == 9 and abs(ss.total_length_m - 1335.0) < 1e-9,
          f"{len(ss)} 区間 / {ss.total_length_m:.0f} m")
    check("geometry_sha256 が実測値", mat["sections_geometry_sha256"]
          == EXPECTED_GEOMETRY_SHA, mat["sections_geometry_sha256"][:16])
    check("weights_sha256 が実測値", mat["weights_sha256"] == EXPECTED_WEIGHTS_SHA,
          mat["weights_sha256"][:16])
    check("map_sha256 が実測値", mat["map_sha256"] == EXPECTED_MAP_SHA,
          str(mat["map_sha256"])[:16])
    d = sfcfg.digest(mat)
    check("fatal digest が実測値", d == EXPECTED_FATAL_DIGEST, d[:24] + "...")
    check("2 回作っても同じ (決定論的)", d == sfcfg.digest(sfcfg.fatal_materials(ss)))

    # 実地図との突合 (設計の表の `map_sha256` は 2 経路から取る)。
    if map_path and map_path.exists():
        actual = sfcfg.file_sha256(map_path)
        iss = sfcfg.verify_map(ss, actual)
        check("実 lanelet2_map.osm の hash が sections.yaml と一致する",
              iss == [], str([str(i) for i in iss]))
    else:
        skip("実地図との突合", "地図が見つからない")

    # 実 sections.yaml に注記を足しても digest は動かないこと (実データ版)。
    ss2 = sfsec.load_sections(ss.path)
    ss2.doc["meta"]["note_for_test"] = "x"
    ss2.file_sha256 = "0" * 64
    check("meta への注記追記では digest は動かない",
          sfcfg.digest(sfcfg.fatal_materials(ss2)) == d)


# ---------------------------------------------------------------------------
# ② Stage 1 / Stage 2 / 2 走行の digest 一致
# ---------------------------------------------------------------------------
def load_outputs(runs: Path) -> tuple[dict, dict]:
    metas = {p.name.split(".")[0]: json.loads(p.read_text(encoding="utf-8"))
             for p in sorted(runs.glob("*.meta.json"))}
    rjs = {p.name.split(".")[0]: json.loads(p.read_text(encoding="utf-8"))
           for p in sorted(runs.glob("*.run.json"))}
    return metas, rjs


def test_stage_agreement(metas: dict, rjs: dict) -> None:
    print("\n[2] Stage 1 / Stage 2 / 走行間の digest 一致")
    if not metas or not rjs:
        skip("digest の一致", "meta.json / run.json が無い")
        return

    for rid, m in metas.items():
        check(f"{rid}: meta.json に config_fingerprint が入っている",
              isinstance(m.get("config_fingerprint"), str)
              and len(m["config_fingerprint"]) == 64)
        check(f"{rid}: meta.json の config ブロックが digest と整合",
              sfcfg.verify_payload(m["config"]) == [],
              str([str(i) for i in sfcfg.verify_payload(m.get("config") or {})]))
        check(f"{rid}: fatal digest が実測値", m["config_fingerprint"]
              == EXPECTED_FATAL_DIGEST, m["config_fingerprint"][:16])

    # ★これが Stage 3 のグループ分けの前提。
    for rid, r in rjs.items():
        m = metas.get(rid)
        if m is None:
            continue
        check(f"{rid}: Stage 1 と Stage 2 の fatal digest が一致",
              r["config_fingerprint"] == m["config_fingerprint"])
        fp1, fp2 = sfcfg.from_payload(m["config"]), sfcfg.from_payload(r["config"])
        check(f"{rid}: warn digest も一致 (Stage 2 は Stage 1 の記録を引き継ぐ)",
              fp2.warn_digest == fp1.warn_digest,
              f"{sfcfg.short(fp2.warn_digest, 8)} vs {sfcfg.short(fp1.warn_digest, 8)}")
        check(f"{rid}: baseline digest も一致",
              fp2.baseline_digest == fp1.baseline_digest)
        check(f"{rid}: fatal issue が無い", fp2.ok,
              str([str(i) for i in fp2.fatal_issues]))

    if len(rjs) > 1:
        groups = sfcfg.group_runs(list(rjs.values()))
        check("2 走行が 1 グループになる", len(groups) == 1,
              str({k[:16]: v for k, v in groups.items()}))
        check("mixed_config が偽", not sfcfg.mixed_config(list(rjs.values())))
        digs = {sfcfg.from_payload(r["config"]).warn_digest for r in rjs.values()}
        check("warn digest も 2 走行で同一 (同じ車両構成・同じトピック構成)",
              len(digs) == 1, str([sfcfg.short(d, 8) for d in digs]))
    else:
        skip("走行間のグループ分け", "run.json が 1 本しかない")


# ---------------------------------------------------------------------------
# ③ 実機 3 yaml との突合
# ---------------------------------------------------------------------------
def test_node_yamls(ss: sfsec.SectionSet, src: Path, metas: dict) -> None:
    print("\n[3] 実機 yaml との突合")
    env_p, node_p, veh_p = (src / ENV_PARAM_REL, src / NODE_PARAM_REL,
                            src / VEHICLE_PARAM_REL)

    if env_p.exists():
        rec, iss = sfcfg.verify_env_param(ss, env_p)
        check("environment_adaptor.param.yaml と食い違わない",
              [i for i in iss if i.severity == sfcfg.FATAL] == [],
              str([str(i) for i in iss]))
        mine = sfenv.EnvParam.from_sections_meta(ss.meta)
        check("subtype -> environment_id が実機と同じ",
              rec and rec["subtype_to_environment_id"]
              == dict(sorted(mine.subtype_to_environment_id.items())),
              str(rec and rec["subtype_to_environment_id"]))
    else:
        skip("environment_adaptor.param.yaml の突合", f"{env_p} が無い")

    observed = None
    for m in metas.values():
        observed = m.get("observed_gates") or observed
    if node_p.exists():
        rec, iss = sfcfg.verify_node_param(ss, node_p, observed_gates=observed)
        fatals = [i for i in iss if i.severity == sfcfg.FATAL]
        check("speed_scale_estimator.yaml と fatal な食い違いが無い",
              fatals == [], str([str(i) for i in fatals]))
        check("allowed_environment_ids が実機と同じ",
              rec["node_allowed_environment_ids"]
              == list(sfenv.EnvParam.from_sections_meta(ss.meta)
                      .allowed_environment_ids),
              str(rec["node_allowed_environment_ids"]))
        if observed:
            # ★丸めの吸収。yaml 0.0105 / 棄却文字列 0.011。素の != なら毎走行誤報する。
            check("max_angular_velocity の 0.0105 / 0.011 で誤報しない",
                  not any(i.code == "gate_mismatch" for i in iss),
                  str([str(i) for i in iss if i.code == "gate_mismatch"]))
            unobs = [i for i in iss if i.code == "gates_unobserved"]
            check("未観測ゲートが 2 本として名指しされる (実装 #5 残件 1)",
                  len(unobs) == 1
                  and all(g in unobs[0].message for g in NEVER_OBSERVED_GATES),
                  str([str(i) for i in unobs]))
        else:
            skip("ゲート閾値の突合", "meta.json に observed_gates が無い")
    else:
        skip("speed_scale_estimator.yaml の突合", f"{node_p} が無い")

    if veh_p.exists():
        g = sfcfg.read_applied_global_sf(veh_p)
        check("適用中グローバル SF が実ファイルの値",
              abs(g - APPLIED_GLOBAL_SF) < 1e-15, repr(g))
    else:
        skip("vehicle_velocity_converter.param.yaml の読み取り", f"{veh_p} が無い")


# ---------------------------------------------------------------------------
# ④ baseline スナップショット
# ---------------------------------------------------------------------------
def test_baseline(metas: dict) -> None:
    print("\n[4] baseline (適用中 SF のスナップショット)")
    if not metas:
        skip("baseline", "meta.json が無い")
        return
    for rid, m in metas.items():
        fp = sfcfg.from_payload(m["config"])
        per = fp.baseline.get("applied_per_area_sf")
        check(f"{rid}: per-area SF が LL2 の実値",
              per == APPLIED_PER_AREA_SF, str(per))
        g = fp.baseline.get("applied_global_sf")
        if g is None:
            skip(f"{rid}: グローバル SF", "--vehicle-param を渡さずに抽出した")
        else:
            # 突合は 1e-12。**書かれた値は `_canonical` の 12 桁丸めがかかる**ので
            # 実ファイルの 0.9959749935162547 が 0.995974993516 になる。
            # スナップショットは変化の検出器で、適用値の正本ではない
            # (`baseline_materials` の docstring)。
            check(f"{rid}: グローバル SF が実ファイルの値と 1e-12 で一致",
                  abs(g - APPLIED_GLOBAL_SF) < 1e-12, repr(g))
            check(f"{rid}: ただし末尾の桁は落ちている (正本は param_file の側)",
                  g != APPLIED_GLOBAL_SF)
        # 設計 §書き換え提案の併記。per-area は現行グローバル値に対する絶対値として
        # チューニングされているので、実効スケールを台帳から再現できる必要がある。
        if g is not None and per and "2017675" in per:
            eff = g * per["2017675"]
            check(f"{rid}: トンネル内実効スケール G x A が再現できる",
                  abs(eff - 0.98987) < 1e-4, f"{eff:.10f}")


# ---------------------------------------------------------------------------
# ⑤ 往復
# ---------------------------------------------------------------------------
def test_roundtrip(metas: dict, rjs: dict) -> None:
    print("\n[5] 書かれたブロックからの往復")
    for label, docs in (("meta.json", metas), ("run.json", rjs)):
        for rid, d in docs.items():
            block = d.get("config")
            if not block:
                skip(f"{label} {rid} の往復", "config ブロックが無い")
                continue
            fp = sfcfg.from_payload(block)
            check(f"{label} {rid}: 3 digest が往復する",
                  fp.digest == block["digest"]
                  and fp.warn_digest == block["warn_digest"]
                  and fp.baseline_digest == block["baseline_digest"])
            bad = copy.deepcopy(block)
            bad["fatal"]["aggregation"]["boundary_eps_m"] = 5.0
            check(f"{label} {rid}: 手編集が digest 不整合として出る",
                  any(i.code == "config_digest_mismatch"
                      for i in sfcfg.verify_payload(bad)))


# ---------------------------------------------------------------------------
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="実データによる #7 の検証")
    ap.add_argument("--sections", required=True, type=Path,
                    help="sf_measurement_sections.yaml")
    ap.add_argument("--runs", type=Path, default=Path("runs"),
                    help="sf_extract_run.py / sf_aggregate_run.py の出力ディレクトリ")
    ap.add_argument("--src", type=Path, default=Path("~/autoware/src").expanduser(),
                    help="autoware の src/ (実機 param yaml の探索元)")
    ap.add_argument("--map", type=Path, default=None,
                    help="lanelet2_map.osm。省略時は sections.yaml の隣")
    args = ap.parse_args(argv)

    ss = sfsec.load_sections(args.sections)
    map_path = args.map or (Path(args.sections).expanduser().resolve().parent
                            / (ss.meta.get("map_file") or "lanelet2_map.osm"))
    metas, rjs = load_outputs(args.runs.expanduser())
    print(f"sections {args.sections}  ({len(ss)} 区間 / {ss.total_length_m:.0f} m)")
    print(f"runs     {args.runs}  (meta {len(metas)} / run {len(rjs)})")

    test_digest(ss, map_path)
    test_stage_agreement(metas, rjs)
    test_node_yamls(ss, args.src.expanduser(), metas)
    test_baseline(metas)
    test_roundtrip(metas, rjs)

    print()
    if _SKIPPED:
        print(f"省略 {len(_SKIPPED)} 件: " + ", ".join(_SKIPPED))
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全項目 OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
