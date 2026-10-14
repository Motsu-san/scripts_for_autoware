#!/usr/bin/env python3
"""sfagg.config の自己テスト (実装 #7)。

合成データで回す。**ROS も実 bag も要らない。** 実 bag での突合は
`test_sfagg_config_real.py` の担当。

fingerprint は「動かないこと」と「動くこと」の両方が仕様なので、
**何で digest が動き、何では動かないか**を 1 本ずつ固定するのがこのテストの主目的:

    動かない: meta への注記追記 (= sections.yaml の file hash) / 既定値を yaml に
              明記したかどうか / QC の定数 / debug_info の有無 / estimator /
              ツールの版 / ワークスペースのパス
    動く    : 区間の幾何 (1 mm) / 区間集合 / 長さ重み / 窓の定義 (boundary_eps_m) /
              P2 の閾値 (欠測ゲート 3 本を含む) / env 判定の定義 / 地図

あわせて、fingerprint の材料が **書いた形から復元できる** こと (as_dict ->
from_payload の 3 digest 往復) を固定する。ここが崩れると台帳 (#9) が
「同じ構成」を別グループとして数えるので、判定の N が静かに減る。

    python3 test_sfagg_config.py
"""

from __future__ import annotations

import copy
import inspect
import json
import math
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sf_aggregate_run as s2  # noqa: E402
import test_sfagg_aggregate as ta  # noqa: E402  合成 SectionSet / passes.csv を共用する
from sfagg import aggregate as sfagg2  # noqa: E402
from sfagg import config as sfcfg  # noqa: E402
from sfagg import environment as sfenv  # noqa: E402
from sfagg import sections as sfsec  # noqa: E402

_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def fatal_digest(ss, params=None) -> str:
    return sfcfg.digest(sfcfg.fatal_materials(ss, params))


# ---------------------------------------------------------------------------
# 1. canonical_json / digest
# ---------------------------------------------------------------------------
def test_canonical() -> None:
    print("\n[1] canonical_json / digest")

    check("キー順に依らない",
          sfcfg.digest({"a": 1, "b": 2}) == sfcfg.digest({"b": 2, "a": 1}))
    check("入れ子でもキー順に依らない",
          sfcfg.digest({"x": {"a": 1, "b": 2}}) == sfcfg.digest({"x": {"b": 2, "a": 1}}))
    # リストは順序が意味を持つ (section_ids の並びが変われば別構成)。
    check("リストの順序は digest を動かす",
          sfcfg.digest([1, 2]) != sfcfg.digest([2, 1]))

    # yaml の `6` と `6.0` は同じ設定。素の json だと digest が割れる。
    check("整数値の float と int が同一視される",
          sfcfg.digest({"min_speed": 6.0}) == sfcfg.digest({"min_speed": 6}))
    check("値が違えば同一視しない",
          sfcfg.digest({"v": 6.0}) != sfcfg.digest({"v": 6.5}))

    # 12 桁丸め。float 演算の 1e-17 のゴミで「構成が変わった」と誤報しない。
    check("1e-17 のゴミは digest を動かさない",
          sfcfg.digest({"w": 0.1 + 0.2}) == sfcfg.digest({"w": 0.3}))
    check("1e-11 の差は digest を動かす (丸めは 12 桁)",
          sfcfg.digest({"w": 0.5}) != sfcfg.digest({"w": 0.5 + 1e-11}))

    for bad in (float("nan"), float("inf"), -float("inf")):
        try:
            sfcfg.digest({"v": bad})
            ok = False
        except sfcfg.ConfigError:
            ok = True
        check(f"NaN / Inf は例外 ({bad})", ok)

    # numpy スカラが素の python 型と同じ digest になること (材料に紛れ込んでも
    # 「同じ構成なのに digest が違う」を起こさない)。
    check("numpy スカラは素の型と同じ digest",
          sfcfg.digest({"a": np.float64(1.5), "b": np.int64(3), "c": np.bool_(True)})
          == sfcfg.digest({"a": 1.5, "b": 3, "c": True}))

    check("canonical_json は分離子を詰める (改行も空白も入らない)",
          " " not in sfcfg.canonical_json({"a": 1, "b": [1, 2]}))
    check("日本語がエスケープされない (レビューで読めるため)",
          "区間" in sfcfg.canonical_json({"k": "区間"}))
    check("short(None) は '-'", sfcfg.short(None) == "-" and sfcfg.short("") == "-")


# ---------------------------------------------------------------------------
# 2. fatal バケツ — 何で動き、何では動かないか
# ---------------------------------------------------------------------------
def test_fatal_materials(tmp: Path) -> None:
    print("\n[2] fatal 材料")
    ss = ta.synth_sectionset()
    base = sfcfg.fatal_materials(ss)

    # `pose_source` だけは既定値 (`"replay"`) のときキーごと省く。**既にある 70 本の
    # run.json の digest を動かさないため** (材料に増やすと、同じ物理条件の走行なのに
    # digest が変わって Phase B/C/D のベースラインが全部取り直しになる)。
    check("既定では pose_source 以外の FATAL_KEYS が全部埋まる",
          sorted(base) == sorted(k for k in sfcfg.FATAL_KEYS if k != "pose_source"),
          str(sorted(set(sfcfg.FATAL_KEYS) ^ set(base) - {"pose_source"})))
    full = sfcfg.fatal_materials(ss, pose_source=sfcfg.POSE_SOURCE_VEHICLE_RAW)
    check("生 bag なら FATAL_KEYS が全部埋まる",
          sorted(full) == sorted(sfcfg.FATAL_KEYS),
          str(sorted(set(sfcfg.FATAL_KEYS) ^ set(full))))

    # 設計 §構成の同一性チェックの `meta.aggregation`。`as_meta()` の疎な形ではなく
    # 全 17 キー (実装 #6 残件 2「欠測ゲート 3 本も材料に入れること」+ Phase A の δ)。
    # **キー数を直書きしない** —— `AggregationParams` にフィールドを足したら材料も
    # 増えるのが仕様で、数を固定するとその仕様ではなく数を守ることになる。
    check("aggregation は AggregationParams の全フィールド",
          sorted(base["aggregation"])
          == sorted(sfsec.AggregationParams.__dataclass_fields__),
          f"{len(base['aggregation'])} キー")
    for k in ("max_pose_gap_s", "max_vel_gap_s", "max_imu_gap_s", "max_gap_samples"):
        check(f"aggregation に {k} が入る (as_meta() は既定だと落とす)",
              k in base["aggregation"])
    # Phase A: δ は観測量に当たるので **fatal 材料に入っていなければならない**。
    # ここが抜けると「δ が違う passes.csv」を黙って同じ母集団として平均できてしまう。
    check("aggregation に delta_ms が入る (Phase A。δ は観測量の定義)",
          "delta_ms" in base["aggregation"])
    ss_delta = ta.synth_sectionset()
    ss_delta.doc["meta"]["aggregation"] = dict(sfsec.DEFAULT_AGGREGATION, delta_ms=45.9)
    check("δ を変えると digest が割れる",
          fatal_digest(ss_delta) != fatal_digest(ss))
    ss_delta2 = ta.synth_sectionset()
    ss_delta2.doc["meta"]["aggregation"] = dict(sfsec.DEFAULT_AGGREGATION, delta_ms=44.0)
    check("δ の値ごとに別 digest (同じ δ なら同じ)",
          fatal_digest(ss_delta2) != fatal_digest(ss_delta))
    # Phase C-ex: δ の **当て方** も観測量の値を動かすので fatal 材料。
    ss_dm = ta.synth_sectionset()
    ss_dm.doc["meta"]["aggregation"] = dict(sfsec.DEFAULT_AGGREGATION, delta_ms=45.9,
                                            delta_model="endpoint")
    check("aggregation に delta_model が入る (Phase C-ex)", "delta_model" in base["aggregation"])
    check("delta_model を変えると digest が割れる",
          fatal_digest(ss_dm) != fatal_digest(ss_delta))
    ss_dm2 = ta.synth_sectionset()
    ss_dm2.doc["meta"]["aggregation"] = dict(sfsec.DEFAULT_AGGREGATION, delta_ms=45.9,
                                             delta_model="regress_slope")
    check("delta_model を既定値で明記しても digest は同じ",
          fatal_digest(ss_dm2) == fatal_digest(ss_delta))

    # ★これが #6 残件 2 の実質的な合格基準: 既定値を書いた yaml と書いていない
    #   yaml が同じ digest になること。疎な `as_meta()` をそのまま材料にすると割れる。
    ss_explicit = ta.synth_sectionset()
    agg = dict(sfsec.DEFAULT_AGGREGATION)
    agg.update(max_pose_gap_s=sfsec.DEFAULT_MAX_POSE_GAP_S,
               max_vel_gap_s=sfsec.DEFAULT_MAX_VEL_GAP_S,
               max_imu_gap_s=sfsec.DEFAULT_MAX_IMU_GAP_S,
               max_gap_samples=sfsec.DEFAULT_MAX_GAP_SAMPLES)
    ss_explicit.doc["meta"]["aggregation"] = agg
    check("既定値を yaml に明記しても digest は変わらない",
          fatal_digest(ss_explicit) == fatal_digest(ss))

    # --- 動かないもの ---------------------------------------------------
    ss_note = ta.synth_sectionset()
    ss_note.doc["meta"]["note"] = "レビューのための注記を 1 行足した"
    ss_note.file_sha256 = "f" * 64          # ファイルの hash は当然動く
    check("meta に注記を足しても fatal digest は動かない "
          "(file hash を fatal にしていないことの検出器)",
          fatal_digest(ss_note) == fatal_digest(ss))
    check("そのとき warn 側の sections_file_sha256 は動く",
          sfcfg.warn_materials(ss=ss_note)["sections_file_sha256"]
          != sfcfg.warn_materials(ss=ss)["sections_file_sha256"])

    ss_order = ta.synth_sectionset()
    ss_order.sections = list(reversed(ss_order.sections))
    check("区間の並び順を変えても幾何 hash は動かない (geometry_sha256 は id 順)",
          ss_order.geometry_sha256 == ss.geometry_sha256)
    check("ただし section_ids の並びは fatal 材料なので digest は動く",
          fatal_digest(ss_order) != fatal_digest(ss))

    # --- 動くもの -------------------------------------------------------
    ss_mm = ta.synth_sectionset()
    P = ss_mm.sections[0].polyline.copy()
    P[1, 0] += 0.001                        # 1 mm
    ss_mm.sections[0] = sfsec.Section(
        section_id=ss_mm.sections[0].section_id, lanelet_ids=["1"], heading_rad=0.0,
        length_m=ss_mm.sections[0].length_m, polyline=P, arc=sfsec.polyline_arc(P))
    check("幾何を 1 mm 動かすと digest が動く", fatal_digest(ss_mm) != fatal_digest(ss))

    ss_less = ta.synth_sectionset(
        {k: v for k, v in list(ta.SECTION_LENGTHS.items())[:8]})
    check("区間を 1 本抜くと digest が動く", fatal_digest(ss_less) != fatal_digest(ss))
    check("そのとき weights_sha256 も動く (独立な検出器)",
          ss_less.weights_sha256 != ss.weights_sha256)

    ss_map = ta.synth_sectionset()
    ss_map.doc["meta"]["map_sha256"] = "1" * 64
    check("地図が変われば digest が動く", fatal_digest(ss_map) != fatal_digest(ss))

    p_eps = sfsec.AggregationParams.from_meta(ss.meta, boundary_eps_m=0.75)
    check("boundary_eps_m を動かすと digest が動く (V3 の凍結を守る)",
          fatal_digest(ss, p_eps) != fatal_digest(ss))
    for k in ("max_pose_gap_s", "max_vel_gap_s", "max_imu_gap_s"):
        p_gap = sfsec.AggregationParams.from_meta(ss.meta, **{k: 0.42})
        check(f"欠測ゲート {k} を動かすと digest が動く",
              fatal_digest(ss, p_gap) != fatal_digest(ss))

    ss_env = ta.synth_sectionset()
    ss_env.doc["meta"]["environment"] = {
        "source": "lanelet2", "subtype_to_environment_id": {"uniform_road": 7}}
    check("env 判定の定義が変われば digest が動く",
          fatal_digest(ss_env) != fatal_digest(ss))

    # 構造的な担保: 材料に bag 由来のものが入る経路は **pose_source ただ 1 つ**。
    # V8④ の「bag の中身で digest が動かない」は `meta` を取らないことで保っている
    # (→ test_sfagg_aggregate.py) 一方、pose の出どころだけは Phase D 実施記録 §10.3 の
    # 穴 (生 pose と replay pose が sd 0.11% 違うのに同じ母集団になる) を塞ぐために
    # **意図的に例外にした**。増やすならここのテストを必ず通ること。
    check("fatal_materials() の引数は sections + params + pose_source だけ",
          list(inspect.signature(sfcfg.fatal_materials).parameters)
          == ["ss", "params", "pose_source"])

    # --- pose_source (実装 #13。Phase D §10.2/§10.3) --------------------
    d0 = fatal_digest(ss)
    check("pose_source 既定 (None) と 'replay' は同じ digest = 既存 run.json と互換",
          sfcfg.digest(sfcfg.fatal_materials(ss, pose_source=None)) == d0
          and sfcfg.digest(sfcfg.fatal_materials(
              ss, pose_source=sfcfg.POSE_SOURCE_DEFAULT)) == d0)
    d_raw = sfcfg.digest(sfcfg.fatal_materials(
        ss, pose_source=sfcfg.POSE_SOURCE_VEHICLE_RAW))
    check("生 bag の走行は digest が割れる (replay と混ぜられない)", d_raw != d0)
    check("同じ pose_source なら決定論的",
          d_raw == sfcfg.digest(sfcfg.fatal_materials(
              ss, pose_source=sfcfg.POSE_SOURCE_VEHICLE_RAW)))


# ---------------------------------------------------------------------------
# 3. warn / baseline バケツ
# ---------------------------------------------------------------------------
def test_warn_baseline(tmp: Path) -> None:
    print("\n[3] warn / baseline 材料")
    ss = ta.synth_sectionset()
    meta = {
        "sections_yaml_sha256": ss.file_sha256,
        "topic_map": {"pose": "/localization/pose_estimator/pose"},
        "topic_presence": {"pose": True, "debug_info": True},
        "observable_params": {"cell_m": 24.8, "a_long_dt_s": 0.3,
                              "node_wz_gate": 0.0105},
        "path_qc": {"params": {"grid_step_m": 1.0}},
        # Stage 1 は GATE_PARAMS 7 本を必ず全部書く (未観測は None)。
        "observed_gates": {"max_pose_lag": 0.5, "max_stamp_lag": None,
                           "max_angular_velocity": 0.011, "max_speed": None,
                           "min_speed": 6.0,
                           "max_ndt_longitudinal_correction": 0.15,
                           "max_ndt_lateral_correction": 0.25},
        "debug_info": {"reason_templates": {"PoseEmpty": "Pose is empty"},
                       "flags_implied": {"enable_ndt_stability_check": True}},
        "environment": {"areas": [
            {"way_id": "2017674", "longitudinal_scale_factor": 1.0},
            {"way_id": "2017675", "longitudinal_scale_factor": 0.993876913529}]},
    }
    w = sfcfg.warn_materials(meta, ss=ss)
    check("WARN_KEYS の既知キーが全部そろう (取れなかったものも None で残す)",
          all(k in w for k in sfcfg.WARN_KEYS if not k.startswith("node_")))

    # 実装 #5 残件 1: 未観測が続くゲートは永久に検証できない → 毎走行明示する。
    check("gates_unobserved に未観測のゲートが並ぶ",
          w["gates_unobserved"] == ["max_speed", "max_stamp_lag"],
          str(w["gates_unobserved"]))
    check("observed_gates が無ければ gates_unobserved は None (空リストではない)",
          sfcfg.warn_materials({}, ss=ss)["gates_unobserved"] is None)

    # 文言の雛形。生の文言は毎走行変わるが雛形は変わらない (実装 #5 の 3)。
    m2 = copy.deepcopy(meta)
    m2["debug_info"]["reason_templates"]["PoseEmpty"] = "Pose is missing"
    check("reason_templates が変われば hash が動く (ノードの文言変化の検知)",
          sfcfg.warn_materials(m2, ss=ss)["reason_templates_sha256"]
          != w["reason_templates_sha256"])

    # topic_presence は warn。fatal を動かしてはいけない (V8④/V8⑤ の前提)。
    fp_a = sfcfg.build_stage1(ss, meta=meta)
    m3 = copy.deepcopy(meta)
    m3["topic_presence"]["debug_info"] = False
    m3.pop("observed_gates"); m3.pop("debug_info")
    fp_b = sfcfg.build_stage1(ss, meta=m3)
    check("debug_info が無い走行でも fatal digest は同じ",
          fp_a.digest == fp_b.digest)
    check("warn digest だけが動く", fp_a.warn_digest != fp_b.warn_digest)
    d = fp_a.compare(fp_b)
    check("compare の severity は warn", d.severity == "warn", d.severity)
    check("compare が動いたキーを名指しする",
          any(k.startswith("topic_presence") for k, _, _ in d.warn),
          str([k for k, _, _ in d.warn]))

    # QC の定数 (実装 #4 残件 5)。x̂ に効かないので warn 側。
    m4 = copy.deepcopy(meta)
    m4["path_qc"]["params"]["grid_step_m"] = 2.0
    fp_c = sfcfg.build_stage1(ss, meta=m4)
    check("path_qc の grid_step_m は warn 側 (fatal は動かない)",
          fp_c.digest == fp_a.digest and fp_c.warn_digest != fp_a.warn_digest)
    m5 = copy.deepcopy(meta)
    m5["observable_params"]["cell_m"] = 30.0
    fp_d = sfcfg.build_stage1(ss, meta=m5)
    check("observable_params も warn 側",
          fp_d.digest == fp_a.digest and fp_d.warn_digest != fp_a.warn_digest)

    # baseline。設計「変化したら新ベースライン区間の開始として台帳に区切りを入れる」。
    check("per-area SF が areas から取れる",
          sfcfg.applied_per_area_sf(meta["environment"])
          == {"2017674": 1.0, "2017675": 0.993876913529})
    check("areas が無ければ None", sfcfg.applied_per_area_sf({}) is None)
    b1 = sfcfg.baseline_materials(0.9959749935162547, {"2017675": 0.993876913529})
    b2 = sfcfg.baseline_materials(0.9970000000000000, {"2017675": 0.993876913529})
    check("適用中グローバル SF が変われば baseline digest が動く",
          sfcfg.digest(b1) != sfcfg.digest(b2))
    check("スナップショットを取っていなければ baseline digest は None",
          sfcfg.ConfigFingerprint(fatal={}, baseline=sfcfg.baseline_materials()
                                  ).baseline_digest is None)
    check("per-area だけ取れているときは適用中グローバル SF が不明な旨の warn",
          any(i.code == "applied_global_sf_unknown" for i in fp_a.issues),
          str([i.code for i in fp_a.issues]))
    check("スナップショットが 1 つも無ければ baseline_unknown",
          any(i.code == "baseline_unknown"
              for i in sfcfg.build_stage1(ss).issues))

    # vehicle_velocity_converter.param.yaml の読み取り (`--apply` と同じキー)。
    vp = tmp / "vehicle_velocity_converter.param.yaml"
    vp.write_text("/**:\n  ros__parameters:\n    speed_scale_factor: 0.99597499\n"
                  "    frame_id: base_link\n", encoding="utf-8")
    check("適用中グローバル SF を yaml から読める",
          abs(sfcfg.read_applied_global_sf(vp) - 0.99597499) < 1e-15)
    vp2 = tmp / "no_key.param.yaml"
    vp2.write_text("/**:\n  ros__parameters:\n    frame_id: base_link\n",
                   encoding="utf-8")
    try:
        sfcfg.read_applied_global_sf(vp2)
        ok = False
    except sfcfg.ConfigError:
        ok = True
    check("キーが無ければ例外 (黙って None を返さない)", ok)


# ---------------------------------------------------------------------------
# 4. 往復 (as_dict -> from_payload)
# ---------------------------------------------------------------------------
def test_roundtrip(tmp: Path) -> None:
    print("\n[4] as_dict -> from_payload の往復")
    ss = ta.synth_sectionset()
    node_yaml = _write_node_yaml(tmp)
    env_yaml = _write_env_yaml(tmp)
    meta = {"sections_yaml_sha256": ss.file_sha256,
            "topic_presence": {"pose": True},
            "observed_gates": {"min_speed": 6.0}}
    fp = sfcfg.build_stage1(ss, meta=meta, node_param=node_yaml, env_param=env_yaml)
    block = fp.as_dict()
    back = sfcfg.from_payload(block)

    # ★これが実装中に踏んだバグの回帰テスト: `as_dict()` が WARN_KEYS に無いキーを
    #   落としていて、Stage 1 の warn_fingerprint を Stage 2 が再現できなかった。
    check("fatal digest が往復する", back.digest == fp.digest)
    check("warn digest が往復する", back.warn_digest == fp.warn_digest,
          f"{back.warn_digest} != {fp.warn_digest}")
    check("baseline digest が往復する", back.baseline_digest == fp.baseline_digest)
    check("issue も往復する", len(back.issues) == len(fp.issues))
    check("ブロックの digest 欄と材料が整合している",
          sfcfg.verify_payload(block) == [])
    check("json を経由しても往復する",
          sfcfg.from_payload(json.loads(json.dumps(block, ensure_ascii=False))).digest
          == fp.digest)
    check("as_dict が NaN / Infinity を出さない",
          "NaN" not in json.dumps(block, allow_nan=False))

    # 知らないキーを落とさない (往復が崩れる原因そのもの)。
    fp_x = sfcfg.ConfigFingerprint(fatal=dict(fp.fatal),
                                   warn={**fp.warn, "future_key": 42})
    check("WARN_KEYS に無いキーも as_dict に残る",
          fp_x.as_dict()["warn"].get("future_key") == 42)
    check("そのキーも digest に効く",
          sfcfg.from_payload(fp_x.as_dict()).warn_digest == fp_x.warn_digest)

    # 手編集の検出。
    bad = copy.deepcopy(block)
    bad["fatal"]["aggregation"]["min_speed"] = 3.0
    iss = sfcfg.verify_payload(bad)
    check("材料を手で書き換えたら digest 不整合として fatal",
          len(iss) == 1 and iss[0].code == "config_digest_mismatch"
          and iss[0].severity == sfcfg.FATAL, str(iss))
    check("from_payload は壊れたブロックに None を返す",
          sfcfg.from_payload({}) is None and sfcfg.from_payload(None) is None)


# ---------------------------------------------------------------------------
# 5. 実機 yaml との突合
# ---------------------------------------------------------------------------
def _write_node_yaml(tmp: Path, **over) -> Path:
    """`speed_scale_estimator.yaml` の最小形 (実ファイルと同じ値)。"""
    p = tmp / f"speed_scale_estimator{over.pop('_tag', '')}.yaml"
    vals = {"max_pose_lag": 0.5, "max_stamp_lag": 0.2, "max_angular_velocity": 0.0105,
            "max_speed": 17.0, "min_speed": 6.0,
            "max_ndt_longitudinal_correction": 0.15,
            "max_ndt_lateral_correction": 0.25,
            "enable_ndt_stability_check": True,
            "enable_degenerate_environment_check": True,
            "allowed_environment_ids": [0]}
    vals.update(over)
    body = "".join(f"    {k}: {json.dumps(v)}\n" for k, v in vals.items())
    p.write_text("/**:\n  ros__parameters:\n" + body, encoding="utf-8")
    return p


def _write_env_yaml(tmp: Path, **over) -> Path:
    """`environment_adaptor.param.yaml` の最小形。"""
    p = tmp / f"environment_adaptor{over.pop('_tag', '')}.param.yaml"
    sub = over.pop("subtypes", {"uniform_road": 1, "feature_poor_road": 2})
    lines = ["/**:", "  ros__parameters:",
             f"    default_environment_id: {over.get('default_environment_id', 0)}",
             "    default_longitudinal_scale_factor: 1.0",
             "    map_longitudinal_scale_factor_attribute: longitudinal_scale_factor"]
    for name, eid in sub.items():
        lines += [f"    area_subtype_{name}:", f"      environment_id: {eid}"]
    p.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return p


def test_verify(tmp: Path) -> None:
    print("\n[5] 実機 yaml との突合")
    ss = ta.synth_sectionset()
    ss.doc["meta"]["environment"] = {
        "source": "lanelet2", "area_type": "degenerate_area",
        "default_environment_id": 0,
        "subtype_to_environment_id": {"uniform_road": 1, "feature_poor_road": 2},
        "allowed_environment_ids": [0]}

    # --- 地図 -----------------------------------------------------------
    codes = [i.code for i in sfcfg.verify_map(ss, "0" * 64)]
    check("実地図の hash が一致すれば issue 無し", codes == [], str(codes))
    iss = sfcfg.verify_map(ss, "9" * 64)
    check("実地図の hash が違えば fatal",
          [i.code for i in iss] == ["map_sha256_mismatch"]
          and iss[0].severity == sfcfg.FATAL)
    check("突合していなければ warn",
          [i.code for i in sfcfg.verify_map(ss, None)] == ["map_not_verified"])
    ss_nomap = ta.synth_sectionset()
    ss_nomap.doc["meta"].pop("map_sha256")
    iss = sfcfg.verify_map(ss_nomap, "0" * 64)
    check("sections.yaml に map_sha256 が無ければ fatal "
          "(地図の差し替えに永久に気づけない穴)",
          [i.code for i in iss] == ["map_sha256_missing"]
          and iss[0].severity == sfcfg.FATAL)

    # --- environment_adaptor.param.yaml (設計の表で fatal) -------------
    _, iss = sfcfg.verify_env_param(ss, _write_env_yaml(tmp))
    check("subtype -> env_id が一致すれば issue 無し", iss == [], str(iss))
    rec, iss = sfcfg.verify_env_param(
        tmp and ss, _write_env_yaml(tmp, _tag="_bad",
                                    subtypes={"uniform_road": 5}))
    check("subtype -> env_id が食い違えば fatal",
          [i.code for i in iss] == ["env_param_mismatch"]
          and iss[0].severity == sfcfg.FATAL, str(iss))
    check("実機側の env パラメータが warn 材料として残る",
          rec is not None and rec["subtype_to_environment_id"] == {"uniform_road": 5})
    _, iss = sfcfg.verify_env_param(ss, tmp / "absent.yaml")
    check("yaml が無ければ warn (突合していない旨)",
          [i.code for i in iss] == ["env_param_absent"])

    # --- speed_scale_estimator.yaml -------------------------------------
    observed = {"max_pose_lag": 0.5, "max_angular_velocity": 0.011, "min_speed": 6.0,
                "max_ndt_longitudinal_correction": 0.15,
                "max_ndt_lateral_correction": 0.25,
                "max_speed": None, "max_stamp_lag": None}
    rec, iss = sfcfg.verify_node_param(ss, _write_node_yaml(tmp),
                                       observed_gates=observed)
    codes = sorted({i.code for i in iss})
    # ★丸めの吸収: yaml 0.0105 / 実測 0.011。素の != だと毎回誤報する。
    check("0.0105 vs 0.011 の丸めで gate_mismatch を出さない",
          "gate_mismatch" not in codes, str(codes))
    check("未観測ゲートが warn として名指しされる (実装 #5 残件 1)",
          codes == ["gates_unobserved"], str(codes))
    check("その一覧が max_speed / max_stamp_lag",
          all(k in [i.message for i in iss][0] for k in ("max_speed", "max_stamp_lag")))
    check("ノードのゲート値が warn 材料として残る",
          rec["node_gate_params"]["max_angular_velocity"] == 0.0105)
    check("突合の結果は材料に入れない (issue 側だけ。同じ事実を 2 箇所に出さない)",
          "gate_compare" not in rec and "path" not in rec)

    _, iss = sfcfg.verify_node_param(
        ss, _write_node_yaml(tmp, _tag="_gate", min_speed=8.0),
        observed_gates=observed)
    check("ゲート閾値が本当に違えば warn (fatal ではない — 観測量はゲートに依らない)",
          any(i.code == "gate_mismatch" and i.severity == sfcfg.WARN for i in iss),
          str([i.code for i in iss]))

    _, iss = sfcfg.verify_node_param(
        ss, _write_node_yaml(tmp, _tag="_env", allowed_environment_ids=[0, 1]),
        observed_gates=observed)
    check("allowed_environment_ids が実機と違えば fatal "
          "(env_all_zero ゲートの定義そのもの)",
          any(i.code == "allowed_env_ids_mismatch" and i.severity == sfcfg.FATAL
              for i in iss), str([i.code for i in iss]))

    _, iss = sfcfg.verify_node_param(
        ss, _write_node_yaml(tmp, _tag="_flag", enable_ndt_stability_check=False),
        observed_gates=observed,
        flags_implied={"enable_ndt_stability_check": True})
    check("フラグが bag から読めた値と食い違えば warn",
          any(i.code == "node_flag_mismatch" for i in iss))
    _, iss = sfcfg.verify_node_param(
        ss, _write_node_yaml(tmp, _tag="_flag2", enable_ndt_stability_check=False),
        observed_gates=observed,
        flags_implied={"enable_ndt_stability_check": None})
    check("flags_implied が None (不明) なら黙る (False と断定しない。実装 #5 の 4)",
          not any(i.code == "node_flag_mismatch" for i in iss))

    _, iss = sfcfg.verify_node_param(ss, _write_node_yaml(tmp), observed_gates=None)
    check("debug_info が無ければ突合できない旨の warn",
          any(i.code == "gates_unobservable" for i in iss))

    # --- meta.aggregation が無い sections.yaml ---------------------------
    ss_noagg = ta.synth_sectionset()
    ss_noagg.doc["meta"].pop("aggregation")
    check("meta.aggregation が無ければ warn (凍結条件が yaml に残っていない)",
          any(i.code == "aggregation_absent"
              for i in sfcfg.build_stage1(ss_noagg).issues))


# ---------------------------------------------------------------------------
# 6. Stage 1 / Stage 2 の一致と食い違いの区分
# ---------------------------------------------------------------------------
def test_stages(tmp: Path) -> None:
    print("\n[6] Stage 1 / Stage 2 の digest の一致と食い違いの区分")
    ss = ta.synth_sectionset()
    rows = ta.synth_rows(ss)
    p = ta.write_passes(tmp, rows, "stages")
    meta = ta.synth_meta(rows, ss, p)

    fp1 = sfcfg.build_stage1(ss, meta=meta)
    meta["config_fingerprint"] = fp1.digest
    meta["config"] = fp1.as_dict()

    # ★ここが fingerprint をグループ分けの鍵にできる前提。
    fp2 = sfcfg.build_stage2(ss, meta=meta)
    check("Stage 1 と Stage 2 の fatal digest が一致する",
          fp1.digest == fp2.digest, f"{fp1.short} != {fp2.short}")
    check("warn / baseline は Stage 1 の記録を引き継ぐ",
          fp2.warn_digest == fp1.warn_digest
          and fp2.baseline_digest == fp1.baseline_digest)
    check("Stage 2 は fatal issue 無し", fp2.ok, str([str(i) for i in fp2.issues]))
    # Stage 3 が読むのは run.json だけなので、Stage 1 の issue が消えてはいけない。
    check("Stage 1 の warn issue が Stage 2 に引き継がれる",
          {i.code for i in fp1.issues} <= {i.code for i in fp2.issues},
          str([i.code for i in fp2.issues]))
    check("引き継いだ issue は出所が分かる",
          all(i.message.startswith("(Stage 1) ") for i in fp2.issues
              if i.code in {j.code for j in fp1.issues}))
    node_yaml = _write_node_yaml(tmp, _tag="_s2", allowed_environment_ids=[0, 1])
    fp1b = sfcfg.build_stage1(ss, meta=meta, node_param=node_yaml)
    meta_b = copy.deepcopy(meta)
    meta_b["config"] = fp1b.as_dict()
    fp2b = sfcfg.build_stage2(ss, meta=meta_b)
    check("Stage 1 でしか分からない fatal が Stage 2 でも fatal のまま",
          not fp2b.ok
          and any(i.code == "allowed_env_ids_mismatch" for i in fp2b.fatal_issues),
          str([str(i) for i in fp2b.fatal_issues]))

    # meta.json 無し = warn 材料が無い。fatal digest は動かない。
    fp2n = sfcfg.build_stage2(ss, meta=None)
    check("--no-meta でも fatal digest は同じ", fp2n.digest == fp1.digest)
    check("--no-meta では warn digest が None", fp2n.warn_digest is None)
    check("--no-meta は warn issue として残る",
          {"meta_json_absent", "config_warn_unknown"}
          <= {i.code for i in fp2n.issues})

    # --- pose_source の引き継ぎ (実装 #13) ------------------------------
    # `pose_source` は **fatal なのに Stage 2 が再計算できない唯一の材料**
    # (bag を読まないと分からない)。Stage 1 の fatal バケツから引き継ぐ。
    meta_raw = copy.deepcopy(meta)
    fp1r = sfcfg.build_stage1(ss, meta=meta_raw,
                              pose_source=sfcfg.POSE_SOURCE_VEHICLE_RAW)
    meta_raw["config_fingerprint"] = fp1r.digest
    meta_raw["config"] = fp1r.as_dict()
    check("生 bag の Stage 1 は replay と digest が割れる", fp1r.digest != fp1.digest)
    fp2r = sfcfg.build_stage2(ss, meta=meta_raw)
    check("Stage 2 は pose_source を Stage 1 から引き継ぐ (digest が一致)",
          fp2r.digest == fp1r.digest, f"{fp2r.short} != {fp1r.short}")
    check("引き継いだので stage1_config_diff は出ない",
          not any(i.code == "stage1_config_diff" for i in fp2r.issues),
          str([str(i) for i in fp2r.issues]))
    check("生 bag の fatal 材料に pose_source が載る",
          fp2r.fatal.get("pose_source") == sfcfg.POSE_SOURCE_VEHICLE_RAW)
    # `--no-meta` では引き継げない。黙って replay 側の digest に化けると
    # 「生 bag の走行が replay の母集団に混ざる」ので、warn issue を必ず残す。
    check("--no-meta では pose_source を引き継げない旨の warn が出る",
          any(i.code == "pose_source_unknown" for i in fp2n.issues),
          str([i.code for i in fp2n.issues]))
    check("そのとき digest は replay 側に化ける (警告が効いている証拠)",
          sfcfg.build_stage2(ss, meta=None).digest == fp1.digest != fp1r.digest)

    # --- 食い違いの区分 (実装 #6 残件 3 の「#7 で fatal に上げる」) -----
    p_gate = sfsec.AggregationParams.from_meta(ss.meta, min_speed=8.0)
    fpg = sfcfg.build_stage2(ss, p_gate, meta=meta)
    check("P2 の閾値の上書きは warn (judge し直しは正当な操作)",
          [i.code for i in fpg.issues if i.severity == sfcfg.FATAL] == []
          and any(i.code == "stage1_gate_diff" for i in fpg.issues),
          str([str(i) for i in fpg.issues]))
    check("ただし digest は動く (別条件で出た数字として台帳に載る)",
          fpg.digest != fp1.digest)

    p_win = sfsec.AggregationParams.from_meta(ss.meta, boundary_eps_m=5.0)
    fpw = sfcfg.build_stage2(ss, p_win, meta=meta)
    check("窓の定義の食い違いは fatal (観測量が凍結条件で作られていない)",
          any(i.code == "stage1_window_diff" and i.severity == sfcfg.FATAL
              for i in fpw.issues), str([str(i) for i in fpw.issues]))
    check("そのとき ok が偽", not fpw.ok)

    ss_other = ta.synth_sectionset()
    ss_other.doc["meta"]["map_sha256"] = "2" * 64
    fpo = sfcfg.build_stage2(ss_other, meta=meta)
    check("別の地図で作られた passes.csv は fatal",
          any(i.code == "stage1_config_diff" and i.severity == sfcfg.FATAL
              for i in fpo.issues), str([str(i) for i in fpo.issues]))

    # 実装 #7 より前の meta.json (config ブロックが無い)。
    old_meta = copy.deepcopy(meta)
    old_meta.pop("config"); old_meta.pop("config_fingerprint")
    old_meta["sections_geometry_sha256"] = ss.geometry_sha256
    fpc = sfcfg.build_stage2(ss, meta=old_meta)
    check("config ブロックが無い meta.json でも落ちない (warn として残る)",
          fpc.ok and any(i.code == "config_block_absent" for i in fpc.issues))
    old_meta["sections_geometry_sha256"] = "3" * 64
    check("その場合も幾何の食い違いは fatal で拾う",
          not sfcfg.build_stage2(ss, meta=old_meta).ok)


# ---------------------------------------------------------------------------
# 7. グループ分け (Stage 3 の入口)
# ---------------------------------------------------------------------------
def test_groups(tmp: Path) -> None:
    print("\n[7] グループ分け")
    ss = ta.synth_sectionset()
    rows = ta.synth_rows(ss)
    p = ta.write_passes(tmp, rows, "grpA")
    meta = ta.synth_meta(rows, ss, p)
    fp1 = sfcfg.build_stage1(ss, meta=meta)
    meta["config"] = fp1.as_dict()
    meta["config_fingerprint"] = fp1.digest

    p_passes = p
    a = sfagg2.aggregate_run(sfagg2.load_passes(p), ss, meta=meta)
    b = copy.deepcopy(a); b["run_id"] = "grpB"
    check("同じ構成の 2 走行は 1 グループ",
          len(sfcfg.group_runs([a, b])) == 1 and not sfcfg.mixed_config([a, b]))

    ss_c = ta.synth_sectionset()
    ss_c.doc["meta"]["map_sha256"] = "5" * 64
    c = sfagg2.aggregate_run(sfagg2.load_passes(p), ss_c, meta=None)
    c["run_id"] = "grpC"
    check("地図が違う走行は別グループ",
          len(sfcfg.group_runs([a, c])) == 2 and sfcfg.mixed_config([a, c]))
    lines = sfcfg.explain_groups([a, c])
    check("割れた理由を名指しする",
          any("map_sha256" in x for x in lines), str(lines))

    # estimator は fingerprint に入れていない (Stage 1 は 4 列とも計算するので、
    # 入れると Stage 1 / Stage 2 の digest が原理的に一致しなくなる)。
    # **Phase A で観測量を差し替えても、この設計は維持した** —— fingerprint を割る役は
    # `delta_ms` が担う。ここが通り続けることがその設計判断の担保。
    for est in sfagg2.ESTIMATORS:
        d = sfagg2.aggregate_run(sfagg2.load_passes(p), ss, meta=meta, estimator=est)
        check(f"estimator={est} でも fingerprint は動かない",
              d["config_fingerprint"] == a["config_fingerprint"])
        check(f"代わりに run.json の estimator 列で区別する ({est})",
              d["estimator"] == est)
    check("既定の estimator は Phase A の主の観測量",
          a["estimator"] == sfagg2.DEFAULT_ESTIMATOR == "regress_arc", a["estimator"])

    check("fingerprint_of は config ブロックからも復元する",
          sfcfg.fingerprint_of({"config": fp1.as_dict()}) == fp1.digest)
    check("材料が無い run.json は (unknown) グループ",
          all(k == sfcfg.GroupKey("(unknown)", "(unknown)", sfcfg.NA, sfcfg.NA)
              for k in sfcfg.group_runs([{"run_id": "x"}])),
          str(list(sfcfg.group_runs([{"run_id": "x"}]))))

    # **estimator もグループ分けの鍵に入る**（`config.group_key` の注記）。
    # `estimator` は意図的に fingerprint の材料に入れていないので、digest だけで
    # 束ねると観測量の違う x̂_run が黙って一緒に平均される。
    e = sfagg2.aggregate_run(sfagg2.load_passes(p_passes), ss, meta=meta, estimator="arc")
    e["run_id"] = "grpE"
    f = sfagg2.aggregate_run(sfagg2.load_passes(p_passes), ss, meta=meta,
                             estimator="regress_arc")
    f["run_id"] = "grpF"
    check("digest は同じ (estimator は fingerprint を動かさない)",
          e["config_fingerprint"] == f["config_fingerprint"])
    check("**estimator が違えば別グループ**",
          len(sfcfg.group_runs([e, f])) == 2 and sfcfg.mixed_config([e, f]),
          str(list(sfcfg.group_runs([e, f]))))
    # 2026-10-14 に鍵は 4 要素になった（地図ダイジェストと測定エポック）。
    # **注入が無ければ後ろ 2 要素は NA** で、分かれ方は 2 要素時代と一致する。
    k = sfcfg.group_key(e)
    check("鍵は (digest, estimator, pcd_digest, epoch_id) の組",
          (k.fingerprint, k.estimator) == (e["config_fingerprint"], "arc")
          and (k.pcd_digest, k.epoch_id) == (sfcfg.NA, sfcfg.NA), str(tuple(k)))
    check("旧形式 (2 要素) の文字列も読める",
          sfcfg.as_group_key(f"{e['config_fingerprint']}@arc") == k
          and sfcfg.same_group_key(f"{e['config_fingerprint']}@arc", k))
    check("知らない軸は比較しない（旧ベースラインを弾かない）",
          sfcfg.same_group_key(f"{e['config_fingerprint']}@arc",
                               sfcfg.GroupKey(e["config_fingerprint"], "arc", "abc", "E2")))
    check("両方が値を持つ軸で食い違えば別群",
          not sfcfg.same_group_key(sfcfg.GroupKey("d", "arc", "abc", "E1"),
                                   sfcfg.GroupKey("d", "arc", "abc", "E2")))
    lines = sfcfg.explain_groups([e, f])
    check("推定量だけで割れたときは estimator を名指しする",
          any("estimator" in x for x in lines), str(lines))
    check("同じ estimator なら 1 グループのまま",
          len(sfcfg.group_runs([e, dict(e, run_id="grpE2")])) == 1)


# ---------------------------------------------------------------------------
# 8. CLI と終了コード
# ---------------------------------------------------------------------------
def test_cli(tmp: Path) -> None:
    print("\n[8] CLI と終了コード")
    d = tmp / "cli"
    d.mkdir(exist_ok=True)
    ss = ta.synth_sectionset()
    sec_yaml = d / "sections.yaml"
    ta._dump_sections_yaml(sec_yaml, ss)
    ss_file = sfsec.load_sections(sec_yaml)

    rows = ta.synth_rows(ss_file, run_id="cliA")
    p = ta.write_passes(d, rows, "cliA")
    meta = ta.synth_meta(rows, ss_file, p)
    fp1 = sfcfg.build_stage1(ss_file, meta=meta)
    meta["config"] = fp1.as_dict()
    meta["config_fingerprint"] = fp1.digest
    (d / "cliA.meta.json").write_text(json.dumps(meta, ensure_ascii=False),
                                      encoding="utf-8")

    base = [sys.executable, "sf_aggregate_run.py", "--sections", str(sec_yaml),
            "-o", str(d), "-q"]
    r = subprocess.run(base + ["--passes", str(p)], capture_output=True, text=True,
                       cwd=Path(__file__).parent)
    check("素の走行は exit 0", r.returncode == 0, r.stderr[-300:])
    check("構成が標準出力に出る", "config_fingerprint" in r.stdout)
    run_json = json.loads((d / "cliA.run.json").read_text(encoding="utf-8"))
    check("run.json の config_fingerprint が Stage 1 と一致する",
          run_json["config_fingerprint"] == fp1.digest)

    # 窓の定義を Stage 2 側で動かす = fatal → exit 2。
    r = subprocess.run(base + ["--passes", str(p), "--min-speed", "8"],
                       capture_output=True, text=True, cwd=Path(__file__).parent)
    check("P2 の閾値の上書きだけなら exit 0 のまま (warn)", r.returncode == 0,
          r.stderr[-300:])

    # 別の地図の sections.yaml で集計する = fatal → exit 2。
    ss_bad = ta.synth_sectionset()
    ss_bad.doc["meta"]["map_sha256"] = "7" * 64
    bad_yaml = d / "sections_othermap.yaml"
    ta._dump_sections_yaml(bad_yaml, ss_bad)
    Path(bad_yaml).write_text(
        Path(bad_yaml).read_text(encoding="utf-8").replace("0" * 64, "7" * 64),
        encoding="utf-8")
    bad = [sys.executable, "sf_aggregate_run.py", "--sections", str(bad_yaml),
           "-o", str(d), "-q", "--passes", str(p)]
    r = subprocess.run(bad, capture_output=True, text=True, cwd=Path(__file__).parent)
    check("構成が食い違えば exit 2", r.returncode == 2, str(r.returncode))
    check("理由が stderr に名指しで出る", "stage1_config_diff" in r.stderr,
          r.stderr[-300:])
    r = subprocess.run(bad + ["--allow-mixed-config"], capture_output=True, text=True,
                       cwd=Path(__file__).parent)
    check("--allow-mixed-config なら続く", r.returncode == 0, r.stderr[-300:])
    rj = json.loads((d / "cliA.run.json").read_text(encoding="utf-8"))
    check("その事実は run.json の config.issues に残る",
          any(i["code"] == "stage1_config_diff" and i["severity"] == "fatal"
              for i in rj["config"]["issues"]))
    check("ok が偽のまま記録される", rj["config"]["ok"] is False)

    # sfagg/config.py の CLI。
    r = subprocess.run([sys.executable, "sfagg/config.py", "--sections", str(sec_yaml)],
                       capture_output=True, text=True, cwd=Path(__file__).parent)
    check("config.py --sections が動く",
          r.returncode == 0 and "config_fingerprint" in r.stdout, r.stderr[-300:])
    r = subprocess.run([sys.executable, "sfagg/config.py", "--run-json",
                        str(d / "cliA.run.json")],
                       capture_output=True, text=True, cwd=Path(__file__).parent)
    check("config.py --run-json が動く",
          "グループ 1 個" in r.stdout, r.stdout[-300:] + r.stderr[-300:])

    # Stage 2/3 の層に ROS が入らないこと (この層の約束)。
    r = subprocess.run(
        [sys.executable, "-c",
         "import sys; sys.path.insert(0, '.');\n"
         "from sfagg import config;\n"
         "bad = [m for m in sys.modules if m.split('.')[0] in "
         "('rclpy', 'rosbag2_py', 'rosidl_runtime_py')];\n"
         "print('LOADED', bad); sys.exit(1 if bad else 0)"],
        capture_output=True, text=True, cwd=Path(__file__).parent)
    check("sfagg.config を import しても ROS が入らない",
          r.returncode == 0, r.stdout[-200:])


# ---------------------------------------------------------------------------
def main() -> int:
    tmp = Path(tempfile.mkdtemp(prefix="sfagg_config_"))
    try:
        test_canonical()
        test_fatal_materials(tmp)
        test_warn_baseline(tmp)
        test_roundtrip(tmp)
        test_verify(tmp)
        test_stages(tmp)
        test_groups(tmp)
        test_cli(tmp)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全項目 OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
