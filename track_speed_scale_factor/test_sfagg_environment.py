#!/usr/bin/env python3
"""sfagg.environment の自己テスト。合成 osm を作って回す (ROS も実地図も実 bag も不要)。

実地図では踏めない経路をここで押さえる:
    - `area=yes` が無い degenerate_area way は polygonLayer に載らない -> 判定に効かない
    - `boost::geometry::within` は開集合。境界上・頂点上は「内側ではない」
    - 凹多角形 / 巻き方向 (CW・CCW) / リングを明示的に閉じているか否か
    - 領域が重なるときの先勝ちと `overlapping_area_ids()` の検出
    - subtype マップ・longitudinal_scale_factor タグの取り扱い (未知・不正値)
    - EnvParam の param.yaml / sections.yaml 往復と diff()
    - verify_against_topic() が不一致をちゃんと落とす (V5b の検出力そのもの)

実地図・実 bag での V5b (48,300 サンプル 100% 一致) は
    python3 -m sfagg.environment <map.osm> --verify run1=<bag> --verify run2=<bag>

    python3 test_sfagg_environment.py
"""

from __future__ import annotations

import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import bagio, environment as env  # noqa: E402

_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


# ---------------------------------------------------------------------------
# 合成 osm
# ---------------------------------------------------------------------------
def osm(path: Path, ways: list[dict], map_version: str = "1") -> Path:
    """ways = [{"id":.., "pts":[(x,y),..], "tags":{..}}] から osm を書く。"""
    lines = ['<?xml version="1.0" encoding="UTF-8"?>',
             '<osm generator="test">',
             f'  <MetaInfo format_version="1" map_version="{map_version}"/>']
    nid = 1000
    for w in ways:
        w["refs"] = []
        for x, y in w["pts"]:
            nid += 1
            lines += [f'  <node id="{nid}" lat="0.0" lon="0.0">',
                      f'    <tag k="local_x" v="{x}"/>',
                      f'    <tag k="local_y" v="{y}"/>',
                      '    <tag k="ele" v="0.0"/>',
                      '  </node>']
            w["refs"].append(nid)
    for w in ways:
        lines.append(f'  <way id="{w["id"]}">')
        lines += [f'    <nd ref="{r}"/>' for r in w["refs"]]
        lines += [f'    <tag k="{k}" v="{v}"/>' for k, v in w["tags"].items()]
        lines.append('  </way>')
    lines.append('</osm>')
    path.write_text("\n".join(lines), encoding="utf-8")
    return path


SQUARE = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0), (0.0, 0.0)]
# 凹型 (L 字)。(7.5, 7.5) は bbox の内側だが多角形の外側。
CONCAVE = [(0.0, 0.0), (10.0, 0.0), (10.0, 5.0), (5.0, 5.0), (5.0, 10.0),
           (0.0, 10.0), (0.0, 0.0)]

TAGS_AREA = {"area": "yes", "type": "degenerate_area", "subtype": "uniform_road"}


def main() -> int:
    tmp = Path(tempfile.mkdtemp(prefix="sfagg_env_test_"))
    try:
        print("1. 基本: 正方形 1 枚")
        m = env.load_environment_map(osm(tmp / "a.osm", [
            dict(id=1, pts=SQUARE, tags=dict(TAGS_AREA, longitudinal_scale_factor="0.99")),
        ]))
        check("1 領域", len(m) == 1)
        a = m.areas[0]
        check("subtype -> environment_id=1", a.environment_id == 1)
        check("lsf をタグから読む", a.longitudinal_scale_factor == 0.99
              and a.has_scale_factor_attribute)
        check("頂点数は閉じる重複を除く", a.n_vertices == 4, str(a.n_vertices))
        check("面積", np.isclose(a.area_m2, 100.0))
        check("map_version", m.map_version == "1")
        check("sha256 が 64 桁", len(m.map_sha256) == 64)
        check("内側", m.classify_point(5.0, 5.0) == 1)
        check("外側", m.classify_point(-1.0, 5.0) == 0)
        check("外側の lsf は既定", m.scale_factor([20.0], [20.0])[0] == 1.0)
        check("内側の lsf", m.scale_factor([5.0], [5.0])[0] == 0.99)

        print("2. within は開集合 (境界・頂点は内側でない)")
        check("辺上", m.classify_point(0.0, 5.0) == 0)
        check("上の辺上", m.classify_point(5.0, 10.0) == 0)
        check("頂点上", m.classify_point(0.0, 0.0) == 0)
        check("境界のすぐ内側", m.classify_point(1e-9, 5.0) == 1)
        check("境界のすぐ外側", m.classify_point(-1e-9, 5.0) == 0)

        print("3. 凹多角形・巻き方向・リングの閉じ方")
        m2 = env.load_environment_map(osm(tmp / "b.osm", [
            dict(id=1, pts=CONCAVE, tags=TAGS_AREA),                    # CCW・明示的に閉
            dict(id=2, pts=[(p[0] + 100, p[1]) for p in SQUARE[:-1]][::-1],
                 tags=TAGS_AREA),                                       # CW・閉じていない
        ]))
        check("凹の窪みは外側", m2.classify_point(7.5, 7.5) == 0)
        check("凹の本体は内側", m2.classify_point(2.5, 7.5) == 1)
        check("凹の下側も内側", m2.classify_point(7.5, 2.5) == 1)
        check("閉じていない way も閉リングにする", len(m2.areas[1].ring) == 5)
        check("巻き方向 CW でも内側判定", m2.classify_point(105.0, 5.0) == 1)

        print("4. polygonLayer に載る条件と subtype マップ")
        m3 = env.load_environment_map(osm(tmp / "c.osm", [
            dict(id=1, pts=SQUARE, tags={"type": "degenerate_area",
                                         "subtype": "uniform_road"}),        # area 無し
            dict(id=2, pts=[(p[0] + 100, p[1]) for p in SQUARE],
                 tags={"area": "yes", "type": "lane_polygon"}),               # 別 type
            dict(id=3, pts=[(p[0] + 200, p[1]) for p in SQUARE],
                 tags=dict(TAGS_AREA, subtype="feature_poor_road")),
            dict(id=4, pts=[(p[0] + 300, p[1]) for p in SQUARE],
                 tags=dict(TAGS_AREA, subtype="unheard_of")),
            dict(id=5, pts=[(p[0] + 400, p[1]) for p in SQUARE],
                 tags=dict(TAGS_AREA, longitudinal_scale_factor="not-a-number")),
        ]))
        check("area=yes の無い way を除外", "1" not in [a.way_id for a in m3.areas])
        check("別 type を除外", "2" not in [a.way_id for a in m3.areas])
        check("残る 3 領域", len(m3) == 3, str([a.way_id for a in m3.areas]))
        check("feature_poor_road -> 2", m3.classify_point(205.0, 5.0) == 2)
        check("未知 subtype -> 既定 id", m3.classify_point(305.0, 5.0) == 0)
        check("不正な lsf は既定値", m3.classify_point(405.0, 5.0) == 1
              and m3.scale_factor([405.0], [5.0])[0] == 1.0)
        check("除外・警告が warnings に載る", len(m3.warnings) >= 3,
              f"{len(m3.warnings)} 件")

        print("5. 領域が重なるとき")
        m4 = env.load_environment_map(osm(tmp / "d.osm", [
            dict(id=1, pts=SQUARE, tags=TAGS_AREA),
            dict(id=2, pts=[(p[0] + 5, p[1] + 5) for p in SQUARE],
                 tags=dict(TAGS_AREA, subtype="feature_poor_road")),
        ]))
        check("先に載った領域が勝つ", m4.classify_point(7.0, 7.0) == 1)
        check("重なりを検出", m4.overlapping_area_ids([7.0], [7.0]) == [("1", "2")])
        check("重ならない点では検出しない", m4.overlapping_area_ids([2.0], [2.0]) == [])

        print("6. ベクトル化 (チャンク跨ぎ・空入力)")
        rng = np.random.default_rng(0)
        x = rng.uniform(-5.0, 15.0, 10000)
        y = rng.uniform(-5.0, 15.0, 10000)
        got = m.classify(x, y)
        want = np.array([m.classify_point(a, b) for a, b in zip(x[:300], y[:300])])
        check("チャンク跨ぎでも 1 点ずつと同じ", np.array_equal(got[:300], want))
        check("内側の割合 ~ 面積比", abs(got.mean() - 0.25) < 0.02, f"{got.mean():.4f}")
        check("空入力", m.classify([], []).shape == (0,))
        check("all_allowed: 全部外", m.all_allowed([-1.0, -2.0], [0.0, 0.0]))
        check("all_allowed: 1 点でも内側なら False", not m.all_allowed([-1.0, 5.0], [0.0, 5.0]))
        check("all_allowed: 空は False", not m.all_allowed([], []))

        print("7. degenerate_area が 1 つも無い地図")
        m5 = env.load_environment_map(osm(tmp / "e.osm", [
            dict(id=1, pts=SQUARE, tags={"area": "yes", "type": "hatched_road_markings"}),
        ]))
        check("0 領域", len(m5) == 0)
        got5 = m5.classify([5.0, 100.0], [5.0, 100.0])
        check("全部 default", np.array_equal(got5, np.array([0, 0], np.int32)))
        check("警告あり", any("1 つも無い" in w for w in m5.warnings))

        print("8. EnvParam の入出力")
        py = tmp / "environment_adaptor.param.yaml"
        py.write_text(
            "/**:\n"
            "  ros__parameters:\n"
            "    default_environment_id: 0\n"
            "    default_longitudinal_scale_factor: 1.0\n"
            "    map_longitudinal_scale_factor_attribute: longitudinal_scale_factor\n"
            "    area_subtype_uniform_road:\n"
            "      environment_id: 1\n"
            "    area_subtype_feature_poor_road:\n"
            "      environment_id: 2\n"
            "    environment_1_longitudinal_scale_factor: 1.0\n", encoding="utf-8")
        p = env.EnvParam.from_ros_param_yaml(py)
        check("param.yaml から subtype マップ",
              dict(p.subtype_to_environment_id)
              == {"uniform_road": 1, "feature_poor_road": 2})
        check("area_type は param.yaml に無いので既定",
              p.area_type == env.DEFAULT_AREA_TYPE)
        check("area_subtype_ 以外を拾わない",
              "environment_1_longitudinal_scale_factor" not in p.subtype_to_environment_id)

        meta = {"environment": p.as_meta()}
        check("as_meta -> from_sections_meta で往復",
              env.EnvParam.from_sections_meta(meta).as_meta() == p.as_meta())
        check("一致すれば diff は空", p.diff(env.EnvParam()) == [])
        drift = env.EnvParam(subtype_to_environment_id={"uniform_road": 9})
        check("食い違いを diff が拾う", len(p.diff(drift)) == 1, str(p.diff(drift)))
        check("allowed_environment_ids は既定で比較外",
              p.diff(env.EnvParam(allowed_environment_ids=(0, 1))) == [])
        check("ignore を外せば比較する",
              len(p.diff(env.EnvParam(allowed_environment_ids=(0, 1)), ignore=())) == 1)
        try:
            env.EnvParam.from_sections_meta({"environment": {"source": "topic"}})
            check("source が lanelet2 でなければ例外", False, "例外が出なかった")
        except env.EnvironmentError_:
            check("source が lanelet2 でなければ例外", True)

        print("9. subtype マップを差し替えると判定が変わる")
        m6 = env.load_environment_map(tmp / "a.osm",
                                      env.EnvParam(subtype_to_environment_id={}))
        check("マップに無ければ default id", m6.classify_point(5.0, 5.0) == 0)

        print("10. verify_against_topic (V5b の検出力)")
        # pose が正方形を横切り、env トピックが 0/1 を返す合成 bag。
        n = 20
        t0, dt = 1_000_000_000_000_000_000, 10**8
        xs = np.linspace(-5.0, 15.0, n)
        truth = m.classify(xs, np.full(n, 5.0))
        d = tmp / "run_env"
        d.mkdir()
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        import test_sfagg_bagio as tb

        def build(env_vals):
            tb.write_db3(d / "run_env_0.db3", {
                bagio.DEFAULT_TOPICS["pose"]: (
                    "geometry_msgs/msg/PoseStamped",
                    [(t0 + i * dt, tb.enc_pose(t0 + i * dt, float(xs[i]), 5.0))
                     for i in range(n)]),
                bagio.DEFAULT_TOPICS["environment_id"]: (
                    "autoware_internal_debug_msgs/msg/Int32Stamped",
                    [(t0 + i * dt, tb.enc_int32(t0 + i * dt, int(env_vals[i])))
                     for i in range(n)]),
            })
            return bagio.open_run(str(d / "run_env_0.db3")).load(
                keys=("pose", "environment_id"))

        r = env.verify_against_topic(m, build(truth))
        check("一致する bag は ok", r["ok"] and r["n_mismatch"] == 0, str(r["match_pct"]))
        check("比較件数", r["n_compared"] == n)
        check("内側も外側も出ている", set(r["recorded_hist"]) == {0, 1},
              str(r["recorded_hist"]))

        (d / "run_env_0.db3").unlink()
        wrong = truth.copy()
        wrong[len(wrong) // 2] ^= 1
        r2 = env.verify_against_topic(m, build(wrong))
        check("1 件の食い違いを落とす", not r2["ok"] and r2["n_mismatch"] == 1)
        check("不一致例に境界距離がつく",
              "dist_to_boundary_m" in r2["examples"][0])

        (d / "run_env_0.db3").unlink()
        tb.write_db3(d / "run_env_0.db3", {
            bagio.DEFAULT_TOPICS["pose"]: (
                "geometry_msgs/msg/PoseStamped",
                [(t0 + i * dt, tb.enc_pose(t0 + i * dt, float(xs[i]), 5.0))
                 for i in range(n)]),
        })
        r3 = env.verify_against_topic(m, bagio.open_run(str(d / "run_env_0.db3")).load(
            keys=("pose", "environment_id")))
        check("env トピックが無ければ V5b 不可を返す (例外にしない)",
              not r3["ok"] and "environment_id" in r3["reason"])

        print("11. describe() が fingerprint の材料をそろえる")
        dsc = m.describe()
        want_keys = {"source", "map_file", "map_version", "map_sha256", "frame",
                     "param", "n_areas", "areas"}
        check("キー", want_keys <= set(dsc))
        check("frame=local", dsc["frame"] == "local")
        check("領域ごとに ring_sha256", len(dsc["areas"][0]["ring_sha256"]) == 16)
        m7 = env.load_environment_map(osm(tmp / "f.osm", [
            dict(id=1, pts=[(x + 0.001, y) for x, y in SQUARE],
                 tags=dict(TAGS_AREA, longitudinal_scale_factor="0.99")),
        ]))
        check("頂点が動けば ring_sha256 も動く",
              m7.describe()["areas"][0]["ring_sha256"] != dsc["areas"][0]["ring_sha256"])

        print("12. 入力エラー")
        try:
            env.load_environment_map(tmp / "nope.osm")
            check("地図が無ければ例外", False, "例外が出なかった")
        except env.EnvironmentError_:
            check("地図が無ければ例外", True)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    print()
    if _FAILED:
        print(f"FAILED: {len(_FAILED)} 件 -> {_FAILED}")
        return 1
    print("all OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
