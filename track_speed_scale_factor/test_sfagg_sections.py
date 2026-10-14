#!/usr/bin/env python3
"""sfagg.sections の自己テスト。合成 sections.yaml と合成 pose 列で回す (ROS も実 bag も不要)。

実データでは踏めない / 踏んでも気づけない経路をここで押さえる:

    - 投影の符号 (進行方向に対して左が正)・折れ曲がり・長さ 0 セグメント
    - 窓の境界補間が s=eps / s=L-eps を **解析的に** 当てているか
      (等速直線なら t_entry / d_arc は手計算できる)
    - boundary_eps_m と clamp_trim_m が別物であること (V5: 実装忘れの検出器)
    - 欠けの橋渡し (0.3 s まで繋ぐ) と、それを超えたら通過が分かれること
    - **実装 #14**: 時間で塊を切る (max_block_gap_s)。インデックス差だけでは
      publish 欠測を跨いだ偽窓ができる
    - 区間を 2 回通ったときに find_passes が 2 本返すこと (passes.csv の pass_idx)
    - 重みが走行に依らず length で決まること (設計 §走行代表値)
    - geometry_sha256 が区間の並び順にも PYTHONHASHSEED にも依らないこと
      (実装 #1b 残件 1 の「決定性」はこのハッシュが前提)
    - AggregationParams の meta 往復と diff()
    - **実装 #0 の extract_pass と窓がビット一致すること** (V1 の実測値が動かない保証)

    python3 test_sfagg_sections.py
"""

from __future__ import annotations

import math
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import sections as sfsec  # noqa: E402

_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


# ---------------------------------------------------------------------------
# 合成の区間と走行
# ---------------------------------------------------------------------------
def straight_section(sid: str = "sf_001", length: float = 200.0, step: float = 5.0,
                     heading: float = 0.0) -> sfsec.Section:
    n = int(round(length / step)) + 1
    P = np.array([[step * i * math.cos(heading), step * i * math.sin(heading), 4.0]
                  for i in range(n)])
    return sfsec.Section(section_id=sid, lanelet_ids=["1", "2"], heading_rad=heading,
                         length_m=length, polyline=P, arc=sfsec.polyline_arc(P))


def straight_run(v: float = 10.0, hz: float = 10.0, t0_ns: int = 1_700_000_000_000_000_000,
                 x0: float = -30.0, x1: float = 230.0, lat: float = 0.0,
                 heading: float = 0.0):
    """等速直線の pose 列。x0 -> x1 を v [m/s] で進む。"""
    dt = 1.0 / hz
    n = int((x1 - x0) / (v * dt)) + 1
    s = x0 + v * dt * np.arange(n)
    xy = np.column_stack([s * math.cos(heading) - lat * math.sin(heading),
                          s * math.sin(heading) + lat * math.cos(heading)])
    t_ns = t0_ns + (np.arange(n) * (dt * 1e9)).astype(np.int64)
    return t_ns, xy


# ---------------------------------------------------------------------------
# 1. 投影
# ---------------------------------------------------------------------------
def test_projection() -> None:
    print("[1] project_to_polyline")
    sec = straight_section()
    xy = np.array([[50.0, 0.0], [50.0, 3.0], [50.0, -3.0], [-10.0, 0.0], [260.0, 4.0]])
    s, lat = sfsec.project_to_polyline(xy, sec.polyline)
    check("弧長がそのまま x に一致", np.allclose(s, [50, 50, 50, 0, 200]), f"{np.round(s, 6)}")
    check("符号は進行方向に対して左が正",
          lat[1] > 0 and lat[2] < 0 and abs(abs(lat[1]) - 3.0) < 1e-12,
          f"{np.round(lat, 6)}")
    check("ポリライン端の外側はクランプされる",
          abs(s[3] - 0.0) < 1e-12 and abs(s[4] - 200.0) < 1e-12)

    # 折れ曲がり: 頂点の外側にある点は、どちらのセグメントに投影しても同じ最近傍点になる
    P = np.array([[0.0, 0.0], [100.0, 0.0], [100.0, 100.0]])
    s2, lat2 = sfsec.project_to_polyline(np.array([[110.0, -10.0]]), P)
    check("折れ曲がりの外側で最近傍が頂点になる",
          abs(s2[0] - 100.0) < 1e-9, f"s={s2[0]:.6f}")

    # 長さ 0 のセグメント (重複頂点) があっても nan を出さない
    Pd = np.array([[0.0, 0.0], [50.0, 0.0], [50.0, 0.0], [100.0, 0.0]])
    s3, lat3 = sfsec.project_to_polyline(np.array([[25.0, 2.0], [75.0, -2.0]]), Pd)
    check("長さ 0 セグメントがあっても nan にならない",
          np.all(np.isfinite(s3)) and np.all(np.isfinite(lat3))
          and np.allclose(s3, [25.0, 75.0]), f"s={np.round(s3, 6)}")

    try:
        sfsec.project_to_polyline(np.array([[0.0, 0.0]]), np.array([[0.0, 0.0]]))
        check("頂点 1 個の polyline は例外", False)
    except sfsec.SectionError:
        check("頂点 1 個の polyline は例外", True)


# ---------------------------------------------------------------------------
# 2. 窓の境界補間
# ---------------------------------------------------------------------------
def test_window_boundary() -> None:
    print("\n[2] 窓の境界補間 (boundary: interpolated_at_s0_and_sL)")
    sec = straight_section(length=200.0)
    v, hz = 10.0, 10.0
    t_ns, xy = straight_run(v=v, hz=hz)
    p = sfsec.AggregationParams()          # boundary_eps_m 0.5 / clamp_trim_m 1.0
    w = sfsec.extract_pass(sec, t_ns, xy, p)

    check("通過が取れる", w.found, w.reason)
    check("s_entry / s_exit が eps と L-eps に一致",
          abs(w.s_entry - 0.5) < 1e-12 and abs(w.s_exit - 199.5) < 1e-12,
          f"{w.s_entry:.6f} .. {w.s_exit:.6f}")
    check("span が L - 2eps", abs(w.span_m - 199.0) < 1e-12, f"{w.span_m:.6f} m")
    check("coverage = 1.0", abs(w.coverage - 1.0) < 1e-12, f"{w.coverage:.9f}")
    # 等速なので通過時間は解析的に決まる: 199 m / 10 m/s = 19.9 s
    check("窓長が解析値と一致 (199 m / 10 m/s)",
          abs(w.duration_s - 19.9) < 1e-6, f"{w.duration_s:.9f} s")
    check("contiguous", w.contiguous)

    # 端の pose が s=0 / s=L に張り付く平坦域を跨いでも窓は eps で切れる
    w2 = sfsec.extract_pass(sec, *straight_run(x0=-0.2, x1=200.2), p)
    check("端の平坦域の内側から始まっても窓は eps 基準",
          w2.found and abs(w2.s_entry - 0.5) < 1e-12 and abs(w2.s_exit - 199.5) < 1e-12,
          f"{w2.s_entry:.4f} .. {w2.s_exit:.4f}")

    # eps を大きくすると窓が短くなる (実装 #0 が「窓は短くすべきでない」と書いた効果)
    w3 = sfsec.extract_pass(sec, t_ns, xy, sfsec.AggregationParams(boundary_eps_m=1.0))
    check("boundary_eps を 1.0 にすると窓が 1 m 短くなる",
          abs(w3.span_m - 198.0) < 1e-12, f"{w3.span_m:.6f} m")

    try:
        sfsec.extract_pass(sec, t_ns, xy, sfsec.AggregationParams(boundary_eps_m=150.0))
        check("eps が区間長より大きければ例外", False)
    except sfsec.SectionError:
        check("eps が区間長より大きければ例外", True)


# ---------------------------------------------------------------------------
# 3. クランプ試料の除去 (V5)
# ---------------------------------------------------------------------------
def test_clamp_trim() -> None:
    print("\n[3] クランプ試料の除去 (V5)")
    sec = straight_section(length=200.0)
    # 区間の手前 20 m を、横に 4 m ずれた隣接車線から合流してくる走行。
    # 合流部の pose は横方向ゲート (8 m) を通るので block には入るが、投影は s=0 に
    # クランプされる。横位置 QC からこれを外し忘れると、横位置レンジが化ける。
    t_a, xy_a = straight_run(v=10.0, x0=-20.0, x1=-0.6, lat=0.0)
    xy_a = xy_a.copy()
    xy_a[:, 1] = np.linspace(4.0, 0.0, len(xy_a))
    t_b, xy_b = straight_run(v=10.0, x0=-0.5, x1=230.0, lat=0.0)
    t_b = t_b + (t_a[-1] - t_b[0]) + int(1e8)
    t_ns = np.r_[t_a, t_b]
    xy = np.vstack([xy_a, xy_b])

    w = sfsec.extract_pass(sec, t_ns, xy, sfsec.AggregationParams(clamp_trim_m=1.0))
    check("通過が取れる", w.found, w.reason)
    check("block ⊇ core ⊇ qc",
          set(w.qc.tolist()) <= set(w.core.tolist()) <= set(w.block.tolist()),
          f"block={len(w.block)} core={len(w.core)} qc={len(w.qc)}")
    check("クランプ試料は block にだけ入る", len(w.block) > len(w.core),
          f"{len(w.block)} vs {len(w.core)}")
    check("V5: クランプ除去ありの横位置レンジが小さい",
          w.lat_range_m() < 0.5, f"{w.lat_range_m():.3f} m")
    check("V5: 除去を忘れると横位置レンジが化ける",
          w.lat_range_m(w.block) > 3.0, f"{w.lat_range_m(w.block):.3f} m")
    check("V5: 両者が桁で変わる",
          w.lat_range_m(w.block) > 10 * max(w.lat_range_m(), 1e-9),
          f"{w.lat_range_m():.3f} m -> {w.lat_range_m(w.block):.3f} m")

    # clamp_trim は QC だけを動かす。窓 (= 観測量) は動かさない。
    w0 = sfsec.extract_pass(sec, t_ns, xy, sfsec.AggregationParams(clamp_trim_m=0.0))
    check("窓 (観測量) は clamp_trim で変わらない",
          w.t_entry_ns == w0.t_entry_ns and w.t_exit_ns == w0.t_exit_ns
          and w.span_m == w0.span_m)
    check("clamp_trim=0 は「外さない」(qc = core)",
          np.array_equal(w0.qc, w0.core))

    # QC 対象が 3 点未満に痩せたら core に戻す (短い区間で全部落ちるのを防ぐ)
    short = straight_section("sf_s", length=100.0)
    w_s = sfsec.extract_pass(short, *straight_run(x0=-5.0, x1=105.0),
                             sfsec.AggregationParams(clamp_trim_m=49.0))
    check("clamp_trim が効きすぎたら core に戻す",
          w_s.found and w_s.n_qc_poses >= 3, f"qc={w_s.n_qc_poses} core={w_s.n_poses}")


# ---------------------------------------------------------------------------
# 4. 欠けの橋渡しと複数通過
# ---------------------------------------------------------------------------
def test_gaps_and_passes() -> None:
    print("\n[4] ゲート落ちの橋渡しと複数通過")
    # max_gap_samples はインデックス差なので、既定 3 では「落ちた pose 2 個」まで繋ぐ
    check("落ちた pose 2 個までは 1 塊",
          len(sfsec.gated_blocks(np.array([1, 1, 1, 0, 0, 1, 1, 1], dtype=bool))) == 1)
    check("落ちた pose 3 個で 2 塊",
          len(sfsec.gated_blocks(np.array([1, 1, 1, 0, 0, 0, 1, 1, 1], dtype=bool))) == 2)
    check("max_gap_samples=1 なら 1 個の欠けで割れる",
          len(sfsec.gated_blocks(np.array([1, 1, 0, 1, 1], dtype=bool), 1)) == 2)
    check("全部落ちれば塊なし", sfsec.gated_blocks(np.zeros(5, dtype=bool)) == [])

    sec = straight_section(length=200.0)
    p = sfsec.AggregationParams()

    # 区間の途中で横に 12 m 逸れて戻る走行 -> ゲートで落ちて塊が割れる
    t_ns, xy = straight_run(v=10.0, x0=-30.0, x1=230.0)
    xy = xy.copy()
    xy[40:60, 1] = 12.0
    w = sfsec.extract_pass(sec, t_ns, xy, p)
    check("区間内の逸脱で通過が割れ、長いほうが採られる",
          w.found and w.coverage < 0.95, f"coverage={w.coverage:.3f}")

    # publish 欠測はインデックスに穴を作らないので gap_samples では出ない。
    # **実装 #14 より前**はここで塊が繋がったままになり、1.1 s の欠測を跨いだ
    # coverage 1.000 の **偽窓** ができていた (pose_gap_max_s だけが防波堤だった)。
    keep = np.ones(len(t_ns), dtype=bool)
    keep[100:110] = False
    t2_ns, xy2 = straight_run(v=10.0, x0=-30.0, x1=230.0)
    p0 = sfsec.AggregationParams(max_block_gap_s=0.0)      # 実装 #0 の挙動
    w_old = sfsec.extract_pass(sec, t2_ns[keep], xy2[keep], p0)
    check("実装 #0: 欠測は contiguous では検出できない", w_old.found and w_old.contiguous)
    check("実装 #0: 欠測を跨いだ偽窓は coverage 1.0 で、pose_gap_max_s だけが止めていた",
          w_old.coverage > 0.99 and w_old.pose_gap_max_s > 1.0,
          f"coverage={w_old.coverage:.3f} gap={w_old.pose_gap_max_s:.3f} s")

    # 実装 #14: 時間で塊を切るので、偽窓そのものができなくなる。
    w_miss = sfsec.extract_pass(sec, t2_ns[keep], xy2[keep], p)
    check("実装 #14: 欠測で塊が切れ、窓の中に欠測が残らない",
          w_miss.found and w_miss.pose_gap_max_s < 0.2,
          f"{w_miss.pose_gap_max_s:.3f} s")
    check("実装 #14: 跨がなくなったぶん coverage が落ちて B2 で止まる",
          w_miss.coverage < 0.95, f"coverage={w_miss.coverage:.3f}")
    check("実装 #14: 欠測の前後が 2 通過として出る",
          len(sfsec.find_passes(sec, t2_ns[keep], xy2[keep], p)) == 2)

    w_full = sfsec.extract_pass(sec, t2_ns, xy2, p)
    check("欠測が無ければ pose_gap_max_s は 1 周期",
          abs(w_full.pose_gap_max_s - 0.1) < 1e-3, f"{w_full.pose_gap_max_s:.4f} s")
    w_full0 = sfsec.extract_pass(sec, t2_ns, xy2, p0)
    check("欠測が無ければ実装 #0 と窓がビット一致 (#14 は無害)",
          all(getattr(w_full, k) == getattr(w_full0, k)
              for k in ("found", "n_poses", "t_entry_ns", "t_exit_ns", "s_entry",
                        "s_exit", "span_m", "coverage", "contiguous",
                        "gap_samples_max", "pose_gap_max_s")))

    # 同じ区間を 2 回通る走行 -> find_passes が 2 本、extract_pass は最長 1 本
    t1, x1 = straight_run(v=10.0, x0=-30.0, x1=230.0)
    t2, x2 = straight_run(v=10.0, x0=-30.0, x1=230.0)
    t_gap = t1[-1] + (np.arange(1, 200) * 1e8).astype(np.int64)
    xy_gap = np.column_stack([np.linspace(230.0, -30.0, len(t_gap)),
                              np.full(len(t_gap), 20.0)])
    t2 = t_gap[-1] + (t2 - t2[0]) + int(1e8)
    t_all = np.r_[t1, t_gap, t2]
    xy_all = np.vstack([x1, xy_gap, x2])

    ws = sfsec.find_passes(sec, t_all, xy_all, p)
    check("find_passes が 2 通過を返す", len(ws) == 2 and all(w.found for w in ws),
          f"{len(ws)} 本")
    check("pass_idx が時刻順に 0,1", [w.pass_idx for w in ws] == [0, 1])
    check("2 通過とも coverage 1.0",
          all(abs(w.coverage - 1.0) < 1e-9 for w in ws),
          ", ".join(f"{w.coverage:.6f}" for w in ws))
    one = sfsec.extract_pass(sec, t_all, xy_all, p)
    check("extract_pass は最長 1 本 (実装 #0 と同じ挙動)",
          one.found and one.t_entry_ns in (ws[0].t_entry_ns, ws[1].t_entry_ns))

    # 一度も通らない走行
    t_far, xy_far = straight_run(x0=-30.0, x1=230.0, lat=50.0)
    miss = sfsec.extract_pass(sec, t_far, xy_far, p)
    check("区間から離れた走行は found=False", not miss.found, miss.reason)
    check("found=False でも 1 件返る (P2 の入力になる)",
          len(sfsec.find_passes(sec, t_far, xy_far, p)) == 1)

    # 逆走 (進行方向ゲートで落ちる)
    t_rev, xy_rev = straight_run(x0=230.0, x1=-30.0)
    check("逆走は進行方向ゲートで落ちる",
          not sfsec.extract_pass(sec, t_rev, xy_rev, p).found)


# ---------------------------------------------------------------------------
# 5. SectionSet / 重み / 決定性
# ---------------------------------------------------------------------------
def write_yaml(path: Path, secs, meta: dict | None = None) -> Path:
    import yaml

    doc = {"meta": meta or {"stage": "A", "map_file": "synthetic.osm"},
           "sections": [{"section_id": s.section_id,
                         "lanelet_ids": [int(x) for x in s.lanelet_ids],
                         "heading_rad": s.heading_rad,
                         "length_m": s.length_m,
                         "paired_with": None,
                         "polyline": s.polyline.tolist()} for s in secs]}
    path.write_text(yaml.safe_dump(doc, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return path


def test_sectionset(tmp: Path) -> None:
    print("\n[5] SectionSet / 重み / 決定性")
    secs = [straight_section("sf_001", 200.0),
            straight_section("sf_002", 100.0, heading=0.3),
            straight_section("sf_003", 100.0, heading=-0.3)]
    p1 = write_yaml(tmp / "a.yaml", secs)
    ss = sfsec.load_sections(p1)

    check("id で引ける", ss["sf_002"].length_m == 100.0)
    check("総長", abs(ss.total_length_m - 400.0) < 1e-12)
    w = ss.weights()
    check("重みは length / ΣL",
          abs(w["sf_001"] - 0.5) < 1e-12 and abs(sum(w.values()) - 1.0) < 1e-12,
          f"{ {k: round(v, 4) for k, v in w.items()} }")
    check("旧 API 名の互換 (.length / .heading)",
          ss[0].length == ss[0].length_m and ss[0].heading == ss[0].heading_rad)
    check("total_m (polyline 実弧長) が宣言長と一致",
          abs(ss[0].total_m - 200.0) < 1e-9, f"{ss[0].total_m:.9f}")

    # Phase C-ex §9-2: 区間エントリの lateral_correction は幾何ではない
    check("lateral_correction が無い区間は None / spec は空",
          all(sec.lateral_correction is None for sec in ss) and ss.lateral_correction_spec() == {})
    import yaml
    doc_lc = yaml.safe_load(p1.read_text())
    doc_lc["sections"][0]["lateral_correction"] = {"slope_per_m": 0.001155, "lat_ref_m": 0.0, "source": "test"}
    p_lc = tmp / "a_lc.yaml"
    p_lc.write_text(yaml.safe_dump(doc_lc, sort_keys=False, allow_unicode=True), encoding="utf-8")
    ss_lc = sfsec.load_sections(p_lc)
    lc = ss_lc["sf_001"].lateral_correction
    check("lateral_correction を読める", lc is not None and abs(lc.slope_per_m - 0.001155) < 1e-15
          and lc.lat_ref_m == 0.0 and lc.source == "test", repr(lc))
    check("x̂ − slope·(lat − ref) を返す",
          lc is not None and abs(lc.apply(0.995, 0.3) - (0.995 - 0.001155 * 0.3)) < 1e-15)
    check("補正を足しても geometry_sha256 は動かない (fingerprint を割らない)",
          ss_lc.geometry_sha256 == ss.geometry_sha256)
    check("ファイル sha は動く", ss_lc.file_sha256 != ss.file_sha256)
    check("spec は補正のある区間だけ", list(ss_lc.lateral_correction_spec()) == ["sf_001"]
          and ss_lc.lateral_correction_spec()["sf_001"]["slope_per_m"] == 0.001155)
    check("describe() に lateral_correction が載る (meta.json 用)",
          ss_lc.describe()["lateral_correction"] == ss_lc.lateral_correction_spec())
    for bad in ({"lat_ref_m": 0.0}, {"slope_per_m": "nan"}, {"slope_per_m": float("inf")}, "0.001"):
        try:
            sfsec.LateralCorrection.from_entry(bad)
            check(f"不正な lateral_correction {bad!r} は拒否", False, "例外が飛ばなかった")
        except sfsec.SectionError:
            check(f"不正な lateral_correction {bad!r} は拒否", True)
        except Exception as e:  # noqa: BLE001
            check(f"不正な lateral_correction {bad!r} は拒否", False, f"{type(e).__name__}: {e}")

    # 並べ替えても geometry_sha256 は動かない / ファイル sha は動く
    p2 = write_yaml(tmp / "b.yaml", [secs[2], secs[0], secs[1]])
    ss2 = sfsec.load_sections(p2)
    check("geometry_sha256 は区間の並び順に依らない",
          ss.geometry_sha256 == ss2.geometry_sha256, ss.geometry_sha256[:16] + "...")
    check("file_sha256 は並び順で変わる", ss.file_sha256 != ss2.file_sha256)

    # meta を足しても幾何ハッシュは動かない (これが file_sha256 と分けた理由)
    p3 = write_yaml(tmp / "c.yaml", secs, meta={"stage": "A+B(arc)", "note": "追記"})
    check("geometry_sha256 は meta の追記に依らない",
          sfsec.load_sections(p3).geometry_sha256 == ss.geometry_sha256)

    # 幾何を 1 mm 動かせば変わる
    moved = list(secs)
    P = secs[1].polyline.copy()
    P[5, 0] += 0.001
    moved[1] = sfsec.Section("sf_002", ["1", "2"], 0.3, 100.0, P, sfsec.polyline_arc(P))
    check("幾何を 1 mm 動かせば geometry_sha256 が変わる",
          sfsec.load_sections(write_yaml(tmp / "d.yaml", moved)).geometry_sha256
          != ss.geometry_sha256)

    # PYTHONHASHSEED に依らない (実装 #1b 残件 1 の決定性の前提)
    code = ("import sys; sys.path.insert(0, %r);"
            "from sfagg import sections as s;"
            "print(s.load_sections(%r).geometry_sha256)"
            % (str(Path(__file__).resolve().parent), str(p1)))
    got = {subprocess.run([sys.executable, "-c", code], capture_output=True, text=True,
                          env={"PYTHONHASHSEED": str(seed), "PATH": "/usr/bin:/bin"}
                          ).stdout.strip()
           for seed in (0, 1, 12345)}
    check("geometry_sha256 が PYTHONHASHSEED に依らない",
          got == {ss.geometry_sha256}, f"{len(got)} 通り")

    # 重複 id は読めない
    try:
        sfsec.load_sections(write_yaml(tmp / "e.yaml", [secs[0], secs[0]]))
        check("section_id の重複は例外", False)
    except sfsec.SectionError:
        check("section_id の重複は例外", True)


# ---------------------------------------------------------------------------
# 6. AggregationParams
# ---------------------------------------------------------------------------
def test_aggregation_params() -> None:
    print("\n[6] AggregationParams")
    d = sfsec.AggregationParams()
    check("既定が設計の凍結ブロックと一致",
          d.as_meta() == sfsec.DEFAULT_AGGREGATION, str(d.as_meta()))
    check("meta 往復",
          sfsec.AggregationParams.from_meta({"aggregation": d.as_meta()}) == d)
    check("meta.aggregation を直接渡してもよい",
          sfsec.AggregationParams.from_meta(d.as_meta()) == d)
    check("aggregation が無い古い meta は既定",
          sfsec.AggregationParams.from_meta({"stage": "A"}) == d)
    check("未知キーは無視",
          sfsec.AggregationParams.from_meta({"aggregation": {**d.as_meta(),
                                                             "未知": 1}}) == d)
    check("max_dheading_rad", abs(d.max_dheading_rad - math.radians(60.0)) < 1e-15)

    o = sfsec.AggregationParams.from_meta({"aggregation": d.as_meta()}, boundary_eps_m=1.0)
    check("overrides が効く", o.boundary_eps_m == 1.0)
    check("None の override は無視", sfsec.AggregationParams.from_meta(
        {"aggregation": d.as_meta()}, boundary_eps_m=None) == d)
    check("diff が上書きを拾う",
          o.diff(d) == [("boundary_eps_m", 1.0, 0.5)], str(o.diff(d)))
    check("diff は同一なら空", d.diff(sfsec.AggregationParams()) == [])
    check("max_gap_samples は既定なら as_meta に出ない",
          "max_gap_samples" not in d.as_meta()
          and "max_gap_samples" in sfsec.AggregationParams(max_gap_samples=5).as_meta())

    # --- δ (Phase A) -----------------------------------------------------
    # 既定値を置かない (測ってから yaml に書く量)。置いてある状態で走り出すと
    # 「測っていない δ が観測量に当たっている」ことに気づけない。
    check("δ の既定は None (既定値を置かない)", d.delta_ms is None)
    check("δ が未設定なら as_meta に出ない (既存 yaml と差分が出ない)",
          "delta_ms" not in d.as_meta())
    dd = sfsec.AggregationParams(delta_ms=45.9)
    check("δ を設定した構成の yaml にだけ現れる",
          dd.as_meta().get("delta_ms") == 45.9)
    check("δ も meta 往復する",
          sfsec.AggregationParams.from_meta({"aggregation": dd.as_meta()}) == dd)
    check("diff が δ の違いを拾う",
          dd.diff(d) == [("delta_ms", 45.9, None)], str(dd.diff(d)))
    # **δ は窓側 (fatal)。** 食い違ったら再抽出しかない (x̂ の値そのものが違うため)。
    check("δ は WINDOW_KEYS (fatal) で、GATE_KEYS ではない",
          "delta_ms" in sfsec.WINDOW_KEYS and "delta_ms" not in sfsec.GATE_KEYS)
    # **B8b の閾値は GATE 側 (warn)。** Stage 1 の passes.csv は max_lat_offset_m に依らない
    # (path_gates の結果は meta.json に記録されるだけ)。judge し直しは正当な操作。
    check("max_lat_offset_m (B8b) は GATE_KEYS で、WINDOW_KEYS ではない",
          "max_lat_offset_m" in sfsec.GATE_KEYS and "max_lat_offset_m" not in sfsec.WINDOW_KEYS)
    check("WINDOW_KEYS + GATE_KEYS が AggregationParams の全キーを覆う",
          set(sfsec.WINDOW_KEYS) | set(sfsec.GATE_KEYS) == set(sfsec.AggregationParams().as_meta_full().keys())
          if hasattr(sfsec.AggregationParams(), "as_meta_full") else
          set(sfsec.WINDOW_KEYS) | set(sfsec.GATE_KEYS) == {f.name for f in __import__("dataclasses").fields(sfsec.AggregationParams)})


# ---------------------------------------------------------------------------
# 7. 実装 #0 (rescore_sf_sections_arc.py) との窓の一致
# ---------------------------------------------------------------------------
# 実装 #0 (rescore_sf_sections_arc.py::extract_pass) の **窓確定部だけ** を
# 2026-09-04 の状態で凍結したもの。V1 の実測値 (run1 0.997044 / run2 0.996818) は
# この窓で出ているので、ここが動いたら実測値が動く。**編集しないこと**。
def frozen_impl0_window(polyline_xy, heading, total_m, t_pose, xy, cfg):
    s_along, lat_signed = sfsec.project_to_polyline(xy, polyline_xy)
    d = np.gradient(xy, axis=0)
    ph = np.arctan2(d[:, 1], d[:, 0])
    dh = np.abs(np.arctan2(np.sin(ph - heading), np.cos(ph - heading)))
    gate = (np.abs(lat_signed) <= cfg["lateral_gate"]) & (dh <= cfg["max_dheading"])
    idx = np.where(gate)[0]
    if len(idx) < 3:
        return dict(found=False, reason="no_gated_pose")
    groups = np.split(idx, np.where(np.diff(idx) > 3)[0] + 1)
    g = max(groups, key=len)
    if len(g) < 3:
        return dict(found=False, reason="pass_too_short")

    eps = cfg["boundary_eps"]
    s_lo, s_hi = eps, total_m - eps
    sg = s_along[g]
    inside = np.where((sg > s_lo) & (sg < s_hi))[0]
    if len(inside) < 3:
        return dict(found=False, reason="no_pose_inside_boundary")
    ka, kb = int(inside[0]), int(inside[-1])

    def cross(k_in, k_out, target):
        i_in, i_out = g[k_in], g[k_out]
        s_in, s_out = s_along[i_in], s_along[i_out]
        if s_in == s_out:
            return float(t_pose[i_in]), xy[i_in]
        w = (target - s_out) / (s_in - s_out)
        if not (0.0 <= w <= 1.0):
            return float(t_pose[i_in]), xy[i_in]
        return (float(t_pose[i_out] + w * (t_pose[i_in] - t_pose[i_out])),
                xy[i_out] + w * (xy[i_in] - xy[i_out]))

    if ka > 0:
        t_entry, p_entry = cross(ka, ka - 1, s_lo)
        s_entry = s_lo
    else:
        t_entry, p_entry = float(t_pose[g[ka]]), xy[g[ka]]
        s_entry = float(sg[ka])
    if kb < len(g) - 1:
        t_exit, p_exit = cross(kb, kb + 1, s_hi)
        s_exit = s_hi
    else:
        t_exit, p_exit = float(t_pose[g[kb]]), xy[g[kb]]
        s_exit = float(sg[kb])

    span_m = s_exit - s_entry
    core = g[ka:kb + 1]
    ct = cfg["clamp_trim"]
    qc = core[(s_along[core] > ct) & (s_along[core] < total_m - ct)]
    if len(qc) < 3:
        qc = core
    lat_core = lat_signed[qc]
    return dict(
        found=True, n_poses=int(len(core)),
        t_entry_ns=int(round(t_entry)), t_exit_ns=int(round(t_exit)),
        p_entry=np.asarray(p_entry), p_exit=np.asarray(p_exit),
        span_m=span_m, coverage=float(span_m / max(total_m - 2 * eps, 1e-9)),
        contiguous=bool(np.max(np.diff(core)) <= 3) if len(core) > 1 else False,
        lat_range_m=float(lat_core.max() - lat_core.min()),
        dheading_p95=float(np.percentile(dh[qc], 95)),
    )


def test_matches_impl0() -> None:
    print("\n[7] 実装 #0 の窓確定部との一致")
    rng = np.random.default_rng(11)
    cfg = dict(lateral_gate=8.0, max_dheading=math.radians(60.0),
               boundary_eps=0.5, clamp_trim=1.0)
    n_case = 0
    same = True
    detail = ""
    for case in range(8):
        length = float(100 + 25 * case)
        heading = 0.35 * case - 0.7
        sec = straight_section(f"sf_{case:03d}", length, heading=heading)
        t_ns, xy = straight_run(v=8.0 + case, x0=-25.0, x1=length + 25.0, heading=heading)
        xy = xy + rng.normal(0, 0.03, xy.shape)               # pose ノイズ
        if case == 5:                                          # 区間内で横に逸れる
            xy[30:40, :] += 12.0
        if case == 6:                                          # 端の平坦域から始まる
            t_ns, xy = straight_run(v=9.0, x0=-0.1, x1=length + 0.1, heading=heading)

        old = frozen_impl0_window(sec.polyline[:, :2], heading, sec.total_m,
                                  t_ns.astype(float), xy, cfg)
        new = sfsec.extract_pass(sec, t_ns, xy, sfsec.AggregationParams())
        if not old.get("found"):
            check(f"sf_{case:03d}: found も一致 ({old['reason']})",
                  not new.found and new.reason == old["reason"],
                  f"{new.reason}")
            continue
        n_case += 1
        for key, got, want in (
            ("t_entry_ns", new.t_entry_ns, old["t_entry_ns"]),
            ("t_exit_ns", new.t_exit_ns, old["t_exit_ns"]),
            ("n_poses", new.n_poses, old["n_poses"]),
            ("span_m", new.span_m, old["span_m"]),
            ("coverage", new.coverage, old["coverage"]),
            ("contiguous", new.contiguous, old["contiguous"]),
            ("lat_range_m", new.lat_range_m(), old["lat_range_m"]),
            ("dheading_p95", new.dheading_p95(), old["dheading_p95"]),
        ):
            ok = (got == want) if isinstance(want, (int, bool)) \
                else abs(float(got) - float(want)) <= 1e-12
            if not ok:
                same = False
                detail = f"{sec.section_id}.{key}: {got!r} != {want!r}"
                break
        for key, got, want in (("p_entry", new.p_entry, old["p_entry"]),
                               ("p_exit", new.p_exit, old["p_exit"])):
            if not np.array_equal(got, want):
                same = False
                detail = f"{sec.section_id}.{key}: {got!r} != {want!r}"
    check("窓 10 項目が実装 #0 とビット一致", same and n_case >= 6,
          detail or f"{n_case} ケース")


# ---------------------------------------------------------------------------
# 8. assign_points (旧 score との橋)
# ---------------------------------------------------------------------------
def test_assign_points() -> None:
    print("\n[8] assign_points")
    sec = straight_section(length=200.0)
    xy = np.array([[50.0, 0.0], [50.0, 7.9], [50.0, 8.1], [50.0, -7.9], [250.0, 0.0]])
    hd = np.array([0.0, 0.0, 0.0, 0.0, math.pi])
    sel, s, lat = sfsec.assign_points(sec, xy, hd, 8.0, math.radians(60.0))
    check("横 8.1 m は落ちる / 7.9 m は通る",
          sel.tolist() == [True, True, False, True, False], str(sel.tolist()))
    check("lat は符号なし", np.all(lat >= 0) and abs(lat[3] - 7.9) < 1e-12)
    check("進行方向が逆の点は落ちる", not sel[4])


def main() -> int:
    tmp = Path(tempfile.mkdtemp(prefix="sfagg_sections_"))
    try:
        test_projection()
        test_window_boundary()
        test_clamp_trim()
        test_gaps_and_passes()
        test_sectionset(tmp)
        test_aggregation_params()
        test_matches_impl0()
        test_assign_points()
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全て OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
