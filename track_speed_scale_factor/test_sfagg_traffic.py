#!/usr/bin/env python3
"""sfagg.traffic の自己テスト (実装 #3c)。合成 pose / 車輪速 / 最小 LL2 で回す。

実データでは踏めない / 踏んでも気づけない経路をここで押さえる:

    - 停止超過秒が「同一点に止まった他走行の中央値」からの超過であること。
      **最も滞留した走行が最大の値を持つ** — §13.1(d) の LOO 速度プロファイル偏差は
      ここで符号が逆転して使えなかったので、その退行の検出器になる
    - stop&creep&stop を 1 回の待ちにまとめないと「刻んで止まった走行」が有利になること
    - 分散分解が「場所間 (構造)」と「同一場所の走行間 (交通)」を分けていること。
      全走行が同じ場所で遅いなら構造比が高く、1 本だけ遅いなら交通比が上がる
    - 交通低速% が **地物から離れた** 低速だけを数えること (地図が減速を説明する分は
      除外される。§13.1(c))
    - **このモジュールが何も棄却しないこと** (§13.3: 交通による事前選別は不要)

    python3 test_sfagg_traffic.py
"""

from __future__ import annotations

import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import traffic as sftr  # noqa: E402

_FAILED: list[str] = []
T0 = 1_700_000_000_000_000_000


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


# ---------------------------------------------------------------------------
# 合成データ
# ---------------------------------------------------------------------------
def synth_run(run_id: str, stop_at: dict = None, hz: float = 10.0,
              length: float = 1000.0, v_cruise: float = 10.0,
              slow: tuple = None) -> tuple[np.ndarray, np.ndarray]:
    """直線 1,000 m を等速で走り、`stop_at = {停止位置[m]: 停止秒}` で止まる走行。

    `slow = (s0, s1, v)` を渡すとその区間だけ低速で走る (停止はしない)。
    戻り値は `(pose(t_ns, x, y, z), vel(t_ns, v))` で、実 bag の配列と同じ形。
    """
    stop_at = stop_at or {}
    dt = 1.0 / hz
    t, x = [0.0], [0.0]
    v_hist = [v_cruise]
    remaining = dict(stop_at)
    while x[-1] < length:
        s = x[-1]
        v = v_cruise
        if slow and slow[0] <= s <= slow[1]:
            v = slow[2]
        hit = [k for k in remaining if k <= s]
        if hit:
            k = hit[0]
            n = int(round(remaining.pop(k) / dt))
            for _ in range(n):
                t.append(t[-1] + dt); x.append(s); v_hist.append(0.0)
        t.append(t[-1] + dt); x.append(s + v * dt); v_hist.append(v)
    t = np.asarray(t); x = np.asarray(x); v_hist = np.asarray(v_hist)
    pose = np.column_stack([T0 + (t * 1e9).astype(np.int64), x,
                            np.zeros_like(x), np.full_like(x, 4.0)])
    vel = np.column_stack([T0 + (t * 1e9).astype(np.int64), v_hist])
    return pose, vel


MIN_OSM = """<?xml version='1.0' encoding='UTF-8'?>
<osm version='0.6'>
  <MetaInfo format_version='1.0' map_version='1'/>
  <node id='1'><tag k='local_x' v='500.0'/><tag k='local_y' v='0.0'/></node>
  <node id='2'><tag k='local_x' v='500.0'/><tag k='local_y' v='3.0'/></node>
  <node id='3'><tag k='local_x' v='900.0'/><tag k='local_y' v='0.0'/></node>
  <node id='4'><tag k='local_x' v='10.0'/><tag k='local_y' v='0.0'/></node>
  <way id='10'><nd ref='1'/><nd ref='2'/><tag k='type' v='stop_line'/></way>
  <way id='11'><nd ref='3'/><tag k='type' v='traffic_light'/></way>
  <way id='12'><nd ref='4'/><tag k='type' v='guard_rail'/></way>
</osm>
"""


# ---------------------------------------------------------------------------
# 1. 地図 — A4 対象地物
# ---------------------------------------------------------------------------
def test_features(tmp: Path) -> None:
    print("[1] A4 対象地物の読み出し")
    p = tmp / "min.osm"
    p.write_text(MIN_OSM, encoding="utf-8")
    feat = sftr.load_stop_features(p)
    check("stop_line 2 点 + traffic_light 1 点 = 3 点 (guard_rail は入らない)",
          len(feat) == 3, f"{len(feat)} 点")
    check("対象は 3 種だけ (増やしてはいけない)",
          sftr.STOP_FEATURE_TYPES
          == ("stop_line", "traffic_light", "crosswalk_polygon"))
    d = sftr._dist_to_features(np.array([[500.0, 0.0], [0.0, 0.0]]), feat)
    check("最寄り地物までの距離", abs(d[0]) < 1e-9 and abs(d[1] - 500.0) < 1e-9)
    check("地物が無ければ +inf (= 地物から遠い扱い)",
          np.isinf(sftr._dist_to_features(np.array([[0.0, 0.0]]), None)[0]))


# ---------------------------------------------------------------------------
# 2. 停止の検出とまとめ
# ---------------------------------------------------------------------------
def test_stops() -> None:
    print("\n[2] 停止の検出")
    p = sftr.TrafficParams()
    tr = sftr.make_track("a", *synth_run("a", stop_at={500.0: 30.0}))
    st = sftr.find_stops(tr, p)
    check("停止 1 件", len(st) == 1, f"{len(st)} 件")
    check("停止時間 ~= 30 s", abs(st[0].duration_s - 30.0) < 0.3,
          f"{st[0].duration_s:.1f} s")
    check("停止位置 ~= 500 m", abs(st[0].s_m - 500.0) < 1.5, f"{st[0].s_m:.1f} m")

    tr2 = sftr.make_track("b", *synth_run("b", stop_at={}))
    check("止まらない走行では停止 0 件", len(sftr.find_stops(tr2, p)) == 0)

    # stop & creep & stop = 1 回の待ち
    merged = sftr.merge_stops(
        [sftr.Stop(500.0, 20.0, 500.0, 0.0), sftr.Stop(505.0, 15.0, 505.0, 0.0),
         sftr.Stop(700.0, 10.0, 700.0, 0.0)], 20.0)
    check("20 m 以内の停止は 1 回の待ちにまとまる", len(merged) == 2)
    check("まとめた待ち時間は和", abs(merged[0].duration_s - 35.0) < 1e-9)


# ---------------------------------------------------------------------------
# 3. 停止超過秒 (§13.1(b))
# ---------------------------------------------------------------------------
def test_stop_excess() -> None:
    print("\n[3] 停止超過秒")
    p = sftr.TrafficParams()
    tracks = [
        sftr.make_track("jam", *synth_run("jam", stop_at={500.0: 100.0})),
        sftr.make_track("n1", *synth_run("n1", stop_at={500.0: 20.0})),
        sftr.make_track("n2", *synth_run("n2", stop_at={500.0: 20.0})),
    ]
    g = sftr.analyze(tracks, p)
    by = {r.run_id: r for r in g.runs}
    check("滞留した走行の超過が ~80 s", abs(by["jam"].stop_excess_s - 80.0) < 1.0,
          f"{by['jam'].stop_excess_s:.1f} s")
    check("他走行より短い停止は超過 0",
          by["n1"].stop_excess_s == 0.0 and by["n2"].stop_excess_s == 0.0)
    check("滞留した走行は遅延率も最大",
          max(g.runs, key=lambda r: r.delay_ratio).run_id == "jam",
          f"{100 * by['jam'].delay_ratio:+.0f}%")

    # §13.1(d) の退行検出: 空間ビン平均では jam が最も「良く」見えてしまう。
    # 停止超過は時間ベースなので、そうならないことをここで押さえる。
    check("時間ベースの指標なので滞留が最大値を取る (空間ビン平均では逆転する)",
          by["jam"].stop_excess_s > by["n1"].stop_excess_s)

    # 走行開始直後の停止は数えない
    tracks2 = [sftr.make_track("head", *synth_run("head", stop_at={10.0: 100.0})),
               sftr.make_track("n1", *synth_run("n1", stop_at={10.0: 5.0})),
               sftr.make_track("n2", *synth_run("n2", stop_at={10.0: 5.0}))]
    g2 = sftr.analyze(tracks2, p)
    head = {r.run_id: r for r in g2.runs}["head"]
    check("走行開始直後 (s < 60 m) の停止は超過に数えない", head.stop_excess_s == 0.0)
    check("発進前の待機は停止時間ではなく head_idle_s に入る",
          head.stop_time_s == 0.0 and abs(head.head_idle_s - 100.0) < 0.3,
          f"head_idle {head.head_idle_s:.1f} s")
    check("発進前の待機は「地物から遠い停止」に混ざらない",
          head.stop_time_far_feature_s == 0.0)


# ---------------------------------------------------------------------------
# 4. 群レベルの分散分解 (§13.1(a))
# ---------------------------------------------------------------------------
def test_variance_split() -> None:
    print("\n[4] 速度プロファイルの分散分解")
    p = sftr.TrafficParams()
    # (a) 全走行が同じ場所で遅い = 構造
    same = [sftr.make_track(f"s{i}", *synth_run(f"s{i}", slow=(400.0, 600.0, 3.0)))
            for i in range(3)]
    g = sftr.analyze(same, p)
    check("同じ場所で遅い 3 本 -> 構造比がほぼ 100%", g.structure_frac > 0.99,
          f"構造 {100 * g.structure_frac:.1f}% : 交通 {100 * g.traffic_frac:.1f}%")
    check("比較可能ビンが取れている", g.n_bins_comparable >= 30,
          f"{g.n_bins_comparable} ビン / {g.span_m:.0f} m")

    # (b) 1 本だけ別の場所で遅い = 交通が増える
    mixed = [sftr.make_track("m0", *synth_run("m0", slow=(400.0, 600.0, 3.0))),
             sftr.make_track("m1", *synth_run("m1", slow=(400.0, 600.0, 3.0))),
             sftr.make_track("m2", *synth_run("m2", slow=(100.0, 300.0, 3.0)))]
    g2 = sftr.analyze(mixed, p)
    check("1 本だけ別の場所で遅い -> 交通比が上がる",
          g2.traffic_frac > g.traffic_frac,
          f"構造 {100 * g2.structure_frac:.0f}% : 交通 {100 * g2.traffic_frac:.0f}%")
    # 中央値ではなく p90 を見る。差が出るのは低速区間のビンだけで、大半のビンは
    # 走行間 sd が 0 のまま (実データで中央値 0.60 / p90 1.29 と離れているのも同じ理由)。
    check("走行間 sd の p90 が上がる",
          g2.sd_between_runs_p90 > g.sd_between_runs_p90 + 1.0,
          f"{g.sd_between_runs_p90:.2f} -> {g2.sd_between_runs_p90:.2f} m/s")

    # (c) 1 本では出せない (原理的に)
    g1 = sftr.analyze(same[:1], p)
    check("走行 1 本では分散分解は nan (エラーにはしない)",
          not np.isfinite(g1.structure_frac) and g1.n_runs == 1)


# ---------------------------------------------------------------------------
# 5. 交通低速% (§13.1(c))
# ---------------------------------------------------------------------------
def test_traffic_slow(tmp: Path) -> None:
    print("\n[5] 交通低速%")
    p = sftr.TrafficParams()
    feat = sftr.load_stop_features(tmp / "min.osm")

    near = sftr.make_track("near", *synth_run("near", slow=(480.0, 520.0, 3.0)))
    far = sftr.make_track("far", *synth_run("far", slow=(100.0, 300.0, 3.0)))
    check("地物 (500 m) の近くの低速は数えない",
          sftr.traffic_slow_pct(near, p, feat) == 0.0)
    v_far = sftr.traffic_slow_pct(far, p, feat)
    check("地物から離れた低速は数える", v_far > 15.0, f"{v_far:.1f}%")
    check("地図が無ければ地物近傍の低速も数える (ベースラインが無いだけ)",
          sftr.traffic_slow_pct(near, p, None) > 0.0)


# ---------------------------------------------------------------------------
# 6. 何も棄却しない (§13.3)
# ---------------------------------------------------------------------------
def test_no_gating(tmp: Path) -> None:
    print("\n[6] 足切りに使わないことの担保")
    feat = sftr.load_stop_features(tmp / "min.osm")
    tracks = [sftr.make_track("jam", *synth_run("jam", stop_at={500.0: 100.0})),
              sftr.make_track("n1", *synth_run("n1", stop_at={500.0: 20.0}))]
    g = sftr.analyze(tracks, feat=feat, map_file="min.osm")
    d = g.as_dict()
    check("全走行が出力に残る (滞留した走行も落とさない)",
          set(d["runs"]) == {"jam", "n1"})
    check("注記として「足切りには使わない」が出力に入る",
          "足切りには使わない" in d["note"])
    check("閾値らしきものを返さない (verdict / passed / rejected を持たない)",
          not ({"verdict", "passed", "rejected", "gate"} & set(d)))
    check("yaml に落とせる素の型だけ",
          all(isinstance(v, (int, float, str, dict, type(None)))
              for v in d.values()))
    txt = sftr.report(g)
    check("レポートに §13.2 の注意が入る", "§13.2" in txt)
    check("レポートが全走行を出す", "jam" in txt and "n1" in txt)


def main() -> int:
    tmp = Path(tempfile.mkdtemp(prefix="sfagg_traffic_"))
    try:
        test_features(tmp)
        test_stops()
        test_stop_excess()
        test_variance_split()
        test_traffic_slow(tmp)
        test_no_gating(tmp)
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
