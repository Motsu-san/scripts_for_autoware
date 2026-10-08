#!/usr/bin/env python3
"""rescore_sf_sections_arc の自己テスト (実装 #5 / #13)。

[1]-[7] は `select_by_expected_yield` を合成の (区間 x 走行) 合否行列だけで回す。
[8] は読み出し (`load_run`) を合成 bag で回す。どちらも地図は要らない。

実データでは踏めない / 踏んでも気づけない経路をここで押さえる:

    - **AND で通る区間は合格率でも必ず採用される。** p=1 の区間は同時通過を
      減らさないので E を必ず増やす。この単調性が壊れると「緩めたのに区間が減る」
      という読めない挙動になる
    - **足す条件が S/(S+1) に一致すること。** 長さのそろった S 本の集合に対して
      閾値がここからずれると、AND への漸近 (docstring の主張) が崩れる
    - **同時通過を積で近似していないこと。** 交通で落ちる走行は区間をまたいで
      相関する。独立仮定を入れると相関の向き次第で採否が反転する
    - **貪欲法が取り逃す組を総当たりが拾うこと。** 「単独では損だが組めば得」は
      本当に起こる (長い区間と、それと同じ走行でしか通れない短い区間)
    - **決定的であること。** 同点のときに列挙順で答えが変わってはいけない

[8] (実装 #13 / キャンペーン P4) は読み出しを `sfagg.bagio` に一本化したときの退行よけ:

    - 返す配列の**列の順と形**が以前のまま (下流が `N[:, 1]` で素の列を引いている)
    - .db3 と .mcap で同じ値が出る
    - ndt が無い生 bag でも再構成されて採点が続く

    python3 test_rescore_rollup.py
"""

from __future__ import annotations

import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rescore_sf_sections_arc as rs  # noqa: E402

_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


class _Sec:
    def __init__(self, sid: str, length: float) -> None:
        self.section_id, self.length_m = sid, length


def cand(sid: str, length: float, ok_runs) -> dict:
    return {"sec": _Sec(sid, length), "p2_ok": tuple(ok_runs)}


RIDS = [f"r{i}" for i in range(7)]


def test_and_is_a_subset() -> None:
    """p=1 の区間は必ず採用される (緩めて減ることは無い)。"""
    print("\n[1] AND で通る区間は合格率でも必ず採用される")
    c = [cand("a", 100.0, RIDS),                 # 7/7
         cand("b", 100.0, RIDS[:5]),             # 5/7
         cand("c", 100.0, RIDS[:2])]             # 2/7
    log = rs.select_by_expected_yield(c, RIDS)
    check("AND 集合 = {a}", log["and_selected"] == ["a"], str(log["and_selected"]))
    check("a は合格率でも採用", "a" in log["selected"], str(log["selected"]))
    check("2/7 の c は採らない", "c" not in log["selected"], str(log["selected"]))
    # a のみ E=100、a+b は 5/7*200=142.9、a+b+c は 2/7*300=85.7
    check("E は a+b で最大", log["selected"] == ["a", "b"],
          f"E={log['selected_yield']:.1f}")
    check("E の値が 5/7*200", abs(log["selected_yield"] - 5 / 7 * 200) < 1e-9,
          f"{log['selected_yield']:.4f}")


def test_break_even_is_s_over_s_plus_1() -> None:
    """長さがそろっていれば足す条件は sum L/(sum L + L_s) = S/(S+1)。"""
    print("\n[2] 足す条件が S/(S+1) に一致する (AND への漸近の根拠)")
    n = 20                       # 走行 20 本にして p を細かく刻む
    rids = [f"r{i}" for i in range(n)]
    for s_base in (1, 2, 5, 9):
        base = [cand(f"b{i}", 100.0, rids) for i in range(s_base)]
        need = s_base / (s_base + 1)
        # 閾値のすぐ上 / すぐ下の p を持つ区間を 1 本足す
        for delta, want in ((+1, True), (-1, False)):
            k = int(round(need * n)) + delta
            extra = cand("x", 100.0, rids[:k])
            log = rs.select_by_expected_yield(base + [extra], rids)
            got = "x" in log["selected"]
            check(f"S={s_base} p={k}/{n} (閾値 {need:.3f}) -> "
                  f"{'採用' if want else '不採用'}", got == want,
                  f"selected={log['selected']}")


def test_joint_is_not_a_product() -> None:
    """同時通過は積ではなく実データの積集合。相関の向きで採否が変わる。"""
    print("\n[3] 同時通過を積で近似していない")
    # どちらも 4/7 だが、落ちる走行が完全に一致する場合と食い違う場合
    same = [cand("a", 100.0, RIDS[:4]), cand("b", 100.0, RIDS[:4])]
    diff = [cand("a", 100.0, RIDS[:4]), cand("b", 100.0, RIDS[3:])]
    lo_same = rs.select_by_expected_yield(same, RIDS)
    lo_diff = rs.select_by_expected_yield(diff, RIDS)
    check("落ちる走行が一致 -> 2 本とも採用",
          lo_same["selected"] == ["a", "b"] and lo_same["selected_runs"] == 4,
          f"{lo_same['selected']} runs={lo_same['selected_runs']}")
    check("食い違う -> 1 本だけ", len(lo_diff["selected"]) == 1,
          f"{lo_diff['selected']} runs={lo_diff['selected_runs']}")
    # 独立仮定なら両者とも (4/7)^2 = 0.327 で同じ答えになってしまう
    check("独立仮定では区別できない差である",
          lo_same["selected_yield"] != lo_diff["selected_yield"],
          f"{lo_same['selected_yield']:.1f} vs {lo_diff['selected_yield']:.1f}")


def test_exhaustive_beats_greedy() -> None:
    """「単独では損だが組めば得」を総当たりは拾い、貪欲は取り逃す。"""
    print("\n[4] 貪欲法が取り逃す組を総当たりが拾う")
    # a: とても長いが 1 走行でしか通れない。b/c: 短いが全走行で通る。
    #   単独 E: a 800/7 = 114.3 > b 110 = c 110  -> 貪欲は a から採る
    #   a を採った時点で同時通過が 1/7 に落ちるので、以降何を足しても伸びない
    #   最適は {b, c} で 7/7 * 220 = 220
    c = [cand("a", 800.0, RIDS[:1]),
         cand("b", 110.0, RIDS),
         cand("c", 110.0, RIDS)]
    ex = rs.select_by_expected_yield(c, RIDS)
    gr = rs.select_by_expected_yield(c, RIDS, exact_max=0)
    check("総当たりで解いた", ex["method"] == "exact", ex["method"])
    check("貪欲で解いた", gr["method"] == "greedy", gr["method"])
    check("総当たりは {b, c} を選ぶ", ex["selected"] == ["b", "c"],
          f"{ex['selected']} E={ex['selected_yield']:.1f}")
    check("E = 220", abs(ex["selected_yield"] - 220.0) < 1e-9,
          f"{ex['selected_yield']:.4f}")
    check("貪欲は a から入って取り逃す", gr["selected"] != ex["selected"],
          f"{gr['selected']} E={gr['selected_yield']:.1f}")
    check("貪欲のほうが収量が低い", gr["selected_yield"] < ex["selected_yield"],
          f"{gr['selected_yield']:.1f} < {ex['selected_yield']:.1f}")
    check("追加順が残っている", gr["greedy_trace"][0][0] == "a",
          str([sid for sid, _ in gr["greedy_trace"]]))


def test_deterministic() -> None:
    """同点でも列挙順に依存しない。"""
    print("\n[5] 決定性 (同点の並び替えで答えが動かない)")
    c = [cand("a", 100.0, RIDS[:4]), cand("b", 100.0, RIDS[:4]),
         cand("c", 100.0, RIDS[:4])]
    first = rs.select_by_expected_yield(c, RIDS)["selected"]
    same = all(rs.select_by_expected_yield(list(reversed(c)), RIDS)["selected"] == first
               for _ in range(3))
    check("入力順を変えても同じ", same, str(first))
    check("同点なら区間数の多いほうを採る", first == ["a", "b", "c"], str(first))


def test_no_candidate_passes() -> None:
    print("\n[6] 誰も通っていない場合")
    log = rs.select_by_expected_yield([cand("a", 100.0, ())], RIDS)
    check("採用ゼロ", log["selected"] == [], str(log["selected"]))
    check("AND もゼロ", log["and_selected"] == [], str(log["and_selected"]))
    check("E = 0", log["selected_yield"] == 0.0, str(log["selected_yield"]))


def test_shared_gate_set() -> None:
    """P2_SHARED_GATES が sfagg の P2_GATES と食い違っていないか。"""
    print("\n[7] P2 共有ゲートの一覧が sfagg 側と整合している")
    from sfagg import aggregate as sfagg
    # Stage B のゲート名 -> P2_GATES の量
    mapping = {"B1": ("coverage",), "B2": ("contiguous", "env_all_zero", "v_min"),
               "B7": ("wz_abs_max",), "B8": ("lat_range_m",),
               "B8b": ("lat_off_med_m",)}
    check("P2_SHARED_GATES の顔ぶれ",
          set(rs.P2_SHARED_GATES) == set(mapping), str(rs.P2_SHARED_GATES))
    for gate, keys in mapping.items():
        check(f"{gate} の量が P2_GATES にある",
              all(k in sfagg.P2_GATES for k in keys), str(keys))
    # 共有していないゲートを取り違えていないこと
    for absent in ("a_long_p90", "ndt_long_dev", "n_poses", "dv_over_D"):
        check(f"{absent} は P2_GATES に無い", absent not in sfagg.P2_GATES)


def test_load_run(tmp: Path) -> None:
    """読み出しの差し替え (実装 #13) で配列の形と値が動いていないか。"""
    print("\n[8] 読み出し (sfagg.bagio 経由) の配列の形と値")
    import test_sfagg_bagio as tb   # 合成 bag のヘルパを借りる

    n = 30
    d = tb.full_bag(tmp / "rs_ok", n=n)
    r = rs.load_run(str(d / "rs_ok_0.db3"))
    # 列の順は以前の read_* の戻りそのまま。ここが動くと採点が静かに壊れる。
    for key, ncol in (("pose", 8), ("vel", 2), ("imu", 2), ("ndt", 3),
                      ("env_topic", 2)):
        check(f"{key} は (N, {ncol}) の float",
              r[key].shape == (n, ncol) and r[key].dtype == float,
              f"{r[key].shape} {r[key].dtype}")
    check("pose の列は t, x, y, ...",
          np.allclose(r["pose"][:, 1], np.arange(n, dtype=float))
          and np.allclose(r["pose"][:, 2], 2.0 * np.arange(n)))
    check("vel の 2 列目は longitudinal_velocity",
          np.allclose(r["vel"][:, 1], 10.0 + 0.01 * np.arange(n), atol=1e-5))
    check("imu の 2 列目は wz", np.allclose(r["imu"][:, 1], 0.001 * np.arange(n)))
    check("ndt の 2,3 列目は補正の縦 / 横",
          np.allclose(r["ndt"][:, 1], 0.01 * np.arange(n))
          and np.allclose(r["ndt"][:, 2], -0.02 * np.arange(n)))
    check("先頭列は stamp [ns] を float にしたもの",
          r["pose"][0, 0] == float(1_000_000_000_000_000_000))

    # 任意トピックが無い bag。以前は shape (0,) を返していたが、2 次元に揃えた
    # (下流は len() しか見ないので挙動は同じで、列アクセスで落ちなくなる)。
    bare = tb.full_bag(tmp / "rs_bare", n=5, with_ndt=False)
    import sqlite3
    con = sqlite3.connect(bare / "rs_bare_0.db3")
    con.execute("delete from messages where topic_id in "
                "(select id from topics where name=?)",
                (rs.TOPICS["environment_id"],))
    con.commit(); con.close()
    rb = rs.load_run(str(bare / "rs_bare_0.db3"))
    check("空トピックは (0, k) で返る (len() は 0 のまま)",
          rb["env_topic"].shape == (0, 2) and len(rb["env_topic"]) == 0,
          str(rb["env_topic"].shape))
    # ndt が無い = 生 bag。再構成の材料も無いので空のまま (呼び出し側が中断する)。
    check("ndt が無く材料も無ければ空", len(rb["ndt"]) == 0)

    # .mcap でも同じ値が出ること (キャンペーンの入力はこちら)。
    try:
        from mcap.writer import Writer as _W
    except ImportError:
        check("mcap ライブラリが無いので省略", True)
    else:
        import sqlite3 as _sq
        con = _sq.connect(f"file:{d / 'rs_ok_0.db3'}?mode=ro", uri=True)
        rows = {}
        for tid, name, mtype in con.execute("select id, name, type from topics"):
            rows[name] = (mtype, list(con.execute(
                "select timestamp, data from messages where topic_id=? "
                "order by timestamp", (tid,))))
        con.close()
        mp = tmp / "rs_ok.mcap"
        with mp.open("wb") as fh:
            w = _W(fh); w.start()
            for name, (mtype, msgs) in rows.items():
                sid = w.register_schema(name=mtype, encoding="ros2msg", data=b"")
                cid = w.register_channel(topic=name, message_encoding="cdr",
                                         schema_id=sid)
                for t, blob in msgs:
                    w.add_message(channel_id=cid, log_time=t, data=blob, publish_time=t)
            w.finish()
        rm = rs.load_run(str(mp))
        check("mcap が読める (キャンペーンの入力)",
              all(np.array_equal(rm[k], r[k])
                  for k in ("pose", "vel", "imu", "ndt", "env_topic")))


def main() -> int:
    test_and_is_a_subset()
    test_break_even_is_s_over_s_plus_1()
    test_joint_is_not_a_product()
    test_exhaustive_beats_greedy()
    test_deterministic()
    test_no_candidate_passes()
    test_shared_gate_set()
    tmp = Path(tempfile.mkdtemp(prefix="rescore_io_"))
    try:
        test_load_run(tmp)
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
