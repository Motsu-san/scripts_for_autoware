#!/usr/bin/env python3
"""sfagg.wear の自己テスト（経時トレンド）。

合成の CSV / JSON だけで回す。bag も地図も webauto も要らない。

**静かに間違う**経路をここで押さえる:

    - **隣接日の差で段差を見る。** 1 日ぶんのばらつきが段差に見える。実際に
      「09-24 に +0.165% の段差」と誤読した（結果評価 §A）。窓で取ること
    - **原因の型の取り違え。** 区間長の違う複数区間で「% が揃うか絶対量が揃うか」が
      車輪側と場所固定を分ける唯一の識別子（§C）。区間長が同じだと判別できない
    - **オドメーターの外挿。** 標本の外へ線を伸ばすと、端の測定日が実在しない距離に
      対応づいて傾きが歪む
    - **日内モデルの中心化の単位。** 群で束ねると 2 区間ある群で区間間オフセットが
      残差に漏れ、日内 sd が 2 倍に膨らむ
    - **Δ が全日同値。** policy の glob をそのまま使うと起きる（§H）。検出器を持つ

    python3 test_sfagg_wear.py
"""

from __future__ import annotations

import datetime as dt
import json
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import wear as sfw  # noqa: E402

_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def near(a, b, tol=1e-9) -> bool:
    return a is not None and abs(a - b) <= tol


def test_ols() -> None:
    print("\n[1] 単回帰")
    f = sfw.ols([0, 1, 2, 3], [1.0, 3.0, 5.0, 7.0])
    check("傾きが厳密に出る", near(f.slope, 2.0, 1e-12), str(f.slope))
    check("残差ゼロなら SE もゼロ", near(f.se, 0.0, 1e-12), str(f.se))
    check("n が入る", f.n == 4)
    check("n < 3 は None", sfw.ols([0, 1], [0, 1]) is None)
    check("x が動かなければ None", sfw.ols([1, 1, 1], [0, 1, 2]) is None)


def test_welch() -> None:
    print("\n[2] 段差（窓で取る）")
    st = sfw.welch([1.0, 1.0, 1.0, 1.0], [2.0, 2.0, 2.0, 2.0])
    check("平均差が出る", near(st.delta, 1.0))
    check("1 点ずつでは None（= 隣接日の差を段差と呼ばせない）",
          sfw.welch([1.0], [2.0]) is None)
    noisy = sfw.welch([1.0, 1.2, 0.8, 1.1], [1.05, 1.15, 0.9, 1.0])
    check("差が無ければ t が小さい", abs(noisy.t) < 2.0, f"t={noisy.t:.2f}")


def test_identity() -> None:
    print("\n[3] 原因の型の識別（% が揃うか、絶対量が揃うか）")
    L = {"a": 120.0, "b": 75.0, "c": 80.0}
    # 車輪側: どの区間も同じ **比** で動く
    wheel = {s: sfw.welch([1.0] * 4, [1.0 - 0.0023] * 4) for s in L}
    r = sfw.step_identity(wheel, L)
    check("% が揃えば車輪側", r["verdict"].startswith("車輪側"), r["reason"])
    # 場所固定: どの区間も同じ **絶対量**（0.2 m）動く → % は 1/D
    place = {s: sfw.welch([1.0] * 4, [1.0 - 0.2 / L[s]] * 4) for s in L}
    r2 = sfw.step_identity(place, L)
    check("絶対量が揃えば場所固定", r2["verdict"].startswith("場所固定"), r2["reason"])
    # 区間長が同じだと原理的に判別できない
    same = {"a": 100.0, "b": 100.0}
    r3 = sfw.step_identity({s: sfw.welch([1.0] * 4, [0.998] * 4) for s in same}, same)
    check("区間長が同じなら判定不能", r3["verdict"] == "判定不能", r3["reason"])
    check("区間 1 つでも判定不能",
          sfw.step_identity({"a": wheel["a"]}, L)["verdict"] == "判定不能")


def test_odometer() -> None:
    print("\n[4] オドメーター（内挿する・外挿しない）")
    o = sfw.Odometer([(dt.date(2026, 4, 1), 1000.0), (dt.date(2026, 4, 11), 1100.0)])
    check("端点はそのまま", near(o.km(dt.date(2026, 4, 1)), 1000.0))
    check("中間は線形内挿", near(o.km(dt.date(2026, 4, 6)), 1050.0))
    check("標本より前は外挿しない", near(o.km(dt.date(2026, 1, 1)), 1000.0))
    check("標本より後も外挿しない", near(o.km(dt.date(2027, 1, 1)), 1100.0))
    check("span", near(o.span_km, 100.0) and o.span_days == 10)
    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / "odo.csv"
        p.write_text("# コメント行は飛ばす\nday,odometer_km\n"
                     "2026-04-01,1000.0\n2026-04-11,1100.0\n", encoding="utf-8")
        o2 = sfw.Odometer.from_csv(p)
    check("CSV から読める（# 行を飛ばす）", near(o2.km(dt.date(2026, 4, 6)), 1050.0))


def test_segments() -> None:
    print("\n[5] イベントで期間を割る")
    days = [f"2026-0{m}-0{d}" for m in (4, 5, 6) for d in (1, 2, 3, 4)]
    import sf_wear_trend as swt
    segs = swt.segments_from_events(days, ["2026-05-02"])
    check("2 区間に割れる", len(segs) == 2, str(segs))
    check("前の区間はイベント直前で終わる", segs[0][1] == "2026-05-01", str(segs[0]))
    check("後の区間はイベント当日を捨てる", segs[1][0] == "2026-05-03", str(segs[1]))
    check("イベントが無ければ 1 区間",
          len(swt.segments_from_events(days, [])) == 1)
    check("短すぎる区間は落とす",
          swt.segments_from_events(["2026-04-01", "2026-04-02"], []) == [])


def test_delta_frozen() -> None:
    print("\n[6] Δ の凍結検出（母集団バグ）")
    frozen = {"g1": {f"2026-04-{d:02d}": {"delta": -0.001} for d in range(1, 10)}}
    moving = {"g1": {f"2026-04-{d:02d}": {"delta": -0.001 * d} for d in range(1, 10)}}
    check("全日同値を検出する", sfw.delta_is_frozen(frozen)["g1"]["frozen"])
    check("動いていれば検出しない", not sfw.delta_is_frozen(moving)["g1"]["frozen"])
    one = {"g1": {"2026-04-01": {"delta": -0.001}}}
    check("1 日しか無ければ凍結と言わない", not sfw.delta_is_frozen(one)["g1"]["frozen"])


def _mk_campaign(td: Path, *, verdicts=None, p2=None) -> Path:
    """合成のキャンペーン作業ディレクトリ（passes.csv / run.json / road_state.json）。"""
    camp = td / "camp"
    (camp / "runs" / "g1").mkdir(parents=True)
    (camp / "sections").mkdir(parents=True)
    rows = [("0401_100000", "2026-04-01", "sf_a", 0.9980),
            ("0401_110000", "2026-04-01", "sf_a", 0.9982),
            ("0402_100000", "2026-04-02", "sf_a", 0.9975)]
    head = "run_id,section_id,found,x_hat_regress_arc,ndt_long_mean,v_mean\n"
    for rid, day, sec, x in rows:
        (camp / "runs" / "g1" / f"{rid}.passes.csv").write_text(
            head + f"{rid},{sec},True,{x},0.01,9.5\n"
                   f"{rid},sf_skip,False,,,\n", encoding="utf-8")
        (camp / "runs" / "g1" / f"{rid}.run.json").write_text(
            json.dumps({"run_id": rid,
                        "p2_verdict": (p2 or {}).get(rid, True)}), encoding="utf-8")
    (camp / "road_state.json").write_text(json.dumps({"runs": {
        rid: {"group": "g1", "day": day, "mid": f"{day}T{rid[5:7]}:00",
              "temp_c": 20.0 + i, "verdict": (verdicts or {}).get(rid, "乾")}
        for i, (rid, day, _, _) in enumerate(rows)}}, ensure_ascii=False),
        encoding="utf-8")
    (camp / "sections" / "sections_g1.yaml").write_text(
        "sections:\n  - section_id: sf_a\n    length_m: 120.0\n", encoding="utf-8")
    return camp


def test_load() -> None:
    print("\n[7] 読み込みとフィルタ")
    with tempfile.TemporaryDirectory() as t:
        td = Path(t)
        camp = _mk_campaign(td)
        ps = sfw.load_passes(camp)
        check("found=False の行を読まない", len(ps) == 3, str(len(ps)))
        check("区間長を読む", sfw.section_lengths(camp) == {"sf_a": 120.0})
        check("日が付く", sorted({p.day for p in ps}) == ["2026-04-01", "2026-04-02"])
        dm = sfw.daily_means(ps, section="sf_a")
        check("日平均", near(dm[0][1], 0.9981) and dm[0][2] == 2, str(dm))
        check("QC 列が入る", ps[0].qc.get("v_mean") == 9.5)
    with tempfile.TemporaryDirectory() as t:
        camp = _mk_campaign(Path(t), verdicts={"0402_100000": "雨中"})
        check("雨中を既定で落とす", len(sfw.load_passes(camp)) == 2)
        check("--road-policy all 相当で残る",
              len(sfw.load_passes(camp, keep_verdicts=None)) == 3)
    with tempfile.TemporaryDirectory() as t:
        # **ここが 2026-10-09 の是正点。** 以前の `WET_VERDICTS = ("雨中",)` では
        # ウェットが主集計に残り、経時トレンドだけ判定系と母集団が違っていた。
        camp = _mk_campaign(Path(t), verdicts={"0402_100000": "ウェット"})
        check("ウェットを既定で落とす（判定系と同じ）", len(sfw.load_passes(camp)) == 2)
        check("all なら残る", len(sfw.load_passes(camp, keep_verdicts=None)) == 3)
    with tempfile.TemporaryDirectory() as t:
        camp = _mk_campaign(Path(t), verdicts={"0402_100000": "要注意"})
        check("要注意は default では残る", len(sfw.load_passes(camp)) == 3)
        check("要注意は strict では落ちる",
              len(sfw.load_passes(
                  camp, keep_verdicts=sfw.keep_verdicts_for("strict"))) == 2)
    with tempfile.TemporaryDirectory() as t:
        # 路面判定が無い走行は落とさない（`--road-state` を通していないキャンペーン）。
        # 日付は `road_state.json` が無いと `run_meta.json` からしか取れないので、
        # ここだけ bags/ 側を生やす。
        camp = _mk_campaign(Path(t))
        (camp / "road_state.json").unlink()
        for rid, day in (("0401_100000", "2026-04-01"), ("0401_110000", "2026-04-01"),
                         ("0402_100000", "2026-04-02")):
            d = camp / "bags" / day / rid
            d.mkdir(parents=True)
            (d / "run_meta.json").write_text(
                json.dumps({"run_id": rid, "day": day}), encoding="utf-8")
        check("路面判定が無ければ絞らない", len(sfw.load_passes(camp)) == 3,
              str(len(sfw.load_passes(camp))))


def test_road_policy() -> None:
    print("\n[7b] 路面方針は判定系 (sfagg.decide) と同じ語彙")
    from sfagg.decide import DRY_VERDICTS
    check("default は decide と同一", sfw.keep_verdicts_for("default") == DRY_VERDICTS["default"])
    check("strict は decide と同一", sfw.keep_verdicts_for("strict") == DRY_VERDICTS["strict"])
    check("all は絞らない", sfw.keep_verdicts_for("all") is None)
    check("未知の方針は弾く", _raises(lambda: sfw.keep_verdicts_for("wet")))
    check("見出し表示", sfw.road_label("default") == "default（乾・要注意）",
          sfw.road_label("default"))
    check("判定なしは落とさない", sfw.in_road_policy(None, ("乾",)))
    check("all は何でも通す", sfw.in_road_policy("雨中", None))


def _raises(fn) -> bool:
    try:
        fn()
    except ValueError:
        return True
    return False
    with tempfile.TemporaryDirectory() as t:
        camp = _mk_campaign(Path(t), p2={"0402_100000": False})
        check("P2 不合格を既定で落とす", len(sfw.load_passes(camp)) == 2)
        check("--no-p2 相当で残る",
              len(sfw.load_passes(camp, require_p2=False)) == 3)


def test_within_day() -> None:
    print("\n[8] 日内モデルは区間ごとに中心化する")
    base = dt.datetime(2026, 4, 1, 9, 0)
    # 気温は経過時間と **完全には相関させない**（完全共線だと 2 変数回帰が解けない）。
    temps = [20.0, 21.5, 20.8, 22.4, 21.9, 23.1]
    ps = []
    for sec, off in (("sf_a", 0.0), ("sf_b", 0.004)):     # 区間間に 0.4% のオフセット
        for i, t in enumerate(temps):
            ps.append(sfw.Pass(run_id=f"r{sec}{i}", group="g1", section_id=sec,
                               day="2026-04-01", mid=base + dt.timedelta(hours=i),
                               x_hat=0.998 + off + 0.0001 * i, temp_c=t,
                               verdict="乾", p2=True, vehicle=None, map_version=None,
                               qc={}))
    m = sfw.within_day(ps)
    check("区間間オフセットが残差に漏れない", m["both"]["resid_sd"] < 1e-6,
          f"resid_sd={m['both']['resid_sd']:.2e}")
    check("経過時間の係数が出る",
          near(m["both"]["elapsed"].slope, 0.0001 / 60.0, 1e-9),
          str(m["both"]["elapsed"].slope))
    check("n は通過の数", m["n"] == 12, str(m["n"]))


def test_temp_correction() -> None:
    """通過ごとの気温補正（2026-10-14）。

    **補正しないと摩耗の傾きが取れない。** 季節昇温 × βT が摩耗と同じ大きさで
    逆符号に乗るので、生のままだと前半が公称摩耗と逆向きに出る
    （`wear_slope_temperature_confound.md` §4）。

    ここで押さえる静かな間違い:
      - **日平均に当ててしまう。** 1 日の中で通過数が違うと重みが変わる（§4.1）
      - **気温が無い通過を素通しする。** 補正済みと未補正が混ざった列になる
      - **T_ref が傾きに効く実装にしてしまう。** 定数シフトなので効いてはいけない
    """
    print("\n[9] 気温補正（通過ごと）")

    def mk(day, hour, x, t, sec="sf_044"):
        return sfw.Pass(run_id=f"{day}_{hour}", group="g1", section_id=sec, day=day,
                        mid=dt.datetime(2026, 4, 1, hour), x_hat=x, temp_c=t,
                        verdict="乾", p2=True, vehicle=None, map_version=None, qc={})

    beta = 1e-4          # +0.1 %/10K
    ps = [mk("2026-04-01", 10, 0.9980, 10.0), mk("2026-04-01", 14, 0.9982, 30.0)]
    out, miss = sfw.apply_temp_correction(ps, beta, 20.0)
    check("x̂ − βT(T − T_ref) を当てる",
          near(out[0].x_hat, 0.9980 - beta * (10.0 - 20.0))
          and near(out[1].x_hat, 0.9982 - beta * (30.0 - 20.0)))
    check("落とした走行は無い", miss == [])
    check("他のフィールドは変わらない",
          out[0].run_id == ps[0].run_id and out[0].temp_c == ps[0].temp_c
          and out[0].verdict == ps[0].verdict)
    check("元の通過を壊さない（frozen dataclass の複製）", near(ps[0].x_hat, 0.9980))

    # **気温が無い通過は落とす**（補正済みと未補正を混ぜない）
    out2, miss2 = sfw.apply_temp_correction(ps + [mk("2026-04-02", 10, 0.9981, None)],
                                            beta, 20.0)
    check("気温が無い通過は落ちる", len(out2) == 2 and miss2 == ["2026-04-02_10"])

    # **T_ref は傾きに効かない**（定数シフト）
    # 10 日ごとに +10 K。βT = +0.1 %/10K なら補正量は 10 日で 0.001 なので、
    # **生の上昇も 0.001/10 日**にすると補正でちょうど打ち消える。
    days = [("2026-04-01", 10.0), ("2026-04-11", 20.0), ("2026-04-21", 30.0)]
    raw = [mk(d, 10, 0.9980 + 0.001 * i, t) for i, (d, t) in enumerate(days)]
    sl = []
    for tref in (0.0, 20.0, 100.0):
        c, _ = sfw.apply_temp_correction(raw, beta, tref)
        dm = sfw.daily_means(c)
        f = sfw.ols([(d - dm[0][0]).days for d, _, _ in dm], [m for _, m, _ in dm])
        sl.append(round(f.slope, 15))
    check("T_ref を動かしても傾きは変わらない", len(set(sl)) == 1, str(sl))

    # **季節昇温を打ち消すこと**（+0.1 %/10K で 10 日ごとに +10 K なら、生の上昇が消える）
    c, _ = sfw.apply_temp_correction(raw, beta, 20.0)
    dm_raw, dm_c = sfw.daily_means(raw), sfw.daily_means(c)
    f_raw = sfw.ols([(d - dm_raw[0][0]).days for d, _, _ in dm_raw], [m for _, m, _ in dm_raw])
    f_c = sfw.ols([(d - dm_c[0][0]).days for d, _, _ in dm_c], [m for _, m, _ in dm_c])
    check("生は上昇している（気温と同じ向き）", f_raw.slope > 0, f"{f_raw.slope:+.3e}")
    check("補正後は上昇が消える", abs(f_c.slope) < 1e-9, f"{f_c.slope:+.3e}")


def main() -> int:
    test_ols()
    test_welch()
    test_identity()
    test_odometer()
    test_segments()
    test_delta_frozen()
    test_load()
    test_road_policy()
    test_within_day()
    test_temp_correction()
    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + " / ".join(_FAILED))
        return 1
    print("すべて通過")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
