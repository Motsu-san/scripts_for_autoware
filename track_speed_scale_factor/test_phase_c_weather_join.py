#!/usr/bin/env python3
"""phase_c_weather_join.py の自己テスト (実装 #13 / キャンペーン P5)。

合成の run.json / passes.csv と合成の気象 CSV だけで回す。実データは要らない。

ここで押さえるのは、キャンペーン (数カ月) に広げたときに**静かに間違う**経路:

    - **日付を run_id の綴りから作らない。** 以前は `"2026-07-" + rid[2:4]` で、
      年も月も 2026 年 7 月に固定されていた。10 月の走行が「2026-07-01」になり、
      気温の日ごと集計も降雨の同一日比較も壊れる (しかもエラーにならない)
    - **群を固定しない。** 以前は `("SW", "NE")` 直書きで、別名の群は表から
      黙って消えていた
    - 年またぎ・うるう日のような、日付を手で組むと落ちるところ

    python3 test_phase_c_weather_join.py
"""

from __future__ import annotations

import csv
import datetime as dt
import json
import shutil
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import phase_c_weather_join as wj  # noqa: E402

_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def write_run(d: Path, rid: str, when: dt.datetime, x_hat: float = 0.995,
              verdict: bool = True, span_s: float = 60.0) -> None:
    """`<rid>.run.json` と `<rid>.passes.csv` の組を作る。

    `when` は走行の中央時刻 (naive JST)。passes は 1 区間 1 通過。
    """
    d.mkdir(parents=True, exist_ok=True)
    (d / f"{rid}.run.json").write_text(json.dumps(
        {"run_id": rid, "p2_verdict": verdict, "x_hat_run": x_hat}), encoding="utf-8")
    mid_ns = int(when.replace(tzinfo=wj.JST).timestamp() * 1e9)
    half = int(span_s * 1e9 / 2)
    with (d / f"{rid}.passes.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["section_id", "found", "t_entry_ns", "t_exit_ns"])
        w.writerow(["sf_001", "True", mid_ns - half, mid_ns + half])


def write_weather(path: Path, start: dt.datetime, hours: int,
                  rain_at: dict[int, float] | None = None) -> None:
    """気象庁 CSV と同じ CP932・同じ列配置 (時刻, 気温, _, _, 降水量)。"""
    rain_at = rain_at or {}
    with path.open("w", encoding="cp932", newline="") as f:
        w = csv.writer(f)
        w.writerow(["ダウンロードした時刻：2026/10/07 00:00:00"])
        w.writerow([])
        for i in range(hours):
            t = start + dt.timedelta(hours=i)
            w.writerow([t.strftime("%Y/%m/%d %H:%M:%S"), "25.0", "8", "1",
                        f"{rain_at.get(i, 0.0)}", "8", "1"])


def test_parse_runs_args() -> None:
    print("\n[1] --runs GROUP=GLOB の解析")
    check("省略時は Phase C の 4 ソース",
          wj.parse_runs_args(None) == list(wj.DEFAULT_SOURCES))
    check("空リストでも既定", wj.parse_runs_args([]) == list(wj.DEFAULT_SOURCES))
    got = wj.parse_runs_args(["SW=a/*.json", "NE=b/*.json"])
    check("GROUP=GLOB を順に取る",
          got == [("SW", "a/*.json"), ("NE", "b/*.json")], str(got))
    check("glob に = が含まれていても群名だけを切る",
          wj.parse_runs_args(["G=x=y/*.json"]) == [("G", "x=y/*.json")])
    for bad in ("SWonly", "=glob/*.json"):
        try:
            wj.parse_runs_args([bad])
            check(f"不正な指定 {bad!r} を弾く", False, "例外が出なかった")
        except SystemExit:
            check(f"不正な指定 {bad!r} を弾く", True)


def test_day_from_passes(tmp: Path) -> None:
    """★ 日付を run_id の綴りではなく passes の通過時刻から取る。"""
    print("\n[2] 日付は passes.csv の通過時刻から取る (7 月固定のバグ)")
    d = tmp / "runs_a"
    cases = {
        # run_id,            実際の走行時刻          期待する日
        "1007_120000": (dt.datetime(2026, 10, 7, 12, 0), "2026-10-07"),
        "0101_093000": (dt.datetime(2027, 1, 1, 9, 30), "2027-01-01"),
        "0229_153000": (dt.datetime(2028, 2, 29, 15, 30), "2028-02-29"),
        # run_id の綴りと実時刻が食い違っていても、実時刻が勝つ
        "0721_100000": (dt.datetime(2026, 12, 24, 10, 0), "2026-12-24"),
    }
    for rid, (when, _) in cases.items():
        write_run(d, rid, when)
    rows = {r[1]: r for r in wj.load_runs([("G", str(d / "*.run.json"))])}
    check("全件読めた", len(rows) == len(cases), f"{len(rows)} / {len(cases)}")
    for rid, (when, want) in cases.items():
        got_day = rows[rid][2]
        check(f"  {rid} -> {want}", got_day == want, got_day)
        check(f"  {rid} の中央時刻", rows[rid][3] == when, str(rows[rid][3]))
    # 旧実装の綴り由来の日付 ("2026-07-" + rid[2:4]) に戻っていないこと。
    check("run_id の綴りから作った日付になっていない",
          all(rows[rid][2] != "2026-07-" + rid[2:4] for rid in cases))


def test_group_and_filters(tmp: Path) -> None:
    print("\n[3] 群の扱いと採否")
    d1, d2 = tmp / "g1", tmp / "g2"
    write_run(d1, "1001_100000", dt.datetime(2026, 10, 1, 10, 0))
    write_run(d1, "1001_110000", dt.datetime(2026, 10, 1, 11, 0), verdict=False)
    write_run(d2, "1001_120000", dt.datetime(2026, 10, 1, 12, 0))
    rows = wj.load_runs([("ALPHA", str(d1 / "*.run.json")),
                         ("BETA", str(d2 / "*.run.json"))])
    check("P2 不合格の走行は落ちる", len(rows) == 2, str([r[1] for r in rows]))
    check("任意の群名が通る", {r[0] for r in rows} == {"ALPHA", "BETA"})

    # passes.csv が無い run.json は飛ばす (例外にしない)。キャンペーンでは
    # 片方だけ残っている状態が起こりうる。
    (d2 / "1001_130000.run.json").write_text(
        json.dumps({"p2_verdict": True, "x_hat_run": 0.99}), encoding="utf-8")
    rows2 = wj.load_runs([("BETA", str(d2 / "*.run.json"))])
    check("passes.csv の無い run.json は飛ばす (落ちない)", len(rows2) == 1,
          str([r[1] for r in rows2]))

    # 通過が 1 つも無い passes.csv も飛ばす。
    write_run(d2, "1001_140000", dt.datetime(2026, 10, 1, 14, 0))
    (d2 / "1001_140000.passes.csv").write_text(
        "section_id,found,t_entry_ns,t_exit_ns\nsf_001,False,,\n", encoding="utf-8")
    rows3 = wj.load_runs([("BETA", str(d2 / "*.run.json"))])
    check("通過ゼロの走行も飛ばす", len(rows3) == 1, str([r[1] for r in rows3]))


def test_end_to_end(tmp: Path) -> None:
    """CLI を通して road_state が書けること (キャンペーンの日次処理 4 の形)。"""
    print("\n[4] CLI 通し — 10 月の走行で road_state を書く")
    d = tmp / "oct"
    # 10/05 に 3 本 (乾)、10/07 に 2 本 (直前に雨)。
    for i, h in enumerate((10, 12, 14)):
        write_run(d, f"1005_{h:02d}0000", dt.datetime(2026, 10, 5, h, 0),
                  x_hat=0.9950 + i * 1e-5)
    for i, h in enumerate((10, 12)):
        write_run(d, f"1007_{h:02d}0000", dt.datetime(2026, 10, 7, h, 0),
                  x_hat=0.9940 + i * 1e-5)
    wx = tmp / "jma_test.csv"
    # 10/03 00:00 から 120 h。10/07 の 09 時台 (index 105) に 3 mm の雨。
    write_weather(wx, dt.datetime(2026, 10, 3, 0, 0), 120, rain_at={105: 3.0})
    out = tmp / "road.json"
    rc = 0
    argv = sys.argv
    sys.argv = ["phase_c_weather_join.py", "--csv", str(wx),
                "--runs", f"CAMP={d}/*.run.json", "--write-road-state", str(out)]
    try:
        wj.main()
    except SystemExit as e:
        rc = e.code or 0
    finally:
        sys.argv = argv
    check("CLI が通る", rc == 0, str(rc))
    doc = json.loads(out.read_text(encoding="utf-8"))
    check("5 走行ぶん書かれた", len(doc["runs"]) == 5, str(len(doc["runs"])))
    days = {v["day"] for v in doc["runs"].values()}
    check("日付が 10 月になっている", days == {"2026-10-05", "2026-10-07"}, str(days))
    v5 = [v["verdict"] for k, v in doc["runs"].items() if k.startswith("1005")]
    v7 = [v["verdict"] for k, v in doc["runs"].items() if k.startswith("1007")]
    check("雨の無い日は乾", set(v5) == {"乾"}, str(v5))
    # 10/07 10 時は降雨終了 (09 時台の末尾 = 10:00) から 0 h、12 時は 2 h。
    check("雨の直後はウェット側に倒れる", "乾" not in v7, str(v7))
    check("群名が road_state に残る",
          {v["group"] for v in doc["runs"].values()} == {"CAMP"})


def main() -> int:
    tmp = Path(tempfile.mkdtemp(prefix="wjoin_test_"))
    try:
        test_parse_runs_args()
        test_day_from_passes(tmp)
        test_group_and_filters(tmp)
        test_end_to_end(tmp)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + ", ".join(_FAILED))
        return 1
    print("全項目 OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
