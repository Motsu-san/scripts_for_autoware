#!/usr/bin/env python3
"""sfagg.campaign と sf_campaign.py の自己テスト (実装 #13)。

合成の yaml / 状態 / ファイル名だけで回す。bag も地図も webauto も要らない。

無人で数カ月回すので、**静かに間違う**経路をここで押さえる:

    - **1 走行が複数ファイルに分かれる。** `pull-filtered-rosbag` は 1 回 = 1 ファイルで
      80 GB の上限があるため、1 回の走行が複数回の要求に割れる。これを 1 本ずつ
      別の走行として Stage 1 に渡すと、**区間の通過がファイルの境界で消える**
      (07-30 の 2 ファイルで実際に踏んだ)。時刻の連続性でまとめ直す
    - **`--redo` が何もしないこと。** state を消すだけだと各段の「出力があれば skip」で
      黙って飛ばされる。頼んだやり直しが起きないのが一番たちが悪い
    - **80 GB 上限の切り方**。本数を間違えると要求が丸ごと失敗する
    - **日付の範囲と区間定義日の切り分け**。区間を選んだ日をベースラインに使うと
      選択の偏りが入る
    - log-file search の JSON スキーマが変わったとき、**黙ってゼロ件にしない**

    python3 test_sfagg_campaign.py
"""

from __future__ import annotations

import datetime as dt
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import campaign as camp  # noqa: E402

HERE = Path(__file__).resolve().parent
_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


def write_config(tmp: Path, **over) -> Path:
    import yaml  # noqa: PLC0415

    doc = {
        "schema_version": 1, "name": "t", "project_id": "x2_dev",
        "vehicle_ids": ["veh-1"], "date_from": "2026-10-01", "date_to": "2026-10-05",
        "map_file": str(tmp / "map.osm"), "workspace": str(tmp / "ws"),
        "bootstrap": {"section_days": 2, "n_base": 3, "baseline_min_days": 2,
                      "groups": {"ne": ["sf_101"]}},
    }
    doc.update(over)
    doc = {k: v for k, v in doc.items() if v is not None or k in over}
    p = tmp / f"campaign_{len(list(tmp.glob('campaign_*.yaml')))}.yaml"
    p.write_text(yaml.safe_dump(doc, allow_unicode=True), encoding="utf-8")
    return p


def lf(vehicle: str, start: str, idx: int, gb: float = 11.6, **extra) -> dict:
    """log-file search の 1 件ぶん（実物と同じキー）。"""
    return {"id": f"{vehicle}-{start}-{idx}",
            "name": f"{vehicle}_{start}_p0900_{idx}.mcap",
            "uncompressed_file_size": int(gb * 1e9),
            "start_timestamp": extra.pop("start_timestamp", None),
            **extra}


# ---------------------------------------------------------------------------
def test_config(tmp: Path) -> None:
    print("\n[1] 設定の読み込みと日付の展開")
    cfg = camp.CampaignConfig.load(write_config(tmp))
    check("date_from/to を日の並びにする",
          cfg.days == ("2026-10-01", "2026-10-02", "2026-10-03",
                       "2026-10-04", "2026-10-05"), str(cfg.days))
    check("区間定義に使うのは先頭 K 日",
          cfg.section_days == ("2026-10-01", "2026-10-02"), str(cfg.section_days))
    # ★ 区間を選んだ走行をベースラインに使うと選択の偏りが入る (計画書 §フェーズ 2)。
    check("ベースラインに使えるのは K 日を外した残り",
          cfg.measurement_days == ("2026-10-03", "2026-10-04", "2026-10-05"),
          str(cfg.measurement_days))
    check("作業ディレクトリが 1 か所に閉じる",
          cfg.runs_dir.parent == cfg.workspace
          and cfg.state_path.parent == cfg.workspace)

    # 日の一覧指定・綴りの揺れ
    cfg2 = camp.CampaignConfig.load(
        write_config(tmp, days=["20261007", "2026-10-09"], date_from=None,
                     date_to=None))
    check("days は YYYYMMDD でも ISO でも受ける",
          cfg2.days == ("2026-10-07", "2026-10-09"), str(cfg2.days))

    for bad, why in (
            ({"name": None}, "name が無い"),
            ({"days": None, "date_from": None, "date_to": None}, "対象日が無い"),
            ({"date_from": "2026-10-05", "date_to": "2026-10-01"}, "日付が逆")):
        try:
            camp.CampaignConfig.load(write_config(tmp, **bad))
            check(f"不正な設定を弾く ({why})", False, "例外が出なかった")
        except (camp.CampaignError, ValueError):
            check(f"不正な設定を弾く ({why})", True)


def test_parse_console_url() -> None:
    """★ Console の URL から検索条件を取る。**複数 vehicle_id を落とさないこと。**"""
    print("\n[2a] Mobility Observer の URL のパース")
    u = ("https://console.mob.tier4.jp/projects/x2_dev/rosbag?viz=stream"
         "&from_ts=1774969200&to_ts=1791414451&live=false"
         "&query=project_id%3A%28x2_dev%29"
         "+vehicle_id%3A%28e14508f0-5cc8-410c-886b-23aea4a8d5d8"
         "%2C383ab402-f954-453c-bab7-3879184d1c0d%29"
         "+environment_id%3A%28ce963c1f-1ee9-4357-b0b6-00b6b6ae5984%29")
    got = camp.parse_console_url(u)
    check("project_id をパスから取る", got["project_id"] == "x2_dev", str(got.get("project_id")))
    # ★ 既存スクリプトの正規表現 `vehicle_id%3A%28([^%)]+)%29` は除外文字に `%` を
    #   含むので **`%2C` の手前で切れて 2 つ目を黙って捨てる**。その回帰。
    check("vehicle_id を **2 つとも** 取る",
          got["vehicle_ids"] == ["e14508f0-5cc8-410c-886b-23aea4a8d5d8",
                                 "383ab402-f954-453c-bab7-3879184d1c0d"],
          str(got.get("vehicle_ids")))
    check("environment_id を取る",
          got["webauto_environment_ids"] == ["ce963c1f-1ee9-4357-b0b6-00b6b6ae5984"])
    check("from_ts/to_ts を JST の日付にする",
          got["date_from"] == "2026-04-01" and got["date_to"] == "2026-10-08",
          f"{got.get('date_from')} .. {got.get('date_to')}")
    # デコード済みの URL でも読める。
    import urllib.parse
    check("デコード済みの URL でも読める",
          camp.parse_console_url(urllib.parse.unquote(u))["vehicle_ids"]
          == got["vehicle_ids"])
    check("URL でなければ空", camp.parse_console_url("not a url") == {})


def test_sessions() -> None:
    """★ log-file を走行 (録画セッション) にまとめる。"""
    print("\n[2] log-file を走行にまとめる")
    V = "e14508f0-5cc8-410c-886b-23aea4a8d5d8"
    # 同じ走行の 12 分割 + 別の走行 2 分割。**index が 2 桁に乗る**ところが肝。
    entries = ([lf(V, "2026-07-30-16-06-37", i) for i in range(12)]
               + [lf(V, "2026-07-30-17-30-00", i) for i in range(2)])
    got = camp.group_log_files(entries)
    check("session key で 2 走行に分かれる", len(got) == 2, str(len(got)))
    check("run_id は session key の開始時刻から",
          [s.run_id for s in got] == ["0730_160637", "0730_173000"],
          str([s.run_id for s in got]))
    # ★ 名前の辞書順だと p0900_10 が p0900_2 の前に来る (既存のバグ)。
    check("走行内は split_index 昇順 (辞書順ではない)",
          got[0].indices == tuple(range(12)), str(got[0].indices))
    check("入力の順に依存しない",
          [s.run_id for s in camp.group_log_files(list(reversed(entries)))]
          == [s.run_id for s in got])
    check("走行間は開始時刻順", got[0].start < got[1].start)
    # ★ run_id は **要求の範囲ではなく録画開始**から決まる。
    sub = camp.group_log_files([lf(V, "2026-07-30-16-06-37", i) for i in (7, 8)])
    check("途中の分割だけでも run_id は録画開始時刻",
          sub[0].run_id == "0730_160637", sub[0].run_id)
    check("サイズの合計が出る",
          abs(got[0].total_bytes - 12 * 11.6e9) < 1e6, f"{got[0].total_bytes:,}")
    # 時刻の読めない名前も落とさない (勝手に他の走行へ混ぜない)。
    odd = camp.group_log_files([{"id": "z", "name": "weird.mcap",
                                 "uncompressed_file_size": 1}])
    check("時刻の読めない名前は単独の走行", len(odd) == 1 and odd[0].start is None)


def test_session_requests() -> None:
    """★ 走行の中だけで、サイズを基準に切る。"""
    print("\n[3] 要求の組み立て (走行をまたがない / サイズで切る)")
    V, W = "veh-A", "veh-B"
    sa = camp.group_log_files([lf(V, "2026-07-30-10-00-00", i) for i in range(4)])[0]
    sb = camp.group_log_files([lf(W, "2026-07-30-11-00-00", i) for i in range(4)])[0]

    # ★ 走行境界をまたがない: 2 走行で各 1 本当たっても、要求は走行ごとに分かれる。
    ra = camp.session_requests(sa, [sa.entries[1]["id"]])
    rb = camp.session_requests(sb, [sb.entries[1]["id"]])
    check("走行ごとに別の要求になる (まとめない)",
          len(ra) == 1 and len(rb) == 1
          and not (set(ra[0]) & set(rb[0])), f"{ra} / {rb}")
    check("当たりの前後 1 本を足す", len(ra[0]) == 3, str(len(ra[0])))
    # ★ 前後 1 本は **その走行の範囲にクリップ**される (別走行を拾わない)。
    r0 = camp.session_requests(sa, [sa.entries[0]["id"]])
    check("先頭が当たっても前の走行を拾わない", len(r0[0]) == 2, str(len(r0[0])))
    r3 = camp.session_requests(sa, [sa.entries[3]["id"]])
    check("末尾が当たっても次の走行を拾わない", len(r3[0]) == 2, str(len(r3[0])))
    check("当たり無しなら要求ゼロ", camp.session_requests(sa, []) == [])
    check("hit_ids=None なら全分割", len(camp.session_requests(sa, None)[0]) == 4)

    # ★ サイズで切る。11.6 GB x 9 = 104.4e9 B。78 GiB = 83.75e9 B。
    big = camp.group_log_files([lf(V, "2026-08-01-10-00-00", i)
                                for i in range(9)])[0]
    reqs = camp.session_requests(big, None)
    check("80 GiB を超える走行は走行の中で割れる", len(reqs) == 2, str([len(r) for r in reqs]))
    tot = [sum(11.6e9 for _ in r) for r in reqs]
    check("どの要求も上限を超えない",
          all(t <= camp.DEFAULT_MAX_REQUEST_BYTES for t in tot),
          str([f"{t/2**30:.1f} GiB" for t in tot]))
    check("分割を取りこぼさない", sum(len(r) for r in reqs) == 9)
    check("max_bytes=None なら 1 要求",
          len(camp.session_requests(big, None, max_bytes=None)) == 1)
    # **本数では切らない**: 小さいファイルなら 9 本でも 1 要求に入る。
    small = camp.group_log_files([lf(V, "2026-08-02-10-00-00", i, gb=1.0)
                                  for i in range(9)])[0]
    check("小さい分割なら 9 本でも 1 要求 (本数で切っていない)",
          len(camp.session_requests(small, None)) == 1)

    # 穴埋め: 飛び飛びの分割を結合すると時間ギャップができるので、小さい穴は埋める。
    holed = camp.group_log_files([lf(V, "2026-08-03-10-00-00", i)
                                  for i in range(8)])[0]
    hits = [holed.entries[1]["id"], holed.entries[5]["id"]]
    got = camp.session_requests(holed, hits, pad=1, fill_holes=2)
    idx = sorted(int(i.rsplit("-", 1)[1]) for r in got for i in r)
    check("2 本以下の穴は埋めて連続にする", idx == list(range(0, 7)), str(idx))
    got0 = camp.session_requests(holed, hits, pad=1, fill_holes=0)
    idx0 = sorted(int(i.rsplit("-", 1)[1]) for r in got0 for i in r)
    check("fill_holes=0 なら埋めない", idx0 == [0, 1, 2, 4, 5, 6], str(idx0))

    # 単独で上限を超える分割は、要求に入れる前に名指しする。
    huge = camp.group_log_files([lf(V, "2026-08-04-10-00-00", 0, gb=200.0)])[0]
    check("単独で上限超えの分割を見つける",
          len(camp.oversize_entries(huge, camp.DEFAULT_MAX_REQUEST_BYTES)) == 1)
    check("上限なしなら名指ししない", camp.oversize_entries(huge, None) == [])


def test_session_integrity() -> None:
    """★ 分割の欠けの 2 種類を区別する。"""
    print("\n[3b] 分割の欠け (間引き vs 取りこぼし)")
    V = "veh-A"
    win_from = dt.datetime(2026, 7, 30, 0, 0)
    win_to = dt.datetime(2026, 7, 30, 23, 59, 59)

    full = camp.group_log_files([lf(V, "2026-07-30-10-00-00", i) for i in range(5)])[0]
    g = camp.session_integrity(full, win_from, win_to)
    check("連続していれば穴なし", g["holes"] == [] and not g["head_missing"])

    # 内部の穴 = サーバ側の取りこぼし (異常)。
    holed = camp.group_log_files([lf(V, "2026-07-30-10-00-00", i)
                                  for i in (0, 1, 3, 4)])[0]
    check("内部の穴は異常として出る",
          camp.session_integrity(holed, win_from, win_to)["holes"] == [2])

    # first > 0 かつ録画開始が窓より前 -> 日またぎ (正常)。
    late = camp.group_log_files([lf(V, "2026-07-29-23-50-00", i)
                                 for i in (3, 4, 5)])[0]
    g2 = camp.session_integrity(late, win_from, win_to)
    check("録画が窓より前に始まっていれば clipped (正常)",
          g2["clipped_head"] and not g2["head_missing"], str(g2))

    # first > 0 なのに録画開始が窓の中 -> 異常。
    mid = camp.group_log_files([lf(V, "2026-07-30-10-00-00", i)
                                for i in (3, 4, 5)])[0]
    g3 = camp.session_integrity(mid, win_from, win_to)
    check("窓の中なのに split 0 が無ければ異常",
          g3["head_missing"] and not g3["clipped_head"], str(g3))

    # ★ 末尾の欠けは原理的に区別できない。「できない」ことを固定する。
    check("末尾の欠けは判定を主張しない (録画長が分からない)",
          camp.session_integrity(full)["clipped_tail"] is None)


def test_identity() -> None:
    """★ 期間を通じた同一性。**変化は記録するが止めない。**"""
    print("\n[3c] 期間を通じた同一性の監視")
    base_rows = [lf("veh-1", "2026-07-30-10-00-00", 0,
                    area_map_version_id="2231-A", autoware_version="beta/v4.4",
                    catalog_id="cat-1", environment_id="env-1", vehicle_id="veh-1",
                    firmware_release_id="fw-1")]
    base = camp.identity_of(base_rows)
    check("監視項目を集合で取る",
          base["area_map_version_id"] == ["2231-A"]
          and base["vehicle_id"] == ["veh-1"], str(base))
    check("変化なしなら空", camp.compare_identity(base, base) == [])

    # ★ firmware_release_id は **日ごとに変わる**ので監視しない (毎日課題が出てはいけない)。
    fw = camp.identity_of([dict(base_rows[0], firmware_release_id="fw-2")])
    check("firmware_release_id が変わっても課題にしない",
          camp.compare_identity(base, fw) == [], str(camp.compare_identity(base, fw)))
    check("ただし記録はする", fw["firmware_release_id"] == ["fw-2"])
    check("WATCH_KEYS に firmware は入らない",
          "firmware_release_id" not in camp.WATCH_KEYS)

    # 地図版が変わったら記録する。
    mapchg = camp.identity_of([dict(base_rows[0], area_map_version_id="2231-B")])
    lines = camp.compare_identity(base, mapchg)
    check("地図版の変化を検出する",
          len(lines) == 1 and "area_map_version_id" in lines[0], str(lines))
    # 車両 ID の切り替わりも検出する (記録するが止めない)。
    vchg = camp.identity_of([dict(base_rows[0], vehicle_id="veh-2")])
    check("車両 ID の切り替わりを検出する",
          any("vehicle_id" in x for x in camp.compare_identity(base, vchg)))

    # 地図版のクライアント側フィルタ (サーバ側に手段が無いので唯一の防波堤)。
    rows = [lf("v", "2026-08-04-10-00-00", 0, area_map_version_id="2231-A"),
            lf("v", "2026-08-04-11-00-00", 0, area_map_version_id="2231-B")]
    keep, drop = camp.filter_by_map_version(rows, "2231-A")
    check("期待と違う地図版を落とす (1 日の中で混ざる日がある)",
          len(keep) == 1 and len(drop) == 1
          and keep[0]["area_map_version_id"] == "2231-A")
    check("期待値が無ければ全部通す",
          len(camp.filter_by_map_version(rows, None)[0]) == 2)


def test_search_json() -> None:
    print("\n[4] log-file search の JSON")
    doc = {"log_files": [
        {"id": "a", "log_file_name": "x_2026-10-01-10-00-00_p0900_0.mcap",
         "start_timestamp": "2026-10-01T10:00:00Z", "autoware_version": "1.2.3",
         "area_map_version_id": "m1", "firmware_release_id": "f1"},
        {"id": "b", "file_name": "y.mcap"},
        {"id": "", "log_file_name": "no-id.mcap"},
    ], "next_page_token": "tok"}
    got, token = camp.parse_search_json(json.dumps(doc))
    check("id と名前がそろった行だけ取る", len(got) == 2, str(len(got)))
    check("次ページのトークンを返す", token == "tok")
    check("file_name でも log_file_name でも読む",
          {e["name"] for e in got} >= {"y.mcap"})
    # 設計 §6.4 (b): 版の 3 項目を取得日ごとに残す。
    check("版の 3 項目を拾う",
          got[0]["autoware_version"] == "1.2.3"
          and got[0]["area_map_version_id"] == "m1"
          and got[0]["firmware_release_id"] == "f1")
    check("トークンが無ければ空", camp.parse_search_json(
        json.dumps({"log_files": []}))[1] == "")
    # ★ スキーマが変わったら黙ってゼロ件にせず止める。
    for bad in ('{"items": []}', "not json", "[]"):
        try:
            camp.parse_search_json(bad)
            check(f"壊れた JSON を弾く ({bad[:12]})", False, "例外が出なかった")
        except camp.CampaignError:
            check(f"壊れた JSON を弾く ({bad[:12]})", True)


def test_state(tmp: Path) -> None:
    print("\n[5] 状態と再開")
    p = tmp / "state_t.json"
    st = camp.CampaignState.load(p)
    check("無ければ空で始まる", st.doc["days"] == {} and st.doc["phases"] == {})
    st.record("2026-10-01", "extract", camp.OK, rc=0, outputs=["a.csv"], elapsed_s=1.5)
    st.save()
    back = camp.CampaignState.load(p)
    check("書いて読める", back.status("2026-10-01", "extract") == camp.OK)
    check("done は ok / skip のとき真",
          back.done("2026-10-01", "extract")
          and not back.done("2026-10-01", "aggregate"))
    back.record("2026-10-01", "aggregate", camp.SKIPPED)
    check("skip も done 扱い", back.done("2026-10-01", "aggregate"))
    check("--redo で 1 ステップだけ消せる",
          back.clear("2026-10-01", "extract")
          and not back.done("2026-10-01", "extract")
          and back.done("2026-10-01", "aggregate"))
    check("日ごと消せる", back.clear("2026-10-01")
          and not back.done("2026-10-01", "aggregate"))
    check("無い日を消しても落ちない", back.clear("2026-12-31") is False)
    # 壊れた state は黙って無視せず止める (再開の判断材料が嘘になるため)。
    p.write_text("{ broken", encoding="utf-8")
    try:
        camp.CampaignState.load(p)
        check("壊れた state を弾く", False, "例外が出なかった")
    except camp.CampaignError:
        check("壊れた state を弾く", True)


def test_selection() -> None:
    print("\n[6] --days / --until / --from-step / --redo の解釈")
    days = ("2026-10-01", "2026-10-02", "2026-10-03")
    check("既定は全部", camp.select_days(days) == list(days))
    check("--days で絞る",
          camp.select_days(days, ["2026-10-02"]) == ["2026-10-02"])
    check("--days は glob も受ける",
          camp.select_days(days, ["2026-10-0[13]"]) == ["2026-10-01", "2026-10-03"])
    check("--until で切る",
          camp.select_days(days, None, "2026-10-02") == ["2026-10-01", "2026-10-02"])
    check("対象日の順序は保つ",
          camp.select_days(days, ["2026-10-03", "2026-10-01"])
          == ["2026-10-01", "2026-10-03"])
    try:
        camp.select_days(days, ["2026-11-01"])
        check("対象外の日を弾く", False, "例外が出なかった")
    except camp.CampaignError:
        check("対象外の日を弾く", True)

    check("--from-step は以降だけ",
          camp.steps_from("road") == ["road", "sigma", "decide", "report", "cleanup"])
    check("既定は 9 ステップ全部", camp.steps_from(None) == list(camp.DAY_STEPS))
    try:
        camp.steps_from("nope")
        check("知らないステップを弾く", False, "例外が出なかった")
    except camp.CampaignError:
        check("知らないステップを弾く", True)
    check("--redo DAY:STEP", camp.parse_redo("20261001:decide")
          == ("2026-10-01", "decide"))
    check("--redo DAY (全ステップ)", camp.parse_redo("2026-10-01")
          == ("2026-10-01", None))
    check("--redo は立ち上げ段も取れる",
          camp.parse_redo("2026-10-01:sections") == ("2026-10-01", "sections"))


def test_issues(tmp: Path) -> None:
    print("\n[7] issues.jsonl (課題出しがこのキャンペーンの目的)")
    p = tmp / "issues_t.jsonl"
    log = camp.IssueLog(p)
    log.add("2026-10-01", "download", "download_fail", "exit=1")
    log.add("2026-10-01", "extract", "missing_topic", "ndt が無い", run_id="r1")
    log.add("2026-10-02", "download", "download_fail", "exit=2")
    check("追記される", len(log.read()) == 3)
    check("集計できる", log.histogram() == {"download_fail": 2, "missing_topic": 1},
          str(log.histogram()))
    check("追加の情報も残る",
          any(r.get("run_id") == "r1" for r in log.read()))
    # ★ 知らない kind を黙って受けると --status の集計から漏れる。
    try:
        log.add("2026-10-01", "x", "typo_kind", "")
        check("未知の kind を弾く", False, "例外が出なかった")
    except camp.CampaignError:
        check("未知の kind を弾く", True)
    dry = camp.IssueLog(tmp / "none.jsonl", dry_run=True)
    dry.add("2026-10-01", "download", "disk_low", "x")
    check("--dry-run では書かない",
          not (tmp / "none.jsonl").exists() and len(dry.read()) == 1)


def test_baseline_gate() -> None:
    print("\n[8] ベースラインの凍結条件")
    runs = [{"run_id": f"r{i}", "day": "2026-10-03", "verdict": "乾", "p2": True}
            for i in range(7)]
    ok, why = camp.baseline_ready(runs, 7, 2)
    check("本数が足りても単日なら凍結しない", not ok, why)
    runs[0]["day"] = "2026-10-04"
    check("別日が入れば凍結できる", camp.baseline_ready(runs, 7, 2)[0])
    wet = [dict(r, verdict="雨中") for r in runs]
    check("雨中の走行は数えない", not camp.baseline_ready(wet, 7, 2)[0])
    check("要注意は数える (既定の方針)",
          camp.baseline_ready([dict(r, verdict="要注意") for r in runs], 7, 2)[0])
    ng = [dict(r, p2=False) for r in runs]
    check("P2 不合格は数えない", not camp.baseline_ready(ng, 7, 2)[0])


def test_argv(tmp: Path) -> None:
    print("\n[9] webauto に渡す argv")
    cfg = camp.CampaignConfig.load(write_config(tmp))
    a = camp.search_argv(cfg, "2026-10-01")
    check("検索は JSON で受ける", "--output" in a and a[a.index("--output") + 1] == "json")
    check("日の範囲は JST", "2026-10-01T00:00:00+09:00" in a
          and "2026-10-01T23:59:59+09:00" in a)
    check("車両で絞る", cfg.vehicle_ids[0] in a)
    # ★ 複数の車両をカンマ区切りで渡す (ID が変わっても同じ車両として追う)。
    cfg_multi = camp.CampaignConfig.load(
        write_config(tmp, vehicle_ids=["veh-1", "veh-2"],
                     webauto_environment_ids=["env-1"]))
    am = camp.search_argv(cfg_multi, "2026-10-01")
    check("車両を複数渡せる", "veh-1,veh-2" in am, str([x for x in am if "veh" in x]))
    check("走行サイトで絞る (サーバ側)",
          "--environment-ids" in am and am[am.index("--environment-ids") + 1] == "env-1")
    check("環境の指定が無ければ --environment-ids を付けない",
          "--environment-ids" not in a)
    # 窓を前後に広げる (日またぎ走行を走行として見るため)。
    ap_ = camp.search_argv(cfg, "2026-10-01", pad_min=30)
    check("pad_min で検索窓が広がる",
          "2026-09-30T23:30:00+09:00" in ap_, str([x for x in ap_ if "T" in x]))
    # 単数 vehicle_id の後方互換。
    cfg_one = camp.CampaignConfig.load(
        write_config(tmp, vehicle_ids=None, vehicle_id="veh-single"))
    check("単数 vehicle_id も受ける (後方互換)",
          cfg_one.vehicle_ids == ("veh-single",), str(cfg_one.vehicle_ids))
    b = camp.search_argv(cfg, "2026-10-01", bbox=(139.7, 35.6, 139.8, 35.7))
    check("bbox を渡せる", "--geo-bbox" in b
          and b[b.index("--geo-bbox") + 1].count(",") == 3,
          b[b.index("--geo-bbox") + 1] if "--geo-bbox" in b else "")
    check("ページトークンを渡せる",
          "--page-token" in camp.search_argv(cfg, "2026-10-01", "tok"))

    pull = camp.pull_argv(cfg, ["a", "b"], tmp / "dest")
    check("log-file-ids はカンマ区切り", "a,b" in pull)
    check("SF 用のトピックを渡す",
          "/localization/pose_estimator/pose_with_covariance"
          in pull[pull.index("--topics") + 1])
    check("ndt 再構成の材料が入っている",
          "/localization/pose_estimator/initial_pose_with_covariance"
          in pull[pull.index("--topics") + 1])
    check("オドメーターと適用 SF も取る",
          "/j6/can/status/t2_status" in pull[pull.index("--topics") + 1]
          and "/sensing/vehicle_velocity_converter/twist_with_covariance"
          in pull[pull.index("--topics") + 1])


def test_cli_dry_run(tmp: Path) -> None:
    """★ `--dry-run` は 9 ステップ全部の計画を出すこと (計画書 §検証 3)。"""
    print("\n[10] CLI --dry-run")
    cfg_path = write_config(tmp)
    r = subprocess.run(
        [sys.executable, str(HERE / "sf_campaign.py"), "--config", str(cfg_path),
         "--dry-run", "--days", "2026-10-03"],
        capture_output=True, text=True, cwd=HERE)
    check("exit 0", r.returncode == 0, r.stderr[-300:])
    out = r.stdout
    for step, token in (("weather", "fetch_jma_weather.py"),
                        ("download", "pull-filtered-rosbag"),
                        ("extract", "sf_extract_run.py"),
                        ("aggregate", "sf_aggregate_run.py"),
                        ("road", "phase_c_weather_join.py"),
                        ("sigma", "sf_sigma_run.py"),
                        ("decide", "sf_decide.py")):
        check(f"  {step} の計画が出る", token in out, token)
    check("判定に --apply が入らない (dry-run 固定)", "--apply" not in out)
    check("何も実行していない (作業ディレクトリに runs が無い)",
          not any((tmp / "ws" / "runs").glob("*/*.run.json")))
    check("--dry-run では issues.jsonl を書かない",
          not (tmp / "ws" / "issues.jsonl").exists())

    # --status は state が無くても落ちない。
    r2 = subprocess.run(
        [sys.executable, str(HERE / "sf_campaign.py"), "--config", str(cfg_path),
         "--status"], capture_output=True, text=True, cwd=HERE)
    check("--status が動く", r2.returncode == 0 and "完了 0 / 5 日" in r2.stdout,
          r2.stdout[-200:] + r2.stderr[-200:])


def test_run_dirs(tmp: Path) -> None:
    """★ 走行ディレクトリが走行の定義。**UUID の 1 段ネストを拾うこと。**"""
    print("\n[10b] 走行ディレクトリから Stage 1 の引数を作る")
    day = tmp / "bags" / "2026-07-30"
    # `pull-filtered-rosbag` の出力は $target_dir/$filtered_rosbag_id/{file_name}。
    # 1 走行が 2 要求に割れると UUID ディレクトリが 2 つできる。
    r1 = day / "0730_160637"
    (r1 / "uuid-bbb").mkdir(parents=True)
    (r1 / "uuid-aaa").mkdir(parents=True)
    # わざと UUID 順と時刻順を食い違わせる。
    (r1 / "uuid-bbb" / "filtered_v_2026-07-30-16-13-40_2026-07-30-16-14-40_p0900_0.mcap").touch()
    (r1 / "uuid-aaa" / "filtered_v_2026-07-30-16-06-40_2026-07-30-16-13-40_p0900_0.mcap").touch()
    r2 = day / "0730_173000"
    (r2 / "uuid-ccc").mkdir(parents=True)
    (r2 / "uuid-ccc" / "filtered_v_2026-07-30-17-30-00_2026-07-30-17-35-00_p0900_0.mcap").touch()

    got = camp.run_dirs_in_day(day)
    check("走行ごとにまとまる (UUID の 1 段ネストを拾う)",
          [r for r, _ in got] == ["0730_160637", "0730_173000"], str([r for r, _ in got]))
    check("1 走行 2 要求 -> ファイル 2 本", len(got[0][1]) == 2, str(len(got[0][1])))
    # ★ UUID 順ではなく **時刻順**。逆だと bagio の n_reordered が壊れる。
    check("ファイルは時刻順 (UUID 順ではない)",
          "16-06-40" in got[0][1][0].name and "16-13-40" in got[0][1][1].name,
          str([f.name[-30:] for f in got[0][1]]))
    check("run_id はディレクトリ名そのまま (ファイル名から読み直さない)",
          got[0][0] == "0730_160637")
    check("走行が無ければ空", camp.run_dirs_in_day(tmp / "nope") == [])
    # ★ 走行ディレクトリを --bag にそのまま渡すことはできない (bagio は非再帰)。
    from sfagg import bagio  # noqa: PLC0415
    try:
        bagio.resolve_bag_paths(str(r1))
        check("走行ディレクトリを --bag に直接渡せない (非再帰なので)", False,
              "例外が出なかった")
    except bagio.BagError:
        check("走行ディレクトリを --bag に直接渡せない (非再帰なので)", True)


def test_misc(tmp: Path) -> None:
    print("\n[11] その他")
    check("run_id は bag 名から MMDD_hhmmss",
          camp.run_id_from_bag("filtered_v_2026-07-30-16-06-40_2026-07-30-16-13-40_p0900_0.mcap")
          == "0730_160640")
    # 群の検出。
    d = tmp / "sec"
    d.mkdir(exist_ok=True)
    import yaml  # noqa: PLC0415
    (d / "sections_ne.yaml").write_text(
        yaml.safe_dump({"sections": [{"section_id": "sf_101"}]}), encoding="utf-8")
    (d / "sections_sw.yaml").write_text(
        yaml.safe_dump({"sections": [{"section_id": "sf_102"},
                                     {"section_id": "sf_103"}]}), encoding="utf-8")
    (d / "candidates.yaml").write_text(
        yaml.safe_dump({"sections": [{"section_id": "x"}]}), encoding="utf-8")
    g = camp.discover_groups(d)
    check("sections_<群>.yaml から群を拾う",
          g == {"ne": ["sf_101"], "sw": ["sf_102", "sf_103"]}, str(g))
    check("candidates.yaml は群として拾わない", "candidates" not in g)
    # 通過のあった群だけを返す。
    pc = tmp / "p.csv"
    pc.write_text("section_id,found\nsf_101,True\nsf_102,False\n", encoding="utf-8")
    check("通過のあった群だけ", camp.group_of_run(pc, g) == ["ne"],
          str(camp.group_of_run(pc, g)))
    check("passes.csv が無ければ空", camp.group_of_run(tmp / "nope.csv", g) == [])
    check("空き容量が読める", (camp.free_gb(tmp) or 0) > 0)
    check("読めないパスでは None", camp.free_gb("/nonexistent/xyz") is None)


def main() -> int:
    tmp = Path(tempfile.mkdtemp(prefix="campaign_test_"))
    try:
        test_config(tmp)
        test_parse_console_url()
        test_sessions()
        test_session_requests()
        test_session_integrity()
        test_identity()
        test_search_json()
        test_state(tmp)
        test_selection()
        test_issues(tmp)
        test_baseline_gate()
        test_argv(tmp)
        test_cli_dry_run(tmp)
        test_run_dirs(tmp)
        test_misc(tmp)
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
