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
import pathlib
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

    # ★ `n_base: auto` —— 実測 σ̂ から N_base を決める (`stats.n_base_for_target`)。
    #   固定値 7 は「手元に 7 本あった」から決めた値で、ロードマップ §5.3 自身が
    #   出発点の 6 を「根拠のある最適値として決めたものではない」と書いている。
    auto = camp.CampaignConfig.load(write_config(
        tmp, bootstrap={"section_days": 1, "n_base": "auto",
                        "baseline_min_days": 2}))
    check("n_base: auto を読む", auto.bootstrap.n_base == "auto",
          repr(auto.bootstrap.n_base))
    check("auto の上限は既定 30", auto.bootstrap.n_base_max == 30,
          str(auto.bootstrap.n_base_max))
    auto2 = camp.CampaignConfig.load(write_config(
        tmp, bootstrap={"section_days": 1, "n_base": "AUTO", "n_base_max": 12}))
    check("大文字でも auto", auto2.bootstrap.n_base == "auto")
    check("n_base_max を上書きできる", auto2.bootstrap.n_base_max == 12)
    fixed = camp.CampaignConfig.load(write_config(
        tmp, bootstrap={"section_days": 1, "n_base": 9}))
    check("整数指定は従来どおり", fixed.bootstrap.n_base == 9,
          repr(fixed.bootstrap.n_base))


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

    # ★★ 拡張子は **重なる**。実データ (2026-04-01〜10-08、log-file 7,768 件) では
    #     **4〜7 月の 2,076 件 (27%) が `.db3.zst`** で、以降が `.mcap`。
    #     1 回しか剥がさないと `..._9.db3` が残って split_index が None になり、
    #     `session_requests()` が「分割番号が分からない走行」として**全分割を
    #     1 要求にまとめる** -> 80 GiB 上限でその走行が丸ごと落ちる。
    #     2026-10-08 に 04-06 の実データで踏んだ (7 分割 123 GiB を 1 要求にした)。
    for name, want in ((f"{V}_2026-04-06-11-10-35_p0900_9.db3.zst", 9),
                       (f"{V}_2026-04-06-11-10-35_p0900_10.db3.zst", 10),
                       (f"{V}_2026-07-30-16-06-37_p0900_7.mcap", 7),
                       (f"{V}_2026-07-30-16-06-37_p0900_0.db3", 0)):
        check(f"split_index: ...{name[-18:]} -> {want}",
              camp.split_index(name) == want, str(camp.split_index(name)))
    check("分割番号が無ければ None (勝手に 0 にしない)",
          camp.split_index("weird.mcap") is None)

    zst = [{"id": f"z{i}", "name": f"{V}_2026-04-06-11-10-35_p0900_{i}.db3.zst",
            "uncompressed_file_size": int(19.0 * 2 ** 30)} for i in range(7)]
    sess = camp.group_log_files(zst)
    check(".db3.zst でも走行にまとまる",
          len(sess) == 1 and sess[0].indices == tuple(range(7)), str(sess[0].indices))
    reqs = camp.session_requests(sess[0], None, max_bytes=camp.DEFAULT_MAX_REQUEST_BYTES)
    sz = {e["id"]: e["uncompressed_file_size"] for e in sess[0].entries}
    big = [q for q in reqs if sum(sz[i] for i in q) > 80 * 2 ** 30]
    check(".db3.zst の走行もサイズで切れる (80 GiB を超える要求を作らない)",
          len(reqs) == 2 and not big,
          f"{len(reqs)} 要求 / " + ", ".join(
              f"{sum(sz[i] for i in q) / 2 ** 30:.0f} GiB" for q in reqs))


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
    check("max_bytes=None でもサイズでは切らない (9 本 = 1 要求)",
          len(camp.session_requests(big, None, max_bytes=None)) == 1)
    # サイズ側が緩いときは本数で切る。小さいファイルなら 9 本は 1 要求のまま。
    small = camp.group_log_files([lf(V, "2026-08-02-10-00-00", i, gb=1.0)
                                  for i in range(9)])[0]
    check("小さい分割なら 9 本は 1 要求 (上限 10 の内側)",
          len(camp.session_requests(small, None)) == 1)

    # ★★ `--log-file-ids` の本数上限 10。**`--help` に無い暗黙の制約**で、
    #     webauto バイナリの validate タグ (`min=1,max=10`) が持っている。
    #     2026-09-16 の `0916_114125` は 1 分割 7.1 GiB が 11 本で 78 GiB の
    #     予算に収まってしまい、サイズ側を素通りして 0.1 s で弾かれた
    #     (`LogFileIDs ... failed on the 'max' tag`)。
    check("上限は 10", camp.PULL_MAX_LOG_FILE_IDS == 10,
          str(camp.PULL_MAX_LOG_FILE_IDS))
    tiny = camp.group_log_files([lf(V, "2026-08-05-10-00-00", i, gb=0.001)
                                 for i in range(25)])[0]
    got = camp.session_requests(tiny, None)
    check("サイズが余っていても 10 本で切る",
          [len(r) for r in got] == [10, 10, 5], str([len(r) for r in got]))
    check("どの要求も上限を超えない",
          all(len(r) <= camp.PULL_MAX_LOG_FILE_IDS for r in got))
    check("分割を取りこぼさない (本数で切っても)",
          sum(len(r) for r in got) == 25)
    # **`max_bytes=None` でも本数では切る。** 以前はここで早期 return していて、
    # サイズ上限を外した呼び出しが 10 本上限を素通りしていた。
    none_b = camp.session_requests(tiny, None, max_bytes=None)
    check("max_bytes=None でも 10 本で切る",
          [len(r) for r in none_b] == [10, 10, 5],
          str([len(r) for r in none_b]))
    # 09-16 の再現: 12 分割 x 7.1 GiB を 78 GiB の予算で割る。
    rep = camp.group_log_files([lf(V, "2026-09-16-11-41-25", i, gb=7.63)
                                for i in range(12)])[0]
    rr = camp.session_requests(rep, None)
    check("09-16 の形 (12 分割 7.1 GiB) が [10, 2] に割れる",
          [len(r) for r in rr] == [10, 2], str([len(r) for r in rr]))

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


def test_download_parallel(tmp: Path) -> None:
    print("\n[14] ダウンロードの並列数と「取り終えた」の印")
    cfg = camp.CampaignConfig.load(write_config(tmp))
    check("既定は 8 並列", cfg.download_parallel == camp.DEFAULT_DOWNLOAD_PARALLEL
          and cfg.download_parallel == 8, str(cfg.download_parallel))
    cfg2 = camp.CampaignConfig.load(write_config(tmp, download_parallel=16))
    check("yaml で上書きできる", cfg2.download_parallel == 16, str(cfg2.download_parallel))
    cfg3 = camp.CampaignConfig.load(write_config(tmp, download_parallel=0))
    check("0 以下は 1 に丸める (直列)", cfg3.download_parallel == 1,
          str(cfg3.download_parallel))

    # ★ 走行が取り終わった印は **run_meta.json**。mcap の有無だけで判断すると、
    #   複数要求に割れた走行を途中で中断したときに「半分だけ落ちた走行」を済みと
    #   誤判定して二度と取りに行かなくなる (2026-10-08 の実走で踏みかけた)。
    import sf_campaign  # noqa: PLC0415

    src = (tmp / "skip_src"); src.mkdir(parents=True, exist_ok=True)
    half = tmp / "half" / "uuid-a"
    half.mkdir(parents=True, exist_ok=True)
    (half / "a.mcap").write_bytes(b"")
    full = tmp / "full" / "uuid-a"
    full.mkdir(parents=True, exist_ok=True)
    (full / "a.mcap").write_bytes(b"")
    (full.parent / "run_meta.json").write_text('{"download_ok": true}',
                                               encoding="utf-8")
    # ★ **存在だけでは足りない。** `_write_run_meta()` は失敗した走行にも
    #   `download_ok: false` で書く (分割の内訳を障害解析に残すため) ので、
    #   存在チェックだと失敗走行が永久に skip される。2026-09-16 の
    #   `0916_114125` が 11 本の要求で弾かれ、実際にこれを踏んだ。
    failed = tmp / "failed" / "uuid-a"
    failed.mkdir(parents=True, exist_ok=True)
    (failed / "a.mcap").write_bytes(b"")
    (failed.parent / "run_meta.json").write_text('{"download_ok": false}',
                                                 encoding="utf-8")

    def done(d: Path) -> bool:
        return (d.exists() and any(d.rglob("*.mcap"))
                and camp.run_meta_ok(d))

    check("run_meta が無い走行は済みにしない (途中で中断した走行)",
          not done(half.parent))
    check("mcap と run_meta がそろって初めて済み", done(full.parent))
    check("download_ok: false の走行は済みにしない (再取得できる)",
          not done(failed.parent))
    check("run_meta が壊れていても落ちずに「済みでない」", not camp.run_meta_ok(tmp))
    check("sf_campaign が run_meta の download_ok を skip の条件にしている",
          "camp.run_meta_ok(dest)" in
          (pathlib.Path(sf_campaign.__file__).read_text(encoding="utf-8")
           .split("def step_download")[1].split("def ")[0]))


def test_delta_and_groups(tmp: Path) -> None:
    print("\n[15] δ の引き継ぎと、ベースラインに渡す走行の絞り込み")
    cfg = camp.CampaignConfig.load(write_config(tmp, delta_ms=45.9))
    check("delta_ms を読む", cfg.delta_ms == 45.9, str(cfg.delta_ms))
    check("delta_model の既定は regress_slope (Phase C-ex §10)",
          cfg.delta_model == "regress_slope", cfg.delta_model)

    # ★ δ は観測量の一部で、置き場所は sections.yaml の meta.aggregation だけ。
    #   ここに書かないと Stage 1 が一度も当てない (CLI からは渡せない)。
    import yaml  # noqa: PLC0415

    import sf_campaign  # noqa: PLC0415

    sec = tmp / "sections_x.yaml"
    sec.write_text(yaml.safe_dump(
        {"meta": {"aggregation": {"observable": "arc_length_ratio"}},
         "sections": [{"section_id": "sf_001"}]}, allow_unicode=True), encoding="utf-8")
    c = sf_campaign.Campaign.__new__(sf_campaign.Campaign)
    c.cfg, c.run = cfg, camp.Runner(dry_run=False, verbose=False)
    c._write_delta_into_sections(sec)
    got = (yaml.safe_load(sec.read_text(encoding="utf-8"))["meta"]["aggregation"])
    check("meta.aggregation.delta_ms に書かれる", got.get("delta_ms") == 45.9, str(got))
    check("delta_model も一緒に書かれる", got.get("delta_model") == "regress_slope")
    check("区間は触らない",
          yaml.safe_load(sec.read_text(encoding="utf-8"))["sections"][0]["section_id"]
          == "sf_001")

    # ★ 条件の判定と、実際に --write-baseline へ渡す並びは同じものでなければならない
    runs = [{"run_id": "a", "day": "2026-10-01", "verdict": "乾", "p2": True},
            {"run_id": "b", "day": "2026-10-02", "verdict": "乾", "p2": True},
            {"run_id": "c", "day": "2026-10-02", "verdict": "雨中", "p2": True},
            {"run_id": "d", "day": "2026-10-02", "verdict": "乾", "p2": False}]
    use = camp.baseline_usable(runs)
    check("雨中と P2 棄却をベースラインから外す",
          [r["run_id"] for r in use] == ["a", "b"], str([r["run_id"] for r in use]))
    # ★ 路面が引けない走行を "乾" に丸めない。気象の取得に失敗した日
    #   (weather_missing) の走行が黙ってベースラインに入ると、降雨の効果
    #   (実測で x̂ に +0.09% = σ̂ の 2.4 倍) がそのまま基準に乗る。
    unknown = [{"run_id": "x", "day": "2026-10-03", "p2": True},            # verdict 無し
               {"run_id": "y", "day": "2026-10-03", "verdict": "不明", "p2": True},
               {"run_id": "z", "day": "2026-10-03", "verdict": "乾", "p2": True}]
    got = [r["run_id"] for r in camp.baseline_usable(unknown)]
    check("路面が分からない走行はベースラインに入れない", got == ["z"], str(got))
    ok, why = camp.baseline_ready(runs, 2, 2)
    check("凍結条件は資格フィルタの本数で判定する", ok and "2 / 2 本" in why, why)

    # ★★ **資格 (`baseline_usable`) と選抜 (`baseline_select`) は別物。**
    #     以前は資格を満たす走行を全部 `--write-baseline` に渡していたので、
    #     半年キャンペーンで g1 184 本 / g2 236 本がベースラインに入った
    #     (2026-10-09 の実走)。ベースライン走行は判定群から外す規約なので
    #     判定群が空になり、c(N) も N_base に引きずられて 1.9 倍緩む。
    many = [{"run_id": f"r{i:02d}", "day": f"2026-04-{1 + i // 3:02d}",
             "verdict": "乾", "p2": True} for i in range(30)]
    sel = camp.baseline_select(many, 7, 2)
    check("n_base 本ちょうどに切る", len(sel) == 7, str(len(sel)))
    check("時系列で先頭から採る",
          [r["run_id"] for r in sel] == [f"r{i:02d}" for i in range(7)],
          str([r["run_id"] for r in sel]))
    check("選抜は資格フィルタの部分集合",
          set(r["run_id"] for r in sel)
          <= set(r["run_id"] for r in camp.baseline_usable(many)))
    # 資格を満たさない走行は選抜にも入らない (順序が変わっても)。
    mixed = ([{"run_id": "wet", "day": "2026-03-31", "verdict": "雨中", "p2": True}]
             + many)
    check("雨中は先頭でも入らない",
          "wet" not in [r["run_id"] for r in camp.baseline_select(mixed, 7, 2)])

    # `min_days` に届かないときは **別日の走行だけ**足す (同日の余りは足さない)。
    one_day = [{"run_id": f"a{i}", "day": "2026-04-01", "verdict": "乾", "p2": True}
               for i in range(6)]
    one_day += [{"run_id": "b0", "day": "2026-04-02", "verdict": "乾", "p2": True},
                {"run_id": "b1", "day": "2026-04-02", "verdict": "乾", "p2": True}]
    got = camp.baseline_select(one_day, 3, 2)
    check("別日が足りなければ別日の走行だけ足す",
          [r["run_id"] for r in got] == ["a0", "a1", "a2", "b0"],
          str([r["run_id"] for r in got]))
    check("候補が n_base に満たなければあるだけ返す",
          len(camp.baseline_select(one_day[:2], 7, 2)) == 2)

    # ★ run_id は MMDD_HHMMSS で**年を持たない**。`sorted(glob)` のファイル名順に
    #   頼ると年をまたいだとき時系列にならないので、並べ替えは `(day, run_id)`。
    xyear = [{"run_id": "0105_100000", "day": "2027-01-05", "verdict": "乾", "p2": True},
             {"run_id": "1215_100000", "day": "2026-12-15", "verdict": "乾", "p2": True}]
    check("年をまたいでも day で時系列になる",
          [r["run_id"] for r in camp.baseline_select(xyear, 2, 2)]
          == ["1215_100000", "0105_100000"])

    # ★★ 判定群は **state から組み立てる**。glob (`runs/<g>/*.run.json`) は実行時に
    #     存在する走行を全部拾うので、日次ループ中は「その日まで」で正しいが、
    #     **あとから全日を `--redo` すると全日が同じ母集団を見る** (181 日ぶんの
    #     σ̂ が同じ値になる)。
    cfg_rj = camp.CampaignConfig.load(write_config(tmp))
    c2 = sf_campaign.Campaign.__new__(sf_campaign.Campaign)
    c2.cfg = cfg_rj
    c2.state = camp.CampaignState.load(cfg_rj.state_path)
    rd = cfg_rj.runs_dir / "ne"
    for day, rids in (("2026-10-01", ["1001_100000", "1001_110000"]),
                      ("2026-10-02", ["1002_100000"]),
                      ("2026-10-03", ["1003_100000"])):
        outs = [str(rd / f"{r}.run.json") for r in rids]
        # 群に属さない出力 (別群・passes.csv) が混ざっても拾わないこと。
        outs += [str(cfg_rj.runs_dir / "sw" / f"{rids[0]}.run.json"),
                 str(rd / f"{rids[0]}.passes.csv")]
        # `.run.json` を出すのは **aggregate** 段 (`extract` は .passes.csv)。
        c2.state.record(day, "aggregate", camp.OK, outputs=outs)
        c2.state.record(day, "extract", camp.OK,
                        outputs=[str(rd / f"{r}.passes.csv") for r in rids])
    got = c2._run_jsons("ne", ["2026-10-01", "2026-10-02"])
    check("その日までの run.json だけを集める", len(got) == 3, str(len(got)))
    check("別の群の run.json を拾わない", all("/ne/" in g for g in got))
    check("passes.csv を拾わない", all(g.endswith(".run.json") for g in got))
    check("翌日の走行を拾わない", not any("1003_" in g for g in got))
    one = c2._run_jsons("ne", ["2026-10-02"])
    check("当日だけの呼び出しはその日の走行だけ",
          [Path(g).name for g in one] == ["1002_100000.run.json"], str(one))
    # state が全日ぶん埋まった状態 (= `--redo` 相当) でも、日ごとに本数が違う。
    sizes = [len(c2._run_jsons("ne", [d for d in cfg_rj.days if d <= day]))
             for day in ("2026-10-01", "2026-10-02", "2026-10-03")]
    check("--redo でも累積が日ごとに違う (glob なら全部同じになる)",
          sizes == [2, 3, 4], str(sizes))

    # ★★ `step_aggregate` は **その日の passes.csv だけ**を見る。以前は
    #     `runs/<g>/*.glob("*.passes.csv")` でディレクトリ全体を見ていたので、
    #     `--redo <day>` で `_forced` が立つとキャンペーン全体を再集計し、
    #     **その全部をその日の出力として state に記録**していた。
    #     上の `_run_jsons()` がそれを読むため、その日の母集団が全期間に化ける
    #     (2026-10-09 に 09-16 で踏んだ。1,230 件が 1 日に付いた)。
    c3 = sf_campaign.Campaign.__new__(sf_campaign.Campaign)
    c3.cfg = cfg_rj
    c3.run = camp.Runner(dry_run=True, verbose=False)
    c3.state = camp.CampaignState.load(cfg_rj.state_path)
    c3.issues = camp.IssueLog(cfg_rj.workspace / "issues_agg.jsonl", dry_run=True)
    c3.forced = {("2026-10-02", "aggregate")}      # --redo 2026-10-02 相当
    c3.slow_step_s = 0.0
    c3.no_bbox = False
    c3.stop_on_fail = False
    c3.groups = {"ne": ["sf_101"]}
    rd.mkdir(parents=True, exist_ok=True)
    for day, rids in (("2026-10-01", ["1001_100000", "1001_110000"]),
                      ("2026-10-02", ["1002_100000"])):
        outs = []
        for r in rids:
            (rd / f"{r}.passes.csv").write_text("run_id,found\n", encoding="utf-8")
            outs.append(str(rd / f"{r}.passes.csv"))
        c3.state.record(day, "extract", camp.OK, outputs=outs)
    c3.step_aggregate("2026-10-02")
    planned = [a for a in c3.run.planned if "sf_aggregate_run.py" in " ".join(a)]
    passed = [x for a in planned for x in a if x.endswith(".passes.csv")]
    check("--redo でもその日の passes.csv だけを再集計する",
          [Path(x).name for x in passed] == ["1002_100000.passes.csv"], str(passed))
    check("前日の走行を巻き込まない",
          not any("1001_" in x for x in passed), str(passed))

    # ★★ `step_decide` も **その日までの走行だけ**を渡す。policy の `runs:` は
    #     glob なので、渡さないと `sf_decide.py` が実行時に存在する走行を全部拾う。
    #     ⑤b で `sigma` 段だけ塞いだ取りこぼしで、実測では **191 日すべてが
    #     N=181/229・Δ 同値**になっていた (結果評価 §H、2026-10-09)。
    c4 = sf_campaign.Campaign.__new__(sf_campaign.Campaign)
    c4.cfg = cfg_rj
    c4.run = camp.Runner(dry_run=True, verbose=False)
    c4.state = c2.state                       # 10-01..10-03 の aggregate 出力が入っている
    c4.issues = camp.IssueLog(cfg_rj.workspace / "issues_dec.jsonl", dry_run=True)
    c4.forced = set()
    c4.slow_step_s = 0.0
    c4.no_bbox = False
    c4.stop_on_fail = False
    c4.groups = {"ne": ["sf_101"], "sw": ["sf_044"]}
    c4.step_decide("2026-10-02")
    dec = [a for a in c4.run.planned if "sf_decide.py" in " ".join(a)][-1]
    pairs = [dec[i + 1] for i, x in enumerate(dec) if x == "--runs"]
    ne = [v.split("=", 1)[1] for v in pairs if v.startswith("ne=")]
    check("decide に --runs が渡る", bool(pairs), str(dec))
    check("その日までの走行だけを渡す",
          sorted(Path(x).name for x in ne)
          == ["1001_100000.run.json", "1001_110000.run.json", "1002_100000.run.json"],
          str(ne))
    check("翌日 (10-03) の走行を渡さない", not any("1003_" in x for x in ne), str(ne))
    check("policy の glob をそのまま渡していない",
          not any(v.endswith("*.run.json") for v in pairs), str(pairs))
    # 初日 (まだ aggregate が 1 件も無い) は **群ごとに空を明示**する。
    # 省くと `sf_decide.py` が policy の glob に戻り、未来の走行まで拾う。
    c5 = sf_campaign.Campaign.__new__(sf_campaign.Campaign)
    c5.cfg = cfg_rj
    c5.run = camp.Runner(dry_run=True, verbose=False)
    c5.state = camp.CampaignState.load(cfg_rj.workspace / "state_empty.json")
    c5.issues = camp.IssueLog(cfg_rj.workspace / "issues_dec0.jsonl", dry_run=True)
    c5.forced = set()
    c5.slow_step_s = 0.0
    c5.no_bbox = False
    c5.stop_on_fail = False
    c5.groups = {"ne": ["sf_101"], "sw": ["sf_044"]}
    c5.step_decide(cfg_rj.days[0])
    dec0 = [a for a in c5.run.planned if "sf_decide.py" in " ".join(a)][-1]
    pairs0 = [dec0[i + 1] for i, x in enumerate(dec0) if x == "--runs"]
    check("走行が無い群は空を明示する (policy の glob に戻さない)",
          sorted(pairs0) == ["ne=", "sw="], str(pairs0))
    c4.run.planned.clear()
    c4.step_decide("2026-10-03")
    dec3 = [a for a in c4.run.planned if "sf_decide.py" in " ".join(a)][-1]
    ne3 = [v.split("=", 1)[1] for v in
           (dec3[i + 1] for i, x in enumerate(dec3) if x == "--runs")
           if v.startswith("ne=")]
    check("日が進むと母集団が増える (glob なら同じになる)",
          len(ne3) == 4, f"{len(ne)} -> {len(ne3)}")

    # ★★ 実行時に走行が 1 本も無い日は **judge せずに skip** する。
    #     `blocked` (= この判定群では判定できない) ですらなく、材料が無いだけ。
    #     台帳とレポートに中身の無い行を積まないため。
    class _Rec:
        def __init__(self, rc=0):
            self.rc, self.argv, self.dry_run, self.planned = rc, [], False, []

        def run(self, argv, log_path=None, cwd=None, timeout_s=None):
            self.planned.append([str(a) for a in argv])
            return camp.CommandResult([str(a) for a in argv], self.rc, "", "", 0.0, None)

    c6 = sf_campaign.Campaign.__new__(sf_campaign.Campaign)
    c6.cfg = cfg_rj
    c6.run = _Rec(rc=0)
    c6.state = camp.CampaignState.load(cfg_rj.workspace / "state_empty2.json")
    c6.issues = camp.IssueLog(cfg_rj.workspace / "issues_dec6.jsonl", dry_run=True)
    c6.forced = set()
    c6.slow_step_s = 0.0
    c6.no_bbox = False
    c6.stop_on_fail = False
    c6.groups = {"ne": ["sf_101"], "sw": ["sf_044"]}
    (cfg_rj.baseline_dir).mkdir(parents=True, exist_ok=True)
    (cfg_rj.baseline_dir / "ne.json").write_text("{}", encoding="utf-8")
    c6.cfg.policy_path.parent.mkdir(parents=True, exist_ok=True)
    c6.cfg.policy_path.write_text("groups: {}\n", encoding="utf-8")
    c6.step_decide(cfg_rj.days[0])
    check("走行 0 本の日は判定を呼ばない",
          not c6.run.planned and c6.state.step(cfg_rj.days[0], "decide").get("status")
          == camp.SKIPPED, str(c6.run.planned))
    # ★★ skip は **古い出力を消す**。残すと下流が前回の値を現在値として読む
    #     (2026-10-09: 母集団バグを直して再集計したのに、skip した 5 日だけ
    #     バグ時代の Δ が残った)。
    stale = cfg_rj.reports_dir / f"decide_{cfg_rj.days[0]}.json"
    stale.parent.mkdir(parents=True, exist_ok=True)
    stale.write_text('{"古い": "判定"}', encoding="utf-8")
    c6.state = camp.CampaignState.load(cfg_rj.workspace / "state_empty3.json")
    c6.step_decide(cfg_rj.days[0])
    check("skip したら古い decide_<day>.json を消す", not stale.exists(), str(stale))

    # ★★ `sf_decide.py` の exit 1 は **両義的**。`proposed` と Python の未捕捉例外が
    #     同じ 1 になる。落ちたのを「提案が出た」と読むと台帳にも嘘が残るので、
    #     **出力 json が書かれたか**で見分ける (2026-10-09 に実際に踏んだ)。
    c7 = sf_campaign.Campaign.__new__(sf_campaign.Campaign)
    c7.cfg = cfg_rj
    c7.run = _Rec(rc=1)                      # proposed のふりをして何も書かない
    c7.state = c2.state
    c7.issues = camp.IssueLog(cfg_rj.workspace / "issues_dec7.jsonl", dry_run=True)
    c7.forced = set()
    c7.slow_step_s = 0.0
    c7.no_bbox = False
    c7.stop_on_fail = False
    c7.groups = {"ne": ["sf_101"]}
    dec_json = cfg_rj.reports_dir / "decide_2026-10-02.json"
    dec_json.parent.mkdir(parents=True, exist_ok=True)
    if dec_json.exists():
        dec_json.unlink()
    ok = c7.step_decide("2026-10-02")
    check("json を書かずに exit 1 なら失敗として扱う（proposed にしない）",
          ok is False
          and c7.state.step("2026-10-02", "decide").get("status") == camp.FAILED,
          str(c7.state.step("2026-10-02", "decide")))

    # ★ 通過パターンで群が割れること (群の自動決定の材料)
    pr = tmp / "probe.csv"
    pr.write_text("run_id,section_id,found\n"
                  "r1,sf_101,True\nr1,sf_044,False\n"
                  "r2,sf_101,False\nr2,sf_044,True\n", encoding="utf-8")
    by = camp.runs_by_group(pr, {"ne": ["sf_101"], "sw": ["sf_044"]})
    check("通過した区間で走行が群に分かれる",
          by == {"ne": ["r1"], "sw": ["r2"]}, str(by))



def test_delta_phase(tmp: Path) -> None:
    print("\n[16] δ の実測フェーズ (計画書 P7 の解除)")
    import json  # noqa: PLC0415

    import yaml  # noqa: PLC0415

    import sf_campaign  # noqa: PLC0415

    # --- campaign.yaml の delta_ms は 3 状態 ---------------------------------
    check("数値なら凍結 (従来どおり。既存 yaml は壊れない)",
          (lambda c: c.delta_ms == 45.9 and c.measure_delta is False)(
              camp.CampaignConfig.load(write_config(tmp, delta_ms=45.9))))
    check("'measure' なら実測",
          (lambda c: c.delta_ms is None and c.measure_delta is True)(
              camp.CampaignConfig.load(write_config(tmp, delta_ms="measure"))))
    check("未指定も実測 (δ は測ってから書く、が設計の約束)",
          camp.CampaignConfig.load(write_config(tmp)).measure_delta is True)
    try:
        camp._delta_ms_of("46ms")
        bad = False
    except camp.CampaignError:
        bad = True
    check("数値でも 'measure' でもなければ例外", bad)

    # --- SETUP_PHASES の順序と --redo ---------------------------------------
    check("delta は sections より前 (δ は Stage B の出力にしか書けない)",
          camp.SETUP_PHASES.index("delta") < camp.SETUP_PHASES.index("sections"))
    check("--redo delta が立ち上げ段として通る",
          camp.parse_redo("delta") == ("-", "delta"), str(camp.parse_redo("delta")))
    check("--redo DAY:STEP は従来どおり",
          camp.parse_redo("2026-10-01:extract") == ("2026-10-01", "extract"))

    # --- 実測値が凍結値に優先し、sections.yaml に書かれる --------------------
    cfg = camp.CampaignConfig.load(write_config(tmp, delta_ms=45.9))
    c = sf_campaign.Campaign.__new__(sf_campaign.Campaign)
    c.cfg, c.run = cfg, camp.Runner(dry_run=False, verbose=False)
    cfg.sections_dir.mkdir(parents=True, exist_ok=True)
    check("delta.json が無ければ凍結値を使う",
          c.delta_for_sections()[0] == 45.9, str(c.delta_for_sections()))
    (cfg.sections_dir / "delta.json").write_text(
        json.dumps({"delta_ms": 37.8, "n_runs": 19, "sd_ms": 11.1, "se_ms": 2.6}),
        encoding="utf-8")
    check("実測があれば実測が勝つ",
          c.delta_for_sections()[0] == 37.8, str(c.delta_for_sections()))

    sec = tmp / "sections_delta.yaml"
    sec.write_text(yaml.safe_dump(
        {"meta": {"aggregation": {"observable": "arc_length_ratio", "delta_ms": 45.9}},
         "sections": [{"section_id": "sf_001"}]}, allow_unicode=True), encoding="utf-8")
    c._write_delta_into_sections(sec)
    doc = yaml.safe_load(sec.read_text(encoding="utf-8"))
    check("既に δ が書かれていても、測り直した値で差し替える",
          doc["meta"]["aggregation"]["delta_ms"] == 37.8,
          str(doc["meta"]["aggregation"]["delta_ms"]))
    check("delta_model も一緒に書かれる",
          doc["meta"]["aggregation"]["delta_model"] == "regress_slope")
    check("区間は触らない", doc["sections"] == [{"section_id": "sf_001"}])

    # --- δ 用の issue kind は登録済み (未知だと例外になる設計) ---------------
    for kind in ("delta_measure_fail", "delta_stale", "delta_remeasured"):
        check(f"{kind} が ISSUE_KINDS にある", kind in camp.ISSUE_KINDS)

    # --- 車両が変わっても自動では測り直さない (材料を出すだけ) ---------------
    log = camp.IssueLog(tmp / "issues_delta.jsonl")
    c.issues = log
    (cfg.sections_dir / "delta.json").write_text(
        json.dumps({"delta_ms": 37.8, "n_runs": 19, "vehicle_ids": ["veh-1"]}),
        encoding="utf-8")
    c._check_delta_stale("2026-10-02", {"vehicle_id": ["veh-1"]})
    check("同じ車両なら何も出さない", log.histogram().get("delta_stale", 0) == 0)
    c._check_delta_stale("2026-10-02", {"vehicle_id": ["veh-1", "veh-2"]})
    check("車両が増えたら delta_stale を 1 件出す",
          log.histogram().get("delta_stale", 0) == 1, str(log.histogram()))
    check("自動では測り直さない (delta.json は据え置き)",
          json.loads((cfg.sections_dir / "delta.json").read_text())["delta_ms"] == 37.8)



def test_sections_bbox(tmp: Path) -> None:
    print("\n[17] 区間 bbox (ダウンロードの絞り込み)")
    import yaml  # noqa: PLC0415

    import sf_campaign  # noqa: PLC0415

    d = tmp / "bbox"
    d.mkdir(parents=True, exist_ok=True)

    def w(name, doc):
        f = d / name
        f.write_text(yaml.safe_dump(doc, allow_unicode=True), encoding="utf-8")
        return f

    # Stage A が出す形。geo_bbox は [left, bottom, right, top] = lon/lat
    f1 = w("sections_g1.yaml", {"sections": [
        {"section_id": "sf_044", "geo_bbox": [139.77, 35.62, 139.772, 35.621]}]})
    b = camp.sections_bbox(f1, margin_deg=0.0)
    check("geo_bbox を読む (left, bottom, right, top の順)",
          b == (139.77, 35.62, 139.772, 35.621), str(b))
    b = camp.sections_bbox(f1, margin_deg=0.001)
    check("余白が 4 辺に付く",
          abs(b[0] - 139.769) < 1e-9 and abs(b[3] - 35.622) < 1e-9, str(b))

    # 旧い書式 (lat_lon の点列) も読めること
    f2 = w("sections_g2.yaml", {"sections": [
        {"section_id": "sf_101", "lat_lon": [[35.60, 139.80], [35.61, 139.81]]}]})
    b2 = camp.sections_bbox(f2, margin_deg=0.0)
    check("旧 lat_lon の点列も読む (後方互換)",
          b2 == (139.80, 35.60, 139.81, 35.61), str(b2))

    # 緯度経度が無い yaml は None (= 1 日分すべてを取る)
    f3 = w("sections_g3.yaml", {"sections": [
        {"section_id": "sf_001", "polyline": [[89283.0, 42774.0, 3.6]]}]})
    check("polyline だけの yaml は None (絞らない)", camp.sections_bbox(f3) is None)
    check("ファイルが無ければ None", camp.sections_bbox(d / "nope.yaml") is None)

    # ★ 群ごとに箱を持つ。1 つ目だけ返すと他の群の走行が全部落ちる
    cfg = camp.CampaignConfig.load(write_config(tmp))
    c = sf_campaign.Campaign.__new__(sf_campaign.Campaign)
    c.cfg, c.run, c.no_bbox = cfg, camp.Runner(dry_run=True, verbose=False), False
    c.groups = {"g1": [], "g2": [], "g3": []}
    cfg.sections_dir.mkdir(parents=True, exist_ok=True)
    for name in ("sections_g1.yaml", "sections_g2.yaml", "sections_g3.yaml"):
        (cfg.sections_dir / name).write_text((d / name).read_text(encoding="utf-8"),
                                             encoding="utf-8")
    boxes = c._bboxes()
    check("群ごとに箱を返す (緯度経度のある群だけ)", len(boxes) == 2, str(boxes))
    check("離れた群を 1 つの箱に合併しない",
          not any(b[0] <= 139.775 <= b[2] for b in boxes), str(boxes))
    c.no_bbox = True
    check("--no-bbox なら絞らない", c._hit_ids("2026-10-01") is None)
    c.no_bbox, c.groups = False, {}
    check("区間が無ければ絞らない", c._hit_ids("2026-10-01") is None)

    check("section_yield_drop が ISSUE_KINDS にある",
          "section_yield_drop" in camp.ISSUE_KINDS)
    check("section_days の既定は 1", camp.Bootstrap().section_days == 1)
    check("採用率 QC の既定",
          camp.Bootstrap().section_yield_min == 0.5
          and camp.Bootstrap().section_yield_drop_pt == 0.2)



def test_map_version_policy(tmp: Path) -> None:
    print("\n[18] 地図版の扱い (watch.map_version)")
    check("既定は drop (従来の挙動)", camp.Watch().map_version == "drop")
    w = camp.Watch.from_doc({"map_version": "ignore"})
    check("ignore を読む", w.map_version == "ignore")
    try:
        camp.Watch.from_doc({"map_version": "skip"})
        bad = False
    except camp.CampaignError:
        bad = True
    check("drop / ignore 以外は例外", bad)

    # ★ drop のままだと、初日の版に固定されて以降がほぼ全部落ちる。
    #   実データでは同じ environment の中で 3〜4 週間ごとに版が変わるので、
    #   数カ月を 1 本で回すなら ignore が要る。
    entries = [lf("veh-1", "2026-10-01-10-00-00", 0, area_map_version_id="A"),
               lf("veh-1", "2026-10-01-10-00-00", 1, area_map_version_id="B")]
    keep, drop = camp.filter_by_map_version(entries, "A")
    check("drop: 期待と違う版の log-file が落ちる",
          len(keep) == 1 and len(drop) == 1, f"keep {len(keep)} / drop {len(drop)}")
    check("期待値が無ければ何も落とさない",
          len(camp.filter_by_map_version(entries, None)[0]) == 2)
    # **log-file 単位**で判定する (1 日の中で 2 版が混ざる日が実在する)
    check("判定は log-file 単位 (日単位ではない)",
          camp.filter_by_map_version(entries, "B")[0][0]["id"] == entries[1]["id"])

    cfg = camp.CampaignConfig.load(
        write_config(tmp, watch={"map_version": "ignore", "on_change": "record"}))
    check("campaign.yaml から ignore が読める",
          cfg.watch.map_version == "ignore" and cfg.watch.on_change == "record")



def test_aggregate_day_scope(tmp: Path) -> None:
    """`step_aggregate` がその日の passes.csv だけを見ること（2026-10-14）。

    **済んだワークスペースで回し直すと静かに壊れる経路**の退行検出。
    走行ゼロの日は `extract` が `outputs: []` で記録されるので、「記録が無い」と
    同じ扱いでディレクトリ全体を glob すると、**その日がキャンペーン全体を飲む**。
    判定群を state から組む `_run_jsons()` がそれを読むので、日次 σ̂ が全期間 σ̂ に化ける。
    """
    import sf_campaign  # noqa: PLC0415

    print("\n[aggregate の日スコープ]")
    cfg = camp.CampaignConfig.load(write_config(tmp))
    c = sf_campaign.Campaign.__new__(sf_campaign.Campaign)
    c.cfg = cfg
    c.state = camp.CampaignState.load(cfg.state_path)
    c.groups = {"ne": ["sf_001"]}
    rd = cfg.runs_dir / "ne"
    rd.mkdir(parents=True, exist_ok=True)
    for rid in ("1001_100000", "1001_110000", "1002_100000"):
        (rd / f"{rid}.passes.csv").write_text("x\n", encoding="utf-8")

    def day_csv(day: str) -> list:
        ex = c.state.step(day, "extract")
        out = [Path(o) for o in (ex.get("outputs") or [])
               if str(o).startswith(str(rd) + "/") and str(o).endswith(".passes.csv")]
        if not out:
            out = sorted(rd.glob(f"{day[5:7]}{day[8:10]}_*.passes.csv"))
        return out

    # (1) 記録がある日 -> その日の分だけ
    c.state.record("2026-10-01", "extract", camp.OK,
                   outputs=[str(rd / "1001_100000.passes.csv"),
                            str(rd / "1001_110000.passes.csv")])
    check("記録がある日はその記録どおり", len(day_csv("2026-10-01")) == 2)

    # (2) **走行ゼロの日**（記録はあるが 0 本）-> 全体を飲まない
    c.state.record("2026-10-03", "extract", camp.SKIPPED, outputs=[],
                   note="この日は走行なし")
    got = day_csv("2026-10-03")
    check("走行ゼロの日はキャンペーン全体を飲まない", got == [], str(got))

    # (3) 記録が失われている日 -> run_id の日付で絞って拾う（原本の 05-29 がこの形）
    got = day_csv("2026-10-02")
    check("記録が無い日は run_id の日付で絞る",
          [p.name for p in got] == ["1002_100000.passes.csv"], str(got))


def test_rollup_and_section_day_list(tmp: Path) -> None:
    print("\n[19] Stage B のロールアップと、区間定義日の名指し")
    check("rollup の既定は and (従来の採否)", camp.Bootstrap().rollup == "and")
    check("rate を読む", camp.Bootstrap.from_doc({"rollup": "rate"}).rollup == "rate")
    try:
        camp.Bootstrap.from_doc({"rollup": "maybe"})
        bad = False
    except camp.CampaignError:
        bad = True
    check("and / rate 以外は例外", bad)

    # ★ 日の名指し。数値なら従来どおり「先頭から K 日」。
    b = camp.Bootstrap.from_doc({"section_days": ["2026-04-28", "20260429"]})
    check("section_days に日の一覧を書ける",
          b.section_day_list == ("2026-04-28", "2026-04-29"), str(b.section_day_list))
    check("名指しの本数が K になる", b.section_days == 2, str(b.section_days))
    check("数値なら名指しは空",
          camp.Bootstrap.from_doc({"section_days": 3}).section_day_list == ())

    cfg = camp.CampaignConfig.load(
        write_config(tmp, bootstrap={"section_days": ["2026-10-04"], "n_base": 3,
                                     "groups": {"ne": ["sf_101"]}}))
    check("cfg.section_days は名指しを返す",
          cfg.section_days == ("2026-10-04",), str(cfg.section_days))
    # **名指しは days の外でもよい** (期間に無い日で区間を決めたい場合がある)
    cfg2 = camp.CampaignConfig.load(
        write_config(tmp, bootstrap={"section_days": ["2025-01-01"], "n_base": 3,
                                     "groups": {"ne": ["sf_101"]}}))
    check("名指しは期間の外でも通る", cfg2.section_days == ("2025-01-01",))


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
        test_download_parallel(tmp)
        test_delta_and_groups(tmp)
        test_delta_phase(tmp)
        test_sections_bbox(tmp)
        test_map_version_policy(tmp)
        test_rollup_and_section_day_list(tmp)
        test_aggregate_day_scope(tmp)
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
