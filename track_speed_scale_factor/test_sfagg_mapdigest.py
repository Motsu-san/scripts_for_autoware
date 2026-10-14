#!/usr/bin/env python3
"""sfagg.mapdigest / sfagg.runmeta と、測定エポック・グループ鍵の自己テスト。

合成の zip / yaml だけで回す。bag も地図も webauto も要らない。

**静かに間違う**経路をここで押さえる:

    - **ダイジェストの正規化がぶれる。** 結果評価 §B が手作業で出した値と一致しなくなると、
      過去の実査と突き合わせられなくなる。zip と展開済みで同じ値になることも要る
    - **局所タイルを全区間の bbox 和で取る。** 離れた区間の「あいだ」の無関係なタイルが
      入り、遠方の更新で母集団が割れる（`sf_044` と `sf_102` は route 上の別の場所）
    - **欠けたタイルを黙って飛ばす。** 不完全な地図が完全な地図と別の値になるだけで、
      「欠けている」ことが分からなくなる
    - **鍵の軸を増やして旧資産を弾く。** 2026-10-14 より前の baseline.json は
      `pcd_digest` / `epoch_id` を知らない。それを不一致にすると全ベースラインが無効になる
    - **エポックの境界が日内に落ちる。** 08-04 は日内で地図版が割れた実績がある
    - **台帳の列を増やして既存ファイルに追記する。** ヘッダと行がズレる

    python3 test_sfagg_mapdigest.py
"""

from __future__ import annotations

import csv
import datetime as dt
import hashlib
import sys
import tempfile
import zipfile
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfagg import config as sfcfg  # noqa: E402
from sfagg import decide as sfd  # noqa: E402
from sfagg import ledger as sfled  # noqa: E402
from sfagg import mapdigest as md  # noqa: E402
from sfagg import runmeta as sfrm  # noqa: E402

_FAILED: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    print(f"  {'OK ' if cond else 'NG '} {name}{'  ' + detail if detail else ''}")
    if not cond:
        _FAILED.append(name)


# 20 m 角のタイル 4×4 を原点 (100, 200) から並べた合成地図。
TILES = {f"t_{100 + 20 * i}_{200 + 20 * j}.pcd": (100 + 20 * i, 200 + 20 * j)
         for i in range(4) for j in range(4)}


def make_map(root: Path, *, as_zip: bool, body=lambda n: n.encode()) -> Path:
    root.mkdir(parents=True, exist_ok=True)
    meta = ["x_resolution: 20", "y_resolution: 20"]
    meta += [f"{n}: [{x}, {y}]" for n, (x, y) in sorted(TILES.items())]
    (root / "pointcloud_map_metadata.yaml").write_text("\n".join(meta) + "\n", encoding="utf-8")
    if as_zip:
        with zipfile.ZipFile(root / "pcd.zip", "w", zipfile.ZIP_DEFLATED) as z:
            for n in sorted(TILES):
                z.writestr(n, body(n))
    else:
        d = root / "pcd"
        d.mkdir(exist_ok=True)
        for n in sorted(TILES):
            (d / n).write_bytes(body(n))
    return root


class FakeSection:
    """`local_tiles` が見るのは `polyline` の xy だけ。"""

    def __init__(self, pts):
        import numpy as np
        self.polyline = np.asarray(pts, dtype=float)


def test_digest_definition() -> None:
    print("\n[1] ダイジェストの定義")
    tiles = [md.Tile("b.pcd", 10, 0x1F), md.Tile("a.pcd", 3, 0xABCDEF01)]
    want = hashlib.sha256(("a.pcd 3 abcdef01\nb.pcd 10 0000001f\n").encode()).hexdigest()
    got, n = md.digest_of_tiles(tiles)
    check("名前順にソートして改行連結、末尾にも改行", got == want, got[:16])
    check("枚数も返す", n == 2)
    check("CRC は小文字 8 桁ゼロ詰め", md.Tile("x", 1, 0x1F).line() == "x 1 0000001f")
    check("順番が違っても同じ値", md.digest_of_tiles(list(reversed(tiles)))[0] == want)


def test_zip_and_dir_agree() -> None:
    print("\n[2] zip と展開済みで同じ値になる")
    with tempfile.TemporaryDirectory() as td:
        z = make_map(Path(td) / "z", as_zip=True)
        d = make_map(Path(td) / "d", as_zip=False)
        dz, dd = md.digest_of_map(z), md.digest_of_map(d)
        check("全体版が一致", dz["pcd_all_sha256"] == dd["pcd_all_sha256"],
              dz["pcd_all_sha256"][:16])
        check("タイル割りのハッシュも一致", dz["metadata_sha256"] == dd["metadata_sha256"])
        check("枚数", dz["n_tiles_all"] == len(TILES) == 16)
        # 1 枚だけ中身を変えたら値が動く
        d2 = make_map(Path(td) / "d2", as_zip=False,
                      body=lambda n: (n + "!").encode() if n.endswith("_200.pcd") else n.encode())
        check("中身が変われば別の値",
              md.digest_of_map(d2)["pcd_all_sha256"] != dd["pcd_all_sha256"])
        check("マージ済み pointcloud_map.pcd は受けない",
              _raises(md.MapDigestError, md.find_map_parts, _merged_only(Path(td))))


def _merged_only(td: Path) -> Path:
    p = td / "merged"
    p.mkdir(exist_ok=True)
    (p / "pointcloud_map_metadata.yaml").write_text("x_resolution: 20\ny_resolution: 20\n",
                                                    encoding="utf-8")
    (p / "pointcloud_map.pcd").write_bytes(b"x")
    return p


def _raises(exc, fn, *a, **kw) -> bool:
    try:
        fn(*a, **kw)
    except exc:
        return True
    except Exception:                                          # noqa: BLE001
        return False
    return False


def test_local_tiles() -> None:
    print("\n[3] 局所タイルは区間ごとに取る")
    index = dict(TILES)
    res = (20.0, 20.0)
    # 左下の隅と右上の隅に 1 本ずつ。margin 0 ならそれぞれ 1 枚だけ。
    s_lo = FakeSection([[105, 205], [110, 210]])
    s_hi = FakeSection([[165, 265], [170, 270]])
    only_lo = md.local_tiles([s_lo], index, res, margin_m=0.0)
    check("margin 0 なら掛かるタイルだけ", only_lo == ["t_100_200.pcd"], str(only_lo))
    both = md.local_tiles([s_lo, s_hi], index, res, margin_m=0.0)
    check("2 区間でも「あいだ」は入らない", both == ["t_100_200.pcd", "t_160_260.pcd"], str(both))
    # 1 つの bbox に合併していたら 4×4 全部入ってしまう
    check("bbox の和にしていない（退行検出）", len(both) == 2 and len(index) == 16)
    wide = md.local_tiles([s_lo], index, res, margin_m=20.0)
    check("margin を広げれば増える", len(wide) == 4, str(len(wide)))


def test_missing_tiles() -> None:
    print("\n[4] 欠けたタイルは黙って飛ばさない")
    with tempfile.TemporaryDirectory() as td:
        root = make_map(Path(td) / "m", as_zip=False)
        (root / "pcd" / "t_100_200.pcd").unlink()
        s = FakeSection([[105, 205], [110, 210]])
        check("欠けていたらエラー", _raises(md.MapDigestError, md.digest_of_map, root, [s]))
        check("missing_tiles が名前を返す",
              md.missing_tiles(md.load_tiles(root / "pcd"), ["t_100_200.pcd"])
              == ["t_100_200.pcd"])


def test_registry() -> None:
    print("\n[5] レジストリ")
    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / "map_digests.yaml"
        reg = md.load_registry(p)
        check("無ければ空の表", reg["versions"] == {})
        dig = {"pcd_all_sha256": "a" * 64, "metadata_sha256": "b" * 64, "n_tiles_all": 3,
               "pcd_local_sha256": "c" * 64, "n_tiles_local": 2, "margin_m": 150.0}
        md.registry_put(reg, "2231-X", dig, geometry_sha256="geom1", source="local-zip")
        md.save_registry(reg, p)
        back = md.load_registry(p)
        check("局所版は区間鍵ごとに引ける",
              md.registry_get(back, "2231-X", "geom1") == "c" * 64)
        check("区間鍵が違えば未登録", md.registry_get(back, "2231-X", "geom2") is None)
        check("区間鍵を省けば全体版", md.registry_get(back, "2231-X") == "a" * 64)
        check("未登録の版は None", md.registry_get(back, "2231-Y", "geom1") is None)
        check("resolve_digest は未登録を unknown にする",
              md.resolve_digest("2231-Y", "geom1", back) == md.UNKNOWN_DIGEST
              and md.resolve_digest(None, "geom1", back) == md.UNKNOWN_DIGEST)
        bad = dict(dig, pcd_all_sha256="d" * 64)
        check("同じ版 ID で中身が違えば上書きせずに止める",
              _raises(md.MapDigestError, md.registry_put, back, "2231-X", bad,
                      geometry_sha256="geom1", source="local-zip"))
        check("source の値域を検証する",
              _raises(md.MapDigestError, md.registry_put, back, "2231-Z", dig,
                      source="どこか"))


def test_group_key() -> None:
    print("\n[6] グループ鍵は 4 要素、旧形式とは共通軸だけで比べる")
    base = {"run_id": "r1", "config_fingerprint": "f" * 64, "estimator": "regress_arc"}
    k = sfcfg.group_key(base)
    check("注入が無ければ後ろ 2 軸は NA",
          (k.pcd_digest, k.epoch_id) == (sfcfg.NA, sfcfg.NA))
    check("旧形式 (2 要素) と同じ群", sfcfg.same_group_key(f"{'f' * 64}@regress_arc", k))
    k2 = sfcfg.group_key({**base, sfcfg.PCD_DIGEST_KEY: "abc", sfcfg.EPOCH_ID_KEY: "E2"})
    check("旧ベースラインは弾かれない", sfcfg.same_group_key(k, k2))
    k3 = sfcfg.group_key({**base, sfcfg.PCD_DIGEST_KEY: "abc", sfcfg.EPOCH_ID_KEY: "E1"})
    check("両方が値を持つ軸で違えば別群", not sfcfg.same_group_key(k2, k3))
    check("baseline.json に書くのは旧形式のまま（凍結出力を動かさない）",
          sfcfg.format_group_key(k2, full=False) == f"{'f' * 64}@regress_arc")
    check("4 要素の文字列も往復する",
          sfcfg.as_group_key(sfcfg.format_group_key(k2)) == k2)
    cl = sfcfg.group_clusters([{**base, "run_id": "a"},
                               {**base, "run_id": "b", sfcfg.EPOCH_ID_KEY: "E2"}])
    check("NA は吸収される（1 クラスタ）", len(cl) == 1, str(len(cl)))
    check("代表は情報量の多い方", cl[0][0].epoch_id == "E2")
    cl2 = sfcfg.group_clusters([{**base, "run_id": "a", sfcfg.EPOCH_ID_KEY: "E1"},
                                {**base, "run_id": "b", sfcfg.EPOCH_ID_KEY: "E2"}])
    check("値どうしが違えば 2 クラスタ", len(cl2) == 2, str(len(cl2)))


def _run(day: str, hhmm: str = "10:00") -> dict:
    t = dt.datetime.strptime(f"{day}T{hhmm}", "%Y-%m-%dT%H:%M").replace(tzinfo=sfd.JST)
    return {"run_id": day + hhmm, "inputs": {"stage1_bags": {"start_ns": int(t.timestamp() * 1e9)}}}


def test_epochs() -> None:
    print("\n[7] 測定エポック")
    eps = sfd.normalize_epochs([
        {"id": "E2", "started": "2026-08-17", "reason": "maintenance", "declared_by": "me"},
        {"id": "E1", "started": "2026-05-01", "reason": "pcd_map", "declared_by": "me"}])
    check("時系列順に並べ直す", [e["id"] for e in eps] == ["E1", "E2"])
    check("宣言より前は E0", sfd.epoch_of(_run("2026-04-30"), eps) == sfd.DEFAULT_EPOCH_ID)
    check("境界当日は新エポック", sfd.epoch_of(_run("2026-05-01"), eps) == "E1")
    check("次の宣言以降", sfd.epoch_of(_run("2026-08-17"), eps) == "E2")
    check("宣言が無ければ全部 E0", sfd.epoch_of(_run("2026-08-17"), []) == sfd.DEFAULT_EPOCH_ID)
    check("maintenance が値域にある", "maintenance" in sfd.EPOCH_REASONS)
    check("知らない reason は弾く",
          _raises(SystemExit, sfd.normalize_epochs,
                  [{"id": "E1", "started": "2026-05-01", "reason": "てきとう",
                    "declared_by": "me"}]))
    check("id の重複は弾く",
          _raises(SystemExit, sfd.normalize_epochs,
                  [{"id": "E1", "started": "2026-05-01", "reason": "pcd_map", "declared_by": "me"},
                   {"id": "E1", "started": "2026-06-01", "reason": "pcd_map", "declared_by": "me"}]))
    check("declared_by が無ければ弾く",
          _raises(SystemExit, sfd.normalize_epochs,
                  [{"id": "E1", "started": "2026-05-01", "reason": "pcd_map"}]))
    # **日内に境界が落ちる場合** (08-04 は日内で地図版が割れた実績がある)
    intra = sfd.normalize_epochs([{"id": "E3", "started": "2026-08-04T12:00",
                                   "reason": "calibration", "declared_by": "me"}])
    check("日内の境界: 朝は前エポック",
          sfd.epoch_of(_run("2026-08-04", "10:04"), intra) == sfd.DEFAULT_EPOCH_ID)
    check("日内の境界: 午後は新エポック",
          sfd.epoch_of(_run("2026-08-04", "16:15"), intra) == "E3")


def test_annotate() -> None:
    print("\n[8] 鍵の材料の注入")
    runs = [dict(_run("2026-09-01"), sections_geometry_sha256="geom1",
                 vehicle_meta={"area_map_version_id": "2231-X"})]
    reg = {"versions": {"2231-X": {"local": {"geom1": {"pcd_local_sha256": "c" * 64}}}}}
    sfd.annotate_runs(runs, epochs=[], pcd_mode="require", registry=reg)
    check("レジストリから引く", runs[0][sfcfg.PCD_DIGEST_KEY] == "c" * 64)
    check("run.json の vehicle_meta を見る", runs[0]["_map_version"] == "2231-X")
    runs2 = [dict(_run("2026-09-01"), sections_geometry_sha256="geom1",
                  vehicle_meta={"area_map_version_id": "2231-NOPE"})]
    sfd.annotate_runs(runs2, pcd_mode="require", registry=reg)
    check("未登録は unknown", runs2[0][sfcfg.PCD_DIGEST_KEY] == md.UNKNOWN_DIGEST)
    check("unknown_pcd_runs が拾う", sfd.unknown_pcd_runs(runs2)[0][1] == "2231-NOPE")
    issues = sfd.population_issues(runs2, [], None)
    check("判定の関所で止まる", any("未登録" in i for i in issues), str(issues))
    sfd.annotate_runs(runs2, pcd_mode="ignore", registry=reg)
    check("ignore なら軸を使わない", runs2[0][sfcfg.PCD_DIGEST_KEY] == md.IGNORED_DIGEST)
    check("ignore では関所も鳴らない",
          not any("未登録" in i for i in sfd.population_issues(runs2, [], None)))
    check("知らない mode は弾く",
          _raises(SystemExit, sfd.annotate_runs, runs2, pcd_mode="てきとう"))


def test_runmeta() -> None:
    print("\n[9] run_meta.json は値がリストで入っている")
    doc = {"run_id": "r1", "day": "2026-09-01", "area_map_version_id": ["2231-X"],
           "vehicle_id": ["v1"], "autoware_version": [], "firmware_release_id": None}
    vm = sfrm.from_run_meta_doc(doc)
    check("先頭を取る", vm["area_map_version_id"] == "2231-X" and vm["vehicle_id"] == "v1")
    check("空リスト・None は None", vm["autoware_version"] is None
          and vm["firmware_release_id"] is None)
    check("run.json 優先", sfrm.of_run({"vehicle_meta": vm}, {})["area_map_version_id"] == "2231-X")
    check("無ければキャンペーン側で補う",
          sfrm.of_run({"run_id": "r1"}, {"r1": vm})["area_map_version_id"] == "2231-X")
    check("どちらも無ければ None",
          sfrm.of_run({"run_id": "r9"}, {"r1": vm})["area_map_version_id"] is None)


def test_ledger_epoch() -> None:
    print("\n[10] 台帳の 3 型目と列移行")
    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / "sf_ledger.csv"
        led = sfled.Ledger(p)
        e = {"id": "E2", "started": "2026-08-17T00:00:00+0900", "reason": "maintenance",
             "declared_by": "me", "note": "3 ヶ月点検"}
        check("1 回目は書く", led.append_epoch(e) is not None)
        check("2 回目は書かない（冪等）", led.append_epoch(e) is None)
        check("epoch 行は 1 本", len(led.epochs()) == 1)
        check("run_keys / decisions は epoch 行を拾わない",
              led.run_keys() == set() and led.decisions() == [])
        check("reason の値域を検証する",
              _raises(ValueError, led.append_epoch,
                      {**e, "id": "E3", "reason": "てきとう"}))
        check("同じ id で中身が違えば止める",
              _raises(ValueError, led.append_epoch, {**e, "reason": "calibration"}))

        # 列を増やしたまま追記したらズレる、を止めること
        rows = list(csv.DictReader(p.open(encoding="utf-8")))
        head = next(csv.reader(p.open(encoding="utf-8")))
        with p.open("w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=head[:-1], extrasaction="ignore")
            w.writeheader()
            for r in rows:
                w.writerow({k: r[k] for k in head[:-1]})
        check("ヘッダが古ければ追記しない",
              _raises(sfled.LedgerSchemaError, led.append_epoch, {**e, "id": "E4"}))
        bak = led.migrate_header()
        check("移行すると退避が残る", bak is not None and bak.exists())
        check("行数は変わらない", len(led.rows()) == len(rows))
        check("移行後は書ける", led.append_epoch({**e, "id": "E4"}) is not None)
        check("2 回目の移行は何もしない", led.migrate_header() is None)


def test_baseline_freeze() -> None:
    """ベースラインに鍵の後ろ 2 軸が**実値で**入ること（2026-10-14）。

    `build_baseline` は走行 dict に差された値をそのまま凍結するので、
    **呼ぶ前に `annotate_runs` を通さないと永久に `"-"`（ワイルドカード）になる**。
    そうなると「古いベースラインを新エポックの走行に使う」事故を弾けない
    （設計書 §6.4.4）。`sf_sigma_run.py` がこれを踏んでいた。
    """
    print("\n[11] ベースライン凍結")
    eps = sfd.normalize_epochs([{"id": "E2", "started": "2026-08-17",
                                 "reason": "maintenance", "declared_by": "me"}])
    runs = []
    for i, day in enumerate(("2026-08-19", "2026-08-20")):
        r = dict(_run(day), p2_verdict=True, x_hat_run=0.998 + i * 1e-5,
                 estimator="regress_arc", config_fingerprint="f" * 64,
                 sections_used=["s1"], sections_geometry_sha256="geom1",
                 _path=f"/tmp/{day}.run.json", _sha256="0" * 64,
                 vehicle_meta={"area_map_version_id": "2231-X"})
        runs.append(r)
    reg = {"versions": {"2231-X": {"local": {"geom1": {"pcd_local_sha256": "c" * 64}}}}}

    sfd.annotate_runs(runs, epochs=eps, pcd_mode="require", registry=reg)
    doc = sfd.build_baseline(runs, "g1", "")
    check("epoch_id が実値", doc["epoch_id"] == "E2", doc["epoch_id"])
    check("pcd_digest が実値", doc["pcd_digest"] == "c" * 64)
    check("map_versions が残る", doc["map_versions"] == ["2231-X"], str(doc["map_versions"]))
    check("group_key は旧形式 2 要素のまま（凍結出力を動かさない）",
          doc["group_key"].count("@") == 1, doc["group_key"])

    # `ignore` でも **地図版の記録は残す**（鍵に使わないだけ）
    sfd.annotate_runs(runs, epochs=eps, pcd_mode="ignore", registry=reg)
    doc2 = sfd.build_baseline(runs, "g1", "")
    check("ignore でも map_versions は残る", doc2["map_versions"] == ["2231-X"])
    check("ignore なら pcd_digest は -", doc2["pcd_digest"] == md.IGNORED_DIGEST)
    check("ignore でも epoch_id は効く", doc2["epoch_id"] == "E2")

    # **注入を忘れたら `-` になる**（これが踏んだバグ。退行検出として明示する）
    bare = [{k: v for k, v in r.items()
             if k not in (sfcfg.PCD_DIGEST_KEY, sfcfg.EPOCH_ID_KEY)} for r in runs]
    doc3 = sfd.build_baseline(bare, "g1", "")
    check("注入しなければ両軸とも - になる（踏んだバグの形）",
          (doc3["pcd_digest"], doc3["epoch_id"]) == (sfcfg.NA, sfcfg.NA))
    check("- のベースラインはどのエポックとも一致してしまう",
          sfcfg.same_group_key(doc3["group_key"] + "@-@-",
                               sfcfg.GroupKey("f" * 64, "regress_arc", "c" * 64, "E9")))


def main() -> int:
    test_digest_definition()
    test_zip_and_dir_agree()
    test_local_tiles()
    test_missing_tiles()
    test_registry()
    test_group_key()
    test_epochs()
    test_annotate()
    test_runmeta()
    test_ledger_epoch()
    test_baseline_freeze()
    print()
    if _FAILED:
        print(f"NG {len(_FAILED)} 件: " + " / ".join(_FAILED))
        return 1
    print("すべて通過")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
